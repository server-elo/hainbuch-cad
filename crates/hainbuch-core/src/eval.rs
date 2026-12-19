//! Parametric feature evaluation engine, incremental `RebuildCache`, and geometry builders.

use crate::dag::DependencyGraph;
use crate::document::{
    apply_feature_field, import_cad_file, BooleanOp, FeatureKind, FeatureNode, PartDocument,
};
use crate::naming::{resolve_edges, resolve_faces, EdgeSignature, FaceSignature, Resolution};
use crate::params::{eval_expression, resolve_parameters};
use crate::threads::{self, lookup_thread_spec, DetectedKnurl, DetectedThread};
use crate::{FeatureId, RefPlaneDef, ResolvedRefPlane};
use hainbuch_kernel::{
    BrepSolid, DeepHealReport, GeometryAuditReport, KernelError, KernelErrorCode, MassProperties,
    PlaneFrame, RenderMesh, SurfaceKind,
};
use hainbuch_sketch::{
    evaluate_spline_2d, sample_ellipse_points, ClosedProfile2D, Sketch3D, Sketch3DEntity,
    SolveReport, SolveStatus, WireSegment2D,
};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Severity {
    Error,
    Warning,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DiagCode {
    SketchInconsistent,
    SketchNotConverged,
    SketchRedundant,
    NoClosedProfiles,
    MissingReference,
    NoBaseBody,
    InvalidParameter,
    Kernel,
    MultipleSolids,
    UnsupportedProfile,
    AmbiguousReference,
    ReferenceUncertain,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct FeatureDiagnostic {
    pub feature_id: FeatureId,
    pub severity: Severity,
    pub code: DiagCode,
    pub kernel_code: Option<KernelErrorCode>,
    pub message: String,
}

impl FeatureDiagnostic {
    pub fn error(feature_id: FeatureId, code: DiagCode, message: impl Into<String>) -> Self {
        Self {
            feature_id,
            severity: Severity::Error,
            code,
            kernel_code: None,
            message: message.into(),
        }
    }

    pub fn warning(feature_id: FeatureId, code: DiagCode, message: impl Into<String>) -> Self {
        Self {
            feature_id,
            severity: Severity::Warning,
            code,
            kernel_code: None,
            message: message.into(),
        }
    }

    pub fn kernel(feature_id: FeatureId, err: &KernelError) -> Self {
        Self {
            feature_id,
            severity: Severity::Error,
            code: DiagCode::Kernel,
            kernel_code: Some(err.code),
            message: err.message.clone(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum RefGeometry {
    Plane {
        id: FeatureId,
        name: String,
        frame: PlaneFrame,
        angle_deg: f64,
    },
    Axis {
        id: FeatureId,
        name: String,
        origin: [f64; 3],
        direction: [f64; 3],
    },
    Point {
        id: FeatureId,
        name: String,
        position: [f64; 3],
    },
}

/// Per-feature rebuild timing and topology snapshot for the Rebuild Profiler.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FeatureTiming {
    pub feature_id: FeatureId,
    pub name: String,
    pub icon: String,
    pub elapsed_ms: f64,
    pub from_cache: bool,
    pub face_count: usize,
    pub edge_count: usize,
}

pub struct RebuildOutput {
    pub solid: Option<BrepSolid>,
    pub mesh: RenderMesh,
    pub mass_props: MassProperties,
    pub mass_grams: f64,
    pub diagnostics: Vec<FeatureDiagnostic>,
    pub sketch_reports: HashMap<FeatureId, SolveReport>,
    pub reference_geometry: Vec<RefGeometry>,
    pub resolved_planes: Vec<ResolvedRefPlane>,
    pub resolved_parameters: HashMap<String, f64>,
    pub dag: DependencyGraph,
    pub detected_threads: Vec<DetectedThread>,
    pub detected_knurls: Vec<DetectedKnurl>,
    pub feature_timings: Vec<FeatureTiming>,
    pub geometry_audit: Option<GeometryAuditReport>,
    pub last_heal_report: Option<DeepHealReport>,
    pub tnp_registry: crate::tnp::TnpRegistry,
    pub elapsed_ms: f64,
    pub reused_features: usize,
    pub evaluated_features: usize,
}

pub(crate) const CACHE_FORMAT: u64 = 2;
pub(crate) const MAX_CACHE_ENTRIES: usize = 512;

pub(crate) struct CacheEntry {
    pub(crate) chain_hash: u64,
    pub(crate) state: EvalState,
}

#[derive(Default)]
pub struct RebuildCache {
    pub(crate) entries: Vec<CacheEntry>,
}

impl RebuildCache {
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn clear(&mut self) {
        self.entries.clear();
    }
}

pub(crate) struct EvalState {
    pub(crate) sketches: HashMap<FeatureId, (PlaneFrame, Vec<ClosedProfile2D>)>,
    pub(crate) failed_sketches: HashSet<FeatureId>,
    pub(crate) sketches_3d: HashMap<FeatureId, Sketch3D>,
    pub(crate) failed_sketches_3d: HashSet<FeatureId>,
    pub(crate) sketch_reports: HashMap<FeatureId, SolveReport>,
    pub(crate) ref_planes: HashMap<FeatureId, PlaneFrame>,
    pub(crate) failed_ref_planes: HashSet<FeatureId>,
    pub(crate) resolved_user_planes: Vec<ResolvedRefPlane>,
    pub(crate) ref_axes: HashMap<FeatureId, ([f64; 3], [f64; 3])>,
    pub(crate) ref_geometry: Vec<RefGeometry>,
    pub(crate) current_solid: Option<BrepSolid>,
    pub(crate) cached_mesh: Option<RenderMesh>,
    pub(crate) explicit_threads: Vec<DetectedThread>,
    pub(crate) detected_knurls: Vec<DetectedKnurl>,
    pub(crate) last_heal_report: Option<DeepHealReport>,
    pub(crate) diagnostics: Vec<FeatureDiagnostic>,
    pub(crate) last_evaluated_id: Option<FeatureId>,
    pub(crate) solid_generation: u64,
    pub(crate) last_face_count: usize,
    pub(crate) last_edge_count: usize,
    pub(crate) tnp_registry: crate::tnp::TnpRegistry,
    pub(crate) tnp_advanced_inline: bool,
    pub(crate) tnp_face_refs: HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
    pub(crate) tnp_edge_refs: HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    pub(crate) active_sheet_metal: Option<crate::sheet_metal::SheetMetalPart>,
}

impl EvalState {
    pub(crate) fn new(
        tnp_face_refs: HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
        tnp_edge_refs: HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    ) -> Self {
        Self {
            sketches: HashMap::new(),
            failed_sketches: HashSet::new(),
            sketches_3d: HashMap::new(),
            failed_sketches_3d: HashSet::new(),
            sketch_reports: HashMap::new(),
            ref_planes: HashMap::new(),
            failed_ref_planes: HashSet::new(),
            resolved_user_planes: Vec::new(),
            ref_axes: HashMap::new(),
            ref_geometry: Vec::new(),
            current_solid: None,
            cached_mesh: None,
            explicit_threads: Vec::new(),
            detected_knurls: Vec::new(),
            last_heal_report: None,
            diagnostics: Vec::new(),
            last_evaluated_id: None,
            solid_generation: 0,
            last_face_count: 0,
            last_edge_count: 0,
            tnp_registry: crate::tnp::TnpRegistry::new(),
            tnp_advanced_inline: false,
            tnp_face_refs,
            tnp_edge_refs,
            active_sheet_metal: None,
        }
    }

    /// Propagates the live OCCT `BRepTools_History` TNP registry after a feature updates `current_solid`.
    pub(crate) fn advance_tnp_after_feature(&mut self, feat_id: FeatureId, prev_had_solid: bool) {
        let Some(ref solid) = self.current_solid else {
            self.tnp_registry = crate::tnp::TnpRegistry::new();
            return;
        };
        if !prev_had_solid {
            self.tnp_registry = crate::tnp::TnpRegistry::from_generated_solid(feat_id, solid);
        } else {
            let next = crate::tnp::TnpRegistry::propagate_operation(
                feat_id,
                &self.tnp_registry,
                None,
                solid,
            );
            self.tnp_registry = next;
        }
    }

    /// Advances `tnp_registry` immediately after a single kernel op inside a multi-op feature
    /// (`HoleWizard`, `CircularHolePattern`, multi-profile `ExtrudeBoss`/`ExtrudeCut`) so
    /// intermediate face IDs are never aliased across multiple sequential booleans.
    fn step_tnp_on_solid(&mut self, feat_id: FeatureId, had_solid: bool, solid: &BrepSolid) {
        if !had_solid {
            self.tnp_registry = crate::tnp::TnpRegistry::from_generated_solid(feat_id, solid);
        } else {
            self.tnp_registry = crate::tnp::TnpRegistry::propagate_operation(
                feat_id,
                &self.tnp_registry,
                None,
                solid,
            );
        }
        self.tnp_advanced_inline = true;
    }

    /// Resolves face references for `feat_id` via OCCT `BRepTools_History` TNP keys FIRST,
    /// falling back to geometric `FaceSignature` only when no TNP keys are bound or signatures exist.
    fn resolve_faces_for_feature(
        &mut self,
        feat_id: FeatureId,
        raw_ids: &[u32],
        sigs: &[FaceSignature],
    ) -> Resolution {
        if let Some(keys) = self.tnp_face_refs.get(&feat_id) {
            if !keys.is_empty() {
                let mut ids = Vec::new();
                let mut missing = Vec::new();
                for (idx, k) in keys.iter().enumerate() {
                    let hits = self.tnp_registry.resolve_face(k);
                    if hits.is_empty() {
                        missing.push(idx);
                    } else {
                        for h in hits {
                            if !ids.contains(&h) {
                                ids.push(h);
                            }
                        }
                    }
                }
                if (!ids.is_empty() && missing.is_empty()) || sigs.is_empty() {
                    return Resolution {
                        ids,
                        uncertain: Vec::new(),
                        ambiguous: Vec::new(),
                        missing,
                    };
                }
            }
        }
        let mesh = self.get_or_build_resolve_mesh().unwrap();
        resolve_faces(mesh, raw_ids, sigs)
    }

    /// Resolves edge references for `feat_id` via OCCT `BRepTools_History` TNP keys FIRST,
    /// falling back to geometric `EdgeSignature` only when no TNP keys are bound or signatures exist.
    fn resolve_edges_for_feature(
        &mut self,
        feat_id: FeatureId,
        raw_ids: &[u32],
        sigs: &[EdgeSignature],
    ) -> Resolution {
        if let Some(keys) = self.tnp_edge_refs.get(&feat_id) {
            if !keys.is_empty() {
                let mut ids = Vec::new();
                let mut missing = Vec::new();
                for (idx, k) in keys.iter().enumerate() {
                    let hits = self.tnp_registry.resolve_edge(k);
                    if hits.is_empty() {
                        missing.push(idx);
                    } else {
                        for h in hits {
                            if !ids.contains(&h) {
                                ids.push(h);
                            }
                        }
                    }
                }
                if (!ids.is_empty() && missing.is_empty()) || sigs.is_empty() {
                    return Resolution {
                        ids,
                        uncertain: Vec::new(),
                        ambiguous: Vec::new(),
                        missing,
                    };
                }
            }
        }
        let mesh = self.get_or_build_resolve_mesh().unwrap();
        resolve_edges(mesh, raw_ids, sigs)
    }

    fn set_solid(&mut self, solid: Option<BrepSolid>) {
        self.current_solid = solid;
        self.cached_mesh = None;
        self.solid_generation = self.solid_generation.wrapping_add(1);
    }

    /// Restores the unchanged base solid after a failed feature WITHOUT bumping `solid_generation`
    /// so `advance_tnp_after_feature` is never replayed on stale pre-feature history.
    fn restore_solid_unchanged(&mut self, solid: BrepSolid) {
        self.current_solid = Some(solid);
    }

    fn take_solid(&mut self) -> Option<BrepSolid> {
        self.cached_mesh = None;
        self.current_solid.take()
    }

    pub(crate) fn refresh_topology_counts(&mut self) {
        if let Some(ref s) = self.current_solid {
            let mp = s.mass_properties();
            self.last_face_count = mp.num_faces as usize;
            self.last_edge_count = mp.num_edges as usize;
        } else {
            self.last_face_count = 0;
            self.last_edge_count = 0;
        }
    }

    fn get_or_build_resolve_mesh(&mut self) -> Option<&RenderMesh> {
        if self.cached_mesh.is_none() {
            if let Some(ref s) = self.current_solid {
                self.cached_mesh = Some(s.tessellate(0.5, 0.5));
            }
        }
        self.cached_mesh.as_ref()
    }

    pub(crate) fn try_clone(&self) -> Result<Self, KernelError> {
        let current_solid = match &self.current_solid {
            Some(s) => Some(s.deep_copy()?),
            None => None,
        };
        Ok(Self {
            sketches: self.sketches.clone(),
            failed_sketches: self.failed_sketches.clone(),
            sketches_3d: self.sketches_3d.clone(),
            failed_sketches_3d: self.failed_sketches_3d.clone(),
            sketch_reports: self.sketch_reports.clone(),
            ref_planes: self.ref_planes.clone(),
            failed_ref_planes: self.failed_ref_planes.clone(),
            resolved_user_planes: self.resolved_user_planes.clone(),
            ref_axes: self.ref_axes.clone(),
            ref_geometry: self.ref_geometry.clone(),
            current_solid,
            cached_mesh: self.cached_mesh.clone(),
            explicit_threads: self.explicit_threads.clone(),
            detected_knurls: self.detected_knurls.clone(),
            last_heal_report: self.last_heal_report.clone(),
            diagnostics: self.diagnostics.clone(),
            last_evaluated_id: self.last_evaluated_id,
            solid_generation: self.solid_generation,
            last_face_count: self.last_face_count,
            last_edge_count: self.last_edge_count,
            tnp_registry: self.tnp_registry.clone(),
            tnp_advanced_inline: false,
            tnp_face_refs: self.tnp_face_refs.clone(),
            tnp_edge_refs: self.tnp_edge_refs.clone(),
            active_sheet_metal: self.active_sheet_metal.clone(),
        })
    }
}

impl RebuildOutput {
    pub fn has_errors(&self) -> bool {
        self.diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error)
    }
}

impl Default for PartDocument {
    fn default() -> Self {
        Self::sample_hainbuch_flange()
    }
}

pub(crate) fn compute_feature_chain_hash(
    prev_hash: u64,
    feat: &FeatureNode,
    tnp_faces: Option<&[crate::tnp::TnpFaceKey]>,
    tnp_edges: Option<&[crate::tnp::TnpEdgeKey]>,
) -> Option<u64> {
    use std::hash::{Hash, Hasher};
    let bytes =
        serde_json::to_vec(&(feat.id, feat.suppressed, &feat.kind, tnp_faces, tnp_edges)).ok()?;
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    CACHE_FORMAT.hash(&mut hasher);
    prev_hash.hash(&mut hasher);
    bytes.hash(&mut hasher);
    if let FeatureKind::ImportedStep { path } = &feat.kind {
        let canonical = std::fs::canonicalize(path).unwrap_or_else(|_| path.clone());
        canonical.hash(&mut hasher);
        if let Ok(meta) = std::fs::metadata(path) {
            1u8.hash(&mut hasher);
            meta.len().hash(&mut hasher);
            if let Ok(mtime) = meta.modified() {
                if let Ok(dur) = mtime.duration_since(std::time::UNIX_EPOCH) {
                    dur.as_secs().hash(&mut hasher);
                    dur.subsec_nanos().hash(&mut hasher);
                }
            }
        } else {
            0u8.hash(&mut hasher);
        }
    }
    Some(hasher.finish())
}

fn dynamic_through_all_depth(solid: &BrepSolid) -> f64 {
    let mp = solid.mass_properties();
    let dx = mp.bbox_max[0] - mp.bbox_min[0];
    let dy = mp.bbox_max[1] - mp.bbox_min[1];
    let dz = mp.bbox_max[2] - mp.bbox_min[2];
    let diag = (dx * dx + dy * dy + dz * dz).sqrt();
    if diag.is_finite() && diag > 0.0 {
        (diag * 2.5 + 50.0).max(500.0)
    } else {
        500.0
    }
}

const MAX_CAD_DIM_MM: f64 = 1_000_000.0;

#[inline]
fn valid_pos(v: f64, min: f64) -> bool {
    v.is_finite() && v > min && v <= MAX_CAD_DIM_MM
}

#[inline]
pub(crate) fn valid_coord(v: f64) -> bool {
    v.is_finite() && v.abs() <= MAX_CAD_DIM_MM
}

impl EvalState {
    pub(crate) fn apply_feature(&mut self, feat: &FeatureNode) {
        if feat.suppressed {
            return;
        }
        self.last_evaluated_id = Some(feat.id);
        match &feat.kind {
            FeatureKind::Sketch {
                plane,
                plane_feature_id,
                sketch,
            } => {
                let resolved_frame = if let Some(pid) = plane_feature_id {
                    if self.failed_ref_planes.contains(pid) {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Bezugsebene #{pid} ist fehlerhaft – Skizze übersprungen"),
                        ));
                        self.failed_sketches.insert(feat.id);
                        return;
                    } else if let Some(&rf) = self.ref_planes.get(pid) {
                        rf
                    } else {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Bezugsebene #{pid} nicht gefunden – Skizze übersprungen"),
                        ));
                        self.failed_sketches.insert(feat.id);
                        return;
                    }
                } else {
                    if !plane.is_valid() {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Skizzenebene enthält ungültigen Versatz oder Winkel",
                        ));
                        self.failed_sketches.insert(feat.id);
                        return;
                    }
                    plane.to_frame()
                };

                let input_errs = sketch.validate_inputs();
                if !input_errs.is_empty() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        format!("Ungültige Skizzeneingaben: {}", input_errs.join("; ")),
                    ));
                    self.failed_sketches.insert(feat.id);
                    return;
                }

                let mut sk = sketch.clone();
                let report = sk.solve();
                let status = report.status;
                let redundant = report.redundant_equations;
                let max_res = report.max_residual;
                let conflicts = report.conflicting_constraints.clone();
                let red_ids = report.redundant_constraints.clone();
                self.sketch_reports.insert(feat.id, report);

                match status {
                    SolveStatus::Inconsistent => {
                        let cids: Vec<String> = conflicts.iter().map(|c| format!("#{c}")).collect();
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::SketchInconsistent,
                            format!(
                                "Skizze widersprüchlich (Bedingungen: {})",
                                if cids.is_empty() {
                                    "-".to_string()
                                } else {
                                    cids.join(", ")
                                }
                            ),
                        ));
                        self.failed_sketches.insert(feat.id);
                    }
                    SolveStatus::NotConverged => {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::SketchNotConverged,
                            format!(
                                "Skizzen-Solver nicht konvergiert (Restfehler {:.4})",
                                max_res
                            ),
                        ));
                        self.failed_sketches.insert(feat.id);
                    }
                    SolveStatus::OverDefined => {
                        let red_suffix = if red_ids.is_empty() {
                            String::new()
                        } else {
                            let list: Vec<String> =
                                red_ids.iter().map(|id| format!("#{id}")).collect();
                            format!(" ({})", list.join(", "))
                        };
                        self.diagnostics.push(FeatureDiagnostic::warning(
                            feat.id,
                            DiagCode::SketchRedundant,
                            format!(
                                "Skizze enthält {redundant} redundante Bedingung(en){red_suffix}"
                            ),
                        ));
                        let profiles = sk.extract_profiles();
                        self.sketches.insert(feat.id, (resolved_frame, profiles));
                    }
                    SolveStatus::UnderDefined | SolveStatus::FullyDefined => {
                        let profiles = sk.extract_profiles();
                        self.sketches.insert(feat.id, (resolved_frame, profiles));
                    }
                }
            }
            FeatureKind::ExtrudeBoss {
                sketch_id,
                depth_mm,
                symmetric,
                reverse,
            } => {
                if !valid_pos(*depth_mm, 0.001) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Austragungstiefe muss endlich und größer als 0,001 mm sein",
                    ));
                } else if self.failed_sketches.contains(sketch_id) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!(
                            "Referenzierte Skizze #{sketch_id} ist fehlerhaft – Feature übersprungen"
                        ),
                    ));
                } else if let Some((frame, profiles)) = self.sketches.get(sketch_id).cloned() {
                    if profiles.is_empty() {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoClosedProfiles,
                            "Skizze enthält keine geschlossene Kontur",
                        ));
                    } else {
                        let depth = if *reverse { -*depth_mm } else { *depth_mm };
                        let (solids, errs) =
                            extrude_profiles_nested(frame, &profiles, depth, *symmetric);
                        for e in errs {
                            self.diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                        }
                        for part in solids {
                            match self.take_solid() {
                                None => {
                                    self.step_tnp_on_solid(feat.id, false, &part);
                                    self.set_solid(Some(part));
                                }
                                Some(prev) => match prev.fuse(&part) {
                                    Ok(fused) => {
                                        self.step_tnp_on_solid(feat.id, true, &fused);
                                        self.set_solid(Some(fused));
                                    }
                                    Err(e) => {
                                        self.diagnostics
                                            .push(FeatureDiagnostic::kernel(feat.id, &e));
                                        self.restore_solid_unchanged(prev);
                                    }
                                },
                            }
                        }
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!("Referenzierte Skizze #{sketch_id} nicht gefunden"),
                    ));
                }
            }
            FeatureKind::ExtrudeCut {
                sketch_id,
                depth_mm,
                through_all,
                symmetric,
                reverse,
            } => {
                if !*through_all && !valid_pos(*depth_mm, 0.001) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Schnitttiefe muss endlich und größer als 0,001 mm sein",
                    ));
                } else if self.failed_sketches.contains(sketch_id) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!(
                            "Referenzierte Skizze #{sketch_id} ist fehlerhaft – Feature übersprungen"
                        ),
                    ));
                } else if let Some((frame, profiles)) = self.sketches.get(sketch_id).cloned() {
                    if profiles.is_empty() {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoClosedProfiles,
                            "Skizze enthält keine geschlossene Kontur",
                        ));
                    } else if let Some(base) = self.take_solid() {
                        let effective_depth = if *through_all {
                            dynamic_through_all_depth(&base)
                        } else {
                            *depth_mm
                        };
                        let depth = if *reverse {
                            -effective_depth
                        } else {
                            effective_depth
                        };
                        let sym = *symmetric || *through_all;
                        let mut acc = base;
                        let (tools, errs) = extrude_profiles_nested(frame, &profiles, depth, sym);
                        for e in errs {
                            self.diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                        }
                        let mut mutated = false;
                        for tool in tools {
                            match acc.cut(&tool) {
                                Ok(cut_res) => {
                                    self.step_tnp_on_solid(feat.id, true, &cut_res);
                                    acc = cut_res;
                                    mutated = true;
                                }
                                Err(e) => self
                                    .diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
                            }
                        }
                        if mutated {
                            self.set_solid(Some(acc));
                        } else {
                            self.restore_solid_unchanged(acc);
                        }
                    } else {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoBaseBody,
                            "Kein Grundkörper vorhanden",
                        ));
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!("Referenzierte Skizze #{sketch_id} nicht gefunden"),
                    ));
                }
            }
            FeatureKind::HoleWizard {
                plane,
                x_mm,
                y_mm,
                diameter_mm,
                depth_mm,
                through_all,
                counterbore_dia_mm,
                counterbore_depth_mm,
                thread_designation,
                countersink_dia_mm,
                countersink_angle_deg,
                modeled_thread_3d,
            } => {
                let thread_spec = thread_designation.as_deref().and_then(lookup_thread_spec);
                let eff_dia = if let Some(spec) = thread_spec {
                    if *diameter_mm <= 0.0 || (*diameter_mm - spec.nominal_dia_mm).abs() < 0.05 {
                        spec.core_drill_mm
                    } else {
                        *diameter_mm
                    }
                } else {
                    *diameter_mm
                };

                if !plane.is_valid()
                    || !valid_coord(*x_mm)
                    || !valid_coord(*y_mm)
                    || !valid_pos(eff_dia, 0.0)
                    || (!*through_all && !valid_pos(*depth_mm, 0.001))
                    || !counterbore_dia_mm.is_finite()
                    || *counterbore_dia_mm < 0.0
                    || *counterbore_dia_mm > MAX_CAD_DIM_MM
                    || !counterbore_depth_mm.is_finite()
                    || *counterbore_depth_mm < 0.0
                    || *counterbore_depth_mm > MAX_CAD_DIM_MM
                    || !countersink_dia_mm.is_finite()
                    || *countersink_dia_mm < 0.0
                    || *countersink_dia_mm > MAX_CAD_DIM_MM
                    || !countersink_angle_deg.is_finite()
                    || *countersink_angle_deg < 10.0
                    || *countersink_angle_deg > 175.0
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Bohrungsposition, Durchmesser, Senkung und Tiefe müssen endlich und gültig sein",
                    ));
                } else if let Some(base) = self.take_solid() {
                    let frame = plane.to_frame();
                    let r = (eff_dia * 0.5).max(0.2);
                    let d = if *through_all {
                        dynamic_through_all_depth(&base)
                    } else {
                        *depth_mm
                    };
                    let mut acc = base;
                    let mut hole_mutated = false;
                    match BrepSolid::extrude_circle(frame, [*x_mm, *y_mm], r, d, *through_all) {
                        Ok(hole) => match acc.cut(&hole) {
                            Ok(res) => {
                                self.step_tnp_on_solid(feat.id, true, &res);
                                acc = res;
                                hole_mutated = true;
                            }
                            Err(e) => self
                                .diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e)),
                        },
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                    if *counterbore_dia_mm > eff_dia && *counterbore_depth_mm > 0.05 {
                        match BrepSolid::extrude_circle(
                            frame,
                            [*x_mm, *y_mm],
                            *counterbore_dia_mm * 0.5,
                            *counterbore_depth_mm,
                            false,
                        ) {
                            Ok(cb) => match acc.cut(&cb) {
                                Ok(res) => {
                                    self.step_tnp_on_solid(feat.id, true, &res);
                                    acc = res;
                                    hole_mutated = true;
                                }
                                Err(e) => self
                                    .diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
                            },
                            Err(e) => self
                                .diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e)),
                        }
                    }
                    if *countersink_dia_mm > eff_dia + 0.05 {
                        let half_rad = (*countersink_angle_deg * 0.5).to_radians();
                        let tan_half = half_rad.tan().max(0.1);
                        let csk_depth = (0.5 * (*countersink_dia_mm - eff_dia)) / tan_half;
                        if csk_depth > 0.02 {
                            let over = 0.2;
                            let r_top = 0.5 * *countersink_dia_mm + over * tan_half;
                            let r_bot = (0.5 * eff_dia).max(0.1);
                            let hole_world = frame.to_world(*x_mm, *y_mm).to_array();
                            let csk_plane = PlaneFrame {
                                origin: hole_world,
                                ..frame
                            };
                            match BrepSolid::loft_circles(
                                csk_plane,
                                &[-over, csk_depth],
                                &[r_top, r_bot],
                                true,
                            ) {
                                Ok(csk) => match acc.cut(&csk) {
                                    Ok(res) => {
                                        self.step_tnp_on_solid(feat.id, true, &res);
                                        acc = res;
                                        hole_mutated = true;
                                    }
                                    Err(e) => self
                                        .diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                },
                                Err(e) => self
                                    .diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
                            }
                        }
                    }

                    if let Some(raw_desig) = thread_designation
                        .as_deref()
                        .map(str::trim)
                        .filter(|s| !s.is_empty())
                    {
                        let (canon_desig, nom_dia, pitch, core_dia) =
                            if let Some(spec) = thread_spec {
                                (
                                    spec.designation.to_string(),
                                    spec.nominal_dia_mm,
                                    spec.pitch_mm,
                                    spec.core_drill_mm,
                                )
                            } else {
                                let p = (eff_dia * 0.15).clamp(0.5, 4.0);
                                (raw_desig.to_string(), eff_dia + p, p, eff_dia)
                            };

                        let hole_world = frame.to_world(*x_mm, *y_mm).to_array();
                        let n = frame.normal;
                        let (thread_start, thread_len) = if *through_all {
                            let (t_lo, t_hi) = solid_axial_bounds_along(&acc, hole_world, n);
                            let span = (t_hi - t_lo).clamp(pitch * 0.5, 500.0);
                            (
                                [
                                    hole_world[0] + n[0] * t_lo,
                                    hole_world[1] + n[1] * t_lo,
                                    hole_world[2] + n[2] * t_lo,
                                ],
                                span,
                            )
                        } else {
                            (hole_world, (*depth_mm).clamp(pitch * 0.5, 500.0))
                        };

                        let left_hand = raw_desig.to_ascii_uppercase().contains("LH");
                        let mut thread_ok = true;
                        if *modeled_thread_3d {
                            match acc.apply_helical_thread(
                                thread_start,
                                n,
                                nom_dia,
                                pitch,
                                thread_len,
                                true,
                                left_hand,
                            ) {
                                Ok(res) => {
                                    self.step_tnp_on_solid(feat.id, true, &res);
                                    acc = res;
                                    hole_mutated = true;
                                }
                                Err(e) => {
                                    thread_ok = false;
                                    self.diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e));
                                }
                            }
                        }

                        if thread_ok {
                            let mid_origin = [
                                thread_start[0] + n[0] * (0.5 * thread_len),
                                thread_start[1] + n[1] * (0.5 * thread_len),
                                thread_start[2] + n[2] * (0.5 * thread_len),
                            ];
                            self.explicit_threads.push(DetectedThread::explicit(
                                0,
                                &canon_desig,
                                nom_dia,
                                pitch,
                                core_dia,
                                thread_len,
                                mid_origin,
                                n,
                                true,
                                left_hand,
                                *modeled_thread_3d,
                            ));
                        }
                    }

                    if hole_mutated {
                        self.set_solid(Some(acc));
                    } else {
                        self.restore_solid_unchanged(acc);
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                }
            }
            FeatureKind::CircularHolePattern {
                plane,
                bolt_circle_dia_mm,
                hole_dia_mm,
                count,
                start_angle_deg,
                depth_mm,
                through_all,
            } => {
                if !plane.is_valid()
                    || *count == 0
                    || *count > 256
                    || !valid_pos(*hole_dia_mm, 0.0)
                    || !bolt_circle_dia_mm.is_finite()
                    || *bolt_circle_dia_mm < 0.0
                    || *bolt_circle_dia_mm > MAX_CAD_DIM_MM
                    || !start_angle_deg.is_finite()
                    || (!*through_all && !valid_pos(*depth_mm, 0.001))
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Lochkreis-Anzahl (1..256), Durchmesser, Winkel und Tiefe müssen gültig sein",
                    ));
                } else if let Some(base) = self.take_solid() {
                    let frame = plane.to_frame();
                    let bcr = bolt_circle_dia_mm * 0.5;
                    let hr = (*hole_dia_mm * 0.5).max(0.2);
                    let d = if *through_all {
                        dynamic_through_all_depth(&base)
                    } else {
                        *depth_mm
                    };
                    let n = *count;
                    let mut acc = base;
                    let mut pat_mutated = false;
                    for i in 0..n {
                        let ang = (start_angle_deg + (i as f64) * 360.0 / (n as f64)).to_radians();
                        let cx = bcr * ang.cos();
                        let cy = bcr * ang.sin();
                        match BrepSolid::extrude_circle(frame, [cx, cy], hr, d, *through_all) {
                            Ok(hole) => match acc.cut(&hole) {
                                Ok(res) => {
                                    self.step_tnp_on_solid(feat.id, true, &res);
                                    acc = res;
                                    pat_mutated = true;
                                }
                                Err(e) => self
                                    .diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
                            },
                            Err(e) => self
                                .diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e)),
                        }
                    }
                    if pat_mutated {
                        self.set_solid(Some(acc));
                    } else {
                        self.restore_solid_unchanged(acc);
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                }
            }
            FeatureKind::Fillet {
                edge_ids,
                edge_signatures,
                radius_mm,
            } => {
                if !valid_pos(*radius_mm, 0.0) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Verrundungsradius muss endlich und größer als 0 sein",
                    ));
                } else if self.current_solid.is_some() {
                    let has_tnp = self
                        .tnp_edge_refs
                        .get(&feat.id)
                        .is_some_and(|v| !v.is_empty());
                    let target_ids = if !has_tnp && edge_signatures.is_empty() {
                        edge_ids.clone()
                    } else {
                        let res =
                            self.resolve_edges_for_feature(feat.id, edge_ids, edge_signatures);
                        if let Some(&idx) = res.ambiguous.first() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!("Kantenreferenz #{idx} mehrdeutig – bitte neu auswählen"),
                            ));
                            return;
                        }
                        if let Some(&idx) = res.missing.first() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Kantenreferenz #{idx} nicht mehr gefunden"),
                            ));
                            return;
                        }
                        for (idx, diff) in res.uncertain {
                            self.diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::ReferenceUncertain,
                                format!("Kantenreferenz #{idx} unsicher (Abweichung {diff:.1})"),
                            ));
                        }
                        res.ids
                    };
                    let fillet_res = self
                        .current_solid
                        .as_ref()
                        .unwrap()
                        .fillet(&target_ids, *radius_mm);
                    match fillet_res {
                        Ok(res) => self.set_solid(Some(res)),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                }
            }
            FeatureKind::Chamfer {
                edge_ids,
                edge_signatures,
                distance_mm,
            } => {
                if !valid_pos(*distance_mm, 0.0) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Fasenabstand muss endlich und größer als 0 sein",
                    ));
                } else if self.current_solid.is_some() {
                    let has_tnp = self
                        .tnp_edge_refs
                        .get(&feat.id)
                        .is_some_and(|v| !v.is_empty());
                    let target_ids = if !has_tnp && edge_signatures.is_empty() {
                        edge_ids.clone()
                    } else {
                        let res =
                            self.resolve_edges_for_feature(feat.id, edge_ids, edge_signatures);
                        if let Some(&idx) = res.ambiguous.first() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!("Kantenreferenz #{idx} mehrdeutig – bitte neu auswählen"),
                            ));
                            return;
                        }
                        if let Some(&idx) = res.missing.first() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Kantenreferenz #{idx} nicht mehr gefunden"),
                            ));
                            return;
                        }
                        for (idx, diff) in res.uncertain {
                            self.diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::ReferenceUncertain,
                                format!("Kantenreferenz #{idx} unsicher (Abweichung {diff:.1})"),
                            ));
                        }
                        res.ids
                    };
                    let chamfer_res = self
                        .current_solid
                        .as_ref()
                        .unwrap()
                        .chamfer(&target_ids, *distance_mm);
                    match chamfer_res {
                        Ok(res) => self.set_solid(Some(res)),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                }
            }
            FeatureKind::Shell {
                remove_face_ids,
                face_signatures,
                thickness_mm,
            } => {
                if !valid_pos(*thickness_mm, 0.0) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Wandstärke muss endlich und größer als 0 sein",
                    ));
                } else if remove_face_ids.is_empty() && face_signatures.is_empty() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Wandstärke (Shell) erfordert mindestens eine explizit ausgewählte Öffnungsfläche",
                    ));
                } else if self.current_solid.is_some() {
                    let has_tnp = self
                        .tnp_face_refs
                        .get(&feat.id)
                        .is_some_and(|v| !v.is_empty());
                    let target_ids = if !has_tnp && face_signatures.is_empty() {
                        remove_face_ids.clone()
                    } else {
                        let res = self.resolve_faces_for_feature(
                            feat.id,
                            remove_face_ids,
                            face_signatures,
                        );
                        if let Some(&idx) = res.ambiguous.first() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!("Flächenreferenz #{idx} mehrdeutig – bitte neu auswählen"),
                            ));
                            return;
                        }
                        if let Some(&idx) = res.missing.first() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Flächenreferenz #{idx} nicht mehr gefunden"),
                            ));
                            return;
                        }
                        for (idx, diff) in res.uncertain {
                            self.diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::ReferenceUncertain,
                                format!("Flächenreferenz #{idx} unsicher (Abweichung {diff:.1})"),
                            ));
                        }
                        res.ids
                    };
                    let shell_res = self
                        .current_solid
                        .as_ref()
                        .unwrap()
                        .shell(&target_ids, *thickness_mm);
                    match shell_res {
                        Ok(res) => self.set_solid(Some(res)),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                }
            }
            FeatureKind::LoftConic {
                plane,
                bottom_dia_mm,
                mid_dia_mm,
                top_dia_mm,
                height_mm,
                ruled,
            } => {
                if !plane.is_valid()
                    || !valid_pos(*bottom_dia_mm, 0.0)
                    || !valid_pos(*mid_dia_mm, 0.0)
                    || !valid_pos(*top_dia_mm, 0.0)
                    || !valid_pos(*height_mm, 0.001)
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Ausformung (Loft) erfordert endliche positive Durchmesser und Höhe",
                    ));
                    return;
                }
                let frame = plane.to_frame();
                let heights = [0.0, *height_mm * 0.5, *height_mm];
                let radii = [
                    (*bottom_dia_mm * 0.5).max(1.0),
                    (*mid_dia_mm * 0.5).max(1.0),
                    (*top_dia_mm * 0.5).max(1.0),
                ];
                match BrepSolid::loft_circles(frame, &heights, &radii, *ruled) {
                    Ok(part) => {
                        let next_solid = match self.take_solid() {
                            None => Some(part),
                            Some(prev) => match prev.fuse(&part) {
                                Ok(fused) => Some(fused),
                                Err(e) => {
                                    self.diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e));
                                    Some(prev)
                                }
                            },
                        };
                        self.set_solid(next_solid);
                    }
                    Err(e) => self
                        .diagnostics
                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                }
            }
            FeatureKind::RevolveBoss {
                sketch_id,
                angle_deg,
            } => {
                if !angle_deg.is_finite() || angle_deg.abs() <= 0.01 || angle_deg.abs() > 360.0 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Rotationswinkel muss endlich zwischen 0,01° und 360° liegen",
                    ));
                } else if self.failed_sketches.contains(sketch_id) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!(
                            "Referenzierte Skizze #{sketch_id} ist fehlerhaft – Feature übersprungen"
                        ),
                    ));
                } else if let Some((frame, profiles)) = self.sketches.get(sketch_id).cloned() {
                    if profiles.is_empty() {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoClosedProfiles,
                            "Skizze enthält keine geschlossene Kontur",
                        ));
                    } else {
                        for prof in &profiles {
                            let poly = profile_to_polygon_2d(prof);
                            if poly.len() < 3 {
                                self.diagnostics.push(FeatureDiagnostic::warning(
                                    feat.id,
                                    DiagCode::UnsupportedProfile,
                                    "Rotation benötigt geschlossenes Profil mit >= 3 Punkten",
                                ));
                                continue;
                            }
                            match BrepSolid::revolve_polygon(
                                frame,
                                &poly,
                                frame.origin,
                                frame.v_axis,
                                *angle_deg,
                            ) {
                                Ok(part) => {
                                    let next_solid = match self.take_solid() {
                                        None => Some(part),
                                        Some(prev) => match prev.fuse(&part) {
                                            Ok(fused) => Some(fused),
                                            Err(e) => {
                                                self.diagnostics
                                                    .push(FeatureDiagnostic::kernel(feat.id, &e));
                                                Some(prev)
                                            }
                                        },
                                    };
                                    self.set_solid(next_solid);
                                }
                                Err(e) => self
                                    .diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
                            }
                        }
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!("Referenzierte Skizze #{sketch_id} nicht gefunden"),
                    ));
                }
            }
            FeatureKind::MirrorBody { plane, fuse } => {
                if !plane.is_valid() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Spiegelebene enthält ungültigen Versatz oder Winkel",
                    ));
                } else if let Some(base) = self.take_solid() {
                    let mirror_frame = plane.to_frame();
                    match base.mirror(mirror_frame, *fuse) {
                        Ok(res) => {
                            let mirrored_threads: Vec<DetectedThread> = self
                                .explicit_threads
                                .iter()
                                .map(|t| t.mirrored(mirror_frame.origin, mirror_frame.normal))
                                .collect();
                            let mirrored_knurls: Vec<DetectedKnurl> = self
                                .detected_knurls
                                .iter()
                                .map(|k| k.mirrored(mirror_frame.origin, mirror_frame.normal))
                                .collect();
                            if *fuse {
                                self.explicit_threads.extend(mirrored_threads);
                                self.detected_knurls.extend(mirrored_knurls);
                            } else {
                                self.explicit_threads = mirrored_threads;
                                self.detected_knurls = mirrored_knurls;
                            }
                            self.set_solid(Some(res));
                        }
                        Err(e) => {
                            self.diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                            self.restore_solid_unchanged(base);
                        }
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                }
            }
            FeatureKind::Sketch3D { sketch } => {
                let mut err_msg: Option<String> = None;
                for ent in &sketch.entities {
                    match ent {
                        Sketch3DEntity::Line3D { start, end, .. } => {
                            if !start.iter().all(|c| valid_coord(*c))
                                || !end.iter().all(|c| valid_coord(*c))
                            {
                                err_msg = Some(
                                    "3D-Skizze: Line3D enthält ungültige Koordinaten".to_string(),
                                );
                                break;
                            }
                            let dx = end[0] - start[0];
                            let dy = end[1] - start[1];
                            let dz = end[2] - start[2];
                            if (dx * dx + dy * dy + dz * dz).sqrt() < 1e-6 {
                                err_msg = Some(
                                    "3D-Skizze: Line3D Endpunkte dürfen nicht zusammenfallen"
                                        .to_string(),
                                );
                                break;
                            }
                        }
                        Sketch3DEntity::Spline3D { points, closed, .. } => {
                            let min_pts = if *closed { 3 } else { 2 };
                            if points.len() < min_pts
                                || points.iter().any(|p| !p.iter().all(|c| valid_coord(*c)))
                            {
                                err_msg = Some(format!(
                                    "3D-Skizze: Spline3D benötigt mindestens {min_pts} gültige 3D-Punkte"
                                ));
                                break;
                            }
                        }
                        Sketch3DEntity::Helix3D {
                            origin,
                            axis,
                            radius_mm,
                            pitch_mm,
                            turns,
                            ..
                        } => {
                            let ax_len =
                                (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
                            if !origin.iter().all(|c| valid_coord(*c))
                                || !ax_len.is_finite()
                                || ax_len < 1e-9
                                || !valid_pos(*radius_mm, 1e-3)
                                || !valid_pos(*pitch_mm, 1e-3)
                                || !turns.is_finite()
                                || *turns <= 1e-3
                                || *turns > 200.0
                            {
                                err_msg = Some(
                                    "3D-Skizze: Helix3D enthält ungültige Parameter".to_string(),
                                );
                                break;
                            }
                        }
                    }
                }
                if let Some(msg) = err_msg {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        msg,
                    ));
                    self.failed_sketches_3d.insert(feat.id);
                } else {
                    self.sketches_3d.insert(feat.id, sketch.clone());
                }
            }
            FeatureKind::SweepPipe {
                spine_points,
                spine_sketch_3d_id,
                outer_dia_mm,
                wall_mm,
                cut,
            } => {
                if !valid_pos(*outer_dia_mm, 0.0)
                    || !wall_mm.is_finite()
                    || *wall_mm < 0.0
                    || *wall_mm > MAX_CAD_DIM_MM
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Sweep benötigt endlichen Außendurchmesser > 0 und gültige Wandstärke",
                    ));
                } else if *cut && self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                } else {
                    let r_out = (*outer_dia_mm * 0.5).max(0.05);
                    let r_in = if *wall_mm > 0.1 && *wall_mm < r_out - 0.15 {
                        r_out - *wall_mm
                    } else {
                        0.0
                    };
                    if let Some(s3d_id) = spine_sketch_3d_id {
                        if self.failed_sketches_3d.contains(s3d_id) {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!(
                                    "Referenzierte 3D-Skizze #{s3d_id} ist fehlerhaft – Feature übersprungen"
                                ),
                            ));
                        } else if let Some(s3d) = self.sketches_3d.get(s3d_id).cloned() {
                            let polylines: Vec<Vec<[f64; 3]>> = s3d
                                .sample_spine_polylines(12)
                                .into_iter()
                                .filter(|p| {
                                    p.len() >= 2
                                        && p.iter().all(|pt| pt.iter().all(|c| valid_coord(*c)))
                                })
                                .collect();
                            if polylines.is_empty() {
                                self.diagnostics.push(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::InvalidParameter,
                                    format!(
                                        "Referenzierte 3D-Skizze #{s3d_id} enthält keine gültige 3D-Leitkurve"
                                    ),
                                ));
                            } else {
                                for spine in polylines {
                                    let eff_spine = if *cut {
                                        extend_sweep_cutter_spine(&spine, 0.5)
                                    } else {
                                        spine
                                    };
                                    match BrepSolid::sweep_pipe_bspline(&eff_spine, r_out, r_in) {
                                        Ok(pipe) => {
                                            let next_solid = match self.take_solid() {
                                                None => Some(pipe),
                                                Some(prev) => {
                                                    let op_res = if *cut {
                                                        prev.cut(&pipe)
                                                    } else {
                                                        prev.fuse(&pipe)
                                                    };
                                                    match op_res {
                                                        Ok(res) => Some(res),
                                                        Err(e) => {
                                                            self.diagnostics.push(
                                                                FeatureDiagnostic::kernel(
                                                                    feat.id, &e,
                                                                ),
                                                            );
                                                            Some(prev)
                                                        }
                                                    }
                                                }
                                            };
                                            self.set_solid(next_solid);
                                        }
                                        Err(e) => self
                                            .diagnostics
                                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                    }
                                }
                            }
                        } else {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Referenzierte 3D-Skizze #{s3d_id} nicht gefunden"),
                            ));
                        }
                    } else if spine_points.len() < 2
                        || spine_points
                            .iter()
                            .any(|p| !p.iter().all(|c| valid_coord(*c)))
                    {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Sweep benötigt mindestens 2 gültige Leitkurven-Punkte",
                        ));
                    } else {
                        let eff_spine = if *cut {
                            extend_sweep_cutter_spine(spine_points, 0.5)
                        } else {
                            spine_points.clone()
                        };
                        match BrepSolid::sweep_pipe(&eff_spine, r_out, r_in) {
                            Ok(pipe) => {
                                let next_solid = match self.take_solid() {
                                    None => Some(pipe),
                                    Some(prev) => {
                                        let op_res = if *cut {
                                            prev.cut(&pipe)
                                        } else {
                                            prev.fuse(&pipe)
                                        };
                                        match op_res {
                                            Ok(res) => Some(res),
                                            Err(e) => {
                                                self.diagnostics
                                                    .push(FeatureDiagnostic::kernel(feat.id, &e));
                                                Some(prev)
                                            }
                                        }
                                    }
                                };
                                self.set_solid(next_solid);
                            }
                            Err(e) => self
                                .diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e)),
                        }
                    }
                }
            }
            FeatureKind::Draft {
                neutral_plane,
                angle_deg,
            } => {
                if !neutral_plane.is_valid() || !angle_deg.is_finite() || angle_deg.abs() >= 85.0 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Entformungsschräge muss endlich im Bereich (-85°..85°) liegen",
                    ));
                } else if let Some(base) = self.take_solid() {
                    match base.draft(neutral_plane.to_frame(), *angle_deg) {
                        Ok(res) => self.set_solid(Some(res)),
                        Err(e) => {
                            self.diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                            self.restore_solid_unchanged(base);
                        }
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                }
            }
            FeatureKind::LinearPattern {
                count_x,
                spacing_x_mm,
                count_z,
                spacing_z_mm,
            } => {
                let total_instances = (*count_x as u64).saturating_mul(*count_z as u64);
                if *count_x == 0
                    || *count_z == 0
                    || total_instances > 256
                    || !valid_coord(*spacing_x_mm)
                    || !valid_coord(*spacing_z_mm)
                    || (*count_x > 1 && spacing_x_mm.abs() < 1e-6)
                    || (*count_z > 1 && spacing_z_mm.abs() < 1e-6)
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Linearmuster benötigt gültige Anzahlen (gesamt <= 256) und endliche Abstände",
                    ));
                } else if let Some(base) = self.take_solid() {
                    match base.linear_pattern(*count_x, *spacing_x_mm, *count_z, *spacing_z_mm) {
                        Ok(res) => {
                            let orig_threads = self.explicit_threads.clone();
                            let orig_knurls = self.detected_knurls.clone();
                            for ix in 0..*count_x {
                                for iz in 0..*count_z {
                                    if ix == 0 && iz == 0 {
                                        continue;
                                    }
                                    let delta =
                                        [ix as f64 * *spacing_x_mm, 0.0, iz as f64 * *spacing_z_mm];
                                    for t in &orig_threads {
                                        self.explicit_threads.push(t.translated(delta));
                                    }
                                    for k in &orig_knurls {
                                        self.detected_knurls.push(k.translated(delta));
                                    }
                                }
                            }
                            self.set_solid(Some(res));
                        }
                        Err(e) => {
                            self.diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                            self.restore_solid_unchanged(base);
                        }
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                }
            }
            FeatureKind::CircularBodyPattern {
                axis_plane,
                axis_ref,
                count,
                total_angle_deg,
            } => {
                if (axis_ref.is_none() && !axis_plane.is_valid())
                    || *count == 0
                    || *count > 256
                    || !total_angle_deg.is_finite()
                    || total_angle_deg.abs() > 360.0
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Kreismuster-Anzahl (1..256) oder Winkel (-360°..360°) ungültig",
                    ));
                } else if self.current_solid.is_some() {
                    let axis_resolved = if let Some(aid) = axis_ref {
                        if let Some(&(origin, dir)) = self.ref_axes.get(aid) {
                            Some((origin, dir))
                        } else {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Referenzierte Bezugsachse #{aid} nicht gefunden"),
                            ));
                            None
                        }
                    } else {
                        let f = axis_plane.to_frame();
                        Some((f.origin, f.normal))
                    };
                    if let Some((origin, dir)) = axis_resolved {
                        let base = self.take_solid().unwrap();
                        match base.circular_pattern(origin, dir, *count, *total_angle_deg) {
                            Ok(res) => {
                                if *count > 1 {
                                    let step_rad = total_angle_deg.to_radians() / (*count as f64);
                                    let orig_threads = self.explicit_threads.clone();
                                    let orig_knurls = self.detected_knurls.clone();
                                    for i in 1..*count {
                                        let ang = step_rad * (i as f64);
                                        for t in &orig_threads {
                                            self.explicit_threads
                                                .push(t.rotated_around_axis(origin, dir, ang));
                                        }
                                        for k in &orig_knurls {
                                            self.detected_knurls
                                                .push(k.rotated_around_axis(origin, dir, ang));
                                        }
                                    }
                                }
                                self.set_solid(Some(res));
                            }
                            Err(e) => {
                                self.diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e));
                                self.restore_solid_unchanged(base);
                            }
                        }
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                }
            }
            FeatureKind::RefPlane {
                plane,
                definition,
                visible,
            } => {
                let resolved: Result<(PlaneFrame, f64), FeatureDiagnostic> = match definition {
                    None => {
                        if !plane.is_valid() || plane.angle_deg.abs() > 180.0 {
                            Err(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                format!(
                                    "Bezugsebene ungültig (Versatz {:.2} mm, Winkel {:.1}°)",
                                    plane.offset_mm, plane.angle_deg
                                ),
                            ))
                        } else {
                            Ok((plane.to_frame(), plane.angle_deg))
                        }
                    }
                    Some(RefPlaneDef::OffsetAngle {
                        parent_plane_id,
                        base,
                        offset_mm,
                        angle_deg,
                        angle_v_deg,
                    }) => {
                        if !offset_mm.is_finite()
                            || !angle_deg.is_finite()
                            || !angle_v_deg.is_finite()
                            || angle_deg.abs() > 180.0
                            || angle_v_deg.abs() > 180.0
                        {
                            Err(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                format!(
                                    "Ungültiger Bezugsebenen-Parameter (Versatz={:.2} mm, U={:.1}°, V={:.1}°)",
                                    offset_mm, angle_deg, angle_v_deg
                                ),
                            ))
                        } else if let Some(pid) = parent_plane_id {
                            if self.failed_ref_planes.contains(pid) {
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::MissingReference,
                                    format!("Eltern-Bezugsebene #{pid} ist fehlerhaft – Ebene übersprungen"),
                                ))
                            } else if let Some(&parent_frame) = self.ref_planes.get(pid) {
                                Ok((
                                    parent_frame
                                        .offset(*offset_mm)
                                        .rotated_uv(*angle_deg, *angle_v_deg),
                                    *angle_deg,
                                ))
                            } else {
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::MissingReference,
                                    format!(
                                        "Referenzierte Eltern-Bezugsebene #{pid} nicht gefunden"
                                    ),
                                ))
                            }
                        } else {
                            Ok((
                                base.frame()
                                    .offset(*offset_mm)
                                    .rotated_uv(*angle_deg, *angle_v_deg),
                                *angle_deg,
                            ))
                        }
                    }
                    Some(RefPlaneDef::ParallelToFace {
                        face_id,
                        face_signature,
                        offset_mm,
                    }) => {
                        if !offset_mm.is_finite() {
                            Err(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                "Ungültiger Versatz für flächenparallele Ebene",
                            ))
                        } else if self.current_solid.is_some() {
                            let res = self.resolve_faces_for_feature(
                                feat.id,
                                &[*face_id],
                                std::slice::from_ref(face_signature),
                            );
                            if let Some(&idx) = res.ambiguous.first() {
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::AmbiguousReference,
                                    format!("Flächenreferenz #{idx} mehrdeutig – Bezugsebene abgebrochen"),
                                ))
                            } else if !res.missing.is_empty() || res.ids.is_empty() {
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::MissingReference,
                                    "Referenzierte Fläche für Bezugsebene nicht mehr vorhanden",
                                ))
                            } else {
                                for (idx, diff) in res.uncertain {
                                    self.diagnostics.push(FeatureDiagnostic::warning(
                                        feat.id,
                                        DiagCode::ReferenceUncertain,
                                        format!("Flächenreferenz #{idx} für Bezugsebene verschoben (Abweichung {diff:.1})"),
                                    ));
                                }
                                let resolved_id = res.ids[0];
                                if let Some(face_frame) = self
                                    .current_solid
                                    .as_ref()
                                    .unwrap()
                                    .planar_face_frame(resolved_id)
                                {
                                    Ok((face_frame.offset(*offset_mm), 0.0))
                                } else {
                                    Err(FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::MissingReference,
                                        "Aufgelöste Referenzfläche ist nicht planar",
                                    ))
                                }
                            }
                        } else {
                            Err(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::NoBaseBody,
                                "Kein Grundkörper für flächenparallele Bezugsebene vorhanden",
                            ))
                        }
                    }
                    Some(RefPlaneDef::MidplaneBetweenFaces {
                        face1_id,
                        face1_signature,
                        face2_id,
                        face2_signature,
                    }) => {
                        if self.current_solid.is_some() {
                            let (r1, r2) = if let Some(keys) = self
                                .tnp_face_refs
                                .get(&feat.id)
                                .filter(|v| v.len() >= 2)
                                .cloned()
                            {
                                let h1 = self.tnp_registry.resolve_face(&keys[0]);
                                let h2 = self.tnp_registry.resolve_face(&keys[1]);
                                if !h1.is_empty() && !h2.is_empty() {
                                    (
                                        Resolution {
                                            ids: h1,
                                            uncertain: Vec::new(),
                                            ambiguous: Vec::new(),
                                            missing: Vec::new(),
                                        },
                                        Resolution {
                                            ids: h2,
                                            uncertain: Vec::new(),
                                            ambiguous: Vec::new(),
                                            missing: Vec::new(),
                                        },
                                    )
                                } else {
                                    let mesh = self.get_or_build_resolve_mesh().unwrap();
                                    (
                                        resolve_faces(
                                            mesh,
                                            &[*face1_id],
                                            std::slice::from_ref(face1_signature),
                                        ),
                                        resolve_faces(
                                            mesh,
                                            &[*face2_id],
                                            std::slice::from_ref(face2_signature),
                                        ),
                                    )
                                }
                            } else {
                                let mesh = self.get_or_build_resolve_mesh().unwrap();
                                (
                                    resolve_faces(
                                        mesh,
                                        &[*face1_id],
                                        std::slice::from_ref(face1_signature),
                                    ),
                                    resolve_faces(
                                        mesh,
                                        &[*face2_id],
                                        std::slice::from_ref(face2_signature),
                                    ),
                                )
                            };
                            if !r1.ambiguous.is_empty() || !r2.ambiguous.is_empty() {
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::AmbiguousReference,
                                    "Flächenreferenz für Mittelebene mehrdeutig – bitte Flächen neu wählen",
                                ))
                            } else if !r1.missing.is_empty()
                                || r1.ids.is_empty()
                                || !r2.missing.is_empty()
                                || r2.ids.is_empty()
                            {
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::MissingReference,
                                    "Mindestens eine der beiden Flächen für die Mittelebene nicht mehr gefunden",
                                ))
                            } else if r1.ids[0] == r2.ids[0] {
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::InvalidParameter,
                                    "Mittelebene benötigt zwei unterschiedliche Planflächen",
                                ))
                            } else {
                                for (idx, diff) in r1.uncertain.into_iter().chain(r2.uncertain) {
                                    self.diagnostics.push(FeatureDiagnostic::warning(
                                        feat.id,
                                        DiagCode::ReferenceUncertain,
                                        format!(
                                            "Mittelebene-Flächenreferenz #{idx} mit Abweichung ({diff:.1} mm) aufgelöst"
                                        ),
                                    ));
                                }
                                let base_solid = self.current_solid.as_ref().unwrap();
                                match (
                                    base_solid.planar_face_frame(r1.ids[0]),
                                    base_solid.planar_face_frame(r2.ids[0]),
                                ) {
                                    (Some(f1), Some(f2)) => match PlaneFrame::midplane(&f1, &f2) {
                                        Some(mid) => Ok((mid, 0.0)),
                                        None => Err(FeatureDiagnostic::error(
                                            feat.id,
                                            DiagCode::InvalidParameter,
                                            "Mittelebene konnte nicht berechnet werden",
                                        )),
                                    },
                                    _ => Err(FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::MissingReference,
                                        "Beide Referenzen der Mittelebene müssen planar sein",
                                    )),
                                }
                            }
                        } else {
                            Err(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::NoBaseBody,
                                "Kein Grundkörper für Mittelebene vorhanden",
                            ))
                        }
                    }
                    Some(RefPlaneDef::TangentToCylinder {
                        face_id,
                        face_signature,
                        angle_deg,
                    }) => {
                        if !angle_deg.is_finite() {
                            Err(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                "Ungültiger Winkel für Tangentialebene",
                            ))
                        } else if self.current_solid.is_some() {
                            let res = self.resolve_faces_for_feature(
                                feat.id,
                                &[*face_id],
                                std::slice::from_ref(face_signature),
                            );
                            if !res.ambiguous.is_empty() {
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::AmbiguousReference,
                                    "Zylinderfläche für Tangentialebene mehrdeutig",
                                ))
                            } else if !res.missing.is_empty() || res.ids.is_empty() {
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::MissingReference,
                                    "Referenzierte Zylinderfläche nicht mehr vorhanden",
                                ))
                            } else if let Some(tf) = self
                                .current_solid
                                .as_ref()
                                .unwrap()
                                .cylindrical_face_tangent(res.ids[0], *angle_deg)
                            {
                                for (idx, diff) in res.uncertain {
                                    self.diagnostics.push(FeatureDiagnostic::warning(
                                        feat.id,
                                        DiagCode::ReferenceUncertain,
                                        format!(
                                            "Tangentialebene-Flächenreferenz #{idx} mit Abweichung ({diff:.1} mm) aufgelöst"
                                        ),
                                    ));
                                }
                                Ok((tf, *angle_deg))
                            } else {
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::MissingReference,
                                    "Ausgewählte Referenzfläche ist keine gültige Zylinderfläche",
                                ))
                            }
                        } else {
                            Err(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::NoBaseBody,
                                "Kein Grundkörper für Tangentialebene vorhanden",
                            ))
                        }
                    }
                    Some(RefPlaneDef::ThroughThreePoints { p1, p2, p3 }) => {
                        let all_valid = p1
                            .iter()
                            .chain(p2.iter())
                            .chain(p3.iter())
                            .all(|c| valid_coord(*c));
                        if !all_valid {
                            Err(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                "Bezugsebene durch 3 Punkte enthält ungültige Koordinaten",
                            ))
                        } else if let Some(frame) = PlaneFrame::from_three_points(*p1, *p2, *p3) {
                            Ok((frame, 0.0))
                        } else {
                            Err(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                "Die 3 Punkte sind kollinear oder ungültig – keine eindeutige Ebene möglich",
                            ))
                        }
                    }
                };
                match resolved {
                    Ok((frame, angle_deg)) => {
                        self.ref_planes.insert(feat.id, frame);
                        self.resolved_user_planes.push(ResolvedRefPlane {
                            feature_id: Some(feat.id),
                            base_plane: None,
                            name: feat.name.clone(),
                            frame,
                            visible: *visible,
                            color: [0.88, 0.54, 0.12],
                            is_standard: false,
                        });
                        self.ref_geometry.push(RefGeometry::Plane {
                            id: feat.id,
                            name: feat.name.clone(),
                            frame,
                            angle_deg,
                        });
                    }
                    Err(diag) => {
                        self.diagnostics.push(diag);
                        self.failed_ref_planes.insert(feat.id);
                    }
                }
            }
            FeatureKind::RefAxis { origin, direction } => {
                let norm = (direction[0] * direction[0]
                    + direction[1] * direction[1]
                    + direction[2] * direction[2])
                    .sqrt();
                if !origin.iter().all(|c| valid_coord(*c))
                    || !direction.iter().all(|c| c.is_finite())
                    || !norm.is_finite()
                    || norm < 1e-9
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Bezugsachse-Ursprung oder Richtungsvektor ungültig",
                    ));
                } else {
                    let dir = [
                        direction[0] / norm,
                        direction[1] / norm,
                        direction[2] / norm,
                    ];
                    self.ref_axes.insert(feat.id, (*origin, dir));
                    self.ref_geometry.push(RefGeometry::Axis {
                        id: feat.id,
                        name: feat.name.clone(),
                        origin: *origin,
                        direction: dir,
                    });
                }
            }
            FeatureKind::RefPoint { position } => {
                if !position.iter().all(|c| valid_coord(*c)) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Referenzpunkt enthält ungültige Koordinaten",
                    ));
                } else {
                    self.ref_geometry.push(RefGeometry::Point {
                        id: feat.id,
                        name: feat.name.clone(),
                        position: *position,
                    });
                }
            }
            FeatureKind::Rib {
                plane,
                x1_mm,
                y1_mm,
                x2_mm,
                y2_mm,
                thickness_mm,
                height_mm,
            } => {
                let dx = x2_mm - x1_mm;
                let dy = y2_mm - y1_mm;
                let len = (dx * dx + dy * dy).sqrt();
                if !plane.is_valid()
                    || !valid_coord(*x1_mm)
                    || !valid_coord(*y1_mm)
                    || !valid_coord(*x2_mm)
                    || !valid_coord(*y2_mm)
                    || !valid_pos(len, 0.5)
                    || !valid_pos(*thickness_mm, 0.2)
                    || !valid_pos(*height_mm, 0.2)
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Rippenlänge (> 0,5 mm), Dicke (> 0,2 mm) und Höhe (> 0,2 mm) ungültig",
                    ));
                } else {
                    let nx = -dy / len * (*thickness_mm * 0.5);
                    let ny = dx / len * (*thickness_mm * 0.5);
                    let poly = [
                        [x1_mm + nx, y1_mm + ny],
                        [x2_mm + nx, y2_mm + ny],
                        [x2_mm - nx, y2_mm - ny],
                        [x1_mm - nx, y1_mm - ny],
                    ];
                    match BrepSolid::extrude_polygon(plane.to_frame(), &poly, *height_mm, false) {
                        Ok(rib) => {
                            let next_solid = match self.take_solid() {
                                None => Some(rib),
                                Some(prev) => match prev.fuse(&rib) {
                                    Ok(fused) => Some(fused),
                                    Err(e) => {
                                        self.diagnostics
                                            .push(FeatureDiagnostic::kernel(feat.id, &e));
                                        Some(prev)
                                    }
                                },
                            };
                            self.set_solid(next_solid);
                        }
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
            }
            FeatureKind::MultiSketchLoft { sketch_ids, ruled } => {
                let mut sections: Vec<Vec<[f64; 3]>> = Vec::new();
                for sid in sketch_ids {
                    if self.failed_sketches.contains(sid) {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!(
                                "Referenzierte Skizze #{sid} ist fehlerhaft – Feature übersprungen"
                            ),
                        ));
                    } else if let Some((frame, profs)) = self.sketches.get(sid) {
                        if profs.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::NoClosedProfiles,
                                format!("Skizze #{sid} enthält keine geschlossene Kontur"),
                            ));
                        } else if let Some(prof) = profs.first() {
                            if profs.len() > 1 {
                                self.diagnostics.push(FeatureDiagnostic::warning(
                                    feat.id,
                                    DiagCode::UnsupportedProfile,
                                    format!(
                                        "Skizze #{sid} enthält {} Konturen – MultiSketchLoft verwendet nur die erste Kontur",
                                        profs.len()
                                    ),
                                ));
                            }
                            let pts_2d = profile_to_polygon_2d(prof);
                            let pts_3d: Vec<[f64; 3]> = pts_2d
                                .into_iter()
                                .map(|[u, v]| frame.to_world(u, v).to_array())
                                .collect();
                            if pts_3d.len() >= 3 {
                                sections.push(pts_3d);
                            }
                        }
                    } else {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Skizze #{sid} nicht gefunden"),
                        ));
                    }
                }
                if sections.len() >= 2 {
                    match BrepSolid::loft_polygons(&sections, *ruled) {
                        Ok(loft) => {
                            let next_solid = match self.take_solid() {
                                None => Some(loft),
                                Some(prev) => match prev.fuse(&loft) {
                                    Ok(fused) => Some(fused),
                                    Err(e) => {
                                        self.diagnostics
                                            .push(FeatureDiagnostic::kernel(feat.id, &e));
                                        Some(prev)
                                    }
                                },
                            };
                            self.set_solid(next_solid);
                        }
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Multi-Loft benötigt mindestens 2 gültige Skizzen",
                    ));
                }
            }
            FeatureKind::ImportedStep { path } => match import_cad_file(path) {
                Ok(imported) => {
                    let next_solid = match self.take_solid() {
                        None => Some(imported),
                        Some(prev) => match prev.fuse(&imported) {
                            Ok(fused) => Some(fused),
                            Err(e) => {
                                self.diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e));
                                Some(prev)
                            }
                        },
                    };
                    self.set_solid(next_solid);
                }
                Err(e) => self
                    .diagnostics
                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
            },
            FeatureKind::SketchOnFace {
                face_id,
                face_signature,
                fallback_plane: _,
                sketch,
            } => {
                // Strict broken-reference policy: NEVER silently fall back to an arbitrary plane.
                // Mark this sketch as failed so downstream features skip while the last valid solid stays intact.
                if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper für Skizze auf Fläche – Referenz unterbrochen",
                    ));
                    self.failed_sketches.insert(feat.id);
                    return;
                }
                let res = self.resolve_faces_for_feature(
                    feat.id,
                    &[*face_id],
                    std::slice::from_ref(face_signature),
                );
                if let Some(&idx) = res.ambiguous.first() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::AmbiguousReference,
                        format!("Flächenreferenz #{idx} mehrdeutig – Skizze auf Fläche abgebrochen (bitte Fläche neu wählen)"),
                    ));
                    self.failed_sketches.insert(feat.id);
                    return;
                }
                if !res.missing.is_empty() || res.ids.is_empty() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        "Referenzierte Fläche nicht mehr vorhanden – Skizze auf Fläche abgebrochen (letzter gültiger Körper bleibt erhalten)",
                    ));
                    self.failed_sketches.insert(feat.id);
                    return;
                }
                for (idx, diff) in res.uncertain {
                    self.diagnostics.push(FeatureDiagnostic::warning(
                        feat.id,
                        DiagCode::ReferenceUncertain,
                        format!(
                            "Flächenreferenz #{idx} verschoben/unsicher (Abweichung {diff:.1})"
                        ),
                    ));
                }
                let resolved_id = res.ids[0];
                let Some(frame) = self
                    .current_solid
                    .as_ref()
                    .unwrap()
                    .planar_face_frame(resolved_id)
                else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        "Aufgelöste Referenzfläche ist nicht planar oder ungültig – Skizze auf Fläche abgebrochen",
                    ));
                    self.failed_sketches.insert(feat.id);
                    return;
                };

                let input_errs = sketch.validate_inputs();
                if !input_errs.is_empty() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        format!(
                            "Ungültige Eingaben in Skizze auf Fläche: {}",
                            input_errs.join("; ")
                        ),
                    ));
                    self.failed_sketches.insert(feat.id);
                    return;
                }

                let mut sk = sketch.clone();
                let report = sk.solve();
                let status = report.status;
                let redundant = report.redundant_equations;
                let max_res = report.max_residual;
                let conflicts = report.conflicting_constraints.clone();
                let red_ids = report.redundant_constraints.clone();
                self.sketch_reports.insert(feat.id, report);
                match status {
                    SolveStatus::Inconsistent => {
                        let cids: Vec<String> = conflicts.iter().map(|c| format!("#{c}")).collect();
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::SketchInconsistent,
                            format!(
                                "Skizze auf Fläche widersprüchlich (Bedingungen: {})",
                                if cids.is_empty() {
                                    "-".to_string()
                                } else {
                                    cids.join(", ")
                                }
                            ),
                        ));
                        self.failed_sketches.insert(feat.id);
                    }
                    SolveStatus::NotConverged => {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::SketchNotConverged,
                            format!(
                                "Skizze auf Fläche nicht konvergiert (Restfehler {:.4})",
                                max_res
                            ),
                        ));
                        self.failed_sketches.insert(feat.id);
                    }
                    SolveStatus::OverDefined => {
                        let red_suffix = if red_ids.is_empty() {
                            String::new()
                        } else {
                            let list: Vec<String> =
                                red_ids.iter().map(|id| format!("#{id}")).collect();
                            format!(" ({})", list.join(", "))
                        };
                        self.diagnostics.push(FeatureDiagnostic::warning(
                            feat.id,
                            DiagCode::SketchRedundant,
                            format!(
                                "Skizze auf Fläche enthält {redundant} redundante Bedingung(en){red_suffix}"
                            ),
                        ));
                        let profiles = sk.extract_profiles();
                        self.sketches.insert(feat.id, (frame, profiles));
                    }
                    SolveStatus::UnderDefined | SolveStatus::FullyDefined => {
                        let profiles = sk.extract_profiles();
                        self.sketches.insert(feat.id, (frame, profiles));
                    }
                }
            }
            FeatureKind::AsymmetricChamfer {
                edge_ids,
                edge_signatures,
                dist1_mm,
                dist2_mm,
            } => {
                if !valid_pos(*dist1_mm, 0.0) || !valid_pos(*dist2_mm, 0.0) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Beide Fasenabstände müssen endlich und > 0 mm sein",
                    ));
                } else if self.current_solid.is_some() {
                    let has_tnp = self
                        .tnp_edge_refs
                        .get(&feat.id)
                        .is_some_and(|v| !v.is_empty());
                    let target_ids = if !has_tnp && edge_signatures.is_empty() {
                        edge_ids.clone()
                    } else {
                        let res =
                            self.resolve_edges_for_feature(feat.id, edge_ids, edge_signatures);
                        if let Some(&idx) = res.ambiguous.first() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!("Kantenreferenz #{idx} mehrdeutig – bitte neu auswählen"),
                            ));
                            return;
                        }
                        if let Some(&idx) = res.missing.first() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Kantenreferenz #{idx} nicht mehr gefunden"),
                            ));
                            return;
                        }
                        for (idx, diff) in res.uncertain {
                            self.diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::ReferenceUncertain,
                                format!(
                                    "Asymmetrische Fasen-Kantenreferenz #{idx} mit Abweichung ({diff:.1} mm) aufgelöst"
                                ),
                            ));
                        }
                        res.ids
                    };
                    let chamfer_res = self.current_solid.as_ref().unwrap().chamfer_two_dist(
                        &target_ids,
                        *dist1_mm,
                        *dist2_mm,
                    );
                    match chamfer_res {
                        Ok(res) => self.set_solid(Some(res)),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper für asymmetrische Fase vorhanden",
                    ));
                }
            }
            FeatureKind::BooleanCombine {
                op,
                secondary_sketch_id,
                depth_mm,
                symmetric,
            } => {
                if !valid_pos(*depth_mm, 0.001) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Tiefe für Boolesche Operation muss endlich und > 0,001 mm sein",
                    ));
                } else if self.failed_sketches.contains(secondary_sketch_id) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!("Referenzierte Skizze #{secondary_sketch_id} ist fehlerhaft – Boolesche Operation übersprungen"),
                    ));
                } else if self.current_solid.is_none()
                    && matches!(op, BooleanOp::Cut | BooleanOp::Common)
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper für Boolesche Schnitt-/Schnittmengen-Operation vorhanden",
                    ));
                } else if let Some((frame, profiles)) =
                    self.sketches.get(secondary_sketch_id).cloned()
                {
                    if profiles.is_empty() {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoClosedProfiles,
                            "Skizze für Boolesche Operation hat kein geschlossenes Profil",
                        ));
                    } else {
                        let (sec_parts, errs) =
                            extrude_profiles_nested(frame, &profiles, *depth_mm, *symmetric);
                        for e in errs {
                            self.diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                        }
                        let mut sec_iter = sec_parts.into_iter();
                        if let Some(mut sec_solid) = sec_iter.next() {
                            for extra in sec_iter {
                                match sec_solid.fuse(&extra) {
                                    Ok(fused) => sec_solid = fused,
                                    Err(e) => self
                                        .diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                }
                            }
                            if let Some(base) = self.take_solid() {
                                let res = match op {
                                    BooleanOp::Fuse => base.fuse(&sec_solid),
                                    BooleanOp::Cut => base.cut(&sec_solid),
                                    BooleanOp::Common => base.intersect(&sec_solid),
                                };
                                match res {
                                    Ok(out) => self.set_solid(Some(out)),
                                    Err(e) => {
                                        self.diagnostics
                                            .push(FeatureDiagnostic::kernel(feat.id, &e));
                                        self.restore_solid_unchanged(base);
                                    }
                                }
                            } else {
                                self.set_solid(Some(sec_solid));
                            }
                        }
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!("Skizze #{secondary_sketch_id} nicht gefunden"),
                    ));
                }
            }
            FeatureKind::RevolveCut {
                sketch_id,
                angle_deg,
            } => {
                if !angle_deg.is_finite() || angle_deg.abs() <= 0.01 || angle_deg.abs() > 360.0 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Rotationswinkel muss endlich zwischen 0,01° und 360° liegen",
                    ));
                } else if self.failed_sketches.contains(sketch_id) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!(
                            "Referenzierte Skizze #{sketch_id} ist fehlerhaft – Feature übersprungen"
                        ),
                    ));
                } else if let Some((frame, profiles)) = self.sketches.get(sketch_id).cloned() {
                    if profiles.is_empty() {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoClosedProfiles,
                            "Skizze enthält keine geschlossene Kontur",
                        ));
                    } else if let Some(base) = self.take_solid() {
                        let mut acc = base;
                        for prof in &profiles {
                            let poly = profile_to_polygon_2d(prof);
                            if poly.len() < 3 {
                                self.diagnostics.push(FeatureDiagnostic::warning(
                                    feat.id,
                                    DiagCode::UnsupportedProfile,
                                    "Rotationsschnitt benötigt geschlossenes Profil mit >= 3 Punkten",
                                ));
                                continue;
                            }
                            match BrepSolid::revolve_polygon(
                                frame,
                                &poly,
                                frame.origin,
                                frame.v_axis,
                                *angle_deg,
                            ) {
                                Ok(tool) => match acc.cut(&tool) {
                                    Ok(cut_res) => acc = cut_res,
                                    Err(e) => self
                                        .diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                },
                                Err(e) => self
                                    .diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
                            }
                        }
                        self.set_solid(Some(acc));
                    } else {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoBaseBody,
                            "Kein Grundkörper für Rotationsschnitt vorhanden",
                        ));
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!("Referenzierte Skizze #{sketch_id} nicht gefunden"),
                    ));
                }
            }
            FeatureKind::SweepProfile {
                sketch_id,
                spine_points,
                spine_sketch_3d_id,
                cut,
            } => {
                let resolved_spines: Option<(Vec<Vec<[f64; 3]>>, bool)> = if let Some(s3d_id) =
                    spine_sketch_3d_id
                {
                    if self.failed_sketches_3d.contains(s3d_id) {
                        self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!(
                                    "Referenzierte 3D-Skizze #{s3d_id} ist fehlerhaft – Feature übersprungen"
                                ),
                            ));
                        None
                    } else if let Some(s3d) = self.sketches_3d.get(s3d_id).cloned() {
                        let polylines: Vec<Vec<[f64; 3]>> = s3d
                            .sample_spine_polylines(12)
                            .into_iter()
                            .filter(|p| {
                                p.len() >= 2
                                    && p.iter().all(|pt| pt.iter().all(|c| valid_coord(*c)))
                            })
                            .collect();
                        if polylines.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::InvalidParameter,
                                    format!(
                                        "Referenzierte 3D-Skizze #{s3d_id} enthält keine gültige 3D-Leitkurve"
                                    ),
                                ));
                            None
                        } else {
                            Some((polylines, true))
                        }
                    } else {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte 3D-Skizze #{s3d_id} nicht gefunden"),
                        ));
                        None
                    }
                } else if spine_points.len() < 2
                    || spine_points
                        .iter()
                        .any(|p| !p.iter().all(|c| valid_coord(*c)))
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Profil-Sweep benötigt mindestens 2 gültige Leitkurven-Punkte",
                    ));
                    None
                } else {
                    Some((vec![spine_points.clone()], false))
                };

                if let Some((spines, use_bspline)) = resolved_spines {
                    if *cut && self.current_solid.is_none() {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoBaseBody,
                            "Kein Grundkörper für Sweep-Schnitt vorhanden",
                        ));
                    } else if self.failed_sketches.contains(sketch_id) {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!(
                                "Referenzierte Skizze #{sketch_id} ist fehlerhaft – Feature übersprungen"
                            ),
                        ));
                    } else if let Some((_frame, profiles)) = self.sketches.get(sketch_id).cloned() {
                        if profiles.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::NoClosedProfiles,
                                "Skizze enthält keine geschlossene Kontur",
                            ));
                        } else {
                            for prof in &profiles {
                                let poly = profile_to_polygon_2d(prof);
                                if poly.len() < 3 {
                                    self.diagnostics.push(FeatureDiagnostic::warning(
                                        feat.id,
                                        DiagCode::UnsupportedProfile,
                                        "Profil-Sweep benötigt geschlossenes Profil mit >= 3 Punkten",
                                    ));
                                    continue;
                                }
                                for spine in &spines {
                                    let eff_spine = if *cut {
                                        extend_sweep_cutter_spine(spine, 0.5)
                                    } else {
                                        spine.clone()
                                    };
                                    let sweep_res = if use_bspline {
                                        BrepSolid::sweep_polygon_bspline(&eff_spine, &poly)
                                    } else {
                                        BrepSolid::sweep_polygon(&eff_spine, &poly)
                                    };
                                    match sweep_res {
                                        Ok(swept) => {
                                            let next_solid = match self.take_solid() {
                                                None => Some(swept),
                                                Some(prev) => {
                                                    let op_res = if *cut {
                                                        prev.cut(&swept)
                                                    } else {
                                                        prev.fuse(&swept)
                                                    };
                                                    match op_res {
                                                        Ok(res) => Some(res),
                                                        Err(e) => {
                                                            self.diagnostics.push(
                                                                FeatureDiagnostic::kernel(
                                                                    feat.id, &e,
                                                                ),
                                                            );
                                                            Some(prev)
                                                        }
                                                    }
                                                }
                                            };
                                            self.set_solid(next_solid);
                                        }
                                        Err(e) => self
                                            .diagnostics
                                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                    }
                                }
                            }
                        }
                    } else {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Skizze #{sketch_id} nicht gefunden"),
                        ));
                    }
                }
            }
            FeatureKind::Thread {
                face_id,
                face_signature,
                plane,
                x_mm,
                y_mm,
                designation,
                nominal_dia_mm,
                pitch_mm,
                length_mm,
                through_all,
                is_internal,
                left_hand,
                modeled_3d,
                add_chamfer_lead,
            } => {
                if !plane.is_valid()
                    || !valid_coord(*x_mm)
                    || !valid_coord(*y_mm)
                    || !nominal_dia_mm.is_finite()
                    || *nominal_dia_mm < 1.5
                    || *nominal_dia_mm > MAX_CAD_DIM_MM
                    || !pitch_mm.is_finite()
                    || *pitch_mm < 0.25
                    || *pitch_mm >= *nominal_dia_mm * 0.45
                    || (!*through_all
                        && (!length_mm.is_finite()
                            || *length_mm < *pitch_mm * 0.5
                            || *length_mm > 500.0))
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Gewindeparameter (Nenndurchmesser >= 1,5 mm, Steigung, Länge) ungültig",
                    ));
                } else if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                } else {
                    let resolved_cyl =
                        self.resolve_target_cylinder(feat.id, *face_id, face_signature.as_ref());
                    if let Ok(cyl_opt) = resolved_cyl {
                        if let Some(base) = self.take_solid() {
                            let (resolved_fid, start_origin, axis_dir, eff_len, eff_internal) =
                                if let Some(cyl) = cyl_opt {
                                    let span = (cyl.t_max - cyl.t_min).max(*pitch_mm * 0.5);
                                    let len = if *through_all || *length_mm <= 0.0 {
                                        span.clamp(*pitch_mm * 0.5, 500.0)
                                    } else {
                                        (*length_mm).min(span).clamp(*pitch_mm * 0.5, 500.0)
                                    };
                                    let start = [
                                        cyl.axis_ref[0] + cyl.axis_dir[0] * cyl.t_min,
                                        cyl.axis_ref[1] + cyl.axis_dir[1] * cyl.t_min,
                                        cyl.axis_ref[2] + cyl.axis_dir[2] * cyl.t_min,
                                    ];
                                    (cyl.face_id, start, cyl.axis_dir, len, cyl.is_internal)
                                } else {
                                    let frame = plane.to_frame();
                                    let world_pt = frame.to_world(*x_mm, *y_mm).to_array();
                                    let n = frame.normal;
                                    let (start, len) = if *through_all {
                                        let (t_lo, t_hi) =
                                            solid_axial_bounds_along(&base, world_pt, n);
                                        (
                                            [
                                                world_pt[0] + n[0] * t_lo,
                                                world_pt[1] + n[1] * t_lo,
                                                world_pt[2] + n[2] * t_lo,
                                            ],
                                            (t_hi - t_lo).clamp(*pitch_mm * 0.5, 500.0),
                                        )
                                    } else {
                                        (world_pt, (*length_mm).clamp(*pitch_mm * 0.5, 500.0))
                                    };
                                    (*face_id, start, n, len, *is_internal)
                                };

                            let mut acc = base;
                            let mut thread_ok = true;
                            let mut body_mutated = false;
                            if *modeled_3d {
                                match acc.apply_helical_thread(
                                    start_origin,
                                    axis_dir,
                                    *nominal_dia_mm,
                                    *pitch_mm,
                                    eff_len,
                                    eff_internal,
                                    *left_hand,
                                ) {
                                    Ok(res) => {
                                        self.step_tnp_on_solid(feat.id, true, &res);
                                        acc = res;
                                        body_mutated = true;
                                    }
                                    Err(e) => {
                                        thread_ok = false;
                                        self.diagnostics
                                            .push(FeatureDiagnostic::kernel(feat.id, &e));
                                    }
                                }
                                if thread_ok && *add_chamfer_lead && eff_internal {
                                    let csk_depth = (0.5 * *pitch_mm).max(0.25);
                                    let r_maj = 0.5 * *nominal_dia_mm;
                                    let r_core = (r_maj - 0.5 * *pitch_mm).max(0.2);
                                    if let Some(lead_frame) =
                                        plane_frame_from_axis(start_origin, axis_dir)
                                    {
                                        if let Ok(cone) = BrepSolid::loft_circles(
                                            lead_frame,
                                            &[-0.15, csk_depth],
                                            &[r_maj + 0.15, r_core],
                                            true,
                                        ) {
                                            match acc.cut(&cone) {
                                                Ok(cut_res) => {
                                                    self.step_tnp_on_solid(feat.id, true, &cut_res);
                                                    acc = cut_res;
                                                    body_mutated = true;
                                                }
                                                Err(e) => self.diagnostics.push(
                                                    FeatureDiagnostic::warning(
                                                        feat.id,
                                                        DiagCode::Kernel,
                                                        format!("Gewindefase fehlgeschlagen: {e}"),
                                                    ),
                                                ),
                                            }
                                        }
                                    }
                                }
                            }

                            if thread_ok {
                                let core_dia = lookup_thread_spec(designation)
                                    .map(|s| s.core_drill_mm)
                                    .unwrap_or((*nominal_dia_mm - *pitch_mm).max(0.5));
                                let mid_origin = [
                                    start_origin[0] + axis_dir[0] * (0.5 * eff_len),
                                    start_origin[1] + axis_dir[1] * (0.5 * eff_len),
                                    start_origin[2] + axis_dir[2] * (0.5 * eff_len),
                                ];
                                self.explicit_threads.push(DetectedThread::explicit(
                                    resolved_fid,
                                    designation,
                                    *nominal_dia_mm,
                                    *pitch_mm,
                                    core_dia,
                                    eff_len,
                                    mid_origin,
                                    axis_dir,
                                    eff_internal,
                                    *left_hand,
                                    *modeled_3d,
                                ));
                            }
                            if body_mutated {
                                self.set_solid(Some(acc));
                            } else {
                                self.restore_solid_unchanged(acc);
                            }
                        }
                    }
                }
            }
            FeatureKind::Knurl {
                face_id,
                face_signature,
                plane,
                pattern,
                pitch_mm,
                length_mm,
                offset_mm,
                depth_mm,
                modeled_3d,
            } => {
                if !plane.is_valid()
                    || !pitch_mm.is_finite()
                    || *pitch_mm < 0.3
                    || *pitch_mm > MAX_CAD_DIM_MM
                    || !depth_mm.is_finite()
                    || *depth_mm <= 0.05
                    || *depth_mm > MAX_CAD_DIM_MM
                    || !length_mm.is_finite()
                    || *length_mm < 0.0
                    || *length_mm > MAX_CAD_DIM_MM
                    || !valid_coord(*offset_mm)
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Rändel-Parameter (Teilung >= 0,3 mm, Tiefe > 0,05 mm, Länge/Versatz) ungültig",
                    ));
                } else if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                } else {
                    let resolved_cyl =
                        self.resolve_target_cylinder(feat.id, *face_id, face_signature.as_ref());
                    if let Ok(cyl_opt) = resolved_cyl {
                        if let Some(base) = self.take_solid() {
                            let (resolved_fid, start_origin, axis_dir, dia_mm, eff_len) =
                                if let Some(cyl) = cyl_opt {
                                    let span = (cyl.t_max - cyl.t_min).max(1.0);
                                    let len = if *length_mm > 0.0 {
                                        *length_mm
                                    } else {
                                        (span - *offset_mm).max(1.0)
                                    };
                                    let t0 = cyl.t_min + *offset_mm;
                                    let start = [
                                        cyl.axis_ref[0] + cyl.axis_dir[0] * t0,
                                        cyl.axis_ref[1] + cyl.axis_dir[1] * t0,
                                        cyl.axis_ref[2] + cyl.axis_dir[2] * t0,
                                    ];
                                    (cyl.face_id, start, cyl.axis_dir, 2.0 * cyl.radius_mm, len)
                                } else {
                                    let frame = plane.to_frame();
                                    let n = frame.normal;
                                    let (t_lo, t_hi) =
                                        solid_axial_bounds_along(&base, frame.origin, n);
                                    let t0 = t_lo + *offset_mm;
                                    let start = [
                                        frame.origin[0] + n[0] * t0,
                                        frame.origin[1] + n[1] * t0,
                                        frame.origin[2] + n[2] * t0,
                                    ];
                                    let len = if *length_mm > 0.0 {
                                        *length_mm
                                    } else {
                                        (t_hi - t_lo - *offset_mm).max(1.0)
                                    };
                                    let dia = estimate_bbox_cross_dia(&base, n);
                                    (*face_id, start, n, dia, len)
                                };

                            let mut acc = base;
                            let mut body_mutated = false;
                            if *modeled_3d {
                                let clamped_depth = (*depth_mm).min(dia_mm * 0.19).max(0.06);
                                match acc.apply_knurl(
                                    start_origin,
                                    axis_dir,
                                    dia_mm,
                                    eff_len.max(1.0),
                                    *pitch_mm,
                                    clamped_depth,
                                    pattern.to_kernel_code(),
                                ) {
                                    Ok(res) => {
                                        self.step_tnp_on_solid(feat.id, true, &res);
                                        acc = res;
                                        body_mutated = true;
                                    }
                                    Err(e) => self
                                        .diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                }
                            }
                            let mid_origin = [
                                start_origin[0] + axis_dir[0] * (0.5 * eff_len),
                                start_origin[1] + axis_dir[1] * (0.5 * eff_len),
                                start_origin[2] + axis_dir[2] * (0.5 * eff_len),
                            ];
                            self.detected_knurls.push(DetectedKnurl::new(
                                resolved_fid,
                                *pattern,
                                *pitch_mm,
                                dia_mm,
                                eff_len,
                                mid_origin,
                                axis_dir,
                            ));
                            if body_mutated {
                                self.set_solid(Some(acc));
                            } else {
                                self.restore_solid_unchanged(acc);
                            }
                        }
                    }
                }
            }
            FeatureKind::Groove {
                face_id,
                face_signature,
                plane,
                offset_mm,
                width_mm,
                depth_mm,
                is_internal,
            } => {
                if !plane.is_valid()
                    || !valid_coord(*offset_mm)
                    || !width_mm.is_finite()
                    || *width_mm < 0.1
                    || *width_mm > MAX_CAD_DIM_MM
                    || !depth_mm.is_finite()
                    || *depth_mm < 0.05
                    || *depth_mm > MAX_CAD_DIM_MM
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Einstich-Parameter (Breite >= 0,1 mm, Tiefe >= 0,05 mm, Versatz) ungültig",
                    ));
                } else if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkörper vorhanden",
                    ));
                } else {
                    let resolved_cyl =
                        self.resolve_target_cylinder(feat.id, *face_id, face_signature.as_ref());
                    if let Ok(cyl_opt) = resolved_cyl {
                        if let Some(base) = self.take_solid() {
                            let (center, axis_dir, base_dia, eff_internal) =
                                if let Some(cyl) = cyl_opt {
                                    let t_mid = 0.5 * (cyl.t_min + cyl.t_max) + *offset_mm;
                                    let ctr = [
                                        cyl.axis_ref[0] + cyl.axis_dir[0] * t_mid,
                                        cyl.axis_ref[1] + cyl.axis_dir[1] * t_mid,
                                        cyl.axis_ref[2] + cyl.axis_dir[2] * t_mid,
                                    ];
                                    (ctr, cyl.axis_dir, 2.0 * cyl.radius_mm, cyl.is_internal)
                                } else {
                                    let frame = plane.to_frame();
                                    let n = frame.normal;
                                    let ctr = [
                                        frame.origin[0] + n[0] * *offset_mm,
                                        frame.origin[1] + n[1] * *offset_mm,
                                        frame.origin[2] + n[2] * *offset_mm,
                                    ];
                                    let dia = estimate_bbox_cross_dia(&base, n);
                                    (ctr, n, dia, *is_internal)
                                };

                            let mut acc = base;
                            match acc.apply_revolved_groove(
                                center,
                                axis_dir,
                                base_dia,
                                *width_mm,
                                *depth_mm,
                                eff_internal,
                            ) {
                                Ok(res) => acc = res,
                                Err(e) => self
                                    .diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
                            }
                            self.set_solid(Some(acc));
                        }
                    }
                }
            }
            FeatureKind::DeleteFace {
                face_ids,
                face_signatures,
            } => {
                if face_ids.is_empty() && face_signatures.is_empty() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Flaeche loeschen erfordert mindestens eine ausgewaehlte Flaeche",
                    ));
                } else if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkoerper vorhanden",
                    ));
                } else {
                    let has_tnp = self
                        .tnp_face_refs
                        .get(&feat.id)
                        .is_some_and(|v| !v.is_empty());
                    let target_ids = if has_tnp || !face_signatures.is_empty() {
                        let res =
                            self.resolve_faces_for_feature(feat.id, face_ids, face_signatures);
                        if let Some(&idx) = res.ambiguous.first() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Flaechenreferenz #{idx} mehrdeutig – bitte neu auswaehlen"
                                ),
                            ));
                            return;
                        }
                        if let Some(&idx) = res.missing.first() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Flaechenreferenz #{idx} nicht mehr gefunden"),
                            ));
                            return;
                        }
                        if res.ids.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                "Referenzierte Flaechen nicht mehr gefunden",
                            ));
                            return;
                        }
                        for (idx, diff) in res.uncertain {
                            self.diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::ReferenceUncertain,
                                format!("Flaechenreferenz #{idx} unsicher (Abweichung {diff:.1})"),
                            ));
                        }
                        res.ids
                    } else {
                        if face_ids.contains(&0) {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                "Flaechen-IDs muessen 1-basiert sein",
                            ));
                            return;
                        }
                        face_ids.clone()
                    };

                    let res = self
                        .current_solid
                        .as_ref()
                        .unwrap()
                        .delete_faces(&target_ids);
                    match res {
                        Ok(healed) => self.set_solid(Some(healed)),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
            }
            FeatureKind::MoveFace {
                face_id,
                face_signature,
                offset_mm,
            } => {
                if !offset_mm.is_finite() || offset_mm.abs() < 1e-4 || offset_mm.abs() > 1e5 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Versatz muss endlich sein und betragsmaessig zwischen 0,0001 mm und 100000 mm liegen",
                    ));
                } else if face_signature.is_none() && *face_id == 0 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Flaeche verschieben erfordert eine gueltige Flaechenreferenz",
                    ));
                } else if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkoerper vorhanden",
                    ));
                } else {
                    let has_tnp = self
                        .tnp_face_refs
                        .get(&feat.id)
                        .is_some_and(|v| !v.is_empty());
                    let target_id = if has_tnp || face_signature.is_some() {
                        let sigs: Vec<FaceSignature> = face_signature.iter().cloned().collect();
                        let res = self.resolve_faces_for_feature(feat.id, &[*face_id], &sigs);
                        if !res.ambiguous.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                "Flaechenreferenz mehrdeutig – bitte neu auswaehlen",
                            ));
                            return;
                        }
                        if !res.missing.is_empty() || res.ids.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                "Referenzierte Flaeche nicht mehr gefunden",
                            ));
                            return;
                        }
                        for (idx, diff) in res.uncertain {
                            self.diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::ReferenceUncertain,
                                format!("Flaechenreferenz #{idx} unsicher (Abweichung {diff:.1})"),
                            ));
                        }
                        res.ids[0]
                    } else {
                        *face_id
                    };

                    let res = self
                        .current_solid
                        .as_ref()
                        .unwrap()
                        .move_face(target_id, *offset_mm);
                    match res {
                        Ok(moved) => self.set_solid(Some(moved)),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
            }
            FeatureKind::SplitFace {
                face_id,
                face_signature,
                plane,
                plane_feature_id,
            } => {
                if face_signature.is_none() && *face_id == 0 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Flaeche teilen erfordert eine gueltige Flaechenreferenz",
                    ));
                } else if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkoerper vorhanden",
                    ));
                } else {
                    let frame = if let Some(pid) = plane_feature_id {
                        if self.failed_ref_planes.contains(pid) {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Referenzierte Bezugsebene #{pid} ist fehlerhaft"),
                            ));
                            return;
                        } else if let Some(&rf) = self.ref_planes.get(pid) {
                            rf
                        } else {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Referenzierte Bezugsebene #{pid} nicht gefunden"),
                            ));
                            return;
                        }
                    } else {
                        if !plane.is_valid() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                "Teilungsebene enthaelt ungueltigen Versatz oder Winkel",
                            ));
                            return;
                        }
                        plane.to_frame()
                    };

                    let target_id = if let Some(sig) = face_signature {
                        let res = {
                            let mesh = self.get_or_build_resolve_mesh().unwrap();
                            resolve_faces(mesh, &[*face_id], std::slice::from_ref(sig))
                        };
                        if !res.ambiguous.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                "Flaechenreferenz mehrdeutig – bitte neu auswaehlen",
                            ));
                            return;
                        }
                        if !res.missing.is_empty() || res.ids.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                "Referenzierte Flaeche nicht mehr gefunden",
                            ));
                            return;
                        }
                        for (idx, diff) in res.uncertain {
                            self.diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::ReferenceUncertain,
                                format!("Flaechenreferenz #{idx} unsicher (Abweichung {diff:.1})"),
                            ));
                        }
                        res.ids[0]
                    } else {
                        *face_id
                    };

                    let res = self
                        .current_solid
                        .as_ref()
                        .unwrap()
                        .split_face(target_id, &frame);
                    match res {
                        Ok(split) => self.set_solid(Some(split)),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
            }
            FeatureKind::DeepHeal => {
                if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkoerper vorhanden",
                    ));
                } else {
                    let res = self.current_solid.as_ref().unwrap().deep_heal();
                    match res {
                        Ok((healed, report)) => {
                            self.last_heal_report = Some(report);
                            self.set_solid(Some(healed));
                        }
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
            }
            FeatureKind::SheetMetal { part } => match crate::sheet_metal::build_bent_3d_solid(part)
            {
                Ok(sheet_solid) => {
                    let next_solid = match self.take_solid() {
                        None => Some(sheet_solid),
                        Some(prev) => match prev.fuse(&sheet_solid) {
                            Ok(fused) => Some(fused),
                            Err(e) => {
                                self.diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e));
                                Some(prev)
                            }
                        },
                    };
                    self.set_solid(next_solid);
                }
                Err(msg) => {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        msg,
                    ));
                }
            },
            FeatureKind::TextEngrave {
                text,
                plane,
                plane_feature_id,
                face_id,
                face_signature,
                height_mm,
                depth_mm,
                spacing_mm,
                emboss,
            } => {
                if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkoerper fuer 3D-Gravur vorhanden",
                    ));
                    return;
                }
                if text.trim().is_empty() || text.len() > 64 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Gravurtext darf nicht leer sein und maximal 64 Bytes lang sein",
                    ));
                    return;
                }
                if !height_mm.is_finite() || !(1.0..=500.0).contains(height_mm) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Texthoehe muss endlich zwischen 1,0 mm und 500,0 mm liegen",
                    ));
                    return;
                }
                if !depth_mm.is_finite() || !(0.05..=50.0).contains(depth_mm) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Gravurtiefe muss endlich zwischen 0,05 mm und 50,0 mm liegen",
                    ));
                    return;
                }
                if !spacing_mm.is_finite() || !(0.0..=500.0).contains(spacing_mm) {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Zeichenabstand muss endlich zwischen 0,0 mm und 500,0 mm liegen",
                    ));
                    return;
                }

                let frame = if face_signature.is_some() || face_id.is_some_and(|id| id > 0) {
                    let target_id = if let Some(sig) = face_signature {
                        let res = {
                            let mesh = self.get_or_build_resolve_mesh().unwrap();
                            resolve_faces(mesh, &[face_id.unwrap_or(0)], std::slice::from_ref(sig))
                        };
                        if !res.ambiguous.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                "Flaechenreferenz fuer 3D-Gravur mehrdeutig – bitte neu auswaehlen",
                            ));
                            return;
                        }
                        if !res.missing.is_empty() || res.ids.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                "Referenzierte Flaeche fuer 3D-Gravur nicht mehr gefunden",
                            ));
                            return;
                        }
                        for (idx, diff) in res.uncertain {
                            self.diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::ReferenceUncertain,
                                format!("Flaechenreferenz #{idx} unsicher (Abweichung {diff:.1})"),
                            ));
                        }
                        res.ids[0]
                    } else {
                        face_id.unwrap()
                    };
                    let Some(face_frame) = self
                        .current_solid
                        .as_ref()
                        .unwrap()
                        .planar_face_frame(target_id)
                    else {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            "Referenzierte Flaeche fuer 3D-Gravur ist nicht planar oder ungueltig",
                        ));
                        return;
                    };
                    face_frame
                } else if let Some(pid) = plane_feature_id {
                    if self.failed_ref_planes.contains(pid) {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Bezugsebene #{pid} ist fehlerhaft"),
                        ));
                        return;
                    } else if let Some(&rf) = self.ref_planes.get(pid) {
                        rf
                    } else {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Bezugsebene #{pid} nicht gefunden"),
                        ));
                        return;
                    }
                } else {
                    if !plane.is_valid() {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Gravurebene enthaelt ungueltigen Versatz oder Winkel",
                        ));
                        return;
                    }
                    plane.to_frame()
                };

                let res = self.current_solid.as_ref().unwrap().engrave_text_on_frame(
                    &frame,
                    text,
                    *height_mm,
                    *depth_mm,
                    *spacing_mm,
                    *emboss,
                );
                match res {
                    Ok(updated) => self.set_solid(Some(updated)),
                    Err(e) => self
                        .diagnostics
                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                }
            }
            FeatureKind::ThickenSurface {
                face_id,
                face_signature,
                thickness_mm,
                both_sides,
            } => {
                if !thickness_mm.is_finite() || *thickness_mm <= 1e-4 || *thickness_mm > 1e6 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Wanddicke zum Aufdicken muss endlich und > 0,0001 mm sein",
                    ));
                } else if face_signature.is_none() && *face_id == 0 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Flaeche aufdicken erfordert eine gueltige Flaechenreferenz",
                    ));
                } else if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkoerper vorhanden",
                    ));
                } else {
                    let has_tnp = self
                        .tnp_face_refs
                        .get(&feat.id)
                        .is_some_and(|v| !v.is_empty());
                    let target_id = if has_tnp || face_signature.is_some() {
                        let sigs: Vec<FaceSignature> = face_signature.iter().cloned().collect();
                        let res = self.resolve_faces_for_feature(feat.id, &[*face_id], &sigs);
                        if !res.ambiguous.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                "Flaechenreferenz mehrdeutig – bitte neu auswaehlen",
                            ));
                            return;
                        }
                        if !res.missing.is_empty() || res.ids.is_empty() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                "Referenzierte Flaeche nicht mehr gefunden",
                            ));
                            return;
                        }
                        for (idx, diff) in res.uncertain {
                            self.diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::ReferenceUncertain,
                                format!("Flaechenreferenz #{idx} unsicher (Abweichung {diff:.1})"),
                            ));
                        }
                        res.ids[0]
                    } else {
                        *face_id
                    };

                    let res = self.current_solid.as_ref().unwrap().thicken_face(
                        target_id,
                        *thickness_mm,
                        *both_sides,
                    );
                    match res {
                        Ok(thickened) => self.set_solid(Some(thickened)),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
            }
            FeatureKind::FillPatch {
                boundary_3d,
                thickness_mm,
            } => match BrepSolid::fill_boundary_patch(boundary_3d, *thickness_mm) {
                Ok(patch) => {
                    let next_solid = match self.take_solid() {
                        None => Some(patch),
                        Some(prev) => match prev.fuse(&patch) {
                            Ok(fused) => Some(fused),
                            Err(e) => {
                                self.diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e));
                                Some(prev)
                            }
                        },
                    };
                    self.set_solid(next_solid);
                }
                Err(e) => self
                    .diagnostics
                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
            },
            FeatureKind::SheetBaseFlange {
                base_width_mm,
                base_depth_mm,
                params,
            } => {
                let sm = crate::sheet_metal::SheetMetalPart {
                    name: feat.name.clone(),
                    params: *params,
                    base_width_mm: *base_width_mm,
                    base_depth_mm: *base_depth_mm,
                    flanges: Vec::new(),
                    holes: Vec::new(),
                };
                match crate::sheet_metal::build_bent_3d_solid(&sm) {
                    Ok(solid) => {
                        self.active_sheet_metal = Some(sm);
                        self.set_solid(Some(solid));
                    }
                    Err(msg) => self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        msg,
                    )),
                }
            }
            FeatureKind::SheetEdgeFlange { flange } => {
                let Some(mut sm) = self.active_sheet_metal.clone() else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Blech-Kantenlasche erfordert einen vorherigen Blech-Basisflansch",
                    ));
                    return;
                };
                sm.flanges.push(flange.clone());
                match crate::sheet_metal::build_bent_3d_solid(&sm) {
                    Ok(solid) => {
                        self.active_sheet_metal = Some(sm);
                        self.set_solid(Some(solid));
                    }
                    Err(msg) => self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        msg,
                    )),
                }
            }
            FeatureKind::SheetUnfold { unfolded } => {
                let Some(ref sm) = self.active_sheet_metal else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Blech-Abwicklung erfordert einen vorherigen Blech-Basisflansch",
                    ));
                    return;
                };
                if *unfolded {
                    match crate::sheet_metal::compute_flat_pattern(sm) {
                        Ok(fp) => {
                            let pts: Vec<[f64; 2]> = fp.outer_contour.clone();
                            match BrepSolid::extrude_polygon(
                                PlaneFrame::top(),
                                &pts,
                                sm.params.thickness_mm,
                                false,
                            ) {
                                Ok(flat_solid) => self.set_solid(Some(flat_solid)),
                                Err(e) => self
                                    .diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
                            }
                        }
                        Err(msg) => self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            msg,
                        )),
                    }
                } else {
                    match crate::sheet_metal::build_bent_3d_solid(sm) {
                        Ok(bent) => self.set_solid(Some(bent)),
                        Err(msg) => self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            msg,
                        )),
                    }
                }
            }
        }
    }

    fn resolve_target_cylinder(
        &mut self,
        feat_id: FeatureId,
        face_id: u32,
        face_signature: Option<&FaceSignature>,
    ) -> Result<Option<ResolvedCylinder>, ()> {
        if face_id == 0 && face_signature.is_none() {
            return Ok(None);
        }
        let mut pending_uncertain: Vec<(usize, f64)> = Vec::new();
        let target_id = if let Some(sig) = face_signature {
            let res = {
                let Some(mesh) = self.get_or_build_resolve_mesh() else {
                    return Ok(None);
                };
                resolve_faces(mesh, &[face_id], std::slice::from_ref(sig))
            };
            if !res.ambiguous.is_empty() {
                self.diagnostics.push(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::AmbiguousReference,
                    "Mehrdeutige Zylinderflächen-Referenz",
                ));
                return Err(());
            }
            if !res.missing.is_empty() || res.ids.is_empty() {
                self.diagnostics.push(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::MissingReference,
                    "Referenzierte Zylinderfläche nicht mehr vorhanden",
                ));
                return Err(());
            }
            pending_uncertain = res.uncertain;
            res.ids[0]
        } else {
            face_id
        };
        for (idx, diff) in pending_uncertain {
            self.diagnostics.push(FeatureDiagnostic::warning(
                feat_id,
                DiagCode::ReferenceUncertain,
                format!("Zylinderflächen-Referenz #{idx} mit Abweichung ({diff:.1} mm) aufgelöst"),
            ));
        }

        let Some(mesh) = self.get_or_build_resolve_mesh() else {
            return Ok(None);
        };
        let Some(f) = mesh.faces.iter().find(|f| f.id == target_id) else {
            if face_signature.is_some() {
                self.diagnostics.push(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::MissingReference,
                    format!("Zylinderfläche #{target_id} nicht gefunden"),
                ));
                return Err(());
            }
            return Ok(None);
        };
        if !(f.is_cylindrical || f.surface_type == SurfaceKind::Cylinder) {
            if face_signature.is_some() {
                self.diagnostics.push(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::InvalidParameter,
                    format!("Aufgelöste Fläche #{target_id} ist keine Zylinderfläche"),
                ));
                return Err(());
            }
            return Ok(None);
        }
        let Some((axis_ref, axis_dir, t_min, t_max)) =
            threads::cylinder_face_axial_interval(f, mesh)
        else {
            return Ok(None);
        };
        Ok(Some(ResolvedCylinder {
            face_id: f.id,
            radius_mm: f.radius_mm,
            is_internal: f.is_internal,
            axis_ref,
            axis_dir,
            t_min,
            t_max,
        }))
    }
}

struct ResolvedCylinder {
    face_id: u32,
    radius_mm: f64,
    is_internal: bool,
    axis_ref: [f64; 3],
    axis_dir: [f64; 3],
    t_min: f64,
    t_max: f64,
}

fn solid_axial_bounds_along(solid: &BrepSolid, origin: [f64; 3], dir: [f64; 3]) -> (f64, f64) {
    let mp = solid.mass_properties();
    let xs = [mp.bbox_min[0], mp.bbox_max[0]];
    let ys = [mp.bbox_min[1], mp.bbox_max[1]];
    let zs = [mp.bbox_min[2], mp.bbox_max[2]];
    let len = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
    if len < 1e-9 {
        return (0.0, 10.0);
    }
    let u = [dir[0] / len, dir[1] / len, dir[2] / len];
    let mut t_lo = f64::INFINITY;
    let mut t_hi = f64::NEG_INFINITY;
    for &x in &xs {
        for &y in &ys {
            for &z in &zs {
                let t = (x - origin[0]) * u[0] + (y - origin[1]) * u[1] + (z - origin[2]) * u[2];
                t_lo = t_lo.min(t);
                t_hi = t_hi.max(t);
            }
        }
    }
    if t_lo.is_finite() && t_hi.is_finite() && t_hi > t_lo {
        (t_lo, t_hi)
    } else {
        (0.0, 10.0)
    }
}

fn estimate_bbox_cross_dia(solid: &BrepSolid, axis_dir: [f64; 3]) -> f64 {
    let mp = solid.mass_properties();
    let ext = [
        (mp.bbox_max[0] - mp.bbox_min[0]).abs(),
        (mp.bbox_max[1] - mp.bbox_min[1]).abs(),
        (mp.bbox_max[2] - mp.bbox_min[2]).abs(),
    ];
    let mut sum = 0.0;
    let mut cnt = 0.0;
    for k in 0..3 {
        if axis_dir[k].abs() < 0.7 {
            sum += ext[k];
            cnt += 1.0;
        }
    }
    if cnt > 0.0 {
        (sum / cnt).max(3.0)
    } else {
        10.0
    }
}

fn plane_frame_from_axis(origin: [f64; 3], axis_dir: [f64; 3]) -> Option<PlaneFrame> {
    let len =
        (axis_dir[0] * axis_dir[0] + axis_dir[1] * axis_dir[1] + axis_dir[2] * axis_dir[2]).sqrt();
    if !len.is_finite() || len < 1e-9 {
        return None;
    }
    let n = [axis_dir[0] / len, axis_dir[1] / len, axis_dir[2] / len];
    let ref_v = if n[0].abs() < 0.85 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let dot = ref_v[0] * n[0] + ref_v[1] * n[1] + ref_v[2] * n[2];
    let u_raw = [
        ref_v[0] - n[0] * dot,
        ref_v[1] - n[1] * dot,
        ref_v[2] - n[2] * dot,
    ];
    let u_len = (u_raw[0] * u_raw[0] + u_raw[1] * u_raw[1] + u_raw[2] * u_raw[2]).sqrt();
    if u_len < 1e-9 {
        return None;
    }
    let u = [u_raw[0] / u_len, u_raw[1] / u_len, u_raw[2] / u_len];
    let v = [
        n[1] * u[2] - n[2] * u[1],
        n[2] * u[0] - n[0] * u[2],
        n[0] * u[1] - n[1] * u[0],
    ];
    Some(PlaneFrame {
        origin,
        u_axis: u,
        v_axis: v,
        normal: n,
    })
}

/// Samples a 3-point circular arc from `start` through `mid` toward `end` (excluding `end`
/// so consecutive loop segments do not duplicate vertices). Falls back to `[start, mid]` if
/// the 3 points are nearly collinear.
fn sample_arc_3pt_2d(
    start: [f64; 2],
    mid: [f64; 2],
    end: [f64; 2],
    n_steps: usize,
) -> Vec<[f64; 2]> {
    let steps = n_steps.max(2);
    let (ax, ay) = (start[0], start[1]);
    let (bx, by) = (mid[0], mid[1]);
    let (cx, cy) = (end[0], end[1]);
    let d = 2.0 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by));
    if !d.is_finite() || d.abs() < 1e-9 {
        return vec![start, mid];
    }
    let a2 = ax * ax + ay * ay;
    let b2 = bx * bx + by * by;
    let c2 = cx * cx + cy * cy;
    let ux = (a2 * (by - cy) + b2 * (cy - ay) + c2 * (ay - by)) / d;
    let uy = (a2 * (cx - bx) + b2 * (ax - cx) + c2 * (bx - ax)) / d;
    let r = (ax - ux).hypot(ay - uy);
    if !r.is_finite() || r < 1e-6 || r > 1e7 {
        return vec![start, mid];
    }
    let a_start = (ay - uy).atan2(ax - ux);
    let a_mid = (by - uy).atan2(bx - ux);
    let a_end = (cy - uy).atan2(cx - ux);

    // Determine whether CCW or CW sweep from a_start to a_end passes through a_mid
    let ccw = |from: f64, to: f64| -> f64 { (to - from).rem_euclid(std::f64::consts::TAU) };
    let d_mid_ccw = ccw(a_start, a_mid);
    let d_end_ccw = ccw(a_start, a_end);
    let sweep = if d_mid_ccw <= d_end_ccw + 1e-6 {
        d_end_ccw
    } else {
        d_end_ccw - std::f64::consts::TAU
    };

    (0..steps)
        .map(|k| {
            let ang = a_start + sweep * (k as f64 / steps as f64);
            [ux + r * ang.cos(), uy + r * ang.sin()]
        })
        .collect()
}

fn profile_to_polygon_2d(profile: &ClosedProfile2D) -> Vec<[f64; 2]> {
    match profile {
        ClosedProfile2D::Polygon { points, .. } => points.clone(),
        ClosedProfile2D::Circle { cx, cy, radius, .. } => (0..24)
            .map(|i| {
                let a = (i as f64) * std::f64::consts::TAU / 24.0;
                [cx + radius * a.cos(), cy + radius * a.sin()]
            })
            .collect(),
        ClosedProfile2D::Ellipse {
            cx,
            cy,
            rx,
            ry,
            rotation_rad,
            ..
        } => sample_ellipse_points(*cx, *cy, *rx, *ry, *rotation_rad, 48),
        ClosedProfile2D::BSplineLoop { control_points, .. } => {
            evaluate_spline_2d(control_points, true, 12)
        }
        ClosedProfile2D::WireLoop { segments, .. } => {
            let mut pts = Vec::with_capacity(segments.len() * 8);
            for seg in segments {
                match *seg {
                    WireSegment2D::Line { start, .. } => pts.push(start),
                    WireSegment2D::Arc3Pt { start, mid, end } => {
                        pts.extend(sample_arc_3pt_2d(start, mid, end, 8));
                    }
                }
            }
            pts
        }
    }
}

fn profile_area_2d(profile: &ClosedProfile2D) -> f64 {
    match profile {
        ClosedProfile2D::Circle { radius, .. } => std::f64::consts::PI * radius * radius,
        ClosedProfile2D::Ellipse { rx, ry, .. } => std::f64::consts::PI * rx * ry,
        _ => {
            let pts = profile_to_polygon_2d(profile);
            if pts.len() < 3 {
                return 0.0;
            }
            let mut sum = 0.0;
            for i in 0..pts.len() {
                let p = pts[i];
                let q = pts[(i + 1) % pts.len()];
                sum += p[0] * q[1] - q[0] * p[1];
            }
            0.5 * sum.abs()
        }
    }
}

fn point_in_polygon_2d(pt: [f64; 2], poly: &[[f64; 2]]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let xi = poly[i][0];
        let yi = poly[i][1];
        let xj = poly[j][0];
        let yj = poly[j][1];
        let intersects =
            ((yi > pt[1]) != (yj > pt[1])) && (pt[0] < (xj - xi) * (pt[1] - yi) / (yj - yi) + xi);
        if intersects {
            inside = !inside;
        }
        j = i;
    }
    inside
}

fn point_in_profile_2d(
    pt: [f64; 2],
    container: &ClosedProfile2D,
    container_poly: &[[f64; 2]],
) -> bool {
    match container {
        ClosedProfile2D::Circle { cx, cy, radius, .. } => {
            (pt[0] - cx).hypot(pt[1] - cy) < *radius - 1e-5
        }
        ClosedProfile2D::Ellipse {
            cx,
            cy,
            rx,
            ry,
            rotation_rad,
            ..
        } => {
            let dx = pt[0] - cx;
            let dy = pt[1] - cy;
            let c = rotation_rad.cos();
            let s = rotation_rad.sin();
            let lx = dx * c + dy * s;
            let ly = -dx * s + dy * c;
            (lx / rx).powi(2) + (ly / ry).powi(2) < 1.0 - 1e-5
        }
        _ => point_in_polygon_2d(pt, container_poly),
    }
}

fn profile_contained_in(
    inner: &ClosedProfile2D,
    inner_poly: &[[f64; 2]],
    inner_area: f64,
    outer: &ClosedProfile2D,
    outer_poly: &[[f64; 2]],
    outer_area: f64,
) -> bool {
    if inner_area >= outer_area - 1e-5 {
        return false;
    }
    if let (
        ClosedProfile2D::Circle {
            cx: ix,
            cy: iy,
            radius: ir,
            ..
        },
        ClosedProfile2D::Circle {
            cx: ox,
            cy: oy,
            radius: or,
            ..
        },
    ) = (inner, outer)
    {
        return (ix - ox).hypot(iy - oy) + ir < *or - 1e-5;
    }
    if inner_poly.is_empty() {
        return false;
    }
    // Check a representative set of boundary samples (all vertices for modest loops)
    let step = (inner_poly.len() / 16).max(1);
    inner_poly
        .iter()
        .step_by(step)
        .all(|&pt| point_in_profile_2d(pt, outer, outer_poly))
}

/// Extrudes a set of closed 2D profiles respecting even-odd topological containment nesting:
/// depth 0, 2, ... loops extrude as solid islands; direct child loops at depth 1, 3, ... are
/// subtracted as clean through-holes (with slight normal over-extension to prevent coplanar
/// OCCT cap failures) before returning the resulting solid bodies.
fn extrude_profiles_nested(
    frame: PlaneFrame,
    profiles: &[ClosedProfile2D],
    depth: f64,
    symmetric: bool,
) -> (Vec<BrepSolid>, Vec<KernelError>) {
    if profiles.len() <= 1 {
        let mut solids = Vec::new();
        let mut errs = Vec::new();
        for prof in profiles {
            match extrude_profile(frame, prof, depth, symmetric) {
                Ok(s) => solids.push(s),
                Err(e) => errs.push(e),
            }
        }
        return (solids, errs);
    }

    let n = profiles.len();
    let polys: Vec<Vec<[f64; 2]>> = profiles.iter().map(profile_to_polygon_2d).collect();
    let areas: Vec<f64> = profiles.iter().map(profile_area_2d).collect();

    let mut nesting_depth = vec![0usize; n];
    let mut immediate_parent: Vec<Option<usize>> = vec![None; n];

    for i in 0..n {
        let mut containers: Vec<usize> = Vec::new();
        for j in 0..n {
            if i == j {
                continue;
            }
            if profile_contained_in(
                &profiles[i],
                &polys[i],
                areas[i],
                &profiles[j],
                &polys[j],
                areas[j],
            ) {
                containers.push(j);
            }
        }
        nesting_depth[i] = containers.len();
        immediate_parent[i] = containers
            .into_iter()
            .min_by(|&a, &b| areas[a].total_cmp(&areas[b]));
    }

    // Build each even-depth solid island and subtract its immediate odd-depth hole children
    let over = 0.25_f64;
    let (hole_frame, hole_depth) = if symmetric {
        let sign = if depth >= 0.0 { 1.0 } else { -1.0 };
        (frame, depth + sign * 2.0 * over)
    } else if depth >= 0.0 {
        (frame.offset(-over), depth + 2.0 * over)
    } else {
        (frame.offset(over), depth - 2.0 * over)
    };

    let mut solids = Vec::new();
    let mut errs = Vec::new();
    for i in 0..n {
        if !nesting_depth[i].is_multiple_of(2) {
            continue;
        }
        let mut solid = match extrude_profile(frame, &profiles[i], depth, symmetric) {
            Ok(s) => s,
            Err(e) => {
                errs.push(e);
                continue;
            }
        };
        for c in 0..n {
            if immediate_parent[c] == Some(i) && nesting_depth[c] == nesting_depth[i] + 1 {
                match extrude_profile(hole_frame, &profiles[c], hole_depth, symmetric) {
                    Ok(hole_cutter) => match solid.cut(&hole_cutter) {
                        Ok(holed) => solid = holed,
                        Err(e) => errs.push(e),
                    },
                    Err(e) => errs.push(e),
                }
            }
        }
        solids.push(solid);
    }
    (solids, errs)
}

fn extrude_profile(
    plane: PlaneFrame,
    profile: &ClosedProfile2D,
    depth: f64,
    symmetric: bool,
) -> Result<BrepSolid, KernelError> {
    match profile {
        ClosedProfile2D::Circle { cx, cy, radius, .. } => {
            BrepSolid::extrude_circle(plane, [*cx, *cy], *radius, depth, symmetric)
        }
        ClosedProfile2D::Polygon { points, .. } => {
            BrepSolid::extrude_polygon(plane, points, depth, symmetric)
        }
        ClosedProfile2D::Ellipse {
            cx,
            cy,
            rx,
            ry,
            rotation_rad,
            ..
        } => {
            let (eff_frame, eff_height) = if depth < 0.0 {
                (
                    PlaneFrame {
                        origin: plane.origin,
                        u_axis: plane.u_axis,
                        v_axis: plane.v_axis,
                        normal: [-plane.normal[0], -plane.normal[1], -plane.normal[2]],
                    },
                    -depth,
                )
            } else {
                (plane, depth)
            };
            BrepSolid::extrude_ellipse_on_frame(
                &eff_frame,
                *cx,
                *cy,
                *rx,
                *ry,
                *rotation_rad,
                eff_height,
                symmetric,
            )
        }
        ClosedProfile2D::BSplineLoop { control_points, .. } => {
            let (eff_frame, eff_height) = if depth < 0.0 {
                (
                    PlaneFrame {
                        origin: plane.origin,
                        u_axis: plane.u_axis,
                        v_axis: plane.v_axis,
                        normal: [-plane.normal[0], -plane.normal[1], -plane.normal[2]],
                    },
                    -depth,
                )
            } else {
                (plane, depth)
            };
            BrepSolid::extrude_bspline_on_frame(&eff_frame, control_points, eff_height, symmetric)
        }
        ClosedProfile2D::WireLoop { segments, .. } => {
            let mut types = Vec::with_capacity(segments.len());
            let mut coords = Vec::with_capacity(segments.len() * 6);
            for seg in segments {
                match *seg {
                    WireSegment2D::Line { start, end } => {
                        types.push(0);
                        coords.extend_from_slice(&[start[0], start[1], 0.0, 0.0, end[0], end[1]]);
                    }
                    WireSegment2D::Arc3Pt { start, mid, end } => {
                        types.push(1);
                        coords.extend_from_slice(&[
                            start[0], start[1], mid[0], mid[1], end[0], end[1],
                        ]);
                    }
                }
            }
            BrepSolid::extrude_wire_segments(plane, &types, &coords, depth, symmetric)
        }
    }
}

/// Extends an open 3D sweep cutter spine cleanly by `ext_mm` at both ends along its
/// start/end tangents so coplanar boolean entry/exit faces never leave thin membrane slivers.
pub(crate) fn extend_sweep_cutter_spine(spine_points: &[[f64; 3]], ext_mm: f64) -> Vec<[f64; 3]> {
    if spine_points.len() < 2 || !ext_mm.is_finite() || ext_mm <= 0.0 {
        return spine_points.to_vec();
    }
    let first = spine_points[0];
    let last = spine_points[spine_points.len() - 1];
    let close_dist = ((last[0] - first[0]).powi(2)
        + (last[1] - first[1]).powi(2)
        + (last[2] - first[2]).powi(2))
    .sqrt();
    if close_dist < 1e-3 {
        // Closed loop spine: do not extend start/end
        return spine_points.to_vec();
    }

    let mut out = spine_points.to_vec();
    if let Some(d_start) = spine_points.iter().skip(1).find_map(|p| {
        let d = [p[0] - first[0], p[1] - first[1], p[2] - first[2]];
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if len > 1e-6 {
            Some([d[0] / len, d[1] / len, d[2] / len])
        } else {
            None
        }
    }) {
        out[0] = [
            first[0] - d_start[0] * ext_mm,
            first[1] - d_start[1] * ext_mm,
            first[2] - d_start[2] * ext_mm,
        ];
    }

    let n = out.len();
    if let Some(d_end) = spine_points.iter().rev().skip(1).find_map(|p| {
        let d = [last[0] - p[0], last[1] - p[1], last[2] - p[2]];
        let len = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if len > 1e-6 {
            Some([d[0] / len, d[1] / len, d[2] / len])
        } else {
            None
        }
    }) {
        out[n - 1] = [
            last[0] + d_end[0] * ext_mm,
            last[1] + d_end[1] * ext_mm,
            last[2] + d_end[2] * ext_mm,
        ];
    }
    out
}

fn mesh_axial_bounds_along(
    mesh: &RenderMesh,
    origin: [f64; 3],
    unit_dir: [f64; 3],
) -> Option<(f64, f64)> {
    if mesh.positions.is_empty() {
        return None;
    }
    let mut t_min = f64::INFINITY;
    let mut t_max = f64::NEG_INFINITY;
    for pos in &mesh.positions {
        let t = (pos[0] as f64 - origin[0]) * unit_dir[0]
            + (pos[1] as f64 - origin[1]) * unit_dir[1]
            + (pos[2] as f64 - origin[2]) * unit_dir[2];
        if t.is_finite() {
            if t < t_min {
                t_min = t;
            }
            if t > t_max {
                t_max = t;
            }
        }
    }
    if t_min.is_finite() && t_max.is_finite() && t_max > t_min + 1e-5 {
        Some((t_min, t_max))
    } else {
        None
    }
}

/// Unified explicit + mirrored + patterned thread and knurl resolver shared by 2D drawings
/// and CAM toolpath generation.
pub fn collect_resolved_explicit_threads_and_knurls(
    part_doc: &PartDocument,
    mesh: &RenderMesh,
) -> (Vec<DetectedThread>, Vec<DetectedKnurl>) {
    let mut threads = Vec::new();
    let mut knurls = Vec::new();
    let mut ref_axes: HashMap<FeatureId, ([f64; 3], [f64; 3])> = HashMap::new();
    let limit = part_doc
        .rollback_count
        .unwrap_or(part_doc.features.len())
        .min(part_doc.features.len());

    // Apply active parameter_bindings using resolved document parameters so parametric
    // diameter/depth/pitch/position bindings are reflected identically in 2D drawings & CAM.
    let eval_features: Vec<FeatureNode> = if part_doc.parameter_bindings.is_empty() {
        part_doc.features[..limit].to_vec()
    } else {
        let (resolved_parameters, _) = resolve_parameters(&part_doc.parameters);
        let mut cloned = part_doc.features[..limit].to_vec();
        for b in &part_doc.parameter_bindings {
            if let Ok(val) = eval_expression(&b.expr, &resolved_parameters) {
                if let Some(node) = cloned.iter_mut().find(|f| f.id == b.feature_id) {
                    let _ = apply_feature_field(&mut node.kind, &b.field, val);
                }
            }
        }
        cloned
    };

    for feat in &eval_features {
        if feat.suppressed {
            continue;
        }
        match &feat.kind {
            FeatureKind::RefAxis { origin, direction } => {
                let len = (direction[0] * direction[0]
                    + direction[1] * direction[1]
                    + direction[2] * direction[2])
                    .sqrt();
                if len > 1e-9 && len.is_finite() {
                    ref_axes.insert(
                        feat.id,
                        (
                            *origin,
                            [direction[0] / len, direction[1] / len, direction[2] / len],
                        ),
                    );
                }
            }
            FeatureKind::Thread {
                face_id,
                plane,
                x_mm,
                y_mm,
                designation,
                nominal_dia_mm,
                pitch_mm,
                length_mm,
                through_all,
                is_internal,
                left_hand,
                modeled_3d,
                ..
            } => {
                let face = if *face_id > 0 {
                    mesh.faces
                        .iter()
                        .find(|f| f.id == *face_id && f.is_cylindrical)
                } else {
                    None
                };
                // Emit thread midpoint (center of threaded axial interval) so CAM's
                // entry = axis_origin + 0.5 * depth * u matches the actual entry face!
                let (origin, dir, resolved_len, resolved_internal) = if let Some(f) = face {
                    if let Some((axis_ref, unit_dir, t_min, t_max)) =
                        crate::threads::cylinder_face_axial_interval(f, mesh)
                    {
                        let span = (t_max - t_min).max(*pitch_mm * 0.5);
                        let eff_len = if *through_all || *length_mm <= 0.0 {
                            span
                        } else {
                            (*length_mm).min(span).max(*pitch_mm * 0.5)
                        };
                        let t_mid = t_min + 0.5 * eff_len;
                        (
                            [
                                axis_ref[0] + unit_dir[0] * t_mid,
                                axis_ref[1] + unit_dir[1] * t_mid,
                                axis_ref[2] + unit_dir[2] * t_mid,
                            ],
                            unit_dir,
                            eff_len,
                            f.is_internal,
                        )
                    } else {
                        let f_orig = [
                            f.axis_origin[0] as f64,
                            f.axis_origin[1] as f64,
                            f.axis_origin[2] as f64,
                        ];
                        let f_dir = [f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64];
                        let eff_len = (*length_mm).max(*pitch_mm * 0.5);
                        (
                            [
                                f_orig[0] + f_dir[0] * (0.5 * eff_len),
                                f_orig[1] + f_dir[1] * (0.5 * eff_len),
                                f_orig[2] + f_dir[2] * (0.5 * eff_len),
                            ],
                            f_dir,
                            eff_len,
                            f.is_internal,
                        )
                    }
                } else {
                    let pf = plane.to_frame();
                    let world_pt = pf.to_world(*x_mm, *y_mm).to_array();
                    let n = pf.normal;
                    let (mid, eff_len) = if *through_all {
                        if let Some((t_lo, t_hi)) = mesh_axial_bounds_along(mesh, world_pt, n) {
                            let t_mid = 0.5 * (t_lo + t_hi);
                            let len = (t_hi - t_lo).clamp(*pitch_mm * 0.5, 500.0);
                            (
                                [
                                    world_pt[0] + n[0] * t_mid,
                                    world_pt[1] + n[1] * t_mid,
                                    world_pt[2] + n[2] * t_mid,
                                ],
                                len,
                            )
                        } else {
                            let len = (*length_mm).max(*pitch_mm * 0.5);
                            (
                                [
                                    world_pt[0] + n[0] * (0.5 * len),
                                    world_pt[1] + n[1] * (0.5 * len),
                                    world_pt[2] + n[2] * (0.5 * len),
                                ],
                                len,
                            )
                        }
                    } else {
                        let len = (*length_mm).max(*pitch_mm * 0.5);
                        (
                            [
                                world_pt[0] + n[0] * (0.5 * len),
                                world_pt[1] + n[1] * (0.5 * len),
                                world_pt[2] + n[2] * (0.5 * len),
                            ],
                            len,
                        )
                    };
                    (mid, n, eff_len, *is_internal)
                };
                let core_dia = lookup_thread_spec(designation)
                    .filter(|s| {
                        (s.nominal_dia_mm - *nominal_dia_mm).abs() < 0.05
                            && (s.pitch_mm - *pitch_mm).abs() < 0.05
                    })
                    .map(|s| s.core_drill_mm)
                    .unwrap_or_else(|| (nominal_dia_mm - pitch_mm).max(0.5));
                let eff_left_hand = *left_hand || designation.to_ascii_uppercase().contains("LH");
                threads.push(DetectedThread::explicit(
                    *face_id,
                    designation,
                    *nominal_dia_mm,
                    *pitch_mm,
                    core_dia,
                    resolved_len,
                    origin,
                    dir,
                    resolved_internal,
                    eff_left_hand,
                    *modeled_3d,
                ));
            }
            FeatureKind::HoleWizard {
                plane,
                x_mm,
                y_mm,
                diameter_mm,
                depth_mm,
                through_all,
                thread_designation: Some(desig),
                modeled_thread_3d,
                ..
            } if !desig.trim().is_empty() => {
                let spec = lookup_thread_spec(desig);
                let nom = spec
                    .map(|s| s.nominal_dia_mm)
                    .unwrap_or_else(|| (*diameter_mm / 0.85).max(*diameter_mm + 0.5));
                let pitch = spec.map(|s| s.pitch_mm).unwrap_or(1.0);
                let core = spec
                    .filter(|s| {
                        (*diameter_mm - s.core_drill_mm).abs() < 0.05
                            || (*diameter_mm - s.nominal_dia_mm).abs() < 0.05
                    })
                    .map(|s| s.core_drill_mm)
                    .unwrap_or(*diameter_mm);
                let pf = plane.to_frame();
                let world_pt = pf.to_world(*x_mm, *y_mm).to_array();
                let n = pf.normal;
                let (origin, eff_depth) = if *through_all {
                    if let Some((t_lo, t_hi)) = mesh_axial_bounds_along(mesh, world_pt, n) {
                        let t_mid = 0.5 * (t_lo + t_hi);
                        (
                            [
                                world_pt[0] + n[0] * t_mid,
                                world_pt[1] + n[1] * t_mid,
                                world_pt[2] + n[2] * t_mid,
                            ],
                            (t_hi - t_lo).max(1.0),
                        )
                    } else {
                        (world_pt, *depth_mm)
                    }
                } else {
                    (
                        [
                            world_pt[0] + n[0] * (0.5 * *depth_mm),
                            world_pt[1] + n[1] * (0.5 * *depth_mm),
                            world_pt[2] + n[2] * (0.5 * *depth_mm),
                        ],
                        *depth_mm,
                    )
                };
                let left_hand = desig.to_ascii_uppercase().contains("LH");
                threads.push(DetectedThread::explicit(
                    0,
                    desig,
                    nom,
                    pitch,
                    core,
                    eff_depth,
                    origin,
                    n,
                    true,
                    left_hand,
                    *modeled_thread_3d,
                ));
            }
            FeatureKind::Knurl {
                face_id,
                plane,
                pattern,
                pitch_mm,
                length_mm,
                offset_mm,
                ..
            } => {
                let face = if *face_id > 0 {
                    mesh.faces
                        .iter()
                        .find(|f| f.id == *face_id && f.is_cylindrical)
                } else {
                    None
                };
                let (origin, dir, diameter) = if let Some(f) = face {
                    (
                        [
                            f.axis_origin[0] as f64,
                            f.axis_origin[1] as f64,
                            f.axis_origin[2] as f64,
                        ],
                        [f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64],
                        (f.radius_mm * 2.0).max(3.0),
                    )
                } else {
                    let pf = plane.to_frame();
                    let orig = [
                        pf.origin[0] + pf.normal[0] * offset_mm,
                        pf.origin[1] + pf.normal[1] * offset_mm,
                        pf.origin[2] + pf.normal[2] * offset_mm,
                    ];
                    (orig, pf.normal, 20.0)
                };
                knurls.push(DetectedKnurl::new(
                    *face_id, *pattern, *pitch_mm, diameter, *length_mm, origin, dir,
                ));
            }
            FeatureKind::MirrorBody { plane, fuse } if plane.is_valid() => {
                let mf = plane.to_frame();
                let mirrored_threads: Vec<DetectedThread> = threads
                    .iter()
                    .map(|t| t.mirrored(mf.origin, mf.normal))
                    .collect();
                let mirrored_knurls: Vec<DetectedKnurl> = knurls
                    .iter()
                    .map(|k| k.mirrored(mf.origin, mf.normal))
                    .collect();
                if *fuse {
                    threads.extend(mirrored_threads);
                    knurls.extend(mirrored_knurls);
                } else {
                    threads = mirrored_threads;
                    knurls = mirrored_knurls;
                }
            }
            FeatureKind::LinearPattern {
                count_x,
                spacing_x_mm,
                count_z,
                spacing_z_mm,
            } if *count_x > 0
                && *count_z > 0
                && (*count_x as u64).saturating_mul(*count_z as u64) <= 256
                && spacing_x_mm.is_finite()
                && spacing_z_mm.is_finite() =>
            {
                let orig_threads = threads.clone();
                let orig_knurls = knurls.clone();
                for ix in 0..*count_x {
                    for iz in 0..*count_z {
                        if ix == 0 && iz == 0 {
                            continue;
                        }
                        let delta = [ix as f64 * *spacing_x_mm, 0.0, iz as f64 * *spacing_z_mm];
                        for t in &orig_threads {
                            threads.push(t.translated(delta));
                        }
                        for k in &orig_knurls {
                            knurls.push(k.translated(delta));
                        }
                    }
                }
            }
            FeatureKind::CircularBodyPattern {
                axis_plane,
                axis_ref,
                count,
                total_angle_deg,
            } if *count > 1 && *count <= 256 && total_angle_deg.is_finite() => {
                let axis_resolved = if let Some(aid) = axis_ref {
                    ref_axes.get(aid).copied()
                } else if axis_plane.is_valid() {
                    let f = axis_plane.to_frame();
                    Some((f.origin, f.normal))
                } else {
                    None
                };
                if let Some((origin, dir)) = axis_resolved {
                    let step_rad = total_angle_deg.to_radians() / (*count as f64);
                    let orig_threads = threads.clone();
                    let orig_knurls = knurls.clone();
                    for i in 1..*count {
                        let ang = step_rad * (i as f64);
                        for t in &orig_threads {
                            threads.push(t.rotated_around_axis(origin, dir, ang));
                        }
                        for k in &orig_knurls {
                            knurls.push(k.rotated_around_axis(origin, dir, ang));
                        }
                    }
                }
            }
            _ => {}
        }
    }
    (threads, knurls)
}
