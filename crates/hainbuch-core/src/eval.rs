//! Parametric feature evaluation engine, incremental `RebuildCache`, and geometry builders.

use crate::dag::DependencyGraph;
use crate::document::{
    apply_feature_field, import_cad_file_classified_with_supplemental, BooleanOp,
    BoundaryPatchMode, FeatureKind, FeatureNode, PartDocument, PatternThreadSpec, SurfaceGuideRef,
    SurfaceProfileRef,
};
pub(crate) use crate::eval_profiles::extend_sweep_cutter_spine;
use crate::eval_profiles::{extrude_profiles_nested, profile_to_polygon_2d};
use crate::naming::{resolve_edges, resolve_faces, EdgeSignature, FaceSignature, Resolution};
use crate::params::{eval_expression, resolve_parameters};
use crate::threads::{self, lookup_thread_spec, DetectedKnurl, DetectedThread};
use crate::{FeatureId, RefPlaneDef, ResolvedRefPlane};
use hainbuch_kernel::{
    BrepSolid, DeepHealReport, GeometryAuditReport, HoleClassification, KernelError,
    KernelErrorCode, MassProperties, PlaneFrame, RecognizedHoleEditKind, RecognizedHoleEditSpec,
    RenderMesh, SeamContinuityLevel, SeamContinuityTolerances, SurfaceKind,
    SurfaceSeamContinuityReport,
};
use hainbuch_sketch::{
    evaluate_spline_2d, sample_ellipse_points, ClosedProfile2D, Sketch2D, Sketch3D, Sketch3DEntity,
    SketchEntity, SolveReport, SolveStatus,
};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet};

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

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FeatureDiagnostic {
    pub feature_id: FeatureId,
    pub severity: Severity,
    pub code: DiagCode,
    pub kernel_code: Option<KernelErrorCode>,
    pub message: String,
    /// Structured geometric failure classification, passing size bound (`Fit`), and actionable `Remedy`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub failure_report: Option<crate::failure::GeometryFailureReport>,
}

impl FeatureDiagnostic {
    pub fn error(feature_id: FeatureId, code: DiagCode, message: impl Into<String>) -> Self {
        Self {
            feature_id,
            severity: Severity::Error,
            code,
            kernel_code: None,
            message: message.into(),
            failure_report: None,
        }
    }

    pub fn warning(feature_id: FeatureId, code: DiagCode, message: impl Into<String>) -> Self {
        Self {
            feature_id,
            severity: Severity::Warning,
            code,
            kernel_code: None,
            message: message.into(),
            failure_report: None,
        }
    }

    pub fn kernel(feature_id: FeatureId, err: &KernelError) -> Self {
        Self {
            feature_id,
            severity: Severity::Error,
            code: DiagCode::Kernel,
            kernel_code: Some(err.code),
            message: err.message.clone(),
            failure_report: None,
        }
    }

    pub fn with_failure_report(mut self, report: crate::failure::GeometryFailureReport) -> Self {
        self.failure_report = Some(report);
        self
    }

    pub fn is_error(&self) -> bool {
        self.severity == Severity::Error
    }
}

const AIR_CUT_ERROR_MSG: &str = "Schnitt verfehlt den Grundkoerper (0,00 mm³ Material abgetragen — Skizzenposition, Tiefe oder Richtung pruefen)";

#[inline]
fn cut_removed_zero_material(vol_before: f64, vol_after: f64) -> bool {
    vol_before.is_finite()
        && vol_after.is_finite()
        && (vol_before - vol_after) <= (1e-4_f64).max(vol_before * 1e-9)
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
    /// Zero-copy shared handle to the final tessellated render mesh stored in Cache 2.0.
    pub mesh_arc: Option<std::sync::Arc<RenderMesh>>,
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
    /// Structured post-operation B-Rep quality report (topology, watertightness, volume delta,
    /// sliver/short-edge counts, self-intersection risk, and TNP completeness).
    pub last_operation_quality: Option<hainbuch_kernel::OperationQualityReport>,
    pub last_heal_report: Option<DeepHealReport>,
    /// Per-feature STEP import classification (solid vs supplemental surfaces / shell-only /
    /// multi-solid / ambiguous mixed geometry) and CAx-IF GVP verification reports.
    pub step_import_reports: HashMap<FeatureId, crate::step_validation::StepImportEvaluationReport>,
    /// Per-feature verified B-Rep seam continuity reports for surfacing operations
    /// (`BoundaryPatchG2` in `FreeC0Plate`, `SupportedG1Tangent`, `SupportedG2Curvature`).
    /// Also populated with `meets_requested = false` on fail-closed continuity rejections.
    pub surface_continuity_reports: BTreeMap<FeatureId, SurfaceSeamContinuityReport>,
    pub tnp_registry: crate::tnp::TnpRegistry,
    pub elapsed_ms: f64,
    pub reused_features: usize,
    pub evaluated_features: usize,
    /// Number of independent DAG branch features reused selectively past the linear prefix cutoff
    /// (independent sketches, reference planes, and multi-body solid branches).
    pub selective_cache_hits: usize,
    /// Sorted IDs of features blocked from evaluating due to cyclic DAG dependencies or invalid
    /// parameter bindings.
    pub blocked_feature_ids: Vec<FeatureId>,
    /// True when any feature was blocked (cycle or invalid parameter binding) so the retained
    /// geometry represents a stale pre-error state and must not pass engineering release gates.
    pub geometry_stale: bool,
    /// True when evaluation was aborted early by a cooperative [`crate::job::CancellationToken`]
    /// (in the feature loop or inside OpenCASCADE C++ via `Message_ProgressIndicator`).
    pub cancelled: bool,
}

impl RebuildOutput {
    /// Returns a zero-copy shared `Arc<RenderMesh>` handle when Cache 2.0 populated `mesh_arc`,
    /// or wraps a clone of `self.mesh` as fallback.
    pub fn shared_mesh(&self) -> std::sync::Arc<RenderMesh> {
        self.mesh_arc
            .as_ref()
            .map(std::sync::Arc::clone)
            .unwrap_or_else(|| std::sync::Arc::new(self.mesh.clone()))
    }

    /// Returns references to authoritative engineering threads (`ExplicitFeature` | `Modeled3DHelix`)
    /// only, excluding pure diameter heuristics (`IsoCoreDrillMatch` / `IsoExternalNominalMatch`).
    pub fn authoritative_threads(&self) -> Vec<&DetectedThread> {
        self.detected_threads
            .iter()
            .filter(|t| t.is_authoritative())
            .collect()
    }

    /// Returns references to unverified heuristic diameter thread hints
    /// (`IsoCoreDrillMatch` | `IsoExternalNominalMatch`), strictly separated from authoritative threads.
    pub fn heuristic_thread_hints(&self) -> Vec<&DetectedThread> {
        self.detected_threads
            .iter()
            .filter(|t| t.is_heuristic())
            .collect()
    }
}

pub(crate) const CACHE_FORMAT: u64 = 3;
/// Maximum residual tolerated before a solved sketch is rejected as non-converged and
/// prevented from emitting downstream B-Rep profiles.
pub(crate) const SKETCH_PROFILE_MAX_RESIDUAL: f64 = 1e-6;
pub(crate) const MAX_CACHE_ENTRIES: usize = 512;
pub(crate) const DEFAULT_CACHE_MEMORY_BUDGET_BYTES: usize = 256 * 1024 * 1024;

pub(crate) fn estimate_mesh_bytes(mesh: &RenderMesh) -> usize {
    mesh.positions.len() * std::mem::size_of::<[f32; 3]>()
        + mesh.normals.len() * std::mem::size_of::<[f32; 3]>()
        + mesh.vert_face_ids.len() * std::mem::size_of::<u32>()
        + mesh.indices.len() * std::mem::size_of::<u32>()
        + mesh.edge_positions.len() * std::mem::size_of::<[f32; 3]>()
        + mesh.edge_segment_ids.len() * std::mem::size_of::<u32>()
        + mesh.faces.len() * std::mem::size_of::<hainbuch_kernel::FaceInfo>()
        + mesh.edges.len() * std::mem::size_of::<hainbuch_kernel::EdgeInfo>()
}

pub(crate) struct CacheEntry {
    pub(crate) state: EvalState,
    pub(crate) estimated_bytes: usize,
}

#[derive(Clone)]
pub(crate) struct CachedFinalArtifacts {
    pub(crate) chain_hash: u64,
    /// Chain hash of the last feature that modified `solid_generation` (enables trailing non-solid fast path).
    pub(crate) solid_chain_hash: u64,
    pub(crate) solid_generation: u64,
    pub(crate) deflection_bits: u64,
    pub(crate) mesh: std::sync::Arc<RenderMesh>,
    pub(crate) mass_props: MassProperties,
    pub(crate) geometry_audit: Option<GeometryAuditReport>,
    pub(crate) estimated_bytes: usize,
}

pub(crate) struct CachedSketchArtifact {
    pub(crate) dag_hash: u64,
    pub(crate) frame: PlaneFrame,
    pub(crate) profiles: Vec<ClosedProfile2D>,
    pub(crate) solved_sketch: Option<Sketch2D>,
    pub(crate) report: Option<SolveReport>,
    pub(crate) diagnostics: Vec<FeatureDiagnostic>,
    pub(crate) failed: bool,
}

pub(crate) struct CachedRefPlaneArtifact {
    pub(crate) dag_hash: u64,
    pub(crate) frame: Option<PlaneFrame>,
    pub(crate) angle_deg: f64,
    pub(crate) diagnostics: Vec<FeatureDiagnostic>,
    pub(crate) failed: bool,
}

pub(crate) struct CachedBranchSolidArtifact {
    pub(crate) dag_hash: u64,
    pub(crate) solids: Vec<(BrepSolid, crate::tnp::TnpRegistry)>,
    pub(crate) diagnostics: Vec<FeatureDiagnostic>,
    pub(crate) estimated_bytes: usize,
}

pub struct RebuildCache {
    pub(crate) chain_hashes: Vec<u64>,
    pub(crate) entries: Vec<Option<CacheEntry>>,
    pub(crate) final_artifacts: Option<CachedFinalArtifacts>,
    pub(crate) cached_sketches: HashMap<FeatureId, CachedSketchArtifact>,
    pub(crate) cached_ref_planes: HashMap<FeatureId, CachedRefPlaneArtifact>,
    pub(crate) cached_branch_solids: HashMap<FeatureId, CachedBranchSolidArtifact>,
    pub(crate) max_memory_bytes: usize,
    pub(crate) evictions: usize,
}

impl Default for RebuildCache {
    fn default() -> Self {
        Self {
            chain_hashes: Vec::new(),
            entries: Vec::new(),
            final_artifacts: None,
            cached_sketches: HashMap::new(),
            cached_ref_planes: HashMap::new(),
            cached_branch_solids: HashMap::new(),
            max_memory_bytes: DEFAULT_CACHE_MEMORY_BUDGET_BYTES,
            evictions: 0,
        }
    }
}

impl RebuildCache {
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    pub fn len(&self) -> usize {
        self.entries.iter().filter(|e| e.is_some()).count()
    }

    pub fn clear(&mut self) {
        self.chain_hashes.clear();
        self.entries.clear();
        self.final_artifacts = None;
        self.cached_sketches.clear();
        self.cached_ref_planes.clear();
        self.cached_branch_solids.clear();
    }

    /// Total estimated heap + native OCCT B-Rep bytes currently retained in Cache 2.0.
    pub fn estimated_memory_bytes(&self) -> usize {
        let entries_b: usize = self
            .entries
            .iter()
            .filter_map(|e| e.as_ref().map(|ce| ce.estimated_bytes))
            .sum();
        let branch_b: usize = self
            .cached_branch_solids
            .values()
            .map(|b| b.estimated_bytes)
            .sum();
        let final_b = self
            .final_artifacts
            .as_ref()
            .map(|fa| fa.estimated_bytes)
            .unwrap_or(0);
        entries_b + branch_b + final_b
    }

    pub fn max_memory_bytes(&self) -> usize {
        self.max_memory_bytes
    }

    pub fn eviction_count(&self) -> usize {
        self.evictions
    }

    /// Updates the Cache 2.0 memory ceiling (bytes) and immediately evicts oldest prefix snapshots
    /// if current retained memory exceeds the new budget.
    pub fn set_max_memory_bytes(&mut self, bytes: usize) {
        self.max_memory_bytes = bytes;
        self.enforce_memory_budget();
    }

    /// Evicts oldest retained feature snapshots (keeping the latest terminal snapshot warm whenever
    /// possible) until retained memory fits within `max_memory_bytes`.
    pub(crate) fn enforce_memory_budget(&mut self) {
        let last_some = self.entries.iter().rposition(|e| e.is_some());
        let mut total = self.estimated_memory_bytes();
        if total <= self.max_memory_bytes {
            return;
        }
        for idx in 0..self.entries.len() {
            if total <= self.max_memory_bytes {
                break;
            }
            if Some(idx) == last_some {
                continue;
            }
            if let Some(evicted) = self.entries[idx].take() {
                total = total.saturating_sub(evicted.estimated_bytes);
                self.evictions = self.evictions.saturating_add(1);
            }
        }
        if total > self.max_memory_bytes && !self.cached_branch_solids.is_empty() {
            let mut branch_ids: Vec<FeatureId> =
                self.cached_branch_solids.keys().copied().collect();
            branch_ids.sort_unstable();
            for bid in branch_ids {
                if total <= self.max_memory_bytes {
                    break;
                }
                if let Some(evicted) = self.cached_branch_solids.remove(&bid) {
                    total = total.saturating_sub(evicted.estimated_bytes);
                    self.evictions = self.evictions.saturating_add(1);
                }
            }
        }
        if total > self.max_memory_bytes {
            if let Some(last_idx) = last_some {
                if let Some(evicted) = self.entries[last_idx].take() {
                    let _ = total.saturating_sub(evicted.estimated_bytes);
                    self.evictions = self.evictions.saturating_add(1);
                }
            }
        }
    }
}

pub(crate) struct ActiveSheetMetalState {
    pub(crate) part: crate::sheet_metal::SheetMetalPart,
    pub(crate) last_raw_solid: Option<BrepSolid>,
    pub(crate) solid_generation: u64,
    pub(crate) has_intermediate_edits: bool,
}

pub(crate) struct EvalState {
    pub(crate) sketches: HashMap<FeatureId, (PlaneFrame, Vec<ClosedProfile2D>)>,
    pub(crate) solved_sketches_2d: HashMap<FeatureId, (PlaneFrame, Sketch2D)>,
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
    pub(crate) last_operation_quality: Option<hainbuch_kernel::OperationQualityReport>,
    pub(crate) last_heal_report: Option<DeepHealReport>,
    pub(crate) step_import_reports:
        HashMap<FeatureId, crate::step_validation::StepImportEvaluationReport>,
    pub(crate) surface_continuity_reports: BTreeMap<FeatureId, SurfaceSeamContinuityReport>,
    pub(crate) diagnostics: Vec<FeatureDiagnostic>,
    pub(crate) last_evaluated_id: Option<FeatureId>,
    pub(crate) solid_generation: u64,
    pub(crate) last_solid_chain_hash: u64,
    pub(crate) last_face_count: usize,
    pub(crate) last_edge_count: usize,
    pub(crate) tnp_registry: crate::tnp::TnpRegistry,
    pub(crate) tnp_advanced_inline: bool,
    pub(crate) tnp_face_refs: HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
    pub(crate) tnp_edge_refs: HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    pub(crate) pattern_threads: BTreeMap<FeatureId, PatternThreadSpec>,
    pub(crate) active_sheet_metal: Option<ActiveSheetMetalState>,
}

impl EvalState {
    pub(crate) fn new(
        tnp_face_refs: HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
        tnp_edge_refs: HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
        pattern_threads: BTreeMap<FeatureId, PatternThreadSpec>,
    ) -> Self {
        Self {
            sketches: HashMap::new(),
            solved_sketches_2d: HashMap::new(),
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
            last_operation_quality: None,
            last_heal_report: None,
            step_import_reports: HashMap::new(),
            surface_continuity_reports: BTreeMap::new(),
            diagnostics: Vec::new(),
            last_evaluated_id: None,
            solid_generation: 0,
            last_solid_chain_hash: 0,
            last_face_count: 0,
            last_edge_count: 0,
            tnp_registry: crate::tnp::TnpRegistry::new(),
            tnp_advanced_inline: false,
            tnp_face_refs,
            tnp_edge_refs,
            pattern_threads,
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
    fn ensure_tnp_fingerprints(&mut self) {
        if self.tnp_registry.face_fingerprints.is_empty()
            && !self.tnp_registry.face_id_to_key.is_empty()
        {
            if self.cached_mesh.is_none() {
                if let Some(ref s) = self.current_solid {
                    self.cached_mesh = Some(s.tessellate(0.5, 0.5));
                }
            }
            if let (Some(ref mesh), Some(ref solid)) = (&self.cached_mesh, &self.current_solid) {
                self.tnp_registry
                    .populate_fingerprints_from_mesh(mesh, solid);
            }
        }
    }

    /// Resolves a TNP face key with optional TNP 3.0 dimensionless geometric fingerprint tie-breaking
    /// when `ExactOne` encounters an asymmetric `AmbiguousSplit`. Strictly fail-closed on `Missing`
    /// keys and symmetric splits.
    fn resolve_tnp_face_with_hint(
        &mut self,
        key: &crate::tnp::TnpFaceKey,
        sig: Option<&FaceSignature>,
        policy: crate::tnp::TnpResolutionPolicy,
    ) -> crate::tnp::TnpResolutionOutcome {
        let base = self.tnp_registry.resolve_face_with_policy(key, policy);
        if !matches!(base, crate::tnp::TnpResolutionOutcome::AmbiguousSplit(_))
            || policy != crate::tnp::TnpResolutionPolicy::ExactOne
        {
            return base;
        }
        let Some(s) = sig.filter(|s| !s.is_cleared()) else {
            return base;
        };
        self.ensure_tnp_fingerprints();
        let centroid_mm = s.centroid_world_f64();
        let normal = [
            f64::from(s.normal[0]),
            f64::from(s.normal[1]),
            f64::from(s.normal[2]),
        ];
        if let Some(surface_kind) = s.surface_type {
            let hint = crate::tnp::TnpGeometryFingerprint {
                surface_kind,
                adjacency_hash: s.adjacency_hash,
                area_mm2: s.area_mm2.unwrap_or(0.0),
                centroid_mm,
                normal,
            };
            self.tnp_registry
                .resolve_face_with_full_fingerprint_hint(key, &hint, policy)
        } else {
            self.tnp_registry.resolve_face_with_fingerprint_hint(
                key,
                Some(centroid_mm),
                Some(normal),
                None,
                policy,
            )
        }
    }

    fn format_tnp_face_key_label(&self, feat_id: FeatureId, idx: usize) -> String {
        self.tnp_face_refs
            .get(&feat_id)
            .and_then(|keys| keys.get(idx))
            .map(|k| format!(" [TNP {k}]"))
            .unwrap_or_default()
    }

    fn format_tnp_edge_key_label(&self, feat_id: FeatureId, idx: usize) -> String {
        self.tnp_edge_refs
            .get(&feat_id)
            .and_then(|keys| keys.get(idx))
            .map(|k| format!(" [TNP {k}]"))
            .unwrap_or_default()
    }

    /// Resolves a TNP edge key with optional TNP 3.0 dimensionless geometric fingerprint
    /// tie-breaking when `ExactOne` encounters an asymmetric `AmbiguousSplit`.
    /// Strictly fail-closed on `Missing` keys and symmetric splits.
    fn resolve_tnp_edge_with_hint(
        &mut self,
        key: &crate::tnp::TnpEdgeKey,
        sig: Option<&EdgeSignature>,
        policy: crate::tnp::TnpResolutionPolicy,
    ) -> crate::tnp::TnpResolutionOutcome {
        let base = self.tnp_registry.resolve_edge_with_policy(key, policy);
        if !matches!(base, crate::tnp::TnpResolutionOutcome::AmbiguousSplit(_))
            || policy != crate::tnp::TnpResolutionPolicy::ExactOne
        {
            return base;
        }
        let Some(s) = sig else {
            return base;
        };
        let (Some(curve_kind), Some(tangent), Some(bmin), Some(bmax)) = (
            s.curve_type,
            s.tangent,
            s.bbox_min_world_f64(),
            s.bbox_max_world_f64(),
        ) else {
            return base;
        };
        self.ensure_tnp_fingerprints();
        let hint = crate::tnp::TnpEdgeFingerprint {
            curve_kind,
            length_mm: s.length_mm,
            midpoint_mm: s.midpoint_world_f64(),
            tangent: [
                f64::from(tangent[0]),
                f64::from(tangent[1]),
                f64::from(tangent[2]),
            ],
            bbox_min_mm: bmin,
            bbox_max_mm: bmax,
            is_circular: s.is_circular,
            radius_mm: s.radius_mm,
        };
        self.tnp_registry
            .resolve_edge_with_fingerprint_hint(key, &hint, policy)
    }

    fn resolve_faces_for_feature(
        &mut self,
        feat_id: FeatureId,
        raw_ids: &[u32],
        sigs: &[FaceSignature],
    ) -> Resolution {
        if let Some(keys) = self.tnp_face_refs.get(&feat_id).cloned() {
            if !keys.is_empty() {
                // Fail-closed TNP resolution: when persistent TNP keys are bound on this feature,
                // ALWAYS resolve strictly via TNP (ExactOne per key with optional TNP 3.0
                // fingerprint tie-breaking on asymmetric splits) and NEVER silently fall back to
                // geometric FaceSignature matching or raw numeric face IDs on Missing/Ambiguous!
                let policy = crate::tnp::TnpResolutionPolicy::ExactOne;
                let mut ids = Vec::new();
                let mut ambiguous = Vec::new();
                let mut missing = Vec::new();
                for (idx, k) in keys.iter().enumerate() {
                    match self.resolve_tnp_face_with_hint(k, sigs.get(idx), policy) {
                        crate::tnp::TnpResolutionOutcome::Resolved(hits) if !hits.is_empty() => {
                            for h in hits {
                                if !ids.contains(&h) {
                                    ids.push(h);
                                }
                            }
                        }
                        crate::tnp::TnpResolutionOutcome::AmbiguousSplit(_) => {
                            ambiguous.push(idx);
                        }
                        crate::tnp::TnpResolutionOutcome::Missing
                        | crate::tnp::TnpResolutionOutcome::Resolved(_) => {
                            missing.push(idx);
                        }
                    }
                }
                return Resolution {
                    ids,
                    uncertain: Vec::new(),
                    ambiguous,
                    missing,
                };
            }
        }
        // Genuine legacy path (no persistent TNP face keys bound on this feature):
        let Some(mesh) = self.get_or_build_resolve_mesh() else {
            return Resolution {
                ids: Vec::new(),
                uncertain: Vec::new(),
                ambiguous: Vec::new(),
                missing: (0..raw_ids.len().max(sigs.len()).max(1)).collect(),
            };
        };
        resolve_faces(mesh, raw_ids, sigs)
    }

    /// If all `face_ids` are planar and strictly coplanar (matching outward normal and plane
    /// offset within 1e-3 mm), returns their shared [`PlaneFrame`] with origin at the projected
    /// mean centroid of the split faces so upstream slot splits never shift a planar sketch or
    /// parallel reference plane onto an unrelated face (such as a slot floor).
    fn coplanar_split_plane_frame(solid: &BrepSolid, face_ids: &[u32]) -> Option<PlaneFrame> {
        if face_ids.is_empty() {
            return None;
        }
        let mut frames = Vec::with_capacity(face_ids.len());
        for &fid in face_ids {
            frames.push(solid.planar_face_frame(fid)?);
        }
        let f0 = frames[0];
        let n0 = f0.normal;
        let mut sum = [0.0_f64; 3];
        for f in &frames {
            let dot_n = f.normal[0] * n0[0] + f.normal[1] * n0[1] + f.normal[2] * n0[2];
            if dot_n < 0.9999 {
                return None;
            }
            let dx = f.origin[0] - f0.origin[0];
            let dy = f.origin[1] - f0.origin[1];
            let dz = f.origin[2] - f0.origin[2];
            let plane_gap = (dx * n0[0] + dy * n0[1] + dz * n0[2]).abs();
            if plane_gap > 1e-3 {
                return None;
            }
            sum[0] += f.origin[0];
            sum[1] += f.origin[1];
            sum[2] += f.origin[2];
        }
        let inv_k = 1.0 / (frames.len() as f64);
        let avg = [sum[0] * inv_k, sum[1] * inv_k, sum[2] * inv_k];
        let d_off = (avg[0] - f0.origin[0]) * n0[0]
            + (avg[1] - f0.origin[1]) * n0[1]
            + (avg[2] - f0.origin[2]) * n0[2];
        Some(PlaneFrame {
            origin: [
                avg[0] - d_off * n0[0],
                avg[1] - d_off * n0[1],
                avg[2] - d_off * n0[2],
            ],
            u_axis: f0.u_axis,
            v_axis: f0.v_axis,
            normal: f0.normal,
        })
    }

    /// Resolves a planar support face for `SketchOnFace` / `RefPlaneDef::ParallelToFace`:
    /// - Resolves exact TNP face identity first.
    /// - When a bound TNP face split into multiple strictly coplanar descendants, preserves their
    ///   exact shared support plane instead of falling back to global `FaceSignature` matching.
    /// - Rejects non-coplanar splits strictly with [`DiagCode::AmbiguousReference`].
    fn resolve_planar_anchor_frame(
        &mut self,
        feat_id: FeatureId,
        raw_id: u32,
        sigs: &[FaceSignature],
    ) -> Result<(PlaneFrame, Vec<(usize, f64)>), DiagCode> {
        let key_opt = self
            .tnp_face_refs
            .get(&feat_id)
            .and_then(|v| v.first())
            .cloned();
        if let Some(k) = key_opt {
            // Strict fail-closed TNP invariant: when a persistent TNP key is bound, NEVER fall
            // back to geometric FaceSignature matching or raw numeric face IDs on Missing/Ambiguous!
            let outcome = self.resolve_tnp_face_with_hint(
                &k,
                sigs.first(),
                crate::tnp::TnpResolutionPolicy::ExactOne,
            );
            return match outcome {
                crate::tnp::TnpResolutionOutcome::Resolved(hits) if !hits.is_empty() => {
                    let frame = self
                        .current_solid
                        .as_ref()
                        .and_then(|s| s.planar_face_frame(hits[0]))
                        .ok_or(DiagCode::MissingReference)?;
                    Ok((frame, Vec::new()))
                }
                crate::tnp::TnpResolutionOutcome::AmbiguousSplit(candidates) => {
                    if let Some(solid) = self.current_solid.as_ref() {
                        if let Some(frame) = Self::coplanar_split_plane_frame(solid, &candidates) {
                            return Ok((frame, Vec::new()));
                        }
                    }
                    Err(DiagCode::AmbiguousReference)
                }
                crate::tnp::TnpResolutionOutcome::Missing
                | crate::tnp::TnpResolutionOutcome::Resolved(_) => Err(DiagCode::MissingReference),
            };
        }
        // Genuine legacy path (no persistent TNP face key bound on this feature):
        let mesh = self
            .get_or_build_resolve_mesh()
            .ok_or(DiagCode::MissingReference)?;
        let res = resolve_faces(mesh, &[raw_id], sigs);
        if !res.ambiguous.is_empty() {
            return Err(DiagCode::AmbiguousReference);
        }
        if !res.missing.is_empty() || res.ids.is_empty() {
            return Err(DiagCode::MissingReference);
        }
        let frame = self
            .current_solid
            .as_ref()
            .and_then(|s| s.planar_face_frame(res.ids[0]))
            .ok_or(DiagCode::MissingReference)?;
        Ok((frame, res.uncertain))
    }

    /// Resolves edge references for `feat_id` via OCCT `BRepTools_History` TNP keys FIRST using
    /// explicit [`crate::tnp::TnpResolutionPolicy::ExactOne`] so split edges never silently fillet
    /// or chamfer unintended segments, falling back to geometric `EdgeSignature` only when no TNP
    /// keys are bound.
    fn resolve_edges_for_feature(
        &mut self,
        feat_id: FeatureId,
        raw_ids: &[u32],
        sigs: &[EdgeSignature],
    ) -> Resolution {
        if let Some(keys) = self.tnp_edge_refs.get(&feat_id).cloned() {
            if !keys.is_empty() {
                // Fail-closed TNP resolution: when persistent TNP edge keys are bound on this
                // feature, NEVER silently fall back to geometric EdgeSignature matching or raw
                // numeric edge IDs on Missing/Ambiguous!
                let mut ids = Vec::new();
                let mut ambiguous = Vec::new();
                let mut missing = Vec::new();
                for (idx, k) in keys.iter().enumerate() {
                    match self.resolve_tnp_edge_with_hint(
                        k,
                        sigs.get(idx),
                        crate::tnp::TnpResolutionPolicy::ExactOne,
                    ) {
                        crate::tnp::TnpResolutionOutcome::Resolved(hits) if !hits.is_empty() => {
                            for h in hits {
                                if !ids.contains(&h) {
                                    ids.push(h);
                                }
                            }
                        }
                        crate::tnp::TnpResolutionOutcome::AmbiguousSplit(_) => {
                            ambiguous.push(idx);
                        }
                        crate::tnp::TnpResolutionOutcome::Missing
                        | crate::tnp::TnpResolutionOutcome::Resolved(_) => {
                            missing.push(idx);
                        }
                    }
                }
                return Resolution {
                    ids,
                    uncertain: Vec::new(),
                    ambiguous,
                    missing,
                };
            }
        }
        // Genuine legacy path (no persistent TNP edge keys bound on this feature):
        let Some(mesh) = self.get_or_build_resolve_mesh() else {
            return Resolution {
                ids: Vec::new(),
                uncertain: Vec::new(),
                ambiguous: Vec::new(),
                missing: (0..raw_ids.len().max(sigs.len()).max(1)).collect(),
            };
        };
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

    /// Fuses (or cuts) `tool` into the current solid (or installs it as the initial solid),
    /// advancing TNP per kernel op on success and restoring the base solid unchanged on error.
    fn apply_boolean_or_restore(&mut self, feat_id: FeatureId, tool: BrepSolid, cut: bool) {
        match self.take_solid() {
            None => {
                if !cut {
                    self.step_tnp_on_solid(feat_id, false, &tool);
                    self.set_solid(Some(tool));
                }
            }
            Some(prev) => {
                let vol_before = if cut {
                    prev.mass_properties().volume_mm3
                } else {
                    0.0
                };
                let op_res = if cut {
                    prev.cut(&tool)
                } else {
                    prev.fuse(&tool)
                };
                match op_res {
                    Ok(res) => {
                        let mp = res.mass_properties();
                        let op_name = if cut { "BooleanCut" } else { "BooleanFuse" };
                        let mut q = res.audit_operation_quality(Some(&prev), op_name, true);
                        if !mp.volume_mm3.is_finite()
                            || mp.volume_mm3 <= 0.0
                            || mp.num_solids == 0
                            || mp.num_faces == 0
                            || !q.topology_valid
                            || !q.watertight
                        {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat_id,
                                DiagCode::Kernel,
                                "Boolesche Operation ergab einen ungültigen/nicht-wasserdichten Körper (BRepCheck/Volumen fehlgeschlagen) — vorheriger Zustand atomar wiederhergestellt.",
                            ));
                            self.last_operation_quality = Some(q);
                            self.restore_solid_unchanged(prev);
                        } else if cut && cut_removed_zero_material(vol_before, mp.volume_mm3) {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat_id,
                                DiagCode::InvalidParameter,
                                AIR_CUT_ERROR_MSG,
                            ));
                            self.restore_solid_unchanged(prev);
                        } else {
                            self.step_tnp_on_solid(feat_id, true, &res);
                            let tnp_ok = self
                                .tnp_registry
                                .verify_completeness(mp.num_faces as usize, None);
                            q.set_tnp_complete(tnp_ok);
                            self.last_operation_quality = Some(q);
                            self.set_solid(Some(res));
                        }
                    }
                    Err(e) => {
                        self.diagnostics
                            .push(FeatureDiagnostic::kernel(feat_id, &e));
                        self.restore_solid_unchanged(prev);
                    }
                }
            }
        }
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

    pub(crate) fn estimated_memory_bytes(&self) -> usize {
        let solid_b = self
            .current_solid
            .as_ref()
            .map(|s| s.native_memory_bytes())
            .unwrap_or(0);
        let mesh_b = self
            .cached_mesh
            .as_ref()
            .map(estimate_mesh_bytes)
            .unwrap_or(0);
        let sheet_b = self
            .active_sheet_metal
            .as_ref()
            .and_then(|st| st.last_raw_solid.as_ref())
            .map(|s| s.native_memory_bytes())
            .unwrap_or(0);
        solid_b + mesh_b + sheet_b + 4_096 + self.sketches.len() * 512
    }

    pub(crate) fn try_clone(&self) -> Result<Self, KernelError> {
        let current_solid = match &self.current_solid {
            Some(s) => Some(s.deep_copy()?),
            None => None,
        };
        Ok(Self {
            sketches: self.sketches.clone(),
            solved_sketches_2d: self.solved_sketches_2d.clone(),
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
            last_operation_quality: self.last_operation_quality.clone(),
            last_heal_report: self.last_heal_report.clone(),
            step_import_reports: self.step_import_reports.clone(),
            surface_continuity_reports: self.surface_continuity_reports.clone(),
            diagnostics: self.diagnostics.clone(),
            last_evaluated_id: self.last_evaluated_id,
            solid_generation: self.solid_generation,
            last_solid_chain_hash: self.last_solid_chain_hash,
            last_face_count: self.last_face_count,
            last_edge_count: self.last_edge_count,
            tnp_registry: self.tnp_registry.clone(),
            tnp_advanced_inline: false,
            tnp_face_refs: self.tnp_face_refs.clone(),
            tnp_edge_refs: self.tnp_edge_refs.clone(),
            pattern_threads: self.pattern_threads.clone(),
            active_sheet_metal: match &self.active_sheet_metal {
                Some(st) => Some(ActiveSheetMetalState {
                    part: st.part.clone(),
                    last_raw_solid: match &st.last_raw_solid {
                        Some(s) => Some(s.deep_copy()?),
                        None => None,
                    },
                    solid_generation: st.solid_generation,
                    has_intermediate_edits: st.has_intermediate_edits,
                }),
                None => None,
            },
        })
    }
}

impl RebuildOutput {
    pub fn has_errors(&self) -> bool {
        self.geometry_stale
            || self
                .diagnostics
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
    pattern_thread: Option<&PatternThreadSpec>,
    is_blocked: bool,
) -> Option<u64> {
    use std::hash::{Hash, Hasher};
    let bytes = serde_json::to_vec(&(
        feat.id,
        feat.suppressed,
        &feat.kind,
        tnp_faces,
        tnp_edges,
        pattern_thread,
    ))
    .ok()?;
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    CACHE_FORMAT.hash(&mut hasher);
    env!("CARGO_PKG_VERSION").hash(&mut hasher);
    hainbuch_kernel::occt_version().hash(&mut hasher);
    prev_hash.hash(&mut hasher);
    is_blocked.hash(&mut hasher);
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

/// Computes DAG-local branch hashes that depend ONLY on each feature's own definition and its
/// structural non-solid DAG parents (`RefPlane` -> `Sketch` -> independent `ExtrudeBoss` branch),
/// enabling selective cache reuse of independent branches even after an earlier feature changes.
pub(crate) fn compute_dag_branch_hashes(
    features: &[FeatureNode],
    blocked: &HashSet<FeatureId>,
    tnp_face_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
    tnp_edge_refs: &HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    pattern_threads: &BTreeMap<FeatureId, PatternThreadSpec>,
) -> HashMap<FeatureId, u64> {
    use std::hash::{Hash, Hasher};
    let mut out: HashMap<FeatureId, u64> = HashMap::with_capacity(features.len());
    for feat in features {
        if feat.suppressed || blocked.contains(&feat.id) {
            continue;
        }
        let parent_hash_opt: Option<u64> = match &feat.kind {
            FeatureKind::RefPlane { definition, .. } => match definition {
                None | Some(RefPlaneDef::ThroughThreePoints { .. }) => Some(0),
                Some(RefPlaneDef::OffsetAngle {
                    parent_plane_id: None,
                    ..
                }) => Some(0),
                Some(RefPlaneDef::OffsetAngle {
                    parent_plane_id: Some(pid),
                    ..
                }) => out.get(pid).copied(),
                Some(RefPlaneDef::ParallelToFace { .. })
                | Some(RefPlaneDef::MidplaneBetweenFaces { .. })
                | Some(RefPlaneDef::TangentToCylinder { .. }) => None,
            },
            FeatureKind::Sketch {
                plane_feature_id, ..
            } => match plane_feature_id {
                None => Some(0),
                Some(pid) => out.get(pid).copied(),
            },
            FeatureKind::ExtrudeBoss { sketch_id, .. } => out.get(sketch_id).copied(),
            _ => None,
        };
        let Some(parent_h) = parent_hash_opt else {
            continue;
        };
        let Ok(bytes) = serde_json::to_vec(&(
            feat.id,
            feat.suppressed,
            &feat.kind,
            tnp_face_refs.get(&feat.id).map(Vec::as_slice),
            tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
            pattern_threads.get(&feat.id),
        )) else {
            continue;
        };
        let mut hasher = std::collections::hash_map::DefaultHasher::new();
        CACHE_FORMAT.hash(&mut hasher);
        env!("CARGO_PKG_VERSION").hash(&mut hasher);
        hainbuch_kernel::occt_version().hash(&mut hasher);
        0xD46B_A4C4_u64.hash(&mut hasher);
        parent_h.hash(&mut hasher);
        bytes.hash(&mut hasher);
        out.insert(feat.id, hasher.finish());
    }
    out
}

fn format_modeled_3d_thread_label_de(
    designation: &str,
    is_internal: bool,
    left_hand: bool,
    pitch_mm: f64,
) -> String {
    let kind = if is_internal {
        "Innengewinde"
    } else {
        "Außengewinde"
    };
    let lh = if left_hand { " LH" } else { "" };
    let p_str = format!("{pitch_mm:.2}")
        .trim_end_matches('0')
        .trim_end_matches('.')
        .replace('.', ",");
    format!("3D-{kind} {designation}{lh} (modelliert, P={p_str} mm)")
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

/// Read/write routing for selective DAG-branch caching during both direct incremental rebuilds
/// and atomic staged/cancellable speculative rebuilds.
pub(crate) enum SelectiveCacheTarget<'a> {
    Direct(&'a mut RebuildCache),
    Staged {
        base: &'a RebuildCache,
        overlay: &'a mut RebuildCache,
    },
}

impl SelectiveCacheTarget<'_> {
    fn get_ref_plane(&self, id: FeatureId) -> Option<&CachedRefPlaneArtifact> {
        match self {
            Self::Direct(c) => c.cached_ref_planes.get(&id),
            Self::Staged { base, overlay } => overlay
                .cached_ref_planes
                .get(&id)
                .or_else(|| base.cached_ref_planes.get(&id)),
        }
    }

    fn insert_ref_plane(&mut self, id: FeatureId, art: CachedRefPlaneArtifact) {
        match self {
            Self::Direct(c) => {
                c.cached_ref_planes.insert(id, art);
            }
            Self::Staged { overlay, .. } => {
                overlay.cached_ref_planes.insert(id, art);
            }
        }
    }

    fn get_sketch(&self, id: FeatureId) -> Option<&CachedSketchArtifact> {
        match self {
            Self::Direct(c) => c.cached_sketches.get(&id),
            Self::Staged { base, overlay } => overlay
                .cached_sketches
                .get(&id)
                .or_else(|| base.cached_sketches.get(&id)),
        }
    }

    fn insert_sketch(&mut self, id: FeatureId, art: CachedSketchArtifact) {
        match self {
            Self::Direct(c) => {
                c.cached_sketches.insert(id, art);
            }
            Self::Staged { overlay, .. } => {
                overlay.cached_sketches.insert(id, art);
            }
        }
    }

    fn get_branch_solid(&self, id: FeatureId) -> Option<&CachedBranchSolidArtifact> {
        match self {
            Self::Direct(c) => c.cached_branch_solids.get(&id),
            Self::Staged { base, overlay } => overlay
                .cached_branch_solids
                .get(&id)
                .or_else(|| base.cached_branch_solids.get(&id)),
        }
    }

    fn insert_branch_solid(&mut self, id: FeatureId, art: CachedBranchSolidArtifact) {
        match self {
            Self::Direct(c) => {
                c.cached_branch_solids.insert(id, art);
            }
            Self::Staged { overlay, .. } => {
                overlay.cached_branch_solids.insert(id, art);
            }
        }
    }
}

/// Atomic staged delta produced by a cancellable or speculative transactional rebuild.
/// Dropping it without calling [`Self::commit_into`] leaves the caller's [`RebuildCache`]
/// 100% untouched (zero prefix truncation, zero selective cache pollution, zero lost artifacts).
pub(crate) struct StagedCacheCommit {
    pub(crate) clear_first: bool,
    pub(crate) truncate_prefix: usize,
    pub(crate) replace_entries: Vec<(usize, u64, CacheEntry)>,
    pub(crate) append_entries: Vec<(u64, Option<CacheEntry>)>,
    pub(crate) selective_overlay: RebuildCache,
    pub(crate) update_final_artifacts: bool,
    pub(crate) final_artifacts: Option<CachedFinalArtifacts>,
}

impl StagedCacheCommit {
    pub(crate) fn commit_into(self, cache: &mut RebuildCache) {
        if self.clear_first {
            cache.clear();
        } else {
            cache.chain_hashes.truncate(self.truncate_prefix);
            cache.entries.truncate(self.truncate_prefix);
        }
        for (idx, ch, entry) in self.replace_entries {
            if idx < cache.chain_hashes.len() && idx < cache.entries.len() {
                cache.chain_hashes[idx] = ch;
                cache.entries[idx] = Some(entry);
            }
        }
        for (ch, entry) in self.append_entries {
            cache.chain_hashes.push(ch);
            cache.entries.push(entry);
        }
        cache
            .cached_ref_planes
            .extend(self.selective_overlay.cached_ref_planes);
        cache
            .cached_sketches
            .extend(self.selective_overlay.cached_sketches);
        cache
            .cached_branch_solids
            .extend(self.selective_overlay.cached_branch_solids);
        if self.update_final_artifacts {
            cache.final_artifacts = self.final_artifacts;
        }
        cache.enforce_memory_budget();
    }
}

impl EvalState {
    /// Evaluates `feat` while consulting and populating the selective DAG-branch caches in `cache`
    /// (`cached_ref_planes`, `cached_sketches`, and `cached_branch_solids`). Returns `true` when an
    /// independent DAG branch artifact was reused selectively past the linear prefix cache cutoff.
    pub(crate) fn apply_feature_with_selective_cache(
        &mut self,
        feat: &FeatureNode,
        dag_branch_hash: Option<u64>,
        cache: &mut SelectiveCacheTarget<'_>,
    ) -> bool {
        if feat.suppressed {
            return false;
        }
        let Some(bh) = dag_branch_hash else {
            self.apply_feature(feat);
            return false;
        };

        match &feat.kind {
            FeatureKind::RefPlane { visible, .. } => {
                if let Some(hit) = cache.get_ref_plane(feat.id) {
                    if hit.dag_hash == bh {
                        self.last_evaluated_id = Some(feat.id);
                        self.diagnostics.extend(hit.diagnostics.iter().cloned());
                        if hit.failed {
                            self.failed_ref_planes.insert(feat.id);
                        } else if let Some(frame) = hit.frame {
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
                                angle_deg: hit.angle_deg,
                            });
                        }
                        return true;
                    }
                }
                let diag_start = self.diagnostics.len();
                let rg_start = self.ref_geometry.len();
                self.apply_feature(feat);
                if hainbuch_kernel::ScopedOcctCancelGuard::current_thread_is_cancelled() {
                    return false;
                }
                let new_diags = self.diagnostics[diag_start..].to_vec();
                if new_diags
                    .iter()
                    .any(|d| d.kernel_code == Some(KernelErrorCode::Cancelled))
                {
                    return false;
                }
                let failed = self.failed_ref_planes.contains(&feat.id);
                let frame = self.ref_planes.get(&feat.id).copied();
                let angle_deg = self.ref_geometry[rg_start..]
                    .iter()
                    .find_map(|rg| match rg {
                        RefGeometry::Plane { id, angle_deg, .. } if *id == feat.id => {
                            Some(*angle_deg)
                        }
                        _ => None,
                    })
                    .unwrap_or(0.0);
                cache.insert_ref_plane(
                    feat.id,
                    CachedRefPlaneArtifact {
                        dag_hash: bh,
                        frame,
                        angle_deg,
                        diagnostics: new_diags,
                        failed,
                    },
                );
                false
            }
            FeatureKind::Sketch { .. } => {
                if let Some(hit) = cache.get_sketch(feat.id) {
                    if hit.dag_hash == bh {
                        self.last_evaluated_id = Some(feat.id);
                        self.diagnostics.extend(hit.diagnostics.iter().cloned());
                        if let Some(ref rep) = hit.report {
                            self.sketch_reports.insert(feat.id, rep.clone());
                        }
                        if hit.failed {
                            self.failed_sketches.insert(feat.id);
                        } else {
                            self.sketches
                                .insert(feat.id, (hit.frame, hit.profiles.clone()));
                            if let Some(ref sk) = hit.solved_sketch {
                                self.solved_sketches_2d
                                    .insert(feat.id, (hit.frame, sk.clone()));
                            }
                        }
                        return true;
                    }
                }
                let diag_start = self.diagnostics.len();
                self.apply_feature(feat);
                if hainbuch_kernel::ScopedOcctCancelGuard::current_thread_is_cancelled() {
                    return false;
                }
                let new_diags = self.diagnostics[diag_start..].to_vec();
                if new_diags
                    .iter()
                    .any(|d| d.kernel_code == Some(KernelErrorCode::Cancelled))
                {
                    return false;
                }
                let failed = self.failed_sketches.contains(&feat.id);
                let (frame, profiles) = self
                    .sketches
                    .get(&feat.id)
                    .cloned()
                    .unwrap_or_else(|| (PlaneFrame::front(), Vec::new()));
                let solved_sketch = self
                    .solved_sketches_2d
                    .get(&feat.id)
                    .map(|(_, sk)| sk.clone());
                let report = self.sketch_reports.get(&feat.id).cloned();
                cache.insert_sketch(
                    feat.id,
                    CachedSketchArtifact {
                        dag_hash: bh,
                        frame,
                        profiles,
                        solved_sketch,
                        report,
                        diagnostics: new_diags,
                        failed,
                    },
                );
                false
            }
            FeatureKind::ExtrudeBoss {
                sketch_id,
                depth_mm,
                symmetric,
                reverse,
            } => {
                if !self.failed_sketches.contains(sketch_id) {
                    if let Some(hit) = cache.get_branch_solid(feat.id) {
                        if hit.dag_hash == bh {
                            let cloned_solids: Result<
                                Vec<(BrepSolid, crate::tnp::TnpRegistry)>,
                                _,
                            > = hit
                                .solids
                                .iter()
                                .map(|(s, tnp)| s.deep_copy().map(|cs| (cs, tnp.clone())))
                                .collect();
                            if let Ok(solids) = cloned_solids {
                                self.last_evaluated_id = Some(feat.id);
                                self.diagnostics.extend(hit.diagnostics.iter().cloned());
                                for (part, part_tnp) in solids {
                                    match self.take_solid() {
                                        None => {
                                            self.tnp_registry = part_tnp;
                                            self.tnp_advanced_inline = true;
                                            self.set_solid(Some(part));
                                        }
                                        Some(prev) => match prev.fuse(&part) {
                                            Ok(fused) => {
                                                self.tnp_registry =
                                                    crate::tnp::TnpRegistry::propagate_operation(
                                                        feat.id,
                                                        &self.tnp_registry,
                                                        Some(&part_tnp),
                                                        &fused,
                                                    );
                                                self.tnp_advanced_inline = true;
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
                                return true;
                            }
                        }
                    }
                }
                if !valid_pos(*depth_mm, 0.001) || self.failed_sketches.contains(sketch_id) {
                    self.apply_feature(feat);
                    return false;
                }
                if let Some((frame, profiles)) = self.sketches.get(sketch_id).cloned() {
                    if profiles.is_empty() {
                        self.apply_feature(feat);
                        return false;
                    }
                    self.last_evaluated_id = Some(feat.id);
                    let depth = if *reverse { -*depth_mm } else { *depth_mm };
                    let (solids, errs) =
                        extrude_profiles_nested(feat.id, frame, &profiles, depth, *symmetric);
                    let cancelled_during_extrude =
                        hainbuch_kernel::ScopedOcctCancelGuard::current_thread_is_cancelled()
                            || errs.iter().any(|e| e.code == KernelErrorCode::Cancelled);
                    let mut branch_diags = Vec::with_capacity(errs.len());
                    for e in errs {
                        let d = FeatureDiagnostic::kernel(feat.id, &e);
                        branch_diags.push(d.clone());
                        self.diagnostics.push(d);
                    }
                    if cancelled_during_extrude {
                        return false;
                    }
                    let mut cached_clones = Vec::with_capacity(solids.len());
                    let mut est_bytes = 0usize;
                    let mut clone_ok = true;
                    for (part, part_tnp) in &solids {
                        match part.deep_copy() {
                            Ok(cp) => {
                                est_bytes = est_bytes.saturating_add(cp.native_memory_bytes());
                                cached_clones.push((cp, part_tnp.clone()));
                            }
                            Err(_) => {
                                clone_ok = false;
                                break;
                            }
                        }
                    }
                    if clone_ok
                        && !cached_clones.is_empty()
                        && !hainbuch_kernel::ScopedOcctCancelGuard::current_thread_is_cancelled()
                    {
                        cache.insert_branch_solid(
                            feat.id,
                            CachedBranchSolidArtifact {
                                dag_hash: bh,
                                solids: cached_clones,
                                diagnostics: branch_diags,
                                estimated_bytes: est_bytes,
                            },
                        );
                    }
                    for (part, part_tnp) in solids {
                        match self.take_solid() {
                            None => {
                                self.tnp_registry = part_tnp;
                                self.tnp_advanced_inline = true;
                                self.set_solid(Some(part));
                            }
                            Some(prev) => match prev.fuse(&part) {
                                Ok(fused) => {
                                    self.tnp_registry =
                                        crate::tnp::TnpRegistry::propagate_operation(
                                            feat.id,
                                            &self.tnp_registry,
                                            Some(&part_tnp),
                                            &fused,
                                        );
                                    self.tnp_advanced_inline = true;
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
                    false
                } else {
                    self.apply_feature(feat);
                    false
                }
            }
            _ => {
                self.apply_feature(feat);
                false
            }
        }
    }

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
                self.record_sketch_solve_outcome(feat.id, "Skizze", resolved_frame, &sk, report);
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
                            extrude_profiles_nested(feat.id, frame, &profiles, depth, *symmetric);
                        for e in errs {
                            self.diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                        }
                        for (part, part_tnp) in solids {
                            match self.take_solid() {
                                None => {
                                    self.tnp_registry = part_tnp;
                                    self.tnp_advanced_inline = true;
                                    self.set_solid(Some(part));
                                }
                                Some(prev) => match prev.fuse(&part) {
                                    Ok(fused) => {
                                        self.tnp_registry =
                                            crate::tnp::TnpRegistry::propagate_operation(
                                                feat.id,
                                                &self.tnp_registry,
                                                Some(&part_tnp),
                                                &fused,
                                            );
                                        self.tnp_advanced_inline = true;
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
                        let vol_before = base.mass_properties().volume_mm3;
                        let mut acc = base;
                        let (tools, errs) =
                            extrude_profiles_nested(feat.id, frame, &profiles, depth, sym);
                        for e in errs {
                            self.diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                        }
                        let mut mutated = false;
                        if tools.len() == 1 {
                            if let Some((tool, tool_tnp)) = tools.into_iter().next() {
                                match acc.cut(&tool) {
                                    Ok(cut_res) => {
                                        let vol_after = cut_res.mass_properties().volume_mm3;
                                        if cut_removed_zero_material(vol_before, vol_after) {
                                            self.diagnostics.push(FeatureDiagnostic::error(
                                                feat.id,
                                                DiagCode::InvalidParameter,
                                                AIR_CUT_ERROR_MSG,
                                            ));
                                        } else {
                                            self.tnp_registry =
                                                crate::tnp::TnpRegistry::propagate_operation(
                                                    feat.id,
                                                    &self.tnp_registry,
                                                    Some(&tool_tnp),
                                                    &cut_res,
                                                );
                                            self.tnp_advanced_inline = true;
                                            acc = cut_res;
                                            mutated = true;
                                        }
                                    }
                                    Err(e) => self
                                        .diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                }
                            }
                        } else if !tools.is_empty() {
                            let orig_base = acc.deep_copy().ok();
                            let prev_tnp = self.tnp_registry.clone();
                            let mut cut_ok = false;
                            for (tool, tool_tnp) in tools {
                                match acc.cut(&tool) {
                                    Ok(cut_res) => {
                                        self.tnp_registry =
                                            crate::tnp::TnpRegistry::propagate_operation(
                                                feat.id,
                                                &self.tnp_registry,
                                                Some(&tool_tnp),
                                                &cut_res,
                                            );
                                        self.tnp_advanced_inline = true;
                                        acc = cut_res;
                                        cut_ok = true;
                                    }
                                    Err(e) => self
                                        .diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                }
                            }
                            if cut_ok {
                                let vol_after = acc.mass_properties().volume_mm3;
                                if cut_removed_zero_material(vol_before, vol_after) {
                                    self.tnp_registry = prev_tnp;
                                    self.tnp_advanced_inline = false;
                                    self.diagnostics.push(FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::InvalidParameter,
                                        AIR_CUT_ERROR_MSG,
                                    ));
                                    if let Some(orig) = orig_base {
                                        acc = orig;
                                    }
                                } else {
                                    mutated = true;
                                }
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
                    let hole_world_pre = frame.to_world(*x_mm, *y_mm).to_array();
                    let pre_slab_bounds = if *through_all && thread_designation.is_some() {
                        local_ray_slab_bounds(&base, hole_world_pre, frame.normal)
                    } else {
                        None
                    };
                    let r = (eff_dia * 0.5).max(0.2);
                    let d = if *through_all {
                        dynamic_through_all_depth(&base)
                    } else {
                        *depth_mm
                    };
                    let vol_before = base.mass_properties().volume_mm3;
                    let orig_base = base.deep_copy().ok();
                    let prev_tnp = self.tnp_registry.clone();
                    let mut acc = base;
                    let mut hole_mutated = false;
                    let mut eff_frame = frame;
                    let mut eff_d = d;
                    match BrepSolid::extrude_circle(
                        eff_frame,
                        [*x_mm, *y_mm],
                        r,
                        eff_d,
                        *through_all,
                    ) {
                        Ok(hole) => match acc.cut(&hole) {
                            Ok(res) => {
                                // `HoleWizard` has no `reverse` flag: when a blind hole is placed on
                                // an outer face (e.g. `Top` @ +H or `Front` @ +D), `+normal` points
                                // outward into air; automatically try `-normal` into the solid before
                                // rejecting as a genuine air-cut.
                                if !*through_all
                                    && cut_removed_zero_material(
                                        vol_before,
                                        res.mass_properties().volume_mm3,
                                    )
                                {
                                    let flipped_frame = PlaneFrame {
                                        normal: [
                                            -frame.normal[0],
                                            -frame.normal[1],
                                            -frame.normal[2],
                                        ],
                                        ..frame
                                    };
                                    if let Ok(hole_in) = BrepSolid::extrude_circle(
                                        eff_frame,
                                        [*x_mm, *y_mm],
                                        r,
                                        -d,
                                        false,
                                    ) {
                                        if let Ok(res_in) = acc.cut(&hole_in) {
                                            if !cut_removed_zero_material(
                                                vol_before,
                                                res_in.mass_properties().volume_mm3,
                                            ) {
                                                eff_frame = flipped_frame;
                                                eff_d = -d;
                                                self.step_tnp_on_solid(feat.id, true, &res_in);
                                                acc = res_in;
                                                hole_mutated = true;
                                            } else {
                                                self.step_tnp_on_solid(feat.id, true, &res);
                                                acc = res;
                                                hole_mutated = true;
                                            }
                                        } else {
                                            self.step_tnp_on_solid(feat.id, true, &res);
                                            acc = res;
                                            hole_mutated = true;
                                        }
                                    } else {
                                        self.step_tnp_on_solid(feat.id, true, &res);
                                        acc = res;
                                        hole_mutated = true;
                                    }
                                } else {
                                    self.step_tnp_on_solid(feat.id, true, &res);
                                    acc = res;
                                    hole_mutated = true;
                                }
                            }
                            Err(e) => self
                                .diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e)),
                        },
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                    let hole_sign = if eff_d < 0.0 { -1.0 } else { 1.0 };
                    if *counterbore_dia_mm > eff_dia && *counterbore_depth_mm > 0.05 {
                        match BrepSolid::extrude_circle(
                            frame,
                            [*x_mm, *y_mm],
                            *counterbore_dia_mm * 0.5,
                            hole_sign * *counterbore_depth_mm,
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
                                ..eff_frame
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

                    if hole_mutated {
                        let vol_after = acc.mass_properties().volume_mm3;
                        if cut_removed_zero_material(vol_before, vol_after) {
                            self.tnp_registry = prev_tnp;
                            self.tnp_advanced_inline = false;
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                AIR_CUT_ERROR_MSG,
                            ));
                            if let Some(orig) = orig_base {
                                acc = orig;
                            }
                            hole_mutated = false;
                        }
                    }

                    if hole_mutated {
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
                            let n = eff_frame.normal;
                            let (thread_start, thread_len) = if *through_all {
                                let (t_lo, t_hi) = pre_slab_bounds
                                    .or_else(|| {
                                        let tmp_mesh = acc.tessellate(0.5, 0.35);
                                        mesh_local_hole_bounds_along(
                                            &tmp_mesh,
                                            hole_world,
                                            n,
                                            r.max(0.5 * *counterbore_dia_mm)
                                                .max(0.5 * *countersink_dia_mm)
                                                + 0.75,
                                        )
                                    })
                                    .unwrap_or_else(|| {
                                        solid_axial_bounds_along(&acc, hole_world, n)
                                    });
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
                                if pitch > 0.0 && thread_len > 80.0 * pitch {
                                    self.diagnostics.push(FeatureDiagnostic::warning(
                                        feat.id,
                                        DiagCode::InvalidParameter,
                                        format!(
                                            "3D-Helixgewinde '{}' überschreitet 80 Windungen ({:.1} > 80): hohe B-Rep-Komplexität – symbolisches Gewinde empfohlen",
                                            canon_desig,
                                            thread_len / pitch
                                        ),
                                    ));
                                }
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
                let pattern_thread = self.pattern_threads.get(&feat.id).cloned();
                let resolved_thread = if let Some(ref spec) = pattern_thread {
                    let trimmed = spec.designation.trim();
                    if let Some(iso) = lookup_thread_spec(trimmed) {
                        let left_hand =
                            spec.left_hand || trimmed.to_ascii_uppercase().contains("LH");
                        Some((iso, spec.modeled_3d, left_hand))
                    } else {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            format!(
                                "Ungueltige ISO/DIN-Gewindebezeichnung '{}' am Lochkreis '{}' (#{}): nicht in ISO_THREAD_SPECS",
                                spec.designation, feat.name, feat.id
                            ),
                        ));
                        None
                    }
                } else {
                    None
                };

                let eff_dia = if let Some((iso, _, _)) = resolved_thread {
                    if *hole_dia_mm <= 0.0 || (*hole_dia_mm - iso.nominal_dia_mm).abs() < 0.05 {
                        iso.core_drill_mm
                    } else {
                        *hole_dia_mm
                    }
                } else {
                    *hole_dia_mm
                };

                if !plane.is_valid()
                    || *count == 0
                    || *count > 256
                    || !valid_pos(eff_dia, 0.0)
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
                    let hr = (eff_dia * 0.5).max(0.2);
                    let d = if *through_all {
                        dynamic_through_all_depth(&base)
                    } else {
                        *depth_mm
                    };
                    let n = *count;
                    let vol_before = base.mass_properties().volume_mm3;
                    let orig_base = base.deep_copy().ok();
                    let prev_tnp = self.tnp_registry.clone();
                    let prev_threads_len = self.explicit_threads.len();
                    let mut acc = base;
                    let mut pat_mutated = false;
                    let mut warned_turns = false;
                    let mut try_directions: Vec<(f64, [f64; 3])> = vec![(d, frame.normal)];
                    if !*through_all {
                        try_directions
                            .push((-d, [-frame.normal[0], -frame.normal[1], -frame.normal[2]]));
                    }
                    let mut attempt_idx = 0usize;
                    while attempt_idx < try_directions.len() {
                        let (eff_d, eff_normal) = try_directions[attempt_idx];
                        if attempt_idx > 0 {
                            self.explicit_threads.truncate(prev_threads_len);
                            self.tnp_registry = prev_tnp.clone();
                            self.tnp_advanced_inline = false;
                            if let Some(ref orig) = orig_base {
                                if let Ok(copy) = orig.deep_copy() {
                                    acc = copy;
                                }
                            }
                            pat_mutated = false;
                        }
                        for i in 0..n {
                            let ang =
                                (start_angle_deg + (i as f64) * 360.0 / (n as f64)).to_radians();
                            let cx = bcr * ang.cos();
                            let cy = bcr * ang.sin();
                            let hole_world = frame.to_world(cx, cy).to_array();
                            let pre_slab_bounds = if *through_all && resolved_thread.is_some() {
                                local_ray_slab_bounds(&acc, hole_world, eff_normal)
                            } else {
                                None
                            };
                            let mut this_hole_cut = false;
                            match BrepSolid::extrude_circle(
                                frame,
                                [cx, cy],
                                hr,
                                eff_d,
                                *through_all,
                            ) {
                                Ok(hole) => match acc.cut(&hole) {
                                    Ok(res) => {
                                        self.step_tnp_on_solid(feat.id, true, &res);
                                        acc = res;
                                        pat_mutated = true;
                                        this_hole_cut = true;
                                    }
                                    Err(e) => self
                                        .diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                },
                                Err(e) => self
                                    .diagnostics
                                    .push(FeatureDiagnostic::kernel(feat.id, &e)),
                            }

                            if this_hole_cut {
                                if let Some((iso, modeled_3d, left_hand)) = resolved_thread {
                                    let normal = eff_normal;
                                    let (thread_start, thread_len) = if *through_all {
                                        let (t_lo, t_hi) = pre_slab_bounds
                                            .or_else(|| {
                                                let tmp_mesh = acc.tessellate(0.5, 0.35);
                                                mesh_local_hole_bounds_along(
                                                    &tmp_mesh,
                                                    hole_world,
                                                    normal,
                                                    hr + 0.75,
                                                )
                                            })
                                            .unwrap_or_else(|| {
                                                solid_axial_bounds_along(&acc, hole_world, normal)
                                            });
                                        let span = (t_hi - t_lo).clamp(iso.pitch_mm * 0.5, 500.0);
                                        (
                                            [
                                                hole_world[0] + normal[0] * t_lo,
                                                hole_world[1] + normal[1] * t_lo,
                                                hole_world[2] + normal[2] * t_lo,
                                            ],
                                            span,
                                        )
                                    } else {
                                        (hole_world, (*depth_mm).clamp(iso.pitch_mm * 0.5, 500.0))
                                    };

                                    let mut thread_ok = true;
                                    if modeled_3d {
                                        if !warned_turns
                                            && iso.pitch_mm > 0.0
                                            && thread_len > 80.0 * iso.pitch_mm
                                        {
                                            warned_turns = true;
                                            self.diagnostics.push(FeatureDiagnostic::warning(
                                                feat.id,
                                                DiagCode::InvalidParameter,
                                                format!(
                                                    "3D-Helixgewinde '{}' überschreitet 80 Windungen ({:.1} > 80): hohe B-Rep-Komplexität – symbolisches Gewinde empfohlen",
                                                    iso.designation,
                                                    thread_len / iso.pitch_mm
                                                ),
                                            ));
                                        }
                                        match acc.apply_helical_thread(
                                            thread_start,
                                            normal,
                                            iso.nominal_dia_mm,
                                            iso.pitch_mm,
                                            thread_len,
                                            true,
                                            left_hand,
                                        ) {
                                            Ok(res) => {
                                                self.step_tnp_on_solid(feat.id, true, &res);
                                                acc = res;
                                                pat_mutated = true;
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
                                            thread_start[0] + normal[0] * (0.5 * thread_len),
                                            thread_start[1] + normal[1] * (0.5 * thread_len),
                                            thread_start[2] + normal[2] * (0.5 * thread_len),
                                        ];
                                        let mut dt = DetectedThread::explicit(
                                            0,
                                            iso.designation,
                                            iso.nominal_dia_mm,
                                            iso.pitch_mm,
                                            iso.core_drill_mm,
                                            thread_len,
                                            mid_origin,
                                            normal,
                                            true,
                                            left_hand,
                                            modeled_3d,
                                        );
                                        if modeled_3d {
                                            dt.source =
                                                threads::ThreadDetectionSource::Modeled3DHelix;
                                            dt.label_de = format_modeled_3d_thread_label_de(
                                                iso.designation,
                                                true,
                                                left_hand,
                                                iso.pitch_mm,
                                            );
                                        }
                                        self.explicit_threads.push(dt);
                                    }
                                }
                            }
                        }
                        if pat_mutated {
                            let vol_after = acc.mass_properties().volume_mm3;
                            if !cut_removed_zero_material(vol_before, vol_after) {
                                break;
                            }
                            // `CircularHolePattern` has no `reverse` flag: when a blind pattern is
                            // placed on an outer face (e.g. `Top` @ +18 mm), `+normal` points into
                            // air; retry `-normal` inward before rejecting as a genuine air-cut.
                            if attempt_idx + 1 < try_directions.len() {
                                attempt_idx += 1;
                                continue;
                            }
                            self.explicit_threads.truncate(prev_threads_len);
                            self.tnp_registry = prev_tnp;
                            self.tnp_advanced_inline = false;
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                AIR_CUT_ERROR_MSG,
                            ));
                            if let Some(orig) = orig_base {
                                acc = orig;
                            }
                            pat_mutated = false;
                        }
                        break;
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
                radius_end_mm,
            } => {
                let end_invalid = radius_end_mm.is_some_and(|r2| !valid_pos(r2, 0.0));
                if !valid_pos(*radius_mm, 0.0) || end_invalid {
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
                            let key_lbl = self.format_tnp_edge_key_label(feat.id, idx);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Kantenreferenz #{idx}{key_lbl} mehrdeutig – bitte neu auswählen"
                                ),
                            ));
                            return;
                        }
                        if let Some(&idx) = res.missing.first() {
                            let key_lbl = self.format_tnp_edge_key_label(feat.id, idx);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Kantenreferenz #{idx}{key_lbl} nicht mehr gefunden"),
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
                    let Some(base) = self.current_solid.as_ref() else {
                        return;
                    };
                    let fillet_res = match *radius_end_mm {
                        Some(r2) if (r2 - *radius_mm).abs() > 1e-6 => {
                            base.variable_fillet(&target_ids, *radius_mm, r2)
                        }
                        _ => base.fillet(&target_ids, *radius_mm),
                    };
                    match fillet_res {
                        Ok(res) => {
                            let q = res.audit_operation_quality(Some(base), "Fillet", true);
                            if !q.topology_valid
                                || !q.watertight
                                || !q.volume_after_mm3.is_finite()
                                || q.volume_after_mm3 <= 0.0
                            {
                                let probe_max_r = radius_end_mm
                                    .filter(|r2| r2.is_finite())
                                    .map_or(*radius_mm, |r2| radius_mm.max(r2));
                                let max_r = base.find_max_fillet_radius(&target_ids, probe_max_r);
                                let hint = max_r
                                    .map(|rm| {
                                        format!(
                                            " — maximal möglicher Radius an diesen Kanten: ~{rm:.2} mm"
                                        )
                                    })
                                    .unwrap_or_default();
                                let fail_rep = crate::failure::GeometryFailureReport::size_refusal(
                                    "fillet",
                                    101,
                                    "eval::fillet",
                                    crate::failure::FitMeasure::Radius,
                                    probe_max_r,
                                    max_r,
                                    target_ids.first().copied(),
                                );
                                self.diagnostics.push(
                                    FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::Kernel,
                                        format!(
                                            "Verrundung R={:.2} mm ergab ungültige B-Rep-Topologie (atomarer Rollback){hint}",
                                            probe_max_r
                                        ),
                                    )
                                    .with_failure_report(fail_rep),
                                );
                                self.last_operation_quality = Some(q);
                            } else {
                                self.last_operation_quality = Some(q);
                                self.set_solid(Some(res));
                            }
                        }
                        Err(e) => {
                            let probe_max_r = radius_end_mm
                                .filter(|r2| r2.is_finite())
                                .map_or(*radius_mm, |r2| radius_mm.max(r2));
                            let max_r = base.find_max_fillet_radius(&target_ids, probe_max_r);
                            let hint = max_r
                                .map(|rm| {
                                    format!(
                                        " — maximal möglicher Radius an diesen Kanten: ~{rm:.2} mm"
                                    )
                                })
                                .unwrap_or_default();
                            let fit = max_r.map(|rm| {
                                crate::failure::GeometryFit::closed(
                                    rm,
                                    crate::failure::FitMeasure::Radius,
                                    crate::failure::FitBound::AtMost,
                                    target_ids.first().copied(),
                                )
                            });
                            let fail_rep = crate::failure::GeometryFailureReport::from_kernel_error(
                                "fillet",
                                "eval::fillet",
                                &e,
                                fit,
                            );
                            let mut diag = FeatureDiagnostic::kernel(feat.id, &e)
                                .with_failure_report(fail_rep);
                            if !hint.is_empty() {
                                diag.message.push_str(&hint);
                            }
                            self.diagnostics.push(diag);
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
                            let key_lbl = self.format_tnp_edge_key_label(feat.id, idx);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Kantenreferenz #{idx}{key_lbl} mehrdeutig – bitte neu auswählen"
                                ),
                            ));
                            return;
                        }
                        if let Some(&idx) = res.missing.first() {
                            let key_lbl = self.format_tnp_edge_key_label(feat.id, idx);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Kantenreferenz #{idx}{key_lbl} nicht mehr gefunden"),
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
                    let Some(base) = self.current_solid.as_ref() else {
                        return;
                    };
                    let chamfer_res = base.chamfer(&target_ids, *distance_mm);
                    match chamfer_res {
                        Ok(res) => {
                            let q = res.audit_operation_quality(Some(base), "Chamfer", true);
                            if !q.topology_valid
                                || !q.watertight
                                || !q.volume_after_mm3.is_finite()
                                || q.volume_after_mm3 <= 0.0
                            {
                                let max_d =
                                    base.find_max_chamfer_distance(&target_ids, *distance_mm);
                                let hint = max_d
                                    .map(|dm| {
                                        format!(" — maximal möglicher Fasenabstand: ~{dm:.2} mm")
                                    })
                                    .unwrap_or_default();
                                let fail_rep = crate::failure::GeometryFailureReport::size_refusal(
                                    "chamfer",
                                    102,
                                    "eval::chamfer",
                                    crate::failure::FitMeasure::ChamferDistance,
                                    *distance_mm,
                                    max_d,
                                    target_ids.first().copied(),
                                );
                                self.diagnostics.push(
                                    FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::Kernel,
                                        format!(
                                            "Fase d={:.2} mm ergab ungültige B-Rep-Topologie (atomarer Rollback){hint}",
                                            *distance_mm
                                        ),
                                    )
                                    .with_failure_report(fail_rep),
                                );
                                self.last_operation_quality = Some(q);
                            } else {
                                self.last_operation_quality = Some(q);
                                self.set_solid(Some(res));
                            }
                        }
                        Err(e) => {
                            let max_d = base.find_max_chamfer_distance(&target_ids, *distance_mm);
                            let hint = max_d
                                .map(|dm| format!(" — maximal möglicher Fasenabstand: ~{dm:.2} mm"))
                                .unwrap_or_default();
                            let fit = max_d.map(|dm| {
                                crate::failure::GeometryFit::closed(
                                    dm,
                                    crate::failure::FitMeasure::ChamferDistance,
                                    crate::failure::FitBound::AtMost,
                                    target_ids.first().copied(),
                                )
                            });
                            let fail_rep = crate::failure::GeometryFailureReport::from_kernel_error(
                                "chamfer",
                                "eval::chamfer",
                                &e,
                                fit,
                            );
                            let mut diag = FeatureDiagnostic::kernel(feat.id, &e)
                                .with_failure_report(fail_rep);
                            if !hint.is_empty() {
                                diag.message.push_str(&hint);
                            }
                            self.diagnostics.push(diag);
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
            FeatureKind::Shell {
                remove_face_ids,
                face_signatures,
                thickness_mm,
                face_thickness_overrides,
            } => {
                let ov_invalid = face_thickness_overrides
                    .iter()
                    .any(|&(_, t)| !valid_pos(t, 0.0));
                if !valid_pos(*thickness_mm, 0.0) || ov_invalid {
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
                    let tnp_keys_opt = self.tnp_face_refs.get(&feat.id).cloned();
                    let has_combined_ov_tnp = !face_thickness_overrides.is_empty()
                        && tnp_keys_opt.as_ref().is_some_and(|k| {
                            k.len() == remove_face_ids.len() + face_thickness_overrides.len()
                        });
                    let has_tnp = tnp_keys_opt.as_ref().is_some_and(|v| !v.is_empty());

                    let target_ids = if has_combined_ov_tnp {
                        let Some(tnp_keys) = tnp_keys_opt.as_ref() else {
                            return;
                        };
                        let rem_keys = &tnp_keys[..remove_face_ids.len()];
                        let policy = crate::tnp::TnpResolutionPolicy::ExactOne;
                        let mut ids = Vec::new();
                        let mut missing_hit: Option<(usize, &crate::tnp::TnpFaceKey)> = None;
                        let mut ambig_hit: Option<(usize, &crate::tnp::TnpFaceKey)> = None;
                        for (idx, k) in rem_keys.iter().enumerate() {
                            match self.resolve_tnp_face_with_hint(
                                k,
                                face_signatures.get(idx),
                                policy,
                            ) {
                                crate::tnp::TnpResolutionOutcome::Resolved(hits)
                                    if !hits.is_empty() =>
                                {
                                    for h in hits {
                                        if !ids.contains(&h) {
                                            ids.push(h);
                                        }
                                    }
                                }
                                crate::tnp::TnpResolutionOutcome::AmbiguousSplit(_) => {
                                    ambig_hit = Some((idx, k));
                                    break;
                                }
                                crate::tnp::TnpResolutionOutcome::Missing
                                | crate::tnp::TnpResolutionOutcome::Resolved(_) => {
                                    missing_hit = Some((idx, k));
                                    break;
                                }
                            }
                        }
                        if let Some((idx, k)) = ambig_hit {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Flächenreferenz #{idx} [TNP {k}] mehrdeutig – bitte neu auswählen"
                                ),
                            ));
                            return;
                        }
                        if let Some((idx, k)) = missing_hit {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Flächenreferenz #{idx} [TNP {k}] nicht mehr gefunden"),
                            ));
                            return;
                        }
                        ids
                    } else if !has_tnp && face_signatures.is_empty() {
                        remove_face_ids.clone()
                    } else {
                        let rem_sigs = if face_signatures.len() >= remove_face_ids.len()
                            && !remove_face_ids.is_empty()
                        {
                            &face_signatures[..remove_face_ids.len()]
                        } else {
                            face_signatures.as_slice()
                        };
                        let res =
                            self.resolve_faces_for_feature(feat.id, remove_face_ids, rem_sigs);
                        if let Some(&idx) = res.ambiguous.first() {
                            let key_lbl = self.format_tnp_face_key_label(feat.id, idx);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Flächenreferenz #{idx}{key_lbl} mehrdeutig – bitte neu auswählen"
                                ),
                            ));
                            return;
                        }
                        if let Some(&idx) = res.missing.first() {
                            let key_lbl = self.format_tnp_face_key_label(feat.id, idx);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Flächenreferenz #{idx}{key_lbl} nicht mehr gefunden"),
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

                    let resolved_overrides: Vec<(u32, f64)> = if face_thickness_overrides.is_empty()
                    {
                        Vec::new()
                    } else if has_combined_ov_tnp {
                        let Some(tnp_keys) = tnp_keys_opt.as_ref() else {
                            return;
                        };
                        let ov_keys = &tnp_keys[remove_face_ids.len()..];
                        let mut out_ov = Vec::with_capacity(face_thickness_overrides.len());
                        let mut used_ov_fids: HashSet<u32> =
                            HashSet::with_capacity(face_thickness_overrides.len());
                        for (ov_idx, (k, &(_raw_fid, ov_t))) in ov_keys
                            .iter()
                            .zip(face_thickness_overrides.iter())
                            .enumerate()
                        {
                            // Fail-closed TNP override resolution: NEVER fall back to stale raw_fid
                            // on Missing or AmbiguousSplit! Any deleted or split override face MUST
                            // block the shell with an explicit diagnostic naming the TNP key.
                            match self.tnp_registry.resolve_face_with_policy(
                                k,
                                crate::tnp::TnpResolutionPolicy::ExactOne,
                            ) {
                                crate::tnp::TnpResolutionOutcome::Resolved(hits)
                                    if hits.len() == 1 =>
                                {
                                    let h = hits[0];
                                    if !used_ov_fids.insert(h) {
                                        self.diagnostics.push(FeatureDiagnostic::error(
                                            feat.id,
                                            DiagCode::AmbiguousReference,
                                            format!(
                                                "Shell-Wandstärken-Override #{ov_idx} [TNP {k}] kollidiert mit bereits zugewiesener Fläche #{h} – bitte neu auswählen"
                                            ),
                                        ));
                                        return;
                                    }
                                    if !target_ids.contains(&h) {
                                        out_ov.push((h, ov_t));
                                    }
                                }
                                crate::tnp::TnpResolutionOutcome::AmbiguousSplit(_) => {
                                    self.diagnostics.push(FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::AmbiguousReference,
                                        format!(
                                            "Shell-Wandstärken-Override #{ov_idx} [TNP {k}] mehrdeutig aufgespalten – bitte Fläche neu auswählen"
                                        ),
                                    ));
                                    return;
                                }
                                crate::tnp::TnpResolutionOutcome::Missing
                                | crate::tnp::TnpResolutionOutcome::Resolved(_) => {
                                    self.diagnostics.push(FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::MissingReference,
                                        format!(
                                            "Shell-Wandstärken-Override #{ov_idx} [TNP {k}] nicht mehr gefunden"
                                        ),
                                    ));
                                    return;
                                }
                            }
                        }
                        out_ov
                    } else if has_tnp
                        && tnp_keys_opt
                            .as_ref()
                            .is_some_and(|k| k.len() != remove_face_ids.len())
                    {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            "Unvollständige TNP-Bindung für Shell-Wandstärken-Overrides – bitte Flächen neu auswählen",
                        ));
                        return;
                    } else if face_signatures.len()
                        == remove_face_ids.len() + face_thickness_overrides.len()
                    {
                        // Genuine legacy signature path (no TNP override keys): resolve EVERY
                        // override individually and fail closed on missing/ambiguous/collision so
                        // thicknesses can NEVER shift off-by-one onto an unrelated face!
                        let ov_sigs = &face_signatures[remove_face_ids.len()..];
                        if self.get_or_build_resolve_mesh().is_none() {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                "Shell-Wandstärken-Overrides konnten ohne B-Rep-Netz nicht aufgelöst werden",
                            ));
                            return;
                        }
                        let mut out_ov = Vec::with_capacity(face_thickness_overrides.len());
                        let mut used_ov_fids: HashSet<u32> =
                            HashSet::with_capacity(face_thickness_overrides.len());
                        let mut pending_uncertain: Vec<(usize, f64)> = Vec::new();
                        for (ov_idx, (&(raw_fid, ov_t), sig)) in face_thickness_overrides
                            .iter()
                            .zip(ov_sigs.iter())
                            .enumerate()
                        {
                            let Some(m) = self.cached_mesh.as_ref() else {
                                return;
                            };
                            let rid = if sig.is_cleared() {
                                if raw_fid == 0 || !m.faces.iter().any(|f| f.id == raw_fid) {
                                    self.diagnostics.push(FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::MissingReference,
                                        format!(
                                            "Shell-Wandstärken-Override #{ov_idx} (Fläche #{raw_fid}) nicht mehr gefunden"
                                        ),
                                    ));
                                    return;
                                }
                                raw_fid
                            } else {
                                let res = resolve_faces(m, &[raw_fid], std::slice::from_ref(sig));
                                if !res.ambiguous.is_empty() {
                                    self.diagnostics.push(FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::AmbiguousReference,
                                        format!(
                                            "Shell-Wandstärken-Override #{ov_idx} mehrdeutig – bitte neu auswählen"
                                        ),
                                    ));
                                    return;
                                }
                                if !res.missing.is_empty() || res.ids.is_empty() {
                                    self.diagnostics.push(FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::MissingReference,
                                        format!(
                                            "Shell-Wandstärken-Override #{ov_idx} nicht mehr gefunden"
                                        ),
                                    ));
                                    return;
                                }
                                for (_, diff) in res.uncertain {
                                    pending_uncertain.push((ov_idx, diff));
                                }
                                res.ids[0]
                            };
                            if !used_ov_fids.insert(rid) {
                                self.diagnostics.push(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::AmbiguousReference,
                                    format!(
                                        "Shell-Wandstärken-Override #{ov_idx} kollidiert auf Fläche #{rid} – bitte neu auswählen"
                                    ),
                                ));
                                return;
                            }
                            if !target_ids.contains(&rid) {
                                out_ov.push((rid, ov_t));
                            }
                        }
                        for (ov_idx, diff) in pending_uncertain {
                            self.diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::ReferenceUncertain,
                                format!(
                                    "Shell-Wandstärken-Override #{ov_idx} unsicher (Abweichung {diff:.1})"
                                ),
                            ));
                        }
                        out_ov
                    } else {
                        face_thickness_overrides.clone()
                    };

                    let Some(base) = self.current_solid.as_ref() else {
                        return;
                    };
                    let base_mp = base.mass_properties();
                    let span_x = (base_mp.bbox_max[0] - base_mp.bbox_min[0]).abs();
                    let span_y = (base_mp.bbox_max[1] - base_mp.bbox_min[1]).abs();
                    let span_z = (base_mp.bbox_max[2] - base_mp.bbox_min[2]).abs();
                    let min_span = span_x.min(span_y).min(span_z);
                    let max_t = resolved_overrides
                        .iter()
                        .map(|&(_, t)| t)
                        .fold(*thickness_mm, f64::max);
                    if min_span.is_finite() && min_span > 1e-3 && max_t >= 0.49 * min_span {
                        let max_wall = base
                            .find_max_shell_thickness(&target_ids, 0.48 * min_span)
                            .unwrap_or(0.48 * min_span);
                        let fail_rep = crate::failure::GeometryFailureReport::size_refusal(
                            "shell",
                            201,
                            "eval::shell",
                            crate::failure::FitMeasure::WallThickness,
                            max_t,
                            Some(max_wall),
                            target_ids.first().copied(),
                        );
                        self.diagnostics.push(
                            FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                format!(
                                    "Wandstärke ({max_t:.2} mm) überschreitet halbe minimale Bauteilabmessung ({min_span:.2} mm) — garantierte Selbstüberschneidung; maximal baubar: <= {max_wall:.2} mm"
                                ),
                            )
                            .with_failure_report(fail_rep),
                        );
                        return;
                    }
                    let shell_res = if resolved_overrides.is_empty() {
                        base.shell(&target_ids, *thickness_mm)
                    } else {
                        base.multi_thickness_shell(&target_ids, *thickness_mm, &resolved_overrides)
                    };
                    match shell_res {
                        Ok(res) => {
                            let q = res.audit_operation_quality(Some(base), "Shell", true);
                            let invalid_shell = !q.topology_valid
                                || !q.watertight
                                || !q.volume_after_mm3.is_finite()
                                || q.volume_after_mm3 <= 0.0
                                || (base_mp.volume_mm3 > 0.0
                                    && q.volume_after_mm3 >= base_mp.volume_mm3);
                            if invalid_shell {
                                let probe_max_t = resolved_overrides.iter().fold(
                                    *thickness_mm,
                                    |acc, &(_, t)| if t.is_finite() { acc.max(t) } else { acc },
                                );
                                let max_w = base.find_max_shell_thickness(&target_ids, probe_max_t);
                                let hint = max_w
                                    .map(|wm| {
                                        format!(" — maximal mögliche Wandstärke: ~{wm:.2} mm")
                                    })
                                    .unwrap_or_default();
                                let fail_rep = crate::failure::GeometryFailureReport::size_refusal(
                                    "shell",
                                    201,
                                    "eval::shell",
                                    crate::failure::FitMeasure::WallThickness,
                                    probe_max_t,
                                    max_w,
                                    target_ids.first().copied(),
                                );
                                self.diagnostics.push(
                                    FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::Kernel,
                                        format!(
                                            "Wandstärke (Shell t={:.2} mm) ergab ungültige oder selbstüberschneidende Topologie (atomarer Rollback auf Ausgangskörper){hint}",
                                            probe_max_t
                                        ),
                                    )
                                    .with_failure_report(fail_rep),
                                );
                                self.last_operation_quality = Some(q);
                            } else {
                                self.last_operation_quality = Some(q);
                                self.set_solid(Some(res));
                            }
                        }
                        Err(e) => {
                            let probe_max_t =
                                resolved_overrides
                                    .iter()
                                    .fold(*thickness_mm, |acc, &(_, t)| {
                                        if t.is_finite() {
                                            acc.max(t)
                                        } else {
                                            acc
                                        }
                                    });
                            let max_w = base.find_max_shell_thickness(&target_ids, probe_max_t);
                            let hint = max_w
                                .map(|wm| format!(" — maximal mögliche Wandstärke: ~{wm:.2} mm"))
                                .unwrap_or_default();
                            let fit = max_w.map(|wm| {
                                crate::failure::GeometryFit::closed(
                                    wm,
                                    crate::failure::FitMeasure::WallThickness,
                                    crate::failure::FitBound::AtMost,
                                    target_ids.first().copied(),
                                )
                            });
                            let fail_rep = crate::failure::GeometryFailureReport::from_kernel_error(
                                "shell",
                                "eval::shell",
                                &e,
                                fit,
                            );
                            let mut diag = FeatureDiagnostic::kernel(feat.id, &e)
                                .with_failure_report(fail_rep);
                            if !hint.is_empty() {
                                diag.message.push_str(&hint);
                            }
                            self.diagnostics.push(diag);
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
                    Ok(part) => self.apply_boolean_or_restore(feat.id, part, false),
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
                                Ok(part) => self.apply_boolean_or_restore(feat.id, part, false),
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
                                            self.apply_boolean_or_restore(feat.id, pipe, *cut);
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
                            Ok(pipe) => self.apply_boolean_or_restore(feat.id, pipe, *cut),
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
                        let Some(base) = self.take_solid() else {
                            return;
                        };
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
                            let sigs: &[FaceSignature] = if face_signature.is_cleared() {
                                &[]
                            } else {
                                std::slice::from_ref(face_signature)
                            };
                            match self.resolve_planar_anchor_frame(feat.id, *face_id, sigs) {
                                Ok((face_frame, uncertain)) => {
                                    for (idx, diff) in uncertain {
                                        self.diagnostics.push(FeatureDiagnostic::warning(
                                            feat.id,
                                            DiagCode::ReferenceUncertain,
                                            format!("Flächenreferenz #{idx} für Bezugsebene verschoben (Abweichung {diff:.1})"),
                                        ));
                                    }
                                    Ok((face_frame.offset(*offset_mm), 0.0))
                                }
                                Err(DiagCode::AmbiguousReference) => {
                                    let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                                    Err(FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::AmbiguousReference,
                                        format!(
                                            "Flächenreferenz #0{key_lbl} mehrdeutig – Bezugsebene abgebrochen"
                                        ),
                                    ))
                                }
                                Err(_) => {
                                    let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                                    Err(FeatureDiagnostic::error(
                                        feat.id,
                                        DiagCode::MissingReference,
                                        format!(
                                            "Referenzierte Fläche{key_lbl} für Bezugsebene nicht mehr vorhanden oder nicht planar"
                                        ),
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
                            let sig1: &[FaceSignature] = if face1_signature.is_cleared() {
                                &[]
                            } else {
                                std::slice::from_ref(face1_signature)
                            };
                            let sig2: &[FaceSignature] = if face2_signature.is_cleared() {
                                &[]
                            } else {
                                std::slice::from_ref(face2_signature)
                            };
                            let raw_keys_opt = self.tnp_face_refs.get(&feat.id).cloned();
                            if raw_keys_opt
                                .as_ref()
                                .is_some_and(|v| !v.is_empty() && v.len() < 2)
                            {
                                let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::MissingReference,
                                    format!(
                                        "Unvollständige TNP-Flächenreferenz{key_lbl} für Mittelebene"
                                    ),
                                ))
                            } else {
                                let keys_opt = raw_keys_opt.filter(|v| v.len() >= 2);
                                type MidplaneEndResult =
                                    (Option<u32>, PlaneFrame, Vec<(usize, f64)>);
                                let resolve_midplane_frame = |st: &mut Self,
                                                              key_opt: Option<
                                    &crate::tnp::TnpFaceKey,
                                >,
                                                              raw_id: u32,
                                                              sigs: &[FaceSignature]|
                                 -> Result<
                                    MidplaneEndResult,
                                    DiagCode,
                                > {
                                    if let Some(k) = key_opt {
                                        return match st.resolve_tnp_face_with_hint(
                                            k,
                                            sigs.first(),
                                            crate::tnp::TnpResolutionPolicy::ExactOne,
                                        ) {
                                            crate::tnp::TnpResolutionOutcome::Resolved(hits)
                                                if !hits.is_empty() =>
                                            {
                                                let fid = hits[0];
                                                let frame = st
                                                    .current_solid
                                                    .as_ref()
                                                    .and_then(|s| s.planar_face_frame(fid))
                                                    .ok_or(DiagCode::MissingReference)?;
                                                Ok((Some(fid), frame, Vec::new()))
                                            }
                                            crate::tnp::TnpResolutionOutcome::AmbiguousSplit(
                                                cands,
                                            ) => {
                                                if let Some(solid) = st.current_solid.as_ref() {
                                                    if let Some(frame) =
                                                        Self::coplanar_split_plane_frame(
                                                            solid, &cands,
                                                        )
                                                    {
                                                        return Ok((None, frame, Vec::new()));
                                                    }
                                                }
                                                Err(DiagCode::AmbiguousReference)
                                            }
                                            crate::tnp::TnpResolutionOutcome::Missing
                                            | crate::tnp::TnpResolutionOutcome::Resolved(_) => {
                                                // Strict TNP invariant: when an explicit TNP key exists,
                                                // a deleted face MUST fail closed with MissingReference
                                                // rather than silently jumping to an unrelated planar face!
                                                Err(DiagCode::MissingReference)
                                            }
                                        };
                                    }
                                    let mesh = st
                                        .get_or_build_resolve_mesh()
                                        .ok_or(DiagCode::MissingReference)?;
                                    let res = resolve_faces(mesh, &[raw_id], sigs);
                                    if !res.ambiguous.is_empty() {
                                        return Err(DiagCode::AmbiguousReference);
                                    }
                                    if !res.missing.is_empty() || res.ids.is_empty() {
                                        return Err(DiagCode::MissingReference);
                                    }
                                    let fid = res.ids[0];
                                    let frame = st
                                        .current_solid
                                        .as_ref()
                                        .and_then(|s| s.planar_face_frame(fid))
                                        .ok_or(DiagCode::MissingReference)?;
                                    Ok((Some(fid), frame, res.uncertain))
                                };
                                let r1 = resolve_midplane_frame(
                                    self,
                                    keys_opt.as_ref().map(|k| &k[0]),
                                    *face1_id,
                                    sig1,
                                );
                                let r2 = resolve_midplane_frame(
                                    self,
                                    keys_opt.as_ref().map(|k| &k[1]),
                                    *face2_id,
                                    sig2,
                                );
                                match (r1, r2) {
                                    (Err(DiagCode::AmbiguousReference), _) => {
                                        let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                                        Err(FeatureDiagnostic::error(
                                            feat.id,
                                            DiagCode::AmbiguousReference,
                                            format!(
                                                "Flächenreferenz #0{key_lbl} für Mittelebene mehrdeutig – bitte Flächen neu wählen"
                                            ),
                                        ))
                                    }
                                    (_, Err(DiagCode::AmbiguousReference)) => {
                                        let key_lbl = self.format_tnp_face_key_label(feat.id, 1);
                                        Err(FeatureDiagnostic::error(
                                            feat.id,
                                            DiagCode::AmbiguousReference,
                                            format!(
                                                "Flächenreferenz #1{key_lbl} für Mittelebene mehrdeutig – bitte Flächen neu wählen"
                                            ),
                                        ))
                                    }
                                    (Err(_), _) => {
                                        let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                                        Err(FeatureDiagnostic::error(
                                            feat.id,
                                            DiagCode::MissingReference,
                                            format!(
                                                "Flächenreferenz #0{key_lbl} für die Mittelebene nicht mehr gefunden oder nicht planar"
                                            ),
                                        ))
                                    }
                                    (_, Err(_)) => {
                                        let key_lbl = self.format_tnp_face_key_label(feat.id, 1);
                                        Err(FeatureDiagnostic::error(
                                            feat.id,
                                            DiagCode::MissingReference,
                                            format!(
                                                "Flächenreferenz #1{key_lbl} für die Mittelebene nicht mehr gefunden oder nicht planar"
                                            ),
                                        ))
                                    }
                                    (Ok((id1, f1, u1)), Ok((id2, f2, u2))) => {
                                        let same_plane = {
                                            let dn = f1.normal[0] * f2.normal[0]
                                                + f1.normal[1] * f2.normal[1]
                                                + f1.normal[2] * f2.normal[2];
                                            let gap = ((f1.origin[0] - f2.origin[0])
                                                * f1.normal[0]
                                                + (f1.origin[1] - f2.origin[1]) * f1.normal[1]
                                                + (f1.origin[2] - f2.origin[2]) * f1.normal[2])
                                                .abs();
                                            dn.abs() > 0.9999 && gap < 1e-4
                                        };
                                        if (id1.is_some() && id1 == id2) || same_plane {
                                            Err(FeatureDiagnostic::error(
                                                feat.id,
                                                DiagCode::InvalidParameter,
                                                "Mittelebene benötigt zwei unterschiedliche Planflächen",
                                            ))
                                        } else {
                                            for (idx, diff) in u1.into_iter().chain(u2) {
                                                self.diagnostics.push(FeatureDiagnostic::warning(
                                                    feat.id,
                                                    DiagCode::ReferenceUncertain,
                                                    format!(
                                                        "Mittelebene-Flächenreferenz #{idx} mit Abweichung ({diff:.1} mm) aufgelöst"
                                                    ),
                                                ));
                                            }
                                            match PlaneFrame::midplane(&f1, &f2) {
                                                Some(mid) => Ok((mid, 0.0)),
                                                None => Err(FeatureDiagnostic::error(
                                                    feat.id,
                                                    DiagCode::InvalidParameter,
                                                    "Mittelebene konnte nicht berechnet werden",
                                                )),
                                            }
                                        }
                                    }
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
                            let sigs: &[FaceSignature] = if face_signature.is_cleared() {
                                &[]
                            } else {
                                std::slice::from_ref(face_signature)
                            };
                            let res = self.resolve_faces_for_feature(feat.id, &[*face_id], sigs);
                            if !res.ambiguous.is_empty() {
                                let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::AmbiguousReference,
                                    format!(
                                        "Zylinderfläche{key_lbl} für Tangentialebene mehrdeutig"
                                    ),
                                ))
                            } else if !res.missing.is_empty() || res.ids.is_empty() {
                                let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                                Err(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::MissingReference,
                                    format!(
                                        "Referenzierte Zylinderfläche{key_lbl} nicht mehr vorhanden"
                                    ),
                                ))
                            } else if let Some(tf) = self
                                .current_solid
                                .as_ref()
                                .and_then(|s| s.cylindrical_face_tangent(res.ids[0], *angle_deg))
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
                        Ok(rib) => self.apply_boolean_or_restore(feat.id, rib, false),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
            }
            FeatureKind::MultiSketchLoft { sketch_ids, ruled } => {
                let mut sections: Vec<Vec<[f64; 3]>> = Vec::new();
                let mut any_sketch_failed = false;
                for sid in sketch_ids {
                    if self.failed_sketches.contains(sid) {
                        any_sketch_failed = true;
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!(
                                "Referenzierte Skizze #{sid} ist fehlerhaft – Feature übersprungen"
                            ),
                        ));
                    } else if let Some((frame, profs)) = self.sketches.get(sid) {
                        if profs.is_empty() {
                            any_sketch_failed = true;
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
                            } else {
                                any_sketch_failed = true;
                            }
                        }
                    } else {
                        any_sketch_failed = true;
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Skizze #{sid} nicht gefunden"),
                        ));
                    }
                }
                if any_sketch_failed {
                    // Fail closed: do NOT generate a partial loft when any referenced sketch failed.
                } else if sections.len() >= 2 {
                    match BrepSolid::loft_polygons(&sections, *ruled) {
                        Ok(loft) => self.apply_boolean_or_restore(feat.id, loft, false),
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
            FeatureKind::ImportedStep { path } => {
                match import_cad_file_classified_with_supplemental(path) {
                    Ok((imported, cls_opt, supp_shape_opt)) => {
                        let is_step = path.extension().and_then(|e| e.to_str()).is_some_and(|e| {
                            e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp")
                        });
                        let mut gvp_opt = None;
                        let mut source_sha256: Option<String> = None;
                        let (supp_preview_tris, supp_brep_ascii) = match supp_shape_opt.as_ref() {
                            Some(supp) => {
                                let tris = supp.tessellate(0.5, 0.35).indices.len() / 3;
                                let brep = supp.brep_ascii().ok();
                                (tris, brep)
                            }
                            None => (0, None),
                        };
                        if is_step {
                            if let Some(ref cls) = cls_opt {
                                match cls.mixed_geometry_classification {
                                hainbuch_kernel::StepMixedGeometryClassification::SolidWithSupplementalSurfaces => {
                                    let names = if cls.supplemental_entity_names.is_empty() {
                                        String::new()
                                    } else {
                                        format!(" ({})", cls.supplemental_entity_names.join(", "))
                                    };
                                    self.diagnostics.push(FeatureDiagnostic::warning(
                                        feat.id,
                                        DiagCode::Kernel,
                                        format!(
                                            "STEP-Import: {} ergaenzende Konstruktions-/Hilfs-Shell(s) ({} Flaeche(n), {:.2} mm²){names} vom Haupt-Volumenkoerper getrennt (im Hauptkoerper nicht enthalten; B-Rep-Provenienz separat gesichert, {} Vorschau-Dreiecke)",
                                            cls.supplemental_shell_count,
                                            cls.supplemental_face_count,
                                            cls.supplemental_area_mm2,
                                            supp_preview_tris
                                        ),
                                    ));
                                }
                                hainbuch_kernel::StepMixedGeometryClassification::AmbiguousMixedGeometry => {
                                    self.diagnostics.push(FeatureDiagnostic::warning(
                                        feat.id,
                                        DiagCode::Kernel,
                                        format!(
                                            "STEP-Import WARNUNG (unklare/nicht unterstuetzte Mischgeometrie): {} zusaetzliche Shell(s) ({} Flaeche(n), {:.2} mm²) ausserhalb des Volumenkoerpers erkannt (separat in Provenienz gesichert): {}",
                                            cls.supplemental_shell_count,
                                            cls.supplemental_face_count,
                                            cls.supplemental_area_mm2,
                                            cls.ambiguity_reasons.join("; ")
                                        ),
                                    ));
                                }
                                hainbuch_kernel::StepMixedGeometryClassification::ShellOnly => {
                                    self.diagnostics.push(FeatureDiagnostic::warning(
                                        feat.id,
                                        DiagCode::Kernel,
                                        format!(
                                            "STEP-Import (Flaechenmodell / ShellOnly): 0 Volumenkoerper, {} Shell(s) ({} offen, {} Flaeche(n)) unveraendert uebernommen",
                                            cls.primary_shell_count,
                                            cls.primary_open_shell_count,
                                            cls.primary_face_count
                                        ),
                                    ));
                                }
                                hainbuch_kernel::StepMixedGeometryClassification::CleanSingleSolid
                                | hainbuch_kernel::StepMixedGeometryClassification::CleanMultiSolid => {}
                            }
                            }
                            if let Ok(step_bytes) = std::fs::read(path) {
                                source_sha256 = Some(crate::drawing::sha256_hex(&step_bytes));
                                if let Ok(step_txt) = String::from_utf8(step_bytes) {
                                    let mp = imported.mass_properties();
                                    let char_len = (mp.bbox_max[0] - mp.bbox_min[0])
                                        .abs()
                                        .max((mp.bbox_max[1] - mp.bbox_min[1]).abs())
                                        .max((mp.bbox_max[2] - mp.bbox_min[2]).abs())
                                        .max(1.0);
                                    let gvp = crate::step_validation::verify_step_validation_properties_classified(
                                    &step_txt,
                                    mp.volume_mm3,
                                    mp.surface_area_mm2,
                                    mp.center_of_mass,
                                    Some((mp.bbox_min, mp.bbox_max)),
                                    char_len,
                                    crate::step_validation::CAXIF_DEFAULT_REL_TOL,
                                    cls_opt.as_ref(),
                                );
                                    if gvp.status
                                        == crate::step_validation::StepValidationStatus::Discrepancy
                                    {
                                        self.diagnostics.push(FeatureDiagnostic::warning(
                                            feat.id,
                                            DiagCode::Kernel,
                                            gvp.summary_de.clone(),
                                        ));
                                    }
                                    gvp_opt = Some(gvp);
                                }
                            }
                        }
                        if let Some(cls) = cls_opt {
                            let supp_omitted = cls.supplemental_geometry_omitted_from_primary_solid;
                            self.step_import_reports.insert(
                                feat.id,
                                crate::step_validation::StepImportEvaluationReport {
                                    path: path.display().to_string(),
                                    source_sha256,
                                    classification: cls,
                                    gvp: gvp_opt,
                                    supplemental_geometry_omitted_from_primary_solid: supp_omitted,
                                    supplemental_preview_triangle_count: supp_preview_tris,
                                    supplemental_brep_ascii: supp_brep_ascii,
                                },
                            );
                        }
                        self.apply_boolean_or_restore(feat.id, imported, false);
                    }
                    Err(e) => self
                        .diagnostics
                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                }
            }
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
                let sigs: &[FaceSignature] = if face_signature.is_cleared() {
                    &[]
                } else {
                    std::slice::from_ref(face_signature)
                };
                let (frame, uncertain) = match self
                    .resolve_planar_anchor_frame(feat.id, *face_id, sigs)
                {
                    Ok(res) => res,
                    Err(DiagCode::AmbiguousReference) => {
                        let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::AmbiguousReference,
                            format!(
                                "Flächenreferenz #0{key_lbl} mehrdeutig (nicht koplanare Teilflächen) – Skizze auf Fläche abgebrochen (bitte Fläche neu wählen)"
                            ),
                        ));
                        self.failed_sketches.insert(feat.id);
                        return;
                    }
                    Err(_) => {
                        let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!(
                                "Referenzierte Fläche{key_lbl} nicht mehr vorhanden oder nicht planar – Skizze auf Fläche abgebrochen (letzter gültiger Körper bleibt erhalten)"
                            ),
                        ));
                        self.failed_sketches.insert(feat.id);
                        return;
                    }
                };
                for (idx, diff) in uncertain {
                    self.diagnostics.push(FeatureDiagnostic::warning(
                        feat.id,
                        DiagCode::ReferenceUncertain,
                        format!(
                            "Flächenreferenz #{idx} verschoben/unsicher (Abweichung {diff:.1})"
                        ),
                    ));
                }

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
                self.record_sketch_solve_outcome(feat.id, "Skizze auf Fläche", frame, &sk, report);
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
                            let key_lbl = self.format_tnp_edge_key_label(feat.id, idx);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Kantenreferenz #{idx}{key_lbl} mehrdeutig – bitte neu auswählen"
                                ),
                            ));
                            return;
                        }
                        if let Some(&idx) = res.missing.first() {
                            let key_lbl = self.format_tnp_edge_key_label(feat.id, idx);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Kantenreferenz #{idx}{key_lbl} nicht mehr gefunden"),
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
                    let Some(base) = self.current_solid.as_ref() else {
                        return;
                    };
                    let chamfer_res = base.chamfer_two_dist(&target_ids, *dist1_mm, *dist2_mm);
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
                        let (sec_parts, errs) = extrude_profiles_nested(
                            feat.id, frame, &profiles, *depth_mm, *symmetric,
                        );
                        for e in errs {
                            self.diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                        }
                        let mut sec_iter = sec_parts.into_iter();
                        if let Some((mut sec_solid, mut sec_tnp)) = sec_iter.next() {
                            for (extra, extra_tnp) in sec_iter {
                                match sec_solid.fuse(&extra) {
                                    Ok(fused) => {
                                        sec_tnp = crate::tnp::TnpRegistry::propagate_operation(
                                            feat.id,
                                            &sec_tnp,
                                            Some(&extra_tnp),
                                            &fused,
                                        );
                                        sec_solid = fused;
                                    }
                                    Err(e) => self
                                        .diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                }
                            }
                            if let Some(base) = self.take_solid() {
                                let vol_before = if matches!(op, BooleanOp::Cut) {
                                    base.mass_properties().volume_mm3
                                } else {
                                    0.0
                                };
                                let res = match op {
                                    BooleanOp::Fuse => base.fuse(&sec_solid),
                                    BooleanOp::Cut => base.cut(&sec_solid),
                                    BooleanOp::Common => base.intersect(&sec_solid),
                                };
                                match res {
                                    Ok(out) => {
                                        if matches!(op, BooleanOp::Cut)
                                            && cut_removed_zero_material(
                                                vol_before,
                                                out.mass_properties().volume_mm3,
                                            )
                                        {
                                            self.diagnostics.push(FeatureDiagnostic::error(
                                                feat.id,
                                                DiagCode::InvalidParameter,
                                                AIR_CUT_ERROR_MSG,
                                            ));
                                            self.restore_solid_unchanged(base);
                                        } else {
                                            self.tnp_registry =
                                                crate::tnp::TnpRegistry::propagate_operation(
                                                    feat.id,
                                                    &self.tnp_registry,
                                                    Some(&sec_tnp),
                                                    &out,
                                                );
                                            self.tnp_advanced_inline = true;
                                            self.set_solid(Some(out));
                                        }
                                    }
                                    Err(e) => {
                                        self.diagnostics
                                            .push(FeatureDiagnostic::kernel(feat.id, &e));
                                        self.restore_solid_unchanged(base);
                                    }
                                }
                            } else {
                                self.tnp_registry = sec_tnp;
                                self.tnp_advanced_inline = true;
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
                        let vol_before = base.mass_properties().volume_mm3;
                        let orig_base = base.deep_copy().ok();
                        let prev_tnp = self.tnp_registry.clone();
                        let mut acc = base;
                        let mut rev_mutated = false;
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
                                    Ok(cut_res) => {
                                        self.step_tnp_on_solid(feat.id, true, &cut_res);
                                        acc = cut_res;
                                        rev_mutated = true;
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
                        if rev_mutated {
                            let vol_after = acc.mass_properties().volume_mm3;
                            if cut_removed_zero_material(vol_before, vol_after) {
                                self.tnp_registry = prev_tnp;
                                self.tnp_advanced_inline = false;
                                self.diagnostics.push(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::InvalidParameter,
                                    AIR_CUT_ERROR_MSG,
                                ));
                                if let Some(orig) = orig_base {
                                    acc = orig;
                                }
                                rev_mutated = false;
                            }
                        }
                        if rev_mutated {
                            self.set_solid(Some(acc));
                        } else {
                            self.restore_solid_unchanged(acc);
                        }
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
                                            self.apply_boolean_or_restore(feat.id, swept, *cut);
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
                                if *pitch_mm > 0.0 && eff_len > 80.0 * *pitch_mm {
                                    self.diagnostics.push(FeatureDiagnostic::warning(
                                        feat.id,
                                        DiagCode::InvalidParameter,
                                        format!(
                                            "3D-Helixgewinde '{}' überschreitet 80 Windungen ({:.1} > 80): hohe B-Rep-Komplexität – symbolisches Gewinde empfohlen",
                                            designation,
                                            eff_len / *pitch_mm
                                        ),
                                    ));
                                }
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

                            match base.apply_revolved_groove(
                                center,
                                axis_dir,
                                base_dia,
                                *width_mm,
                                *depth_mm,
                                eff_internal,
                            ) {
                                Ok(res) => {
                                    self.step_tnp_on_solid(feat.id, true, &res);
                                    self.set_solid(Some(res));
                                }
                                Err(e) => {
                                    self.diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e));
                                    self.restore_solid_unchanged(base);
                                }
                            }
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
                        if !has_tnp
                            && !face_ids.is_empty()
                            && face_signatures.len() != face_ids.len()
                        {
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!(
                                    "Unvollstaendige Flaechen-Signaturen ({}/{}) fuer Flaeche loeschen (fail-closed)",
                                    face_signatures.len(),
                                    face_ids.len()
                                ),
                            ));
                            return;
                        }
                        if has_tnp && !face_ids.is_empty() {
                            let tnp_len = self
                                .tnp_face_refs
                                .get(&feat.id)
                                .map_or(0, std::vec::Vec::len);
                            if tnp_len != face_ids.len() {
                                self.diagnostics.push(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::MissingReference,
                                    format!(
                                        "Unvollstaendige TNP-Flaechenreferenzen ({tnp_len}/{}) fuer Flaeche loeschen (fail-closed)",
                                        face_ids.len()
                                    ),
                                ));
                                return;
                            }
                        }
                        let res =
                            self.resolve_faces_for_feature(feat.id, face_ids, face_signatures);
                        if let Some(&idx) = res.ambiguous.first() {
                            let key_lbl = self.format_tnp_face_key_label(feat.id, idx);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Flaechenreferenz #{idx}{key_lbl} mehrdeutig – bitte neu auswaehlen"
                                ),
                            ));
                            return;
                        }
                        if let Some(&idx) = res.missing.first() {
                            let key_lbl = self.format_tnp_face_key_label(feat.id, idx);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Flaechenreferenz #{idx}{key_lbl} nicht mehr gefunden"),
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

                    let Some(base) = self.current_solid.as_ref() else {
                        return;
                    };
                    let res = base.delete_faces(&target_ids);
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
                            let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Flaechenreferenz{key_lbl} mehrdeutig – bitte neu auswaehlen"
                                ),
                            ));
                            return;
                        }
                        if !res.missing.is_empty() || res.ids.is_empty() {
                            let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Referenzierte Flaeche{key_lbl} nicht mehr gefunden"),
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

                    let Some(base) = self.current_solid.as_ref() else {
                        return;
                    };
                    let res = base.move_face(target_id, *offset_mm);
                    match res {
                        Ok(moved) => self.set_solid(Some(moved)),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
            }
            FeatureKind::EditRecognizedHole {
                classification,
                edit_kind,
                wall_face_ids,
                bottom_face_ids,
                wall_face_signatures,
                bottom_face_signatures,
                expected_entry_point_f64,
                expected_axis_dir_f64,
                original_diameter_mm,
                original_depth_mm,
                target_diameter_mm,
                target_depth_mm,
            } => {
                if !classification.supports_direct_edit() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::UnsupportedProfile,
                        format!(
                            "Nicht unterstuetzte Bohrungsgeometrie (E_UNSUPPORTED): {:?} wird nicht direkt bearbeitet",
                            classification
                        ),
                    ));
                    return;
                }
                if *classification == HoleClassification::Through
                    && matches!(
                        edit_kind,
                        RecognizedHoleEditKind::DepthOnly
                            | RecognizedHoleEditKind::DiameterAndDepth
                    )
                {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Tiefenaenderung auf einer Durchgangsbohrung ist nicht zulaessig (fail-closed)",
                    ));
                    return;
                }
                if wall_face_ids.is_empty() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Bohrungsbearbeitung erfordert mindestens eine Wandflaechen-Referenz",
                    ));
                    return;
                }
                if *classification == HoleClassification::BlindFlat && bottom_face_ids.is_empty() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "Sackloch-Bearbeitung (BlindFlat) erfordert eine Bodenflaechen-Referenz",
                    ));
                    return;
                }
                if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Kein Grundkoerper vorhanden",
                    ));
                    return;
                }

                let wall_count = wall_face_ids.len();
                let bot_count = bottom_face_ids.len();
                let total_refs = wall_count + bot_count;
                let mut combined_ids = Vec::with_capacity(total_refs);
                combined_ids.extend(wall_face_ids.iter().copied());
                combined_ids.extend(bottom_face_ids.iter().copied());

                let mut combined_sigs =
                    Vec::with_capacity(wall_face_signatures.len() + bottom_face_signatures.len());
                combined_sigs.extend(wall_face_signatures.iter().cloned());
                combined_sigs.extend(bottom_face_signatures.iter().cloned());

                let tnp_keys_len = self
                    .tnp_face_refs
                    .get(&feat.id)
                    .map_or(0, std::vec::Vec::len);
                let has_tnp = tnp_keys_len > 0;
                if has_tnp && tnp_keys_len != total_refs {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::MissingReference,
                        format!(
                            "TNP-Referenzanzahl ({tnp_keys_len}) stimmt nicht mit erwarteten Bohrungsflaechen ({total_refs}) ueberein (fail-closed)"
                        ),
                    ));
                    return;
                }

                let resolved_all: Vec<u32> = if has_tnp || !combined_sigs.is_empty() {
                    if !has_tnp && combined_sigs.len() != total_refs {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!(
                                "Unvollstaendige Flaechen-Signaturen ({}/{total_refs}) fuer Bohrungsbearbeitung (fail-closed)",
                                combined_sigs.len()
                            ),
                        ));
                        return;
                    }
                    let res =
                        self.resolve_faces_for_feature(feat.id, &combined_ids, &combined_sigs);
                    if let Some(&idx) = res.ambiguous.first() {
                        let key_lbl = self.format_tnp_face_key_label(feat.id, idx);
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::AmbiguousReference,
                            format!(
                                "Bohrungsflaechen-Referenz #{idx}{key_lbl} mehrdeutig – bitte neu auswaehlen"
                            ),
                        ));
                        return;
                    }
                    if let Some(&idx) = res.missing.first() {
                        let key_lbl = self.format_tnp_face_key_label(feat.id, idx);
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!(
                                "Bohrungsflaechen-Referenz #{idx}{key_lbl} nicht mehr gefunden (fail-closed)"
                            ),
                        ));
                        return;
                    }
                    if res.ids.len() != total_refs {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!(
                                "Nur {}/{total_refs} eindeutige Bohrungsflaechen aufgeloest (fail-closed)",
                                res.ids.len()
                            ),
                        ));
                        return;
                    }
                    for (idx, diff) in res.uncertain {
                        self.diagnostics.push(FeatureDiagnostic::warning(
                            feat.id,
                            DiagCode::ReferenceUncertain,
                            format!(
                                "Bohrungsflaechen-Referenz #{idx} unsicher (Abweichung {diff:.1})"
                            ),
                        ));
                    }
                    res.ids
                } else {
                    if combined_ids.contains(&0) {
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Flaechen-IDs muessen 1-basiert sein",
                        ));
                        return;
                    }
                    combined_ids
                };

                let resolved_wall_ids = resolved_all[..wall_count].to_vec();
                let resolved_bottom_ids = resolved_all[wall_count..].to_vec();
                let spec = RecognizedHoleEditSpec {
                    expected_classification: *classification,
                    wall_face_ids: resolved_wall_ids,
                    bottom_face_ids: resolved_bottom_ids,
                    expected_entry_point: *expected_entry_point_f64,
                    expected_axis_dir: *expected_axis_dir_f64,
                    expected_diameter_mm: *original_diameter_mm,
                    expected_depth_mm: *original_depth_mm,
                    edit_kind: *edit_kind,
                    target_diameter_mm: *target_diameter_mm,
                    target_depth_mm: *target_depth_mm,
                };
                let Some(base) = self.current_solid.as_ref() else {
                    return;
                };
                match base.edit_recognized_hole(&spec) {
                    Ok((edited, _rep)) => self.set_solid(Some(edited)),
                    Err(e) => self
                        .diagnostics
                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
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

                    let has_tnp = self
                        .tnp_face_refs
                        .get(&feat.id)
                        .is_some_and(|v| !v.is_empty());
                    let target_id = if has_tnp || face_signature.is_some() {
                        let sigs: Vec<FaceSignature> = face_signature.iter().cloned().collect();
                        let res = self.resolve_faces_for_feature(feat.id, &[*face_id], &sigs);
                        if !res.ambiguous.is_empty() {
                            let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Flaechenreferenz{key_lbl} mehrdeutig – bitte neu auswaehlen"
                                ),
                            ));
                            return;
                        }
                        if !res.missing.is_empty() || res.ids.is_empty() {
                            let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Referenzierte Flaeche{key_lbl} nicht mehr gefunden"),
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

                    let Some(base) = self.current_solid.as_ref() else {
                        return;
                    };
                    let res = base.split_face(target_id, &frame);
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
                } else if let Some(base) = self.current_solid.as_ref() {
                    let res = base.deep_heal();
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
                    self.apply_boolean_or_restore(feat.id, sheet_solid, false);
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

                let has_tnp = self
                    .tnp_face_refs
                    .get(&feat.id)
                    .is_some_and(|v| !v.is_empty());
                let frame = if has_tnp
                    || face_signature.is_some()
                    || face_id.is_some_and(|id| id > 0)
                {
                    let target_id = if has_tnp || face_signature.is_some() {
                        let sigs: Vec<FaceSignature> = face_signature.iter().cloned().collect();
                        let res =
                            self.resolve_faces_for_feature(feat.id, &[face_id.unwrap_or(0)], &sigs);
                        if !res.ambiguous.is_empty() {
                            let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Flaechenreferenz{key_lbl} fuer 3D-Gravur mehrdeutig – bitte neu auswaehlen"
                                ),
                            ));
                            return;
                        }
                        if !res.missing.is_empty() || res.ids.is_empty() {
                            let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!(
                                    "Referenzierte Flaeche{key_lbl} fuer 3D-Gravur nicht mehr gefunden"
                                ),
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
                    } else if let Some(fid) = *face_id {
                        fid
                    } else {
                        return;
                    };
                    let Some(face_frame) = self
                        .current_solid
                        .as_ref()
                        .and_then(|s| s.planar_face_frame(target_id))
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

                let Some(base) = self.current_solid.as_ref() else {
                    return;
                };
                let res = base.engrave_text_on_frame(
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
                            let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Flaechenreferenz{key_lbl} mehrdeutig – bitte neu auswaehlen"
                                ),
                            ));
                            return;
                        }
                        if !res.missing.is_empty() || res.ids.is_empty() {
                            let key_lbl = self.format_tnp_face_key_label(feat.id, 0);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Referenzierte Flaeche{key_lbl} nicht mehr gefunden"),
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

                    let Some(base) = self.current_solid.as_ref() else {
                        return;
                    };
                    let res = base.thicken_face(target_id, *thickness_mm, *both_sides);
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
                boundary_ref,
                thickness_mm,
            } => {
                let mut face_slot = 0usize;
                let mut edge_offset = 0usize;
                match self.resolve_surface_profile_3d(
                    feat.id,
                    boundary_ref.as_ref(),
                    boundary_3d,
                    &mut face_slot,
                    &mut edge_offset,
                    "FillPatch Randkontur",
                ) {
                    Ok(pts) => match BrepSolid::fill_boundary_patch(&pts, *thickness_mm) {
                        Ok(patch) => {
                            self.apply_boolean_or_restore(feat.id, patch, false);
                        }
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    },
                    Err(diag) => self.diagnostics.push(*diag),
                }
            }
            FeatureKind::SurfaceKnit { tolerance_mm } => {
                if !tolerance_mm.is_finite() || *tolerance_mm < 1e-6 || *tolerance_mm > 10.0 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "SurfaceKnit Toleranz muss endlich und in [1e-6, 10.0] mm liegen",
                    ));
                } else if let Some(ref solid) = self.current_solid {
                    match solid.knit_sew(*tolerance_mm) {
                        Ok(sewn) => self.set_solid(Some(sewn)),
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "SurfaceKnit erfordert einen bestehenden Grundkoerper",
                    ));
                }
            }
            FeatureKind::RuledSurface {
                loop_a_3d,
                loop_b_3d,
                profile_a_ref,
                profile_b_ref,
                thickness_mm,
            } => {
                let mut face_slot = 0usize;
                let mut edge_offset = 0usize;
                let res_a = self.resolve_surface_profile_3d(
                    feat.id,
                    profile_a_ref.as_ref(),
                    loop_a_3d,
                    &mut face_slot,
                    &mut edge_offset,
                    "RuledSurface Profil A",
                );
                let res_b = self.resolve_surface_profile_3d(
                    feat.id,
                    profile_b_ref.as_ref(),
                    loop_b_3d,
                    &mut face_slot,
                    &mut edge_offset,
                    "RuledSurface Profil B",
                );
                match (res_a, res_b) {
                    (Ok(pts_a), Ok(pts_b)) => {
                        match BrepSolid::make_ruled_surface(&pts_a, &pts_b, *thickness_mm) {
                            Ok(ruled) => {
                                self.apply_boolean_or_restore(feat.id, ruled, false);
                            }
                            Err(e) => self
                                .diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e)),
                        }
                    }
                    (Err(d), Ok(_)) | (Ok(_), Err(d)) => self.diagnostics.push(*d),
                    (Err(d1), Err(d2)) => {
                        self.diagnostics.push(*d1);
                        self.diagnostics.push(*d2);
                    }
                }
            }
            FeatureKind::SurfaceTrim {
                plane_origin_mm,
                plane_normal,
            } => {
                if let Some(ref solid) = self.current_solid {
                    match solid.trim_by_plane(*plane_origin_mm, *plane_normal) {
                        Ok(trimmed) => {
                            self.step_tnp_on_solid(feat.id, true, &trimmed);
                            self.set_solid(Some(trimmed));
                        }
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "SurfaceTrim erfordert einen bestehenden Grundkoerper",
                    ));
                }
            }
            FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                distance_mm,
            } => {
                if !distance_mm.is_finite() || *distance_mm < 0.05 || *distance_mm > 5000.0 {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        "SurfaceExtend Abstand muss endlich und in [0.05, 5000.0] mm liegen",
                    ));
                } else if self.current_solid.is_none() {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "SurfaceExtend erfordert einen bestehenden Grundkoerper",
                    ));
                } else {
                    let target_id = match self.resolve_surface_face_slot(
                        feat.id,
                        0,
                        *face_id,
                        face_signature.as_ref(),
                        "SurfaceExtend Ziel-Flaeche",
                    ) {
                        Ok(id) => id,
                        Err(diag) => {
                            self.diagnostics.push(*diag);
                            return;
                        }
                    };
                    let Some(base) = self.current_solid.as_ref() else {
                        return;
                    };
                    let res = base.extend_face(target_id, *distance_mm);
                    match res {
                        Ok(extended) => {
                            self.step_tnp_on_solid(feat.id, true, &extended);
                            self.set_solid(Some(extended));
                        }
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
            }
            FeatureKind::BoundaryPatchG2 {
                boundary_3d,
                boundary_ref,
                interior_guides_3d,
                thickness_mm,
                support_face_id,
                support_face_signature,
                continuity_mode,
            } => {
                let has_support_ref = support_face_id.is_some() || support_face_signature.is_some();
                let mode =
                    BoundaryPatchMode::effective_for_legacy(*continuity_mode, has_support_ref);
                let tols = SeamContinuityTolerances::default();
                let mut face_slot = 0usize;
                let mut edge_offset = 0usize;

                if mode.requires_support_face() {
                    let requested = mode.requested_continuity();
                    let push_rejected_report =
                        |reports: &mut BTreeMap<FeatureId, SurfaceSeamContinuityReport>,
                         reason: String| {
                            reports.insert(
                                feat.id,
                                SurfaceSeamContinuityReport {
                                    requested_continuity: requested,
                                    achieved_continuity: SeamContinuityLevel::None,
                                    qualified_seam_count: 0,
                                    total_boundary_edge_count: 0,
                                    sample_count_per_seam: tols.samples_per_edge,
                                    pos_tol_mm: tols.pos_tol_mm,
                                    angle_tol_deg: tols.angle_tol_deg,
                                    curvature_tol_inv_mm: tols.curvature_tol_inv_mm,
                                    max_position_gap_mm: 0.0,
                                    max_normal_angle_deg: None,
                                    max_curvature_diff_inv_mm: None,
                                    seam_edges: Vec::new(),
                                    meets_requested: false,
                                    sampling_caveat: format!(
                                        "Diskrete f64-Stichprobe ({} Stationen/Nahtkante) — Pruefung vor Aufbau fehlgeschlagen.",
                                        tols.samples_per_edge
                                    ),
                                    diagnostic: Some(reason),
                                },
                            );
                        };

                    if self.current_solid.is_none() {
                        let msg = "BoundaryPatch mit Stuetzflaeche erfordert einen Grundkoerper"
                            .to_string();
                        push_rejected_report(&mut self.surface_continuity_reports, msg.clone());
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoBaseBody,
                            msg,
                        ));
                        return;
                    }
                    let has_tnp_faces = self
                        .tnp_face_refs
                        .get(&feat.id)
                        .is_some_and(|v| !v.is_empty());
                    if !has_support_ref && !has_tnp_faces {
                        let msg = format!(
                            "BoundaryPatch im Modus {} erfordert eine gebundene Stuetzflaeche",
                            requested.label_short()
                        );
                        push_rejected_report(&mut self.surface_continuity_reports, msg.clone());
                        self.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            msg,
                        ));
                        return;
                    }
                    let raw_sfid = support_face_id.unwrap_or(0);
                    let target_sfid = match self.resolve_surface_face_slot(
                        feat.id,
                        0,
                        raw_sfid,
                        support_face_signature.as_ref(),
                        "BoundaryPatch Stuetzflaeche",
                    ) {
                        Ok(id) => {
                            face_slot = 1;
                            id
                        }
                        Err(diag) => {
                            push_rejected_report(
                                &mut self.surface_continuity_reports,
                                diag.message.clone(),
                            );
                            self.diagnostics.push(*diag);
                            return;
                        }
                    };
                    let boundary_pts = match self.resolve_surface_profile_3d(
                        feat.id,
                        boundary_ref.as_ref(),
                        boundary_3d,
                        &mut face_slot,
                        &mut edge_offset,
                        "BoundaryPatch Randkontur",
                    ) {
                        Ok(pts) => pts,
                        Err(diag) => {
                            push_rejected_report(
                                &mut self.surface_continuity_reports,
                                diag.message.clone(),
                            );
                            self.diagnostics.push(*diag);
                            return;
                        }
                    };
                    let Some(base) = self.current_solid.as_ref() else {
                        return;
                    };
                    match base.build_supported_boundary_patch_verified(
                        target_sfid,
                        &boundary_pts,
                        interior_guides_3d,
                        *thickness_mm,
                        requested,
                        tols,
                    ) {
                        Ok((Some(patch), report)) if report.meets_requested => {
                            self.surface_continuity_reports.insert(feat.id, report);
                            self.apply_boolean_or_restore(feat.id, patch, false);
                        }
                        Ok((_, report)) => {
                            let msg = report.diagnostic.clone().unwrap_or_else(|| {
                                format!(
                                    "BoundaryPatch {} an Stuetzflaeche F{} nicht erreicht (erreicht: {})",
                                    report.requested_continuity.label_short(),
                                    target_sfid,
                                    report.achieved_continuity.label_short()
                                )
                            });
                            self.surface_continuity_reports.insert(feat.id, report);
                            self.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::Kernel,
                                msg,
                            ));
                        }
                        Err(e) => {
                            push_rejected_report(
                                &mut self.surface_continuity_reports,
                                e.message.clone(),
                            );
                            self.diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                        }
                    }
                } else {
                    // Explicit FreeC0Plate (or legacy BoundaryPatchG2 without support face):
                    // NEVER claims G1 or G2 — honestly reports G0Position.
                    if has_support_ref {
                        face_slot = 1;
                    }
                    let boundary_pts = match self.resolve_surface_profile_3d(
                        feat.id,
                        boundary_ref.as_ref(),
                        boundary_3d,
                        &mut face_slot,
                        &mut edge_offset,
                        "BoundaryPatch Randkontur",
                    ) {
                        Ok(pts) => pts,
                        Err(diag) => {
                            self.diagnostics.push(*diag);
                            return;
                        }
                    };
                    match BrepSolid::make_free_c0_boundary_patch_with_report(
                        &boundary_pts,
                        interior_guides_3d,
                        *thickness_mm,
                        tols,
                    ) {
                        Ok((patch, report)) => {
                            self.surface_continuity_reports.insert(feat.id, report);
                            self.apply_boolean_or_restore(feat.id, patch, false);
                        }
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
            }
            FeatureKind::GuideLoft {
                start_loop_3d,
                end_loop_3d,
                guide_curve_3d,
                start_profile_ref,
                end_profile_ref,
                guide_ref,
                num_sections,
                twist_deg,
            } => {
                let mut face_slot = 0usize;
                let mut edge_offset = 0usize;
                let res_start = self.resolve_surface_profile_3d(
                    feat.id,
                    start_profile_ref.as_ref(),
                    start_loop_3d,
                    &mut face_slot,
                    &mut edge_offset,
                    "GuideLoft Startprofil",
                );
                let res_end = self.resolve_surface_profile_3d(
                    feat.id,
                    end_profile_ref.as_ref(),
                    end_loop_3d,
                    &mut face_slot,
                    &mut edge_offset,
                    "GuideLoft Endprofil",
                );
                let res_guide = self.resolve_surface_guide_3d(
                    feat.id,
                    guide_ref.as_ref(),
                    guide_curve_3d,
                    &mut edge_offset,
                    "GuideLoft Leitkurve",
                );
                let mut any_err = false;
                if let Err(d) = &res_start {
                    self.diagnostics.push((**d).clone());
                    any_err = true;
                }
                if let Err(d) = &res_end {
                    self.diagnostics.push((**d).clone());
                    any_err = true;
                }
                if let Err(d) = &res_guide {
                    self.diagnostics.push((**d).clone());
                    any_err = true;
                }
                if !any_err {
                    if let (Ok(pts_s), Ok(pts_e), Ok(pts_g)) = (res_start, res_end, res_guide) {
                        match BrepSolid::make_guide_loft(
                            &pts_s,
                            &pts_e,
                            &pts_g,
                            *num_sections,
                            *twist_deg,
                        ) {
                            Ok(lofted) => {
                                self.apply_boolean_or_restore(feat.id, lofted, false);
                            }
                            Err(e) => self
                                .diagnostics
                                .push(FeatureDiagnostic::kernel(feat.id, &e)),
                        }
                    }
                }
            }
            FeatureKind::CurveDrivenPattern {
                curve_3d,
                count,
                align_tangent,
            } => {
                if let Some(ref solid) = self.current_solid {
                    match solid.curve_driven_pattern(curve_3d, *count, *align_tangent) {
                        Ok(patterned) => {
                            self.step_tnp_on_solid(feat.id, true, &patterned);
                            self.set_solid(Some(patterned));
                        }
                        Err(e) => self
                            .diagnostics
                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                } else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "CurveDrivenPattern erfordert einen bestehenden Grundkoerper",
                    ));
                }
            }
            FeatureKind::WeldmentFrame { spec } => {
                match crate::weldments::build_weldment_frame_solid(spec) {
                    Ok(frame_solid) => {
                        self.apply_boolean_or_restore(feat.id, frame_solid, false);
                    }
                    Err(msg) => self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        msg,
                    )),
                }
            }
            FeatureKind::PipeRouting { spec } => {
                match crate::routing::build_pipe_routing_solid(spec) {
                    Ok(pipe_solid) => {
                        self.apply_boolean_or_restore(feat.id, pipe_solid, false);
                    }
                    Err(msg) => self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        msg,
                    )),
                }
            }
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
                    hems: Vec::new(),
                    jogs: Vec::new(),
                    holes: Vec::new(),
                };
                match crate::sheet_metal::build_bent_3d_solid(&sm) {
                    Ok(solid) => {
                        let raw_copy = solid.deep_copy().ok();
                        let had_prior_solid = self.current_solid.is_some();
                        self.apply_boolean_or_restore(feat.id, solid, false);
                        self.active_sheet_metal = Some(ActiveSheetMetalState {
                            part: sm,
                            last_raw_solid: raw_copy,
                            solid_generation: self.solid_generation,
                            has_intermediate_edits: had_prior_solid,
                        });
                    }
                    Err(msg) => self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        msg,
                    )),
                }
            }
            FeatureKind::SheetEdgeFlange { flange } => {
                let Some(ref prev_st) = self.active_sheet_metal else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Blech-Kantenlasche erfordert einen vorherigen Blech-Basisflansch",
                    ));
                    return;
                };
                let mut sm = prev_st.part.clone();
                let had_edits = prev_st.has_intermediate_edits
                    || self.solid_generation != prev_st.solid_generation;
                sm.flanges.push(flange.clone());
                match crate::sheet_metal::build_bent_3d_solid(&sm) {
                    Ok(raw_solid) => {
                        let new_raw_copy = raw_solid.deep_copy().ok();
                        let mut solid = raw_solid;
                        if had_edits {
                            if let (Some(prev_raw), Some(cur)) =
                                (prev_st.last_raw_solid.as_ref(), self.current_solid.as_ref())
                            {
                                if let Ok(removed) = prev_raw.cut(cur) {
                                    if removed.mass_properties().volume_mm3 > 1e-3 {
                                        if let Ok(cut_s) = solid.cut(&removed) {
                                            solid = cut_s;
                                        }
                                    }
                                }
                                if let Ok(added) = cur.cut(prev_raw) {
                                    if added.mass_properties().volume_mm3 > 1e-3 {
                                        if let Ok(fused_s) = solid.fuse(&added) {
                                            solid = fused_s;
                                        }
                                    }
                                }
                            }
                        }
                        self.tnp_registry =
                            crate::tnp::TnpRegistry::from_generated_solid(feat.id, &solid);
                        self.tnp_advanced_inline = true;
                        self.set_solid(Some(solid));
                        self.active_sheet_metal = Some(ActiveSheetMetalState {
                            part: sm,
                            last_raw_solid: new_raw_copy,
                            solid_generation: self.solid_generation,
                            has_intermediate_edits: had_edits,
                        });
                    }
                    Err(msg) => self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        msg,
                    )),
                }
            }
            FeatureKind::SheetUnfold { unfolded } => {
                let Some(ref prev_st) = self.active_sheet_metal else {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::NoBaseBody,
                        "Blech-Abwicklung erfordert einen vorherigen Blech-Basisflansch",
                    ));
                    return;
                };
                let sm = &prev_st.part;
                let had_edits = prev_st.has_intermediate_edits
                    || self.solid_generation != prev_st.solid_generation;
                if *unfolded {
                    if had_edits {
                        self.diagnostics.push(FeatureDiagnostic::warning(
                            feat.id,
                            DiagCode::ReferenceUncertain,
                            "Zwischengeschaltete 3D-Volumenaenderungen werden in der 2D-Blechabwicklung nicht rueckprojiziert",
                        ));
                    }
                    match crate::sheet_metal::compute_flat_pattern(sm) {
                        Ok(fp) => {
                            let pts: Vec<[f64; 2]> = fp.outer_contour.clone();
                            match BrepSolid::extrude_polygon(
                                PlaneFrame::top(),
                                &pts,
                                sm.params.thickness_mm,
                                false,
                            ) {
                                Ok(mut flat_solid) => {
                                    for h in &fp.holes {
                                        let r = (h.diameter_mm * 0.5).max(0.1);
                                        if let Ok(cutter) = BrepSolid::extrude_circle(
                                            PlaneFrame::top().offset(-0.2),
                                            [h.x_mm, h.y_mm],
                                            r,
                                            sm.params.thickness_mm + 0.4,
                                            false,
                                        ) {
                                            if let Ok(cut_s) = flat_solid.cut(&cutter) {
                                                flat_solid = cut_s;
                                            }
                                        }
                                    }
                                    self.tnp_registry =
                                        crate::tnp::TnpRegistry::from_generated_solid(
                                            feat.id,
                                            &flat_solid,
                                        );
                                    self.tnp_advanced_inline = true;
                                    self.set_solid(Some(flat_solid));
                                }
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
                        Ok(mut bent) => {
                            if had_edits {
                                if let (Some(prev_raw), Some(cur)) =
                                    (prev_st.last_raw_solid.as_ref(), self.current_solid.as_ref())
                                {
                                    if let Ok(removed) = prev_raw.cut(cur) {
                                        if removed.mass_properties().volume_mm3 > 1e-3 {
                                            if let Ok(cut_s) = bent.cut(&removed) {
                                                bent = cut_s;
                                            }
                                        }
                                    }
                                    if let Ok(added) = cur.cut(prev_raw) {
                                        if added.mass_properties().volume_mm3 > 1e-3 {
                                            if let Ok(fused_s) = bent.fuse(&added) {
                                                bent = fused_s;
                                            }
                                        }
                                    }
                                }
                            }
                            self.tnp_registry =
                                crate::tnp::TnpRegistry::from_generated_solid(feat.id, &bent);
                            self.tnp_advanced_inline = true;
                            self.set_solid(Some(bent));
                        }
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
        let has_tnp = self
            .tnp_face_refs
            .get(&feat_id)
            .is_some_and(|v| !v.is_empty());
        let clean_sig = face_signature.filter(|s| !s.is_cleared());
        if face_id == 0 && clean_sig.is_none() && !has_tnp {
            return Ok(None);
        }
        let mut pending_uncertain: Vec<(usize, f64)> = Vec::new();
        let target_id = if has_tnp || clean_sig.is_some() {
            if self.get_or_build_resolve_mesh().is_none() {
                return Ok(None);
            }
            let sigs: Vec<FaceSignature> = clean_sig.cloned().into_iter().collect();
            let res = self.resolve_faces_for_feature(feat_id, &[face_id], &sigs);
            if !res.ambiguous.is_empty() {
                let key_lbl = self.format_tnp_face_key_label(feat_id, 0);
                self.diagnostics.push(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::AmbiguousReference,
                    format!("Mehrdeutige Zylinderflächen-Referenz{key_lbl}"),
                ));
                return Err(());
            }
            if !res.missing.is_empty() || res.ids.is_empty() {
                let key_lbl = self.format_tnp_face_key_label(feat_id, 0);
                self.diagnostics.push(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::MissingReference,
                    format!("Referenzierte Zylinderfläche{key_lbl} nicht mehr vorhanden"),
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
            self.diagnostics.push(FeatureDiagnostic::error(
                feat_id,
                DiagCode::MissingReference,
                format!("Zylinderfläche #{target_id} nicht gefunden"),
            ));
            return Err(());
        };
        if !(f.is_cylindrical || f.surface_type == SurfaceKind::Cylinder) {
            self.diagnostics.push(FeatureDiagnostic::error(
                feat_id,
                DiagCode::InvalidParameter,
                format!("Aufgelöste Fläche #{target_id} ist keine Zylinderfläche"),
            ));
            return Err(());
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

fn local_ray_slab_bounds(
    solid: &BrepSolid,
    origin: [f64; 3],
    unit_dir: [f64; 3],
) -> Option<(f64, f64)> {
    let mesh = solid.tessellate(0.5, 0.35);
    let dlen =
        (unit_dir[0] * unit_dir[0] + unit_dir[1] * unit_dir[1] + unit_dir[2] * unit_dir[2]).sqrt();
    if !dlen.is_finite() || dlen < 1e-9 || mesh.positions.is_empty() {
        return None;
    }
    let dir = [unit_dir[0] / dlen, unit_dir[1] / dlen, unit_dir[2] / dlen];
    let mut hits: Vec<f64> = Vec::new();
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (ia, ib, ic) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if ia >= mesh.positions.len() || ib >= mesh.positions.len() || ic >= mesh.positions.len() {
            continue;
        }
        let a = [
            mesh.positions[ia][0] as f64,
            mesh.positions[ia][1] as f64,
            mesh.positions[ia][2] as f64,
        ];
        let b = [
            mesh.positions[ib][0] as f64,
            mesh.positions[ib][1] as f64,
            mesh.positions[ib][2] as f64,
        ];
        let c = [
            mesh.positions[ic][0] as f64,
            mesh.positions[ic][1] as f64,
            mesh.positions[ic][2] as f64,
        ];
        // Möller–Trumbore signed line-triangle intersection (`t` can be negative if plane is inside/behind)
        let e1 = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let e2 = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let h = [
            dir[1] * e2[2] - dir[2] * e2[1],
            dir[2] * e2[0] - dir[0] * e2[2],
            dir[0] * e2[1] - dir[1] * e2[0],
        ];
        let det = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
        if det.abs() < 1e-10 {
            continue;
        }
        let inv_det = 1.0 / det;
        let s = [origin[0] - a[0], origin[1] - a[1], origin[2] - a[2]];
        let u = inv_det * (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]);
        if !(-1e-6..=1.0 + 1e-6).contains(&u) {
            continue;
        }
        let q = [
            s[1] * e1[2] - s[2] * e1[1],
            s[2] * e1[0] - s[0] * e1[2],
            s[0] * e1[1] - s[1] * e1[0],
        ];
        let v = inv_det * (dir[0] * q[0] + dir[1] * q[1] + dir[2] * q[2]);
        if v < -1e-6 || u + v > 1.0 + 1e-6 {
            continue;
        }
        let t = inv_det * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]);
        if t.is_finite() {
            hits.push(t);
        }
    }
    if hits.len() < 2 {
        return None;
    }
    hits.sort_by(|a, b| a.total_cmp(b));
    let mut dedup: Vec<f64> = Vec::with_capacity(hits.len());
    for t in hits {
        if dedup.last().is_none_or(|&prev| (t - prev).abs() > 1e-3) {
            dedup.push(t);
        }
    }
    if dedup.len() < 2 {
        return None;
    }
    // Prefer the first solid [enter, exit] interval intersecting or ahead of `t = -1e-3`
    for pair in dedup.as_chunks::<2>().0 {
        if pair[1] >= -1e-3 && pair[1] > pair[0] + 1e-4 {
            return Some((pair[0], pair[1]));
        }
    }
    Some((dedup[0], dedup[1]))
}

fn mesh_local_hole_bounds_along(
    mesh: &RenderMesh,
    origin: [f64; 3],
    unit_dir: [f64; 3],
    max_radial_mm: f64,
) -> Option<(f64, f64)> {
    let dlen =
        (unit_dir[0] * unit_dir[0] + unit_dir[1] * unit_dir[1] + unit_dir[2] * unit_dir[2]).sqrt();
    if !dlen.is_finite() || dlen < 1e-9 || mesh.positions.is_empty() {
        return None;
    }
    let dir = [unit_dir[0] / dlen, unit_dir[1] / dlen, unit_dir[2] / dlen];
    let r2_max = max_radial_mm * max_radial_mm;

    // 1. Check coaxial cylindrical bore faces first for exact slab interval
    let mut cyl_intervals: Vec<(f64, f64)> = Vec::new();
    for f in &mesh.faces {
        if !(f.is_cylindrical || f.surface_type == SurfaceKind::Cylinder)
            || f.radius_mm > max_radial_mm
        {
            continue;
        }
        let fnrm = [f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64];
        let align = (fnrm[0] * dir[0] + fnrm[1] * dir[1] + fnrm[2] * dir[2]).abs();
        if align < 0.98 {
            continue;
        }
        if let Some((ax_ref, ax_dir, t0, t1)) =
            crate::threads::cylinder_face_axial_interval(f, mesh)
        {
            let dv = [
                ax_ref[0] - origin[0],
                ax_ref[1] - origin[1],
                ax_ref[2] - origin[2],
            ];
            let proj = dv[0] * dir[0] + dv[1] * dir[1] + dv[2] * dir[2];
            let perp = [
                dv[0] - proj * dir[0],
                dv[1] - proj * dir[1],
                dv[2] - proj * dir[2],
            ];
            let lat2 = perp[0] * perp[0] + perp[1] * perp[1] + perp[2] * perp[2];
            if lat2 <= 1.0 {
                let p_lo = [
                    ax_ref[0] + ax_dir[0] * t0,
                    ax_ref[1] + ax_dir[1] * t0,
                    ax_ref[2] + ax_dir[2] * t0,
                ];
                let p_hi = [
                    ax_ref[0] + ax_dir[0] * t1,
                    ax_ref[1] + ax_dir[1] * t1,
                    ax_ref[2] + ax_dir[2] * t1,
                ];
                let s0 = (p_lo[0] - origin[0]) * dir[0]
                    + (p_lo[1] - origin[1]) * dir[1]
                    + (p_lo[2] - origin[2]) * dir[2];
                let s1 = (p_hi[0] - origin[0]) * dir[0]
                    + (p_hi[1] - origin[1]) * dir[1]
                    + (p_hi[2] - origin[2]) * dir[2];
                cyl_intervals.push((s0.min(s1), s0.max(s1)));
            }
        }
    }
    if !cyl_intervals.is_empty() {
        cyl_intervals.sort_by(|a, b| a.0.total_cmp(&b.0));
        for &(lo, hi) in &cyl_intervals {
            if hi >= -1e-3 && hi > lo + 1e-4 {
                return Some((lo, hi));
            }
        }
        return Some(cyl_intervals[0]);
    }

    // 2. Fallback (e.g. 3D modeled helical thread faces): filter mesh vertices within `max_radial_mm`
    let mut ts: Vec<f64> = Vec::new();
    for pos in &mesh.positions {
        let dv = [
            pos[0] as f64 - origin[0],
            pos[1] as f64 - origin[1],
            pos[2] as f64 - origin[2],
        ];
        let t = dv[0] * dir[0] + dv[1] * dir[1] + dv[2] * dir[2];
        let perp = [dv[0] - t * dir[0], dv[1] - t * dir[1], dv[2] - t * dir[2]];
        let r2 = perp[0] * perp[0] + perp[1] * perp[1] + perp[2] * perp[2];
        if t.is_finite() && r2 <= r2_max {
            ts.push(t);
        }
    }
    if ts.len() < 2 {
        return None;
    }
    ts.sort_by(|a, b| a.total_cmp(b));
    let lo = ts[0];
    let hi = ts[ts.len() - 1];
    if hi > lo + 1e-4 {
        Some((lo, hi))
    } else {
        None
    }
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
    collect_resolved_explicit_threads_and_knurls_with_tnp(part_doc, mesh, None)
}

/// TNP-aware variant of [`collect_resolved_explicit_threads_and_knurls`]: resolves face-bound
/// threads and knurls strictly via persistent `tnp_face_refs` when `tnp_registry` is provided,
/// and strictly fails closed (omitting vanished/ambiguous face-bound annotations rather than
/// falling back to stale numeric `face_id`s or inventing ghost plane annotations).
pub fn collect_resolved_explicit_threads_and_knurls_with_tnp(
    part_doc: &PartDocument,
    mesh: &RenderMesh,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
) -> (Vec<DetectedThread>, Vec<DetectedKnurl>) {
    let mut threads = Vec::new();
    let mut knurls = Vec::new();
    let mut ref_axes: HashMap<FeatureId, ([f64; 3], [f64; 3])> = HashMap::new();
    let limit = part_doc
        .rollback_count
        .unwrap_or(part_doc.features.len())
        .min(part_doc.features.len());

    // Helper returning:
    // - `Ok(None)`: purely plane-positioned feature (no face/TNP/signature reference).
    // - `Ok(Some(face))`: face-bound feature cleanly resolved to a live cylindrical face.
    // - `Err(())`: face-bound feature whose target face vanished or became ambiguous (fail closed!).
    let resolve_cyl_ref = |feat_id: FeatureId,
                           raw_fid: u32,
                           face_signature: Option<&FaceSignature>|
     -> Result<Option<&hainbuch_kernel::FaceInfo>, ()> {
        let tnp_key = part_doc.tnp_face_refs.get(&feat_id).and_then(|v| v.first());
        let clean_sig = face_signature.filter(|s| !s.is_cleared());
        let has_face_ref = tnp_key.is_some() || clean_sig.is_some() || raw_fid > 0;
        if !has_face_ref {
            return Ok(None);
        }
        let resolved_fid = if let (Some(reg), Some(k)) = (tnp_registry, tnp_key) {
            match reg.resolve_face_with_policy(k, crate::tnp::TnpResolutionPolicy::ExactOne) {
                crate::tnp::TnpResolutionOutcome::Resolved(hits) if hits.len() == 1 => {
                    Some(hits[0])
                }
                _ => return Err(()),
            }
        } else if let Some(sig) = clean_sig {
            let res = resolve_faces(mesh, &[raw_fid], std::slice::from_ref(sig));
            if !res.ambiguous.is_empty() || !res.missing.is_empty() || res.ids.is_empty() {
                return Err(());
            }
            Some(res.ids[0])
        } else if tnp_key.is_none() && raw_fid > 0 {
            Some(raw_fid)
        } else {
            return Err(());
        };
        let face = resolved_fid.and_then(|fid| {
            mesh.faces.iter().find(|f| {
                f.id == fid && (f.is_cylindrical || f.surface_type == SurfaceKind::Cylinder)
            })
        });
        match face {
            Some(f) => Ok(Some(f)),
            None => Err(()),
        }
    };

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
                ..
            } => {
                let Ok(face) = resolve_cyl_ref(feat.id, *face_id, face_signature.as_ref()) else {
                    continue;
                };
                let eff_face_id = face.map(|f| f.id).unwrap_or(*face_id);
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
                    eff_face_id,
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
                    let search_r = (0.5 * nom.max(*diameter_mm)) + 0.85;
                    if let Some((t_lo, t_hi)) =
                        mesh_local_hole_bounds_along(mesh, world_pt, n, search_r)
                            .or_else(|| mesh_axial_bounds_along(mesh, world_pt, n))
                    {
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
            FeatureKind::CircularHolePattern {
                plane,
                bolt_circle_dia_mm,
                hole_dia_mm,
                count,
                start_angle_deg,
                depth_mm,
                through_all,
            } if *count > 0 && *count <= 256 && plane.is_valid() => {
                if let Some(pat_spec) = part_doc.pattern_threads.get(&feat.id) {
                    let trimmed = pat_spec.designation.trim();
                    if let Some(iso) = lookup_thread_spec(trimmed) {
                        let left_hand =
                            pat_spec.left_hand || trimmed.to_ascii_uppercase().contains("LH");
                        let core = if (*hole_dia_mm - iso.core_drill_mm).abs() < 0.05
                            || (*hole_dia_mm - iso.nominal_dia_mm).abs() < 0.05
                        {
                            iso.core_drill_mm
                        } else {
                            *hole_dia_mm
                        };
                        let pf = plane.to_frame();
                        let bcr = bolt_circle_dia_mm * 0.5;
                        let n_dir = pf.normal;
                        for i in 0..*count {
                            let ang = (start_angle_deg + (i as f64) * 360.0 / (*count as f64))
                                .to_radians();
                            let cx = bcr * ang.cos();
                            let cy = bcr * ang.sin();
                            let world_pt = pf.to_world(cx, cy).to_array();
                            let (origin, eff_depth) = if *through_all {
                                let search_r = (0.5 * iso.nominal_dia_mm.max(*hole_dia_mm)) + 0.85;
                                if let Some((t_lo, t_hi)) =
                                    mesh_local_hole_bounds_along(mesh, world_pt, n_dir, search_r)
                                        .or_else(|| mesh_axial_bounds_along(mesh, world_pt, n_dir))
                                {
                                    let t_mid = 0.5 * (t_lo + t_hi);
                                    (
                                        [
                                            world_pt[0] + n_dir[0] * t_mid,
                                            world_pt[1] + n_dir[1] * t_mid,
                                            world_pt[2] + n_dir[2] * t_mid,
                                        ],
                                        (t_hi - t_lo).max(1.0),
                                    )
                                } else {
                                    (world_pt, *depth_mm)
                                }
                            } else {
                                (
                                    [
                                        world_pt[0] + n_dir[0] * (0.5 * *depth_mm),
                                        world_pt[1] + n_dir[1] * (0.5 * *depth_mm),
                                        world_pt[2] + n_dir[2] * (0.5 * *depth_mm),
                                    ],
                                    *depth_mm,
                                )
                            };
                            let mut dt = DetectedThread::explicit(
                                0,
                                iso.designation,
                                iso.nominal_dia_mm,
                                iso.pitch_mm,
                                core,
                                eff_depth,
                                origin,
                                n_dir,
                                true,
                                left_hand,
                                pat_spec.modeled_3d,
                            );
                            if pat_spec.modeled_3d {
                                dt.source = threads::ThreadDetectionSource::Modeled3DHelix;
                                dt.label_de = format_modeled_3d_thread_label_de(
                                    iso.designation,
                                    true,
                                    left_hand,
                                    iso.pitch_mm,
                                );
                            }
                            threads.push(dt);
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
                ..
            } => {
                let Ok(face) = resolve_cyl_ref(feat.id, *face_id, face_signature.as_ref()) else {
                    continue;
                };
                let eff_face_id = face.map(|f| f.id).unwrap_or(*face_id);
                let (origin, dir, diameter, eff_len) = if let Some(f) = face {
                    let dia = (f.radius_mm * 2.0).max(3.0);
                    if let Some((axis_ref, unit_dir, t_min, t_max)) =
                        crate::threads::cylinder_face_axial_interval(f, mesh)
                    {
                        let span = (t_max - t_min).max(1.0);
                        let len = if *length_mm > 0.0 {
                            *length_mm
                        } else {
                            (span - *offset_mm).max(1.0)
                        };
                        let t_mid = t_min + *offset_mm + 0.5 * len;
                        (
                            [
                                axis_ref[0] + unit_dir[0] * t_mid,
                                axis_ref[1] + unit_dir[1] * t_mid,
                                axis_ref[2] + unit_dir[2] * t_mid,
                            ],
                            unit_dir,
                            dia,
                            len,
                        )
                    } else {
                        let f_orig = [
                            f.axis_origin[0] as f64,
                            f.axis_origin[1] as f64,
                            f.axis_origin[2] as f64,
                        ];
                        let f_dir = [f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64];
                        let len = if *length_mm > 0.0 { *length_mm } else { 10.0 };
                        let orig = [
                            f_orig[0] + f_dir[0] * *offset_mm,
                            f_orig[1] + f_dir[1] * *offset_mm,
                            f_orig[2] + f_dir[2] * *offset_mm,
                        ];
                        (orig, f_dir, dia, len)
                    }
                } else {
                    let pf = plane.to_frame();
                    let n = pf.normal;
                    let (t_lo, t_hi) =
                        mesh_axial_bounds_along(mesh, pf.origin, n).unwrap_or((0.0, 20.0));
                    let len = if *length_mm > 0.0 {
                        *length_mm
                    } else {
                        (t_hi - t_lo - *offset_mm).max(1.0)
                    };
                    let t_mid = t_lo + *offset_mm + 0.5 * len;
                    let orig = [
                        pf.origin[0] + n[0] * t_mid,
                        pf.origin[1] + n[1] * t_mid,
                        pf.origin[2] + n[2] * t_mid,
                    ];
                    (orig, n, 20.0, len)
                };
                knurls.push(DetectedKnurl::new(
                    eff_face_id,
                    *pattern,
                    *pitch_mm,
                    diameter,
                    eff_len,
                    origin,
                    dir,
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
    let threads = crate::threads::deduplicate_coaxial_threads(threads);
    (threads, knurls)
}

impl EvalState {
    /// Fail-closed gate between 2D sketch solver reports and downstream 3D B-Rep profile emission.
    ///
    /// Guarantees that `Inconsistent`, `NotConverged`, non-finite, non-converged (`max_residual >
    /// SKETCH_PROFILE_MAX_RESIDUAL`), or conflicting (`!conflicting_constraints.is_empty()`)
    /// sketches — including conflicting/non-converged `OverDefined` reports — NEVER emit closed
    /// profiles into `self.sketches` and are always registered in `self.failed_sketches`.
    pub(crate) fn record_sketch_solve_outcome(
        &mut self,
        feat_id: FeatureId,
        context_label: &str,
        frame: PlaneFrame,
        sk: &Sketch2D,
        report: SolveReport,
    ) {
        let status = report.status;
        let redundant = report.redundant_equations;
        let max_res = report.max_residual;
        let has_non_finite = report.has_non_finite;
        let conflicts = report.conflicting_constraints.clone();
        let red_ids = report.redundant_constraints.clone();
        let branch_flips = report.branch_flips_detected;
        let branch_ok = report.branch_preserved;
        self.sketch_reports.insert(feat_id, report);

        if !branch_ok || branch_flips > 0 {
            self.diagnostics.push(FeatureDiagnostic::warning(
                feat_id,
                DiagCode::InvalidParameter,
                format!(
                    "{context_label} meldet {branch_flips} Lösungszweig-Umkehrung(en) (Branch-Flip) — bitte Geometrieausrichtung prüfen."
                ),
            ));
        }

        let format_conflict_ids = || -> String {
            if conflicts.is_empty() {
                "-".to_string()
            } else {
                conflicts
                    .iter()
                    .map(|c| format!("#{c}"))
                    .collect::<Vec<_>>()
                    .join(", ")
            }
        };
        let residual_invalid =
            has_non_finite || !max_res.is_finite() || max_res > SKETCH_PROFILE_MAX_RESIDUAL;
        let has_conflicts = !conflicts.is_empty();

        match status {
            SolveStatus::Inconsistent => {
                self.diagnostics.push(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::SketchInconsistent,
                    format!(
                        "{context_label} widersprüchlich (Bedingungen: {})",
                        format_conflict_ids()
                    ),
                ));
                self.sketches.remove(&feat_id);
                self.solved_sketches_2d.remove(&feat_id);
                self.failed_sketches.insert(feat_id);
            }
            SolveStatus::NotConverged => {
                self.diagnostics.push(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::SketchNotConverged,
                    format!(
                        "{context_label} nicht konvergiert (Restfehler {:.4})",
                        max_res
                    ),
                ));
                self.sketches.remove(&feat_id);
                self.solved_sketches_2d.remove(&feat_id);
                self.failed_sketches.insert(feat_id);
            }
            SolveStatus::OverDefined => {
                if has_conflicts {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::SketchInconsistent,
                        format!(
                            "{context_label} überbestimmt mit Konflikt (Bedingungen: {}, Restfehler {:.6})",
                            format_conflict_ids(),
                            max_res
                        ),
                    ));
                    self.sketches.remove(&feat_id);
                    self.solved_sketches_2d.remove(&feat_id);
                    self.failed_sketches.insert(feat_id);
                } else if residual_invalid {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::SketchNotConverged,
                        format!(
                            "{context_label} überbestimmt und nicht konvergiert (Restfehler {:.6})",
                            max_res
                        ),
                    ));
                    self.sketches.remove(&feat_id);
                    self.solved_sketches_2d.remove(&feat_id);
                    self.failed_sketches.insert(feat_id);
                } else {
                    let red_suffix = if red_ids.is_empty() {
                        String::new()
                    } else {
                        let list: Vec<String> = red_ids.iter().map(|id| format!("#{id}")).collect();
                        format!(" ({})", list.join(", "))
                    };
                    self.diagnostics.push(FeatureDiagnostic::warning(
                        feat_id,
                        DiagCode::SketchRedundant,
                        format!(
                            "{context_label} enthält {redundant} redundante Bedingung(en){red_suffix}"
                        ),
                    ));
                    let profiles = sk.extract_profiles();
                    self.sketches.insert(feat_id, (frame, profiles));
                    self.solved_sketches_2d.insert(feat_id, (frame, sk.clone()));
                }
            }
            SolveStatus::UnderDefined | SolveStatus::FullyDefined => {
                if has_conflicts {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::SketchInconsistent,
                        format!(
                            "{context_label} meldet Konfliktbedingungen ({}) trotz Status {status:?}",
                            format_conflict_ids()
                        ),
                    ));
                    self.sketches.remove(&feat_id);
                    self.solved_sketches_2d.remove(&feat_id);
                    self.failed_sketches.insert(feat_id);
                } else if residual_invalid {
                    self.diagnostics.push(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::SketchNotConverged,
                        format!(
                            "{context_label} überschreitet Konvergenztoleranz (Restfehler {:.6})",
                            max_res
                        ),
                    ));
                    self.sketches.remove(&feat_id);
                    self.solved_sketches_2d.remove(&feat_id);
                    self.failed_sketches.insert(feat_id);
                } else {
                    let profiles = sk.extract_profiles();
                    self.sketches.insert(feat_id, (frame, profiles));
                    self.solved_sketches_2d.insert(feat_id, (frame, sk.clone()));
                }
            }
        }
    }

    fn resolve_surface_face_slot(
        &mut self,
        feat_id: FeatureId,
        face_slot: usize,
        raw_face_id: u32,
        sig: Option<&FaceSignature>,
        label: &str,
    ) -> Result<u32, Box<FeatureDiagnostic>> {
        if let Some(keys) = self.tnp_face_refs.get(&feat_id).cloned() {
            if !keys.is_empty() {
                // Fail-closed Cycle 2 rule: when TNP face keys are bound on this feature,
                // NEVER fall back to FaceSignature or raw face_id on Missing/Ambiguous!
                let Some(key) = keys.get(face_slot) else {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::MissingReference,
                        format!("TNP-Flaechenschluessel (Slot #{face_slot}) fuer {label} fehlt"),
                    )));
                };
                return match self.resolve_tnp_face_with_hint(
                    key,
                    sig,
                    crate::tnp::TnpResolutionPolicy::ExactOne,
                ) {
                    crate::tnp::TnpResolutionOutcome::Resolved(hits) if !hits.is_empty() => {
                        Ok(hits[0])
                    }
                    crate::tnp::TnpResolutionOutcome::AmbiguousSplit(_) => {
                        let key_lbl = self.format_tnp_face_key_label(feat_id, face_slot);
                        Err(Box::new(FeatureDiagnostic::error(
                            feat_id,
                            DiagCode::AmbiguousReference,
                            format!(
                                "Flaechenreferenz{key_lbl} fuer {label} mehrdeutig - bitte neu auswaehlen"
                            ),
                        )))
                    }
                    crate::tnp::TnpResolutionOutcome::Missing
                    | crate::tnp::TnpResolutionOutcome::Resolved(_) => {
                        let key_lbl = self.format_tnp_face_key_label(feat_id, face_slot);
                        Err(Box::new(FeatureDiagnostic::error(
                            feat_id,
                            DiagCode::MissingReference,
                            format!(
                                "Referenzierte Flaeche{key_lbl} fuer {label} nicht mehr gefunden"
                            ),
                        )))
                    }
                };
            }
        }
        // Genuine legacy path (no persistent TNP keys bound on this feature):
        if raw_face_id == 0 && sig.is_none() {
            return Err(Box::new(FeatureDiagnostic::error(
                feat_id,
                DiagCode::MissingReference,
                format!(
                    "{label}: keine Flaeche gewaehlt (face_id == 0 ohne gueltige TNP-Referenz abgelehnt)"
                ),
            )));
        }
        if let Some(s) = sig {
            let Some(mesh) = self.get_or_build_resolve_mesh() else {
                return Err(Box::new(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::NoBaseBody,
                    format!("{label} erfordert einen bestehenden Grundkoerper"),
                )));
            };
            let res = resolve_faces(mesh, &[raw_face_id], std::slice::from_ref(s));
            if !res.ambiguous.is_empty() {
                return Err(Box::new(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::AmbiguousReference,
                    format!("Flaechenreferenz fuer {label} mehrdeutig - bitte neu auswaehlen"),
                )));
            }
            if !res.missing.is_empty() || res.ids.is_empty() {
                return Err(Box::new(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::MissingReference,
                    format!("Referenzierte Flaeche fuer {label} nicht mehr gefunden"),
                )));
            }
            return Ok(res.ids[0]);
        }
        Ok(raw_face_id)
    }

    fn resolve_surface_edge_slice(
        &mut self,
        feat_id: FeatureId,
        edge_offset: usize,
        raw_edge_ids: &[u32],
        sigs: &[EdgeSignature],
        label: &str,
    ) -> Result<Vec<u32>, Box<FeatureDiagnostic>> {
        let expected_len = raw_edge_ids.len().max(sigs.len());
        if expected_len == 0 {
            return Err(Box::new(FeatureDiagnostic::error(
                feat_id,
                DiagCode::MissingReference,
                format!("{label}: keine 3D-Kanten ausgewaehlt"),
            )));
        }
        if let Some(keys) = self.tnp_edge_refs.get(&feat_id).cloned() {
            if !keys.is_empty() {
                let Some(slice) = keys.get(edge_offset..edge_offset + expected_len) else {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::MissingReference,
                        format!(
                            "TNP-Kantenschluessel fuer {label} unvollstaendig (erwartet {expected_len}, verfuegbar {})",
                            keys.len().saturating_sub(edge_offset)
                        ),
                    )));
                };
                let mut resolved = Vec::with_capacity(expected_len);
                for (i, k) in slice.iter().enumerate() {
                    match self.resolve_tnp_edge_with_hint(
                        k,
                        sigs.get(i),
                        crate::tnp::TnpResolutionPolicy::ExactOne,
                    ) {
                        crate::tnp::TnpResolutionOutcome::Resolved(hits) if !hits.is_empty() => {
                            resolved.push(hits[0]);
                        }
                        crate::tnp::TnpResolutionOutcome::AmbiguousSplit(_) => {
                            return Err(Box::new(FeatureDiagnostic::error(
                                feat_id,
                                DiagCode::AmbiguousReference,
                                format!(
                                    "Kantenreferenz ({k}) fuer {label} mehrdeutig - bitte neu auswaehlen"
                                ),
                            )));
                        }
                        crate::tnp::TnpResolutionOutcome::Missing
                        | crate::tnp::TnpResolutionOutcome::Resolved(_) => {
                            return Err(Box::new(FeatureDiagnostic::error(
                                feat_id,
                                DiagCode::MissingReference,
                                format!(
                                    "Referenzierte Kante ({k}) fuer {label} nicht mehr gefunden"
                                ),
                            )));
                        }
                    }
                }
                return Ok(resolved);
            }
        }
        if !sigs.is_empty() {
            let Some(mesh) = self.get_or_build_resolve_mesh() else {
                return Err(Box::new(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::NoBaseBody,
                    format!("{label} erfordert einen bestehenden Grundkoerper"),
                )));
            };
            let res = resolve_edges(mesh, raw_edge_ids, sigs);
            if !res.ambiguous.is_empty() {
                return Err(Box::new(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::AmbiguousReference,
                    format!("Kantenreferenz fuer {label} mehrdeutig - bitte neu auswaehlen"),
                )));
            }
            if !res.missing.is_empty() || res.ids.len() != expected_len {
                return Err(Box::new(FeatureDiagnostic::error(
                    feat_id,
                    DiagCode::MissingReference,
                    format!("Referenzierte Kanten fuer {label} nicht mehr vollstaendig gefunden"),
                )));
            }
            return Ok(res.ids);
        }
        if raw_edge_ids.contains(&0) {
            return Err(Box::new(FeatureDiagnostic::error(
                feat_id,
                DiagCode::InvalidParameter,
                format!("{label}: ungueltige Kanten-ID #0 abgelehnt"),
            )));
        }
        Ok(raw_edge_ids.to_vec())
    }

    fn resolve_surface_profile_3d(
        &mut self,
        feat_id: FeatureId,
        profile_ref: Option<&SurfaceProfileRef>,
        legacy_pts: &[[f64; 3]],
        face_slot: &mut usize,
        edge_offset: &mut usize,
        label: &str,
    ) -> Result<Vec<[f64; 3]>, Box<FeatureDiagnostic>> {
        let mut pts: Vec<[f64; 3]> = match profile_ref {
            Some(SurfaceProfileRef::SketchProfile {
                sketch_id,
                profile_index,
                flip_orientation,
            }) => {
                if self.failed_sketches.contains(sketch_id)
                    || self.failed_sketches_3d.contains(sketch_id)
                {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::MissingReference,
                        format!(
                            "Referenzierte Skizze #{sketch_id} fuer {label} ist fehlerhaft – Feature uebersprungen"
                        ),
                    )));
                }
                let mut loop_pts = if let Some((frame, profiles)) = self.sketches.get(sketch_id) {
                    if profiles.is_empty() {
                        return Err(Box::new(FeatureDiagnostic::error(
                            feat_id,
                            DiagCode::NoClosedProfiles,
                            format!(
                                "Skizze #{sketch_id} fuer {label} enthaelt keine geschlossene Kontur (offene Skizze abgelehnt)"
                            ),
                        )));
                    }
                    let Some(prof) = profiles.get(*profile_index) else {
                        return Err(Box::new(FeatureDiagnostic::error(
                            feat_id,
                            DiagCode::InvalidParameter,
                            format!(
                                "Profil-Index #{profile_index} in Skizze #{sketch_id} fuer {label} ungueltig ({} Profile verfuegbar)",
                                profiles.len()
                            ),
                        )));
                    };
                    profile_to_polygon_2d(prof)
                        .into_iter()
                        .map(|[u, v]| frame.to_world(u, v).to_array())
                        .collect::<Vec<[f64; 3]>>()
                } else if let Some(s3d) = self.sketches_3d.get(sketch_id) {
                    let polylines = s3d.sample_spine_polylines(12);
                    let closed_loops: Vec<Vec<[f64; 3]>> = polylines
                        .into_iter()
                        .filter_map(|mut poly| {
                            if poly.len() < 4 {
                                return None;
                            }
                            let a = poly.first().copied()?;
                            let b = poly.last().copied()?;
                            let gap = ((a[0] - b[0]).powi(2)
                                + (a[1] - b[1]).powi(2)
                                + (a[2] - b[2]).powi(2))
                            .sqrt();
                            if gap <= 1e-2 {
                                poly.pop();
                                (poly.len() >= 3).then_some(poly)
                            } else {
                                None
                            }
                        })
                        .collect();
                    if closed_loops.is_empty() {
                        return Err(Box::new(FeatureDiagnostic::error(
                            feat_id,
                            DiagCode::NoClosedProfiles,
                            format!(
                                "3D-Skizze #{sketch_id} fuer {label} ist offen (erfordert geschlossene 3D-Schleife)"
                            ),
                        )));
                    }
                    let Some(chosen) = closed_loops.get(*profile_index) else {
                        return Err(Box::new(FeatureDiagnostic::error(
                            feat_id,
                            DiagCode::InvalidParameter,
                            format!(
                                "3D-Profil-Index #{profile_index} in 3D-Skizze #{sketch_id} fuer {label} ungueltig ({} geschlossene Schleifen)",
                                closed_loops.len()
                            ),
                        )));
                    };
                    chosen.clone()
                } else {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::MissingReference,
                        format!("Referenzierte Skizze #{sketch_id} fuer {label} nicht gefunden"),
                    )));
                };
                if *flip_orientation {
                    loop_pts.reverse();
                }
                loop_pts
            }
            Some(SurfaceProfileRef::FaceOuterLoop {
                face_id,
                face_signature,
                flip_orientation,
            }) => {
                if self.current_solid.is_none() {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::NoBaseBody,
                        format!("{label} (Flaechen-Aussenkontur) erfordert einen Grundkoerper"),
                    )));
                }
                let slot = *face_slot;
                *face_slot += 1;
                let resolved_fid = self.resolve_surface_face_slot(
                    feat_id,
                    slot,
                    *face_id,
                    face_signature.as_ref(),
                    label,
                )?;
                let Some(solid) = self.current_solid.as_ref() else {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::NoBaseBody,
                        format!("{label} erfordert einen Grundkoerper"),
                    )));
                };
                let mut loop_pts = solid
                    .face_outer_boundary_points_f64(resolved_fid, 0.05)
                    .map_err(|e| Box::new(FeatureDiagnostic::kernel(feat_id, &e)))?;
                if *flip_orientation {
                    loop_pts.reverse();
                }
                loop_pts
            }
            Some(SurfaceProfileRef::EdgeChain {
                edge_ids,
                edge_signatures,
                flip_orientation,
            }) => {
                if self.current_solid.is_none() {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::NoBaseBody,
                        format!("{label} (3D-Kantenkette) erfordert einen Grundkoerper"),
                    )));
                }
                let off = *edge_offset;
                let count = edge_ids.len().max(edge_signatures.len());
                *edge_offset += count;
                let resolved_eids = self.resolve_surface_edge_slice(
                    feat_id,
                    off,
                    edge_ids,
                    edge_signatures,
                    label,
                )?;
                let Some(solid) = self.current_solid.as_ref() else {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::NoBaseBody,
                        format!("{label} erfordert einen Grundkoerper"),
                    )));
                };
                let mut loop_pts = solid
                    .ordered_edge_chain_points_f64(&resolved_eids, true, 0.05)
                    .map_err(|e| Box::new(FeatureDiagnostic::kernel(feat_id, &e)))?;
                if *flip_orientation {
                    loop_pts.reverse();
                }
                loop_pts
            }
            Some(SurfaceProfileRef::ManualPoints3D {
                points_3d,
                flip_orientation,
            }) => {
                let mut loop_pts = points_3d.clone();
                if *flip_orientation {
                    loop_pts.reverse();
                }
                loop_pts
            }
            None => legacy_pts.to_vec(),
        };

        if pts.len() < 3 || pts.iter().any(|p| !p.iter().all(|c| valid_coord(*c))) {
            return Err(Box::new(FeatureDiagnostic::error(
                feat_id,
                DiagCode::InvalidParameter,
                format!(
                    "{label}: mindestens 3 endliche 3D-Randpunkte erforderlich (erhalten: {})",
                    pts.len()
                ),
            )));
        }
        // Remove duplicated closing vertex if caller provided explicit closure
        if pts.len() >= 4 {
            if let (Some(a), Some(b)) = (pts.first().copied(), pts.last().copied()) {
                let gap =
                    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
                if gap <= 1e-5 {
                    pts.pop();
                }
            }
        }
        Ok(pts)
    }

    fn sample_2d_sketch_curves_world_f64(frame: &PlaneFrame, sk: &Sketch2D) -> Vec<Vec<[f64; 3]>> {
        let pt_pos = |pid: hainbuch_sketch::EntityId| -> Option<[f64; 2]> {
            sk.entities.iter().find_map(|e| match *e {
                SketchEntity::Point { id, x, y, .. } if id == pid => Some([x, y]),
                _ => None,
            })
        };
        let to_w = |[u, v]: [f64; 2]| -> [f64; 3] { frame.to_world(u, v).to_array() };
        let mut out: Vec<Vec<[f64; 3]>> = Vec::new();
        for ent in &sk.entities {
            if ent.is_construction() {
                continue;
            }
            match ent {
                SketchEntity::Line { start, end, .. } => {
                    if let (Some(a), Some(b)) = (pt_pos(*start), pt_pos(*end)) {
                        if (a[0] - b[0]).hypot(a[1] - b[1]) >= 1e-6 {
                            out.push(vec![to_w(a), to_w(b)]);
                        }
                    }
                }
                SketchEntity::Arc {
                    center,
                    start,
                    end,
                    ccw,
                    ..
                } => {
                    if let (Some(c), Some(s), Some(e)) =
                        (pt_pos(*center), pt_pos(*start), pt_pos(*end))
                    {
                        let r = (s[0] - c[0]).hypot(s[1] - c[1]);
                        if r >= 1e-6 {
                            let a0 = (s[1] - c[1]).atan2(s[0] - c[0]);
                            let a1 = (e[1] - c[1]).atan2(e[0] - c[0]);
                            let mut sweep = if *ccw {
                                (a1 - a0).rem_euclid(std::f64::consts::TAU)
                            } else {
                                -((a0 - a1).rem_euclid(std::f64::consts::TAU))
                            };
                            if sweep.abs() < 1e-6 {
                                sweep = if *ccw {
                                    std::f64::consts::TAU
                                } else {
                                    -std::f64::consts::TAU
                                };
                            }
                            let steps = 16usize;
                            let pts: Vec<[f64; 3]> = (0..=steps)
                                .map(|k| {
                                    let ang = a0 + sweep * (k as f64 / steps as f64);
                                    to_w([c[0] + r * ang.cos(), c[1] + r * ang.sin()])
                                })
                                .collect();
                            out.push(pts);
                        }
                    }
                }
                SketchEntity::Spline {
                    control_points,
                    closed,
                    ..
                } => {
                    let ctrl: Vec<[f64; 2]> = control_points
                        .iter()
                        .filter_map(|&pid| pt_pos(pid))
                        .collect();
                    if ctrl.len() >= 2 {
                        let sampled = evaluate_spline_2d(&ctrl, *closed, 12);
                        if sampled.len() >= 2 {
                            out.push(sampled.into_iter().map(to_w).collect());
                        }
                    }
                }
                SketchEntity::Circle { center, radius, .. } => {
                    if let Some(c) = pt_pos(*center) {
                        if *radius > 1e-6 {
                            let pts: Vec<[f64; 3]> = (0..=24)
                                .map(|k| {
                                    let a = (k as f64) * std::f64::consts::TAU / 24.0;
                                    to_w([c[0] + radius * a.cos(), c[1] + radius * a.sin()])
                                })
                                .collect();
                            out.push(pts);
                        }
                    }
                }
                SketchEntity::Ellipse {
                    center,
                    rx,
                    ry,
                    rotation_rad,
                    ..
                } => {
                    if let Some(c) = pt_pos(*center) {
                        let pts = sample_ellipse_points(c[0], c[1], *rx, *ry, *rotation_rad, 32);
                        if pts.len() >= 3 {
                            let mut w: Vec<[f64; 3]> = pts.into_iter().map(to_w).collect();
                            if let Some(&first) = w.first() {
                                w.push(first);
                            }
                            out.push(w);
                        }
                    }
                }
                SketchEntity::Rectangle {
                    cx,
                    cy,
                    width,
                    height,
                    ..
                } => {
                    let hw = width * 0.5;
                    let hh = height * 0.5;
                    if hw > 1e-6 && hh > 1e-6 {
                        out.push(vec![
                            to_w([cx - hw, cy - hh]),
                            to_w([cx + hw, cy - hh]),
                            to_w([cx + hw, cy + hh]),
                            to_w([cx - hw, cy + hh]),
                            to_w([cx - hw, cy - hh]),
                        ]);
                    }
                }
                SketchEntity::Point { .. } | SketchEntity::Slot { .. } => {}
            }
        }
        out
    }

    fn resolve_surface_guide_3d(
        &mut self,
        feat_id: FeatureId,
        guide_ref: Option<&SurfaceGuideRef>,
        legacy_pts: &[[f64; 3]],
        edge_offset: &mut usize,
        label: &str,
    ) -> Result<Vec<[f64; 3]>, Box<FeatureDiagnostic>> {
        let pts: Vec<[f64; 3]> = match guide_ref {
            Some(SurfaceGuideRef::SketchCurve {
                sketch_id,
                entity_index,
                flip_orientation,
            }) => {
                if self.failed_sketches.contains(sketch_id)
                    || self.failed_sketches_3d.contains(sketch_id)
                {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::MissingReference,
                        format!(
                            "Referenzierte Leitkurven-Skizze #{sketch_id} fuer {label} ist fehlerhaft"
                        ),
                    )));
                }
                let mut curve = if let Some(s3d) = self.sketches_3d.get(sketch_id) {
                    let polylines = s3d.sample_spine_polylines(12);
                    let Some(chosen) = polylines.get(*entity_index) else {
                        return Err(Box::new(FeatureDiagnostic::error(
                            feat_id,
                            DiagCode::InvalidParameter,
                            format!(
                                "Leitkurven-Index #{entity_index} in 3D-Skizze #{sketch_id} fuer {label} ungueltig ({} Kurven)",
                                polylines.len()
                            ),
                        )));
                    };
                    chosen.clone()
                } else if let Some((frame, sk2d)) = self.solved_sketches_2d.get(sketch_id) {
                    let curves = Self::sample_2d_sketch_curves_world_f64(frame, sk2d);
                    let Some(chosen) = curves.get(*entity_index) else {
                        return Err(Box::new(FeatureDiagnostic::error(
                            feat_id,
                            DiagCode::InvalidParameter,
                            format!(
                                "Leitkurven-Index #{entity_index} in Skizze #{sketch_id} fuer {label} ungueltig ({} Kurven)",
                                curves.len()
                            ),
                        )));
                    };
                    chosen.clone()
                } else {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::MissingReference,
                        format!(
                            "Referenzierte Leitkurven-Skizze #{sketch_id} fuer {label} nicht gefunden"
                        ),
                    )));
                };
                if *flip_orientation {
                    curve.reverse();
                }
                curve
            }
            Some(SurfaceGuideRef::EdgeChain {
                edge_ids,
                edge_signatures,
                flip_orientation,
            }) => {
                if self.current_solid.is_none() {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::NoBaseBody,
                        format!("{label} (3D-Kantenkette) erfordert einen Grundkoerper"),
                    )));
                }
                let off = *edge_offset;
                let count = edge_ids.len().max(edge_signatures.len());
                *edge_offset += count;
                let resolved_eids = self.resolve_surface_edge_slice(
                    feat_id,
                    off,
                    edge_ids,
                    edge_signatures,
                    label,
                )?;
                let Some(solid) = self.current_solid.as_ref() else {
                    return Err(Box::new(FeatureDiagnostic::error(
                        feat_id,
                        DiagCode::NoBaseBody,
                        format!("{label} erfordert einen Grundkoerper"),
                    )));
                };
                let mut curve = solid
                    .ordered_edge_chain_points_f64(&resolved_eids, false, 0.05)
                    .map_err(|e| Box::new(FeatureDiagnostic::kernel(feat_id, &e)))?;
                if *flip_orientation {
                    curve.reverse();
                }
                curve
            }
            Some(SurfaceGuideRef::ManualPoints3D {
                points_3d,
                flip_orientation,
            }) => {
                let mut curve = points_3d.clone();
                if *flip_orientation {
                    curve.reverse();
                }
                curve
            }
            None => legacy_pts.to_vec(),
        };

        if pts.len() < 2 || pts.iter().any(|p| !p.iter().all(|c| valid_coord(*c))) {
            return Err(Box::new(FeatureDiagnostic::error(
                feat_id,
                DiagCode::InvalidParameter,
                format!(
                    "{label}: mindestens 2 endliche 3D-Leitkurvenpunkte erforderlich (erhalten: {})",
                    pts.len()
                ),
            )));
        }
        Ok(pts)
    }
}

#[cfg(test)]
mod invalid_sketch_gating_tests {
    use super::*;
    use crate::{BasePlane, PlaneRef};
    use hainbuch_sketch::SketchConstraint;

    fn rect_40x20() -> Sketch2D {
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 20.0, false);
        sk
    }

    fn base_report(status: SolveStatus) -> SolveReport {
        SolveReport {
            status,
            degrees_of_freedom: 0,
            max_residual: 0.0,
            iterations: 1,
            entity_status: HashMap::new(),
            rank: 4,
            num_variables: 4,
            num_equations: 4,
            redundant_equations: 0,
            conflicting_constraints: Vec::new(),
            redundant_constraints: Vec::new(),
            has_non_finite: false,
            branch_flips_detected: 0,
            branch_preserved: true,
        }
    }

    #[test]
    fn record_sketch_solve_outcome_blocks_invalid_and_conflicting_overdefined_reports() {
        let sk = rect_40x20();
        let frame = PlaneFrame::top();

        // 1. Inconsistent -> blocked, no profiles
        let mut st = EvalState::new(HashMap::new(), HashMap::new(), BTreeMap::new());
        let mut rep = base_report(SolveStatus::Inconsistent);
        rep.conflicting_constraints = vec![10, 11];
        rep.max_residual = 5.0;
        st.record_sketch_solve_outcome(1, "Skizze", frame, &sk, rep);
        assert!(st.failed_sketches.contains(&1));
        assert!(!st.sketches.contains_key(&1));
        assert!(st
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == DiagCode::SketchInconsistent));

        // 2. NotConverged -> blocked, no profiles
        let mut st = EvalState::new(HashMap::new(), HashMap::new(), BTreeMap::new());
        let mut rep = base_report(SolveStatus::NotConverged);
        rep.max_residual = 0.25;
        st.record_sketch_solve_outcome(2, "Skizze", frame, &sk, rep);
        assert!(st.failed_sketches.contains(&2));
        assert!(!st.sketches.contains_key(&2));
        assert!(st
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == DiagCode::SketchNotConverged));

        // 3. OverDefined with max_residual > 1e-6 -> blocked fail-closed!
        let mut st = EvalState::new(HashMap::new(), HashMap::new(), BTreeMap::new());
        let mut rep = base_report(SolveStatus::OverDefined);
        rep.redundant_equations = 1;
        rep.max_residual = 2e-5;
        st.record_sketch_solve_outcome(3, "Skizze", frame, &sk, rep);
        assert!(st.failed_sketches.contains(&3));
        assert!(!st.sketches.contains_key(&3));
        assert!(st
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == DiagCode::SketchNotConverged));

        // 4. OverDefined with non-empty conflicting_constraints -> blocked fail-closed!
        let mut st = EvalState::new(HashMap::new(), HashMap::new(), BTreeMap::new());
        let mut rep = base_report(SolveStatus::OverDefined);
        rep.redundant_equations = 1;
        rep.max_residual = 0.0;
        rep.conflicting_constraints = vec![7, 8];
        st.record_sketch_solve_outcome(4, "Skizze auf Fläche", frame, &sk, rep);
        assert!(st.failed_sketches.contains(&4));
        assert!(!st.sketches.contains_key(&4));
        assert!(st.diagnostics.iter().any(|d| {
            d.severity == Severity::Error
                && d.code == DiagCode::SketchInconsistent
                && d.message.contains("#7")
                && d.message.contains("#8")
        }));

        // 5. OverDefined with non-finite residual -> blocked fail-closed!
        let mut st = EvalState::new(HashMap::new(), HashMap::new(), BTreeMap::new());
        let mut rep = base_report(SolveStatus::OverDefined);
        rep.has_non_finite = true;
        st.record_sketch_solve_outcome(5, "Skizze", frame, &sk, rep);
        assert!(st.failed_sketches.contains(&5));
        assert!(!st.sketches.contains_key(&5));

        // 6. Consistent OverDefined (residual <= 1e-6, no conflicts, finite) -> emits profiles + Warning!
        let mut st = EvalState::new(HashMap::new(), HashMap::new(), BTreeMap::new());
        let mut rep = base_report(SolveStatus::OverDefined);
        rep.redundant_equations = 1;
        rep.redundant_constraints = vec![9];
        rep.max_residual = 1e-9;
        st.record_sketch_solve_outcome(6, "Skizze", frame, &sk, rep);
        assert!(!st.failed_sketches.contains(&6));
        assert!(st.sketches.get(&6).is_some_and(|(_, p)| !p.is_empty()));
        assert!(st
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Warning && d.code == DiagCode::SketchRedundant));
    }

    #[test]
    fn inconsistent_second_sketch_blocks_extrude_cut_and_multisketch_loft_cleanly() {
        // Build valid 40x20x10 base box (8000 mm^3)
        let mut doc = PartDocument::empty("InvalidCutGate");
        let sk1_id = doc.push_feature(
            "BasisSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: rect_40x20(),
            },
        );
        doc.push_feature(
            "Quader",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk1_id,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );

        // Build contradictory second sketch (same edge constrained to 10 mm AND 25 mm)
        let mut bad_sk = Sketch2D::new();
        let p1 = bad_sk.add_point(5.0, 5.0, false);
        let p2 = bad_sk.add_point(15.0, 5.0, false);
        let p3 = bad_sk.add_point(15.0, 15.0, false);
        let p4 = bad_sk.add_point(5.0, 15.0, false);
        bad_sk.add_line(p1, p2, false);
        bad_sk.add_line(p2, p3, false);
        bad_sk.add_line(p3, p4, false);
        bad_sk.add_line(p4, p1, false);
        bad_sk.add_constraint(SketchConstraint::Fixed {
            id: 0,
            point: p1,
            x: 5.0,
            y: 5.0,
        });
        bad_sk.add_constraint(SketchConstraint::Horizontal {
            id: 0,
            a: p1,
            b: p2,
        });
        bad_sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p1,
            b: p2,
            value: 10.0,
        });
        bad_sk.add_constraint(SketchConstraint::Distance {
            id: 0,
            a: p1,
            b: p2,
            value: 25.0,
        });
        let sk2_id = doc.push_feature(
            "FehlerSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: bad_sk,
            },
        );
        let cut_id = doc.push_feature(
            "SchnittFehler",
            FeatureKind::ExtrudeCut {
                sketch_id: sk2_id,
                depth_mm: 10.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );

        let out = doc.rebuild(0.2);
        assert!(out.has_errors());
        assert!(out.diagnostics.iter().any(|d| {
            d.feature_id == sk2_id
                && d.severity == Severity::Error
                && d.code == DiagCode::SketchInconsistent
        }));
        assert!(out.diagnostics.iter().any(|d| {
            d.feature_id == cut_id
                && d.severity == Severity::Error
                && d.code == DiagCode::MissingReference
        }));
        // The invalid cut must NOT have modified the base 8000 mm^3 box volume.
        assert!(
            (out.mass_props.volume_mm3 - 8_000.0).abs() < 1e-2,
            "invalid ExtrudeCut must be skipped cleanly, got vol={}",
            out.mass_props.volume_mm3
        );

        // Also test MultiSketchLoft with 2 valid + 1 invalid sketch -> must NOT emit partial loft!
        let mut loft_doc = PartDocument::empty("InvalidLoftGate");
        let s_a = loft_doc.push_feature(
            "S_A",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: rect_40x20(),
            },
        );
        let s_b = loft_doc.push_feature(
            "S_B",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 20.0),
                plane_feature_id: None,
                sketch: rect_40x20(),
            },
        );
        let s_bad = loft_doc.push_feature(
            "S_Bad",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 40.0),
                plane_feature_id: None,
                sketch: match &doc.feature(sk2_id).expect("sk2").kind {
                    FeatureKind::Sketch { sketch, .. } => sketch.clone(),
                    _ => Sketch2D::new(),
                },
            },
        );
        loft_doc.push_feature(
            "Loft",
            FeatureKind::MultiSketchLoft {
                sketch_ids: vec![s_a, s_b, s_bad],
                ruled: true,
            },
        );
        let loft_out = loft_doc.rebuild(0.2);
        assert!(loft_out.has_errors());
        assert!(
            loft_out.solid.is_none(),
            "MultiSketchLoft must fail closed and emit NO partial solid when any referenced sketch is invalid"
        );
    }
}
