//! Parametric `PartDocument`, `FeatureKind`, `FeatureNode`, configurations, and `.hcad` persistence.

use crate::dag::DependencyGraph;
use crate::eval::{
    compute_dag_branch_hashes, compute_feature_chain_hash, CacheEntry, DiagCode, EvalState,
    FeatureDiagnostic, FeatureTiming, RebuildCache, RebuildOutput, CACHE_FORMAT, MAX_CACHE_ENTRIES,
};
use crate::naming::{EdgeSignature, FaceSignature};
use crate::params::{eval_expression, resolve_parameters, GlobalParameter, ParameterBinding};
use crate::threads::{recognize_threads_from_mesh, KnurlPattern};
use crate::{
    default_countersink_angle, default_std_plane_visibility, default_text_spacing, default_true,
    legacy_schema_version, BasePlane, CoreError, FeatureId, MaterialKind, PlaneRef, RefPlaneDef,
    ResolvedRefPlane, SavedCameraView, CURRENT_SCHEMA_VERSION,
};
use hainbuch_kernel::{
    BrepSolid, HoleClassification, KernelError, KernelErrorCode, MassProperties,
    RecognizedHoleEditKind, RenderMesh, SeamContinuityLevel,
};
use hainbuch_sketch::{Sketch2D, Sketch3D};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap, HashSet};
use std::io::Read;
use std::path::{Path, PathBuf};
use std::time::Instant;

const MAX_LINKED_CAD_FILE_BYTES: u64 = 256 * 1024 * 1024;
const MAX_LINKED_SIDECAR_BYTES: u64 = 16 * 1024 * 1024;

pub(crate) fn is_step_cad_path(path: &Path) -> bool {
    path.extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp"))
}

pub(crate) fn read_regular_file_bytes_bounded(
    path: &Path,
    max_bytes: u64,
) -> Result<Vec<u8>, String> {
    if path.as_os_str().is_empty() {
        return Err("empty path".into());
    }
    let meta = std::fs::symlink_metadata(path)
        .map_err(|e| format!("cannot stat '{}': {e}", path.display()))?;
    if meta.file_type().is_symlink() {
        return Err(format!(
            "'{}' rejected: symlink is not allowed for linked CAD provenance",
            path.display()
        ));
    }
    if !meta.file_type().is_file() {
        return Err(format!("'{}' rejected: not a regular file", path.display()));
    }
    if meta.len() > max_bytes {
        return Err(format!(
            "'{}' exceeds maximum allowed size ({} > {max_bytes} bytes)",
            path.display(),
            meta.len()
        ));
    }
    let file =
        std::fs::File::open(path).map_err(|e| format!("cannot open '{}': {e}", path.display()))?;
    let mut bytes = Vec::with_capacity(usize::try_from(meta.len()).unwrap_or(0).min(1024 * 1024));
    let mut limited = file.take(max_bytes.saturating_add(1));
    limited
        .read_to_end(&mut bytes)
        .map_err(|e| format!("cannot read '{}': {e}", path.display()))?;
    if (bytes.len() as u64) > max_bytes {
        return Err(format!(
            "'{}' exceeded maximum allowed size ({max_bytes} bytes) while reading",
            path.display()
        ));
    }
    Ok(bytes)
}

struct LiveSidecarProbe {
    path: PathBuf,
    present: bool,
    sha256: Option<String>,
    read_error: Option<String>,
}

fn probe_step_sidecar(step_path: &Path) -> LiveSidecarProbe {
    let sidecar_path = step_path.with_extension("pmi.json");
    match std::fs::symlink_metadata(&sidecar_path) {
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => LiveSidecarProbe {
            path: sidecar_path,
            present: false,
            sha256: None,
            read_error: None,
        },
        Err(e) => LiveSidecarProbe {
            path: sidecar_path,
            present: true,
            sha256: None,
            read_error: Some(format!("sidecar stat failed: {e}")),
        },
        Ok(meta) => {
            if meta.file_type().is_symlink() || !meta.file_type().is_file() {
                LiveSidecarProbe {
                    path: sidecar_path,
                    present: true,
                    sha256: None,
                    read_error: Some("sidecar rejected: symlink or non-regular file".into()),
                }
            } else {
                match read_regular_file_bytes_bounded(&sidecar_path, MAX_LINKED_SIDECAR_BYTES) {
                    Ok(bytes) => LiveSidecarProbe {
                        path: sidecar_path,
                        present: true,
                        sha256: Some(crate::drawing::sha256_hex(&bytes)),
                        read_error: None,
                    },
                    Err(e) => LiveSidecarProbe {
                        path: sidecar_path,
                        present: true,
                        sha256: None,
                        read_error: Some(e),
                    },
                }
            }
        }
    }
}

/// Persistent reference to a closed 3D surface boundary / profile loop.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum SurfaceProfileRef {
    /// Closed profile from a 2D `Sketch` / `SketchOnFace` or a closed 3D loop in `Sketch3D`.
    SketchProfile {
        sketch_id: FeatureId,
        #[serde(default)]
        profile_index: usize,
        #[serde(default)]
        flip_orientation: bool,
    },
    /// Exact `f64` outer boundary wire of a B-Rep face (persisted via TNP + `FaceSignature`).
    FaceOuterLoop {
        face_id: u32,
        #[serde(default)]
        face_signature: Option<FaceSignature>,
        #[serde(default)]
        flip_orientation: bool,
    },
    /// Head-to-tail closed chain of 3D B-Rep edges (persisted via TNP + `EdgeSignature`s).
    EdgeChain {
        edge_ids: Vec<u32>,
        #[serde(default)]
        edge_signatures: Vec<EdgeSignature>,
        #[serde(default)]
        flip_orientation: bool,
    },
    /// Explicit legacy / manual 3D boundary loop points (never fabricated automatically).
    ManualPoints3D {
        points_3d: Vec<[f64; 3]>,
        #[serde(default)]
        flip_orientation: bool,
    },
}

impl SurfaceProfileRef {
    pub fn flip_orientation(&self) -> bool {
        match self {
            Self::SketchProfile {
                flip_orientation, ..
            }
            | Self::FaceOuterLoop {
                flip_orientation, ..
            }
            | Self::EdgeChain {
                flip_orientation, ..
            }
            | Self::ManualPoints3D {
                flip_orientation, ..
            } => *flip_orientation,
        }
    }

    pub fn flip_orientation_mut(&mut self) -> &mut bool {
        match self {
            Self::SketchProfile {
                flip_orientation, ..
            }
            | Self::FaceOuterLoop {
                flip_orientation, ..
            }
            | Self::EdgeChain {
                flip_orientation, ..
            }
            | Self::ManualPoints3D {
                flip_orientation, ..
            } => flip_orientation,
        }
    }

    pub fn referenced_sketch_id(&self) -> Option<FeatureId> {
        match self {
            Self::SketchProfile { sketch_id, .. } => Some(*sketch_id),
            _ => None,
        }
    }

    pub fn requires_base_body(&self) -> bool {
        matches!(self, Self::FaceOuterLoop { .. } | Self::EdgeChain { .. })
    }

    pub fn has_topological_ref(&self) -> bool {
        match self {
            Self::FaceOuterLoop {
                face_id,
                face_signature,
                ..
            } => *face_id > 0 || face_signature.is_some(),
            Self::EdgeChain {
                edge_ids,
                edge_signatures,
                ..
            } => !edge_ids.is_empty() || !edge_signatures.is_empty(),
            _ => false,
        }
    }

    pub(crate) fn collect_topo_ids(&self, faces: &mut Vec<u32>, edges: &mut Vec<u32>) {
        match self {
            Self::FaceOuterLoop { face_id, .. } if *face_id > 0 => faces.push(*face_id),
            Self::EdgeChain { edge_ids, .. } => {
                edges.extend(edge_ids.iter().copied().filter(|&id| id > 0));
            }
            _ => {}
        }
    }
}

/// Persistent reference to a 3D guide curve (open or closed) for `GuideLoft`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum SurfaceGuideRef {
    /// Curve entity / spine polyline from a 3D `Sketch3D` or 2D `Sketch` / `SketchOnFace`.
    SketchCurve {
        sketch_id: FeatureId,
        #[serde(default)]
        entity_index: usize,
        #[serde(default)]
        flip_orientation: bool,
    },
    /// Head-to-tail chain of 3D B-Rep edges (persisted via TNP + `EdgeSignature`s).
    EdgeChain {
        edge_ids: Vec<u32>,
        #[serde(default)]
        edge_signatures: Vec<EdgeSignature>,
        #[serde(default)]
        flip_orientation: bool,
    },
    /// Explicit legacy / manual 3D guide polyline points (never fabricated automatically).
    ManualPoints3D {
        points_3d: Vec<[f64; 3]>,
        #[serde(default)]
        flip_orientation: bool,
    },
}

impl SurfaceGuideRef {
    pub fn flip_orientation(&self) -> bool {
        match self {
            Self::SketchCurve {
                flip_orientation, ..
            }
            | Self::EdgeChain {
                flip_orientation, ..
            }
            | Self::ManualPoints3D {
                flip_orientation, ..
            } => *flip_orientation,
        }
    }

    pub fn flip_orientation_mut(&mut self) -> &mut bool {
        match self {
            Self::SketchCurve {
                flip_orientation, ..
            }
            | Self::EdgeChain {
                flip_orientation, ..
            }
            | Self::ManualPoints3D {
                flip_orientation, ..
            } => flip_orientation,
        }
    }

    pub fn referenced_sketch_id(&self) -> Option<FeatureId> {
        match self {
            Self::SketchCurve { sketch_id, .. } => Some(*sketch_id),
            _ => None,
        }
    }

    pub fn requires_base_body(&self) -> bool {
        matches!(self, Self::EdgeChain { .. })
    }

    pub fn has_topological_ref(&self) -> bool {
        match self {
            Self::EdgeChain {
                edge_ids,
                edge_signatures,
                ..
            } => !edge_ids.is_empty() || !edge_signatures.is_empty(),
            _ => false,
        }
    }

    pub(crate) fn collect_topo_ids(&self, edges: &mut Vec<u32>) {
        if let Self::EdgeChain { edge_ids, .. } = self {
            edges.extend(edge_ids.iter().copied().filter(|&id| id > 0));
        }
    }
}

/// Explicit continuity mode for [`FeatureKind::BoundaryPatchG2`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BoundaryPatchMode {
    /// Unconstrained free `GeomAbs_C0` plate-energy patch: achieves G0 only, NEVER claims G1/G2.
    FreeC0Plate,
    /// Tangent-continuous (`G1`) patch anchored to a B-Rep support face (fails closed if 0 seams qualify or G1 fails).
    SupportedG1Tangent,
    /// Curvature-continuous (`G2`) patch anchored to a B-Rep support face (fails closed if 0 seams qualify or G2 fails).
    SupportedG2Curvature,
}

impl BoundaryPatchMode {
    pub fn requested_continuity(self) -> SeamContinuityLevel {
        match self {
            Self::FreeC0Plate => SeamContinuityLevel::G0Position,
            Self::SupportedG1Tangent => SeamContinuityLevel::G1Tangent,
            Self::SupportedG2Curvature => SeamContinuityLevel::G2Curvature,
        }
    }

    pub fn requires_support_face(self) -> bool {
        !matches!(self, Self::FreeC0Plate)
    }

    /// Resolves backward-compatible legacy default for `.hcad` files without `continuity_mode`:
    /// without support face -> `FreeC0Plate`; with support face -> `SupportedG1Tangent` (NEVER falsely G2!).
    pub fn effective_for_legacy(mode: Option<Self>, has_support_face: bool) -> Self {
        mode.unwrap_or(if has_support_face {
            Self::SupportedG1Tangent
        } else {
            Self::FreeC0Plate
        })
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum FeatureKind {
    Sketch {
        plane: PlaneRef,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        plane_feature_id: Option<FeatureId>,
        sketch: Sketch2D,
    },
    ExtrudeBoss {
        sketch_id: FeatureId,
        depth_mm: f64,
        symmetric: bool,
        reverse: bool,
    },
    ExtrudeCut {
        sketch_id: FeatureId,
        depth_mm: f64,
        through_all: bool,
        symmetric: bool,
        reverse: bool,
    },
    HoleWizard {
        plane: PlaneRef,
        x_mm: f64,
        y_mm: f64,
        diameter_mm: f64,
        depth_mm: f64,
        through_all: bool,
        counterbore_dia_mm: f64,
        counterbore_depth_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        thread_designation: Option<String>,
        #[serde(default)]
        countersink_dia_mm: f64,
        #[serde(default = "default_countersink_angle")]
        countersink_angle_deg: f64,
        #[serde(default)]
        modeled_thread_3d: bool,
    },
    CircularHolePattern {
        plane: PlaneRef,
        bolt_circle_dia_mm: f64,
        hole_dia_mm: f64,
        count: u32,
        start_angle_deg: f64,
        depth_mm: f64,
        through_all: bool,
    },
    Fillet {
        edge_ids: Vec<u32>,
        #[serde(default)]
        edge_signatures: Vec<EdgeSignature>,
        radius_mm: f64,
        /// Optional end radius for variable-radius fillets (`radius_mm` -> `radius_end_mm`).
        #[serde(default, skip_serializing_if = "Option::is_none")]
        radius_end_mm: Option<f64>,
    },
    Chamfer {
        edge_ids: Vec<u32>,
        #[serde(default)]
        edge_signatures: Vec<EdgeSignature>,
        distance_mm: f64,
    },
    Shell {
        remove_face_ids: Vec<u32>,
        #[serde(default)]
        face_signatures: Vec<FaceSignature>,
        thickness_mm: f64,
        /// Optional per-face wall thickness overrides `(face_id, thickness_mm)` for Multi-Thickness Shell.
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        face_thickness_overrides: Vec<(u32, f64)>,
    },
    LoftConic {
        plane: PlaneRef,
        bottom_dia_mm: f64,
        mid_dia_mm: f64,
        top_dia_mm: f64,
        height_mm: f64,
        ruled: bool,
    },
    RevolveBoss {
        sketch_id: FeatureId,
        angle_deg: f64,
    },
    MirrorBody {
        plane: PlaneRef,
        fuse: bool,
    },
    SweepPipe {
        #[serde(default)]
        spine_points: Vec<[f64; 3]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        spine_sketch_3d_id: Option<FeatureId>,
        outer_dia_mm: f64,
        wall_mm: f64,
        cut: bool,
    },
    Draft {
        neutral_plane: PlaneRef,
        angle_deg: f64,
    },
    LinearPattern {
        count_x: u32,
        spacing_x_mm: f64,
        count_z: u32,
        spacing_z_mm: f64,
    },
    CircularBodyPattern {
        axis_plane: PlaneRef,
        #[serde(default)]
        axis_ref: Option<FeatureId>,
        count: u32,
        total_angle_deg: f64,
    },
    RefPlane {
        plane: PlaneRef,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        definition: Option<RefPlaneDef>,
        #[serde(default = "default_true")]
        visible: bool,
    },
    RefAxis {
        origin: [f64; 3],
        direction: [f64; 3],
    },
    RefPoint {
        position: [f64; 3],
    },
    Rib {
        plane: PlaneRef,
        x1_mm: f64,
        y1_mm: f64,
        x2_mm: f64,
        y2_mm: f64,
        thickness_mm: f64,
        height_mm: f64,
    },
    MultiSketchLoft {
        sketch_ids: Vec<FeatureId>,
        ruled: bool,
    },
    ImportedStep {
        path: PathBuf,
    },
    /// Sketch dynamically attached to a planar B-Rep face via topological FaceSignature.
    SketchOnFace {
        face_id: u32,
        face_signature: FaceSignature,
        fallback_plane: PlaneRef,
        sketch: Sketch2D,
    },
    /// Asymmetric two-distance chamfer on selected edges.
    AsymmetricChamfer {
        edge_ids: Vec<u32>,
        #[serde(default)]
        edge_signatures: Vec<EdgeSignature>,
        dist1_mm: f64,
        dist2_mm: f64,
    },
    /// Multi-body boolean combine (Fuse / Cut / Common) against an extruded secondary sketch body.
    BooleanCombine {
        op: BooleanOp,
        secondary_sketch_id: FeatureId,
        depth_mm: f64,
        symmetric: bool,
    },
    /// Subtractive revolution of a closed 2D sketch profile around its local V axis.
    RevolveCut {
        sketch_id: FeatureId,
        angle_deg: f64,
    },
    /// Sweeps a closed 2D sketch profile along an arbitrary 3D polyline/spline spine (additive or subtractive).
    SweepProfile {
        sketch_id: FeatureId,
        #[serde(default)]
        spine_points: Vec<[f64; 3]>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        spine_sketch_3d_id: Option<FeatureId>,
        cut: bool,
    },
    /// Parametric 3D sketch (Line3D chains, 3D interpolating splines, analytical helices) for 3D guide sweeps.
    Sketch3D {
        sketch: Sketch3D,
    },
    /// Parametric ISO / DIN thread (cosmetic engineering metadata or true 3D helical B-Rep cut).
    Thread {
        #[serde(default)]
        face_id: u32,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        face_signature: Option<FaceSignature>,
        plane: PlaneRef,
        #[serde(default)]
        x_mm: f64,
        #[serde(default)]
        y_mm: f64,
        designation: String,
        nominal_dia_mm: f64,
        pitch_mm: f64,
        length_mm: f64,
        #[serde(default)]
        through_all: bool,
        #[serde(default)]
        is_internal: bool,
        #[serde(default)]
        left_hand: bool,
        #[serde(default)]
        modeled_3d: bool,
        #[serde(default)]
        add_chamfer_lead: bool,
    },
    /// DIN 82 knurling pattern (RAA / RGE / RBL / RBR) on a cylindrical surface.
    Knurl {
        #[serde(default)]
        face_id: u32,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        face_signature: Option<FaceSignature>,
        plane: PlaneRef,
        pattern: KnurlPattern,
        pitch_mm: f64,
        length_mm: f64,
        #[serde(default)]
        offset_mm: f64,
        depth_mm: f64,
        #[serde(default)]
        modeled_3d: bool,
    },
    /// Revolved annular groove / undercut (DIN 76 relief groove or DIN 3771 O-Ring groove).
    Groove {
        #[serde(default)]
        face_id: u32,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        face_signature: Option<FaceSignature>,
        plane: PlaneRef,
        #[serde(default)]
        offset_mm: f64,
        width_mm: f64,
        depth_mm: f64,
        #[serde(default)]
        is_internal: bool,
    },
    /// Direct editing: delete selected faces and close surrounding surfaces.
    DeleteFace {
        face_ids: Vec<u32>,
        #[serde(default)]
        face_signatures: Vec<FaceSignature>,
    },
    /// Direct editing: offset a planar or cylindrical face along its outward normal.
    MoveFace {
        face_id: u32,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        face_signature: Option<FaceSignature>,
        offset_mm: f64,
    },
    /// Transparent direct edit of a FeatureWorks-recognized B-Rep hole (`BlindFlat` or `Through`)
    /// anchored to the hole's wall & bottom faces via persistent TNP keys + exact `f64` `FaceSignature`s.
    EditRecognizedHole {
        classification: HoleClassification,
        edit_kind: RecognizedHoleEditKind,
        wall_face_ids: Vec<u32>,
        #[serde(default)]
        bottom_face_ids: Vec<u32>,
        #[serde(default)]
        wall_face_signatures: Vec<FaceSignature>,
        #[serde(default)]
        bottom_face_signatures: Vec<FaceSignature>,
        expected_entry_point_f64: [f64; 3],
        expected_axis_dir_f64: [f64; 3],
        original_diameter_mm: f64,
        original_depth_mm: f64,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        target_diameter_mm: Option<f64>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        target_depth_mm: Option<f64>,
    },
    /// Direct editing: split a face along its intersection with a reference plane.
    SplitFace {
        face_id: u32,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        face_signature: Option<FaceSignature>,
        plane: PlaneRef,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        plane_feature_id: Option<FeatureId>,
    },
    /// Multi-stage B-Rep geometry healing (wireframe repair, small-face cleanup, domain unification).
    DeepHeal,
    /// Parametric DIN 6935 sheet-metal part with 3D bent flanges and laser-cut holes.
    SheetMetal {
        part: crate::sheet_metal::SheetMetalPart,
    },
    /// 3D geometric stroke text engraving or embossing on a plane or planar B-Rep face.
    TextEngrave {
        text: String,
        plane: PlaneRef,
        #[serde(default)]
        plane_feature_id: Option<FeatureId>,
        #[serde(default)]
        face_id: Option<u32>,
        #[serde(default)]
        face_signature: Option<FaceSignature>,
        height_mm: f64,
        depth_mm: f64,
        #[serde(default = "default_text_spacing")]
        spacing_mm: f64,
        #[serde(default)]
        emboss: bool,
    },
    /// Surface modeling: thicken a selected planar or curved B-Rep face into a solid body.
    ThickenSurface {
        face_id: u32,
        #[serde(default)]
        face_signature: Option<FaceSignature>,
        thickness_mm: f64,
        #[serde(default)]
        both_sides: bool,
    },
    /// Surface modeling: fill a 3D boundary loop into a thickened surface patch solid.
    FillPatch {
        #[serde(default)]
        boundary_3d: Vec<[f64; 3]>,
        #[serde(default)]
        boundary_ref: Option<SurfaceProfileRef>,
        thickness_mm: f64,
    },
    /// Surface modeling: stitch/sew B-Rep faces within `tolerance_mm` into a watertight solid (`BRepBuilderAPI_Sewing`).
    SurfaceKnit {
        tolerance_mm: f64,
    },
    /// Surface modeling: developable ruled surface solid/shell between two 3D closed profile loops.
    RuledSurface {
        #[serde(default)]
        loop_a_3d: Vec<[f64; 3]>,
        #[serde(default)]
        loop_b_3d: Vec<[f64; 3]>,
        #[serde(default)]
        profile_a_ref: Option<SurfaceProfileRef>,
        #[serde(default)]
        profile_b_ref: Option<SurfaceProfileRef>,
        #[serde(default)]
        thickness_mm: f64,
    },
    /// Surface modeling: trim current solid with an oriented plane (retains half-space `(p-origin).n >= 0`).
    SurfaceTrim {
        plane_origin_mm: [f64; 3],
        plane_normal: [f64; 3],
    },
    /// Surface modeling: extend a selected B-Rep face outward by `distance_mm` and fuse cleanly.
    SurfaceExtend {
        face_id: u32,
        #[serde(default)]
        face_signature: Option<FaceSignature>,
        distance_mm: f64,
    },
    /// Surface modeling: boundary patch solid with explicit continuity mode (`FreeC0Plate`,
    /// `SupportedG1Tangent`, `SupportedG2Curvature`), optional interior guide points, and
    /// persistent support face (`support_face_id` + `support_face_signature`).
    BoundaryPatchG2 {
        #[serde(default)]
        boundary_3d: Vec<[f64; 3]>,
        #[serde(default)]
        boundary_ref: Option<SurfaceProfileRef>,
        #[serde(default)]
        interior_guides_3d: Vec<[f64; 3]>,
        thickness_mm: f64,
        #[serde(default)]
        support_face_id: Option<u32>,
        #[serde(default)]
        support_face_signature: Option<FaceSignature>,
        #[serde(default)]
        continuity_mode: Option<BoundaryPatchMode>,
    },
    /// Pro Surfacing: smooth guide-curve loft / variable-section sweep morphing `start_loop_3d` into
    /// `end_loop_3d` along a 3D $C^2$ guide rail with optional axial twist.
    GuideLoft {
        #[serde(default)]
        start_loop_3d: Vec<[f64; 3]>,
        #[serde(default)]
        end_loop_3d: Vec<[f64; 3]>,
        #[serde(default)]
        guide_curve_3d: Vec<[f64; 3]>,
        #[serde(default)]
        start_profile_ref: Option<SurfaceProfileRef>,
        #[serde(default)]
        end_profile_ref: Option<SurfaceProfileRef>,
        #[serde(default)]
        guide_ref: Option<SurfaceGuideRef>,
        #[serde(default = "default_guide_loft_sections")]
        num_sections: u32,
        #[serde(default)]
        twist_deg: f64,
    },
    /// Parametric 3D Curve-Driven Pattern replicating the active body evenly along a 3D curve.
    CurveDrivenPattern {
        curve_3d: Vec<[f64; 3]>,
        count: u32,
        #[serde(default = "default_align_tangent")]
        align_tangent: bool,
    },
    /// Structural Weldments: DIN/EN steel profile 3D mitered frame with automatic Saw Cut List.
    WeldmentFrame {
        spec: crate::weldments::WeldmentFrameSpec,
    },
    /// DIN 2605 / EN 10255 3D Pipe Routing with tangent-arc bends and CNC YBC Bend Schedule.
    PipeRouting {
        spec: crate::routing::PipeRouteSpec,
    },
    /// Tree-native Sheet Metal base plate feature (starts an editable bend-by-bend FeatureManager workflow).
    SheetBaseFlange {
        base_width_mm: f64,
        base_depth_mm: f64,
        params: crate::sheet_metal::SheetMetalParams,
    },
    /// Tree-native Sheet Metal individual edge flange bend (independently suppressible & editable in tree).
    SheetEdgeFlange {
        flange: crate::sheet_metal::EdgeFlangeSpec,
    },
    /// Tree-native Sheet Metal live Unfold / Refold state toggle (suppress to refold back to 3D!).
    SheetUnfold {
        unfolded: bool,
    },
}

fn default_guide_loft_sections() -> u32 {
    8
}

fn default_align_tangent() -> bool {
    true
}

impl FeatureKind {
    pub fn kind_label(&self) -> &'static str {
        match self {
            FeatureKind::Sketch { .. } => "Skizze",
            FeatureKind::SketchOnFace { .. } => "Skizze auf Flaeche",
            FeatureKind::Sketch3D { .. } => "3D-Skizze",
            FeatureKind::ExtrudeBoss { .. } => "Linear ausgetragen (Aufsatz)",
            FeatureKind::ExtrudeCut { .. } => "Linear ausgetragen (Schnitt)",
            FeatureKind::HoleWizard { .. } => "Bohrungsassistent",
            FeatureKind::CircularHolePattern { .. } => "Kreisfoermiges Bohrungsmuster",
            FeatureKind::Fillet { .. } => "Verrundung",
            FeatureKind::Chamfer { .. } => "Fase",
            FeatureKind::AsymmetricChamfer { .. } => "Asymmetrische Fase",
            FeatureKind::Shell { .. } => "Wandstaerke",
            FeatureKind::LoftConic { .. } => "Ausformung",
            FeatureKind::RevolveBoss { .. } => "Rotationsaufsatz",
            FeatureKind::MirrorBody { .. } => "Koerper spiegeln",
            FeatureKind::SweepPipe { .. } => "Rohraustragung",
            FeatureKind::Draft { .. } => "Formschraege",
            FeatureKind::LinearPattern { .. } => "Lineares Muster",
            FeatureKind::CircularBodyPattern { .. } => "Kreisfoermiges Muster",
            FeatureKind::RefPlane { .. } => "Bezugsebene",
            FeatureKind::RefAxis { .. } => "Bezugsachse",
            FeatureKind::RefPoint { .. } => "Bezugspunkt",
            FeatureKind::Rib { .. } => "Rippe",
            FeatureKind::MultiSketchLoft { .. } => "Mehrfach-Ausformung",
            FeatureKind::ImportedStep { .. } => "CAD-Import",
            FeatureKind::BooleanCombine { .. } => "Boolesche Kombination",
            FeatureKind::RevolveCut { .. } => "Rotationsschnitt",
            FeatureKind::SweepProfile { .. } => "Profilaustragung",
            FeatureKind::Thread { .. } => "Gewinde",
            FeatureKind::Knurl { .. } => "Raendelung",
            FeatureKind::Groove { .. } => "Einstich",
            FeatureKind::DeleteFace { .. } => "Flaeche loeschen",
            FeatureKind::MoveFace { .. } => "Flaeche verschieben",
            FeatureKind::EditRecognizedHole { .. } => "Bohrung bearbeiten (FeatureWorks)",
            FeatureKind::SplitFace { .. } => "Flaeche teilen",
            FeatureKind::DeepHeal => "Geometrie heilen",
            FeatureKind::SheetMetal { .. } => "Blech",
            FeatureKind::TextEngrave { .. } => "3D-Gravur",
            FeatureKind::ThickenSurface { .. } => "Flaeche aufdicken",
            FeatureKind::FillPatch { .. } => "Flaeche fuellen",
            FeatureKind::SurfaceKnit { .. } => "Flaechen zusammenfuegen (Knit)",
            FeatureKind::RuledSurface { .. } => "Regelflaeche (Ruled)",
            FeatureKind::SurfaceTrim { .. } => "Flaeche trimmen (Trim)",
            FeatureKind::SurfaceExtend { .. } => "Flaeche verlaengern (Extend)",
            FeatureKind::BoundaryPatchG2 { .. } => "G2-Grenzflicken (Boundary Patch)",
            FeatureKind::GuideLoft { .. } => "Leitkurven-Loft (Guide Loft)",
            FeatureKind::CurveDrivenPattern { .. } => "Kurvenmuster (Curve Pattern)",
            FeatureKind::WeldmentFrame { .. } => "Schweisskonstruktion (Stahlprofil)",
            FeatureKind::PipeRouting { .. } => "Rohrleitung (DIN 2605 Routing)",
            FeatureKind::SheetBaseFlange { .. } => "Blech-Basisflansch",
            FeatureKind::SheetEdgeFlange { .. } => "Blech-Kantenlasche",
            FeatureKind::SheetUnfold { .. } => "Blech Abwickeln/Falten",
        }
    }

    /// Returns the explicit `(face_ids, edge_ids)` topological reference IDs stored on this feature.
    /// Used by Desktop UI & MCP editors to detect when the user changed a face/edge selection and
    /// invalidate stale TNP bindings so edits never snap back to old TNP targets.
    pub fn explicit_topo_ref_ids(&self) -> (Vec<u32>, Vec<u32>) {
        match self {
            FeatureKind::Fillet { edge_ids, .. }
            | FeatureKind::Chamfer { edge_ids, .. }
            | FeatureKind::AsymmetricChamfer { edge_ids, .. } => (Vec::new(), edge_ids.clone()),
            FeatureKind::Shell {
                remove_face_ids, ..
            } => (remove_face_ids.clone(), Vec::new()),
            FeatureKind::DeleteFace { face_ids, .. } => (face_ids.clone(), Vec::new()),
            FeatureKind::EditRecognizedHole {
                wall_face_ids,
                bottom_face_ids,
                ..
            } => {
                let mut all = Vec::with_capacity(wall_face_ids.len() + bottom_face_ids.len());
                all.extend(wall_face_ids.iter().copied());
                all.extend(bottom_face_ids.iter().copied());
                (all, Vec::new())
            }
            FeatureKind::SketchOnFace { face_id, .. }
            | FeatureKind::MoveFace { face_id, .. }
            | FeatureKind::SplitFace { face_id, .. }
            | FeatureKind::ThickenSurface { face_id, .. }
            | FeatureKind::SurfaceExtend { face_id, .. }
            | FeatureKind::Thread { face_id, .. }
            | FeatureKind::Knurl { face_id, .. }
            | FeatureKind::Groove { face_id, .. } => (vec![*face_id], Vec::new()),
            FeatureKind::TextEngrave { face_id, .. } => {
                (face_id.iter().copied().collect(), Vec::new())
            }
            FeatureKind::FillPatch { boundary_ref, .. } => {
                let (mut f, mut e) = (Vec::new(), Vec::new());
                if let Some(r) = boundary_ref {
                    r.collect_topo_ids(&mut f, &mut e);
                }
                (f, e)
            }
            FeatureKind::RuledSurface {
                profile_a_ref,
                profile_b_ref,
                ..
            } => {
                let (mut f, mut e) = (Vec::new(), Vec::new());
                if let Some(r) = profile_a_ref {
                    r.collect_topo_ids(&mut f, &mut e);
                }
                if let Some(r) = profile_b_ref {
                    r.collect_topo_ids(&mut f, &mut e);
                }
                (f, e)
            }
            FeatureKind::BoundaryPatchG2 {
                support_face_id,
                boundary_ref,
                ..
            } => {
                let (mut f, mut e) = (Vec::new(), Vec::new());
                if let Some(sfid) = *support_face_id {
                    if sfid > 0 {
                        f.push(sfid);
                    }
                }
                if let Some(r) = boundary_ref {
                    r.collect_topo_ids(&mut f, &mut e);
                }
                (f, e)
            }
            FeatureKind::GuideLoft {
                start_profile_ref,
                end_profile_ref,
                guide_ref,
                ..
            } => {
                let (mut f, mut e) = (Vec::new(), Vec::new());
                if let Some(r) = start_profile_ref {
                    r.collect_topo_ids(&mut f, &mut e);
                }
                if let Some(r) = end_profile_ref {
                    r.collect_topo_ids(&mut f, &mut e);
                }
                if let Some(g) = guide_ref {
                    g.collect_topo_ids(&mut e);
                }
                (f, e)
            }
            FeatureKind::RefPlane {
                definition: Some(def),
                ..
            } => match def {
                RefPlaneDef::ParallelToFace { face_id, .. }
                | RefPlaneDef::TangentToCylinder { face_id, .. } => (vec![*face_id], Vec::new()),
                RefPlaneDef::MidplaneBetweenFaces {
                    face1_id, face2_id, ..
                } => (vec![*face1_id, *face2_id], Vec::new()),
                _ => (Vec::new(), Vec::new()),
            },
            _ => (Vec::new(), Vec::new()),
        }
    }
}

/// Imports a 3D CAD solid from STEP (`.step`/`.stp`), IGES (`.iges`/`.igs`), native OpenCASCADE
/// BREP (`.brep`/`.brp`), or watertight STL (`.stl`) by automatic file-extension dispatch,
/// returning structured STEP solid-vs-supplemental-surface classification metadata AND any
/// separated supplemental surface B-Rep geometry (such as NIST FTC-07 `'Fill.1'` shells).
pub fn import_cad_file_classified_with_supplemental(
    path: &Path,
) -> Result<
    (
        BrepSolid,
        Option<hainbuch_kernel::StepImportClassification>,
        Option<BrepSolid>,
    ),
    KernelError,
> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "step" | "stp" | "" => {
            let out = BrepSolid::import_step_classified_with_supplemental(path)?;
            Ok((
                out.primary_solid,
                Some(out.classification),
                out.supplemental_shape,
            ))
        }
        "iges" | "igs" => Ok((BrepSolid::import_iges(path)?, None, None)),
        "brep" | "brp" => Ok((BrepSolid::import_brep(path)?, None, None)),
        "stl" => Ok((BrepSolid::import_stl(path)?, None, None)),
        other => Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: format!(
                "Nicht unterstuetztes CAD-Importformat '.{other}' (unterstuetzt: .step, .stp, .iges, .igs, .brep, .brp, .stl)"
            ),
        }),
    }
}

/// Imports a 3D CAD solid from STEP (`.step`/`.stp`), IGES (`.iges`/`.igs`), native OpenCASCADE
/// BREP (`.brep`/`.brp`), or watertight STL (`.stl`) by automatic file-extension dispatch,
/// returning structured STEP solid-vs-supplemental-surface classification metadata when importing STEP.
pub fn import_cad_file_classified(
    path: &Path,
) -> Result<(BrepSolid, Option<hainbuch_kernel::StepImportClassification>), KernelError> {
    import_cad_file_classified_with_supplemental(path).map(|(solid, cls, _)| (solid, cls))
}

/// Imports a 3D CAD solid from STEP (`.step`/`.stp`), IGES (`.iges`/`.igs`), native OpenCASCADE
/// BREP (`.brep`/`.brp`), or watertight STL (`.stl`) by automatic file-extension dispatch.
pub fn import_cad_file(path: &Path) -> Result<BrepSolid, KernelError> {
    import_cad_file_classified(path).map(|(solid, _)| solid)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BooleanOp {
    Fuse,
    Cut,
    Common,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PartConfiguration {
    pub name: String,
    #[serde(default)]
    pub suppressed_features: Vec<FeatureId>,
    #[serde(default, skip_serializing_if = "HashMap::is_empty")]
    pub parameter_overrides: HashMap<String, String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material_override: Option<MaterialKind>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FeatureNode {
    pub id: FeatureId,
    pub name: String,
    pub suppressed: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub folder: Option<String>,
    pub kind: FeatureKind,
}

impl FeatureNode {
    pub fn icon(&self) -> &'static str {
        match &self.kind {
            FeatureKind::Sketch { .. } => "[S]",
            FeatureKind::SketchOnFace { .. } => "[SF]",
            FeatureKind::Sketch3D { .. } => "[3D]",
            FeatureKind::ExtrudeBoss { .. } => "[+]",
            FeatureKind::ExtrudeCut { .. } => "[-]",
            FeatureKind::HoleWizard { .. } => "[O]",
            FeatureKind::CircularHolePattern { .. } => "[*]",
            FeatureKind::Fillet { .. } => "[R]",
            FeatureKind::Chamfer { .. } => "[C]",
            FeatureKind::AsymmetricChamfer { .. } => "[C2]",
            FeatureKind::Shell { .. } => "[SH]",
            FeatureKind::LoftConic { .. } => "[LF]",
            FeatureKind::RevolveBoss { .. } => "[RV]",
            FeatureKind::MirrorBody { .. } => "[MR]",
            FeatureKind::SweepPipe { .. } => "[SW]",
            FeatureKind::Draft { .. } => "[DR]",
            FeatureKind::LinearPattern { .. } => "[LP]",
            FeatureKind::CircularBodyPattern { .. } => "[CP]",
            FeatureKind::RefPlane { .. } => "[PL]",
            FeatureKind::RefAxis { .. } => "[AX]",
            FeatureKind::RefPoint { .. } => "[PT]",
            FeatureKind::Rib { .. } => "[RB]",
            FeatureKind::MultiSketchLoft { .. } => "[ML]",
            FeatureKind::ImportedStep { .. } => "[ST]",
            FeatureKind::BooleanCombine { .. } => "[BL]",
            FeatureKind::RevolveCut { .. } => "[RC]",
            FeatureKind::SweepProfile { .. } => "[SP]",
            FeatureKind::Thread { .. } => "[TH]",
            FeatureKind::Knurl { .. } => "[KN]",
            FeatureKind::Groove { .. } => "[GR]",
            FeatureKind::DeleteFace { .. } => "[DF]",
            FeatureKind::MoveFace { .. } => "[MF]",
            FeatureKind::EditRecognizedHole { .. } => "[EH]",
            FeatureKind::SplitFace { .. } => "[TL]",
            FeatureKind::DeepHeal => "[HL]",
            FeatureKind::SheetMetal { .. } => "[BL]",
            FeatureKind::TextEngrave { .. } => "[TX]",
            FeatureKind::ThickenSurface { .. } => "[TH]",
            FeatureKind::FillPatch { .. } => "[FP]",
            FeatureKind::SurfaceKnit { .. } => "[KN]",
            FeatureKind::RuledSurface { .. } => "[RL]",
            FeatureKind::SurfaceTrim { .. } => "[TR]",
            FeatureKind::SurfaceExtend { .. } => "[EX]",
            FeatureKind::BoundaryPatchG2 { .. } => "[G2]",
            FeatureKind::GuideLoft { .. } => "[GL]",
            FeatureKind::CurveDrivenPattern { .. } => "[CP]",
            FeatureKind::WeldmentFrame { .. } => "[WM]",
            FeatureKind::PipeRouting { .. } => "[PR]",
            FeatureKind::SheetBaseFlange { .. } => "[BF]",
            FeatureKind::SheetEdgeFlange { .. } => "[EF]",
            FeatureKind::SheetUnfold { .. } => "[UF]",
        }
    }
}

fn is_false(b: &bool) -> bool {
    !*b
}

/// Neutral / interchange CAD file format tracked in [`GeometrySourceProvenance`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum NeutralCadFormat {
    Step,
    StepAp242,
    Iges,
    Stl,
    Brep,
}

impl NeutralCadFormat {
    pub fn from_path(path: &Path) -> Option<Self> {
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .map(|e| e.trim().to_ascii_lowercase())?;
        match ext.as_str() {
            "step" | "stp" => Some(Self::Step),
            "iges" | "igs" => Some(Self::Iges),
            "stl" => Some(Self::Stl),
            "brep" | "brp" => Some(Self::Brep),
            _ => None,
        }
    }

    pub const fn label(self) -> &'static str {
        match self {
            Self::Step => "STEP (ISO 10303-214)",
            Self::StepAp242 => "STEP AP242 (ISO 10303-242)",
            Self::Iges => "IGES 5.3",
            Self::Stl => "STL (Faceted Triangle Mesh)",
            Self::Brep => "OpenCASCADE BREP",
        }
    }
}

/// Authoritative provenance status of [`PartDocument::material`].
///
/// Backward-compatibility: legacy native `.hcad` / `.hcproj` files deserialize via
/// `#[serde(default)]` as [`Self::NativeDocumentAuthoritative`].
/// Neutral CAD imports (`STEP`/`IGES`/`STL`/`BREP`) without verified semantic material MUST use
/// [`Self::UnassignedUnknown`] — NEVER silently defaulting to Steel!
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MaterialAssignmentStatus {
    /// Material authored natively in a Hainbuch `.hcad` / `.hcproj` document.
    #[default]
    NativeDocumentAuthoritative,
    /// Material explicitly assigned or confirmed by the user after import or edit.
    ExplicitUserAssigned,
    /// Material parsed and verified directly from standard ISO 10303-214 / AP242 Part-21 entities
    /// (`MATERIAL_DESIGNATION`, `MASS_DENSITY_MEASURE`, etc.) inside the imported STEP file.
    ImportedStepSemanticVerified,
    /// Material restored from a cryptographically (`step_sha256`) and geometrically
    /// (`volume_mm3` + `face_count`) verified `.pmi.json` sidecar bound to the exact STEP file.
    ImportedSidecarVerified,
    /// Imported neutral CAD file had NO verified material; `PartDocument::material` MUST NOT be
    /// trusted for mass, inertia, balancing, FEM, or engineering release verification.
    UnassignedUnknown,
}

impl MaterialAssignmentStatus {
    pub const fn is_verified(self) -> bool {
        !matches!(self, Self::UnassignedUnknown)
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Self::NativeDocumentAuthoritative => "native_document_authoritative",
            Self::ExplicitUserAssigned => "explicit_user_assigned",
            Self::ImportedStepSemanticVerified => "imported_step_semantic_verified",
            Self::ImportedSidecarVerified => "imported_sidecar_verified",
            Self::UnassignedUnknown => "unassigned_unknown",
        }
    }
}

/// Cryptographic and geometric binding snapshot for an additional external linked CAD source.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LinkedCadSourceBinding {
    pub feature_id: FeatureId,
    pub source_path: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_sha256: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sidecar_path: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sidecar_sha256: Option<String>,
    #[serde(default, skip_serializing_if = "is_false")]
    pub sidecar_present: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_volume_mm3: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub expected_face_count: Option<u32>,
}

/// Authoritative live audit status for an external linked CAD feature (`FeatureKind::ImportedStep`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LinkedCadSourceStatus {
    /// Live file SHA-256, sidecar presence/SHA-256, sidecar integrity, and geometry match the
    /// recorded cryptographic binding with zero drift.
    VerifiedUnchanged,
    /// External linked CAD file bytes changed (live SHA-256 differs from recorded binding).
    SourceContentChanged,
    /// External linked CAD file is missing, unreadable, or a rejected symlink / non-regular file.
    SourceMissingOrUnreadable,
    /// Companion `.pmi.json` sidecar was added, removed, modified, or failed integrity checks.
    SidecarChangedOrTampered,
    /// Rebuilt linked source geometry (`volume_mm3` or `face_count`) drifted from the binding.
    GeometryChanged,
    /// Linked external CAD feature lacks a recorded cryptographic binding (e.g. legacy `.hcad`
    /// without `linked_source_sha256`) or carries prior unconfirmed drift.
    UnboundOrUnconfirmedDrift,
}

/// Per-feature live audit breakdown for an external linked CAD source (`FeatureKind::ImportedStep`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LinkedCadSourceAuditEntry {
    pub feature_id: FeatureId,
    pub feature_name: String,
    pub source_path: String,
    pub status: LinkedCadSourceStatus,
    pub drift_detected: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recorded_source_sha256: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub live_source_sha256: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sidecar_path: Option<String>,
    #[serde(default)]
    pub recorded_sidecar_present: bool,
    #[serde(default)]
    pub live_sidecar_present: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recorded_sidecar_sha256: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub live_sidecar_sha256: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sidecar_rejection_reason: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recorded_volume_mm3: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub live_volume_mm3: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub recorded_face_count: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub live_face_count: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detected_live_material: Option<MaterialKind>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detected_live_material_status: Option<MaterialAssignmentStatus>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detected_live_step_material_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detected_live_step_density_g_cm3: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub reasons: Vec<String>,
}

/// Complete live provenance audit report for all external linked CAD sources in a [`PartDocument`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LinkedCadSourceAuditReport {
    /// `true` iff the document has at least one active external linked CAD feature.
    pub has_linked_sources: bool,
    /// `true` iff ANY external linked CAD source drifted, went missing, had a changed/tampered
    /// sidecar, changed geometry, or lacked a confirmed cryptographic binding.
    pub drift_detected: bool,
    /// Effective fail-closed material status accounting for live linked-source drift
    /// (`UnassignedUnknown` whenever `drift_detected`, otherwise `doc.material_status`).
    pub effective_material_status: MaterialAssignmentStatus,
    /// Effective verified material gate (`false` whenever `drift_detected` OR `UnassignedUnknown`).
    pub effective_material_verified: bool,
    /// Human-readable drift diagnostic summary (`None` when clean).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub drift_reason: Option<String>,
    /// Live SHA-256 hex digest observed on disk for the primary linked CAD source (if readable).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detected_live_source_sha256: Option<String>,
    /// Live verified material parsed from the primary linked STEP / sidecar (if any),
    /// surfaced for explicit user re-confirmation without silent auto-promotion.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detected_live_material: Option<MaterialKind>,
    /// Per-feature live audit breakdown.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub entries: Vec<LinkedCadSourceAuditEntry>,
}

/// Detailed provenance audit record for [`PartDocument::material`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MaterialProvenanceRecord {
    #[serde(default)]
    pub status: MaterialAssignmentStatus,
    #[serde(default)]
    pub source_detail: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_material_name: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_density_g_cm3: Option<f64>,
    #[serde(default)]
    pub sidecar_verified: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sidecar_rejection_reason: Option<String>,
    /// External linked CAD source path bound to this material provenance (if any).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linked_source_path: Option<String>,
    /// Cryptographic SHA-256 hex digest of the linked external CAD file bytes bound to this record.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linked_source_sha256: Option<String>,
    /// Companion `.pmi.json` sidecar path for the linked external CAD file (if applicable).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linked_sidecar_path: Option<String>,
    /// Cryptographic SHA-256 hex digest of the companion `.pmi.json` sidecar bytes (when present).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linked_sidecar_sha256: Option<String>,
    /// Whether a companion `.pmi.json` sidecar file existed when this provenance binding was captured.
    #[serde(default, skip_serializing_if = "is_false")]
    pub linked_sidecar_present: bool,
    /// Expected primary solid volume (`mm³`) of the linked CAD source when bound.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linked_expected_volume_mm3: Option<f64>,
    /// Expected primary solid face count of the linked CAD source when bound.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linked_expected_face_count: Option<u32>,
    /// `true` whenever a linked external CAD source or its sidecar drifted, went missing, was
    /// tampered with, changed geometry, or lacked a confirmed cryptographic source binding.
    #[serde(default, skip_serializing_if = "is_false")]
    pub source_drift_detected: bool,
    /// Exact human-readable diagnostic describing the detected linked-source drift.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_drift_reason: Option<String>,
    /// Live SHA-256 hex digest observed on disk for the linked external CAD source during audit.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detected_live_source_sha256: Option<String>,
    /// Verified material parsed from the live linked STEP file (or valid sidecar) when drift was
    /// observed, surfaced transparently WITHOUT silently auto-promoting it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detected_live_material: Option<MaterialKind>,
    /// Cryptographic bindings for any additional active linked CAD features beyond the primary one.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub additional_linked_sources: Vec<LinkedCadSourceBinding>,
}

impl Default for MaterialProvenanceRecord {
    fn default() -> Self {
        Self {
            status: MaterialAssignmentStatus::NativeDocumentAuthoritative,
            source_detail: "Native Hainbuch .hcad document material".into(),
            step_material_name: None,
            step_density_g_cm3: None,
            sidecar_verified: false,
            sidecar_rejection_reason: None,
            linked_source_path: None,
            linked_source_sha256: None,
            linked_sidecar_path: None,
            linked_sidecar_sha256: None,
            linked_sidecar_present: false,
            linked_expected_volume_mm3: None,
            linked_expected_face_count: None,
            source_drift_detected: false,
            source_drift_reason: None,
            detected_live_source_sha256: None,
            detected_live_material: None,
            additional_linked_sources: Vec::new(),
        }
    }
}

/// Honest geometry source provenance separating native parametric B-Rep models from imported
/// neutral B-Rep files (STEP/IGES/BREP) and faceted triangle meshes (STL).
#[derive(Debug, Clone, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum GeometrySourceProvenance {
    /// Native parametric Hainbuch feature tree with exact analytic B-Rep history.
    #[default]
    NativeParametricBRep,
    /// Imported neutral B-Rep (STEP, IGES, BREP): carries B-Rep geometry only, NO native
    /// parametric feature history.
    ImportedNeutralBRep {
        format: NeutralCadFormat,
        original_path: String,
        #[serde(default)]
        has_native_feature_history: bool,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        format_limitations: Vec<String>,
    },
    /// Imported faceted triangle mesh (STL): approximate tessellation, NOT an analytic B-Rep,
    /// NO native feature history, and blocked from analytic FeatureWorks recognition.
    ImportedFacetedMesh {
        format: NeutralCadFormat,
        original_path: String,
        triangle_face_count: usize,
        #[serde(default)]
        has_native_feature_history: bool,
        #[serde(default = "default_true")]
        is_faceted_mesh: bool,
        #[serde(default, skip_serializing_if = "Vec::is_empty")]
        format_limitations: Vec<String>,
    },
}

impl GeometrySourceProvenance {
    pub const fn is_faceted_mesh(&self) -> bool {
        matches!(self, Self::ImportedFacetedMesh { .. })
    }

    pub const fn has_native_feature_history(&self) -> bool {
        match self {
            Self::NativeParametricBRep => true,
            Self::ImportedNeutralBRep {
                has_native_feature_history,
                ..
            }
            | Self::ImportedFacetedMesh {
                has_native_feature_history,
                ..
            } => *has_native_feature_history,
        }
    }

    pub const fn neutral_format(&self) -> Option<NeutralCadFormat> {
        match self {
            Self::NativeParametricBRep => None,
            Self::ImportedNeutralBRep { format, .. } | Self::ImportedFacetedMesh { format, .. } => {
                Some(*format)
            }
        }
    }
}

/// Structured result of [`export_step_with_semantic_material`].
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StepExportMaterialReport {
    pub path: String,
    pub step_sha256: String,
    pub caxif_gvp_injected: bool,
    pub semantic_material_injected: bool,
    pub material_status: MaterialAssignmentStatus,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exported_material: Option<MaterialKind>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exported_density_g_cm3: Option<f64>,
}

fn is_native_material_status(s: &MaterialAssignmentStatus) -> bool {
    *s == MaterialAssignmentStatus::NativeDocumentAuthoritative
}

fn is_native_geometry_provenance(g: &GeometrySourceProvenance) -> bool {
    *g == GeometrySourceProvenance::NativeParametricBRep
}

fn ensure_export_target_not_symlink(path: &Path) -> Result<(), String> {
    if let Ok(meta) = std::fs::symlink_metadata(path) {
        if meta.file_type().is_symlink() {
            return Err(format!(
                "Export abgelehnt: Zielpfad '{}' ist ein Symlink.",
                path.display()
            ));
        }
    }
    Ok(())
}

/// Exports a STEP AP214 file with CAx-IF Geometric Validation Properties AND standard ISO 10303-214
/// semantic material entities (`MATERIAL_DESIGNATION`, `PROPERTY_DEFINITION`,
/// `MASS_DENSITY_MEASURE` in SI `kg/m³`) whenever `doc.has_verified_material()`.
///
/// - Strictly validates the target file extension (`.step` / `.stp`) BEFORE touching disk.
/// - When `doc.material_status == MaterialAssignmentStatus::UnassignedUnknown`, exports clean
///   geometry + CAx-IF GVP WITHOUT fabricating fake Steel material entities!
pub fn export_step_with_semantic_material(
    doc: &PartDocument,
    solid: &BrepSolid,
    path: &Path,
) -> Result<StepExportMaterialReport, String> {
    crate::step_validation::validate_export_format_extension("step", path)?;
    ensure_export_target_not_symlink(path)?;
    solid
        .export_step(path)
        .map_err(|e| format!("STEP-Export fehlgeschlagen: {e}"))?;

    let mut step_txt = std::fs::read_to_string(path)
        .map_err(|e| format!("Exportierte STEP-Datei konnte nicht gelesen werden: {e}"))?;
    let mp = solid.mass_properties();
    let mut caxif_gvp_injected = false;
    if let Ok(with_gvp) = crate::step_validation::inject_step_validation_properties(
        &step_txt,
        mp.volume_mm3,
        mp.surface_area_mm2,
        mp.center_of_mass,
    ) {
        step_txt = with_gvp;
        caxif_gvp_injected = true;
    }

    let mut semantic_material_injected = false;
    let mut exported_material = None;
    let mut exported_density_g_cm3 = None;
    if doc.has_verified_material() {
        step_txt = crate::step_validation::inject_step_semantic_material(&step_txt, doc.material)?;
        semantic_material_injected = true;
        exported_material = Some(doc.material);
        exported_density_g_cm3 = Some(doc.material.density_g_cm3());
    }

    ensure_export_target_not_symlink(path)?;
    std::fs::write(path, step_txt.as_bytes()).map_err(|e| {
        format!("STEP-Datei konnte nach Anreicherung nicht geschrieben werden: {e}")
    })?;
    let step_sha256 = crate::drawing::sha256_hex(step_txt.as_bytes());
    Ok(StepExportMaterialReport {
        path: path.display().to_string(),
        step_sha256,
        caxif_gvp_injected,
        semantic_material_injected,
        material_status: doc.material_status,
        exported_material,
        exported_density_g_cm3,
    })
}

/// Explicit structured interchange loss report documenting what a neutral CAD format
/// (especially IGES 5.3, STL, BREP, OBJ, glTF, or STEP) cannot preserve during export or import.
///
/// Surfaces exact feature collapse (`N -> 1` imported solid), dropped sketches, parametric holes,
/// threads, PMI annotations, analytic surface classification, and material provenance instead of
/// returning a silent lossless OK.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct NeutralInterchangeLossReport {
    pub format: String,
    pub direction: String,
    pub lossy_neutral_format: bool,
    pub preserves_parametric_features: bool,
    pub preserves_analytic_surfaces: bool,
    pub preserves_threads_and_pmi: bool,
    pub preserves_material: bool,
    pub original_feature_count: usize,
    pub resulting_feature_count: usize,
    pub dropped_parametric_features: usize,
    pub dropped_sketches_count: usize,
    pub dropped_hole_features_count: usize,
    pub dropped_thread_features_count: usize,
    pub dropped_pmi_count: usize,
    pub lost_capabilities: Vec<String>,
    pub warnings: Vec<String>,
    pub summary_de: String,
}

/// Evaluates honest interchange fidelity and metadata/feature loss when exporting `doc`
/// to a neutral CAD format (`IGES`, `STEP`, `STL`, `BREP`, `OBJ`, `glTF`).
pub fn assess_neutral_export_loss(
    doc: &PartDocument,
    format: crate::step_validation::CanonicalExportFormat,
) -> NeutralInterchangeLossReport {
    let active_features: Vec<&FeatureNode> =
        doc.features.iter().filter(|f| !f.suppressed).collect();
    let original_feature_count = active_features.len();
    let resulting_feature_count = usize::from(original_feature_count > 0);
    let dropped_parametric_features =
        original_feature_count.saturating_sub(resulting_feature_count);
    let dropped_sketches_count = active_features
        .iter()
        .filter(|f| {
            matches!(
                f.kind,
                FeatureKind::Sketch { .. } | FeatureKind::Sketch3D { .. }
            )
        })
        .count();
    let dropped_hole_features_count = active_features
        .iter()
        .filter(|f| {
            matches!(
                f.kind,
                FeatureKind::HoleWizard { .. }
                    | FeatureKind::CircularHolePattern { .. }
                    | FeatureKind::ExtrudeCut { .. }
            )
        })
        .count();
    let dropped_thread_features_count = active_features
        .iter()
        .filter(|f| {
            matches!(f.kind, FeatureKind::Thread { .. })
                || matches!(
                    &f.kind,
                    FeatureKind::HoleWizard {
                        thread_designation: Some(_),
                        ..
                    }
                )
                || (matches!(f.kind, FeatureKind::CircularHolePattern { .. })
                    && doc
                        .pattern_threads
                        .get(&f.id)
                        .is_some_and(|spec| !spec.designation.trim().is_empty()))
        })
        .count();
    let dropped_pmi_count = doc.pmi_gdt.len() + doc.pmi_datums.len() + doc.pmi_dimensions.len();

    let (
        fmt_label,
        lossy,
        preserves_analytic,
        preserves_threads_pmi,
        preserves_material,
        lost_caps,
        mut warnings,
    ) = match format {
        crate::step_validation::CanonicalExportFormat::Iges => (
            "IGES 5.3",
            true,
            false,
            false,
            false,
            vec![
                "parametric_feature_tree".into(),
                "sketches_and_parameters".into(),
                "parametric_holes_and_threads".into(),
                "analytic_cylinder_cone_torus_surfaces".into(),
                "pmi_gdt_and_datums".into(),
                "engineering_material_and_density".into(),
            ],
            vec![
                format!(
                    "IGES 5.3 ist ein verlustbehaftetes Geometrie-Austauschformat: Parametrischer Feature-Baum kollabiert beim Reimport ({original_feature_count} -> {resulting_feature_count} importierter Festkoerper; {dropped_parametric_features} parametrische Features gehen verloren)."
                ),
                format!(
                    "IGES speichert KEINE Skizzen ({dropped_sketches_count}), KEINE parametrischen Bohrungen/Gewinde ({dropped_hole_features_count} Bohrungs-/Schnitt-Features, {dropped_thread_features_count} Gewinde), KEINE PMI/GD&T ({dropped_pmi_count}) und KEINEN Werkstoff."
                ),
                "OCCT-IGES-Export wandelt analytische Zylinder/Kegel/Tori in getrimmte Rotationsflaechen (Type 144/120) um — automatische FeatureWorks-Bohrungs-/Gewindeerkennung nach Reimport ist dadurch eingeschraenkt bzw. verloren.".into(),
            ],
        ),
        crate::step_validation::CanonicalExportFormat::Stl
        | crate::step_validation::CanonicalExportFormat::Obj
        | crate::step_validation::CanonicalExportFormat::Gltf => (
            format.as_str(),
            true,
            false,
            false,
            false,
            vec![
                "parametric_feature_tree".into(),
                "exact_brep_analytic_surfaces".into(),
                "parametric_holes_and_threads".into(),
                "pmi_gdt_and_datums".into(),
                "engineering_material_and_density".into(),
            ],
            vec![format!(
                "{} ist ein facettiertes Dreiecksnetz-Format: Parametrischer Feature-Baum ({original_feature_count} -> {resulting_feature_count}), exakte B-Rep-Analytik, Bohrungen/Gewinde, PMI ({dropped_pmi_count}) und Werkstoff gehen verloren.",
                format.as_str().to_ascii_uppercase()
            )],
        ),
        crate::step_validation::CanonicalExportFormat::Brep => (
            "OCCT BREP",
            true,
            true,
            false,
            false,
            vec![
                "parametric_feature_tree".into(),
                "sketches_and_parameters".into(),
                "pmi_gdt_and_datums".into(),
                "engineering_material_and_density".into(),
            ],
            vec![format!(
                "BREP speichert exakte B-Rep-Geometrie, aber keinen parametrischen Feature-Baum ({original_feature_count} -> {resulting_feature_count}), keine PMI ({dropped_pmi_count}) und keinen Werkstoff."
            )],
        ),
        crate::step_validation::CanonicalExportFormat::Step
        | crate::step_validation::CanonicalExportFormat::StepAp242 => {
            let ap242 = format == crate::step_validation::CanonicalExportFormat::StepAp242;
            let mut lost = vec![
                "parametric_feature_tree".into(),
                "sketches_and_parameters".into(),
            ];
            if !ap242 {
                lost.push("pmi_gdt_and_datums".into());
            }
            let warns = if original_feature_count > 1 {
                vec![format!(
                    "STEP ist ein neutrales B-Rep-Format: Analytische Flaechen und Werkstoff bleiben erhalten, der parametrische Feature-Baum kollabiert beim Reimport ({original_feature_count} -> {resulting_feature_count})."
                )]
            } else {
                Vec::new()
            };
            (
                if ap242 { "STEP AP242" } else { "STEP AP214" },
                original_feature_count > 1 || (!ap242 && dropped_pmi_count > 0),
                true,
                ap242,
                doc.has_verified_material(),
                lost,
                warns,
            )
        }
        other => (
            other.as_str(),
            true,
            false,
            false,
            false,
            vec!["parametric_feature_tree".into()],
            vec![format!(
                "Exportformat '{}' erhaelt keinen parametrischen Feature-Baum ({original_feature_count} -> {resulting_feature_count}).",
                other.as_str()
            )],
        ),
    };

    if format == crate::step_validation::CanonicalExportFormat::Iges && doc.has_verified_material()
    {
        warnings.push(format!(
            "Verifizierter Werkstoff '{}' geht beim IGES-Export verloren (Reimport startet fail-closed als UnassignedUnknown).",
            doc.material_display_name()
        ));
    }
    let summary_de = if warnings.is_empty() {
        format!("{fmt_label}-Export abgeschlossen.")
    } else {
        warnings[0].clone()
    };

    NeutralInterchangeLossReport {
        format: fmt_label.to_string(),
        direction: "export".into(),
        lossy_neutral_format: lossy,
        preserves_parametric_features: false,
        preserves_analytic_surfaces: preserves_analytic,
        preserves_threads_and_pmi: preserves_threads_pmi,
        preserves_material,
        original_feature_count,
        resulting_feature_count,
        dropped_parametric_features,
        dropped_sketches_count,
        dropped_hole_features_count,
        dropped_thread_features_count,
        dropped_pmi_count,
        lost_capabilities: lost_caps,
        warnings,
        summary_de,
    }
}

/// Evaluates honest interchange loss on an imported neutral CAD document (e.g. `.iges`/`.igs`,
/// `.stl`, `.step`/`.stp`, `.brep`).
pub fn assess_neutral_import_loss(
    doc: &PartDocument,
    path: &Path,
    build: Option<&RebuildOutput>,
) -> NeutralInterchangeLossReport {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .unwrap_or_default();
    let resulting_feature_count = doc.features.len();
    let analytic_cyl_count = build.map_or(0, |b| {
        b.mesh
            .faces
            .iter()
            .filter(|f| f.is_cylindrical && f.is_internal)
            .count()
    });
    match ext.as_str() {
        "iges" | "igs" => {
            let mut warnings: Vec<String> = vec![
                "IGES 5.3 Import (verlustbehaftetes Neutralformat): Keine parametrische Feature-Historie (1 importierter Festkoerper), keine Skizzen, keine parametrischen Bohrungen/Gewinde, keine PMI/GD&T und kein verifizierter Werkstoff (UnassignedUnknown).".into(),
                "OCCT IGES Type 144/120 wandelt analytische Zylinder/Kegel/Tori in getrimmte Rotationsflaechen um — Bohrungen und Gewinde koennen dadurch in FeatureWorks nicht mehr als analytische Zylinder erkannt werden.".into(),
            ];
            if build.is_some() && analytic_cyl_count == 0 {
                warnings.push(
                    "Hinweis: 0 analytische Innenzylinder-Flaechen im importierten IGES-Koerper gefunden (typische Folge der IGES-Type-120-Herabstufung).".into(),
                );
            }
            let summary_de = warnings[0].clone();
            NeutralInterchangeLossReport {
                format: "IGES 5.3".into(),
                direction: "import".into(),
                lossy_neutral_format: true,
                preserves_parametric_features: false,
                preserves_analytic_surfaces: false,
                preserves_threads_and_pmi: false,
                preserves_material: doc.has_verified_material(),
                original_feature_count: resulting_feature_count,
                resulting_feature_count,
                dropped_parametric_features: 0,
                dropped_sketches_count: 0,
                dropped_hole_features_count: 0,
                dropped_thread_features_count: 0,
                dropped_pmi_count: 0,
                lost_capabilities: vec![
                    "parametric_feature_tree".into(),
                    "sketches_and_parameters".into(),
                    "parametric_holes_and_threads".into(),
                    "analytic_cylinder_cone_torus_surfaces".into(),
                    "pmi_gdt_and_datums".into(),
                    "engineering_material_and_density".into(),
                ],
                warnings,
                summary_de,
            }
        }
        "stl" => {
            let w = "STL Import (verlustbehaftetes Dreiecksnetz): Keine parametrische Historie, keine analytischen B-Rep-Flaechen, keine Bohrungen/Gewinde/PMI und kein Werkstoff.".to_string();
            NeutralInterchangeLossReport {
                format: "STL".into(),
                direction: "import".into(),
                lossy_neutral_format: true,
                preserves_parametric_features: false,
                preserves_analytic_surfaces: false,
                preserves_threads_and_pmi: false,
                preserves_material: false,
                original_feature_count: resulting_feature_count,
                resulting_feature_count,
                dropped_parametric_features: 0,
                dropped_sketches_count: 0,
                dropped_hole_features_count: 0,
                dropped_thread_features_count: 0,
                dropped_pmi_count: 0,
                lost_capabilities: vec![
                    "parametric_feature_tree".into(),
                    "exact_brep_analytic_surfaces".into(),
                    "parametric_holes_and_threads".into(),
                    "pmi_gdt_and_datums".into(),
                    "engineering_material_and_density".into(),
                ],
                warnings: vec![w.clone()],
                summary_de: w,
            }
        }
        "step" | "stp" => {
            let has_pmi = !doc.pmi_gdt.is_empty()
                || !doc.pmi_datums.is_empty()
                || !doc.pmi_dimensions.is_empty();
            let w = "STEP Import: Exakte analytische B-Rep-Geometrie geladen, jedoch ohne parametrischen Feature-Baum (1 importierter Festkoerper).".to_string();
            NeutralInterchangeLossReport {
                format: "STEP".into(),
                direction: "import".into(),
                lossy_neutral_format: true,
                preserves_parametric_features: false,
                preserves_analytic_surfaces: true,
                preserves_threads_and_pmi: has_pmi,
                preserves_material: doc.has_verified_material(),
                original_feature_count: resulting_feature_count,
                resulting_feature_count,
                dropped_parametric_features: 0,
                dropped_sketches_count: 0,
                dropped_hole_features_count: 0,
                dropped_thread_features_count: 0,
                dropped_pmi_count: 0,
                lost_capabilities: vec![
                    "parametric_feature_tree".into(),
                    "sketches_and_parameters".into(),
                ],
                warnings: vec![w.clone()],
                summary_de: w,
            }
        }
        _ => {
            let w = format!(
                "Neutralformat-Import (.{ext}): Keine parametrische Feature-Historie vorhanden."
            );
            NeutralInterchangeLossReport {
                format: ext.to_ascii_uppercase(),
                direction: "import".into(),
                lossy_neutral_format: true,
                preserves_parametric_features: false,
                preserves_analytic_surfaces: matches!(ext.as_str(), "brep" | "brp"),
                preserves_threads_and_pmi: false,
                preserves_material: doc.has_verified_material(),
                original_feature_count: resulting_feature_count,
                resulting_feature_count,
                dropped_parametric_features: 0,
                dropped_sketches_count: 0,
                dropped_hole_features_count: 0,
                dropped_thread_features_count: 0,
                dropped_pmi_count: 0,
                lost_capabilities: vec!["parametric_feature_tree".into()],
                warnings: vec![w.clone()],
                summary_de: w,
            }
        }
    }
}

/// Shared fail-closed CAD export dispatcher returning both the validated [`CanonicalExportFormat`]
/// and an explicit [`NeutralInterchangeLossReport`] documenting any feature/PMI/material/surface
/// loss inherent to the neutral target format (e.g. IGES 5.3 feature collapse `N -> 1`).
pub fn export_part_cad_checked_with_report(
    doc: &PartDocument,
    solid: &BrepSolid,
    format: &str,
    path: &Path,
    deflection_mm: Option<f64>,
) -> Result<
    (
        crate::step_validation::CanonicalExportFormat,
        NeutralInterchangeLossReport,
    ),
    String,
> {
    let canonical = export_part_cad_checked(doc, solid, format, path, deflection_mm)?;
    let report = assess_neutral_export_loss(doc, canonical);
    Ok((canonical, report))
}

/// Shared fail-closed CAD export dispatcher that strictly validates `format` against `path`'s
/// file extension BEFORE creating or truncating any file (`0` bytes written on mismatch!).
pub fn export_part_cad_checked(
    doc: &PartDocument,
    solid: &BrepSolid,
    format: &str,
    path: &Path,
    deflection_mm: Option<f64>,
) -> Result<crate::step_validation::CanonicalExportFormat, String> {
    let canonical = crate::step_validation::validate_export_format_extension(format, path)?;
    ensure_export_target_not_symlink(path)?;
    match canonical {
        crate::step_validation::CanonicalExportFormat::Step => {
            export_step_with_semantic_material(doc, solid, path)?;
            Ok(canonical)
        }
        crate::step_validation::CanonicalExportFormat::Stl => {
            let defl = deflection_mm
                .filter(|d| d.is_finite() && *d > 0.0)
                .unwrap_or(0.1)
                .clamp(0.005, 5.0);
            solid
                .export_stl(path, defl)
                .map_err(|e| format!("STL-Export fehlgeschlagen: {e}"))?;
            Ok(canonical)
        }
        crate::step_validation::CanonicalExportFormat::Iges => {
            solid
                .export_iges(path)
                .map_err(|e| format!("IGES-Export fehlgeschlagen: {e}"))?;
            Ok(canonical)
        }
        crate::step_validation::CanonicalExportFormat::Brep => {
            solid
                .export_brep(path)
                .map_err(|e| format!("BREP-Export fehlgeschlagen: {e}"))?;
            Ok(canonical)
        }
        crate::step_validation::CanonicalExportFormat::Obj => {
            if let Some(d) = deflection_mm.filter(|d| d.is_finite() && *d > 0.0) {
                solid
                    .export_obj_with_deflection(path, d.clamp(0.005, 2.0))
                    .map_err(|e| format!("OBJ-Export fehlgeschlagen: {e}"))?;
            } else {
                solid
                    .export_obj(path)
                    .map_err(|e| format!("OBJ-Export fehlgeschlagen: {e}"))?;
            }
            Ok(canonical)
        }
        crate::step_validation::CanonicalExportFormat::Gltf => {
            if let Some(d) = deflection_mm.filter(|d| d.is_finite() && *d > 0.0) {
                solid
                    .export_gltf_with_deflection(path, d.clamp(0.005, 2.0))
                    .map_err(|e| format!("glTF-Export fehlgeschlagen: {e}"))?;
            } else {
                solid
                    .export_gltf(path)
                    .map_err(|e| format!("glTF-Export fehlgeschlagen: {e}"))?;
            }
            Ok(canonical)
        }
        other => Err(format!(
            "Format '{}' wird ueber den spezialisierten Exporter (AP242/3MF/Drawing/Project) ausgegeben.",
            other.as_str()
        )),
    }
}

/// Authoritative ISO/DIN thread specification attached to a [`FeatureKind::CircularHolePattern`]
/// via [`PartDocument::pattern_threads`] (stored out-of-band on `PartDocument` so existing
/// `FeatureKind::CircularHolePattern` struct literals and legacy `.hcad` files remain 100% compatible).
#[derive(Debug, Clone, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct PatternThreadSpec {
    pub designation: String,
    #[serde(default)]
    pub modeled_3d: bool,
    #[serde(default)]
    pub left_hand: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartDocument {
    #[serde(default = "legacy_schema_version")]
    pub schema_version: u32,
    pub name: String,
    pub material: MaterialKind,
    /// Authoritative provenance status of `self.material`.
    /// Defaults to `NativeDocumentAuthoritative` for native `.hcad` documents; neutral CAD imports
    /// without verified material MUST use `UnassignedUnknown` (never silently Steel!).
    #[serde(default, skip_serializing_if = "is_native_material_status")]
    pub material_status: MaterialAssignmentStatus,
    /// Detailed material provenance record (ISO 10303 semantic entities, sidecar verification,
    /// or explicit rejection/unassigned reason).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material_provenance: Option<MaterialProvenanceRecord>,
    /// Honest source-geometry provenance (`NativeParametricBRep`, `ImportedNeutralBRep`, or
    /// `ImportedFacetedMesh` for STL).
    #[serde(default, skip_serializing_if = "is_native_geometry_provenance")]
    pub geometry_provenance: GeometrySourceProvenance,
    pub features: Vec<FeatureNode>,
    /// Optional rollback cutoff (number of features evaluated from the start).
    pub rollback_count: Option<usize>,
    #[serde(default)]
    pub configurations: Vec<PartConfiguration>,
    #[serde(default)]
    pub active_configuration: Option<String>,
    /// Baseline global parameters snapshotted before configuration overrides are applied,
    /// ensuring switching configurations cleanly resets previous overrides.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub config_baseline_parameters: Vec<GlobalParameter>,
    /// Baseline material snapshotted before configuration overrides are applied,
    /// ensuring switching to a configuration without a material override restores the original material.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub config_baseline_material: Option<MaterialKind>,
    /// Tracks whether the configuration baseline (including possibly empty parameter list) has been captured.
    #[serde(default, skip_serializing_if = "is_false")]
    pub config_baseline_captured: bool,
    #[serde(default)]
    pub parameters: Vec<GlobalParameter>,
    #[serde(default)]
    pub parameter_bindings: Vec<ParameterBinding>,
    /// Per-plane visibility for the 6 standard planes (Front, Back, Top, Bottom, Right, Left).
    #[serde(default = "default_std_plane_visibility")]
    pub standard_plane_visibility: [bool; 6],
    /// Persistent custom 3D camera views saved with the part document.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub saved_views: Vec<SavedCameraView>,
    /// History-backed OCCT `BRepTools_History` Topological Naming face references keyed by feature ID.
    /// When present for a feature, `PartDocument::rebuild()` resolves these exact topological provenance
    /// keys FIRST, falling back to geometric `FaceSignature` only when absent or for imported STEP bodies.
    #[serde(default, skip_serializing_if = "HashMap::is_empty")]
    pub tnp_face_refs: HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
    /// History-backed OCCT `BRepTools_History` Topological Naming edge references keyed by feature ID.
    #[serde(default, skip_serializing_if = "HashMap::is_empty")]
    pub tnp_edge_refs: HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    /// Authoritative per-pattern ISO/DIN thread metadata keyed by `CircularHolePattern` feature ID.
    /// Legacy `.hcad`/`.hcproj` files without `pattern_threads` deserialize cleanly as an empty `BTreeMap`.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub pattern_threads: BTreeMap<FeatureId, PatternThreadSpec>,
    /// Persistent 3D MBD / PMI datum tags saved natively in `.hcad` documents.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_datums: Vec<crate::drawing::DatumTag>,
    /// Persistent multi-face binding scopes (`resolved_members / expected_members`) for hydrated
    /// ISO 10303-242 Datums (e.g. split cylindrical Datum B or multi-pad Datum A).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_datum_scopes: Vec<crate::step_validation::HydratedStepDatumScope>,
    /// Persistent 3D MBD / PMI GD&T feature control frames saved natively in `.hcad` documents.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_gdt: Vec<crate::drawing::GdtCallout>,
    /// Persistent multi-face binding scopes (`resolved_members / expected_members`) for hydrated
    /// ISO 10303-242 GD&T callouts.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_gdt_scopes: Vec<crate::step_validation::HydratedStepGdtScope>,
    /// Persistent OCCT-XCAF-verified native GD&T modifiers (`(M)`, `(L)`, `<ST>`, `(F)`, `(T)`)
    /// attached to `pmi_gdt` entries and saved natively in `.hcad` / `.hcproj` documents.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_gdt_modifiers: Vec<crate::step_validation::HydratedStepGdtModifier>,
    /// Persistent hydrated ISO 10303-242 dimensional tolerances (strict SI units: mm / rad)
    /// with TNP face bindings saved natively in `.hcad` / `.hcproj` documents.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_dimensions: Vec<crate::step_validation::HydratedStepDimension>,
    /// Persistent typed tolerance-scan & optimizer bindings (`spec_id`, `case_id`, category,
    /// provenance, ISO 286 designation, and explicit CAD target references) linking
    /// `pmi_dimensions` / `pmi_gdt` entries without fragile name heuristics.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_tolerance_bindings: Vec<crate::tolerance_scan::PmiToleranceBinding>,
    /// Transparent fail-closed records of unsupported or complex ISO 10303-242 PMI modifiers,
    /// composite FCFs, product-wide general tolerances, or unresolved face targets.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_unsupported_or_complex: Vec<crate::step_validation::StepPmiUnsupportedRecord>,
    /// Summary report from the most recent STEP AP242 semantic PMI hydration.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pmi_hydration_report: Option<crate::step_validation::StepPmiHydrationReport>,
    /// Persistent STEP import geometry provenance & separated supplemental-surface records
    /// (e.g. NIST FTC-07 `'Fill.1'` construction shells, SHA-256, area, bbox, and BREP payload)
    /// explicitly marking whether supplemental surfaces were omitted from the primary solid.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub step_import_provenance: Vec<crate::step_validation::StepImportSupplementalProvenance>,
    #[serde(default)]
    next_id: FeatureId,
}

mod rebuild;
mod repair;
mod samples;

pub(crate) use rebuild::apply_feature_field;
pub(crate) use repair::{diagnostic_error_identity, ErrorDiagnosticIdentity};

impl PartDocument {
    pub fn empty(name: impl Into<String>) -> Self {
        Self {
            schema_version: CURRENT_SCHEMA_VERSION,
            name: name.into(),
            material: MaterialKind::AlloySteel42CrMo4,
            material_status: MaterialAssignmentStatus::NativeDocumentAuthoritative,
            material_provenance: None,
            geometry_provenance: GeometrySourceProvenance::NativeParametricBRep,
            features: Vec::new(),
            rollback_count: None,
            configurations: Vec::new(),
            active_configuration: None,
            config_baseline_parameters: Vec::new(),
            config_baseline_material: None,
            config_baseline_captured: false,
            parameters: Vec::new(),
            parameter_bindings: Vec::new(),
            standard_plane_visibility: default_std_plane_visibility(),
            saved_views: Vec::new(),
            tnp_face_refs: HashMap::new(),
            tnp_edge_refs: HashMap::new(),
            pattern_threads: BTreeMap::new(),
            pmi_datums: Vec::new(),
            pmi_datum_scopes: Vec::new(),
            pmi_gdt: Vec::new(),
            pmi_gdt_scopes: Vec::new(),
            pmi_gdt_modifiers: Vec::new(),
            pmi_dimensions: Vec::new(),
            pmi_tolerance_bindings: Vec::new(),
            pmi_unsupported_or_complex: Vec::new(),
            pmi_hydration_report: None,
            step_import_provenance: Vec::new(),
            next_id: 1,
        }
    }

    /// Computes the deterministic canonical SHA-256 content hash of this `PartDocument`
    /// (including `features`, `parameters`, `parameter_bindings`, `pattern_threads`, `tnp_*`,
    /// `pmi_*`, and `material`).
    pub fn content_hash(&self) -> crate::evidence::ContentHash {
        crate::evidence::ContentHash::from_json(self)
    }

    /// Attaches an authoritative ISO/DIN thread specification to an existing
    /// [`FeatureKind::CircularHolePattern`] feature.
    ///
    /// Fails closed if `feature_id` does not reference a `CircularHolePattern` or if `designation`
    /// is not a recognized ISO/DIN thread in [`crate::threads::lookup_thread_spec`].
    pub fn set_circular_hole_pattern_thread(
        &mut self,
        feature_id: FeatureId,
        designation: impl Into<String>,
        modeled_3d: bool,
        left_hand: bool,
    ) -> Result<(), String> {
        let raw = designation.into();
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return Err("Gewindebezeichnung darf nicht leer sein".into());
        }
        let Some(node) = self.features.iter().find(|f| f.id == feature_id) else {
            return Err(format!("Feature #{feature_id} nicht gefunden"));
        };
        if !matches!(node.kind, FeatureKind::CircularHolePattern { .. }) {
            return Err(format!(
                "Feature '{}' (#{feature_id}) ist kein kreisfoermiges Bohrungsmuster (CircularHolePattern)",
                node.name
            ));
        }
        let Some(spec) = crate::threads::lookup_thread_spec(trimmed) else {
            return Err(format!(
                "Unbekannte ISO/DIN-Gewindebezeichnung '{trimmed}' (nicht in ISO_THREAD_SPECS)"
            ));
        };
        let eff_left_hand = left_hand || trimmed.to_ascii_uppercase().contains("LH");
        self.pattern_threads.insert(
            feature_id,
            PatternThreadSpec {
                designation: spec.designation.to_string(),
                modeled_3d,
                left_hand: eff_left_hand,
            },
        );
        Ok(())
    }

    /// Removes any authoritative thread specification attached to `feature_id`.
    /// Returns `true` if a thread specification was removed.
    pub fn clear_circular_hole_pattern_thread(&mut self, feature_id: FeatureId) -> bool {
        self.pattern_threads.remove(&feature_id).is_some()
    }

    /// Returns the authoritative [`PatternThreadSpec`] attached to `feature_id`, if any.
    pub fn circular_hole_pattern_thread(
        &self,
        feature_id: FeatureId,
    ) -> Option<&PatternThreadSpec> {
        self.pattern_threads.get(&feature_id)
    }

    /// Builds the realistic Hainbuch DN110 clamping flange (`110×46 mm`, `42CrMo4`, `6×` bolt circle
    /// on `TK Ø88`) with **genuine authoritative ISO/DIN threads** on `Lochkreis1` (setting
    /// `hole_dia_mm` to the exact ISO tap-drill diameter from [`crate::threads::lookup_thread_spec`],
    /// e.g. `10.5 mm` for `M12x1.5`).
    ///
    /// Leaves [`Self::sample_hainbuch_flange`] untouched for backwards compatibility with smooth-bore
    /// fixtures and tests. Fails closed on unknown thread designations.
    pub fn sample_hainbuch_flange_threaded(
        designation: &str,
        modeled_3d: bool,
    ) -> Result<Self, String> {
        let trimmed = designation.trim();
        let Some(spec) = crate::threads::lookup_thread_spec(trimmed) else {
            return Err(format!(
                "Unbekannte ISO/DIN-Gewindebezeichnung '{trimmed}' (nicht in ISO_THREAD_SPECS)"
            ));
        };
        let left_hand = trimmed.to_ascii_uppercase().contains("LH");
        let full_desig = if left_hand {
            format!("{} LH", spec.designation)
        } else {
            spec.designation.to_string()
        };

        let mut doc = Self::sample_hainbuch_flange();
        doc.name = format!("Hainbuch_Spannflansch_DN110_{}", spec.designation);
        doc.set_parameter(
            "Lochkreis_D",
            "Flansch_D * 0.8",
            "mm",
            format!("Lochkreisdurchmesser 6x {full_desig}"),
        );

        let lochkreis_id = doc
            .features
            .iter_mut()
            .find_map(|f| {
                if let FeatureKind::CircularHolePattern { hole_dia_mm, .. } = &mut f.kind {
                    *hole_dia_mm = spec.core_drill_mm;
                    f.name = format!("Lochkreis1 (6× {full_desig}, TK Ø88)");
                    Some(f.id)
                } else {
                    None
                }
            })
            .ok_or_else(|| "Lochkreis1 nicht im DN110-Basisflansch gefunden".to_string())?;

        // When cutting real 3D helical threads, place the global R1.0 mm edge fillet BEFORE the
        // threaded bolt-circle cut (matching CNC turning + filleting before tapping) so the
        // all-edge fillet never attempts to fillet tiny helical flank edges.
        if modeled_3d {
            if let (Some(lk_idx), Some(fil_idx)) = (
                doc.features.iter().position(|f| f.id == lochkreis_id),
                doc.features
                    .iter()
                    .position(|f| matches!(f.kind, FeatureKind::Fillet { .. })),
            ) {
                if lk_idx < fil_idx {
                    let fil = doc.features.remove(fil_idx);
                    doc.features.insert(lk_idx, fil);
                }
            }
        }

        doc.set_circular_hole_pattern_thread(
            lochkreis_id,
            spec.designation,
            modeled_3d,
            left_hand,
        )?;
        Ok(doc)
    }

    /// Explicitly assigns a material as an authoritative user decision (replacing any prior
    /// `UnassignedUnknown` or imported material status). When this document contains active
    /// external linked CAD features (`FeatureKind::ImportedStep`), cryptographically binds this
    /// explicit approval to the current linked source SHA-256 and sidecar state so any later
    /// external file/sidecar swap invalidates the approval fail-closed.
    pub fn assign_material_explicit(&mut self, mat: MaterialKind) {
        self.assign_material_explicit_inner(mat, None);
    }

    /// Explicitly assigns a material as an authoritative user decision while binding any active
    /// external linked CAD features to BOTH current file/sidecar SHA-256 digests AND the exact
    /// rebuilt source geometry from `build`.
    pub fn assign_material_explicit_with_build(
        &mut self,
        mat: MaterialKind,
        build: &RebuildOutput,
    ) {
        self.assign_material_explicit_inner(mat, Some(build));
    }

    fn assign_material_explicit_inner(&mut self, mat: MaterialKind, build: Option<&RebuildOutput>) {
        let prev_prov = self.material_provenance.clone();
        self.material = mat;
        self.material_status = MaterialAssignmentStatus::ExplicitUserAssigned;

        let active_linked = self.active_linked_cad_features();
        if active_linked.is_empty() {
            self.material_provenance = Some(MaterialProvenanceRecord {
                status: MaterialAssignmentStatus::ExplicitUserAssigned,
                source_detail: format!("Explicitly assigned by user: {}", mat.name()),
                ..MaterialProvenanceRecord::default()
            });
            return;
        }

        if let Some(b) = build {
            self.record_step_import_provenance(&b.step_import_reports);
        }

        let Some((primary_fid, _, primary_path)) = active_linked.first() else {
            return;
        };
        let primary_is_step = is_step_cad_path(primary_path);
        let primary_sha = read_regular_file_bytes_bounded(primary_path, MAX_LINKED_CAD_FILE_BYTES)
            .ok()
            .map(|b| crate::drawing::sha256_hex(&b));
        let (sc_path_opt, sc_present, sc_sha) = if primary_is_step {
            let probe = probe_step_sidecar(primary_path);
            (
                Some(probe.path.display().to_string()),
                probe.present,
                probe.sha256,
            )
        } else {
            (None, false, None)
        };

        let (expected_vol, expected_faces) = if let Some(b) = build {
            self.extract_linked_source_geometry(
                *primary_fid,
                b.solid.is_some(),
                b.mass_props,
                &b.step_import_reports,
            )
        } else if let Some(ref prev) = prev_prov {
            if primary_sha.is_some()
                && prev.linked_source_sha256.as_deref() == primary_sha.as_deref()
            {
                (
                    prev.linked_expected_volume_mm3,
                    prev.linked_expected_face_count,
                )
            } else {
                (None, None)
            }
        } else {
            (None, None)
        };

        let additional = self.capture_additional_linked_bindings(
            &active_linked[1..],
            build.map(|b| (b.solid.is_some(), b.mass_props, &b.step_import_reports)),
            prev_prov.as_ref(),
        );

        let primary_path_str = primary_path.display().to_string();
        for prov in &mut self.step_import_provenance {
            if prov.source_path == primary_path_str {
                prov.source_sha256 = primary_sha.clone();
            }
        }

        self.material_provenance = Some(MaterialProvenanceRecord {
            status: MaterialAssignmentStatus::ExplicitUserAssigned,
            source_detail: format!("Explicitly assigned by user: {}", mat.name()),
            linked_source_path: Some(primary_path_str),
            linked_source_sha256: primary_sha,
            linked_sidecar_path: sc_path_opt,
            linked_sidecar_sha256: sc_sha,
            linked_sidecar_present: sc_present,
            linked_expected_volume_mm3: expected_vol,
            linked_expected_face_count: expected_faces,
            source_drift_detected: false,
            source_drift_reason: None,
            detected_live_source_sha256: None,
            detected_live_material: None,
            additional_linked_sources: additional,
            ..MaterialProvenanceRecord::default()
        });
    }

    /// Returns `true` iff this document contains at least one active native solid-generating
    /// feature (extrusion, revolution, loft, sweep, rib, sheet metal, surface solid, weldment, or
    /// pipe routing) distinct from external `FeatureKind::ImportedStep` neutral CAD imports.
    pub fn has_native_solid_generating_features(&self) -> bool {
        let limit = self
            .rollback_count
            .unwrap_or(self.features.len())
            .min(self.features.len());
        self.features[..limit].iter().any(|f| {
            !f.suppressed
                && matches!(
                    f.kind,
                    FeatureKind::ExtrudeBoss { .. }
                        | FeatureKind::RevolveBoss { .. }
                        | FeatureKind::LoftConic { .. }
                        | FeatureKind::MultiSketchLoft { .. }
                        | FeatureKind::SweepPipe { cut: false, .. }
                        | FeatureKind::SweepProfile { cut: false, .. }
                        | FeatureKind::Rib { .. }
                        | FeatureKind::SheetMetal { .. }
                        | FeatureKind::SheetBaseFlange { .. }
                        | FeatureKind::FillPatch { .. }
                        | FeatureKind::RuledSurface { .. }
                        | FeatureKind::BoundaryPatchG2 { .. }
                        | FeatureKind::GuideLoft { .. }
                        | FeatureKind::WeldmentFrame { .. }
                        | FeatureKind::PipeRouting { .. }
                )
        })
    }

    /// Returns `true` iff this document is a legacy neutral-only CAD import (active `ImportedStep`
    /// feature(s) with zero native solid-generating features) whose missing `material_status`
    /// deserialized to default `NativeDocumentAuthoritative` without any cryptographic
    /// `linked_source_sha256` provenance binding (e.g. pre-provenance `.hcad`/`.hcproj` files
    /// that silently defaulted imported STEP files to synthetic `AlloySteel42CrMo4`).
    pub fn is_legacy_unbound_neutral_import(&self) -> bool {
        self.has_external_linked_cad_sources()
            && !self.has_native_solid_generating_features()
            && self.material_status == MaterialAssignmentStatus::NativeDocumentAuthoritative
            && self
                .material_provenance
                .as_ref()
                .and_then(|p| p.linked_source_sha256.as_ref())
                .is_none()
    }

    /// Returns `true` iff `self.material` has verified in-memory provenance (native document,
    /// explicit user assignment, verified ISO 10303 STEP semantic material, or cryptographically
    /// & geometrically verified sidecar), is NOT a legacy neutral-only import masquerading as
    /// default `NativeDocumentAuthoritative`, and has NOT been flagged with unconfirmed
    /// linked-source drift. Returns `false` for `MaterialAssignmentStatus::UnassignedUnknown` or
    /// drifted/unbound legacy neutral import state.
    pub fn has_verified_material(&self) -> bool {
        self.material_status.is_verified()
            && !self.is_legacy_unbound_neutral_import()
            && !self
                .material_provenance
                .as_ref()
                .is_some_and(|p| p.source_drift_detected)
    }

    /// Returns `Some(self.material)` only when `self.has_verified_material()`; `None` when
    /// `MaterialAssignmentStatus::UnassignedUnknown` or unconfirmed linked-source drift.
    pub fn verified_material(&self) -> Option<MaterialKind> {
        if self.has_verified_material() {
            Some(self.material)
        } else {
            None
        }
    }

    /// Computes authoritative solid mass in kilograms ONLY when `self.has_verified_material()`,
    /// all active external linked CAD sources match their cryptographic provenance bindings with
    /// zero drift, and `build` has a valid positive-volume 3D solid; returns `None` otherwise
    /// (NEVER returning fake default-Steel or stale pre-swap mass!).
    pub fn verified_mass_kg(&self, build: &RebuildOutput) -> Option<f64> {
        if !self.has_verified_material() || build.solid.is_none() {
            return None;
        }
        if !self
            .audit_linked_cad_sources(Some(build))
            .effective_material_verified
        {
            return None;
        }
        let vol = build.mass_props.volume_mm3;
        if !vol.is_finite() || vol <= 0.0 {
            return None;
        }
        let mass = vol * self.material.density_g_cm3() * 1e-6;
        mass.is_finite().then_some(mass)
    }

    /// Human-readable material label honoring `UnassignedUnknown` fail-closed semantics.
    pub fn material_display_name(&self) -> &'static str {
        if self.has_verified_material() {
            self.material.name()
        } else {
            "UNASSIGNED / UNBEKANNT (Werkstoff nicht verifiziert)"
        }
    }

    /// Returns the effective [`MaterialProvenanceRecord`] for this document.
    pub fn material_provenance_effective(&self) -> MaterialProvenanceRecord {
        if self.is_legacy_unbound_neutral_import() {
            let reason = "Legacy neutral CAD import missing material_status and linked_source_sha256 — default native_document_authoritative synthetic material rejected fail-closed; explicit refresh or material assignment required.".to_string();
            let mut out = self.material_provenance.clone().unwrap_or_default();
            out.status = MaterialAssignmentStatus::UnassignedUnknown;
            out.source_detail = format!("UnassignedUnknown (legacy neutral CAD import): {reason}");
            out.sidecar_verified = false;
            out.source_drift_detected = true;
            out.source_drift_reason = Some(reason);
            return out;
        }
        if let Some(ref rec) = self.material_provenance {
            let mut out = rec.clone();
            out.status = if rec.source_drift_detected {
                MaterialAssignmentStatus::UnassignedUnknown
            } else {
                self.material_status
            };
            return out;
        }
        match self.material_status {
            MaterialAssignmentStatus::NativeDocumentAuthoritative => {
                MaterialProvenanceRecord::default()
            }
            MaterialAssignmentStatus::ExplicitUserAssigned => MaterialProvenanceRecord {
                status: MaterialAssignmentStatus::ExplicitUserAssigned,
                source_detail: format!("Explicitly assigned by user: {}", self.material.name()),
                ..MaterialProvenanceRecord::default()
            },
            MaterialAssignmentStatus::ImportedStepSemanticVerified => MaterialProvenanceRecord {
                status: MaterialAssignmentStatus::ImportedStepSemanticVerified,
                source_detail: format!(
                    "Verified ISO 10303-214/AP242 semantic material: {}",
                    self.material.step_designation()
                ),
                step_material_name: Some(self.material.step_designation().to_string()),
                step_density_g_cm3: Some(self.material.density_g_cm3()),
                ..MaterialProvenanceRecord::default()
            },
            MaterialAssignmentStatus::ImportedSidecarVerified => MaterialProvenanceRecord {
                status: MaterialAssignmentStatus::ImportedSidecarVerified,
                source_detail: format!(
                    "Verified STEP .pmi.json sidecar material: {}",
                    self.material.name()
                ),
                step_density_g_cm3: Some(self.material.density_g_cm3()),
                sidecar_verified: true,
                ..MaterialProvenanceRecord::default()
            },
            MaterialAssignmentStatus::UnassignedUnknown => MaterialProvenanceRecord {
                status: MaterialAssignmentStatus::UnassignedUnknown,
                source_detail: "Unassigned / unknown material (neutral CAD import without verified material provenance)".into(),
                ..MaterialProvenanceRecord::default()
            },
        }
    }

    fn active_linked_cad_features(&self) -> Vec<(FeatureId, String, PathBuf)> {
        let limit = self
            .rollback_count
            .unwrap_or(self.features.len())
            .min(self.features.len());
        self.features[..limit]
            .iter()
            .filter(|f| !f.suppressed)
            .filter_map(|f| match &f.kind {
                FeatureKind::ImportedStep { path } => Some((f.id, f.name.clone(), path.clone())),
                _ => None,
            })
            .collect()
    }

    /// Returns `true` iff this document currently has at least one active (unsuppressed, within
    /// rollback bar) external linked CAD feature (`FeatureKind::ImportedStep`).
    pub fn has_external_linked_cad_sources(&self) -> bool {
        !self.active_linked_cad_features().is_empty()
    }

    fn has_active_solid_features_besides_single_import(&self, import_fid: FeatureId) -> bool {
        let limit = self
            .rollback_count
            .unwrap_or(self.features.len())
            .min(self.features.len());
        self.features[..limit].iter().any(|f| {
            !f.suppressed
                && f.id != import_fid
                && !matches!(
                    f.kind,
                    FeatureKind::Sketch { .. }
                        | FeatureKind::SketchOnFace { .. }
                        | FeatureKind::Sketch3D { .. }
                        | FeatureKind::RefPlane { .. }
                        | FeatureKind::RefAxis { .. }
                        | FeatureKind::RefPoint { .. }
                )
        })
    }

    fn extract_linked_source_geometry(
        &self,
        import_fid: FeatureId,
        has_solid: bool,
        mass_props: MassProperties,
        step_import_reports: &HashMap<
            FeatureId,
            crate::step_validation::StepImportEvaluationReport,
        >,
    ) -> (Option<f64>, Option<u32>) {
        if !self.has_active_solid_features_besides_single_import(import_fid) {
            if has_solid {
                let vol = (mass_props.volume_mm3.is_finite() && mass_props.volume_mm3 > 0.0)
                    .then_some(mass_props.volume_mm3);
                let faces = (mass_props.num_faces > 0).then_some(mass_props.num_faces);
                return (vol, faces);
            }
            return (None, None);
        }
        if let Some(rep) = step_import_reports.get(&import_fid) {
            let vol = (rep.classification.raw_compound_volume_mm3.is_finite()
                && rep.classification.raw_compound_volume_mm3 > 0.0)
                .then_some(rep.classification.raw_compound_volume_mm3);
            let faces = (rep.classification.primary_face_count > 0)
                .then_some(rep.classification.primary_face_count);
            return (vol, faces);
        }
        (None, None)
    }

    fn capture_additional_linked_bindings(
        &self,
        extra_features: &[(FeatureId, String, PathBuf)],
        build_parts: Option<(
            bool,
            MassProperties,
            &HashMap<FeatureId, crate::step_validation::StepImportEvaluationReport>,
        )>,
        prev_prov: Option<&MaterialProvenanceRecord>,
    ) -> Vec<LinkedCadSourceBinding> {
        let mut out = Vec::with_capacity(extra_features.len());
        for (fid, _, path) in extra_features {
            let is_step = is_step_cad_path(path);
            let live_sha = read_regular_file_bytes_bounded(path, MAX_LINKED_CAD_FILE_BYTES)
                .ok()
                .map(|b| crate::drawing::sha256_hex(&b));
            let (sidecar_path, sidecar_present, sidecar_sha256) = if is_step {
                let probe = probe_step_sidecar(path);
                (
                    Some(probe.path.display().to_string()),
                    probe.present,
                    probe.sha256,
                )
            } else {
                (None, false, None)
            };
            let (expected_volume_mm3, expected_face_count) =
                if let Some((has_solid, mp, reports)) = build_parts {
                    self.extract_linked_source_geometry(*fid, has_solid, mp, reports)
                } else if let Some(prev) = prev_prov.and_then(|p| {
                    p.additional_linked_sources
                        .iter()
                        .find(|b| b.feature_id == *fid)
                }) {
                    if live_sha.is_some() && prev.source_sha256.as_deref() == live_sha.as_deref() {
                        (prev.expected_volume_mm3, prev.expected_face_count)
                    } else {
                        (None, None)
                    }
                } else {
                    (None, None)
                };
            out.push(LinkedCadSourceBinding {
                feature_id: *fid,
                source_path: path.display().to_string(),
                source_sha256: live_sha,
                sidecar_path,
                sidecar_sha256,
                sidecar_present,
                expected_volume_mm3,
                expected_face_count,
            });
        }
        out
    }

    /// Read-only live audit of all active external linked CAD features (`FeatureKind::ImportedStep`)
    /// against this document's recorded cryptographic & geometric material provenance binding.
    ///
    /// - For native `.hcad` documents with 0 external linked CAD features: returns immediately
    ///   (`has_linked_sources = false`, `drift_detected = false`) with zero disk I/O.
    /// - For linked external CAD features: verifies live file bytes SHA-256, live `.pmi.json`
    ///   sidecar presence/SHA-256/integrity, live parsed ISO 10303 STEP semantic material,
    ///   optional rebuilt geometry (`volume_mm3` + `face_count`), and flags legacy/unbound linked
    ///   `.hcad` documents lacking a recorded `linked_source_sha256` as drifted/unverified.
    pub fn audit_linked_cad_sources(
        &self,
        build: Option<&RebuildOutput>,
    ) -> LinkedCadSourceAuditReport {
        self.audit_linked_cad_sources_from_parts(
            build.map(|b| (b.solid.is_some(), b.mass_props, &b.step_import_reports)),
        )
    }

    pub(crate) fn audit_linked_cad_sources_from_parts(
        &self,
        build_parts: Option<(
            bool,
            MassProperties,
            &HashMap<FeatureId, crate::step_validation::StepImportEvaluationReport>,
        )>,
    ) -> LinkedCadSourceAuditReport {
        let active_linked = self.active_linked_cad_features();
        if active_linked.is_empty() {
            let verified = self.has_verified_material();
            return LinkedCadSourceAuditReport {
                has_linked_sources: false,
                drift_detected: false,
                effective_material_status: if verified {
                    self.material_status
                } else {
                    MaterialAssignmentStatus::UnassignedUnknown
                },
                effective_material_verified: verified,
                drift_reason: None,
                detected_live_source_sha256: None,
                detected_live_material: None,
                entries: Vec::new(),
            };
        }

        let prov = self.material_provenance.as_ref();
        let mut entries = Vec::with_capacity(active_linked.len());

        for (idx, (feat_id, feat_name, path)) in active_linked.iter().enumerate() {
            let path_str = path.display().to_string();
            let is_step = is_step_cad_path(path);

            let (
                recorded_source_sha256,
                recorded_sidecar_present,
                recorded_sidecar_sha256,
                recorded_volume_mm3,
                recorded_face_count,
                prior_drift_unconfirmed,
                prior_drift_reason,
                prior_sidecar_verified,
            ) = if idx == 0 {
                (
                    prov.and_then(|p| p.linked_source_sha256.clone()),
                    prov.is_some_and(|p| p.linked_sidecar_present),
                    prov.and_then(|p| p.linked_sidecar_sha256.clone()),
                    prov.and_then(|p| p.linked_expected_volume_mm3),
                    prov.and_then(|p| p.linked_expected_face_count),
                    prov.is_some_and(|p| p.source_drift_detected),
                    prov.and_then(|p| p.source_drift_reason.clone()),
                    prov.is_some_and(|p| p.sidecar_verified),
                )
            } else {
                let extra = prov.and_then(|p| {
                    p.additional_linked_sources
                        .iter()
                        .find(|b| b.feature_id == *feat_id)
                        .or_else(|| {
                            p.additional_linked_sources
                                .iter()
                                .find(|b| b.source_path == path_str)
                        })
                });
                (
                    extra.and_then(|b| b.source_sha256.clone()),
                    extra.is_some_and(|b| b.sidecar_present),
                    extra.and_then(|b| b.sidecar_sha256.clone()),
                    extra.and_then(|b| b.expected_volume_mm3),
                    extra.and_then(|b| b.expected_face_count),
                    false,
                    None,
                    false,
                )
            };

            let (live_volume_mm3, live_face_count, build_step_sha) =
                if let Some((has_solid, mp, reports)) = build_parts {
                    let (v, fc) =
                        self.extract_linked_source_geometry(*feat_id, has_solid, mp, reports);
                    let rep_sha = reports.get(feat_id).and_then(|r| r.source_sha256.clone());
                    (v, fc, rep_sha)
                } else {
                    (None, None, None)
                };

            let mut status = LinkedCadSourceStatus::VerifiedUnchanged;
            let mut drift = false;
            let mut reasons: Vec<String> = Vec::new();
            let mut live_source_sha256: Option<String> = None;
            let mut detected_live_material: Option<MaterialKind> = None;
            let mut detected_live_material_status: Option<MaterialAssignmentStatus> = None;
            let mut detected_live_step_material_name: Option<String> = None;
            let mut detected_live_step_density_g_cm3: Option<f64> = None;
            let mut step_found_semantic_entities = false;

            match read_regular_file_bytes_bounded(path, MAX_LINKED_CAD_FILE_BYTES) {
                Ok(raw_bytes) => {
                    let sha = crate::drawing::sha256_hex(&raw_bytes);
                    live_source_sha256 = Some(sha);
                    if is_step {
                        let step_txt = String::from_utf8_lossy(&raw_bytes);
                        let sem = crate::step_validation::parse_step_semantic_material(&step_txt);
                        step_found_semantic_entities = sem.found_semantic_entities;
                        detected_live_step_material_name = sem.primary_material_name;
                        detected_live_step_density_g_cm3 = sem.density_g_cm3;
                        if let Some(mat) = sem.resolved_material {
                            detected_live_material = Some(mat);
                            detected_live_material_status =
                                Some(MaterialAssignmentStatus::ImportedStepSemanticVerified);
                        }
                    }
                }
                Err(read_err) => {
                    drift = true;
                    status = LinkedCadSourceStatus::SourceMissingOrUnreadable;
                    reasons.push(format!(
                        "Linked CAD source '{path_str}' is missing or unreadable: {read_err}"
                    ));
                }
            }

            let mut sidecar_path_opt: Option<String> = None;
            let mut live_sidecar_present = false;
            let mut live_sidecar_sha256: Option<String> = None;
            let mut sidecar_rejection_reason: Option<String> = None;
            let mut live_sidecar_verified_mat: Option<MaterialKind> = None;

            if is_step {
                let sc_probe = probe_step_sidecar(path);
                sidecar_path_opt = Some(sc_probe.path.display().to_string());
                live_sidecar_present = sc_probe.present;
                live_sidecar_sha256 = sc_probe.sha256.clone();
                if let Some(ref sc_err) = sc_probe.read_error {
                    sidecar_rejection_reason = Some(sc_err.clone());
                } else if live_sidecar_present {
                    if let Some(ref live_sha) = live_source_sha256 {
                        let check_vol = live_volume_mm3.or(recorded_volume_mm3);
                        let check_faces = live_face_count.or(recorded_face_count);
                        if let (Some(v), Some(fc)) = (check_vol, check_faces) {
                            match crate::step_validation::verify_step_material_sidecar(
                                &sc_probe.path,
                                live_sha,
                                v,
                                fc,
                            ) {
                                crate::step_validation::StepSidecarMaterialCheck::NotPresent => {}
                                crate::step_validation::StepSidecarMaterialCheck::Verified {
                                    material: sc_mat,
                                    ..
                                } => {
                                    live_sidecar_verified_mat = Some(sc_mat);
                                    if detected_live_material.is_none()
                                        && !step_found_semantic_entities
                                    {
                                        detected_live_material = Some(sc_mat);
                                        detected_live_material_status =
                                            Some(MaterialAssignmentStatus::ImportedSidecarVerified);
                                    }
                                }
                                crate::step_validation::StepSidecarMaterialCheck::Rejected {
                                    reason,
                                } => {
                                    sidecar_rejection_reason = Some(reason);
                                }
                            }
                        }
                    }
                }
            }

            // 1. Check RebuildOutput freshness against live file on disk
            if let (Some(ref b_sha), Some(ref live_sha)) = (&build_step_sha, &live_source_sha256) {
                if !b_sha.eq_ignore_ascii_case(live_sha) {
                    drift = true;
                    if status == LinkedCadSourceStatus::VerifiedUnchanged {
                        status = LinkedCadSourceStatus::SourceContentChanged;
                    }
                    reasons.push(format!(
                        "RebuildOutput STEP SHA-256 ({b_sha}) does not match live file '{path_str}' ({live_sha})"
                    ));
                }
            }

            // 2. Check missing cryptographic source binding (legacy linked .hcad or unbound ImportedStep)
            if recorded_source_sha256.is_none() {
                drift = true;
                if status == LinkedCadSourceStatus::VerifiedUnchanged {
                    status = LinkedCadSourceStatus::UnboundOrUnconfirmedDrift;
                }
                let live_mat_note = match detected_live_material {
                    Some(m) => format!("; live source declares {m:?}"),
                    None => String::new(),
                };
                let legacy_prov_note = self
                    .step_import_provenance
                    .iter()
                    .find(|p| p.source_path == path_str)
                    .and_then(|p| p.source_sha256.as_deref())
                    .map(|old_sha| match live_source_sha256.as_deref() {
                        Some(live_sha) if !old_sha.eq_ignore_ascii_case(live_sha) => {
                            format!(" (legacy step_import_provenance SHA-256 {old_sha} != live {live_sha})")
                        }
                        _ => format!(" (legacy step_import_provenance SHA-256 {old_sha} lacks material binding)"),
                    })
                    .unwrap_or_default();
                reasons.push(format!(
                    "Linked CAD source '{path_str}' lacks a recorded cryptographic linked_source_sha256 material binding{legacy_prov_note}{live_mat_note}; explicit user confirmation required"
                ));
            } else if let (Some(ref rec_sha), Some(ref live_sha)) =
                (&recorded_source_sha256, &live_source_sha256)
            {
                // 3. Check cryptographic source SHA-256 match
                if !rec_sha.eq_ignore_ascii_case(live_sha) {
                    drift = true;
                    status = LinkedCadSourceStatus::SourceContentChanged;
                    let live_mat_desc = match detected_live_material {
                        Some(m) => format!("live source declares {m:?} ({})", m.name()),
                        None => "live source has no verified material (UnassignedUnknown)".into(),
                    };
                    reasons.push(format!(
                        "Linked CAD source '{path_str}' content changed: recorded SHA-256 {rec_sha} != live SHA-256 {live_sha}; previous material {:?} ({}) invalidated ({live_mat_desc}); explicit user re-confirmation required",
                        self.material,
                        self.material_status.as_str()
                    ));
                }
            }

            // 4. Check sidecar presence, SHA-256, and integrity
            if is_step {
                if live_sidecar_present != recorded_sidecar_present {
                    drift = true;
                    if status == LinkedCadSourceStatus::VerifiedUnchanged {
                        status = LinkedCadSourceStatus::SidecarChangedOrTampered;
                    }
                    let change_lbl = if live_sidecar_present {
                        "added"
                    } else {
                        "removed"
                    };
                    let sc_disp = sidecar_path_opt.as_deref().unwrap_or(".pmi.json");
                    reasons.push(format!(
                        "Companion sidecar '{sc_disp}' was {change_lbl} since material provenance was bound (recorded_present={recorded_sidecar_present}, live_present={live_sidecar_present})"
                    ));
                } else if recorded_sidecar_present
                    && live_sidecar_present
                    && recorded_sidecar_sha256 != live_sidecar_sha256
                {
                    drift = true;
                    if status == LinkedCadSourceStatus::VerifiedUnchanged {
                        status = LinkedCadSourceStatus::SidecarChangedOrTampered;
                    }
                    let sc_disp = sidecar_path_opt.as_deref().unwrap_or(".pmi.json");
                    reasons.push(format!(
                        "Companion sidecar '{sc_disp}' content changed: recorded SHA-256 {} != live SHA-256 {}",
                        recorded_sidecar_sha256.as_deref().unwrap_or("none"),
                        live_sidecar_sha256.as_deref().unwrap_or("none")
                    ));
                }

                if idx == 0
                    && self.material_status == MaterialAssignmentStatus::ImportedSidecarVerified
                {
                    if !live_sidecar_present {
                        drift = true;
                        if status == LinkedCadSourceStatus::VerifiedUnchanged {
                            status = LinkedCadSourceStatus::SidecarChangedOrTampered;
                        }
                        reasons.push(
                            "ImportedSidecarVerified material invalidated: companion .pmi.json sidecar is missing"
                                .into(),
                        );
                    } else if let Some(ref rej) = sidecar_rejection_reason {
                        drift = true;
                        if status == LinkedCadSourceStatus::VerifiedUnchanged {
                            status = LinkedCadSourceStatus::SidecarChangedOrTampered;
                        }
                        reasons.push(format!(
                            "ImportedSidecarVerified material invalidated: sidecar verification failed ({rej})"
                        ));
                    } else if let Some(sc_mat) = live_sidecar_verified_mat {
                        if sc_mat != self.material {
                            drift = true;
                            if status == LinkedCadSourceStatus::VerifiedUnchanged {
                                status = LinkedCadSourceStatus::SidecarChangedOrTampered;
                            }
                            reasons.push(format!(
                                "ImportedSidecarVerified material ({:?}) conflicts with live verified sidecar material ({sc_mat:?})",
                                self.material
                            ));
                        }
                    }
                } else if prior_sidecar_verified {
                    if let Some(ref rej) = sidecar_rejection_reason {
                        drift = true;
                        if status == LinkedCadSourceStatus::VerifiedUnchanged {
                            status = LinkedCadSourceStatus::SidecarChangedOrTampered;
                        }
                        reasons.push(format!(
                            "Previously verified companion .pmi.json sidecar failed integrity verification: {rej}"
                        ));
                    }
                }
            }

            // 5. Defense-in-depth: verify live STEP semantic material agrees when claiming ImportedStepSemanticVerified
            if idx == 0
                && is_step
                && live_source_sha256.is_some()
                && self.material_status == MaterialAssignmentStatus::ImportedStepSemanticVerified
                && detected_live_material != Some(self.material)
            {
                drift = true;
                if status == LinkedCadSourceStatus::VerifiedUnchanged {
                    status = LinkedCadSourceStatus::SourceContentChanged;
                }
                reasons.push(format!(
                    "Document claims ImportedStepSemanticVerified ({:?}) but live STEP '{path_str}' resolves to {:?}",
                    self.material, detected_live_material
                ));
            }

            // 6. Check geometry volume & face-count drift when live build geometry is available
            if let (Some(rec_vol), Some(live_vol)) = (recorded_volume_mm3, live_volume_mm3) {
                let rel_err = ((live_vol - rec_vol) / rec_vol.abs().max(1e-9)).abs();
                if !live_vol.is_finite()
                    || live_vol <= 0.0
                    || rel_err > crate::step_validation::CAXIF_DEFAULT_REL_TOL
                {
                    drift = true;
                    if status == LinkedCadSourceStatus::VerifiedUnchanged {
                        status = LinkedCadSourceStatus::GeometryChanged;
                    }
                    reasons.push(format!(
                        "Linked CAD geometry volume changed for '{path_str}': recorded {rec_vol:.2} mm³ -> live {live_vol:.2} mm³ (rel_err={:.3}%)",
                        rel_err * 100.0
                    ));
                }
            }
            if let (Some(rec_faces), Some(live_faces)) = (recorded_face_count, live_face_count) {
                if live_faces != rec_faces {
                    drift = true;
                    if status == LinkedCadSourceStatus::VerifiedUnchanged {
                        status = LinkedCadSourceStatus::GeometryChanged;
                    }
                    reasons.push(format!(
                        "Linked CAD geometry face count changed for '{path_str}': recorded {rec_faces} -> live {live_faces}"
                    ));
                }
            }

            // 7. Preserve prior unconfirmed drift across save/reload until explicit user re-confirmation
            if prior_drift_unconfirmed {
                drift = true;
                if status == LinkedCadSourceStatus::VerifiedUnchanged {
                    status = LinkedCadSourceStatus::UnboundOrUnconfirmedDrift;
                }
                if reasons.is_empty() {
                    reasons.push(prior_drift_reason.unwrap_or_else(|| {
                        format!(
                            "Prior linked CAD source drift on '{path_str}' remains unconfirmed; explicit user re-confirmation required"
                        )
                    }));
                }
            }

            entries.push(LinkedCadSourceAuditEntry {
                feature_id: *feat_id,
                feature_name: feat_name.clone(),
                source_path: path_str,
                status,
                drift_detected: drift,
                recorded_source_sha256,
                live_source_sha256,
                sidecar_path: sidecar_path_opt,
                recorded_sidecar_present,
                live_sidecar_present,
                recorded_sidecar_sha256,
                live_sidecar_sha256,
                sidecar_rejection_reason,
                recorded_volume_mm3,
                live_volume_mm3,
                recorded_face_count,
                live_face_count,
                detected_live_material,
                detected_live_material_status,
                detected_live_step_material_name,
                detected_live_step_density_g_cm3,
                reasons,
            });
        }

        let drift_detected = entries.iter().any(|e| e.drift_detected);
        let drift_reason = if drift_detected {
            let joined: Vec<String> = entries
                .iter()
                .flat_map(|e| e.reasons.iter().cloned())
                .collect();
            if joined.is_empty() {
                Some("Linked external CAD source provenance drift detected.".into())
            } else {
                Some(joined.join(" | "))
            }
        } else {
            None
        };
        let detected_live_source_sha256 =
            entries.first().and_then(|e| e.live_source_sha256.clone());
        let detected_live_material = entries.first().and_then(|e| e.detected_live_material);
        let effective_material_status = if drift_detected {
            MaterialAssignmentStatus::UnassignedUnknown
        } else {
            self.material_status
        };
        let effective_material_verified = !drift_detected && self.material_status.is_verified();

        LinkedCadSourceAuditReport {
            has_linked_sources: true,
            drift_detected,
            effective_material_status,
            effective_material_verified,
            drift_reason,
            detected_live_source_sha256,
            detected_live_material,
            entries,
        }
    }

    /// Reconciles live external linked CAD sources onto `self.material_status`,
    /// `self.material_provenance`, and `self.step_import_provenance`.
    ///
    /// - For native `.hcad` documents (0 external linked CAD features) or unchanged linked CAD
    ///   sources: performs ZERO mutations (preserving bit-identical `ContentHash`).
    /// - Whenever ANY linked source drifted, went missing, had a changed/tampered sidecar,
    ///   changed geometry, or lacked a cryptographic binding: IMMEDIATELY fails closed by demoting
    ///   `self.material_status` to [`MaterialAssignmentStatus::UnassignedUnknown`], setting
    ///   `source_drift_detected = true` with the exact diagnostic, AND updating stored source
    ///   SHAs so saving `reopened.hcad` NEVER preserves stale pre-swap SHAs or stale verified
    ///   material status!
    pub fn reconcile_linked_cad_sources(
        &mut self,
        build: Option<&RebuildOutput>,
    ) -> LinkedCadSourceAuditReport {
        let report = self.audit_linked_cad_sources(build);
        if !report.has_linked_sources || !report.drift_detected {
            return report;
        }

        let prev_prov = self.material_provenance.clone();
        self.material_status = MaterialAssignmentStatus::UnassignedUnknown;

        let primary = report.entries.first();
        let reason_txt = report.drift_reason.clone().unwrap_or_else(|| {
            "Linked external CAD source drift detected; explicit user re-confirmation required."
                .into()
        });
        let primary_vol = primary.and_then(|e| e.live_volume_mm3).or_else(|| {
            prev_prov
                .as_ref()
                .and_then(|p| p.linked_expected_volume_mm3)
        });
        let primary_faces = primary.and_then(|e| e.live_face_count).or_else(|| {
            prev_prov
                .as_ref()
                .and_then(|p| p.linked_expected_face_count)
        });

        let additional: Vec<LinkedCadSourceBinding> = report
            .entries
            .iter()
            .skip(1)
            .map(|e| LinkedCadSourceBinding {
                feature_id: e.feature_id,
                source_path: e.source_path.clone(),
                source_sha256: e.live_source_sha256.clone(),
                sidecar_path: e.sidecar_path.clone(),
                sidecar_sha256: e.live_sidecar_sha256.clone(),
                sidecar_present: e.live_sidecar_present,
                expected_volume_mm3: e.live_volume_mm3.or(e.recorded_volume_mm3),
                expected_face_count: e.live_face_count.or(e.recorded_face_count),
            })
            .collect();

        self.material_provenance = Some(MaterialProvenanceRecord {
            status: MaterialAssignmentStatus::UnassignedUnknown,
            source_detail: format!("UnassignedUnknown (linked CAD source drift): {reason_txt}"),
            step_material_name: primary.and_then(|e| e.detected_live_step_material_name.clone()),
            step_density_g_cm3: primary.and_then(|e| e.detected_live_step_density_g_cm3),
            sidecar_verified: false,
            sidecar_rejection_reason: primary.and_then(|e| e.sidecar_rejection_reason.clone()),
            linked_source_path: primary.map(|e| e.source_path.clone()),
            linked_source_sha256: primary.and_then(|e| e.live_source_sha256.clone()),
            linked_sidecar_path: primary.and_then(|e| e.sidecar_path.clone()),
            linked_sidecar_sha256: primary.and_then(|e| e.live_sidecar_sha256.clone()),
            linked_sidecar_present: primary.is_some_and(|e| e.live_sidecar_present),
            linked_expected_volume_mm3: primary_vol,
            linked_expected_face_count: primary_faces,
            source_drift_detected: true,
            source_drift_reason: Some(reason_txt),
            detected_live_source_sha256: report.detected_live_source_sha256.clone(),
            detected_live_material: report.detected_live_material,
            additional_linked_sources: additional,
        });

        if let Some(b) = build {
            self.record_step_import_provenance(&b.step_import_reports);
        }
        for entry in &report.entries {
            for prov in &mut self.step_import_provenance {
                if prov.source_path == entry.source_path {
                    prov.source_sha256 = entry.live_source_sha256.clone();
                }
            }
        }

        report
    }

    /// Rebuilds the document and automatically reconciles any linked external CAD source drift
    /// onto `self`, guaranteeing `out.mass_grams == 0.0` whenever drift is detected.
    pub fn rebuild_and_reconcile(
        &mut self,
        linear_deflection: f64,
    ) -> (RebuildOutput, LinkedCadSourceAuditReport) {
        let mut out = self.rebuild(linear_deflection);
        let report = self.reconcile_linked_cad_sources(Some(&out));
        if !report.effective_material_verified {
            out.mass_grams = 0.0;
        }
        (out, report)
    }

    /// Incrementally rebuilds the document using `cache` and automatically reconciles any linked
    /// external CAD source drift onto `self`, guaranteeing `out.mass_grams == 0.0` on drift.
    pub fn rebuild_incremental_and_reconcile(
        &mut self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> (RebuildOutput, LinkedCadSourceAuditReport) {
        let mut out = self.rebuild_incremental(cache, linear_deflection);
        let report = self.reconcile_linked_cad_sources(Some(&out));
        if !report.effective_material_verified {
            out.mass_grams = 0.0;
        }
        (out, report)
    }

    /// Explicit user re-confirmation of refreshed linked external CAD source(s) against `build`.
    ///
    /// - Verifies that every active linked CAD file exists on disk as a regular non-symlink file,
    ///   that `build` produced a valid positive-volume 3D solid, and that `build` matches the
    ///   current live linked source bytes on disk (rejecting stale `RebuildOutput`s).
    /// - Re-binds cryptographic `linked_source_sha256`, `linked_sidecar_sha256`,
    ///   `linked_sidecar_present`, and geometry (`linked_expected_volume_mm3` /
    ///   `linked_expected_face_count`) to the current live files and clears `source_drift_detected`.
    /// - When `explicit_material_override` is `Some(mat)`: applies `ExplicitUserAssigned(mat)`
    ///   bound to the refreshed source snapshot.
    /// - When `explicit_material_override` is `None`: re-evaluates the live STEP ISO 10303
    ///   semantic material / cryptographically verified `.pmi.json` sidecar; FAILS CLOSED (`Err`)
    ///   if the refreshed source has NO verified material or carries a tampered/conflicting
    ///   `.pmi.json` sidecar!
    pub fn confirm_linked_cad_source_refresh(
        &mut self,
        build: &RebuildOutput,
        explicit_material_override: Option<MaterialKind>,
    ) -> Result<LinkedCadSourceAuditReport, String> {
        let active_linked = self.active_linked_cad_features();
        if active_linked.is_empty() {
            if let Some(mat) = explicit_material_override {
                self.assign_material_explicit(mat);
            }
            return Ok(self.audit_linked_cad_sources(Some(build)));
        }

        if build.solid.is_none()
            || !build.mass_props.volume_mm3.is_finite()
            || build.mass_props.volume_mm3 <= 0.0
        {
            let _ = self.reconcile_linked_cad_sources(Some(build));
            return Err(
                "Linked CAD source refresh rejected (fail-closed): RebuildOutput contains no valid positive-volume 3D solid."
                    .into(),
            );
        }

        // Verify every active linked CAD file exists, is readable, and matches `build`'s STEP SHA (if recorded).
        for (fid, _, path) in &active_linked {
            let raw = match read_regular_file_bytes_bounded(path, MAX_LINKED_CAD_FILE_BYTES) {
                Ok(b) => b,
                Err(e) => {
                    let _ = self.reconcile_linked_cad_sources(Some(build));
                    return Err(format!(
                        "Linked CAD source refresh rejected (fail-closed): source '{}' cannot be read ({e}).",
                        path.display()
                    ));
                }
            };
            let live_sha = crate::drawing::sha256_hex(&raw);
            if let Some(rep_sha) = build
                .step_import_reports
                .get(fid)
                .and_then(|r| r.source_sha256.as_deref())
            {
                if !rep_sha.eq_ignore_ascii_case(&live_sha) {
                    let _ = self.reconcile_linked_cad_sources(Some(build));
                    return Err(format!(
                        "Linked CAD source refresh rejected (fail-closed): RebuildOutput is stale for '{}' (build SHA-256 {rep_sha} != live SHA-256 {live_sha}) — rebuild before confirming.",
                        path.display()
                    ));
                }
            }
        }

        let Some((_, _, primary_path)) = active_linked.first() else {
            return Err("No active linked CAD source found.".into());
        };
        let primary_path_owned = primary_path.clone();
        self.record_step_import_provenance(&build.step_import_reports);

        if let Some(override_mat) = explicit_material_override {
            // Update honest geometry provenance for the refreshed source format, then bind explicit user override.
            self.apply_cad_import_provenance(&primary_path_owned, build);
            self.assign_material_explicit_with_build(override_mat, build);
            let report = self.audit_linked_cad_sources(Some(build));
            if report.drift_detected {
                return Err(format!(
                    "Linked CAD source refresh did not clear drift: {}",
                    report
                        .drift_reason
                        .unwrap_or_else(|| "unknown drift".into())
                ));
            }
            return Ok(report);
        }

        // No explicit override: re-evaluate live STEP ISO 10303 semantic material / verified sidecar.
        self.apply_cad_import_provenance(&primary_path_owned, build);

        // Reject tampered/conflicting sidecars fail-closed when confirming without an explicit override!
        let sidecar_rej = self
            .material_provenance
            .as_ref()
            .and_then(|p| p.sidecar_rejection_reason.clone());
        if let Some(ref rej) = sidecar_rej {
            self.material_status = MaterialAssignmentStatus::UnassignedUnknown;
            if let Some(ref mut prov) = self.material_provenance {
                prov.status = MaterialAssignmentStatus::UnassignedUnknown;
                prov.sidecar_verified = false;
                prov.source_drift_detected = true;
                prov.source_drift_reason = Some(format!(
                    "Linked CAD source refresh rejected: companion .pmi.json sidecar failed integrity/consistency verification ({rej})"
                ));
                prov.source_detail = format!(
                    "UnassignedUnknown: linked CAD source refresh failed closed due to rejected sidecar ({rej})"
                );
            }
            return Err(format!(
                "Linked CAD source refresh rejected (fail-closed): companion .pmi.json sidecar failed verification ({rej}); fix/remove sidecar or supply explicit_material_override."
            ));
        }

        if !self.material_status.is_verified() {
            let detail = self
                .material_provenance
                .as_ref()
                .map(|p| p.source_detail.clone())
                .unwrap_or_else(|| "no verified material in refreshed linked CAD source".into());
            if let Some(ref mut prov) = self.material_provenance {
                prov.source_drift_detected = true;
                prov.source_drift_reason = Some(format!(
                    "Linked CAD source refresh failed closed without explicit override: {detail}"
                ));
            }
            return Err(format!(
                "Linked CAD source refresh rejected (fail-closed): refreshed source '{}' has no verified material ({detail}); supply explicit_material_override.",
                primary_path_owned.display()
            ));
        }

        let report = self.audit_linked_cad_sources(Some(build));
        if report.drift_detected || !report.effective_material_verified {
            return Err(format!(
                "Linked CAD source refresh failed post-check: {}",
                report
                    .drift_reason
                    .unwrap_or_else(|| "unverified linked material provenance".into())
            ));
        }
        Ok(report)
    }

    /// Inspects an imported neutral CAD file (`STEP`/`IGES`/`STL`/`BREP`) together with its
    /// rebuilt solid metrics and sets authoritative `geometry_provenance`, `material_status`,
    /// `material_provenance`, and (only when verified!) `material`.
    ///
    /// Precedence for STEP/AP242:
    /// 1. Standard ISO 10303-214 / AP242 semantic material entities (`MATERIAL_DESIGNATION` +
    ///    `MASS_DENSITY_MEASURE`) inside the STEP file itself.
    /// 2. Cryptographically (`step_sha256`) and geometrically (`volume_mm3` + `face_count`)
    ///    verified `.pmi.json` sidecar (NEVER allowed to override verified STEP semantic material
    ///    or contradict STEP material declarations!).
    /// 3. Fail closed to [`MaterialAssignmentStatus::UnassignedUnknown`] (NEVER silently Steel!).
    pub fn apply_cad_import_provenance(&mut self, path: &Path, build: &RebuildOutput) {
        let orig_path = path.display().to_string();
        let ext = path
            .extension()
            .and_then(|e| e.to_str())
            .map(|e| e.trim().to_ascii_lowercase())
            .unwrap_or_default();

        let active_linked = self.active_linked_cad_features();
        let primary_fid = active_linked.first().map(|(fid, _, _)| *fid);
        let (expected_vol, expected_faces) = if let Some(fid) = primary_fid {
            self.extract_linked_source_geometry(
                fid,
                build.solid.is_some(),
                build.mass_props,
                &build.step_import_reports,
            )
        } else {
            let v = (build.solid.is_some()
                && build.mass_props.volume_mm3.is_finite()
                && build.mass_props.volume_mm3 > 0.0)
                .then_some(build.mass_props.volume_mm3);
            let fc = (build.solid.is_some() && build.mass_props.num_faces > 0)
                .then_some(build.mass_props.num_faces);
            (v, fc)
        };
        let additional_linked = if active_linked.len() > 1 {
            self.capture_additional_linked_bindings(
                &active_linked[1..],
                Some((
                    build.solid.is_some(),
                    build.mass_props,
                    &build.step_import_reports,
                )),
                self.material_provenance.as_ref(),
            )
        } else {
            Vec::new()
        };

        let raw_bytes = read_regular_file_bytes_bounded(path, MAX_LINKED_CAD_FILE_BYTES).ok();
        let actual_sha256 = raw_bytes.as_deref().map(crate::drawing::sha256_hex);

        match ext.as_str() {
            "step" | "stp" => {
                let step_txt = raw_bytes
                    .as_deref()
                    .map(|b| String::from_utf8_lossy(b).into_owned())
                    .unwrap_or_default();
                let sem = crate::step_validation::parse_step_semantic_material(&step_txt);
                let neutral_fmt = if sem.is_ap242 {
                    NeutralCadFormat::StepAp242
                } else {
                    NeutralCadFormat::Step
                };
                self.geometry_provenance = GeometrySourceProvenance::ImportedNeutralBRep {
                    format: neutral_fmt,
                    original_path: orig_path.clone(),
                    has_native_feature_history: false,
                    format_limitations: vec![
                        "STEP (ISO 10303) transfers exact B-Rep geometry (and optional AP242 PMI / semantic material), not native parametric Hainbuch sketch/feature history.".into(),
                    ],
                };

                let sc_probe = probe_step_sidecar(path);
                let sidecar_path_str = sc_probe.path.display().to_string();
                let sidecar_check = if let Some(ref sha) = actual_sha256 {
                    crate::step_validation::verify_step_material_sidecar(
                        &sc_probe.path,
                        sha,
                        build.mass_props.volume_mm3,
                        build.mass_props.num_faces,
                    )
                } else {
                    crate::step_validation::StepSidecarMaterialCheck::NotPresent
                };

                if let Some(step_mat) = sem.resolved_material {
                    // Verified ISO 10303 semantic material inside STEP ALWAYS takes precedence!
                    // Still audit any present sidecar so tampered/conflicting sidecars are surfaced.
                    let (sidecar_verified, sidecar_rejection_reason) = match sidecar_check {
                        crate::step_validation::StepSidecarMaterialCheck::NotPresent => {
                            (false, None)
                        }
                        crate::step_validation::StepSidecarMaterialCheck::Verified {
                            material: sidecar_mat,
                            ..
                        } => {
                            if sidecar_mat == step_mat {
                                (true, None)
                            } else {
                                (
                                    false,
                                    Some(format!(
                                        "Sidecar material ({sidecar_mat:?}) conflicts with verified ISO 10303 STEP semantic material ({step_mat:?}); STEP semantic material retained."
                                    )),
                                )
                            }
                        }
                        crate::step_validation::StepSidecarMaterialCheck::Rejected { reason } => {
                            (false, Some(reason))
                        }
                    };
                    self.material = step_mat;
                    self.material_status = MaterialAssignmentStatus::ImportedStepSemanticVerified;
                    self.material_provenance = Some(MaterialProvenanceRecord {
                        status: MaterialAssignmentStatus::ImportedStepSemanticVerified,
                        source_detail: format!(
                            "Verified ISO 10303-214/AP242 semantic material '{}' (density: {} g/cm³)",
                            sem.primary_material_name
                                .as_deref()
                                .unwrap_or_else(|| step_mat.step_designation()),
                            sem.density_g_cm3
                                .map(|d| format!("{d:.4}"))
                                .unwrap_or_else(|| format!("{:.2} [from designation]", step_mat.density_g_cm3()))
                        ),
                        step_material_name: sem.primary_material_name,
                        step_density_g_cm3: sem.density_g_cm3,
                        sidecar_verified,
                        sidecar_rejection_reason,
                        linked_source_path: Some(orig_path),
                        linked_source_sha256: actual_sha256,
                        linked_sidecar_path: Some(sidecar_path_str),
                        linked_sidecar_sha256: sc_probe.sha256,
                        linked_sidecar_present: sc_probe.present,
                        linked_expected_volume_mm3: expected_vol,
                        linked_expected_face_count: expected_faces,
                        source_drift_detected: false,
                        source_drift_reason: None,
                        detected_live_source_sha256: None,
                        detected_live_material: None,
                        additional_linked_sources: additional_linked,
                    });
                } else {
                    // No verified STEP semantic material -> check verified sidecar ONLY if STEP
                    // did not declare a conflicting/unrecognized semantic material!
                    match sidecar_check {
                        crate::step_validation::StepSidecarMaterialCheck::Verified {
                            material: sidecar_mat,
                            ..
                        } if !sem.found_semantic_entities => {
                            self.material = sidecar_mat;
                            self.material_status =
                                MaterialAssignmentStatus::ImportedSidecarVerified;
                            self.material_provenance = Some(MaterialProvenanceRecord {
                                status: MaterialAssignmentStatus::ImportedSidecarVerified,
                                source_detail: format!(
                                    "Verified cryptographic (step_sha256) + geometric (volume/faces) .pmi.json sidecar material: {}",
                                    sidecar_mat.name()
                                ),
                                step_material_name: None,
                                step_density_g_cm3: Some(sidecar_mat.density_g_cm3()),
                                sidecar_verified: true,
                                sidecar_rejection_reason: None,
                                linked_source_path: Some(orig_path),
                                linked_source_sha256: actual_sha256,
                                linked_sidecar_path: Some(sidecar_path_str),
                                linked_sidecar_sha256: sc_probe.sha256,
                                linked_sidecar_present: sc_probe.present,
                                linked_expected_volume_mm3: expected_vol,
                                linked_expected_face_count: expected_faces,
                                source_drift_detected: false,
                                source_drift_reason: None,
                                detected_live_source_sha256: None,
                                detected_live_material: None,
                                additional_linked_sources: additional_linked,
                            });
                        }
                        crate::step_validation::StepSidecarMaterialCheck::Verified {
                            material: sidecar_mat,
                            ..
                        } => {
                            let reason = format!(
                                "Sidecar material ({sidecar_mat:?}) rejected because STEP file itself contained unresolved/conflicting ISO 10303 material entities ({})",
                                sem.warnings
                                    .iter()
                                    .chain(sem.unit_errors.iter())
                                    .cloned()
                                    .collect::<Vec<_>>()
                                    .join("; ")
                            );
                            self.material_status = MaterialAssignmentStatus::UnassignedUnknown;
                            self.material_provenance = Some(MaterialProvenanceRecord {
                                status: MaterialAssignmentStatus::UnassignedUnknown,
                                source_detail: format!(
                                    "UnassignedUnknown: STEP semantic material could not be verified ({reason})"
                                ),
                                step_material_name: sem.primary_material_name,
                                step_density_g_cm3: sem.density_g_cm3,
                                sidecar_verified: false,
                                sidecar_rejection_reason: Some(reason),
                                linked_source_path: Some(orig_path),
                                linked_source_sha256: actual_sha256,
                                linked_sidecar_path: Some(sidecar_path_str),
                                linked_sidecar_sha256: sc_probe.sha256,
                                linked_sidecar_present: sc_probe.present,
                                linked_expected_volume_mm3: expected_vol,
                                linked_expected_face_count: expected_faces,
                                source_drift_detected: false,
                                source_drift_reason: None,
                                detected_live_source_sha256: None,
                                detected_live_material: None,
                                additional_linked_sources: additional_linked,
                            });
                        }
                        crate::step_validation::StepSidecarMaterialCheck::Rejected { reason } => {
                            self.material_status = MaterialAssignmentStatus::UnassignedUnknown;
                            self.material_provenance = Some(MaterialProvenanceRecord {
                                status: MaterialAssignmentStatus::UnassignedUnknown,
                                source_detail: format!(
                                    "UnassignedUnknown: no verified ISO 10303 STEP semantic material and sidecar rejected ({reason})"
                                ),
                                step_material_name: sem.primary_material_name,
                                step_density_g_cm3: sem.density_g_cm3,
                                sidecar_verified: false,
                                sidecar_rejection_reason: Some(reason),
                                linked_source_path: Some(orig_path),
                                linked_source_sha256: actual_sha256,
                                linked_sidecar_path: Some(sidecar_path_str),
                                linked_sidecar_sha256: sc_probe.sha256,
                                linked_sidecar_present: sc_probe.present,
                                linked_expected_volume_mm3: expected_vol,
                                linked_expected_face_count: expected_faces,
                                source_drift_detected: false,
                                source_drift_reason: None,
                                detected_live_source_sha256: None,
                                detected_live_material: None,
                                additional_linked_sources: additional_linked,
                            });
                        }
                        crate::step_validation::StepSidecarMaterialCheck::NotPresent => {
                            let extra = sem
                                .warnings
                                .iter()
                                .chain(sem.unit_errors.iter())
                                .cloned()
                                .collect::<Vec<_>>()
                                .join("; ");
                            let detail = if extra.is_empty() {
                                "UnassignedUnknown: imported STEP file contains no ISO 10303 semantic material entities and no verified sidecar; explicit user material assignment required.".to_string()
                            } else {
                                format!("UnassignedUnknown: STEP semantic material not verified ({extra})")
                            };
                            self.material_status = MaterialAssignmentStatus::UnassignedUnknown;
                            self.material_provenance = Some(MaterialProvenanceRecord {
                                status: MaterialAssignmentStatus::UnassignedUnknown,
                                source_detail: detail,
                                step_material_name: sem.primary_material_name,
                                step_density_g_cm3: sem.density_g_cm3,
                                sidecar_verified: false,
                                sidecar_rejection_reason: None,
                                linked_source_path: Some(orig_path),
                                linked_source_sha256: actual_sha256,
                                linked_sidecar_path: Some(sidecar_path_str),
                                linked_sidecar_sha256: sc_probe.sha256,
                                linked_sidecar_present: sc_probe.present,
                                linked_expected_volume_mm3: expected_vol,
                                linked_expected_face_count: expected_faces,
                                source_drift_detected: false,
                                source_drift_reason: None,
                                detected_live_source_sha256: None,
                                detected_live_material: None,
                                additional_linked_sources: additional_linked,
                            });
                        }
                    }
                }
            }
            "stl" => {
                let tri_faces = build.mass_props.num_faces as usize;
                self.geometry_provenance = GeometrySourceProvenance::ImportedFacetedMesh {
                    format: NeutralCadFormat::Stl,
                    original_path: orig_path.clone(),
                    triangle_face_count: tri_faces,
                    has_native_feature_history: false,
                    is_faceted_mesh: true,
                    format_limitations: vec![
                        "STL represents geometry solely as faceted planar triangles (approximate tessellation, not an analytic parametric B-Rep).".into(),
                        "No native parametric feature history, no analytic cylinders/fillets/chamfers, and no engineering material metadata survive STL interchange.".into(),
                        "Analytic FeatureWorks recognition is blocked on faceted STL meshes (FacetedMeshNotAnalyticBRep) to prevent hallucinated chamfers or features.".into(),
                    ],
                };
                self.material_status = MaterialAssignmentStatus::UnassignedUnknown;
                self.material_provenance = Some(MaterialProvenanceRecord {
                    status: MaterialAssignmentStatus::UnassignedUnknown,
                    source_detail: "UnassignedUnknown: STL faceted mesh format carries no engineering material or density metadata; explicit user material assignment required.".into(),
                    linked_source_path: Some(orig_path),
                    linked_source_sha256: actual_sha256,
                    linked_expected_volume_mm3: expected_vol,
                    linked_expected_face_count: expected_faces,
                    additional_linked_sources: additional_linked,
                    ..MaterialProvenanceRecord::default()
                });
            }
            "iges" | "igs" => {
                self.geometry_provenance = GeometrySourceProvenance::ImportedNeutralBRep {
                    format: NeutralCadFormat::Iges,
                    original_path: orig_path.clone(),
                    has_native_feature_history: false,
                    format_limitations: vec![
                        "IGES 5.3 is a geometry-only neutral interchange format without native parametric feature history or verified engineering material metadata.".into(),
                        "OCCT IGES trimmed-surface export (Type 144) represents analytic cylinders, cones, and tori as Type 120 Surfaces of Revolution, which loses analytic surface classification for FeatureWorks and uses parametric quadrature in BRepGProp volume/CoM integration.".into(),
                    ],
                };
                self.material_status = MaterialAssignmentStatus::UnassignedUnknown;
                self.material_provenance = Some(MaterialProvenanceRecord {
                    status: MaterialAssignmentStatus::UnassignedUnknown,
                    source_detail: "UnassignedUnknown: IGES 5.3 interchange format carries no verified engineering material or density metadata; explicit user material assignment required.".into(),
                    linked_source_path: Some(orig_path),
                    linked_source_sha256: actual_sha256,
                    linked_expected_volume_mm3: expected_vol,
                    linked_expected_face_count: expected_faces,
                    additional_linked_sources: additional_linked,
                    ..MaterialProvenanceRecord::default()
                });
            }
            "brep" | "brp" => {
                self.geometry_provenance = GeometrySourceProvenance::ImportedNeutralBRep {
                    format: NeutralCadFormat::Brep,
                    original_path: orig_path.clone(),
                    has_native_feature_history: false,
                    format_limitations: vec![
                        "OpenCASCADE native BREP carries exact B-Rep geometry only without parametric feature history or engineering material metadata.".into(),
                    ],
                };
                self.material_status = MaterialAssignmentStatus::UnassignedUnknown;
                self.material_provenance = Some(MaterialProvenanceRecord {
                    status: MaterialAssignmentStatus::UnassignedUnknown,
                    source_detail: "UnassignedUnknown: BREP geometry file carries no engineering material metadata; explicit user material assignment required.".into(),
                    linked_source_path: Some(orig_path),
                    linked_source_sha256: actual_sha256,
                    linked_expected_volume_mm3: expected_vol,
                    linked_expected_face_count: expected_faces,
                    additional_linked_sources: additional_linked,
                    ..MaterialProvenanceRecord::default()
                });
            }
            _ => {
                self.material_status = MaterialAssignmentStatus::UnassignedUnknown;
                self.material_provenance = Some(MaterialProvenanceRecord {
                    status: MaterialAssignmentStatus::UnassignedUnknown,
                    source_detail:
                        "UnassignedUnknown: imported CAD file has no verified material provenance."
                            .into(),
                    linked_source_path: Some(orig_path),
                    linked_source_sha256: actual_sha256,
                    linked_expected_volume_mm3: expected_vol,
                    linked_expected_face_count: expected_faces,
                    additional_linked_sources: additional_linked,
                    ..MaterialProvenanceRecord::default()
                });
            }
        }
    }

    /// Canonical one-shot importer for neutral CAD files (`.step`/`.stp`/`.iges`/`.igs`/`.stl`/
    /// `.brep`/`.brp`):
    /// - Rebuilds the imported solid through OpenCASCADE.
    /// - Records STEP supplemental-surface provenance (`step_import_provenance`).
    /// - Resolves ISO 10303-214/AP242 semantic material (first) and strictly verified `.pmi.json`
    ///   sidecar (second), failing closed to [`MaterialAssignmentStatus::UnassignedUnknown`] when
    ///   no verified material exists (NEVER silently defaulting to Steel!).
    /// - Records honest [`GeometrySourceProvenance`] (`ImportedNeutralBRep` vs `ImportedFacetedMesh`).
    /// - Hydrates ISO 10303-242 semantic PMI when present on STEP files.
    pub fn import_from_cad_file(
        path: &Path,
        linear_deflection: f64,
    ) -> Result<(Self, RebuildOutput), String> {
        if !path.is_file() {
            return Err(format!("CAD-Datei nicht gefunden: {}", path.display()));
        }
        let stem = path
            .file_stem()
            .and_then(|s| s.to_str())
            .filter(|s| !s.is_empty())
            .unwrap_or("ImportedCAD");
        let mut doc = Self::empty(stem);
        // Fail closed upfront until verified material provenance is confirmed!
        doc.material_status = MaterialAssignmentStatus::UnassignedUnknown;
        doc.push_feature(
            format!("CAD_Import_{stem}"),
            FeatureKind::ImportedStep {
                path: path.to_path_buf(),
            },
        );
        let mut build = doc.rebuild(linear_deflection);
        if build.solid.is_none() {
            let errs: Vec<String> = build
                .diagnostics
                .iter()
                .map(|d| d.message.clone())
                .collect();
            return Err(format!(
                "CAD-Import '{}' lieferte keinen gueltigen 3D-Koerper ({})",
                path.display(),
                errs.join("; ")
            ));
        }
        doc.record_step_import_provenance(&build.step_import_reports);
        doc.apply_cad_import_provenance(path, &build);
        build.mass_grams = if doc.has_verified_material() {
            (build.mass_props.volume_mm3 / 1000.0) * doc.material.density_g_cm3()
        } else {
            0.0
        };
        let is_step = path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp"));
        if is_step {
            let _ = doc.hydrate_step_semantic_pmi(path, &build.mesh, &build.tnp_registry);
        }
        let is_iges = path
            .extension()
            .and_then(|e| e.to_str())
            .is_some_and(|e| e.eq_ignore_ascii_case("iges") || e.eq_ignore_ascii_case("igs"));
        if is_iges {
            let loss_report = assess_neutral_import_loss(&doc, path, Some(&build));
            let fid = doc.features.first().map(|f| f.id).unwrap_or(1);
            for warn_msg in loss_report.warnings {
                build
                    .diagnostics
                    .push(crate::eval::FeatureDiagnostic::warning(
                        fid,
                        crate::eval::DiagCode::Kernel,
                        warn_msg,
                    ));
            }
        }
        Ok((doc, build))
    }

    /// Binds exact OCCT `BRepTools_History` TNP face keys to a downstream feature (`SketchOnFace`,
    /// `Shell`, `MoveFace`, `DeleteFace`, `SplitFace`, `ThickenSurface`).
    pub fn bind_tnp_faces(&mut self, feat_id: FeatureId, keys: Vec<crate::tnp::TnpFaceKey>) {
        if keys.is_empty() {
            self.tnp_face_refs.remove(&feat_id);
        } else {
            self.tnp_face_refs.insert(feat_id, keys);
        }
    }

    /// Binds exact OCCT `BRepTools_History` TNP edge keys to a downstream feature (`Fillet`,
    /// `Chamfer`, `AsymmetricChamfer`).
    pub fn bind_tnp_edges(&mut self, feat_id: FeatureId, keys: Vec<crate::tnp::TnpEdgeKey>) {
        if keys.is_empty() {
            self.tnp_edge_refs.remove(&feat_id);
        } else {
            self.tnp_edge_refs.insert(feat_id, keys);
        }
    }

    /// Synchronizes all PMI datum and GD&T face bindings against the current rebuilt `mesh` and
    /// `tnp_registry`:
    /// - Re-resolves persistent `tnp_face_key` (`ExactOne`) to the live `target_face_id` and
    ///   refreshes `target_face_signature` (clearing stale `target_face_id` if the face vanished or
    ///   split ambiguously).
    /// - Upgrades bare numeric `target_face_id` bindings to persistent `tnp_face_key` +
    ///   `target_face_signature` when valid, or clears `target_face_id` if an existing signature no
    ///   longer matches the live face.
    pub fn sync_pmi_bindings(&mut self, mesh: &RenderMesh, tnp_registry: &crate::tnp::TnpRegistry) {
        let char_len = if tnp_registry.characteristic_length_mm.is_finite()
            && tnp_registry.characteristic_length_mm > 1e-6
        {
            tnp_registry.characteristic_length_mm
        } else {
            100.0
        };
        let sync_one = |target_face_id: &mut Option<u32>,
                        tnp_face_key: &mut Option<crate::tnp::TnpFaceKey>,
                        target_face_signature: &mut Option<FaceSignature>| {
            if let Some(ref tk) = *tnp_face_key {
                match tnp_registry
                    .resolve_face_with_policy(tk, crate::tnp::TnpResolutionPolicy::ExactOne)
                {
                    crate::tnp::TnpResolutionOutcome::Resolved(hits) if hits.len() == 1 => {
                        let fid = hits[0];
                        *target_face_id = Some(fid);
                        if let Some(f) = mesh.faces.iter().find(|f| f.id == fid) {
                            *target_face_signature = Some(FaceSignature::from(f));
                        }
                    }
                    _ => {
                        *target_face_id = None;
                    }
                }
            } else if let Some(fid) = *target_face_id {
                if let Some(f) = mesh.faces.iter().find(|f| f.id == fid) {
                    let sig_ok = target_face_signature
                        .as_ref()
                        .is_none_or(|sig| sig.matches_live_face(f, char_len));
                    if sig_ok {
                        if let Some(tk) = tnp_registry.face_id_to_key.get(&fid) {
                            *tnp_face_key = Some(tk.clone());
                        }
                        *target_face_signature = Some(FaceSignature::from(f));
                    } else {
                        // Stale numeric face ID after geometry edit — clear so it can never hijack!
                        *target_face_id = None;
                    }
                } else {
                    *target_face_id = None;
                }
            }
        };
        for dt in &mut self.pmi_datums {
            sync_one(
                &mut dt.target_face_id,
                &mut dt.tnp_face_key,
                &mut dt.target_face_signature,
            );
        }
        for scope in &mut self.pmi_datum_scopes {
            for fb in &mut scope.member_faces {
                sync_one(
                    &mut fb.target_face_id,
                    &mut fb.tnp_face_key,
                    &mut fb.target_face_signature,
                );
            }
            scope.resolved_members = scope
                .member_faces
                .iter()
                .filter(|fb| fb.target_face_id.is_some())
                .count();
        }
        for g in &mut self.pmi_gdt {
            sync_one(
                &mut g.target_face_id,
                &mut g.tnp_face_key,
                &mut g.target_face_signature,
            );
        }
        for scope in &mut self.pmi_gdt_scopes {
            for fb in &mut scope.member_faces {
                sync_one(
                    &mut fb.target_face_id,
                    &mut fb.tnp_face_key,
                    &mut fb.target_face_signature,
                );
            }
            scope.resolved_members = scope
                .member_faces
                .iter()
                .filter(|fb| fb.target_face_id.is_some())
                .count();
        }
        for dim in &mut self.pmi_dimensions {
            sync_one(
                &mut dim.target_face_id,
                &mut dim.tnp_face_key,
                &mut dim.target_face_signature,
            );
            for fb in &mut dim.target_faces {
                sync_one(
                    &mut fb.target_face_id,
                    &mut fb.tnp_face_key,
                    &mut fb.target_face_signature,
                );
            }
            for fb in &mut dim.secondary_faces {
                sync_one(
                    &mut fb.target_face_id,
                    &mut fb.tnp_face_key,
                    &mut fb.target_face_signature,
                );
            }
        }
        for tb in &mut self.pmi_tolerance_bindings {
            let mut dummy_sig = None;
            sync_one(
                &mut tb.binding_target.face_id,
                &mut tb.binding_target.tnp_face_key,
                &mut dummy_sig,
            );
        }
    }

    /// Binds a typed dimensional / ISO 286 tolerance in `pmi_dimensions` + `pmi_tolerance_bindings`
    /// with explicit CAD target references (`spec_id`, `case_id`, face/TNP key, units, provenance).
    /// Returns the assigned `step_entity_id`.
    #[allow(clippy::too_many_arguments)]
    pub fn bind_pmi_dimension_tolerance(
        &mut self,
        spec_id: impl Into<String>,
        case_id: Option<String>,
        name: impl Into<String>,
        category: crate::tolerance_scan::ToleranceCategory,
        nominal_mm: f64,
        lower_tol_mm: f64,
        upper_tol_mm: f64,
        candidate_wider_tol_mm: Option<f64>,
        iso286_designation: Option<String>,
        feature_id: Option<u32>,
        face_id: Option<u32>,
        tnp_face_key: Option<crate::tnp::TnpFaceKey>,
        target_face_signature: Option<FaceSignature>,
        provenance_note: impl Into<String>,
    ) -> u64 {
        let spec_id_str = spec_id.into();
        let name_str = name.into();
        let step_entity_id = self
            .pmi_tolerance_bindings
            .iter()
            .find(|b| b.spec_id == spec_id_str)
            .and_then(|b| b.binding_target.pmi_dimension_entity_id)
            .unwrap_or_else(|| {
                self.pmi_dimensions
                    .iter()
                    .map(|d| d.step_entity_id)
                    .max()
                    .unwrap_or(90_000)
                    .saturating_add(1)
            });
        let iso_suffix = iso286_designation
            .as_deref()
            .filter(|s| !s.trim().is_empty())
            .map(|s| format!(" {}", s.trim()))
            .unwrap_or_default();
        let prefix = if name_str.eq_ignore_ascii_case("diameter") {
            "Ø"
        } else if name_str.eq_ignore_ascii_case("radius") {
            "R"
        } else {
            ""
        };
        let formatted_si =
            format!("{prefix}{nominal_mm:.3}{iso_suffix} {upper_tol_mm:+.4}/{lower_tol_mm:+.4} mm");
        let new_dim = crate::step_validation::HydratedStepDimension {
            step_entity_id,
            kind: crate::step_validation::StepPmiDimensionKind::Size,
            name: name_str.clone(),
            is_angular: false,
            source_unit_name: "mm".into(),
            nominal_si: Some(nominal_mm),
            lower_tol_si: Some(lower_tol_mm),
            upper_tol_si: Some(upper_tol_mm),
            lower_limit_si: None,
            upper_limit_si: None,
            formatted_si,
            target_face_id: face_id,
            tnp_face_key: tnp_face_key.clone(),
            target_face_signature,
            target_faces: Vec::new(),
            secondary_faces: Vec::new(),
        };
        if let Some(existing) = self
            .pmi_dimensions
            .iter_mut()
            .find(|d| d.step_entity_id == step_entity_id)
        {
            *existing = new_dim;
        } else {
            self.pmi_dimensions.push(new_dim);
        }

        let provenance = if iso286_designation
            .as_deref()
            .is_some_and(|s| !s.trim().is_empty())
        {
            crate::tolerance_scan::ToleranceSpecProvenance::BoundIso286Fit
        } else if face_id.is_some() || tnp_face_key.is_some() || feature_id.is_some() {
            crate::tolerance_scan::ToleranceSpecProvenance::BoundPmiDimension
        } else {
            crate::tolerance_scan::ToleranceSpecProvenance::UnknownUnbound
        };
        let binding = crate::tolerance_scan::PmiToleranceBinding {
            spec_id: spec_id_str.clone(),
            case_id: case_id.clone(),
            display_name: name_str,
            category,
            unit: "mm".into(),
            provenance,
            binding_target: crate::tolerance_scan::ToleranceBindingTarget {
                spec_id: Some(spec_id_str.clone()),
                case_id,
                part_id: Some(self.name.clone()),
                component_id: None,
                feature_id,
                face_id,
                tnp_face_key,
                pmi_dimension_entity_id: Some(step_entity_id),
                pmi_gdt_index: None,
                assembly_mate_id: None,
                iso286_designation,
            },
            candidate_wider_tol: candidate_wider_tol_mm,
            estimated_cost_saving_pct: None,
            provenance_note: provenance_note.into(),
        };
        if let Some(existing) = self
            .pmi_tolerance_bindings
            .iter_mut()
            .find(|b| b.spec_id == spec_id_str)
        {
            *existing = binding;
        } else {
            self.pmi_tolerance_bindings.push(binding);
        }
        step_entity_id
    }

    /// Binds a typed ISO 1101 GD&T tolerance in `pmi_gdt` + `pmi_tolerance_bindings` with explicit
    /// CAD target references (`spec_id`, `case_id`, face/TNP key). Returns the `pmi_gdt` index.
    #[allow(clippy::too_many_arguments)]
    pub fn bind_pmi_gdt_tolerance(
        &mut self,
        spec_id: impl Into<String>,
        case_id: Option<String>,
        display_name: impl Into<String>,
        category: crate::tolerance_scan::ToleranceCategory,
        symbol: crate::drawing::GdtSymbol,
        tolerance_mm: f64,
        datum: impl Into<String>,
        candidate_wider_tol_mm: Option<f64>,
        feature_id: Option<u32>,
        face_id: Option<u32>,
        tnp_face_key: Option<crate::tnp::TnpFaceKey>,
        target_face_signature: Option<FaceSignature>,
        provenance_note: impl Into<String>,
    ) -> usize {
        let spec_id_str = spec_id.into();
        let name_str = display_name.into();
        let note_str = provenance_note.into();
        let callout = crate::drawing::GdtCallout {
            symbol,
            tolerance_mm,
            datum: datum.into(),
            note: if note_str.trim().is_empty() {
                name_str.clone()
            } else {
                note_str.clone()
            },
            target_face_id: face_id,
            tnp_face_key: tnp_face_key.clone(),
            target_face_signature,
        };
        let gdt_index = if let Some(idx) = self
            .pmi_tolerance_bindings
            .iter()
            .find(|b| b.spec_id == spec_id_str)
            .and_then(|b| b.binding_target.pmi_gdt_index)
            .filter(|&i| i < self.pmi_gdt.len())
        {
            self.pmi_gdt[idx] = callout;
            idx
        } else {
            let idx = self.pmi_gdt.len();
            self.pmi_gdt.push(callout);
            idx
        };

        let provenance = if face_id.is_some() || tnp_face_key.is_some() || feature_id.is_some() {
            crate::tolerance_scan::ToleranceSpecProvenance::BoundPmiGdt
        } else {
            crate::tolerance_scan::ToleranceSpecProvenance::UnknownUnbound
        };
        let binding = crate::tolerance_scan::PmiToleranceBinding {
            spec_id: spec_id_str.clone(),
            case_id: case_id.clone(),
            display_name: name_str,
            category,
            unit: "mm".into(),
            provenance,
            binding_target: crate::tolerance_scan::ToleranceBindingTarget {
                spec_id: Some(spec_id_str.clone()),
                case_id,
                part_id: Some(self.name.clone()),
                component_id: None,
                feature_id,
                face_id,
                tnp_face_key,
                pmi_dimension_entity_id: None,
                pmi_gdt_index: Some(gdt_index),
                assembly_mate_id: None,
                iso286_designation: None,
            },
            candidate_wider_tol: candidate_wider_tol_mm,
            estimated_cost_saving_pct: None,
            provenance_note: note_str,
        };
        if let Some(existing) = self
            .pmi_tolerance_bindings
            .iter_mut()
            .find(|b| b.spec_id == spec_id_str)
        {
            *existing = binding;
        } else {
            self.pmi_tolerance_bindings.push(binding);
        }
        gdt_index
    }

    /// Records persistent STEP import geometry provenance (including SHA-256, separated
    /// supplemental `'Fill.1'` shell counts/names/area/bbox, `supplemental_geometry_omitted_from_primary_solid`,
    /// and embedded BREP payload when compact) directly from [`crate::RebuildOutput::step_import_reports`].
    pub fn record_step_import_provenance(
        &mut self,
        reports: &HashMap<FeatureId, crate::step_validation::StepImportEvaluationReport>,
    ) {
        let mut keys: Vec<FeatureId> = reports.keys().copied().collect();
        keys.sort_unstable();
        for fid in keys {
            if let Some(rep) = reports.get(&fid) {
                let prov = rep.to_supplemental_provenance();
                if let Some(existing) = self
                    .step_import_provenance
                    .iter_mut()
                    .find(|p| p.source_path == prov.source_path)
                {
                    *existing = prov;
                } else {
                    self.step_import_provenance.push(prov);
                }
            }
        }
    }

    /// Inspects a STEP file directly and records its [`crate::step_validation::StepImportSupplementalProvenance`]
    /// on this document if not already recorded (useful for UI controllers that do not retain
    /// [`crate::RebuildOutput::step_import_reports`]).
    pub fn record_step_import_provenance_from_file(&mut self, path: &Path) {
        let path_str = path.display().to_string();
        if self
            .step_import_provenance
            .iter()
            .any(|p| p.source_path == path_str)
        {
            return;
        }
        let Ok(out) = BrepSolid::import_step_classified_with_supplemental(path) else {
            return;
        };
        let source_sha256 = std::fs::read(path)
            .ok()
            .map(|b| crate::drawing::sha256_hex(&b));
        let (preview_tris, brep_ascii) = match out.supplemental_shape.as_ref() {
            Some(supp) => {
                let tris = supp.tessellate(0.5, 0.35).indices.len() / 3;
                let brep = supp.brep_ascii().ok().filter(|s| {
                    s.len() <= crate::step_validation::MAX_PERSISTED_SUPPLEMENTAL_BREP_BYTES
                });
                (tris, brep)
            }
            None => (0, None),
        };
        let cls = out.classification;
        self.step_import_provenance.push(
            crate::step_validation::StepImportSupplementalProvenance {
                source_path: path_str,
                source_sha256,
                classification: cls.mixed_geometry_classification,
                supplemental_geometry_omitted_from_primary_solid: cls
                    .supplemental_geometry_omitted_from_primary_solid,
                supplemental_shell_count: cls.supplemental_shell_count,
                supplemental_open_shell_count: cls.supplemental_open_shell_count,
                supplemental_closed_shell_count: cls.supplemental_closed_shell_count,
                supplemental_face_count: cls.supplemental_face_count,
                supplemental_area_mm2: cls.supplemental_area_mm2,
                supplemental_entity_names: cls.supplemental_entity_names,
                supplemental_bbox_min_mm: cls.supplemental_bbox_min_mm,
                supplemental_bbox_max_mm: cls.supplemental_bbox_max_mm,
                supplemental_preview_triangle_count: preview_tris,
                supplemental_brep_ascii: brep_ascii,
                ambiguity_reasons: cls.ambiguity_reasons,
            },
        );
    }

    /// Hydrates ISO 10303-242 semantic PMI from a STEP file directly into this `PartDocument`
    /// (`pmi_datums`, `pmi_gdt`, `pmi_gdt_modifiers`, `pmi_dimensions`, `pmi_unsupported_or_complex`,
    /// `pmi_hydration_report`, and `step_import_provenance`), resolving every target face via 3D
    /// geometric correspondence and persistent TNP keys (`sync_pmi_bindings`). Reuses
    /// `parse_step_ap242_semantic_pmi` + `inspect_step_xcaf_pmi` with strict SI (`mm` / `rad`)
    /// conversion and fail-closed handling of unsupported/complex modifiers.
    pub fn hydrate_step_semantic_pmi(
        &mut self,
        path: &Path,
        mesh: &RenderMesh,
        tnp_registry: &crate::tnp::TnpRegistry,
    ) -> Result<crate::step_validation::StepPmiHydrationReport, String> {
        let hydrated =
            crate::step_validation::hydrate_step_semantic_pmi_file(path, mesh, tnp_registry)?;
        let mut existing_datum_letters: HashSet<String> = self
            .pmi_datums
            .iter()
            .map(|d| d.letter.trim().to_uppercase())
            .collect();
        let mut added_datum_letters: HashSet<String> = HashSet::new();
        for dt in hydrated.datums {
            let key = dt.letter.trim().to_uppercase();
            if existing_datum_letters.insert(key.clone()) {
                added_datum_letters.insert(key);
                self.pmi_datums.push(dt);
            }
        }
        for ds in hydrated.datum_scopes {
            let key = ds.letter.trim().to_uppercase();
            if added_datum_letters.contains(&key) {
                self.pmi_datum_scopes.push(ds);
            }
        }
        let base_gdt_idx = self.pmi_gdt.len();
        self.pmi_gdt.extend(hydrated.gdt);
        for mut gs in hydrated.gdt_scopes {
            gs.gdt_index += base_gdt_idx;
            self.pmi_gdt_scopes.push(gs);
        }
        for mut gm in hydrated.gdt_modifiers {
            gm.gdt_index += base_gdt_idx;
            self.pmi_gdt_modifiers.push(gm);
        }
        self.pmi_dimensions.extend(hydrated.dimensions);
        self.pmi_unsupported_or_complex
            .extend(hydrated.unsupported_or_complex);
        self.pmi_hydration_report = Some(hydrated.report.clone());
        self.record_step_import_provenance_from_file(path);
        self.sync_pmi_bindings(mesh, tnp_registry);
        Ok(hydrated.report)
    }

    /// Automatically captures stable OCCT `BRepTools_History` TNP face/edge keys for `feat_id`
    /// from the pre-feature `registry`. Call this right after pushing a face- or edge-referencing
    /// feature (in Desktop UI, MCP/CLI, or scripts) so downstream rebuilds survive resizes,
    /// face splits, reorders, and suppression toggles without geometric guessing.
    pub fn auto_bind_tnp_for_feature(
        &mut self,
        feat_id: FeatureId,
        registry: &crate::tnp::TnpRegistry,
    ) {
        let Some(node) = self.feature(feat_id) else {
            return;
        };
        let mut face_keys: Vec<crate::tnp::TnpFaceKey> = Vec::new();
        let mut edge_keys: Vec<crate::tnp::TnpEdgeKey> = Vec::new();
        match &node.kind {
            FeatureKind::Fillet { edge_ids, .. }
            | FeatureKind::Chamfer { edge_ids, .. }
            | FeatureKind::AsymmetricChamfer { edge_ids, .. } => {
                for eid in edge_ids {
                    if let Some(k) = registry.edge_id_to_key.get(eid) {
                        edge_keys.push(k.clone());
                    }
                }
            }
            FeatureKind::Shell {
                remove_face_ids,
                face_thickness_overrides,
                ..
            } => {
                let mut rem_keys = Vec::with_capacity(remove_face_ids.len());
                for fid in remove_face_ids {
                    if let Some(k) = registry.face_id_to_key.get(fid) {
                        rem_keys.push(k.clone());
                    }
                }
                if !face_thickness_overrides.is_empty() && rem_keys.len() == remove_face_ids.len() {
                    let mut ov_keys = Vec::with_capacity(face_thickness_overrides.len());
                    for &(ov_fid, _) in face_thickness_overrides {
                        if let Some(k) = registry.face_id_to_key.get(&ov_fid) {
                            ov_keys.push(k.clone());
                        }
                    }
                    if ov_keys.len() == face_thickness_overrides.len() {
                        rem_keys.extend(ov_keys);
                    }
                }
                face_keys.extend(rem_keys);
            }
            FeatureKind::DeleteFace { face_ids, .. } => {
                for fid in face_ids {
                    if let Some(k) = registry.face_id_to_key.get(fid) {
                        face_keys.push(k.clone());
                    }
                }
            }
            FeatureKind::EditRecognizedHole {
                wall_face_ids,
                bottom_face_ids,
                ..
            } => {
                let expected = wall_face_ids.len() + bottom_face_ids.len();
                let mut collected = Vec::with_capacity(expected);
                for fid in wall_face_ids.iter().chain(bottom_face_ids.iter()) {
                    if let Some(k) = registry.face_id_to_key.get(fid) {
                        collected.push(k.clone());
                    }
                }
                if expected > 0 && collected.len() == expected {
                    face_keys.extend(collected);
                }
            }
            FeatureKind::SketchOnFace { face_id, .. }
            | FeatureKind::MoveFace { face_id, .. }
            | FeatureKind::SplitFace { face_id, .. }
            | FeatureKind::ThickenSurface { face_id, .. } => {
                if let Some(k) = registry.face_id_to_key.get(face_id) {
                    face_keys.push(k.clone());
                }
            }
            FeatureKind::SurfaceExtend { face_id, .. } if *face_id > 0 => {
                if let Some(k) = registry.face_id_to_key.get(face_id) {
                    face_keys.push(k.clone());
                }
            }
            FeatureKind::Thread { face_id, .. }
            | FeatureKind::Knurl { face_id, .. }
            | FeatureKind::Groove { face_id, .. }
                if *face_id > 0 =>
            {
                if let Some(k) = registry.face_id_to_key.get(face_id) {
                    face_keys.push(k.clone());
                }
            }
            FeatureKind::TextEngrave {
                face_id: Some(fid), ..
            } if *fid > 0 => {
                if let Some(k) = registry.face_id_to_key.get(fid) {
                    face_keys.push(k.clone());
                }
            }
            FeatureKind::FillPatch { .. }
            | FeatureKind::RuledSurface { .. }
            | FeatureKind::BoundaryPatchG2 { .. }
            | FeatureKind::GuideLoft { .. } => {
                let (fids, eids) = node.kind.explicit_topo_ref_ids();
                if !fids.is_empty() {
                    let mut collected = Vec::with_capacity(fids.len());
                    for fid in &fids {
                        if let Some(k) = registry.face_id_to_key.get(fid) {
                            collected.push(k.clone());
                        }
                    }
                    if collected.len() == fids.len() {
                        face_keys.extend(collected);
                    }
                }
                if !eids.is_empty() {
                    let mut collected = Vec::with_capacity(eids.len());
                    for eid in &eids {
                        if let Some(k) = registry.edge_id_to_key.get(eid) {
                            collected.push(k.clone());
                        }
                    }
                    if collected.len() == eids.len() {
                        edge_keys.extend(collected);
                    }
                }
            }
            FeatureKind::RefPlane {
                definition: Some(def),
                ..
            } => match def {
                RefPlaneDef::ParallelToFace { face_id, .. }
                | RefPlaneDef::TangentToCylinder { face_id, .. } => {
                    if let Some(k) = registry.face_id_to_key.get(face_id) {
                        face_keys.push(k.clone());
                    }
                }
                RefPlaneDef::MidplaneBetweenFaces {
                    face1_id, face2_id, ..
                } => {
                    if let (Some(k1), Some(k2)) = (
                        registry.face_id_to_key.get(face1_id),
                        registry.face_id_to_key.get(face2_id),
                    ) {
                        face_keys.push(k1.clone());
                        face_keys.push(k2.clone());
                    }
                }
                _ => {}
            },
            _ => {}
        }
        if !face_keys.is_empty() {
            self.tnp_face_refs.insert(feat_id, face_keys);
        }
        if !edge_keys.is_empty() {
            self.tnp_edge_refs.insert(feat_id, edge_keys);
        }
    }

    pub fn is_standard_plane_visible(&self, plane: BasePlane) -> bool {
        self.standard_plane_visibility[plane.index()]
    }

    pub fn set_standard_plane_visible(&mut self, plane: BasePlane, visible: bool) {
        self.standard_plane_visibility[plane.index()] = visible;
    }

    pub fn toggle_standard_plane_visible(&mut self, plane: BasePlane) -> bool {
        let idx = plane.index();
        self.standard_plane_visibility[idx] = !self.standard_plane_visibility[idx];
        self.standard_plane_visibility[idx]
    }

    pub fn dependency_graph(&self) -> DependencyGraph {
        DependencyGraph::build_with_tnp(&self.features, &self.tnp_face_refs, &self.tnp_edge_refs)
    }

    pub fn move_feature_checked(&mut self, id: FeatureId, target_idx: usize) -> Result<(), String> {
        DependencyGraph::can_move_with_tnp(
            &self.features,
            id,
            target_idx,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        )?;
        let from_idx = self
            .features
            .iter()
            .position(|f| f.id == id)
            .ok_or_else(|| format!("Feature #{id} nicht gefunden"))?;
        let feat = self.features.remove(from_idx);
        self.features.insert(target_idx, feat);
        Ok(())
    }

    /// Safely deletes a feature only if no downstream feature explicitly depends on it.
    pub fn delete_feature_checked(&mut self, id: FeatureId) -> Result<(), String> {
        let Some(del_idx) = self.features.iter().position(|f| f.id == id) else {
            return Err(format!("Feature #{id} nicht gefunden"));
        };
        if let Err(deps) = DependencyGraph::can_delete_with_tnp(
            &self.features,
            id,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        ) {
            let names: Vec<String> = deps
                .iter()
                .map(|(did, name)| format!("'{}' (#{})", name, did))
                .collect();
            return Err(format!(
                "Löschen blockiert: Feature #{} wird direkt referenziert von {}",
                id,
                names.join(", ")
            ));
        }
        self.features.remove(del_idx);
        if let Some(rc) = self.rollback_count {
            let next_rc = if del_idx < rc {
                rc.saturating_sub(1)
            } else {
                rc.min(self.features.len())
            };
            self.rollback_count = Some(next_rc);
        }
        self.parameter_bindings.retain(|b| b.feature_id != id);
        self.pattern_threads.remove(&id);
        self.tnp_face_refs.remove(&id);
        for keys in self.tnp_face_refs.values_mut() {
            keys.retain(|k| k.feature_id != id);
        }
        self.tnp_face_refs.retain(|_, v| !v.is_empty());
        self.tnp_edge_refs.remove(&id);
        for keys in self.tnp_edge_refs.values_mut() {
            keys.retain(|k| k.face_a.feature_id != id && k.face_b.feature_id != id);
        }
        self.tnp_edge_refs.retain(|_, v| !v.is_empty());
        for cfg in &mut self.configurations {
            cfg.suppressed_features.retain(|&fid| fid != id);
        }
        Ok(())
    }

    /// Authoritative suppression toggle: suppressing a parent automatically cascade-suppresses
    /// dependent downstream children (returning their IDs); unsuppressing verifies parent prerequisites.
    pub fn set_feature_suppressed_checked(
        &mut self,
        id: FeatureId,
        suppressed: bool,
    ) -> Result<Vec<FeatureId>, String> {
        if !self.features.iter().any(|f| f.id == id) {
            return Err(format!("Feature #{id} nicht gefunden"));
        }
        if suppressed {
            let cascade = DependencyGraph::suppression_cascade_with_tnp(
                &self.features,
                id,
                &self.tnp_face_refs,
                &self.tnp_edge_refs,
            );
            for f in &mut self.features {
                if f.id == id || cascade.contains(&f.id) {
                    f.suppressed = true;
                }
            }
            Ok(cascade)
        } else {
            let target_idx = self
                .features
                .iter()
                .position(|f| f.id == id)
                .ok_or_else(|| format!("Feature #{id} nicht gefunden"))?;
            let target_kind = self.features[target_idx].kind.clone();
            let target_name = self.features[target_idx].name.clone();

            // 1. Verify direct sketch / plane / axis / topological parents are not suppressed.
            let dag = self.dependency_graph();
            let is_topo_ref = DependencyGraph::has_topological_ref_for(
                id,
                &target_kind,
                &self.tnp_face_refs,
                &self.tnp_edge_refs,
            );
            let check_parents: Vec<FeatureId> = if is_topo_ref {
                dag.ancestors_of(id).into_iter().collect()
            } else {
                dag.parents_of(id).to_vec()
            };
            for pid in check_parents {
                if let Some(p) = self.feature(pid) {
                    let is_direct_ref = match &target_kind {
                        FeatureKind::Sketch {
                            plane_feature_id, ..
                        }
                        | FeatureKind::SplitFace {
                            plane_feature_id, ..
                        }
                        | FeatureKind::TextEngrave {
                            plane_feature_id, ..
                        } => *plane_feature_id == Some(pid),
                        FeatureKind::RefPlane {
                            definition:
                                Some(RefPlaneDef::OffsetAngle {
                                    parent_plane_id, ..
                                }),
                            ..
                        } => *parent_plane_id == Some(pid),
                        FeatureKind::ExtrudeBoss { sketch_id, .. }
                        | FeatureKind::ExtrudeCut { sketch_id, .. }
                        | FeatureKind::RevolveBoss { sketch_id, .. }
                        | FeatureKind::RevolveCut { sketch_id, .. } => *sketch_id == pid,
                        FeatureKind::SweepPipe {
                            spine_sketch_3d_id, ..
                        } => *spine_sketch_3d_id == Some(pid),
                        FeatureKind::SweepProfile {
                            sketch_id,
                            spine_sketch_3d_id,
                            ..
                        } => *sketch_id == pid || *spine_sketch_3d_id == Some(pid),
                        FeatureKind::MultiSketchLoft { sketch_ids, .. } => {
                            sketch_ids.contains(&pid)
                        }
                        FeatureKind::BooleanCombine {
                            secondary_sketch_id,
                            ..
                        } => *secondary_sketch_id == pid,
                        FeatureKind::CircularBodyPattern { axis_ref, .. } => *axis_ref == Some(pid),
                        _ => false,
                    };
                    if (is_direct_ref || is_topo_ref) && p.suppressed {
                        return Err(format!(
                            "Aktivieren blockiert: Eltern-Feature '{}' (#{}) ist unterdrückt",
                            p.name, p.id
                        ));
                    }
                }
            }

            // 2. Verify base-body prerequisite: modifying features cannot be unsuppressed
            // unless an active solid-creating feature exists before them in the tree.
            if DependencyGraph::requires_base_body(&target_kind) {
                let has_active_base = self.features[..target_idx]
                    .iter()
                    .any(|f| !f.suppressed && DependencyGraph::creates_base_solid(&f.kind));
                if !has_active_base {
                    return Err(format!(
                        "Aktivieren blockiert: '{}' (#{}) benötigt einen aktiven Grundkörper davor",
                        target_name, id
                    ));
                }
            }

            if let Some(f) = self.feature_mut(id) {
                f.suppressed = false;
            }
            Ok(Vec::new())
        }
    }

    pub fn set_parameter(
        &mut self,
        name: impl Into<String>,
        expr: impl Into<String>,
        unit: impl Into<String>,
        comment: impl Into<String>,
    ) {
        let name = name.into();
        let expr = expr.into();
        let unit = unit.into();
        let comment = comment.into();
        if let Some(p) = self.parameters.iter_mut().find(|p| p.name == name) {
            p.expr = expr.clone();
            p.unit = unit.clone();
            p.comment = comment.clone();
            if self.config_baseline_captured && self.active_configuration.is_none() {
                if let Some(bp) = self
                    .config_baseline_parameters
                    .iter_mut()
                    .find(|bp| bp.name == name)
                {
                    bp.expr = expr;
                    bp.unit = unit;
                    bp.comment = comment;
                } else {
                    self.config_baseline_parameters
                        .push(GlobalParameter::with_comment(name, expr, unit, comment));
                }
            }
        } else {
            let gp = GlobalParameter::with_comment(name.clone(), expr, unit, comment);
            if self.config_baseline_captured
                && !self
                    .config_baseline_parameters
                    .iter()
                    .any(|bp| bp.name == name)
            {
                self.config_baseline_parameters.push(gp.clone());
            }
            self.parameters.push(gp);
        }
        if !self.parameter_bindings.is_empty() {
            self.sync_bound_feature_fields();
            self.sync_feature_dimension_names();
        }
    }

    pub fn bind_parameter(
        &mut self,
        feature_id: FeatureId,
        field: impl Into<String>,
        expr: impl Into<String>,
    ) {
        let field = field.into();
        if let Some(b) = self
            .parameter_bindings
            .iter_mut()
            .find(|b| b.feature_id == feature_id && b.field == field)
        {
            b.expr = expr.into();
        } else {
            self.parameter_bindings.push(ParameterBinding {
                feature_id,
                field,
                expr: expr.into(),
            });
        }
    }

    /// Returns the raw parameter or equation expression currently bound to `(feature_id, field)`,
    /// if any (used by PropertyManager to display an informative `= <Param>` badge next to bound fields).
    pub fn bound_parameter_for_field(&self, feature_id: FeatureId, field: &str) -> Option<&str> {
        self.parameter_bindings
            .iter()
            .find(|b| b.feature_id == feature_id && field_matches_alias(&b.field, field))
            .map(|b| b.expr.as_str())
    }

    /// Synchronizes stored feature fields on `self.features` against all currently resolvable,
    /// finite `parameter_bindings` so inspectors (such as Desktop PropertyManager) never display
    /// stale pre-parameter values alongside live global parameters.
    fn sync_bound_feature_fields(&mut self) {
        if self.parameter_bindings.is_empty() {
            return;
        }
        let (resolved, _) = resolve_parameters(&self.parameters);
        for b in &self.parameter_bindings {
            if let Ok(val) = eval_expression(&b.expr, &resolved) {
                if val.is_finite() {
                    if let Some(node) = self.features.iter_mut().find(|f| f.id == b.feature_id) {
                        let _ = rebuild::apply_feature_field(&mut node.kind, &b.field, val);
                    }
                }
            }
        }
    }

    /// Synchronizes a direct feature-property edit (e.g. from the PropertyManager) back into
    /// `self.parameters` and `self.parameter_bindings` so bound fields NEVER silently snap back
    /// on the next `rebuild()`.
    ///
    /// - **Case A (direct global parameter identifier, e.g. `"Flansch_H"`, `"Lochkreis_D"`):**
    ///   updates that global parameter's expression cleanly to the newly typed numeric value so
    ///   ALL dependent features stay 100% parametrically synchronized (returning a clear German
    ///   notice when replacing a derived formula such as `"Flansch_D * 0.8"`).
    /// - **Case B (inline formula binding on the feature, e.g. `"Flansch_D * 0.5"`):**
    ///   removes ONLY that overridden `(feature_id, field)` binding so the direct edit takes
    ///   effect immediately, returning a clear German notice.
    /// - Always refreshes embedded numeric dimension labels via [`Self::sync_feature_dimension_names`].
    pub fn sync_direct_feature_edit(
        &mut self,
        feature_id: FeatureId,
        prev_kind: &FeatureKind,
    ) -> Vec<String> {
        let Some(new_kind) = self.feature(feature_id).map(|f| f.kind.clone()) else {
            return Vec::new();
        };

        let matching_bindings: Vec<(String, String)> = self
            .parameter_bindings
            .iter()
            .filter(|b| b.feature_id == feature_id)
            .map(|b| (b.field.clone(), b.expr.clone()))
            .collect();

        let mut notices = Vec::new();
        let mut updated_any_global_param = false;
        let mut bindings_to_remove: Vec<String> = Vec::new();

        for (field, expr) in matching_bindings {
            let Some(new_v) = rebuild::read_feature_field(&new_kind, &field) else {
                continue;
            };
            if !new_v.is_finite() {
                continue;
            }
            let old_v = rebuild::read_feature_field(prev_kind, &field);
            let changed = match old_v {
                Some(ov) if ov.is_finite() => (new_v - ov).abs() > 1e-9,
                _ => true,
            };
            if !changed {
                continue;
            }

            let clean_num = format_clean_param_number(new_v);
            if let Some(ident) = is_valid_param_ident(&expr) {
                if let Some(param_idx) = self.parameters.iter().position(|p| p.name == ident) {
                    let old_expr = self.parameters[param_idx].expr.clone();
                    let unit = self.parameters[param_idx].unit.clone();
                    let val_with_unit = if unit.trim().is_empty() {
                        clean_num.clone()
                    } else {
                        format!("{clean_num} {}", unit.trim())
                    };
                    self.parameters[param_idx].expr = clean_num.clone();
                    if self.config_baseline_captured && self.active_configuration.is_none() {
                        if let Some(bp) = self
                            .config_baseline_parameters
                            .iter_mut()
                            .find(|bp| bp.name == ident)
                        {
                            bp.expr = clean_num.clone();
                        }
                    }
                    updated_any_global_param = true;
                    if is_plain_numeric_literal(&old_expr) {
                        notices.push(format!(
                            "Parameter '{ident}' auf {val_with_unit} aktualisiert"
                        ));
                    } else {
                        notices.push(format!(
                            "Parameter '{ident}' auf {val_with_unit} gesetzt (vorher Formel '{old_expr}')"
                        ));
                    }
                    continue;
                }
            }

            // Case B: inline formula binding (or unknown identifier) -> remove only this binding.
            bindings_to_remove.push(field.clone());
            notices.push(format!(
                "Parameterbindung '{field}' (= '{expr}') durch Direkteingabe ({clean_num}) gelöst"
            ));
        }

        if !bindings_to_remove.is_empty() {
            self.parameter_bindings
                .retain(|b| !(b.feature_id == feature_id && bindings_to_remove.contains(&b.field)));
        }
        if updated_any_global_param {
            self.sync_bound_feature_fields();
        }
        self.sync_feature_dimension_names();
        notices
    }

    /// Updates embedded numeric dimension suffixes in feature names (such as
    /// `"Austragen1 (Flansch 18 mm)"` -> `"Austragen1 (Flansch 24 mm)"` or
    /// `"Verrundung1 (R1,0 mm)"` -> `"Verrundung1 (R2,0 mm)"`) to match each feature's live
    /// effective scalar dimension without altering user-custom names that carry no dimension token.
    pub fn sync_feature_dimension_names(&mut self) {
        let (resolved_params, _) = resolve_parameters(&self.parameters);
        let bindings = &self.parameter_bindings;
        let effective_field = |feat: &FeatureNode, field: &str| -> Option<f64> {
            if let Some(b) = bindings
                .iter()
                .find(|b| b.feature_id == feat.id && field_matches_alias(&b.field, field))
            {
                if let Ok(val) = eval_expression(&b.expr, &resolved_params) {
                    if val.is_finite() {
                        return Some(val);
                    }
                }
            }
            rebuild::read_feature_field(&feat.kind, field)
        };

        for feat in &mut self.features {
            let updated_name = match &feat.kind {
                FeatureKind::ExtrudeBoss { .. } | FeatureKind::ExtrudeCut { .. } => {
                    effective_field(feat, "depth_mm")
                        .and_then(|d| replace_paren_dim_token(&feat.name, "", " mm", d, false))
                }
                FeatureKind::Fillet { .. } => effective_field(feat, "radius_mm")
                    .and_then(|r| replace_paren_dim_token(&feat.name, "R", " mm", r, true)),
                FeatureKind::Chamfer { .. } => effective_field(feat, "distance_mm").and_then(|d| {
                    replace_paren_dim_token(&feat.name, "C", " mm", d, true)
                        .or_else(|| replace_paren_dim_token(&feat.name, "", " mm", d, false))
                }),
                FeatureKind::Shell { .. } => effective_field(feat, "thickness_mm")
                    .and_then(|t| replace_paren_dim_token(&feat.name, "", " mm", t, false)),
                FeatureKind::CircularHolePattern { .. } => {
                    effective_field(feat, "bolt_circle_dia_mm")
                        .and_then(|d| replace_paren_dim_token(&feat.name, "TK Ø", "", d, false))
                }
                FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } => {
                    let bound_radius = bindings
                        .iter()
                        .find(|b| b.feature_id == feat.id && b.field.starts_with("circle_radius:"))
                        .and_then(|b| {
                            eval_expression(&b.expr, &resolved_params)
                                .ok()
                                .filter(|v| v.is_finite() && *v > 0.0)
                                .or_else(|| rebuild::read_feature_field(&feat.kind, &b.field))
                        });
                    let single_circle_radius = bound_radius.or_else(|| {
                        let mut radii = sketch.entities.iter().filter_map(|e| match *e {
                            hainbuch_sketch::SketchEntity::Circle {
                                radius,
                                construction: false,
                                ..
                            } => Some(radius),
                            _ => None,
                        });
                        let first = radii.next()?;
                        if radii.next().is_none() {
                            Some(first)
                        } else {
                            None
                        }
                    });
                    single_circle_radius
                        .map(|r| 2.0 * r)
                        .and_then(|dia| replace_paren_dim_token(&feat.name, "Ø", "", dia, false))
                }
                _ => None,
            };
            if let Some(new_name) = updated_name {
                feat.name = new_name;
            }
        }
    }

    pub fn push_feature(&mut self, name: impl Into<String>, kind: FeatureKind) -> FeatureId {
        let id = self.next_id;
        self.next_id += 1;
        self.features.push(FeatureNode {
            id,
            name: name.into(),
            suppressed: false,
            folder: None,
            kind,
        });
        id
    }

    pub fn add_delete_face(
        &mut self,
        name: impl Into<String>,
        face_ids: Vec<u32>,
        mesh: Option<&RenderMesh>,
    ) -> FeatureId {
        let face_signatures = match mesh {
            Some(m) => {
                let collected: Vec<FaceSignature> = face_ids
                    .iter()
                    .filter_map(|&fid| {
                        m.faces
                            .iter()
                            .find(|f| f.id == fid)
                            .map(FaceSignature::from)
                    })
                    .collect();
                // Only attach signatures when every requested face ID resolved in `mesh`;
                // otherwise preserve empty signatures so raw `face_ids` trigger exact fail-closed bounds checks.
                if collected.len() == face_ids.len() {
                    collected
                } else {
                    Vec::new()
                }
            }
            None => Vec::new(),
        };
        self.push_feature(
            name,
            FeatureKind::DeleteFace {
                face_ids,
                face_signatures,
            },
        )
    }

    pub fn add_move_face(
        &mut self,
        name: impl Into<String>,
        face_id: u32,
        offset_mm: f64,
        mesh: Option<&RenderMesh>,
    ) -> FeatureId {
        let face_signature = mesh.and_then(|m| {
            m.faces
                .iter()
                .find(|f| f.id == face_id)
                .map(FaceSignature::from)
        });
        self.push_feature(
            name,
            FeatureKind::MoveFace {
                face_id,
                face_signature,
                offset_mm,
            },
        )
    }

    /// Appends a transparent, reversible [`FeatureKind::EditRecognizedHole`] feature bound to
    /// `hole`'s exact wall and bottom faces with `f64`-backed [`FaceSignature`]s.
    /// Call [`Self::auto_bind_tnp_for_feature`] with the pre-edit `TnpRegistry` immediately after
    /// to bind persistent OCCT TNP face provenance keys.
    pub fn add_edit_recognized_hole(
        &mut self,
        name: impl Into<String>,
        hole: &crate::RecognizedHole,
        edit_kind: RecognizedHoleEditKind,
        target_diameter_mm: Option<f64>,
        target_depth_mm: Option<f64>,
        mesh: Option<&RenderMesh>,
    ) -> FeatureId {
        let wall_ids = if !hole.wall_face_ids.is_empty() {
            hole.wall_face_ids.clone()
        } else {
            hole.face_ids.clone()
        };
        let bottom_ids = hole.bottom_face_ids.clone();
        let collect_sigs = |ids: &[u32]| -> Vec<FaceSignature> {
            match mesh {
                Some(m) => ids
                    .iter()
                    .filter_map(|&fid| {
                        m.faces
                            .iter()
                            .find(|f| f.id == fid)
                            .map(FaceSignature::from)
                    })
                    .collect(),
                None => Vec::new(),
            }
        };
        let wall_face_signatures = collect_sigs(&wall_ids);
        let bottom_face_signatures = collect_sigs(&bottom_ids);
        self.push_feature(
            name,
            FeatureKind::EditRecognizedHole {
                classification: hole.classification,
                edit_kind,
                wall_face_ids: wall_ids,
                bottom_face_ids: bottom_ids,
                wall_face_signatures,
                bottom_face_signatures,
                expected_entry_point_f64: hole.entry_point_f64,
                expected_axis_dir_f64: hole.axis_dir,
                original_diameter_mm: hole.diameter_mm,
                original_depth_mm: hole.depth_mm,
                target_diameter_mm,
                target_depth_mm,
            },
        )
    }

    pub fn add_split_face(
        &mut self,
        name: impl Into<String>,
        face_id: u32,
        plane: PlaneRef,
        mesh: Option<&RenderMesh>,
    ) -> FeatureId {
        let face_signature = mesh.and_then(|m| {
            m.faces
                .iter()
                .find(|f| f.id == face_id)
                .map(FaceSignature::from)
        });
        self.push_feature(
            name,
            FeatureKind::SplitFace {
                face_id,
                face_signature,
                plane,
                plane_feature_id: None,
            },
        )
    }

    pub fn add_deep_heal(&mut self, name: impl Into<String>) -> FeatureId {
        self.push_feature(name, FeatureKind::DeepHeal)
    }

    pub fn add_sketch_3d(&mut self, name: impl Into<String>, sketch: Sketch3D) -> FeatureId {
        self.push_feature(name, FeatureKind::Sketch3D { sketch })
    }

    pub fn add_sheet_metal(
        &mut self,
        name: impl Into<String>,
        part: crate::sheet_metal::SheetMetalPart,
    ) -> FeatureId {
        self.push_feature(name, FeatureKind::SheetMetal { part })
    }

    #[allow(clippy::too_many_arguments)]
    pub fn add_text_engrave(
        &mut self,
        name: impl Into<String>,
        text: impl Into<String>,
        plane: PlaneRef,
        plane_feature_id: Option<FeatureId>,
        face_id: Option<u32>,
        height_mm: f64,
        depth_mm: f64,
        spacing_mm: f64,
        emboss: bool,
        mesh: Option<&RenderMesh>,
    ) -> FeatureId {
        let face_signature = face_id.and_then(|fid| {
            mesh.and_then(|m| {
                m.faces
                    .iter()
                    .find(|f| f.id == fid)
                    .map(FaceSignature::from)
            })
        });
        self.push_feature(
            name,
            FeatureKind::TextEngrave {
                text: text.into(),
                plane,
                plane_feature_id,
                face_id,
                face_signature,
                height_mm,
                depth_mm,
                spacing_mm,
                emboss,
            },
        )
    }

    pub fn add_thicken_surface(
        &mut self,
        name: impl Into<String>,
        face_id: u32,
        thickness_mm: f64,
        both_sides: bool,
        mesh: Option<&RenderMesh>,
    ) -> FeatureId {
        let face_signature = mesh.and_then(|m| {
            m.faces
                .iter()
                .find(|f| f.id == face_id)
                .map(FaceSignature::from)
        });
        self.push_feature(
            name,
            FeatureKind::ThickenSurface {
                face_id,
                face_signature,
                thickness_mm,
                both_sides,
            },
        )
    }

    pub fn add_fill_patch(
        &mut self,
        name: impl Into<String>,
        boundary_3d: Vec<[f64; 3]>,
        thickness_mm: f64,
    ) -> FeatureId {
        self.push_feature(
            name,
            FeatureKind::FillPatch {
                boundary_3d,
                boundary_ref: None,
                thickness_mm,
            },
        )
    }

    pub fn add_surface_knit(&mut self, name: impl Into<String>, tolerance_mm: f64) -> FeatureId {
        self.push_feature(name, FeatureKind::SurfaceKnit { tolerance_mm })
    }

    pub fn add_ruled_surface(
        &mut self,
        name: impl Into<String>,
        loop_a_3d: Vec<[f64; 3]>,
        loop_b_3d: Vec<[f64; 3]>,
        thickness_mm: f64,
    ) -> FeatureId {
        self.push_feature(
            name,
            FeatureKind::RuledSurface {
                loop_a_3d,
                loop_b_3d,
                profile_a_ref: None,
                profile_b_ref: None,
                thickness_mm,
            },
        )
    }

    pub fn add_surface_trim(
        &mut self,
        name: impl Into<String>,
        plane_origin_mm: [f64; 3],
        plane_normal: [f64; 3],
    ) -> FeatureId {
        self.push_feature(
            name,
            FeatureKind::SurfaceTrim {
                plane_origin_mm,
                plane_normal,
            },
        )
    }

    pub fn add_surface_extend(
        &mut self,
        name: impl Into<String>,
        face_id: u32,
        face_signature: Option<FaceSignature>,
        distance_mm: f64,
    ) -> FeatureId {
        self.push_feature(
            name,
            FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                distance_mm,
            },
        )
    }

    pub fn add_boundary_patch_g2(
        &mut self,
        name: impl Into<String>,
        boundary_3d: Vec<[f64; 3]>,
        interior_guides_3d: Vec<[f64; 3]>,
        thickness_mm: f64,
    ) -> FeatureId {
        self.push_feature(
            name,
            FeatureKind::BoundaryPatchG2 {
                boundary_3d,
                boundary_ref: None,
                interior_guides_3d,
                thickness_mm,
                support_face_id: None,
                support_face_signature: None,
                continuity_mode: None,
            },
        )
    }

    pub fn add_guide_loft(
        &mut self,
        name: impl Into<String>,
        start_loop_3d: Vec<[f64; 3]>,
        end_loop_3d: Vec<[f64; 3]>,
        guide_curve_3d: Vec<[f64; 3]>,
        num_sections: u32,
        twist_deg: f64,
    ) -> FeatureId {
        self.push_feature(
            name,
            FeatureKind::GuideLoft {
                start_loop_3d,
                end_loop_3d,
                guide_curve_3d,
                start_profile_ref: None,
                end_profile_ref: None,
                guide_ref: None,
                num_sections,
                twist_deg,
            },
        )
    }

    pub fn add_curve_driven_pattern(
        &mut self,
        name: impl Into<String>,
        curve_3d: Vec<[f64; 3]>,
        count: u32,
        align_tangent: bool,
    ) -> FeatureId {
        self.push_feature(
            name,
            FeatureKind::CurveDrivenPattern {
                curve_3d,
                count,
                align_tangent,
            },
        )
    }

    pub fn add_weldment_frame(
        &mut self,
        name: impl Into<String>,
        spec: crate::weldments::WeldmentFrameSpec,
    ) -> FeatureId {
        self.push_feature(name, FeatureKind::WeldmentFrame { spec })
    }

    pub fn add_pipe_routing(
        &mut self,
        name: impl Into<String>,
        spec: crate::routing::PipeRouteSpec,
    ) -> FeatureId {
        self.push_feature(name, FeatureKind::PipeRouting { spec })
    }

    pub fn feature(&self, id: FeatureId) -> Option<&FeatureNode> {
        self.features.iter().find(|f| f.id == id)
    }

    pub fn feature_mut(&mut self, id: FeatureId) -> Option<&mut FeatureNode> {
        self.features.iter_mut().find(|f| f.id == id)
    }

    pub fn move_feature(&mut self, id: FeatureId, new_index: usize) -> bool {
        let Some(old_index) = self.features.iter().position(|f| f.id == id) else {
            return false;
        };
        if self.features.is_empty() {
            return false;
        }
        let target = new_index.min(self.features.len().saturating_sub(1));
        if old_index == target {
            return false;
        }
        if DependencyGraph::can_move_with_tnp(
            &self.features,
            id,
            target,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        )
        .is_err()
        {
            return false;
        }
        let node = self.features.remove(old_index);
        self.features.insert(target, node);
        true
    }

    pub fn set_feature_folder(&mut self, id: FeatureId, folder: Option<String>) -> bool {
        let clean = folder.and_then(|s| {
            let t = s.trim();
            if t.is_empty() {
                None
            } else {
                Some(t.to_string())
            }
        });
        let Some(feat) = self.feature_mut(id) else {
            return false;
        };
        feat.folder = clean;
        true
    }

    pub fn save_configuration(&mut self, name: impl Into<String>) {
        if !self.config_baseline_captured && self.active_configuration.is_none() {
            self.config_baseline_parameters = self.parameters.clone();
            self.config_baseline_material = Some(self.material);
            self.config_baseline_captured = true;
        }
        let name = name.into();
        let suppressed_features: Vec<FeatureId> = self
            .features
            .iter()
            .filter(|f| f.suppressed)
            .map(|f| f.id)
            .collect();
        let parameter_overrides: HashMap<String, String> = self
            .parameters
            .iter()
            .map(|p| (p.name.clone(), p.expr.clone()))
            .collect();
        let material_override = Some(self.material);
        if let Some(cfg) = self.configurations.iter_mut().find(|c| c.name == name) {
            cfg.suppressed_features = suppressed_features;
            cfg.parameter_overrides = parameter_overrides;
            cfg.material_override = material_override;
        } else {
            self.configurations.push(PartConfiguration {
                name: name.clone(),
                suppressed_features,
                parameter_overrides,
                material_override,
            });
        }
        self.active_configuration = Some(name);
    }

    pub fn activate_configuration(&mut self, name: &str) -> bool {
        let Some(cfg) = self.configurations.iter().find(|c| c.name == name).cloned() else {
            return false;
        };
        if !self.config_baseline_captured && self.active_configuration.is_none() {
            self.config_baseline_parameters = self.parameters.clone();
            self.config_baseline_material = Some(self.material);
            self.config_baseline_captured = true;
        } else if self.config_baseline_material.is_none() {
            self.config_baseline_material = Some(self.material);
        }
        for feat in &mut self.features {
            feat.suppressed = cfg.suppressed_features.contains(&feat.id);
        }
        // Enforce parent->child suppression consistency so no active feature is orphaned.
        let suppressed_ids: Vec<FeatureId> = self
            .features
            .iter()
            .filter(|f| f.suppressed)
            .map(|f| f.id)
            .collect();
        for sid in suppressed_ids {
            let cascade = DependencyGraph::suppression_cascade_with_tnp(
                &self.features,
                sid,
                &self.tnp_face_refs,
                &self.tnp_edge_refs,
            );
            for cid in cascade {
                if let Some(f) = self.feature_mut(cid) {
                    f.suppressed = true;
                }
            }
        }
        // Cleanly reset parameters to baseline before applying target configuration overrides
        // so previous configuration overrides never leak into the next configuration (even when
        // the baseline parameter list was initially empty).
        if self.config_baseline_captured || !self.config_baseline_parameters.is_empty() {
            self.parameters = self.config_baseline_parameters.clone();
        }
        // Apply per-configuration parameter expression overrides.
        for (pname, pexpr) in &cfg.parameter_overrides {
            if let Some(existing) = self.parameters.iter_mut().find(|p| p.name == *pname) {
                existing.expr = pexpr.clone();
            } else {
                self.parameters.push(GlobalParameter::new(pname, pexpr));
            }
        }
        // Apply per-configuration material override, or cleanly restore baseline material.
        if let Some(mat) = cfg.material_override {
            self.material = mat;
            if !self.material_status.is_verified() {
                self.material_status = MaterialAssignmentStatus::ExplicitUserAssigned;
            }
        } else if let Some(base_mat) = self.config_baseline_material {
            self.material = base_mat;
        }
        self.active_configuration = Some(cfg.name);
        if !self.parameter_bindings.is_empty() {
            self.sync_bound_feature_fields();
            self.sync_feature_dimension_names();
        }
        true
    }

    pub fn delete_configuration(&mut self, name: &str) -> bool {
        let prev_len = self.configurations.len();
        self.configurations.retain(|c| c.name != name);
        let removed = self.configurations.len() != prev_len;
        if removed && self.active_configuration.as_deref() == Some(name) {
            self.active_configuration = None;
        }
        removed
    }

    /// Verifies that all physical floating-point fields (`f64` and `f32`, including features,
    /// sketches, saved camera views, signatures, and PMI) and resolvable global parameter
    /// expressions are strictly finite (`!NaN`, `!±Infinity`, rejecting `f32` overflows like `3.5e38`).
    pub fn validate_finite_fields(&self) -> Result<(), CoreError> {
        crate::project::validate_finite_floats(self, ".hcad Dokument")?;
        let (_, param_errors) = resolve_parameters(&self.parameters);
        for (name, err) in param_errors {
            if let crate::params::ParamError::NonFinite(expr) = err {
                return Err(CoreError::InvalidDocument(format!(
                    "Globaler Parameter '{name}' ('{expr}') liefert einen nicht-finiten Wert (NaN/Infinity)."
                )));
            }
        }
        let (_, base_errors) = resolve_parameters(&self.config_baseline_parameters);
        for (name, err) in base_errors {
            if let crate::params::ParamError::NonFinite(expr) = err {
                return Err(CoreError::InvalidDocument(format!(
                    "Basis-Parameter '{name}' ('{expr}') liefert einen nicht-finiten Wert (NaN/Infinity)."
                )));
            }
        }
        Ok(())
    }

    pub fn save_to_file(&self, path: &Path) -> Result<(), CoreError> {
        self.save_to_file_with_evidence(path, None)
    }

    /// Serializes this `PartDocument` as a `.hcad` JSON object, optionally embedding a sealed
    /// [`crate::evidence::PersistedEvidenceEnvelope`] under the out-of-band top-level key
    /// [`crate::evidence::HCAD_EVIDENCE_ENVELOPE_KEY`] ONLY at the file serialization layer.
    ///
    /// Because `PartDocument` itself holds zero persisted evidence fields, `ContentHash::from_json(&doc)`
    /// and `RebuildCache` keys remain 100% bit-identical with or without persisted evidence
    /// (zero self-invalidation cycle!). Fails closed if any float field is non-finite or if
    /// `envelope` fails cryptographic verification.
    pub fn to_json_string_with_evidence(
        &self,
        envelope: Option<&crate::evidence::PersistedEvidenceEnvelope>,
    ) -> Result<String, CoreError> {
        self.validate_finite_fields()?;
        let mut out = self.clone();
        out.schema_version = CURRENT_SCHEMA_VERSION;
        // Reconcile any active linked CAD source drift before persisting so save/reopen NEVER
        // preserves stale pre-swap SHAs or stale ImportedStepSemanticVerified status!
        if out.has_external_linked_cad_sources() {
            let _ = out.reconcile_linked_cad_sources(None);
        }
        let doc_json = serde_json::to_string_pretty(&out)?;
        let Some(env) = envelope else {
            return Ok(doc_json);
        };
        let env_json = env.to_json_string().map_err(|e| {
            CoreError::InvalidDocument(format!(
                "Ungueltiger oder unversiegelter Evidenz-Umschlag beim Speichern abgelehnt: {e}"
            ))
        })?;
        let trimmed = doc_json.trim_end();
        let prefix = trimmed.strip_suffix('}').ok_or_else(|| {
            CoreError::InvalidDocument(
                "PartDocument-Serialisierung lieferte kein JSON-Objekt.".into(),
            )
        })?;
        Ok(format!(
            "{prefix},\n  \"{}\": {env_json}\n}}\n",
            crate::evidence::HCAD_EVIDENCE_ENVELOPE_KEY
        ))
    }

    /// Atomically and durably saves this `PartDocument` to `path` using the shared `project.rs`
    /// `dirfd`-pinned `create_new` + `fsync` + target-symlink-rejection + durable backup/rollback
    /// pipeline, optionally embedding a sealed out-of-band
    /// [`crate::evidence::PersistedEvidenceEnvelope`] without altering `PartDocument`'s `ContentHash`.
    pub fn save_to_file_with_evidence(
        &self,
        path: &Path,
        envelope: Option<&crate::evidence::PersistedEvidenceEnvelope>,
    ) -> Result<(), CoreError> {
        let json = self.to_json_string_with_evidence(envelope)?;
        crate::project::save_file_atomic_durable(path, json.as_bytes(), ".hcad Dokument")
    }

    /// Fault-injection seam for deterministic testing of `.hcad` atomic save, backup, and rollback
    /// under simulated I/O failures. Production callers MUST use [`Self::save_to_file`] or
    /// [`Self::save_to_file_with_evidence`].
    #[doc(hidden)]
    pub fn save_to_file_with_evidence_and_faults(
        &self,
        path: &Path,
        envelope: Option<&crate::evidence::PersistedEvidenceEnvelope>,
        faults: &crate::project::SaveIoFaultPlan,
    ) -> Result<(), CoreError> {
        let json = self.to_json_string_with_evidence(envelope)?;
        crate::project::save_file_atomic_durable_with_faults(
            path,
            json.as_bytes(),
            ".hcad Dokument",
            Some(faults),
        )
    }

    /// Loads a `.hcad` file through the bounded regular-file reader (rejecting symlinks, FIFOs,
    /// directories, devices, oversized files, duplicate JSON keys, and non-finite floats), and
    /// automatically reconciles any active linked external CAD sources against live disk state.
    pub fn load_from_file(path: &Path) -> Result<Self, CoreError> {
        let json = crate::project::read_regular_text_bounded(
            path,
            crate::project::MAX_DOCUMENT_JSON_BYTES,
            ".hcad Dokument",
        )?;
        let mut doc = Self::from_json_str(&json)?;
        if doc.has_external_linked_cad_sources() {
            let _ = doc.reconcile_linked_cad_sources(None);
        }
        Ok(doc)
    }

    /// Loads a `.hcad` file together with its optional out-of-band
    /// [`crate::evidence::PersistedEvidenceEnvelope`] through the bounded regular-file reader,
    /// automatically reconciling any active linked external CAD sources against live disk state.
    /// Rejects symlinks, FIFOs, oversized files, duplicate JSON keys, non-finite floats, and
    /// corrupt or tampered envelopes strictly fail-closed (`Err(CoreError::InvalidDocument)`).
    pub fn load_from_file_with_evidence(
        path: &Path,
    ) -> Result<(Self, Option<crate::evidence::PersistedEvidenceEnvelope>), CoreError> {
        let json = crate::project::read_regular_text_bounded(
            path,
            crate::project::MAX_DOCUMENT_JSON_BYTES,
            ".hcad Dokument",
        )?;
        let (mut doc, env) = Self::from_json_str_with_evidence(&json)?;
        if doc.has_external_linked_cad_sources() {
            let _ = doc.reconcile_linked_cad_sources(None);
        }
        Ok((doc, env))
    }

    /// Parses a `.hcad` JSON string together with its optional out-of-band
    /// [`crate::evidence::PersistedEvidenceEnvelope`], enforcing strict RFC 8259 + recursive
    /// duplicate-key validation, direct 0-ULP `f64`/`f32` deserialization for v2 documents, and
    /// fail-closed rejection of tampered/corrupt envelopes.
    pub fn from_json_str_with_evidence(
        s: &str,
    ) -> Result<(Self, Option<crate::evidence::PersistedEvidenceEnvelope>), CoreError> {
        crate::evidence::validate_strict_json_str(
            s,
            crate::project::MAX_DOCUMENT_JSON_BYTES,
            crate::evidence::MAX_STRICT_JSON_DEPTH,
        )
        .map_err(|e| {
            CoreError::InvalidDocument(format!(
                "Ungueltiges .hcad JSON (RFC 8259 / Duplikat- oder Strukturpruefung): {e}"
            ))
        })?;
        let (doc_json, raw_env) =
            crate::evidence::extract_hcad_evidence_envelope_json(s).map_err(|e| {
                CoreError::InvalidDocument(format!(
                    "Korrupter Evidenz-Umschlag ('{}') in .hcad-Datei: {e}",
                    crate::evidence::HCAD_EVIDENCE_ENVELOPE_KEY
                ))
            })?;
        let doc = Self::from_validated_json_str(&doc_json)?;
        let envelope = match raw_env {
            None => None,
            Some(env_raw) => {
                if env_raw.trim() == "null" {
                    return Err(CoreError::InvalidDocument(format!(
                        "Ungueltiger Evidenz-Umschlag ('{}' ist null) in .hcad-Datei.",
                        crate::evidence::HCAD_EVIDENCE_ENVELOPE_KEY
                    )));
                }
                let env = crate::evidence::PersistedEvidenceEnvelope::from_json_str(&env_raw)
                    .map_err(|e| {
                        CoreError::InvalidDocument(format!(
                            "Manipulierter oder ungueltiger Evidenz-Umschlag in .hcad-Datei (fail-closed): {e}"
                        ))
                    })?;
                Some(env)
            }
        };
        Ok((doc, envelope))
    }

    pub fn from_json_str(s: &str) -> Result<Self, CoreError> {
        crate::evidence::validate_strict_json_str(
            s,
            crate::project::MAX_DOCUMENT_JSON_BYTES,
            crate::evidence::MAX_STRICT_JSON_DEPTH,
        )
        .map_err(|e| {
            CoreError::InvalidDocument(format!(
                "Ungueltiges .hcad JSON (RFC 8259 / Duplikat- oder Strukturpruefung): {e}"
            ))
        })?;
        Self::from_validated_json_str(s)
    }

    pub fn from_json_slice(bytes: &[u8]) -> Result<Self, CoreError> {
        if bytes.len() > crate::project::MAX_DOCUMENT_JSON_BYTES {
            return Err(CoreError::InvalidDocument(format!(
                ".hcad Dokument ueberschreitet die zulaessige Dateigroesse ({} > {} Bytes)",
                bytes.len(),
                crate::project::MAX_DOCUMENT_JSON_BYTES
            )));
        }
        let s = std::str::from_utf8(bytes)
            .map_err(|e| CoreError::InvalidDocument(format!("Ungueltiges UTF-8 in .hcad: {e}")))?;
        Self::from_json_str(s)
    }

    fn from_validated_json_str(s: &str) -> Result<Self, CoreError> {
        #[derive(Deserialize)]
        struct SchemaVersionProbe {
            #[serde(default)]
            schema_version: Option<serde_json::Value>,
        }
        let probe: SchemaVersionProbe = serde_json::from_str(s)?;
        let version = match probe.schema_version {
            None | Some(serde_json::Value::Null) => 1,
            Some(v) => v
                .as_u64()
                .and_then(|n| u32::try_from(n).ok())
                .filter(|&n| n >= 1)
                .ok_or_else(|| CoreError::InvalidDocument("Ungültige schema_version".into()))?,
        };
        if version > CURRENT_SCHEMA_VERSION {
            return Err(CoreError::UnsupportedVersion {
                found: version,
                supported: CURRENT_SCHEMA_VERSION,
            });
        }
        let mut doc: Self = if version == CURRENT_SCHEMA_VERSION {
            // Direct typed deserialization for v2 (NEVER routed through `serde_json::Value`),
            // guaranteeing exact 0-ULP round-trip for BOTH `f64` and `f32` fields.
            serde_json::from_str(s)?
        } else {
            // Legacy schema v1 migration only.
            let mut val: serde_json::Value = serde_json::from_str(s)?;
            Self::migrate_value(&mut val, version);
            serde_json::from_value(val)?
        };
        doc.repair_ids()?;
        doc.validate_finite_fields()?;
        // Fail closed on legacy neutral-only CAD imports (.hcad & embedded .hcproj) whose missing
        // `material_status` deserialized to default `NativeDocumentAuthoritative` with synthetic
        // default Steel (never blanket-downgrading genuine native documents or bound imports!).
        if doc.is_legacy_unbound_neutral_import() {
            let reason = "Legacy neutral CAD import missing material_status and linked_source_sha256 — default native_document_authoritative synthetic material rejected fail-closed; explicit refresh or material assignment required.".to_string();
            doc.material_status = MaterialAssignmentStatus::UnassignedUnknown;
            let mut prov = doc.material_provenance.unwrap_or_default();
            prov.status = MaterialAssignmentStatus::UnassignedUnknown;
            prov.source_detail = format!("UnassignedUnknown (legacy neutral CAD import): {reason}");
            prov.sidecar_verified = false;
            prov.source_drift_detected = true;
            prov.source_drift_reason = Some(reason);
            doc.material_provenance = Some(prov);
        }
        Ok(doc)
    }

    fn migrate_value(val: &mut serde_json::Value, from_version: u32) {
        if let Some(obj) = val.as_object_mut() {
            if from_version < 2 {
                obj.insert(
                    "schema_version".to_string(),
                    serde_json::Value::from(CURRENT_SCHEMA_VERSION),
                );
                obj.entry("rollback_count".to_string())
                    .or_insert(serde_json::Value::Null);
            }
        }
    }

    pub fn repair_ids(&mut self) -> Result<(), CoreError> {
        let mut seen = HashSet::new();
        let mut max_id = 0u32;
        for f in &self.features {
            if f.id == 0 || f.id == u32::MAX {
                return Err(CoreError::InvalidDocument(format!(
                    "Ungültige Feature-ID #{} (0 und u32::MAX sind reserviert)",
                    f.id
                )));
            }
            if !seen.insert(f.id) {
                return Err(CoreError::InvalidDocument(format!(
                    "Doppelte Feature-ID #{}",
                    f.id
                )));
            }
            max_id = max_id.max(f.id);
        }
        if self.next_id <= max_id {
            self.next_id = max_id.checked_add(1).ok_or_else(|| {
                CoreError::InvalidDocument("Feature-ID Überlauf (u32::MAX)".to_string())
            })?;
        }
        if let Some(rc) = self.rollback_count {
            self.rollback_count = Some(rc.min(self.features.len()));
        }
        self.schema_version = CURRENT_SCHEMA_VERSION;
        Ok(())
    }
}

fn format_clean_param_number(val: f64) -> String {
    if !val.is_finite() {
        return "0".to_string();
    }
    let v = if val.abs() < 1e-12 { 0.0 } else { val };
    if (v - v.round()).abs() < 1e-6 && v.abs() < 1e12 {
        return format!("{}", v.round() as i64);
    }
    let s = format!("{v:.6}");
    let trimmed = s.trim_end_matches('0').trim_end_matches('.');
    if trimmed.is_empty() || trimmed == "-0" {
        "0".to_string()
    } else {
        trimmed.to_string()
    }
}

fn is_plain_numeric_literal(expr: &str) -> bool {
    let trimmed = expr.trim();
    !trimmed.is_empty() && trimmed.parse::<f64>().is_ok_and(f64::is_finite)
}

fn is_valid_param_ident(expr: &str) -> Option<&str> {
    let trimmed = expr.trim();
    let mut chars = trimmed.chars();
    let first = chars.next()?;
    if !(first.is_ascii_alphabetic() || first == '_') {
        return None;
    }
    if !chars.all(|c| c.is_ascii_alphanumeric() || c == '_') {
        return None;
    }
    if trimmed.eq_ignore_ascii_case("pi") {
        return None;
    }
    Some(trimmed)
}

fn field_matches_alias(bound_field: &str, query_field: &str) -> bool {
    if bound_field == query_field {
        return true;
    }
    matches!(
        (bound_field, query_field),
        ("dist1_mm", "distance_1_mm")
            | ("distance_1_mm", "dist1_mm")
            | ("dist2_mm", "distance_2_mm")
            | ("distance_2_mm", "dist2_mm")
            | ("angle_deg", "draft_angle_deg")
            | ("draft_angle_deg", "angle_deg")
            | ("target_diameter_mm", "diameter_mm")
            | ("diameter_mm", "target_diameter_mm")
            | ("target_depth_mm", "depth_mm")
            | ("depth_mm", "target_depth_mm")
    )
}

fn format_dim_label_number(val: f64, old_token: &str, keep_one_decimal_if_had_dec: bool) -> String {
    let used_comma = old_token.contains(',');
    let had_dec = used_comma || old_token.contains('.');
    let v = if val.abs() < 1e-12 { 0.0 } else { val };
    let is_int = (v - v.round()).abs() < 1e-4 && v.abs() < 1e12;
    let mut out = if is_int && !(keep_one_decimal_if_had_dec && had_dec) {
        format!("{}", v.round() as i64)
    } else if is_int {
        format!("{:.1}", v.round())
    } else {
        let s = format!("{v:.2}");
        let t = s.trim_end_matches('0').trim_end_matches('.');
        if keep_one_decimal_if_had_dec && had_dec && !t.contains('.') {
            format!("{t}.0")
        } else {
            t.to_string()
        }
    };
    if used_comma {
        out = out.replace('.', ",");
    }
    out
}

fn parse_dim_token(tok: &str) -> Option<f64> {
    if !tok.bytes().any(|b| b.is_ascii_digit()) {
        return None;
    }
    let normalized = tok.replace(',', ".");
    normalized.parse::<f64>().ok().filter(|v| v.is_finite())
}

fn scan_leading_dim_token_len(s: &str) -> Option<usize> {
    let bytes = s.as_bytes();
    let mut i = 0usize;
    let mut digits = 0usize;
    let mut saw_sep = false;
    while i < bytes.len() {
        let b = bytes[i];
        if b.is_ascii_digit() {
            digits += 1;
            i += 1;
        } else if (b == b'.' || b == b',')
            && !saw_sep
            && digits > 0
            && i + 1 < bytes.len()
            && bytes[i + 1].is_ascii_digit()
        {
            saw_sep = true;
            i += 1;
        } else {
            break;
        }
    }
    if digits > 0 {
        Some(i)
    } else {
        None
    }
}

fn replace_paren_dim_token(
    name: &str,
    prefix: &str,
    suffix: &str,
    new_val: f64,
    keep_one_decimal_if_had_dec: bool,
) -> Option<String> {
    if !new_val.is_finite() || new_val <= 0.0 {
        return None;
    }
    let open = name.rfind('(')?;
    let close_rel = name[open + 1..].find(')')?;
    let inner_start = open + 1;
    let inner_end = inner_start + close_rel;
    let inner = &name[inner_start..inner_end];

    let mut search_from = 0usize;
    while search_from <= inner.len() {
        let rest = inner.get(search_from..)?;
        if prefix.is_empty() {
            let suf_rel = rest.find(suffix)?;
            let suf_abs = search_from + suf_rel;
            let after_suf = inner.get(suf_abs + suffix.len()..).unwrap_or("");
            let valid_after = after_suf.is_empty()
                || after_suf.starts_with(' ')
                || after_suf.starts_with(',')
                || after_suf.starts_with(';');
            if valid_after {
                let before = &inner[..suf_abs];
                let mut num_start = suf_abs;
                let mut saw_sep = false;
                let mut digit_count = 0usize;
                for (idx, ch) in before.char_indices().rev() {
                    if ch.is_ascii_digit() {
                        digit_count += 1;
                        num_start = idx;
                    } else if (ch == '.' || ch == ',')
                        && !saw_sep
                        && digit_count > 0
                        && idx > 0
                        && before
                            .as_bytes()
                            .get(idx - 1)
                            .is_some_and(u8::is_ascii_digit)
                    {
                        saw_sep = true;
                        num_start = idx;
                    } else {
                        break;
                    }
                }
                if digit_count > 0 {
                    let prev_char = inner[..num_start].chars().next_back();
                    let valid_before = matches!(prev_char, None | Some(' ' | '\t'));
                    if valid_before {
                        let old_tok = &inner[num_start..suf_abs];
                        if let Some(old_val) = parse_dim_token(old_tok) {
                            if (old_val - new_val).abs() <= 1e-4 {
                                return None;
                            }
                            let formatted = format_dim_label_number(
                                new_val,
                                old_tok,
                                keep_one_decimal_if_had_dec,
                            );
                            let mut out = String::with_capacity(name.len() + 4);
                            out.push_str(&name[..inner_start + num_start]);
                            out.push_str(&formatted);
                            out.push_str(&name[inner_start + suf_abs..]);
                            return Some(out);
                        }
                    }
                }
            }
            search_from = suf_abs + suffix.len().max(1);
        } else {
            let pref_rel = rest.find(prefix)?;
            let pref_abs = search_from + pref_rel;
            let prev_char = inner[..pref_abs].chars().next_back();
            let valid_before = matches!(prev_char, None | Some(' ' | '\t' | ','));
            let num_start = pref_abs + prefix.len();
            if valid_before {
                if let Some(num_len) = inner.get(num_start..).and_then(scan_leading_dim_token_len) {
                    let num_end = num_start + num_len;
                    let after_num = inner.get(num_end..).unwrap_or("");
                    let suffix_ok = if suffix.is_empty() {
                        after_num.is_empty()
                            || after_num.starts_with(' ')
                            || after_num.starts_with(',')
                            || after_num.starts_with(';')
                    } else if let Some(after_suf) = after_num.strip_prefix(suffix) {
                        after_suf.is_empty()
                            || after_suf.starts_with(' ')
                            || after_suf.starts_with(',')
                            || after_suf.starts_with(';')
                    } else {
                        false
                    };
                    if suffix_ok {
                        let old_tok = &inner[num_start..num_end];
                        if let Some(old_val) = parse_dim_token(old_tok) {
                            if (old_val - new_val).abs() <= 1e-4 {
                                return None;
                            }
                            let formatted = format_dim_label_number(
                                new_val,
                                old_tok,
                                keep_one_decimal_if_had_dec,
                            );
                            let mut out = String::with_capacity(name.len() + 4);
                            out.push_str(&name[..inner_start + num_start]);
                            out.push_str(&formatted);
                            out.push_str(&name[inner_start + num_end..]);
                            return Some(out);
                        }
                    }
                }
            }
            search_from = pref_abs + prefix.len().max(1);
        }
    }
    None
}
