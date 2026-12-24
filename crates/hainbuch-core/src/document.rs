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
use hainbuch_kernel::{BrepSolid, KernelError, KernelErrorCode, MassProperties, RenderMesh};
use hainbuch_sketch::{Sketch2D, Sketch3D};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::time::Instant;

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
        boundary_3d: Vec<[f64; 3]>,
        thickness_mm: f64,
    },
    /// Surface modeling: stitch/sew B-Rep faces within `tolerance_mm` into a watertight solid (`BRepBuilderAPI_Sewing`).
    SurfaceKnit {
        tolerance_mm: f64,
    },
    /// Surface modeling: developable ruled surface solid/shell between two 3D closed profile loops.
    RuledSurface {
        loop_a_3d: Vec<[f64; 3]>,
        loop_b_3d: Vec<[f64; 3]>,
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
    /// Surface modeling: curvature-guided (G2/plate-energy) boundary patch solid with interior guide points
    /// and optional G1-tangent support face (`support_face_id`).
    BoundaryPatchG2 {
        boundary_3d: Vec<[f64; 3]>,
        #[serde(default)]
        interior_guides_3d: Vec<[f64; 3]>,
        thickness_mm: f64,
        #[serde(default)]
        support_face_id: Option<u32>,
    },
    /// Pro Surfacing: smooth guide-curve loft / variable-section sweep morphing `start_loop_3d` into
    /// `end_loop_3d` along a 3D $C^2$ guide rail with optional axial twist.
    GuideLoft {
        start_loop_3d: Vec<[f64; 3]>,
        end_loop_3d: Vec<[f64; 3]>,
        guide_curve_3d: Vec<[f64; 3]>,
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
/// BREP (`.brep`/`.brp`), or watertight STL (`.stl`) by automatic file-extension dispatch.
pub fn import_cad_file(path: &Path) -> Result<BrepSolid, KernelError> {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "step" | "stp" => BrepSolid::import_step(path),
        "iges" | "igs" => BrepSolid::import_iges(path),
        "brep" | "brp" => BrepSolid::import_brep(path),
        "stl" => BrepSolid::import_stl(path),
        "" => BrepSolid::import_step(path),
        other => Err(KernelError {
            code: KernelErrorCode::InvalidInput,
            message: format!(
                "Nicht unterstuetztes CAD-Importformat '.{other}' (unterstuetzt: .step, .stp, .iges, .igs, .brep, .brp, .stl)"
            ),
        }),
    }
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

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartDocument {
    #[serde(default = "legacy_schema_version")]
    pub schema_version: u32,
    pub name: String,
    pub material: MaterialKind,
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
    /// Persistent 3D MBD / PMI datum tags saved natively in `.hcad` documents.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_datums: Vec<crate::drawing::DatumTag>,
    /// Persistent 3D MBD / PMI GD&T feature control frames saved natively in `.hcad` documents.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_gdt: Vec<crate::drawing::GdtCallout>,
    #[serde(default)]
    next_id: FeatureId,
}

struct PreparedEvalPlan {
    resolved_parameters: HashMap<String, f64>,
    eval_features: Vec<FeatureNode>,
    pre_diagnostics: Vec<FeatureDiagnostic>,
    blocked_features: HashSet<FeatureId>,
    geometry_stale: bool,
}

impl PartDocument {
    pub fn empty(name: impl Into<String>) -> Self {
        Self {
            schema_version: CURRENT_SCHEMA_VERSION,
            name: name.into(),
            material: MaterialKind::AlloySteel42CrMo4,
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
            pmi_datums: Vec::new(),
            pmi_gdt: Vec::new(),
            next_id: 1,
        }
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
        for g in &mut self.pmi_gdt {
            sync_one(
                &mut g.target_face_id,
                &mut g.tnp_face_key,
                &mut g.target_face_signature,
            );
        }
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
            FeatureKind::SketchOnFace { face_id, .. }
            | FeatureKind::MoveFace { face_id, .. }
            | FeatureKind::SplitFace { face_id, .. }
            | FeatureKind::ThickenSurface { face_id, .. }
            | FeatureKind::SurfaceExtend { face_id, .. } => {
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
            FeatureKind::BoundaryPatchG2 {
                support_face_id: Some(fid),
                ..
            } if *fid > 0 => {
                if let Some(k) = registry.face_id_to_key.get(fid) {
                    face_keys.push(k.clone());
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

    /// Creates a realistic parametric Hainbuch precision clamping flange on launch.
    pub fn sample_hainbuch_flange() -> Self {
        let mut doc = Self::empty("Hainbuch_Spannflansch_DN110");
        doc.material = MaterialKind::AlloySteel42CrMo4;
        doc.set_parameter("Flansch_D", "110", "mm", "Aussendurchmesser Grundflansch");
        doc.set_parameter("Flansch_H", "18", "mm", "Flanschhoehe");
        doc.set_parameter("Nabe_H", "28", "mm", "Spannnabenhoehe");
        doc.set_parameter(
            "Lochkreis_D",
            "Flansch_D * 0.8",
            "mm",
            "Lochkreisdurchmesser 6x M10",
        );
        doc.set_parameter("Verrundung_R", "1.0", "mm", "Kantenverrundung");

        // 1. Base Flange Sketch (Ø110 mm on Top Plane)
        let mut sk_base = Sketch2D::new();
        let base_circle_id = sk_base.add_circle(0.0, 0.0, 55.0, false);
        let sk_base_id = doc.push_feature(
            "Skizze1 (Grundflansch Ø110)",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_base,
            },
        );

        let ext_base_id = doc.push_feature(
            "Austragen1 (Flansch 18 mm)",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_base_id,
                depth_mm: 18.0,
                symmetric: false,
                reverse: false,
            },
        );

        // 2. Precision Clamping Hub Sketch (Ø64 mm at Y = 18 mm)
        let mut sk_hub = Sketch2D::new();
        sk_hub.add_circle(0.0, 0.0, 32.0, false);
        let sk_hub_id = doc.push_feature(
            "Skizze2 (Spannnabe Ø64)",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 18.0),
                plane_feature_id: None,
                sketch: sk_hub,
            },
        );

        let ext_hub_id = doc.push_feature(
            "Austragen2 (Spannnabe)",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_hub_id,
                depth_mm: 28.0,
                symmetric: false,
                reverse: false,
            },
        );

        // 3. Keyway / Indexing Slot Sketch on top of hub (cleanly exits OD without slivers)
        let mut sk_key = Sketch2D::new();
        sk_key.add_rectangle(0.0, 29.0, 12.0, 18.0, false);
        let sk_key_id = doc.push_feature(
            "Skizze3 (Mitnehmernut)",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 36.0),
                plane_feature_id: None,
                sketch: sk_key,
            },
        );

        doc.push_feature(
            "Schnitt1 (Mitnehmernut)",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_key_id,
                depth_mm: 14.0,
                through_all: false,
                symmetric: false,
                reverse: false,
            },
        );

        // 4. Central Precision Bore (Ø34 mm through all)
        let mut sk_bore = Sketch2D::new();
        sk_bore.add_circle(0.0, 0.0, 17.0, false);
        let sk_bore_id = doc.push_feature(
            "Skizze4 (Zentralbohrung Ø34)",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_bore,
            },
        );

        doc.push_feature(
            "Schnitt2 (Durchgangsbohrung)",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_bore_id,
                depth_mm: 60.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );

        // 5. 6x M10 Mounting Bolt Circle (Ø88 mm pitch circle, Ø10.5 mm clearance holes)
        let lochkreis_id = doc.push_feature(
            "Lochkreis1 (6× M10, TK Ø88)",
            FeatureKind::CircularHolePattern {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                bolt_circle_dia_mm: 88.0,
                hole_dia_mm: 10.5,
                count: 6,
                start_angle_deg: 0.0,
                depth_mm: 24.0,
                through_all: true,
            },
        );

        // 6. Machined Edge Fillet (1.0 mm)
        let fillet_id = doc.push_feature(
            "Verrundung1 (R1,0 mm)",
            FeatureKind::Fillet {
                edge_ids: Vec::new(),
                edge_signatures: Vec::new(),
                radius_mm: 1.0,
                radius_end_mm: None,
            },
        );

        // Live parametric bindings so editing any global flange parameter updates the 3D solid.
        doc.bind_parameter(
            sk_base_id,
            format!("circle_radius:{base_circle_id}"),
            "Flansch_D * 0.5",
        );
        doc.bind_parameter(ext_base_id, "depth_mm", "Flansch_H");
        doc.bind_parameter(sk_hub_id, "offset_mm", "Flansch_H");
        doc.bind_parameter(ext_hub_id, "depth_mm", "Nabe_H");
        doc.bind_parameter(sk_key_id, "offset_mm", "Flansch_H + Nabe_H - 10");
        doc.bind_parameter(lochkreis_id, "bolt_circle_dia_mm", "Lochkreis_D");
        doc.bind_parameter(fillet_id, "radius_mm", "Verrundung_R");

        doc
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
            Some(m) => face_ids
                .iter()
                .filter_map(|&fid| {
                    m.faces
                        .iter()
                        .find(|f| f.id == fid)
                        .map(FaceSignature::from)
                })
                .collect(),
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
                interior_guides_3d,
                thickness_mm,
                support_face_id: None,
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
        } else if let Some(base_mat) = self.config_baseline_material {
            self.material = base_mat;
        }
        self.active_configuration = Some(cfg.name);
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

    pub fn save_to_file(&self, path: &Path) -> Result<(), CoreError> {
        let mut out = self.clone();
        out.schema_version = CURRENT_SCHEMA_VERSION;
        let json = serde_json::to_string_pretty(&out)?;
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)?;
            }
        }
        static TMP_COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let seq = TMP_COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let stem = path.file_name().and_then(|n| n.to_str()).unwrap_or("part");
        let tmp_path = path.with_file_name(format!(".{stem}.{}.{seq}.tmp", std::process::id()));
        std::fs::write(&tmp_path, json)?;
        if let Err(e) = std::fs::rename(&tmp_path, path) {
            let _ = std::fs::remove_file(&tmp_path);
            return Err(e.into());
        }
        Ok(())
    }

    pub fn load_from_file(path: &Path) -> Result<Self, CoreError> {
        let json = std::fs::read_to_string(path)?;
        Self::from_json_str(&json)
    }

    pub fn from_json_str(s: &str) -> Result<Self, CoreError> {
        Self::from_json_value(serde_json::from_str(s)?)
    }

    pub fn from_json_slice(bytes: &[u8]) -> Result<Self, CoreError> {
        Self::from_json_value(serde_json::from_slice(bytes)?)
    }

    fn from_json_value(mut val: serde_json::Value) -> Result<Self, CoreError> {
        let version = match val.get("schema_version") {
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
        Self::migrate_value(&mut val, version);
        let mut doc: Self = serde_json::from_value(val)?;
        doc.repair_ids()?;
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

    /// Extracts the repair parameter name, original numeric value, and sorted persistent TNP keys
    /// for `(feature_id, measure)` so a [`crate::failure::RepairProvenance`] stamp can bind a
    /// failure report to the exact document revision and topology references that produced it.
    pub(crate) fn extract_repair_binding(
        &self,
        feature_id: FeatureId,
        measure: crate::failure::FitMeasure,
    ) -> Option<(String, f64, Vec<String>)> {
        let node = self.features.iter().find(|f| f.id == feature_id)?;
        let (param_name, orig_val) = match (&node.kind, measure) {
            (
                FeatureKind::Fillet {
                    radius_mm,
                    radius_end_mm,
                    ..
                },
                crate::failure::FitMeasure::Radius,
            ) => {
                let eff = radius_end_mm
                    .filter(|r2| r2.is_finite())
                    .map_or(*radius_mm, |r2| radius_mm.max(r2));
                ("radius_mm".to_string(), eff)
            }
            (
                FeatureKind::Chamfer { distance_mm, .. },
                crate::failure::FitMeasure::ChamferDistance,
            ) => ("distance_mm".to_string(), *distance_mm),
            (
                FeatureKind::AsymmetricChamfer {
                    dist1_mm, dist2_mm, ..
                },
                crate::failure::FitMeasure::ChamferDistance,
            ) => ("dist1_mm/dist2_mm".to_string(), dist1_mm.max(*dist2_mm)),
            (
                FeatureKind::Shell {
                    thickness_mm,
                    face_thickness_overrides,
                    ..
                },
                crate::failure::FitMeasure::WallThickness,
            ) => {
                let eff = face_thickness_overrides
                    .iter()
                    .fold(*thickness_mm, |acc, &(_, ov_t)| {
                        if ov_t.is_finite() {
                            acc.max(ov_t)
                        } else {
                            acc
                        }
                    });
                ("thickness_mm".to_string(), eff)
            }
            _ => return None,
        };
        let mut keys = Vec::new();
        if let Some(edges) = self.tnp_edge_refs.get(&feature_id) {
            for k in edges {
                keys.push(serde_json::to_string(k).unwrap_or_else(|_| format!("{k:?}")));
            }
        }
        if let Some(faces) = self.tnp_face_refs.get(&feature_id) {
            for k in faces {
                keys.push(serde_json::to_string(k).unwrap_or_else(|_| format!("{k:?}")));
            }
        }
        keys.sort();
        Some((param_name, orig_val, keys))
    }

    /// Verifies that EVERY dimension governed by `fit.measure` on `feature_id` (including
    /// variable fillet `radius_end_mm`, BOTH asymmetric chamfer distances `dist1_mm` & `dist2_mm`,
    /// and ALL shell `face_thickness_overrides`) satisfies `fit.is_satisfied_by(...)`.
    pub(crate) fn feature_satisfies_geometry_fit(
        &self,
        feature_id: FeatureId,
        fit: &crate::failure::GeometryFit,
    ) -> Result<f64, String> {
        let Some(node) = self.features.iter().find(|f| f.id == feature_id) else {
            return Err(format!("Feature #{feature_id} nicht gefunden"));
        };
        let check_val = |label: &str, v: f64| -> Result<(), String> {
            if !fit.is_satisfied_by(v) {
                return Err(format!(
                    "Parameter '{label}' = {} {} verletzt zertifizierte Grenze {}",
                    crate::failure::GeometryFit::format_size_value(v),
                    fit.measure.unit(),
                    fit.format_bound_de()
                ));
            }
            Ok(())
        };
        match (&node.kind, fit.measure) {
            (
                FeatureKind::Fillet {
                    radius_mm,
                    radius_end_mm,
                    ..
                },
                crate::failure::FitMeasure::Radius,
            ) => {
                check_val("radius_mm", *radius_mm)?;
                if let Some(r2) = *radius_end_mm {
                    check_val("radius_end_mm", r2)?;
                }
                Ok(*radius_mm)
            }
            (
                FeatureKind::Chamfer { distance_mm, .. },
                crate::failure::FitMeasure::ChamferDistance,
            ) => {
                check_val("distance_mm", *distance_mm)?;
                Ok(*distance_mm)
            }
            (
                FeatureKind::AsymmetricChamfer {
                    dist1_mm, dist2_mm, ..
                },
                crate::failure::FitMeasure::ChamferDistance,
            ) => {
                check_val("dist1_mm", *dist1_mm)?;
                check_val("dist2_mm", *dist2_mm)?;
                Ok(match fit.bound {
                    crate::failure::FitBound::AtMost => dist1_mm.max(*dist2_mm),
                    crate::failure::FitBound::AtLeast => dist1_mm.min(*dist2_mm),
                })
            }
            (
                FeatureKind::Shell {
                    thickness_mm,
                    face_thickness_overrides,
                    ..
                },
                crate::failure::FitMeasure::WallThickness,
            ) => {
                check_val("thickness_mm", *thickness_mm)?;
                for &(fid, ov_t) in face_thickness_overrides {
                    check_val(&format!("face_thickness_overrides[{fid}]"), ov_t)?;
                }
                Ok(*thickness_mm)
            }
            _ => Err(format!(
                "Feature #{feature_id} besitzt keinen passenden {:?}-Parameter",
                fit.measure
            )),
        }
    }

    /// Builds a cryptographic & topological [`crate::failure::RepairProvenance`] binding
    /// `(feature_id, measure)` to the current document revision hash and persistent TNP references.
    pub fn build_repair_provenance(
        &self,
        feature_id: FeatureId,
        measure: crate::failure::FitMeasure,
        doc_hash: &crate::evidence::ContentHash,
    ) -> Option<crate::failure::RepairProvenance> {
        let (parameter_name, original_value, tnp_ref_keys) =
            self.extract_repair_binding(feature_id, measure)?;
        Some(crate::failure::RepairProvenance {
            doc_hash: doc_hash.clone(),
            feature_id,
            parameter_name,
            original_value,
            tnp_ref_keys,
        })
    }

    /// Applies a verified [`crate::failure::GeometryFit`] repair bound directly to a single
    /// [`FeatureKind`] (shared single source of truth for committed document repairs AND live
    /// pending-feature previews in Desktop/Web).
    ///
    /// Guarantees every mutated dimension (including variable fillet `radius_end_mm`, asymmetric
    /// chamfer `dist1_mm`/`dist2_mm`, and shell `face_thickness_overrides`) satisfies
    /// `fit.is_satisfied_by(...)` for BOTH `FitBound::AtMost` and `FitBound::AtLeast`, while
    /// preserving already-compliant primary values when only a secondary override/end-radius failed.
    pub fn apply_geometry_fit_to_kind(
        kind: &mut FeatureKind,
        label: &str,
        fit: &crate::failure::GeometryFit,
    ) -> Result<String, String> {
        let Some(target_val) = fit.suggested_repair_value() else {
            return Err(
                "Kein gueltiger grenzwertkonformer Reparaturwert im GeometryFit enthalten".into(),
            );
        };
        if !fit.is_satisfied_by(target_val) {
            return Err(format!(
                "Interner Sicherheitsabbruch: Reparaturwert {} verletzt Grenze {}",
                crate::failure::GeometryFit::format_size_value(target_val),
                fit.format_bound_de()
            ));
        }
        let target_str = crate::failure::GeometryFit::format_size_value(target_val);
        match (kind, fit.measure) {
            (
                FeatureKind::Fillet {
                    radius_mm,
                    radius_end_mm,
                    ..
                },
                crate::failure::FitMeasure::Radius,
            ) => {
                let end_violates = radius_end_mm.is_some_and(|r2| !fit.is_satisfied_by(r2));
                if !fit.is_satisfied_by(*radius_mm) || !end_violates {
                    *radius_mm = target_val;
                }
                if let Some(r2) = radius_end_mm.as_mut() {
                    if !fit.is_satisfied_by(*r2) {
                        *r2 = target_val;
                    }
                }
                Ok(format!(
                    "'{label}': Radius auf {target_str} mm angepasst ({})",
                    fit.format_bound_de()
                ))
            }
            (
                FeatureKind::Chamfer { distance_mm, .. },
                crate::failure::FitMeasure::ChamferDistance,
            ) => {
                *distance_mm = target_val;
                Ok(format!(
                    "'{label}': Fasenabstand auf {target_str} mm angepasst ({})",
                    fit.format_bound_de()
                ))
            }
            (
                FeatureKind::AsymmetricChamfer {
                    dist1_mm, dist2_mm, ..
                },
                crate::failure::FitMeasure::ChamferDistance,
            ) => {
                let d1_orig = *dist1_mm;
                let d2_orig = *dist2_mm;
                let (new_d1, new_d2) = match fit.bound {
                    crate::failure::FitBound::AtMost => {
                        let max_d = d1_orig.max(d2_orig);
                        if d1_orig.is_finite()
                            && d2_orig.is_finite()
                            && max_d.is_finite()
                            && max_d > 1e-12
                            && d1_orig > 0.0
                            && d2_orig > 0.0
                        {
                            let scale = target_val / max_d;
                            let s1 = fit
                                .round_within_bound(d1_orig * scale)
                                .unwrap_or(target_val);
                            let s2 = fit
                                .round_within_bound(d2_orig * scale)
                                .unwrap_or(target_val);
                            (s1, s2)
                        } else {
                            (target_val, target_val)
                        }
                    }
                    crate::failure::FitBound::AtLeast => {
                        let min_d = d1_orig.min(d2_orig);
                        if d1_orig.is_finite()
                            && d2_orig.is_finite()
                            && min_d.is_finite()
                            && min_d > 1e-12
                            && d1_orig > 0.0
                            && d2_orig > 0.0
                        {
                            let scale = (target_val / min_d).max(1.0);
                            let s1 = fit
                                .round_within_bound(d1_orig * scale)
                                .unwrap_or(target_val);
                            let s2 = fit
                                .round_within_bound(d2_orig * scale)
                                .unwrap_or(target_val);
                            (s1, s2)
                        } else {
                            (target_val, target_val)
                        }
                    }
                };
                if !fit.is_satisfied_by(new_d1) || !fit.is_satisfied_by(new_d2) {
                    return Err(format!(
                        "Asymmetrische Fase konnte nicht grenzwertkonform skaliert werden ({})",
                        fit.format_bound_de()
                    ));
                }
                *dist1_mm = new_d1;
                *dist2_mm = new_d2;
                Ok(format!(
                    "'{label}': Fasenabstaende auf {}/{} mm angepasst ({})",
                    crate::failure::GeometryFit::format_size_value(new_d1),
                    crate::failure::GeometryFit::format_size_value(new_d2),
                    fit.format_bound_de()
                ))
            }
            (
                FeatureKind::Shell {
                    thickness_mm,
                    face_thickness_overrides,
                    ..
                },
                crate::failure::FitMeasure::WallThickness,
            ) => {
                let any_override_violates = face_thickness_overrides
                    .iter()
                    .any(|(_, ov_t)| !fit.is_satisfied_by(*ov_t));
                if !fit.is_satisfied_by(*thickness_mm) || !any_override_violates {
                    *thickness_mm = target_val;
                }
                for (_, ov_t) in face_thickness_overrides.iter_mut() {
                    if !fit.is_satisfied_by(*ov_t) {
                        *ov_t = target_val;
                    }
                }
                Ok(format!(
                    "'{label}': Wandstaerke auf {target_str} mm angepasst ({})",
                    fit.format_bound_de()
                ))
            }
            _ => Err(format!(
                "Feature '{label}' unterstuetzt keine automatische {:?}-Reparatur",
                fit.measure
            )),
        }
    }

    /// Applies a [`crate::failure::GeometryFit`] repair bound with **mandatory** cryptographic &
    /// topological [`crate::failure::RepairProvenance`] verification.
    ///
    /// Strictly verifies that the live `PartDocument` SHA-256 hash, target feature ID, parameter
    /// binding, original parameter value, and persistent TNP keys still match the exact revision
    /// that produced the failure report, and rejects equation-driven parameter bindings.
    ///
    /// NOTE: This mutates the parameter only (`BoundConformingUnverified`). For full transactional
    /// commit gated by a live OpenCASCADE B-Rep rebuild, prefer
    /// [`Self::apply_transactional_geometry_fit_repair`] or `command_engine`.
    pub fn apply_verified_geometry_fit_repair(
        &mut self,
        feature_id: FeatureId,
        fit: &crate::failure::GeometryFit,
        expected_provenance: &crate::failure::RepairProvenance,
    ) -> Result<String, String> {
        let live_hash = crate::evidence::ContentHash::from_json(self);
        self.apply_verified_geometry_fit_repair_for_revision(
            feature_id,
            fit,
            expected_provenance,
            &live_hash,
        )
    }

    pub(crate) fn apply_verified_geometry_fit_repair_for_revision(
        &mut self,
        feature_id: FeatureId,
        fit: &crate::failure::GeometryFit,
        expected_provenance: &crate::failure::RepairProvenance,
        live_hash: &crate::evidence::ContentHash,
    ) -> Result<String, String> {
        if expected_provenance.feature_id != feature_id {
            return Err(format!(
                "Reparaturvorschlag gehoert zu Feature #{}, nicht zu Feature #{feature_id}",
                expected_provenance.feature_id
            ));
        }
        if *live_hash != expected_provenance.doc_hash {
            return Err(
                "Reparaturvorschlag veraltet: Das Modell wurde seit der Diagnose geaendert (Dokument-Hash weicht ab) — bitte neu berechnen."
                    .into(),
            );
        }
        let Some((live_param, live_val, live_tnp)) =
            self.extract_repair_binding(feature_id, fit.measure)
        else {
            return Err(format!(
                "Reparaturvorschlag veraltet: Feature #{feature_id} besitzt keinen passenden {:?}-Parameter mehr",
                fit.measure
            ));
        };
        if live_param != expected_provenance.parameter_name
            || (live_val - expected_provenance.original_value).abs() > 1e-9
        {
            return Err(format!(
                "Reparaturvorschlag veraltet: Parameter '{}' hat sich von {:.6} auf {:.6} geaendert",
                expected_provenance.parameter_name, expected_provenance.original_value, live_val
            ));
        }
        if live_tnp != expected_provenance.tnp_ref_keys {
            return Err(
                "Reparaturvorschlag veraltet: Persistente TNP-Referenzen des Features wurden seit der Diagnose geaendert."
                    .into(),
            );
        }

        // Guard against equation-driven parameter bindings that would silently overwrite the repair on rebuild
        let controlled_fields: &[&str] = match fit.measure {
            crate::failure::FitMeasure::Radius => &["radius_mm", "radius_end_mm"],
            crate::failure::FitMeasure::ChamferDistance => &[
                "distance_mm",
                "dist1_mm",
                "distance_1_mm",
                "dist2_mm",
                "distance_2_mm",
            ],
            crate::failure::FitMeasure::WallThickness => &["thickness_mm"],
            _ => &[],
        };
        if let Some(binding) = self
            .parameter_bindings
            .iter()
            .find(|b| b.feature_id == feature_id && controlled_fields.contains(&b.field.as_str()))
        {
            return Err(format!(
                "Feature #{feature_id} wird ueber die Gleichungsbindung '{} = {}' gesteuert — bitte den globalen Parameter anpassen (Ziel: {}).",
                binding.field,
                binding.expr,
                fit.format_bound_de()
            ));
        }

        let Some(node) = self.features.iter_mut().find(|f| f.id == feature_id) else {
            return Err(format!("Feature #{feature_id} nicht gefunden"));
        };
        let label = node.name.clone();
        Self::apply_geometry_fit_to_kind(&mut node.kind, &label, fit)
    }

    /// Transactionally applies a provenance-verified [`crate::failure::GeometryFit`] repair AND
    /// verifies full geometric feasibility via [`crate::failure::GeometryVerificationPolicy::strict`]
    /// on a live speculative OpenCASCADE B-Rep rebuild BEFORE committing any mutation.
    ///
    /// On verification pass, commits BOTH the verified candidate document AND the exact verified
    /// `RebuildCache` + `RebuildOutput` atomically (zero redundant second unverified rebuild).
    pub fn apply_transactional_geometry_fit_repair(
        &mut self,
        feature_id: FeatureId,
        fit: &crate::failure::GeometryFit,
        expected_provenance: &crate::failure::RepairProvenance,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> Result<(crate::failure::TransactionalRepairOutcome, RebuildOutput), String> {
        if !linear_deflection.is_finite() || linear_deflection <= 0.0 {
            return Err("linear_deflection muss endlich und > 0 sein".into());
        }
        // Validate provenance, parameter bindings, and bound conformance FIRST so rejected/stale
        // repairs NEVER touch or warm the caller's `RebuildCache`!
        let mut candidate = self.clone();
        let summary_de =
            candidate.apply_verified_geometry_fit_repair(feature_id, fit, expected_provenance)?;
        let Some((param_name, _, tnp_ref_keys)) =
            candidate.extract_repair_binding(feature_id, fit.measure)
        else {
            return Err(format!(
                "Repariertes Feature #{feature_id} besitzt keinen passenden {:?}-Parameter",
                fit.measure
            ));
        };
        let attempted_val = candidate.feature_satisfies_geometry_fit(feature_id, fit)?;

        // Capture pre-repair non-target error features on a warm baseline (O(1) on warm hit) so
        // we detect any newly introduced downstream breakage while allowing repairs on parts with
        // unrelated pre-existing errors.
        let mut baseline_non_target_errors = self.cached_error_features(cache, linear_deflection);
        baseline_non_target_errors.remove(&feature_id);

        // Speculative staged rebuild reading warm prefix entries from `cache` with ZERO mutations
        // to `cache` until strict verification succeeds!
        let (build, staged_commit) =
            candidate.rebuild_staged_against_cache(cache, linear_deflection);
        let policy = crate::failure::GeometryVerificationPolicy::strict();
        let verified_vol = match policy.verify_rebuild_for_feature_in_document(
            &candidate,
            &build,
            feature_id,
            &baseline_non_target_errors,
        ) {
            Ok(vol) => vol,
            Err(reason) => {
                return Err(format!(
                    "Geometrie-Reparatur abgebrochen (BoundConformingButInfeasible bei {} {}): {reason} — Originalmodell unveraendert.",
                    crate::failure::GeometryFit::format_size_value(attempted_val),
                    fit.measure.unit()
                ));
            }
        };

        // Atomically commit BOTH verified document AND staged cache delta (preserving cache budget,
        // eviction counters, warm prefix, and unaffected selective caches — zero second rebuild!).
        *self = candidate;
        staged_commit.commit_into(cache);
        let verification = crate::failure::RepairVerificationStatus::GeometricallyVerified {
            verified_value: attempted_val,
            rebuilt_volume_mm3: verified_vol,
        };
        let record = crate::failure::RepairVerificationRecord {
            feature_id,
            parameter_name: param_name,
            tnp_ref_keys,
            verified_value: Some(attempted_val),
            status: verification.clone(),
        };
        let outcome = crate::failure::TransactionalRepairOutcome {
            summary_de,
            verification,
            record,
        };
        Ok((outcome, build))
    }

    /// Evaluates the feature tree sequentially through OpenCASCADE up to the rollback bar.
    /// Repairs a broken/ambiguous topological reference (`MissingReference`, `AmbiguousReference`,
    /// `ReferenceUncertain`) on `feature_id` by re-binding it to newly picked 3D face/edge IDs,
    /// clearing stale geometric signatures and stale TNP history entries so the next rebuild
    /// binds cleanly to the replacement topology.
    pub fn repair_broken_reference(
        &mut self,
        feature_id: FeatureId,
        replacement_face_ids: &[u32],
        replacement_edge_ids: &[u32],
    ) -> Result<String, String> {
        {
            let mut seen_f = HashSet::new();
            for &id in replacement_face_ids {
                if id == 0 {
                    return Err("Ungueltige Ersatz-Flaechen-ID #0 abgelehnt".into());
                }
                if !seen_f.insert(id) {
                    return Err(format!(
                        "Doppelte Ersatz-Flaechen-ID #{id} abgelehnt (eindeutige Auswahl erforderlich)"
                    ));
                }
            }
            let mut seen_e = HashSet::new();
            for &id in replacement_edge_ids {
                if id == 0 {
                    return Err("Ungueltige Ersatz-Kanten-ID #0 abgelehnt".into());
                }
                if !seen_e.insert(id) {
                    return Err(format!(
                        "Doppelte Ersatz-Kanten-ID #{id} abgelehnt (eindeutige Auswahl erforderlich)"
                    ));
                }
            }
        }
        let Some(node) = self.features.iter_mut().find(|f| f.id == feature_id) else {
            return Err(format!("Feature #{feature_id} nicht gefunden"));
        };
        let label = node.name.clone();
        match &mut node.kind {
            FeatureKind::Fillet {
                edge_ids,
                edge_signatures,
                ..
            }
            | FeatureKind::Chamfer {
                edge_ids,
                edge_signatures,
                ..
            }
            | FeatureKind::AsymmetricChamfer {
                edge_ids,
                edge_signatures,
                ..
            } => {
                if replacement_edge_ids.is_empty() {
                    return Err("Bitte mindestens 1 Ersatz-Kante im 3D-Viewport waehlen".into());
                }
                *edge_ids = replacement_edge_ids.to_vec();
                edge_signatures.clear();
            }
            FeatureKind::Shell {
                remove_face_ids,
                face_signatures,
                ..
            } => {
                if replacement_face_ids.is_empty() {
                    return Err(
                        "Bitte mindestens 1 Ersatz-Oeffnungsflaeche im 3D-Viewport waehlen".into(),
                    );
                }
                *remove_face_ids = replacement_face_ids.to_vec();
                face_signatures.clear();
            }
            FeatureKind::DeleteFace {
                face_ids,
                face_signatures,
            } => {
                if replacement_face_ids.is_empty() {
                    return Err("Bitte mindestens 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                }
                *face_ids = replacement_face_ids.to_vec();
                face_signatures.clear();
            }
            FeatureKind::SketchOnFace {
                face_id,
                face_signature,
                ..
            } => {
                let Some(&fid) = replacement_face_ids.first() else {
                    return Err("Bitte 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                };
                *face_id = fid;
                *face_signature = FaceSignature::default();
            }
            FeatureKind::TextEngrave {
                face_id,
                face_signature,
                ..
            } => {
                let Some(&fid) = replacement_face_ids.first() else {
                    return Err("Bitte 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                };
                *face_id = Some(fid);
                *face_signature = None;
            }
            FeatureKind::BoundaryPatchG2 {
                support_face_id, ..
            } => {
                let Some(&fid) = replacement_face_ids.first() else {
                    return Err("Bitte 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                };
                *support_face_id = Some(fid);
            }
            FeatureKind::RefPlane {
                definition: Some(def),
                ..
            } => match def {
                RefPlaneDef::ParallelToFace {
                    face_id,
                    face_signature,
                    ..
                }
                | RefPlaneDef::TangentToCylinder {
                    face_id,
                    face_signature,
                    ..
                } => {
                    let Some(&fid) = replacement_face_ids.first() else {
                        return Err("Bitte 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                    };
                    *face_id = fid;
                    *face_signature = FaceSignature::default();
                }
                RefPlaneDef::MidplaneBetweenFaces {
                    face1_id,
                    face1_signature,
                    face2_id,
                    face2_signature,
                } => {
                    if replacement_face_ids.len() < 2 {
                        return Err(
                            "Bitte 2 Ersatz-Flaechen fuer Mittelebene im 3D-Viewport waehlen"
                                .into(),
                        );
                    }
                    *face1_id = replacement_face_ids[0];
                    *face2_id = replacement_face_ids[1];
                    *face1_signature = FaceSignature::default();
                    *face2_signature = FaceSignature::default();
                }
                _ => {
                    return Err(format!(
                        "Bezugsebene '{}' besitzt keine reparierbare Flaechenreferenz",
                        label
                    ));
                }
            },
            FeatureKind::Thread {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::Knurl {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::Groove {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::MoveFace {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::SplitFace {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::ThickenSurface {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                ..
            } => {
                let Some(&fid) = replacement_face_ids.first() else {
                    return Err("Bitte 1 Ersatz-Flaeche im 3D-Viewport waehlen".into());
                };
                *face_id = fid;
                *face_signature = None;
            }
            _ => {
                return Err(format!(
                    "Feature '{}' besitzt keine reparierbare Flaechen-/Kantenreferenz",
                    label
                ));
            }
        }
        self.tnp_face_refs.remove(&feature_id);
        self.tnp_edge_refs.remove(&feature_id);
        Ok(format!(
            "TNP-Referenz fuer '{}' neu gebunden ({} Flaechen, {} Kanten)",
            label,
            replacement_face_ids.len(),
            replacement_edge_ids.len()
        ))
    }

    /// Strict transactional TNP reference repair used by
    /// [`crate::command_engine::DomainCommand::RepairTnpReference`].
    ///
    /// Guarantees:
    /// 1. Rejects zero (`0`), duplicate, missing, or count-mismatched replacement IDs.
    /// 2. Rebuilds the exact upstream pre-`feature_id` solid (`rollback_count = Some(idx)`).
    /// 3. Verifies EVERY replacement face/edge ID exists unambiguously (`ExactOne` 1-to-1 bijection)
    ///    in BOTH `pre_out.mesh` AND `pre_out.tnp_registry`.
    /// 4. Atomically binds exact upstream [`FaceSignature`]/[`EdgeSignature`] AND persistent
    ///    [`crate::tnp::TnpFaceKey`]/[`crate::tnp::TnpEdgeKey`] descriptors (returning bound key labels).
    pub fn repair_broken_reference_strict(
        &mut self,
        feature_id: FeatureId,
        replacement_face_ids: &[u32],
        replacement_edge_ids: &[u32],
        deflection_mm: f64,
    ) -> Result<(String, Vec<String>), String> {
        if !deflection_mm.is_finite() || deflection_mm <= 0.0 {
            return Err("deflection_mm muss endlich und > 0 sein".into());
        }
        let mut seen_f = HashSet::new();
        for &id in replacement_face_ids {
            if id == 0 {
                return Err("Ungueltige Ersatz-Flaechen-ID #0 abgelehnt".into());
            }
            if !seen_f.insert(id) {
                return Err(format!(
                    "Doppelte Ersatz-Flaechen-ID #{id} abgelehnt (eindeutige Auswahl erforderlich)"
                ));
            }
        }
        let mut seen_e = HashSet::new();
        for &id in replacement_edge_ids {
            if id == 0 {
                return Err("Ungueltige Ersatz-Kanten-ID #0 abgelehnt".into());
            }
            if !seen_e.insert(id) {
                return Err(format!(
                    "Doppelte Ersatz-Kanten-ID #{id} abgelehnt (eindeutige Auswahl erforderlich)"
                ));
            }
        }
        let Some(idx_of_fid) = self.features.iter().position(|f| f.id == feature_id) else {
            return Err(format!("Feature #{feature_id} nicht gefunden"));
        };
        if self.features[idx_of_fid].suppressed {
            return Err(format!(
                "TNP-Reparatur abgelehnt: Feature #{feature_id} ist unterdrueckt"
            ));
        }
        if self.rollback_count.is_some_and(|rc| idx_of_fid >= rc) {
            return Err(format!(
                "TNP-Reparatur abgelehnt: Feature #{feature_id} liegt hinter der Rollback-Leiste"
            ));
        }

        let mut pre_doc = self.clone();
        pre_doc.rollback_count = Some(idx_of_fid);
        let pre_out = pre_doc.rebuild(deflection_mm);
        if pre_out.solid.is_none() {
            return Err(format!(
                "TNP-Reparatur abgelehnt: Kein gueltiger Upstream-B-Rep-Koerper vor Feature #{feature_id} vorhanden"
            ));
        }

        let verify_upstream_face = |fid: u32| -> Result<(FaceSignature, String), String> {
            let Some(mf) = pre_out.mesh.faces.iter().find(|f| f.id == fid) else {
                return Err(format!(
                    "Ersatz-Flaeche #{fid} existiert nicht im Upstream-Koerper vor Feature #{feature_id}"
                ));
            };
            let Some(key) = pre_out.tnp_registry.face_id_to_key.get(&fid) else {
                return Err(format!(
                    "Ersatz-Flaeche #{fid} besitzt keinen persistenten TNP-Schluessel im Upstream-Koerper"
                ));
            };
            let exact_one = pre_out
                .tnp_registry
                .key_to_face_ids
                .get(key)
                .is_some_and(|ids| ids.len() == 1 && ids[0] == fid);
            if !exact_one {
                return Err(format!(
                    "Ersatz-Flaeche #{fid} ist im Upstream-TNP-Register mehrdeutig (kein ExactOne-Schluessel)"
                ));
            }
            let key_lbl = format!(
                "F:{}:{:?}:{}:{}",
                key.feature_id, key.role, key.local_index, key.split_index
            );
            Ok((FaceSignature::from(mf), key_lbl))
        };

        let verify_upstream_edge = |eid: u32| -> Result<(EdgeSignature, String), String> {
            let Some(me) = pre_out.mesh.edges.iter().find(|e| e.id == eid) else {
                return Err(format!(
                    "Ersatz-Kante #{eid} existiert nicht im Upstream-Koerper vor Feature #{feature_id}"
                ));
            };
            let Some(key) = pre_out.tnp_registry.edge_id_to_key.get(&eid) else {
                return Err(format!(
                    "Ersatz-Kante #{eid} besitzt keinen persistenten TNP-Schluessel im Upstream-Koerper"
                ));
            };
            let exact_one = pre_out
                .tnp_registry
                .key_to_edge_ids
                .get(key)
                .is_some_and(|ids| ids.len() == 1 && ids[0] == eid);
            if !exact_one {
                return Err(format!(
                    "Ersatz-Kante #{eid} ist im Upstream-TNP-Register mehrdeutig (kein ExactOne-Schluessel)"
                ));
            }
            let key_lbl = format!(
                "E:({}:{:?}:{}:{})-({}:{:?}:{}:{}):{}",
                key.face_a.feature_id,
                key.face_a.role,
                key.face_a.local_index,
                key.face_a.split_index,
                key.face_b.feature_id,
                key.face_b.role,
                key.face_b.local_index,
                key.face_b.split_index,
                key.intersection_index
            );
            Ok((EdgeSignature::from(me), key_lbl))
        };

        let mut bound_key_labels: Vec<String> = Vec::new();
        let mut expected_face_keys = 0usize;
        let mut expected_edge_keys = 0usize;
        let label = self.features[idx_of_fid].name.clone();

        match &mut self.features[idx_of_fid].kind {
            FeatureKind::Fillet {
                edge_ids,
                edge_signatures,
                ..
            }
            | FeatureKind::Chamfer {
                edge_ids,
                edge_signatures,
                ..
            }
            | FeatureKind::AsymmetricChamfer {
                edge_ids,
                edge_signatures,
                ..
            } => {
                if replacement_edge_ids.is_empty() {
                    return Err(
                        "Bitte mindestens 1 Ersatz-Kante im Upstream-Koerper waehlen".into(),
                    );
                }
                let mut sigs = Vec::with_capacity(replacement_edge_ids.len());
                for &eid in replacement_edge_ids {
                    let (sig, klbl) = verify_upstream_edge(eid)?;
                    sigs.push(sig);
                    bound_key_labels.push(klbl);
                }
                *edge_ids = replacement_edge_ids.to_vec();
                *edge_signatures = sigs;
                expected_edge_keys = replacement_edge_ids.len();
            }
            FeatureKind::Shell {
                remove_face_ids,
                face_signatures,
                ..
            } => {
                if replacement_face_ids.is_empty() {
                    return Err(
                        "Bitte mindestens 1 Ersatz-Oeffnungsflaeche im Upstream-Koerper waehlen"
                            .into(),
                    );
                }
                let mut sigs = Vec::with_capacity(replacement_face_ids.len());
                for &fid in replacement_face_ids {
                    let (sig, klbl) = verify_upstream_face(fid)?;
                    sigs.push(sig);
                    bound_key_labels.push(klbl);
                }
                *remove_face_ids = replacement_face_ids.to_vec();
                *face_signatures = sigs;
                expected_face_keys = replacement_face_ids.len();
            }
            FeatureKind::DeleteFace {
                face_ids,
                face_signatures,
            } => {
                if replacement_face_ids.is_empty() {
                    return Err(
                        "Bitte mindestens 1 Ersatz-Flaeche im Upstream-Koerper waehlen".into(),
                    );
                }
                let mut sigs = Vec::with_capacity(replacement_face_ids.len());
                for &fid in replacement_face_ids {
                    let (sig, klbl) = verify_upstream_face(fid)?;
                    sigs.push(sig);
                    bound_key_labels.push(klbl);
                }
                *face_ids = replacement_face_ids.to_vec();
                *face_signatures = sigs;
                expected_face_keys = replacement_face_ids.len();
            }
            FeatureKind::SketchOnFace {
                face_id,
                face_signature,
                ..
            } => {
                if replacement_face_ids.len() != 1 {
                    return Err(
                        "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer SketchOnFace waehlen".into(),
                    );
                }
                let fid = replacement_face_ids[0];
                let (sig, klbl) = verify_upstream_face(fid)?;
                *face_id = fid;
                *face_signature = sig;
                bound_key_labels.push(klbl);
                expected_face_keys = 1;
            }
            FeatureKind::TextEngrave {
                face_id,
                face_signature,
                ..
            } => {
                if replacement_face_ids.len() != 1 {
                    return Err(
                        "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer TextEngrave waehlen".into(),
                    );
                }
                let fid = replacement_face_ids[0];
                let (sig, klbl) = verify_upstream_face(fid)?;
                *face_id = Some(fid);
                *face_signature = Some(sig);
                bound_key_labels.push(klbl);
                expected_face_keys = 1;
            }
            FeatureKind::BoundaryPatchG2 {
                support_face_id, ..
            } => {
                if replacement_face_ids.len() != 1 {
                    return Err(
                        "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer BoundaryPatchG2 waehlen"
                            .into(),
                    );
                }
                let fid = replacement_face_ids[0];
                let (_, klbl) = verify_upstream_face(fid)?;
                *support_face_id = Some(fid);
                bound_key_labels.push(klbl);
                expected_face_keys = 1;
            }
            FeatureKind::RefPlane {
                definition: Some(def),
                ..
            } => match def {
                RefPlaneDef::ParallelToFace {
                    face_id,
                    face_signature,
                    ..
                }
                | RefPlaneDef::TangentToCylinder {
                    face_id,
                    face_signature,
                    ..
                } => {
                    if replacement_face_ids.len() != 1 {
                        return Err(
                            "Bitte exakt 1 eindeutige Ersatz-Flaeche fuer Bezugsebene waehlen"
                                .into(),
                        );
                    }
                    let fid = replacement_face_ids[0];
                    let (sig, klbl) = verify_upstream_face(fid)?;
                    *face_id = fid;
                    *face_signature = sig;
                    bound_key_labels.push(klbl);
                    expected_face_keys = 1;
                }
                RefPlaneDef::MidplaneBetweenFaces {
                    face1_id,
                    face1_signature,
                    face2_id,
                    face2_signature,
                } => {
                    if replacement_face_ids.len() != 2 {
                        return Err(
                            "Bitte exakt 2 eindeutige Ersatz-Flaechen fuer Mittelebene waehlen"
                                .into(),
                        );
                    }
                    let (sig1, klbl1) = verify_upstream_face(replacement_face_ids[0])?;
                    let (sig2, klbl2) = verify_upstream_face(replacement_face_ids[1])?;
                    *face1_id = replacement_face_ids[0];
                    *face2_id = replacement_face_ids[1];
                    *face1_signature = sig1;
                    *face2_signature = sig2;
                    bound_key_labels.push(klbl1);
                    bound_key_labels.push(klbl2);
                    expected_face_keys = 2;
                }
                _ => {
                    return Err(format!(
                        "Bezugsebene '{}' besitzt keine reparierbare Flaechenreferenz",
                        label
                    ));
                }
            },
            FeatureKind::Thread {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::Knurl {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::Groove {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::MoveFace {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::SplitFace {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::ThickenSurface {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                ..
            } => {
                if replacement_face_ids.len() != 1 {
                    return Err("Bitte exakt 1 eindeutige Ersatz-Flaeche waehlen".into());
                }
                let fid = replacement_face_ids[0];
                let (sig, klbl) = verify_upstream_face(fid)?;
                *face_id = fid;
                *face_signature = Some(sig);
                bound_key_labels.push(klbl);
                expected_face_keys = 1;
            }
            _ => {
                return Err(format!(
                    "Feature '{}' besitzt keine reparierbare Flaechen-/Kantenreferenz",
                    label
                ));
            }
        }

        self.tnp_face_refs.remove(&feature_id);
        self.tnp_edge_refs.remove(&feature_id);
        self.auto_bind_tnp_for_feature(feature_id, &pre_out.tnp_registry);

        let bound_faces_actual = self.tnp_face_refs.get(&feature_id).map_or(0, |v| v.len());
        let bound_edges_actual = self.tnp_edge_refs.get(&feature_id).map_or(0, |v| v.len());
        if expected_face_keys > 0 && bound_faces_actual < expected_face_keys {
            return Err(format!(
                "TNP-Bindung unvollstaendig fuer '{}': {bound_faces_actual}/{expected_face_keys} Flaechen-Schluessel gebunden",
                label
            ));
        }
        if expected_edge_keys > 0 && bound_edges_actual < expected_edge_keys {
            return Err(format!(
                "TNP-Bindung unvollstaendig fuer '{}': {bound_edges_actual}/{expected_edge_keys} Kanten-Schluessel gebunden",
                label
            ));
        }

        let summary = format!(
            "TNP-Referenz fuer '{}' strikt & eindeutig neu gebunden ({} Flaechen, {} Kanten, {} TNP-Schluessel)",
            label,
            expected_face_keys,
            expected_edge_keys,
            bound_key_labels.len()
        );
        Ok((summary, bound_key_labels))
    }

    pub fn rebuild(&self, linear_deflection: f64) -> RebuildOutput {
        self.rebuild_impl(None, linear_deflection, true, None)
    }

    /// Evaluates the feature tree incrementally using a prefix `RebuildCache`.
    pub fn rebuild_incremental(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> RebuildOutput {
        self.rebuild_impl(Some(cache), linear_deflection, true, None)
    }

    /// Evaluates the feature tree incrementally with end-to-end cooperative cancellation
    /// propagated into both the feature evaluation loop AND OpenCASCADE C++ operations
    /// (`Message_ProgressIndicator`). On cancellation, returns early with `cancelled == true`
    /// without mutating or corrupting `cache`.
    pub fn rebuild_incremental_cancellable(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
        cancel: Option<&crate::job::CancellationToken>,
    ) -> RebuildOutput {
        self.rebuild_impl(Some(cache), linear_deflection, true, cancel)
    }

    /// Resolves global parameters, validates the dependency DAG for cycles, applies live parameter
    /// bindings, and computes the exact set of blocked features (cycle members + features with
    /// invalid parameter bindings + all their transitive DAG dependents).
    fn prepare_eval_features(&self, dag: &DependencyGraph) -> PreparedEvalPlan {
        let (resolved_parameters, param_errors) = resolve_parameters(&self.parameters);
        let mut pre_diagnostics = Vec::new();
        let mut direct_blocked: HashSet<FeatureId> = HashSet::new();
        let mut has_dangling_binding = false;

        for cyc in dag.detect_cycles() {
            let cyc_str: Vec<String> = cyc.iter().map(|id| format!("#{id}")).collect();
            for &fid in &cyc {
                direct_blocked.insert(fid);
            }
            pre_diagnostics.push(FeatureDiagnostic::error(
                cyc.first().copied().unwrap_or(0),
                DiagCode::InvalidParameter,
                format!(
                    "Zyklische Feature-Abhängigkeit im DAG erkannt (betroffene Features blockiert): {}",
                    cyc_str.join(" -> ")
                ),
            ));
        }
        for (pname, perr) in param_errors {
            pre_diagnostics.push(FeatureDiagnostic::error(
                0,
                DiagCode::InvalidParameter,
                format!("Parameter '{pname}': {perr}"),
            ));
        }

        // Apply live parameter bindings onto evaluation features so cache hashes reflect resolved values.
        // Any invalid field, missing target feature, non-finite value, or failed expression is an ERROR
        // that blocks the affected feature (and its transitive DAG dependents) instead of silently
        // evaluating stale geometry!
        let eval_features: Vec<FeatureNode> = if self.parameter_bindings.is_empty() {
            self.features.clone()
        } else {
            let mut cloned = self.features.clone();
            for b in &self.parameter_bindings {
                match eval_expression(&b.expr, &resolved_parameters) {
                    Ok(val) if val.is_finite() => {
                        if let Some(node) = cloned.iter_mut().find(|f| f.id == b.feature_id) {
                            if !apply_feature_field(&mut node.kind, &b.field, val) {
                                direct_blocked.insert(b.feature_id);
                                pre_diagnostics.push(FeatureDiagnostic::error(
                                    b.feature_id,
                                    DiagCode::InvalidParameter,
                                    format!(
                                        "Parameterbindung blockiert: Feld '{}' existiert nicht oder Wert ({val:.4}) ungültig auf '{}'",
                                        b.field, node.name
                                    ),
                                ));
                            }
                        } else {
                            has_dangling_binding = true;
                            direct_blocked.insert(b.feature_id);
                            pre_diagnostics.push(FeatureDiagnostic::error(
                                b.feature_id,
                                DiagCode::MissingReference,
                                format!(
                                    "Parameterbindung blockiert: Ziel-Feature #{} existiert nicht",
                                    b.feature_id
                                ),
                            ));
                        }
                    }
                    Ok(val) => {
                        direct_blocked.insert(b.feature_id);
                        pre_diagnostics.push(FeatureDiagnostic::error(
                            b.feature_id,
                            DiagCode::InvalidParameter,
                            format!(
                                "Parameterbindung für Feld '{}' liefert nicht-endlichen Wert ({val})",
                                b.field
                            ),
                        ));
                    }
                    Err(e) => {
                        direct_blocked.insert(b.feature_id);
                        pre_diagnostics.push(FeatureDiagnostic::error(
                            b.feature_id,
                            DiagCode::InvalidParameter,
                            format!("Gleichung für Feld '{}': {e}", b.field),
                        ));
                    }
                }
            }
            cloned
        };

        let blocked_features: HashSet<FeatureId> = if direct_blocked.is_empty() {
            HashSet::new()
        } else {
            let seeds: Vec<FeatureId> = direct_blocked.iter().copied().collect();
            dag.affected_downstream(&seeds)
        };
        let geometry_stale = !blocked_features.is_empty() || has_dangling_binding;
        PreparedEvalPlan {
            resolved_parameters,
            eval_features,
            pre_diagnostics,
            blocked_features,
            geometry_stale,
        }
    }

    /// Evaluates the feature tree and returns a zero-copy shared `Arc<RenderMesh>` directly from
    /// Cache 2.0. On an exact warm cache hit this bypasses both OCCT `EvalState` cloning and
    /// `RenderMesh` vertex/index cloning (`O(1)` atomic refcount bump); on a cold build it
    /// tessellates once and shares the `Arc` without cloning vertex buffers.
    pub fn rebuild_shared_mesh(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> Option<std::sync::Arc<RenderMesh>> {
        let deflection_bits = linear_deflection.to_bits();
        if let Some(fa) = cache.final_artifacts.as_ref() {
            if fa.deflection_bits == deflection_bits {
                let dag = DependencyGraph::build_with_tnp(
                    &self.features,
                    &self.tnp_face_refs,
                    &self.tnp_edge_refs,
                );
                let prep = self.prepare_eval_features(&dag);
                if !prep.geometry_stale {
                    let limit = self
                        .rollback_count
                        .unwrap_or(prep.eval_features.len())
                        .min(prep.eval_features.len());
                    let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
                    for feat in &prep.eval_features[..limit] {
                        prev_hash = prev_hash.and_then(|ph| {
                            compute_feature_chain_hash(
                                ph,
                                feat,
                                self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                                self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                                prep.blocked_features.contains(&feat.id),
                            )
                        });
                    }
                    if limit > 0 && prev_hash == Some(fa.chain_hash) {
                        return Some(std::sync::Arc::clone(&fa.mesh));
                    }
                }
            }
        }
        self.rebuild_impl(Some(cache), linear_deflection, false, None)
            .mesh_arc
    }
}

/// Structured identity of a `Severity::Error` diagnostic used to detect error swaps inside
/// the exact same feature (where feature ID and total error count remain unchanged).
pub(crate) type ErrorDiagnosticIdentity = (FeatureId, String, Option<String>, String);

pub(crate) fn diagnostic_error_identity(
    d: &crate::eval::FeatureDiagnostic,
) -> ErrorDiagnosticIdentity {
    (
        d.feature_id,
        format!("{:?}", d.code),
        d.kernel_code.map(|kc| format!("{kc:?}")),
        d.message.clone(),
    )
}

impl PartDocument {
    /// Returns structured `Severity::Error` diagnostic identities `(feature_id, code, kernel_code, message)`
    /// on the current document using the caller's warm `RebuildCache` (`O(1)` on warm hit, zero redundant
    /// cold rebuild) so transactional command rollback detects both new-feature errors AND error swaps
    /// inside the same feature.
    pub(crate) fn cached_error_identities(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> HashSet<ErrorDiagnosticIdentity> {
        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let prep = self.prepare_eval_features(&dag);
        let mut err_ids: HashSet<ErrorDiagnosticIdentity> = prep
            .pre_diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(diagnostic_error_identity)
            .collect();
        let limit = self
            .rollback_count
            .unwrap_or(prep.eval_features.len())
            .min(prep.eval_features.len());
        if limit == 0 {
            return err_ids;
        }
        if !prep.geometry_stale && cache.chain_hashes.len() >= limit && cache.entries.len() >= limit
        {
            let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
            let mut all_match = true;
            for (i, feat) in prep.eval_features[..limit].iter().enumerate() {
                prev_hash = prev_hash.and_then(|ph| {
                    compute_feature_chain_hash(
                        ph,
                        feat,
                        self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                        self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                        prep.blocked_features.contains(&feat.id),
                    )
                });
                if prev_hash != Some(cache.chain_hashes[i]) {
                    all_match = false;
                    break;
                }
            }
            if all_match {
                if let Some(Some(entry)) = cache.entries.get(limit - 1) {
                    err_ids.extend(
                        entry
                            .state
                            .diagnostics
                            .iter()
                            .filter(|d| d.severity == crate::eval::Severity::Error)
                            .map(diagnostic_error_identity),
                    );
                    return err_ids;
                }
            }
        }
        self.rebuild_impl(Some(cache), linear_deflection, false, None)
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(diagnostic_error_identity)
            .collect()
    }
}

impl PartDocument {
    /// Returns the set of `FeatureId`s currently carrying a `Severity::Error` diagnostic using the
    /// caller's warm `RebuildCache` (`O(1)` on warm hit, zero redundant cold rebuild).
    pub fn cached_error_features(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> HashSet<FeatureId> {
        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let prep = self.prepare_eval_features(&dag);
        let mut err_fids: HashSet<FeatureId> = prep
            .pre_diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(|d| d.feature_id)
            .collect();
        let limit = self
            .rollback_count
            .unwrap_or(prep.eval_features.len())
            .min(prep.eval_features.len());
        if limit == 0 {
            return err_fids;
        }
        if !prep.geometry_stale && cache.chain_hashes.len() >= limit && cache.entries.len() >= limit
        {
            let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
            let mut all_match = true;
            for (i, feat) in prep.eval_features[..limit].iter().enumerate() {
                prev_hash = prev_hash.and_then(|ph| {
                    compute_feature_chain_hash(
                        ph,
                        feat,
                        self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                        self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                        prep.blocked_features.contains(&feat.id),
                    )
                });
                if prev_hash != Some(cache.chain_hashes[i]) {
                    all_match = false;
                    break;
                }
            }
            if all_match {
                if let Some(Some(entry)) = cache.entries.get(limit - 1) {
                    err_fids.extend(
                        entry
                            .state
                            .diagnostics
                            .iter()
                            .filter(|d| d.severity == crate::eval::Severity::Error)
                            .map(|d| d.feature_id),
                    );
                    return err_fids;
                }
            }
        }
        self.rebuild_impl(Some(cache), linear_deflection, false, None)
            .diagnostics
            .into_iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(|d| d.feature_id)
            .collect()
    }

    /// Evaluates `self` against an immutable reference to `base_cache` (reusing warm prefix
    /// snapshots, selective DAG branch caches, and final artifacts at full speed) while staging
    /// EVERY cache write into a [`crate::eval::StagedCacheCommit`] so a rollback or cancellation
    /// leaves `base_cache` 100% untouched.
    pub(crate) fn rebuild_staged_against_cache(
        &self,
        base_cache: &RebuildCache,
        linear_deflection: f64,
    ) -> (RebuildOutput, crate::eval::StagedCacheCommit) {
        self.rebuild_staged_impl(base_cache, linear_deflection, true, None)
    }

    /// Returns the number of `Severity::Error` diagnostics on the current document using the
    /// caller's warm `RebuildCache` without performing a redundant cold rebuild. On a warm cache
    /// hit this reads directly from the cached terminal `EvalState` in `O(1)` (`~10 us`, zero
    /// OCCT rebuild and zero `RenderMesh` clone).
    pub fn cached_error_count(&self, cache: &mut RebuildCache, linear_deflection: f64) -> usize {
        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let prep = self.prepare_eval_features(&dag);
        let pre_err_count = prep
            .pre_diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .count();
        let limit = self
            .rollback_count
            .unwrap_or(prep.eval_features.len())
            .min(prep.eval_features.len());
        if limit == 0 {
            return pre_err_count;
        }
        if !prep.geometry_stale && cache.chain_hashes.len() >= limit && cache.entries.len() >= limit
        {
            let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
            let mut all_match = true;
            for (i, feat) in prep.eval_features[..limit].iter().enumerate() {
                prev_hash = prev_hash.and_then(|ph| {
                    compute_feature_chain_hash(
                        ph,
                        feat,
                        self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                        self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                        prep.blocked_features.contains(&feat.id),
                    )
                });
                if prev_hash != Some(cache.chain_hashes[i]) {
                    all_match = false;
                    break;
                }
            }
            if all_match {
                if let Some(Some(entry)) = cache.entries.get(limit - 1) {
                    let eval_errs = entry
                        .state
                        .diagnostics
                        .iter()
                        .filter(|d| d.severity == crate::eval::Severity::Error)
                        .count();
                    return pre_err_count + eval_errs;
                }
            }
        }
        // Cache miss on unmodified baseline: warm the caller's cache once (no mesh clone needed).
        let build = self.rebuild_impl(Some(cache), linear_deflection, false, None);
        build
            .diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .count()
    }

    fn rebuild_impl(
        &self,
        mut cache: Option<&mut RebuildCache>,
        linear_deflection: f64,
        materialize_owned_mesh: bool,
        cancel: Option<&crate::job::CancellationToken>,
    ) -> RebuildOutput {
        let t0 = Instant::now();
        let _occt_cancel_guard =
            cancel.map(|tok| hainbuch_kernel::ScopedOcctCancelGuard::bind(tok.kernel_flag()));
        let is_cancelled = || cancel.is_some_and(crate::job::CancellationToken::is_cancelled);
        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let PreparedEvalPlan {
            resolved_parameters,
            eval_features,
            mut pre_diagnostics,
            blocked_features,
            geometry_stale,
        } = self.prepare_eval_features(&dag);
        let directly_diagnosed_blocked: HashSet<FeatureId> = pre_diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(|d| d.feature_id)
            .collect();
        let mut blocked_feature_ids: Vec<FeatureId> = blocked_features.iter().copied().collect();
        blocked_feature_ids.sort_unstable();

        let limit = self
            .rollback_count
            .unwrap_or(eval_features.len())
            .min(eval_features.len());

        let dag_branch_hashes = compute_dag_branch_hashes(
            &eval_features[..limit],
            &blocked_features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );

        if cancel.is_some() {
            if let Some(c) = cache {
                let (out, staged) =
                    self.rebuild_staged_impl(c, linear_deflection, materialize_owned_mesh, cancel);
                if !out.cancelled && !is_cancelled() {
                    staged.commit_into(c);
                }
                return out;
            }
        }

        let (
            mut state,
            feature_timings,
            reused_features,
            evaluated_features,
            selective_cache_hits,
            final_chain_hash,
            mut cancelled,
        ) = if let Some(c) = cache.as_deref_mut() {
            if is_cancelled() {
                (
                    EvalState::new(self.tnp_face_refs.clone(), self.tnp_edge_refs.clone()),
                    Vec::new(),
                    0,
                    0,
                    0,
                    None,
                    true,
                )
            } else {
                let mut chain_hashes: Vec<Option<u64>> = Vec::with_capacity(eval_features.len());
                let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
                for feat in &eval_features {
                    let h = prev_hash.and_then(|ph| {
                        compute_feature_chain_hash(
                            ph,
                            feat,
                            self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                            self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                            blocked_features.contains(&feat.id),
                        )
                    });
                    chain_hashes.push(h);
                    prev_hash = h;
                }

                let mut k = 0usize;
                while k < c.chain_hashes.len()
                    && k < chain_hashes.len()
                    && chain_hashes[k] == Some(c.chain_hashes[k])
                {
                    k += 1;
                }
                c.chain_hashes.truncate(k);
                c.entries.truncate(k);

                // Find nearest retained snapshot <= k.min(limit) (supports byte-budgeted prefix eviction!).
                let max_resume = k.min(limit);
                let mut start = 0usize;
                let mut st = EvalState::new(self.tnp_face_refs.clone(), self.tnp_edge_refs.clone());
                if max_resume > 0 {
                    if let Some(snap_idx) =
                        c.entries[..max_resume].iter().rposition(|e| e.is_some())
                    {
                        if let Some(ref entry) = c.entries[snap_idx] {
                            match entry.state.try_clone() {
                                Ok(mut cloned) => {
                                    cloned.tnp_face_refs = self.tnp_face_refs.clone();
                                    cloned.tnp_edge_refs = self.tnp_edge_refs.clone();
                                    start = snap_idx + 1;
                                    st = cloned;
                                }
                                Err(_) => {
                                    c.clear();
                                }
                            }
                        }
                    }
                }

                let mut timings = Vec::with_capacity(limit);
                for (i, feat) in eval_features.iter().enumerate().take(start) {
                    let (fc, ec) = c
                        .entries
                        .get(i)
                        .and_then(|e| e.as_ref())
                        .map(|ce| (ce.state.last_face_count, ce.state.last_edge_count))
                        .unwrap_or((st.last_face_count, st.last_edge_count));
                    timings.push(FeatureTiming {
                        feature_id: feat.id,
                        name: feat.name.clone(),
                        icon: feat.icon().to_string(),
                        elapsed_ms: 0.0,
                        from_cache: true,
                        face_count: fc,
                        edge_count: ec,
                    });
                }

                let mut snapshot_ok = true;
                let mut selective_hits = 0usize;
                let mut eval_count = 0usize;
                let mut aborted = false;
                for i in start..limit {
                    if is_cancelled() {
                        aborted = true;
                        break;
                    }
                    let feat = &eval_features[i];
                    if blocked_features.contains(&feat.id) {
                        if !directly_diagnosed_blocked.contains(&feat.id) {
                            st.diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::InvalidParameter,
                                format!(
                                    "Feature '{}' (#{}) blockiert wegen vorgelagerter ungültiger Parameterbindung oder Zyklus (Geometrie veraltet).",
                                    feat.name, feat.id
                                ),
                            ));
                        }
                        timings.push(FeatureTiming {
                            feature_id: feat.id,
                            name: feat.name.clone(),
                            icon: feat.icon().to_string(),
                            elapsed_ms: 0.0,
                            from_cache: false,
                            face_count: st.last_face_count,
                            edge_count: st.last_edge_count,
                        });
                        snapshot_ok = false;
                        eval_count += 1;
                        continue;
                    }

                    let prev_gen = st.solid_generation;
                    let prev_had_solid = st.current_solid.is_some();
                    st.tnp_advanced_inline = false;
                    let ft0 = Instant::now();
                    let mut target = crate::eval::SelectiveCacheTarget::Direct(c);
                    let selective_hit = st.apply_feature_with_selective_cache(
                        feat,
                        dag_branch_hashes.get(&feat.id).copied(),
                        &mut target,
                    );
                    let felapsed = ft0.elapsed().as_secs_f64() * 1000.0;
                    eval_count += 1;
                    if is_cancelled() {
                        aborted = true;
                        break;
                    }
                    if selective_hit {
                        selective_hits += 1;
                    }
                    if st.solid_generation != prev_gen {
                        if let Some(ch) = chain_hashes[i] {
                            st.last_solid_chain_hash = ch;
                        }
                        if !st.tnp_advanced_inline {
                            st.advance_tnp_after_feature(feat.id, prev_had_solid);
                        }
                        st.refresh_topology_counts();
                        if let Some(ref mut q) = st.last_operation_quality {
                            let tnp_ok = st
                                .tnp_registry
                                .verify_completeness(st.last_face_count, None);
                            q.set_tnp_complete(tnp_ok);
                        }
                    }
                    timings.push(FeatureTiming {
                        feature_id: feat.id,
                        name: feat.name.clone(),
                        icon: feat.icon().to_string(),
                        elapsed_ms: felapsed,
                        from_cache: selective_hit,
                        face_count: st.last_face_count,
                        edge_count: st.last_edge_count,
                    });
                    if let Some(ch) = chain_hashes[i] {
                        if snapshot_ok && !geometry_stale && i < MAX_CACHE_ENTRIES {
                            if i < c.chain_hashes.len() {
                                c.chain_hashes[i] = ch;
                                if c.entries[i].is_none() {
                                    if let Ok(cloned) = st.try_clone() {
                                        let est_b = cloned.estimated_memory_bytes();
                                        c.entries[i] = Some(CacheEntry {
                                            state: cloned,
                                            estimated_bytes: est_b,
                                        });
                                    }
                                }
                            } else if i == c.chain_hashes.len() {
                                match st.try_clone() {
                                    Ok(cloned) => {
                                        let est_b = cloned.estimated_memory_bytes();
                                        c.chain_hashes.push(ch);
                                        c.entries.push(Some(CacheEntry {
                                            state: cloned,
                                            estimated_bytes: est_b,
                                        }));
                                    }
                                    Err(_) => {
                                        c.clear();
                                        snapshot_ok = false;
                                    }
                                }
                            }
                            c.enforce_memory_budget();
                        }
                    } else {
                        snapshot_ok = false;
                    }
                }
                let fin_ch = if !aborted && limit > 0 && !geometry_stale {
                    chain_hashes[limit - 1]
                } else {
                    None
                };
                (
                    st,
                    timings,
                    start,
                    eval_count,
                    selective_hits,
                    fin_ch,
                    aborted,
                )
            }
        } else {
            let mut st = EvalState::new(self.tnp_face_refs.clone(), self.tnp_edge_refs.clone());
            let mut timings = Vec::with_capacity(limit);
            let mut eval_count = 0usize;
            let mut aborted = false;
            for feat in &eval_features[..limit] {
                if is_cancelled() {
                    aborted = true;
                    break;
                }
                if blocked_features.contains(&feat.id) {
                    if !directly_diagnosed_blocked.contains(&feat.id) {
                        st.diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            format!(
                                "Feature '{}' (#{}) blockiert wegen vorgelagerter ungültiger Parameterbindung oder Zyklus (Geometrie veraltet).",
                                feat.name, feat.id
                            ),
                        ));
                    }
                    timings.push(FeatureTiming {
                        feature_id: feat.id,
                        name: feat.name.clone(),
                        icon: feat.icon().to_string(),
                        elapsed_ms: 0.0,
                        from_cache: false,
                        face_count: st.last_face_count,
                        edge_count: st.last_edge_count,
                    });
                    continue;
                }
                let prev_gen = st.solid_generation;
                let prev_had_solid = st.current_solid.is_some();
                st.tnp_advanced_inline = false;
                let ft0 = Instant::now();
                st.apply_feature(feat);
                let felapsed = ft0.elapsed().as_secs_f64() * 1000.0;
                eval_count += 1;
                if is_cancelled() {
                    aborted = true;
                    break;
                }
                if st.solid_generation != prev_gen {
                    if !st.tnp_advanced_inline {
                        st.advance_tnp_after_feature(feat.id, prev_had_solid);
                    }
                    st.refresh_topology_counts();
                    if let Some(ref mut q) = st.last_operation_quality {
                        let tnp_ok = st
                            .tnp_registry
                            .verify_completeness(st.last_face_count, None);
                        q.set_tnp_complete(tnp_ok);
                    }
                }
                timings.push(FeatureTiming {
                    feature_id: feat.id,
                    name: feat.name.clone(),
                    icon: feat.icon().to_string(),
                    elapsed_ms: felapsed,
                    from_cache: false,
                    face_count: st.last_face_count,
                    edge_count: st.last_edge_count,
                });
            }
            (st, timings, 0, eval_count, 0, None, aborted)
        };

        if !cancelled && is_cancelled() {
            cancelled = true;
        }

        if cancelled {
            return RebuildOutput {
                solid: None,
                mesh: RenderMesh::default(),
                mesh_arc: None,
                mass_props: MassProperties::default(),
                mass_grams: 0.0,
                diagnostics: state.diagnostics,
                sketch_reports: state.sketch_reports,
                reference_geometry: Vec::new(),
                resolved_planes: Vec::new(),
                resolved_parameters,
                dag,
                detected_threads: Vec::new(),
                detected_knurls: Vec::new(),
                feature_timings,
                geometry_audit: None,
                last_operation_quality: None,
                last_heal_report: None,
                tnp_registry: state.tnp_registry,
                elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
                reused_features,
                evaluated_features,
                selective_cache_hits,
                blocked_feature_ids,
                geometry_stale,
                cancelled: true,
            };
        }

        if !pre_diagnostics.is_empty() {
            pre_diagnostics.extend(state.diagnostics);
            state.diagnostics = pre_diagnostics;
        }

        // Stamp cryptographic & TNP provenance onto every structured GeometryFailureReport so
        // stale one-click repairs against a later document revision are rejected deterministically.
        if state
            .diagnostics
            .iter()
            .any(|d| d.failure_report.as_ref().is_some_and(|r| r.fit.is_some()))
        {
            let doc_hash = crate::evidence::ContentHash::from_json(self);
            for diag in &mut state.diagnostics {
                if let Some(ref mut rep) = diag.failure_report {
                    if let Some(fit) = rep.fit {
                        rep.provenance =
                            self.build_repair_provenance(diag.feature_id, fit.measure, &doc_hash);
                    }
                }
            }
        }

        let deflection_bits = linear_deflection.to_bits();
        // Cache 2.0 final-artifact fast path (never serves stale geometry as clean cached artifact!).
        let cached_hit = if geometry_stale {
            if let Some(c) = cache.as_deref_mut() {
                c.final_artifacts = None;
            }
            None
        } else if let Some(c) = cache.as_deref() {
            c.final_artifacts
                .as_ref()
                .filter(|fa| {
                    fa.deflection_bits == deflection_bits
                        && ((evaluated_features == 0 && Some(fa.chain_hash) == final_chain_hash)
                            || (state.current_solid.is_some()
                                && state.solid_generation > 0
                                && state.last_solid_chain_hash != 0
                                && fa.solid_generation == state.solid_generation
                                && fa.solid_chain_hash == state.last_solid_chain_hash))
                })
                .map(|fa| {
                    (
                        std::sync::Arc::clone(&fa.mesh),
                        fa.mass_props,
                        fa.geometry_audit.clone(),
                    )
                })
        } else {
            None
        };

        let (mesh_arc_opt, mesh, mass_props, geometry_audit) =
            if let Some((m_arc, mp, ga)) = cached_hit {
                let m_owned = if materialize_owned_mesh {
                    (*m_arc).clone()
                } else {
                    RenderMesh::default()
                };
                (Some(m_arc), m_owned, mp, ga)
            } else if let Some(ref solid) = state.current_solid {
                let m_raw = solid.tessellate(linear_deflection, 0.25);
                if is_cancelled() {
                    return RebuildOutput {
                        solid: None,
                        mesh: RenderMesh::default(),
                        mesh_arc: None,
                        mass_props: MassProperties::default(),
                        mass_grams: 0.0,
                        diagnostics: state.diagnostics,
                        sketch_reports: state.sketch_reports,
                        reference_geometry: Vec::new(),
                        resolved_planes: Vec::new(),
                        resolved_parameters,
                        dag,
                        detected_threads: Vec::new(),
                        detected_knurls: Vec::new(),
                        feature_timings,
                        geometry_audit: None,
                        last_operation_quality: None,
                        last_heal_report: None,
                        tnp_registry: state.tnp_registry,
                        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
                        reused_features,
                        evaluated_features,
                        selective_cache_hits,
                        blocked_feature_ids,
                        geometry_stale,
                        cancelled: true,
                    };
                }
                let mp = solid.mass_properties();
                let ga = Some(solid.validate_geometry_report());
                let m_arc = std::sync::Arc::new(m_raw);
                let m_owned = if materialize_owned_mesh {
                    (*m_arc).clone()
                } else {
                    RenderMesh::default()
                };
                if let (Some(c), Some(fin_ch)) = (cache, final_chain_hash) {
                    let est_b = crate::eval::estimate_mesh_bytes(&m_arc);
                    c.final_artifacts = Some(crate::eval::CachedFinalArtifacts {
                        chain_hash: fin_ch,
                        solid_chain_hash: state.last_solid_chain_hash,
                        solid_generation: state.solid_generation,
                        deflection_bits,
                        mesh: std::sync::Arc::clone(&m_arc),
                        mass_props: mp,
                        geometry_audit: ga.clone(),
                        estimated_bytes: est_b,
                    });
                    c.enforce_memory_budget();
                }
                (Some(m_arc), m_owned, mp, ga)
            } else {
                if let Some(c) = cache {
                    c.final_artifacts = None;
                }
                (None, RenderMesh::default(), MassProperties::default(), None)
            };

        if let (Some(ref solid), Some(ref m_arc)) = (&state.current_solid, &mesh_arc_opt) {
            if !m_arc.faces.is_empty()
                && state.tnp_registry.face_fingerprints.len() != m_arc.faces.len()
            {
                state
                    .tnp_registry
                    .populate_fingerprints_from_mesh(m_arc, solid);
            }
        }

        let last_operation_quality = state.last_operation_quality.or_else(|| {
            let tnp_ok = state
                .tnp_registry
                .verify_completeness(mass_props.num_faces as usize, mesh_arc_opt.as_deref());
            geometry_audit.as_ref().map(|audit| {
                hainbuch_kernel::OperationQualityReport::from_audit("Rebuild", audit, 0.0, tnp_ok)
            })
        });

        if mass_props.num_solids > 1 {
            if let Some(fid) = state.last_evaluated_id {
                state.diagnostics.push(FeatureDiagnostic::warning(
                    fid,
                    DiagCode::MultipleSolids,
                    format!(
                        "Bauteil besteht aus {} getrennten Volumenkörpern",
                        mass_props.num_solids
                    ),
                ));
            }
        }

        // 1 cm³ = 1000 mm³
        let mass_grams = (mass_props.volume_mm3 / 1000.0) * self.material.density_g_cm3();

        for up in &mut state.resolved_user_planes {
            if let Some(fid) = up.feature_id {
                if let Some(f) = self.features.iter().find(|n| n.id == fid) {
                    up.name = f.name.clone();
                }
            }
        }
        for rg in &mut state.ref_geometry {
            let (rg_id, rg_name) = match rg {
                crate::eval::RefGeometry::Plane { id, name, .. }
                | crate::eval::RefGeometry::Axis { id, name, .. }
                | crate::eval::RefGeometry::Point { id, name, .. } => (*id, name),
            };
            if let Some(f) = self.features.iter().find(|n| n.id == rg_id) {
                *rg_name = f.name.clone();
            }
        }

        let mut resolved_planes = Vec::with_capacity(6 + state.resolved_user_planes.len());
        for bp in BasePlane::ALL_SIX {
            resolved_planes.push(ResolvedRefPlane {
                feature_id: None,
                base_plane: Some(bp),
                name: bp.label().to_string(),
                frame: bp.frame(),
                visible: self.standard_plane_visibility[bp.index()],
                color: bp.color(),
                is_standard: true,
            });
        }
        resolved_planes.extend(state.resolved_user_planes);

        let detected_threads = recognize_threads_from_mesh(&mesh, &state.explicit_threads);
        let detected_knurls = state.detected_knurls;

        RebuildOutput {
            solid: state.current_solid,
            mesh,
            mesh_arc: mesh_arc_opt,
            mass_props,
            mass_grams,
            diagnostics: state.diagnostics,
            sketch_reports: state.sketch_reports,
            reference_geometry: state.ref_geometry,
            resolved_planes,
            resolved_parameters,
            dag,
            detected_threads,
            detected_knurls,
            feature_timings,
            geometry_audit,
            last_operation_quality,
            last_heal_report: state.last_heal_report,
            tnp_registry: state.tnp_registry,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reused_features,
            evaluated_features,
            selective_cache_hits,
            blocked_feature_ids,
            geometry_stale,
            cancelled: false,
        }
    }

    fn rebuild_staged_impl(
        &self,
        base_cache: &RebuildCache,
        linear_deflection: f64,
        materialize_owned_mesh: bool,
        cancel: Option<&crate::job::CancellationToken>,
    ) -> (RebuildOutput, crate::eval::StagedCacheCommit) {
        let t0 = Instant::now();
        let _occt_cancel_guard =
            cancel.map(|tok| hainbuch_kernel::ScopedOcctCancelGuard::bind(tok.kernel_flag()));
        let is_cancelled = || cancel.is_some_and(crate::job::CancellationToken::is_cancelled);

        let dag = DependencyGraph::build_with_tnp(
            &self.features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );
        let PreparedEvalPlan {
            resolved_parameters,
            eval_features,
            mut pre_diagnostics,
            blocked_features,
            geometry_stale,
        } = self.prepare_eval_features(&dag);
        let directly_diagnosed_blocked: HashSet<FeatureId> = pre_diagnostics
            .iter()
            .filter(|d| d.severity == crate::eval::Severity::Error)
            .map(|d| d.feature_id)
            .collect();
        let mut blocked_feature_ids: Vec<FeatureId> = blocked_features.iter().copied().collect();
        blocked_feature_ids.sort_unstable();

        let limit = self
            .rollback_count
            .unwrap_or(eval_features.len())
            .min(eval_features.len());
        let dag_branch_hashes = compute_dag_branch_hashes(
            &eval_features[..limit],
            &blocked_features,
            &self.tnp_face_refs,
            &self.tnp_edge_refs,
        );

        let mut staged = crate::eval::StagedCacheCommit {
            clear_first: false,
            truncate_prefix: base_cache.chain_hashes.len(),
            replace_entries: Vec::new(),
            append_entries: Vec::new(),
            selective_overlay: RebuildCache::default(),
            update_final_artifacts: false,
            final_artifacts: None,
        };

        let make_cancelled =
            |st: EvalState,
             timings: Vec<FeatureTiming>,
             reused: usize,
             evaluated: usize,
             sel_hits: usize,
             res_params: HashMap<String, f64>,
             dep_graph: DependencyGraph,
             blocked_ids: Vec<FeatureId>,
             stale: bool,
             staged_commit: crate::eval::StagedCacheCommit| {
                (
                    RebuildOutput {
                        solid: None,
                        mesh: RenderMesh::default(),
                        mesh_arc: None,
                        mass_props: MassProperties::default(),
                        mass_grams: 0.0,
                        diagnostics: st.diagnostics,
                        sketch_reports: st.sketch_reports,
                        reference_geometry: Vec::new(),
                        resolved_planes: Vec::new(),
                        resolved_parameters: res_params,
                        dag: dep_graph,
                        detected_threads: Vec::new(),
                        detected_knurls: Vec::new(),
                        feature_timings: timings,
                        geometry_audit: None,
                        last_operation_quality: None,
                        last_heal_report: None,
                        tnp_registry: st.tnp_registry,
                        elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
                        reused_features: reused,
                        evaluated_features: evaluated,
                        selective_cache_hits: sel_hits,
                        blocked_feature_ids: blocked_ids,
                        geometry_stale: stale,
                        cancelled: true,
                    },
                    staged_commit,
                )
            };

        if is_cancelled() {
            return make_cancelled(
                EvalState::new(self.tnp_face_refs.clone(), self.tnp_edge_refs.clone()),
                Vec::new(),
                0,
                0,
                0,
                resolved_parameters,
                dag,
                blocked_feature_ids,
                geometry_stale,
                staged,
            );
        }

        let mut chain_hashes: Vec<Option<u64>> = Vec::with_capacity(eval_features.len());
        let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
        for feat in &eval_features {
            let h = prev_hash.and_then(|ph| {
                compute_feature_chain_hash(
                    ph,
                    feat,
                    self.tnp_face_refs.get(&feat.id).map(Vec::as_slice),
                    self.tnp_edge_refs.get(&feat.id).map(Vec::as_slice),
                    blocked_features.contains(&feat.id),
                )
            });
            chain_hashes.push(h);
            prev_hash = h;
        }

        let mut k = 0usize;
        while k < base_cache.chain_hashes.len()
            && k < chain_hashes.len()
            && chain_hashes[k] == Some(base_cache.chain_hashes[k])
        {
            k += 1;
        }
        staged.truncate_prefix = k;

        let max_resume = k.min(limit);
        let mut start = 0usize;
        let mut state = EvalState::new(self.tnp_face_refs.clone(), self.tnp_edge_refs.clone());
        let mut virtual_len = k;
        if max_resume > 0 {
            if let Some(snap_idx) = base_cache.entries[..max_resume]
                .iter()
                .rposition(|e| e.is_some())
            {
                if let Some(ref entry) = base_cache.entries[snap_idx] {
                    match entry.state.try_clone() {
                        Ok(mut cloned) => {
                            cloned.tnp_face_refs = self.tnp_face_refs.clone();
                            cloned.tnp_edge_refs = self.tnp_edge_refs.clone();
                            start = snap_idx + 1;
                            state = cloned;
                        }
                        Err(_) => {
                            staged.clear_first = true;
                            staged.truncate_prefix = 0;
                            virtual_len = 0;
                        }
                    }
                }
            }
        }

        let mut feature_timings = Vec::with_capacity(limit);
        for (i, feat) in eval_features.iter().enumerate().take(start) {
            let (fc, ec) = base_cache
                .entries
                .get(i)
                .and_then(|e| e.as_ref())
                .map(|ce| (ce.state.last_face_count, ce.state.last_edge_count))
                .unwrap_or((state.last_face_count, state.last_edge_count));
            feature_timings.push(FeatureTiming {
                feature_id: feat.id,
                name: feat.name.clone(),
                icon: feat.icon().to_string(),
                elapsed_ms: 0.0,
                from_cache: true,
                face_count: fc,
                edge_count: ec,
            });
        }

        let mut snapshot_ok = true;
        let mut selective_cache_hits = 0usize;
        let mut evaluated_features = 0usize;
        for i in start..limit {
            if is_cancelled() {
                return make_cancelled(
                    state,
                    feature_timings,
                    start,
                    evaluated_features,
                    selective_cache_hits,
                    resolved_parameters,
                    dag,
                    blocked_feature_ids,
                    geometry_stale,
                    staged,
                );
            }
            let feat = &eval_features[i];
            if blocked_features.contains(&feat.id) {
                if !directly_diagnosed_blocked.contains(&feat.id) {
                    state.diagnostics.push(FeatureDiagnostic::error(
                        feat.id,
                        DiagCode::InvalidParameter,
                        format!(
                            "Feature '{}' (#{}) blockiert wegen vorgelagerter ungültiger Parameterbindung oder Zyklus (Geometrie veraltet).",
                            feat.name, feat.id
                        ),
                    ));
                }
                feature_timings.push(FeatureTiming {
                    feature_id: feat.id,
                    name: feat.name.clone(),
                    icon: feat.icon().to_string(),
                    elapsed_ms: 0.0,
                    from_cache: false,
                    face_count: state.last_face_count,
                    edge_count: state.last_edge_count,
                });
                snapshot_ok = false;
                evaluated_features += 1;
                continue;
            }

            let prev_gen = state.solid_generation;
            let prev_had_solid = state.current_solid.is_some();
            state.tnp_advanced_inline = false;
            let ft0 = Instant::now();
            let mut target = crate::eval::SelectiveCacheTarget::Staged {
                base: base_cache,
                overlay: &mut staged.selective_overlay,
            };
            let selective_hit = state.apply_feature_with_selective_cache(
                feat,
                dag_branch_hashes.get(&feat.id).copied(),
                &mut target,
            );
            let felapsed = ft0.elapsed().as_secs_f64() * 1000.0;
            evaluated_features += 1;
            if is_cancelled() {
                return make_cancelled(
                    state,
                    feature_timings,
                    start,
                    evaluated_features,
                    selective_cache_hits,
                    resolved_parameters,
                    dag,
                    blocked_feature_ids,
                    geometry_stale,
                    staged,
                );
            }
            if selective_hit {
                selective_cache_hits += 1;
            }
            if state.solid_generation != prev_gen {
                if let Some(ch) = chain_hashes[i] {
                    state.last_solid_chain_hash = ch;
                }
                if !state.tnp_advanced_inline {
                    state.advance_tnp_after_feature(feat.id, prev_had_solid);
                }
                state.refresh_topology_counts();
                if let Some(ref mut q) = state.last_operation_quality {
                    let tnp_ok = state
                        .tnp_registry
                        .verify_completeness(state.last_face_count, None);
                    q.set_tnp_complete(tnp_ok);
                }
            }
            feature_timings.push(FeatureTiming {
                feature_id: feat.id,
                name: feat.name.clone(),
                icon: feat.icon().to_string(),
                elapsed_ms: felapsed,
                from_cache: selective_hit,
                face_count: state.last_face_count,
                edge_count: state.last_edge_count,
            });
            if let Some(ch) = chain_hashes[i] {
                if snapshot_ok && !geometry_stale && i < MAX_CACHE_ENTRIES {
                    if !staged.clear_first && i < staged.truncate_prefix {
                        if base_cache.entries.get(i).is_none_or(Option::is_none) {
                            if let Ok(cloned) = state.try_clone() {
                                let est_b = cloned.estimated_memory_bytes();
                                staged.replace_entries.push((
                                    i,
                                    ch,
                                    CacheEntry {
                                        state: cloned,
                                        estimated_bytes: est_b,
                                    },
                                ));
                            }
                        }
                    } else if i == virtual_len {
                        match state.try_clone() {
                            Ok(cloned) => {
                                let est_b = cloned.estimated_memory_bytes();
                                staged.append_entries.push((
                                    ch,
                                    CacheEntry {
                                        state: cloned,
                                        estimated_bytes: est_b,
                                    },
                                ));
                                virtual_len += 1;
                            }
                            Err(_) => {
                                snapshot_ok = false;
                            }
                        }
                    }
                }
            } else {
                snapshot_ok = false;
            }
        }

        let final_chain_hash = if limit > 0 && !geometry_stale {
            chain_hashes[limit - 1]
        } else {
            None
        };

        if is_cancelled() {
            return make_cancelled(
                state,
                feature_timings,
                start,
                evaluated_features,
                selective_cache_hits,
                resolved_parameters,
                dag,
                blocked_feature_ids,
                geometry_stale,
                staged,
            );
        }

        if !pre_diagnostics.is_empty() {
            pre_diagnostics.extend(state.diagnostics);
            state.diagnostics = pre_diagnostics;
        }

        if state
            .diagnostics
            .iter()
            .any(|d| d.failure_report.as_ref().is_some_and(|r| r.fit.is_some()))
        {
            let doc_hash = crate::evidence::ContentHash::from_json(self);
            for diag in &mut state.diagnostics {
                if let Some(ref mut rep) = diag.failure_report {
                    if let Some(fit) = rep.fit {
                        rep.provenance =
                            self.build_repair_provenance(diag.feature_id, fit.measure, &doc_hash);
                    }
                }
            }
        }

        let deflection_bits = linear_deflection.to_bits();
        let cached_hit = if geometry_stale {
            staged.update_final_artifacts = true;
            staged.final_artifacts = None;
            None
        } else {
            base_cache
                .final_artifacts
                .as_ref()
                .filter(|fa| {
                    fa.deflection_bits == deflection_bits
                        && ((evaluated_features == 0 && Some(fa.chain_hash) == final_chain_hash)
                            || (state.current_solid.is_some()
                                && state.solid_generation > 0
                                && state.last_solid_chain_hash != 0
                                && fa.solid_generation == state.solid_generation
                                && fa.solid_chain_hash == state.last_solid_chain_hash))
                })
                .map(|fa| {
                    (
                        std::sync::Arc::clone(&fa.mesh),
                        fa.mass_props,
                        fa.geometry_audit.clone(),
                    )
                })
        };

        let (mesh_arc_opt, mesh, mass_props, geometry_audit) =
            if let Some((m_arc, mp, ga)) = cached_hit {
                let m_owned = if materialize_owned_mesh {
                    (*m_arc).clone()
                } else {
                    RenderMesh::default()
                };
                (Some(m_arc), m_owned, mp, ga)
            } else if let Some(ref solid) = state.current_solid {
                let m_raw = solid.tessellate(linear_deflection, 0.25);
                if is_cancelled() {
                    return make_cancelled(
                        state,
                        feature_timings,
                        start,
                        evaluated_features,
                        selective_cache_hits,
                        resolved_parameters,
                        dag,
                        blocked_feature_ids,
                        geometry_stale,
                        staged,
                    );
                }
                let mp = solid.mass_properties();
                let ga = Some(solid.validate_geometry_report());
                if is_cancelled() {
                    return make_cancelled(
                        state,
                        feature_timings,
                        start,
                        evaluated_features,
                        selective_cache_hits,
                        resolved_parameters,
                        dag,
                        blocked_feature_ids,
                        geometry_stale,
                        staged,
                    );
                }
                let m_arc = std::sync::Arc::new(m_raw);
                let m_owned = if materialize_owned_mesh {
                    (*m_arc).clone()
                } else {
                    RenderMesh::default()
                };
                if let Some(fin_ch) = final_chain_hash {
                    let est_b = crate::eval::estimate_mesh_bytes(&m_arc);
                    staged.update_final_artifacts = true;
                    staged.final_artifacts = Some(crate::eval::CachedFinalArtifacts {
                        chain_hash: fin_ch,
                        solid_chain_hash: state.last_solid_chain_hash,
                        solid_generation: state.solid_generation,
                        deflection_bits,
                        mesh: std::sync::Arc::clone(&m_arc),
                        mass_props: mp,
                        geometry_audit: ga.clone(),
                        estimated_bytes: est_b,
                    });
                }
                (Some(m_arc), m_owned, mp, ga)
            } else {
                staged.update_final_artifacts = true;
                staged.final_artifacts = None;
                (None, RenderMesh::default(), MassProperties::default(), None)
            };

        if let (Some(ref solid), Some(ref m_arc)) = (&state.current_solid, &mesh_arc_opt) {
            if !m_arc.faces.is_empty()
                && state.tnp_registry.face_fingerprints.len() != m_arc.faces.len()
            {
                state
                    .tnp_registry
                    .populate_fingerprints_from_mesh(m_arc, solid);
            }
        }

        let last_operation_quality = state.last_operation_quality.or_else(|| {
            let tnp_ok = state
                .tnp_registry
                .verify_completeness(mass_props.num_faces as usize, mesh_arc_opt.as_deref());
            geometry_audit.as_ref().map(|audit| {
                hainbuch_kernel::OperationQualityReport::from_audit("Rebuild", audit, 0.0, tnp_ok)
            })
        });

        if mass_props.num_solids > 1 {
            if let Some(fid) = state.last_evaluated_id {
                state.diagnostics.push(FeatureDiagnostic::warning(
                    fid,
                    DiagCode::MultipleSolids,
                    format!(
                        "Bauteil besteht aus {} getrennten Volumenkörpern",
                        mass_props.num_solids
                    ),
                ));
            }
        }

        let mass_grams = (mass_props.volume_mm3 / 1000.0) * self.material.density_g_cm3();

        for up in &mut state.resolved_user_planes {
            if let Some(fid) = up.feature_id {
                if let Some(f) = self.features.iter().find(|n| n.id == fid) {
                    up.name = f.name.clone();
                }
            }
        }
        for rg in &mut state.ref_geometry {
            let (rg_id, rg_name) = match rg {
                crate::eval::RefGeometry::Plane { id, name, .. }
                | crate::eval::RefGeometry::Axis { id, name, .. }
                | crate::eval::RefGeometry::Point { id, name, .. } => (*id, name),
            };
            if let Some(f) = self.features.iter().find(|n| n.id == rg_id) {
                *rg_name = f.name.clone();
            }
        }

        let mut resolved_planes = Vec::with_capacity(6 + state.resolved_user_planes.len());
        for bp in BasePlane::ALL_SIX {
            resolved_planes.push(ResolvedRefPlane {
                feature_id: None,
                base_plane: Some(bp),
                name: bp.label().to_string(),
                frame: bp.frame(),
                visible: self.standard_plane_visibility[bp.index()],
                color: bp.color(),
                is_standard: true,
            });
        }
        resolved_planes.extend(state.resolved_user_planes);

        let detected_threads = recognize_threads_from_mesh(&mesh, &state.explicit_threads);
        let detected_knurls = state.detected_knurls;

        (
            RebuildOutput {
                solid: state.current_solid,
                mesh,
                mesh_arc: mesh_arc_opt,
                mass_props,
                mass_grams,
                diagnostics: state.diagnostics,
                sketch_reports: state.sketch_reports,
                reference_geometry: state.ref_geometry,
                resolved_planes,
                resolved_parameters,
                dag,
                detected_threads,
                detected_knurls,
                feature_timings,
                geometry_audit,
                last_operation_quality,
                last_heal_report: state.last_heal_report,
                tnp_registry: state.tnp_registry,
                elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
                reused_features: start,
                evaluated_features,
                selective_cache_hits,
                blocked_feature_ids,
                geometry_stale,
                cancelled: false,
            },
            staged,
        )
    }
}

fn apply_sketch_dimension_field(sketch: &mut Sketch2D, field: &str, val: f64) -> bool {
    if let Some(rest) = field.strip_prefix("circle_radius:") {
        if let Ok(eid) = rest.parse::<hainbuch_sketch::EntityId>() {
            return sketch.set_circle_radius(eid, val);
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("rect_w:") {
        if let Ok(eid) = rest.parse::<hainbuch_sketch::EntityId>() {
            let cur_h = sketch.entities.iter().find_map(|e| match *e {
                hainbuch_sketch::SketchEntity::Rectangle { id, height, .. } if id == eid => {
                    Some(height)
                }
                _ => None,
            });
            if let Some(h) = cur_h {
                return sketch.set_rectangle_dims(eid, val, h);
            }
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("rect_h:") {
        if let Ok(eid) = rest.parse::<hainbuch_sketch::EntityId>() {
            let cur_w = sketch.entities.iter().find_map(|e| match *e {
                hainbuch_sketch::SketchEntity::Rectangle { id, width, .. } if id == eid => {
                    Some(width)
                }
                _ => None,
            });
            if let Some(w) = cur_w {
                return sketch.set_rectangle_dims(eid, w, val);
            }
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("ellipse_rx:") {
        if let Ok(eid) = rest.parse::<hainbuch_sketch::EntityId>() {
            let cur = sketch.entities.iter().find_map(|e| match *e {
                hainbuch_sketch::SketchEntity::Ellipse {
                    id,
                    ry,
                    rotation_rad,
                    ..
                } if id == eid => Some((ry, rotation_rad)),
                _ => None,
            });
            if let Some((ry, rot)) = cur {
                return sketch.set_ellipse_dims(eid, val, ry, rot);
            }
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("ellipse_ry:") {
        if let Ok(eid) = rest.parse::<hainbuch_sketch::EntityId>() {
            let cur = sketch.entities.iter().find_map(|e| match *e {
                hainbuch_sketch::SketchEntity::Ellipse {
                    id,
                    rx,
                    rotation_rad,
                    ..
                } if id == eid => Some((rx, rotation_rad)),
                _ => None,
            });
            if let Some((rx, rot)) = cur {
                return sketch.set_ellipse_dims(eid, rx, val, rot);
            }
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("constraint:") {
        if let Ok(cid) = rest.parse::<hainbuch_sketch::ConstraintId>() {
            return sketch.set_constraint_value(cid, val);
        }
        return false;
    }
    if field == "polygon_circumradius" {
        if !val.is_finite() || val <= 1e-4 {
            return false;
        }
        let mut updated = false;
        for ent in &mut sketch.entities {
            if let hainbuch_sketch::SketchEntity::Point { x, y, .. } = ent {
                let r = x.hypot(*y);
                if r > 1e-9 {
                    let s = val / r;
                    *x *= s;
                    *y *= s;
                    updated = true;
                }
            }
        }
        return updated;
    }
    if let Some(rest) = field.strip_prefix("point_x:") {
        if !val.is_finite() {
            return false;
        }
        if let Ok(pid) = rest.parse::<hainbuch_sketch::EntityId>() {
            for ent in &mut sketch.entities {
                if let hainbuch_sketch::SketchEntity::Point { id, x, .. } = ent {
                    if *id == pid {
                        *x = val;
                        return true;
                    }
                }
            }
        }
        return false;
    }
    if let Some(rest) = field.strip_prefix("point_y:") {
        if !val.is_finite() {
            return false;
        }
        if let Ok(pid) = rest.parse::<hainbuch_sketch::EntityId>() {
            for ent in &mut sketch.entities {
                if let hainbuch_sketch::SketchEntity::Point { id, y, .. } = ent {
                    if *id == pid {
                        *y = val;
                        return true;
                    }
                }
            }
        }
        return false;
    }
    let mut map = HashMap::new();
    map.insert(field.to_string(), val);
    sketch.apply_named_dimensions(&map) > 0
}

pub(crate) fn apply_feature_field(kind: &mut FeatureKind, field: &str, val: f64) -> bool {
    match (kind, field) {
        (FeatureKind::ExtrudeBoss { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::ExtrudeCut { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::Fillet { radius_mm, .. }, "radius_mm") => *radius_mm = val,
        (FeatureKind::Fillet { radius_end_mm, .. }, "radius_end_mm") => *radius_end_mm = Some(val),
        (FeatureKind::Chamfer { distance_mm, .. }, "distance_mm") => *distance_mm = val,
        (FeatureKind::AsymmetricChamfer { dist1_mm, .. }, "dist1_mm" | "distance_1_mm") => {
            *dist1_mm = val
        }
        (FeatureKind::AsymmetricChamfer { dist2_mm, .. }, "dist2_mm" | "distance_2_mm") => {
            *dist2_mm = val
        }
        (FeatureKind::Shell { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::HoleWizard { diameter_mm, .. }, "diameter_mm") => *diameter_mm = val,
        (FeatureKind::HoleWizard { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::HoleWizard { x_mm, .. }, "x_mm") => *x_mm = val,
        (FeatureKind::HoleWizard { y_mm, .. }, "y_mm") => *y_mm = val,
        (
            FeatureKind::HoleWizard {
                counterbore_dia_mm, ..
            },
            "counterbore_dia_mm",
        ) => *counterbore_dia_mm = val,
        (
            FeatureKind::HoleWizard {
                counterbore_depth_mm,
                ..
            },
            "counterbore_depth_mm",
        ) => *counterbore_depth_mm = val,
        (
            FeatureKind::HoleWizard {
                countersink_dia_mm, ..
            },
            "countersink_dia_mm",
        ) => *countersink_dia_mm = val,
        (
            FeatureKind::HoleWizard {
                countersink_angle_deg,
                ..
            },
            "countersink_angle_deg",
        ) => *countersink_angle_deg = val,
        (FeatureKind::Thread { nominal_dia_mm, .. }, "nominal_dia_mm") => *nominal_dia_mm = val,
        (FeatureKind::Thread { pitch_mm, .. }, "pitch_mm") => *pitch_mm = val,
        (FeatureKind::Thread { length_mm, .. }, "length_mm") => *length_mm = val,
        (FeatureKind::Thread { x_mm, .. }, "x_mm") => *x_mm = val,
        (FeatureKind::Thread { y_mm, .. }, "y_mm") => *y_mm = val,
        (FeatureKind::Thread { plane, .. }, "offset_mm") => plane.offset_mm = val,
        (FeatureKind::Knurl { pitch_mm, .. }, "pitch_mm") => *pitch_mm = val,
        (FeatureKind::Knurl { length_mm, .. }, "length_mm") => *length_mm = val,
        (FeatureKind::Knurl { offset_mm, .. }, "offset_mm") => *offset_mm = val,
        (FeatureKind::Knurl { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::Groove { offset_mm, .. }, "offset_mm") => *offset_mm = val,
        (FeatureKind::Groove { width_mm, .. }, "width_mm") => *width_mm = val,
        (FeatureKind::Groove { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::MoveFace { offset_mm, .. }, "offset_mm") => *offset_mm = val,
        (FeatureKind::SplitFace { plane, .. }, "offset_mm") => plane.offset_mm = val,
        (FeatureKind::SplitFace { plane, .. }, "angle_deg") => plane.angle_deg = val,
        (FeatureKind::TextEngrave { height_mm, .. }, "height_mm") => *height_mm = val,
        (FeatureKind::TextEngrave { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::TextEngrave { spacing_mm, .. }, "spacing_mm") => *spacing_mm = val,
        (FeatureKind::TextEngrave { plane, .. }, "offset_mm") => plane.offset_mm = val,
        (FeatureKind::TextEngrave { plane, .. }, "angle_deg") => plane.angle_deg = val,
        (FeatureKind::ThickenSurface { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::FillPatch { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::SurfaceKnit { tolerance_mm }, "tolerance_mm") => *tolerance_mm = val,
        (FeatureKind::RuledSurface { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::SurfaceExtend { distance_mm, .. }, "distance_mm") => *distance_mm = val,
        (FeatureKind::BoundaryPatchG2 { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::GuideLoft { twist_deg, .. }, "twist_deg") => *twist_deg = val,
        (FeatureKind::CurveDrivenPattern { count, .. }, "count") => {
            *count = (val.round() as u32).clamp(2, 64)
        }
        (FeatureKind::SheetBaseFlange { base_width_mm, .. }, "base_width_mm") => {
            *base_width_mm = val
        }
        (FeatureKind::SheetBaseFlange { base_depth_mm, .. }, "base_depth_mm") => {
            *base_depth_mm = val
        }
        (FeatureKind::SheetBaseFlange { params, .. }, "thickness_mm") => params.thickness_mm = val,
        (FeatureKind::SheetBaseFlange { params, .. }, "bend_radius_mm") => {
            params.bend_radius_mm = val
        }
        (FeatureKind::SheetBaseFlange { params, .. }, "k_factor") => params.k_factor = val,
        (FeatureKind::SheetEdgeFlange { flange }, "length_mm") => flange.length_mm = val,
        (FeatureKind::SheetEdgeFlange { flange }, "angle_deg") => flange.angle_deg = val,
        (FeatureKind::SheetMetal { part }, "base_width_mm") => part.base_width_mm = val,
        (FeatureKind::SheetMetal { part }, "base_depth_mm") => part.base_depth_mm = val,
        (FeatureKind::SheetMetal { part }, "thickness_mm") => part.params.thickness_mm = val,
        (FeatureKind::SheetMetal { part }, "bend_radius_mm") => part.params.bend_radius_mm = val,
        (FeatureKind::SheetMetal { part }, "k_factor") => part.params.k_factor = val,
        (FeatureKind::SheetMetal { part }, "relief_width_mm") => part.params.relief_width_mm = val,
        (FeatureKind::SheetMetal { part }, "relief_depth_mm") => part.params.relief_depth_mm = val,
        (
            FeatureKind::CircularHolePattern {
                bolt_circle_dia_mm, ..
            },
            "bolt_circle_dia_mm",
        ) => *bolt_circle_dia_mm = val,
        (FeatureKind::CircularHolePattern { hole_dia_mm, .. }, "hole_dia_mm") => *hole_dia_mm = val,
        (FeatureKind::CircularHolePattern { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::RevolveBoss { angle_deg, .. }, "angle_deg") => *angle_deg = val,
        (FeatureKind::RevolveCut { angle_deg, .. }, "angle_deg") => *angle_deg = val,
        (FeatureKind::Draft { angle_deg, .. }, "angle_deg" | "draft_angle_deg") => *angle_deg = val,
        (FeatureKind::LoftConic { bottom_dia_mm, .. }, "bottom_dia_mm") => *bottom_dia_mm = val,
        (FeatureKind::LoftConic { mid_dia_mm, .. }, "mid_dia_mm") => *mid_dia_mm = val,
        (FeatureKind::LoftConic { top_dia_mm, .. }, "top_dia_mm") => *top_dia_mm = val,
        (FeatureKind::LoftConic { height_mm, .. }, "height_mm") => *height_mm = val,
        (FeatureKind::LinearPattern { spacing_x_mm, .. }, "spacing_x_mm") => *spacing_x_mm = val,
        (FeatureKind::LinearPattern { spacing_z_mm, .. }, "spacing_z_mm") => *spacing_z_mm = val,
        (
            FeatureKind::RefPlane {
                plane, definition, ..
            },
            "offset_mm",
        ) => {
            plane.offset_mm = val;
            match definition {
                Some(RefPlaneDef::OffsetAngle { offset_mm, .. })
                | Some(RefPlaneDef::ParallelToFace { offset_mm, .. }) => *offset_mm = val,
                _ => {}
            }
        }
        (
            FeatureKind::RefPlane {
                plane, definition, ..
            },
            "angle_deg",
        ) => {
            plane.angle_deg = val;
            match definition {
                Some(RefPlaneDef::OffsetAngle { angle_deg, .. })
                | Some(RefPlaneDef::TangentToCylinder { angle_deg, .. }) => *angle_deg = val,
                _ => {}
            }
        }
        (FeatureKind::RefPlane { definition, .. }, "angle_v_deg") => {
            if let Some(RefPlaneDef::OffsetAngle { angle_v_deg, .. }) = definition {
                *angle_v_deg = val;
            }
        }
        (FeatureKind::Sketch { plane, .. }, "offset_mm") => plane.offset_mm = val,
        (FeatureKind::Sketch { plane, .. }, "angle_deg") => plane.angle_deg = val,
        (FeatureKind::Sketch { sketch, .. }, other)
        | (FeatureKind::SketchOnFace { sketch, .. }, other) => {
            return apply_sketch_dimension_field(sketch, other, val);
        }
        (FeatureKind::HoleWizard { plane, .. }, "offset_mm")
        | (FeatureKind::LoftConic { plane, .. }, "offset_mm")
        | (FeatureKind::MirrorBody { plane, .. }, "offset_mm")
        | (FeatureKind::Rib { plane, .. }, "offset_mm") => plane.offset_mm = val,
        (FeatureKind::Draft { neutral_plane, .. }, "offset_mm") => neutral_plane.offset_mm = val,
        (FeatureKind::SweepPipe { outer_dia_mm, .. }, "outer_dia_mm") => *outer_dia_mm = val,
        (FeatureKind::SweepPipe { wall_mm, .. }, "wall_mm") => *wall_mm = val,
        (
            FeatureKind::CircularBodyPattern {
                total_angle_deg, ..
            },
            "total_angle_deg",
        ) => *total_angle_deg = val,
        (FeatureKind::Rib { thickness_mm, .. }, "thickness_mm") => *thickness_mm = val,
        (FeatureKind::Rib { height_mm, .. }, "height_mm") => *height_mm = val,
        (FeatureKind::BooleanCombine { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        _ => return false,
    }
    true
}
