#![cfg_attr(
    not(test),
    deny(clippy::unwrap_used, clippy::expect_used, clippy::panic)
)]
//! Parametric feature tree, rollback bar, material library, undo/redo, and .hcad persistence.

pub mod assembly;
pub mod cache;
pub mod cam;
pub mod cam_advanced;
pub mod certified_math;
pub mod clamping;
pub mod command_engine;
pub mod dag;
pub mod design_table;
pub mod diff;
pub mod disk_cache;
pub mod document;
pub mod drawing;
pub mod engineering;
pub mod eval;
pub(crate) mod eval_profiles;
pub mod evidence;
pub mod export_3mf;
pub mod failure;
pub mod featureworks;
pub mod fem;
pub mod fem_direct;
pub mod fem_nonlinear;
pub mod fem_physics;
pub mod history;
pub mod iso286;
pub mod job;
pub mod library;
pub mod live_sync;
pub mod mesh_fit;
pub mod metrology;
pub mod naming;
pub mod native_tet10;
pub mod openfoam;
pub mod optimizer;
pub mod params;
pub mod project;
pub mod rotordynamics;
pub mod routing;
pub mod sheet_metal;
pub mod step_validation;
pub mod surfacing;
pub mod threads;
pub mod tnp;
pub mod tolerance_scan;
pub mod toolbox;
pub mod verify;
pub mod version;
pub mod wall_thickness;
pub mod weldments;
pub mod workholding;

pub use document::{
    assess_neutral_export_loss, assess_neutral_import_loss, export_part_cad_checked,
    export_part_cad_checked_with_report, export_step_with_semantic_material, import_cad_file,
    BooleanOp, BoundaryPatchMode, FeatureKind, FeatureNode, GeometrySourceProvenance,
    LinkedCadSourceAuditEntry, LinkedCadSourceAuditReport, LinkedCadSourceBinding,
    LinkedCadSourceStatus, MaterialAssignmentStatus, MaterialProvenanceRecord, NeutralCadFormat,
    NeutralInterchangeLossReport, PartConfiguration, PartDocument, StepExportMaterialReport,
    SurfaceGuideRef, SurfaceProfileRef,
};
pub use eval::{
    collect_resolved_explicit_threads_and_knurls, DiagCode, FeatureDiagnostic, FeatureTiming,
    RebuildCache, RebuildOutput, RefGeometry, Severity,
};
pub use history::UndoHistory;
pub use job::{CancellationToken, JobContext, JobError};
pub use naming::{EdgeSignature, FaceSignature};

pub use assembly::{
    infer_mate_from_picked_faces, AssemblyConfiguration, InContextLink, InContextResolvedLink,
    InContextSource,
};
pub use dag::DependencyGraph;
pub use design_table::{
    export_configurations_csv, import_configurations_csv, DesignTableImportReport,
};
pub use featureworks::{
    recognize_brep_features, recognize_brep_features_with_provenance,
    recognize_features_with_provenance, FeatureWorksRecognitionStatus, FeatureWorksReport,
    RecognizedChamfer, RecognizedFillet, RecognizedHole, RecognizedPocket,
};
pub use library::{builtin_library, insert_library_item, DesignLibraryItem};
pub use params::{
    eval_expression, resolve_parameters, GlobalParameter, ParamError, ParameterBinding,
};
pub use sheet_metal::{FlatPattern2D, SheetMetalParams, SheetMetalPart};
pub use step_validation::{
    inject_step_semantic_material, parse_step_semantic_material, validate_export_format_extension,
    verify_step_material_sidecar, CanonicalExportFormat, StepSemanticMaterialReport,
    StepSidecarMaterialCheck,
};
pub use threads::{
    deduplicate_coaxial_threads, lookup_thread_spec, partition_authoritative_and_heuristic_threads,
    recognize_threads_from_mesh, DetectedKnurl, DetectedThread, IsoThreadSpec, KnurlPattern,
    ThreadDetectionSource, DIN82_PITCHES_MM, ISO_THREAD_SPECS,
};
pub use toolbox::{
    generate_toolbox_part_document, generate_toolbox_solid, list_toolbox_catalog,
    ToolboxCatalogEntry, ToolboxSpec,
};
pub use verify::OverallEngineeringVerdict;

use crate::eval::valid_coord;
use crate::naming::resolve_faces;
pub use hainbuch_kernel::{
    BrepHoleInfo, CurvatureCombSample, CurveKind, DeepHealReport,
    FaceCurvatureCombVisualDiagnostic, GeometryAuditReport, HoleClassification, InertiaTensor,
    KernelErrorCode, MassInertiaKgMm2, MeshQualityGrade, MeshQualityReport, OperationQualityReport,
    ProjectedCurve2D, RecognizedHoleEditKind, RecognizedHoleEditResult, RecognizedHoleEditSpec,
    SeamContinuityLevel, SeamContinuityTolerances, SeamEdgeContinuity, SurfaceContinuityReport,
    SurfaceKind, SurfaceSeamContinuityReport,
};
use hainbuch_kernel::{BrepSolid, KernelError, PlaneFrame, RenderMesh};
pub use hainbuch_sketch::{Sketch3D, Sketch3DEntity};
use serde::{Deserialize, Serialize};
use thiserror::Error;

pub type FeatureId = u32;
pub const CURRENT_SCHEMA_VERSION: u32 = 2;

pub(crate) fn legacy_schema_version() -> u32 {
    1
}

pub(crate) fn default_true() -> bool {
    true
}

pub(crate) fn default_countersink_angle() -> f64 {
    90.0
}

pub(crate) fn default_text_spacing() -> f64 {
    1.5
}

pub(crate) fn default_std_plane_visibility() -> [bool; 6] {
    // Front, Top, Right visible by default; Back, Bottom, Left hidden to avoid coplanar Z-fighting at origin
    [true, false, true, false, true, false]
}

#[derive(Debug, Error)]
pub enum CoreError {
    #[error("Kernel error: {0}")]
    Kernel(#[from] KernelError),
    #[error("Sketch {0} not found")]
    MissingSketch(FeatureId),
    #[error("Feature has no closed profiles")]
    NoProfiles,
    #[error("Nicht unterstützte Dokumentversion {found} (unterstützt bis v{supported})")]
    UnsupportedVersion { found: u32, supported: u32 },
    #[error("Ungültiges CAD-Dokument: {0}")]
    InvalidDocument(String),
    #[error("IO error: {0}")]
    Io(#[from] std::io::Error),
    #[error("Serialization error: {0}")]
    Serde(#[from] serde_json::Error),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum BasePlane {
    Front,
    Back,
    Top,
    Bottom,
    Right,
    Left,
}

impl BasePlane {
    pub const ALL_SIX: [BasePlane; 6] = [
        BasePlane::Front,
        BasePlane::Back,
        BasePlane::Top,
        BasePlane::Bottom,
        BasePlane::Right,
        BasePlane::Left,
    ];

    pub fn index(self) -> usize {
        match self {
            BasePlane::Front => 0,
            BasePlane::Back => 1,
            BasePlane::Top => 2,
            BasePlane::Bottom => 3,
            BasePlane::Right => 4,
            BasePlane::Left => 5,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            BasePlane::Front => "Ebene Vorne",
            BasePlane::Back => "Ebene Hinten",
            BasePlane::Top => "Ebene Oben",
            BasePlane::Bottom => "Ebene Unten",
            BasePlane::Right => "Ebene Rechts",
            BasePlane::Left => "Ebene Links",
        }
    }

    pub fn short_label(self) -> &'static str {
        match self {
            BasePlane::Front => "Vorne",
            BasePlane::Back => "Hinten",
            BasePlane::Top => "Oben",
            BasePlane::Bottom => "Unten",
            BasePlane::Right => "Rechts",
            BasePlane::Left => "Links",
        }
    }

    pub fn frame(self) -> PlaneFrame {
        match self {
            BasePlane::Front => PlaneFrame::front(),
            BasePlane::Back => PlaneFrame::back(),
            BasePlane::Top => PlaneFrame::top(),
            BasePlane::Bottom => PlaneFrame::bottom(),
            BasePlane::Right => PlaneFrame::right(),
            BasePlane::Left => PlaneFrame::left(),
        }
    }

    pub fn color(self) -> [f32; 3] {
        match self {
            BasePlane::Front => [0.18, 0.48, 0.88],
            BasePlane::Back => [0.30, 0.64, 0.94],
            BasePlane::Top => [0.16, 0.66, 0.36],
            BasePlane::Bottom => [0.24, 0.72, 0.58],
            BasePlane::Right => [0.84, 0.22, 0.24],
            BasePlane::Left => [0.88, 0.44, 0.20],
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PlaneRef {
    pub base: BasePlane,
    pub offset_mm: f64,
    #[serde(default)]
    pub angle_deg: f64,
}

impl PlaneRef {
    pub fn new(base: BasePlane, offset_mm: f64) -> Self {
        Self {
            base,
            offset_mm,
            angle_deg: 0.0,
        }
    }

    pub fn with_angle(base: BasePlane, offset_mm: f64, angle_deg: f64) -> Self {
        Self {
            base,
            offset_mm,
            angle_deg,
        }
    }

    pub fn is_valid(self) -> bool {
        valid_coord(self.offset_mm) && self.angle_deg.is_finite()
    }

    pub fn to_frame(self) -> PlaneFrame {
        self.base
            .frame()
            .offset(self.offset_mm)
            .rotated_around_u(self.angle_deg)
    }
}

/// Constructive parametric definition of a user `RefPlane` feature.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum RefPlaneDef {
    /// Offset along parent normal and/or tilted around parent local U and V axes (2-axis spatial tilt).
    /// When `parent_plane_id` is `Some(pid)`, chains dynamically onto that upstream `RefPlane`.
    OffsetAngle {
        #[serde(default)]
        parent_plane_id: Option<FeatureId>,
        base: BasePlane,
        offset_mm: f64,
        #[serde(default)]
        angle_deg: f64,
        #[serde(default)]
        angle_v_deg: f64,
    },
    /// Parallel to a planar B-Rep face tracked via Topological Naming (`FaceSignature`).
    ParallelToFace {
        face_id: u32,
        face_signature: FaceSignature,
        offset_mm: f64,
    },
    /// Symmetric midplane halfway between two planar B-Rep faces tracked via Topological Naming.
    MidplaneBetweenFaces {
        face1_id: u32,
        face1_signature: FaceSignature,
        face2_id: u32,
        face2_signature: FaceSignature,
    },
    /// Plane tangent to a cylindrical B-Rep face at azimuth `angle_deg` around its axis.
    TangentToCylinder {
        face_id: u32,
        face_signature: FaceSignature,
        #[serde(default)]
        angle_deg: f64,
    },
    /// Defined by 3 non-collinear 3D points (origin = p1, +U = p2 - p1, +N = (p2 - p1) x (p3 - p1)).
    ThroughThreePoints {
        p1: [f64; 3],
        p2: [f64; 3],
        p3: [f64; 3],
    },
}

impl RefPlaneDef {
    /// Resolves a preview `PlaneFrame` against already-evaluated planes and the current solid,
    /// reusing an already-tessellated `existing_mesh` whenever supplied to avoid redundant OCCT tessellation.
    pub fn resolve_preview_with_mesh(
        &self,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
        existing_mesh: Option<&RenderMesh>,
    ) -> Option<PlaneFrame> {
        match self {
            RefPlaneDef::OffsetAngle {
                parent_plane_id,
                base,
                offset_mm,
                angle_deg,
                angle_v_deg,
            } => {
                if !offset_mm.is_finite()
                    || !angle_deg.is_finite()
                    || !angle_v_deg.is_finite()
                    || angle_deg.abs() > 180.0
                    || angle_v_deg.abs() > 180.0
                {
                    return None;
                }
                let parent_frame = if let Some(pid) = parent_plane_id {
                    resolved_planes
                        .iter()
                        .find(|p| p.feature_id == Some(*pid))
                        .map(|p| p.frame)?
                } else {
                    base.frame()
                };
                Some(
                    parent_frame
                        .offset(*offset_mm)
                        .rotated_uv(*angle_deg, *angle_v_deg),
                )
            }
            RefPlaneDef::ParallelToFace {
                face_id,
                face_signature,
                offset_mm,
            } => {
                if !offset_mm.is_finite() {
                    return None;
                }
                let s = solid?;
                let owned_mesh;
                let mesh = match existing_mesh {
                    Some(m) if !m.faces.is_empty() => m,
                    _ => {
                        owned_mesh = s.tessellate(0.5, 0.5);
                        &owned_mesh
                    }
                };
                let res = resolve_faces(mesh, &[*face_id], std::slice::from_ref(face_signature));
                if !res.ambiguous.is_empty() || !res.missing.is_empty() {
                    return None;
                }
                let target_id = *res.ids.first()?;
                s.planar_face_frame(target_id).map(|f| f.offset(*offset_mm))
            }
            RefPlaneDef::MidplaneBetweenFaces {
                face1_id,
                face1_signature,
                face2_id,
                face2_signature,
            } => {
                let s = solid?;
                let owned_mesh;
                let mesh = match existing_mesh {
                    Some(m) if !m.faces.is_empty() => m,
                    _ => {
                        owned_mesh = s.tessellate(0.5, 0.5);
                        &owned_mesh
                    }
                };
                let r1 = resolve_faces(mesh, &[*face1_id], std::slice::from_ref(face1_signature));
                let r2 = resolve_faces(mesh, &[*face2_id], std::slice::from_ref(face2_signature));
                if !r1.ambiguous.is_empty()
                    || !r1.missing.is_empty()
                    || !r2.ambiguous.is_empty()
                    || !r2.missing.is_empty()
                {
                    return None;
                }
                let id1 = *r1.ids.first()?;
                let id2 = *r2.ids.first()?;
                if id1 == id2 {
                    return None;
                }
                let f1 = s.planar_face_frame(id1)?;
                let f2 = s.planar_face_frame(id2)?;
                PlaneFrame::midplane(&f1, &f2)
            }
            RefPlaneDef::TangentToCylinder {
                face_id,
                face_signature,
                angle_deg,
            } => {
                if !angle_deg.is_finite() {
                    return None;
                }
                let s = solid?;
                let owned_mesh;
                let mesh = match existing_mesh {
                    Some(m) if !m.faces.is_empty() => m,
                    _ => {
                        owned_mesh = s.tessellate(0.5, 0.5);
                        &owned_mesh
                    }
                };
                let res = resolve_faces(mesh, &[*face_id], std::slice::from_ref(face_signature));
                if !res.ambiguous.is_empty() || !res.missing.is_empty() {
                    return None;
                }
                let target_id = *res.ids.first()?;
                s.cylindrical_face_tangent(target_id, *angle_deg)
            }
            RefPlaneDef::ThroughThreePoints { p1, p2, p3 } => {
                PlaneFrame::from_three_points(*p1, *p2, *p3)
            }
        }
    }
}

/// Persistent named 3D camera viewpoint stored directly inside `PartDocument` (`.hcad` / `.hcproj`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SavedCameraView {
    pub name: String,
    pub target: [f32; 3],
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    #[serde(default)]
    pub orthographic: bool,
}

/// Evaluated 3D reference plane exported by `RebuildOutput` for dynamic 3D rendering,
/// ray picking, viewport labels, and sketch creation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ResolvedRefPlane {
    /// `None` for the 6 standard planes; `Some(fid)` for user `RefPlane` features.
    pub feature_id: Option<FeatureId>,
    /// `Some(b)` for the 6 standard planes; `None` for user `RefPlane` features.
    pub base_plane: Option<BasePlane>,
    pub name: String,
    pub frame: PlaneFrame,
    pub visible: bool,
    pub color: [f32; 3],
    pub is_standard: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MaterialKind {
    AlloySteel42CrMo4,
    Aluminum6061,
    Stainless304,
    TitaniumTi6Al4V,
    BrassCuZn39Pb3,
    PomDelrin,
    #[serde(alias = "CFRP", alias = "Carbon", alias = "CarbonFiber")]
    CarbonFiberCFRP,
    #[serde(alias = "Inconel", alias = "IN718")]
    Inconel718,
    #[serde(alias = "Magnesium", alias = "AZ91D")]
    MagnesiumAZ91D,
    #[serde(alias = "CCMR", alias = "CarbonCeramic")]
    CarbonCeramicCCMR,
    #[serde(alias = "Rubber", alias = "Gummi")]
    RubberMotorsport,
}

impl MaterialKind {
    pub const ALL: [MaterialKind; 11] = [
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::Aluminum6061,
        MaterialKind::Stainless304,
        MaterialKind::TitaniumTi6Al4V,
        MaterialKind::BrassCuZn39Pb3,
        MaterialKind::PomDelrin,
        MaterialKind::CarbonFiberCFRP,
        MaterialKind::Inconel718,
        MaterialKind::MagnesiumAZ91D,
        MaterialKind::CarbonCeramicCCMR,
        MaterialKind::RubberMotorsport,
    ];

    /// Parse a material identifier or common alias (case-insensitive).
    pub fn from_str_alias(s: &str) -> Option<MaterialKind> {
        match s.trim().to_ascii_lowercase().as_str() {
            "42crmo4" | "steel" | "alloysteel42crmo4" => Some(MaterialKind::AlloySteel42CrMo4),
            "6061" | "alu" | "al6061" | "aluminum" | "aluminium" | "aluminum6061"
            | "aluminium6061" => Some(MaterialKind::Aluminum6061),
            "304" | "stainless" | "stainless304" => Some(MaterialKind::Stainless304),
            "ti6al4v" | "titanium" | "titaniumti6al4v" => Some(MaterialKind::TitaniumTi6Al4V),
            "brass" | "cuzn39pb3" | "brasscuzn39pb3" => Some(MaterialKind::BrassCuZn39Pb3),
            "pom" | "delrin" | "pomdelrin" => Some(MaterialKind::PomDelrin),
            "cfrp" | "carbon" | "carbonfiber" | "carbonfibercfrp" | "carbon_fiber" | "cfk" => {
                Some(MaterialKind::CarbonFiberCFRP)
            }
            "inconel" | "inconel718" | "in718" | "inconel_718" => Some(MaterialKind::Inconel718),
            "magnesium" | "az91d" | "magnesiumaz91d" | "mg" => Some(MaterialKind::MagnesiumAZ91D),
            "ccmr" | "ccm-r" | "carbonceramic" | "carbonceramicccmr" | "ceramic" => {
                Some(MaterialKind::CarbonCeramicCCMR)
            }
            "rubber" | "gummi" | "rubbermotorsport" | "elastomer" | "tire" => {
                Some(MaterialKind::RubberMotorsport)
            }
            _ => None,
        }
    }

    /// Standard international engineering designation written to ISO 10303-214 / AP242
    /// `MATERIAL_DESIGNATION` and `DESCRIPTIVE_REPRESENTATION_ITEM` entities.
    pub fn step_designation(self) -> &'static str {
        match self {
            MaterialKind::AlloySteel42CrMo4 => "42CrMo4 (1.7225 / AISI 4140)",
            MaterialKind::Aluminum6061 => "Aluminium 6061-T6 (AA 6061 / EN AW-6061)",
            MaterialKind::Stainless304 => "Stainless Steel 304 (1.4301 / AISI 304)",
            MaterialKind::TitaniumTi6Al4V => "Titanium Ti-6Al-4V (Grade 5 / 3.7165)",
            MaterialKind::BrassCuZn39Pb3 => "Brass CuZn39Pb3 (CW614N / 2.0401)",
            MaterialKind::PomDelrin => "POM-C Delrin (Polyoxymethylene)",
            MaterialKind::CarbonFiberCFRP => "Carbon Fiber Reinforced Polymer (CFRP)",
            MaterialKind::Inconel718 => "Inconel 718 (UNS N07718 / 2.4668)",
            MaterialKind::MagnesiumAZ91D => "Magnesium AZ91D (3.5912)",
            MaterialKind::CarbonCeramicCCMR => "Carbon-Ceramic CCM-R",
            MaterialKind::RubberMotorsport => "Motorsport Elastomer / Rubber",
        }
    }

    /// Strictly maps an ISO 10303-214 / AP242 material designation string (DIN/EN/AISI/UNS/
    /// Werkstoffnummer or Hainbuch canonical label) to a [`MaterialKind`].
    /// Returns `None` for unknown, unassigned, or ambiguous generic strings (fail-closed).
    pub fn from_step_designation(raw: &str) -> Option<MaterialKind> {
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return None;
        }
        let low = trimmed.to_ascii_lowercase();
        if low.contains("unassigned")
            || low.contains("unknown")
            || low.contains("unbekannt")
            || low.contains("nicht verifiziert")
        {
            return None;
        }
        if let Some(exact) = Self::from_str_alias(&low) {
            return Some(exact);
        }
        let compact: String = low.chars().filter(|c| c.is_ascii_alphanumeric()).collect();
        if compact.is_empty() {
            return None;
        }
        if compact.contains("6061")
            || compact.contains("almg1sicu")
            || low.contains("3.3211")
            || compact.contains("aluminum6061")
            || compact.contains("aluminium6061")
        {
            return Some(MaterialKind::Aluminum6061);
        }
        if compact.contains("42crmo4")
            || low.contains("1.7225")
            || compact.contains("aisi4140")
            || compact.contains("sae4140")
            || compact.contains("alloysteel42crmo4")
        {
            return Some(MaterialKind::AlloySteel42CrMo4);
        }
        if low.contains("1.4301")
            || compact.contains("aisi304")
            || compact.contains("stainless304")
            || compact.contains("stainlesssteel304")
            || compact.contains("x5crni1810")
            || compact.contains("v2a")
        {
            return Some(MaterialKind::Stainless304);
        }
        if compact.contains("ti6al4v")
            || low.contains("3.7165")
            || (compact.contains("titan") && compact.contains("grade5"))
        {
            return Some(MaterialKind::TitaniumTi6Al4V);
        }
        if compact.contains("cuzn39pb3")
            || compact.contains("cw614n")
            || low.contains("2.0401")
            || compact.contains("c38500")
            || compact.contains("brasscuzn39pb3")
        {
            return Some(MaterialKind::BrassCuZn39Pb3);
        }
        if compact.contains("pomc")
            || compact.contains("pomdelrin")
            || compact.contains("delrin")
            || compact.contains("polyoxymethylene")
            || compact == "pom"
        {
            return Some(MaterialKind::PomDelrin);
        }
        if compact.contains("cfrp")
            || compact.contains("carbonfiber")
            || compact.contains("carbonfibre")
            || compact.contains("carbonfaserverbund")
            || compact.contains("cfk")
        {
            return Some(MaterialKind::CarbonFiberCFRP);
        }
        if compact.contains("inconel718")
            || compact.contains("in718")
            || compact.contains("n07718")
            || low.contains("2.4668")
            || compact.contains("alloy718")
        {
            return Some(MaterialKind::Inconel718);
        }
        if compact.contains("az91d") || compact.contains("magnesiumaz91d") || low.contains("3.5912")
        {
            return Some(MaterialKind::MagnesiumAZ91D);
        }
        if compact.contains("ccmr")
            || compact.contains("carbonceramic")
            || compact.contains("carbonkeramik")
        {
            return Some(MaterialKind::CarbonCeramicCCMR);
        }
        if compact.contains("rubbermotorsport") || compact.contains("motorsportelastomer") {
            return Some(MaterialKind::RubberMotorsport);
        }
        None
    }

    pub fn name(self) -> &'static str {
        match self {
            MaterialKind::AlloySteel42CrMo4 => "Vergütungsstahl 42CrMo4 (7,85 g/cm³)",
            MaterialKind::Aluminum6061 => "Aluminium 6061-T6 (2,70 g/cm³)",
            MaterialKind::Stainless304 => "Edelstahl 1.4301 / V2A (8,00 g/cm³)",
            MaterialKind::TitaniumTi6Al4V => "Titan Ti-6Al-4V (4,43 g/cm³)",
            MaterialKind::BrassCuZn39Pb3 => "Messing CuZn39Pb3 (8,47 g/cm³)",
            MaterialKind::PomDelrin => "POM-C Delrin (1,41 g/cm³)",
            MaterialKind::CarbonFiberCFRP => "Carbon-Faserverbund CFRP (1,58 g/cm³)",
            MaterialKind::Inconel718 => "Nickel-Superlegierung Inconel 718 (8,19 g/cm³)",
            MaterialKind::MagnesiumAZ91D => "Magnesiumguss AZ91D (1,81 g/cm³)",
            MaterialKind::CarbonCeramicCCMR => "Carbon-Keramik CCM-R (2,45 g/cm³)",
            MaterialKind::RubberMotorsport => "Motorsport-Elastomer / Gummi (1,15 g/cm³)",
        }
    }

    /// Density in g/cm³ (also equals mg/mm³).
    pub fn density_g_cm3(self) -> f64 {
        match self {
            MaterialKind::AlloySteel42CrMo4 => 7.85,
            MaterialKind::Aluminum6061 => 2.70,
            MaterialKind::Stainless304 => 8.00,
            MaterialKind::TitaniumTi6Al4V => 4.43,
            MaterialKind::BrassCuZn39Pb3 => 8.47,
            MaterialKind::PomDelrin => 1.41,
            MaterialKind::CarbonFiberCFRP => 1.58,
            MaterialKind::Inconel718 => 8.19,
            MaterialKind::MagnesiumAZ91D => 1.81,
            MaterialKind::CarbonCeramicCCMR => 2.45,
            MaterialKind::RubberMotorsport => 1.15,
        }
    }

    /// Linear RGB base color for CAD shading.
    pub fn base_color(self) -> [f32; 3] {
        match self {
            MaterialKind::AlloySteel42CrMo4 => [0.64, 0.68, 0.73],
            MaterialKind::Aluminum6061 => [0.78, 0.81, 0.85],
            MaterialKind::Stainless304 => [0.74, 0.75, 0.77],
            MaterialKind::TitaniumTi6Al4V => [0.58, 0.56, 0.54],
            MaterialKind::BrassCuZn39Pb3 => [0.82, 0.68, 0.34],
            MaterialKind::PomDelrin => [0.22, 0.24, 0.27],
            MaterialKind::CarbonFiberCFRP => [0.16, 0.17, 0.19],
            MaterialKind::Inconel718 => [0.62, 0.59, 0.53],
            MaterialKind::MagnesiumAZ91D => [0.73, 0.72, 0.68],
            MaterialKind::CarbonCeramicCCMR => [0.30, 0.31, 0.34],
            MaterialKind::RubberMotorsport => [0.11, 0.11, 0.12],
        }
    }

    /// Young's modulus E in MPa (N/mm²).
    pub fn youngs_modulus_mpa(self) -> f64 {
        match self {
            MaterialKind::AlloySteel42CrMo4 => 210_000.0,
            MaterialKind::Aluminum6061 => 68_900.0,
            MaterialKind::Stainless304 => 193_000.0,
            MaterialKind::TitaniumTi6Al4V => 113_800.0,
            MaterialKind::BrassCuZn39Pb3 => 97_000.0,
            MaterialKind::PomDelrin => 3_100.0,
            MaterialKind::CarbonFiberCFRP => 70_000.0,
            MaterialKind::Inconel718 => 205_000.0,
            MaterialKind::MagnesiumAZ91D => 45_000.0,
            MaterialKind::CarbonCeramicCCMR => 180_000.0,
            MaterialKind::RubberMotorsport => 50.0,
        }
    }

    /// Poisson's ratio ν.
    pub fn poissons_ratio(self) -> f64 {
        match self {
            MaterialKind::AlloySteel42CrMo4 => 0.29,
            MaterialKind::Aluminum6061 => 0.33,
            MaterialKind::Stainless304 => 0.29,
            MaterialKind::TitaniumTi6Al4V => 0.34,
            MaterialKind::BrassCuZn39Pb3 => 0.34,
            MaterialKind::PomDelrin => 0.35,
            MaterialKind::CarbonFiberCFRP => 0.30,
            MaterialKind::Inconel718 => 0.29,
            MaterialKind::MagnesiumAZ91D => 0.35,
            MaterialKind::CarbonCeramicCCMR => 0.20,
            MaterialKind::RubberMotorsport => 0.48,
        }
    }

    /// Yield strength Rp0.2 in MPa.
    pub fn yield_strength_mpa(self) -> f64 {
        match self {
            MaterialKind::AlloySteel42CrMo4 => 650.0,
            MaterialKind::Aluminum6061 => 276.0,
            MaterialKind::Stainless304 => 215.0,
            MaterialKind::TitaniumTi6Al4V => 880.0,
            MaterialKind::BrassCuZn39Pb3 => 250.0,
            MaterialKind::PomDelrin => 68.0,
            MaterialKind::CarbonFiberCFRP => 600.0,
            MaterialKind::Inconel718 => 1_035.0,
            MaterialKind::MagnesiumAZ91D => 160.0,
            MaterialKind::CarbonCeramicCCMR => 350.0,
            MaterialKind::RubberMotorsport => 25.0,
        }
    }

    /// Isotropic linear coefficient of thermal expansion α in 1/K (mm / (mm * K)).
    pub fn thermal_expansion_per_k(self) -> f64 {
        match self {
            MaterialKind::AlloySteel42CrMo4 => 11.5e-6,
            MaterialKind::Aluminum6061 => 23.6e-6,
            MaterialKind::Stainless304 => 17.3e-6,
            MaterialKind::TitaniumTi6Al4V => 8.6e-6,
            MaterialKind::BrassCuZn39Pb3 => 20.5e-6,
            MaterialKind::PomDelrin => 110.0e-6,
            MaterialKind::CarbonFiberCFRP => 2.0e-6,
            MaterialKind::Inconel718 => 13.0e-6,
            MaterialKind::MagnesiumAZ91D => 26.0e-6,
            MaterialKind::CarbonCeramicCCMR => 2.5e-6,
            MaterialKind::RubberMotorsport => 150.0e-6,
        }
    }

    /// Isotropic thermal conductivity k in W / (m * K).
    pub fn thermal_conductivity_w_mk(self) -> f64 {
        match self {
            MaterialKind::AlloySteel42CrMo4 => 42.0,
            MaterialKind::Aluminum6061 => 167.0,
            MaterialKind::Stainless304 => 16.2,
            MaterialKind::TitaniumTi6Al4V => 6.7,
            MaterialKind::BrassCuZn39Pb3 => 120.0,
            MaterialKind::PomDelrin => 0.31,
            MaterialKind::CarbonFiberCFRP => 7.0,
            MaterialKind::Inconel718 => 11.4,
            MaterialKind::MagnesiumAZ91D => 72.0,
            MaterialKind::CarbonCeramicCCMR => 40.0,
            MaterialKind::RubberMotorsport => 0.18,
        }
    }
}

#[cfg(test)]
mod lib_tests;
