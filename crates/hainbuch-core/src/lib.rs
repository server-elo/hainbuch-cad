//! Parametric feature tree, rollback bar, material library, undo/redo, and .hcad persistence.

pub mod assembly;
pub mod cache;
pub mod cam;
pub mod cam_advanced;
pub mod dag;
pub mod design_table;
pub mod diff;
pub mod drawing;
pub mod feature_meta;
pub mod featureworks;
pub mod fem;
pub mod fem_direct;
pub mod iso286;
pub mod library;
pub mod live_sync;
pub mod params;
pub mod project;
pub mod sheet_metal;
pub mod surfacing;
pub mod threads;
pub mod tnp;
pub mod toolbox;

pub use dag::DependencyGraph;
pub use design_table::{
    export_configurations_csv, import_configurations_csv, DesignTableImportReport,
};
pub use featureworks::{
    recognize_brep_features, FeatureWorksReport, RecognizedChamfer, RecognizedFillet,
    RecognizedHole, RecognizedPocket,
};
pub use library::{builtin_library, insert_library_item, DesignLibraryItem};
pub use params::{
    eval_expression, resolve_parameters, GlobalParameter, ParamError, ParameterBinding,
};
pub use sheet_metal::{FlatPattern2D, SheetMetalParams, SheetMetalPart};
pub use threads::{
    lookup_thread_spec, recognize_threads_from_mesh, DetectedKnurl, DetectedThread, IsoThreadSpec,
    KnurlPattern, ThreadDetectionSource, DIN82_PITCHES_MM, ISO_THREAD_SPECS,
};
pub use toolbox::{
    generate_toolbox_part_document, generate_toolbox_solid, list_toolbox_catalog,
    ToolboxCatalogEntry, ToolboxSpec,
};

use hainbuch_kernel::{
    BrepSolid, EdgeInfo, FaceInfo, KernelError, MassProperties, PlaneFrame, RenderMesh,
};
pub use hainbuch_kernel::{
    CurveKind, DeepHealReport, GeometryAuditReport, KernelErrorCode, ProjectedCurve2D, SurfaceKind,
};
use hainbuch_sketch::{
    evaluate_spline_2d, sample_ellipse_points, ClosedProfile2D, Sketch2D, SolveReport, SolveStatus,
    WireSegment2D,
};
pub use hainbuch_sketch::{Sketch3D, Sketch3DEntity};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::path::{Path, PathBuf};
use std::time::Instant;
use thiserror::Error;

pub type FeatureId = u32;
pub const CURRENT_SCHEMA_VERSION: u32 = 2;

fn legacy_schema_version() -> u32 {
    1
}

fn default_true() -> bool {
    true
}

fn default_countersink_angle() -> f64 {
    90.0
}

fn default_text_spacing() -> f64 {
    1.5
}

fn default_std_plane_visibility() -> [bool; 6] {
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

    pub fn default_visible(self) -> bool {
        matches!(self, BasePlane::Front | BasePlane::Top | BasePlane::Right)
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

    pub fn resolve_preview(
        &self,
        resolved_planes: &[ResolvedRefPlane],
        solid: Option<&BrepSolid>,
    ) -> Option<PlaneFrame> {
        self.resolve_preview_with_mesh(resolved_planes, solid, None)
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
            "6061" | "alu" | "aluminum" | "aluminum6061" => Some(MaterialKind::Aluminum6061),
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
}

/// Persistent geometric/topological signature for an edge so targeted Fillets & Chamfers
/// survive upstream parametric sketch/depth edits even when OCCT renumbers raw edge indices.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct EdgeSignature {
    pub midpoint: [f32; 3],
    pub length_mm: f64,
    pub is_circular: bool,
    pub radius_mm: f64,
    #[serde(default)]
    pub curve_type: Option<CurveKind>,
    #[serde(default)]
    pub tangent: Option<[f32; 3]>,
    #[serde(default)]
    pub bbox_min: Option<[f32; 3]>,
    #[serde(default)]
    pub bbox_max: Option<[f32; 3]>,
    #[serde(default)]
    pub adjacent_normals: Vec<[f32; 3]>,
    #[serde(default)]
    pub adjacent_surface_types: Vec<SurfaceKind>,
}

impl From<&EdgeInfo> for EdgeSignature {
    fn from(e: &EdgeInfo) -> Self {
        Self {
            midpoint: e.midpoint,
            length_mm: e.length_mm,
            is_circular: e.is_circular,
            radius_mm: e.radius_mm,
            curve_type: Some(e.curve_type),
            tangent: Some(e.tangent),
            bbox_min: Some(e.bbox_min),
            bbox_max: Some(e.bbox_max),
            adjacent_normals: e.adjacent_normals.clone(),
            adjacent_surface_types: e.adjacent_surface_types.clone(),
        }
    }
}

/// Persistent geometric/topological signature for a face so targeted Shell openings
/// survive upstream edits.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct FaceSignature {
    pub centroid: [f32; 3],
    pub normal: [f32; 3],
    pub is_planar: bool,
    pub is_cylindrical: bool,
    pub radius_mm: f64,
    #[serde(default)]
    pub surface_type: Option<SurfaceKind>,
    #[serde(default)]
    pub bbox_min: Option<[f32; 3]>,
    #[serde(default)]
    pub bbox_max: Option<[f32; 3]>,
    #[serde(default)]
    pub area_mm2: Option<f64>,
    #[serde(default)]
    pub is_internal: Option<bool>,
    #[serde(default)]
    pub adjacency_hash: u64,
}

impl From<&FaceInfo> for FaceSignature {
    fn from(f: &FaceInfo) -> Self {
        Self {
            centroid: f.centroid,
            normal: f.normal,
            is_planar: f.is_planar,
            is_cylindrical: f.is_cylindrical,
            radius_mm: f.radius_mm,
            surface_type: Some(f.surface_type),
            bbox_min: Some(f.bbox_min),
            bbox_max: Some(f.bbox_max),
            area_mm2: Some(f.area_mm2),
            is_internal: Some(f.is_internal),
            adjacency_hash: f.adjacency_hash,
        }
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
            FeatureKind::SheetBaseFlange { .. } => "Blech-Basisflansch",
            FeatureKind::SheetEdgeFlange { .. } => "Blech-Kantenlasche",
            FeatureKind::SheetUnfold { .. } => "Blech Abwickeln/Falten",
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
    #[serde(default)]
    next_id: FeatureId,
}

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

const CACHE_FORMAT: u64 = 2;
const MAX_CACHE_ENTRIES: usize = 512;

struct CacheEntry {
    chain_hash: u64,
    state: EvalState,
}

#[derive(Default)]
pub struct RebuildCache {
    entries: Vec<CacheEntry>,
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

struct EvalState {
    sketches: HashMap<FeatureId, (PlaneFrame, Vec<ClosedProfile2D>)>,
    failed_sketches: HashSet<FeatureId>,
    sketches_3d: HashMap<FeatureId, Sketch3D>,
    failed_sketches_3d: HashSet<FeatureId>,
    sketch_reports: HashMap<FeatureId, SolveReport>,
    ref_planes: HashMap<FeatureId, PlaneFrame>,
    failed_ref_planes: HashSet<FeatureId>,
    resolved_user_planes: Vec<ResolvedRefPlane>,
    ref_axes: HashMap<FeatureId, ([f64; 3], [f64; 3])>,
    ref_geometry: Vec<RefGeometry>,
    current_solid: Option<BrepSolid>,
    cached_mesh: Option<RenderMesh>,
    explicit_threads: Vec<DetectedThread>,
    detected_knurls: Vec<DetectedKnurl>,
    last_heal_report: Option<DeepHealReport>,
    diagnostics: Vec<FeatureDiagnostic>,
    last_evaluated_id: Option<FeatureId>,
    solid_generation: u64,
    last_face_count: usize,
    last_edge_count: usize,
    tnp_registry: crate::tnp::TnpRegistry,
    tnp_face_refs: HashMap<FeatureId, Vec<crate::tnp::TnpFaceKey>>,
    tnp_edge_refs: HashMap<FeatureId, Vec<crate::tnp::TnpEdgeKey>>,
    active_sheet_metal: Option<crate::sheet_metal::SheetMetalPart>,
}

impl EvalState {
    fn new(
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
            tnp_face_refs,
            tnp_edge_refs,
            active_sheet_metal: None,
        }
    }

    /// Propagates the live OCCT `BRepTools_History` TNP registry after a feature updates `current_solid`.
    fn advance_tnp_after_feature(&mut self, feat_id: FeatureId, prev_had_solid: bool) {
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

    /// Resolves face references for `feat_id` via OCCT `BRepTools_History` TNP keys FIRST,
    /// falling back to geometric `FaceSignature` only when no TNP keys are bound.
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
                if !ids.is_empty() && missing.is_empty() {
                    return Resolution {
                        ids,
                        uncertain: Vec::new(),
                        ambiguous: Vec::new(),
                        missing: Vec::new(),
                    };
                }
            }
        }
        let mesh = self.get_or_build_resolve_mesh().unwrap();
        resolve_faces(mesh, raw_ids, sigs)
    }

    /// Resolves edge references for `feat_id` via OCCT `BRepTools_History` TNP keys FIRST,
    /// falling back to geometric `EdgeSignature` only when no TNP keys are bound.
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
                if !ids.is_empty() && missing.is_empty() {
                    return Resolution {
                        ids,
                        uncertain: Vec::new(),
                        ambiguous: Vec::new(),
                        missing: Vec::new(),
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

    fn take_solid(&mut self) -> Option<BrepSolid> {
        self.cached_mesh = None;
        self.solid_generation = self.solid_generation.wrapping_add(1);
        self.current_solid.take()
    }

    fn refresh_topology_counts(&mut self) {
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

    fn try_clone(&self) -> Result<Self, KernelError> {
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
        DependencyGraph::build(&self.features)
    }

    pub fn move_feature_checked(&mut self, id: FeatureId, target_idx: usize) -> Result<(), String> {
        DependencyGraph::can_move(&self.features, id, target_idx)?;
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
        if let Err(deps) = DependencyGraph::can_delete(&self.features, id) {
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
            let cascade = DependencyGraph::suppression_cascade(&self.features, id);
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
            let is_topo_ref = DependencyGraph::has_topological_body_ref(&target_kind);
            for &pid in dag.parents_of(id) {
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
        if let Some(p) = self.parameters.iter_mut().find(|p| p.name == name) {
            p.expr = expr.into();
            p.unit = unit.into();
            p.comment = comment.into();
        } else {
            self.parameters
                .push(GlobalParameter::with_comment(name, expr, unit, comment));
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
        if DependencyGraph::can_move(&self.features, id, target).is_err() {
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
            let cascade = DependencyGraph::suppression_cascade(&self.features, sid);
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

    fn repair_ids(&mut self) -> Result<(), CoreError> {
        let mut seen = HashSet::new();
        let mut max_id = 0u32;
        for f in &self.features {
            if f.id == 0 {
                return Err(CoreError::InvalidDocument(
                    "Ungültige Feature-ID #0 (reserviert für globale Parameter)".to_string(),
                ));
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
            self.next_id = max_id + 1;
        }
        if let Some(rc) = self.rollback_count {
            self.rollback_count = Some(rc.min(self.features.len()));
        }
        self.schema_version = CURRENT_SCHEMA_VERSION;
        Ok(())
    }

    /// Evaluates the feature tree sequentially through OpenCASCADE up to the rollback bar.
    pub fn rebuild(&self, linear_deflection: f64) -> RebuildOutput {
        self.rebuild_impl(None, linear_deflection)
    }

    /// Evaluates the feature tree incrementally using a prefix `RebuildCache`.
    pub fn rebuild_incremental(
        &self,
        cache: &mut RebuildCache,
        linear_deflection: f64,
    ) -> RebuildOutput {
        self.rebuild_impl(Some(cache), linear_deflection)
    }

    fn rebuild_impl(
        &self,
        cache: Option<&mut RebuildCache>,
        linear_deflection: f64,
    ) -> RebuildOutput {
        let t0 = Instant::now();
        let dag = DependencyGraph::build(&self.features);
        let (resolved_parameters, param_errors) = resolve_parameters(&self.parameters);
        let mut pre_diagnostics = Vec::new();
        for (pname, perr) in param_errors {
            pre_diagnostics.push(FeatureDiagnostic::error(
                0,
                DiagCode::InvalidParameter,
                format!("Parameter '{pname}': {perr}"),
            ));
        }

        // Apply live parameter bindings onto evaluation features so cache hashes reflect resolved values.
        let eval_features: Vec<FeatureNode> = if self.parameter_bindings.is_empty() {
            self.features.clone()
        } else {
            let mut cloned = self.features.clone();
            for b in &self.parameter_bindings {
                match eval_expression(&b.expr, &resolved_parameters) {
                    Ok(val) => {
                        if let Some(node) = cloned.iter_mut().find(|f| f.id == b.feature_id) {
                            if !apply_feature_field(&mut node.kind, &b.field, val) {
                                pre_diagnostics.push(FeatureDiagnostic::warning(
                                    b.feature_id,
                                    DiagCode::InvalidParameter,
                                    format!(
                                        "Parameterbindung ignoriert: Feld '{}' existiert nicht auf '{}'",
                                        b.field, node.name
                                    ),
                                ));
                            }
                        } else {
                            pre_diagnostics.push(FeatureDiagnostic::warning(
                                b.feature_id,
                                DiagCode::MissingReference,
                                format!(
                                    "Parameterbindung ignoriert: Ziel-Feature #{} existiert nicht",
                                    b.feature_id
                                ),
                            ));
                        }
                    }
                    Err(e) => {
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

        let limit = self
            .rollback_count
            .unwrap_or(eval_features.len())
            .min(eval_features.len());

        let (mut state, feature_timings, reused_features, evaluated_features) = if let Some(c) =
            cache
        {
            let mut chain_hashes: Vec<Option<u64>> = Vec::with_capacity(eval_features.len());
            let mut prev_hash: Option<u64> = Some(CACHE_FORMAT);
            for feat in &eval_features {
                let h = prev_hash.and_then(|ph| compute_feature_chain_hash(ph, feat));
                chain_hashes.push(h);
                prev_hash = h;
            }

            let mut k = 0usize;
            while k < c.entries.len()
                && k < chain_hashes.len()
                && chain_hashes[k] == Some(c.entries[k].chain_hash)
            {
                k += 1;
            }
            c.entries.truncate(k);

            let mut start = k.min(limit);
            let mut st = if start > 0 {
                match c.entries[start - 1].state.try_clone() {
                    Ok(mut cloned) => {
                        cloned.tnp_face_refs = self.tnp_face_refs.clone();
                        cloned.tnp_edge_refs = self.tnp_edge_refs.clone();
                        cloned
                    }
                    Err(_) => {
                        c.clear();
                        start = 0;
                        EvalState::new(self.tnp_face_refs.clone(), self.tnp_edge_refs.clone())
                    }
                }
            } else {
                EvalState::new(self.tnp_face_refs.clone(), self.tnp_edge_refs.clone())
            };

            let mut timings = Vec::with_capacity(limit);
            for i in 0..start {
                let feat = &eval_features[i];
                let entry_state = &c.entries[i].state;
                timings.push(FeatureTiming {
                    feature_id: feat.id,
                    name: feat.name.clone(),
                    icon: feat.icon().to_string(),
                    elapsed_ms: 0.0,
                    from_cache: true,
                    face_count: entry_state.last_face_count,
                    edge_count: entry_state.last_edge_count,
                });
            }

            let mut snapshot_ok = true;
            for i in start..limit {
                let feat = &eval_features[i];
                let prev_gen = st.solid_generation;
                let prev_had_solid = st.current_solid.is_some();
                let ft0 = Instant::now();
                st.apply_feature(feat);
                let felapsed = ft0.elapsed().as_secs_f64() * 1000.0;
                if st.solid_generation != prev_gen {
                    st.advance_tnp_after_feature(feat.id, prev_had_solid);
                    st.refresh_topology_counts();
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
                if let Some(ch) = chain_hashes[i] {
                    if snapshot_ok && i == c.entries.len() && c.entries.len() < MAX_CACHE_ENTRIES {
                        match st.try_clone() {
                            Ok(cloned) => c.entries.push(CacheEntry {
                                chain_hash: ch,
                                state: cloned,
                            }),
                            Err(_) => {
                                c.clear();
                                snapshot_ok = false;
                            }
                        }
                    }
                } else {
                    snapshot_ok = false;
                }
            }
            (st, timings, start, limit.saturating_sub(start))
        } else {
            let mut st = EvalState::new(self.tnp_face_refs.clone(), self.tnp_edge_refs.clone());
            let mut timings = Vec::with_capacity(limit);
            for feat in &eval_features[..limit] {
                let prev_gen = st.solid_generation;
                let prev_had_solid = st.current_solid.is_some();
                let ft0 = Instant::now();
                st.apply_feature(feat);
                let felapsed = ft0.elapsed().as_secs_f64() * 1000.0;
                if st.solid_generation != prev_gen {
                    st.advance_tnp_after_feature(feat.id, prev_had_solid);
                    st.refresh_topology_counts();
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
            (st, timings, 0, limit)
        };

        if !pre_diagnostics.is_empty() {
            pre_diagnostics.extend(state.diagnostics);
            state.diagnostics = pre_diagnostics;
        }

        let (mesh, mass_props, geometry_audit) = if let Some(ref solid) = state.current_solid {
            (
                solid.tessellate(linear_deflection, 0.25),
                solid.mass_properties(),
                Some(solid.validate_geometry_report()),
            )
        } else {
            (RenderMesh::default(), MassProperties::default(), None)
        };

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
            last_heal_report: state.last_heal_report,
            tnp_registry: state.tnp_registry,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
            reused_features,
            evaluated_features,
        }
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
    let mut map = HashMap::new();
    map.insert(field.to_string(), val);
    sketch.apply_named_dimensions(&map) > 0
}

fn apply_feature_field(kind: &mut FeatureKind, field: &str, val: f64) -> bool {
    match (kind, field) {
        (FeatureKind::ExtrudeBoss { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::ExtrudeCut { depth_mm, .. }, "depth_mm") => *depth_mm = val,
        (FeatureKind::Fillet { radius_mm, .. }, "radius_mm") => *radius_mm = val,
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

fn compute_feature_chain_hash(prev_hash: u64, feat: &FeatureNode) -> Option<u64> {
    use std::hash::{Hash, Hasher};
    let bytes = serde_json::to_vec(&(feat.id, feat.suppressed, &feat.kind)).ok()?;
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
fn valid_coord(v: f64) -> bool {
    v.is_finite() && v.abs() <= MAX_CAD_DIM_MM
}

impl EvalState {
    fn apply_feature(&mut self, feat: &FeatureNode) {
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
                        for tool in tools {
                            match acc.cut(&tool) {
                                Ok(cut_res) => acc = cut_res,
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
                    match BrepSolid::extrude_circle(frame, [*x_mm, *y_mm], r, d, *through_all) {
                        Ok(hole) => match acc.cut(&hole) {
                            Ok(res) => acc = res,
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
                                Ok(res) => acc = res,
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
                                    Ok(res) => acc = res,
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
                                Ok(res) => acc = res,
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

                    self.set_solid(Some(acc));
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
                    for i in 0..n {
                        let ang = (start_angle_deg + (i as f64) * 360.0 / (n as f64)).to_radians();
                        let cx = bcr * ang.cos();
                        let cy = bcr * ang.sin();
                        match BrepSolid::extrude_circle(frame, [cx, cy], hr, d, *through_all) {
                            Ok(hole) => match acc.cut(&hole) {
                                Ok(res) => acc = res,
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
                            self.set_solid(Some(base));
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
                            self.set_solid(Some(base));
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
                            self.set_solid(Some(base));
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
                                self.set_solid(Some(base));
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
                            let res = {
                                let mesh = self.get_or_build_resolve_mesh().unwrap();
                                resolve_faces(
                                    mesh,
                                    &[*face_id],
                                    std::slice::from_ref(face_signature),
                                )
                            };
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
                            let (r1, r2) = {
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
                            let res = {
                                let mesh = self.get_or_build_resolve_mesh().unwrap();
                                resolve_faces(
                                    mesh,
                                    &[*face_id],
                                    std::slice::from_ref(face_signature),
                                )
                            };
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
                                        self.set_solid(Some(base));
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
                                    Ok(res) => acc = res,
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
                                                Ok(cut_res) => acc = cut_res,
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
                            self.set_solid(Some(acc));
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
                                    Ok(res) => acc = res,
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
                            self.set_solid(Some(acc));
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

struct Resolution {
    ids: Vec<u32>,
    ambiguous: Vec<usize>,
    missing: Vec<usize>,
    uncertain: Vec<(usize, f64)>,
}

fn vec3_dot(a: [f32; 3], b: [f32; 3]) -> f64 {
    (a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) as f64
}

fn vec3_norm(a: [f32; 3]) -> f64 {
    vec3_dot(a, a).sqrt()
}

fn vec3_dist(a: [f32; 3], b: [f32; 3]) -> f64 {
    let dx = (a[0] - b[0]) as f64;
    let dy = (a[1] - b[1]) as f64;
    let dz = (a[2] - b[2]) as f64;
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn vec3_l1(a: [f32; 3], b: [f32; 3]) -> f64 {
    ((a[0] - b[0]).abs() + (a[1] - b[1]).abs() + (a[2] - b[2]).abs()) as f64
}

fn mesh_characteristic_diagonal(mesh: &RenderMesh) -> f64 {
    let mut min_p = [f64::INFINITY; 3];
    let mut max_p = [f64::NEG_INFINITY; 3];
    for f in &mesh.faces {
        for k in 0..3 {
            min_p[k] = min_p[k].min(f.bbox_min[k] as f64);
            max_p[k] = max_p[k].max(f.bbox_max[k] as f64);
        }
    }
    if !min_p[0].is_finite() {
        for e in &mesh.edges {
            for k in 0..3 {
                min_p[k] = min_p[k].min(e.bbox_min[k] as f64);
                max_p[k] = max_p[k].max(e.bbox_max[k] as f64);
            }
        }
    }
    if min_p[0].is_finite() && max_p[0].is_finite() {
        let dx = (max_p[0] - min_p[0]).max(0.0);
        let dy = (max_p[1] - min_p[1]).max(0.0);
        let dz = (max_p[2] - min_p[2]).max(0.0);
        (dx * dx + dy * dy + dz * dz).sqrt().max(50.0)
    } else {
        100.0
    }
}

fn surface_kind_mismatch_count(a: &[SurfaceKind], b: &[SurfaceKind]) -> usize {
    let mut rem: Vec<SurfaceKind> = b.to_vec();
    let mut mismatches = 0usize;
    for kind in a {
        if let Some(pos) = rem.iter().position(|k| k == kind) {
            rem.swap_remove(pos);
        } else {
            mismatches += 1;
        }
    }
    mismatches + rem.len()
}

fn resolve_edges(mesh: &RenderMesh, raw_ids: &[u32], sigs: &[EdgeSignature]) -> Resolution {
    if sigs.is_empty() {
        return Resolution {
            ids: raw_ids.to_vec(),
            ambiguous: Vec::new(),
            missing: Vec::new(),
            uncertain: Vec::new(),
        };
    }
    let max_score = (mesh_characteristic_diagonal(mesh) * 0.5).clamp(60.0, 250.0);
    let mut ids = Vec::with_capacity(sigs.len());
    let mut ambiguous = Vec::new();
    let mut missing = Vec::new();
    let mut uncertain = Vec::new();

    for (idx, sig) in sigs.iter().enumerate() {
        let mut best_id: Option<u32> = None;
        let mut best_score = f64::MAX;
        let mut second_score = f64::MAX;

        for e in &mesh.edges {
            if let Some(ct) = sig.curve_type {
                if e.curve_type != ct {
                    continue;
                }
            } else if e.is_circular != sig.is_circular {
                continue;
            }

            let mut score = vec3_dist(e.midpoint, sig.midpoint)
                + 0.1 * (e.length_mm - sig.length_mm).abs()
                + 0.5 * (e.radius_mm - sig.radius_mm).abs();

            if let Some(st) = sig.tangent {
                let n1 = vec3_norm(st);
                let n2 = vec3_norm(e.tangent);
                if n1 > 1e-6 && n2 > 1e-6 {
                    let dot = (vec3_dot(st, e.tangent) / (n1 * n2)).abs().min(1.0);
                    score += 15.0 * (1.0 - dot);
                }
            }

            if let (Some(bmin), Some(bmax)) = (sig.bbox_min, sig.bbox_max) {
                score += 0.1 * (vec3_l1(e.bbox_min, bmin) + vec3_l1(e.bbox_max, bmax));
            }

            if !sig.adjacent_normals.is_empty() && !e.adjacent_normals.is_empty() {
                let adj_sum: f64 = sig
                    .adjacent_normals
                    .iter()
                    .map(|sn| {
                        let max_match = e
                            .adjacent_normals
                            .iter()
                            .map(|en| vec3_dot(*sn, *en).abs().min(1.0))
                            .fold(0.0_f64, f64::max);
                        1.0 - max_match
                    })
                    .sum();
                score += 8.0 * (adj_sum / sig.adjacent_normals.len() as f64);
            }

            if !sig.adjacent_surface_types.is_empty() && !e.adjacent_surface_types.is_empty() {
                let mm = surface_kind_mismatch_count(
                    &sig.adjacent_surface_types,
                    &e.adjacent_surface_types,
                );
                score += 12.0 * (mm as f64);
            }

            if score < best_score {
                if best_id != Some(e.id) {
                    second_score = best_score;
                }
                best_score = score;
                best_id = Some(e.id);
            } else if best_id != Some(e.id) && score < second_score {
                second_score = score;
            }
        }

        match best_id {
            None => missing.push(idx),
            Some(id) if best_score > max_score => {
                let _ = id;
                missing.push(idx);
            }
            Some(id) => {
                if (second_score < f64::MAX
                    && (second_score - best_score) < 1e-3 + 0.01 * best_score)
                    || ids.contains(&id)
                {
                    ambiguous.push(idx);
                } else {
                    if best_score > 10.0 {
                        uncertain.push((idx, best_score));
                    }
                    ids.push(id);
                }
            }
        }
    }

    Resolution {
        ids,
        ambiguous,
        missing,
        uncertain,
    }
}

fn resolve_faces(mesh: &RenderMesh, raw_ids: &[u32], sigs: &[FaceSignature]) -> Resolution {
    if sigs.is_empty() {
        return Resolution {
            ids: raw_ids.to_vec(),
            ambiguous: Vec::new(),
            missing: Vec::new(),
            uncertain: Vec::new(),
        };
    }
    let max_score = (mesh_characteristic_diagonal(mesh) * 0.5).clamp(60.0, 250.0);
    let mut ids = Vec::with_capacity(sigs.len());
    let mut ambiguous = Vec::new();
    let mut missing = Vec::new();
    let mut uncertain = Vec::new();

    for (idx, sig) in sigs.iter().enumerate() {
        let mut best_id: Option<u32> = None;
        let mut best_score = f64::MAX;
        let mut second_score = f64::MAX;
        let is_planar_sig = sig
            .surface_type
            .map(|st| st == SurfaceKind::Plane)
            .unwrap_or(sig.is_planar);

        for f in &mesh.faces {
            if let Some(st) = sig.surface_type {
                if f.surface_type != st {
                    continue;
                }
            } else if f.is_planar != sig.is_planar {
                continue;
            }
            if let Some(want_internal) = sig.is_internal {
                if (sig.is_cylindrical || f.is_cylindrical) && f.is_internal != want_internal {
                    continue;
                }
            }

            let ndot = vec3_dot(f.normal, sig.normal);
            if is_planar_sig && ndot < 0.90 {
                continue;
            }
            let d = if is_planar_sig {
                ndot.min(1.0)
            } else {
                ndot.abs().min(1.0)
            };
            let mut score = vec3_dist(f.centroid, sig.centroid)
                + 100.0 * (1.0 - d).max(0.0)
                + 0.5 * (f.radius_mm - sig.radius_mm).abs();

            if let Some(want_internal) = sig.is_internal {
                if f.is_internal != want_internal {
                    score += 40.0;
                }
            }
            if let Some(area) = sig.area_mm2 {
                score += 0.05 * (f.area_mm2 - area).abs().sqrt();
            }
            if let (Some(bmin), Some(bmax)) = (sig.bbox_min, sig.bbox_max) {
                score += 0.1 * (vec3_l1(f.bbox_min, bmin) + vec3_l1(f.bbox_max, bmax));
            }
            if sig.adjacency_hash != 0 && f.adjacency_hash == sig.adjacency_hash {
                // Deterministic tie-break score bonus for exact topological neighborhood match.
                score -= 2.0;
            }

            if score < best_score {
                if best_id != Some(f.id) {
                    second_score = best_score;
                }
                best_score = score;
                best_id = Some(f.id);
            } else if best_id != Some(f.id) && score < second_score {
                second_score = score;
            }
        }

        match best_id {
            None => missing.push(idx),
            Some(id) if best_score > max_score => {
                let _ = id;
                missing.push(idx);
            }
            Some(id) => {
                if (second_score < f64::MAX
                    && (second_score - best_score) < 1e-3 + 0.01 * best_score.max(0.0))
                    || ids.contains(&id)
                {
                    ambiguous.push(idx);
                } else {
                    if best_score > 10.0 {
                        uncertain.push((idx, best_score));
                    }
                    ids.push(id);
                }
            }
        }
    }

    Resolution {
        ids,
        ambiguous,
        missing,
        uncertain,
    }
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

#[derive(Debug, Default)]
pub struct UndoHistory {
    undo_stack: Vec<PartDocument>,
    redo_stack: Vec<PartDocument>,
}

impl UndoHistory {
    pub fn push(&mut self, snapshot: PartDocument) {
        self.undo_stack.push(snapshot);
        if self.undo_stack.len() > 50 {
            self.undo_stack.remove(0);
        }
        self.redo_stack.clear();
    }

    pub fn undo(&mut self, current: PartDocument) -> Option<PartDocument> {
        let prev = self.undo_stack.pop()?;
        self.redo_stack.push(current);
        Some(prev)
    }

    pub fn redo(&mut self, current: PartDocument) -> Option<PartDocument> {
        let next = self.redo_stack.pop()?;
        self.undo_stack.push(current);
        Some(next)
    }

    pub fn can_undo(&self) -> bool {
        !self.undo_stack.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.redo_stack.is_empty()
    }
}

/// Extends an open 3D sweep cutter spine cleanly by `ext_mm` at both ends along its
/// start/end tangents so coplanar boolean entry/exit faces never leave thin membrane slivers.
fn extend_sweep_cutter_spine(spine_points: &[[f64; 3]], ext_mm: f64) -> Vec<[f64; 3]> {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_hainbuch_flange_rebuilds_cleanly() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.15);
        assert!(
            out.diagnostics.is_empty(),
            "unexpected diagnostics: {:?}",
            out.diagnostics
        );
        assert!(out.solid.is_some());
        assert!(out.mass_props.volume_mm3 > 100_000.0);
        assert!(out.mass_grams > 1000.0); // > 1 kg of alloy steel
        assert!(!out.mesh.indices.is_empty());
        assert!(!out.mesh.edge_positions.is_empty());
    }

    #[test]
    fn analytical_slot_and_topological_edge_naming_survive_edit() {
        let mut doc = PartDocument::empty("SlotPlate");
        let mut sk_plate = Sketch2D::new();
        sk_plate.add_rectangle(0.0, 0.0, 100.0, 60.0, false);
        let s1 = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_plate,
            },
        );
        doc.push_feature(
            "Austragen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );

        let mut sk_slot = Sketch2D::new();
        sk_slot.add_slot(-20.0, 0.0, 20.0, 0.0, 14.0, false);
        let s2 = doc.push_feature(
            "Skizze2 (Langloch)",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_slot,
            },
        );
        doc.push_feature(
            "Schnitt1 (Langloch)",
            FeatureKind::ExtrudeCut {
                sketch_id: s2,
                depth_mm: 20.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );

        let pre = doc.rebuild(0.2);
        assert!(pre.diagnostics.is_empty(), "{:?}", pre.diagnostics);
        // Grab a circular arc edge of the slot via semantic signature
        let slot_edge = pre
            .mesh
            .edges
            .iter()
            .find(|e| e.is_circular && (e.radius_mm - 7.0).abs() < 0.2)
            .expect("analytical cylindrical slot edge R=7mm");
        let sig = EdgeSignature::from(slot_edge);

        doc.push_feature(
            "Verrundung1",
            FeatureKind::Fillet {
                edge_ids: vec![slot_edge.id],
                edge_signatures: vec![sig],
                radius_mm: 1.5,
            },
        );

        let out1 = doc.rebuild(0.2);
        assert!(out1.diagnostics.is_empty(), "{:?}", out1.diagnostics);

        // Edit plate width upstream (100 -> 120 mm) and verify targeted fillet still resolves cleanly!
        if let FeatureKind::Sketch { sketch, .. } = &mut doc.features[0].kind {
            if let hainbuch_sketch::SketchEntity::Rectangle { width, .. } = &mut sketch.entities[0]
            {
                *width = 120.0;
            }
        }
        let out2 = doc.rebuild(0.2);
        assert!(out2.diagnostics.is_empty(), "{:?}", out2.diagnostics);
        assert!(out2.mass_props.volume_mm3 > out1.mass_props.volume_mm3);
    }

    #[test]
    fn m3_draft_sweep_rib_and_patterns_build_cleanly() {
        let mut doc = PartDocument::empty("M3_Casting_Manifold");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 90.0, 60.0, false);
        let s1 = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Austragen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "Formschräge1 (5°)",
            FeatureKind::Draft {
                neutral_plane: PlaneRef::new(BasePlane::Top, 0.0),
                angle_deg: 5.0,
            },
        );
        doc.push_feature(
            "Rippe1",
            FeatureKind::Rib {
                plane: PlaneRef::new(BasePlane::Top, 30.0),
                x1_mm: -30.0,
                y1_mm: 0.0,
                x2_mm: 30.0,
                y2_mm: 0.0,
                thickness_mm: 8.0,
                height_mm: 14.0,
            },
        );
        doc.push_feature(
            "Kühlkanal1 (3D Sweep)",
            FeatureKind::SweepPipe {
                spine_points: vec![[-55.0, 14.0, 0.0], [0.0, 14.0, 12.0], [55.0, 14.0, 0.0]],
                spine_sketch_3d_id: None,
                outer_dia_mm: 10.0,
                wall_mm: 0.0,
                cut: true,
            },
        );

        let out = doc.rebuild(0.25);
        assert!(out.diagnostics.is_empty(), "{:?}", out.diagnostics);
        assert!(out.solid.is_some());
        assert!(out.mass_props.volume_mm3 > 100_000.0);

        // Also test Linear Pattern on a small block
        let mut pat_doc = PartDocument::empty("PatternTest");
        let mut psk = Sketch2D::new();
        psk.add_rectangle(0.0, 0.0, 15.0, 15.0, false);
        let ps = pat_doc.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: psk,
            },
        );
        pat_doc.push_feature(
            "Boss",
            FeatureKind::ExtrudeBoss {
                sketch_id: ps,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        pat_doc.push_feature(
            "Muster",
            FeatureKind::LinearPattern {
                count_x: 3,
                spacing_x_mm: 25.0,
                count_z: 2,
                spacing_z_mm: 25.0,
            },
        );
        let pat_out = pat_doc.rebuild(0.3);
        assert!(
            !pat_out.has_errors(),
            "unexpected errors: {:?}",
            pat_out.diagnostics
        );
        assert_eq!(
            pat_out
                .diagnostics
                .iter()
                .filter(|d| d.code == DiagCode::MultipleSolids && d.severity == Severity::Warning)
                .count(),
            1
        );
        // 6 blocks * 15*15*10 = 13,500 mm³
        assert!((pat_out.mass_props.volume_mm3 - 13_500.0).abs() < 20.0);
    }

    #[test]
    fn inconsistent_sketch_blocks_dependent_extrude() {
        let mut doc = PartDocument::empty("BrokenSketch");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 20.0, false);
        let p1 = sk.add_point(0.0, 0.0, true);
        let p2 = sk.add_point(10.0, 0.0, false);
        sk.add_constraint(hainbuch_sketch::SketchConstraint::Distance {
            id: 0,
            a: p1,
            b: p2,
            value: 50.0,
        });
        sk.add_constraint(hainbuch_sketch::SketchConstraint::HorizontalDistance {
            id: 0,
            a: p1,
            b: p2,
            value: 80.0,
        });
        sk.add_constraint(hainbuch_sketch::SketchConstraint::VerticalDistance {
            id: 0,
            a: p1,
            b: p2,
            value: 0.0,
        });
        let sid = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Austragen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out = doc.rebuild(0.2);
        assert!(out.solid.is_none());
        assert!(out
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == DiagCode::SketchInconsistent));
        assert!(out
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == DiagCode::MissingReference));
    }

    #[test]
    fn cut_without_base_body_reports_error() {
        let mut doc = PartDocument::empty("CutNoBase");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 15.0, false);
        let sid = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Schnitt1",
            FeatureKind::ExtrudeCut {
                sketch_id: sid,
                depth_mm: 10.0,
                through_all: false,
                symmetric: false,
                reverse: false,
            },
        );
        let out = doc.rebuild(0.2);
        assert!(out.solid.is_none());
        assert!(out
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == DiagCode::NoBaseBody));
    }

    #[test]
    fn cut_with_missing_sketch_keeps_body() {
        let mut doc = PartDocument::empty("CutMissingSketch");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 30.0, 20.0, false);
        let sid = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Austragen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        let vol_before = doc.rebuild(0.2).mass_props.volume_mm3;
        doc.push_feature(
            "SchnittFehlt",
            FeatureKind::ExtrudeCut {
                sketch_id: 999,
                depth_mm: 10.0,
                through_all: false,
                symmetric: false,
                reverse: false,
            },
        );
        let out = doc.rebuild(0.2);
        assert!(out.solid.is_some());
        assert!((out.mass_props.volume_mm3 - vol_before).abs() < 1e-3);
        assert!(out
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == DiagCode::MissingReference));
    }

    #[test]
    fn schema_v1_document_migrates() {
        let doc = PartDocument::sample_hainbuch_flange();
        let mut val = serde_json::to_value(&doc).unwrap();
        val.as_object_mut().unwrap().remove("schema_version");
        let json = serde_json::to_string(&val).unwrap();
        let migrated = PartDocument::from_json_str(&json).expect("v1 migration");
        assert_eq!(migrated.schema_version, CURRENT_SCHEMA_VERSION);
        let out = migrated.rebuild(0.2);
        assert!(out.diagnostics.is_empty(), "{:?}", out.diagnostics);
    }

    #[test]
    fn future_schema_version_rejected() {
        let doc = PartDocument::empty("FutureDoc");
        let mut val = serde_json::to_value(&doc).unwrap();
        val.as_object_mut()
            .unwrap()
            .insert("schema_version".into(), serde_json::Value::from(999));
        let json = serde_json::to_string(&val).unwrap();
        let err = PartDocument::from_json_str(&json).unwrap_err();
        assert!(matches!(
            err,
            CoreError::UnsupportedVersion {
                found: 999,
                supported: CURRENT_SCHEMA_VERSION
            }
        ));
    }

    #[test]
    fn duplicate_feature_ids_rejected() {
        let mut doc = PartDocument::empty("DupIds");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 10.0, false);
        doc.push_feature(
            "S1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk.clone(),
            },
        );
        doc.features.push(FeatureNode {
            id: 1,
            name: "Dup".into(),
            suppressed: false,
            folder: None,
            kind: FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        });
        let json = serde_json::to_string(&doc).unwrap();
        let err = PartDocument::from_json_str(&json).unwrap_err();
        assert!(matches!(err, CoreError::InvalidDocument(_)));
    }

    #[test]
    fn ambiguous_edge_reference_reports_error() {
        let mut doc = PartDocument::empty("AmbiguousPlate");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 100.0, 60.0, false);
        let sid = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Austragen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );
        let vol_plate = doc.rebuild(0.2).mass_props.volume_mm3;

        doc.push_feature(
            "VerrundungAmbig",
            FeatureKind::Fillet {
                edge_ids: Vec::new(),
                edge_signatures: vec![EdgeSignature {
                    midpoint: [0.0, 15.0, 0.0],
                    length_mm: 100.0,
                    is_circular: false,
                    curve_type: Some(CurveKind::Line),
                    tangent: Some([1.0, 0.0, 0.0]),
                    ..Default::default()
                }],
                radius_mm: 2.0,
            },
        );
        let out = doc.rebuild(0.2);
        assert!(out
            .diagnostics
            .iter()
            .any(|d| d.severity == Severity::Error && d.code == DiagCode::AmbiguousReference));
        assert!((out.mass_props.volume_mm3 - vol_plate).abs() < 1e-3);
    }

    #[test]
    fn corner_fillet_follows_upstream_resize() {
        let mut doc = PartDocument::empty("CornerPlate");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 100.0, 60.0, false);
        let sid = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Austragen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );
        let pre = doc.rebuild(0.2);
        let edge = pre
            .mesh
            .edges
            .iter()
            .find(|e| {
                e.curve_type == CurveKind::Line
                    && (e.length_mm - 15.0).abs() < 0.1
                    && (e.midpoint[0] - 50.0).abs() < 0.5
                    && (e.midpoint[2] + 30.0).abs() < 0.5
            })
            .expect("front-right vertical corner edge");
        let sig = EdgeSignature::from(edge);

        doc.push_feature(
            "VerrundungEcke",
            FeatureKind::Fillet {
                edge_ids: vec![edge.id],
                edge_signatures: vec![sig],
                radius_mm: 3.0,
            },
        );
        let out1 = doc.rebuild(0.2);
        assert!(out1.diagnostics.is_empty(), "{:?}", out1.diagnostics);

        if let FeatureKind::Sketch { sketch, .. } = &mut doc.features[0].kind {
            if let hainbuch_sketch::SketchEntity::Rectangle { width, .. } = &mut sketch.entities[0]
            {
                *width = 120.0;
            }
        }
        let out2 = doc.rebuild(0.2);
        assert!(!out2.has_errors(), "{:?}", out2.diagnostics);
        let unfilleted_120 = 120.0 * 60.0 * 15.0;
        let expected_loss = (1.0 - std::f64::consts::FRAC_PI_4) * 9.0 * 15.0; // ~28.97 mm³
        let actual_loss = unfilleted_120 - out2.mass_props.volume_mm3;
        assert!(
            (actual_loss - expected_loss).abs() < 5.0,
            "expected loss ~{expected_loss}, got {actual_loss}"
        );
    }

    #[test]
    fn incremental_rebuild_matches_full_and_reuses_prefix() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let n = doc.features.len();
        let mut cache = RebuildCache::default();

        let o1 = doc.rebuild_incremental(&mut cache, 0.18);
        assert_eq!(o1.reused_features, 0);
        assert_eq!(o1.evaluated_features, n);
        assert!(o1.diagnostics.is_empty());

        let o2 = doc.rebuild_incremental(&mut cache, 0.18);
        assert_eq!(o2.reused_features, n);
        assert_eq!(o2.evaluated_features, 0);
        let rel_diff =
            (o1.mass_props.volume_mm3 - o2.mass_props.volume_mm3).abs() / o1.mass_props.volume_mm3;
        assert!(rel_diff < 1e-9);

        // Edit last feature via bound parameter (Fillet radius 1.0 -> 0.8)
        doc.set_parameter("Verrundung_R", "0.8", "mm", "Kantenverrundung");
        let o3 = doc.rebuild_incremental(&mut cache, 0.18);
        assert_eq!(o3.reused_features, n - 1);
        assert_eq!(o3.evaluated_features, 1);
        let full3 = doc.rebuild(0.18);
        let rel3 = (o3.mass_props.volume_mm3 - full3.mass_props.volume_mm3).abs()
            / full3.mass_props.volume_mm3;
        assert!(rel3 < 1e-6);
        assert_eq!(o3.diagnostics, full3.diagnostics);

        // Edit first feature via bound parameter (Flange OD 110 -> 104 mm)
        doc.set_parameter("Flansch_D", "104", "mm", "Aussendurchmesser Grundflansch");
        let o4 = doc.rebuild_incremental(&mut cache, 0.18);
        assert_eq!(o4.reused_features, 0);
        assert_eq!(o4.evaluated_features, n);

        // Rollback
        doc.rollback_count = Some(n - 2);
        let o5 = doc.rebuild_incremental(&mut cache, 0.18);
        assert_eq!(o5.reused_features, n - 2);
        assert_eq!(o5.evaluated_features, 0);
        let full5 = doc.rebuild(0.18);
        let rel5 = (o5.mass_props.volume_mm3 - full5.mass_props.volume_mm3).abs()
            / full5.mass_props.volume_mm3;
        assert!(rel5 < 1e-6);
    }

    #[test]
    fn suppress_toggle_invalidates_from_toggled_feature() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let mut cache = RebuildCache::default();
        let _ = doc.rebuild_incremental(&mut cache, 0.18);

        let j = 3;
        doc.features[j].suppressed = true;
        let out = doc.rebuild_incremental(&mut cache, 0.18);
        assert_eq!(out.reused_features, j);
    }

    #[test]
    fn plane_ref_angle_rotates_frame() {
        let p = PlaneRef::with_angle(BasePlane::Top, 10.0, 30.0);
        let f = p.to_frame();
        let rad = 30.0_f64.to_radians();
        assert!((f.origin[1] - 10.0).abs() < 1e-9);
        assert!((f.u_axis[0] - 1.0).abs() < 1e-9);
        assert!((f.normal[1] - rad.cos()).abs() < 1e-9);
        assert!((f.normal[2] - rad.sin()).abs() < 1e-9);
        // Orthonormality check
        let len_n =
            (f.normal[0] * f.normal[0] + f.normal[1] * f.normal[1] + f.normal[2] * f.normal[2])
                .sqrt();
        let dot_un =
            f.u_axis[0] * f.normal[0] + f.u_axis[1] * f.normal[1] + f.u_axis[2] * f.normal[2];
        let dot_vn =
            f.v_axis[0] * f.normal[0] + f.v_axis[1] * f.normal[1] + f.v_axis[2] * f.normal[2];
        assert!((len_n - 1.0).abs() < 1e-9);
        assert!(dot_un.abs() < 1e-9);
        assert!(dot_vn.abs() < 1e-9);
    }

    #[test]
    fn sketch_on_angled_ref_plane_extrudes() {
        let mut doc = PartDocument::empty("AngledPlaneTest");
        let plane = PlaneRef::with_angle(BasePlane::Top, 0.0, 30.0);
        doc.push_feature(
            "Bezugsebene1",
            FeatureKind::RefPlane {
                plane,
                definition: None,
                visible: true,
            },
        );
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 10.0, false);
        let sid = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane,
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Austragen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out = doc.rebuild(0.2);
        assert!(!out.has_errors(), "diagnostics: {:?}", out.diagnostics);
        assert_eq!(out.reference_geometry.len(), 1);
        let expected_vol = std::f64::consts::PI * 100.0 * 20.0;
        let rel = (out.mass_props.volume_mm3 - expected_vol).abs() / expected_vol;
        assert!(
            rel < 0.01,
            "expected vol ~{expected_vol}, got {}",
            out.mass_props.volume_mm3
        );
    }

    #[test]
    fn circular_pattern_uses_ref_axis() {
        let mut doc = PartDocument::empty("PatternRefAxis");
        let ax_id = doc.push_feature(
            "Bezugsachse1",
            FeatureKind::RefAxis {
                origin: [0.0, 0.0, 0.0],
                direction: [0.0, 2.0, 0.0], // non-unit direction gets normalized
            },
        );
        let mut sk = Sketch2D::new();
        sk.add_circle(25.0, 0.0, 5.0, false);
        let sid = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Zapfen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "Kreismuster1",
            FeatureKind::CircularBodyPattern {
                axis_plane: PlaneRef::new(BasePlane::Top, 0.0),
                axis_ref: Some(ax_id),
                count: 4,
                total_angle_deg: 360.0,
            },
        );
        let out = doc.rebuild(0.2);
        assert!(!out.has_errors(), "diagnostics: {:?}", out.diagnostics);
        let single_vol = std::f64::consts::PI * 25.0 * 10.0;
        let expected_vol = 4.0 * single_vol;
        let rel = (out.mass_props.volume_mm3 - expected_vol).abs() / expected_vol;
        assert!(
            rel < 0.02,
            "expected 4x vol ~{expected_vol}, got {}",
            out.mass_props.volume_mm3
        );
    }

    #[test]
    fn ref_axis_zero_direction_is_invalid() {
        let mut doc = PartDocument::empty("ZeroAxis");
        doc.push_feature(
            "AchseNull",
            FeatureKind::RefAxis {
                origin: [0.0, 0.0, 0.0],
                direction: [0.0, 0.0, 0.0],
            },
        );
        let out = doc.rebuild(0.2);
        assert!(out.has_errors());
        assert_eq!(out.diagnostics[0].code, DiagCode::InvalidParameter);
    }

    #[test]
    fn move_feature_reorders_and_preserves_ids() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let orig_ids: Vec<FeatureId> = doc.features.iter().map(|f| f.id).collect();
        let last_id = *orig_ids.last().unwrap();
        assert!(doc.move_feature(last_id, 2));
        assert_eq!(doc.features[2].id, last_id);
        let mut sorted = doc.features.iter().map(|f| f.id).collect::<Vec<_>>();
        sorted.sort();
        let mut orig_sorted = orig_ids.clone();
        orig_sorted.sort();
        assert_eq!(sorted, orig_sorted);
        assert!(!doc.move_feature(last_id, 2)); // no-op returns false
        assert!(!doc.move_feature(99999, 0)); // missing returns false
    }

    #[test]
    fn configurations_save_switch_and_restore_suppression() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let last_idx = doc.features.len() - 1;
        let fillet_id = doc.features[last_idx].id;
        assert!(!doc.features[last_idx].suppressed);

        doc.save_configuration("Voll");
        assert_eq!(doc.active_configuration.as_deref(), Some("Voll"));

        doc.features[last_idx].suppressed = true;
        doc.save_configuration("Rohling");
        assert_eq!(doc.active_configuration.as_deref(), Some("Rohling"));

        assert!(doc.activate_configuration("Voll"));
        assert!(!doc.feature(fillet_id).unwrap().suppressed);
        assert_eq!(doc.active_configuration.as_deref(), Some("Voll"));

        assert!(doc.activate_configuration("Rohling"));
        assert!(doc.feature(fillet_id).unwrap().suppressed);

        assert!(doc.delete_configuration("Rohling"));
        assert_eq!(doc.configurations.len(), 1);
    }

    #[test]
    fn feature_folder_does_not_invalidate_rebuild_cache() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let n = doc.features.len();
        let mut cache = RebuildCache::default();

        let o1 = doc.rebuild_incremental(&mut cache, 0.18);
        assert_eq!(o1.evaluated_features, n);

        let fid = doc.features[4].id;
        assert!(doc.set_feature_folder(fid, Some("  Bohrungen  ".into())));
        assert_eq!(
            doc.feature(fid).unwrap().folder.as_deref(),
            Some("Bohrungen")
        );
        doc.features[4].name = "Umbenannt".into();

        let o2 = doc.rebuild_incremental(&mut cache, 0.18);
        assert_eq!(o2.reused_features, n);
        assert_eq!(o2.evaluated_features, 0);
    }

    #[test]
    fn global_parameters_drive_extrude_depth_and_volume() {
        let mut doc = PartDocument::empty("ParamBlock");
        doc.set_parameter("H", "20", "mm", "Blockhoehe");
        doc.set_parameter("DoubleH", "H * 2", "mm", "Doppelte Hoehe");

        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
        let sk_id = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let ext_id = doc.push_feature(
            "Austragen1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 5.0, // overridden by binding
                symmetric: false,
                reverse: false,
            },
        );
        doc.bind_parameter(ext_id, "depth_mm", "H");

        let o1 = doc.rebuild(0.2);
        assert!(!o1.has_errors(), "unexpected errors: {:?}", o1.diagnostics);
        assert!((o1.mass_props.volume_mm3 - 18_000.0).abs() < 10.0);

        doc.bind_parameter(ext_id, "depth_mm", "DoubleH");
        let o2 = doc.rebuild(0.2);
        assert!(!o2.has_errors());
        assert!((o2.mass_props.volume_mm3 - 36_000.0).abs() < 10.0);
    }

    #[test]
    fn sketch_on_face_follows_upstream_extrude_height() {
        let mut doc = PartDocument::empty("FaceSketchPart");
        let mut sk1 = Sketch2D::new();
        sk1.add_rectangle(-25.0, -25.0, 25.0, 25.0, false);
        let sk1_id = doc.push_feature(
            "BasisSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        let ext1_id = doc.push_feature(
            "BasisBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk1_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );

        let initial = doc.rebuild(0.2);
        let top_face = initial
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face");
        let top_sig = FaceSignature::from(top_face);

        let mut sk2 = Sketch2D::new();
        sk2.add_circle(0.0, 0.0, 10.0, false);
        let sk2_id = doc.push_feature(
            "SkizzeAufOberseite",
            FeatureKind::SketchOnFace {
                face_id: top_face.id,
                face_signature: top_sig,
                fallback_plane: PlaneRef::new(BasePlane::Top, 20.0),
                sketch: sk2,
            },
        );
        doc.push_feature(
            "Zapfen",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk2_id,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );

        let out1 = doc.rebuild(0.2);
        assert!(!out1.has_errors(), "errors: {:?}", out1.diagnostics);
        assert!((out1.mass_props.bbox_max[1] - 35.0).abs() < 0.5);

        // Increase base block height from 20 -> 45 mm; top boss must ride along to Y=60 mm!
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } =
            &mut doc.feature_mut(ext1_id).unwrap().kind
        {
            *depth_mm = 45.0;
        }
        let out2 = doc.rebuild(0.2);
        assert!(
            !out2.has_errors(),
            "errors after height resize: {:?}",
            out2.diagnostics
        );
        assert!(
            (out2.mass_props.bbox_max[1] - 60.0).abs() < 0.5,
            "expected boss to follow face to Y=60, got {}",
            out2.mass_props.bbox_max[1]
        );
    }

    #[test]
    fn asymmetric_chamfer_boolean_common_and_dag_move_guard() {
        let mut doc = PartDocument::empty("Stage2Comb");
        let mut sk1 = Sketch2D::new();
        sk1.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let s1 = doc.push_feature(
            "S1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        let e1 = doc.push_feature(
            "E1",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );

        // Moving ExtrudeBoss before its referenced Sketch must be blocked by DAG guard
        assert!(doc.move_feature_checked(e1, 0).is_err());

        doc.push_feature(
            "AsymFase",
            FeatureKind::AsymmetricChamfer {
                edge_ids: vec![1],
                edge_signatures: Vec::new(),
                dist1_mm: 1.5,
                dist2_mm: 3.0,
            },
        );
        let mut sk2 = Sketch2D::new();
        sk2.add_circle(0.0, 0.0, 18.0, false);
        let s2 = doc.push_feature(
            "S2",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk2,
            },
        );
        doc.push_feature(
            "Schnittmenge",
            FeatureKind::BooleanCombine {
                op: BooleanOp::Common,
                secondary_sketch_id: s2,
                depth_mm: 30.0,
                symmetric: true,
            },
        );

        let out = doc.rebuild(0.2);
        assert!(!out.has_errors(), "errors: {:?}", out.diagnostics);
        assert!(out.mass_props.volume_mm3 > 10_000.0 && out.mass_props.volume_mm3 < 22_000.0);
        assert!(out.dag.parents_of(e1).contains(&s1));
    }

    #[test]
    fn broken_sketch_on_face_preserves_last_valid_solid_and_blocks_parent_delete() {
        let mut doc = PartDocument::empty("BrokenRefPart");
        let mut sk1 = Sketch2D::new();
        sk1.add_rectangle(-20.0, -20.0, 20.0, 20.0, false);
        let sk1_id = doc.push_feature(
            "Sk1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        let ext1_id = doc.push_feature(
            "Block1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk1_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );

        // Deleting Sk1 while Block1 references it MUST be blocked!
        assert!(doc.delete_feature_checked(sk1_id).is_err());

        // Attach a SketchOnFace referencing a non-existent diagonal planar face (normal [0.707, 0.707, 0])
        let broken_sig = FaceSignature {
            centroid: [0.0, 20.0, 0.0],
            normal: [0.707, 0.707, 0.0],
            is_planar: true,
            is_cylindrical: false,
            radius_mm: 0.0,
            surface_type: Some(SurfaceKind::Plane),
            area_mm2: Some(1600.0),
            bbox_min: None,
            bbox_max: None,
            is_internal: None,
            adjacency_hash: 0,
        };
        let mut sk2 = Sketch2D::new();
        sk2.add_circle(0.0, 0.0, 8.0, false);
        let sk2_id = doc.push_feature(
            "SkizzeGebrochen",
            FeatureKind::SketchOnFace {
                face_id: 999,
                face_signature: broken_sig,
                fallback_plane: PlaneRef::new(BasePlane::Top, 20.0),
                sketch: sk2,
            },
        );
        let ext2_id = doc.push_feature(
            "ZapfenGebrochen",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk2_id,
                depth_mm: 15.0,
                symmetric: false,
                reverse: false,
            },
        );

        // Deleting Block1 while SkizzeGebrochen depends on it must also be blocked!
        assert!(doc.delete_feature_checked(ext1_id).is_err());

        let out = doc.rebuild(0.2);
        // Must report MissingReference errors for both the broken SketchOnFace and downstream ExtrudeBoss
        assert!(out.has_errors());
        assert!(out
            .diagnostics
            .iter()
            .any(|d| d.feature_id == sk2_id && d.code == DiagCode::MissingReference));
        assert!(out
            .diagnostics
            .iter()
            .any(|d| d.feature_id == ext2_id && d.code == DiagCode::MissingReference));
        // AND last valid solid (20x20x20 = 8,000 mm^3) MUST remain intact — NOT silently extruded on fallback plane!
        assert!(out.solid.is_some());
        assert!(
            (out.mass_props.volume_mm3 - 8_000.0).abs() < 20.0,
            "expected preserved base block volume 8000 mm^3, got {}",
            out.mass_props.volume_mm3
        );

        // Deleting leaf features in reverse order succeeds cleanly
        assert!(doc.delete_feature_checked(ext2_id).is_ok());
        assert!(doc.delete_feature_checked(sk2_id).is_ok());
    }

    #[test]
    fn dag_enforces_body_history_move_and_suppression_cascade() {
        let mut doc = PartDocument::empty("DagAuthorityTest");
        let mut sk1 = Sketch2D::new();
        sk1.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let s1 = doc.push_feature(
            "Sk1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        let e1 = doc.push_feature(
            "Boss1",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let f1 = doc.push_feature(
            "Fillet1",
            FeatureKind::Fillet {
                edge_ids: Vec::new(),
                edge_signatures: Vec::new(),
                radius_mm: 1.5,
            },
        );

        // Moving Fillet before the sole ExtrudeBoss MUST be blocked by body-history DAG check!
        assert!(doc.move_feature_checked(f1, 0).is_err());
        assert!(doc.move_feature_checked(f1, 1).is_err());

        // Suppressing Sk1 MUST cascade-suppress Boss1 and Fillet1 cleanly!
        let cascaded = doc
            .set_feature_suppressed_checked(s1, true)
            .expect("suppress cascade");
        assert!(cascaded.contains(&e1));
        assert!(cascaded.contains(&f1));
        assert!(doc.feature(e1).unwrap().suppressed);
        assert!(doc.feature(f1).unwrap().suppressed);

        // Unsuppressing Boss1 while its sketch Sk1 is still suppressed MUST be blocked!
        assert!(doc.set_feature_suppressed_checked(e1, false).is_err());
        assert!(doc.set_feature_suppressed_checked(s1, false).is_ok());
        assert!(doc.set_feature_suppressed_checked(e1, false).is_ok());
        assert!(doc.set_feature_suppressed_checked(f1, false).is_ok());
    }

    #[test]
    fn step_export_reimport_preserves_volume_bbox_and_supports_downstream_boolean() {
        let orig = PartDocument::sample_hainbuch_flange();
        let out_orig = orig.rebuild(0.25);
        let solid_orig = out_orig.solid.expect("flange solid");
        let step_path =
            std::env::temp_dir().join(format!("hainbuch_step_rt_{}.step", std::process::id()));
        solid_orig.export_step(&step_path).expect("export STEP");

        let mut reimp = PartDocument::empty("ReimportedFlange");
        reimp.push_feature(
            "STEP Import",
            FeatureKind::ImportedStep {
                path: step_path.clone(),
            },
        );
        let out_imp = reimp.rebuild(0.25);
        assert!(
            !out_imp.has_errors(),
            "reimport errors: {:?}",
            out_imp.diagnostics
        );
        let vol_diff_pct = ((out_imp.mass_props.volume_mm3 - out_orig.mass_props.volume_mm3).abs()
            / out_orig.mass_props.volume_mm3)
            * 100.0;
        assert!(
            vol_diff_pct < 0.05,
            "STEP round-trip volume drift {vol_diff_pct:.4}%"
        );
        for k in 0..3 {
            assert!(
                (out_imp.mass_props.bbox_min[k] - out_orig.mass_props.bbox_min[k]).abs() < 0.05
            );
            assert!(
                (out_imp.mass_props.bbox_max[k] - out_orig.mass_props.bbox_max[k]).abs() < 0.05
            );
        }

        // Downstream boolean hole cut MUST succeed cleanly on the re-imported STEP B-Rep solid!
        reimp.push_feature(
            "Zusatzbohrung",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 24.0,
                y_mm: 0.0,
                diameter_mm: 6.0,
                depth_mm: 50.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        let out_cut = reimp.rebuild(0.25);
        assert!(
            !out_cut.has_errors(),
            "cut on imported STEP failed: {:?}",
            out_cut.diagnostics
        );
        assert!(out_cut.mass_props.volume_mm3 < out_imp.mass_props.volume_mm3 - 300.0);
        let _ = std::fs::remove_file(&step_path);
    }

    #[test]
    fn six_standard_planes_and_visibility_toggle_work() {
        let mut doc = PartDocument::empty("SixPlanes");
        let out = doc.rebuild(0.2);
        assert_eq!(out.resolved_planes.len(), 6);
        assert!(out.resolved_planes[BasePlane::Front.index()].visible);
        assert!(!out.resolved_planes[BasePlane::Back.index()].visible);
        assert!(out.resolved_planes[BasePlane::Top.index()].visible);
        assert!(!out.resolved_planes[BasePlane::Bottom.index()].visible);
        assert!(out.resolved_planes[BasePlane::Right.index()].visible);
        assert!(!out.resolved_planes[BasePlane::Left.index()].visible);

        // Toggle Back and Left visible; verify rebuild reflects changes without breaking cache
        let mut cache = RebuildCache::default();
        let _ = doc.rebuild_incremental(&mut cache, 0.2);
        assert!(doc.toggle_standard_plane_visible(BasePlane::Back));
        assert!(doc.toggle_standard_plane_visible(BasePlane::Left));
        let out2 = doc.rebuild_incremental(&mut cache, 0.2);
        assert!(out2.resolved_planes[BasePlane::Back.index()].visible);
        assert!(out2.resolved_planes[BasePlane::Left.index()].visible);
    }

    #[test]
    fn parametric_ref_plane_chain_cascades_to_bound_sketch_and_dag() {
        let mut doc = PartDocument::empty("ChainedRefPlanes");
        // RefPlane 1: Offset 10 mm along Back plane (-Z -> origin Z = -10)
        let rp1 = doc.push_feature(
            "Ebene_Hinten_10",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Back, 10.0),
                definition: Some(RefPlaneDef::OffsetAngle {
                    parent_plane_id: None,
                    base: BasePlane::Back,
                    offset_mm: 10.0,
                    angle_deg: 0.0,
                    angle_v_deg: 0.0,
                }),
                visible: true,
            },
        );
        // RefPlane 2: Chained +15 mm onto RefPlane 1 -> origin Z = -25
        let rp2 = doc.push_feature(
            "Ebene_Kette_25",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Back, 25.0),
                definition: Some(RefPlaneDef::OffsetAngle {
                    parent_plane_id: Some(rp1),
                    base: BasePlane::Back,
                    offset_mm: 15.0,
                    angle_deg: 0.0,
                    angle_v_deg: 0.0,
                }),
                visible: true,
            },
        );
        // Sketch permanently bound to RefPlane 2 via plane_feature_id
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sk_id = doc.push_feature(
            "Skizze_Auf_Kette",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Front, 0.0), // ignored because plane_feature_id is set
                plane_feature_id: Some(rp2),
                sketch: sk,
            },
        );
        let boss_id = doc.push_feature(
            "Austragen_Auf_Kette",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 10.0, // extrudes along -Z from Z=-25 to Z=-35 -> CoM Z = -30
                symmetric: false,
                reverse: false,
            },
        );

        // DAG guards: cannot delete rp1 or rp2, cannot move sk_id before rp2
        assert!(doc.delete_feature_checked(rp1).is_err());
        assert!(doc.delete_feature_checked(rp2).is_err());
        assert!(doc.move_feature_checked(sk_id, 0).is_err());
        assert!(doc.move_feature_checked(rp2, 0).is_err());

        let out1 = doc.rebuild(0.2);
        assert!(!out1.has_errors(), "errors: {:?}", out1.diagnostics);
        assert_eq!(out1.resolved_planes.len(), 8); // 6 standard + 2 user planes
        assert!(
            (out1.mass_props.center_of_mass[2] - (-30.0)).abs() < 0.05,
            "expected CoM Z=-30, got {}",
            out1.mass_props.center_of_mass[2]
        );

        // Now shift RefPlane 1 from 10 mm -> 35 mm (+25 mm along Back normal = -Z):
        // RefPlane 2 -> Z=-50, Boss -> Z=-50..-60, CoM Z = -55!
        if let FeatureKind::RefPlane {
            definition: Some(RefPlaneDef::OffsetAngle { offset_mm, .. }),
            ..
        } = &mut doc.feature_mut(rp1).unwrap().kind
        {
            *offset_mm = 35.0;
        }
        let out2 = doc.rebuild(0.2);
        assert!(
            !out2.has_errors(),
            "errors after plane edit: {:?}",
            out2.diagnostics
        );
        assert!(
            (out2.mass_props.center_of_mass[2] - (-55.0)).abs() < 0.05,
            "expected CoM Z=-55 after RefPlane1 cascade, got {}",
            out2.mass_props.center_of_mass[2]
        );

        // Suppressing rp1 must cascade-suppress rp2, sk_id, and boss_id!
        let cascade = doc
            .set_feature_suppressed_checked(rp1, true)
            .expect("cascade");
        assert!(cascade.contains(&rp2));
        assert!(cascade.contains(&sk_id));
        assert!(cascade.contains(&boss_id));
        // Unsuppressing sk_id while rp2 is suppressed must be blocked!
        assert!(doc.set_feature_suppressed_checked(sk_id, false).is_err());
    }

    #[test]
    fn ref_plane_parallel_to_face_tracks_resize_and_three_points_validates() {
        let mut doc = PartDocument::empty("FaceParallelPlane");
        let mut sk1 = Sketch2D::new();
        sk1.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sk1_id = doc.push_feature(
            "Sk1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        let ext1_id = doc.push_feature(
            "Block1",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk1_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let pre = doc.rebuild(0.2);
        let top_face = pre
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top face");
        let top_sig = FaceSignature::from(top_face);

        let rp_face = doc.push_feature(
            "Ebene_Parallel_Oben",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 30.0),
                definition: Some(RefPlaneDef::ParallelToFace {
                    face_id: top_face.id,
                    face_signature: top_sig,
                    offset_mm: 10.0,
                }),
                visible: true,
            },
        );
        let mut sk2 = Sketch2D::new();
        sk2.add_circle(0.0, 0.0, 8.0, false);
        let sk2_id = doc.push_feature(
            "Sk2_Auf_ParallelEbene",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: Some(rp_face),
                sketch: sk2,
            },
        );
        doc.push_feature(
            "Zapfen2",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk2_id,
                depth_mm: 12.0, // starts at Y=20+10=30 -> top Y=42
                symmetric: false,
                reverse: false,
            },
        );

        let o1 = doc.rebuild(0.2);
        assert!(!o1.has_errors(), "errors: {:?}", o1.diagnostics);
        assert!((o1.mass_props.bbox_max[1] - 42.0).abs() < 0.2);

        // Resize Block1 from 20 -> 45 mm: parallel plane shifts to Y=55 -> Zapfen2 top reaches Y=67!
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } =
            &mut doc.feature_mut(ext1_id).unwrap().kind
        {
            *depth_mm = 45.0;
        }
        let o2 = doc.rebuild(0.2);
        assert!(
            !o2.has_errors(),
            "errors after resize: {:?}",
            o2.diagnostics
        );
        assert!(
            (o2.mass_props.bbox_max[1] - 67.0).abs() < 0.2,
            "expected bbox_max Y=67 after ParallelToFace tracking, got {}",
            o2.mass_props.bbox_max[1]
        );

        // 3-point plane: valid non-collinear succeeds, collinear reports InvalidParameter
        let mut doc3 = PartDocument::empty("ThreePointPlanes");
        let good_rp = doc3.push_feature(
            "Ebene_3Pkt_OK",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                definition: Some(RefPlaneDef::ThroughThreePoints {
                    p1: [0.0, 0.0, 0.0],
                    p2: [30.0, 0.0, 0.0],
                    p3: [0.0, 30.0, 30.0],
                }),
                visible: true,
            },
        );
        let bad_rp = doc3.push_feature(
            "Ebene_3Pkt_Kollinear",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                definition: Some(RefPlaneDef::ThroughThreePoints {
                    p1: [0.0, 0.0, 0.0],
                    p2: [10.0, 10.0, 10.0],
                    p3: [20.0, 20.0, 20.0],
                }),
                visible: true,
            },
        );
        let o3 = doc3.rebuild(0.2);
        assert!(o3
            .resolved_planes
            .iter()
            .any(|p| p.feature_id == Some(good_rp)));
        assert!(!o3
            .resolved_planes
            .iter()
            .any(|p| p.feature_id == Some(bad_rp)));
        assert!(o3
            .diagnostics
            .iter()
            .any(|d| d.feature_id == bad_rp && d.code == DiagCode::InvalidParameter));
    }

    #[test]
    fn ref_plane_midplane_and_tangent_to_cylinder_track_geometry_and_saved_views_persist() {
        let mut doc = PartDocument::empty("MidAndTangent");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 25.0, false);
        let s1 = doc.push_feature(
            "Sk1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let e1 = doc.push_feature(
            "Zylinder",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );

        let pre = doc.rebuild(0.2);
        let bot = pre
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] < -0.9)
            .expect("bottom planar face");
        let top = pre
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9)
            .expect("top planar face");
        let cyl = pre
            .mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical)
            .expect("cylindrical face");

        let mid_rp = doc.push_feature(
            "Mittelebene1",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 10.0),
                definition: Some(RefPlaneDef::MidplaneBetweenFaces {
                    face1_id: bot.id,
                    face1_signature: FaceSignature::from(bot),
                    face2_id: top.id,
                    face2_signature: FaceSignature::from(top),
                }),
                visible: true,
            },
        );
        let tang_rp = doc.push_feature(
            "Tangential1",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Right, 25.0),
                definition: Some(RefPlaneDef::TangentToCylinder {
                    face_id: cyl.id,
                    face_signature: FaceSignature::from(cyl),
                    angle_deg: 0.0,
                }),
                visible: true,
            },
        );

        // Persist a custom SavedCameraView in the document and verify JSON roundtrip
        doc.saved_views.push(SavedCameraView {
            name: "Spannkontrolle".into(),
            target: [1.0, 10.0, 2.0],
            yaw: 0.5,
            pitch: 0.4,
            distance: 180.0,
            orthographic: true,
        });
        let json = serde_json::to_string(&doc).expect("serialize");
        let doc_rt = PartDocument::from_json_str(&json).expect("deserialize");
        assert_eq!(doc_rt.saved_views.len(), 1);
        assert_eq!(doc_rt.saved_views[0].name, "Spannkontrolle");
        assert!(doc_rt.saved_views[0].orthographic);

        let o1 = doc.rebuild(0.2);
        assert!(!o1.has_errors(), "errors: {:?}", o1.diagnostics);
        let m1 = o1
            .resolved_planes
            .iter()
            .find(|p| p.feature_id == Some(mid_rp))
            .expect("resolved midplane");
        assert!((m1.frame.origin[1] - 10.0).abs() < 0.05);
        let t1 = o1
            .resolved_planes
            .iter()
            .find(|p| p.feature_id == Some(tang_rp))
            .expect("resolved tangent plane");
        assert!((t1.frame.origin[0].hypot(t1.frame.origin[2]) - 25.0).abs() < 0.05);

        // Resize cylinder height 20 -> 50 mm: midplane MUST track to Y = 25 mm!
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut doc.feature_mut(e1).unwrap().kind {
            *depth_mm = 50.0;
        }
        let o2 = doc.rebuild(0.2);
        assert!(
            !o2.has_errors(),
            "errors after resize: {:?}",
            o2.diagnostics
        );
        let m2 = o2
            .resolved_planes
            .iter()
            .find(|p| p.feature_id == Some(mid_rp))
            .expect("resolved midplane after resize");
        assert!(
            (m2.frame.origin[1] - 25.0).abs() < 0.05,
            "expected midplane at Y=25, got {}",
            m2.frame.origin[1]
        );
    }

    #[test]
    fn ref_plane_preview_returns_none_instead_of_stale_face_id_fallback() {
        let mut doc = PartDocument::empty("RefPlaneStrict");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 20.0, false);
        let s1 = doc.push_feature(
            "Skizze1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Zylinder",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out = doc.rebuild(0.2);
        let solid = out.solid.as_ref().expect("solid");

        // Bogus signature that cannot match any planar face on the cylinder (surface_type = Sphere)
        let bogus_sig = FaceSignature {
            centroid: [9999.0, 9999.0, 9999.0],
            normal: [0.0, 1.0, 0.0],
            is_planar: true,
            is_cylindrical: false,
            radius_mm: 0.0,
            surface_type: Some(SurfaceKind::Sphere),
            area_mm2: Some(1.0),
            bbox_min: None,
            bbox_max: None,
            is_internal: None,
            adjacency_hash: 0,
        };
        let def_parallel = RefPlaneDef::ParallelToFace {
            face_id: 1, // valid numeric ID on solid, MUST NOT be used as fallback!
            face_signature: bogus_sig.clone(),
            offset_mm: 5.0,
        };
        assert!(
            def_parallel
                .resolve_preview_with_mesh(&out.resolved_planes, Some(solid), Some(&out.mesh))
                .is_none(),
            "ParallelToFace preview must never silently fall back to stale numeric face_id"
        );

        let def_tangent = RefPlaneDef::TangentToCylinder {
            face_id: 1,
            face_signature: bogus_sig,
            angle_deg: 0.0,
        };
        assert!(
            def_tangent
                .resolve_preview_with_mesh(&out.resolved_planes, Some(solid), Some(&out.mesh))
                .is_none(),
            "TangentToCylinder preview must never silently fall back to stale numeric face_id"
        );
    }

    #[test]
    fn nan_inf_negative_and_empty_shell_rejected_with_invalid_parameter_diag() {
        let mut doc = PartDocument::empty("StrictValidation");
        let mut sk_ok = Sketch2D::new();
        sk_ok.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let s_ok = doc.push_feature(
            "SkizzeOK",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_ok,
            },
        );
        doc.push_feature(
            "Basis",
            FeatureKind::ExtrudeBoss {
                sketch_id: s_ok,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let f_nan_extrude = doc.push_feature(
            "BadExtrudeNaN",
            FeatureKind::ExtrudeBoss {
                sketch_id: s_ok,
                depth_mm: f64::NAN,
                symmetric: false,
                reverse: false,
            },
        );
        let f_empty_shell = doc.push_feature(
            "EmptyShell",
            FeatureKind::Shell {
                remove_face_ids: vec![],
                face_signatures: vec![],
                thickness_mm: 2.0,
            },
        );
        let f_big_pattern = doc.push_feature(
            "HugePattern",
            FeatureKind::LinearPattern {
                count_x: 50,
                spacing_x_mm: 10.0,
                count_z: 10,
                spacing_z_mm: 10.0,
            },
        );
        let mut sk_nan = Sketch2D::new();
        sk_nan.add_circle(0.0, 0.0, f64::NAN, false);
        let f_nan_sketch = doc.push_feature(
            "BadSketchNaN",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_nan,
            },
        );

        let out = doc.rebuild(0.3);
        // Valid base solid must survive all downstream bad features!
        assert!(out.solid.is_some());
        for bad_id in [f_nan_extrude, f_empty_shell, f_big_pattern, f_nan_sketch] {
            assert!(
                out.diagnostics
                    .iter()
                    .any(|d| d.feature_id == bad_id && d.code == DiagCode::InvalidParameter),
                "Feature #{bad_id} must emit DiagCode::InvalidParameter, got: {:?}",
                out.diagnostics
            );
        }
    }

    #[test]
    fn through_all_cuts_2000mm_tall_solid_completely() {
        // 100 x 2000 x 100 mm column with a Ø40 through_all ExtrudeCut from Y=0.
        // Previously hardcoded 500 mm cut stopped partway; dynamic through_all must cut all 2000 mm!
        let mut doc = PartDocument::empty("TallColumn2000");
        let mut sk_base = Sketch2D::new();
        sk_base.add_rectangle(0.0, 0.0, 100.0, 100.0, false);
        let s_base = doc.push_feature(
            "BaseRect",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_base,
            },
        );
        doc.push_feature(
            "TallBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: s_base,
                depth_mm: 2000.0,
                symmetric: false,
                reverse: false,
            },
        );

        let mut sk_cut = Sketch2D::new();
        sk_cut.add_circle(0.0, 0.0, 20.0, false);
        let s_cut = doc.push_feature(
            "BoreSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_cut,
            },
        );
        doc.push_feature(
            "ThroughBore",
            FeatureKind::ExtrudeCut {
                sketch_id: s_cut,
                depth_mm: 10.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );

        let out = doc.rebuild(0.5);
        assert!(!out.has_errors(), "errors: {:?}", out.diagnostics);
        let box_vol = 100.0 * 100.0 * 2000.0;
        let bore_vol = std::f64::consts::PI * 20.0 * 20.0 * 2000.0;
        let expected_vol = box_vol - bore_vol;
        assert!(
            (out.mass_props.volume_mm3 - expected_vol).abs() < 500.0,
            "through_all did not cut full 2000mm height: got {}, expected {}",
            out.mass_props.volume_mm3,
            expected_vol
        );
    }

    #[test]
    fn sample_flange_global_parameter_edit_updates_3d_volume() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let out0 = doc.rebuild(0.35);
        assert!(
            !out0.has_errors(),
            "initial flange errors: {:?}",
            out0.diagnostics
        );
        let vol0 = out0.mass_props.volume_mm3;

        // Increase Flansch_D (110 -> 130), Flansch_H (18 -> 24), Nabe_H (28 -> 34), Verrundung_R (1.0 -> 0.8)
        doc.set_parameter("Flansch_D", "130", "mm", "Groesserer Flansch");
        doc.set_parameter("Flansch_H", "24", "mm", "Hoeherer Flansch");
        doc.set_parameter("Nabe_H", "34", "mm", "Hoehere Nabe");
        doc.set_parameter("Verrundung_R", "0.8", "mm", "Kleinere Verrundung");

        let out1 = doc.rebuild(0.35);
        assert!(
            !out1.has_errors(),
            "edited flange errors: {:?}",
            out1.diagnostics
        );
        let vol1 = out1.mass_props.volume_mm3;
        assert!(
            vol1 > vol0 * 1.45,
            "editing global flange parameters must substantially update 3D volume: vol0={vol0}, vol1={vol1}"
        );
        // Verify outer diameter grew to ~130 mm (X/Z span) and total height grew to 24 + 34 = 58 mm
        let span_x = out1.mass_props.bbox_max[0] - out1.mass_props.bbox_min[0];
        let span_y = out1.mass_props.bbox_max[1] - out1.mass_props.bbox_min[1];
        assert!(
            (span_x - 130.0).abs() < 1.0,
            "expected OD ~130mm, got {span_x}"
        );
        assert!(
            (span_y - 58.0).abs() < 1.0,
            "expected height ~58mm, got {span_y}"
        );
    }

    #[test]
    fn revolve_cut_and_sweep_profile_build_valid_solids() {
        // 1. RevolveCut: cut an external annular groove out of a Ø60 x 40 cylinder
        let mut doc_rev = PartDocument::empty("RevolveCutPart");
        let mut sk_cyl = Sketch2D::new();
        sk_cyl.add_circle(0.0, 0.0, 30.0, false);
        let s_cyl = doc_rev.push_feature(
            "BaseCyl",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_cyl,
            },
        );
        doc_rev.push_feature(
            "CylBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: s_cyl,
                depth_mm: 40.0,
                symmetric: false,
                reverse: false,
            },
        );
        let vol_before = doc_rev.rebuild(0.35).mass_props.volume_mm3;

        // Groove profile on Front plane (u=X radial, v=Y axial): x in [24, 32], y in [15, 25]
        let mut sk_groove = Sketch2D::new();
        sk_groove.add_rectangle(28.0, 20.0, 8.0, 10.0, false);
        let s_groove = doc_rev.push_feature(
            "GrooveSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                plane_feature_id: None,
                sketch: sk_groove,
            },
        );
        doc_rev.push_feature(
            "GrooveCut",
            FeatureKind::RevolveCut {
                sketch_id: s_groove,
                angle_deg: 360.0,
            },
        );
        let out_rev = doc_rev.rebuild(0.35);
        assert!(
            !out_rev.has_errors(),
            "revolve cut errors: {:?}",
            out_rev.diagnostics
        );
        // Groove volume = pi * (30^2 - 24^2) * 10 = pi * 324 * 10 ≈ 10178.8 mm^3
        let expected_cut = std::f64::consts::PI * (30.0_f64.powi(2) - 24.0_f64.powi(2)) * 10.0;
        let actual_cut = vol_before - out_rev.mass_props.volume_mm3;
        assert!(
            (actual_cut - expected_cut).abs() < 250.0,
            "RevolveCut removed {actual_cut} mm^3, expected ~{expected_cut} mm^3"
        );

        // 2. SweepProfile: sweep a 10 x 6 rectangular cross-section along a 60 mm 3D spine
        let mut doc_sw = PartDocument::empty("SweepProfilePart");
        let mut sk_prof = Sketch2D::new();
        sk_prof.add_rectangle(0.0, 0.0, 10.0, 6.0, false);
        let s_prof = doc_sw.push_feature(
            "ProfileRect",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                plane_feature_id: None,
                sketch: sk_prof,
            },
        );
        doc_sw.push_feature(
            "SweptBar",
            FeatureKind::SweepProfile {
                sketch_id: s_prof,
                spine_points: vec![[0.0, 0.0, 0.0], [0.0, 30.0, 0.0], [0.0, 60.0, 0.0]],
                spine_sketch_3d_id: None,
                cut: false,
            },
        );
        let out_sw = doc_sw.rebuild(0.35);
        assert!(
            !out_sw.has_errors(),
            "sweep profile errors: {:?}",
            out_sw.diagnostics
        );
        let expected_sw_vol = 10.0 * 6.0 * 60.0;
        assert!(
            (out_sw.mass_props.volume_mm3 - expected_sw_vol).abs() < 50.0,
            "SweepProfile volume={}, expected ~{expected_sw_vol}",
            out_sw.mass_props.volume_mm3
        );
    }

    #[test]
    fn imported_step_file_content_change_invalidates_rebuild_cache() {
        let tmp_dir = std::env::temp_dir().join("hainbuch_step_cache_invalidation_test");
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();

        let step_path = tmp_dir.join("external_part.step");
        let box_small = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        box_small.export_step(&step_path).unwrap();

        let mut doc = PartDocument::empty("StepCacheTest");
        doc.push_feature(
            "ImportStep",
            FeatureKind::ImportedStep {
                path: step_path.clone(),
            },
        );

        let mut cache = RebuildCache::default();
        let out1 = doc.rebuild_incremental(&mut cache, 0.3);
        assert!(!out1.has_errors());
        assert!((out1.mass_props.volume_mm3 - 8_000.0).abs() < 10.0);

        // Second rebuild with unchanged file must hit cache (reused_features == 1)
        let out2 = doc.rebuild_incremental(&mut cache, 0.3);
        assert_eq!(out2.reused_features, 1);
        assert_eq!(out2.evaluated_features, 0);

        // Overwrite external STEP file at the SAME path with a larger 40x40x40 box!
        let box_big = BrepSolid::make_box([40.0, 40.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
        box_big.export_step(&step_path).unwrap();

        let out3 = doc.rebuild_incremental(&mut cache, 0.3);
        assert!(!out3.has_errors());
        assert_eq!(
            out3.reused_features, 0,
            "modified STEP file bytes must invalidate RebuildCache!"
        );
        assert_eq!(out3.evaluated_features, 1);
        assert!(
            (out3.mass_props.volume_mm3 - 64_000.0).abs() < 20.0,
            "expected updated volume ~64000, got {}",
            out3.mass_props.volume_mm3
        );

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn unsuppress_blocked_when_parent_or_base_body_suppressed() {
        let mut doc = PartDocument::empty("UnsuppressGuard");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sk_id = doc.push_feature(
            "BaseSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let boss_id = doc.push_feature(
            "BaseBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let fillet_id = doc.push_feature(
            "EdgeFillet",
            FeatureKind::Fillet {
                edge_ids: Vec::new(),
                edge_signatures: Vec::new(),
                radius_mm: 2.0,
            },
        );

        // Suppressing BaseBoss cascade-suppresses EdgeFillet
        let cascaded = doc.set_feature_suppressed_checked(boss_id, true).unwrap();
        assert!(cascaded.contains(&fillet_id));

        // Trying to unsuppress EdgeFillet while BaseBoss is suppressed MUST be rejected!
        assert!(
            doc.set_feature_suppressed_checked(fillet_id, false)
                .is_err(),
            "unsuppressing body-modifying feature without active base body must fail"
        );

        // Unsuppress BaseBoss first, then EdgeFillet succeeds
        doc.set_feature_suppressed_checked(boss_id, false).unwrap();
        doc.set_feature_suppressed_checked(fillet_id, false)
            .unwrap();
        assert!(!doc.feature(fillet_id).unwrap().suppressed);
    }

    #[test]
    fn horizontal_m8_core_bore_auto_recognized_as_iso_m8_thread() {
        let mut doc = PartDocument::empty("HorizontalM8Block");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
        let sk_id = doc.push_feature(
            "BlockSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Block30",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 30.0,
                symmetric: true,
                reverse: false,
            },
        );
        // Horizontal Ø6.8 mm bore along Z-axis (BasePlane::Front normal = +Z)
        doc.push_feature(
            "Kernloch_M8_Z",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: 6.8,
                depth_mm: 30.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: None,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );

        let out = doc.rebuild(0.2);
        assert!(
            !out.has_errors(),
            "horizontal M8 block rebuild failed: {:?}",
            out.diagnostics
        );
        let m8 = out
            .detected_threads
            .iter()
            .find(|t| t.designation == "M8" && t.is_internal)
            .expect("horizontal Ø6.8 mm Z-axis bore must auto-recognize as internal M8 thread");
        assert!((m8.nominal_dia_mm - 8.0).abs() < 1e-6);
        assert!((m8.pitch_mm - 1.25).abs() < 1e-6);
        assert!((m8.core_dia_mm - 6.8).abs() < 1e-6);
        assert_eq!(m8.source, ThreadDetectionSource::IsoCoreDrillMatch);
        assert!(
            m8.axis_dir[2].abs() > 0.99,
            "expected Z-axis direction, got {:?}",
            m8.axis_dir
        );
    }

    #[test]
    fn explicit_3d_external_and_internal_thread_knurl_groove_and_threaded_hole_wizard_build_cleanly(
    ) {
        // 1. External shaft (Ø20 mm × 40 mm) with DIN 82 DiamondRGE knurl + DIN 76 groove + stepped M8 external 3D thread
        let mut shaft_doc = PartDocument::empty("KnurlGrooveThreadShaft");
        let mut sk_main = Sketch2D::new();
        sk_main.add_circle(0.0, 0.0, 10.0, false);
        let sk_main_id = shaft_doc.push_feature(
            "SchaftD20",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                plane_feature_id: None,
                sketch: sk_main,
            },
        );
        shaft_doc.push_feature(
            "SchaftExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_main_id,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        let base_out = shaft_doc.rebuild(0.25);
        assert!(!base_out.has_errors());
        let cyl_face = base_out
            .mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && !f.is_internal)
            .expect("shaft outer cylinder face");
        let cyl_sig = FaceSignature::from(cyl_face);

        shaft_doc.push_feature(
            "Raendel_RGE",
            FeatureKind::Knurl {
                face_id: cyl_face.id,
                face_signature: Some(cyl_sig.clone()),
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                pattern: KnurlPattern::DiamondRGE,
                pitch_mm: 1.0,
                length_mm: 12.0,
                offset_mm: 2.0,
                depth_mm: 0.35,
                modeled_3d: true,
            },
        );
        shaft_doc.push_feature(
            "Einstich_DIN76",
            FeatureKind::Groove {
                face_id: cyl_face.id,
                face_signature: Some(cyl_sig),
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                offset_mm: 8.0,
                width_mm: 3.0,
                depth_mm: 1.5,
                is_internal: false,
            },
        );
        let out_kg = shaft_doc.rebuild(0.3);
        assert!(
            !out_kg.has_errors(),
            "knurl + groove rebuild failed: {:?}",
            out_kg.diagnostics
        );
        assert!(out_kg.mass_props.volume_mm3 < base_out.mass_props.volume_mm3 - 50.0);
        assert_eq!(out_kg.detected_knurls.len(), 1);
        assert_eq!(out_kg.detected_knurls[0].callout, "RGE 1,0 DIN 82");

        // 2. External M8x1.25 3D helical thread on Ø8 mm × 16 mm stud
        let mut bolt_doc = PartDocument::empty("ExternalM8Bolt");
        let mut sk_bolt = Sketch2D::new();
        sk_bolt.add_circle(0.0, 0.0, 4.0, false);
        let sk_bolt_id = bolt_doc.push_feature(
            "BolzenD8",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                plane_feature_id: None,
                sketch: sk_bolt,
            },
        );
        bolt_doc.push_feature(
            "BolzenExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_bolt_id,
                depth_mm: 16.0,
                symmetric: false,
                reverse: false,
            },
        );
        let bolt_base = bolt_doc.rebuild(0.25);
        let bolt_cyl = bolt_base
            .mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && !f.is_internal)
            .expect("bolt cylinder");
        bolt_doc.push_feature(
            "Aussengewinde_M8",
            FeatureKind::Thread {
                face_id: bolt_cyl.id,
                face_signature: Some(FaceSignature::from(bolt_cyl)),
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                x_mm: 0.0,
                y_mm: 0.0,
                designation: "M8".to_string(),
                nominal_dia_mm: 8.0,
                pitch_mm: 1.25,
                length_mm: 10.0,
                through_all: false,
                is_internal: false,
                left_hand: false,
                modeled_3d: true,
                add_chamfer_lead: false,
            },
        );
        let bolt_out = bolt_doc.rebuild(0.3);
        assert!(
            !bolt_out.has_errors(),
            "external 3D M8 thread failed: {:?}",
            bolt_out.diagnostics
        );
        assert!(bolt_out.mass_props.volume_mm3 < bolt_base.mass_props.volume_mm3 - 5.0);
        assert!(bolt_out.detected_threads.iter().any(|t| {
            t.designation == "M8"
                && !t.is_internal
                && t.modeled_3d
                && t.source == ThreadDetectionSource::ExplicitFeature
        }));

        // 3. Block with threaded HoleWizard (M8 internal 3D helical thread + 90° countersink)
        let mut block_doc = PartDocument::empty("ThreadedHoleBlock");
        let mut sk_blk = Sketch2D::new();
        sk_blk.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
        let sk_blk_id = block_doc.push_feature(
            "BlockSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_blk,
            },
        );
        block_doc.push_feature(
            "BlockExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_blk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let blk_base = block_doc.rebuild(0.25);
        block_doc.push_feature(
            "Gewindebohrung_M8",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 0.0,
                y_mm: 0.0,
                diameter_mm: 8.0, // auto-resolves to DIN 336 core drill Ø6.8 mm!
                depth_mm: 14.0,
                through_all: false,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: Some("M8".to_string()),
                countersink_dia_mm: 10.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: true,
            },
        );
        let blk_out = block_doc.rebuild(0.3);
        assert!(
            !blk_out.has_errors(),
            "threaded HoleWizard with 3D thread + countersink failed: {:?}",
            blk_out.diagnostics
        );
        assert!(blk_out.mass_props.volume_mm3 < blk_base.mass_props.volume_mm3 - 400.0);
        let hw_thread = blk_out
            .detected_threads
            .iter()
            .find(|t| {
                t.designation == "M8"
                    && t.is_internal
                    && t.modeled_3d
                    && t.source == ThreadDetectionSource::ExplicitFeature
            })
            .expect("explicit M8 internal thread from HoleWizard must be reported");
        assert!((hw_thread.core_dia_mm - 6.8).abs() < 1e-6);
        assert!((hw_thread.pitch_mm - 1.25).abs() < 1e-6);
    }

    #[test]
    fn expanded_material_library_properties_and_aliases() {
        assert_eq!(MaterialKind::ALL.len(), 11);
        for mat in MaterialKind::ALL {
            assert!(!mat.name().is_empty());
            assert!(mat.density_g_cm3() > 0.5 && mat.density_g_cm3() < 20.0);
            assert!(mat.youngs_modulus_mpa() > 10.0);
            assert!(mat.poissons_ratio() > 0.0 && mat.poissons_ratio() < 0.5);
            assert!(mat.yield_strength_mpa() > 0.0);
            let c = mat.base_color();
            assert!(c.iter().all(|&v| (0.0..=1.0).contains(&v)));
            // Serde JSON round-trip
            let json_str = serde_json::to_string(&mat).unwrap();
            let roundtrip: MaterialKind = serde_json::from_str(&json_str).unwrap();
            assert_eq!(roundtrip, mat);
        }

        // Exact property verification for the 5 new high-performance materials
        assert!((MaterialKind::CarbonFiberCFRP.density_g_cm3() - 1.58).abs() < 1e-9);
        assert!((MaterialKind::CarbonFiberCFRP.youngs_modulus_mpa() - 70_000.0).abs() < 1e-9);
        assert!((MaterialKind::CarbonFiberCFRP.poissons_ratio() - 0.30).abs() < 1e-9);
        assert!((MaterialKind::CarbonFiberCFRP.yield_strength_mpa() - 600.0).abs() < 1e-9);

        assert!((MaterialKind::Inconel718.density_g_cm3() - 8.19).abs() < 1e-9);
        assert!((MaterialKind::Inconel718.youngs_modulus_mpa() - 205_000.0).abs() < 1e-9);
        assert!((MaterialKind::Inconel718.poissons_ratio() - 0.29).abs() < 1e-9);
        assert!((MaterialKind::Inconel718.yield_strength_mpa() - 1_035.0).abs() < 1e-9);

        assert!((MaterialKind::MagnesiumAZ91D.density_g_cm3() - 1.81).abs() < 1e-9);
        assert!((MaterialKind::MagnesiumAZ91D.youngs_modulus_mpa() - 45_000.0).abs() < 1e-9);
        assert!((MaterialKind::MagnesiumAZ91D.poissons_ratio() - 0.35).abs() < 1e-9);
        assert!((MaterialKind::MagnesiumAZ91D.yield_strength_mpa() - 160.0).abs() < 1e-9);

        assert!((MaterialKind::CarbonCeramicCCMR.density_g_cm3() - 2.45).abs() < 1e-9);
        assert!((MaterialKind::CarbonCeramicCCMR.youngs_modulus_mpa() - 180_000.0).abs() < 1e-9);
        assert!((MaterialKind::CarbonCeramicCCMR.poissons_ratio() - 0.20).abs() < 1e-9);
        assert!((MaterialKind::CarbonCeramicCCMR.yield_strength_mpa() - 350.0).abs() < 1e-9);

        assert!((MaterialKind::RubberMotorsport.density_g_cm3() - 1.15).abs() < 1e-9);
        assert!((MaterialKind::RubberMotorsport.youngs_modulus_mpa() - 50.0).abs() < 1e-9);
        assert!((MaterialKind::RubberMotorsport.poissons_ratio() - 0.48).abs() < 1e-9);
        assert!((MaterialKind::RubberMotorsport.yield_strength_mpa() - 25.0).abs() < 1e-9);

        // String alias parsing & serde alias deserialization
        let alias_cases = [
            ("42CrMo4", MaterialKind::AlloySteel42CrMo4),
            ("6061", MaterialKind::Aluminum6061),
            ("304", MaterialKind::Stainless304),
            ("Ti6Al4V", MaterialKind::TitaniumTi6Al4V),
            ("Brass", MaterialKind::BrassCuZn39Pb3),
            ("POM", MaterialKind::PomDelrin),
            ("CFRP", MaterialKind::CarbonFiberCFRP),
            ("Carbon", MaterialKind::CarbonFiberCFRP),
            ("CarbonFiber", MaterialKind::CarbonFiberCFRP),
            ("CarbonFiberCFRP", MaterialKind::CarbonFiberCFRP),
            ("Inconel", MaterialKind::Inconel718),
            ("Inconel718", MaterialKind::Inconel718),
            ("IN718", MaterialKind::Inconel718),
            ("Magnesium", MaterialKind::MagnesiumAZ91D),
            ("AZ91D", MaterialKind::MagnesiumAZ91D),
            ("MagnesiumAZ91D", MaterialKind::MagnesiumAZ91D),
            ("CCMR", MaterialKind::CarbonCeramicCCMR),
            ("CarbonCeramic", MaterialKind::CarbonCeramicCCMR),
            ("CarbonCeramicCCMR", MaterialKind::CarbonCeramicCCMR),
            ("Rubber", MaterialKind::RubberMotorsport),
            ("Gummi", MaterialKind::RubberMotorsport),
            ("RubberMotorsport", MaterialKind::RubberMotorsport),
        ];
        for (alias, expected) in alias_cases {
            assert_eq!(
                MaterialKind::from_str_alias(alias),
                Some(expected),
                "alias '{}' failed from_str_alias",
                alias
            );
        }
        assert_eq!(MaterialKind::from_str_alias("Unobtainium"), None);

        // Serde alias support in JSON (.hcad files)
        assert_eq!(
            serde_json::from_str::<MaterialKind>("\"CFRP\"").unwrap(),
            MaterialKind::CarbonFiberCFRP
        );
        assert_eq!(
            serde_json::from_str::<MaterialKind>("\"IN718\"").unwrap(),
            MaterialKind::Inconel718
        );
        assert_eq!(
            serde_json::from_str::<MaterialKind>("\"AZ91D\"").unwrap(),
            MaterialKind::MagnesiumAZ91D
        );
        assert_eq!(
            serde_json::from_str::<MaterialKind>("\"CCMR\"").unwrap(),
            MaterialKind::CarbonCeramicCCMR
        );
        assert_eq!(
            serde_json::from_str::<MaterialKind>("\"Rubber\"").unwrap(),
            MaterialKind::RubberMotorsport
        );
    }

    #[test]
    fn nested_concentric_circles_extrude_boss_creates_hollow_tube() {
        let mut doc = PartDocument::empty("HollowTubeSingleSketch");
        let mut sk = Sketch2D::new();
        sk.add_circle(0.0, 0.0, 40.0, false); // OD 80 mm
        sk.add_circle(0.0, 0.0, 25.0, false); // ID 50 mm (nested hole!)
        let sk_id = doc.push_feature(
            "SkizzeRohr",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "AustragenRohr",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out = doc.rebuild(0.2);
        assert!(!out.has_errors(), "diags: {:?}", out.diagnostics);
        let expected_vol = std::f64::consts::PI * (40.0_f64.powi(2) - 25.0_f64.powi(2)) * 30.0;
        assert!(
            (out.mass_props.volume_mm3 - expected_vol).abs() < 25.0,
            "nested concentric sketch must extrude as hollow tube (expected {expected_vol:.1} mm³, got {:.1} mm³)",
            out.mass_props.volume_mm3
        );
    }

    #[test]
    fn tnp_max_score_cutoff_routes_deleted_topology_to_missing() {
        let mut doc = PartDocument::empty("TnpCutoffTest");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sk_id = doc.push_feature(
            "SkizzeBlock",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Block",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let base_out = doc.rebuild(0.2);
        let base_vol = base_out.mass_props.volume_mm3;

        // Fabricate a deleted edge signature far away (midpoint at [200, 200, 200])
        let distant_edge_sig = EdgeSignature {
            midpoint: [200.0, 200.0, 200.0],
            length_mm: 20.0,
            is_circular: false,
            radius_mm: 0.0,
            curve_type: Some(CurveKind::Line),
            tangent: Some([0.0, 1.0, 0.0]),
            ..Default::default()
        };
        let fillet_id = doc.push_feature(
            "VerrundungGeloescht",
            FeatureKind::Fillet {
                edge_ids: vec![999],
                edge_signatures: vec![distant_edge_sig],
                radius_mm: 2.0,
            },
        );
        let out = doc.rebuild(0.2);
        assert!(
            out.diagnostics
                .iter()
                .any(|d| d.feature_id == fillet_id && d.code == DiagCode::MissingReference),
            "deleted distant edge must emit MissingReference instead of filleting unrelated edge: {:?}",
            out.diagnostics
        );
        assert!(
            (out.mass_props.volume_mm3 - base_vol).abs() < 1e-2,
            "solid must remain unmodified when target edge is missing"
        );

        // Also verify internal vs external cylinder signatures never cross-match
        let ext_cyl_sig = FaceSignature {
            centroid: [0.0, 10.0, 0.0],
            normal: [0.0, 1.0, 0.0],
            is_planar: false,
            is_cylindrical: true,
            radius_mm: 10.0,
            surface_type: Some(SurfaceKind::Cylinder),
            is_internal: Some(false),
            ..Default::default()
        };
        let mut fake_mesh = RenderMesh::default();
        fake_mesh.faces.push(hainbuch_kernel::FaceInfo {
            id: 7,
            area_mm2: 1256.0,
            centroid: [0.0, 10.0, 0.0],
            normal: [0.0, 1.0, 0.0],
            is_planar: false,
            is_cylindrical: true,
            is_internal: true, // internal bore!
            radius_mm: 10.0,
            axis_origin: [0.0, 0.0, 0.0],
            surface_type: SurfaceKind::Cylinder,
            bbox_min: [-10.0, 0.0, -10.0],
            bbox_max: [10.0, 20.0, 10.0],
            adjacency_hash: 0,
        });
        let res = resolve_faces(&fake_mesh, &[7], &[ext_cyl_sig]);
        assert!(res.ids.is_empty() && res.missing == vec![0]);
    }

    #[test]
    fn dag_suppression_cascade_and_rollback_decrement_and_validation() {
        // 1. DAG suppression_cascade preserves original topological parent on intermediate boss
        let mut doc = PartDocument::empty("DagCascadeTest");
        let mut sk1 = Sketch2D::new();
        sk1.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
        let s1 = doc.push_feature(
            "Sk1",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        let _b1 = doc.push_feature(
            "Boss1",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut sk2 = Sketch2D::new();
        sk2.add_circle(0.0, 0.0, 15.0, false);
        let s2 = doc.push_feature(
            "Sk2",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 10.0),
                plane_feature_id: None,
                sketch: sk2,
            },
        );
        let b2 = doc.push_feature(
            "Boss2",
            FeatureKind::ExtrudeBoss {
                sketch_id: s2,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut sk_face = Sketch2D::new();
        sk_face.add_circle(0.0, 0.0, 5.0, false);
        let sof = doc.push_feature(
            "SkizzeAufBoss2",
            FeatureKind::SketchOnFace {
                face_id: 1,
                face_signature: FaceSignature::default(),
                fallback_plane: PlaneRef::new(BasePlane::Top, 30.0),
                sketch: sk_face,
            },
        );
        let cut = doc.push_feature(
            "CutAufBoss2",
            FeatureKind::ExtrudeCut {
                sketch_id: sof,
                depth_mm: 5.0,
                through_all: false,
                symmetric: false,
                reverse: false,
            },
        );
        let cascade = DependencyGraph::suppression_cascade(&doc.features, b2);
        assert!(
            cascade.contains(&sof),
            "SketchOnFace must cascade with Boss2: {cascade:?}"
        );
        assert!(
            cascade.contains(&cut),
            "ExtrudeCut must cascade with SketchOnFace: {cascade:?}"
        );

        // 2. delete_feature_checked decrements rollback_count when deleting before bar
        let extra = doc.push_feature(
            "RefPt",
            FeatureKind::RefPoint {
                position: [1.0, 2.0, 3.0],
            },
        );
        doc.rollback_count = Some(doc.features.len());
        let prev_rc = doc.rollback_count.unwrap();
        doc.delete_feature_checked(extra).unwrap();
        assert_eq!(doc.rollback_count, Some(prev_rc - 1));

        // 3. PlaneRef NaN, BooleanCombine::Cut without base body, LinearPattern spacing=0
        let mut bad = PartDocument::empty("BadInputs");
        let bad_sk = bad.push_feature(
            "NanPlaneSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, f64::NAN),
                plane_feature_id: None,
                sketch: Sketch2D::new(),
            },
        );
        let mut sk_ok = Sketch2D::new();
        sk_ok.add_circle(0.0, 0.0, 10.0, false);
        let ok_sk = bad.push_feature(
            "OkSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_ok,
            },
        );
        let bad_bool = bad.push_feature(
            "CutNoBase",
            FeatureKind::BooleanCombine {
                op: BooleanOp::Cut,
                secondary_sketch_id: ok_sk,
                depth_mm: 10.0,
                symmetric: false,
            },
        );
        let bad_lp = bad.push_feature(
            "ZeroSpacingLP",
            FeatureKind::LinearPattern {
                count_x: 3,
                spacing_x_mm: 0.0,
                count_z: 1,
                spacing_z_mm: 0.0,
            },
        );
        let out = bad.rebuild(0.2);
        assert!(out
            .diagnostics
            .iter()
            .any(|d| d.feature_id == bad_sk && d.code == DiagCode::InvalidParameter));
        assert!(out
            .diagnostics
            .iter()
            .any(|d| d.feature_id == bad_bool && d.code == DiagCode::NoBaseBody));
        assert!(out
            .diagnostics
            .iter()
            .any(|d| d.feature_id == bad_lp && d.code == DiagCode::InvalidParameter));
    }

    #[test]
    fn rebuild_profiler_records_feature_timings_cache_hits_and_geometry_audit() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let mut cache = RebuildCache::default();

        // First cold incremental rebuild: all features evaluated live
        let out1 = doc.rebuild_incremental(&mut cache, 0.3);
        assert!(
            !out1.has_errors(),
            "cold rebuild errors: {:?}",
            out1.diagnostics
        );
        assert_eq!(out1.feature_timings.len(), doc.features.len());
        assert!(out1.feature_timings.iter().all(|t| !t.from_cache));
        assert!(out1.feature_timings.last().unwrap().face_count > 0);
        assert!(out1.feature_timings.last().unwrap().edge_count > 0);

        let audit = out1
            .geometry_audit
            .as_ref()
            .expect("rebuild must populate geometry_audit");
        assert!(
            audit.is_valid,
            "sample flange audit failed: {:?}",
            audit.issues
        );
        assert_eq!(audit.solid_count, 1);
        assert_eq!(audit.open_shell_count, 0);

        // Modify only the final fillet radius -> prefix features must be reused from cache
        doc.set_parameter("Verrundung_R", "0.8", "mm", "Edited fillet");
        let out2 = doc.rebuild_incremental(&mut cache, 0.3);
        assert!(
            !out2.has_errors(),
            "warm rebuild errors: {:?}",
            out2.diagnostics
        );
        assert_eq!(out2.feature_timings.len(), doc.features.len());
        assert!(out2.reused_features >= doc.features.len() - 1);
        assert!(out2.feature_timings[0].from_cache);
        assert!(!out2.feature_timings.last().unwrap().from_cache);
        assert!(out2.geometry_audit.as_ref().expect("audit").is_valid);
    }

    #[test]
    fn direct_edit_delete_face_move_face_split_face_and_deep_heal_in_document() {
        let mut doc = PartDocument::empty("DirectEditTest");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sk_id = doc.push_feature(
            "SkizzeBasis",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let boss_id = doc.push_feature(
            "BasisBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let hole_id = doc.push_feature(
            "Durchgangsbohrung",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 20.0),
                x_mm: 10.0,
                y_mm: 0.0,
                diameter_mm: 8.0,
                depth_mm: 20.0,
                through_all: true,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                thread_designation: None,
                modeled_thread_3d: false,
            },
        );

        let base_out = doc.rebuild(0.2);
        assert!(
            !base_out.has_errors(),
            "base rebuild errors: {:?}",
            base_out.diagnostics
        );
        let expected_hole_vol = 40.0 * 40.0 * 20.0 - std::f64::consts::PI * 16.0 * 20.0;
        assert!(
            (base_out.mass_props.volume_mm3 - expected_hole_vol).abs() < 20.0,
            "base volume mismatch: got {}, expected {}",
            base_out.mass_props.volume_mm3,
            expected_hole_vol
        );

        // 1. MoveFace: push top planar face (+Y) by +5 mm
        let top_face = base_out
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9 && f.centroid[1] > 19.0)
            .expect("top face must exist");
        let move_id =
            doc.add_move_face("FlaecheVerschieben", top_face.id, 5.0, Some(&base_out.mesh));
        assert_eq!(
            doc.feature(move_id).unwrap().kind.kind_label(),
            "Flaeche verschieben"
        );
        let after_move = doc.rebuild(0.2);
        assert!(
            !after_move.has_errors(),
            "move_face rebuild errors: {:?}",
            after_move.diagnostics
        );
        let expected_moved_vol = 40.0 * 40.0 * 25.0 - std::f64::consts::PI * 16.0 * 25.0;
        assert!(
            after_move.mass_props.volume_mm3 > base_out.mass_props.volume_mm3 + 5000.0,
            "MoveFace +5 mm must increase volume: before={}, after={}",
            base_out.mass_props.volume_mm3,
            after_move.mass_props.volume_mm3
        );
        assert!(
            (after_move.mass_props.volume_mm3 - expected_moved_vol).abs() < 25.0,
            "MoveFace volume mismatch: got {}, expected {}",
            after_move.mass_props.volume_mm3,
            expected_moved_vol
        );

        // 2. SplitFace: split the moved top face along Right plane (X = 0)
        let moved_top = after_move
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9 && f.centroid[1] > 24.0)
            .expect("moved top face must exist");
        let faces_before_split = after_move.mass_props.num_faces;
        let split_id = doc.add_split_face(
            "FlaecheTeilen",
            moved_top.id,
            PlaneRef::new(BasePlane::Right, 0.0),
            Some(&after_move.mesh),
        );
        assert_eq!(
            doc.feature(split_id).unwrap().kind.kind_label(),
            "Flaeche teilen"
        );
        let after_split = doc.rebuild(0.2);
        assert!(
            !after_split.has_errors(),
            "split_face rebuild errors: {:?}",
            after_split.diagnostics
        );
        assert_eq!(
            after_split.mass_props.num_faces,
            faces_before_split + 1,
            "SplitFace must add exactly 1 face"
        );
        assert!(
            (after_split.mass_props.volume_mm3 - after_move.mass_props.volume_mm3).abs() < 5.0,
            "SplitFace must preserve solid volume"
        );

        // 3. DeleteFace: remove the internal through-hole cylinder face(s) -> restores full 40x40x25 block volume
        let hole_cyl_ids: Vec<u32> = after_split
            .mesh
            .faces
            .iter()
            .filter(|f| f.is_cylindrical && f.is_internal)
            .map(|f| f.id)
            .collect();
        assert!(
            !hole_cyl_ids.is_empty(),
            "internal hole cylinder face(s) must exist"
        );
        let del_id = doc.add_delete_face("BohrungEntfernen", hole_cyl_ids, Some(&after_split.mesh));
        assert_eq!(
            doc.feature(del_id).unwrap().kind.kind_label(),
            "Flaeche loeschen"
        );
        let after_delete = doc.rebuild(0.2);
        assert!(
            !after_delete.has_errors(),
            "delete_face rebuild errors: {:?}",
            after_delete.diagnostics
        );
        let expected_full_vol = 40.0 * 40.0 * 25.0;
        assert!(
            (after_delete.mass_props.volume_mm3 - expected_full_vol).abs() < 25.0,
            "DeleteFace on through-hole must restore full box volume: got {}, expected {}",
            after_delete.mass_props.volume_mm3,
            expected_full_vol
        );

        // 4. DeepHeal: run multi-stage healing pipeline
        let heal_id = doc.add_deep_heal("GeometrieHeilen");
        assert_eq!(
            doc.feature(heal_id).unwrap().kind.kind_label(),
            "Geometrie heilen"
        );
        let after_heal = doc.rebuild(0.2);
        assert!(
            !after_heal.has_errors(),
            "deep_heal rebuild errors: {:?}",
            after_heal.diagnostics
        );
        let heal_rep = after_heal
            .last_heal_report
            .as_ref()
            .expect("DeepHeal must populate last_heal_report");
        assert!(heal_rep.is_valid_after);
        assert!(
            (after_heal.mass_props.volume_mm3 - expected_full_vol).abs() < 25.0,
            "DeepHeal must preserve valid volume"
        );

        // Verify DAG parent wiring
        let dag = doc.dependency_graph();
        assert!(dag.parents_of(move_id).contains(&hole_id));
        assert!(dag.parents_of(split_id).contains(&move_id));
        assert!(dag.parents_of(del_id).contains(&split_id));
        assert!(dag.parents_of(heal_id).contains(&del_id));
        assert!(dag.parents_of(hole_id).contains(&boss_id));

        // 5. Rollback before DeleteFace -> hole returns!
        doc.rollback_count = Some(5); // Sketch, Boss, Hole, MoveFace, SplitFace
        let rolled = doc.rebuild(0.2);
        assert!(!rolled.has_errors());
        assert!(
            (rolled.mass_props.volume_mm3 - expected_moved_vol).abs() < 25.0,
            "rollback before DeleteFace must restore the hole"
        );
        doc.rollback_count = None;

        // 6. .hcad JSON serialization roundtrip
        let json = serde_json::to_string(&doc).expect("serialize .hcad");
        let reloaded: PartDocument = serde_json::from_str(&json).expect("deserialize .hcad");
        let reloaded_out = reloaded.rebuild(0.2);
        assert!(
            !reloaded_out.has_errors(),
            "reloaded rebuild errors: {:?}",
            reloaded_out.diagnostics
        );
        assert!(
            (reloaded_out.mass_props.volume_mm3 - expected_full_vol).abs() < 25.0,
            "reloaded volume mismatch"
        );
        assert!(reloaded_out.last_heal_report.is_some());

        // 7. Strict error diagnostics: invalid MoveFace offset & missing FaceSignature
        let mut err_doc = doc.clone();
        let bad_move = err_doc.add_move_face("ZeroMove", 1, 0.0, None);
        let bad_del = err_doc.push_feature(
            "MissingDel",
            FeatureKind::DeleteFace {
                face_ids: vec![1],
                face_signatures: vec![FaceSignature {
                    centroid: [5000.0, 5000.0, 5000.0],
                    normal: [0.0, 1.0, 0.0],
                    is_planar: true,
                    surface_type: Some(SurfaceKind::Sphere),
                    ..Default::default()
                }],
            },
        );
        let err_out = err_doc.rebuild(0.2);
        assert!(err_out
            .diagnostics
            .iter()
            .any(|d| d.feature_id == bad_move && d.code == DiagCode::InvalidParameter));
        assert!(err_out
            .diagnostics
            .iter()
            .any(|d| d.feature_id == bad_del && d.code == DiagCode::MissingReference));
    }

    #[test]
    fn face_signature_adjacency_hash_breaks_ties_deterministically() {
        let face_a = hainbuch_kernel::FaceInfo {
            id: 11,
            area_mm2: 400.0,
            centroid: [0.0, 20.0, 0.0],
            normal: [0.0, 1.0, 0.0],
            is_planar: true,
            is_cylindrical: false,
            is_internal: false,
            radius_mm: 0.0,
            axis_origin: [0.0, 0.0, 0.0],
            surface_type: SurfaceKind::Plane,
            bbox_min: [-10.0, 20.0, -10.0],
            bbox_max: [10.0, 20.0, 10.0],
            adjacency_hash: 0x1111_2222_3333_4444,
        };
        let face_b = hainbuch_kernel::FaceInfo {
            id: 22,
            adjacency_hash: 0x9999_8888_7777_6666,
            ..face_a.clone()
        };

        let sig_a = FaceSignature::from(&face_a);
        assert_eq!(sig_a.adjacency_hash, 0x1111_2222_3333_4444);

        let sig_b = FaceSignature::from(&face_b);
        assert_eq!(sig_b.adjacency_hash, 0x9999_8888_7777_6666);

        let mut mesh = RenderMesh::default();
        mesh.faces.push(face_a.clone());
        mesh.faces.push(face_b);

        // Even with identical geometry, adjacency_hash deterministically selects face_a
        let res_a = resolve_faces(&mesh, &[999], &[sig_a]);
        assert_eq!(res_a.ids, vec![11]);
        assert!(res_a.ambiguous.is_empty());
        assert!(res_a.missing.is_empty());

        // And sig_b deterministically selects face_b
        let res_b = resolve_faces(&mesh, &[999], &[sig_b]);
        assert_eq!(res_b.ids, vec![22]);
        assert!(res_b.ambiguous.is_empty());
        assert!(res_b.missing.is_empty());

        // When both faces share the exact same adjacency_hash too, ambiguity is still reported
        let mut tie_mesh = RenderMesh::default();
        tie_mesh.faces.push(face_a.clone());
        tie_mesh.faces.push(hainbuch_kernel::FaceInfo {
            id: 33,
            ..face_a.clone()
        });
        let res_tie = resolve_faces(&tie_mesh, &[11], &[FaceSignature::from(&face_a)]);
        assert!(res_tie.ids.is_empty());
        assert_eq!(res_tie.ambiguous, vec![0]);
    }

    #[test]
    fn imported_cad_dispatches_iges_brep_and_stl_with_fingerprint_cache() {
        let bx = BrepSolid::make_box([30.0, 20.0, 15.0], [0.0, 0.0, 0.0]).expect("box");
        let expected_vol = bx.mass_properties().volume_mm3;

        let iges_path = std::env::temp_dir().join("hainbuch_core_v45_import.iges");
        let brep_path = std::env::temp_dir().join("hainbuch_core_v45_import.brep");
        let stl_path = std::env::temp_dir().join("hainbuch_core_v45_import.stl");
        bx.export_iges(&iges_path).expect("export iges");
        bx.export_brep(&brep_path).expect("export brep");
        bx.export_stl(&stl_path, 0.1).expect("export stl");

        for (label, path) in [
            ("IGES", &iges_path),
            ("BREP", &brep_path),
            ("STL", &stl_path),
        ] {
            let mut doc = PartDocument::empty(format!("Import_{label}"));
            doc.push_feature(
                format!("Import_{label}"),
                FeatureKind::ImportedStep { path: path.clone() },
            );
            let mut cache = RebuildCache::default();
            let out1 = doc.rebuild_incremental(&mut cache, 0.25);
            assert!(
                !out1.has_errors(),
                "{label} import produced diagnostics: {:?}",
                out1.diagnostics
            );
            let vol = out1.mass_props.volume_mm3;
            assert!(
                (vol - expected_vol).abs() / expected_vol < 1e-3,
                "{label} volume mismatch: expected={expected_vol}, got={vol}"
            );
            // Second cached rebuild should be a 100% cache hit via SHA-256 file fingerprint
            let out2 = doc.rebuild_incremental(&mut cache, 0.25);
            assert!(out2.feature_timings.iter().all(|t| t.from_cache));
        }

        let _ = std::fs::remove_file(&iges_path);
        let _ = std::fs::remove_file(&brep_path);
        let _ = std::fs::remove_file(&stl_path);
    }

    #[test]
    fn wave4_config_baseline_reset_prevents_override_leakage() {
        let mut doc = PartDocument::empty("ConfigResetTest");
        doc.parameters.push(GlobalParameter::new("D", "20"));
        doc.parameters.push(GlobalParameter::new("L", "100"));

        // Add two partial configurations: A overrides only D, B overrides only L
        let mut ov_a = HashMap::new();
        ov_a.insert("D".to_string(), "35".to_string());
        doc.configurations.push(PartConfiguration {
            name: "CfgA".into(),
            suppressed_features: Vec::new(),
            parameter_overrides: ov_a,
            material_override: None,
        });
        let mut ov_b = HashMap::new();
        ov_b.insert("L".to_string(), "180".to_string());
        doc.configurations.push(PartConfiguration {
            name: "CfgB".into(),
            suppressed_features: Vec::new(),
            parameter_overrides: ov_b,
            material_override: None,
        });

        assert!(doc.activate_configuration("CfgA"));
        assert_eq!(
            doc.parameters.iter().find(|p| p.name == "D").unwrap().expr,
            "35"
        );
        assert_eq!(
            doc.parameters.iter().find(|p| p.name == "L").unwrap().expr,
            "100"
        );

        // Switching to CfgB must cleanly reset D back to baseline "20" (no leak from CfgA!)
        assert!(doc.activate_configuration("CfgB"));
        assert_eq!(
            doc.parameters.iter().find(|p| p.name == "D").unwrap().expr,
            "20",
            "D leaked from CfgA into CfgB!"
        );
        assert_eq!(
            doc.parameters.iter().find(|p| p.name == "L").unwrap().expr,
            "180"
        );

        // Backward compatibility: legacy JSON without config_baseline_parameters deserializes cleanly
        let mut val = serde_json::to_value(&doc).unwrap();
        val.as_object_mut()
            .unwrap()
            .remove("config_baseline_parameters");
        let legacy: PartDocument = serde_json::from_value(val).unwrap();
        assert!(legacy.config_baseline_parameters.is_empty());
    }

    #[test]
    fn wave4_mirrored_and_patterned_thread_knurl_callouts_and_sweep_cutter_extension() {
        // 1. Part with M8 RH thread + RBL knurl mirrored (fuse: true) -> RH + LH threads & RBL + RBR knurls
        let mut doc = PartDocument::empty("MirrorThreadKnurl");
        let mut sk = Sketch2D::new();
        sk.add_circle(25.0, 0.0, 12.0, false);
        let sk_id = doc.push_feature(
            "SkBoss",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Boss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "M8Gewinde",
            FeatureKind::HoleWizard {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 25.0,
                y_mm: 0.0,
                diameter_mm: 6.8,
                depth_mm: 20.0,
                through_all: false,
                counterbore_dia_mm: 0.0,
                counterbore_depth_mm: 0.0,
                thread_designation: Some("M8".into()),
                countersink_dia_mm: 0.0,
                countersink_angle_deg: 90.0,
                modeled_thread_3d: false,
            },
        );
        doc.push_feature(
            "LinksRaendel",
            FeatureKind::Knurl {
                face_id: 0,
                face_signature: None,
                plane: PlaneRef::new(BasePlane::Top, 5.0),
                pattern: KnurlPattern::LeftRBL,
                pitch_mm: 0.8,
                length_mm: 15.0,
                offset_mm: 0.0,
                depth_mm: 0.3,
                modeled_3d: false,
            },
        );
        doc.push_feature(
            "Spiegeln",
            FeatureKind::MirrorBody {
                plane: PlaneRef::new(BasePlane::Right, 0.0),
                fuse: true,
            },
        );

        let out = doc.rebuild(0.35);
        assert!(!out.has_errors(), "mirror errors: {:?}", out.diagnostics);

        let (resolved_threads, resolved_knurls) =
            collect_resolved_explicit_threads_and_knurls(&doc, &out.mesh);
        assert_eq!(resolved_threads.len(), 2);
        assert!(
            resolved_threads
                .iter()
                .any(|t| !t.left_hand && t.designation == "M8"),
            "expected original RH M8, got: {:?}",
            resolved_threads
        );
        assert!(
            resolved_threads
                .iter()
                .any(|t| t.left_hand && t.designation == "M8 LH" && t.label_de.contains("LH")),
            "expected mirrored LH M8 with updated callout, got: {:?}",
            resolved_threads
        );
        assert_eq!(resolved_knurls.len(), 2);
        assert!(resolved_knurls
            .iter()
            .any(|k| k.callout == "RBL 0,8 DIN 82"));
        assert!(resolved_knurls
            .iter()
            .any(|k| k.callout == "RBR 0,8 DIN 82"));

        // 2. Sweep cutter spine extension prevents coplanar entry/exit membrane slivers
        let extended = extend_sweep_cutter_spine(&[[0.0, 0.0, 0.0], [0.0, 20.0, 0.0]], 0.5);
        assert!((extended[0][1] - (-0.5)).abs() < 1e-9);
        assert!((extended[1][1] - 20.5).abs() < 1e-9);

        let mut sw_doc = PartDocument::empty("SweepCutSliverGuard");
        let mut sk_blk = Sketch2D::new();
        sk_blk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sk_blk_id = sw_doc.push_feature(
            "SkBlk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_blk,
            },
        );
        sw_doc.push_feature(
            "Block",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_blk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        sw_doc.push_feature(
            "ThroughPipeCut",
            FeatureKind::SweepPipe {
                spine_points: vec![[0.0, 0.0, 0.0], [0.0, 20.0, 0.0]],
                spine_sketch_3d_id: None,
                outer_dia_mm: 10.0,
                wall_mm: 0.0,
                cut: true,
            },
        );
        let sw_out = sw_doc.rebuild(0.35);
        assert!(
            !sw_out.has_errors(),
            "sweep cut errors: {:?}",
            sw_out.diagnostics
        );
        let expected_vol = 40.0 * 40.0 * 20.0 - std::f64::consts::PI * 25.0 * 20.0;
        assert!(
            (sw_out.mass_props.volume_mm3 - expected_vol).abs() < 50.0,
            "expected clean through channel vol ~{expected_vol:.1}, got {:.1}",
            sw_out.mass_props.volume_mm3
        );
    }

    #[test]
    fn v481_thread_parameter_bindings_midpoint_and_config_material_empty_baseline_restore() {
        // 1. collect_resolved_explicit_threads_and_knurls applies parameter_bindings & emits midpoint
        let mut doc = PartDocument::empty("ParamThreadMidpoint");
        doc.set_parameter("TH_DIA", "12.0", "mm", "");
        doc.set_parameter("TH_PITCH", "1.75", "mm", "");
        doc.set_parameter("TH_LEN", "20.0", "mm", "");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 50.0, 50.0, false);
        let sk_id = doc.push_feature(
            "Sk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Blk",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 40.0,
                symmetric: false,
                reverse: false,
            },
        );
        // Horizontal thread on Front plane offset=5.0 (+Z normal), starting at Z=5.0 with bound length=20.0
        // => threaded axial interval is Z=[5.0, 25.0], so midpoint MUST be Z=15.0!
        let th_id = doc.push_feature(
            "ParamThread",
            FeatureKind::Thread {
                face_id: 0,
                face_signature: None,
                plane: PlaneRef::new(BasePlane::Front, 5.0),
                x_mm: 0.0,
                y_mm: 20.0,
                designation: "M8".into(),
                nominal_dia_mm: 8.0,
                pitch_mm: 1.25,
                length_mm: 10.0,
                through_all: false,
                is_internal: true,
                left_hand: false,
                modeled_3d: false,
                add_chamfer_lead: false,
            },
        );
        doc.bind_parameter(th_id, "nominal_dia_mm", "TH_DIA");
        doc.bind_parameter(th_id, "pitch_mm", "TH_PITCH");
        doc.bind_parameter(th_id, "length_mm", "TH_LEN");

        let out = doc.rebuild(0.35);
        assert!(!out.has_errors(), "rebuild errors: {:?}", out.diagnostics);
        let (threads, _) = collect_resolved_explicit_threads_and_knurls(&doc, &out.mesh);
        assert_eq!(threads.len(), 1);
        let th = &threads[0];
        assert!(
            (th.nominal_dia_mm - 12.0).abs() < 1e-6,
            "bound nominal_dia_mm must be 12.0, got {}",
            th.nominal_dia_mm
        );
        assert!(
            (th.pitch_mm - 1.75).abs() < 1e-6,
            "bound pitch_mm must be 1.75, got {}",
            th.pitch_mm
        );
        assert!(
            (th.length_mm - 20.0).abs() < 1e-6,
            "bound length_mm must be 20.0, got {}",
            th.length_mm
        );
        assert!(
            (th.axis_origin[2] - 15.0).abs() < 1e-6,
            "thread axis_origin must be at axial midpoint Z=15.0 (not entry Z=5.0), got {:?}",
            th.axis_origin
        );

        // 2. activate_configuration restores baseline material AND resets empty baseline parameters cleanly
        let mut cfg_doc = PartDocument::empty("EmptyBaselineConfigTest");
        cfg_doc.material = MaterialKind::Aluminum6061;
        assert!(cfg_doc.parameters.is_empty());
        cfg_doc.configurations.push(PartConfiguration {
            name: "TitaniumOverride".into(),
            suppressed_features: Vec::new(),
            parameter_overrides: HashMap::from([("TEMP_P".into(), "42.0".into())]),
            material_override: Some(MaterialKind::TitaniumTi6Al4V),
        });
        cfg_doc.configurations.push(PartConfiguration {
            name: "DefaultNoOverrides".into(),
            suppressed_features: Vec::new(),
            parameter_overrides: HashMap::new(),
            material_override: None,
        });
        assert!(cfg_doc.activate_configuration("TitaniumOverride"));
        assert_eq!(cfg_doc.material, MaterialKind::TitaniumTi6Al4V);
        assert_eq!(cfg_doc.parameters.len(), 1);

        assert!(cfg_doc.activate_configuration("DefaultNoOverrides"));
        assert_eq!(
            cfg_doc.material,
            MaterialKind::Aluminum6061,
            "baseline material must be restored when target config has material_override=None"
        );
        assert!(
            cfg_doc.parameters.is_empty(),
            "empty baseline parameters must be restored cleanly without leaking TEMP_P: {:?}",
            cfg_doc.parameters
        );
    }

    #[test]
    fn v500_ellipse_and_bspline_extrude_produce_exact_solids() {
        // 1. Analytical Ellipse Extrude (rotated 30°) + exact volume PI * rx * ry * h
        let rx = 25.0_f64;
        let ry = 14.0_f64;
        let h = 18.0_f64;
        let mut doc_el = PartDocument::empty("V500_EllipseExtrude");
        let mut sk_el = Sketch2D::new();
        sk_el
            .add_ellipse(0.0, 0.0, rx, ry, 30.0_f64.to_radians(), false)
            .expect("valid ellipse");
        let sk_el_id = doc_el.push_feature(
            "SkizzeEllipse",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_el,
            },
        );
        doc_el.push_feature(
            "AustragenEllipse",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_el_id,
                depth_mm: h,
                symmetric: false,
                reverse: false,
            },
        );
        let out_el = doc_el.rebuild(0.25);
        assert!(
            !out_el.has_errors(),
            "ellipse extrude errors: {:?}",
            out_el.diagnostics
        );
        assert!(out_el.solid.is_some());
        let expected_el_vol = std::f64::consts::PI * rx * ry * h;
        let rel_err = (out_el.mass_props.volume_mm3 - expected_el_vol).abs() / expected_el_vol;
        assert!(
            rel_err < 1e-3,
            "ellipse extrude volume {:.3} vs exact {:.3} (rel_err {:.5})",
            out_el.mass_props.volume_mm3,
            expected_el_vol,
            rel_err
        );

        // Also verify Ellipse ExtrudeCut (negative/reverse direction) subtracts cleanly
        let mut sk_cut = Sketch2D::new();
        sk_cut
            .add_ellipse(0.0, 0.0, 10.0, 6.0, 0.0, false)
            .expect("valid inner ellipse");
        let sk_cut_id = doc_el.push_feature(
            "SkizzeEllipseCut",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_cut,
            },
        );
        doc_el.push_feature(
            "SchnittEllipse",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_cut_id,
                depth_mm: h,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );
        let out_cut = doc_el.rebuild(0.25);
        assert!(
            !out_cut.has_errors(),
            "ellipse cut errors: {:?}",
            out_cut.diagnostics
        );
        let expected_cut_vol = expected_el_vol - std::f64::consts::PI * 10.0 * 6.0 * h;
        let cut_rel_err =
            (out_cut.mass_props.volume_mm3 - expected_cut_vol).abs() / expected_cut_vol;
        assert!(
            cut_rel_err < 2e-3,
            "ellipse cut volume {:.3} vs exact {:.3}",
            out_cut.mass_props.volume_mm3,
            expected_cut_vol
        );

        // 2. Analytical Closed B-Spline Extrude + RevolveBoss compatibility + JSON roundtrip
        let mut doc_sp = PartDocument::empty("V500_BSplineExtrude");
        let mut sk_sp = Sketch2D::new();
        sk_sp
            .add_spline(
                &[
                    [20.0, 0.0],
                    [10.0, 18.0],
                    [-14.0, 14.0],
                    [-20.0, -4.0],
                    [-6.0, -18.0],
                    [14.0, -14.0],
                ],
                true,
                false,
            )
            .expect("valid closed spline");
        let sk_sp_id = doc_sp.push_feature(
            "SkizzeBSpline",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_sp,
            },
        );
        doc_sp.push_feature(
            "AustragenBSpline",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_sp_id,
                depth_mm: 15.0,
                symmetric: true,
                reverse: false,
            },
        );
        let out_sp = doc_sp.rebuild(0.25);
        assert!(
            !out_sp.has_errors(),
            "bspline extrude errors: {:?}",
            out_sp.diagnostics
        );
        assert!(out_sp.solid.is_some());
        assert!(
            out_sp.mass_props.volume_mm3 > 8_000.0 && out_sp.mass_props.volume_mm3 < 30_000.0,
            "unexpected closed B-Spline volume: {}",
            out_sp.mass_props.volume_mm3
        );

        // .hcad JSON roundtrip preserves Ellipse and B-Spline features cleanly
        let json_el = serde_json::to_string(&doc_el).expect("serialize ellipse doc");
        let round_el = PartDocument::from_json_str(&json_el).expect("deserialize ellipse doc");
        assert_eq!(round_el.features.len(), doc_el.features.len());
        let json_sp = serde_json::to_string(&doc_sp).expect("serialize bspline doc");
        let round_sp = PartDocument::from_json_str(&json_sp).expect("deserialize bspline doc");
        assert_eq!(round_sp.features.len(), doc_sp.features.len());
    }

    #[test]
    fn v500_sketch3d_helix_sweep_pipe_builds_valid_3d_spring_and_dag() {
        let mut doc = PartDocument::empty("V500_HelixSpring3D");
        let mut s3d = Sketch3D::new();
        let radius_mm = 12.0_f64;
        let pitch_mm = 8.0_f64;
        let turns = 2.5_f64;
        s3d.add_helix(
            [0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            radius_mm,
            pitch_mm,
            turns,
            true,
        )
        .expect("valid helix");
        let expected_len = s3d.total_length_mm();
        let s3d_id = doc.add_sketch_3d("3D-Skizze1 (Schraubenfeder)", s3d);

        let s3d_node = doc.feature(s3d_id).expect("sketch3d node");
        assert_eq!(s3d_node.kind.kind_label(), "3D-Skizze");
        assert_eq!(s3d_node.icon(), "[3D]");

        let wire_dia = 3.0_f64;
        let sweep_id = doc.push_feature(
            "Rohraustragung1 (Feder)",
            FeatureKind::SweepPipe {
                spine_points: Vec::new(),
                spine_sketch_3d_id: Some(s3d_id),
                outer_dia_mm: wire_dia,
                wall_mm: 0.0,
                cut: false,
            },
        );

        let out = doc.rebuild(0.35);
        assert!(
            !out.has_errors(),
            "sketch3d helix sweep errors: {:?}",
            out.diagnostics
        );
        assert!(out.solid.is_some());
        let wire_r = wire_dia * 0.5;
        let approx_vol = std::f64::consts::PI * wire_r * wire_r * expected_len;
        let rel_err = (out.mass_props.volume_mm3 - approx_vol).abs() / approx_vol;
        assert!(
            rel_err < 0.12,
            "helical spring volume {:.1} vs approx {:.1} (rel_err {:.3})",
            out.mass_props.volume_mm3,
            approx_vol,
            rel_err
        );

        // Verify DAG wiring: parents, children, can_delete, can_move, suppression_cascade
        let dag = doc.dependency_graph();
        assert!(
            dag.parents_of(sweep_id).contains(&s3d_id),
            "SweepPipe must depend on Sketch3D parent in DAG"
        );
        assert!(
            dag.children_of(s3d_id).contains(&sweep_id),
            "Sketch3D must list SweepPipe as DAG child"
        );
        assert!(
            DependencyGraph::can_delete(&doc.features, s3d_id).is_err(),
            "deleting referenced Sketch3D must be blocked"
        );
        assert!(
            DependencyGraph::can_move(&doc.features, sweep_id, 0).is_err(),
            "moving SweepPipe before its Sketch3D must be blocked"
        );
        let cascade = DependencyGraph::suppression_cascade(&doc.features, s3d_id);
        assert!(
            cascade.contains(&sweep_id),
            "suppressing Sketch3D must cascade to SweepPipe: {cascade:?}"
        );

        // Verify JSON roundtrip + backward compatibility for legacy SweepPipe without spine_sketch_3d_id
        let json_str = serde_json::to_string(&doc).expect("serialize spring doc");
        let parsed = PartDocument::from_json_str(&json_str).expect("deserialize spring doc");
        assert_eq!(parsed.features.len(), 2);

        let legacy_sweep_json = r#"{
            "SweepPipe": {
                "spine_points": [[0.0, 0.0, 0.0], [0.0, 20.0, 0.0]],
                "outer_dia_mm": 6.0,
                "wall_mm": 0.0,
                "cut": false
            }
        }"#;
        let legacy_kind: FeatureKind =
            serde_json::from_str(legacy_sweep_json).expect("legacy SweepPipe JSON must parse");
        assert!(matches!(
            legacy_kind,
            FeatureKind::SweepPipe {
                spine_sketch_3d_id: None,
                ..
            }
        ));

        // Verify SweepProfile with Sketch3D smooth 3D spline rail + elliptical 2D cross-section
        let mut doc_sp = PartDocument::empty("V500_SweepProfile3DSpline");
        let mut sk_prof = Sketch2D::new();
        sk_prof
            .add_ellipse(0.0, 0.0, 4.0, 2.5, 0.0, false)
            .expect("valid ellipse profile");
        let sk_prof_id = doc_sp.push_feature(
            "SkizzeProfil",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                plane_feature_id: None,
                sketch: sk_prof,
            },
        );
        let mut rail = Sketch3D::new();
        rail.add_spline(
            &[
                [0.0, 0.0, 0.0],
                [0.0, 20.0, 8.0],
                [0.0, 40.0, -4.0],
                [0.0, 60.0, 0.0],
            ],
            false,
            false,
        )
        .expect("valid 3D spline rail");
        let rail_id = doc_sp.add_sketch_3d("3D-Leitkurve", rail);
        let sp_id = doc_sp.push_feature(
            "ProfilSweep3D",
            FeatureKind::SweepProfile {
                sketch_id: sk_prof_id,
                spine_points: Vec::new(),
                spine_sketch_3d_id: Some(rail_id),
                cut: false,
            },
        );
        let out_sp = doc_sp.rebuild(0.35);
        assert!(
            !out_sp.has_errors(),
            "sweep_profile 3D spline errors: {:?}",
            out_sp.diagnostics
        );
        assert!(out_sp.solid.is_some());
        assert!(out_sp.mass_props.volume_mm3 > 1_000.0);
        let dag_sp = doc_sp.dependency_graph();
        assert!(dag_sp.parents_of(sp_id).contains(&sk_prof_id));
        assert!(dag_sp.parents_of(sp_id).contains(&rail_id));
        assert!(DependencyGraph::can_delete(&doc_sp.features, rail_id).is_err());
    }

    #[test]
    fn v500_wave_a_sheet_metal_text_engrave_thicken_and_fill_patch_rebuild_and_roundtrip() {
        // 1. SheetMetal parametric feature + .hcad JSON roundtrip
        let mut sm_doc = PartDocument::empty("V500_Blechteil");
        let sm_part = crate::sheet_metal::SheetMetalPart::sample_bracket();
        let sm_id = sm_doc.add_sheet_metal("Blech-U-Winkel", sm_part);
        assert_eq!(sm_doc.feature(sm_id).unwrap().kind.kind_label(), "Blech");
        assert_eq!(sm_doc.feature(sm_id).unwrap().icon(), "[BL]");
        let sm_out = sm_doc.rebuild(0.35);
        assert!(
            !sm_out.has_errors(),
            "SheetMetal rebuild errors: {:?}",
            sm_out.diagnostics
        );
        let sm_vol = sm_out.mass_props.volume_mm3;
        assert!(
            sm_vol > 10_000.0,
            "expected SheetMetal volume > 10000, got {sm_vol}"
        );
        let sm_json = serde_json::to_string(&sm_doc).expect("serialize SheetMetal .hcad");
        let sm_rt: PartDocument =
            serde_json::from_str(&sm_json).expect("deserialize SheetMetal .hcad");
        let sm_rt_out = sm_rt.rebuild(0.35);
        assert!(!sm_rt_out.has_errors());
        assert!((sm_rt_out.mass_props.volume_mm3 - sm_vol).abs() < 1e-2);

        // 2. TextEngrave ("HAINBUCH-5") emboss & engrave + DAG plane_feature_id + NoBaseBody check
        let mut no_base = PartDocument::empty("V500_TextNoBase");
        no_base.add_text_engrave(
            "GravurOhneKoerper",
            "HAINBUCH-5",
            PlaneRef::new(BasePlane::Top, 0.0),
            None,
            None,
            8.0,
            1.0,
            1.2,
            false,
            None,
        );
        let no_base_out = no_base.rebuild(0.35);
        assert!(
            no_base_out
                .diagnostics
                .iter()
                .any(|d| d.code == DiagCode::NoBaseBody),
            "TextEngrave without base body must emit NoBaseBody"
        );

        let mut tx_doc = PartDocument::empty("V500_TextEngrave");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 120.0, 40.0, false);
        let sk_id = tx_doc.push_feature(
            "SkizzeBasis",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        tx_doc.push_feature(
            "Basisplatte",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 12.0,
                symmetric: false,
                reverse: false,
            },
        );
        let base_out = tx_doc.rebuild(0.35);
        assert!(!base_out.has_errors());
        let base_vol = base_out.mass_props.volume_mm3;

        let ref_plane_id = tx_doc.push_feature(
            "Gravurebene",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 12.0),
                visible: true,
                definition: Some(RefPlaneDef::OffsetAngle {
                    parent_plane_id: None,
                    base: BasePlane::Top,
                    offset_mm: 12.0,
                    angle_deg: 0.0,
                    angle_v_deg: 0.0,
                }),
            },
        );

        // Emboss "HAINBUCH-5" on top ref plane
        let mut emboss_doc = tx_doc.clone();
        let emboss_id = emboss_doc.add_text_engrave(
            "Praegung1",
            "HAINBUCH-5",
            PlaneRef::new(BasePlane::Top, 12.0),
            Some(ref_plane_id),
            None,
            8.0,
            1.5,
            1.2,
            true,
            None,
        );
        assert_eq!(
            emboss_doc.feature(emboss_id).unwrap().kind.kind_label(),
            "3D-Gravur"
        );
        assert_eq!(emboss_doc.feature(emboss_id).unwrap().icon(), "[TX]");
        // DAG must track plane_feature_id dependency
        let tx_dag = emboss_doc.dependency_graph();
        assert!(tx_dag.parents_of(emboss_id).contains(&ref_plane_id));
        assert!(DependencyGraph::can_delete(&emboss_doc.features, ref_plane_id).is_err());
        assert!(
            DependencyGraph::suppression_cascade(&emboss_doc.features, ref_plane_id)
                .contains(&emboss_id)
        );

        let emboss_out = emboss_doc.rebuild(0.35);
        assert!(
            !emboss_out.has_errors(),
            "TextEngrave emboss errors: {:?}",
            emboss_out.diagnostics
        );
        assert!(
            emboss_out.mass_props.volume_mm3 > base_vol + 10.0,
            "emboss must increase volume: base={base_vol}, got={}",
            emboss_out.mass_props.volume_mm3
        );
        let emboss_json = serde_json::to_string(&emboss_doc).expect("serialize TextEngrave .hcad");
        let emboss_rt: PartDocument =
            serde_json::from_str(&emboss_json).expect("deserialize TextEngrave .hcad");
        let emboss_rt_out = emboss_rt.rebuild(0.35);
        assert!(!emboss_rt_out.has_errors());
        assert!(
            (emboss_rt_out.mass_props.volume_mm3 - emboss_out.mass_props.volume_mm3).abs() < 1.0
        );

        // Engrave (cut) "HAINBUCH-5" using planar top face signature
        let top_face = base_out
            .mesh
            .faces
            .iter()
            .find(|f| f.surface_type == SurfaceKind::Plane && f.normal[1] > 0.9)
            .expect("top planar face");
        let mut engrave_doc = tx_doc.clone();
        engrave_doc.add_text_engrave(
            "Gravur1",
            "HAINBUCH-5",
            PlaneRef::new(BasePlane::Top, 12.0),
            None,
            Some(top_face.id),
            8.0,
            1.5,
            1.2,
            false,
            Some(&base_out.mesh),
        );
        let engrave_out = engrave_doc.rebuild(0.35);
        assert!(
            !engrave_out.has_errors(),
            "TextEngrave cut errors: {:?}",
            engrave_out.diagnostics
        );
        assert!(
            engrave_out.mass_props.volume_mm3 < base_vol - 10.0,
            "engrave must decrease volume: base={base_vol}, got={}",
            engrave_out.mass_props.volume_mm3
        );

        // 3. ThickenSurface + .hcad JSON roundtrip
        let mut thick_doc = tx_doc.clone();
        let thick_id = thick_doc.add_thicken_surface(
            "Aufdicken1",
            top_face.id,
            4.0,
            false,
            Some(&base_out.mesh),
        );
        assert_eq!(
            thick_doc.feature(thick_id).unwrap().kind.kind_label(),
            "Flaeche aufdicken"
        );
        assert_eq!(thick_doc.feature(thick_id).unwrap().icon(), "[TH]");
        let thick_out = thick_doc.rebuild(0.35);
        assert!(
            !thick_out.has_errors(),
            "ThickenSurface errors: {:?}",
            thick_out.diagnostics
        );
        // 120 * 40 * 4 = 19_200 mm^3
        assert!(
            (thick_out.mass_props.volume_mm3 - 19_200.0).abs() < 50.0,
            "expected ~19200 mm^3, got {}",
            thick_out.mass_props.volume_mm3
        );
        let thick_json = serde_json::to_string(&thick_doc).expect("serialize ThickenSurface .hcad");
        let thick_rt: PartDocument =
            serde_json::from_str(&thick_json).expect("deserialize ThickenSurface .hcad");
        assert!(!thick_rt.rebuild(0.35).has_errors());

        // 4. FillPatch + .hcad JSON roundtrip
        let mut fill_doc = PartDocument::empty("V500_FillPatch");
        let fill_id = fill_doc.add_fill_patch(
            "FlaecheFuellen1",
            vec![
                [0.0, 0.0, 0.0],
                [50.0, 0.0, 0.0],
                [50.0, 0.0, 30.0],
                [0.0, 0.0, 30.0],
            ],
            3.0,
        );
        assert_eq!(
            fill_doc.feature(fill_id).unwrap().kind.kind_label(),
            "Flaeche fuellen"
        );
        assert_eq!(fill_doc.feature(fill_id).unwrap().icon(), "[FP]");
        let fill_out = fill_doc.rebuild(0.35);
        assert!(
            !fill_out.has_errors(),
            "FillPatch errors: {:?}",
            fill_out.diagnostics
        );
        // 50 * 30 * 3 = 4_500 mm^3
        assert!(
            (fill_out.mass_props.volume_mm3 - 4_500.0).abs() < 50.0,
            "expected ~4500 mm^3, got {}",
            fill_out.mass_props.volume_mm3
        );
        let fill_json = serde_json::to_string(&fill_doc).expect("serialize FillPatch .hcad");
        let fill_rt: PartDocument =
            serde_json::from_str(&fill_json).expect("deserialize FillPatch .hcad");
        assert!(!fill_rt.rebuild(0.35).has_errors());
    }
}
