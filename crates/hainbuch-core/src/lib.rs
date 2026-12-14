//! Parametric feature tree, rollback bar, material library, undo/redo, and .hcad persistence.

use hainbuch_kernel::{
    BrepSolid, EdgeInfo, FaceInfo, KernelError, MassProperties, PlaneFrame, RenderMesh,
};
pub use hainbuch_kernel::KernelErrorCode;
use hainbuch_sketch::{ClosedProfile2D, Sketch2D, SolveReport, SolveStatus, WireSegment2D};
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

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BasePlane {
    Front,
    Top,
    Right,
}

impl BasePlane {
    pub fn label(self) -> &'static str {
        match self {
            BasePlane::Front => "Ebene Vorne",
            BasePlane::Top => "Ebene Oben",
            BasePlane::Right => "Ebene Rechts",
        }
    }

    pub fn frame(self) -> PlaneFrame {
        match self {
            BasePlane::Front => PlaneFrame::front(),
            BasePlane::Top => PlaneFrame::top(),
            BasePlane::Right => PlaneFrame::right(),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PlaneRef {
    pub base: BasePlane,
    pub offset_mm: f64,
}

impl PlaneRef {
    pub fn new(base: BasePlane, offset_mm: f64) -> Self {
        Self { base, offset_mm }
    }

    pub fn to_frame(self) -> PlaneFrame {
        self.base.frame().offset(self.offset_mm)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum MaterialKind {
    AlloySteel42CrMo4,
    Aluminum6061,
    Stainless304,
    TitaniumTi6Al4V,
    BrassCuZn39Pb3,
    PomDelrin,
}

impl MaterialKind {
    pub const ALL: [MaterialKind; 6] = [
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::Aluminum6061,
        MaterialKind::Stainless304,
        MaterialKind::TitaniumTi6Al4V,
        MaterialKind::BrassCuZn39Pb3,
        MaterialKind::PomDelrin,
    ];

    pub fn name(self) -> &'static str {
        match self {
            MaterialKind::AlloySteel42CrMo4 => "Vergütungsstahl 42CrMo4 (7,85 g/cm³)",
            MaterialKind::Aluminum6061 => "Aluminium 6061-T6 (2,70 g/cm³)",
            MaterialKind::Stainless304 => "Edelstahl 1.4301 / V2A (8,00 g/cm³)",
            MaterialKind::TitaniumTi6Al4V => "Titan Ti-6Al-4V (4,43 g/cm³)",
            MaterialKind::BrassCuZn39Pb3 => "Messing CuZn39Pb3 (8,47 g/cm³)",
            MaterialKind::PomDelrin => "POM-C Delrin (1,41 g/cm³)",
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
        }
    }
}

/// Persistent geometric/topological signature for an edge so targeted Fillets & Chamfers
/// survive upstream parametric sketch/depth edits even when OCCT renumbers raw edge indices.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EdgeSignature {
    pub midpoint: [f32; 3],
    pub length_mm: f64,
    pub is_circular: bool,
    pub radius_mm: f64,
}

impl From<&EdgeInfo> for EdgeSignature {
    fn from(e: &EdgeInfo) -> Self {
        Self {
            midpoint: e.midpoint,
            length_mm: e.length_mm,
            is_circular: e.is_circular,
            radius_mm: e.radius_mm,
        }
    }
}

/// Persistent geometric/topological signature for a face so targeted Shell openings
/// survive upstream edits.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FaceSignature {
    pub centroid: [f32; 3],
    pub normal: [f32; 3],
    pub is_planar: bool,
    pub is_cylindrical: bool,
    pub radius_mm: f64,
}

impl From<&FaceInfo> for FaceSignature {
    fn from(f: &FaceInfo) -> Self {
        Self {
            centroid: f.centroid,
            normal: f.normal,
            is_planar: f.is_planar,
            is_cylindrical: f.is_cylindrical,
            radius_mm: f.radius_mm,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub enum FeatureKind {
    Sketch {
        plane: PlaneRef,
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
        spine_points: Vec<[f64; 3]>,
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
        count: u32,
        total_angle_deg: f64,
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
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FeatureNode {
    pub id: FeatureId,
    pub name: String,
    pub suppressed: bool,
    pub kind: FeatureKind,
}

impl FeatureNode {
    pub fn icon(&self) -> &'static str {
        match &self.kind {
            FeatureKind::Sketch { .. } => "[S]",
            FeatureKind::ExtrudeBoss { .. } => "[+]",
            FeatureKind::ExtrudeCut { .. } => "[-]",
            FeatureKind::HoleWizard { .. } => "[O]",
            FeatureKind::CircularHolePattern { .. } => "[*]",
            FeatureKind::Fillet { .. } => "[R]",
            FeatureKind::Chamfer { .. } => "[F]",
            FeatureKind::Shell { .. } => "[W]",
            FeatureKind::LoftConic { .. } => "[L]",
            FeatureKind::RevolveBoss { .. } => "[↻]",
            FeatureKind::MirrorBody { .. } => "[⇄]",
            FeatureKind::SweepPipe { .. } => "[∿]",
            FeatureKind::Draft { .. } => "[∠]",
            FeatureKind::LinearPattern { .. } => "[▦]",
            FeatureKind::CircularBodyPattern { .. } => "[◎]",
            FeatureKind::Rib { .. } => "[⊥]",
            FeatureKind::MultiSketchLoft { .. } => "[⟐]",
            FeatureKind::ImportedStep { .. } => "[I]",
        }
    }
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

pub struct RebuildOutput {
    pub solid: Option<BrepSolid>,
    pub mesh: RenderMesh,
    pub mass_props: MassProperties,
    pub mass_grams: f64,
    pub diagnostics: Vec<FeatureDiagnostic>,
    pub sketch_reports: HashMap<FeatureId, SolveReport>,
    pub elapsed_ms: f64,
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
            next_id: 1,
        }
    }

    /// Creates a realistic parametric Hainbuch precision clamping flange on launch.
    pub fn sample_hainbuch_flange() -> Self {
        let mut doc = Self::empty("Hainbuch_Spannflansch_DN110");
        doc.material = MaterialKind::AlloySteel42CrMo4;

        // 1. Base Flange Sketch (Ø110 mm on Top Plane)
        let mut sk_base = Sketch2D::new();
        sk_base.add_circle(0.0, 0.0, 55.0, false);
        let sk_base_id = doc.push_feature(
            "Skizze1 (Grundflansch Ø110)",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                sketch: sk_base,
            },
        );

        doc.push_feature(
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
                sketch: sk_hub,
            },
        );

        doc.push_feature(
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
        doc.push_feature(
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
        doc.push_feature(
            "Verrundung1 (R1,0 mm)",
            FeatureKind::Fillet {
                edge_ids: Vec::new(),
                edge_signatures: Vec::new(),
                radius_mm: 1.0,
            },
        );

        doc
    }

    pub fn push_feature(&mut self, name: impl Into<String>, kind: FeatureKind) -> FeatureId {
        let id = self.next_id;
        self.next_id += 1;
        self.features.push(FeatureNode {
            id,
            name: name.into(),
            suppressed: false,
            kind,
        });
        id
    }

    pub fn feature(&self, id: FeatureId) -> Option<&FeatureNode> {
        self.features.iter().find(|f| f.id == id)
    }

    pub fn feature_mut(&mut self, id: FeatureId) -> Option<&mut FeatureNode> {
        self.features.iter_mut().find(|f| f.id == id)
    }

    pub fn save_to_file(&self, path: &Path) -> Result<(), CoreError> {
        let mut out = self.clone();
        out.schema_version = CURRENT_SCHEMA_VERSION;
        let json = serde_json::to_string_pretty(&out)?;
        std::fs::write(path, json)?;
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
        self.schema_version = CURRENT_SCHEMA_VERSION;
        Ok(())
    }

    /// Evaluates the feature tree sequentially through OpenCASCADE up to the rollback bar.
    pub fn rebuild(&self, linear_deflection: f64) -> RebuildOutput {
        let t0 = Instant::now();
        let limit = self
            .rollback_count
            .unwrap_or(self.features.len())
            .min(self.features.len());

        let mut sketches: HashMap<FeatureId, (PlaneFrame, Vec<ClosedProfile2D>)> = HashMap::new();
        let mut failed_sketches: HashSet<FeatureId> = HashSet::new();
        let mut sketch_reports: HashMap<FeatureId, SolveReport> = HashMap::new();
        let mut current_solid: Option<BrepSolid> = None;
        let mut diagnostics = Vec::new();
        let mut last_evaluated_id: Option<FeatureId> = None;

        for feat in &self.features[..limit] {
            if feat.suppressed {
                continue;
            }
            last_evaluated_id = Some(feat.id);
            match &feat.kind {
                FeatureKind::Sketch { plane, sketch } => {
                    let mut sk = sketch.clone();
                    let report = sk.solve();
                    let status = report.status;
                    let redundant = report.redundant_equations;
                    let max_res = report.max_residual;
                    let conflicts = report.conflicting_constraints.clone();
                    sketch_reports.insert(feat.id, report);

                    match status {
                        SolveStatus::Inconsistent => {
                            let cids: Vec<String> =
                                conflicts.iter().map(|c| format!("#{c}")).collect();
                            diagnostics.push(FeatureDiagnostic::error(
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
                            failed_sketches.insert(feat.id);
                        }
                        SolveStatus::NotConverged => {
                            diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::SketchNotConverged,
                                format!(
                                    "Skizzen-Solver nicht konvergiert (Restfehler {:.4})",
                                    max_res
                                ),
                            ));
                            failed_sketches.insert(feat.id);
                        }
                        SolveStatus::OverDefined => {
                            diagnostics.push(FeatureDiagnostic::warning(
                                feat.id,
                                DiagCode::SketchRedundant,
                                format!(
                                    "Skizze enthält {} redundante Bedingung(en)",
                                    redundant
                                ),
                            ));
                            let profiles = sk.extract_profiles();
                            sketches.insert(feat.id, (plane.to_frame(), profiles));
                        }
                        SolveStatus::UnderDefined | SolveStatus::FullyDefined => {
                            let profiles = sk.extract_profiles();
                            sketches.insert(feat.id, (plane.to_frame(), profiles));
                        }
                    }
                }
                FeatureKind::ExtrudeBoss {
                    sketch_id,
                    depth_mm,
                    symmetric,
                    reverse,
                } => {
                    if *depth_mm <= 0.001 {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Austragungstiefe muss größer als 0,001 mm sein",
                        ));
                    } else if failed_sketches.contains(sketch_id) {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Skizze #{sketch_id} ist fehlerhaft – Feature übersprungen"),
                        ));
                    } else if let Some((frame, profiles)) = sketches.get(sketch_id) {
                        if profiles.is_empty() {
                            diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::NoClosedProfiles,
                                "Skizze enthält keine geschlossene Kontur",
                            ));
                        } else {
                            let depth = if *reverse { -*depth_mm } else { *depth_mm };
                            for prof in profiles {
                                match extrude_profile(*frame, prof, depth, *symmetric) {
                                    Ok(part) => {
                                        current_solid = match current_solid {
                                            None => Some(part),
                                            Some(prev) => match prev.fuse(&part) {
                                                Ok(fused) => Some(fused),
                                                Err(e) => {
                                                    diagnostics
                                                        .push(FeatureDiagnostic::kernel(feat.id, &e));
                                                    Some(prev)
                                                }
                                            },
                                        };
                                    }
                                    Err(e) => diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                }
                            }
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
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
                    if *depth_mm <= 0.001 && !*through_all {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Schnitttiefe muss größer als 0,001 mm sein",
                        ));
                    } else if failed_sketches.contains(sketch_id) {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Skizze #{sketch_id} ist fehlerhaft – Feature übersprungen"),
                        ));
                    } else if let Some((frame, profiles)) = sketches.get(sketch_id) {
                        if profiles.is_empty() {
                            diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::NoClosedProfiles,
                                "Skizze enthält keine geschlossene Kontur",
                            ));
                        } else if let Some(base) = current_solid.take() {
                            let effective_depth = if *through_all { 500.0 } else { *depth_mm };
                            let depth = if *reverse {
                                -effective_depth
                            } else {
                                effective_depth
                            };
                            let sym = *symmetric || *through_all;
                            let mut acc = base;
                            for prof in profiles {
                                match extrude_profile(*frame, prof, depth, sym) {
                                    Ok(tool) => match acc.cut(&tool) {
                                        Ok(cut_res) => acc = cut_res,
                                        Err(e) => diagnostics
                                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                    },
                                    Err(e) => diagnostics
                                        .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                }
                            }
                            current_solid = Some(acc);
                        } else {
                            diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::NoBaseBody,
                                "Kein Grundkörper vorhanden",
                            ));
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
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
                } => {
                    if *diameter_mm <= 0.0 || (!*through_all && *depth_mm <= 0.001) {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Bohrungsdurchmesser und -tiefe müssen positiv sein",
                        ));
                    } else if let Some(base) = current_solid.take() {
                        let frame = plane.to_frame();
                        let r = (*diameter_mm * 0.5).max(0.2);
                        let d = if *through_all { 500.0 } else { *depth_mm };
                        let mut acc = base;
                        match BrepSolid::extrude_circle(frame, [*x_mm, *y_mm], r, d, *through_all) {
                            Ok(hole) => match acc.cut(&hole) {
                                Ok(res) => acc = res,
                                Err(e) => diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e)),
                            },
                            Err(e) => diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e)),
                        }
                        if *counterbore_dia_mm > *diameter_mm && *counterbore_depth_mm > 0.05 {
                            match BrepSolid::extrude_circle(
                                frame,
                                [*x_mm, *y_mm],
                                *counterbore_dia_mm * 0.5,
                                *counterbore_depth_mm,
                                false,
                            ) {
                                Ok(cb) => match acc.cut(&cb) {
                                    Ok(res) => acc = res,
                                    Err(e) => {
                                        diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e))
                                    }
                                },
                                Err(e) => diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e)),
                            }
                        }
                        current_solid = Some(acc);
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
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
                    if *count == 0
                        || *hole_dia_mm <= 0.0
                        || (!*through_all && *depth_mm <= 0.001)
                    {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Lochkreis-Anzahl, Durchmesser und Tiefe müssen positiv sein",
                        ));
                    } else if let Some(base) = current_solid.take() {
                        let frame = plane.to_frame();
                        let bcr = bolt_circle_dia_mm * 0.5;
                        let hr = (*hole_dia_mm * 0.5).max(0.2);
                        let d = if *through_all { 500.0 } else { *depth_mm };
                        let n = *count;
                        let mut acc = base;
                        for i in 0..n {
                            let ang = (start_angle_deg + (i as f64) * 360.0 / (n as f64))
                                .to_radians();
                            let cx = bcr * ang.cos();
                            let cy = bcr * ang.sin();
                            match BrepSolid::extrude_circle(frame, [cx, cy], hr, d, *through_all) {
                                Ok(hole) => match acc.cut(&hole) {
                                    Ok(res) => acc = res,
                                    Err(e) => {
                                        diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e))
                                    }
                                },
                                Err(e) => diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e)),
                            }
                        }
                        current_solid = Some(acc);
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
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
                    if *radius_mm <= 0.0 {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Verrundungsradius muss größer als 0 sein",
                        ));
                    } else if let Some(base) = current_solid.take() {
                        let resolved = resolve_edge_targets(&base, edge_ids, edge_signatures);
                        match base.fillet(&resolved, *radius_mm) {
                            Ok(res) => current_solid = Some(res),
                            Err(e) => {
                                diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e));
                                current_solid = Some(base);
                            }
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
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
                    if *distance_mm <= 0.0 {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Fasenabstand muss größer als 0 sein",
                        ));
                    } else if let Some(base) = current_solid.take() {
                        let resolved = resolve_edge_targets(&base, edge_ids, edge_signatures);
                        match base.chamfer(&resolved, *distance_mm) {
                            Ok(res) => current_solid = Some(res),
                            Err(e) => {
                                diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e));
                                current_solid = Some(base);
                            }
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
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
                    if *thickness_mm <= 0.0 {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Wandstärke muss größer als 0 sein",
                        ));
                    } else if let Some(base) = current_solid.take() {
                        let resolved = resolve_face_targets(&base, remove_face_ids, face_signatures);
                        match base.shell(&resolved, *thickness_mm) {
                            Ok(res) => current_solid = Some(res),
                            Err(e) => {
                                diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e));
                                current_solid = Some(base);
                            }
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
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
                    let frame = plane.to_frame();
                    let heights = [0.0, *height_mm * 0.5, *height_mm];
                    let radii = [
                        (*bottom_dia_mm * 0.5).max(1.0),
                        (*mid_dia_mm * 0.5).max(1.0),
                        (*top_dia_mm * 0.5).max(1.0),
                    ];
                    match BrepSolid::loft_circles(frame, &heights, &radii, *ruled) {
                        Ok(part) => {
                            current_solid = match current_solid {
                                None => Some(part),
                                Some(prev) => match prev.fuse(&part) {
                                    Ok(fused) => Some(fused),
                                    Err(e) => {
                                        diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e));
                                        Some(prev)
                                    }
                                },
                            };
                        }
                        Err(e) => diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e)),
                    }
                }
                FeatureKind::RevolveBoss {
                    sketch_id,
                    angle_deg,
                } => {
                    if failed_sketches.contains(sketch_id) {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Skizze #{sketch_id} ist fehlerhaft – Feature übersprungen"),
                        ));
                    } else if let Some((frame, profiles)) = sketches.get(sketch_id) {
                        if profiles.is_empty() {
                            diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::NoClosedProfiles,
                                "Skizze enthält keine geschlossene Kontur",
                            ));
                        } else {
                            for prof in profiles {
                                if let ClosedProfile2D::Polygon { points, .. } = prof {
                                    // Revolve around the sketch plane's V-axis through origin
                                    match BrepSolid::revolve_polygon(
                                        *frame,
                                        points,
                                        frame.origin,
                                        frame.v_axis,
                                        *angle_deg,
                                    ) {
                                        Ok(part) => {
                                            current_solid = match current_solid {
                                                None => Some(part),
                                                Some(prev) => match prev.fuse(&part) {
                                                    Ok(fused) => Some(fused),
                                                    Err(e) => {
                                                        diagnostics.push(
                                                            FeatureDiagnostic::kernel(feat.id, &e),
                                                        );
                                                        Some(prev)
                                                    }
                                                },
                                            };
                                        }
                                        Err(e) => diagnostics
                                            .push(FeatureDiagnostic::kernel(feat.id, &e)),
                                    }
                                } else {
                                    diagnostics.push(FeatureDiagnostic::warning(
                                        feat.id,
                                        DiagCode::UnsupportedProfile,
                                        "Rotation unterstützt derzeit nur Polygon-Profile – Kontur übersprungen",
                                    ));
                                }
                            }
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::MissingReference,
                            format!("Referenzierte Skizze #{sketch_id} nicht gefunden"),
                        ));
                    }
                }
                FeatureKind::MirrorBody { plane, fuse } => {
                    if let Some(base) = current_solid.take() {
                        match base.mirror(plane.to_frame(), *fuse) {
                            Ok(res) => current_solid = Some(res),
                            Err(e) => {
                                diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e));
                                current_solid = Some(base);
                            }
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoBaseBody,
                            "Kein Grundkörper vorhanden",
                        ));
                    }
                }
                FeatureKind::SweepPipe {
                    spine_points,
                    outer_dia_mm,
                    wall_mm,
                    cut,
                } => {
                    if *outer_dia_mm <= 0.0 || spine_points.len() < 2 {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Sweep benötigt Außendurchmesser > 0 und mindestens 2 Leitkurven-Punkte",
                        ));
                    } else if *cut && current_solid.is_none() {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoBaseBody,
                            "Kein Grundkörper vorhanden",
                        ));
                    } else {
                        let r_out = (*outer_dia_mm * 0.5).max(0.5);
                        let r_in = if *wall_mm > 0.1 && *wall_mm < r_out - 0.15 {
                            r_out - *wall_mm
                        } else {
                            0.0
                        };
                        match BrepSolid::sweep_pipe(spine_points, r_out, r_in) {
                            Ok(pipe) => {
                                current_solid = match current_solid.take() {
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
                                                diagnostics
                                                    .push(FeatureDiagnostic::kernel(feat.id, &e));
                                                Some(prev)
                                            }
                                        }
                                    }
                                };
                            }
                            Err(e) => diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e)),
                        }
                    }
                }
                FeatureKind::Draft {
                    neutral_plane,
                    angle_deg,
                } => {
                    if let Some(base) = current_solid.take() {
                        match base.draft(neutral_plane.to_frame(), *angle_deg) {
                            Ok(res) => current_solid = Some(res),
                            Err(e) => {
                                diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e));
                                current_solid = Some(base);
                            }
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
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
                    if *count_x == 0 || *count_z == 0 {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Musteranzahl in X und Z muss mindestens 1 sein",
                        ));
                    } else if let Some(base) = current_solid.take() {
                        match base.linear_pattern(*count_x, *spacing_x_mm, *count_z, *spacing_z_mm)
                        {
                            Ok(res) => current_solid = Some(res),
                            Err(e) => {
                                diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e));
                                current_solid = Some(base);
                            }
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoBaseBody,
                            "Kein Grundkörper vorhanden",
                        ));
                    }
                }
                FeatureKind::CircularBodyPattern {
                    axis_plane,
                    count,
                    total_angle_deg,
                } => {
                    if *count == 0 {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Kreismuster-Anzahl muss mindestens 1 sein",
                        ));
                    } else if let Some(base) = current_solid.take() {
                        let f = axis_plane.to_frame();
                        match base.circular_pattern(f.origin, f.normal, *count, *total_angle_deg) {
                            Ok(res) => current_solid = Some(res),
                            Err(e) => {
                                diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e));
                                current_solid = Some(base);
                            }
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::NoBaseBody,
                            "Kein Grundkörper vorhanden",
                        ));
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
                    if len <= 0.5 || *thickness_mm <= 0.2 || *height_mm <= 0.2 {
                        diagnostics.push(FeatureDiagnostic::error(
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
                        match BrepSolid::extrude_polygon(plane.to_frame(), &poly, *height_mm, false)
                        {
                            Ok(rib) => {
                                current_solid = match current_solid.take() {
                                    None => Some(rib),
                                    Some(prev) => match prev.fuse(&rib) {
                                        Ok(fused) => Some(fused),
                                        Err(e) => {
                                            diagnostics
                                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                                            Some(prev)
                                        }
                                    },
                                };
                            }
                            Err(e) => diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e)),
                        }
                    }
                }
                FeatureKind::MultiSketchLoft { sketch_ids, ruled } => {
                    let mut sections: Vec<Vec<[f64; 3]>> = Vec::new();
                    for sid in sketch_ids {
                        if failed_sketches.contains(sid) {
                            diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Referenzierte Skizze #{sid} ist fehlerhaft – Feature übersprungen"),
                            ));
                        } else if let Some((frame, profs)) = sketches.get(sid) {
                            if profs.is_empty() {
                                diagnostics.push(FeatureDiagnostic::error(
                                    feat.id,
                                    DiagCode::NoClosedProfiles,
                                    format!("Skizze #{sid} enthält keine geschlossene Kontur"),
                                ));
                            } else if let Some(prof) = profs.first() {
                                let pts_2d: Vec<[f64; 2]> = match prof {
                                    ClosedProfile2D::Polygon { points, .. } => points.clone(),
                                    ClosedProfile2D::Circle { cx, cy, radius, .. } => {
                                        // Sample 16 points evenly so square-to-circle / polygon-to-circle lofts work cleanly
                                        (0..16)
                                            .map(|i| {
                                                let a = (i as f64) * std::f64::consts::TAU / 16.0;
                                                [cx + radius * a.cos(), cy + radius * a.sin()]
                                            })
                                            .collect()
                                    }
                                    ClosedProfile2D::WireLoop { segments, .. } => segments
                                        .iter()
                                        .map(|s| match *s {
                                            WireSegment2D::Line { start, .. }
                                            | WireSegment2D::Arc3Pt { start, .. } => start,
                                        })
                                        .collect(),
                                };
                                let pts_3d: Vec<[f64; 3]> = pts_2d
                                    .into_iter()
                                    .map(|[u, v]| frame.to_world(u, v).to_array())
                                    .collect();
                                if pts_3d.len() >= 3 {
                                    sections.push(pts_3d);
                                }
                            }
                        } else {
                            diagnostics.push(FeatureDiagnostic::error(
                                feat.id,
                                DiagCode::MissingReference,
                                format!("Referenzierte Skizze #{sid} nicht gefunden"),
                            ));
                        }
                    }
                    if sections.len() >= 2 {
                        match BrepSolid::loft_polygons(&sections, *ruled) {
                            Ok(loft) => {
                                current_solid = match current_solid.take() {
                                    None => Some(loft),
                                    Some(prev) => match prev.fuse(&loft) {
                                        Ok(fused) => Some(fused),
                                        Err(e) => {
                                            diagnostics
                                                .push(FeatureDiagnostic::kernel(feat.id, &e));
                                            Some(prev)
                                        }
                                    },
                                };
                            }
                            Err(e) => diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e)),
                        }
                    } else {
                        diagnostics.push(FeatureDiagnostic::error(
                            feat.id,
                            DiagCode::InvalidParameter,
                            "Multi-Loft benötigt mindestens 2 gültige Skizzen",
                        ));
                    }
                }
                FeatureKind::ImportedStep { path } => match BrepSolid::import_step(path) {
                    Ok(imported) => {
                        current_solid = match current_solid {
                            None => Some(imported),
                            Some(prev) => match prev.fuse(&imported) {
                                Ok(fused) => Some(fused),
                                Err(e) => {
                                    diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e));
                                    Some(prev)
                                }
                            },
                        };
                    }
                    Err(e) => diagnostics.push(FeatureDiagnostic::kernel(feat.id, &e)),
                },
            }
        }

        let (mesh, mass_props) = if let Some(ref solid) = current_solid {
            (
                solid.tessellate(linear_deflection, 0.25),
                solid.mass_properties(),
            )
        } else {
            (RenderMesh::default(), MassProperties::default())
        };

        if mass_props.num_solids > 1 {
            if let Some(fid) = last_evaluated_id {
                diagnostics.push(FeatureDiagnostic::warning(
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

        RebuildOutput {
            solid: current_solid,
            mesh,
            mass_props,
            mass_grams,
            diagnostics,
            sketch_reports,
            elapsed_ms: t0.elapsed().as_secs_f64() * 1000.0,
        }
    }
}

fn resolve_edge_targets(
    solid: &BrepSolid,
    raw_ids: &[u32],
    sigs: &[EdgeSignature],
) -> Vec<u32> {
    if sigs.is_empty() {
        return raw_ids.to_vec();
    }
    let mesh = solid.tessellate(0.5, 0.5);
    let mut out = Vec::with_capacity(sigs.len());
    for sig in sigs {
        let mut best_id = None;
        let mut best_score = f64::MAX;
        for e in &mesh.edges {
            if e.is_circular != sig.is_circular {
                continue;
            }
            let dx = (e.midpoint[0] - sig.midpoint[0]) as f64;
            let dy = (e.midpoint[1] - sig.midpoint[1]) as f64;
            let dz = (e.midpoint[2] - sig.midpoint[2]) as f64;
            let pos_dist = (dx * dx + dy * dy + dz * dz).sqrt();
            let rad_diff = (e.radius_mm - sig.radius_mm).abs();
            let len_diff = (e.length_mm - sig.length_mm).abs();
            let score = pos_dist + rad_diff * 0.5 + len_diff * 0.1;
            if score < best_score {
                best_score = score;
                best_id = Some(e.id);
            }
        }
        if let Some(id) = best_id {
            if !out.contains(&id) {
                out.push(id);
            }
        }
    }
    if out.is_empty() {
        raw_ids.to_vec()
    } else {
        out
    }
}

fn resolve_face_targets(
    solid: &BrepSolid,
    raw_ids: &[u32],
    sigs: &[FaceSignature],
) -> Vec<u32> {
    if sigs.is_empty() {
        return raw_ids.to_vec();
    }
    let mesh = solid.tessellate(0.5, 0.5);
    let mut out = Vec::with_capacity(sigs.len());
    for sig in sigs {
        let mut best_id = None;
        let mut best_score = f64::MAX;
        for f in &mesh.faces {
            if f.is_planar != sig.is_planar {
                continue;
            }
            let ndot = (f.normal[0] * sig.normal[0]
                + f.normal[1] * sig.normal[1]
                + f.normal[2] * sig.normal[2]) as f64;
            let normal_pen = (1.0 - ndot).max(0.0) * 100.0;
            let dx = (f.centroid[0] - sig.centroid[0]) as f64;
            let dy = (f.centroid[1] - sig.centroid[1]) as f64;
            let dz = (f.centroid[2] - sig.centroid[2]) as f64;
            let pos_dist = (dx * dx + dy * dy + dz * dz).sqrt();
            let score = pos_dist + normal_pen;
            if score < best_score {
                best_score = score;
                best_id = Some(f.id);
            }
        }
        if let Some(id) = best_id {
            if !out.contains(&id) {
                out.push(id);
            }
        }
    }
    if out.is_empty() {
        raw_ids.to_vec()
    } else {
        out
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
            if let hainbuch_sketch::SketchEntity::Rectangle { width, .. } = &mut sketch.entities[0] {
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
                sketch: sk.clone(),
            },
        );
        doc.features.push(FeatureNode {
            id: 1,
            name: "Dup".into(),
            suppressed: false,
            kind: FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                sketch: sk,
            },
        });
        let json = serde_json::to_string(&doc).unwrap();
        let err = PartDocument::from_json_str(&json).unwrap_err();
        assert!(matches!(err, CoreError::InvalidDocument(_)));
    }
}
