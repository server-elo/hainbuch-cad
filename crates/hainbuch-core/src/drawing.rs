use crate::assembly::{AssemblyBuildOutput, BomItem};
use crate::threads::{
    cylinder_face_axial_interval, lookup_thread_spec, recognize_threads_from_mesh, DetectedKnurl,
    DetectedThread,
};
use crate::{collect_resolved_explicit_threads_and_knurls, CoreError, PartDocument};
use hainbuch_kernel::{BrepSolid, HlrView2D, MassProperties, PlaneFrame, RenderMesh, SurfaceKind};
use serde::{Deserialize, Serialize};
use std::fmt::Write as _;
use std::path::Path;

pub const DRAWING_SCHEMA_VERSION: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SheetSize {
    #[serde(alias = "A4")]
    A4Landscape,
    #[serde(alias = "A3")]
    A3Landscape,
    #[serde(alias = "A2Landscape")]
    A2,
    #[serde(alias = "A1Landscape")]
    A1,
    #[serde(alias = "A0Landscape")]
    A0,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum SheetOrientation {
    #[default]
    Landscape,
    Portrait,
}

impl SheetOrientation {
    pub fn label_de(self) -> &'static str {
        match self {
            SheetOrientation::Landscape => "Querformat",
            SheetOrientation::Portrait => "Hochformat",
        }
    }
}

impl SheetSize {
    pub const ALL: [SheetSize; 5] = [
        SheetSize::A4Landscape,
        SheetSize::A3Landscape,
        SheetSize::A2,
        SheetSize::A1,
        SheetSize::A0,
    ];

    /// Standard ISO 216 landscape dimensions `(width_mm, height_mm)`.
    pub fn dims_mm(self) -> (f64, f64) {
        match self {
            SheetSize::A4Landscape => (297.0, 210.0),
            SheetSize::A3Landscape => (420.0, 297.0),
            SheetSize::A2 => (594.0, 420.0),
            SheetSize::A1 => (841.0, 594.0),
            SheetSize::A0 => (1189.0, 841.0),
        }
    }

    /// ISO 216 sheet dimensions `(width_mm, height_mm)` respecting `orientation` (swapped when `Portrait`).
    pub fn dims_mm_with_orientation(self, orientation: SheetOrientation) -> (f64, f64) {
        let (w, h) = self.dims_mm();
        match orientation {
            SheetOrientation::Landscape => (w, h),
            SheetOrientation::Portrait => (h, w),
        }
    }

    pub fn format_code(self) -> &'static str {
        match self {
            SheetSize::A4Landscape => "A4",
            SheetSize::A3Landscape => "A3",
            SheetSize::A2 => "A2",
            SheetSize::A1 => "A1",
            SheetSize::A0 => "A0",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            SheetSize::A4Landscape => "ISO A4 Quer",
            SheetSize::A3Landscape => "ISO A3 Quer",
            SheetSize::A2 => "ISO A2 Quer",
            SheetSize::A1 => "ISO A1 Quer",
            SheetSize::A0 => "ISO A0 Quer",
        }
    }

    pub fn label_with_orientation(self, orientation: SheetOrientation) -> String {
        let orient = match orientation {
            SheetOrientation::Landscape => "Quer",
            SheetOrientation::Portrait => "Hoch",
        };
        format!("ISO {} {}", self.format_code(), orient)
    }
}

/// Specification for an individual sheet within a multi-sheet technical drawing package.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingSheetSpec {
    pub sheet_number: u32,
    pub title: String,
    pub size: SheetSize,
    #[serde(default)]
    pub orientation: SheetOrientation,
    pub scale: f64,
}

/// Magnified circular detail view specification (`EINZELHEIT <label> (M X:1)`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DetailViewSpec {
    pub label: String,
    pub source_view: String,
    pub center_u_mm: f64,
    pub center_v_mm: f64,
    pub radius_mm: f64,
    pub zoom_scale: f64,
}

/// Auxiliary orthographic view projected via OpenCASCADE HLR along an arbitrary 3D direction.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AuxiliaryViewSpec {
    pub label: String,
    pub direction: [f64; 3],
}

fn default_section_axis() -> String {
    "Z".to_string()
}

fn default_break_view_name() -> String {
    "front".to_string()
}

fn default_break_axis() -> String {
    "X".to_string()
}

fn default_visual_gap_mm() -> f64 {
    6.0
}

/// Stepped Offset Section view specification (`STUFENSCHNITT A-A`): slices the 3D B-Rep solid
/// along multiple parallel offset cutting planes (`step_offsets_mm`) and composes their
/// cross-section contours into a single composite technical drawing view.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OffsetSectionSpec {
    pub label: String,
    /// Cutting-plane offsets in mm along `axis` (`"Z"`, `"X"`, or `"Y"`).
    pub step_offsets_mm: Vec<f64>,
    #[serde(default = "default_section_axis")]
    pub axis: String,
}

/// Broken View specification (`BRUCHANSICHT`) for long shafts/profiles: removes the interior
/// span `[break_start_mm, break_end_mm]` along `axis` (`"X"` or `"Y"`), shifts the far end
/// inward to leave `visual_gap_mm`, and draws ISO 128 zig-zag break lines on both edges.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BrokenViewSpec {
    #[serde(default = "default_break_view_name")]
    pub view_name: String,
    #[serde(default = "default_break_axis")]
    pub axis: String,
    pub break_start_mm: f64,
    pub break_end_mm: f64,
    #[serde(default = "default_visual_gap_mm")]
    pub visual_gap_mm: f64,
}

/// Automatic DIN-style hole coordinate table entry (`BOHRUNGSTABELLE`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HoleTableEntry {
    pub tag: String,
    pub x_mm: f64,
    pub y_mm: f64,
    pub diameter_mm: f64,
    pub depth_mm: f64,
    #[serde(default)]
    pub thread_label: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GdtSymbol {
    Flatness,
    Parallelism,
    Perpendicularity,
    Concentricity,
    Runout,
    Position,
    Straightness,
    Circularity,
    Cylindricity,
    Angularity,
    ProfileLine,
    ProfileSurface,
}

impl GdtSymbol {
    pub const ALL: [GdtSymbol; 12] = [
        GdtSymbol::Straightness,
        GdtSymbol::Flatness,
        GdtSymbol::Circularity,
        GdtSymbol::Cylindricity,
        GdtSymbol::ProfileLine,
        GdtSymbol::ProfileSurface,
        GdtSymbol::Parallelism,
        GdtSymbol::Perpendicularity,
        GdtSymbol::Angularity,
        GdtSymbol::Position,
        GdtSymbol::Concentricity,
        GdtSymbol::Runout,
    ];

    pub fn label_de(self) -> &'static str {
        match self {
            GdtSymbol::Flatness => "Ebenheit",
            GdtSymbol::Parallelism => "Parallelität",
            GdtSymbol::Perpendicularity => "Rechtwinkligkeit",
            GdtSymbol::Concentricity => "Konzentrizität",
            GdtSymbol::Runout => "Rundlauf",
            GdtSymbol::Position => "Position",
            GdtSymbol::Straightness => "Geradheit",
            GdtSymbol::Circularity => "Rundheit",
            GdtSymbol::Cylindricity => "Zylinderform",
            GdtSymbol::Angularity => "Neigung",
            GdtSymbol::ProfileLine => "Linienprofil",
            GdtSymbol::ProfileSurface => "Flaechenprofil",
        }
    }

    pub fn unicode_sym(self) -> &'static str {
        match self {
            GdtSymbol::Flatness => "⏥",
            GdtSymbol::Parallelism => "∥",
            GdtSymbol::Perpendicularity => "⊥",
            GdtSymbol::Concentricity => "◎",
            GdtSymbol::Runout => "↗",
            GdtSymbol::Position => "⌖",
            GdtSymbol::Straightness => "⏤",
            GdtSymbol::Circularity => "○",
            GdtSymbol::Cylindricity => "⌭",
            GdtSymbol::Angularity => "∠",
            GdtSymbol::ProfileLine => "⌒",
            GdtSymbol::ProfileSurface => "⌓",
        }
    }

    pub fn ascii_code(self) -> &'static str {
        match self {
            GdtSymbol::Flatness => "FLAT",
            GdtSymbol::Parallelism => "PAR",
            GdtSymbol::Perpendicularity => "PERP",
            GdtSymbol::Concentricity => "CONC",
            GdtSymbol::Runout => "RUN",
            GdtSymbol::Position => "POS",
            GdtSymbol::Straightness => "STR",
            GdtSymbol::Circularity => "CIRC",
            GdtSymbol::Cylindricity => "CYL",
            GdtSymbol::Angularity => "ANG",
            GdtSymbol::ProfileLine => "PROFL",
            GdtSymbol::ProfileSurface => "PROFS",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ManualDimensionKind {
    Linear,
    Diameter,
    Radius,
    Angle,
}

impl ManualDimensionKind {
    pub fn prefix(self) -> &'static str {
        match self {
            ManualDimensionKind::Linear => "",
            ManualDimensionKind::Diameter => "Ø",
            ManualDimensionKind::Radius => "R",
            ManualDimensionKind::Angle => "∠",
        }
    }

    pub fn label_de(self) -> &'static str {
        match self {
            ManualDimensionKind::Linear => "Linear",
            ManualDimensionKind::Diameter => "Durchmesser (Ø)",
            ManualDimensionKind::Radius => "Radius (R)",
            ManualDimensionKind::Angle => "Winkel (°)",
        }
    }
}

/// 3D topological anchor enabling associative 2D drawing dimensions that automatically
/// update their sheet coordinates and measured value when the 3D B-Rep model changes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum AssociativeDimTarget {
    /// Tracks exact 3D B-Rep bounding-box span along `"X"`, `"Y"`, or `"Z"` on `view_name`.
    BboxSpan { view_name: String, axis: String },
    /// Tracks a cylindrical B-Rep face's diameter (`2 * radius_mm`) and projected center on `view_name`.
    CylinderDiameter {
        view_name: String,
        face_id: u32,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tnp_face_key: Option<crate::tnp::TnpFaceKey>,
    },
    /// Tracks exact distance between two parallel planar B-Rep faces on `view_name`.
    FaceToFaceDistance {
        view_name: String,
        face_a_id: u32,
        face_b_id: u32,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tnp_face_a: Option<crate::tnp::TnpFaceKey>,
        #[serde(default, skip_serializing_if = "Option::is_none")]
        tnp_face_b: Option<crate::tnp::TnpFaceKey>,
    },
}

/// ISO 2553 standardized welding joint symbol type.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum WeldSymbolKind {
    /// Kehlnaht (right triangle)
    Fillet,
    /// V-Naht (V groove)
    VGroove,
    /// HV-Naht (bevel groove)
    Bevel,
    /// U-Naht
    UGroove,
    /// Loch-/Schlitznaht
    PlugSlot,
    /// Nahtschweißung (seam weld)
    Seam,
}

impl WeldSymbolKind {
    pub fn iso_code(self) -> &'static str {
        match self {
            WeldSymbolKind::Fillet => "FILLET",
            WeldSymbolKind::VGroove => "V-GROOVE",
            WeldSymbolKind::Bevel => "BEVEL",
            WeldSymbolKind::UGroove => "U-GROOVE",
            WeldSymbolKind::PlugSlot => "PLUG",
            WeldSymbolKind::Seam => "SEAM",
        }
    }
}

fn default_weld_prefix() -> String {
    "a".to_string()
}

/// ISO 2553 technical drawing welding symbol callout (leader arrow, reference line, dashed
/// identification line, all-around ring, field-weld flag, throat/leg size, and ISO 4063 process).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WeldSymbolCallout {
    pub kind: WeldSymbolKind,
    /// Throat thickness `a` or leg length `z` in mm.
    pub size_mm: f64,
    #[serde(default = "default_weld_prefix")]
    pub size_prefix: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub length_mm: Option<f64>,
    #[serde(default)]
    pub all_around: bool,
    #[serde(default)]
    pub field_weld: bool,
    #[serde(default)]
    pub other_side: bool,
    /// Optional ISO 4063 welding process code (e.g. `"135"` MAG, `"141"` WIG/TIG).
    #[serde(default)]
    pub process_iso4063: String,
    /// Sheet coordinates (mm) of the leader arrow tip pointing at the weld joint.
    pub arrow_x_mm: f64,
    pub arrow_y_mm: f64,
    /// Sheet coordinates (mm) of the reference-line bend / start point.
    pub ref_x_mm: f64,
    pub ref_y_mm: f64,
}

/// Automatic ISO 128 circular centermark projected onto a 2D drawing view.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CenterlineMark {
    pub view_name: String,
    pub cx_mm: f64,
    pub cy_mm: f64,
    pub radius_sheet_mm: f64,
    pub diameter_3d_mm: f64,
}

/// Automatic ISO 128 bolt-circle pitch circle (`Lochkreis`) connecting co-radial holes.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PitchCircleMark {
    pub view_name: String,
    pub cx_mm: f64,
    pub cy_mm: f64,
    pub pcd_radius_sheet_mm: f64,
    pub pcd_diameter_3d_mm: f64,
    pub hole_count: usize,
}

/// User-placed verified manufacturing dimension on the 2D drawing sheet (distinct from `(REF)` auto-dimensions).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ManualDimension {
    pub id: u32,
    pub kind: ManualDimensionKind,
    pub x1_mm: f64,
    pub y1_mm: f64,
    pub x2_mm: f64,
    pub y2_mm: f64,
    pub text_x_mm: f64,
    pub text_y_mm: f64,
    pub value_text: String,
    #[serde(default)]
    pub tolerance_fit: String,
    /// Optional TNP face key anchoring this dimension associatively to a 3D B-Rep face.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tnp_face_key: Option<crate::tnp::TnpFaceKey>,
    /// Optional full 3D associative target automatically re-evaluated on every `generate_drawing`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub associative: Option<AssociativeDimTarget>,
    /// True if an associative 3D target could no longer be resolved after a topology edit.
    #[serde(default)]
    pub orphaned: bool,
}

impl ManualDimension {
    /// Formats the dimension label, automatically expanding ISO 286 tolerance codes (e.g. `H7`, `g6`, `H7/g6`)
    /// into explicit upper/lower limit deviations in mm.
    pub fn formatted_label(&self) -> String {
        let fit = self.tolerance_fit.trim();
        if fit.is_empty() {
            return format!("{}{}", self.kind.prefix(), self.value_text);
        }
        let numeric_str: String = self
            .value_text
            .trim()
            .trim_start_matches(['Ø', 'R', 'M', ' '])
            .replace(',', ".");
        if let Ok(nom) = numeric_str.parse::<f64>() {
            if let Some(expanded) = crate::iso286::format_drawing_iso286_callout(nom, fit) {
                return format!("{}{} {}", self.kind.prefix(), self.value_text, expanded);
            }
        }
        format!("{}{} {}", self.kind.prefix(), self.value_text, fit)
    }
}

/// Assembly BOM position balloon callout (`Positionsnummer` with leader line on 2D drawing).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BalloonCallout {
    pub item_no: usize,
    /// Target anchor point on the component geometry (sheet mm).
    pub target_x_mm: f64,
    pub target_y_mm: f64,
    /// Center of the circular position balloon (sheet mm).
    pub balloon_x_mm: f64,
    pub balloon_y_mm: f64,
}

/// ISO 128 material-specific section hatching style.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Iso128HatchStyle {
    pub spacing_mm: f64,
    pub cross_hatch: bool,
    pub double_line: bool,
}

impl Iso128HatchStyle {
    pub fn for_material_name(material: &str) -> Self {
        let m = material.to_lowercase();
        if m.contains("alu") {
            Self {
                spacing_mm: 3.2,
                cross_hatch: false,
                double_line: false,
            }
        } else if m.contains("kunststoff")
            || m.contains("pom")
            || m.contains("peek")
            || m.contains("pa6")
        {
            Self {
                spacing_mm: 2.8,
                cross_hatch: true,
                double_line: false,
            }
        } else if m.contains("messing") || m.contains("bronze") || m.contains("kupfer") {
            Self {
                spacing_mm: 2.6,
                cross_hatch: false,
                double_line: true,
            }
        } else {
            // Steel / Cast iron default ISO 128 45-degree hatch
            Self {
                spacing_mm: 2.2,
                cross_hatch: false,
                double_line: false,
            }
        }
    }
}

/// Exports a STEP AP242 file with **native OCCT XCAF `XCAFDoc_DimTolTool` ISO 10303-242
/// semantic PMI entities** (`GEOMETRIC_TOLERANCE`, `DATUM`) bound directly to B-Rep faces,
/// plus structured ISO 16792 `.pmi.json` sidecar metadata.
pub fn export_step_ap242_with_pmi(
    solid: &BrepSolid,
    drw: &DrawingOutput,
    path: &std::path::Path,
) -> Result<(), String> {
    let mesh = solid.tessellate(0.4, 0.35);
    let planar_ids: Vec<u32> = mesh
        .faces
        .iter()
        .filter(|f| f.is_planar)
        .map(|f| f.id)
        .collect();
    let cyl_ids: Vec<u32> = mesh
        .faces
        .iter()
        .filter(|f| f.is_cylindrical)
        .map(|f| f.id)
        .collect();
    let fallback_fid = mesh.faces.first().map_or(1, |f| f.id);

    // Collect explicit Datum tags + any datum letters referenced in GD&T callouts
    let mut seen_datums: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    let mut pmi_datums: Vec<hainbuch_kernel::PmiDatumSpec> = Vec::new();
    for (idx, dt) in drw.config.datum_tags.iter().enumerate() {
        let letter = dt.letter.trim().to_string();
        if !letter.is_empty() && seen_datums.insert(letter.clone()) {
            let fid = planar_ids
                .get(idx % planar_ids.len().max(1))
                .copied()
                .unwrap_or(fallback_fid);
            pmi_datums.push(hainbuch_kernel::PmiDatumSpec {
                letter,
                face_id: fid,
            });
        }
    }
    for g in &drw.config.gdt_callouts {
        let dref = g.datum.trim().to_string();
        if !dref.is_empty() && seen_datums.insert(dref.clone()) {
            let idx = pmi_datums.len();
            let fid = planar_ids
                .get(idx % planar_ids.len().max(1))
                .copied()
                .unwrap_or(fallback_fid);
            pmi_datums.push(hainbuch_kernel::PmiDatumSpec {
                letter: dref,
                face_id: fid,
            });
        }
    }

    let pmi_gdts: Vec<hainbuch_kernel::PmiGdtSpec> = drw
        .config
        .gdt_callouts
        .iter()
        .enumerate()
        .filter(|(_, g)| g.tolerance_mm.is_finite() && g.tolerance_mm > 0.0)
        .map(|(idx, g)| {
            let (kind, prefer_cyl) = match g.symbol {
                GdtSymbol::Flatness => (hainbuch_kernel::PmiGdtKind::Flatness, false),
                GdtSymbol::Straightness => (hainbuch_kernel::PmiGdtKind::Straightness, false),
                GdtSymbol::Circularity => (hainbuch_kernel::PmiGdtKind::Circularity, true),
                GdtSymbol::Cylindricity => (hainbuch_kernel::PmiGdtKind::Cylindricity, true),
                GdtSymbol::ProfileLine => (hainbuch_kernel::PmiGdtKind::ProfileOfLine, false),
                GdtSymbol::ProfileSurface => (hainbuch_kernel::PmiGdtKind::ProfileOfSurface, false),
                GdtSymbol::Parallelism => (hainbuch_kernel::PmiGdtKind::Parallelism, false),
                GdtSymbol::Perpendicularity => {
                    (hainbuch_kernel::PmiGdtKind::Perpendicularity, false)
                }
                GdtSymbol::Angularity => (hainbuch_kernel::PmiGdtKind::Angularity, false),
                GdtSymbol::Position => (hainbuch_kernel::PmiGdtKind::Position, true),
                GdtSymbol::Concentricity => (hainbuch_kernel::PmiGdtKind::Concentricity, true),
                GdtSymbol::Runout => (hainbuch_kernel::PmiGdtKind::CircularRunout, true),
            };
            let fid = if prefer_cyl && !cyl_ids.is_empty() {
                cyl_ids[idx % cyl_ids.len()]
            } else if !planar_ids.is_empty() {
                planar_ids[idx % planar_ids.len()]
            } else {
                fallback_fid
            };
            hainbuch_kernel::PmiGdtSpec {
                gdt_type: kind,
                tolerance_mm: g.tolerance_mm,
                face_id: fid,
                datum_letter: g.datum.trim().to_string(),
                note: g.note.clone(),
            }
        })
        .collect();

    if !pmi_gdts.is_empty() || !pmi_datums.is_empty() {
        solid
            .export_step_ap242_semantic_pmi(path, &drw.config.title, &pmi_gdts, &pmi_datums)
            .map_err(|e| format!("STEP AP242 Semantic PMI Export fehlgeschlagen: {e}"))?;
    } else {
        solid
            .export_step_ap242(path)
            .map_err(|e| format!("STEP AP242 Export fehlgeschlagen: {e}"))?;
    }
    let mut step_txt = std::fs::read_to_string(path)
        .map_err(|e| format!("STEP-Datei konnte für PMI-Anreicherung nicht gelesen werden: {e}"))?;
    let mut pmi = String::from("\n/* HAINBUCH_CAD_STEP_AP242_PMI_BEGIN\n");
    let _ = writeln!(pmi, "SCHEMA: AP242DIS (ISO 10303-242 / ISO 16792)");
    let _ = writeln!(pmi, "PART: {}", drw.config.title);
    let _ = writeln!(pmi, "PART_NUMBER: {}", drw.config.part_number);
    let _ = writeln!(pmi, "REVISION: {}", drw.config.revision);
    let _ = writeln!(pmi, "MATERIAL: {}", drw.material_name);
    let _ = writeln!(pmi, "GENERAL_TOLERANCE: {}", drw.config.general_tolerance);
    let _ = writeln!(pmi, "SURFACE_FINISH: {}", drw.config.surface_finish);
    for g in &drw.config.gdt_callouts {
        let _ = writeln!(
            pmi,
            "GDT: {} | {:.4} mm | DATUM={} | {}",
            g.symbol.ascii_code(),
            g.tolerance_mm,
            g.datum,
            g.note
        );
    }
    for m in &drw.config.manual_dimensions {
        let _ = writeln!(pmi, "DIM: {}", m.formatted_label());
    }
    for t in &drw.detected_threads {
        let _ = writeln!(pmi, "THREAD: {} (L={:.2} mm)", t.designation, t.length_mm);
    }
    pmi.push_str("HAINBUCH_CAD_STEP_AP242_PMI_END */\n");
    if let Some(pos) = step_txt.rfind("END-ISO-10303-21;") {
        step_txt.insert_str(pos, &pmi);
    } else {
        step_txt.push_str(&pmi);
    }
    std::fs::write(path, step_txt).map_err(|e| format!("STEP AP242 PMI-Schreibfehler: {e}"))?;

    // Write structured ISO 16792 JSON PMI sidecar alongside the AP242 STEP file
    let pmi_json_path = path.with_extension("pmi.json");
    let sidecar = serde_json::json!({
        "schema": "AP242DIS",
        "pmi_standard": "ISO 16792",
        "part_title": drw.config.title,
        "part_number": drw.config.part_number,
        "revision": drw.config.revision,
        "material": drw.material_name,
        "general_tolerance": drw.config.general_tolerance,
        "surface_finish": drw.config.surface_finish,
        "datum_tags": drw.config.datum_tags,
        "gdt_callouts": drw.config.gdt_callouts,
        "dimensions": drw.config.manual_dimensions.iter().map(|m| m.formatted_label()).collect::<Vec<_>>(),
        "threads": drw.detected_threads.iter().map(|t| serde_json::json!({
            "designation": t.designation,
            "nominal_dia_mm": t.nominal_dia_mm,
            "pitch_mm": t.pitch_mm,
            "length_mm": t.length_mm,
            "is_internal": t.is_internal,
        })).collect::<Vec<_>>(),
    });
    if let Ok(json_str) = serde_json::to_string_pretty(&sidecar) {
        let _ = std::fs::write(pmi_json_path, json_str);
    }
    Ok(())
}

/// ISO datum feature triangle marker (Bezugsbuchstabe A, B, C...) on the 2D drawing sheet.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DatumTag {
    pub letter: String,
    pub x_mm: f64,
    pub y_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GdtCallout {
    pub symbol: GdtSymbol,
    pub tolerance_mm: f64,
    pub datum: String,
    pub note: String,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct DrawingApprovalChecklist {
    pub dimensions_verified: bool,
    pub tolerances_verified: bool,
    pub material_verified: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingRevisionEntry {
    pub revision: String,
    pub approver: String,
    #[serde(default)]
    pub approver_role: String,
    #[serde(default)]
    pub system_actor: String,
    pub date_iso: String,
    #[serde(default)]
    pub recorded_utc_epoch_s: u64,
    pub note: String,
    #[serde(default)]
    pub model_fingerprint: String,
    #[serde(default)]
    pub content_fingerprint: String,
    /// Tamper-evident SHA-256 hash chaining this audit record to the previous revision entry.
    #[serde(default)]
    pub entry_hash: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingSignOff {
    pub revision: String,
    pub approver: String,
    #[serde(default)]
    pub approver_role: String,
    #[serde(default)]
    pub system_actor: String,
    #[serde(default)]
    pub sign_off_mode: String,
    pub date_iso: String,
    #[serde(default)]
    pub recorded_utc_epoch_s: u64,
    pub checklist: DrawingApprovalChecklist,
    /// Immutable SHA-256 fingerprint of the exact B-Rep geometry + imported STEP files + document.
    #[serde(default)]
    pub model_fingerprint: String,
    /// Immutable SHA-256 fingerprint of drawing settings, tolerances, GD&T, revision & model.
    #[serde(default)]
    pub content_fingerprint: String,
}

/// Validates a strict ISO-8601 calendar date (`YYYY-MM-DD`, including leap-year day counts).
pub fn is_valid_iso_date(s: &str) -> bool {
    let b = s.trim().as_bytes();
    if b.len() != 10 || b[4] != b'-' || b[7] != b'-' {
        return false;
    }
    let parse_num = |slice: &[u8]| -> Option<u32> {
        if !slice.iter().all(|c| c.is_ascii_digit()) {
            return None;
        }
        std::str::from_utf8(slice).ok()?.parse().ok()
    };
    let (Some(y), Some(m), Some(d)) = (
        parse_num(&b[0..4]),
        parse_num(&b[5..7]),
        parse_num(&b[8..10]),
    ) else {
        return false;
    };
    if !(2000..=2100).contains(&y) || !(1..=12).contains(&m) || d == 0 {
        return false;
    }
    let leap = (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0);
    let max_d = match m {
        1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
        4 | 6 | 9 | 11 => 30,
        2 => {
            if leap {
                29
            } else {
                28
            }
        }
        _ => return false,
    };
    d <= max_d
}

/// Pure FIPS 180-4 SHA-256 digest returned as lowercase 64-char hex string.
pub fn sha256_hex(data: &[u8]) -> String {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];
    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut msg = Vec::with_capacity(data.len() + 72);
    msg.extend_from_slice(data);
    msg.push(0x80);
    while msg.len() % 64 != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());

    for chunk in msg.as_chunks::<64>().0 {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                chunk[4 * i],
                chunk[4 * i + 1],
                chunk[4 * i + 2],
                chunk[4 * i + 3],
            ]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);
            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        h[5] = h[5].wrapping_add(f);
        h[6] = h[6].wrapping_add(g);
        h[7] = h[7].wrapping_add(hh);
    }
    let mut out = String::with_capacity(64);
    for v in h {
        let _ = write!(out, "{v:08x}");
    }
    out
}

fn current_system_actor() -> String {
    let user = std::env::var("USER")
        .or_else(|_| std::env::var("USERNAME"))
        .unwrap_or_else(|_| "unknown-user".into());
    let host = std::env::var("HOSTNAME")
        .or_else(|_| std::env::var("COMPUTERNAME"))
        .unwrap_or_else(|_| "local-host".into());
    format!("{user}@{host}")
}

fn current_utc_epoch_s() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

fn compute_audit_entry_hash(prev_hash: &str, e: &DrawingRevisionEntry) -> String {
    let payload = format!(
        "prev={prev_hash}|rev={}|approver={}|role={}|actor={}|date={}|utc={}|note={}|model={}|content={}",
        e.revision,
        e.approver,
        e.approver_role,
        e.system_actor,
        e.date_iso,
        e.recorded_utc_epoch_s,
        e.note,
        e.model_fingerprint,
        e.content_fingerprint,
    );
    sha256_hex(payload.as_bytes())
}

/// Serializes a `serde_json::Value` with strictly deterministic `BTreeMap`-sorted object keys
/// so any `HashMap` inside `PartDocument` (such as `PartConfiguration::parameter_overrides`)
/// produces an identical byte stream across runs and processes.
fn write_canonical_json_value(value: &serde_json::Value, out: &mut String) {
    match value {
        serde_json::Value::Object(map) => {
            out.push('{');
            let sorted: std::collections::BTreeMap<&str, &serde_json::Value> =
                map.iter().map(|(k, v)| (k.as_str(), v)).collect();
            for (idx, (k, v)) in sorted.iter().enumerate() {
                if idx > 0 {
                    out.push(',');
                }
                if let Ok(ks) = serde_json::to_string(k) {
                    out.push_str(&ks);
                }
                out.push(':');
                write_canonical_json_value(v, out);
            }
            out.push('}');
        }
        serde_json::Value::Array(arr) => {
            out.push('[');
            for (idx, item) in arr.iter().enumerate() {
                if idx > 0 {
                    out.push(',');
                }
                write_canonical_json_value(item, out);
            }
            out.push(']');
        }
        other => {
            if let Ok(s) = serde_json::to_string(other) {
                out.push_str(&s);
            }
        }
    }
}

/// Computes a true cryptographic SHA-256 fingerprint of the physical 3D CAD model by hashing:
/// 1. Exact `PartDocument` parameters, feature tree & material (with deterministic `BTreeMap` key order)
/// 2. Raw bytes of EVERY referenced external `ImportedStep` file on disk
/// 3. Exact analytical OpenCASCADE B-Rep geometry & topology (`BRepTools::Write`, triangulations stripped)
/// 4. Canonical sorted quantized B-Rep face/edge geometry descriptors and mesh vertex coordinates
pub fn compute_part_model_fingerprint(
    part_doc: &PartDocument,
    solid: Option<&BrepSolid>,
    mass_props: &MassProperties,
    mesh: &RenderMesh,
) -> String {
    let mut payload = String::with_capacity(4096);
    payload.push_str("DOC:");
    if let Ok(val) = serde_json::to_value(part_doc) {
        write_canonical_json_value(&val, &mut payload);
    }

    // Hash exact raw contents of every imported external STEP file referenced in the feature tree!
    for feat in &part_doc.features {
        if let crate::FeatureKind::ImportedStep { path } = &feat.kind {
            payload.push_str("|STEP_FILE:");
            payload.push_str(&feat.id.to_string());
            payload.push(':');
            match std::fs::read(path) {
                Ok(bytes) => {
                    payload.push_str(&sha256_hex(&bytes));
                }
                Err(_) => {
                    payload.push_str("MISSING:");
                    payload.push_str(&path.to_string_lossy());
                }
            }
        }
    }

    // Hash exact analytical OpenCASCADE B-Rep serialization (curves, surfaces, vertices, topology)
    if let Some(s) = solid {
        payload.push_str("|BREP:");
        match s.brep_ascii() {
            Ok(brep_txt) => payload.push_str(&sha256_hex(brep_txt.as_bytes())),
            Err(_) => payload.push_str("BREP_ERR"),
        }
    }

    // Canonical sorted quantized face descriptors (independent of topological ID numbering)
    let q = |v: f64| -> i64 { (v * 1000.0).round() as i64 };
    let mut face_keys: Vec<String> = mesh
        .faces
        .iter()
        .map(|f| {
            format!(
                "{:?}:{},{},{}:{},{},{}:{}:{}",
                f.surface_type,
                q(f.centroid[0] as f64),
                q(f.centroid[1] as f64),
                q(f.centroid[2] as f64),
                q(f.normal[0] as f64),
                q(f.normal[1] as f64),
                q(f.normal[2] as f64),
                q(f.radius_mm),
                q(f.area_mm2),
            )
        })
        .collect();
    face_keys.sort_unstable();
    payload.push_str("|FACES:");
    payload.push_str(&sha256_hex(face_keys.join(";").as_bytes()));

    // Canonical sorted quantized edge descriptors
    let mut edge_keys: Vec<String> = mesh
        .edges
        .iter()
        .map(|e| {
            format!(
                "{:?}:{},{},{}:{}:{}",
                e.curve_type,
                q(e.midpoint[0] as f64),
                q(e.midpoint[1] as f64),
                q(e.midpoint[2] as f64),
                q(e.length_mm),
                q(e.radius_mm),
            )
        })
        .collect();
    edge_keys.sort_unstable();
    payload.push_str("|EDGES:");
    payload.push_str(&sha256_hex(edge_keys.join(";").as_bytes()));

    let _ = write!(
        payload,
        "|vol:{:.4}|area:{:.4}|min:{:.4},{:.4},{:.4}|max:{:.4},{:.4},{:.4}",
        mass_props.volume_mm3,
        mass_props.surface_area_mm2,
        mass_props.bbox_min[0],
        mass_props.bbox_min[1],
        mass_props.bbox_min[2],
        mass_props.bbox_max[0],
        mass_props.bbox_max[1],
        mass_props.bbox_max[2],
    );
    sha256_hex(payload.as_bytes())
}

/// Computes an immutable SHA-256 fingerprint binding all drawing metadata, tolerances, GD&T,
/// BOM, revision and source 3D model fingerprint together (excluding approval & history).
pub fn compute_drawing_fingerprint(cfg: &DrawingDocument, model_fingerprint: &str) -> String {
    let mut payload = String::with_capacity(512);
    let _ = write!(
        payload,
        "model={model_fingerprint}|title={}|pn={}|rev={}|sheet={:?}|hid={}|sec={}|ra={}|tol={}",
        cfg.title.trim(),
        cfg.part_number.trim(),
        cfg.revision.trim(),
        cfg.sheet_size,
        cfg.show_hidden_lines,
        cfg.include_section_view,
        cfg.surface_finish.trim(),
        cfg.general_tolerance.trim(),
    );
    for g in &cfg.gdt_callouts {
        let _ = write!(
            payload,
            "|gdt:{:?}:{:.6}:{}:{}",
            g.symbol,
            g.tolerance_mm,
            g.datum.trim(),
            g.note.trim()
        );
    }
    for b in &cfg.bom_items {
        let _ = write!(
            payload,
            "|bom:{}:{}:{}:{}:{:.3}",
            b.item_no, b.part_number, b.name, b.quantity, b.unit_mass_grams
        );
    }
    for m in &cfg.manual_dimensions {
        let _ = write!(
            payload,
            "|mdim:{}:{:?}:{:.2},{:.2}->{:.2},{:.2}:{}:{}",
            m.id,
            m.kind,
            m.x1_mm,
            m.y1_mm,
            m.x2_mm,
            m.y2_mm,
            m.value_text.trim(),
            m.tolerance_fit.trim()
        );
    }
    for d in &cfg.datum_tags {
        let _ = write!(
            payload,
            "|datum:{}:{:.2},{:.2}",
            d.letter.trim(),
            d.x_mm,
            d.y_mm
        );
    }
    if cfg.exploded {
        payload.push_str("|exploded:true");
    }
    if let Some(ref tpl) = cfg.title_block_template {
        let _ = write!(
            payload,
            "|tpl:{}:{}:{}",
            tpl.company.trim(),
            tpl.standard.trim(),
            tpl.accent_hex.trim()
        );
        for (k, v) in &tpl.extra_fields {
            let _ = write!(payload, "|tf:{}={}", k.trim(), v.trim());
        }
    }
    if cfg.orientation != SheetOrientation::Landscape {
        let _ = write!(payload, "|orient:{:?}", cfg.orientation);
    }
    for s in &cfg.sheets {
        let _ = write!(
            payload,
            "|sheet_spec:{}:{}:{:?}:{:?}:{:.4}",
            s.sheet_number,
            s.title.trim(),
            s.size,
            s.orientation,
            s.scale
        );
    }
    for dv in &cfg.detail_views {
        let _ = write!(
            payload,
            "|detail:{}:{}:{:.3},{:.3}:{:.3}:{:.3}",
            dv.label.trim(),
            dv.source_view.trim(),
            dv.center_u_mm,
            dv.center_v_mm,
            dv.radius_mm,
            dv.zoom_scale
        );
    }
    for av in &cfg.auxiliary_views {
        let _ = write!(
            payload,
            "|aux:{}:{:.4},{:.4},{:.4}",
            av.label.trim(),
            av.direction[0],
            av.direction[1],
            av.direction[2]
        );
    }
    if cfg.show_hole_table {
        payload.push_str("|hole_table:true");
    }
    sha256_hex(payload.as_bytes())
}

fn default_revision() -> String {
    "A".into()
}

/// Customizable ISO 7200 title-block branding & metadata template.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TitleBlockTemplate {
    pub company: String,
    pub standard: String,
    pub accent_hex: String,
    #[serde(default)]
    pub extra_fields: Vec<(String, String)>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingDocument {
    #[serde(default = "default_drw_version")]
    pub schema_version: u32,
    #[serde(default)]
    pub title: String,
    #[serde(default)]
    pub part_number: String,
    #[serde(default = "default_revision")]
    pub revision: String,
    #[serde(default = "default_author")]
    pub author: String,
    #[serde(default = "default_sheet_size")]
    pub sheet_size: SheetSize,
    #[serde(default)]
    pub orientation: SheetOrientation,
    #[serde(default)]
    pub sheets: Vec<DrawingSheetSpec>,
    #[serde(default)]
    pub detail_views: Vec<DetailViewSpec>,
    #[serde(default)]
    pub auxiliary_views: Vec<AuxiliaryViewSpec>,
    #[serde(default)]
    pub offset_sections: Vec<OffsetSectionSpec>,
    #[serde(default)]
    pub broken_views: Vec<BrokenViewSpec>,
    #[serde(default)]
    pub show_hole_table: bool,
    #[serde(default = "default_show_hidden")]
    pub show_hidden_lines: bool,
    #[serde(default = "default_show_section")]
    pub include_section_view: bool,
    #[serde(default = "default_surface_finish")]
    pub surface_finish: String,
    #[serde(default = "default_general_tol")]
    pub general_tolerance: String,
    #[serde(default)]
    pub bom_items: Vec<BomItem>,
    #[serde(default)]
    pub gdt_callouts: Vec<GdtCallout>,
    #[serde(default)]
    pub manual_dimensions: Vec<ManualDimension>,
    #[serde(default)]
    pub datum_tags: Vec<DatumTag>,
    #[serde(default)]
    pub balloons: Vec<BalloonCallout>,
    /// ISO 2553 welding symbol callouts on the drawing sheet.
    #[serde(default)]
    pub weld_symbols: Vec<WeldSymbolCallout>,
    /// Automatically draw ISO 128 centermarks and bolt-circle pitch circles (`Lochkreise`).
    #[serde(default = "default_show_centerlines")]
    pub show_centerlines: bool,
    /// Optional user drag offsets `[dx_mm, dy_mm]` per view name (`"front"`, `"left"`, `"top"`, `"section"`, `"iso"`).
    #[serde(default)]
    pub view_offsets_mm: std::collections::BTreeMap<String, [f64; 2]>,
    #[serde(default)]
    pub approval: Option<DrawingSignOff>,
    #[serde(default)]
    pub revision_history: Vec<DrawingRevisionEntry>,
    /// When `true` on an assembly drawing, projects the exploded assembly (`display_solid`s) and labels the exploded view `"EXPLOSIONSANSICHT"`.
    #[serde(default)]
    pub exploded: bool,
    /// Optional custom company/standard/accent/extra-field title block template.
    #[serde(default)]
    pub title_block_template: Option<TitleBlockTemplate>,
}

fn default_surface_finish() -> String {
    "Ra 1.6".into()
}
fn default_general_tol() -> String {
    "ISO 2768-mK".into()
}

fn default_author() -> String {
    "Hainbuch CAD".into()
}

fn default_drw_version() -> u32 {
    DRAWING_SCHEMA_VERSION
}
fn default_sheet_size() -> SheetSize {
    SheetSize::A4Landscape
}
fn default_show_hidden() -> bool {
    true
}
fn default_show_section() -> bool {
    true
}
fn default_show_centerlines() -> bool {
    true
}

impl Default for DrawingDocument {
    fn default() -> Self {
        Self {
            schema_version: DRAWING_SCHEMA_VERSION,
            title: "HAINBUCH Technische Zeichnung".into(),
            part_number: "HB-DRW-001".into(),
            revision: default_revision(),
            author: "Hainbuch CAD".into(),
            sheet_size: SheetSize::A4Landscape,
            orientation: SheetOrientation::Landscape,
            sheets: Vec::new(),
            detail_views: Vec::new(),
            auxiliary_views: Vec::new(),
            offset_sections: Vec::new(),
            broken_views: Vec::new(),
            show_hole_table: false,
            show_hidden_lines: true,
            include_section_view: true,
            surface_finish: default_surface_finish(),
            general_tolerance: default_general_tol(),
            bom_items: Vec::new(),
            gdt_callouts: Vec::new(),
            manual_dimensions: Vec::new(),
            balloons: Vec::new(),
            weld_symbols: Vec::new(),
            show_centerlines: true,
            datum_tags: Vec::new(),
            view_offsets_mm: std::collections::BTreeMap::new(),
            approval: None,
            revision_history: Vec::new(),
            exploded: false,
            title_block_template: None,
        }
    }
}

impl DrawingDocument {
    /// Returns the active sheet `(width_mm, height_mm)` respecting ISO 216 format, orientation,
    /// and multi-sheet specification (`sheets[0]` when present).
    pub fn active_sheet_dims(&self) -> (f64, f64) {
        let (size, orient) = self.active_sheet_size_and_orientation();
        size.dims_mm_with_orientation(orient)
    }

    /// Returns the active `(SheetSize, SheetOrientation)` (`sheets[0]` when present, else document fields).
    pub fn active_sheet_size_and_orientation(&self) -> (SheetSize, SheetOrientation) {
        if let Some(first) = self.sheets.first() {
            (first.size, first.orientation)
        } else {
            (self.sheet_size, self.orientation)
        }
    }

    /// Returns the total sheet count in the drawing package (`self.sheets.len().max(1)`).
    pub fn sheet_count(&self) -> usize {
        self.sheets.len().max(1)
    }

    /// Returns the 1-based active sheet number (`sheets[0].sheet_number` when present, else `1`).
    pub fn active_sheet_number(&self) -> u32 {
        self.sheets
            .first()
            .map(|s| s.sheet_number.max(1))
            .unwrap_or(1)
    }

    /// Returns `None` if and only if the recorded manufacturing sign-off is complete,
    /// has a valid calendar date, matches the current revision, AND matches the immutable
    /// SHA-256 fingerprint of BOTH the source 3D model and the current drawing configuration.
    /// Otherwise returns a descriptive invalidation reason.
    pub fn approval_invalidation_reason(&self, current_model_fingerprint: &str) -> Option<String> {
        let Some(ref sign) = self.approval else {
            return Some("Keine Fertigungsfreigabe erteilt".into());
        };
        if !sign.checklist.dimensions_verified
            || !sign.checklist.tolerances_verified
            || !sign.checklist.material_verified
        {
            return Some("Freigabe-Checkliste unvollstaendig".into());
        }
        if sign.approver.trim().len() < 2 {
            return Some("Freigeber-Name fehlt".into());
        }
        if !is_valid_iso_date(&sign.date_iso) {
            return Some(format!("Ungueltiges Freigabedatum '{}'", sign.date_iso));
        }
        if sign.revision.trim() != self.revision.trim() {
            return Some(format!(
                "Revisionsstand geaendert (Freigabe gilt fuer Rev. '{}', aktuell Rev. '{}')",
                sign.revision, self.revision
            ));
        }
        if current_model_fingerprint.is_empty()
            || sign.model_fingerprint != current_model_fingerprint
        {
            return Some("3D-Modell nach Freigabe geaendert - Neupruefung erforderlich".into());
        }
        let expected_fp = compute_drawing_fingerprint(self, current_model_fingerprint);
        if sign.content_fingerprint != expected_fp {
            return Some(
                "Zeichnung (Masse/Toleranzen/GD&T/Kopfdaten) nach Freigabe geaendert".into(),
            );
        }
        None
    }

    /// Returns true ONLY when a complete, validated sign-off matches the exact current model & drawing fingerprint.
    pub fn is_approved_for_state(&self, current_model_fingerprint: &str) -> bool {
        self.approval_invalidation_reason(current_model_fingerprint)
            .is_none()
    }

    /// Validates all manufacturing-release prerequisites (including strict calendar date validation
    /// and immutable SHA-256 binding to the current 3D model & drawing state) before recording a sign-off.
    /// Note: The typed approver name & checklist are local engineering audit records, not a PKI identity.
    pub fn approve_for_manufacturing(
        &mut self,
        approver: &str,
        date_iso: &str,
        note: &str,
        checklist: DrawingApprovalChecklist,
        model_fingerprint: &str,
    ) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.title.trim().is_empty() {
            errs.push("Zeichnungstitel fehlt".into());
        }
        if self.part_number.trim().is_empty() {
            errs.push("Artikelnummer fehlt".into());
        }
        if self.revision.trim().is_empty() {
            errs.push("Revisionsstand fehlt".into());
        }
        if self.general_tolerance.trim().is_empty() {
            errs.push("Allgemeintoleranz (z.B. ISO 2768-mK) fehlt".into());
        }
        if self.surface_finish.trim().is_empty() {
            errs.push("Oberflaechenangabe (z.B. Ra 1.6) fehlt".into());
        }
        if model_fingerprint.trim().len() < 16 {
            errs.push(
                "Kein gueltiger 3D-Modell-Fingerprint vorhanden (Zeichnung zuerst ableiten)".into(),
            );
        }
        if approver.trim().len() < 2 {
            errs.push("Pruefer/Freigeber-Name fehlt (mind. 2 Zeichen)".into());
        }
        if !is_valid_iso_date(date_iso) {
            errs.push(format!(
                "Ungueltiges ISO-Kalenderdatum '{}' (erwartet YYYY-MM-DD)",
                date_iso.trim()
            ));
        }
        if !checklist.dimensions_verified {
            errs.push("Checkliste: Masse nicht geprueft".into());
        }
        if !checklist.tolerances_verified {
            errs.push("Checkliste: Toleranzen & GD&T nicht geprueft".into());
        }
        if !checklist.material_verified {
            errs.push("Checkliste: Werkstoff & Oberflaeche nicht geprueft".into());
        }
        if !errs.is_empty() {
            return Err(errs);
        }
        let content_fp = compute_drawing_fingerprint(self, model_fingerprint);
        let actor = current_system_actor();
        let utc_s = current_utc_epoch_s();
        let sign = DrawingSignOff {
            revision: self.revision.trim().to_string(),
            approver: approver.trim().to_string(),
            approver_role: "Konstruktion / Pruefer (Lokal)".into(),
            system_actor: actor.clone(),
            sign_off_mode: "LocalAuditRecord (keine externe PKI/SSO-Identitaet)".into(),
            date_iso: date_iso.trim().to_string(),
            recorded_utc_epoch_s: utc_s,
            checklist,
            model_fingerprint: model_fingerprint.to_string(),
            content_fingerprint: content_fp.clone(),
        };
        let prev_hash = self
            .revision_history
            .last()
            .map(|e| e.entry_hash.as_str())
            .unwrap_or("GENESIS");
        let mut entry = DrawingRevisionEntry {
            revision: sign.revision.clone(),
            approver: sign.approver.clone(),
            approver_role: sign.approver_role.clone(),
            system_actor: actor,
            date_iso: sign.date_iso.clone(),
            recorded_utc_epoch_s: utc_s,
            note: if note.trim().is_empty() {
                "Fertigungsfreigabe erteilt".into()
            } else {
                note.trim().to_string()
            },
            model_fingerprint: model_fingerprint.to_string(),
            content_fingerprint: content_fp,
            entry_hash: String::new(),
        };
        entry.entry_hash = compute_audit_entry_hash(prev_hash, &entry);
        self.revision_history.push(entry);
        self.approval = Some(sign);
        Ok(())
    }

    /// Verifies the tamper-evident SHA-256 hash chain across all recorded revision history entries.
    pub fn verify_revision_history_chain(&self) -> bool {
        let mut prev = "GENESIS";
        for e in &self.revision_history {
            let expected = compute_audit_entry_hash(prev, e);
            if e.entry_hash != expected {
                return false;
            }
            prev = &e.entry_hash;
        }
        true
    }

    pub fn revoke_approval(&mut self) {
        self.approval = None;
    }
    pub fn for_part(doc: &PartDocument) -> Self {
        Self {
            title: doc.name.clone(),
            part_number: format!(
                "HB-{}",
                doc.name
                    .chars()
                    .filter(|c| c.is_ascii_alphanumeric())
                    .take(10)
                    .collect::<String>()
                    .to_uppercase()
            ),
            ..Self::default()
        }
    }

    pub fn save_to_file(&self, path: &Path) -> Result<(), CoreError> {
        let json = serde_json::to_string_pretty(self)?;
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)?;
            }
        }
        static TMP_COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let seq = TMP_COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let stem = path
            .file_name()
            .and_then(|n| n.to_str())
            .unwrap_or("drawing");
        let tmp_path = path.with_file_name(format!(".{stem}.{}.{seq}.tmp", std::process::id()));
        std::fs::write(&tmp_path, json)?;
        if let Err(e) = std::fs::rename(&tmp_path, path) {
            let _ = std::fs::remove_file(&tmp_path);
            return Err(e.into());
        }
        Ok(())
    }

    pub fn from_json_str(s: &str) -> Result<Self, CoreError> {
        let drw: Self = serde_json::from_str(s)?;
        if drw.schema_version > DRAWING_SCHEMA_VERSION {
            return Err(CoreError::UnsupportedVersion {
                found: drw.schema_version,
                supported: DRAWING_SCHEMA_VERSION,
            });
        }
        Ok(drw)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingViewSheet {
    pub name: String,
    pub label: String,
    pub center_mm: [f64; 2],
    pub scale: f64,
    pub hlr: HlrView2D,
}

fn default_ref_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AutoDimension {
    pub label: String,
    pub value_mm: f64,
    pub view_name: String,
    #[serde(default = "default_ref_true")]
    pub is_reference: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingOutput {
    pub config: DrawingDocument,
    pub sheet_width_mm: f64,
    pub sheet_height_mm: f64,
    pub scale: f64,
    pub scale_label: String,
    pub material_name: String,
    pub mass_grams: f64,
    pub volume_cm3: f64,
    pub views: Vec<DrawingViewSheet>,
    #[serde(default)]
    pub section_contours: Vec<[f32; 4]>,
    pub dimensions: Vec<AutoDimension>,
    #[serde(default)]
    pub detected_threads: Vec<DetectedThread>,
    #[serde(default)]
    pub detected_knurls: Vec<DetectedKnurl>,
    #[serde(default)]
    pub hole_table: Vec<HoleTableEntry>,
    #[serde(default)]
    pub centerlines: Vec<CenterlineMark>,
    #[serde(default)]
    pub pitch_circles: Vec<PitchCircleMark>,
    #[serde(default)]
    pub model_fingerprint: String,
    #[serde(default)]
    pub content_fingerprint: String,
    #[serde(default)]
    pub approval_valid: bool,
    #[serde(default)]
    pub approval_invalidation_reason: Option<String>,
    pub svg: String,
}

fn apply_broken_view_to_hlr(hlr: &mut HlrView2D, spec: &BrokenViewSpec) -> bool {
    let lo = spec.break_start_mm.min(spec.break_end_mm);
    let hi = spec.break_start_mm.max(spec.break_end_mm);
    let gap = spec.visual_gap_mm.clamp(1.0, 20.0);
    let removed = hi - lo;
    if removed <= gap + 0.5 {
        return false;
    }
    let shift = removed - gap;
    let vertical_break = spec.axis.trim().eq_ignore_ascii_case("Y");

    let transform_segs = |segs: &[[f32; 4]]| -> Vec<[f32; 4]> {
        let mut out = Vec::with_capacity(segs.len());
        for &s in segs {
            let p0 = [s[0] as f64, s[1] as f64];
            let p1 = [s[2] as f64, s[3] as f64];
            let (c0, c1) = if vertical_break {
                (p0[1], p1[1])
            } else {
                (p0[0], p1[0])
            };
            if c0 <= lo && c1 <= lo {
                out.push(s);
                continue;
            }
            if c0 >= hi && c1 >= hi {
                let q0 = if vertical_break {
                    [p0[0], p0[1] - shift]
                } else {
                    [p0[0] - shift, p0[1]]
                };
                let q1 = if vertical_break {
                    [p1[0], p1[1] - shift]
                } else {
                    [p1[0] - shift, p1[1]]
                };
                out.push([q0[0] as f32, q0[1] as f32, q1[0] as f32, q1[1] as f32]);
                continue;
            }
            let dc = c1 - c0;
            if dc.abs() < 1e-9 {
                continue;
            }
            let interp = |c_val: f64| -> [f64; 2] {
                let t = ((c_val - c0) / dc).clamp(0.0, 1.0);
                [p0[0] + t * (p1[0] - p0[0]), p0[1] + t * (p1[1] - p0[1])]
            };
            let (a, b, ca, cb) = if c0 <= c1 {
                (p0, p1, c0, c1)
            } else {
                (p1, p0, c1, c0)
            };
            if ca < lo {
                let p_lo = interp(lo);
                out.push([a[0] as f32, a[1] as f32, p_lo[0] as f32, p_lo[1] as f32]);
            }
            if cb > hi {
                let p_hi = interp(hi);
                let q_hi = if vertical_break {
                    [p_hi[0], p_hi[1] - shift]
                } else {
                    [p_hi[0] - shift, p_hi[1]]
                };
                let q_b = if vertical_break {
                    [b[0], b[1] - shift]
                } else {
                    [b[0] - shift, b[1]]
                };
                out.push([q_hi[0] as f32, q_hi[1] as f32, q_b[0] as f32, q_b[1] as f32]);
            }
        }
        out
    };

    hlr.visible = transform_segs(&hlr.visible);
    hlr.hidden = transform_segs(&hlr.hidden);

    // Add ISO 128 zig-zag break lines along both edges of the visual gap
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    for s in hlr.visible.iter().chain(hlr.hidden.iter()) {
        for (x, y) in [(s[0] as f64, s[1] as f64), (s[2] as f64, s[3] as f64)] {
            min_x = min_x.min(x);
            max_x = max_x.max(x);
            min_y = min_y.min(y);
            max_y = max_y.max(y);
        }
    }
    if min_x.is_finite() && max_x.is_finite() && min_y.is_finite() && max_y.is_finite() {
        let zig = (gap * 0.28).clamp(0.8, 3.0);
        let push_poly = |dst: &mut Vec<[f32; 4]>, pts: &[[f64; 2]]| {
            for w in pts.windows(2) {
                dst.push([
                    w[0][0] as f32,
                    w[0][1] as f32,
                    w[1][0] as f32,
                    w[1][1] as f32,
                ]);
            }
        };
        for edge_pos in [lo, lo + gap] {
            if vertical_break {
                let mid_x = 0.5 * (min_x + max_x);
                let qx = (max_x - min_x) * 0.14;
                push_poly(
                    &mut hlr.visible,
                    &[
                        [min_x - zig, edge_pos],
                        [mid_x - qx, edge_pos],
                        [mid_x - qx * 0.3, edge_pos + zig],
                        [mid_x + qx * 0.3, edge_pos - zig],
                        [mid_x + qx, edge_pos],
                        [max_x + zig, edge_pos],
                    ],
                );
            } else {
                let mid_y = 0.5 * (min_y + max_y);
                let qy = (max_y - min_y) * 0.14;
                push_poly(
                    &mut hlr.visible,
                    &[
                        [edge_pos, min_y - zig],
                        [edge_pos, mid_y - qy],
                        [edge_pos + zig, mid_y - qy * 0.3],
                        [edge_pos - zig, mid_y + qy * 0.3],
                        [edge_pos, mid_y + qy],
                        [edge_pos, max_y + zig],
                    ],
                );
            }
        }
        hlr.min_x = min_x;
        hlr.max_x = max_x;
        hlr.min_y = min_y;
        hlr.max_y = max_y;
    }
    true
}

fn pick_iso_scale(raw_scale: f64) -> (f64, String) {
    // ISO 5455 standard scales; strictly requires raw_scale >= s so views never overflow borders.
    let standards: &[(f64, &str)] = &[
        (10.0, "10:1"),
        (5.0, "5:1"),
        (2.0, "2:1"),
        (1.0, "1:1"),
        (0.5, "1:2"),
        (0.25, "1:4"),
        (0.2, "1:5"),
        (0.1, "1:10"),
        (0.05, "1:20"),
        (0.04, "1:25"),
        (0.02, "1:50"),
        (0.01, "1:100"),
        (0.005, "1:200"),
        (0.002, "1:500"),
    ];
    for &(s, lbl) in standards {
        if raw_scale >= s {
            return (s, lbl.to_string());
        }
    }
    let denom = (1.0 / raw_scale.max(1e-6)).ceil().max(1000.0) as u64;
    (1.0 / denom as f64, format!("1:{denom}"))
}

pub fn generate_drawing(
    part_doc: &PartDocument,
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    mass_grams: f64,
    config: &DrawingDocument,
) -> DrawingOutput {
    let (sw, sh) = config.active_sheet_dims();

    // 1. Project 4 views via OpenCASCADE HLRBRep_Algo (ISO 128-30 First-Angle / Method E):
    //    - Front (+Z) top-left
    //    - Left side view (-X) placed to the RIGHT of Front
    //    - Top (+Y) placed BELOW Front
    let front = solid.project_hlr([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.25);
    let top = solid.project_hlr([0.0, 1.0, 0.0], [0.0, 0.0, -1.0], 0.25);
    let left = solid.project_hlr([-1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 0.25);
    let iso = solid.project_hlr([1.0, 0.78, 1.0], [0.0, 1.0, 0.0], 0.30);

    // Optional section view (half-cut at Z midpoint via scale-free section_half_space + OCCT section_slice_2d contour)
    let (section_hlr, section_contours) = if config.include_section_view {
        let zmid = 0.5 * (mass_props.bbox_min[2] + mass_props.bbox_max[2]);
        let slice = solid.section_slice_2d(PlaneFrame::front().offset(zmid), 0.25);
        let hlr = solid
            .section_half_space([0.0, 0.0, 1.0], zmid)
            .ok()
            .map(|sliced| sliced.project_hlr([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.25));
        (hlr, slice.visible)
    } else {
        (None, Vec::new())
    };

    // Determine common ISO drawing scale that comfortably fits all 4 quadrants
    let max_span = [
        front.max_x - front.min_x,
        front.max_y - front.min_y,
        top.max_x - top.min_x,
        top.max_y - top.min_y,
        left.max_x - left.min_x,
        left.max_y - left.min_y,
        iso.max_x - iso.min_x,
        iso.max_y - iso.min_y,
    ]
    .into_iter()
    .fold(10.0_f64, f64::max);

    let cell_w = (sw - 40.0) * 0.42;
    let cell_h = (sh - 58.0) * 0.42;
    let raw_scale = (cell_w.min(cell_h)) / max_span.max(1.0);
    let (scale, scale_label) = pick_iso_scale(raw_scale);

    // Quadrant centers (ISO First-Angle / European projection layout) + user interactive view offsets
    let shift_view = |name: &str, base: [f64; 2]| -> [f64; 2] {
        let off = config
            .view_offsets_mm
            .get(name)
            .or_else(|| {
                if name == "left" {
                    config.view_offsets_mm.get("right")
                } else {
                    None
                }
            })
            .copied()
            .unwrap_or([0.0, 0.0]);
        [
            (base[0] + off[0]).clamp(30.0, sw - 30.0),
            (base[1] + off[1]).clamp(24.0, sh - 44.0),
        ]
    };
    let c_front = shift_view("front", [sw * 0.27, sh * 0.30]);
    let c_left = shift_view("left", [sw * 0.70, sh * 0.30]);
    let c_top = shift_view("top", [sw * 0.27, sh * 0.72]);
    let c_fourth = shift_view(
        if section_hlr.is_some() {
            "section"
        } else {
            "iso"
        },
        [sw * 0.70, sh * 0.65],
    );

    let mut views = vec![
        DrawingViewSheet {
            name: "front".into(),
            label: "VORDERANSICHT".into(),
            center_mm: c_front,
            scale,
            hlr: front,
        },
        DrawingViewSheet {
            name: "left".into(),
            label: "SEITENANSICHT LINKS".into(),
            center_mm: c_left,
            scale,
            hlr: left,
        },
        DrawingViewSheet {
            name: "top".into(),
            label: "DRAUFSICHT".into(),
            center_mm: c_top,
            scale,
            hlr: top,
        },
    ];

    if let Some(sec) = section_hlr {
        views.push(DrawingViewSheet {
            name: "section".into(),
            label: "SCHNITT A–A".into(),
            center_mm: c_fourth,
            scale,
            hlr: sec,
        });
    } else {
        views.push(DrawingViewSheet {
            name: "iso".into(),
            label: "ISOMETRIE".into(),
            center_mm: c_fourth,
            scale: scale * 0.85,
            hlr: iso,
        });
    }

    // Optional Auxiliary Views via real OpenCASCADE HLR projection along arbitrary 3D direction
    for (idx, aux) in config.auxiliary_views.iter().enumerate() {
        let len =
            (aux.direction[0].powi(2) + aux.direction[1].powi(2) + aux.direction[2].powi(2)).sqrt();
        let dir = if len > 1e-9 && len.is_finite() {
            [
                aux.direction[0] / len,
                aux.direction[1] / len,
                aux.direction[2] / len,
            ]
        } else {
            let inv = 1.0 / 3.0_f64.sqrt();
            [inv, inv, inv]
        };
        let up_dir = if dir[1].abs() < 0.95 {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, -1.0]
        };
        let aux_hlr = solid.project_hlr(dir, up_dir, 0.25);
        let lbl = if aux.label.trim().is_empty() {
            format!("H{}", idx + 1)
        } else {
            aux.label.trim().to_string()
        };
        let view_name = format!("aux_{}", lbl.to_ascii_lowercase());
        let aux_span = (aux_hlr.max_x - aux_hlr.min_x)
            .max(aux_hlr.max_y - aux_hlr.min_y)
            .max(1.0);
        let max_aux_box = (sw * 0.22).min(sh * 0.28).max(24.0);
        let aux_scale = scale.min(max_aux_box / aux_span);
        let base_y = (sh * 0.48 + ((idx % 2) as f64) * 26.0 - ((idx / 2) as f64) * 22.0)
            .clamp(30.0, sh - 46.0);
        let base_x = (sw * 0.49 + ((idx / 2) as f64) * 24.0).clamp(36.0, sw - 36.0);
        let c_aux = shift_view(&view_name, [base_x, base_y]);
        views.push(DrawingViewSheet {
            name: view_name,
            label: format!("HILFSANSICHT {lbl}"),
            center_mm: c_aux,
            scale: aux_scale,
            hlr: aux_hlr,
        });
    }

    // Optional Stepped Offset Section Views (`STUFENSCHNITT A-A`): slice B-Rep at each step offset
    // and combine cross-section bands into a composite section projection.
    for (idx, osec) in config.offset_sections.iter().enumerate() {
        let valid_offsets: Vec<f64> = osec
            .step_offsets_mm
            .iter()
            .copied()
            .filter(|v| v.is_finite())
            .collect();
        if valid_offsets.is_empty() {
            continue;
        }
        let base_frame = match osec.axis.trim().to_ascii_uppercase().as_str() {
            "X" => PlaneFrame::right(),
            "Y" => PlaneFrame::top(),
            _ => PlaneFrame::front(),
        };
        let mut combined_visible: Vec<[f32; 4]> = Vec::new();
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        let n_steps = valid_offsets.len();
        let u_lo = match osec.axis.trim().to_ascii_uppercase().as_str() {
            "X" => mass_props.bbox_min[2],
            _ => mass_props.bbox_min[0],
        };
        let u_hi = match osec.axis.trim().to_ascii_uppercase().as_str() {
            "X" => mass_props.bbox_max[2],
            _ => mass_props.bbox_max[0],
        };
        let u_span = (u_hi - u_lo).max(1e-3);

        for (si, &off) in valid_offsets.iter().enumerate() {
            let slice = solid.section_slice_2d(base_frame.offset(off), 0.25);
            let band_lo = u_lo + (si as f64 / n_steps as f64) * u_span - 1e-3;
            let band_hi = u_lo + ((si + 1) as f64 / n_steps as f64) * u_span + 1e-3;
            for seg in slice.visible {
                let mid_u = 0.5 * (seg[0] as f64 + seg[2] as f64);
                let in_band = n_steps == 1 || (mid_u >= band_lo && mid_u <= band_hi);
                if in_band {
                    min_x = min_x.min(seg[0] as f64).min(seg[2] as f64);
                    max_x = max_x.max(seg[0] as f64).max(seg[2] as f64);
                    min_y = min_y.min(seg[1] as f64).min(seg[3] as f64);
                    max_y = max_y.max(seg[1] as f64).max(seg[3] as f64);
                    combined_visible.push(seg);
                }
            }
            // Add stepped transition indicator line between adjacent offset bands
            if si + 1 < n_steps && min_y.is_finite() && max_y.is_finite() {
                let split_x = (u_lo + ((si + 1) as f64 / n_steps as f64) * u_span) as f32;
                combined_visible.push([split_x, min_y as f32, split_x, max_y as f32]);
            }
        }
        if !combined_visible.is_empty() && min_x.is_finite() && max_x.is_finite() {
            let lbl = if osec.label.trim().is_empty() {
                format!("S{}", idx + 1)
            } else {
                osec.label.trim().to_string()
            };
            let view_name = format!("offset_section_{}", lbl.to_ascii_lowercase());
            let osec_hlr = HlrView2D {
                visible: combined_visible,
                hidden: Vec::new(),
                min_x,
                max_x,
                min_y,
                max_y,
            };
            let osec_span = (max_x - min_x).max(max_y - min_y).max(1.0);
            let max_box = (sw * 0.24).min(sh * 0.28).max(26.0);
            let osec_scale = scale.min(max_box / osec_span);
            let base_x = (sw * 0.50 + (idx as f64) * 20.0).clamp(36.0, sw - 36.0);
            let base_y = (sh * 0.72 - (idx as f64) * 18.0).clamp(30.0, sh - 46.0);
            views.push(DrawingViewSheet {
                name: view_name.clone(),
                label: format!("STUFENSCHNITT {lbl}-{lbl}"),
                center_mm: shift_view(&view_name, [base_x, base_y]),
                scale: osec_scale,
                hlr: osec_hlr,
            });
        }
    }

    // Optional Broken Views (`BRUCHANSICHT`): geometrically compress long spans and add ISO zig-zag break lines
    for bspec in &config.broken_views {
        if !bspec.break_start_mm.is_finite()
            || !bspec.break_end_mm.is_finite()
            || !bspec.visual_gap_mm.is_finite()
        {
            continue;
        }
        let target_name = bspec.view_name.trim().to_ascii_lowercase();
        for v in &mut views {
            if v.name.to_ascii_lowercase() == target_name
                && apply_broken_view_to_hlr(&mut v.hlr, bspec)
                && !v.label.contains("BRUCHANSICHT")
            {
                v.label.push_str(" (BRUCHANSICHT)");
            }
        }
    }

    // Extract automatic ISO reference dimensions — explicitly marked as (REF) / non-binding
    let dx = (mass_props.bbox_max[0] - mass_props.bbox_min[0]).abs();
    let dy = (mass_props.bbox_max[1] - mass_props.bbox_min[1]).abs();
    let dz = (mass_props.bbox_max[2] - mass_props.bbox_min[2]).abs();
    let mut dimensions = vec![
        AutoDimension {
            label: "Gesamtbreite X (REF)".into(),
            value_mm: dx,
            view_name: "front".into(),
            is_reference: true,
        },
        AutoDimension {
            label: "Gesamthöhe Y (REF)".into(),
            value_mm: dy,
            view_name: "front".into(),
            is_reference: true,
        },
        AutoDimension {
            label: "Gesamttiefe Z (REF)".into(),
            value_mm: dz,
            view_name: "top".into(),
            is_reference: true,
        },
    ];

    let mut cyl_diams: Vec<f64> = mesh
        .faces
        .iter()
        .filter(|f| f.is_cylindrical && f.radius_mm > 0.5)
        .map(|f| (f.radius_mm * 20.0).round() / 10.0)
        .collect();
    cyl_diams.sort_by(|a, b| b.partial_cmp(a).unwrap_or(std::cmp::Ordering::Equal));
    cyl_diams.dedup_by(|a, b| (*a - *b).abs() < 0.2);
    if let Some(&outer_d) = cyl_diams.first() {
        dimensions.push(AutoDimension {
            label: "Haupt-Ø außen (REF)".into(),
            value_mm: outer_d,
            view_name: "top".into(),
            is_reference: true,
        });
    }
    if cyl_diams.len() >= 2 {
        let inner_d = cyl_diams[cyl_diams.len() - 1];
        dimensions.push(AutoDimension {
            label: "Bohrungs-Ø (REF)".into(),
            value_mm: inner_d,
            view_name: "top".into(),
            is_reference: true,
        });
    }

    let mut cfg = config.clone();
    if cfg.title.trim().is_empty() {
        cfg.title = part_doc.name.clone();
    }
    if cfg.part_number.trim().is_empty() {
        cfg.part_number = DrawingDocument::for_part(part_doc).part_number;
    }

    // Re-evaluate 3D-associative dimensions against current rebuilt B-Rep & projected views
    update_associative_dimensions(&mut cfg.manual_dimensions, &views, mesh, mass_props);

    let (centerlines, pitch_circles) = if cfg.show_centerlines {
        extract_drawing_centerlines(&views, mesh)
    } else {
        (Vec::new(), Vec::new())
    };

    let (explicit_threads, detected_knurls) =
        collect_resolved_explicit_threads_and_knurls(part_doc, mesh);
    let detected_threads = recognize_threads_from_mesh(mesh, &explicit_threads);
    let hole_table = extract_hole_table(mesh, &detected_threads);

    let model_fingerprint = compute_part_model_fingerprint(part_doc, Some(solid), mass_props, mesh);
    let content_fingerprint = compute_drawing_fingerprint(&cfg, &model_fingerprint);
    let approval_invalidation_reason = cfg.approval_invalidation_reason(&model_fingerprint);
    let approval_valid = approval_invalidation_reason.is_none();

    let mut out = DrawingOutput {
        config: cfg,
        sheet_width_mm: sw,
        sheet_height_mm: sh,
        scale,
        scale_label,
        material_name: part_doc.material.name().to_string(),
        mass_grams,
        volume_cm3: mass_props.volume_mm3 / 1000.0,
        views,
        section_contours,
        dimensions,
        detected_threads,
        detected_knurls,
        hole_table,
        centerlines,
        pitch_circles,
        model_fingerprint,
        content_fingerprint,
        approval_valid,
        approval_invalidation_reason,
        svg: String::new(),
    };
    out.svg = render_drawing_svg(&out);
    out
}

/// Projects a 3D model point `[x, y, z]` into sheet `(sx, sy)` coordinates of a standard orthographic view.
fn project_model_pt_to_view_sheet(view: &DrawingViewSheet, p: [f64; 3]) -> Option<[f64; 2]> {
    let (u, v) = match view.name.to_ascii_lowercase().as_str() {
        "front" | "section" => (p[0], p[1]),
        "top" => (p[0], -p[2]),
        "left" => (-p[2], p[1]),
        _ => return None,
    };
    let hlr_cx = 0.5 * (view.hlr.min_x + view.hlr.max_x);
    let hlr_cy = 0.5 * (view.hlr.min_y + view.hlr.max_y);
    let sx = view.center_mm[0] + (u - hlr_cx) * view.scale;
    let sy = view.center_mm[1] - (v - hlr_cy) * view.scale;
    Some([sx, sy])
}

/// Recomputes 2D endpoints and numeric value text for all associative dimensions anchored to 3D B-Rep topology.
fn update_associative_dimensions(
    dims: &mut [ManualDimension],
    views: &[DrawingViewSheet],
    mesh: &RenderMesh,
    mass_props: &MassProperties,
) {
    for dim in dims.iter_mut() {
        let Some(ref target) = dim.associative else {
            continue;
        };
        match target {
            AssociativeDimTarget::BboxSpan { view_name, axis } => {
                let vname = view_name.trim().to_ascii_lowercase();
                let Some(view) = views.iter().find(|v| v.name.to_ascii_lowercase() == vname) else {
                    dim.orphaned = true;
                    continue;
                };
                let (bmin, bmax) = (mass_props.bbox_min, mass_props.bbox_max);
                let (p1, p2, span_mm, is_vert) = match axis.trim().to_ascii_uppercase().as_str() {
                    "Y" => (
                        [bmax[0], bmin[1], 0.5 * (bmin[2] + bmax[2])],
                        [bmax[0], bmax[1], 0.5 * (bmin[2] + bmax[2])],
                        (bmax[1] - bmin[1]).abs(),
                        true,
                    ),
                    "Z" => (
                        [0.5 * (bmin[0] + bmax[0]), bmax[1], bmin[2]],
                        [0.5 * (bmin[0] + bmax[0]), bmax[1], bmax[2]],
                        (bmax[2] - bmin[2]).abs(),
                        false,
                    ),
                    _ => (
                        [bmin[0], bmax[1], 0.5 * (bmin[2] + bmax[2])],
                        [bmax[0], bmax[1], 0.5 * (bmin[2] + bmax[2])],
                        (bmax[0] - bmin[0]).abs(),
                        false,
                    ),
                };
                if let (Some(s1), Some(s2)) = (
                    project_model_pt_to_view_sheet(view, p1),
                    project_model_pt_to_view_sheet(view, p2),
                ) {
                    let off = 6.0;
                    if is_vert {
                        dim.x1_mm = s1[0] + off;
                        dim.y1_mm = s1[1];
                        dim.x2_mm = s2[0] + off;
                        dim.y2_mm = s2[1];
                        dim.text_x_mm = s1[0] + off + 4.0;
                        dim.text_y_mm = 0.5 * (s1[1] + s2[1]);
                    } else {
                        dim.x1_mm = s1[0];
                        dim.y1_mm = s1[1] - off;
                        dim.x2_mm = s2[0];
                        dim.y2_mm = s2[1] - off;
                        dim.text_x_mm = 0.5 * (s1[0] + s2[0]);
                        dim.text_y_mm = s1[1] - off - 1.5;
                    }
                    dim.value_text = format!("{span_mm:.2}");
                    dim.orphaned = false;
                } else {
                    dim.orphaned = true;
                }
            }
            AssociativeDimTarget::CylinderDiameter {
                view_name, face_id, ..
            } => {
                let vname = view_name.trim().to_ascii_lowercase();
                let Some(view) = views.iter().find(|v| v.name.to_ascii_lowercase() == vname) else {
                    dim.orphaned = true;
                    continue;
                };
                let face_opt = mesh
                    .faces
                    .iter()
                    .find(|f| f.id == *face_id && f.is_cylindrical && f.radius_mm > 0.05);
                if let Some(face) = face_opt {
                    let c3 = [
                        face.centroid[0] as f64,
                        face.centroid[1] as f64,
                        face.centroid[2] as f64,
                    ];
                    if let Some(sc) = project_model_pt_to_view_sheet(view, c3) {
                        let r_sh = face.radius_mm * view.scale;
                        dim.x1_mm = sc[0] - r_sh * 0.707;
                        dim.y1_mm = sc[1] - r_sh * 0.707;
                        dim.x2_mm = sc[0] + r_sh * 0.707;
                        dim.y2_mm = sc[1] + r_sh * 0.707;
                        dim.text_x_mm = sc[0] + r_sh + 6.0;
                        dim.text_y_mm = sc[1] - r_sh * 0.5;
                        dim.value_text = format!("{:.2}", 2.0 * face.radius_mm);
                        dim.orphaned = false;
                    } else {
                        dim.orphaned = true;
                    }
                } else {
                    dim.orphaned = true;
                }
            }
            AssociativeDimTarget::FaceToFaceDistance {
                view_name,
                face_a_id,
                face_b_id,
                ..
            } => {
                let vname = view_name.trim().to_ascii_lowercase();
                let Some(view) = views.iter().find(|v| v.name.to_ascii_lowercase() == vname) else {
                    dim.orphaned = true;
                    continue;
                };
                let fa = mesh
                    .faces
                    .iter()
                    .find(|f| f.id == *face_a_id && f.is_planar);
                let fb = mesh
                    .faces
                    .iter()
                    .find(|f| f.id == *face_b_id && f.is_planar);
                if let (Some(a), Some(b)) = (fa, fb) {
                    let na = [a.normal[0] as f64, a.normal[1] as f64, a.normal[2] as f64];
                    let ca = [
                        a.centroid[0] as f64,
                        a.centroid[1] as f64,
                        a.centroid[2] as f64,
                    ];
                    let cb = [
                        b.centroid[0] as f64,
                        b.centroid[1] as f64,
                        b.centroid[2] as f64,
                    ];
                    let dist = ((cb[0] - ca[0]) * na[0]
                        + (cb[1] - ca[1]) * na[1]
                        + (cb[2] - ca[2]) * na[2])
                        .abs();
                    if let (Some(s1), Some(s2)) = (
                        project_model_pt_to_view_sheet(view, ca),
                        project_model_pt_to_view_sheet(view, cb),
                    ) {
                        dim.x1_mm = s1[0];
                        dim.y1_mm = s1[1];
                        dim.x2_mm = s2[0];
                        dim.y2_mm = s2[1];
                        dim.text_x_mm = 0.5 * (s1[0] + s2[0]);
                        dim.text_y_mm = 0.5 * (s1[1] + s2[1]) - 3.0;
                        dim.value_text = format!("{dist:.2}");
                        dim.orphaned = false;
                    } else {
                        dim.orphaned = true;
                    }
                } else {
                    dim.orphaned = true;
                }
            }
        }
    }
}

/// Extracts ISO 128 centermarks for axis-aligned cylindrical features and automatically detects
/// circular bolt-circle patterns (`Lochkreise`) of >= 3 co-radial equal-diameter holes.
fn extract_drawing_centerlines(
    views: &[DrawingViewSheet],
    mesh: &RenderMesh,
) -> (Vec<CenterlineMark>, Vec<PitchCircleMark>) {
    let mut marks: Vec<CenterlineMark> = Vec::new();
    let mut pcds: Vec<PitchCircleMark> = Vec::new();

    for view in views {
        let view_axis: [f64; 3] = match view.name.to_ascii_lowercase().as_str() {
            "front" => [0.0, 0.0, 1.0],
            "top" => [0.0, 1.0, 0.0],
            "left" => [1.0, 0.0, 0.0],
            _ => continue,
        };

        let mut view_marks: Vec<(f64, f64, f64, f64)> = Vec::new();
        for f in &mesh.faces {
            if !f.is_cylindrical || f.radius_mm < 0.4 {
                continue;
            }
            let ax = [f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64];
            let dot = (ax[0] * view_axis[0] + ax[1] * view_axis[1] + ax[2] * view_axis[2]).abs();
            if dot < 0.92 {
                continue;
            }
            let c3 = [
                f.centroid[0] as f64,
                f.centroid[1] as f64,
                f.centroid[2] as f64,
            ];
            let Some([sx, sy]) = project_model_pt_to_view_sheet(view, c3) else {
                continue;
            };
            let r_sheet = f.radius_mm * view.scale;
            if r_sheet < 0.8 {
                continue;
            }
            // Deduplicate coaxial cylindrical segments on the same view center
            if let Some(existing) = view_marks
                .iter_mut()
                .find(|m| (m.0 - sx).hypot(m.1 - sy) < 0.6)
            {
                if r_sheet > existing.2 {
                    existing.2 = r_sheet;
                    existing.3 = 2.0 * f.radius_mm;
                }
            } else {
                view_marks.push((sx, sy, r_sheet, 2.0 * f.radius_mm));
            }
        }

        for &(sx, sy, r_sh, dia3d) in &view_marks {
            marks.push(CenterlineMark {
                view_name: view.name.clone(),
                cx_mm: sx,
                cy_mm: sy,
                radius_sheet_mm: r_sh,
                diameter_3d_mm: dia3d,
            });
        }

        // Detect Bolt-Circle Pitch Circles (Lochkreise): >= 3 holes with equal diameter on a shared ring
        if view_marks.len() >= 3 {
            let mut used = vec![false; view_marks.len()];
            for i in 0..view_marks.len() {
                if used[i] {
                    continue;
                }
                let d_ref = view_marks[i].3;
                let group: Vec<usize> = (i..view_marks.len())
                    .filter(|&j| !used[j] && (view_marks[j].3 - d_ref).abs() < 0.25)
                    .collect();
                if group.len() < 3 {
                    continue;
                }
                let cx = group.iter().map(|&k| view_marks[k].0).sum::<f64>() / (group.len() as f64);
                let cy = group.iter().map(|&k| view_marks[k].1).sum::<f64>() / (group.len() as f64);
                let radii: Vec<f64> = group
                    .iter()
                    .map(|&k| (view_marks[k].0 - cx).hypot(view_marks[k].1 - cy))
                    .collect();
                let r_mean = radii.iter().sum::<f64>() / (radii.len() as f64);
                if r_mean > 3.0
                    && radii
                        .iter()
                        .all(|&r| (r - r_mean).abs() <= (r_mean * 0.03).max(0.5))
                {
                    for &k in &group {
                        used[k] = true;
                    }
                    let pcd_3d = (2.0 * r_mean / view.scale.max(1e-6)).max(1.0);
                    pcds.push(PitchCircleMark {
                        view_name: view.name.clone(),
                        cx_mm: cx,
                        cy_mm: cy,
                        pcd_radius_sheet_mm: r_mean,
                        pcd_diameter_3d_mm: pcd_3d,
                        hole_count: group.len(),
                    });
                }
            }
        }
    }

    (marks, pcds)
}

/// Generates a full ISO assembly drawing with live BOM table, numbered balloons,
/// real assembly material summary, optional exploded view (`config.exploded`), and
/// true assembly B-Rep + BOM cryptographic fingerprint.
pub fn generate_assembly_drawing(
    asm_name: &str,
    asm_out: &AssemblyBuildOutput,
    base_cfg: Option<&DrawingDocument>,
) -> Option<DrawingOutput> {
    let mut cfg = base_cfg.cloned().unwrap_or_default();
    cfg.title = asm_name.to_string();
    cfg.bom_items = asm_out.bom.clone();

    let synthesized_exploded = if cfg.exploded && asm_out.exploded_compound_solid.is_none() {
        let mut acc: Option<BrepSolid> = None;
        for (ord, part) in asm_out.component_parts.iter().enumerate() {
            let shifted = if ord == 0 {
                part.solid.deep_copy().ok()
            } else {
                let mp_p = part.solid.mass_properties();
                let sign = if mp_p.center_of_mass[1] >= 0.0 {
                    1.0
                } else {
                    -1.0
                };
                let dy = sign * (22.0 + (ord as f64) * 28.0);
                part.solid.transformed([0.0, dy, 0.0], [0.0; 3]).ok()
            };
            if let Some(s) = shifted {
                acc = match acc {
                    None => Some(s),
                    Some(cur) => cur.combine_compound(&s).ok().or(Some(cur)),
                };
            }
        }
        acc
    } else {
        None
    };

    let solid = if cfg.exploded {
        asm_out
            .exploded_compound_solid
            .as_ref()
            .or(synthesized_exploded.as_ref())
            .or(asm_out.compound_solid.as_ref())?
    } else {
        asm_out.compound_solid.as_ref()?
    };

    if cfg.exploded {
        // Exploded assemblies display an isometric exploded view instead of a cut section
        cfg.include_section_view = false;
    }

    let mp = solid.mass_properties();
    let mesh = solid.tessellate(0.3, 0.3);
    let dummy_part = PartDocument::empty(asm_name);
    let mut out = generate_drawing(
        &dummy_part,
        solid,
        &mesh,
        &mp,
        asm_out.total_mass_grams,
        &cfg,
    );

    if cfg.exploded {
        if let Some(iso_view) = out.views.iter_mut().find(|v| v.name == "iso") {
            iso_view.name = "exploded".into();
            iso_view.label = "EXPLOSIONSANSICHT".into();
        }
    }

    // Derive real assembly material description from BOM items
    let mut unique_mats: Vec<String> = Vec::new();
    for item in &asm_out.bom {
        let m = item.material.trim();
        if !m.is_empty() && !unique_mats.iter().any(|x| x == m) {
            unique_mats.push(m.to_string());
        }
    }
    out.material_name = match unique_mats.len() {
        0 => "Siehe Stueckliste".to_string(),
        1 => unique_mats[0].clone(),
        _ => format!("Siehe Stueckliste ({})", unique_mats.join(", ")),
    };

    // Compute true assembly fingerprint covering component poses, BOM materials/quantities & compound B-Rep
    let mut fp_payload = String::with_capacity(2048);
    let _ = write!(
        fp_payload,
        "ASM:{asm_name}|mass:{:.4}|vol:{:.4}",
        asm_out.total_mass_grams, mp.volume_mm3
    );
    if let Ok(brep_txt) = solid.brep_ascii() {
        fp_payload.push_str("|BREP:");
        fp_payload.push_str(&sha256_hex(brep_txt.as_bytes()));
    }
    for c in &asm_out.components {
        let _ = write!(
            fp_payload,
            "|COMP:{}:{}:{:.3},{:.3},{:.3}:{:.3},{:.3},{:.3}:{:.3}",
            c.id,
            c.part_number,
            c.translation_mm[0],
            c.translation_mm[1],
            c.translation_mm[2],
            c.rotation_deg[0],
            c.rotation_deg[1],
            c.rotation_deg[2],
            c.mass_grams
        );
    }
    for b in &asm_out.bom {
        let _ = write!(
            fp_payload,
            "|BOM:{}:{}:{}:{}:{}:{:.3}",
            b.item_no, b.part_number, b.name, b.material, b.quantity, b.unit_mass_grams
        );
    }
    out.model_fingerprint = sha256_hex(fp_payload.as_bytes());
    out.content_fingerprint = compute_drawing_fingerprint(&out.config, &out.model_fingerprint);
    out.approval_invalidation_reason = out
        .config
        .approval_invalidation_reason(&out.model_fingerprint);
    out.approval_valid = out.approval_invalidation_reason.is_none();
    out.svg = render_drawing_svg(&out);
    Some(out)
}

fn map_view_pt(v: &DrawingViewSheet, x: f32, y: f32) -> (f64, f64) {
    let cx = 0.5 * (v.hlr.min_x + v.hlr.max_x);
    let cy = 0.5 * (v.hlr.min_y + v.hlr.max_y);
    let sx = v.center_mm[0] + (x as f64 - cx) * v.scale;
    let sy = v.center_mm[1] - (y as f64 - cy) * v.scale;
    (sx, sy)
}

#[derive(Debug, Clone)]
struct ProjectedThreadSymbol {
    cx_mm: f64,
    cy_mm: f64,
    r_arc_mm: f64,
    leader_x_mm: f64,
    leader_y_mm: f64,
    callout: String,
}

/// Returns `(view_dir, hlr_x_axis, hlr_y_axis)` matching OCCT `HLRAlgo_Projector` in `project_hlr_view`.
fn orthogonal_view_frame(view_name: &str) -> Option<([f64; 3], [f64; 3], [f64; 3])> {
    match view_name {
        "front" => Some(([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
        "top" => Some(([0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0])),
        "left" => Some(([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0])),
        "right" => Some(([1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0])),
        _ => None,
    }
}

fn projected_threads_for_view(
    v: &DrawingViewSheet,
    threads: &[DetectedThread],
) -> Vec<ProjectedThreadSymbol> {
    let Some((vdir, xax, yax)) = orthogonal_view_frame(&v.name) else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for (idx, th) in threads.iter().enumerate() {
        let len = (th.axis_dir[0].powi(2) + th.axis_dir[1].powi(2) + th.axis_dir[2].powi(2)).sqrt();
        if len < 1e-9 {
            continue;
        }
        let adir = [
            th.axis_dir[0] / len,
            th.axis_dir[1] / len,
            th.axis_dir[2] / len,
        ];
        let align = (adir[0] * vdir[0] + adir[1] * vdir[1] + adir[2] * vdir[2]).abs();
        if align <= 0.92 {
            continue;
        }
        let u =
            th.axis_origin[0] * xax[0] + th.axis_origin[1] * xax[1] + th.axis_origin[2] * xax[2];
        let w =
            th.axis_origin[0] * yax[0] + th.axis_origin[1] * yax[1] + th.axis_origin[2] * yax[2];
        let (cx_mm, cy_mm) = map_view_pt(v, u as f32, w as f32);

        // DIN ISO 6410-1: internal thread 3/4 thin arc sits at nominal_dia/2;
        // external thread 3/4 thin arc sits inside at minor_dia/2.
        let arc_dia_mm = if th.is_internal {
            th.nominal_dia_mm
        } else {
            lookup_thread_spec(&th.designation)
                .map(|s| s.minor_dia_mm)
                .unwrap_or_else(|| {
                    (th.nominal_dia_mm - 1.2268 * th.pitch_mm).max(th.nominal_dia_mm * 0.6)
                })
        };
        let r_arc_mm = (arc_dia_mm * 0.5 * v.scale).max(1.2);
        let spread = ((idx % 4) as f64) * 3.8;
        let leader_x_mm = cx_mm + r_arc_mm + 5.5 + spread;
        let leader_y_mm = cy_mm - r_arc_mm - 4.0 - spread * 0.6;
        let callout = if th.left_hand && !th.designation.to_ascii_uppercase().ends_with("LH") {
            format!("{} LH", th.designation.trim())
        } else {
            th.designation.trim().to_string()
        };
        out.push(ProjectedThreadSymbol {
            cx_mm,
            cy_mm,
            r_arc_mm,
            leader_x_mm,
            leader_y_mm,
            callout,
        });
    }
    out
}

/// Computes ISO 45-degree section hatch segments in sheet coordinates (`[x0, y0, x1, y1]`)
/// directly from exact OCCT `section_contours` using even-odd rotated scanline clipping
/// (automatically preserves hollow bores and disjoint islands).
fn compute_section_hatch_lines(
    section_view: &DrawingViewSheet,
    contours: &[[f32; 4]],
    spacing_mm: f64,
) -> Vec<[f64; 4]> {
    if contours.is_empty() || spacing_mm <= 0.1 {
        return Vec::new();
    }
    let inv_sqrt2 = std::f64::consts::FRAC_1_SQRT_2;
    let mut segs_uv: Vec<(f64, f64, f64, f64)> = Vec::with_capacity(contours.len());
    let mut seen_segs: std::collections::HashSet<((i64, i64), (i64, i64))> =
        std::collections::HashSet::with_capacity(contours.len());
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;

    for s in contours {
        let (x0, y0) = map_view_pt(section_view, s[0], s[1]);
        let (x1, y1) = map_view_pt(section_view, s[2], s[3]);
        // Rotate by -45 deg so 45-deg hatch lines become horizontal lines v = const
        let u0 = (x0 + y0) * inv_sqrt2;
        let v0 = (y0 - x0) * inv_sqrt2;
        let u1 = (x1 + y1) * inv_sqrt2;
        let v1 = (y1 - x1) * inv_sqrt2;
        let q0 = ((u0 * 1000.0).round() as i64, (v0 * 1000.0).round() as i64);
        let q1 = ((u1 * 1000.0).round() as i64, (v1 * 1000.0).round() as i64);
        if q0 == q1 {
            continue;
        }
        let canon = if q0 <= q1 { (q0, q1) } else { (q1, q0) };
        if !seen_segs.insert(canon) {
            continue;
        }
        v_min = v_min.min(v0).min(v1);
        v_max = v_max.max(v0).max(v1);
        segs_uv.push((u0, v0, u1, v1));
    }
    if !v_min.is_finite() || !v_max.is_finite() || v_max - v_min < 0.2 {
        return Vec::new();
    }

    let intersect_scanline = |v_scan: f64, buf: &mut Vec<f64>| {
        buf.clear();
        for &(u0, v0, u1, v1) in &segs_uv {
            if (v0 <= v_scan && v1 > v_scan) || (v1 <= v_scan && v0 > v_scan) {
                let t = (v_scan - v0) / (v1 - v0);
                buf.push(u0 + t * (u1 - u0));
            }
        }
    };

    let mut hatch = Vec::new();
    let mut v = v_min + spacing_mm * 0.5;
    let mut xs: Vec<f64> = Vec::with_capacity(16);
    while v < v_max {
        let mut v_eff = v;
        intersect_scanline(v_eff, &mut xs);
        if xs.len() % 2 == 1 {
            // Perturb scanline slightly off any singular vertex / tolerance seam to preserve even-odd parity
            for eps in [1e-4_f64, -1e-4, 3e-4, -3e-4] {
                intersect_scanline(v + eps, &mut xs);
                if xs.len().is_multiple_of(2) {
                    v_eff = v + eps;
                    break;
                }
            }
        }
        if xs.len().is_multiple_of(2) {
            xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
            for pair in xs.as_chunks::<2>().0 {
                let ua = pair[0];
                let ub = pair[1];
                if ub - ua > 0.25 {
                    // Inverse rotation back to sheet (x, y)
                    let xa = (ua - v_eff) * inv_sqrt2;
                    let ya = (ua + v_eff) * inv_sqrt2;
                    let xb = (ub - v_eff) * inv_sqrt2;
                    let yb = (ub + v_eff) * inv_sqrt2;
                    hatch.push([xa, ya, xb, yb]);
                }
            }
        }
        v += spacing_mm;
    }
    hatch
}

/// Computes balloon center and leader anchor on the primary view for BOM item `idx`.
fn bom_balloon_geometry(drw: &DrawingOutput, idx: usize) -> Option<(f64, f64, f64, f64)> {
    let v0 = drw.views.first()?;
    let w_mm = (v0.hlr.max_x - v0.hlr.min_x) * v0.scale;
    let h_mm = (v0.hlr.max_y - v0.hlr.min_y) * v0.scale;
    let bx_c = v0.center_mm[0] + (w_mm * 0.5 + 10.0).max(26.0) + (idx as f64) * 7.5;
    let by_c = v0.center_mm[1] - (h_mm * 0.5 + 4.0).max(20.0);
    let anchor_x = v0.center_mm[0] + w_mm * (0.28 - (idx as f64 * 0.06).min(0.4));
    let anchor_y = v0.center_mm[1] - h_mm * (0.18 - (idx as f64 * 0.05).min(0.3));
    Some((bx_c, by_c, anchor_x, anchor_y))
}

/// Automatically extracts cylindrical internal bores and recognized internal threads into
/// a sorted DIN-style hole table (`A1`, `A2`, ...).
fn extract_hole_table(
    mesh: &RenderMesh,
    detected_threads: &[DetectedThread],
) -> Vec<HoleTableEntry> {
    struct RawHole {
        axis_ref: [f64; 3],
        axis_dir: [f64; 3],
        t_min: f64,
        t_max: f64,
        radius_mm: f64,
        thread_label: Option<String>,
    }

    let dot3 = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let sub3 = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let add_scaled =
        |a: [f64; 3], b: [f64; 3], s: f64| [a[0] + b[0] * s, a[1] + b[1] * s, a[2] + b[2] * s];
    let pt_axis_dist = |p: [f64; 3], orig: [f64; 3], dir: [f64; 3]| -> f64 {
        let d = sub3(p, orig);
        let proj = dot3(d, dir);
        let rx = d[0] - proj * dir[0];
        let ry = d[1] - proj * dir[1];
        let rz = d[2] - proj * dir[2];
        (rx * rx + ry * ry + rz * rz).sqrt()
    };

    let mut groups: Vec<RawHole> = Vec::new();
    for face in &mesh.faces {
        if !face.is_internal
            || !(face.is_cylindrical || face.surface_type == SurfaceKind::Cylinder)
            || !face.radius_mm.is_finite()
            || face.radius_mm <= 0.25
        {
            continue;
        }
        let Some((axis_ref, dir, t_min, t_max)) = cylinder_face_axial_interval(face, mesh) else {
            continue;
        };
        let p0 = add_scaled(axis_ref, dir, t_min);
        let p1 = add_scaled(axis_ref, dir, t_max);

        let mut merged = false;
        for g in &mut groups {
            if dot3(g.axis_dir, dir).abs() > 0.98
                && (g.radius_mm - face.radius_mm).abs() < 0.15
                && pt_axis_dist(axis_ref, g.axis_ref, g.axis_dir) < 0.25
            {
                let gp0 = dot3(sub3(p0, g.axis_ref), g.axis_dir);
                let gp1 = dot3(sub3(p1, g.axis_ref), g.axis_dir);
                g.t_min = g.t_min.min(gp0).min(gp1);
                g.t_max = g.t_max.max(gp0).max(gp1);
                merged = true;
                break;
            }
        }
        if !merged {
            groups.push(RawHole {
                axis_ref,
                axis_dir: dir,
                t_min,
                t_max,
                radius_mm: face.radius_mm,
                thread_label: None,
            });
        }
    }

    // Match internal detected threads to coaxial cylindrical bores (or add directly if 3D-modeled)
    for th in detected_threads {
        if !th.is_internal {
            continue;
        }
        let len = (th.axis_dir[0].powi(2) + th.axis_dir[1].powi(2) + th.axis_dir[2].powi(2)).sqrt();
        if len < 1e-9 {
            continue;
        }
        let tdir = [
            th.axis_dir[0] / len,
            th.axis_dir[1] / len,
            th.axis_dir[2] / len,
        ];
        let th_lbl = if th.left_hand && !th.designation.to_ascii_uppercase().ends_with("LH") {
            format!("{} LH", th.designation.trim())
        } else {
            th.designation.trim().to_string()
        };

        let mut matched = false;
        for g in &mut groups {
            let tol_r = g.radius_mm.max(th.nominal_dia_mm * 0.5) + 0.6;
            if dot3(g.axis_dir, tdir).abs() > 0.94
                && pt_axis_dist(th.axis_origin, g.axis_ref, g.axis_dir) < tol_r
            {
                g.thread_label = Some(th_lbl.clone());
                if (g.t_max - g.t_min).abs() < 0.1 && th.length_mm > 0.1 {
                    g.t_min = -0.5 * th.length_mm;
                    g.t_max = 0.5 * th.length_mm;
                }
                matched = true;
                break;
            }
        }
        if !matched && th.nominal_dia_mm > 0.5 {
            let half_l = (th.length_mm * 0.5).max(0.5);
            groups.push(RawHole {
                axis_ref: th.axis_origin,
                axis_dir: tdir,
                t_min: -half_l,
                t_max: half_l,
                radius_mm: th.nominal_dia_mm * 0.5,
                thread_label: Some(th_lbl),
            });
        }
    }

    let clean = |v: f64| -> f64 {
        if v.abs() < 1e-4 {
            0.0
        } else {
            (v * 100.0).round() / 100.0
        }
    };

    let mut raw_entries: Vec<(f64, f64, f64, f64, Option<String>)> = groups
        .into_iter()
        .map(|g| {
            let t_mid = 0.5 * (g.t_min + g.t_max);
            let mid = add_scaled(g.axis_ref, g.axis_dir, t_mid);
            let ax = g.axis_dir[0].abs();
            let ay = g.axis_dir[1].abs();
            let az = g.axis_dir[2].abs();
            // Project onto the canonical orthogonal view plane aligned with the bore axis
            let (u, v) = if ay >= ax && ay >= az {
                (mid[0], -mid[2]) // Top plane (PlaneFrame::top)
            } else if az >= ax {
                (mid[0], mid[1]) // Front plane (PlaneFrame::front)
            } else {
                (mid[2], mid[1]) // Left plane
            };
            (
                clean(u),
                clean(v),
                clean(g.radius_mm * 2.0),
                clean((g.t_max - g.t_min).abs()),
                g.thread_label,
            )
        })
        .collect();

    raw_entries.sort_by(|a, b| {
        a.0.total_cmp(&b.0)
            .then_with(|| a.1.total_cmp(&b.1))
            .then_with(|| a.2.total_cmp(&b.2))
    });

    raw_entries
        .into_iter()
        .enumerate()
        .map(
            |(idx, (x_mm, y_mm, diameter_mm, depth_mm, thread_label))| HoleTableEntry {
                tag: format!("A{}", idx + 1),
                x_mm,
                y_mm,
                diameter_mm,
                depth_mm,
                thread_label,
            },
        )
        .collect()
}

/// Picks the best orthogonal view on which to place hole callout tags (`A1`, `A2`, ...).
fn hole_table_callout_view(drw: &DrawingOutput) -> Option<&DrawingViewSheet> {
    if drw.hole_table.is_empty() {
        return drw.views.first();
    }
    let mut best: Option<(&DrawingViewSheet, usize)> = None;
    for cand_name in ["top", "front", "left"] {
        if let Some(v) = drw.views.iter().find(|v| v.name == cand_name) {
            let hits = drw
                .hole_table
                .iter()
                .filter(|h| {
                    h.x_mm > v.hlr.min_x + 0.1
                        && h.x_mm < v.hlr.max_x - 0.1
                        && h.y_mm > v.hlr.min_y + 0.1
                        && h.y_mm < v.hlr.max_y - 0.1
                })
                .count();
            let replace = match best {
                None => true,
                Some((_, best_hits)) => hits > best_hits,
            };
            if replace {
                best = Some((v, hits));
            }
        }
    }
    best.map(|(v, _)| v).or_else(|| drw.views.first())
}

/// Analytically clips a 2D line segment `(x0, y0)-(x1, y1)` against the interior of a circle
/// `(cx, cy, r)`. Returns `None` if the segment lies entirely outside.
fn clip_segment_to_circle(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    cx: f64,
    cy: f64,
    r: f64,
) -> Option<(f64, f64, f64, f64)> {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let a = dx * dx + dy * dy;
    if a < 1e-12 || r <= 1e-9 {
        return None;
    }
    let fx = x0 - cx;
    let fy = y0 - cy;
    let b = 2.0 * (fx * dx + fy * dy);
    let c = fx * fx + fy * fy - r * r;
    let disc = b * b - 4.0 * a * c;
    if disc <= 0.0 {
        return None;
    }
    let sqrt_d = disc.sqrt();
    let t0 = ((-b - sqrt_d) / (2.0 * a)).max(0.0);
    let t1 = ((-b + sqrt_d) / (2.0 * a)).min(1.0);
    if t1 <= t0 + 1e-9 {
        return None;
    }
    Some((x0 + t0 * dx, y0 + t0 * dy, x0 + t1 * dx, y0 + t1 * dy))
}

fn format_detail_scale(zoom_scale: f64) -> String {
    let z = zoom_scale.abs().max(0.1);
    if (z - z.round()).abs() < 1e-3 {
        format!("M {:.0}:1", z.round())
    } else {
        format!("M {z:.1}:1")
    }
}

struct ResolvedDetailView {
    label: String,
    title_text: String,
    src_cx: f64,
    src_cy: f64,
    src_r: f64,
    det_cx: f64,
    det_cy: f64,
    det_r: f64,
    visible_segs: Vec<[f64; 4]>,
    hidden_segs: Vec<[f64; 4]>,
}

/// Resolves all configured `DetailViewSpec` entries into sheet-space callout circles and
/// magnified, analytically clipped detail geometry for SVG, PDF & DXF parity.
fn resolve_detail_views(drw: &DrawingOutput) -> Vec<ResolvedDetailView> {
    let bx = 18.0;
    let by = 8.0;
    let sw = drw.sheet_width_mm;
    let sh = drw.sheet_height_mm;
    let mut out = Vec::new();
    for (idx, spec) in drw.config.detail_views.iter().enumerate() {
        let Some(src_view) = drw
            .views
            .iter()
            .find(|v| v.name.eq_ignore_ascii_case(spec.source_view.trim()))
            .or_else(|| drw.views.first())
        else {
            continue;
        };
        let label = if spec.label.trim().is_empty() {
            ((b'A' + (idx as u8 % 26)) as char).to_string()
        } else {
            spec.label.trim().to_string()
        };
        let cu = spec.center_u_mm;
        let cv = spec.center_v_mm;
        let r_model = spec.radius_mm.abs().max(1.0);
        let zoom = spec.zoom_scale.abs().max(1.0);

        let (src_cx, src_cy) = map_view_pt(src_view, cu as f32, cv as f32);
        let src_r = (r_model * src_view.scale).max(2.5);

        let max_det_r = (sw.min(sh) * 0.16).max(16.0);
        let det_r = (r_model * src_view.scale * zoom).clamp(11.0, max_det_r);
        let eff_scale = det_r / r_model;

        let base_x = (sw - 12.0 - det_r - 4.0).max(bx + det_r + 6.0);
        let base_y = (by + 18.0 + det_r + (idx as f64) * (2.0 * det_r + 14.0))
            .min(sh - 46.0 - det_r)
            .max(by + det_r + 10.0);
        let key = format!("detail_{}", label.to_ascii_lowercase());
        let off = drw
            .config
            .view_offsets_mm
            .get(&key)
            .copied()
            .unwrap_or([0.0, 0.0]);
        let det_cx = (base_x + off[0]).clamp(bx + det_r + 2.0, sw - 10.0 - det_r);
        let det_cy = (base_y + off[1]).clamp(by + det_r + 8.0, sh - 40.0 - det_r);

        let mut visible_segs = Vec::new();
        for s in &src_view.hlr.visible {
            if let Some((u0, v0, u1, v1)) = clip_segment_to_circle(
                s[0] as f64,
                s[1] as f64,
                s[2] as f64,
                s[3] as f64,
                cu,
                cv,
                r_model,
            ) {
                visible_segs.push([
                    det_cx + (u0 - cu) * eff_scale,
                    det_cy - (v0 - cv) * eff_scale,
                    det_cx + (u1 - cu) * eff_scale,
                    det_cy - (v1 - cv) * eff_scale,
                ]);
            }
        }
        let mut hidden_segs = Vec::new();
        if drw.config.show_hidden_lines {
            for s in &src_view.hlr.hidden {
                if let Some((u0, v0, u1, v1)) = clip_segment_to_circle(
                    s[0] as f64,
                    s[1] as f64,
                    s[2] as f64,
                    s[3] as f64,
                    cu,
                    cv,
                    r_model,
                ) {
                    hidden_segs.push([
                        det_cx + (u0 - cu) * eff_scale,
                        det_cy - (v0 - cv) * eff_scale,
                        det_cx + (u1 - cu) * eff_scale,
                        det_cy - (v1 - cv) * eff_scale,
                    ]);
                }
            }
        }

        let title_text = format!("EINZELHEIT {} ({})", label, format_detail_scale(zoom));
        out.push(ResolvedDetailView {
            label,
            title_text,
            src_cx,
            src_cy,
            src_r,
            det_cx,
            det_cy,
            det_r,
            visible_segs,
            hidden_segs,
        });
    }
    out
}

fn format_hole_dia_col(h: &HoleTableEntry) -> String {
    if let Some(ref th) = h.thread_label {
        format!("{th} (Ø{:.1})", h.diameter_mm)
    } else {
        format!("Ø{:.1}", h.diameter_mm)
    }
}

fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

pub fn render_drawing_svg(drw: &DrawingOutput) -> String {
    let sw = drw.sheet_width_mm;
    let sh = drw.sheet_height_mm;
    let mut svg = String::with_capacity(32 * 1024);

    let _ = writeln!(
        svg,
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {sw:.1} {sh:.1}" width="{sw:.1}mm" height="{sh:.1}mm" style="background:#ffffff;font-family:Arial,Helvetica,sans-serif">"##
    );
    // Sheet outer & ISO inner border (20mm left binding margin, 10mm other margins)
    let _ = writeln!(
        svg,
        r##"<rect x="0" y="0" width="{sw:.1}" height="{sh:.1}" fill="#ffffff" stroke="#111827" stroke-width="0.35"/>"##
    );
    let bx = 18.0;
    let by = 8.0;
    let bw = sw - 26.0;
    let bh = sh - 16.0;
    let _ = writeln!(
        svg,
        r##"<rect x="{bx:.1}" y="{by:.1}" width="{bw:.1}" height="{bh:.1}" fill="none" stroke="#111827" stroke-width="0.6"/>"##
    );

    // Zone ticks along borders
    for i in 1..6 {
        let tx = bx + bw * (i as f64) / 6.0;
        let _ = writeln!(
            svg,
            r##"<line x1="{tx:.1}" y1="{by:.1}" x2="{tx:.1}" y2="{:.1}" stroke="#6b7280" stroke-width="0.25"/>"##,
            by - 2.5
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.8" fill="#4b5563" text-anchor="middle">{i}</text>"##,
            tx - bw / 12.0,
            by - 1.5
        );
    }

    // Draw each projected HLR view
    for v in &drw.views {
        let w_mm = (v.hlr.max_x - v.hlr.min_x) * v.scale;
        let h_mm = (v.hlr.max_y - v.hlr.min_y) * v.scale;

        // Centerlines (ISO dash-dot)
        let cx = v.center_mm[0];
        let cy = v.center_mm[1];
        let _ = writeln!(
            svg,
            r##"<line x1="{:.2}" y1="{cy:.2}" x2="{:.2}" y2="{cy:.2}" stroke="#c8102e" stroke-width="0.18" stroke-dasharray="4,1.5,0.6,1.5"/>"##,
            cx - w_mm * 0.56,
            cx + w_mm * 0.56
        );
        let _ = writeln!(
            svg,
            r##"<line x1="{cx:.2}" y1="{:.2}" x2="{cx:.2}" y2="{:.2}" stroke="#c8102e" stroke-width="0.18" stroke-dasharray="4,1.5,0.6,1.5"/>"##,
            cy - h_mm * 0.56,
            cy + h_mm * 0.56
        );

        // Hidden lines (dashed thin)
        if drw.config.show_hidden_lines && !v.hlr.hidden.is_empty() {
            let _ = write!(
                svg,
                r##"<path fill="none" stroke="#64748b" stroke-width="0.22" stroke-dasharray="1.8,1.1" d=""##
            );
            for s in &v.hlr.hidden {
                let (x0, y0) = map_view_pt(v, s[0], s[1]);
                let (x1, y1) = map_view_pt(v, s[2], s[3]);
                let _ = write!(svg, "M{x0:.2} {y0:.2}L{x1:.2} {y1:.2}");
            }
            let _ = writeln!(svg, r##""/>"##);
        }

        // Section 45-degree ISO hatching (strictly clipped to OCCT section_contours)
        if v.name == "section" && !drw.section_contours.is_empty() {
            let hatch_lines = compute_section_hatch_lines(v, &drw.section_contours, 2.2);
            if !hatch_lines.is_empty() {
                let _ = write!(
                    svg,
                    r##"<path fill="none" stroke="#475569" stroke-width="0.18" d=""##
                );
                for h in &hatch_lines {
                    let _ = write!(svg, "M{:.2} {:.2}L{:.2} {:.2}", h[0], h[1], h[2], h[3]);
                }
                let _ = writeln!(svg, r##""/>"##);
            }
        }

        // Visible lines (solid bold)
        if !v.hlr.visible.is_empty() {
            let _ = write!(
                svg,
                r##"<path fill="none" stroke="#111827" stroke-width="0.45" stroke-linecap="round" d=""##
            );
            for s in &v.hlr.visible {
                let (x0, y0) = map_view_pt(v, s[0], s[1]);
                let (x1, y1) = map_view_pt(v, s[2], s[3]);
                let _ = write!(svg, "M{x0:.2} {y0:.2}L{x1:.2} {y1:.2}");
            }
            let _ = writeln!(svg, r##""/>"##);
        }

        // DIN ISO 6410-1 thin 270-deg (3/4) thread circles + callouts on aligned orthogonal views
        for ts in projected_threads_for_view(v, &drw.detected_threads) {
            let x_start = ts.cx_mm + ts.r_arc_mm;
            let y_start = ts.cy_mm;
            let x_end = ts.cx_mm;
            let y_end = ts.cy_mm - ts.r_arc_mm;
            // 270-degree thin arc clockwise in SVG Y-down (leaves top-right quadrant open per DIN ISO 6410-1)
            let _ = writeln!(
                svg,
                r##"<path fill="none" stroke="#111827" stroke-width="0.20" d="M{x_start:.2} {y_start:.2} A{:.2} {:.2} 0 1 1 {x_end:.2} {y_end:.2}"/>"##,
                ts.r_arc_mm, ts.r_arc_mm
            );
            let ax = ts.cx_mm + ts.r_arc_mm * std::f64::consts::FRAC_1_SQRT_2;
            let ay = ts.cy_mm - ts.r_arc_mm * std::f64::consts::FRAC_1_SQRT_2;
            let _ = writeln!(
                svg,
                r##"<line x1="{ax:.2}" y1="{ay:.2}" x2="{:.2}" y2="{:.2}" stroke="#155ec2" stroke-width="0.20"/>"##,
                ts.leader_x_mm, ts.leader_y_mm
            );
            let _ = writeln!(
                svg,
                r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#155ec2" stroke-width="0.20"/>"##,
                ts.leader_x_mm,
                ts.leader_y_mm,
                ts.leader_x_mm + 9.0,
                ts.leader_y_mm
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.2}" y="{:.2}" font-size="2.7" font-weight="bold" fill="#155ec2">{}</text>"##,
                ts.leader_x_mm + 0.8,
                ts.leader_y_mm - 0.8,
                escape_xml(&ts.callout)
            );
        }

        // Automatic ISO reference dimensions on front view (lighter slate-gray italic, explicitly "(REF)")
        if v.name == "front" && w_mm > 2.0 && h_mm > 2.0 {
            let x0 = cx - w_mm * 0.5;
            let x1 = cx + w_mm * 0.5;
            let y_dim = cy + h_mm * 0.5 + 7.0;
            let val_w = v.hlr.max_x - v.hlr.min_x;
            let _ = writeln!(
                svg,
                r##"<line x1="{x0:.2}" y1="{:.2}" x2="{x0:.2}" y2="{:.2}" stroke="#64748b" stroke-width="0.18"/>"##,
                cy + h_mm * 0.5 + 1.0,
                y_dim + 1.8
            );
            let _ = writeln!(
                svg,
                r##"<line x1="{x1:.2}" y1="{:.2}" x2="{x1:.2}" y2="{:.2}" stroke="#64748b" stroke-width="0.18"/>"##,
                cy + h_mm * 0.5 + 1.0,
                y_dim + 1.8
            );
            let _ = writeln!(
                svg,
                r##"<line x1="{x0:.2}" y1="{y_dim:.2}" x2="{x1:.2}" y2="{y_dim:.2}" stroke="#64748b" stroke-width="0.20"/>"##
            );
            let _ = writeln!(
                svg,
                r##"<text x="{cx:.2}" y="{:.2}" font-size="2.7" font-style="italic" fill="#64748b" text-anchor="middle">({:.1}) (REF)</text>"##,
                y_dim - 1.2,
                val_w
            );

            // Height dimension on right side of front view
            let x_dim = x1 + 7.5;
            let y0 = cy - h_mm * 0.5;
            let y1 = cy + h_mm * 0.5;
            let val_h = v.hlr.max_y - v.hlr.min_y;
            let _ = writeln!(
                svg,
                r##"<line x1="{:.2}" y1="{y0:.2}" x2="{:.2}" y2="{y0:.2}" stroke="#64748b" stroke-width="0.18"/>"##,
                x1 + 1.0,
                x_dim + 1.8
            );
            let _ = writeln!(
                svg,
                r##"<line x1="{:.2}" y1="{y1:.2}" x2="{:.2}" y2="{y1:.2}" stroke="#64748b" stroke-width="0.18"/>"##,
                x1 + 1.0,
                x_dim + 1.8
            );
            let _ = writeln!(
                svg,
                r##"<line x1="{x_dim:.2}" y1="{y0:.2}" x2="{x_dim:.2}" y2="{y1:.2}" stroke="#64748b" stroke-width="0.20"/>"##
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.2}" y="{cy:.2}" font-size="2.7" font-style="italic" fill="#64748b" text-anchor="start">({:.1}) (REF)</text>"##,
                x_dim + 1.4,
                val_h
            );
        }

        // View title label
        let lbl_y = cy - h_mm * 0.5 - 3.5;
        let _ = writeln!(
            svg,
            r##"<text x="{cx:.2}" y="{lbl_y:.2}" font-size="3.0" font-weight="bold" fill="#374151" text-anchor="middle">{} ({})</text>"##,
            escape_xml(&v.label),
            escape_xml(&drw.scale_label)
        );
    }

    // Magnified Detail Views (`DetailViewSpec`): source callout circle + circular clipped magnified view
    for dv in resolve_detail_views(drw) {
        // Dashed callout circle & letter on source view
        let _ = writeln!(
            svg,
            r##"<circle cx="{:.2}" cy="{:.2}" r="{:.2}" fill="none" stroke="#c8102e" stroke-width="0.30" stroke-dasharray="2.4,1.2"/>"##,
            dv.src_cx, dv.src_cy, dv.src_r
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.2}" y="{:.2}" font-size="3.4" font-weight="bold" fill="#c8102e">{}</text>"##,
            dv.src_cx + dv.src_r * 0.78 + 1.2,
            dv.src_cy - dv.src_r * 0.78 - 0.8,
            escape_xml(&dv.label)
        );
        // Magnified circular frame
        let _ = writeln!(
            svg,
            r##"<circle cx="{:.2}" cy="{:.2}" r="{:.2}" fill="#ffffff" stroke="#111827" stroke-width="0.35" stroke-dasharray="3.0,1.2"/>"##,
            dv.det_cx, dv.det_cy, dv.det_r
        );
        if !dv.hidden_segs.is_empty() {
            let _ = write!(
                svg,
                r##"<path fill="none" stroke="#64748b" stroke-width="0.22" stroke-dasharray="1.8,1.1" d=""##
            );
            for s in &dv.hidden_segs {
                let _ = write!(svg, "M{:.2} {:.2}L{:.2} {:.2}", s[0], s[1], s[2], s[3]);
            }
            let _ = writeln!(svg, r##""/>"##);
        }
        if !dv.visible_segs.is_empty() {
            let _ = write!(
                svg,
                r##"<path fill="none" stroke="#111827" stroke-width="0.45" stroke-linecap="round" d=""##
            );
            for s in &dv.visible_segs {
                let _ = write!(svg, "M{:.2} {:.2}L{:.2} {:.2}", s[0], s[1], s[2], s[3]);
            }
            let _ = writeln!(svg, r##""/>"##);
        }
        let _ = writeln!(
            svg,
            r##"<text x="{:.2}" y="{:.2}" font-size="3.0" font-weight="bold" fill="#374151" text-anchor="middle">{}</text>"##,
            dv.det_cx,
            dv.det_cy - dv.det_r - 2.4,
            escape_xml(&dv.title_text)
        );
    }

    // Automatic ISO 128 Centermarks & Bolt-Circle Pitch Circles (Mittellinien & Lochkreise)
    for cl in &drw.centerlines {
        let arm = (cl.radius_sheet_mm + 2.2).clamp(3.0, 28.0);
        let _ = writeln!(
            svg,
            r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#0f766e" stroke-width="0.18" stroke-dasharray="4.0,1.2,0.8,1.2"/>"##,
            cl.cx_mm - arm,
            cl.cy_mm,
            cl.cx_mm + arm,
            cl.cy_mm
        );
        let _ = writeln!(
            svg,
            r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#0f766e" stroke-width="0.18" stroke-dasharray="4.0,1.2,0.8,1.2"/>"##,
            cl.cx_mm,
            cl.cy_mm - arm,
            cl.cx_mm,
            cl.cy_mm + arm
        );
    }
    for pcd in &drw.pitch_circles {
        let _ = writeln!(
            svg,
            r##"<circle cx="{:.2}" cy="{:.2}" r="{:.2}" fill="none" stroke="#0f766e" stroke-width="0.20" stroke-dasharray="5.0,1.5,0.8,1.5"/>"##,
            pcd.cx_mm, pcd.cy_mm, pcd.pcd_radius_sheet_mm
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.2}" y="{:.2}" font-size="2.6" fill="#0f766e">LK Ø{:.1} ({}x)</text>"##,
            pcd.cx_mm + pcd.pcd_radius_sheet_mm * 0.72 + 1.5,
            pcd.cy_mm - pcd.pcd_radius_sheet_mm * 0.72 - 1.0,
            pcd.pcd_diameter_3d_mm,
            pcd.hole_count
        );
    }

    // User-placed & 3D-associative verified manufacturing dimensions (amber warning if orphaned)
    for m in &drw.config.manual_dimensions {
        let stroke_col = if m.orphaned { "#d97706" } else { "#0f172a" };
        let _ = writeln!(
            svg,
            r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="{stroke_col}" stroke-width="0.28"/>"##,
            m.x1_mm, m.y1_mm, m.x2_mm, m.y2_mm
        );
        let mut full_lbl = m.formatted_label();
        if m.orphaned {
            full_lbl.push_str(" [VERWAIST]");
        }
        let _ = writeln!(
            svg,
            r##"<text x="{:.2}" y="{:.2}" font-size="3.1" font-weight="bold" fill="{stroke_col}" text-anchor="middle">{}</text>"##,
            m.text_x_mm,
            m.text_y_mm - 1.0,
            escape_xml(&full_lbl)
        );
    }

    // ISO 2553 Welding Symbols (Schweißsymbole)
    for w in &drw.config.weld_symbols {
        let dir = if w.ref_x_mm >= w.arrow_x_mm {
            1.0
        } else {
            -1.0
        };
        let tail_x = w.ref_x_mm + dir * 22.0;
        let _ = writeln!(
            svg,
            r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#111827" stroke-width="0.30"/>"##,
            w.arrow_x_mm, w.arrow_y_mm, w.ref_x_mm, w.ref_y_mm
        );
        let _ = writeln!(
            svg,
            r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#111827" stroke-width="0.32"/>"##,
            w.ref_x_mm, w.ref_y_mm, tail_x, w.ref_y_mm
        );
        // Dashed ISO 2553 identification line
        let id_y = if w.other_side {
            w.ref_y_mm - 1.4
        } else {
            w.ref_y_mm + 1.4
        };
        let _ = writeln!(
            svg,
            r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#111827" stroke-width="0.18" stroke-dasharray="1.8,1.0"/>"##,
            w.ref_x_mm, id_y, tail_x, id_y
        );
        if w.all_around {
            let _ = writeln!(
                svg,
                r##"<circle cx="{:.2}" cy="{:.2}" r="1.4" fill="none" stroke="#111827" stroke-width="0.28"/>"##,
                w.ref_x_mm, w.ref_y_mm
            );
        }
        if w.field_weld {
            let _ = writeln!(
                svg,
                r##"<path d="M{:.2} {:.2} L{:.2} {:.2} L{:.2} {:.2} L{:.2} {:.2} Z" fill="#111827"/>"##,
                w.ref_x_mm,
                w.ref_y_mm,
                w.ref_x_mm,
                w.ref_y_mm - 4.5,
                w.ref_x_mm + dir * 3.2,
                w.ref_y_mm - 3.3,
                w.ref_x_mm,
                w.ref_y_mm - 2.2
            );
        }
        // Geometric ISO 2553 symbol at center of reference line
        let sx = 0.5 * (w.ref_x_mm + tail_x);
        let sy = w.ref_y_mm;
        let sdir = if w.other_side { 1.0 } else { -1.0 };
        match w.kind {
            WeldSymbolKind::Fillet => {
                let _ = writeln!(
                    svg,
                    r##"<path d="M{:.2} {:.2} L{:.2} {:.2} L{:.2} {:.2} Z" fill="none" stroke="#111827" stroke-width="0.30"/>"##,
                    sx - 2.0,
                    sy,
                    sx - 2.0,
                    sy + sdir * 3.4,
                    sx + 2.0,
                    sy
                );
            }
            WeldSymbolKind::VGroove => {
                let _ = writeln!(
                    svg,
                    r##"<path d="M{:.2} {:.2} L{:.2} {:.2} L{:.2} {:.2}" fill="none" stroke="#111827" stroke-width="0.30"/>"##,
                    sx - 2.0,
                    sy + sdir * 3.4,
                    sx,
                    sy,
                    sx + 2.0,
                    sy + sdir * 3.4
                );
            }
            WeldSymbolKind::Bevel => {
                let _ = writeln!(
                    svg,
                    r##"<path d="M{:.2} {:.2} L{:.2} {:.2} L{:.2} {:.2}" fill="none" stroke="#111827" stroke-width="0.30"/>"##,
                    sx - 1.5,
                    sy + sdir * 3.4,
                    sx - 1.5,
                    sy,
                    sx + 2.0,
                    sy + sdir * 3.4
                );
            }
            WeldSymbolKind::UGroove | WeldSymbolKind::PlugSlot | WeldSymbolKind::Seam => {
                let _ = writeln!(
                    svg,
                    r##"<rect x="{:.2}" y="{:.2}" width="4.0" height="2.6" fill="none" stroke="#111827" stroke-width="0.28"/>"##,
                    sx - 2.0,
                    if w.other_side { sy } else { sy - 2.6 }
                );
            }
        }
        let mut weld_txt = format!("{}{:.1}", w.size_prefix, w.size_mm);
        if let Some(len) = w.length_mm {
            let _ = write!(weld_txt, " x {:.0}", len);
        }
        if !w.process_iso4063.trim().is_empty() {
            let _ = write!(weld_txt, " ({})", w.process_iso4063.trim());
        }
        let _ = writeln!(
            svg,
            r##"<text x="{:.2}" y="{:.2}" font-size="2.7" font-weight="bold" fill="#111827">{}</text>"##,
            sx + 3.0,
            if w.other_side { sy + 4.2 } else { sy - 1.2 },
            escape_xml(&weld_txt)
        );
    }

    // Assembly BOM Position Balloons (ISO 6433)
    for b in &drw.config.balloons {
        let _ = writeln!(
            svg,
            r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#0f172a" stroke-width="0.32"/>"##,
            b.target_x_mm, b.target_y_mm, b.balloon_x_mm, b.balloon_y_mm
        );
        let _ = writeln!(
            svg,
            r##"<circle cx="{:.2}" cy="{:.2}" r="0.8" fill="#0f172a"/>"##,
            b.target_x_mm, b.target_y_mm
        );
        let _ = writeln!(
            svg,
            r##"<circle cx="{:.2}" cy="{:.2}" r="4.2" fill="#ffffff" stroke="#0f172a" stroke-width="0.38"/>"##,
            b.balloon_x_mm, b.balloon_y_mm
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.2}" y="{:.2}" font-size="3.2" font-weight="bold" fill="#0f172a" text-anchor="middle">{}</text>"##,
            b.balloon_x_mm,
            b.balloon_y_mm + 1.1,
            b.item_no
        );
    }

    // ISO Datum feature tags (Bezugsbuchstaben)
    for d in &drw.config.datum_tags {
        let _ = writeln!(
            svg,
            r##"<rect x="{:.2}" y="{:.2}" width="6.0" height="6.0" fill="#ffffff" stroke="#111827" stroke-width="0.35"/>"##,
            d.x_mm - 3.0,
            d.y_mm - 3.0
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.2}" y="{:.2}" font-size="3.6" font-weight="bold" fill="#111827" text-anchor="middle">{}</text>"##,
            d.x_mm,
            d.y_mm + 1.3,
            escape_xml(d.letter.trim())
        );
    }

    // DIN 82 Knurling surface callouts (RAA / RGE / RBL / RBR)
    if !drw.detected_knurls.is_empty() {
        let kx = bx + 4.0;
        let gdt_h = if drw.config.gdt_callouts.is_empty() {
            0.0
        } else {
            (drw.config.gdt_callouts.len() as f64) * 6.5 + 8.0
        };
        let mut ky = by + bh - 8.0 - gdt_h - (drw.detected_knurls.len() as f64) * 5.0;
        let _ = writeln!(
            svg,
            r##"<text x="{kx:.1}" y="{:.1}" font-size="2.7" font-weight="bold" fill="#374151">RAENDELUNG (DIN 82)</text>"##,
            ky - 1.6
        );
        for kn in &drw.detected_knurls {
            let _ = writeln!(
                svg,
                r##"<text x="{kx:.1}" y="{:.1}" font-size="2.6" font-weight="bold" fill="#155ec2">{}  (D{:.1} x L{:.1} mm)</text>"##,
                ky + 2.4,
                escape_xml(&kn.callout),
                kn.diameter_mm,
                kn.length_mm
            );
            ky += 4.8;
        }
    }

    // GD&T Feature Control Frames (Bottom Left inside border)
    if !drw.config.gdt_callouts.is_empty() {
        let gx = bx + 4.0;
        let mut gy = by + bh - 6.0 - (drw.config.gdt_callouts.len() as f64) * 6.5;
        let _ = writeln!(
            svg,
            r##"<text x="{gx:.1}" y="{:.1}" font-size="2.8" font-weight="bold" fill="#374151">FORM- &amp; LAGETOLERANZEN (ISO 1101)</text>"##,
            gy - 2.0
        );
        for g in &drw.config.gdt_callouts {
            let _ = writeln!(
                svg,
                r##"<rect x="{gx:.1}" y="{gy:.1}" width="8" height="5.5" fill="#fff" stroke="#111827" stroke-width="0.3"/>"##
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="3.4" fill="#c8102e" text-anchor="middle">{}</text>"##,
                gx + 4.0,
                gy + 4.0,
                escape_xml(g.symbol.unicode_sym())
            );
            let _ = writeln!(
                svg,
                r##"<rect x="{:.1}" y="{gy:.1}" width="16" height="5.5" fill="#fff" stroke="#111827" stroke-width="0.3"/>"##,
                gx + 8.0
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="2.8" fill="#111827" text-anchor="middle">{:.3}</text>"##,
                gx + 16.0,
                gy + 3.9,
                g.tolerance_mm
            );
            let _ = writeln!(
                svg,
                r##"<rect x="{:.1}" y="{gy:.1}" width="8" height="5.5" fill="#fff" stroke="#111827" stroke-width="0.3"/>"##,
                gx + 24.0
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="2.9" font-weight="bold" fill="#111827" text-anchor="middle">{}</text>"##,
                gx + 28.0,
                gy + 3.9,
                escape_xml(&g.datum)
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="2.5" fill="#4b5563">{} · {}</text>"##,
                gx + 34.0,
                gy + 3.8,
                escape_xml(g.symbol.label_de()),
                escape_xml(&g.note)
            );
            gy += 6.2;
        }
    }

    // Unverified draft banner & watermark whenever approval is missing OR invalidated by any edit
    if !drw.approval_valid {
        let banner_txt = if drw.config.approval.is_some() {
            "ENTWURF / FREIGABE UNGUELTIG NACH AENDERUNG (NEUPRUEFUNG ERFORDERLICH)"
        } else {
            "ENTWURF / UNVERIFIZIERT (KEINE FERTIGUNGSFREIGABE)"
        };
        let _ = writeln!(
            svg,
            r##"<rect x="{:.1}" y="{:.1}" width="146" height="6.2" fill="#fef2f2" stroke="#c8102e" stroke-width="0.4"/>"##,
            bx + 3.0,
            by + 2.2
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.5" font-weight="bold" fill="#c8102e">{banner_txt}</text>"##,
            bx + 5.2,
            by + 6.1
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="18" font-weight="bold" fill="#c8102e" fill-opacity="0.09" text-anchor="middle" transform="rotate(-24 {:.1} {:.1})">ENTWURF / UNVERIFIZIERT</text>"##,
            sw * 0.5,
            sh * 0.52,
            sw * 0.5,
            sh * 0.52
        );
    } else if let Some(ref sign) = drw.config.approval {
        let short_fp: String = drw.content_fingerprint.chars().take(12).collect();
        let _ = writeln!(
            svg,
            r##"<rect x="{:.1}" y="{:.1}" width="154" height="6.2" fill="#f0fdf4" stroke="#15803d" stroke-width="0.4"/>"##,
            bx + 3.0,
            by + 2.2
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.4" font-weight="bold" fill="#15803d">FERTIGUNGSFREIGABE REV. {} | {} | {} | SHA:{}</text>"##,
            bx + 5.2,
            by + 6.1,
            escape_xml(&sign.revision),
            escape_xml(&sign.approver),
            escape_xml(&sign.date_iso),
            short_fp
        );
    }

    // ISO Title Block (Bottom Right) with optional TitleBlockTemplate overrides
    let (tb_company, tb_standard, tb_accent_hex, _tb_accent_rgb, tb_extras) =
        resolve_title_block(&drw.config);
    let tb_w = 122.0;
    let tb_h = if tb_extras.is_empty() { 30.0 } else { 37.0 };
    let tb_x = bx + bw - tb_w;
    let tb_y = by + bh - tb_h;
    let _ = writeln!(
        svg,
        r##"<rect x="{tb_x:.1}" y="{tb_y:.1}" width="{tb_w:.1}" height="{tb_h:.1}" fill="#ffffff" stroke="#111827" stroke-width="0.55"/>"##
    );
    let _ = writeln!(
        svg,
        r##"<rect x="{tb_x:.1}" y="{tb_y:.1}" width="26" height="10" fill="{tb_accent_hex}"/>"##
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="3.2" font-weight="bold" fill="#ffffff" text-anchor="middle">{}</text>"##,
        tb_x + 13.0,
        tb_y + 6.3,
        escape_xml(&tb_company)
    );
    let _ = writeln!(
        svg,
        r##"<line x1="{tb_x:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#111827" stroke-width="0.35"/>"##,
        tb_y + 10.0,
        tb_x + tb_w,
        tb_y + 10.0
    );
    let _ = writeln!(
        svg,
        r##"<line x1="{tb_x:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#111827" stroke-width="0.35"/>"##,
        tb_y + 20.0,
        tb_x + tb_w,
        tb_y + 20.0
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="3.8" font-weight="bold" fill="#111827">{}</text>"##,
        tb_x + 29.0,
        tb_y + 6.4,
        escape_xml(&drw.config.title)
    );
    let (active_sz, active_orient) = drw.config.active_sheet_size_and_orientation();
    let sheet_lbl = active_sz.label_with_orientation(active_orient);
    let sheet_page_lbl = format!(
        "Blatt {} / {}",
        drw.config.active_sheet_number(),
        drw.config.sheet_count()
    );
    let mat_line = if tb_standard.is_empty() {
        format!("Werkstoff: {}  |  {}", drw.material_name, sheet_page_lbl)
    } else {
        format!(
            "Werkstoff: {}  |  Norm: {}  |  {}",
            drw.material_name, tb_standard, sheet_page_lbl
        )
    };
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="2.7" fill="#374151">{}</text>"##,
        tb_x + 3.0,
        tb_y + 16.0,
        escape_xml(&mat_line)
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="2.7" fill="#374151">Zeichn.-Nr.: {}  |  Maßstab: {}  |  Masse: {:.1} g  |  {}  |  {}  |  {}</text>"##,
        tb_x + 3.0,
        tb_y + 26.2,
        escape_xml(&drw.config.part_number),
        escape_xml(&drw.scale_label),
        drw.mass_grams,
        escape_xml(&drw.config.general_tolerance),
        escape_xml(&drw.config.surface_finish),
        escape_xml(&sheet_lbl)
    );
    if !tb_extras.is_empty() {
        let _ = writeln!(
            svg,
            r##"<line x1="{tb_x:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#111827" stroke-width="0.30"/>"##,
            tb_y + 30.0,
            tb_x + tb_w,
            tb_y + 30.0
        );
        let extra_line = format_title_block_extras(&tb_extras);
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.5" fill="#374151">{}</text>"##,
            tb_x + 3.0,
            tb_y + 34.8,
            escape_xml(&extra_line)
        );
    }

    if !drw.config.bom_items.is_empty() {
        let row_h = 4.6;
        let bom_h = row_h * (drw.config.bom_items.len() as f64 + 1.0);
        let bom_y = tb_y - bom_h - 1.5;
        let _ = writeln!(
            svg,
            r##"<rect x="{tb_x:.1}" y="{bom_y:.1}" width="{tb_w:.1}" height="{bom_h:.1}" fill="#ffffff" stroke="#111827" stroke-width="0.4"/>"##
        );
        let _ = writeln!(
            svg,
            r##"<rect x="{tb_x:.1}" y="{bom_y:.1}" width="{tb_w:.1}" height="{row_h:.1}" fill="#f3f4f6" stroke="#111827" stroke-width="0.3"/>"##
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.4" font-weight="bold" fill="#111827">Pos | Art.-Nr. | Benennung | Menge | Masse</text>"##,
            tb_x + 2.0,
            bom_y + 3.2
        );
        for (idx, item) in drw.config.bom_items.iter().enumerate() {
            let ry = bom_y + row_h * ((idx + 1) as f64);
            let _ = writeln!(
                svg,
                r##"<line x1="{tb_x:.1}" y1="{ry:.1}" x2="{:.1}" y2="{ry:.1}" stroke="#9ca3af" stroke-width="0.2"/>"##,
                tb_x + tb_w
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="2.3" fill="#1f2937">{} | {} | {} | {}x | {:.0} g</text>"##,
                tb_x + 2.0,
                ry + 3.2,
                item.item_no,
                escape_xml(&item.part_number),
                escape_xml(&item.name),
                item.quantity,
                item.total_mass_grams
            );
            if let Some((bx_c, by_c, ax, ay)) = bom_balloon_geometry(drw, idx) {
                let _ = writeln!(
                    svg,
                    r##"<line x1="{ax:.1}" y1="{ay:.1}" x2="{bx_c:.1}" y2="{by_c:.1}" stroke="#c8102e" stroke-width="0.24"/><circle cx="{ax:.1}" cy="{ay:.1}" r="0.65" fill="#c8102e"/><circle cx="{bx_c:.1}" cy="{by_c:.1}" r="3.0" fill="#ffffff" stroke="#c8102e" stroke-width="0.35"/><text x="{bx_c:.1}" y="{:.1}" font-size="2.5" font-weight="bold" fill="#c8102e" text-anchor="middle">{}</text>"##,
                    by_c + 0.9,
                    item.item_no
                );
            }
        }
    }

    // Automatic DIN-style Hole Table (`BOHRUNGSTABELLE`) + callout tags on main view
    if drw.config.show_hole_table && !drw.hole_table.is_empty() {
        if let Some(tv) = hole_table_callout_view(drw) {
            for (idx, h) in drw.hole_table.iter().enumerate() {
                let (hx, hy) = map_view_pt(tv, h.x_mm as f32, h.y_mm as f32);
                let ang = -std::f64::consts::FRAC_PI_4 + (idx as f64) * 0.55;
                let dist = (h.diameter_mm * 0.5 * tv.scale + 5.0).clamp(6.0, 14.0);
                let lx = (hx + dist * ang.cos()).clamp(bx + 6.0, bx + bw - 14.0);
                let ly = (hy + dist * ang.sin()).clamp(by + 10.0, by + bh - 10.0);
                let _ = writeln!(
                    svg,
                    r##"<line x1="{hx:.2}" y1="{hy:.2}" x2="{lx:.2}" y2="{ly:.2}" stroke="#155ec2" stroke-width="0.22"/><circle cx="{hx:.2}" cy="{hy:.2}" r="0.55" fill="#155ec2"/><text x="{:.2}" y="{:.2}" font-size="2.6" font-weight="bold" fill="#155ec2">{}</text>"##,
                    lx + 1.0,
                    ly - 0.6,
                    escape_xml(&h.tag)
                );
            }
        }
        let bom_offset = if drw.config.bom_items.is_empty() {
            0.0
        } else {
            4.6 * (drw.config.bom_items.len() as f64 + 1.0) + 3.0
        };
        let row_h = 4.4;
        let ht_h = row_h * (drw.hole_table.len() as f64 + 2.0);
        let ht_y = (tb_y - bom_offset - ht_h - 1.5).max(by + 10.0);
        let _ = writeln!(
            svg,
            r##"<rect x="{tb_x:.1}" y="{ht_y:.1}" width="{tb_w:.1}" height="{ht_h:.1}" fill="#ffffff" stroke="#111827" stroke-width="0.4"/>"##
        );
        let _ = writeln!(
            svg,
            r##"<rect x="{tb_x:.1}" y="{ht_y:.1}" width="{tb_w:.1}" height="{row_h:.1}" fill="#e5e7eb" stroke="#111827" stroke-width="0.3"/>"##
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.5" font-weight="bold" fill="#111827">BOHRUNGSTABELLE</text>"##,
            tb_x + 2.0,
            ht_y + 3.1
        );
        let hdr_y = ht_y + row_h;
        let _ = writeln!(
            svg,
            r##"<rect x="{tb_x:.1}" y="{hdr_y:.1}" width="{tb_w:.1}" height="{row_h:.1}" fill="#f3f4f6" stroke="#111827" stroke-width="0.25"/>"##
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.3" font-weight="bold" fill="#111827">Pos | X | Y | Ø / Gewinde | Tiefe</text>"##,
            tb_x + 2.0,
            hdr_y + 3.1
        );
        for (idx, h) in drw.hole_table.iter().enumerate() {
            let ry = ht_y + row_h * ((idx + 2) as f64);
            let _ = writeln!(
                svg,
                r##"<line x1="{tb_x:.1}" y1="{ry:.1}" x2="{:.1}" y2="{ry:.1}" stroke="#9ca3af" stroke-width="0.2"/>"##,
                tb_x + tb_w
            );
            let dia_col = format_hole_dia_col(h);
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="2.2" fill="#1f2937">{} | {:.1} | {:.1} | {} | {:.1}</text>"##,
                tb_x + 2.0,
                ry + 3.1,
                escape_xml(&h.tag),
                h.x_mm,
                h.y_mm,
                escape_xml(&dia_col),
                h.depth_mm
            );
        }
    }

    let _ = writeln!(svg, "</svg>");
    svg
}

fn pdf_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        let c = match ch {
            'ä' => "ae",
            'ö' => "oe",
            'ü' => "ue",
            'Ä' => "Ae",
            'Ö' => "Oe",
            'Ü' => "Ue",
            'ß' => "ss",
            '–' => "-",
            'Ø' => "D",
            '±' => "\\261",
            '°' => "\\260",
            '(' => "\\(",
            ')' => "\\)",
            '\\' => "\\\\",
            _ if ch.is_ascii() && !ch.is_ascii_control() => {
                out.push(ch);
                continue;
            }
            _ => " ",
        };
        out.push_str(c);
    }
    out
}

/// Maximum permitted sheets per multi-sheet drawing package (DoS cap).
pub const MAX_DRAWING_SHEETS: usize = 32;

/// Generates a standalone Vector PDF 1.4 directly from HLR views, ISO border, title block & GD&T.
/// When `drw.config.sheets` specifies multiple sheets, emits a true multi-page PDF 1.4 with
/// per-sheet ISO `MediaBox` dimensions and `"Blatt n / N"` title blocks.
pub fn export_drawing_pdf(drw: &DrawingOutput) -> Vec<u8> {
    if drw.config.sheets.len() <= 1 {
        return export_drawing_pdf_sheets(std::slice::from_ref(drw));
    }
    let sheet_count = drw.config.sheets.len().min(MAX_DRAWING_SHEETS);
    let mut pages: Vec<(f64, f64, String)> = Vec::with_capacity(sheet_count);
    const MM_TO_PT: f64 = 72.0 / 25.4;
    // Page 1: full primary sheet
    pages.push((
        drw.sheet_width_mm * MM_TO_PT,
        drw.sheet_height_mm * MM_TO_PT,
        build_drawing_pdf_page_stream(drw),
    ));
    // Continuation pages 2..N with per-sheet ISO MediaBox, border, title block & continuation tables
    for (idx, spec) in drw
        .config
        .sheets
        .iter()
        .enumerate()
        .take(sheet_count)
        .skip(1)
    {
        let (sw, sh) = spec.size.dims_mm_with_orientation(spec.orientation);
        let pw = sw * MM_TO_PT;
        let ph = sh * MM_TO_PT;
        let stream = build_continuation_pdf_page_stream(drw, spec, idx + 1, sheet_count, sw, sh);
        pages.push((pw, ph, stream));
    }
    assemble_multipage_pdf(&pages)
}

/// Assembles multiple distinct [`DrawingOutput`] sheets into a single valid multi-page PDF 1.4 document.
pub fn export_drawing_pdf_sheets(sheets: &[DrawingOutput]) -> Vec<u8> {
    const MM_TO_PT: f64 = 72.0 / 25.4;
    let pages: Vec<(f64, f64, String)> = sheets
        .iter()
        .take(MAX_DRAWING_SHEETS)
        .map(|drw| {
            (
                drw.sheet_width_mm * MM_TO_PT,
                drw.sheet_height_mm * MM_TO_PT,
                build_drawing_pdf_page_stream(drw),
            )
        })
        .collect();
    assemble_multipage_pdf(&pages)
}

fn assemble_multipage_pdf(pages: &[(f64, f64, String)]) -> Vec<u8> {
    let total_stream_bytes: usize = pages.iter().map(|(_, _, s)| s.len()).sum();
    let mut pdf = Vec::with_capacity(total_stream_bytes + 2048 + pages.len() * 256);
    pdf.extend_from_slice(b"%PDF-1.4\n%\xE2\xE3\xCF\xD3\n");
    let mut offsets = vec![0usize];

    let mut push_obj = |body: &str| {
        offsets.push(pdf.len());
        pdf.extend_from_slice(body.as_bytes());
    };

    // Object 1: Catalog, Object 2: Pages, Object 3: Font F1, Object 4: Font F2
    // Then per page i: Object (5 + 2*i) = Page, Object (6 + 2*i) = Contents stream
    let kids: Vec<String> = (0..pages.len())
        .map(|i| format!("{} 0 R", 5 + 2 * i))
        .collect();
    push_obj("1 0 obj\n<< /Type /Catalog /Pages 2 0 R >>\nendobj\n");
    push_obj(&format!(
        "2 0 obj\n<< /Type /Pages /Kids [{}] /Count {} >>\nendobj\n",
        kids.join(" "),
        pages.len()
    ));
    push_obj("3 0 obj\n<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica /Encoding /WinAnsiEncoding >>\nendobj\n");
    push_obj("4 0 obj\n<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica-Oblique /Encoding /WinAnsiEncoding >>\nendobj\n");

    for (i, (pw, ph, content)) in pages.iter().enumerate() {
        let page_id = 5 + 2 * i;
        let stream_id = 6 + 2 * i;
        push_obj(&format!(
            "{page_id} 0 obj\n<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {pw:.2} {ph:.2}] /Resources << /Font << /F1 3 0 R /F2 4 0 R >> >> /Contents {stream_id} 0 R >>\nendobj\n"
        ));
        push_obj(&format!(
            "{stream_id} 0 obj\n<< /Length {} >>\nstream\n{content}\nendstream\nendobj\n",
            content.len()
        ));
    }

    let xref_pos = pdf.len();
    let mut trailer = format!("xref\n0 {}\n0000000000 65535 f \n", offsets.len());
    for &off in &offsets[1..] {
        let _ = writeln!(trailer, "{off:010} 00000 n ");
    }
    let _ = writeln!(
        trailer,
        "trailer\n<< /Size {} /Root 1 0 R >>\nstartxref\n{xref_pos}\n%%EOF",
        offsets.len()
    );
    pdf.extend_from_slice(trailer.as_bytes());
    pdf
}

fn build_continuation_pdf_page_stream(
    drw: &DrawingOutput,
    spec: &DrawingSheetSpec,
    sheet_idx_1based: usize,
    total_sheets: usize,
    sw: f64,
    sh: f64,
) -> String {
    const MM_TO_PT: f64 = 72.0 / 25.4;
    let ph = sh * MM_TO_PT;
    let mut content = String::with_capacity(4096);
    let y_pdf = |y_mm: f64| ph - y_mm * MM_TO_PT;
    let x_pdf = |x_mm: f64| x_mm * MM_TO_PT;

    // ISO sheet border
    let bx = 18.0;
    let by = 8.0;
    let bw = (sw - 26.0).max(40.0);
    let bh = (sh - 16.0).max(40.0);
    let _ = writeln!(
        content,
        "0.07 0.09 0.13 RG 1.4 w {:.2} {:.2} {:.2} {:.2} re S",
        x_pdf(bx),
        y_pdf(by + bh),
        bw * MM_TO_PT,
        bh * MM_TO_PT
    );

    // Header title for continuation sheet
    let scale_txt = if spec.scale.is_finite() && spec.scale > 0.0 {
        format!("M {:.2}:1", spec.scale)
    } else {
        drw.scale_label.clone()
    };
    let hdr = format!(
        "{} - {} (Blatt {} / {} | {} | {})",
        drw.config.title,
        if spec.title.trim().is_empty() {
            "Folgeblatt"
        } else {
            spec.title.trim()
        },
        spec.sheet_number.max(sheet_idx_1based as u32),
        total_sheets,
        spec.size.label_with_orientation(spec.orientation),
        scale_txt
    );
    let _ = writeln!(
        content,
        "BT /F1 10.5 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(bx + 8.0),
        y_pdf(by + 12.0),
        pdf_escape(&hdr)
    );

    // Render Hole Table or GD&T / BOM summary cleanly on continuation sheet
    let mut cur_y = by + 24.0;
    if !drw.hole_table.is_empty() {
        let _ = writeln!(
            content,
            "BT /F1 8.5 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(bx + 8.0),
            y_pdf(cur_y),
            pdf_escape("BOHRUNGSTABELLE (FORTSETZUNG)")
        );
        cur_y += 6.0;
        for h in &drw.hole_table {
            if cur_y > by + bh - 26.0 {
                break;
            }
            let row = format!(
                "{} | X={:.1} mm | Y={:.1} mm | {} | Tiefe {:.1} mm",
                h.tag,
                h.x_mm,
                h.y_mm,
                format_hole_dia_col(h),
                h.depth_mm
            );
            let _ = writeln!(
                content,
                "BT /F1 7.2 Tf 0.14 0.18 0.24 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(bx + 10.0),
                y_pdf(cur_y),
                pdf_escape(&row)
            );
            cur_y += 5.0;
        }
        cur_y += 4.0;
    }

    if !drw.config.bom_items.is_empty() && cur_y < by + bh - 30.0 {
        let _ = writeln!(
            content,
            "BT /F1 8.5 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(bx + 8.0),
            y_pdf(cur_y),
            pdf_escape("STUECKLISTE / BOM")
        );
        cur_y += 6.0;
        for row in &drw.config.bom_items {
            if cur_y > by + bh - 24.0 {
                break;
            }
            let txt = format!(
                "Pos {} | {}x {} | {} | {:.1} g",
                row.item_no, row.quantity, row.name, row.material, row.total_mass_grams
            );
            let _ = writeln!(
                content,
                "BT /F1 7.2 Tf 0.14 0.18 0.24 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(bx + 10.0),
                y_pdf(cur_y),
                pdf_escape(&txt)
            );
            cur_y += 5.0;
        }
    }

    // Compact ISO title block bottom-right
    let tb_w = 130.0_f64.min(bw - 4.0);
    let tb_h = 20.0;
    let tb_x = bx + bw - tb_w;
    let tb_y = by + bh - tb_h;
    let _ = writeln!(
        content,
        "0.07 0.09 0.13 RG 0.9 w {:.2} {:.2} {:.2} {:.2} re S",
        x_pdf(tb_x),
        y_pdf(tb_y + tb_h),
        tb_w * MM_TO_PT,
        tb_h * MM_TO_PT
    );
    let _ = writeln!(
        content,
        "BT /F1 8.0 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 4.0),
        y_pdf(tb_y + 7.0),
        pdf_escape(&format!(
            "HAINBUCH CAD | {} | Rev {}",
            drw.config.part_number, drw.config.revision
        ))
    );
    let _ = writeln!(
        content,
        "BT /F1 7.5 Tf 0.2 0.25 0.32 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 4.0),
        y_pdf(tb_y + 15.0),
        pdf_escape(&format!(
            "Blatt {} / {} | {} | {}",
            spec.sheet_number.max(sheet_idx_1based as u32),
            total_sheets,
            spec.size.label_with_orientation(spec.orientation),
            scale_txt
        ))
    );
    content
}

fn build_drawing_pdf_page_stream(drw: &DrawingOutput) -> String {
    const MM_TO_PT: f64 = 72.0 / 25.4;
    let ph = drw.sheet_height_mm * MM_TO_PT;

    let mut content = String::with_capacity(32 * 1024);
    let y_pdf = |y_mm: f64| ph - y_mm * MM_TO_PT;
    let x_pdf = |x_mm: f64| x_mm * MM_TO_PT;

    // Border
    let bx = 18.0;
    let by = 8.0;
    let bw = drw.sheet_width_mm - 26.0;
    let bh = drw.sheet_height_mm - 16.0;
    let _ = writeln!(
        content,
        "0.07 0.09 0.13 RG 1.4 w {:.2} {:.2} {:.2} {:.2} re S",
        x_pdf(bx),
        y_pdf(by + bh),
        bw * MM_TO_PT,
        bh * MM_TO_PT
    );

    // Draw views (centerlines, 45-deg section hatch, hidden lines, visible lines, view titles)
    for v in &drw.views {
        let w_mm = (v.hlr.max_x - v.hlr.min_x) * v.scale;
        let h_mm = (v.hlr.max_y - v.hlr.min_y) * v.scale;
        let cx = v.center_mm[0];
        let cy = v.center_mm[1];

        // ISO red dash-dot centerlines
        let _ = writeln!(content, "0.78 0.06 0.18 RG 0.45 w [6 2 1.5 2] 0 d");
        let _ = writeln!(
            content,
            "{:.2} {:.2} m {:.2} {:.2} l S",
            x_pdf(cx - w_mm * 0.56),
            y_pdf(cy),
            x_pdf(cx + w_mm * 0.56),
            y_pdf(cy)
        );
        let _ = writeln!(
            content,
            "{:.2} {:.2} m {:.2} {:.2} l S",
            x_pdf(cx),
            y_pdf(cy - h_mm * 0.56),
            x_pdf(cx),
            y_pdf(cy + h_mm * 0.56)
        );
        let _ = writeln!(content, "[] 0 d");

        // Real 45-degree ISO section hatch lines
        if v.name == "section" && !drw.section_contours.is_empty() {
            let hatch_lines = compute_section_hatch_lines(v, &drw.section_contours, 2.2);
            if !hatch_lines.is_empty() {
                let _ = writeln!(content, "0.28 0.33 0.41 RG 0.45 w");
                for h in &hatch_lines {
                    let _ = writeln!(
                        content,
                        "{:.2} {:.2} m {:.2} {:.2} l S",
                        x_pdf(h[0]),
                        y_pdf(h[1]),
                        x_pdf(h[2]),
                        y_pdf(h[3])
                    );
                }
            }
        }

        // Hidden lines
        if drw.config.show_hidden_lines && !v.hlr.hidden.is_empty() {
            let _ = writeln!(content, "0.40 0.45 0.55 RG 0.5 w [3 2] 0 d");
            for s in &v.hlr.hidden {
                let (x0, y0) = map_view_pt(v, s[0], s[1]);
                let (x1, y1) = map_view_pt(v, s[2], s[3]);
                let _ = writeln!(
                    content,
                    "{:.2} {:.2} m {:.2} {:.2} l S",
                    x_pdf(x0),
                    y_pdf(y0),
                    x_pdf(x1),
                    y_pdf(y1)
                );
            }
            let _ = writeln!(content, "[] 0 d");
        }
        // Visible lines
        if !v.hlr.visible.is_empty() {
            let _ = writeln!(content, "0.07 0.09 0.13 RG 1.1 w");
            for s in &v.hlr.visible {
                let (x0, y0) = map_view_pt(v, s[0], s[1]);
                let (x1, y1) = map_view_pt(v, s[2], s[3]);
                let _ = writeln!(
                    content,
                    "{:.2} {:.2} m {:.2} {:.2} l S",
                    x_pdf(x0),
                    y_pdf(y0),
                    x_pdf(x1),
                    y_pdf(y1)
                );
            }
        }

        // DIN ISO 6410-1 thin 270-deg (3/4) thread arcs + callouts in PDF
        let view_threads = projected_threads_for_view(v, &drw.detected_threads);
        if !view_threads.is_empty() {
            for ts in &view_threads {
                let _ = writeln!(content, "0.07 0.09 0.13 RG 0.5 w");
                let segs = 24usize;
                for s in 0..segs {
                    // 90 deg -> 360 deg in Y-up PDF leaves top-right quadrant (0..90 deg) open
                    let a0 = std::f64::consts::FRAC_PI_2
                        + (s as f64) * (1.5 * std::f64::consts::PI) / (segs as f64);
                    let a1 = std::f64::consts::FRAC_PI_2
                        + ((s + 1) as f64) * (1.5 * std::f64::consts::PI) / (segs as f64);
                    let p0x = ts.cx_mm + ts.r_arc_mm * a0.cos();
                    let p0y = ts.cy_mm - ts.r_arc_mm * a0.sin();
                    let p1x = ts.cx_mm + ts.r_arc_mm * a1.cos();
                    let p1y = ts.cy_mm - ts.r_arc_mm * a1.sin();
                    let _ = writeln!(
                        content,
                        "{:.2} {:.2} m {:.2} {:.2} l S",
                        x_pdf(p0x),
                        y_pdf(p0y),
                        x_pdf(p1x),
                        y_pdf(p1y)
                    );
                }
                let ax = ts.cx_mm + ts.r_arc_mm * std::f64::consts::FRAC_1_SQRT_2;
                let ay = ts.cy_mm - ts.r_arc_mm * std::f64::consts::FRAC_1_SQRT_2;
                let _ = writeln!(
                    content,
                    "0.08 0.37 0.76 RG 0.45 w {:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l S",
                    x_pdf(ax),
                    y_pdf(ay),
                    x_pdf(ts.leader_x_mm),
                    y_pdf(ts.leader_y_mm),
                    x_pdf(ts.leader_x_mm + 9.0),
                    y_pdf(ts.leader_y_mm)
                );
                let _ = writeln!(
                    content,
                    "BT /F1 7.5 Tf 0.08 0.37 0.76 rg {:.2} {:.2} Td ({}) Tj ET",
                    x_pdf(ts.leader_x_mm + 0.8),
                    y_pdf(ts.leader_y_mm - 0.8),
                    pdf_escape(&ts.callout)
                );
            }
        }

        // Automatic ISO (REF) bounding dimensions on front view in lighter slate-gray italic (/F2)
        if v.name == "front" && w_mm > 2.0 && h_mm > 2.0 {
            let x0 = cx - w_mm * 0.5;
            let x1 = cx + w_mm * 0.5;
            let y_dim = cy + h_mm * 0.5 + 7.0;
            let val_w = v.hlr.max_x - v.hlr.min_x;
            let _ = writeln!(
                content,
                "0.40 0.45 0.55 RG 0.45 w {:.2} {:.2} m {:.2} {:.2} l S {:.2} {:.2} m {:.2} {:.2} l S {:.2} {:.2} m {:.2} {:.2} l S",
                x_pdf(x0), y_pdf(cy + h_mm * 0.5 + 1.0), x_pdf(x0), y_pdf(y_dim + 1.8),
                x_pdf(x1), y_pdf(cy + h_mm * 0.5 + 1.0), x_pdf(x1), y_pdf(y_dim + 1.8),
                x_pdf(x0), y_pdf(y_dim), x_pdf(x1), y_pdf(y_dim)
            );
            let _ = writeln!(
                content,
                "BT /F2 7.5 Tf 0.40 0.45 0.55 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(cx - 10.0),
                y_pdf(y_dim - 1.2),
                pdf_escape(&format!("({val_w:.1}) (REF)"))
            );

            let x_dim = x1 + 7.5;
            let y0 = cy - h_mm * 0.5;
            let y1 = cy + h_mm * 0.5;
            let val_h = v.hlr.max_y - v.hlr.min_y;
            let _ = writeln!(
                content,
                "0.40 0.45 0.55 RG 0.45 w {:.2} {:.2} m {:.2} {:.2} l S {:.2} {:.2} m {:.2} {:.2} l S {:.2} {:.2} m {:.2} {:.2} l S",
                x_pdf(x1 + 1.0), y_pdf(y0), x_pdf(x_dim + 1.8), y_pdf(y0),
                x_pdf(x1 + 1.0), y_pdf(y1), x_pdf(x_dim + 1.8), y_pdf(y1),
                x_pdf(x_dim), y_pdf(y0), x_pdf(x_dim), y_pdf(y1)
            );
            let _ = writeln!(
                content,
                "BT /F2 7.5 Tf 0.40 0.45 0.55 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(x_dim + 1.4),
                y_pdf(cy),
                pdf_escape(&format!("({val_h:.1}) (REF)"))
            );
        }

        let lbl_y = v.center_mm[1] - h_mm * 0.5 - 3.5;
        let _ = writeln!(
            content,
            "BT /F1 8 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td ({} ({})) Tj ET",
            x_pdf(v.center_mm[0] - 20.0),
            y_pdf(lbl_y),
            pdf_escape(&v.label),
            pdf_escape(&drw.scale_label)
        );
    }

    // Magnified Detail Views (`DetailViewSpec`) in PDF
    for dv in resolve_detail_views(drw) {
        let segs = 32usize;
        // Source view dashed callout circle + label
        let _ = writeln!(content, "0.78 0.06 0.18 RG 0.65 w [4 2] 0 d");
        for s in 0..segs {
            let a0 = (s as f64) * std::f64::consts::TAU / (segs as f64);
            let a1 = ((s + 1) as f64) * std::f64::consts::TAU / (segs as f64);
            let _ = writeln!(
                content,
                "{:.2} {:.2} m {:.2} {:.2} l S",
                x_pdf(dv.src_cx + dv.src_r * a0.cos()),
                y_pdf(dv.src_cy + dv.src_r * a0.sin()),
                x_pdf(dv.src_cx + dv.src_r * a1.cos()),
                y_pdf(dv.src_cy + dv.src_r * a1.sin())
            );
        }
        let _ = writeln!(content, "[] 0 d");
        let _ = writeln!(
            content,
            "BT /F1 8.5 Tf 0.78 0.06 0.18 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(dv.src_cx + dv.src_r * 0.78 + 1.2),
            y_pdf(dv.src_cy - dv.src_r * 0.78 - 0.8),
            pdf_escape(&dv.label)
        );

        // Magnified circular frame
        let _ = writeln!(content, "0.07 0.09 0.13 RG 0.75 w [5 2] 0 d");
        for s in 0..segs {
            let a0 = (s as f64) * std::f64::consts::TAU / (segs as f64);
            let a1 = ((s + 1) as f64) * std::f64::consts::TAU / (segs as f64);
            let _ = writeln!(
                content,
                "{:.2} {:.2} m {:.2} {:.2} l S",
                x_pdf(dv.det_cx + dv.det_r * a0.cos()),
                y_pdf(dv.det_cy + dv.det_r * a0.sin()),
                x_pdf(dv.det_cx + dv.det_r * a1.cos()),
                y_pdf(dv.det_cy + dv.det_r * a1.sin())
            );
        }
        let _ = writeln!(content, "[] 0 d");

        if !dv.hidden_segs.is_empty() {
            let _ = writeln!(content, "0.40 0.45 0.55 RG 0.5 w [3 2] 0 d");
            for s in &dv.hidden_segs {
                let _ = writeln!(
                    content,
                    "{:.2} {:.2} m {:.2} {:.2} l S",
                    x_pdf(s[0]),
                    y_pdf(s[1]),
                    x_pdf(s[2]),
                    y_pdf(s[3])
                );
            }
            let _ = writeln!(content, "[] 0 d");
        }
        if !dv.visible_segs.is_empty() {
            let _ = writeln!(content, "0.07 0.09 0.13 RG 1.1 w");
            for s in &dv.visible_segs {
                let _ = writeln!(
                    content,
                    "{:.2} {:.2} m {:.2} {:.2} l S",
                    x_pdf(s[0]),
                    y_pdf(s[1]),
                    x_pdf(s[2]),
                    y_pdf(s[3])
                );
            }
        }
        let _ = writeln!(
            content,
            "BT /F1 8 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(dv.det_cx - 18.0),
            y_pdf(dv.det_cy - dv.det_r - 2.4),
            pdf_escape(&dv.title_text)
        );
    }

    // Automatic ISO 128 Centermarks & Pitch Circles in PDF
    if !drw.centerlines.is_empty() || !drw.pitch_circles.is_empty() {
        let _ = writeln!(content, "0.06 0.46 0.43 RG 0.45 w [6 2 1.5 2] 0 d");
        for cl in &drw.centerlines {
            let arm = (cl.radius_sheet_mm + 2.2).clamp(3.0, 28.0);
            let _ = writeln!(
                content,
                "{:.2} {:.2} m {:.2} {:.2} l S {:.2} {:.2} m {:.2} {:.2} l S",
                x_pdf(cl.cx_mm - arm),
                y_pdf(cl.cy_mm),
                x_pdf(cl.cx_mm + arm),
                y_pdf(cl.cy_mm),
                x_pdf(cl.cx_mm),
                y_pdf(cl.cy_mm - arm),
                x_pdf(cl.cx_mm),
                y_pdf(cl.cy_mm + arm)
            );
        }
        for pcd in &drw.pitch_circles {
            let segs = 32usize;
            for s in 0..segs {
                let a0 = (s as f64) * std::f64::consts::TAU / (segs as f64);
                let a1 = ((s + 1) as f64) * std::f64::consts::TAU / (segs as f64);
                let _ = writeln!(
                    content,
                    "{:.2} {:.2} m {:.2} {:.2} l S",
                    x_pdf(pcd.cx_mm + pcd.pcd_radius_sheet_mm * a0.cos()),
                    y_pdf(pcd.cy_mm + pcd.pcd_radius_sheet_mm * a0.sin()),
                    x_pdf(pcd.cx_mm + pcd.pcd_radius_sheet_mm * a1.cos()),
                    y_pdf(pcd.cy_mm + pcd.pcd_radius_sheet_mm * a1.sin())
                );
            }
            let _ = writeln!(
                content,
                "BT /F1 7 Tf 0.06 0.46 0.43 rg {:.2} {:.2} Td (LK D{:.1} {}x) Tj ET",
                x_pdf(pcd.cx_mm + pcd.pcd_radius_sheet_mm * 0.72 + 1.5),
                y_pdf(pcd.cy_mm - pcd.pcd_radius_sheet_mm * 0.72 - 1.0),
                pcd.pcd_diameter_3d_mm,
                pcd.hole_count
            );
        }
        let _ = writeln!(content, "[] 0 d");
    }

    // Manual verified manufacturing dimensions (lines + arrowheads + value/tolerance text)
    if !drw.config.manual_dimensions.is_empty() {
        let _ = writeln!(content, "0.06 0.09 0.16 RG 0.7 w");
        for m in &drw.config.manual_dimensions {
            let _ = writeln!(
                content,
                "{:.2} {:.2} m {:.2} {:.2} l S",
                x_pdf(m.x1_mm),
                y_pdf(m.y1_mm),
                x_pdf(m.x2_mm),
                y_pdf(m.y2_mm)
            );
            let mut full_lbl = m.formatted_label();
            if m.orphaned {
                full_lbl.push_str(" [VERWAIST]");
            }
            let _ = writeln!(
                content,
                "BT /F1 8 Tf 0.06 0.09 0.16 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(m.text_x_mm - 5.0),
                y_pdf(m.text_y_mm - 1.0),
                pdf_escape(&full_lbl)
            );
        }
    }

    // ISO 2553 Welding Symbols in PDF
    for w in &drw.config.weld_symbols {
        let dir = if w.ref_x_mm >= w.arrow_x_mm {
            1.0
        } else {
            -1.0
        };
        let tail_x = w.ref_x_mm + dir * 22.0;
        let _ = writeln!(
            content,
            "0.07 0.09 0.13 RG 0.75 w {:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l S",
            x_pdf(w.arrow_x_mm),
            y_pdf(w.arrow_y_mm),
            x_pdf(w.ref_x_mm),
            y_pdf(w.ref_y_mm),
            x_pdf(tail_x),
            y_pdf(w.ref_y_mm)
        );
        let mut weld_txt = format!("{} {}{:.1}", w.kind.iso_code(), w.size_prefix, w.size_mm);
        if !w.process_iso4063.trim().is_empty() {
            let _ = write!(weld_txt, " ({})", w.process_iso4063.trim());
        }
        let _ = writeln!(
            content,
            "BT /F1 7.5 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(w.ref_x_mm + dir * 2.0),
            y_pdf(w.ref_y_mm - 2.0),
            pdf_escape(&weld_txt)
        );
    }

    // Assembly BOM Position Balloons in PDF
    for b in &drw.config.balloons {
        let _ = writeln!(
            content,
            "0.07 0.09 0.13 RG 0.7 w {:.2} {:.2} m {:.2} {:.2} l S",
            x_pdf(b.target_x_mm),
            y_pdf(b.target_y_mm),
            x_pdf(b.balloon_x_mm),
            y_pdf(b.balloon_y_mm)
        );
        let _ = writeln!(
            content,
            "0.07 0.09 0.13 RG 0.8 w {:.2} {:.2} {:.2} {:.2} re S",
            x_pdf(b.balloon_x_mm - 3.5),
            y_pdf(b.balloon_y_mm + 3.5),
            7.0 * MM_TO_PT,
            7.0 * MM_TO_PT
        );
        let _ = writeln!(
            content,
            "BT /F1 8 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(b.balloon_x_mm - 1.8),
            y_pdf(b.balloon_y_mm + 1.0),
            b.item_no
        );
    }

    // ISO Datum tags (square frame + datum triangle + letter)
    for d in &drw.config.datum_tags {
        let _ = writeln!(
            content,
            "0.07 0.09 0.13 RG 0.8 w {:.2} {:.2} {:.2} {:.2} re S",
            x_pdf(d.x_mm - 3.0),
            y_pdf(d.y_mm + 3.0),
            6.0 * MM_TO_PT,
            6.0 * MM_TO_PT
        );
        // Filled datum base triangle underneath box
        let _ = writeln!(
            content,
            "0.07 0.09 0.13 rg {:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l f",
            x_pdf(d.x_mm),
            y_pdf(d.y_mm + 3.0),
            x_pdf(d.x_mm - 2.0),
            y_pdf(d.y_mm + 5.5),
            x_pdf(d.x_mm + 2.0),
            y_pdf(d.y_mm + 5.5)
        );
        let _ = writeln!(
            content,
            "BT /F1 8.5 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(d.x_mm - 1.5),
            y_pdf(d.y_mm + 1.2),
            pdf_escape(d.letter.trim())
        );
    }

    // Unverified draft header note in PDF (or immutable SHA-256 bound sign-off stamp when valid)
    if !drw.approval_valid {
        let _ = writeln!(
            content,
            "BT /F1 8.5 Tf 0.78 0.06 0.18 rg {:.2} {:.2} Td (ENTWURF / UNVERIFIZIERT - KEINE FERTIGUNGSFREIGABE - ALLE AUTOMASSE SIND REF) Tj ET",
            x_pdf(bx + 3.0),
            y_pdf(by + 5.5)
        );
    } else if let Some(ref sign) = drw.config.approval {
        let short_fp: String = drw.content_fingerprint.chars().take(12).collect();
        let _ = writeln!(
            content,
            "BT /F1 8.5 Tf 0.08 0.50 0.24 rg {:.2} {:.2} Td (FERTIGUNGSFREIGABE REV. {} | {} | {} | SHA:{}) Tj ET",
            x_pdf(bx + 3.0),
            y_pdf(by + 5.5),
            pdf_escape(&sign.revision),
            pdf_escape(&sign.approver),
            pdf_escape(&sign.date_iso),
            short_fp
        );
    }

    // Title block with optional TitleBlockTemplate overrides
    let (tb_company, tb_standard, _tb_accent_hex, (ar, ag, ab), tb_extras) =
        resolve_title_block(&drw.config);
    let tb_w = 122.0;
    let tb_h = if tb_extras.is_empty() { 30.0 } else { 37.0 };
    let tb_x = bx + bw - tb_w;
    let tb_y = by + bh - tb_h;
    let _ = writeln!(
        content,
        "0.07 0.09 0.13 RG 1.2 w {:.2} {:.2} {:.2} {:.2} re S",
        x_pdf(tb_x),
        y_pdf(tb_y + tb_h),
        tb_w * MM_TO_PT,
        tb_h * MM_TO_PT
    );
    let _ = writeln!(
        content,
        "{ar:.2} {ag:.2} {ab:.2} rg {:.2} {:.2} {:.2} {:.2} re f",
        x_pdf(tb_x),
        y_pdf(tb_y + 10.0),
        26.0 * MM_TO_PT,
        10.0 * MM_TO_PT
    );
    let _ = writeln!(
        content,
        "BT /F1 8.5 Tf 1 1 1 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 3.0),
        y_pdf(tb_y + 6.5),
        pdf_escape(&tb_company)
    );
    let _ = writeln!(
        content,
        "BT /F1 10 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 29.0),
        y_pdf(tb_y + 6.5),
        pdf_escape(&drw.config.title)
    );
    let (active_sz, active_orient) = drw.config.active_sheet_size_and_orientation();
    let pdf_sheet_lbl = active_sz.label_with_orientation(active_orient);
    let pdf_sheet_page = format!(
        "Blatt {} / {}",
        drw.config.active_sheet_number(),
        drw.config.sheet_count()
    );
    let pdf_mat_line = if tb_standard.is_empty() {
        format!("Werkstoff: {} | {}", drw.material_name, pdf_sheet_page)
    } else {
        format!(
            "Werkstoff: {} | Norm: {} | {}",
            drw.material_name, tb_standard, pdf_sheet_page
        )
    };
    let _ = writeln!(
        content,
        "BT /F1 7.5 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 3.0),
        y_pdf(tb_y + 16.0),
        pdf_escape(&pdf_mat_line)
    );
    let _ = writeln!(
        content,
        "BT /F1 7.5 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td (Nr: {} | Massstab: {} | Masse: {:.1} g | {}) Tj ET",
        x_pdf(tb_x + 3.0),
        y_pdf(tb_y + 25.5),
        pdf_escape(&drw.config.part_number),
        pdf_escape(&drw.scale_label),
        drw.mass_grams,
        pdf_escape(&pdf_sheet_lbl)
    );
    if !tb_extras.is_empty() {
        let extra_line = format_title_block_extras(&tb_extras);
        let _ = writeln!(
            content,
            "0.07 0.09 0.13 RG 0.6 w {:.2} {:.2} m {:.2} {:.2} l S",
            x_pdf(tb_x),
            y_pdf(tb_y + 30.0),
            x_pdf(tb_x + tb_w),
            y_pdf(tb_y + 30.0)
        );
        let _ = writeln!(
            content,
            "BT /F1 7 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(tb_x + 3.0),
            y_pdf(tb_y + 34.8),
            pdf_escape(&extra_line)
        );
    }

    // DIN 82 Knurling callouts in PDF
    if !drw.detected_knurls.is_empty() {
        let kx = bx + 4.0;
        let gdt_h = if drw.config.gdt_callouts.is_empty() {
            0.0
        } else {
            (drw.config.gdt_callouts.len() as f64) * 6.2 + 8.0
        };
        let mut ky = by + bh - 8.0 - gdt_h - (drw.detected_knurls.len() as f64) * 5.0;
        let _ = writeln!(
            content,
            "BT /F1 7.5 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td (RAENDELUNG DIN 82) Tj ET",
            x_pdf(kx),
            y_pdf(ky - 1.5)
        );
        for kn in &drw.detected_knurls {
            let _ = writeln!(
                content,
                "BT /F1 7.5 Tf 0.08 0.37 0.76 rg {:.2} {:.2} Td ({} D{:.1} x L{:.1} mm) Tj ET",
                x_pdf(kx),
                y_pdf(ky + 2.4),
                pdf_escape(&kn.callout),
                kn.diameter_mm,
                kn.length_mm
            );
            ky += 4.8;
        }
    }

    // GD&T Feature Control Frames in PDF
    if !drw.config.gdt_callouts.is_empty() {
        let gx = bx + 4.0;
        let mut gy = by + bh - 6.0 - (drw.config.gdt_callouts.len() as f64) * 6.2;
        let _ = writeln!(
            content,
            "BT /F1 7.5 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td (FORM- & LAGETOLERANZEN ISO 1101) Tj ET",
            x_pdf(gx),
            y_pdf(gy - 1.5)
        );
        for g in &drw.config.gdt_callouts {
            let _ = writeln!(
                content,
                "0.07 0.09 0.13 RG 0.65 w {:.2} {:.2} {:.2} {:.2} re S {:.2} {:.2} {:.2} {:.2} re S {:.2} {:.2} {:.2} {:.2} re S",
                x_pdf(gx), y_pdf(gy + 5.5), 11.0 * MM_TO_PT, 5.5 * MM_TO_PT,
                x_pdf(gx + 11.0), y_pdf(gy + 5.5), 15.0 * MM_TO_PT, 5.5 * MM_TO_PT,
                x_pdf(gx + 26.0), y_pdf(gy + 5.5), 9.0 * MM_TO_PT, 5.5 * MM_TO_PT,
            );
            let _ = writeln!(
                content,
                "BT /F1 7.5 Tf 0.1 0.1 0.1 rg {:.2} {:.2} Td ([{} | {:.3} | {}] {}) Tj ET",
                x_pdf(gx + 1.0),
                y_pdf(gy + 3.9),
                g.symbol.ascii_code(),
                g.tolerance_mm,
                pdf_escape(&g.datum),
                pdf_escape(&g.note)
            );
            gy += 6.2;
        }
    }

    // BOM Table & Numbered Balloons with leader lines in PDF
    if !drw.config.bom_items.is_empty() {
        let row_h = 4.6;
        let bom_h = row_h * (drw.config.bom_items.len() as f64 + 1.0);
        let bom_y = tb_y - bom_h - 1.5;
        let _ = writeln!(
            content,
            "0.07 0.09 0.13 RG 0.8 w {:.2} {:.2} {:.2} {:.2} re S",
            x_pdf(tb_x),
            y_pdf(bom_y + bom_h),
            tb_w * MM_TO_PT,
            bom_h * MM_TO_PT
        );
        let _ = writeln!(
            content,
            "BT /F1 6.8 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td (Pos | Art.-Nr. | Benennung | Menge | Masse) Tj ET",
            x_pdf(tb_x + 2.0),
            y_pdf(bom_y + 3.3)
        );
        for (idx, item) in drw.config.bom_items.iter().enumerate() {
            let ry = bom_y + row_h * ((idx + 1) as f64);
            let _ = writeln!(
                content,
                "0.6 0.64 0.69 RG 0.4 w {:.2} {:.2} m {:.2} {:.2} l S",
                x_pdf(tb_x),
                y_pdf(ry),
                x_pdf(tb_x + tb_w),
                y_pdf(ry)
            );
            let _ = writeln!(
                content,
                "BT /F1 6.5 Tf 0.12 0.16 0.22 rg {:.2} {:.2} Td ({} | {} | {} | {}x | {:.0} g) Tj ET",
                x_pdf(tb_x + 2.0),
                y_pdf(ry + 3.3),
                item.item_no,
                pdf_escape(&item.part_number),
                pdf_escape(&item.name),
                item.quantity,
                item.total_mass_grams
            );
            // Balloon circle + leader line on primary view
            if let Some((bx_c, by_c, ax, ay)) = bom_balloon_geometry(drw, idx) {
                let _ = writeln!(
                    content,
                    "0.78 0.06 0.18 RG 0.6 w {:.2} {:.2} m {:.2} {:.2} l S",
                    x_pdf(ax),
                    y_pdf(ay),
                    x_pdf(bx_c),
                    y_pdf(by_c)
                );
                // 16-segment vector circle for balloon perimeter
                let r_mm = 3.0;
                for seg in 0..16 {
                    let a0 = (seg as f64) * std::f64::consts::TAU / 16.0;
                    let a1 = ((seg + 1) as f64) * std::f64::consts::TAU / 16.0;
                    let _ = writeln!(
                        content,
                        "{:.2} {:.2} m {:.2} {:.2} l S",
                        x_pdf(bx_c + r_mm * a0.cos()),
                        y_pdf(by_c + r_mm * a0.sin()),
                        x_pdf(bx_c + r_mm * a1.cos()),
                        y_pdf(by_c + r_mm * a1.sin())
                    );
                }
                let _ = writeln!(
                    content,
                    "BT /F1 7 Tf 0.78 0.06 0.18 rg {:.2} {:.2} Td ({}) Tj ET",
                    x_pdf(bx_c - 1.1),
                    y_pdf(by_c + 1.0),
                    item.item_no
                );
            }
        }
    }

    // Automatic DIN-style Hole Table (`BOHRUNGSTABELLE`) + callout tags in PDF
    if drw.config.show_hole_table && !drw.hole_table.is_empty() {
        if let Some(tv) = hole_table_callout_view(drw) {
            for (idx, h) in drw.hole_table.iter().enumerate() {
                let (hx, hy) = map_view_pt(tv, h.x_mm as f32, h.y_mm as f32);
                let ang = -std::f64::consts::FRAC_PI_4 + (idx as f64) * 0.55;
                let dist = (h.diameter_mm * 0.5 * tv.scale + 5.0).clamp(6.0, 14.0);
                let lx = (hx + dist * ang.cos()).clamp(bx + 6.0, bx + bw - 14.0);
                let ly = (hy + dist * ang.sin()).clamp(by + 10.0, by + bh - 10.0);
                let _ = writeln!(
                    content,
                    "0.08 0.37 0.76 RG 0.5 w {:.2} {:.2} m {:.2} {:.2} l S",
                    x_pdf(hx),
                    y_pdf(hy),
                    x_pdf(lx),
                    y_pdf(ly)
                );
                let _ = writeln!(
                    content,
                    "BT /F1 7 Tf 0.08 0.37 0.76 rg {:.2} {:.2} Td ({}) Tj ET",
                    x_pdf(lx + 1.0),
                    y_pdf(ly - 0.6),
                    pdf_escape(&h.tag)
                );
            }
        }
        let bom_offset = if drw.config.bom_items.is_empty() {
            0.0
        } else {
            4.6 * (drw.config.bom_items.len() as f64 + 1.0) + 3.0
        };
        let row_h = 4.4;
        let ht_h = row_h * (drw.hole_table.len() as f64 + 2.0);
        let ht_y = (tb_y - bom_offset - ht_h - 1.5).max(by + 10.0);
        let _ = writeln!(
            content,
            "0.07 0.09 0.13 RG 0.8 w {:.2} {:.2} {:.2} {:.2} re S",
            x_pdf(tb_x),
            y_pdf(ht_y + ht_h),
            tb_w * MM_TO_PT,
            ht_h * MM_TO_PT
        );
        let _ = writeln!(
            content,
            "BT /F1 7 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td (BOHRUNGSTABELLE) Tj ET",
            x_pdf(tb_x + 2.0),
            y_pdf(ht_y + 3.1)
        );
        let hdr_y = ht_y + row_h;
        let _ = writeln!(
            content,
            "0.07 0.09 0.13 RG 0.5 w {:.2} {:.2} m {:.2} {:.2} l S",
            x_pdf(tb_x),
            y_pdf(hdr_y),
            x_pdf(tb_x + tb_w),
            y_pdf(hdr_y)
        );
        let _ = writeln!(
            content,
            "BT /F1 6.5 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(tb_x + 2.0),
            y_pdf(hdr_y + 3.1),
            pdf_escape("Pos | X | Y | Ø / Gewinde | Tiefe")
        );
        for (idx, h) in drw.hole_table.iter().enumerate() {
            let ry = ht_y + row_h * ((idx + 2) as f64);
            let _ = writeln!(
                content,
                "0.6 0.64 0.69 RG 0.4 w {:.2} {:.2} m {:.2} {:.2} l S",
                x_pdf(tb_x),
                y_pdf(ry),
                x_pdf(tb_x + tb_w),
                y_pdf(ry)
            );
            let row_txt = format!(
                "{} | {:.1} | {:.1} | {} | {:.1}",
                h.tag,
                h.x_mm,
                h.y_mm,
                format_hole_dia_col(h),
                h.depth_mm
            );
            let _ = writeln!(
                content,
                "BT /F1 6.5 Tf 0.12 0.16 0.22 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(tb_x + 2.0),
                y_pdf(ry + 3.1),
                pdf_escape(&row_txt)
            );
        }
    }

    content
}

fn dxf_sanitize(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            'ä' => out.push_str("ae"),
            'ö' => out.push_str("oe"),
            'ü' => out.push_str("ue"),
            'Ä' => out.push_str("Ae"),
            'Ö' => out.push_str("Oe"),
            'Ü' => out.push_str("Ue"),
            'ß' => out.push_str("ss"),
            '–' => out.push('-'),
            'Ø' => out.push_str("%%c"),
            '±' => out.push_str("%%p"),
            '°' => out.push_str("%%d"),
            '\n' | '\r' => out.push(' '),
            c if c.is_ascii() => out.push(c),
            _ => out.push(' '),
        }
    }
    out
}

/// Generates a clean AutoCAD DXF (R12 ASCII) with VISIBLE, HIDDEN, CENTER, HATCH,
/// DIMENSIONS, DATUMS, GDT, BOM, BALLOONS, and BORDER layers (using LINE, CIRCLE & TEXT entities).
pub fn export_drawing_dxf(drw: &DrawingOutput) -> String {
    let mut dxf = String::with_capacity(48 * 1024);
    dxf.push_str("0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n");
    // Valid R12 TABLES section defining standard ISO linetypes (CONTINUOUS, DASHED, CENTER) & layers
    dxf.push_str(
        "0\nSECTION\n2\nTABLES\n\
         0\nTABLE\n2\nLTYPE\n70\n3\n\
         0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n\
         0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed __ __ __\n72\n65\n73\n2\n40\n4.5\n49\n3.0\n49\n-1.5\n\
         0\nLTYPE\n2\nCENTER\n70\n0\n3\nCenter ____ _ ____\n72\n65\n73\n4\n40\n10.5\n49\n6.0\n49\n-1.5\n49\n1.5\n49\n-1.5\n\
         0\nENDTAB\n\
         0\nTABLE\n2\nLAYER\n70\n15\n\
         0\nLAYER\n2\nBORDER\n70\n0\n62\n7\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nVISIBLE\n70\n0\n62\n7\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nHIDDEN\n70\n0\n62\n8\n6\nDASHED\n\
         0\nLAYER\n2\nCENTER\n70\n0\n62\n1\n6\nCENTER\n\
         0\nLAYER\n2\nHATCH\n70\n0\n62\n8\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nTHREADS\n70\n0\n62\n3\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nKNURL\n70\n0\n62\n5\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nDIMENSIONS\n70\n0\n62\n7\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nDIMENSIONS_REF\n70\n0\n62\n8\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nDATUMS\n70\n0\n62\n1\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nGDT\n70\n0\n62\n1\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nBOM\n70\n0\n62\n7\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nBALLOONS\n70\n0\n62\n1\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nDETAIL\n70\n0\n62\n1\n6\nDASHED\n\
         0\nLAYER\n2\nHOLE_TABLE\n70\n0\n62\n7\n6\nCONTINUOUS\n\
         0\nENDTAB\n\
         0\nENDSEC\n",
    );
    dxf.push_str("0\nSECTION\n2\nENTITIES\n");

    let sh = drw.sheet_height_mm;
    let emit_line = |buf: &mut String,
                     layer: &str,
                     color: u8,
                     x0: f64,
                     y0: f64,
                     x1: f64,
                     y1: f64| {
        let ltype = match layer {
            "HIDDEN" => "6\nDASHED\n",
            "CENTER" => "6\nCENTER\n",
            _ => "",
        };
        let _ = write!(
            buf,
            "0\nLINE\n8\n{layer}\n{ltype}62\n{color}\n10\n{x0:.3}\n20\n{:.3}\n30\n0.0\n11\n{x1:.3}\n21\n{:.3}\n31\n0.0\n",
            sh - y0,
            sh - y1
        );
    };
    let emit_circle = |buf: &mut String, layer: &str, color: u8, cx: f64, cy: f64, radius: f64| {
        let _ = write!(
            buf,
            "0\nCIRCLE\n8\n{layer}\n62\n{color}\n10\n{cx:.3}\n20\n{:.3}\n30\n0.0\n40\n{radius:.3}\n",
            sh - cy
        );
    };
    let emit_arc = |buf: &mut String,
                    layer: &str,
                    color: u8,
                    cx: f64,
                    cy: f64,
                    radius: f64,
                    start_deg: f64,
                    end_deg: f64| {
        let _ = write!(
            buf,
            "0\nARC\n8\n{layer}\n62\n{color}\n10\n{cx:.3}\n20\n{:.3}\n30\n0.0\n40\n{radius:.3}\n50\n{start_deg:.1}\n51\n{end_deg:.1}\n",
            sh - cy
        );
    };
    let emit_text = |buf: &mut String,
                     layer: &str,
                     color: u8,
                     x: f64,
                     y: f64,
                     height: f64,
                     text: &str| {
        let clean = dxf_sanitize(text);
        let _ = write!(
            buf,
            "0\nTEXT\n8\n{layer}\n62\n{color}\n10\n{x:.3}\n20\n{:.3}\n30\n0.0\n40\n{height:.2}\n1\n{clean}\n",
            sh - y
        );
    };
    let emit_italic_text = |buf: &mut String,
                            layer: &str,
                            color: u8,
                            x: f64,
                            y: f64,
                            height: f64,
                            text: &str| {
        let clean = dxf_sanitize(text);
        let _ = write!(
            buf,
            "0\nTEXT\n8\n{layer}\n62\n{color}\n10\n{x:.3}\n20\n{:.3}\n30\n0.0\n40\n{height:.2}\n51\n12.0\n1\n{clean}\n",
            sh - y
        );
    };
    let emit_rect = |buf: &mut String, layer: &str, color: u8, x: f64, y: f64, w: f64, h: f64| {
        emit_line(buf, layer, color, x, y, x + w, y);
        emit_line(buf, layer, color, x + w, y, x + w, y + h);
        emit_line(buf, layer, color, x + w, y + h, x, y + h);
        emit_line(buf, layer, color, x, y + h, x, y);
    };

    // Border rectangle & ISO title block (respecting TitleBlockTemplate when provided)
    let bx = 18.0;
    let by = 8.0;
    let bw = drw.sheet_width_mm - 26.0;
    let bh = drw.sheet_height_mm - 16.0;
    emit_rect(&mut dxf, "BORDER", 7, bx, by, bw, bh);

    // Unverified draft header banner or immutable SHA-256 sign-off stamp (parity with SVG/PDF)
    if !drw.approval_valid {
        let banner_txt = if drw.config.approval.is_some() {
            "ENTWURF / FREIGABE UNGUELTIG NACH AENDERUNG (NEUPRUEFUNG ERFORDERLICH)"
        } else {
            "ENTWURF / UNVERIFIZIERT (KEINE FERTIGUNGSFREIGABE)"
        };
        emit_text(&mut dxf, "BORDER", 1, bx + 3.0, by + 5.5, 2.8, banner_txt);
    } else if let Some(ref sign) = drw.config.approval {
        let short_fp: String = drw.content_fingerprint.chars().take(12).collect();
        let stamp = format!(
            "FERTIGUNGSFREIGABE REV. {} | {} | {} | SHA:{}",
            sign.revision, sign.approver, sign.date_iso, short_fp
        );
        emit_text(&mut dxf, "BORDER", 3, bx + 3.0, by + 5.5, 2.5, &stamp);
    }

    let (tb_company, tb_standard, _tb_hex, _tb_rgb, tb_extras) = resolve_title_block(&drw.config);
    let tb_w = 122.0;
    let tb_h = if tb_extras.is_empty() { 30.0 } else { 37.0 };
    let tb_x = bx + bw - tb_w;
    let tb_y = by + bh - tb_h;
    emit_rect(&mut dxf, "BORDER", 7, tb_x, tb_y, tb_w, tb_h);
    emit_line(
        &mut dxf,
        "BORDER",
        7,
        tb_x,
        tb_y + 10.0,
        tb_x + tb_w,
        tb_y + 10.0,
    );
    emit_line(
        &mut dxf,
        "BORDER",
        7,
        tb_x,
        tb_y + 20.0,
        tb_x + tb_w,
        tb_y + 20.0,
    );
    emit_text(
        &mut dxf,
        "BORDER",
        7,
        tb_x + 3.0,
        tb_y + 6.5,
        3.2,
        &format!("{tb_company} | {}", drw.config.title),
    );
    let (active_sz, active_orient) = drw.config.active_sheet_size_and_orientation();
    let dxf_sheet_lbl = active_sz.label_with_orientation(active_orient);
    let dxf_sheet_page = format!(
        "Blatt {} / {}",
        drw.config.active_sheet_number(),
        drw.config.sheet_count()
    );
    let dxf_mat_line = if tb_standard.is_empty() {
        format!("Werkstoff: {} | {}", drw.material_name, dxf_sheet_page)
    } else {
        format!(
            "Werkstoff: {} | Norm: {} | {}",
            drw.material_name, tb_standard, dxf_sheet_page
        )
    };
    emit_text(
        &mut dxf,
        "BORDER",
        7,
        tb_x + 3.0,
        tb_y + 16.0,
        2.5,
        &dxf_mat_line,
    );
    emit_text(
        &mut dxf,
        "BORDER",
        7,
        tb_x + 3.0,
        tb_y + 26.0,
        2.4,
        &format!(
            "Nr: {} | {} | {:.1} g | {} | {} | {}",
            drw.config.part_number,
            drw.scale_label,
            drw.mass_grams,
            drw.config.general_tolerance,
            drw.config.surface_finish,
            dxf_sheet_lbl
        ),
    );
    if !tb_extras.is_empty() {
        emit_line(
            &mut dxf,
            "BORDER",
            7,
            tb_x,
            tb_y + 30.0,
            tb_x + tb_w,
            tb_y + 30.0,
        );
        let extra_line = format_title_block_extras(&tb_extras);
        emit_text(
            &mut dxf,
            "BORDER",
            7,
            tb_x + 3.0,
            tb_y + 34.8,
            2.2,
            &extra_line,
        );
    }

    for v in &drw.views {
        let w_mm = (v.hlr.max_x - v.hlr.min_x) * v.scale;
        let h_mm = (v.hlr.max_y - v.hlr.min_y) * v.scale;
        let cx = v.center_mm[0];
        let cy = v.center_mm[1];

        // Centerlines
        emit_line(
            &mut dxf,
            "CENTER",
            1,
            cx - w_mm * 0.56,
            cy,
            cx + w_mm * 0.56,
            cy,
        );
        emit_line(
            &mut dxf,
            "CENTER",
            1,
            cx,
            cy - h_mm * 0.56,
            cx,
            cy + h_mm * 0.56,
        );

        // 45-degree section hatch lines
        if v.name == "section" && !drw.section_contours.is_empty() {
            for h in compute_section_hatch_lines(v, &drw.section_contours, 2.2) {
                emit_line(&mut dxf, "HATCH", 8, h[0], h[1], h[2], h[3]);
            }
        }

        for s in &v.hlr.visible {
            let (x0, y0) = map_view_pt(v, s[0], s[1]);
            let (x1, y1) = map_view_pt(v, s[2], s[3]);
            emit_line(&mut dxf, "VISIBLE", 7, x0, y0, x1, y1);
        }
        if drw.config.show_hidden_lines {
            for s in &v.hlr.hidden {
                let (x0, y0) = map_view_pt(v, s[0], s[1]);
                let (x1, y1) = map_view_pt(v, s[2], s[3]);
                emit_line(&mut dxf, "HIDDEN", 8, x0, y0, x1, y1);
            }
        }

        // DIN ISO 6410-1 thin 270-deg (3/4) thread arcs (true DXF ARC + TEXT entities)
        for ts in projected_threads_for_view(v, &drw.detected_threads) {
            emit_arc(
                &mut dxf,
                "THREADS",
                4,
                ts.cx_mm,
                ts.cy_mm,
                ts.r_arc_mm,
                90.0,
                360.0,
            );
            let ax = ts.cx_mm + ts.r_arc_mm * std::f64::consts::FRAC_1_SQRT_2;
            let ay = ts.cy_mm - ts.r_arc_mm * std::f64::consts::FRAC_1_SQRT_2;
            emit_line(
                &mut dxf,
                "THREADS",
                5,
                ax,
                ay,
                ts.leader_x_mm,
                ts.leader_y_mm,
            );
            emit_line(
                &mut dxf,
                "THREADS",
                5,
                ts.leader_x_mm,
                ts.leader_y_mm,
                ts.leader_x_mm + 9.0,
                ts.leader_y_mm,
            );
            emit_text(
                &mut dxf,
                "THREADS",
                5,
                ts.leader_x_mm + 0.8,
                ts.leader_y_mm - 0.8,
                2.6,
                &ts.callout,
            );
        }

        // Automatic ISO (REF) bounding dimensions on front view (light gray ACI 8 + italic oblique 12 deg)
        if v.name == "front" && w_mm > 2.0 && h_mm > 2.0 {
            let x0 = cx - w_mm * 0.5;
            let x1 = cx + w_mm * 0.5;
            let y_dim = cy + h_mm * 0.5 + 7.0;
            let val_w = v.hlr.max_x - v.hlr.min_x;
            emit_line(
                &mut dxf,
                "DIMENSIONS_REF",
                8,
                x0,
                cy + h_mm * 0.5 + 1.0,
                x0,
                y_dim + 1.8,
            );
            emit_line(
                &mut dxf,
                "DIMENSIONS_REF",
                8,
                x1,
                cy + h_mm * 0.5 + 1.0,
                x1,
                y_dim + 1.8,
            );
            emit_line(&mut dxf, "DIMENSIONS_REF", 8, x0, y_dim, x1, y_dim);
            emit_italic_text(
                &mut dxf,
                "DIMENSIONS_REF",
                8,
                cx - 8.0,
                y_dim - 1.2,
                2.5,
                &format!("({val_w:.1}) (REF)"),
            );

            let x_dim = x1 + 7.5;
            let y0 = cy - h_mm * 0.5;
            let y1 = cy + h_mm * 0.5;
            let val_h = v.hlr.max_y - v.hlr.min_y;
            emit_line(&mut dxf, "DIMENSIONS_REF", 8, x1 + 1.0, y0, x_dim + 1.8, y0);
            emit_line(&mut dxf, "DIMENSIONS_REF", 8, x1 + 1.0, y1, x_dim + 1.8, y1);
            emit_line(&mut dxf, "DIMENSIONS_REF", 8, x_dim, y0, x_dim, y1);
            emit_italic_text(
                &mut dxf,
                "DIMENSIONS_REF",
                8,
                x_dim + 1.4,
                cy,
                2.5,
                &format!("({val_h:.1}) (REF)"),
            );
        }

        let lbl_y = cy - h_mm * 0.5 - 3.5;
        emit_text(
            &mut dxf,
            "BORDER",
            7,
            cx - 18.0,
            lbl_y,
            2.8,
            &format!("{} ({})", v.label, drw.scale_label),
        );
    }

    // Magnified Detail Views (`DetailViewSpec`) in DXF
    for dv in resolve_detail_views(drw) {
        let _ = write!(
            dxf,
            "0\nCIRCLE\n8\nDETAIL\n6\nDASHED\n62\n1\n10\n{:.3}\n20\n{:.3}\n30\n0.0\n40\n{:.3}\n",
            dv.src_cx,
            sh - dv.src_cy,
            dv.src_r
        );
        emit_text(
            &mut dxf,
            "DETAIL",
            1,
            dv.src_cx + dv.src_r * 0.78 + 1.2,
            dv.src_cy - dv.src_r * 0.78 - 0.8,
            3.0,
            &dv.label,
        );
        let _ = write!(
            dxf,
            "0\nCIRCLE\n8\nDETAIL\n6\nDASHED\n62\n7\n10\n{:.3}\n20\n{:.3}\n30\n0.0\n40\n{:.3}\n",
            dv.det_cx,
            sh - dv.det_cy,
            dv.det_r
        );
        for s in &dv.visible_segs {
            emit_line(&mut dxf, "VISIBLE", 7, s[0], s[1], s[2], s[3]);
        }
        for s in &dv.hidden_segs {
            emit_line(&mut dxf, "HIDDEN", 8, s[0], s[1], s[2], s[3]);
        }
        emit_text(
            &mut dxf,
            "DETAIL",
            7,
            dv.det_cx - 18.0,
            dv.det_cy - dv.det_r - 2.4,
            2.8,
            &dv.title_text,
        );
    }

    // Automatic ISO 128 Centermarks & Bolt-Circle Pitch Circles in DXF
    for cl in &drw.centerlines {
        let arm = (cl.radius_sheet_mm + 2.2).clamp(3.0, 28.0);
        emit_line(
            &mut dxf,
            "CENTERLINES",
            3,
            cl.cx_mm - arm,
            cl.cy_mm,
            cl.cx_mm + arm,
            cl.cy_mm,
        );
        emit_line(
            &mut dxf,
            "CENTERLINES",
            3,
            cl.cx_mm,
            cl.cy_mm - arm,
            cl.cx_mm,
            cl.cy_mm + arm,
        );
    }
    for pcd in &drw.pitch_circles {
        let _ = write!(
            dxf,
            "0\nCIRCLE\n8\nCENTERLINES\n6\nCENTER\n62\n3\n10\n{:.3}\n20\n{:.3}\n30\n0.0\n40\n{:.3}\n",
            pcd.cx_mm,
            sh - pcd.cy_mm,
            pcd.pcd_radius_sheet_mm
        );
        emit_text(
            &mut dxf,
            "CENTERLINES",
            3,
            pcd.cx_mm + pcd.pcd_radius_sheet_mm * 0.72 + 1.5,
            pcd.cy_mm - pcd.pcd_radius_sheet_mm * 0.72 - 1.0,
            2.4,
            &format!("LK D{:.1} ({}x)", pcd.pcd_diameter_3d_mm, pcd.hole_count),
        );
    }

    // Manual/associative verified dimensions (crisp solid ink ACI 7 on DIMENSIONS layer)
    for m in &drw.config.manual_dimensions {
        emit_line(
            &mut dxf,
            "DIMENSIONS",
            if m.orphaned { 2 } else { 7 },
            m.x1_mm,
            m.y1_mm,
            m.x2_mm,
            m.y2_mm,
        );
        let mut full_lbl = m.formatted_label();
        if m.orphaned {
            full_lbl.push_str(" [VERWAIST]");
        }
        emit_text(
            &mut dxf,
            "DIMENSIONS",
            if m.orphaned { 2 } else { 7 },
            m.text_x_mm - 4.0,
            m.text_y_mm - 1.0,
            2.8,
            &full_lbl,
        );
    }

    // ISO 2553 Welding Symbols in DXF
    for w in &drw.config.weld_symbols {
        let dir = if w.ref_x_mm >= w.arrow_x_mm {
            1.0
        } else {
            -1.0
        };
        let tail_x = w.ref_x_mm + dir * 22.0;
        emit_line(
            &mut dxf,
            "WELDS",
            7,
            w.arrow_x_mm,
            w.arrow_y_mm,
            w.ref_x_mm,
            w.ref_y_mm,
        );
        emit_line(
            &mut dxf, "WELDS", 7, w.ref_x_mm, w.ref_y_mm, tail_x, w.ref_y_mm,
        );
        let mut weld_txt = format!("{} {}{:.1}", w.kind.iso_code(), w.size_prefix, w.size_mm);
        if !w.process_iso4063.trim().is_empty() {
            let _ = write!(weld_txt, " ({})", w.process_iso4063.trim());
        }
        emit_text(
            &mut dxf,
            "WELDS",
            7,
            w.ref_x_mm + dir * 2.0,
            w.ref_y_mm - 2.2,
            2.5,
            &weld_txt,
        );
    }

    // Assembly BOM Position Balloons in DXF
    for b in &drw.config.balloons {
        emit_line(
            &mut dxf,
            "BALLOONS",
            7,
            b.target_x_mm,
            b.target_y_mm,
            b.balloon_x_mm,
            b.balloon_y_mm,
        );
        emit_rect(
            &mut dxf,
            "BALLOONS",
            7,
            b.balloon_x_mm - 3.5,
            b.balloon_y_mm - 3.5,
            7.0,
            7.0,
        );
        emit_text(
            &mut dxf,
            "BALLOONS",
            7,
            b.balloon_x_mm - 1.5,
            b.balloon_y_mm + 1.0,
            2.6,
            &b.item_no.to_string(),
        );
    }

    // ISO Datum feature tags
    for d in &drw.config.datum_tags {
        emit_rect(&mut dxf, "DATUMS", 1, d.x_mm - 3.0, d.y_mm - 3.0, 6.0, 6.0);
        emit_line(
            &mut dxf,
            "DATUMS",
            1,
            d.x_mm,
            d.y_mm + 3.0,
            d.x_mm - 2.0,
            d.y_mm + 5.5,
        );
        emit_line(
            &mut dxf,
            "DATUMS",
            1,
            d.x_mm - 2.0,
            d.y_mm + 5.5,
            d.x_mm + 2.0,
            d.y_mm + 5.5,
        );
        emit_line(
            &mut dxf,
            "DATUMS",
            1,
            d.x_mm + 2.0,
            d.y_mm + 5.5,
            d.x_mm,
            d.y_mm + 3.0,
        );
        emit_text(
            &mut dxf,
            "DATUMS",
            1,
            d.x_mm - 1.4,
            d.y_mm + 1.2,
            3.0,
            d.letter.trim(),
        );
    }

    // DIN 82 Knurling callouts in DXF
    if !drw.detected_knurls.is_empty() {
        let kx = bx + 4.0;
        let gdt_h = if drw.config.gdt_callouts.is_empty() {
            0.0
        } else {
            (drw.config.gdt_callouts.len() as f64) * 6.2 + 8.0
        };
        let mut ky = by + bh - 8.0 - gdt_h - (drw.detected_knurls.len() as f64) * 5.0;
        emit_text(&mut dxf, "KNURL", 5, kx, ky - 1.5, 2.5, "RAENDELUNG DIN 82");
        for kn in &drw.detected_knurls {
            emit_text(
                &mut dxf,
                "KNURL",
                5,
                kx,
                ky + 2.4,
                2.5,
                &format!(
                    "{} D{:.1} x L{:.1} mm",
                    kn.callout, kn.diameter_mm, kn.length_mm
                ),
            );
            ky += 4.8;
        }
    }

    // GD&T Feature Control Frames
    if !drw.config.gdt_callouts.is_empty() {
        let gx = bx + 4.0;
        let mut gy = by + bh - 6.0 - (drw.config.gdt_callouts.len() as f64) * 6.2;
        emit_text(
            &mut dxf,
            "GDT",
            1,
            gx,
            gy - 1.5,
            2.5,
            "FORM- & LAGETOLERANZEN ISO 1101",
        );
        for g in &drw.config.gdt_callouts {
            emit_rect(&mut dxf, "GDT", 1, gx, gy, 11.0, 5.5);
            emit_rect(&mut dxf, "GDT", 1, gx + 11.0, gy, 15.0, 5.5);
            emit_rect(&mut dxf, "GDT", 1, gx + 26.0, gy, 9.0, 5.5);
            emit_text(
                &mut dxf,
                "GDT",
                1,
                gx + 1.0,
                gy + 3.9,
                2.4,
                &format!(
                    "[{} | {:.3} | {}] {}",
                    g.symbol.ascii_code(),
                    g.tolerance_mm,
                    g.datum,
                    g.note
                ),
            );
            gy += 6.2;
        }
    }

    // BOM Table & Real DXF CIRCLE Balloons with leader lines
    if !drw.config.bom_items.is_empty() {
        let row_h = 4.6;
        let bom_h = row_h * (drw.config.bom_items.len() as f64 + 1.0);
        let bom_y = tb_y - bom_h - 1.5;
        emit_rect(&mut dxf, "BOM", 7, tb_x, bom_y, tb_w, bom_h);
        emit_text(
            &mut dxf,
            "BOM",
            7,
            tb_x + 2.0,
            bom_y + 3.3,
            2.2,
            "Pos | Art.-Nr. | Benennung | Menge | Masse",
        );
        for (idx, item) in drw.config.bom_items.iter().enumerate() {
            let ry = bom_y + row_h * ((idx + 1) as f64);
            emit_line(&mut dxf, "BOM", 8, tb_x, ry, tb_x + tb_w, ry);
            emit_text(
                &mut dxf,
                "BOM",
                7,
                tb_x + 2.0,
                ry + 3.3,
                2.1,
                &format!(
                    "{} | {} | {} | {}x | {:.0} g",
                    item.item_no, item.part_number, item.name, item.quantity, item.total_mass_grams
                ),
            );
            if let Some((bx_c, by_c, ax, ay)) = bom_balloon_geometry(drw, idx) {
                emit_line(&mut dxf, "BALLOONS", 1, ax, ay, bx_c, by_c);
                emit_circle(&mut dxf, "BALLOONS", 1, bx_c, by_c, 3.0);
                emit_text(
                    &mut dxf,
                    "BALLOONS",
                    1,
                    bx_c - 1.0,
                    by_c + 1.0,
                    2.4,
                    &item.item_no.to_string(),
                );
            }
        }
    }

    // Automatic DIN-style Hole Table (`BOHRUNGSTABELLE`) + callout tags in DXF
    if drw.config.show_hole_table && !drw.hole_table.is_empty() {
        if let Some(tv) = hole_table_callout_view(drw) {
            for (idx, h) in drw.hole_table.iter().enumerate() {
                let (hx, hy) = map_view_pt(tv, h.x_mm as f32, h.y_mm as f32);
                let ang = -std::f64::consts::FRAC_PI_4 + (idx as f64) * 0.55;
                let dist = (h.diameter_mm * 0.5 * tv.scale + 5.0).clamp(6.0, 14.0);
                let lx = (hx + dist * ang.cos()).clamp(bx + 6.0, bx + bw - 14.0);
                let ly = (hy + dist * ang.sin()).clamp(by + 10.0, by + bh - 10.0);
                emit_line(&mut dxf, "HOLE_TABLE", 5, hx, hy, lx, ly);
                emit_text(&mut dxf, "HOLE_TABLE", 5, lx + 1.0, ly - 0.6, 2.4, &h.tag);
            }
        }
        let bom_offset = if drw.config.bom_items.is_empty() {
            0.0
        } else {
            4.6 * (drw.config.bom_items.len() as f64 + 1.0) + 3.0
        };
        let row_h = 4.4;
        let ht_h = row_h * (drw.hole_table.len() as f64 + 2.0);
        let ht_y = (tb_y - bom_offset - ht_h - 1.5).max(by + 10.0);
        emit_rect(&mut dxf, "HOLE_TABLE", 7, tb_x, ht_y, tb_w, ht_h);
        emit_text(
            &mut dxf,
            "HOLE_TABLE",
            7,
            tb_x + 2.0,
            ht_y + 3.1,
            2.3,
            "BOHRUNGSTABELLE",
        );
        let hdr_y = ht_y + row_h;
        emit_line(&mut dxf, "HOLE_TABLE", 7, tb_x, hdr_y, tb_x + tb_w, hdr_y);
        emit_text(
            &mut dxf,
            "HOLE_TABLE",
            7,
            tb_x + 2.0,
            hdr_y + 3.1,
            2.1,
            "Pos | X | Y | Ø / Gewinde | Tiefe",
        );
        for (idx, h) in drw.hole_table.iter().enumerate() {
            let ry = ht_y + row_h * ((idx + 2) as f64);
            emit_line(&mut dxf, "HOLE_TABLE", 8, tb_x, ry, tb_x + tb_w, ry);
            let row_txt = format!(
                "{} | {:.1} | {:.1} | {} | {:.1}",
                h.tag,
                h.x_mm,
                h.y_mm,
                format_hole_dia_col(h),
                h.depth_mm
            );
            emit_text(
                &mut dxf,
                "HOLE_TABLE",
                7,
                tb_x + 2.0,
                ry + 3.1,
                2.0,
                &row_txt,
            );
        }
    }

    dxf.push_str("0\nENDSEC\n0\nEOF\n");
    dxf
}

/// Parses `#RRGGBB` (or `RRGGBB`) into a sanitized `#rrggbb` SVG hex string and `(r, g, b)` PDF color.
fn parse_accent_hex(raw: &str) -> (String, (f64, f64, f64)) {
    let trimmed = raw.trim().trim_start_matches('#');
    if trimmed.len() == 6 && trimmed.bytes().all(|b| b.is_ascii_hexdigit()) {
        if let (Ok(r), Ok(g), Ok(b)) = (
            u8::from_str_radix(&trimmed[0..2], 16),
            u8::from_str_radix(&trimmed[2..4], 16),
            u8::from_str_radix(&trimmed[4..6], 16),
        ) {
            return (
                format!("#{}", trimmed.to_ascii_lowercase()),
                (r as f64 / 255.0, g as f64 / 255.0, b as f64 / 255.0),
            );
        }
    }
    ("#c8102e".to_string(), (0.78, 0.06, 0.18))
}

type ResolvedTitleBlock = (
    String,
    String,
    String,
    (f64, f64, f64),
    Vec<(String, String)>,
);

/// Resolves effective title-block company, standard, accent color, and extra metadata fields.
fn resolve_title_block(cfg: &DrawingDocument) -> ResolvedTitleBlock {
    if let Some(ref tpl) = cfg.title_block_template {
        let company = if tpl.company.trim().is_empty() {
            "HAINBUCH".to_string()
        } else {
            tpl.company.trim().to_string()
        };
        let standard = tpl.standard.trim().to_string();
        let (hex, rgb) = parse_accent_hex(&tpl.accent_hex);
        let extras: Vec<(String, String)> = tpl
            .extra_fields
            .iter()
            .filter(|(k, v)| !k.trim().is_empty() || !v.trim().is_empty())
            .map(|(k, v)| (k.trim().to_string(), v.trim().to_string()))
            .collect();
        (company, standard, hex, rgb, extras)
    } else {
        (
            "HAINBUCH".to_string(),
            String::new(),
            "#c8102e".to_string(),
            (0.78, 0.06, 0.18),
            Vec::new(),
        )
    }
}

fn format_title_block_extras(extras: &[(String, String)]) -> String {
    extras
        .iter()
        .map(|(k, v)| {
            if k.is_empty() {
                v.clone()
            } else if v.is_empty() {
                k.clone()
            } else {
                format!("{k}: {v}")
            }
        })
        .collect::<Vec<_>>()
        .join("  |  ")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::FeatureKind;

    #[test]
    fn hlr_drawing_exports_valid_svg_pdf_and_dxf() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.2);
        let solid = out.solid.as_ref().unwrap();
        let cfg = DrawingDocument::for_part(&doc);
        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );

        assert_eq!(drw.views.len(), 4);
        assert!(drw.views.iter().all(|v| !v.hlr.visible.is_empty()));
        assert!(drw.svg.contains("<svg") && drw.svg.contains("HAINBUCH"));

        let pdf = export_drawing_pdf(&drw);
        assert!(pdf.starts_with(b"%PDF-1.4"));
        assert!(pdf.ends_with(b"%%EOF\n"));
        assert!(pdf.len() > 1500);

        let dxf = export_drawing_dxf(&drw);
        assert!(dxf.contains("ENTITIES") && dxf.contains("VISIBLE") && dxf.contains("EOF"));
        assert!(
            !drw.section_contours.is_empty(),
            "expected real OCCT section contours"
        );
        assert!(drw.svg.contains("ISO 2768-mK") && drw.svg.contains("Ra 1.6"));
    }

    #[test]
    fn assembly_drawing_includes_bom_table_and_balloons() {
        let asm = crate::assembly::AssemblyDocument::sample_hainbuch_chuck_assembly();
        let out = asm.solve_and_build(0.35);
        let drw = generate_assembly_drawing(&asm.name, &out, None).expect("asm drawing");
        assert_eq!(drw.config.bom_items.len(), 4);
        assert!(drw.svg.contains("HB-1001-DN110"));
        assert!(drw.svg.contains("<circle"));
    }

    #[test]
    fn drawing_starts_clean_with_zero_default_gdt_ref_dims_and_immutable_signoff_invalidation() {
        // Verify NIST FIPS 180-4 SHA-256 vector & calendar date validation
        assert_eq!(
            sha256_hex(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
        assert!(is_valid_iso_date("2024-02-29")); // leap year
        assert!(!is_valid_iso_date("2026-02-29")); // non-leap year!
        assert!(!is_valid_iso_date("2026-13-01"));
        assert!(!is_valid_iso_date("12345678"));

        let mut doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        let solid = out.solid.as_ref().unwrap();
        let mut cfg = DrawingDocument::for_part(&doc);
        assert!(
            cfg.gdt_callouts.is_empty(),
            "must not fabricate default GD&T callouts"
        );

        let drw_draft = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        assert!(!drw_draft.approval_valid);
        assert!(drw_draft.config.gdt_callouts.is_empty());
        assert!(drw_draft
            .dimensions
            .iter()
            .all(|d| d.is_reference && d.label.contains("(REF)")));
        assert!(drw_draft.svg.contains("ENTWURF / UNVERIFIZIERT"));
        let fp_orig = drw_draft.model_fingerprint.clone();

        // Invalid calendar date (2026-02-29) or incomplete checklist MUST be rejected
        let bad = cfg.approve_for_manufacturing(
            "L. Konstruktion",
            "2026-02-29",
            "",
            DrawingApprovalChecklist {
                dimensions_verified: true,
                tolerances_verified: true,
                material_verified: true,
            },
            &fp_orig,
        );
        assert!(bad.is_err(), "non-leap date 2026-02-29 must be rejected");
        assert!(!cfg.is_approved_for_state(&fp_orig));

        // Complete auditable sign-off bound to exact SHA-256 model + drawing fingerprint succeeds
        let ok = cfg.approve_for_manufacturing(
            "L. Konstruktion",
            "2026-12-15",
            "Erstfreigabe Serie",
            DrawingApprovalChecklist {
                dimensions_verified: true,
                tolerances_verified: true,
                material_verified: true,
            },
            &fp_orig,
        );
        assert!(ok.is_ok());
        assert!(cfg.is_approved_for_state(&fp_orig));
        assert_eq!(cfg.revision_history.len(), 1);
        let drw_approved = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        assert!(drw_approved.approval_valid);
        assert!(!drw_approved.svg.contains("ENTWURF / UNVERIFIZIERT"));
        assert!(drw_approved.svg.contains("FERTIGUNGSFREIGABE REV. A"));

        // 1. Changing revision from "A" to "B" MUST immediately invalidate the old sign-off!
        let mut cfg_rev_b = cfg.clone();
        cfg_rev_b.revision = "B".into();
        assert!(!cfg_rev_b.is_approved_for_state(&fp_orig));
        let drw_rev_b = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg_rev_b,
        );
        assert!(!drw_rev_b.approval_valid);
        assert!(drw_rev_b.svg.contains("FREIGABE UNGUELTIG NACH AENDERUNG"));

        // 2. Changing drawing general tolerance MUST immediately invalidate the sign-off!
        let mut cfg_tol = cfg.clone();
        cfg_tol.general_tolerance = "ISO 2768-fH".into();
        assert!(!cfg_tol.is_approved_for_state(&fp_orig));

        // 3. Modifying the source 3D model geometry (e.g. changing flange height 18 -> 24 mm)
        // MUST immediately invalidate approval while preserving revision_history!
        if let Some(f) = doc
            .features
            .iter_mut()
            .find(|f| matches!(f.kind, crate::FeatureKind::ExtrudeBoss { .. }))
        {
            if let crate::FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
                *depth_mm = 24.0;
            }
        }
        let out_mod = doc.rebuild(0.25);
        let solid_mod = out_mod.solid.as_ref().unwrap();
        let drw_stale = generate_drawing(
            &doc,
            solid_mod,
            &out_mod.mesh,
            &out_mod.mass_props,
            out_mod.mass_grams,
            &cfg,
        );
        assert!(
            !drw_stale.approval_valid,
            "3D model edit must invalidate old drawing approval!"
        );
        assert!(drw_stale
            .approval_invalidation_reason
            .as_deref()
            .unwrap_or("")
            .contains("3D-Modell"));
        assert!(drw_stale.svg.contains("FREIGABE UNGUELTIG NACH AENDERUNG"));
        assert_eq!(
            drw_stale.config.revision_history.len(),
            1,
            "audit history must remain intact"
        );
        assert!(drw_stale.config.verify_revision_history_chain());
    }

    #[test]
    fn imported_step_silent_file_swap_same_volume_invalidates_approval() {
        // Construct two physically distinct parts with IDENTICAL volume, IDENTICAL surface area,
        // IDENTICAL outer bounding box, and IDENTICAL face/edge counts:
        // a 40x20x40 mm block with an off-center Ø8 hole at X=+10 vs X=-10!
        let make_block_with_hole = |hx: f64| -> BrepSolid {
            let blk = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).unwrap();
            let hole =
                BrepSolid::extrude_circle(PlaneFrame::top(), [hx, 0.0], 4.0, 40.0, true).unwrap();
            blk.cut(&hole).unwrap()
        };

        let step_path = std::env::temp_dir().join(format!(
            "hainbuch_swap_step_test_{}.step",
            std::process::id()
        ));
        make_block_with_hole(10.0).export_step(&step_path).unwrap();

        let mut doc = PartDocument::empty("ExternalStepPart");
        doc.push_feature(
            "ImportedStep",
            crate::FeatureKind::ImportedStep {
                path: step_path.clone(),
            },
        );
        let out_a = doc.rebuild(0.25);
        let solid_a = out_a.solid.as_ref().unwrap();
        let mut cfg = DrawingDocument::for_part(&doc);
        let drw_a = generate_drawing(
            &doc,
            solid_a,
            &out_a.mesh,
            &out_a.mass_props,
            out_a.mass_grams,
            &cfg,
        );
        cfg.approve_for_manufacturing(
            "Q. Pruefer",
            "2026-12-15",
            "Freigabe STEP A",
            DrawingApprovalChecklist {
                dimensions_verified: true,
                tolerances_verified: true,
                material_verified: true,
            },
            &drw_a.model_fingerprint,
        )
        .expect("approve A");
        let drw_a_ok = generate_drawing(
            &doc,
            solid_a,
            &out_a.mesh,
            &out_a.mass_props,
            out_a.mass_grams,
            &cfg,
        );
        assert!(drw_a_ok.approval_valid);
        assert!(cfg.verify_revision_history_chain());

        // Silently overwrite the external STEP file on disk with mirrored/shifted hole (X=-10)!
        // Volume, area, bbox, face count, edge count, AND PartDocument JSON are all identical!
        make_block_with_hole(-10.0).export_step(&step_path).unwrap();
        let out_b = doc.rebuild(0.25);
        let solid_b = out_b.solid.as_ref().unwrap();
        assert!((out_a.mass_props.volume_mm3 - out_b.mass_props.volume_mm3).abs() < 1e-2);
        assert_eq!(out_a.mesh.faces.len(), out_b.mesh.faces.len());

        let drw_b = generate_drawing(
            &doc,
            solid_b,
            &out_b.mesh,
            &out_b.mass_props,
            out_b.mass_grams,
            &cfg,
        );
        assert_ne!(
            drw_a.model_fingerprint, drw_b.model_fingerprint,
            "silent STEP file replacement MUST change true B-Rep + STEP fingerprint!"
        );
        assert!(
            !drw_b.approval_valid,
            "approval MUST be invalidated when external STEP geometry changes!"
        );
        assert!(drw_b.svg.contains("FREIGABE UNGUELTIG NACH AENDERUNG"));

        // Verify tampering with audit history breaks hash chain
        let mut tampered = cfg.clone();
        tampered.revision_history[0].approver = "Fake Approver".into();
        assert!(!tampered.verify_revision_history_chain());

        let _ = std::fs::remove_file(&step_path);
    }

    #[test]
    fn pdf_and_dxf_exports_achieve_full_parity_with_dims_datums_gdt_bom_and_section_hatch() {
        let asm = crate::assembly::AssemblyDocument::sample_hainbuch_chuck_assembly();
        let asm_out = asm.solve_and_build(0.35);

        let mut cfg = DrawingDocument {
            include_section_view: true,
            ..DrawingDocument::default()
        };
        cfg.manual_dimensions.push(ManualDimension {
            id: 1,
            kind: ManualDimensionKind::Diameter,
            x1_mm: 55.0,
            y1_mm: 60.0,
            x2_mm: 95.0,
            y2_mm: 60.0,
            text_x_mm: 75.0,
            text_y_mm: 57.0,
            value_text: "120.0".into(),
            tolerance_fit: "H7".into(),
            tnp_face_key: None,
            associative: None,
            orphaned: false,
        });
        cfg.datum_tags.push(DatumTag {
            letter: "A".into(),
            x_mm: 48.0,
            y_mm: 85.0,
        });
        cfg.gdt_callouts.push(GdtCallout {
            symbol: GdtSymbol::Concentricity,
            tolerance_mm: 0.015,
            datum: "A".into(),
            note: "Spannbohrung".into(),
        });

        let drw = generate_assembly_drawing(&asm.name, &asm_out, Some(&cfg)).expect("asm drw");
        assert!(
            !drw.section_contours.is_empty(),
            "expected section contours"
        );
        assert!(!drw.material_name.is_empty());
        assert!(!drw.model_fingerprint.is_empty());

        // SVG must include 45-degree hatch path + leader lines + manual dim + datum + GD&T + BOM
        assert!(
            drw.svg.contains("#475569"),
            "SVG must render 45-deg section hatch path"
        );
        assert!(drw.svg.contains("120.0 H7"));
        assert!(drw.svg.contains("HB-1001-DN110"));

        // PDF parser check: must contain manual dim, datum, GD&T, BOM, centerlines, and section hatch strokes
        let pdf_bytes = export_drawing_pdf(&drw);
        let pdf_str = String::from_utf8_lossy(&pdf_bytes);
        assert!(pdf_str.starts_with("%PDF-1.4"));
        assert!(
            pdf_str.contains("D120.0 H7"),
            "PDF missing manual dimension: {pdf_str:.300}"
        );
        assert!(pdf_str.contains("(A) Tj"), "PDF missing datum tag A");
        assert!(
            pdf_str.contains("[CONC | 0.015 | A] Spannbohrung"),
            "PDF missing GD&T frame"
        );
        assert!(pdf_str.contains("HB-1001-DN110"), "PDF missing BOM item");
        assert!(
            pdf_str.contains("0.28 0.33 0.41 RG 0.45 w"),
            "PDF missing 45-deg section hatch strokes"
        );
        assert!(
            pdf_str.contains("[6 2 1.5 2] 0 d"),
            "PDF missing centerlines"
        );

        // DXF parser check: verify layers HATCH, CENTER, DIMENSIONS, DATUMS, GDT, BOM, BALLOONS and CIRCLE/TEXT entities
        let dxf = export_drawing_dxf(&drw);
        assert!(dxf.contains("\n8\nHATCH\n"), "DXF missing HATCH layer");
        assert!(dxf.contains("\n8\nCENTER\n"), "DXF missing CENTER layer");
        assert!(
            dxf.contains("\n8\nDIMENSIONS\n"),
            "DXF missing DIMENSIONS layer"
        );
        assert!(
            dxf.contains("%%c120.0 H7"),
            "DXF missing manual dimension text"
        );
        assert!(dxf.contains("\n8\nDATUMS\n"), "DXF missing DATUMS layer");
        assert!(dxf.contains("\n8\nGDT\n"), "DXF missing GDT layer");
        assert!(
            dxf.contains("[CONC | 0.015 | A] Spannbohrung"),
            "DXF missing GD&T text"
        );
        assert!(
            dxf.contains("\n8\nBOM\n") && dxf.contains("HB-1001-DN110"),
            "DXF missing BOM table"
        );
        assert!(
            dxf.contains("\n0\nCIRCLE\n8\nBALLOONS\n"),
            "DXF missing real CIRCLE entities for BOM balloons"
        );
        assert!(
            dxf.contains("\n0\nTEXT\n"),
            "DXF missing real TEXT entities"
        );

        // Large 2500mm part must slice cleanly via scale-free section_half_space (no 1000^3 truncation!)
        let huge = BrepSolid::make_box([2500.0, 200.0, 200.0], [-1250.0, 0.0, -100.0]).unwrap();
        let h_mp = huge.mass_properties();
        let h_mesh = huge.tessellate(1.0, 0.35);
        let h_doc = PartDocument::empty("HugeBeam");
        let h_drw = generate_drawing(
            &h_doc,
            &huge,
            &h_mesh,
            &h_mp,
            1000.0,
            &DrawingDocument::default(),
        );
        assert!(
            h_drw
                .views
                .iter()
                .any(|v| v.name == "section" && !v.hlr.visible.is_empty()),
            "2500mm beam must produce a full non-empty section view via section_half_space"
        );
    }

    #[test]
    fn horizontal_m8_core_bore_and_knurl_render_din_iso_6410_and_din82_in_svg_pdf_dxf() {
        // 30x30x30 block with a horizontal Z-axis Ø6.8 mm M8 core bore + explicit DIN 82 DiamondRGE knurl
        let blk = BrepSolid::make_box([30.0, 30.0, 30.0], [-15.0, 0.0, -15.0]).expect("box");
        let bore = BrepSolid::make_cylinder(3.4, 40.0, [0.0, 15.0, -20.0], [0.0, 0.0, 1.0])
            .expect("Ø6.8 Z-axis bore");
        let solid = blk.cut(&bore).expect("block with horizontal M8 core bore");
        let mp = solid.mass_properties();
        let mesh = solid.tessellate(0.2, 0.25);

        let mut doc = PartDocument::empty("M8HorizontalBlock");
        doc.push_feature(
            "Rändelung RGE 0,8",
            FeatureKind::Knurl {
                face_id: 0,
                face_signature: None,
                plane: crate::PlaneRef::new(crate::BasePlane::Front, 0.0),
                pattern: crate::threads::KnurlPattern::DiamondRGE,
                pitch_mm: 0.8,
                length_mm: 14.0,
                offset_mm: 0.0,
                depth_mm: 0.35,
                modeled_3d: false,
            },
        );

        let cfg = DrawingDocument::for_part(&doc);
        let drw = generate_drawing(&doc, &solid, &mesh, &mp, 200.0, &cfg);

        assert!(
            drw.detected_threads.iter().any(|t| t.designation == "M8"
                && t.is_internal
                && (t.pitch_mm - 1.25).abs() < 1e-3),
            "expected auto-recognized internal M8 thread, got: {:?}",
            drw.detected_threads
        );
        assert!(
            drw.detected_knurls
                .iter()
                .any(|k| k.callout == "RGE 0,8 DIN 82"),
            "expected RGE 0,8 DIN 82 knurl callout, got: {:?}",
            drw.detected_knurls
        );

        // SVG parity: thin 270-deg arc (`0 1 1`) + M8 callout + DIN 82 knurl callout
        assert!(
            drw.svg.contains("0 1 1"),
            "SVG missing DIN ISO 6410-1 3/4 thread arc"
        );
        assert!(drw.svg.contains(">M8<"), "SVG missing M8 thread callout");
        assert!(
            drw.svg.contains("RGE 0,8 DIN 82"),
            "SVG missing DIN 82 knurl callout"
        );

        // PDF parity: thin 270-deg arc strokes + (M8) Tj + RGE 0,8 DIN 82
        let pdf_bytes = export_drawing_pdf(&drw);
        let pdf_str = String::from_utf8_lossy(&pdf_bytes);
        assert!(
            pdf_str.contains("0.07 0.09 0.13 RG 0.5 w"),
            "PDF missing thin 3/4 thread arc stroke"
        );
        assert!(pdf_str.contains("(M8) Tj"), "PDF missing M8 thread callout");
        assert!(
            pdf_str.contains("RGE 0,8 DIN 82"),
            "PDF missing DIN 82 knurl callout"
        );

        // DXF parity: true DXF ARC entity (90..360 deg) on THREADS layer + TEXT M8 + KNURL layer
        let dxf = export_drawing_dxf(&drw);
        assert!(
            dxf.contains("0\nARC\n8\nTHREADS\n"),
            "DXF missing true ARC entity on THREADS layer"
        );
        assert!(
            dxf.contains("\n50\n90.0\n51\n360.0\n"),
            "DXF thread ARC must span 270 degrees (90.0..360.0)"
        );
        assert!(
            dxf.contains("0\nTEXT\n8\nTHREADS\n") && dxf.contains("\n1\nM8\n"),
            "DXF missing M8 TEXT entity on THREADS layer"
        );
        assert!(
            dxf.contains("0\nTEXT\n8\nKNURL\n") && dxf.contains("RGE 0,8 DIN 82"),
            "DXF missing DIN 82 knurl TEXT entity"
        );
    }

    #[test]
    fn wave1_drawing_iso_first_angle_scale_pdf_escape_dxf_tables_and_hatch_dedup() {
        // 1. ISO 5455 scale selection must strictly fit (no 0.92 overflow!) and support large assemblies
        let (s_over, lbl_over) = pick_iso_scale(0.95);
        assert!(
            s_over <= 0.95,
            "scale {lbl_over} ({s_over}) must not overflow raw_scale 0.95"
        );
        assert_eq!(lbl_over, "1:2");

        // 4270 mm hypercar on A3 cell (~100 mm) -> raw_scale ~ 0.0234 -> must pick 1:50 (0.02), NOT 1:10!
        let (s_car, lbl_car) = pick_iso_scale(100.0 / 4270.0);
        assert_eq!(lbl_car, "1:50");
        assert!((s_car - 0.02).abs() < 1e-9);

        // Micro watch gear -> supports 10:1 and 5:1
        assert_eq!(pick_iso_scale(6.2).1, "5:1");
        assert_eq!(pick_iso_scale(12.0).1, "10:1");

        // 2. PDF string escaping must strip CR/LF/control chars so literal strings cannot break PDF syntax
        let escaped = pdf_escape("Line1\n(Evil)\r\nLine2\tØ10");
        assert!(!escaped.contains('\n') && !escaped.contains('\r') && !escaped.contains('\t'));
        assert!(escaped.contains("\\(Evil\\)") && escaped.contains("D10"));

        // 3. ISO First-Angle projection: view placed right of Front is Left-side view (-X)
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        let solid = out.solid.as_ref().unwrap();
        let cfg = DrawingDocument::for_part(&doc);
        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        let side = drw
            .views
            .iter()
            .find(|v| v.name == "left")
            .expect("ISO First-Angle left view");
        let front = drw
            .views
            .iter()
            .find(|v| v.name == "front")
            .expect("front view");
        assert_eq!(side.label, "SEITENANSICHT LINKS");
        assert!(
            side.center_mm[0] > front.center_mm[0],
            "First-Angle left view sits right of Front"
        );
        assert_eq!(
            orthogonal_view_frame("left"),
            Some(([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]))
        );

        // 4. DXF must include R12 TABLES section with LTYPE (DASHED, CENTER) & LAYER definitions
        let dxf = export_drawing_dxf(&drw);
        assert!(
            dxf.contains("0\nSECTION\n2\nTABLES\n"),
            "DXF missing TABLES section"
        );
        assert!(
            dxf.contains("0\nLTYPE\n2\nDASHED\n"),
            "DXF missing DASHED LTYPE"
        );
        assert!(
            dxf.contains("0\nLTYPE\n2\nCENTER\n"),
            "DXF missing CENTER LTYPE"
        );
        assert!(
            dxf.contains("0\nLAYER\n2\nHIDDEN\n70\n0\n62\n8\n6\nDASHED\n"),
            "DXF HIDDEN layer missing DASHED linetype"
        );

        // 5. Section hatch deduplication: duplicating a square's edge in reversed order must NOT break hatch parity
        let dummy_view = DrawingViewSheet {
            name: "section".into(),
            label: "SCHNITT".into(),
            center_mm: [100.0, 100.0],
            scale: 1.0,
            hlr: HlrView2D {
                visible: Vec::new(),
                hidden: Vec::new(),
                min_x: -10.0,
                max_x: 10.0,
                min_y: -10.0,
                max_y: 10.0,
            },
        };
        let clean_square = [
            [-10.0_f32, -10.0, 10.0, -10.0],
            [10.0, -10.0, 10.0, 10.0],
            [10.0, 10.0, -10.0, 10.0],
            [-10.0, 10.0, -10.0, -10.0],
        ];
        let dup_square = [
            [-10.0_f32, -10.0, 10.0, -10.0],
            [10.0, -10.0, 10.0, 10.0],
            [10.0, 10.0, 10.0, -10.0], // exact reversed duplicate seam edge!
            [10.0, 10.0, -10.0, 10.0],
            [-10.0, 10.0, -10.0, -10.0],
        ];
        let h_clean = compute_section_hatch_lines(&dummy_view, &clean_square, 2.0);
        let h_dup = compute_section_hatch_lines(&dummy_view, &dup_square, 2.0);
        assert!(!h_clean.is_empty());
        assert_eq!(
            h_clean.len(),
            h_dup.len(),
            "duplicate contour edge must not corrupt hatch parity"
        );
    }

    #[test]
    fn exploded_assembly_drawing_and_custom_title_block_template_render_in_svg_pdf_and_dxf() {
        let mut asm = crate::assembly::AssemblyDocument::sample_hainbuch_chuck_assembly();
        let asm_compact = asm.solve_and_build(0.35);
        asm.exploded_factor = 1.0;
        let asm_exploded = asm.solve_and_build(0.35);
        assert!(asm_exploded.exploded_compound_solid.is_some());

        let mut cfg = DrawingDocument {
            exploded: true,
            title_block_template: Some(TitleBlockTemplate {
                company: "ACME Precision".into(),
                standard: "DIN ISO 7200".into(),
                accent_hex: "#0055a5".into(),
                extra_fields: vec![
                    ("Projekt".into(), "TOPlus-65".into()),
                    ("Pruefer".into(), "M. Weber".into()),
                ],
            }),
            ..DrawingDocument::default()
        };
        cfg.manual_dimensions.push(ManualDimension {
            id: 1,
            kind: ManualDimensionKind::Linear,
            x1_mm: 55.0,
            y1_mm: 60.0,
            x2_mm: 105.0,
            y2_mm: 60.0,
            text_x_mm: 80.0,
            text_y_mm: 57.0,
            value_text: "110.0".into(),
            tolerance_fit: "h6".into(),
            tnp_face_key: None,
            associative: None,
            orphaned: false,
        });

        let drw_compact =
            generate_assembly_drawing(&asm.name, &asm_compact, None).expect("compact");
        let drw_exp =
            generate_assembly_drawing(&asm.name, &asm_exploded, Some(&cfg)).expect("exploded");

        // Exploded view must be labeled EXPLOSIONSANSICHT and have taller HLR projection than compact
        let exp_view = drw_exp
            .views
            .iter()
            .find(|v| v.label == "EXPLOSIONSANSICHT")
            .expect("expected EXPLOSIONSANSICHT view");
        assert_eq!(exp_view.name, "exploded");
        let compact_front = drw_compact
            .views
            .iter()
            .find(|v| v.name == "front")
            .unwrap();
        let exp_front = drw_exp.views.iter().find(|v| v.name == "front").unwrap();
        assert!(
            (exp_front.hlr.max_y - exp_front.hlr.min_y)
                > (compact_front.hlr.max_y - compact_front.hlr.min_y) + 20.0,
            "exploded assembly projection must span taller height than assembled view"
        );

        // SVG assertions: EXPLOSIONSANSICHT, custom TitleBlockTemplate, and distinct associative vs (REF) style
        assert!(drw_exp.svg.contains("EXPLOSIONSANSICHT"));
        assert!(drw_exp.svg.contains("ACME Precision"));
        assert!(drw_exp.svg.contains("DIN ISO 7200"));
        assert!(drw_exp.svg.contains("#0055a5"));
        assert!(drw_exp.svg.contains("Projekt: TOPlus-65"));
        assert!(drw_exp.svg.contains("Pruefer: M. Weber"));
        assert!(drw_exp
            .svg
            .contains(r##"font-style="italic" fill="#64748b""##));
        assert!(drw_exp.svg.contains("(REF)"));
        assert!(drw_exp.svg.contains("110.0 h6"));

        // PDF assertions: EXPLOSIONSANSICHT, custom template, /F2 Helvetica-Oblique for (REF), crisp ink for manual
        let pdf_bytes = export_drawing_pdf(&drw_exp);
        let pdf_str = String::from_utf8_lossy(&pdf_bytes);
        assert!(pdf_str.starts_with("%PDF-1.4"));
        assert!(pdf_str.contains("EXPLOSIONSANSICHT"));
        assert!(pdf_str.contains("ACME Precision"));
        assert!(pdf_str.contains("DIN ISO 7200"));
        assert!(pdf_str.contains("0.00 0.33 0.65 rg"));
        assert!(pdf_str.contains("Projekt: TOPlus-65"));
        assert!(pdf_str.contains("/BaseFont /Helvetica-Oblique"));
        assert!(pdf_str.contains("/F2 7.5 Tf 0.40 0.45 0.55 rg"));
        assert!(pdf_str.contains("110.0 h6"));

        // DXF assertions: EXPLOSIONSANSICHT, custom template, DIMENSIONS vs DIMENSIONS_REF + oblique angle
        let dxf = export_drawing_dxf(&drw_exp);
        assert!(dxf.contains("EXPLOSIONSANSICHT"));
        assert!(dxf.contains("ACME Precision"));
        assert!(dxf.contains("DIN ISO 7200"));
        assert!(dxf.contains("Projekt: TOPlus-65"));
        assert!(dxf.contains("\n8\nDIMENSIONS_REF\n"));
        assert!(dxf.contains("\n51\n12.0\n"));
        assert!(dxf.contains("110.0 h6"));
    }

    #[test]
    fn part_model_fingerprint_is_deterministic_for_configuration_overrides() {
        use crate::PartConfiguration;
        use std::collections::HashMap;

        let solid = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
        let mesh = solid.tessellate(0.5, 0.3);
        let mp = solid.mass_properties();

        let keys = [
            ("Alpha", "10"),
            ("Beta", "20"),
            ("Gamma", "30"),
            ("Delta", "40"),
            ("Epsilon", "50"),
            ("Zeta", "60"),
        ];

        let mut map_a = HashMap::new();
        for (k, v) in keys {
            map_a.insert(k.to_string(), v.to_string());
        }
        let mut map_b = HashMap::new();
        for (k, v) in keys.into_iter().rev() {
            map_b.insert(k.to_string(), v.to_string());
        }

        let mut doc_a = PartDocument::empty("DeterminismPart");
        doc_a.configurations.push(PartConfiguration {
            name: "Cfg1".into(),
            suppressed_features: vec![],
            parameter_overrides: map_a,
            material_override: None,
        });

        let mut doc_b = PartDocument::empty("DeterminismPart");
        doc_b.configurations.push(PartConfiguration {
            name: "Cfg1".into(),
            suppressed_features: vec![],
            parameter_overrides: map_b,
            material_override: None,
        });

        let fp_a = compute_part_model_fingerprint(&doc_a, Some(&solid), &mp, &mesh);
        let fp_b = compute_part_model_fingerprint(&doc_b, Some(&solid), &mp, &mesh);
        assert_eq!(
            fp_a, fp_b,
            "SHA-256 model fingerprint must be deterministic regardless of HashMap override order"
        );
    }

    #[test]
    fn wave4_drawing_atomic_save_and_mirrored_thread_callouts() {
        let mut doc = PartDocument::empty("MirroredDrawingPart");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_circle(25.0, 0.0, 12.0, false);
        let sk_id = doc.push_feature(
            "SkBoss",
            FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Boss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 25.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.push_feature(
            "M8Gewinde",
            FeatureKind::HoleWizard {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                x_mm: 25.0,
                y_mm: 0.0,
                diameter_mm: 6.8,
                depth_mm: 18.0,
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
            "Spiegeln",
            FeatureKind::MirrorBody {
                plane: crate::PlaneRef::new(crate::BasePlane::Right, 0.0),
                fuse: true,
            },
        );

        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("mirrored solid");
        let drw_cfg = DrawingDocument::for_part(&doc);
        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &drw_cfg,
        );
        assert!(
            drw.detected_threads
                .iter()
                .any(|t| !t.left_hand && t.designation == "M8"),
            "drawing must include original RH M8 thread: {:?}",
            drw.detected_threads
        );
        assert!(
            drw.detected_threads
                .iter()
                .any(|t| t.left_hand && t.designation == "M8 LH"),
            "drawing must include mirrored LH M8 thread: {:?}",
            drw.detected_threads
        );

        // Atomic DrawingDocument::save_to_file leaves no .tmp artifacts and round-trips cleanly
        let tmp_dir =
            std::env::temp_dir().join(format!("hainbuch_drw_atomic_{}", std::process::id()));
        let _ = std::fs::create_dir_all(&tmp_dir);
        let drw_path = tmp_dir.join("sheet.hcdrw");
        drw_cfg
            .save_to_file(&drw_path)
            .expect("atomic save drawing");
        let raw = std::fs::read_to_string(&drw_path).expect("read drawing json");
        let loaded = DrawingDocument::from_json_str(&raw).expect("parse drawing json");
        assert_eq!(loaded.title, drw_cfg.title);
        let stale_tmps = std::fs::read_dir(&tmp_dir)
            .unwrap()
            .filter_map(|e| e.ok())
            .filter(|e| e.file_name().to_string_lossy().ends_with(".tmp"))
            .count();
        assert_eq!(stale_tmps, 0, "atomic save must not leave .tmp files");
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn v481_dxf_draft_banner_and_plusminus_degree_symbols_in_dxf_and_pdf() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("flange solid");
        let mut drw_cfg = DrawingDocument::for_part(&doc);
        drw_cfg.manual_dimensions.push(ManualDimension {
            id: 1,
            kind: ManualDimensionKind::Angle,
            x1_mm: 50.0,
            y1_mm: 50.0,
            x2_mm: 80.0,
            y2_mm: 50.0,
            text_x_mm: 65.0,
            text_y_mm: 45.0,
            value_text: "45° ±0.5".into(),
            tolerance_fit: "±0.1°".into(),
            tnp_face_key: None,
            associative: None,
            orphaned: false,
        });

        let drw_draft = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &drw_cfg,
        );
        assert!(!drw_draft.approval_valid);
        let dxf_draft = export_drawing_dxf(&drw_draft);
        assert!(
            dxf_draft.contains("ENTWURF / UNVERIFIZIERT"),
            "unapproved DXF must carry draft banner"
        );
        assert!(
            dxf_draft.contains("45%%d %%p0.5 %%p0.1%%d"),
            "DXF must encode degree as %%d and plus-minus as %%p, got snippet"
        );

        let pdf_bytes = export_drawing_pdf(&drw_draft);
        let pdf_str = String::from_utf8_lossy(&pdf_bytes);
        assert!(
            pdf_str.contains("/Encoding /WinAnsiEncoding"),
            "PDF fonts must specify WinAnsiEncoding"
        );
        assert!(
            pdf_str.contains("45\\260 \\2610.5 \\2610.1\\260"),
            "PDF must preserve Latin-1 degree (\\260) and plus-minus (\\261)"
        );

        // Approve drawing -> DXF banner switches from ENTWURF to FERTIGUNGSFREIGABE
        drw_cfg.revision = "A".into();
        drw_cfg
            .approve_for_manufacturing(
                "Pruefstelle",
                "2026-12-18",
                "Freigegeben",
                DrawingApprovalChecklist {
                    dimensions_verified: true,
                    tolerances_verified: true,
                    material_verified: true,
                },
                &drw_draft.model_fingerprint,
            )
            .expect("approve drawing");
        let drw_ok = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &drw_cfg,
        );
        assert!(drw_ok.approval_valid);
        let dxf_ok = export_drawing_dxf(&drw_ok);
        assert!(!dxf_ok.contains("ENTWURF / UNVERIFIZIERT"));
        assert!(
            dxf_ok.contains("FERTIGUNGSFREIGABE REV. A"),
            "approved DXF must emit FERTIGUNGSFREIGABE stamp"
        );
    }

    #[test]
    fn v500_iso216_a4_to_a0_portrait_landscape_and_multi_sheet_title_block() {
        let expected = [
            (SheetSize::A4Landscape, (297.0, 210.0), (210.0, 297.0)),
            (SheetSize::A3Landscape, (420.0, 297.0), (297.0, 420.0)),
            (SheetSize::A2, (594.0, 420.0), (420.0, 594.0)),
            (SheetSize::A1, (841.0, 594.0), (594.0, 841.0)),
            (SheetSize::A0, (1189.0, 841.0), (841.0, 1189.0)),
        ];
        assert_eq!(SheetSize::ALL.len(), 5);
        for (sz, land, port) in expected {
            assert_eq!(sz.dims_mm(), land);
            assert_eq!(
                sz.dims_mm_with_orientation(SheetOrientation::Landscape),
                land
            );
            assert_eq!(
                sz.dims_mm_with_orientation(SheetOrientation::Portrait),
                port
            );
        }

        // Single-sheet Portrait check
        let mut cfg = DrawingDocument {
            sheet_size: SheetSize::A2,
            orientation: SheetOrientation::Portrait,
            ..DrawingDocument::default()
        };
        assert_eq!(cfg.active_sheet_dims(), (420.0, 594.0));
        assert_eq!(cfg.sheet_count(), 1);

        // Multi-sheet package: 2 sheets -> active dims from sheet 1 + "Blatt 1 / 2" in SVG, PDF & DXF
        cfg.sheets = vec![
            DrawingSheetSpec {
                sheet_number: 1,
                title: "Hauptansichten".into(),
                size: SheetSize::A1,
                orientation: SheetOrientation::Portrait,
                scale: 1.0,
            },
            DrawingSheetSpec {
                sheet_number: 2,
                title: "Details & Bohrungstabelle".into(),
                size: SheetSize::A3Landscape,
                orientation: SheetOrientation::Landscape,
                scale: 2.0,
            },
        ];
        assert_eq!(cfg.sheet_count(), 2);
        assert_eq!(cfg.active_sheet_dims(), (594.0, 841.0));

        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("flange solid");
        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        assert!((drw.sheet_width_mm - 594.0).abs() < 1e-6);
        assert!((drw.sheet_height_mm - 841.0).abs() < 1e-6);
        assert!(drw.svg.contains("Blatt 1 / 2"));
        assert!(drw.svg.contains("ISO A1 Hoch"));

        let pdf_bytes = export_drawing_pdf(&drw);
        let pdf_str = String::from_utf8_lossy(&pdf_bytes);
        assert!(pdf_str.contains("Blatt 1 / 2"));
        assert!(pdf_str.contains("ISO A1 Hoch"));

        let dxf = export_drawing_dxf(&drw);
        assert!(dxf.contains("Blatt 1 / 2"));
        assert!(dxf.contains("ISO A1 Hoch"));

        // Legacy v4 JSON without new fields deserializes cleanly via #[serde(default)]
        let legacy_json = r#"{"title":"Legacy","part_number":"HB-1","sheet_size":"A4Landscape"}"#;
        let parsed = DrawingDocument::from_json_str(legacy_json).expect("legacy json parse");
        assert_eq!(parsed.orientation, SheetOrientation::Landscape);
        assert_eq!(parsed.sheet_count(), 1);
        assert!(!parsed.show_hole_table);
    }

    #[test]
    fn v500_detail_view_renders_callout_and_magnified_clipped_edges_in_svg_pdf_dxf() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("flange solid");
        let mut cfg = DrawingDocument::for_part(&doc);
        cfg.detail_views.push(DetailViewSpec {
            label: "A".into(),
            source_view: "front".into(),
            center_u_mm: 0.0,
            center_v_mm: 9.0,
            radius_mm: 20.0,
            zoom_scale: 3.0,
        });

        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        let resolved = resolve_detail_views(&drw);
        assert_eq!(resolved.len(), 1);
        assert!(
            !resolved[0].visible_segs.is_empty(),
            "detail view must clip and magnify visible edges from source view"
        );
        assert_eq!(resolved[0].title_text, "EINZELHEIT A (M 3:1)");

        // SVG parity
        assert!(drw.svg.contains("EINZELHEIT A (M 3:1)"));
        assert!(drw.svg.contains("stroke-dasharray=\"2.4,1.2\""));

        // PDF parity (parentheses are escaped in PDF literal strings)
        let pdf_bytes = export_drawing_pdf(&drw);
        let pdf_str = String::from_utf8_lossy(&pdf_bytes);
        assert!(pdf_str.contains("EINZELHEIT A \\(M 3:1\\)"));
        assert!(pdf_str.contains("[4 2] 0 d"));

        // DXF parity
        let dxf = export_drawing_dxf(&drw);
        assert!(dxf.contains("0\nCIRCLE\n8\nDETAIL\n"));
        assert!(dxf.contains("EINZELHEIT A (M 3:1)"));
    }

    #[test]
    fn v500_auxiliary_view_projects_inclined_occt_hlr_in_svg_pdf_dxf() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("flange solid");
        let mut cfg = DrawingDocument::for_part(&doc);
        cfg.auxiliary_views.push(AuxiliaryViewSpec {
            label: "B".into(),
            direction: [1.0, 1.0, 1.0],
        });

        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        let aux_view = drw
            .views
            .iter()
            .find(|v| v.label == "HILFSANSICHT B")
            .expect("expected HILFSANSICHT B auxiliary view");
        assert!(
            !aux_view.hlr.visible.is_empty(),
            "OCCT HLR projection along [1,1,1] must produce visible edges"
        );

        assert!(drw.svg.contains("HILFSANSICHT B"));

        let pdf_bytes = export_drawing_pdf(&drw);
        let pdf_str = String::from_utf8_lossy(&pdf_bytes);
        assert!(pdf_str.contains("HILFSANSICHT B"));

        let dxf = export_drawing_dxf(&drw);
        assert!(dxf.contains("HILFSANSICHT B"));
    }

    #[test]
    fn v500_hole_table_extracts_holes_and_threads_and_renders_bohrungstabelle_in_svg_pdf_dxf() {
        // 80x20x60 plate on Top plane (Y in [0..20]) with two bores:
        // - M8 threaded core bore (Ø6.8 mm, 15 mm blind depth) at (-20, 10)
        // - Ø10.0 mm plain through bore (20 mm full depth) at (+20, -10)
        let blk = BrepSolid::make_box([80.0, 20.0, 60.0], [-40.0, 0.0, -30.0]).expect("plate");
        let bore_m8 = BrepSolid::extrude_circle(PlaneFrame::top(), [-20.0, 10.0], 3.4, 30.0, true)
            .expect("M8 core bore");
        let bore_plain =
            BrepSolid::extrude_circle(PlaneFrame::top(), [20.0, -10.0], 5.0, 50.0, true)
                .expect("Ø10 bore");
        let solid = blk
            .cut(&bore_m8)
            .expect("cut M8")
            .cut(&bore_plain)
            .expect("cut plain");
        let mp = solid.mass_properties();
        let mesh = solid.tessellate(0.25, 0.25);

        let doc = PartDocument::empty("HoleTablePlate");
        let mut cfg = DrawingDocument::for_part(&doc);
        cfg.show_hole_table = true;

        let drw = generate_drawing(&doc, &solid, &mesh, &mp, 450.0, &cfg);
        assert!(
            drw.hole_table.len() >= 2,
            "expected at least 2 extracted holes, got: {:?}",
            drw.hole_table
        );
        assert_eq!(drw.hole_table[0].tag, "A1");
        assert_eq!(drw.hole_table[1].tag, "A2");
        assert!(
            drw.hole_table
                .iter()
                .any(|h| h.thread_label.as_deref() == Some("M8")),
            "expected M8 thread label in hole table: {:?}",
            drw.hole_table
        );
        assert!(
            drw.hole_table
                .iter()
                .any(|h| (h.diameter_mm - 10.0).abs() < 0.2 && (h.depth_mm - 20.0).abs() < 0.5),
            "expected Ø10x20 plain bore in hole table: {:?}",
            drw.hole_table
        );

        // SVG parity
        assert!(drw.svg.contains("BOHRUNGSTABELLE"));
        assert!(drw.svg.contains("Pos | X | Y | Ø / Gewinde | Tiefe"));
        assert!(drw.svg.contains(">A1<") || drw.svg.contains("A1 |"));
        assert!(drw.svg.contains("A2 |"));

        // PDF parity
        let pdf_bytes = export_drawing_pdf(&drw);
        let pdf_str = String::from_utf8_lossy(&pdf_bytes);
        assert!(pdf_str.contains("BOHRUNGSTABELLE"));
        assert!(pdf_str.contains("Pos | X | Y | D / Gewinde | Tiefe"));
        assert!(pdf_str.contains("A1 |"));
        assert!(pdf_str.contains("A2 |"));

        // DXF parity
        let dxf = export_drawing_dxf(&drw);
        assert!(dxf.contains("\n8\nHOLE_TABLE\n"));
        assert!(dxf.contains("BOHRUNGSTABELLE"));
        assert!(dxf.contains("Pos | X | Y | %%c / Gewinde | Tiefe"));
        assert!(dxf.contains("A1 |"));
        assert!(dxf.contains("A2 |"));
    }

    #[test]
    fn v500_all_12_iso_gdt_symbols_format_and_render_across_svg_pdf_dxf() {
        assert_eq!(GdtSymbol::ALL.len(), 12);
        let mut seen_codes = std::collections::HashSet::new();
        for sym in GdtSymbol::ALL {
            let code = sym.ascii_code();
            assert!(
                code.is_ascii() && !code.is_empty(),
                "ascii_code must be strictly non-empty ASCII: {sym:?} -> {code}"
            );
            assert!(
                seen_codes.insert(code),
                "duplicate ascii_code {code} for {sym:?}"
            );
            assert!(!sym.label_de().is_empty());
            assert!(!sym.unicode_sym().is_empty());
        }

        // Verify the 6 newly added ISO 1101 symbols explicitly
        assert_eq!(GdtSymbol::Straightness.label_de(), "Geradheit");
        assert_eq!(GdtSymbol::Straightness.ascii_code(), "STR");
        assert_eq!(GdtSymbol::Circularity.label_de(), "Rundheit");
        assert_eq!(GdtSymbol::Circularity.ascii_code(), "CIRC");
        assert_eq!(GdtSymbol::Cylindricity.label_de(), "Zylinderform");
        assert_eq!(GdtSymbol::Cylindricity.ascii_code(), "CYL");
        assert_eq!(GdtSymbol::Angularity.label_de(), "Neigung");
        assert_eq!(GdtSymbol::Angularity.ascii_code(), "ANG");
        assert_eq!(GdtSymbol::ProfileLine.label_de(), "Linienprofil");
        assert_eq!(GdtSymbol::ProfileLine.ascii_code(), "PROFL");
        assert_eq!(GdtSymbol::ProfileSurface.label_de(), "Flaechenprofil");
        assert_eq!(GdtSymbol::ProfileSurface.ascii_code(), "PROFS");

        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("flange solid");
        let mut cfg = DrawingDocument::for_part(&doc);
        for (i, sym) in GdtSymbol::ALL.iter().enumerate() {
            cfg.gdt_callouts.push(GdtCallout {
                symbol: *sym,
                tolerance_mm: 0.01 * ((i + 1) as f64),
                datum: "A".into(),
                note: format!("ISO-{}", sym.ascii_code()),
            });
        }

        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        let pdf_bytes = export_drawing_pdf(&drw);
        let pdf_str = String::from_utf8_lossy(&pdf_bytes);
        let dxf = export_drawing_dxf(&drw);

        for sym in GdtSymbol::ALL {
            assert!(
                drw.svg.contains(sym.unicode_sym()) && drw.svg.contains(sym.label_de()),
                "SVG missing GD&T symbol {sym:?}"
            );
            assert!(
                pdf_str.contains(&format!("[{} |", sym.ascii_code())),
                "PDF missing GD&T ASCII code for {sym:?}"
            );
            assert!(
                dxf.contains(&format!("[{} |", sym.ascii_code())),
                "DXF missing GD&T ASCII code for {sym:?}"
            );
        }
    }

    #[test]
    fn phase1_multipage_pdf_emits_true_multiple_page_objects() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("flange solid");
        let mut cfg = DrawingDocument::for_part(&doc);
        cfg.sheets = vec![
            DrawingSheetSpec {
                sheet_number: 1,
                title: "Hauptansichten".into(),
                size: SheetSize::A3Landscape,
                orientation: SheetOrientation::Landscape,
                scale: 1.0,
            },
            DrawingSheetSpec {
                sheet_number: 2,
                title: "Bohrungstabelle und Stueckliste".into(),
                size: SheetSize::A4Landscape,
                orientation: SheetOrientation::Portrait,
                scale: 0.5,
            },
        ];
        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        let pdf_bytes = export_drawing_pdf(&drw);
        let pdf_str = String::from_utf8_lossy(&pdf_bytes);
        assert!(pdf_str.contains("/Count 2"), "PDF must have /Count 2");
        assert_eq!(
            pdf_str.matches("/Type /Page ").count(),
            2,
            "PDF must contain exactly 2 /Type /Page objects"
        );
        assert!(pdf_str.contains("Blatt 2 / 2"));
    }

    #[test]
    fn phase3_iso286_dimensions_balloons_hatch_and_step_ap242_pmi() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("flange solid");
        let mut cfg = DrawingDocument::for_part(&doc);
        cfg.manual_dimensions.push(ManualDimension {
            id: 1,
            kind: ManualDimensionKind::Diameter,
            x1_mm: 50.0,
            y1_mm: 80.0,
            x2_mm: 90.0,
            y2_mm: 80.0,
            text_x_mm: 70.0,
            text_y_mm: 76.0,
            value_text: "30".into(),
            tolerance_fit: "H7".into(),
            tnp_face_key: None,
            associative: None,
            orphaned: false,
        });
        cfg.balloons.push(BalloonCallout {
            item_no: 1,
            target_x_mm: 70.0,
            target_y_mm: 90.0,
            balloon_x_mm: 105.0,
            balloon_y_mm: 65.0,
        });
        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        // ISO 286 H7 on Ø30 must auto-expand to +0.021/+0.000 in SVG, PDF & DXF!
        assert!(drw.svg.contains("+0.021/+0.000"));
        assert!(drw.svg.contains(r#"r="4.2""#)); // Balloon circle
        let pdf = String::from_utf8_lossy(&export_drawing_pdf(&drw)).into_owned();
        assert!(pdf.contains("+0.021/+0.000"));
        let dxf = export_drawing_dxf(&drw);
        assert!(dxf.contains("BALLOONS") && dxf.contains("+0.021/+0.000"));

        // ISO 128 material hatching styles
        assert!(Iso128HatchStyle::for_material_name("POM Kunststoff").cross_hatch);
        assert!(Iso128HatchStyle::for_material_name("Messing CuZn39Pb3").double_line);

        // STEP AP242 PMI export embeds GD&T & ISO 286 dimensions + AP242 schema + .pmi.json sidecar
        let pmi_path = std::env::temp_dir().join("hainbuch_phase3_pmi_test.step");
        export_step_ap242_with_pmi(solid, &drw, &pmi_path).expect("export AP242 PMI");
        let step_txt = std::fs::read_to_string(&pmi_path).expect("read step");
        assert!(
            step_txt.contains("AP242") || step_txt.contains("MANAGED_MODEL_BASED_3D_ENGINEERING")
        );
        assert!(step_txt.contains("HAINBUCH_CAD_STEP_AP242_PMI_BEGIN"));
        assert!(step_txt.contains("+0.021/+0.000"));
        let sidecar_path = pmi_path.with_extension("pmi.json");
        assert!(
            sidecar_path.exists(),
            "AP242 PMI JSON sidecar must be created"
        );
        let sidecar_txt = std::fs::read_to_string(&sidecar_path).expect("read pmi.json");
        assert!(sidecar_txt.contains("\"AP242DIS\"") && sidecar_txt.contains("+0.021/+0.000"));
        let _ = std::fs::remove_file(&pmi_path);
        let _ = std::fs::remove_file(&sidecar_path);
    }

    #[test]
    fn offset_section_and_broken_view_render_across_svg_pdf_and_dxf() {
        use crate::{BasePlane, FeatureKind, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        let mut doc = PartDocument::empty("LongSteppedShaft");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 240.0, 24.0, false);
        let sid = doc.push_feature(
            "ShaftSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Front, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "ShaftExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 24.0,
                symmetric: true,
                reverse: false,
            },
        );
        let out = doc.rebuild(0.3);
        let solid = out.solid.as_ref().expect("valid shaft");

        let mut cfg = DrawingDocument::default();
        cfg.offset_sections.push(OffsetSectionSpec {
            label: "B".into(),
            step_offsets_mm: vec![-5.0, 5.0],
            axis: "Z".into(),
        });
        cfg.broken_views.push(BrokenViewSpec {
            view_name: "front".into(),
            axis: "X".into(),
            break_start_mm: -40.0,
            break_end_mm: 40.0,
            visual_gap_mm: 8.0,
        });
        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );

        // Verify Offset Section view generated
        let osec = drw
            .views
            .iter()
            .find(|v| v.name == "offset_section_b")
            .expect("offset_section_b view must exist");
        assert_eq!(osec.label, "STUFENSCHNITT B-B");
        assert!(!osec.hlr.visible.is_empty());

        // Verify Broken View shortened front view span from 240 mm to ~(240 - 80 + 8) = 168 mm
        let front = drw.views.iter().find(|v| v.name == "front").unwrap();
        assert!(front.label.contains("BRUCHANSICHT"));
        let compressed_span = front.hlr.max_x - front.hlr.min_x;
        assert!(
            compressed_span < 185.0 && compressed_span > 150.0,
            "Expected broken view span ~168 mm, got {compressed_span:.1} mm"
        );

        // Verify SVG, PDF, and DXF all include both labels
        assert!(drw.svg.contains("STUFENSCHNITT B-B") && drw.svg.contains("BRUCHANSICHT"));
        let pdf = String::from_utf8_lossy(&export_drawing_pdf(&drw)).into_owned();
        assert!(pdf.contains("STUFENSCHNITT B-B") && pdf.contains("BRUCHANSICHT"));
        let dxf = export_drawing_dxf(&drw);
        assert!(dxf.contains("STUFENSCHNITT B-B") && dxf.contains("BRUCHANSICHT"));
    }
}
