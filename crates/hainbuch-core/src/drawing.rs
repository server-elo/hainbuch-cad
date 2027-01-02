use crate::assembly::{AssemblyBuildOutput, BomItem};
use crate::eval::collect_resolved_explicit_threads_and_knurls_with_tnp;
use crate::threads::{
    cylinder_face_axial_interval, lookup_thread_spec, recognize_threads_from_mesh, DetectedKnurl,
    DetectedThread,
};
use crate::{CoreError, PartDocument};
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

fn default_hole_view_name() -> String {
    "top".to_string()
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
    #[serde(default = "default_hole_view_name")]
    pub view_name: String,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum GdtSymbol {
    #[default]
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

#[inline]
fn safe_clamp(val: f64, lo: f64, hi: f64) -> f64 {
    let lo_f = if lo.is_finite() { lo } else { 0.0 };
    let hi_f = if hi.is_finite() { hi } else { lo_f };
    let mid = 0.5 * (lo_f + hi_f);
    if !val.is_finite() {
        return mid;
    }
    if lo_f <= hi_f {
        val.clamp(lo_f, hi_f)
    } else {
        mid
    }
}

fn ensure_not_symlink(p: &std::path::Path) -> Result<(), String> {
    if let Ok(meta) = std::fs::symlink_metadata(p) {
        if meta.file_type().is_symlink() {
            return Err(format!(
                "Sicherheitsfehler: Pfad '{}' ist ein Symlink",
                p.display()
            ));
        }
    }
    Ok(())
}

/// Provenance describing how a STEP AP242 semantic PMI entity was bound to a B-Rep face.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StepPmiBindingSource {
    /// Bound deterministically via a persistent [`crate::tnp::TnpFaceKey`] (`ExactOne`).
    ExplicitTnp,
    /// Bound via an explicit 1-based B-Rep `target_face_id` verified against a stored geometric
    /// [`crate::FaceSignature`] (surface type, normal, centroid, area, radius).
    VerifiedFaceSignature,
    /// Bound in non-strict compat mode via a bare numeric `target_face_id` / `F#<id>` without
    /// TNP key or geometric signature (rejected in `strict_bindings = true` mode).
    ExplicitFaceId,
    /// Bound in legacy non-strict mode via deterministic geometric/semantic feature matching (never round-robin).
    SemanticMatch,
    /// Could not be safely bound to a compatible B-Rep face — omitted from OCCT XCAF semantic PMI entities.
    Unbound,
}

/// Per-entity B-Rep binding provenance record emitted during STEP AP242 semantic PMI export.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StepPmiBindingEntry {
    pub entity_kind: String,
    pub label: String,
    pub face_id: Option<u32>,
    pub surface_kind: Option<hainbuch_kernel::SurfaceKind>,
    pub binding_source: StepPmiBindingSource,
    pub reason: String,
}

/// Semantic fidelity gate policy for ISO 10303-242 STEP + PMI export.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum StepAp242ExportFidelityPolicy {
    /// Release-grade fail-closed policy: evaluates full semantic PMI fidelity BEFORE creating or
    /// writing any byte to disk and returns `Err(...)` whenever ANY datum, GD&T callout, modifier,
    /// dimensional tolerance, product-wide specification, or separated supplemental geometry
    /// cannot be faithfully represented in native OCCT XCAF STEP AP242.
    #[default]
    StrictLossless,
    /// Conscious opt-in exploratory export: permits writing a partial/degraded STEP AP242 file
    /// while attaching a prominent, quantified [`StepAp242SemanticLossReport`] listing every
    /// omitted or degraded specification (never presenting simplified tolerances as lossless).
    ExploratoryAllowLoss,
}

/// Category of semantic PMI or supplemental-geometry loss detected prior to STEP AP242 export.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum StepAp242SemanticLossCategory {
    UnboundDatum,
    UnboundGdt,
    UnexportedDimension,
    UnsupportedModifier,
    ProductWideWithoutExplicitFaces,
    CompositeFeatureControlFrame,
    IncompleteHydrationReport,
    SupplementalGeometryOmitted,
    PartialMultiFaceBinding,
    AmbiguousTargetFace,
}

/// Itemized semantic-loss entry reported by [`StepAp242SemanticLossReport`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct StepAp242SemanticLossItem {
    pub category: StepAp242SemanticLossCategory,
    pub label: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub step_entity_id: Option<u64>,
    pub detail: String,
}

/// Quantified pre-export semantic fidelity audit returned by
/// [`export_document_step_ap242_with_fidelity`] and [`export_step_ap242_with_pmi_verified`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct StepAp242SemanticLossReport {
    pub policy: StepAp242ExportFidelityPolicy,
    /// `true` ONLY when zero semantic PMI omissions, unsupported modifiers, unbound targets,
    /// unexported dimensions, incomplete hydration flags, or omitted supplemental surfaces exist.
    pub is_lossless: bool,
    pub exported_datum_count: usize,
    pub exported_gdt_count: usize,
    pub exported_gdt_modifier_count: usize,
    pub exported_dimension_count: usize,
    pub unbound_datum_count: usize,
    pub unbound_gdt_count: usize,
    pub omitted_dimension_count: usize,
    pub degraded_or_unsupported_modifier_count: usize,
    pub omitted_product_wide_callout_count: usize,
    pub omitted_composite_fcf_count: usize,
    pub hydration_incomplete: bool,
    #[serde(default)]
    pub supplemental_geometry_omitted: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub loss_items: Vec<StepAp242SemanticLossItem>,
    pub summary: String,
}

/// Verification report returned by [`export_step_ap242_with_pmi_verified`] and
/// [`export_document_step_ap242_with_fidelity`].
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct StepPmiExportReport {
    pub bound_datum_count: usize,
    pub bound_gdt_count: usize,
    #[serde(default)]
    pub bound_gdt_modifier_count: usize,
    #[serde(default)]
    pub bound_dimension_count: usize,
    pub unbound_count: usize,
    pub bindings: Vec<StepPmiBindingEntry>,
    pub warnings: Vec<String>,
    #[serde(default)]
    pub semantic_loss_report: StepAp242SemanticLossReport,
}

fn parse_explicit_pmi_face_id(note: &str) -> Option<u32> {
    let idx = note.find("F#")?;
    let digits: String = note[idx + 2..]
        .chars()
        .take_while(|c| c.is_ascii_digit())
        .collect();
    if digits.is_empty() {
        None
    } else {
        digits.parse::<u32>().ok().filter(|&id| id > 0)
    }
}

fn parse_pmi_note_diameter_mm(note: &str) -> Option<f64> {
    for pat in ["Ø", "ø", "DIA", "dia", "D="] {
        if let Some(pos) = note.find(pat) {
            let rest = note[pos + pat.len()..].trim_start();
            let num: String = rest
                .chars()
                .take_while(|c| c.is_ascii_digit() || *c == '.' || *c == ',')
                .map(|c| if c == ',' { '.' } else { c })
                .collect();
            if let Ok(v) = num.parse::<f64>() {
                if v.is_finite() && v > 0.0 {
                    return Some(v);
                }
            }
        }
    }
    None
}

fn gdt_surface_compatible(sym: GdtSymbol, face: &hainbuch_kernel::FaceInfo) -> bool {
    match sym {
        GdtSymbol::Flatness => face.is_planar,
        GdtSymbol::Circularity
        | GdtSymbol::Cylindricity
        | GdtSymbol::Concentricity
        | GdtSymbol::Runout => !face.is_planar,
        GdtSymbol::Straightness
        | GdtSymbol::Parallelism
        | GdtSymbol::Perpendicularity
        | GdtSymbol::Angularity
        | GdtSymbol::Position
        | GdtSymbol::ProfileLine
        | GdtSymbol::ProfileSurface => true,
    }
}

fn gdt_symbol_to_pmi_kind(sym: GdtSymbol) -> hainbuch_kernel::PmiGdtKind {
    match sym {
        GdtSymbol::Flatness => hainbuch_kernel::PmiGdtKind::Flatness,
        GdtSymbol::Straightness => hainbuch_kernel::PmiGdtKind::Straightness,
        GdtSymbol::Circularity => hainbuch_kernel::PmiGdtKind::Circularity,
        GdtSymbol::Cylindricity => hainbuch_kernel::PmiGdtKind::Cylindricity,
        GdtSymbol::ProfileLine => hainbuch_kernel::PmiGdtKind::ProfileOfLine,
        GdtSymbol::ProfileSurface => hainbuch_kernel::PmiGdtKind::ProfileOfSurface,
        GdtSymbol::Parallelism => hainbuch_kernel::PmiGdtKind::Parallelism,
        GdtSymbol::Perpendicularity => hainbuch_kernel::PmiGdtKind::Perpendicularity,
        GdtSymbol::Angularity => hainbuch_kernel::PmiGdtKind::Angularity,
        GdtSymbol::Position => hainbuch_kernel::PmiGdtKind::Position,
        GdtSymbol::Concentricity => hainbuch_kernel::PmiGdtKind::Concentricity,
        GdtSymbol::Runout => hainbuch_kernel::PmiGdtKind::CircularRunout,
    }
}

/// Exports a STEP AP242 file with **native OCCT XCAF `XCAFDoc_DimTolTool` ISO 10303-242
/// semantic PMI entities** (`GEOMETRIC_TOLERANCE` + verified modifiers, `DATUM`, and
/// `DIMENSIONAL_SIZE` / `DIMENSIONAL_LOCATION` / `ANGULAR_*`) evaluated through a fail-closed
/// pre-write semantic fidelity gate against `doc`.
///
/// - [`StepAp242ExportFidelityPolicy::StrictLossless`]: evaluates FULL semantic fidelity BEFORE
///   creating or writing any byte to disk; aborts with itemized `Err(...)` whenever ANY unbound
///   datum/GD&T, unexported dimension, unsupported modifier (e.g. `(P)`, `DefinedAreaUnit`,
///   composite FCF), product-wide faceless callout (e.g. `T19`), incomplete hydration report, or
///   omitted supplemental surface (`Fill.1`) is present.
/// - [`StepAp242ExportFidelityPolicy::ExploratoryAllowLoss`]: requires explicit conscious opt-in,
///   exports all natively representable entities (including `D1` and verified `(M)`/`(L)`/`<ST>`/
///   `(F)`/`(T)` modifiers), and attaches a prominent, quantified [`StepAp242SemanticLossReport`].
pub fn export_document_step_ap242_with_fidelity(
    doc: &crate::PartDocument,
    solid: &BrepSolid,
    drw: &DrawingOutput,
    path: &std::path::Path,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
    strict_bindings: bool,
    fidelity_policy: StepAp242ExportFidelityPolicy,
) -> Result<StepPmiExportReport, String> {
    export_step_ap242_internal(
        Some(doc),
        solid,
        drw,
        path,
        tnp_registry,
        strict_bindings,
        fidelity_policy,
    )
}

/// Evaluates [`StepAp242SemanticLossReport`] for `doc` + `drw` without writing any file to disk
/// (used by Desktop UI / Agent diagnostics to inspect release-grade exportability upfront).
pub fn evaluate_document_step_ap242_fidelity(
    doc: &crate::PartDocument,
    solid: &BrepSolid,
    drw: &DrawingOutput,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
    strict_bindings: bool,
    fidelity_policy: StepAp242ExportFidelityPolicy,
) -> StepAp242SemanticLossReport {
    let prepared = prepare_step_ap242_pmi_payload(
        Some(doc),
        solid,
        drw,
        tnp_registry,
        strict_bindings,
        fidelity_policy,
    );
    prepared.report.semantic_loss_report
}

/// Exports a STEP AP242 file with **native OCCT XCAF `XCAFDoc_DimTolTool` ISO 10303-242
/// semantic PMI entities** (`GEOMETRIC_TOLERANCE`, `DATUM`) bound deterministically to verified
/// B-Rep faces — never using arbitrary round-robin indices or incompatible surface fallbacks.
///
/// When `strict_bindings` is `true`, EVERY Datum and GD&T callout MUST carry a valid explicit
/// `tnp_face_key` (resolved uniquely via `tnp_registry`) or compatible `target_face_id`; any
/// unbound or surface-incompatible entry aborts export with an explicit error.
/// When `strict_bindings` is `false`, callouts without explicit bindings use deterministic
/// geometric/semantic matching and any unresolvable callout is honestly marked `Unbound` and
/// omitted from XCAF semantic entities rather than attached to a wrong face.
pub fn export_step_ap242_with_pmi_verified(
    solid: &BrepSolid,
    drw: &DrawingOutput,
    path: &std::path::Path,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
    strict_bindings: bool,
) -> Result<StepPmiExportReport, String> {
    let policy = if strict_bindings {
        StepAp242ExportFidelityPolicy::StrictLossless
    } else {
        StepAp242ExportFidelityPolicy::ExploratoryAllowLoss
    };
    export_step_ap242_internal(
        None,
        solid,
        drw,
        path,
        tnp_registry,
        strict_bindings,
        policy,
    )
}

struct PreparedStepAp242Payload {
    report: StepPmiExportReport,
    pmi_datums: Vec<hainbuch_kernel::PmiDatumSpec>,
    pmi_gdts: Vec<hainbuch_kernel::PmiGdtSpec>,
    pmi_dims: Vec<hainbuch_kernel::PmiDimensionSpec>,
}

fn parse_step_entity_id_from_note(note: &str) -> Option<u64> {
    let idx = note.find("STEP #")?;
    let rest = &note[idx + 6..];
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    if digits.is_empty() {
        None
    } else {
        digits.parse::<u64>().ok()
    }
}

fn prepare_step_ap242_pmi_payload(
    doc_opt: Option<&crate::PartDocument>,
    solid: &BrepSolid,
    drw: &DrawingOutput,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
    strict_bindings: bool,
    fidelity_policy: StepAp242ExportFidelityPolicy,
) -> PreparedStepAp242Payload {
    let mesh = solid.tessellate(0.4, 0.35);
    let char_len_mm = crate::naming::mesh_bbox_diagonal_f64(&mesh)
        .map(|d| d.max(1.0))
        .unwrap_or(100.0);
    let face_by_id = |fid: u32| -> Option<&hainbuch_kernel::FaceInfo> {
        mesh.faces.iter().find(|f| f.id == fid)
    };
    let largest_planar = || -> Option<&hainbuch_kernel::FaceInfo> {
        mesh.faces
            .iter()
            .filter(|f| f.is_planar)
            .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2))
    };

    let mut report = StepPmiExportReport::default();
    let mut loss = StepAp242SemanticLossReport {
        policy: fidelity_policy,
        ..StepAp242SemanticLossReport::default()
    };
    let mut seen_datums: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    let mut bound_datum_normals: Vec<[f32; 3]> = Vec::new();
    let mut bound_datum_letters: std::collections::BTreeSet<String> =
        std::collections::BTreeSet::new();
    let mut pmi_datums: Vec<hainbuch_kernel::PmiDatumSpec> = Vec::new();
    let mut partial_datum_entity_ids: std::collections::BTreeSet<u64> =
        std::collections::BTreeSet::new();
    let mut partial_gdt_entity_ids: std::collections::BTreeSet<u64> =
        std::collections::BTreeSet::new();
    let mut omitted_dim_entity_ids: std::collections::BTreeSet<u64> =
        std::collections::BTreeSet::new();
    let mut partial_dim_entity_ids: std::collections::BTreeSet<u64> =
        std::collections::BTreeSet::new();

    let resolve_scope_face = |tnp_key: Option<&crate::tnp::TnpFaceKey>,
                              fid_opt: Option<u32>,
                              sig_opt: Option<&crate::FaceSignature>|
     -> Option<(u32, StepPmiBindingSource)> {
        if let Some(tk) = tnp_key {
            if let Some(reg) = tnp_registry {
                if let crate::tnp::TnpResolutionOutcome::Resolved(hits) =
                    reg.resolve_face_with_policy(tk, crate::tnp::TnpResolutionPolicy::ExactOne)
                {
                    if hits.len() == 1 && face_by_id(hits[0]).is_some() {
                        return Some((hits[0], StepPmiBindingSource::ExplicitTnp));
                    }
                }
            }
        }
        if let Some(fid) = fid_opt {
            if let Some(f) = face_by_id(fid) {
                if let Some(sig) = sig_opt {
                    if sig.matches_live_face(f, char_len_mm) {
                        return Some((fid, StepPmiBindingSource::VerifiedFaceSignature));
                    }
                } else if !strict_bindings {
                    return Some((fid, StepPmiBindingSource::ExplicitFaceId));
                }
            }
        }
        None
    };

    // 1. Resolve explicit Datum tags strictly without round-robin index guessing
    for dt in &drw.config.datum_tags {
        let letter = dt.letter.trim().to_uppercase();
        if letter.is_empty() || !seen_datums.insert(letter.clone()) {
            continue;
        }
        let mut resolved: Option<(u32, StepPmiBindingSource, String)> = None;
        if let Some(ref tk) = dt.tnp_face_key {
            if let Some(reg) = tnp_registry {
                match reg.resolve_face_with_policy(tk, crate::tnp::TnpResolutionPolicy::ExactOne) {
                    crate::tnp::TnpResolutionOutcome::Resolved(hits) if hits.len() == 1 => {
                        if face_by_id(hits[0]).is_some() {
                            resolved = Some((
                                hits[0],
                                StepPmiBindingSource::ExplicitTnp,
                                "TNP ExactOne-Zuordnung".into(),
                            ));
                        }
                    }
                    other => {
                        report.warnings.push(format!(
                            "Datum '{letter}': TNP-Referenz nicht eindeutig auflösbar ({other:?}) — kein Fallback auf beliebige Fläche."
                        ));
                    }
                }
            } else {
                report.warnings.push(format!(
                    "Datum '{letter}': TNP-Referenz angegeben, aber kein TnpRegistry übergeben."
                ));
            }
        } else if let Some(fid) = dt.target_face_id {
            if let Some(f) = face_by_id(fid) {
                if let Some(ref sig) = dt.target_face_signature {
                    if sig.matches_live_face(f, char_len_mm) {
                        resolved = Some((
                            fid,
                            StepPmiBindingSource::VerifiedFaceSignature,
                            format!("Signaturverifizierte Flächen-ID F#{fid}"),
                        ));
                    } else {
                        report.warnings.push(format!(
                            "Datum '{letter}': veraltete Flächen-ID F#{fid} passt nicht mehr zur gespeicherten Geometriesignatur — abgelehnt."
                        ));
                    }
                } else if strict_bindings {
                    report.warnings.push(format!(
                        "Datum '{letter}': nackte numerische Flächen-ID F#{fid} ohne TNP-Schlüssel oder Geometriesignatur im strikten Modus abgelehnt (kann nach Modelländerungen veralten)."
                    ));
                } else {
                    report.warnings.push(format!(
                        "Datum '{letter}': ungesicherte numerische Flächen-ID F#{fid} ohne TNP/Signatur verwendet (empfohlen: TNP-Bindung)."
                    ));
                    resolved = Some((
                        fid,
                        StepPmiBindingSource::ExplicitFaceId,
                        format!("Explizite Flächen-ID F#{fid} (ohne TNP/Signatur)"),
                    ));
                }
            } else {
                report.warnings.push(format!(
                    "Datum '{letter}': ungültige Flächen-ID F#{fid} (außerhalb 1..={}).",
                    mesh.faces.len()
                ));
            }
        } else if !strict_bindings {
            // Deterministic orthogonal geometric datum matching ONLY (never idx % len round-robin):
            if letter == "A" {
                if let Some(f) = largest_planar() {
                    resolved = Some((
                        f.id,
                        StepPmiBindingSource::SemanticMatch,
                        "Primärbezug A → größte ebene Fläche".into(),
                    ));
                }
            } else if !bound_datum_normals.is_empty() {
                // Secondary/tertiary datum must be genuinely orthogonal to already-bound planar datums
                let orth = mesh
                    .faces
                    .iter()
                    .filter(|f| {
                        f.is_planar
                            && bound_datum_normals.iter().all(|bn| {
                                let dot =
                                    f.normal[0] * bn[0] + f.normal[1] * bn[1] + f.normal[2] * bn[2];
                                dot.abs() < 0.08
                            })
                    })
                    .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2));
                if let Some(f) = orth {
                    resolved = Some((
                        f.id,
                        StepPmiBindingSource::SemanticMatch,
                        format!("Bezug {letter} → größte orthogonale Bezugsebene"),
                    ));
                }
            }
        }

        if let Some((fid, f, src, reason)) =
            resolved.and_then(|(fid, src, reason)| face_by_id(fid).map(|f| (fid, f, src, reason)))
        {
            if f.is_planar {
                bound_datum_normals.push(f.normal);
            }
            bound_datum_letters.insert(letter.clone());
            let mut datum_member_fids: Vec<u32> = vec![fid];
            if let Some(scope) = doc_opt.and_then(|doc| {
                doc.pmi_datum_scopes
                    .iter()
                    .find(|s| s.letter.trim().eq_ignore_ascii_case(&letter))
            }) {
                let mut resolved_members = 0usize;
                for fb in &scope.member_faces {
                    if let Some((mfid, _)) = resolve_scope_face(
                        fb.tnp_face_key.as_ref(),
                        fb.target_face_id,
                        fb.target_face_signature.as_ref(),
                    ) {
                        resolved_members += 1;
                        if !datum_member_fids.contains(&mfid) {
                            datum_member_fids.push(mfid);
                        }
                    }
                }
                if scope.expected_members > 0 && resolved_members < scope.expected_members {
                    partial_datum_entity_ids.insert(scope.datum_entity_id);
                    let detail = format!(
                        "Datum '{letter}' (#{}) hat nur {resolved_members}/{} aufgeloeste Teilflaechen (unvollstaendiger Mehrfach-Bezug — im StrictLossless-Modus blockiert).",
                        scope.datum_entity_id, scope.expected_members
                    );
                    report.warnings.push(detail.clone());
                    loss.loss_items.push(StepAp242SemanticLossItem {
                        category: StepAp242SemanticLossCategory::PartialMultiFaceBinding,
                        label: format!("Datum {letter}"),
                        step_entity_id: Some(scope.datum_entity_id),
                        detail,
                    });
                }
            }
            for mfid in datum_member_fids {
                pmi_datums.push(hainbuch_kernel::PmiDatumSpec {
                    letter: letter.clone(),
                    face_id: mfid,
                });
            }
            report.bindings.push(StepPmiBindingEntry {
                entity_kind: "DATUM".into(),
                label: letter,
                face_id: Some(fid),
                surface_kind: Some(f.surface_type),
                binding_source: src,
                reason,
            });
        } else {
            let msg = format!(
                "Datum '{letter}' ohne gültige B-Rep-Flächenbindung (Unbound — nicht in XCAF STEP-PMI exportiert)"
            );
            report.warnings.push(msg.clone());
            loss.unbound_datum_count += 1;
            loss.loss_items.push(StepAp242SemanticLossItem {
                category: StepAp242SemanticLossCategory::UnboundDatum,
                label: format!("Datum {letter}"),
                step_entity_id: None,
                detail: msg.clone(),
            });
            report.bindings.push(StepPmiBindingEntry {
                entity_kind: "DATUM".into(),
                label: letter,
                face_id: None,
                surface_kind: None,
                binding_source: StepPmiBindingSource::Unbound,
                reason: msg,
            });
        }
    }

    // 2. Resolve GD&T callouts with strict surface-type, datum-reference & verified-modifier checks
    let mut pmi_gdts: Vec<hainbuch_kernel::PmiGdtSpec> = Vec::new();
    let mut exported_gdt_modifier_count = 0usize;
    for (g_idx, g) in drw.config.gdt_callouts.iter().enumerate() {
        if !g.tolerance_mm.is_finite() || g.tolerance_mm <= 0.0 {
            continue;
        }
        let label = format!("{} {:.4} mm", g.symbol.ascii_code(), g.tolerance_mm);
        let mut resolved: Option<(u32, StepPmiBindingSource, String)> = None;
        let explicit_note_fid = parse_explicit_pmi_face_id(&g.note);

        if let Some(ref tk) = g.tnp_face_key {
            if let Some(reg) = tnp_registry {
                match reg.resolve_face_with_policy(tk, crate::tnp::TnpResolutionPolicy::ExactOne) {
                    crate::tnp::TnpResolutionOutcome::Resolved(hits) if hits.len() == 1 => {
                        if let Some(f) = face_by_id(hits[0]) {
                            if gdt_surface_compatible(g.symbol, f) {
                                resolved = Some((
                                    f.id,
                                    StepPmiBindingSource::ExplicitTnp,
                                    "TNP ExactOne-Zuordnung".into(),
                                ));
                            } else {
                                report.warnings.push(format!(
                                    "GD&T {label}: TNP-Fläche F#{} ({:?}) ist geometrisch inkompatibel mit {:?}.",
                                    f.id, f.surface_type, g.symbol
                                ));
                            }
                        }
                    }
                    other => {
                        report.warnings.push(format!(
                            "GD&T {label}: TNP-Referenz nicht eindeutig auflösbar ({other:?}) — kein Fallback."
                        ));
                    }
                }
            } else {
                report.warnings.push(format!(
                    "GD&T {label}: TNP-Referenz angegeben, aber kein TnpRegistry übergeben."
                ));
            }
        } else if let Some(fid) = g.target_face_id.or(explicit_note_fid) {
            if let Some(f) = face_by_id(fid) {
                if !gdt_surface_compatible(g.symbol, f) {
                    report.warnings.push(format!(
                        "GD&T {label}: explizite Fläche F#{fid} ({:?}) ist geometrisch inkompatibel mit {:?} — abgelehnt.",
                        f.surface_type, g.symbol
                    ));
                } else if let Some(ref sig) = g.target_face_signature {
                    if sig.matches_live_face(f, char_len_mm) {
                        resolved = Some((
                            f.id,
                            StepPmiBindingSource::VerifiedFaceSignature,
                            format!("Signaturverifizierte Flächen-ID F#{fid}"),
                        ));
                    } else {
                        report.warnings.push(format!(
                            "GD&T {label}: veraltete Flächen-ID F#{fid} passt nicht mehr zur gespeicherten Geometriesignatur — abgelehnt."
                        ));
                    }
                } else if strict_bindings {
                    report.warnings.push(format!(
                        "GD&T {label}: nackte numerische Flächen-ID F#{fid} ohne TNP-Schlüssel oder Geometriesignatur im strikten Modus abgelehnt (kann nach Modelländerungen veralten)."
                    ));
                } else {
                    report.warnings.push(format!(
                        "GD&T {label}: ungesicherte numerische Flächen-ID F#{fid} ohne TNP/Signatur verwendet (empfohlen: TNP-Bindung)."
                    ));
                    resolved = Some((
                        f.id,
                        StepPmiBindingSource::ExplicitFaceId,
                        format!("Explizite Flächen-ID F#{fid} (ohne TNP/Signatur)"),
                    ));
                }
            } else {
                report.warnings.push(format!(
                    "GD&T {label}: ungültige Flächen-ID F#{fid} (außerhalb 1..={}).",
                    mesh.faces.len()
                ));
            }
        } else if !strict_bindings {
            // Deterministic semantic matching (strict surface kind & internal/external filter, ZERO round-robin)
            let note_low = g.note.to_ascii_lowercase();
            let want_internal = note_low.contains("bohrung")
                || note_low.contains("loch")
                || note_low.contains("innen")
                || note_low.contains("bore")
                || note_low.contains("hole");
            let want_external = note_low.contains("zapfen")
                || note_low.contains("welle")
                || note_low.contains("aussen")
                || note_low.contains("außen")
                || note_low.contains("shaft")
                || note_low.contains("od");
            let want_planar = matches!(g.symbol, GdtSymbol::Flatness)
                || note_low.contains("stirn")
                || note_low.contains("auflage")
                || note_low.contains("boden")
                || note_low.contains("plan")
                || note_low.contains("flaeche")
                || note_low.contains("fläche");
            let want_cyl = matches!(
                g.symbol,
                GdtSymbol::Circularity
                    | GdtSymbol::Cylindricity
                    | GdtSymbol::Concentricity
                    | GdtSymbol::Runout
            ) || (matches!(g.symbol, GdtSymbol::Position)
                && (want_internal || want_external));
            let dia_hint = parse_pmi_note_diameter_mm(&g.note);

            let matched_face: Option<&hainbuch_kernel::FaceInfo> = if want_cyl {
                let mut cands: Vec<&hainbuch_kernel::FaceInfo> = mesh
                    .faces
                    .iter()
                    .filter(|f| {
                        f.is_cylindrical
                            && gdt_surface_compatible(g.symbol, f)
                            && (!want_internal || f.is_internal)
                            && (!want_external || !f.is_internal)
                    })
                    .collect();
                if let Some(d) = dia_hint {
                    cands.retain(|f| ((2.0 * f.radius_mm) - d).abs() <= 0.5);
                }
                cands
                    .into_iter()
                    .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2))
            } else if want_planar {
                mesh.faces
                    .iter()
                    .filter(|f| f.is_planar && gdt_surface_compatible(g.symbol, f))
                    .max_by(|a, b| a.area_mm2.total_cmp(&b.area_mm2))
            } else {
                None
            };

            if let Some(f) = matched_face {
                resolved = Some((
                    f.id,
                    StepPmiBindingSource::SemanticMatch,
                    format!(
                        "Semantische Merkmalszuordnung ({:?}, F#{})",
                        f.surface_type, f.id
                    ),
                ));
            }
        }

        // Verify any referenced Datum letters are actually bound (never fabricate arbitrary Datum faces!)
        let dref_raw = g.datum.trim().to_uppercase();
        let mut datum_refs_ok = true;
        if let Some((fid, _, _)) = resolved {
            if !dref_raw.is_empty() {
                let tokens: Vec<String> = dref_raw
                    .split(['-', '|', '/', ',', ' '])
                    .map(|s| s.trim().to_string())
                    .filter(|s| !s.is_empty())
                    .collect();
                for tok in &tokens {
                    if !bound_datum_letters.contains(tok) {
                        if !strict_bindings && tok == "A" {
                            if let Some(df) = largest_planar() {
                                bound_datum_letters.insert("A".into());
                                bound_datum_normals.push(df.normal);
                                pmi_datums.push(hainbuch_kernel::PmiDatumSpec {
                                    letter: "A".into(),
                                    face_id: df.id,
                                });
                                report.bindings.push(StepPmiBindingEntry {
                                    entity_kind: "DATUM".into(),
                                    label: "A".into(),
                                    face_id: Some(df.id),
                                    surface_kind: Some(df.surface_type),
                                    binding_source: StepPmiBindingSource::SemanticMatch,
                                    reason: "Impliziter Primärbezug A → größte ebene Fläche".into(),
                                });
                            } else {
                                datum_refs_ok = false;
                            }
                        } else {
                            datum_refs_ok = false;
                            report.warnings.push(format!(
                                "GD&T {label} (F#{fid}): referenzierter Bezug '{tok}' besitzt keine gültige B-Rep-Flächenbindung."
                            ));
                        }
                    }
                }
            }
        }

        if let Some((fid, f, src, reason)) = resolved
            .filter(|_| datum_refs_ok)
            .and_then(|(fid, src, reason)| face_by_id(fid).map(|f| (fid, f, src, reason)))
        {
            let mut mods: Vec<hainbuch_kernel::PmiGdtModifier> = Vec::new();
            let mut extra_face_ids: Vec<u32> = Vec::new();
            if let Some(doc) = doc_opt {
                let note_eid = parse_step_entity_id_from_note(&g.note);
                let mut seen_mods: std::collections::BTreeSet<hainbuch_kernel::PmiGdtModifier> =
                    std::collections::BTreeSet::new();
                for gm in &doc.pmi_gdt_modifiers {
                    let matched = if let (Some(neid), Some(geid)) = (note_eid, gm.step_entity_id) {
                        neid == geid
                    } else {
                        gm.gdt_index == g_idx && drw.config.gdt_callouts.len() == doc.pmi_gdt.len()
                    };
                    if matched && seen_mods.insert(gm.modifier) {
                        mods.push(gm.modifier);
                    }
                }
                if let Some(scope) = doc.pmi_gdt_scopes.iter().find(|gs| {
                    if let Some(neid) = note_eid {
                        gs.step_entity_id == neid
                    } else {
                        gs.gdt_index == g_idx && drw.config.gdt_callouts.len() == doc.pmi_gdt.len()
                    }
                }) {
                    let mut resolved_members = 0usize;
                    for fb in &scope.member_faces {
                        if let Some((mfid, _)) = resolve_scope_face(
                            fb.tnp_face_key.as_ref(),
                            fb.target_face_id,
                            fb.target_face_signature.as_ref(),
                        ) {
                            if face_by_id(mfid)
                                .is_some_and(|mf| gdt_surface_compatible(g.symbol, mf))
                            {
                                resolved_members += 1;
                                if mfid != fid && !extra_face_ids.contains(&mfid) {
                                    extra_face_ids.push(mfid);
                                }
                            }
                        }
                    }
                    if scope.expected_members > 0 && resolved_members < scope.expected_members {
                        partial_gdt_entity_ids.insert(scope.step_entity_id);
                        let detail = format!(
                            "GD&T {label} (#{}) hat nur {resolved_members}/{} aufgeloeste kompatible Teilflaechen (unvollstaendiges Mehrfach-Feature — im StrictLossless-Modus blockiert).",
                            scope.step_entity_id, scope.expected_members
                        );
                        report.warnings.push(detail.clone());
                        loss.loss_items.push(StepAp242SemanticLossItem {
                            category: StepAp242SemanticLossCategory::PartialMultiFaceBinding,
                            label: label.clone(),
                            step_entity_id: Some(scope.step_entity_id),
                            detail,
                        });
                    }
                }
            }
            exported_gdt_modifier_count += mods.len();
            pmi_gdts.push(hainbuch_kernel::PmiGdtSpec {
                gdt_type: gdt_symbol_to_pmi_kind(g.symbol),
                tolerance_mm: g.tolerance_mm,
                face_id: fid,
                extra_face_ids,
                datum_letter: dref_raw,
                note: g.note.clone(),
                modifiers: mods,
            });
            report.bindings.push(StepPmiBindingEntry {
                entity_kind: "GDT".into(),
                label,
                face_id: Some(fid),
                surface_kind: Some(f.surface_type),
                binding_source: src,
                reason,
            });
        } else {
            let msg = format!(
                "GD&T {label} ('{}') ohne eindeutige, geometrisch kompatible B-Rep-Flächenbindung (Unbound — nicht in XCAF STEP-PMI exportiert)",
                g.note
            );
            report.warnings.push(msg.clone());
            loss.unbound_gdt_count += 1;
            loss.loss_items.push(StepAp242SemanticLossItem {
                category: StepAp242SemanticLossCategory::UnboundGdt,
                label: label.clone(),
                step_entity_id: parse_step_entity_id_from_note(&g.note),
                detail: msg.clone(),
            });
            report.bindings.push(StepPmiBindingEntry {
                entity_kind: "GDT".into(),
                label,
                face_id: None,
                surface_kind: None,
                binding_source: StepPmiBindingSource::Unbound,
                reason: msg,
            });
        }
    }

    // 3. Resolve hydrated ISO 10303-242 dimensional tolerances (D1..D17, angular, range)
    //    for native OCCT XCAF `XCAFDimTolObjects_DimensionObject` export.
    let mut pmi_dims: Vec<hainbuch_kernel::PmiDimensionSpec> = Vec::new();

    if let Some(doc) = doc_opt {
        for dim in &doc.pmi_dimensions {
            let mut first_ids: Vec<u32> = Vec::new();
            let mut primary_source = StepPmiBindingSource::Unbound;
            let mut resolved_primary_members = 0usize;
            for fb in &dim.target_faces {
                if let Some((fid, src)) = resolve_scope_face(
                    fb.tnp_face_key.as_ref(),
                    fb.target_face_id,
                    fb.target_face_signature.as_ref(),
                ) {
                    resolved_primary_members += 1;
                    if !first_ids.contains(&fid) {
                        first_ids.push(fid);
                        if primary_source == StepPmiBindingSource::Unbound {
                            primary_source = src;
                        }
                    }
                }
            }
            if first_ids.is_empty() && dim.target_faces.is_empty() {
                if let Some((fid, src)) = resolve_scope_face(
                    dim.tnp_face_key.as_ref(),
                    dim.target_face_id,
                    dim.target_face_signature.as_ref(),
                ) {
                    first_ids.push(fid);
                    primary_source = src;
                }
            }

            let mut second_ids: Vec<u32> = Vec::new();
            let mut resolved_secondary_members = 0usize;
            for fb in &dim.secondary_faces {
                if let Some((fid, _)) = resolve_scope_face(
                    fb.tnp_face_key.as_ref(),
                    fb.target_face_id,
                    fb.target_face_signature.as_ref(),
                ) {
                    resolved_secondary_members += 1;
                    if !second_ids.contains(&fid) {
                        second_ids.push(fid);
                    }
                }
            }

            let dim_kind = match (dim.kind, dim.is_angular) {
                (crate::step_validation::StepPmiDimensionKind::Size, true) => {
                    hainbuch_kernel::PmiDimensionKind::SizeAngular
                }
                (crate::step_validation::StepPmiDimensionKind::Location, true) => {
                    hainbuch_kernel::PmiDimensionKind::LocationAngular
                }
                (crate::step_validation::StepPmiDimensionKind::Location, false) => {
                    hainbuch_kernel::PmiDimensionKind::LocationLinearDistance
                }
                (crate::step_validation::StepPmiDimensionKind::Size, false) => {
                    if dim.name.eq_ignore_ascii_case("diameter") {
                        hainbuch_kernel::PmiDimensionKind::SizeDiameter
                    } else if dim.name.eq_ignore_ascii_case("radius") {
                        hainbuch_kernel::PmiDimensionKind::SizeRadius
                    } else {
                        hainbuch_kernel::PmiDimensionKind::SizeThickness
                    }
                }
            };
            let is_location = matches!(
                dim_kind,
                hainbuch_kernel::PmiDimensionKind::LocationLinearDistance
                    | hainbuch_kernel::PmiDimensionKind::LocationAngular
            );

            let has_valid_range = match (dim.lower_limit_si, dim.upper_limit_si) {
                (Some(lo), Some(hi)) => {
                    lo.is_finite() && hi.is_finite() && lo <= hi && (is_location || lo > 0.0)
                }
                _ => false,
            };
            let has_valid_nominal = match dim.nominal_si {
                Some(nom) => {
                    let tol_ok = match (dim.lower_tol_si, dim.upper_tol_si) {
                        (Some(lo), Some(hi)) => lo.is_finite() && hi.is_finite() && lo <= hi,
                        (Some(lo), None) => lo.is_finite(),
                        (None, Some(hi)) => hi.is_finite(),
                        (None, None) => true,
                    };
                    nom.is_finite() && (is_location || nom > 0.0) && tol_ok
                }
                None => false,
            };

            let faces_ok = !first_ids.is_empty() && (!is_location || !second_ids.is_empty());
            let values_ok = has_valid_range || has_valid_nominal;
            let primary_partial =
                !dim.target_faces.is_empty() && resolved_primary_members < dim.target_faces.len();
            let secondary_partial = !dim.secondary_faces.is_empty()
                && resolved_secondary_members < dim.secondary_faces.len();
            let label = format!("STEP #{} {}", dim.step_entity_id, dim.formatted_si);

            if faces_ok && values_ok {
                if primary_partial || secondary_partial {
                    partial_dim_entity_ids.insert(dim.step_entity_id);
                    let detail = format!(
                        "Dimension {label} hat unvollstaendige Mehrfach-Flächenbindung (Primaer {resolved_primary_members}/{}, Sekundaer {resolved_secondary_members}/{}) — im StrictLossless-Modus blockiert.",
                        dim.target_faces.len(),
                        dim.secondary_faces.len()
                    );
                    report.warnings.push(detail.clone());
                    loss.loss_items.push(StepAp242SemanticLossItem {
                        category: StepAp242SemanticLossCategory::PartialMultiFaceBinding,
                        label: label.clone(),
                        step_entity_id: Some(dim.step_entity_id),
                        detail,
                    });
                }
                let first_fid = first_ids[0];
                let surf_kind = face_by_id(first_fid).map(|f| f.surface_type);
                pmi_dims.push(hainbuch_kernel::PmiDimensionSpec {
                    kind: dim_kind,
                    name: dim.name.clone(),
                    first_face_ids: first_ids,
                    second_face_ids: if is_location { second_ids } else { Vec::new() },
                    nominal_si: if has_valid_range {
                        None
                    } else {
                        dim.nominal_si
                    },
                    lower_tol_si: if has_valid_range {
                        None
                    } else {
                        dim.lower_tol_si
                    },
                    upper_tol_si: if has_valid_range {
                        None
                    } else {
                        dim.upper_tol_si
                    },
                    lower_limit_si: if has_valid_range {
                        dim.lower_limit_si
                    } else {
                        None
                    },
                    upper_limit_si: if has_valid_range {
                        dim.upper_limit_si
                    } else {
                        None
                    },
                });
                report.bindings.push(StepPmiBindingEntry {
                    entity_kind: "DIMENSION".into(),
                    label,
                    face_id: Some(first_fid),
                    surface_kind: surf_kind,
                    binding_source: primary_source,
                    reason: format!("Native XCAF Dimension ({dim_kind:?})"),
                });
            } else {
                let detail = if first_ids.is_empty() {
                    format!(
                        "Dimension {label} ohne gültige B-Rep-Primärflächenbindung (nicht in XCAF STEP-PMI exportiert)"
                    )
                } else if is_location && second_ids.is_empty() {
                    format!(
                        "Lage-Dimension {label} ohne gültige Sekundärflächenbindung (nicht in XCAF STEP-PMI exportiert)"
                    )
                } else {
                    format!(
                        "Dimension {label} ohne gültige SI-Nenn-/Grenzwertdaten (nicht in XCAF STEP-PMI exportiert)"
                    )
                };
                omitted_dim_entity_ids.insert(dim.step_entity_id);
                report.warnings.push(detail.clone());
                loss.omitted_dimension_count += 1;
                loss.loss_items.push(StepAp242SemanticLossItem {
                    category: StepAp242SemanticLossCategory::UnexportedDimension,
                    label: label.clone(),
                    step_entity_id: Some(dim.step_entity_id),
                    detail: detail.clone(),
                });
                report.bindings.push(StepPmiBindingEntry {
                    entity_kind: "DIMENSION".into(),
                    label,
                    face_id: None,
                    surface_kind: None,
                    binding_source: StepPmiBindingSource::Unbound,
                    reason: detail,
                });
            }
        }

        // 4. Audit all fail-closed unsupported/complex PMI records from PartDocument
        //    (deduplicated against omitted/partial entities already itemized in Steps 1–3 so
        //    counters like `omitted_dimension_count` never double-count!)
        for u in &doc.pmi_unsupported_or_complex {
            use crate::step_validation::StepPmiUnsupportedKind as UK;
            match u.kind {
                UK::ProductWideWithoutExplicitFaces => {
                    loss.omitted_product_wide_callout_count += 1;
                    loss.loss_items.push(StepAp242SemanticLossItem {
                        category: StepAp242SemanticLossCategory::ProductWideWithoutExplicitFaces,
                        label: u.label.clone(),
                        step_entity_id: Some(u.step_entity_id),
                        detail: u.detail.clone(),
                    });
                }
                UK::CompositeFeatureControlFrame => {
                    loss.omitted_composite_fcf_count += 1;
                    loss.loss_items.push(StepAp242SemanticLossItem {
                        category: StepAp242SemanticLossCategory::CompositeFeatureControlFrame,
                        label: u.label.clone(),
                        step_entity_id: Some(u.step_entity_id),
                        detail: u.detail.clone(),
                    });
                }
                UK::ProjectedToleranceZone
                | UK::MaterialConditionModifier
                | UK::UnequalBilateralProfile
                | UK::DefinedAreaUnit
                | UK::OtherComplexModifier
                | UK::UnsupportedToleranceType => {
                    loss.degraded_or_unsupported_modifier_count += 1;
                    loss.loss_items.push(StepAp242SemanticLossItem {
                        category: StepAp242SemanticLossCategory::UnsupportedModifier,
                        label: u.label.clone(),
                        step_entity_id: Some(u.step_entity_id),
                        detail: u.detail.clone(),
                    });
                }
                UK::MissingRequiredSecondaryTarget => {
                    if u.entity_kind == "DIMENSION"
                        && omitted_dim_entity_ids.contains(&u.step_entity_id)
                    {
                        continue;
                    }
                    loss.omitted_dimension_count += 1;
                    loss.loss_items.push(StepAp242SemanticLossItem {
                        category: StepAp242SemanticLossCategory::UnexportedDimension,
                        label: u.label.clone(),
                        step_entity_id: Some(u.step_entity_id),
                        detail: u.detail.clone(),
                    });
                }
                UK::PartialMultiFaceResolution => {
                    let already_itemized = (u.entity_kind == "DIMENSION"
                        && (omitted_dim_entity_ids.contains(&u.step_entity_id)
                            || partial_dim_entity_ids.contains(&u.step_entity_id)))
                        || (u.entity_kind == "DATUM"
                            && partial_datum_entity_ids.contains(&u.step_entity_id))
                        || (u.entity_kind == "GDT"
                            && partial_gdt_entity_ids.contains(&u.step_entity_id));
                    if !already_itemized {
                        loss.loss_items.push(StepAp242SemanticLossItem {
                            category: StepAp242SemanticLossCategory::PartialMultiFaceBinding,
                            label: u.label.clone(),
                            step_entity_id: Some(u.step_entity_id),
                            detail: u.detail.clone(),
                        });
                    }
                }
                UK::AmbiguousTargetFace => {
                    if u.entity_kind == "DIMENSION" {
                        if !omitted_dim_entity_ids.contains(&u.step_entity_id) {
                            loss.omitted_dimension_count += 1;
                        }
                    } else if u.entity_kind == "DATUM" {
                        loss.unbound_datum_count += 1;
                    } else {
                        loss.unbound_gdt_count += 1;
                    }
                    loss.loss_items.push(StepAp242SemanticLossItem {
                        category: StepAp242SemanticLossCategory::AmbiguousTargetFace,
                        label: u.label.clone(),
                        step_entity_id: Some(u.step_entity_id),
                        detail: u.detail.clone(),
                    });
                }
                UK::UnresolvedTargetFace | UK::UnresolvableUnit => {
                    if u.entity_kind == "DIMENSION" {
                        if omitted_dim_entity_ids.contains(&u.step_entity_id) {
                            continue;
                        }
                        loss.omitted_dimension_count += 1;
                        loss.loss_items.push(StepAp242SemanticLossItem {
                            category: StepAp242SemanticLossCategory::UnexportedDimension,
                            label: u.label.clone(),
                            step_entity_id: Some(u.step_entity_id),
                            detail: u.detail.clone(),
                        });
                    } else if u.entity_kind == "DATUM" {
                        loss.unbound_datum_count += 1;
                        loss.loss_items.push(StepAp242SemanticLossItem {
                            category: StepAp242SemanticLossCategory::UnboundDatum,
                            label: u.label.clone(),
                            step_entity_id: Some(u.step_entity_id),
                            detail: u.detail.clone(),
                        });
                    } else {
                        loss.unbound_gdt_count += 1;
                        loss.loss_items.push(StepAp242SemanticLossItem {
                            category: StepAp242SemanticLossCategory::UnboundGdt,
                            label: u.label.clone(),
                            step_entity_id: Some(u.step_entity_id),
                            detail: u.detail.clone(),
                        });
                    }
                }
            }
        }

        if let Some(ref hrep) = doc.pmi_hydration_report {
            if !hrep.is_release_grade_complete {
                loss.hydration_incomplete = true;
                if loss.loss_items.is_empty() {
                    loss.loss_items.push(StepAp242SemanticLossItem {
                        category: StepAp242SemanticLossCategory::IncompleteHydrationReport,
                        label: "StepPmiHydrationReport".into(),
                        step_entity_id: None,
                        detail: format!(
                            "PMI-Hydrierung aus '{}' meldet is_release_grade_complete=false (Warnungen: {}).",
                            hrep.source_path,
                            hrep.warnings.join("; ")
                        ),
                    });
                }
            }
        }

        for prov in &doc.step_import_provenance {
            if prov.supplemental_geometry_omitted_from_primary_solid {
                loss.supplemental_geometry_omitted = true;
                let names = if prov.supplemental_entity_names.is_empty() {
                    "unnamed".to_string()
                } else {
                    prov.supplemental_entity_names.join(", ")
                };
                loss.loss_items.push(StepAp242SemanticLossItem {
                    category: StepAp242SemanticLossCategory::SupplementalGeometryOmitted,
                    label: format!("Supplemental [{names}]"),
                    step_entity_id: None,
                    detail: format!(
                        "{} abgetrennte Konstruktions-/Hilfs-Shell(s) ({} Flaeche(n), {:.2} mm², Namen: {names}) aus '{}' sind im Haupt-Volumenkoerper nicht enthalten.",
                        prov.supplemental_shell_count,
                        prov.supplemental_face_count,
                        prov.supplemental_area_mm2,
                        prov.source_path
                    ),
                });
            }
        }
    }

    report.bound_datum_count = bound_datum_letters.len();
    report.bound_gdt_count = pmi_gdts.len();
    report.bound_gdt_modifier_count = exported_gdt_modifier_count;
    report.bound_dimension_count = pmi_dims.len();
    report.unbound_count = report
        .bindings
        .iter()
        .filter(|b| b.binding_source == StepPmiBindingSource::Unbound)
        .count();

    loss.exported_datum_count = report.bound_datum_count;
    loss.exported_gdt_count = report.bound_gdt_count;
    loss.exported_gdt_modifier_count = report.bound_gdt_modifier_count;
    loss.exported_dimension_count = report.bound_dimension_count;
    loss.is_lossless = loss.loss_items.is_empty()
        && !loss.hydration_incomplete
        && loss.unbound_datum_count == 0
        && loss.unbound_gdt_count == 0
        && loss.omitted_dimension_count == 0
        && loss.degraded_or_unsupported_modifier_count == 0
        && loss.omitted_product_wide_callout_count == 0
        && loss.omitted_composite_fcf_count == 0
        && !loss.supplemental_geometry_omitted;

    loss.summary = if loss.is_lossless {
        format!(
            "Verlustfreier AP242-PMI-Export ({} Bezuege, {} GD&T [{} Modifikatoren], {} Dimensionen, 0 Verluste)",
            loss.exported_datum_count,
            loss.exported_gdt_count,
            loss.exported_gdt_modifier_count,
            loss.exported_dimension_count
        )
    } else {
        let mut parts: Vec<String> = Vec::new();
        if loss.unbound_datum_count > 0 {
            parts.push(format!("{} ungebundene Bezuege", loss.unbound_datum_count));
        }
        if loss.unbound_gdt_count > 0 {
            parts.push(format!("{} ungebundene GD&T", loss.unbound_gdt_count));
        }
        if loss.omitted_dimension_count > 0 {
            parts.push(format!(
                "{} nicht exportierte Dimension(en)",
                loss.omitted_dimension_count
            ));
        }
        if loss.degraded_or_unsupported_modifier_count > 0 {
            parts.push(format!(
                "{} nicht nativ exportierbare Modifikator(en)",
                loss.degraded_or_unsupported_modifier_count
            ));
        }
        if loss.omitted_product_wide_callout_count > 0 {
            parts.push(format!(
                "{} produktweite Callout(s) ohne Flaeche",
                loss.omitted_product_wide_callout_count
            ));
        }
        if loss.omitted_composite_fcf_count > 0 {
            parts.push(format!(
                "{} Composite-FCF-Segment(e)",
                loss.omitted_composite_fcf_count
            ));
        }
        let partial_cnt = loss
            .loss_items
            .iter()
            .filter(|it| it.category == StepAp242SemanticLossCategory::PartialMultiFaceBinding)
            .count();
        if partial_cnt > 0 {
            parts.push(format!(
                "{partial_cnt} unvollstaendige Mehrfach-Bindung(en)"
            ));
        }
        let ambig_cnt = loss
            .loss_items
            .iter()
            .filter(|it| it.category == StepAp242SemanticLossCategory::AmbiguousTargetFace)
            .count();
        if ambig_cnt > 0 {
            parts.push(format!("{ambig_cnt} mehrdeutige Zielflaeche(n)"));
        }
        if loss.supplemental_geometry_omitted {
            parts.push("abgetrennte Hilfsflaechen (z. B. Fill.1) nicht im Hauptkoerper".into());
        }
        if loss.hydration_incomplete && parts.is_empty() {
            parts.push("unvollstaendige PMI-Hydrierung".into());
        }
        format!(
            "SEMANTISCHER VERLUST ({} Positionen: {}) — exportiert: {} Bezuege, {} GD&T [{} Modifikatoren], {} Dimensionen",
            loss.loss_items.len(),
            parts.join(", "),
            loss.exported_datum_count,
            loss.exported_gdt_count,
            loss.exported_gdt_modifier_count,
            loss.exported_dimension_count
        )
    };

    report.semantic_loss_report = loss;

    PreparedStepAp242Payload {
        report,
        pmi_datums,
        pmi_gdts,
        pmi_dims,
    }
}

fn export_step_ap242_internal(
    doc_opt: Option<&crate::PartDocument>,
    solid: &BrepSolid,
    drw: &DrawingOutput,
    path: &std::path::Path,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
    strict_bindings: bool,
    fidelity_policy: StepAp242ExportFidelityPolicy,
) -> Result<StepPmiExportReport, String> {
    // Strict format-vs-extension validation BEFORE creating, opening, or truncating ANY file!
    crate::step_validation::validate_export_format_extension("step_ap242", path)?;
    let pmi_json_path = path.with_extension("pmi.json");
    ensure_not_symlink(path)?;
    ensure_not_symlink(&pmi_json_path)?;
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty()
            && parent != std::path::Path::new("/tmp")
            && parent != std::path::Path::new("/var")
        {
            ensure_not_symlink(parent)?;
        }
    }

    let prepared = prepare_step_ap242_pmi_payload(
        doc_opt,
        solid,
        drw,
        tnp_registry,
        strict_bindings,
        fidelity_policy,
    );
    let report = prepared.report;
    let pmi_datums = prepared.pmi_datums;
    let pmi_gdts = prepared.pmi_gdts;
    let pmi_dims = prepared.pmi_dims;

    // FAIL-CLOSED GATE BEFORE CREATING OR WRITING ANY BYTE TO DISK!
    let strict_unbound_count = if fidelity_policy == StepAp242ExportFidelityPolicy::StrictLossless {
        report.unbound_count
    } else {
        // Under explicit ExploratoryAllowLoss, strict_bindings still forbids unbound Datums or
        // GD&T callouts (zero heuristic fallback), while non-face-bound hydrated dimensions
        // (e.g. EDGE_CURVE-targeted DIMENSIONAL_LOCATION) are omitted and itemized in
        // `semantic_loss_report`.
        report.semantic_loss_report.unbound_datum_count
            + report.semantic_loss_report.unbound_gdt_count
    };
    if strict_bindings && strict_unbound_count > 0 {
        return Err(format!(
            "Strikter STEP AP242 PMI-Export abgelehnt (keine Datei geschrieben): {} PMI-Element(e) ohne gültige/kompatible B-Rep-Flächenbindung ({})",
            strict_unbound_count,
            report.warnings.join("; ")
        ));
    }
    if fidelity_policy == StepAp242ExportFidelityPolicy::StrictLossless
        && !report.semantic_loss_report.is_lossless
    {
        let preview_items: Vec<String> = report
            .semantic_loss_report
            .loss_items
            .iter()
            .take(6)
            .map(|it| format!("[{:?}] {}: {}", it.category, it.label, it.detail))
            .collect();
        let more = report
            .semantic_loss_report
            .loss_items
            .len()
            .saturating_sub(preview_items.len());
        let suffix = if more > 0 {
            format!(" (+{more} weitere)")
        } else {
            String::new()
        };
        return Err(format!(
            "Strikter STEP AP242 PMI-Export abgelehnt (keine Datei geschrieben): {} | Details: {}{suffix}",
            report.semantic_loss_report.summary,
            preview_items.join(" ; ")
        ));
    }

    if !pmi_gdts.is_empty() || !pmi_datums.is_empty() || !pmi_dims.is_empty() {
        solid
            .export_step_ap242_semantic_pmi_with_dimensions(
                path,
                &drw.config.title,
                &pmi_gdts,
                &pmi_datums,
                &pmi_dims,
            )
            .map_err(|e| format!("STEP AP242 Semantic PMI Export fehlgeschlagen: {e}"))?;
    } else {
        solid
            .export_step_ap242(path)
            .map_err(|e| format!("STEP AP242 Export fehlgeschlagen: {e}"))?;
    }
    let mut step_txt = std::fs::read_to_string(path)
        .map_err(|e| format!("STEP-Datei konnte für PMI-Anreicherung nicht gelesen werden: {e}"))?;
    let (verified_material, effective_material_status) = if let Some(doc) = doc_opt {
        (doc.verified_material(), doc.material_status)
    } else if let Some(mat) = crate::MaterialKind::from_step_designation(&drw.material_name) {
        (
            Some(mat),
            crate::MaterialAssignmentStatus::NativeDocumentAuthoritative,
        )
    } else {
        (None, crate::MaterialAssignmentStatus::UnassignedUnknown)
    };
    if let Some(mat) = verified_material {
        step_txt = crate::step_validation::inject_step_semantic_material(&step_txt, mat)
            .map_err(|e| format!("STEP AP242 Material-Einbettung fehlgeschlagen: {e}"))?;
    }
    let sanitize_step_comment = |s: &str| -> String {
        s.replace("*/", "* /")
            .replace("/*", "/ *")
            .replace(['\r', '\n'], " ")
    };
    let mut pmi = String::from("\n/* HAINBUCH_CAD_STEP_AP242_PMI_BEGIN\n");
    let _ = writeln!(pmi, "SCHEMA: AP242DIS (ISO 10303-242 / ISO 16792)");
    let _ = writeln!(
        pmi,
        "FIDELITY_POLICY: {:?} | IS_LOSSLESS: {}",
        report.semantic_loss_report.policy, report.semantic_loss_report.is_lossless
    );
    let _ = writeln!(
        pmi,
        "FIDELITY_SUMMARY: {}",
        sanitize_step_comment(&report.semantic_loss_report.summary)
    );
    let _ = writeln!(pmi, "PART: {}", sanitize_step_comment(&drw.config.title));
    let _ = writeln!(
        pmi,
        "PART_NUMBER: {}",
        sanitize_step_comment(&drw.config.part_number)
    );
    let _ = writeln!(
        pmi,
        "REVISION: {}",
        sanitize_step_comment(&drw.config.revision)
    );
    let material_comment_label = verified_material
        .map(|m| m.step_designation())
        .unwrap_or("UNASSIGNED (not verified)");
    let _ = writeln!(
        pmi,
        "MATERIAL: {}",
        sanitize_step_comment(material_comment_label)
    );
    let _ = writeln!(
        pmi,
        "GENERAL_TOLERANCE: {}",
        sanitize_step_comment(&drw.config.general_tolerance)
    );
    let _ = writeln!(
        pmi,
        "SURFACE_FINISH: {}",
        sanitize_step_comment(&drw.config.surface_finish)
    );
    let _ = writeln!(
        pmi,
        "PMI_BINDING_SUMMARY: bound_datums={}, bound_gdt={}, bound_gdt_modifiers={}, bound_dims={}, unbound={}",
        report.bound_datum_count,
        report.bound_gdt_count,
        report.bound_gdt_modifier_count,
        report.bound_dimension_count,
        report.unbound_count
    );
    for item in &report.semantic_loss_report.loss_items {
        let _ = writeln!(
            pmi,
            "SEMANTIC_LOSS: {:?} | {} | {}",
            item.category,
            sanitize_step_comment(&item.label),
            sanitize_step_comment(&item.detail)
        );
    }
    for b in &report.bindings {
        let _ = writeln!(
            pmi,
            "PMI_BINDING: {} | {} | FACE={} | SOURCE={:?} | {}",
            b.entity_kind,
            sanitize_step_comment(&b.label),
            b.face_id
                .map(|id| format!("F#{id}"))
                .unwrap_or_else(|| "UNBOUND".into()),
            b.binding_source,
            sanitize_step_comment(&b.reason)
        );
    }
    for g in &drw.config.gdt_callouts {
        let _ = writeln!(
            pmi,
            "GDT: {} | {:.4} mm | DATUM={} | {}",
            g.symbol.ascii_code(),
            g.tolerance_mm,
            sanitize_step_comment(&g.datum),
            sanitize_step_comment(&g.note)
        );
    }
    for m in &drw.config.manual_dimensions {
        let _ = writeln!(pmi, "DIM: {}", sanitize_step_comment(&m.formatted_label()));
    }
    let authoritative_threads: Vec<&DetectedThread> = drw
        .detected_threads
        .iter()
        .filter(|t| t.is_authoritative())
        .collect();
    let mut heuristic_hints_combined: Vec<DetectedThread> = drw.heuristic_thread_hints.clone();
    for t in &drw.detected_threads {
        if t.is_heuristic() {
            heuristic_hints_combined.push(t.clone());
        }
    }
    let heuristic_hints_combined =
        crate::threads::deduplicate_coaxial_threads(heuristic_hints_combined);
    for t in &authoritative_threads {
        let _ = writeln!(
            pmi,
            "THREAD: {} (L={:.2} mm)",
            sanitize_step_comment(&t.designation),
            t.length_mm
        );
    }
    pmi.push_str("HAINBUCH_CAD_STEP_AP242_PMI_END */\n");
    if let Some(pos) = step_txt.rfind("END-ISO-10303-21;") {
        step_txt.insert_str(pos, &pmi);
    } else {
        step_txt.push_str(&pmi);
    }
    ensure_not_symlink(path)?;
    std::fs::write(path, step_txt.as_bytes())
        .map_err(|e| format!("STEP AP242 PMI-Schreibfehler: {e}"))?;
    let step_sha256 = sha256_hex(step_txt.as_bytes());
    let solid_mp = solid.mass_properties();
    let sidecar_seal = verified_material.map(|mat| {
        crate::step_validation::compute_sidecar_material_seal_sha256(
            &step_sha256,
            solid_mp.volume_mm3,
            solid_mp.num_faces,
            mat,
            mat.density_g_cm3(),
        )
    });

    // Write structured ISO 16792 JSON PMI sidecar alongside the AP242 STEP file
    ensure_not_symlink(&pmi_json_path)?;
    let geometry_binding_json = serde_json::json!({
        "step_sha256": &step_sha256,
        "volume_mm3": solid_mp.volume_mm3,
        "face_count": solid_mp.num_faces,
    });
    let dimensions_json: Vec<String> = drw
        .config
        .manual_dimensions
        .iter()
        .map(|m| m.formatted_label())
        .collect();
    let threads_json: Vec<serde_json::Value> = authoritative_threads
        .iter()
        .map(|t| {
            serde_json::json!({
                "designation": t.designation,
                "nominal_dia_mm": t.nominal_dia_mm,
                "pitch_mm": t.pitch_mm,
                "length_mm": t.length_mm,
                "is_internal": t.is_internal,
                "source": t.source,
                "authoritative": true,
            })
        })
        .collect();
    let heuristic_hints_json: Vec<serde_json::Value> = heuristic_hints_combined
        .iter()
        .map(|t| {
            serde_json::json!({
                "designation": t.designation,
                "nominal_dia_mm": t.nominal_dia_mm,
                "pitch_mm": t.pitch_mm,
                "core_dia_mm": t.core_dia_mm,
                "length_mm": t.length_mm,
                "is_internal": t.is_internal,
                "source": t.source,
                "authoritative": false,
                "unverified_hint": true,
            })
        })
        .collect();
    let mut sidecar = serde_json::json!({
        "schema": "AP242DIS",
        "pmi_standard": "ISO 16792",
        "step_sha256": step_sha256,
        "geometry_binding": geometry_binding_json,
        "fidelity_policy": report.semantic_loss_report.policy,
        "is_lossless_pmi": report.semantic_loss_report.is_lossless,
        "semantic_loss_report": report.semantic_loss_report,
        "part_title": drw.config.title,
        "part_number": drw.config.part_number,
        "revision": drw.config.revision,
        "material": verified_material.map(|m| m.name()).unwrap_or("UNASSIGNED"),
        "material_kind": verified_material,
        "material_status": effective_material_status,
        "material_verified": verified_material.is_some(),
        "density_g_cm3": verified_material.map(|m| m.density_g_cm3()),
        "sidecar_material_seal_sha256": sidecar_seal,
        "general_tolerance": drw.config.general_tolerance,
        "surface_finish": drw.config.surface_finish,
        "datum_tags": drw.config.datum_tags,
        "datum_scopes": doc_opt.map(|d| &d.pmi_datum_scopes),
        "gdt_callouts": drw.config.gdt_callouts,
        "gdt_scopes": doc_opt.map(|d| &d.pmi_gdt_scopes),
    });
    if let Some(obj) = sidecar.as_object_mut() {
        obj.insert(
            "pmi_partition".into(),
            serde_json::to_value(&drw.pmi_partition)
                .map_err(|e| format!("PMI-JSON Serialisierungsfehler: {e}"))?,
        );
        obj.insert(
            "bound_gdt_modifier_count".into(),
            serde_json::json!(report.bound_gdt_modifier_count),
        );
        obj.insert(
            "bound_dimension_count".into(),
            serde_json::json!(report.bound_dimension_count),
        );
        obj.insert(
            "pmi_bindings".into(),
            serde_json::to_value(&report.bindings)
                .map_err(|e| format!("PMI-JSON Serialisierungsfehler: {e}"))?,
        );
        obj.insert(
            "unbound_pmi_count".into(),
            serde_json::json!(report.unbound_count),
        );
        obj.insert(
            "binding_warnings".into(),
            serde_json::to_value(&report.warnings)
                .map_err(|e| format!("PMI-JSON Serialisierungsfehler: {e}"))?,
        );
        obj.insert(
            "hydrated_dimensions".into(),
            serde_json::to_value(doc_opt.map(|d| &d.pmi_dimensions))
                .map_err(|e| format!("PMI-JSON Serialisierungsfehler: {e}"))?,
        );
        obj.insert(
            "unsupported_or_complex".into(),
            serde_json::to_value(doc_opt.map(|d| &d.pmi_unsupported_or_complex))
                .map_err(|e| format!("PMI-JSON Serialisierungsfehler: {e}"))?,
        );
        obj.insert(
            "step_import_provenance".into(),
            serde_json::to_value(doc_opt.map(|d| &d.step_import_provenance))
                .map_err(|e| format!("PMI-JSON Serialisierungsfehler: {e}"))?,
        );
        obj.insert("dimensions".into(), serde_json::json!(dimensions_json));
        obj.insert("threads".into(), serde_json::Value::Array(threads_json));
        obj.insert(
            "heuristic_thread_hints".into(),
            serde_json::Value::Array(heuristic_hints_json),
        );
    }
    let json_str = serde_json::to_string_pretty(&sidecar)
        .map_err(|e| format!("PMI-JSON Serialisierungsfehler: {e}"))?;
    ensure_not_symlink(&pmi_json_path)?;
    std::fs::write(&pmi_json_path, json_str).map_err(|e| format!("PMI-JSON Schreibfehler: {e}"))?;
    Ok(report)
}

/// Convenience wrapper around [`export_step_ap242_with_pmi_verified`] in non-strict compat mode
/// that preserves and returns the full [`StepPmiExportReport`] (never discarding provenance or
/// unbound/stale-ID warnings).
pub fn export_step_ap242_with_pmi(
    solid: &BrepSolid,
    drw: &DrawingOutput,
    path: &std::path::Path,
) -> Result<StepPmiExportReport, String> {
    export_step_ap242_with_pmi_verified(solid, drw, path, None, false)
}

/// ISO datum feature triangle marker (Bezugsbuchstabe A, B, C...) on the 2D drawing sheet,
/// optionally bound directly to a 3D B-Rep face, persistent TNP face key, and geometric signature
/// for verified STEP AP242 PMI export.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DatumTag {
    pub letter: String,
    pub x_mm: f64,
    pub y_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_face_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tnp_face_key: Option<crate::tnp::TnpFaceKey>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_face_signature: Option<crate::FaceSignature>,
}

impl DatumTag {
    /// Returns `true` when this datum carries any explicit geometric/topological binding
    /// (`tnp_face_key`, non-cleared `target_face_signature`, or `target_face_id`).
    pub fn has_structured_binding(&self) -> bool {
        self.tnp_face_key.is_some()
            || self
                .target_face_signature
                .as_ref()
                .is_some_and(|s| !s.is_cleared())
            || self.target_face_id.is_some()
    }

    /// Deterministic stable PMI identifier allowing persistent Model PMI (`PartDocument::pmi_datums`)
    /// and drawing sheet copies (`DrawingDocument::datum_tags`) to be matched without double-counting.
    pub fn stable_pmi_id(&self) -> String {
        let letter = self.letter.trim().to_ascii_uppercase();
        let digest = canonical_json_sha256(&(
            "PMI-DATUM-v1",
            &letter,
            self.target_face_id,
            &self.tnp_face_key,
            &self.target_face_signature,
        ));
        let short = &digest[..digest.len().min(12)];
        if letter.is_empty() {
            format!("PMI-DATUM-{short}")
        } else {
            format!("PMI-DATUM-{letter}-{short}")
        }
    }
}

#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct GdtCallout {
    pub symbol: GdtSymbol,
    pub tolerance_mm: f64,
    pub datum: String,
    pub note: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_face_id: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tnp_face_key: Option<crate::tnp::TnpFaceKey>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub target_face_signature: Option<crate::FaceSignature>,
}

impl GdtCallout {
    /// Returns `true` when this callout carries any explicit geometric/topological target binding
    /// (`tnp_face_key`, non-cleared `target_face_signature`, or `target_face_id`).
    pub fn has_structured_binding(&self) -> bool {
        self.tnp_face_key.is_some()
            || self
                .target_face_signature
                .as_ref()
                .is_some_and(|s| !s.is_cleared())
            || self.target_face_id.is_some()
    }

    /// Deterministic stable PMI identifier allowing persistent Model PMI (`PartDocument::pmi_gdt`)
    /// and drawing sheet copies (`DrawingDocument::gdt_callouts`) to be deduplicated cleanly.
    pub fn stable_pmi_id(&self) -> String {
        let datum_norm = self.datum.trim().to_ascii_uppercase();
        let tol_bits = if self.tolerance_mm.is_finite() {
            format!("{:.6}", self.tolerance_mm)
        } else {
            "NON_FINITE".to_string()
        };
        let digest = canonical_json_sha256(&(
            "PMI-GDT-v1",
            self.symbol.ascii_code(),
            &tol_bits,
            &datum_norm,
            self.note.trim(),
            self.target_face_id,
            &self.tnp_face_key,
            &self.target_face_signature,
        ));
        let short = &digest[..digest.len().min(12)];
        format!("PMI-GDT-{}-{short}", self.symbol.ascii_code())
    }
}

/// Distinguishes persistent Model PMI (`PartDocument::pmi_gdt`/`pmi_datums`) from sheet-only
/// drawing annotations (`DrawingDocument::gdt_callouts`/`datum_tags`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum PmiAnnotationOrigin {
    #[default]
    ModelPmi,
    DrawingOnly,
}

/// Deduplicated partition between persistent Model PMI and drawing-only annotations (zero double-counting).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PmiAnnotationPartition {
    #[serde(default)]
    pub model_pmi_datum_ids: Vec<String>,
    #[serde(default)]
    pub drawing_only_datum_ids: Vec<String>,
    #[serde(default)]
    pub model_pmi_gdt_ids: Vec<String>,
    #[serde(default)]
    pub drawing_only_gdt_ids: Vec<String>,
    #[serde(default)]
    pub model_pmi_gdt_count: usize,
    #[serde(default)]
    pub drawing_only_gdt_count: usize,
    #[serde(default)]
    pub deduplicated_total_gdt_count: usize,
}

/// Separates persistent Model PMI (`part_doc.pmi_datums` / `part_doc.pmi_gdt`) from strictly
/// drawing-only annotations (`drawing_cfg.datum_tags` / `drawing_cfg.gdt_callouts`) using stable
/// deterministic PMI IDs so mirrored model PMI entries on a drawing sheet are NEVER double-counted.
pub fn partition_model_vs_drawing_pmi(
    part_doc: &PartDocument,
    drawing_cfg: &DrawingDocument,
) -> PmiAnnotationPartition {
    let mut model_datum_set: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    let mut model_pmi_datum_ids: Vec<String> = Vec::new();
    for dt in &part_doc.pmi_datums {
        let id = dt.stable_pmi_id();
        if model_datum_set.insert(id.clone()) {
            model_pmi_datum_ids.push(id);
        }
    }
    let mut drawing_only_datum_set: std::collections::BTreeSet<String> =
        std::collections::BTreeSet::new();
    let mut drawing_only_datum_ids: Vec<String> = Vec::new();
    for dt in &drawing_cfg.datum_tags {
        let id = dt.stable_pmi_id();
        if !model_datum_set.contains(&id) && drawing_only_datum_set.insert(id.clone()) {
            drawing_only_datum_ids.push(id);
        }
    }

    let mut model_gdt_set: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    let mut model_pmi_gdt_ids: Vec<String> = Vec::new();
    for g in &part_doc.pmi_gdt {
        let id = g.stable_pmi_id();
        if model_gdt_set.insert(id.clone()) {
            model_pmi_gdt_ids.push(id);
        }
    }
    let mut drawing_only_gdt_set: std::collections::BTreeSet<String> =
        std::collections::BTreeSet::new();
    let mut drawing_only_gdt_ids: Vec<String> = Vec::new();
    for g in &drawing_cfg.gdt_callouts {
        let id = g.stable_pmi_id();
        if !model_gdt_set.contains(&id) && drawing_only_gdt_set.insert(id.clone()) {
            drawing_only_gdt_ids.push(id);
        }
    }

    let model_pmi_gdt_count = model_pmi_gdt_ids.len();
    let drawing_only_gdt_count = drawing_only_gdt_ids.len();
    PmiAnnotationPartition {
        model_pmi_datum_ids,
        drawing_only_datum_ids,
        model_pmi_gdt_ids,
        drawing_only_gdt_ids,
        model_pmi_gdt_count,
        drawing_only_gdt_count,
        deduplicated_total_gdt_count: model_pmi_gdt_count + drawing_only_gdt_count,
    }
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
    /// Optional immutable canonical B-Rep SHA-256 captured when signed off via `DrawingStateIdentity`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub brep_solid_sha256: Option<String>,
    /// Optional immutable PMI SHA-256 captured when signed off via `DrawingStateIdentity`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pmi_sha256: Option<String>,
    /// Optional immutable BOM/material/mass SHA-256 captured when signed off via `DrawingStateIdentity`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bom_sha256: Option<String>,
}

/// Converts signed days since Unix epoch (`1970-01-01 = 0`) to ISO-8601 `YYYY-MM-DD`
/// using Howard Hinnant's exact proleptic Gregorian civil calendar algorithm (zero external crates).
pub fn unix_days_to_iso_date(days_since_epoch: i64) -> String {
    let z = days_since_epoch + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let y = (yoe as i64) + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = y + i64::from(m <= 2);
    format!("{year:04}-{m:02}-{d:02}")
}

/// Returns today's current UTC system calendar date in ISO-8601 `YYYY-MM-DD` format
/// using pure Rust `std::time::SystemTime` (never hardcoded!).
pub fn current_utc_date_iso() -> String {
    let secs = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs() as i64)
        .unwrap_or(0);
    unix_days_to_iso_date(secs.div_euclid(86_400))
}

/// Returns today's current **local** system calendar date in ISO-8601 `YYYY-MM-DD` format
/// (respecting the host OS timezone, e.g. CET/CEST, so local calendar rollover never lags behind
/// UTC). Falls back cleanly to [`current_utc_date_iso`] if the OS call fails or on non-Unix targets.
pub fn current_local_date_iso() -> String {
    #[cfg(unix)]
    {
        // SAFETY: `libc::time` returns the current epoch seconds (or -1 on error).
        // `tm` is zero-initialized POD `libc::tm` and `libc::localtime_r` is thread-safe,
        // writing into `tm` and returning a null pointer on error.
        let (ok, year, month, day) = unsafe {
            let t = libc::time(std::ptr::null_mut());
            if t == -1 {
                (false, 0_i32, 0_i32, 0_i32)
            } else {
                let mut tm: libc::tm = std::mem::zeroed();
                let res = libc::localtime_r(&t, &mut tm);
                if res.is_null() {
                    (false, 0_i32, 0_i32, 0_i32)
                } else {
                    (
                        true,
                        tm.tm_year.saturating_add(1900),
                        tm.tm_mon.saturating_add(1),
                        tm.tm_mday,
                    )
                }
            }
        };
        if ok && (1970..=9999).contains(&year) && (1..=12).contains(&month) {
            let leap = (year % 4 == 0 && year % 100 != 0) || (year % 400 == 0);
            let max_day = match month {
                1 | 3 | 5 | 7 | 8 | 10 | 12 => 31,
                4 | 6 | 9 | 11 => 30,
                2 => {
                    if leap {
                        29
                    } else {
                        28
                    }
                }
                _ => 0,
            };
            if (1..=max_day).contains(&day) {
                return format!("{year:04}-{month:02}-{day:02}");
            }
        }
        current_utc_date_iso()
    }
    #[cfg(not(unix))]
    {
        current_utc_date_iso()
    }
}

/// Axis-aligned bounding rectangle on a 2D ISO drawing sheet in mm (origin top-left, +Y downward).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SheetRect {
    pub x_min: f64,
    pub y_min: f64,
    pub x_max: f64,
    pub y_max: f64,
}

impl SheetRect {
    pub fn from_xywh(x: f64, y: f64, w: f64, h: f64) -> Self {
        Self {
            x_min: x,
            y_min: y,
            x_max: x + w.max(0.0),
            y_max: y + h.max(0.0),
        }
    }

    pub fn width(self) -> f64 {
        (self.x_max - self.x_min).max(0.0)
    }

    pub fn height(self) -> f64 {
        (self.y_max - self.y_min).max(0.0)
    }

    /// Returns `true` iff `self` and `other` share strictly positive interior area (`> 1e-4 mm` margin).
    pub fn overlaps(self, other: Self) -> bool {
        self.x_min < other.x_max - 1e-4
            && self.x_max > other.x_min + 1e-4
            && self.y_min < other.y_max - 1e-4
            && self.y_max > other.y_min + 1e-4
    }

    /// Returns `true` iff `self` lies completely inside `outer` (within `1e-4 mm` numeric tolerance).
    pub fn is_inside(self, outer: Self) -> bool {
        self.x_min >= outer.x_min - 1e-4
            && self.y_min >= outer.y_min - 1e-4
            && self.x_max <= outer.x_max + 1e-4
            && self.y_max <= outer.y_max + 1e-4
    }
}

/// Complete geometric bounding-box layout audit for a rendered [`DrawingOutput`] sheet.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingLayoutBounds {
    pub border: SheetRect,
    pub title_block: SheetRect,
    pub gdt_table: Option<SheetRect>,
    pub hole_table: Option<SheetRect>,
    pub bom_table: Option<SheetRect>,
    pub knurl_table: Option<SheetRect>,
    pub pmi_dim_table: Option<SheetRect>,
    pub views: Vec<(String, SheetRect)>,
}

#[derive(Debug, Clone)]
struct HoleTableRenderPlan {
    title: String,
    header: &'static str,
    rows: Vec<String>,
    callout_indices: Vec<usize>,
}

fn build_hole_table_render_plan(
    hole_table: &[HoleTableEntry],
    max_data_rows: usize,
) -> HoleTableRenderPlan {
    let cap = max_data_rows.max(1);
    if hole_table.len() <= cap {
        let rows = hole_table
            .iter()
            .map(|h| {
                format!(
                    "{} | {:.1} | {:.1} | {} | {:.1}",
                    h.tag,
                    h.x_mm,
                    h.y_mm,
                    format_hole_dia_col(h),
                    h.depth_mm
                )
            })
            .collect();
        return HoleTableRenderPlan {
            title: "BOHRUNGSTABELLE".to_string(),
            header: "Pos | X | Y | Ø / Gewinde | Tiefe",
            rows,
            callout_indices: (0..hole_table.len()).collect(),
        };
    }

    // Compactly group identical repeated holes (same view, thread designation, diameter, depth)
    // so dense multi-pattern parts (e.g. 46-hole Spindelflansch) stay crisp and NEVER overflow.
    type GroupKey = (String, Option<String>, i32, i32);
    let mut keys: Vec<GroupKey> = Vec::new();
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for (idx, h) in hole_table.iter().enumerate() {
        let key: GroupKey = (
            h.view_name.clone(),
            h.thread_label.clone(),
            (h.diameter_mm * 10.0).round() as i32,
            (h.depth_mm * 10.0).round() as i32,
        );
        if let Some(pos) = keys.iter().position(|k| *k == key) {
            groups[pos].push(idx);
        } else {
            keys.push(key);
            groups.push(vec![idx]);
        }
    }

    let mut grouped_rows: Vec<(String, usize, usize)> = Vec::with_capacity(groups.len());
    for idxs in &groups {
        let Some(&first_idx) = idxs.first() else {
            continue;
        };
        let rep = &hole_table[first_idx];
        let dia_col = format_hole_dia_col(rep);
        let row_txt = if idxs.len() == 1 {
            format!(
                "{} | ({:.1}, {:.1}) | {} | {:.1}",
                rep.tag, rep.x_mm, rep.y_mm, dia_col, rep.depth_mm
            )
        } else {
            let radii: Vec<f64> = idxs
                .iter()
                .map(|&i| hole_table[i].x_mm.hypot(hole_table[i].y_mm))
                .collect();
            let r_mean = radii.iter().sum::<f64>() / (radii.len() as f64).max(1.0);
            let is_bolt_circle = r_mean > 1.0 && radii.iter().all(|&r| (r - r_mean).abs() <= 0.35);
            let loc = if is_bolt_circle {
                format!("TK Ø{:.1}", 2.0 * r_mean)
            } else {
                let last_tag = idxs
                    .last()
                    .and_then(|&i| hole_table.get(i))
                    .map(|h| h.tag.as_str())
                    .unwrap_or(rep.tag.as_str());
                format!("{}..{}", rep.tag, last_tag)
            };
            format!(
                "{}× {} | {} | {:.1}",
                idxs.len(),
                dia_col,
                loc,
                rep.depth_mm
            )
        };
        grouped_rows.push((row_txt, idxs.len(), first_idx));
    }

    let (rows, callout_indices) = if grouped_rows.len() <= cap {
        let rows = grouped_rows.iter().map(|(s, _, _)| s.clone()).collect();
        let callouts = grouped_rows.iter().map(|(_, _, fi)| *fi).collect();
        (rows, callouts)
    } else {
        let keep = cap.saturating_sub(1);
        let mut rows: Vec<String> = grouped_rows
            .iter()
            .take(keep)
            .map(|(s, _, _)| s.clone())
            .collect();
        let omitted_holes: usize = grouped_rows.iter().skip(keep).map(|(_, cnt, _)| *cnt).sum();
        rows.push(format!(
            "+{omitted_holes} weitere Bohrungen (alle Details: A3/A2 oder --json)"
        ));
        let callouts = grouped_rows
            .iter()
            .take(keep)
            .map(|(_, _, fi)| *fi)
            .collect();
        (rows, callouts)
    };

    HoleTableRenderPlan {
        title: format!("BOHRUNGSTABELLE (KOMPAKT — {} BOHRUNGEN)", hole_table.len()),
        header: "Anz / Pos | Lage / TK | Ø / Gewinde | Tiefe",
        rows,
        callout_indices,
    }
}

#[derive(Debug, Clone, Copy)]
struct SheetTableGeometry {
    border: SheetRect,
    title_block: SheetRect,
    bom_table: Option<SheetRect>,
    hole_table: Option<SheetRect>,
    gdt_table: Option<SheetRect>,
    knurl_table: Option<SheetRect>,
    pmi_dim_table: Option<SheetRect>,
    left_stack_top_y: f64,
    right_stack_top_y: f64,
    gdt_row_h: f64,
    gdt_hdr_h: f64,
    hole_row_h: f64,
    hole_max_data_rows: usize,
    bom_row_h: f64,
}

fn compute_sheet_table_geometry(
    sw: f64,
    sh: f64,
    cfg: &DrawingDocument,
    hole_table_entries: &[HoleTableEntry],
    knurl_count: usize,
    pmi_dim_count: usize,
) -> SheetTableGeometry {
    let bx = 18.0;
    let by = 8.0;
    let bw = (sw - 26.0).max(100.0);
    let bh = (sh - 16.0).max(100.0);
    let border = SheetRect::from_xywh(bx, by, bw, bh);

    let (_, _, _, _, tb_extras) = resolve_title_block(cfg);
    let tb_w = (bw * 0.50).clamp(112.0, 158.0).min(bw - 4.0);
    let tb_h = if tb_extras.is_empty() { 34.0 } else { 40.0 };
    let tb_x = bx + bw - tb_w;
    let tb_y = by + bh - tb_h;
    let title_block = SheetRect::from_xywh(tb_x, tb_y, tb_w, tb_h);

    let mut right_top = tb_y;
    let bom_row_h = 4.4;
    let bom_min_table_y = by + 11.5 + (bh * 0.48).max(92.0) + 3.0;
    let bom_table = if !cfg.bom_items.is_empty() {
        let bom_h = bom_row_h * (cfg.bom_items.len() as f64 + 1.0);
        let max_bom_h = (right_top - bom_min_table_y - 1.5).max(bom_row_h * 2.0);
        let eff_h = bom_h.min(max_bom_h);
        let bom_y = (right_top - eff_h - 1.5).max(by + 11.0);
        let final_h = eff_h.min((right_top - bom_y - 1.0).max(bom_row_h));
        right_top = bom_y;
        Some(SheetRect::from_xywh(tb_x, bom_y, tb_w, final_h))
    } else {
        None
    };

    // Protect a generous vertical height budget for the right view column (`Left` + `Section/ISO`)
    // so dense hole tables (e.g. 46-hole Spindelflansch) NEVER swallow the sheet and crush scale to 1:10.
    let min_right_view_h = if bom_table.is_some() {
        (bh * 0.48).max(92.0)
    } else {
        (bh * 0.52).max(98.0)
    };
    let min_right_table_y = by + 11.5 + min_right_view_h + 3.0;
    let hole_row_h = 3.8;
    let max_ht_cap = (bh * 0.30).max(hole_row_h * 4.0);
    let max_ht_h = (right_top - min_right_table_y - 1.5)
        .min(max_ht_cap)
        .max(hole_row_h * 3.0);
    let hole_max_data_rows = ((max_ht_h / hole_row_h).floor() as usize)
        .saturating_sub(2)
        .max(1);
    let hole_table = if cfg.show_hole_table && !hole_table_entries.is_empty() {
        let plan = build_hole_table_render_plan(hole_table_entries, hole_max_data_rows);
        let ht_h = hole_row_h * (plan.rows.len() as f64 + 2.0);
        let eff_h = ht_h.min(max_ht_h);
        let ht_y = (right_top - eff_h - 1.5).max(by + 11.0);
        let final_h = eff_h.min((right_top - ht_y - 1.0).max(hole_row_h * 2.0));
        right_top = ht_y;
        Some(SheetRect::from_xywh(tb_x, ht_y, tb_w, final_h))
    } else {
        None
    };

    // Left-bottom stack: strictly left of Title Block with >= 3.0 mm gap so GD&T NEVER overlaps Title Block
    let gdt_x = bx + 2.5;
    let gdt_w = (tb_x - gdt_x - 3.0).max(54.0);
    let mut left_top = by + bh - 2.0;

    let gdt_hdr_h = 4.4;
    let gdt_row_h = 5.4;
    let gdt_table = if !cfg.gdt_callouts.is_empty() {
        let gdt_h = gdt_hdr_h + (cfg.gdt_callouts.len() as f64) * gdt_row_h + 1.2;
        let gdt_y = (left_top - gdt_h).max(by + 12.0);
        left_top = gdt_y;
        Some(SheetRect::from_xywh(gdt_x, gdt_y, gdt_w, gdt_h))
    } else {
        None
    };

    let knurl_table = if knurl_count > 0 {
        let kh = 4.2 + (knurl_count as f64) * 4.6 + 1.0;
        let gap = if gdt_table.is_some() { 2.0 } else { 0.0 };
        let ky = (left_top - gap - kh).max(by + 12.0);
        left_top = ky;
        Some(SheetRect::from_xywh(gdt_x, ky, gdt_w, kh))
    } else {
        None
    };

    let pmi_dim_table = if pmi_dim_count > 0 {
        let ph = 4.2 + (pmi_dim_count as f64) * 4.4 + 1.0;
        let gap = if gdt_table.is_some() || knurl_table.is_some() {
            2.0
        } else {
            0.0
        };
        let py = (left_top - gap - ph).max(by + 12.0);
        left_top = py;
        Some(SheetRect::from_xywh(gdt_x, py, gdt_w, ph))
    } else {
        None
    };

    SheetTableGeometry {
        border,
        title_block,
        bom_table,
        hole_table,
        gdt_table,
        knurl_table,
        pmi_dim_table,
        left_stack_top_y: left_top,
        right_stack_top_y: right_top,
        gdt_row_h,
        gdt_hdr_h,
        hole_row_h,
        hole_max_data_rows,
        bom_row_h,
    }
}

fn fit_text_to_mm(text: &str, max_width_mm: f64, font_size_mm: f64) -> String {
    let char_w = (font_size_mm * 0.56).max(0.5);
    let max_chars = ((max_width_mm / char_w).floor() as usize).max(6);
    let chars: Vec<char> = text.chars().collect();
    if chars.len() <= max_chars {
        text.to_string()
    } else if max_chars <= 3 {
        chars.into_iter().take(max_chars).collect()
    } else {
        let mut s: String = chars.into_iter().take(max_chars - 3).collect();
        s.push_str("...");
        s
    }
}

fn format_title_block_material_line(
    mat_disp: &str,
    standard: &str,
    page_lbl: &str,
    max_width_mm: f64,
    font_size_mm: f64,
) -> String {
    let suffix = if standard.is_empty() {
        format!(" | {page_lbl}")
    } else {
        format!(" | Norm: {standard} | {page_lbl}")
    };
    let full = format!("Werkstoff: {mat_disp}{suffix}");
    let char_w = (font_size_mm * 0.56).max(0.5);
    let max_chars = ((max_width_mm / char_w).floor() as usize).max(16);
    if full.chars().count() <= max_chars {
        return full;
    }
    let prefix = "Werkstoff: ";
    let avail_mat_with_std =
        max_chars.saturating_sub(prefix.chars().count() + suffix.chars().count());
    if !standard.is_empty() && avail_mat_with_std >= 8 {
        let mat_fit = fit_text_to_mm(mat_disp, (avail_mat_with_std as f64) * char_w, font_size_mm);
        return format!("{prefix}{mat_fit}{suffix}");
    }
    let compact_suffix = format!(" | {page_lbl}");
    let compact_full = format!("Werkstoff: {mat_disp}{compact_suffix}");
    if compact_full.chars().count() <= max_chars {
        return compact_full;
    }
    let avail_mat =
        max_chars.saturating_sub(prefix.chars().count() + compact_suffix.chars().count());
    let mat_fit = fit_text_to_mm(mat_disp, (avail_mat as f64) * char_w, font_size_mm);
    format!("{prefix}{mat_fit}{compact_suffix}")
}

fn view_occupied_rect(v: &DrawingViewSheet) -> SheetRect {
    let w_mm = (v.hlr.max_x - v.hlr.min_x).max(0.0) * v.scale;
    let h_mm = (v.hlr.max_y - v.hlr.min_y).max(0.0) * v.scale;
    let half_w = w_mm * 0.56;
    let half_h = h_mm * 0.56;
    let top_pad = 6.2; // view title label at `cy - h_mm * 0.5 - 3.5` with 3.0 mm font height
    let (bottom_pad, right_pad) = if v.name == "front" && w_mm > 2.0 && h_mm > 2.0 {
        (9.5, 20.0) // automatic ISO (REF) width & height dimensions on front view
    } else {
        (1.0, 1.0)
    };
    SheetRect {
        x_min: v.center_mm[0] - half_w - 1.0,
        y_min: v.center_mm[1] - half_h.max(h_mm * 0.5 + top_pad),
        x_max: v.center_mm[0] + half_w.max(w_mm * 0.5 + right_pad),
        y_max: v.center_mm[1] + half_h.max(h_mm * 0.5 + bottom_pad),
    }
}

/// Computes the exact rendered sheet bounding rectangles for the border, title block, GD&T table,
/// hole table, BOM table, knurl/PMI blocks, and every projected view on `drw`.
pub fn compute_drawing_layout_bounds(drw: &DrawingOutput) -> DrawingLayoutBounds {
    let geom = compute_sheet_table_geometry(
        drw.sheet_width_mm,
        drw.sheet_height_mm,
        &drw.config,
        &drw.hole_table,
        drw.detected_knurls.len(),
        drw.pmi_dimensions.len(),
    );
    let views = drw
        .views
        .iter()
        .map(|v| (v.name.clone(), view_occupied_rect(v)))
        .collect();
    DrawingLayoutBounds {
        border: geom.border,
        title_block: geom.title_block,
        gdt_table: geom.gdt_table,
        hole_table: geom.hole_table,
        bom_table: geom.bom_table,
        knurl_table: geom.knurl_table,
        pmi_dim_table: geom.pmi_dim_table,
        views,
    }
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

/// Pure FIPS 180-4 SHA-256 digest returned as raw 32 bytes.
pub fn sha256_bytes(data: &[u8]) -> [u8; 32] {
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
    let mut digest = [0u8; 32];
    for (idx, word) in h.iter().enumerate() {
        digest[idx * 4..idx * 4 + 4].copy_from_slice(&word.to_be_bytes());
    }
    digest
}

/// Pure FIPS 180-4 SHA-256 digest returned as lowercase 64-char hex string.
pub fn sha256_hex(data: &[u8]) -> String {
    let digest = sha256_bytes(data);
    let mut out = String::with_capacity(64);
    for b in digest {
        let _ = write!(out, "{b:02x}");
    }
    out
}

/// Pure RFC 2104 HMAC-SHA256 returned as lowercase 64-char hex MAC for signed engineering certificates.
pub fn hmac_sha256_hex(key: &[u8], data: &[u8]) -> String {
    let mut block_key = [0u8; 64];
    if key.len() > 64 {
        let hashed = sha256_bytes(key);
        block_key[..32].copy_from_slice(&hashed);
    } else {
        block_key[..key.len()].copy_from_slice(key);
    }
    let mut inner = Vec::with_capacity(64 + data.len());
    for &b in &block_key {
        inner.push(b ^ 0x36);
    }
    inner.extend_from_slice(data);
    let inner_hash = sha256_bytes(&inner);

    let mut outer = Vec::with_capacity(64 + 32);
    for &b in &block_key {
        outer.push(b ^ 0x5c);
    }
    outer.extend_from_slice(&inner_hash);
    sha256_hex(&outer)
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
    let payload = serde_json::to_vec(&(
        prev_hash,
        &e.revision,
        &e.approver,
        &e.approver_role,
        &e.system_actor,
        &e.date_iso,
        e.recorded_utc_epoch_s,
        &e.note,
        &e.model_fingerprint,
        &e.content_fingerprint,
    ))
    .unwrap_or_default();
    sha256_hex(&payload)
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

    // Hash exact raw contents of every imported external CAD file AND companion .pmi.json sidecar,
    // plus live verified material & linked-source drift audit state!
    let empty_reports = std::collections::HashMap::new();
    let link_audit = part_doc.audit_linked_cad_sources_from_parts(Some((
        solid.is_some(),
        *mass_props,
        &empty_reports,
    )));
    let effective_material_verified =
        part_doc.has_verified_material() && link_audit.effective_material_verified;
    let effective_material_status = if effective_material_verified {
        link_audit.effective_material_status
    } else {
        crate::MaterialAssignmentStatus::UnassignedUnknown
    };
    let _ = write!(
        payload,
        "|MAT_PROV:status={}:verified={}:drift={}",
        effective_material_status.as_str(),
        effective_material_verified,
        link_audit.drift_detected
    );
    if let Some(ref live_sha) = link_audit.detected_live_source_sha256 {
        payload.push_str(":live_sha=");
        payload.push_str(live_sha);
    }
    for feat in &part_doc.features {
        if let crate::FeatureKind::ImportedStep { path } = &feat.kind {
            payload.push_str("|STEP_FILE:");
            payload.push_str(&feat.id.to_string());
            payload.push(':');
            match crate::document::read_regular_file_bytes_bounded(path, 256 * 1024 * 1024) {
                Ok(bytes) => {
                    payload.push_str(&sha256_hex(&bytes));
                }
                Err(_) => {
                    payload.push_str("MISSING:");
                    payload.push_str(&path.to_string_lossy());
                }
            }
            if crate::document::is_step_cad_path(path) {
                let sc_path = path.with_extension("pmi.json");
                payload.push_str("|STEP_SIDECAR:");
                payload.push_str(&feat.id.to_string());
                payload.push(':');
                match std::fs::symlink_metadata(&sc_path) {
                    Err(e) if e.kind() == std::io::ErrorKind::NotFound => {
                        payload.push_str("NONE");
                    }
                    Ok(meta) if !meta.file_type().is_symlink() && meta.file_type().is_file() => {
                        match crate::document::read_regular_file_bytes_bounded(
                            &sc_path,
                            16 * 1024 * 1024,
                        ) {
                            Ok(sc_bytes) => payload.push_str(&sha256_hex(&sc_bytes)),
                            Err(_) => payload.push_str("UNREADABLE"),
                        }
                    }
                    _ => {
                        payload.push_str("REJECTED_NON_REGULAR");
                    }
                }
            }
        }
    }

    // Hash exact analytical OpenCASCADE B-Rep serialization (cached canonical SHA-256, triangulations stripped)
    if let Some(s) = solid {
        payload.push_str("|BREP:");
        match s.canonical_brep_sha256() {
            Ok(brep_sha) => payload.push_str(&brep_sha),
            Err(_) => payload.push_str("BREP_ERR"),
        }
    } else {
        payload.push_str("|BREP:NONE");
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
/// weld symbols, balloons, view offsets, section/broken/detail/auxiliary views, BOM, revision,
/// and source 3D model fingerprint together (excluding approval & revision history).
pub fn compute_drawing_fingerprint(cfg: &DrawingDocument, model_fingerprint: &str) -> String {
    let mut clean = cfg.clone();
    clean.approval = None;
    clean.revision_history.clear();
    clean.title = clean.title.trim().to_string();
    clean.part_number = clean.part_number.trim().to_string();
    clean.revision = clean.revision.trim().to_string();
    clean.author = clean.author.trim().to_string();
    clean.date_iso = clean.date_iso.trim().to_string();
    clean.surface_finish = clean.surface_finish.trim().to_string();
    clean.general_tolerance = clean.general_tolerance.trim().to_string();
    for m in &mut clean.manual_dimensions {
        m.tolerance_fit = m.tolerance_fit.trim().to_string();
        if m.associative.is_some() {
            // Canonicalize derived layout cache fields on 3D-associative dimensions so signing off
            // before or after `generate_drawing` produces the exact same content fingerprint while
            // still binding `m.associative`, `m.tolerance_fit`, `view_offsets_mm`, and `model_fingerprint`.
            m.x1_mm = 0.0;
            m.y1_mm = 0.0;
            m.x2_mm = 0.0;
            m.y2_mm = 0.0;
            m.text_x_mm = 0.0;
            m.text_y_mm = 0.0;
            m.value_text.clear();
            m.orphaned = false;
        } else {
            m.value_text = m.value_text.trim().to_string();
        }
    }
    let mut payload = String::with_capacity(1024);
    if let Ok(val) = crate::cache::canonical_serde::to_canonical_value(&(model_fingerprint, &clean))
    {
        crate::cache::write_canonical_json(&val, &mut payload);
    } else if let Ok(val) = serde_json::to_value((model_fingerprint, &clean)) {
        write_canonical_json_value(&val, &mut payload);
    }
    sha256_hex(payload.as_bytes())
}

/// Unmistakable watermark/header banner injected into explicit stale-draft exports (`ExplicitStaleDraft`).
pub const STALE_DRAFT_BANNER_TEXT: &str = "VERALTETER ENTWURF / STALE DRAFT — NICHT AKTUELL";

fn is_valid_sha256_hex(s: &str) -> bool {
    s.len() == 64 && s.bytes().all(|b| b.is_ascii_hexdigit())
}

fn canonical_json_sha256<T: Serialize>(value: &T) -> String {
    crate::evidence::ContentHash::from_json(value).0
}

/// Canonicalizes `DrawingDocument` for `drawing_config_sha256` computation so that pre-HLR input
/// config and post-HLR `DrawingOutput::config` yield the exact same hash while STILL binding all
/// sheet, orientation, views, sections, title, part_number, revision, surface_finish,
/// general_tolerance, manual/associative dimension specs, PMI, BOM, notes/template, and approval state.
fn canonicalize_drawing_config_for_identity(
    cfg: &DrawingDocument,
    doc_name: &str,
    default_part_number: &str,
) -> DrawingDocument {
    let mut clean = cfg.clone();
    clean.title = if clean.title.trim().is_empty() {
        doc_name.trim().to_string()
    } else {
        clean.title.trim().to_string()
    };
    clean.part_number = if clean.part_number.trim().is_empty() {
        default_part_number.trim().to_string()
    } else {
        clean.part_number.trim().to_string()
    };
    clean.revision = clean.revision.trim().to_string();
    clean.author = clean.author.trim().to_string();
    clean.date_iso = clean.date_iso.trim().to_string();
    clean.surface_finish = clean.surface_finish.trim().to_string();
    clean.general_tolerance = clean.general_tolerance.trim().to_string();
    for m in &mut clean.manual_dimensions {
        m.tolerance_fit = m.tolerance_fit.trim().to_string();
        if m.associative.is_some() {
            m.x1_mm = 0.0;
            m.y1_mm = 0.0;
            m.x2_mm = 0.0;
            m.y2_mm = 0.0;
            m.text_x_mm = 0.0;
            m.text_y_mm = 0.0;
            m.value_text.clear();
            m.orphaned = false;
        } else {
            m.value_text = m.value_text.trim().to_string();
        }
    }
    clean
}

/// Leading immutable composite identity binding a generated 2D technical drawing to its exact
/// source CAD document revision, analytical B-Rep solid, part model fingerprint, drawing
/// configuration (including title/revision/views/sheet/manual dims/BOM/approval state), PMI, and BOM.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DrawingStateIdentity {
    pub doc_name: String,
    pub model_revision_sha256: String,
    pub brep_solid_sha256: String,
    pub part_model_fingerprint: String,
    pub drawing_config_sha256: String,
    pub pmi_sha256: String,
    pub bom_sha256: String,
    pub combined_identity_sha256: String,
    /// Effective authoritative material provenance status at identity capture time.
    #[serde(default)]
    pub material_status: crate::MaterialAssignmentStatus,
    /// `true` iff material provenance is verified and free of linked external CAD source drift.
    #[serde(default = "default_ref_true")]
    pub material_verified: bool,
    /// `true` iff any active linked external CAD source drifted from its cryptographic binding.
    #[serde(default)]
    pub linked_source_drift_detected: bool,
    /// Optional drift diagnostic when `linked_source_drift_detected` is `true`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linked_source_drift_reason: Option<String>,
}

impl DrawingStateIdentity {
    /// Computes the authoritative composite `DrawingStateIdentity` for a part document & solid.
    pub fn for_part(
        part_doc: &PartDocument,
        solid: Option<&BrepSolid>,
        mesh: &RenderMesh,
        mass_props: &MassProperties,
        mass_grams: f64,
        config: &DrawingDocument,
    ) -> Self {
        compute_drawing_state_identity(part_doc, solid, mesh, mass_props, mass_grams, config)
    }

    /// Returns a 12-character hex prefix of `combined_identity_sha256` for compact display.
    pub fn short_id(&self) -> String {
        self.combined_identity_sha256.chars().take(12).collect()
    }

    /// Returns `true` iff `brep_solid_sha256` holds a valid 64-hex canonical B-Rep SHA-256 digest.
    pub fn is_valid_brep(&self) -> bool {
        is_valid_sha256_hex(&self.brep_solid_sha256)
    }

    /// Returns `true` iff material provenance is verified and free of linked external CAD drift.
    pub const fn is_material_verified(&self) -> bool {
        self.material_verified
            && self.material_status.is_verified()
            && !self.linked_source_drift_detected
    }

    fn recompute_combined_sha256(&self) -> String {
        canonical_json_sha256(&(
            &self.doc_name,
            &self.model_revision_sha256,
            &self.brep_solid_sha256,
            &self.part_model_fingerprint,
            &self.drawing_config_sha256,
            &self.pmi_sha256,
            &self.bom_sha256,
            self.material_status,
            self.material_verified,
            self.linked_source_drift_detected,
        ))
    }
}

/// Computes the authoritative immutable composite [`DrawingStateIdentity`] binding `part_doc`,
/// `solid` (`canonical_brep_sha256`), `mesh`, `mass_props`, `mass_grams`, and `config`.
pub fn compute_drawing_state_identity(
    part_doc: &PartDocument,
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    mass_grams: f64,
    config: &DrawingDocument,
) -> DrawingStateIdentity {
    let default_pn = DrawingDocument::for_part(part_doc).part_number;
    let cfg_norm = canonicalize_drawing_config_for_identity(config, &part_doc.name, &default_pn);
    let doc_name = part_doc.name.clone();
    let model_revision_sha256 = crate::evidence::ContentHash::from_json(part_doc).0;
    let brep_solid_sha256 = match solid {
        Some(s) => match s.canonical_brep_sha256() {
            Ok(sha) => sha,
            Err(_) => "BREP_UNAVAILABLE".to_string(),
        },
        None => "BREP_MISSING".to_string(),
    };
    let part_model_fingerprint = compute_part_model_fingerprint(part_doc, solid, mass_props, mesh);
    let drawing_config_sha256 = canonical_json_sha256(&cfg_norm);
    let pmi_sha256 = canonical_json_sha256(&(
        &part_doc.pmi_datums,
        &part_doc.pmi_gdt,
        &part_doc.pmi_dimensions,
        &part_doc.pmi_tolerance_bindings,
        &part_doc.pmi_datum_scopes,
        &part_doc.pmi_gdt_scopes,
        &part_doc.pmi_gdt_modifiers,
        &part_doc.pmi_unsupported_or_complex,
        &cfg_norm.datum_tags,
        &cfg_norm.gdt_callouts,
    ));
    let empty_reports = std::collections::HashMap::new();
    let link_audit = part_doc.audit_linked_cad_sources_from_parts(Some((
        solid.is_some(),
        *mass_props,
        &empty_reports,
    )));
    let material_verified =
        part_doc.has_verified_material() && link_audit.effective_material_verified;
    let material_status = if material_verified {
        link_audit.effective_material_status
    } else {
        crate::MaterialAssignmentStatus::UnassignedUnknown
    };
    let linked_source_drift_detected = link_audit.drift_detected;
    let linked_source_drift_reason = link_audit.drift_reason.clone();
    let linked_sidecar_shas: Vec<(u32, bool, Option<String>)> = link_audit
        .entries
        .iter()
        .map(|e| {
            (
                e.feature_id,
                e.live_sidecar_present,
                e.live_sidecar_sha256.clone(),
            )
        })
        .collect();
    let mass_str = if material_verified {
        format!(
            "{:.6}",
            if mass_grams.is_finite() {
                mass_grams
            } else {
                0.0
            }
        )
    } else {
        "UNVERIFIED".to_string()
    };
    let effective_mat_label = if material_verified {
        part_doc.material_display_name()
    } else {
        "UNASSIGNED / UNBEKANNT (Werkstoff nicht verifiziert)"
    };
    let bom_sha256 = canonical_json_sha256(&(
        &cfg_norm.bom_items,
        part_doc.material,
        effective_mat_label,
        material_status,
        material_verified,
        linked_source_drift_detected,
        &link_audit.detected_live_source_sha256,
        &linked_sidecar_shas,
        &mass_str,
        &cfg_norm.part_number,
    ));
    let mut id = DrawingStateIdentity {
        doc_name,
        model_revision_sha256,
        brep_solid_sha256,
        part_model_fingerprint,
        drawing_config_sha256,
        pmi_sha256,
        bom_sha256,
        combined_identity_sha256: String::new(),
        material_status,
        material_verified,
        linked_source_drift_detected,
        linked_source_drift_reason,
    };
    id.combined_identity_sha256 = id.recompute_combined_sha256();
    id
}

fn compute_assembly_model_fingerprint(
    asm_name: &str,
    asm_out: &AssemblyBuildOutput,
    solid: Option<&BrepSolid>,
    volume_mm3: f64,
) -> String {
    let mut fp_payload = String::with_capacity(2048);
    let total_mass_tag = match asm_out.verified_total_mass_grams {
        Some(m) if asm_out.all_materials_verified && m.is_finite() => format!("{m:.4}"),
        _ => "UNVERIFIED".to_string(),
    };
    let _ = write!(
        fp_payload,
        "ASM:{asm_name}|mat_ver:{}|mass:{total_mass_tag}|vol:{:.4}",
        asm_out.all_materials_verified, volume_mm3
    );
    if let Some(s) = solid {
        fp_payload.push_str("|BREP:");
        match s.canonical_brep_sha256() {
            Ok(brep_sha) => fp_payload.push_str(&brep_sha),
            Err(_) => fp_payload.push_str("BREP_ERR"),
        }
    } else {
        fp_payload.push_str("|BREP:NONE");
    }
    for c in &asm_out.components {
        let _ = write!(
            fp_payload,
            "|COMP:{}:{}:{:.3},{:.3},{:.3}:{:.3},{:.3},{:.3}:{}:{}:{:.3}",
            c.id,
            c.part_number,
            c.translation_mm[0],
            c.translation_mm[1],
            c.translation_mm[2],
            c.rotation_deg[0],
            c.rotation_deg[1],
            c.rotation_deg[2],
            c.material_status.as_str(),
            c.source_drift_detected,
            c.verified_mass_grams.unwrap_or(-1.0)
        );
    }
    for b in &asm_out.bom {
        let _ = write!(
            fp_payload,
            "|BOM:{}:{}:{}:{}:{}:{}:{}:{}:{:.3}",
            b.item_no,
            b.part_number,
            b.name,
            b.material,
            b.quantity,
            b.material_status.as_str(),
            b.mass_verified,
            b.source_drift_detected,
            b.verified_mass_grams.unwrap_or(-1.0)
        );
    }
    sha256_hex(fp_payload.as_bytes())
}

/// Computes the authoritative immutable composite [`DrawingStateIdentity`] for an assembly drawing.
pub fn compute_assembly_drawing_state_identity(
    asm_name: &str,
    asm_out: &AssemblyBuildOutput,
    solid: Option<&BrepSolid>,
    config: &DrawingDocument,
) -> DrawingStateIdentity {
    let dummy = PartDocument::empty(asm_name);
    let default_pn = DrawingDocument::for_part(&dummy).part_number;
    let mut cfg_with_bom = config.clone();
    cfg_with_bom.title = asm_name.to_string();
    cfg_with_bom.bom_items = asm_out.bom.clone();
    if cfg_with_bom.exploded {
        cfg_with_bom.include_section_view = false;
    }
    let cfg_norm = canonicalize_drawing_config_for_identity(&cfg_with_bom, asm_name, &default_pn);
    let volume_mm3 = solid.map(|s| s.mass_properties().volume_mm3).unwrap_or(0.0);
    let brep_solid_sha256 = match solid {
        Some(s) => match s.canonical_brep_sha256() {
            Ok(sha) => sha,
            Err(_) => "BREP_UNAVAILABLE".to_string(),
        },
        None => "BREP_MISSING".to_string(),
    };
    let part_model_fingerprint =
        compute_assembly_model_fingerprint(asm_name, asm_out, solid, volume_mm3);
    #[derive(Serialize)]
    struct AsmCompSummary<'a> {
        name: &'a str,
        part_number: &'a str,
        translation_mm: [f64; 3],
        rotation_deg: [f64; 3],
        material_status: crate::MaterialAssignmentStatus,
        verified_mass_grams: Option<f64>,
        source_drift_detected: bool,
    }
    let comp_summary: Vec<AsmCompSummary<'_>> = asm_out
        .components
        .iter()
        .map(|c| AsmCompSummary {
            name: c.name.as_str(),
            part_number: c.part_number.as_str(),
            translation_mm: c.translation_mm,
            rotation_deg: c.rotation_deg,
            material_status: c.material_status,
            verified_mass_grams: c.verified_mass_grams,
            source_drift_detected: c.source_drift_detected,
        })
        .collect();
    let any_drift = asm_out.has_any_material_source_drift();
    let material_verified = asm_out.all_materials_verified && !any_drift;
    let material_status = if !material_verified {
        crate::MaterialAssignmentStatus::UnassignedUnknown
    } else if let Some(first_part) = asm_out.component_parts.first() {
        if asm_out
            .component_parts
            .iter()
            .all(|p| p.material_status == first_part.material_status)
        {
            first_part.material_status
        } else {
            crate::MaterialAssignmentStatus::NativeDocumentAuthoritative
        }
    } else if let Some(first_bom) = asm_out.bom.first() {
        if asm_out
            .bom
            .iter()
            .all(|b| b.material_status == first_bom.material_status)
        {
            first_bom.material_status
        } else {
            crate::MaterialAssignmentStatus::NativeDocumentAuthoritative
        }
    } else {
        crate::MaterialAssignmentStatus::NativeDocumentAuthoritative
    };
    let drift_reason = if any_drift {
        let mut details: Vec<String> = asm_out
            .component_parts
            .iter()
            .filter(|p| p.source_drift_detected)
            .map(|p| {
                format!(
                    "{} ({}): {}",
                    p.name, p.leaf_id, p.material_provenance_detail
                )
            })
            .collect();
        if details.is_empty() {
            details = asm_out.unverified_material_components.clone();
        }
        Some(if details.is_empty() {
            "Verknuepfte externe CAD-Quelle in Baugruppe abgewichen".to_string()
        } else {
            details.join("; ")
        })
    } else {
        None
    };

    let mass_str = match asm_out.verified_total_mass_grams {
        Some(m) if material_verified && m.is_finite() => format!("{m:.6}"),
        _ => "UNVERIFIED".to_string(),
    };
    let model_revision_sha256 = canonical_json_sha256(&(
        asm_name,
        cfg_norm.exploded,
        &comp_summary,
        &asm_out.bom,
        material_verified,
        material_status.as_str(),
        &mass_str,
    ));
    let drawing_config_sha256 = canonical_json_sha256(&cfg_norm);
    let pmi_sha256 = canonical_json_sha256(&(&cfg_norm.datum_tags, &cfg_norm.gdt_callouts));
    let bom_sha256 = canonical_json_sha256(&(
        &asm_out.bom,
        &mass_str,
        material_verified,
        material_status.as_str(),
        &cfg_norm.part_number,
    ));
    let mut id = DrawingStateIdentity {
        doc_name: asm_name.to_string(),
        model_revision_sha256,
        brep_solid_sha256,
        part_model_fingerprint,
        drawing_config_sha256,
        pmi_sha256,
        bom_sha256,
        combined_identity_sha256: String::new(),
        material_status,
        material_verified,
        linked_source_drift_detected: any_drift,
        linked_source_drift_reason: drift_reason,
    };
    id.combined_identity_sha256 = id.recompute_combined_sha256();
    id
}

/// Specific cause explaining why a cached [`DrawingOutput`] is stale or blocked from regular export.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub enum DrawingDriftCause {
    DocumentSwitched,
    ModelGeometryChanged,
    BrepChanged,
    DrawingConfigChanged,
    PmiOrBomChanged,
    MissingSourceIdentity,
    IncompleteOrAmbiguousAssociation(String),
}

impl DrawingDriftCause {
    pub fn label_de(&self) -> String {
        match self {
            DrawingDriftCause::DocumentSwitched => "Dokument gewechselt".to_string(),
            DrawingDriftCause::ModelGeometryChanged => "3D-Modellgeometrie geaendert".to_string(),
            DrawingDriftCause::BrepChanged => "3D-B-Rep-Koerper geaendert".to_string(),
            DrawingDriftCause::DrawingConfigChanged => {
                "Zeichnungskonfiguration / Schriftfeld / Freigabestatus geaendert".to_string()
            }
            DrawingDriftCause::PmiOrBomChanged => {
                "PMI / GD&T / Werkstoff / Stueckliste geaendert".to_string()
            }
            DrawingDriftCause::MissingSourceIdentity => {
                "Quell-Identitaet der Zeichnung fehlt (Altstand / unverifiziert)".to_string()
            }
            DrawingDriftCause::IncompleteOrAmbiguousAssociation(detail) => {
                format!("Unvollstaendige oder mehrdeutige Assoziativitaet: {detail}")
            }
        }
    }
}

/// Result of comparing a generated [`DrawingOutput`] against the live [`DrawingStateIdentity`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DrawingFreshnessReport {
    /// `true` iff the drawing matches the live document, B-Rep, configuration, PMI, and BOM
    /// (with valid `source_identity` and valid live B-Rep).
    pub is_current: bool,
    /// `true` iff `is_current` AND zero incomplete/ambiguous associative bindings exist.
    pub is_exportable_regular: bool,
    pub causes: Vec<DrawingDriftCause>,
    pub summary_de: String,
}

/// Evaluates fail-closed whether `drw` is synchronized with `live_identity` and safe for regular export.
pub fn evaluate_drawing_freshness(
    drw: &DrawingOutput,
    live_identity: &DrawingStateIdentity,
) -> DrawingFreshnessReport {
    let mut causes: Vec<DrawingDriftCause> = Vec::new();
    let mut has_identity_drift = false;

    if !live_identity.is_valid_brep() {
        has_identity_drift = true;
        causes.push(DrawingDriftCause::IncompleteOrAmbiguousAssociation(
            "Kein gueltiger 3D-B-Rep-Koerper im aktiven Modellzustand".to_string(),
        ));
    }

    match drw.source_identity.as_ref() {
        None => {
            has_identity_drift = true;
            causes.push(DrawingDriftCause::MissingSourceIdentity);
        }
        Some(src) => {
            if !src.is_valid_brep() {
                has_identity_drift = true;
                causes.push(DrawingDriftCause::IncompleteOrAmbiguousAssociation(
                    "Zeichnung enthaelt keine gueltige 3D-B-Rep-Identitaet".to_string(),
                ));
            }
            if src.doc_name != live_identity.doc_name {
                has_identity_drift = true;
                causes.push(DrawingDriftCause::DocumentSwitched);
            }
            if src.model_revision_sha256 != live_identity.model_revision_sha256
                || src.part_model_fingerprint != live_identity.part_model_fingerprint
            {
                has_identity_drift = true;
                causes.push(DrawingDriftCause::ModelGeometryChanged);
            }
            if src.brep_solid_sha256 != live_identity.brep_solid_sha256 {
                has_identity_drift = true;
                causes.push(DrawingDriftCause::BrepChanged);
            }
            if src.drawing_config_sha256 != live_identity.drawing_config_sha256 {
                has_identity_drift = true;
                causes.push(DrawingDriftCause::DrawingConfigChanged);
            }
            if src.pmi_sha256 != live_identity.pmi_sha256
                || src.bom_sha256 != live_identity.bom_sha256
            {
                has_identity_drift = true;
                causes.push(DrawingDriftCause::PmiOrBomChanged);
            }
            if src.combined_identity_sha256 != src.recompute_combined_sha256() {
                has_identity_drift = true;
                causes.push(DrawingDriftCause::IncompleteOrAmbiguousAssociation(
                    "Manipulierte oder inkonsistente Zeichnungs-Identitaet (combined_identity_sha256)"
                        .to_string(),
                ));
            } else if !has_identity_drift
                && src.combined_identity_sha256 != live_identity.combined_identity_sha256
            {
                has_identity_drift = true;
                causes.push(DrawingDriftCause::DrawingConfigChanged);
            }
            if drw.model_fingerprint != src.part_model_fingerprint {
                has_identity_drift = true;
                causes.push(DrawingDriftCause::IncompleteOrAmbiguousAssociation(
                    "Inkonsistenter Modell-Fingerprint auf DrawingOutput".to_string(),
                ));
            }
        }
    }

    if drw.views.is_empty() {
        causes.push(DrawingDriftCause::IncompleteOrAmbiguousAssociation(
            "Zeichnung enthaelt keine projizierten HLR-Ansichten".to_string(),
        ));
    }

    for issue in &drw.association_issues {
        causes.push(DrawingDriftCause::IncompleteOrAmbiguousAssociation(
            issue.clone(),
        ));
    }

    for m in &drw.config.manual_dimensions {
        if m.orphaned {
            let needle = format!("#{}", m.id);
            let already = drw.association_issues.iter().any(|s| s.contains(&needle));
            if !already {
                causes.push(DrawingDriftCause::IncompleteOrAmbiguousAssociation(
                    format!(
                        "Assoziative Bemasung #{} ('{}') ist verwaist",
                        m.id,
                        m.formatted_label()
                    ),
                ));
            }
        }
    }

    let is_current = !has_identity_drift;
    let is_exportable_regular = is_current && causes.is_empty();
    let summary_de = if is_exportable_regular {
        format!(
            "Aktuell (ID {} | B-Rep, Modell, Konfiguration, PMI & Stueckliste synchron)",
            live_identity.short_id()
        )
    } else {
        let prefix = if !is_current {
            "VERALTET"
        } else {
            "BLOCKIERT (Assoziativitaet)"
        };
        let parts: Vec<String> = causes.iter().map(DrawingDriftCause::label_de).collect();
        format!("{prefix}: {}", parts.join(" | "))
    };

    DrawingFreshnessReport {
        is_current,
        is_exportable_regular,
        causes,
        summary_de,
    }
}

/// Supported file formats for atomic technical drawing export.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DrawingExportFormat {
    Svg,
    Pdf,
    Dxf,
}

impl DrawingExportFormat {
    pub fn extension(self) -> &'static str {
        match self {
            DrawingExportFormat::Svg => "svg",
            DrawingExportFormat::Pdf => "pdf",
            DrawingExportFormat::Dxf => "dxf",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            DrawingExportFormat::Svg => "SVG",
            DrawingExportFormat::Pdf => "PDF",
            DrawingExportFormat::Dxf => "DXF",
        }
    }
}

/// Freshness enforcement policy for [`export_drawing_file_atomic`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum DrawingExportPolicy {
    /// Standard production export: fails closed BEFORE touching disk whenever the drawing is
    /// stale or carries any incomplete/ambiguous association issue.
    #[default]
    CurrentOnly,
    /// Explicit conscious opt-in for exporting a stale preview draft with an unmistakable
    /// `"VERALTETER ENTWURF / STALE DRAFT — NICHT AKTUELL"` banner & watermark across SVG/PDF/DXF.
    ExplicitStaleDraft,
}

/// Verified audit receipt returned upon successful atomic drawing export.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DrawingExportReceipt {
    pub path: std::path::PathBuf,
    pub format: DrawingExportFormat,
    pub bytes_written: usize,
    pub sha256: String,
    pub identity_sha256: String,
    pub is_stale_draft: bool,
}

/// Platform-safe atomic file write:
/// - Rejects empty paths, symlinks, directory targets, and missing/non-directory parents cleanly.
/// - Creates an exclusive (`create_new`) sibling temporary file in `path.parent()`.
/// - Writes all bytes, calls `flush()` + `sync_all()`, closes the handle, and atomically renames
///   over `path`, cleaning up the temp file on ANY write/sync/rename error so an existing target
///   file is NEVER corrupted or truncated.
fn write_bytes_atomic(path: &Path, data: &[u8]) -> Result<(), CoreError> {
    if path.as_os_str().is_empty() {
        return Err(CoreError::InvalidDocument(
            "Leerer Zielpfad fuer Zeichnungsexport".to_string(),
        ));
    }
    ensure_not_symlink(path).map_err(CoreError::InvalidDocument)?;
    if let Ok(meta) = std::fs::symlink_metadata(path) {
        if meta.is_dir() {
            return Err(CoreError::Io(std::io::Error::new(
                std::io::ErrorKind::InvalidInput,
                format!("Zielpfad '{}' ist ein Verzeichnis", path.display()),
            )));
        }
    }
    let parent = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p,
        _ => Path::new("."),
    };
    let parent_meta = std::fs::metadata(parent).map_err(|e| {
        CoreError::Io(std::io::Error::new(
            e.kind(),
            format!(
                "Zielverzeichnis '{}' existiert nicht oder ist nicht zugaenglich: {e}",
                parent.display()
            ),
        ))
    })?;
    if !parent_meta.is_dir() {
        return Err(CoreError::Io(std::io::Error::new(
            std::io::ErrorKind::NotFound,
            format!(
                "Uebergeordneter Pfad '{}' ist kein Verzeichnis",
                parent.display()
            ),
        )));
    }
    let stem = path
        .file_name()
        .and_then(|n| n.to_str())
        .filter(|s| !s.is_empty())
        .unwrap_or("drawing_export");

    static EXPORT_TMP_COUNTER: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let pid = std::process::id();
    let mut opened: Option<(std::path::PathBuf, std::fs::File)> = None;
    let mut last_err: Option<std::io::Error> = None;
    for attempt in 0..64u32 {
        let seq = EXPORT_TMP_COUNTER.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        let candidate = parent.join(format!(".{stem}.{pid}.{seq}.{attempt}.tmp"));
        match std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(&candidate)
        {
            Ok(file) => {
                opened = Some((candidate, file));
                break;
            }
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => {
                last_err = Some(e);
            }
            Err(e) => return Err(e.into()),
        }
    }
    let Some((tmp_path, mut file)) = opened else {
        return Err(last_err
            .unwrap_or_else(|| {
                std::io::Error::new(
                    std::io::ErrorKind::AlreadyExists,
                    "Konnte keine exklusive temporaere Exportdatei anlegen",
                )
            })
            .into());
    };

    let write_res: std::io::Result<()> = (|| {
        use std::io::Write as _;
        file.write_all(data)?;
        file.flush()?;
        file.sync_all()?;
        Ok(())
    })();
    drop(file);
    if let Err(e) = write_res {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(e.into());
    }

    if let Err(e) = std::fs::rename(&tmp_path, path) {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(e.into());
    }
    #[cfg(unix)]
    if let Ok(dir_handle) = std::fs::File::open(parent) {
        let _ = dir_handle.sync_all();
    }
    Ok(())
}

/// Atomically exports a technical drawing (`SVG`, `PDF`, or `DXF`) with fail-closed freshness
/// enforcement and zero risk of corrupting an existing target file on error.
///
/// - [`DrawingExportPolicy::CurrentOnly`]: evaluates [`evaluate_drawing_freshness`]; returns
///   `Err(CoreError::InvalidDocument(...))` BEFORE touching or creating `path` whenever the
///   drawing is stale or has incomplete/ambiguous associative bindings.
/// - [`DrawingExportPolicy::ExplicitStaleDraft`]: embeds an unmistakable visible
///   `"VERALTETER ENTWURF / STALE DRAFT — NICHT AKTUELL"` banner & watermark in the exported
///   SVG, PDF, or DXF payload and marks `receipt.is_stale_draft = true`.
pub fn export_drawing_file_atomic(
    drw: &DrawingOutput,
    live_identity: &DrawingStateIdentity,
    format: DrawingExportFormat,
    policy: DrawingExportPolicy,
    path: &Path,
) -> Result<DrawingExportReceipt, CoreError> {
    let freshness = evaluate_drawing_freshness(drw, live_identity);
    let is_stale_draft = match policy {
        DrawingExportPolicy::CurrentOnly => {
            if !freshness.is_exportable_regular {
                return Err(CoreError::InvalidDocument(format!(
                    "{}-Export blockiert (Zeichnung nicht aktuell/assoziativ): {}",
                    format.label(),
                    freshness.summary_de
                )));
            }
            false
        }
        DrawingExportPolicy::ExplicitStaleDraft => true,
    };

    let stale_detail = if is_stale_draft {
        Some(freshness.summary_de.as_str())
    } else {
        None
    };

    let bytes: Vec<u8> = match format {
        DrawingExportFormat::Svg => {
            render_drawing_svg_with_stale_banner(drw, stale_detail).into_bytes()
        }
        DrawingExportFormat::Pdf => export_drawing_pdf_with_stale_banner(drw, stale_detail),
        DrawingExportFormat::Dxf => {
            export_drawing_dxf_with_stale_banner(drw, stale_detail).into_bytes()
        }
    };

    write_bytes_atomic(path, &bytes)?;

    let sha256 = sha256_hex(&bytes);
    let identity_sha256 = if is_stale_draft {
        drw.source_identity
            .as_ref()
            .map(|s| s.combined_identity_sha256.clone())
            .unwrap_or_else(|| drw.content_fingerprint.clone())
    } else {
        live_identity.combined_identity_sha256.clone()
    };

    Ok(DrawingExportReceipt {
        path: path.to_path_buf(),
        format,
        bytes_written: bytes.len(),
        sha256,
        identity_sha256,
        is_stale_draft,
    })
}

/// Checks associative integrity across B-Rep solid, HLR views, associative dimensions, and PMI
/// bindings, returning fail-closed issues whenever any required binding is incomplete or ambiguous.
fn collect_drawing_association_issues(
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    cfg: &DrawingDocument,
    views: &[DrawingViewSheet],
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
) -> Vec<String> {
    let mut issues = Vec::new();
    match solid {
        None => issues.push("Kein 3D-B-Rep-Koerper fuer Zeichnungsableitung vorhanden".to_string()),
        Some(s) => {
            if s.canonical_brep_sha256().is_err() {
                issues.push(
                    "Kanonische B-Rep-SHA-256-Identitaet des 3D-Koerpers konnte nicht berechnet werden"
                        .to_string(),
                );
            }
        }
    }
    if !mass_props.volume_mm3.is_finite() || mass_props.volume_mm3 <= 0.0 {
        issues.push("3D-Volumen ist ungueltig oder leer (<= 0 mm^3)".to_string());
    }
    if views.is_empty() || views.iter().all(|v| v.hlr.visible.is_empty()) {
        issues.push("HLR-Projektion erzeugte keine sichtbaren Ansichten".to_string());
    }

    for dim in &cfg.manual_dimensions {
        if dim.orphaned {
            issues.push(format!(
                "Assoziative Bemasung #{} ('{}') konnte nicht eindeutig am 3D-B-Rep aufgeloest werden (verwaist)",
                dim.id,
                dim.formatted_label()
            ));
        } else if dim.associative.is_none() {
            if let Some(ref key) = dim.tnp_face_key {
                if let Some(reg) = tnp_registry.filter(|r| !r.face_id_to_key.is_empty()) {
                    match reg
                        .resolve_face_with_policy(key, crate::tnp::TnpResolutionPolicy::ExactOne)
                    {
                        crate::tnp::TnpResolutionOutcome::Resolved(ids) if ids.len() == 1 => {
                            if !mesh.faces.iter().any(|f| f.id == ids[0]) {
                                issues.push(format!(
                                    "Manuelle Bemasung #{} TNP-Flaeche F#{} fehlt im Mesh",
                                    dim.id, ids[0]
                                ));
                            }
                        }
                        crate::tnp::TnpResolutionOutcome::AmbiguousSplit(ids) => {
                            issues.push(format!(
                                "Manuelle Bemasung #{} hat mehrdeutige TNP-Flaechenbindung ({} Kandidaten)",
                                dim.id,
                                ids.len()
                            ));
                        }
                        _ => {
                            issues.push(format!(
                                "Manuelle Bemasung #{} TNP-Flaechenbindung nicht aufloesbar",
                                dim.id
                            ));
                        }
                    }
                }
            }
        }
    }

    for d in &cfg.datum_tags {
        let lbl = if d.letter.trim().is_empty() {
            "?"
        } else {
            d.letter.trim()
        };
        let mut resolved_fid: Option<u32> = None;
        if let Some(ref key) = d.tnp_face_key {
            if let Some(reg) = tnp_registry.filter(|r| !r.face_id_to_key.is_empty()) {
                match reg.resolve_face_with_policy(key, crate::tnp::TnpResolutionPolicy::ExactOne) {
                    crate::tnp::TnpResolutionOutcome::Resolved(ids) if ids.len() == 1 => {
                        resolved_fid = Some(ids[0]);
                    }
                    crate::tnp::TnpResolutionOutcome::AmbiguousSplit(ids) => {
                        issues.push(format!(
                            "Bezugszeichen '{lbl}' hat mehrdeutige TNP-Flaechenbindung ({} Kandidaten)",
                            ids.len()
                        ));
                        continue;
                    }
                    _ => {
                        issues.push(format!(
                            "Bezugszeichen '{lbl}' TNP-Flaechenbindung konnte nicht aufgeloest werden"
                        ));
                        continue;
                    }
                }
            } else if d.target_face_id.is_none() {
                issues.push(format!(
                    "Bezugszeichen '{lbl}' besitzt TNP-Schluessel ohne aktive TNP-Registry"
                ));
                continue;
            }
        }
        if let Some(fid) = resolved_fid.or(d.target_face_id) {
            if let Some(face) = mesh.faces.iter().find(|f| f.id == fid) {
                if let Some(ref sig) = d.target_face_signature {
                    if sig.surface_type.is_some_and(|st| st != face.surface_type)
                        || sig.is_planar != face.is_planar
                        || sig.is_cylindrical != face.is_cylindrical
                    {
                        issues.push(format!(
                            "Bezugszeichen '{lbl}' Signatur widerspricht gebundener Flaeche F#{fid}"
                        ));
                    }
                }
            } else {
                issues.push(format!(
                    "Bezugszeichen '{lbl}' verweist auf nicht vorhandene B-Rep-Flaeche F#{fid}"
                ));
            }
        }
    }

    for g in &cfg.gdt_callouts {
        let lbl = format!(
            "{} {:.3} ({})",
            g.symbol.ascii_code(),
            g.tolerance_mm,
            g.datum
        );
        let mut resolved_fid: Option<u32> = None;
        if let Some(ref key) = g.tnp_face_key {
            if let Some(reg) = tnp_registry.filter(|r| !r.face_id_to_key.is_empty()) {
                match reg.resolve_face_with_policy(key, crate::tnp::TnpResolutionPolicy::ExactOne) {
                    crate::tnp::TnpResolutionOutcome::Resolved(ids) if ids.len() == 1 => {
                        resolved_fid = Some(ids[0]);
                    }
                    crate::tnp::TnpResolutionOutcome::AmbiguousSplit(ids) => {
                        issues.push(format!(
                            "GD&T '{lbl}' hat mehrdeutige TNP-Flaechenbindung ({} Kandidaten)",
                            ids.len()
                        ));
                        continue;
                    }
                    _ => {
                        issues.push(format!(
                            "GD&T '{lbl}' TNP-Flaechenbindung konnte nicht aufgeloest werden"
                        ));
                        continue;
                    }
                }
            } else if g.target_face_id.is_none() {
                issues.push(format!(
                    "GD&T '{lbl}' besitzt TNP-Schluessel ohne aktive TNP-Registry"
                ));
                continue;
            }
        }
        if let Some(fid) = resolved_fid.or(g.target_face_id) {
            if let Some(face) = mesh.faces.iter().find(|f| f.id == fid) {
                if !gdt_surface_compatible(g.symbol, face) {
                    issues.push(format!(
                        "GD&T '{lbl}' ist mit Oberflaechentyp {:?} von Flaeche F#{fid} inkompatibel",
                        face.surface_type
                    ));
                } else if let Some(ref sig) = g.target_face_signature {
                    if sig.surface_type.is_some_and(|st| st != face.surface_type)
                        || sig.is_planar != face.is_planar
                        || sig.is_cylindrical != face.is_cylindrical
                    {
                        issues.push(format!(
                            "GD&T '{lbl}' Signatur widerspricht gebundener Flaeche F#{fid}"
                        ));
                    }
                }
            } else {
                issues.push(format!(
                    "GD&T '{lbl}' verweist auf nicht vorhandene B-Rep-Flaeche F#{fid}"
                ));
            }
        }
    }

    issues
}

/// Compact machine- and human-readable model identity footer line emitted across SVG, PDF, and DXF.
fn drawing_identity_metadata_line(drw: &DrawingOutput) -> Option<String> {
    if let Some(ref id) = drw.source_identity {
        let id_short: String = id.combined_identity_sha256.chars().take(16).collect();
        let brep_short: String = id.brep_solid_sha256.chars().take(16).collect();
        let mod_short: String = id.part_model_fingerprint.chars().take(16).collect();
        Some(format!(
            "ID:{id_short} | BREP:{brep_short} | MOD:{mod_short} | Einheit: mm"
        ))
    } else if !drw.model_fingerprint.is_empty() {
        let mod_short: String = drw.model_fingerprint.chars().take(16).collect();
        let cfg_short: String = drw.content_fingerprint.chars().take(16).collect();
        Some(format!("MOD:{mod_short} | CFG:{cfg_short} | Einheit: mm"))
    } else {
        None
    }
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
    /// Drawing creation/display date in ISO-8601 `YYYY-MM-DD` format (defaults to today's local system date).
    #[serde(default = "current_local_date_iso")]
    pub date_iso: String,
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
            date_iso: current_local_date_iso(),
            sheet_size: SheetSize::A4Landscape,
            orientation: SheetOrientation::Landscape,
            sheets: Vec::new(),
            detail_views: Vec::new(),
            auxiliary_views: Vec::new(),
            offset_sections: Vec::new(),
            broken_views: Vec::new(),
            show_hole_table: true,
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
    /// has a valid calendar date, matches the current revision, has zero orphaned associative
    /// dimensions, AND matches the immutable SHA-256 fingerprint of BOTH the source 3D model
    /// and the current drawing configuration. Otherwise returns a descriptive invalidation reason.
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
        if self.title.trim().is_empty()
            || self.part_number.trim().is_empty()
            || self.revision.trim().is_empty()
        {
            return Some("Schriftfeld-Pflichtangaben (Titel/Art.-Nr./Rev.) fehlen".into());
        }
        if sign.revision.trim() != self.revision.trim() {
            return Some(format!(
                "Revisionsstand geaendert (Freigabe gilt fuer Rev. '{}', aktuell Rev. '{}')",
                sign.revision, self.revision
            ));
        }
        if current_model_fingerprint.trim().len() < 16
            || sign.model_fingerprint.trim().len() < 16
            || sign.model_fingerprint != current_model_fingerprint
        {
            return Some("3D-Modell nach Freigabe geaendert - Neupruefung erforderlich".into());
        }
        if self.manual_dimensions.iter().any(|m| m.orphaned) {
            return Some(
                "Verwaiste assoziative Bemasung vorhanden - Neupruefung erforderlich".into(),
            );
        }
        let expected_fp = compute_drawing_fingerprint(self, current_model_fingerprint);
        if sign.content_fingerprint.trim().len() < 16 || sign.content_fingerprint != expected_fp {
            return Some(
                "Zeichnung (Masse/Toleranzen/GD&T/Kopfdaten) nach Freigabe geaendert".into(),
            );
        }
        None
    }

    /// Evaluates approval validity directly against the full composite [`DrawingStateIdentity`],
    /// binding B-Rep, document revision, model fingerprint, drawing config, PMI, BOM, verified
    /// material provenance, and linked external CAD source integrity.
    pub fn approval_invalidation_reason_for_identity(
        &self,
        live_identity: &DrawingStateIdentity,
    ) -> Option<String> {
        if !live_identity.is_valid_brep() {
            return Some("Kein gueltiger 3D-B-Rep-Koerper fuer Freigabepruefung vorhanden".into());
        }
        if live_identity.linked_source_drift_detected {
            let detail = live_identity
                .linked_source_drift_reason
                .as_deref()
                .unwrap_or("Verknuepfte externe CAD-Quelle weicht von der Werkstoffprovenienz ab");
            return Some(format!(
                "Fertigungsfreigabe ungueltig: Verknuepfte externe CAD-Werkstoffprovenienz veraltet/abgewichen ({detail}) - explizite Neukonfirmation erforderlich"
            ));
        }
        if !live_identity.is_material_verified() {
            return Some(
                "Fertigungsfreigabe ungueltig: Werkstoff nicht verifiziert (MaterialAssignmentStatus::UnassignedUnknown) - explizite Werkstoffzuweisung erforderlich"
                    .into(),
            );
        }
        if let Some(reason) =
            self.approval_invalidation_reason(&live_identity.part_model_fingerprint)
        {
            return Some(reason);
        }
        if let Some(ref sign) = self.approval {
            if let Some(ref signed_brep) = sign.brep_solid_sha256 {
                if signed_brep != &live_identity.brep_solid_sha256 {
                    return Some(
                        "3D-B-Rep-Koerper nach Freigabe geaendert - Neupruefung erforderlich"
                            .into(),
                    );
                }
            }
            if let Some(ref signed_pmi) = sign.pmi_sha256 {
                if signed_pmi != &live_identity.pmi_sha256 {
                    return Some(
                        "PMI / GD&T nach Freigabe geaendert - Neupruefung erforderlich".into(),
                    );
                }
            }
            if let Some(ref signed_bom) = sign.bom_sha256 {
                if signed_bom != &live_identity.bom_sha256 {
                    return Some(
                        "Werkstoff / Masse / Stueckliste nach Freigabe geaendert - Neupruefung erforderlich"
                            .into(),
                    );
                }
            }
        }
        None
    }

    /// Returns true ONLY when a complete, validated sign-off matches the exact current model & drawing fingerprint.
    pub fn is_approved_for_state(&self, current_model_fingerprint: &str) -> bool {
        self.approval_invalidation_reason(current_model_fingerprint)
            .is_none()
    }

    /// Returns true ONLY when a complete, validated sign-off matches the live composite [`DrawingStateIdentity`].
    pub fn is_approved_for_identity(&self, live_identity: &DrawingStateIdentity) -> bool {
        self.approval_invalidation_reason_for_identity(live_identity)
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
        if self.manual_dimensions.iter().any(|m| m.orphaned) {
            errs.push(
                "Verwaiste assoziative Bemasung vorhanden - vor Freigabe neu zuordnen".into(),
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
            brep_solid_sha256: None,
            pmi_sha256: None,
            bom_sha256: None,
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

    /// Records a manufacturing sign-off bound to the full composite [`DrawingStateIdentity`]
    /// (document revision, canonical B-Rep SHA-256, model fingerprint, drawing config, PMI, BOM,
    /// and verified material / linked external CAD source provenance). Fails closed whenever
    /// material is unverified (`UnassignedUnknown`) or any linked external CAD source drifted!
    pub fn approve_for_manufacturing_with_identity(
        &mut self,
        approver: &str,
        date_iso: &str,
        note: &str,
        checklist: DrawingApprovalChecklist,
        live_identity: &DrawingStateIdentity,
    ) -> Result<(), Vec<String>> {
        let mut pre_errs = Vec::new();
        if !live_identity.is_valid_brep() {
            pre_errs.push(
                "Kein gueltiger 3D-B-Rep-Koerper vorhanden (Zeichnung zuerst ableiten)".into(),
            );
        }
        if live_identity.linked_source_drift_detected {
            let detail = live_identity
                .linked_source_drift_reason
                .as_deref()
                .unwrap_or("Verknuepfte externe CAD-Quelle weicht von der Werkstoffprovenienz ab");
            pre_errs.push(format!(
                "Fertigungsfreigabe abgelehnt (fail-closed): Verknuepfte externe CAD-Quelle abgewichen/unbestaetigt ({detail}) - explizite Neukonfirmation erforderlich"
            ));
        } else if !live_identity.is_material_verified() {
            pre_errs.push(
                "Fertigungsfreigabe abgelehnt (fail-closed): Werkstoff nicht verifiziert (MaterialAssignmentStatus::UnassignedUnknown) - explizite Werkstoffzuweisung erforderlich"
                    .into(),
            );
        }
        if !pre_errs.is_empty() {
            return Err(pre_errs);
        }
        self.approve_for_manufacturing(
            approver,
            date_iso,
            note,
            checklist,
            &live_identity.part_model_fingerprint,
        )?;
        if let Some(ref mut sign) = self.approval {
            sign.brep_solid_sha256 = Some(live_identity.brep_solid_sha256.clone());
            sign.pmi_sha256 = Some(live_identity.pmi_sha256.clone());
            sign.bom_sha256 = Some(live_identity.bom_sha256.clone());
        }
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
    /// Returns the recommended ISO 216 sheet size for a part with bounding-box extents
    /// `bbox_mm = [dx_mm, dy_mm, dz_mm]` and `hole_count` bores (`A3Landscape` for parts
    /// larger than `110 mm` or with `> 8` holes, else `A4Landscape`).
    pub fn recommended_sheet_size_for_part(bbox_mm: [f64; 3], hole_count: usize) -> SheetSize {
        let max_dim = bbox_mm[0].abs().max(bbox_mm[1].abs()).max(bbox_mm[2].abs());
        if max_dim > 110.0 || hole_count > 8 {
            SheetSize::A3Landscape
        } else {
            SheetSize::A4Landscape
        }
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
            datum_tags: doc.pmi_datums.clone(),
            gdt_callouts: doc.pmi_gdt.clone(),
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
    /// `true` iff `self.mass_grams` originates from verified material provenance with zero
    /// linked external CAD source drift. When `false`, title blocks MUST display
    /// `"UNBEKANNT / N/A"` (NEVER literal `"0.0 g"`!).
    #[serde(default)]
    pub mass_verified: bool,
    /// Effective authoritative material provenance status captured at drawing generation time.
    #[serde(default)]
    pub material_status: crate::MaterialAssignmentStatus,
    /// `true` iff any active linked external CAD source drifted from its cryptographic binding.
    #[serde(default)]
    pub linked_source_drift_detected: bool,
    /// Optional human-readable drift diagnostic when `linked_source_drift_detected` is `true`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub linked_source_drift_reason: Option<String>,
    pub volume_cm3: f64,
    pub views: Vec<DrawingViewSheet>,
    #[serde(default)]
    pub section_contours: Vec<[f32; 4]>,
    pub dimensions: Vec<AutoDimension>,
    /// Authoritative engineering threads ONLY (`ExplicitFeature` | `Modeled3DHelix`), deduplicated
    /// across split cylinders. Rendered in SVG, PDF, DXF, hole table, STEP `THREAD:` comments, and
    /// PMI JSON `"threads"`.
    #[serde(default)]
    pub detected_threads: Vec<DetectedThread>,
    /// Unverified geometric diameter heuristic hints (`IsoCoreDrillMatch` / `IsoExternalNominalMatch`),
    /// strictly separated from authoritative threads — NEVER rendered as verified threads in
    /// manufacturing exports (SVG/PDF/DXF/hole table/STEP `THREAD:`/PMI JSON `"threads"`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub heuristic_thread_hints: Vec<DetectedThread>,
    /// Deduplicated separation between persistent Model PMI (`PartDocument::pmi_*`) and
    /// drawing-only annotations (`DrawingDocument::datum_tags`/`gdt_callouts`).
    #[serde(default)]
    pub pmi_partition: PmiAnnotationPartition,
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
    /// Immutable composite identity captured at generation time (document, B-Rep, config, PMI, BOM).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source_identity: Option<DrawingStateIdentity>,
    /// Persistent hydrated ISO 10303-242 / optimizer PMI dimensional tolerances carried from `PartDocument`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub pmi_dimensions: Vec<crate::step_validation::HydratedStepDimension>,
    /// Fail-closed associative integrity diagnostics (non-empty blocks regular export).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub association_issues: Vec<String>,
    pub svg: String,
}

impl DrawingOutput {
    /// Canonical title-block mass string shared across SVG, PDF, DXF, CLI, and Desktop UI:
    /// - Returns `"{:.1} g"` ONLY when `self.mass_verified && !self.linked_source_drift_detected`
    ///   and `self.mass_grams.is_finite() && self.mass_grams > 0.0` (e.g. `"559.1 g"`).
    /// - Returns `"UNBEKANNT / N/A"` whenever material is unverified (`UnassignedUnknown`) or
    ///   linked external CAD source drift is detected (NEVER literal `"0.0 g"`!).
    pub fn title_block_mass_display(&self) -> String {
        if self.mass_verified
            && !self.linked_source_drift_detected
            && self.mass_grams.is_finite()
            && self.mass_grams > 0.0
        {
            format!("{:.1} g", self.mass_grams)
        } else {
            "UNBEKANNT / N/A".to_string()
        }
    }

    /// Canonical title-block material label honoring `UnassignedUnknown` and live linked-source
    /// drift fail-closed semantics.
    pub fn title_block_material_display(&self) -> &str {
        if self.mass_verified && !self.linked_source_drift_detected {
            &self.material_name
        } else {
            "UNASSIGNED / UNBEKANNT (Werkstoff nicht verifiziert)"
        }
    }
}

fn apply_broken_view_to_hlr(hlr: &mut HlrView2D, spec: &BrokenViewSpec) -> bool {
    let lo = spec.break_start_mm.min(spec.break_end_mm);
    let hi = spec.break_start_mm.max(spec.break_end_mm);
    let gap = safe_clamp(spec.visual_gap_mm, 1.0, 20.0);
    let removed = hi - lo;
    if removed <= gap + 0.5 {
        return false;
    }
    let shift = removed - gap;
    let vertical_break = spec.axis.trim().eq_ignore_ascii_case("Y");
    let (orig_lo, orig_hi) = if vertical_break {
        (hlr.min_y, hlr.max_y)
    } else {
        (hlr.min_x, hlr.max_x)
    };
    if !orig_lo.is_finite() || !orig_hi.is_finite() || lo <= orig_lo + 0.1 || hi >= orig_hi - 0.1 {
        return false;
    }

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
                let t = safe_clamp((c_val - c0) / dc, 0.0, 1.0);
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
        let zig = safe_clamp(gap * 0.28, 0.8, 3.0);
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
    let needs_tnp = !part_doc.features.is_empty()
        && (config.manual_dimensions.iter().any(|m| {
            m.tnp_face_key.is_some()
                || matches!(
                    &m.associative,
                    Some(AssociativeDimTarget::CylinderDiameter {
                        tnp_face_key: Some(_),
                        ..
                    }) | Some(AssociativeDimTarget::FaceToFaceDistance {
                        tnp_face_a: Some(_),
                        ..
                    }) | Some(AssociativeDimTarget::FaceToFaceDistance {
                        tnp_face_b: Some(_),
                        ..
                    })
                )
        }) || config.datum_tags.iter().any(|d| d.tnp_face_key.is_some())
            || config.gdt_callouts.iter().any(|g| g.tnp_face_key.is_some()));
    let owned_tnp = needs_tnp.then(|| part_doc.rebuild(0.5).tnp_registry);
    generate_drawing_with_tnp(
        part_doc,
        solid,
        mesh,
        mass_props,
        mass_grams,
        config,
        owned_tnp.as_ref(),
    )
}

pub fn generate_drawing_with_tnp(
    part_doc: &PartDocument,
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    mass_grams: f64,
    config: &DrawingDocument,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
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

    let (explicit_threads, detected_knurls) =
        collect_resolved_explicit_threads_and_knurls_with_tnp(part_doc, mesh, tnp_registry);
    let all_recognized_threads = recognize_threads_from_mesh(mesh, &explicit_threads);
    let (detected_threads, heuristic_thread_hints) =
        crate::threads::partition_authoritative_and_heuristic_threads(&all_recognized_threads);
    let hole_table = extract_hole_table(mesh, &detected_threads);

    // Compute exact reserved table regions (Title Block, BOM, Hole Table, GD&T, Knurl, PMI Dims)
    // BEFORE choosing ISO drawing scale and view centers so views maximize sheet fill with
    // mathematically guaranteed zero overlap against every table and sheet border.
    let table_geom = compute_sheet_table_geometry(
        sw,
        sh,
        config,
        &hole_table,
        detected_knurls.len(),
        part_doc.pmi_dimensions.len(),
    );
    let view_top = table_geom.border.y_min + 11.5;
    let left_col_x_min = table_geom.border.x_min + 4.0;
    let left_col_x_max = (table_geom.border.x_min + table_geom.border.width() * 0.50 - 3.0)
        .min(table_geom.title_block.x_min - 3.0)
        .max(left_col_x_min + 40.0);
    let right_col_x_min = left_col_x_max + 6.0;
    let right_col_x_max = (table_geom.border.x_max - 4.0).max(right_col_x_min + 40.0);
    let left_col_w = (left_col_x_max - left_col_x_min).max(30.0);
    let right_col_w = (right_col_x_max - right_col_x_min).max(30.0);
    let left_col_y_max = (table_geom.left_stack_top_y - 3.0).max(view_top + 16.0);
    let right_col_y_max = (table_geom.right_stack_top_y - 3.0).max(view_top + 16.0);
    let left_col_h = (left_col_y_max - view_top).max(16.0);
    let right_col_h = (right_col_y_max - view_top).max(16.0);

    let span_of = |h: &HlrView2D| -> (f64, f64) {
        ((h.max_x - h.min_x).max(1.0), (h.max_y - h.min_y).max(1.0))
    };
    let (front_w, front_h) = span_of(&front);
    let (top_w, top_h) = span_of(&top);
    let (left_w, left_h) = span_of(&left);
    let fourth_scale_factor = if section_hlr.is_some() { 1.0 } else { 0.85 };
    let (fourth_w, fourth_h) = section_hlr
        .as_ref()
        .map(&span_of)
        .unwrap_or_else(|| span_of(&iso));

    // Reserve exact margins for view labels (6.5 mm top), centerlines (1.12x), front REF dims
    // (10 mm bottom, 20.5 mm right), and inter-row gap (5 mm).
    let row_gap = 5.0;
    let front_hpad = 22.5;
    let std_hpad = 4.0;
    let front_vpad = 16.5; // 6.5 top label + 10.0 bottom REF dim
    let std_vpad = 8.0; // 6.5 top label + 1.5 bottom margin

    let s_front_w = (left_col_w - front_hpad).max(10.0) / (front_w * 1.06);
    let s_top_w = (left_col_w - std_hpad).max(10.0) / (top_w * 1.12);
    let s_left_col_h =
        (left_col_h - front_vpad - std_vpad - row_gap).max(10.0) / ((front_h + top_h) * 1.12);
    let s_left_w = (right_col_w - std_hpad).max(10.0) / (left_w * 1.12);
    let s_fourth_w = (right_col_w - std_hpad).max(10.0) / (fourth_w * fourth_scale_factor * 1.12);
    let s_right_col_h = (right_col_h - std_vpad - std_vpad - row_gap).max(10.0)
        / ((left_h + fourth_h * fourth_scale_factor) * 1.12);

    let raw_scale = s_front_w
        .min(s_top_w)
        .min(s_left_col_h)
        .min(s_left_w)
        .min(s_fourth_w)
        .min(s_right_col_h);
    let (scale, scale_label) = pick_iso_scale(raw_scale);

    // Proportional non-overlapping centers inside Left Column (front + top) & Right Column (left + fourth)
    let front_box_h = front_h * scale * 1.12 + front_vpad;
    let top_box_h = top_h * scale * 1.12 + std_vpad;
    let left_slack = (left_col_h - front_box_h - top_box_h - row_gap).max(0.0);
    let front_y_top = view_top + left_slack * 0.30;
    let front_cy = front_y_top + 6.5 + front_h * scale * 0.56;
    let top_y_top = front_y_top + front_box_h + row_gap + left_slack * 0.35;
    let top_cy = top_y_top + 6.5 + top_h * scale * 0.56;

    let front_half_left = (front_w * scale * 0.56 + 1.0).max(1.0);
    let front_half_right = (front_w * scale * 0.5 + 20.0).max(front_w * scale * 0.56 + 1.0);
    let left_col_cx_front = left_col_x_min
        + front_half_left
        + ((left_col_w - front_half_left - front_half_right).max(0.0) * 0.5);
    let left_col_cx_top = 0.5 * (left_col_x_min + left_col_x_max);
    // Align front & top horizontally whenever front's REF dim still fits cleanly inside left_col
    let aligned_left_cx = if left_col_cx_top + front_half_right <= left_col_x_max
        && left_col_cx_top - front_half_left >= left_col_x_min
    {
        left_col_cx_top
    } else {
        left_col_cx_front
    };

    let left_view_box_h = left_h * scale * 1.12 + std_vpad;
    let fourth_view_box_h = fourth_h * scale * fourth_scale_factor * 1.12 + std_vpad;
    let right_slack = (right_col_h - left_view_box_h - fourth_view_box_h - row_gap).max(0.0);
    let left_y_top = view_top + right_slack * 0.30;
    let left_cy = left_y_top + 6.5 + left_h * scale * 0.56;
    let fourth_y_top = left_y_top + left_view_box_h + row_gap + right_slack * 0.35;
    let fourth_cy = fourth_y_top + 6.5 + fourth_h * scale * fourth_scale_factor * 0.56;
    let right_col_cx = 0.5 * (right_col_x_min + right_col_x_max);

    // Apply optional user interactive view offsets while staying inside the drawing border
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
        if off[0] == 0.0 && off[1] == 0.0 {
            return base;
        }
        [
            safe_clamp(
                base[0] + off[0],
                table_geom.border.x_min + 12.0,
                table_geom.border.x_max - 12.0,
            ),
            safe_clamp(
                base[1] + off[1],
                table_geom.border.y_min + 16.0,
                table_geom.border.y_max - 16.0,
            ),
        ]
    };
    let c_front = shift_view("front", [aligned_left_cx, front_cy]);
    let c_left = shift_view("left", [right_col_cx, left_cy]);
    let c_top = shift_view("top", [aligned_left_cx, top_cy]);
    let c_fourth = shift_view(
        if section_hlr.is_some() {
            "section"
        } else {
            "iso"
        },
        [right_col_cx, fourth_cy],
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
        let base_y = safe_clamp(
            sh * 0.48 + ((idx % 2) as f64) * 26.0 - ((idx / 2) as f64) * 22.0,
            30.0,
            sh - 46.0,
        );
        let base_x = safe_clamp(sw * 0.49 + ((idx / 2) as f64) * 24.0, 36.0, sw - 36.0);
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
        let axis_upper = osec.axis.trim().to_ascii_uppercase();
        let base_frame = match axis_upper.as_str() {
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
        // Note: PlaneFrame::right() has u_axis = [0, 0, -1], so 3D z maps to u = -z.
        let (u_lo, u_hi) = match axis_upper.as_str() {
            "X" => (-mass_props.bbox_max[2], -mass_props.bbox_min[2]),
            _ => (mass_props.bbox_min[0], mass_props.bbox_max[0]),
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
            let base_x = safe_clamp(sw * 0.50 + (idx as f64) * 20.0, 36.0, sw - 36.0);
            let base_y = safe_clamp(sh * 0.72 - (idx as f64) * 18.0, 30.0, sh - 46.0);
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
    let mut applied_broken_views: Vec<BrokenViewSpec> = Vec::new();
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
            {
                applied_broken_views.push(bspec.clone());
                if !v.label.contains("BRUCHANSICHT") {
                    v.label.push_str(" (BRUCHANSICHT)");
                }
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
    update_associative_dimensions(
        &mut cfg.manual_dimensions,
        &views,
        &applied_broken_views,
        mesh,
        mass_props,
        tnp_registry,
    );

    let (centerlines, pitch_circles) = if cfg.show_centerlines {
        extract_drawing_centerlines(&views, &applied_broken_views, mesh)
    } else {
        (Vec::new(), Vec::new())
    };

    let pmi_partition = partition_model_vs_drawing_pmi(part_doc, &cfg);

    let source_identity =
        compute_drawing_state_identity(part_doc, Some(solid), mesh, mass_props, mass_grams, &cfg);
    let model_fingerprint = source_identity.part_model_fingerprint.clone();
    let content_fingerprint = compute_drawing_fingerprint(&cfg, &model_fingerprint);
    let approval_invalidation_reason =
        cfg.approval_invalidation_reason_for_identity(&source_identity);
    let approval_valid = approval_invalidation_reason.is_none();
    let association_issues = collect_drawing_association_issues(
        Some(solid),
        mesh,
        mass_props,
        &cfg,
        &views,
        tnp_registry,
    );

    let mass_verified = source_identity.is_material_verified();
    let material_status = source_identity.material_status;
    let linked_source_drift_detected = source_identity.linked_source_drift_detected;
    let linked_source_drift_reason = source_identity.linked_source_drift_reason.clone();
    let effective_material_name = if mass_verified {
        part_doc.material_display_name().to_string()
    } else {
        "UNASSIGNED / UNBEKANNT (Werkstoff nicht verifiziert)".to_string()
    };
    let effective_mass_grams = if mass_verified {
        if mass_grams.is_finite() && mass_grams > 0.0 {
            mass_grams
        } else if mass_props.volume_mm3.is_finite() && mass_props.volume_mm3 > 0.0 {
            (mass_props.volume_mm3 / 1000.0) * part_doc.material.density_g_cm3()
        } else {
            0.0
        }
    } else {
        0.0
    };

    let mut out = DrawingOutput {
        config: cfg,
        sheet_width_mm: sw,
        sheet_height_mm: sh,
        scale,
        scale_label,
        material_name: effective_material_name,
        mass_grams: effective_mass_grams,
        mass_verified,
        material_status,
        linked_source_drift_detected,
        linked_source_drift_reason,
        volume_cm3: mass_props.volume_mm3 / 1000.0,
        views,
        section_contours,
        dimensions,
        detected_threads,
        heuristic_thread_hints,
        pmi_partition,
        detected_knurls,
        hole_table,
        centerlines,
        pitch_circles,
        model_fingerprint,
        content_fingerprint,
        approval_valid,
        approval_invalidation_reason,
        source_identity: Some(source_identity),
        pmi_dimensions: part_doc.pmi_dimensions.clone(),
        association_issues,
        svg: String::new(),
    };
    out.svg = render_drawing_svg(&out);
    out
}

/// Remaps a 2D view-local coordinate `(u, v)` through any active `BrokenViewSpec`s on `view.name`.
fn remap_uv_for_broken_view(
    view_name: &str,
    mut u: f64,
    mut v: f64,
    broken_views: &[BrokenViewSpec],
) -> (f64, f64) {
    for bspec in broken_views {
        if !bspec.view_name.trim().eq_ignore_ascii_case(view_name)
            || !bspec.break_start_mm.is_finite()
            || !bspec.break_end_mm.is_finite()
            || !bspec.visual_gap_mm.is_finite()
        {
            continue;
        }
        let lo = bspec.break_start_mm.min(bspec.break_end_mm);
        let hi = bspec.break_start_mm.max(bspec.break_end_mm);
        let gap = safe_clamp(bspec.visual_gap_mm, 1.0, 20.0);
        let removed = hi - lo;
        if removed <= gap + 0.5 {
            continue;
        }
        let shift = removed - gap;
        let remap_c = |c: f64| -> f64 {
            if c <= lo {
                c
            } else if c >= hi {
                c - shift
            } else {
                lo + ((c - lo) / removed) * gap
            }
        };
        if bspec.axis.trim().eq_ignore_ascii_case("Y") {
            v = remap_c(v);
        } else {
            u = remap_c(u);
        }
    }
    (u, v)
}

/// Projects a 3D model point `[x, y, z]` into sheet `(sx, sy)` coordinates of a standard orthographic view.
#[cfg(test)]
fn project_model_pt_to_view_sheet(view: &DrawingViewSheet, p: [f64; 3]) -> Option<[f64; 2]> {
    project_model_pt_to_view_sheet_with_breaks(view, p, &[])
}

fn project_model_pt_to_view_sheet_with_breaks(
    view: &DrawingViewSheet,
    p: [f64; 3],
    broken_views: &[BrokenViewSpec],
) -> Option<[f64; 2]> {
    let (raw_u, raw_v) = match view.name.to_ascii_lowercase().as_str() {
        "front" | "section" => (p[0], p[1]),
        "top" => (p[0], -p[2]),
        // Matches `occt_bridge.cpp`: `zdir = [-1, 0, 0]`, `up = [0, 1, 0]` => `xdir = up × zdir = [0, 0, +1]`.
        "left" => (p[2], p[1]),
        _ => return None,
    };
    let (u, v) = remap_uv_for_broken_view(&view.name, raw_u, raw_v, broken_views);
    let hlr_cx = 0.5 * (view.hlr.min_x + view.hlr.max_x);
    let hlr_cy = 0.5 * (view.hlr.min_y + view.hlr.max_y);
    let sx = view.center_mm[0] + (u - hlr_cx) * view.scale;
    let sy = view.center_mm[1] - (v - hlr_cy) * view.scale;
    Some([sx, sy])
}

/// Returns reliable cylinder axis origin for a cylindrical B-Rep face (falling back to centroid only
/// on synthetic fixtures where `axis_origin` was left unpopulated far outside `radius_mm`).
fn reliable_cylinder_axis_origin(face: &hainbuch_kernel::FaceInfo) -> [f64; 3] {
    let raw = [
        face.axis_origin[0] as f64,
        face.axis_origin[1] as f64,
        face.axis_origin[2] as f64,
    ];
    let cen = [
        face.centroid[0] as f64,
        face.centroid[1] as f64,
        face.centroid[2] as f64,
    ];
    let n = [
        face.normal[0] as f64,
        face.normal[1] as f64,
        face.normal[2] as f64,
    ];
    let nl = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
    if nl < 1e-9 || !raw.iter().all(|v| v.is_finite()) {
        return cen;
    }
    let dir = [n[0] / nl, n[1] / nl, n[2] / nl];
    let d = [cen[0] - raw[0], cen[1] - raw[1], cen[2] - raw[2]];
    let proj = d[0] * dir[0] + d[1] * dir[1] + d[2] * dir[2];
    let rx = d[0] - proj * dir[0];
    let ry = d[1] - proj * dir[1];
    let rz = d[2] - proj * dir[2];
    let dist = (rx * rx + ry * ry + rz * rz).sqrt();
    if dist <= face.radius_mm.abs() + 0.5 {
        raw
    } else {
        cen
    }
}

/// Returns true un-foreshortened `(width_mm, height_mm)` model dimensions for a view (preserving
/// true ISO 128 model dimensions even when `BrokenViewSpec` has visually foreshortened `v.hlr`).
fn unbroken_view_ref_dims(drw: &DrawingOutput, v: &DrawingViewSheet) -> (f64, f64) {
    let mut w = (v.hlr.max_x - v.hlr.min_x).max(0.0);
    let mut h = (v.hlr.max_y - v.hlr.min_y).max(0.0);
    let is_broken = v.label.contains("BRUCHANSICHT")
        || drw
            .config
            .broken_views
            .iter()
            .any(|b| b.view_name.trim().eq_ignore_ascii_case(&v.name));
    if !is_broken {
        return (w, h);
    }
    if v.name == "front" {
        let ref_x = drw
            .dimensions
            .iter()
            .find(|d| d.view_name == "front" && d.label.contains("X"))
            .map(|d| d.value_mm)
            .filter(|&val| val.is_finite() && val > 0.0);
        let ref_y = drw
            .dimensions
            .iter()
            .find(|d| d.view_name == "front" && d.label.contains("Y"))
            .map(|d| d.value_mm)
            .filter(|&val| val.is_finite() && val > 0.0);
        if let (Some(rx), Some(ry)) = (ref_x, ref_y) {
            return (rx, ry);
        }
    }
    for bspec in &drw.config.broken_views {
        if !bspec.view_name.trim().eq_ignore_ascii_case(&v.name)
            || !bspec.break_start_mm.is_finite()
            || !bspec.break_end_mm.is_finite()
            || !bspec.visual_gap_mm.is_finite()
        {
            continue;
        }
        let lo = bspec.break_start_mm.min(bspec.break_end_mm);
        let hi = bspec.break_start_mm.max(bspec.break_end_mm);
        let gap = safe_clamp(bspec.visual_gap_mm, 1.0, 20.0);
        let removed = hi - lo;
        if removed > gap + 0.5 {
            let shift = removed - gap;
            if bspec.axis.trim().eq_ignore_ascii_case("Y") {
                h += shift;
            } else {
                w += shift;
            }
        }
    }
    (w, h)
}

fn resolve_assoc_face_id(
    raw_id: u32,
    key_opt: Option<&crate::tnp::TnpFaceKey>,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
) -> Option<u32> {
    if let Some(key) = key_opt {
        if let Some(reg) = tnp_registry.filter(|r| !r.face_id_to_key.is_empty()) {
            return match reg
                .resolve_face_with_policy(key, crate::tnp::TnpResolutionPolicy::ExactOne)
            {
                crate::tnp::TnpResolutionOutcome::Resolved(ids) if ids.len() == 1 => Some(ids[0]),
                _ => None,
            };
        }
        if raw_id == 0 {
            return None;
        }
    }
    if raw_id == 0 {
        None
    } else {
        Some(raw_id)
    }
}

/// Recomputes 2D endpoints and numeric value text for all associative dimensions anchored to 3D B-Rep topology.
fn update_associative_dimensions(
    dims: &mut [ManualDimension],
    views: &[DrawingViewSheet],
    broken_views: &[BrokenViewSpec],
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    tnp_registry: Option<&crate::tnp::TnpRegistry>,
) {
    for dim in dims.iter_mut() {
        let Some(target) = dim.associative.clone() else {
            continue;
        };
        match &target {
            AssociativeDimTarget::BboxSpan { view_name, axis } => {
                let vname = view_name.trim().to_ascii_lowercase();
                let Some(view) = views.iter().find(|v| v.name.to_ascii_lowercase() == vname) else {
                    dim.orphaned = true;
                    continue;
                };
                let (bmin, bmax) = (mass_props.bbox_min, mass_props.bbox_max);
                let (p1, p2, span_mm, is_vert) = match axis.trim().to_ascii_uppercase().as_str() {
                    "X" => (
                        [bmin[0], bmax[1], 0.5 * (bmin[2] + bmax[2])],
                        [bmax[0], bmax[1], 0.5 * (bmin[2] + bmax[2])],
                        (bmax[0] - bmin[0]).abs(),
                        false,
                    ),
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
                    _ => {
                        dim.orphaned = true;
                        continue;
                    }
                };
                if !span_mm.is_finite() || span_mm <= 1e-6 {
                    dim.orphaned = true;
                    continue;
                }
                if let (Some(s1), Some(s2)) = (
                    project_model_pt_to_view_sheet_with_breaks(view, p1, broken_views),
                    project_model_pt_to_view_sheet_with_breaks(view, p2, broken_views),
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
                view_name,
                face_id,
                tnp_face_key,
            } => {
                let vname = view_name.trim().to_ascii_lowercase();
                let Some(view) = views.iter().find(|v| v.name.to_ascii_lowercase() == vname) else {
                    dim.orphaned = true;
                    continue;
                };
                let eff_key = tnp_face_key.as_ref().or(dim.tnp_face_key.as_ref());
                let Some(resolved_id) = resolve_assoc_face_id(*face_id, eff_key, tnp_registry)
                else {
                    dim.orphaned = true;
                    continue;
                };
                let face_opt = mesh
                    .faces
                    .iter()
                    .find(|f| f.id == resolved_id && f.is_cylindrical && f.radius_mm > 0.05);
                if let Some(face) = face_opt {
                    let c3 = reliable_cylinder_axis_origin(face);
                    if let Some(sc) =
                        project_model_pt_to_view_sheet_with_breaks(view, c3, broken_views)
                    {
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
                tnp_face_a,
                tnp_face_b,
            } => {
                let vname = view_name.trim().to_ascii_lowercase();
                let Some(view) = views.iter().find(|v| v.name.to_ascii_lowercase() == vname) else {
                    dim.orphaned = true;
                    continue;
                };
                let (Some(res_a), Some(res_b)) = (
                    resolve_assoc_face_id(*face_a_id, tnp_face_a.as_ref(), tnp_registry),
                    resolve_assoc_face_id(*face_b_id, tnp_face_b.as_ref(), tnp_registry),
                ) else {
                    dim.orphaned = true;
                    continue;
                };
                if res_a == res_b {
                    dim.orphaned = true;
                    continue;
                }
                let fa = mesh.faces.iter().find(|f| f.id == res_a && f.is_planar);
                let fb = mesh.faces.iter().find(|f| f.id == res_b && f.is_planar);
                if let (Some(a), Some(b)) = (fa, fb) {
                    let na = [a.normal[0] as f64, a.normal[1] as f64, a.normal[2] as f64];
                    let nb = [b.normal[0] as f64, b.normal[1] as f64, b.normal[2] as f64];
                    let na_len = (na[0] * na[0] + na[1] * na[1] + na[2] * na[2]).sqrt();
                    let nb_len = (nb[0] * nb[0] + nb[1] * nb[1] + nb[2] * nb[2]).sqrt();
                    let dot_ab = if na_len > 1e-9 && nb_len > 1e-9 {
                        ((na[0] * nb[0] + na[1] * nb[1] + na[2] * nb[2]) / (na_len * nb_len)).abs()
                    } else {
                        0.0
                    };
                    if dot_ab < 0.99 {
                        dim.orphaned = true;
                        continue;
                    }
                    let na_u = [na[0] / na_len, na[1] / na_len, na[2] / na_len];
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
                    let dist = ((cb[0] - ca[0]) * na_u[0]
                        + (cb[1] - ca[1]) * na_u[1]
                        + (cb[2] - ca[2]) * na_u[2])
                        .abs();
                    if let (Some(s1), Some(s2)) = (
                        project_model_pt_to_view_sheet_with_breaks(view, ca, broken_views),
                        project_model_pt_to_view_sheet_with_breaks(view, cb, broken_views),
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
/// circular bolt-circle patterns (`Lochkreise`) of >= 3 co-radial equal-diameter internal holes.
fn extract_drawing_centerlines(
    views: &[DrawingViewSheet],
    broken_views: &[BrokenViewSpec],
    mesh: &RenderMesh,
) -> (Vec<CenterlineMark>, Vec<PitchCircleMark>) {
    let mut marks: Vec<CenterlineMark> = Vec::new();
    let mut pcds: Vec<PitchCircleMark> = Vec::new();

    for view in views {
        let (view_axis, u_idx, v_idx): ([f64; 3], usize, usize) =
            match view.name.to_ascii_lowercase().as_str() {
                "front" => ([0.0, 0.0, 1.0], 0, 1),
                "top" => ([0.0, 1.0, 0.0], 0, 2),
                "left" => ([1.0, 0.0, 0.0], 2, 1),
                _ => continue,
            };

        // (sx, sy, r_sheet, dia_3d, is_internal_hole)
        let mut view_marks: Vec<(f64, f64, f64, f64, bool)> = Vec::new();
        for f in &mesh.faces {
            if !f.is_cylindrical || !f.radius_mm.is_finite() || f.radius_mm < 0.4 {
                continue;
            }
            let ax = [f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64];
            let dot = (ax[0] * view_axis[0] + ax[1] * view_axis[1] + ax[2] * view_axis[2]).abs();
            if dot < 0.92 {
                continue;
            }
            // Skip partial external corner fillets (whose transverse bbox extent is < 1.75 * R,
            // unlike full cylindrical shafts/bosses which span ~2.0 * R along both transverse axes).
            if !f.is_internal {
                let du = (f.bbox_max[u_idx] as f64 - f.bbox_min[u_idx] as f64).abs();
                let dv = (f.bbox_max[v_idx] as f64 - f.bbox_min[v_idx] as f64).abs();
                if (du > 1e-5 || dv > 1e-5) && du.min(dv) < 1.75 * f.radius_mm {
                    continue;
                }
            }
            let c3 = reliable_cylinder_axis_origin(f);
            let Some([sx, sy]) = project_model_pt_to_view_sheet_with_breaks(view, c3, broken_views)
            else {
                continue;
            };
            let r_sheet = f.radius_mm * view.scale;
            if r_sheet < 0.8 {
                continue;
            }
            // Deduplicate coaxial cylindrical segments on the same view center
            if let Some(existing) = view_marks
                .iter_mut()
                .find(|m| (m.0 - sx).hypot(m.1 - sy) < 0.6 && m.4 == f.is_internal)
            {
                if r_sheet > existing.2 {
                    existing.2 = r_sheet;
                    existing.3 = 2.0 * f.radius_mm;
                }
            } else if f.is_internal
                || !view_marks
                    .iter()
                    .any(|m| (m.0 - sx).hypot(m.1 - sy) < 0.6 && !m.4)
            {
                view_marks.push((sx, sy, r_sheet, 2.0 * f.radius_mm, f.is_internal));
            }
        }

        // Emit deduplicated visual centermarks per coaxial axis on the sheet
        let mut emitted_centers: Vec<(f64, f64, f64, f64)> = Vec::new();
        for &(sx, sy, r_sh, dia3d, _) in &view_marks {
            if let Some(ex) = emitted_centers
                .iter_mut()
                .find(|m| (m.0 - sx).hypot(m.1 - sy) < 0.6)
            {
                if r_sh > ex.2 {
                    ex.2 = r_sh;
                    ex.3 = dia3d;
                }
            } else {
                emitted_centers.push((sx, sy, r_sh, dia3d));
            }
        }
        for &(sx, sy, r_sh, dia3d) in &emitted_centers {
            marks.push(CenterlineMark {
                view_name: view.name.clone(),
                cx_mm: sx,
                cy_mm: sy,
                radius_sheet_mm: r_sh,
                diameter_3d_mm: dia3d,
            });
        }

        // Detect Bolt-Circle Pitch Circles (Lochkreise): >= 3 internal holes with equal diameter on a shared ring
        let hole_marks: Vec<(f64, f64, f64, f64)> = view_marks
            .into_iter()
            .filter(|m| m.4)
            .map(|(x, y, rs, d, _)| (x, y, rs, d))
            .collect();
        if hole_marks.len() >= 3 {
            let mut used = vec![false; hole_marks.len()];
            for i in 0..hole_marks.len() {
                if used[i] {
                    continue;
                }
                let d_ref = hole_marks[i].3;
                let group: Vec<usize> = (i..hole_marks.len())
                    .filter(|&j| !used[j] && (hole_marks[j].3 - d_ref).abs() < 0.25)
                    .collect();
                if group.len() < 3 {
                    continue;
                }
                let cx = group.iter().map(|&k| hole_marks[k].0).sum::<f64>() / (group.len() as f64);
                let cy = group.iter().map(|&k| hole_marks[k].1).sum::<f64>() / (group.len() as f64);
                let radii: Vec<f64> = group
                    .iter()
                    .map(|&k| (hole_marks[k].0 - cx).hypot(hole_marks[k].1 - cy))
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
    let initial_mass_g = if asm_out.all_materials_verified {
        asm_out.verified_total_mass_grams.unwrap_or(0.0)
    } else {
        0.0
    };
    let mut out = generate_drawing(&dummy_part, solid, &mesh, &mp, initial_mass_g, &cfg);

    if cfg.exploded {
        if let Some(iso_view) = out.views.iter_mut().find(|v| v.name == "iso") {
            iso_view.name = "exploded".into();
            iso_view.label = "EXPLOSIONSANSICHT".into();
        }
    }

    // Compute true assembly identity & fingerprint covering component poses, BOM materials/quantities,
    // authoritative per-leaf material verification status, drift, and compound B-Rep.
    let asm_identity =
        compute_assembly_drawing_state_identity(asm_name, asm_out, Some(solid), &out.config);
    out.mass_verified = asm_identity.is_material_verified();
    out.material_status = asm_identity.material_status;
    out.linked_source_drift_detected = asm_identity.linked_source_drift_detected;
    out.linked_source_drift_reason = asm_identity.linked_source_drift_reason.clone();
    out.mass_grams = if out.mass_verified {
        asm_out.verified_total_mass_grams.unwrap_or(0.0)
    } else {
        0.0
    };

    // Derive honest assembly material description from verified BOM items (fail-closed when any
    // component lacks verified material or has external source drift — NEVER silent Steel!).
    if out.mass_verified {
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
    } else {
        out.material_name = "UNASSIGNED / UNBEKANNT (Werkstoff nicht verifiziert)".to_string();
    }

    out.model_fingerprint = asm_identity.part_model_fingerprint.clone();
    out.content_fingerprint = compute_drawing_fingerprint(&out.config, &out.model_fingerprint);
    out.approval_invalidation_reason = out
        .config
        .approval_invalidation_reason_for_identity(&asm_identity);
    out.approval_valid = out.approval_invalidation_reason.is_none();
    out.source_identity = Some(asm_identity);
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
    anchor_x_mm: f64,
    anchor_y_mm: f64,
    leader_x_mm: f64,
    leader_y_mm: f64,
    leader_bar_end_x_mm: f64,
    callout: Option<String>,
}

#[derive(Debug, Clone)]
struct ProjectedBoltCircleCallout {
    anchor_x_mm: f64,
    anchor_y_mm: f64,
    leader_x_mm: f64,
    leader_y_mm: f64,
    leader_bar_end_x_mm: f64,
    callout: String,
}

/// Formats a thread designation for crisp ISO drawing display (`M12x1.5` -> `M12×1.5`,
/// preserving `M8`, `M10`, `M12`, `G1/4`, and appending ` LH` for left-hand threads).
fn format_thread_callout_label(designation: &str, left_hand: bool) -> String {
    let trimmed = designation.trim();
    let chars: Vec<char> = trimmed.chars().collect();
    let mut formatted = String::with_capacity(trimmed.len() + 4);
    for (i, &ch) in chars.iter().enumerate() {
        let prev_digit = i > 0 && chars[i - 1].is_ascii_digit();
        let next_digit = i + 1 < chars.len() && chars[i + 1].is_ascii_digit();
        if (ch == 'x' || ch == 'X') && prev_digit && next_digit {
            formatted.push('×');
        } else {
            formatted.push(ch);
        }
    }
    if left_hand && !formatted.to_ascii_uppercase().ends_with("LH") {
        formatted.push_str(" LH");
    }
    formatted
}

/// Formats a millimeter value cleanly (`88.0` -> `"88"`, `10.5` -> `"10.5"`).
fn format_clean_mm(val: f64) -> String {
    if !val.is_finite() {
        return "0".to_string();
    }
    let rounded = val.round();
    if (val - rounded).abs() < 0.05 {
        format!("{rounded:.0}")
    } else {
        format!("{val:.1}")
    }
}

/// Computes a non-overlapping outward leader & horizontal text shelf for a grouped bolt-circle
/// callout (placed cleanly in the lower-right quadrant opposite the upper-right `LK Ø...` label,
/// clamped strictly inside the drawing border and away from tables).
fn compute_bolt_circle_leader(
    v: &DrawingViewSheet,
    hole_center: [f64; 2],
    r_hole_sheet: f64,
    ring_center: [f64; 2],
    label: &str,
    table_geom: &SheetTableGeometry,
) -> (f64, f64, f64, f64, f64) {
    let w_mm = (v.hlr.max_x - v.hlr.min_x).max(0.0) * v.scale;
    let dx = hole_center[0] - ring_center[0];
    let dy = hole_center[1] - ring_center[1];
    let dlen = dx.hypot(dy).max(1e-6);
    let ux = dx / dlen;
    let uy = dy / dlen;
    let anchor_x = hole_center[0] + ux * r_hole_sheet;
    let anchor_y = hole_center[1] + uy * r_hole_sheet;

    let bar_w = (label.chars().count() as f64 * 1.42).clamp(14.0, 32.0);
    let in_left_col = v.center_mm[0] < table_geom.title_block.x_min;
    let col_x_min = table_geom.border.x_min + 2.5;
    let col_x_max = if in_left_col {
        (table_geom.title_block.x_min - 2.5).max(col_x_min + 24.0)
    } else {
        (table_geom.border.x_max - 2.5).max(col_x_min + 24.0)
    };
    let col_y_min = table_geom.border.y_min + 13.5;
    let col_y_max = if in_left_col {
        (table_geom.left_stack_top_y - 2.5).max(col_y_min + 6.0)
    } else {
        (table_geom.right_stack_top_y - 2.5).max(col_y_min + 6.0)
    };

    let desired_x = (v.center_mm[0] + w_mm * 0.5 + 2.5).max(anchor_x + 4.0);
    let max_elbow_x = (col_x_max - bar_w - 0.5).max(col_x_min);
    let leader_x = safe_clamp(desired_x, col_x_min, max_elbow_x);
    let desired_y = anchor_y + 3.5;
    let leader_y = safe_clamp(desired_y, col_y_min, col_y_max);
    let bar_end_x = (leader_x + bar_w).min(col_x_max);
    (anchor_x, anchor_y, leader_x, leader_y, bar_end_x)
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
    broken_views: &[BrokenViewSpec],
    table_geom: &SheetTableGeometry,
) -> Vec<ProjectedThreadSymbol> {
    let Some((vdir, xax, yax)) = orthogonal_view_frame(&v.name) else {
        return Vec::new();
    };
    struct RawProjectedThread {
        cx_mm: f64,
        cy_mm: f64,
        r_arc_mm: f64,
        callout_base: String,
        is_internal: bool,
    }

    let mut raw: Vec<RawProjectedThread> = Vec::new();
    for th in threads.iter().filter(|th| th.is_authoritative()) {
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
        let raw_u =
            th.axis_origin[0] * xax[0] + th.axis_origin[1] * xax[1] + th.axis_origin[2] * xax[2];
        let raw_w =
            th.axis_origin[0] * yax[0] + th.axis_origin[1] * yax[1] + th.axis_origin[2] * yax[2];
        let (u, w) = remap_uv_for_broken_view(&v.name, raw_u, raw_w, broken_views);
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
        let callout_base = format_thread_callout_label(&th.designation, th.left_hand);
        raw.push(RawProjectedThread {
            cx_mm,
            cy_mm,
            r_arc_mm,
            callout_base,
            is_internal: th.is_internal,
        });
    }

    // Group co-radial equal-designation internal threads (`>= 3` on a common pitch circle) into
    // ONE crisp grouped bolt-circle callout (`6× M12×1.5 (TK Ø88)`) while keeping DIN ISO 6410-1
    // thin 270° (3/4) thread arcs on EVERY individual threaded circle.
    let mut grouped = vec![false; raw.len()];
    let mut out: Vec<Option<ProjectedThreadSymbol>> = vec![None; raw.len()];

    for i in 0..raw.len() {
        if grouped[i] || !raw[i].is_internal {
            continue;
        }
        let desig = raw[i].callout_base.as_str();
        let members: Vec<usize> = (i..raw.len())
            .filter(|&j| !grouped[j] && raw[j].is_internal && raw[j].callout_base == desig)
            .collect();
        if members.len() < 3 {
            continue;
        }
        let ring_cx = members.iter().map(|&k| raw[k].cx_mm).sum::<f64>() / (members.len() as f64);
        let ring_cy = members.iter().map(|&k| raw[k].cy_mm).sum::<f64>() / (members.len() as f64);
        let radii: Vec<f64> = members
            .iter()
            .map(|&k| (raw[k].cx_mm - ring_cx).hypot(raw[k].cy_mm - ring_cy))
            .collect();
        let r_mean = radii.iter().sum::<f64>() / (radii.len() as f64);
        if r_mean > 3.0
            && radii
                .iter()
                .all(|&r| (r - r_mean).abs() <= (r_mean * 0.03).max(0.5))
        {
            let pcd_3d = (2.0 * r_mean / v.scale.max(1e-6)).max(1.0);
            let grouped_label = format!(
                "{}× {} (TK Ø{})",
                members.len(),
                desig,
                format_clean_mm(pcd_3d)
            );
            // Pick the lower-rightmost hole on the bolt circle so the leader points cleanly
            // into open whitespace opposite the upper-right `LK Ø...` pitch-circle label.
            let rep_idx = members
                .iter()
                .copied()
                .max_by(|&a, &b| {
                    let sa = (raw[a].cx_mm - ring_cx) * 0.82 + (raw[a].cy_mm - ring_cy) * 0.57;
                    let sb = (raw[b].cx_mm - ring_cx) * 0.82 + (raw[b].cy_mm - ring_cy) * 0.57;
                    sa.total_cmp(&sb)
                })
                .unwrap_or(members[0]);

            for &k in &members {
                grouped[k] = true;
                let item = &raw[k];
                if k == rep_idx {
                    let (ax, ay, lx, ly, bar_end) = compute_bolt_circle_leader(
                        v,
                        [item.cx_mm, item.cy_mm],
                        item.r_arc_mm,
                        [ring_cx, ring_cy],
                        &grouped_label,
                        table_geom,
                    );
                    out[k] = Some(ProjectedThreadSymbol {
                        cx_mm: item.cx_mm,
                        cy_mm: item.cy_mm,
                        r_arc_mm: item.r_arc_mm,
                        anchor_x_mm: ax,
                        anchor_y_mm: ay,
                        leader_x_mm: lx,
                        leader_y_mm: ly,
                        leader_bar_end_x_mm: bar_end,
                        callout: Some(grouped_label.clone()),
                    });
                } else {
                    out[k] = Some(ProjectedThreadSymbol {
                        cx_mm: item.cx_mm,
                        cy_mm: item.cy_mm,
                        r_arc_mm: item.r_arc_mm,
                        anchor_x_mm: item.cx_mm,
                        anchor_y_mm: item.cy_mm,
                        leader_x_mm: item.cx_mm,
                        leader_y_mm: item.cy_mm,
                        leader_bar_end_x_mm: item.cx_mm,
                        callout: None,
                    });
                }
            }
        }
    }

    // Standalone threads keep crisp individual callouts (`M12`, `M10`, `M12×1.5`, etc.)
    let mut standalone_idx = 0usize;
    for (k, item) in raw.iter().enumerate() {
        if out[k].is_some() {
            continue;
        }
        let spread = ((standalone_idx % 4) as f64) * 3.8;
        standalone_idx += 1;
        let ax = item.cx_mm + item.r_arc_mm * std::f64::consts::FRAC_1_SQRT_2;
        let ay = item.cy_mm - item.r_arc_mm * std::f64::consts::FRAC_1_SQRT_2;
        let bar_w = (item.callout_base.chars().count() as f64 * 1.45).clamp(9.0, 24.0);
        let max_x = (table_geom.border.x_max - bar_w - 2.0).max(table_geom.border.x_min + 4.0);
        let leader_x_mm = safe_clamp(
            item.cx_mm + item.r_arc_mm + 5.5 + spread,
            table_geom.border.x_min + 3.0,
            max_x,
        );
        let leader_y_mm = safe_clamp(
            item.cy_mm - item.r_arc_mm - 4.0 - spread * 0.6,
            table_geom.border.y_min + 13.0,
            table_geom.border.y_max - 6.0,
        );
        out[k] = Some(ProjectedThreadSymbol {
            cx_mm: item.cx_mm,
            cy_mm: item.cy_mm,
            r_arc_mm: item.r_arc_mm,
            anchor_x_mm: ax,
            anchor_y_mm: ay,
            leader_x_mm,
            leader_y_mm,
            leader_bar_end_x_mm: (leader_x_mm + bar_w).min(table_geom.border.x_max - 2.0),
            callout: Some(item.callout_base.clone()),
        });
    }

    out.into_iter().flatten().collect()
}

/// Detects smooth (unthreaded) bolt circles (`>= 3` co-radial equal-diameter bores with
/// `thread_label.is_none()`) on orthogonal view `v` and produces ONE crisp grouped leader callout
/// (`6× Ø10.5 (TK Ø88)`) — NEVER claiming a thread!
fn projected_smooth_bolt_circles_for_view(
    v: &DrawingViewSheet,
    hole_table: &[HoleTableEntry],
    broken_views: &[BrokenViewSpec],
    table_geom: &SheetTableGeometry,
) -> Vec<ProjectedBoltCircleCallout> {
    if orthogonal_view_frame(&v.name).is_none() {
        return Vec::new();
    }
    struct SmoothHolePt {
        cx_mm: f64,
        cy_mm: f64,
        r_sheet: f64,
        dia_3d: f64,
    }
    let pts: Vec<SmoothHolePt> = hole_table
        .iter()
        .filter(|h| h.thread_label.is_none() && h.view_name == v.name)
        .map(|h| {
            let (u, w) = remap_uv_for_broken_view(&v.name, h.x_mm, h.y_mm, broken_views);
            let (cx_mm, cy_mm) = map_view_pt(v, u as f32, w as f32);
            SmoothHolePt {
                cx_mm,
                cy_mm,
                r_sheet: (h.diameter_mm * 0.5 * v.scale).max(1.0),
                dia_3d: h.diameter_mm,
            }
        })
        .collect();
    if pts.len() < 3 {
        return Vec::new();
    }

    let mut used = vec![false; pts.len()];
    let mut callouts = Vec::new();
    for i in 0..pts.len() {
        if used[i] {
            continue;
        }
        let d_ref = pts[i].dia_3d;
        let group: Vec<usize> = (i..pts.len())
            .filter(|&j| !used[j] && (pts[j].dia_3d - d_ref).abs() < 0.25)
            .collect();
        if group.len() < 3 {
            continue;
        }
        let ring_cx = group.iter().map(|&k| pts[k].cx_mm).sum::<f64>() / (group.len() as f64);
        let ring_cy = group.iter().map(|&k| pts[k].cy_mm).sum::<f64>() / (group.len() as f64);
        let radii: Vec<f64> = group
            .iter()
            .map(|&k| (pts[k].cx_mm - ring_cx).hypot(pts[k].cy_mm - ring_cy))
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
            let pcd_3d = (2.0 * r_mean / v.scale.max(1e-6)).max(1.0);
            let label = format!(
                "{}× Ø{} (TK Ø{})",
                group.len(),
                format_clean_mm(d_ref),
                format_clean_mm(pcd_3d)
            );
            let rep_idx = group
                .iter()
                .copied()
                .max_by(|&a, &b| {
                    let sa = (pts[a].cx_mm - ring_cx) * 0.82 + (pts[a].cy_mm - ring_cy) * 0.57;
                    let sb = (pts[b].cx_mm - ring_cx) * 0.82 + (pts[b].cy_mm - ring_cy) * 0.57;
                    sa.total_cmp(&sb)
                })
                .unwrap_or(group[0]);
            let rep = &pts[rep_idx];
            let (ax, ay, lx, ly, bar_end) = compute_bolt_circle_leader(
                v,
                [rep.cx_mm, rep.cy_mm],
                rep.r_sheet,
                [ring_cx, ring_cy],
                &label,
                table_geom,
            );
            callouts.push(ProjectedBoltCircleCallout {
                anchor_x_mm: ax,
                anchor_y_mm: ay,
                leader_x_mm: lx,
                leader_y_mm: ly,
                leader_bar_end_x_mm: bar_end,
                callout: label,
            });
        }
    }
    callouts
}

/// Computes ISO 45-degree section hatch segments in sheet coordinates (`[x0, y0, x1, y1]`)
/// directly from exact OCCT `section_contours` using even-odd rotated scanline clipping
/// (automatically preserves hollow bores and disjoint islands).
fn compute_section_hatch_lines(
    section_view: &DrawingViewSheet,
    contours: &[[f32; 4]],
    spacing_mm: f64,
    broken_views: &[BrokenViewSpec],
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
        let (u0_b, v0_b) =
            remap_uv_for_broken_view(&section_view.name, s[0] as f64, s[1] as f64, broken_views);
        let (u1_b, v1_b) =
            remap_uv_for_broken_view(&section_view.name, s[2] as f64, s[3] as f64, broken_views);
        let (x0, y0) = map_view_pt(section_view, u0_b as f32, v0_b as f32);
        let (x1, y1) = map_view_pt(section_view, u1_b as f32, v1_b as f32);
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
        total_area_mm2: f64,
        has_closed_circular_edge: bool,
        face_slices: Vec<(f64, f64, f64)>,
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

        let face_u_span = if face.cyl_u_span_rad.is_finite() && face.cyl_u_span_rad > 0.0 {
            face.cyl_u_span_rad.min(std::f64::consts::TAU)
        } else {
            0.0
        };
        let mut merged = false;
        for g in &mut groups {
            if dot3(g.axis_dir, dir).abs() > 0.98
                && (g.radius_mm - face.radius_mm).abs() < 0.15
                && pt_axis_dist(axis_ref, g.axis_ref, g.axis_dir) < 0.25
            {
                let gp0 = dot3(sub3(p0, g.axis_ref), g.axis_dir);
                let gp1 = dot3(sub3(p1, g.axis_ref), g.axis_dir);
                let ft_min = gp0.min(gp1);
                let ft_max = gp0.max(gp1);
                // Only merge split halves or contiguous axial segments (gap <= 0.5 mm) so two
                // opposing coaxial blind holes separated by a solid web (e.g. 1.0 mm) stay separate!
                if ft_min <= g.t_max + 0.5 && ft_max >= g.t_min - 0.5 {
                    g.t_min = g.t_min.min(ft_min);
                    g.t_max = g.t_max.max(ft_max);
                    if face.area_mm2.is_finite() && face.area_mm2 > 0.0 {
                        g.total_area_mm2 += face.area_mm2;
                    }
                    g.has_closed_circular_edge |= face.has_closed_circular_edge;
                    g.face_slices.push((ft_min, ft_max, face_u_span));
                    merged = true;
                    break;
                }
            }
        }
        if !merged {
            groups.push(RawHole {
                axis_ref,
                axis_dir: dir,
                t_min,
                t_max,
                radius_mm: face.radius_mm,
                total_area_mm2: if face.area_mm2.is_finite() && face.area_mm2 > 0.0 {
                    face.area_mm2
                } else {
                    0.0
                },
                has_closed_circular_edge: face.has_closed_circular_edge,
                face_slices: vec![(t_min, t_max, face_u_span)],
                thread_label: None,
            });
        }
    }

    // Reject small concave partial-arc corner fillets (e.g. 90° R1.0 keyway corner fillets where
    // radius <= 2.5 mm, no closed circular boundary edge, and angular wrap < 190°) while
    // preserving all full bores (including micro-bores with closed circular edges), 2×180° split
    // through-bores, and larger partial-wall cylindrical notches.
    groups.retain(|g| {
        if g.has_closed_circular_edge || g.radius_mm > 2.5 {
            return true;
        }
        let mut max_slice_u_rad = 0.0_f64;
        for &(a_lo, a_hi, _) in &g.face_slices {
            let s_mid = 0.5 * (a_lo + a_hi);
            let mut sum_at_mid = 0.0_f64;
            for &(b_lo, b_hi, b_u) in &g.face_slices {
                if s_mid >= b_lo - 0.05 && s_mid <= b_hi + 0.05 {
                    sum_at_mid += b_u;
                }
            }
            max_slice_u_rad = max_slice_u_rad.max(sum_at_mid);
        }
        if max_slice_u_rad > 1e-4 {
            return max_slice_u_rad.min(std::f64::consts::TAU).to_degrees() >= 190.0;
        }
        // Fallback for synthetic metadata-only meshes without `cyl_u_span_rad`
        let len = (g.t_max - g.t_min).abs();
        if g.total_area_mm2 <= 1e-6 || len <= 1e-6 || g.radius_mm <= 1e-6 {
            return true;
        }
        let full_area = std::f64::consts::TAU * g.radius_mm * len;
        g.total_area_mm2 / full_area >= 0.55
    });

    // Match authoritative internal threads to coaxial, axially overlapping cylindrical bores
    for th in detected_threads {
        if !th.is_internal || !th.is_authoritative() {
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

        let th_r_nom = 0.5 * th.nominal_dia_mm;
        let th_r_core = lookup_thread_spec(&th.designation)
            .map(|s| 0.5 * s.minor_dia_mm.min(s.core_drill_mm))
            .unwrap_or_else(|| {
                0.5 * (th.nominal_dia_mm - 1.3 * th.pitch_mm.max(0.2)).max(0.25 * th.nominal_dia_mm)
            });
        let coax_tol = safe_clamp(0.15 * th.nominal_dia_mm, 0.35, 1.5);
        let r_mid = 0.5 * (th_r_core + th_r_nom);

        let mut best_idx: Option<(usize, f64)> = None;
        for (gi, g) in groups.iter().enumerate() {
            let adist = pt_axis_dist(th.axis_origin, g.axis_ref, g.axis_dir);
            let r_ok = g.radius_mm >= th_r_core - 0.45 && g.radius_mm <= th_r_nom + 0.45;
            if dot3(g.axis_dir, tdir).abs() > 0.94 && adist <= coax_tol && r_ok {
                // Verify true axial overlap so an explicit thread on one blind hole NEVER leaks
                // onto an opposing coaxial blind hole across a solid web.
                let th_t = dot3(sub3(th.axis_origin, g.axis_ref), g.axis_dir);
                let g_mid = 0.5 * (g.t_min + g.t_max);
                let g_len = (g.t_max - g.t_min).abs();
                let axial_sep = (th_t - g_mid).abs();
                if axial_sep > 0.5 * (g_len + th.length_mm.max(0.0)) + 0.25 {
                    continue;
                }
                let score = adist + (g.radius_mm - r_mid).abs() + 0.1 * axial_sep;
                if best_idx.is_none_or(|(_, bs)| score < bs) {
                    best_idx = Some((gi, score));
                }
            }
        }
        let matched = if let Some((gi, _)) = best_idx {
            let g = &mut groups[gi];
            g.thread_label = Some(th_lbl.clone());
            if (g.t_max - g.t_min).abs() < 0.1 && th.length_mm > 0.1 {
                g.t_min = -0.5 * th.length_mm;
                g.t_max = 0.5 * th.length_mm;
            }
            true
        } else {
            false
        };
        if !matched && th.nominal_dia_mm > 0.5 {
            let half_l = (th.length_mm * 0.5).max(0.5);
            groups.push(RawHole {
                axis_ref: th.axis_origin,
                axis_dir: tdir,
                t_min: -half_l,
                t_max: half_l,
                radius_mm: th.nominal_dia_mm * 0.5,
                total_area_mm2: 0.0,
                has_closed_circular_edge: true,
                face_slices: Vec::new(),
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

    type RawHoleRow = (f64, f64, f64, f64, Option<String>, &'static str);
    let mut raw_entries: Vec<RawHoleRow> = groups
        .into_iter()
        .map(|g| {
            let t_mid = 0.5 * (g.t_min + g.t_max);
            let mid = add_scaled(g.axis_ref, g.axis_dir, t_mid);
            let ax = g.axis_dir[0].abs();
            let ay = g.axis_dir[1].abs();
            let az = g.axis_dir[2].abs();
            // Project onto the canonical orthogonal view plane aligned with the bore axis
            let (vname, u, v) = if ay >= ax && ay >= az {
                ("top", mid[0], -mid[2]) // Top plane (PlaneFrame::top)
            } else if az >= ax {
                ("front", mid[0], mid[1]) // Front plane (PlaneFrame::front)
            } else {
                ("left", mid[2], mid[1]) // Left plane
            };
            (
                clean(u),
                clean(v),
                clean(g.radius_mm * 2.0),
                clean((g.t_max - g.t_min).abs()),
                g.thread_label,
                vname,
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
            |(idx, (x_mm, y_mm, diameter_mm, depth_mm, thread_label, view_name))| HoleTableEntry {
                tag: format!("A{}", idx + 1),
                x_mm,
                y_mm,
                diameter_mm,
                depth_mm,
                thread_label,
                view_name: view_name.to_string(),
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

fn format_scale_ratio(scale_val: f64) -> String {
    if !scale_val.is_finite() || scale_val <= 0.0 {
        return "1:1".to_string();
    }
    if scale_val >= 1.0 - 1e-6 {
        if (scale_val - scale_val.round()).abs() < 1e-2 {
            format!("{:.0}:1", scale_val.round())
        } else {
            format!("{scale_val:.1}:1")
        }
    } else {
        let inv = 1.0 / scale_val;
        if (inv - inv.round()).abs() < 1e-2 {
            format!("1:{:.0}", inv.round())
        } else {
            format!("1:{inv:.1}")
        }
    }
}

fn view_scale_label(v: &DrawingViewSheet, drw: &DrawingOutput) -> String {
    if v.scale.is_finite()
        && drw.scale.is_finite()
        && (v.scale - drw.scale).abs() <= 1e-6 * drw.scale.abs().max(1.0)
        && !drw.scale_label.trim().is_empty()
    {
        drw.scale_label.clone()
    } else {
        format_scale_ratio(v.scale)
    }
}

fn format_detail_scale(eff_scale: f64) -> String {
    format!("M {}", format_scale_ratio(eff_scale))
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
        if !cu.is_finite()
            || !cv.is_finite()
            || !spec.radius_mm.is_finite()
            || !spec.zoom_scale.is_finite()
        {
            continue;
        }
        let r_model = spec.radius_mm.abs().max(1.0);
        let zoom = spec.zoom_scale.abs().max(1.0);

        let base_scale = if src_view.scale.is_finite() && src_view.scale > 0.0 {
            src_view.scale
        } else {
            drw.scale.abs().max(1e-3)
        };
        let eff_scale = base_scale * zoom;
        let max_det_r = (sw.min(sh) * 0.16).max(16.0);
        let det_r = safe_clamp(r_model * eff_scale, 11.0, max_det_r);
        let r_clip = (det_r / eff_scale.max(1e-6)).max(0.5);

        let (src_cx, src_cy) = map_view_pt(src_view, cu as f32, cv as f32);
        // Match the source callout circle radius exactly to `r_clip` so clamped detail bubbles
        // never show a different source boundary than the magnified circle.
        let src_r = (r_clip * base_scale).max(2.5);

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
        let det_cx = safe_clamp(base_x + off[0], bx + det_r + 2.0, sw - 10.0 - det_r);
        let det_cy = safe_clamp(base_y + off[1], by + det_r + 8.0, sh - 40.0 - det_r);

        let mut visible_segs = Vec::new();
        for s in &src_view.hlr.visible {
            if let Some((u0, v0, u1, v1)) = clip_segment_to_circle(
                s[0] as f64,
                s[1] as f64,
                s[2] as f64,
                s[3] as f64,
                cu,
                cv,
                r_clip,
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
                    r_clip,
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

        let title_text = format!("EINZELHEIT {} ({})", label, format_detail_scale(eff_scale));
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
    render_drawing_svg_with_stale_banner(drw, None)
}

fn render_drawing_svg_with_stale_banner(
    drw: &DrawingOutput,
    stale_banner_detail: Option<&str>,
) -> String {
    let sw = drw.sheet_width_mm;
    let sh = drw.sheet_height_mm;
    let mut svg = String::with_capacity(32 * 1024);

    let _ = writeln!(
        svg,
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {sw:.1} {sh:.1}" width="{sw:.1}mm" height="{sh:.1}mm" style="background:#ffffff;font-family:Arial,Helvetica,sans-serif">"##
    );
    // Machine-readable model & drawing provenance metadata
    if let Some(ref id) = drw.source_identity {
        let _ = writeln!(
            svg,
            r##"<metadata data-doc="{}" data-revision="{}" data-scale="{}" data-units="mm" data-identity-sha256="{}" data-brep-sha256="{}" data-model-revision-sha256="{}" data-model-fingerprint="{}" data-config-sha256="{}" data-pmi-sha256="{}" data-bom-sha256="{}" data-stale-draft="{}"/>"##,
            escape_xml(&id.doc_name),
            escape_xml(&drw.config.revision),
            escape_xml(&drw.scale_label),
            escape_xml(&id.combined_identity_sha256),
            escape_xml(&id.brep_solid_sha256),
            escape_xml(&id.model_revision_sha256),
            escape_xml(&id.part_model_fingerprint),
            escape_xml(&id.drawing_config_sha256),
            escape_xml(&id.pmi_sha256),
            escape_xml(&id.bom_sha256),
            stale_banner_detail.is_some()
        );
    } else if !drw.model_fingerprint.is_empty() {
        let _ = writeln!(
            svg,
            r##"<metadata data-revision="{}" data-scale="{}" data-units="mm" data-model-fingerprint="{}" data-content-fingerprint="{}" data-stale-draft="{}"/>"##,
            escape_xml(&drw.config.revision),
            escape_xml(&drw.scale_label),
            escape_xml(&drw.model_fingerprint),
            escape_xml(&drw.content_fingerprint),
            stale_banner_detail.is_some()
        );
    }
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

    let table_geom = compute_sheet_table_geometry(
        sw,
        sh,
        &drw.config,
        &drw.hole_table,
        drw.detected_knurls.len(),
        drw.pmi_dimensions.len(),
    );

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
            let hatch_lines = compute_section_hatch_lines(
                v,
                &drw.section_contours,
                2.2,
                &drw.config.broken_views,
            );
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

        // DIN ISO 6410-1 thin 270-deg (3/4) thread circles + grouped/individual callouts on aligned orthogonal views
        for ts in projected_threads_for_view(
            v,
            &drw.detected_threads,
            &drw.config.broken_views,
            &table_geom,
        ) {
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
            if let Some(ref callout) = ts.callout {
                let _ = writeln!(
                    svg,
                    r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#155ec2" stroke-width="0.20"/>"##,
                    ts.anchor_x_mm, ts.anchor_y_mm, ts.leader_x_mm, ts.leader_y_mm
                );
                let _ = writeln!(
                    svg,
                    r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#155ec2" stroke-width="0.20"/>"##,
                    ts.leader_x_mm, ts.leader_y_mm, ts.leader_bar_end_x_mm, ts.leader_y_mm
                );
                let _ = writeln!(
                    svg,
                    r##"<text x="{:.2}" y="{:.2}" font-size="2.6" font-weight="bold" fill="#155ec2">{}</text>"##,
                    ts.leader_x_mm + 0.8,
                    ts.leader_y_mm - 0.8,
                    escape_xml(callout)
                );
            }
        }
        // Crisp grouped callout for smooth unthreaded bolt circles (`6× Ø10.5 (TK Ø88)`)
        for bc in projected_smooth_bolt_circles_for_view(
            v,
            &drw.hole_table,
            &drw.config.broken_views,
            &table_geom,
        ) {
            let _ = writeln!(
                svg,
                r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#334155" stroke-width="0.20"/>"##,
                bc.anchor_x_mm, bc.anchor_y_mm, bc.leader_x_mm, bc.leader_y_mm
            );
            let _ = writeln!(
                svg,
                r##"<line x1="{:.2}" y1="{:.2}" x2="{:.2}" y2="{:.2}" stroke="#334155" stroke-width="0.20"/>"##,
                bc.leader_x_mm, bc.leader_y_mm, bc.leader_bar_end_x_mm, bc.leader_y_mm
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.2}" y="{:.2}" font-size="2.6" font-weight="bold" fill="#334155">{}</text>"##,
                bc.leader_x_mm + 0.8,
                bc.leader_y_mm - 0.8,
                escape_xml(&bc.callout)
            );
        }

        // Automatic ISO reference dimensions on front view (lighter slate-gray italic, explicitly "(REF)")
        if v.name == "front" && w_mm > 2.0 && h_mm > 2.0 {
            let (val_w, val_h) = unbroken_view_ref_dims(drw, v);
            let x0 = cx - w_mm * 0.5;
            let x1 = cx + w_mm * 0.5;
            let y_dim = cy + h_mm * 0.5 + 7.0;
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
        let v_scale_lbl = view_scale_label(v, drw);
        let _ = writeln!(
            svg,
            r##"<text x="{cx:.2}" y="{lbl_y:.2}" font-size="3.0" font-weight="bold" fill="#374151" text-anchor="middle">{} ({})</text>"##,
            escape_xml(&v.label),
            escape_xml(&v_scale_lbl)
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
        let arm = safe_clamp(cl.radius_sheet_mm + 2.2, 3.0, 28.0);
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
    if let Some(kn_rect) = table_geom.knurl_table {
        let kx = kn_rect.x_min;
        let kw = kn_rect.width();
        let mut ky = kn_rect.y_min + 3.4;
        let _ = writeln!(
            svg,
            r##"<rect x="{kx:.1}" y="{:.1}" width="{kw:.1}" height="{:.1}" fill="#ffffff" stroke="#9ca3af" stroke-width="0.25"/>"##,
            kn_rect.y_min,
            kn_rect.height()
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{ky:.1}" font-size="2.5" font-weight="bold" fill="#374151">RAENDELUNG (DIN 82)</text>"##,
            kx + 1.5
        );
        ky += 4.2;
        for kn in &drw.detected_knurls {
            let line = fit_text_to_mm(
                &format!(
                    "{}  (D{:.1} x L{:.1} mm)",
                    kn.callout, kn.diameter_mm, kn.length_mm
                ),
                kw - 3.0,
                2.4,
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{ky:.1}" font-size="2.4" font-weight="bold" fill="#155ec2">{}</text>"##,
                kx + 1.5,
                escape_xml(&line)
            );
            ky += 4.6;
        }
    }

    // GD&T Feature Control Frames (Bottom Left inside border, strictly disjoint from views & title block)
    if let Some(gdt_rect) = table_geom.gdt_table {
        let gx = gdt_rect.x_min;
        let gw = gdt_rect.width();
        let _ = writeln!(
            svg,
            r##"<rect x="{gx:.1}" y="{:.1}" width="{gw:.1}" height="{:.1}" fill="#ffffff" stroke="#9ca3af" stroke-width="0.3"/>"##,
            gdt_rect.y_min,
            gdt_rect.height()
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.6" font-weight="bold" fill="#374151">FORM- &amp; LAGETOLERANZEN (ISO 1101)</text>"##,
            gx + 1.5,
            gdt_rect.y_min + 3.4
        );
        let mut gy = gdt_rect.y_min + table_geom.gdt_hdr_h + 0.3;
        let fx = gx + 1.5;
        let note_max_w = (gw - 35.5).max(20.0);
        for g in &drw.config.gdt_callouts {
            let _ = writeln!(
                svg,
                r##"<rect x="{fx:.1}" y="{gy:.1}" width="7.5" height="4.8" fill="#fff" stroke="#111827" stroke-width="0.3"/>"##
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="3.1" fill="#c8102e" text-anchor="middle">{}</text>"##,
                fx + 3.75,
                gy + 3.5,
                escape_xml(g.symbol.unicode_sym())
            );
            let _ = writeln!(
                svg,
                r##"<rect x="{:.1}" y="{gy:.1}" width="15.0" height="4.8" fill="#fff" stroke="#111827" stroke-width="0.3"/>"##,
                fx + 7.5
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="2.6" fill="#111827" text-anchor="middle">{:.3}</text>"##,
                fx + 15.0,
                gy + 3.4,
                g.tolerance_mm
            );
            let _ = writeln!(
                svg,
                r##"<rect x="{:.1}" y="{gy:.1}" width="7.5" height="4.8" fill="#fff" stroke="#111827" stroke-width="0.3"/>"##,
                fx + 22.5
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="2.6" font-weight="bold" fill="#111827" text-anchor="middle">{}</text>"##,
                fx + 26.25,
                gy + 3.4,
                escape_xml(&g.datum)
            );
            let note_raw = format!("{} · {}", g.symbol.label_de(), g.note);
            let note_fit = fit_text_to_mm(&note_raw, note_max_w, 2.2);
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="2.2" fill="#4b5563">{}</text>"##,
                fx + 31.5,
                gy + 3.4,
                escape_xml(&note_fit)
            );
            gy += table_geom.gdt_row_h;
        }
    }

    // Bound PMI Dimensional Tolerances (ISO 10303-242 / ISO 286)
    if let Some(pmi_rect) = table_geom.pmi_dim_table {
        let px = pmi_rect.x_min;
        let pw = pmi_rect.width();
        let _ = writeln!(
            svg,
            r##"<rect x="{px:.1}" y="{:.1}" width="{pw:.1}" height="{:.1}" fill="#ffffff" stroke="#9ca3af" stroke-width="0.25"/>"##,
            pmi_rect.y_min,
            pmi_rect.height()
        );
        let mut py = pmi_rect.y_min + 3.3;
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{py:.1}" font-size="2.4" font-weight="bold" fill="#374151">PMI-MASSTOLERANZEN (ISO 10303-242 / ISO 286)</text>"##,
            px + 1.5
        );
        py += 4.2;
        for dim in &drw.pmi_dimensions {
            let raw_line = if dim.formatted_si.trim().is_empty() {
                format!("#{} {}", dim.step_entity_id, dim.name)
            } else {
                format!("#{} {}: {}", dim.step_entity_id, dim.name, dim.formatted_si)
            };
            let line = fit_text_to_mm(&raw_line, pw - 3.0, 2.2);
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{py:.1}" font-size="2.2" fill="#111827">{}</text>"##,
                px + 1.5,
                escape_xml(&line)
            );
            py += 4.4;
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

    // ISO Title Block (Bottom Right) with optional TitleBlockTemplate overrides (strictly inside border, zero clipping)
    let (tb_company, tb_standard, tb_accent_hex, _tb_accent_rgb, tb_extras) =
        resolve_title_block(&drw.config);
    let tb_x = table_geom.title_block.x_min;
    let tb_y = table_geom.title_block.y_min;
    let tb_w = table_geom.title_block.width();
    let tb_h = table_geom.title_block.height();
    let _ = writeln!(
        svg,
        r##"<rect x="{tb_x:.1}" y="{tb_y:.1}" width="{tb_w:.1}" height="{tb_h:.1}" fill="#ffffff" stroke="#111827" stroke-width="0.55"/>"##
    );
    let _ = writeln!(
        svg,
        r##"<rect x="{tb_x:.1}" y="{tb_y:.1}" width="26" height="9" fill="{tb_accent_hex}"/>"##
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="3.0" font-weight="bold" fill="#ffffff" text-anchor="middle">{}</text>"##,
        tb_x + 13.0,
        tb_y + 5.8,
        escape_xml(&fit_text_to_mm(&tb_company, 24.0, 3.0))
    );
    let _ = writeln!(
        svg,
        r##"<line x1="{tb_x:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#111827" stroke-width="0.35"/>"##,
        tb_y + 9.0,
        tb_x + tb_w,
        tb_y + 9.0
    );
    let _ = writeln!(
        svg,
        r##"<line x1="{tb_x:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#111827" stroke-width="0.35"/>"##,
        tb_y + 16.5,
        tb_x + tb_w,
        tb_y + 16.5
    );
    let _ = writeln!(
        svg,
        r##"<line x1="{tb_x:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#111827" stroke-width="0.30"/>"##,
        tb_y + 23.5,
        tb_x + tb_w,
        tb_y + 23.5
    );
    let title_fit = fit_text_to_mm(&drw.config.title, tb_w - 30.0, 3.4);
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="3.4" font-weight="bold" fill="#111827">{}</text>"##,
        tb_x + 28.5,
        tb_y + 5.9,
        escape_xml(&title_fit)
    );
    let (active_sz, active_orient) = drw.config.active_sheet_size_and_orientation();
    let sheet_lbl = active_sz.label_with_orientation(active_orient);
    let sheet_page_lbl = format!(
        "Blatt {} / {}",
        drw.config.active_sheet_number(),
        drw.config.sheet_count()
    );
    let mat_disp = drw.title_block_material_display();
    let mat_line =
        format_title_block_material_line(mat_disp, &tb_standard, &sheet_page_lbl, tb_w - 5.5, 2.3);
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="2.3" fill="#374151">{}</text>"##,
        tb_x + 2.8,
        tb_y + 13.8,
        escape_xml(&mat_line)
    );
    let drw_date = if drw.config.date_iso.trim().is_empty() {
        current_local_date_iso()
    } else {
        drw.config.date_iso.trim().to_string()
    };
    let row3 = fit_text_to_mm(
        &format!(
            "Zeichn.-Nr.: {} | Rev.: {} | Maßstab: {} (mm) | Datum: {}",
            drw.config.part_number, drw.config.revision, drw.scale_label, drw_date
        ),
        tb_w - 5.5,
        2.2,
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="2.2" fill="#374151">{}</text>"##,
        tb_x + 2.8,
        tb_y + 20.8,
        escape_xml(&row3)
    );
    let mass_disp = drw.title_block_mass_display();
    let row4 = fit_text_to_mm(
        &format!(
            "Masse: {} | {} | {} | {}",
            mass_disp, drw.config.general_tolerance, drw.config.surface_finish, sheet_lbl
        ),
        tb_w - 5.5,
        2.15,
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="2.15" fill="#374151">{}</text>"##,
        tb_x + 2.8,
        tb_y + 28.0,
        escape_xml(&row4)
    );
    if let Some(id_line) = drawing_identity_metadata_line(drw) {
        let id_fit = fit_text_to_mm(&id_line, tb_w - 5.5, 1.75);
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="1.75" fill="#6b7280">{}</text>"##,
            tb_x + 2.8,
            tb_y + 32.4,
            escape_xml(&id_fit)
        );
    }
    if !tb_extras.is_empty() {
        let _ = writeln!(
            svg,
            r##"<line x1="{tb_x:.1}" y1="{:.1}" x2="{:.1}" y2="{:.1}" stroke="#111827" stroke-width="0.30"/>"##,
            tb_y + 34.0,
            tb_x + tb_w,
            tb_y + 34.0
        );
        let extra_line = fit_text_to_mm(&format_title_block_extras(&tb_extras), tb_w - 5.5, 2.2);
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.2" fill="#374151">{}</text>"##,
            tb_x + 2.8,
            tb_y + 38.0,
            escape_xml(&extra_line)
        );
    }

    if let Some(bom_rect) = table_geom.bom_table {
        let row_h = table_geom.bom_row_h;
        let bom_y = bom_rect.y_min;
        let bom_h = bom_rect.height();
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
            r##"<text x="{:.1}" y="{:.1}" font-size="2.3" font-weight="bold" fill="#111827">Pos | Art.-Nr. | Benennung | Menge | Masse</text>"##,
            tb_x + 2.0,
            bom_y + 3.1
        );
        for (idx, item) in drw.config.bom_items.iter().enumerate() {
            let ry = bom_y + row_h * ((idx + 1) as f64);
            let _ = writeln!(
                svg,
                r##"<line x1="{tb_x:.1}" y1="{ry:.1}" x2="{:.1}" y2="{ry:.1}" stroke="#9ca3af" stroke-width="0.2"/>"##,
                tb_x + tb_w
            );
            let bom_mass_disp = item.total_mass_display();
            let bom_row_txt = fit_text_to_mm(
                &format!(
                    "{} | {} | {} | {}x | {}",
                    item.item_no, item.part_number, item.name, item.quantity, bom_mass_disp
                ),
                tb_w - 4.0,
                2.2,
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="2.2" fill="#1f2937">{}</text>"##,
                tb_x + 2.0,
                ry + 3.1,
                escape_xml(&bom_row_txt)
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

    // Automatic DIN-style Hole Table (`BOHRUNGSTABELLE`) + callout tags on each hole's projected view
    if let Some(ht_rect) = table_geom.hole_table {
        let ht_plan = build_hole_table_render_plan(&drw.hole_table, table_geom.hole_max_data_rows);
        let fallback_view = hole_table_callout_view(drw);
        for (call_idx, &orig_idx) in ht_plan.callout_indices.iter().enumerate() {
            let Some(h) = drw.hole_table.get(orig_idx) else {
                continue;
            };
            let Some(tv) = drw
                .views
                .iter()
                .find(|v| v.name == h.view_name)
                .or(fallback_view)
            else {
                continue;
            };
            let (hu, hv) =
                remap_uv_for_broken_view(&tv.name, h.x_mm, h.y_mm, &drw.config.broken_views);
            let (hx, hy) = map_view_pt(tv, hu as f32, hv as f32);
            let ang = -std::f64::consts::FRAC_PI_4 + (call_idx as f64) * 0.55;
            let dist = safe_clamp(h.diameter_mm * 0.5 * tv.scale + 5.0, 6.0, 14.0);
            let lx = safe_clamp(hx + dist * ang.cos(), bx + 6.0, bx + bw - 14.0);
            let ly = safe_clamp(hy + dist * ang.sin(), by + 10.0, by + bh - 10.0);
            let _ = writeln!(
                svg,
                r##"<line x1="{hx:.2}" y1="{hy:.2}" x2="{lx:.2}" y2="{ly:.2}" stroke="#155ec2" stroke-width="0.22"/><circle cx="{hx:.2}" cy="{hy:.2}" r="0.55" fill="#155ec2"/><text x="{:.2}" y="{:.2}" font-size="2.6" font-weight="bold" fill="#155ec2">{}</text>"##,
                lx + 1.0,
                ly - 0.6,
                escape_xml(&h.tag)
            );
        }
        let row_h = table_geom.hole_row_h;
        let ht_y = ht_rect.y_min;
        let ht_h = ht_rect.height();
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
            r##"<text x="{:.1}" y="{:.1}" font-size="2.3" font-weight="bold" fill="#111827">{}</text>"##,
            tb_x + 2.0,
            ht_y + 2.8,
            escape_xml(&fit_text_to_mm(&ht_plan.title, tb_w - 4.0, 2.3))
        );
        let hdr_y = ht_y + row_h;
        let _ = writeln!(
            svg,
            r##"<rect x="{tb_x:.1}" y="{hdr_y:.1}" width="{tb_w:.1}" height="{row_h:.1}" fill="#f3f4f6" stroke="#111827" stroke-width="0.25"/>"##
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.15" font-weight="bold" fill="#111827">{}</text>"##,
            tb_x + 2.0,
            hdr_y + 2.8,
            escape_xml(&fit_text_to_mm(ht_plan.header, tb_w - 4.0, 2.15))
        );
        for (idx, raw_row) in ht_plan.rows.iter().enumerate() {
            let ry = ht_y + row_h * ((idx + 2) as f64);
            if ry + row_h > ht_y + ht_h + 0.15 {
                break;
            }
            let _ = writeln!(
                svg,
                r##"<line x1="{tb_x:.1}" y1="{ry:.1}" x2="{:.1}" y2="{ry:.1}" stroke="#9ca3af" stroke-width="0.2"/>"##,
                tb_x + tb_w
            );
            let row_txt = fit_text_to_mm(raw_row, tb_w - 4.0, 2.05);
            let _ = writeln!(
                svg,
                r##"<text x="{:.1}" y="{:.1}" font-size="2.05" fill="#1f2937">{}</text>"##,
                tb_x + 2.0,
                ry + 2.8,
                escape_xml(&row_txt)
            );
        }
    }

    if let Some(detail) = stale_banner_detail {
        let banner_w = (bw - 6.0).max(160.0);
        let _ = writeln!(
            svg,
            r##"<rect x="{:.1}" y="{:.1}" width="{banner_w:.1}" height="12.5" fill="#fee2e2" stroke="#b91c1c" stroke-width="0.9"/>"##,
            bx + 3.0,
            by + 9.5
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="4.0" font-weight="bold" fill="#991b1b" text-anchor="middle">{}</text>"##,
            bx + 3.0 + banner_w * 0.5,
            by + 15.2,
            escape_xml(STALE_DRAFT_BANNER_TEXT)
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.3" font-weight="bold" fill="#7f1d1d" text-anchor="middle">{}</text>"##,
            bx + 3.0 + banner_w * 0.5,
            by + 20.0,
            escape_xml(detail)
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="13.5" font-weight="bold" fill="#b91c1c" fill-opacity="0.18" text-anchor="middle" transform="rotate(-24 {:.1} {:.1})">{}</text>"##,
            sw * 0.5,
            sh * 0.55,
            sw * 0.5,
            sh * 0.55,
            escape_xml(STALE_DRAFT_BANNER_TEXT)
        );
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
            '–' | '—' => "-",
            '×' => "x",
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
    export_drawing_pdf_with_stale_banner(drw, None)
}

fn export_drawing_pdf_with_stale_banner(
    drw: &DrawingOutput,
    stale_banner_detail: Option<&str>,
) -> Vec<u8> {
    if drw.config.sheets.len() <= 1 {
        const MM_TO_PT: f64 = 72.0 / 25.4;
        let pages = vec![(
            drw.sheet_width_mm * MM_TO_PT,
            drw.sheet_height_mm * MM_TO_PT,
            build_drawing_pdf_page_stream(drw, stale_banner_detail),
        )];
        return assemble_multipage_pdf(&pages);
    }
    let sheet_count = drw.config.sheets.len().min(MAX_DRAWING_SHEETS);
    let mut pages: Vec<(f64, f64, String)> = Vec::with_capacity(sheet_count);
    const MM_TO_PT: f64 = 72.0 / 25.4;
    // Page 1: full primary sheet
    pages.push((
        drw.sheet_width_mm * MM_TO_PT,
        drw.sheet_height_mm * MM_TO_PT,
        build_drawing_pdf_page_stream(drw, stale_banner_detail),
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
        let stream = build_continuation_pdf_page_stream(
            drw,
            spec,
            idx + 1,
            sheet_count,
            sw,
            sh,
            stale_banner_detail,
        );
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
                build_drawing_pdf_page_stream(drw, None),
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
    stale_banner_detail: Option<&str>,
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
                "Pos {} | {}x {} | {} | {}",
                row.item_no,
                row.quantity,
                row.name,
                row.material,
                row.total_mass_display()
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
            "Blatt {} / {} | {} | {} (mm)",
            spec.sheet_number.max(sheet_idx_1based as u32),
            total_sheets,
            spec.size.label_with_orientation(spec.orientation),
            scale_txt
        ))
    );
    if let Some(detail) = stale_banner_detail {
        let banner_w = (bw - 6.0).max(120.0);
        let _ = writeln!(
            content,
            "0.99 0.89 0.89 rg {:.2} {:.2} {:.2} {:.2} re f 0.72 0.11 0.11 RG 1.8 w {:.2} {:.2} {:.2} {:.2} re S",
            x_pdf(bx + 3.0),
            y_pdf(by + 21.0),
            banner_w * MM_TO_PT,
            11.0 * MM_TO_PT,
            x_pdf(bx + 3.0),
            y_pdf(by + 21.0),
            banner_w * MM_TO_PT,
            11.0 * MM_TO_PT
        );
        let _ = writeln!(
            content,
            "BT /F1 10.5 Tf 0.60 0.10 0.10 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(bx + 6.0),
            y_pdf(by + 15.0),
            pdf_escape(STALE_DRAFT_BANNER_TEXT)
        );
        let _ = writeln!(
            content,
            "BT /F1 6.5 Tf 0.50 0.10 0.10 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(bx + 6.0),
            y_pdf(by + 19.5),
            pdf_escape(detail)
        );
    }
    content
}

fn build_drawing_pdf_page_stream(drw: &DrawingOutput, stale_banner_detail: Option<&str>) -> String {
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

    let table_geom = compute_sheet_table_geometry(
        drw.sheet_width_mm,
        drw.sheet_height_mm,
        &drw.config,
        &drw.hole_table,
        drw.detected_knurls.len(),
        drw.pmi_dimensions.len(),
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
            let hatch_lines = compute_section_hatch_lines(
                v,
                &drw.section_contours,
                2.2,
                &drw.config.broken_views,
            );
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

        // DIN ISO 6410-1 thin 270-deg (3/4) thread arcs + grouped/individual callouts in PDF
        let view_threads = projected_threads_for_view(
            v,
            &drw.detected_threads,
            &drw.config.broken_views,
            &table_geom,
        );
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
                if let Some(ref callout) = ts.callout {
                    let _ = writeln!(
                        content,
                        "0.08 0.37 0.76 RG 0.45 w {:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l S",
                        x_pdf(ts.anchor_x_mm),
                        y_pdf(ts.anchor_y_mm),
                        x_pdf(ts.leader_x_mm),
                        y_pdf(ts.leader_y_mm),
                        x_pdf(ts.leader_bar_end_x_mm),
                        y_pdf(ts.leader_y_mm)
                    );
                    let _ = writeln!(
                        content,
                        "BT /F1 7.2 Tf 0.08 0.37 0.76 rg {:.2} {:.2} Td ({}) Tj ET",
                        x_pdf(ts.leader_x_mm + 0.8),
                        y_pdf(ts.leader_y_mm - 0.8),
                        pdf_escape(callout)
                    );
                }
            }
        }
        // Crisp grouped callout for smooth unthreaded bolt circles in PDF
        for bc in projected_smooth_bolt_circles_for_view(
            v,
            &drw.hole_table,
            &drw.config.broken_views,
            &table_geom,
        ) {
            let _ = writeln!(
                content,
                "0.20 0.25 0.33 RG 0.45 w {:.2} {:.2} m {:.2} {:.2} l {:.2} {:.2} l S",
                x_pdf(bc.anchor_x_mm),
                y_pdf(bc.anchor_y_mm),
                x_pdf(bc.leader_x_mm),
                y_pdf(bc.leader_y_mm),
                x_pdf(bc.leader_bar_end_x_mm),
                y_pdf(bc.leader_y_mm)
            );
            let _ = writeln!(
                content,
                "BT /F1 7.0 Tf 0.20 0.25 0.33 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(bc.leader_x_mm + 0.8),
                y_pdf(bc.leader_y_mm - 0.8),
                pdf_escape(&bc.callout)
            );
        }

        // Automatic ISO (REF) bounding dimensions on front view in lighter slate-gray italic (/F2)
        if v.name == "front" && w_mm > 2.0 && h_mm > 2.0 {
            let (val_w, val_h) = unbroken_view_ref_dims(drw, v);
            let x0 = cx - w_mm * 0.5;
            let x1 = cx + w_mm * 0.5;
            let y_dim = cy + h_mm * 0.5 + 7.0;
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
        let v_scale_lbl = view_scale_label(v, drw);
        let _ = writeln!(
            content,
            "BT /F1 8 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td ({} ({})) Tj ET",
            x_pdf(v.center_mm[0] - 20.0),
            y_pdf(lbl_y),
            pdf_escape(&v.label),
            pdf_escape(&v_scale_lbl)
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
            let arm = safe_clamp(cl.radius_sheet_mm + 2.2, 3.0, 28.0);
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

    // Title block with optional TitleBlockTemplate overrides (exact parity with SVG layout)
    let (tb_company, tb_standard, _tb_accent_hex, (ar, ag, ab), tb_extras) =
        resolve_title_block(&drw.config);
    let tb_x = table_geom.title_block.x_min;
    let tb_y = table_geom.title_block.y_min;
    let tb_w = table_geom.title_block.width();
    let tb_h = table_geom.title_block.height();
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
        y_pdf(tb_y + 9.0),
        26.0 * MM_TO_PT,
        9.0 * MM_TO_PT
    );
    let _ = writeln!(
        content,
        "BT /F1 8.0 Tf 1 1 1 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 2.5),
        y_pdf(tb_y + 6.0),
        pdf_escape(&fit_text_to_mm(&tb_company, 24.0, 3.0))
    );
    let _ = writeln!(
        content,
        "BT /F1 9.0 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 28.5),
        y_pdf(tb_y + 6.0),
        pdf_escape(&fit_text_to_mm(&drw.config.title, tb_w - 30.0, 3.4))
    );
    let (active_sz, active_orient) = drw.config.active_sheet_size_and_orientation();
    let pdf_sheet_lbl = active_sz.label_with_orientation(active_orient);
    let pdf_sheet_page = format!(
        "Blatt {} / {}",
        drw.config.active_sheet_number(),
        drw.config.sheet_count()
    );
    let pdf_mat_disp = drw.title_block_material_display();
    let pdf_mat_line = format_title_block_material_line(
        pdf_mat_disp,
        &tb_standard,
        &pdf_sheet_page,
        tb_w - 5.5,
        2.3,
    );
    let _ = writeln!(
        content,
        "BT /F1 6.8 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 2.8),
        y_pdf(tb_y + 13.8),
        pdf_escape(&pdf_mat_line)
    );
    let pdf_drw_date = if drw.config.date_iso.trim().is_empty() {
        current_local_date_iso()
    } else {
        drw.config.date_iso.trim().to_string()
    };
    let pdf_row3 = fit_text_to_mm(
        &format!(
            "Nr: {} | Rev: {} | Massstab: {} (mm) | Datum: {}",
            drw.config.part_number, drw.config.revision, drw.scale_label, pdf_drw_date
        ),
        tb_w - 5.5,
        2.2,
    );
    let _ = writeln!(
        content,
        "BT /F1 6.4 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 2.8),
        y_pdf(tb_y + 20.8),
        pdf_escape(&pdf_row3)
    );
    let pdf_mass_disp = drw.title_block_mass_display();
    let pdf_row4 = fit_text_to_mm(
        &format!(
            "Masse: {} | {} | {} | {}",
            pdf_mass_disp, drw.config.general_tolerance, drw.config.surface_finish, pdf_sheet_lbl
        ),
        tb_w - 5.5,
        2.15,
    );
    let _ = writeln!(
        content,
        "BT /F1 6.3 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 2.8),
        y_pdf(tb_y + 28.0),
        pdf_escape(&pdf_row4)
    );
    if let Some(id_line) = drawing_identity_metadata_line(drw) {
        let _ = writeln!(
            content,
            "BT /F1 5.0 Tf 0.38 0.42 0.48 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(tb_x + 2.8),
            y_pdf(tb_y + 32.4),
            pdf_escape(&fit_text_to_mm(&id_line, tb_w - 5.5, 1.75))
        );
    }
    if !tb_extras.is_empty() {
        let extra_line = fit_text_to_mm(&format_title_block_extras(&tb_extras), tb_w - 5.5, 2.2);
        let _ = writeln!(
            content,
            "0.07 0.09 0.13 RG 0.6 w {:.2} {:.2} m {:.2} {:.2} l S",
            x_pdf(tb_x),
            y_pdf(tb_y + 34.0),
            x_pdf(tb_x + tb_w),
            y_pdf(tb_y + 34.0)
        );
        let _ = writeln!(
            content,
            "BT /F1 6.4 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(tb_x + 2.8),
            y_pdf(tb_y + 38.0),
            pdf_escape(&extra_line)
        );
    }

    // DIN 82 Knurling callouts in PDF
    if let Some(kn_rect) = table_geom.knurl_table {
        let kx = kn_rect.x_min;
        let kw = kn_rect.width();
        let mut ky = kn_rect.y_min + 3.4;
        let _ = writeln!(
            content,
            "0.6 0.64 0.69 RG 0.5 w {:.2} {:.2} {:.2} {:.2} re S",
            x_pdf(kx),
            y_pdf(kn_rect.y_max),
            kw * MM_TO_PT,
            kn_rect.height() * MM_TO_PT
        );
        let _ = writeln!(
            content,
            "BT /F1 7.0 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td (RAENDELUNG DIN 82) Tj ET",
            x_pdf(kx + 1.5),
            y_pdf(ky)
        );
        ky += 4.2;
        for kn in &drw.detected_knurls {
            let line = fit_text_to_mm(
                &format!(
                    "{} D{:.1} x L{:.1} mm",
                    kn.callout, kn.diameter_mm, kn.length_mm
                ),
                kw - 3.0,
                2.4,
            );
            let _ = writeln!(
                content,
                "BT /F1 6.8 Tf 0.08 0.37 0.76 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(kx + 1.5),
                y_pdf(ky),
                pdf_escape(&line)
            );
            ky += 4.6;
        }
    }

    // GD&T Feature Control Frames in PDF
    if let Some(gdt_rect) = table_geom.gdt_table {
        let gx = gdt_rect.x_min;
        let gw = gdt_rect.width();
        let _ = writeln!(
            content,
            "0.6 0.64 0.69 RG 0.5 w {:.2} {:.2} {:.2} {:.2} re S",
            x_pdf(gx),
            y_pdf(gdt_rect.y_max),
            gw * MM_TO_PT,
            gdt_rect.height() * MM_TO_PT
        );
        let _ = writeln!(
            content,
            "BT /F1 7.0 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td (FORM- & LAGETOLERANZEN ISO 1101) Tj ET",
            x_pdf(gx + 1.5),
            y_pdf(gdt_rect.y_min + 3.4)
        );
        let mut gy = gdt_rect.y_min + table_geom.gdt_hdr_h + 0.3;
        let fx = gx + 1.5;
        let line_max_w = (gw - 3.0).max(30.0);
        for g in &drw.config.gdt_callouts {
            let _ = writeln!(
                content,
                "0.07 0.09 0.13 RG 0.6 w {:.2} {:.2} {:.2} {:.2} re S {:.2} {:.2} {:.2} {:.2} re S {:.2} {:.2} {:.2} {:.2} re S",
                x_pdf(fx), y_pdf(gy + 4.8), 10.0 * MM_TO_PT, 4.8 * MM_TO_PT,
                x_pdf(fx + 10.0), y_pdf(gy + 4.8), 14.0 * MM_TO_PT, 4.8 * MM_TO_PT,
                x_pdf(fx + 24.0), y_pdf(gy + 4.8), 8.0 * MM_TO_PT, 4.8 * MM_TO_PT,
            );
            let txt = fit_text_to_mm(
                &format!(
                    "[{} | {:.3} | {}] {}",
                    g.symbol.ascii_code(),
                    g.tolerance_mm,
                    g.datum,
                    g.note
                ),
                line_max_w,
                2.2,
            );
            let _ = writeln!(
                content,
                "BT /F1 6.5 Tf 0.1 0.1 0.1 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(fx + 1.0),
                y_pdf(gy + 3.4),
                pdf_escape(&txt)
            );
            gy += table_geom.gdt_row_h;
        }
    }

    // Bound PMI Dimensional Tolerances in PDF
    if let Some(pmi_rect) = table_geom.pmi_dim_table {
        let px = pmi_rect.x_min;
        let pw = pmi_rect.width();
        let _ = writeln!(
            content,
            "0.6 0.64 0.69 RG 0.5 w {:.2} {:.2} {:.2} {:.2} re S",
            x_pdf(px),
            y_pdf(pmi_rect.y_max),
            pw * MM_TO_PT,
            pmi_rect.height() * MM_TO_PT
        );
        let mut py = pmi_rect.y_min + 3.3;
        let _ = writeln!(
            content,
            "BT /F1 6.8 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td (PMI-MASSTOLERANZEN ISO 10303-242) Tj ET",
            x_pdf(px + 1.5),
            y_pdf(py)
        );
        py += 4.2;
        for dim in &drw.pmi_dimensions {
            let raw_line = if dim.formatted_si.trim().is_empty() {
                format!("#{} {}", dim.step_entity_id, dim.name)
            } else {
                format!("#{} {}: {}", dim.step_entity_id, dim.name, dim.formatted_si)
            };
            let line = fit_text_to_mm(&raw_line, pw - 3.0, 2.2);
            let _ = writeln!(
                content,
                "BT /F1 6.5 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(px + 1.5),
                y_pdf(py),
                pdf_escape(&line)
            );
            py += 4.4;
        }
    }

    // BOM Table & Numbered Balloons with leader lines in PDF
    if let Some(bom_rect) = table_geom.bom_table {
        let row_h = table_geom.bom_row_h;
        let bom_y = bom_rect.y_min;
        let bom_h = bom_rect.height();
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
            "BT /F1 6.5 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td (Pos | Art.-Nr. | Benennung | Menge | Masse) Tj ET",
            x_pdf(tb_x + 2.0),
            y_pdf(bom_y + 3.1)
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
            let bom_mass_disp = item.total_mass_display();
            let row_txt = fit_text_to_mm(
                &format!(
                    "{} | {} | {} | {}x | {}",
                    item.item_no, item.part_number, item.name, item.quantity, bom_mass_disp
                ),
                tb_w - 4.0,
                2.2,
            );
            let _ = writeln!(
                content,
                "BT /F1 6.2 Tf 0.12 0.16 0.22 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(tb_x + 2.0),
                y_pdf(ry + 3.1),
                pdf_escape(&row_txt)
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
    if let Some(ht_rect) = table_geom.hole_table {
        let ht_plan = build_hole_table_render_plan(&drw.hole_table, table_geom.hole_max_data_rows);
        let fallback_view = hole_table_callout_view(drw);
        for (call_idx, &orig_idx) in ht_plan.callout_indices.iter().enumerate() {
            let Some(h) = drw.hole_table.get(orig_idx) else {
                continue;
            };
            let Some(tv) = drw
                .views
                .iter()
                .find(|v| v.name == h.view_name)
                .or(fallback_view)
            else {
                continue;
            };
            let (hu, hv) =
                remap_uv_for_broken_view(&tv.name, h.x_mm, h.y_mm, &drw.config.broken_views);
            let (hx, hy) = map_view_pt(tv, hu as f32, hv as f32);
            let ang = -std::f64::consts::FRAC_PI_4 + (call_idx as f64) * 0.55;
            let dist = safe_clamp(h.diameter_mm * 0.5 * tv.scale + 5.0, 6.0, 14.0);
            let lx = safe_clamp(hx + dist * ang.cos(), bx + 6.0, bx + bw - 14.0);
            let ly = safe_clamp(hy + dist * ang.sin(), by + 10.0, by + bh - 10.0);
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
        let row_h = table_geom.hole_row_h;
        let ht_y = ht_rect.y_min;
        let ht_h = ht_rect.height();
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
            "BT /F1 6.5 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(tb_x + 2.0),
            y_pdf(ht_y + 2.8),
            pdf_escape(&fit_text_to_mm(&ht_plan.title, tb_w - 4.0, 2.3))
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
            "BT /F1 6.0 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(tb_x + 2.0),
            y_pdf(hdr_y + 2.8),
            pdf_escape(&fit_text_to_mm(ht_plan.header, tb_w - 4.0, 2.15))
        );
        for (idx, raw_row) in ht_plan.rows.iter().enumerate() {
            let ry = ht_y + row_h * ((idx + 2) as f64);
            if ry + row_h > ht_y + ht_h + 0.15 {
                break;
            }
            let _ = writeln!(
                content,
                "0.6 0.64 0.69 RG 0.4 w {:.2} {:.2} m {:.2} {:.2} l S",
                x_pdf(tb_x),
                y_pdf(ry),
                x_pdf(tb_x + tb_w),
                y_pdf(ry)
            );
            let row_txt = fit_text_to_mm(raw_row, tb_w - 4.0, 2.05);
            let _ = writeln!(
                content,
                "BT /F1 6.0 Tf 0.12 0.16 0.22 rg {:.2} {:.2} Td ({}) Tj ET",
                x_pdf(tb_x + 2.0),
                y_pdf(ry + 2.8),
                pdf_escape(&row_txt)
            );
        }
    }

    if let Some(detail) = stale_banner_detail {
        let banner_w = (bw - 6.0).max(160.0);
        let _ = writeln!(
            content,
            "0.99 0.89 0.89 rg {:.2} {:.2} {:.2} {:.2} re f 0.72 0.11 0.11 RG 1.8 w {:.2} {:.2} {:.2} {:.2} re S",
            x_pdf(bx + 3.0),
            y_pdf(by + 21.5),
            banner_w * MM_TO_PT,
            12.0 * MM_TO_PT,
            x_pdf(bx + 3.0),
            y_pdf(by + 21.5),
            banner_w * MM_TO_PT,
            12.0 * MM_TO_PT
        );
        let _ = writeln!(
            content,
            "BT /F1 11.0 Tf 0.60 0.10 0.10 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(bx + 6.0),
            y_pdf(by + 15.0),
            pdf_escape(STALE_DRAFT_BANNER_TEXT)
        );
        let _ = writeln!(
            content,
            "BT /F1 6.8 Tf 0.50 0.10 0.10 rg {:.2} {:.2} Td ({}) Tj ET",
            x_pdf(bx + 6.0),
            y_pdf(by + 19.8),
            pdf_escape(detail)
        );
        let cx_pt = x_pdf(drw.sheet_width_mm * 0.22);
        let cy_pt = y_pdf(drw.sheet_height_mm * 0.62);
        let _ = writeln!(
            content,
            "q 0.9135 0.4067 -0.4067 0.9135 {cx_pt:.2} {cy_pt:.2} cm BT /F1 20 Tf 0.85 0.14 0.14 rg 0 0 Td ({}) Tj ET Q",
            pdf_escape(STALE_DRAFT_BANNER_TEXT)
        );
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
            '–' | '—' => out.push('-'),
            '×' => out.push('x'),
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
    export_drawing_dxf_with_stale_banner(drw, None)
}

fn export_drawing_dxf_with_stale_banner(
    drw: &DrawingOutput,
    stale_banner_detail: Option<&str>,
) -> String {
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
         0\nTABLE\n2\nLAYER\n70\n17\n\
         0\nLAYER\n2\nBORDER\n70\n0\n62\n7\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nVISIBLE\n70\n0\n62\n7\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nHIDDEN\n70\n0\n62\n8\n6\nDASHED\n\
         0\nLAYER\n2\nCENTER\n70\n0\n62\n1\n6\nCENTER\n\
         0\nLAYER\n2\nCENTERLINES\n70\n0\n62\n3\n6\nCENTER\n\
         0\nLAYER\n2\nHATCH\n70\n0\n62\n8\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nTHREADS\n70\n0\n62\n3\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nKNURL\n70\n0\n62\n5\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nDIMENSIONS\n70\n0\n62\n7\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nDIMENSIONS_REF\n70\n0\n62\n8\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nDATUMS\n70\n0\n62\n1\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nGDT\n70\n0\n62\n1\n6\nCONTINUOUS\n\
         0\nLAYER\n2\nWELDS\n70\n0\n62\n7\n6\nCONTINUOUS\n\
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
            "CENTER" | "CENTERLINES" => "6\nCENTER\n",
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

    let table_geom = compute_sheet_table_geometry(
        drw.sheet_width_mm,
        drw.sheet_height_mm,
        &drw.config,
        &drw.hole_table,
        drw.detected_knurls.len(),
        drw.pmi_dimensions.len(),
    );
    let (tb_company, tb_standard, _tb_hex, _tb_rgb, tb_extras) = resolve_title_block(&drw.config);
    let tb_x = table_geom.title_block.x_min;
    let tb_y = table_geom.title_block.y_min;
    let tb_w = table_geom.title_block.width();
    let tb_h = table_geom.title_block.height();
    emit_rect(&mut dxf, "BORDER", 7, tb_x, tb_y, tb_w, tb_h);
    emit_line(
        &mut dxf,
        "BORDER",
        7,
        tb_x,
        tb_y + 9.0,
        tb_x + tb_w,
        tb_y + 9.0,
    );
    emit_line(
        &mut dxf,
        "BORDER",
        7,
        tb_x,
        tb_y + 16.5,
        tb_x + tb_w,
        tb_y + 16.5,
    );
    emit_line(
        &mut dxf,
        "BORDER",
        7,
        tb_x,
        tb_y + 23.5,
        tb_x + tb_w,
        tb_y + 23.5,
    );
    emit_text(
        &mut dxf,
        "BORDER",
        7,
        tb_x + 2.8,
        tb_y + 5.9,
        3.0,
        &fit_text_to_mm(
            &format!("{tb_company} | {}", drw.config.title),
            tb_w - 5.5,
            3.0,
        ),
    );
    let (active_sz, active_orient) = drw.config.active_sheet_size_and_orientation();
    let dxf_sheet_lbl = active_sz.label_with_orientation(active_orient);
    let dxf_sheet_page = format!(
        "Blatt {} / {}",
        drw.config.active_sheet_number(),
        drw.config.sheet_count()
    );
    let dxf_mat_disp = drw.title_block_material_display();
    let dxf_mat_line = format_title_block_material_line(
        dxf_mat_disp,
        &tb_standard,
        &dxf_sheet_page,
        tb_w - 5.5,
        2.3,
    );
    emit_text(
        &mut dxf,
        "BORDER",
        7,
        tb_x + 2.8,
        tb_y + 13.8,
        2.3,
        &dxf_mat_line,
    );
    let dxf_drw_date = if drw.config.date_iso.trim().is_empty() {
        current_local_date_iso()
    } else {
        drw.config.date_iso.trim().to_string()
    };
    let dxf_row3 = fit_text_to_mm(
        &format!(
            "Nr: {} | Rev: {} | {} (mm) | Datum: {}",
            drw.config.part_number, drw.config.revision, drw.scale_label, dxf_drw_date
        ),
        tb_w - 5.5,
        2.2,
    );
    emit_text(
        &mut dxf,
        "BORDER",
        7,
        tb_x + 2.8,
        tb_y + 20.8,
        2.2,
        &dxf_row3,
    );
    let dxf_mass_disp = drw.title_block_mass_display();
    let dxf_row4 = fit_text_to_mm(
        &format!(
            "Masse: {} | {} | {} | {}",
            dxf_mass_disp, drw.config.general_tolerance, drw.config.surface_finish, dxf_sheet_lbl
        ),
        tb_w - 5.5,
        2.15,
    );
    emit_text(
        &mut dxf,
        "BORDER",
        7,
        tb_x + 2.8,
        tb_y + 28.0,
        2.15,
        &dxf_row4,
    );
    if let Some(id_line) = drawing_identity_metadata_line(drw) {
        emit_text(
            &mut dxf,
            "BORDER",
            8,
            tb_x + 2.8,
            tb_y + 32.4,
            1.75,
            &fit_text_to_mm(&id_line, tb_w - 5.5, 1.75),
        );
    }
    if !tb_extras.is_empty() {
        emit_line(
            &mut dxf,
            "BORDER",
            7,
            tb_x,
            tb_y + 34.0,
            tb_x + tb_w,
            tb_y + 34.0,
        );
        let extra_line = fit_text_to_mm(&format_title_block_extras(&tb_extras), tb_w - 5.5, 2.2);
        emit_text(
            &mut dxf,
            "BORDER",
            7,
            tb_x + 2.8,
            tb_y + 38.0,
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
            for h in
                compute_section_hatch_lines(v, &drw.section_contours, 2.2, &drw.config.broken_views)
            {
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

        // DIN ISO 6410-1 thin 270-deg (3/4) thread arcs (true DXF ARC + grouped/individual TEXT entities)
        for ts in projected_threads_for_view(
            v,
            &drw.detected_threads,
            &drw.config.broken_views,
            &table_geom,
        ) {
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
            if let Some(ref callout) = ts.callout {
                emit_line(
                    &mut dxf,
                    "THREADS",
                    5,
                    ts.anchor_x_mm,
                    ts.anchor_y_mm,
                    ts.leader_x_mm,
                    ts.leader_y_mm,
                );
                emit_line(
                    &mut dxf,
                    "THREADS",
                    5,
                    ts.leader_x_mm,
                    ts.leader_y_mm,
                    ts.leader_bar_end_x_mm,
                    ts.leader_y_mm,
                );
                emit_text(
                    &mut dxf,
                    "THREADS",
                    5,
                    ts.leader_x_mm + 0.8,
                    ts.leader_y_mm - 0.8,
                    2.5,
                    callout,
                );
            }
        }
        // Crisp grouped callout for smooth unthreaded bolt circles (DIMENSIONS layer, NEVER THREADS!)
        for bc in projected_smooth_bolt_circles_for_view(
            v,
            &drw.hole_table,
            &drw.config.broken_views,
            &table_geom,
        ) {
            emit_line(
                &mut dxf,
                "DIMENSIONS",
                7,
                bc.anchor_x_mm,
                bc.anchor_y_mm,
                bc.leader_x_mm,
                bc.leader_y_mm,
            );
            emit_line(
                &mut dxf,
                "DIMENSIONS",
                7,
                bc.leader_x_mm,
                bc.leader_y_mm,
                bc.leader_bar_end_x_mm,
                bc.leader_y_mm,
            );
            emit_text(
                &mut dxf,
                "DIMENSIONS",
                7,
                bc.leader_x_mm + 0.8,
                bc.leader_y_mm - 0.8,
                2.5,
                &bc.callout,
            );
        }

        // Automatic ISO (REF) bounding dimensions on front view (light gray ACI 8 + italic oblique 12 deg)
        if v.name == "front" && w_mm > 2.0 && h_mm > 2.0 {
            let (val_w, val_h) = unbroken_view_ref_dims(drw, v);
            let x0 = cx - w_mm * 0.5;
            let x1 = cx + w_mm * 0.5;
            let y_dim = cy + h_mm * 0.5 + 7.0;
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
        let v_scale_lbl = view_scale_label(v, drw);
        emit_text(
            &mut dxf,
            "BORDER",
            7,
            cx - 18.0,
            lbl_y,
            2.8,
            &format!("{} ({})", v.label, v_scale_lbl),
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
        let arm = safe_clamp(cl.radius_sheet_mm + 2.2, 3.0, 28.0);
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
    if let Some(kn_rect) = table_geom.knurl_table {
        let kx = kn_rect.x_min;
        let kw = kn_rect.width();
        emit_rect(
            &mut dxf,
            "KNURL",
            8,
            kx,
            kn_rect.y_min,
            kw,
            kn_rect.height(),
        );
        let mut ky = kn_rect.y_min + 3.4;
        emit_text(&mut dxf, "KNURL", 5, kx + 1.5, ky, 2.4, "RAENDELUNG DIN 82");
        ky += 4.2;
        for kn in &drw.detected_knurls {
            let line = fit_text_to_mm(
                &format!(
                    "{} D{:.1} x L{:.1} mm",
                    kn.callout, kn.diameter_mm, kn.length_mm
                ),
                kw - 3.0,
                2.4,
            );
            emit_text(&mut dxf, "KNURL", 5, kx + 1.5, ky, 2.4, &line);
            ky += 4.6;
        }
    }

    // GD&T Feature Control Frames in DXF
    if let Some(gdt_rect) = table_geom.gdt_table {
        let gx = gdt_rect.x_min;
        let gw = gdt_rect.width();
        emit_rect(
            &mut dxf,
            "GDT",
            8,
            gx,
            gdt_rect.y_min,
            gw,
            gdt_rect.height(),
        );
        emit_text(
            &mut dxf,
            "GDT",
            1,
            gx + 1.5,
            gdt_rect.y_min + 3.4,
            2.4,
            "FORM- & LAGETOLERANZEN ISO 1101",
        );
        let mut gy = gdt_rect.y_min + table_geom.gdt_hdr_h + 0.3;
        let fx = gx + 1.5;
        for g in &drw.config.gdt_callouts {
            emit_rect(&mut dxf, "GDT", 1, fx, gy, 10.0, 4.8);
            emit_rect(&mut dxf, "GDT", 1, fx + 10.0, gy, 14.0, 4.8);
            emit_rect(&mut dxf, "GDT", 1, fx + 24.0, gy, 8.0, 4.8);
            let txt = fit_text_to_mm(
                &format!(
                    "[{} | {:.3} | {}] {}",
                    g.symbol.ascii_code(),
                    g.tolerance_mm,
                    g.datum,
                    g.note
                ),
                (gw - 3.0).max(30.0),
                2.2,
            );
            emit_text(&mut dxf, "GDT", 1, fx + 1.0, gy + 3.4, 2.2, &txt);
            gy += table_geom.gdt_row_h;
        }
    }

    // Bound PMI Dimensional Tolerances in DXF
    if let Some(pmi_rect) = table_geom.pmi_dim_table {
        let px = pmi_rect.x_min;
        let pw = pmi_rect.width();
        emit_rect(
            &mut dxf,
            "DIM",
            8,
            px,
            pmi_rect.y_min,
            pw,
            pmi_rect.height(),
        );
        let mut py = pmi_rect.y_min + 3.3;
        emit_text(
            &mut dxf,
            "DIM",
            7,
            px + 1.5,
            py,
            2.3,
            "PMI-MASSTOLERANZEN ISO 10303-242",
        );
        py += 4.2;
        for dim in &drw.pmi_dimensions {
            let raw_line = if dim.formatted_si.trim().is_empty() {
                format!("#{} {}", dim.step_entity_id, dim.name)
            } else {
                format!("#{} {}: {}", dim.step_entity_id, dim.name, dim.formatted_si)
            };
            let line = fit_text_to_mm(&raw_line, pw - 3.0, 2.2);
            emit_text(&mut dxf, "DIM", 7, px + 1.5, py, 2.1, &line);
            py += 4.4;
        }
    }

    // BOM Table & Real DXF CIRCLE Balloons with leader lines
    if let Some(bom_rect) = table_geom.bom_table {
        let row_h = table_geom.bom_row_h;
        let bom_y = bom_rect.y_min;
        let bom_h = bom_rect.height();
        emit_rect(&mut dxf, "BOM", 7, tb_x, bom_y, tb_w, bom_h);
        emit_text(
            &mut dxf,
            "BOM",
            7,
            tb_x + 2.0,
            bom_y + 3.1,
            2.1,
            "Pos | Art.-Nr. | Benennung | Menge | Masse",
        );
        for (idx, item) in drw.config.bom_items.iter().enumerate() {
            let ry = bom_y + row_h * ((idx + 1) as f64);
            emit_line(&mut dxf, "BOM", 8, tb_x, ry, tb_x + tb_w, ry);
            let row_txt = fit_text_to_mm(
                &format!(
                    "{} | {} | {} | {}x | {}",
                    item.item_no,
                    item.part_number,
                    item.name,
                    item.quantity,
                    item.total_mass_display()
                ),
                tb_w - 4.0,
                2.1,
            );
            emit_text(&mut dxf, "BOM", 7, tb_x + 2.0, ry + 3.1, 2.0, &row_txt);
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
    if let Some(ht_rect) = table_geom.hole_table {
        let ht_plan = build_hole_table_render_plan(&drw.hole_table, table_geom.hole_max_data_rows);
        let fallback_view = hole_table_callout_view(drw);
        for (call_idx, &orig_idx) in ht_plan.callout_indices.iter().enumerate() {
            let Some(h) = drw.hole_table.get(orig_idx) else {
                continue;
            };
            let Some(tv) = drw
                .views
                .iter()
                .find(|v| v.name == h.view_name)
                .or(fallback_view)
            else {
                continue;
            };
            let (hu, hv) =
                remap_uv_for_broken_view(&tv.name, h.x_mm, h.y_mm, &drw.config.broken_views);
            let (hx, hy) = map_view_pt(tv, hu as f32, hv as f32);
            let ang = -std::f64::consts::FRAC_PI_4 + (call_idx as f64) * 0.55;
            let dist = safe_clamp(h.diameter_mm * 0.5 * tv.scale + 5.0, 6.0, 14.0);
            let lx = safe_clamp(hx + dist * ang.cos(), bx + 6.0, bx + bw - 14.0);
            let ly = safe_clamp(hy + dist * ang.sin(), by + 10.0, by + bh - 10.0);
            emit_line(&mut dxf, "HOLE_TABLE", 5, hx, hy, lx, ly);
            emit_text(&mut dxf, "HOLE_TABLE", 5, lx + 1.0, ly - 0.6, 2.4, &h.tag);
        }
        let row_h = table_geom.hole_row_h;
        let ht_y = ht_rect.y_min;
        let ht_h = ht_rect.height();
        emit_rect(&mut dxf, "HOLE_TABLE", 7, tb_x, ht_y, tb_w, ht_h);
        emit_text(
            &mut dxf,
            "HOLE_TABLE",
            7,
            tb_x + 2.0,
            ht_y + 2.8,
            2.2,
            &fit_text_to_mm(&ht_plan.title, tb_w - 4.0, 2.2),
        );
        let hdr_y = ht_y + row_h;
        emit_line(&mut dxf, "HOLE_TABLE", 7, tb_x, hdr_y, tb_x + tb_w, hdr_y);
        emit_text(
            &mut dxf,
            "HOLE_TABLE",
            7,
            tb_x + 2.0,
            hdr_y + 2.8,
            2.0,
            &fit_text_to_mm(ht_plan.header, tb_w - 4.0, 2.0),
        );
        for (idx, raw_row) in ht_plan.rows.iter().enumerate() {
            let ry = ht_y + row_h * ((idx + 2) as f64);
            if ry + row_h > ht_y + ht_h + 0.15 {
                break;
            }
            emit_line(&mut dxf, "HOLE_TABLE", 8, tb_x, ry, tb_x + tb_w, ry);
            let row_txt = fit_text_to_mm(raw_row, tb_w - 4.0, 2.0);
            emit_text(
                &mut dxf,
                "HOLE_TABLE",
                7,
                tb_x + 2.0,
                ry + 2.8,
                1.95,
                &row_txt,
            );
        }
    }

    if let Some(detail) = stale_banner_detail {
        let banner_w = (bw - 6.0).max(160.0);
        emit_rect(&mut dxf, "BORDER", 1, bx + 3.0, by + 9.5, banner_w, 12.0);
        emit_text(
            &mut dxf,
            "BORDER",
            1,
            bx + 6.0,
            by + 15.0,
            3.8,
            STALE_DRAFT_BANNER_TEXT,
        );
        emit_text(&mut dxf, "BORDER", 1, bx + 6.0, by + 19.8, 2.2, detail);
        let clean_wm = dxf_sanitize(STALE_DRAFT_BANNER_TEXT);
        let _ = write!(
            dxf,
            "0\nTEXT\n8\nBORDER\n62\n1\n10\n{:.3}\n20\n{:.3}\n30\n0.0\n40\n9.50\n50\n24.0\n1\n{clean_wm}\n",
            drw.sheet_width_mm * 0.18,
            sh - drw.sheet_height_mm * 0.62
        );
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
#[path = "drawing_tests.rs"]
mod tests;
