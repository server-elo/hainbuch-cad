use crate::assembly::{AssemblyBuildOutput, BomItem};
use crate::{CoreError, PartDocument};
use hainbuch_kernel::{BrepSolid, HlrView2D, MassProperties, PlaneFrame, RenderMesh};
use serde::{Deserialize, Serialize};
use std::fmt::Write as _;
use std::path::Path;

pub const DRAWING_SCHEMA_VERSION: u32 = 1;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SheetSize {
    A4Landscape,
    A3Landscape,
}

impl SheetSize {
    pub fn dims_mm(self) -> (f64, f64) {
        match self {
            SheetSize::A4Landscape => (297.0, 210.0),
            SheetSize::A3Landscape => (420.0, 297.0),
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            SheetSize::A4Landscape => "ISO A4 Quer",
            SheetSize::A3Landscape => "ISO A3 Quer",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum GdtSymbol {
    Flatness,
    Parallelism,
    Perpendicularity,
    Concentricity,
    Runout,
    Position,
}

impl GdtSymbol {
    pub fn label_de(self) -> &'static str {
        match self {
            GdtSymbol::Flatness => "Ebenheit",
            GdtSymbol::Parallelism => "Parallelität",
            GdtSymbol::Perpendicularity => "Rechtwinkligkeit",
            GdtSymbol::Concentricity => "Konzentrizität",
            GdtSymbol::Runout => "Rundlauf",
            GdtSymbol::Position => "Position",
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
        }
    }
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
    pub date_iso: String,
    pub note: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DrawingSignOff {
    pub revision: String,
    pub approver: String,
    pub date_iso: String,
    pub checklist: DrawingApprovalChecklist,
}

fn default_revision() -> String {
    "A".into()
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
    pub approval: Option<DrawingSignOff>,
    #[serde(default)]
    pub revision_history: Vec<DrawingRevisionEntry>,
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

impl Default for DrawingDocument {
    fn default() -> Self {
        Self {
            schema_version: DRAWING_SCHEMA_VERSION,
            title: "HAINBUCH Technische Zeichnung".into(),
            part_number: "HB-DRW-001".into(),
            revision: default_revision(),
            author: "Hainbuch CAD".into(),
            sheet_size: SheetSize::A4Landscape,
            show_hidden_lines: true,
            include_section_view: true,
            surface_finish: default_surface_finish(),
            general_tolerance: default_general_tol(),
            bom_items: Vec::new(),
            gdt_callouts: Vec::new(),
            approval: None,
            revision_history: Vec::new(),
        }
    }
}

impl DrawingDocument {
    /// Returns true ONLY when a complete, validated sign-off record is present.
    pub fn is_approved_for_manufacturing(&self) -> bool {
        let Some(ref sign) = self.approval else {
            return false;
        };
        !self.title.trim().is_empty()
            && !self.part_number.trim().is_empty()
            && !self.general_tolerance.trim().is_empty()
            && !self.surface_finish.trim().is_empty()
            && !sign.revision.trim().is_empty()
            && sign.approver.trim().len() >= 2
            && sign.date_iso.trim().len() >= 8
            && sign.checklist.dimensions_verified
            && sign.checklist.tolerances_verified
            && sign.checklist.material_verified
    }

    /// Validates all manufacturing-release prerequisites before recording an auditable sign-off.
    pub fn approve_for_manufacturing(
        &mut self,
        approver: &str,
        date_iso: &str,
        note: &str,
        checklist: DrawingApprovalChecklist,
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
        if approver.trim().len() < 2 {
            errs.push("Pruefer/Freigeber-Name fehlt (mind. 2 Zeichen)".into());
        }
        if date_iso.trim().len() < 8 {
            errs.push("Freigabedatum (YYYY-MM-DD) fehlt".into());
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
        let sign = DrawingSignOff {
            revision: self.revision.trim().to_string(),
            approver: approver.trim().to_string(),
            date_iso: date_iso.trim().to_string(),
            checklist,
        };
        self.revision_history.push(DrawingRevisionEntry {
            revision: sign.revision.clone(),
            approver: sign.approver.clone(),
            date_iso: sign.date_iso.clone(),
            note: if note.trim().is_empty() {
                "Fertigungsfreigabe erteilt".into()
            } else {
                note.trim().to_string()
            },
        });
        self.approval = Some(sign);
        Ok(())
    }

    pub fn revoke_approval(&mut self) {
        self.approval = None;
    }
    pub fn for_part(doc: &PartDocument) -> Self {
        let mut drw = Self::default();
        drw.title = doc.name.clone();
        drw.part_number = format!(
            "HB-{}",
            doc.name
                .chars()
                .filter(|c| c.is_ascii_alphanumeric())
                .take(10)
                .collect::<String>()
                .to_uppercase()
        );
        drw
    }

    pub fn save_to_file(&self, path: &Path) -> Result<(), CoreError> {
        let json = serde_json::to_string_pretty(self)?;
        std::fs::write(path, json)?;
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
    pub svg: String,
}

fn pick_iso_scale(raw_scale: f64) -> (f64, String) {
    let standards: &[(f64, &str)] = &[
        (2.0, "2:1"),
        (1.0, "1:1"),
        (0.5, "1:2"),
        (0.25, "1:4"),
        (0.2, "1:5"),
        (0.1, "1:10"),
    ];
    for &(s, lbl) in standards {
        if raw_scale >= s * 0.92 {
            return (s, lbl.to_string());
        }
    }
    (0.1, "1:10".to_string())
}

pub fn generate_drawing(
    part_doc: &PartDocument,
    solid: &BrepSolid,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    mass_grams: f64,
    config: &DrawingDocument,
) -> DrawingOutput {
    let (sw, sh) = config.sheet_size.dims_mm();

    // 1. Project 4 views via OpenCASCADE HLRBRep_Algo
    let front = solid.project_hlr([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.25);
    let top = solid.project_hlr([0.0, 1.0, 0.0], [0.0, 0.0, -1.0], 0.25);
    let right = solid.project_hlr([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], 0.25);
    let iso = solid.project_hlr([1.0, 0.78, 1.0], [0.0, 1.0, 0.0], 0.30);

    // Optional section view (half-cut at Z midpoint + real OCCT section_slice_2d contour!)
    let (section_hlr, section_contours) = if config.include_section_view {
        let zmid = 0.5 * (mass_props.bbox_min[2] + mass_props.bbox_max[2]);
        let slice = solid.section_slice_2d(PlaneFrame::front().offset(zmid), 0.25);
        let hlr = BrepSolid::make_box([1000.0, 1000.0, 1000.0], [-500.0, -500.0, zmid])
            .ok()
            .and_then(|cutter| solid.cut(&cutter).ok())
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
        right.max_x - right.min_x,
        right.max_y - right.min_y,
        iso.max_x - iso.min_x,
        iso.max_y - iso.min_y,
    ]
    .into_iter()
    .fold(10.0_f64, f64::max);

    let cell_w = (sw - 40.0) * 0.42;
    let cell_h = (sh - 58.0) * 0.42;
    let raw_scale = (cell_w.min(cell_h)) / max_span.max(1.0);
    let (scale, scale_label) = pick_iso_scale(raw_scale);

    // Quadrant centers (ISO First-Angle / European projection layout)
    let c_front = [sw * 0.27, sh * 0.30];
    let c_right = [sw * 0.70, sh * 0.30];
    let c_top = [sw * 0.27, sh * 0.72];
    let c_fourth = [sw * 0.70, sh * 0.65];

    let mut views = vec![
        DrawingViewSheet {
            name: "front".into(),
            label: "VORDERANSICHT".into(),
            center_mm: c_front,
            scale,
            hlr: front,
        },
        DrawingViewSheet {
            name: "right".into(),
            label: "SEITENANSICHT RECHTS".into(),
            center_mm: c_right,
            scale,
            hlr: right,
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
        svg: String::new(),
    };
    out.svg = render_drawing_svg(&out);
    out
}

/// Generates a full ISO assembly drawing with live BOM table and numbered balloons.
pub fn generate_assembly_drawing(
    asm_name: &str,
    asm_out: &AssemblyBuildOutput,
    base_cfg: Option<&DrawingDocument>,
) -> Option<DrawingOutput> {
    let solid = asm_out.compound_solid.as_ref()?;
    let mp = solid.mass_properties();
    let mesh = solid.tessellate(0.3, 0.3);
    let mut cfg = base_cfg.cloned().unwrap_or_default();
    cfg.title = asm_name.to_string();
    cfg.bom_items = asm_out.bom.clone();
    let dummy_part = PartDocument::empty(asm_name);
    Some(generate_drawing(
        &dummy_part,
        solid,
        &mesh,
        &mp,
        asm_out.total_mass_grams,
        &cfg,
    ))
}

fn map_view_pt(v: &DrawingViewSheet, x: f32, y: f32) -> (f64, f64) {
    let cx = 0.5 * (v.hlr.min_x + v.hlr.max_x);
    let cy = 0.5 * (v.hlr.min_y + v.hlr.max_y);
    let sx = v.center_mm[0] + (x as f64 - cx) * v.scale;
    let sy = v.center_mm[1] - (y as f64 - cy) * v.scale;
    (sx, sy)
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

        // Automatic ISO bounding dimensions on front & top views
        if v.name == "front" && w_mm > 2.0 && h_mm > 2.0 {
            let x0 = cx - w_mm * 0.5;
            let x1 = cx + w_mm * 0.5;
            let y_dim = cy + h_mm * 0.5 + 7.0;
            let val_w = v.hlr.max_x - v.hlr.min_x;
            let _ = writeln!(
                svg,
                r##"<line x1="{x0:.2}" y1="{:.2}" x2="{x0:.2}" y2="{:.2}" stroke="#155ec2" stroke-width="0.2"/>"##,
                cy + h_mm * 0.5 + 1.0,
                y_dim + 1.8
            );
            let _ = writeln!(
                svg,
                r##"<line x1="{x1:.2}" y1="{:.2}" x2="{x1:.2}" y2="{:.2}" stroke="#155ec2" stroke-width="0.2"/>"##,
                cy + h_mm * 0.5 + 1.0,
                y_dim + 1.8
            );
            let _ = writeln!(
                svg,
                r##"<line x1="{x0:.2}" y1="{y_dim:.2}" x2="{x1:.2}" y2="{y_dim:.2}" stroke="#155ec2" stroke-width="0.25"/>"##
            );
            let _ = writeln!(
                svg,
                r##"<text x="{cx:.2}" y="{:.2}" font-size="2.8" font-weight="bold" fill="#155ec2" text-anchor="middle">({:.1}) REF</text>"##,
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
                r##"<line x1="{:.2}" y1="{y0:.2}" x2="{:.2}" y2="{y0:.2}" stroke="#155ec2" stroke-width="0.2"/>"##,
                x1 + 1.0,
                x_dim + 1.8
            );
            let _ = writeln!(
                svg,
                r##"<line x1="{:.2}" y1="{y1:.2}" x2="{:.2}" y2="{y1:.2}" stroke="#155ec2" stroke-width="0.2"/>"##,
                x1 + 1.0,
                x_dim + 1.8
            );
            let _ = writeln!(
                svg,
                r##"<line x1="{x_dim:.2}" y1="{y0:.2}" x2="{x_dim:.2}" y2="{y1:.2}" stroke="#155ec2" stroke-width="0.25"/>"##
            );
            let _ = writeln!(
                svg,
                r##"<text x="{:.2}" y="{cy:.2}" font-size="2.8" font-weight="bold" fill="#155ec2" text-anchor="start">({:.1}) REF</text>"##,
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

    // Unverified draft banner & subtle watermark when not formally signed off for manufacturing
    if !drw.config.is_approved_for_manufacturing() {
        let _ = writeln!(
            svg,
            r##"<rect x="{:.1}" y="{:.1}" width="118" height="6.2" fill="#fef2f2" stroke="#c8102e" stroke-width="0.4"/>"##,
            bx + 3.0,
            by + 2.2
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.7" font-weight="bold" fill="#c8102e">ENTWURF / UNVERIFIZIERT (KEINE FERTIGUNGSFREIGABE)</text>"##,
            bx + 5.2,
            by + 6.2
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
        let _ = writeln!(
            svg,
            r##"<rect x="{:.1}" y="{:.1}" width="128" height="6.2" fill="#f0fdf4" stroke="#15803d" stroke-width="0.4"/>"##,
            bx + 3.0,
            by + 2.2
        );
        let _ = writeln!(
            svg,
            r##"<text x="{:.1}" y="{:.1}" font-size="2.5" font-weight="bold" fill="#15803d">FERTIGUNGSFREIGABE REV. {} | {} | {}</text>"##,
            bx + 5.2,
            by + 6.1,
            escape_xml(&sign.revision),
            escape_xml(&sign.approver),
            escape_xml(&sign.date_iso)
        );
    }

    // ISO Title Block (Bottom Right)
    let tb_w = 122.0;
    let tb_h = 30.0;
    let tb_x = bx + bw - tb_w;
    let tb_y = by + bh - tb_h;
    let _ = writeln!(
        svg,
        r##"<rect x="{tb_x:.1}" y="{tb_y:.1}" width="{tb_w:.1}" height="{tb_h:.1}" fill="#ffffff" stroke="#111827" stroke-width="0.55"/>"##
    );
    let _ = writeln!(
        svg,
        r##"<rect x="{tb_x:.1}" y="{tb_y:.1}" width="26" height="10" fill="#c8102e"/>"##
    );
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="3.6" font-weight="bold" fill="#ffffff" text-anchor="middle">HAINBUCH</text>"##,
        tb_x + 13.0,
        tb_y + 6.3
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
    let _ = writeln!(
        svg,
        r##"<text x="{:.1}" y="{:.1}" font-size="2.7" fill="#374151">Werkstoff: {}</text>"##,
        tb_x + 3.0,
        tb_y + 16.0,
        escape_xml(&drw.material_name)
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
        drw.config.sheet_size.label()
    );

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
            if let Some(v0) = drw.views.first() {
                let bx_c = v0.center_mm[0] + 28.0 + (idx as f64) * 7.5;
                let by_c = v0.center_mm[1] - 24.0;
                let _ = writeln!(
                    svg,
                    r##"<circle cx="{bx_c:.1}" cy="{by_c:.1}" r="3.0" fill="#ffffff" stroke="#c8102e" stroke-width="0.35"/><text x="{bx_c:.1}" y="{:.1}" font-size="2.5" font-weight="bold" fill="#c8102e" text-anchor="middle">{}</text>"##,
                    by_c + 0.9,
                    item.item_no
                );
            }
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
            '(' => "\\(",
            ')' => "\\)",
            '\\' => "\\\\",
            _ if ch.is_ascii() => {
                out.push(ch);
                continue;
            }
            _ => " ",
        };
        out.push_str(c);
    }
    out
}

/// Generates a standalone Vector PDF 1.4 directly from HLR views, ISO border, title block & GD&T.
pub fn export_drawing_pdf(drw: &DrawingOutput) -> Vec<u8> {
    const MM_TO_PT: f64 = 72.0 / 25.4;
    let pw = drw.sheet_width_mm * MM_TO_PT;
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

    // Draw views
    for v in &drw.views {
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
        let h_mm = (v.hlr.max_y - v.hlr.min_y) * v.scale;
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

    // Unverified draft header note in PDF (or auditable sign-off stamp when approved)
    if !drw.config.is_approved_for_manufacturing() {
        let _ = writeln!(
            content,
            "BT /F1 8.5 Tf 0.78 0.06 0.18 rg {:.2} {:.2} Td (ENTWURF / UNVERIFIZIERT - KEINE FERTIGUNGSFREIGABE - ALLE AUTOMASSE SIND REF) Tj ET",
            x_pdf(bx + 3.0),
            y_pdf(by + 5.5)
        );
    } else if let Some(ref sign) = drw.config.approval {
        let _ = writeln!(
            content,
            "BT /F1 8.5 Tf 0.08 0.50 0.24 rg {:.2} {:.2} Td (FERTIGUNGSFREIGABE REV. {} | {} | {}) Tj ET",
            x_pdf(bx + 3.0),
            y_pdf(by + 5.5),
            pdf_escape(&sign.revision),
            pdf_escape(&sign.approver),
            pdf_escape(&sign.date_iso)
        );
    }

    // Title block
    let tb_w = 122.0;
    let tb_h = 30.0;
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
        "0.78 0.06 0.18 rg {:.2} {:.2} {:.2} {:.2} re f",
        x_pdf(tb_x),
        y_pdf(tb_y + 10.0),
        26.0 * MM_TO_PT,
        10.0 * MM_TO_PT
    );
    let _ = writeln!(
        content,
        "BT /F1 9 Tf 1 1 1 rg {:.2} {:.2} Td (HAINBUCH) Tj ET",
        x_pdf(tb_x + 4.0),
        y_pdf(tb_y + 6.5)
    );
    let _ = writeln!(
        content,
        "BT /F1 10 Tf 0.07 0.09 0.13 rg {:.2} {:.2} Td ({}) Tj ET",
        x_pdf(tb_x + 29.0),
        y_pdf(tb_y + 6.5),
        pdf_escape(&drw.config.title)
    );
    let _ = writeln!(
        content,
        "BT /F1 7.5 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td (Werkstoff: {}) Tj ET",
        x_pdf(tb_x + 3.0),
        y_pdf(tb_y + 16.0),
        pdf_escape(&drw.material_name)
    );
    let _ = writeln!(
        content,
        "BT /F1 7.5 Tf 0.2 0.22 0.26 rg {:.2} {:.2} Td (Nr: {} | Massstab: {} | Masse: {:.1} g) Tj ET",
        x_pdf(tb_x + 3.0),
        y_pdf(tb_y + 25.5),
        pdf_escape(&drw.config.part_number),
        pdf_escape(&drw.scale_label),
        drw.mass_grams
    );

    // GD&T summary lines
    for (i, g) in drw.config.gdt_callouts.iter().enumerate() {
        let gy = by + bh - 6.0 - ((drw.config.gdt_callouts.len() - i) as f64) * 5.2;
        let _ = writeln!(
            content,
            "BT /F1 7.5 Tf 0.1 0.1 0.1 rg {:.2} {:.2} Td ([{} | {:.3} | {}] {}) Tj ET",
            x_pdf(bx + 4.0),
            y_pdf(gy),
            g.symbol.ascii_code(),
            g.tolerance_mm,
            pdf_escape(&g.datum),
            pdf_escape(&g.note)
        );
    }

    // Assemble valid PDF 1.4 objects
    let mut pdf = Vec::with_capacity(content.len() + 2048);
    pdf.extend_from_slice(b"%PDF-1.4\n%\xE2\xE3\xCF\xD3\n");
    let mut offsets = vec![0usize];

    let mut push_obj = |body: &str| {
        offsets.push(pdf.len());
        pdf.extend_from_slice(body.as_bytes());
    };

    push_obj("1 0 obj\n<< /Type /Catalog /Pages 2 0 R >>\nendobj\n");
    push_obj("2 0 obj\n<< /Type /Pages /Kids [3 0 R] /Count 1 >>\nendobj\n");
    push_obj(&format!(
        "3 0 obj\n<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {pw:.2} {ph:.2}] /Resources << /Font << /F1 4 0 R >> >> /Contents 5 0 R >>\nendobj\n"
    ));
    push_obj("4 0 obj\n<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>\nendobj\n");
    push_obj(&format!(
        "5 0 obj\n<< /Length {} >>\nstream\n{content}\nendstream\nendobj\n",
        content.len()
    ));

    let xref_pos = pdf.len();
    let _ = write!(
        String::new(),
        ""
    );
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

/// Generates a clean AutoCAD DXF (R12 ASCII) with VISIBLE, HIDDEN, and BORDER layers.
pub fn export_drawing_dxf(drw: &DrawingOutput) -> String {
    let mut dxf = String::with_capacity(32 * 1024);
    dxf.push_str("0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n");
    dxf.push_str("0\nSECTION\n2\nENTITIES\n");

    let sh = drw.sheet_height_mm;
    let mut emit_line = |layer: &str, color: u8, x0: f64, y0: f64, x1: f64, y1: f64| {
        let _ = write!(
            dxf,
            "0\nLINE\n8\n{layer}\n62\n{color}\n10\n{x0:.3}\n20\n{:.3}\n30\n0.0\n11\n{x1:.3}\n21\n{:.3}\n31\n0.0\n",
            sh - y0,
            sh - y1
        );
    };

    // Border rectangle
    let bx = 18.0;
    let by = 8.0;
    let bw = drw.sheet_width_mm - 26.0;
    let bh = drw.sheet_height_mm - 16.0;
    emit_line("BORDER", 7, bx, by, bx + bw, by);
    emit_line("BORDER", 7, bx + bw, by, bx + bw, by + bh);
    emit_line("BORDER", 7, bx + bw, by + bh, bx, by + bh);
    emit_line("BORDER", 7, bx, by + bh, bx, by);

    for v in &drw.views {
        for s in &v.hlr.visible {
            let (x0, y0) = map_view_pt(v, s[0], s[1]);
            let (x1, y1) = map_view_pt(v, s[2], s[3]);
            emit_line("VISIBLE", 7, x0, y0, x1, y1);
        }
        if drw.config.show_hidden_lines {
            for s in &v.hlr.hidden {
                let (x0, y0) = map_view_pt(v, s[0], s[1]);
                let (x1, y1) = map_view_pt(v, s[2], s[3]);
                emit_line("HIDDEN", 8, x0, y0, x1, y1);
            }
        }
    }

    dxf.push_str("0\nENDSEC\n0\nEOF\n");
    dxf
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hlr_drawing_exports_valid_svg_pdf_and_dxf() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.2);
        let solid = out.solid.as_ref().unwrap();
        let cfg = DrawingDocument::for_part(&doc);
        let drw = generate_drawing(&doc, solid, &out.mesh, &out.mass_props, out.mass_grams, &cfg);

        assert_eq!(drw.views.len(), 4);
        assert!(drw.views.iter().all(|v| !v.hlr.visible.is_empty()));
        assert!(drw.svg.contains("<svg") && drw.svg.contains("HAINBUCH"));

        let pdf = export_drawing_pdf(&drw);
        assert!(pdf.starts_with(b"%PDF-1.4"));
        assert!(pdf.ends_with(b"%%EOF\n"));
        assert!(pdf.len() > 1500);

        let dxf = export_drawing_dxf(&drw);
        assert!(dxf.contains("ENTITIES") && dxf.contains("VISIBLE") && dxf.contains("EOF"));
        assert!(!drw.section_contours.is_empty(), "expected real OCCT section contours");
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
    fn drawing_starts_clean_with_zero_default_gdt_ref_dims_and_controlled_signoff() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        let solid = out.solid.as_ref().unwrap();
        let mut cfg = DrawingDocument::for_part(&doc);
        assert!(cfg.gdt_callouts.is_empty(), "must not fabricate default GD&T callouts");
        assert!(!cfg.is_approved_for_manufacturing());

        let drw_draft = generate_drawing(&doc, solid, &out.mesh, &out.mass_props, out.mass_grams, &cfg);
        assert!(drw_draft.config.gdt_callouts.is_empty());
        assert!(drw_draft.dimensions.iter().all(|d| d.is_reference && d.label.contains("(REF)")));
        assert!(drw_draft.svg.contains("ENTWURF / UNVERIFIZIERT"));
        assert!(drw_draft.svg.contains("REF"));

        // Incomplete sign-off MUST be rejected
        let bad = cfg.approve_for_manufacturing(
            "",
            "2026-12-15",
            "",
            DrawingApprovalChecklist {
                dimensions_verified: true,
                tolerances_verified: false,
                material_verified: true,
            },
        );
        assert!(bad.is_err());
        assert!(!cfg.is_approved_for_manufacturing());

        // Complete auditable sign-off removes ENTWURF and stamps revision/approver/date
        let ok = cfg.approve_for_manufacturing(
            "L. Konstruktion",
            "2026-12-15",
            "Erstfreigabe Serie",
            DrawingApprovalChecklist {
                dimensions_verified: true,
                tolerances_verified: true,
                material_verified: true,
            },
        );
        assert!(ok.is_ok());
        assert!(cfg.is_approved_for_manufacturing());
        assert_eq!(cfg.revision_history.len(), 1);
        let drw_approved = generate_drawing(&doc, solid, &out.mesh, &out.mass_props, out.mass_grams, &cfg);
        assert!(!drw_approved.svg.contains("ENTWURF / UNVERIFIZIERT"));
        assert!(drw_approved.svg.contains("FERTIGUNGSFREIGABE REV. A"));
        assert!(drw_approved.svg.contains("L. Konstruktion"));
    }
}
