//! Interactive 2D Technical Drawing Workspace:
//! - Drag views directly on the ISO sheet (`view_offsets_mm`)
//! - Interactive 2-click placement of user-verified manufacturing dimensions (Linear, Ø, R, Angle) with ISO fits (H7, ±0.05)
//! - Interactive 1-click placement of ISO Datum tags (A, B, C...)
//! - Editable Title Block + Auto-Update on 3D changes + SHA-256 chained manufacturing sign-off + SVG/PDF/DXF export

use crate::ui::theme::{
    active_theme_tokens, ThemeTokens, CAD_BLUE, CAD_MUTED, CAD_NAVY, HAINBUCH_RED,
};
use crate::workspaces::sanitize_ui_text;
use egui::{Color32, FontId, Pos2, Rect, RichText, Sense, Stroke, Vec2};
use hainbuch_core::assembly::{AssemblyBuildOutput, AssemblyDocument};
use hainbuch_core::drawing::{
    compute_assembly_drawing_state_identity, compute_drawing_state_identity,
    current_local_date_iso, evaluate_drawing_freshness, generate_assembly_drawing,
    generate_drawing_with_tnp, partition_model_vs_drawing_pmi, AssociativeDimTarget,
    AuxiliaryViewSpec, BrokenViewSpec, DatumTag, DetailViewSpec, DrawingApprovalChecklist,
    DrawingDocument, DrawingExportFormat, DrawingExportPolicy, DrawingExportReceipt,
    DrawingFreshnessReport, DrawingOutput, DrawingSheetSpec, DrawingStateIdentity, GdtCallout,
    GdtSymbol, ManualDimension, ManualDimensionKind, OffsetSectionSpec, SheetOrientation,
    SheetSize, WeldSymbolCallout, WeldSymbolKind, STALE_DRAFT_BANNER_TEXT,
};
use hainbuch_core::metrology::{BrepMetrologyReport, MetrologyStatus};
use hainbuch_core::tnp::TnpRegistry;
use hainbuch_core::verify::{
    EngineeringVerificationReport, OverallEngineeringVerdict, PmiVerificationScope,
};
use hainbuch_core::PartDocument;
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum DrawingUiAction {
    #[default]
    None,
    TriggerAsyncHlr,
    CancelAsyncWorker,
    RunEngineeringVerification,
    ConfirmLinkedSourceRefresh,
    Export {
        format: DrawingExportFormat,
        policy: DrawingExportPolicy,
        auto_regen_if_stale: bool,
    },
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct DrawingUiOutcome {
    pub pmi_mutated: bool,
    pub cfg_mutated: bool,
    pub regenerated: bool,
    pub action: DrawingUiAction,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DrawingSheetTool {
    MoveView,
    PlaceDimension,
    PlaceDatum,
}

impl DrawingSheetTool {
    pub fn label_de(self) -> &'static str {
        match self {
            DrawingSheetTool::MoveView => "Ansichten verschieben",
            DrawingSheetTool::PlaceDimension => "Mass platzieren (2P)",
            DrawingSheetTool::PlaceDatum => "Bezugszeichen (A/B/C)",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DrawingSourceMode {
    #[default]
    ActivePart,
    ActiveAssembly,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SheetDragTarget {
    View(String),
    DimensionText(u32),
    Datum(usize),
    Weld(usize),
}

pub struct DrawingWorkspaceState {
    pub source_mode: DrawingSourceMode,
    pub drawing_cfg: DrawingDocument,
    pub drawing_out: Option<DrawingOutput>,
    pub auto_update_3d: bool,
    pub last_mesh_revision: u64,

    pub sheet_tool: DrawingSheetTool,
    pub dragging_view: Option<String>,
    pub drag_target: Option<SheetDragTarget>,
    pub dim_kind: ManualDimensionKind,
    pub dim_fit: String,
    pub dim_first_pt_mm: Option<[f64; 2]>,
    pub datum_letter: String,
    pub sheet_zoom: f32,
    /// Toggle for the right-hand Drawing Inspector side panel (default `false` so opening the
    /// Drawing workspace gives the 2D ISO sheet 100% of the central pane width immediately;
    /// toggled via the `"Inspektor"` button in the top bar).
    pub show_inspector: bool,
    /// Last rendered ISO paper sheet rect in screen pixels (for auto-fit verification & tests).
    #[allow(dead_code)]
    pub last_rendered_sheet_rect: Option<Rect>,
    /// Last available drawing sheet viewport rect in screen pixels (for auto-fit verification).
    #[allow(dead_code)]
    pub last_viewport_rect: Option<Rect>,

    pub new_gdt_sym: GdtSymbol,
    pub new_gdt_tol: f64,
    pub new_gdt_datum: String,
    pub new_gdt_note: String,
    pub new_weld_kind: WeldSymbolKind,
    pub new_weld_size: f64,
    pub new_weld_process: String,
    pub new_weld_all_around: bool,
    pub new_weld_field: bool,
    pub drw_approver: String,
    pub drw_date_iso: String,
    pub drw_note: String,
    pub drw_checklist: DrawingApprovalChecklist,
    /// `true` once the user explicitly edits the date or loads a saved `.hcdrw`/`.hcproj` with
    /// a non-empty date; when `false`, fresh drawings automatically refresh to today's local date.
    pub date_iso_custom: bool,
    /// Snapshot of the last auto-assigned local calendar date (`YYYY-MM-DD`) for midnight rollover.
    auto_date_iso_snapshot: String,

    pub last_freshness: Option<DrawingFreshnessReport>,
    pub last_live_identity: Option<DrawingStateIdentity>,
    pub last_export_error: Option<String>,
    pub last_export_receipt: Option<DrawingExportReceipt>,
    pub last_discarded_stale_job_notice: Option<String>,
    /// Strictly drawing-only datum tags (separate from persistent `PartDocument::pmi_datums`,
    /// merged into `drawing_cfg.datum_tags` with zero double-counting via `stable_pmi_id()`).
    pub drawing_only_datums: Vec<DatumTag>,
    /// Strictly drawing-only GD&T annotations (separate from persistent `PartDocument::pmi_gdt`,
    /// merged into `drawing_cfg.gdt_callouts` with zero double-counting via `stable_pmi_id()`).
    pub drawing_only_gdt: Vec<GdtCallout>,
    /// PMI verification scope controlling DrawingOnly GD&T gate (`ModelAndDrawingAnnotations` default).
    pub pmi_verification_scope: PmiVerificationScope,
    /// Latest engineering verification report with Addendum #522 `apply_drawing_only_gdt_gate` applied.
    pub engineering_verify_report: Option<EngineeringVerificationReport>,
}

impl Default for DrawingWorkspaceState {
    fn default() -> Self {
        let today = current_local_date_iso();
        let drawing_cfg = DrawingDocument {
            sheet_size: SheetSize::A3Landscape,
            date_iso: today.clone(),
            ..DrawingDocument::default()
        };
        let drw_date_iso = today.clone();
        Self {
            source_mode: DrawingSourceMode::ActivePart,
            drawing_cfg,
            drawing_out: None,
            auto_update_3d: true,
            last_mesh_revision: 0,
            sheet_tool: DrawingSheetTool::MoveView,
            dragging_view: None,
            drag_target: None,
            dim_kind: ManualDimensionKind::Linear,
            dim_fit: "H7".into(),
            dim_first_pt_mm: None,
            datum_letter: "A".into(),
            sheet_zoom: 1.0,
            show_inspector: false,
            last_rendered_sheet_rect: None,
            last_viewport_rect: None,
            new_gdt_sym: GdtSymbol::Flatness,
            new_gdt_tol: 0.01,
            new_gdt_datum: "A".into(),
            new_gdt_note: "Planflaeche".into(),
            new_weld_kind: WeldSymbolKind::Fillet,
            new_weld_size: 4.0,
            new_weld_process: "135".into(),
            new_weld_all_around: false,
            new_weld_field: false,
            drw_approver: String::new(),
            drw_date_iso,
            drw_note: "Erstfreigabe".into(),
            drw_checklist: DrawingApprovalChecklist::default(),
            date_iso_custom: false,
            auto_date_iso_snapshot: today,
            last_freshness: None,
            last_live_identity: None,
            last_export_error: None,
            last_export_receipt: None,
            last_discarded_stale_job_notice: None,
            drawing_only_datums: Vec::new(),
            drawing_only_gdt: Vec::new(),
            pmi_verification_scope: PmiVerificationScope::default(),
            engineering_verify_report: None,
        }
    }
}

impl DrawingWorkspaceState {
    /// Refreshes `drawing_cfg.date_iso` and `drw_date_iso` to today's local calendar date
    /// whenever no saved/custom date was set (or when empty), so crossing midnight never leaves
    /// yesterday's date in a fresh Title Block while preserving explicit user edits & saved `.hcdrw` dates.
    pub fn refresh_auto_local_date_if_unmodified(&mut self) {
        if self.drawing_cfg.approval.is_some() {
            return;
        }
        let today = current_local_date_iso();
        let cfg_empty = self.drawing_cfg.date_iso.trim().is_empty();
        let cfg_auto =
            !self.date_iso_custom && self.drawing_cfg.date_iso == self.auto_date_iso_snapshot;
        if cfg_empty || cfg_auto {
            self.drawing_cfg.date_iso = today.clone();
        }
        let drw_empty = self.drw_date_iso.trim().is_empty();
        let drw_auto = !self.date_iso_custom && self.drw_date_iso == self.auto_date_iso_snapshot;
        if drw_empty || drw_auto {
            self.drw_date_iso = today.clone();
        }
        if !self.date_iso_custom {
            self.auto_date_iso_snapshot = today;
        }
    }

    /// Installs a saved `.hcdrw`/`.hcproj` drawing configuration, preserving any non-empty saved
    /// `date_iso` and populating today's local calendar date when empty.
    pub fn load_saved_drawing_cfg(&mut self, mut cfg: DrawingDocument) {
        if !cfg.date_iso.trim().is_empty() {
            self.drw_date_iso = cfg.date_iso.clone();
            self.date_iso_custom = true;
        } else {
            let today = current_local_date_iso();
            cfg.date_iso = today.clone();
            self.drw_date_iso = today.clone();
            self.auto_date_iso_snapshot = today;
            self.date_iso_custom = false;
        }
        self.drawing_cfg = cfg;
    }
}

/// Merges persistent Model PMI (`doc.pmi_datums`, `doc.pmi_gdt`) with strictly drawing-only
/// sheet annotations (`drawing_only_datums`, `drawing_only_gdt`) using deterministic
/// `stable_pmi_id()` deduplication so mirrored Model PMI is NEVER double-counted.
pub fn merge_model_and_drawing_only_pmi(
    doc: &PartDocument,
    drawing_only_datums: &[DatumTag],
    drawing_only_gdt: &[GdtCallout],
) -> (Vec<DatumTag>, Vec<GdtCallout>) {
    let mut datum_ids: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    let mut merged_datums = Vec::with_capacity(doc.pmi_datums.len() + drawing_only_datums.len());
    for dt in &doc.pmi_datums {
        datum_ids.insert(dt.stable_pmi_id());
        merged_datums.push(dt.clone());
    }
    for dt in drawing_only_datums {
        if datum_ids.insert(dt.stable_pmi_id()) {
            merged_datums.push(dt.clone());
        }
    }

    let mut gdt_ids: std::collections::BTreeSet<String> = std::collections::BTreeSet::new();
    let mut merged_gdt = Vec::with_capacity(doc.pmi_gdt.len() + drawing_only_gdt.len());
    for g in &doc.pmi_gdt {
        gdt_ids.insert(g.stable_pmi_id());
        merged_gdt.push(g.clone());
    }
    for g in drawing_only_gdt {
        if gdt_ids.insert(g.stable_pmi_id()) {
            merged_gdt.push(g.clone());
        }
    }

    (merged_datums, merged_gdt)
}

/// Synchronizes `state.drawing_cfg.{datum_tags, gdt_callouts}` from persistent Model PMI plus
/// `state.drawing_only_{datums, gdt}` with zero double-counting.
pub fn sync_drawing_cfg_pmi_partitioned(doc: &PartDocument, state: &mut DrawingWorkspaceState) {
    let (datums, gdts) =
        merge_model_and_drawing_only_pmi(doc, &state.drawing_only_datums, &state.drawing_only_gdt);
    state.drawing_cfg.datum_tags = datums;
    state.drawing_cfg.gdt_callouts = gdts;
}

/// Extracts persistent Model PMI entries from `state.drawing_cfg`, excluding strictly
/// `drawing_only_*` sheet annotations so drawing-only callouts never leak into `PartDocument`.
pub fn extract_model_pmi_from_drawing_state(
    state: &DrawingWorkspaceState,
) -> (Vec<DatumTag>, Vec<GdtCallout>) {
    let drawing_only_datum_ids: std::collections::BTreeSet<String> = state
        .drawing_only_datums
        .iter()
        .map(DatumTag::stable_pmi_id)
        .collect();
    let drawing_only_gdt_ids: std::collections::BTreeSet<String> = state
        .drawing_only_gdt
        .iter()
        .map(GdtCallout::stable_pmi_id)
        .collect();
    let model_datums = state
        .drawing_cfg
        .datum_tags
        .iter()
        .filter(|d| !drawing_only_datum_ids.contains(&d.stable_pmi_id()))
        .cloned()
        .collect();
    let model_gdts = state
        .drawing_cfg
        .gdt_callouts
        .iter()
        .filter(|g| !drawing_only_gdt_ids.contains(&g.stable_pmi_id()))
        .cloned()
        .collect();
    (model_datums, model_gdts)
}

/// Computes viewport-fitting pixel scale (`px_per_mm`) and rendered ISO sheet size (`Vec2`)
/// so that at `sheet_zoom == 1.0`, the ISO A4/A3/A2 sheet cleanly fills ~92-96% of the
/// constraining viewport axis, centered, NEVER tiny and NEVER clipped regardless of window size.
pub fn compute_sheet_fit_size(
    avail: Vec2,
    sheet_w_mm: f64,
    sheet_h_mm: f64,
    sheet_zoom: f32,
) -> (f32, Vec2) {
    let sw = (sheet_w_mm as f32).max(10.0);
    let sh = (sheet_h_mm as f32).max(10.0);
    let margin = 8.0_f32;
    let usable_w = (avail.x - margin).max(32.0);
    let usable_h = (avail.y - margin).max(32.0);
    let base_scale = (usable_w / sw).min(usable_h / sh).clamp(0.05, 50.0);
    let zoom = if sheet_zoom.is_finite() {
        sheet_zoom.clamp(0.25, 4.0)
    } else {
        1.0
    };
    let px_per_mm = base_scale * zoom;
    let size = Vec2::new((sw * px_per_mm).max(24.0), (sh * px_per_mm).max(24.0));
    (px_per_mm, size)
}

/// Truncates `text` cleanly with `"..."` so its painted galley fits strictly within `max_width_px`.
fn fit_sheet_text_px(
    painter: &egui::Painter,
    text: &str,
    font: &FontId,
    color: Color32,
    max_width_px: f32,
) -> String {
    let limit = max_width_px.max(12.0);
    if painter
        .layout_no_wrap(text.to_string(), font.clone(), color)
        .size()
        .x
        <= limit
    {
        return text.to_string();
    }
    let chars: Vec<char> = text.chars().collect();
    if chars.len() <= 4 {
        return text.to_string();
    }
    let mut lo = 1usize;
    let mut hi = chars.len();
    let mut best = String::new();
    while lo <= hi {
        let mid = (lo + hi) / 2;
        let mut cand: String = chars.iter().take(mid).collect();
        cand.push_str("...");
        let w = painter
            .layout_no_wrap(cand.clone(), font.clone(), color)
            .size()
            .x;
        if w <= limit {
            best = cand;
            lo = mid + 1;
        } else if mid == 0 {
            break;
        } else {
            hi = mid - 1;
        }
    }
    if best.is_empty() {
        chars.into_iter().take(1).collect()
    } else {
        best
    }
}

/// Scales a proportional font cleanly down to `min_px` before resorting to ellipsis truncation
/// so Title Block rows (`line1`, `line2` with `date_iso`, `line3` with material/mass) NEVER
/// clip or truncate off the right/bottom edge at `1280×800`, `1024×768`, or `900×700`.
fn fit_sheet_font_and_text_px(
    painter: &egui::Painter,
    text: &str,
    preferred_px: f32,
    min_px: f32,
    color: Color32,
    max_width_px: f32,
    max_height_px: f32,
) -> (FontId, String) {
    let limit_w = max_width_px.max(12.0);
    let limit_h = max_height_px.max(5.0);
    let min_sz = min_px.min(limit_h * 0.85).max(4.0);
    let mut sz = preferred_px.min(limit_h * 0.82).max(min_sz);
    let mut font = FontId::proportional(sz);
    let mut w = painter
        .layout_no_wrap(text.to_string(), font.clone(), color)
        .size()
        .x;
    if w > limit_w && sz > min_sz {
        sz = (sz * (limit_w / w) * 0.96).clamp(min_sz, sz);
        font = FontId::proportional(sz);
        w = painter
            .layout_no_wrap(text.to_string(), font.clone(), color)
            .size()
            .x;
        while w > limit_w && sz > min_sz + 0.2 {
            sz = (sz - 0.35).max(min_sz);
            font = FontId::proportional(sz);
            w = painter
                .layout_no_wrap(text.to_string(), font.clone(), color)
                .size()
                .x;
        }
    }
    let fitted = fit_sheet_text_px(painter, text, &font, color, limit_w);
    (font, fitted)
}

/// Synchronously regenerates `state.drawing_out` against the authoritative live `PartDocument`,
/// `BrepSolid`, `RenderMesh`, `MassProperties`, `TnpRegistry`, and `state.drawing_cfg`, updating
/// `last_mesh_revision`, `last_live_identity`, and `last_freshness` atomically.
#[allow(clippy::too_many_arguments)]
pub fn regenerate_drawing_for_state(
    state: &mut DrawingWorkspaceState,
    doc: &PartDocument,
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    mesh_revision: u64,
    mass_props: &MassProperties,
    mass_grams: f64,
    tnp_registry: Option<&TnpRegistry>,
) -> Result<DrawingFreshnessReport, String> {
    let Some(s) = solid else {
        return Err("Kein gueltiger 3D-Volumenkoerper fuer HLR-Ableitung vorhanden".into());
    };
    state.refresh_auto_local_date_if_unmodified();
    if state.drawing_cfg.title.trim().is_empty() {
        state.drawing_cfg.title = doc.name.clone();
    }
    let out = generate_drawing_with_tnp(
        doc,
        s,
        mesh,
        mass_props,
        mass_grams,
        &state.drawing_cfg,
        tnp_registry,
    );
    let live_id = compute_drawing_state_identity(
        doc,
        Some(s),
        mesh,
        mass_props,
        mass_grams,
        &state.drawing_cfg,
    );
    let freshness = evaluate_drawing_freshness(&out, &live_id);
    let was_empty_sheet = state.drawing_out.is_none();
    state.drawing_out = Some(out);
    if was_empty_sheet {
        state.sheet_zoom = 1.0;
    }
    state.last_mesh_revision = mesh_revision;
    state.last_live_identity = Some(live_id);
    state.last_freshness = Some(freshness.clone());
    state.last_export_error = None;
    Ok(freshness)
}

/// Returns the active B-Rep solid used for assembly drawing identity calculations.
pub fn assembly_drawing_solid<'a>(
    asm_out: &'a AssemblyBuildOutput,
    cfg: &DrawingDocument,
) -> Option<&'a BrepSolid> {
    if cfg.exploded {
        asm_out
            .exploded_compound_solid
            .as_ref()
            .or(asm_out.compound_solid.as_ref())
    } else {
        asm_out.compound_solid.as_ref()
    }
}

/// Synchronously regenerates `state.drawing_out` for an [`AssemblyDocument`] + solved
/// [`AssemblyBuildOutput`] using [`generate_assembly_drawing`], propagating per-leaf material
/// verification, BOM mass display (`"UNBEKANNT / N/A"` when unverified), source drift, and
/// fail-closed manufacturing approval (`approval_valid == false` whenever `!all_materials_verified`).
pub fn regenerate_assembly_drawing_for_state(
    state: &mut DrawingWorkspaceState,
    asm: &AssemblyDocument,
    asm_out: &AssemblyBuildOutput,
) -> Result<DrawingFreshnessReport, String> {
    state.refresh_auto_local_date_if_unmodified();
    state.drawing_cfg.title = asm.name.clone();
    state.drawing_cfg.bom_items = asm_out.bom.clone();
    let Some(out) = generate_assembly_drawing(&asm.name, asm_out, Some(&state.drawing_cfg)) else {
        return Err(
            "Kein gueltiger 3D-Baugruppen-Volumenkoerper fuer HLR-Zeichnungsableitung vorhanden (ggf. LDR-Modus deaktivieren)"
                .into(),
        );
    };
    let live_id = out.source_identity.clone().unwrap_or_else(|| {
        compute_assembly_drawing_state_identity(
            &asm.name,
            asm_out,
            assembly_drawing_solid(asm_out, &out.config),
            &out.config,
        )
    });
    let freshness = evaluate_drawing_freshness(&out, &live_id);
    let was_empty_sheet = state.drawing_out.is_none();
    state.drawing_out = Some(out);
    if was_empty_sheet {
        state.sheet_zoom = 1.0;
    }
    state.last_live_identity = Some(live_id);
    state.last_freshness = Some(freshness.clone());
    state.last_export_error = None;
    Ok(freshness)
}

fn is_engineering_cad_check_passed(ver_rep: Option<&EngineeringVerificationReport>) -> bool {
    ver_rep.is_some_and(|v| {
        v.overall_verdict.is_pass()
            && v.drawing_release_allowed
            && v.unverified_drawing_only_gdt_count == 0
            && v.material_status.is_verified()
    })
}

fn engineering_verify_banner_style(
    ver_rep: &EngineeringVerificationReport,
    tk: &ThemeTokens,
) -> (Color32, Color32, &'static str) {
    let release_ok = ver_rep.overall_verdict.is_pass()
        && ver_rep.drawing_release_allowed
        && ver_rep.unverified_drawing_only_gdt_count == 0
        && ver_rep.material_status.is_verified();
    if release_ok {
        (
            tk.success_bg,
            tk.accent_success,
            "ENGINEERING-VERIFIKATION: PASS | drawing_release_allowed=true",
        )
    } else if !ver_rep.material_status.is_verified() {
        (
            tk.error_bg,
            tk.accent_primary,
            "ENGINEERING-VERIFIKATION: NOT_VERIFIED — Material: UNBEKANNT / nicht zugeordnet (drawing_release_allowed=false)",
        )
    } else if matches!(
        ver_rep.overall_verdict,
        OverallEngineeringVerdict::Fail | OverallEngineeringVerdict::ReleaseBlocked
    ) {
        (
            tk.error_bg,
            tk.accent_primary,
            "ENGINEERING-VERIFIKATION: FAIL | drawing_release_allowed=false",
        )
    } else if ver_rep.pmi_verification_scope == PmiVerificationScope::ModelPmiOnlyConcept
        && ver_rep.unverified_drawing_only_gdt_count > 0
    {
        (
            tk.warning_bg,
            tk.accent_warning,
            "ENGINEERING-VERIFIKATION (KONZEPT / ModelPmiOnlyConcept): Zeichnungsfreigabe BLOCKIERT (drawing_release_allowed=false)",
        )
    } else {
        (
            tk.warning_bg,
            tk.accent_warning,
            "ENGINEERING-VERIFIKATION: NOT_VERIFIED | drawing_release_allowed=false",
        )
    }
}

#[allow(clippy::too_many_arguments)]
pub fn ui_drawing(
    state: &mut DrawingWorkspaceState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    solid: Option<&BrepSolid>,
    geometry_stale: bool,
    mesh: &RenderMesh,
    mesh_revision: u64,
    mass_props: &MassProperties,
    mass_grams: f64,
    tnp_registry: Option<&TnpRegistry>,
    metrology_report: Option<&BrepMetrologyReport>,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    worker_busy: bool,
    worker_label: Option<&str>,
    status_toast: &mut String,
) -> DrawingUiOutcome {
    let mut outcome = DrawingUiOutcome::default();
    let has_assembly = assembly_ctx.is_some_and(|(asm, _)| !asm.components.is_empty());
    if !has_assembly && state.source_mode == DrawingSourceMode::ActiveAssembly {
        state.source_mode = DrawingSourceMode::ActivePart;
    }
    let is_asm_mode = state.source_mode == DrawingSourceMode::ActiveAssembly && has_assembly;
    let active_asm = if is_asm_mode { assembly_ctx } else { None };
    let active_asm_solid = active_asm
        .and_then(|(_, out_opt)| out_opt)
        .and_then(|out| assembly_drawing_solid(out, &state.drawing_cfg));
    let target_solid_ready = if is_asm_mode {
        active_asm_solid.is_some()
    } else {
        solid.is_some() && !geometry_stale
    };
    if is_asm_mode {
        if let Some((asm, out_opt)) = active_asm {
            state.drawing_cfg.title = asm.name.clone();
            if let Some(out) = out_opt {
                state.drawing_cfg.bom_items = out.bom.clone();
            }
        }
    } else if state.drawing_cfg.title.trim().is_empty() {
        state.drawing_cfg.title = doc.name.clone();
    }
    if state.drawing_out.is_none() || state.drawing_cfg.date_iso.trim().is_empty() {
        state.refresh_auto_local_date_if_unmodified();
    }

    let compute_active_identity =
        |cfg: &DrawingDocument, drw_out: Option<&DrawingOutput>| -> DrawingStateIdentity {
            if let Some((asm, Some(asm_out))) = active_asm {
                let s = assembly_drawing_solid(asm_out, cfg);
                if cfg.exploded && asm_out.exploded_compound_solid.is_none() {
                    if let Some(existing_id) = drw_out.and_then(|d| d.source_identity.as_ref()) {
                        return existing_id.clone();
                    }
                }
                compute_assembly_drawing_state_identity(&asm.name, asm_out, s, cfg)
            } else {
                compute_drawing_state_identity(doc, solid, mesh, mass_props, mass_grams, cfg)
            }
        };

    // Step 1: Compute authoritative live identity & evaluate freshness BEFORE rendering toolbar
    // or export buttons so `Auto-Update 3D == true` NEVER leaks a frame-order stale export!
    let mut live_identity = compute_active_identity(&state.drawing_cfg, state.drawing_out.as_ref());
    let mut freshness = state
        .drawing_out
        .as_ref()
        .map(|drw| evaluate_drawing_freshness(drw, &live_identity));

    let should_auto_regen_before_toolbar = target_solid_ready
        && (state.drawing_out.is_none()
            || (state.auto_update_3d && freshness.as_ref().is_some_and(|f| !f.is_current)));
    if should_auto_regen_before_toolbar {
        let regen_res = if let Some((asm, Some(asm_out))) = active_asm {
            regenerate_assembly_drawing_for_state(state, asm, asm_out)
        } else {
            regenerate_drawing_for_state(
                state,
                doc,
                solid,
                mesh,
                mesh_revision,
                mass_props,
                mass_grams,
                tnp_registry,
            )
        };
        if let Ok(rep) = regen_res {
            outcome.regenerated = true;
            if let Some(id) = state.last_live_identity.clone() {
                live_identity = id;
            }
            freshness = Some(rep);
        }
    } else {
        state.last_live_identity = Some(live_identity.clone());
        state.last_freshness = freshness.clone();
    }

    let mut manual_regen_requested = false;
    let mut cfg_mutated = false;
    let tk = active_theme_tokens();

    // Compact Top Header Bar (Row 1: Title, Source, HLR Refresh, Freshness, Auto-Update, Export, Inspector Toggle)
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.y = 3.0;
        ui.label(
            RichText::new(if is_asm_mode {
                "2D-Baugruppenzeichnung (ISO HLR + BOM)"
            } else {
                "2D-Zeichnung (ISO HLR + Schnitt A-A + GD&T)"
            })
            .size(14.0)
            .strong()
            .color(tk.accent_primary),
        );
        if has_assembly {
            ui.separator();
            if ui
                .selectable_label(
                    state.source_mode == DrawingSourceMode::ActivePart,
                    format!("Einzelteil ({})", doc.name),
                )
                .clicked()
                && state.source_mode != DrawingSourceMode::ActivePart
            {
                state.source_mode = DrawingSourceMode::ActivePart;
                state.drawing_cfg.title = doc.name.clone();
                state.drawing_cfg.bom_items.clear();
                state.drawing_out = None;
                state.sheet_zoom = 1.0;
                manual_regen_requested = true;
                cfg_mutated = true;
            }
            if let Some((asm, _)) = assembly_ctx {
                if ui
                    .selectable_label(
                        state.source_mode == DrawingSourceMode::ActiveAssembly,
                        format!("Baugruppe ({})", asm.name),
                    )
                    .clicked()
                    && state.source_mode != DrawingSourceMode::ActiveAssembly
                {
                    state.source_mode = DrawingSourceMode::ActiveAssembly;
                    state.drawing_cfg.title = asm.name.clone();
                    state.drawing_out = None;
                    state.sheet_zoom = 1.0;
                    manual_regen_requested = true;
                    cfg_mutated = true;
                }
            }
        }
        ui.separator();
        if ui
            .add_enabled(target_solid_ready, egui::Button::new("Ableiten (HLR)").small())
            .clicked()
        {
            manual_regen_requested = true;
            *status_toast = "2D-Zeichnung ueber OpenCASCADE HLR aktualisiert".into();
        }
        if is_asm_mode {
            if ui
                .add_enabled(
                    target_solid_ready,
                    egui::Button::new("Baugruppenzeichnung aktualisieren (HLR)").small(),
                )
                .clicked()
            {
                manual_regen_requested = true;
                *status_toast = "2D-Baugruppenzeichnung ueber OpenCASCADE HLR aktualisiert".into();
            }
        } else {
            if ui
                .add_enabled(
                    target_solid_ready && !worker_busy,
                    egui::Button::new("HLR-Zeichnung im Hintergrund aktualisieren").small(),
                )
                .clicked()
            {
                outcome.action = DrawingUiAction::TriggerAsyncHlr;
            }
            if worker_busy {
                ui.label(
                    RichText::new(format!(
                        "Worker aktiv: {}...",
                        worker_label.unwrap_or("HLR")
                    ))
                    .small()
                    .color(tk.accent_info),
                );
                if ui.small_button("Abbrechen").clicked() {
                    outcome.action = DrawingUiAction::CancelAsyncWorker;
                }
            }
        }
        if ui
            .checkbox(&mut state.auto_update_3d, "Auto-Update 3D")
            .on_hover_text(
                "Automatische 2D-Aktualisierung bei 3D-Aenderungen (aus = verzoegerter Entwurf mit Veraltet-Schutz)",
            )
            .changed()
            && state.auto_update_3d
            && freshness.as_ref().is_some_and(|f| !f.is_current)
        {
            manual_regen_requested = true;
        }
        if state.drawing_out.is_some() {
            ui.separator();
            let regular_export_ready = target_solid_ready
                && !cfg_mutated
                && freshness.as_ref().is_some_and(|f| f.is_exportable_regular);
            for fmt in [
                DrawingExportFormat::Svg,
                DrawingExportFormat::Pdf,
                DrawingExportFormat::Dxf,
            ] {
                let btn = ui
                    .add_enabled(regular_export_ready, egui::Button::new(fmt.label()).small())
                    .on_hover_text(format!(
                        "Aktuelle 2D-Zeichnung atomar als {} exportieren",
                        fmt.label()
                    ))
                    .on_disabled_hover_text(
                        "Regulaerer Export blockiert: Zeichnung ist VERALTET / STALE — bitte zuerst 'Jetzt aktualisieren (HLR)' oder 'Aktualisieren & Exportieren' nutzen",
                    );
                if btn.clicked() {
                    outcome.action = DrawingUiAction::Export {
                        format: fmt,
                        policy: DrawingExportPolicy::CurrentOnly,
                        auto_regen_if_stale: false,
                    };
                }
            }
        }
        ui.separator();
        if !target_solid_ready {
            ui.colored_label(
                tk.accent_primary,
                RichText::new("KEIN GUELTIGER 3D-KOERPER — EXPORT GESPERRT")
                    .small()
                    .strong(),
            );
        } else if freshness.as_ref().is_some_and(|f| f.is_exportable_regular) {
            if live_identity.is_material_verified() {
                ui.colored_label(
                    tk.accent_success,
                    RichText::new(format!(
                        "AKTUELL & ASSOZIATIV (ID: {})",
                        live_identity.short_id()
                    ))
                    .small()
                    .strong(),
                );
                let top_approval_valid = state.drawing_cfg.approval.is_some()
                    && state
                        .drawing_cfg
                        .approval_invalidation_reason_for_identity(&live_identity)
                        .is_none()
                    && state
                        .drawing_out
                        .as_ref()
                        .is_some_and(|d| d.approval_valid);
                let top_ver_passed =
                    is_engineering_cad_check_passed(state.engineering_verify_report.as_ref());
                if top_approval_valid {
                    ui.colored_label(
                        tk.accent_success,
                        RichText::new(format!(
                            "Zeichnungsfreigabe: FREIGEGEBEN (Rev. {})",
                            state.drawing_cfg.revision
                        ))
                        .small()
                        .strong(),
                    );
                } else if state.drawing_cfg.approval.is_none() {
                    let draft_status_text = if top_ver_passed {
                        "CAD-Pruefung OK | ENTWURF — noch keine formale Zeichnungsfreigabe"
                    } else {
                        "ENTWURF — noch keine formale Zeichnungsfreigabe (CAD-Pruefung separat)"
                    };
                    ui.colored_label(
                        tk.accent_warning,
                        RichText::new(draft_status_text).small().strong(),
                    )
                    .on_hover_text(
                        "Die automatische CAD-Pruefung prueft Geometrie, Werkstoff und PMI. Eine formale Zeichnungsfreigabe (FREIGEGEBEN) wird erst nach manueller Pruefer-Signatur im Inspektor erteilt.",
                    );
                }
            } else {
                ui.colored_label(
                    tk.accent_warning,
                    RichText::new(format!(
                        "AKTUELL (GEOMETRIE-ENTWURF — MASSE UNBEKANNT / N/A, ID: {})",
                        live_identity.short_id()
                    ))
                    .small()
                    .strong(),
                );
                if !state.show_inspector && state.drawing_cfg.approval.is_none() {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new("Freigabe gesperrt: Werkstoff/Masse UNBEKANNT / N/A")
                            .small()
                            .strong(),
                    );
                }
            }
            if !state.show_inspector {
                if let Some(ref reason) = state
                    .drawing_out
                    .as_ref()
                    .and_then(|d| d.approval_invalidation_reason.as_ref())
                {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(format!("UNGUELTIG: {reason}"))
                            .small()
                            .strong(),
                    );
                }
            }
        } else if state.drawing_out.is_some() {
            ui.colored_label(
                tk.accent_primary,
                RichText::new("VERALTETER ENTWURF / STALE — NICHT EXPORTBEREIT")
                    .small()
                    .strong(),
            );
        } else {
            ui.colored_label(
                tk.text_muted,
                RichText::new("Noch keine 2D-Zeichnung abgeleitet").small(),
            );
        }
        if !state.show_inspector {
            if let Some(ref ver_rep) = state.engineering_verify_report {
                let (_v_bg, v_col, v_title) = engineering_verify_banner_style(ver_rep, &tk);
                ui.separator();
                ui.colored_label(v_col, RichText::new(v_title).small().strong());
            }
        }
    });

    // Compact Top Sheet & View Bar (Row 2: Format, Orientation, Multi-Sheet, Auto-Fit, Zoom, Quick Toggles, Inspector)
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        egui::ComboBox::from_id_salt("drw_sheet_cb_v3")
            .selected_text(
                state
                    .drawing_cfg
                    .sheet_size
                    .label_with_orientation(state.drawing_cfg.orientation),
            )
            .width(126.0)
            .show_ui(ui, |ui| {
                for sz in SheetSize::ALL {
                    if ui
                        .selectable_value(
                            &mut state.drawing_cfg.sheet_size,
                            sz,
                            sz.label_with_orientation(state.drawing_cfg.orientation),
                        )
                        .changed()
                    {
                        if let Some(first) = state.drawing_cfg.sheets.first_mut() {
                            first.size = sz;
                        }
                        state.sheet_zoom = 1.0;
                        cfg_mutated = true;
                    }
                }
            });
        let orient_lbl = state.drawing_cfg.orientation.label_de();
        if ui
            .small_button(orient_lbl)
            .on_hover_text("Blattausrichtung umschalten (Querformat <-> Hochformat)")
            .clicked()
        {
            state.drawing_cfg.orientation = match state.drawing_cfg.orientation {
                SheetOrientation::Landscape => SheetOrientation::Portrait,
                SheetOrientation::Portrait => SheetOrientation::Landscape,
            };
            if let Some(first) = state.drawing_cfg.sheets.first_mut() {
                first.orientation = state.drawing_cfg.orientation;
            }
            state.sheet_zoom = 1.0;
            cfg_mutated = true;
        }
        ui.label(
            RichText::new(format!(
                "Blatt {}/{}",
                state.drawing_cfg.active_sheet_number(),
                state.drawing_cfg.sheet_count()
            ))
            .small()
            .strong()
            .color(tk.accent_info),
        );
        if state.drawing_cfg.sheets.len() > 1 {
            let active_no = state.drawing_cfg.active_sheet_number();
            let mut sheet_nos: Vec<u32> = state
                .drawing_cfg
                .sheets
                .iter()
                .map(|s| s.sheet_number.max(1))
                .collect();
            sheet_nos.sort_unstable();
            sheet_nos.dedup();
            for sno in sheet_nos {
                if ui
                    .selectable_label(active_no == sno, format!("Blatt {sno}"))
                    .on_hover_text(format!("Auf Zeichnungsblatt {sno} umschalten"))
                    .clicked()
                    && switch_active_drawing_sheet(&mut state.drawing_cfg, sno)
                {
                    state.sheet_zoom = 1.0;
                    cfg_mutated = true;
                    *status_toast = format!("Aktives Zeichnungsblatt: Blatt {sno}");
                }
            }
        }
        if ui
            .small_button("+ Blatt")
            .on_hover_text("Weiteres Zeichnungsblatt zur Zeichnungsmappe hinzufuegen")
            .clicked()
        {
            if state.drawing_cfg.sheets.is_empty() {
                state.drawing_cfg.sheets.push(DrawingSheetSpec {
                    sheet_number: 1,
                    title: "Blatt 1 (Hauptansichten)".into(),
                    size: state.drawing_cfg.sheet_size,
                    orientation: state.drawing_cfg.orientation,
                    scale: 1.0,
                });
            }
            let next_no = state
                .drawing_cfg
                .sheets
                .iter()
                .map(|s| s.sheet_number)
                .max()
                .unwrap_or(0)
                + 1;
            state.drawing_cfg.sheets.push(DrawingSheetSpec {
                sheet_number: next_no,
                title: format!("Blatt {next_no} (Details)"),
                size: state.drawing_cfg.sheet_size,
                orientation: state.drawing_cfg.orientation,
                scale: 1.0,
            });
            cfg_mutated = true;
            *status_toast = format!(
                "Zeichnungsblatt #{next_no} hinzugefuegt (Gesamt: {} Blaetter)",
                state.drawing_cfg.sheet_count()
            );
        }
        if state.drawing_cfg.sheets.len() > 1
            && ui
                .small_button("- Blatt")
                .on_hover_text("Letztes Zusatzblatt entfernen")
                .clicked()
        {
            if let Some(max_no) = state
                .drawing_cfg
                .sheets
                .iter()
                .map(|s| s.sheet_number)
                .max()
            {
                if let Some(pos) = state
                    .drawing_cfg
                    .sheets
                    .iter()
                    .position(|s| s.sheet_number == max_no)
                {
                    state.drawing_cfg.sheets.remove(pos);
                }
            }
            if let Some(first) = state.drawing_cfg.sheets.first() {
                state.drawing_cfg.sheet_size = first.size;
                state.drawing_cfg.orientation = first.orientation;
            }
            state.sheet_zoom = 1.0;
            cfg_mutated = true;
        }
        ui.separator();
        if ui
            .small_button("Blatt einpassen")
            .on_hover_text("ISO-Zeichnungsblatt optimal in den Zeichenbereich einpassen (100 %)")
            .clicked()
        {
            state.sheet_zoom = 1.0;
            *status_toast = "Zeichnungsblatt eingepasst (100 %)".into();
        }
        ui.label(RichText::new("Zoom:").small().color(tk.text_secondary));
        ui.add(
            egui::Slider::new(&mut state.sheet_zoom, 0.5..=2.5)
                .show_value(false)
                .clamping(egui::SliderClamping::Always),
        );
        ui.label(
            RichText::new(format!("{:.0} %", state.sheet_zoom * 100.0))
                .small()
                .color(tk.text_muted),
        );
        ui.separator();
        cfg_mutated |= ui
            .checkbox(&mut state.drawing_cfg.show_hidden_lines, "Verdeckte")
            .changed();
        cfg_mutated |= ui
            .checkbox(&mut state.drawing_cfg.include_section_view, "Schnitt A-A")
            .changed();
        cfg_mutated |= ui
            .checkbox(
                &mut state.drawing_cfg.show_hole_table,
                "Bohrungstabelle (DIN)",
            )
            .changed();
        cfg_mutated |= ui
            .checkbox(&mut state.drawing_cfg.exploded, "Explosionsansicht")
            .changed();
        ui.separator();
        if ui
            .add(
                egui::Button::new(RichText::new("Inspektor").small().strong().color(
                    if state.show_inspector {
                        Color32::WHITE
                    } else {
                        tk.text_primary
                    },
                ))
                .selected(state.show_inspector),
            )
            .on_hover_text(
                "Rechten Zeichnungs-Inspektor (Freigabe, GD&T, Werkzeuge) ein-/ausblenden",
            )
            .clicked()
        {
            state.show_inspector = !state.show_inspector;
        }
    });

    // Conditional Alert Strip (0 px height when document is healthy and current)
    if !live_identity.is_material_verified() {
        let drift_frame = egui::Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.4_f32, tk.accent_primary))
            .corner_radius(egui::CornerRadius::same(4))
            .inner_margin(egui::Margin::symmetric(8, 4));
        drift_frame.show(ui, |ui| {
            if live_identity.linked_source_drift_detected {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(
                        "DRIFT: Verknuepfte CAD-Quelle geaendert — Schriftfeld-Masse: UNBEKANNT / N/A (Fertigungsfreigabe gesperrt)",
                    )
                    .small()
                    .strong(),
                );
                if let Some(ref reason) = live_identity.linked_source_drift_reason {
                    ui.label(
                        RichText::new(format!("Ursache: {}", sanitize_ui_text(reason)))
                            .small()
                            .color(tk.text_primary),
                    );
                }
                if !is_asm_mode
                    && ui
                        .add(
                            egui::Button::new(
                                RichText::new("Verknüpfte Quelle bestätigen / aktualisieren")
                                    .small()
                                    .strong()
                                    .color(Color32::WHITE),
                            )
                            .fill(tk.selection_fill),
                        )
                        .clicked()
                {
                    outcome.action = DrawingUiAction::ConfirmLinkedSourceRefresh;
                }
            } else {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(
                        "Material: UNBEKANNT / nicht zugeordnet — Schriftfeld-Masse: UNBEKANNT / N/A (nur Geometrie-Entwurf, Fertigungsfreigabe gesperrt)",
                    )
                    .small()
                    .strong(),
                );
            }
            if let Some((_, Some(asm_out))) = active_asm {
                if !asm_out.unverified_material_components.is_empty() {
                    ui.label(
                        RichText::new(format!(
                            "Unverifizierte Baugruppen-Komponenten: {}",
                            sanitize_ui_text(&asm_out.unverified_material_components.join(" | "))
                        ))
                        .small()
                        .color(tk.text_primary),
                    );
                }
            }
        });
        ui.add_space(2.0);
    }

    if let Some(ref rep) = freshness {
        if !rep.is_exportable_regular && state.drawing_out.is_some() {
            let causes_text = if rep.causes.is_empty() {
                rep.summary_de.clone()
            } else {
                rep.causes
                    .iter()
                    .map(|c| c.label_de())
                    .collect::<Vec<_>>()
                    .join(" | ")
            };
            let banner_frame = egui::Frame::NONE
                .fill(tk.error_bg)
                .stroke(Stroke::new(1.5_f32, tk.accent_primary))
                .corner_radius(egui::CornerRadius::same(4))
                .inner_margin(egui::Margin::symmetric(8, 5));
            banner_frame.show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label(
                        RichText::new("VERALTETER ENTWURF / STALE — NICHT EXPORTBEREIT")
                            .strong()
                            .color(tk.accent_primary),
                    );
                    ui.label(
                        RichText::new(format!("Ursache(n): {causes_text}"))
                            .small()
                            .color(tk.text_primary),
                    );
                });
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(
                            target_solid_ready,
                            egui::Button::new(
                                RichText::new("Jetzt aktualisieren (HLR)")
                                    .strong()
                                    .color(Color32::WHITE),
                            )
                            .fill(tk.info_button_fill),
                        )
                        .clicked()
                    {
                        manual_regen_requested = true;
                        *status_toast = "2D-Zeichnung ueber OpenCASCADE HLR aktualisiert".into();
                    }
                    ui.separator();
                    ui.strong("Aktualisieren & Exportieren:");
                    for fmt in [
                        DrawingExportFormat::Svg,
                        DrawingExportFormat::Pdf,
                        DrawingExportFormat::Dxf,
                    ] {
                        if ui
                            .add_enabled(
                                target_solid_ready,
                                egui::Button::new(format!("Aktualisieren & {}", fmt.label())),
                            )
                            .on_hover_text(
                                "Synchron neu ableiten, Aktualitaet pruefen und atomar exportieren",
                            )
                            .clicked()
                        {
                            outcome.action = DrawingUiAction::Export {
                                format: fmt,
                                policy: DrawingExportPolicy::CurrentOnly,
                                auto_regen_if_stale: true,
                            };
                        }
                    }
                    ui.separator();
                    ui.label(
                        RichText::new("Entwurf (Wasserzeichen):")
                            .small()
                            .color(tk.accent_warning),
                    );
                    for fmt in [
                        DrawingExportFormat::Svg,
                        DrawingExportFormat::Pdf,
                        DrawingExportFormat::Dxf,
                    ] {
                        if ui
                            .small_button(format!("Entwurf {}", fmt.label()))
                            .on_hover_text(
                                "Bewusster Sonderexport des veralteten Entwurfs mit unuebersehbarem Wasserzeichen",
                            )
                            .clicked()
                        {
                            outcome.action = DrawingUiAction::Export {
                                format: fmt,
                                policy: DrawingExportPolicy::ExplicitStaleDraft,
                                auto_regen_if_stale: false,
                            };
                        }
                    }
                });
            });
            ui.add_space(2.0);
        }
    }

    if let Some(notice) = state.last_discarded_stale_job_notice.clone() {
        let mut dismiss_notice = false;
        let notice_frame = egui::Frame::NONE
            .fill(tk.warning_bg)
            .stroke(Stroke::new(1.0_f32, tk.accent_warning))
            .inner_margin(egui::Margin::symmetric(8, 4));
        notice_frame.show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(format!("HLR-Schutz: {notice}"))
                        .small()
                        .strong()
                        .color(tk.accent_warning),
                );
                if ui.small_button("OK").clicked() {
                    dismiss_notice = true;
                }
            });
        });
        if dismiss_notice {
            state.last_discarded_stale_job_notice = None;
        }
    }

    if let Some(err) = state.last_export_error.clone() {
        let mut dismiss_err = false;
        let err_frame = egui::Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.2_f32, tk.accent_primary))
            .inner_margin(egui::Margin::symmetric(8, 4));
        err_frame.show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(format!("Export-Fehler: {err}"))
                        .small()
                        .strong()
                        .color(tk.accent_primary),
                );
                if ui.small_button("Schliessen").clicked() {
                    dismiss_err = true;
                }
            });
        });
        if dismiss_err {
            state.last_export_error = None;
        }
    }

    if let Some(ref rec) = state.last_export_receipt {
        let short_sha = &rec.sha256[..rec.sha256.len().min(12)];
        let (lbl, col) = if rec.is_stale_draft {
            (
                format!(
                    "Letzter Export (VERALTETER ENTWURF / WASSERZEICHEN): {} ({} Bytes, SHA256:{}) -> {}",
                    rec.format.label(),
                    rec.bytes_written,
                    short_sha,
                    rec.path.display()
                ),
                tk.accent_warning,
            )
        } else {
            (
                format!(
                    "Letzter Export (atomar, aktuell): {} ({} Bytes, SHA256:{}) -> {}",
                    rec.format.label(),
                    rec.bytes_written,
                    short_sha,
                    rec.path.display()
                ),
                tk.accent_success,
            )
        };
        ui.label(RichText::new(lbl).small().color(col));
    }

    ui.separator();

    // Full-Height 2-Column Split:
    // - Executed right-to-left so the Right Inspector mutates config/approval BEFORE
    //   same-frame synchronous HLR regeneration and Left Auto-Fit ISO Sheet rendering!
    let body_avail = ui.available_size();
    let inspector_w = if state.show_inspector && body_avail.x >= 520.0 {
        if body_avail.x < 940.0 {
            245.0_f32
        } else {
            275.0_f32
        }
    } else {
        0.0_f32
    };
    let split_gap = if inspector_w > 0.0 { 8.0_f32 } else { 0.0_f32 };
    let sheet_col_w = (body_avail.x - inspector_w - split_gap).max(160.0);
    let body_h = body_avail.y.max(160.0);

    let mut sheet_changed = false;

    ui.allocate_ui_with_layout(
        Vec2::new(body_avail.x.max(160.0), body_h),
        egui::Layout::right_to_left(egui::Align::Min),
        |ui| {
            ui.spacing_mut().item_spacing.x = 0.0;

            // RIGHT COLUMN: Scrollable Drawing Inspector (Approval, GD&T/PMI, Threads, Tools, Title Block, Welds)
            if inspector_w > 0.0 {
                ui.allocate_ui_with_layout(
                    Vec2::new(inspector_w, body_h),
                    egui::Layout::top_down(egui::Align::LEFT),
                    |ui| {
                        egui::Frame::NONE
                            .fill(tk.panel_bg)
                            .stroke(Stroke::new(1.0_f32, tk.border))
                            .corner_radius(egui::CornerRadius::same(4))
                            .inner_margin(egui::Margin::symmetric(7, 6))
                            .show(ui, |ui| {
                                ui.set_min_height((body_h - 14.0).max(120.0));
                                egui::ScrollArea::vertical()
                                    .id_salt("drw_right_inspector_scroll")
                                    .auto_shrink([false, false])
                                    .show(ui, |ui| {
                                        // 1. Controlled Auditable SHA-256 Manufacturing Approval Card (Top - Zero Scroll!)
                                        if cfg_mutated {
                                            live_identity = compute_active_identity(
                                                &state.drawing_cfg,
                                                state.drawing_out.as_ref(),
                                            );
                                        }
                                        let invalid_reason = state
                                            .drawing_cfg
                                            .approval_invalidation_reason_for_identity(
                                                &live_identity,
                                            );
                                        let is_valid_now_pre = invalid_reason.is_none();
                                        egui::Frame::NONE
                                            .fill(tk.surface_bg)
                                            .stroke(Stroke::new(1.0_f32, tk.border))
                                            .corner_radius(egui::CornerRadius::same(4))
                                            .inner_margin(egui::Margin::symmetric(6, 5))
                                            .show(ui, |ui| {
                                                ui.label(
                                                    RichText::new("Freigabe (SHA-256)")
                                                        .small()
                                                        .strong()
                                                        .color(tk.text_primary),
                                                );
                                                ui.horizontal_wrapped(|ui| {
                                                    ui.checkbox(
                                                        &mut state.drw_checklist.dimensions_verified,
                                                        "Masse",
                                                    );
                                                    ui.checkbox(
                                                        &mut state.drw_checklist.tolerances_verified,
                                                        "Toleranzen",
                                                    );
                                                    ui.checkbox(
                                                        &mut state.drw_checklist.material_verified,
                                                        "Werkstoff",
                                                    );
                                                });
                                                ui.horizontal(|ui| {
                                                    ui.add(
                                                        egui::TextEdit::singleline(
                                                            &mut state.drw_approver,
                                                        )
                                                        .hint_text("Pruefer")
                                                        .desired_width(110.0),
                                                    );
                                                    if ui
                                                        .add(
                                                            egui::TextEdit::singleline(
                                                                &mut state.drw_date_iso,
                                                            )
                                                            .hint_text("YYYY-MM-DD")
                                                            .desired_width(82.0),
                                                        )
                                                        .changed()
                                                    {
                                                        state.date_iso_custom = true;
                                                    }
                                                });
                                                if !is_valid_now_pre {
                                                    if ui
                                                        .add_enabled(
                                                            target_solid_ready
                                                                && live_identity
                                                                    .is_material_verified(),
                                                            egui::Button::new(
                                                                "Fertigungsfreigabe erteilen",
                                                            )
                                                            .small(),
                                                        )
                                                        .on_disabled_hover_text(
                                                            "Fertigungsfreigabe gesperrt: Werkstoff/Masse ist nicht verifiziert (UNBEKANNT / N/A) oder verknuepfte Quelle ist abgewichen.",
                                                        )
                                                        .clicked()
                                                    {
                                                        if !is_asm_mode
                                                            && state
                                                                .drawing_cfg
                                                                .title
                                                                .trim()
                                                                .is_empty()
                                                        {
                                                            state.drawing_cfg.title =
                                                                doc.name.clone();
                                                        }
                                                        let approval_live_id =
                                                            compute_active_identity(
                                                                &state.drawing_cfg,
                                                                state.drawing_out.as_ref(),
                                                            );
                                                        match state
                                                            .drawing_cfg
                                                            .approve_for_manufacturing_with_identity(
                                                                &state.drw_approver,
                                                                &state.drw_date_iso,
                                                                &state.drw_note,
                                                                state.drw_checklist.clone(),
                                                                &approval_live_id,
                                                            ) {
                                                            Ok(()) => {
                                                                cfg_mutated = true;
                                                                manual_regen_requested = true;
                                                                *status_toast = format!(
                                                                    "Fertigungsfreigabe Rev. {} (SHA-256 gebunden) erteilt",
                                                                    state.drawing_cfg.revision
                                                                );
                                                            }
                                                            Err(errs) => {
                                                                *status_toast = format!(
                                                                    "Freigabe verweigert: {}",
                                                                    errs.join(" | ")
                                                                )
                                                            }
                                                        }
                                                    }
                                                    if state.drawing_cfg.approval.is_some() {
                                                        if let Some(ref reason) = invalid_reason {
                                                            ui.colored_label(
                                                                tk.accent_primary,
                                                                RichText::new(format!(
                                                                    "UNGUELTIG: {reason}"
                                                                ))
                                                                .small(),
                                                            );
                                                        }
                                                    } else if !live_identity.is_material_verified() {
                                                        ui.colored_label(
                                                            tk.accent_primary,
                                                            RichText::new(
                                                                "Freigabe gesperrt: Werkstoff/Masse UNBEKANNT / N/A",
                                                            )
                                                            .small()
                                                            .strong(),
                                                        );
                                                    } else {
                                                        let card_ver_passed =
                                                            is_engineering_cad_check_passed(
                                                                state
                                                                    .engineering_verify_report
                                                                    .as_ref(),
                                                            );
                                                        let card_draft_note = if card_ver_passed {
                                                            "Status: ENTWURF — noch keine formale Zeichnungsfreigabe (CAD-Pruefung OK; Pruefer-Signatur offen)"
                                                        } else {
                                                            "Status: ENTWURF — noch keine formale Zeichnungsfreigabe (CAD-Pruefung separat)"
                                                        };
                                                        ui.colored_label(
                                                            tk.accent_warning,
                                                            RichText::new(card_draft_note)
                                                                .size(10.0),
                                                        );
                                                    }
                                                } else {
                                                    ui.horizontal_wrapped(|ui| {
                                                        ui.colored_label(
                                                            tk.accent_success,
                                                            RichText::new(format!(
                                                                "FREIGEGEBEN (Rev. {}, ID:{})",
                                                                state.drawing_cfg.revision,
                                                                live_identity.short_id()
                                                            ))
                                                            .small()
                                                            .strong(),
                                                        );
                                                        if ui.small_button("Widerrufen").clicked() {
                                                            state.drawing_cfg.revoke_approval();
                                                            cfg_mutated = true;
                                                            manual_regen_requested = true;
                                                            *status_toast =
                                                                "Freigabe widerrufen (zurueck auf ENTWURF)"
                                                                    .into();
                                                        }
                                                    });
                                                }
                                            });

                                        ui.add_space(4.0);

                                        // 2. GD&T & PMI-Scope Verification Card (Visible above fold!)
                                        let mut scope_changed = false;
                                        egui::Frame::NONE
                                            .fill(tk.surface_bg)
                                            .stroke(Stroke::new(1.0_f32, tk.border))
                                            .corner_radius(egui::CornerRadius::same(4))
                                            .inner_margin(egui::Margin::symmetric(6, 5))
                                            .show(ui, |ui| {
                                                ui.label(
                                                    RichText::new("GD&T & PMI-Freigabe")
                                                        .small()
                                                        .strong()
                                                        .color(tk.text_primary),
                                                );
                                                ui.horizontal_wrapped(|ui| {
                                                    egui::ComboBox::from_id_salt("gdt_sym_cb_v3")
                                                        .selected_text(state.new_gdt_sym.ascii_code())
                                                        .width(56.0)
                                                        .show_ui(ui, |ui| {
                                                            for s in GdtSymbol::ALL {
                                                                ui.selectable_value(
                                                                    &mut state.new_gdt_sym,
                                                                    s,
                                                                    format!(
                                                                        "{} - {}",
                                                                        s.ascii_code(),
                                                                        s.label_de()
                                                                    ),
                                                                );
                                                            }
                                                        });
                                                    crate::ui::i18n::drag_length_mm_precision(
                                                        ui,
                                                        &mut state.new_gdt_tol,
                                                        "t=",
                                                        0.005,
                                                        0.001..=5.0,
                                                        3,
                                                    );
                                                    ui.add(
                                                        egui::TextEdit::singleline(
                                                            &mut state.new_gdt_datum,
                                                        )
                                                        .desired_width(26.0)
                                                        .hint_text(crate::ui::i18n::t(
                                                            "Bezug", "Datum",
                                                        )),
                                                    );
                                                    ui.add(
                                                        egui::TextEdit::singleline(
                                                            &mut state.new_gdt_note,
                                                        )
                                                        .desired_width(84.0)
                                                        .hint_text(crate::ui::i18n::t(
                                                            "Hinweis", "Note",
                                                        )),
                                                    );
                                                });
                                                ui.horizontal_wrapped(|ui| {
                                                    if ui
                                                        .small_button("+ GD&T")
                                                        .on_hover_text(
                                                            "Persistente Modell-PMI GD&T-Toleranz hinzufuegen",
                                                        )
                                                        .clicked()
                                                    {
                                                        state.drawing_cfg.gdt_callouts.push(
                                                            GdtCallout {
                                                                symbol: state.new_gdt_sym,
                                                                tolerance_mm: state.new_gdt_tol,
                                                                datum: state.new_gdt_datum.clone(),
                                                                note: state.new_gdt_note.clone(),
                                                                ..Default::default()
                                                            },
                                                        );
                                                        outcome.pmi_mutated = true;
                                                        cfg_mutated = true;
                                                    }
                                                    if ui
                                                        .small_button("+ Nur Zeichnung")
                                                        .on_hover_text(
                                                            "Reine Drawing-Only GD&T-Annotation hinzufuegen (wird getrennt von Modell-PMI gefuehrt, 0 Doppelzaehlung)",
                                                        )
                                                        .clicked()
                                                    {
                                                        let note_base = state.new_gdt_note.trim();
                                                        let drawing_only_note = if note_base.is_empty()
                                                        {
                                                            "Drawing-Only".to_string()
                                                        } else {
                                                            note_base.to_string()
                                                        };
                                                        let callout = GdtCallout {
                                                            symbol: state.new_gdt_sym,
                                                            tolerance_mm: state.new_gdt_tol,
                                                            datum: state.new_gdt_datum.clone(),
                                                            note: drawing_only_note,
                                                            ..Default::default()
                                                        };
                                                        let cid = callout.stable_pmi_id();
                                                        if !state
                                                            .drawing_only_gdt
                                                            .iter()
                                                            .any(|g| g.stable_pmi_id() == cid)
                                                        {
                                                            state.drawing_only_gdt.push(callout);
                                                        }
                                                        sync_drawing_cfg_pmi_partitioned(doc, state);
                                                        cfg_mutated = true;
                                                    }
                                                    if !state.drawing_only_gdt.is_empty()
                                                        && ui
                                                            .small_button("- Nur Zeichnung")
                                                            .clicked()
                                                    {
                                                        state.drawing_only_gdt.pop();
                                                        sync_drawing_cfg_pmi_partitioned(doc, state);
                                                        cfg_mutated = true;
                                                    }
                                                    if !state.drawing_cfg.gdt_callouts.is_empty()
                                                        && ui
                                                            .small_button("Letztes GD&T entf.")
                                                            .clicked()
                                                    {
                                                        if let Some(removed) =
                                                            state.drawing_cfg.gdt_callouts.pop()
                                                        {
                                                            let rid = removed.stable_pmi_id();
                                                            let before_do =
                                                                state.drawing_only_gdt.len();
                                                            state
                                                                .drawing_only_gdt
                                                                .retain(|g| g.stable_pmi_id() != rid);
                                                            if state.drawing_only_gdt.len()
                                                                == before_do
                                                            {
                                                                outcome.pmi_mutated = true;
                                                            }
                                                        }
                                                        cfg_mutated = true;
                                                    }
                                                });

                                                let pmi_part = state
                                                    .drawing_out
                                                    .as_ref()
                                                    .filter(|_| !cfg_mutated)
                                                    .map(|d| d.pmi_partition.clone())
                                                    .unwrap_or_else(|| {
                                                        partition_model_vs_drawing_pmi(
                                                            doc,
                                                            &state.drawing_cfg,
                                                        )
                                                    });
                                                ui.label(
                                                    RichText::new(format!(
                                                        "Modell-PMI: {} GD&T / {} Bezuege | Drawing-Only: {} GD&T / {} Bezuege | Gesamt (dedupliziert): {} GD&T | {} manuelle Masse",
                                                        pmi_part.model_pmi_gdt_count,
                                                        pmi_part.model_pmi_datum_ids.len(),
                                                        pmi_part.drawing_only_gdt_count,
                                                        pmi_part.drawing_only_datum_ids.len(),
                                                        pmi_part.deduplicated_total_gdt_count,
                                                        state.drawing_cfg.manual_dimensions.len()
                                                    ))
                                                    .size(10.0)
                                                    .color(tk.text_secondary),
                                                );

                                                let do_cnt = pmi_part.drawing_only_gdt_count;
                                                let model_cnt = pmi_part.model_pmi_gdt_count;
                                                let total_mfg_cnt =
                                                    model_cnt.saturating_add(do_cnt);
                                                if let Some(met) = metrology_report {
                                                    let (badge, col, release_ok) =
                                                        match met.overall_status {
                                                            MetrologyStatus::Fail => (
                                                                "GD&T-Pruefung: FAIL",
                                                                tk.accent_primary,
                                                                false,
                                                            ),
                                                            MetrologyStatus::NotVerified => (
                                                                "GD&T-Pruefung: NOT_VERIFIED",
                                                                tk.accent_warning,
                                                                false,
                                                            ),
                                                            MetrologyStatus::Pass
                                                                if do_cnt > 0 =>
                                                            {
                                                                match state.pmi_verification_scope {
                                                                    PmiVerificationScope::ModelAndDrawingAnnotations => (
                                                                        "GD&T-Pruefung: NOT_VERIFIED (DrawingOnly ungeprueft)",
                                                                        tk.accent_warning,
                                                                        false,
                                                                    ),
                                                                    PmiVerificationScope::ModelPmiOnlyConcept => (
                                                                        "GD&T-Pruefung: KONZEPT (ModelPmiOnlyConcept - Zeichnungsfreigabe BLOCKIERT)",
                                                                        tk.accent_warning,
                                                                        false,
                                                                    ),
                                                                }
                                                            }
                                                            MetrologyStatus::Pass => (
                                                                "GD&T-Pruefung: PASS",
                                                                tk.accent_success,
                                                                true,
                                                            ),
                                                        };
                                                    ui.colored_label(
                                                        col,
                                                        RichText::new(badge).small().strong(),
                                                    );
                                                    ui.label(
                                                        RichText::new(format!(
                                                            "Soll-Ist (Modell-PMI): {} | Drawing-Only (ungeprueft): {} | Gesamt: {} | Zeichnungsfreigabe: {}",
                                                            sanitize_ui_text(&met.soll_ist_summary()),
                                                            do_cnt,
                                                            total_mfg_cnt,
                                                            if release_ok {
                                                                "ERLAUBT"
                                                            } else {
                                                                "BLOCKIERT (drawing_release_allowed=false)"
                                                            }
                                                        ))
                                                        .size(10.0)
                                                        .color(if release_ok {
                                                            tk.text_primary
                                                        } else {
                                                            col
                                                        }),
                                                    );
                                                } else {
                                                    ui.colored_label(
                                                        tk.accent_warning,
                                                        RichText::new(format!(
                                                            "GD&T-Pruefung: NOT_VERIFIED (noch keine 3D-Metrologie ausgefuehrt | Modell-PMI: {model_cnt}, Drawing-Only: {do_cnt})"
                                                        ))
                                                        .size(10.0)
                                                        .strong(),
                                                    );
                                                }
                                                ui.horizontal_wrapped(|ui| {
                                                    ui.label(
                                                        RichText::new("PMI-Scope:")
                                                            .small()
                                                            .strong(),
                                                    );
                                                    if ui
                                                        .selectable_label(
                                                            state.pmi_verification_scope
                                                                == PmiVerificationScope::ModelAndDrawingAnnotations,
                                                            "Modell + Zeichnung",
                                                        )
                                                        .clicked()
                                                        && state.pmi_verification_scope
                                                            != PmiVerificationScope::ModelAndDrawingAnnotations
                                                    {
                                                        state.pmi_verification_scope =
                                                            PmiVerificationScope::ModelAndDrawingAnnotations;
                                                        scope_changed = true;
                                                    }
                                                    if ui
                                                        .selectable_label(
                                                            state.pmi_verification_scope
                                                                == PmiVerificationScope::ModelPmiOnlyConcept,
                                                            "Nur Modell-PMI (Konzept)",
                                                        )
                                                        .clicked()
                                                        && state.pmi_verification_scope
                                                            != PmiVerificationScope::ModelPmiOnlyConcept
                                                    {
                                                        state.pmi_verification_scope =
                                                            PmiVerificationScope::ModelPmiOnlyConcept;
                                                        scope_changed = true;
                                                    }
                                                    if ui
                                                        .add_enabled(
                                                            solid.is_some() && !geometry_stale,
                                                            egui::Button::new("PMI-Freigabe pruefen")
                                                                .small(),
                                                        )
                                                        .clicked()
                                                    {
                                                        outcome.action =
                                                            DrawingUiAction::RunEngineeringVerification;
                                                    }
                                                });

                                                if let Some(ref mut ver_rep) =
                                                    state.engineering_verify_report
                                                {
                                                    if scope_changed
                                                        || cfg_mutated
                                                        || outcome.pmi_mutated
                                                    {
                                                        ver_rep.apply_drawing_only_gdt_gate(
                                                            pmi_part.drawing_only_gdt_count,
                                                            state.pmi_verification_scope,
                                                            true,
                                                        );
                                                    }
                                                    let (v_bg, v_col, v_title) =
                                                        engineering_verify_banner_style(
                                                            ver_rep, &tk,
                                                        );
                                                    let model_eval = ver_rep
                                                        .gdt_metrology
                                                        .as_ref()
                                                        .map_or(0, |g| g.evaluated_gdt_count);
                                                    let model_ann = ver_rep
                                                        .gdt_metrology
                                                        .as_ref()
                                                        .map_or(0, |g| g.annotated_model_pmi_count);
                                                    egui::Frame::NONE
                                                        .fill(v_bg)
                                                        .stroke(Stroke::new(1.1_f32, v_col))
                                                        .corner_radius(egui::CornerRadius::same(4))
                                                        .inner_margin(egui::Margin::symmetric(6, 4))
                                                        .show(ui, |ui| {
                                                            ui.colored_label(
                                                                v_col,
                                                                RichText::new(v_title)
                                                                    .size(10.0)
                                                                    .strong(),
                                                            );
                                                            ui.label(
                                                                RichText::new(format!(
                                                                    "Verdict: {:?} | Modell-PMI: {model_eval}/{model_ann} | Drawing-Only: {} (ungeprueft: {}) | Fertigungs-GD&T gesamt: {} | Scope: {:?} | drawing_release_allowed={}",
                                                                    ver_rep.overall_verdict,
                                                                    ver_rep.drawing_only_gdt_count,
                                                                    ver_rep.unverified_drawing_only_gdt_count,
                                                                    ver_rep.total_manufacturing_gdt_count,
                                                                    ver_rep.pmi_verification_scope,
                                                                    ver_rep.drawing_release_allowed
                                                                ))
                                                                .size(10.0)
                                                                .color(tk.text_primary),
                                                            );
                                                            if is_engineering_cad_check_passed(
                                                                Some(ver_rep),
                                                            ) {
                                                                let (rel_col, rel_note) =
                                                                    if is_valid_now_pre {
                                                                        (
                                                                            tk.accent_success,
                                                                            "CAD-Pruefung OK & formale Zeichnungsfreigabe aktiv (FREIGEGEBEN).",
                                                                        )
                                                                    } else {
                                                                        (
                                                                            tk.accent_warning,
                                                                            "CAD-Pruefung OK (freigabefaehig) — Zeichnungsstatus bleibt ENTWURF bis zur formalen Zeichnungsfreigabe oben.",
                                                                        )
                                                                    };
                                                                ui.colored_label(
                                                                    rel_col,
                                                                    RichText::new(rel_note)
                                                                        .size(10.0),
                                                                );
                                                            }
                                                            for hint in
                                                                ver_rep.remediation_hints.iter().take(2)
                                                            {
                                                                ui.colored_label(
                                                                    tk.accent_warning,
                                                                    RichText::new(format!(
                                                                        "- {}",
                                                                        sanitize_ui_text(hint)
                                                                    ))
                                                                    .size(10.0),
                                                                );
                                                            }
                                                        });
                                                }
                                            });

                                        // 3. Authoritative Threads vs. Unverified Heuristic Core-Drill Hints (Visible above fold!)
                                        if let Some(ref drw) = state.drawing_out {
                                            ui.add_space(4.0);
                                            egui::Frame::NONE
                                                .fill(tk.surface_bg)
                                                .stroke(Stroke::new(1.0_f32, tk.border))
                                                .corner_radius(egui::CornerRadius::same(4))
                                                .inner_margin(egui::Margin::symmetric(6, 4))
                                                .show(ui, |ui| {
                                                    let auth_summary = if drw
                                                        .detected_threads
                                                        .is_empty()
                                                    {
                                                        "Verifizierte Gewinde (SVG/PDF/DXF/STEP): 0"
                                                            .to_string()
                                                    } else {
                                                        let labels: Vec<String> = drw
                                                            .detected_threads
                                                            .iter()
                                                            .map(|t| {
                                                                format!(
                                                                    "{}x{:.2}",
                                                                    t.designation, t.pitch_mm
                                                                )
                                                            })
                                                            .collect();
                                                        format!(
                                                            "Verifizierte Gewinde (SVG/PDF/DXF/STEP): {} ({})",
                                                            drw.detected_threads.len(),
                                                            labels.join(", ")
                                                        )
                                                    };
                                                    ui.colored_label(
                                                        if drw.detected_threads.is_empty() {
                                                            tk.text_muted
                                                        } else {
                                                            tk.accent_info
                                                        },
                                                        RichText::new(auth_summary)
                                                            .small()
                                                            .strong(),
                                                    );
                                                    if !drw.heuristic_thread_hints.is_empty() {
                                                        let hint_labels: Vec<String> = drw
                                                            .heuristic_thread_hints
                                                            .iter()
                                                            .take(4)
                                                            .map(|h| {
                                                                format!(
                                                                    "~{} (Ø{:.2})",
                                                                    h.designation, h.core_dia_mm
                                                                )
                                                            })
                                                            .collect();
                                                        ui.colored_label(
                                                            tk.accent_warning,
                                                            RichText::new(format!(
                                                                "Heuristischer Kernloch-Hinweis (kein verifiziertes Gewinde): {}x [{}] - NICHT exportiert",
                                                                drw.heuristic_thread_hints.len(),
                                                                hint_labels.join(", ")
                                                            ))
                                                            .size(10.0)
                                                            .strong(),
                                                        );
                                                    }
                                                });
                                        }

                                        ui.add_space(4.0);

                                        // 4. Interactive Sheet Tools & Auxiliary Views
                                        egui::Frame::NONE
                                            .fill(tk.surface_bg)
                                            .stroke(Stroke::new(1.0_f32, tk.border))
                                            .corner_radius(egui::CornerRadius::same(4))
                                            .inner_margin(egui::Margin::symmetric(6, 5))
                                            .show(ui, |ui| {
                                                ui.label(
                                                    RichText::new("Blatt-Werkzeug & Ansichten")
                                                        .small()
                                                        .strong()
                                                        .color(tk.text_primary),
                                                );
                                                ui.horizontal_wrapped(|ui| {
                                                    for t in [
                                                        DrawingSheetTool::MoveView,
                                                        DrawingSheetTool::PlaceDimension,
                                                        DrawingSheetTool::PlaceDatum,
                                                    ] {
                                                        if ui
                                                            .selectable_label(
                                                                state.sheet_tool == t,
                                                                t.label_de(),
                                                            )
                                                            .clicked()
                                                        {
                                                            state.sheet_tool = t;
                                                            state.dim_first_pt_mm = None;
                                                        }
                                                    }
                                                });
                                                if state.sheet_tool
                                                    == DrawingSheetTool::PlaceDimension
                                                {
                                                    ui.horizontal_wrapped(|ui| {
                                                        egui::ComboBox::from_id_salt("mdim_kind_cb")
                                                            .selected_text(state.dim_kind.label_de())
                                                            .show_ui(ui, |ui| {
                                                                for k in [
                                                                    ManualDimensionKind::Linear,
                                                                    ManualDimensionKind::Diameter,
                                                                    ManualDimensionKind::Radius,
                                                                    ManualDimensionKind::Angle,
                                                                ] {
                                                                    ui.selectable_value(
                                                                        &mut state.dim_kind,
                                                                        k,
                                                                        k.label_de(),
                                                                    );
                                                                }
                                                            });
                                                        ui.label("Tol.:");
                                                        ui.add(
                                                            egui::TextEdit::singleline(
                                                                &mut state.dim_fit,
                                                            )
                                                            .desired_width(54.0),
                                                        );
                                                    });
                                                } else if state.sheet_tool
                                                    == DrawingSheetTool::PlaceDatum
                                                {
                                                    ui.horizontal(|ui| {
                                                        ui.label("Bezug:");
                                                        ui.add(
                                                            egui::TextEdit::singleline(
                                                                &mut state.datum_letter,
                                                            )
                                                            .desired_width(28.0),
                                                        );
                                                    });
                                                }
                                                ui.horizontal_wrapped(|ui| {
                                                    if !state.drawing_cfg.manual_dimensions.is_empty()
                                                        && ui
                                                            .small_button("Letztes Mass entf.")
                                                            .clicked()
                                                    {
                                                        state.drawing_cfg.manual_dimensions.pop();
                                                        cfg_mutated = true;
                                                    }
                                                    if !state.drawing_cfg.datum_tags.is_empty()
                                                        && ui
                                                            .small_button("Letzten Bezug entf.")
                                                            .clicked()
                                                    {
                                                        state.drawing_cfg.datum_tags.pop();
                                                        outcome.pmi_mutated = true;
                                                        cfg_mutated = true;
                                                    }
                                                    if !state.drawing_cfg.view_offsets_mm.is_empty()
                                                        && ui
                                                            .small_button("Ansichten zentrieren")
                                                            .clicked()
                                                    {
                                                        state.drawing_cfg.view_offsets_mm.clear();
                                                        cfg_mutated = true;
                                                    }
                                                });
                                                ui.separator();
                                                ui.horizontal_wrapped(|ui| {
                                                    let next_detail_char = (b'A'
                                                        + (state.drawing_cfg.detail_views.len()
                                                            as u8
                                                            % 26))
                                                        as char;
                                                    if ui
                                                        .small_button(format!(
                                                            "+ Detailansicht {next_detail_char}"
                                                        ))
                                                        .on_hover_text(
                                                            "Vergroesserte kreisfoermige Detailansicht (2:1) hinzufuegen",
                                                        )
                                                        .clicked()
                                                    {
                                                        state.drawing_cfg.detail_views.push(
                                                            DetailViewSpec {
                                                                label: next_detail_char.to_string(),
                                                                source_view: "front".into(),
                                                                center_u_mm: 0.0,
                                                                center_v_mm: 0.0,
                                                                radius_mm: 20.0,
                                                                zoom_scale: 2.0,
                                                            },
                                                        );
                                                        cfg_mutated = true;
                                                        *status_toast = format!(
                                                            "Detailansicht {next_detail_char} (M 2:1) hinzugefuegt"
                                                        );
                                                    }
                                                    if !state.drawing_cfg.detail_views.is_empty()
                                                        && ui.small_button("- Detail").clicked()
                                                    {
                                                        state.drawing_cfg.detail_views.pop();
                                                        cfg_mutated = true;
                                                    }
                                                    let next_aux_char = (b'B'
                                                        + (state.drawing_cfg.auxiliary_views.len()
                                                            as u8
                                                            % 25))
                                                        as char;
                                                    if ui
                                                        .small_button(format!(
                                                            "+ Hilfsansicht {next_aux_char}"
                                                        ))
                                                        .on_hover_text(
                                                            "Schraege HLR-Hilfsansicht entlang 45-Grad-Projektionsrichtung hinzufuegen",
                                                        )
                                                        .clicked()
                                                    {
                                                        state.drawing_cfg.auxiliary_views.push(
                                                            AuxiliaryViewSpec {
                                                                label: next_aux_char.to_string(),
                                                                direction: [1.0, 0.6, 1.0],
                                                            },
                                                        );
                                                        cfg_mutated = true;
                                                        *status_toast = format!(
                                                            "Hilfsansicht {next_aux_char} (HLR) hinzugefuegt"
                                                        );
                                                    }
                                                    if !state.drawing_cfg.auxiliary_views.is_empty()
                                                        && ui
                                                            .small_button("- Hilfsansicht")
                                                            .clicked()
                                                    {
                                                        state.drawing_cfg.auxiliary_views.pop();
                                                        cfg_mutated = true;
                                                    }
                                                    let has_offset = !state
                                                        .drawing_cfg
                                                        .offset_sections
                                                        .is_empty();
                                                    if ui
                                                        .selectable_label(
                                                            has_offset,
                                                            "Stufenschnitt",
                                                        )
                                                        .clicked()
                                                    {
                                                        if has_offset {
                                                            state
                                                                .drawing_cfg
                                                                .offset_sections
                                                                .clear();
                                                        } else {
                                                            state
                                                                .drawing_cfg
                                                                .offset_sections
                                                                .push(OffsetSectionSpec {
                                                                    label: "A".into(),
                                                                    step_offsets_mm: vec![-5.0, 5.0],
                                                                    axis: "Z".into(),
                                                                });
                                                        }
                                                        cfg_mutated = true;
                                                    }
                                                    let has_broken =
                                                        !state.drawing_cfg.broken_views.is_empty();
                                                    if ui
                                                        .selectable_label(
                                                            has_broken,
                                                            "Bruchansicht",
                                                        )
                                                        .clicked()
                                                    {
                                                        if has_broken {
                                                            state.drawing_cfg.broken_views.clear();
                                                        } else {
                                                            let cx = 0.5
                                                                * (mass_props.bbox_min[0]
                                                                    + mass_props.bbox_max[0]);
                                                            let span = (mass_props.bbox_max[0]
                                                                - mass_props.bbox_min[0])
                                                                .max(10.0);
                                                            state.drawing_cfg.broken_views.push(
                                                                BrokenViewSpec {
                                                                    view_name: "front".into(),
                                                                    axis: "X".into(),
                                                                    break_start_mm: cx
                                                                        - 0.15 * span,
                                                                    break_end_mm: cx + 0.15 * span,
                                                                    visual_gap_mm: 6.0,
                                                                },
                                                            );
                                                        }
                                                        cfg_mutated = true;
                                                    }
                                                });
                                                if !state.drawing_cfg.detail_views.is_empty()
                                                    || !state.drawing_cfg.auxiliary_views.is_empty()
                                                {
                                                    ui.label(
                                                        RichText::new(format!(
                                                            "Aktiv: {} Detail | {} Hilfsansicht",
                                                            state.drawing_cfg.detail_views.len(),
                                                            state.drawing_cfg.auxiliary_views.len()
                                                        ))
                                                        .small()
                                                        .color(tk.accent_info),
                                                    );
                                                }
                                                ui.horizontal_wrapped(|ui| {
                                                    ui.label(
                                                        RichText::new("3D-Assoziativ:")
                                                            .small()
                                                            .strong(),
                                                    );
                                                    for (lbl, axis) in [
                                                        ("+BBox X", "X"),
                                                        ("+BBox Y", "Y"),
                                                        ("+BBox Z", "Z"),
                                                    ] {
                                                        if ui.small_button(lbl).clicked() {
                                                            let next_id = state
                                                                .drawing_cfg
                                                                .manual_dimensions
                                                                .iter()
                                                                .map(|d| d.id)
                                                                .max()
                                                                .unwrap_or(0)
                                                                + 1;
                                                            state
                                                                .drawing_cfg
                                                                .manual_dimensions
                                                                .push(ManualDimension {
                                                                    id: next_id,
                                                                    kind: ManualDimensionKind::Linear,
                                                                    x1_mm: 40.0,
                                                                    y1_mm: 60.0,
                                                                    x2_mm: 100.0,
                                                                    y2_mm: 60.0,
                                                                    text_x_mm: 70.0,
                                                                    text_y_mm: 52.0,
                                                                    value_text: "0.0".into(),
                                                                    tolerance_fit: String::new(),
                                                                    tnp_face_key: None,
                                                                    associative: Some(
                                                                        AssociativeDimTarget::BboxSpan {
                                                                            view_name: "front".into(),
                                                                            axis: axis.into(),
                                                                        },
                                                                    ),
                                                                    orphaned: false,
                                                                });
                                                            cfg_mutated = true;
                                                        }
                                                    }
                                                    let orphan_cnt = state
                                                        .drawing_out
                                                        .as_ref()
                                                        .map(|d| &d.config.manual_dimensions)
                                                        .unwrap_or(
                                                            &state.drawing_cfg.manual_dimensions,
                                                        )
                                                        .iter()
                                                        .filter(|d| d.orphaned)
                                                        .count();
                                                    if orphan_cnt > 0 {
                                                        ui.colored_label(
                                                            tk.accent_warning,
                                                            RichText::new(format!(
                                                                "[VERWAIST: {orphan_cnt}]"
                                                            ))
                                                            .small()
                                                            .strong(),
                                                        );
                                                    }
                                                });
                                            });

                                        ui.add_space(4.0);

                                        // 5. Title Block Metadata & ISO 2553 Welds
                                        egui::Frame::NONE
                                            .fill(tk.surface_bg)
                                            .stroke(Stroke::new(1.0_f32, tk.border))
                                            .corner_radius(egui::CornerRadius::same(4))
                                            .inner_margin(egui::Margin::symmetric(6, 5))
                                            .show(ui, |ui| {
                                                ui.label(
                                                    RichText::new("Schriftfeld & Schweissnaht")
                                                        .small()
                                                        .strong()
                                                        .color(tk.text_primary),
                                                );
                                                ui.horizontal(|ui| {
                                                    ui.label(RichText::new("Titel:").small());
                                                    cfg_mutated |= ui
                                                        .add(
                                                            egui::TextEdit::singleline(
                                                                &mut state.drawing_cfg.title,
                                                            )
                                                            .desired_width(150.0),
                                                        )
                                                        .changed();
                                                });
                                                ui.horizontal(|ui| {
                                                    ui.label(RichText::new("Nr.:").small());
                                                    cfg_mutated |= ui
                                                        .add(
                                                            egui::TextEdit::singleline(
                                                                &mut state.drawing_cfg.part_number,
                                                            )
                                                            .desired_width(92.0),
                                                        )
                                                        .changed();
                                                    ui.label(RichText::new("Rev:").small());
                                                    cfg_mutated |= ui
                                                        .add(
                                                            egui::TextEdit::singleline(
                                                                &mut state.drawing_cfg.revision,
                                                            )
                                                            .desired_width(34.0),
                                                        )
                                                        .changed();
                                                });
                                                ui.horizontal(|ui| {
                                                    ui.label(RichText::new("Rauheit:").small());
                                                    cfg_mutated |= ui
                                                        .add(
                                                            egui::TextEdit::singleline(
                                                                &mut state
                                                                    .drawing_cfg
                                                                    .surface_finish,
                                                            )
                                                            .desired_width(50.0),
                                                        )
                                                        .changed();
                                                    ui.label(RichText::new("Tol.:").small());
                                                    cfg_mutated |= ui
                                                        .add(
                                                            egui::TextEdit::singleline(
                                                                &mut state
                                                                    .drawing_cfg
                                                                    .general_tolerance,
                                                            )
                                                            .desired_width(66.0),
                                                        )
                                                        .changed();
                                                });
                                                ui.separator();
                                                ui.horizontal_wrapped(|ui| {
                                                    egui::ComboBox::from_id_salt("drw_weld_kind_v81")
                                                        .selected_text(format!(
                                                            "{:?}",
                                                            state.new_weld_kind
                                                        ))
                                                        .width(74.0)
                                                        .show_ui(ui, |ui| {
                                                            for wk in [
                                                                WeldSymbolKind::Fillet,
                                                                WeldSymbolKind::VGroove,
                                                                WeldSymbolKind::Bevel,
                                                                WeldSymbolKind::UGroove,
                                                                WeldSymbolKind::PlugSlot,
                                                                WeldSymbolKind::Seam,
                                                            ] {
                                                                ui.selectable_value(
                                                                    &mut state.new_weld_kind,
                                                                    wk,
                                                                    format!("{wk:?}"),
                                                                );
                                                            }
                                                        });
                                                    ui.add(
                                                        egui::DragValue::new(
                                                            &mut state.new_weld_size,
                                                        )
                                                        .prefix("a=")
                                                        .suffix(" mm")
                                                        .speed(0.5)
                                                        .range(1.0..=50.0),
                                                    );
                                                    ui.add(
                                                        egui::TextEdit::singleline(
                                                            &mut state.new_weld_process,
                                                        )
                                                        .desired_width(32.0)
                                                        .hint_text("135"),
                                                    );
                                                    ui.checkbox(
                                                        &mut state.new_weld_all_around,
                                                        "Umlauf",
                                                    );
                                                    ui.checkbox(
                                                        &mut state.new_weld_field,
                                                        "Montage",
                                                    );
                                                    if ui.small_button("+ Schweissnaht").clicked() {
                                                        let idx = state
                                                            .drawing_cfg
                                                            .weld_symbols
                                                            .len()
                                                            as f64;
                                                        state.drawing_cfg.weld_symbols.push(
                                                            WeldSymbolCallout {
                                                                kind: state.new_weld_kind,
                                                                size_mm: state.new_weld_size,
                                                                size_prefix: "a".into(),
                                                                length_mm: None,
                                                                all_around: state
                                                                    .new_weld_all_around,
                                                                field_weld: state.new_weld_field,
                                                                other_side: false,
                                                                process_iso4063: state
                                                                    .new_weld_process
                                                                    .clone(),
                                                                arrow_x_mm: 95.0 + idx * 14.0,
                                                                arrow_y_mm: 82.0,
                                                                ref_x_mm: 112.0 + idx * 14.0,
                                                                ref_y_mm: 66.0,
                                                            },
                                                        );
                                                        cfg_mutated = true;
                                                    }
                                                    if !state.drawing_cfg.weld_symbols.is_empty()
                                                        && ui.small_button("- Naht").clicked()
                                                    {
                                                        state.drawing_cfg.weld_symbols.pop();
                                                        cfg_mutated = true;
                                                    }
                                                });
                                            });

                                        // 6. Optional extracted DIN Hole Table
                                        if state.drawing_cfg.show_hole_table {
                                            if let Some(ref drw) = state.drawing_out {
                                                ui.add_space(4.0);
                                                egui::CollapsingHeader::new(
                                                    RichText::new(format!(
                                                        "Bohrungstabelle (DIN) - {} Bohrung(en)",
                                                        drw.hole_table.len()
                                                    ))
                                                    .small()
                                                    .strong()
                                                    .color(tk.text_primary),
                                                )
                                                .default_open(true)
                                                .show(ui, |ui| {
                                                    if drw.hole_table.is_empty() {
                                                        ui.label(
                                                            RichText::new("(Keine zylindrischen Bohrungen im Bauteil erkannt)")
                                                                .small()
                                                                .color(tk.text_muted),
                                                        );
                                                    } else {
                                                        egui::Grid::new("drw_hole_table_grid")
                                                            .striped(true)
                                                            .show(ui, |ui| {
                                                                ui.strong("Pos");
                                                                ui.strong("X");
                                                                ui.strong("Y");
                                                                ui.strong("Ø");
                                                                ui.strong("T");
                                                                ui.strong("Gew.");
                                                                ui.end_row();
                                                                for row in &drw.hole_table {
                                                                    ui.label(&row.tag);
                                                                    ui.label(format!(
                                                                        "{:.1}",
                                                                        row.x_mm
                                                                    ));
                                                                    ui.label(format!(
                                                                        "{:.1}",
                                                                        row.y_mm
                                                                    ));
                                                                    ui.label(format!(
                                                                        "Ø{:.1}",
                                                                        row.diameter_mm
                                                                    ));
                                                                    ui.label(format!(
                                                                        "{:.1}",
                                                                        row.depth_mm
                                                                    ));
                                                                    ui.label(
                                                                        row.thread_label
                                                                            .as_deref()
                                                                            .unwrap_or("-"),
                                                                    );
                                                                    ui.end_row();
                                                                }
                                                            });
                                                    }
                                                });
                                            }
                                        }
                                    });
                            });
                    },
                );
                ui.add_space(split_gap);
            }

            // Post-widget synchronous regeneration BEFORE rendering the live ISO Sheet
            if (manual_regen_requested || (cfg_mutated && state.auto_update_3d))
                && target_solid_ready
            {
                let regen_res = if let Some((asm, Some(asm_out))) = active_asm {
                    regenerate_assembly_drawing_for_state(state, asm, asm_out)
                } else {
                    regenerate_drawing_for_state(
                        state,
                        doc,
                        solid,
                        mesh,
                        mesh_revision,
                        mass_props,
                        mass_grams,
                        tnp_registry,
                    )
                };
                if let Ok(rep) = regen_res {
                    outcome.regenerated = true;
                    if let Some(id) = state.last_live_identity.clone() {
                        live_identity = id;
                    }
                    freshness = Some(rep);
                }
            } else if cfg_mutated {
                live_identity =
                    compute_active_identity(&state.drawing_cfg, state.drawing_out.as_ref());
                freshness = state
                    .drawing_out
                    .as_ref()
                    .map(|drw| evaluate_drawing_freshness(drw, &live_identity));
                state.last_live_identity = Some(live_identity.clone());
                state.last_freshness = freshness.clone();
            }
            let is_valid_now = state.drawing_cfg.is_approved_for_identity(&live_identity);

            // LEFT COLUMN: Centered Viewport-Fitting ISO Vector Drawing Sheet (NEVER tiny or clipped!)
            ui.allocate_ui_with_layout(
                Vec2::new(sheet_col_w, body_h),
                egui::Layout::top_down(egui::Align::LEFT),
                |ui| {
                    egui::Frame::NONE
                        .fill(tk.faint_bg)
                        .stroke(Stroke::new(1.0_f32, tk.border))
                        .corner_radius(egui::CornerRadius::same(4))
                        .inner_margin(egui::Margin::same(4))
                        .show(ui, |ui| {
                            let vp_avail = Vec2::new(
                                (sheet_col_w - 10.0).max(80.0),
                                (body_h - 10.0).max(80.0),
                            );
                            ui.set_min_size(vp_avail);
                            let vp_rect = Rect::from_min_size(ui.cursor().min, vp_avail);
                            state.last_viewport_rect = Some(vp_rect);

                            if let Some(ref mut drw) = state.drawing_out {
                                let (_, sheet_sz) = compute_sheet_fit_size(
                                    vp_avail,
                                    drw.sheet_width_mm,
                                    drw.sheet_height_mm,
                                    state.sheet_zoom,
                                );
                                let draw_w = sheet_sz.x;
                                let draw_h = sheet_sz.y;
                                let fits_without_scroll = draw_w <= vp_avail.x - 2.0
                                    && draw_h <= vp_avail.y - 2.0;

                                let mut render_iso_sheet =
                                    |ui: &mut egui::Ui,
                                     rect: Rect,
                                     resp: egui::Response,
                                     drw: &mut DrawingOutput,
                                     sheet_changed: &mut bool| {
                                        state.last_rendered_sheet_rect = Some(rect);
                                        let painter = ui.painter_at(rect);
                                        let sw = drw.sheet_width_mm;
                                        let sh = drw.sheet_height_mm;

                                        let mm_to_px = |mx: f64, my: f64| -> Pos2 {
                                            Pos2::new(
                                                rect.min.x + (mx / sw) as f32 * rect.width(),
                                                rect.min.y + (my / sh) as f32 * rect.height(),
                                            )
                                        };
                                        let px_to_mm = |p: Pos2| -> [f64; 2] {
                                            [
                                                ((p.x - rect.min.x) / rect.width().max(1.0)) as f64
                                                    * sw,
                                                ((p.y - rect.min.y) / rect.height().max(1.0))
                                                    as f64
                                                    * sh,
                                            ]
                                        };

                                        // Interactive Sheet Handling: drag dimensions, datums, weld symbols, or views at 60+ FPS!
                                        match state.sheet_tool {
                                            DrawingSheetTool::MoveView => {
                                                if resp.drag_started_by(egui::PointerButton::Primary)
                                                {
                                                    if let Some(hp) = resp.interact_pointer_pos() {
                                                        let m = px_to_mm(hp);
                                                        state.drag_target = hit_test_sheet_target(
                                                            m,
                                                            &state.drawing_cfg,
                                                            drw,
                                                        );
                                                        state.dragging_view = match &state
                                                            .drag_target
                                                        {
                                                            Some(SheetDragTarget::View(vname)) => {
                                                                Some(vname.clone())
                                                            }
                                                            _ => None,
                                                        };
                                                    }
                                                }
                                                if resp.dragged_by(egui::PointerButton::Primary) {
                                                    let d = resp.drag_delta();
                                                    let dx_mm =
                                                        (d.x / rect.width().max(1.0)) as f64 * sw;
                                                    let dy_mm =
                                                        (d.y / rect.height().max(1.0)) as f64 * sh;
                                                    match &state.drag_target {
                                                        Some(SheetDragTarget::DimensionText(
                                                            did,
                                                        )) => {
                                                            if let Some(dim) = state
                                                                .drawing_cfg
                                                                .manual_dimensions
                                                                .iter_mut()
                                                                .find(|x| x.id == *did)
                                                            {
                                                                dim.text_x_mm =
                                                                    ((dim.text_x_mm + dx_mm) * 2.0)
                                                                        .round()
                                                                        * 0.5;
                                                                dim.text_y_mm =
                                                                    ((dim.text_y_mm + dy_mm) * 2.0)
                                                                        .round()
                                                                        * 0.5;
                                                            }
                                                        }
                                                        Some(SheetDragTarget::Datum(idx)) => {
                                                            if let Some(dt) = state
                                                                .drawing_cfg
                                                                .datum_tags
                                                                .get_mut(*idx)
                                                            {
                                                                dt.x_mm = ((dt.x_mm + dx_mm) * 2.0)
                                                                    .round()
                                                                    * 0.5;
                                                                dt.y_mm = ((dt.y_mm + dy_mm) * 2.0)
                                                                    .round()
                                                                    * 0.5;
                                                            }
                                                        }
                                                        Some(SheetDragTarget::Weld(idx)) => {
                                                            if let Some(w) = state
                                                                .drawing_cfg
                                                                .weld_symbols
                                                                .get_mut(*idx)
                                                            {
                                                                w.ref_x_mm =
                                                                    ((w.ref_x_mm + dx_mm) * 2.0)
                                                                        .round()
                                                                        * 0.5;
                                                                w.ref_y_mm =
                                                                    ((w.ref_y_mm + dy_mm) * 2.0)
                                                                        .round()
                                                                        * 0.5;
                                                            }
                                                        }
                                                        Some(SheetDragTarget::View(vname)) => {
                                                            let entry = state
                                                                .drawing_cfg
                                                                .view_offsets_mm
                                                                .entry(vname.clone())
                                                                .or_insert([0.0, 0.0]);
                                                            entry[0] += dx_mm;
                                                            entry[1] += dy_mm;
                                                            if let Some(v) = drw
                                                                .views
                                                                .iter_mut()
                                                                .find(|v| v.name == *vname)
                                                            {
                                                                v.center_mm[0] += dx_mm;
                                                                v.center_mm[1] += dy_mm;
                                                            }
                                                        }
                                                        None => {}
                                                    }
                                                }
                                                if resp.drag_stopped_by(egui::PointerButton::Primary)
                                                {
                                                    if let Some(prev_tgt) = state.drag_target.take()
                                                    {
                                                        if matches!(
                                                            prev_tgt,
                                                            SheetDragTarget::Datum(_)
                                                        ) {
                                                            outcome.pmi_mutated = true;
                                                        }
                                                        state.dragging_view = None;
                                                        *sheet_changed = true;
                                                    }
                                                }
                                            }
                                            DrawingSheetTool::PlaceDimension => {
                                                let snapped_hover = resp
                                                    .hover_pos()
                                                    .and_then(|hp| {
                                                        snap_sheet_to_hlr_or_centerline(
                                                            px_to_mm(hp),
                                                            drw,
                                                            5.0,
                                                        )
                                                    });
                                                if let Some(sp) = snapped_hover {
                                                    painter.circle_stroke(
                                                        mm_to_px(sp[0], sp[1]),
                                                        5.0_f32,
                                                        Stroke::new(1.5_f32, CAD_BLUE),
                                                    );
                                                }
                                                if resp.clicked_by(egui::PointerButton::Primary) {
                                                    if let Some(hp) = resp.interact_pointer_pos() {
                                                        let raw_m = px_to_mm(hp);
                                                        let m = snap_sheet_to_hlr_or_centerline(
                                                            raw_m, drw, 5.0,
                                                        )
                                                        .unwrap_or(raw_m);
                                                        if let Some(p1) =
                                                            state.dim_first_pt_mm.take()
                                                        {
                                                            let next_id = state
                                                                .drawing_cfg
                                                                .manual_dimensions
                                                                .iter()
                                                                .map(|d| d.id)
                                                                .max()
                                                                .unwrap_or(0)
                                                                + 1;
                                                            let (value_text, toast_val) =
                                                                if state.dim_kind
                                                                    == ManualDimensionKind::Angle
                                                                {
                                                                    let ang_deg =
                                                                        compute_manual_angle_deg(
                                                                            p1, m, drw,
                                                                        );
                                                                    let vt =
                                                                        format!("{ang_deg:.1}°");
                                                                    (vt.clone(), vt)
                                                                } else {
                                                                    let sheet_dist = (m[0] - p1[0])
                                                                        .hypot(m[1] - p1[1]);
                                                                    let view_scale =
                                                                        resolve_dimension_view_scale(
                                                                            p1,
                                                                            m,
                                                                            &state.drawing_cfg,
                                                                            drw,
                                                                        );
                                                                    let model_mm =
                                                                        sheet_dist / view_scale;
                                                                    (
                                                                        format!("{model_mm:.1}"),
                                                                        format!("{model_mm:.1} mm"),
                                                                    )
                                                                };
                                                            let fit_for_dim = if state.dim_kind
                                                                == ManualDimensionKind::Angle
                                                            {
                                                                String::new()
                                                            } else {
                                                                state.dim_fit.clone()
                                                            };
                                                            state
                                                                .drawing_cfg
                                                                .manual_dimensions
                                                                .push(ManualDimension {
                                                                    id: next_id,
                                                                    kind: state.dim_kind,
                                                                    x1_mm: p1[0],
                                                                    y1_mm: p1[1],
                                                                    x2_mm: m[0],
                                                                    y2_mm: m[1],
                                                                    text_x_mm: 0.5 * (p1[0] + m[0]),
                                                                    text_y_mm: 0.5 * (p1[1] + m[1])
                                                                        - 3.5,
                                                                    value_text,
                                                                    tolerance_fit: fit_for_dim,
                                                                    tnp_face_key: None,
                                                                    associative: None,
                                                                    orphaned: false,
                                                                });
                                                            *sheet_changed = true;
                                                            *status_toast = format!(
                                                                "Verifiziertes Mass #{next_id} ({toast_val}) platziert"
                                                            );
                                                        } else {
                                                            state.dim_first_pt_mm = Some(m);
                                                        }
                                                    }
                                                }
                                            }
                                            DrawingSheetTool::PlaceDatum => {
                                                if resp.clicked_by(egui::PointerButton::Primary) {
                                                    if let Some(hp) = resp.interact_pointer_pos() {
                                                        let m = px_to_mm(hp);
                                                        let letter =
                                                            state.datum_letter.trim().to_uppercase();
                                                        if !letter.is_empty() {
                                                            state.drawing_cfg.datum_tags.push(
                                                                DatumTag {
                                                                    letter,
                                                                    x_mm: m[0],
                                                                    y_mm: m[1],
                                                                    ..Default::default()
                                                                },
                                                            );
                                                            outcome.pmi_mutated = true;
                                                            *sheet_changed = true;
                                                        }
                                                    }
                                                }
                                            }
                                        }

                                        // Render Physical White ISO Paper Sheet + ISO Border (ALWAYS white paper + dark technical ink!)
                                        let layout_bounds =
                                            hainbuch_core::drawing::compute_drawing_layout_bounds(
                                                drw,
                                            );
                                        let (left_stack_top_y, right_stack_top_y) =
                                            sheet_stack_bounds(&layout_bounds);
                                        let px_per_mm = ((rect.width() / sw as f32)
                                            .min(rect.height() / sh as f32))
                                        .max(0.5);
                                        let sheet_font =
                                            |mm_h: f32, min_px: f32, max_px: f32| -> FontId {
                                                FontId::proportional(
                                                    (mm_h * px_per_mm).clamp(min_px, max_px),
                                                )
                                            };
                                        let sheet_rect_to_px =
                                            |sr: hainbuch_core::drawing::SheetRect| -> Rect {
                                                Rect::from_min_max(
                                                    mm_to_px(sr.x_min, sr.y_min),
                                                    mm_to_px(sr.x_max, sr.y_max),
                                                )
                                            };

                                        painter.rect_filled(rect, 2.0_f32, Color32::WHITE);
                                        painter.rect_stroke(
                                            rect,
                                            2.0_f32,
                                            Stroke::new(1.4_f32, Color32::from_rgb(30, 35, 45)),
                                            egui::StrokeKind::Inside,
                                        );
                                        let inner = sheet_rect_to_px(layout_bounds.border);
                                        painter.rect_stroke(
                                            inner,
                                            0.0_f32,
                                            Stroke::new(1.1_f32, Color32::from_rgb(20, 24, 32)),
                                            egui::StrokeKind::Inside,
                                        );

                                        // Views + Section Hatch Contours + Cutting-Plane Line A-A
                                        for v in &drw.views {
                                            let cx = 0.5 * (v.hlr.min_x + v.hlr.max_x);
                                            let cy = 0.5 * (v.hlr.min_y + v.hlr.max_y);
                                            let map_pt = |x: f32, y: f32| -> Pos2 {
                                                let sx = v.center_mm[0] + (x as f64 - cx) * v.scale;
                                                let sy = v.center_mm[1] - (y as f64 - cy) * v.scale;
                                                mm_to_px(sx, sy)
                                            };

                                            if state.dragging_view.as_deref()
                                                == Some(v.name.as_str())
                                            {
                                                let p_lo =
                                                    map_pt(v.hlr.min_x as f32, v.hlr.max_y as f32);
                                                let p_hi =
                                                    map_pt(v.hlr.max_x as f32, v.hlr.min_y as f32);
                                                let vrect =
                                                    Rect::from_two_pos(p_lo, p_hi).expand(6.0);
                                                painter.rect_stroke(
                                                    vrect,
                                                    2.0_f32,
                                                    Stroke::new(1.2_f32, CAD_BLUE),
                                                    egui::StrokeKind::Inside,
                                                );
                                            }

                                            if v.name == "section"
                                                && !drw.section_contours.is_empty()
                                            {
                                                let mut min_sx = f32::MAX;
                                                let mut max_sx = f32::MIN;
                                                let mut min_sy = f32::MAX;
                                                let mut max_sy = f32::MIN;
                                                let sec_stroke = Stroke::new(
                                                    1.5_f32,
                                                    Color32::from_rgb(165, 22, 30),
                                                );
                                                for seg in &drw.section_contours {
                                                    let a = map_pt(seg[0], seg[1]);
                                                    let b = map_pt(seg[2], seg[3]);
                                                    min_sx = min_sx.min(a.x).min(b.x);
                                                    max_sx = max_sx.max(a.x).max(b.x);
                                                    min_sy = min_sy.min(a.y).min(b.y);
                                                    max_sy = max_sy.max(a.y).max(b.y);
                                                    painter.line_segment([a, b], sec_stroke);
                                                }
                                                if max_sx > min_sx + 4.0 && max_sy > min_sy + 4.0 {
                                                    let hatch_stroke = Stroke::new(
                                                        0.65_f32,
                                                        Color32::from_rgba_unmultiplied(
                                                            150, 42, 48, 130,
                                                        ),
                                                    );
                                                    let h_step = 7.0_f32;
                                                    let span_x = max_sx - min_sx;
                                                    let span_y = max_sy - min_sy;
                                                    let mut d = -span_y;
                                                    while d < span_x {
                                                        let mut x0 = min_sx + d;
                                                        let mut y0 = min_sy;
                                                        let mut x1 = min_sx + d + span_y;
                                                        let mut y1 = max_sy;
                                                        if x0 < min_sx {
                                                            y0 += min_sx - x0;
                                                            x0 = min_sx;
                                                        }
                                                        if x1 > max_sx {
                                                            y1 -= x1 - max_sx;
                                                            x1 = max_sx;
                                                        }
                                                        if x1 > x0 && y1 > y0 {
                                                            painter.line_segment(
                                                                [
                                                                    Pos2::new(x0, y0),
                                                                    Pos2::new(x1, y1),
                                                                ],
                                                                hatch_stroke,
                                                            );
                                                        }
                                                        d += h_step;
                                                    }
                                                }
                                            }

                                            if drw.config.show_hidden_lines {
                                                let hidden_stroke = Stroke::new(
                                                    0.8_f32,
                                                    Color32::from_rgb(130, 145, 165),
                                                );
                                                for seg in &v.hlr.hidden {
                                                    painter.line_segment(
                                                        [
                                                            map_pt(seg[0], seg[1]),
                                                            map_pt(seg[2], seg[3]),
                                                        ],
                                                        hidden_stroke,
                                                    );
                                                }
                                            }
                                            let vis_stroke = Stroke::new(
                                                1.3_f32,
                                                Color32::from_rgb(15, 20, 30),
                                            );
                                            for seg in &v.hlr.visible {
                                                painter.line_segment(
                                                    [
                                                        map_pt(seg[0], seg[1]),
                                                        map_pt(seg[2], seg[3]),
                                                    ],
                                                    vis_stroke,
                                                );
                                            }

                                            // DIN ISO 6410-1 thin 270-deg (3/4) thread arcs + crisp grouped/individual thread callouts
                                            let callout_painter = painter.with_clip_rect(inner);
                                            let thread_arc_stroke = Stroke::new(
                                                0.85_f32,
                                                Color32::from_rgb(17, 24, 39),
                                            );
                                            let thread_leader_stroke =
                                                Stroke::new(0.9_f32, CAD_BLUE);
                                            let thread_font = sheet_font(2.5, 7.0, 8.8);
                                            for ts in projected_sheet_threads_for_view(
                                                v,
                                                &drw.detected_threads,
                                                &drw.config.broken_views,
                                                &layout_bounds,
                                                left_stack_top_y,
                                                right_stack_top_y,
                                            ) {
                                                // 270-degree thin arc clockwise in sheet Y-down (leaves top-right quadrant open per DIN ISO 6410-1)
                                                const ARC_STEPS: usize = 24;
                                                let mut prev_p: Option<Pos2> = None;
                                                for step in 0..=ARC_STEPS {
                                                    let ang = (step as f64 / ARC_STEPS as f64)
                                                        * (1.5 * std::f64::consts::PI);
                                                    let px = ts.cx_mm + ts.r_arc_mm * ang.cos();
                                                    let py = ts.cy_mm + ts.r_arc_mm * ang.sin();
                                                    let cur = mm_to_px(px, py);
                                                    if let Some(p0) = prev_p {
                                                        callout_painter
                                                            .line_segment([p0, cur], thread_arc_stroke);
                                                    }
                                                    prev_p = Some(cur);
                                                }
                                                if let Some(ref callout) = ts.callout {
                                                    let p_anchor =
                                                        mm_to_px(ts.anchor_x_mm, ts.anchor_y_mm);
                                                    let p_elbow =
                                                        mm_to_px(ts.leader_x_mm, ts.leader_y_mm);
                                                    let p_end = mm_to_px(
                                                        ts.leader_bar_end_x_mm,
                                                        ts.leader_y_mm,
                                                    );
                                                    callout_painter.line_segment(
                                                        [p_anchor, p_elbow],
                                                        thread_leader_stroke,
                                                    );
                                                    callout_painter.line_segment(
                                                        [p_elbow, p_end],
                                                        thread_leader_stroke,
                                                    );
                                                    let max_lbl_w =
                                                        (inner.right() - p_elbow.x - 4.0).max(24.0);
                                                    let fit_lbl = fit_sheet_text_px(
                                                        &callout_painter,
                                                        callout,
                                                        &thread_font,
                                                        CAD_BLUE,
                                                        max_lbl_w,
                                                    );
                                                    callout_painter.text(
                                                        Pos2::new(p_elbow.x + 2.0, p_elbow.y - 1.5),
                                                        egui::Align2::LEFT_BOTTOM,
                                                        fit_lbl,
                                                        thread_font.clone(),
                                                        CAD_BLUE,
                                                    );
                                                }
                                            }

                                            // Crisp grouped callout for smooth unthreaded bolt circles (`6× Ø10.5 (TK Ø88)`)
                                            let smooth_col = Color32::from_rgb(51, 65, 85);
                                            let smooth_stroke = Stroke::new(0.85_f32, smooth_col);
                                            for bc in projected_sheet_smooth_bolt_circles_for_view(
                                                v,
                                                &drw.hole_table,
                                                &drw.config.broken_views,
                                                &layout_bounds,
                                                left_stack_top_y,
                                                right_stack_top_y,
                                            ) {
                                                let p_anchor =
                                                    mm_to_px(bc.anchor_x_mm, bc.anchor_y_mm);
                                                let p_elbow =
                                                    mm_to_px(bc.leader_x_mm, bc.leader_y_mm);
                                                let p_end = mm_to_px(
                                                    bc.leader_bar_end_x_mm,
                                                    bc.leader_y_mm,
                                                );
                                                callout_painter.line_segment(
                                                    [p_anchor, p_elbow],
                                                    smooth_stroke,
                                                );
                                                callout_painter.line_segment(
                                                    [p_elbow, p_end],
                                                    smooth_stroke,
                                                );
                                                let max_lbl_w =
                                                    (inner.right() - p_elbow.x - 4.0).max(24.0);
                                                let fit_lbl = fit_sheet_text_px(
                                                    &callout_painter,
                                                    &bc.callout,
                                                    &thread_font,
                                                    smooth_col,
                                                    max_lbl_w,
                                                );
                                                callout_painter.text(
                                                    Pos2::new(p_elbow.x + 2.0, p_elbow.y - 1.5),
                                                    egui::Align2::LEFT_BOTTOM,
                                                    fit_lbl,
                                                    thread_font.clone(),
                                                    smooth_col,
                                                );
                                            }

                                            if v.name == "front" && drw.config.include_section_view
                                            {
                                                let top_p = map_pt(
                                                    cx as f32,
                                                    (v.hlr.max_y + 8.0) as f32,
                                                );
                                                let bot_p = map_pt(
                                                    cx as f32,
                                                    (v.hlr.min_y - 8.0) as f32,
                                                );
                                                let cut_col = Color32::from_rgb(185, 22, 28);
                                                painter.line_segment(
                                                    [top_p, bot_p],
                                                    Stroke::new(1.1_f32, cut_col),
                                                );
                                                draw_arrow_head(
                                                    &painter,
                                                    top_p + Vec2::new(10.0, 0.0),
                                                    top_p,
                                                    cut_col,
                                                );
                                                draw_arrow_head(
                                                    &painter,
                                                    bot_p + Vec2::new(10.0, 0.0),
                                                    bot_p,
                                                    cut_col,
                                                );
                                                painter.text(
                                                    top_p + Vec2::new(14.0, -2.0),
                                                    egui::Align2::LEFT_CENTER,
                                                    "A",
                                                    FontId::proportional(9.5),
                                                    cut_col,
                                                );
                                                painter.text(
                                                    bot_p + Vec2::new(14.0, 2.0),
                                                    egui::Align2::LEFT_CENTER,
                                                    "A",
                                                    FontId::proportional(9.5),
                                                    cut_col,
                                                );
                                            }

                                            // Place view title ABOVE the view (matching ISO SVG/PDF layout in `view_occupied_rect`)
                                            // so labels NEVER collide with the bottom GD&T table or Title Block!
                                            let view_h_mm =
                                                (v.hlr.max_y - v.hlr.min_y).max(0.0) * v.scale;
                                            let lbl_y_mm = (v.center_mm[1] - view_h_mm * 0.5 - 3.5)
                                                .max(layout_bounds.border.y_min + 3.0);
                                            let lbl_pos = mm_to_px(v.center_mm[0], lbl_y_mm);
                                            let clean_v_lbl =
                                                v.label.replace(['\u{2013}', '\u{2014}'], "-");
                                            painter.text(
                                                lbl_pos,
                                                egui::Align2::CENTER_CENTER,
                                                &clean_v_lbl,
                                                sheet_font(3.0, 7.5, 10.0),
                                                Color32::from_rgb(60, 68, 80),
                                            );
                                        }

                                        // Render magnified Detail Views (`EINZELHEIT A`) on the interactive canvas
                                        for dv in resolve_sheet_detail_circles(
                                            &state.drawing_cfg,
                                            drw,
                                        ) {
                                            let det_c = mm_to_px(dv.det_cx, dv.det_cy);
                                            let det_r_px =
                                                (dv.det_r / sw * rect.width() as f64) as f32;
                                            let src_c = mm_to_px(dv.src_cx, dv.src_cy);
                                            let src_r_px =
                                                (dv.src_r / sw * rect.width() as f64) as f32;
                                            painter.circle_stroke(
                                                src_c,
                                                src_r_px,
                                                Stroke::new(1.0_f32, CAD_BLUE),
                                            );
                                            painter.circle_stroke(
                                                det_c,
                                                det_r_px,
                                                Stroke::new(1.2_f32, CAD_NAVY),
                                            );
                                            for seg in &dv.visible_segs {
                                                painter.line_segment(
                                                    [
                                                        mm_to_px(seg[0], seg[1]),
                                                        mm_to_px(seg[2], seg[3]),
                                                    ],
                                                    Stroke::new(
                                                        1.35_f32,
                                                        Color32::from_rgb(20, 24, 32),
                                                    ),
                                                );
                                            }
                                            painter.text(
                                                mm_to_px(
                                                    dv.det_cx,
                                                    dv.det_cy - dv.det_r - 4.0,
                                                ),
                                                egui::Align2::CENTER_BOTTOM,
                                                format!(
                                                    "EINZELHEIT {} (M {:.1}:1)",
                                                    dv.label, dv.eff_scale
                                                ),
                                                FontId::proportional(9.5),
                                                CAD_BLUE,
                                            );
                                        }

                                        // Render reference auto-dimensions strictly inside each view's safe non-overlapping zone
                                        // (NEVER colliding with GD&T table, BOM table, or Title Block!)
                                        let mut per_view_dim_idx: std::collections::BTreeMap<
                                            &str,
                                            usize,
                                        > = std::collections::BTreeMap::new();
                                        let dim_font = sheet_font(2.6, 7.0, 8.8);
                                        for ad in &drw.dimensions {
                                            if let Some(v) =
                                                drw.views.iter().find(|v| v.name == ad.view_name)
                                            {
                                                let row_i = {
                                                    let e = per_view_dim_idx
                                                        .entry(v.name.as_str())
                                                        .or_insert(0);
                                                    let cur = *e;
                                                    *e += 1;
                                                    cur
                                                };
                                                let view_w_mm =
                                                    (v.hlr.max_x - v.hlr.min_x).max(0.0) * v.scale;
                                                let view_h_mm =
                                                    (v.hlr.max_y - v.hlr.min_y).max(0.0) * v.scale;
                                                let safe_bottom_mm =
                                                    if v.center_mm[0] < layout_bounds.title_block.x_min {
                                                        left_stack_top_y - 3.0
                                                    } else {
                                                        right_stack_top_y - 3.0
                                                    };
                                                let ref_txt = if ad.is_reference {
                                                    format!(
                                                        "{} = {:.1} mm (REF)",
                                                        ad.label, ad.value_mm
                                                    )
                                                } else {
                                                    format!("{} = {:.1} mm", ad.label, ad.value_mm)
                                                };
                                                let y_cand = v.center_mm[1]
                                                    + view_h_mm * 0.5
                                                    + 4.0
                                                    + (row_i as f64) * 4.2;
                                                if y_cand <= safe_bottom_mm {
                                                    painter.text(
                                                        mm_to_px(v.center_mm[0], y_cand),
                                                        egui::Align2::CENTER_CENTER,
                                                        ref_txt,
                                                        dim_font.clone(),
                                                        CAD_MUTED,
                                                    );
                                                } else {
                                                    // Place neatly beside the view's right edge so bottom GD&T/Title Block stays 100% clear
                                                    let rx = (v.center_mm[0]
                                                        + view_w_mm * 0.5
                                                        + 3.0)
                                                        .min(layout_bounds.border.x_max - 26.0);
                                                    let ry = (v.center_mm[1]
                                                        - view_h_mm * 0.25
                                                        + (row_i as f64) * 4.2)
                                                        .min(safe_bottom_mm);
                                                    painter.text(
                                                        mm_to_px(rx, ry),
                                                        egui::Align2::LEFT_CENTER,
                                                        ref_txt,
                                                        dim_font.clone(),
                                                        CAD_MUTED,
                                                    );
                                                }
                                            }
                                        }

                                        // Render ISO 128 Automatic Centerlines & Bolt-Circle Pitch Circles
                                        let cl_stroke =
                                            Stroke::new(0.8_f32, Color32::from_rgb(175, 40, 48));
                                        for cl in &drw.centerlines {
                                            let c = mm_to_px(cl.cx_mm, cl.cy_mm);
                                            let arm = ((cl.radius_sheet_mm + 2.0) / sw
                                                * rect.width() as f64)
                                                as f32;
                                            let arm = arm.clamp(4.0, 24.0);
                                            painter.line_segment(
                                                [c - Vec2::new(arm, 0.0), c + Vec2::new(arm, 0.0)],
                                                cl_stroke,
                                            );
                                            painter.line_segment(
                                                [c - Vec2::new(0.0, arm), c + Vec2::new(0.0, arm)],
                                                cl_stroke,
                                            );
                                        }
                                        for pc in &drw.pitch_circles {
                                            let c = mm_to_px(pc.cx_mm, pc.cy_mm);
                                            let rad_px = (pc.pcd_radius_sheet_mm / sw
                                                * rect.width() as f64)
                                                as f32;
                                            if rad_px > 4.0 {
                                                painter.circle_stroke(c, rad_px, cl_stroke);
                                                painter.text(
                                                    c + Vec2::new(
                                                        rad_px * 0.72,
                                                        -rad_px * 0.72,
                                                    ),
                                                    egui::Align2::LEFT_BOTTOM,
                                                    format!(
                                                        "LK D{:.1} ({}x)",
                                                        pc.pcd_diameter_3d_mm, pc.hole_count
                                                    ),
                                                    FontId::proportional(8.5),
                                                    Color32::from_rgb(175, 40, 48),
                                                );
                                            }
                                        }

                                        // Render ISO 2553 Weld Symbols on the 2D sheet (draggable!)
                                        for w in &state.drawing_cfg.weld_symbols {
                                            let pa = mm_to_px(w.arrow_x_mm, w.arrow_y_mm);
                                            let pr = mm_to_px(w.ref_x_mm, w.ref_y_mm);
                                            let pe = Pos2::new(pr.x + 42.0, pr.y);
                                            let ws = Stroke::new(1.2_f32, CAD_NAVY);
                                            painter.line_segment([pa, pr], ws);
                                            painter.line_segment([pr, pe], ws);
                                            draw_arrow_head(&painter, pr, pa, CAD_NAVY);
                                            if w.all_around {
                                                painter.circle_stroke(pr, 3.5_f32, ws);
                                            }
                                            if w.field_weld {
                                                painter.line_segment(
                                                    [pr, Pos2::new(pr.x, pr.y - 10.0)],
                                                    ws,
                                                );
                                                painter.add(egui::Shape::convex_polygon(
                                                    vec![
                                                        Pos2::new(pr.x, pr.y - 10.0),
                                                        Pos2::new(pr.x + 8.0, pr.y - 7.5),
                                                        Pos2::new(pr.x, pr.y - 5.0),
                                                    ],
                                                    CAD_NAVY,
                                                    Stroke::NONE,
                                                ));
                                            }
                                            let lbl = if w.process_iso4063.trim().is_empty() {
                                                format!("{}{:.1}", w.size_prefix, w.size_mm)
                                            } else {
                                                format!(
                                                    "{}{:.1} [{}]",
                                                    w.size_prefix,
                                                    w.size_mm,
                                                    w.process_iso4063.trim()
                                                )
                                            };
                                            painter.text(
                                                Pos2::new(pr.x + 6.0, pr.y - 2.0),
                                                egui::Align2::LEFT_BOTTOM,
                                                lbl,
                                                FontId::proportional(9.5),
                                                CAD_NAVY,
                                            );
                                        }

                                        // Render user-placed verified manual dimensions
                                        for m in &state.drawing_cfg.manual_dimensions {
                                            let p1 = mm_to_px(m.x1_mm, m.y1_mm);
                                            let p2 = mm_to_px(m.x2_mm, m.y2_mm);
                                            let seg = p2 - p1;
                                            let seg_len = seg.length();
                                            if seg_len > 2.0 {
                                                let dir = seg / seg_len;
                                                let normal = Vec2::new(-dir.y, dir.x);
                                                let ext_off = normal * 10.0;
                                                let ext_tip = normal * 14.0;
                                                let d1 = p1 + ext_off;
                                                let d2 = p2 + ext_off;
                                                let ext_stroke = Stroke::new(
                                                    0.85_f32,
                                                    Color32::from_rgb(75, 88, 108),
                                                );
                                                painter.line_segment(
                                                    [p1 + normal * 2.0, p1 + ext_tip],
                                                    ext_stroke,
                                                );
                                                painter.line_segment(
                                                    [p2 + normal * 2.0, p2 + ext_tip],
                                                    ext_stroke,
                                                );
                                                painter.line_segment(
                                                    [d1, d2],
                                                    Stroke::new(1.25_f32, CAD_NAVY),
                                                );
                                                draw_arrow_head(&painter, d2, d1, CAD_NAVY);
                                                draw_arrow_head(&painter, d1, d2, CAD_NAVY);
                                            } else {
                                                painter.circle_filled(p1, 2.5, CAD_NAVY);
                                            }
                                            let prefix = match m.kind {
                                                ManualDimensionKind::Angle => "W=",
                                                _ => m.kind.prefix(),
                                            };
                                            let lbl = if m.tolerance_fit.trim().is_empty() {
                                                format!("{prefix}{}", m.value_text)
                                            } else {
                                                format!(
                                                    "{prefix}{} {}",
                                                    m.value_text,
                                                    m.tolerance_fit.trim()
                                                )
                                            };
                                            let tpos = mm_to_px(m.text_x_mm, m.text_y_mm);
                                            let g = painter.layout_no_wrap(
                                                lbl,
                                                FontId::proportional(10.5),
                                                CAD_NAVY,
                                            );
                                            let trect = Rect::from_center_size(
                                                tpos,
                                                g.size() + Vec2::new(6.0, 2.0),
                                            );
                                            painter.rect_filled(
                                                trect,
                                                2.0_f32,
                                                Color32::from_rgba_unmultiplied(255, 255, 255, 232),
                                            );
                                            painter.galley(
                                                trect.min + Vec2::new(3.0, 1.0),
                                                g,
                                                CAD_NAVY,
                                            );
                                        }

                                        if let (Some(p1), Some(hp)) =
                                            (state.dim_first_pt_mm, resp.hover_pos())
                                        {
                                            painter.line_segment(
                                                [mm_to_px(p1[0], p1[1]), hp],
                                                Stroke::new(1.2_f32, CAD_BLUE),
                                            );
                                        }

                                        // Render ISO Datum Tags
                                        for d in &state.drawing_cfg.datum_tags {
                                            let base = mm_to_px(d.x_mm, d.y_mm);
                                            let box_c = Pos2::new(base.x, base.y - 18.0);
                                            painter.add(egui::Shape::convex_polygon(
                                                vec![
                                                    base,
                                                    Pos2::new(base.x - 5.0, base.y - 6.0),
                                                    Pos2::new(base.x + 5.0, base.y - 6.0),
                                                ],
                                                CAD_NAVY,
                                                Stroke::NONE,
                                            ));
                                            painter.line_segment(
                                                [
                                                    Pos2::new(base.x, base.y - 6.0),
                                                    Pos2::new(box_c.x, box_c.y + 8.0),
                                                ],
                                                Stroke::new(1.2_f32, CAD_NAVY),
                                            );
                                            let r = Rect::from_center_size(box_c, Vec2::splat(16.0));
                                            painter.rect_filled(r, 0.0_f32, Color32::WHITE);
                                            painter.rect_stroke(
                                                r,
                                                0.0_f32,
                                                Stroke::new(1.2_f32, CAD_NAVY),
                                                egui::StrokeKind::Inside,
                                            );
                                            painter.text(
                                                box_c,
                                                egui::Align2::CENTER_CENTER,
                                                &d.letter,
                                                FontId::proportional(10.5),
                                                CAD_NAVY,
                                            );
                                        }

                                        // Render GD&T ISO Feature-Control Table strictly inside `layout_bounds.gdt_table`
                                        // (guaranteed >= 3 mm left of Title Block and strictly below views -> ZERO overlap!)
                                        if let Some(gdt_sr) = layout_bounds.gdt_table {
                                            if !state.drawing_cfg.gdt_callouts.is_empty() {
                                                let gdt_rect = sheet_rect_to_px(gdt_sr);
                                                let gdt_painter = painter.with_clip_rect(gdt_rect);
                                                let stroke = Stroke::new(1.0_f32, CAD_NAVY);
                                                gdt_painter.rect_filled(
                                                    gdt_rect,
                                                    0.0_f32,
                                                    Color32::WHITE,
                                                );
                                                gdt_painter.rect_stroke(
                                                    gdt_rect,
                                                    0.0_f32,
                                                    stroke,
                                                    egui::StrokeKind::Inside,
                                                );

                                                let n_rows = state.drawing_cfg.gdt_callouts.len();
                                                let hdr_h_mm = 4.4_f64.min(gdt_sr.height() * 0.35);
                                                let hdr_y_px =
                                                    mm_to_px(gdt_sr.x_min, gdt_sr.y_min + hdr_h_mm)
                                                        .y;
                                                gdt_painter.line_segment(
                                                    [
                                                        Pos2::new(gdt_rect.left(), hdr_y_px),
                                                        Pos2::new(gdt_rect.right(), hdr_y_px),
                                                    ],
                                                    stroke,
                                                );
                                                let hdr_font = sheet_font(2.5, 6.8, 8.5);
                                                let hdr_txt = fit_sheet_text_px(
                                                    &gdt_painter,
                                                    "GD&T (ISO GPS) | TOL | BEZUG | HINWEIS",
                                                    &hdr_font,
                                                    HAINBUCH_RED,
                                                    gdt_rect.width() - 6.0,
                                                );
                                                gdt_painter.text(
                                                    Pos2::new(
                                                        gdt_rect.left() + 3.0,
                                                        0.5 * (gdt_rect.top() + hdr_y_px),
                                                    ),
                                                    egui::Align2::LEFT_CENTER,
                                                    hdr_txt,
                                                    hdr_font,
                                                    HAINBUCH_RED,
                                                );

                                                let body_h_px =
                                                    (gdt_rect.bottom() - hdr_y_px).max(1.0);
                                                let row_h_px = body_h_px / (n_rows as f32).max(1.0);
                                                let col_sym_x =
                                                    gdt_rect.left() + gdt_rect.width() * 0.19;
                                                let col_tol_x =
                                                    gdt_rect.left() + gdt_rect.width() * 0.40;
                                                let col_dat_x =
                                                    gdt_rect.left() + gdt_rect.width() * 0.52;
                                                for cx in [col_sym_x, col_tol_x, col_dat_x] {
                                                    gdt_painter.line_segment(
                                                        [
                                                            Pos2::new(cx, hdr_y_px),
                                                            Pos2::new(cx, gdt_rect.bottom()),
                                                        ],
                                                        Stroke::new(0.75_f32, CAD_NAVY),
                                                    );
                                                }
                                                let cell_font = sheet_font(2.5, 6.8, 8.5);
                                                for (gi, gdt) in
                                                    state.drawing_cfg.gdt_callouts.iter().enumerate()
                                                {
                                                    let ry0 = hdr_y_px + (gi as f32) * row_h_px;
                                                    let ry1 = ry0 + row_h_px;
                                                    let cy = 0.5 * (ry0 + ry1);
                                                    if gi > 0 {
                                                        gdt_painter.line_segment(
                                                            [
                                                                Pos2::new(gdt_rect.left(), ry0),
                                                                Pos2::new(gdt_rect.right(), ry0),
                                                            ],
                                                            Stroke::new(0.65_f32, CAD_NAVY),
                                                        );
                                                    }
                                                    gdt_painter.text(
                                                        Pos2::new(
                                                            0.5 * (gdt_rect.left() + col_sym_x),
                                                            cy,
                                                        ),
                                                        egui::Align2::CENTER_CENTER,
                                                        gdt.symbol.ascii_code(),
                                                        cell_font.clone(),
                                                        CAD_NAVY,
                                                    );
                                                    gdt_painter.text(
                                                        Pos2::new(
                                                            0.5 * (col_sym_x + col_tol_x),
                                                            cy,
                                                        ),
                                                        egui::Align2::CENTER_CENTER,
                                                        format!("{:.3}", gdt.tolerance_mm),
                                                        cell_font.clone(),
                                                        CAD_NAVY,
                                                    );
                                                    let d_txt = if gdt.datum.trim().is_empty() {
                                                        "-"
                                                    } else {
                                                        gdt.datum.trim()
                                                    };
                                                    gdt_painter.text(
                                                        Pos2::new(
                                                            0.5 * (col_tol_x + col_dat_x),
                                                            cy,
                                                        ),
                                                        egui::Align2::CENTER_CENTER,
                                                        d_txt,
                                                        cell_font.clone(),
                                                        CAD_NAVY,
                                                    );
                                                    if !gdt.note.trim().is_empty() {
                                                        let note_w =
                                                            (gdt_rect.right() - col_dat_x - 5.0)
                                                                .max(12.0);
                                                        let note_fit = fit_sheet_text_px(
                                                            &gdt_painter,
                                                            gdt.note.trim(),
                                                            &cell_font,
                                                            CAD_MUTED,
                                                            note_w,
                                                        );
                                                        gdt_painter.text(
                                                            Pos2::new(col_dat_x + 3.0, cy),
                                                            egui::Align2::LEFT_CENTER,
                                                            note_fit,
                                                            cell_font.clone(),
                                                            CAD_MUTED,
                                                        );
                                                    }
                                                }
                                            }
                                        }

                                        // Render ISO BOM Balloons & Compact BOM Table
                                        let bom_count = drw.config.bom_items.len();
                                        if bom_count > 0 {
                                            if let Some(anchor_v) = drw
                                                .views
                                                .iter()
                                                .find(|v| v.name == "iso")
                                                .or_else(|| drw.views.first())
                                            {
                                                for (bi, item) in
                                                    drw.config.bom_items.iter().enumerate()
                                                {
                                                    let angle = -0.6 + (bi as f64) * 0.55;
                                                    let target_mm = [
                                                        anchor_v.center_mm[0] + angle.cos() * 14.0,
                                                        anchor_v.center_mm[1] + angle.sin() * 10.0,
                                                    ];
                                                    let balloon_mm = [
                                                        anchor_v.center_mm[0] + angle.cos() * 34.0,
                                                        anchor_v.center_mm[1] + angle.sin() * 26.0,
                                                    ];
                                                    let tp = mm_to_px(target_mm[0], target_mm[1]);
                                                    let bp = mm_to_px(balloon_mm[0], balloon_mm[1]);
                                                    painter.line_segment(
                                                        [tp, bp],
                                                        Stroke::new(1.0_f32, CAD_NAVY),
                                                    );
                                                    painter.circle_filled(tp, 2.2, CAD_NAVY);
                                                    painter.circle_filled(bp, 8.5, Color32::WHITE);
                                                    painter.circle_stroke(
                                                        bp,
                                                        8.5,
                                                        Stroke::new(1.2_f32, CAD_NAVY),
                                                    );
                                                    painter.text(
                                                        bp,
                                                        egui::Align2::CENTER_CENTER,
                                                        format!("{}", item.item_no),
                                                        FontId::proportional(9.5),
                                                        CAD_NAVY,
                                                    );
                                                }
                                            }

                                            let table_rect = layout_bounds
                                                .bom_table
                                                .map(sheet_rect_to_px)
                                                .unwrap_or_else(|| {
                                                    let bom_row_h = 6.0_f64;
                                                    let table_h =
                                                        (bom_count as f64 + 1.0) * bom_row_h;
                                                    let table_top =
                                                        (layout_bounds.title_block.y_min - table_h - 1.5)
                                                            .max(layout_bounds.border.y_min + 12.0);
                                                    Rect::from_min_max(
                                                        mm_to_px(
                                                            layout_bounds.title_block.x_min,
                                                            table_top,
                                                        ),
                                                        mm_to_px(
                                                            layout_bounds.title_block.x_max,
                                                            layout_bounds.title_block.y_min - 1.5,
                                                        ),
                                                    )
                                                });
                                            let bom_painter = painter.with_clip_rect(table_rect);
                                            bom_painter.rect_filled(
                                                table_rect,
                                                0.0_f32,
                                                Color32::WHITE,
                                            );
                                            bom_painter.rect_stroke(
                                                table_rect,
                                                0.0_f32,
                                                Stroke::new(1.0_f32, CAD_NAVY),
                                                egui::StrokeKind::Inside,
                                            );
                                            let bom_row_px = table_rect.height()
                                                / (bom_count as f32 + 1.0).max(1.0);
                                            let bom_hdr_font = sheet_font(2.3, 6.5, 7.8);
                                            let bom_hdr = fit_sheet_text_px(
                                                &bom_painter,
                                                "POS | STUECKLISTE (BOM) | MENGE | WERKSTOFF | MASSE",
                                                &bom_hdr_font,
                                                HAINBUCH_RED,
                                                table_rect.width() - 8.0,
                                            );
                                            bom_painter.text(
                                                Pos2::new(
                                                    table_rect.left() + 4.0,
                                                    table_rect.top() + bom_row_px * 0.5,
                                                ),
                                                egui::Align2::LEFT_CENTER,
                                                bom_hdr,
                                                bom_hdr_font,
                                                HAINBUCH_RED,
                                            );
                                            let bom_cell_font = sheet_font(2.2, 6.5, 7.5);
                                            for (bi, item) in
                                                drw.config.bom_items.iter().enumerate()
                                            {
                                                let ry = table_rect.top()
                                                    + (bi as f32 + 1.5) * bom_row_px;
                                                let row_col = if item.is_mass_verified() {
                                                    CAD_NAVY
                                                } else {
                                                    HAINBUCH_RED
                                                };
                                                let raw_row = format!(
                                                    "{:>2} | {} | {}x | {} | {}",
                                                    item.item_no,
                                                    item.name,
                                                    item.quantity,
                                                    item.material,
                                                    item.total_mass_display(),
                                                );
                                                let fit_row = fit_sheet_text_px(
                                                    &bom_painter,
                                                    &raw_row,
                                                    &bom_cell_font,
                                                    row_col,
                                                    table_rect.width() - 8.0,
                                                );
                                                bom_painter.text(
                                                    Pos2::new(table_rect.left() + 4.0, ry),
                                                    egui::Align2::LEFT_CENTER,
                                                    fit_row,
                                                    bom_cell_font.clone(),
                                                    row_col,
                                                );
                                            }
                                        }

                                        // Render DIN Hole Coordinate Table (`BOHRUNGSTABELLE`) strictly inside
                                        // `layout_bounds.hole_table` (visible by default when holes exist, ZERO overlap!)
                                        if let Some(ht_sr) = layout_bounds.hole_table {
                                            if !drw.hole_table.is_empty() {
                                                let ht_rect = sheet_rect_to_px(ht_sr);
                                                let ht_painter = painter.with_clip_rect(ht_rect);
                                                let ht_border = Stroke::new(
                                                    1.0_f32,
                                                    Color32::from_rgb(17, 24, 39),
                                                );
                                                let ht_div = Stroke::new(
                                                    0.55_f32,
                                                    Color32::from_rgb(156, 163, 175),
                                                );
                                                ht_painter.rect_filled(
                                                    ht_rect,
                                                    0.0_f32,
                                                    Color32::WHITE,
                                                );
                                                let max_data_rows = ((ht_sr.height() / 3.8).round()
                                                    as usize)
                                                    .saturating_sub(2)
                                                    .max(1);
                                                let ht_plan = build_sheet_hole_table_plan(
                                                    &drw.hole_table,
                                                    max_data_rows,
                                                );
                                                let total_rows = ht_plan.rows.len() + 2;
                                                let row_h_px = (ht_rect.height()
                                                    / (total_rows as f32).max(2.0))
                                                .max(6.8);
                                                let title_rect = Rect::from_min_max(
                                                    ht_rect.min,
                                                    Pos2::new(
                                                        ht_rect.right(),
                                                        (ht_rect.top() + row_h_px)
                                                            .min(ht_rect.bottom()),
                                                    ),
                                                );
                                                ht_painter.rect_filled(
                                                    title_rect,
                                                    0.0_f32,
                                                    Color32::from_rgb(229, 231, 235),
                                                );
                                                let ht_title_font = sheet_font(2.3, 6.4, 8.2);
                                                let ht_hdr_font = sheet_font(2.1, 6.0, 7.6);
                                                let ht_cell_font = sheet_font(2.0, 5.8, 7.4);
                                                let ht_max_w = (ht_rect.width() - 6.0).max(16.0);
                                                let ht_title = fit_sheet_text_px(
                                                    &ht_painter,
                                                    &ht_plan.title,
                                                    &ht_title_font,
                                                    Color32::from_rgb(17, 24, 39),
                                                    ht_max_w,
                                                );
                                                ht_painter.text(
                                                    Pos2::new(
                                                        ht_rect.left() + 3.0,
                                                        title_rect.center().y,
                                                    ),
                                                    egui::Align2::LEFT_CENTER,
                                                    ht_title,
                                                    ht_title_font,
                                                    Color32::from_rgb(17, 24, 39),
                                                );
                                                let hdr_top = title_rect.bottom();
                                                let hdr_bot =
                                                    (hdr_top + row_h_px).min(ht_rect.bottom());
                                                let hdr_rect = Rect::from_min_max(
                                                    Pos2::new(ht_rect.left(), hdr_top),
                                                    Pos2::new(ht_rect.right(), hdr_bot),
                                                );
                                                ht_painter.rect_filled(
                                                    hdr_rect,
                                                    0.0_f32,
                                                    Color32::from_rgb(243, 244, 246),
                                                );
                                                ht_painter.line_segment(
                                                    [
                                                        Pos2::new(ht_rect.left(), hdr_top),
                                                        Pos2::new(ht_rect.right(), hdr_top),
                                                    ],
                                                    ht_border,
                                                );
                                                let ht_hdr = fit_sheet_text_px(
                                                    &ht_painter,
                                                    ht_plan.header,
                                                    &ht_hdr_font,
                                                    Color32::from_rgb(17, 24, 39),
                                                    ht_max_w,
                                                );
                                                ht_painter.text(
                                                    Pos2::new(
                                                        ht_rect.left() + 3.0,
                                                        hdr_rect.center().y,
                                                    ),
                                                    egui::Align2::LEFT_CENTER,
                                                    ht_hdr,
                                                    ht_hdr_font,
                                                    Color32::from_rgb(17, 24, 39),
                                                );
                                                for (hi, raw_row) in ht_plan.rows.iter().enumerate()
                                                {
                                                    let ry0 = hdr_bot + (hi as f32) * row_h_px;
                                                    if ry0 + row_h_px > ht_rect.bottom() + 1.2 {
                                                        break;
                                                    }
                                                    ht_painter.line_segment(
                                                        [
                                                            Pos2::new(ht_rect.left(), ry0),
                                                            Pos2::new(ht_rect.right(), ry0),
                                                        ],
                                                        ht_div,
                                                    );
                                                    let fit_row = fit_sheet_text_px(
                                                        &ht_painter,
                                                        raw_row,
                                                        &ht_cell_font,
                                                        CAD_NAVY,
                                                        ht_max_w,
                                                    );
                                                    ht_painter.text(
                                                        Pos2::new(
                                                            ht_rect.left() + 3.0,
                                                            ry0 + row_h_px * 0.5,
                                                        ),
                                                        egui::Align2::LEFT_CENTER,
                                                        fit_row,
                                                        ht_cell_font.clone(),
                                                        CAD_NAVY,
                                                    );
                                                }
                                                ht_painter.rect_stroke(
                                                    ht_rect,
                                                    0.0_f32,
                                                    ht_border,
                                                    egui::StrokeKind::Inside,
                                                );
                                            }
                                        }

                                        // Stale / Draft Watermark Badge on 2D Sheet Canvas
                                        let sheet_is_stale = freshness
                                            .as_ref()
                                            .is_some_and(|f| !f.is_exportable_regular);
                                        if sheet_is_stale {
                                            let badge = Rect::from_min_max(
                                                mm_to_px(21.0, 10.5),
                                                mm_to_px(178.0, 19.0),
                                            );
                                            painter.rect_filled(
                                                badge,
                                                2.0_f32,
                                                Color32::from_rgb(254, 226, 226),
                                            );
                                            painter.rect_stroke(
                                                badge,
                                                2.0_f32,
                                                Stroke::new(1.5_f32, HAINBUCH_RED),
                                                egui::StrokeKind::Inside,
                                            );
                                            painter.text(
                                                badge.center(),
                                                egui::Align2::CENTER_CENTER,
                                                STALE_DRAFT_BANNER_TEXT,
                                                FontId::proportional(9.5),
                                                HAINBUCH_RED,
                                            );
                                        } else if !drw.approval_valid || !is_valid_now {
                                            let badge_max_x =
                                                (drw.sheet_width_mm - 26.0).clamp(148.0, 212.0);
                                            let badge = Rect::from_min_max(
                                                mm_to_px(21.0, 10.5),
                                                mm_to_px(badge_max_x, 18.0),
                                            );
                                            let sheet_ver_passed = is_engineering_cad_check_passed(
                                                state.engineering_verify_report.as_ref(),
                                            );
                                            let (badge_bg, badge_stroke, badge_fg, badge_text) =
                                                if state.drawing_cfg.approval.is_some() {
                                                    (
                                                        Color32::from_rgb(254, 242, 242),
                                                        HAINBUCH_RED,
                                                        HAINBUCH_RED,
                                                        "ENTWURF — Zeichnungsfreigabe nach Aenderung ungueltig (Neufreigabe noetig)",
                                                    )
                                                } else if !live_identity.is_material_verified() {
                                                    (
                                                        Color32::from_rgb(254, 242, 242),
                                                        HAINBUCH_RED,
                                                        HAINBUCH_RED,
                                                        "ENTWURF — keine formale Zeichnungsfreigabe (Werkstoff/Masse UNBEKANNT / N/A)",
                                                    )
                                                } else if sheet_ver_passed {
                                                    (
                                                        Color32::from_rgb(255, 251, 235),
                                                        Color32::from_rgb(180, 83, 9),
                                                        Color32::from_rgb(146, 64, 14),
                                                        "CAD-Pruefung OK | ENTWURF — noch keine formale Zeichnungsfreigabe (REF)",
                                                    )
                                                } else {
                                                    (
                                                        Color32::from_rgb(254, 242, 242),
                                                        HAINBUCH_RED,
                                                        HAINBUCH_RED,
                                                        "ENTWURF — noch keine formale Zeichnungsfreigabe (CAD-Pruefung separat, REF)",
                                                    )
                                                };
                                            painter.rect_filled(badge, 2.0_f32, badge_bg);
                                            painter.rect_stroke(
                                                badge,
                                                2.0_f32,
                                                Stroke::new(1.0_f32, badge_stroke),
                                                egui::StrokeKind::Inside,
                                            );
                                            let badge_painter = painter.with_clip_rect(badge);
                                            let (badge_font, fitted_badge) =
                                                fit_sheet_font_and_text_px(
                                                    &badge_painter,
                                                    badge_text,
                                                    (2.6 * px_per_mm).clamp(6.8, 9.5),
                                                    5.0,
                                                    badge_fg,
                                                    (badge.width() - 8.0).max(20.0),
                                                    (badge.height() - 2.0).max(6.0),
                                                );
                                            badge_painter.text(
                                                badge.center(),
                                                egui::Align2::CENTER_CENTER,
                                                fitted_badge,
                                                badge_font,
                                                badge_fg,
                                            );
                                        }

                                        // Title block strictly inside `layout_bounds.title_block` (3-row ISO grid,
                                        // fitted & clipped so text NEVER overflows right or bottom sheet edges!)
                                        let tb = sheet_rect_to_px(layout_bounds.title_block);
                                        let tb_painter = painter.with_clip_rect(tb);
                                        let tb_border =
                                            Stroke::new(1.2_f32, Color32::from_rgb(20, 24, 32));
                                        let tb_div =
                                            Stroke::new(0.75_f32, Color32::from_rgb(75, 85, 102));
                                        tb_painter.rect_filled(tb, 0.0_f32, Color32::WHITE);
                                        tb_painter.rect_stroke(
                                            tb,
                                            0.0_f32,
                                            tb_border,
                                            egui::StrokeKind::Inside,
                                        );
                                        let row1_y = tb.top() + tb.height() * 0.34;
                                        let row2_y = tb.top() + tb.height() * 0.67;
                                        tb_painter.line_segment(
                                            [
                                                Pos2::new(tb.left(), row1_y),
                                                Pos2::new(tb.right(), row1_y),
                                            ],
                                            tb_div,
                                        );
                                        tb_painter.line_segment(
                                            [
                                                Pos2::new(tb.left(), row2_y),
                                                Pos2::new(tb.right(), row2_y),
                                            ],
                                            tb_div,
                                        );

                                        let tb_max_w = (tb.width() - 8.0).max(20.0);
                                        let row1_h = (row1_y - tb.top()).max(6.0);
                                        let row2_h = (row2_y - row1_y).max(6.0);
                                        let row3_h = (tb.bottom() - row2_y).max(6.0);
                                        let title_pref_px = (2.9 * px_per_mm).clamp(7.0, 9.8);
                                        let meta_pref_px = (2.5 * px_per_mm).clamp(6.4, 8.8);

                                        let raw_line1 = format!("HAINBUCH | {}", drw.config.title);
                                        let (tb_font_title, line1) = fit_sheet_font_and_text_px(
                                            &tb_painter,
                                            &raw_line1,
                                            title_pref_px,
                                            4.5,
                                            HAINBUCH_RED,
                                            tb_max_w,
                                            row1_h - 1.5,
                                        );
                                        tb_painter.text(
                                            Pos2::new(
                                                tb.left() + 4.0,
                                                0.5 * (tb.top() + row1_y),
                                            ),
                                            egui::Align2::LEFT_CENTER,
                                            line1,
                                            tb_font_title,
                                            HAINBUCH_RED,
                                        );

                                        let tb_date_iso = if drw.config.date_iso.trim().is_empty() {
                                            current_local_date_iso()
                                        } else {
                                            drw.config.date_iso.trim().to_string()
                                        };
                                        let raw_line2 = format!(
                                            "{} | Rev. {} | M {} | {} | {} | {}",
                                            drw.config.part_number,
                                            drw.config.revision,
                                            drw.scale_label,
                                            drw.config.general_tolerance,
                                            drw.config.surface_finish,
                                            tb_date_iso,
                                        );
                                        let (tb_font_meta2, line2) = fit_sheet_font_and_text_px(
                                            &tb_painter,
                                            &raw_line2,
                                            meta_pref_px,
                                            4.2,
                                            CAD_NAVY,
                                            tb_max_w,
                                            row2_h - 1.5,
                                        );
                                        tb_painter.text(
                                            Pos2::new(tb.left() + 4.0, 0.5 * (row1_y + row2_y)),
                                            egui::Align2::LEFT_CENTER,
                                            line2,
                                            tb_font_meta2,
                                            CAD_NAVY,
                                        );

                                        let (tb_mat_txt, tb_mass_txt, tb_mass_col) =
                                            if sheet_is_stale
                                                && !live_identity.is_material_verified()
                                            {
                                                (
                                                    "UNBEKANNT (VERALTET)".to_string(),
                                                    "UNBEKANNT / N/A".to_string(),
                                                    HAINBUCH_RED,
                                                )
                                            } else {
                                                let verified_ok = drw.mass_verified
                                                    && !drw.linked_source_drift_detected
                                                    && live_identity.is_material_verified();
                                                (
                                                    drw.title_block_material_display().to_string(),
                                                    drw.title_block_mass_display(),
                                                    if verified_ok {
                                                        CAD_NAVY
                                                    } else {
                                                        HAINBUCH_RED
                                                    },
                                                )
                                            };
                                        let raw_line3 = format!(
                                            "Werkstoff: {tb_mat_txt} | Masse: {tb_mass_txt}"
                                        );
                                        let (tb_font_meta3, line3) = fit_sheet_font_and_text_px(
                                            &tb_painter,
                                            &raw_line3,
                                            meta_pref_px,
                                            4.2,
                                            tb_mass_col,
                                            tb_max_w,
                                            row3_h - 1.5,
                                        );
                                        tb_painter.text(
                                            Pos2::new(
                                                tb.left() + 4.0,
                                                0.5 * (row2_y + tb.bottom()),
                                            ),
                                            egui::Align2::LEFT_CENTER,
                                            line3,
                                            tb_font_meta3,
                                            tb_mass_col,
                                        );
                                    };

                                if fits_without_scroll {
                                    let (outer_rect, _) =
                                        ui.allocate_exact_size(vp_avail, Sense::hover());
                                    state.last_viewport_rect = Some(outer_rect);
                                    let sheet_rect = Rect::from_center_size(
                                        outer_rect.center(),
                                        Vec2::new(draw_w, draw_h),
                                    );
                                    let resp = ui.interact(
                                        sheet_rect,
                                        ui.make_persistent_id("iso_drawing_sheet_canvas_fit"),
                                        Sense::click_and_drag(),
                                    );
                                    render_iso_sheet(ui, sheet_rect, resp, drw, &mut sheet_changed);
                                } else {
                                    egui::ScrollArea::both()
                                        .id_salt("iso_drawing_sheet_scroll_zoomed")
                                        .auto_shrink([false, false])
                                        .show(ui, |ui| {
                                            let content_sz = Vec2::new(
                                                (draw_w + 16.0).max(vp_avail.x - 4.0),
                                                (draw_h + 16.0).max(vp_avail.y - 4.0),
                                            );
                                            let (outer_rect, _) =
                                                ui.allocate_exact_size(content_sz, Sense::hover());
                                            let sheet_rect = Rect::from_center_size(
                                                outer_rect.center(),
                                                Vec2::new(draw_w, draw_h),
                                            );
                                            let resp = ui.interact(
                                                sheet_rect,
                                                ui.make_persistent_id(
                                                    "iso_drawing_sheet_canvas_zoomed",
                                                ),
                                                Sense::click_and_drag(),
                                            );
                                            render_iso_sheet(
                                                ui,
                                                sheet_rect,
                                                resp,
                                                drw,
                                                &mut sheet_changed,
                                            );
                                        });
                                }
                            } else {
                                state.last_rendered_sheet_rect = None;
                                ui.centered_and_justified(|ui| {
                                    ui.label(
                                        RichText::new(
                                            "Noch keine 2D-Zeichnung abgeleitet — oben auf 'Ableiten (HLR)' klicken.",
                                        )
                                        .color(tk.text_muted),
                                    );
                                });
                            }
                        });
                },
            );
        },
    );

    if sheet_changed {
        cfg_mutated = true;
        let sheet_is_stale = freshness.as_ref().is_some_and(|f| !f.is_current);
        if (state.auto_update_3d || !sheet_is_stale) && target_solid_ready {
            let regen_res = if let Some((asm, Some(asm_out))) = active_asm {
                regenerate_assembly_drawing_for_state(state, asm, asm_out)
            } else {
                regenerate_drawing_for_state(
                    state,
                    doc,
                    solid,
                    mesh,
                    mesh_revision,
                    mass_props,
                    mass_grams,
                    tnp_registry,
                )
            };
            if regen_res.is_ok() {
                outcome.regenerated = true;
            }
        } else {
            let updated_id =
                compute_active_identity(&state.drawing_cfg, state.drawing_out.as_ref());
            state.last_freshness = state
                .drawing_out
                .as_ref()
                .map(|drw| evaluate_drawing_freshness(drw, &updated_id));
            state.last_live_identity = Some(updated_id);
        }
    }
    outcome.cfg_mutated = cfg_mutated;
    outcome
}

#[derive(Debug, Clone)]
struct SheetDetailCircle {
    label: String,
    src_cx: f64,
    src_cy: f64,
    src_r: f64,
    det_cx: f64,
    det_cy: f64,
    det_r: f64,
    eff_scale: f64,
    visible_segs: Vec<[f64; 4]>,
}

fn resolve_sheet_detail_circles(
    cfg: &DrawingDocument,
    drw: &DrawingOutput,
) -> Vec<SheetDetailCircle> {
    let bx = 18.0_f64;
    let by = 8.0_f64;
    let sw = drw.sheet_width_mm;
    let sh = drw.sheet_height_mm;
    let mut out = Vec::new();
    for (idx, spec) in cfg.detail_views.iter().enumerate() {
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

        let vcx = 0.5 * (src_view.hlr.min_x + src_view.hlr.max_x);
        let vcy = 0.5 * (src_view.hlr.min_y + src_view.hlr.max_y);
        let src_cx = src_view.center_mm[0] + (cu - vcx) * src_view.scale;
        let src_cy = src_view.center_mm[1] - (cv - vcy) * src_view.scale;
        let src_r = (r_model * src_view.scale).max(2.5);

        let base_scale = if src_view.scale.is_finite() && src_view.scale > 0.0 {
            src_view.scale
        } else {
            drw.scale.abs().max(1e-3)
        };
        let eff_scale = base_scale * zoom;
        let max_det_r = (sw.min(sh) * 0.16).max(16.0);
        let det_r = (r_model * eff_scale).clamp(11.0, max_det_r);
        let r_clip = (det_r / eff_scale.max(1e-6)).max(0.5);

        let base_x = (sw - 12.0 - det_r - 4.0).max(bx + det_r + 6.0);
        let base_y = (by + 18.0 + det_r + (idx as f64) * (2.0 * det_r + 14.0))
            .min(sh - 46.0 - det_r)
            .max(by + det_r + 10.0);
        let key = format!("detail_{}", label.to_ascii_lowercase());
        let off = cfg.view_offsets_mm.get(&key).copied().unwrap_or([0.0, 0.0]);
        let det_cx =
            (base_x + off[0]).clamp(bx + det_r + 2.0, (sw - 10.0 - det_r).max(bx + det_r + 2.0));
        let det_cy =
            (base_y + off[1]).clamp(by + det_r + 8.0, (sh - 40.0 - det_r).max(by + det_r + 8.0));

        let mut visible_segs = Vec::new();
        for s in &src_view.hlr.visible {
            let mx = 0.5 * (s[0] as f64 + s[2] as f64);
            let my = 0.5 * (s[1] as f64 + s[3] as f64);
            if (mx - cu).hypot(my - cv) <= r_clip {
                visible_segs.push([
                    det_cx + (s[0] as f64 - cu) * eff_scale,
                    det_cy - (s[1] as f64 - cv) * eff_scale,
                    det_cx + (s[2] as f64 - cu) * eff_scale,
                    det_cy - (s[3] as f64 - cv) * eff_scale,
                ]);
            }
        }
        out.push(SheetDetailCircle {
            label,
            src_cx,
            src_cy,
            src_r,
            det_cx,
            det_cy,
            det_r,
            eff_scale,
            visible_segs,
        });
    }
    out
}

/// Switches the active drawing sheet to `target_sheet_number` by moving that `DrawingSheetSpec`
/// to index 0 (which drives `active_sheet_number()`, `active_sheet_dims()`, and ISO title blocks)
/// and synchronizing top-level `sheet_size` and `orientation`.
pub fn switch_active_drawing_sheet(cfg: &mut DrawingDocument, target_sheet_number: u32) -> bool {
    let Some(pos) = cfg
        .sheets
        .iter()
        .position(|s| s.sheet_number == target_sheet_number)
    else {
        return false;
    };
    if pos == 0 {
        cfg.sheet_size = cfg.sheets[0].size;
        cfg.orientation = cfg.sheets[0].orientation;
        return false;
    }
    let chosen = cfg.sheets.remove(pos);
    cfg.sheet_size = chosen.size;
    cfg.orientation = chosen.orientation;
    cfg.sheets.insert(0, chosen);
    true
}

/// Resolves the effective drawing view scale (`DetailView` `base_scale * zoom_scale`, `AuxiliaryView`
/// `aux_scale`, or standard view `v.scale`) containing the picked sheet points `p1_mm` and `p2_mm`.
pub fn resolve_dimension_view_scale(
    p1_mm: [f64; 2],
    p2_mm: [f64; 2],
    cfg: &DrawingDocument,
    drw: &DrawingOutput,
) -> f64 {
    let mid = [0.5 * (p1_mm[0] + p2_mm[0]), 0.5 * (p1_mm[1] + p2_mm[1])];
    // 1. Check magnified DetailViews first (`eff_scale = base_scale * zoom_scale`)
    for dv in resolve_sheet_detail_circles(cfg, drw) {
        let d1 = (p1_mm[0] - dv.det_cx).hypot(p1_mm[1] - dv.det_cy);
        let d2 = (p2_mm[0] - dv.det_cx).hypot(p2_mm[1] - dv.det_cy);
        let dm = (mid[0] - dv.det_cx).hypot(mid[1] - dv.det_cy);
        if (d1 <= dv.det_r + 6.0 && d2 <= dv.det_r + 6.0) || dm <= dv.det_r + 2.5 {
            return dv.eff_scale.max(0.05);
        }
    }

    // 2. Check all projected views in `drw.views` (AuxiliaryView, OffsetSection, ISO, Section, Front/Left/Top)
    let view_bbox = |v: &hainbuch_core::drawing::DrawingViewSheet| -> [f64; 4] {
        let hw = ((v.hlr.max_x - v.hlr.min_x).abs() * v.scale * 0.5).max(8.0) + 6.0;
        let hh = ((v.hlr.max_y - v.hlr.min_y).abs() * v.scale * 0.5).max(8.0) + 6.0;
        [
            v.center_mm[0] - hw,
            v.center_mm[1] - hh,
            v.center_mm[0] + hw,
            v.center_mm[1] + hh,
        ]
    };
    let in_rect = |pt: [f64; 2], r: [f64; 4]| -> bool {
        pt[0] >= r[0] && pt[0] <= r[2] && pt[1] >= r[1] && pt[1] <= r[3]
    };
    let rect_dist = |pt: [f64; 2], r: [f64; 4]| -> f64 {
        let dx = if pt[0] < r[0] {
            r[0] - pt[0]
        } else if pt[0] > r[2] {
            pt[0] - r[2]
        } else {
            0.0
        };
        let dy = if pt[1] < r[1] {
            r[1] - pt[1]
        } else if pt[1] > r[3] {
            pt[1] - r[3]
        } else {
            0.0
        };
        dx.hypot(dy)
    };

    // Prefer views whose bounding box encloses both picked endpoints (smallest area / closest center tie-break)
    let mut best_enclosing: Option<(f64, f64)> = None;
    for v in &drw.views {
        let r = view_bbox(v);
        if in_rect(p1_mm, r) && in_rect(p2_mm, r) {
            let center_d = (mid[0] - v.center_mm[0]).hypot(mid[1] - v.center_mm[1]);
            if best_enclosing.map(|b| center_d < b.0).unwrap_or(true) {
                best_enclosing = Some((center_d, v.scale));
            }
        }
    }
    if let Some((_, sc)) = best_enclosing {
        return sc.max(0.05);
    }

    // Fallback: closest view bbox / center to dimension midpoint
    drw.views
        .iter()
        .min_by(|a, b| {
            let ra = view_bbox(a);
            let rb = view_bbox(b);
            let da = rect_dist(mid, ra) * 10.0
                + (mid[0] - a.center_mm[0]).hypot(mid[1] - a.center_mm[1]) * 0.1;
            let db = rect_dist(mid, rb) * 10.0
                + (mid[0] - b.center_mm[0]).hypot(mid[1] - b.center_mm[1]) * 0.1;
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|v| v.scale.max(0.05))
        .unwrap_or_else(|| drw.scale.max(0.05))
}

fn dist_pt_seg2d(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len2 = dx * dx + dy * dy;
    if len2 < 1e-12 {
        return (p[0] - a[0]).hypot(p[1] - a[1]);
    }
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0);
    (p[0] - (a[0] + t * dx)).hypot(p[1] - (a[1] + t * dy))
}

/// Computes the actual angle in degrees (`0.0..180.0`) for `ManualDimensionKind::Angle`,
/// either between 2 picked HLR segments (if `p1_mm` and `p2_mm` lie on two distinct non-parallel
/// projected segments) or from the inclination angle of the picked segment `[p1_mm, p2_mm]`.
pub fn compute_manual_angle_deg(p1_mm: [f64; 2], p2_mm: [f64; 2], drw: &DrawingOutput) -> f64 {
    // Collect sheet-space visible HLR segments
    let mut sheet_segs: Vec<([f64; 2], [f64; 2])> = Vec::new();
    for v in &drw.views {
        let cx = 0.5 * (v.hlr.min_x + v.hlr.max_x);
        let cy = 0.5 * (v.hlr.min_y + v.hlr.max_y);
        for s in &v.hlr.visible {
            let a = [
                v.center_mm[0] + (s[0] as f64 - cx) * v.scale,
                v.center_mm[1] - (s[1] as f64 - cy) * v.scale,
            ];
            let b = [
                v.center_mm[0] + (s[2] as f64 - cx) * v.scale,
                v.center_mm[1] - (s[3] as f64 - cy) * v.scale,
            ];
            if (b[0] - a[0]).hypot(b[1] - a[1]) > 0.5 {
                sheet_segs.push((a, b));
            }
        }
    }

    type SheetSegment = ([f64; 2], [f64; 2]);
    let nearest_seg = |pt: [f64; 2]| -> Option<(usize, SheetSegment)> {
        let mut best: Option<(f64, usize, SheetSegment)> = None;
        for (i, &(a, b)) in sheet_segs.iter().enumerate() {
            // Prefer segments where `pt` is interior rather than merely touching a shared corner
            let endpoint_d = (pt[0] - a[0])
                .hypot(pt[1] - a[1])
                .min((pt[0] - b[0]).hypot(pt[1] - b[1]));
            let d = dist_pt_seg2d(pt, a, b) + if endpoint_d < 0.25 { 0.35 } else { 0.0 };
            if d <= 3.5 && best.map(|x| d < x.0).unwrap_or(true) {
                best = Some((d, i, (a, b)));
            }
        }
        best.map(|(_, idx, seg)| (idx, seg))
    };

    let mid = [0.5 * (p1_mm[0] + p2_mm[0]), 0.5 * (p1_mm[1] + p2_mm[1])];
    if let (Some((i1, s1)), Some((i2, s2))) = (nearest_seg(p1_mm), nearest_seg(p2_mm)) {
        let chord_on_s1 = dist_pt_seg2d(mid, s1.0, s1.1) < 0.6;
        let chord_on_s2 = dist_pt_seg2d(mid, s2.0, s2.1) < 0.6;
        if i1 != i2 && !chord_on_s1 && !chord_on_s2 {
            let v1 = [s1.1[0] - s1.0[0], -(s1.1[1] - s1.0[1])];
            let v2 = [s2.1[0] - s2.0[0], -(s2.1[1] - s2.0[1])];
            let l1 = v1[0].hypot(v1[1]);
            let l2 = v2[0].hypot(v2[1]);
            if l1 > 1e-6 && l2 > 1e-6 {
                let u1 = [v1[0] / l1, v1[1] / l1];
                let u2 = [v2[0] / l2, v2[1] / l2];
                let cross = (u1[0] * u2[1] - u1[1] * u2[0]).abs();
                if cross > 0.015 {
                    // Check if the two lines intersect at a vertex so we can return the true interior angle (0..180 deg)
                    let det = (s1.1[0] - s1.0[0]) * (s2.1[1] - s2.0[1])
                        - (s1.1[1] - s1.0[1]) * (s2.1[0] - s2.0[0]);
                    if det.abs() > 1e-6 {
                        let t = ((s2.0[0] - s1.0[0]) * (s2.1[1] - s2.0[1])
                            - (s2.0[1] - s1.0[1]) * (s2.1[0] - s2.0[0]))
                            / det;
                        let ix = s1.0[0] + t * (s1.1[0] - s1.0[0]);
                        let iy = s1.0[1] + t * (s1.1[1] - s1.0[1]);
                        let r1 = [p1_mm[0] - ix, -(p1_mm[1] - iy)];
                        let r2 = [p2_mm[0] - ix, -(p2_mm[1] - iy)];
                        let rl1 = r1[0].hypot(r1[1]);
                        let rl2 = r2[0].hypot(r2[1]);
                        if rl1 > 0.5 && rl2 > 0.5 {
                            let dot =
                                ((r1[0] * r2[0] + r1[1] * r2[1]) / (rl1 * rl2)).clamp(-1.0, 1.0);
                            return dot.acos().to_degrees();
                        }
                    }
                    let dot = (u1[0] * u2[0] + u1[1] * u2[1]).abs().clamp(0.0, 1.0);
                    return dot.acos().to_degrees();
                }
            }
        }
    }

    // Single-segment / 2-point inclination angle relative to horizontal (+X right, +Y up) in [0, 180) deg
    let dx = p2_mm[0] - p1_mm[0];
    let dy_up = -(p2_mm[1] - p1_mm[1]);
    if dx.hypot(dy_up) < 1e-9 {
        return 0.0;
    }
    let mut deg = dy_up.atan2(dx).to_degrees();
    if deg < 0.0 {
        deg += 180.0;
    }
    if (deg - 180.0).abs() < 1e-6 {
        0.0
    } else {
        deg
    }
}

fn draw_arrow_head(painter: &egui::Painter, from: Pos2, tip: Pos2, color: Color32) {
    let v = tip - from;
    let len = v.length();
    if len < 1e-3 {
        return;
    }
    let u = v / len;
    let perp = Vec2::new(-u.y, u.x);
    let base = tip - u * 7.5;
    painter.add(egui::Shape::convex_polygon(
        vec![tip, base + perp * 2.8, base - perp * 2.8],
        color,
        Stroke::NONE,
    ));
}

/// Priority hit-testing on the interactive 2D drawing sheet:
/// Dimension text -> Datum tag -> Weld symbol -> Projected view.
pub fn hit_test_sheet_target(
    pt_mm: [f64; 2],
    cfg: &DrawingDocument,
    drw: &DrawingOutput,
) -> Option<SheetDragTarget> {
    // 1. Dimension text label (within 10 mm)
    if let Some(dim) = cfg
        .manual_dimensions
        .iter()
        .min_by(|a, b| {
            let da = (a.text_x_mm - pt_mm[0]).hypot(a.text_y_mm - pt_mm[1]);
            let db = (b.text_x_mm - pt_mm[0]).hypot(b.text_y_mm - pt_mm[1]);
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .filter(|d| (d.text_x_mm - pt_mm[0]).hypot(d.text_y_mm - pt_mm[1]) < 10.0)
    {
        return Some(SheetDragTarget::DimensionText(dim.id));
    }
    // 2. Datum tag (within 10 mm)
    if let Some((idx, _)) = cfg
        .datum_tags
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            let da = (a.x_mm - pt_mm[0]).hypot(a.y_mm - pt_mm[1]);
            let db = (b.x_mm - pt_mm[0]).hypot(b.y_mm - pt_mm[1]);
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .filter(|(_, d)| (d.x_mm - pt_mm[0]).hypot(d.y_mm - pt_mm[1]) < 10.0)
    {
        return Some(SheetDragTarget::Datum(idx));
    }
    // 3. Weld symbol reference bend (within 12 mm)
    if let Some((idx, _)) = cfg
        .weld_symbols
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| {
            let da = (a.ref_x_mm - pt_mm[0]).hypot(a.ref_y_mm - pt_mm[1]);
            let db = (b.ref_x_mm - pt_mm[0]).hypot(b.ref_y_mm - pt_mm[1]);
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .filter(|(_, w)| (w.ref_x_mm - pt_mm[0]).hypot(w.ref_y_mm - pt_mm[1]) < 12.0)
    {
        return Some(SheetDragTarget::Weld(idx));
    }
    // 4. Projected view center (within 45 mm)
    drw.views
        .iter()
        .min_by(|a, b| {
            let da = (a.center_mm[0] - pt_mm[0]).hypot(a.center_mm[1] - pt_mm[1]);
            let db = (b.center_mm[0] - pt_mm[0]).hypot(b.center_mm[1] - pt_mm[1]);
            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
        })
        .filter(|v| (v.center_mm[0] - pt_mm[0]).hypot(v.center_mm[1] - pt_mm[1]) < 45.0)
        .map(|v| SheetDragTarget::View(v.name.clone()))
}

/// Snaps a 2D sheet cursor position (mm) to the nearest projected HLR endpoint or automatic
/// centerline center within `snap_tol_mm`.
pub fn snap_sheet_to_hlr_or_centerline(
    pt_mm: [f64; 2],
    drw: &DrawingOutput,
    snap_tol_mm: f64,
) -> Option<[f64; 2]> {
    let mut best_d = snap_tol_mm;
    let mut best_pt: Option<[f64; 2]> = None;

    for cl in &drw.centerlines {
        let d = (cl.cx_mm - pt_mm[0]).hypot(cl.cy_mm - pt_mm[1]);
        if d < best_d {
            best_d = d;
            best_pt = Some([cl.cx_mm, cl.cy_mm]);
        }
    }
    for v in &drw.views {
        let cx = 0.5 * (v.hlr.min_x + v.hlr.max_x);
        let cy = 0.5 * (v.hlr.min_y + v.hlr.max_y);
        for seg in &v.hlr.visible {
            for (vx, vy) in [(seg[0], seg[1]), (seg[2], seg[3])] {
                let sx = v.center_mm[0] + (vx as f64 - cx) * v.scale;
                let sy = v.center_mm[1] - (vy as f64 - cy) * v.scale;
                let d = (sx - pt_mm[0]).hypot(sy - pt_mm[1]);
                if d < best_d {
                    best_d = d;
                    best_pt = Some([sx, sy]);
                }
            }
        }
    }
    best_pt
}

fn sheet_stack_bounds(bounds: &hainbuch_core::drawing::DrawingLayoutBounds) -> (f64, f64) {
    let mut left_top = bounds.border.y_max - 2.0;
    if let Some(g) = bounds.gdt_table {
        left_top = left_top.min(g.y_min);
    }
    if let Some(p) = bounds.pmi_dim_table {
        left_top = left_top.min(p.y_min);
    }
    let mut right_top = bounds.title_block.y_min;
    if let Some(b) = bounds.bom_table {
        right_top = right_top.min(b.y_min);
    }
    if let Some(h) = bounds.hole_table {
        right_top = right_top.min(h.y_min);
    }
    if let Some(k) = bounds.knurl_table {
        right_top = right_top.min(k.y_min);
    }
    (left_top, right_top)
}

fn format_sheet_thread_callout_label(designation: &str, left_hand: bool) -> String {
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

fn format_sheet_clean_mm(val: f64) -> String {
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

fn format_sheet_hole_dia_col(h: &hainbuch_core::drawing::HoleTableEntry) -> String {
    if let Some(ref th) = h.thread_label {
        format!(
            "{} (Ø{:.1})",
            format_sheet_thread_callout_label(th, false),
            h.diameter_mm
        )
    } else {
        format!("Ø{:.1}", h.diameter_mm)
    }
}

struct SheetHoleTablePlan {
    title: String,
    header: &'static str,
    rows: Vec<String>,
}

/// Builds a WYSIWYG hole-table display plan matching `hainbuch-core`'s SVG/PDF/DXF compact
/// grouping whenever `hole_table.len()` exceeds the capped sheet-table row capacity.
fn build_sheet_hole_table_plan(
    hole_table: &[hainbuch_core::drawing::HoleTableEntry],
    max_data_rows: usize,
) -> SheetHoleTablePlan {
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
                    format_sheet_hole_dia_col(h),
                    h.depth_mm
                )
            })
            .collect();
        return SheetHoleTablePlan {
            title: "BOHRUNGSTABELLE".to_string(),
            header: "Pos | X | Y | Ø / Gewinde | Tiefe",
            rows,
        };
    }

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

    let mut grouped_rows: Vec<(String, usize)> = Vec::with_capacity(groups.len());
    for idxs in &groups {
        let Some(&first_idx) = idxs.first() else {
            continue;
        };
        let rep = &hole_table[first_idx];
        let dia_col = format_sheet_hole_dia_col(rep);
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
        grouped_rows.push((row_txt, idxs.len()));
    }

    let rows = if grouped_rows.len() <= cap {
        grouped_rows.into_iter().map(|(s, _)| s).collect()
    } else {
        let keep = cap.saturating_sub(1);
        let mut out_rows: Vec<String> = grouped_rows
            .iter()
            .take(keep)
            .map(|(s, _)| s.clone())
            .collect();
        let omitted: usize = grouped_rows.iter().skip(keep).map(|(_, cnt)| *cnt).sum();
        out_rows.push(format!(
            "+{omitted} weitere Bohrungen (alle Details: A3/A2 oder --json)"
        ));
        out_rows
    };

    SheetHoleTablePlan {
        title: format!("BOHRUNGSTABELLE (KOMPAKT — {} BOHRUNGEN)", hole_table.len()),
        header: "Anz / Pos | Lage / TK | Ø / Gewinde | Tiefe",
        rows,
    }
}

fn sheet_safe_clamp(val: f64, lo: f64, hi: f64) -> f64 {
    if lo <= hi {
        val.clamp(lo, hi)
    } else {
        lo
    }
}

fn sheet_orthogonal_view_frame(view_name: &str) -> Option<([f64; 3], [f64; 3], [f64; 3])> {
    match view_name {
        "front" => Some(([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
        "top" => Some(([0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0])),
        "left" => Some(([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0])),
        "right" => Some(([1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0])),
        _ => None,
    }
}

fn sheet_remap_uv_for_broken_view(
    view_name: &str,
    u: f64,
    v: f64,
    broken_views: &[BrokenViewSpec],
) -> (f64, f64) {
    let mut ru = u;
    let mut rv = v;
    for bv in broken_views {
        if !bv.view_name.eq_ignore_ascii_case(view_name) {
            continue;
        }
        let lo = bv.break_start_mm.min(bv.break_end_mm);
        let hi = bv.break_start_mm.max(bv.break_end_mm);
        let shift = (hi - lo - bv.visual_gap_mm.max(1.0)).max(0.0);
        if bv.axis.eq_ignore_ascii_case("Y") || bv.axis.eq_ignore_ascii_case("V") {
            if rv > hi {
                rv -= shift;
            } else if rv > lo {
                rv = lo + (rv - lo) / (hi - lo).max(1e-6) * bv.visual_gap_mm.max(1.0);
            }
        } else if ru > hi {
            ru -= shift;
        } else if ru > lo {
            ru = lo + (ru - lo) / (hi - lo).max(1e-6) * bv.visual_gap_mm.max(1.0);
        }
    }
    (ru, rv)
}

fn sheet_map_view_pt(v: &hainbuch_core::drawing::DrawingViewSheet, x: f64, y: f64) -> (f64, f64) {
    let cx = 0.5 * (v.hlr.min_x + v.hlr.max_x);
    let cy = 0.5 * (v.hlr.min_y + v.hlr.max_y);
    (
        v.center_mm[0] + (x - cx) * v.scale,
        v.center_mm[1] - (y - cy) * v.scale,
    )
}

fn compute_sheet_bolt_circle_leader(
    v: &hainbuch_core::drawing::DrawingViewSheet,
    hole_center: [f64; 2],
    r_hole_sheet: f64,
    ring_center: [f64; 2],
    label: &str,
    bounds: &hainbuch_core::drawing::DrawingLayoutBounds,
    stack_tops_y: (f64, f64),
) -> (f64, f64, f64, f64, f64) {
    let (left_stack_top_y, right_stack_top_y) = stack_tops_y;
    let w_mm = (v.hlr.max_x - v.hlr.min_x).max(0.0) * v.scale;
    let dx = hole_center[0] - ring_center[0];
    let dy = hole_center[1] - ring_center[1];
    let dlen = dx.hypot(dy).max(1e-6);
    let ux = dx / dlen;
    let uy = dy / dlen;
    let anchor_x = hole_center[0] + ux * r_hole_sheet;
    let anchor_y = hole_center[1] + uy * r_hole_sheet;

    let bar_w = (label.chars().count() as f64 * 1.42).clamp(14.0, 32.0);
    let in_left_col = v.center_mm[0] < bounds.title_block.x_min;
    let col_x_min = bounds.border.x_min + 2.5;
    let col_x_max = if in_left_col {
        (bounds.title_block.x_min - 2.5).max(col_x_min + 24.0)
    } else {
        (bounds.border.x_max - 2.5).max(col_x_min + 24.0)
    };
    let col_y_min = bounds.border.y_min + 13.5;
    let col_y_max = if in_left_col {
        (left_stack_top_y - 2.5).max(col_y_min + 6.0)
    } else {
        (right_stack_top_y - 2.5).max(col_y_min + 6.0)
    };

    let desired_x = (v.center_mm[0] + w_mm * 0.5 + 2.5).max(anchor_x + 4.0);
    let max_elbow_x = (col_x_max - bar_w - 0.5).max(col_x_min);
    let leader_x = sheet_safe_clamp(desired_x, col_x_min, max_elbow_x);
    let desired_y = anchor_y + 3.5;
    let leader_y = sheet_safe_clamp(desired_y, col_y_min, col_y_max);
    let bar_end_x = (leader_x + bar_w).min(col_x_max);
    (anchor_x, anchor_y, leader_x, leader_y, bar_end_x)
}

#[derive(Debug, Clone)]
struct SheetProjectedThreadSymbol {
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
struct SheetProjectedBoltCircleCallout {
    anchor_x_mm: f64,
    anchor_y_mm: f64,
    leader_x_mm: f64,
    leader_y_mm: f64,
    leader_bar_end_x_mm: f64,
    callout: String,
}

fn projected_sheet_threads_for_view(
    v: &hainbuch_core::drawing::DrawingViewSheet,
    threads: &[hainbuch_core::threads::DetectedThread],
    broken_views: &[BrokenViewSpec],
    bounds: &hainbuch_core::drawing::DrawingLayoutBounds,
    left_stack_top_y: f64,
    right_stack_top_y: f64,
) -> Vec<SheetProjectedThreadSymbol> {
    let Some((vdir, xax, yax)) = sheet_orthogonal_view_frame(&v.name) else {
        return Vec::new();
    };
    struct RawThread {
        cx_mm: f64,
        cy_mm: f64,
        r_arc_mm: f64,
        callout_base: String,
        is_internal: bool,
    }
    let mut raw: Vec<RawThread> = Vec::new();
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
        let (u, w) = sheet_remap_uv_for_broken_view(&v.name, raw_u, raw_w, broken_views);
        let (cx_mm, cy_mm) = sheet_map_view_pt(v, u, w);

        let arc_dia_mm = if th.is_internal {
            th.nominal_dia_mm
        } else {
            hainbuch_core::threads::lookup_thread_spec(&th.designation)
                .map(|s| s.minor_dia_mm)
                .unwrap_or_else(|| {
                    (th.nominal_dia_mm - 1.2268 * th.pitch_mm).max(th.nominal_dia_mm * 0.6)
                })
        };
        let r_arc_mm = (arc_dia_mm * 0.5 * v.scale).max(1.2);
        let callout_base = format_sheet_thread_callout_label(&th.designation, th.left_hand);
        raw.push(RawThread {
            cx_mm,
            cy_mm,
            r_arc_mm,
            callout_base,
            is_internal: th.is_internal,
        });
    }

    let mut grouped = vec![false; raw.len()];
    let mut out: Vec<Option<SheetProjectedThreadSymbol>> = vec![None; raw.len()];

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
                format_sheet_clean_mm(pcd_3d)
            );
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
                    let (ax, ay, lx, ly, bar_end) = compute_sheet_bolt_circle_leader(
                        v,
                        [item.cx_mm, item.cy_mm],
                        item.r_arc_mm,
                        [ring_cx, ring_cy],
                        &grouped_label,
                        bounds,
                        (left_stack_top_y, right_stack_top_y),
                    );
                    out[k] = Some(SheetProjectedThreadSymbol {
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
                    out[k] = Some(SheetProjectedThreadSymbol {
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
        let max_x = (bounds.border.x_max - bar_w - 2.0).max(bounds.border.x_min + 4.0);
        let leader_x_mm = sheet_safe_clamp(
            item.cx_mm + item.r_arc_mm + 5.5 + spread,
            bounds.border.x_min + 3.0,
            max_x,
        );
        let leader_y_mm = sheet_safe_clamp(
            item.cy_mm - item.r_arc_mm - 4.0 - spread * 0.6,
            bounds.border.y_min + 13.0,
            bounds.border.y_max - 6.0,
        );
        out[k] = Some(SheetProjectedThreadSymbol {
            cx_mm: item.cx_mm,
            cy_mm: item.cy_mm,
            r_arc_mm: item.r_arc_mm,
            anchor_x_mm: ax,
            anchor_y_mm: ay,
            leader_x_mm,
            leader_y_mm,
            leader_bar_end_x_mm: (leader_x_mm + bar_w).min(bounds.border.x_max - 2.0),
            callout: Some(item.callout_base.clone()),
        });
    }

    out.into_iter().flatten().collect()
}

fn projected_sheet_smooth_bolt_circles_for_view(
    v: &hainbuch_core::drawing::DrawingViewSheet,
    hole_table: &[hainbuch_core::drawing::HoleTableEntry],
    broken_views: &[BrokenViewSpec],
    bounds: &hainbuch_core::drawing::DrawingLayoutBounds,
    left_stack_top_y: f64,
    right_stack_top_y: f64,
) -> Vec<SheetProjectedBoltCircleCallout> {
    if sheet_orthogonal_view_frame(&v.name).is_none() {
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
            let (u, w) = sheet_remap_uv_for_broken_view(&v.name, h.x_mm, h.y_mm, broken_views);
            let (cx_mm, cy_mm) = sheet_map_view_pt(v, u, w);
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
                format_sheet_clean_mm(d_ref),
                format_sheet_clean_mm(pcd_3d)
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
            let (ax, ay, lx, ly, bar_end) = compute_sheet_bolt_circle_leader(
                v,
                [rep.cx_mm, rep.cy_mm],
                rep.r_sheet,
                [ring_cx, ring_cy],
                &label,
                bounds,
                (left_stack_top_y, right_stack_top_y),
            );
            callouts.push(SheetProjectedBoltCircleCallout {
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

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::drawing::generate_drawing;
    use hainbuch_core::PartDocument;

    #[test]
    fn wyiswyg_sheet_hit_test_and_hlr_snap_work_accurately() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("sample flange solid");
        let mut cfg = DrawingDocument::default();
        cfg.manual_dimensions.push(ManualDimension {
            id: 7,
            kind: ManualDimensionKind::Linear,
            x1_mm: 50.0,
            y1_mm: 50.0,
            x2_mm: 90.0,
            y2_mm: 50.0,
            text_x_mm: 70.0,
            text_y_mm: 44.0,
            value_text: "40.0".into(),
            tolerance_fit: String::new(),
            tnp_face_key: None,
            associative: None,
            orphaned: false,
        });
        cfg.datum_tags.push(DatumTag {
            letter: "A".into(),
            x_mm: 140.0,
            y_mm: 75.0,
            ..Default::default()
        });
        cfg.weld_symbols.push(WeldSymbolCallout {
            kind: WeldSymbolKind::Fillet,
            size_mm: 4.0,
            size_prefix: "a".into(),
            length_mm: None,
            all_around: true,
            field_weld: false,
            other_side: false,
            process_iso4063: "135".into(),
            arrow_x_mm: 180.0,
            arrow_y_mm: 90.0,
            ref_x_mm: 195.0,
            ref_y_mm: 80.0,
        });
        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );

        assert_eq!(
            hit_test_sheet_target([71.0, 45.0], &cfg, &drw),
            Some(SheetDragTarget::DimensionText(7))
        );
        assert_eq!(
            hit_test_sheet_target([141.0, 74.0], &cfg, &drw),
            Some(SheetDragTarget::Datum(0))
        );
        assert_eq!(
            hit_test_sheet_target([196.0, 81.0], &cfg, &drw),
            Some(SheetDragTarget::Weld(0))
        );
        // Verify HLR/centerline snap finds exact vertex/center near first centerline
        if let Some(cl0) = drw.centerlines.first() {
            let snapped =
                snap_sheet_to_hlr_or_centerline([cl0.cx_mm + 1.2, cl0.cy_mm - 0.8], &drw, 5.0)
                    .expect("snap to centerline");
            assert!((snapped[0] - cl0.cx_mm).hypot(snapped[1] - cl0.cy_mm) < 1e-6);
        }
    }

    #[test]
    fn detail_view_dimension_scale_manual_angle_deg_and_multi_sheet_switcher_work() {
        use hainbuch_core::drawing::{
            DetailViewSpec, DrawingSheetSpec, SheetOrientation, SheetSize,
        };

        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("sample flange solid");

        let mut cfg = DrawingDocument::default();
        cfg.detail_views.push(DetailViewSpec {
            label: "A".into(),
            source_view: "front".into(),
            center_u_mm: 0.0,
            center_v_mm: 0.0,
            radius_mm: 15.0,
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
        let base_scale = drw.views[0].scale;

        // 1. DetailView dimension scale = base_scale * zoom_scale (3.0x)
        let det_circles = resolve_sheet_detail_circles(&cfg, &drw);
        assert_eq!(det_circles.len(), 1);
        let dc = &det_circles[0];
        let eff_scale = resolve_dimension_view_scale(
            [dc.det_cx - 2.0, dc.det_cy],
            [dc.det_cx + 2.0, dc.det_cy],
            &cfg,
            &drw,
        );
        assert!(
            (eff_scale - base_scale * 3.0).abs() < 1e-6,
            "DetailView scale should be base_scale * 3.0, got {eff_scale} vs {}",
            base_scale * 3.0
        );

        // Standard front view scale = v.scale
        let front_c = drw.views[0].center_mm;
        let std_scale = resolve_dimension_view_scale(
            [front_c[0] - 5.0, front_c[1]],
            [front_c[0] + 5.0, front_c[1]],
            &cfg,
            &drw,
        );
        assert!((std_scale - base_scale).abs() < 1e-6);

        // 2. Angle dimension computes degrees (`45.0`) instead of linear mm
        let ang_45 = compute_manual_angle_deg([10.0, 50.0], [30.0, 30.0], &drw);
        assert!(
            (ang_45 - 45.0).abs() < 1e-4,
            "45-deg diagonal on sheet must yield 45.0 deg, got {ang_45}"
        );

        // 3. Multi-sheet switcher moves chosen sheet to active index 0 while preserving all sheets
        cfg.sheets = vec![
            DrawingSheetSpec {
                sheet_number: 1,
                title: "Blatt 1".into(),
                size: SheetSize::A4Landscape,
                orientation: SheetOrientation::Landscape,
                scale: 1.0,
            },
            DrawingSheetSpec {
                sheet_number: 2,
                title: "Blatt 2".into(),
                size: SheetSize::A3Landscape,
                orientation: SheetOrientation::Landscape,
                scale: 1.0,
            },
        ];
        assert_eq!(cfg.active_sheet_number(), 1);
        assert!(switch_active_drawing_sheet(&mut cfg, 2));
        assert_eq!(cfg.active_sheet_number(), 2);
        assert_eq!(cfg.sheets.len(), 2);
        assert_eq!(cfg.sheet_size, SheetSize::A3Landscape);
        assert!(switch_active_drawing_sheet(&mut cfg, 1));
        assert_eq!(cfg.active_sheet_number(), 1);
    }

    #[test]
    fn drawing_sheet_auto_fits_viewport_never_tiny_never_clipped_at_1024_1280_1480_light_and_dark()
    {
        use crate::ui::theme::{apply_hainbuch_theme_mode, ThemeMode};

        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        assert!(out.solid.is_some());

        for mode in [ThemeMode::Light, ThemeMode::Dark] {
            for (w, h) in [(1024.0_f32, 640.0_f32), (1280.0, 720.0), (1480.0, 920.0)] {
                let ctx = egui::Context::default();
                apply_hainbuch_theme_mode(&ctx, mode);
                let mut state = DrawingWorkspaceState::default();
                let mut toast = String::new();
                let raw = egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h))),
                    ..Default::default()
                };
                for _ in 0..2 {
                    let _ = ctx.run(raw.clone(), |ctx| {
                        egui::CentralPanel::default().show(ctx, |ui| {
                            let _ = ui_drawing(
                                &mut state,
                                ui,
                                &doc,
                                out.solid.as_ref(),
                                false,
                                &out.mesh,
                                1,
                                &out.mass_props,
                                out.mass_grams,
                                None,
                                None,
                                None,
                                false,
                                None,
                                &mut toast,
                            );
                        });
                    });
                }

                let vp = state
                    .last_viewport_rect
                    .unwrap_or_else(|| panic!("Missing viewport rect at {w}x{h} ({mode:?})"));
                let sheet = state
                    .last_rendered_sheet_rect
                    .unwrap_or_else(|| panic!("Missing sheet rect at {w}x{h} ({mode:?})"));

                // 1. Sheet must NEVER be tiny: covers >= 55% of BOTH available viewport width and height!
                let cov_w = sheet.width() / vp.width().max(1.0);
                let cov_h = sheet.height() / vp.height().max(1.0);
                assert!(
                    cov_w >= 0.55 && cov_h >= 0.55,
                    "ISO sheet too small at {w}x{h} ({mode:?}): sheet={sheet:?}, vp={vp:?} (cov_w={cov_w:.2}, cov_h={cov_h:.2})"
                );

                // 2. Sheet must stay STRICTLY inside viewport clip rect (zero clipping!)
                assert!(
                    sheet.left() >= vp.left() - 0.5
                        && sheet.right() <= vp.right() + 0.5
                        && sheet.top() >= vp.top() - 0.5
                        && sheet.bottom() <= vp.bottom() + 0.5,
                    "ISO sheet clipped at {w}x{h} ({mode:?}): sheet={sheet:?} outside vp={vp:?}"
                );

                // 3. Sheet stays inside overall window bounds as well
                assert!(
                    sheet.right() <= w + 0.5 && sheet.bottom() <= h + 0.5,
                    "ISO sheet extends past window {w}x{h}: {sheet:?}"
                );

                // 4. Switching orientation resets zoom cleanly and keeps zero clipping
                state.sheet_zoom = 1.8;
                state.drawing_cfg.orientation = SheetOrientation::Portrait;
                state.sheet_zoom = 1.0;
                let (scale_p, sz_p) = compute_sheet_fit_size(vp.size(), 210.0, 297.0, 1.0);
                assert!(scale_p > 0.1 && sz_p.x <= vp.width() && sz_p.y <= vp.height());
            }
        }
    }

    #[test]
    fn c19c7_bug15_drawing_today_date_layout_gdt_no_overlap_and_title_block_unclipped() {
        fn collect_texts_and_rects(out: &egui::FullOutput) -> Vec<(String, Rect)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = ts.galley.rect.translate(ts.pos.to_vec2());
                        acc.push((ts.galley.text().to_string(), rect));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        let mut state = DrawingWorkspaceState::default();
        assert_ne!(
            state.drw_date_iso, "2026-12-15",
            "drw_date_iso must NEVER be hardcoded '2026-12-15', must use today's current date!"
        );
        assert_eq!(
            state.drw_date_iso.len(),
            10,
            "drw_date_iso must be YYYY-MM-DD, got {}",
            state.drw_date_iso
        );

        let flange_path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/spannflansch_dn110.hcad");
        let doc = if flange_path.is_file() {
            let raw = std::fs::read_to_string(&flange_path).expect("read dn110");
            serde_json::from_str::<PartDocument>(&raw).expect("parse dn110")
        } else {
            PartDocument::sample_hainbuch_flange()
        };
        let out_part = doc.rebuild(0.35);
        assert!(out_part.solid.is_some());

        // Add 3 GD&T callouts to verify zero overlap with views or title block
        state.drawing_cfg.gdt_callouts = vec![
            GdtCallout {
                symbol: GdtSymbol::Flatness,
                tolerance_mm: 0.010,
                datum: String::new(),
                note: "Planflaeche A".into(),
                ..Default::default()
            },
            GdtCallout {
                symbol: GdtSymbol::Perpendicularity,
                tolerance_mm: 0.020,
                datum: "A".into(),
                note: "Spannnabe".into(),
                ..Default::default()
            },
            GdtCallout {
                symbol: GdtSymbol::Runout,
                tolerance_mm: 0.015,
                datum: "A".into(),
                note: "Aussendurchmesser".into(),
                ..Default::default()
            },
        ];

        let ctx = egui::Context::default();
        let mut toast = String::new();
        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0))),
            ..Default::default()
        };
        let mut frame_out = Default::default();
        for _ in 0..2 {
            frame_out = ctx.run(raw.clone(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = ui_drawing(
                        &mut state,
                        ui,
                        &doc,
                        out_part.solid.as_ref(),
                        false,
                        &out_part.mesh,
                        1,
                        &out_part.mass_props,
                        out_part.mass_grams,
                        None,
                        None,
                        None,
                        false,
                        None,
                        &mut toast,
                    );
                });
            });
        }

        let sheet = state.last_rendered_sheet_rect.expect("sheet rect");
        let texts = collect_texts_and_rects(&frame_out);
        let sheet_texts: Vec<&(String, Rect)> = texts
            .iter()
            .filter(|(_, r)| {
                r.left() >= sheet.left() - 2.0
                    && r.left() <= sheet.right()
                    && r.top() >= sheet.top() - 2.0
                    && r.top() <= sheet.bottom()
            })
            .collect();

        // 1. Title block texts (containing HAINBUCH or Werkstoff) must exist on sheet AND NOT clip past right/bottom edge!
        let mut saw_tb_header = false;
        let mut saw_tb_material = false;
        for (txt, rect) in &sheet_texts {
            if txt.contains("HAINBUCH") {
                saw_tb_header = true;
                assert!(
                    rect.right() <= sheet.right() - 2.0 && rect.bottom() <= sheet.bottom() - 2.0,
                    "Title block text '{txt}' clipped past right/bottom sheet edge: rect={rect:?}, sheet={sheet:?}"
                );
            }
            if txt.contains("Werkstoff:") {
                saw_tb_material = true;
                assert!(
                    rect.right() <= sheet.right() - 2.0 && rect.bottom() <= sheet.bottom() - 2.0,
                    "Title block text '{txt}' clipped past right/bottom sheet edge: rect={rect:?}, sheet={sheet:?}"
                );
            }
        }
        assert!(
            saw_tb_header && saw_tb_material,
            "Expected both HAINBUCH header and Werkstoff line in title block on sheet, got: {sheet_texts:?}"
        );

        // 2. GD&T callout texts must NOT overlap view labels/auto-dimensions or title block!
        let gdt_texts: Vec<&(String, Rect)> = sheet_texts
            .iter()
            .copied()
            .filter(|(t, _)| {
                matches!(
                    t.as_str(),
                    "FLAT" | "PERP" | "RUNOUT" | "Planflaeche A" | "Spannnabe"
                )
            })
            .collect();
        assert!(
            !gdt_texts.is_empty(),
            "Expected GD&T frames painted on sheet"
        );
        let view_ref_texts: Vec<&(String, Rect)> = sheet_texts
            .iter()
            .copied()
            .filter(|(t, _)| {
                t.contains("DRAUFSICHT")
                    || t.contains("VORDERANSICHT")
                    || t.contains("SCHNITT")
                    || t.contains("(REF)")
                    || t.contains("HAINBUCH")
                    || t.contains("Werkstoff:")
            })
            .collect();
        for (gt, gr) in &gdt_texts {
            for (vt, vr) in &view_ref_texts {
                let inter = gr.intersect(*vr);
                let ow = (inter.max.x - inter.min.x).max(0.0);
                let oh = (inter.max.y - inter.min.y).max(0.0);
                assert!(
                    ow <= 0.5 || oh <= 0.5,
                    "GD&T text '{gt}' ({gr:?}) overlaps view/title-block text '{vt}' ({vr:?})"
                );
            }
        }
    }

    #[test]
    fn c19c8_desktop_drawing_hole_table_visible_by_default_and_thread_labels_unclipped() {
        fn collect_texts_and_rects(out: &egui::FullOutput) -> Vec<(String, Rect)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = ts.galley.rect.translate(ts.pos.to_vec2());
                        acc.push((ts.galley.text().to_string(), rect));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        // 0. Default DrawingWorkspaceState MUST inherit show_hole_table == true!
        let default_state = DrawingWorkspaceState::default();
        assert!(
            default_state.drawing_cfg.show_hole_table,
            "DrawingWorkspaceState::default() must inherit show_hole_table == true"
        );

        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 720.0))),
            ..Default::default()
        };

        // Case A: Threaded DN110 flange (`6× M12x1.5` authoritative bolt circle)
        let threaded_doc = PartDocument::sample_hainbuch_flange_threaded("M12x1.5", false)
            .expect("threaded dn110");
        let threaded_out = threaded_doc.rebuild(0.30);
        assert!(threaded_out.solid.is_some());
        assert_eq!(threaded_out.authoritative_threads().len(), 6);

        let ctx_t = egui::Context::default();
        let mut state_t = DrawingWorkspaceState::default();
        let mut toast_t = String::new();
        let mut out_t = Default::default();
        for _ in 0..2 {
            out_t = ctx_t.run(raw.clone(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = ui_drawing(
                        &mut state_t,
                        ui,
                        &threaded_doc,
                        threaded_out.solid.as_ref(),
                        false,
                        &threaded_out.mesh,
                        1,
                        &threaded_out.mass_props,
                        threaded_out.mass_grams,
                        None,
                        None,
                        None,
                        false,
                        None,
                        &mut toast_t,
                    );
                });
            });
        }
        assert!(state_t.drawing_cfg.show_hole_table);
        let sheet_t = state_t
            .last_rendered_sheet_rect
            .expect("threaded sheet rect");
        let all_texts_t = collect_texts_and_rects(&out_t);
        assert!(
            all_texts_t
                .iter()
                .any(|(t, _)| t.contains("Bohrungstabelle (DIN)")),
            "Toolbar checkbox 'Bohrungstabelle (DIN)' must be rendered"
        );
        let sheet_texts_t: Vec<&(String, Rect)> = all_texts_t
            .iter()
            .filter(|(_, r)| {
                r.left() >= sheet_t.left() - 2.0
                    && r.left() <= sheet_t.right()
                    && r.top() >= sheet_t.top() - 2.0
                    && r.top() <= sheet_t.bottom()
            })
            .collect();

        // BOHRUNGSTABELLE header + M12×1.5 rows + grouped `6× M12×1.5 (TK Ø88)` label painted unclipped on sheet!
        let mut saw_ht_hdr = false;
        let mut saw_ht_m12_row = false;
        let mut saw_grouped_m12 = false;
        for (txt, r) in &sheet_texts_t {
            if txt.contains("BOHRUNGSTABELLE") {
                saw_ht_hdr = true;
                assert!(
                    r.right() <= sheet_t.right() - 1.0 && r.bottom() <= sheet_t.bottom() - 1.0,
                    "BOHRUNGSTABELLE clipped: {r:?} vs {sheet_t:?}"
                );
            }
            if txt.contains("M12×1.5") && txt.contains("Ø10.5") {
                saw_ht_m12_row = true;
                assert!(
                    r.right() <= sheet_t.right() - 1.0 && r.bottom() <= sheet_t.bottom() - 1.0,
                    "Hole table row '{txt}' clipped: {r:?} vs {sheet_t:?}"
                );
            }
            if txt.contains("6× M12×1.5 (TK Ø88)") {
                saw_grouped_m12 = true;
                assert!(
                    r.right() <= sheet_t.right() - 1.0 && r.bottom() <= sheet_t.bottom() - 1.0,
                    "Grouped thread callout '{txt}' clipped: {r:?} vs {sheet_t:?}"
                );
            }
        }
        assert!(
            saw_ht_hdr && saw_ht_m12_row && saw_grouped_m12,
            "Expected BOHRUNGSTABELLE, M12×1.5 hole row, and grouped '6× M12×1.5 (TK Ø88)' callout on sheet; got: {sheet_texts_t:?}"
        );

        // Verify zero overlap between hole-table/title-block/grouped-callout rects
        let drw_t = state_t.drawing_out.as_ref().expect("threaded drawing_out");
        let bounds_t = hainbuch_core::drawing::compute_drawing_layout_bounds(drw_t);
        let ht_sr_t = bounds_t.hole_table.expect("hole_table layout rect");
        assert!(ht_sr_t.is_inside(bounds_t.border));
        assert!(!ht_sr_t.overlaps(bounds_t.title_block));
        for (vname, vrect) in &bounds_t.views {
            assert!(
                !ht_sr_t.overlaps(*vrect),
                "Threaded flange hole_table {ht_sr_t:?} overlaps view '{vname}' {vrect:?}"
            );
        }

        // Case B: Smooth DN110 flange (`0` authoritative threads -> `6× Ø10.5 (TK Ø88)`, ZERO false M12!)
        let smooth_doc = PartDocument::sample_hainbuch_flange();
        let smooth_out = smooth_doc.rebuild(0.30);
        assert!(smooth_out.solid.is_some());
        assert_eq!(smooth_out.authoritative_threads().len(), 0);

        let ctx_s = egui::Context::default();
        let mut state_s = DrawingWorkspaceState::default();
        let mut toast_s = String::new();
        let mut out_s = Default::default();
        for _ in 0..2 {
            out_s = ctx_s.run(raw.clone(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = ui_drawing(
                        &mut state_s,
                        ui,
                        &smooth_doc,
                        smooth_out.solid.as_ref(),
                        false,
                        &smooth_out.mesh,
                        1,
                        &smooth_out.mass_props,
                        smooth_out.mass_grams,
                        None,
                        None,
                        None,
                        false,
                        None,
                        &mut toast_s,
                    );
                });
            });
        }
        let sheet_s = state_s.last_rendered_sheet_rect.expect("smooth sheet rect");
        let sheet_texts_s: Vec<(String, Rect)> = collect_texts_and_rects(&out_s)
            .into_iter()
            .filter(|(_, r)| {
                r.left() >= sheet_s.left() - 2.0
                    && r.left() <= sheet_s.right()
                    && r.top() >= sheet_s.top() - 2.0
                    && r.top() <= sheet_s.bottom()
            })
            .collect();
        assert!(
            sheet_texts_s
                .iter()
                .any(|(t, r)| t.contains("BOHRUNGSTABELLE")
                    && r.right() <= sheet_s.right() - 1.0
                    && r.bottom() <= sheet_s.bottom() - 1.0),
            "Smooth flange must show unclipped BOHRUNGSTABELLE by default: {sheet_texts_s:?}"
        );
        assert!(
            sheet_texts_s
                .iter()
                .any(|(t, r)| t.contains("6× Ø10.5 (TK Ø88)")
                    && r.right() <= sheet_s.right() - 1.0
                    && r.bottom() <= sheet_s.bottom() - 1.0),
            "Smooth flange must show unclipped '6× Ø10.5 (TK Ø88)' callout: {sheet_texts_s:?}"
        );
        assert!(
            !sheet_texts_s
                .iter()
                .any(|(t, _)| t.contains("M12×") || t.contains("M12x")),
            "Smooth flange sheet must NEVER fabricate M12 thread labels: {sheet_texts_s:?}"
        );
    }

    #[test]
    fn c19c9_bug5_drawing_defaults_a3_large_unclipped_and_uses_local_date() {
        use crate::ui::theme::{apply_hainbuch_theme_mode, ThemeMode};

        fn collect_texts_and_rects(out: &egui::FullOutput) -> Vec<(String, Rect, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect, Color32)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = ts.galley.rect.translate(ts.pos.to_vec2());
                        let col = ts
                            .galley
                            .job
                            .sections
                            .first()
                            .map(|s| s.format.color)
                            .unwrap_or(ts.fallback_color);
                        acc.push((ts.galley.text().to_string(), rect, col));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        let today = current_local_date_iso();

        // 1. Default DrawingWorkspaceState uses A3Landscape, show_inspector == false, and local date
        let def_state = DrawingWorkspaceState::default();
        assert_eq!(def_state.drawing_cfg.sheet_size, SheetSize::A3Landscape);
        assert!(
            !def_state.show_inspector,
            "DrawingWorkspaceState::default() must collapse inspector by default for full sheet width"
        );
        assert_eq!(def_state.drawing_cfg.date_iso, today);
        assert_eq!(def_state.drw_date_iso, today);

        // 2. Midnight rollover refreshes untouched auto date, while preserving custom & saved dates
        let mut rollover_state = DrawingWorkspaceState {
            auto_date_iso_snapshot: "2026-12-31".into(),
            drw_date_iso: "2026-12-31".into(),
            ..DrawingWorkspaceState::default()
        };
        rollover_state.drawing_cfg.date_iso = "2026-12-31".into();
        rollover_state.refresh_auto_local_date_if_unmodified();
        assert_eq!(
            rollover_state.drawing_cfg.date_iso, today,
            "Fresh drawing must refresh untouched auto date across midnight"
        );
        assert_eq!(rollover_state.drw_date_iso, today);

        // Saved .hcdrw custom date is preserved verbatim
        let saved_cfg = DrawingDocument {
            date_iso: "2025-07-14".into(),
            ..DrawingDocument::default()
        };
        rollover_state.load_saved_drawing_cfg(saved_cfg);
        rollover_state.refresh_auto_local_date_if_unmodified();
        assert_eq!(
            rollover_state.drawing_cfg.date_iso, "2025-07-14",
            "Saved .hcdrw custom date must be preserved"
        );
        assert_eq!(rollover_state.drw_date_iso, "2025-07-14");

        // 3. Render real DN110 flange at 1280x800, 1024x768, and 900x700 (both Light & Dark!)
        let flange_path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/spannflansch_dn110.hcad");
        let doc = if flange_path.is_file() {
            let raw = std::fs::read_to_string(&flange_path).expect("read dn110");
            serde_json::from_str::<PartDocument>(&raw).expect("parse dn110")
        } else {
            PartDocument::sample_hainbuch_flange()
        };
        let out_part = doc.rebuild(0.35);
        assert!(out_part.solid.is_some());

        for mode in [ThemeMode::Light, ThemeMode::Dark] {
            for (w, h) in [
                (1280.0_f32, 800.0_f32),
                (1024.0_f32, 768.0_f32),
                (900.0_f32, 700.0_f32),
            ] {
                let ctx = egui::Context::default();
                apply_hainbuch_theme_mode(&ctx, mode);
                let mut state = DrawingWorkspaceState::default();
                let mut toast = String::new();
                let raw = egui::RawInput {
                    screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(w, h))),
                    ..Default::default()
                };
                let mut frame_out = Default::default();
                for _ in 0..2 {
                    frame_out = ctx.run(raw.clone(), |ctx| {
                        egui::CentralPanel::default().show(ctx, |ui| {
                            let _ = ui_drawing(
                                &mut state,
                                ui,
                                &doc,
                                out_part.solid.as_ref(),
                                false,
                                &out_part.mesh,
                                1,
                                &out_part.mass_props,
                                out_part.mass_grams,
                                None,
                                None,
                                None,
                                false,
                                None,
                                &mut toast,
                            );
                        });
                    });
                }

                let drw = state.drawing_out.as_ref().expect("drawing_out");
                assert_eq!(
                    drw.scale_label, "1:1",
                    "DN110 on default A3Landscape with BOHRUNGSTABELLE must render at crisp 1:1 scale (got {})",
                    drw.scale_label
                );

                let vp = state.last_viewport_rect.expect("vp_rect");
                let rect = state.last_rendered_sheet_rect.expect("sheet_rect");
                assert!(
                    rect.min.x >= vp.min.x - 0.5
                        && rect.max.x <= vp.max.x + 0.5
                        && rect.min.y >= vp.min.y - 0.5
                        && rect.max.y <= vp.max.y + 0.5,
                    "Sheet clipped at {w}x{h} ({mode:?}): rect={rect:?}, vp={vp:?}"
                );
                let fill_x = rect.width() / vp.width().max(1.0);
                let fill_y = rect.height() / vp.height().max(1.0);
                let limiting_fill = fill_x.max(fill_y);
                assert!(
                    limiting_fill >= 0.88,
                    "Sheet must fill >= 88% of limiting viewport axis at {w}x{h} ({mode:?}): fill_x={fill_x:.3}, fill_y={fill_y:.3}"
                );

                // Compute Title Block pixel rect and verify line1, line2 (with exact local date),
                // and line3 are painted inside the title block box without clipping or truncation!
                let bounds = hainbuch_core::drawing::compute_drawing_layout_bounds(drw);
                let tb_sr = bounds.title_block;
                let tb_px = Rect::from_min_max(
                    Pos2::new(
                        rect.min.x + (tb_sr.x_min / drw.sheet_width_mm) as f32 * rect.width(),
                        rect.min.y + (tb_sr.y_min / drw.sheet_height_mm) as f32 * rect.height(),
                    ),
                    Pos2::new(
                        rect.min.x + (tb_sr.x_max / drw.sheet_width_mm) as f32 * rect.width(),
                        rect.min.y + (tb_sr.y_max / drw.sheet_height_mm) as f32 * rect.height(),
                    ),
                );
                let texts = collect_texts_and_rects(&frame_out);
                assert!(
                    texts.iter().any(|(t, _, _)| t == "Inspektor"),
                    "Top bar must display clear 'Inspektor' toggle button at {w}x{h}"
                );
                let mut saw_line1 = false;
                let mut saw_line2_date = false;
                let mut saw_line3_mat = false;
                for (t, r, col) in &texts {
                    let on_sheet = r.center().x >= rect.min.x
                        && r.center().x <= rect.max.x
                        && r.center().y >= rect.min.y
                        && r.center().y <= rect.max.y;
                    if mode == ThemeMode::Dark && !on_sheet {
                        assert_ne!(
                            *col, CAD_NAVY,
                            "Dark mode Drawing chrome must NEVER paint CAD_NAVY text: '{t}'"
                        );
                    }
                    if on_sheet && tb_px.contains(r.center()) {
                        assert!(
                            r.right() <= tb_px.right() + 0.5 && r.bottom() <= tb_px.bottom() + 0.5,
                            "Title block text '{t}' clipped at {w}x{h} ({mode:?}): r={r:?}, tb={tb_px:?}"
                        );
                        if t.contains("HAINBUCH |") {
                            saw_line1 = true;
                        }
                        if t.contains(&today) && t.contains("M 1:1") {
                            saw_line2_date = true;
                        }
                        if t.contains("Werkstoff:") && t.contains("Masse:") {
                            saw_line3_mat = true;
                        }
                    }
                }
                assert!(
                    saw_line1 && saw_line2_date && saw_line3_mat,
                    "Title block missing unclipped line1/line2(date={today})/line3 at {w}x{h} ({mode:?}): tb={tb_px:?}, texts={texts:?}"
                );
            }
        }
    }

    #[test]
    fn c19c11_bug3_and_bug6_spindelflansch_a3_1to2_compact_hole_table_and_non_contradictory_release(
    ) {
        use crate::ui::theme::{apply_hainbuch_theme_mode, ThemeMode};
        use hainbuch_core::verify::{verify_part_engineering, EngineeringSpec};

        fn collect_texts_and_rects(out: &egui::FullOutput) -> Vec<(String, Rect, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect, Color32)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = ts.galley.rect.translate(ts.pos.to_vec2());
                        let col = ts
                            .galley
                            .job
                            .sections
                            .first()
                            .map(|s| s.format.color)
                            .unwrap_or(ts.fallback_color);
                        acc.push((ts.galley.text().to_string(), rect, col));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        let spindel_path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/spindelflansch_ap140_evo_serie.hcad");
        let doc = PartDocument::load_from_file(&spindel_path)
            .expect("load spindelflansch_ap140_evo_serie.hcad");
        let out_part = doc.rebuild(0.25);
        assert!(
            !out_part.has_errors() && out_part.solid.is_some(),
            "Spindelflansch rebuild failed: {:?}",
            out_part.diagnostics
        );

        let raw = egui::RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(1280.0, 800.0))),
            ..Default::default()
        };

        // 1. Default A3 Desktop Drawing Workspace (Light & Dark): scale == "1:2" (NEVER "1:10"),
        //    46 holes intact, compact WYSIWYG hole table unclipped, and non-contradictory ENTWURF wording.
        for mode in [ThemeMode::Light, ThemeMode::Dark] {
            let ctx = egui::Context::default();
            apply_hainbuch_theme_mode(&ctx, mode);
            let mut state = DrawingWorkspaceState::default();
            assert_eq!(state.drawing_cfg.sheet_size, SheetSize::A3Landscape);
            let mut toast = String::new();
            let mut frame_out = Default::default();
            for _ in 0..2 {
                frame_out = ctx.run(raw.clone(), |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        let _ = ui_drawing(
                            &mut state,
                            ui,
                            &doc,
                            out_part.solid.as_ref(),
                            false,
                            &out_part.mesh,
                            1,
                            &out_part.mass_props,
                            out_part.mass_grams,
                            Some(&out_part.tnp_registry),
                            None,
                            None,
                            false,
                            None,
                            &mut toast,
                        );
                    });
                });
            }

            let drw = state
                .drawing_out
                .as_ref()
                .expect("spindelflansch drawing_out");
            assert_eq!(
                drw.scale_label, "1:2",
                "Spindelflansch on default A3 must render at 1:2 (NEVER tiny 1:10), got {}",
                drw.scale_label
            );
            assert!(drw.scale >= 0.5, "scale={} < 0.5", drw.scale);
            assert_eq!(
                drw.hole_table.len(),
                46,
                "All 46 Spindelflansch holes must remain intact in drw.hole_table"
            );

            let texts = collect_texts_and_rects(&frame_out);
            assert!(
                texts.iter().any(|(t, _, _)| t.contains("BOHRUNGSTABELLE (KOMPAKT")),
                "Dense 46-hole Spindelflansch sheet must render compact WYSIWYG hole table ({mode:?}): {texts:?}"
            );
            assert!(
                texts.iter().any(|(t, _, _)| t.contains("ENTWURF")
                    && t.contains("Zeichnungsfreigabe")
                    && t.contains("CAD-Pruefung")),
                "Unapproved draft must clearly explain ENTWURF vs CAD-Pruefung / Zeichnungsfreigabe ({mode:?}): {texts:?}"
            );
            assert!(
                !texts
                    .iter()
                    .any(|(t, _, _)| t.contains("ENTWURF / UNVERIFIZIERT")),
                "Desktop Drawing workspace must not show unexplained 'ENTWURF / UNVERIFIZIERT' contradiction ({mode:?})"
            );
        }

        // 2. After green Engineering Verification (CAD-Pruefung OK, drawing_release_allowed=true):
        //    Drawing workspace keeps exact PASS banner AND explicitly clarifies ENTWURF — noch keine formale Zeichnungsfreigabe!
        let ctx = egui::Context::default();
        apply_hainbuch_theme_mode(&ctx, ThemeMode::Light);
        let mut state = DrawingWorkspaceState {
            show_inspector: true,
            ..DrawingWorkspaceState::default()
        };
        let ver_rep = verify_part_engineering(&doc, &EngineeringSpec::default(), 0.25);
        assert!(
            ver_rep.overall_verdict.is_pass() && ver_rep.drawing_release_allowed,
            "Spindelflansch baseline CAD verification must pass: {:?}",
            ver_rep.overall_verdict
        );
        state.engineering_verify_report = Some(ver_rep);
        let mut toast = String::new();
        let mut out_ver_draft = Default::default();
        for _ in 0..2 {
            out_ver_draft = ctx.run(raw.clone(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = ui_drawing(
                        &mut state,
                        ui,
                        &doc,
                        out_part.solid.as_ref(),
                        false,
                        &out_part.mesh,
                        1,
                        &out_part.mass_props,
                        out_part.mass_grams,
                        Some(&out_part.tnp_registry),
                        None,
                        None,
                        false,
                        None,
                        &mut toast,
                    );
                });
            });
        }
        let ver_draft_texts = collect_texts_and_rects(&out_ver_draft);
        assert!(
            ver_draft_texts.iter().any(|(t, _, _)| {
                t.contains("ENGINEERING-VERIFIKATION: PASS | drawing_release_allowed=true")
            }),
            "Green Engineering Verification PASS banner must remain intact: {ver_draft_texts:?}"
        );
        assert!(
            ver_draft_texts.iter().any(|(t, _, _)| {
                t.contains("CAD-Pruefung OK")
                    && t.contains("ENTWURF — noch keine formale Zeichnungsfreigabe")
            }),
            "When CAD verification passed but formal sign-off is pending, Drawing must show explicit 'CAD-Pruefung OK' + 'ENTWURF — noch keine formale Zeichnungsfreigabe': {ver_draft_texts:?}"
        );

        // 3. After formal SHA-256 manufacturing drawing sign-off -> flips cleanly to FREIGEGEBEN!
        let live_id = state.last_live_identity.clone().expect("live_identity");
        state
            .drawing_cfg
            .approve_for_manufacturing_with_identity(
                "Pruefer_19C11",
                &current_local_date_iso(),
                "Freigabe C19C11",
                DrawingApprovalChecklist {
                    dimensions_verified: true,
                    tolerances_verified: true,
                    material_verified: true,
                },
                &live_id,
            )
            .expect("formal approval must succeed");
        regenerate_drawing_for_state(
            &mut state,
            &doc,
            out_part.solid.as_ref(),
            &out_part.mesh,
            1,
            &out_part.mass_props,
            out_part.mass_grams,
            Some(&out_part.tnp_registry),
        )
        .expect("regen approved drawing");

        let out_approved = ctx.run(raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = ui_drawing(
                    &mut state,
                    ui,
                    &doc,
                    out_part.solid.as_ref(),
                    false,
                    &out_part.mesh,
                    1,
                    &out_part.mass_props,
                    out_part.mass_grams,
                    Some(&out_part.tnp_registry),
                    None,
                    None,
                    false,
                    None,
                    &mut toast,
                );
            });
        });
        let approved_texts = collect_texts_and_rects(&out_approved);
        assert!(
            approved_texts
                .iter()
                .any(|(t, _, _)| t.contains("FREIGEGEBEN")),
            "Approved drawing must display FREIGEGEBEN: {approved_texts:?}"
        );
        assert!(
            !approved_texts
                .iter()
                .any(|(t, _, _)| t.contains("ENTWURF — noch keine formale Zeichnungsfreigabe")),
            "Approved drawing must not retain unapproved ENTWURF banner: {approved_texts:?}"
        );
    }
}
