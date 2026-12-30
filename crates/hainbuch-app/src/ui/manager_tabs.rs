//! Unified Hainbuch CAD Left 4-Tab Manager Panel:
//! - Tab 1 (`Baum`): FeatureManager Design Tree (delegates to `draw_feature_manager_contents`)
//! - Tab 2 (`Eigensch.`): PropertyManager (delegates to `draw_property_manager_contents`)
//! - Tab 3 (`Konfig.`): ConfigurationManager (activate, create, duplicate, delete, CSV import/export)
//! - Tab 4 (`DimXpert`): DimXpert / ISO Toleranz-Manager (ISO 2768-mK, threads, Datums A/B/C, GD&T)

use crate::commands::PendingFeatureCmd;
use crate::document::DocumentController;
use crate::ui::feature_manager::{
    draw_feature_manager_contents_with_status, FeatureManagerState, FeatureTreeAction,
};
use crate::ui::icons::{draw_icon_chip, draw_inline_icon, paint_cad_icon, CadIcon};
use crate::ui::property_manager::{draw_property_manager_contents, PropertyAction};
use crate::ui::theme::{active_theme_tokens, CAD_BLUE};
use crate::ui::{LeftManagerTab, PanelVisibility};
use crate::viewport::{SectionViewManager, SelectionEngine};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::design_table::{
    DesignTableDiagnosticSeverity, DesignTableReplacePolicy, DesignTableRequestIdentity,
    StagedDesignTableBatch,
};
use hainbuch_core::drawing::{DatumTag, GdtCallout, GdtSymbol};
use hainbuch_core::metrology::{
    compute_tolerance_stackup, inspect_brep_metrology_adaptive_with_tnp, iso2768_angular_limit_deg,
    iso2768_chamfer_radius_limit_mm, iso2768_flatness_straightness_mm, iso2768_linear_limit_mm,
    iso2768_perpendicularity_mm, iso2768_runout_mm, iso2768_symmetry_mm, BrepMetrologyReport,
    GdtBindingMethod, Iso2768GeomClass, Iso2768LinearClass, MetrologyStatus, ToleranceChainLink,
};
use hainbuch_core::threads::ThreadDetectionSource;
use hainbuch_core::PartConfiguration;

/// All 12 supported ISO-GPS GD&T symbols in canonical display order.
pub const ALL_GDT_SYMBOLS: [GdtSymbol; 12] = GdtSymbol::ALL;

/// Persistent UI state for non-blocking Design-Table (CSV) staging, validation preview,
/// Frame-0 freshness invalidation, and explicit replace confirmation.
#[derive(Default)]
pub struct DesignTableUiState {
    pub source_label: Option<String>,
    pub staged_batch: Option<StagedDesignTableBatch>,
    pub captured_identity: Option<DesignTableRequestIdentity>,
    pub stale_reasons: Vec<String>,
    pub validation_running: bool,
    pub job_generation: u64,
    pub confirm_replace_existing: bool,
    pub last_error: Option<String>,
    pub last_discarded_notice: Option<String>,
}

impl std::fmt::Debug for DesignTableUiState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("DesignTableUiState")
            .field("source_label", &self.source_label)
            .field(
                "staged_batch_rows",
                &self.staged_batch.as_ref().map(|b| b.row_reports.len()),
            )
            .field(
                "staged_batch_all_valid",
                &self.staged_batch.as_ref().map(|b| b.all_valid),
            )
            .field("captured_identity", &self.captured_identity)
            .field("stale_reasons", &self.stale_reasons)
            .field("validation_running", &self.validation_running)
            .field("job_generation", &self.job_generation)
            .field("confirm_replace_existing", &self.confirm_replace_existing)
            .field("last_error", &self.last_error)
            .field("last_discarded_notice", &self.last_discarded_notice)
            .finish()
    }
}

impl DesignTableUiState {
    /// Returns `true` when the currently staged or in-flight Design Table has drifted from live
    /// document or B-Rep state.
    pub fn is_stale(&self) -> bool {
        !self.stale_reasons.is_empty()
    }

    /// Advances the monotonic validation generation counter and clears the running flag.
    pub fn bump_generation(&mut self) -> u64 {
        self.job_generation = self.job_generation.wrapping_add(1);
        self.validation_running = false;
        self.job_generation
    }

    /// Marks the start of a new non-blocking Design Table validation job and returns its monotonic
    /// generation token. Always resets explicit replacement confirmation so prior consent can never
    /// leak across imports.
    pub fn begin_validation(
        &mut self,
        source_label: impl Into<String>,
        identity: DesignTableRequestIdentity,
    ) -> u64 {
        self.job_generation = self.job_generation.wrapping_add(1);
        self.source_label = Some(source_label.into());
        self.staged_batch = None;
        self.captured_identity = Some(identity);
        self.stale_reasons.clear();
        self.validation_running = true;
        self.confirm_replace_existing = false;
        self.last_error = None;
        self.last_discarded_notice = None;
        self.job_generation
    }

    /// Installs a verified async validation batch for preview, resetting `confirm_replace_existing`
    /// so every replacement requires fresh explicit user confirmation.
    pub fn install_staged_batch(
        &mut self,
        source_label: Option<String>,
        identity: DesignTableRequestIdentity,
        batch: StagedDesignTableBatch,
    ) {
        self.validation_running = false;
        if let Some(lbl) = source_label {
            self.source_label = Some(lbl);
        }
        self.captured_identity = Some(identity);
        self.staged_batch = Some(batch);
        self.stale_reasons.clear();
        self.confirm_replace_existing = false;
        self.last_error = None;
        self.last_discarded_notice = None;
    }

    /// Records a cancellation notice and stops the running state without mutating the CAD document.
    pub fn mark_cancelled(&mut self, notice: impl Into<String>) {
        self.job_generation = self.job_generation.wrapping_add(1);
        self.validation_running = false;
        self.last_discarded_notice = Some(notice.into());
    }

    /// Discards any staged preview and errors with ZERO document mutation.
    pub fn discard_preview(&mut self) {
        self.source_label = None;
        self.staged_batch = None;
        self.captured_identity = None;
        self.stale_reasons.clear();
        self.validation_running = false;
        self.confirm_replace_existing = false;
        self.last_error = None;
        self.last_discarded_notice = None;
    }

    /// Pre-render Frame-0 freshness check against live `(doc, solid)`.
    ///
    /// Returns `true` when the staged or in-flight preview is stale (drift detected).
    pub fn sync_freshness(
        &mut self,
        doc: &hainbuch_core::PartDocument,
        solid: Option<&hainbuch_kernel::BrepSolid>,
    ) -> bool {
        let reference = self
            .staged_batch
            .as_ref()
            .map(|b| &b.request_identity)
            .or(self.captured_identity.as_ref());
        let Some(captured) = reference else {
            self.stale_reasons.clear();
            return false;
        };
        let mut reasons = captured.live_diff_reasons_de(doc, solid);
        if let (Some(batch), Some(cap)) =
            (self.staged_batch.as_ref(), self.captured_identity.as_ref())
        {
            if batch.request_identity != *cap {
                for r in cap.diff_reasons_de(&batch.request_identity) {
                    if !reasons.contains(&r) {
                        reasons.push(r);
                    }
                }
            }
        }
        self.stale_reasons = reasons;
        !self.stale_reasons.is_empty()
    }

    /// Fail-closed gate determining whether `"Gueltige Tabelle atomar uebernehmen (1 Undo)"` is
    /// permitted right now.
    pub fn can_commit(&self) -> Result<(), String> {
        if self.validation_running {
            return Err("Design-Tabellen-Validierung laeuft noch.".to_string());
        }
        let Some(ref batch) = self.staged_batch else {
            return Err("Keine gepruefte Design-Tabelle geladen.".to_string());
        };
        if !self.stale_reasons.is_empty() {
            return Err(format!(
                "Vorschau ist veraltet (STALE): {}",
                self.stale_reasons.join("; ")
            ));
        }
        if batch.cancelled {
            return Err("Design-Tabellen-Validierung wurde abgebrochen.".to_string());
        }
        if !batch.all_valid {
            return Err(format!(
                "Design-Tabelle enthaelt {} Fehler und kann nicht uebernommen werden.",
                batch.error_count().max(1)
            ));
        }
        if batch.requires_replace_confirmation() && !self.confirm_replace_existing {
            return Err(format!(
                "Ersetzen bestehender Konfigurationen ({}) muss explizit bestaetigt werden.",
                batch.existing_conflicts.join(", ")
            ));
        }
        Ok(())
    }
}

/// Inline UI state for the ConfigurationManager tab.
#[derive(Debug, Default)]
pub struct ConfigManagerState {
    pub new_config_name: String,
    pub design_table: DesignTableUiState,
}

/// Actions emitted by the ConfigurationManager tab (all mutations and I/O routed through `app.rs`).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConfigManagerAction {
    None,
    RequestActivate(String),
    RequestDuplicate(String),
    RequestDelete(String),
    RequestSaveNew(Option<String>),
    RequestExportCsv,
    RequestImportCsv,
    CancelDesignTableValidation,
    ConfirmCommitDesignTable,
    DiscardDesignTablePreview,
}

/// Single GD&T Form-/Lagetoleranz annotation attached to a part or face in DimXpert.
#[derive(Debug, Clone, PartialEq)]
pub struct DimXpertEntry {
    pub id: u32,
    pub symbol: GdtSymbol,
    pub tolerance_mm: f64,
    pub datum_ref: String,
    pub face_id: Option<u32>,
    pub label: String,
}

/// ISO datum feature tag (Bezug A, B, C...) attached to a face in DimXpert.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DimXpertDatum {
    pub label: String,
    pub face_id: Option<u32>,
}

/// Default 3-link industrial chuck 1D tolerance chain for Tab 4 Toleranz-Manager.
pub fn default_tolerance_chain_links() -> Vec<ToleranceChainLink> {
    vec![
        ToleranceChainLink {
            name: "Futter-Gehaeuse".to_string(),
            nominal_mm: 100.0,
            plus_tol_mm: 0.030,
            minus_tol_mm: -0.030,
            sign: 1,
            process_cpk: 1.33,
        },
        ToleranceChainLink {
            name: "Spannkopf-Laenge".to_string(),
            nominal_mm: 58.0,
            plus_tol_mm: 0.020,
            minus_tol_mm: -0.020,
            sign: -1,
            process_cpk: 1.33,
        },
        ToleranceChainLink {
            name: "Plananschlag".to_string(),
            nominal_mm: 40.0,
            plus_tol_mm: 0.015,
            minus_tol_mm: -0.015,
            sign: -1,
            process_cpk: 1.33,
        },
    ]
}

/// Persistent state for the DimXpert / Toleranz-Manager tab.
#[derive(Debug, Clone)]
pub struct DimXpertState {
    pub new_symbol: GdtSymbol,
    pub new_tol_mm: f64,
    pub new_datum_ref: String,
    pub new_datum_label: String,
    pub annotations: Vec<DimXpertEntry>,
    pub datums: Vec<DimXpertDatum>,
    pub pmi_changed: bool,
    // Live 3D B-Rep TIR & GD&T Metrology Auditor
    pub metrology_report: Option<BrepMetrologyReport>,
    pub metrology_mesh_rev: u64,
    // Interactive ISO 2768-1 / 2768-2 General Tolerance Calculator
    pub iso2768_nominal_mm: f64,
    pub iso2768_linear_class: Iso2768LinearClass,
    pub iso2768_geom_class: Iso2768GeomClass,
    // Interactive 1D Tolerance Stack-up (Worst-Case + RSS 3-Sigma + Cpk)
    pub stackup_links: Vec<ToleranceChainLink>,
    pub stackup_use_target_min: bool,
    pub stackup_target_min_mm: f64,
    pub stackup_use_target_max: bool,
    pub stackup_target_max_mm: f64,
}

impl Default for DimXpertState {
    fn default() -> Self {
        Self {
            new_symbol: GdtSymbol::Flatness,
            new_tol_mm: 0.05,
            new_datum_ref: "A".to_string(),
            new_datum_label: "A".to_string(),
            annotations: Vec::new(),
            datums: Vec::new(),
            pmi_changed: false,
            metrology_report: None,
            metrology_mesh_rev: 0,
            iso2768_nominal_mm: 50.0,
            iso2768_linear_class: Iso2768LinearClass::Medium,
            iso2768_geom_class: Iso2768GeomClass::K,
            stackup_links: default_tolerance_chain_links(),
            stackup_use_target_min: true,
            stackup_target_min_mm: 1.90,
            stackup_use_target_max: true,
            stackup_target_max_mm: 2.10,
        }
    }
}

impl DimXpertState {
    /// Formats a strictly ASCII GD&T tolerance frame label, e.g. `[PERP | 0.02 | A]`.
    pub fn format_callout(symbol: GdtSymbol, tolerance_mm: f64, datum_ref: &str) -> String {
        let code = symbol.ascii_code();
        let datum = datum_ref.trim().to_ascii_uppercase();
        if datum.is_empty() || matches!(symbol, GdtSymbol::Flatness) {
            format!("[{code} | {tolerance_mm:.3}]")
        } else {
            format!("[{code} | {tolerance_mm:.3} | {datum}]")
        }
    }

    /// Adds or updates a datum reference tag (e.g. `A`, `B`, `C`) and advances `new_datum_label`.
    pub fn add_datum(&mut self, label: impl Into<String>, face_id: Option<u32>) -> bool {
        let normalized = label.into().trim().to_ascii_uppercase();
        if normalized.is_empty() {
            return false;
        }
        if let Some(existing) = self.datums.iter_mut().find(|d| d.label == normalized) {
            existing.face_id = face_id;
        } else {
            self.datums.push(DimXpertDatum {
                label: normalized.clone(),
                face_id,
            });
        }
        // Advance suggested next datum letter (A -> B -> C -> D...)
        if normalized.len() == 1 {
            let b = normalized.as_bytes()[0];
            if (b'A'..=b'Y').contains(&b) {
                self.new_datum_label = ((b + 1) as char).to_string();
            }
        }
        true
    }

    /// Removes a datum by label. Returns `true` if a datum was removed.
    pub fn remove_datum(&mut self, label: &str) -> bool {
        let prev = self.datums.len();
        self.datums
            .retain(|d| !d.label.eq_ignore_ascii_case(label.trim()));
        self.datums.len() != prev
    }

    /// Adds a new GD&T tolerance annotation and returns its assigned unique ID.
    pub fn add_annotation(
        &mut self,
        symbol: GdtSymbol,
        tolerance_mm: f64,
        datum_ref: impl Into<String>,
        face_id: Option<u32>,
    ) -> u32 {
        let id = self.annotations.iter().map(|a| a.id).max().unwrap_or(0) + 1;
        let tol = tolerance_mm.clamp(0.001, 50.0);
        let datum = if matches!(symbol, GdtSymbol::Flatness) {
            String::new()
        } else {
            datum_ref.into().trim().to_ascii_uppercase()
        };
        let label = Self::format_callout(symbol, tol, &datum);
        self.annotations.push(DimXpertEntry {
            id,
            symbol,
            tolerance_mm: tol,
            datum_ref: datum,
            face_id,
            label,
        });
        id
    }

    /// Removes a GD&T annotation by ID. Returns `true` if an annotation was removed.
    pub fn remove_annotation(&mut self, id: u32) -> bool {
        let prev = self.annotations.len();
        self.annotations.retain(|a| a.id != id);
        self.annotations.len() != prev
    }

    /// Returns all GD&T annotations bound to `face_id`.
    #[cfg(test)]
    pub fn annotations_for_face(&self, face_id: u32) -> Vec<&DimXpertEntry> {
        self.annotations
            .iter()
            .filter(|a| a.face_id == Some(face_id))
            .collect()
    }

    /// Consumes and resets the `pmi_changed` flag so `HainbuchCadApp` can synchronize 2D Drawing & 3D PMI.
    pub fn take_pmi_changed(&mut self) -> bool {
        std::mem::take(&mut self.pmi_changed)
    }

    /// Returns `(datum_letter, face_id)` hints for 3D MBD viewport overlay projection.
    pub fn datum_face_hints(&self) -> Vec<(String, u32)> {
        self.datums
            .iter()
            .filter_map(|d| d.face_id.map(|fid| (d.label.clone(), fid)))
            .collect()
    }

    /// Synchronizes UI entries from the authoritative `PartDocument` (`pmi_datums`, `pmi_gdt`),
    /// preserving any known `face_id` bindings.
    pub fn sync_from_part_doc(&mut self, doc: &hainbuch_core::PartDocument) {
        let prev_datum_faces: Vec<(String, Option<u32>)> = self
            .datums
            .iter()
            .map(|d| (d.label.clone(), d.face_id))
            .collect();
        let mut next_datums = Vec::with_capacity(doc.pmi_datums.len());
        for dt in &doc.pmi_datums {
            let lbl = dt.letter.trim().to_ascii_uppercase();
            if lbl.is_empty() {
                continue;
            }
            if next_datums
                .iter()
                .any(|existing: &DimXpertDatum| existing.label == lbl)
            {
                continue;
            }
            let face_id = dt.target_face_id.or_else(|| {
                prev_datum_faces
                    .iter()
                    .find(|(pl, _)| pl.eq_ignore_ascii_case(&lbl))
                    .and_then(|(_, fid)| *fid)
            });
            next_datums.push(DimXpertDatum {
                label: lbl,
                face_id,
            });
        }
        self.datums = next_datums;

        let mut next_ann = Vec::with_capacity(doc.pmi_gdt.len());
        for (idx, g) in doc.pmi_gdt.iter().enumerate() {
            let datum = if matches!(g.symbol, GdtSymbol::Flatness) {
                String::new()
            } else {
                g.datum.trim().to_ascii_uppercase()
            };
            let tol = g.tolerance_mm.clamp(0.001, 50.0);
            let face_id = g
                .target_face_id
                .or_else(|| crate::viewport::pmi_overlay::parse_face_id_from_pmi_note(&g.note))
                .or_else(|| self.annotations.get(idx).and_then(|a| a.face_id));
            next_ann.push(DimXpertEntry {
                id: (idx + 1) as u32,
                symbol: g.symbol,
                tolerance_mm: tol,
                datum_ref: datum.clone(),
                face_id,
                label: Self::format_callout(g.symbol, tol, &datum),
            });
        }
        self.annotations = next_ann;
    }

    /// Writes the current Datum tags and GD&T annotations back into the authoritative `PartDocument`
    /// (`pmi_datums`, `pmi_gdt`), preserving existing 2D sheet coordinates and notes where present.
    pub fn write_to_part_doc(&self, doc: &mut hainbuch_core::PartDocument) {
        let prev_datums = std::mem::take(&mut doc.pmi_datums);
        doc.pmi_datums = self
            .datums
            .iter()
            .enumerate()
            .map(|(idx, d)| {
                if let Some(existing) = prev_datums
                    .iter()
                    .find(|dt| dt.letter.trim().eq_ignore_ascii_case(&d.label))
                {
                    let same_face = d.face_id.is_none() || d.face_id == existing.target_face_id;
                    DatumTag {
                        letter: d.label.clone(),
                        x_mm: existing.x_mm,
                        y_mm: existing.y_mm,
                        target_face_id: d.face_id.or(existing.target_face_id),
                        tnp_face_key: if same_face {
                            existing.tnp_face_key.clone()
                        } else {
                            None
                        },
                        target_face_signature: if same_face {
                            existing.target_face_signature.clone()
                        } else {
                            None
                        },
                    }
                } else {
                    DatumTag {
                        letter: d.label.clone(),
                        x_mm: 55.0 + (idx as f64) * 28.0,
                        y_mm: 48.0,
                        target_face_id: d.face_id,
                        tnp_face_key: None,
                        target_face_signature: None,
                    }
                }
            })
            .collect();

        let prev_gdt = std::mem::take(&mut doc.pmi_gdt);
        doc.pmi_gdt = self
            .annotations
            .iter()
            .enumerate()
            .map(|(idx, a)| {
                let face_prefix = a.face_id.map(|fid| format!("F#{fid}"));
                let preserved_note = prev_gdt
                    .get(idx)
                    .filter(|pg| pg.symbol == a.symbol)
                    .map(|pg| pg.note.trim().to_string())
                    .unwrap_or_default();
                let note = match (face_prefix, preserved_note.is_empty()) {
                    (Some(fp), true) => fp,
                    (Some(fp), false) => {
                        if crate::viewport::pmi_overlay::parse_face_id_from_pmi_note(
                            &preserved_note,
                        )
                        .is_some()
                        {
                            preserved_note
                        } else {
                            format!("{fp} {preserved_note}")
                        }
                    }
                    (None, _) => preserved_note,
                };
                let prev_match = prev_gdt.get(idx).filter(|pg| pg.symbol == a.symbol);
                let same_face = prev_match
                    .is_some_and(|pg| a.face_id.is_none() || a.face_id == pg.target_face_id);
                let preserved_tnp = if same_face {
                    prev_match.and_then(|pg| pg.tnp_face_key.clone())
                } else {
                    None
                };
                let preserved_sig = if same_face {
                    prev_match.and_then(|pg| pg.target_face_signature.clone())
                } else {
                    None
                };
                GdtCallout {
                    symbol: a.symbol,
                    tolerance_mm: a.tolerance_mm,
                    datum: a.datum_ref.clone(),
                    note,
                    target_face_id: a.face_id,
                    tnp_face_key: preserved_tnp,
                    target_face_signature: preserved_sig,
                }
            })
            .collect();
    }
}

/// Actions emitted by the DimXpert tab.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DimXpertAction {
    None,
    FocusFace(u32),
    Toast(String),
}

/// Aggregated output returned by `draw_left_manager_panel`.
pub struct LeftManagerOutput {
    pub tree_action: FeatureTreeAction,
    pub prop_action: PropertyAction,
    pub config_action: ConfigManagerAction,
    pub dimxpert_action: DimXpertAction,
}

impl Default for LeftManagerOutput {
    fn default() -> Self {
        Self {
            tree_action: FeatureTreeAction::None,
            prop_action: PropertyAction::None,
            config_action: ConfigManagerAction::None,
            dimxpert_action: DimXpertAction::None,
        }
    }
}

/// Returns the compact German tab label for the 4-tab top strip (strictly ASCII/Latin-1).
pub fn left_tab_label(tab: LeftManagerTab) -> &'static str {
    match tab {
        LeftManagerTab::FeatureManager => crate::ui::i18n::t("Baum", "Tree"),
        LeftManagerTab::PropertyManager => crate::ui::i18n::t("Eigensch.", "Props"),
        LeftManagerTab::ConfigurationManager => crate::ui::i18n::t("Konfig.", "Configs"),
        LeftManagerTab::DimXpertManager => crate::ui::i18n::t("Toleranz", "GD&T"),
    }
}

/// Returns the single-letter rail code shown when the left Manager panel is collapsed.
#[cfg(test)]
pub fn left_tab_rail_code(tab: LeftManagerTab) -> &'static str {
    match tab {
        LeftManagerTab::FeatureManager => "B",
        LeftManagerTab::PropertyManager => "E",
        LeftManagerTab::ConfigurationManager => "K",
        LeftManagerTab::DimXpertManager => "T",
    }
}

/// Maps each Left Manager tab to its crisp vector `CadIcon`.
pub fn left_tab_icon(tab: LeftManagerTab) -> CadIcon {
    match tab {
        LeftManagerTab::FeatureManager => CadIcon::PartRoot,
        LeftManagerTab::PropertyManager => CadIcon::Properties,
        LeftManagerTab::ConfigurationManager => CadIcon::Config,
        LeftManagerTab::DimXpertManager => CadIcon::Tolerance,
    }
}

/// Resolves the active left tab, automatically prioritizing `PropertyManager` while a
/// pending feature creation command is active.
pub fn effective_left_tab(requested: LeftManagerTab, pending_cmd_active: bool) -> LeftManagerTab {
    if pending_cmd_active {
        LeftManagerTab::PropertyManager
    } else {
        requested
    }
}

/// Generates a unique duplicate name for a configuration (case-insensitive collision check).
pub fn next_duplicate_config_name(base: &str, existing: &[PartConfiguration]) -> String {
    let candidate = format!("{base} (Kopie)");
    if !existing
        .iter()
        .any(|c| c.name.trim().eq_ignore_ascii_case(candidate.trim()))
    {
        return candidate;
    }
    for n in 2usize..=existing.len().saturating_add(3) {
        let numbered = format!("{base} (Kopie {n})");
        if !existing
            .iter()
            .any(|c| c.name.trim().eq_ignore_ascii_case(numbered.trim()))
        {
            return numbered;
        }
    }
    hainbuch_core::design_table::next_unique_configuration_name(existing, &format!("{base} Kopie"))
}

/// Renders the unified Hainbuch CAD left 4-tab Manager (`Baum`, `Eigensch.`, `Konfig.`, `DimXpert`).
#[cfg_attr(not(test), allow(dead_code))]
#[allow(clippy::too_many_arguments)]
pub fn draw_left_manager_panel(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    panels: &mut PanelVisibility,
    tree_state: &mut FeatureManagerState,
    pending_cmd: &mut Option<PendingFeatureCmd>,
    selection: &SelectionEngine,
    section: &mut SectionViewManager,
    config_state: &mut ConfigManagerState,
    dimxpert: &mut DimXpertState,
) -> LeftManagerOutput {
    draw_left_manager_panel_with_status(
        ctx,
        ctrl,
        panels,
        tree_state,
        pending_cmd,
        selection,
        section,
        config_state,
        dimxpert,
        false,
    )
}

/// Renders the unified Hainbuch CAD left 4-tab Manager with explicit `has_active_error` propagation
/// into the FeatureManager footer so failed actions never display a misleading green OK banner.
#[allow(clippy::too_many_arguments)]
pub fn draw_left_manager_panel_with_status(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    panels: &mut PanelVisibility,
    tree_state: &mut FeatureManagerState,
    pending_cmd: &mut Option<PendingFeatureCmd>,
    selection: &SelectionEngine,
    section: &mut SectionViewManager,
    config_state: &mut ConfigManagerState,
    dimxpert: &mut DimXpertState,
    has_active_error: bool,
) -> LeftManagerOutput {
    let mut out = LeftManagerOutput::default();
    tree_state.hovered_plane = None;

    let has_pending = pending_cmd.is_some();
    let has_tx_badge = has_pending || ctrl.has_modified_transaction();

    // Auto-focus PropertyManager tab when a pending feature creation command starts
    if has_pending {
        panels.active_left_tab = LeftManagerTab::PropertyManager;
        panels.show_feature_manager = true;
    }

    let tk = crate::ui::theme::active_theme_tokens();
    // Collapsed slim left rail with `>>` expand toggle & quick-open tab buttons
    if !panels.show_feature_manager {
        let rail_frame = Frame::NONE
            .fill(tk.panel_bg)
            .stroke(Stroke::new(1.0_f32, tk.border))
            .inner_margin(Margin::symmetric(2, 6));
        egui::SidePanel::left("sw_left_manager_collapsed")
            .resizable(false)
            .exact_width(28.0)
            .frame(rail_frame)
            .show(ctx, |ui| {
                ui.vertical_centered(|ui| {
                    if ui
                        .small_button(">>")
                        .on_hover_text("Manager-Leiste einblenden")
                        .clicked()
                    {
                        panels.show_feature_manager = true;
                    }
                    ui.add_space(6.0);
                    for tab in [
                        LeftManagerTab::FeatureManager,
                        LeftManagerTab::PropertyManager,
                        LeftManagerTab::ConfigurationManager,
                        LeftManagerTab::DimXpertManager,
                    ] {
                        let is_active = panels.active_left_tab == tab;
                        let show_badge = tab == LeftManagerTab::PropertyManager && has_tx_badge;
                        let resp = draw_icon_chip(
                            ui,
                            left_tab_icon(tab),
                            22.0,
                            is_active,
                            show_badge,
                            true,
                            &format!("{} öffnen", left_tab_label(tab)),
                        );
                        if resp.clicked() {
                            panels.select_left_tab(tab);
                        }
                        ui.add_space(2.0);
                    }
                });
            });
        return out;
    }

    let panel_frame = Frame::NONE
        .fill(tk.panel_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
        .inner_margin(Margin::symmetric(8, 6));

    egui::SidePanel::left("sw_left_manager_unified")
        .resizable(true)
        .default_width(286.0)
        .min_width(245.0)
        .max_width(440.0)
        .frame(panel_frame)
        .show(ctx, |ui| {
            // 4-tab Hainbuch CAD top strip with vector icons + collapse `<<` button
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 2.0;
                for tab in [
                    LeftManagerTab::FeatureManager,
                    LeftManagerTab::PropertyManager,
                    LeftManagerTab::ConfigurationManager,
                    LeftManagerTab::DimXpertManager,
                ] {
                    let is_active = panels.active_left_tab == tab;
                    let show_badge = tab == LeftManagerTab::PropertyManager && has_tx_badge;
                    let lbl_str = if show_badge {
                        format!("{}*", left_tab_label(tab))
                    } else {
                        left_tab_label(tab).to_string()
                    };
                    let text_col = if is_active {
                        tk.accent_primary
                    } else if show_badge {
                        tk.accent_warning
                    } else {
                        tk.text_primary
                    };
                    let icon_sz = 12.0_f32;
                    let galley = ui.painter().layout_no_wrap(
                        lbl_str,
                        egui::FontId::proportional(10.5),
                        text_col,
                    );
                    let tab_w = 4.0 + icon_sz + 3.0 + galley.size().x + 4.0;
                    let tab_h = 22.0_f32;
                    let (tab_rect, mut resp) =
                        ui.allocate_exact_size(egui::vec2(tab_w, tab_h), egui::Sense::click());
                    resp = resp.on_hover_cursor(egui::CursorIcon::PointingHand);
                    if ui.is_rect_visible(tab_rect) {
                        let fill = if is_active {
                            tk.tab_active_bg
                        } else if resp.hovered() {
                            tk.hover_bg
                        } else {
                            Color32::TRANSPARENT
                        };
                        let stroke = if is_active {
                            Stroke::new(1.0_f32, tk.border)
                        } else if resp.hovered() {
                            Stroke::new(0.8_f32, tk.border_strong)
                        } else {
                            Stroke::NONE
                        };
                        ui.painter()
                            .rect_filled(tab_rect, CornerRadius::same(3), fill);
                        ui.painter().rect_stroke(
                            tab_rect,
                            CornerRadius::same(3),
                            stroke,
                            egui::StrokeKind::Inside,
                        );
                        let icon_rect = egui::Rect::from_min_size(
                            egui::pos2(tab_rect.min.x + 4.0, tab_rect.center().y - icon_sz * 0.5),
                            egui::vec2(icon_sz, icon_sz),
                        );
                        paint_cad_icon(ui.painter(), icon_rect, left_tab_icon(tab), None);
                        ui.painter().galley(
                            egui::pos2(
                                icon_rect.max.x + 3.0,
                                tab_rect.center().y - galley.size().y * 0.5,
                            ),
                            galley,
                            text_col,
                        );
                    }
                    let resp = resp.on_hover_text(match tab {
                        LeftManagerTab::FeatureManager => "FeatureManager-Konstruktionsbaum",
                        LeftManagerTab::PropertyManager => {
                            if has_pending {
                                "PropertyManager (aktiver Befehl)"
                            } else if ctrl.has_modified_transaction() {
                                "PropertyManager (aktive Transaktion)"
                            } else {
                                "PropertyManager (Feature-Eigenschaften)"
                            }
                        }
                        LeftManagerTab::ConfigurationManager => {
                            "ConfigurationManager (Varianten & Design Table)"
                        }
                        LeftManagerTab::DimXpertManager => {
                            "Toleranz-Manager (ISO-Toleranzen, Bezüge & Gewinde)"
                        }
                    });
                    if is_active {
                        let r = resp.rect;
                        ui.painter().line_segment(
                            [
                                egui::pos2(r.left() + 2.0, r.bottom() - 1.0),
                                egui::pos2(r.right() - 2.0, r.bottom() - 1.0),
                            ],
                            Stroke::new(2.0_f32, tk.accent_primary),
                        );
                    }
                    if show_badge {
                        let r = resp.rect;
                        let dot_col = if has_pending {
                            tk.accent_primary
                        } else {
                            tk.accent_warning
                        };
                        ui.painter().circle_filled(
                            egui::pos2(r.right() - 4.0, r.top() + 4.0),
                            2.5,
                            dot_col,
                        );
                    }
                    if resp.clicked() {
                        panels.active_left_tab = tab;
                        if tab == LeftManagerTab::FeatureManager {
                            tree_state.edit_requested_feature = None;
                        }
                    }
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .small_button("<<")
                        .on_hover_text("Linke Manager-Leiste einklappen")
                        .clicked()
                    {
                        panels.show_feature_manager = false;
                    }
                });
            });
            ui.separator();

            // Active tab contents
            match effective_left_tab(panels.active_left_tab, has_pending) {
                LeftManagerTab::FeatureManager => {
                    let prev_edit_req = tree_state.edit_requested_feature;
                    out.tree_action = draw_feature_manager_contents_with_status(
                        ui,
                        ctrl,
                        tree_state,
                        selection.body_selected,
                        &selection.selected_faces,
                        has_active_error,
                    );
                    if tree_state.edit_requested_feature.is_some()
                        && tree_state.edit_requested_feature != prev_edit_req
                    {
                        panels.select_left_tab(LeftManagerTab::PropertyManager);
                    }
                }
                LeftManagerTab::PropertyManager => {
                    out.prop_action = draw_property_manager_contents(
                        ui,
                        ctrl,
                        pending_cmd,
                        tree_state.selected_feature,
                        selection,
                        section,
                    );
                }
                LeftManagerTab::ConfigurationManager => {
                    out.config_action = draw_configuration_manager_contents(ui, ctrl, config_state);
                }
                LeftManagerTab::DimXpertManager => {
                    out.dimxpert_action =
                        draw_dimxpert_manager_contents(ui, ctrl, selection, dimxpert);
                }
            }
        });

    out
}

/// Tab 3: Dedicated Hainbuch CAD ConfigurationManager.
///
/// Read-only with respect to `DocumentController`: emits [`ConfigManagerAction`] intents so
/// `HainbuchCadApp` executes off-live B-Rep staging, Cycle 13 safe CSV I/O, and cross-workspace
/// staleness synchronization through one authoritative path.
pub fn draw_configuration_manager_contents(
    ui: &mut egui::Ui,
    ctrl: &DocumentController,
    state: &mut ConfigManagerState,
) -> ConfigManagerAction {
    // Frame-0 freshness check BEFORE rendering any status banner, preview table, or commit button!
    state
        .design_table
        .sync_freshness(&ctrl.doc, ctrl.solid.as_ref());

    let tk = active_theme_tokens();
    let mut action = ConfigManagerAction::None;

    ui.horizontal(|ui| {
        draw_inline_icon(ui, CadIcon::Config, 15.0, None);
        ui.label(
            RichText::new("ConfigurationManager")
                .size(13.5)
                .strong()
                .color(tk.text_primary),
        );
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                RichText::new(format!("({})", ctrl.doc.configurations.len()))
                    .small()
                    .color(tk.text_muted),
            );
        });
    });

    let active_cfg_opt = ctrl.doc.active_configuration.as_deref();
    let active_display = active_cfg_opt.unwrap_or("(Keine / Basis)");
    ui.horizontal_wrapped(|ui| {
        ui.label(
            RichText::new(format!("Bauteil: {} |", ctrl.doc.name))
                .small()
                .color(tk.text_muted),
        );
        ui.label(
            RichText::new(format!("Aktiv: {active_display}"))
                .small()
                .strong()
                .color(if active_cfg_opt.is_some() {
                    tk.accent_primary
                } else {
                    tk.text_muted
                }),
        );
    });
    ui.add_space(4.0);

    // Inline "Neue Konfiguration erstellen"
    ui.label(
        RichText::new("Neue Konfiguration erstellen:")
            .small()
            .strong()
            .color(tk.text_primary),
    );
    ui.horizontal(|ui| {
        let resp = ui.add(
            egui::TextEdit::singleline(&mut state.new_config_name)
                .desired_width(155.0)
                .hint_text("z.B. Variante_DN110"),
        );
        let enter_pressed = resp.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        if ui.button("Erstellen").clicked() || enter_pressed {
            let trimmed = state.new_config_name.trim().to_string();
            state.new_config_name.clear();
            action = ConfigManagerAction::RequestSaveNew(if trimmed.is_empty() {
                None
            } else {
                Some(trimmed)
            });
        }
    });

    ui.add_space(4.0);
    // CSV Design Table buttons
    ui.horizontal(|ui| {
        if ui
            .small_button("CSV-Tabelle exportieren")
            .on_hover_text("Konfigurationstabelle (Design Table) atomar als CSV speichern")
            .clicked()
        {
            action = ConfigManagerAction::RequestExportCsv;
        }
        if ui
            .small_button("CSV-Tabelle importieren")
            .on_hover_text("Konfigurationen & Parameter aus CSV off-live pruefen und importieren")
            .clicked()
        {
            action = ConfigManagerAction::RequestImportCsv;
        }
    });
    ui.separator();

    // Deferred action intents from configurations list
    let mut activate_name: Option<String> = None;
    let mut duplicate_name: Option<String> = None;
    let mut delete_name: Option<String> = None;
    let mut save_standard_requested = false;

    egui::ScrollArea::vertical()
        .id_salt("sw_config_manager_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            // Design Table Preview & Off-Live Validation Section
            draw_design_table_preview_section(ui, &mut state.design_table, &mut action);

            if ctrl.doc.configurations.is_empty() {
                Frame::group(ui.style())
                    .fill(tk.surface_bg)
                    .show(ui, |ui| {
                        ui.label(
                            RichText::new("Keine benannten Konfigurationen gespeichert.")
                                .small()
                                .color(tk.text_muted),
                        );
                        ui.label(
                            RichText::new(
                                "Speichere den aktuellen Stand als 'Standard', um Varianten mit eigenen Parametern und unterdrueckten Features zu verwalten.",
                            )
                            .small()
                            .color(tk.text_muted),
                        );
                        if ui.small_button("+ 'Standard' speichern").clicked() {
                            save_standard_requested = true;
                        }
                    });
            } else {
                for cfg in &ctrl.doc.configurations {
                    let is_active =
                        ctrl.doc.active_configuration.as_deref() == Some(cfg.name.as_str());
                    let card_bg = if is_active {
                        tk.active_bg
                    } else {
                        tk.surface_bg
                    };
                    let card_stroke = if is_active {
                        Stroke::new(1.2_f32, tk.accent_primary)
                    } else {
                        Stroke::new(1.0_f32, tk.border)
                    };
                    Frame::NONE
                        .fill(card_bg)
                        .stroke(card_stroke)
                        .corner_radius(CornerRadius::same(3))
                        .inner_margin(Margin::symmetric(6, 4))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                let name_txt = if is_active {
                                    RichText::new(format!("[Aktiv] {}", cfg.name))
                                        .strong()
                                        .color(tk.accent_primary)
                                } else {
                                    RichText::new(&cfg.name).strong().color(tk.text_primary)
                                };
                                if ui
                                    .selectable_label(is_active, name_txt)
                                    .on_hover_text(
                                        "Klicken zum gestagedten Aktivieren dieser Konfiguration",
                                    )
                                    .clicked()
                                    && !is_active
                                {
                                    activate_name = Some(cfg.name.clone());
                                }
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if ui
                                            .small_button(RichText::new("X").color(tk.accent_primary))
                                            .on_hover_text("Konfiguration loeschen")
                                            .clicked()
                                        {
                                            delete_name = Some(cfg.name.clone());
                                        }
                                        if ui
                                            .small_button("Dupl.")
                                            .on_hover_text("Konfiguration duplizieren")
                                            .clicked()
                                        {
                                            duplicate_name = Some(cfg.name.clone());
                                        }
                                        if !is_active
                                            && ui
                                                .small_button(
                                                    RichText::new("Aktiv").color(tk.accent_info),
                                                )
                                                .on_hover_text("Konfiguration aktivieren")
                                                .clicked()
                                        {
                                            activate_name = Some(cfg.name.clone());
                                        }
                                    },
                                );
                            });

                            let mat_str = cfg.material_override.map(|m| m.name()).unwrap_or_else(
                                || {
                                    if ctrl.doc.has_verified_material() {
                                        "Standard-Werkstoff"
                                    } else {
                                        "UNBEKANNT / nicht zugeordnet"
                                    }
                                },
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Param.: {} | Unterdr.: {} | {}",
                                    cfg.parameter_overrides.len(),
                                    cfg.suppressed_features.len(),
                                    mat_str
                                ))
                                .small()
                                .color(tk.text_muted),
                            );
                        });
                    ui.add_space(3.0);
                }
            }

            // Active parameter overrides summary
            ui.add_space(6.0);
            ui.separator();
            ui.label(
                RichText::new("Aktive Parameter-Ueberschreibungen:")
                    .small()
                    .strong()
                    .color(tk.text_primary),
            );
            let active_cfg = ctrl
                .doc
                .active_configuration
                .as_deref()
                .and_then(|n| ctrl.doc.configurations.iter().find(|c| c.name == n));
            if let Some(cfg) = active_cfg {
                if cfg.parameter_overrides.is_empty() {
                    ui.label(
                        RichText::new("(Keine Parameter-Ueberschreibungen in dieser Konfiguration)")
                            .small()
                            .color(tk.text_muted),
                    );
                } else {
                    let mut pairs: Vec<(&String, &String)> =
                        cfg.parameter_overrides.iter().collect();
                    pairs.sort_by(|a, b| a.0.cmp(b.0));
                    for (k, v) in pairs {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!("{k} ="))
                                    .small()
                                    .strong()
                                    .color(tk.accent_info),
                            );
                            ui.label(RichText::new(v).small().color(tk.text_primary));
                        });
                    }
                }
                if !cfg.suppressed_features.is_empty() {
                    ui.label(
                        RichText::new(format!(
                            "Unterdrueckte Features: {:?}",
                            cfg.suppressed_features
                        ))
                        .small()
                        .color(tk.accent_warning),
                    );
                }
            } else if ctrl.doc.parameters.is_empty() {
                ui.label(
                    RichText::new("(Keine globalen Parameter definiert)")
                        .small()
                        .color(tk.text_muted),
                );
            } else {
                for p in &ctrl.doc.parameters {
                    ui.horizontal(|ui| {
                        ui.label(
                            RichText::new(format!("{} =", p.name))
                                .small()
                                .strong()
                                .color(tk.accent_info),
                        );
                        ui.label(RichText::new(&p.expr).small().color(tk.text_primary));
                    });
                }
            }
        });

    // Emit deferred configuration intents (ZERO direct mutation inside UI!)
    if matches!(action, ConfigManagerAction::None) {
        if save_standard_requested {
            action = ConfigManagerAction::RequestSaveNew(Some("Standard".to_string()));
        } else if let Some(cname) = activate_name {
            action = ConfigManagerAction::RequestActivate(cname);
        } else if let Some(src_name) = duplicate_name {
            action = ConfigManagerAction::RequestDuplicate(src_name);
        } else if let Some(del_name) = delete_name {
            action = ConfigManagerAction::RequestDelete(del_name);
        }
    }

    action
}

fn draw_design_table_preview_section(
    ui: &mut egui::Ui,
    dt: &mut DesignTableUiState,
    action: &mut ConfigManagerAction,
) {
    let show_section = dt.validation_running
        || dt.staged_batch.is_some()
        || dt.last_error.is_some()
        || dt.last_discarded_notice.is_some();
    if !show_section {
        return;
    }

    let tk = active_theme_tokens();
    let is_stale = dt.is_stale();
    let frame_stroke = if is_stale || dt.last_error.is_some() {
        Stroke::new(1.2_f32, tk.accent_primary)
    } else if dt.validation_running {
        Stroke::new(1.2_f32, tk.accent_info)
    } else if dt
        .staged_batch
        .as_ref()
        .is_some_and(|b| b.all_valid && !b.cancelled)
    {
        Stroke::new(1.2_f32, tk.accent_success)
    } else {
        Stroke::new(1.2_f32, tk.accent_warning)
    };

    Frame::NONE
        .fill(tk.surface_bg)
        .stroke(frame_stroke)
        .corner_radius(CornerRadius::same(4))
        .inner_margin(Margin::symmetric(6, 5))
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new("Design-Tabelle (Vorschau & Pruefung)")
                        .small()
                        .strong()
                        .color(tk.text_primary),
                );
                if let Some(ref src) = dt.source_label {
                    ui.label(RichText::new(format!("({src})")).small().color(tk.text_muted));
                }
            });

            if dt.validation_running {
                ui.add_space(2.0);
                ui.horizontal_wrapped(|ui| {
                    ui.label(
                        RichText::new(format!("Validierung laeuft... (Gen #{})", dt.job_generation))
                            .small()
                            .strong()
                            .color(tk.accent_info),
                    );
                    if ui
                        .small_button(RichText::new("Validierung abbrechen").color(tk.accent_primary))
                        .on_hover_text("Laufende Design-Tabellen-Pruefung abbrechen")
                        .clicked()
                    {
                        *action = ConfigManagerAction::CancelDesignTableValidation;
                    }
                });
            }

            if let Some(ref err) = dt.last_error {
                ui.add_space(2.0);
                ui.label(
                    RichText::new(format!("Fehler: {err}"))
                        .small()
                        .strong()
                        .color(tk.accent_primary),
                );
            }

            if let Some(ref notice) = dt.last_discarded_notice {
                ui.add_space(2.0);
                ui.label(RichText::new(notice).small().color(tk.accent_warning));
            }

            if is_stale {
                ui.add_space(3.0);
                Frame::NONE
                    .fill(tk.error_bg)
                    .stroke(Stroke::new(1.0_f32, tk.accent_primary))
                    .corner_radius(CornerRadius::same(3))
                    .inner_margin(Margin::symmetric(5, 4))
                    .show(ui, |ui| {
                        ui.label(
                            RichText::new("VERALTET / STALE — NEUPRUEFUNG ERFORDERLICH")
                                .small()
                                .strong()
                                .color(tk.accent_primary),
                        );
                        for reason in &dt.stale_reasons {
                            ui.label(
                                RichText::new(format!("- {reason}"))
                                    .small()
                                    .color(tk.accent_primary),
                            );
                        }
                    });
            }

            if let Some(ref batch) = dt.staged_batch {
                ui.add_space(3.0);
                // Honest status banner (ZERO false green when stale, cancelled, or invalid!)
                if is_stale {
                    ui.label(
                        RichText::new("Uebernahme wegen Modell-Drift gesperrt.")
                            .small()
                            .color(tk.accent_primary),
                    );
                } else if batch.cancelled {
                    ui.label(
                        RichText::new("ABGEBROCHEN — UEBERNAHME GESPERRT")
                            .small()
                            .strong()
                            .color(tk.accent_warning),
                    );
                } else if !batch.all_valid {
                    ui.label(
                        RichText::new(format!(
                            "FEHLER ({}) — UEBERNAHME GESPERRT",
                            batch.error_count().max(1)
                        ))
                        .small()
                        .strong()
                        .color(tk.accent_primary),
                    );
                } else {
                    ui.label(
                        RichText::new(format!(
                            "GUELTIG — {} Konfig., {} Param. ({:.1} ms, {:.1} ms/Var.)",
                            batch.staged_configs.len(),
                            batch.parameters_mapped,
                            batch.total_elapsed_ms,
                            batch.per_variant_avg_ms
                        ))
                        .small()
                        .strong()
                        .color(tk.accent_success),
                    );
                }

                // Table-level diagnostics not already shown inside a per-row report
                for diag in &batch.table_diagnostics {
                    let dup_in_row = diag.row.is_some_and(|rnum| {
                        batch.row_reports.iter().any(|rr| {
                            rr.row_number == rnum
                                && (rr.errors.contains(&diag.message_de)
                                    || rr.warnings.contains(&diag.message_de))
                        })
                    });
                    if dup_in_row {
                        continue;
                    }
                    let col = match diag.severity {
                        DesignTableDiagnosticSeverity::Error => tk.accent_primary,
                        DesignTableDiagnosticSeverity::Warning => tk.accent_warning,
                    };
                    ui.label(RichText::new(&diag.message_de).small().color(col));
                }

                // Per-row preview table
                if !batch.row_reports.is_empty() {
                    ui.add_space(3.0);
                    egui::ScrollArea::horizontal()
                        .id_salt("dt_preview_rows_hscroll")
                        .show(ui, |ui| {
                            egui::Grid::new("dt_preview_rows_grid")
                                .striped(true)
                                .spacing([6.0, 3.0])
                                .show(ui, |ui| {
                                    ui.label(RichText::new("Zeile").small().strong().color(tk.text_primary));
                                    ui.label(
                                        RichText::new("Konfiguration")
                                            .small()
                                            .strong()
                                            .color(tk.text_primary),
                                    );
                                    ui.label(RichText::new("Status").small().strong().color(tk.text_primary));
                                    ui.label(
                                        RichText::new("Volumen / Masse / Diagnose")
                                            .small()
                                            .strong()
                                            .color(tk.text_primary),
                                    );
                                    ui.end_row();

                                    for row in &batch.row_reports {
                                        ui.label(
                                            RichText::new(format!("{}", row.row_number))
                                                .small()
                                                .color(tk.text_muted),
                                        );
                                        ui.horizontal(|ui| {
                                            let display_name = if row.config_name.trim().is_empty() {
                                                "(leer)"
                                            } else {
                                                row.config_name.as_str()
                                            };
                                            ui.label(
                                                RichText::new(display_name)
                                                    .small()
                                                    .strong()
                                                    .color(tk.text_primary),
                                            );
                                            if row.replaces_existing {
                                                ui.label(
                                                    RichText::new("Ersetzt")
                                                        .small()
                                                        .strong()
                                                        .color(tk.accent_warning),
                                                );
                                            }
                                            if row.replaces_active {
                                                ui.label(
                                                    RichText::new("[Aktiv]")
                                                        .small()
                                                        .strong()
                                                        .color(tk.accent_primary),
                                                );
                                            }
                                        });

                                        if row.valid {
                                            ui.label(
                                                RichText::new("OK").small().strong().color(
                                                    if is_stale { tk.text_muted } else { tk.accent_success },
                                                ),
                                            );
                                        } else {
                                            ui.label(
                                                RichText::new("FEHLER")
                                                    .small()
                                                    .strong()
                                                    .color(tk.accent_primary),
                                            );
                                        }

                                        if row.valid {
                                            let vol_txt = match row.volume_mm3 {
                                                Some(v) if v.is_finite() => {
                                                    format!("{:.2} cm³", v / 1000.0)
                                                }
                                                _ => "n/v".to_string(),
                                            };
                                            let mass_txt = match row.mass_grams {
                                                Some(m) if m.is_finite() => format!("{m:.1} g"),
                                                _ => "n/v".to_string(),
                                            };
                                            let detail = if row.warnings.is_empty() {
                                                format!("{vol_txt} | {mass_txt}")
                                            } else {
                                                format!(
                                                    "{vol_txt} | {mass_txt} | Warnung: {}",
                                                    row.warnings.join("; ")
                                                )
                                            };
                                            ui.label(RichText::new(detail).small().color(
                                                if row.warnings.is_empty() {
                                                    tk.text_primary
                                                } else {
                                                    tk.accent_warning
                                                },
                                            ));
                                        } else {
                                            let err_txt = if row.errors.is_empty() {
                                                "Validierung fehlgeschlagen".to_string()
                                            } else {
                                                row.errors.join(" | ")
                                            };
                                            ui.label(
                                                RichText::new(err_txt).small().color(tk.accent_primary),
                                            );
                                        }
                                        ui.end_row();
                                    }
                                });
                        });
                }

                // Explicit replace confirmation whenever existing configurations would be affected
                let has_conflicts = !batch.existing_conflicts.is_empty();
                let show_replace_checkbox = has_conflicts
                    && !matches!(
                        batch.request_identity.replace_policy,
                        DesignTableReplacePolicy::RejectExisting
                            | DesignTableReplacePolicy::AppendNewOnly
                    );
                let conflict_list = if has_conflicts {
                    Some(batch.existing_conflicts.join(", "))
                } else {
                    None
                };
                let replaces_active_flag = batch.replaces_active_config;

                if let Some(conflicts) = conflict_list {
                    ui.add_space(4.0);
                    Frame::NONE
                        .fill(tk.warning_bg)
                        .stroke(Stroke::new(1.0_f32, tk.accent_warning))
                        .corner_radius(CornerRadius::same(3))
                        .inner_margin(Margin::symmetric(5, 4))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(format!(
                                    "Bestehende Konfigurationen betroffen: {conflicts}"
                                ))
                                .small()
                                .strong()
                                .color(tk.accent_warning),
                            );
                            if replaces_active_flag {
                                ui.label(
                                    RichText::new(
                                        "Aktive Konfiguration wird ersetzt und neu aufgebaut.",
                                    )
                                    .small()
                                    .color(tk.accent_primary),
                                );
                            }
                            if show_replace_checkbox {
                                ui.checkbox(
                                    &mut dt.confirm_replace_existing,
                                    "Bestehende Konfigurationen ersetzen bestaetigen",
                                );
                            }
                        });
                }
            }

            if dt.staged_batch.is_some() {
                // Evaluate commit gate AFTER checkbox interaction so enabling takes effect on Frame 0!
                let commit_gate = dt.can_commit();
                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    let commit_btn = ui.add_enabled(
                        commit_gate.is_ok(),
                        egui::Button::new("Gueltige Tabelle atomar uebernehmen (1 Undo)").small(),
                    );
                    let commit_btn = match &commit_gate {
                        Ok(()) => commit_btn.on_hover_text(
                            "Uebernimmt alle geprueften Konfigurationen atomar als genau 1 Undo-Schritt",
                        ),
                        Err(reason) => commit_btn.on_disabled_hover_text(reason),
                    };
                    if commit_btn.clicked() {
                        *action = ConfigManagerAction::ConfirmCommitDesignTable;
                    }
                    if ui
                        .small_button("Vorschau verwerfen")
                        .on_hover_text(
                            "Verwirft die Design-Tabellen-Vorschau ohne Aenderung am Bauteil (0 Undo)",
                        )
                        .clicked()
                    {
                        *action = ConfigManagerAction::DiscardDesignTablePreview;
                    }
                });
            }
        });
    ui.add_space(6.0);
}

/// Tab 4: Dedicated Hainbuch CAD DimXpert / ISO Toleranz-Manager.
pub fn draw_dimxpert_manager_contents(
    ui: &mut egui::Ui,
    ctrl: &mut DocumentController,
    selection: &SelectionEngine,
    state: &mut DimXpertState,
) -> DimXpertAction {
    let tk = active_theme_tokens();
    state.sync_from_part_doc(&ctrl.doc);
    let mut action = DimXpertAction::None;
    let selected_face = {
        let pf = selection.primary_face();
        if pf != 0 {
            Some(pf)
        } else {
            None
        }
    };

    ui.horizontal(|ui| {
        draw_inline_icon(ui, CadIcon::Tolerance, 15.0, None);
        ui.label(
            RichText::new("Hainbuch CAD Toleranz-Manager")
                .size(13.5)
                .strong()
                .color(tk.text_primary),
        );
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                RichText::new("ISO 2768-mK")
                    .small()
                    .strong()
                    .color(tk.accent_info),
            );
        });
    });
    ui.separator();

    egui::ScrollArea::vertical()
        .id_salt("hainbuch_toleranz_scroll")
        .auto_shrink([false, false])
        .show(ui, |ui| {
            // 1. ISO 2768-mK General Tolerance Info Card
            Frame::NONE
                .fill(tk.surface_bg)
                .stroke(Stroke::new(1.0_f32, tk.border))
                .corner_radius(CornerRadius::same(3))
                .inner_margin(Margin::symmetric(6, 5))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new("Allgemeintoleranz (ISO 2768-mK)")
                            .small()
                            .strong()
                            .color(tk.text_primary),
                    );
                    ui.label(
                        RichText::new("Laengenmasse: Klasse m (+/-0,1 mm bis 6 mm; +/-0,2 mm bis 30 mm)")
                            .small()
                            .color(tk.text_muted),
                    );
                    ui.label(
                        RichText::new("Form & Lage: Klasse K | Oberflaeche: Ra 3,2 µm")
                            .small()
                            .color(tk.text_muted),
                    );
                });

            ui.add_space(6.0);

            // 2. Live Authoritative ISO Threads vs. Unverified Heuristic Core-Drill Hints
            let (auth_threads, heuristic_hints) =
                hainbuch_core::threads::partition_authoritative_and_heuristic_threads(
                    &ctrl.detected_threads,
                );
            egui::CollapsingHeader::new(
                RichText::new(format!(
                    "[G] Verifizierte ISO-Gewinde ({})",
                    auth_threads.len()
                ))
                .strong()
                .color(tk.text_primary),
            )
            .default_open(true)
            .show(ui, |ui| {
                if auth_threads.is_empty() {
                    ui.label(
                        RichText::new("(Keine verifizierten ISO-Gewinde im aktuellen Modell)")
                            .small()
                            .color(tk.text_muted),
                    );
                } else {
                    for t in &auth_threads {
                        let io_tag = if t.is_internal { "Innen" } else { "Aussen" };
                        let src_tag = match t.source {
                            ThreadDetectionSource::ExplicitFeature => "Feature",
                            ThreadDetectionSource::Modeled3DHelix => "3D-Helix",
                            ThreadDetectionSource::IsoCoreDrillMatch => "Kernloch",
                            ThreadDetectionSource::IsoExternalNominalMatch => "Aussen-ISO",
                        };
                        let is_sel =
                            t.face_id != 0 && selection.selected_faces.contains(&t.face_id);
                        let lbl = format!(
                            "{} x {:.2} ({io_tag}, {src_tag}) [F#{}]",
                            t.designation, t.pitch_mm, t.face_id
                        );
                        let tip = format!(
                            "Autoritatives Gewinde | Nenn-Ø {:.2} mm | Kern-Ø {:.2} mm | Tiefe {:.1} mm\nKlicken zum Hervorheben im 3D-Viewport",
                            t.nominal_dia_mm, t.core_dia_mm, t.length_mm
                        );
                        let resp = ui
                            .selectable_label(
                                is_sel,
                                RichText::new(lbl).small().color(if t.is_internal {
                                    tk.accent_info
                                } else {
                                    tk.accent_warning
                                }),
                            )
                            .on_hover_text(tip);
                        if resp.clicked() && t.face_id != 0 {
                            action = DimXpertAction::FocusFace(t.face_id);
                        }
                    }
                }
                if !heuristic_hints.is_empty() {
                    ui.add_space(4.0);
                    ui.colored_label(
                        tk.accent_warning,
                        RichText::new(format!(
                            "Heuristischer Kernloch-Hinweis (kein verifiziertes Gewinde) ({}):",
                            heuristic_hints.len()
                        ))
                        .small()
                        .strong(),
                    );
                    for h in &heuristic_hints {
                        let is_sel =
                            h.face_id != 0 && selection.selected_faces.contains(&h.face_id);
                        let lbl = format!(
                            "Hinweis: ~{} x {:.2} (Kernloch Ø{:.2} mm, unverifiziert) [F#{}]",
                            h.designation, h.pitch_mm, h.core_dia_mm, h.face_id
                        );
                        let tip = format!(
                            "Heuristischer Kernloch-Hinweis (kein verifiziertes Gewinde)!\nWird NICHT als Gewinde in Zeichnung (SVG/PDF/DXF), STEP AP242 oder CAM-Gewindeschneiden verwendet.\nFlaeche #{} | Kern-/Zylinder-Ø {:.2} mm",
                            h.face_id, h.core_dia_mm
                        );
                        let resp = ui
                            .selectable_label(
                                is_sel,
                                RichText::new(lbl).small().color(tk.text_muted),
                            )
                            .on_hover_text(tip);
                        if resp.clicked() && h.face_id != 0 {
                            action = DimXpertAction::FocusFace(h.face_id);
                        }
                    }
                }
            });

            ui.add_space(6.0);

            // 3. Interactive Datum A / B / C Tagging
            egui::CollapsingHeader::new(
                RichText::new(format!("[B] Bezuege / Datums ({})", state.datums.len()))
                    .strong()
                    .color(tk.text_primary),
            )
            .default_open(true)
            .show(ui, |ui| {
                let face_status = match selected_face {
                    Some(fid) => format!("Aktive Auswahl: Flaeche #{fid}"),
                    None => "Keine 3D-Flaeche gewaehlt (globaler Bezug)".to_string(),
                };
                ui.label(
                    RichText::new(face_status)
                        .small()
                        .color(if selected_face.is_some() {
                            tk.accent_success
                        } else {
                            tk.text_muted
                        }),
                );
                ui.horizontal(|ui| {
                    for preset in ["A", "B", "C"] {
                        if ui
                            .small_button(preset)
                            .on_hover_text(format!("Bezug {preset} auf gewaehlte Flaeche setzen"))
                            .clicked()
                        {
                            ctrl.push_undo_labeled(format!("PMI Bezug [{preset}]"));
                            state.add_datum(preset, selected_face);
                            state.write_to_part_doc(&mut ctrl.doc);
                            ctrl.doc.sync_pmi_bindings(&ctrl.mesh, &ctrl.tnp_registry);
                            ctrl.dirty = true;
                            state.pmi_changed = true;
                            action = DimXpertAction::Toast(match selected_face {
                                Some(fid) => format!("Bezug [{preset}] an Flaeche #{fid} gesetzt"),
                                None => format!("Bezug [{preset}] erstellt"),
                            });
                        }
                    }
                    ui.add(
                        egui::TextEdit::singleline(&mut state.new_datum_label)
                            .desired_width(34.0)
                            .hint_text("A"),
                    );
                    if ui.small_button("+ Bezug").clicked() {
                        let lbl = state.new_datum_label.trim().to_ascii_uppercase();
                        if !lbl.is_empty() {
                            ctrl.push_undo_labeled(format!("PMI Bezug [{lbl}]"));
                            if state.add_datum(lbl.clone(), selected_face) {
                                state.write_to_part_doc(&mut ctrl.doc);
                                ctrl.doc.sync_pmi_bindings(&ctrl.mesh, &ctrl.tnp_registry);
                                ctrl.dirty = true;
                                state.pmi_changed = true;
                                action =
                                    DimXpertAction::Toast(format!("Bezug [{lbl}] hinzugefuegt"));
                            }
                        }
                    }
                });

                let mut remove_datum_lbl: Option<String> = None;
                for d in &state.datums {
                    ui.horizontal(|ui| {
                        let face_txt = match d.face_id {
                            Some(fid) => format!("Flaeche #{fid}"),
                            None => "Allgemein".to_string(),
                        };
                        let is_sel = d
                            .face_id
                            .map(|fid| selection.selected_faces.contains(&fid))
                            .unwrap_or(false);
                        let resp = ui.selectable_label(
                            is_sel,
                            RichText::new(format!("[Bezug {}] - {face_txt}", d.label))
                                .small()
                                .strong()
                                .color(tk.text_primary),
                        );
                        if resp.clicked() {
                            if let Some(fid) = d.face_id {
                                action = DimXpertAction::FocusFace(fid);
                            }
                        }
                        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                            if ui
                                .small_button(RichText::new("X").color(tk.accent_primary))
                                .on_hover_text("Bezug entfernen")
                                .clicked()
                            {
                                remove_datum_lbl = Some(d.label.clone());
                            }
                        });
                    });
                }
                if let Some(lbl) = remove_datum_lbl {
                    ctrl.push_undo_labeled(format!("PMI Bezug [{lbl}] entfernen"));
                    if state.remove_datum(&lbl) {
                        state.write_to_part_doc(&mut ctrl.doc);
                        ctrl.dirty = true;
                        state.pmi_changed = true;
                    }
                }
            });

            ui.add_space(6.0);

            // 4. Form- & Lagetoleranzen (GD&T using ASCII `GdtSymbol::ascii_code()`)
            egui::CollapsingHeader::new(
                RichText::new(format!(
                    "[T] Form-/Lagetoleranzen ({})",
                    state.annotations.len()
                ))
                .strong()
                .color(tk.text_primary),
            )
            .default_open(true)
            .show(ui, |ui| {
                // Symbol dropdown (strictly ASCII code + Latin-1 German name)
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Typ:").small());
                    egui::ComboBox::from_id_salt("toleranz_gdt_symbol_cb")
                        .selected_text(format!(
                            "{} ({})",
                            state.new_symbol.ascii_code(),
                            state.new_symbol.label_de()
                        ))
                        .width(170.0)
                        .show_ui(ui, |ui| {
                            for sym in ALL_GDT_SYMBOLS {
                                ui.selectable_value(
                                    &mut state.new_symbol,
                                    sym,
                                    format!("{} - {}", sym.ascii_code(), sym.label_de()),
                                );
                            }
                        });
                });

                ui.horizontal(|ui| {
                    ui.label(RichText::new("Tol.:").small());
                    crate::ui::i18n::drag_length_mm_precision(
                        ui,
                        &mut state.new_tol_mm,
                        "",
                        0.005,
                        0.001..=5.0,
                        3,
                    );
                    if !matches!(state.new_symbol, GdtSymbol::Flatness) {
                        ui.label(RichText::new(crate::ui::i18n::t("Bezug:", "Datum:")).small());
                        ui.add(
                            egui::TextEdit::singleline(&mut state.new_datum_ref)
                                .desired_width(42.0)
                                .hint_text("A"),
                        );
                    }
                });

                let preview = DimXpertState::format_callout(
                    state.new_symbol,
                    state.new_tol_mm,
                    &state.new_datum_ref,
                );
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("Vorschau: {preview}"))
                            .small()
                            .color(tk.accent_info),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .small_button(RichText::new("+ Anheften").strong().color(tk.accent_success))
                            .on_hover_text(
                                "Toleranz an die gewaehlte 3D-Flaeche (oder Bauteil) anheften",
                            )
                            .clicked()
                        {
                            ctrl.push_undo_labeled(format!("PMI Toleranz {preview}"));
                            let id = state.add_annotation(
                                state.new_symbol,
                                state.new_tol_mm,
                                state.new_datum_ref.clone(),
                                selected_face,
                            );
                            state.write_to_part_doc(&mut ctrl.doc);
                            ctrl.doc.sync_pmi_bindings(&ctrl.mesh, &ctrl.tnp_registry);
                            ctrl.dirty = true;
                            state.pmi_changed = true;
                            action = DimXpertAction::Toast(format!(
                                "Toleranz #{id} {preview} hinzugefuegt"
                            ));
                        }
                    });
                });

                ui.add_space(4.0);
                if state.annotations.is_empty() {
                    ui.label(
                        RichText::new("(Noch keine GD&T-Toleranzen angeheftet)")
                            .small()
                            .color(tk.text_muted),
                    );
                } else {
                    let mut remove_id: Option<u32> = None;
                    let mut edited_entry: Option<(u32, f64, String)> = None;
                    for entry in &state.annotations {
                        let mut edit_tol = entry.tolerance_mm;
                        let mut edit_datum = entry.datum_ref.clone();
                        let mut row_changed = false;
                        Frame::NONE
                            .fill(tk.surface_bg)
                            .stroke(Stroke::new(1.0_f32, tk.border))
                            .corner_radius(CornerRadius::same(2))
                            .inner_margin(Margin::symmetric(5, 3))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    let face_tag = match entry.face_id {
                                        Some(fid) => format!("F#{fid}"),
                                        None => "Teil".to_string(),
                                    };
                                    let is_sel = entry
                                        .face_id
                                        .map(|fid| selection.selected_faces.contains(&fid))
                                        .unwrap_or(false);
                                    let resp = ui
                                        .selectable_label(
                                            is_sel,
                                            RichText::new(format!("{} ({face_tag})", entry.label))
                                                .small()
                                                .strong()
                                                .color(tk.text_primary),
                                        )
                                        .on_hover_text(format!(
                                            "{} | Toleranz {}{}",
                                            entry.symbol.label_de(),
                                            crate::ui::i18n::active_unit_system()
                                                .format_length(entry.tolerance_mm),
                                            if entry.datum_ref.is_empty() {
                                                String::new()
                                            } else {
                                                format!(" | Bezug {}", entry.datum_ref)
                                            }
                                        ));
                                    if resp.clicked() {
                                        if let Some(fid) = entry.face_id {
                                            action = DimXpertAction::FocusFace(fid);
                                        }
                                    }
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            if ui
                                                .small_button(RichText::new("X").color(tk.accent_primary))
                                                .on_hover_text("Toleranz entfernen")
                                                .clicked()
                                            {
                                                remove_id = Some(entry.id);
                                            }
                                            if !matches!(entry.symbol, GdtSymbol::Flatness)
                                                && ui
                                                    .add(
                                                        egui::TextEdit::singleline(&mut edit_datum)
                                                            .desired_width(28.0)
                                                            .hint_text("A"),
                                                    )
                                                    .changed()
                                            {
                                                row_changed = true;
                                            }
                                            if crate::ui::i18n::drag_length_mm_precision(
                                                ui,
                                                &mut edit_tol,
                                                "",
                                                0.005,
                                                0.001..=5.0,
                                                3,
                                            )
                                            .changed()
                                            {
                                                row_changed = true;
                                            }
                                        },
                                    );
                                });
                            });
                        if row_changed {
                            edited_entry = Some((entry.id, edit_tol, edit_datum));
                        }
                        ui.add_space(2.0);
                    }
                    if let Some((eid, new_tol, new_datum)) = edited_entry {
                        ctrl.push_undo_labeled("PMI Toleranz bearbeiten");
                        if let Some(e) = state.annotations.iter_mut().find(|a| a.id == eid) {
                            e.tolerance_mm = new_tol.clamp(0.001, 50.0);
                            e.datum_ref = if matches!(e.symbol, GdtSymbol::Flatness) {
                                String::new()
                            } else {
                                new_datum.trim().to_ascii_uppercase()
                            };
                            e.label =
                                DimXpertState::format_callout(e.symbol, e.tolerance_mm, &e.datum_ref);
                        }
                        state.write_to_part_doc(&mut ctrl.doc);
                        ctrl.doc.sync_pmi_bindings(&ctrl.mesh, &ctrl.tnp_registry);
                        ctrl.dirty = true;
                        state.pmi_changed = true;
                    }
                    if let Some(id) = remove_id {
                        ctrl.push_undo_labeled("PMI Toleranz entfernen");
                        if state.remove_annotation(id) {
                            state.write_to_part_doc(&mut ctrl.doc);
                            ctrl.doc.sync_pmi_bindings(&ctrl.mesh, &ctrl.tnp_registry);
                            ctrl.dirty = true;
                            state.pmi_changed = true;
                        }
                    }
                }
            });

            ui.add_space(6.0);

            // 5. Live 3D B-Rep Rundlauf (TIR) & GD&T-Pruefer
            egui::CollapsingHeader::new(
                RichText::new("[M] 3D-B-Rep Rundlauf (TIR) & GD&T-Pruefer")
                    .strong()
                    .color(tk.text_primary),
            )
            .default_open(true)
            .show(ui, |ui| {
                let has_model_datum_a = ctrl
                    .doc
                    .pmi_datums
                    .iter()
                    .any(|d| d.letter.trim().eq_ignore_ascii_case("A"));
                let datum_a_face = if has_model_datum_a {
                    None
                } else {
                    state
                        .datums
                        .iter()
                        .find(|d| d.label.eq_ignore_ascii_case("A"))
                        .and_then(|d| d.face_id)
                };
                if ui
                    .add_enabled(
                        ctrl.solid.is_some(),
                        egui::Button::new(
                            RichText::new("3D-Rundlauf & GD&T pruefen")
                                .strong()
                                .color(tk.accent_info),
                        ),
                    )
                    .on_hover_text(
                        "Prueft alle B-Rep Flaechen auf Rundlauf (TIR), Planschlag, Ebenheit, Konzentrizitaet & PMI GD&T mit TNP-Bindung",
                    )
                    .clicked()
                {
                    if let Some(ref solid) = ctrl.solid {
                        let rep = inspect_brep_metrology_adaptive_with_tnp(
                            solid,
                            &ctrl.mesh,
                            &ctrl.doc.pmi_datums,
                            &ctrl.doc.pmi_gdt,
                            datum_a_face,
                            Some(&ctrl.tnp_registry),
                        );
                        let pass_str = match rep.overall_status {
                            MetrologyStatus::Pass => format!(
                                "PASS ({}, TIR {:.2} um)",
                                crate::workspaces::sanitize_ui_text(&rep.soll_ist_summary()),
                                rep.max_radial_runout_um
                            ),
                            MetrologyStatus::Fail => format!(
                                "FAIL ({}, TIR {:.2} um)",
                                crate::workspaces::sanitize_ui_text(&rep.soll_ist_summary()),
                                rep.max_radial_runout_um
                            ),
                            MetrologyStatus::NotVerified => format!(
                                "NOT_VERIFIED ({}, TIR {:.2} um)",
                                crate::workspaces::sanitize_ui_text(&rep.soll_ist_summary()),
                                rep.max_radial_runout_um
                            ),
                        };
                        state.metrology_report = Some(rep);
                        state.metrology_mesh_rev = ctrl.mesh_revision;
                        action = DimXpertAction::Toast(format!("3D-Metrologie: {pass_str}"));
                    }
                }

                if let Some(ref rep) = state.metrology_report {
                    if state.metrology_mesh_rev != ctrl.mesh_revision {
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new("Modell geaendert - bitte erneut pruefen.").small(),
                        );
                    }
                    let datum_a_lbl = match rep.datum_axis_face_id {
                        Some(fid) => format!("Bezugsachse A: Flaeche #{fid}"),
                        None => "Bezugsachse A: Unaufgeloest / Auto".to_string(),
                    };
                    let datum_a_resp = ui.selectable_label(
                        rep.datum_axis_face_id
                            .is_some_and(|fid| selection.selected_faces.contains(&fid)),
                        RichText::new(format!(
                            "{datum_a_lbl} ({:.2}, {:.2}, {:.2})",
                            rep.datum_axis_dir[0], rep.datum_axis_dir[1], rep.datum_axis_dir[2]
                        ))
                        .small()
                        .strong()
                        .color(tk.text_primary),
                    );
                    if datum_a_resp.clicked() {
                        if let Some(fid) = rep.datum_axis_face_id {
                            action = DimXpertAction::FocusFace(fid);
                        }
                    }

                    if !rep.resolved_datums.is_empty() {
                        for d in &rep.resolved_datums {
                            let fstr = d
                                .resolved_face_id
                                .map(|fid| format!("F#{fid}"))
                                .unwrap_or_else(|| "UNAUFGELOEST".into());
                            let col = match d.status {
                                MetrologyStatus::Pass => tk.accent_success,
                                MetrologyStatus::Fail => tk.accent_primary,
                                MetrologyStatus::NotVerified => tk.accent_warning,
                            };
                            ui.colored_label(
                                col,
                                RichText::new(format!(
                                    "Bezug {} -> {} [{:?}]",
                                    d.letter, fstr, d.method
                                ))
                                .small(),
                            )
                            .on_hover_text(crate::workspaces::sanitize_ui_text(&d.detail));
                        }
                    }

                    egui::Grid::new("dimxpert_metrology_summary_grid")
                        .striped(true)
                        .spacing([8.0, 2.0])
                        .show(ui, |ui| {
                            ui.label(RichText::new("Max Radial-Rundlauf:").small());
                            ui.label(
                                RichText::new(format!("{:.2} um", rep.max_radial_runout_um))
                                    .small()
                                    .strong(),
                            );
                            ui.end_row();
                            ui.label(RichText::new("Max Planschlag:").small());
                            ui.label(
                                RichText::new(format!("{:.2} um", rep.max_axial_runout_um))
                                    .small()
                                    .strong(),
                            );
                            ui.end_row();
                            ui.label(RichText::new("Max Ebenheit:").small());
                            ui.label(
                                RichText::new(format!("{:.2} um", rep.max_flatness_um))
                                    .small()
                                    .strong(),
                            );
                            ui.end_row();
                            ui.label(RichText::new("Max Konzentrizitaet:").small());
                            ui.label(
                                RichText::new(format!("{:.2} um", rep.max_concentricity_um))
                                    .small()
                                    .strong(),
                            );
                            ui.end_row();
                        });

                    ui.add_space(4.0);
                    let (ov_lbl, ov_col) = match rep.overall_status {
                        MetrologyStatus::Pass => ("GESAMT: PASS", tk.accent_success),
                        MetrologyStatus::Fail => ("GESAMT: FAIL", tk.accent_primary),
                        MetrologyStatus::NotVerified => ("GESAMT: NOT_VERIFIED", tk.accent_warning),
                    };
                    ui.colored_label(ov_col, RichText::new(ov_lbl).small().strong());
                    ui.label(
                        RichText::new(format!(
                            "Soll-Ist: {}",
                            crate::workspaces::sanitize_ui_text(&rep.soll_ist_summary())
                        ))
                        .small()
                        .color(tk.text_primary),
                    );
                    if rep.gdt_checks.is_empty() {
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(
                                "(0 GD&T-Pruefungen -> NOT_VERIFIED - oben PMI anheften fuer Normpruefung)",
                            )
                            .small(),
                        );
                    } else {
                        egui::Grid::new("dimxpert_gdt_checks_grid")
                            .striped(true)
                            .spacing([6.0, 2.0])
                            .show(ui, |ui| {
                                ui.label(RichText::new("GD&T").small().strong());
                                ui.label(RichText::new("Bindung").small().strong());
                                ui.label(RichText::new("Ist/Tol").small().strong());
                                ui.label(RichText::new("Stat.").small().strong());
                                ui.end_row();
                                for chk in &rep.gdt_checks {
                                    let tag = if chk.datum.is_empty() {
                                        chk.symbol.ascii_code().to_string()
                                    } else {
                                        format!("{}|{}", chk.symbol.ascii_code(), chk.datum)
                                    };
                                    let target_fid = chk.resolved_target_face_id.or(chk.face_id);
                                    let datum_fid = chk.resolved_datum_face_id;
                                    let is_sel = target_fid
                                        .is_some_and(|fid| selection.selected_faces.contains(&fid));
                                    let trace_lbl = if let Some(ref tr) = chk.binding_trace {
                                        let t_s = target_fid
                                            .map(|f| format!("F#{f}"))
                                            .unwrap_or_else(|| "?".into());
                                        if let Some(ref dl) = tr.datum_letter {
                                            let d_s = datum_fid
                                                .map(|f| format!("F#{f}"))
                                                .unwrap_or_else(|| "?".into());
                                            format!(
                                                "{t_s}({:?})/{dl}:{d_s}({:?})",
                                                tr.target_method, tr.datum_method
                                            )
                                        } else {
                                            format!("{t_s}({:?})", tr.target_method)
                                        }
                                    } else {
                                        format!("{:?}", GdtBindingMethod::Unresolved)
                                    };
                                    let detail_clean = if let Some(ref tr) = chk.binding_trace {
                                        format!(
                                            "{}\nZiel: {}\nBezug: {}",
                                            crate::workspaces::sanitize_ui_text(&chk.detail_de),
                                            crate::workspaces::sanitize_ui_text(&tr.target_detail),
                                            crate::workspaces::sanitize_ui_text(&tr.datum_detail)
                                        )
                                    } else {
                                        crate::workspaces::sanitize_ui_text(&chk.detail_de)
                                    };
                                    let resp = ui
                                        .selectable_label(is_sel, RichText::new(tag).small().strong())
                                        .on_hover_text(&detail_clean);
                                    if resp.clicked() {
                                        if let Some(fid) = target_fid {
                                            action = DimXpertAction::FocusFace(fid);
                                        }
                                    }
                                    ui.label(RichText::new(trace_lbl).small().color(tk.text_muted))
                                        .on_hover_text(&detail_clean);
                                    if chk.status == MetrologyStatus::NotVerified {
                                        ui.label(
                                            RichText::new(format!("N/V/{:.3}", chk.tolerance_mm))
                                                .small(),
                                        );
                                        ui.colored_label(
                                            tk.accent_warning,
                                            RichText::new("NOT_VERIFIED").small().strong(),
                                        );
                                    } else {
                                        ui.label(
                                            RichText::new(format!(
                                                "{:.3}/{:.3}",
                                                chk.measured_mm, chk.tolerance_mm
                                            ))
                                            .small(),
                                        );
                                        if chk.status == MetrologyStatus::Pass {
                                            ui.colored_label(
                                                tk.accent_success,
                                                RichText::new("PASS").small().strong(),
                                            );
                                        } else {
                                            ui.colored_label(
                                                tk.accent_primary,
                                                RichText::new("FAIL").small().strong(),
                                            );
                                        }
                                    }
                                    ui.end_row();
                                }
                            });
                    }
                } else {
                    ui.label(
                        RichText::new("Klicke auf '3D-Rundlauf & GD&T pruefen' fuer eine Live-Analyse.")
                            .small()
                            .color(tk.text_muted),
                    );
                }
            });

            ui.add_space(6.0);

            // 6. Interactive ISO 2768-1 / 2768-2 General Tolerance Calculator
            egui::CollapsingHeader::new(
                RichText::new("[I] ISO 2768-1 / 2768-2 Allgemeintoleranz-Rechner")
                    .strong()
                    .color(tk.text_primary),
            )
            .default_open(false)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Nennmass:").small());
                    ui.add(
                        egui::DragValue::new(&mut state.iso2768_nominal_mm)
                            .speed(0.5)
                            .range(0.5..=4000.0)
                            .suffix(" mm"),
                    );
                });
                ui.horizontal(|ui| {
                    ui.label(RichText::new("2768-1:").small());
                    egui::ComboBox::from_id_salt("iso2768_lin_cb")
                        .selected_text(state.iso2768_linear_class.code())
                        .width(44.0)
                        .show_ui(ui, |ui| {
                            for cls in [
                                Iso2768LinearClass::Fine,
                                Iso2768LinearClass::Medium,
                                Iso2768LinearClass::Coarse,
                                Iso2768LinearClass::VeryCoarse,
                            ] {
                                ui.selectable_value(
                                    &mut state.iso2768_linear_class,
                                    cls,
                                    cls.code(),
                                );
                            }
                        });
                    ui.label(RichText::new("2768-2:").small());
                    egui::ComboBox::from_id_salt("iso2768_geom_cb")
                        .selected_text(state.iso2768_geom_class.code())
                        .width(44.0)
                        .show_ui(ui, |ui| {
                            for cls in [
                                Iso2768GeomClass::H,
                                Iso2768GeomClass::K,
                                Iso2768GeomClass::L,
                            ] {
                                ui.selectable_value(
                                    &mut state.iso2768_geom_class,
                                    cls,
                                    cls.code(),
                                );
                            }
                        });
                });
                ui.add_space(3.0);
                let nom = state.iso2768_nominal_mm;
                let lc = state.iso2768_linear_class;
                let gc = state.iso2768_geom_class;
                let fmt_pm = |opt: Option<f64>| match opt {
                    Some(v) => format!("+/- {v:.2} mm"),
                    None => "-".to_string(),
                };
                let fmt_lim = |opt: Option<f64>| match opt {
                    Some(v) => format!("{v:.2} mm"),
                    None => "-".to_string(),
                };
                let fmt_deg = |opt: Option<f64>| match opt {
                    Some(v) => format!("+/- {v:.3} deg"),
                    None => "-".to_string(),
                };
                egui::Grid::new("iso2768_calc_grid")
                    .striped(true)
                    .spacing([8.0, 2.0])
                    .show(ui, |ui| {
                        ui.label(RichText::new("Laengenmass:").small());
                        ui.label(
                            RichText::new(fmt_pm(iso2768_linear_limit_mm(nom, lc)))
                                .small()
                                .strong(),
                        );
                        ui.end_row();
                        ui.label(RichText::new("Fase / Radius:").small());
                        ui.label(
                            RichText::new(fmt_pm(iso2768_chamfer_radius_limit_mm(nom, lc)))
                                .small()
                                .strong(),
                        );
                        ui.end_row();
                        ui.label(RichText::new("Winkel (kurz):").small());
                        ui.label(
                            RichText::new(fmt_deg(iso2768_angular_limit_deg(nom, lc)))
                                .small()
                                .strong(),
                        );
                        ui.end_row();
                        ui.label(RichText::new("Ebenheit/Geradh.:").small());
                        ui.label(
                            RichText::new(fmt_lim(iso2768_flatness_straightness_mm(nom, gc)))
                                .small()
                                .strong(),
                        );
                        ui.end_row();
                        ui.label(RichText::new("Rechtwinkligkeit:").small());
                        ui.label(
                            RichText::new(fmt_lim(iso2768_perpendicularity_mm(nom, gc)))
                                .small()
                                .strong(),
                        );
                        ui.end_row();
                        ui.label(RichText::new("Symmetrie:").small());
                        ui.label(
                            RichText::new(fmt_lim(iso2768_symmetry_mm(nom, gc)))
                                .small()
                                .strong(),
                        );
                        ui.end_row();
                        ui.label(RichText::new("Rundlauf (2768-2):").small());
                        ui.label(
                            RichText::new(format!("{:.2} mm", iso2768_runout_mm(gc)))
                                .small()
                                .strong(),
                        );
                        ui.end_row();
                    });
            });

            ui.add_space(6.0);

            // 7. Interactive 1D Tolerance Stack-Up (Worst-Case + RSS 3-Sigma + Cpk)
            egui::CollapsingHeader::new(
                RichText::new(format!(
                    "[K] 1D-Toleranzkette (WC + RSS 3-Sigma, {})",
                    state.stackup_links.len()
                ))
                .strong()
                .color(tk.text_primary),
            )
            .default_open(false)
            .show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.checkbox(&mut state.stackup_use_target_min, "Min:");
                    ui.add_enabled(
                        state.stackup_use_target_min,
                        egui::DragValue::new(&mut state.stackup_target_min_mm)
                            .speed(0.01)
                            .fixed_decimals(3)
                            .suffix(" mm"),
                    );
                });
                ui.horizontal(|ui| {
                    ui.checkbox(&mut state.stackup_use_target_max, "Max:");
                    ui.add_enabled(
                        state.stackup_use_target_max,
                        egui::DragValue::new(&mut state.stackup_target_max_mm)
                            .speed(0.01)
                            .fixed_decimals(3)
                            .suffix(" mm"),
                    );
                });
                ui.add_space(3.0);

                let mut remove_idx: Option<usize> = None;
                let link_count = state.stackup_links.len();
                for (idx, link) in state.stackup_links.iter_mut().enumerate() {
                    Frame::NONE
                        .fill(tk.surface_bg)
                        .stroke(Stroke::new(1.0_f32, tk.border))
                        .corner_radius(CornerRadius::same(2))
                        .inner_margin(Margin::symmetric(4, 3))
                        .show(ui, |ui| {
                            ui.horizontal(|ui| {
                                let sign_lbl = if link.sign < 0 { "-" } else { "+" };
                                if ui
                                    .small_button(RichText::new(sign_lbl).strong().color(tk.accent_info))
                                    .on_hover_text("Vorzeichen in Schliessmass-Gleichung (+ / -)")
                                    .clicked()
                                {
                                    link.sign = if link.sign < 0 { 1 } else { -1 };
                                }
                                ui.add(
                                    egui::TextEdit::singleline(&mut link.name)
                                        .desired_width(135.0)
                                        .hint_text("Glied"),
                                );
                                ui.with_layout(
                                    egui::Layout::right_to_left(egui::Align::Center),
                                    |ui| {
                                        if link_count > 1
                                            && ui
                                                .small_button(RichText::new("X").color(tk.accent_primary))
                                                .on_hover_text("Glied entfernen")
                                                .clicked()
                                        {
                                            remove_idx = Some(idx);
                                        }
                                    },
                                );
                            });
                            ui.horizontal_wrapped(|ui| {
                                ui.add(
                                    egui::DragValue::new(&mut link.nominal_mm)
                                        .prefix("N ")
                                        .speed(0.1)
                                        .fixed_decimals(2),
                                );
                                ui.add(
                                    egui::DragValue::new(&mut link.plus_tol_mm)
                                        .prefix("+")
                                        .speed(0.005)
                                        .fixed_decimals(3)
                                        .range(-5.0..=5.0),
                                );
                                ui.add(
                                    egui::DragValue::new(&mut link.minus_tol_mm)
                                        .prefix("-")
                                        .speed(0.005)
                                        .fixed_decimals(3)
                                        .range(-5.0..=5.0),
                                );
                                ui.add(
                                    egui::DragValue::new(&mut link.process_cpk)
                                        .prefix("Cpk ")
                                        .speed(0.05)
                                        .fixed_decimals(2)
                                        .range(0.33..=3.0),
                                );
                            });
                        });
                    ui.add_space(2.0);
                }
                if let Some(ri) = remove_idx {
                    state.stackup_links.remove(ri);
                }
                ui.horizontal(|ui| {
                    if ui
                        .small_button(RichText::new("+ Glied hinzufuegen").color(tk.accent_success))
                        .clicked()
                    {
                        let n = state.stackup_links.len() + 1;
                        state.stackup_links.push(ToleranceChainLink {
                            name: format!("Massglied {n}"),
                            nominal_mm: 10.0,
                            plus_tol_mm: 0.02,
                            minus_tol_mm: -0.02,
                            sign: 1,
                            process_cpk: 1.33,
                        });
                    }
                    if ui.small_button("Standard").clicked() {
                        state.stackup_links = default_tolerance_chain_links();
                        state.stackup_use_target_min = true;
                        state.stackup_target_min_mm = 1.90;
                        state.stackup_use_target_max = true;
                        state.stackup_target_max_mm = 2.10;
                    }
                });

                ui.add_space(4.0);
                let tmin = state
                    .stackup_use_target_min
                    .then_some(state.stackup_target_min_mm);
                let tmax = state
                    .stackup_use_target_max
                    .then_some(state.stackup_target_max_mm);
                let rep = compute_tolerance_stackup(&state.stackup_links, tmin, tmax);

                egui::Grid::new("dimxpert_stackup_res_grid")
                    .striped(true)
                    .spacing([6.0, 2.0])
                    .show(ui, |ui| {
                        ui.label(RichText::new("Nenn / Mittel:").small());
                        ui.label(
                            RichText::new(format!(
                                "{:.3} / {:.3} mm",
                                rep.nominal_mm, rep.mean_mm
                            ))
                            .small()
                            .strong(),
                        );
                        ui.end_row();
                        ui.label(RichText::new("Worst-Case:").small());
                        ui.colored_label(
                            if rep.worst_case_passes {
                                tk.accent_success
                            } else {
                                tk.accent_primary
                            },
                            RichText::new(format!(
                                "{:.3}..{:.3} [{}]",
                                rep.worst_case_min_mm,
                                rep.worst_case_max_mm,
                                if rep.worst_case_passes { "OK" } else { "FAIL" }
                            ))
                            .small()
                            .strong(),
                        );
                        ui.end_row();
                        ui.label(RichText::new("RSS 3-Sigma:").small());
                        ui.colored_label(
                            if rep.rss_passes {
                                tk.accent_success
                            } else {
                                tk.accent_primary
                            },
                            RichText::new(format!(
                                "{:.3}..{:.3} [{}]",
                                rep.rss_min_mm,
                                rep.rss_max_mm,
                                if rep.rss_passes { "OK" } else { "FAIL" }
                            ))
                            .small()
                            .strong(),
                        );
                        ui.end_row();
                        ui.label(RichText::new("Cpk / Ausschuss:").small());
                        let cpk_col = if rep.cpk >= 1.33 {
                            tk.accent_success
                        } else if rep.cpk >= 1.0 {
                            tk.accent_warning
                        } else {
                            tk.accent_primary
                        };
                        ui.colored_label(
                            cpk_col,
                            RichText::new(format!(
                                "Cpk {:.2} | {:.1} PPM",
                                rep.cpk, rep.reject_ppm
                            ))
                            .small()
                            .strong(),
                        );
                        ui.end_row();
                    });

                if !rep.contributors.is_empty() {
                    ui.add_space(3.0);
                    ui.label(
                        RichText::new("Varianz-Anteile (RSS % / WC %):")
                            .small()
                            .strong()
                            .color(tk.text_primary),
                    );
                    for c in &rep.contributors {
                        let s = if c.sign < 0 { "-" } else { "+" };
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "[{s}] {}: {:.1}% (WC {:.1}%)",
                                    c.name, c.rss_variance_share_pct, c.worst_case_share_pct
                                ))
                                .small(),
                            );
                        });
                        let frac = (c.rss_variance_share_pct / 100.0).clamp(0.0, 1.0) as f32;
                        ui.add(
                            egui::ProgressBar::new(frac)
                                .fill(CAD_BLUE)
                                .desired_width(210.0)
                                .desired_height(6.0),
                        );
                    }
                }
            });
        });

    action
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dimxpert_state_crud_for_datums_and_gdt_annotations() {
        let mut st = DimXpertState::default();
        assert_eq!(st.new_symbol, GdtSymbol::Flatness);
        assert!(st.annotations.is_empty());
        assert!(st.datums.is_empty());

        // Add datums A and B; auto-advances label A -> B -> C
        assert!(st.add_datum("a", Some(12)));
        assert_eq!(st.datums.len(), 1);
        assert_eq!(st.datums[0].label, "A");
        assert_eq!(st.datums[0].face_id, Some(12));
        assert_eq!(st.new_datum_label, "B");

        // Updating existing datum A replaces face_id without duplicating
        assert!(st.add_datum("A", Some(15)));
        assert_eq!(st.datums.len(), 1);
        assert_eq!(st.datums[0].face_id, Some(15));

        assert!(st.add_datum("B", Some(20)));
        assert_eq!(st.datums.len(), 2);
        assert_eq!(st.new_datum_label, "C");

        // Empty datum is rejected
        assert!(!st.add_datum("   ", None));

        // Add GD&T annotations with strictly ASCII callout labels
        let id1 = st.add_annotation(GdtSymbol::Flatness, 0.02, "A", Some(15));
        let id2 = st.add_annotation(GdtSymbol::Perpendicularity, 0.05, "a", Some(20));
        let id3 = st.add_annotation(GdtSymbol::Position, 0.10, "A|B", Some(20));
        assert_eq!(id1, 1);
        assert_eq!(id2, 2);
        assert_eq!(id3, 3);
        assert_eq!(st.annotations[0].label, "[FLAT | 0.020]");
        assert_eq!(st.annotations[1].label, "[PERP | 0.050 | A]");
        assert_eq!(st.annotations[2].label, "[POS | 0.100 | A|B]");

        // Face query
        assert_eq!(st.annotations_for_face(20).len(), 2);
        assert_eq!(st.annotations_for_face(99).len(), 0);

        // Delete annotation & datum
        assert!(st.remove_annotation(id2));
        assert!(!st.remove_annotation(999));
        assert_eq!(st.annotations.len(), 2);

        assert!(st.remove_datum("A"));
        assert!(!st.remove_datum("Z"));
        assert_eq!(st.datums.len(), 1);
    }

    #[test]
    fn left_manager_tab_routing_and_ascii_labels() {
        // Pending command overrides active tab to PropertyManager
        assert_eq!(
            effective_left_tab(LeftManagerTab::FeatureManager, true),
            LeftManagerTab::PropertyManager
        );
        assert_eq!(
            effective_left_tab(LeftManagerTab::DimXpertManager, true),
            LeftManagerTab::PropertyManager
        );
        assert_eq!(
            effective_left_tab(LeftManagerTab::ConfigurationManager, false),
            LeftManagerTab::ConfigurationManager
        );

        // All tab labels, rail codes, and GD&T callouts must be strictly ASCII + Latin-1
        for tab in [
            LeftManagerTab::FeatureManager,
            LeftManagerTab::PropertyManager,
            LeftManagerTab::ConfigurationManager,
            LeftManagerTab::DimXpertManager,
        ] {
            let lbl = left_tab_label(tab);
            assert!(lbl.chars().all(|c| (c as u32) <= 0xFF));
            let code = left_tab_rail_code(tab);
            assert!(code.chars().all(|c| (c as u32) <= 0xFF));
        }

        for sym in ALL_GDT_SYMBOLS {
            let callout = DimXpertState::format_callout(sym, 0.05, "A");
            assert!(
                callout.is_ascii(),
                "GD&T callout must be pure ASCII: {callout}"
            );
            assert!(
                sym.label_de().chars().all(|c| (c as u32) <= 0xFF),
                "GD&T German label must be Latin-1: {}",
                sym.label_de()
            );
        }
    }

    #[test]
    fn duplicate_config_name_avoids_collisions() {
        let mut existing = vec![PartConfiguration {
            name: "Standard".to_string(),
            suppressed_features: vec![],
            parameter_overrides: Default::default(),
            material_override: None,
        }];
        let first = next_duplicate_config_name("Standard", &existing);
        assert_eq!(first, "Standard (Kopie)");
        existing.push(PartConfiguration {
            name: first,
            suppressed_features: vec![],
            parameter_overrides: Default::default(),
            material_override: None,
        });
        let second = next_duplicate_config_name("Standard", &existing);
        assert_eq!(second, "Standard (Kopie 2)");
    }

    #[test]
    fn draw_left_manager_panel_renders_all_four_tabs_and_collapsed_rail_without_panic() {
        let ctx = egui::Context::default();
        let mut ctrl =
            DocumentController::new(hainbuch_core::PartDocument::sample_hainbuch_flange());
        let mut panels = PanelVisibility::default();
        let mut tree_state = FeatureManagerState::default();
        let mut pending_cmd: Option<PendingFeatureCmd> = None;
        let selection = SelectionEngine::default();
        let mut section = SectionViewManager::default();
        let mut cfg_state = ConfigManagerState::default();
        let mut dimxpert = DimXpertState::default();
        dimxpert.add_datum("A", Some(1));
        dimxpert.add_annotation(GdtSymbol::Perpendicularity, 0.02, "A", Some(1));

        for tab in [
            LeftManagerTab::FeatureManager,
            LeftManagerTab::PropertyManager,
            LeftManagerTab::ConfigurationManager,
            LeftManagerTab::DimXpertManager,
        ] {
            panels.select_left_tab(tab);
            let _ = ctx.run(egui::RawInput::default(), |ctx| {
                let out = draw_left_manager_panel(
                    ctx,
                    &mut ctrl,
                    &mut panels,
                    &mut tree_state,
                    &mut pending_cmd,
                    &selection,
                    &mut section,
                    &mut cfg_state,
                    &mut dimxpert,
                );
                assert!(matches!(out.config_action, ConfigManagerAction::None));
                assert!(matches!(out.dimxpert_action, DimXpertAction::None));
            });
        }

        // Collapsed rail render
        panels.show_feature_manager = false;
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            let _ = draw_left_manager_panel(
                ctx,
                &mut ctrl,
                &mut panels,
                &mut tree_state,
                &mut pending_cmd,
                &selection,
                &mut section,
                &mut cfg_state,
                &mut dimxpert,
            );
        });
    }

    #[test]
    fn dimxpert_metrology_iso2768_and_stackup_render_cleanly() {
        let mut ctrl =
            DocumentController::new(hainbuch_core::PartDocument::sample_hainbuch_flange());
        let mut dimxpert = DimXpertState::default();
        assert_eq!(dimxpert.stackup_links.len(), 3);
        assert_eq!(dimxpert.iso2768_linear_class, Iso2768LinearClass::Medium);
        assert_eq!(dimxpert.iso2768_geom_class, Iso2768GeomClass::K);

        let stack = compute_tolerance_stackup(
            &dimxpert.stackup_links,
            Some(dimxpert.stackup_target_min_mm),
            Some(dimxpert.stackup_target_max_mm),
        );
        assert!((stack.nominal_mm - 2.0).abs() < 1e-9);
        assert!(stack.worst_case_passes);
        assert!(stack.rss_passes);
        assert!(stack.cpk > 1.3);

        // Populate live 3D B-Rep metrology report and render Tab 4 headlessly
        if let Some(ref solid) = ctrl.solid {
            dimxpert.metrology_report = Some(inspect_brep_metrology_adaptive_with_tnp(
                solid,
                &ctrl.mesh,
                &ctrl.doc.pmi_datums,
                &ctrl.doc.pmi_gdt,
                None,
                Some(&ctrl.tnp_registry),
            ));
            dimxpert.metrology_mesh_rev = ctrl.mesh_revision;
        }
        assert!(dimxpert.metrology_report.is_some());

        let ctx = egui::Context::default();
        let mut panels = PanelVisibility::default();
        panels.select_left_tab(LeftManagerTab::DimXpertManager);
        let mut tree_state = FeatureManagerState::default();
        let mut pending_cmd: Option<PendingFeatureCmd> = None;
        let selection = SelectionEngine::default();
        let mut section = SectionViewManager::default();
        let mut cfg_state = ConfigManagerState::default();

        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            let _ = draw_left_manager_panel(
                ctx,
                &mut ctrl,
                &mut panels,
                &mut tree_state,
                &mut pending_cmd,
                &selection,
                &mut section,
                &mut cfg_state,
                &mut dimxpert,
            );
        });
    }

    fn collect_text_shapes(out: &egui::FullOutput) -> Vec<(String, egui::Rect, Option<Color32>)> {
        fn walk(shape: &egui::Shape, acc: &mut Vec<(String, egui::Rect, Option<Color32>)>) {
            match shape {
                egui::Shape::Text(ts) => {
                    let color = if ts.override_text_color.is_some() {
                        ts.override_text_color
                    } else {
                        ts.galley.job.sections.first().map(|sec| sec.format.color)
                    };
                    let rect = egui::Rect::from_min_size(ts.pos, ts.galley.size());
                    acc.push((ts.galley.text().to_string(), rect, color));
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

    fn test_raw_input() -> egui::RawInput {
        egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::Vec2::new(1000.0, 1600.0),
            )),
            ..Default::default()
        }
    }

    fn click_raw_input(pos: egui::Pos2) -> egui::RawInput {
        let mut raw = test_raw_input();
        raw.events.push(egui::Event::PointerMoved(pos));
        raw.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        raw.events.push(egui::Event::PointerButton {
            pos,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        raw
    }

    fn run_config_manager_frame(
        ctx: &egui::Context,
        raw: egui::RawInput,
        ctrl: &DocumentController,
        state: &mut ConfigManagerState,
    ) -> (egui::FullOutput, ConfigManagerAction) {
        let mut act = ConfigManagerAction::None;
        let out = ctx.run(raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                act = draw_configuration_manager_contents(ui, ctrl, state);
            });
        });
        (out, act)
    }

    #[test]
    fn config_manager_design_table_preview_frame0_stale_blocking_and_replace_confirmation() {
        use hainbuch_core::design_table::{
            stage_design_table_csv_cancellable, DesignTableValidationOptions,
        };

        let mut base = hainbuch_core::PartDocument::sample_hainbuch_flange();
        base.save_configuration("DN110_Standard");
        let mut ctrl = DocumentController::new(base);
        let opts = DesignTableValidationOptions::default();

        // Stage CSV replacing existing active configuration + adding a new one
        let csv = "\
ConfigName,Flansch_D,Flansch_H,$MATERIAL
DN110_Standard,110,22,42CrMo4
DN140_Heavy,140,26,Aluminum6061
";
        let batch =
            stage_design_table_csv_cancellable(&ctrl.doc, ctrl.solid.as_ref(), csv, &opts, None);
        assert!(batch.all_valid);
        assert!(batch.requires_replace_confirmation());

        let mut cfg_state = ConfigManagerState::default();
        let captured_id = batch.request_identity.clone();
        cfg_state.design_table.install_staged_batch(
            Some("flange_family.csv".to_string()),
            captured_id,
            batch,
        );

        let ctx = egui::Context::default();
        // Frame 1: fresh batch renders active label, preview table, Ersetzt badge, checkbox, and disabled commit button
        let (out1, act1) = run_config_manager_frame(&ctx, test_raw_input(), &ctrl, &mut cfg_state);
        assert_eq!(act1, ConfigManagerAction::None);
        assert!(!cfg_state.design_table.is_stale());
        assert!(
            cfg_state.design_table.can_commit().is_err(),
            "commit must stay blocked until explicit replacement checkbox is ticked"
        );
        let texts1 = collect_text_shapes(&out1);
        assert!(
            texts1
                .iter()
                .any(|(t, _, _)| t.contains("Aktiv: DN110_Standard")),
            "active configuration display must be clear and unambiguous"
        );
        assert!(texts1.iter().any(|(t, _, _)| t.contains("DN140_Heavy")));
        assert!(texts1.iter().any(|(t, _, _)| t.contains("Ersetzt")));
        assert!(texts1.iter().any(|(t, _, _)| t.contains("GUELTIG")));
        let commit_rect = texts1
            .iter()
            .find(|(t, _, _)| t.contains("Gueltige Tabelle atomar uebernehmen (1 Undo)"))
            .expect("commit button must render")
            .1;
        let checkbox_rect = texts1
            .iter()
            .find(|(t, _, _)| t.contains("Bestehende Konfigurationen ersetzen bestaetigen"))
            .expect("replace confirmation checkbox must render")
            .1;

        // Frame 2: clicking disabled commit button BEFORE confirming replacement emits None (0 mutation!)
        let (_, act2) = run_config_manager_frame(
            &ctx,
            click_raw_input(commit_rect.center()),
            &ctrl,
            &mut cfg_state,
        );
        assert_eq!(act2, ConfigManagerAction::None);

        // Frame 3: click explicit replacement confirmation checkbox -> confirm_replace_existing flips true
        let (out3, _) = run_config_manager_frame(
            &ctx,
            click_raw_input(checkbox_rect.center()),
            &ctrl,
            &mut cfg_state,
        );
        assert!(cfg_state.design_table.confirm_replace_existing);
        assert!(cfg_state.design_table.can_commit().is_ok());
        let commit_rect_ready = collect_text_shapes(&out3)
            .into_iter()
            .find(|(t, _, _)| t.contains("Gueltige Tabelle atomar uebernehmen (1 Undo)"))
            .expect("enabled commit button must render on same frame after confirmation")
            .1;

        // Frame 4: clicking commit button NOW emits ConfirmCommitDesignTable (without mutating ctrl!)
        let doc_hash_before = hainbuch_core::evidence::ContentHash::from_json(&ctrl.doc);
        let (_, act4) = run_config_manager_frame(
            &ctx,
            click_raw_input(commit_rect_ready.center()),
            &ctrl,
            &mut cfg_state,
        );
        assert_eq!(act4, ConfigManagerAction::ConfirmCommitDesignTable);
        assert_eq!(
            hainbuch_core::evidence::ContentHash::from_json(&ctrl.doc),
            doc_hash_before,
            "UI must never directly mutate live document"
        );

        // Frame 5 (Frame-0 STALE test): mutate live parameter -> VERY NEXT SINGLE FRAME flips STALE,
        // paints ZERO green GUELTIG banner, and disables commit button even though checkbox was ticked!
        ctrl.doc.set_parameter("Flansch_H", "20", "mm", "Live edit");
        let (out5, act5) = run_config_manager_frame(&ctx, test_raw_input(), &ctrl, &mut cfg_state);
        assert_eq!(act5, ConfigManagerAction::None);
        assert!(
            cfg_state.design_table.is_stale(),
            "staged preview must flip STALE on Frame 0 after live document edit"
        );
        assert!(cfg_state.design_table.can_commit().is_err());
        let texts5 = collect_text_shapes(&out5);
        assert!(
            texts5
                .iter()
                .any(|(t, _, _)| t.contains("VERALTET / STALE")),
            "Frame-0 STALE banner must appear immediately"
        );
        assert!(
            !texts5.iter().any(|(t, _, _)| t.contains("GUELTIG —")),
            "stale preview must never show green GUELTIG banner"
        );

        // Clicking commit button while STALE must remain blocked
        let stale_commit_rect = texts5
            .iter()
            .find(|(t, _, _)| t.contains("Gueltige Tabelle atomar uebernehmen (1 Undo)"))
            .expect("commit button visible")
            .1;
        let (_, act6) = run_config_manager_frame(
            &ctx,
            click_raw_input(stale_commit_rect.center()),
            &ctrl,
            &mut cfg_state,
        );
        assert_eq!(act6, ConfigManagerAction::None);

        // Clicking "Vorschau verwerfen" emits DiscardDesignTablePreview with 0 mutation
        let discard_rect = texts5
            .iter()
            .find(|(t, _, _)| t.contains("Vorschau verwerfen"))
            .expect("discard button visible")
            .1;
        let (_, act7) = run_config_manager_frame(
            &ctx,
            click_raw_input(discard_rect.center()),
            &ctrl,
            &mut cfg_state,
        );
        assert_eq!(act7, ConfigManagerAction::DiscardDesignTablePreview);
    }

    #[test]
    fn config_manager_emits_cancel_during_running_validation_and_intent_only_card_actions() {
        use hainbuch_core::design_table::{
            DesignTableRequestIdentity, DesignTableValidationOptions,
        };

        let mut base = hainbuch_core::PartDocument::sample_hainbuch_flange();
        base.save_configuration("Std_A");
        base.save_configuration("Var_B");
        assert!(base.activate_configuration("Std_A"));
        let ctrl = DocumentController::new(base);
        let ctx = egui::Context::default();

        let mut cfg_state = ConfigManagerState::default();
        let req_id = DesignTableRequestIdentity::compute(
            &ctrl.doc,
            ctrl.solid.as_ref(),
            "ConfigName,Flansch_H\nX,20\n",
            &DesignTableValidationOptions::default(),
        );
        let gen = cfg_state
            .design_table
            .begin_validation("running.csv", req_id);
        assert_eq!(gen, 1);
        assert!(cfg_state.design_table.validation_running);
        assert!(cfg_state.design_table.can_commit().is_err());

        // Running frame renders badge + cancel button
        let (out1, _) = run_config_manager_frame(&ctx, test_raw_input(), &ctrl, &mut cfg_state);
        let texts1 = collect_text_shapes(&out1);
        assert!(texts1
            .iter()
            .any(|(t, _, _)| t.contains("Validierung laeuft... (Gen #1)")));
        let cancel_rect = texts1
            .iter()
            .find(|(t, _, _)| t.contains("Validierung abbrechen"))
            .expect("cancel button must render while running")
            .1;
        let (_, cancel_act) = run_config_manager_frame(
            &ctx,
            click_raw_input(cancel_rect.center()),
            &ctrl,
            &mut cfg_state,
        );
        assert_eq!(cancel_act, ConfigManagerAction::CancelDesignTableValidation);

        // Clicking inactive configuration card "Aktiv" emits RequestActivate (read-only ctrl!)
        cfg_state.design_table.discard_preview();
        let (out2, _) = run_config_manager_frame(&ctx, test_raw_input(), &ctrl, &mut cfg_state);
        let texts2 = collect_text_shapes(&out2);
        let activate_rect = texts2
            .iter()
            .find(|(t, _, _)| t == "Aktiv")
            .expect("Aktiv button on inactive card")
            .1;
        let (_, req_act) = run_config_manager_frame(
            &ctx,
            click_raw_input(activate_rect.center()),
            &ctrl,
            &mut cfg_state,
        );
        assert_eq!(
            req_act,
            ConfigManagerAction::RequestActivate("Var_B".to_string())
        );
    }

    #[test]
    fn config_manager_renders_invalid_staged_batch_errors_and_blocks_commit() {
        use hainbuch_core::design_table::{
            stage_design_table_csv_cancellable, DesignTableValidationOptions,
        };
        use hainbuch_core::FeatureKind;

        let mut base = hainbuch_core::PartDocument::sample_hainbuch_flange();
        let fillet_id = base
            .features
            .iter()
            .find(|f| matches!(f.kind, FeatureKind::Fillet { .. }))
            .expect("flange fillet")
            .id;
        base.set_parameter("Verrundung_R", "1.0", "mm", "Fillet radius");
        base.bind_parameter(fillet_id, "radius_mm", "Verrundung_R");
        let ctrl = DocumentController::new(base);

        // Mixed valid + broken positive fillet + unknown material CSV
        let csv = "\
ConfigName,Flansch_H,Verrundung_R,$MATERIAL
OK_Row,20,1.0,42CrMo4
Broken_Fillet,18,80.0,42CrMo4
Bad_Mat,18,1.0,Unobtainium
";
        let batch = stage_design_table_csv_cancellable(
            &ctrl.doc,
            ctrl.solid.as_ref(),
            csv,
            &DesignTableValidationOptions::default(),
            None,
        );
        assert!(!batch.all_valid);
        assert!(batch.error_count() >= 2);

        let mut cfg_state = ConfigManagerState::default();
        let id = batch.request_identity.clone();
        cfg_state.design_table.install_staged_batch(
            Some("mixed_errors.csv".to_string()),
            id,
            batch,
        );
        assert!(cfg_state.design_table.can_commit().is_err());

        let ctx = egui::Context::default();
        let (out1, act1) = run_config_manager_frame(&ctx, test_raw_input(), &ctrl, &mut cfg_state);
        assert_eq!(act1, ConfigManagerAction::None);
        let texts = collect_text_shapes(&out1);
        assert!(texts
            .iter()
            .any(|(t, _, _)| t.contains("Aktiv: (Keine / Basis)")));
        assert!(texts
            .iter()
            .any(|(t, _, _)| t.contains("UEBERNAHME GESPERRT")));
        assert!(!texts.iter().any(|(t, _, _)| t.contains("GUELTIG —")));
        assert!(texts.iter().any(|(t, _, _)| t == "OK"));
        assert!(texts.iter().any(|(t, _, _)| t == "FEHLER"));
        assert!(texts.iter().any(|(t, _, _)| t.contains("Unobtainium")));

        // Clicking disabled commit button must emit None
        let commit_rect = texts
            .iter()
            .find(|(t, _, _)| t.contains("Gueltige Tabelle atomar uebernehmen (1 Undo)"))
            .expect("disabled commit button renders")
            .1;
        let (_, act2) = run_config_manager_frame(
            &ctx,
            click_raw_input(commit_rect.center()),
            &ctrl,
            &mut cfg_state,
        );
        assert_eq!(act2, ConfigManagerAction::None);
    }
}
