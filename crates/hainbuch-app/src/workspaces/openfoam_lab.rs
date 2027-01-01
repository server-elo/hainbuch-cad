//! Separated Engineering Studio Lab: OpenFOAM CFD & KSS-Spuelanalyse (`CenterMode::OpenFoamLab`).
//!
//! Strictly separates all 4 CFD integrity layers (Cycle 19B4):
//! - Layer 1 (`estimation`): 1D analytical hydraulic screening estimate only (not a 3D CFD proof)
//! - Layer 2 (`model_validity`): Fluid speed of sound, Mach number (`Ma < 0.30`), and gas pressure ratio
//! - Layer 3 (`case_suitability`): Confirmed live-geometry passages, B-Rep SHA-256 binding, and blocking reasons
//! - Layer 4 (`solver_outcome`): `NotRun` / `BlockedBeforeExport` / `SolverNotInstalled` / `Completed` / `Failed`

use crate::ui::theme::{active_theme_tokens, ThemeMode, CAD_GREEN, CAD_MUTED};
use crate::ui::CenterMode;
use crate::workspaces::{
    draw_studio_header, sanitize_ui_text, studio_card, LabTempDir, StudioNavAction,
};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::openfoam::{
    compute_kss_windage_analysis, compute_kss_windage_analysis_strict,
    confirm_coolant_passages_for_part, discover_coolant_passage_candidates,
    evaluate_openfoam_for_part, export_openfoam_case, find_openfoam_binary,
    infer_openfoam_config_from_part, run_openfoam_workflow_for_part, ConservationStatus,
    CoolantFluid, CoolantPassageCandidate, CoolantPassageProvenance, CoolantPassageRole,
    FlushingVerdict, OpenFoamConfig, OpenFoamExportReport, OpenFoamModelValidityStatus,
    OpenFoamOverallVerdict, OpenFoamQuickResult, OpenFoamSolveResult, OpenFoamSolverOutcome,
    OpenFoamWorkflowReport, ANALYTICAL_SCREENING_SCOPE_LABEL,
};
use hainbuch_core::PartDocument;
use std::path::{Path, PathBuf};
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OpenFoamFluidChoice {
    #[default]
    Emulsion5Pct,
    NeatCuttingOil,
    CompressedAir,
    Custom,
}

impl OpenFoamFluidChoice {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::Emulsion5Pct => "KSS-Emulsion 5 % (995 kg/m^3)",
            Self::NeatCuttingOil => "Schneidoel pur (860 kg/m^3)",
            Self::CompressedAir => "Druckluft / Sperrluft (1.2 kg/m^3)",
            Self::Custom => "Benutzerdefiniert",
        }
    }
}

#[derive(Debug, Clone)]
pub struct OpenFoamLabState {
    pub cfg: OpenFoamConfig,
    pub fluid_choice: OpenFoamFluidChoice,
    pub custom_fluid_name: String,
    pub custom_density_kg_m3: f64,
    pub custom_viscosity_m2_s: f64,
    pub auto_link_gap_from_calculix: bool,
    pub solver_timeout_secs: u64,
    pub synced_from_part: bool,
    pub last_quick_result: Option<OpenFoamQuickResult>,
    pub last_export_report: Option<OpenFoamExportReport>,
    pub last_solve_result: Option<OpenFoamSolveResult>,
    pub last_workflow_report: Option<OpenFoamWorkflowReport>,
    pub last_solver_outcome: OpenFoamSolverOutcome,
    pub last_error: Option<String>,
    cached_eval_key: Option<(String, u64, String)>,
    live_temp_dir: Option<Arc<LabTempDir>>,
    openfoam_binary_cached: Option<Option<PathBuf>>,
    solver_bin_override: Option<PathBuf>,
}

impl Default for OpenFoamLabState {
    fn default() -> Self {
        Self {
            cfg: OpenFoamConfig {
                flush_bore_count: 0,
                flush_bore_dia_mm: 0.0,
                flush_bore_length_mm: 0.0,
                passage_provenance: CoolantPassageProvenance::NoneConfirmed,
                ..OpenFoamConfig::default()
            },
            fluid_choice: OpenFoamFluidChoice::Emulsion5Pct,
            custom_fluid_name: "Spezial-KSS".to_string(),
            custom_density_kg_m3: 950.0,
            custom_viscosity_m2_s: 3.0e-6,
            auto_link_gap_from_calculix: true,
            solver_timeout_secs: 180,
            synced_from_part: false,
            last_quick_result: None,
            last_export_report: None,
            last_solve_result: None,
            last_workflow_report: None,
            last_solver_outcome: OpenFoamSolverOutcome::NotRun,
            last_error: None,
            cached_eval_key: None,
            live_temp_dir: None,
            openfoam_binary_cached: None,
            solver_bin_override: None,
        }
    }
}

impl OpenFoamLabState {
    pub fn openfoam_binary(&mut self) -> Option<&Path> {
        if let Some(ref ovr) = self.solver_bin_override {
            return Some(ovr.as_path());
        }
        self.openfoam_binary_cached
            .get_or_insert_with(find_openfoam_binary)
            .as_deref()
    }

    pub fn refresh_openfoam_binary(&mut self) {
        self.openfoam_binary_cached = Some(find_openfoam_binary());
    }

    /// Sets an explicit local solver binary override (e.g. for custom OpenFOAM installs or
    /// hermetic spy-executable tests with ZERO `std::env::set_var` mutations).
    #[cfg(test)]
    pub fn set_solver_bin_override(&mut self, solver_bin: Option<PathBuf>) {
        self.solver_bin_override = solver_bin;
    }

    pub fn sync_fluid_to_cfg(&mut self) {
        self.cfg.fluid = match self.fluid_choice {
            OpenFoamFluidChoice::Emulsion5Pct => CoolantFluid::Emulsion5Pct,
            OpenFoamFluidChoice::NeatCuttingOil => CoolantFluid::NeatCuttingOil,
            OpenFoamFluidChoice::CompressedAir => CoolantFluid::CompressedAir,
            OpenFoamFluidChoice::Custom => CoolantFluid::Custom {
                name: self.custom_fluid_name.clone(),
                density_kg_m3: self.custom_density_kg_m3.max(0.1),
                kinematic_viscosity_m2_s: self.custom_viscosity_m2_s.max(1.0e-9),
            },
        };
    }

    fn cfg_cache_key(&self) -> String {
        serde_json::to_string(&self.cfg).unwrap_or_default()
    }

    pub fn invalidate_eval_cache(&mut self) {
        self.cached_eval_key = None;
    }

    /// Discovers live B-Rep outer dimensions, internal bore candidates (with explicit role
    /// classification), and ONLY explicit KSS features — NEVER inventing phantom channels or
    /// auto-confirming bolt/fastener holes!
    pub fn infer_geometry_from_part(&mut self, doc: &PartDocument) {
        let inferred = infer_openfoam_config_from_part(doc, None);
        self.cfg.case_name = inferred.case_name;
        self.cfg.outer_diameter_mm = inferred.outer_diameter_mm;
        self.cfg.body_length_mm = inferred.body_length_mm;
        self.cfg.flush_bore_count = inferred.flush_bore_count;
        self.cfg.flush_bore_dia_mm = inferred.flush_bore_dia_mm;
        self.cfg.flush_bore_length_mm = inferred.flush_bore_length_mm;
        self.cfg.passage_provenance = inferred.passage_provenance;
        self.cfg.discovered_candidates = inferred.discovered_candidates;
        self.cfg.confirmed_passages = inferred.confirmed_passages;
        self.cfg.confirmed_passage_face_ids = inferred.confirmed_passage_face_ids;
        self.cfg.confirmed_passage_bindings = inferred.confirmed_passage_bindings;
        self.cfg.expected_geometry_brep_sha256 = inferred.expected_geometry_brep_sha256;
        self.synced_from_part = true;
        self.clear_results();
    }

    /// Explicitly confirms one or more live B-Rep bore face IDs as geometry-bound coolant
    /// passages via [`confirm_coolant_passages_for_part`], locking `expected_geometry_brep_sha256`.
    pub fn confirm_passages_for_part(
        &mut self,
        doc: &PartDocument,
        face_ids: &[u32],
        confirmed_by: Option<&str>,
    ) -> Result<Vec<CoolantPassageCandidate>, String> {
        self.sync_fluid_to_cfg();
        match confirm_coolant_passages_for_part(doc, None, &mut self.cfg, face_ids, confirmed_by) {
            Ok(confirmed) => {
                self.synced_from_part = true;
                self.clear_results();
                Ok(confirmed)
            }
            Err(e) => {
                let msg = e.to_string();
                self.last_error = Some(msg.clone());
                self.invalidate_eval_cache();
                Err(msg)
            }
        }
    }

    /// Clears all confirmed coolant passages while preserving discovered candidates and locking
    /// `expected_geometry_brep_sha256` to the live solid (`NoneConfirmed`, `flush_bore_count = 0`).
    pub fn clear_confirmed_passages(&mut self, doc: &PartDocument) {
        let (candidates, live_sha) = discover_coolant_passage_candidates(doc, None);
        self.cfg.flush_bore_count = 0;
        self.cfg.flush_bore_dia_mm = 0.0;
        self.cfg.flush_bore_length_mm = 0.0;
        self.cfg.passage_provenance = CoolantPassageProvenance::NoneConfirmed;
        self.cfg.discovered_candidates = candidates;
        self.cfg.confirmed_passages.clear();
        self.cfg.confirmed_passage_face_ids.clear();
        self.cfg.confirmed_passage_bindings.clear();
        self.cfg.expected_geometry_brep_sha256 = live_sha;
        self.synced_from_part = true;
        self.clear_results();
    }

    /// Evaluates all 4 integrity layers against the live `PartDocument` in memory (0 files written,
    /// 0 solvers invoked), caching by `(doc.name, mesh_revision, cfg_json)` so idle frames do 0 OCCT calls.
    pub fn evaluate_for_part(
        &mut self,
        doc: &PartDocument,
        mesh_revision: u64,
    ) -> Result<OpenFoamQuickResult, String> {
        self.sync_fluid_to_cfg();
        let key = (doc.name.clone(), mesh_revision, self.cfg_cache_key());
        if self.cached_eval_key.as_ref() == Some(&key) {
            if let Some(ref cached) = self.last_quick_result {
                return Ok(cached.clone());
            }
        }
        match evaluate_openfoam_for_part(doc, None, &self.cfg) {
            Ok(quick) => {
                self.cfg.discovered_candidates = quick.discovered_candidates.clone();
                self.last_quick_result = Some(quick.clone());
                self.cached_eval_key = Some(key);
                Ok(quick)
            }
            Err(e) => {
                self.last_quick_result = None;
                self.cached_eval_key = None;
                Err(e.to_string())
            }
        }
    }

    /// Fail-closed OpenFOAM case exporter: checks live part suitability and model validity
    /// STRICTLY BEFORE creating any directory or writing any file (`0` files written on block,
    /// pre-existing target directory/sentinel 100 % untouched).
    pub fn export_case_to_dir(
        &mut self,
        doc: &PartDocument,
        folder: &Path,
    ) -> Result<OpenFoamExportReport, String> {
        self.sync_fluid_to_cfg();
        let quick = evaluate_openfoam_for_part(doc, None, &self.cfg).map_err(|e| {
            let msg = format!("OpenFOAM-Vorpruefung fehlgeschlagen (0 Dateien geschrieben): {e}");
            self.last_solver_outcome = OpenFoamSolverOutcome::BlockedBeforeExport;
            self.last_export_report = None;
            self.last_solve_result = None;
            self.last_error = Some(msg.clone());
            msg
        })?;
        self.last_quick_result = Some(quick.clone());
        self.invalidate_eval_cache();

        if !quick.case_suitability.case_export_allowed
            || !quick.model_validity.incompressible_model_valid
        {
            let msg = format!(
                "OpenFOAM Case-Export blockiert vor Dateizugriff (0 Dateien geschrieben): {}",
                quick.case_suitability.blocking_reasons.join("; ")
            );
            self.last_solver_outcome = OpenFoamSolverOutcome::BlockedBeforeExport;
            self.last_export_report = None;
            self.last_solve_result = None;
            self.last_workflow_report = Some(OpenFoamWorkflowReport {
                overall_verdict: quick.overall_verdict,
                estimation: quick.estimation.clone(),
                model_validity: quick.model_validity.clone(),
                case_suitability: quick.case_suitability.clone(),
                solver_outcome: OpenFoamSolverOutcome::BlockedBeforeExport,
                quick_analysis: Some(quick),
                export_report: None,
                solve_result: None,
                files_written_count: 0,
                summary: msg.clone(),
            });
            self.last_error = Some(msg.clone());
            return Err(msg);
        }

        match export_openfoam_case(doc, &self.cfg, folder) {
            Ok(rep) => {
                self.last_quick_result = Some(rep.quick_analysis.clone());
                self.last_solver_outcome = rep.solver_outcome;
                self.last_export_report = Some(rep.clone());
                self.last_solve_result = None;
                self.last_error = None;
                Ok(rep)
            }
            Err(e) => {
                let msg = format!("OpenFOAM Case-Export fehlgeschlagen: {e}");
                self.last_solver_outcome = OpenFoamSolverOutcome::BlockedBeforeExport;
                self.last_export_report = None;
                self.last_error = Some(msg.clone());
                Err(msg)
            }
        }
    }

    /// End-to-end fail-closed OpenFOAM workflow (`evaluate` -> `export` -> `solve`) inside `case_dir`.
    /// When blocked pre-export, writes **0** files, leaves `case_dir` untouched, and invokes **0** solvers.
    pub fn run_workflow_in_dir(
        &mut self,
        doc: &PartDocument,
        case_dir: &Path,
    ) -> OpenFoamWorkflowReport {
        self.sync_fluid_to_cfg();
        let solver_override = self.solver_bin_override.clone();
        let ctx = hainbuch_core::job::JobContext::new();
        let report = run_openfoam_workflow_for_part(
            doc,
            &self.cfg,
            case_dir,
            self.solver_timeout_secs,
            &ctx,
            solver_override.as_deref(),
        );
        self.last_solver_outcome = report.solver_outcome;
        if let Some(ref q) = report.quick_analysis {
            self.last_quick_result = Some(q.clone());
        }
        self.last_export_report = report.export_report.clone();
        self.last_solve_result = report.solve_result.clone();
        self.last_error = match report.solver_outcome {
            OpenFoamSolverOutcome::BlockedBeforeExport | OpenFoamSolverOutcome::Failed => {
                Some(report.summary.clone())
            }
            _ => None,
        };
        self.last_workflow_report = Some(report.clone());
        self.invalidate_eval_cache();
        report
    }

    pub fn clear_results(&mut self) {
        self.last_quick_result = None;
        self.last_export_report = None;
        self.last_solve_result = None;
        self.last_workflow_report = None;
        self.last_solver_outcome = OpenFoamSolverOutcome::NotRun;
        self.last_error = None;
        self.cached_eval_key = None;
        self.live_temp_dir = None;
    }

    pub fn reset_for_new_document(&mut self) {
        self.clear_results();
        self.synced_from_part = false;
        self.cfg = OpenFoamConfig {
            flush_bore_count: 0,
            flush_bore_dia_mm: 0.0,
            flush_bore_length_mm: 0.0,
            passage_provenance: CoolantPassageProvenance::NoneConfirmed,
            ..OpenFoamConfig::default()
        };
        self.fluid_choice = OpenFoamFluidChoice::Emulsion5Pct;
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum OpenFoamLabAction {
    None,
    BackTo3D,
    SwitchMode(CenterMode),
    OpenOptimizeForKss {
        count: u32,
        dia_mm: f64,
        depth_mm: f64,
        outer_dia_mm: f64,
    },
}

fn passage_role_badge(role: CoolantPassageRole) -> (&'static str, Color32) {
    let tk = active_theme_tokens();
    match role {
        CoolantPassageRole::ExplicitKssFeature => ("[ExplicitKssFeature]", tk.accent_success),
        CoolantPassageRole::UserConfirmedGeometryBound => {
            ("[UserConfirmedGeometryBound]", tk.accent_info)
        }
        CoolantPassageRole::CandidateThroughHoleUnconfirmed => {
            ("[CandidateThroughHoleUnconfirmed]", tk.accent_warning)
        }
        CoolantPassageRole::BoltOrFastenerHoleExcluded => {
            ("[BoltOrFastenerHoleExcluded]", tk.accent_primary)
        }
    }
}

fn short_sha_opt(sha: Option<&str>) -> String {
    match sha {
        Some(s) if !s.is_empty() => format!("{}...", &s[..s.len().min(12)]),
        _ => "fehlt".to_string(),
    }
}

pub fn ui_openfoam_lab(
    state: &mut OpenFoamLabState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    has_solid: bool,
    mesh_revision: u64,
    linked_joint_gap_um: Option<f64>,
    status_toast: &mut String,
) -> OpenFoamLabAction {
    let mut action = OpenFoamLabAction::None;

    let nav = draw_studio_header(
        ui,
        "OpenFOAM CFD & KSS-Spuelanalyse",
        "4-Schichten-Integritaet: 1D-Vorabschaetzung, Mach-/Kompressibilitaets-Gate, B-Rep-Kanalbindung & Offline-Case-Export",
        Some(("Im Optimierer verbessern ->", CenterMode::Optimize)),
    );
    match nav {
        StudioNavAction::None => {}
        StudioNavAction::BackTo3D => return OpenFoamLabAction::BackTo3D,
        StudioNavAction::SwitchMode(m) => return OpenFoamLabAction::SwitchMode(m),
    }

    // Auto-discover live B-Rep candidates once for a fresh document (NEVER invents phantom channels
    // and NEVER overwrites a stale binding after subsequent geometry mutations!).
    if has_solid && !state.synced_from_part {
        state.infer_geometry_from_part(doc);
    }

    // Auto-link bolted-joint gap opening from CalculiX / 360-deg Tolerance Scan when active
    if state.auto_link_gap_from_calculix {
        if let Some(gap_um) = linked_joint_gap_um {
            if gap_um.is_finite() && gap_um >= 0.0 {
                state.cfg.joint_gap_um = gap_um;
            }
        }
    }
    state.sync_fluid_to_cfg();

    ui.add_space(8.0);

    // Live OpenFOAM binary detection banner (strictly honest — never claims solver ran or passed!)
    let tk = active_theme_tokens();
    let foam_bin = state.openfoam_binary().map(Path::to_path_buf);
    let (ban_bg, ban_stroke, ban_col, ban_txt) = match foam_bin.as_ref() {
        Some(path) => (
            tk.success_bg,
            tk.accent_success,
            tk.accent_success,
            format!("OpenFOAM Binary erkannt: {}", path.display()),
        ),
        None => (
            tk.warning_bg,
            tk.accent_warning,
            tk.accent_warning,
            "OpenFOAM (simpleFoam/foamRun) nicht lokal installiert — nur 1D-Vorabschaetzung & Offline-Case-Entwurf (kein 3D-CFD-Nachweis)"
                .to_string(),
        ),
    };
    Frame::NONE
        .fill(ban_bg)
        .stroke(Stroke::new(1.0_f32, ban_stroke))
        .corner_radius(CornerRadius::same(5))
        .inner_margin(Margin::symmetric(10, 6))
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(ban_col, RichText::new(ban_txt).strong().small());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui.small_button("Neu pruefen").clicked() {
                        state.refresh_openfoam_binary();
                    }
                });
            });
        });

    ui.add_space(10.0);

    // Pre-evaluate live 4-layer status (cached on (doc.name, mesh_revision, cfg) — 0 idle OCCT calls)
    let eval_pre = if has_solid {
        state.evaluate_for_part(doc, mesh_revision)
    } else {
        Err("Kein gueltiger 3D-Koerper vorhanden.".to_string())
    };
    let live_candidates_snapshot: Vec<CoolantPassageCandidate> = match &eval_pre {
        Ok(q) => q.discovered_candidates.clone(),
        Err(_) => state.cfg.discovered_candidates.clone(),
    };
    let pre_case_export_allowed = eval_pre.as_ref().is_ok_and(|q| {
        q.case_suitability.case_export_allowed && q.model_validity.incompressible_model_valid
    });
    let pre_blocking_reasons: Vec<String> = match &eval_pre {
        Ok(q) => q.case_suitability.blocking_reasons.clone(),
        Err(e) => vec![e.clone()],
    };

    ui.columns(2, |cols| {
        // Left Column: Part Discovery, Explicit Per-Face Passage Confirmation, Inputs & Fail-Closed Actions
        studio_card(&mut cols[0], "Geometrie, Fluid & KSS-Spuelkanaele", |ui| {
            ui.horizontal_wrapped(|ui| {
                if ui
                    .add_enabled(
                        has_solid,
                        egui::Button::new(
                            RichText::new("Aus aktuellem Bauteil erkennen")
                                .strong()
                                .color(tk.accent_info),
                        ),
                    )
                    .on_hover_text(
                        "Erkennt Aussendurchmesser, Koerperlaenge und Bohrungs-Kandidaten aus dem aktuellen B-Rep (ohne Phantom-Kanaele oder automatische Schraubenloch-Freigabe)",
                    )
                    .clicked()
                {
                    state.infer_geometry_from_part(doc);
                    let _ = state.evaluate_for_part(doc, mesh_revision);
                    *status_toast = format!(
                        "OpenFOAM aus '{}' aktualisiert: {} Kandidaten, {} bestaetigte KSS-Kanaele ({:?})",
                        doc.name,
                        state.cfg.discovered_candidates.len(),
                        state.cfg.flush_bore_count,
                        state.cfg.passage_provenance
                    );
                }
                if !state.cfg.confirmed_passage_face_ids.is_empty()
                    && ui
                        .small_button("Bestaetigungen zuruecksetzen")
                        .on_hover_text("Entfernt alle manuell bestaetigten KSS-Kanal-Bindungen")
                        .clicked()
                {
                    state.clear_confirmed_passages(doc);
                    *status_toast = "Manuelle KSS-Kanal-Bestaetigungen zurueckgesetzt (0 bestaetigt).".into();
                }
            });

            ui.add_space(6.0);
            ui.strong(
                RichText::new(format!(
                    "Entdeckte Bohrungs-Kandidaten ({}) — explizite Benutzer-Bestaetigung:",
                    live_candidates_snapshot.len()
                ))
                .color(tk.text_primary),
            );
            ui.label(
                RichText::new(
                    "Schrauben-/Befestigungsbohrungen (BoltOrFastenerHoleExcluded) werden niemals automatisch als KSS-Kanal gewertet; unbestaetigte Durchgangsbohrungen erfordern explizite Freigabe.",
                )
                .small()
                .color(tk.text_muted),
            );

            if live_candidates_snapshot.is_empty() {
                Frame::NONE
                    .fill(tk.warning_bg)
                    .stroke(Stroke::new(1.0_f32, tk.accent_warning))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(Margin::symmetric(8, 5))
                    .show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(
                                "0 interne Bohrungs-Kandidaten im B-Rep erkannt — keine Phantom-Kanaele erzeugt (flush_bore_count = 0).",
                            )
                            .small()
                            .strong(),
                        );
                    });
            } else {
                let mut next_confirmed_ids: Vec<u32> = if !state.cfg.confirmed_passage_face_ids.is_empty() {
                    state.cfg.confirmed_passage_face_ids.clone()
                } else {
                    live_candidates_snapshot
                        .iter()
                        .filter(|c| c.role == CoolantPassageRole::ExplicitKssFeature)
                        .map(|c| c.face_id)
                        .collect()
                };
                let mut selection_toggled = false;

                for cand in &live_candidates_snapshot {
                    let (badge_txt, badge_col) = passage_role_badge(cand.role);
                    let mut is_checked = next_confirmed_ids.contains(&cand.face_id);
                    let through_lbl = if cand.is_through_bore {
                        "Durchgang"
                    } else {
                        "Sackloch"
                    };
                    let feat_lbl = cand
                        .feature_name
                        .as_deref()
                        .map(|n| format!(" | {}", sanitize_ui_text(n)))
                        .unwrap_or_default();

                    ui.push_id(("of_cand_row", cand.face_id), |ui| {
                        Frame::NONE
                            .fill(tk.faint_bg)
                            .stroke(Stroke::new(0.8_f32, tk.border))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(6, 4))
                            .show(ui, |ui| {
                                let cb_lbl = format!(
                                    "KSS-Kanal Face #{} (D{:.2} x L{:.2} mm, {through_lbl}{feat_lbl})",
                                    cand.face_id, cand.diameter_mm, cand.length_mm
                                );
                                if ui.checkbox(&mut is_checked, cb_lbl).changed() {
                                    selection_toggled = true;
                                    if is_checked {
                                        if !next_confirmed_ids.contains(&cand.face_id) {
                                            next_confirmed_ids.push(cand.face_id);
                                        }
                                    } else {
                                        next_confirmed_ids.retain(|&id| id != cand.face_id);
                                    }
                                }
                                ui.horizontal_wrapped(|ui| {
                                    ui.colored_label(
                                        badge_col,
                                        RichText::new(badge_txt).small().strong(),
                                    );
                                    if !cand.role_reason.is_empty() {
                                        ui.label(
                                            RichText::new(sanitize_ui_text(&cand.role_reason))
                                                .small()
                                                .color(tk.text_muted),
                                        );
                                    }
                                });
                            });
                    });
                }

                if selection_toggled {
                    if next_confirmed_ids.is_empty() {
                        state.clear_confirmed_passages(doc);
                        *status_toast = "Alle KSS-Kanal-Bestaetigungen entfernt (0 bestaetigt).".into();
                    } else {
                        match state.confirm_passages_for_part(
                            doc,
                            &next_confirmed_ids,
                            Some("desktop_user"),
                        ) {
                            Ok(confirmed) => {
                                *status_toast = format!(
                                    "{} KSS-Kanal(e) explizit bestaetigt (B-Rep SHA-256 gebunden).",
                                    confirmed.len()
                                );
                            }
                            Err(err) => {
                                *status_toast = format!("KSS-Bestaetigung fehlgeschlagen: {err}");
                            }
                        }
                    }
                }
            }

            ui.add_space(8.0);
            egui::Grid::new("of_inputs_grid")
                .num_columns(2)
                .spacing([12.0, 5.0])
                .show(ui, |ui| {
                    ui.label("Kuehlmittel / Fluid:");
                    egui::ComboBox::from_id_salt("of_fluid_cb")
                        .selected_text(state.fluid_choice.label_de())
                        .width(210.0)
                        .show_ui(ui, |ui| {
                            for ch in [
                                OpenFoamFluidChoice::Emulsion5Pct,
                                OpenFoamFluidChoice::NeatCuttingOil,
                                OpenFoamFluidChoice::CompressedAir,
                                OpenFoamFluidChoice::Custom,
                            ] {
                                ui.selectable_value(&mut state.fluid_choice, ch, ch.label_de());
                            }
                        });
                    ui.end_row();

                    if state.fluid_choice == OpenFoamFluidChoice::Custom {
                        ui.label("Fluid-Name:");
                        ui.add(
                            egui::TextEdit::singleline(&mut state.custom_fluid_name)
                                .desired_width(150.0),
                        );
                        ui.end_row();

                        ui.label("Dichte rho:");
                        ui.add(
                            egui::DragValue::new(&mut state.custom_density_kg_m3)
                                .speed(5.0)
                                .range(0.5..=2500.0)
                                .suffix(" kg/m^3"),
                        );
                        ui.end_row();

                        ui.label("Kin. Viskositaet nu:");
                        ui.add(
                            egui::DragValue::new(&mut state.custom_viscosity_m2_s)
                                .speed(1.0e-7)
                                .range(1.0e-7..=1.0e-3)
                                .fixed_decimals(7)
                                .suffix(" m^2/s"),
                        );
                        ui.end_row();
                    }

                    ui.label("KSS-Versorgungsdruck:");
                    ui.add(
                        egui::DragValue::new(&mut state.cfg.supply_pressure_bar)
                            .speed(1.0)
                            .range(0.0..=150.0)
                            .suffix(" bar"),
                    );
                    ui.end_row();

                    ui.label("Spindeldrehzahl:");
                    ui.add(
                        egui::DragValue::new(&mut state.cfg.spindle_rpm)
                            .speed(100.0)
                            .range(0.0..=25_000.0)
                            .suffix(" 1/min"),
                    );
                    ui.end_row();

                    ui.label("Bestaetigte Spuelkanaele:");
                    ui.label(
                        RichText::new(if state.cfg.flush_bore_count > 0 {
                            format!(
                                "{}x D{:.2} x L{:.2} mm ({:?})",
                                state.cfg.flush_bore_count,
                                state.cfg.flush_bore_dia_mm,
                                state.cfg.flush_bore_length_mm,
                                state.cfg.passage_provenance
                            )
                        } else {
                            format!("0 bestaetigt ({:?})", state.cfg.passage_provenance)
                        })
                        .strong()
                        .color(if state.cfg.flush_bore_count > 0 {
                            tk.accent_info
                        } else {
                            tk.accent_warning
                        }),
                    );
                    ui.end_row();

                    ui.label("Bohrungs-Rauheit Ra:");
                    ui.add(
                        egui::DragValue::new(&mut state.cfg.bore_roughness_um)
                            .speed(0.2)
                            .range(0.0..=100.0)
                            .fixed_decimals(1)
                            .suffix(" um"),
                    );
                    ui.end_row();

                    ui.label("Aussendurchm. / Laenge:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.cfg.outer_diameter_mm)
                                .prefix("D ")
                                .speed(1.0)
                                .range(10.0..=800.0)
                                .suffix(" mm"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut state.cfg.body_length_mm)
                                .prefix("L ")
                                .speed(1.0)
                                .range(10.0..=600.0)
                                .suffix(" mm"),
                        );
                    });
                    ui.end_row();

                    ui.label("Fugenklaffen h:");
                    ui.horizontal(|ui| {
                        let resp = ui.add(
                            egui::DragValue::new(&mut state.cfg.joint_gap_um)
                                .speed(0.25)
                                .range(0.0..=200.0)
                                .fixed_decimals(2)
                                .suffix(" um"),
                        );
                        if resp.changed() {
                            state.auto_link_gap_from_calculix = false;
                        }
                        if let Some(gap) = linked_joint_gap_um {
                            ui.checkbox(
                                &mut state.auto_link_gap_from_calculix,
                                format!("Auto-Link ({gap:.2} um)"),
                            );
                        }
                    });
                    ui.end_row();

                    ui.label("Dichtlaenge Spalt:");
                    ui.add(
                        egui::DragValue::new(&mut state.cfg.gap_seal_length_mm)
                            .speed(0.5)
                            .range(1.0..=120.0)
                            .suffix(" mm"),
                    );
                    ui.end_row();
                });

            state.sync_fluid_to_cfg();
        });

        cols[0].add_space(10.0);

        studio_card(&mut cols[0], "OpenFOAM Case-Export & Live-CFD", |ui| {
            egui::Grid::new("of_mesh_grid")
                .num_columns(2)
                .spacing([12.0, 5.0])
                .show(ui, |ui| {
                    ui.label("Basis-Gitter (Nx x Ny x Nz):");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.cfg.mesh_base_cells[0])
                                .prefix("X ")
                                .range(8..=128),
                        );
                        ui.add(
                            egui::DragValue::new(&mut state.cfg.mesh_base_cells[1])
                                .prefix("Y ")
                                .range(8..=128),
                        );
                        ui.add(
                            egui::DragValue::new(&mut state.cfg.mesh_base_cells[2])
                                .prefix("Z ")
                                .range(8..=128),
                        );
                    });
                    ui.end_row();

                    ui.label("SIMPLE-Iterationen:");
                    ui.add(
                        egui::DragValue::new(&mut state.cfg.end_time_iters)
                            .speed(10.0)
                            .range(20..=5000),
                    );
                    ui.end_row();
                });
            ui.checkbox(
                &mut state.cfg.auto_defeature,
                "Auto-Defeaturing fuer snappyHexMesh STL",
            );

            if !pre_case_export_allowed {
                ui.add_space(6.0);
                Frame::NONE
                    .fill(tk.error_bg)
                    .stroke(Stroke::new(1.2_f32, tk.accent_primary))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(Margin::symmetric(8, 5))
                    .show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(
                                "Case-Export & Solver-Start GESPERRT (fail-closed, 0 Dateien):",
                            )
                            .small()
                            .strong(),
                        );
                        for r in pre_blocking_reasons.iter().take(4) {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(format!("- {}", sanitize_ui_text(r))).small(),
                            );
                        }
                    });
            }

            ui.add_space(8.0);
            let disabled_btn_fill = if tk.mode == ThemeMode::Light {
                CAD_MUTED
            } else {
                tk.faint_bg
            };
            let disabled_btn_text = if tk.mode == ThemeMode::Light {
                Color32::WHITE
            } else {
                tk.disabled_text
            };
            ui.horizontal_wrapped(|ui| {
                let exp_enabled = has_solid && pre_case_export_allowed;
                let exp_btn = egui::Button::new(
                    RichText::new("OpenFOAM Case-Ordner exportieren...")
                        .strong()
                        .color(if exp_enabled {
                            Color32::WHITE
                        } else {
                            disabled_btn_text
                        }),
                )
                .fill(if exp_enabled {
                    tk.info_button_fill
                } else {
                    disabled_btn_fill
                })
                .corner_radius(CornerRadius::same(4));
                let exp_resp = ui
                    .add_enabled(exp_enabled, exp_btn)
                    .on_disabled_hover_text(
                        "Export blockiert: bestaetigte KSS-Kanaele, gueltige B-Rep-Bindung und inkompressibles Regime (Ma < 0.30) erforderlich.",
                    );
                if exp_resp.clicked() {
                    if let Some(folder) = rfd::FileDialog::new()
                        .set_title("OpenFOAM Case-Ordner waehlen")
                        .pick_folder()
                    {
                        match state.export_case_to_dir(doc, &folder) {
                            Ok(rep) => {
                                *status_toast = format!(
                                    "OpenFOAM Offline-Case-Entwurf exportiert (NOT_VERIFIED): {} Dateien, {} STL-Dreiecke ({})",
                                    rep.files_written.len(),
                                    rep.stl_triangle_count,
                                    rep.case_dir
                                );
                            }
                            Err(msg) => {
                                *status_toast = msg;
                            }
                        }
                    }
                }

                let solve_enabled = has_solid && pre_case_export_allowed && foam_bin.is_some();
                let solve_btn = egui::Button::new(
                    RichText::new("Live mit OpenFOAM rechnen")
                        .strong()
                        .color(if solve_enabled {
                            Color32::WHITE
                        } else {
                            disabled_btn_text
                        }),
                )
                .fill(if solve_enabled {
                    tk.selection_fill
                } else {
                    disabled_btn_fill
                })
                .corner_radius(CornerRadius::same(4));
                let solve_tip = if !pre_case_export_allowed {
                    "Solver-Start blockiert (fail-closed): Case-Eignung / Modellgueltigkeit nicht erfuellt."
                } else {
                    "OpenFOAM (simpleFoam/foamRun) nicht lokal installiert."
                };
                if ui
                    .add_enabled(solve_enabled, solve_btn)
                    .on_disabled_hover_text(solve_tip)
                    .clicked()
                {
                    run_live_openfoam(state, doc, status_toast);
                }
            });

            ui.add_space(8.0);
            ui.separator();
            ui.add_space(6.0);
            let kss_btn = egui::Button::new(
                RichText::new("KSS-Spuelkanaele im Optimierer bohren ->")
                    .strong()
                    .color(Color32::WHITE),
            )
            .fill(CAD_GREEN)
            .corner_radius(CornerRadius::same(4));
            if ui.add_enabled(has_solid, kss_btn).clicked() {
                action = OpenFoamLabAction::OpenOptimizeForKss {
                    count: state.cfg.flush_bore_count.clamp(3, 8),
                    dia_mm: if state.cfg.flush_bore_dia_mm > 0.5 {
                        state.cfg.flush_bore_dia_mm.clamp(2.0, 14.0)
                    } else {
                        5.0
                    },
                    depth_mm: if state.cfg.flush_bore_length_mm > 1.0 {
                        state.cfg.flush_bore_length_mm.clamp(10.0, 150.0)
                    } else {
                        state.cfg.body_length_mm.clamp(10.0, 150.0)
                    },
                    outer_dia_mm: state.cfg.outer_diameter_mm,
                };
            }
        });

        // Re-evaluate live 4-layer result AFTER any Left-Column input / checkbox change on this frame
        state.sync_fluid_to_cfg();
        let (quick, eval_err) = if has_solid {
            match state.evaluate_for_part(doc, mesh_revision) {
                Ok(q) => (q, None),
                Err(e) => {
                    let fallback = compute_kss_windage_analysis_strict(&state.cfg)
                        .unwrap_or_else(|_| compute_kss_windage_analysis(&state.cfg));
                    (fallback, Some(e))
                }
            }
        } else {
            let fallback = compute_kss_windage_analysis_strict(&state.cfg)
                .unwrap_or_else(|_| compute_kss_windage_analysis(&state.cfg));
            (fallback, Some("Kein gueltiger 3D-Koerper vorhanden.".to_string()))
        };

        // Effective Layer 4 outcome & Top-Level Overall Verdict (NEVER green Pass without real 3D solve!)
        let effective_solver_outcome = state.last_solver_outcome;
        let effective_overall_verdict = match state.last_solve_result.as_ref() {
            Some(solve)
                if quick.case_suitability.case_export_allowed
                    && quick.model_validity.incompressible_model_valid =>
            {
                solve.overall_verdict
            }
            _ => quick.overall_verdict,
        };
        let effective_verified_cfd_score: Option<f64> =
            if effective_overall_verdict == OpenFoamOverallVerdict::Pass {
                state
                    .last_solve_result
                    .as_ref()
                    .and_then(|s| s.verified_cfd_score)
            } else {
                None
            };

        // Right Column: 4 Strictly Separated Integrity Layers
        let (ov_bg, ov_col, ov_lbl) = match effective_overall_verdict {
            OpenFoamOverallVerdict::Pass => (
                tk.success_bg,
                tk.accent_success,
                "GESAMT-VERDICT: PASS (konvergierter 3D-OpenFOAM-Lauf mit Massenbilanz)",
            ),
            OpenFoamOverallVerdict::Fail => (
                tk.error_bg,
                tk.accent_primary,
                "GESAMT-VERDICT: FAIL (ungueltiges Regime, veraltete Bindung oder Solver-Fehler)",
            ),
            OpenFoamOverallVerdict::NotVerified => (
                tk.warning_bg,
                tk.accent_warning,
                "GESAMT-VERDICT: NOT_VERIFIED (nur 1D-Vorabschaetzung / Offline-Case-Entwurf — kein 3D-CFD-Nachweis)",
            ),
        };
        Frame::NONE
            .fill(ov_bg)
            .stroke(Stroke::new(1.4_f32, ov_col))
            .corner_radius(CornerRadius::same(5))
            .inner_margin(Margin::symmetric(10, 7))
            .show(&mut cols[1], |ui| {
                ui.set_width(ui.available_width());
                ui.colored_label(ov_col, RichText::new(ov_lbl).strong());
                let score_line = match effective_verified_cfd_score {
                    Some(s) => format!("3D-CFD-Score (verifiziert): {s:.0} / 100"),
                    None => format!(
                        "3D-CFD-Score: N/A (NICHT VERIFIZIERT — 3D-Solver nicht konvergiert) | 1D-Screening-Index: {:.0} / 100 (nur Vorabschaetzung)",
                        quick.screening_index_0_100
                    ),
                };
                ui.label(
                    RichText::new(score_line)
                        .small()
                        .color(if effective_verified_cfd_score.is_some() {
                            tk.accent_success
                        } else {
                            tk.text_primary
                        }),
                );
            });
        cols[1].add_space(8.0);

        // LAYER 1: 1D Analytical Hydraulic Screening Estimation
        studio_card(
            &mut cols[1],
            "Layer 1: 1D Analytische Vorabschaetzung (estimation)",
            |ui| {
                Frame::NONE
                    .fill(tk.info_bg)
                    .stroke(Stroke::new(1.0_f32, tk.accent_info))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(Margin::symmetric(8, 5))
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        let scope_txt = if quick.estimation.scope_label.is_empty() {
                            ANALYTICAL_SCREENING_SCOPE_LABEL
                        } else {
                            quick.estimation.scope_label.as_str()
                        };
                        ui.colored_label(
                            tk.accent_info,
                            RichText::new(sanitize_ui_text(scope_txt)).strong().small(),
                        );
                        ui.label(
                            RichText::new(format!(
                                "is_3d_cfd_proof={} | grants_production_approval={} | flushing_verdict={:?} | confirmed_passages={}",
                                quick.estimation.is_3d_cfd_proof,
                                quick.estimation.grants_production_approval,
                                quick.estimation.flushing_verdict,
                                quick.estimation.confirmed_passage_count,
                            ))
                            .small()
                            .color(tk.text_primary),
                        );
                    });
                ui.add_space(6.0);

                if let Some(ref err) = eval_err {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(format!("Validierungsfehler: {}", sanitize_ui_text(err)))
                            .strong()
                            .small(),
                    );
                    ui.add_space(4.0);
                }

                let (v_bg, v_col) = match quick.flushing_verdict {
                    FlushingVerdict::Fail => (tk.error_bg, tk.accent_primary),
                    FlushingVerdict::NotVerified => (tk.warning_bg, tk.accent_warning),
                    FlushingVerdict::ScreeningMarginal => (tk.warning_bg, tk.accent_warning),
                    FlushingVerdict::ScreeningAdequate => (tk.info_bg, tk.accent_info),
                };
                Frame::NONE
                    .fill(v_bg)
                    .stroke(Stroke::new(1.2_f32, v_col))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.colored_label(
                            v_col,
                            RichText::new(sanitize_ui_text(&quick.verdict_de)).strong(),
                        );
                        ui.add_space(4.0);
                        let screening_idx = quick.screening_index_0_100;
                        let frac = (screening_idx / 100.0).clamp(0.0, 1.0) as f32;
                        ui.add(
                            egui::ProgressBar::new(frac)
                                .text(format!(
                                    "1D-Screening-Index (nur Vorabschaetzung, kein 3D-CFD-Score): {:.0} / 100",
                                    screening_idx
                                ))
                                .desired_height(16.0),
                        );
                        if effective_verified_cfd_score.is_none() {
                            ui.label(
                                RichText::new(
                                    "Verifizierter 3D-CFD-Score: N/A (kein konvergierter 3D-OpenFOAM-Lauf)",
                                )
                                .small()
                                .color(tk.text_muted),
                            );
                        }
                    });

                ui.add_space(8.0);
                egui::Grid::new("of_scorecard_grid")
                    .striped(true)
                    .spacing([14.0, 5.0])
                    .show(ui, |ui| {
                        ui.strong("Reynoldszahl / Regime:");
                        ui.label(format!(
                            "{:.0} ({})",
                            quick.reynolds_bore,
                            sanitize_ui_text(&quick.flow_regime)
                        ));
                        ui.end_row();

                        ui.strong("Strahlgeschwindigkeit:");
                        let vel_col = if !quick.model_validity.incompressible_model_valid {
                            tk.accent_primary
                        } else if quick.jet_velocity_m_s >= 15.0 {
                            tk.accent_info
                        } else {
                            tk.accent_warning
                        };
                        ui.colored_label(
                            vel_col,
                            RichText::new(format!("{:.2} m/s", quick.jet_velocity_m_s)).strong(),
                        );
                        ui.end_row();

                        ui.strong("Gesamt-Durchfluss:");
                        ui.label(
                            RichText::new(format!("{:.2} l/min", quick.total_flow_l_min))
                                .strong()
                                .color(tk.accent_info),
                        );
                        ui.end_row();

                        ui.strong("Druckverlust / Duese:");
                        ui.label(format!(
                            "{:.2} bar Verlust | {:.2} bar Austritt",
                            quick.pressure_drop_bar, quick.outlet_pressure_bar
                        ));
                        ui.end_row();

                        ui.strong("Spalt-Leckage (h^3-Gesetz):");
                        let leak_col = if quick.chip_ingress_risk {
                            tk.accent_primary
                        } else {
                            tk.accent_info
                        };
                        ui.colored_label(
                            leak_col,
                            RichText::new(format!(
                                "{:.2} ml/min  {}",
                                quick.gap_leakage_ml_min,
                                if quick.chip_ingress_risk {
                                    "[WARN: Spaene/KSS-Risiko]"
                                } else {
                                    "[Dicht (1D)]"
                                }
                            ))
                            .strong(),
                        );
                        ui.end_row();

                        ui.strong("Windage-Verlust / Moment:");
                        ui.label(format!(
                            "{:.1} W | {:.3} Nm (bei {:.0} 1/min)",
                            quick.windage_power_loss_w, quick.windage_torque_nm, quick.spindle_rpm
                        ));
                        ui.end_row();
                    });

                if !quick.recommendations_de.is_empty() {
                    ui.add_space(6.0);
                    ui.separator();
                    ui.strong(
                        RichText::new("Ingenieur-Hinweise (1D Screening):").color(tk.text_primary),
                    );
                    for rec in &quick.recommendations_de {
                        ui.label(RichText::new(format!("- {}", sanitize_ui_text(rec))).small());
                    }
                }
            },
        );

        cols[1].add_space(8.0);

        // LAYER 2: Physical Model Validity (Mach Number & Compressibility Gate)
        studio_card(
            &mut cols[1],
            "Layer 2: Physikalische Modellgueltigkeit (model_validity)",
            |ui| {
                let mv = &quick.model_validity;
                let (mv_bg, mv_col, mv_hdr) = match mv.status {
                    OpenFoamModelValidityStatus::IncompressibleValid => (
                        tk.success_bg,
                        tk.accent_success,
                        format!(
                            "IncompressibleValid — Niedrig-Mach-Regime (Ma = {:.4} < {:.2})",
                            mv.mach_number, mv.max_incompressible_mach
                        ),
                    ),
                    OpenFoamModelValidityStatus::IncompressibleModelInvalidCompressibleRegime => (
                        tk.error_bg,
                        tk.accent_primary,
                        format!(
                            "IncompressibleModelInvalidCompressibleRegime — Inkompressibles Modell UNGUELTIG (Ma = {:.2} >= {:.2}, P_abs/P_atm = {:.2})",
                            mv.mach_number, mv.max_incompressible_mach, mv.pressure_ratio
                        ),
                    ),
                    OpenFoamModelValidityStatus::InvalidInputs => (
                        tk.error_bg,
                        tk.accent_primary,
                        "InvalidInputs — Ungueltige physikalische Eingabeparameter".to_string(),
                    ),
                };
                Frame::NONE
                    .fill(mv_bg)
                    .stroke(Stroke::new(1.3_f32, mv_col))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(Margin::symmetric(8, 6))
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.colored_label(mv_col, RichText::new(mv_hdr).strong().small());
                        if !mv.reason.is_empty() {
                            ui.label(
                                RichText::new(sanitize_ui_text(&mv.reason))
                                    .small()
                                    .color(tk.text_primary),
                            );
                        }
                    });
                ui.add_space(4.0);
                egui::Grid::new("of_model_validity_grid")
                    .striped(true)
                    .spacing([12.0, 4.0])
                    .show(ui, |ui| {
                        ui.strong("Mach-Zahl (Ma):");
                        ui.label(format!(
                            "{:.3} (Limit < {:.2}, c = {:.0} m/s, v_roh = {:.1} m/s)",
                            mv.mach_number,
                            mv.max_incompressible_mach,
                            mv.speed_of_sound_m_s,
                            mv.evaluated_jet_velocity_m_s
                        ));
                        ui.end_row();
                        ui.strong("Druckverhaeltnis P_abs/P_atm:");
                        ui.label(format!(
                            "{:.3} (Gas-Limit <= {:.2} | Kompressibles Gas: {})",
                            mv.pressure_ratio,
                            mv.max_incompressible_gas_pressure_ratio,
                            if mv.is_compressible_gas { "Ja" } else { "Nein" }
                        ));
                        ui.end_row();
                    });
            },
        );

        cols[1].add_space(8.0);

        // LAYER 3: Case Suitability & Live B-Rep SHA-256 Binding
        studio_card(
            &mut cols[1],
            "Layer 3: Case-Eignung & B-Rep-Bindung (case_suitability)",
            |ui| {
                let cs = &quick.case_suitability;
                let is_stale_geom = cs.passage_provenance
                    == CoolantPassageProvenance::StaleGeometryBinding
                    || (cs.expected_geometry_brep_sha256.is_some()
                        && cs.live_geometry_brep_sha256.is_some()
                        && cs.expected_geometry_brep_sha256 != cs.live_geometry_brep_sha256);

                let (cs_bg, cs_col, cs_hdr) = if is_stale_geom {
                    (
                        tk.error_bg,
                        tk.accent_primary,
                        "STALE GEOMETRY BINDING — Live B-Rep SHA-256 weicht von bestaetigter Bindung ab (case_export_allowed=false)",
                    )
                } else if cs.case_export_allowed {
                    (
                        tk.info_bg,
                        tk.accent_info,
                        "CASE EXPORT BEREIT (Offline-Entwurf) — case_export_allowed=true | geometry_binding_verified=true",
                    )
                } else {
                    (
                        tk.error_bg,
                        tk.accent_primary,
                        "CASE EXPORT BLOCKIERT — case_export_allowed=false (0 Dateien erlaubt)",
                    )
                };
                Frame::NONE
                    .fill(cs_bg)
                    .stroke(Stroke::new(1.3_f32, cs_col))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(Margin::symmetric(8, 6))
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.colored_label(cs_col, RichText::new(cs_hdr).strong().small());
                    });

                ui.add_space(4.0);
                egui::Grid::new("of_suitability_grid")
                    .striped(true)
                    .spacing([12.0, 4.0])
                    .show(ui, |ui| {
                        ui.strong("Herkunft / Kanal-Bindung:");
                        ui.label(format!(
                            "{:?} ({} bestaetigt, binding_verified={})",
                            cs.passage_provenance,
                            cs.confirmed_passage_count,
                            cs.geometry_binding_verified
                        ));
                        ui.end_row();
                        ui.strong("Erwarteter B-Rep SHA-256:");
                        ui.label(
                            RichText::new(short_sha_opt(
                                cs.expected_geometry_brep_sha256.as_deref(),
                            ))
                            .monospace()
                            .small(),
                        );
                        ui.end_row();
                        ui.strong("Live B-Rep SHA-256:");
                        ui.colored_label(
                            if is_stale_geom {
                                tk.accent_primary
                            } else {
                                tk.text_primary
                            },
                            RichText::new(format!(
                                "{}{}",
                                short_sha_opt(cs.live_geometry_brep_sha256.as_deref()),
                                if is_stale_geom { " [ABWEICHUNG / STALE]" } else { "" }
                            ))
                            .monospace()
                            .small(),
                        );
                        ui.end_row();
                    });

                if !cs.blocking_reasons.is_empty() {
                    ui.add_space(4.0);
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new("Blockierungsgruende (blocking_reasons):").strong().small(),
                    );
                    for reason in &cs.blocking_reasons {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(format!("- {}", sanitize_ui_text(reason))).small(),
                        );
                    }
                }
            },
        );

        cols[1].add_space(8.0);

        // LAYER 4: 3D Solver Outcome & Export / Execution Log
        studio_card(
            &mut cols[1],
            "Layer 4: 3D OpenFOAM Solver-Status (solver_outcome)",
            |ui| {
                let (so_col, so_lbl) = match effective_solver_outcome {
                    OpenFoamSolverOutcome::NotRun => (
                        tk.text_muted,
                        "NotRun — Kein 3D-OpenFOAM-Lauf gestartet (nur 1D-Vorabschaetzung / Offline-Entwurf)",
                    ),
                    OpenFoamSolverOutcome::BlockedBeforeExport => (
                        tk.accent_primary,
                        "BlockedBeforeExport — Vor Dateierzeugung & Solver-Start blockiert (0 Dateien, 0 Solver-Aufrufe)",
                    ),
                    OpenFoamSolverOutcome::SolverNotInstalled => (
                        tk.accent_warning,
                        "SolverNotInstalled — OpenFOAM nicht lokal installiert (Offline-Case-Entwurf, NOT_VERIFIED)",
                    ),
                    OpenFoamSolverOutcome::Completed => (
                        if effective_overall_verdict == OpenFoamOverallVerdict::Pass {
                            tk.accent_success
                        } else {
                            tk.accent_warning
                        },
                        "Completed — Lokaler 3D-OpenFOAM-Lauf beendet",
                    ),
                    OpenFoamSolverOutcome::Failed => (
                        tk.accent_primary,
                        "Failed — Lokaler 3D-OpenFOAM-Lauf fehlgeschlagen / abgebrochen",
                    ),
                };
                ui.colored_label(so_col, RichText::new(so_lbl).strong().small());

                if let Some(ref err) = state.last_error {
                    ui.add_space(4.0);
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(sanitize_ui_text(err)).strong().small(),
                    );
                }

                if let Some(ref rep) = state.last_export_report {
                    ui.add_space(4.0);
                    ui.colored_label(
                        tk.accent_info,
                        RichText::new(format!(
                            "Offline-Case-Entwurf (NOT_VERIFIED): {} Dateien | {} STL-Dreiecke | omega = {:.1} rad/s",
                            rep.files_written.len(),
                            rep.stl_triangle_count,
                            rep.omega_rad_s
                        ))
                        .strong()
                        .small(),
                    );
                    ui.label(
                        RichText::new(format!("Case-Ordner: {}", rep.case_dir))
                            .small()
                            .color(tk.text_muted),
                    );
                    if let Some(ref mf) = rep.case_manifest_path {
                        ui.label(
                            RichText::new(format!("Manifest: {mf}"))
                                .small()
                                .color(tk.text_muted),
                        );
                    }
                    egui::CollapsingHeader::new(
                        RichText::new(format!(
                            "Geschriebene Case-Dateien ({})",
                            rep.files_written.len()
                        ))
                        .small(),
                    )
                    .show(ui, |ui| {
                        for f in &rep.files_written {
                            ui.label(RichText::new(f).small().monospace().color(tk.text_muted));
                        }
                    });
                }

                if let Some(ref solve) = state.last_solve_result {
                    ui.add_space(6.0);
                    let (status_lbl, col) = match solve.convergence_status {
                        hainbuch_core::openfoam::OpenFoamConvergenceStatus::Converged => {
                            ("KONVERGIERT (OK)", tk.accent_success)
                        }
                        hainbuch_core::openfoam::OpenFoamConvergenceStatus::NotConverged => {
                            ("BEENDET, NICHT KONVERGIERT (WARN)", tk.accent_warning)
                        }
                        hainbuch_core::openfoam::OpenFoamConvergenceStatus::NotVerified => {
                            ("NICHT VERIFIZIERT (KONTINUITAET FEHLT)", tk.accent_warning)
                        }
                        hainbuch_core::openfoam::OpenFoamConvergenceStatus::Failed => {
                            ("FEHLGESCHLAGEN (FAIL)", tk.accent_primary)
                        }
                    };
                    ui.colored_label(
                        col,
                        RichText::new(format!(
                            "Live-CFD: {status_lbl} | Iter {} | Exit {} | {:.1} s",
                            solve.iterations, solve.exit_code, solve.elapsed_s
                        ))
                        .strong(),
                    );
                    if !solve.termination_reason.is_empty() {
                        ui.label(
                            RichText::new(sanitize_ui_text(&solve.termination_reason))
                                .small()
                                .color(tk.text_muted),
                        );
                    }
                    let cons_col = match solve.conservation_status {
                        ConservationStatus::Verified => tk.accent_success,
                        ConservationStatus::Missing => tk.accent_warning,
                        ConservationStatus::Violated | ConservationStatus::Invalid => {
                            tk.accent_primary
                        }
                    };
                    let cum_txt = solve
                        .final_continuity_error
                        .map(|v| format!("{v:.2e}"))
                        .unwrap_or_else(|| "fehlt".into());
                    let loc_txt = solve
                        .final_local_continuity_error
                        .map(|v| format!("{v:.2e}"))
                        .unwrap_or_else(|| "fehlt".into());
                    ui.colored_label(
                        cons_col,
                        RichText::new(format!(
                            "Massenbilanz: {:?} | kumulativ={cum_txt} | lokal={loc_txt}",
                            solve.conservation_status
                        ))
                        .small(),
                    );
                    if let Some(dp) = solve.pressure_drop_bar {
                        ui.label(format!("Simulierter Druckverlust: {dp:.3} bar"));
                    }
                    if let Some(tq) = solve.drag_torque_nm {
                        ui.label(format!("Simuliertes Bremsmoment: {tq:.3} Nm"));
                    }
                    if !solve.stdout_tail.trim().is_empty() {
                        egui::CollapsingHeader::new(RichText::new("OpenFOAM stdout").small()).show(
                            ui,
                            |ui| {
                                ui.label(
                                    RichText::new(&solve.stdout_tail)
                                        .small()
                                        .monospace()
                                        .color(tk.text_muted),
                                );
                            },
                        );
                    }
                }
            },
        );
    });

    action
}

fn run_live_openfoam(state: &mut OpenFoamLabState, doc: &PartDocument, status_toast: &mut String) {
    state.sync_fluid_to_cfg();
    // Pre-validate strictly in memory BEFORE creating ANY temp directory or file!
    match evaluate_openfoam_for_part(doc, None, &state.cfg) {
        Ok(quick)
            if quick.case_suitability.case_export_allowed
                && quick.case_suitability.solver_launch_allowed
                && quick.model_validity.incompressible_model_valid => {}
        Ok(quick) => {
            let msg = format!(
                "OpenFOAM-Workflow blockiert vor Dateierzeugung (0 Dateien, 0 Solver-Aufrufe): {}",
                quick.case_suitability.blocking_reasons.join("; ")
            );
            state.last_quick_result = Some(quick.clone());
            state.last_solver_outcome = OpenFoamSolverOutcome::BlockedBeforeExport;
            state.last_export_report = None;
            state.last_solve_result = None;
            state.last_error = Some(msg.clone());
            state.last_workflow_report = Some(OpenFoamWorkflowReport {
                overall_verdict: quick.overall_verdict,
                estimation: quick.estimation.clone(),
                model_validity: quick.model_validity.clone(),
                case_suitability: quick.case_suitability.clone(),
                solver_outcome: OpenFoamSolverOutcome::BlockedBeforeExport,
                quick_analysis: Some(quick),
                export_report: None,
                solve_result: None,
                files_written_count: 0,
                summary: msg.clone(),
            });
            *status_toast = msg;
            return;
        }
        Err(e) => {
            let msg = format!("OpenFOAM-Vorpruefung fehlgeschlagen (0 Dateien): {e}");
            state.last_solver_outcome = OpenFoamSolverOutcome::BlockedBeforeExport;
            state.last_error = Some(msg.clone());
            *status_toast = msg;
            return;
        }
    }

    let temp_dir = match LabTempDir::new("of_live") {
        Ok(d) => Arc::new(d),
        Err(e) => {
            let msg = format!("OpenFOAM Temp-Ordner konnte nicht angelegt werden: {e}");
            *status_toast = msg.clone();
            state.last_error = Some(msg);
            return;
        }
    };
    let case_dir = temp_dir.path().to_path_buf();
    state.live_temp_dir = Some(temp_dir);

    let report = state.run_workflow_in_dir(doc, &case_dir);
    *status_toast = report.summary;
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn openfoam_lab_infer_and_headless_smoke() {
        let doc = PartDocument::sample_hainbuch_flange();
        let mut state = OpenFoamLabState::default();
        state.infer_geometry_from_part(&doc);
        assert!(state.cfg.outer_diameter_mm > 10.0);
        // Cycle 19B4: DN110 6x M10 bolt holes MUST NEVER be auto-confirmed as KSS channels!
        assert_eq!(state.cfg.flush_bore_count, 0);
        assert_eq!(
            state.cfg.passage_provenance,
            CoolantPassageProvenance::NoneConfirmed
        );
        assert!(
            state
                .cfg
                .discovered_candidates
                .iter()
                .any(|c| c.role == CoolantPassageRole::BoltOrFastenerHoleExcluded),
            "DN110 bolt holes must appear as BoltOrFastenerHoleExcluded"
        );

        let ctx = egui::Context::default();
        let mut toast = String::new();
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let act = ui_openfoam_lab(&mut state, ui, &doc, true, 1, Some(4.2), &mut toast);
                assert_eq!(act, OpenFoamLabAction::None);
            });
        });
        assert!((state.cfg.joint_gap_um - 4.2).abs() < 1e-6);
        let q = state
            .last_quick_result
            .as_ref()
            .expect("live quick evaluation cached");
        assert!(!q.case_suitability.case_export_allowed);
        assert_eq!(q.chip_evacuation_score, 0.0);
        assert_eq!(q.verified_cfd_score, None);
    }

    #[test]
    fn c19c10_openfoam_gui_not_verified_never_claims_verified_score_100() {
        use hainbuch_core::openfoam::confirm_coolant_passages_for_part;
        use hainbuch_core::{BasePlane, FeatureKind, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        let mut doc = PartDocument::empty("C19C10_OpenFoamGuiHonesty");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 50.0, 40.0, false);
        let sk_id = doc.push_feature(
            "BaseSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "BaseBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut sk_b = Sketch2D::new();
        sk_b.add_circle(0.0, 0.0, 2.5, false);
        let sk_b_id = doc.push_feature(
            "BoreSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_b,
            },
        );
        doc.push_feature(
            "ThroughBore_D5",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_b_id,
                depth_mm: 20.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );

        let mut state = OpenFoamLabState::default();
        state.infer_geometry_from_part(&doc);
        let candidate_ids: Vec<u32> = state
            .cfg
            .discovered_candidates
            .iter()
            .filter(|c| c.role == CoolantPassageRole::CandidateThroughHoleUnconfirmed)
            .map(|c| c.face_id)
            .collect();
        assert!(
            !candidate_ids.is_empty(),
            "ThroughBore_D5 must produce a confirmable coolant passage candidate"
        );
        confirm_coolant_passages_for_part(
            &doc,
            None,
            &mut state.cfg,
            &candidate_ids,
            Some("c19c10_test"),
        )
        .expect("confirm passage");
        state.fluid_choice = OpenFoamFluidChoice::Emulsion5Pct;
        state.cfg.supply_pressure_bar = 2.0;

        let ctx = egui::Context::default();
        let mut toast = String::new();
        let out = ctx.run(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::Vec2::new(1280.0, 1400.0),
                )),
                ..Default::default()
            },
            |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = ui_openfoam_lab(&mut state, ui, &doc, true, 1, None, &mut toast);
                });
            },
        );

        let mut texts = Vec::new();
        fn collect(shape: &egui::epaint::Shape, out: &mut Vec<String>) {
            match shape {
                egui::epaint::Shape::Text(ts) => out.push(ts.galley.text().to_string()),
                egui::epaint::Shape::Vec(v) => {
                    for s in v {
                        collect(s, out);
                    }
                }
                _ => {}
            }
        }
        for clipped in &out.shapes {
            collect(&clipped.shape, &mut texts);
        }

        let quick = state.last_quick_result.as_ref().expect("quick result");
        assert_eq!(quick.overall_verdict, OpenFoamOverallVerdict::NotVerified);
        assert_eq!(quick.verified_cfd_score, None);
        assert!(
            texts
                .iter()
                .any(|t| t.contains("GESAMT-VERDICT: NOT_VERIFIED")),
            "NOT_VERIFIED verdict banner must render: {texts:?}"
        );
        assert!(
            texts.iter().any(|t| t.contains("3D-CFD-Score: N/A")),
            "NOT_VERIFIED OpenFOAM GUI must explicitly show '3D-CFD-Score: N/A': {texts:?}"
        );
        assert!(
            texts.iter().any(|t| t.contains("1D-Screening-Index")),
            "Layer 1 bar must clearly label '1D-Screening-Index': {texts:?}"
        );
        assert!(
            !texts.iter().any(|t| t.contains("GESAMT-VERDICT: PASS")),
            "NOT_VERIFIED OpenFOAM GUI must NEVER show green PASS verdict: {texts:?}"
        );
        assert!(
            !texts
                .iter()
                .any(|t| t.contains("Score: 100/100") || t.contains("Score 100/100")),
            "NOT_VERIFIED OpenFOAM GUI must NEVER paint misleading 'Score 100/100': {texts:?}"
        );
    }
}
