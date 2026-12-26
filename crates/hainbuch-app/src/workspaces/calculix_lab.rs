//! Separated Engineering Studio Lab: CalculiX & 360-Grad Toleranz (`CenterMode::CalculixLab`).
//!
//! Calm, single-focus sub-tabs (only ONE tool visible at a time):
//! 1. 360-Grad Angst-Toleranzen (Auto-Defeaturing + 360-deg Elastic vs. Rigid Scan + Traffic-Light Ranking)
//! 2. CalculiX (`ccx`) Export & Live-Solver (Single-Part & Multi-Body Surface-to-Surface Contact `.inp`,
//!    strict `validate_calculix_inp` check, and real `.frd` results scorecard when `ccx` is installed).

use crate::ui::theme::{
    CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED, SW_BORDER,
};
use crate::ui::CenterMode;
use crate::workspaces::{
    draw_studio_header, draw_subtab_pill, sanitize_ui_text, studio_card, LabTempDir,
    StudioNavAction,
};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::assembly::{AssemblyBuildOutput, AssemblyDocument};
use hainbuch_core::clamping::{
    analyze_clamping_system, ClampingAnalysisReport, ClampingSystemConfig, ClampingVerdict,
};
use hainbuch_core::tolerance_scan::{
    default_chuck_tolerance_specs, defeature_for_simulation, export_assembly_calculix_inp,
    export_calculix_inp, find_calculix_binary, infer_scan_params_from_assembly,
    run_assembly_tolerance_scan, run_calculix_solver, validate_calculix_inp, CalculixExportConfig,
    CalculixExportReport, CalculixSolveResult, DefeatureConfig, DefeatureReport, ScanLoadCase,
    ToleranceParameterSpec, ToleranceScanReport, TrafficLight,
};
use hainbuch_core::{MaterialKind, PartDocument};
use std::path::{Path, PathBuf};
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CalculixSubTab {
    #[default]
    ToleranceScan360,
    CalculixSolver,
    ClampingForceCurve,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CalculixExportMode {
    #[default]
    SinglePart,
    MultiBodyAssembly,
}

/// Persistent UI state for the separated CalculiX & 360-Degree Tolerance Studio Lab.
#[derive(Debug, Clone)]
pub struct CalculixLabState {
    pub active_tab: CalculixSubTab,
    pub defeature_cfg: DefeatureConfig,
    pub defeature_report: Option<DefeatureReport>,
    pub load_case: ScanLoadCase,
    pub tol_specs: Vec<ToleranceParameterSpec>,
    pub sample_count: usize,
    pub auto_infer_from_assembly: bool,
    pub scan_report: Option<ToleranceScanReport>,
    pub export_mode: CalculixExportMode,
    pub ccx_cfg: CalculixExportConfig,
    pub solver_timeout_secs: u64,
    pub last_ccx_report: Option<CalculixExportReport>,
    pub last_ccx_validation_errors: Option<Vec<String>>,
    pub last_ccx_solve: Option<CalculixSolveResult>,
    pub last_ccx_error: Option<String>,
    pub clamping_cfg: ClampingSystemConfig,
    pub clamping_report: Option<ClampingAnalysisReport>,
    pub clamping_error: Option<String>,
    live_temp_dir: Option<Arc<LabTempDir>>,
    ccx_binary_cached: Option<Option<PathBuf>>,
}

impl Default for CalculixLabState {
    fn default() -> Self {
        Self {
            active_tab: CalculixSubTab::ToleranceScan360,
            defeature_cfg: DefeatureConfig::default(),
            defeature_report: None,
            load_case: ScanLoadCase::default(),
            tol_specs: default_chuck_tolerance_specs(),
            sample_count: 128,
            auto_infer_from_assembly: true,
            scan_report: None,
            export_mode: CalculixExportMode::SinglePart,
            ccx_cfg: CalculixExportConfig::default(),
            solver_timeout_secs: 120,
            last_ccx_report: None,
            last_ccx_validation_errors: None,
            last_ccx_solve: None,
            last_ccx_error: None,
            clamping_cfg: ClampingSystemConfig::default(),
            clamping_report: None,
            clamping_error: None,
            live_temp_dir: None,
            ccx_binary_cached: None,
        }
    }
}

impl CalculixLabState {
    pub fn ccx_binary(&mut self) -> Option<&Path> {
        self.ccx_binary_cached
            .get_or_insert_with(find_calculix_binary)
            .as_deref()
    }

    pub fn refresh_ccx_binary(&mut self) {
        self.ccx_binary_cached = Some(find_calculix_binary());
    }

    pub fn infer_from_assembly(
        &mut self,
        asm: &AssemblyDocument,
        build: Option<&AssemblyBuildOutput>,
    ) {
        let (inferred_lc, inferred_specs) = infer_scan_params_from_assembly(asm, build);
        merge_assembly_geometry_into_load_case(&mut self.load_case, &inferred_lc);
        if self.tol_specs.is_empty() {
            self.tol_specs = inferred_specs;
        }
        if asm.components.len() >= 2 {
            self.export_mode = CalculixExportMode::MultiBodyAssembly;
        }
    }

    /// Returns the most recent calculated bolted-joint / contact gap opening (`um`)
    /// so OpenFOAM CFD can auto-link Poiseuille gap leakage seamlessly.
    pub fn latest_joint_gap_um(&self) -> Option<f64> {
        if let Some(ref solve) = self.last_ccx_solve {
            if solve.converged && solve.max_gap_opening_um > 0.0 {
                return Some(solve.max_gap_opening_um);
            }
        }
        self.scan_report
            .as_ref()
            .map(|rep| rep.max_joint_gap_opening_um)
    }

    pub fn clear_results(&mut self) {
        self.defeature_report = None;
        self.scan_report = None;
        self.last_ccx_report = None;
        self.last_ccx_validation_errors = None;
        self.last_ccx_solve = None;
        self.last_ccx_error = None;
        self.clamping_report = None;
        self.clamping_error = None;
        self.live_temp_dir = None;
    }

    pub fn reset_for_new_document(&mut self) {
        self.clear_results();
        self.load_case = ScanLoadCase::default();
        self.tol_specs = default_chuck_tolerance_specs();
        self.export_mode = CalculixExportMode::SinglePart;
    }
}

/// Maps a `TrafficLight` tolerance verdict to a crisp German badge label and color (strictly ASCII).
pub fn traffic_light_badge(tl: TrafficLight) -> (&'static str, Color32) {
    match tl {
        TrafficLight::GreenLoosen => ("GRUEN (Aufweiten)", CAD_GREEN),
        TrafficLight::YellowControlDirection => ("GELB (Richtung)", CAD_AMBER),
        TrafficLight::RedKeepTight => ("ROT (Eng halten)", HAINBUCH_RED),
        TrafficLight::RedOverconstrained => ("ROT (Doppelpassung)", HAINBUCH_RED),
    }
}

/// Merges assembly-inferred physical geometry (segments, bore, cone length, bolts) into a user's
/// `ScanLoadCase` while keeping the user's edited load, speed, angle, friction, and target TIR intact.
pub fn merge_assembly_geometry_into_load_case(user_lc: &mut ScanLoadCase, inferred: &ScanLoadCase) {
    user_lc.segment_count = inferred.segment_count;
    user_lc.segment_mass_kg = inferred.segment_mass_kg;
    user_lc.segment_cg_radius_mm = inferred.segment_cg_radius_mm;
    user_lc.cone_contact_length_mm = inferred.cone_contact_length_mm;
    user_lc.workpiece_dia_mm = inferred.workpiece_dia_mm;
    if !inferred.bolts.is_empty() {
        user_lc.bolts = inferred.bolts.clone();
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalculixLabAction {
    None,
    BackTo3D,
    SwitchMode(CenterMode),
    ApplyTolerancesInOptimizer,
}

#[allow(clippy::too_many_arguments)]
pub fn ui_calculix_lab(
    state: &mut CalculixLabState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    has_solid: bool,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    status_toast: &mut String,
) -> CalculixLabAction {
    let mut action = CalculixLabAction::None;

    let nav = draw_studio_header(
        ui,
        "CalculiX (ccx) & 360-Grad Toleranz-Lab",
        "Auto-Defeaturing, 360-Grad Elastische Mittelung (Angst-Toleranzen), Mehrkoerper-Kontakt .inp & Live-ccx-Solver",
        Some(("Im Optimierer verbessern ->", CenterMode::Optimize)),
    );
    match nav {
        StudioNavAction::None => {}
        StudioNavAction::BackTo3D => return CalculixLabAction::BackTo3D,
        StudioNavAction::SwitchMode(m) => return CalculixLabAction::SwitchMode(m),
    }

    ui.add_space(8.0);

    // Calm horizontal segmented sub-tabs (ONLY 1 focused tool visible at a time)
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            CalculixSubTab::ToleranceScan360,
            "1. 360-Grad Angst-Toleranzen",
        );
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            CalculixSubTab::CalculixSolver,
            "2. CalculiX (ccx) Export & Live-Solver",
        );
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            CalculixSubTab::ClampingForceCurve,
            "3. Spannkraft-Kurve (RPM & Lame)",
        );
    });

    ui.add_space(10.0);

    match state.active_tab {
        CalculixSubTab::ToleranceScan360 => {
            draw_tolerance_scan_tab(
                state,
                ui,
                doc,
                has_solid,
                assembly_ctx,
                status_toast,
                &mut action,
            );
        }
        CalculixSubTab::CalculixSolver => {
            draw_calculix_solver_tab(state, ui, doc, has_solid, assembly_ctx, status_toast);
        }
        CalculixSubTab::ClampingForceCurve => {
            draw_clamping_force_curve_tab(state, ui, doc, status_toast);
        }
    }

    action
}

#[allow(clippy::too_many_arguments)]
fn draw_tolerance_scan_tab(
    state: &mut CalculixLabState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    has_solid: bool,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    status_toast: &mut String,
    action: &mut CalculixLabAction,
) {
    ui.columns(2, |cols| {
        // Left Column: Auto-Defeaturing Preview + 360-deg Load Case Inputs
        studio_card(
            &mut cols[0],
            "Auto-Defeaturing Vorschau (aendert CAD-Modell nicht)",
            |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.checkbox(&mut state.defeature_cfg.suppress_engravings, "Gravuren");
                    ui.checkbox(&mut state.defeature_cfg.suppress_threads, "Gewinde");
                    ui.checkbox(&mut state.defeature_cfg.suppress_knurls, "Raendel");
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label("Max. Fase/Verrundung:");
                    ui.add(
                        egui::DragValue::new(&mut state.defeature_cfg.max_chamfer_fillet_mm)
                            .speed(0.1)
                            .range(0.0..=10.0)
                            .suffix(" mm"),
                    );
                    if ui
                        .add_enabled(
                            has_solid,
                            egui::Button::new(
                                RichText::new("Auto-Defeaturing Vorschau")
                                    .strong()
                                    .color(CAD_BLUE),
                            ),
                        )
                        .clicked()
                    {
                        let (_def, rep) =
                            defeature_for_simulation(doc, &state.defeature_cfg, true);
                        let red = rep.triangle_reduction_pct.unwrap_or(0.0);
                        *status_toast = format!(
                            "Auto-Defeaturing Vorschau: {} Features unterdrueckt | Reduktion {:.1}%",
                            rep.suppressed_feature_ids.len(),
                            red
                        );
                        state.defeature_report = Some(rep);
                    }
                });
                if let Some(ref rep) = state.defeature_report {
                    ui.add_space(4.0);
                    let red_str = match (
                        rep.triangle_count_before,
                        rep.triangle_count_after,
                        rep.triangle_reduction_pct,
                    ) {
                        (Some(b), Some(a), Some(pct)) => {
                            format!("{b} -> {a} Dreiecke ({pct:+.1}%)")
                        }
                        _ => "nicht gemessen".to_string(),
                    };
                    ui.colored_label(
                        CAD_GREEN,
                        RichText::new(format!(
                            "Unterdrueckt: {}/{} (Geschuetzt: {}) | Mesh: {red_str}",
                            rep.suppressed_feature_ids.len(),
                            rep.original_feature_count,
                            rep.preserved_functional_features
                        ))
                        .small(),
                    );
                    if !rep.suppressed_names.is_empty() {
                        ui.label(
                            RichText::new(format!("Features: {}", rep.suppressed_names.join(", ")))
                                .small()
                                .color(CAD_MUTED),
                        );
                    }
                }
            },
        );

        cols[0].add_space(10.0);

        studio_card(
            &mut cols[0],
            "360-Grad Elastischer Scan - Lastfall & Spannfutter",
            |ui| {
                if let Some((asm, build_opt)) = assembly_ctx {
                    ui.horizontal_wrapped(|ui| {
                        ui.colored_label(
                            CAD_BLUE,
                            RichText::new(format!(
                                "Aktive Baugruppe: {} ({} Komp.)",
                                asm.name,
                                asm.components.len()
                            ))
                            .small()
                            .strong(),
                        );
                        ui.checkbox(&mut state.auto_infer_from_assembly, "Auto-Ableitung");
                        if ui.small_button("Aus Baugruppe ableiten").clicked() {
                            state.infer_from_assembly(asm, build_opt);
                            *status_toast = format!(
                                "Parameter aus Baugruppe '{}' abgeleitet (D={:.1} mm, {} Segmente)",
                                asm.name,
                                state.load_case.workpiece_dia_mm,
                                state.load_case.segment_count
                            );
                        }
                    });
                    ui.add_space(4.0);
                } else {
                    ui.label(
                        RichText::new("Vorlage: 65 mm Spannfutter (keine aktive Baugruppe geladen)")
                            .small()
                            .color(CAD_MUTED),
                    );
                    ui.add_space(4.0);
                }

                egui::Grid::new("ccx_scan_inputs_grid")
                    .num_columns(2)
                    .spacing([12.0, 5.0])
                    .show(ui, |ui| {
                        let mut draw_kn = state.load_case.axial_draw_force_n / 1000.0;
                        ui.label("Einzugskraft:");
                        if ui
                            .add(
                                egui::DragValue::new(&mut draw_kn)
                                    .speed(0.5)
                                    .range(1.0..=200.0)
                                    .suffix(" kN"),
                            )
                            .changed()
                        {
                            state.load_case.axial_draw_force_n = draw_kn * 1000.0;
                        }
                        ui.end_row();

                        ui.label("Spindeldrehzahl:");
                        ui.add(
                            egui::DragValue::new(&mut state.load_case.spindle_rpm)
                                .speed(100.0)
                                .range(0.0..=25_000.0)
                                .suffix(" 1/min"),
                        );
                        ui.end_row();

                        ui.label("Kegel-Halbwinkel:");
                        ui.add(
                            egui::DragValue::new(&mut state.load_case.cone_half_angle_deg)
                                .speed(0.1)
                                .range(1.0..=30.0)
                                .fixed_decimals(2)
                                .suffix(" deg"),
                        );
                        ui.end_row();

                        ui.label("Kegel-Reibwert mu:");
                        ui.add(
                            egui::DragValue::new(&mut state.load_case.cone_friction_mu)
                                .speed(0.005)
                                .range(0.01..=0.45)
                                .fixed_decimals(3),
                        );
                        ui.end_row();

                        ui.label("Radial-Schnittkraft:");
                        ui.add(
                            egui::DragValue::new(&mut state.load_case.radial_cutting_force_n)
                                .speed(50.0)
                                .range(0.0..=50_000.0)
                                .suffix(" N"),
                        );
                        ui.end_row();

                        ui.label("Ziel-Rundlauf (TIR):");
                        ui.add(
                            egui::DragValue::new(&mut state.load_case.target_max_runout_um)
                                .speed(0.5)
                                .range(1.0..=100.0)
                                .suffix(" um"),
                        );
                        ui.end_row();

                        ui.label("Halton-Samples:");
                        ui.add(egui::Slider::new(&mut state.sample_count, 32..=256));
                        ui.end_row();
                    });

                ui.add_space(8.0);
                let run_btn = egui::Button::new(
                    RichText::new("360-Grad Toleranz-Scan starten")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(HAINBUCH_RED)
                .corner_radius(CornerRadius::same(4));
                if ui.add(run_btn).clicked() {
                    let asm_name = if let Some((asm, build_opt)) = assembly_ctx {
                        if state.auto_infer_from_assembly {
                            let (inferred_lc, _) = infer_scan_params_from_assembly(asm, build_opt);
                            merge_assembly_geometry_into_load_case(
                                &mut state.load_case,
                                &inferred_lc,
                            );
                            asm.name.clone()
                        } else {
                            format!("{} (65mm Spannfutter-Vorlage)", doc.name)
                        }
                    } else {
                        format!("{} (65mm Spannfutter-Vorlage)", doc.name)
                    };
                    if state.tol_specs.is_empty() {
                        state.tol_specs = default_chuck_tolerance_specs();
                    }
                    let rep = run_assembly_tolerance_scan(
                        &asm_name,
                        &state.load_case,
                        &state.tol_specs,
                        state.sample_count,
                    );
                    *status_toast = format!(
                        "360-Grad Scan fertig: Elastisch P99 {:.2} um vs. Starr {:.2} um (Sparpotenzial {:.0}%)",
                        rep.elastic_p99_runout_um,
                        rep.rigid_worst_case_runout_um,
                        rep.total_safe_cost_saving_pct
                    );
                    state.scan_report = Some(rep);
                }
            },
        );

        // Right Column: Traffic-Light Scorecard & Ranking Table + Apply in Optimizer Button
        studio_card(&mut cols[1], "360-Grad Ergebnis & Ampel-Ranking", |ui| {
            if let Some(ref rep) = state.scan_report {
                if rep.overconstraint_detected {
                    Frame::NONE
                        .fill(Color32::from_rgb(254, 240, 240))
                        .stroke(Stroke::new(1.2_f32, HAINBUCH_RED))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 6))
                        .show(ui, |ui| {
                            ui.colored_label(
                                HAINBUCH_RED,
                                RichText::new(format!(
                                    "UEBERBESTIMMUNG (DOPPELPASSUNG): Aufweiten der engen Hinterfuehrung verbessert P99-Rundlauf um {:.2} um!",
                                    rep.overconstraint_relief_um
                                ))
                                .strong(),
                            );
                        });
                    ui.add_space(5.0);
                }
                if rep.chip_coolant_ingress_risk {
                    Frame::NONE
                        .fill(Color32::from_rgb(255, 244, 229))
                        .stroke(Stroke::new(1.2_f32, CAD_AMBER))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 6))
                        .show(ui, |ui| {
                            ui.colored_label(
                                HAINBUCH_RED,
                                RichText::new(format!(
                                    "WARNUNG SPAENE/KSS-RISIKO: Fugenklaffen {:.2} um > {:.1} um (Schrauben-SF {:.2}x)!",
                                    rep.max_joint_gap_opening_um,
                                    state.load_case.max_allowed_gap_um,
                                    rep.bolt_lift_off_safety_factor
                                ))
                                .strong(),
                            );
                        });
                    ui.add_space(5.0);
                }

                egui::Grid::new("ccx_lab_scan_kpi_grid")
                    .striped(true)
                    .spacing([12.0, 4.0])
                    .show(ui, |ui| {
                        ui.strong("Starr Worst-Case vs. Elastisch P99:");
                        ui.label(
                            RichText::new(format!(
                                "{:.2} um vs. {:.2} um (Gewinn {:.1}%)",
                                rep.rigid_worst_case_runout_um,
                                rep.elastic_p99_runout_um,
                                rep.elastic_averaging_gain_pct
                            ))
                            .strong()
                            .color(CAD_BLUE),
                        );
                        ui.end_row();

                        ui.strong("Eff. Spannkraft / Fliehkraftverlust:");
                        ui.label(format!(
                            "{:.1} kN radial | Verlust {:.2} kN",
                            rep.effective_radial_clamping_force_n * 1e-3,
                            rep.centrifugal_loss_n * 1e-3
                        ));
                        ui.end_row();

                        ui.strong("Kegel-Traganteil / Reibarbeit:");
                        let bcol = if rep.cone_edge_loading_risk {
                            HAINBUCH_RED
                        } else {
                            CAD_GREEN
                        };
                        ui.colored_label(
                            bcol,
                            format!(
                                "{:.1}% {} | {:.0} mJ/Zyklus",
                                rep.cone_contact_bearing_pct,
                                if rep.cone_edge_loading_risk {
                                    "(Kantentragen)"
                                } else {
                                    "(OK)"
                                },
                                rep.cone_wear_work_mj_per_cycle
                            ),
                        );
                        ui.end_row();

                        ui.strong("Fugenklaffen / Kostenersparnis:");
                        ui.label(format!(
                            "{:.2} um (SF {:.2}x) | Sichere Ersparnis: {:.0}%",
                            rep.max_joint_gap_opening_um,
                            rep.bolt_lift_off_safety_factor,
                            rep.total_safe_cost_saving_pct
                        ));
                        ui.end_row();
                    });

                ui.add_space(8.0);
                ui.strong(RichText::new("Ampel-Ranking (Hover: Begruendung):").color(CAD_NAVY));
                ui.add_space(4.0);

                egui::ScrollArea::horizontal()
                    .id_salt("ccx_scan_ranking_scroll")
                    .show(ui, |ui| {
                        egui::Grid::new("ccx_lab_ranking_grid")
                            .striped(true)
                            .spacing([8.0, 4.0])
                            .show(ui, |ui| {
                                ui.strong("Ampel");
                                ui.strong("Parameter");
                                ui.strong("Ist -> Neu");
                                ui.strong("dTIR [um]");
                                ui.strong("Kosten");
                                ui.end_row();

                                for item in &rep.items {
                                    let (badge_txt, badge_col) =
                                        traffic_light_badge(item.traffic_light);
                                    ui.colored_label(
                                        badge_col,
                                        RichText::new(badge_txt).strong().small(),
                                    )
                                    .on_hover_text(sanitize_ui_text(&item.recommendation_de));
                                    ui.label(RichText::new(sanitize_ui_text(&item.name)).small().strong())
                                        .on_hover_text(sanitize_ui_text(&item.engineering_reason_de));
                                    ui.label(
                                        RichText::new(format!(
                                            "{} -> {} {}",
                                            item.current_tol, item.candidate_wider_tol, item.unit
                                        ))
                                        .small(),
                                    );
                                    let dtir_col = if item.delta_runout_um < -0.2 {
                                        CAD_GREEN
                                    } else if item.delta_runout_um <= 0.6 {
                                        CAD_BLUE
                                    } else {
                                        HAINBUCH_RED
                                    };
                                    ui.colored_label(
                                        dtir_col,
                                        RichText::new(format!("{:+.2}", item.delta_runout_um))
                                            .small()
                                            .strong(),
                                    );
                                    ui.colored_label(
                                        CAD_GREEN,
                                        RichText::new(format!(
                                            "-{:.0}%",
                                            item.estimated_cost_saving_pct
                                        ))
                                        .small(),
                                    );
                                    ui.end_row();
                                }
                            });
                    });

                ui.add_space(10.0);
                let apply_btn = egui::Button::new(
                    RichText::new("GRUEN/UEBERBESTIMMT im Optimierer uebernehmen ->")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(CAD_GREEN)
                .corner_radius(CornerRadius::same(4));
                if ui.add(apply_btn).clicked() {
                    *action = CalculixLabAction::ApplyTolerancesInOptimizer;
                }
            } else {
                ui.label(
                    RichText::new(
                        "Starte links den 360-Grad Toleranz-Scan, um Angst-Toleranzen, elastische Ausmittelung und statische Doppelpassungen zu identifizieren.",
                    )
                    .color(CAD_MUTED),
                );
            }
        });
    });
}

fn draw_calculix_solver_tab(
    state: &mut CalculixLabState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    has_solid: bool,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    status_toast: &mut String,
) {
    let ccx_bin = state.ccx_binary().map(Path::to_path_buf);
    let has_asm = assembly_ctx.is_some_and(|(a, _)| !a.components.is_empty());

    // Live ccx solver detection banner
    let (ban_bg, ban_stroke, ban_col, ban_txt) = match ccx_bin.as_ref() {
        Some(path) => (
            Color32::from_rgb(235, 249, 240),
            CAD_GREEN,
            CAD_GREEN,
            format!("OK: ccx gefunden: {}", path.display()),
        ),
        None => (
            Color32::from_rgb(245, 247, 250),
            SW_BORDER,
            CAD_MUTED,
            "ccx nicht installiert (Export jederzeit moeglich; fuer Live-Rechnung z. B. brew install calculix-ccx)"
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
                        state.refresh_ccx_binary();
                    }
                });
            });
        });

    ui.add_space(10.0);

    ui.columns(2, |cols| {
        // Left Column: Export Mode + Settings + Export & Live Solve Buttons
        studio_card(&mut cols[0], "CalculiX (.inp) Deck & Live-Solver", |ui| {
            ui.strong("Export-Modus:");
            ui.add_space(3.0);
            ui.horizontal_wrapped(|ui| {
                ui.selectable_value(
                    &mut state.export_mode,
                    CalculixExportMode::SinglePart,
                    "Einzelteil (.inp)",
                );
                let asm_lbl = match assembly_ctx {
                    Some((a, _)) if !a.components.is_empty() => format!(
                        "Mehrkoerper-Baugruppe ({} Komp., 2-Koerper Kontakt)",
                        a.components.len()
                    ),
                    _ => "Mehrkoerper-Baugruppe (keine aktiv)".to_string(),
                };
                ui.add_enabled(
                    has_asm,
                    egui::Button::selectable(
                        state.export_mode == CalculixExportMode::MultiBodyAssembly,
                        asm_lbl,
                    ),
                )
                .clicked()
                .then(|| state.export_mode = CalculixExportMode::MultiBodyAssembly);
            });
            if state.export_mode == CalculixExportMode::MultiBodyAssembly && !has_asm {
                state.export_mode = CalculixExportMode::SinglePart;
            }

            ui.add_space(8.0);
            egui::Grid::new("ccx_export_cfg_grid")
                .num_columns(2)
                .spacing([12.0, 5.0])
                .show(ui, |ui| {
                    ui.label("Netzfeinheit (4..16):");
                    ui.add(egui::Slider::new(&mut state.ccx_cfg.grid_resolution, 4..=16));
                    ui.end_row();

                    ui.label("Solver-Timeout:");
                    ui.add(
                        egui::DragValue::new(&mut state.solver_timeout_secs)
                            .speed(5.0)
                            .range(15..=600)
                            .suffix(" s"),
                    );
                    ui.end_row();
                });

            ui.add_space(4.0);
            ui.checkbox(
                &mut state.ccx_cfg.auto_defeature,
                "Auto-Defeaturing vor Vernetzung",
            );
            ui.checkbox(
                &mut state.ccx_cfg.include_bolt_pretension,
                "1D B31 Schraubenvorspannung (*PRE-TENSION SECTION)",
            );
            if state.export_mode == CalculixExportMode::MultiBodyAssembly {
                ui.checkbox(
                    &mut state.ccx_cfg.include_contact_pair,
                    "2-Koerper Surface-to-Surface Kontakt (*CONTACT PAIR)",
                );
            }
            ui.checkbox(
                &mut state.ccx_cfg.include_centrifugal,
                "Fliehkraft (*DLOAD CENTRIF)",
            );

            ui.add_space(10.0);
            let can_run = match state.export_mode {
                CalculixExportMode::SinglePart => has_solid,
                CalculixExportMode::MultiBodyAssembly => has_asm,
            };

            ui.horizontal_wrapped(|ui| {
                let exp_btn = egui::Button::new(
                    RichText::new("CalculiX .inp exportieren...")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(CAD_BLUE)
                .corner_radius(CornerRadius::same(4));
                if ui.add_enabled(can_run, exp_btn).clicked() {
                    state.ccx_cfg.defeature_config = state.defeature_cfg.clone();
                    let default_fname = match state.export_mode {
                        CalculixExportMode::SinglePart => format!("{}_ccx.inp", doc.name),
                        CalculixExportMode::MultiBodyAssembly => assembly_ctx
                            .map(|(a, _)| format!("{}_assembly_ccx.inp", a.name))
                            .unwrap_or_else(|| "assembly_ccx.inp".to_string()),
                    };
                    if let Some(path) = rfd::FileDialog::new()
                        .set_file_name(&default_fname)
                        .add_filter("CalculiX Input Deck", &["inp"])
                        .save_file()
                    {
                        run_export_and_validate(state, doc, assembly_ctx, &path, status_toast);
                    }
                }

                if ccx_bin.is_some() {
                    let solve_btn = egui::Button::new(
                        RichText::new("Live mit CalculiX (ccx) rechnen")
                            .strong()
                            .color(Color32::WHITE),
                    )
                    .fill(HAINBUCH_RED)
                    .corner_radius(CornerRadius::same(4));
                    if ui.add_enabled(can_run, solve_btn).clicked() {
                        run_live_calculix_solve(state, doc, assembly_ctx, status_toast);
                    }
                }
            });
        });

        // Right Column: Export/Validation Scorecard + Real .frd Live Results
        studio_card(
            &mut cols[1],
            "CalculiX Validierung & Live-Ergebnisse (.frd)",
            |ui| {
                if let Some(ref err) = state.last_ccx_error {
                    Frame::NONE
                        .fill(Color32::from_rgb(254, 240, 240))
                        .stroke(Stroke::new(1.2_f32, HAINBUCH_RED))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 6))
                        .show(ui, |ui| {
                            ui.colored_label(
                                HAINBUCH_RED,
                                RichText::new(sanitize_ui_text(err)).strong().small(),
                            );
                        });
                    ui.add_space(6.0);
                }

                if let Some(ref rep) = state.last_ccx_report {
                    ui.strong(RichText::new("Letzter .inp Export:").color(CAD_NAVY));
                    egui::Grid::new("ccx_export_report_grid")
                        .striped(true)
                        .spacing([12.0, 4.0])
                        .show(ui, |ui| {
                            ui.strong("Datei:");
                            ui.label(RichText::new(&rep.output_path).small());
                            ui.end_row();
                            ui.strong("Netz / Elemente:");
                            ui.label(format!(
                                "{} Knoten | {} Elemente | {} B31-Schrauben | {} Kontaktpaare",
                                rep.node_count,
                                rep.element_count,
                                rep.bolt_pretension_sections,
                                rep.contact_pairs_count
                            ));
                            ui.end_row();
                            if !rep.body_bc_summary.is_empty() {
                                ui.strong("Koerper-Lagerung:");
                                ui.label(
                                    RichText::new(sanitize_ui_text(&rep.body_bc_summary.join(" | ")))
                                        .small()
                                        .color(CAD_MUTED),
                                );
                                ui.end_row();
                            }
                            ui.strong("Vernetzer / Groesse:");
                            ui.label(format!(
                                "{} ({:.1} KB)",
                                rep.mesher_used,
                                rep.file_size_bytes as f64 / 1024.0
                            ));
                            ui.end_row();
                            if let Some(ref val_errs) = state.last_ccx_validation_errors {
                                ui.strong("Deck-Validierung:");
                                if val_errs.is_empty() {
                                    ui.colored_label(
                                        CAD_GREEN,
                                        RichText::new("OK: 0 Fehler (ccx-konform)").strong(),
                                    );
                                } else {
                                    ui.colored_label(
                                        HAINBUCH_RED,
                                        RichText::new(format!("FAIL: {} Fehler", val_errs.len()))
                                            .strong(),
                                    );
                                }
                                ui.end_row();
                            }
                        });
                    if let Some(ref val_errs) = state.last_ccx_validation_errors {
                        for ve in val_errs.iter().take(6) {
                            ui.colored_label(HAINBUCH_RED, RichText::new(format!("- {ve}")).small());
                        }
                    }
                    ui.add_space(10.0);
                    ui.separator();
                    ui.add_space(6.0);
                }

                if let Some(ref solve) = state.last_ccx_solve {
                    let (conv_txt, conv_col) = if solve.converged {
                        ("KONVERGIERT (OK)", CAD_GREEN)
                    } else {
                        ("NICHT KONVERGIERT (FAIL)", HAINBUCH_RED)
                    };
                    ui.horizontal_wrapped(|ui| {
                        ui.strong(RichText::new("Live CalculiX (.frd) Auswertung:").color(CAD_NAVY));
                        ui.colored_label(conv_col, RichText::new(conv_txt).strong());
                    });
                    ui.add_space(4.0);

                    egui::Grid::new("ccx_live_solve_grid")
                        .striped(true)
                        .spacing([14.0, 5.0])
                        .show(ui, |ui| {
                            ui.strong("Exit-Code / Laufzeit:");
                            ui.label(format!(
                                "Exit {} | {:.2} s ({} Knoten, {} Elem.)",
                                solve.exit_code,
                                solve.elapsed_s,
                                solve.node_count,
                                solve.element_count
                            ));
                            ui.end_row();

                            ui.strong("Max. Verschiebung:");
                            ui.label(
                                RichText::new(format!("{:.4} mm", solve.max_displacement_mm))
                                    .strong(),
                            );
                            ui.end_row();

                            ui.strong("Radial-Rundlauf TIR:");
                            ui.colored_label(
                                CAD_BLUE,
                                RichText::new(format!("{:.2} um", solve.max_radial_tir_um))
                                    .strong(),
                            );
                            ui.end_row();

                            ui.strong("Max. Von Mises Spannung:");
                            ui.label(
                                RichText::new(format!("{:.1} MPa", solve.max_von_mises_mpa))
                                    .strong(),
                            );
                            ui.end_row();

                            ui.strong("Max. Kontaktpressung:");
                            ui.label(format!("{:.1} MPa", solve.max_contact_pressure_mpa));
                            ui.end_row();

                            ui.strong("Max. Klaffen (Gap):");
                            let gap_col = if solve.max_gap_opening_um > 5.0 {
                                HAINBUCH_RED
                            } else {
                                CAD_GREEN
                            };
                            ui.colored_label(
                                gap_col,
                                RichText::new(format!("{:.2} um", solve.max_gap_opening_um))
                                    .strong(),
                            );
                            ui.end_row();
                        });

                    if !solve.warnings.is_empty() {
                        ui.add_space(6.0);
                        egui::CollapsingHeader::new(
                            RichText::new(format!("CalculiX Warnungen ({})", solve.warnings.len()))
                                .small()
                                .color(CAD_AMBER),
                        )
                        .show(ui, |ui| {
                            for w in solve.warnings.iter().take(15) {
                                ui.label(RichText::new(w).small().color(CAD_AMBER));
                            }
                        });
                    }
                    if !solve.stdout_tail.trim().is_empty() {
                        egui::CollapsingHeader::new(
                            RichText::new("Solver-Protokoll (stdout)").small(),
                        )
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(&solve.stdout_tail)
                                    .monospace()
                                    .small()
                                    .color(CAD_MUTED),
                            );
                        });
                    }
                } else if state.last_ccx_report.is_none() && state.last_ccx_error.is_none() {
                    ui.label(
                        RichText::new(
                            "Exportiere ein solver-konformes CalculiX .inp Deck oder starte direkt eine Live-Rechnung mit ccx.",
                        )
                        .color(CAD_MUTED),
                    );
                }
            },
        );
    });
}

fn run_export_and_validate(
    state: &mut CalculixLabState,
    doc: &PartDocument,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    out_path: &Path,
    status_toast: &mut String,
) -> bool {
    let res = match state.export_mode {
        CalculixExportMode::SinglePart => {
            export_calculix_inp(doc, &state.load_case, &state.ccx_cfg, out_path)
        }
        CalculixExportMode::MultiBodyAssembly => {
            if let Some((asm, _)) = assembly_ctx {
                export_assembly_calculix_inp(asm, &state.load_case, &state.ccx_cfg, out_path)
            } else {
                export_calculix_inp(doc, &state.load_case, &state.ccx_cfg, out_path)
            }
        }
    };
    match res {
        Ok(rep) => {
            let val_errs = std::fs::read_to_string(out_path)
                .map(|txt| validate_calculix_inp(&txt))
                .unwrap_or_else(|e| vec![format!("Deck konnte nicht geprueft werden: {e}")]);
            *status_toast = format!(
                "CalculiX .inp exportiert: {} Knoten, {} Elem. | Validierung: {} Fehler",
                rep.node_count,
                rep.element_count,
                val_errs.len()
            );
            state.last_ccx_report = Some(rep);
            state.last_ccx_validation_errors = Some(val_errs);
            state.last_ccx_error = None;
            true
        }
        Err(e) => {
            let msg = format!("CalculiX .inp Export fehlgeschlagen: {e}");
            *status_toast = msg.clone();
            state.last_ccx_error = Some(msg);
            false
        }
    }
}

fn run_live_calculix_solve(
    state: &mut CalculixLabState,
    doc: &PartDocument,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    status_toast: &mut String,
) {
    state.ccx_cfg.defeature_config = state.defeature_cfg.clone();
    let temp_dir = match LabTempDir::new("ccx_job") {
        Ok(d) => Arc::new(d),
        Err(e) => {
            let msg = format!("CalculiX Temp-Ordner konnte nicht angelegt werden: {e}");
            *status_toast = msg.clone();
            state.last_ccx_error = Some(msg);
            return;
        }
    };
    let inp_path = temp_dir.path().join("hainbuch_live.inp");
    state.live_temp_dir = Some(temp_dir);

    if !run_export_and_validate(state, doc, assembly_ctx, &inp_path, status_toast) {
        return;
    }

    match run_calculix_solver(&inp_path, state.solver_timeout_secs) {
        Ok(solve) => {
            *status_toast = format!(
                "CalculiX (ccx) fertig: {} | u_max={:.4} mm | TIR={:.2} um | s_vM={:.1} MPa ({:.1} s)",
                if solve.converged { "OK" } else { "WARN" },
                solve.max_displacement_mm,
                solve.max_radial_tir_um,
                solve.max_von_mises_mpa,
                solve.elapsed_s
            );
            state.last_ccx_solve = Some(solve);
            state.last_ccx_error = None;
        }
        Err(e) => {
            let msg = format!("CalculiX Live-Solver Fehler: {e}");
            *status_toast = msg.clone();
            state.last_ccx_error = Some(msg);
        }
    }
}

fn draw_clamping_force_curve_tab(
    state: &mut CalculixLabState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    status_toast: &mut String,
) {
    state.clamping_cfg.chuck_material = doc.material;
    ui.columns(2, |cols| {
        studio_card(&mut cols[0], "Nichtlineare Spannkraft- & Werkstueck-Parameter", |ui| {
            egui::Grid::new("clamping_curve_inputs")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Zugkraft F_ax:");
                    ui.add(
                        egui::DragValue::new(&mut state.clamping_cfg.axial_draw_force_n)
                            .speed(500.0)
                            .range(1_000.0..=250_000.0)
                            .suffix(" N"),
                    );
                    ui.end_row();

                    ui.label("Keilwinkel (Halbwinkel):");
                    ui.add(
                        egui::DragValue::new(&mut state.clamping_cfg.cone_half_angle_deg)
                            .speed(0.25)
                            .range(2.0..=40.0)
                            .suffix(" deg"),
                    );
                    ui.end_row();

                    ui.label("Reibwert Kegel / Werkstueck:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.cone_friction_mu)
                                .speed(0.01)
                                .range(0.0..=0.5),
                        );
                        ui.label("/");
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.workpiece_friction_mu)
                                .speed(0.01)
                                .range(0.02..=0.6),
                        );
                    });
                    ui.end_row();

                    ui.label("Werkstueck OD / ID (Rohr):");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.workpiece_od_mm)
                                .speed(0.5)
                                .range(4.0..=300.0)
                                .suffix(" mm"),
                        );
                        ui.label("/");
                        let max_id = (state.clamping_cfg.workpiece_od_mm - 0.5).max(0.0);
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.workpiece_id_mm)
                                .speed(0.5)
                                .range(0.0..=max_id)
                                .suffix(" mm"),
                        );
                    });
                    ui.end_row();

                    ui.label("Werkstueck-Material:");
                    egui::ComboBox::from_id_salt("clamping_wp_mat")
                        .selected_text(sanitize_ui_text(state.clamping_cfg.workpiece_material.name()))
                        .show_ui(ui, |ui| {
                            for m in MaterialKind::ALL {
                                ui.selectable_value(
                                    &mut state.clamping_cfg.workpiece_material,
                                    m,
                                    sanitize_ui_text(m.name()),
                                );
                            }
                        });
                    ui.end_row();

                    ui.label("Schnittmoment / Temperatur dT:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.cutting_torque_nm)
                                .speed(5.0)
                                .range(0.0..=5_000.0)
                                .suffix(" Nm"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.delta_temp_c)
                                .speed(1.0)
                                .range(-60.0..=150.0)
                                .suffix(" K"),
                        );
                    });
                    ui.end_row();

                    ui.label("Betriebs- / Max-Drehzahl:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.operating_rpm)
                                .speed(100.0)
                                .range(0.0..=30_000.0)
                                .suffix(" rpm"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.max_rpm)
                                .speed(250.0)
                                .range(1_000.0..=40_000.0)
                                .suffix(" rpm"),
                        );
                    });
                    ui.end_row();

                    ui.label("Hersteller-Limit / Reib-Unsich.:");
                    ui.horizontal(|ui| {
                        let mut has_mfr = state.clamping_cfg.manufacturer_max_rpm.is_some();
                        if ui.checkbox(&mut has_mfr, "n_max").changed() {
                            state.clamping_cfg.manufacturer_max_rpm = if has_mfr {
                                Some(state.clamping_cfg.max_rpm.min(8_000.0))
                            } else {
                                None
                            };
                        }
                        if let Some(ref mut mfr_rpm) = state.clamping_cfg.manufacturer_max_rpm {
                            ui.add(
                                egui::DragValue::new(mfr_rpm)
                                    .speed(100.0)
                                    .range(500.0..=40_000.0)
                                    .suffix(" rpm"),
                            );
                        }
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.friction_uncertainty_pct)
                                .prefix("+/-")
                                .speed(1.0)
                                .range(0.0..=75.0)
                                .suffix(" %"),
                        );
                    });
                    ui.end_row();
                });

            ui.add_space(8.0);
            if ui
                .button(RichText::new("Spannkraft-Kurve berechnen").strong().color(CAD_NAVY))
                .clicked()
            {
                match analyze_clamping_system(&state.clamping_cfg) {
                    Ok(rep) => {
                        *status_toast = sanitize_ui_text(&rep.summary_de);
                        state.clamping_report = Some(rep);
                        state.clamping_error = None;
                    }
                    Err(e) => {
                        state.clamping_error = Some(sanitize_ui_text(&e));
                        state.clamping_report = None;
                    }
                }
            }
            if let Some(ref err) = state.clamping_error {
                ui.colored_label(HAINBUCH_RED, RichText::new(err).small());
            }
        });

        studio_card(&mut cols[1], "Spannkraft-Scorecard & Drehzahlkurve", |ui| {
            if let Some(ref rep) = state.clamping_report {
                let col = match rep.verdict {
                    ClampingVerdict::Pass => CAD_GREEN,
                    ClampingVerdict::Fail => HAINBUCH_RED,
                    ClampingVerdict::NotVerified => CAD_AMBER,
                };
                ui.colored_label(
                    col,
                    RichText::new(sanitize_ui_text(&rep.summary_de)).strong().small(),
                );
                ui.add_space(6.0);
                egui::Grid::new("clamping_kpi_grid")
                    .num_columns(2)
                    .spacing([12.0, 3.0])
                    .show(ui, |ui| {
                        ui.label("Keiluebersetzung / Wirkungsgrad:");
                        ui.strong(format!(
                            "{:.2}x ({:.1}%)",
                            rep.wedge_amplification_ratio, rep.wedge_efficiency_pct
                        ));
                        ui.end_row();

                        ui.label("Thermischer Kraftshift:");
                        ui.label(format!(
                            "{:+.0} N ({:+.2} um)",
                            rep.thermal_radial_shift_n, rep.thermal_radial_interference_um
                        ));
                        ui.end_row();

                        ui.label("Lame-Einfall OD / Bohrung:");
                        ui.label(format!(
                            "{:.2} um / {:.2} um (sigma_vM={:.1} MPa)",
                            rep.operating_point.workpiece_outer_collapse_um,
                            rep.operating_point.workpiece_bore_collapse_um,
                            rep.operating_point.workpiece_von_mises_mpa
                        ));
                        ui.end_row();

                        ui.label("Sicherheit Grip (konserv.) / Crush:");
                        let sf_col = if rep.operating_point.conservative_grip_safety_factor
                            >= state.clamping_cfg.min_safety_factor
                            && rep.operating_point.crush_safety_factor >= 1.25
                        {
                            CAD_GREEN
                        } else {
                            HAINBUCH_RED
                        };
                        ui.colored_label(
                            sf_col,
                            RichText::new(format!(
                                "S_grip_kons={:.2} | S_crush={:.2}",
                                rep.operating_point.conservative_grip_safety_factor,
                                rep.operating_point.crush_safety_factor
                            ))
                            .strong(),
                        );
                        ui.end_row();

                        ui.label("Futter-Aufweitung / Seriensteifigk.:");
                        ui.label(format!(
                            "{:.2} um | {:.0} N/mm",
                            rep.operating_point.chuck_radial_expansion_um,
                            rep.series_radial_stiffness_n_mm
                        ));
                        ui.end_row();

                        ui.label("Geschaetztes Grifflimit / Nulldurchgang:");
                        ui.strong(format!(
                            "{:.0} rpm / {:.0} rpm",
                            rep.estimated_grip_limit_rpm, rep.zero_force_rpm
                        ));
                        ui.end_row();

                        ui.label("Betriebsfenster / Begrenzer:");
                        let env_str = match (
                            rep.operating_envelope.min_safe_rpm,
                            rep.operating_envelope.max_safe_envelope_rpm,
                        ) {
                            (Some(lo), Some(hi)) => format!(
                                "{lo:.0}..{hi:.0} rpm ({})",
                                sanitize_ui_text(&rep.operating_envelope.limiting_factor)
                            ),
                            _ => sanitize_ui_text(&rep.operating_envelope.limiting_factor),
                        };
                        ui.label(env_str);
                        ui.end_row();
                    });

                for w in &rep.warnings {
                    ui.colored_label(
                        CAD_AMBER,
                        RichText::new(format!("- {}", sanitize_ui_text(w))).small(),
                    );
                }
                ui.add_space(4.0);
                ui.label(
                    RichText::new(sanitize_ui_text(&rep.operating_envelope.disclaimer_de))
                        .small()
                        .color(CAD_MUTED),
                );
            } else {
                ui.label(
                    RichText::new("Klicken Sie auf 'Spannkraft-Kurve berechnen', um Fliehkraftverlust, Lame-Rohrverformung und sichere Grenzdrehzahl zu pruefen.")
                        .color(CAD_MUTED),
                );
            }
        });
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calculix_lab_badges_merge_and_headless_smoke() {
        for tl in [
            TrafficLight::GreenLoosen,
            TrafficLight::YellowControlDirection,
            TrafficLight::RedKeepTight,
            TrafficLight::RedOverconstrained,
        ] {
            let (lbl, _) = traffic_light_badge(tl);
            assert!(lbl.is_ascii());
        }

        let mut user_lc = ScanLoadCase {
            axial_draw_force_n: 55_000.0,
            spindle_rpm: 8_000.0,
            target_max_runout_um: 6.0,
            ..Default::default()
        };
        let inferred = ScanLoadCase {
            axial_draw_force_n: 40_000.0,
            segment_count: 6,
            workpiece_dia_mm: 52.0,
            cone_contact_length_mm: 48.0,
            ..Default::default()
        };
        merge_assembly_geometry_into_load_case(&mut user_lc, &inferred);
        assert!((user_lc.axial_draw_force_n - 55_000.0).abs() < 1e-9);
        assert_eq!(user_lc.segment_count, 6);

        let doc = PartDocument::sample_hainbuch_flange();
        let mut state = CalculixLabState::default();
        let (_def, def_rep) = defeature_for_simulation(&doc, &state.defeature_cfg, false);
        state.defeature_report = Some(def_rep);
        state.scan_report = Some(run_assembly_tolerance_scan(
            "TestChuck",
            &state.load_case,
            &state.tol_specs,
            64,
        ));
        state.clamping_report = analyze_clamping_system(&state.clamping_cfg).ok();
        assert!(state.latest_joint_gap_um().is_some());

        let ctx = egui::Context::default();
        let mut toast = String::new();
        for tab in [
            CalculixSubTab::ToleranceScan360,
            CalculixSubTab::CalculixSolver,
            CalculixSubTab::ClampingForceCurve,
        ] {
            state.active_tab = tab;
            let mut full_out = ctx.run_ui(egui::RawInput::default(), |ui| {
                egui::CentralPanel::default().show(ui, |ui| {
                    let act = ui_calculix_lab(&mut state, ui, &doc, true, None, &mut toast);
                    assert_eq!(act, CalculixLabAction::None);
                });
            });
            full_out.textures_delta.clear();
        }
    }
}
