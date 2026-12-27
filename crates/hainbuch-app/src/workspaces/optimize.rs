//! Separated Engineering Studio Lab: Closed-Loop Bauteil-Optimierer (`CenterMode::Optimize`).
//!
//! Enables engineers to directly modify and improve the active 3D parametric CAD part with
//! full Undo safety and quantified Before / After scorecards:
//! 1. Auto-Auswuchten (ISO 1940-1 closed-loop balance hole)
//! 2. Angst-Toleranzen uebernehmen (PMI GD&T optimization from 360-deg Tolerance Scan)
//! 3. Symmetrische KSS-Spuelkanaele ins 3D-Modell bohren
//! 4. Werkstoff & Globale Parameter direkt tunen

use crate::document::DocumentController;
use crate::ui::dialogs::ALL_ISO1940_GRADES;
use crate::ui::theme::{
    CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED, SW_BORDER, SW_SURFACE_WHITE,
};
use crate::ui::CenterMode;
use crate::workspaces::{draw_studio_header, sanitize_ui_text, studio_card, StudioNavAction};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::evidence::{
    EngineeringEvidenceGraph, EvidenceStatus, ReleaseDecision, ValidationPolicy,
    NODE_STRUCTURAL_FEM,
};
use hainbuch_core::metrology::BalancingAxis;
use hainbuch_core::optimizer::{
    AutoBalanceConfig, OptimizationActionResult, PartEngineeringSnapshot,
};
use hainbuch_core::tolerance_scan::{ToleranceScanReport, TrafficLight};
use hainbuch_core::workholding::{WorkholdingOptimizationReport, WorkholdingRequirements};
use hainbuch_core::MaterialKind;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum EvidencePolicyChoice {
    #[default]
    ConceptDesign,
    IndustrialRelease,
    SafetyCriticalProduction,
    AccreditedProductionRelease,
    AccreditedLabSignedRelease,
    DigitalTwinRelease,
}

impl EvidencePolicyChoice {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::ConceptDesign => "Konzept (concept_design)",
            Self::IndustrialRelease => "Industrie-Freigabe (industrial_release)",
            Self::SafetyCriticalProduction => "Sicherheitskritisch (safety_critical)",
            Self::AccreditedProductionRelease => {
                "Akkreditiert + Kalibriert (accredited_production)"
            }
            Self::AccreditedLabSignedRelease => "DAkkS Labor-Signiert (accredited_lab_signed)",
            Self::DigitalTwinRelease => "Digital Twin (digital_twin_release)",
        }
    }

    pub fn to_policy(self) -> ValidationPolicy {
        match self {
            Self::ConceptDesign => ValidationPolicy::concept_design(),
            Self::IndustrialRelease => ValidationPolicy::industrial_release(),
            Self::SafetyCriticalProduction => ValidationPolicy::safety_critical_production(),
            Self::AccreditedProductionRelease => ValidationPolicy::accredited_production_release(),
            Self::AccreditedLabSignedRelease => ValidationPolicy::accredited_lab_signed_release(),
            Self::DigitalTwinRelease => ValidationPolicy::digital_twin_release(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct OptimizeLabState {
    pub balance_cfg: AutoBalanceConfig,
    // KSS symmetric flush channel inputs
    pub kss_count: u32,
    pub kss_dia_mm: f64,
    pub kss_bcd_mm: f64,
    pub kss_depth_mm: f64,
    pub kss_drill_from_top: bool,
    // Material & global parameters staging
    pub selected_material: MaterialKind,
    pub param_drafts: Vec<(String, f64, String)>,
    pub synced_mesh_rev: u64,
    pub synced_doc_name: String,
    // Cached engineering snapshot & latest Before/After delta result
    pub current_snapshot: Option<PartEngineeringSnapshot>,
    pub snapshot_mesh_rev: u64,
    pub last_result: Option<OptimizationActionResult>,
    pub last_error: Option<String>,
    // v17.4 Multi-Fidelity Precision Workholding & Engineering Evidence Graph state
    pub workholding_req: WorkholdingRequirements,
    pub workholding_report: Option<WorkholdingOptimizationReport>,
    pub evidence_graph: Option<EngineeringEvidenceGraph>,
    pub policy_choice: EvidencePolicyChoice,
    pub release_decision: Option<ReleaseDecision>,
    pub last_refresh_summary: Option<String>,
    pub use_manufacturer_spec: bool,
    pub mfr_vendor: String,
    pub mfr_catalog_id: String,
    pub mfr_max_force_kn: f64,
}

impl Default for OptimizeLabState {
    fn default() -> Self {
        Self {
            balance_cfg: AutoBalanceConfig::default(),
            kss_count: 6,
            kss_dia_mm: 5.0,
            kss_bcd_mm: 100.0,
            kss_depth_mm: 45.0,
            kss_drill_from_top: true,
            selected_material: MaterialKind::AlloySteel42CrMo4,
            param_drafts: Vec::new(),
            synced_mesh_rev: u64::MAX,
            synced_doc_name: String::new(),
            current_snapshot: None,
            snapshot_mesh_rev: u64::MAX,
            last_result: None,
            last_error: None,
            workholding_req: WorkholdingRequirements::default(),
            workholding_report: None,
            evidence_graph: None,
            policy_choice: EvidencePolicyChoice::IndustrialRelease,
            release_decision: None,
            last_refresh_summary: None,
            use_manufacturer_spec: false,
            mfr_vendor: "Hainbuch GmbH".into(),
            mfr_catalog_id: "TOPlus-mini-65".into(),
            mfr_max_force_kn: 110.0,
        }
    }
}

impl OptimizeLabState {
    pub fn selected_validation_policy(&self) -> ValidationPolicy {
        self.policy_choice.to_policy()
    }
    /// Syncs material and editable numeric parameter drafts whenever the active document or mesh changes.
    pub fn sync_from_controller(&mut self, ctrl: &DocumentController) {
        if self.synced_mesh_rev == ctrl.mesh_revision && self.synced_doc_name == ctrl.doc.name {
            return;
        }
        let doc_changed = self.synced_doc_name != ctrl.doc.name;
        self.selected_material = ctrl.doc.material;
        self.param_drafts = ctrl
            .doc
            .parameters
            .iter()
            .map(|p| {
                let val = ctrl
                    .resolved_parameters
                    .get(&p.name)
                    .copied()
                    .or_else(|| p.expr.trim().parse::<f64>().ok())
                    .unwrap_or(0.0);
                (p.name.clone(), val, p.unit.clone())
            })
            .collect();
        // Auto-suggest KSS bolt-circle diameter & depth only when switching documents (never clobber
        // user-edited values or OpenFOAM -> Optimize handoff parameters on post-mutation resyncs).
        if doc_changed {
            let dx = (ctrl.mass_props.bbox_max[0] - ctrl.mass_props.bbox_min[0]).abs();
            let dz = (ctrl.mass_props.bbox_max[2] - ctrl.mass_props.bbox_min[2]).abs();
            let outer_d = dx.max(dz);
            if outer_d.is_finite() && outer_d > 20.0 {
                let max_bcd = (outer_d - 12.0).max(12.0);
                self.kss_bcd_mm = (outer_d * 0.68).clamp(12.0, max_bcd).round();
            }
            let dy = (ctrl.mass_props.bbox_max[1] - ctrl.mass_props.bbox_min[1]).abs();
            if dy.is_finite() && dy > 10.0 {
                self.kss_depth_mm = (dy * 0.65).clamp(5.0, dy).round();
            }
        }
        self.synced_mesh_rev = ctrl.mesh_revision;
        self.synced_doc_name = ctrl.doc.name.clone();
    }

    pub fn force_resync(&mut self) {
        self.synced_mesh_rev = u64::MAX;
    }

    pub fn clear_results(&mut self) {
        self.current_snapshot = None;
        self.snapshot_mesh_rev = u64::MAX;
        self.last_result = None;
        self.last_error = None;
        self.workholding_report = None;
        self.evidence_graph = None;
        self.release_decision = None;
        self.last_refresh_summary = None;
        self.synced_mesh_rev = u64::MAX;
        self.synced_doc_name.clear();
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OptimizeAction {
    None,
    BackTo3D,
    SwitchMode(CenterMode),
    RefreshSnapshot,
    UndoLast,
    RunAutoBalance,
    RunApplyTolerances,
    RunAddKssChannels,
    RunMaterialAndParams,
    RefreshEvidenceGraph,
    RunWorkholdingMultiFidelity,
    LoadBestWorkholdingCandidate,
}

pub fn ui_optimize_lab(
    state: &mut OptimizeLabState,
    ui: &mut egui::Ui,
    ctrl: &DocumentController,
    latest_scan: Option<&ToleranceScanReport>,
) -> OptimizeAction {
    state.sync_from_controller(ctrl);
    let mut action = OptimizeAction::None;
    let has_solid = ctrl.solid.is_some();
    let can_undo = ctrl.undo.can_undo() || ctrl.has_modified_transaction();

    let nav = draw_studio_header(
        ui,
        "Bauteil-Optimierer (Closed-Loop Aendern & Verbessern)",
        "Direkte parametrische 3D-Bauteil-Verbesserung mit automatischem Undo-Snapshot, OCCT-Rebuild & Vorher/Nachher-Nachweis",
        Some(("Messlabor & Wuchten ->", CenterMode::Metrology)),
    );
    match nav {
        StudioNavAction::None => {}
        StudioNavAction::BackTo3D => return OptimizeAction::BackTo3D,
        StudioNavAction::SwitchMode(m) => return OptimizeAction::SwitchMode(m),
    }

    ui.add_space(8.0);

    // Top Live Status Bar: Current PartEngineeringSnapshot + Refresh + Undo
    Frame::NONE
        .fill(SW_SURFACE_WHITE)
        .stroke(Stroke::new(1.0_f32, SW_BORDER))
        .corner_radius(CornerRadius::same(6))
        .inner_margin(Margin::symmetric(12, 8))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal_wrapped(|ui| {
                ui.strong(RichText::new("Aktueller Bauteil-Status:").color(CAD_NAVY));
                if let Some(ref snap) = state.current_snapshot {
                    if state.snapshot_mesh_rev != ctrl.mesh_revision {
                        ui.colored_label(CAD_AMBER, RichText::new("(veraltet)").small());
                    }
                    ui.label(format!("Masse: {:.3} kg", snap.mass_kg));
                    ui.separator();
                    ui.label(format!("e: {:.1} um", snap.eccentricity_um));
                    ui.separator();
                    let eff_g = snap.balancing_g_mm_s.max(snap.dynamic_g_mm_s);
                    let g_col = if eff_g <= state.balance_cfg.target_grade.max_mm_s() {
                        CAD_GREEN
                    } else {
                        HAINBUCH_RED
                    };
                    ui.colored_label(
                        g_col,
                        RichText::new(format!(
                            "G_stat: {:.2} / G_dyn: {:.2} mm/s ({})",
                            snap.balancing_g_mm_s, snap.dynamic_g_mm_s, snap.balancing_grade
                        ))
                        .strong(),
                    );
                    ui.separator();
                    ui.label(format!("TIR: {:.1} um", snap.max_radial_runout_um));
                    ui.separator();
                    ui.label(format!("KSS: {:.1} l/min", snap.kss_flow_l_min));
                    ui.separator();
                    ui.label(format!("PMI: {}", snap.pmi_gdt_count));
                } else {
                    ui.label(
                        RichText::new(
                            "Noch kein Snapshot erfasst - klicke 'Zustand aktualisieren'",
                        )
                        .small()
                        .color(CAD_MUTED),
                    );
                }

                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    let undo_btn = egui::Button::new(
                        RichText::new("Letzte Optimierung rueckgaengig (Undo)")
                            .strong()
                            .color(if can_undo { HAINBUCH_RED } else { CAD_MUTED }),
                    )
                    .stroke(Stroke::new(
                        1.0_f32,
                        if can_undo { HAINBUCH_RED } else { SW_BORDER },
                    ))
                    .corner_radius(CornerRadius::same(4));
                    if ui.add_enabled(can_undo, undo_btn).clicked() {
                        action = OptimizeAction::UndoLast;
                    }
                    if ui
                        .add_enabled(
                            has_solid,
                            egui::Button::new(
                                RichText::new("Zustand aktualisieren")
                                    .strong()
                                    .color(CAD_BLUE),
                            ),
                        )
                        .clicked()
                    {
                        action = OptimizeAction::RefreshSnapshot;
                    }
                });
            });
        });

    ui.add_space(10.0);

    ui.columns(2, |cols| {
        // Left Column: 4 Clean Parametric Optimization Action Cards
        // Card 1: Auto-Auswuchten (ISO 1940-1)
        studio_card(&mut cols[0], "1. Auto-Auswuchten (ISO 1940-1)", |ui| {
            egui::Grid::new("opt_bal_grid")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Drehzahl / Achse:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.balance_cfg.rpm)
                                .speed(100.0)
                                .range(100.0..=30_000.0)
                                .suffix(" 1/min"),
                        );
                        for ax in [BalancingAxis::X, BalancingAxis::Y, BalancingAxis::Z] {
                            ui.selectable_value(&mut state.balance_cfg.axis, ax, ax.label());
                        }
                    });
                    ui.end_row();

                    ui.label("Ziel-Wuchtguete:");
                    egui::ComboBox::from_id_salt("opt_bal_grade_cb")
                        .selected_text(state.balance_cfg.target_grade.label())
                        .width(110.0)
                        .show_ui(ui, |ui| {
                            for g in ALL_ISO1940_GRADES {
                                ui.selectable_value(
                                    &mut state.balance_cfg.target_grade,
                                    g,
                                    format!("{} (<= {:.1} mm/s)", g.label(), g.max_mm_s()),
                                );
                            }
                        });
                    ui.end_row();

                    ui.label("Max. Bohrung / Tiefe:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.balance_cfg.max_hole_dia_mm)
                                .prefix("D ")
                                .speed(0.5)
                                .range(4.0..=30.0)
                                .suffix(" mm"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut state.balance_cfg.max_hole_depth_mm)
                                .prefix("T ")
                                .speed(0.5)
                                .range(3.0..=100.0)
                                .suffix(" mm"),
                        );
                    });
                    ui.end_row();
                });

            ui.checkbox(
                &mut state.balance_cfg.drill_from_top,
                "Von Stirnseite oben bohren (statt Spindelseite unten)",
            );
            ui.add_space(4.0);
            let btn = egui::Button::new(
                RichText::new("Wuchtbohrung automatisch einbauen")
                    .strong()
                    .color(Color32::WHITE),
            )
            .fill(HAINBUCH_RED)
            .corner_radius(CornerRadius::same(4));
            if ui.add_enabled(has_solid, btn).clicked() {
                action = OptimizeAction::RunAutoBalance;
            }
        });

        cols[0].add_space(8.0);

        // Card 2: Angst-Toleranzen uebernehmen
        studio_card(
            &mut cols[0],
            "2. Angst-Toleranzen uebernehmen (PMI GD&T)",
            |ui| {
                if let Some(rep) = latest_scan {
                    let actionable = rep
                        .items
                        .iter()
                        .filter(|it| {
                            matches!(
                                it.traffic_light,
                                TrafficLight::GreenLoosen | TrafficLight::RedOverconstrained
                            )
                        })
                        .count();
                    ui.label(
                        RichText::new(format!(
                            "Aktiver 360-Grad Scan ('{}'): {} GRUEN/Doppelpassungs-Empfehlungen (~{:.0}% Kostenersparnis).",
                            rep.assembly_name, actionable, rep.total_safe_cost_saving_pct
                        ))
                        .small()
                        .color(CAD_GREEN),
                    );
                } else {
                    ui.label(
                        RichText::new(
                            "Kein Scan-Bericht zwischengespeichert - ein 360-Grad Scan wird automatisch ausgefuehrt und ins PMI uebernommen.",
                        )
                        .small()
                        .color(CAD_MUTED),
                    );
                }
                ui.add_space(6.0);
                let btn = egui::Button::new(
                    RichText::new("Toleranz-Empfehlungen ins Bauteil (PMI) uebernehmen")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(CAD_BLUE)
                .corner_radius(CornerRadius::same(4));
                if ui.add_enabled(has_solid, btn).clicked() {
                    action = OptimizeAction::RunApplyTolerances;
                }
            },
        );

        cols[0].add_space(8.0);

        // Card 3: Symmetrische KSS-Spuelkanaele bohren
        studio_card(
            &mut cols[0],
            "3. Symmetrische KSS-Spuelkanaele bohren",
            |ui| {
                egui::Grid::new("opt_kss_grid")
                    .num_columns(2)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Kanal-Anzahl:");
                        ui.horizontal(|ui| {
                            for cnt in [3u32, 4, 6, 8] {
                                ui.selectable_value(&mut state.kss_count, cnt, format!("{cnt}x"));
                            }
                        });
                        ui.end_row();

                        ui.label("Durchm. / Lochkreis:");
                        ui.horizontal(|ui| {
                            ui.add(
                                egui::DragValue::new(&mut state.kss_dia_mm)
                                    .prefix("D ")
                                    .speed(0.2)
                                    .range(1.5..=20.0)
                                    .fixed_decimals(1)
                                    .suffix(" mm"),
                            );
                            ui.add(
                                egui::DragValue::new(&mut state.kss_bcd_mm)
                                    .prefix("LK ")
                                    .speed(1.0)
                                    .range(10.0..=400.0)
                                    .fixed_decimals(1)
                                    .suffix(" mm"),
                            );
                        });
                        ui.end_row();

                        ui.label("Bohrtiefe:");
                        ui.add(
                            egui::DragValue::new(&mut state.kss_depth_mm)
                                .speed(1.0)
                                .range(5.0..=250.0)
                                .fixed_decimals(1)
                                .suffix(" mm"),
                        );
                        ui.end_row();
                    });
                ui.checkbox(
                    &mut state.kss_drill_from_top,
                    "Von Stirnseite oben bohren (-Y)",
                );
                ui.add_space(4.0);
                let btn = egui::Button::new(
                    RichText::new("KSS-Spuelkanaele ins 3D-Modell bohren")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(CAD_GREEN)
                .corner_radius(CornerRadius::same(4));
                if ui.add_enabled(has_solid, btn).clicked() {
                    action = OptimizeAction::RunAddKssChannels;
                }
            },
        );

        cols[0].add_space(8.0);

        // Card 4: Werkstoff & Globale Parameter direkt tunen
        studio_card(
            &mut cols[0],
            "4. Werkstoff & Globale Parameter direkt tunen",
            |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.strong("Werkstoff:");
                    egui::ComboBox::from_id_salt("opt_material_cb")
                        .selected_text(state.selected_material.name())
                        .width(210.0)
                        .show_ui(ui, |ui| {
                            for mat in MaterialKind::ALL {
                                ui.selectable_value(&mut state.selected_material, mat, mat.name());
                            }
                        });
                });

                ui.add_space(6.0);
                if state.param_drafts.is_empty() {
                    ui.label(
                        RichText::new(
                            "Keine globalen Parameter im Dokument definiert (Werkstoffwechsel ist direkt anwendbar).",
                        )
                        .small()
                        .color(CAD_MUTED),
                    );
                } else {
                    egui::Grid::new("opt_params_grid")
                        .striped(true)
                        .spacing([10.0, 4.0])
                        .show(ui, |ui| {
                            ui.strong("Parameter");
                            ui.strong("Neuer Wert");
                            ui.end_row();
                            for (name, val, unit) in &mut state.param_drafts {
                                ui.label(name.as_str());
                                let mut dv = egui::DragValue::new(val).speed(0.5);
                                if !unit.is_empty() {
                                    dv = dv.suffix(format!(" {unit}"));
                                }
                                ui.add(dv);
                                ui.end_row();
                            }
                        });
                }

                ui.add_space(6.0);
                let btn = egui::Button::new(
                    RichText::new("Aenderungen anwenden & neu bewerten")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(CAD_NAVY)
                .corner_radius(CornerRadius::same(4));
                if ui.add_enabled(has_solid, btn).clicked() {
                    action = OptimizeAction::RunMaterialAndParams;
                }
            },
        );

        // Right Column: Prominent Vorher / Nachher Delta Comparison Table
        studio_card(
            &mut cols[1],
            "Vorher / Nachher Vergleichs-Tabelle (Closed-Loop Nachweis)",
            |ui| {
                if let Some(ref err) = state.last_error {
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

                if let Some(ref res) = state.last_result {
                    let (badge_txt, badge_bg, badge_col) = if res.applied {
                        (
                            "ANGEWENDET (OK)",
                            Color32::from_rgb(235, 249, 240),
                            CAD_GREEN,
                        )
                    } else {
                        (
                            "UNVERAENDERT",
                            Color32::from_rgb(255, 248, 232),
                            CAD_AMBER,
                        )
                    };

                    Frame::NONE
                        .fill(badge_bg)
                        .stroke(Stroke::new(1.2_f32, badge_col))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 8))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.horizontal_wrapped(|ui| {
                                ui.colored_label(
                                    badge_col,
                                    RichText::new(format!("[{badge_txt}] {}", res.action_name))
                                        .strong()
                                        .size(13.5),
                                );
                                if let Some(fid) = res.feature_id_added {
                                    ui.label(
                                        RichText::new(format!("(Feature #{fid})"))
                                            .small()
                                            .color(CAD_NAVY),
                                    );
                                }
                            });
                            ui.label(
                                RichText::new(sanitize_ui_text(&res.summary_de))
                                    .small()
                                    .color(CAD_NAVY),
                            );
                        });

                    ui.add_space(10.0);

                    let b = &res.before;
                    let a = &res.after;

                    egui::Grid::new("opt_before_after_grid")
                        .striped(true)
                        .spacing([14.0, 6.0])
                        .show(ui, |ui| {
                            ui.strong("Kennwert");
                            ui.strong("Vorher");
                            ui.strong("Nachher");
                            ui.strong("Delta");
                            ui.end_row();

                            delta_row_f64(
                                ui,
                                "Masse [kg]",
                                b.mass_kg,
                                a.mass_kg,
                                3,
                                DeltaGoal::Neutral,
                            );
                            delta_row_f64(
                                ui,
                                "Exzentrizitaet [um]",
                                b.eccentricity_um,
                                a.eccentricity_um,
                                2,
                                DeltaGoal::LowerIsBetter,
                            );

                            // Wuchtguete G_stat and 2-plane G_dyn with grade labels
                            ui.strong("Wuchtguete G_stat [mm/s]");
                            ui.label(format!("{:.3} ({})", b.balancing_g_mm_s, b.balancing_grade));
                            ui.label(
                                RichText::new(format!(
                                    "{:.3} ({})",
                                    a.balancing_g_mm_s, a.balancing_grade
                                ))
                                .strong(),
                            );
                            let dg = a.balancing_g_mm_s - b.balancing_g_mm_s;
                            let dg_col = delta_color(dg, DeltaGoal::LowerIsBetter);
                            ui.colored_label(dg_col, RichText::new(format!("{dg:+.3}")).strong());
                            ui.end_row();

                            delta_row_f64(
                                ui,
                                "2-Ebenen G_dyn [mm/s]",
                                b.dynamic_g_mm_s,
                                a.dynamic_g_mm_s,
                                3,
                                DeltaGoal::LowerIsBetter,
                            );

                            delta_row_f64(
                                ui,
                                "Fliehkraft-Unwucht [N]",
                                b.centrifugal_unbalance_force_n,
                                a.centrifugal_unbalance_force_n,
                                2,
                                DeltaGoal::LowerIsBetter,
                            );
                            delta_row_f64(
                                ui,
                                "3D-Rundlauf TIR [um]",
                                b.max_radial_runout_um,
                                a.max_radial_runout_um,
                                2,
                                DeltaGoal::LowerIsBetter,
                            );
                            delta_row_f64(
                                ui,
                                "KSS-Durchfluss [l/min]",
                                b.kss_flow_l_min,
                                a.kss_flow_l_min,
                                2,
                                DeltaGoal::HigherIsBetter,
                            );
                            delta_row_f64(
                                ui,
                                "Windage [W]",
                                b.windage_loss_w,
                                a.windage_loss_w,
                                1,
                                DeltaGoal::LowerIsBetter,
                            );

                            // PMI count
                            ui.strong("PMI-Eintraege");
                            ui.label(format!("{}", b.pmi_gdt_count));
                            ui.label(RichText::new(format!("{}", a.pmi_gdt_count)).strong());
                            let d_pmi = a.pmi_gdt_count as isize - b.pmi_gdt_count as isize;
                            ui.colored_label(
                                if d_pmi > 0 { CAD_GREEN } else { CAD_MUTED },
                                RichText::new(format!("{d_pmi:+}")).strong(),
                            );
                            ui.end_row();

                            // Watertight verification
                            ui.strong("Mesh Watertight");
                            ui.label(if b.mesh_watertight { "OK" } else { "FAIL" });
                            ui.colored_label(
                                if a.mesh_watertight {
                                    CAD_GREEN
                                } else {
                                    HAINBUCH_RED
                                },
                                RichText::new(if a.mesh_watertight { "OK" } else { "FAIL" })
                                    .strong(),
                            );
                            ui.label(format!("{} -> {} Fl.", b.face_count, a.face_count));
                            ui.end_row();
                        });

                    if !res.details_de.is_empty() {
                        ui.add_space(10.0);
                        ui.separator();
                        ui.add_space(4.0);
                        ui.strong(RichText::new("Details:").color(CAD_NAVY));
                        for line in &res.details_de {
                            ui.label(
                                RichText::new(format!("- {}", sanitize_ui_text(line))).small(),
                            );
                        }
                    }

                    ui.add_space(10.0);
                    if ui
                        .button(
                            RichText::new("Ergebnis im 3D-Modell ansehen ->")
                                .strong()
                                .color(CAD_BLUE),
                        )
                        .clicked()
                    {
                        action = OptimizeAction::BackTo3D;
                    }
                } else {
                    ui.label(
                        RichText::new(
                            "Waehle links eine der 4 Optimierungs-Aktionen. Jede Aenderung wird zuerst auf einem Klon mit 0 Rebuild-Fehlern verifiziert, mit Undo-Punkt ins 3D-Modell uebernommen und hier im Vorher/Nachher-Vergleich dokumentiert.",
                        )
                        .color(CAD_MUTED),
                    );
                }

                ui.add_space(12.0);
                ui.separator();
                ui.add_space(6.0);
                ui.strong(
                    RichText::new(
                        "v17.4 Engineering Evidence Graph & Multi-Fidelity Spannmittel-Optimierung",
                    )
                    .color(CAD_NAVY),
                );
                ui.horizontal_wrapped(|ui| {
                    ui.label("Freigabe-Policy:");
                    egui::ComboBox::from_id_salt("opt_evidence_policy_cb")
                        .selected_text(state.policy_choice.label_de())
                        .show_ui(ui, |ui| {
                            for p in [
                                EvidencePolicyChoice::ConceptDesign,
                                EvidencePolicyChoice::IndustrialRelease,
                                EvidencePolicyChoice::SafetyCriticalProduction,
                                EvidencePolicyChoice::AccreditedProductionRelease,
                                EvidencePolicyChoice::AccreditedLabSignedRelease,
                                EvidencePolicyChoice::DigitalTwinRelease,
                            ] {
                                ui.selectable_value(&mut state.policy_choice, p, p.label_de());
                            }
                        });
                    ui.checkbox(&mut state.use_manufacturer_spec, "Hersteller-Datenblatt binden");
                });
                if state.use_manufacturer_spec {
                    ui.horizontal_wrapped(|ui| {
                        ui.label("Hersteller:");
                        ui.add(egui::TextEdit::singleline(&mut state.mfr_vendor).desired_width(110.0));
                        ui.label("Katalog-Nr:");
                        ui.add(
                            egui::TextEdit::singleline(&mut state.mfr_catalog_id)
                                .desired_width(110.0),
                        );
                        ui.label("Max. Spannkraft:");
                        ui.add(
                            egui::DragValue::new(&mut state.mfr_max_force_kn)
                                .range(10.0..=500.0)
                                .speed(5.0)
                                .suffix(" kN"),
                        );
                    });
                }
                ui.horizontal_wrapped(|ui| {
                    ui.label("Drehzahl [rpm]:");
                    ui.add(
                        egui::DragValue::new(&mut state.workholding_req.operating_rpm.0)
                            .range(0.0..=30_000.0)
                            .speed(100.0),
                    );
                    ui.label("Hersteller-Max [rpm]:");
                    ui.add(
                        egui::DragValue::new(&mut state.workholding_req.manufacturer_max_rpm.0)
                            .range(500.0..=40_000.0)
                            .speed(100.0),
                    );
                    ui.label("Min. Spannkraft [kN]:");
                    ui.add(
                        egui::DragValue::new(&mut state.workholding_req.min_clamping_force_kn)
                            .range(2.0..=200.0)
                            .speed(1.0),
                    );
                    ui.label("Max. Masse [kg]:");
                    ui.add(
                        egui::DragValue::new(&mut state.workholding_req.max_mass_kg)
                            .range(0.5..=40.0)
                            .speed(0.1),
                    );
                });
                ui.add_space(4.0);
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .add_enabled(
                            has_solid,
                            egui::Button::new("Evidence Graph pruefen (Inkrementell + SHA-256)"),
                        )
                        .clicked()
                    {
                        action = OptimizeAction::RefreshEvidenceGraph;
                    }
                    if ui
                        .button(
                            RichText::new("Multi-Fidelity Spannmittel optimieren")
                                .strong()
                                .color(CAD_BLUE),
                        )
                        .clicked()
                    {
                        action = OptimizeAction::RunWorkholdingMultiFidelity;
                    }
                    let has_winner = state
                        .workholding_report
                        .as_ref()
                        .and_then(|r| r.best_candidate_id.as_ref())
                        .is_some();
                    if ui
                        .add_enabled(
                            has_winner,
                            egui::Button::new("Sieger-Futter als 3D-Modell laden"),
                        )
                        .clicked()
                    {
                        action = OptimizeAction::LoadBestWorkholdingCandidate;
                    }
                });
                if let Some(ref eg) = state.evidence_graph {
                    ui.add_space(4.0);
                    let cert_ok = eg.verify_certificate_integrity();
                    let fem_node = eg.nodes.get(NODE_STRUCTURAL_FEM);
                    let any_stale = eg
                        .nodes
                        .values()
                        .any(|n| n.status == EvidenceStatus::Stale);
                    let fem_stale = fem_node.is_some_and(|n| n.status == EvidenceStatus::Stale);
                    if any_stale || !cert_ok {
                        Frame::NONE
                            .fill(Color32::from_rgb(254, 240, 240))
                            .stroke(Stroke::new(1.5_f32, HAINBUCH_RED))
                            .corner_radius(CornerRadius::same(5))
                            .inner_margin(Margin::symmetric(10, 6))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    HAINBUCH_RED,
                                    RichText::new("STALE / VERALTET — NICHT FREIGABEFAEHIG")
                                        .strong()
                                        .size(13.0),
                                );
                                let cause = if !cert_ok {
                                    "Graph-Zertifikat beschaedigt oder manipuliert."
                                } else if fem_stale {
                                    "NODE_STRUCTURAL_FEM ist veraltet (Modell, Werkstoff, Lastfall oder Netzkonfiguration geaendert) — Freigabe blockiert."
                                } else {
                                    "Mindestens ein Evidenzknoten ist veraltet — Freigabe blockiert."
                                };
                                ui.label(RichText::new(cause).small().color(CAD_NAVY));
                            });
                        ui.add_space(4.0);
                    }
                    let col = if eg.release_allowed && cert_ok && !any_stale {
                        CAD_GREEN
                    } else {
                        HAINBUCH_RED
                    };
                    let short_cert =
                        &eg.graph_certificate_sha256[..eg.graph_certificate_sha256.len().min(16)];
                    let short_model = &eg.model_hash.0[..eg.model_hash.0.len().min(12)];
                    let short_brep = &eg.fem_brep_solid_sha256
                        [..eg.fem_brep_solid_sha256.len().min(12)];
                    ui.colored_label(
                        col,
                        RichText::new(format!(
                            "Evidence Graph: {:?} | Freigabe={} | Knoten={} | Artefakte={} | Zertifikat={} ({short_cert}...)",
                            eg.overall_verdict,
                            if eg.release_allowed { "JA" } else { "BLOCKIERT" },
                            eg.nodes.len(),
                            eg.artifact_manifest.len(),
                            if cert_ok { "INTAKT" } else { "MANIPULIERT" },
                        ))
                        .strong(),
                    );
                    ui.label(
                        RichText::new(format!(
                            "Bindung: Modell {short_model} | B-Rep {short_brep} | B-Rep-Masse {:.4} kg",
                            ctrl.mass_grams / 1000.0
                        ))
                        .small()
                        .color(CAD_MUTED),
                    );
                    if let Some(tel) = eg.structural_fem_telemetry() {
                        let fem_col = if fem_stale { CAD_AMBER } else { CAD_NAVY };
                        ui.colored_label(
                            fem_col,
                            RichText::new(format!(
                                "Struktur-FEM ({:?} / {:?} / {:?}): {} | u_max={:.5} mm | s_vM={:.2} MPa | {} DOFs | Masse {:.4} kg | Meshing {:.1} ms | Solve {:.1} ms | Gesamt {:.1} ms",
                                tel.verdict,
                                tel.status,
                                tel.validation,
                                tel.mesher_used,
                                tel.max_displacement_mm,
                                tel.max_von_mises_mpa,
                                tel.num_dofs,
                                tel.brep_mass_kg,
                                tel.meshing_ms,
                                tel.solve_ms,
                                tel.elapsed_ms,
                            ))
                            .small(),
                        );
                        let short_bc = &tel.bc_provenance_sha256
                            [..tel.bc_provenance_sha256.len().min(12)];
                        let short_fcert = &tel.certificate_sha256
                            [..tel.certificate_sha256.len().min(12)];
                        ui.label(
                            RichText::new(format!(
                                "FEM-Hashes: BC/Netz {short_bc} | Zertifikat {short_fcert}"
                            ))
                            .small()
                            .color(CAD_MUTED),
                        );
                        if let Some(ref t10) = tel.tet10_jacobian_cert {
                            let t10_col = if t10.all_certified_positive() && !fem_stale {
                                CAD_GREEN
                            } else if t10.all_certified_positive() {
                                CAD_AMBER
                            } else {
                                HAINBUCH_RED
                            };
                            ui.colored_label(
                                t10_col,
                                RichText::new(format!(
                                    "Tet10 Bernstein-Zertifikat: {}/{} positiv | {} invertiert | {} unentschieden | min_bernstein_lb={:.4e}",
                                    t10.certified_positive_elements,
                                    t10.total_elements,
                                    t10.certified_inverted_elements,
                                    t10.inconclusive_elements,
                                    t10.min_bernstein_lb,
                                ))
                                .small(),
                            );
                        }
                        let revs = eg.structural_fem_ledger_statuses();
                        if !revs.is_empty() {
                            let active_n = revs.iter().filter(|r| r.is_active).count();
                            let stale_n = revs.len().saturating_sub(active_n);
                            ui.label(
                                RichText::new(format!(
                                    "FEM-Revisions-Ledger: {} gespeichert ({} aktiv, {} archiviert/veraltet)",
                                    revs.len(),
                                    active_n,
                                    stale_n
                                ))
                                .small()
                                .color(CAD_MUTED),
                            );
                        }
                        ui.colored_label(
                            CAD_AMBER,
                            RichText::new(
                                "Hinweis: ValidationLevel::NumericalSimulation (keine physische Pruefstand-Validierung; IndustrialRelease bleibt mit VALIDATION_LEVEL_TOO_LOW blockiert).",
                            )
                            .small(),
                        );
                    }
                    if let Some(ref note) = state.last_refresh_summary {
                        ui.label(RichText::new(note).small().color(CAD_MUTED));
                    }
                    if let Some(ref rd) = state.release_decision {
                        let pcol = if rd.release_allowed {
                            CAD_GREEN
                        } else {
                            CAD_AMBER
                        };
                        ui.colored_label(
                            pcol,
                            RichText::new(format!(
                                "Policy '{}': {} ({} Verstoess(e))",
                                rd.policy_report.policy_name,
                                if rd.release_allowed {
                                    "KONFORM"
                                } else {
                                    "BLOCKIERT"
                                },
                                rd.policy_report.violations.len()
                            ))
                            .small()
                            .strong(),
                        );
                        for v in rd.policy_report.violations.iter().take(4) {
                            ui.label(
                                RichText::new(format!(
                                    "  [{}] {}: {}",
                                    v.code,
                                    v.node_id,
                                    sanitize_ui_text(&v.message_de)
                                ))
                                .small()
                                .color(HAINBUCH_RED),
                            );
                        }
                    }
                    egui::CollapsingHeader::new(
                        RichText::new(format!("Evidenzknoten-Details ({})", eg.nodes.len())).small(),
                    )
                    .show(ui, |ui| {
                        for node in eg.nodes.values() {
                            let phys_n = node.physical_validation_history.len();
                            let phys_txt = if phys_n > 0 {
                                format!(" | {phys_n}x Physisch")
                            } else {
                                String::new()
                            };
                            ui.label(
                                RichText::new(format!(
                                    "- {} [{:?} / {:?} / {:?}{phys_txt}]: {}",
                                    node.id.0,
                                    node.verdict,
                                    node.status,
                                    node.validation,
                                    sanitize_ui_text(&node.summary_de)
                                ))
                                .small()
                                .color(CAD_MUTED),
                            );
                        }
                    });
                    for lim in eg.limiting_factors.iter().take(3) {
                        ui.label(
                            RichText::new(format!("- {}", sanitize_ui_text(lim)))
                                .small()
                                .color(CAD_AMBER),
                        );
                    }
                }
                if let Some(ref wr) = state.workholding_report {
                    ui.add_space(4.0);
                    ui.label(RichText::new(sanitize_ui_text(&wr.summary_de)).small());
                    if !wr.finalists.is_empty() {
                        egui::Grid::new("opt_workholding_finalists")
                            .striped(true)
                            .spacing([8.0, 3.0])
                            .show(ui, |ui| {
                                ui.strong("Kandidat");
                                ui.strong("Masse");
                                ui.strong("F_rad");
                                ui.strong("WC-Grip SF");
                                ui.strong("Pareto / Status");
                                ui.end_row();
                                for fin in wr.finalists.iter().take(4) {
                                    ui.label(&fin.params.candidate_id);
                                    ui.label(format!("{:.2} kg", fin.exact_mass_kg));
                                    ui.label(format!("{:.1} kN", fin.radial_clamping_force_kn));
                                    ui.label(format!("{:.2}", fin.worst_case_grip_sf));
                                    ui.colored_label(
                                        if fin.evidence_graph.release_allowed {
                                            CAD_GREEN
                                        } else {
                                            CAD_AMBER
                                        },
                                        format!(
                                            "{}{:?}",
                                            if fin.is_pareto_optimal { "Pareto | " } else { "" },
                                            fin.evidence_graph.overall_verdict
                                        ),
                                    );
                                    ui.end_row();
                                }
                            });
                    }
                }
            },
        );
    });

    action
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DeltaGoal {
    LowerIsBetter,
    HigherIsBetter,
    Neutral,
}

fn delta_color(delta: f64, goal: DeltaGoal) -> Color32 {
    if delta.abs() < 1.0e-6 {
        return CAD_MUTED;
    }
    match goal {
        DeltaGoal::LowerIsBetter => {
            if delta < 0.0 {
                CAD_GREEN
            } else {
                HAINBUCH_RED
            }
        }
        DeltaGoal::HigherIsBetter => {
            if delta > 0.0 {
                CAD_GREEN
            } else {
                HAINBUCH_RED
            }
        }
        DeltaGoal::Neutral => CAD_BLUE,
    }
}

fn delta_row_f64(
    ui: &mut egui::Ui,
    label: &str,
    before: f64,
    after: f64,
    decimals: usize,
    goal: DeltaGoal,
) {
    let delta = after - before;
    ui.strong(label);
    ui.label(format!("{before:.decimals$}"));
    ui.label(RichText::new(format!("{after:.decimals$}")).strong());
    ui.colored_label(
        delta_color(delta, goal),
        RichText::new(format!("{delta:+.decimals$}")).strong(),
    );
    ui.end_row();
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::optimizer::capture_engineering_snapshot;
    use hainbuch_core::PartDocument;

    #[test]
    fn optimize_lab_headless_smoke_with_snapshot_and_delta_table() {
        let ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let mut state = OptimizeLabState::default();
        let snap = capture_engineering_snapshot(
            &ctrl.doc,
            state.balance_cfg.rpm,
            state.balance_cfg.axis,
            state.balance_cfg.target_grade,
        )
        .expect("capture engineering snapshot");
        let mut improved = snap.clone();
        improved.balancing_g_mm_s = (snap.balancing_g_mm_s * 0.1).min(0.5);
        improved.eccentricity_um = snap.eccentricity_um * 0.1;
        improved.kss_flow_l_min = snap.kss_flow_l_min + 5.0;

        state.current_snapshot = Some(snap.clone());
        state.snapshot_mesh_rev = ctrl.mesh_revision;
        state.last_result = Some(OptimizationActionResult {
            action_name: "Smoke-Test Optimierung".to_string(),
            applied: true,
            feature_id_added: Some(99),
            summary_de: "Test-Verbesserung erfolgreich verifiziert.".to_string(),
            details_de: vec!["0 OCCT Rebuild-Fehler.".to_string()],
            before: snap,
            after: improved,
        });

        let ctx = egui::Context::default();
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let act = ui_optimize_lab(&mut state, ui, &ctrl, None);
                assert_eq!(act, OptimizeAction::None);
            });
        });
    }

    #[test]
    fn optimize_sync_handles_22mm_part_without_clamp_panic_and_sanitizes_ui_text() {
        let mut doc = PartDocument::empty("SmallShaft_22mm");
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_circle(0.0, 0.0, 11.0, false); // Ø22 mm -> 20.0 < D < 24.0
        let sk_id = doc.push_feature(
            "Skizze",
            hainbuch_core::FeatureKind::Sketch {
                plane: hainbuch_core::PlaneRef::new(hainbuch_core::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Welle",
            hainbuch_core::FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        let ctrl = DocumentController::new(doc);
        let mut state = OptimizeLabState::default();
        state.sync_from_controller(&ctrl);
        assert!(state.kss_bcd_mm.is_finite() && state.kss_bcd_mm >= 12.0);

        let clean = sanitize_ui_text("G 12.0 → 0.4 — ΔTIR ≤ 5 µm, Re ≥ 4000");
        assert!(
            clean.chars().all(|c| (c as u32) <= 0x00FF),
            "Sanitized UI text must contain only Latin-1/ASCII: {clean}"
        );
        assert!(clean.contains("->") && clean.contains("<=") && clean.contains(">="));
    }
}
