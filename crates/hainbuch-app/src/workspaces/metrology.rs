//! Separated Engineering Studio Lab: Messlabor & Wuchten (`CenterMode::Metrology`).
//!
//! Calm, single-focus sub-tabs (only ONE tool visible at a time):
//! 1. Wuchtguete & Traegheit (OCCT 3x3 Inertia Tensor + ISO 1940-1 Dynamic Balancing)
//! 2. 3D-Rundlauf (TIR) & GD&T (Real 3D B-Rep ISO 1101 Metrology + PMI PASS/FAIL Audit)
//! 3. Mesh-Audit (`MeshQualityReport` + Live `MeshQualityPreset` + Wireframe Toggle)
//! 4. ISO 2768 & Toleranzkette (ISO 2768-1/2 Tables + 1D Worst-Case / RSS 3-Sigma / Cpk)

use crate::document::{DocumentController, MeshQualityPreset};
use crate::ui::dialogs::{mesh_quality_grade_badge, ALL_ISO1940_GRADES};
use crate::ui::i18n::active_unit_system;
use crate::ui::manager_tabs::default_tolerance_chain_links;
use crate::ui::theme::{active_theme_tokens, ThemeMode};
use crate::ui::CenterMode;
use crate::workspaces::{
    draw_studio_header, draw_subtab_pill, sanitize_ui_text, studio_card, StudioNavAction,
};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::fem::{evaluate_combined_modal_campbell_verdict, ModalAnalysisResult};
use hainbuch_core::metrology::{
    compute_balancing_report, compute_tolerance_stackup, inspect_brep_metrology_adaptive_with_tnp,
    inspect_cmm_point_cloud_on_brep_with_budget, inspect_cmm_point_cloud_with_options,
    iso2768_angular_limit_deg, iso2768_chamfer_radius_limit_mm, iso2768_flatness_straightness_mm,
    iso2768_linear_limit_mm, iso2768_perpendicularity_mm, iso2768_runout_mm, iso2768_symmetry_mm,
    parse_cmm_xyz_csv, run_3d_tolerance_monte_carlo, BalancingAxis, BrepMetrologyReport,
    CmmAlignmentMode, CmmConformanceScope, CmmInspectionReport, CmmUncertaintyConfig,
    GdtBindingMethod, Iso14253Zone, Iso1940Grade, Iso2768GeomClass, Iso2768LinearClass,
    MetrologyStatus, MonteCarlo3DConfig, MonteCarlo3DReport, RegistrationStatus,
    ToleranceChainLink,
};
use hainbuch_core::rotordynamics::{
    compute_campbell_diagram, validate_campbell_rpm_inputs, CampbellConfig,
    CampbellPhysicalValidityVerdict, CampbellReport, CampbellStatus, WhirlDirection,
    CAMPBELL_MAX_PHYSICAL_OPERATING_RPM, CAMPBELL_MAX_PHYSICAL_SEARCH_RPM,
};
use hainbuch_core::verify::{DfmVerdictSummary, OverallEngineeringVerdict, PmiVerificationScope};
use hainbuch_core::wall_thickness::{
    analyze_wall_thickness, analyze_wall_thickness_with_brep, WallThicknessReport,
    WallThicknessStatus,
};
use hainbuch_core::FeatureKind;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MetrologySubTab {
    #[default]
    BalancingAndInertia,
    RunoutAndGdt,
    MeshAudit,
    Iso2768AndStackup,
    RotordynamicsAndCmm,
}

#[derive(Debug, Clone)]
pub struct MetrologyLabState {
    pub active_tab: MetrologySubTab,
    // 1. Balancing & Inertia
    pub balancing_axis: BalancingAxis,
    pub balancing_rpm: f64,
    pub balancing_grade: Iso1940Grade,
    pub use_custom_corr_radius: bool,
    pub custom_corr_radius_mm: f64,
    // 2. 3D B-Rep TIR & GD&T
    pub brep_report: Option<BrepMetrologyReport>,
    pub brep_mesh_rev: u64,
    // 3. 3D Wall-Thickness & Shared DFM Blocking Audit
    pub min_wall_mm: f64,
    pub wall_report: Option<WallThicknessReport>,
    pub dfm_verdict: Option<DfmVerdictSummary>,
    // 4. ISO 2768 & 1D Tolerance Stackup
    pub iso2768_nominal_mm: f64,
    pub iso2768_linear_class: Iso2768LinearClass,
    pub iso2768_geom_class: Iso2768GeomClass,
    pub stackup_links: Vec<ToleranceChainLink>,
    pub stackup_use_target_min: bool,
    pub stackup_target_min_mm: f64,
    pub stackup_use_target_max: bool,
    pub stackup_target_max_mm: f64,
    // 5. Rotordynamics (Campbell), 3D Monte-Carlo & CMM Soll-Ist
    pub campbell_cfg: CampbellConfig,
    pub campbell_report: Option<CampbellReport>,
    pub campbell_validation_error: Option<String>,
    pub mc3d_cfg: MonteCarlo3DConfig,
    pub mc3d_report: Option<MonteCarlo3DReport>,
    pub cmm_csv_input: String,
    pub cmm_profile_tol_mm: f64,
    pub cmm_align_best_fit: bool,
    pub cmm_uncertainty_cfg: CmmUncertaintyConfig,
    pub cmm_report: Option<CmmInspectionReport>,
    pub cmm_error: Option<String>,
}

impl Default for MetrologyLabState {
    fn default() -> Self {
        Self {
            active_tab: MetrologySubTab::BalancingAndInertia,
            balancing_axis: BalancingAxis::Y,
            balancing_rpm: 6000.0,
            balancing_grade: Iso1940Grade::G2_5,
            use_custom_corr_radius: false,
            custom_corr_radius_mm: 55.0,
            brep_report: None,
            brep_mesh_rev: 0,
            min_wall_mm: 2.0,
            wall_report: None,
            dfm_verdict: None,
            iso2768_nominal_mm: 65.0,
            iso2768_linear_class: Iso2768LinearClass::Medium,
            iso2768_geom_class: Iso2768GeomClass::K,
            stackup_links: default_tolerance_chain_links(),
            stackup_use_target_min: true,
            stackup_target_min_mm: 1.90,
            stackup_use_target_max: true,
            stackup_target_max_mm: 2.10,
            campbell_cfg: CampbellConfig::default(),
            campbell_report: None,
            campbell_validation_error: None,
            mc3d_cfg: MonteCarlo3DConfig::default(),
            mc3d_report: None,
            cmm_csv_input: "X_mm,Y_mm,Z_mm\n0.0,20.0,30.0\n30.0,20.0,0.0\n-30.0,20.0,0.0\n".into(),
            cmm_profile_tol_mm: 0.05,
            cmm_align_best_fit: true,
            cmm_uncertainty_cfg: CmmUncertaintyConfig {
                probe_uncertainty_um: 2.0,
                thermal_delta_k_uncertainty: 0.5,
                thermal_expansion_per_k: 11.5e-6,
                characteristic_length_mm: 0.0,
                registration_uncertainty_floor_um: 0.5,
            },
            cmm_report: None,
            cmm_error: None,
        }
    }
}

impl MetrologyLabState {
    pub fn clear_results(&mut self) {
        self.brep_report = None;
        self.brep_mesh_rev = 0;
        self.wall_report = None;
        self.dfm_verdict = None;
        self.campbell_report = None;
        self.campbell_validation_error = None;
        self.mc3d_report = None;
        self.cmm_report = None;
        self.cmm_error = None;
    }
}

/// Evaluates the shared authoritative [`DfmVerdictSummary`] for the active part and 3D
/// wall-thickness audit, strictly decoupling blocking engineering failures (`t_min < min_wall_mm`)
/// from the purely advisory manufacturability score/grade (`score_is_advisory_only == true`).
pub fn evaluate_desktop_dfm_verdict(
    ctrl: &DocumentController,
    min_wall_mm: f64,
    wall_report: &WallThicknessReport,
) -> DfmVerdictSummary {
    let min_fillet_mm = 1.0_f64;
    let mp = ctrl.mass_props;
    let dx = (mp.bbox_max[0] - mp.bbox_min[0]).abs();
    let dy = (mp.bbox_max[1] - mp.bbox_min[1]).abs();
    let dz = (mp.bbox_max[2] - mp.bbox_min[2]).abs();
    let min_bbox_dim = dx.min(dy).min(dz);

    let mut score: i32 = 100;
    let mut extra_blocking: Vec<String> = Vec::new();
    let mut advisory_warnings: usize = 0;

    if min_bbox_dim > 0.0 && min_bbox_dim < min_wall_mm {
        score -= 15;
        extra_blocking.push(format!(
            "THIN_OVERALL_SECTION: Minimum part bounding dimension ({min_bbox_dim:.2} mm) < {min_wall_mm:.2} mm"
        ));
    }

    let mut has_edge_relief = false;
    for f in &ctrl.doc.features {
        if f.suppressed {
            continue;
        }
        match &f.kind {
            FeatureKind::Shell { thickness_mm, .. } if *thickness_mm < min_wall_mm => {
                score -= 15;
                extra_blocking.push(format!(
                    "THIN_SHELL_WALL: Shell '{}' (#{}) thickness {:.2} mm < {:.2} mm",
                    f.name, f.id, thickness_mm, min_wall_mm
                ));
            }
            FeatureKind::Rib { thickness_mm, .. } if *thickness_mm < min_wall_mm => {
                score -= 10;
                advisory_warnings += 1;
            }
            FeatureKind::Fillet { radius_mm, .. } => {
                has_edge_relief = true;
                if *radius_mm < min_fillet_mm {
                    score -= 10;
                    advisory_warnings += 1;
                }
            }
            FeatureKind::Chamfer { .. } | FeatureKind::AsymmetricChamfer { .. } => {
                has_edge_relief = true;
            }
            _ => {}
        }
    }

    if !has_edge_relief && !ctrl.mesh.edges.is_empty() {
        score -= 4;
        advisory_warnings += 1;
    }
    if wall_report.status == WallThicknessStatus::Fail {
        score -= 15;
    }

    DfmVerdictSummary::evaluate_with_wall_thickness(
        score,
        Some(wall_report),
        extra_blocking,
        Vec::new(),
        advisory_warnings,
    )
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MetrologyAction {
    None,
    BackTo3D,
    SwitchMode(CenterMode),
    OpenOptimizeForBalance {
        axis: BalancingAxis,
        rpm: f64,
        grade: Iso1940Grade,
    },
    HighlightFace(u32),
    SetMeshQuality(MeshQualityPreset),
    ToggleMeshWireframe,
    ConfirmLinkedSourceRefresh,
}

#[allow(clippy::too_many_arguments)]
pub fn ui_metrology_lab(
    state: &mut MetrologyLabState,
    ui: &mut egui::Ui,
    ctrl: &DocumentController,
    datum_a_face_hint: Option<u32>,
    modal_out: Option<&ModalAnalysisResult>,
    drawing_only_gdt_count: usize,
    pmi_verification_scope: PmiVerificationScope,
    show_mesh_wireframe: bool,
    status_toast: &mut String,
) -> MetrologyAction {
    let mut action = MetrologyAction::None;

    let nav = draw_studio_header(
        ui,
        "Messlabor & Dynamisches Wuchten",
        "ISO 1940-1 Auswuchtung, OCCT Traegheitstensor, 3D-B-Rep Rundlauf (TIR), Mesh-Audit & ISO 2768 / Toleranzkette",
        Some(("Im Optimierer verbessern ->", CenterMode::Optimize)),
    );
    match nav {
        StudioNavAction::None => {}
        StudioNavAction::BackTo3D => return MetrologyAction::BackTo3D,
        StudioNavAction::SwitchMode(m) => return MetrologyAction::SwitchMode(m),
    }

    ui.add_space(8.0);

    // Calm horizontal segmented sub-tabs (ONLY 1 focused tool visible at a time)
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            MetrologySubTab::BalancingAndInertia,
            "1. Wuchtguete & Traegheit",
        );
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            MetrologySubTab::RunoutAndGdt,
            "2. 3D-Rundlauf (TIR) & GD&T",
        );
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            MetrologySubTab::MeshAudit,
            "3. Mesh-Audit",
        );
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            MetrologySubTab::Iso2768AndStackup,
            "4. ISO 2768 & Toleranzkette",
        );
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            MetrologySubTab::RotordynamicsAndCmm,
            "5. Campbell / 3D-MC / CMM",
        );
    });

    ui.add_space(10.0);

    match state.active_tab {
        MetrologySubTab::BalancingAndInertia => {
            draw_balancing_and_inertia_tab(state, ui, ctrl, &mut action);
        }
        MetrologySubTab::RunoutAndGdt => {
            draw_runout_and_gdt_tab(
                state,
                ui,
                ctrl,
                datum_a_face_hint,
                drawing_only_gdt_count,
                pmi_verification_scope,
                status_toast,
                &mut action,
            );
        }
        MetrologySubTab::MeshAudit => {
            draw_mesh_audit_tab(
                state,
                ui,
                ctrl,
                show_mesh_wireframe,
                status_toast,
                &mut action,
            );
        }
        MetrologySubTab::Iso2768AndStackup => {
            draw_iso2768_and_stackup_tab(state, ui);
        }
        MetrologySubTab::RotordynamicsAndCmm => {
            draw_rotordynamics_and_cmm_tab(state, ui, ctrl, modal_out, status_toast, &mut action);
        }
    }

    action
}

fn draw_linked_source_drift_banner(
    ui: &mut egui::Ui,
    ctrl: &DocumentController,
    action: &mut MetrologyAction,
) {
    let Some(drift) = ctrl.linked_source_drift_info() else {
        return;
    };
    let old_sha = drift
        .recorded_source_sha256
        .as_deref()
        .map(|s| &s[..s.len().min(12)])
        .unwrap_or("ungebunden");
    let live_sha = drift
        .live_source_sha256
        .as_deref()
        .map(|s| &s[..s.len().min(12)])
        .unwrap_or("nicht lesbar");
    let tk = active_theme_tokens();
    Frame::NONE
        .fill(tk.error_bg)
        .stroke(Stroke::new(1.5_f32, tk.accent_primary))
        .corner_radius(CornerRadius::same(5))
        .inner_margin(Margin::symmetric(10, 6))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.colored_label(
                tk.accent_primary,
                RichText::new("DRIFT: Verknuepfte CAD-Quelle geaendert — NOT_VERIFIED (Masse/Wuchten/Campbell gesperrt)")
                    .strong(),
            );
            ui.label(
                RichText::new(format!("Ursache: {}", sanitize_ui_text(&drift.reason)))
                    .small()
                    .color(tk.text_primary),
            );
            let live_mat = drift
                .detected_live_material
                .map(|m| m.name())
                .unwrap_or("UNBEKANNT");
            ui.label(
                RichText::new(format!(
                    "SHA-256: alt {old_sha} -> live {live_sha} | Erkanntes Live-Material: {live_mat}"
                ))
                .small()
                .color(tk.text_muted),
            );
            if ui
                .add(
                    egui::Button::new(
                        RichText::new("Verknüpfte Quelle bestätigen / aktualisieren")
                            .strong()
                            .color(Color32::WHITE),
                    )
                    .fill(tk.selection_fill),
                )
                .clicked()
            {
                *action = MetrologyAction::ConfirmLinkedSourceRefresh;
            }
        });
    ui.add_space(6.0);
}

fn draw_balancing_and_inertia_tab(
    state: &mut MetrologyLabState,
    ui: &mut egui::Ui,
    ctrl: &DocumentController,
    action: &mut MetrologyAction,
) {
    let mp = ctrl.mass_props;
    let mat_verified = ctrl.doc.has_verified_material() && !ctrl.is_linked_source_drifted();
    let unit = active_unit_system();
    let tk = active_theme_tokens();

    draw_linked_source_drift_banner(ui, ctrl, action);

    ui.columns(2, |cols| {
        // Left Column: Compact Balancing Inputs + OCCT 3x3 Inertia Tensor
        studio_card(
            &mut cols[0],
            "ISO 1940-1 Auswucht-Vorgabe (Drehachse & Drehzahl)",
            |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.strong("Drehachse:");
                    for ax in [BalancingAxis::X, BalancingAxis::Y, BalancingAxis::Z] {
                        ui.selectable_value(&mut state.balancing_axis, ax, ax.label());
                    }
                });
                ui.add_space(4.0);
                egui::Grid::new("metro_bal_inputs_grid")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        ui.label("Spindeldrehzahl:");
                        ui.add(
                            egui::DragValue::new(&mut state.balancing_rpm)
                                .speed(50.0)
                                .range(100.0..=30_000.0)
                                .suffix(" 1/min"),
                        );
                        ui.end_row();

                        ui.label("Ziel-Wuchtguete:");
                        egui::ComboBox::from_id_salt("metro_bal_grade_cb")
                            .selected_text(format!(
                                "{} (<= {:.1} mm/s)",
                                state.balancing_grade.label(),
                                state.balancing_grade.max_mm_s()
                            ))
                            .width(165.0)
                            .show_ui(ui, |ui| {
                                for g in ALL_ISO1940_GRADES {
                                    ui.selectable_value(
                                        &mut state.balancing_grade,
                                        g,
                                        format!("{} (<= {:.1} mm/s)", g.label(), g.max_mm_s()),
                                    );
                                }
                            });
                        ui.end_row();

                        ui.checkbox(&mut state.use_custom_corr_radius, "Korrekturradius:");
                        ui.add_enabled(
                            state.use_custom_corr_radius,
                            egui::DragValue::new(&mut state.custom_corr_radius_mm)
                                .speed(0.5)
                                .range(2.0..=500.0)
                                .suffix(" mm"),
                        );
                        ui.end_row();
                    });

                ui.add_space(8.0);
                let opt_btn = egui::Button::new(
                    RichText::new("Im Optimierer automatisch auswuchten ->")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(tk.selection_fill)
                .corner_radius(CornerRadius::same(4));
                if ui
                    .add_enabled(ctrl.solid.is_some() && mat_verified, opt_btn)
                    .on_hover_text(
                        "Wechselt zum Bauteil-Optimierer mit den eingestellten Drehzahl- und Wuchtguete-Daten",
                    )
                    .on_disabled_hover_text(
                        "Gesperrt: Werkstoff ist UNBEKANNT / nicht zugeordnet — bitte zuerst Werkstoff manuell zuweisen.",
                    )
                    .clicked()
                {
                    *action = MetrologyAction::OpenOptimizeForBalance {
                        axis: state.balancing_axis,
                        rpm: state.balancing_rpm,
                        grade: state.balancing_grade,
                    };
                }
            },
        );

        cols[0].add_space(10.0);

        studio_card(
            &mut cols[0],
            "OCCT 3x3 Traegheitstensor & Masseneigenschaften",
            |ui| {
                if !mat_verified {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.2_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(
                                    "Material: UNBEKANNT / nicht zugeordnet — Masse nicht verifiziert",
                                )
                                .strong()
                                .small(),
                            );
                            ui.label(
                                RichText::new(format!(
                                    "Volumen: {} | Schwerpunkt: ({}, {}, {}) | Traegheitstensor gesperrt bis Werkstoff zugewiesen wird.",
                                    unit.format_volume_mm3(mp.volume_mm3),
                                    unit.format_length(mp.center_of_mass[0]),
                                    unit.format_length(mp.center_of_mass[1]),
                                    unit.format_length(mp.center_of_mass[2]),
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                        });
                } else {
                    let density = ctrl.doc.material.density_g_cm3();
                    ui.label(
                        RichText::new(format!(
                            "Werkstoff: {} (rho = {:.2} g/cm^3)",
                            ctrl.doc.material_display_name(),
                            density
                        ))
                        .small()
                        .color(tk.text_muted),
                    );
                    ui.add_space(4.0);
                    if let Some(ref tensor) = ctrl.inertia_tensor {
                        if tensor.valid {
                            let mi = tensor.mass_inertia_kg_mm2(density);
                            let rg = tensor.radii_of_gyration_mm(mp.volume_mm3);
                            egui::Grid::new("metro_inertia_tensor_grid")
                                .striped(true)
                                .spacing([12.0, 4.0])
                                .show(ui, |ui| {
                                    ui.strong("Masse / Volumen:");
                                    ui.label(format!(
                                        "{} | {}",
                                        unit.format_mass_grams(ctrl.mass_grams),
                                        unit.format_volume_mm3(mp.volume_mm3)
                                    ));
                                    ui.end_row();

                                    ui.strong("Schwerpunkt (CoG):");
                                    ui.label(format!(
                                        "({}, {}, {})",
                                        unit.format_length(mp.center_of_mass[0]),
                                        unit.format_length(mp.center_of_mass[1]),
                                        unit.format_length(mp.center_of_mass[2])
                                    ));
                                    ui.end_row();

                                    ui.strong("Ixx / Iyy / Izz:");
                                    ui.label(format!(
                                        "{:.2} / {:.2} / {:.2} kg*mm^2",
                                        mi.ixx, mi.iyy, mi.izz
                                    ));
                                    ui.end_row();

                                    ui.strong("Ixy / Ixz / Iyz:");
                                    ui.label(format!(
                                        "{:.2} / {:.2} / {:.2} kg*mm^2",
                                        mi.ixy, mi.ixz, mi.iyz
                                    ));
                                    ui.end_row();

                                    ui.strong("Hauptmomente (I1, I2, I3):");
                                    ui.label(format!(
                                        "{:.2} / {:.2} / {:.2} kg*mm^2",
                                        mi.i1, mi.i2, mi.i3
                                    ));
                                    ui.end_row();

                                    ui.strong("Traegheitsradien (r1, r2, r3):");
                                    ui.label(format!(
                                        "{:.2} / {:.2} / {:.2} mm",
                                        rg[0], rg[1], rg[2]
                                    ));
                                    ui.end_row();
                                });
                        } else {
                            ui.label(
                                RichText::new(
                                    "Traegheitstensor nicht verfuegbar (leerer oder ungueltiger Koerper).",
                                )
                                .color(tk.text_muted),
                            );
                        }
                    } else {
                        ui.label(
                            RichText::new("Kein aktiver 3D-Volumenkoerper vorhanden.")
                                .color(tk.text_muted),
                        );
                    }
                }
            },
        );

        // Right Column: Spacious Live ISO 1940-1 Balancing Scorecard
        studio_card(&mut cols[1], "ISO 1940-1 Wuchtguete-Scorecard (Live)", |ui| {
            if !mat_verified {
                Frame::NONE
                    .fill(tk.error_bg)
                    .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(10, 8))
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(
                                "NOT_VERIFIED — ISO 1940-1 Wuchtguete gesperrt (Material: UNBEKANNT / nicht zugeordnet)",
                            )
                            .strong()
                            .size(13.0),
                        );
                        ui.label(
                            RichText::new(
                                "Ohne verifizierten Werkstoff (Dichte) darf keine Unwucht oder Wuchtguete als OK ausgewiesen werden. Bitte Werkstoff manuell zuweisen.",
                            )
                            .small()
                            .color(tk.text_primary),
                        );
                    });
            } else if let Some(ref tensor) = ctrl.inertia_tensor {
                let density = ctrl.doc.material.density_g_cm3();
                let corr_r = state
                    .use_custom_corr_radius
                    .then_some(state.custom_corr_radius_mm);
                let rep = compute_balancing_report(
                    &mp,
                    tensor,
                    density,
                    state.balancing_axis,
                    [0.0, 0.0, 0.0],
                    state.balancing_rpm,
                    state.balancing_grade,
                    corr_r,
                );

                let (bg_col, border_col, status_txt, status_col) = match rep.status {
                    MetrologyStatus::Pass => (
                        tk.success_bg,
                        tk.accent_success,
                        format!(
                            "OK - Zielguete {} eingehalten ({})",
                            rep.target_grade.label(),
                            sanitize_ui_text(&rep.achieved_grade)
                        ),
                        tk.accent_success,
                    ),
                    MetrologyStatus::NotVerified => (
                        tk.warning_bg,
                        tk.accent_warning,
                        format!(
                            "NOT_VERIFIED - {}",
                            sanitize_ui_text(&rep.achieved_grade)
                        ),
                        tk.accent_warning,
                    ),
                    MetrologyStatus::Fail => (
                        tk.error_bg,
                        tk.accent_primary,
                        format!(
                            "FAIL - Unwucht zu hoch: {} (Ziel: {} <= {:.1} mm/s)",
                            sanitize_ui_text(&rep.achieved_grade),
                            rep.target_grade.label(),
                            rep.target_grade.max_mm_s()
                        ),
                        tk.accent_primary,
                    ),
                };

                Frame::NONE
                    .fill(bg_col)
                    .stroke(Stroke::new(1.2_f32, border_col))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(10, 8))
                    .show(ui, |ui| {
                        ui.set_width(ui.available_width());
                        ui.label(RichText::new(status_txt).strong().size(13.5).color(status_col));
                        ui.label(
                            RichText::new(format!(
                                "G_stat = {:.3} mm/s | G_dyn(2-Ebene) = {:.3} mm/s bei {:.0} 1/min (Achse {})",
                                rep.g_value_mm_s,
                                rep.dynamic_g_value_mm_s,
                                rep.rpm,
                                rep.axis.label()
                            ))
                            .small()
                            .color(tk.text_primary),
                        );
                    });

                ui.add_space(10.0);

                egui::Grid::new("metro_balancing_scorecard_grid")
                    .striped(true)
                    .spacing([14.0, 6.0])
                    .show(ui, |ui| {
                        ui.strong("Exzentrizitaet e:");
                        ui.label(format!(
                            "{:.2} +/- {:.2} um  (zulaessig: {:.2} um)",
                            rep.eccentricity_um,
                            rep.numerical_uncertainty_um,
                            rep.permissible_eccentricity_um
                        ));
                        ui.end_row();

                        ui.strong("Statische Unwucht U = m*e:");
                        ui.label(format!(
                            "{:.2} g*mm  (zulaessig: {:.2} g*mm)",
                            rep.static_unbalance_g_mm, rep.permissible_unbalance_g_mm
                        ));
                        ui.end_row();

                        ui.strong("Momentenunwucht C (2-Ebene):");
                        ui.label(format!(
                            "{:.1} g*mm^2 (Ebenenabstand L = {:.1} mm)",
                            rep.couple_unbalance_g_mm2, rep.correction_plane_separation_mm
                        ));
                        ui.end_row();

                        ui.strong("Fliehkraft-Unwucht Fu:");
                        let fu_col = if rep.centrifugal_unbalance_force_n > 50.0 {
                            tk.accent_primary
                        } else if rep.centrifugal_unbalance_force_n > 10.0 {
                            tk.accent_warning
                        } else {
                            tk.accent_success
                        };
                        ui.colored_label(
                            fu_col,
                            RichText::new(format!("{:.2} N", rep.centrifugal_unbalance_force_n))
                                .strong(),
                        );
                        ui.end_row();

                        ui.strong("Polares Traegheitsmoment J:");
                        ui.label(format!("{:.2} kg*mm^2", rep.polar_inertia_kg_mm2));
                        ui.end_row();

                        ui.strong("Dynamischer Kippwinkel:");
                        ui.label(format!("{:.3} deg", rep.dynamic_principal_axis_tilt_deg));
                        ui.end_row();

                        ui.strong("Korrekturmasse (1-Ebene):");
                        ui.label(
                            RichText::new(format!(
                                "{:.3} g bei R = {:.1} mm (Gegenseite {:.1} deg)",
                                rep.correction_mass_g,
                                rep.correction_radius_mm,
                                rep.correction_angle_deg
                            ))
                            .strong()
                            .color(tk.accent_info),
                        );
                        ui.end_row();

                        ui.strong("2-Ebenen-Ausgleich (P1 / P2):");
                        ui.label(format!(
                            "P1: {:.3} g @ {:.1} deg | P2: {:.3} g @ {:.1} deg",
                            rep.plane1_correction_mass_g,
                            rep.plane1_correction_angle_deg,
                            rep.plane2_correction_mass_g,
                            rep.plane2_correction_angle_deg
                        ));
                        ui.end_row();
                    });

                ui.add_space(8.0);
                ui.label(
                    RichText::new(
                        "Tipp: Zum Auswuchten durch Materialabtrag (Bohrung) wird auf der schweren Seite (+180 deg) gebohrt. Der Bauteil-Optimierer kalibriert Durchmesser und Tiefe automatisch im Closed-Loop.",
                    )
                    .small()
                    .color(tk.text_muted),
                );
            } else {
                ui.label(
                    RichText::new(
                        "Bitte zuerst ein 3D-Bauteil laden oder konstruieren, um die Wuchtguete zu berechnen.",
                    )
                    .color(tk.text_muted),
                );
            }
        });
    });
}

#[allow(clippy::too_many_arguments)]
fn draw_runout_and_gdt_tab(
    state: &mut MetrologyLabState,
    ui: &mut egui::Ui,
    ctrl: &DocumentController,
    datum_a_face_hint: Option<u32>,
    drawing_only_gdt_count: usize,
    pmi_verification_scope: PmiVerificationScope,
    status_toast: &mut String,
    action: &mut MetrologyAction,
) {
    let tk = active_theme_tokens();
    ui.columns(2, |cols| {
        // Left Column: Trigger & Datum Summary
        studio_card(&mut cols[0], "3D-B-Rep Vermessung (ISO 1101)", |ui| {
            ui.label(
                RichText::new(
                    "Analysiert alle B-Rep Zylinder-, Kegel- und Planflaechen gegen die Haupt-Bezugsachse A und prueft alle angehefteten PMI GD&T-Toleranzen.",
                )
                .small()
                .color(tk.text_muted),
            );
            ui.add_space(8.0);
            let run_btn = egui::Button::new(
                RichText::new("3D-B-Rep vermessen")
                    .strong()
                    .color(Color32::WHITE),
            )
            .fill(tk.info_button_fill)
            .corner_radius(CornerRadius::same(4));
            if ui.add_enabled(ctrl.solid.is_some(), run_btn).clicked() {
                if let Some(ref solid) = ctrl.solid {
                    let has_model_datum_a = ctrl
                        .doc
                        .pmi_datums
                        .iter()
                        .any(|d| d.letter.trim().eq_ignore_ascii_case("A"));
                    let effective_datum_a_hint = if has_model_datum_a {
                        None
                    } else {
                        datum_a_face_hint
                    };
                    let rep = inspect_brep_metrology_adaptive_with_tnp(
                        solid,
                        &ctrl.mesh,
                        &ctrl.doc.pmi_datums,
                        &ctrl.doc.pmi_gdt,
                        effective_datum_a_hint,
                        Some(&ctrl.tnp_registry),
                    );
                    let overall_tag = match rep.overall_status {
                        MetrologyStatus::Pass => "PASS",
                        MetrologyStatus::Fail => "FAIL",
                        MetrologyStatus::NotVerified => "NOT_VERIFIED",
                    };
                    *status_toast = format!(
                        "3D-B-Rep vermessen: {} Flaechen, Max Radial-TIR {:.2} um | {} ({})",
                        rep.faces.len(),
                        rep.max_radial_runout_um,
                        sanitize_ui_text(&rep.soll_ist_summary()),
                        overall_tag
                    );
                    state.brep_report = Some(rep);
                    state.brep_mesh_rev = ctrl.mesh_revision;
                }
            }

            ui.add_space(10.0);
            if let Some(ref rep) = state.brep_report {
                if state.brep_mesh_rev != ctrl.mesh_revision {
                    ui.colored_label(
                        tk.accent_warning,
                        RichText::new("Hinweis: 3D-Modell wurde geaendert - bitte erneut vermessen.")
                            .small()
                            .strong(),
                    );
                    ui.add_space(4.0);
                }

                egui::Grid::new("metro_datum_info_grid")
                    .striped(true)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.strong("Bezugsachse A:");
                        match rep.datum_axis_face_id {
                            Some(fid) => {
                                if ui
                                    .link(format!("Flaeche #{fid} im 3D zeigen"))
                                    .clicked()
                                {
                                    *action = MetrologyAction::HighlightFace(fid);
                                }
                            }
                            None => {
                                ui.label("Auto-Hauptachse");
                            }
                        }
                        ui.end_row();

                        ui.strong("Achsenrichtung A:");
                        ui.label(format!(
                            "({:.3}, {:.3}, {:.3})",
                            rep.datum_axis_dir[0], rep.datum_axis_dir[1], rep.datum_axis_dir[2]
                        ));
                        ui.end_row();

                        ui.strong("Bezugsebene B:");
                        match rep.datum_plane_face_id {
                            Some(fid) => {
                                if ui
                                    .link(format!("Planflaeche #{fid} im 3D zeigen"))
                                    .clicked()
                                {
                                    *action = MetrologyAction::HighlightFace(fid);
                                }
                            }
                            None => {
                                ui.label("-");
                            }
                        }
                        ui.end_row();

                        ui.strong("Vermessene Flaechen:");
                        ui.label(format!(
                            "{} B-Rep Flaechen | {}",
                            rep.faces.len(),
                            sanitize_ui_text(&rep.soll_ist_summary())
                        ));
                        ui.end_row();
                    });

                if !rep.resolved_datums.is_empty() {
                    ui.add_space(6.0);
                    ui.strong("Aufgeloeste Bezuege (TNP / Signatur / FaceID):");
                    for d in &rep.resolved_datums {
                        let face_s = d
                            .resolved_face_id
                            .map(|fid| format!("F#{fid}"))
                            .unwrap_or_else(|| "UNAUFGELOEST".into());
                        let col = match d.status {
                            MetrologyStatus::Pass => tk.accent_success,
                            MetrologyStatus::Fail => tk.accent_primary,
                            MetrologyStatus::NotVerified => tk.accent_warning,
                        };
                        let st_lbl = match d.status {
                            MetrologyStatus::Pass => "OK",
                            MetrologyStatus::Fail => "FAIL",
                            MetrologyStatus::NotVerified => "NOT_VERIFIED",
                        };
                        let trace_txt = format!(
                            "Bezug {} -> {} [{:?}] ({st_lbl})",
                            d.letter, face_s, d.method
                        );
                        ui.colored_label(col, RichText::new(trace_txt).small())
                            .on_hover_text(sanitize_ui_text(&d.detail));
                    }
                }
            } else {
                ui.label(
                    RichText::new(
                        "Noch keine 3D-Vermessung durchgefuehrt. Klicke oben auf '3D-B-Rep vermessen'.",
                    )
                    .small()
                    .color(tk.text_muted),
                );
            }
        });

        // Right Column: Key Runout KPIs + PMI PASS/FAIL Table
        studio_card(&mut cols[1], "3D-Rundlauf (TIR) & PMI GD&T Audit", |ui| {
            if let Some(ref rep) = state.brep_report {
                egui::Grid::new("metro_tir_kpi_grid")
                    .striped(true)
                    .spacing([14.0, 5.0])
                    .show(ui, |ui| {
                        ui.strong("Max Radial-Rundlauf (TIR):");
                        ui.label(
                            RichText::new(format!("{:.2} um", rep.max_radial_runout_um))
                                .strong()
                                .color(tk.accent_info),
                        );
                        ui.end_row();

                        ui.strong("Max Planschlag (Axial):");
                        ui.label(
                            RichText::new(format!("{:.2} um", rep.max_axial_runout_um)).strong(),
                        );
                        ui.end_row();

                        ui.strong("Max Ebenheit:");
                        ui.label(RichText::new(format!("{:.2} um", rep.max_flatness_um)).strong());
                        ui.end_row();

                        ui.strong("Max Konzentrizitaet:");
                        ui.label(
                            RichText::new(format!("{:.2} um", rep.max_concentricity_um)).strong(),
                        );
                        ui.end_row();
                    });

                ui.add_space(10.0);
                ui.separator();
                ui.add_space(4.0);

                let (ov_txt, ov_col) = match rep.overall_status {
                    MetrologyStatus::Fail => ("PMI GESAMTBEWERTUNG: FAIL", tk.accent_primary),
                    MetrologyStatus::NotVerified => {
                        ("PMI GESAMTBEWERTUNG: NOT_VERIFIED", tk.accent_warning)
                    }
                    MetrologyStatus::Pass if drawing_only_gdt_count > 0 => {
                        match pmi_verification_scope {
                            PmiVerificationScope::ModelAndDrawingAnnotations => (
                                "PMI GESAMTBEWERTUNG: NOT_VERIFIED (DrawingOnly ungeprueft)",
                                tk.accent_warning,
                            ),
                            PmiVerificationScope::ModelPmiOnlyConcept => (
                                "PMI GESAMTBEWERTUNG (KONZEPT / NUR MODELL-PMI): drawing_release_allowed=false",
                                tk.accent_warning,
                            ),
                        }
                    }
                    MetrologyStatus::Pass => ("PMI GESAMTBEWERTUNG: PASS", tk.accent_success),
                };
                ui.colored_label(ov_col, RichText::new(ov_txt).strong());
                ui.label(
                    RichText::new(format!(
                        "Soll-Ist (Modell-PMI): {}",
                        sanitize_ui_text(&rep.soll_ist_summary())
                    ))
                    .small()
                    .strong()
                    .color(tk.text_primary),
                );
                if drawing_only_gdt_count > 0 {
                    let total_mfg = rep
                        .annotated_model_pmi_count
                        .saturating_add(drawing_only_gdt_count);
                    Frame::NONE
                        .fill(tk.warning_bg)
                        .stroke(Stroke::new(1.2_f32, tk.accent_warning))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new(format!(
                                    "Drawing-Only GD&T (ungeprueft): {} | Modell-PMI geprueft: {}/{} | Fertigungs-GD&T gesamt: {} | drawing_release_allowed=false (Scope: {:?})",
                                    drawing_only_gdt_count,
                                    rep.evaluated_gdt_count,
                                    rep.annotated_model_pmi_count,
                                    total_mfg,
                                    pmi_verification_scope
                                ))
                                .small()
                                .strong(),
                            );
                        });
                }
                ui.add_space(4.0);

                if rep.gdt_checks.is_empty() {
                    ui.colored_label(
                        tk.accent_warning,
                        RichText::new(
                            "0 GD&T-Pruefungen (NOT_VERIFIED) - keine PMI GD&T-Toleranzen im Modell hinterlegt.",
                        )
                        .small(),
                    );
                } else {
                    egui::ScrollArea::vertical()
                        .id_salt("metro_pmi_table_scroll")
                        .max_height(260.0)
                        .show(ui, |ui| {
                            egui::Grid::new("metro_pmi_gdt_grid")
                                .striped(true)
                                .spacing([10.0, 4.0])
                                .show(ui, |ui| {
                                    ui.strong("GD&T");
                                    ui.strong("Bezug");
                                    ui.strong("Bindung / Trace");
                                    ui.strong("Ist [mm]");
                                    ui.strong("Tol [mm]");
                                    ui.strong("Reserve");
                                    ui.strong("Status");
                                    ui.end_row();

                                    for chk in &rep.gdt_checks {
                                        let label = chk.symbol.ascii_code();
                                        let target_fid =
                                            chk.resolved_target_face_id.or(chk.face_id);
                                        let datum_fid = chk.resolved_datum_face_id;
                                        let trace_summary = if let Some(ref tr) = chk.binding_trace
                                        {
                                            let tgt = target_fid
                                                .map(|f| format!("F#{f}"))
                                                .unwrap_or_else(|| "?".into());
                                            if let Some(ref dl) = tr.datum_letter {
                                                let df = datum_fid
                                                    .map(|f| format!("F#{f}"))
                                                    .unwrap_or_else(|| "?".into());
                                                format!(
                                                    "Ziel:{tgt}({:?}) / {dl}:{df}({:?})",
                                                    tr.target_method, tr.datum_method
                                                )
                                            } else {
                                                format!("Ziel:{tgt}({:?})", tr.target_method)
                                            }
                                        } else {
                                            let tgt = target_fid
                                                .map(|f| format!("F#{f}"))
                                                .unwrap_or_else(|| "?".into());
                                            format!("Ziel:{tgt}({:?})", GdtBindingMethod::Unresolved)
                                        };
                                        let hover_detail = if let Some(ref tr) = chk.binding_trace {
                                            format!(
                                                "{}\nZiel-Trace: {}\nBezug-Trace: {}",
                                                sanitize_ui_text(&chk.detail_de),
                                                sanitize_ui_text(&tr.target_detail),
                                                sanitize_ui_text(&tr.datum_detail)
                                            )
                                        } else {
                                            sanitize_ui_text(&chk.detail_de)
                                        };
                                        let resp = if let Some(fid) = target_fid {
                                            ui.link(format!("{label} (#{fid})"))
                                                .on_hover_text(&hover_detail)
                                        } else {
                                            ui.label(label).on_hover_text(&hover_detail)
                                        };
                                        if resp.clicked() {
                                            if let Some(fid) = target_fid {
                                                *action = MetrologyAction::HighlightFace(fid);
                                            }
                                        }
                                        ui.label(if chk.datum.is_empty() {
                                            "-"
                                        } else {
                                            chk.datum.as_str()
                                        });
                                        ui.label(
                                            RichText::new(trace_summary)
                                                .small()
                                                .color(tk.text_muted),
                                        )
                                        .on_hover_text(&hover_detail);
                                        if chk.status == MetrologyStatus::NotVerified
                                            && chk.decision_zone == Iso14253Zone::Indeterminate
                                        {
                                            ui.label(format!(
                                                "{:.4} (U=+/-{:.1}um)",
                                                chk.measured_mm, chk.expanded_uncertainty_um
                                            ));
                                            ui.label(format!("{:.4}", chk.tolerance_mm));
                                            ui.colored_label(
                                                tk.accent_warning,
                                                format!("{:+.4}", chk.margin_mm),
                                            );
                                            ui.colored_label(
                                                tk.accent_warning,
                                                RichText::new("NOT_VERIFIED").strong(),
                                            )
                                            .on_hover_text(&hover_detail);
                                        } else if chk.status == MetrologyStatus::NotVerified {
                                            ui.label("N/V");
                                            ui.label(format!("{:.4}", chk.tolerance_mm));
                                            ui.colored_label(tk.accent_warning, "-");
                                            ui.colored_label(
                                                tk.accent_warning,
                                                RichText::new("NOT_VERIFIED").strong(),
                                            )
                                            .on_hover_text(&hover_detail);
                                        } else {
                                            ui.label(format!(
                                                "{:.4} (U=+/-{:.1}um)",
                                                chk.measured_mm, chk.expanded_uncertainty_um
                                            ));
                                            ui.label(format!("{:.4}", chk.tolerance_mm));
                                            ui.colored_label(
                                                if chk.margin_mm >= 0.0 {
                                                    tk.accent_success
                                                } else {
                                                    tk.accent_primary
                                                },
                                                format!("{:+.4}", chk.margin_mm),
                                            );
                                            if chk.status == MetrologyStatus::Pass {
                                                ui.colored_label(
                                                    tk.accent_success,
                                                    RichText::new("PASS").strong(),
                                                );
                                            } else {
                                                ui.colored_label(
                                                    tk.accent_primary,
                                                    RichText::new("FAIL").strong(),
                                                );
                                            }
                                        }
                                        ui.end_row();
                                    }
                                });
                        });
                }
            } else {
                ui.label(
                    RichText::new("Ergebnisse erscheinen nach Klick auf '3D-B-Rep vermessen'.")
                        .color(tk.text_muted),
                );
            }
        });
    });
}

fn draw_mesh_audit_tab(
    state: &mut MetrologyLabState,
    ui: &mut egui::Ui,
    ctrl: &DocumentController,
    show_mesh_wireframe: bool,
    status_toast: &mut String,
    action: &mut MetrologyAction,
) {
    let tk = active_theme_tokens();
    let inactive_btn_fill = if tk.mode == ThemeMode::Light {
        tk.surface_bg
    } else {
        ui.style().visuals.widgets.inactive.bg_fill
    };
    ui.columns(2, |cols| {
        // Left Column: Live MeshQualityPreset switcher + Wireframe toggle
        studio_card(&mut cols[0], "Tessellierung & 3D-Netzsteuerung", |ui| {
            ui.label(
                RichText::new(
                    "Steuert die OCCT Sehnenabweichung (Deflection) fuer 3D-Darstellung, STL-Export und Geometriepruefung.",
                )
                .small()
                .color(tk.text_muted),
            );
            ui.add_space(8.0);
            ui.strong("Qualitaetsstufe (MeshQualityPreset):");
            ui.add_space(4.0);
            for preset in MeshQualityPreset::ALL {
                let active = ctrl.mesh_quality_preset == preset;
                let btn = egui::Button::new(
                    RichText::new(preset.label_de()).strong().color(if active {
                        tk.accent_primary
                    } else {
                        tk.text_primary
                    }),
                )
                .fill(if active {
                    tk.active_bg
                } else {
                    inactive_btn_fill
                })
                .stroke(Stroke::new(
                    if active { 1.5_f32 } else { 1.0_f32 },
                    if active { tk.accent_primary } else { tk.border },
                ))
                .corner_radius(CornerRadius::same(4));
                if ui.add_sized([220.0, 26.0], btn).clicked() && !active {
                    *action = MetrologyAction::SetMeshQuality(preset);
                }
                ui.add_space(3.0);
            }

            ui.add_space(10.0);
            ui.separator();
            ui.add_space(6.0);
            let mut wf = show_mesh_wireframe;
            if ui
                .checkbox(&mut wf, "Dreiecks-Wireframe im 3D-Viewport einblenden")
                .changed()
            {
                *action = MetrologyAction::ToggleMeshWireframe;
            }
            ui.label(
                RichText::new(format!(
                    "Aktive Deflection: {:.3} mm | Mesh-Revision: #{}",
                    ctrl.mesh_quality_preset.deflection_mm(),
                    ctrl.mesh_revision
                ))
                .small()
                .color(tk.text_muted),
            );
        });

        // Right Column: MeshQualityReport Badge & Scorecard
        studio_card(&mut cols[1], "MeshQualityReport Audit", |ui| {
            if let Some(ref mq) = ctrl.mesh_quality {
                let (grade_lbl, grade_col) = mesh_quality_grade_badge(mq.grade);
                ui.horizontal_wrapped(|ui| {
                    Frame::NONE
                        .fill(tk.faint_bg)
                        .stroke(Stroke::new(1.5_f32, grade_col))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                grade_col,
                                RichText::new(format!("Qualitaet: [{grade_lbl}]"))
                                    .strong()
                                    .size(13.5),
                            );
                        });
                    ui.add_space(8.0);
                    let (wt_txt, wt_col) = if mq.watertight {
                        ("Watertight: OK", tk.accent_success)
                    } else {
                        ("Watertight: FAIL", tk.accent_primary)
                    };
                    Frame::NONE
                        .fill(tk.faint_bg)
                        .stroke(Stroke::new(1.5_f32, wt_col))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 5))
                        .show(ui, |ui| {
                            ui.colored_label(wt_col, RichText::new(wt_txt).strong().size(13.5));
                        });
                });

                ui.add_space(10.0);
                egui::Grid::new("metro_mesh_audit_grid")
                    .striped(true)
                    .spacing([14.0, 5.0])
                    .show(ui, |ui| {
                        ui.strong("Dreiecke / Vertices:");
                        ui.label(format!(
                            "{} Dreiecke | {} Vertices ({} verschweisst)",
                            mq.triangle_count, mq.vertex_count, mq.unique_welded_vertices
                        ));
                        ui.end_row();

                        ui.strong("Kanten-Topologie:");
                        let edge_col =
                            if mq.boundary_edge_count == 0 && mq.non_manifold_edge_count == 0 {
                                tk.accent_success
                            } else {
                                tk.accent_primary
                            };
                        ui.colored_label(
                            edge_col,
                            format!(
                                "{} Randkanten | {} Nicht-Mannigfaltig | {} Degeneriert",
                                mq.boundary_edge_count,
                                mq.non_manifold_edge_count,
                                mq.degenerate_triangle_count
                            ),
                        );
                        ui.end_row();

                        ui.strong("Dreieckswinkel / Aspekt:");
                        ui.label(format!(
                            "Min {:.2} deg | Max-Aspekt {:.2} (Mittel {:.2})",
                            mq.min_angle_deg, mq.max_aspect_ratio, mq.mean_aspect_ratio
                        ));
                        ui.end_row();

                        ui.strong("B-Rep-Volumenfehler:");
                        if let Some(err_pct) = mq.brep_volume_error_pct {
                            let col = if err_pct <= 0.5 {
                                tk.accent_success
                            } else if err_pct <= 2.0 {
                                tk.accent_warning
                            } else {
                                tk.accent_primary
                            };
                            ui.colored_label(col, format!("{err_pct:.3} %"));
                        } else {
                            ui.label("-");
                        }
                        ui.end_row();
                    });

                if !mq.issues.is_empty() {
                    ui.add_space(8.0);
                    ui.strong(RichText::new("Hinweise:").color(tk.accent_warning));
                    for issue in &mq.issues {
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(format!("- {issue}")).small(),
                        );
                    }
                }
            } else {
                ui.label(
                    RichText::new("Kein 3D-Netz fuer Qualitaets-Audit vorhanden.")
                        .color(tk.text_muted),
                );
            }
        });
    });

    ui.add_space(10.0);
    studio_card(
        ui,
        "3D-Wandstaerken- & Mindeststeg-Analyse (Ray-Cast)",
        |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label("Mindestwandstaerke:");
                ui.add(
                    egui::DragValue::new(&mut state.min_wall_mm)
                        .speed(0.1)
                        .range(0.2..=100.0)
                        .suffix(" mm"),
                );
                if ui
                    .button(
                        RichText::new("3D-Wandstaerke pruefen")
                            .strong()
                            .color(tk.text_primary),
                    )
                    .clicked()
                {
                    let rep = if let Some(ref solid) = ctrl.solid {
                        analyze_wall_thickness_with_brep(solid, &ctrl.mesh, state.min_wall_mm)
                    } else {
                        analyze_wall_thickness(&ctrl.mesh, state.min_wall_mm)
                    };
                    let dfm = evaluate_desktop_dfm_verdict(ctrl, state.min_wall_mm, &rep);
                    *status_toast = format!(
                        "{} | {}",
                        sanitize_ui_text(&dfm.summary),
                        sanitize_ui_text(&rep.summary_de)
                    );
                    state.wall_report = Some(rep);
                    state.dfm_verdict = Some(dfm);
                }
            });
            if let Some(ref dfm) = state.dfm_verdict {
                ui.add_space(6.0);
                let (dfm_bg, dfm_col, dfm_title) = match dfm.overall_verdict {
                    OverallEngineeringVerdict::Pass if dfm.passed && !dfm.blocking_failed => (
                        tk.success_bg,
                        tk.accent_success,
                        "DFM GESAMT-VERDICT: PASS (0 blockierende Maengel)",
                    ),
                    OverallEngineeringVerdict::Fail => (
                        tk.error_bg,
                        tk.accent_primary,
                        "DFM GESAMT-VERDICT: FAIL (BLOCKIEREND | passed=false)",
                    ),
                    OverallEngineeringVerdict::ReleaseBlocked => (
                        tk.error_bg,
                        tk.accent_primary,
                        "DFM GESAMT-VERDICT: RELEASE_BLOCKED (passed=false)",
                    ),
                    _ => (
                        tk.warning_bg,
                        tk.accent_warning,
                        "DFM GESAMT-VERDICT: NOT_VERIFIED (passed=false)",
                    ),
                };
                Frame::NONE
                    .fill(dfm_bg)
                    .stroke(Stroke::new(1.3_f32, dfm_col))
                    .corner_radius(CornerRadius::same(4))
                    .inner_margin(Margin::symmetric(8, 6))
                    .show(ui, |ui| {
                        ui.colored_label(dfm_col, RichText::new(dfm_title).strong());
                        // Advisory score/grade strictly decoupled from blocking verdict (NEVER green on fail!)
                        ui.label(
                            RichText::new(format!(
                                "Advisory-Score (score_is_advisory_only={}, NICHT freigaberelevant): {}/100 (Note {}) | {} Hinweis(e)",
                                dfm.score_is_advisory_only,
                                dfm.advisory_score,
                                sanitize_ui_text(&dfm.advisory_grade),
                                dfm.advisory_warning_count
                            ))
                            .small()
                            .color(tk.text_primary),
                        );
                        for br in &dfm.blocking_reasons {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(format!("- [BLOCKING] {}", sanitize_ui_text(br)))
                                    .small()
                                    .strong(),
                            );
                        }
                        for nv in &dfm.not_verified_reasons {
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new(format!("- [NOT_VERIFIED] {}", sanitize_ui_text(nv)))
                                    .small(),
                            );
                        }
                    });
            }
            if let Some(ref wr) = state.wall_report {
                ui.add_space(6.0);
                let col = match wr.status {
                    WallThicknessStatus::Pass => tk.accent_success,
                    WallThicknessStatus::Fail => tk.accent_primary,
                    WallThicknessStatus::NotVerified => tk.accent_warning,
                };
                ui.colored_label(
                    col,
                    RichText::new(sanitize_ui_text(&wr.summary_de))
                        .strong()
                        .small(),
                );
                if !wr.hotspots.is_empty() {
                    ui.add_space(4.0);
                    for (idx, h) in wr.hotspots.iter().take(4).enumerate() {
                        ui.horizontal(|ui| {
                            ui.label(
                                RichText::new(format!(
                                    "#{}: t={:.2} mm an Flaeche #{} ({:.1}, {:.1}, {:.1} mm)",
                                    idx + 1,
                                    h.thickness_mm,
                                    h.face_id,
                                    h.position_mm[0],
                                    h.position_mm[1],
                                    h.position_mm[2],
                                ))
                                .small(),
                            );
                            if h.face_id > 0 && ui.small_button("Im 3D markieren").clicked() {
                                *action = MetrologyAction::HighlightFace(h.face_id);
                            }
                        });
                    }
                }
            }
        },
    );
}

fn draw_iso2768_and_stackup_tab(state: &mut MetrologyLabState, ui: &mut egui::Ui) {
    let tk = active_theme_tokens();
    ui.columns(2, |cols| {
        // Left Column: ISO 2768-1 / 2768-2 Calculator
        studio_card(
            &mut cols[0],
            "ISO 2768-1 / ISO 2768-2 Allgemeintoleranz-Rechner",
            |ui| {
                egui::Grid::new("metro_iso2768_inputs")
                    .num_columns(2)
                    .spacing([12.0, 5.0])
                    .show(ui, |ui| {
                        ui.label("Nennmass:");
                        ui.add(
                            egui::DragValue::new(&mut state.iso2768_nominal_mm)
                                .speed(0.5)
                                .range(0.5..=4000.0)
                                .suffix(" mm"),
                        );
                        ui.end_row();

                        ui.label("ISO 2768-1 (Laenge/Winkel):");
                        ui.horizontal(|ui| {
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
                        ui.end_row();

                        ui.label("ISO 2768-2 (Form/Lage):");
                        ui.horizontal(|ui| {
                            for cls in [
                                Iso2768GeomClass::H,
                                Iso2768GeomClass::K,
                                Iso2768GeomClass::L,
                            ] {
                                ui.selectable_value(&mut state.iso2768_geom_class, cls, cls.code());
                            }
                        });
                        ui.end_row();
                    });

                ui.add_space(8.0);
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

                egui::Grid::new("metro_iso2768_results")
                    .striped(true)
                    .spacing([14.0, 5.0])
                    .show(ui, |ui| {
                        ui.strong("Norm-Bezeichnung:");
                        ui.colored_label(
                            tk.accent_info,
                            RichText::new(format!("ISO 2768-{}{}", lc.code(), gc.code())).strong(),
                        );
                        ui.end_row();
                        ui.strong("Laengenmass:");
                        ui.label(fmt_pm(iso2768_linear_limit_mm(nom, lc)));
                        ui.end_row();
                        ui.strong("Fase / Radius:");
                        ui.label(fmt_pm(iso2768_chamfer_radius_limit_mm(nom, lc)));
                        ui.end_row();
                        ui.strong("Winkel (kurzer Schenkel):");
                        ui.label(fmt_deg(iso2768_angular_limit_deg(nom, lc)));
                        ui.end_row();
                        ui.strong("Ebenheit / Geradheit:");
                        ui.label(fmt_lim(iso2768_flatness_straightness_mm(nom, gc)));
                        ui.end_row();
                        ui.strong("Rechtwinkligkeit:");
                        ui.label(fmt_lim(iso2768_perpendicularity_mm(nom, gc)));
                        ui.end_row();
                        ui.strong("Symmetrie:");
                        ui.label(fmt_lim(iso2768_symmetry_mm(nom, gc)));
                        ui.end_row();
                        ui.strong("Rundlauf (ISO 2768-2):");
                        ui.label(format!("{:.2} mm", iso2768_runout_mm(gc)));
                        ui.end_row();
                    });
            },
        );

        // Right Column: Editable 1D Tolerance Stack-Up (Worst-Case + RSS 3-Sigma + Cpk)
        studio_card(
            &mut cols[1],
            "1D-Toleranzkette (Worst-Case / RSS 3-Sigma / Cpk)",
            |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.checkbox(&mut state.stackup_use_target_min, "Ziel-Min:");
                    ui.add_enabled(
                        state.stackup_use_target_min,
                        egui::DragValue::new(&mut state.stackup_target_min_mm)
                            .speed(0.01)
                            .fixed_decimals(3)
                            .suffix(" mm"),
                    );
                    ui.add_space(8.0);
                    ui.checkbox(&mut state.stackup_use_target_max, "Ziel-Max:");
                    ui.add_enabled(
                        state.stackup_use_target_max,
                        egui::DragValue::new(&mut state.stackup_target_max_mm)
                            .speed(0.01)
                            .fixed_decimals(3)
                            .suffix(" mm"),
                    );
                });
                ui.add_space(6.0);

                let mut remove_idx: Option<usize> = None;
                let link_count = state.stackup_links.len();
                egui::Grid::new("metro_stackup_edit_grid")
                    .striped(true)
                    .spacing([6.0, 4.0])
                    .show(ui, |ui| {
                        ui.strong("+/-");
                        ui.strong("Massglied");
                        ui.strong("Nenn [mm]");
                        ui.strong("+Tol");
                        ui.strong("-Tol");
                        ui.strong("Cpk");
                        ui.strong("");
                        ui.end_row();

                        for (idx, link) in state.stackup_links.iter_mut().enumerate() {
                            let s_lbl = if link.sign < 0 { "-" } else { "+" };
                            if ui
                                .small_button(RichText::new(s_lbl).strong().color(tk.accent_info))
                                .clicked()
                            {
                                link.sign = if link.sign < 0 { 1 } else { -1 };
                            }
                            ui.add(
                                egui::TextEdit::singleline(&mut link.name)
                                    .desired_width(120.0)
                                    .hint_text("Glied"),
                            );
                            ui.add(
                                egui::DragValue::new(&mut link.nominal_mm)
                                    .speed(0.1)
                                    .fixed_decimals(2),
                            );
                            ui.add(
                                egui::DragValue::new(&mut link.plus_tol_mm)
                                    .speed(0.005)
                                    .fixed_decimals(3)
                                    .range(-5.0..=5.0),
                            );
                            ui.add(
                                egui::DragValue::new(&mut link.minus_tol_mm)
                                    .speed(0.005)
                                    .fixed_decimals(3)
                                    .range(-5.0..=5.0),
                            );
                            ui.add(
                                egui::DragValue::new(&mut link.process_cpk)
                                    .speed(0.05)
                                    .fixed_decimals(2)
                                    .range(0.33..=3.0),
                            );
                            if link_count > 1
                                && ui
                                    .small_button(RichText::new("X").color(tk.accent_primary))
                                    .clicked()
                            {
                                remove_idx = Some(idx);
                            } else {
                                ui.label("");
                            }
                            ui.end_row();
                        }
                    });
                if let Some(ri) = remove_idx {
                    state.stackup_links.remove(ri);
                }

                ui.add_space(4.0);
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
                    if ui.small_button("Standard-Kette").clicked() {
                        state.stackup_links = default_tolerance_chain_links();
                        state.stackup_use_target_min = true;
                        state.stackup_target_min_mm = 1.90;
                        state.stackup_use_target_max = true;
                        state.stackup_target_max_mm = 2.10;
                    }
                });

                ui.add_space(8.0);
                ui.separator();
                ui.add_space(4.0);

                let tmin = state
                    .stackup_use_target_min
                    .then_some(state.stackup_target_min_mm);
                let tmax = state
                    .stackup_use_target_max
                    .then_some(state.stackup_target_max_mm);
                let rep = compute_tolerance_stackup(&state.stackup_links, tmin, tmax);

                egui::Grid::new("metro_stackup_res_grid")
                    .striped(true)
                    .spacing([12.0, 4.0])
                    .show(ui, |ui| {
                        ui.strong("Schliessmass Nenn / Mittel:");
                        ui.label(format!(
                            "{:.3} mm / {:.3} mm (Versatz {:+.4} mm)",
                            rep.nominal_mm, rep.mean_mm, rep.mean_shift_mm
                        ));
                        ui.end_row();

                        ui.strong("Worst-Case (Arithmetisch):");
                        ui.colored_label(
                            if rep.worst_case_passes {
                                tk.accent_success
                            } else {
                                tk.accent_primary
                            },
                            RichText::new(format!(
                                "{:.3} .. {:.3} mm (+/- {:.3} mm) [{}]",
                                rep.worst_case_min_mm,
                                rep.worst_case_max_mm,
                                rep.worst_case_half_band_mm,
                                if rep.worst_case_passes { "OK" } else { "FAIL" }
                            ))
                            .strong(),
                        );
                        ui.end_row();

                        ui.strong("Statistisch RSS (3-Sigma):");
                        ui.colored_label(
                            if rep.rss_passes {
                                tk.accent_success
                            } else {
                                tk.accent_primary
                            },
                            RichText::new(format!(
                                "{:.3} .. {:.3} mm (+/- {:.3} mm) [{}]",
                                rep.rss_min_mm,
                                rep.rss_max_mm,
                                rep.rss_3sigma_half_band_mm,
                                if rep.rss_passes { "OK" } else { "FAIL" }
                            ))
                            .strong(),
                        );
                        ui.end_row();

                        ui.strong("Prozessfaehigkeit Cpk / PPM:");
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
                                "Cpk = {:.2} | Ausschuss {:.1} ppm",
                                rep.cpk, rep.reject_ppm
                            ))
                            .strong(),
                        );
                        ui.end_row();
                    });

                if !rep.contributors.is_empty() {
                    ui.add_space(6.0);
                    ui.strong(RichText::new("Varianz-Treiber (sortiert):").small());
                    for c in &rep.contributors {
                        ui.label(
                            RichText::new(format!(
                                "- {} ({}): RSS {:.1}% | Worst-Case {:.1}% (+/- {:.3} mm)",
                                c.name,
                                if c.sign < 0 { "-" } else { "+" },
                                c.rss_variance_share_pct,
                                c.worst_case_share_pct,
                                c.half_band_mm
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                    }
                }
            },
        );
    });
}

fn draw_rotordynamics_and_cmm_tab(
    state: &mut MetrologyLabState,
    ui: &mut egui::Ui,
    ctrl: &DocumentController,
    modal_out: Option<&ModalAnalysisResult>,
    status_toast: &mut String,
    action: &mut MetrologyAction,
) {
    let tk = active_theme_tokens();
    draw_linked_source_drift_banner(ui, ctrl, action);
    ui.columns(2, |cols| {
        // Left: Speed-Dependent Gyroscopic Rotordynamics & Campbell Diagram
        studio_card(
            &mut cols[0],
            "Rotordynamik & Campbell-Diagramm (4-DOF Kreisel)",
            |ui| {
                egui::Grid::new("metro_campbell_inputs")
                    .num_columns(2)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.label("Betriebsdrehzahl:");
                        ui.add(
                            egui::DragValue::new(&mut state.campbell_cfg.operating_rpm)
                                .speed(100.0)
                                .suffix(" rpm"),
                        )
                        .on_hover_text(format!(
                            "Strikte physikalische Obergrenze: <= {CAMPBELL_MAX_PHYSICAL_OPERATING_RPM:.0} rpm (kein stilles Klemmen)"
                        ));
                        ui.end_row();

                        ui.label("Max. Sweep-Drehzahl:");
                        ui.add(
                            egui::DragValue::new(&mut state.campbell_cfg.max_rpm)
                                .speed(250.0)
                                .suffix(" rpm"),
                        )
                        .on_hover_text(format!(
                            "Strikte Such-Obergrenze: <= {CAMPBELL_MAX_PHYSICAL_SEARCH_RPM:.0} rpm (muss >= Betriebsdrehzahl sein)"
                        ));
                        ui.end_row();

                        ui.label("Spindel-Lagersteifigkeit:");
                        ui.add(
                            egui::DragValue::new(&mut state.campbell_cfg.bearing_stiffness_n_mm)
                                .speed(5_000.0)
                                .range(5_000.0..=2_000_000.0)
                                .suffix(" N/mm"),
                        );
                        ui.end_row();

                        ui.label("Auskragung (Schwerpunkt):");
                        ui.add(
                            egui::DragValue::new(&mut state.campbell_cfg.overhang_mm)
                                .speed(1.0)
                                .range(0.0..=400.0)
                                .suffix(" mm"),
                        );
                        ui.end_row();

                        ui.label("Lagerdaempfung zeta:");
                        ui.add(
                            egui::DragValue::new(&mut state.campbell_cfg.bearing_damping_ratio)
                                .speed(0.002)
                                .range(0.0..=0.5)
                                .fixed_decimals(3),
                        );
                        ui.end_row();

                        ui.label("Lager-Anisotropie k_min/k_max:");
                        ui.add(
                            egui::DragValue::new(&mut state.campbell_cfg.bearing_anisotropy_ratio)
                                .speed(0.02)
                                .range(0.1..=1.0)
                                .fixed_decimals(2),
                        );
                        ui.end_row();

                        ui.label("Restunwucht:");
                        ui.add(
                            egui::DragValue::new(&mut state.campbell_cfg.residual_unbalance_g_mm)
                                .speed(1.0)
                                .range(0.0..=5_000.0)
                                .suffix(" g*mm"),
                        );
                        ui.end_row();
                    });

                ui.add_space(6.0);
                let campbell_mat_verified =
                    ctrl.doc.has_verified_material() && !ctrl.is_linked_source_drifted();
                if !campbell_mat_verified {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.2_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(
                                    "NOT_VERIFIED — Campbell-Rotordynamik gesperrt (Material: UNBEKANNT / nicht zugeordnet)",
                                )
                                .small()
                                .strong(),
                            );
                        });
                    ui.add_space(4.0);
                }
                if ui
                    .add_enabled(
                        campbell_mat_verified && ctrl.inertia_tensor.is_some(),
                        egui::Button::new(
                            RichText::new("Campbell-Diagramm berechnen")
                                .strong()
                                .color(tk.text_primary),
                        ),
                    )
                    .clicked()
                {
                    if !campbell_mat_verified {
                        let err = "NOT_VERIFIED: Werkstoff unbekannt — Campbell-Diagramm gesperrt.".to_string();
                        state.campbell_validation_error = Some(err.clone());
                        state.campbell_report = None;
                        *status_toast = err;
                    } else {
                    let rpm_validation = validate_campbell_rpm_inputs(
                        state.campbell_cfg.operating_rpm,
                        Some(state.campbell_cfg.max_rpm),
                    );
                    match rpm_validation {
                        Ok(_validated) => {
                            state.campbell_validation_error = None;
                            if let Some(ref inertia) = ctrl.inertia_tensor {
                                let rep = compute_campbell_diagram(
                                    &ctrl.mass_props,
                                    inertia,
                                    ctrl.doc.material.density_g_cm3(),
                                    &state.campbell_cfg,
                                );
                                *status_toast = sanitize_ui_text(&rep.summary_de);
                                state.campbell_report = Some(rep);
                            } else {
                                *status_toast =
                                    "Kein gueltiger 3D-Koerper fuer Rotordynamik.".into();
                            }
                        }
                        Err(val_err) => {
                            state.campbell_validation_error = Some(val_err.clone());
                            *status_toast = format!("Campbell-Eingabefehler: {val_err}");
                            // If operating_rpm exceeds physical envelope (e.g. 1e9 rpm), also record
                            // the immediate O(1) fail-closed OutOfPhysicalValidity report (NEVER PASS!);
                            // for invalid <= 0 / NaN / max_rpm < operating_rpm, clear stale report.
                            if state.campbell_cfg.operating_rpm.is_finite()
                                && state.campbell_cfg.operating_rpm
                                    > CAMPBELL_MAX_PHYSICAL_OPERATING_RPM
                            {
                                if let Some(ref inertia) = ctrl.inertia_tensor {
                                    state.campbell_report = Some(compute_campbell_diagram(
                                        &ctrl.mass_props,
                                        inertia,
                                        ctrl.doc.material.density_g_cm3(),
                                        &state.campbell_cfg,
                                    ));
                                }
                            } else {
                                state.campbell_report = None;
                            }
                        }
                    }
                    }
                }

                if let Some(ref val_err) = state.campbell_validation_error {
                    ui.add_space(4.0);
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(format!(
                                    "CAMPBELL-EINGABEFEHLER (strikte Pruefung): {}",
                                    sanitize_ui_text(val_err)
                                ))
                                .small()
                                .strong(),
                            );
                        });
                }

                if let Some(ref rep) = state.campbell_report {
                    ui.add_space(6.0);
                    let (ov_bg, ov_col, ov_lbl) = if !campbell_mat_verified {
                        (
                            tk.error_bg,
                            tk.accent_primary,
                            "CAMPBELL GESAMT-VERDICT: NOT_VERIFIED (Werkstoff unbekannt | operational_release_allowed=false)",
                        )
                    } else {
                        match rep.overall_verdict {
                            OverallEngineeringVerdict::Pass
                                if rep.operational_release_allowed
                                    && rep.physical_validity.verdict
                                        == CampbellPhysicalValidityVerdict::ValidWithinPhysicalEnvelope =>
                            {
                                (
                                    tk.success_bg,
                                    tk.accent_success,
                                    "CAMPBELL GESAMT-VERDICT: PASS (operational_release_allowed=true)",
                                )
                            }
                            OverallEngineeringVerdict::Fail => (
                                tk.error_bg,
                                tk.accent_primary,
                                "CAMPBELL GESAMT-VERDICT: FAIL (operational_release_allowed=false)",
                            ),
                            OverallEngineeringVerdict::ReleaseBlocked => (
                                tk.error_bg,
                                tk.accent_primary,
                                "CAMPBELL GESAMT-VERDICT: RELEASE_BLOCKED (operational_release_allowed=false)",
                            ),
                            _ => (
                                tk.warning_bg,
                                tk.accent_warning,
                                "CAMPBELL GESAMT-VERDICT: NOT_VERIFIED (operational_release_allowed=false)",
                            ),
                        }
                    };
                    Frame::NONE
                        .fill(ov_bg)
                        .stroke(Stroke::new(1.3_f32, ov_col))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(ov_col, RichText::new(ov_lbl).small().strong());
                            let pv_col = match rep.physical_validity.verdict {
                                CampbellPhysicalValidityVerdict::ValidWithinPhysicalEnvelope => {
                                    tk.accent_success
                                }
                                CampbellPhysicalValidityVerdict::OutOfPhysicalValidity
                                | CampbellPhysicalValidityVerdict::InvalidInput => {
                                    tk.accent_primary
                                }
                                CampbellPhysicalValidityVerdict::NotVerified => tk.accent_warning,
                            };
                            ui.colored_label(
                                pv_col,
                                RichText::new(format!(
                                    "Physikalische Gueltigkeit: {:?} | v_tip={:.1} m/s (Max {:.0}) | sigma_hoop={:.1} MPa (Max {:.0}) | operational_release_allowed={}",
                                    rep.physical_validity.verdict,
                                    rep.physical_validity.v_tip_m_s,
                                    rep.physical_validity.max_allowed_tip_speed_m_s,
                                    rep.physical_validity.centrifugal_hoop_stress_mpa,
                                    rep.physical_validity.max_allowed_hoop_stress_mpa,
                                    rep.operational_release_allowed
                                ))
                                .small(),
                            );
                            if let Some(ref limit_reason) =
                                rep.physical_validity.validity_limit_reason
                            {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!(
                                        "Grenzwert-Verletzung: {}",
                                        sanitize_ui_text(limit_reason)
                                    ))
                                    .small()
                                    .strong(),
                                );
                            }
                            ui.label(
                                RichText::new(format!(
                                    "Modell-Provenienz: {:?} | not_equivalent_to_3d_continuum_modal={}",
                                    rep.model_provenance.model_kind,
                                    rep.model_provenance.not_equivalent_to_3d_continuum_modal
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                        });
                    if let Some(mres) = modal_out {
                        let combined = evaluate_combined_modal_campbell_verdict(mres, Some(rep));
                        let comb_col = match combined.overall_verdict {
                            OverallEngineeringVerdict::Pass
                                if combined.overall_passed
                                    && combined.operational_release_allowed =>
                            {
                                tk.accent_success
                            }
                            OverallEngineeringVerdict::Fail
                            | OverallEngineeringVerdict::ReleaseBlocked => tk.accent_primary,
                            _ => tk.accent_warning,
                        };
                        ui.colored_label(
                            comb_col,
                            RichText::new(format!(
                                "Kombiniertes 3D-Modal + 1D-Campbell Verdict: {:?} (operational_release_allowed={})",
                                combined.overall_verdict, combined.operational_release_allowed
                            ))
                            .small()
                            .strong(),
                        );
                        if let Some(ref disc) = combined.frequency_discrepancy {
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new(format!(
                                    "Modell-Diskrepanz (models_are_not_equivalent={}): 3D-Modal f1={:.1} Hz vs. 1D-Campbell f1={:.1} Hz ({:.2}x)",
                                    disc.models_are_not_equivalent,
                                    disc.modal_3d_first_mode_hz,
                                    disc.campbell_1d_static_mode1_hz,
                                    disc.frequency_ratio_modal_over_campbell
                                ))
                                .small(),
                            );
                        }
                    }
                    ui.add_space(4.0);
                    let col = if rep.overall_verdict == OverallEngineeringVerdict::Fail
                        || rep.status == CampbellStatus::Fail
                    {
                        tk.accent_primary
                    } else if rep.overall_verdict == OverallEngineeringVerdict::Pass
                        && rep.operational_release_allowed
                    {
                        tk.accent_success
                    } else {
                        tk.accent_warning
                    };
                    ui.colored_label(
                        col,
                        RichText::new(sanitize_ui_text(&rep.summary_de))
                            .strong()
                            .small(),
                    );
                    let search_col = if rep.resonance_search_complete {
                        tk.accent_success
                    } else {
                        tk.accent_primary
                    };
                    ui.colored_label(
                        search_col,
                        RichText::new(format!(
                            "Resonanz-Beweis: {} | Residuum <= {:.2e} Hz | {}",
                            if rep.resonance_search_complete {
                                "VOLLSTAENDIG (Sturm)"
                            } else {
                                "UNVOLLSTAENDIG"
                            },
                            rep.resonance_residual_max_hz,
                            sanitize_ui_text(&rep.resonance_search_method)
                        ))
                        .small(),
                    );
                    if let Some(q) = rep.amplification_factor_q {
                        ui.label(
                            RichText::new(format!(
                                "Daempfung: zeta={:.3}, delta={:.3}, Q={:.1}, f_d1={:.1} Hz",
                                rep.bearing_damping_ratio,
                                rep.logarithmic_decrement,
                                q,
                                rep.damped_mode1_forward_hz
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                    }
                    if rep.orbit_singular_resonance {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new("WARNUNG: Ungedaempfte Resonanz-Singularitaet (Amplitude unbeschraenkt)!")
                                .small()
                                .strong(),
                        );
                    } else if let Some(amp_um) = rep.synchronous_orbit_amplitude_um {
                        ui.label(
                            RichText::new(format!(
                                "1X Orbit-Radius: {:.2} um (Minor {:.2} um{})",
                                amp_um,
                                rep.synchronous_orbit_minor_um.unwrap_or(amp_um),
                                if rep.synchronous_orbit_backward_whirl {
                                    ", BWD-Whirl"
                                } else {
                                    ""
                                }
                            ))
                            .small()
                            .color(tk.accent_info),
                        );
                    }
                    for cs in rep.critical_speeds.iter().take(5) {
                        let dir = match cs.whirl {
                            WhirlDirection::Forward => "FWD",
                            WhirlDirection::Backward => "BWD",
                        };
                        ui.label(
                            RichText::new(format!(
                                "- Mode {} {dir} ({}X): {:.0} rpm ({:.1} Hz, Abstand {:.1}%)",
                                cs.mode_number,
                                cs.excitation_order,
                                cs.critical_rpm,
                                cs.frequency_hz,
                                cs.separation_from_operating_pct
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                    }
                    for w in &rep.warnings {
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(format!("Hinweis: {}", sanitize_ui_text(w))).small(),
                        );
                    }
                }
            },
        );

        // Right: 3D Statistical Tolerance Monte-Carlo + Real CMM Soll-Ist Inspection
        studio_card(
            &mut cols[1],
            "3D-Toleranz Monte-Carlo & CMM Soll-Ist Vergleich",
            |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label("Auskragung:");
                    ui.add(
                        egui::DragValue::new(&mut state.mc3d_cfg.eval_overhang_mm)
                            .speed(1.0)
                            .range(5.0..=300.0)
                            .suffix(" mm"),
                    );
                    ui.label("Ziel-TIR:");
                    ui.add(
                        egui::DragValue::new(&mut state.mc3d_cfg.target_max_tir_um)
                            .speed(0.5)
                            .range(1.0..=200.0)
                            .suffix(" um"),
                    );
                    if ui
                        .button(
                            RichText::new("3D-Monte-Carlo")
                                .strong()
                                .color(tk.accent_info),
                        )
                        .clicked()
                    {
                        let rep = run_3d_tolerance_monte_carlo(&state.mc3d_cfg);
                        *status_toast = sanitize_ui_text(&rep.summary_de);
                        state.mc3d_report = Some(rep);
                    }
                });
                if let Some(ref mc) = state.mc3d_report {
                    let col = match mc.status {
                        MetrologyStatus::Pass => tk.accent_success,
                        MetrologyStatus::Fail => tk.accent_primary,
                        MetrologyStatus::NotVerified => tk.accent_warning,
                    };
                    ui.colored_label(
                        col,
                        RichText::new(sanitize_ui_text(&mc.summary_de))
                            .small()
                            .strong(),
                    );
                    for s in mc.sensitivity_ranking.iter().take(4) {
                        ui.label(
                            RichText::new(format!(
                                "- {}: {:.1}% Varianzanteil (r={:.2})",
                                sanitize_ui_text(&s.name),
                                s.variance_contribution_pct,
                                s.pearson_correlation
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                    }
                }

                ui.separator();
                ui.strong(
                    RichText::new("CMM / 3D-Scan Punktwolke vs. CAD (ISO 1101 Profil)").small(),
                );
                ui.horizontal_wrapped(|ui| {
                    ui.label("Profiltoleranz:");
                    ui.add(
                        egui::DragValue::new(&mut state.cmm_profile_tol_mm)
                            .speed(0.005)
                            .range(0.002..=5.0)
                            .suffix(" mm"),
                    );
                    ui.checkbox(&mut state.cmm_align_best_fit, "Kabsch/ICP Best-Fit");
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label("U_probe:");
                    ui.add(
                        egui::DragValue::new(&mut state.cmm_uncertainty_cfg.probe_uncertainty_um)
                            .speed(0.1)
                            .range(0.0..=50.0)
                            .suffix(" um"),
                    );
                    ui.label("U_T:");
                    ui.add(
                        egui::DragValue::new(
                            &mut state.cmm_uncertainty_cfg.thermal_delta_k_uncertainty,
                        )
                        .speed(0.1)
                        .range(0.0..=10.0)
                        .suffix(" K"),
                    );
                    ui.label("U_reg:");
                    ui.add(
                        egui::DragValue::new(
                            &mut state.cmm_uncertainty_cfg.registration_uncertainty_floor_um,
                        )
                        .speed(0.1)
                        .range(0.0..=20.0)
                        .suffix(" um"),
                    );
                    if ui
                        .button(
                            RichText::new("CMM Soll-Ist pruefen")
                                .strong()
                                .color(tk.text_primary),
                        )
                        .clicked()
                    {
                        match parse_cmm_xyz_csv(&state.cmm_csv_input) {
                            Ok(pts) => {
                                let mode = if state.cmm_align_best_fit {
                                    CmmAlignmentMode::BestFitIcp
                                } else {
                                    CmmAlignmentMode::FixedNominal
                                };
                                let rep = if let Some(ref solid) = ctrl.solid {
                                    inspect_cmm_point_cloud_on_brep_with_budget(
                                        solid,
                                        &ctrl.mesh,
                                        &pts,
                                        state.cmm_profile_tol_mm,
                                        &mode,
                                        25,
                                        state.cmm_uncertainty_cfg,
                                    )
                                } else {
                                    inspect_cmm_point_cloud_with_options(
                                        &ctrl.mesh,
                                        &pts,
                                        state.cmm_profile_tol_mm,
                                        &mode,
                                        25,
                                        state.cmm_uncertainty_cfg.probe_uncertainty_um,
                                    )
                                };
                                *status_toast = sanitize_ui_text(&rep.summary_de);
                                state.cmm_report = Some(rep);
                                state.cmm_error = None;
                            }
                            Err(e) => {
                                state.cmm_error = Some(sanitize_ui_text(&e));
                                state.cmm_report = None;
                            }
                        }
                    }
                });
                ui.add(
                    egui::TextEdit::multiline(&mut state.cmm_csv_input)
                        .desired_rows(3)
                        .desired_width(f32::INFINITY)
                        .code_editor(),
                );
                if let Some(ref err) = state.cmm_error {
                    ui.colored_label(tk.accent_primary, RichText::new(err).small());
                }
                if let Some(ref cr) = state.cmm_report {
                    let col = match cr.status {
                        MetrologyStatus::Pass => tk.accent_success,
                        MetrologyStatus::Fail => tk.accent_primary,
                        MetrologyStatus::NotVerified => tk.accent_warning,
                    };
                    ui.colored_label(
                        col,
                        RichText::new(sanitize_ui_text(&cr.summary_de))
                            .small()
                            .strong(),
                    );
                    let reg_col = match cr.registration_status {
                        RegistrationStatus::Converged
                        | RegistrationStatus::DatumConstrained
                        | RegistrationStatus::FixedNominal => tk.accent_success,
                        RegistrationStatus::RankDeficient
                        | RegistrationStatus::IterationLimit
                        | RegistrationStatus::Stagnated => tk.accent_warning,
                        RegistrationStatus::InvalidCorrespondences
                        | RegistrationStatus::NumericalFailure => tk.accent_primary,
                    };
                    let cond_txt = cr
                        .registration_condition_number
                        .map(|k| format!(", kappa(J)={k:.1}"))
                        .unwrap_or_default();
                    ui.colored_label(
                        reg_col,
                        RichText::new(format!(
                            "Referenz: {} ({}/{} B-Rep, {} Fehler, global_cert={}) | Reg: {:?} ({}/6 DOF{cond_txt})",
                            cr.reference_geometry,
                            cr.exact_brep_point_count,
                            cr.point_count,
                            cr.failed_projection_point_count,
                            if cr.all_points_globally_certified { "JA" } else { "NEIN" },
                            cr.registration_status,
                            cr.observable_dof
                        ))
                        .small(),
                    );
                    ui.label(
                        RichText::new(format!(
                            "ISO 14253-1 Zone: {:?} | GUM U_comb={:.2} um (Probe {:.2}, Reg {:.2}, Therm {:.2}, Geom {:.2} um)",
                            cr.decision_zone,
                            cr.uncertainty_budget.combined_expanded_uncertainty_um,
                            cr.uncertainty_budget.probe_uncertainty_um,
                            cr.uncertainty_budget.registration_uncertainty_um,
                            cr.uncertainty_budget.thermal_uncertainty_um,
                            cr.uncertainty_budget.geometry_reference_uncertainty_um
                        ))
                        .small()
                        .color(tk.text_muted),
                    );
                    let scope_col = match cr.conformance_scope {
                        CmmConformanceScope::SurfaceConformant => tk.accent_success,
                        CmmConformanceScope::MeasuredPointsOnly
                        | CmmConformanceScope::NotVerified => tk.accent_warning,
                        CmmConformanceScope::NonConformant => tk.accent_primary,
                    };
                    ui.colored_label(
                        scope_col,
                        RichText::new(format!(
                            "Abdeckung: {:?} | {:.1}% Flaeche ({}/{} Flaechen, max. Luecke {:.2} mm, r_cov={:.2} mm)",
                            cr.conformance_scope,
                            cr.surface_coverage.covered_area_fraction * 100.0,
                            cr.surface_coverage.faces_probed_count,
                            cr.surface_coverage.total_face_count,
                            cr.surface_coverage.max_uncovered_gap_mm,
                            cr.surface_coverage.coverage_radius_mm
                        ))
                        .small(),
                    );
                    for note in &cr.free_dof_notes {
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(format!("DOF: {}", sanitize_ui_text(note))).small(),
                        );
                    }
                    for w in &cr.warnings {
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(format!("Hinweis: {}", sanitize_ui_text(w))).small(),
                        );
                    }
                }
            },
        );
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::PartDocument;

    #[test]
    fn metrology_lab_headless_smoke_all_four_subtabs() {
        let ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let mut state = MetrologyLabState::default();
        if let Some(ref solid) = ctrl.solid {
            state.brep_report = Some(inspect_brep_metrology_adaptive_with_tnp(
                solid,
                &ctrl.mesh,
                &ctrl.doc.pmi_datums,
                &ctrl.doc.pmi_gdt,
                None,
                Some(&ctrl.tnp_registry),
            ));
            state.brep_mesh_rev = ctrl.mesh_revision;
        }
        state.wall_report = Some(analyze_wall_thickness(&ctrl.mesh, state.min_wall_mm));
        if let Some(ref inertia) = ctrl.inertia_tensor {
            state.campbell_report = Some(compute_campbell_diagram(
                &ctrl.mass_props,
                inertia,
                ctrl.doc.material.density_g_cm3(),
                &state.campbell_cfg,
            ));
        }
        state.mc3d_report = Some(run_3d_tolerance_monte_carlo(&state.mc3d_cfg));

        let ctx = egui::Context::default();
        let mut toast = String::new();
        for tab in [
            MetrologySubTab::BalancingAndInertia,
            MetrologySubTab::RunoutAndGdt,
            MetrologySubTab::MeshAudit,
            MetrologySubTab::Iso2768AndStackup,
            MetrologySubTab::RotordynamicsAndCmm,
        ] {
            state.active_tab = tab;
            let _ = ctx.run(egui::RawInput::default(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let act = ui_metrology_lab(
                        &mut state,
                        ui,
                        &ctrl,
                        None,
                        None,
                        0,
                        PmiVerificationScope::default(),
                        false,
                        &mut toast,
                    );
                    assert_eq!(act, MetrologyAction::None);
                });
            });
        }
    }
}
