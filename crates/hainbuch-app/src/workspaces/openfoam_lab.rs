//! Separated Engineering Studio Lab: OpenFOAM CFD & KSS-Spuelanalyse (`CenterMode::OpenFoamLab`).
//!
//! Calm 2-column layout:
//! - Left: Part geometry auto-inference, fluid selector, KSS pressure / RPM / flush bore parameters,
//!   auto-linked bolted-joint gap from CalculiX / 360-deg Tolerance Scan, and OpenFOAM Case Export / Live Solver.
//! - Right: Live KSS & Windage Scorecard (Reynolds, jet velocity, flow rate, pressure drop, cubic `h^3`
//!   annular gap leakage & chip-ingress alert, Bilgen-Boulos windage power/torque, chip evacuation score 0..100,
//!   German recommendations, plus exported case & live OpenFOAM solver results).

use crate::ui::theme::{
    CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED, SW_BORDER,
};
use crate::ui::CenterMode;
use crate::workspaces::{
    draw_studio_header, sanitize_ui_text, studio_card, LabTempDir, StudioNavAction,
};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::openfoam::{
    compute_kss_windage_analysis, compute_kss_windage_analysis_strict, export_openfoam_case,
    find_openfoam_binary, infer_openfoam_config_from_part, run_openfoam_case, ConservationStatus,
    CoolantFluid, OpenFoamConfig, OpenFoamExportReport, OpenFoamSolveResult,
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
    pub last_export_report: Option<OpenFoamExportReport>,
    pub last_solve_result: Option<OpenFoamSolveResult>,
    pub last_error: Option<String>,
    live_temp_dir: Option<Arc<LabTempDir>>,
    openfoam_binary_cached: Option<Option<PathBuf>>,
}

impl Default for OpenFoamLabState {
    fn default() -> Self {
        Self {
            cfg: OpenFoamConfig::default(),
            fluid_choice: OpenFoamFluidChoice::Emulsion5Pct,
            custom_fluid_name: "Spezial-KSS".to_string(),
            custom_density_kg_m3: 950.0,
            custom_viscosity_m2_s: 3.0e-6,
            auto_link_gap_from_calculix: true,
            solver_timeout_secs: 180,
            last_export_report: None,
            last_solve_result: None,
            last_error: None,
            live_temp_dir: None,
            openfoam_binary_cached: None,
        }
    }
}

impl OpenFoamLabState {
    pub fn openfoam_binary(&mut self) -> Option<&Path> {
        self.openfoam_binary_cached
            .get_or_insert_with(find_openfoam_binary)
            .as_deref()
    }

    pub fn refresh_openfoam_binary(&mut self) {
        self.openfoam_binary_cached = Some(find_openfoam_binary());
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

    pub fn infer_geometry_from_part(&mut self, doc: &PartDocument) {
        let inferred = infer_openfoam_config_from_part(doc, None);
        self.cfg.case_name = inferred.case_name;
        self.cfg.outer_diameter_mm = inferred.outer_diameter_mm;
        self.cfg.body_length_mm = inferred.body_length_mm;
        self.cfg.flush_bore_count = inferred.flush_bore_count;
        self.cfg.flush_bore_dia_mm = inferred.flush_bore_dia_mm;
        self.cfg.flush_bore_length_mm = inferred.flush_bore_length_mm;
    }

    pub fn clear_results(&mut self) {
        self.last_export_report = None;
        self.last_solve_result = None;
        self.last_error = None;
        self.live_temp_dir = None;
    }

    pub fn reset_for_new_document(&mut self) {
        self.clear_results();
        self.cfg = OpenFoamConfig::default();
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

pub fn ui_openfoam_lab(
    state: &mut OpenFoamLabState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    has_solid: bool,
    linked_joint_gap_um: Option<f64>,
    status_toast: &mut String,
) -> OpenFoamLabAction {
    let mut action = OpenFoamLabAction::None;

    let nav = draw_studio_header(
        ui,
        "OpenFOAM CFD & KSS-Spuelanalyse",
        "KSS-Strahlgeschwindigkeit, kubische Poiseuille Spalt-Leckage (h^3), Rotations-Windage & OpenFOAM Case-Export",
        Some(("Im Optimierer verbessern ->", CenterMode::Optimize)),
    );
    match nav {
        StudioNavAction::None => {}
        StudioNavAction::BackTo3D => return OpenFoamLabAction::BackTo3D,
        StudioNavAction::SwitchMode(m) => return OpenFoamLabAction::SwitchMode(m),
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

    // Live OpenFOAM binary detection banner
    let foam_bin = state.openfoam_binary().map(Path::to_path_buf);
    let (ban_bg, ban_stroke, ban_col, ban_txt) = match foam_bin.as_ref() {
        Some(path) => (
            Color32::from_rgb(235, 249, 240),
            CAD_GREEN,
            CAD_GREEN,
            format!("OK: OpenFOAM gefunden: {}", path.display()),
        ),
        None => (
            Color32::from_rgb(245, 247, 250),
            SW_BORDER,
            CAD_MUTED,
            "OpenFOAM (simpleFoam/foamRun) nicht lokal installiert - Case-Export & Live-KSS-Physik jederzeit bereit"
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

    ui.columns(2, |cols| {
        // Left Column: Compact Inputs, Auto-Detection, and Export / Solve Actions
        studio_card(&mut cols[0], "Geometrie, Fluid & KSS-Spuelkanaele", |ui| {
            ui.horizontal_wrapped(|ui| {
                if ui
                    .add_enabled(
                        has_solid,
                        egui::Button::new(
                            RichText::new("Aus aktuellem Bauteil erkennen")
                                .strong()
                                .color(CAD_BLUE),
                        ),
                    )
                    .on_hover_text(
                        "Erkennt Aussendurchmesser, Koerperlaenge und interne KSS-Spuelbohrungen direkt aus dem 3D B-Rep",
                    )
                    .clicked()
                {
                    state.infer_geometry_from_part(doc);
                    *status_toast = format!(
                        "OpenFOAM aus '{}' erkannt: D={:.1} mm, L={:.1} mm, {}x D{:.1} mm Spuelkanaele",
                        doc.name,
                        state.cfg.outer_diameter_mm,
                        state.cfg.body_length_mm,
                        state.cfg.flush_bore_count,
                        state.cfg.flush_bore_dia_mm
                    );
                }
            });

            ui.add_space(6.0);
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

                    ui.label("Spuelkanaele Anzahl:");
                    ui.add(
                        egui::DragValue::new(&mut state.cfg.flush_bore_count)
                            .speed(1.0)
                            .range(0..=32),
                    );
                    ui.end_row();

                    ui.label("Spuelkanal-Durchm.:");
                    ui.add(
                        egui::DragValue::new(&mut state.cfg.flush_bore_dia_mm)
                            .speed(0.1)
                            .range(1.0..=25.0)
                            .fixed_decimals(1)
                            .suffix(" mm"),
                    );
                    ui.end_row();

                    ui.label("Spuelkanal-Laenge:");
                    ui.add(
                        egui::DragValue::new(&mut state.cfg.flush_bore_length_mm)
                            .speed(1.0)
                            .range(5.0..=400.0)
                            .fixed_decimals(1)
                            .suffix(" mm"),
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

            ui.add_space(8.0);
            ui.horizontal_wrapped(|ui| {
                let exp_btn = egui::Button::new(
                    RichText::new("OpenFOAM Case-Ordner exportieren...")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(CAD_BLUE)
                .corner_radius(CornerRadius::same(4));
                if ui.add_enabled(has_solid, exp_btn).clicked() {
                    if let Some(folder) = rfd::FileDialog::new()
                        .set_title("OpenFOAM Case-Ordner waehlen")
                        .pick_folder()
                    {
                        match export_openfoam_case(doc, &state.cfg, &folder) {
                            Ok(rep) => {
                                *status_toast = format!(
                                    "OpenFOAM Case exportiert: {} Dateien, {} STL-Dreiecke ({})",
                                    rep.files_written.len(),
                                    rep.stl_triangle_count,
                                    rep.case_dir
                                );
                                state.last_export_report = Some(rep);
                                state.last_error = None;
                            }
                            Err(e) => {
                                let msg = format!("OpenFOAM Case-Export fehlgeschlagen: {e}");
                                *status_toast = msg.clone();
                                state.last_error = Some(msg);
                            }
                        }
                    }
                }

                if foam_bin.is_some() {
                    let solve_btn = egui::Button::new(
                        RichText::new("Live mit OpenFOAM rechnen")
                            .strong()
                            .color(Color32::WHITE),
                    )
                    .fill(HAINBUCH_RED)
                    .corner_radius(CornerRadius::same(4));
                    if ui.add_enabled(has_solid, solve_btn).clicked() {
                        run_live_openfoam(state, doc, status_toast);
                    }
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
                    dia_mm: state.cfg.flush_bore_dia_mm.clamp(2.0, 14.0),
                    depth_mm: state.cfg.flush_bore_length_mm.clamp(10.0, 150.0),
                    outer_dia_mm: state.cfg.outer_diameter_mm,
                };
            }
        });

        // Sync fluid & compute live KSS & Windage scorecard via STRICT validator (no silent clamping!)
        state.sync_fluid_to_cfg();
        let strict_res = compute_kss_windage_analysis_strict(&state.cfg);
        let (quick, strict_err) = match strict_res {
            Ok(q) => (q, None),
            Err(e) => (compute_kss_windage_analysis(&state.cfg), Some(e)),
        };

        // Right Column: Live KSS & Windage Scorecard + Case/Solver Output
        studio_card(&mut cols[1], "Live KSS- & Windage-Scorecard", |ui| {
            if let Some(ref serr) = strict_err {
                ui.colored_label(
                    HAINBUCH_RED,
                    RichText::new(format!("Eingabe-Validierung fehlgeschlagen: {}", sanitize_ui_text(serr)))
                        .strong()
                        .small(),
                );
                ui.add_space(4.0);
            }
            let (v_bg, v_col) = if quick.chip_ingress_risk {
                (Color32::from_rgb(254, 240, 240), HAINBUCH_RED)
            } else if quick.chip_evacuation_score >= 80.0 {
                (Color32::from_rgb(235, 249, 240), CAD_GREEN)
            } else if quick.chip_evacuation_score >= 55.0 {
                (Color32::from_rgb(255, 248, 232), CAD_AMBER)
            } else {
                (Color32::from_rgb(254, 240, 240), HAINBUCH_RED)
            };

            Frame::NONE
                .fill(v_bg)
                .stroke(Stroke::new(1.2_f32, v_col))
                .corner_radius(CornerRadius::same(5))
                .inner_margin(Margin::symmetric(10, 7))
                .show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.colored_label(
                        v_col,
                        RichText::new(sanitize_ui_text(&quick.verdict_de)).strong(),
                    );
                    ui.add_space(4.0);
                    let frac = (quick.chip_evacuation_score / 100.0).clamp(0.0, 1.0) as f32;
                    ui.add(
                        egui::ProgressBar::new(frac)
                            .text(format!(
                                "Spaene-Ausspuel-Score: {:.0} / 100",
                                quick.chip_evacuation_score
                            ))
                            .desired_height(16.0),
                    );
                });

            ui.add_space(10.0);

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
                    let vel_col = if quick.jet_velocity_m_s >= 30.0 {
                        CAD_GREEN
                    } else if quick.jet_velocity_m_s >= 15.0 {
                        CAD_BLUE
                    } else {
                        CAD_AMBER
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
                            .color(CAD_BLUE),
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
                        HAINBUCH_RED
                    } else {
                        CAD_GREEN
                    };
                    ui.colored_label(
                        leak_col,
                        RichText::new(format!(
                            "{:.2} ml/min  {}",
                            quick.gap_leakage_ml_min,
                            if quick.chip_ingress_risk {
                                "[WARN: Spaene/KSS-Risiko]"
                            } else {
                                "[OK: Dicht]"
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

            ui.add_space(6.0);
            ui.label(
                RichText::new(
                    "Hinweis zum h^3-Gesetz: Eine Verdreifachung des Fugenklaffens h erhoeht die Poiseuille-Spaltleckage exakt um den Faktor 27.",
                )
                .small()
                .color(CAD_MUTED),
            );

            if !quick.recommendations_de.is_empty() {
                ui.add_space(8.0);
                ui.separator();
                ui.add_space(4.0);
                ui.strong(RichText::new("Ingenieur-Empfehlungen:").color(CAD_NAVY));
                for rec in &quick.recommendations_de {
                    ui.label(RichText::new(format!("- {}", sanitize_ui_text(rec))).small());
                }
            }
        });

        if state.last_export_report.is_some()
            || state.last_solve_result.is_some()
            || state.last_error.is_some()
        {
            cols[1].add_space(10.0);
            studio_card(&mut cols[1], "OpenFOAM Export- & Solver-Protokoll", |ui| {
                if let Some(ref err) = state.last_error {
                    ui.colored_label(
                        HAINBUCH_RED,
                        RichText::new(sanitize_ui_text(err)).strong().small(),
                    );
                    ui.add_space(4.0);
                }
                if let Some(ref rep) = state.last_export_report {
                    ui.colored_label(
                        CAD_GREEN,
                        RichText::new(format!(
                            "OK: {} Dateien geschrieben | {} STL-Dreiecke | omega = {:.1} rad/s",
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
                            .color(CAD_MUTED),
                    );
                    egui::CollapsingHeader::new(
                        RichText::new(format!(
                            "Geschriebene Case-Dateien ({})",
                            rep.files_written.len()
                        ))
                        .small(),
                    )
                    .show(ui, |ui| {
                        for f in &rep.files_written {
                            ui.label(RichText::new(f).small().monospace().color(CAD_MUTED));
                        }
                    });
                }
                if let Some(ref solve) = state.last_solve_result {
                    ui.add_space(6.0);
                    let (status_lbl, col) = match solve.convergence_status {
                        hainbuch_core::openfoam::OpenFoamConvergenceStatus::Converged => {
                            ("KONVERGIERT (OK)", CAD_GREEN)
                        }
                        hainbuch_core::openfoam::OpenFoamConvergenceStatus::NotConverged => {
                            ("BEENDET, NICHT KONVERGIERT (WARN)", CAD_AMBER)
                        }
                        hainbuch_core::openfoam::OpenFoamConvergenceStatus::NotVerified => {
                            ("NICHT VERIFIZIERT (KONTINUITAET FEHLT)", CAD_AMBER)
                        }
                        hainbuch_core::openfoam::OpenFoamConvergenceStatus::Failed => {
                            ("FEHLGESCHLAGEN (FAIL)", HAINBUCH_RED)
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
                                .color(CAD_MUTED),
                        );
                    }
                    let cons_col = match solve.conservation_status {
                        ConservationStatus::Verified => CAD_GREEN,
                        ConservationStatus::Missing => CAD_AMBER,
                        ConservationStatus::Violated | ConservationStatus::Invalid => HAINBUCH_RED,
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
                                        .color(CAD_MUTED),
                                );
                            },
                        );
                    }
                }
            });
        }
    });

    action
}

fn run_live_openfoam(state: &mut OpenFoamLabState, doc: &PartDocument, status_toast: &mut String) {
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
    match export_openfoam_case(doc, &state.cfg, &case_dir) {
        Ok(rep) => {
            state.last_export_report = Some(rep);
        }
        Err(e) => {
            let msg = format!("OpenFOAM Vorbereitung fehlgeschlagen: {e}");
            *status_toast = msg.clone();
            state.last_error = Some(msg);
            return;
        }
    }

    match run_openfoam_case(&case_dir, state.solver_timeout_secs) {
        Ok(res) => {
            *status_toast = format!(
                "OpenFOAM fertig: {} (Exit {}, {:.1} s)",
                if res.converged { "OK" } else { "WARN" },
                res.exit_code,
                res.elapsed_s
            );
            state.last_solve_result = Some(res);
            state.last_error = None;
        }
        Err(e) => {
            let msg = format!("OpenFOAM Live-Solver Fehler: {e}");
            *status_toast = msg.clone();
            state.last_error = Some(msg);
        }
    }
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

        let ctx = egui::Context::default();
        let mut toast = String::new();
        let mut full_out = ctx.run_ui(egui::RawInput::default(), |ui| {
            egui::CentralPanel::default().show(ui, |ui| {
                let act = ui_openfoam_lab(&mut state, ui, &doc, true, Some(4.2), &mut toast);
                assert_eq!(act, OpenFoamLabAction::None);
            });
        });
        full_out.textures_delta.clear();
        assert!((state.cfg.joint_gap_um - 4.2).abs() < 1e-6);
    }
}
