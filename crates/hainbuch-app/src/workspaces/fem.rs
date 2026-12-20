//! Structural 3D FEM Simulation Workspace (Conformal Tet4 Gmsh / Voxel Hex8 + Mesh Convergence)
//! with 3D Viewport Face-Selection Binding for Fixed & Load Boundary Conditions.

use crate::ui::i18n::{active_unit_system, t};
use crate::ui::theme::{CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED};
use crate::viewport::SelectionEngine;
use egui::{Color32, RichText};
use hainbuch_core::assembly::{AssemblyBuildOutput, AssemblyDocument};
use hainbuch_core::fem::{
    find_gmsh_binary, BoundarySide, FemConfig, FemMesherKind, FemResult, FemStatus,
    MeshConvergenceReport, ModalAnalysisResult,
};
use hainbuch_core::fem_physics::{
    BucklingAnalysisResult, ElastoplasticResult, NlgeomResult, ThermalAnalysisResult,
    ThermoMechanicalResult,
};
use hainbuch_core::tolerance_scan::{
    default_chuck_tolerance_specs, defeature_for_simulation, export_calculix_inp,
    infer_scan_params_from_assembly, run_assembly_tolerance_scan, CalculixExportConfig,
    CalculixExportReport, DefeatureConfig, DefeatureReport, ScanLoadCase, ToleranceParameterSpec,
    ToleranceScanReport, TrafficLight,
};
use hainbuch_core::PartDocument;
use hainbuch_kernel::RenderMesh;
use std::sync::Arc;

/// Persistent UI state for the 360-degree "Angst-Toleranzen" Scan, Auto-Defeaturing, and CalculiX Export panel.
#[derive(Debug, Clone)]
pub struct ToleranceScanPanelState {
    pub defeature_cfg: DefeatureConfig,
    pub defeature_report: Option<DefeatureReport>,
    pub load_case: ScanLoadCase,
    pub tol_specs: Vec<ToleranceParameterSpec>,
    pub sample_count: usize,
    pub auto_infer_from_assembly: bool,
    pub scan_report: Option<ToleranceScanReport>,
    pub ccx_cfg: CalculixExportConfig,
    pub last_ccx_report: Option<CalculixExportReport>,
    pub last_ccx_error: Option<String>,
}

impl Default for ToleranceScanPanelState {
    fn default() -> Self {
        Self {
            defeature_cfg: DefeatureConfig::default(),
            defeature_report: None,
            load_case: ScanLoadCase::default(),
            tol_specs: default_chuck_tolerance_specs(),
            sample_count: 128,
            auto_infer_from_assembly: true,
            scan_report: None,
            ccx_cfg: CalculixExportConfig::default(),
            last_ccx_report: None,
            last_ccx_error: None,
        }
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

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FemPhysicsMode {
    #[default]
    Static,
    Thermal,
    ThermoMechanical,
    Elastoplastic,
    Nlgeom,
    Buckling,
}

impl FemPhysicsMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::Static => t(
                "Linear-Statik (Tet10/Tet4/Hex8)",
                "Linear Static (Tet10/Tet4/Hex8)",
            ),
            Self::Thermal => t("3D-Waermeleitung (Thermik)", "3D Heat Conduction (Thermal)"),
            Self::ThermoMechanical => t("Thermo-Mechanik (gekoppelt)", "Coupled Thermo-Mechanical"),
            Self::Elastoplastic => t(
                "Elastoplastizitaet (J2 Newton-Raphson)",
                "Elastoplasticity (J2 Newton-Raphson)",
            ),
            Self::Nlgeom => t(
                "Grosse Verformung (NLGEOM Total-Lagrangian)",
                "Large Deformation (NLGEOM Total-Lagrangian)",
            ),
            Self::Buckling => t("Lineares Eigenwert-Beulen", "Linear Eigenvalue Buckling"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FemAction {
    None,
    RunAnalysis,
    RunConvergence,
    RunModal,
    RunThermal,
    RunThermoMechanical,
    RunElastoplastic,
    RunNlgeom,
    RunBuckling,
    CancelWorker,
    OpenHeatmapIn3D,
}

pub struct FemWorkspaceState {
    pub physics_mode: FemPhysicsMode,
    pub fem_cfg: FemConfig,
    pub fem_out: Option<FemResult>,
    pub fem_conv: Option<MeshConvergenceReport>,
    pub modal_out: Option<ModalAnalysisResult>,
    pub thermal_out: Option<Result<ThermalAnalysisResult, String>>,
    pub thermomech_out: Option<Result<ThermoMechanicalResult, String>>,
    pub buckling_out: Option<Result<BucklingAnalysisResult, String>>,
    pub elastoplastic_out: Option<Result<ElastoplasticResult, String>>,
    pub nlgeom_out: Option<Result<NlgeomResult, String>>,
    pub hot_temp_c: f64,
    pub cold_temp_c: f64,
    pub ref_temp_c: f64,
    pub tangent_modulus_ratio: f64,
    pub num_load_steps: usize,
    pub buckling_modes: usize,
    pub selected_modal_mode: usize,
    pub show_modal_in_3d: bool,
    pub show_3d_heatmap: bool,
    pub cached_vertex_stress: Option<Arc<Vec<f32>>>,
    pub cached_overlay_max: f32,
    pub overlay_revision: u64,
    pub tolerance_scan: ToleranceScanPanelState,
    gmsh_cached: Option<bool>,
}

impl Default for FemWorkspaceState {
    fn default() -> Self {
        Self {
            physics_mode: FemPhysicsMode::Static,
            fem_cfg: FemConfig::default(),
            fem_out: None,
            fem_conv: None,
            modal_out: None,
            thermal_out: None,
            thermomech_out: None,
            buckling_out: None,
            elastoplastic_out: None,
            nlgeom_out: None,
            hot_temp_c: 120.0,
            cold_temp_c: 20.0,
            ref_temp_c: 20.0,
            tangent_modulus_ratio: 0.05,
            num_load_steps: 6,
            buckling_modes: 3,
            selected_modal_mode: 0,
            show_modal_in_3d: false,
            show_3d_heatmap: false,
            cached_vertex_stress: None,
            cached_overlay_max: 1.0,
            overlay_revision: 0,
            tolerance_scan: ToleranceScanPanelState::default(),
            gmsh_cached: None,
        }
    }
}

impl FemWorkspaceState {
    pub fn gmsh_available(&mut self) -> bool {
        *self
            .gmsh_cached
            .get_or_insert_with(|| find_gmsh_binary().is_some())
    }
    pub fn apply_result(&mut self, res: FemResult) {
        if res.status == FemStatus::Valid && !res.vertex_von_mises_mpa.is_empty() {
            self.cached_vertex_stress = Some(Arc::new(res.vertex_von_mises_mpa.clone()));
            self.cached_overlay_max = res.max_von_mises_mpa.max(1e-3) as f32;
            self.show_3d_heatmap = true;
            self.show_modal_in_3d = false;
            self.overlay_revision = self.overlay_revision.wrapping_add(1).max(1);
        } else {
            self.cached_vertex_stress = None;
            self.cached_overlay_max = 1.0;
            self.show_3d_heatmap = false;
            self.show_modal_in_3d = false;
        }
        self.fem_out = Some(res);
    }

    pub fn apply_modal_result(&mut self, res: ModalAnalysisResult) {
        self.selected_modal_mode = 0;
        if res.status == FemStatus::Valid {
            if let Some(m0) = res.modes.first() {
                if !m0.vertex_amplitudes.is_empty() {
                    self.cached_vertex_stress = Some(Arc::new(m0.vertex_amplitudes.clone()));
                    self.cached_overlay_max = 1.0;
                    self.show_3d_heatmap = true;
                    self.show_modal_in_3d = true;
                    self.overlay_revision = self.overlay_revision.wrapping_add(1).max(1);
                }
            }
        }
        self.modal_out = Some(res);
    }

    pub fn clear_results(&mut self) {
        self.fem_out = None;
        self.fem_conv = None;
        self.modal_out = None;
        self.thermal_out = None;
        self.thermomech_out = None;
        self.buckling_out = None;
        self.elastoplastic_out = None;
        self.nlgeom_out = None;
        self.selected_modal_mode = 0;
        self.show_modal_in_3d = false;
        self.show_3d_heatmap = false;
        self.cached_vertex_stress = None;
        self.cached_overlay_max = 1.0;
        self.overlay_revision = self.overlay_revision.wrapping_add(1);
        self.tolerance_scan.defeature_report = None;
        self.tolerance_scan.scan_report = None;
        self.tolerance_scan.last_ccx_report = None;
        self.tolerance_scan.last_ccx_error = None;
    }

    pub fn select_modal_mode_overlay(&mut self, idx: usize) {
        if let Some(ref mres) = self.modal_out {
            if let Some(m) = mres.modes.get(idx) {
                self.selected_modal_mode = idx;
                if !m.vertex_amplitudes.is_empty() {
                    self.cached_vertex_stress = Some(Arc::new(m.vertex_amplitudes.clone()));
                    self.cached_overlay_max = 1.0;
                    self.show_3d_heatmap = true;
                    self.show_modal_in_3d = true;
                    self.overlay_revision = self.overlay_revision.wrapping_add(1).max(1);
                }
            }
        }
    }
}

fn normal_to_boundary_side(n: [f32; 3]) -> BoundarySide {
    let ax = n[0].abs();
    let ay = n[1].abs();
    let az = n[2].abs();
    if ay >= ax && ay >= az {
        if n[1] >= 0.0 {
            BoundarySide::TopY
        } else {
            BoundarySide::BottomY
        }
    } else if ax >= az {
        if n[0] >= 0.0 {
            BoundarySide::RightX
        } else {
            BoundarySide::LeftX
        }
    } else if n[2] >= 0.0 {
        BoundarySide::FrontZ
    } else {
        BoundarySide::BackZ
    }
}

#[allow(clippy::too_many_arguments)]
pub fn ui_fem(
    state: &mut FemWorkspaceState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    has_solid: bool,
    mesh: &RenderMesh,
    selection: &SelectionEngine,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    worker_busy: bool,
    worker_label: Option<&str>,
    status_toast: &mut String,
) -> FemAction {
    let mut action = FemAction::None;
    ui.heading(
        RichText::new(t(
            "Multiphysik 3D-FEM Simulation (Statik / Thermik / Thermo-Mechanik / J2-Plastizitaet / NLGEOM / Beulen)",
            "Multiphysics 3D FEM Simulation (Static / Thermal / Thermo-Mechanical / J2 Plasticity / NLGEOM / Buckling)",
        ))
        .color(HAINBUCH_RED),
    );
    ui.horizontal_wrapped(|ui| {
        ui.strong(t("Physik-Modus:", "Physics Mode:"));
        for mode in [
            FemPhysicsMode::Static,
            FemPhysicsMode::Thermal,
            FemPhysicsMode::ThermoMechanical,
            FemPhysicsMode::Elastoplastic,
            FemPhysicsMode::Nlgeom,
            FemPhysicsMode::Buckling,
        ] {
            ui.selectable_value(&mut state.physics_mode, mode, mode.label());
        }
    });
    ui.colored_label(
        CAD_AMBER,
        RichText::new(
            "Hinweis: NAFEMS-verifizierte Sparse-LDL^T & PCG Solver (Tet4/Tet10/Hex8). Fuer sicherheitskritische Bauteile Ergebnisse extern gegenpruefen.",
        )
        .small(),
    );
    state.fem_cfg.material = doc.material;
    let gmsh_found = state.gmsh_available();

    // Direct 3D-Viewport B-Rep Face Selection binding (supports exact fixed_face_ids / load_face_ids!)
    let sel_faces: Vec<u32> = selection.selected_faces.clone();
    let sel_face_info = selection
        .primary_face()
        .ne(&0)
        .then(|| mesh.faces.iter().find(|f| f.id == selection.primary_face()))
        .flatten();
    if let Some(fmeta) = sel_face_info {
        let mapped = normal_to_boundary_side(fmeta.normal);
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(
                CAD_BLUE,
                format!(
                    "3D-Auswahl: {} Flaeche(n) (Primaer #{}, {:?}):",
                    sel_faces.len().max(1),
                    fmeta.id,
                    mapped
                ),
            );
            if ui.small_button("Als Lager-Flaeche(n) binden").clicked() {
                state.fem_cfg.fixed_side = mapped;
                state.fem_cfg.fixed_face_ids = if sel_faces.is_empty() {
                    vec![fmeta.id]
                } else {
                    sel_faces.clone()
                };
                *status_toast = format!(
                    "FEM B-Rep Lager-Flaechen {:?} gesetzt",
                    state.fem_cfg.fixed_face_ids
                );
            }
            if ui.small_button("Als Last-Flaeche(n) binden").clicked() {
                state.fem_cfg.load_side = mapped;
                state.fem_cfg.load_face_ids = if sel_faces.is_empty() {
                    vec![fmeta.id]
                } else {
                    sel_faces.clone()
                };
                *status_toast = format!(
                    "FEM B-Rep Last-Flaechen {:?} gesetzt",
                    state.fem_cfg.load_face_ids
                );
            }
        });
    }
    if !state.fem_cfg.fixed_face_ids.is_empty() || !state.fem_cfg.load_face_ids.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.label(
                RichText::new(format!(
                    "B-Rep Randbedingungen aktiv: Lager={:?} | Last={:?}",
                    state.fem_cfg.fixed_face_ids, state.fem_cfg.load_face_ids
                ))
                .small()
                .color(CAD_GREEN),
            );
            if ui.small_button("B-Rep-Flaechen leeren").clicked() {
                state.fem_cfg.fixed_face_ids.clear();
                state.fem_cfg.load_face_ids.clear();
                *status_toast =
                    "FEM B-Rep-Flaechenbindungen geleert (Fallback auf Seitenwahl)".into();
            }
        });
    }

    ui.horizontal_wrapped(|ui| {
        ui.label("Vernetzer:");
        egui::ComboBox::from_id_salt("fem_mesher_cb_v3")
            .selected_text(match state.fem_cfg.mesher {
                FemMesherKind::AutoConformalTet4 => "Auto: Tet4 (Gmsh) -> Hex8",
                FemMesherKind::ConformalTet4Gmsh => "Conformal Tet4 (Gmsh)",
                FemMesherKind::ConformalTet10Gmsh => "Konformes Tet10 (Quadratisch via Gmsh)",
                FemMesherKind::VoxelHex8 => "Voxel Hex8 (Naeherung)",
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(
                    &mut state.fem_cfg.mesher,
                    FemMesherKind::AutoConformalTet4,
                    "Auto: Tet4 (Gmsh) -> Hex8",
                );
                ui.selectable_value(
                    &mut state.fem_cfg.mesher,
                    FemMesherKind::ConformalTet4Gmsh,
                    "Conformal Tet4 (Gmsh)",
                );
                ui.selectable_value(
                    &mut state.fem_cfg.mesher,
                    FemMesherKind::ConformalTet10Gmsh,
                    "Konformes Tet10 (Quadratisch via Gmsh)",
                );
                ui.selectable_value(
                    &mut state.fem_cfg.mesher,
                    FemMesherKind::VoxelHex8,
                    "Voxel Hex8 (Naeherung)",
                );
            });
        if gmsh_found {
            ui.colored_label(CAD_GREEN, "OK: Gmsh erkannt");
        } else {
            ui.colored_label(CAD_AMBER, "Gmsh nicht gefunden (Voxel-Fallback)");
        }
        ui.separator();
        ui.label("Netzfeinheit:");
        ui.add(egui::Slider::new(
            &mut state.fem_cfg.grid_resolution,
            6..=16,
        ));
        ui.label("Lager:");
        egui::ComboBox::from_id_salt("fem_fix_v3")
            .selected_text(format!("{:?}", state.fem_cfg.fixed_side))
            .show_ui(ui, |ui| {
                for s in [
                    BoundarySide::BottomY,
                    BoundarySide::TopY,
                    BoundarySide::LeftX,
                    BoundarySide::RightX,
                    BoundarySide::BackZ,
                    BoundarySide::FrontZ,
                ] {
                    ui.selectable_value(&mut state.fem_cfg.fixed_side, s, format!("{s:?}"));
                }
            });
        ui.label("Lastseite:");
        egui::ComboBox::from_id_salt("fem_load_v3")
            .selected_text(format!("{:?}", state.fem_cfg.load_side))
            .show_ui(ui, |ui| {
                for s in [
                    BoundarySide::TopY,
                    BoundarySide::BottomY,
                    BoundarySide::RightX,
                    BoundarySide::LeftX,
                    BoundarySide::FrontZ,
                    BoundarySide::BackZ,
                ] {
                    ui.selectable_value(&mut state.fem_cfg.load_side, s, format!("{s:?}"));
                }
            });
        crate::ui::i18n::drag_force_n_prefixed(
            ui,
            &mut state.fem_cfg.force_n[0],
            "Fx ",
            50.0,
            -5_000_000.0..=5_000_000.0,
        );
        crate::ui::i18n::drag_force_n_prefixed(
            ui,
            &mut state.fem_cfg.force_n[1],
            "Fy ",
            50.0,
            -5_000_000.0..=5_000_000.0,
        );
        crate::ui::i18n::drag_force_n_prefixed(
            ui,
            &mut state.fem_cfg.force_n[2],
            "Fz ",
            50.0,
            -5_000_000.0..=5_000_000.0,
        );
    });

    // Mode-specific Multiphysics parameters
    match state.physics_mode {
        FemPhysicsMode::Thermal | FemPhysicsMode::ThermoMechanical => {
            ui.horizontal_wrapped(|ui| {
                ui.strong("Thermik-Parameter:");
                ui.add(
                    egui::DragValue::new(&mut state.hot_temp_c)
                        .prefix("T_heiss ")
                        .suffix(" C")
                        .speed(1.0)
                        .range(-100.0..=1200.0),
                );
                ui.add(
                    egui::DragValue::new(&mut state.cold_temp_c)
                        .prefix("T_kalt ")
                        .suffix(" C")
                        .speed(1.0)
                        .range(-100.0..=1200.0),
                );
                if state.physics_mode == FemPhysicsMode::ThermoMechanical {
                    ui.add(
                        egui::DragValue::new(&mut state.ref_temp_c)
                            .prefix("T_ref ")
                            .suffix(" C")
                            .speed(1.0)
                            .range(-100.0..=1200.0),
                    );
                }
                ui.label(
                    RichText::new(format!(
                        "Werkstoff: k={:.1} W/(m*K), alpha={:.2e} 1/K",
                        doc.material.thermal_conductivity_w_mk(),
                        doc.material.thermal_expansion_per_k()
                    ))
                    .small(),
                );
            });
        }
        FemPhysicsMode::Elastoplastic => {
            ui.horizontal_wrapped(|ui| {
                ui.strong("J2-Elastoplastizitaet:");
                ui.add(
                    egui::DragValue::new(&mut state.tangent_modulus_ratio)
                        .prefix("Et/E ")
                        .speed(0.005)
                        .range(0.005..=0.50),
                );
                ui.label("Lastschritte:");
                ui.add(egui::Slider::new(&mut state.num_load_steps, 2..=12));
                let unit = active_unit_system();
                ui.label(
                    RichText::new(format!(
                        "Streckgrenze Rp0.2 = {}, Et = {}",
                        unit.format_stress_mpa(doc.material.yield_strength_mpa()),
                        unit.format_stress_mpa(
                            doc.material.youngs_modulus_mpa() * state.tangent_modulus_ratio
                        )
                    ))
                    .small(),
                );
            });
        }
        FemPhysicsMode::Nlgeom => {
            ui.horizontal_wrapped(|ui| {
                ui.strong("NLGEOM (Green-Lagrange Total-Lagrangian):");
                ui.label("Lastschritte:");
                ui.add(egui::Slider::new(&mut state.num_load_steps, 2..=16));
                ui.label(
                    RichText::new("Inkl. geometrischer Spannungsversteifung K_T = K_mat + K_geo")
                        .small(),
                );
            });
        }
        FemPhysicsMode::Buckling => {
            ui.horizontal_wrapped(|ui| {
                ui.strong("Eigenwert-Beulen:");
                ui.label("Beulmoden:");
                ui.add(egui::Slider::new(&mut state.buckling_modes, 1..=6));
            });
        }
        FemPhysicsMode::Static => {}
    }

    ui.horizontal_wrapped(|ui| {
        let primary_label = match state.physics_mode {
            FemPhysicsMode::Static => t("Statik-FEM starten", "Run Static FEM"),
            FemPhysicsMode::Thermal => t("3D-Thermik starten", "Run 3D Thermal"),
            FemPhysicsMode::ThermoMechanical => {
                t("Thermo-Mechanik starten", "Run Thermo-Mechanical")
            }
            FemPhysicsMode::Elastoplastic => {
                t("J2-Elastoplastizitaet starten", "Run J2 Elastoplasticity")
            }
            FemPhysicsMode::Nlgeom => t("NLGEOM (Grosse Verformung) starten", "Run NLGEOM Solver"),
            FemPhysicsMode::Buckling => t("Beulanalyse starten", "Run Buckling Analysis"),
        };
        if ui
            .add_enabled(
                has_solid && !worker_busy,
                egui::Button::new(RichText::new(primary_label).strong()),
            )
            .clicked()
        {
            action = match state.physics_mode {
                FemPhysicsMode::Static => FemAction::RunAnalysis,
                FemPhysicsMode::Thermal => FemAction::RunThermal,
                FemPhysicsMode::ThermoMechanical => FemAction::RunThermoMechanical,
                FemPhysicsMode::Elastoplastic => FemAction::RunElastoplastic,
                FemPhysicsMode::Nlgeom => FemAction::RunNlgeom,
                FemPhysicsMode::Buckling => FemAction::RunBuckling,
            };
        }
        if worker_busy && ui.button("Abbrechen").clicked() {
            action = FemAction::CancelWorker;
        }
        if ui
            .add_enabled(
                has_solid && !worker_busy,
                egui::Button::new("3-Stufen Netzkonvergenz (6 / 9 / 12)"),
            )
            .clicked()
        {
            action = FemAction::RunConvergence;
        }
        if ui
            .add_enabled(
                has_solid && !worker_busy,
                egui::Button::new(
                    RichText::new("Modalanalyse (4 Moden)")
                        .strong()
                        .color(CAD_BLUE),
                ),
            )
            .on_hover_text("Berechnet die 4 niedrigsten Eigenfrequenzen (Hz) und Schwingungsformen")
            .clicked()
        {
            action = FemAction::RunModal;
        }
        if state.cached_vertex_stress.is_some() {
            ui.separator();
            let overlay_lbl = if state.show_modal_in_3d {
                "3D-Modal-Amplitude aktiv"
            } else {
                "3D-Heatmap aktiv"
            };
            ui.checkbox(&mut state.show_3d_heatmap, overlay_lbl);
            if ui
                .button(
                    RichText::new("Im 3D-Viewport anzeigen")
                        .strong()
                        .color(CAD_BLUE),
                )
                .clicked()
            {
                state.show_3d_heatmap = true;
                action = FemAction::OpenHeatmapIn3D;
            }
        }
        if worker_busy {
            ui.colored_label(
                CAD_BLUE,
                RichText::new(format!(
                    "Hintergrund-Berechnung laeuft: {}...",
                    worker_label.unwrap_or("FEM")
                ))
                .strong(),
            );
        }
    });
    ui.separator();

    if let Some(ref r) = state.fem_out {
        if r.status != FemStatus::Valid {
            ui.colored_label(
                HAINBUCH_RED,
                RichText::new(format!(
                    "FEM-ABBRUCH ({:?}): {}",
                    r.status,
                    r.errors.join(" | ")
                ))
                .strong(),
            );
        } else {
            let unit = active_unit_system();
            egui::Grid::new("fem_res_grid_v3")
                .striped(true)
                .show(ui, |ui| {
                    ui.strong("Vernetzer:");
                    ui.label(&r.mesher_used);
                    ui.end_row();
                    ui.strong("Max. Von-Mises-Spannung:");
                    ui.label(format!(
                        "{} (Streckgrenze: {})",
                        unit.format_stress_mpa(r.max_von_mises_mpa),
                        unit.format_stress_mpa(r.yield_strength_mpa)
                    ));
                    ui.end_row();
                    ui.strong("Max. Verformung:");
                    ui.label(format!(
                        "{:.5} {}",
                        unit.display_from_mm(r.max_displacement_mm),
                        unit.length_suffix()
                    ));
                    ui.end_row();
                    ui.strong("Min. Sicherheitsfaktor:");
                    let col = if r.min_safety_factor >= 2.0 {
                        CAD_GREEN
                    } else {
                        HAINBUCH_RED
                    };
                    ui.colored_label(col, format!("{:.2}x", r.min_safety_factor));
                    ui.end_row();
                    ui.strong("Netz / Solver:");
                    ui.label(format!(
                        "{} Elemente, {} Knoten, {} DOFs, {} PCG-It. ({:.1} ms) | Fallback-V: {}",
                        r.num_elements,
                        r.num_nodes,
                        r.num_dofs,
                        r.cg_iterations,
                        r.elapsed_ms,
                        r.fallback_vertex_count
                    ));
                    ui.end_row();
                    ui.strong("Gleichgewicht (R + F = 0):");
                    ui.label(format!(
                        "Reaktion ({}, {}, {}) | rel. Fehler {:.2e}",
                        unit.format_force_n(r.reaction_force_n[0]),
                        unit.format_force_n(r.reaction_force_n[1]),
                        unit.format_force_n(r.reaction_force_n[2]),
                        r.equilibrium_error_rel
                    ));
                    ui.end_row();
                });
        }
        for w in &r.warnings {
            ui.colored_label(CAD_AMBER, format!("Hinweis: {w}"));
        }
    }

    if let Some(ref mres) = state.modal_out.clone() {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("Modalanalyse - Eigenfrequenzen (K * u = omega² * M * u)")
                .color(CAD_BLUE),
        );
        if mres.status != FemStatus::Valid {
            ui.colored_label(
                HAINBUCH_RED,
                format!(
                    "Modalanalyse fehlgeschlagen ({:?}): {}",
                    mres.status,
                    mres.warnings.join(" | ")
                ),
            );
        } else {
            ui.label(
                RichText::new(format!(
                    "Vernetzer: {} | {} Elemente, {} Knoten ({:.1} ms)",
                    mres.mesher_used, mres.num_elements, mres.num_nodes, mres.elapsed_ms
                ))
                .small(),
            );
            let mut pick_mode: Option<usize> = None;
            egui::Grid::new("fem_modal_grid_v42")
                .striped(true)
                .show(ui, |ui| {
                    ui.strong("Mode");
                    ui.strong("Eigenfrequenz");
                    ui.strong("Kreisfrequenz");
                    ui.strong("3D-Darstellung");
                    ui.end_row();
                    for (idx, m) in mres.modes.iter().enumerate() {
                        ui.label(format!("Mode {}", m.mode_index));
                        ui.colored_label(CAD_GREEN, format!("{:.2} Hz", m.frequency_hz));
                        ui.label(format!("{:.1} rad/s", m.omega_rad_s));
                        let active = state.show_modal_in_3d && state.selected_modal_mode == idx;
                        if ui.selectable_label(active, "3D-Amplitude zeigen").clicked() {
                            pick_mode = Some(idx);
                        }
                        ui.end_row();
                    }
                });
            if let Some(idx) = pick_mode {
                state.select_modal_mode_overlay(idx);
                action = FemAction::OpenHeatmapIn3D;
            }
            for w in &mres.warnings {
                ui.colored_label(CAD_AMBER, format!("Hinweis: {w}"));
            }
        }
    }

    if let Some(ref c) = state.fem_conv {
        ui.add_space(8.0);
        ui.strong(format!(
            "Netzkonvergenz (>=3 Stufen): dSpannung={:.1}% ({}), dVerformung={:.1}% ({}) -> {}",
            c.stress_delta_pct,
            if c.stress_converged { "OK" } else { "OFFEN" },
            c.displacement_delta_pct,
            if c.displacement_converged {
                "OK"
            } else {
                "OFFEN"
            },
            if c.mesh_converged {
                "KONVERGIERT"
            } else {
                "NICHT KONVERGIERT"
            }
        ));
        for (res, st, err) in &c.failed_levels {
            ui.colored_label(
                HAINBUCH_RED,
                format!("Stufe {res} fehlgeschlagen ({st:?}): {err}"),
            );
        }
        egui::Grid::new("fem_conv_grid_v3")
            .striped(true)
            .show(ui, |ui| {
                ui.strong("Gitter");
                ui.strong("Elemente");
                ui.strong("DOFs");
                ui.strong("Max. Spannung");
                ui.strong("Max. Verformung");
                ui.strong("Sicherheit");
                ui.end_row();
                let unit = active_unit_system();
                for l in &c.levels {
                    ui.label(format!("{}", l.grid_resolution));
                    ui.label(format!("{}", l.num_elements));
                    ui.label(format!("{}", l.num_dofs));
                    ui.label(unit.format_stress_mpa(l.max_von_mises_mpa));
                    ui.label(format!(
                        "{:.5} {}",
                        unit.display_from_mm(l.max_displacement_mm),
                        unit.length_suffix()
                    ));
                    ui.label(format!("{:.2}x", l.min_safety_factor));
                    ui.end_row();
                }
            });
    }

    // 3D Thermal Result Card
    if let Some(ref res) = state.thermal_out {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("3D-Waermeleitung (Stationaer, Direct Sparse LDL^T)").color(CAD_BLUE),
        );
        match res {
            Err(e) => {
                ui.colored_label(HAINBUCH_RED, format!("Thermik-Fehler: {e}"));
            }
            Ok(t) => {
                egui::Grid::new("fem_thermal_grid_v81")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("Temperaturbereich:");
                        ui.label(format!("{:.2} C .. {:.2} C", t.min_temp_c, t.max_temp_c));
                        ui.end_row();
                        ui.strong("Max. Waermestromdichte:");
                        ui.label(format!("{:.1} W/m2", t.max_heat_flux_w_m2));
                        ui.end_row();
                        ui.strong("DOFs / Residuum:");
                        ui.label(format!(
                            "{} DOFs | rel. {:.2e}",
                            t.dof_count, t.relative_residual
                        ));
                        ui.end_row();
                    });
            }
        }
    }

    // Coupled 3D Thermo-Mechanical Result Card
    if let Some(ref res) = state.thermomech_out {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("Gekoppelte 3D-Thermo-Mechanik (T -> eps_th -> Spannung)")
                .color(CAD_BLUE),
        );
        match res {
            Err(e) => {
                ui.colored_label(HAINBUCH_RED, format!("Thermo-Mechanik-Fehler: {e}"));
            }
            Ok(tm) => {
                let unit = active_unit_system();
                egui::Grid::new("fem_tm_grid_v81")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("Temperaturfeld:");
                        ui.label(format!(
                            "{:.1} .. {:.1} C (T_ref = {:.1} C, alpha = {:.2e} 1/K)",
                            tm.thermal.min_temp_c,
                            tm.thermal.max_temp_c,
                            tm.ref_temp_c,
                            tm.alpha_per_k
                        ));
                        ui.end_row();
                        ui.strong("Max. Waermedehnung / Verformung:");
                        ui.label(format!(
                            "{:.5} {}",
                            unit.display_from_mm(tm.max_displacement_mm),
                            unit.length_suffix()
                        ));
                        ui.end_row();
                        ui.strong("Max. Thermische Von-Mises-Spannung:");
                        ui.label(unit.format_stress_mpa(tm.max_von_mises_mpa));
                        ui.end_row();
                        ui.strong("Min. Sicherheitsfaktor:");
                        let col = if tm.min_safety_factor >= 2.0 {
                            CAD_GREEN
                        } else {
                            HAINBUCH_RED
                        };
                        ui.colored_label(col, format!("{:.2}x", tm.min_safety_factor));
                        ui.end_row();
                    });
            }
        }
    }

    // Nonlinear J2 Elastoplasticity Result Card + Interactive Load-Displacement Curve
    if let Some(ref res) = state.elastoplastic_out {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("Nichtlineare J2-Elastoplastizitaet (Simo-Hughes Newton-Raphson)")
                .color(HAINBUCH_RED),
        );
        match res {
            Err(e) => {
                ui.colored_label(HAINBUCH_RED, format!("Elastoplastizitaet-Fehler: {e}"));
            }
            Ok(ep) => {
                egui::Grid::new("fem_ep_grid_v81")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("Konvergenz / NR-Iterationen:");
                        let col = if ep.converged { CAD_GREEN } else { CAD_AMBER };
                        ui.colored_label(
                            col,
                            format!(
                                "{} ({} Iterationen, {} DOFs)",
                                if ep.converged {
                                    "KONVERGIERT"
                                } else {
                                    "TEILWEISE"
                                },
                                ep.total_newton_iterations,
                                ep.dof_count
                            ),
                        );
                        ui.end_row();
                        ui.strong("Max. Von-Mises / Verformung:");
                        let unit = active_unit_system();
                        ui.label(format!(
                            "{} | u_max = {:.5} {}",
                            unit.format_stress_mpa(ep.max_von_mises_mpa),
                            unit.display_from_mm(ep.max_displacement_mm),
                            unit.length_suffix()
                        ));
                        ui.end_row();
                        ui.strong("Plastische Dehnung (eps_p,eq):");
                        ui.label(format!(
                            "{:.5} ({:.3}%) | {}/{} Elemente plastifiziert",
                            ep.max_equiv_plastic_strain,
                            ep.max_equiv_plastic_strain * 100.0,
                            ep.yielded_element_count,
                            ep.total_element_count
                        ));
                        ui.end_row();
                    });

                // Interactive Kraft-Verschiebungs-Diagramm (Load-Displacement Curve)
                if ep.load_disp_curve.len() >= 2 {
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!(
                            "Last-Verschiebungs-Kurve (Lambda vs. u_max [{}]):",
                            active_unit_system().length_suffix()
                        ))
                        .small()
                        .strong(),
                    );
                    let plot_size = egui::vec2(320.0, 120.0);
                    let (rect, _) = ui.allocate_exact_size(plot_size, egui::Sense::hover());
                    let painter = ui.painter_at(rect);
                    painter.rect_filled(rect, 3.0, egui::Color32::from_rgb(248, 250, 252));
                    painter.rect_stroke(
                        rect,
                        3.0,
                        egui::Stroke::new(1.0_f32, egui::Color32::from_rgb(200, 210, 222)),
                        egui::StrokeKind::Inside,
                    );
                    let inner = rect.shrink2(egui::vec2(18.0, 14.0));
                    let max_u = ep
                        .load_disp_curve
                        .iter()
                        .map(|(_, u)| *u)
                        .fold(1e-9_f64, f64::max);
                    let mut pts = Vec::with_capacity(ep.load_disp_curve.len() + 1);
                    pts.push(egui::pos2(inner.left(), inner.bottom()));
                    for &(lam, u) in &ep.load_disp_curve {
                        let px =
                            inner.left() + ((u / max_u) as f32).clamp(0.0, 1.0) * inner.width();
                        let py = inner.bottom() - (lam as f32).clamp(0.0, 1.0) * inner.height();
                        pts.push(egui::pos2(px, py));
                    }
                    for win in pts.windows(2) {
                        painter.line_segment(
                            [win[0], win[1]],
                            egui::Stroke::new(2.0_f32, HAINBUCH_RED),
                        );
                    }
                    for &p in &pts[1..] {
                        painter.circle_filled(p, 3.0, CAD_BLUE);
                    }
                }
            }
        }
    }

    // Geometrically Nonlinear (NLGEOM) Result Card
    if let Some(ref res) = state.nlgeom_out {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("NLGEOM Grosse Verformung (Total-Lagrangian Green-Lagrange)")
                .color(CAD_BLUE),
        );
        match res {
            Err(e) => {
                ui.colored_label(HAINBUCH_RED, format!("NLGEOM-Fehler: {e}"));
            }
            Ok(nl) => {
                let unit = active_unit_system();
                let col = if nl.converged { CAD_GREEN } else { CAD_AMBER };
                ui.colored_label(
                    col,
                    format!(
                        "Konvergiert: {} ({} Newton-It.) | u_NL = {:.4} {} vs. u_lin = {:.4} {} | Versteifungsfaktor = {:.3}x | s_Cauchy = {} ({} DOFs)",
                        if nl.converged { "JA" } else { "TEILWEISE" },
                        nl.total_newton_iterations,
                        unit.display_from_mm(nl.max_displacement_mm),
                        unit.length_suffix(),
                        unit.display_from_mm(nl.linear_max_displacement_mm),
                        unit.length_suffix(),
                        nl.geometric_stiffening_ratio,
                        unit.format_stress_mpa(nl.max_cauchy_von_mises_mpa),
                        nl.dof_count
                    ),
                );
            }
        }
    }

    // Linear Eigenvalue Buckling Result Card
    if let Some(ref res) = state.buckling_out {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("Lineares Eigenwert-Beulen (K * phi = -lambda * K_G * phi)")
                .color(CAD_BLUE),
        );
        match res {
            Err(e) => {
                ui.colored_label(HAINBUCH_RED, format!("Beulanalyse-Fehler: {e}"));
            }
            Ok(b) => {
                let unit = active_unit_system();
                let col = if b.buckling_safe {
                    CAD_GREEN
                } else {
                    HAINBUCH_RED
                };
                ui.colored_label(
                    col,
                    RichText::new(format!(
                        "Kritischer Lastfaktor lambda_cr = {:.3} -> {} (Vorbeul-u = {:.5} {}, {} DOFs)",
                        b.critical_load_factor,
                        if b.buckling_safe { "BEULSICHER (> 1.0)" } else { "BEULGEFAHR (<= 1.0)" },
                        unit.display_from_mm(b.pre_buckling_max_disp_mm),
                        unit.length_suffix(),
                        b.dof_count
                    ))
                    .strong(),
                );
                egui::Grid::new("fem_buckling_grid_v81")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("Beulmode");
                        ui.strong("Lastfaktor lambda");
                        ui.end_row();
                        for (i, m) in b.modes.iter().enumerate() {
                            ui.label(format!("Mode {}", i + 1));
                            ui.label(format!("{:.4}", m.load_factor));
                            ui.end_row();
                        }
                    });
            }
        }
    }

    ui.add_space(10.0);
    ui.separator();
    draw_tolerance_scan_section(
        &mut state.tolerance_scan,
        ui,
        "fem",
        doc,
        has_solid,
        assembly_ctx,
        false,
        status_toast,
    );
    action
}

/// Reusable collapsible panel for Auto-Defeaturing, 360-degree Elastic Tolerance Scan
/// ("Angst-Toleranzen" Traffic-Light Ranking), and CalculiX `.inp` Nonlinear Contact Export.
/// Accessible from both the FEM workspace and the Assembly workspace.
#[allow(clippy::too_many_arguments)]
pub fn draw_tolerance_scan_section(
    ts: &mut ToleranceScanPanelState,
    ui: &mut egui::Ui,
    id_prefix: &str,
    doc: &PartDocument,
    has_solid: bool,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    prefer_assembly_mode: bool,
    status_toast: &mut String,
) {
    egui::CollapsingHeader::new(
        RichText::new("Toleranz-Scan (Angst-Toleranzen) & CalculiX-Export")
            .strong()
            .size(14.0)
            .color(HAINBUCH_RED),
    )
    .id_salt(format!("{id_prefix}_tol_scan_header_v12"))
    .default_open(true)
    .show(ui, |ui| {
        ui.label(
            RichText::new(
                "360-Grad Elastische Mittelung vs. Starrkoerper-Worst-Case, Doppelpassungs-Erkennung, Auto-Defeaturing & CalculiX (.inp) Export",
            )
            .small()
            .color(CAD_MUTED),
        );
        ui.add_space(4.0);

        // ------------------------------------------------------------------
        // A. Auto-Defeaturing Vorschau (non-destructive)
        // ------------------------------------------------------------------
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.strong(
                RichText::new("1. Auto-Defeaturing fuer Simulation (Vorschau, aendert CAD-Modell nicht)")
                    .color(CAD_NAVY),
            );
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut ts.defeature_cfg.suppress_engravings, "Gravuren");
                ui.checkbox(&mut ts.defeature_cfg.suppress_threads, "Gewinde");
                ui.checkbox(&mut ts.defeature_cfg.suppress_knurls, "Raendel");
                ui.label("Max. Fase/Verrundung:");
                ui.add(
                    egui::DragValue::new(&mut ts.defeature_cfg.max_chamfer_fillet_mm)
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
                    .on_hover_text(
                        "Klont das aktive Bauteil, unterdrueckt kosmetische Features und misst die Dreiecks-Reduktion",
                    )
                    .clicked()
                {
                    let (_defeatured, rep) = defeature_for_simulation(doc, &ts.defeature_cfg, true);
                    let red = rep.triangle_reduction_pct.unwrap_or(0.0);
                    *status_toast = format!(
                        "Auto-Defeaturing Vorschau: {} Features unterdrueckt | Dreiecks-Reduktion {:.1}%",
                        rep.suppressed_feature_ids.len(),
                        red
                    );
                    ts.defeature_report = Some(rep);
                }
            });
            if let Some(ref rep) = ts.defeature_report {
                let red_str = match (
                    rep.triangle_count_before,
                    rep.triangle_count_after,
                    rep.triangle_reduction_pct,
                ) {
                    (Some(b), Some(a), Some(pct)) => {
                        format!("{b} -> {a} Dreiecke ({pct:+.1}% Reduktion)")
                    }
                    _ => "nicht gemessen".to_string(),
                };
                ui.colored_label(
                    CAD_GREEN,
                    format!(
                        "Unterdrueckt: {}/{} Features (Funktions-Features geschuetzt: {}) | Mesh: {red_str}",
                        rep.suppressed_feature_ids.len(),
                        rep.original_feature_count,
                        rep.preserved_functional_features
                    ),
                );
                if !rep.suppressed_names.is_empty() {
                    ui.label(
                        RichText::new(format!(
                            "Unterdrueckte Features: {}",
                            rep.suppressed_names.join(", ")
                        ))
                        .small()
                        .color(CAD_MUTED),
                    );
                }
            }
        });

        ui.add_space(6.0);

        // ------------------------------------------------------------------
        // B. 360-Grad Elastischer Toleranz-Scan (Angst-Toleranzen)
        // ------------------------------------------------------------------
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.strong(
                    RichText::new("2. 360-Grad Elastischer Toleranz-Scan (Angst-Toleranzen)")
                        .color(CAD_NAVY),
                );
                if let Some((asm, build_opt)) = assembly_ctx {
                    ui.separator();
                    ui.colored_label(
                        CAD_BLUE,
                        RichText::new(format!(
                            "Baugruppe: {} ({} Komp.)",
                            asm.name,
                            asm.components.len()
                        ))
                        .small()
                        .strong(),
                    );
                    ui.checkbox(
                        &mut ts.auto_infer_from_assembly,
                        "Baugruppen-Geometrie nutzen",
                    );
                    if ui
                        .small_button("Aus Baugruppe ableiten")
                        .on_hover_text(
                            "Leitet Spannsegment-Masse, Werkstueck-Durchmesser, Kegellaenge & Lochkreis aus der Baugruppe ab",
                        )
                        .clicked()
                    {
                        let (inferred_lc, inferred_specs) =
                            infer_scan_params_from_assembly(asm, build_opt);
                        ts.load_case = inferred_lc;
                        ts.tol_specs = inferred_specs;
                        *status_toast = format!(
                            "Scan-Parameter aus Baugruppe '{}' abgeleitet (D={:.1} mm, {} Segmente)",
                            asm.name, ts.load_case.workpiece_dia_mm, ts.load_case.segment_count
                        );
                    }
                } else {
                    ui.separator();
                    ui.label(
                        RichText::new("Standard-Vorlage: 65 mm Spannfutter")
                            .small()
                            .color(CAD_MUTED),
                    );
                }
            });

            ui.horizontal_wrapped(|ui| {
                let mut draw_kn = ts.load_case.axial_draw_force_n / 1000.0;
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
                    ts.load_case.axial_draw_force_n = draw_kn * 1000.0;
                }
                ui.label("Drehzahl:");
                ui.add(
                    egui::DragValue::new(&mut ts.load_case.spindle_rpm)
                        .speed(100.0)
                        .range(0.0..=25_000.0)
                        .suffix(" 1/min"),
                );
                ui.label("Kegelwinkel:");
                ui.add(
                    egui::DragValue::new(&mut ts.load_case.cone_half_angle_deg)
                        .speed(0.1)
                        .range(1.0..=30.0)
                        .fixed_decimals(2)
                        .suffix(" deg"),
                );
                ui.label("Reibwert mu:");
                ui.add(
                    egui::DragValue::new(&mut ts.load_case.cone_friction_mu)
                        .speed(0.005)
                        .range(0.01..=0.45)
                        .fixed_decimals(3),
                );
            });

            ui.horizontal_wrapped(|ui| {
                ui.label("Radial-Schnittkraft:");
                ui.add(
                    egui::DragValue::new(&mut ts.load_case.radial_cutting_force_n)
                        .speed(50.0)
                        .range(0.0..=50_000.0)
                        .suffix(" N"),
                );
                ui.label("Ziel-Rundlauf:");
                ui.add(
                    egui::DragValue::new(&mut ts.load_case.target_max_runout_um)
                        .speed(0.5)
                        .range(1.0..=100.0)
                        .suffix(" um"),
                );
                ui.label("Samples:");
                ui.add(egui::Slider::new(&mut ts.sample_count, 32..=256));
                if ui
                    .button(
                        RichText::new("360-Grad Scan starten")
                            .strong()
                            .color(HAINBUCH_RED),
                    )
                    .clicked()
                {
                    let asm_name = if let Some((asm, build_opt)) = assembly_ctx {
                        if prefer_assembly_mode || ts.auto_infer_from_assembly {
                            let (inferred_lc, _) =
                                infer_scan_params_from_assembly(asm, build_opt);
                            merge_assembly_geometry_into_load_case(
                                &mut ts.load_case,
                                &inferred_lc,
                            );
                            asm.name.clone()
                        } else {
                            format!("{} (65mm Spannfutter-Vorlage)", doc.name)
                        }
                    } else {
                        format!("{} (65mm Spannfutter-Vorlage)", doc.name)
                    };
                    if ts.tol_specs.is_empty() {
                        ts.tol_specs = default_chuck_tolerance_specs();
                    }
                    let report = run_assembly_tolerance_scan(
                        &asm_name,
                        &ts.load_case,
                        &ts.tol_specs,
                        ts.sample_count,
                    );
                    *status_toast = format!(
                        "360-Grad Scan fertig: Elastisch P99 TIR {:.2} um vs. Starr {:.2} um (Gewinn {:.1}%, Sparpotenzial {:.0}%)",
                        report.elastic_p99_runout_um,
                        report.rigid_worst_case_runout_um,
                        report.elastic_averaging_gain_pct,
                        report.total_safe_cost_saving_pct
                    );
                    ts.scan_report = Some(report);
                }
            });

            if let Some(ref rep) = ts.scan_report {
                ui.add_space(6.0);

                // Alert banners: Overconstraint ("Doppelpassung") & Chip/Coolant Gap Ingress
                if rep.overconstraint_detected {
                    egui::Frame::NONE
                        .fill(Color32::from_rgb(254, 240, 240))
                        .stroke(egui::Stroke::new(1.2_f32, HAINBUCH_RED))
                        .corner_radius(egui::CornerRadius::same(4))
                        .inner_margin(egui::Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                HAINBUCH_RED,
                                RichText::new(format!(
                                    "UEBERBESTIMMUNG (DOPPELPASSUNG) ERKANNT: Aufweiten der engen Hinterfuehrung verbessert P99-Rundlauf um {:.2} um!",
                                    rep.overconstraint_relief_um
                                ))
                                .strong(),
                            );
                        });
                    ui.add_space(4.0);
                }
                if rep.chip_coolant_ingress_risk {
                    egui::Frame::NONE
                        .fill(Color32::from_rgb(255, 244, 229))
                        .stroke(egui::Stroke::new(1.2_f32, CAD_AMBER))
                        .corner_radius(egui::CornerRadius::same(4))
                        .inner_margin(egui::Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                HAINBUCH_RED,
                                RichText::new(format!(
                                    "WARNUNG SPAENE/KSS-RISIKO: Fugenklaffen {:.2} um > Grenzwert {:.1} um (Schrauben-SF {:.2}x)!",
                                    rep.max_joint_gap_opening_um,
                                    ts.load_case.max_allowed_gap_um,
                                    rep.bolt_lift_off_safety_factor
                                ))
                                .strong(),
                            );
                        });
                    ui.add_space(4.0);
                }

                // Key Metrics Summary Grid
                egui::Grid::new(format!("{id_prefix}_tol_scan_metrics_grid"))
                    .striped(true)
                    .spacing([12.0, 3.0])
                    .show(ui, |ui| {
                        ui.strong("Starr Worst-Case vs. Elastisch P99 TIR:");
                        ui.label(
                            RichText::new(format!(
                                "{:.2} um vs. {:.2} um (Ausmittel-Gewinn: {:.1}%, Mittel {:.2} um)",
                                rep.rigid_worst_case_runout_um,
                                rep.elastic_p99_runout_um,
                                rep.elastic_averaging_gain_pct,
                                rep.elastic_mean_runout_um
                            ))
                            .strong()
                            .color(CAD_BLUE),
                        );
                        ui.end_row();

                        ui.strong("Eff. Spannkraft / Fliehkraftverlust:");
                        ui.label(format!(
                            "{:.1} kN radial | Verlust: {:.2} kN ({} Samples, {})",
                            rep.effective_radial_clamping_force_n * 1e-3,
                            rep.centrifugal_loss_n * 1e-3,
                            rep.sample_count,
                            rep.assembly_name
                        ));
                        ui.end_row();

                        ui.strong("Kegel-Traganteil / Verschleiss:");
                        let bear_col = if rep.cone_edge_loading_risk {
                            HAINBUCH_RED
                        } else {
                            CAD_GREEN
                        };
                        ui.colored_label(
                            bear_col,
                            format!(
                                "{:.1}% {} | Reibarbeit: {:.0} mJ/Zyklus",
                                rep.cone_contact_bearing_pct,
                                if rep.cone_edge_loading_risk {
                                    "(WARN: Kantentragen)"
                                } else {
                                    "(OK)"
                                },
                                rep.cone_wear_work_mj_per_cycle
                            ),
                        );
                        ui.end_row();

                        ui.strong("Fugenklaffen / Schrauben-SF:");
                        let gap_col = if rep.chip_coolant_ingress_risk {
                            HAINBUCH_RED
                        } else {
                            CAD_GREEN
                        };
                        ui.colored_label(
                            gap_col,
                            format!(
                                "{:.2} um {} | Abheb-Sicherheit: {:.2}x | Sichere Kostenersparnis: {:.0}%",
                                rep.max_joint_gap_opening_um,
                                if rep.chip_coolant_ingress_risk {
                                    "[Spaene/KSS-Risiko]"
                                } else {
                                    "[Dicht OK]"
                                },
                                rep.bolt_lift_off_safety_factor,
                                rep.total_safe_cost_saving_pct
                            ),
                        );
                        ui.end_row();
                    });

                ui.add_space(6.0);
                ui.strong(
                    RichText::new("Ampel-Ranking (GRUEN / GELB / ROT) - Toleranz-Sensitivitaet:")
                        .color(CAD_NAVY),
                );
                egui::Grid::new(format!("{id_prefix}_tol_scan_ranking_grid"))
                    .striped(true)
                    .spacing([10.0, 4.0])
                    .show(ui, |ui| {
                        ui.strong("Ampel");
                        ui.strong("Toleranzparameter");
                        ui.strong("Ist -> Neu");
                        ui.strong("dTIR [um]");
                        ui.strong("Kosten");
                        ui.strong("Empfehlung (Hover: Begruendung)");
                        ui.end_row();

                        for item in &rep.items {
                            let (badge_txt, badge_col) = traffic_light_badge(item.traffic_light);
                            ui.colored_label(badge_col, RichText::new(badge_txt).strong().small());
                            ui.label(RichText::new(&item.name).small().strong())
                                .on_hover_text(&item.engineering_reason_de);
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
                            ui.label(
                                RichText::new(format!("-{:.0}%", item.estimated_cost_saving_pct))
                                    .small()
                                    .color(CAD_GREEN),
                            );
                            ui.label(RichText::new(&item.recommendation_de).small())
                                .on_hover_text(&item.engineering_reason_de);
                            ui.end_row();
                        }
                    });
            }
        });

        ui.add_space(6.0);

        // ------------------------------------------------------------------
        // C. CalculiX (.inp) Nonlinear Contact + Bolt Pretension Export
        // ------------------------------------------------------------------
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.strong(
                RichText::new("3. CalculiX (.inp) Nichtlinearer Kontakt- & Vorspannungs-Export")
                    .color(CAD_NAVY),
            );
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut ts.ccx_cfg.auto_defeature, "Auto-Defeaturing");
                ui.checkbox(
                    &mut ts.ccx_cfg.include_bolt_pretension,
                    "*PRE-TENSION SECTION",
                );
                ui.checkbox(&mut ts.ccx_cfg.include_contact_pair, "*CONTACT PAIR");
                ui.checkbox(&mut ts.ccx_cfg.include_centrifugal, "Fliehkraft (CENTRIF)");
                ui.label("Gitter:");
                ui.add(egui::Slider::new(&mut ts.ccx_cfg.grid_resolution, 4..=16));
                if ui
                    .add_enabled(
                        has_solid,
                        egui::Button::new(
                            RichText::new("CalculiX .inp exportieren...")
                                .strong()
                                .color(CAD_GREEN),
                        ),
                    )
                    .clicked()
                {
                    ts.ccx_cfg.defeature_config = ts.defeature_cfg.clone();
                    let default_fname = format!("{}_ccx.inp", doc.name);
                    if let Some(path) = rfd::FileDialog::new()
                        .set_file_name(&default_fname)
                        .add_filter("CalculiX Input Deck", &["inp"])
                        .save_file()
                    {
                        match export_calculix_inp(doc, &ts.load_case, &ts.ccx_cfg, &path) {
                            Ok(rep) => {
                                *status_toast = format!(
                                    "CalculiX .inp exportiert: {} Knoten, {} C3D4-Elemente, {} *PRE-TENSION SECTION(s) ({})",
                                    rep.node_count,
                                    rep.element_count,
                                    rep.bolt_pretension_sections,
                                    rep.output_path
                                );
                                ts.last_ccx_report = Some(rep);
                                ts.last_ccx_error = None;
                            }
                            Err(e) => {
                                let msg = format!("CalculiX .inp Export fehlgeschlagen: {e}");
                                *status_toast = msg.clone();
                                ts.last_ccx_error = Some(msg);
                            }
                        }
                    }
                }
            });
            if let Some(ref rep) = ts.last_ccx_report {
                ui.colored_label(
                    CAD_GREEN,
                    RichText::new(format!(
                        "OK: {} | {} Knoten, {} C3D4-Elemente, {} *PRE-TENSION SECTION(s) | Mesher: {} ({:.1} KB)",
                        rep.output_path,
                        rep.node_count,
                        rep.element_count,
                        rep.bolt_pretension_sections,
                        rep.mesher_used,
                        rep.file_size_bytes as f64 / 1024.0
                    ))
                    .small(),
                );
            }
            if let Some(ref err) = ts.last_ccx_error {
                ui.colored_label(HAINBUCH_RED, RichText::new(err).small());
            }
        });
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn tolerance_scan_badges_merge_and_headless_ui_smoke() {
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
        // Preserves user's load/speed/target while taking assembly geometry
        assert!((user_lc.axial_draw_force_n - 55_000.0).abs() < 1e-9);
        assert!((user_lc.spindle_rpm - 8_000.0).abs() < 1e-9);
        assert!((user_lc.target_max_runout_um - 6.0).abs() < 1e-9);
        assert_eq!(user_lc.segment_count, 6);
        assert!((user_lc.workpiece_dia_mm - 52.0).abs() < 1e-9);
        assert!((user_lc.cone_contact_length_mm - 48.0).abs() < 1e-9);

        let doc = PartDocument::sample_hainbuch_flange();
        let mut ts = ToleranceScanPanelState::default();
        let (_def, def_rep) = defeature_for_simulation(&doc, &ts.defeature_cfg, false);
        ts.defeature_report = Some(def_rep);
        ts.scan_report = Some(run_assembly_tolerance_scan(
            "TestChuck",
            &ts.load_case,
            &ts.tol_specs,
            64,
        ));

        let ctx = egui::Context::default();
        let mut toast = String::new();
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                draw_tolerance_scan_section(
                    &mut ts, ui, "test", &doc, true, None, false, &mut toast,
                );
            });
        });
    }
}
