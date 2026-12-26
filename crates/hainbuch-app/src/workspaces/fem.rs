//! Structural 3D FEM Simulation Workspace (Conformal Tet4 Gmsh / Voxel Hex8 + Mesh Convergence)
//! with 3D Viewport Face-Selection Binding for Fixed & Load Boundary Conditions.

use crate::ui::i18n::{active_unit_system, t};
use crate::ui::theme::{
    CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, HAINBUCH_RED, SW_BORDER, SW_SURFACE_WHITE,
};
use crate::viewport::SelectionEngine;
use egui::{CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::fem::{
    find_gmsh_binary, AdaptiveConvergenceReport, BoundaryReference, BoundarySide,
    ConvergenceVerdict, FemConfig, FemMesherKind, FemResult, FemStatus, MeshConvergenceReport,
    ModalAnalysisResult,
};
use hainbuch_core::fem_physics::{
    BucklingAnalysisResult, ElastoplasticResult, NlgeomResult, ThermalAnalysisResult,
    ThermoMechanicalResult,
};
use hainbuch_core::tnp::TnpRegistry;
use hainbuch_core::PartDocument;
use hainbuch_kernel::RenderMesh;
use std::sync::Arc;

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
    RunAdaptiveConvergence,
    RunModal,
    RunThermal,
    RunThermoMechanical,
    RunElastoplastic,
    RunNlgeom,
    RunBuckling,
    CancelWorker,
    OpenHeatmapIn3D,
    OpenCalculixLab,
}

pub struct FemWorkspaceState {
    pub physics_mode: FemPhysicsMode,
    pub fem_cfg: FemConfig,
    pub fem_out: Option<FemResult>,
    pub fem_conv: Option<MeshConvergenceReport>,
    pub adaptive_conv: Option<AdaptiveConvergenceReport>,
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
    gmsh_cached: Option<bool>,
}

impl Default for FemWorkspaceState {
    fn default() -> Self {
        Self {
            physics_mode: FemPhysicsMode::Static,
            fem_cfg: FemConfig::default(),
            fem_out: None,
            fem_conv: None,
            adaptive_conv: None,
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
        self.adaptive_conv = None;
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
    tnp_registry: &TnpRegistry,
    selection: &SelectionEngine,
    worker_busy: bool,
    worker_label: Option<&str>,
    worker_progress: f32,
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
                let picked = if sel_faces.is_empty() {
                    vec![fmeta.id]
                } else {
                    sel_faces.clone()
                };
                state.fem_cfg.fixed_face_ids = picked.clone();
                state.fem_cfg.fixed_refs = picked
                    .iter()
                    .filter_map(|&fid| {
                        BoundaryReference::capture_from_mesh(fid, mesh, Some(tnp_registry))
                    })
                    .collect();
                *status_toast = format!(
                    "FEM B-Rep Lager-Flaechen {:?} TNP-persistent gebunden ({} Refs)",
                    state.fem_cfg.fixed_face_ids,
                    state.fem_cfg.fixed_refs.len()
                );
            }
            if ui.small_button("Als Last-Flaeche(n) binden").clicked() {
                state.fem_cfg.load_side = mapped;
                let picked = if sel_faces.is_empty() {
                    vec![fmeta.id]
                } else {
                    sel_faces.clone()
                };
                state.fem_cfg.load_face_ids = picked.clone();
                state.fem_cfg.load_refs = picked
                    .iter()
                    .filter_map(|&fid| {
                        BoundaryReference::capture_from_mesh(fid, mesh, Some(tnp_registry))
                    })
                    .collect();
                *status_toast = format!(
                    "FEM B-Rep Last-Flaechen {:?} TNP-persistent gebunden ({} Refs)",
                    state.fem_cfg.load_face_ids,
                    state.fem_cfg.load_refs.len()
                );
            }
        });
    }
    if !state.fem_cfg.fixed_face_ids.is_empty()
        || !state.fem_cfg.load_face_ids.is_empty()
        || !state.fem_cfg.fixed_refs.is_empty()
        || !state.fem_cfg.load_refs.is_empty()
    {
        ui.horizontal_wrapped(|ui| {
            let tnp_tag =
                if !state.fem_cfg.fixed_refs.is_empty() || !state.fem_cfg.load_refs.is_empty() {
                    " [TNP-persistent]"
                } else {
                    ""
                };
            ui.label(
                RichText::new(format!(
                    "B-Rep Randbedingungen aktiv{tnp_tag}: Lager={:?} | Last={:?}",
                    state.fem_cfg.fixed_face_ids, state.fem_cfg.load_face_ids
                ))
                .small()
                .color(CAD_GREEN),
            );
            if ui.small_button("B-Rep-Flaechen leeren").clicked() {
                state.fem_cfg.fixed_face_ids.clear();
                state.fem_cfg.load_face_ids.clear();
                state.fem_cfg.fixed_refs.clear();
                state.fem_cfg.load_refs.clear();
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
        if worker_busy
            && ui
                .button(format!("Abbrechen ({:.0}%)", worker_progress * 100.0))
                .clicked()
        {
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
                egui::Button::new("Adaptive Konvergenz (Auto)"),
            )
            .on_hover_text(
                "Verfeinert automatisch bis Verschiebung, Dehnenergie & Spannung konvergieren und erkennt Spannungssingularitaeten",
            )
            .clicked()
        {
            action = FemAction::RunAdaptiveConvergence;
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
                        "{} Elemente, {} Knoten, {} DOFs, {} PCG-It. (Meshing {:.1} ms | Solve {:.1} ms | Gesamt {:.1} ms) | Fallback-V: {}",
                        r.num_elements,
                        r.num_nodes,
                        r.num_dofs,
                        r.cg_iterations,
                        r.meshing_ms,
                        r.solve_ms,
                        r.elapsed_ms,
                        r.fallback_vertex_count
                    ));
                    ui.end_row();
                    ui.strong("Numerik (6-DOF Gleichgewicht):");
                    let num_ver = r.verify_numerical_invariants();
                    let eq_col = if num_ver.valid { CAD_GREEN } else { HAINBUCH_RED };
                    ui.colored_label(
                        eq_col,
                        format!(
                            "Reaktion ({}, {}, {}) | Kraft {:.2e} | Moment {:.2e}",
                            unit.format_force_n(r.reaction_force_n[0]),
                            unit.format_force_n(r.reaction_force_n[1]),
                            unit.format_force_n(r.reaction_force_n[2]),
                            r.equilibrium_error_rel,
                            r.moment_equilibrium_error_rel,
                        ),
                    );
                    ui.end_row();
                    ui.strong("Integritaet / Bindung (Saeule 1):");
                    let integ = r.verify_integrity_detailed();
                    let integ_col = if integ.valid && integ.document_bound {
                        CAD_GREEN
                    } else if integ.valid {
                        CAD_AMBER
                    } else {
                        HAINBUCH_RED
                    };
                    ui.colored_label(
                        integ_col,
                        if integ.valid && integ.document_bound {
                            format!("Schema v{} integer & Pre-Solve dokumentgebunden", integ.schema_version)
                        } else if integ.valid {
                            format!("Schema v{} integer (ohne Dokumentbindung / abweichender Werkstoff)", integ.schema_version)
                        } else {
                            "FEHLGESCHLAGEN (ungueltiges oder veraltetes Zertifikat)".into()
                        },
                    );
                    ui.end_row();
                    ui.strong("Physische Validierung (Saeule 3):");
                    ui.colored_label(
                        CAD_MUTED,
                        "Nicht durchgefuehrt (Software-FEM ersetzt keinen kalibrierten Pruefstand)",
                    );
                    ui.end_row();
                });
        }
        for w in &r.warnings {
            ui.colored_label(CAD_AMBER, format!("Hinweis: {w}"));
        }
    }

    if let Some(ref arep) = state.adaptive_conv {
        let (badge, col) = match arep.verdict {
            ConvergenceVerdict::Converged => ("ADAPTIVE KONVERGENZ: KONVERGIERT", CAD_GREEN),
            ConvergenceVerdict::StressSingularityDetected => (
                "ADAPTIVE KONVERGENZ: SPANNUNGSSINGULARITAET ERKANNT",
                CAD_AMBER,
            ),
            ConvergenceVerdict::BudgetExhausted => {
                ("ADAPTIVE KONVERGENZ: BUDGET ERREICHT", CAD_AMBER)
            }
            ConvergenceVerdict::NotVerified => ("ADAPTIVE KONVERGENZ: NOT_VERIFIED", CAD_AMBER),
            ConvergenceVerdict::Cancelled => ("ADAPTIVE KONVERGENZ: ABGEBROCHEN", CAD_MUTED),
            ConvergenceVerdict::Failed => ("ADAPTIVE KONVERGENZ: FEHLER", HAINBUCH_RED),
        };
        ui.add_space(4.0);
        ui.colored_label(col, RichText::new(badge).strong());
        ui.label(RichText::new(&arep.summary_de).small());
        if let Some(ref gci) = arep.discretization_estimate {
            ui.label(
                RichText::new(format!(
                    "Richardson/GCI: u_ext={:.4} mm (GCI={:.2}%, p={:.2}, {:?}) | E_ext={:.3} mJ (GCI={:.2}%, p={:.2}, {:?})",
                    gci.extrapolated_displacement_mm,
                    gci.gci_disp_fine_pct,
                    gci.observed_order_disp,
                    gci.disp_status,
                    gci.extrapolated_strain_energy_mj,
                    gci.gci_energy_fine_pct,
                    gci.observed_order_energy,
                    gci.energy_status
                ))
                .small()
                .color(CAD_MUTED),
            );
            let res_txt = gci
                .richardson_residual_disp
                .map(|r| format!(" | Residuum={r:.2e}"))
                .unwrap_or_default();
            let asym_col = if gci.asymptotic_range_verified {
                CAD_GREEN
            } else {
                CAD_AMBER
            };
            ui.colored_label(
                asym_col,
                RichText::new(format!(
                    "Asymptotik: {} | Verfeinerung r12={:.2}, r23={:.2} ({}){res_txt}",
                    if gci.asymptotic_range_verified {
                        "VERIFIZIERT"
                    } else {
                        "NICHT ASYMPTOTISCH"
                    },
                    gci.r12,
                    gci.r23,
                    gci.refinement_ratio_source
                ))
                .small(),
            );
        }
        for w in &arep.warnings {
            ui.colored_label(CAD_AMBER, RichText::new(w).small());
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
    Frame::NONE
        .fill(SW_SURFACE_WHITE)
        .stroke(Stroke::new(1.0_f32, SW_BORDER))
        .corner_radius(CornerRadius::same(5))
        .inner_margin(Margin::symmetric(10, 6))
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new("Fuer 360-Grad Angst-Toleranzen & CalculiX ccx:")
                        .small()
                        .color(CAD_MUTED),
                );
                if ui
                    .button(
                        RichText::new("CalculiX-Lab oeffnen ->")
                            .strong()
                            .color(HAINBUCH_RED),
                    )
                    .clicked()
                {
                    action = FemAction::OpenCalculixLab;
                }
            });
        });
    action
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fem_workspace_headless_smoke_is_decluttered() {
        let doc = PartDocument::sample_hainbuch_flange();
        let mut state = FemWorkspaceState::default();
        let mesh = RenderMesh::default();
        let sel = SelectionEngine::default();
        let ctx = egui::Context::default();
        let tnp = TnpRegistry::default();
        let mut toast = String::new();
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let act = ui_fem(
                    &mut state, ui, &doc, true, &mesh, &tnp, &sel, false, None, 0.0, &mut toast,
                );
                assert_eq!(act, FemAction::None);
            });
        });
    }
}
