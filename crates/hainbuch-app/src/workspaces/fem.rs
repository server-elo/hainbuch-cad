//! Structural 3D FEM Simulation Workspace (Conformal Tet4 Gmsh / Voxel Hex8 + Mesh Convergence)
//! with 3D Viewport Face-Selection Binding for Fixed & Load Boundary Conditions.

use crate::ui::theme::{CAD_AMBER, CAD_BLUE, CAD_GREEN, HAINBUCH_RED};
use crate::viewport::SelectionEngine;
use egui::RichText;
use hainbuch_core::fem::{
    find_gmsh_binary, BoundarySide, FemConfig, FemMesherKind, FemResult, FemStatus,
    MeshConvergenceReport, ModalAnalysisResult,
};
use hainbuch_core::PartDocument;
use hainbuch_kernel::RenderMesh;
use std::sync::Arc;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FemAction {
    None,
    RunAnalysis,
    RunConvergence,
    RunModal,
    OpenHeatmapIn3D,
}

#[derive(Default)]
pub struct FemWorkspaceState {
    pub fem_cfg: FemConfig,
    pub fem_out: Option<FemResult>,
    pub fem_conv: Option<MeshConvergenceReport>,
    pub modal_out: Option<ModalAnalysisResult>,
    pub selected_modal_mode: usize,
    pub show_modal_in_3d: bool,
    pub show_3d_heatmap: bool,
    pub cached_vertex_stress: Option<Arc<Vec<f32>>>,
    pub cached_overlay_max: f32,
    pub overlay_revision: u64,
}

impl FemWorkspaceState {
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
    selection: &SelectionEngine,
    worker_busy: bool,
    worker_label: Option<&str>,
    status_toast: &mut String,
) -> FemAction {
    let mut action = FemAction::None;
    ui.heading(
        RichText::new("Struktur-Simulation (3D FEM: Conformal Tet10/Tet4 Gmsh / Voxel Hex8)")
            .color(HAINBUCH_RED),
    );
    ui.colored_label(
        CAD_AMBER,
        RichText::new(
            "Hinweis (Solver-Grenzen): Linear-elastische Statik (kleine Verformungen, isotrop). Keine nichtlinearen Kontakte oder Schraubenvorspannungen - Ergebnisse vor Sicherheitsfreigabe extern pruefen.",
        )
        .small(),
    );
    state.fem_cfg.material = doc.material;
    let gmsh_found = find_gmsh_binary().is_some();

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
        ui.add(
            egui::DragValue::new(&mut state.fem_cfg.force_n[0])
                .prefix("Fx ")
                .suffix(" N")
                .speed(50.0),
        );
        ui.add(
            egui::DragValue::new(&mut state.fem_cfg.force_n[1])
                .prefix("Fy ")
                .suffix(" N")
                .speed(50.0),
        );
        ui.add(
            egui::DragValue::new(&mut state.fem_cfg.force_n[2])
                .prefix("Fz ")
                .suffix(" N")
                .speed(50.0),
        );
    });

    ui.horizontal_wrapped(|ui| {
        if ui
            .add_enabled(
                has_solid && !worker_busy,
                egui::Button::new("FEM-Analyse starten"),
            )
            .clicked()
        {
            action = FemAction::RunAnalysis;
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
            egui::Grid::new("fem_res_grid_v3")
                .striped(true)
                .show(ui, |ui| {
                    ui.strong("Vernetzer:");
                    ui.label(&r.mesher_used);
                    ui.end_row();
                    ui.strong("Max. Von-Mises-Spannung:");
                    ui.label(format!(
                        "{:.2} MPa (Streckgrenze: {:.0} MPa)",
                        r.max_von_mises_mpa, r.yield_strength_mpa
                    ));
                    ui.end_row();
                    ui.strong("Max. Verformung:");
                    ui.label(format!("{:.5} mm", r.max_displacement_mm));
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
                        "Reaktion ({:.1}, {:.1}, {:.1}) N | rel. Fehler {:.2e}",
                        r.reaction_force_n[0],
                        r.reaction_force_n[1],
                        r.reaction_force_n[2],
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
                for l in &c.levels {
                    ui.label(format!("{}", l.grid_resolution));
                    ui.label(format!("{}", l.num_elements));
                    ui.label(format!("{}", l.num_dofs));
                    ui.label(format!("{:.2} MPa", l.max_von_mises_mpa));
                    ui.label(format!("{:.5} mm", l.max_displacement_mm));
                    ui.label(format!("{:.2}x", l.min_safety_factor));
                    ui.end_row();
                }
            });
    }
    action
}
