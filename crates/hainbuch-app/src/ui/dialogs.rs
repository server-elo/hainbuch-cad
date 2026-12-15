//! Floating CAD Dialogs: Measure Inspector, Mass Properties, View Orientation (Space),
//! and Crash-Recovery startup dialog.

use crate::document::DocumentController;
use crate::ui::theme::{CAD_BLUE, CAD_GREEN, HAINBUCH_RED};
use crate::ui::ViewportTool;
use crate::viewport::{OrbitCamera, StandardView};
use egui::{RichText, Vec2};
use glam::Vec3;

#[derive(Debug, Clone)]
pub struct MeasurePick {
    pub label: String,
    pub point: Vec3,
    pub extra: String,
}

pub enum DialogAction {
    None,
    RecoverAutosave,
    DiscardAutosave,
}

#[allow(clippy::too_many_arguments)]
pub fn draw_dialogs(
    ctx: &egui::Context,
    ctrl: &DocumentController,
    camera: &mut OrbitCamera,
    tool: ViewportTool,
    measure_picks: &mut Vec<MeasurePick>,
    show_mass_modal: &mut bool,
    show_view_popup: &mut bool,
    show_recovery_prompt: &mut bool,
) -> DialogAction {
    let mut action = DialogAction::None;

    if tool == ViewportTool::Measure {
        egui::Window::new("Messen (MMGS)")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::LEFT_BOTTOM, Vec2::new(305.0, -38.0))
            .show(ctx, |ui| {
                if measure_picks.is_empty() {
                    ui.label("Klicke 1 oder 2 Flaechen/Kanten im 3D-Viewport.");
                } else {
                    for (i, pick) in measure_picks.iter().enumerate() {
                        ui.label(
                            RichText::new(format!("{}. {} — {}", i + 1, pick.label, pick.extra))
                                .strong(),
                        );
                    }
                    if measure_picks.len() == 2 {
                        let a = measure_picks[0].point;
                        let b = measure_picks[1].point;
                        let delta = b - a;
                        ui.separator();
                        ui.label(
                            RichText::new(format!("Abstand: {:.3} mm", delta.length()))
                                .size(15.0)
                                .strong()
                                .color(CAD_BLUE),
                        );
                        ui.label(format!(
                            "dX: {:.2} mm   dY: {:.2} mm   dZ: {:.2} mm",
                            delta.x.abs(),
                            delta.y.abs(),
                            delta.z.abs()
                        ));
                    }
                    if ui.small_button("Zuruecksetzen").clicked() {
                        measure_picks.clear();
                    }
                }
            });
    }

    if *show_mass_modal {
        let mut open = *show_mass_modal;
        egui::Window::new("Masseneigenschaften")
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                let mp = ctrl.mass_props;
                ui.label(RichText::new(ctrl.doc.material.name()).strong());
                ui.separator();
                ui.label(format!(
                    "Masse: {:.2} g ({:.4} kg)",
                    ctrl.mass_grams,
                    ctrl.mass_grams / 1000.0
                ));
                ui.label(format!(
                    "Volumen: {:.2} mm³ ({:.2} cm³)",
                    mp.volume_mm3,
                    mp.volume_mm3 / 1000.0
                ));
                ui.label(format!("Oberflaeche: {:.2} mm²", mp.surface_area_mm2));
                ui.label(format!(
                    "Schwerpunkt: ({:.2}, {:.2}, {:.2}) mm",
                    mp.center_of_mass[0], mp.center_of_mass[1], mp.center_of_mass[2]
                ));
                ui.label(format!(
                    "Huellquader: {:.1} × {:.1} × {:.1} mm",
                    mp.bbox_max[0] - mp.bbox_min[0],
                    mp.bbox_max[1] - mp.bbox_min[1],
                    mp.bbox_max[2] - mp.bbox_min[2],
                ));
                ui.label(format!(
                    "Topologie: {} Koerper, {} Flaechen, {} Kanten",
                    mp.num_solids, mp.num_faces, mp.num_edges
                ));
            });
        *show_mass_modal = open;
    }

    if *show_view_popup {
        let mut open = *show_view_popup;
        egui::Window::new("Ausrichtung (Leertaste)")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    for (lbl, v) in [
                        ("Vorne", StandardView::Front),
                        ("Hinten", StandardView::Back),
                        ("Oben", StandardView::Top),
                        ("Unten", StandardView::Bottom),
                        ("Links", StandardView::Left),
                        ("Rechts", StandardView::Right),
                        ("Isometrisch", StandardView::Isometric),
                    ] {
                        if ui.button(lbl).clicked() {
                            camera.set_standard_view(v);
                            *show_view_popup = false;
                        }
                    }
                });
            });
        *show_view_popup &= open;
    }

    if *show_recovery_prompt {
        egui::Window::new("Crash-Recovery (Automatische Sicherung gefunden)")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.label("Es wurde eine automatische Sicherungsdatei aus einer frueheren Sitzung gefunden.");
                ui.add_space(6.0);
                ui.horizontal(|ui| {
                    if ui
                        .button(RichText::new("✓ Wiederherstellen").strong().color(CAD_GREEN))
                        .clicked()
                    {
                        *show_recovery_prompt = false;
                        action = DialogAction::RecoverAutosave;
                    }
                    if ui
                        .button(RichText::new("Verwerfen").color(HAINBUCH_RED))
                        .clicked()
                    {
                        *show_recovery_prompt = false;
                        action = DialogAction::DiscardAutosave;
                    }
                });
            });
    }

    action
}
