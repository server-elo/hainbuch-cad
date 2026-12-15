//! Floating CAD Dialogs: Measure Inspector, Mass Properties, View Orientation (Space),
//! and Crash-Recovery startup dialog.

use crate::document::DocumentController;
use crate::ui::theme::{CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED};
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
    SaveAndClose,
    DiscardAndClose,
}

#[allow(clippy::too_many_arguments)]
pub fn draw_dialogs(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    camera: &mut OrbitCamera,
    new_view_name: &mut String,
    tool: ViewportTool,
    measure_picks: &mut Vec<MeasurePick>,
    show_mass_modal: &mut bool,
    show_view_popup: &mut bool,
    show_shortcuts_modal: &mut bool,
    show_about_modal: &mut bool,
    show_recovery_prompt: &mut bool,
    show_unsaved_close_confirm: &mut bool,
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
                            RichText::new(format!("{}. {} - {}", i + 1, pick.label, pick.extra))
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
        egui::Window::new("Ausrichtung & Gespeicherte Ansichten (Leertaste)")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.horizontal_wrapped(|ui| {
                    for (lbl, v) in [
                        ("Vorne (1)", StandardView::Front),
                        ("Hinten (2)", StandardView::Back),
                        ("Oben (3)", StandardView::Top),
                        ("Unten (4)", StandardView::Bottom),
                        ("Rechts (5)", StandardView::Right),
                        ("Links (6)", StandardView::Left),
                        ("Isometrisch (7)", StandardView::Isometric),
                    ] {
                        if ui.button(lbl).clicked() {
                            camera.transition_to_standard_view(v);
                            *show_view_popup = false;
                        }
                    }
                });
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Projektion:");
                    if ui
                        .button(format!("{} (Taste O)", camera.projection.short_label()))
                        .clicked()
                    {
                        camera.projection = camera.projection.toggle();
                    }
                    if ui.button("Auf Modell einpassen (F)").clicked() {
                        camera.fit_bbox(ctrl.mass_props.bbox_min, ctrl.mass_props.bbox_max);
                        *show_view_popup = false;
                    }
                });
                ui.separator();
                ui.label(
                    RichText::new("Gespeicherte Ansichten (werden in .hcad/.hcproj gesichert):")
                        .strong()
                        .small(),
                );
                ui.horizontal(|ui| {
                    ui.add(
                        egui::TextEdit::singleline(new_view_name)
                            .desired_width(140.0)
                            .hint_text("Ansichtsname..."),
                    );
                    if ui.button("+ Speichern").clicked() {
                        let name = if new_view_name.trim().is_empty() {
                            format!("Ansicht {}", ctrl.doc.saved_views.len() + 1)
                        } else {
                            new_view_name.trim().to_string()
                        };
                        ctrl.push_undo_atomic();
                        ctrl.doc.saved_views.push(camera.save_view(name));
                        ctrl.dirty = true;
                        new_view_name.clear();
                    }
                });
                let mut remove_idx: Option<usize> = None;
                for (i, sv) in ctrl.doc.saved_views.iter().enumerate() {
                    let proj = if sv.orthographic { "Ortho" } else { "Persp" };
                    ui.horizontal(|ui| {
                        if ui.button(format!("{} [{proj}]", sv.name)).clicked() {
                            camera.transition_to_saved_view(sv);
                            *show_view_popup = false;
                        }
                        if ui.small_button("X").clicked() {
                            remove_idx = Some(i);
                        }
                    });
                }
                if let Some(ri) = remove_idx {
                    ctrl.push_undo_atomic();
                    ctrl.doc.saved_views.remove(ri);
                    ctrl.dirty = true;
                }
            });
        *show_view_popup &= open;
    }

    if *show_shortcuts_modal {
        let mut open = *show_shortcuts_modal;
        egui::Window::new("Tastenkuerzel & Maussteuerung")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.label(RichText::new("3D-Navigation (SOLIDWORKS & Trackpad)").strong().color(CAD_NAVY));
                ui.label("- Mittlere Maustaste (oder Linksklick) ziehen: Drehen (Orbit)");
                ui.label("- Shift + Mittlere / Linke oder Rechte Maustaste ziehen: Verschieben (Pan)");
                ui.label("- Mausrad / 2-Finger-Scrollen / Trackpad-Pinch: Zoomen");
                ui.label("- Alt + Linksklick ziehen (oder 'Rahmen'): Fenster-/Kreuzungsauswahl");
                ui.separator();
                ui.label(RichText::new("Tastenkuerzel").strong().color(CAD_NAVY));
                ui.label("- 1 .. 6: Standardansichten (Vorne, Hinten, Oben, Unten, Rechts, Links)");
                ui.label("- 7: Isometrische Ansicht   |   Leertaste: Ausrichtungs-Dialog");
                ui.label("- F: Auf Modell einpassen   |   O: Perspektive / Orthografisch");
                ui.label("- P: Drehpunkt auf Auswahl  |   E: Nur Ebenen auswaehlen");
                ui.label("- Ctrl+Z / Ctrl+Y: Rueckgaengig / Wiederholen");
                ui.label("- Ctrl+S: Speichern         |   Ctrl+B: Neu aufbauen");
                ui.label("- Esc: Befehl abbrechen / Auswahl aufheben");
            });
        *show_shortcuts_modal = open;
    }

    if *show_about_modal {
        let mut open = *show_about_modal;
        egui::Window::new("Ueber Hainbuch CAD")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.label(
                    RichText::new("HAINBUCH CAD 4.1")
                        .strong()
                        .size(16.0)
                        .color(HAINBUCH_RED),
                );
                ui.label("Parametrischer 3D-B-Rep CAD/FEM/CAM Desktop-Arbeitsplatz");
                ui.separator();
                ui.label(RichText::new("Kernel: OpenCASCADE Technology (OCCT) + wgpu 3D").small().color(CAD_MUTED));
                ui.label(RichText::new("Einheiten: MMGS (Millimeter, Gramm, Sekunde)").small().color(CAD_MUTED));
                ui.label(RichText::new("Dateiformate: .hcad, .hcproj (SHA-256), STEP, STL, IGES").small().color(CAD_MUTED));
            });
        *show_about_modal = open;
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
                        .button(RichText::new("Wiederherstellen").strong().color(CAD_GREEN))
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

    if *show_unsaved_close_confirm {
        egui::Window::new("Ungespeicherte Aenderungen")
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.label(format!(
                    "Das Bauteil '{}' enthaelt ungespeicherte Aenderungen. Moechten Sie vor dem Beenden speichern?",
                    ctrl.doc.name
                ));
                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    if ui
                        .button(RichText::new("Speichern & Beenden").strong().color(CAD_GREEN))
                        .clicked()
                    {
                        *show_unsaved_close_confirm = false;
                        action = DialogAction::SaveAndClose;
                    }
                    if ui
                        .button(RichText::new("Ohne Speichern beenden").color(HAINBUCH_RED))
                        .clicked()
                    {
                        *show_unsaved_close_confirm = false;
                        action = DialogAction::DiscardAndClose;
                    }
                    if ui.button("Abbrechen").clicked() {
                        *show_unsaved_close_confirm = false;
                    }
                });
            });
    }

    action
}
