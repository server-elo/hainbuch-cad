//! Floating CAD Dialogs: Measure Inspector, Mass Properties, View Orientation (Space),
//! and Crash-Recovery startup dialog.

use crate::document::DocumentController;
use crate::ui::i18n::{active_unit_system, t};
use crate::ui::theme::{CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED};
use crate::ui::ViewportTool;
use crate::viewport::{OrbitCamera, StandardView};
use egui::{RichText, Vec2};
use glam::Vec3;
use hainbuch_core::featureworks::{recognize_brep_features, FeatureWorksReport};
use hainbuch_core::library::builtin_library;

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
    HighlightFace(u32),
    InsertLibraryItem(String),
    RunDeepHeal,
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
    show_profiler_modal: &mut bool,
    show_featureworks_modal: &mut bool,
    featureworks_report: &mut Option<FeatureWorksReport>,
    show_library_modal: &mut bool,
    show_view_popup: &mut bool,
    show_shortcuts_modal: &mut bool,
    show_about_modal: &mut bool,
    show_recovery_prompt: &mut bool,
    show_unsaved_close_confirm: &mut bool,
) -> DialogAction {
    let mut action = DialogAction::None;

    let unit = active_unit_system();
    if tool == ViewportTool::Measure {
        egui::Window::new(format!(
            "{} ({})",
            t("Messen", "Measure"),
            unit.short_code()
        ))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::LEFT_BOTTOM, Vec2::new(305.0, -38.0))
        .show(ctx, |ui| {
            if measure_picks.is_empty() {
                ui.label(t(
                    "Klicke 1 oder 2 Flaechen/Kanten im 3D-Viewport.",
                    "Click 1 or 2 faces/edges in the 3D viewport.",
                ));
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
                        RichText::new(format!(
                            "{}: {}",
                            t("Abstand", "Distance"),
                            unit.format_length(delta.length() as f64)
                        ))
                        .size(15.0)
                        .strong()
                        .color(CAD_BLUE),
                    );
                    ui.label(format!(
                        "dX: {}   dY: {}   dZ: {}",
                        unit.format_length(delta.x.abs() as f64),
                        unit.format_length(delta.y.abs() as f64),
                        unit.format_length(delta.z.abs() as f64)
                    ));
                }
                if ui.small_button(t("Zuruecksetzen", "Reset")).clicked() {
                    measure_picks.clear();
                }
            }
        });
    }

    if *show_mass_modal {
        let mut open = *show_mass_modal;
        egui::Window::new(t("Masseneigenschaften", "Mass Properties"))
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                let mp = ctrl.mass_props;
                ui.label(RichText::new(ctrl.doc.material.name()).strong());
                ui.separator();
                ui.label(format!(
                    "{}: {}",
                    t("Masse", "Mass"),
                    unit.format_mass_grams(ctrl.mass_grams)
                ));
                ui.label(format!(
                    "{}: {}",
                    t("Volumen", "Volume"),
                    unit.format_volume_mm3(mp.volume_mm3)
                ));
                ui.label(format!(
                    "{}: {}",
                    t("Oberflaeche", "Surface Area"),
                    unit.format_area_mm2(mp.surface_area_mm2)
                ));
                ui.label(format!(
                    "{}: ({}, {}, {})",
                    t("Schwerpunkt", "Center of Mass"),
                    unit.format_length(mp.center_of_mass[0]),
                    unit.format_length(mp.center_of_mass[1]),
                    unit.format_length(mp.center_of_mass[2])
                ));
                ui.label(format!(
                    "{}: {} × {} × {}",
                    t("Huellquader", "Bounding Box"),
                    unit.format_length(mp.bbox_max[0] - mp.bbox_min[0]),
                    unit.format_length(mp.bbox_max[1] - mp.bbox_min[1]),
                    unit.format_length(mp.bbox_max[2] - mp.bbox_min[2]),
                ));
                ui.label(format!(
                    "Topologie: {} Koerper, {} Flaechen, {} Kanten",
                    mp.num_solids, mp.num_faces, mp.num_edges
                ));
            });
        *show_mass_modal = open;
    }

    if *show_profiler_modal {
        let mut open = *show_profiler_modal;
        egui::Window::new("Leistungsbewertung (Feature-Rebuild-Profiler)")
            .open(&mut open)
            .default_width(490.0)
            .resizable(true)
            .show(ctx, |ui| {
                let total_ms = ctrl.rebuild_ms;
                let cached_cnt = ctrl.feature_timings.iter().filter(|t| t.from_cache).count();
                let live_cnt = ctrl.feature_timings.len().saturating_sub(cached_cnt);
                ui.horizontal(|ui| {
                    ui.label(
                        RichText::new(format!("Gesamtaufbauzeit: {total_ms:.2} ms"))
                            .strong()
                            .color(CAD_NAVY),
                    );
                    ui.separator();
                    ui.label(
                        RichText::new(format!(
                            "{} Features ({live_cnt} neu, {cached_cnt} Cache)",
                            ctrl.feature_timings.len()
                        ))
                        .small()
                        .color(CAD_MUTED),
                    );
                });
                ui.separator();

                if ctrl.feature_timings.is_empty() {
                    ui.label(RichText::new("Keine Feature-Zeitdaten vorhanden.").color(CAD_MUTED));
                } else {
                    let max_ms = ctrl
                        .feature_timings
                        .iter()
                        .map(|t| t.elapsed_ms)
                        .fold(0.1_f64, f64::max);
                    egui::ScrollArea::vertical()
                        .max_height(320.0)
                        .show(ui, |ui| {
                            egui::Grid::new("profiler_timings_grid")
                                .striped(true)
                                .spacing([8.0, 4.0])
                                .show(ui, |ui| {
                                    ui.strong("Feature");
                                    ui.strong("Zeitanteil");
                                    ui.strong("Dauer");
                                    ui.strong("Status");
                                    ui.strong("Topologie");
                                    ui.end_row();
                                    for ft in &ctrl.feature_timings {
                                        ui.label(format!("[{}] {}", ft.icon, ft.name));
                                        let frac = (ft.elapsed_ms / max_ms).clamp(0.0, 1.0) as f32;
                                        ui.add(
                                            egui::ProgressBar::new(frac)
                                                .desired_width(120.0)
                                                .desired_height(12.0),
                                        );
                                        ui.label(format!("{:.2} ms", ft.elapsed_ms));
                                        if ft.from_cache {
                                            ui.colored_label(CAD_GREEN, "[Cache]");
                                        } else {
                                            ui.colored_label(CAD_BLUE, "Live");
                                        }
                                        ui.label(
                                            RichText::new(format!(
                                                "{} Fl. / {} K.",
                                                ft.face_count, ft.edge_count
                                            ))
                                            .small()
                                            .color(CAD_MUTED),
                                        );
                                        ui.end_row();
                                    }
                                });
                        });
                }
            });
        *show_profiler_modal = open;
    }

    if *show_featureworks_modal {
        let mut open = *show_featureworks_modal;
        // Auto-populate FeatureWorks report on first open when a solid is available
        if featureworks_report.is_none() {
            if let Some(ref solid) = ctrl.solid {
                *featureworks_report = Some(recognize_brep_features(
                    solid,
                    &ctrl.mesh,
                    &ctrl.detected_threads,
                ));
            }
        }
        egui::Window::new("Hainbuch CAD Geometriepruefung & Feature-Erkennung")
            .open(&mut open)
            .default_width(520.0)
            .resizable(true)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    if ui
                        .add_enabled(
                            ctrl.solid.is_some(),
                            egui::Button::new("Features neu erkennen"),
                        )
                        .clicked()
                    {
                        if let Some(ref solid) = ctrl.solid {
                            *featureworks_report = Some(recognize_brep_features(
                                solid,
                                &ctrl.mesh,
                                &ctrl.detected_threads,
                            ));
                        }
                    }
                    if ui
                        .add_enabled(
                            ctrl.solid.is_some(),
                            egui::Button::new(
                                RichText::new("Geometrie heilen (Deep Heal)")
                                    .strong()
                                    .color(CAD_GREEN),
                            ),
                        )
                        .on_hover_text(
                            "Fuehrt die mehrstufige B-Rep Geometrieheilung als Feature aus und aktualisiert die Pruefung",
                        )
                        .clicked()
                    {
                        action = DialogAction::RunDeepHeal;
                    }
                });
                if let Some(ref rep) = featureworks_report {
                    ui.label(RichText::new(&rep.summary_de).small().color(CAD_MUTED));
                }
                if let Some(ref hr) = ctrl.last_heal_report {
                    let heal_col = if hr.is_valid_after {
                        CAD_GREEN
                    } else {
                        HAINBUCH_RED
                    };
                    egui::Frame::group(ui.style()).show(ui, |ui| {
                        ui.label(
                            RichText::new(format!(
                                "Letztes Deep Heal: {} -> {} Flaechen, {} -> {} Kanten",
                                hr.before_faces,
                                hr.after_faces,
                                hr.before_edges,
                                hr.after_edges
                            ))
                            .small()
                            .strong()
                            .color(heal_col),
                        );
                        ui.label(
                            RichText::new(format!(
                                "Gueltig: {} -> {} | Volumen: {:.1} -> {:.1} mm³",
                                if hr.was_valid_before { "Ja" } else { "Nein" },
                                if hr.is_valid_after { "Ja" } else { "Nein" },
                                hr.volume_before,
                                hr.volume_after
                            ))
                            .small()
                            .color(CAD_MUTED),
                        );
                        if !hr.error.is_empty() {
                            ui.colored_label(HAINBUCH_RED, RichText::new(&hr.error).small());
                        }
                    });
                }
                ui.separator();

                let audit_opt = featureworks_report
                    .as_ref()
                    .map(|r| &r.geometry_audit)
                    .or(ctrl.geometry_audit.as_ref());
                if let Some(audit) = audit_opt {
                    ui.strong(RichText::new("B-Rep Geometriepruefung (OCCT BRepCheck)").color(CAD_NAVY));
                    egui::Grid::new("geom_audit_grid").striped(true).show(ui, |ui| {
                        ui.label("B-Rep Gueltigkeit:");
                        if audit.is_valid && audit.open_shell_count == 0 {
                            ui.colored_label(CAD_GREEN, "OK - Wasserdicht & gueltig");
                        } else {
                            ui.colored_label(HAINBUCH_RED, "Warnung - Geometriefehler erkannt");
                        }
                        ui.end_row();
                        ui.label("Koerper / Schalen:");
                        ui.label(format!(
                            "{} Koerper, {} Schalen ({} offen)",
                            audit.solid_count, audit.shell_count, audit.open_shell_count
                        ));
                        ui.end_row();
                        ui.label("Topologie:");
                        ui.label(format!(
                            "{} Flaechen, {} Kanten, {} Vertices",
                            audit.face_count, audit.edge_count, audit.vertex_count
                        ));
                        ui.end_row();
                        ui.label("Kurze Kanten / Sliver:");
                        let warn_col = if audit.short_edge_ids.is_empty() && audit.sliver_face_ids.is_empty() {
                            CAD_GREEN
                        } else {
                            CAD_AMBER
                        };
                        ui.colored_label(
                            warn_col,
                            format!(
                                "{} kurze Kanten (<0.05mm, min {:.3}mm) | {} Sliver-Flaechen (min {:.3}mm²)",
                                audit.short_edge_ids.len(),
                                audit.min_edge_length_mm,
                                audit.sliver_face_ids.len(),
                                audit.min_face_area_mm2
                            ),
                        );
                        ui.end_row();
                    });
                    for issue in &audit.issues {
                        ui.colored_label(HAINBUCH_RED, format!("- {issue}"));
                    }
                } else {
                    ui.label(RichText::new("Kein 3D-Koerper fuer Geometriepruefung vorhanden.").color(CAD_MUTED));
                }

                ui.separator();
                ui.strong(
                    RichText::new("Erkannte Features (Klick markiert Flaeche im 3D-Viewport)")
                        .color(CAD_NAVY),
                );
                if let Some(ref rep) = featureworks_report {
                    egui::ScrollArea::vertical()
                        .max_height(260.0)
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(format!(
                                    "Bohrungen: {} | Gewinde: {} | Verrundungen: {} | Fasen: {} | Taschen: {}",
                                    rep.holes.len(),
                                    rep.threads.len(),
                                    rep.fillets.len(),
                                    rep.chamfers.len(),
                                    rep.pockets.len()
                                ))
                                .small()
                                .strong(),
                            );
                            ui.add_space(4.0);
                            for h in &rep.holes {
                                let kind = if h.is_through { "Durchgang" } else { "Sackloch" };
                                let txt = format!(
                                    "[Bohrung] {} - Ø{:.2} x {:.1} mm ({kind})",
                                    h.label_de, h.diameter_mm, h.depth_mm
                                );
                                if ui.selectable_label(false, txt).clicked() {
                                    if let Some(&fid) = h.face_ids.first() {
                                        action = DialogAction::HighlightFace(fid);
                                    }
                                }
                            }
                            for th in &rep.threads {
                                let side = if th.is_internal { "Innen" } else { "Aussen" };
                                let txt = format!(
                                    "[Gewinde] {} ({side}, Ø{:.2}, P={:.2} mm, L={:.1} mm)",
                                    th.designation, th.nominal_dia_mm, th.pitch_mm, th.length_mm
                                );
                                if ui.selectable_label(false, txt).clicked() && th.face_id > 0 {
                                    action = DialogAction::HighlightFace(th.face_id);
                                }
                            }
                            for f in &rep.fillets {
                                let shape = if f.is_concave { "Innen-Verrundung" } else { "Aussen-Verrundung" };
                                let txt = format!(
                                    "[Fillet] R{:.2} mm ({shape}, Flaeche #{})",
                                    f.radius_mm, f.face_id
                                );
                                if ui.selectable_label(false, txt).clicked() {
                                    action = DialogAction::HighlightFace(f.face_id);
                                }
                            }
                            for ch in &rep.chamfers {
                                let txt = format!(
                                    "[Fase] {:.2} mm x {:.0}° (Flaeche #{})",
                                    ch.width_mm, ch.angle_deg, ch.face_id
                                );
                                if ui.selectable_label(false, txt).clicked() {
                                    action = DialogAction::HighlightFace(ch.face_id);
                                }
                            }
                            for pk in &rep.pockets {
                                let txt = format!(
                                    "[Tasche] {} - Tiefe {:.1} mm, Flaeche {:.1} mm² (#{})",
                                    pk.label_de, pk.depth_mm, pk.area_mm2, pk.floor_face_id
                                );
                                if ui.selectable_label(false, txt).clicked() {
                                    action = DialogAction::HighlightFace(pk.floor_face_id);
                                }
                            }
                        });
                }
            });
        *show_featureworks_modal = open;
    }

    if *show_library_modal {
        let mut open = *show_library_modal;
        egui::Window::new("Design Library (DIN / ISO Norm-Bausteine)")
            .open(&mut open)
            .default_width(500.0)
            .resizable(true)
            .show(ctx, |ui| {
                ui.label(
                    RichText::new(
                        "Parametrische Norm-Features mit 1 Klick in das aktive Bauteil einfuegen:",
                    )
                    .small()
                    .color(CAD_MUTED),
                );
                ui.separator();
                egui::ScrollArea::vertical()
                    .max_height(340.0)
                    .show(ui, |ui| {
                        for item in builtin_library() {
                            egui::Frame::group(ui.style()).show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    ui.vertical(|ui| {
                                        ui.horizontal(|ui| {
                                            ui.label(
                                                RichText::new(&item.name_de)
                                                    .strong()
                                                    .color(CAD_NAVY),
                                            );
                                            ui.label(
                                                RichText::new(format!(
                                                    "[{} | {}]",
                                                    item.category, item.standard
                                                ))
                                                .small()
                                                .color(CAD_BLUE),
                                            );
                                        });
                                        ui.label(
                                            RichText::new(&item.description_de)
                                                .small()
                                                .color(CAD_MUTED),
                                        );
                                    });
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            if ui
                                                .button(
                                                    RichText::new("Einfuegen")
                                                        .strong()
                                                        .color(CAD_GREEN),
                                                )
                                                .clicked()
                                            {
                                                action = DialogAction::InsertLibraryItem(item.id);
                                            }
                                        },
                                    );
                                });
                            });
                            ui.add_space(3.0);
                        }
                    });
            });
        *show_library_modal = open;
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
                ui.label(RichText::new("3D-Navigation (Hainbuch CAD Maus & Trackpad)").strong().color(CAD_NAVY));
                ui.label("- Mittlere Maustaste (oder Linksklick) ziehen: Drehen (Orbit)");
                ui.label("- Shift + Mittlere / Linke Maustaste ziehen: Verschieben (Pan)");
                ui.label("- Rechtsklick-Ziehen: Mausgesten-Rad (4-/8-Wege Schnellbefehle)");
                ui.label("- Mausrad / 2-Finger-Scrollen / Trackpad-Pinch: Zoomen");
                ui.label("- Alt + Linksklick ziehen: Fenster-/Kreuzungsauswahl");
                ui.label("- Direkt-Lineal & 3D-Triade: Standard 1 mm | Shift = 5 mm | Alt = 0.1 mm");
                ui.label("- Rechtsklick auf 3D-Flaeche: Direktbearbeitung (Verschieben / Loeschen / Teilen)");
                ui.separator();
                ui.label(RichText::new("Tastenkuerzel").strong().color(CAD_NAVY));
                ui.label("- 1 .. 6: Standardansichten (Vorne, Hinten, Oben, Unten, Rechts, Links)");
                ui.label("- 7: Isometrische Ansicht   |   Leertaste: Ausrichtungs-Dialog");
                ui.label("- F: Auf Modell einpassen   |   Alt+Links: Vorherige Ansicht");
                ui.label("- O: Perspektive / Ortho    |   X: Schnittansicht ein/aus");
                ui.label("- P: Drehpunkt auf Auswahl  |   E: Nur Ebenen auswaehlen");
                ui.label("- Ctrl+Z / Ctrl+Y: Rueckgaengig / Wiederholen");
                ui.label("- Ctrl+S: Speichern         |   Ctrl+B: Neu aufbauen");
                ui.label("- Esc: Befehl abbrechen / Auswahl aufheben");
            });
        *show_shortcuts_modal = open;
    }

    if *show_about_modal {
        let mut open = *show_about_modal;
        egui::Window::new(t("Ueber Hainbuch CAD", "About Hainbuch CAD"))
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    crate::ui::icons::draw_hainbuch_brand_icon(ui, 40.0);
                    ui.add_space(6.0);
                    ui.vertical(|ui| {
                        ui.label(
                            RichText::new(format!("HAINBUCH CAD v{}", env!("CARGO_PKG_VERSION")))
                                .strong()
                                .size(16.0)
                                .color(HAINBUCH_RED),
                        );
                        ui.label(t(
                            "Parametrischer 3D-B-Rep CAD/FEM/CAM Desktop-Arbeitsplatz",
                            "Parametric 3D B-Rep CAD/FEM/CAM Desktop Workstation",
                        ));
                    });
                });
                ui.separator();
                ui.label(RichText::new("Kernel: OpenCASCADE Technology (OCCT) + wgpu 3D").small().color(CAD_MUTED));
                ui.label(
                    RichText::new(format!(
                        "{}: {} (MMGS / IPS)",
                        t("Einheiten", "Units"),
                        unit.short_code()
                    ))
                    .small()
                    .color(CAD_MUTED),
                );
                ui.label(RichText::new("Dateiformate: .hcad, .hcproj (SHA-256), STEP AP242, IGES, BREP, STL, OBJ, glTF 2.0, 3MF, URDF").small().color(CAD_MUTED));
            });
        *show_about_modal = open;
    }

    if *show_recovery_prompt {
        egui::Window::new(t(
            "Crash-Recovery (Automatische Sicherung gefunden)",
            "Crash Recovery (Autosave Found)",
        ))
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, Vec2::ZERO)
        .show(ctx, |ui| {
            ui.label(t(
                "Es wurde eine automatische Sicherungsdatei aus einer frueheren Sitzung gefunden.",
                "An autosave recovery file from a previous session was found.",
            ));
            ui.add_space(6.0);
            ui.horizontal(|ui| {
                if ui
                    .button(
                        RichText::new(t("Wiederherstellen", "Recover"))
                            .strong()
                            .color(CAD_GREEN),
                    )
                    .clicked()
                {
                    *show_recovery_prompt = false;
                    action = DialogAction::RecoverAutosave;
                }
                if ui
                    .button(RichText::new(t("Verwerfen", "Discard")).color(HAINBUCH_RED))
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
