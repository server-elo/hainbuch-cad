//! Dedicated Right-Hand PropertyManager Panel (SOLIDWORKS-style):
//! Automatically adapts to:
//! 1. Active Pending Feature Creation Command (Live 3D Preview + [✓ OK] / [✕ Abbrechen])
//! 2. Transactional Editing of Selected Existing Feature ([✓ Uebernehmen] / [✕ Verwerfen] -> 1 Undo step!)
//! 3. Real OpenCASCADE Section View Controls (Multi-Plane X/Y/Z, Cap Color, Saved Presets)

use crate::commands::PendingFeatureCmd;
use crate::document::DocumentController;
use crate::ui::theme::{CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, HAINBUCH_RED};
use crate::viewport::{SectionAxis, SectionViewManager, SelectionEngine};
use egui::{Color32, RichText};
use hainbuch_core::{BasePlane, BooleanOp, FeatureId, FeatureKind, PlaneRef};
use hainbuch_sketch::SketchEntity;

pub enum PropertyAction {
    None,
    CommitPendingFeature,
    CancelPendingFeature,
    OpenSketchEditor(FeatureId),
    Toast(String),
}

pub fn draw_property_manager_panel(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    pending_cmd: &mut Option<PendingFeatureCmd>,
    selected_feature: Option<FeatureId>,
    selection: &SelectionEngine,
    section: &mut SectionViewManager,
) -> PropertyAction {
    let mut action = PropertyAction::None;

    egui::SidePanel::right("property_manager_panel")
        .resizable(true)
        .default_width(255.0)
        .min_width(220.0)
        .max_width(380.0)
        .show(ctx, |ui| {
            // 1. Active Pending Feature Creation Command (HIGHEST PRIORITY — OK / Cancel!)
            if let Some(cmd) = pending_cmd.as_mut() {
                // Keep edge/face selection live-synced from 3D viewport
                if cmd.cmd_type.wants_edges() || cmd.cmd_type.wants_faces() {
                    cmd.sync_viewport_selection(&selection.selected_edges, &selection.selected_faces);
                }

                ui.label(
                    RichText::new(cmd.cmd_type.title_de())
                        .strong()
                        .size(14.0)
                        .color(HAINBUCH_RED),
                );
                ui.label(
                    RichText::new("Parameter einstellen und mit OK in den Feature-Baum uebernehmen.")
                        .small()
                        .color(CAD_MUTED),
                );
                ui.add_space(4.0);

                ui.horizontal(|ui| {
                    if ui
                        .button(RichText::new("[OK] Uebernehmen").strong().color(CAD_GREEN))
                        .clicked()
                    {
                        action = PropertyAction::CommitPendingFeature;
                    }
                    if ui
                        .button(RichText::new("Abbrechen").color(HAINBUCH_RED))
                        .clicked()
                    {
                        action = PropertyAction::CancelPendingFeature;
                    }
                    if ui.checkbox(&mut cmd.preview_enabled, "Vorschau").changed() {
                        cmd.preview_dirty = true;
                    }
                });
                ui.separator();

                // Collect available sketches for dropdowns
                let sketches: Vec<(FeatureId, String)> = ctrl
                    .doc
                    .features
                    .iter()
                    .filter(|f| {
                        matches!(
                            f.kind,
                            FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                        )
                    })
                    .map(|f| (f.id, f.name.clone()))
                    .collect();

                egui::ScrollArea::vertical()
                    .id_salt("pending_prop_scroll")
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            ui.label("Name:");
                            ui.text_edit_singleline(&mut cmd.name);
                        });
                        ui.add_space(4.0);

                        if draw_feature_kind_editor(
                            ui,
                            &mut cmd.kind,
                            &sketches,
                            &selection.selected_edges,
                            &selection.selected_faces,
                        ) {
                            cmd.preview_dirty = true;
                        }

                        if let Some(ref err) = cmd.preview_error {
                            ui.separator();
                            ui.colored_label(
                                HAINBUCH_RED,
                                RichText::new(format!("[!] Vorschau-Fehler: {err}")).small(),
                            );
                        } else if cmd.preview_enabled && cmd.preview_mesh.is_some() {
                            ui.separator();
                            ui.colored_label(
                                CAD_GREEN,
                                RichText::new("OK: 3D-Vorschau gueltig - bereit fuer OK").small(),
                            );
                        }
                    });

                return;
            }

            // 2. Section View Inspector (collapsible when active)
            if section.enabled {
                ui.label(
                    RichText::new("ECHTE SCHNITTANSICHT (OCCT)")
                        .strong()
                        .size(13.5)
                        .color(HAINBUCH_RED),
                );
                draw_section_controls(ui, section);
                ui.separator();
            }

            // 3. Existing Feature Inspector (Transactional Editing -> 1 Undo step!)
            ui.heading(RichText::new("PropertyManager").size(15.0).strong());
            if let Some(fid) = selected_feature {
                let sketches: Vec<(FeatureId, String)> = ctrl
                    .doc
                    .features
                    .iter()
                    .filter(|f| {
                        matches!(
                            f.kind,
                            FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                        )
                    })
                    .map(|f| (f.id, f.name.clone()))
                    .collect();

                let is_tx_dirty = ctrl
                    .active_tx
                    .as_ref()
                    .map(|t| t.feature_id == Some(fid) && t.modified)
                    .unwrap_or(false);

                if is_tx_dirty {
                    egui::Frame::group(ui.style())
                        .fill(Color32::from_rgb(254, 249, 235))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new("Transaktion aktiv (ungespeicherte Aenderung)")
                                    .small()
                                    .strong()
                                    .color(CAD_AMBER),
                            );
                            ui.horizontal(|ui| {
                                if ui
                                    .button(RichText::new("[OK] Uebernehmen").strong().color(CAD_GREEN))
                                    .clicked()
                                {
                                    if let Some(lbl) = ctrl.commit_transaction() {
                                        action = PropertyAction::Toast(format!(
                                            "{lbl} uebernommen (1 Undo-Schritt)"
                                        ));
                                    }
                                }
                                if ui
                                    .button(RichText::new("Verwerfen").color(HAINBUCH_RED))
                                    .clicked()
                                {
                                    ctrl.rollback_transaction();
                                    action = PropertyAction::Toast("Aenderung verworfen".into());
                                }
                            });
                        });
                    ui.add_space(4.0);
                }

                let feat_name_for_tx = ctrl
                    .doc
                    .feature(fid)
                    .map(|f| f.name.clone())
                    .unwrap_or_else(|| format!("Feature #{fid}"));
                let is_sketch = ctrl
                    .doc
                    .feature(fid)
                    .map(|f| {
                        matches!(
                            f.kind,
                            FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                        )
                    })
                    .unwrap_or(false);

                if is_sketch {
                    if ui
                        .button(
                            RichText::new("Im 2D-Skizzierer bearbeiten")
                                .strong()
                                .color(CAD_BLUE),
                        )
                        .clicked()
                    {
                        action = PropertyAction::OpenSketchEditor(fid);
                    }
                    ui.add_space(4.0);
                }

                // Ensure editing transaction snapshot exists before mutating feature fields
                let mut mutated = false;
                let mut kind_clone_for_tx = false;
                if ctrl
                    .active_tx
                    .as_ref()
                    .map(|t| t.feature_id != Some(fid))
                    .unwrap_or(true)
                {
                    kind_clone_for_tx = true;
                }
                if kind_clone_for_tx {
                    ctrl.begin_transaction(format!("Bearbeiten: {feat_name_for_tx}"), Some(fid));
                }

                egui::ScrollArea::vertical()
                    .id_salt("existing_prop_scroll")
                    .show(ui, |ui| {
                        if let Some(node) = ctrl.doc.feature_mut(fid) {
                            ui.horizontal(|ui| {
                                ui.label("Name:");
                                if ui.text_edit_singleline(&mut node.name).changed() {
                                    mutated = true;
                                }
                            });
                            ui.add_space(4.0);
                            if draw_feature_kind_editor(
                                ui,
                                &mut node.kind,
                                &sketches,
                                &selection.selected_edges,
                                &selection.selected_faces,
                            ) {
                                mutated = true;
                            }
                        }

                        // Dependency inspection panel (DAG parents & children)
                        ui.separator();
                        let parents = ctrl.dag.parents_of(fid);
                        let children = ctrl.dag.children_of(fid);
                        ui.label(RichText::new("Abhaengigkeiten (DAG)").strong().small());
                        ui.label(
                            RichText::new(format!(
                                "Eltern ({}): {:?}",
                                parents.len(),
                                parents
                            ))
                            .small()
                            .color(CAD_AMBER),
                        );
                        ui.label(
                            RichText::new(format!(
                                "Kinder ({}): {:?}",
                                children.len(),
                                children
                            ))
                            .small()
                            .color(CAD_BLUE),
                        );
                    });

                if mutated {
                    ctrl.mark_tx_modified_and_rebuild();
                }
            } else {
                ui.label(
                    RichText::new(
                        "Waehle ein Feature im FeatureManager links oder starte oben einen Modellierungsbefehl.\n\n• Linksklick im 3D-Viewport: Flaeche/Kante waehlen\n• Strg + Klick: Mehrfachauswahl\n• Links ziehen: Fenster- / Kreuzungsauswahl\n• Mittel-/Rechtsklick ziehen: Orbit\n• Shift + Ziehen: Pan",
                    )
                    .small()
                    .color(CAD_MUTED),
                );
            }
        });

    action
}

fn draw_section_controls(ui: &mut egui::Ui, section: &mut SectionViewManager) {
    ui.horizontal(|ui| {
        ui.checkbox(&mut section.plane1.enabled, "Ebene 1:");
        for ax in [SectionAxis::ZFront, SectionAxis::XRight, SectionAxis::YTop] {
            ui.selectable_value(&mut section.plane1.axis, ax, ax.label_de());
        }
    });
    if section.plane1.enabled {
        ui.horizontal(|ui| {
            ui.add(egui::Slider::new(&mut section.plane1.offset_mm, -120.0..=120.0).suffix(" mm"));
            ui.checkbox(&mut section.plane1.flip, "Umkehren");
        });
    }

    ui.horizontal(|ui| {
        ui.checkbox(&mut section.plane2.enabled, "Ebene 2:");
        for ax in [SectionAxis::XRight, SectionAxis::ZFront, SectionAxis::YTop] {
            ui.selectable_value(&mut section.plane2.axis, ax, ax.label_de());
        }
    });
    if section.plane2.enabled {
        ui.horizontal(|ui| {
            ui.add(egui::Slider::new(&mut section.plane2.offset_mm, -120.0..=120.0).suffix(" mm"));
            ui.checkbox(&mut section.plane2.flip, "Umkehren");
        });
    }

    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Vorlagen:").small());
        for i in 0..section.presets.len() {
            let lbl = section.presets[i].name.clone();
            if ui.small_button(&lbl).clicked() {
                section.apply_preset(i);
            }
        }
        if ui.small_button("+ Speichern").clicked() {
            section.save_current_preset();
        }
    });

    if let Some(ref err) = section.last_error {
        ui.colored_label(HAINBUCH_RED, RichText::new(err).small());
    } else {
        ui.label(
            RichText::new(format!(
                "Geschlossene Schnittflaechen (OCCT): {}",
                section.cap_face_ids.len()
            ))
            .small()
            .color(CAD_GREEN),
        );
    }
}

pub fn draw_plane_editor(ui: &mut egui::Ui, plane: &mut PlaneRef) -> bool {
    let mut changed = false;
    ui.horizontal(|ui| {
        ui.label("Ebene:");
        for b in [BasePlane::Front, BasePlane::Top, BasePlane::Right] {
            if ui
                .selectable_label(plane.base == b, b.label().trim_start_matches("Ebene "))
                .clicked()
            {
                plane.base = b;
                changed = true;
            }
        }
    });
    ui.horizontal(|ui| {
        ui.label("Offset:");
        changed |= ui
            .add(
                egui::DragValue::new(&mut plane.offset_mm)
                    .speed(0.5)
                    .suffix(" mm"),
            )
            .changed();
        ui.label("Winkel:");
        changed |= ui
            .add(
                egui::DragValue::new(&mut plane.angle_deg)
                    .speed(0.5)
                    .range(-89.0..=89.0)
                    .suffix("°"),
            )
            .changed();
    });
    changed
}

fn draw_sketch_selector(
    ui: &mut egui::Ui,
    id_salt: &str,
    sketch_id: &mut FeatureId,
    sketches: &[(FeatureId, String)],
) -> bool {
    let mut changed = false;
    let current_name = sketches
        .iter()
        .find(|(id, _)| *id == *sketch_id)
        .map(|(id, n)| format!("#{id} {n}"))
        .unwrap_or_else(|| format!("Skizze #{sketch_id}"));
    ui.horizontal(|ui| {
        ui.label("Profil-Skizze:");
        egui::ComboBox::from_id_salt(id_salt)
            .selected_text(current_name)
            .show_ui(ui, |ui| {
                for (id, name) in sketches {
                    if ui
                        .selectable_value(sketch_id, *id, format!("#{id} {name}"))
                        .changed()
                    {
                        changed = true;
                    }
                }
            });
    });
    changed
}

fn draw_feature_kind_editor(
    ui: &mut egui::Ui,
    kind: &mut FeatureKind,
    sketches: &[(FeatureId, String)],
    selected_edges: &[u32],
    selected_faces: &[u32],
) -> bool {
    let mut changed = false;
    match kind {
        FeatureKind::Sketch { plane, sketch } => {
            changed |= draw_plane_editor(ui, plane);
            ui.separator();
            ui.label(RichText::new("Skizzen-Elemente (mm):").strong());
            for ent in &mut sketch.entities {
                match ent {
                    SketchEntity::Circle { id, radius, .. } => {
                        ui.horizontal(|ui| {
                            ui.label(format!("Kreis #{id}:"));
                            let mut dia = *radius * 2.0;
                            if ui
                                .add(
                                    egui::DragValue::new(&mut dia)
                                        .speed(0.5)
                                        .range(0.5..=1000.0)
                                        .prefix("Ø ")
                                        .suffix(" mm"),
                                )
                                .changed()
                            {
                                *radius = (dia * 0.5).max(0.25);
                                changed = true;
                            }
                        });
                    }
                    SketchEntity::Rectangle {
                        id,
                        cx,
                        cy,
                        width,
                        height,
                        ..
                    } => {
                        ui.label(RichText::new(format!("Rechteck #{id}")).strong());
                        ui.horizontal(|ui| {
                            changed |= ui
                                .add(egui::DragValue::new(width).prefix("B ").suffix(" mm").speed(0.5).range(0.5..=1000.0))
                                .changed();
                            changed |= ui
                                .add(egui::DragValue::new(height).prefix("H ").suffix(" mm").speed(0.5).range(0.5..=1000.0))
                                .changed();
                        });
                        ui.horizontal(|ui| {
                            changed |= ui.add(egui::DragValue::new(cx).prefix("X ").speed(0.5)).changed();
                            changed |= ui.add(egui::DragValue::new(cy).prefix("Y ").speed(0.5)).changed();
                        });
                    }
                    _ => {}
                }
            }
        }
        FeatureKind::ExtrudeBoss {
            sketch_id,
            depth_mm,
            symmetric,
            reverse,
        } => {
            changed |= draw_sketch_selector(ui, "boss_sk_cb", sketch_id, sketches);
            ui.horizontal(|ui| {
                ui.label("Tiefe:");
                changed |= ui
                    .add(
                        egui::DragValue::new(depth_mm)
                            .speed(0.5)
                            .range(0.5..=1000.0)
                            .suffix(" mm"),
                    )
                    .changed();
            });
            changed |= ui.checkbox(symmetric, "Mittelebene (Symmetrisch)").changed();
            changed |= ui.checkbox(reverse, "Richtung umkehren").changed();
        }
        FeatureKind::ExtrudeCut {
            sketch_id,
            depth_mm,
            through_all,
            symmetric,
            reverse,
        } => {
            changed |= draw_sketch_selector(ui, "cut_sk_cb", sketch_id, sketches);
            changed |= ui.checkbox(through_all, "Durch Alles").changed();
            if !*through_all {
                ui.horizontal(|ui| {
                    ui.label("Tiefe:");
                    changed |= ui
                        .add(
                            egui::DragValue::new(depth_mm)
                                .speed(0.5)
                                .range(0.5..=1000.0)
                                .suffix(" mm"),
                        )
                        .changed();
                });
                changed |= ui.checkbox(symmetric, "Mittelebene").changed();
            }
            changed |= ui.checkbox(reverse, "Richtung umkehren").changed();
        }
        FeatureKind::RevolveBoss {
            sketch_id,
            angle_deg,
        } => {
            changed |= draw_sketch_selector(ui, "rev_sk_cb", sketch_id, sketches);
            changed |= ui
                .add(
                    egui::DragValue::new(angle_deg)
                        .prefix("Winkel: ")
                        .speed(5.0)
                        .range(10.0..=360.0)
                        .suffix("°"),
                )
                .changed();
        }
        FeatureKind::HoleWizard {
            plane,
            x_mm,
            y_mm,
            diameter_mm,
            depth_mm,
            through_all,
            counterbore_dia_mm,
            counterbore_depth_mm,
        } => {
            changed |= draw_plane_editor(ui, plane);
            ui.horizontal(|ui| {
                ui.label("ISO-Norm:");
                for (lbl, d, cb_d, cb_h) in [
                    ("M6", 6.6, 11.0, 6.4),
                    ("M8", 9.0, 15.0, 8.6),
                    ("M10", 11.0, 18.0, 10.6),
                    ("M12", 13.5, 20.0, 12.6),
                ] {
                    if ui.small_button(lbl).clicked() {
                        *diameter_mm = d;
                        *counterbore_dia_mm = cb_d;
                        *counterbore_depth_mm = cb_h;
                        changed = true;
                    }
                }
            });
            ui.horizontal(|ui| {
                changed |= ui.add(egui::DragValue::new(x_mm).prefix("X ").suffix(" mm").speed(0.5)).changed();
                changed |= ui.add(egui::DragValue::new(y_mm).prefix("Y ").suffix(" mm").speed(0.5)).changed();
            });
            changed |= ui
                .add(egui::DragValue::new(diameter_mm).prefix("Ø ").suffix(" mm").speed(0.2).range(1.0..=200.0))
                .changed();
            changed |= ui.checkbox(through_all, "Durchgangsbohrung").changed();
            if !*through_all {
                changed |= ui
                    .add(egui::DragValue::new(depth_mm).prefix("Tiefe ").suffix(" mm").speed(0.5).range(1.0..=500.0))
                    .changed();
            }
            ui.horizontal(|ui| {
                changed |= ui
                    .add(egui::DragValue::new(counterbore_dia_mm).prefix("Senk-Ø ").speed(0.2).range(0.0..=250.0))
                    .changed();
                changed |= ui
                    .add(egui::DragValue::new(counterbore_depth_mm).prefix("T ").speed(0.2).range(0.0..=100.0))
                    .changed();
            });
        }
        FeatureKind::CircularHolePattern {
            plane,
            bolt_circle_dia_mm,
            hole_dia_mm,
            count,
            start_angle_deg,
            depth_mm,
            through_all,
        } => {
            changed |= draw_plane_editor(ui, plane);
            changed |= ui
                .add(egui::DragValue::new(bolt_circle_dia_mm).prefix("Teilkreis Ø ").suffix(" mm").speed(0.5).range(5.0..=1000.0))
                .changed();
            changed |= ui
                .add(egui::DragValue::new(hole_dia_mm).prefix("Bohrung Ø ").suffix(" mm").speed(0.2).range(1.0..=100.0))
                .changed();
            ui.horizontal(|ui| {
                changed |= ui.add(egui::DragValue::new(count).prefix("Anzahl ").range(1..=48)).changed();
                changed |= ui.add(egui::DragValue::new(start_angle_deg).prefix("Start ").suffix("°").speed(1.0)).changed();
            });
            changed |= ui.checkbox(through_all, "Durch Alles").changed();
            if !*through_all {
                changed |= ui
                    .add(egui::DragValue::new(depth_mm).prefix("Tiefe ").suffix(" mm").speed(0.5).range(1.0..=500.0))
                    .changed();
            }
        }
        FeatureKind::Fillet {
            edge_ids,
            radius_mm,
            ..
        } => {
            changed |= ui
                .add(egui::DragValue::new(radius_mm).prefix("Radius R ").suffix(" mm").speed(0.1).range(0.1..=25.0))
                .changed();
            changed |= draw_edge_selection_box(ui, edge_ids, selected_edges);
        }
        FeatureKind::Chamfer {
            edge_ids,
            distance_mm,
            ..
        } => {
            changed |= ui
                .add(egui::DragValue::new(distance_mm).prefix("Abstand (45°) ").suffix(" mm").speed(0.1).range(0.1..=25.0))
                .changed();
            changed |= draw_edge_selection_box(ui, edge_ids, selected_edges);
        }
        FeatureKind::AsymmetricChamfer {
            edge_ids,
            dist1_mm,
            dist2_mm,
            ..
        } => {
            changed |= ui
                .add(egui::DragValue::new(dist1_mm).prefix("Abstand 1: ").suffix(" mm").range(0.1..=50.0).speed(0.2))
                .changed();
            changed |= ui
                .add(egui::DragValue::new(dist2_mm).prefix("Abstand 2: ").suffix(" mm").range(0.1..=50.0).speed(0.2))
                .changed();
            changed |= draw_edge_selection_box(ui, edge_ids, selected_edges);
        }
        FeatureKind::Shell {
            remove_face_ids,
            thickness_mm,
            ..
        } => {
            changed |= ui
                .add(egui::DragValue::new(thickness_mm).prefix("Wandstaerke ").suffix(" mm").speed(0.2).range(0.5..=25.0))
                .changed();
            ui.label(
                RichText::new(format!("Oeffnungsflaechen: {:?}", remove_face_ids)).small(),
            );
            if !selected_faces.is_empty() && ui.small_button("Markierte Flaechen uebernehmen").clicked() {
                *remove_face_ids = selected_faces.to_vec();
                changed = true;
            }
        }
        FeatureKind::LoftConic {
            plane,
            bottom_dia_mm,
            mid_dia_mm,
            top_dia_mm,
            height_mm,
            ruled,
        } => {
            changed |= draw_plane_editor(ui, plane);
            changed |= ui.add(egui::DragValue::new(bottom_dia_mm).prefix("Unten Ø ").suffix(" mm")).changed();
            changed |= ui.add(egui::DragValue::new(mid_dia_mm).prefix("Mitte Ø ").suffix(" mm")).changed();
            changed |= ui.add(egui::DragValue::new(top_dia_mm).prefix("Oben Ø ").suffix(" mm")).changed();
            changed |= ui.add(egui::DragValue::new(height_mm).prefix("Hoehe ").suffix(" mm")).changed();
            changed |= ui.checkbox(ruled, "Regelflaeche (gerade)").changed();
        }
        FeatureKind::MirrorBody { plane, fuse } => {
            changed |= draw_plane_editor(ui, plane);
            changed |= ui.checkbox(fuse, "Mit Original verschmelzen").changed();
        }
        FeatureKind::SweepPipe {
            outer_dia_mm,
            wall_mm,
            cut,
            ..
        } => {
            changed |= ui.add(egui::DragValue::new(outer_dia_mm).prefix("Aussen-Ø ").suffix(" mm")).changed();
            changed |= ui.add(egui::DragValue::new(wall_mm).prefix("Wand ").suffix(" mm")).changed();
            changed |= ui.checkbox(cut, "Als Kanal ausschneiden").changed();
        }
        FeatureKind::Draft {
            neutral_plane,
            angle_deg,
        } => {
            changed |= draw_plane_editor(ui, neutral_plane);
            changed |= ui
                .add(egui::DragValue::new(angle_deg).prefix("Winkel ").suffix("°").speed(0.5).range(-25.0..=25.0))
                .changed();
        }
        FeatureKind::LinearPattern {
            count_x,
            spacing_x_mm,
            count_z,
            spacing_z_mm,
        } => {
            changed |= ui.add(egui::DragValue::new(count_x).prefix("X Anz. ").range(1..=10)).changed();
            changed |= ui.add(egui::DragValue::new(spacing_x_mm).prefix("dX ").suffix(" mm")).changed();
            changed |= ui.add(egui::DragValue::new(count_z).prefix("Z Anz. ").range(1..=10)).changed();
            changed |= ui.add(egui::DragValue::new(spacing_z_mm).prefix("dZ ").suffix(" mm")).changed();
        }
        FeatureKind::CircularBodyPattern {
            count,
            total_angle_deg,
            ..
        } => {
            changed |= ui.add(egui::DragValue::new(count).prefix("Anz. ").range(1..=24)).changed();
            changed |= ui.add(egui::DragValue::new(total_angle_deg).prefix("Winkel ").suffix("°")).changed();
        }
        FeatureKind::Rib {
            thickness_mm,
            height_mm,
            ..
        } => {
            changed |= ui.add(egui::DragValue::new(thickness_mm).prefix("Dicke ").suffix(" mm")).changed();
            changed |= ui.add(egui::DragValue::new(height_mm).prefix("Hoehe ").suffix(" mm")).changed();
        }
        FeatureKind::MultiSketchLoft { ruled, .. } => {
            changed |= ui.checkbox(ruled, "Regelflaeche").changed();
        }
        FeatureKind::ImportedStep { path } => {
            ui.label(format!("Quelle: {}", path.display()));
        }
        FeatureKind::RefPlane { plane } => {
            changed |= draw_plane_editor(ui, plane);
        }
        FeatureKind::RefAxis { origin, direction } => {
            ui.label("Ursprung (mm):");
            ui.horizontal(|ui| {
                changed |= ui.add(egui::DragValue::new(&mut origin[0]).prefix("X ").speed(0.5)).changed();
                changed |= ui.add(egui::DragValue::new(&mut origin[1]).prefix("Y ").speed(0.5)).changed();
                changed |= ui.add(egui::DragValue::new(&mut origin[2]).prefix("Z ").speed(0.5)).changed();
            });
            ui.label("Richtung:");
            ui.horizontal(|ui| {
                changed |= ui.add(egui::DragValue::new(&mut direction[0]).prefix("X ").speed(0.05)).changed();
                changed |= ui.add(egui::DragValue::new(&mut direction[1]).prefix("Y ").speed(0.05)).changed();
                changed |= ui.add(egui::DragValue::new(&mut direction[2]).prefix("Z ").speed(0.05)).changed();
            });
        }
        FeatureKind::RefPoint { position } => {
            ui.label("Position (mm):");
            ui.horizontal(|ui| {
                changed |= ui.add(egui::DragValue::new(&mut position[0]).prefix("X ").speed(0.5)).changed();
                changed |= ui.add(egui::DragValue::new(&mut position[1]).prefix("Y ").speed(0.5)).changed();
                changed |= ui.add(egui::DragValue::new(&mut position[2]).prefix("Z ").speed(0.5)).changed();
            });
        }
        FeatureKind::SketchOnFace {
            face_id,
            fallback_plane,
            sketch,
            ..
        } => {
            ui.label(format!(
                "Skizze auf B-Rep Flaeche #{face_id} ({} Elemente)",
                sketch.entities.len()
            ));
            changed |= draw_plane_editor(ui, fallback_plane);
        }
        FeatureKind::BooleanCombine {
            op,
            secondary_sketch_id,
            depth_mm,
            symmetric,
        } => {
            changed |= draw_sketch_selector(ui, "bool_sk_cb", secondary_sketch_id, sketches);
            ui.horizontal(|ui| {
                changed |= ui.selectable_value(op, BooleanOp::Fuse, "Vereinen").changed();
                changed |= ui.selectable_value(op, BooleanOp::Cut, "Abziehen").changed();
                changed |= ui.selectable_value(op, BooleanOp::Common, "Schnittmenge").changed();
            });
            changed |= ui
                .add(egui::DragValue::new(depth_mm).prefix("Tiefe ").suffix(" mm").range(0.5..=500.0).speed(0.5))
                .changed();
            changed |= ui.checkbox(symmetric, "Symmetrisch").changed();
        }
    }
    changed
}

fn draw_edge_selection_box(
    ui: &mut egui::Ui,
    edge_ids: &mut Vec<u32>,
    selected_edges: &[u32],
) -> bool {
    let mut changed = false;
    ui.label(
        RichText::new(if edge_ids.is_empty() {
            "Kanten: ALLE gueltigen Kanten (Klicke Kanten im 3D-Viewport fuer gezielte Auswahl)".into()
        } else {
            format!("Ausgewaehlte Kanten ({}): {:?}", edge_ids.len(), edge_ids)
        })
        .small(),
    );
    ui.horizontal_wrapped(|ui| {
        if !selected_edges.is_empty()
            && ui
                .small_button(format!("+ {} markierte Kante(n)", selected_edges.len()))
                .clicked()
        {
            for &e in selected_edges {
                if !edge_ids.contains(&e) {
                    edge_ids.push(e);
                    changed = true;
                }
            }
        }
        if !edge_ids.is_empty() && ui.small_button("Alle Kanten").clicked() {
            edge_ids.clear();
            changed = true;
        }
    });
    changed
}
