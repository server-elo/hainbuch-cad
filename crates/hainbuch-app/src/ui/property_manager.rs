//! Dedicated Right-Hand PropertyManager Panel (Hainbuch CAD):
//! Collapsible & resizable (`>>` / `<<` toggle buttons).
//! Automatically adapts to:
//! 1. Active Pending Feature Creation Command (Live 3D Preview + [OK] / [Abbrechen])
//! 2. Transactional Editing of Selected Existing Feature ([Uebernehmen] / [Verwerfen] -> 1 Undo step!)
//! 3. Real OpenCASCADE Section View Controls (Multi-Plane X/Y/Z, Cap Color, Saved Presets)

use crate::commands::{HolePickStage, PendingFeatureCmd, Sketch3DCreateMode};
use crate::document::DocumentController;
use crate::ui::i18n::{active_unit_system, drag_length_mm, drag_length_mm_prefixed, t};
use crate::ui::icons::{draw_icon_button, draw_icon_chip, draw_inline_icon, CadIcon};
use crate::ui::theme::{
    active_theme_tokens, CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED,
    SW_BORDER,
};
use crate::viewport::{SectionAxis, SectionViewManager, SelectionEngine};
use egui::{Color32, Frame, Margin, RichText, Stroke};
use hainbuch_core::sheet_metal::{
    compute_flat_pattern, BendDirection, EdgeFlangeSpec, FlangeEdge, SheetHoleSpec,
};
use hainbuch_core::threads::{
    cylinder_face_axial_interval, match_external_nominal_diameter, match_internal_core_diameter,
    DIN82_PITCHES_MM, ISO_THREAD_SPECS,
};
use hainbuch_core::{
    BasePlane, BooleanOp, FaceSignature, FeatureId, FeatureKind, KnurlPattern, PlaneRef,
    RefPlaneDef,
};
use hainbuch_kernel::{DeepHealReport, PlaneFrame, RenderMesh, SurfaceKind};
use hainbuch_sketch::{Sketch3D, Sketch3DEntity, SketchEntity};

/// Target plane or planar 3D face when re-hosting an existing sketch via "Skizzenebene aendern".
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SketchPlaneTarget {
    Base(BasePlane),
    RefPlane(FeatureId),
    PlanarFace(u32),
}

pub enum PropertyAction {
    None,
    CommitPendingFeature,
    CancelPendingFeature,
    OpenSketchEditor(FeatureId),
    StartEditSketchPlane(FeatureId),
    ChangeSketchPlane {
        feature_id: FeatureId,
        target: SketchPlaneTarget,
    },
    ExportSheetMetalDxf(FeatureId),
    /// Highlights the failing B-Rep edge reported by `GeometryFit::entity_id` in the 3D viewport.
    HighlightEdge(u32),
    /// Highlights the failing B-Rep face reported by `GeometryFit::entity_id` in the 3D viewport.
    HighlightFace(u32),
    Toast(String),
}

pub fn draw_property_manager_panel(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    pending_cmd: &mut Option<PendingFeatureCmd>,
    selected_feature: Option<FeatureId>,
    selection: &SelectionEngine,
    section: &mut SectionViewManager,
    panel_visible: &mut bool,
) -> PropertyAction {
    let mut action = PropertyAction::None;

    let tk = active_theme_tokens();
    if !*panel_visible && pending_cmd.is_none() {
        let rail_frame = Frame::NONE
            .fill(tk.panel_bg)
            .stroke(Stroke::new(1.0_f32, tk.border))
            .inner_margin(Margin::symmetric(2, 6));
        egui::SidePanel::right("property_manager_collapsed")
            .resizable(false)
            .exact_width(26.0)
            .frame(rail_frame)
            .show(ctx, |ui| {
                ui.vertical_centered(|ui| {
                    if ui
                        .small_button("<<")
                        .on_hover_text("PropertyManager einblenden")
                        .clicked()
                    {
                        *panel_visible = true;
                    }
                    ui.add_space(6.0);
                    if draw_icon_chip(
                        ui,
                        CadIcon::Properties,
                        22.0,
                        false,
                        false,
                        true,
                        "PropertyManager einblenden",
                    )
                    .clicked()
                    {
                        *panel_visible = true;
                    }
                });
            });
        return action;
    }

    let panel_frame = Frame::NONE
        .fill(tk.panel_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
        .inner_margin(Margin::symmetric(8, 6));

    egui::SidePanel::right("property_manager_panel")
        .resizable(true)
        .default_width(265.0)
        .min_width(220.0)
        .max_width(400.0)
        .frame(panel_frame)
        .show(ctx, |ui| {
            if pending_cmd.is_none() {
                ui.horizontal(|ui| {
                    draw_inline_icon(ui, CadIcon::Properties, 15.0, None);
                    ui.label(
                        RichText::new("PropertyManager")
                            .size(14.0)
                            .strong()
                            .color(CAD_NAVY),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .small_button(">>")
                            .on_hover_text("PropertyManager einklappen")
                            .clicked()
                        {
                            *panel_visible = false;
                        }
                    });
                });
                ui.separator();
            }
            action = draw_property_manager_contents(
                ui,
                ctrl,
                pending_cmd,
                selected_feature,
                selection,
                section,
            );
        });

    action
}

/// Renders the inner body of the Hainbuch CAD PropertyManager inside any `egui::Ui`
/// (reused by both the standalone right panel and Tab 2 of the unified left 4-tab Manager).
pub fn draw_property_manager_contents(
    ui: &mut egui::Ui,
    ctrl: &mut DocumentController,
    pending_cmd: &mut Option<PendingFeatureCmd>,
    selected_feature: Option<FeatureId>,
    selection: &SelectionEngine,
    section: &mut SectionViewManager,
) -> PropertyAction {
    let mut action = PropertyAction::None;

    // 1. Active Pending Feature Creation Command (HIGHEST PRIORITY - OK / Cancel!)
    if let Some(cmd) = pending_cmd.as_mut() {
        // Keep edge/face selection live-synced from 3D viewport
        if cmd.cmd_type.wants_edges() || cmd.cmd_type.wants_faces() {
            cmd.sync_viewport_selection(
                &selection.selected_edges,
                &selection.selected_faces,
                &ctrl.mesh,
            );
        }

        ui.label(
            RichText::new(cmd.cmd_type.title_de())
                .strong()
                .size(14.0)
                .color(HAINBUCH_RED),
        );
        ui.label(
            RichText::new(t(
                "Parameter einstellen und mit OK in den Feature-Baum uebernehmen.",
                "Adjust parameters and press OK to commit to the feature tree.",
            ))
            .small()
            .color(CAD_MUTED),
        );
        ui.add_space(4.0);

        let missing_face_tip: Option<&'static str> = match cmd.hole_pick_stage {
            Some(HolePickStage::SelectFace) => {
                Some("Schritt 1/2: Bitte zuerst eine ebene Ziel-Flaeche im 3D-Viewport anklicken.")
            }
            Some(HolePickStage::PlacePoint { .. }) => Some(
                "Schritt 2/2: Bitte den Bohrungspunkt auf der Flaeche anklicken (oder X/Y eingeben).",
            ),
            _ => match &cmd.kind {
                FeatureKind::Shell {
                    remove_face_ids, ..
                } if remove_face_ids.is_empty() => {
                    Some("Bitte mindestens 1 Oeffnungsflaeche im 3D-Viewport anklicken.")
                }
                FeatureKind::DeleteFace { face_ids, .. } if face_ids.is_empty() => {
                    Some("Bitte mindestens 1 Flaeche im 3D-Viewport zum Loeschen anklicken.")
                }
                FeatureKind::MoveFace { face_id, .. } if *face_id == 0 => {
                    Some("Bitte eine planare oder zylindrische Flaeche im 3D-Viewport anklicken.")
                }
                FeatureKind::SplitFace { face_id, .. } if *face_id == 0 => {
                    Some("Bitte eine 3D-Flaeche zum Teilen im 3D-Viewport anklicken.")
                }
                FeatureKind::ThickenSurface { face_id, .. } if *face_id == 0 => {
                    Some("Bitte eine 3D-Flaeche zum Aufdicken im 3D-Viewport anklicken.")
                }
                _ => None,
            },
        };
        let ok_label = if matches!(cmd.kind, FeatureKind::DeepHeal) {
            "OK (Heilen)"
        } else {
            "OK"
        };

        ui.horizontal_wrapped(|ui| {
            let ok_btn = draw_icon_button(
                ui,
                CadIcon::FinishSketch,
                ok_label,
                false,
                missing_face_tip.is_none(),
                missing_face_tip.is_none(),
            );
            if ok_btn.clicked() {
                action = PropertyAction::CommitPendingFeature;
            }
            if let Some(tip) = missing_face_tip {
                ok_btn.on_hover_text(tip);
            }
            if draw_icon_button(
                ui,
                CadIcon::CancelSketch,
                t("Abbrechen", "Cancel"),
                false,
                false,
                true,
            )
            .clicked()
            {
                action = PropertyAction::CancelPendingFeature;
            }
            if ui
                .checkbox(&mut cmd.preview_enabled, t("Vorschau", "Preview"))
                .changed()
            {
                cmd.preview_dirty = true;
            }
        });
        ui.separator();

        // Collect available sketches & reference planes for dropdowns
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
        let ref_planes: Vec<(FeatureId, String)> = ctrl
            .doc
            .features
            .iter()
            .filter(|f| matches!(f.kind, FeatureKind::RefPlane { .. }))
            .map(|f| (f.id, f.name.clone()))
            .collect();
        let sketches_3d: Vec<(FeatureId, String)> = ctrl
            .doc
            .features
            .iter()
            .filter(|f| matches!(f.kind, FeatureKind::Sketch3D { .. }))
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

                        if let Some(stage) = cmd.hole_pick_stage {
                            let (step_txt, step_col) = match stage {
                                HolePickStage::SelectFace => (
                                    t(
                                        "Schritt 1/2: Ziel-Flaeche im 3D-Viewport anklicken",
                                        "Step 1/2: Click target planar face in 3D viewport",
                                    ),
                                    HAINBUCH_RED,
                                ),
                                HolePickStage::PlacePoint { face_id } => (
                                    if crate::ui::i18n::active_language()
                                        == crate::ui::UiLanguage::En
                                    {
                                        "Step 2/2: Click hole center point on selected face"
                                    } else {
                                        let _ = face_id;
                                        "Schritt 2/2: Jetzt Punkt auf der Flaeche anklicken"
                                    },
                                    CAD_BLUE,
                                ),
                                HolePickStage::PointPlaced { .. } => (
                                    t(
                                        "Punkt gesetzt (Klick auf Flaeche versetzt | OK bestaetigt)",
                                        "Point placed (click face to reposition | OK commits)",
                                    ),
                                    CAD_GREEN,
                                ),
                            };
                            egui::Frame::NONE
                                .fill(egui::Color32::from_rgb(245, 248, 252))
                                .stroke(egui::Stroke::new(1.0_f32, step_col))
                                .inner_margin(egui::Margin::same(6))
                                .show(ui, |ui| {
                                    ui.colored_label(
                                        step_col,
                                        RichText::new(step_txt).strong().small(),
                                    );
                                    if let HolePickStage::PlacePoint { face_id }
                                    | HolePickStage::PointPlaced { face_id } = stage
                                    {
                                        ui.horizontal(|ui| {
                                            let target_lbl = if face_id > 0 {
                                                format!(
                                                    "{}: F{face_id}",
                                                    t("Flaeche", "Face")
                                                )
                                            } else {
                                                t("Ziel: Manuelle Ebene", "Target: Manual Plane")
                                                    .to_string()
                                            };
                                            ui.label(
                                                RichText::new(target_lbl)
                                                    .small()
                                                    .color(CAD_MUTED),
                                            );
                                            if ui
                                                .small_button(t("Andere Flaeche", "Change Face"))
                                                .clicked()
                                            {
                                                cmd.reset_hole_face_selection();
                                            }
                                        });
                                    }
                                });
                            ui.add_space(4.0);
                        }

                        if matches!(cmd.kind, FeatureKind::Sketch3D { .. }) {
                            let active_mode = match &cmd.kind {
                                FeatureKind::Sketch3D { sketch } => match sketch.entities.first() {
                                    Some(Sketch3DEntity::Helix3D { .. }) => {
                                        Some(Sketch3DCreateMode::Helix)
                                    }
                                    Some(Sketch3DEntity::Spline3D { .. }) => {
                                        Some(Sketch3DCreateMode::Spline3D)
                                    }
                                    Some(Sketch3DEntity::Line3D { .. }) => {
                                        Some(Sketch3DCreateMode::Polyline3D)
                                    }
                                    None => None,
                                },
                                _ => None,
                            };
                            ui.label(RichText::new("Schnellvorlage:").strong().small());
                            ui.horizontal_wrapped(|ui| {
                                for mode in [
                                    Sketch3DCreateMode::Helix,
                                    Sketch3DCreateMode::Spline3D,
                                    Sketch3DCreateMode::Polyline3D,
                                ] {
                                    let is_cur = active_mode == Some(mode);
                                    if ui
                                        .selectable_label(
                                            is_cur,
                                            RichText::new(mode.label_de()).small(),
                                        )
                                        .clicked()
                                        && !is_cur
                                    {
                                        cmd.set_sketch_3d_mode(mode);
                                    }
                                }
                            });
                            ui.add_space(2.0);
                        }
                        let prev_hole_state = if let FeatureKind::HoleWizard {
                            plane,
                            x_mm,
                            y_mm,
                            ..
                        } = &cmd.kind
                        {
                            Some((*plane, *x_mm, *y_mm))
                        } else {
                            None
                        };
                        let preview_heal = cmd.preview_heal_report.as_ref();
                        if draw_feature_kind_editor(
                            ui,
                            &mut cmd.kind,
                            None,
                            &sketches,
                            &sketches_3d,
                            &ref_planes,
                            &ctrl.mesh,
                            &selection.selected_edges,
                            &selection.selected_faces,
                            preview_heal,
                        ) {
                            if let (
                                Some((old_plane, old_x, old_y)),
                                FeatureKind::HoleWizard {
                                    plane, x_mm, y_mm, ..
                                },
                            ) = (prev_hole_state, &cmd.kind)
                            {
                                if *plane != old_plane {
                                    cmd.hole_pick_stage =
                                        Some(HolePickStage::PointPlaced { face_id: 0 });
                                    cmd.hole_hover_world = None;
                                } else if (*x_mm - old_x).abs() > 1e-9
                                    || (*y_mm - old_y).abs() > 1e-9
                                {
                                    match cmd.hole_pick_stage {
                                        Some(HolePickStage::SelectFace) => {
                                            cmd.hole_pick_stage =
                                                Some(HolePickStage::PointPlaced { face_id: 0 });
                                        }
                                        Some(HolePickStage::PlacePoint { face_id }) => {
                                            cmd.hole_pick_stage =
                                                Some(HolePickStage::PointPlaced { face_id });
                                        }
                                        _ => {}
                                    }
                                }
                            }
                            cmd.preview_dirty = true;
                        }

                        if matches!(cmd.kind, FeatureKind::RefPlane { .. }) {
                            ui.separator();
                            if cmd.cached_ref_plane_frame().is_some() {
                                ui.colored_label(
                                    CAD_GREEN,
                                    RichText::new("OK: 3D-Ebenenvorschau aktiv - bereit fuer OK")
                                        .small(),
                                );
                            } else if let Some(ref err) = cmd.preview_error {
                                ui.colored_label(
                                    HAINBUCH_RED,
                                    RichText::new(format!("[!] {err}")).small(),
                                );
                            } else {
                                ui.colored_label(
                                    HAINBUCH_RED,
                                    RichText::new(
                                        "[!] Ebene nicht aufloesbar (Flaeche/Zylinder/Punkte/Eltern pruefen)",
                                    )
                                    .small(),
                                );
                            }
                        } else if let FeatureKind::Sketch3D { ref sketch } = cmd.kind {
                            ui.separator();
                            if let Some(ref err) = cmd.preview_error {
                                ui.colored_label(
                                    HAINBUCH_RED,
                                    RichText::new(format!("[!] {err}")).small(),
                                );
                            } else {
                                ui.colored_label(
                                    CAD_GREEN,
                                    RichText::new(format!(
                                        "OK: 3D-Skizze gueltig ({:.1} mm) - bereit fuer OK",
                                        sketch.total_length_mm()
                                    ))
                                    .small(),
                                );
                            }
                        } else if let Some(ref err) = cmd.preview_error {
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

        return action;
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
    if let Some(fid) = selected_feature {
        let sketches: Vec<(FeatureId, String)> = ctrl
            .doc
            .features
            .iter()
            .take_while(|f| f.id != fid)
            .filter(|f| {
                matches!(
                    f.kind,
                    FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                )
            })
            .map(|f| (f.id, f.name.clone()))
            .collect();
        let ref_planes: Vec<(FeatureId, String)> = ctrl
            .doc
            .features
            .iter()
            .take_while(|f| f.id != fid)
            .filter(|f| matches!(f.kind, FeatureKind::RefPlane { .. }))
            .map(|f| (f.id, f.name.clone()))
            .collect();
        let sketches_3d: Vec<(FeatureId, String)> = ctrl
            .doc
            .features
            .iter()
            .take_while(|f| f.id != fid)
            .filter(|f| matches!(f.kind, FeatureKind::Sketch3D { .. }))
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
                        if draw_icon_button(
                            ui,
                            CadIcon::FinishSketch,
                            "Uebernehmen",
                            false,
                            true,
                            true,
                        )
                        .clicked()
                        {
                            if let Some(lbl) = ctrl.commit_transaction() {
                                action = PropertyAction::Toast(format!(
                                    "{lbl} uebernommen (1 Undo-Schritt)"
                                ));
                            }
                        }
                        if draw_icon_button(
                            ui,
                            CadIcon::CancelSketch,
                            "Verwerfen",
                            false,
                            false,
                            true,
                        )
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
        struct SketchPlaneReadout {
            label: String,
            active_base: Option<BasePlane>,
            active_ref_id: Option<FeatureId>,
            active_face_id: Option<u32>,
        }
        let sketch_plane_info = ctrl.doc.feature(fid).and_then(|f| match &f.kind {
            FeatureKind::Sketch {
                plane,
                plane_feature_id,
                ..
            } => {
                if let Some(pid) = *plane_feature_id {
                    let rname = ref_planes
                        .iter()
                        .find(|(id, _)| *id == pid)
                        .map(|(_, n)| n.as_str())
                        .unwrap_or("Ref-Ebene");
                    Some(SketchPlaneReadout {
                        label: format!("Ref-Ebene #{pid} ({rname})"),
                        active_base: None,
                        active_ref_id: Some(pid),
                        active_face_id: None,
                    })
                } else {
                    Some(SketchPlaneReadout {
                        label: format!("{} (Offset {:.1} mm)", plane.base.label(), plane.offset_mm),
                        active_base: Some(plane.base),
                        active_ref_id: None,
                        active_face_id: None,
                    })
                }
            }
            FeatureKind::SketchOnFace { face_id, .. } => Some(SketchPlaneReadout {
                label: format!("3D-Planflaeche #{face_id}"),
                active_base: None,
                active_ref_id: None,
                active_face_id: Some(*face_id),
            }),
            _ => None,
        });

        if let Some(SketchPlaneReadout {
            label: plane_readout,
            active_base,
            active_ref_id,
            active_face_id,
        }) = sketch_plane_info
        {
            if draw_icon_button(
                ui,
                CadIcon::NewSketch,
                "Im 2D-Skizzierer bearbeiten",
                false,
                true,
                true,
            )
            .clicked()
            {
                action = PropertyAction::OpenSketchEditor(fid);
            }
            ui.add_space(4.0);

            egui::Frame::group(ui.style())
                .fill(Color32::from_rgb(246, 249, 254))
                .stroke(Stroke::new(1.0_f32, SW_BORDER))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        draw_inline_icon(ui, CadIcon::EditPlane, 14.0, None);
                        ui.label(RichText::new("Skizzenebene").strong().color(CAD_NAVY));
                    });
                    ui.label(
                        RichText::new(format!("Aktuell: {plane_readout}"))
                            .small()
                            .color(CAD_BLUE),
                    );
                    ui.add_space(2.0);
                    if draw_icon_button(
                        ui,
                        CadIcon::EditPlane,
                        "3D-Ebene waehlen",
                        false,
                        true,
                        true,
                    )
                    .on_hover_text(
                        "Interaktive 3D-Auswahl fuer neue Skizzenebene (Standardebene, Ref-Ebene oder Planflaeche)",
                    )
                    .clicked()
                    {
                        action = PropertyAction::StartEditSketchPlane(fid);
                    }
                    ui.add_space(3.0);
                    ui.horizontal_wrapped(|ui| {
                        ui.spacing_mut().item_spacing = egui::vec2(3.0, 3.0);
                        for bp in BasePlane::ALL_SIX {
                            let is_cur = active_base == Some(bp);
                            if ui
                                .selectable_label(is_cur, RichText::new(bp.short_label()).small())
                                .on_hover_text(format!("Skizzenebene auf {} aendern", bp.label()))
                                .clicked()
                                && !is_cur
                            {
                                action = PropertyAction::ChangeSketchPlane {
                                    feature_id: fid,
                                    target: SketchPlaneTarget::Base(bp),
                                };
                            }
                        }
                    });
                    if !ref_planes.is_empty() {
                        ui.add_space(2.0);
                        let ref_label = active_ref_id
                            .and_then(|pid| {
                                ref_planes
                                    .iter()
                                    .find(|(id, _)| *id == pid)
                                    .map(|(id, n)| format!("#{id} {n}"))
                            })
                            .unwrap_or_else(|| "Ref-Ebene waehlen...".to_string());
                        ui.horizontal(|ui| {
                            ui.label(RichText::new("Ref:").small().color(CAD_MUTED));
                            egui::ComboBox::from_id_salt(("sk_rehost_ref_cb", fid))
                                .selected_text(ref_label)
                                .width(150.0)
                                .show_ui(ui, |ui| {
                                    for (pid, pname) in &ref_planes {
                                        let is_cur = active_ref_id == Some(*pid);
                                        if ui
                                            .selectable_label(is_cur, format!("#{pid} {pname}"))
                                            .clicked()
                                            && !is_cur
                                        {
                                            action = PropertyAction::ChangeSketchPlane {
                                                feature_id: fid,
                                                target: SketchPlaneTarget::RefPlane(*pid),
                                            };
                                        }
                                    }
                                });
                        });
                    }
                    let sel_pf = selection.primary_face();
                    if sel_pf != 0
                        && active_face_id != Some(sel_pf)
                        && ctrl
                            .mesh
                            .faces
                            .iter()
                            .any(|f| f.id == sel_pf && f.is_planar)
                    {
                        ui.add_space(2.0);
                        if draw_icon_button(
                            ui,
                            CadIcon::RefPlane,
                            &format!("Auf Planflaeche #{sel_pf}"),
                            false,
                            true,
                            true,
                        )
                        .clicked()
                        {
                            action = PropertyAction::ChangeSketchPlane {
                                feature_id: fid,
                                target: SketchPlaneTarget::PlanarFace(sel_pf),
                            };
                        }
                    }
                });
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

        let mesh_arc = ctrl.mesh.clone();
        let last_heal = ctrl.last_heal_report.clone();

        // Interactive TNP Broken-Reference Repair Wizard banner
        let broken_tnp_msg: Option<String> = ctrl
            .diagnostics
            .iter()
            .find(|d| {
                d.feature_id == fid
                    && matches!(
                        d.code,
                        hainbuch_core::DiagCode::MissingReference
                            | hainbuch_core::DiagCode::AmbiguousReference
                            | hainbuch_core::DiagCode::ReferenceUncertain
                    )
            })
            .map(|d| d.message.clone());
        if let Some(ref bmsg) = broken_tnp_msg {
            egui::Frame::new()
                .fill(Color32::from_rgb(255, 246, 230))
                .stroke(Stroke::new(1.2_f32, HAINBUCH_RED))
                .corner_radius(4.0)
                .inner_margin(6.0)
                .show(ui, |ui| {
                    ui.colored_label(
                        HAINBUCH_RED,
                        RichText::new("TNP Referenz-Reparatur-Assistent").strong(),
                    );
                    ui.label(RichText::new(bmsg).small());
                    let splits_n = ctrl.tnp_registry.split_ancestry.len();
                    if splits_n > 0 {
                        ui.label(
                            RichText::new(format!(
                                "TNP-Abstammung aktiv: {splits_n} geteilte Flaechen-Verzweigung(en) nachverfolgt."
                            ))
                            .small()
                            .color(CAD_MUTED),
                        );
                    }
                    let can_repair = !selection.selected_faces.is_empty()
                        || !selection.selected_edges.is_empty();
                    ui.horizontal_wrapped(|ui| {
                        if ui
                            .add_enabled(
                                can_repair,
                                egui::Button::new("3D-Auswahl uebernehmen & TNP reparieren"),
                            )
                            .on_disabled_hover_text(
                                "Bitte Ersatz-Flaeche(n) oder Ersatz-Kante(n) im 3D-Viewport anklicken",
                            )
                            .clicked()
                        {
                            let defl = ctrl.mesh_quality_preset.deflection_mm();
                            match map_selection_to_pre_fid(
                                &ctrl.doc,
                                fid,
                                &mesh_arc,
                                &selection.selected_faces,
                                &selection.selected_edges,
                                defl,
                            ) {
                                Ok((mapped_faces, mapped_edges)) => {
                                    let tnp_cmd =
                                        hainbuch_core::command_engine::DomainCommand::RepairTnpReference {
                                            feature_id: fid,
                                            replacement_face_ids: mapped_faces,
                                            replacement_edge_ids: mapped_edges,
                                            expected_doc_hash: Some(
                                                hainbuch_core::evidence::ContentHash::from_json(
                                                    &ctrl.doc,
                                                ),
                                            ),
                                        };
                                    let apply_opts =
                                        hainbuch_core::command_engine::CommandExecutionOptions {
                                            deflection_mm: defl,
                                            ..Default::default()
                                        };
                                    match ctrl.apply_domain_command(&tnp_cmd, &apply_opts) {
                                        Ok(receipt) => {
                                            action = PropertyAction::Toast(format!(
                                                "TNP-Referenz transaktional verifiziert & repariert (#{fid}): {}",
                                                receipt.command_summary
                                            ));
                                        }
                                        Err(err) => {
                                            action = PropertyAction::Toast(format!(
                                                "TNP-Reparatur abgelehnt (Rollback): {err}"
                                            ));
                                        }
                                    }
                                }
                                Err(err) => {
                                    action = PropertyAction::Toast(format!(
                                        "TNP-Zuordnung fehlgeschlagen: {err}"
                                    ));
                                }
                            }
                        }
                        if ui
                            .add_enabled(
                                can_repair,
                                egui::Button::new(RichText::new("Vorschau (Dry-Run)").small()),
                            )
                            .on_hover_text(
                                "Prueft die TNP-Neubindung im Upstream-Koerper ohne das Bauteil zu aendern",
                            )
                            .on_disabled_hover_text(
                                "Bitte Ersatz-Flaeche(n) oder Ersatz-Kante(n) im 3D-Viewport anklicken",
                            )
                            .clicked()
                        {
                            let defl = ctrl.mesh_quality_preset.deflection_mm();
                            match map_selection_to_pre_fid(
                                &ctrl.doc,
                                fid,
                                &mesh_arc,
                                &selection.selected_faces,
                                &selection.selected_edges,
                                defl,
                            ) {
                                Ok((mapped_faces, mapped_edges)) => {
                                    let tnp_cmd =
                                        hainbuch_core::command_engine::DomainCommand::RepairTnpReference {
                                            feature_id: fid,
                                            replacement_face_ids: mapped_faces,
                                            replacement_edge_ids: mapped_edges,
                                            expected_doc_hash: Some(
                                                hainbuch_core::evidence::ContentHash::from_json(
                                                    &ctrl.doc,
                                                ),
                                            ),
                                        };
                                    let dry_opts =
                                        hainbuch_core::command_engine::CommandExecutionOptions {
                                            dry_run: true,
                                            deflection_mm: defl,
                                            ..Default::default()
                                        };
                                    match ctrl.apply_domain_command(&tnp_cmd, &dry_opts) {
                                        Ok(receipt) => {
                                            action = PropertyAction::Toast(format!(
                                                "TNP Dry-Run ({} Fehler / {} Warnungen): {}",
                                                receipt.error_count,
                                                receipt.warning_count,
                                                receipt.command_summary
                                            ));
                                        }
                                        Err(err) => {
                                            action = PropertyAction::Toast(format!(
                                                "TNP Dry-Run abgelehnt: {err}"
                                            ));
                                        }
                                    }
                                }
                                Err(err) => {
                                    action = PropertyAction::Toast(format!(
                                        "TNP-Zuordnung fehlgeschlagen: {err}"
                                    ));
                                }
                            }
                        }
                    });
                });
            ui.add_space(4.0);
        }

        // Interactive Structured Geometry Failure & One-Click Fit/Remedy Repair Card (v18.3)
        let failure_rep_opt: Option<hainbuch_core::failure::GeometryFailureReport> = ctrl
            .diagnostics
            .iter()
            .find(|d| d.feature_id == fid && d.failure_report.is_some())
            .and_then(|d| d.failure_report.clone());
        if let Some(ref frep) = failure_rep_opt {
            use hainbuch_core::failure::{ErrorClass, FitMeasure, GeometryRemedy};
            let (badge, border_col, bg_col) = match frep.code.class {
                ErrorClass::Refusal => (
                    "Geometrie-Grenze",
                    HAINBUCH_RED,
                    Color32::from_rgb(255, 245, 244),
                ),
                ErrorClass::Unclassed => (
                    "Unklassifizierter Kernel-Fehler",
                    CAD_AMBER,
                    Color32::from_rgb(255, 249, 234),
                ),
                ErrorClass::Defect => (
                    "Kernel-Defekt",
                    HAINBUCH_RED,
                    Color32::from_rgb(255, 238, 240),
                ),
                ErrorClass::ResourceLimit => (
                    "Ressourcenlimit",
                    CAD_BLUE,
                    Color32::from_rgb(238, 245, 255),
                ),
            };
            egui::Frame::new()
                .fill(bg_col)
                .stroke(Stroke::new(1.2_f32, border_col))
                .corner_radius(4.0)
                .inner_margin(6.0)
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.colored_label(border_col, RichText::new(badge).strong());
                        ui.label(
                            RichText::new(frep.code.signature())
                                .small()
                                .color(CAD_MUTED),
                        );
                    });
                    ui.label(RichText::new(&frep.summary_de).small());
                    if let Some(fit) = frep.fit {
                        ui.label(
                            RichText::new(format!(
                                "Nachgewiesene Grenze: {}",
                                fit.format_bound_de()
                            ))
                            .small()
                            .strong()
                            .color(CAD_NAVY),
                        );
                        ui.horizontal_wrapped(|ui| {
                            if let Some(suggested) = fit.suggested_repair_value() {
                                let has_prov = frep.provenance.is_some();
                                let repair_cmd =
                                    hainbuch_core::command_engine::DomainCommand::RepairFeatureGeometryFit {
                                        feature_id: fid,
                                        fit,
                                        provenance: frep.provenance.clone(),
                                    };
                                let btn_lbl = format!(
                                    "Baubaren Wert uebernehmen ({} {})",
                                    hainbuch_core::failure::GeometryFit::format_size_value(
                                        suggested
                                    ),
                                    fit.measure.unit()
                                );
                                let apply_resp = ui
                                    .add_enabled(has_prov, egui::Button::new(RichText::new(btn_lbl).strong()))
                                    .on_disabled_hover_text(
                                        "Kryptografische Revisionsbindung (RepairProvenance) fehlt — Bauteil bitte neu berechnen",
                                    );
                                if apply_resp.clicked() {
                                    let apply_opts =
                                        hainbuch_core::command_engine::CommandExecutionOptions {
                                            deflection_mm: ctrl.mesh_quality_preset.deflection_mm(),
                                            ..Default::default()
                                        };
                                    match ctrl.apply_domain_command(&repair_cmd, &apply_opts) {
                                        Ok(receipt) => {
                                            let badge_txt = match receipt.repair_verification {
                                                Some(hainbuch_core::failure::RepairVerificationStatus::GeometricallyVerified { .. }) => {
                                                    "Geometrisch verifiziert & uebernommen"
                                                }
                                                _ => "Transaktional repariert",
                                            };
                                            action = PropertyAction::Toast(format!(
                                                "{badge_txt}: {}",
                                                receipt.command_summary
                                            ));
                                        }
                                        Err(err) => {
                                            action = PropertyAction::Toast(format!(
                                                "Reparatur abgelehnt (Rollback): {err}"
                                            ));
                                        }
                                    }
                                }
                                let dry_resp = ui
                                    .add_enabled(has_prov, egui::Button::new(RichText::new("Vorschau (Dry-Run)").small()))
                                    .on_hover_text(
                                        "Prueft die Reparatur per OCCT-Rebuild ohne das Bauteil zu aendern",
                                    )
                                    .on_disabled_hover_text(
                                        "Kryptografische Revisionsbindung (RepairProvenance) fehlt — Bauteil bitte neu berechnen",
                                    );
                                if dry_resp.clicked() {
                                    let dry_opts =
                                        hainbuch_core::command_engine::CommandExecutionOptions {
                                            dry_run: true,
                                            deflection_mm: ctrl.mesh_quality_preset.deflection_mm(),
                                            ..Default::default()
                                        };
                                    match ctrl.apply_domain_command(&repair_cmd, &dry_opts) {
                                        Ok(receipt) => {
                                            match receipt.repair_verification {
                                                Some(hainbuch_core::failure::RepairVerificationStatus::GeometricallyVerified { .. })
                                                    if receipt.error_count == 0 =>
                                                {
                                                    action = PropertyAction::Toast(format!(
                                                        "Dry-Run geometrisch verifiziert: {} ({} Warnungen)",
                                                        receipt.command_summary,
                                                        receipt.warning_count
                                                    ));
                                                }
                                                Some(hainbuch_core::failure::RepairVerificationStatus::BoundConformingButInfeasible {
                                                    attempted_value,
                                                    ref reason,
                                                }) => {
                                                    action = PropertyAction::Toast(format!(
                                                        "Dry-Run NICHT machbar (bei {} {}): {reason}",
                                                        hainbuch_core::failure::GeometryFit::format_size_value(attempted_value),
                                                        fit.measure.unit()
                                                    ));
                                                }
                                                _ => {
                                                    action = PropertyAction::Toast(format!(
                                                        "Dry-Run mit {} Fehler(n) / {} Warnung(en): {}",
                                                        receipt.error_count,
                                                        receipt.warning_count,
                                                        receipt.command_summary
                                                    ));
                                                }
                                            }
                                        }
                                        Err(err) => {
                                            action = PropertyAction::Toast(format!(
                                                "Dry-Run fehlgeschlagen: {err}"
                                            ));
                                        }
                                    }
                                }
                            }
                            if let Some(eid) = fit.entity_id.filter(|&id| id > 0) {
                                let is_edge = matches!(
                                    fit.measure,
                                    FitMeasure::Radius | FitMeasure::ChamferDistance
                                );
                                let hl_lbl = if is_edge {
                                    format!("Kante #{eid} im 3D markieren")
                                } else {
                                    format!("Flaeche #{eid} im 3D markieren")
                                };
                                if ui.small_button(hl_lbl).clicked() {
                                    action = if is_edge {
                                        PropertyAction::HighlightEdge(eid)
                                    } else {
                                        PropertyAction::HighlightFace(eid)
                                    };
                                }
                            }
                        });
                    } else if let GeometryRemedy::ChangeInput { ref suggestion_de } = frep.remedy {
                        ui.label(RichText::new(suggestion_de).small().color(CAD_MUTED));
                    }
                });
            ui.add_space(4.0);
        }

        egui::ScrollArea::vertical()
            .id_salt("existing_prop_scroll")
            .show(ui, |ui| {
                let mut refs_changed = false;
                if let Some(node) = ctrl.doc.feature_mut(fid) {
                    ui.horizontal(|ui| {
                        ui.label("Name:");
                        if ui.text_edit_singleline(&mut node.name).changed() {
                            mutated = true;
                        }
                    });
                    ui.add_space(4.0);
                    let prev_refs = node.kind.explicit_topo_ref_ids();
                    if draw_feature_kind_editor(
                        ui,
                        &mut node.kind,
                        Some(fid),
                        &sketches,
                        &sketches_3d,
                        &ref_planes,
                        &mesh_arc,
                        &selection.selected_edges,
                        &selection.selected_faces,
                        last_heal.as_ref(),
                    ) {
                        mutated = true;
                        if node.kind.explicit_topo_ref_ids() != prev_refs {
                            refs_changed = true;
                        }
                    }
                    if matches!(node.kind, FeatureKind::SheetMetal { .. }) {
                        ui.add_space(4.0);
                        if draw_icon_button(
                            ui,
                            CadIcon::FlatPattern,
                            "Abwicklung DXF exportieren...",
                            false,
                            true,
                            true,
                        )
                        .on_hover_text("DIN 6935 Blechabwicklung als Laser-DXF exportieren")
                        .clicked()
                        {
                            action = PropertyAction::ExportSheetMetalDxf(fid);
                        }
                    }
                }
                if refs_changed {
                    // Map picked 3D viewport IDs onto the pre-`fid` upstream solid and re-bind TNP keys
                    // so edited features retain full OCCT `BRepTools_History` TNP resilience!
                    rebind_feature_topo_refs_pre_fid(&mut ctrl.doc, fid, &mesh_arc);
                }

                // Dependency & Feature-History Impact Preview panel (DAG parents, children & transitive downstream)
                ui.separator();
                let parents = ctrl.dag.parents_of(fid);
                let children = ctrl.dag.children_of(fid);
                let mut downstream: Vec<FeatureId> = ctrl
                    .dag
                    .affected_downstream(&[fid])
                    .into_iter()
                    .filter(|&id| id != fid)
                    .collect();
                downstream.sort_unstable();
                let tk_dag = active_theme_tokens();
                ui.label(
                    RichText::new("Abhaengigkeiten & Auswirkung (DAG)")
                        .strong()
                        .small(),
                );
                ui.label(
                    RichText::new(format!("Eltern ({}): {:?}", parents.len(), parents))
                        .small()
                        .color(tk_dag.accent_warning),
                );
                ui.label(
                    RichText::new(format!(
                        "Direkte Kinder ({}): {:?}",
                        children.len(),
                        children
                    ))
                    .small()
                    .color(tk_dag.accent_info),
                );
                if downstream.is_empty() {
                    ui.label(
                        RichText::new("Auswirkung: Blatt-Feature (0 nachgelagerte Features)")
                            .small()
                            .color(tk_dag.accent_success),
                    );
                } else {
                    let names: Vec<String> = downstream
                        .iter()
                        .take(5)
                        .map(|&dfid| {
                            ctrl.doc
                                .feature(dfid)
                                .map(|f| format!("#{dfid} {}", f.name))
                                .unwrap_or_else(|| format!("#{dfid}"))
                        })
                        .collect();
                    let extra = downstream.len().saturating_sub(names.len());
                    let suffix = if extra > 0 {
                        format!(" (+{extra} weitere)")
                    } else {
                        String::new()
                    };
                    ui.label(
                        RichText::new(format!(
                            "Auswirkung ({} betroffen): {}{suffix}",
                            downstream.len(),
                            names.join(", ")
                        ))
                        .small()
                        .color(tk_dag.accent_primary),
                    );
                }
            });

        if mutated {
            ctrl.mark_tx_modified_and_rebuild();
        }
    } else {
        ui.label(
                    RichText::new(
                        "Waehle ein Feature im FeatureManager links oder starte oben einen Modellierungsbefehl.\n\n- Linksklick: Flaeche / Kante / Ebene waehlen\n- Mittlere Maustaste (oder Linksklick) ziehen: Drehen (Orbit)\n- Shift + Mittlere / Linke oder Rechte Maustaste ziehen: Verschieben (Pan)\n- Mausrad / Trackpad-Pinch: Zoomen\n- Alt + Ziehen (oder 'Rahmen'): Auswahlrahmen",
                    )
                    .small()
                    .color(CAD_MUTED),
                );
    }

    action
}

fn draw_section_controls(ui: &mut egui::Ui, section: &mut SectionViewManager) {
    ui.horizontal(|ui| {
        ui.checkbox(&mut section.plane1.enabled, t("Ebene 1:", "Plane 1:"));
        for ax in [SectionAxis::ZFront, SectionAxis::XRight, SectionAxis::YTop] {
            ui.selectable_value(&mut section.plane1.axis, ax, ax.label_de());
        }
    });
    if section.plane1.enabled {
        ui.horizontal(|ui| {
            let mut off = section.plane1.offset_mm as f64;
            if crate::ui::i18n::drag_length_mm(ui, &mut off, 0.5, -120.0..=120.0).changed() {
                section.plane1.offset_mm = off as f32;
            }
            ui.checkbox(&mut section.plane1.flip, t("Umkehren", "Flip"));
        });
    }

    ui.horizontal(|ui| {
        ui.checkbox(&mut section.plane2.enabled, t("Ebene 2:", "Plane 2:"));
        for ax in [SectionAxis::XRight, SectionAxis::ZFront, SectionAxis::YTop] {
            ui.selectable_value(&mut section.plane2.axis, ax, ax.label_de());
        }
    });
    if section.plane2.enabled {
        ui.horizontal(|ui| {
            let mut off = section.plane2.offset_mm as f64;
            if crate::ui::i18n::drag_length_mm(ui, &mut off, 0.5, -120.0..=120.0).changed() {
                section.plane2.offset_mm = off as f32;
            }
            ui.checkbox(&mut section.plane2.flip, t("Umkehren", "Flip"));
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
    ui.horizontal_wrapped(|ui| {
        ui.label("Ebene:");
        for b in BasePlane::ALL_SIX {
            if ui
                .selectable_label(plane.base == b, b.short_label())
                .clicked()
            {
                plane.base = b;
                changed = true;
            }
        }
    });
    ui.horizontal(|ui| {
        ui.label(t("Versatz:", "Offset:"));
        changed |=
            crate::ui::i18n::drag_length_mm(ui, &mut plane.offset_mm, 0.5, -10000.0..=10000.0)
                .changed();
        ui.label(t("Winkel:", "Angle:"));
        changed |= ui
            .add(
                egui::DragValue::new(&mut plane.angle_deg)
                    .speed(0.5)
                    .range(-180.0..=180.0)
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

fn draw_sketch_3d_selector(
    ui: &mut egui::Ui,
    id_salt: &str,
    spine_sketch_3d_id: &mut Option<FeatureId>,
    sketches_3d: &[(FeatureId, String)],
) -> bool {
    let mut changed = false;
    let current_label = match spine_sketch_3d_id {
        None => "Inline-Stuetzpunkte (manuell)".to_string(),
        Some(sid) => sketches_3d
            .iter()
            .find(|(id, _)| *id == *sid)
            .map(|(id, n)| format!("3D-Skizze #{id} {n}"))
            .unwrap_or_else(|| format!("3D-Skizze #{sid}")),
    };
    ui.horizontal(|ui| {
        ui.label("Leitkurve (3D):");
        egui::ComboBox::from_id_salt(id_salt)
            .selected_text(current_label)
            .show_ui(ui, |ui| {
                if ui
                    .selectable_value(spine_sketch_3d_id, None, "Inline-Stuetzpunkte (manuell)")
                    .changed()
                {
                    changed = true;
                }
                for (id, name) in sketches_3d {
                    if ui
                        .selectable_value(
                            spine_sketch_3d_id,
                            Some(*id),
                            format!("3D-Skizze #{id} {name}"),
                        )
                        .changed()
                    {
                        changed = true;
                    }
                }
            });
    });
    changed
}

#[allow(clippy::too_many_arguments)]
fn draw_feature_kind_editor(
    ui: &mut egui::Ui,
    kind: &mut FeatureKind,
    current_fid: Option<FeatureId>,
    sketches: &[(FeatureId, String)],
    sketches_3d: &[(FeatureId, String)],
    ref_planes: &[(FeatureId, String)],
    mesh: &RenderMesh,
    selected_edges: &[u32],
    selected_faces: &[u32],
    heal_report: Option<&DeepHealReport>,
) -> bool {
    let mut changed = false;
    match kind {
        FeatureKind::Sketch {
            plane,
            plane_feature_id,
            sketch,
        } => {
            if !ref_planes.is_empty() || plane_feature_id.is_some() {
                let bind_label = match plane_feature_id {
                    None => format!("Standard ({})", plane.base.short_label()),
                    Some(pid) => ref_planes
                        .iter()
                        .find(|(id, _)| *id == *pid)
                        .map(|(id, n)| format!("Ref-Ebene #{id} {n}"))
                        .unwrap_or_else(|| format!("Ref-Ebene #{pid}")),
                };
                ui.horizontal(|ui| {
                    ui.label("Bezug:");
                    egui::ComboBox::from_id_salt(("sk_ref_plane_cb", current_fid))
                        .selected_text(bind_label)
                        .show_ui(ui, |ui| {
                            if ui
                                .selectable_value(
                                    plane_feature_id,
                                    None,
                                    "Standard-Ebene (PlaneRef)",
                                )
                                .changed()
                            {
                                changed = true;
                            }
                            for (pid, pname) in ref_planes {
                                if ui
                                    .selectable_value(
                                        plane_feature_id,
                                        Some(*pid),
                                        format!("#{pid} {pname}"),
                                    )
                                    .changed()
                                {
                                    changed = true;
                                }
                            }
                        });
                });
            }
            if let Some(pid) = plane_feature_id {
                ui.colored_label(
                    CAD_GREEN,
                    RichText::new(format!(
                        "Parametrisch an Ref-Ebene #{pid} gebunden (folgt Versatz/Winkel)"
                    ))
                    .small(),
                );
            } else {
                changed |= draw_plane_editor(ui, plane);
            }
            ui.separator();
            ui.label(RichText::new("Skizzen-Elemente (mm):").strong());
            for ent in &mut sketch.entities {
                match ent {
                    SketchEntity::Circle { id, radius, .. } => {
                        ui.horizontal(|ui| {
                            ui.label(format!("Kreis #{id}:"));
                            let mut dia = *radius * 2.0;
                            if crate::ui::i18n::drag_length_mm_prefixed(
                                ui,
                                &mut dia,
                                "Ø ",
                                0.5,
                                0.5..=1000.0,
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
                            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                                ui,
                                width,
                                t("B ", "W "),
                                0.5,
                                0.5..=1000.0,
                            )
                            .changed();
                            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                                ui,
                                height,
                                "H ",
                                0.5,
                                0.5..=1000.0,
                            )
                            .changed();
                        });
                        ui.horizontal(|ui| {
                            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                                ui,
                                cx,
                                "X ",
                                0.5,
                                -10000.0..=10000.0,
                            )
                            .changed();
                            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                                ui,
                                cy,
                                "Y ",
                                0.5,
                                -10000.0..=10000.0,
                            )
                            .changed();
                        });
                    }
                    SketchEntity::Ellipse {
                        id,
                        rx,
                        ry,
                        rotation_rad,
                        ..
                    } => {
                        ui.label(RichText::new(format!("Ellipse #{id}")).strong());
                        ui.horizontal(|ui| {
                            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                                ui,
                                rx,
                                "a ",
                                0.5,
                                0.25..=1000.0,
                            )
                            .changed();
                            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                                ui,
                                ry,
                                "b ",
                                0.5,
                                0.25..=1000.0,
                            )
                            .changed();
                            let mut rot_deg = rotation_rad.to_degrees();
                            if ui
                                .add(
                                    egui::DragValue::new(&mut rot_deg)
                                        .prefix("W ")
                                        .suffix("°")
                                        .speed(1.0)
                                        .range(-180.0..=180.0),
                                )
                                .changed()
                            {
                                *rotation_rad = rot_deg.to_radians();
                                changed = true;
                            }
                        });
                    }
                    SketchEntity::Spline {
                        id,
                        control_points,
                        closed,
                        ..
                    } => {
                        ui.label(
                            RichText::new(format!(
                                "B-Spline #{id} ({} Punkte, {})",
                                control_points.len(),
                                if *closed { "geschlossen" } else { "offen" }
                            ))
                            .small()
                            .color(CAD_MUTED),
                        );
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
                ui.label(t("Tiefe:", "Depth:"));
                changed |= drag_length_mm(ui, depth_mm, 0.5, 0.5..=1000.0).changed();
            });
            changed |= ui
                .checkbox(
                    symmetric,
                    t("Mittelebene (Symmetrisch)", "Mid-Plane (Symmetric)"),
                )
                .changed();
            changed |= ui
                .checkbox(reverse, t("Richtung umkehren", "Reverse Direction"))
                .changed();
        }
        FeatureKind::ExtrudeCut {
            sketch_id,
            depth_mm,
            through_all,
            symmetric,
            reverse,
        } => {
            changed |= draw_sketch_selector(ui, "cut_sk_cb", sketch_id, sketches);
            changed |= ui
                .checkbox(through_all, t("Durch Alles", "Through All"))
                .changed();
            if !*through_all {
                ui.horizontal(|ui| {
                    ui.label(t("Tiefe:", "Depth:"));
                    changed |= drag_length_mm(ui, depth_mm, 0.5, 0.5..=1000.0).changed();
                });
                changed |= ui
                    .checkbox(symmetric, t("Mittelebene", "Mid-Plane"))
                    .changed();
            }
            changed |= ui
                .checkbox(reverse, t("Richtung umkehren", "Reverse Direction"))
                .changed();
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
        FeatureKind::RevolveCut {
            sketch_id,
            angle_deg,
        } => {
            changed |= draw_sketch_selector(ui, "rev_cut_sk_cb", sketch_id, sketches);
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
        FeatureKind::SweepProfile {
            sketch_id,
            spine_points,
            spine_sketch_3d_id,
            cut,
        } => {
            changed |= draw_sketch_selector(ui, "sweep_prof_sk_cb", sketch_id, sketches);
            changed |=
                draw_sketch_3d_selector(ui, "sweep_prof_3d_cb", spine_sketch_3d_id, sketches_3d);
            changed |= ui
                .checkbox(cut, "Als Schnitt (Material abtragen)")
                .changed();
            if let Some(s3d_id) = spine_sketch_3d_id {
                ui.colored_label(
                    CAD_GREEN,
                    RichText::new(format!("Parametrisch an 3D-Skizze #{s3d_id} gebunden")).small(),
                );
            } else {
                ui.label(
                    RichText::new(format!(
                        "Leitkurve (3D-Stuetzpunkte {}):",
                        crate::ui::i18n::active_unit_system().length_suffix()
                    ))
                    .strong()
                    .small(),
                );
                let mut remove_pt: Option<usize> = None;
                for (idx, pt) in spine_points.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(format!("P{}:", idx + 1));
                        changed |= crate::ui::i18n::drag_length_mm_prefixed(
                            ui,
                            &mut pt[0],
                            "X ",
                            1.0,
                            -5000.0..=5000.0,
                        )
                        .changed();
                        changed |= crate::ui::i18n::drag_length_mm_prefixed(
                            ui,
                            &mut pt[1],
                            "Y ",
                            1.0,
                            -5000.0..=5000.0,
                        )
                        .changed();
                        changed |= crate::ui::i18n::drag_length_mm_prefixed(
                            ui,
                            &mut pt[2],
                            "Z ",
                            1.0,
                            -5000.0..=5000.0,
                        )
                        .changed();
                        if idx >= 2 && ui.small_button("-").clicked() {
                            remove_pt = Some(idx);
                        }
                    });
                }
                if let Some(rm) = remove_pt {
                    spine_points.remove(rm);
                    changed = true;
                }
                if ui.small_button("+ Leitpunkt").clicked() {
                    let last = spine_points.last().copied().unwrap_or([0.0, 0.0, 0.0]);
                    spine_points.push([last[0], last[1] + 25.0, last[2]]);
                    changed = true;
                }
            }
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
            thread_designation,
            countersink_dia_mm,
            countersink_angle_deg,
            modeled_thread_3d,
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
                        *thread_designation = None;
                        *modeled_thread_3d = false;
                        changed = true;
                    }
                }
            });
            ui.horizontal(|ui| {
                ui.label("ISO-Gewinde:");
                let sel_txt = thread_designation
                    .as_deref()
                    .unwrap_or("Kein Gewinde")
                    .to_string();
                egui::ComboBox::from_id_salt(("hw_thread_cb", current_fid))
                    .selected_text(sel_txt)
                    .width(135.0)
                    .show_ui(ui, |ui| {
                        if ui
                            .selectable_label(thread_designation.is_none(), "Kein Gewinde")
                            .clicked()
                        {
                            *thread_designation = None;
                            *modeled_thread_3d = false;
                            changed = true;
                        }
                        for spec in ISO_THREAD_SPECS {
                            let is_sel = thread_designation.as_deref() == Some(spec.designation);
                            let lbl = format!(
                                "{} (Kern Ø{:.2}, P{:.2})",
                                spec.designation, spec.core_drill_mm, spec.pitch_mm
                            );
                            if ui.selectable_label(is_sel, lbl).clicked() {
                                *thread_designation = Some(spec.designation.to_string());
                                *diameter_mm = spec.core_drill_mm;
                                *counterbore_dia_mm = 0.0;
                                *counterbore_depth_mm = 0.0;
                                changed = true;
                            }
                        }
                    });
            });
            if thread_designation.is_some() {
                changed |= ui
                    .checkbox(modeled_thread_3d, "3D-Gewinde modellieren (Helix)")
                    .changed();
            }
            ui.horizontal(|ui| {
                ui.label("X:");
                changed |= drag_length_mm(ui, x_mm, 0.5, -2000.0..=2000.0).changed();
                ui.label("Y:");
                changed |= drag_length_mm(ui, y_mm, 0.5, -2000.0..=2000.0).changed();
            });
            ui.horizontal(|ui| {
                ui.label(t("Ø Durchmesser:", "Ø Diameter:"));
                changed |= drag_length_mm(ui, diameter_mm, 0.2, 1.0..=200.0).changed();
            });
            changed |= ui
                .checkbox(through_all, t("Durchgangsbohrung", "Through Hole"))
                .changed();
            if !*through_all {
                ui.horizontal(|ui| {
                    ui.label(t("Tiefe:", "Depth:"));
                    changed |= drag_length_mm(ui, depth_mm, 0.5, 1.0..=500.0).changed();
                });
            }
            ui.horizontal(|ui| {
                changed |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    counterbore_dia_mm,
                    t("Zyl.-Senk Ø ", "C'bore Ø "),
                    0.2,
                    0.0..=250.0,
                )
                .changed();
                changed |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    counterbore_depth_mm,
                    "T ",
                    0.2,
                    0.0..=100.0,
                )
                .changed();
            });
            ui.horizontal(|ui| {
                changed |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    countersink_dia_mm,
                    t("Kegelsenkung Ø ", "C'sink Ø "),
                    0.2,
                    0.0..=250.0,
                )
                .changed();
                changed |= ui
                    .add(
                        egui::DragValue::new(countersink_angle_deg)
                            .prefix(t("Winkel ", "Angle "))
                            .suffix("°")
                            .speed(1.0)
                            .range(30.0..=150.0),
                    )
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
            ui.horizontal(|ui| {
                ui.label(t("Teilkreis Ø:", "Bolt Circle Ø:"));
                changed |= drag_length_mm(ui, bolt_circle_dia_mm, 0.5, 5.0..=1000.0).changed();
            });
            ui.horizontal(|ui| {
                ui.label(t("Bohrung Ø:", "Hole Ø:"));
                changed |= drag_length_mm(ui, hole_dia_mm, 0.2, 1.0..=100.0).changed();
            });
            ui.horizontal(|ui| {
                changed |= ui
                    .add(
                        egui::DragValue::new(count)
                            .prefix(t("Anzahl ", "Count "))
                            .range(1..=48),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::DragValue::new(start_angle_deg)
                            .prefix("Start ")
                            .suffix("°")
                            .speed(1.0),
                    )
                    .changed();
            });
            changed |= ui
                .checkbox(through_all, t("Durch Alles", "Through All"))
                .changed();
            if !*through_all {
                ui.horizontal(|ui| {
                    ui.label(t("Tiefe:", "Depth:"));
                    changed |= drag_length_mm(ui, depth_mm, 0.5, 1.0..=500.0).changed();
                });
            }
        }
        FeatureKind::Fillet {
            edge_ids,
            edge_signatures,
            radius_mm,
            radius_end_mm,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Radius R1:", "Radius R1:"));
                changed |= drag_length_mm(ui, radius_mm, 0.1, 0.1..=25.0).changed();
            });
            let mut is_variable = radius_end_mm.is_some();
            if ui
                .checkbox(
                    &mut is_variable,
                    t("Variabler Radius (R1 -> R2)", "Variable Radius (R1 -> R2)"),
                )
                .changed()
            {
                *radius_end_mm = if is_variable {
                    Some((*radius_mm * 1.5).min(25.0))
                } else {
                    None
                };
                changed = true;
            }
            if let Some(r2) = radius_end_mm.as_mut() {
                ui.horizontal(|ui| {
                    ui.label(t("Endradius R2:", "End Radius R2:"));
                    changed |= drag_length_mm(ui, r2, 0.1, 0.1..=25.0).changed();
                });
            }
            if draw_edge_selection_box(ui, edge_ids, selected_edges) {
                edge_signatures.clear();
                changed = true;
            }
        }
        FeatureKind::Chamfer {
            edge_ids,
            edge_signatures,
            distance_mm,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Abstand (45°):", "Distance (45°):"));
                changed |= drag_length_mm(ui, distance_mm, 0.1, 0.1..=25.0).changed();
            });
            if draw_edge_selection_box(ui, edge_ids, selected_edges) {
                edge_signatures.clear();
                changed = true;
            }
        }
        FeatureKind::AsymmetricChamfer {
            edge_ids,
            edge_signatures,
            dist1_mm,
            dist2_mm,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Abstand 1:", "Distance 1:"));
                changed |= drag_length_mm(ui, dist1_mm, 0.2, 0.1..=50.0).changed();
            });
            ui.horizontal(|ui| {
                ui.label(t("Abstand 2:", "Distance 2:"));
                changed |= drag_length_mm(ui, dist2_mm, 0.2, 0.1..=50.0).changed();
            });
            if draw_edge_selection_box(ui, edge_ids, selected_edges) {
                edge_signatures.clear();
                changed = true;
            }
        }
        FeatureKind::Shell {
            remove_face_ids,
            face_signatures,
            thickness_mm,
            face_thickness_overrides,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Wandstaerke:", "Wall Thickness:"));
                changed |= drag_length_mm(ui, thickness_mm, 0.2, 0.5..=25.0).changed();
            });
            if remove_face_ids.is_empty() {
                ui.colored_label(
                    HAINBUCH_RED,
                    RichText::new(
                        "[!] Keine Oeffnungsflaeche gewaehlt - bitte Flaeche(n) im 3D-Viewport anklicken",
                    )
                    .small(),
                );
            } else {
                ui.label(
                    RichText::new(format!("Oeffnungsflaechen: {:?}", remove_face_ids)).small(),
                );
            }
            if !selected_faces.is_empty()
                && ui.small_button("Markierte Flaechen uebernehmen").clicked()
            {
                *remove_face_ids = selected_faces.to_vec();
                face_signatures.clear();
                changed = true;
            }
            ui.separator();
            ui.label(
                RichText::new(t(
                    "Multi-Wandstaerke (Flaechen-Overrides):",
                    "Multi-Thickness Overrides:",
                ))
                .small()
                .strong(),
            );
            let mut remove_idx: Option<usize> = None;
            for (idx, (ov_fid, ov_thk)) in face_thickness_overrides.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("F#{ov_fid}:"));
                    changed |= drag_length_mm(ui, ov_thk, 0.2, 0.5..=25.0).changed();
                    if ui.small_button("X").clicked() {
                        remove_idx = Some(idx);
                    }
                });
            }
            if let Some(idx) = remove_idx {
                face_thickness_overrides.remove(idx);
                changed = true;
            }
            if !selected_faces.is_empty()
                && ui
                    .small_button(t(
                        "+ Markierte Flaeche als Override",
                        "+ Add Selected Face Override",
                    ))
                    .clicked()
            {
                let default_ov = (*thickness_mm * 2.0).clamp(0.5, 25.0);
                for &fid in selected_faces {
                    if !remove_face_ids.contains(&fid)
                        && !face_thickness_overrides.iter().any(|(f, _)| *f == fid)
                    {
                        face_thickness_overrides.push((fid, default_ov));
                        changed = true;
                    }
                }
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
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                bottom_dia_mm,
                t("Unten Ø ", "Bottom Ø "),
                0.5,
                0.5..=2000.0,
            )
            .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                mid_dia_mm,
                t("Mitte Ø ", "Mid Ø "),
                0.5,
                0.5..=2000.0,
            )
            .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                top_dia_mm,
                t("Oben Ø ", "Top Ø "),
                0.5,
                0.5..=2000.0,
            )
            .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                height_mm,
                t("Hoehe ", "Height "),
                0.5,
                0.5..=2000.0,
            )
            .changed();
            changed |= ui
                .checkbox(ruled, t("Regelflaeche (gerade)", "Ruled surface"))
                .changed();
        }
        FeatureKind::MirrorBody { plane, fuse } => {
            changed |= draw_plane_editor(ui, plane);
            changed |= ui
                .checkbox(fuse, t("Mit Original verschmelzen", "Merge with original"))
                .changed();
        }
        FeatureKind::SweepPipe {
            spine_points,
            spine_sketch_3d_id,
            outer_dia_mm,
            wall_mm,
            cut,
        } => {
            changed |=
                draw_sketch_3d_selector(ui, "sweep_pipe_3d_cb", spine_sketch_3d_id, sketches_3d);
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                outer_dia_mm,
                t("Aussen-Ø ", "Outer-Ø "),
                0.5,
                1.0..=500.0,
            )
            .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                wall_mm,
                t("Wand ", "Wall "),
                0.2,
                0.0..=200.0,
            )
            .changed();
            changed |= ui
                .checkbox(cut, t("Als Kanal ausschneiden", "Cut as channel"))
                .changed();
            if let Some(s3d_id) = spine_sketch_3d_id {
                ui.colored_label(
                    CAD_GREEN,
                    RichText::new(format!("Parametrisch an 3D-Skizze #{s3d_id} gebunden")).small(),
                );
            } else {
                ui.label(
                    RichText::new(format!(
                        "Leitkurve (3D-Stuetzpunkte {}):",
                        crate::ui::i18n::active_unit_system().length_suffix()
                    ))
                    .strong()
                    .small(),
                );
                let mut remove_pt: Option<usize> = None;
                for (idx, pt) in spine_points.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(format!("P{}:", idx + 1));
                        changed |= crate::ui::i18n::drag_length_mm_prefixed(
                            ui,
                            &mut pt[0],
                            "X ",
                            1.0,
                            -5000.0..=5000.0,
                        )
                        .changed();
                        changed |= crate::ui::i18n::drag_length_mm_prefixed(
                            ui,
                            &mut pt[1],
                            "Y ",
                            1.0,
                            -5000.0..=5000.0,
                        )
                        .changed();
                        changed |= crate::ui::i18n::drag_length_mm_prefixed(
                            ui,
                            &mut pt[2],
                            "Z ",
                            1.0,
                            -5000.0..=5000.0,
                        )
                        .changed();
                        if idx >= 2 && ui.small_button("-").clicked() {
                            remove_pt = Some(idx);
                        }
                    });
                }
                if let Some(rm) = remove_pt {
                    spine_points.remove(rm);
                    changed = true;
                }
                if ui.small_button("+ Leitpunkt").clicked() {
                    let last = spine_points.last().copied().unwrap_or([0.0, 0.0, 0.0]);
                    spine_points.push([last[0], last[1] + 25.0, last[2]]);
                    changed = true;
                }
            }
        }
        FeatureKind::Draft {
            neutral_plane,
            angle_deg,
        } => {
            changed |= draw_plane_editor(ui, neutral_plane);
            changed |= ui
                .add(
                    egui::DragValue::new(angle_deg)
                        .prefix("Winkel ")
                        .suffix("°")
                        .speed(0.5)
                        .range(-25.0..=25.0),
                )
                .changed();
        }
        FeatureKind::LinearPattern {
            count_x,
            spacing_x_mm,
            count_z,
            spacing_z_mm,
        } => {
            changed |= ui
                .add(
                    egui::DragValue::new(count_x)
                        .prefix("X Anz. ")
                        .range(1..=10),
                )
                .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                spacing_x_mm,
                "dX ",
                0.5,
                -5000.0..=5000.0,
            )
            .changed();
            changed |= ui
                .add(
                    egui::DragValue::new(count_z)
                        .prefix("Z Anz. ")
                        .range(1..=10),
                )
                .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                spacing_z_mm,
                "dZ ",
                0.5,
                -5000.0..=5000.0,
            )
            .changed();
        }
        FeatureKind::CircularBodyPattern {
            count,
            total_angle_deg,
            ..
        } => {
            changed |= ui
                .add(egui::DragValue::new(count).prefix("Anz. ").range(1..=24))
                .changed();
            changed |= ui
                .add(
                    egui::DragValue::new(total_angle_deg)
                        .prefix(t("Winkel ", "Angle "))
                        .suffix("°"),
                )
                .changed();
        }
        FeatureKind::Rib {
            thickness_mm,
            height_mm,
            ..
        } => {
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                thickness_mm,
                t("Dicke ", "Thickness "),
                0.2,
                0.2..=500.0,
            )
            .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                height_mm,
                t("Hoehe ", "Height "),
                0.5,
                0.5..=1000.0,
            )
            .changed();
        }
        FeatureKind::MultiSketchLoft { ruled, .. } => {
            changed |= ui.checkbox(ruled, "Regelflaeche").changed();
        }
        FeatureKind::ImportedStep { path } => {
            ui.label(format!("Quelle: {}", path.display()));
        }
        FeatureKind::RefPlane {
            plane,
            definition,
            visible,
        } => {
            changed |= ui.checkbox(visible, "Im 3D-Viewport sichtbar").changed();
            ui.add_space(4.0);

            let def = definition.get_or_insert_with(|| RefPlaneDef::OffsetAngle {
                parent_plane_id: None,
                base: plane.base,
                offset_mm: plane.offset_mm,
                angle_deg: plane.angle_deg,
                angle_v_deg: 0.0,
            });

            let cur_mode: u8 = match def {
                RefPlaneDef::OffsetAngle { .. } => 0,
                RefPlaneDef::ParallelToFace { .. } => 1,
                RefPlaneDef::MidplaneBetweenFaces { .. } => 2,
                RefPlaneDef::TangentToCylinder { .. } => 3,
                RefPlaneDef::ThroughThreePoints { .. } => 4,
            };
            ui.label(RichText::new("Definitionstyp:").small().strong());
            ui.horizontal_wrapped(|ui| {
                if ui
                    .selectable_label(cur_mode == 0, "Versatz/Winkel")
                    .clicked()
                    && cur_mode != 0
                {
                    *def = RefPlaneDef::OffsetAngle {
                        parent_plane_id: None,
                        base: plane.base,
                        offset_mm: plane.offset_mm,
                        angle_deg: plane.angle_deg,
                        angle_v_deg: 0.0,
                    };
                    changed = true;
                }
                if ui
                    .selectable_label(cur_mode == 1, "Parallel Flaeche")
                    .clicked()
                    && cur_mode != 1
                {
                    let pick_f = selected_faces
                        .last()
                        .and_then(|&fid| mesh.faces.iter().find(|f| f.id == fid && f.is_planar))
                        .or_else(|| mesh.faces.iter().find(|f| f.is_planar && f.normal[1] > 0.9))
                        .or_else(|| mesh.faces.iter().find(|f| f.is_planar));
                    let (fid, sig) = pick_f
                        .map(|f| (f.id, FaceSignature::from(f)))
                        .unwrap_or((0, FaceSignature::default()));
                    *def = RefPlaneDef::ParallelToFace {
                        face_id: fid,
                        face_signature: sig,
                        offset_mm: 15.0,
                    };
                    changed = true;
                }
                if ui.selectable_label(cur_mode == 2, "Mittelebene").clicked() && cur_mode != 2 {
                    let mut planar: Vec<_> = mesh.faces.iter().filter(|f| f.is_planar).collect();
                    let f1 = selected_faces
                        .first()
                        .and_then(|&id| mesh.faces.iter().find(|f| f.id == id && f.is_planar))
                        .or_else(|| planar.first().copied());
                    let f2 = selected_faces
                        .get(1)
                        .and_then(|&id| mesh.faces.iter().find(|f| f.id == id && f.is_planar))
                        .or_else(|| {
                            planar.retain(|f| f1.map(|a| a.id != f.id).unwrap_or(true));
                            planar.first().copied()
                        });
                    let (id1, sig1) = f1
                        .map(|f| (f.id, FaceSignature::from(f)))
                        .unwrap_or((0, FaceSignature::default()));
                    let (id2, sig2) = f2
                        .map(|f| (f.id, FaceSignature::from(f)))
                        .unwrap_or((0, FaceSignature::default()));
                    *def = RefPlaneDef::MidplaneBetweenFaces {
                        face1_id: id1,
                        face1_signature: sig1,
                        face2_id: id2,
                        face2_signature: sig2,
                    };
                    changed = true;
                }
                if ui.selectable_label(cur_mode == 3, "Tangential").clicked() && cur_mode != 3 {
                    let pick_c = selected_faces
                        .last()
                        .and_then(|&fid| {
                            mesh.faces.iter().find(|f| f.id == fid && f.is_cylindrical)
                        })
                        .or_else(|| mesh.faces.iter().find(|f| f.is_cylindrical));
                    let (fid, sig) = pick_c
                        .map(|f| (f.id, FaceSignature::from(f)))
                        .unwrap_or((0, FaceSignature::default()));
                    *def = RefPlaneDef::TangentToCylinder {
                        face_id: fid,
                        face_signature: sig,
                        angle_deg: 0.0,
                    };
                    changed = true;
                }
                if ui.selectable_label(cur_mode == 4, "3 Punkte").clicked() && cur_mode != 4 {
                    *def = RefPlaneDef::ThroughThreePoints {
                        p1: [0.0, 0.0, 0.0],
                        p2: [50.0, 0.0, 0.0],
                        p3: [0.0, 40.0, 30.0],
                    };
                    changed = true;
                }
            });
            ui.separator();

            match def {
                RefPlaneDef::OffsetAngle {
                    parent_plane_id,
                    base,
                    offset_mm,
                    angle_deg,
                    angle_v_deg,
                } => {
                    let parent_lbl = match parent_plane_id {
                        None => base.label().to_string(),
                        Some(pid) => ref_planes
                            .iter()
                            .find(|(id, _)| *id == *pid)
                            .map(|(id, n)| format!("#{id} {n}"))
                            .unwrap_or_else(|| format!("Ref-Ebene #{pid}")),
                    };
                    ui.horizontal(|ui| {
                        ui.label("Bezugsebene:");
                        egui::ComboBox::from_id_salt(("rp_parent_cb", current_fid))
                            .selected_text(parent_lbl)
                            .show_ui(ui, |ui| {
                                for bp in BasePlane::ALL_SIX {
                                    let is_sel = parent_plane_id.is_none() && *base == bp;
                                    if ui.selectable_label(is_sel, bp.label()).clicked() {
                                        *parent_plane_id = None;
                                        *base = bp;
                                        plane.base = bp;
                                        changed = true;
                                    }
                                }
                                if !ref_planes.is_empty() {
                                    ui.separator();
                                    for (pid, pname) in ref_planes {
                                        if Some(*pid) == current_fid {
                                            continue;
                                        }
                                        if ui
                                            .selectable_value(
                                                parent_plane_id,
                                                Some(*pid),
                                                format!("Ref #{pid}: {pname}"),
                                            )
                                            .changed()
                                        {
                                            changed = true;
                                        }
                                    }
                                }
                            });
                    });
                    ui.horizontal(|ui| {
                        ui.label(t("Versatz:", "Offset:"));
                        if crate::ui::i18n::drag_length_mm(ui, offset_mm, 0.5, -10000.0..=10000.0)
                            .changed()
                        {
                            plane.offset_mm = *offset_mm;
                            changed = true;
                        }
                    });
                    ui.horizontal(|ui| {
                        ui.label("Drehung U:");
                        if ui
                            .add(
                                egui::DragValue::new(angle_deg)
                                    .speed(0.5)
                                    .range(-180.0..=180.0)
                                    .suffix("°"),
                            )
                            .changed()
                        {
                            plane.angle_deg = *angle_deg;
                            changed = true;
                        }
                        ui.label("V:");
                        if ui
                            .add(
                                egui::DragValue::new(angle_v_deg)
                                    .speed(0.5)
                                    .range(-180.0..=180.0)
                                    .suffix("°"),
                            )
                            .changed()
                        {
                            changed = true;
                        }
                    });
                }
                RefPlaneDef::ParallelToFace {
                    face_id,
                    face_signature,
                    offset_mm,
                } => {
                    ui.label(
                        RichText::new(format!(
                            "Referenzflaeche: #{face_id} (planar, Topologie-Name)"
                        ))
                        .small(),
                    );
                    if let Some(&sfid) = selected_faces.last() {
                        if let Some(fm) = mesh.faces.iter().find(|f| f.id == sfid && f.is_planar) {
                            if ui
                                .small_button(format!("Markierte Planflaeche #{sfid} uebernehmen"))
                                .clicked()
                            {
                                *face_id = sfid;
                                *face_signature = FaceSignature::from(fm);
                                changed = true;
                            }
                        }
                    } else {
                        ui.label(
                            RichText::new("Tipp: Klicke eine planare Flaeche im 3D-Viewport.")
                                .small()
                                .color(CAD_MUTED),
                        );
                    }
                    ui.horizontal(|ui| {
                        ui.label(t("Abstand:", "Distance:"));
                        if crate::ui::i18n::drag_length_mm(ui, offset_mm, 0.5, -10000.0..=10000.0)
                            .changed()
                        {
                            plane.offset_mm = *offset_mm;
                            changed = true;
                        }
                    });
                }
                RefPlaneDef::MidplaneBetweenFaces {
                    face1_id,
                    face1_signature,
                    face2_id,
                    face2_signature,
                } => {
                    ui.label(
                        RichText::new(format!(
                            "Flaeche 1: #{face1_id}   |   Flaeche 2: #{face2_id}"
                        ))
                        .small(),
                    );
                    ui.label(
                        RichText::new(
                            "Strg+Klick auf 2 planare Flaechen im 3D-Viewport oder einzeln setzen:",
                        )
                        .small()
                        .color(CAD_MUTED),
                    );
                    if let Some(&sfid) = selected_faces.last() {
                        if let Some(fm) = mesh.faces.iter().find(|f| f.id == sfid && f.is_planar) {
                            ui.horizontal(|ui| {
                                if ui
                                    .small_button(format!("Als Flaeche 1 (#{sfid})"))
                                    .clicked()
                                {
                                    *face1_id = sfid;
                                    *face1_signature = FaceSignature::from(fm);
                                    changed = true;
                                }
                                if ui
                                    .small_button(format!("Als Flaeche 2 (#{sfid})"))
                                    .clicked()
                                {
                                    *face2_id = sfid;
                                    *face2_signature = FaceSignature::from(fm);
                                    changed = true;
                                }
                            });
                        }
                    }
                }
                RefPlaneDef::TangentToCylinder {
                    face_id,
                    face_signature,
                    angle_deg,
                } => {
                    ui.label(
                        RichText::new(format!("Zylinderflaeche: #{face_id} (Topologie-Name)"))
                            .small(),
                    );
                    if let Some(&sfid) = selected_faces.last() {
                        if let Some(fm) =
                            mesh.faces.iter().find(|f| f.id == sfid && f.is_cylindrical)
                        {
                            if ui
                                .small_button(format!(
                                    "Zylinder #{sfid} (Ø{:.1}) uebernehmen",
                                    fm.radius_mm * 2.0
                                ))
                                .clicked()
                            {
                                *face_id = sfid;
                                *face_signature = FaceSignature::from(fm);
                                changed = true;
                            }
                        }
                    } else {
                        ui.label(
                            RichText::new("Tipp: Klicke eine zylindrische Flaeche im 3D-Viewport.")
                                .small()
                                .color(CAD_MUTED),
                        );
                    }
                    ui.horizontal(|ui| {
                        ui.label("Umfangswinkel:");
                        changed |= ui
                            .add(
                                egui::DragValue::new(angle_deg)
                                    .speed(1.0)
                                    .range(-360.0..=360.0)
                                    .suffix("°"),
                            )
                            .changed();
                    });
                }
                RefPlaneDef::ThroughThreePoints { p1, p2, p3 } => {
                    for (lbl, pt) in [
                        ("P1", p1.as_mut()),
                        ("P2", p2.as_mut()),
                        ("P3", p3.as_mut()),
                    ] {
                        ui.horizontal(|ui| {
                            ui.label(RichText::new(lbl).strong());
                            changed |= drag_length_mm_prefixed(
                                ui,
                                &mut pt[0],
                                "X ",
                                0.5,
                                -10_000.0..=10_000.0,
                            )
                            .changed();
                            changed |= drag_length_mm_prefixed(
                                ui,
                                &mut pt[1],
                                "Y ",
                                0.5,
                                -10_000.0..=10_000.0,
                            )
                            .changed();
                            changed |= drag_length_mm_prefixed(
                                ui,
                                &mut pt[2],
                                "Z ",
                                0.5,
                                -10_000.0..=10_000.0,
                            )
                            .changed();
                        });
                    }
                    if PlaneFrame::from_three_points(*p1, *p2, *p3).is_none() {
                        ui.colored_label(
                            HAINBUCH_RED,
                            RichText::new("Punkte sind kollinear - keine Ebene definierbar")
                                .small(),
                        );
                    }
                }
            }
        }
        FeatureKind::RefAxis { origin, direction } => {
            ui.label(format!(
                "Ursprung ({}):",
                active_unit_system().length_suffix()
            ));
            ui.horizontal(|ui| {
                changed |=
                    drag_length_mm_prefixed(ui, &mut origin[0], "X ", 0.5, -10_000.0..=10_000.0)
                        .changed();
                changed |=
                    drag_length_mm_prefixed(ui, &mut origin[1], "Y ", 0.5, -10_000.0..=10_000.0)
                        .changed();
                changed |=
                    drag_length_mm_prefixed(ui, &mut origin[2], "Z ", 0.5, -10_000.0..=10_000.0)
                        .changed();
            });
            ui.label("Richtung:");
            ui.horizontal(|ui| {
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut direction[0])
                            .prefix("X ")
                            .speed(0.05),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut direction[1])
                            .prefix("Y ")
                            .speed(0.05),
                    )
                    .changed();
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut direction[2])
                            .prefix("Z ")
                            .speed(0.05),
                    )
                    .changed();
            });
        }
        FeatureKind::RefPoint { position } => {
            ui.label(format!(
                "Position ({}):",
                active_unit_system().length_suffix()
            ));
            ui.horizontal(|ui| {
                changed |=
                    drag_length_mm_prefixed(ui, &mut position[0], "X ", 0.5, -10_000.0..=10_000.0)
                        .changed();
                changed |=
                    drag_length_mm_prefixed(ui, &mut position[1], "Y ", 0.5, -10_000.0..=10_000.0)
                        .changed();
                changed |=
                    drag_length_mm_prefixed(ui, &mut position[2], "Z ", 0.5, -10_000.0..=10_000.0)
                        .changed();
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
                changed |= ui
                    .selectable_value(op, BooleanOp::Fuse, "Vereinen")
                    .changed();
                changed |= ui
                    .selectable_value(op, BooleanOp::Cut, "Abziehen")
                    .changed();
                changed |= ui
                    .selectable_value(op, BooleanOp::Common, "Schnittmenge")
                    .changed();
            });
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                depth_mm,
                t("Tiefe ", "Depth "),
                0.5,
                0.5..=500.0,
            )
            .changed();
            changed |= ui
                .checkbox(symmetric, t("Symmetrisch", "Symmetric"))
                .changed();
        }
        FeatureKind::Thread {
            face_id,
            face_signature,
            plane,
            x_mm,
            y_mm,
            designation,
            nominal_dia_mm,
            pitch_mm,
            length_mm,
            through_all,
            is_internal,
            left_hand,
            modeled_3d,
            add_chamfer_lead,
        } => {
            // Cylindrical face capture (topological signature)
            ui.label(
                RichText::new(if *face_id != 0 {
                    format!("Zylinderflaeche: #{face_id} (Topologie gebunden)")
                } else {
                    "Zylinderflaeche: (keine - Ebene + X/Y Fallback)".to_string()
                })
                .small()
                .strong(),
            );
            if let Some(&sfid) = selected_faces.last() {
                if let Some(fm) = mesh.faces.iter().find(|f| f.id == sfid && f.is_cylindrical) {
                    let dia = fm.radius_mm * 2.0;
                    let kind_txt = if fm.is_internal { "Innen" } else { "Aussen" };
                    if ui
                        .small_button(format!(
                            "Zylinder #{sfid} (Ø{dia:.2}, {kind_txt}) uebernehmen"
                        ))
                        .clicked()
                    {
                        *face_id = sfid;
                        *face_signature = Some(FaceSignature::from(fm));
                        *is_internal = fm.is_internal;
                        if let Some((_, _, t_min, t_max)) = cylinder_face_axial_interval(fm, mesh) {
                            let span = (t_max - t_min).abs();
                            if span > 1.0 {
                                *length_mm = (span * 10.0).round() / 10.0;
                            }
                        }
                        let matched = if fm.is_internal {
                            match_internal_core_diameter(dia, 0.25)
                                .or_else(|| match_external_nominal_diameter(dia, 0.25))
                        } else {
                            match_external_nominal_diameter(dia, 0.35)
                        };
                        if let Some(spec) = matched {
                            *designation = spec.designation.to_string();
                            *nominal_dia_mm = spec.nominal_dia_mm;
                            *pitch_mm = spec.pitch_mm;
                        }
                        changed = true;
                    }
                }
            } else if *face_id == 0 {
                ui.label(
                    RichText::new("Tipp: Klicke eine zylindrische Flaeche im 3D-Viewport.")
                        .small()
                        .color(CAD_MUTED),
                );
            }
            ui.separator();

            // ISO / DIN Thread Spec ComboBox
            ui.horizontal(|ui| {
                ui.label("ISO-Gewinde:");
                egui::ComboBox::from_id_salt(("thread_spec_cb", current_fid))
                    .selected_text(designation.as_str())
                    .width(135.0)
                    .show_ui(ui, |ui| {
                        for spec in ISO_THREAD_SPECS {
                            let is_sel = designation == spec.designation;
                            let lbl = format!(
                                "{} (Ø{:.1} x {:.2}, Kern Ø{:.2})",
                                spec.designation,
                                spec.nominal_dia_mm,
                                spec.pitch_mm,
                                spec.core_drill_mm
                            );
                            if ui.selectable_label(is_sel, lbl).clicked() {
                                *designation = spec.designation.to_string();
                                *nominal_dia_mm = spec.nominal_dia_mm;
                                *pitch_mm = spec.pitch_mm;
                                changed = true;
                            }
                        }
                    });
            });

            // Internal / External toggle
            ui.horizontal(|ui| {
                changed |= ui
                    .selectable_value(is_internal, true, "Innengewinde")
                    .changed();
                changed |= ui
                    .selectable_value(is_internal, false, "Aussengewinde")
                    .changed();
            });

            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                nominal_dia_mm,
                t("Nenn-Ø ", "Nom-Ø "),
                0.2,
                1.0..=200.0,
            )
            .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                pitch_mm,
                t("Steigung P ", "Pitch P "),
                0.05,
                0.2..=10.0,
            )
            .changed();
            changed |= ui
                .checkbox(through_all, t("Durchgehend", "Through all"))
                .changed();
            if !*through_all {
                changed |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    length_mm,
                    t("Laenge ", "Length "),
                    0.5,
                    1.0..=500.0,
                )
                .changed();
            }
            changed |= ui
                .checkbox(left_hand, t("Linksgewinde (LH)", "Left-hand (LH)"))
                .changed();
            changed |= ui
                .checkbox(modeled_3d, t("3D-Helix modellieren", "Model 3D helix"))
                .changed();
            changed |= ui
                .checkbox(add_chamfer_lead, t("Einfuehrfase", "Lead-in chamfer"))
                .changed();

            if *face_id == 0 {
                ui.separator();
                changed |= draw_plane_editor(ui, plane);
                ui.horizontal(|ui| {
                    changed |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        x_mm,
                        "X ",
                        0.5,
                        -5000.0..=5000.0,
                    )
                    .changed();
                    changed |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        y_mm,
                        "Y ",
                        0.5,
                        -5000.0..=5000.0,
                    )
                    .changed();
                });
            }
        }
        FeatureKind::Knurl {
            face_id,
            face_signature,
            plane,
            pattern,
            pitch_mm,
            length_mm,
            offset_mm,
            depth_mm,
            modeled_3d,
        } => {
            ui.label(
                RichText::new(if *face_id != 0 {
                    format!("Zylinderflaeche: #{face_id}")
                } else {
                    "Zylinderflaeche: (keine gewaehlt)".to_string()
                })
                .small()
                .strong(),
            );
            if let Some(&sfid) = selected_faces.last() {
                if let Some(fm) = mesh.faces.iter().find(|f| f.id == sfid && f.is_cylindrical) {
                    if ui
                        .small_button(format!(
                            "Zylinder #{sfid} (Ø{:.2}) uebernehmen",
                            fm.radius_mm * 2.0
                        ))
                        .clicked()
                    {
                        *face_id = sfid;
                        *face_signature = Some(FaceSignature::from(fm));
                        if let Some((_, _, t_min, t_max)) = cylinder_face_axial_interval(fm, mesh) {
                            let span = (t_max - t_min).abs();
                            if span > 1.0 {
                                *length_mm = (span * 10.0).round() / 10.0;
                            }
                        }
                        changed = true;
                    }
                }
            }
            ui.separator();

            // DIN 82 Pattern ComboBox (strictly ASCII/Latin-1 labels)
            let pat_label = |p: KnurlPattern| -> &'static str {
                match p {
                    KnurlPattern::StraightRAA => "RAA - Parallel",
                    KnurlPattern::DiamondRGE => "RGE - Kreuzraendel",
                    KnurlPattern::LeftRBL => "RBL - Links (-30°)",
                    KnurlPattern::RightRBR => "RBR - Rechts (+30°)",
                }
            };
            ui.horizontal(|ui| {
                ui.label("DIN 82 Form:");
                egui::ComboBox::from_id_salt(("knurl_pat_cb", current_fid))
                    .selected_text(pat_label(*pattern))
                    .width(140.0)
                    .show_ui(ui, |ui| {
                        for p in KnurlPattern::ALL {
                            if ui.selectable_label(*pattern == p, pat_label(p)).clicked() {
                                *pattern = p;
                                changed = true;
                            }
                        }
                    });
            });
            ui.label(
                RichText::new(format!("Zeichnung: {}", pattern.din82_callout(*pitch_mm)))
                    .small()
                    .color(CAD_BLUE),
            );
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Teilung t:").small());
                for p in DIN82_PITCHES_MM {
                    let is_sel = (*pitch_mm - p).abs() < 0.02;
                    if ui.selectable_label(is_sel, format!("{p:.1}")).clicked() {
                        *pitch_mm = p;
                        changed = true;
                    }
                }
            });
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                length_mm,
                t("Laenge ", "Length "),
                0.5,
                1.0..=500.0,
            )
            .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                offset_mm,
                t("Versatz ", "Offset "),
                0.5,
                -5000.0..=5000.0,
            )
            .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                depth_mm,
                t("Tiefe ", "Depth "),
                0.05,
                0.05..=2.0,
            )
            .changed();
            changed |= ui.checkbox(modeled_3d, "3D modellieren (OCCT)").changed();
            if *face_id == 0 {
                ui.separator();
                changed |= draw_plane_editor(ui, plane);
            }
        }
        FeatureKind::Groove {
            face_id,
            face_signature,
            plane,
            offset_mm,
            width_mm,
            depth_mm,
            is_internal,
        } => {
            ui.label(
                RichText::new(if *face_id != 0 {
                    format!("Zylinderflaeche: #{face_id}")
                } else {
                    "Zylinderflaeche: (keine gewaehlt)".to_string()
                })
                .small()
                .strong(),
            );
            if let Some(&sfid) = selected_faces.last() {
                if let Some(fm) = mesh.faces.iter().find(|f| f.id == sfid && f.is_cylindrical) {
                    if ui
                        .small_button(format!(
                            "Zylinder #{sfid} (Ø{:.2}) uebernehmen",
                            fm.radius_mm * 2.0
                        ))
                        .clicked()
                    {
                        *face_id = sfid;
                        *face_signature = Some(FaceSignature::from(fm));
                        *is_internal = fm.is_internal;
                        changed = true;
                    }
                }
            }
            ui.separator();
            ui.horizontal(|ui| {
                changed |= ui
                    .selectable_value(is_internal, false, "Aussen-Einstich")
                    .changed();
                changed |= ui
                    .selectable_value(is_internal, true, "Innen-Nut")
                    .changed();
            });
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                width_mm,
                t("Breite ", "Width "),
                0.1,
                0.2..=100.0,
            )
            .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                depth_mm,
                t("Tiefe ", "Depth "),
                0.1,
                0.1..=50.0,
            )
            .changed();
            changed |= crate::ui::i18n::drag_length_mm_prefixed(
                ui,
                offset_mm,
                t("Versatz ", "Offset "),
                0.5,
                -5000.0..=5000.0,
            )
            .changed();
            if *face_id == 0 {
                ui.separator();
                changed |= draw_plane_editor(ui, plane);
            }
        }
        FeatureKind::DeleteFace {
            face_ids,
            face_signatures,
        } => {
            ui.label(
                RichText::new(
                    "B-Rep Defeaturing: Entfernt ausgewaehlte Flaechen (Bohrungen, Fasen, Verrundungen, Taschen) und schliesst die umgebenden analytischen Flaechen.",
                )
                .small()
                .color(CAD_MUTED),
            );
            ui.add_space(4.0);
            if face_ids.is_empty() {
                ui.colored_label(
                    HAINBUCH_RED,
                    RichText::new(
                        "[!] Keine Flaeche gewaehlt - bitte Flaeche(n) im 3D-Viewport anklicken",
                    )
                    .small(),
                );
            } else {
                ui.label(
                    RichText::new(format!(
                        "Zu loeschende Flaechen ({}): {:?}",
                        face_ids.len(),
                        face_ids
                    ))
                    .small()
                    .strong(),
                );
                for &fid in face_ids.iter().take(8) {
                    if let Some(fi) = mesh.faces.iter().find(|f| f.id == fid) {
                        ui.label(
                            RichText::new(format!(
                                "  - Flaeche #{fid} ({}, {:.1} mm²)",
                                surface_kind_label_de(fi.surface_type),
                                fi.area_mm2
                            ))
                            .small()
                            .color(CAD_MUTED),
                        );
                    }
                }
            }
            ui.horizontal_wrapped(|ui| {
                if !selected_faces.is_empty()
                    && ui
                        .small_button(format!("+ {} markierte hinzufuegen", selected_faces.len()))
                        .clicked()
                {
                    for &fid in selected_faces {
                        if !face_ids.contains(&fid) {
                            face_ids.push(fid);
                            changed = true;
                        }
                    }
                    if changed {
                        *face_signatures = face_ids
                            .iter()
                            .filter_map(|&fid| mesh.faces.iter().find(|f| f.id == fid))
                            .map(FaceSignature::from)
                            .collect();
                    }
                }
                if !selected_faces.is_empty() && ui.small_button("Auswahl ersetzen").clicked() {
                    *face_ids = selected_faces.to_vec();
                    *face_signatures = face_ids
                        .iter()
                        .filter_map(|&fid| mesh.faces.iter().find(|f| f.id == fid))
                        .map(FaceSignature::from)
                        .collect();
                    changed = true;
                }
                if !face_ids.is_empty() && ui.small_button("Leeren").clicked() {
                    face_ids.clear();
                    face_signatures.clear();
                    changed = true;
                }
            });
        }
        FeatureKind::MoveFace {
            face_id,
            face_signature,
            offset_mm,
        } => {
            let face_meta = mesh.faces.iter().find(|f| f.id == *face_id);
            let face_desc = if *face_id == 0 {
                "Flaeche: (keine gewaehlt)".to_string()
            } else if let Some(fi) = face_meta {
                if fi.is_cylindrical {
                    format!(
                        "Flaeche #{face_id} (Zylinder, Ø{:.2} mm)",
                        fi.radius_mm * 2.0
                    )
                } else {
                    format!(
                        "Flaeche #{face_id} ({})",
                        surface_kind_label_de(fi.surface_type)
                    )
                }
            } else {
                format!("Flaeche #{face_id}")
            };
            ui.label(RichText::new(face_desc).small().strong());
            if let Some(&sfid) = selected_faces.last() {
                if sfid != *face_id {
                    if let Some(fm) = mesh
                        .faces
                        .iter()
                        .find(|f| f.id == sfid && (f.is_planar || f.is_cylindrical))
                    {
                        if ui
                            .small_button(format!("Flaeche #{sfid} uebernehmen"))
                            .clicked()
                        {
                            *face_id = sfid;
                            *face_signature = Some(FaceSignature::from(fm));
                            changed = true;
                        }
                    }
                }
            }
            ui.separator();
            ui.horizontal(|ui| {
                changed |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    offset_mm,
                    t("Versatz ", "Offset "),
                    0.5,
                    -500.0..=500.0,
                )
                .changed();
                if ui
                    .small_button("+/-")
                    .on_hover_text("Richtung umkehren (Vorzeichen wechseln)")
                    .clicked()
                {
                    *offset_mm = -*offset_mm;
                    changed = true;
                }
            });
            ui.label(
                RichText::new(
                    "Positiv = nach aussen verschieben, negativ = nach innen. Planare Flaechen lassen sich direkt am 3D-Pfeil ziehen.",
                )
                .small()
                .color(CAD_MUTED),
            );
        }
        FeatureKind::SplitFace {
            face_id,
            face_signature,
            plane,
            plane_feature_id,
        } => {
            let face_meta = mesh.faces.iter().find(|f| f.id == *face_id);
            let face_desc = if *face_id == 0 {
                "Zielflaeche: (keine gewaehlt)".to_string()
            } else if let Some(fi) = face_meta {
                format!(
                    "Zielflaeche #{face_id} ({})",
                    surface_kind_label_de(fi.surface_type)
                )
            } else {
                format!("Zielflaeche #{face_id}")
            };
            ui.label(RichText::new(face_desc).small().strong());
            if let Some(&sfid) = selected_faces.last() {
                if sfid != *face_id {
                    if let Some(fm) = mesh.faces.iter().find(|f| f.id == sfid) {
                        if ui
                            .small_button(format!("Flaeche #{sfid} uebernehmen"))
                            .clicked()
                        {
                            *face_id = sfid;
                            *face_signature = Some(FaceSignature::from(fm));
                            changed = true;
                        }
                    }
                }
            }
            ui.separator();
            ui.label(RichText::new("Teilungsebene:").small().strong());
            if !ref_planes.is_empty() || plane_feature_id.is_some() {
                let bind_label = match plane_feature_id {
                    None => format!("Standard ({})", plane.base.short_label()),
                    Some(pid) => ref_planes
                        .iter()
                        .find(|(id, _)| *id == *pid)
                        .map(|(id, n)| format!("Ref-Ebene #{id} {n}"))
                        .unwrap_or_else(|| format!("Ref-Ebene #{pid}")),
                };
                ui.horizontal(|ui| {
                    ui.label("Bezug:");
                    egui::ComboBox::from_id_salt(("split_ref_plane_cb", current_fid))
                        .selected_text(bind_label)
                        .show_ui(ui, |ui| {
                            if ui
                                .selectable_value(
                                    plane_feature_id,
                                    None,
                                    "Standard-Ebene (6 Ebenen)",
                                )
                                .changed()
                            {
                                changed = true;
                            }
                            for (pid, pname) in ref_planes {
                                if ui
                                    .selectable_value(
                                        plane_feature_id,
                                        Some(*pid),
                                        format!("#{pid} {pname}"),
                                    )
                                    .changed()
                                {
                                    changed = true;
                                }
                            }
                        });
                });
            }
            if let Some(pid) = plane_feature_id {
                ui.colored_label(
                    CAD_GREEN,
                    RichText::new(format!("Parametrisch an Ref-Ebene #{pid} gebunden")).small(),
                );
            } else {
                changed |= draw_plane_editor(ui, plane);
            }
        }
        FeatureKind::DeepHeal => {
            ui.label(
                RichText::new(
                    "Mehrstufige B-Rep Geometrieheilung: ShapeFix_Shape, Wireframe-Reparatur, Kleinflaechen-Bereinigung und Domain-Vereinigung.",
                )
                .small()
                .color(CAD_MUTED),
            );
            ui.separator();
            ui.label(
                RichText::new(format!(
                    "Aktueller Koerper: {} Flaechen, {} Kanten",
                    mesh.faces.len(),
                    mesh.edges.len()
                ))
                .small()
                .strong(),
            );
            if let Some(rep) = heal_report {
                ui.add_space(4.0);
                let col = if rep.is_valid_after {
                    CAD_GREEN
                } else {
                    HAINBUCH_RED
                };
                ui.colored_label(
                    col,
                    RichText::new(format!(
                        "Ergebnis: {} -> {} Flaechen | {} -> {} Kanten",
                        rep.before_faces, rep.after_faces, rep.before_edges, rep.after_edges
                    ))
                    .small()
                    .strong(),
                );
                ui.label(
                    RichText::new(format!(
                        "Gueltig: {} -> {} | Volumen: {:.1} -> {:.1} mm³",
                        if rep.was_valid_before { "Ja" } else { "Nein" },
                        if rep.is_valid_after { "Ja" } else { "Nein" },
                        rep.volume_before,
                        rep.volume_after
                    ))
                    .small()
                    .color(CAD_MUTED),
                );
                if !rep.error.is_empty() {
                    ui.colored_label(HAINBUCH_RED, RichText::new(&rep.error).small());
                }
            }
        }
        FeatureKind::Sketch3D { sketch } => {
            changed |= draw_sketch_3d_editor(ui, sketch);
        }
        FeatureKind::SheetMetal { part } => {
            ui.label(
                RichText::new("Blechparameter (DIN 6935):")
                    .strong()
                    .small()
                    .color(CAD_NAVY),
            );
            ui.horizontal(|ui| {
                ui.label(t("Breite X:", "Width X:"));
                changed |= crate::ui::i18n::drag_length_mm(
                    ui,
                    &mut part.base_width_mm,
                    1.0,
                    10.0..=5000.0,
                )
                .changed();
                ui.label(t("Tiefe Z:", "Depth Z:"));
                changed |= crate::ui::i18n::drag_length_mm(
                    ui,
                    &mut part.base_depth_mm,
                    1.0,
                    10.0..=5000.0,
                )
                .changed();
            });
            ui.horizontal(|ui| {
                ui.label(t("Dicke t:", "Thickness t:"));
                changed |= crate::ui::i18n::drag_length_mm(
                    ui,
                    &mut part.params.thickness_mm,
                    0.1,
                    0.2..=30.0,
                )
                .changed();
                ui.label(t("Radius R:", "Radius R:"));
                changed |= crate::ui::i18n::drag_length_mm(
                    ui,
                    &mut part.params.bend_radius_mm,
                    0.1,
                    0.2..=50.0,
                )
                .changed();
            });
            ui.horizontal(|ui| {
                ui.label("K-Faktor:");
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut part.params.k_factor)
                            .speed(0.01)
                            .range(0.05..=0.95)
                            .fixed_decimals(2),
                    )
                    .changed();
            });

            // Live DIN 6935 unfolded flat pattern summary
            ui.add_space(4.0);
            match compute_flat_pattern(part) {
                Ok(fp) => {
                    ui.colored_label(
                        CAD_BLUE,
                        RichText::new(format!(
                            "Abwicklung: {:.1} x {:.1} mm ({:.1} cm², {} Bieg.)",
                            fp.flat_width_mm,
                            fp.flat_height_mm,
                            fp.blank_area_mm2 / 100.0,
                            fp.bend_lines.len()
                        ))
                        .small()
                        .strong(),
                    );
                }
                Err(err) => {
                    ui.colored_label(HAINBUCH_RED, RichText::new(format!("[!] {err}")).small());
                }
            }

            // Edge Flanges (Kantenlaschen)
            ui.separator();
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("Kantenlaschen ({})", part.flanges.len()))
                        .strong()
                        .small(),
                );
                let unused_edge = FlangeEdge::ALL
                    .into_iter()
                    .find(|e| !part.flanges.iter().any(|f| f.edge == *e));
                if let Some(edge) = unused_edge {
                    if ui.small_button("+ Lasche").clicked() {
                        part.flanges.push(EdgeFlangeSpec {
                            edge,
                            length_mm: 25.0,
                            angle_deg: 90.0,
                            direction: BendDirection::Up,
                            bend_radius_mm: None,
                            relief_width_mm: None,
                            relief_depth_mm: None,
                        });
                        changed = true;
                    }
                }
            });
            let mut rm_flange: Option<usize> = None;
            for (idx, fl) in part.flanges.iter_mut().enumerate() {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(fl.edge.label_de()).small().strong());
                    changed |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut fl.length_mm,
                        "L=",
                        0.5,
                        5.0..=500.0,
                    )
                    .changed();
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut fl.angle_deg)
                                .speed(1.0)
                                .range(10.0..=170.0)
                                .suffix("°"),
                        )
                        .changed();
                    let dir_lbl = match fl.direction {
                        BendDirection::Up => "Hoch",
                        BendDirection::Down => "Runter",
                    };
                    if ui.small_button(dir_lbl).clicked() {
                        fl.direction = match fl.direction {
                            BendDirection::Up => BendDirection::Down,
                            BendDirection::Down => BendDirection::Up,
                        };
                        changed = true;
                    }
                    if ui
                        .small_button(RichText::new("X").color(HAINBUCH_RED))
                        .clicked()
                    {
                        rm_flange = Some(idx);
                    }
                });
            }
            if let Some(idx) = rm_flange {
                part.flanges.remove(idx);
                changed = true;
            }

            // DIN 6935 Material / V-Die Presets (auto-configures Ri & K-factor)
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("DIN 6935 Tabelle:").strong().small());
                for (mat, lbl) in [
                    (
                        hainbuch_core::sheet_metal::SheetMetalMaterial::SteelS235,
                        "S235",
                    ),
                    (
                        hainbuch_core::sheet_metal::SheetMetalMaterial::Stainless14301,
                        "1.4301",
                    ),
                    (
                        hainbuch_core::sheet_metal::SheetMetalMaterial::AluminumAlMg3,
                        "AlMg3",
                    ),
                    (
                        hainbuch_core::sheet_metal::SheetMetalMaterial::BrassCuZn37,
                        "CuZn37",
                    ),
                ] {
                    if ui.small_button(lbl).clicked() {
                        let entry = hainbuch_core::sheet_metal::lookup_din6935_bend_table(
                            mat,
                            part.params.thickness_mm,
                        );
                        part.params.bend_radius_mm = entry.inner_radius_mm;
                        part.params.k_factor = entry.k_factor;
                        changed = true;
                    }
                }
            });

            // 180-deg Safety Hems (Umschlaege)
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(format!("180-deg Umschlaege / Hems ({})", part.hems.len()))
                        .strong()
                        .small(),
                );
                for edge in FlangeEdge::ALL {
                    let occupied = part.flanges.iter().any(|f| f.edge == edge)
                        || part.hems.iter().any(|h| h.edge == edge)
                        || part.jogs.iter().any(|j| j.edge == edge);
                    if !occupied
                        && ui
                            .small_button(format!("+Hem {}", edge.label_de()))
                            .clicked()
                    {
                        part.hems.push(hainbuch_core::sheet_metal::SheetHemSpec {
                            edge,
                            leg_length_mm: (part.params.thickness_mm * 5.0).max(8.0),
                            gap_mm: 0.0,
                            direction: BendDirection::Up,
                        });
                        changed = true;
                    }
                }
            });
            let mut rm_hem: Option<usize> = None;
            for (idx, hem) in part.hems.iter_mut().enumerate() {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(hem.edge.label_de()).small().strong());
                    changed |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut hem.leg_length_mm,
                        "L=",
                        0.5,
                        2.0..=100.0,
                    )
                    .changed();
                    changed |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut hem.gap_mm,
                        "Spalt=",
                        0.1,
                        0.0..=20.0,
                    )
                    .changed();
                    let dl = if hem.direction == BendDirection::Up {
                        "Hoch"
                    } else {
                        "Runter"
                    };
                    if ui.small_button(dl).clicked() {
                        hem.direction = if hem.direction == BendDirection::Up {
                            BendDirection::Down
                        } else {
                            BendDirection::Up
                        };
                        changed = true;
                    }
                    if ui
                        .small_button(RichText::new("X").color(HAINBUCH_RED))
                        .clicked()
                    {
                        rm_hem = Some(idx);
                    }
                });
            }
            if let Some(idx) = rm_hem {
                part.hems.remove(idx);
                changed = true;
            }

            // Z-Step Jogs (Abkroepfungen)
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new(format!("Z-Abkroepfungen / Jogs ({})", part.jogs.len()))
                        .strong()
                        .small(),
                );
                for edge in FlangeEdge::ALL {
                    let occupied = part.flanges.iter().any(|f| f.edge == edge)
                        || part.hems.iter().any(|h| h.edge == edge)
                        || part.jogs.iter().any(|j| j.edge == edge);
                    if !occupied
                        && ui
                            .small_button(format!("+Jog {}", edge.label_de()))
                            .clicked()
                    {
                        part.jogs.push(hainbuch_core::sheet_metal::SheetJogSpec {
                            edge,
                            offset_mm: 8.0,
                            run_mm: 18.0,
                            angle_deg: 45.0,
                            direction: BendDirection::Up,
                        });
                        changed = true;
                    }
                }
            });
            let mut rm_jog: Option<usize> = None;
            for (idx, jog) in part.jogs.iter_mut().enumerate() {
                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new(jog.edge.label_de()).small().strong());
                    changed |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut jog.offset_mm,
                        "H=",
                        0.5,
                        1.0..=150.0,
                    )
                    .changed();
                    changed |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut jog.run_mm,
                        "R=",
                        0.5,
                        2.0..=200.0,
                    )
                    .changed();
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut jog.angle_deg)
                                .speed(1.0)
                                .range(20.0..=89.0)
                                .suffix(" deg"),
                        )
                        .changed();
                    if ui
                        .small_button(RichText::new("X").color(HAINBUCH_RED))
                        .clicked()
                    {
                        rm_jog = Some(idx);
                    }
                });
            }
            if let Some(idx) = rm_jog {
                part.jogs.remove(idx);
                changed = true;
            }

            // Laser-Cut Base Holes (Bohrungen)
            ui.separator();
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("Laser-Bohrungen ({})", part.holes.len()))
                        .strong()
                        .small(),
                );
                if ui.small_button("+ Bohrung").clicked() {
                    part.holes.push(SheetHoleSpec {
                        x_mm: 0.0,
                        z_mm: 0.0,
                        diameter_mm: 6.5,
                    });
                    changed = true;
                }
            });
            let mut rm_hole: Option<usize> = None;
            for (idx, h) in part.holes.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("#{}:", idx + 1));
                    changed |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut h.x_mm,
                        "X ",
                        0.5,
                        -2000.0..=2000.0,
                    )
                    .changed();
                    changed |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut h.z_mm,
                        "Z ",
                        0.5,
                        -2000.0..=2000.0,
                    )
                    .changed();
                    changed |= crate::ui::i18n::drag_length_mm_prefixed(
                        ui,
                        &mut h.diameter_mm,
                        "D ",
                        0.2,
                        1.0..=200.0,
                    )
                    .changed();
                    if ui
                        .small_button(RichText::new("X").color(HAINBUCH_RED))
                        .clicked()
                    {
                        rm_hole = Some(idx);
                    }
                });
            }
            if let Some(idx) = rm_hole {
                part.holes.remove(idx);
                changed = true;
            }
        }
        FeatureKind::TextEngrave {
            text,
            plane,
            plane_feature_id,
            face_id,
            face_signature,
            height_mm,
            depth_mm,
            spacing_mm,
            emboss,
        } => {
            ui.label(RichText::new("Gravurtext (ASCII):").strong().small());
            if ui
                .add(egui::TextEdit::singleline(text).hint_text("HAINBUCH"))
                .changed()
            {
                changed = true;
            }
            ui.horizontal(|ui| {
                ui.label("Modus:");
                if ui.selectable_label(!*emboss, "Gravieren (-)").clicked() && *emboss {
                    *emboss = false;
                    changed = true;
                }
                if ui.selectable_label(*emboss, "Praegen (+)").clicked() && !*emboss {
                    *emboss = true;
                    changed = true;
                }
            });
            ui.horizontal(|ui| {
                ui.label(t("Hoehe:", "Height:"));
                changed |=
                    crate::ui::i18n::drag_length_mm(ui, height_mm, 0.5, 1.0..=500.0).changed();
                ui.label(t("Tiefe:", "Depth:"));
                changed |=
                    crate::ui::i18n::drag_length_mm(ui, depth_mm, 0.1, 0.05..=50.0).changed();
            });
            ui.horizontal(|ui| {
                ui.label(t("Zeichenabstand:", "Spacing:"));
                changed |=
                    crate::ui::i18n::drag_length_mm(ui, spacing_mm, 0.1, 0.0..=50.0).changed();
            });
            ui.separator();
            if let Some(fid) = *face_id {
                ui.horizontal(|ui| {
                    ui.colored_label(CAD_BLUE, format!("Ziel: Planflaeche #{fid}"));
                    if ui.small_button("Ebene nutzen").clicked() {
                        *face_id = None;
                        *face_signature = None;
                        changed = true;
                    }
                });
            } else {
                if let Some(&sf) = selected_faces.last() {
                    if let Some(fm) = mesh.faces.iter().find(|f| f.id == sf && f.is_planar) {
                        if ui
                            .small_button(format!("Planflaeche #{sf} uebernehmen"))
                            .clicked()
                        {
                            *face_id = Some(sf);
                            *face_signature = Some(FaceSignature::from(fm));
                            *plane_feature_id = None;
                            changed = true;
                        }
                    }
                }
                changed |= draw_plane_editor(ui, plane);
            }
        }
        FeatureKind::ThickenSurface {
            face_id,
            face_signature,
            thickness_mm,
            both_sides,
        } => {
            if *face_id != 0 {
                ui.colored_label(
                    CAD_BLUE,
                    RichText::new(format!("Ziel-Flaeche: #{face_id}")).strong(),
                );
            } else {
                ui.colored_label(
                    HAINBUCH_RED,
                    RichText::new("Keine Flaeche gewaehlt (im 3D-Viewport anklicken)").small(),
                );
            }
            if let Some(&sf) = selected_faces.last() {
                if sf != *face_id
                    && ui
                        .small_button(format!("Gewaehlte Flaeche #{sf} uebernehmen"))
                        .clicked()
                {
                    *face_id = sf;
                    *face_signature = mesh
                        .faces
                        .iter()
                        .find(|f| f.id == sf)
                        .map(FaceSignature::from);
                    changed = true;
                }
            }
            ui.horizontal(|ui| {
                ui.label(t("Wanddicke:", "Thickness:"));
                changed |=
                    crate::ui::i18n::drag_length_mm(ui, thickness_mm, 0.2, 0.1..=500.0).changed();
            });
            changed |= ui
                .checkbox(
                    both_sides,
                    t(
                        "Beidseitig symmetrisch aufdicken",
                        "Thicken symmetrically both sides",
                    ),
                )
                .changed();
        }
        FeatureKind::SurfaceKnit { tolerance_mm } => {
            ui.horizontal(|ui| {
                ui.label(t("Naehtoleranz:", "Sewing Tolerance:"));
                changed |= crate::ui::i18n::drag_length_mm_precision(
                    ui,
                    tolerance_mm,
                    "",
                    0.001,
                    1e-5..=5.0,
                    4,
                )
                .changed();
            });
        }
        FeatureKind::RuledSurface {
            loop_a_3d,
            loop_b_3d,
            thickness_mm,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Wanddicke (0 = Vollkoerper):", "Thickness (0 = Solid):"));
                changed |= drag_length_mm(ui, thickness_mm, 0.2, 0.0..=200.0).changed();
            });
            ui.label(
                RichText::new(format!(
                    "Profil A: {} Pkt. | Profil B: {} Pkt.",
                    loop_a_3d.len(),
                    loop_b_3d.len()
                ))
                .small()
                .color(CAD_MUTED),
            );
        }
        FeatureKind::SurfaceTrim {
            plane_origin_mm,
            plane_normal,
        } => {
            ui.label(RichText::new("Schnittebene (Behalten: (p-O).n >= 0):").small());
            ui.horizontal(|ui| {
                ui.label("O:");
                for (lbl, v) in ["X ", "Y ", "Z "]
                    .into_iter()
                    .zip(plane_origin_mm.iter_mut())
                {
                    changed |=
                        drag_length_mm_prefixed(ui, v, lbl, 0.5, -10_000.0..=10_000.0).changed();
                }
            });
            ui.horizontal(|ui| {
                ui.label("n:");
                for v in plane_normal.iter_mut() {
                    changed |= ui
                        .add(
                            egui::DragValue::new(v)
                                .speed(0.05)
                                .range(-1.0..=1.0)
                                .fixed_decimals(2),
                        )
                        .changed();
                }
            });
        }
        FeatureKind::SurfaceExtend {
            face_id,
            face_signature,
            distance_mm,
        } => {
            ui.horizontal(|ui| {
                ui.label(format!("Ziel-Flaeche: F{}", *face_id));
                if !selected_faces.is_empty() && ui.small_button("Auswahl uebernehmen").clicked() {
                    *face_id = selected_faces[0];
                    *face_signature = mesh
                        .faces
                        .iter()
                        .find(|f| f.id == *face_id)
                        .map(FaceSignature::from);
                    changed = true;
                }
            });
            ui.horizontal(|ui| {
                ui.label(t("Verlaengerung:", "Extension:"));
                changed |= drag_length_mm(ui, distance_mm, 0.5, 0.1..=2000.0).changed();
            });
        }
        FeatureKind::BoundaryPatchG2 {
            boundary_3d,
            interior_guides_3d,
            thickness_mm,
            support_face_id,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Patch-Dicke:", "Patch Thickness:"));
                changed |= drag_length_mm(ui, thickness_mm, 0.2, 0.1..=200.0).changed();
            });
            ui.horizontal(|ui| {
                let sf_lbl = support_face_id
                    .map(|f| format!("F{f} (G1)"))
                    .unwrap_or_else(|| t("Keine (frei G2)", "None (free G2)").to_string());
                ui.label(format!(
                    "{}: {sf_lbl}",
                    t("G1-Stuetzflaeche", "G1 Support Face")
                ));
                if !selected_faces.is_empty()
                    && ui.small_button(t("Flaeche binden", "Bind Face")).clicked()
                {
                    *support_face_id = Some(selected_faces[0]);
                    changed = true;
                }
                if support_face_id.is_some() && ui.small_button(t("Loesen", "Clear")).clicked() {
                    *support_face_id = None;
                    changed = true;
                }
            });
            if let Some(first_guide) = interior_guides_3d.first_mut() {
                ui.horizontal(|ui| {
                    ui.label(t("G2-Kuppelhoehe Y:", "G2 Dome Height Y:"));
                    changed |=
                        drag_length_mm(ui, &mut first_guide[1], 0.5, -200.0..=200.0).changed();
                });
            }
            ui.label(
                RichText::new(format!(
                    "{}: {} | {}: {}",
                    t("Randpunkte", "Boundary pts"),
                    boundary_3d.len(),
                    t("G2-Leitpunkte", "G2 guides"),
                    interior_guides_3d.len()
                ))
                .small()
                .color(CAD_MUTED),
            );
        }
        FeatureKind::GuideLoft {
            start_loop_3d,
            end_loop_3d,
            guide_curve_3d,
            num_sections,
            twist_deg,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Zwischenschnitte:", "Intermediate Sections:"));
                let mut n = *num_sections as usize;
                if ui.add(egui::Slider::new(&mut n, 3..=24)).changed() {
                    *num_sections = n as u32;
                    changed = true;
                }
            });
            ui.horizontal(|ui| {
                ui.label(t("Torsion (Grad):", "Axial Twist (deg):"));
                changed |= ui
                    .add(
                        egui::DragValue::new(twist_deg)
                            .speed(1.0)
                            .range(-360.0..=360.0)
                            .suffix(" deg"),
                    )
                    .changed();
            });
            ui.label(
                RichText::new(format!(
                    "Start: {} Pkt. | Ende: {} Pkt. | Leitkurve: {} Pkt.",
                    start_loop_3d.len(),
                    end_loop_3d.len(),
                    guide_curve_3d.len()
                ))
                .small()
                .color(CAD_MUTED),
            );
        }
        FeatureKind::CurveDrivenPattern {
            curve_3d,
            count,
            align_tangent,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Anzahl Instanzen:", "Instance Count:"));
                let mut n = *count as usize;
                if ui.add(egui::Slider::new(&mut n, 2..=32)).changed() {
                    *count = n as u32;
                    changed = true;
                }
            });
            changed |= ui
                .checkbox(
                    align_tangent,
                    t("An Kurventangente ausrichten", "Align to curve tangent"),
                )
                .changed();
            ui.label(
                RichText::new(format!(
                    "{}: {} Pkt.",
                    t("3D-Leitkurve", "3D Guide Curve"),
                    curve_3d.len()
                ))
                .small()
                .color(CAD_MUTED),
            );
        }
        FeatureKind::PipeRouting { spec } => {
            use hainbuch_core::routing::{compute_pipe_centerline_and_schedule, PipeScheduleKind};
            ui.horizontal(|ui| {
                ui.label(t("DIN 2605 Nennweite:", "DIN 2605 Pipe Size:"));
                egui::ComboBox::from_id_salt("pipe_routing_schedule_cb")
                    .selected_text(spec.schedule.label())
                    .show_ui(ui, |ui| {
                        for &s in PipeScheduleKind::ALL {
                            if ui
                                .selectable_value(&mut spec.schedule, s, s.label())
                                .clicked()
                            {
                                changed = true;
                            }
                        }
                    });
            });
            if let Ok((_, rep)) = compute_pipe_centerline_and_schedule(spec, 7850.0) {
                let unit = active_unit_system();
                ui.separator();
                ui.label(
                    RichText::new(format!(
                        "{}: {} | {} | {} {}",
                        t("Zuschnittlaenge", "Cut Length"),
                        unit.format_length(rep.total_cut_length_mm),
                        unit.format_mass_grams(rep.total_mass_kg * 1000.0),
                        rep.bend_count,
                        t("Boegen (CNC YBC)", "Bends (CNC YBC)")
                    ))
                    .strong()
                    .small(),
                );
                for b in &rep.bends {
                    ui.label(
                        RichText::new(format!(
                            "B{}: Y={} | B={:+.1} deg | C={:.1} deg | R={}",
                            b.bend_no,
                            unit.format_length(b.feed_y_mm),
                            b.rotation_b_deg,
                            b.bend_c_deg,
                            unit.format_length(b.bend_radius_mm)
                        ))
                        .small()
                        .color(CAD_MUTED),
                    );
                }
            }
        }
        FeatureKind::WeldmentFrame { spec } => {
            use hainbuch_core::weldments::{compute_weldment_cut_list, WeldmentProfileKind};
            ui.horizontal(|ui| {
                ui.label("DIN/EN Profil:");
                egui::ComboBox::from_id_salt("weldment_profile_combo")
                    .selected_text(spec.profile.label())
                    .show_ui(ui, |ui| {
                        for &p in WeldmentProfileKind::ALL {
                            if ui
                                .selectable_value(&mut spec.profile, p, p.label())
                                .clicked()
                            {
                                changed = true;
                            }
                        }
                    });
            });
            changed |= ui
                .checkbox(
                    &mut spec.miter_corners,
                    "45-Grad Gehrungsschnitt (Miter Corners)",
                )
                .changed();
            let cut_list = compute_weldment_cut_list(spec, 7850.0);
            let unit = active_unit_system();
            ui.separator();
            ui.label(
                RichText::new(format!(
                    "Zuschnittliste ({} Profile | {} | {}):",
                    cut_list.total_member_count,
                    unit.format_length(cut_list.total_length_mm),
                    unit.format_mass_grams(cut_list.total_mass_kg * 1000.0)
                ))
                .strong()
                .small(),
            );
            for item in &cut_list.items {
                ui.label(
                    RichText::new(format!(
                        "Pos. {}: {}x {} ({:.0}/{:.0} deg) = {}",
                        item.item_no,
                        item.quantity,
                        unit.format_length(item.length_mm),
                        item.start_cut_deg,
                        item.end_cut_deg,
                        unit.format_mass_grams(item.total_mass_kg * 1000.0)
                    ))
                    .small()
                    .color(CAD_MUTED),
                );
            }
        }
        FeatureKind::FillPatch {
            boundary_3d,
            thickness_mm,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Patch-Dicke:", "Patch Thickness:"));
                changed |= drag_length_mm(ui, thickness_mm, 0.2, 0.1..=200.0).changed();
            });
            ui.label(RichText::new("3D-Randkurven-Vorlage:").strong().small());
            ui.horizontal_wrapped(|ui| {
                if ui.small_button("Rechteck 50x30").clicked() {
                    *boundary_3d = vec![
                        [-25.0, 0.0, -15.0],
                        [25.0, 0.0, -15.0],
                        [25.0, 0.0, 15.0],
                        [-25.0, 0.0, 15.0],
                    ];
                    changed = true;
                }
                if ui.small_button("Sattel (3D)").clicked() {
                    *boundary_3d = vec![
                        [-25.0, 0.0, -15.0],
                        [25.0, 4.0, -15.0],
                        [25.0, 0.0, 15.0],
                        [-25.0, 4.0, 15.0],
                    ];
                    changed = true;
                }
                if ui.small_button("Dreieck").clicked() {
                    *boundary_3d = vec![[-25.0, 0.0, -15.0], [25.0, 0.0, -15.0], [0.0, 0.0, 22.0]];
                    changed = true;
                }
            });
            ui.separator();
            ui.label(
                RichText::new(format!("Randpunkte 3D ({}):", boundary_3d.len()))
                    .strong()
                    .small(),
            );
            let mut rm_pt: Option<usize> = None;
            let can_rm = boundary_3d.len() > 3;
            for (idx, pt) in boundary_3d.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("P{}:", idx + 1));
                    changed |=
                        drag_length_mm_prefixed(ui, &mut pt[0], "X ", 1.0, -10_000.0..=10_000.0)
                            .changed();
                    changed |=
                        drag_length_mm_prefixed(ui, &mut pt[1], "Y ", 1.0, -10_000.0..=10_000.0)
                            .changed();
                    changed |=
                        drag_length_mm_prefixed(ui, &mut pt[2], "Z ", 1.0, -10_000.0..=10_000.0)
                            .changed();
                    if can_rm && ui.small_button("-").clicked() {
                        rm_pt = Some(idx);
                    }
                });
            }
            if let Some(rm) = rm_pt {
                boundary_3d.remove(rm);
                changed = true;
            }
            if ui.small_button("+ Randpunkt").clicked() {
                let last = boundary_3d.last().copied().unwrap_or([0.0, 0.0, 0.0]);
                boundary_3d.push([last[0] + 15.0, last[1], last[2] + 15.0]);
                changed = true;
            }
        }
        FeatureKind::SheetBaseFlange {
            base_width_mm,
            base_depth_mm,
            params,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Breite X:", "Width X:"));
                changed |= drag_length_mm(ui, base_width_mm, 1.0, 10.0..=2000.0).changed();
            });
            ui.horizontal(|ui| {
                ui.label(t("Tiefe Z:", "Depth Z:"));
                changed |= drag_length_mm(ui, base_depth_mm, 1.0, 10.0..=2000.0).changed();
            });
            ui.horizontal(|ui| {
                ui.label(t("Blechdicke t:", "Thickness t:"));
                changed |= drag_length_mm(ui, &mut params.thickness_mm, 0.1, 0.3..=25.0).changed();
            });
            ui.horizontal(|ui| {
                ui.label(t("Biegeradius R:", "Bend Radius R:"));
                changed |=
                    drag_length_mm(ui, &mut params.bend_radius_mm, 0.1, 0.2..=50.0).changed();
            });
            ui.horizontal(|ui| {
                ui.label(t("K-Faktor:", "K-Factor:"));
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut params.k_factor)
                            .speed(0.01)
                            .range(0.05..=0.95),
                    )
                    .changed();
            });
        }
        FeatureKind::SheetEdgeFlange { flange } => {
            ui.horizontal(|ui| {
                ui.label(t("Laschenlaenge:", "Flange Length:"));
                changed |= drag_length_mm(ui, &mut flange.length_mm, 0.5, 4.0..=500.0).changed();
            });
            ui.horizontal(|ui| {
                ui.label(t("Biegewinkel:", "Bend Angle:"));
                changed |= ui
                    .add(
                        egui::DragValue::new(&mut flange.angle_deg)
                            .speed(1.0)
                            .range(10.0..=170.0)
                            .suffix("°"),
                    )
                    .changed();
            });
        }
        FeatureKind::SheetUnfold { unfolded } => {
            changed |= ui
                .checkbox(
                    unfolded,
                    t(
                        "Abgewickelt (2D-Platine nach DIN 6935)",
                        "Unfolded (DIN 6935 Flat Blank)",
                    ),
                )
                .changed();
        }
    }
    changed
}

/// Interactive PropertyManager editor for `FeatureKind::Sketch3D` supporting:
/// - 3 ready-to-use industrial presets: `3D-Helix / Feder`, `3D-B-Spline`, `3D-Linienzug`
/// - Full inline editing of existing `Helix3D`, `Spline3D`, and connected `Line3D` entities.
fn draw_sketch_3d_editor(ui: &mut egui::Ui, sketch: &mut Sketch3D) -> bool {
    let mut changed = false;

    let active_mode = match sketch.entities.first() {
        Some(Sketch3DEntity::Helix3D { .. }) => Some(Sketch3DCreateMode::Helix),
        Some(Sketch3DEntity::Spline3D { .. }) => Some(Sketch3DCreateMode::Spline3D),
        Some(Sketch3DEntity::Line3D { .. }) => Some(Sketch3DCreateMode::Polyline3D),
        None => None,
    };

    ui.label(RichText::new("3D-Kurventyp / Vorlage:").strong().small());
    ui.horizontal_wrapped(|ui| {
        for mode in [
            Sketch3DCreateMode::Helix,
            Sketch3DCreateMode::Spline3D,
            Sketch3DCreateMode::Polyline3D,
        ] {
            let is_cur = active_mode == Some(mode);
            if ui
                .selectable_label(is_cur, RichText::new(mode.label_de()).small())
                .clicked()
                && !is_cur
            {
                *sketch = mode.build_default_sketch();
                changed = true;
            }
        }
    });

    ui.label(
        RichText::new(format!(
            "Elemente: {} | Kurvenlaenge: {:.1} mm",
            sketch.entities.len(),
            sketch.total_length_mm()
        ))
        .small()
        .color(CAD_MUTED),
    );
    ui.separator();

    // If the 3D sketch consists purely of Line3D segments, expose a clean connected waypoint list
    let all_lines = !sketch.entities.is_empty()
        && sketch
            .entities
            .iter()
            .all(|e| matches!(e, Sketch3DEntity::Line3D { .. }));

    if all_lines {
        let mut waypoints: Vec<[f64; 3]> = Vec::new();
        for ent in &sketch.entities {
            if let Sketch3DEntity::Line3D { start, end, .. } = *ent {
                if let Some(&prev) = waypoints.last() {
                    let d = ((prev[0] - start[0]).powi(2)
                        + (prev[1] - start[1]).powi(2)
                        + (prev[2] - start[2]).powi(2))
                    .sqrt();
                    if d > 1e-3 {
                        waypoints.push(start);
                    }
                } else {
                    waypoints.push(start);
                }
                waypoints.push(end);
            }
        }
        if waypoints.len() < 2 {
            waypoints = vec![[0.0, 0.0, 0.0], [0.0, 35.0, 0.0]];
        }
        ui.label(
            RichText::new(format!(
                "3D-Linienzug Punkte ({}):",
                crate::ui::i18n::active_unit_system().length_suffix()
            ))
            .strong()
            .small(),
        );
        let mut pts_changed = false;
        let mut remove_idx: Option<usize> = None;
        let can_remove = waypoints.len() > 2;
        for (idx, pt) in waypoints.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                ui.label(format!("P{}:", idx + 1));
                pts_changed |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    &mut pt[0],
                    "X ",
                    1.0,
                    -5000.0..=5000.0,
                )
                .changed();
                pts_changed |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    &mut pt[1],
                    "Y ",
                    1.0,
                    -5000.0..=5000.0,
                )
                .changed();
                pts_changed |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    &mut pt[2],
                    "Z ",
                    1.0,
                    -5000.0..=5000.0,
                )
                .changed();
                if can_remove && ui.small_button("-").clicked() {
                    remove_idx = Some(idx);
                }
            });
        }
        if let Some(rm) = remove_idx {
            waypoints.remove(rm);
            pts_changed = true;
        }
        if ui.small_button("+ Punkt").clicked() {
            let last = waypoints.last().copied().unwrap_or([0.0, 0.0, 0.0]);
            waypoints.push([last[0] + 20.0, last[1], last[2]]);
            pts_changed = true;
        }
        if pts_changed {
            let mut rebuilt = Sketch3D::new();
            for seg in waypoints.windows(2) {
                let _ = rebuilt.add_line(seg[0], seg[1], false);
            }
            if !rebuilt.entities.is_empty() {
                *sketch = rebuilt;
                changed = true;
            }
        }
        return changed;
    }

    // Inline editor for Helix3D, Spline3D, or mixed 3D entities
    for (idx, ent) in sketch.entities.iter_mut().enumerate() {
        if idx > 0 {
            ui.separator();
        }
        match ent {
            Sketch3DEntity::Helix3D {
                origin,
                axis,
                radius_mm,
                pitch_mm,
                turns,
                right_hand,
            } => {
                ui.label(RichText::new("3D-Helix / Feder:").strong().small());
                ui.horizontal(|ui| {
                    ui.label("Ursprung:");
                    changed |= ui
                        .add(egui::DragValue::new(&mut origin[0]).prefix("X").speed(1.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut origin[1]).prefix("Y").speed(1.0))
                        .changed();
                    changed |= ui
                        .add(egui::DragValue::new(&mut origin[2]).prefix("Z").speed(1.0))
                        .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Achse:");
                    for (lbl, v) in [
                        ("X", [1.0, 0.0, 0.0]),
                        ("Y", [0.0, 1.0, 0.0]),
                        ("Z", [0.0, 0.0, 1.0]),
                    ] {
                        let is_ax = (axis[0] - v[0]).abs() < 1e-3
                            && (axis[1] - v[1]).abs() < 1e-3
                            && (axis[2] - v[2]).abs() < 1e-3;
                        if ui.selectable_label(is_ax, lbl).clicked() {
                            *axis = v;
                            changed = true;
                        }
                    }
                });
                ui.horizontal(|ui| {
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut axis[0])
                                .prefix("Ax")
                                .speed(0.05)
                                .range(-1.0..=1.0),
                        )
                        .changed();
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut axis[1])
                                .prefix("Ay")
                                .speed(0.05)
                                .range(-1.0..=1.0),
                        )
                        .changed();
                    changed |= ui
                        .add(
                            egui::DragValue::new(&mut axis[2])
                                .prefix("Az")
                                .speed(0.05)
                                .range(-1.0..=1.0),
                        )
                        .changed();
                });
                changed |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    radius_mm,
                    "Radius R ",
                    0.5,
                    0.5..=500.0,
                )
                .changed();
                changed |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    pitch_mm,
                    t("Steigung P ", "Pitch P "),
                    0.5,
                    0.5..=500.0,
                )
                .changed();
                changed |= ui
                    .add(
                        egui::DragValue::new(turns)
                            .prefix("Windungen ")
                            .speed(0.25)
                            .range(0.25..=200.0),
                    )
                    .changed();
                changed |= ui.checkbox(right_hand, "Rechtsgaengig (RH)").changed();
            }
            Sketch3DEntity::Spline3D { points, closed, .. } => {
                ui.label(
                    RichText::new(format!(
                        "3D-B-Spline Stuetzpunkte ({}):",
                        active_unit_system().length_suffix()
                    ))
                    .strong()
                    .small(),
                );
                if points.len() >= 3 {
                    changed |= ui.checkbox(closed, "Geschlossene 3D-Kurve").changed();
                } else {
                    *closed = false;
                }
                let min_pts = if *closed { 3 } else { 2 };
                let can_remove = points.len() > min_pts;
                let mut remove_idx: Option<usize> = None;
                for (p_idx, pt) in points.iter_mut().enumerate() {
                    ui.horizontal(|ui| {
                        ui.label(format!("P{}:", p_idx + 1));
                        changed |= drag_length_mm_prefixed(
                            ui,
                            &mut pt[0],
                            "X ",
                            1.0,
                            -10_000.0..=10_000.0,
                        )
                        .changed();
                        changed |= drag_length_mm_prefixed(
                            ui,
                            &mut pt[1],
                            "Y ",
                            1.0,
                            -10_000.0..=10_000.0,
                        )
                        .changed();
                        changed |= drag_length_mm_prefixed(
                            ui,
                            &mut pt[2],
                            "Z ",
                            1.0,
                            -10_000.0..=10_000.0,
                        )
                        .changed();
                        if can_remove && ui.small_button("-").clicked() {
                            remove_idx = Some(p_idx);
                        }
                    });
                }
                if let Some(rm) = remove_idx {
                    points.remove(rm);
                    changed = true;
                }
                if ui.small_button("+ Punkt").clicked() {
                    let last = points.last().copied().unwrap_or([0.0, 0.0, 0.0]);
                    points.push([last[0] + 15.0, last[1] + 20.0, last[2]]);
                    changed = true;
                }
            }
            Sketch3DEntity::Line3D { start, end, .. } => {
                ui.label(
                    RichText::new(format!("3D-Linie #{}", idx + 1))
                        .strong()
                        .small(),
                );
                ui.horizontal(|ui| {
                    ui.label("Start:");
                    changed |=
                        drag_length_mm_prefixed(ui, &mut start[0], "X ", 1.0, -10_000.0..=10_000.0)
                            .changed();
                    changed |=
                        drag_length_mm_prefixed(ui, &mut start[1], "Y ", 1.0, -10_000.0..=10_000.0)
                            .changed();
                    changed |=
                        drag_length_mm_prefixed(ui, &mut start[2], "Z ", 1.0, -10_000.0..=10_000.0)
                            .changed();
                });
                ui.horizontal(|ui| {
                    ui.label("Ende:");
                    changed |=
                        drag_length_mm_prefixed(ui, &mut end[0], "X ", 1.0, -10_000.0..=10_000.0)
                            .changed();
                    changed |=
                        drag_length_mm_prefixed(ui, &mut end[1], "Y ", 1.0, -10_000.0..=10_000.0)
                            .changed();
                    changed |=
                        drag_length_mm_prefixed(ui, &mut end[2], "Z ", 1.0, -10_000.0..=10_000.0)
                            .changed();
                });
            }
        }
    }

    changed
}

fn surface_kind_label_de(kind: SurfaceKind) -> &'static str {
    match kind {
        SurfaceKind::Plane => "Planar",
        SurfaceKind::Cylinder => "Zylinder",
        SurfaceKind::Cone => "Kegel",
        SurfaceKind::Sphere => "Kugel",
        SurfaceKind::Torus => "Torus",
        SurfaceKind::BSpline => "Freiform (BSpline)",
        SurfaceKind::Other => "Flaeche",
    }
}

fn draw_edge_selection_box(
    ui: &mut egui::Ui,
    edge_ids: &mut Vec<u32>,
    selected_edges: &[u32],
) -> bool {
    let mut changed = false;
    ui.label(
        RichText::new(if edge_ids.is_empty() {
            "Kanten: ALLE gueltigen Kanten (Klicke Kanten im 3D-Viewport fuer gezielte Auswahl)"
                .into()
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

/// Rebuilds a temporary rolled-back upstream `PartDocument` (`rollback_count = Some(idx_of_fid)`)
/// to map 3D viewport face/edge IDs (from `current_mesh`) onto exact pre-`fid` topological IDs
/// and `FaceSignature`/`EdgeSignature`s, then calls `auto_bind_tnp_for_feature(fid, &pre_out.tnp_registry)`
/// so edited features retain full OCCT `BRepTools_History` TNP resilience!
/// Pure, read-only mapping of 3D viewport selection IDs (from `current_mesh`) into unambiguous
/// pre-`fid` upstream B-Rep face/edge IDs for transactional `DomainCommand::RepairTnpReference`.
/// Rejects unmapped or duplicate upstream entities instead of silently falling back to stale IDs.
pub fn map_selection_to_pre_fid(
    doc: &hainbuch_core::PartDocument,
    fid: FeatureId,
    current_mesh: &RenderMesh,
    selected_faces: &[u32],
    selected_edges: &[u32],
    deflection_mm: f64,
) -> Result<(Vec<u32>, Vec<u32>), String> {
    let Some(idx_of_fid) = doc.features.iter().position(|f| f.id == fid) else {
        return Err(format!("Feature #{fid} nicht gefunden"));
    };
    let mut pre_doc = doc.clone();
    pre_doc.rollback_count = Some(idx_of_fid);
    let pre_out = pre_doc.rebuild(deflection_mm);
    if pre_out.solid.is_none() {
        return Err(format!(
            "Kein gueltiger Upstream-B-Rep-Koerper vor Feature #{fid} vorhanden"
        ));
    }

    let dist3 = |a: [f32; 3], b: [f32; 3]| -> f64 {
        let dx = (a[0] - b[0]) as f64;
        let dy = (a[1] - b[1]) as f64;
        let dz = (a[2] - b[2]) as f64;
        (dx * dx + dy * dy + dz * dz).sqrt()
    };
    let dot3 = |a: [f32; 3], b: [f32; 3]| -> f64 {
        (a[0] as f64) * (b[0] as f64)
            + (a[1] as f64) * (b[1] as f64)
            + (a[2] as f64) * (b[2] as f64)
    };

    let mut mapped_faces = Vec::with_capacity(selected_faces.len());
    for &cur_fid in selected_faces {
        if cur_fid == 0 {
            return Err("Ungueltige Flaechen-ID #0 in 3D-Auswahl".into());
        }
        let mut resolved = crate::viewport::section_view::map_section_face_to_base(
            current_mesh,
            &pre_out.mesh,
            &[],
            cur_fid,
            None,
        );
        if resolved.is_none() {
            if let Some(cf) = current_mesh.faces.iter().find(|f| f.id == cur_fid) {
                let mut best: Option<(f64, u32)> = None;
                let mut second_best = f64::INFINITY;
                for pf in &pre_out.mesh.faces {
                    if pf.surface_type != cf.surface_type
                        || pf.is_planar != cf.is_planar
                        || pf.is_cylindrical != cf.is_cylindrical
                    {
                        continue;
                    }
                    if cf.is_cylindrical && pf.is_internal != cf.is_internal {
                        continue;
                    }
                    let ndot = dot3(pf.normal, cf.normal);
                    if cf.is_planar && ndot < 0.90 {
                        continue;
                    }
                    if cf.is_cylindrical && ndot.abs() < 0.90 {
                        continue;
                    }
                    let score =
                        dist3(pf.centroid, cf.centroid) + 0.5 * (pf.radius_mm - cf.radius_mm).abs();
                    if best.map(|b| score < b.0).unwrap_or(true) {
                        if let Some((prev_s, _)) = best {
                            second_best = second_best.min(prev_s);
                        }
                        best = Some((score, pf.id));
                    } else {
                        second_best = second_best.min(score);
                    }
                }
                if let Some((s, id)) = best {
                    if s <= 5.0 && (second_best - s) > 1e-3 {
                        resolved = Some(id);
                    }
                }
            }
        }
        let Some(pfid) = resolved else {
            return Err(format!(
                "Gewaehlte Flaeche #{cur_fid} existiert im Upstream-Koerper vor Feature #{fid} nicht eindeutig"
            ));
        };
        if mapped_faces.contains(&pfid) {
            return Err(format!(
                "Mehrdeutige 3D-Auswahl: mehrere gewaehlte Flaechen verweisen auf dieselbe Upstream-Flaeche #{pfid}"
            ));
        }
        mapped_faces.push(pfid);
    }

    let empty_fmap = std::collections::HashMap::new();
    let mut mapped_edges = Vec::with_capacity(selected_edges.len());
    for &cur_eid in selected_edges {
        if cur_eid == 0 {
            return Err("Ungueltige Kanten-ID #0 in 3D-Auswahl".into());
        }
        let mut resolved = crate::viewport::section_view::map_section_edge_to_base(
            current_mesh,
            &pre_out.mesh,
            &[],
            &empty_fmap,
            cur_eid,
            None,
        );
        if resolved.is_none() {
            if let Some(ce) = current_mesh.edges.iter().find(|e| e.id == cur_eid) {
                let mut best: Option<(f64, u32)> = None;
                let mut second_best = f64::INFINITY;
                for pe in &pre_out.mesh.edges {
                    if pe.curve_type != ce.curve_type && pe.is_circular != ce.is_circular {
                        continue;
                    }
                    let score = dist3(pe.midpoint, ce.midpoint)
                        + 0.2 * (pe.length_mm - ce.length_mm).abs()
                        + 0.5 * (pe.radius_mm - ce.radius_mm).abs();
                    if best.map(|b| score < b.0).unwrap_or(true) {
                        if let Some((prev_s, _)) = best {
                            second_best = second_best.min(prev_s);
                        }
                        best = Some((score, pe.id));
                    } else {
                        second_best = second_best.min(score);
                    }
                }
                if let Some((s, id)) = best {
                    if s <= 5.0 && (second_best - s) > 1e-3 {
                        resolved = Some(id);
                    }
                }
            }
        }
        let Some(peid) = resolved else {
            return Err(format!(
                "Gewaehlte Kante #{cur_eid} existiert im Upstream-Koerper vor Feature #{fid} nicht eindeutig"
            ));
        };
        if mapped_edges.contains(&peid) {
            return Err(format!(
                "Mehrdeutige 3D-Auswahl: mehrere gewaehlte Kanten verweisen auf dieselbe Upstream-Kante #{peid}"
            ));
        }
        mapped_edges.push(peid);
    }

    Ok((mapped_faces, mapped_edges))
}

/// Maps newly picked face/edge IDs on `fid` from `current_mesh` back to the pre-`fid` upstream solid,
/// computes matching geometric signatures, and binds persistent TNP keys.
pub fn rebind_feature_topo_refs_pre_fid(
    doc: &mut hainbuch_core::PartDocument,
    fid: FeatureId,
    current_mesh: &RenderMesh,
) -> bool {
    let Some(idx_of_fid) = doc.features.iter().position(|f| f.id == fid) else {
        return false;
    };
    let mut pre_doc = doc.clone();
    pre_doc.rollback_count = Some(idx_of_fid);
    let pre_out = pre_doc.rebuild(0.18);

    let dist3 = |a: [f32; 3], b: [f32; 3]| -> f64 {
        let dx = (a[0] - b[0]) as f64;
        let dy = (a[1] - b[1]) as f64;
        let dz = (a[2] - b[2]) as f64;
        (dx * dx + dy * dy + dz * dz).sqrt()
    };
    let dot3 = |a: [f32; 3], b: [f32; 3]| -> f64 {
        (a[0] as f64) * (b[0] as f64)
            + (a[1] as f64) * (b[1] as f64)
            + (a[2] as f64) * (b[2] as f64)
    };

    let map_face = |cur_fid: u32| -> (u32, Option<FaceSignature>) {
        if cur_fid == 0 {
            return (0, None);
        }
        let mut resolved = crate::viewport::section_view::map_section_face_to_base(
            current_mesh,
            &pre_out.mesh,
            &[],
            cur_fid,
            None,
        );
        if resolved.is_none() {
            if let Some(cf) = current_mesh.faces.iter().find(|f| f.id == cur_fid) {
                let mut best: Option<(f64, u32)> = None;
                for pf in &pre_out.mesh.faces {
                    if pf.surface_type != cf.surface_type
                        || pf.is_planar != cf.is_planar
                        || pf.is_cylindrical != cf.is_cylindrical
                    {
                        continue;
                    }
                    if cf.is_cylindrical && pf.is_internal != cf.is_internal {
                        continue;
                    }
                    let ndot = dot3(pf.normal, cf.normal);
                    if cf.is_planar && ndot < 0.90 {
                        continue;
                    }
                    if cf.is_cylindrical && ndot.abs() < 0.90 {
                        continue;
                    }
                    let score =
                        dist3(pf.centroid, cf.centroid) + 0.5 * (pf.radius_mm - cf.radius_mm).abs();
                    if best.map(|b| score < b.0).unwrap_or(true) {
                        best = Some((score, pf.id));
                    }
                }
                resolved = best.map(|(_, id)| id);
            }
        }
        let target_id = resolved.unwrap_or(cur_fid);
        let sig = pre_out
            .mesh
            .faces
            .iter()
            .find(|f| f.id == target_id)
            .map(FaceSignature::from);
        (target_id, sig)
    };

    let empty_fmap = std::collections::HashMap::new();
    let map_edge = |cur_eid: u32| -> (u32, Option<hainbuch_core::EdgeSignature>) {
        if cur_eid == 0 {
            return (0, None);
        }
        let mut resolved = crate::viewport::section_view::map_section_edge_to_base(
            current_mesh,
            &pre_out.mesh,
            &[],
            &empty_fmap,
            cur_eid,
            None,
        );
        if resolved.is_none() {
            if let Some(ce) = current_mesh.edges.iter().find(|e| e.id == cur_eid) {
                let mut best: Option<(f64, u32)> = None;
                for pe in &pre_out.mesh.edges {
                    if pe.curve_type != ce.curve_type && pe.is_circular != ce.is_circular {
                        continue;
                    }
                    let score = dist3(pe.midpoint, ce.midpoint)
                        + 0.2 * (pe.length_mm - ce.length_mm).abs()
                        + 0.5 * (pe.radius_mm - ce.radius_mm).abs();
                    if best.map(|b| score < b.0).unwrap_or(true) {
                        best = Some((score, pe.id));
                    }
                }
                resolved = best.map(|(_, id)| id);
            }
        }
        let target_id = resolved.unwrap_or(cur_eid);
        let sig = pre_out
            .mesh
            .edges
            .iter()
            .find(|e| e.id == target_id)
            .map(hainbuch_core::EdgeSignature::from);
        (target_id, sig)
    };

    if let Some(node) = doc.feature_mut(fid) {
        match &mut node.kind {
            FeatureKind::Fillet {
                edge_ids,
                edge_signatures,
                ..
            }
            | FeatureKind::Chamfer {
                edge_ids,
                edge_signatures,
                ..
            }
            | FeatureKind::AsymmetricChamfer {
                edge_ids,
                edge_signatures,
                ..
            } => {
                let mut new_ids = Vec::with_capacity(edge_ids.len());
                let mut new_sigs = Vec::with_capacity(edge_ids.len());
                for &eid in edge_ids.iter() {
                    let (peid, psig) = map_edge(eid);
                    if peid > 0 && !new_ids.contains(&peid) {
                        new_ids.push(peid);
                        if let Some(s) = psig {
                            new_sigs.push(s);
                        }
                    }
                }
                *edge_ids = new_ids;
                *edge_signatures = if new_sigs.len() == edge_ids.len() {
                    new_sigs
                } else {
                    Vec::new()
                };
            }
            FeatureKind::Shell {
                remove_face_ids,
                face_signatures,
                face_thickness_overrides,
                ..
            } => {
                let mut new_ids = Vec::with_capacity(remove_face_ids.len());
                let mut new_sigs = Vec::with_capacity(remove_face_ids.len());
                for &rfid in remove_face_ids.iter() {
                    let (pfid, psig) = map_face(rfid);
                    if pfid > 0 && !new_ids.contains(&pfid) {
                        new_ids.push(pfid);
                        if let Some(s) = psig {
                            new_sigs.push(s);
                        }
                    }
                }
                *remove_face_ids = new_ids;
                *face_signatures = if new_sigs.len() == remove_face_ids.len() {
                    new_sigs
                } else {
                    Vec::new()
                };
                for (ov_fid, _) in face_thickness_overrides.iter_mut() {
                    let (pfid, _) = map_face(*ov_fid);
                    if pfid > 0 {
                        *ov_fid = pfid;
                    }
                }
            }
            FeatureKind::DeleteFace {
                face_ids,
                face_signatures,
            } => {
                let mut new_ids = Vec::with_capacity(face_ids.len());
                let mut new_sigs = Vec::with_capacity(face_ids.len());
                for &dfid in face_ids.iter() {
                    let (pfid, psig) = map_face(dfid);
                    if pfid > 0 && !new_ids.contains(&pfid) {
                        new_ids.push(pfid);
                        if let Some(s) = psig {
                            new_sigs.push(s);
                        }
                    }
                }
                *face_ids = new_ids;
                *face_signatures = if new_sigs.len() == face_ids.len() {
                    new_sigs
                } else {
                    Vec::new()
                };
            }
            FeatureKind::SketchOnFace {
                face_id,
                face_signature,
                ..
            } => {
                let (pfid, psig) = map_face(*face_id);
                *face_id = pfid;
                if let Some(sig) = psig {
                    *face_signature = sig;
                }
            }
            FeatureKind::MoveFace {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::SplitFace {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::ThickenSurface {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                ..
            } => {
                let (pfid, psig) = map_face(*face_id);
                *face_id = pfid;
                *face_signature = psig;
            }
            FeatureKind::Thread {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::Knurl {
                face_id,
                face_signature,
                ..
            }
            | FeatureKind::Groove {
                face_id,
                face_signature,
                ..
            } if *face_id > 0 => {
                let (pfid, psig) = map_face(*face_id);
                *face_id = pfid;
                *face_signature = psig;
            }
            FeatureKind::TextEngrave {
                face_id: Some(fid_ref),
                face_signature,
                ..
            } if *fid_ref > 0 => {
                let (pfid, psig) = map_face(*fid_ref);
                *fid_ref = pfid;
                *face_signature = psig;
            }
            FeatureKind::BoundaryPatchG2 {
                support_face_id: Some(fid_ref),
                ..
            } if *fid_ref > 0 => {
                let (pfid, _) = map_face(*fid_ref);
                *fid_ref = pfid;
            }
            FeatureKind::RefPlane {
                definition: Some(def),
                ..
            } => match def {
                RefPlaneDef::ParallelToFace {
                    face_id,
                    face_signature,
                    ..
                }
                | RefPlaneDef::TangentToCylinder {
                    face_id,
                    face_signature,
                    ..
                } => {
                    let (pfid, psig) = map_face(*face_id);
                    *face_id = pfid;
                    if let Some(sig) = psig {
                        *face_signature = sig;
                    }
                }
                RefPlaneDef::MidplaneBetweenFaces {
                    face1_id,
                    face1_signature,
                    face2_id,
                    face2_signature,
                } => {
                    let (pf1, ps1) = map_face(*face1_id);
                    let (pf2, ps2) = map_face(*face2_id);
                    *face1_id = pf1;
                    if let Some(sig1) = ps1 {
                        *face1_signature = sig1;
                    }
                    *face2_id = pf2;
                    if let Some(sig2) = ps2 {
                        *face2_signature = sig2;
                    }
                }
                _ => {}
            },
            _ => {}
        }
    }

    doc.tnp_face_refs.remove(&fid);
    doc.tnp_edge_refs.remove(&fid);
    doc.auto_bind_tnp_for_feature(fid, &pre_out.tnp_registry);
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commands::{PendingFeatureCmd, PendingFeatureType};
    use hainbuch_core::PartDocument;

    #[test]
    fn rebind_feature_topo_refs_pre_fid_maps_to_upstream_solid_and_binds_tnp() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let out_before = doc.rebuild(0.25);
        // Add a Fillet feature and a downstream HoleWizard after it so downstream face/edge IDs shift
        let first_edge = out_before
            .mesh
            .edges
            .iter()
            .find(|e| e.is_circular && e.radius_mm > 20.0)
            .expect("circular flange edge")
            .id;
        let fillet_fid = doc.push_feature(
            "TestFillet",
            FeatureKind::Fillet {
                radius_mm: 1.0,
                radius_end_mm: None,
                edge_ids: vec![first_edge],
                edge_signatures: Vec::new(),
            },
        );
        doc.push_feature(
            "DownstreamRefPlane",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 35.0),
                definition: None,
                visible: true,
            },
        );
        let current_out = doc.rebuild(0.25);

        // Pick a circular edge from the final downstream mesh and assign it to fillet_fid
        let picked_downstream_eid = current_out
            .mesh
            .edges
            .iter()
            .find(|e| e.is_circular && e.radius_mm > 20.0)
            .expect("downstream circular edge")
            .id;
        if let FeatureKind::Fillet {
            edge_ids,
            edge_signatures,
            ..
        } = &mut doc.feature_mut(fillet_fid).unwrap().kind
        {
            *edge_ids = vec![picked_downstream_eid];
            edge_signatures.clear();
        }

        assert!(rebind_feature_topo_refs_pre_fid(
            &mut doc,
            fillet_fid,
            &current_out.mesh
        ));
        if let FeatureKind::Fillet {
            edge_ids,
            edge_signatures,
            ..
        } = &doc.feature(fillet_fid).unwrap().kind
        {
            assert_eq!(edge_ids.len(), 1);
            assert_eq!(
                edge_signatures.len(),
                1,
                "pre-fid edge signature must be populated"
            );
        } else {
            panic!("expected Fillet");
        }
        assert!(
            doc.tnp_edge_refs.contains_key(&fillet_fid),
            "auto_bind_tnp_for_feature must bind TNP edge reference on pre-fid registry"
        );
    }

    #[test]
    fn surface_extend_pending_command_syncs_3d_face_selection_live() {
        assert!(PendingFeatureType::SurfaceExtend.wants_faces());
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.25);
        let target_fid = out.mesh.faces[0].id;

        let mut cmd = PendingFeatureCmd::start(PendingFeatureType::SurfaceExtend, None, &[], &[]);
        cmd.sync_viewport_selection(&[], &[target_fid], &out.mesh);
        match &cmd.kind {
            FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                ..
            } => {
                assert_eq!(*face_id, target_fid);
                assert!(face_signature.is_some());
            }
            other => panic!("expected SurfaceExtend, got {other:?}"),
        }
    }

    #[test]
    fn geometry_failure_one_click_repair_fixes_oversized_fillet_and_shell() {
        use hainbuch_core::failure::{ErrorClass, FitMeasure};
        use hainbuch_sketch::Sketch2D;

        let mut doc = PartDocument::empty("UiFitRepairTest");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(-10.0, -10.0, 20.0, 20.0, false);
        let sk_id = doc.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "BaseBox",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let base_out = doc.rebuild(0.25);
        let eid = base_out.mesh.edges[0].id;
        let fid_fillet = doc.push_feature(
            "OversizedFillet",
            FeatureKind::Fillet {
                edge_ids: vec![eid],
                edge_signatures: Vec::new(),
                radius_mm: 25.0,
                radius_end_mm: None,
            },
        );
        let fail_out = doc.rebuild(0.25);
        let rep = fail_out
            .diagnostics
            .iter()
            .find(|d| d.feature_id == fid_fillet)
            .and_then(|d| d.failure_report.clone())
            .expect("oversized fillet must emit GeometryFailureReport");
        assert_eq!(rep.code.class, ErrorClass::Refusal);
        let fit = rep.fit.expect("proven passing radius fit");
        assert_eq!(fit.measure, FitMeasure::Radius);
        assert_eq!(fit.entity_id, Some(eid));

        // Simulate PropertyManager transactional dry-run, stale provenance guard, and 1-click commit
        let prov = rep
            .provenance
            .clone()
            .expect("rebuild must attach RepairProvenance");
        let dry_res = hainbuch_core::command_engine::execute_domain_command(
            &mut doc,
            &hainbuch_core::command_engine::DomainCommand::RepairFeatureGeometryFit {
                feature_id: fid_fillet,
                fit,
                provenance: Some(prov.clone()),
            },
            &hainbuch_core::command_engine::CommandExecutionOptions {
                dry_run: true,
                ..Default::default()
            },
        )
        .expect("dry-run repair must succeed");
        assert!(dry_res.0.dry_run && !dry_res.0.committed);

        // Tampered provenance hash must be rejected
        let mut stale_prov = prov.clone();
        stale_prov.doc_hash = hainbuch_core::evidence::ContentHash::from_bytes(b"stale-doc");
        assert!(
            hainbuch_core::command_engine::execute_domain_command(
                &mut doc,
                &hainbuch_core::command_engine::DomainCommand::RepairFeatureGeometryFit {
                    feature_id: fid_fillet,
                    fit,
                    provenance: Some(stale_prov),
                },
                &hainbuch_core::command_engine::CommandExecutionOptions::default(),
            )
            .is_err(),
            "stale provenance must be rejected"
        );

        let (receipt, fixed_out) = hainbuch_core::command_engine::execute_domain_command(
            &mut doc,
            &hainbuch_core::command_engine::DomainCommand::RepairFeatureGeometryFit {
                feature_id: fid_fillet,
                fit,
                provenance: Some(prov),
            },
            &hainbuch_core::command_engine::CommandExecutionOptions::default(),
        )
        .expect("transactional RepairFeatureGeometryFit must succeed");
        assert!(receipt.committed);
        assert!(
            fixed_out.diagnostics.is_empty(),
            "repaired fillet must rebuild cleanly with 0 diagnostics, got {:?}",
            fixed_out.diagnostics
        );
        assert!(fixed_out.mass_props.volume_mm3 > 1_000.0);
    }
}
