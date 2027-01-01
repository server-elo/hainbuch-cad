//! Dedicated Right-Hand PropertyManager Panel (Hainbuch CAD):
//! Collapsible & resizable (`>>` / `<<` toggle buttons).
//! Automatically adapts to:
//! 1. Active Pending Feature Creation Command (Live 3D Preview + [OK] / [Abbrechen])
//! 2. Transactional Editing of Selected Existing Feature ([Uebernehmen] / [Verwerfen] -> 1 Undo step!)
//! 3. Real OpenCASCADE Section View Controls (Multi-Plane X/Y/Z, Cap Color, Saved Presets)

use crate::commands::{HolePickStage, PendingFeatureCmd, Sketch3DCreateMode};
use crate::document::DocumentController;
use crate::ui::dialogs::hole_classification_label_de;
use crate::ui::i18n::{
    active_unit_system, drag_length_mm, drag_length_mm_precision, drag_length_mm_prefixed, t,
};
use crate::ui::icons::{draw_icon_button, draw_icon_chip, draw_inline_icon, CadIcon};
use crate::ui::theme::active_theme_tokens;
use crate::viewport::{SectionAxis, SectionViewManager, SelectionEngine};
use egui::{Frame, Margin, RichText, Stroke};
use hainbuch_core::document::PatternThreadSpec;
use hainbuch_core::sheet_metal::{
    compute_flat_pattern, BendDirection, EdgeFlangeSpec, FlangeEdge, SheetHoleSpec,
};
use hainbuch_core::threads::{
    cylinder_face_axial_interval, lookup_thread_spec, match_external_nominal_diameter,
    match_internal_core_diameter, DIN82_PITCHES_MM, ISO_THREAD_SPECS,
};
use hainbuch_core::{
    BasePlane, BooleanOp, BoundaryPatchMode, EdgeSignature, FaceSignature, FeatureId, FeatureKind,
    HoleClassification, KnurlPattern, PartDocument, PlaneRef, RecognizedHoleEditKind, RefPlaneDef,
    ResolvedRefPlane, SeamContinuityLevel, SurfaceGuideRef, SurfaceProfileRef,
    SurfaceSeamContinuityReport,
};
use hainbuch_kernel::{BrepSolid, DeepHealReport, PlaneFrame, RenderMesh, SurfaceKind};
use hainbuch_sketch::{
    evaluate_spline_2d, sample_ellipse_points, ClosedProfile2D, Sketch3D, Sketch3DEntity,
    SketchEntity, WireSegment2D,
};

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
                            .color(tk.text_primary),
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
    let tk = active_theme_tokens();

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
                .color(tk.accent_primary),
        );
        ui.label(
            RichText::new(t(
                "Parameter einstellen und mit OK in den Feature-Baum uebernehmen.",
                "Adjust parameters and press OK to commit to the feature tree.",
            ))
            .small()
            .color(tk.text_muted),
        );
        ui.add_space(4.0);

        let sheet_metal_err_pre = cmd.validate_sheet_metal_for_doc(&ctrl.doc).err();
        let input_err_pre = cmd.active_input_error.clone();
        let missing_face_tip: Option<String> = input_err_pre.or_else(|| match cmd.hole_pick_stage {
            Some(HolePickStage::SelectFace) => Some(
                "Schritt 1/2: Bitte zuerst eine ebene Ziel-Flaeche im 3D-Viewport anklicken."
                    .to_string(),
            ),
            Some(HolePickStage::PlacePoint { .. }) => Some(
                "Schritt 2/2: Bitte den Bohrungspunkt auf der Flaeche anklicken (oder X/Y eingeben)."
                    .to_string(),
            ),
            _ => match &cmd.kind {
                FeatureKind::Shell {
                    remove_face_ids, ..
                } if remove_face_ids.is_empty() => {
                    Some("Bitte mindestens 1 Oeffnungsflaeche im 3D-Viewport anklicken.".to_string())
                }
                FeatureKind::DeleteFace { face_ids, .. } if face_ids.is_empty() => {
                    Some("Bitte mindestens 1 Flaeche im 3D-Viewport zum Loeschen anklicken.".to_string())
                }
                FeatureKind::MoveFace { face_id, .. } if *face_id == 0 => Some(
                    "Bitte eine planare oder zylindrische Flaeche im 3D-Viewport anklicken."
                        .to_string(),
                ),
                FeatureKind::SplitFace { face_id, .. } if *face_id == 0 => {
                    Some("Bitte eine 3D-Flaeche zum Teilen im 3D-Viewport anklicken.".to_string())
                }
                FeatureKind::ThickenSurface { face_id, .. } if *face_id == 0 => Some(
                    "Bitte eine 3D-Flaeche zum Aufdicken im 3D-Viewport anklicken.".to_string(),
                ),
                FeatureKind::FillPatch { .. }
                | FeatureKind::RuledSurface { .. }
                | FeatureKind::SurfaceExtend { .. }
                | FeatureKind::BoundaryPatchG2 { .. }
                | FeatureKind::GuideLoft { .. } => cmd.validate_before_commit().err(),
                FeatureKind::EditRecognizedHole { .. } => {
                    cmd.edit_recognized_hole_ok_block_reason()
                }
                FeatureKind::SheetMetal { .. }
                | FeatureKind::SheetBaseFlange { .. }
                | FeatureKind::SheetEdgeFlange { .. }
                | FeatureKind::SheetUnfold { .. } => {
                    sheet_metal_err_pre.or_else(|| cmd.preview_error.clone())
                }
                _ => cmd.preview_error.clone(),
            },
        });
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
            if let Some(ref tip) = missing_face_tip {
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
                if cmd.preview_enabled {
                    cmd.mark_dirty();
                } else {
                    cmd.cancel_preview();
                }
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
        let surface_catalog =
            SurfacePickerCatalog::build(&ctrl.doc, &ctrl.resolved_planes, &ctrl.mesh, None);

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
                                    tk.accent_primary,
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
                                    tk.accent_info,
                                ),
                                HolePickStage::PointPlaced { .. } => (
                                    t(
                                        "Punkt gesetzt (Klick auf Flaeche versetzt | OK bestaetigt)",
                                        "Point placed (click face to reposition | OK commits)",
                                    ),
                                    tk.accent_success,
                                ),
                            };
                            egui::Frame::NONE
                                .fill(tk.info_bg)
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
                                                    .color(tk.text_muted),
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
                        let preview_heal = cmd.preview_heal_report.clone();
                        let preview_continuity =
                            cmd.current_preview_surface_continuity_if_fresh().cloned();
                        let preview_stale_or_computing = cmd.preview_is_stale_or_computing();
                        let preview_error_snapshot = cmd.preview_error.clone();
                        let hole_remaining_wall = cmd.recognized_hole_remaining_wall_mm;
                        let empty_bound_params = BoundParamHints::default();
                        crate::ui::i18n::begin_length_input_error_scope(ui.ctx());
                        let editor_changed = ui
                            .push_id(("pending_cmd_editor", cmd.ui_instance_id), |ui| {
                                draw_feature_kind_editor(
                                    ui,
                                    &mut cmd.kind,
                                    None,
                                    &sketches,
                                    &sketches_3d,
                                    &ref_planes,
                                    &surface_catalog,
                                    ctrl.solid.as_ref(),
                                    &ctrl.mesh,
                                    &selection.selected_edges,
                                    &selection.selected_faces,
                                    preview_heal.as_ref(),
                                    preview_continuity.as_ref(),
                                    preview_stale_or_computing,
                                    preview_error_snapshot.as_deref(),
                                    Some(&mut cmd.show_surface_zebra_diagnostic),
                                    hole_remaining_wall,
                                    Some(&mut cmd.pending_pattern_thread),
                                    &empty_bound_params,
                                )
                            })
                            .inner;
                        let input_errors = crate::ui::i18n::take_length_input_errors(ui.ctx());
                        let new_input_error = if input_errors.is_empty() {
                            None
                        } else {
                            Some(input_errors.join(" | "))
                        };
                        if cmd.active_input_error != new_input_error {
                            cmd.active_input_error = new_input_error;
                            ui.ctx().request_repaint();
                        }
                        if cmd.active_input_error.is_some()
                            && matches!(action, PropertyAction::CommitPendingFeature)
                        {
                            action = PropertyAction::None;
                        }
                        if editor_changed {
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
                            cmd.mark_dirty();
                        }

                        let sheet_metal_err_after = cmd.validate_sheet_metal_for_doc(&ctrl.doc).err();
                        let active_input_err = cmd.active_input_error.as_deref();
                        let active_preview_err = cmd
                            .preview_error
                            .as_deref()
                            .or(sheet_metal_err_after.as_deref());
                        if let Some(in_err) = active_input_err {
                            ui.separator();
                            let err_msg = if PendingFeatureCmd::is_sheet_metal_kind(&cmd.kind) {
                                format!("[!] Blech ungültig (Eingabefehler): {in_err}")
                            } else {
                                format!("[!] Ungültige Eingabe (OK gesperrt): {in_err}")
                            };
                            Frame::NONE
                                .fill(tk.error_bg)
                                .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                                .corner_radius(egui::CornerRadius::same(4))
                                .inner_margin(Margin::symmetric(8, 5))
                                .show(ui, |ui| {
                                    ui.colored_label(
                                        tk.accent_primary,
                                        RichText::new(err_msg).small().strong(),
                                    );
                                });
                        } else if matches!(cmd.kind, FeatureKind::RefPlane { .. }) {
                            ui.separator();
                            if cmd.cached_ref_plane_frame().is_some() {
                                ui.colored_label(
                                    tk.accent_success,
                                    RichText::new("OK: 3D-Ebenenvorschau aktiv - bereit fuer OK")
                                        .small(),
                                );
                            } else if let Some(ref err) = cmd.preview_error {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!("[!] {err}")).small(),
                                );
                            } else {
                                ui.colored_label(
                                    tk.accent_primary,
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
                                    tk.accent_primary,
                                    RichText::new(format!("[!] {err}")).small(),
                                );
                            } else {
                                ui.colored_label(
                                    tk.accent_success,
                                    RichText::new(format!(
                                        "OK: 3D-Skizze gueltig ({:.1} mm) - bereit fuer OK",
                                        sketch.total_length_mm()
                                    ))
                                    .small(),
                                );
                            }
                        } else if let Some(err) = active_preview_err {
                            ui.separator();
                            let err_msg = if matches!(
                                cmd.kind,
                                FeatureKind::DeleteFace { .. } | FeatureKind::MoveFace { .. }
                            ) {
                                format!(
                                    "[!] Direct-Edit fehlgeschlagen (atomar blockiert): {err}"
                                )
                            } else if PendingFeatureCmd::is_sheet_metal_kind(&cmd.kind) {
                                if err.starts_with("Blech") {
                                    format!("[!] {err}")
                                } else {
                                    format!("[!] Blech ungültig: {err}")
                                }
                            } else {
                                format!("[!] Vorschau-Fehler: {err}")
                            };
                            Frame::NONE
                                .fill(tk.error_bg)
                                .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                                .corner_radius(egui::CornerRadius::same(4))
                                .inner_margin(Margin::symmetric(8, 5))
                                .show(ui, |ui| {
                                    ui.colored_label(
                                        tk.accent_primary,
                                        RichText::new(err_msg).small().strong(),
                                    );
                                });
                        } else if cmd.preview_is_stale_or_computing() {
                            ui.separator();
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new(cmd.preview_status_summary()).small(),
                            );
                        } else if cmd.preview_enabled && cmd.current_preview_mesh_if_fresh().is_some() {
                            ui.separator();
                            let ok_msg = if matches!(cmd.kind, FeatureKind::EditRecognizedHole { .. }) {
                                format!(
                                    "OK: Async-f64-Vorschau gueltig ({:.1} ms) - bereit fuer OK",
                                    cmd.preview_elapsed_ms
                                )
                            } else {
                                "OK: 3D-Vorschau gueltig - bereit fuer OK".to_string()
                            };
                            ui.colored_label(tk.accent_success, RichText::new(ok_msg).small());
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
                .color(tk.accent_primary),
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
        let surface_catalog =
            SurfacePickerCatalog::build(&ctrl.doc, &ctrl.resolved_planes, &ctrl.mesh, Some(fid));

        let is_tx_dirty = ctrl
            .active_tx
            .as_ref()
            .map(|t| t.feature_id == Some(fid) && t.modified)
            .unwrap_or(false);

        let existing_input_err_id = ui.make_persistent_id(("existing_feat_input_err", fid));
        let existing_input_err_pre: Option<String> = ui
            .ctx()
            .data(|d| d.get_temp::<Option<String>>(existing_input_err_id))
            .flatten();

        if is_tx_dirty {
            egui::Frame::group(ui.style())
                .fill(tk.warning_bg)
                .show(ui, |ui| {
                    ui.label(
                        RichText::new("Transaktion aktiv (ungespeicherte Aenderung)")
                            .small()
                            .strong()
                            .color(tk.accent_warning),
                    );
                    ui.horizontal(|ui| {
                        let tx_commit_enabled = existing_input_err_pre.is_none();
                        let tx_btn = draw_icon_button(
                            ui,
                            CadIcon::FinishSketch,
                            "Uebernehmen",
                            false,
                            tx_commit_enabled,
                            tx_commit_enabled,
                        );
                        if tx_btn.clicked() {
                            match ctrl.commit_transaction_checked() {
                                Ok(Some(lbl)) => {
                                    action = PropertyAction::Toast(format!(
                                        "{lbl} uebernommen (1 Undo-Schritt)"
                                    ));
                                }
                                Ok(None) => {}
                                Err(err) => {
                                    action = PropertyAction::Toast(err);
                                }
                            }
                        } else if let Some(ref tip) = existing_input_err_pre {
                            tx_btn.on_hover_text(format!("Eingabefehler beheben: {tip}"));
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
                .fill(tk.info_bg)
                .stroke(Stroke::new(1.0_f32, tk.border))
                .show(ui, |ui| {
                    ui.horizontal(|ui| {
                        draw_inline_icon(ui, CadIcon::EditPlane, 14.0, None);
                        ui.label(RichText::new("Skizzenebene").strong().color(tk.text_primary));
                    });
                    ui.label(
                        RichText::new(format!("Aktuell: {plane_readout}"))
                            .small()
                            .color(tk.accent_info),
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
                            ui.label(RichText::new("Ref:").small().color(tk.text_muted));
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
                .fill(tk.warning_bg)
                .stroke(Stroke::new(1.2_f32, tk.accent_primary))
                .corner_radius(4.0)
                .inner_margin(6.0)
                .show(ui, |ui| {
                    ui.colored_label(
                        tk.accent_primary,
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
                            .color(tk.text_muted),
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
                ErrorClass::Refusal => ("Geometrie-Grenze", tk.accent_primary, tk.error_bg),
                ErrorClass::Unclassed => (
                    "Unklassifizierter Kernel-Fehler",
                    tk.accent_warning,
                    tk.warning_bg,
                ),
                ErrorClass::Defect => ("Kernel-Defekt", tk.accent_primary, tk.error_bg),
                ErrorClass::ResourceLimit => ("Ressourcenlimit", tk.accent_info, tk.info_bg),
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
                                .color(tk.text_muted),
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
                            .color(tk.text_primary),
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
                        ui.label(RichText::new(suggestion_de).small().color(tk.text_muted));
                    }
                });
            ui.add_space(4.0);
        }

        egui::ScrollArea::vertical()
            .id_salt("existing_prop_scroll")
            .show(ui, |ui| {
                ui.push_id(("existing_feat_edit", fid), |ui| {
                    let mut refs_changed = false;
                    // Guarantee an atomic Undo snapshot exists BEFORE both `node.kind` mutation
                    // and `sync_direct_feature_edit` (even if an inline TNP/Fit repair command
                    // cleared `active_tx` earlier in this same frame).
                    if ctrl
                        .active_tx
                        .as_ref()
                        .map(|t| t.feature_id != Some(fid))
                        .unwrap_or(true)
                    {
                        ctrl.begin_transaction(
                            format!("Bearbeiten: {feat_name_for_tx}"),
                            Some(fid),
                        );
                    }
                    let bound_params = BoundParamHints::for_feature(&ctrl.doc, fid);
                    let solid_ref = ctrl.solid.as_ref();
                    let feat_diag_err: Option<String> = ctrl
                        .diagnostics
                        .iter()
                        .find(|d| {
                            d.feature_id == fid
                                && d.severity == hainbuch_core::eval::Severity::Error
                        })
                        .map(|d| d.message.clone());
                    let prev_pattern_thread = ctrl.doc.circular_hole_pattern_thread(fid).cloned();
                    let mut edited_pattern_thread = prev_pattern_thread.clone();
                    let mut prev_kind_for_sync: Option<FeatureKind> = None;
                    if let Some(node) = ctrl.doc.feature_mut(fid) {
                        ui.horizontal(|ui| {
                            ui.label("Name:");
                            if ui
                                .add(
                                    egui::TextEdit::singleline(&mut node.name)
                                        .id(ui.make_persistent_id(("feat_name_edit", fid))),
                                )
                                .changed()
                            {
                                mutated = true;
                            }
                        });
                        ui.add_space(4.0);
                        let prev_kind = node.kind.clone();
                        let prev_refs = node.kind.explicit_topo_ref_ids();
                        crate::ui::i18n::begin_length_input_error_scope(ui.ctx());
                        if draw_feature_kind_editor(
                            ui,
                            &mut node.kind,
                            Some(fid),
                            &sketches,
                            &sketches_3d,
                            &ref_planes,
                            &surface_catalog,
                            solid_ref,
                            &mesh_arc,
                            &selection.selected_edges,
                            &selection.selected_faces,
                            last_heal.as_ref(),
                            None,
                            false,
                            None,
                            None,
                            None,
                            Some(&mut edited_pattern_thread),
                            &bound_params,
                        ) {
                            mutated = true;
                            prev_kind_for_sync = Some(prev_kind);
                            if node.kind.explicit_topo_ref_ids() != prev_refs {
                                refs_changed = true;
                            }
                        }
                        let existing_input_errors =
                            crate::ui::i18n::take_length_input_errors(ui.ctx());
                        let new_existing_input_err = if existing_input_errors.is_empty() {
                            None
                        } else {
                            Some(existing_input_errors.join(" | "))
                        };
                        if existing_input_err_pre != new_existing_input_err {
                            ui.ctx().data_mut(|d| {
                                d.insert_temp(
                                    existing_input_err_id,
                                    new_existing_input_err.clone(),
                                );
                            });
                            ui.ctx().request_repaint();
                        }
                        if let FeatureKind::SheetMetal { ref part } = node.kind {
                            ui.add_space(4.0);
                            let fp_err = compute_flat_pattern(part).err();
                            let block_reason: Option<String> = new_existing_input_err
                                .clone()
                                .or_else(|| fp_err.clone())
                                .or_else(|| feat_diag_err.clone());
                            if let Some(ref err) = block_reason {
                                if fp_err.is_none() {
                                    Frame::NONE
                                        .fill(tk.error_bg)
                                        .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                                        .corner_radius(egui::CornerRadius::same(4))
                                        .inner_margin(Margin::symmetric(8, 5))
                                        .show(ui, |ui| {
                                            ui.colored_label(
                                                tk.accent_primary,
                                                RichText::new(format!("[!] Blech ungültig: {err}"))
                                                    .small()
                                                    .strong(),
                                            );
                                        });
                                    ui.add_space(4.0);
                                }
                            }
                            let export_enabled = block_reason.is_none();
                            let dxf_btn = draw_icon_button(
                                ui,
                                CadIcon::FlatPattern,
                                "Abwicklung DXF exportieren...",
                                false,
                                export_enabled,
                                export_enabled,
                            );
                            if export_enabled {
                                if dxf_btn
                                    .on_hover_text(
                                        "DIN 6935 Blechabwicklung als Laser-DXF exportieren",
                                    )
                                    .clicked()
                                {
                                    action = PropertyAction::ExportSheetMetalDxf(fid);
                                }
                            } else if let Some(err) = block_reason {
                                dxf_btn.on_hover_text(format!(
                                    "DXF-Export gesperrt — Blech ungültig: {err}"
                                ));
                            }
                        }
                    }
                    if let Some(prev_kind) = prev_kind_for_sync {
                        let sync_notices = ctrl.doc.sync_direct_feature_edit(fid, &prev_kind);
                        if !sync_notices.is_empty() && matches!(action, PropertyAction::None) {
                            action = PropertyAction::Toast(sync_notices.join(" | "));
                        }
                    }
                    if edited_pattern_thread != prev_pattern_thread {
                        match &edited_pattern_thread {
                            Some(spec) => {
                                if let Err(err) = ctrl.doc.set_circular_hole_pattern_thread(
                                    fid,
                                    &spec.designation,
                                    spec.modeled_3d,
                                    spec.left_hand,
                                ) {
                                    action = PropertyAction::Toast(err);
                                } else {
                                    mutated = true;
                                }
                            }
                            None => {
                                if ctrl.doc.clear_circular_hole_pattern_thread(fid) {
                                    mutated = true;
                                }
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
                    .color(tk.text_muted),
                );
    }

    action
}

fn draw_section_controls(ui: &mut egui::Ui, section: &mut SectionViewManager) {
    let tk = active_theme_tokens();
    ui.horizontal(|ui| {
        ui.checkbox(&mut section.plane1.enabled, t("Ebene 1:", "Plane 1:"));
        for ax in [SectionAxis::ZFront, SectionAxis::XRight, SectionAxis::YTop] {
            ui.selectable_value(&mut section.plane1.axis, ax, ax.label_de());
        }
    });
    if section.plane1.enabled {
        ui.horizontal(|ui| {
            crate::ui::i18n::drag_length_mm(ui, &mut section.plane1.offset_mm, 0.5, -120.0..=120.0);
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
            crate::ui::i18n::drag_length_mm(ui, &mut section.plane2.offset_mm, 0.5, -120.0..=120.0);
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
        ui.colored_label(tk.accent_primary, RichText::new(err).small());
    } else {
        ui.label(
            RichText::new(format!(
                "Geschlossene Schnittflaechen (OCCT): {}",
                section.cap_face_ids.len()
            ))
            .small()
            .color(tk.accent_success),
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

#[derive(Default)]
struct BoundParamHints {
    depth_mm: Option<String>,
    radius_mm: Option<String>,
    distance_mm: Option<String>,
    thickness_mm: Option<String>,
    bolt_circle_dia_mm: Option<String>,
    hole_dia_mm: Option<String>,
}

impl BoundParamHints {
    fn for_feature(doc: &PartDocument, fid: FeatureId) -> Self {
        Self {
            depth_mm: doc
                .bound_parameter_for_field(fid, "depth_mm")
                .map(str::to_string),
            radius_mm: doc
                .bound_parameter_for_field(fid, "radius_mm")
                .map(str::to_string),
            distance_mm: doc
                .bound_parameter_for_field(fid, "distance_mm")
                .map(str::to_string),
            thickness_mm: doc
                .bound_parameter_for_field(fid, "thickness_mm")
                .map(str::to_string),
            bolt_circle_dia_mm: doc
                .bound_parameter_for_field(fid, "bolt_circle_dia_mm")
                .map(str::to_string),
            hole_dia_mm: doc
                .bound_parameter_for_field(fid, "hole_dia_mm")
                .map(str::to_string),
        }
    }
}

fn draw_bound_param_chip(ui: &mut egui::Ui, expr: Option<&str>) {
    let Some(expr) = expr else {
        return;
    };
    let tk = active_theme_tokens();
    let chip_resp = Frame::NONE
        .fill(tk.info_bg)
        .stroke(Stroke::new(1.0_f32, tk.accent_info))
        .corner_radius(egui::CornerRadius::same(3))
        .inner_margin(Margin::symmetric(4, 1))
        .show(ui, |ui| {
            ui.label(
                RichText::new(format!("= {expr}"))
                    .small()
                    .color(tk.accent_info),
            )
        })
        .response;
    chip_resp.on_hover_text(format!(
        "Parametrisch gebunden an '{expr}'. Direkte Aenderung aktualisiert den globalen Parameter und alle abhaengigen Features automatisch."
    ));
}

#[allow(clippy::too_many_arguments)]
fn draw_feature_kind_editor(
    ui: &mut egui::Ui,
    kind: &mut FeatureKind,
    current_fid: Option<FeatureId>,
    sketches: &[(FeatureId, String)],
    sketches_3d: &[(FeatureId, String)],
    ref_planes: &[(FeatureId, String)],
    surface_catalog: &SurfacePickerCatalog,
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    selected_edges: &[u32],
    selected_faces: &[u32],
    heal_report: Option<&DeepHealReport>,
    surface_continuity: Option<&SurfaceSeamContinuityReport>,
    preview_stale_or_computing: bool,
    preview_error: Option<&str>,
    show_surface_zebra_diagnostic: Option<&mut bool>,
    recognized_hole_remaining_wall_mm: Option<f64>,
    pattern_thread_edit: Option<&mut Option<PatternThreadSpec>>,
    bound_params: &BoundParamHints,
) -> bool {
    let mut changed = false;
    let tk = active_theme_tokens();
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
                    tk.accent_success,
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
                            .color(tk.text_muted),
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
                draw_bound_param_chip(ui, bound_params.depth_mm.as_deref());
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
                    draw_bound_param_chip(ui, bound_params.depth_mm.as_deref());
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
                    tk.accent_success,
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
                    draw_bound_param_chip(ui, bound_params.depth_mm.as_deref());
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
                draw_bound_param_chip(ui, bound_params.bolt_circle_dia_mm.as_deref());
            });
            ui.horizontal(|ui| {
                ui.label(t("Bohrung Ø:", "Hole Ø:"));
                changed |= drag_length_mm(ui, hole_dia_mm, 0.2, 1.0..=100.0).changed();
                draw_bound_param_chip(ui, bound_params.hole_dia_mm.as_deref());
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
                    draw_bound_param_chip(ui, bound_params.depth_mm.as_deref());
                });
            }
            if let Some(thread_opt) = pattern_thread_edit {
                const BOLT_CIRCLE_THREAD_PRESETS: [&str; 9] = [
                    "M4", "M5", "M6", "M8", "M10", "M12", "M12x1.5", "M16", "M20",
                ];
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label(t("Echtes Gewinde (DIN/ISO):", "Real Thread (DIN/ISO):"));
                    let current_lbl = thread_opt
                        .as_ref()
                        .map(|s| s.designation.as_str())
                        .unwrap_or("Kein (glatte Bohrung)");
                    egui::ComboBox::from_id_salt(("chp_real_thread_cb", current_fid))
                        .selected_text(current_lbl)
                        .show_ui(ui, |ui| {
                            let is_none = thread_opt.is_none();
                            if ui
                                .selectable_label(is_none, "Kein (glatte Bohrung)")
                                .clicked()
                                && !is_none
                            {
                                *thread_opt = None;
                                changed = true;
                            }
                            if let Some(existing) = thread_opt
                                .as_ref()
                                .map(|s| s.designation.clone())
                                .filter(|d| !BOLT_CIRCLE_THREAD_PRESETS.iter().any(|p| p == d))
                            {
                                let _ = ui.selectable_label(true, &existing);
                            }
                            for preset in BOLT_CIRCLE_THREAD_PRESETS {
                                let is_sel =
                                    thread_opt.as_ref().is_some_and(|s| s.designation == preset);
                                if ui.selectable_label(is_sel, preset).clicked() && !is_sel {
                                    let (prev_modeled, prev_lh) = thread_opt
                                        .as_ref()
                                        .map(|s| (s.modeled_3d, s.left_hand))
                                        .unwrap_or((false, false));
                                    if let Some(iso_spec) = lookup_thread_spec(preset) {
                                        *hole_dia_mm = iso_spec.core_drill_mm;
                                        *thread_opt = Some(PatternThreadSpec {
                                            designation: iso_spec.designation.to_string(),
                                            modeled_3d: prev_modeled,
                                            left_hand: prev_lh,
                                        });
                                        changed = true;
                                    }
                                }
                            }
                        });
                });
                if let Some(spec) = thread_opt.as_mut() {
                    if let Some(iso_spec) = lookup_thread_spec(&spec.designation) {
                        ui.label(
                            RichText::new(format!(
                                "DIN/ISO {}: Kernloch Ø{:.2} mm | Steigung {:.2} mm",
                                iso_spec.designation, iso_spec.core_drill_mm, iso_spec.pitch_mm
                            ))
                            .small()
                            .color(tk.accent_info),
                        );
                    }
                    changed |= ui
                        .checkbox(
                            &mut spec.modeled_3d,
                            t("3D-Helix modellieren", "Model 3D Helix"),
                        )
                        .on_hover_text(
                            "Schneidet echte 3D-ISO-68-1-Gewindegaenge (sonst autoritatives kosmetisches DIN-ISO-6410-1-Gewinde)",
                        )
                        .changed();
                }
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
                draw_bound_param_chip(ui, bound_params.radius_mm.as_deref());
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
                draw_bound_param_chip(ui, bound_params.distance_mm.as_deref());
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
                draw_bound_param_chip(ui, bound_params.thickness_mm.as_deref());
            });
            if remove_face_ids.is_empty() {
                ui.colored_label(
                    tk.accent_primary,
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
                    tk.accent_success,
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
                                .color(tk.text_muted),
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
                        .color(tk.text_muted),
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
                                .color(tk.text_muted),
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
                            tk.accent_primary,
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
                        .color(tk.text_muted),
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
                    .color(tk.accent_info),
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
                .color(tk.text_muted),
            );
            ui.add_space(4.0);
            if face_ids.is_empty() {
                ui.colored_label(
                    tk.accent_primary,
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
                            .color(tk.text_muted),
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
                .color(tk.text_muted),
            );
        }
        FeatureKind::EditRecognizedHole {
            classification,
            edit_kind,
            wall_face_ids,
            bottom_face_ids,
            original_diameter_mm,
            original_depth_mm,
            target_diameter_mm,
            target_depth_mm,
            ..
        } => {
            Frame::group(ui.style())
                .fill(tk.info_bg)
                .stroke(Stroke::new(1.0_f32, tk.border))
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(
                            "Direkte reversible Bohrungsbearbeitung auf importiertem B-Rep (keine Rekonstruktion urspruenglicher Skizzenhistorie)",
                        )
                        .small()
                        .strong()
                        .color(tk.text_primary),
                    );
                });
            ui.add_space(4.0);

            let total_faces = wall_face_ids.len() + bottom_face_ids.len();
            egui::Grid::new("edit_recognized_hole_origin_grid")
                .striped(true)
                .spacing([8.0, 2.0])
                .show(ui, |ui| {
                    ui.label(RichText::new("Bohrungstyp:").small().strong());
                    ui.label(
                        RichText::new(hole_classification_label_de(*classification))
                            .small()
                            .color(tk.accent_info),
                    );
                    ui.end_row();
                    ui.label(RichText::new("Ø_alt:").small().strong());
                    ui.label(RichText::new(format!("{original_diameter_mm:.3} mm")).small());
                    ui.end_row();
                    ui.label(RichText::new("Tiefe_alt:").small().strong());
                    ui.label(RichText::new(format!("{original_depth_mm:.3} mm")).small());
                    ui.end_row();
                    ui.label(RichText::new("Flaechengruppe:").small().strong());
                    ui.label(
                        RichText::new(format!(
                            "{total_faces} Flaechen ({} Wand, {} Boden)",
                            wall_face_ids.len(),
                            bottom_face_ids.len()
                        ))
                        .small()
                        .color(tk.text_muted),
                    );
                    ui.end_row();
                    if let Some(rw) = recognized_hole_remaining_wall_mm {
                        ui.label(RichText::new("Reststeg:").small().strong());
                        ui.label(RichText::new(format!("{rw:.3} mm")).small());
                        ui.end_row();
                    }
                });
            ui.separator();

            if !classification.supports_direct_edit() {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(
                        "[!] E_UNSUPPORTED: Nur Durchgangsbohrungen (Through) und flache Sackloecher (BlindFlat) werden direkt bearbeitet.",
                    )
                    .small(),
                );
            } else {
                // Target diameter input (exact f64, 3 decimal places)
                let dia_val = target_diameter_mm.get_or_insert(*original_diameter_mm);
                ui.horizontal(|ui| {
                    ui.label(RichText::new("Ziel-Durchmesser (mm):").small().strong());
                    if drag_length_mm_precision(ui, dia_val, "Ø ", 0.1, 0.0..=10_000.0, 3).changed()
                    {
                        changed = true;
                    }
                    if (*dia_val - *original_diameter_mm).abs() >= 2e-4
                        && ui
                            .small_button("Reset")
                            .on_hover_text("Ausgangs-Durchmesser wiederherstellen")
                            .clicked()
                    {
                        *dia_val = *original_diameter_mm;
                        changed = true;
                    }
                });

                // Target depth input — STRICTLY ONLY for BlindFlat, NEVER for Through!
                if *classification == HoleClassification::BlindFlat {
                    let depth_val = target_depth_mm.get_or_insert(*original_depth_mm);
                    ui.horizontal(|ui| {
                        ui.label(RichText::new("Ziel-Tiefe (mm):").small().strong());
                        if drag_length_mm_precision(ui, depth_val, "T ", 0.1, 0.0..=10_000.0, 3)
                            .changed()
                        {
                            changed = true;
                        }
                        if (*depth_val - *original_depth_mm).abs() >= 1e-4
                            && ui
                                .small_button("Reset")
                                .on_hover_text("Ausgangs-Tiefe wiederherstellen")
                                .clicked()
                        {
                            *depth_val = *original_depth_mm;
                            changed = true;
                        }
                    });
                    if let Some(rw) = recognized_hole_remaining_wall_mm {
                        let est_web = rw - (*depth_val - *original_depth_mm);
                        let (lbl, col) = if !est_web.is_finite() || est_web <= 0.05 {
                            (
                                format!(
                                    "Geschaetzter Reststeg: {:.3} mm (Durchbruch-Warnung!)",
                                    est_web
                                ),
                                tk.accent_primary,
                            )
                        } else {
                            (
                                format!("Geschaetzter Reststeg: {est_web:.3} mm"),
                                tk.accent_success,
                            )
                        };
                        ui.colored_label(col, RichText::new(lbl).small());
                    }
                } else {
                    ui.label(
                        RichText::new(
                            "Ziel-Tiefe: gesperrt (Durchgangsbohrung — nur Durchmesser aenderbar)",
                        )
                        .small()
                        .color(tk.text_muted),
                    );
                }

                // Keep edit_kind synchronized for BlindFlat after any UI change
                if changed && *classification == HoleClassification::BlindFlat {
                    let dia_changed = target_diameter_mm.is_some_and(|d| {
                        !d.is_finite() || (d - *original_diameter_mm).abs() >= 2e-4
                    });
                    let depth_changed = target_depth_mm
                        .is_some_and(|h| !h.is_finite() || (h - *original_depth_mm).abs() >= 1e-4);
                    *edit_kind = match (dia_changed, depth_changed) {
                        (true, true) => RecognizedHoleEditKind::DiameterAndDepth,
                        (true, false) => RecognizedHoleEditKind::DiameterOnly,
                        (false, true) => RecognizedHoleEditKind::DepthOnly,
                        (false, false) => RecognizedHoleEditKind::DepthOnly,
                    };
                }

                let mode_lbl = match *edit_kind {
                    RecognizedHoleEditKind::DepthOnly => "Modus: Nur Tiefe",
                    RecognizedHoleEditKind::DiameterOnly => "Modus: Nur Durchmesser",
                    RecognizedHoleEditKind::DiameterAndDepth => "Modus: Durchmesser + Tiefe",
                };
                ui.label(RichText::new(mode_lbl).small().color(tk.text_muted));
                if let Some(err) = preview_error {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(format!("Validierung / Fail-Closed: {err}")).small(),
                    );
                } else if preview_stale_or_computing {
                    ui.colored_label(
                        tk.accent_warning,
                        RichText::new("Async-f64-Vorschau wird berechnet...").small(),
                    );
                }
            }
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
                    tk.accent_success,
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
                .color(tk.text_muted),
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
                    tk.accent_success
                } else {
                    tk.accent_primary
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
                    .color(tk.text_muted),
                );
                if !rep.error.is_empty() {
                    ui.colored_label(tk.accent_primary, RichText::new(&rep.error).small());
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
                    .color(tk.text_primary),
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
            let active_sheet_input_errs = crate::ui::i18n::active_length_input_errors(ui.ctx());
            if !active_sheet_input_errs.is_empty() {
                Frame::NONE
                    .fill(tk.error_bg)
                    .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                    .corner_radius(egui::CornerRadius::same(4))
                    .inner_margin(Margin::symmetric(8, 5))
                    .show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new("Abwicklung gesperrt — Eingabefehler beheben")
                                .small()
                                .strong(),
                        );
                    });
            } else {
                match compute_flat_pattern(part) {
                    Ok(fp) => {
                        ui.colored_label(
                            tk.accent_info,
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
                        Frame::NONE
                            .fill(tk.error_bg)
                            .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                            .corner_radius(egui::CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!("Blech ungültig: {err}"))
                                        .small()
                                        .strong(),
                                );
                            });
                    }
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
                        .small_button(RichText::new("X").color(tk.accent_primary))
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
                        .small_button(RichText::new("X").color(tk.accent_primary))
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
                        .small_button(RichText::new("X").color(tk.accent_primary))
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
                        .small_button(RichText::new("X").color(tk.accent_primary))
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
                    ui.colored_label(tk.accent_info, format!("Ziel: Planflaeche #{fid}"));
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
                    tk.accent_info,
                    RichText::new(format!("Ziel-Flaeche: #{face_id}")).strong(),
                );
            } else {
                ui.colored_label(
                    tk.accent_primary,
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
            profile_a_ref,
            profile_b_ref,
            thickness_mm,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Wanddicke (0 = Vollkoerper):", "Thickness (0 = Solid):"));
                changed |= drag_length_mm(ui, thickness_mm, 0.2, 0.0..=500.0).changed();
            });
            ui.add_space(3.0);
            changed |= draw_surface_profile_selector(
                ui,
                "ruled_prof_a",
                "Profil A (Start-Kontur)",
                "Profile A (Start Loop)",
                profile_a_ref,
                loop_a_3d,
                surface_catalog,
                solid,
                mesh,
                selected_faces,
                selected_edges,
            );
            ui.add_space(4.0);
            changed |= draw_surface_profile_selector(
                ui,
                "ruled_prof_b",
                "Profil B (Ziel-Kontur)",
                "Profile B (End Loop)",
                profile_b_ref,
                loop_b_3d,
                surface_catalog,
                solid,
                mesh,
                selected_faces,
                selected_edges,
            );
            if let Some(zebra_flag) = show_surface_zebra_diagnostic {
                ui.add_space(4.0);
                draw_surface_zebra_diagnostic_checkbox(ui, zebra_flag);
            }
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
            let unit = active_unit_system();
            if *face_id == 0 && face_signature.is_none() {
                egui::Frame::new()
                    .fill(tk.error_bg)
                    .stroke(Stroke::new(1.0_f32, tk.accent_primary))
                    .corner_radius(3.0)
                    .inner_margin(5.0)
                    .show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(t(
                                "Keine Flaeche gewaehlt — bitte 3D-Flaeche waehlen",
                                "No face selected — please select a 3D face",
                            ))
                            .strong()
                            .small(),
                        );
                    });
            } else {
                let face_meta = mesh.faces.iter().find(|f| f.id == *face_id);
                let kind_lbl = face_meta
                    .map(|f| surface_kind_label_de(f.surface_type))
                    .unwrap_or("Flaeche");
                let area_txt = face_meta
                    .map(|f| format!(" | {}", unit.format_area_mm2(f.area_mm2)))
                    .unwrap_or_default();
                let sig_txt = if face_signature.is_some() {
                    t("TNP-Signatur gebunden", "TNP signature bound")
                } else {
                    t("ohne Signatur", "no signature")
                };
                ui.colored_label(
                    tk.accent_info,
                    RichText::new(format!(
                        "{}: F{} ({kind_lbl}{area_txt})",
                        t("Ziel-Flaeche", "Target Face"),
                        *face_id
                    ))
                    .strong()
                    .small(),
                );
                ui.label(RichText::new(sig_txt).small().color(tk.text_muted));
            }
            ui.horizontal_wrapped(|ui| {
                if let Some(&sel_f) = selected_faces.last() {
                    if ui
                        .small_button(format!(
                            "{} (F{sel_f})",
                            t("Auswahl uebernehmen", "Use Selected Face")
                        ))
                        .clicked()
                    {
                        *face_id = sel_f;
                        *face_signature = mesh
                            .faces
                            .iter()
                            .find(|f| f.id == sel_f)
                            .map(FaceSignature::from);
                        changed = true;
                    }
                }
                if (*face_id > 0 || face_signature.is_some())
                    && ui.small_button(t("Loesen", "Clear")).clicked()
                {
                    *face_id = 0;
                    *face_signature = None;
                    changed = true;
                }
            });
            ui.horizontal(|ui| {
                ui.label(t("Verlaengerung:", "Extension:"));
                changed |= drag_length_mm(ui, distance_mm, 0.5, 0.05..=5000.0).changed();
            });
        }
        FeatureKind::BoundaryPatchG2 {
            boundary_3d,
            boundary_ref,
            interior_guides_3d,
            thickness_mm,
            support_face_id,
            support_face_signature,
            continuity_mode,
        } => {
            let has_support =
                support_face_id.is_some_and(|id| id > 0) || support_face_signature.is_some();
            let mut active_mode =
                BoundaryPatchMode::effective_for_legacy(*continuity_mode, has_support);

            ui.label(
                RichText::new(t("Kontinuitaets-Modus:", "Continuity Mode:"))
                    .strong()
                    .small(),
            );
            let mode_label = |m: BoundaryPatchMode| -> &'static str {
                match m {
                    BoundaryPatchMode::FreeC0Plate => t(
                        "Freie C0-Plattenflaeche (kein G2-Nachweis)",
                        "Free C0 Plate Surface (no G2 proof)",
                    ),
                    BoundaryPatchMode::SupportedG1Tangent => t(
                        "G1-Tangential an Stuetzflaeche",
                        "G1 Tangent to Support Face",
                    ),
                    BoundaryPatchMode::SupportedG2Curvature => t(
                        "G2-Kruemmungsstetig an Stuetzflaeche",
                        "G2 Curvature-Continuous to Support Face",
                    ),
                }
            };
            egui::ComboBox::from_id_salt(("boundary_patch_mode_cb", current_fid))
                .selected_text(mode_label(active_mode))
                .width(230.0)
                .show_ui(ui, |ui| {
                    for candidate in [
                        BoundaryPatchMode::FreeC0Plate,
                        BoundaryPatchMode::SupportedG1Tangent,
                        BoundaryPatchMode::SupportedG2Curvature,
                    ] {
                        if ui
                            .selectable_value(&mut active_mode, candidate, mode_label(candidate))
                            .changed()
                        {
                            *continuity_mode = Some(active_mode);
                            if active_mode == BoundaryPatchMode::FreeC0Plate {
                                *support_face_id = None;
                                *support_face_signature = None;
                            }
                            changed = true;
                        }
                    }
                });

            ui.horizontal(|ui| {
                ui.label(t("Patch-Dicke:", "Patch Thickness:"));
                changed |= drag_length_mm(ui, thickness_mm, 0.2, 0.1..=500.0).changed();
            });

            // Support Face section (captures BOTH support_face_id AND support_face_signature)
            ui.add_space(3.0);
            let support_required = active_mode.requires_support_face();
            let support_border = if support_required && !has_support {
                tk.accent_primary
            } else if has_support {
                tk.accent_info
            } else {
                tk.border
            };
            egui::Frame::new()
                .fill(tk.surface_bg)
                .stroke(Stroke::new(1.0_f32, support_border))
                .corner_radius(3.0)
                .inner_margin(5.0)
                .show(ui, |ui| {
                    ui.label(
                        RichText::new(t("Stuetzflaeche (TNP):", "Support Face (TNP):"))
                            .strong()
                            .small(),
                    );
                    if let Some(sfid) = (*support_face_id).filter(|&id| id > 0) {
                        let kind_lbl = mesh
                            .faces
                            .iter()
                            .find(|f| f.id == sfid)
                            .map(|f| surface_kind_label_de(f.surface_type))
                            .unwrap_or("Flaeche");
                        let sig_badge = if support_face_signature.is_some() {
                            t("TNP-Signatur erfasst", "TNP signature captured")
                        } else {
                            t("Signatur wird bei Uebernahme erfasst", "signature pending")
                        };
                        ui.colored_label(
                            tk.accent_info,
                            RichText::new(format!("F{sfid} ({kind_lbl}) — {sig_badge}")).small(),
                        );
                    } else if support_required {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(t(
                                "[!] Keine Stuetzflaeche gebunden — fuer G1/G2 bitte 3D-Flaeche waehlen & binden",
                                "[!] No support face bound — select & bind a 3D face for G1/G2",
                            ))
                            .small(),
                        );
                    } else {
                        ui.label(
                            RichText::new(t(
                                "Freier C0-Modus (keine Stuetzflaeche, kein G1/G2-Nachweis)",
                                "Free C0 mode (no support face, no G1/G2 proof)",
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                    }
                    ui.horizontal_wrapped(|ui| {
                        if let Some(&sel_f) = selected_faces.last() {
                            if ui
                                .small_button(format!(
                                    "{} (F{sel_f})",
                                    t("Stuetzflaeche binden", "Bind Support Face")
                                ))
                                .clicked()
                            {
                                *support_face_id = Some(sel_f);
                                *support_face_signature = mesh
                                    .faces
                                    .iter()
                                    .find(|f| f.id == sel_f)
                                    .map(FaceSignature::from);
                                if active_mode == BoundaryPatchMode::FreeC0Plate {
                                    *continuity_mode = Some(BoundaryPatchMode::SupportedG1Tangent);
                                }
                                changed = true;
                            }
                        }
                        if has_support && ui.small_button(t("Loesen", "Clear")).clicked() {
                            *support_face_id = None;
                            *support_face_signature = None;
                            changed = true;
                        }
                    });
                });

            ui.add_space(4.0);
            changed |= draw_surface_profile_selector(
                ui,
                "boundary_patch_loop",
                "Randkurve (3D-Kontur)",
                "Boundary Loop (3D)",
                boundary_ref,
                boundary_3d,
                surface_catalog,
                solid,
                mesh,
                selected_faces,
                selected_edges,
            );

            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!(
                        "{} ({}):",
                        t("Optionale Innenleitpunkte", "Optional Interior Guides"),
                        interior_guides_3d.len()
                    ))
                    .strong()
                    .small(),
                );
                if ui.small_button(t("+ Leitpunkt", "+ Guide Pt")).clicked() {
                    let seed = interior_guides_3d
                        .last()
                        .copied()
                        .unwrap_or([0.0, 5.0, 0.0]);
                    interior_guides_3d.push([seed[0], seed[1], seed[2]]);
                    changed = true;
                }
            });
            let mut rm_guide: Option<usize> = None;
            for (idx, pt) in interior_guides_3d.iter_mut().enumerate() {
                ui.horizontal(|ui| {
                    ui.label(format!("G{}:", idx + 1));
                    changed |=
                        drag_length_mm_prefixed(ui, &mut pt[0], "X ", 0.5, -10_000.0..=10_000.0)
                            .changed();
                    changed |=
                        drag_length_mm_prefixed(ui, &mut pt[1], "Y ", 0.5, -10_000.0..=10_000.0)
                            .changed();
                    changed |=
                        drag_length_mm_prefixed(ui, &mut pt[2], "Z ", 0.5, -10_000.0..=10_000.0)
                            .changed();
                    if ui.small_button("-").clicked() {
                        rm_guide = Some(idx);
                    }
                });
            }
            if let Some(rm) = rm_guide {
                interior_guides_3d.remove(rm);
                changed = true;
            }

            // Honest Requested vs Achieved Seam Continuity panel
            ui.add_space(4.0);
            draw_surface_continuity_report_card(
                ui,
                surface_continuity,
                preview_stale_or_computing,
                preview_error,
            );

            if let Some(zebra_flag) = show_surface_zebra_diagnostic {
                ui.add_space(4.0);
                draw_surface_zebra_diagnostic_checkbox(ui, zebra_flag);
            }
        }
        FeatureKind::GuideLoft {
            start_loop_3d,
            end_loop_3d,
            guide_curve_3d,
            start_profile_ref,
            end_profile_ref,
            guide_ref,
            num_sections,
            twist_deg,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Zwischenschnitte:", "Intermediate Sections:"));
                let mut n = (*num_sections as usize).clamp(2, 32);
                if ui.add(egui::Slider::new(&mut n, 2..=32)).changed() {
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
            ui.add_space(3.0);
            changed |= draw_surface_profile_selector(
                ui,
                "guide_loft_start",
                "Start-Profil",
                "Start Profile",
                start_profile_ref,
                start_loop_3d,
                surface_catalog,
                solid,
                mesh,
                selected_faces,
                selected_edges,
            );
            ui.add_space(4.0);
            changed |= draw_surface_profile_selector(
                ui,
                "guide_loft_end",
                "End-Profil",
                "End Profile",
                end_profile_ref,
                end_loop_3d,
                surface_catalog,
                solid,
                mesh,
                selected_faces,
                selected_edges,
            );
            ui.add_space(4.0);
            changed |= draw_surface_guide_selector(
                ui,
                "guide_loft_rail",
                "Leitkurve (Guide Curve)",
                "Guide Curve",
                guide_ref,
                guide_curve_3d,
                surface_catalog,
                solid,
                mesh,
                selected_edges,
            );
            if let Some(zebra_flag) = show_surface_zebra_diagnostic {
                ui.add_space(4.0);
                draw_surface_zebra_diagnostic_checkbox(ui, zebra_flag);
            }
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
                .color(tk.text_muted),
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
                        .color(tk.text_muted),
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
                    .color(tk.text_muted),
                );
            }
        }
        FeatureKind::FillPatch {
            boundary_3d,
            boundary_ref,
            thickness_mm,
        } => {
            ui.horizontal(|ui| {
                ui.label(t("Patch-Dicke:", "Patch Thickness:"));
                changed |= drag_length_mm(ui, thickness_mm, 0.2, 0.1..=500.0).changed();
            });
            ui.add_space(3.0);
            changed |= draw_surface_profile_selector(
                ui,
                "fill_patch_boundary",
                "Randkurve (3D-Kontur)",
                "Boundary Loop (3D)",
                boundary_ref,
                boundary_3d,
                surface_catalog,
                solid,
                mesh,
                selected_faces,
                selected_edges,
            );
            if let Some(zebra_flag) = show_surface_zebra_diagnostic {
                ui.add_space(4.0);
                draw_surface_zebra_diagnostic_checkbox(ui, zebra_flag);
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
            let base_sm = hainbuch_core::SheetMetalPart {
                name: "Basisflansch".to_string(),
                params: *params,
                base_width_mm: *base_width_mm,
                base_depth_mm: *base_depth_mm,
                flanges: Vec::new(),
                hems: Vec::new(),
                jogs: Vec::new(),
                holes: Vec::new(),
            };
            ui.add_space(4.0);
            let active_base_input_errs = crate::ui::i18n::active_length_input_errors(ui.ctx());
            if !active_base_input_errs.is_empty() {
                Frame::NONE
                    .fill(tk.error_bg)
                    .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                    .corner_radius(egui::CornerRadius::same(4))
                    .inner_margin(Margin::symmetric(8, 5))
                    .show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new("Abwicklung gesperrt — Eingabefehler beheben")
                                .small()
                                .strong(),
                        );
                    });
            } else {
                match compute_flat_pattern(&base_sm) {
                    Ok(fp) => {
                        ui.colored_label(
                            tk.accent_info,
                            RichText::new(format!(
                                "Platine: {:.1} x {:.1} mm ({:.1} cm²)",
                                fp.flat_width_mm,
                                fp.flat_height_mm,
                                fp.blank_area_mm2 / 100.0,
                            ))
                            .small()
                            .strong(),
                        );
                    }
                    Err(err) => {
                        Frame::NONE
                            .fill(tk.error_bg)
                            .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                            .corner_radius(egui::CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!("Blech ungültig: {err}"))
                                        .small()
                                        .strong(),
                                );
                            });
                    }
                }
            }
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
    let tk = active_theme_tokens();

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
        .color(tk.text_muted),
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

#[derive(Debug, Clone)]
struct LoopSummary3D {
    point_count: usize,
    closed: bool,
    start_mm: [f64; 3],
    end_mm: [f64; 3],
    bbox_min_mm: [f64; 3],
    bbox_max_mm: [f64; 3],
    perimeter_mm: f64,
}

#[derive(Debug, Clone)]
struct CurveSummary3D {
    point_count: usize,
    closed: bool,
    start_mm: [f64; 3],
    end_mm: [f64; 3],
    bbox_min_mm: [f64; 3],
    bbox_max_mm: [f64; 3],
    length_mm: f64,
}

#[derive(Debug, Clone)]
struct Sketch2DOption {
    feature_id: FeatureId,
    name: String,
    closed_profile_count: usize,
    open_warning: Option<String>,
    profile_summaries: Vec<LoopSummary3D>,
    guide_curve_summaries: Vec<CurveSummary3D>,
}

#[derive(Debug, Clone)]
struct Sketch3DOption {
    feature_id: FeatureId,
    name: String,
    closed_loop_count: usize,
    total_length_mm: f64,
    curve_summaries: Vec<CurveSummary3D>,
    closed_loop_summaries: Vec<LoopSummary3D>,
}

#[derive(Debug, Clone, Default)]
struct SurfacePickerCatalog {
    sketches_2d: Vec<Sketch2DOption>,
    sketches_3d: Vec<Sketch3DOption>,
}

impl SurfacePickerCatalog {
    fn build(
        doc: &PartDocument,
        resolved_planes: &[ResolvedRefPlane],
        mesh: &RenderMesh,
        stop_before_fid: Option<FeatureId>,
    ) -> Self {
        let mut catalog = Self::default();
        for feat in &doc.features {
            if stop_before_fid == Some(feat.id) {
                break;
            }
            match &feat.kind {
                FeatureKind::Sketch {
                    plane,
                    plane_feature_id,
                    sketch,
                } => {
                    let frame = plane_feature_id
                        .and_then(|pid| {
                            resolved_planes
                                .iter()
                                .find(|rp| rp.feature_id == Some(pid))
                                .map(|rp| rp.frame)
                        })
                        .unwrap_or_else(|| plane.to_frame());
                    catalog
                        .sketches_2d
                        .push(build_sketch_2d_option(feat.id, &feat.name, sketch, &frame));
                }
                FeatureKind::SketchOnFace {
                    face_id, sketch, ..
                } => {
                    let frame = mesh
                        .faces
                        .iter()
                        .find(|f| f.id == *face_id)
                        .map(plane_frame_from_face_info)
                        .unwrap_or_else(PlaneFrame::front);
                    catalog
                        .sketches_2d
                        .push(build_sketch_2d_option(feat.id, &feat.name, sketch, &frame));
                }
                FeatureKind::Sketch3D { sketch } => {
                    catalog
                        .sketches_3d
                        .push(build_sketch_3d_option(feat.id, &feat.name, sketch));
                }
                _ => {}
            }
        }
        catalog
    }
}

fn plane_frame_from_face_info(f: &hainbuch_kernel::FaceInfo) -> PlaneFrame {
    let origin = f.centroid_world_f64();
    let nx = f64::from(f.normal[0]);
    let ny = f64::from(f.normal[1]);
    let nz = f64::from(f.normal[2]);
    let nlen = (nx * nx + ny * ny + nz * nz).sqrt();
    let normal = if nlen > 1e-9 {
        [nx / nlen, ny / nlen, nz / nlen]
    } else {
        [0.0, 1.0, 0.0]
    };
    let ref_v = if normal[1].abs() < 0.9 {
        [0.0, 1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let ux = ref_v[1] * normal[2] - ref_v[2] * normal[1];
    let uy = ref_v[2] * normal[0] - ref_v[0] * normal[2];
    let uz = ref_v[0] * normal[1] - ref_v[1] * normal[0];
    let ulen = (ux * ux + uy * uy + uz * uz).sqrt().max(1e-12);
    let u_axis = [ux / ulen, uy / ulen, uz / ulen];
    let v_axis = [
        normal[1] * u_axis[2] - normal[2] * u_axis[1],
        normal[2] * u_axis[0] - normal[0] * u_axis[2],
        normal[0] * u_axis[1] - normal[1] * u_axis[0],
    ];
    PlaneFrame {
        origin,
        u_axis,
        v_axis,
        normal,
    }
}

fn map_2d_to_3d(frame: &PlaneFrame, p: [f64; 2]) -> [f64; 3] {
    [
        frame.origin[0] + p[0] * frame.u_axis[0] + p[1] * frame.v_axis[0],
        frame.origin[1] + p[0] * frame.u_axis[1] + p[1] * frame.v_axis[1],
        frame.origin[2] + p[0] * frame.u_axis[2] + p[1] * frame.v_axis[2],
    ]
}

fn dist3_f64_pair(a: [f64; 3], b: [f64; 3]) -> f64 {
    let dx = a[0] - b[0];
    let dy = a[1] - b[1];
    let dz = a[2] - b[2];
    (dx * dx + dy * dy + dz * dz).sqrt()
}

fn summarize_3d_loop(pts: &[[f64; 3]], closed: bool, flip: bool) -> Option<LoopSummary3D> {
    if pts.is_empty() || !pts.iter().all(|p| p.iter().all(|v| v.is_finite())) {
        return None;
    }
    let ordered: Vec<[f64; 3]> = if flip {
        pts.iter().copied().rev().collect()
    } else {
        pts.to_vec()
    };
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    for p in &ordered {
        for axis in 0..3 {
            bmin[axis] = bmin[axis].min(p[axis]);
            bmax[axis] = bmax[axis].max(p[axis]);
        }
    }
    let mut perimeter_mm = 0.0_f64;
    for pair in ordered.windows(2) {
        perimeter_mm += dist3_f64_pair(pair[0], pair[1]);
    }
    if closed && ordered.len() >= 2 {
        if let (Some(&first), Some(&last)) = (ordered.first(), ordered.last()) {
            perimeter_mm += dist3_f64_pair(last, first);
        }
    }
    let start_mm = ordered.first().copied().unwrap_or([0.0, 0.0, 0.0]);
    let end_mm = ordered.last().copied().unwrap_or(start_mm);
    Some(LoopSummary3D {
        point_count: ordered.len(),
        closed,
        start_mm,
        end_mm,
        bbox_min_mm: bmin,
        bbox_max_mm: bmax,
        perimeter_mm,
    })
}

fn summarize_3d_curve(pts: &[[f64; 3]], closed: bool, flip: bool) -> Option<CurveSummary3D> {
    if pts.is_empty() || !pts.iter().all(|p| p.iter().all(|v| v.is_finite())) {
        return None;
    }
    let ordered: Vec<[f64; 3]> = if flip {
        pts.iter().copied().rev().collect()
    } else {
        pts.to_vec()
    };
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    for p in &ordered {
        for axis in 0..3 {
            bmin[axis] = bmin[axis].min(p[axis]);
            bmax[axis] = bmax[axis].max(p[axis]);
        }
    }
    let mut length_mm = 0.0_f64;
    for pair in ordered.windows(2) {
        length_mm += dist3_f64_pair(pair[0], pair[1]);
    }
    if closed && ordered.len() >= 2 {
        if let (Some(&first), Some(&last)) = (ordered.first(), ordered.last()) {
            length_mm += dist3_f64_pair(last, first);
        }
    }
    let start_mm = ordered.first().copied().unwrap_or([0.0, 0.0, 0.0]);
    let end_mm = ordered.last().copied().unwrap_or(start_mm);
    Some(CurveSummary3D {
        point_count: ordered.len(),
        closed,
        start_mm,
        end_mm,
        bbox_min_mm: bmin,
        bbox_max_mm: bmax,
        length_mm,
    })
}

fn sample_closed_profile_2d_to_3d(prof: &ClosedProfile2D, frame: &PlaneFrame) -> Vec<[f64; 3]> {
    match prof {
        ClosedProfile2D::Circle { cx, cy, radius, .. } => {
            let n = 24usize;
            (0..n)
                .map(|i| {
                    let ang = std::f64::consts::TAU * (i as f64) / (n as f64);
                    map_2d_to_3d(frame, [cx + radius * ang.cos(), cy + radius * ang.sin()])
                })
                .collect()
        }
        ClosedProfile2D::Polygon { points, .. } => {
            points.iter().map(|&p| map_2d_to_3d(frame, p)).collect()
        }
        ClosedProfile2D::WireLoop { segments, .. } => {
            let mut pts = Vec::new();
            for seg in segments {
                match seg {
                    WireSegment2D::Line { start, .. } => pts.push(map_2d_to_3d(frame, *start)),
                    WireSegment2D::Arc3Pt { start, mid, .. } => {
                        pts.push(map_2d_to_3d(frame, *start));
                        pts.push(map_2d_to_3d(frame, *mid));
                    }
                }
            }
            pts
        }
        ClosedProfile2D::Ellipse {
            cx,
            cy,
            rx,
            ry,
            rotation_rad,
            ..
        } => sample_ellipse_points(*cx, *cy, *rx, *ry, *rotation_rad, 24)
            .into_iter()
            .map(|p| map_2d_to_3d(frame, p))
            .collect(),
        ClosedProfile2D::BSplineLoop { control_points, .. } => {
            evaluate_spline_2d(control_points, true, 6)
                .into_iter()
                .map(|p| map_2d_to_3d(frame, p))
                .collect()
        }
    }
}

fn build_sketch_2d_option(
    feature_id: FeatureId,
    name: &str,
    sketch: &hainbuch_sketch::Sketch2D,
    frame: &PlaneFrame,
) -> Sketch2DOption {
    let profiles = sketch.extract_profiles();
    let profile_summaries: Vec<LoopSummary3D> = profiles
        .iter()
        .filter_map(|prof| {
            let pts = sample_closed_profile_2d_to_3d(prof, frame);
            summarize_3d_loop(&pts, true, false)
        })
        .collect();
    let mut guide_curve_summaries = Vec::new();
    for ent in &sketch.entities {
        if ent.is_construction() {
            continue;
        }
        match ent {
            SketchEntity::Line { start, end, .. } => {
                if let (Some(a), Some(b)) = (sketch.point_coords(*start), sketch.point_coords(*end))
                {
                    let pts = [map_2d_to_3d(frame, a), map_2d_to_3d(frame, b)];
                    if let Some(s) = summarize_3d_curve(&pts, false, false) {
                        guide_curve_summaries.push(s);
                    }
                }
            }
            SketchEntity::Arc {
                center, start, end, ..
            } => {
                if let (Some(c), Some(a), Some(b)) = (
                    sketch.point_coords(*center),
                    sketch.point_coords(*start),
                    sketch.point_coords(*end),
                ) {
                    let mid = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
                    let dx = mid[0] - c[0];
                    let dy = mid[1] - c[1];
                    let r = ((a[0] - c[0]).hypot(a[1] - c[1])).max(1e-6);
                    let mlen = dx.hypot(dy);
                    let arc_mid = if mlen > 1e-9 {
                        [c[0] + dx / mlen * r, c[1] + dy / mlen * r]
                    } else {
                        mid
                    };
                    let pts = [
                        map_2d_to_3d(frame, a),
                        map_2d_to_3d(frame, arc_mid),
                        map_2d_to_3d(frame, b),
                    ];
                    if let Some(s) = summarize_3d_curve(&pts, false, false) {
                        guide_curve_summaries.push(s);
                    }
                }
            }
            SketchEntity::Spline {
                control_points,
                closed,
                ..
            } => {
                let coords: Vec<[f64; 2]> = control_points
                    .iter()
                    .filter_map(|&pid| sketch.point_coords(pid))
                    .collect();
                let sampled: Vec<[f64; 3]> = evaluate_spline_2d(&coords, *closed, 8)
                    .into_iter()
                    .map(|p| map_2d_to_3d(frame, p))
                    .collect();
                if let Some(s) = summarize_3d_curve(&sampled, *closed, false) {
                    guide_curve_summaries.push(s);
                }
            }
            _ => {}
        }
    }
    let closed_profile_count = profile_summaries.len();
    let open_warning = if closed_profile_count == 0 {
        if sketch.entities.is_empty() {
            Some(t("Warnung: Skizze ist leer", "Warning: Sketch is empty").to_string())
        } else {
            Some(
                t(
                    "Warnung: Kein geschlossenes Profil gefunden (Skizze offen/ungueltig)",
                    "Warning: No closed profile found (sketch open/invalid)",
                )
                .to_string(),
            )
        }
    } else {
        None
    };
    Sketch2DOption {
        feature_id,
        name: name.to_string(),
        closed_profile_count,
        open_warning,
        profile_summaries,
        guide_curve_summaries,
    }
}

fn build_sketch_3d_option(feature_id: FeatureId, name: &str, sketch: &Sketch3D) -> Sketch3DOption {
    let polylines = sketch.sample_spine_polylines(24);
    let mut curve_summaries = Vec::new();
    let mut closed_loop_summaries = Vec::new();
    for poly in &polylines {
        let is_closed = poly.len() >= 3
            && match (poly.first(), poly.last()) {
                (Some(&first), Some(&last)) => dist3_f64_pair(first, last) <= 0.05,
                _ => false,
            };
        if let Some(cs) = summarize_3d_curve(poly, is_closed, false) {
            curve_summaries.push(cs);
        }
        if is_closed {
            if let Some(ls) = summarize_3d_loop(poly, true, false) {
                closed_loop_summaries.push(ls);
            }
        }
    }
    Sketch3DOption {
        feature_id,
        name: name.to_string(),
        closed_loop_count: closed_loop_summaries.len(),
        total_length_mm: sketch.total_length_mm(),
        curve_summaries,
        closed_loop_summaries,
    }
}

fn format_point_3d_unit(pt: [f64; 3]) -> String {
    let unit = active_unit_system();
    let x = unit.display_from_mm(pt[0]);
    let y = unit.display_from_mm(pt[1]);
    let z = unit.display_from_mm(pt[2]);
    let suf = unit.length_suffix();
    format!("({x:.2}, {y:.2}, {z:.2}) {suf}")
}

fn draw_loop_summary_readout(ui: &mut egui::Ui, summary: &LoopSummary3D) {
    let unit = active_unit_system();
    let tk = active_theme_tokens();
    let closure_txt = if summary.closed {
        t("Geschlossen", "Closed")
    } else {
        t("Offen", "Open")
    };
    ui.label(
        RichText::new(format!(
            "{} Pkt. | {closure_txt} | {}: {}",
            summary.point_count,
            t("Umfang", "Perimeter"),
            unit.format_length(summary.perimeter_mm)
        ))
        .small()
        .color(tk.text_muted),
    );
    ui.label(
        RichText::new(format!(
            "Start: {} -> {}: {}",
            format_point_3d_unit(summary.start_mm),
            t("Ende", "End"),
            format_point_3d_unit(summary.end_mm)
        ))
        .small()
        .color(tk.text_muted),
    );
    let dx = summary.bbox_max_mm[0] - summary.bbox_min_mm[0];
    let dy = summary.bbox_max_mm[1] - summary.bbox_min_mm[1];
    let dz = summary.bbox_max_mm[2] - summary.bbox_min_mm[2];
    ui.label(
        RichText::new(format!(
            "Bounds: {} x {} x {}",
            unit.format_length(dx),
            unit.format_length(dy),
            unit.format_length(dz)
        ))
        .small()
        .color(tk.text_muted),
    );
}

fn draw_curve_summary_readout(ui: &mut egui::Ui, summary: &CurveSummary3D) {
    let unit = active_unit_system();
    let tk = active_theme_tokens();
    let closure_txt = if summary.closed {
        t("Geschlossen", "Closed")
    } else {
        t("Offen", "Open")
    };
    ui.label(
        RichText::new(format!(
            "{} Pkt. | {closure_txt} | {}: {}",
            summary.point_count,
            t("Laenge", "Length"),
            unit.format_length(summary.length_mm)
        ))
        .small()
        .color(tk.text_muted),
    );
    ui.label(
        RichText::new(format!(
            "Start: {} -> {}: {}",
            format_point_3d_unit(summary.start_mm),
            t("Ende", "End"),
            format_point_3d_unit(summary.end_mm)
        ))
        .small()
        .color(tk.text_muted),
    );
    let dx = summary.bbox_max_mm[0] - summary.bbox_min_mm[0];
    let dy = summary.bbox_max_mm[1] - summary.bbox_min_mm[1];
    let dz = summary.bbox_max_mm[2] - summary.bbox_min_mm[2];
    ui.label(
        RichText::new(format!(
            "Bounds: {} x {} x {}",
            unit.format_length(dx),
            unit.format_length(dy),
            unit.format_length(dz)
        ))
        .small()
        .color(tk.text_muted),
    );
}

fn draw_surface_zebra_diagnostic_checkbox(ui: &mut egui::Ui, flag: &mut bool) {
    ui.checkbox(
        flag,
        RichText::new(t(
            "Zebra / Kruemmungskamm (nur visuelle Diagnose, kein Nachweis)",
            "Zebra / Curvature Comb (visual diagnostic only, not a proof)",
        ))
        .small(),
    );
}

fn draw_surface_continuity_report_card(
    ui: &mut egui::Ui,
    report: Option<&SurfaceSeamContinuityReport>,
    preview_stale_or_computing: bool,
    preview_error: Option<&str>,
) {
    let unit = active_unit_system();
    let tk = active_theme_tokens();
    if preview_stale_or_computing {
        egui::Frame::new()
            .fill(tk.warning_bg)
            .stroke(Stroke::new(1.0_f32, tk.accent_warning))
            .corner_radius(3.0)
            .inner_margin(5.0)
            .show(ui, |ui| {
                ui.colored_label(
                    tk.accent_warning,
                    RichText::new(t(
                        "Naht-Kontinuitaet: Vorschau wird aktualisiert (veralteter Bericht ausgeblendet)",
                        "Seam Continuity: Preview updating (stale report hidden)",
                    ))
                    .small(),
                );
            });
        return;
    }

    let Some(rep) = report else {
        egui::Frame::new()
            .fill(tk.surface_bg)
            .stroke(Stroke::new(1.0_f32, tk.border))
            .corner_radius(3.0)
            .inner_margin(5.0)
            .show(ui, |ui| {
                ui.label(
                    RichText::new(t(
                        "Naht-Kontinuitaetspruefung: Noch kein aktueller Bericht (Randkurve/Stuetzflaeche konfigurieren)",
                        "Seam Continuity Verification: No current report yet (configure boundary/support)",
                    ))
                    .small()
                    .color(tk.text_muted),
                );
            });
        return;
    };

    let is_rejected = !rep.meets_requested || preview_error.is_some();
    let is_free_c0 = !is_rejected && rep.requested_continuity == SeamContinuityLevel::G0Position;
    let (badge_txt, border_col, bg_col) = if is_rejected {
        (
            t(
                "ABGELEHNT (Fail-Closed — Soll-Kontinuitaet nicht erreicht)",
                "REJECTED (Fail-Closed — requested continuity not achieved)",
            ),
            tk.accent_primary,
            tk.error_bg,
        )
    } else if is_free_c0 {
        (
            t(
                "Freie C0-Platte (G0 — kein G1/G2-Nachweis)",
                "Free C0 Plate (G0 — no G1/G2 proof)",
            ),
            tk.accent_info,
            tk.info_bg,
        )
    } else {
        (
            t(
                "ERFUELLT (B-Rep Naht-Stichprobenpruefung)",
                "PASSED (B-Rep seam sampling check)",
            ),
            tk.accent_success,
            tk.success_bg,
        )
    };

    egui::Frame::new()
        .fill(bg_col)
        .stroke(Stroke::new(1.1_f32, border_col))
        .corner_radius(4.0)
        .inner_margin(6.0)
        .show(ui, |ui| {
            ui.label(
                RichText::new(t(
                    "Naht-Kontinuitaetspruefung (Soll vs. Ist)",
                    "Seam Continuity Verification (Requested vs. Achieved)",
                ))
                .strong()
                .small()
                .color(tk.text_primary),
            );
            ui.colored_label(border_col, RichText::new(badge_txt).strong().small());
            ui.label(
                RichText::new(format!(
                    "{}: {}  |  {}: {}",
                    t("Angefordert (Soll)", "Requested"),
                    rep.requested_continuity.label_short(),
                    t("Erreicht (Ist)", "Achieved"),
                    rep.achieved_continuity.label_short()
                ))
                .small()
                .strong(),
            );
            ui.label(
                RichText::new(format!(
                    "{}: {}/{} ({} {}/Naht)",
                    t("Qualifizierte Naehte", "Qualified seams"),
                    rep.qualified_seam_count,
                    rep.total_boundary_edge_count,
                    rep.sample_count_per_seam,
                    t("Stichproben", "samples")
                ))
                .small()
                .color(tk.text_muted),
            );
            ui.label(
                RichText::new(format!(
                    "Max. G0-Spalt: {} (Tol <= {})",
                    unit.format_length_measure(rep.max_position_gap_mm),
                    unit.format_length_measure(rep.pos_tol_mm)
                ))
                .small(),
            );
            if let Some(ang_deg) = rep.max_normal_angle_deg {
                ui.label(
                    RichText::new(format!(
                        "Max. G1-Normalenwinkel: {:.3} deg (Tol <= {:.2} deg)",
                        ang_deg, rep.angle_tol_deg
                    ))
                    .small(),
                );
            } else {
                ui.label(
                    RichText::new(t(
                        "Max. G1-Normalenwinkel: — (C0-Modus / keine qualifizierte Naht)",
                        "Max G1 normal angle: — (C0 mode / no qualified seam)",
                    ))
                    .small()
                    .color(tk.text_muted),
                );
            }
            if rep.requested_continuity == SeamContinuityLevel::G2Curvature {
                let any_unverified = rep.seam_edges.iter().any(|s| s.curvature_unverified);
                match rep.max_curvature_diff_inv_mm {
                    Some(kdiff) if !any_unverified => {
                        ui.label(
                            RichText::new(format!(
                                "Max. G2-Kruemmungsdiff.: {:.4} 1/mm (Tol <= {:.4} 1/mm)",
                                kdiff, rep.curvature_tol_inv_mm
                            ))
                            .small(),
                        );
                    }
                    _ => {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(format!(
                                "Max. G2-Kruemmungsdiff.: {} (Tol <= {:.4} 1/mm)",
                                t(
                                    "UNVERIFIZIERT (Ableitung nicht verifiziert)",
                                    "UNVERIFIED (derivative unverified)"
                                ),
                                rep.curvature_tol_inv_mm
                            ))
                            .small(),
                        );
                    }
                }
            }
            if let Some(ref diag) = rep.diagnostic {
                ui.colored_label(border_col, RichText::new(diag).small());
            }
            let caveat = if rep.sampling_caveat.trim().is_empty() {
                t(
                    "Hinweis: Diskrete Stichprobenpruefung entlang der Nahtkanten — kein symbolischer Vollbeweis, keine Fertigungsfreigabe.",
                    "Note: Discrete seam sampling check — not a symbolic proof and not a manufacturing release.",
                )
            } else {
                rep.sampling_caveat.as_str()
            };
            ui.label(RichText::new(caveat).small().color(tk.text_muted));
        });
}

#[allow(clippy::too_many_arguments)]
fn draw_surface_profile_selector(
    ui: &mut egui::Ui,
    id_salt: &str,
    slot_label_de: &'static str,
    slot_label_en: &'static str,
    profile_ref: &mut Option<SurfaceProfileRef>,
    legacy_points: &mut Vec<[f64; 3]>,
    catalog: &SurfacePickerCatalog,
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    selected_faces: &[u32],
    selected_edges: &[u32],
) -> bool {
    let mut changed = false;
    let tk = active_theme_tokens();
    let is_missing = profile_ref.is_none() && legacy_points.is_empty();
    let border_col = if is_missing {
        tk.accent_primary
    } else {
        tk.border
    };

    egui::Frame::new()
        .fill(tk.surface_bg)
        .stroke(Stroke::new(1.0_f32, border_col))
        .corner_radius(3.0)
        .inner_margin(5.0)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(t(slot_label_de, slot_label_en))
                        .strong()
                        .small()
                        .color(tk.text_primary),
                );
                if (!is_missing) && ui.small_button(t("Loesen", "Clear")).clicked() {
                    *profile_ref = None;
                    legacy_points.clear();
                    changed = true;
                }
            });

            // 1. Sketch selector (2D Sketches & 3D Sketches)
            let active_sketch_id = match profile_ref.as_ref() {
                Some(SurfaceProfileRef::SketchProfile { sketch_id, .. }) => Some(*sketch_id),
                _ => None,
            };
            let combo_label = if let Some(sid) = active_sketch_id {
                if let Some(sk2) = catalog.sketches_2d.iter().find(|s| s.feature_id == sid) {
                    format!("2D #{sid} {} ({} Prof.)", sk2.name, sk2.closed_profile_count)
                } else if let Some(sk3) = catalog.sketches_3d.iter().find(|s| s.feature_id == sid) {
                    format!(
                        "3D #{sid} {} ({} Schleifen)",
                        sk3.name, sk3.closed_loop_count
                    )
                } else {
                    format!("Skizze #{sid}")
                }
            } else {
                t("2D-/3D-Skizze waehlen...", "Select 2D/3D Sketch...").to_string()
            };
            ui.horizontal(|ui| {
                ui.label(RichText::new(t("Skizze:", "Sketch:")).small());
                egui::ComboBox::from_id_salt((id_salt, "sketch_cb"))
                    .selected_text(combo_label)
                    .width(175.0)
                    .show_ui(ui, |ui| {
                        for sk2 in &catalog.sketches_2d {
                            let lbl = if sk2.closed_profile_count > 0 {
                                format!(
                                    "2D #{} {} ({} geschl.)",
                                    sk2.feature_id, sk2.name, sk2.closed_profile_count
                                )
                            } else {
                                format!("2D #{} {} [!] offen/0 Prof.", sk2.feature_id, sk2.name)
                            };
                            let is_sel = active_sketch_id == Some(sk2.feature_id);
                            if ui.selectable_label(is_sel, lbl).clicked() {
                                let flip = profile_ref
                                    .as_ref()
                                    .is_some_and(SurfaceProfileRef::flip_orientation);
                                *profile_ref = Some(SurfaceProfileRef::SketchProfile {
                                    sketch_id: sk2.feature_id,
                                    profile_index: 0,
                                    flip_orientation: flip,
                                });
                                legacy_points.clear();
                                changed = true;
                            }
                        }
                        for sk3 in &catalog.sketches_3d {
                            let lbl = if sk3.closed_loop_count > 0 {
                                format!(
                                    "3D #{} {} ({} geschl.)",
                                    sk3.feature_id, sk3.name, sk3.closed_loop_count
                                )
                            } else {
                                format!("3D #{} {} [!] offen", sk3.feature_id, sk3.name)
                            };
                            let is_sel = active_sketch_id == Some(sk3.feature_id);
                            if ui.selectable_label(is_sel, lbl).clicked() {
                                let flip = profile_ref
                                    .as_ref()
                                    .is_some_and(SurfaceProfileRef::flip_orientation);
                                *profile_ref = Some(SurfaceProfileRef::SketchProfile {
                                    sketch_id: sk3.feature_id,
                                    profile_index: 0,
                                    flip_orientation: flip,
                                });
                                legacy_points.clear();
                                changed = true;
                            }
                        }
                    });
            });

            // 2. Direct 3D B-Rep Face Outer Loop, B-Rep Edge Chain, or Manual 3D f64 Points
            ui.horizontal_wrapped(|ui| {
                if let Some(&sf) = selected_faces.last() {
                    if ui
                        .small_button(format!(
                            "{} (F{sf})",
                            t("3D-Flaechenrand binden", "Bind 3D Face Loop")
                        ))
                        .clicked()
                    {
                        let flip = profile_ref
                            .as_ref()
                            .is_some_and(SurfaceProfileRef::flip_orientation);
                        let sig = mesh
                            .faces
                            .iter()
                            .find(|f| f.id == sf)
                            .map(FaceSignature::from);
                        *profile_ref = Some(SurfaceProfileRef::FaceOuterLoop {
                            face_id: sf,
                            face_signature: sig,
                            flip_orientation: flip,
                        });
                        legacy_points.clear();
                        changed = true;
                    }
                }
                if !selected_edges.is_empty()
                    && ui
                        .small_button(format!(
                            "{} ({})",
                            t("3D-Kantenkette binden", "Bind 3D Edge Chain"),
                            selected_edges.len()
                        ))
                        .clicked()
                {
                    let flip = profile_ref
                        .as_ref()
                        .is_some_and(SurfaceProfileRef::flip_orientation);
                    let sigs: Vec<EdgeSignature> = selected_edges
                        .iter()
                        .filter_map(|&eid| mesh.edges.iter().find(|e| e.id == eid))
                        .map(EdgeSignature::from)
                        .collect();
                    let edge_signatures = if sigs.len() == selected_edges.len() {
                        sigs
                    } else {
                        Vec::new()
                    };
                    *profile_ref = Some(SurfaceProfileRef::EdgeChain {
                        edge_ids: selected_edges.to_vec(),
                        edge_signatures,
                        flip_orientation: flip,
                    });
                    legacy_points.clear();
                    changed = true;
                }
                if !matches!(profile_ref, Some(SurfaceProfileRef::ManualPoints3D { .. }))
                    && ui
                        .small_button(t("Manuelle 3D-Punkte", "Manual 3D Points"))
                        .clicked()
                {
                    let pts = std::mem::take(legacy_points);
                    *profile_ref = Some(SurfaceProfileRef::ManualPoints3D {
                        points_3d: pts,
                        flip_orientation: false,
                    });
                    changed = true;
                }
            });

            // Live chain preview hint when viewport edges are selected
            if !selected_edges.is_empty() {
                if let Some(s) = solid {
                    match s.ordered_edge_chain_points_f64(selected_edges, true, 0.05) {
                        Ok(pts) => {
                            ui.colored_label(
                                tk.accent_success,
                                RichText::new(format!(
                                    "{}: {} ({} Pkt.)",
                                    t("Viewport-Kantenauswahl", "Viewport edge selection"),
                                    t("geschlossene Kette gueltig", "closed chain valid"),
                                    pts.len()
                                ))
                                .small(),
                            );
                        }
                        Err(e) => {
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new(format!(
                                    "{}: {}",
                                    t("Viewport-Kantenauswahl", "Viewport edge selection"),
                                    e
                                ))
                                .small(),
                            );
                        }
                    }
                }
            }

            // 3. Active binding details, orientation flip toggle, and f64 geometry readout
            match profile_ref {
                Some(SurfaceProfileRef::SketchProfile {
                    sketch_id,
                    profile_index,
                    flip_orientation,
                }) => {
                    if let Some(sk2) = catalog.sketches_2d.iter().find(|s| s.feature_id == *sketch_id)
                    {
                        if let Some(ref warn) = sk2.open_warning {
                            ui.colored_label(tk.accent_primary, RichText::new(warn).small());
                        } else {
                            if sk2.profile_summaries.len() > 1 {
                                ui.horizontal(|ui| {
                                    ui.label(RichText::new(t("Profil-Nr.:", "Profile #:")).small());
                                    for idx in 0..sk2.profile_summaries.len() {
                                        if ui
                                            .selectable_label(
                                                *profile_index == idx,
                                                format!("#{}", idx + 1),
                                            )
                                            .clicked()
                                        {
                                            *profile_index = idx;
                                            changed = true;
                                        }
                                    }
                                });
                            }
                            if let Some(sum) = sk2.profile_summaries.get(*profile_index) {
                                let mut oriented = sum.clone();
                                if *flip_orientation {
                                    std::mem::swap(&mut oriented.start_mm, &mut oriented.end_mm);
                                }
                                draw_loop_summary_readout(ui, &oriented);
                            } else {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(t(
                                        "[!] Profil-Index ausserhalb der gueltigen Skizzenprofile",
                                        "[!] Profile index out of range",
                                    ))
                                    .small(),
                                );
                            }
                        }
                    } else if let Some(sk3) =
                        catalog.sketches_3d.iter().find(|s| s.feature_id == *sketch_id)
                    {
                        if sk3.closed_loop_summaries.is_empty() {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(t(
                                    "[!] 3D-Skizze enthaelt keine geschlossene Schleife",
                                    "[!] 3D sketch contains no closed loop",
                                ))
                                .small(),
                            );
                        } else if let Some(sum) = sk3.closed_loop_summaries.get(*profile_index) {
                            let mut oriented = sum.clone();
                            if *flip_orientation {
                                std::mem::swap(&mut oriented.start_mm, &mut oriented.end_mm);
                            }
                            draw_loop_summary_readout(ui, &oriented);
                        }
                    } else {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(format!(
                                "[!] Referenzierte Skizze #{} nicht gefunden",
                                *sketch_id
                            ))
                            .small(),
                        );
                    }
                    changed |= ui
                        .checkbox(
                            flip_orientation,
                            t("Orientierung umkehren", "Reverse Orientation"),
                        )
                        .changed();
                }
                Some(SurfaceProfileRef::FaceOuterLoop {
                    face_id,
                    face_signature,
                    flip_orientation,
                }) => {
                    let sig_txt = if face_signature.is_some() {
                        t("TNP-Signatur gebunden", "TNP signature bound")
                    } else {
                        t("ohne Signatur", "no signature")
                    };
                    ui.colored_label(
                        tk.accent_info,
                        RichText::new(format!(
                            "{}: F{} ({sig_txt})",
                            t("3D-Flaechenrand", "3D Face Outer Loop"),
                            *face_id
                        ))
                        .small(),
                    );
                    if let Some(s) = solid {
                        match s.face_outer_boundary_points_f64(*face_id, 0.5) {
                            Ok(pts) => {
                                if let Some(sum) =
                                    summarize_3d_loop(&pts, true, *flip_orientation)
                                {
                                    draw_loop_summary_readout(ui, &sum);
                                }
                            }
                            Err(e) => {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!("[!] Randkontur ungueltig: {e}")).small(),
                                );
                            }
                        }
                    }
                    changed |= ui
                        .checkbox(
                            flip_orientation,
                            t("Orientierung umkehren", "Reverse Orientation"),
                        )
                        .changed();
                }
                Some(SurfaceProfileRef::EdgeChain {
                    edge_ids,
                    edge_signatures,
                    flip_orientation,
                }) => {
                    ui.colored_label(
                        tk.accent_info,
                        RichText::new(format!(
                            "{}: {:?} ({}/{} TNP-Sign.)",
                            t("3D-Kantenkette", "3D Edge Chain"),
                            edge_ids,
                            edge_signatures.len(),
                            edge_ids.len()
                        ))
                        .small(),
                    );
                    if let Some(s) = solid {
                        match s.ordered_edge_chain_points_f64(edge_ids, true, 0.05) {
                            Ok(pts) => {
                                ui.colored_label(
                                    tk.accent_success,
                                    RichText::new(t(
                                        "Kantenkette geschlossen & eindeutig verkettet",
                                        "Edge chain closed & uniquely chained",
                                    ))
                                    .small(),
                                );
                                if let Some(sum) =
                                    summarize_3d_loop(&pts, true, *flip_orientation)
                                {
                                    draw_loop_summary_readout(ui, &sum);
                                }
                            }
                            Err(e) => {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!("[!] Kette ungueltig/offen: {e}"))
                                        .small(),
                                );
                            }
                        }
                    }
                    changed |= ui
                        .checkbox(
                            flip_orientation,
                            t("Orientierung umkehren", "Reverse Orientation"),
                        )
                        .changed();
                }
                Some(SurfaceProfileRef::ManualPoints3D {
                    points_3d,
                    flip_orientation,
                }) => {
                    changed |= draw_manual_points_3d_editor(ui, points_3d, true);
                    if let Some(sum) = summarize_3d_loop(points_3d, true, *flip_orientation) {
                        draw_loop_summary_readout(ui, &sum);
                    }
                    changed |= ui
                        .checkbox(
                            flip_orientation,
                            t("Orientierung umkehren", "Reverse Orientation"),
                        )
                        .changed();
                }
                None => {
                    if !legacy_points.is_empty() {
                        ui.label(
                            RichText::new(t(
                                "Legacy 3D-Punkte (manuell editierbar):",
                                "Legacy 3D points (editable):",
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                        changed |= draw_manual_points_3d_editor(ui, legacy_points, true);
                        if let Some(sum) = summarize_3d_loop(legacy_points, true, false) {
                            draw_loop_summary_readout(ui, &sum);
                        }
                    } else {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(t(
                                "[!] Pflichteingabe fehlt: Bitte 2D-/3D-Skizze, 3D-Flaechenrand oder geschlossene 3D-Kantenkette waehlen.",
                                "[!] Required input missing: select a 2D/3D sketch, 3D face outer loop, or closed 3D edge chain.",
                            ))
                            .small(),
                        );
                    }
                }
            }
        });

    changed
}

#[allow(clippy::too_many_arguments)]
fn draw_surface_guide_selector(
    ui: &mut egui::Ui,
    id_salt: &str,
    slot_label_de: &'static str,
    slot_label_en: &'static str,
    guide_ref: &mut Option<SurfaceGuideRef>,
    legacy_points: &mut Vec<[f64; 3]>,
    catalog: &SurfacePickerCatalog,
    solid: Option<&BrepSolid>,
    mesh: &RenderMesh,
    selected_edges: &[u32],
) -> bool {
    let mut changed = false;
    let tk = active_theme_tokens();
    let is_missing = guide_ref.is_none() && legacy_points.is_empty();
    let border_col = if is_missing {
        tk.accent_primary
    } else {
        tk.border
    };

    egui::Frame::new()
        .fill(tk.surface_bg)
        .stroke(Stroke::new(1.0_f32, border_col))
        .corner_radius(3.0)
        .inner_margin(5.0)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(t(slot_label_de, slot_label_en))
                        .strong()
                        .small()
                        .color(tk.text_primary),
                );
                if (!is_missing) && ui.small_button(t("Loesen", "Clear")).clicked() {
                    *guide_ref = None;
                    legacy_points.clear();
                    changed = true;
                }
            });

            let active_sketch_id = match guide_ref.as_ref() {
                Some(SurfaceGuideRef::SketchCurve { sketch_id, .. }) => Some(*sketch_id),
                _ => None,
            };
            let combo_label = if let Some(sid) = active_sketch_id {
                if let Some(sk3) = catalog.sketches_3d.iter().find(|s| s.feature_id == sid) {
                    format!(
                        "3D #{sid} {} ({})",
                        sk3.name,
                        active_unit_system().format_length(sk3.total_length_mm)
                    )
                } else if let Some(sk2) = catalog.sketches_2d.iter().find(|s| s.feature_id == sid) {
                    format!("2D #{sid} {}", sk2.name)
                } else {
                    format!("Skizze #{sid}")
                }
            } else {
                t("3D-/2D-Leitkurve waehlen...", "Select 3D/2D Guide Sketch...").to_string()
            };
            ui.horizontal(|ui| {
                ui.label(RichText::new(t("Skizze:", "Sketch:")).small());
                egui::ComboBox::from_id_salt((id_salt, "guide_sketch_cb"))
                    .selected_text(combo_label)
                    .width(175.0)
                    .show_ui(ui, |ui| {
                        for sk3 in &catalog.sketches_3d {
                            let lbl = format!(
                                "3D #{} {} ({} Kurve(n), {})",
                                sk3.feature_id,
                                sk3.name,
                                sk3.curve_summaries.len(),
                                active_unit_system().format_length(sk3.total_length_mm)
                            );
                            let is_sel = active_sketch_id == Some(sk3.feature_id);
                            if ui.selectable_label(is_sel, lbl).clicked() {
                                let flip = guide_ref
                                    .as_ref()
                                    .is_some_and(SurfaceGuideRef::flip_orientation);
                                *guide_ref = Some(SurfaceGuideRef::SketchCurve {
                                    sketch_id: sk3.feature_id,
                                    entity_index: 0,
                                    flip_orientation: flip,
                                });
                                legacy_points.clear();
                                changed = true;
                            }
                        }
                        for sk2 in &catalog.sketches_2d {
                            let lbl = format!(
                                "2D #{} {} ({} Kurve(n))",
                                sk2.feature_id,
                                sk2.name,
                                sk2.guide_curve_summaries.len()
                            );
                            let is_sel = active_sketch_id == Some(sk2.feature_id);
                            if ui.selectable_label(is_sel, lbl).clicked() {
                                let flip = guide_ref
                                    .as_ref()
                                    .is_some_and(SurfaceGuideRef::flip_orientation);
                                *guide_ref = Some(SurfaceGuideRef::SketchCurve {
                                    sketch_id: sk2.feature_id,
                                    entity_index: 0,
                                    flip_orientation: flip,
                                });
                                legacy_points.clear();
                                changed = true;
                            }
                        }
                    });
            });

            ui.horizontal_wrapped(|ui| {
                if !selected_edges.is_empty()
                    && ui
                        .small_button(format!(
                            "{} ({})",
                            t("3D-Kantenkette binden", "Bind 3D Edge Chain"),
                            selected_edges.len()
                        ))
                        .clicked()
                {
                    let flip = guide_ref
                        .as_ref()
                        .is_some_and(SurfaceGuideRef::flip_orientation);
                    let sigs: Vec<EdgeSignature> = selected_edges
                        .iter()
                        .filter_map(|&eid| mesh.edges.iter().find(|e| e.id == eid))
                        .map(EdgeSignature::from)
                        .collect();
                    let edge_signatures = if sigs.len() == selected_edges.len() {
                        sigs
                    } else {
                        Vec::new()
                    };
                    *guide_ref = Some(SurfaceGuideRef::EdgeChain {
                        edge_ids: selected_edges.to_vec(),
                        edge_signatures,
                        flip_orientation: flip,
                    });
                    legacy_points.clear();
                    changed = true;
                }
                if !matches!(guide_ref, Some(SurfaceGuideRef::ManualPoints3D { .. }))
                    && ui
                        .small_button(t("Manuelle 3D-Punkte", "Manual 3D Points"))
                        .clicked()
                {
                    let pts = std::mem::take(legacy_points);
                    *guide_ref = Some(SurfaceGuideRef::ManualPoints3D {
                        points_3d: pts,
                        flip_orientation: false,
                    });
                    changed = true;
                }
            });

            match guide_ref {
                Some(SurfaceGuideRef::SketchCurve {
                    sketch_id,
                    entity_index,
                    flip_orientation,
                }) => {
                    if let Some(sk3) = catalog.sketches_3d.iter().find(|s| s.feature_id == *sketch_id)
                    {
                        if sk3.curve_summaries.len() > 1 {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(t("Kurve:", "Curve:")).small());
                                for idx in 0..sk3.curve_summaries.len() {
                                    if ui
                                        .selectable_label(
                                            *entity_index == idx,
                                            format!("#{}", idx + 1),
                                        )
                                        .clicked()
                                    {
                                        *entity_index = idx;
                                        changed = true;
                                    }
                                }
                            });
                        }
                        if let Some(sum) = sk3.curve_summaries.get(*entity_index) {
                            let mut oriented = sum.clone();
                            if *flip_orientation {
                                std::mem::swap(&mut oriented.start_mm, &mut oriented.end_mm);
                            }
                            draw_curve_summary_readout(ui, &oriented);
                        } else {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(t(
                                    "[!] 3D-Skizze enthaelt keine gueltige Leitkurve",
                                    "[!] 3D sketch contains no valid guide curve",
                                ))
                                .small(),
                            );
                        }
                    } else if let Some(sk2) =
                        catalog.sketches_2d.iter().find(|s| s.feature_id == *sketch_id)
                    {
                        if sk2.guide_curve_summaries.len() > 1 {
                            ui.horizontal(|ui| {
                                ui.label(RichText::new(t("Kurve:", "Curve:")).small());
                                for idx in 0..sk2.guide_curve_summaries.len() {
                                    if ui
                                        .selectable_label(
                                            *entity_index == idx,
                                            format!("#{}", idx + 1),
                                        )
                                        .clicked()
                                    {
                                        *entity_index = idx;
                                        changed = true;
                                    }
                                }
                            });
                        }
                        if let Some(sum) = sk2.guide_curve_summaries.get(*entity_index) {
                            let mut oriented = sum.clone();
                            if *flip_orientation {
                                std::mem::swap(&mut oriented.start_mm, &mut oriented.end_mm);
                            }
                            draw_curve_summary_readout(ui, &oriented);
                        } else {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(t(
                                    "[!] 2D-Skizze enthaelt keine Leitkurve",
                                    "[!] 2D sketch contains no guide curve",
                                ))
                                .small(),
                            );
                        }
                    } else {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(format!(
                                "[!] Referenzierte Leitkurven-Skizze #{} nicht gefunden",
                                *sketch_id
                            ))
                            .small(),
                        );
                    }
                    changed |= ui
                        .checkbox(
                            flip_orientation,
                            t("Orientierung umkehren", "Reverse Orientation"),
                        )
                        .changed();
                }
                Some(SurfaceGuideRef::EdgeChain {
                    edge_ids,
                    edge_signatures,
                    flip_orientation,
                }) => {
                    ui.colored_label(
                        tk.accent_info,
                        RichText::new(format!(
                            "{}: {:?} ({}/{} TNP-Sign.)",
                            t("Leit-Kantenkette", "Guide Edge Chain"),
                            edge_ids,
                            edge_signatures.len(),
                            edge_ids.len()
                        ))
                        .small(),
                    );
                    if let Some(s) = solid {
                        match s.ordered_edge_chain_points_f64(edge_ids, false, 0.05) {
                            Ok(pts) => {
                                let closed = pts.len() >= 3
                                    && match (pts.first(), pts.last()) {
                                        (Some(&a), Some(&b)) => dist3_f64_pair(a, b) <= 0.05,
                                        _ => false,
                                    };
                                ui.colored_label(
                                    tk.accent_success,
                                    RichText::new(t(
                                        "Leit-Kantenkette eindeutig verkettet",
                                        "Guide edge chain uniquely chained",
                                    ))
                                    .small(),
                                );
                                if let Some(sum) =
                                    summarize_3d_curve(&pts, closed, *flip_orientation)
                                {
                                    draw_curve_summary_readout(ui, &sum);
                                }
                            }
                            Err(e) => {
                                ui.colored_label(
                                    tk.accent_primary,
                                    RichText::new(format!("[!] Leitkette ungueltig: {e}")).small(),
                                );
                            }
                        }
                    }
                    changed |= ui
                        .checkbox(
                            flip_orientation,
                            t("Orientierung umkehren", "Reverse Orientation"),
                        )
                        .changed();
                }
                Some(SurfaceGuideRef::ManualPoints3D {
                    points_3d,
                    flip_orientation,
                }) => {
                    changed |= draw_manual_points_3d_editor(ui, points_3d, false);
                    if let Some(sum) = summarize_3d_curve(points_3d, false, *flip_orientation) {
                        draw_curve_summary_readout(ui, &sum);
                    }
                    changed |= ui
                        .checkbox(
                            flip_orientation,
                            t("Orientierung umkehren", "Reverse Orientation"),
                        )
                        .changed();
                }
                None => {
                    if !legacy_points.is_empty() {
                        ui.label(
                            RichText::new(t(
                                "Legacy 3D-Leitpunkte (manuell editierbar):",
                                "Legacy 3D guide points (editable):",
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                        changed |= draw_manual_points_3d_editor(ui, legacy_points, false);
                        if let Some(sum) = summarize_3d_curve(legacy_points, false, false) {
                            draw_curve_summary_readout(ui, &sum);
                        }
                    } else {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(t(
                                "[!] Pflichteingabe fehlt: Bitte 3D-Skizze, 2D-Skizze oder 3D-Kantenkette als Leitkurve waehlen.",
                                "[!] Required input missing: select a 3D sketch, 2D sketch, or 3D edge chain as guide curve.",
                            ))
                            .small(),
                        );
                    }
                }
            }
        });

    changed
}

fn draw_manual_points_3d_editor(
    ui: &mut egui::Ui,
    points: &mut Vec<[f64; 3]>,
    require_loop: bool,
) -> bool {
    let mut changed = false;
    let tk = active_theme_tokens();
    let min_pts = if require_loop { 3 } else { 2 };
    if points.len() < min_pts {
        ui.colored_label(
            tk.accent_primary,
            RichText::new(format!(
                "[!] Mindestens {min_pts} 3D-Punkte erforderlich (aktuell: {})",
                points.len()
            ))
            .small(),
        );
    }
    let mut rm_idx: Option<usize> = None;
    for (idx, pt) in points.iter_mut().enumerate() {
        ui.horizontal(|ui| {
            ui.label(format!("P{}:", idx + 1));
            changed |=
                drag_length_mm_prefixed(ui, &mut pt[0], "X ", 1.0, -10_000.0..=10_000.0).changed();
            changed |=
                drag_length_mm_prefixed(ui, &mut pt[1], "Y ", 1.0, -10_000.0..=10_000.0).changed();
            changed |=
                drag_length_mm_prefixed(ui, &mut pt[2], "Z ", 1.0, -10_000.0..=10_000.0).changed();
            if ui.small_button("-").clicked() {
                rm_idx = Some(idx);
            }
        });
    }
    if let Some(rm) = rm_idx {
        points.remove(rm);
        changed = true;
    }
    if ui.small_button(t("+ 3D-Punkt", "+ 3D Point")).clicked() {
        let last = points.last().copied().unwrap_or([0.0, 0.0, 0.0]);
        points.push([last[0] + 10.0, last[1], last[2]]);
        changed = true;
    }
    changed
}

fn rebind_surface_profile_ref<F, E>(profile_ref: &mut SurfaceProfileRef, map_face: &F, map_edge: &E)
where
    F: Fn(u32) -> (u32, Option<FaceSignature>),
    E: Fn(u32) -> (u32, Option<EdgeSignature>),
{
    match profile_ref {
        SurfaceProfileRef::FaceOuterLoop {
            face_id,
            face_signature,
            ..
        } => {
            if *face_id > 0 {
                let (pfid, psig) = map_face(*face_id);
                *face_id = pfid;
                *face_signature = psig;
            } else {
                *face_signature = None;
            }
        }
        SurfaceProfileRef::EdgeChain {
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
                    if let Some(sig) = psig {
                        new_sigs.push(sig);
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
        SurfaceProfileRef::SketchProfile { .. } | SurfaceProfileRef::ManualPoints3D { .. } => {}
    }
}

fn rebind_surface_guide_ref<E>(guide_ref: &mut SurfaceGuideRef, map_edge: &E)
where
    E: Fn(u32) -> (u32, Option<EdgeSignature>),
{
    if let SurfaceGuideRef::EdgeChain {
        edge_ids,
        edge_signatures,
        ..
    } = guide_ref
    {
        let mut new_ids = Vec::with_capacity(edge_ids.len());
        let mut new_sigs = Vec::with_capacity(edge_ids.len());
        for &eid in edge_ids.iter() {
            let (peid, psig) = map_edge(eid);
            if peid > 0 && !new_ids.contains(&peid) {
                new_ids.push(peid);
                if let Some(sig) = psig {
                    new_sigs.push(sig);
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

    let dist3_f64 = |a: [f64; 3], b: [f64; 3]| -> f64 {
        let dx = a[0] - b[0];
        let dy = a[1] - b[1];
        let dz = a[2] - b[2];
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
                    let score = dist3_f64(pf.centroid_world_f64(), cf.centroid_world_f64())
                        + 0.5 * (pf.radius_mm - cf.radius_mm).abs();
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
                    let score = dist3_f64(pe.midpoint_world_f64(), ce.midpoint_world_f64())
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

    let dist3_f64 = |a: [f64; 3], b: [f64; 3]| -> f64 {
        let dx = a[0] - b[0];
        let dy = a[1] - b[1];
        let dz = a[2] - b[2];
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
                    let score = dist3_f64(pf.centroid_world_f64(), cf.centroid_world_f64())
                        + 0.5 * (pf.radius_mm - cf.radius_mm).abs();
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
                    let score = dist3_f64(pe.midpoint_world_f64(), ce.midpoint_world_f64())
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
            FeatureKind::EditRecognizedHole {
                wall_face_ids,
                bottom_face_ids,
                wall_face_signatures,
                bottom_face_signatures,
                ..
            } => {
                let mut new_walls = Vec::with_capacity(wall_face_ids.len());
                let mut new_wall_sigs = Vec::with_capacity(wall_face_ids.len());
                for &wfid in wall_face_ids.iter() {
                    let (pfid, psig) = map_face(wfid);
                    if pfid > 0 && !new_walls.contains(&pfid) {
                        new_walls.push(pfid);
                        if let Some(s) = psig {
                            new_wall_sigs.push(s);
                        }
                    }
                }
                *wall_face_ids = new_walls;
                *wall_face_signatures = if new_wall_sigs.len() == wall_face_ids.len() {
                    new_wall_sigs
                } else {
                    Vec::new()
                };

                let mut new_bottoms = Vec::with_capacity(bottom_face_ids.len());
                let mut new_bottom_sigs = Vec::with_capacity(bottom_face_ids.len());
                for &bfid in bottom_face_ids.iter() {
                    let (pfid, psig) = map_face(bfid);
                    if pfid > 0 && !new_bottoms.contains(&pfid) {
                        new_bottoms.push(pfid);
                        if let Some(s) = psig {
                            new_bottom_sigs.push(s);
                        }
                    }
                }
                *bottom_face_ids = new_bottoms;
                *bottom_face_signatures = if new_bottom_sigs.len() == bottom_face_ids.len() {
                    new_bottom_sigs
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
                boundary_ref,
                support_face_id,
                support_face_signature,
                ..
            } => {
                if let Some(fid_ref) = support_face_id.as_mut() {
                    if *fid_ref > 0 {
                        let (pfid, psig) = map_face(*fid_ref);
                        *fid_ref = pfid;
                        *support_face_signature = psig;
                    } else {
                        *support_face_signature = None;
                    }
                } else {
                    *support_face_signature = None;
                }
                if let Some(pref) = boundary_ref.as_mut() {
                    rebind_surface_profile_ref(pref, &map_face, &map_edge);
                }
            }
            FeatureKind::FillPatch { boundary_ref, .. } => {
                if let Some(pref) = boundary_ref.as_mut() {
                    rebind_surface_profile_ref(pref, &map_face, &map_edge);
                }
            }
            FeatureKind::RuledSurface {
                profile_a_ref,
                profile_b_ref,
                ..
            } => {
                if let Some(pa) = profile_a_ref.as_mut() {
                    rebind_surface_profile_ref(pa, &map_face, &map_edge);
                }
                if let Some(pb) = profile_b_ref.as_mut() {
                    rebind_surface_profile_ref(pb, &map_face, &map_edge);
                }
            }
            FeatureKind::GuideLoft {
                start_profile_ref,
                end_profile_ref,
                guide_ref,
                ..
            } => {
                if let Some(pa) = start_profile_ref.as_mut() {
                    rebind_surface_profile_ref(pa, &map_face, &map_edge);
                }
                if let Some(pb) = end_profile_ref.as_mut() {
                    rebind_surface_profile_ref(pb, &map_face, &map_edge);
                }
                if let Some(gref) = guide_ref.as_mut() {
                    rebind_surface_guide_ref(gref, &map_edge);
                }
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
        match &cmd.kind {
            FeatureKind::SurfaceExtend {
                face_id,
                face_signature,
                ..
            } => {
                assert_eq!(
                    *face_id, 0,
                    "SurfaceExtend must start with face_id=0 (no silent face 1 fallback)"
                );
                assert!(face_signature.is_none());
            }
            other => panic!("expected SurfaceExtend, got {other:?}"),
        }
        assert!(
            cmd.validate_before_commit().is_err(),
            "unselected SurfaceExtend must fail closed"
        );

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
        assert!(cmd.validate_before_commit().is_ok());
    }

    #[test]
    fn rebind_feature_topo_refs_pre_fid_preserves_boundary_patch_support_signature() {
        let mut doc = PartDocument::sample_hainbuch_flange();
        let out_before = doc.rebuild(0.25);
        let support_face = out_before.mesh.faces[0].id;
        let boundary_face = out_before
            .mesh
            .faces
            .iter()
            .find(|f| f.id != support_face)
            .map(|f| f.id)
            .unwrap_or(support_face);

        let bp_fid = doc.push_feature(
            "TestBoundaryPatch",
            FeatureKind::BoundaryPatchG2 {
                boundary_3d: Vec::new(),
                boundary_ref: Some(SurfaceProfileRef::FaceOuterLoop {
                    face_id: boundary_face,
                    face_signature: None,
                    flip_orientation: false,
                }),
                interior_guides_3d: Vec::new(),
                thickness_mm: 2.0,
                support_face_id: Some(support_face),
                support_face_signature: None,
                continuity_mode: Some(BoundaryPatchMode::SupportedG1Tangent),
            },
        );
        doc.push_feature(
            "DownstreamRefPlane",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 45.0),
                definition: None,
                visible: true,
            },
        );

        assert!(rebind_feature_topo_refs_pre_fid(
            &mut doc,
            bp_fid,
            &out_before.mesh
        ));
        match &doc.feature(bp_fid).expect("BoundaryPatchG2 feature").kind {
            FeatureKind::BoundaryPatchG2 {
                boundary_ref,
                support_face_id,
                support_face_signature,
                ..
            } => {
                assert_eq!(*support_face_id, Some(support_face));
                assert!(
                    support_face_signature.is_some(),
                    "rebind_feature_topo_refs_pre_fid MUST preserve & populate support_face_signature"
                );
                match boundary_ref {
                    Some(SurfaceProfileRef::FaceOuterLoop {
                        face_id,
                        face_signature,
                        ..
                    }) => {
                        assert_eq!(*face_id, boundary_face);
                        assert!(
                            face_signature.is_some(),
                            "FaceOuterLoop face_signature must be populated on pre-fid rebind"
                        );
                    }
                    other => panic!("expected FaceOuterLoop boundary_ref, got {other:?}"),
                }
            }
            other => panic!("expected BoundaryPatchG2, got {other:?}"),
        }
        assert!(
            doc.tnp_face_refs.contains_key(&bp_fid),
            "TNP face refs must be bound for BoundaryPatchG2 support & boundary faces"
        );
    }

    #[test]
    fn property_manager_egui_manual_surfacing_ui_honest_continuity_and_visual_zebra() {
        use hainbuch_sketch::Sketch2D;

        let mut doc = PartDocument::empty("PmSurfacingEguiTest");
        let mut sk_a = Sketch2D::new();
        let a0 = sk_a.add_point(8.0, -5.0, true);
        let a1 = sk_a.add_point(48.0, -9.0, true);
        let a2 = sk_a.add_point(42.0, 21.0, true);
        let a3 = sk_a.add_point(11.0, 17.0, true);
        sk_a.add_line(a0, a1, false);
        sk_a.add_line(a1, a2, false);
        sk_a.add_line(a2, a3, false);
        sk_a.add_line(a3, a0, false);
        let sk_a_id = doc.push_feature(
            "AsymA",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_a,
            },
        );
        let mut sk_open = Sketch2D::new();
        let op0 = sk_open.add_point(0.0, 0.0, true);
        let op1 = sk_open.add_point(25.0, 10.0, true);
        sk_open.add_line(op0, op1, false);
        doc.push_feature(
            "OffeneSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 10.0),
                plane_feature_id: None,
                sketch: sk_open,
            },
        );
        let mut sk_base = Sketch2D::new();
        sk_base.add_rectangle(0.0, 0.0, 50.0, 50.0, false);
        let base_sk_id = doc.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_base,
            },
        );
        doc.push_feature(
            "BaseBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: base_sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );

        let mut ctrl = DocumentController::new(doc);
        let mut section = SectionViewManager::default();
        let mut selection = SelectionEngine::default();
        let ctx = egui::Context::default();

        // Verify SurfacePickerCatalog distinguishes valid closed sketches vs open warnings
        let catalog =
            SurfacePickerCatalog::build(&ctrl.doc, &ctrl.resolved_planes, &ctrl.mesh, None);
        assert_eq!(catalog.sketches_2d.len(), 3);
        let asym_opt = catalog
            .sketches_2d
            .iter()
            .find(|s| s.feature_id == sk_a_id)
            .expect("AsymA in catalog");
        assert_eq!(asym_opt.closed_profile_count, 1);
        assert!(asym_opt.open_warning.is_none());
        let open_opt = catalog
            .sketches_2d
            .iter()
            .find(|s| s.name == "OffeneSkizze")
            .expect("OffeneSkizze in catalog");
        assert_eq!(open_opt.closed_profile_count, 0);
        assert!(open_opt.open_warning.is_some());

        // Multi-frame headless egui rendering across all 5 surfacing commands
        for cmd_ty in [
            PendingFeatureType::FillPatch,
            PendingFeatureType::RuledSurface,
            PendingFeatureType::SurfaceExtend,
            PendingFeatureType::BoundaryPatchG2,
            PendingFeatureType::GuideLoft,
        ] {
            let mut pending = Some(PendingFeatureCmd::start_with_mesh(
                cmd_ty,
                None,
                &[],
                &[],
                Some(&ctrl.mesh),
            ));
            for _frame in 0..2 {
                let _ = ctx.run(egui::RawInput::default(), |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        let act = draw_property_manager_contents(
                            ui,
                            &mut ctrl,
                            &mut pending,
                            None,
                            &selection,
                            &mut section,
                        );
                        assert!(matches!(act, PropertyAction::None));
                    });
                });
            }
        }

        // Render BoundaryPatchG2 with a bound FreeC0Plate preview & fresh continuity report,
        // and verify visual-only Zebra flag does NOT mutate request_generation!
        let mut bp_cmd = PendingFeatureCmd::start_with_mesh(
            PendingFeatureType::BoundaryPatchG2,
            None,
            &[],
            &[],
            Some(&ctrl.mesh),
        );
        if let FeatureKind::BoundaryPatchG2 {
            ref mut boundary_ref,
            ref mut continuity_mode,
            ..
        } = bp_cmd.kind
        {
            *boundary_ref = Some(SurfaceProfileRef::SketchProfile {
                sketch_id: sk_a_id,
                profile_index: 0,
                flip_orientation: false,
            });
            *continuity_mode = Some(BoundaryPatchMode::FreeC0Plate);
        }
        bp_cmd.mark_dirty();
        bp_cmd.update_preview_if_needed(
            &ctrl.doc,
            &ctrl.resolved_planes,
            ctrl.solid.as_ref(),
            Some(&ctrl.mesh),
        );
        assert!(bp_cmd
            .current_preview_surface_continuity_if_fresh()
            .is_some());
        let gen_before_zebra = bp_cmd.request_generation();
        bp_cmd.show_surface_zebra_diagnostic = true;
        assert_eq!(
            bp_cmd.request_generation(),
            gen_before_zebra,
            "visual-only Zebra diagnostic toggle must never mutate geometry or request generation"
        );
        let mut pending_bp = Some(bp_cmd);
        selection.selected_faces = vec![ctrl.mesh.faces[0].id];
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending_bp,
                    None,
                    &selection,
                    &mut section,
                );
            });
        });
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

    #[test]
    fn rebind_feature_topo_refs_pre_fid_preserves_edit_recognized_hole_signatures_and_tnp() {
        let blk = BrepSolid::make_box([40.0, 21.0, 40.0], [-20.0, 0.0, -20.0]).expect("blk");
        let c1 =
            BrepSolid::make_cylinder(5.0, 11.0, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).expect("c1");
        let c2 =
            BrepSolid::make_cylinder(5.0, 11.0, [0.0, 11.0, 0.0], [0.0, 1.0, 0.0]).expect("c2");
        let solid = blk.cut(&c1).expect("c1").cut(&c2).expect("c2");
        let step_path = std::env::temp_dir().join(format!(
            "hainbuch_pm_rebind_hole_{}.step",
            std::process::id()
        ));
        solid.export_step_ap242(&step_path).expect("export step");

        let mut doc = PartDocument::empty("RebindHoleTest");
        doc.push_feature(
            "StepIn",
            FeatureKind::ImportedStep {
                path: step_path.clone(),
            },
        );
        let pre_out = doc.rebuild(0.2);
        let pre_solid = pre_out.solid.as_ref().expect("pre solid");
        let rep = hainbuch_core::recognize_brep_features(pre_solid, &pre_out.mesh, &[]);
        let h1 = rep
            .holes
            .iter()
            .find(|h| h.entry_point_f64[1].abs() < 0.1)
            .expect("hole 1");
        let fid = doc.add_edit_recognized_hole(
            "Hole1Depth9",
            h1,
            RecognizedHoleEditKind::DepthOnly,
            None,
            Some(9.0),
            Some(&pre_out.mesh),
        );
        // Clear signatures + TNP keys to verify rebind_feature_topo_refs_pre_fid restores BOTH
        if let Some(node) = doc.feature_mut(fid) {
            if let FeatureKind::EditRecognizedHole {
                wall_face_signatures,
                bottom_face_signatures,
                ..
            } = &mut node.kind
            {
                wall_face_signatures.clear();
                bottom_face_signatures.clear();
            }
        }
        doc.tnp_face_refs.remove(&fid);

        assert!(rebind_feature_topo_refs_pre_fid(
            &mut doc,
            fid,
            &pre_out.mesh
        ));
        let node = doc.feature(fid).expect("edit hole node");
        match &node.kind {
            FeatureKind::EditRecognizedHole {
                wall_face_ids,
                bottom_face_ids,
                wall_face_signatures,
                bottom_face_signatures,
                ..
            } => {
                assert_eq!(wall_face_signatures.len(), wall_face_ids.len());
                assert_eq!(bottom_face_signatures.len(), bottom_face_ids.len());
                assert_eq!(
                    doc.tnp_face_refs.get(&fid).map(Vec::len),
                    Some(wall_face_ids.len() + bottom_face_ids.len())
                );
            }
            other => panic!("expected EditRecognizedHole, got {other:?}"),
        }
        let post_out = doc.rebuild(0.2);
        assert!(!post_out.has_errors(), "{:?}", post_out.diagnostics);
        let _ = std::fs::remove_file(&step_path);
    }

    #[test]
    fn c19c7_bug1_feature_parameter_click_type_60_enter_and_invalid_shows_error() {
        use egui::{Pos2, Rect, Vec2};

        fn collect_texts_and_rects(out: &egui::FullOutput) -> Vec<(String, Rect)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = Rect::from_min_size(ts.pos, ts.galley.size());
                        acc.push((ts.galley.text().to_string(), rect));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        fn base_input(time_s: f64) -> egui::RawInput {
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(420.0, 900.0))),
                time: Some(time_s),
                ..Default::default()
            }
        }

        let mut doc = PartDocument::sample_hainbuch_flange();
        let boss_fid = doc
            .features
            .iter_mut()
            .find_map(|f| match &mut f.kind {
                FeatureKind::ExtrudeBoss { depth_mm, .. } => {
                    *depth_mm = 55.0;
                    Some(f.id)
                }
                _ => None,
            })
            .expect("ExtrudeBoss feature");
        let orig_name = doc.feature(boss_fid).expect("boss").name.clone();

        let mut ctrl = DocumentController::new(doc);
        let mut pending: Option<PendingFeatureCmd> = None;
        let selection = SelectionEngine::default();
        let mut section = SectionViewManager::default();
        let ctx = egui::Context::default();

        // Layout frames
        let mut out = Default::default();
        for f in 0..2 {
            out = ctx.run(base_input(f as f64 * 0.05), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        Some(boss_fid),
                        &selection,
                        &mut section,
                    );
                });
            });
        }
        let texts = collect_texts_and_rects(&out);
        let depth_rect = texts
            .iter()
            .find(|(t, _)| t.contains("55.00"))
            .unwrap_or_else(|| panic!("Expected '55.00' depth widget in {texts:?}"))
            .1;

        // Click depth field to begin typing
        let mut click_raw = base_input(0.20);
        let cpos = depth_rect.center();
        click_raw.events.push(egui::Event::PointerMoved(cpos));
        click_raw.events.push(egui::Event::PointerButton {
            pos: cpos,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        click_raw.events.push(egui::Event::PointerButton {
            pos: cpos,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = ctx.run(click_raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });

        // Type '6' then '0' across separate frames — must NOT trigger premature tx-dirty shift or jump to Name!
        for (i, ch) in ["6", "0"].iter().enumerate() {
            let mut type_raw = base_input(0.30 + i as f64 * 0.05);
            type_raw.events.push(egui::Event::Text((*ch).to_string()));
            let _ = ctx.run(type_raw, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        Some(boss_fid),
                        &selection,
                        &mut section,
                    );
                });
            });
            assert_eq!(
                ctrl.doc.feature(boss_fid).expect("boss").name,
                orig_name,
                "Typing '{ch}' in Tiefe must NEVER jump focus into Name field!"
            );
            assert!(
                !ctrl.has_modified_transaction(),
                "Typing '{ch}' before Enter must NOT prematurely mark transaction dirty and shift widgets!"
            );
        }

        // Press Enter -> commits 60.0 mm immediately!
        let mut enter_raw = base_input(0.45);
        enter_raw.events.push(egui::Event::Key {
            key: egui::Key::Enter,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = ctx.run(enter_raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });
        let committed_depth = match ctrl.doc.feature(boss_fid).expect("boss").kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => depth_mm,
            _ => panic!("expected ExtrudeBoss"),
        };
        assert!(
            (committed_depth - 60.0).abs() < 1e-6,
            "Pressing Enter after typing '60' must commit 60.0 mm, got {committed_depth}"
        );

        // Now click depth field again, type invalid "abc", press Enter -> keeps 60.0 AND displays visible red error!
        let out_after = ctx.run(base_input(0.55), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });
        let texts_after = collect_texts_and_rects(&out_after);
        let depth_rect2 = texts_after
            .iter()
            .find(|(t, _)| t.contains("60.00"))
            .unwrap_or_else(|| panic!("Expected '60.00' depth widget in {texts_after:?}"))
            .1;
        let mut click2 = base_input(0.60);
        let cpos2 = depth_rect2.center();
        click2.events.push(egui::Event::PointerMoved(cpos2));
        click2.events.push(egui::Event::PointerButton {
            pos: cpos2,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        click2.events.push(egui::Event::PointerButton {
            pos: cpos2,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = ctx.run(click2, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });
        let mut bad_raw = base_input(0.65);
        bad_raw.events.push(egui::Event::Text("abc".to_string()));
        bad_raw.events.push(egui::Event::Key {
            key: egui::Key::Enter,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let out_bad = ctx.run(bad_raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });
        let bad_texts = collect_texts_and_rects(&out_bad);
        assert!(
            bad_texts.iter().any(|(t, _)| {
                let l = t.to_lowercase();
                l.contains("ungültig")
                    || l.contains("ungueltig")
                    || l.contains("fehler")
                    || l.contains("konnte nicht gelesen")
            }),
            "Typing invalid 'abc' + Enter must display a clear validation error instead of silently discarding! Rendered: {bad_texts:?}"
        );
        let depth_after_abc = match ctrl.doc.feature(boss_fid).expect("boss").kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => depth_mm,
            _ => panic!("expected ExtrudeBoss"),
        };
        assert!(
            (depth_after_abc - 60.0).abs() < 1e-6,
            "Invalid 'abc' must preserve prior committed depth 60.0 mm, got {depth_after_abc}"
        );

        // Press Escape to cancel invalid 'abc' cleanly back to '60.00', then test negative "-5"!
        let mut esc_raw = base_input(0.70);
        esc_raw.events.push(egui::Event::Key {
            key: egui::Key::Escape,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let out_esc = ctx.run(esc_raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });
        let esc_texts = collect_texts_and_rects(&out_esc);

        // Also test negative "-5" for positive depth -> must NOT silently clamp to 0.5, must keep 60.0 & show error!
        let depth_rect3 = esc_texts
            .iter()
            .find(|(t, _)| t.contains("60.00"))
            .expect("60.00 depth widget after Escape")
            .1;
        let mut click3 = base_input(0.75);
        let cpos3 = depth_rect3.center();
        click3.events.push(egui::Event::PointerMoved(cpos3));
        click3.events.push(egui::Event::PointerButton {
            pos: cpos3,
            button: egui::PointerButton::Primary,
            pressed: true,
            modifiers: egui::Modifiers::NONE,
        });
        click3.events.push(egui::Event::PointerButton {
            pos: cpos3,
            button: egui::PointerButton::Primary,
            pressed: false,
            modifiers: egui::Modifiers::NONE,
        });
        let _ = ctx.run(click3, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });
        let mut neg_raw = base_input(0.80);
        neg_raw.events.push(egui::Event::Text("-5".to_string()));
        neg_raw.events.push(egui::Event::Key {
            key: egui::Key::Enter,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let out_neg = ctx.run(neg_raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });
        let neg_texts = collect_texts_and_rects(&out_neg);
        assert!(
            neg_texts.iter().any(|(t, _)| {
                let l = t.to_lowercase();
                l.contains("ungültig") || l.contains("> 0") || l.contains("minimum")
            }),
            "Typing negative '-5' for positive depth must show explicit error! Got: {neg_texts:?}"
        );
        let depth_after_neg = match ctrl.doc.feature(boss_fid).expect("boss").kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => depth_mm,
            _ => panic!("expected ExtrudeBoss"),
        };
        assert!(
            (depth_after_neg - 60.0).abs() < 1e-6,
            "Negative '-5' must NEVER silently clamp to 0.5 mm; expected 60.0 mm, got {depth_after_neg}"
        );
    }

    #[test]
    fn c19c9_bug1_bound_depth_18_to_24_updates_param_mass_name_and_undo() {
        use egui::{Pos2, Rect, Vec2};

        fn collect_texts_and_rects(out: &egui::FullOutput) -> Vec<(String, Rect)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Rect)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let rect = Rect::from_min_size(ts.pos, ts.galley.size());
                        acc.push((ts.galley.text().to_string(), rect));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        fn base_input(time_s: f64) -> egui::RawInput {
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(420.0, 960.0))),
                time: Some(time_s),
                ..Default::default()
            }
        }

        fn click_input(pos: Pos2, time_s: f64) -> egui::RawInput {
            let mut raw = base_input(time_s);
            raw.events.push(egui::Event::PointerMoved(pos));
            raw.events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            });
            raw.events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            });
            raw
        }

        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        assert!(
            ctrl.diagnostics.is_empty(),
            "baseline diagnostics: {:?}",
            ctrl.diagnostics
        );
        let base_mass_g = ctrl.mass_grams;
        let base_height = ctrl.mass_props.bbox_max[1] - ctrl.mass_props.bbox_min[1];
        assert!(
            (base_height - 46.0).abs() < 0.05,
            "expected baseline height 46.0 mm, got {base_height:.3}"
        );
        assert!(
            (base_mass_g - 1635.0).abs() < 40.0,
            "expected baseline mass ~1635 g, got {base_mass_g:.2} g"
        );

        let boss_fid = ctrl
            .doc
            .features
            .iter()
            .find(|f| f.name == "Austragen1 (Flansch 18 mm)")
            .expect("Austragen1 (Flansch 18 mm)")
            .id;

        let mut pending: Option<PendingFeatureCmd> = None;
        let selection = SelectionEngine::default();
        let mut section = SectionViewManager::default();
        let ctx = egui::Context::default();

        // Layout frames -> verify bound-parameter chip `= Flansch_H` and initial `18.00` depth
        let mut out = Default::default();
        for f in 0..2 {
            out = ctx.run(base_input(f as f64 * 0.05), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        Some(boss_fid),
                        &selection,
                        &mut section,
                    );
                });
            });
        }
        let texts = collect_texts_and_rects(&out);
        assert!(
            texts.iter().any(|(t, _)| t.contains("= Flansch_H")),
            "PropertyManager must display bound-parameter chip '= Flansch_H', rendered: {texts:?}"
        );
        let depth_rect = texts
            .iter()
            .find(|(t, _)| t.contains("18.00"))
            .unwrap_or_else(|| panic!("Expected '18.00' depth widget in {texts:?}"))
            .1;

        // Click depth field
        let _ = ctx.run(click_input(depth_rect.center(), 0.20), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });

        // Type '2' then '4' across real separate frames
        for (i, ch) in ["2", "4"].iter().enumerate() {
            let mut type_raw = base_input(0.30 + i as f64 * 0.05);
            type_raw.events.push(egui::Event::Text((*ch).to_string()));
            let _ = ctx.run(type_raw, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        Some(boss_fid),
                        &selection,
                        &mut section,
                    );
                });
            });
        }

        // Press Enter -> atomically updates depth_mm, Flansch_H, feature name, dependent sketches, 3D solid & mass!
        let mut enter_raw = base_input(0.45);
        enter_raw.events.push(egui::Event::Key {
            key: egui::Key::Enter,
            physical_key: None,
            pressed: true,
            repeat: false,
            modifiers: egui::Modifiers::NONE,
        });
        let mut enter_action = PropertyAction::None;
        let _ = ctx.run(enter_raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                enter_action = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });

        match enter_action {
            PropertyAction::Toast(ref msg) => {
                assert!(
                    msg.contains("Flansch_H") && msg.contains("24"),
                    "Expected sync toast mentioning Flansch_H and 24, got: {msg}"
                );
            }
            _ => panic!("Expected PropertyAction::Toast after bound depth edit"),
        }

        let depth_24 = match ctrl.doc.feature(boss_fid).expect("boss").kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => depth_mm,
            _ => panic!("expected ExtrudeBoss"),
        };
        assert!(
            (depth_24 - 24.0).abs() < 1e-6,
            "expected depth_mm == 24.0, got {depth_24}"
        );
        assert_eq!(
            ctrl.doc
                .parameters
                .iter()
                .find(|p| p.name == "Flansch_H")
                .map(|p| p.expr.as_str()),
            Some("24"),
            "Flansch_H parameter must be updated to '24'"
        );
        assert_eq!(
            ctrl.doc.feature(boss_fid).expect("boss").name,
            "Austragen1 (Flansch 24 mm)",
            "Feature name must live-update from 18 mm to 24 mm"
        );
        let height_24 = ctrl.mass_props.bbox_max[1] - ctrl.mass_props.bbox_min[1];
        assert!(
            (height_24 - 52.0).abs() < 0.05,
            "Rebuilt solid height must jump 46 -> 52 mm, got {height_24:.3}"
        );
        let mass_24_g = ctrl.mass_grams;
        assert!(
            mass_24_g > 2000.0 && (mass_24_g - base_mass_g) > 350.0,
            "Mass must jump from ~1,635 g to > 2,000 g (got base={base_mass_g:.2} g, new={mass_24_g:.2} g)"
        );

        // Verify FeatureManager tree immediately paints live updated name "Austragen1 (Flansch 24 mm)"
        let mut fm_state = crate::ui::feature_manager::FeatureManagerState::default();
        let fm_ctx = egui::Context::default();
        let fm_out_24 = fm_ctx.run(base_input(0.50), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = crate::ui::feature_manager::draw_feature_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut fm_state,
                    false,
                    &[],
                );
            });
        });
        let fm_texts_24 = collect_texts_and_rects(&fm_out_24);
        assert!(
            fm_texts_24
                .iter()
                .any(|(t, _)| t == "Austragen1 (Flansch 24 mm)"),
            "FeatureManager must render live name 'Austragen1 (Flansch 24 mm)', got: {fm_texts_24:?}"
        );
        assert!(
            !fm_texts_24
                .iter()
                .any(|(t, _)| t == "Austragen1 (Flansch 18 mm)"),
            "FeatureManager must NOT keep stale 'Austragen1 (Flansch 18 mm)'"
        );

        // Render next PropertyManager frame and click "Uebernehmen" to commit 1 atomic Undo step
        let out_dirty = ctx.run(base_input(0.55), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });
        let dirty_texts = collect_texts_and_rects(&out_dirty);
        let commit_rect = dirty_texts
            .iter()
            .find(|(t, _)| t == "Uebernehmen")
            .unwrap_or_else(|| panic!("Expected 'Uebernehmen' button in {dirty_texts:?}"))
            .1;
        let _ = ctx.run(click_input(commit_rect.center(), 0.60), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_property_manager_contents(
                    ui,
                    &mut ctrl,
                    &mut pending,
                    Some(boss_fid),
                    &selection,
                    &mut section,
                );
            });
        });
        assert!(
            !ctrl.has_modified_transaction(),
            "Clicking Uebernehmen must commit active transaction"
        );
        assert!(ctrl.undo.can_undo(), "Committed edit must push 1 Undo step");

        // 1 Undo step MUST atomically restore depth_mm=18.0, Flansch_H="18", old name, height 46 mm & baseline mass!
        assert!(ctrl.undo_step(), "1 Undo step must succeed");
        let depth_undo = match ctrl.doc.feature(boss_fid).expect("boss").kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => depth_mm,
            _ => panic!("expected ExtrudeBoss"),
        };
        assert!(
            (depth_undo - 18.0).abs() < 1e-6,
            "1 Undo must restore depth_mm == 18.0, got {depth_undo}"
        );
        assert_eq!(
            ctrl.doc
                .parameters
                .iter()
                .find(|p| p.name == "Flansch_H")
                .map(|p| p.expr.as_str()),
            Some("18"),
            "1 Undo must restore Flansch_H == '18'"
        );
        assert_eq!(
            ctrl.doc.feature(boss_fid).expect("boss").name,
            "Austragen1 (Flansch 18 mm)",
            "1 Undo must restore 'Austragen1 (Flansch 18 mm)'"
        );
        let height_undo = ctrl.mass_props.bbox_max[1] - ctrl.mass_props.bbox_min[1];
        assert!(
            (height_undo - 46.0).abs() < 0.05,
            "1 Undo must restore height 46.0 mm, got {height_undo:.3}"
        );
        assert!(
            (ctrl.mass_grams - base_mass_g).abs() < 0.5,
            "1 Undo must restore exact baseline mass {base_mass_g:.2} g, got {:.2} g",
            ctrl.mass_grams
        );

        // 1 Redo step MUST atomically restore 24 mm, Flansch_H="24", updated name & > 2,000 g mass!
        assert!(ctrl.redo_step(), "1 Redo step must succeed");
        let depth_redo = match ctrl.doc.feature(boss_fid).expect("boss").kind {
            FeatureKind::ExtrudeBoss { depth_mm, .. } => depth_mm,
            _ => panic!("expected ExtrudeBoss"),
        };
        assert!(
            (depth_redo - 24.0).abs() < 1e-6,
            "1 Redo must restore depth_mm == 24.0, got {depth_redo}"
        );
        assert_eq!(
            ctrl.doc
                .parameters
                .iter()
                .find(|p| p.name == "Flansch_H")
                .map(|p| p.expr.as_str()),
            Some("24"),
            "1 Redo must restore Flansch_H == '24'"
        );
        assert_eq!(
            ctrl.doc.feature(boss_fid).expect("boss").name,
            "Austragen1 (Flansch 24 mm)",
            "1 Redo must restore 'Austragen1 (Flansch 24 mm)'"
        );
        assert!(
            (ctrl.mass_grams - mass_24_g).abs() < 0.5 && ctrl.mass_grams > 2000.0,
            "1 Redo must restore exact 24 mm mass {mass_24_g:.2} g, got {:.2} g",
            ctrl.mass_grams
        );
    }

    #[test]
    fn c19c9_bug4_invalid_sheet_metal_never_shows_green_valid_and_blocks_commit() {
        use crate::commands::PendingFeatureType;
        use crate::ui::theme::{set_active_theme_mode, ThemeMode, ThemeTokens};
        use egui::{Color32, Pos2, Rect, Vec2};

        fn collect_colored_texts_and_rects(out: &egui::FullOutput) -> Vec<(String, Color32, Rect)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Color32, Rect)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let col = ts
                            .galley
                            .job
                            .sections
                            .first()
                            .map(|s| s.format.color)
                            .filter(|c| *c != Color32::PLACEHOLDER)
                            .unwrap_or(ts.fallback_color);
                        let rect = Rect::from_min_size(ts.pos, ts.galley.size());
                        acc.push((ts.galley.text().to_string(), col, rect));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        fn base_input(time_s: f64) -> egui::RawInput {
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(420.0, 1400.0))),
                time: Some(time_s),
                ..Default::default()
            }
        }

        fn click_input(pos: Pos2, time_s: f64) -> egui::RawInput {
            let mut raw = base_input(time_s);
            raw.events.push(egui::Event::PointerMoved(pos));
            raw.events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            });
            raw.events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            });
            raw
        }

        fn assert_no_green_valid(
            rendered: &[(String, Color32, Rect)],
            tk: &ThemeTokens,
            case_label: &str,
        ) {
            assert!(
                !rendered.iter().any(|(t, c, _)| {
                    let l = t.to_lowercase();
                    *c == tk.accent_success && (l.contains("gueltig") || l.contains("gültig"))
                }),
                "{case_label}: green 'gueltig'/'gültig' must NEVER be painted! Rendered: {rendered:?}"
            );
            assert!(
                !rendered
                    .iter()
                    .any(|(t, _, _)| t.contains("OK: 3D-Vorschau gueltig")),
                "{case_label}: 'OK: 3D-Vorschau gueltig' must NEVER appear! Rendered: {rendered:?}"
            );
        }

        set_active_theme_mode(ThemeMode::Light);
        let tk = ThemeTokens::for_mode(ThemeMode::Light);
        let selection = SelectionEngine::default();
        let mut section = SectionViewManager::default();

        // -----------------------------------------------------------------
        // Case A: PendingFeatureCmd::SheetMetal with invalid thickness=0.0
        //         AND colliding flanges (compute_flat_pattern Err)
        // -----------------------------------------------------------------
        {
            let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
            let prev_feat_count = ctrl.doc.features.len();
            let mut cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
            if let FeatureKind::SheetMetal { ref mut part } = cmd.kind {
                part.params.thickness_mm = 0.0;
            }
            cmd.mark_dirty();
            let _ = cmd.update_preview_if_needed(
                &ctrl.doc,
                &ctrl.resolved_planes,
                ctrl.solid.as_ref(),
                Some(&ctrl.mesh),
            );
            assert!(
                cmd.preview_error.is_some(),
                "Invalid thickness=0.0 SheetMetal must populate preview_error"
            );
            assert!(
                cmd.current_preview_mesh_if_fresh().is_none(),
                "Invalid SheetMetal must clear fresh preview mesh"
            );

            let mut pending = Some(cmd);
            let ctx = egui::Context::default();
            let out = ctx.run(base_input(0.0), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        None,
                        &selection,
                        &mut section,
                    );
                });
            });
            let rendered = collect_colored_texts_and_rects(&out);
            assert!(
                rendered
                    .iter()
                    .any(|(t, c, _)| *c == tk.accent_primary && t.contains("Blech ungültig")),
                "Case A (thickness=0): red 'Blech ungültig' error must be painted: {rendered:?}"
            );
            assert_no_green_valid(&rendered, &tk, "Case A (thickness=0)");

            // Clicking disabled OK button must emit PropertyAction::None
            let ok_rect = rendered
                .iter()
                .find(|(t, _, _)| t == "OK")
                .expect("OK button rendered")
                .2;
            let mut click_act = PropertyAction::None;
            let _ = ctx.run(click_input(ok_rect.center(), 0.1), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    click_act = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        None,
                        &selection,
                        &mut section,
                    );
                });
            });
            assert!(
                matches!(click_act, PropertyAction::None),
                "Clicking disabled OK on invalid SheetMetal must NOT commit"
            );

            let cmd_back = pending.take().expect("pending cmd still active");
            assert!(
                cmd_back.commit(&mut ctrl).is_err(),
                "commit() on invalid SheetMetal (thickness=0) must return Err"
            );
            assert_eq!(ctrl.doc.features.len(), prev_feat_count);
            assert!(!ctrl.undo.can_undo());
        }

        // Case A2: Valid preview first, THEN mutated into colliding flanges even BEFORE update_preview
        {
            let mut ctrl = DocumentController::new(PartDocument::empty("SheetCollide"));
            let mut cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
            let _ = cmd.update_preview_if_needed(&ctrl.doc, &ctrl.resolved_planes, None, None);
            assert!(cmd.current_preview_mesh_if_fresh().is_some());

            // Invalidate via colliding opposite inward-leaning flanges (> 90 deg)
            if let FeatureKind::SheetMetal { ref mut part } = cmd.kind {
                for fl in &mut part.flanges {
                    fl.angle_deg = 150.0;
                    fl.length_mm = 90.0;
                }
            }
            assert!(
                match &cmd.kind {
                    FeatureKind::SheetMetal { part } => compute_flat_pattern(part).is_err(),
                    _ => false,
                },
                "colliding flanges must fail compute_flat_pattern"
            );

            let mut pending = Some(cmd);
            let ctx = egui::Context::default();
            let out = ctx.run(base_input(0.0), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        None,
                        &selection,
                        &mut section,
                    );
                });
            });
            let rendered = collect_colored_texts_and_rects(&out);
            assert!(
                rendered
                    .iter()
                    .any(|(t, c, _)| *c == tk.accent_primary && t.contains("Blech ungültig")),
                "Case A2 (colliding flanges): red 'Blech ungültig' error must be painted even before update_preview: {rendered:?}"
            );
            assert_no_green_valid(&rendered, &tk, "Case A2 (colliding flanges)");

            let cmd_back = pending.take().expect("pending cmd");
            assert!(
                cmd_back.commit(&mut ctrl).is_err(),
                "commit() on colliding-flange SheetMetal must return Err"
            );
        }

        // Case A3: Existing SheetMetal feature mutated invalid -> DXF export button disabled & red error shown
        {
            let mut doc = PartDocument::empty("ExistingInvalidSheet");
            let mut bad_part = hainbuch_core::SheetMetalPart::sample_bracket();
            bad_part.params.thickness_mm = 0.0;
            let sm_fid = doc.add_sheet_metal("UngueltigesBlech", bad_part);
            let mut ctrl = DocumentController::new(doc);
            let mut pending: Option<PendingFeatureCmd> = None;
            let ctx = egui::Context::default();
            let out = ctx.run(base_input(0.0), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        Some(sm_fid),
                        &selection,
                        &mut section,
                    );
                });
            });
            let rendered = collect_colored_texts_and_rects(&out);
            assert!(
                rendered
                    .iter()
                    .any(|(t, c, _)| *c == tk.accent_primary && t.contains("Blech ungültig")),
                "Case A3 (existing invalid SheetMetal): red 'Blech ungültig' frame must be painted"
            );
            assert_no_green_valid(&rendered, &tk, "Case A3 (existing invalid SheetMetal)");
            let dxf_rect = rendered
                .iter()
                .find(|(t, _, _)| t == "Abwicklung DXF exportieren...")
                .expect("DXF export button rendered")
                .2;
            let mut dxf_act = PropertyAction::None;
            let _ = ctx.run(click_input(dxf_rect.center(), 0.1), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    dxf_act = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        Some(sm_fid),
                        &selection,
                        &mut section,
                    );
                });
            });
            assert!(
                matches!(dxf_act, PropertyAction::None),
                "Clicking disabled DXF export button on invalid SheetMetal must NOT trigger export"
            );
        }

        // -----------------------------------------------------------------
        // Case B: SheetEdgeFlange & SheetUnfold on sample_hainbuch_flange()
        //         (solid clamping flange with NO prior sheet-metal base!)
        // -----------------------------------------------------------------
        for (case_name, kind) in [
            (
                "Case B1 (SheetEdgeFlange on solid flange)",
                FeatureKind::SheetEdgeFlange {
                    flange: EdgeFlangeSpec {
                        edge: FlangeEdge::PosX,
                        length_mm: 25.0,
                        angle_deg: 90.0,
                        direction: BendDirection::Up,
                        bend_radius_mm: None,
                        relief_width_mm: None,
                        relief_depth_mm: None,
                    },
                },
            ),
            (
                "Case B2 (SheetUnfold on solid flange)",
                FeatureKind::SheetUnfold { unfolded: true },
            ),
        ] {
            let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
            let prev_feat_count = ctrl.doc.features.len();
            let mut cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
            cmd.name = case_name.to_string();
            cmd.kind = kind;
            cmd.mark_dirty();

            let _ = cmd.update_preview_if_needed(
                &ctrl.doc,
                &ctrl.resolved_planes,
                ctrl.solid.as_ref(),
                Some(&ctrl.mesh),
            );
            assert!(
                cmd.preview_error.is_some(),
                "{case_name}: preview_error must be Some when no prior sheet-metal base exists"
            );
            assert!(
                cmd.current_preview_mesh_if_fresh().is_none(),
                "{case_name}: preview_mesh must be None (never reuse solid flange mesh as valid preview!)"
            );

            let mut pending = Some(cmd);
            let ctx = egui::Context::default();
            let out = ctx.run(base_input(0.0), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        None,
                        &selection,
                        &mut section,
                    );
                });
            });
            let rendered = collect_colored_texts_and_rects(&out);
            assert!(
                rendered
                    .iter()
                    .any(|(t, c, _)| *c == tk.accent_primary && t.contains("Blech ungültig")),
                "{case_name}: red 'Blech ungültig' error must be painted: {rendered:?}"
            );
            assert_no_green_valid(&rendered, &tk, case_name);

            let ok_rect = rendered
                .iter()
                .find(|(t, _, _)| t == "OK")
                .expect("OK button rendered")
                .2;
            let mut ok_act = PropertyAction::None;
            let _ = ctx.run(click_input(ok_rect.center(), 0.1), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    ok_act = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        None,
                        &selection,
                        &mut section,
                    );
                });
            });
            assert!(
                matches!(ok_act, PropertyAction::None),
                "{case_name}: clicking disabled OK must NOT emit CommitPendingFeature"
            );

            let cmd_back = pending.take().expect("pending cmd");
            assert!(
                cmd_back.commit(&mut ctrl).is_err(),
                "{case_name}: commit() must return Err"
            );
            assert_eq!(ctrl.doc.features.len(), prev_feat_count);
            assert!(!ctrl.undo.can_undo());
        }

        // -----------------------------------------------------------------
        // Case C (Positive Control): Valid SheetMetalPart::sample_bracket()
        // -----------------------------------------------------------------
        {
            let mut ctrl = DocumentController::new(PartDocument::empty("ValidSheetControl"));
            let mut cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
            assert!(
                match &cmd.kind {
                    FeatureKind::SheetMetal { part } => compute_flat_pattern(part).is_ok(),
                    _ => false,
                },
                "sample_bracket() must produce Ok flat pattern"
            );
            let _ = cmd.update_preview_if_needed(&ctrl.doc, &ctrl.resolved_planes, None, None);
            assert!(
                cmd.preview_error.is_none(),
                "Valid sample_bracket must have no preview_error: {:?}",
                cmd.preview_error
            );
            assert!(
                cmd.current_preview_mesh_if_fresh().is_some(),
                "Valid sample_bracket must produce fresh 3D preview mesh"
            );

            let mut pending = Some(cmd);
            let ctx = egui::Context::default();
            let out = ctx.run(base_input(0.0), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = draw_property_manager_contents(
                        ui,
                        &mut ctrl,
                        &mut pending,
                        None,
                        &selection,
                        &mut section,
                    );
                });
            });
            let rendered = collect_colored_texts_and_rects(&out);
            assert!(
                rendered.iter().any(|(t, c, _)| {
                    *c == tk.accent_success && t == "OK: 3D-Vorschau gueltig - bereit fuer OK"
                }),
                "Case C (valid sample_bracket): green 'OK: 3D-Vorschau gueltig - bereit fuer OK' must be painted: {rendered:?}"
            );

            let cmd_back = pending.take().expect("pending cmd");
            let fid = cmd_back
                .commit(&mut ctrl)
                .expect("valid sample_bracket commit must succeed");
            assert!(ctrl.doc.feature(fid).is_some());
            assert!(ctrl.solid.is_some());
        }
    }

    #[test]
    fn c19c10_sheet_metal_typed_invalid_input_never_shows_green_valid() {
        use crate::commands::PendingFeatureType;
        use crate::ui::theme::{set_active_theme_mode, ThemeMode, ThemeTokens};
        use egui::{Color32, Pos2, Rect, Vec2};

        fn collect_colored_texts_and_rects(out: &egui::FullOutput) -> Vec<(String, Color32, Rect)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Color32, Rect)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let col = ts
                            .galley
                            .job
                            .sections
                            .first()
                            .map(|s| s.format.color)
                            .filter(|c| *c != Color32::PLACEHOLDER)
                            .unwrap_or(ts.fallback_color);
                        let rect = Rect::from_min_size(ts.pos, ts.galley.size());
                        acc.push((ts.galley.text().to_string(), col, rect));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        fn base_input(time_s: f64) -> egui::RawInput {
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(460.0, 1400.0))),
                time: Some(time_s),
                ..Default::default()
            }
        }

        fn click_input(pos: Pos2, time_s: f64) -> egui::RawInput {
            let mut raw = base_input(time_s);
            raw.events.push(egui::Event::PointerMoved(pos));
            raw.events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: true,
                modifiers: egui::Modifiers::NONE,
            });
            raw.events.push(egui::Event::PointerButton {
                pos,
                button: egui::PointerButton::Primary,
                pressed: false,
                modifiers: egui::Modifiers::NONE,
            });
            raw
        }

        fn assert_no_green_valid_anywhere(
            rendered: &[(String, Color32, Rect)],
            tk: &ThemeTokens,
            label: &str,
        ) {
            assert!(
                !rendered.iter().any(|(t, c, _)| {
                    let l = t.to_lowercase();
                    *c == tk.accent_success
                        && (l.contains("gueltig") || l.contains("gültig") || l.contains("ok"))
                }),
                "{label}: ZERO green 'gueltig'/'gültig'/'OK' text may be painted! Rendered: {rendered:?}"
            );
            assert!(
                !rendered
                    .iter()
                    .any(|(t, _, _)| t.contains("OK: 3D-Vorschau gueltig")),
                "{label}: 'OK: 3D-Vorschau gueltig' must NEVER appear! Rendered: {rendered:?}"
            );
        }

        fn find_thickness_field_rect(rendered: &[(String, Color32, Rect)]) -> Rect {
            let lbl_rect = rendered
                .iter()
                .find(|(t, _, _)| t.contains("Dicke t:"))
                .unwrap_or_else(|| panic!("Dicke t: label missing from {rendered:?}"))
                .2;
            rendered
                .iter()
                .filter(|(t, _, r)| {
                    t.ends_with(" mm")
                        && r.center().x > lbl_rect.right() - 2.0
                        && (r.center().y - lbl_rect.center().y).abs() < 20.0
                })
                .min_by(|a, b| {
                    a.2.left()
                        .partial_cmp(&b.2.left())
                        .unwrap_or(std::cmp::Ordering::Equal)
                })
                .unwrap_or_else(|| {
                    panic!("Dicke t: drag_length_mm button missing from {rendered:?}")
                })
                .2
        }

        set_active_theme_mode(ThemeMode::Light);
        let tk = ThemeTokens::for_mode(ThemeMode::Light);
        let selection = SelectionEngine::default();
        let mut section = SectionViewManager::default();

        // ------------------------------------------------------------------
        // Part 1: PendingFeatureCmd::SheetMetal — real multi-frame typing of
        //         "0", "-5", "abc" + Enter, direct OK click, and recovery "2.5"
        // ------------------------------------------------------------------
        {
            let mut ctrl = DocumentController::new(PartDocument::empty("C19C10_TypedSheet"));
            let mut cmd = PendingFeatureCmd::start(PendingFeatureType::SheetMetal, None, &[], &[]);
            let _ = cmd.update_preview_if_needed(&ctrl.doc, &ctrl.resolved_planes, None, None);
            assert!(cmd.current_preview_mesh_if_fresh().is_some());

            let mut pending = Some(cmd);
            let ctx = egui::Context::default();
            let mut t = 0.0_f64;

            let run_frame = |raw: egui::RawInput,
                             ctrl: &mut DocumentController,
                             pending: &mut Option<PendingFeatureCmd>,
                             section: &mut SectionViewManager|
             -> (egui::FullOutput, PropertyAction) {
                let mut act = PropertyAction::None;
                let out = ctx.run(raw, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        act = draw_property_manager_contents(
                            ui, ctrl, pending, None, &selection, section,
                        );
                    });
                });
                (out, act)
            };

            // Baseline valid frame: green "OK: 3D-Vorschau gueltig - bereit fuer OK" is present
            let (out0, _) = run_frame(base_input(t), &mut ctrl, &mut pending, &mut section);
            t += 0.05;
            let base_rendered = collect_colored_texts_and_rects(&out0);
            assert!(
                base_rendered.iter().any(|(txt, c, _)| {
                    *c == tk.accent_success && txt == "OK: 3D-Vorschau gueltig - bereit fuer OK"
                }),
                "Baseline valid SheetMetal must show green preview OK: {base_rendered:?}"
            );

            for bad_text in ["0", "-5", "abc"] {
                // Re-query current button position (layout shifts when red error text appears/clears)
                let (pre_out, _) = run_frame(base_input(t), &mut ctrl, &mut pending, &mut section);
                t += 0.05;
                let pre_rendered = collect_colored_texts_and_rects(&pre_out);
                let thick_rect = find_thickness_field_rect(&pre_rendered);

                // Click Dicke t: field -> enters TextEdit mode with full text selected
                let _ = run_frame(
                    click_input(thick_rect.center(), t),
                    &mut ctrl,
                    &mut pending,
                    &mut section,
                );
                t += 0.05;

                // Type invalid text across separate frames
                let mut type_raw = base_input(t);
                type_raw
                    .events
                    .push(egui::Event::Text(bad_text.to_string()));
                let _ = run_frame(type_raw, &mut ctrl, &mut pending, &mut section);
                t += 0.05;

                // Press Enter -> triggers validation error!
                let mut enter_raw = base_input(t);
                enter_raw.events.push(egui::Event::Key {
                    key: egui::Key::Enter,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::NONE,
                });
                let (err_out, _) = run_frame(enter_raw, &mut ctrl, &mut pending, &mut section);
                t += 0.05;
                let err_rendered = collect_colored_texts_and_rects(&err_out);

                assert!(
                    err_rendered.iter().any(|(txt, c, _)| {
                        *c == tk.accent_primary
                            && (txt.contains("Ungültiger Wert") || txt.contains("Ungültige Zahl"))
                    }),
                    "Typing '{bad_text}' + Enter must paint red validation error: {err_rendered:?}"
                );
                assert!(
                    err_rendered.iter().any(|(txt, c, _)| {
                        *c == tk.accent_primary
                            && txt.contains("Abwicklung gesperrt")
                    }),
                    "Typing '{bad_text}' + Enter must block flat-pattern readout in red: {err_rendered:?}"
                );
                assert_no_green_valid_anywhere(
                    &err_rendered,
                    &tk,
                    &format!("Pending SheetMetal typed '{bad_text}' (Enter frame)"),
                );
                assert!(
                    pending
                        .as_ref()
                        .and_then(|c| c.active_input_error.as_ref())
                        .is_some(),
                    "PendingFeatureCmd.active_input_error must be Some after typing '{bad_text}'"
                );

                // Next frame: OK button is visibly disabled, ZERO green text, and clicking OK does NOT commit!
                let (settled_out, _) =
                    run_frame(base_input(t), &mut ctrl, &mut pending, &mut section);
                t += 0.05;
                let settled_rendered = collect_colored_texts_and_rects(&settled_out);
                assert_no_green_valid_anywhere(
                    &settled_rendered,
                    &tk,
                    &format!("Pending SheetMetal typed '{bad_text}' (settled frame)"),
                );
                let ok_rect = settled_rendered
                    .iter()
                    .find(|(txt, _, _)| txt == "OK")
                    .expect("OK button rendered")
                    .2;
                let (click_out, click_act) = run_frame(
                    click_input(ok_rect.center(), t),
                    &mut ctrl,
                    &mut pending,
                    &mut section,
                );
                t += 0.05;
                assert!(
                    matches!(click_act, PropertyAction::None),
                    "Clicking disabled OK after typing '{bad_text}' must NOT emit CommitPendingFeature"
                );
                assert_no_green_valid_anywhere(
                    &collect_colored_texts_and_rects(&click_out),
                    &tk,
                    &format!("Pending SheetMetal typed '{bad_text}' (after OK click)"),
                );
            }

            // Recovery: type valid "2.5" + Enter -> red error clears, preview updates, OK re-enables & green returns!
            let (pre_rec_out, _) = run_frame(base_input(t), &mut ctrl, &mut pending, &mut section);
            t += 0.05;
            let thick_rect =
                find_thickness_field_rect(&collect_colored_texts_and_rects(&pre_rec_out));
            let _ = run_frame(
                click_input(thick_rect.center(), t),
                &mut ctrl,
                &mut pending,
                &mut section,
            );
            t += 0.05;
            let mut valid_raw = base_input(t);
            valid_raw.events.push(egui::Event::Text("2.5".to_string()));
            let _ = run_frame(valid_raw, &mut ctrl, &mut pending, &mut section);
            t += 0.05;
            let mut enter_valid = base_input(t);
            enter_valid.events.push(egui::Event::Key {
                key: egui::Key::Enter,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            });
            let _ = run_frame(enter_valid, &mut ctrl, &mut pending, &mut section);
            t += 0.05;

            assert!(
                pending
                    .as_ref()
                    .and_then(|c| c.active_input_error.as_ref())
                    .is_none(),
                "Valid '2.5' + Enter must clear active_input_error"
            );
            if let Some(ref mut cmd) = pending {
                if let FeatureKind::SheetMetal { ref part } = cmd.kind {
                    assert!(
                        (part.params.thickness_mm - 2.5).abs() < 1e-9,
                        "Expected thickness 2.5 mm after valid Enter, got {}",
                        part.params.thickness_mm
                    );
                } else {
                    panic!("expected SheetMetal kind");
                }
                let t_now = std::time::Instant::now();
                let _ = cmd.update_preview_if_needed_with_tnp_at(
                    &ctrl.doc,
                    &ctrl.resolved_planes,
                    None,
                    None,
                    None,
                    t_now,
                );
                let _ = cmd.update_preview_if_needed_with_tnp_at(
                    &ctrl.doc,
                    &ctrl.resolved_planes,
                    None,
                    None,
                    None,
                    t_now + std::time::Duration::from_millis(100),
                );
            }
            let (rec_out, _) = run_frame(base_input(t), &mut ctrl, &mut pending, &mut section);
            t += 0.05;
            let rec_rendered = collect_colored_texts_and_rects(&rec_out);
            assert!(
                rec_rendered.iter().any(|(txt, c, _)| {
                    *c == tk.accent_success && txt == "OK: 3D-Vorschau gueltig - bereit fuer OK"
                }),
                "After typing valid '2.5', green 'OK: 3D-Vorschau gueltig - bereit fuer OK' must return: {rec_rendered:?}"
            );
            // OK button is re-enabled and clicking it commits!
            let ok_rect = rec_rendered
                .iter()
                .find(|(txt, _, _)| txt == "OK")
                .expect("OK button rendered")
                .2;
            let (_, commit_act) = run_frame(
                click_input(ok_rect.center(), t),
                &mut ctrl,
                &mut pending,
                &mut section,
            );
            assert!(
                matches!(commit_act, PropertyAction::CommitPendingFeature),
                "Re-enabled OK button after valid '2.5' must emit CommitPendingFeature"
            );
            let cmd_back = pending.take().expect("pending cmd");
            let fid = cmd_back
                .commit(&mut ctrl)
                .expect("valid recovered SheetMetal must commit cleanly");
            assert!(ctrl.doc.feature(fid).is_some());
        }

        // ------------------------------------------------------------------
        // Part 2: Existing SheetMetal feature — typing "0" into Dicke t:
        //         disables DXF export button & paints ZERO green valid text
        // ------------------------------------------------------------------
        {
            let mut doc = PartDocument::empty("C19C10_ExistingTypedSheet");
            let sm_fid =
                doc.add_sheet_metal("Blech1", hainbuch_core::SheetMetalPart::sample_bracket());
            let mut ctrl = DocumentController::new(doc);
            let mut pending: Option<PendingFeatureCmd> = None;
            let ctx = egui::Context::default();
            let mut t = 0.0_f64;

            let mut run_existing = |raw: egui::RawInput,
                                    ctrl: &mut DocumentController,
                                    section: &mut SectionViewManager|
             -> (egui::FullOutput, PropertyAction) {
                let mut act = PropertyAction::None;
                let out = ctx.run(raw, |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        act = draw_property_manager_contents(
                            ui,
                            ctrl,
                            &mut pending,
                            Some(sm_fid),
                            &selection,
                            section,
                        );
                    });
                });
                (out, act)
            };

            let (out0, _) = run_existing(base_input(t), &mut ctrl, &mut section);
            t += 0.05;
            let thick_rect = find_thickness_field_rect(&collect_colored_texts_and_rects(&out0));

            // Click Dicke t:, type "0", press Enter
            let _ = run_existing(click_input(thick_rect.center(), t), &mut ctrl, &mut section);
            t += 0.05;
            let mut raw_zero = base_input(t);
            raw_zero.events.push(egui::Event::Text("0".to_string()));
            let _ = run_existing(raw_zero, &mut ctrl, &mut section);
            t += 0.05;
            let mut raw_enter = base_input(t);
            raw_enter.events.push(egui::Event::Key {
                key: egui::Key::Enter,
                physical_key: None,
                pressed: true,
                repeat: false,
                modifiers: egui::Modifiers::NONE,
            });
            let (err_out, _) = run_existing(raw_enter, &mut ctrl, &mut section);
            t += 0.05;
            let err_rendered = collect_colored_texts_and_rects(&err_out);
            assert!(
                err_rendered.iter().any(|(txt, c, _)| {
                    *c == tk.accent_primary && txt.contains("Ungültiger Wert")
                }),
                "Existing SheetMetal typing '0' must paint red validation error: {err_rendered:?}"
            );
            assert_no_green_valid_anywhere(&err_rendered, &tk, "Existing SheetMetal typed '0'");

            // Clicking disabled "Abwicklung DXF exportieren..." must NOT emit ExportSheetMetalDxf
            let dxf_rect = err_rendered
                .iter()
                .find(|(txt, _, _)| txt == "Abwicklung DXF exportieren...")
                .expect("DXF export button rendered")
                .2;
            let (_, dxf_act) =
                run_existing(click_input(dxf_rect.center(), t), &mut ctrl, &mut section);
            assert!(
                matches!(dxf_act, PropertyAction::None),
                "Clicking disabled DXF export button while Dicke t: has red error must NOT export"
            );
        }
    }
}
