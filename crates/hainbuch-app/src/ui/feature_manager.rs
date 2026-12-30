//! Hierarchical Hainbuch CAD FeatureManager (Left Panel):
//! - Collapsible & resizable panel with `<<` / `>>` toggle buttons
//! - Bauteil root (inline rename), Volumenkoerper (N), user-created Bezugselemente (RefPlane/RefAxis/RefPoint),
//!   Ursprung (X/Y/Z axes), and Parametric Feature History
//! - Standard reference planes are selected directly in the 3D viewport / top plane-picker bar
//! - Interactive Drag-and-Drop feature reordering with visual drop-line & DAG check
//! - Draggable & clickable blue/gold Rollback Bar + step controls
//! - Amber/Red error badges + tooltip diagnostics, context menus, and 3D highlight sync

use crate::document::DocumentController;
use crate::ui::i18n::t;
use crate::ui::icons::{cad_icon_for_feature, draw_icon_chip, draw_inline_icon, CadIcon};
use crate::ui::theme::{active_theme_tokens, ThemeMode, CAD_GOLD};
use crate::viewport::PlaneTarget;
use egui::{Color32, CursorIcon, Frame, Margin, Pos2, Rect, RichText, Sense, Stroke, Vec2};
use hainbuch_core::threads::ThreadDetectionSource;
use hainbuch_core::{BasePlane, FeatureId, FeatureKind, PartDocument};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Default)]
pub struct FeatureManagerState {
    pub selected_feature: Option<FeatureId>,
    pub edit_requested_feature: Option<FeatureId>,
    pub hovered_plane: Option<PlaneTarget>,
    pub multi_selected: Vec<FeatureId>,
    pub renaming_part: bool,
    pub part_rename_buffer: String,
    pub renaming_feature: Option<FeatureId>,
    pub rename_buffer: String,
    pub dragging_feature: Option<FeatureId>,
    pub drag_drop_gap: Option<usize>,
    pub dragging_rollback: bool,
    pub rollback_drag_limit: Option<usize>,
}

pub enum FeatureTreeAction {
    None,
    NewSketchOnRefPlane(FeatureId),
    NewOffsetPlaneFromFeature(FeatureId),
    AlignCameraNormalToPlane(PlaneTarget),
    SelectPlane(PlaneTarget),
    OpenSketchEditor(FeatureId),
    EditSketchPlane(FeatureId),
    SelectBody,
    SelectFace(u32),
    ActivateConfiguration(String),
    SaveNewConfiguration,
    ExportConfigCsv,
    ImportConfigCsv,
    ConfirmLinkedSourceRefresh,
    Toast(String),
}

/// Pure helper computing the exact `target_idx` for `PartDocument::move_feature_checked(id, target_idx)`
/// given the dragged feature's current index `from_idx`, the hovered row index `hovered_idx`,
/// whether the pointer is in the lower half (`insert_after`), and `total` features.
/// Returns `None` when the drop would result in no change.
pub fn compute_drag_target_index(
    from_idx: usize,
    hovered_idx: usize,
    insert_after: bool,
    total: usize,
) -> Option<usize> {
    if total < 2 || from_idx >= total || hovered_idx >= total {
        return None;
    }
    let visual_gap = if insert_after {
        hovered_idx + 1
    } else {
        hovered_idx
    };
    let target = if visual_gap > from_idx {
        (visual_gap - 1).min(total - 1)
    } else {
        visual_gap.min(total - 1)
    };
    if target == from_idx {
        None
    } else {
        Some(target)
    }
}

/// Applies a normalized rollback limit to `doc` (`limit >= total` clears rollback to `None`).
/// Returns `true` if `rollback_count` actually changed.
pub fn apply_rollback_limit(doc: &mut PartDocument, limit: usize) -> bool {
    let total = doc.features.len();
    let clamped = limit.min(total);
    let next = if clamped >= total {
        None
    } else {
        Some(clamped)
    };
    if doc.rollback_count != next {
        doc.rollback_count = next;
        true
    } else {
        false
    }
}

/// Applies a rollback bar change with an atomic Undo snapshot, marks `ctrl.dirty = true`, and rebuilds.
pub fn apply_rollback_with_undo(ctrl: &mut DocumentController, limit: usize) -> bool {
    let pre_snapshot = ctrl.doc.clone();
    if apply_rollback_limit(&mut ctrl.doc, limit) {
        ctrl.push_undo_snapshot_labeled(pre_snapshot, "Rollback-Leiste verschieben");
        ctrl.dirty = true;
        ctrl.rebuild();
        true
    } else {
        false
    }
}

/// Moves a feature with DAG validation, pushing an Undo snapshot ONLY when the move succeeds.
pub fn try_move_feature_with_undo(
    ctrl: &mut DocumentController,
    feat_id: FeatureId,
    target_idx: usize,
) -> Result<(), String> {
    let pre_snapshot = ctrl.doc.clone();
    match ctrl.doc.move_feature_checked(feat_id, target_idx) {
        Ok(()) => {
            ctrl.push_undo_snapshot(pre_snapshot);
            ctrl.rebuild();
            Ok(())
        }
        Err(msg) => Err(msg),
    }
}

#[cfg_attr(not(test), allow(dead_code))]
pub fn draw_feature_manager(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    state: &mut FeatureManagerState,
    panel_visible: &mut bool,
    body_selected: bool,
    selected_faces: &[u32],
) -> FeatureTreeAction {
    draw_feature_manager_with_status(
        ctx,
        ctrl,
        state,
        panel_visible,
        body_selected,
        selected_faces,
        false,
    )
}

pub fn draw_feature_manager_with_status(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    state: &mut FeatureManagerState,
    panel_visible: &mut bool,
    body_selected: bool,
    selected_faces: &[u32],
    has_active_error: bool,
) -> FeatureTreeAction {
    let mut action = FeatureTreeAction::None;
    state.hovered_plane = None;

    let tk = crate::ui::theme::active_theme_tokens();
    // Collapsed slim rail with one-click `>>` expand toggle
    if !*panel_visible {
        let rail_frame = Frame::NONE
            .fill(tk.panel_bg)
            .stroke(Stroke::new(1.0_f32, tk.border))
            .inner_margin(Margin::symmetric(2, 6));
        egui::SidePanel::left("feature_manager_collapsed")
            .resizable(false)
            .exact_width(26.0)
            .frame(rail_frame)
            .show(ctx, |ui| {
                ui.vertical_centered(|ui| {
                    if ui
                        .small_button(">>")
                        .on_hover_text("FeatureManager einblenden")
                        .clicked()
                    {
                        *panel_visible = true;
                    }
                    ui.add_space(6.0);
                    if draw_icon_chip(
                        ui,
                        CadIcon::PartRoot,
                        22.0,
                        false,
                        false,
                        true,
                        "FeatureManager einblenden",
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

    egui::SidePanel::left("feature_manager")
        .resizable(true)
        .default_width(268.0)
        .min_width(215.0)
        .max_width(420.0)
        .frame(panel_frame)
        .show(ctx, |ui| {
            // Panel Title Header + Collapse `<<` button
            ui.horizontal(|ui| {
                draw_inline_icon(ui, CadIcon::PartRoot, 15.0, None);
                ui.label(
                    RichText::new("FeatureManager")
                        .size(14.0)
                        .strong()
                        .color(tk.text_primary),
                );
                if ctrl.dirty {
                    ui.colored_label(tk.accent_primary, RichText::new("*").strong());
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .small_button("<<")
                        .on_hover_text("FeatureManager einklappen")
                        .clicked()
                    {
                        *panel_visible = false;
                    }
                });
            });
            ui.separator();

            action = draw_feature_manager_contents_with_status(
                ui,
                ctrl,
                state,
                body_selected,
                selected_faces,
                has_active_error,
            );
        });

    action
}

/// Renders the inner body of the hierarchical Hainbuch CAD FeatureManager tree inside any `egui::Ui`
/// (reused by both the standalone left panel and the unified 4-tab Manager).
#[cfg_attr(not(test), allow(dead_code))]
pub fn draw_feature_manager_contents(
    ui: &mut egui::Ui,
    ctrl: &mut DocumentController,
    state: &mut FeatureManagerState,
    body_selected: bool,
    selected_faces: &[u32],
) -> FeatureTreeAction {
    draw_feature_manager_contents_with_status(ui, ctrl, state, body_selected, selected_faces, false)
}

/// Renders the inner body of the hierarchical Hainbuch CAD FeatureManager tree with explicit
/// `has_active_error` propagation so the footer never prints a misleading green OK banner after
/// a failed action, on an empty document, or when no active 3D solid exists.
pub fn draw_feature_manager_contents_with_status(
    ui: &mut egui::Ui,
    ctrl: &mut DocumentController,
    state: &mut FeatureManagerState,
    body_selected: bool,
    selected_faces: &[u32],
    has_active_error: bool,
) -> FeatureTreeAction {
    let tk = active_theme_tokens();
    let mut action = FeatureTreeAction::None;
    state.hovered_plane = None;

    // Bauteil Root Node (inline rename on double-click or button)
    ui.horizontal(|ui| {
        draw_inline_icon(ui, CadIcon::PartRoot, 14.0, None);
        if state.renaming_part {
            let edit = ui.text_edit_singleline(&mut state.part_rename_buffer);
            edit.request_focus();
            let enter = ui.input(|i| i.key_pressed(egui::Key::Enter));
            let esc = ui.input(|i| i.key_pressed(egui::Key::Escape));
            if enter || esc || edit.lost_focus() {
                if !esc && !state.part_rename_buffer.trim().is_empty() {
                    let new_name = state.part_rename_buffer.trim().to_string();
                    if new_name != ctrl.doc.name {
                        ctrl.push_undo_labeled("Bauteil umbenennen");
                        ctrl.doc.name = new_name;
                    }
                }
                state.renaming_part = false;
            }
        } else {
            let root_lbl = ui
                .selectable_label(
                    false,
                    RichText::new(&ctrl.doc.name)
                        .strong()
                        .color(tk.text_primary),
                )
                .on_hover_text("Doppelklick zum Umbenennen des Bauteils");
            if root_lbl.double_clicked() {
                state.renaming_part = true;
                state.part_rename_buffer = ctrl.doc.name.clone();
            }
            root_lbl.context_menu(|ui| {
                if ui.button(t("Bauteil umbenennen", "Rename Part")).clicked() {
                    state.renaming_part = true;
                    state.part_rename_buffer = ctrl.doc.name.clone();
                    ui.close_menu();
                }
            });
        }
    });
    if let Some(drift) = ctrl.linked_source_drift_info() {
        let old_sha = drift
            .recorded_source_sha256
            .as_deref()
            .map(|s| &s[..s.len().min(12)])
            .unwrap_or("ungebunden");
        let live_sha = drift
            .live_source_sha256
            .as_deref()
            .map(|s| &s[..s.len().min(12)])
            .unwrap_or("nicht lesbar");
        Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.4_f32, tk.accent_primary))
            .corner_radius(egui::CornerRadius::same(4))
            .inner_margin(Margin::symmetric(6, 5))
            .show(ui, |ui| {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new("DRIFT: Verknuepfte CAD-Quelle geaendert (NOT_VERIFIED)")
                        .small()
                        .strong(),
                );
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(
                        "Material: UNBEKANNT / nicht zugeordnet — Masse nicht verifiziert",
                    )
                    .small()
                    .strong(),
                );
                ui.label(
                    RichText::new(format!("Ursache: {}", drift.reason))
                        .small()
                        .color(tk.text_primary),
                );
                ui.label(
                    RichText::new(format!("SHA-256: alt {old_sha} -> live {live_sha}"))
                        .small()
                        .color(tk.text_muted),
                );
                if let Some(live_mat) = drift.detected_live_material {
                    ui.label(
                        RichText::new(format!("Erkanntes Live-Material: {}", live_mat.name()))
                            .small()
                            .color(tk.text_primary),
                    );
                }
                if ui
                    .add(
                        egui::Button::new(
                            RichText::new("Verknüpfte Quelle bestätigen / aktualisieren")
                                .small()
                                .strong()
                                .color(Color32::WHITE),
                        )
                        .fill(tk.selection_fill),
                    )
                    .clicked()
                {
                    action = FeatureTreeAction::ConfirmLinkedSourceRefresh;
                }
            });
        ui.add_space(4.0);
    } else if ctrl.doc.has_verified_material() {
        let mass_kg = ctrl.verified_mass_kg().unwrap_or(0.0);
        ui.label(
            RichText::new(format!(
                "Werkstoff: {} ({mass_kg:.3} kg)",
                ctrl.doc.material_display_name(),
            ))
            .small()
            .color(tk.text_muted),
        );
    } else {
        ui.colored_label(
            tk.accent_primary,
            RichText::new("Material: UNBEKANNT / nicht zugeordnet — Masse nicht verifiziert")
                .small()
                .strong(),
        );
    }

    // Configurations selector (all mutations and CSV I/O routed through authoritative app.rs path)
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("Konfig:")
                .small()
                .strong()
                .color(tk.text_primary),
        );
        let active_label = ctrl
            .doc
            .active_configuration
            .as_deref()
            .unwrap_or("(Keine / Basis)");
        let cfg_names: Vec<String> = ctrl
            .doc
            .configurations
            .iter()
            .map(|c| c.name.clone())
            .collect();
        let mut chosen: Option<String> = None;
        egui::ComboBox::from_id_salt("cfg_combo_v4")
            .selected_text(active_label)
            .width(122.0)
            .show_ui(ui, |ui| {
                if cfg_names.is_empty() {
                    ui.label(
                        RichText::new("(Keine Konfigurationen)")
                            .small()
                            .color(tk.text_muted),
                    );
                } else {
                    for name in &cfg_names {
                        let sel = ctrl.doc.active_configuration.as_deref() == Some(name.as_str());
                        if ui.selectable_label(sel, name).clicked() {
                            chosen = Some(name.clone());
                        }
                    }
                }
            });
        if let Some(cname) = chosen {
            action = FeatureTreeAction::ActivateConfiguration(cname);
        }
        if ui
            .small_button("+")
            .on_hover_text("Neue Konfiguration speichern")
            .clicked()
        {
            action = FeatureTreeAction::SaveNewConfiguration;
        }
    });
    ui.horizontal(|ui| {
        if ui
            .small_button("CSV exportieren")
            .on_hover_text(
                "Konfigurationstabelle als CSV exportieren (Hainbuch CAD Design-Tabelle)",
            )
            .clicked()
        {
            action = FeatureTreeAction::ExportConfigCsv;
        }
        if ui
            .small_button("CSV importieren")
            .on_hover_text(
                "Konfigurationen & Parameter aus CSV-Tabelle off-live prüfen und importieren",
            )
            .clicked()
        {
            action = FeatureTreeAction::ImportConfigCsv;
        }
    });

    // Compact Rollback step bar
    let total = ctrl.doc.features.len();
    let current_limit = ctrl.doc.rollback_count.unwrap_or(total).min(total);
    ui.horizontal(|ui| {
        ui.label(
            RichText::new("Rollback:")
                .strong()
                .small()
                .color(tk.text_primary),
        );
        if ui
            .add_enabled(current_limit > 0, egui::Button::new("<").small())
            .on_hover_text("Ein Feature zurückrollen")
            .clicked()
        {
            let _ = apply_rollback_with_undo(ctrl, current_limit - 1);
        }
        if ui
            .add_enabled(current_limit < total, egui::Button::new(">").small())
            .on_hover_text("Ein Feature vorrollen")
            .clicked()
        {
            let _ = apply_rollback_with_undo(ctrl, current_limit + 1);
        }
        if ui
            .add_enabled(current_limit < total, egui::Button::new("Ende").small())
            .on_hover_text("Rollback-Leiste ans Ende setzen")
            .clicked()
        {
            let _ = apply_rollback_with_undo(ctrl, total);
        }
        ui.label(
            RichText::new(format!("{current_limit}/{total}"))
                .small()
                .color(if current_limit < total {
                    tk.accent_warning
                } else {
                    tk.text_muted
                }),
        );
    });

    ui.separator();

    // Precompute parent/child highlight sets & diagnostic tooltip map
    let (parents_set, children_set): (HashSet<FeatureId>, HashSet<FeatureId>) =
        if let Some(sel) = state.selected_feature {
            (
                ctrl.dag.parents_of(sel).iter().copied().collect(),
                ctrl.dag.children_of(sel).iter().copied().collect(),
            )
        } else {
            (HashSet::new(), HashSet::new())
        };

    let mut diag_map: HashMap<FeatureId, Vec<String>> = HashMap::new();
    for d in &ctrl.diagnostics {
        diag_map
            .entry(d.feature_id)
            .or_default()
            .push(d.message.clone());
    }

    // Nest sketches (2D profiles & 3D guide sketches) consumed by a 3D feature directly underneath their parent feature
    let mut nested_sketches: HashMap<FeatureId, Vec<FeatureId>> = HashMap::new();
    let mut consumed_sketch_ids: HashSet<FeatureId> = HashSet::new();
    for f in &ctrl.doc.features {
        let mut child_sids: Vec<FeatureId> = Vec::new();
        match f.kind {
            FeatureKind::ExtrudeBoss { sketch_id, .. }
            | FeatureKind::ExtrudeCut { sketch_id, .. }
            | FeatureKind::RevolveBoss { sketch_id, .. }
            | FeatureKind::RevolveCut { sketch_id, .. } => {
                child_sids.push(sketch_id);
            }
            FeatureKind::SweepProfile {
                sketch_id,
                spine_sketch_3d_id,
                ..
            } => {
                child_sids.push(sketch_id);
                if let Some(s3d) = spine_sketch_3d_id {
                    child_sids.push(s3d);
                }
            }
            FeatureKind::SweepPipe {
                spine_sketch_3d_id: Some(s3d),
                ..
            } => {
                child_sids.push(s3d);
            }
            _ => {}
        }
        for sid in child_sids {
            if !consumed_sketch_ids.contains(&sid) {
                consumed_sketch_ids.insert(sid);
                nested_sketches.entry(f.id).or_default().push(sid);
            }
        }
    }

    // Collect user reference geometry items for Bezugselemente section
    let user_ref_items: Vec<(FeatureId, String, u8, bool, String)> = ctrl
        .doc
        .features
        .iter()
        .filter_map(|f| match &f.kind {
            FeatureKind::RefPlane { visible, .. } => Some((
                f.id,
                f.name.clone(),
                0u8,
                *visible && !f.suppressed,
                "Benutzer-Referenzebene".to_string(),
            )),
            FeatureKind::RefAxis { origin, direction } => Some((
                f.id,
                f.name.clone(),
                1u8,
                !f.suppressed,
                format!(
                    "Ursprung ({:.1}, {:.1}, {:.1}) | Dir ({:.2}, {:.2}, {:.2})",
                    origin[0], origin[1], origin[2], direction[0], direction[1], direction[2]
                ),
            )),
            FeatureKind::RefPoint { position } => Some((
                f.id,
                f.name.clone(),
                2u8,
                !f.suppressed,
                format!(
                    "Punkt ({:.1}, {:.1}, {:.1}) mm",
                    position[0], position[1], position[2]
                ),
            )),
            _ => None,
        })
        .collect();

    let mut need_rebuild = false;
    let mut delete_id: Option<FeatureId> = None;
    let mut move_op: Option<(FeatureId, usize)> = None;
    let mut suppress_op: Option<(FeatureId, bool)> = None;
    let mut assign_folder_op: Option<(FeatureId, Option<String>)> = None;
    let mut new_rollback_limit: Option<usize> = None;

    // Track row rects for interactive drag-and-drop & rollback bar dragging
    let mut feature_row_rects: Vec<(usize, FeatureId, Rect)> = Vec::new();
    let pointer_pos = ui
        .ctx()
        .input(|i| i.pointer.hover_pos().or(i.pointer.interact_pos()));
    let pointer_released = ui.ctx().input(|i| i.pointer.any_released());

    egui::ScrollArea::vertical()
                .id_salt("feature_tree_scroll_v4")
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    // -----------------------------------------------------------------
                    // 1. Volumenkoerper (N)
                    // -----------------------------------------------------------------
                    let body_cnt = ctrl.mass_props.num_solids;
                    draw_icon_collapsing(
                        ui,
                        "fm_sec_bodies",
                        CadIcon::SolidBody,
                        &format!("{} ({body_cnt})", t("Volumenkörper", "Solid Bodies")),
                        body_cnt > 0,
                        |ui| {
                            if body_cnt > 0 {
                                let status_lbl = format!(
                                    "Körper 1 ({}F / {}E, {:.1} cm³)",
                                    ctrl.mass_props.num_faces,
                                    ctrl.mass_props.num_edges,
                                    ctrl.mass_props.volume_mm3 / 1000.0
                                );
                                ui.horizontal(|ui| {
                                    draw_inline_icon(ui, CadIcon::SolidBody, 14.0, None);
                                    let mass_tip = if let Some(kg) = ctrl.verified_mass_kg() {
                                        format!("{:.2} g", kg * 1000.0)
                                    } else {
                                        "nicht verifiziert (Werkstoff unbekannt)".to_string()
                                    };
                                    let resp = ui
                                        .selectable_label(body_selected, status_lbl)
                                        .on_hover_text(format!(
                                            "Volumen: {:.2} mm³ | Oberfläche: {:.1} mm² | Masse: {mass_tip}\nKlicken zum Markieren im 3D-Viewport",
                                            ctrl.mass_props.volume_mm3,
                                            ctrl.mass_props.surface_area_mm2,
                                        ));
                                    if resp.clicked() {
                                        action = FeatureTreeAction::SelectBody;
                                    }
                                });
                            } else {
                                ui.label(
                                    RichText::new(t(
                                        "(Kein aktiver Volumenkörper)",
                                        "(No active solid body)",
                                    ))
                                    .small()
                                    .color(tk.text_muted),
                                );
                            }
                        },
                    );

                    // -----------------------------------------------------------------
                    // 2. Benutzer-Bezugselemente (only shown when custom RefPlane/RefAxis/RefPoint exist;
                    //    standard planes are chosen directly in the 3D viewport / top plane-picker bar)
                    // -----------------------------------------------------------------
                    if !user_ref_items.is_empty() {
                        let ref_total = user_ref_items.len();
                        draw_icon_collapsing(
                            ui,
                            "fm_sec_refs",
                            CadIcon::RefPlane,
                            &format!("{} ({ref_total})", t("Bezugselemente", "Reference Geometry")),
                            true,
                            |ui| {
                                for (fid, rname, kind_tag, active, tip) in &user_ref_items {
                                    let is_sel = state.selected_feature == Some(*fid);
                                    let ref_icon = match kind_tag {
                                        0 => CadIcon::RefPlane,
                                        1 => CadIcon::RefAxis,
                                        _ => CadIcon::RefPoint,
                                    };
                                    let col = if !*active {
                                        tk.text_muted
                                    } else if *kind_tag == 0 {
                                        tk.accent_warning
                                    } else {
                                        tk.accent_info
                                    };
                                    ui.horizontal(|ui| {
                                        draw_inline_icon(
                                            ui,
                                            ref_icon,
                                            14.0,
                                            if *active { None } else { Some(tk.text_muted) },
                                        );
                                        let resp = ui
                                            .selectable_label(is_sel, RichText::new(rname).color(col))
                                            .on_hover_text(tip);
                                        if *kind_tag == 0 && *active && resp.hovered() {
                                            state.hovered_plane = Some(PlaneTarget::Feature(*fid));
                                        }
                                        if resp.clicked() {
                                            state.selected_feature = Some(*fid);
                                            state.multi_selected = vec![*fid];
                                            if *kind_tag == 0 && *active {
                                                action = FeatureTreeAction::SelectPlane(
                                                    PlaneTarget::Feature(*fid),
                                                );
                                            }
                                        }
                                    });
                                }
                            },
                        );
                    }

                    // -----------------------------------------------------------------
                    // 3. Ursprung (expandable with X-Achse, Y-Achse, Z-Achse)
                    // -----------------------------------------------------------------
                    draw_icon_collapsing(
                        ui,
                        "fm_sec_origin",
                        CadIcon::Origin,
                        t("Ursprung (0, 0, 0)", "Origin (0, 0, 0)"),
                        false,
                        |ui| {
                            for (lbl, col, plane, tip) in [
                                (
                                    "X-Achse (1, 0, 0)",
                                    tk.accent_primary,
                                    BasePlane::Right,
                                    "Klicken: Ansicht normal zur X-Achse (Rechts)",
                                ),
                                (
                                    "Y-Achse (0, 1, 0)",
                                    tk.accent_success,
                                    BasePlane::Top,
                                    "Klicken: Ansicht normal zur Y-Achse (Oben)",
                                ),
                                (
                                    "Z-Achse (0, 0, 1)",
                                    tk.accent_info,
                                    BasePlane::Front,
                                    "Klicken: Ansicht normal zur Z-Achse (Vorne)",
                                ),
                            ] {
                                let resp = ui
                                    .selectable_label(false, RichText::new(lbl).color(col).small())
                                    .on_hover_text(tip);
                                if resp.clicked() {
                                    action = FeatureTreeAction::AlignCameraNormalToPlane(
                                        PlaneTarget::Standard(plane),
                                    );
                                }
                            }
                        },
                    );

                    // -----------------------------------------------------------------
                    // 3B. Gewinde & Raendel (N) (Authoritative ISO/DIN Threads & Knurls + separate Heuristic Hints)
                    // -----------------------------------------------------------------
                    let (auth_threads, heuristic_hints) =
                        hainbuch_core::threads::partition_authoritative_and_heuristic_threads(
                            &ctrl.detected_threads,
                        );
                    let tk_count = auth_threads.len() + ctrl.detected_knurls.len();
                    draw_icon_collapsing(
                        ui,
                        "fm_sec_threads",
                        CadIcon::Thread,
                        &format!("{} ({tk_count})", t("Gewinde & Rändel", "Threads & Knurls")),
                        tk_count > 0 || !heuristic_hints.is_empty(),
                        |ui| {
                            if tk_count == 0 {
                                ui.label(
                                    RichText::new(t(
                                        "(Keine verifizierten Gewinde oder Rändel)",
                                        "(No verified threads or knurls)",
                                    ))
                                    .small()
                                    .color(tk.text_muted),
                                );
                            } else {
                                for t in &auth_threads {
                                    let src_tag = match t.source {
                                        ThreadDetectionSource::ExplicitFeature => "Feature",
                                        ThreadDetectionSource::Modeled3DHelix => "3D-Helix",
                                        ThreadDetectionSource::IsoCoreDrillMatch => "Kernloch",
                                        ThreadDetectionSource::IsoExternalNominalMatch => {
                                            "Außen-ISO"
                                        }
                                    };
                                    let io_tag = if t.is_internal { "Innen" } else { "Außen" };
                                    let pitch_s = format!("{:.2}", t.pitch_mm)
                                        .trim_end_matches('0')
                                        .trim_end_matches('.')
                                        .replace('.', ",");
                                    let is_sel =
                                        t.face_id != 0 && selected_faces.contains(&t.face_id);
                                    let lbl = format!(
                                        "{} x {} ({io_tag}, {src_tag})",
                                        t.designation, pitch_s
                                    );
                                    let tip = format!(
                                        "Verifiziertes Gewinde (autoritativ): {} | Nenn-Ø {:.2} mm | Steigung {:.2} mm | Kern-Ø {:.2} mm\nLänge: {:.1} mm | Fläche #{} | Konfidenz: {:.0}%\nKlicken zum Markieren im 3D-Viewport",
                                        t.designation,
                                        t.nominal_dia_mm,
                                        t.pitch_mm,
                                        t.core_dia_mm,
                                        t.length_mm,
                                        t.face_id,
                                        t.confidence * 100.0
                                    );
                                    let resp = ui
                                        .selectable_label(
                                            is_sel,
                                            RichText::new(lbl).small().color(if t.is_internal {
                                                tk.accent_info
                                            } else {
                                                tk.accent_warning
                                            }),
                                        )
                                        .on_hover_text(tip);
                                    if resp.clicked() && t.face_id != 0 {
                                        action = FeatureTreeAction::SelectFace(t.face_id);
                                    }
                                }
                                for k in &ctrl.detected_knurls {
                                    let is_sel =
                                        k.face_id != 0 && selected_faces.contains(&k.face_id);
                                    let lbl = format!("{} (Ø{:.1})", k.callout, k.diameter_mm);
                                    let tip = format!(
                                        "Rändel: {} | Ø{:.2} mm | Länge {:.1} mm | Fläche #{}",
                                        k.callout, k.diameter_mm, k.length_mm, k.face_id
                                    );
                                    let resp = ui
                                        .selectable_label(
                                            is_sel,
                                            RichText::new(lbl).small().color(tk.accent_success),
                                        )
                                        .on_hover_text(tip);
                                    if resp.clicked() && k.face_id != 0 {
                                        action = FeatureTreeAction::SelectFace(k.face_id);
                                    }
                                }
                            }
                            if !heuristic_hints.is_empty() {
                                ui.add_space(3.0);
                                ui.colored_label(
                                    tk.accent_warning,
                                    RichText::new(format!(
                                        "Heuristischer Kernloch-Hinweis (kein verifiziertes Gewinde) ({}):",
                                        heuristic_hints.len()
                                    ))
                                    .small()
                                    .strong(),
                                );
                                for h in &heuristic_hints {
                                    let pitch_s = format!("{:.2}", h.pitch_mm)
                                        .trim_end_matches('0')
                                        .trim_end_matches('.')
                                        .replace('.', ",");
                                    let is_sel =
                                        h.face_id != 0 && selected_faces.contains(&h.face_id);
                                    let lbl = format!(
                                        "Hinweis: ~{} x {} (Ø{:.2} mm, unverifiziert)",
                                        h.designation, pitch_s, h.core_dia_mm
                                    );
                                    let tip = format!(
                                        "Heuristischer Kernloch-Hinweis (kein verifiziertes Gewinde)!\nWird NICHT als Gewinde in Zeichnung (SVG/PDF/DXF), STEP AP242 oder CAM-Gewindeschneiden exportiert.\nFläche #{} | Kern-/Zylinder-Ø {:.2} mm",
                                        h.face_id, h.core_dia_mm
                                    );
                                    let resp = ui
                                        .selectable_label(
                                            is_sel,
                                            RichText::new(lbl).small().color(tk.text_muted),
                                        )
                                        .on_hover_text(tip);
                                    if resp.clicked() && h.face_id != 0 {
                                        action = FeatureTreeAction::SelectFace(h.face_id);
                                    }
                                }
                            }
                        },
                    );

                    ui.separator();

                    // -----------------------------------------------------------------
                    // 4. Parametric Feature History Tree + Interactive Rollback Bar
                    // -----------------------------------------------------------------
                    let feat_count = ctrl.doc.features.len();
                    let mut last_folder: Option<String> = None;

                    for idx in 0..feat_count {
                        if idx == current_limit {
                            draw_rollback_bar(ui, state, current_limit, total);
                        }

                        let feat_id = ctrl.doc.features[idx].id;
                        if consumed_sketch_ids.contains(&feat_id) {
                            continue;
                        }

                        let folder = ctrl.doc.features[idx].folder.clone();
                        if folder != last_folder {
                            if let Some(ref fld) = folder {
                                ui.horizontal(|ui| {
                                    draw_inline_icon(ui, CadIcon::Folder, 14.0, None);
                                    ui.label(
                                        RichText::new(fld)
                                            .small()
                                            .strong()
                                            .color(tk.text_secondary),
                                    );
                                });
                            }
                            last_folder = folder.clone();
                        }

                        let (row_act, row_rect) = draw_feature_row(
                            ui,
                            ctrl,
                            state,
                            idx,
                            feat_count,
                            current_limit,
                            false,
                            &parents_set,
                            &children_set,
                            &diag_map,
                            &mut delete_id,
                            &mut move_op,
                            &mut suppress_op,
                            &mut assign_folder_op,
                            &mut new_rollback_limit,
                        );
                        feature_row_rects.push((idx, feat_id, row_rect));
                        if !matches!(row_act, FeatureTreeAction::None) {
                            action = row_act;
                        }

                        // Render nested consumed sketch(es) indented directly beneath parent feature
                        if let Some(child_sketches) = nested_sketches.get(&feat_id) {
                            for &sk_id in child_sketches {
                                if let Some(sk_idx) =
                                    ctrl.doc.features.iter().position(|f| f.id == sk_id)
                                {
                                    let (sk_act, _) = draw_feature_row(
                                        ui,
                                        ctrl,
                                        state,
                                        sk_idx,
                                        feat_count,
                                        current_limit,
                                        true,
                                        &parents_set,
                                        &children_set,
                                        &diag_map,
                                        &mut delete_id,
                                        &mut move_op,
                                        &mut suppress_op,
                                        &mut assign_folder_op,
                                        &mut new_rollback_limit,
                                    );
                                    if !matches!(sk_act, FeatureTreeAction::None) {
                                        action = sk_act;
                                    }
                                }
                            }
                        }
                    }

                    if current_limit == total {
                        draw_rollback_bar(ui, state, current_limit, total);
                    }

                    // --- Interactive Feature Drag-and-Drop Drop-Line Indicator & Commit ---
                    if let Some(drag_id) = state.dragging_feature {
                        if let Some(ptr) = pointer_pos {
                            // Find closest row & upper/lower half
                            let mut hovered_slot: Option<(usize, bool, f32, Rect)> = None;
                            for &(r_idx, _r_id, r_rect) in &feature_row_rects {
                                if ptr.y >= r_rect.top() - 4.0 && ptr.y <= r_rect.bottom() + 4.0 {
                                    let insert_after = ptr.y > r_rect.center().y;
                                    let line_y = if insert_after {
                                        r_rect.bottom() + 1.0
                                    } else {
                                        r_rect.top() - 1.0
                                    };
                                    hovered_slot = Some((r_idx, insert_after, line_y, r_rect));
                                    break;
                                }
                            }
                            if let Some((h_idx, after, line_y, r_rect)) = hovered_slot {
                                let from_idx = ctrl
                                    .doc
                                    .features
                                    .iter()
                                    .position(|f| f.id == drag_id);
                                if let Some(fi) = from_idx {
                                    let target = compute_drag_target_index(
                                        fi,
                                        h_idx,
                                        after,
                                        feat_count,
                                    );
                                    state.drag_drop_gap = target;
                                    // Paint crisp Hainbuch CAD drop-insertion line with end caps
                                    let p_left = Pos2::new(r_rect.left(), line_y);
                                    let p_right = Pos2::new(r_rect.right(), line_y);
                                    let line_col = if target.is_some() {
                                        tk.accent_primary
                                    } else {
                                        tk.text_muted
                                    };
                                    ui.painter().line_segment(
                                        [p_left, p_right],
                                        Stroke::new(2.5_f32, line_col),
                                    );
                                    ui.painter().circle_filled(p_left, 3.0, line_col);
                                    ui.painter().circle_filled(p_right, 3.0, line_col);

                                    if pointer_released {
                                        if let Some(t_idx) = target {
                                            move_op = Some((drag_id, t_idx));
                                        }
                                    }
                                }
                            }
                            // Floating drag ghost label next to pointer
                            if let Some(df) = ctrl.doc.feature(drag_id) {
                                let label = format!("Verschieben: {}", df.name);
                                let galley = ui.painter().layout_no_wrap(
                                    label,
                                    egui::FontId::proportional(11.0),
                                    tk.text_primary,
                                );
                                let pill = Rect::from_min_size(
                                    ptr + Vec2::new(12.0, -10.0),
                                    galley.size() + Vec2::new(10.0, 4.0),
                                );
                                ui.painter().rect_filled(pill, 3.0, tk.surface_bg);
                                ui.painter().rect_stroke(
                                    pill,
                                    3.0_f32,
                                    Stroke::new(1.2_f32, tk.accent_info),
                                    egui::StrokeKind::Inside,
                                );
                                ui.painter().galley(
                                    pill.min + Vec2::new(5.0, 2.0),
                                    galley,
                                    tk.text_primary,
                                );
                            }
                        }
                        if pointer_released {
                            state.dragging_feature = None;
                            state.drag_drop_gap = None;
                        }
                    }

                    // --- Interactive Draggable Rollback Bar Tracking & Commit ---
                    if state.dragging_rollback {
                        ui.ctx().set_cursor_icon(CursorIcon::ResizeVertical);
                        if let Some(ptr) = pointer_pos {
                            // Map pointer Y to rollback limit in 0..=feat_count
                            let mut target_lim = feat_count;
                            let mut preview_y = feature_row_rects
                                .last()
                                .map(|(_, _, r)| r.bottom() + 2.0)
                                .unwrap_or(ptr.y);
                            let mut x_span = feature_row_rects
                                .first()
                                .map(|(_, _, r)| (r.left(), r.right()))
                                .unwrap_or((ui.min_rect().left(), ui.min_rect().right()));

                            for &(r_idx, _, r_rect) in &feature_row_rects {
                                x_span = (r_rect.left(), r_rect.right());
                                if ptr.y < r_rect.center().y {
                                    target_lim = r_idx;
                                    preview_y = r_rect.top() - 1.5;
                                    break;
                                }
                            }
                            state.rollback_drag_limit = Some(target_lim);
                            // Paint vivid blue/gold target preview bar
                            ui.painter().line_segment(
                                [
                                    Pos2::new(x_span.0, preview_y),
                                    Pos2::new(x_span.1, preview_y),
                                ],
                                Stroke::new(3.0_f32, CAD_GOLD),
                            );
                            ui.painter().line_segment(
                                [
                                    Pos2::new(x_span.0, preview_y + 2.5),
                                    Pos2::new(x_span.1, preview_y + 2.5),
                                ],
                                Stroke::new(1.2_f32, tk.accent_info),
                            );
                        }
                        if pointer_released {
                            if let Some(lim) = state.rollback_drag_limit.take() {
                                new_rollback_limit = Some(lim);
                            }
                            state.dragging_rollback = false;
                        }
                    }

                    // Diagnostics & honest build-status summary inside tree footer
                    if !ctrl.diagnostics.is_empty() {
                        ui.separator();
                        ui.label(
                            RichText::new(format!("[!] Diagnose ({}):", ctrl.diagnostics.len()))
                                .strong()
                                .color(tk.accent_primary),
                        );
                        for diag in &ctrl.diagnostics {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(format!("- #{}: {}", diag.feature_id, diag.message))
                                    .small(),
                            );
                        }
                    } else if has_active_error {
                        ui.separator();
                        ui.label(
                            RichText::new(
                                "[!] Letzte Aktion fehlgeschlagen — Dokument unverändert",
                            )
                            .small()
                            .strong()
                            .color(tk.accent_primary),
                        );
                    } else if ctrl.doc.features.is_empty() {
                        ui.add_space(6.0);
                        ui.label(
                            RichText::new("Bereit (leeres Dokument — noch keine Features)")
                                .small()
                                .color(tk.text_muted),
                        );
                    } else if ctrl.solid.is_none() {
                        ui.add_space(6.0);
                        ui.label(
                            RichText::new("Hinweis: Kein aktiver 3D-Volumenkörper aufgebaut")
                                .small()
                                .color(tk.accent_warning),
                        );
                    } else {
                        ui.add_space(6.0);
                        ui.label(
                            RichText::new("OK: Alle Features ohne Fehler aufgebaut")
                                .small()
                                .color(tk.accent_success),
                        );
                    }
                });

    // Apply deferred tree mutations atomically
    if let Some(lim) = new_rollback_limit {
        if apply_rollback_with_undo(ctrl, lim) {
            let shown = ctrl.doc.rollback_count.unwrap_or(total);
            action =
                FeatureTreeAction::Toast(format!("Rollback-Leiste auf {shown}/{total} gesetzt"));
        }
    }
    if let Some((fid, sup)) = suppress_op {
        let feat_label = ctrl
            .doc
            .feature(fid)
            .map(|f| f.name.clone())
            .unwrap_or_else(|| format!("#{fid}"));
        match apply_feature_suppression_with_cascade_fallback(ctrl, fid, sup) {
            Ok(cascaded) => {
                if sup {
                    if !cascaded.is_empty() {
                        action = FeatureTreeAction::Toast(format!(
                            "Feature '{feat_label}' + {} abhängige Kinder unterdrückt",
                            cascaded.len()
                        ));
                    } else {
                        action =
                            FeatureTreeAction::Toast(format!("Feature '{feat_label}' unterdrückt"));
                    }
                } else if !cascaded.is_empty() {
                    action = FeatureTreeAction::Toast(format!(
                        "Feature '{feat_label}' + {} abhängige Kinder aktiviert",
                        cascaded.len()
                    ));
                } else {
                    action = FeatureTreeAction::Toast(format!("Feature '{feat_label}' aktiviert"));
                }
            }
            Err(msg) => action = FeatureTreeAction::Toast(msg),
        }
    }
    if let Some((mid, target)) = move_op {
        match try_move_feature_with_undo(ctrl, mid, target) {
            Ok(()) => {
                action = FeatureTreeAction::Toast(format!(
                    "Feature #{mid} auf Position {} verschoben",
                    target + 1
                ));
            }
            Err(msg) => action = FeatureTreeAction::Toast(msg),
        }
    }
    if let Some((fid, fld)) = assign_folder_op {
        ctrl.push_undo_atomic();
        if let Some(f) = ctrl.doc.feature_mut(fid) {
            f.folder = fld;
        }
        ctrl.dirty = true;
    }
    if let Some(did) = delete_id {
        match ctrl.delete_feature_checked_with_undo(did) {
            Ok(()) => {
                if state.selected_feature == Some(did) {
                    state.selected_feature = None;
                }
                state.multi_selected.retain(|&x| x != did);
                need_rebuild = true;
                action = FeatureTreeAction::Toast(format!("Feature #{did} gelöscht"));
            }
            Err(msg) => action = FeatureTreeAction::Toast(msg),
        }
    }

    if need_rebuild {
        ctrl.rebuild();
    }

    action
}

/// Toggles feature suppression with 1 atomic Undo snapshot.
///
/// Primary path uses `DocumentController::set_feature_suppressed_checked_with_undo` (authoritative
/// Command Engine). When suppressing a feature fails solely because legacy downstream features
/// (e.g. Fillet/Chamfer using geometric edge signatures without explicit `tnp_edge_refs`) lose
/// referenced edges/faces, this cascade-suppresses those exact downstream dependents atomically
/// in a single Undo step after staging & verifying a clean off-live rebuild.
fn apply_feature_suppression_with_cascade_fallback(
    ctrl: &mut DocumentController,
    feat_id: FeatureId,
    suppressed: bool,
) -> Result<Vec<FeatureId>, String> {
    match ctrl.set_feature_suppressed_checked_with_undo(feat_id, suppressed) {
        Ok(cascaded) => Ok(cascaded),
        Err(first_err) => {
            if !suppressed {
                return Err(first_err);
            }
            let Some(target_idx) = ctrl.doc.features.iter().position(|f| f.id == feat_id) else {
                return Err(first_err);
            };
            let pre_suppressed: HashMap<FeatureId, bool> = ctrl
                .doc
                .features
                .iter()
                .map(|f| (f.id, f.suppressed))
                .collect();
            let mut candidate = ctrl.doc.clone();
            if candidate
                .set_feature_suppressed_checked(feat_id, true)
                .is_err()
            {
                return Err(first_err);
            }
            let deflection = ctrl.mesh_quality_preset.deflection_mm();
            let max_iters = candidate.features.len().saturating_sub(target_idx).min(16);
            let mut clean_ok = false;
            for _ in 0..=max_iters {
                let out = candidate.rebuild(deflection);
                let failing_downstream: Vec<FeatureId> = out
                    .diagnostics
                    .iter()
                    .filter(|d| d.severity == hainbuch_core::eval::Severity::Error)
                    .filter_map(|d| {
                        let idx = candidate
                            .features
                            .iter()
                            .position(|f| f.id == d.feature_id)?;
                        if idx > target_idx && !candidate.features[idx].suppressed {
                            Some(d.feature_id)
                        } else {
                            None
                        }
                    })
                    .collect();
                if failing_downstream.is_empty() {
                    let has_any_err = out
                        .diagnostics
                        .iter()
                        .any(|d| d.severity == hainbuch_core::eval::Severity::Error);
                    if !has_any_err {
                        clean_ok = true;
                    }
                    break;
                }
                let mut progressed = false;
                for dfid in failing_downstream {
                    if candidate.set_feature_suppressed_checked(dfid, true).is_ok() {
                        progressed = true;
                    }
                }
                if !progressed {
                    break;
                }
            }
            if !clean_ok {
                return Err(first_err);
            }
            let cascaded: Vec<FeatureId> = candidate
                .features
                .iter()
                .filter(|f| {
                    f.id != feat_id
                        && f.suppressed
                        && !pre_suppressed.get(&f.id).copied().unwrap_or(false)
                })
                .map(|f| f.id)
                .collect();
            let pre_snapshot = ctrl.doc.clone();
            let label = format!(
                "Feature #{feat_id} (+ {} abhängige Features) unterdrücken",
                cascaded.len()
            );
            ctrl.doc = candidate;
            ctrl.push_undo_snapshot_labeled(pre_snapshot, label);
            ctrl.record_suppression_cascade(feat_id, cascaded.clone());
            ctrl.dirty = true;
            ctrl.rebuild();
            Ok(cascaded)
        }
    }
}

/// Renders a collapsible tree section header with a crisp 14px vector `CadIcon`.
fn draw_icon_collapsing(
    ui: &mut egui::Ui,
    id_salt: &str,
    icon: CadIcon,
    title: &str,
    default_open: bool,
    add_body: impl FnOnce(&mut egui::Ui),
) {
    let tk = active_theme_tokens();
    let id = ui.make_persistent_id(id_salt);
    egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, default_open)
        .show_header(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                draw_inline_icon(ui, icon, 14.0, None);
                ui.label(RichText::new(title).strong().color(tk.text_primary));
            });
        })
        .body(add_body);
}

/// Renders the interactive Hainbuch CAD blue/gold horizontal Rollback Bar.
fn draw_rollback_bar(
    ui: &mut egui::Ui,
    state: &mut FeatureManagerState,
    current_limit: usize,
    total: usize,
) {
    let tk = active_theme_tokens();
    let w = ui.available_width().max(120.0);
    let (bar_rect, bar_resp) = ui.allocate_exact_size(Vec2::new(w, 16.0), Sense::click_and_drag());
    let hovered = bar_resp.hovered() || state.dragging_rollback;
    if hovered {
        ui.ctx().set_cursor_icon(CursorIcon::ResizeVertical);
    }
    if bar_resp.drag_started() {
        state.dragging_rollback = true;
        state.rollback_drag_limit = Some(current_limit);
    }

    let bg = if tk.mode == ThemeMode::Light {
        if state.dragging_rollback {
            Color32::from_rgb(255, 241, 194)
        } else if hovered {
            Color32::from_rgb(255, 247, 214)
        } else {
            Color32::from_rgb(252, 244, 212)
        }
    } else if state.dragging_rollback {
        Color32::from_rgb(92, 68, 22)
    } else if hovered {
        Color32::from_rgb(76, 56, 20)
    } else {
        tk.warning_bg
    };
    let bar_inner = bar_rect.shrink2(Vec2::new(0.0, 2.0));
    ui.painter().rect_filled(bar_inner, 2.0, bg);
    ui.painter().rect_stroke(
        bar_inner,
        2.0_f32,
        Stroke::new(1.0_f32, tk.accent_info),
        egui::StrokeKind::Inside,
    );
    // Bold Hainbuch CAD gold top rule
    ui.painter().line_segment(
        [bar_inner.left_top(), bar_inner.right_top()],
        Stroke::new(2.0_f32, CAD_GOLD),
    );
    ui.painter().text(
        bar_inner.center(),
        egui::Align2::CENTER_CENTER,
        format!("=== Rollback ({current_limit}/{total}) ==="),
        egui::FontId::proportional(10.0),
        tk.text_primary,
    );
    bar_resp.on_hover_text(
        "Rollback-Leiste nach oben/unten ziehen, um Features temporär zurückzurollen",
    );
}

#[allow(clippy::too_many_arguments)]
fn draw_feature_row(
    ui: &mut egui::Ui,
    ctrl: &mut DocumentController,
    state: &mut FeatureManagerState,
    idx: usize,
    feat_count: usize,
    current_limit: usize,
    indented: bool,
    parents_set: &HashSet<FeatureId>,
    children_set: &HashSet<FeatureId>,
    diag_map: &HashMap<FeatureId, Vec<String>>,
    delete_id: &mut Option<FeatureId>,
    move_op: &mut Option<(FeatureId, usize)>,
    suppress_op: &mut Option<(FeatureId, bool)>,
    assign_folder_op: &mut Option<(FeatureId, Option<String>)>,
    new_rollback_limit: &mut Option<usize>,
) -> (FeatureTreeAction, Rect) {
    let tk = active_theme_tokens();
    let mut action = FeatureTreeAction::None;
    let rolled_back = idx >= current_limit;
    let feat_id = ctrl.doc.features[idx].id;
    let feat_icon = cad_icon_for_feature(&ctrl.doc.features[idx].kind);
    let name = ctrl.doc.features[idx].name.clone();
    let suppressed = ctrl.doc.features[idx].suppressed;
    let is_sketch = matches!(
        ctrl.doc.features[idx].kind,
        FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
    );
    let is_ref_plane = matches!(ctrl.doc.features[idx].kind, FeatureKind::RefPlane { .. });
    let ref_plane_visible = match ctrl.doc.features[idx].kind {
        FeatureKind::RefPlane { visible, .. } => visible,
        _ => false,
    };
    let feat_diags = diag_map.get(&feat_id);
    let has_err = feat_diags.is_some();
    let selected =
        state.selected_feature == Some(feat_id) || state.multi_selected.contains(&feat_id);
    let is_parent = parents_set.contains(&feat_id);
    let is_child = children_set.contains(&feat_id);
    let n_parents = ctrl.dag.parents_of(feat_id).len();
    let n_children = ctrl.dag.children_of(feat_id).len();

    let row_resp = ui
        .push_id(("fm_feat_row", feat_id, indented), |ui| {
            ui.horizontal(|ui| {
                if indented {
                    ui.add_space(14.0);
                    ui.label(RichText::new("|-").small().color(tk.text_muted));
                }

                // Inline rename editor (triggered via right-click context menu or F2)
                if state.renaming_feature == Some(feat_id) {
                    let edit = ui.text_edit_singleline(&mut state.rename_buffer);
                    edit.request_focus();
                    let enter = ui.input(|i| i.key_pressed(egui::Key::Enter));
                    let esc = ui.input(|i| i.key_pressed(egui::Key::Escape));
                    if enter || esc || edit.lost_focus() {
                        if !esc && !state.rename_buffer.trim().is_empty() {
                            ctrl.push_undo_atomic();
                            if let Some(f) = ctrl.doc.feature_mut(feat_id) {
                                f.name = state.rename_buffer.trim().to_string();
                            }
                            ctrl.dirty = true;
                        }
                        state.renaming_feature = None;
                    }
                    return;
                }

                let mut sup_chk = !suppressed;
                let chk_changed = ui
                    .push_id(("fm_sup_chk", feat_id), |ui| {
                        ui.checkbox(&mut sup_chk, "")
                            .on_hover_cursor(CursorIcon::PointingHand)
                            .on_hover_text("Aktiv / Unterdrückt")
                            .changed()
                    })
                    .inner;
                if chk_changed {
                    *suppress_op = Some((feat_id, !sup_chk));
                }

                // Clear red/amber error badge before feature icon
                if has_err {
                    let badge_col = if suppressed || rolled_back {
                        tk.accent_warning
                    } else {
                        tk.accent_primary
                    };
                    ui.label(RichText::new("[!]").strong().small().color(badge_col));
                }

                // Crisp 14px vector feature icon (replaces legacy [SK]/[EX] text tags)
                let icon_tint = if suppressed || rolled_back {
                    Some(tk.disabled_text)
                } else if has_err {
                    Some(tk.accent_primary)
                } else {
                    None
                };
                draw_inline_icon(ui, feat_icon, 14.0, icon_tint);

                let mut text = RichText::new(&name);
                if suppressed || rolled_back {
                    text = text.strikethrough().color(tk.disabled_text);
                } else if has_err {
                    text = text.color(tk.accent_primary).strong();
                } else {
                    text = text.color(tk.text_primary);
                }

                let mut tooltip = if let FeatureKind::Sketch3D { ref sketch } = ctrl.doc.features[idx].kind {
                    format!(
                        "3D-Skizze #{feat_id} | {} Element(e), Länge {:.1} mm | Eltern: {n_parents} | Kinder: {n_children}\nDoppelklick: Feature/Skizze bearbeiten | Rechtsklick: Menü / Umbenennen",
                        sketch.entities.len(),
                        sketch.total_length_mm()
                    )
                } else {
                    format!(
                        "Feature #{feat_id} | Eltern: {n_parents} | Kinder: {n_children}\nDoppelklick: Feature/Skizze bearbeiten | Rechtsklick: Menü / Umbenennen"
                    )
                };
                if let Some(msgs) = feat_diags {
                    tooltip.push_str("\n\nDiagnose:");
                    for m in msgs {
                        tooltip.push_str(&format!("\n- {m}"));
                    }
                }

                let resp = ui
                    .selectable_label(selected, text)
                    .on_hover_text(tooltip);

                if is_ref_plane && !suppressed && !rolled_back && resp.hovered() {
                    state.hovered_plane = Some(PlaneTarget::Feature(feat_id));
                }

                // Dependency badges when another feature is selected
                if is_parent {
                    ui.label(RichText::new("[Eltern]").small().color(tk.accent_warning));
                } else if is_child {
                    ui.label(RichText::new("[Kind]").small().color(tk.accent_info));
                }

                if resp.double_clicked() {
                    state.selected_feature = Some(feat_id);
                    state.multi_selected = vec![feat_id];
                    if is_sketch {
                        action = FeatureTreeAction::OpenSketchEditor(feat_id);
                    } else {
                        state.edit_requested_feature = Some(feat_id);
                    }
                } else if resp.clicked() {
                    let ctrl_down = ui.input(|i| i.modifiers.command || i.modifiers.ctrl);
                    if ctrl_down {
                        if let Some(pos) = state.multi_selected.iter().position(|&x| x == feat_id) {
                            state.multi_selected.remove(pos);
                        } else {
                            state.multi_selected.push(feat_id);
                        }
                        state.selected_feature = Some(feat_id);
                    } else {
                        state.selected_feature = Some(feat_id);
                        state.multi_selected = vec![feat_id];
                    }
                    if is_ref_plane && !suppressed && !rolled_back {
                        action = FeatureTreeAction::SelectPlane(PlaneTarget::Feature(feat_id));
                    }
                }

                // F2 starts inline rename for the currently selected feature
                if selected
                    && state.selected_feature == Some(feat_id)
                    && state.renaming_feature.is_none()
                    && !state.renaming_part
                    && !ui.ctx().wants_keyboard_input()
                    && ui.input(|i| i.key_pressed(egui::Key::F2))
                {
                    state.renaming_feature = Some(feat_id);
                    state.rename_buffer = name.clone();
                }

                // Drag-and-drop start (only for top-level non-nested rows)
                if !indented && resp.drag_started() {
                    state.dragging_feature = Some(feat_id);
                }

                // Rich context menu
                resp.context_menu(|ui| {
                    ui.label(RichText::new(format!("#{feat_id} {name}")).strong());
                    ui.separator();
                    if is_sketch {
                        if ui.button("Skizze interaktiv bearbeiten").clicked() {
                            state.selected_feature = Some(feat_id);
                            action = FeatureTreeAction::OpenSketchEditor(feat_id);
                            ui.close_menu();
                        }
                        ui.horizontal(|ui| {
                            draw_inline_icon(ui, CadIcon::EditPlane, 14.0, None);
                            if ui.button("Skizzenebene ändern...").clicked() {
                                state.selected_feature = Some(feat_id);
                                action = FeatureTreeAction::EditSketchPlane(feat_id);
                                ui.close_menu();
                            }
                        });
                    }
                    if is_ref_plane && !suppressed && !rolled_back {
                        if ui.button("Neue Skizze auf dieser Ebene").clicked() {
                            action = FeatureTreeAction::NewSketchOnRefPlane(feat_id);
                            ui.close_menu();
                        }
                        if ui.button("Abhängige Versatz-Ebene...").clicked() {
                            action = FeatureTreeAction::NewOffsetPlaneFromFeature(feat_id);
                            ui.close_menu();
                        }
                        if ui.button("Ansicht normal zur Ebene").clicked() {
                            action = FeatureTreeAction::AlignCameraNormalToPlane(
                                PlaneTarget::Feature(feat_id),
                            );
                            ui.close_menu();
                        }
                        let vis_lbl = if ref_plane_visible {
                            "Ebene im 3D ausblenden"
                        } else {
                            "Ebene im 3D einblenden"
                        };
                        if ui.button(vis_lbl).clicked() {
                            ctrl.push_undo_atomic();
                            if let Some(f) = ctrl.doc.feature_mut(feat_id) {
                                if let FeatureKind::RefPlane { visible, .. } = &mut f.kind {
                                    *visible = !*visible;
                                }
                            }
                            if let Some(rp) = ctrl
                                .resolved_planes
                                .iter_mut()
                                .find(|p| p.feature_id == Some(feat_id))
                            {
                                rp.visible = !ref_plane_visible;
                            }
                            ctrl.dirty = true;
                            ui.close_menu();
                        }
                        ui.separator();
                    }
                    if ui
                        .button(t("Parameter bearbeiten", "Edit Parameters"))
                        .clicked()
                    {
                        state.selected_feature = Some(feat_id);
                        state.multi_selected = vec![feat_id];
                        state.edit_requested_feature = Some(feat_id);
                        ui.close_menu();
                    }
                    if ui.button(t("Umbenennen (F2)", "Rename (F2)")).clicked() {
                        state.renaming_feature = Some(feat_id);
                        state.rename_buffer = name.clone();
                        ui.close_menu();
                    }
                    if ui
                        .button(if suppressed {
                            t("Aktivieren", "Unsuppress")
                        } else {
                            t("Unterdrücken (mit Kindern)", "Suppress (with children)")
                        })
                        .clicked()
                    {
                        *suppress_op = Some((feat_id, !suppressed));
                        ui.close_menu();
                    }
                    if ui
                        .button(t("Rollback bis hier", "Rollback to Here"))
                        .clicked()
                    {
                        *new_rollback_limit = Some(idx + 1);
                        ui.close_menu();
                    }
                    ui.separator();
                    if idx > 0 && ui.button(t("Nach oben", "Move Up")).clicked() {
                        *move_op = Some((feat_id, idx - 1));
                        ui.close_menu();
                    }
                    if idx + 1 < feat_count && ui.button(t("Nach unten", "Move Down")).clicked() {
                        *move_op = Some((feat_id, idx + 1));
                        ui.close_menu();
                    }
                    ui.menu_button(t("Ordner zuweisen", "Assign Folder"), |ui| {
                        for preset in ["Grundkörper", "Bohrungen", "Verrundungen", "Referenzen"] {
                            if ui.button(preset).clicked() {
                                *assign_folder_op = Some((feat_id, Some(preset.to_string())));
                                ui.close_menu();
                            }
                        }
                        if ui.button(t("(Kein Ordner)", "(No Folder)")).clicked() {
                            *assign_folder_op = Some((feat_id, None));
                            ui.close_menu();
                        }
                    });
                    ui.separator();
                    if ui
                        .button(RichText::new(t("Löschen", "Delete")).color(tk.accent_primary))
                        .clicked()
                    {
                        *delete_id = Some(feat_id);
                        ui.close_menu();
                    }
                });
            })
            .response
        })
        .inner;

    if is_ref_plane && !suppressed && !rolled_back && row_resp.hovered() {
        state.hovered_plane = Some(PlaneTarget::Feature(feat_id));
    }

    if state.dragging_feature == Some(feat_id) {
        ui.painter().rect_stroke(
            row_resp.rect,
            3.0_f32,
            Stroke::new(1.2_f32, tk.accent_info),
            egui::StrokeKind::Inside,
        );
    }

    (action, row_resp.rect)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::PlaneRef;

    #[test]
    fn drag_target_index_maps_upper_and_lower_halves_cleanly() {
        // [0, 1, 2, 3]
        assert_eq!(compute_drag_target_index(0, 2, false, 4), Some(1));
        assert_eq!(compute_drag_target_index(0, 3, true, 4), Some(3));
        assert_eq!(compute_drag_target_index(3, 1, false, 4), Some(1));
        assert_eq!(compute_drag_target_index(3, 0, false, 4), Some(0));
        // Dropping right next to itself is a no-op
        assert_eq!(compute_drag_target_index(1, 1, false, 4), None);
        assert_eq!(compute_drag_target_index(1, 1, true, 4), None);
        assert_eq!(compute_drag_target_index(1, 0, true, 4), None);
    }

    #[test]
    fn rollback_limit_normalizes_end_and_steps_solid_history() {
        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let total = ctrl.doc.features.len();
        assert!(total >= 3);
        assert_eq!(ctrl.doc.rollback_count, None);

        // Roll back to first 2 features (before holes/fillets)
        assert!(apply_rollback_limit(&mut ctrl.doc, 2));
        assert_eq!(ctrl.doc.rollback_count, Some(2));
        ctrl.rebuild_no_autosave();
        let rolled_faces = ctrl.mass_props.num_faces;

        // Roll back to end -> clears rollback_count to None and restores full solid
        assert!(apply_rollback_limit(&mut ctrl.doc, total));
        assert_eq!(ctrl.doc.rollback_count, None);
        ctrl.rebuild_no_autosave();
        assert!(ctrl.mass_props.num_faces >= rolled_faces);
    }

    #[test]
    fn drag_reorder_succeeds_for_independent_features_and_blocks_dag_violation() {
        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        let rp1 = ctrl.doc.push_feature(
            "Ref1",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 40.0),
                definition: None,
                visible: true,
            },
        );
        let rp2 = ctrl.doc.push_feature(
            "Ref2",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Front, 25.0),
                definition: None,
                visible: true,
            },
        );
        ctrl.rebuild_no_autosave();

        let idx_rp1 = ctrl.doc.features.iter().position(|f| f.id == rp1).unwrap();
        let idx_rp2 = ctrl.doc.features.iter().position(|f| f.id == rp2).unwrap();
        assert_eq!(idx_rp2, idx_rp1 + 1);

        // Independent Ref2 can be dragged ahead of Ref1 -> pushes 1 undo step
        assert!(try_move_feature_with_undo(&mut ctrl, rp2, idx_rp1).is_ok());
        assert_eq!(ctrl.doc.features[idx_rp1].id, rp2);
        assert!(ctrl.undo.can_undo());

        // ExtrudeBoss depends on Sketch1 (index 0) -> moving ExtrudeBoss to 0 MUST fail without mutating
        let extrude_id = ctrl
            .doc
            .features
            .iter()
            .find(|f| matches!(f.kind, FeatureKind::ExtrudeBoss { .. }))
            .map(|f| f.id)
            .expect("sample flange has ExtrudeBoss");
        let err = try_move_feature_with_undo(&mut ctrl, extrude_id, 0);
        assert!(
            err.is_err(),
            "DAG must block moving ExtrudeBoss before its sketch"
        );
    }

    #[test]
    fn rollback_bar_drag_pushes_undo_and_marks_controller_dirty() {
        let mut ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        ctrl.dirty = false;
        assert!(!ctrl.undo.can_undo());

        assert!(apply_rollback_with_undo(&mut ctrl, 2));
        assert_eq!(ctrl.doc.rollback_count, Some(2));
        assert!(ctrl.dirty, "dragging rollback bar must mark document dirty");
        assert!(
            ctrl.undo.can_undo(),
            "dragging rollback bar must push an Undo snapshot"
        );

        assert!(ctrl.undo_step());
        assert_eq!(ctrl.doc.rollback_count, None);
    }

    #[test]
    fn feature_manager_config_controls_emit_actions_without_direct_io_or_doc_mutation() {
        fn collect_texts(out: &egui::FullOutput) -> Vec<(String, Rect)> {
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

        fn raw_screen() -> egui::RawInput {
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(600.0, 1200.0))),
                ..Default::default()
            }
        }

        fn click_at(pos: Pos2) -> egui::RawInput {
            let mut raw = raw_screen();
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
        let doc_hash_before = hainbuch_core::evidence::ContentHash::from_json(&ctrl.doc);
        let mut state = FeatureManagerState::default();
        let ctx = egui::Context::default();

        // Frame 1: layout & verify unambiguous active config label when active_configuration is None
        let mut act1 = FeatureTreeAction::None;
        let out1 = ctx.run(raw_screen(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                act1 = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        assert!(matches!(act1, FeatureTreeAction::None));
        let texts = collect_texts(&out1);
        assert!(texts.iter().any(|(t, _)| t.contains("(Keine / Basis)")));
        let plus_rect = texts.iter().find(|(t, _)| t == "+").expect("+ button").1;
        let export_rect = texts
            .iter()
            .find(|(t, _)| t == "CSV exportieren")
            .expect("export button")
            .1;
        let import_rect = texts
            .iter()
            .find(|(t, _)| t == "CSV importieren")
            .expect("import button")
            .1;

        // Clicking "+" emits SaveNewConfiguration without directly mutating doc or pushing Undo
        let mut act_save = FeatureTreeAction::None;
        let _ = ctx.run(click_at(plus_rect.center()), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                act_save = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        assert!(matches!(act_save, FeatureTreeAction::SaveNewConfiguration));
        assert!(!ctrl.undo.can_undo());
        assert_eq!(
            hainbuch_core::evidence::ContentHash::from_json(&ctrl.doc),
            doc_hash_before
        );

        // Clicking "CSV exportieren" emits ExportConfigCsv (zero direct std::fs::write)
        let mut act_exp = FeatureTreeAction::None;
        let _ = ctx.run(click_at(export_rect.center()), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                act_exp = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        assert!(matches!(act_exp, FeatureTreeAction::ExportConfigCsv));

        // Clicking "CSV importieren" emits ImportConfigCsv (zero direct std::fs::read_to_string)
        let mut act_imp = FeatureTreeAction::None;
        let _ = ctx.run(click_at(import_rect.center()), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                act_imp = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        assert!(matches!(act_imp, FeatureTreeAction::ImportConfigCsv));
        assert!(!ctrl.undo.can_undo());
        assert_eq!(
            hainbuch_core::evidence::ContentHash::from_json(&ctrl.doc),
            doc_hash_before
        );
    }

    #[test]
    fn feature_manager_footer_honestly_reflects_diagnostics_active_error_empty_missing_solid_and_ok(
    ) {
        fn collect_colored_texts(out: &egui::FullOutput) -> Vec<(String, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Color32)>) {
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
                        acc.push((ts.galley.text().to_string(), col));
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

        fn render_footer(
            ctrl: &mut DocumentController,
            has_active_error: bool,
        ) -> Vec<(String, Color32)> {
            let ctx = egui::Context::default();
            let mut state = FeatureManagerState::default();
            let mut visible = true;
            let raw = egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(600.0, 1400.0))),
                ..Default::default()
            };
            let out = ctx.run(raw, |ctx| {
                let _ = draw_feature_manager_with_status(
                    ctx,
                    ctrl,
                    &mut state,
                    &mut visible,
                    false,
                    &[],
                    has_active_error,
                );
            });
            collect_colored_texts(&out)
        }

        // 1. Valid built doc with no error -> GREEN OK
        let light = crate::ui::theme::ThemeTokens::for_mode(ThemeMode::Light);
        crate::ui::theme::set_active_theme_mode(ThemeMode::Light);
        let mut valid_ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        assert!(valid_ctrl.diagnostics.is_empty());
        assert!(valid_ctrl.solid.is_some());
        let texts_ok = render_footer(&mut valid_ctrl, false);
        assert!(
            texts_ok.iter().any(|(t, c)| {
                t == "OK: Alle Features ohne Fehler aufgebaut" && *c == light.accent_success
            }),
            "Valid built doc must render green OK: {texts_ok:?}"
        );

        // 2. Active error on valid doc -> RED warning, NEVER green OK!
        let texts_err = render_footer(&mut valid_ctrl, true);
        assert!(
            texts_err.iter().any(|(t, c)| {
                t == "[!] Letzte Aktion fehlgeschlagen — Dokument unverändert"
                    && *c == light.accent_primary
            }),
            "Active error must render red footer banner: {texts_err:?}"
        );
        assert!(
            !texts_err
                .iter()
                .any(|(t, _)| t.contains("OK: Alle Features")),
            "Active error must NEVER show green OK: {texts_err:?}"
        );

        // 3. Diagnostics present -> RED Diagnose, NEVER green OK!
        valid_ctrl
            .diagnostics
            .push(hainbuch_core::FeatureDiagnostic::error(
                1,
                hainbuch_core::DiagCode::InvalidParameter,
                "Test-Diagnosefehler",
            ));
        let texts_diag = render_footer(&mut valid_ctrl, false);
        assert!(
            texts_diag
                .iter()
                .any(|(t, c)| t.contains("[!] Diagnose (1):") && *c == light.accent_primary),
            "Diagnostics must render red Diagnose banner: {texts_diag:?}"
        );
        assert!(
            !texts_diag
                .iter()
                .any(|(t, _)| t.contains("OK: Alle Features")),
            "Diagnostics must NEVER show green OK: {texts_diag:?}"
        );

        // 4. Empty doc -> MUTED neutral ready text, NEVER green OK!
        let mut empty_ctrl = DocumentController::new(PartDocument::empty("Leeres Teil"));
        let texts_empty = render_footer(&mut empty_ctrl, false);
        assert!(
            texts_empty.iter().any(|(t, c)| {
                t == "Bereit (leeres Dokument — noch keine Features)" && *c == light.text_muted
            }),
            "Empty doc must render muted neutral footer: {texts_empty:?}"
        );
        assert!(
            !texts_empty
                .iter()
                .any(|(t, _)| t.contains("OK: Alle Features")),
            "Empty doc must NEVER show green OK: {texts_empty:?}"
        );

        // 5. Non-empty features without an active 3D solid -> AMBER notice, NEVER green OK!
        let mut no_solid_ctrl = DocumentController::new(PartDocument::sample_hainbuch_flange());
        no_solid_ctrl.solid = None;
        let texts_no_solid = render_footer(&mut no_solid_ctrl, false);
        assert!(
            texts_no_solid.iter().any(|(t, c)| {
                t == "Hinweis: Kein aktiver 3D-Volumenkörper aufgebaut"
                    && *c == light.accent_warning
            }),
            "Missing solid must render amber notice: {texts_no_solid:?}"
        );
        assert!(
            !texts_no_solid
                .iter()
                .any(|(t, _)| t.contains("OK: Alle Features")),
            "Missing solid must NEVER show green OK: {texts_no_solid:?}"
        );
    }

    #[test]
    fn feature_checkbox_click_toggles_suppressed_with_one_undo_and_double_click_requests_edit() {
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

        fn screen_input(time_s: f64) -> egui::RawInput {
            egui::RawInput {
                screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::new(420.0, 1200.0))),
                time: Some(time_s),
                ..Default::default()
            }
        }

        fn click_input(pos: Pos2, time_s: f64) -> egui::RawInput {
            let mut raw = screen_input(time_s);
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

        // Load real example document (includes non-TNP legacy Fillet/Chamfer on hub & bore!)
        let flange_path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/spannflansch_dn110.hcad");
        let doc = if flange_path.exists() {
            let raw_json = std::fs::read_to_string(&flange_path).expect("read spannflansch_dn110");
            serde_json::from_str::<PartDocument>(&raw_json).expect("parse spannflansch_dn110")
        } else {
            PartDocument::sample_hainbuch_flange()
        };
        let mut ctrl = DocumentController::new(doc);
        let mut state = FeatureManagerState::default();
        let ctx = egui::Context::default();

        // Pick a non-leaf feature (Austragen2 / ExtrudeBoss #4) AND a Sketch (#1)
        let target_extrude = ctrl
            .doc
            .features
            .iter()
            .filter(|f| matches!(f.kind, FeatureKind::ExtrudeBoss { .. }))
            .nth(1)
            .or_else(|| {
                ctrl.doc
                    .features
                    .iter()
                    .find(|f| matches!(f.kind, FeatureKind::Fillet { .. }))
            })
            .expect("target non-sketch feature")
            .clone();
        let target_sketch = ctrl
            .doc
            .features
            .iter()
            .find(|f| matches!(f.kind, FeatureKind::Sketch { .. }))
            .expect("target sketch")
            .clone();
        assert!(!target_extrude.suppressed);

        // Layout frames
        let _ = ctx.run(screen_input(0.0), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        let out_layout = ctx.run(screen_input(0.05), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        let texts = collect_texts_and_rects(&out_layout);
        let feat_label_rect = texts
            .iter()
            .find(|(t, _)| t == &target_extrude.name)
            .unwrap_or_else(|| panic!("Feature '{}' not found in {texts:?}", target_extrude.name))
            .1;

        // 1. Click directly on the checkbox immediately to the left of the icon + label!
        // Row layout: [checkbox ~18px] [gap 6px] [icon 14px] [gap 6px] [label]
        let checkbox_click_pos =
            Pos2::new(feat_label_rect.left() - 34.0, feat_label_rect.center().y);
        let undo_before = ctrl.undo_labels.len();
        let _ = ctx.run(click_input(checkbox_click_pos, 0.2), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        assert!(
            ctrl.doc
                .feature(target_extrude.id)
                .expect("feature exists")
                .suppressed,
            "Clicking feature checkbox must suppress '{}' (#{}) even with legacy downstream dependents!",
            target_extrude.name,
            target_extrude.id
        );
        assert_eq!(
            ctrl.undo_labels.len(),
            undo_before + 1,
            "Suppressing via checkbox must push exactly 1 Undo step"
        );

        // 2. Click checkbox again -> unsuppresses target feature with 1 Undo!
        let _ = ctx.run(click_input(checkbox_click_pos, 0.8), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        assert!(
            !ctrl
                .doc
                .feature(target_extrude.id)
                .expect("feature exists")
                .suppressed,
            "Second click on feature checkbox must re-enable '{}' (#{})!",
            target_extrude.name,
            target_extrude.id
        );
        assert_eq!(
            ctrl.undo_labels.len(),
            undo_before + 2,
            "Re-enabling via checkbox must push 1 Undo step"
        );

        // 3. Double-click on non-sketch feature row sets `edit_requested_feature` (NOT inline rename!)
        let _ = ctx.run(click_input(feat_label_rect.center(), 1.50), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        let _ = ctx.run(click_input(feat_label_rect.center(), 1.62), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        assert_eq!(
            state.edit_requested_feature,
            Some(target_extrude.id),
            "Double-clicking non-sketch feature must set state.edit_requested_feature"
        );
        assert_eq!(
            state.renaming_feature, None,
            "Double-clicking non-sketch feature must open edit, NOT inline rename"
        );

        // 4. Double-click on Sketch row emits FeatureTreeAction::OpenSketchEditor(sketch_id)
        let sketch_label_rect = texts
            .iter()
            .find(|(t, _)| t == &target_sketch.name)
            .unwrap_or_else(|| panic!("Sketch '{}' not found in {texts:?}", target_sketch.name))
            .1;
        let _ = ctx.run(click_input(sketch_label_rect.center(), 2.20), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        let mut sketch_act = FeatureTreeAction::None;
        let _ = ctx.run(click_input(sketch_label_rect.center(), 2.32), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                sketch_act = draw_feature_manager_contents(ui, &mut ctrl, &mut state, false, &[]);
            });
        });
        assert!(
            matches!(sketch_act, FeatureTreeAction::OpenSketchEditor(id) if id == target_sketch.id),
            "Double-clicking Sketch row must emit FeatureTreeAction::OpenSketchEditor({})",
            target_sketch.id
        );
    }

    #[test]
    fn c19c7_bug2_suppress_off_on_undo_redo_restores_children_and_exact_mass() {
        let flange_path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../examples/spannflansch_dn110.hcad");
        let raw_json = std::fs::read_to_string(&flange_path).expect("read spannflansch_dn110.hcad");
        let doc =
            serde_json::from_str::<PartDocument>(&raw_json).expect("parse spannflansch_dn110");
        let mut ctrl = DocumentController::new(doc);
        let orig_mass = ctrl.mass_grams;
        assert!(
            orig_mass > 100.0,
            "expected valid initial mass, got {orig_mass}"
        );

        // Find Basisplatte / Spannnabe (non-leaf ExtrudeBoss whose suppression cascades to Fillet/Chamfer)
        let basis_fid = ctrl
            .doc
            .features
            .iter()
            .filter(|f| matches!(f.kind, FeatureKind::ExtrudeBoss { .. }))
            .nth(1)
            .expect("Austragen2 (Spannnabe) in spannflansch_dn110.hcad")
            .id;
        let fillet_fid = ctrl
            .doc
            .features
            .iter()
            .find(|f| matches!(f.kind, FeatureKind::Fillet { .. }))
            .expect("Verrundung1")
            .id;
        let chamfer_fid = ctrl
            .doc
            .features
            .iter()
            .find(|f| matches!(f.kind, FeatureKind::Chamfer { .. }))
            .expect("Entgratfase1")
            .id;

        // 1. Suppress parent -> cascade-suppresses dependent children as 1 atomic Undo step
        let cascaded = apply_feature_suppression_with_cascade_fallback(&mut ctrl, basis_fid, true)
            .expect("suppress parent with cascade");
        assert!(ctrl.doc.feature(basis_fid).unwrap().suppressed);
        assert!(
            !cascaded.is_empty(),
            "Suppressing Austragen2 must cascade-suppress dependent children"
        );
        assert!(
            ctrl.doc.feature(fillet_fid).unwrap().suppressed
                || ctrl.doc.feature(chamfer_fid).unwrap().suppressed,
            "At least one of Fillet/Chamfer must be cascade-suppressed"
        );

        // 2. Unsuppress parent -> MUST restore cascade-suppressed children AND exact original mass!
        let _ = apply_feature_suppression_with_cascade_fallback(&mut ctrl, basis_fid, false)
            .expect("unsuppress parent");
        assert!(!ctrl.doc.feature(basis_fid).unwrap().suppressed);
        assert!(
            !ctrl.doc.feature(fillet_fid).unwrap().suppressed,
            "Re-enabling parent must restore cascade-suppressed Verrundung1 (Innenkehle)!"
        );
        assert!(
            !ctrl.doc.feature(chamfer_fid).unwrap().suppressed,
            "Re-enabling parent must restore cascade-suppressed Entgratfase1!"
        );
        assert!(
            (ctrl.mass_grams - orig_mass).abs() < 0.05,
            "Mass after re-enabling parent must match original {orig_mass:.2} g, got {:.2} g",
            ctrl.mass_grams
        );

        // 3. Undo -> returns to suppressed state; Redo -> restores ALL children AND exact mass!
        assert!(ctrl.undo_step(), "Undo must revert re-enable");
        assert!(ctrl.doc.feature(basis_fid).unwrap().suppressed);
        assert!(ctrl.redo_step(), "Redo must re-apply re-enable");
        assert!(!ctrl.doc.feature(basis_fid).unwrap().suppressed);
        assert!(
            !ctrl.doc.feature(fillet_fid).unwrap().suppressed,
            "Redo must restore Verrundung1 (Innenkehle)!"
        );
        assert!(
            !ctrl.doc.feature(chamfer_fid).unwrap().suppressed,
            "Redo must restore Entgratfase1!"
        );
        assert!(
            (ctrl.mass_grams - orig_mass).abs() < 0.05,
            "Mass after Undo->Redo must match original {orig_mass:.2} g, got {:.2} g",
            ctrl.mass_grams
        );
    }
}
