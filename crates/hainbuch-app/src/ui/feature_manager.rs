//! Hierarchical Hainbuch CAD FeatureManager (Left Panel):
//! - Collapsible & resizable panel with `<<` / `>>` toggle buttons
//! - Bauteil root (inline rename), Volumenkoerper (N), Bezugselemente (6 standard planes + RefPlane/RefAxis/RefPoint),
//!   Ursprung (X/Y/Z axes), and Parametric Feature History
//! - Interactive Drag-and-Drop feature reordering with visual drop-line & DAG check
//! - Draggable & clickable blue/gold Rollback Bar + step controls
//! - Amber/Red error badges + tooltip diagnostics, context menus, and 3D highlight sync

use crate::document::DocumentController;
use crate::ui::icons::{cad_icon_for_feature, draw_icon_chip, draw_inline_icon, CadIcon};
use crate::ui::theme::{
    CAD_AMBER, CAD_BLUE, CAD_GOLD, CAD_GREEN, CAD_MUTED, CAD_NAVY, HAINBUCH_RED, SW_BORDER,
    SW_PANEL_BG, SW_SURFACE_WHITE,
};
use crate::viewport::PlaneTarget;
use egui::{Color32, CursorIcon, Frame, Margin, Pos2, Rect, RichText, Sense, Stroke, Vec2};
use hainbuch_core::threads::ThreadDetectionSource;
use hainbuch_core::{BasePlane, FeatureId, FeatureKind, PartDocument};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Default)]
pub struct FeatureManagerState {
    pub selected_feature: Option<FeatureId>,
    pub selected_std_plane: Option<BasePlane>,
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
    NewSketchOnPlane(BasePlane),
    NewSketchOnRefPlane(FeatureId),
    NewOffsetPlaneFromBase(BasePlane),
    NewOffsetPlaneFromFeature(FeatureId),
    AlignCameraNormalToPlane(PlaneTarget),
    SelectPlane(PlaneTarget),
    OpenSketchEditor(FeatureId),
    EditSketchPlane(FeatureId),
    SelectBody,
    SelectFace(u32),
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

pub fn draw_feature_manager(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    state: &mut FeatureManagerState,
    panel_visible: &mut bool,
    body_selected: bool,
    selected_faces: &[u32],
) -> FeatureTreeAction {
    let mut action = FeatureTreeAction::None;
    state.hovered_plane = None;

    // Collapsed slim rail with one-click `>>` expand toggle
    if !*panel_visible {
        let rail_frame = Frame::NONE
            .fill(SW_PANEL_BG)
            .stroke(Stroke::new(1.0_f32, SW_BORDER))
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
        .fill(SW_PANEL_BG)
        .stroke(Stroke::new(1.0_f32, SW_BORDER))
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
                        .color(CAD_NAVY),
                );
                if ctrl.dirty {
                    ui.colored_label(HAINBUCH_RED, RichText::new("*").strong());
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

            action = draw_feature_manager_contents(ui, ctrl, state, body_selected, selected_faces);
        });

    action
}

/// Renders the inner body of the hierarchical Hainbuch CAD FeatureManager tree inside any `egui::Ui`
/// (reused by both the standalone left panel and the unified 4-tab Manager).
pub fn draw_feature_manager_contents(
    ui: &mut egui::Ui,
    ctrl: &mut DocumentController,
    state: &mut FeatureManagerState,
    body_selected: bool,
    selected_faces: &[u32],
) -> FeatureTreeAction {
    let mut action = FeatureTreeAction::None;
    state.hovered_plane = None;

    // Bauteil Root Node (inline rename on double-click or button)
    ui.horizontal(|ui| {
        draw_inline_icon(ui, CadIcon::PartRoot, 14.0, None);
        if state.renaming_part {
            let edit = ui.text_edit_singleline(&mut state.part_rename_buffer);
            if edit.gained_focus() {
                ctrl.begin_transaction("Bauteil umbenennen", None);
            }
            edit.request_focus();
            let enter = ui.input(|i| i.key_pressed(egui::Key::Enter));
            let esc = ui.input(|i| i.key_pressed(egui::Key::Escape));
            if enter || esc || edit.lost_focus() {
                if !esc && !state.part_rename_buffer.trim().is_empty() {
                    let new_name = state.part_rename_buffer.trim().to_string();
                    if new_name != ctrl.doc.name {
                        if !ctrl.in_transaction() {
                            ctrl.begin_transaction("Bauteil umbenennen", None);
                        }
                        ctrl.doc.name = new_name;
                        ctrl.mark_tx_modified_metadata();
                    }
                }
                if esc {
                    ctrl.rollback_transaction();
                } else {
                    ctrl.commit_transaction();
                }
                state.renaming_part = false;
            }
        } else {
            let root_lbl = ui
                .selectable_label(
                    false,
                    RichText::new(&ctrl.doc.name).strong().color(CAD_NAVY),
                )
                .on_hover_text("Doppelklick zum Umbenennen des Bauteils");
            if root_lbl.double_clicked() {
                state.renaming_part = true;
                state.part_rename_buffer = ctrl.doc.name.clone();
            }
            root_lbl.context_menu(|ui| {
                if ui.button("Bauteil umbenennen").clicked() {
                    state.renaming_part = true;
                    state.part_rename_buffer = ctrl.doc.name.clone();
                    ui.close_menu();
                }
            });
        }
    });
    ui.label(
        RichText::new(format!(
            "Werkstoff: {} ({:.3} kg)",
            ctrl.doc.material.name(),
            ctrl.mass_grams / 1000.0
        ))
        .small()
        .color(CAD_MUTED),
    );

    // Configurations selector
    ui.horizontal(|ui| {
        ui.label(RichText::new("Konfig:").small().strong().color(CAD_NAVY));
        let active_label = ctrl
            .doc
            .active_configuration
            .clone()
            .unwrap_or_else(|| "Standard".to_string());
        let cfg_names: Vec<String> = ctrl
            .doc
            .configurations
            .iter()
            .map(|c| c.name.clone())
            .collect();
        let mut chosen: Option<String> = None;
        egui::ComboBox::from_id_salt("cfg_combo_v4")
            .selected_text(&active_label)
            .width(122.0)
            .show_ui(ui, |ui| {
                for name in &cfg_names {
                    let sel = ctrl.doc.active_configuration.as_deref() == Some(name);
                    if ui.selectable_label(sel, name).clicked() {
                        chosen = Some(name.clone());
                    }
                }
            });
        if let Some(cname) = chosen {
            if ctrl.activate_configuration_with_undo(&cname) {
                ctrl.rebuild();
                action = FeatureTreeAction::Toast(format!("Konfiguration '{cname}' aktiviert"));
            }
        }
        if ui
            .small_button("+")
            .on_hover_text("Neue Konfiguration speichern")
            .clicked()
        {
            ctrl.push_undo_labeled("Konfiguration speichern");
            let next_n = ctrl.doc.configurations.len() + 1;
            ctrl.doc.save_configuration(format!("Konfig {next_n}"));
            action =
                FeatureTreeAction::Toast(format!("Konfiguration 'Konfig {next_n}' gespeichert"));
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
            let csv = hainbuch_core::design_table::export_configurations_csv(&ctrl.doc);
            if let Some(p) = rfd::FileDialog::new()
                .set_file_name(format!("{}_konfigurationen.csv", ctrl.doc.name))
                .add_filter("CSV-Tabelle", &["csv"])
                .save_file()
            {
                match std::fs::write(&p, csv) {
                    Ok(()) => {
                        action = FeatureTreeAction::Toast(format!(
                            "CSV-Konfigurationstabelle exportiert: {}",
                            p.display()
                        ));
                    }
                    Err(e) => {
                        action =
                            FeatureTreeAction::Toast(format!("CSV-Export fehlgeschlagen: {e}"));
                    }
                }
            }
        }
        if ui
            .small_button("CSV importieren")
            .on_hover_text("Konfigurationen & Parameter aus CSV-Tabelle importieren")
            .clicked()
        {
            if let Some(p) = rfd::FileDialog::new()
                .add_filter("CSV-Tabelle", &["csv"])
                .pick_file()
            {
                match std::fs::read_to_string(&p) {
                    Ok(csv_text) => {
                        let pre_snap = ctrl.doc.clone();
                        match hainbuch_core::design_table::import_configurations_csv(
                            &mut ctrl.doc,
                            &csv_text,
                        ) {
                            Ok(rep) => {
                                ctrl.push_undo_snapshot_labeled(
                                    pre_snap,
                                    "CSV-Konfigurationstabelle importieren",
                                );
                                ctrl.rebuild();
                                action = FeatureTreeAction::Toast(format!(
                                    "CSV importiert: {} Konfig., {} Parameter",
                                    rep.configs_imported, rep.parameters_mapped
                                ));
                            }
                            Err(e) => {
                                action = FeatureTreeAction::Toast(format!(
                                    "CSV-Import fehlgeschlagen: {e}"
                                ));
                            }
                        }
                    }
                    Err(e) => {
                        action = FeatureTreeAction::Toast(format!(
                            "CSV konnte nicht gelesen werden: {e}"
                        ));
                    }
                }
            }
        }
    });

    // Compact Rollback step bar
    let total = ctrl.doc.features.len();
    let current_limit = ctrl.doc.rollback_count.unwrap_or(total).min(total);
    ui.horizontal(|ui| {
        ui.label(RichText::new("Rollback:").strong().small().color(CAD_NAVY));
        if ui
            .add_enabled(current_limit > 0, egui::Button::new("<").small())
            .on_hover_text("Ein Feature zurueckrollen")
            .clicked()
            && apply_rollback_limit(&mut ctrl.doc, current_limit - 1)
        {
            ctrl.rebuild_no_autosave();
        }
        if ui
            .add_enabled(current_limit < total, egui::Button::new(">").small())
            .on_hover_text("Ein Feature vorrollen")
            .clicked()
            && apply_rollback_limit(&mut ctrl.doc, current_limit + 1)
        {
            ctrl.rebuild_no_autosave();
        }
        if ui
            .add_enabled(current_limit < total, egui::Button::new("Ende").small())
            .on_hover_text("Rollback-Leiste ans Ende setzen")
            .clicked()
            && apply_rollback_limit(&mut ctrl.doc, total)
        {
            ctrl.rebuild_no_autosave();
        }
        ui.label(
            RichText::new(format!("{current_limit}/{total}"))
                .small()
                .color(if current_limit < total {
                    CAD_AMBER
                } else {
                    CAD_MUTED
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
                        &format!("Volumenkoerper ({body_cnt})"),
                        body_cnt > 0,
                        |ui| {
                            if body_cnt > 0 {
                                let status_lbl = format!(
                                    "Koerper 1 ({}F / {}E, {:.1} cm³)",
                                    ctrl.mass_props.num_faces,
                                    ctrl.mass_props.num_edges,
                                    ctrl.mass_props.volume_mm3 / 1000.0
                                );
                                ui.horizontal(|ui| {
                                    draw_inline_icon(ui, CadIcon::SolidBody, 14.0, None);
                                    let resp = ui
                                        .selectable_label(body_selected, status_lbl)
                                        .on_hover_text(format!(
                                            "Volumen: {:.2} mm³ | Oberflaeche: {:.1} mm² | Masse: {:.2} g\nKlicken zum Markieren im 3D-Viewport",
                                            ctrl.mass_props.volume_mm3,
                                            ctrl.mass_props.surface_area_mm2,
                                            ctrl.mass_grams
                                        ));
                                    if resp.clicked() {
                                        action = FeatureTreeAction::SelectBody;
                                    }
                                });
                            } else {
                                ui.label(
                                    RichText::new("(Kein aktiver Volumenkoerper)")
                                        .small()
                                        .color(CAD_MUTED),
                                );
                            }
                        },
                    );

                    // -----------------------------------------------------------------
                    // 2. Bezugselemente (6 Standardebenen + RefPlanes + RefAxis + RefPoint)
                    // -----------------------------------------------------------------
                    let ref_total = 6 + user_ref_items.len();
                    draw_icon_collapsing(
                        ui,
                        "fm_sec_refs",
                        CadIcon::RefPlane,
                        &format!("Bezugselemente ({ref_total})"),
                        true,
                        |ui| {
                            for plane in BasePlane::ALL_SIX {
                                let row = ui.horizontal(|ui| {
                                    let mut vis = ctrl.doc.is_standard_plane_visible(plane);
                                    let chk_resp = ui
                                        .checkbox(&mut vis, "")
                                        .on_hover_text("Ebene im 3D-Viewport ein-/ausblenden");
                                    if chk_resp.changed() {
                                        ctrl.push_undo_atomic();
                                        ctrl.doc.set_standard_plane_visible(plane, vis);
                                        if let Some(rp) = ctrl
                                            .resolved_planes
                                            .iter_mut()
                                            .find(|p| p.base_plane == Some(plane))
                                        {
                                            rp.visible = vis;
                                        }
                                        ctrl.dirty = true;
                                    }
                                    let is_sel = state.selected_std_plane == Some(plane);
                                    let col = plane.color();
                                    let plane_col = if vis {
                                        Color32::from_rgb(
                                            (col[0] * 185.0) as u8,
                                            (col[1] * 185.0) as u8,
                                            (col[2] * 185.0) as u8,
                                        )
                                    } else {
                                        CAD_MUTED
                                    };
                                    draw_inline_icon(
                                        ui,
                                        CadIcon::RefPlane,
                                        14.0,
                                        Some(plane_col),
                                    );
                                    let lbl = RichText::new(plane.label()).color(plane_col);
                                    let resp = ui.selectable_label(is_sel, lbl);
                                    if resp.clicked() {
                                        state.selected_std_plane = Some(plane);
                                        state.selected_feature = None;
                                        action = FeatureTreeAction::SelectPlane(
                                            PlaneTarget::Standard(plane),
                                        );
                                    }
                                    resp.context_menu(|ui| {
                                        ui.label(RichText::new(plane.label()).strong());
                                        ui.separator();
                                        if ui.button("Neue Skizze auf dieser Ebene").clicked() {
                                            action = FeatureTreeAction::NewSketchOnPlane(plane);
                                            ui.close_menu();
                                        }
                                        if ui.button("Versatz-Ebene erstellen...").clicked() {
                                            action =
                                                FeatureTreeAction::NewOffsetPlaneFromBase(plane);
                                            ui.close_menu();
                                        }
                                        if ui.button("Ansicht normal zur Ebene").clicked() {
                                            action = FeatureTreeAction::AlignCameraNormalToPlane(
                                                PlaneTarget::Standard(plane),
                                            );
                                            ui.close_menu();
                                        }
                                        let toggle_lbl =
                                            if vis { "Ausblenden" } else { "Einblenden" };
                                        if ui.button(toggle_lbl).clicked() {
                                            ctrl.push_undo_atomic();
                                            ctrl.doc.set_standard_plane_visible(plane, !vis);
                                            if let Some(rp) = ctrl
                                                .resolved_planes
                                                .iter_mut()
                                                .find(|p| p.base_plane == Some(plane))
                                            {
                                                rp.visible = !vis;
                                            }
                                            ctrl.dirty = true;
                                            ui.close_menu();
                                        }
                                    });
                                    let sk_resp = draw_icon_chip(
                                        ui,
                                        CadIcon::NewSketch,
                                        18.0,
                                        false,
                                        false,
                                        true,
                                        &format!("Neue Skizze auf {}", plane.label()),
                                    );
                                    if sk_resp.clicked() {
                                        action = FeatureTreeAction::NewSketchOnPlane(plane);
                                    }
                                    if chk_resp.hovered() || resp.hovered() || sk_resp.hovered() {
                                        state.hovered_plane = Some(PlaneTarget::Standard(plane));
                                    }
                                });
                                if row.response.hovered() {
                                    state.hovered_plane = Some(PlaneTarget::Standard(plane));
                                }
                            }

                            // User RefPlanes, RefAxes, RefPoints under Bezugselemente
                            if !user_ref_items.is_empty() {
                                ui.separator();
                                for (fid, rname, kind_tag, active, tip) in &user_ref_items {
                                    let is_sel = state.selected_feature == Some(*fid);
                                    let ref_icon = match kind_tag {
                                        0 => CadIcon::RefPlane,
                                        1 => CadIcon::RefAxis,
                                        _ => CadIcon::RefPoint,
                                    };
                                    let col = if !*active {
                                        CAD_MUTED
                                    } else if *kind_tag == 0 {
                                        CAD_AMBER
                                    } else {
                                        CAD_BLUE
                                    };
                                    ui.horizontal(|ui| {
                                        draw_inline_icon(
                                            ui,
                                            ref_icon,
                                            14.0,
                                            if *active { None } else { Some(CAD_MUTED) },
                                        );
                                        let resp = ui
                                            .selectable_label(is_sel, RichText::new(rname).color(col))
                                            .on_hover_text(tip);
                                        if *kind_tag == 0 && *active && resp.hovered() {
                                            state.hovered_plane = Some(PlaneTarget::Feature(*fid));
                                        }
                                        if resp.clicked() {
                                            state.selected_std_plane = None;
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
                            }
                        },
                    );

                    // -----------------------------------------------------------------
                    // 3. Ursprung (expandable with X-Achse, Y-Achse, Z-Achse)
                    // -----------------------------------------------------------------
                    draw_icon_collapsing(
                        ui,
                        "fm_sec_origin",
                        CadIcon::Origin,
                        "Ursprung (0, 0, 0)",
                        false,
                        |ui| {
                            for (lbl, col, plane, tip) in [
                                (
                                    "X-Achse (1, 0, 0)",
                                    HAINBUCH_RED,
                                    BasePlane::Right,
                                    "Klicken: Ansicht normal zur X-Achse (Rechts)",
                                ),
                                (
                                    "Y-Achse (0, 1, 0)",
                                    CAD_GREEN,
                                    BasePlane::Top,
                                    "Klicken: Ansicht normal zur Y-Achse (Oben)",
                                ),
                                (
                                    "Z-Achse (0, 0, 1)",
                                    CAD_BLUE,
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
                    // 3B. Gewinde & Raendel (N) (Detected + Explicit ISO/DIN Threads & Knurls)
                    // -----------------------------------------------------------------
                    let tk_count = ctrl.detected_threads.len() + ctrl.detected_knurls.len();
                    draw_icon_collapsing(
                        ui,
                        "fm_sec_threads",
                        CadIcon::Thread,
                        &format!("Gewinde & Raendel ({tk_count})"),
                        tk_count > 0,
                        |ui| {
                            if tk_count == 0 {
                                ui.label(
                                    RichText::new("(Keine Gewinde oder Raendel erkannt)")
                                        .small()
                                        .color(CAD_MUTED),
                                );
                            } else {
                                for t in &ctrl.detected_threads {
                                    let src_tag = match t.source {
                                        ThreadDetectionSource::ExplicitFeature => "Feature",
                                        ThreadDetectionSource::IsoCoreDrillMatch => "Kernloch",
                                        ThreadDetectionSource::IsoExternalNominalMatch => {
                                            "Aussen-ISO"
                                        }
                                        ThreadDetectionSource::Modeled3DHelix => "3D-Helix",
                                    };
                                    let io_tag = if t.is_internal { "Innen" } else { "Aussen" };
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
                                        "Gewinde: {} | Nenn-Ø {:.2} mm | Steigung {:.2} mm | Kern-Ø {:.2} mm\nLaenge: {:.1} mm | Flaeche #{} | Konfidenz: {:.0}%\nKlicken zum Markieren im 3D-Viewport",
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
                                                CAD_BLUE
                                            } else {
                                                CAD_AMBER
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
                                        "Raendel: {} | Ø{:.2} mm | Laenge {:.1} mm | Flaeche #{}",
                                        k.callout, k.diameter_mm, k.length_mm, k.face_id
                                    );
                                    let resp = ui
                                        .selectable_label(
                                            is_sel,
                                            RichText::new(lbl).small().color(CAD_GREEN),
                                        )
                                        .on_hover_text(tip);
                                    if resp.clicked() && k.face_id != 0 {
                                        action = FeatureTreeAction::SelectFace(k.face_id);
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
                                            .color(Color32::from_rgb(70, 82, 102)),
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
                                        HAINBUCH_RED
                                    } else {
                                        CAD_MUTED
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
                                    CAD_NAVY,
                                );
                                let pill = Rect::from_min_size(
                                    ptr + Vec2::new(12.0, -10.0),
                                    galley.size() + Vec2::new(10.0, 4.0),
                                );
                                ui.painter().rect_filled(pill, 3.0, SW_SURFACE_WHITE);
                                ui.painter().rect_stroke(
                                    pill,
                                    3.0_f32,
                                    Stroke::new(1.2_f32, CAD_BLUE),
                                    egui::StrokeKind::Inside,
                                );
                                ui.painter().galley(
                                    pill.min + Vec2::new(5.0, 2.0),
                                    galley,
                                    CAD_NAVY,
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
                                Stroke::new(1.2_f32, CAD_BLUE),
                            );
                        }
                        if pointer_released {
                            if let Some(lim) = state.rollback_drag_limit.take() {
                                new_rollback_limit = Some(lim);
                            }
                            state.dragging_rollback = false;
                        }
                    }

                    // Diagnostics summary inside tree footer
                    if !ctrl.diagnostics.is_empty() {
                        ui.separator();
                        ui.label(
                            RichText::new(format!("[!] Diagnose ({}):", ctrl.diagnostics.len()))
                                .strong()
                                .color(HAINBUCH_RED),
                        );
                        for diag in &ctrl.diagnostics {
                            ui.colored_label(
                                HAINBUCH_RED,
                                RichText::new(format!("- #{}: {}", diag.feature_id, diag.message))
                                    .small(),
                            );
                        }
                    } else {
                        ui.add_space(6.0);
                        ui.label(
                            RichText::new("OK: Alle Features ohne Fehler aufgebaut")
                                .small()
                                .color(CAD_GREEN),
                        );
                    }
                });

    // Apply deferred tree mutations atomically
    if let Some(lim) = new_rollback_limit {
        if apply_rollback_limit(&mut ctrl.doc, lim) {
            ctrl.rebuild_no_autosave();
            let shown = ctrl.doc.rollback_count.unwrap_or(total);
            action =
                FeatureTreeAction::Toast(format!("Rollback-Leiste auf {shown}/{total} gesetzt"));
        }
    }
    if let Some((fid, sup)) = suppress_op {
        match ctrl.set_feature_suppressed_checked_with_undo(fid, sup) {
            Ok(cascaded) => {
                if !cascaded.is_empty() {
                    action = FeatureTreeAction::Toast(format!(
                        "Feature #{fid} + {} abhaengige Kinder unterdrueckt",
                        cascaded.len()
                    ));
                }
                need_rebuild = true;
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
                action = FeatureTreeAction::Toast(format!("Feature #{did} geloescht"));
            }
            Err(msg) => action = FeatureTreeAction::Toast(msg),
        }
    }

    if need_rebuild {
        ctrl.rebuild();
    }

    action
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
    let id = ui.make_persistent_id(id_salt);
    egui::collapsing_header::CollapsingState::load_with_default_open(ui.ctx(), id, default_open)
        .show_header(ui, |ui| {
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 4.0;
                draw_inline_icon(ui, icon, 14.0, None);
                ui.label(RichText::new(title).strong().color(CAD_NAVY));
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

    let bg = if state.dragging_rollback {
        Color32::from_rgb(255, 241, 194)
    } else if hovered {
        Color32::from_rgb(255, 247, 214)
    } else {
        Color32::from_rgb(252, 244, 212)
    };
    let bar_inner = bar_rect.shrink2(Vec2::new(0.0, 2.0));
    ui.painter().rect_filled(bar_inner, 2.0, bg);
    ui.painter().rect_stroke(
        bar_inner,
        2.0_f32,
        Stroke::new(1.0_f32, CAD_BLUE),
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
        CAD_NAVY,
    );
    bar_resp.on_hover_text(
        "Rollback-Leiste nach oben/unten ziehen, um Features temporaer zurueckzurollen",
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
        .horizontal(|ui| {
            if indented {
                ui.add_space(14.0);
                ui.label(RichText::new("|-").small().color(CAD_MUTED));
            }

            // Inline rename editor on double-click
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
            if ui
                .checkbox(&mut sup_chk, "")
                .on_hover_text("Aktiv / Unterdrueckt")
                .changed()
            {
                *suppress_op = Some((feat_id, !sup_chk));
            }

            // Clear red/amber error badge before feature icon
            if has_err {
                let badge_col = if suppressed || rolled_back {
                    CAD_AMBER
                } else {
                    HAINBUCH_RED
                };
                ui.label(RichText::new("[!]").strong().small().color(badge_col));
            }

            // Crisp 14px vector feature icon (replaces legacy [SK]/[EX] text tags)
            let icon_tint = if suppressed || rolled_back {
                Some(Color32::from_gray(155))
            } else if has_err {
                Some(HAINBUCH_RED)
            } else {
                None
            };
            draw_inline_icon(ui, feat_icon, 14.0, icon_tint);

            let mut text = RichText::new(&name);
            if suppressed || rolled_back {
                text = text.strikethrough().color(Color32::from_gray(145));
            } else if has_err {
                text = text.color(HAINBUCH_RED).strong();
            } else {
                text = text.color(CAD_NAVY);
            }

            let mut tooltip = if let FeatureKind::Sketch3D { ref sketch } = ctrl.doc.features[idx].kind {
                format!(
                    "3D-Skizze #{feat_id} | {} Element(e), Laenge {:.1} mm | Eltern: {n_parents} | Kinder: {n_children}\nKlick: Im PropertyManager bearbeiten | Rechtsklick: Menue",
                    sketch.entities.len(),
                    sketch.total_length_mm()
                )
            } else {
                format!(
                    "Feature #{feat_id} | Eltern: {n_parents} | Kinder: {n_children}\nDoppelklick: Umbenennen/Skizze | Ziehen: Sortieren | Rechtsklick: Menue"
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
                ui.label(RichText::new("[Eltern]").small().color(CAD_AMBER));
            } else if is_child {
                ui.label(RichText::new("[Kind]").small().color(CAD_BLUE));
            }

            if resp.double_clicked() {
                if is_sketch {
                    state.selected_feature = Some(feat_id);
                    action = FeatureTreeAction::OpenSketchEditor(feat_id);
                } else {
                    state.renaming_feature = Some(feat_id);
                    state.rename_buffer = name.clone();
                }
            } else if resp.clicked() {
                state.selected_std_plane = None;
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
                        if ui.button("Skizzenebene aendern...").clicked() {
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
                    if ui.button("Abhaengige Versatz-Ebene...").clicked() {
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
                if ui.button("Parameter bearbeiten").clicked() {
                    state.selected_feature = Some(feat_id);
                    ui.close_menu();
                }
                if ui.button("Umbenennen").clicked() {
                    state.renaming_feature = Some(feat_id);
                    state.rename_buffer = name.clone();
                    ui.close_menu();
                }
                if ui
                    .button(if suppressed {
                        "Aktivieren"
                    } else {
                        "Unterdruecken (mit Kindern)"
                    })
                    .clicked()
                {
                    *suppress_op = Some((feat_id, !suppressed));
                    ui.close_menu();
                }
                if ui.button("Rollback bis hier").clicked() {
                    *new_rollback_limit = Some(idx + 1);
                    ui.close_menu();
                }
                ui.separator();
                if idx > 0 && ui.button("Nach oben").clicked() {
                    *move_op = Some((feat_id, idx - 1));
                    ui.close_menu();
                }
                if idx + 1 < feat_count && ui.button("Nach unten").clicked() {
                    *move_op = Some((feat_id, idx + 1));
                    ui.close_menu();
                }
                ui.menu_button("Ordner zuweisen", |ui| {
                    for preset in ["Grundkoerper", "Bohrungen", "Verrundungen", "Referenzen"] {
                        if ui.button(preset).clicked() {
                            *assign_folder_op = Some((feat_id, Some(preset.to_string())));
                            ui.close_menu();
                        }
                    }
                    if ui.button("(Kein Ordner)").clicked() {
                        *assign_folder_op = Some((feat_id, None));
                        ui.close_menu();
                    }
                });
                ui.separator();
                if ui
                    .button(RichText::new("Loeschen").color(HAINBUCH_RED))
                    .clicked()
                {
                    *delete_id = Some(feat_id);
                    ui.close_menu();
                }
            });
        })
        .response;

    if is_ref_plane && !suppressed && !rolled_back && row_resp.hovered() {
        state.hovered_plane = Some(PlaneTarget::Feature(feat_id));
    }

    if state.dragging_feature == Some(feat_id) {
        ui.painter().rect_stroke(
            row_resp.rect,
            3.0_f32,
            Stroke::new(1.2_f32, CAD_BLUE),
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
}
