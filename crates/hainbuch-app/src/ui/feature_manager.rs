//! Hierarchical SOLIDWORKS-style FeatureManager (Left Panel):
//! - Reference Geometry, Solid Bodies folder, Feature Folders, nested Sketches under parent Features
//! - Drag-and-drop feature reordering with DAG validation
//! - Ctrl+Multi-select, Double-click inline rename, rich Context Menu
//! - Visual Parent / Child dependency badges when a feature is selected

use crate::document::DocumentController;
use crate::ui::theme::{CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_MUTED, HAINBUCH_RED};
use crate::viewport::PlaneTarget;
use egui::{Color32, RichText};
use hainbuch_core::{BasePlane, FeatureId, FeatureKind};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Default)]
pub struct FeatureManagerState {
    pub selected_feature: Option<FeatureId>,
    pub selected_std_plane: Option<BasePlane>,
    pub hovered_plane: Option<PlaneTarget>,
    pub multi_selected: Vec<FeatureId>,
    pub renaming_feature: Option<FeatureId>,
    pub rename_buffer: String,
    pub dragging_feature: Option<FeatureId>,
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
    SelectBody,
    Toast(String),
}

pub fn draw_feature_manager(
    ctx: &egui::Context,
    ctrl: &mut DocumentController,
    state: &mut FeatureManagerState,
) -> FeatureTreeAction {
    let mut action = FeatureTreeAction::None;
    state.hovered_plane = None;

    egui::SidePanel::left("feature_manager")
        .resizable(true)
        .default_width(255.0)
        .min_width(215.0)
        .max_width(400.0)
        .show(ctx, |ui| {
            // Header + Dirty marker
            ui.horizontal(|ui| {
                ui.heading(RichText::new("FeatureManager").size(15.0).strong());
                if ctrl.dirty {
                    ui.colored_label(HAINBUCH_RED, RichText::new("* Geaendert").small().strong());
                }
            });
            ui.horizontal(|ui| {
                ui.label("Teil:");
                let name_edit = ui.text_edit_singleline(&mut ctrl.doc.name);
                if name_edit.gained_focus() {
                    ctrl.begin_transaction("Teil umbenennen", None);
                }
                if name_edit.changed() {
                    if !ctrl.in_transaction() {
                        ctrl.begin_transaction("Teil umbenennen", None);
                    }
                    ctrl.mark_tx_modified_metadata();
                }
                if name_edit.lost_focus() {
                    ctrl.commit_transaction();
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
            ui.separator();

            // Configurations selector
            ui.horizontal(|ui| {
                ui.label(RichText::new("Konfig:").small().strong());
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
                egui::ComboBox::from_id_salt("cfg_combo_v3")
                    .selected_text(&active_label)
                    .width(120.0)
                    .show_ui(ui, |ui| {
                        for name in &cfg_names {
                            let sel = ctrl.doc.active_configuration.as_deref() == Some(name);
                            if ui.selectable_label(sel, name).clicked() {
                                chosen = Some(name.clone());
                            }
                        }
                    });
                if let Some(cname) = chosen {
                    ctrl.push_undo_atomic();
                    if ctrl.doc.activate_configuration(&cname) {
                        ctrl.rebuild();
                        action = FeatureTreeAction::Toast(format!("Konfiguration '{cname}' aktiviert"));
                    }
                }
                if ui.small_button("+ Konfig").clicked() {
                    ctrl.push_undo_atomic();
                    let next_n = ctrl.doc.configurations.len() + 1;
                    ctrl.doc.save_configuration(format!("Konfig {next_n}"));
                    action = FeatureTreeAction::Toast(format!("Konfiguration 'Konfig {next_n}' gespeichert"));
                }
            });

            // Rollback bar controls
            let total = ctrl.doc.features.len();
            let current_limit = ctrl.doc.rollback_count.unwrap_or(total).min(total);
            ui.horizontal(|ui| {
                ui.label(RichText::new("Rollback:").strong().small());
                if ui
                    .add_enabled(current_limit > 0, egui::Button::new("Zurueck").small())
                    .on_hover_text("Ein Feature zurueckrollen")
                    .clicked()
                {
                    ctrl.doc.rollback_count = Some(current_limit - 1);
                    ctrl.rebuild_no_autosave();
                }
                if ui
                    .add_enabled(current_limit < total, egui::Button::new("Vor").small())
                    .on_hover_text("Ein Feature vorrollen")
                    .clicked()
                {
                    let next = current_limit + 1;
                    ctrl.doc.rollback_count = if next >= total { None } else { Some(next) };
                    ctrl.rebuild_no_autosave();
                }
                if ui
                    .add_enabled(current_limit < total, egui::Button::new("Ende").small())
                    .clicked()
                {
                    ctrl.doc.rollback_count = None;
                    ctrl.rebuild_no_autosave();
                }
                ui.label(RichText::new(format!("{current_limit}/{total}")).small().color(CAD_MUTED));
            });

            ui.separator();

            // Precompute parent/child highlight sets for currently selected feature
            let (parents_set, children_set): (HashSet<FeatureId>, HashSet<FeatureId>) =
                if let Some(sel) = state.selected_feature {
                    (
                        ctrl.dag.parents_of(sel).iter().copied().collect(),
                        ctrl.dag.children_of(sel).iter().copied().collect(),
                    )
                } else {
                    (HashSet::new(), HashSet::new())
                };

            // Map sketches consumed by a 3D feature so we can nest them hierarchically (SolidWorks style)
            let mut nested_sketches: HashMap<FeatureId, Vec<FeatureId>> = HashMap::new();
            let mut consumed_sketch_ids: HashSet<FeatureId> = HashSet::new();
            for f in &ctrl.doc.features {
                let sk_opt = match f.kind {
                    FeatureKind::ExtrudeBoss { sketch_id, .. }
                    | FeatureKind::ExtrudeCut { sketch_id, .. }
                    | FeatureKind::RevolveBoss { sketch_id, .. }
                    | FeatureKind::RevolveCut { sketch_id, .. }
                    | FeatureKind::SweepProfile { sketch_id, .. } => Some(sketch_id),
                    _ => None,
                };
                if let Some(sid) = sk_opt {
                    if !consumed_sketch_ids.contains(&sid) {
                        consumed_sketch_ids.insert(sid);
                        nested_sketches.entry(f.id).or_default().push(sid);
                    }
                }
            }

            let mut need_rebuild = false;
            let mut delete_id: Option<FeatureId> = None;
            let mut move_op: Option<(FeatureId, usize)> = None;
            let mut suppress_op: Option<(FeatureId, bool)> = None;
            let mut assign_folder_op: Option<(FeatureId, Option<String>)> = None;

            egui::ScrollArea::vertical()
                .id_salt("feature_tree_scroll_v3")
                .auto_shrink([false, false])
                .show(ui, |ui| {
                    // 1. Solid Bodies Folder
                    let body_cnt = ctrl.mass_props.num_solids;
                    egui::CollapsingHeader::new(
                        RichText::new(format!("[B] Volumenkoerper ({body_cnt})")).strong(),
                    )
                    .default_open(false)
                    .show(ui, |ui| {
                        if body_cnt > 0 {
                            if ui
                                .selectable_label(
                                    false,
                                    format!(
                                        "  Koerper 1 ({}F / {}E · {:.1} cm³)",
                                        ctrl.mass_props.num_faces,
                                        ctrl.mass_props.num_edges,
                                        ctrl.mass_props.volume_mm3 / 1000.0
                                    ),
                                )
                                .clicked()
                            {
                                action = FeatureTreeAction::SelectBody;
                            }
                        } else {
                            ui.label(RichText::new("  (Kein Volumenkoerper)").small().color(CAD_MUTED));
                        }
                    });

                    // 2. Reference Geometry Folder (all 6 standard planes with visibility, selection & context menu)
                    egui::CollapsingHeader::new(RichText::new("[E] Referenzgeometrie (6)").strong())
                        .default_open(true)
                        .show(ui, |ui| {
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
                                    let lbl = RichText::new(plane.label()).color(if vis {
                                        Color32::from_rgb(
                                            (col[0] * 195.0) as u8,
                                            (col[1] * 195.0) as u8,
                                            (col[2] * 195.0) as u8,
                                        )
                                    } else {
                                        CAD_MUTED
                                    });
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
                                    let sk_resp = ui
                                        .small_button("+Sk")
                                        .on_hover_text(format!("Neue Skizze auf {}", plane.label()));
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
                        });

                    ui.separator();

                    // 3. Hierarchical Feature Tree
                    let feat_count = ctrl.doc.features.len();
                    let mut last_folder: Option<String> = None;

                    for idx in 0..feat_count {
                        if idx == current_limit {
                            ui.colored_label(
                                CAD_AMBER,
                                "-------- Rollback-Leiste --------",
                            );
                        }

                        let feat_id = ctrl.doc.features[idx].id;
                        // Skip sketches that are rendered nested under their consuming parent feature
                        if consumed_sketch_ids.contains(&feat_id) {
                            continue;
                        }

                        // Optional visual folder header separator when folder changes
                        let folder = ctrl.doc.features[idx].folder.clone();
                        if folder != last_folder {
                            if let Some(ref fld) = folder {
                                ui.label(
                                    RichText::new(format!("[Ordner] {fld}"))
                                        .small()
                                        .strong()
                                        .color(Color32::from_rgb(70, 82, 102)),
                                );
                            }
                            last_folder = folder.clone();
                        }

                        let row_act = draw_feature_row(
                            ui,
                            ctrl,
                            state,
                            idx,
                            feat_count,
                            current_limit,
                            false,
                            &parents_set,
                            &children_set,
                            &mut delete_id,
                            &mut move_op,
                            &mut suppress_op,
                            &mut assign_folder_op,
                        );
                        if !matches!(row_act, FeatureTreeAction::None) {
                            action = row_act;
                        }

                        // Render nested consumed sketch(es) indented directly beneath parent feature
                        if let Some(child_sketches) = nested_sketches.get(&feat_id) {
                            for &sk_id in child_sketches {
                                if let Some(sk_idx) =
                                    ctrl.doc.features.iter().position(|f| f.id == sk_id)
                                {
                                    let sk_act = draw_feature_row(
                                        ui,
                                        ctrl,
                                        state,
                                        sk_idx,
                                        feat_count,
                                        current_limit,
                                        true,
                                        &parents_set,
                                        &children_set,
                                        &mut delete_id,
                                        &mut move_op,
                                        &mut suppress_op,
                                        &mut assign_folder_op,
                                    );
                                    if !matches!(sk_act, FeatureTreeAction::None) {
                                        action = sk_act;
                                    }
                                }
                            }
                        }
                    }

                    if current_limit == total {
                        ui.colored_label(CAD_AMBER, "-------- Rollback-Leiste --------");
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
            if let Some((fid, sup)) = suppress_op {
                ctrl.push_undo_atomic();
                match ctrl.doc.set_feature_suppressed_checked(fid, sup) {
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
                ctrl.push_undo_atomic();
                match ctrl.doc.move_feature_checked(mid, target) {
                    Ok(()) => {
                        need_rebuild = true;
                        action = FeatureTreeAction::Toast(format!("Feature #{mid} verschoben"));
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
                ctrl.push_undo_atomic();
                match ctrl.doc.delete_feature_checked(did) {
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
        });

    action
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
    delete_id: &mut Option<FeatureId>,
    move_op: &mut Option<(FeatureId, usize)>,
    suppress_op: &mut Option<(FeatureId, bool)>,
    assign_folder_op: &mut Option<(FeatureId, Option<String>)>,
) -> FeatureTreeAction {
    let mut action = FeatureTreeAction::None;
    let rolled_back = idx >= current_limit;
    let feat_id = ctrl.doc.features[idx].id;
    let icon = ctrl.doc.features[idx].icon();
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
    let has_err = ctrl.diagnostics.iter().any(|d| d.feature_id == feat_id);
    let selected = state.selected_feature == Some(feat_id) || state.multi_selected.contains(&feat_id);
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
                if enter || edit.lost_focus() {
                    if !esc && !state.rename_buffer.trim().is_empty() {
                        ctrl.push_undo_atomic();
                        if let Some(f) = ctrl.doc.feature_mut(feat_id) {
                            f.name = state.rename_buffer.trim().to_string();
                        }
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

            let status_prefix = if has_err { "[!] " } else { "" };
            let mut text = RichText::new(format!("{status_prefix}{icon} {name}"));
            if suppressed || rolled_back {
                text = text.strikethrough().color(Color32::from_gray(145));
            } else if has_err {
                text = text.color(HAINBUCH_RED).strong();
            }

            let resp = ui
                .selectable_label(selected, text)
                .on_hover_text(format!(
                    "Feature #{feat_id} | Eltern: {n_parents} | Kinder: {n_children}\nDoppelklick: Umbenennen | Ziehen: Sortieren | Rechtsklick: Menue"
                ));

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

            // Drag-and-drop reordering
            if resp.drag_started() {
                state.dragging_feature = Some(feat_id);
            }
            if state.dragging_feature.is_some()
                && resp.hovered()
                && ui.input(|i| i.pointer.any_released())
            {
                if let Some(drag_id) = state.dragging_feature.take() {
                    if drag_id != feat_id {
                        *move_op = Some((drag_id, idx));
                    }
                }
            }

            // Rich context menu
            resp.context_menu(|ui| {
                ui.label(RichText::new(format!("#{feat_id} {name}")).strong());
                ui.separator();
                if is_sketch && ui.button("Skizze interaktiv bearbeiten").clicked() {
                    state.selected_feature = Some(feat_id);
                    action = FeatureTreeAction::OpenSketchEditor(feat_id);
                    ui.close_menu();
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
                    .button(if suppressed { "Aktivieren" } else { "Unterdruecken (mit Kindern)" })
                    .clicked()
                {
                    *suppress_op = Some((feat_id, !suppressed));
                    ui.close_menu();
                }
                if ui.button("Rollback bis hier").clicked() {
                    ctrl.doc.rollback_count = Some(idx + 1);
                    ctrl.rebuild_no_autosave();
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
            egui::Stroke::new(1.2_f32, CAD_BLUE),
            egui::StrokeKind::Inside,
        );
    }

    action
}
