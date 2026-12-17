//! Global Parameters & Equations Manager Workspace.

use crate::ui::theme::{CAD_GREEN, CAD_MUTED, HAINBUCH_RED};
use egui::RichText;
use hainbuch_core::{FeatureId, PartDocument};
use std::collections::HashMap;

pub struct ParametersWorkspaceState {
    pub new_param_name: String,
    pub new_param_expr: String,
    pub new_param_comment: String,
    pub bind_field: String,
    pub bind_expr: String,
}

impl Default for ParametersWorkspaceState {
    fn default() -> Self {
        Self {
            new_param_name: "Neue_Groesse".into(),
            new_param_expr: "Flansch_D * 0.5".into(),
            new_param_comment: String::new(),
            bind_field: "depth_mm".into(),
            bind_expr: "Flansch_H".into(),
        }
    }
}

pub fn ui_parameters(
    state: &mut ParametersWorkspaceState,
    ui: &mut egui::Ui,
    doc: &mut PartDocument,
    resolved: &HashMap<String, f64>,
    selected_feature: Option<FeatureId>,
) -> bool {
    let mut changed = false;
    ui.heading(RichText::new("Globale Parameter & Gleichungen").color(HAINBUCH_RED));
    ui.label(
        RichText::new(
            "Unterstuetzt +, -, *, /, ^, Klammern, pi, sin, cos, tan, sqrt, abs, min, max mit Zyklenpruefung.",
        )
        .small()
        .color(CAD_MUTED),
    );
    ui.separator();

    let mut remove_idx: Option<usize> = None;
    egui::Grid::new("params_grid_v3")
        .striped(true)
        .min_col_width(80.0)
        .show(ui, |ui| {
            ui.strong("Name");
            ui.strong("Gleichung");
            ui.strong("Wert");
            ui.strong("Kommentar");
            ui.strong("");
            ui.end_row();

            for (i, p) in doc.parameters.iter_mut().enumerate() {
                ui.label(RichText::new(&p.name).strong());
                if ui.text_edit_singleline(&mut p.expr).lost_focus() {
                    changed = true;
                }
                if let Some(val) = resolved.get(&p.name) {
                    ui.colored_label(CAD_GREEN, format!("{val:.3} {}", p.unit));
                } else {
                    ui.colored_label(HAINBUCH_RED, "Fehler");
                }
                ui.label(&p.comment);
                if ui.small_button("X").clicked() {
                    remove_idx = Some(i);
                }
                ui.end_row();
            }
        });
    if let Some(i) = remove_idx {
        doc.parameters.remove(i);
        changed = true;
    }

    ui.add_space(6.0);
    ui.horizontal(|ui| {
        ui.label("Neu:");
        ui.add(egui::TextEdit::singleline(&mut state.new_param_name).desired_width(110.0));
        ui.label("=");
        ui.add(egui::TextEdit::singleline(&mut state.new_param_expr).desired_width(140.0));
        ui.add(
            egui::TextEdit::singleline(&mut state.new_param_comment)
                .hint_text("Kommentar")
                .desired_width(130.0),
        );
        if ui.button("+ Parameter").clicked() && !state.new_param_name.trim().is_empty() {
            doc.set_parameter(
                state.new_param_name.trim(),
                state.new_param_expr.trim(),
                "mm",
                state.new_param_comment.trim(),
            );
            changed = true;
        }
    });

    ui.separator();
    ui.strong("Feature-Bindungen (Parameter -> Feature-Feld)");
    if let Some(fid) = selected_feature {
        ui.horizontal(|ui| {
            ui.label(format!("Feature #{fid} Feld:"));
            egui::ComboBox::from_id_salt("bind_field_cb_v3")
                .selected_text(&state.bind_field)
                .show_ui(ui, |ui| {
                    for f in [
                        "depth_mm",
                        "radius_mm",
                        "distance_mm",
                        "dist1_mm",
                        "dist2_mm",
                        "diameter_mm",
                        "bolt_circle_dia_mm",
                        "hole_dia_mm",
                        "thickness_mm",
                        "angle_deg",
                        "offset_mm",
                        "height_mm",
                    ] {
                        ui.selectable_value(&mut state.bind_field, f.to_string(), f);
                    }
                });
            ui.label("=");
            ui.add(egui::TextEdit::singleline(&mut state.bind_expr).desired_width(140.0));
            if ui.button("Binden").clicked() {
                doc.bind_parameter(fid, state.bind_field.clone(), state.bind_expr.trim());
                changed = true;
            }
        });
    } else {
        ui.label(
            RichText::new(
                "Waehle links ein Feature aus, um eines seiner Felder an eine Gleichung zu binden.",
            )
            .small()
            .color(CAD_MUTED),
        );
    }

    let mut del_bind: Option<usize> = None;
    for (i, b) in doc.parameter_bindings.iter().enumerate() {
        ui.horizontal(|ui| {
            ui.label(format!(
                "Feature #{} . {} = {}",
                b.feature_id, b.field, b.expr
            ));
            if ui.small_button("X").clicked() {
                del_bind = Some(i);
            }
        });
    }
    if let Some(i) = del_bind {
        doc.parameter_bindings.remove(i);
        changed = true;
    }
    changed
}
