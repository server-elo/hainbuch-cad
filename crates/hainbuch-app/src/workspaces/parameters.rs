//! Global Parameters & Equations Manager Workspace.
//!
//! All edits are strictly transactional: `ui_parameters` takes `&PartDocument` (immutable) and
//! buffers keystrokes in `ParametersWorkspaceState::expr_drafts`. Mutations only occur after
//! upfront dry-run validation (syntax, unknown symbols, cycles, division by zero, non-finite
//! results, and feature-binding/rebuild validity) via [`validate_and_stage_parameter_action`].

use crate::ui::theme::active_theme_tokens;
use egui::{CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::eval::Severity;
use hainbuch_core::{
    eval_expression, resolve_parameters, FeatureDiagnostic, FeatureId, PartDocument,
};
use std::collections::{HashMap, HashSet};

/// Atomic transactional action emitted by the Parameters workspace.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ParameterAction {
    None,
    CommitExpr {
        name: String,
        new_expr: String,
    },
    AddParameter {
        name: String,
        expr: String,
        unit: String,
        comment: String,
    },
    DeleteParameter {
        name: String,
    },
    BindParameter {
        feature_id: FeatureId,
        field: String,
        expr: String,
    },
    UnbindParameter {
        feature_id: FeatureId,
        field: String,
    },
}

/// Validated, pre-staged parameter transaction ready to commit atomically onto `DocumentController`.
#[derive(Debug, Clone)]
pub struct ValidatedParameterCommit {
    pub staged_doc: PartDocument,
    pub undo_label: String,
    pub toast_de: String,
    pub clear_new_param_comment: bool,
}

pub struct ParametersWorkspaceState {
    pub new_param_name: String,
    pub new_param_expr: String,
    pub new_param_comment: String,
    pub bind_field: String,
    pub bind_expr: String,
    /// Per-parameter draft expression strings (never mutates `doc.parameters` live per keystroke).
    pub expr_drafts: HashMap<String, String>,
    /// Name of the parameter currently focused for multi-frame editing.
    pub active_edit_param: Option<String>,
    /// Inline error banner shown when an invalid/cyclic/broken parameter action is rejected.
    pub last_error: Option<String>,
    /// Parameter name associated with the latest rejected expression edit (for visual highlighting).
    pub error_param: Option<String>,
    synced_doc_name: String,
    synced_committed_exprs: HashMap<String, String>,
}

impl Default for ParametersWorkspaceState {
    fn default() -> Self {
        Self {
            new_param_name: "Neue_Groesse".into(),
            new_param_expr: "Flansch_D * 0.5".into(),
            new_param_comment: String::new(),
            bind_field: "depth_mm".into(),
            bind_expr: "Flansch_H".into(),
            expr_drafts: HashMap::new(),
            active_edit_param: None,
            last_error: None,
            error_param: None,
            synced_doc_name: String::new(),
            synced_committed_exprs: HashMap::new(),
        }
    }
}

impl ParametersWorkspaceState {
    /// Clears all document-scoped drafts, focus tracking, and inline validation errors.
    pub fn clear_session_state(&mut self) {
        self.expr_drafts.clear();
        self.active_edit_param = None;
        self.last_error = None;
        self.error_param = None;
        self.synced_doc_name.clear();
        self.synced_committed_exprs.clear();
    }

    /// Synchronizes draft buffers whenever the committed document changes (e.g. after commit,
    /// Undo/Redo, document switch, or Optimizer parameter apply), while preserving active in-flight
    /// typing drafts across frames when the committed document has not changed.
    pub fn sync_from_doc(&mut self, doc: &PartDocument) {
        let mut doc_changed = self.synced_doc_name != doc.name
            || self.synced_committed_exprs.len() != doc.parameters.len();
        if !doc_changed {
            for p in &doc.parameters {
                if self.synced_committed_exprs.get(&p.name) != Some(&p.expr) {
                    doc_changed = true;
                    break;
                }
            }
        }
        if doc_changed {
            self.expr_drafts.clear();
            for p in &doc.parameters {
                self.expr_drafts.insert(p.name.clone(), p.expr.clone());
            }
            self.synced_committed_exprs = doc
                .parameters
                .iter()
                .map(|p| (p.name.clone(), p.expr.clone()))
                .collect();
            self.synced_doc_name = doc.name.clone();
            self.active_edit_param = None;
            self.error_param = None;
            self.last_error = None;
        } else {
            self.expr_drafts
                .retain(|k, _| doc.parameters.iter().any(|p| p.name == *k));
            for p in &doc.parameters {
                self.expr_drafts
                    .entry(p.name.clone())
                    .or_insert_with(|| p.expr.clone());
            }
            if let Some(ref active) = self.active_edit_param {
                if !doc.parameters.iter().any(|p| p.name == *active) {
                    self.active_edit_param = None;
                }
            }
        }
    }

    /// Reverts a single parameter's draft buffer back to its committed expression in `doc`.
    pub fn reset_draft_to_committed(&mut self, doc: &PartDocument, name: &str) {
        if let Some(p) = doc.parameters.iter().find(|p| p.name == name) {
            self.expr_drafts.insert(p.name.clone(), p.expr.clone());
        } else {
            self.expr_drafts.remove(name);
        }
        if self.active_edit_param.as_deref() == Some(name) {
            self.active_edit_param = None;
        }
        if self.error_param.as_deref() == Some(name) {
            self.error_param = None;
            self.last_error = None;
        }
    }

    pub fn record_validation_error(&mut self, param_name: Option<String>, msg: String) {
        self.error_param = param_name;
        self.last_error = Some(msg);
    }

    pub fn clear_error(&mut self) {
        self.error_param = None;
        self.last_error = None;
    }
}

fn is_valid_param_name(name: &str) -> Result<(), String> {
    if name.is_empty() {
        return Err("Parametername darf nicht leer sein.".into());
    }
    let mut chars = name.chars();
    let Some(first) = chars.next() else {
        return Err("Parametername darf nicht leer sein.".into());
    };
    if !(first.is_ascii_alphabetic() || first == '_') {
        return Err(format!(
            "Ungueltiger Parametername '{name}' (muss mit Buchstabe oder '_' beginnen)."
        ));
    }
    if !chars.all(|c| c.is_ascii_alphanumeric() || c == '_') {
        return Err(format!(
            "Ungueltiger Parametername '{name}' (nur ASCII-Buchstaben, Ziffern und '_' erlaubt)."
        ));
    }
    let lower = name.to_ascii_lowercase();
    if matches!(
        lower.as_str(),
        "pi" | "sin" | "cos" | "tan" | "sqrt" | "abs" | "floor" | "ceil" | "round" | "min" | "max"
    ) {
        return Err(format!(
            "Parametername '{name}' ist eine reservierte mathematische Konstante/Funktion."
        ));
    }
    Ok(())
}

fn error_diag_key(d: &FeatureDiagnostic) -> (FeatureId, String, String) {
    (d.feature_id, format!("{:?}", d.code), d.message.clone())
}

fn validate_staged_doc(
    dry: &PartDocument,
    existing_diagnostics: &[FeatureDiagnostic],
    existing_geometry_stale: bool,
    deflection_mm: f64,
    checked_binding_feature: Option<FeatureId>,
) -> Result<(), String> {
    let (resolved, param_errs) = resolve_parameters(&dry.parameters);
    if !param_errs.is_empty() {
        let joined: Vec<String> = param_errs
            .iter()
            .map(|(pname, err)| format!("'{pname}': {err}"))
            .collect();
        return Err(format!(
            "Ungueltige Parametergleichung ({})",
            joined.join("; ")
        ));
    }
    for (pname, val) in &resolved {
        if !val.is_finite() {
            return Err(format!(
                "Parameter '{pname}' liefert einen nicht-endlichen Wert ({val})."
            ));
        }
    }
    for b in &dry.parameter_bindings {
        match eval_expression(&b.expr, &resolved) {
            Ok(val) if val.is_finite() => {}
            Ok(val) => {
                return Err(format!(
                    "Feature-Bindung #{} . {} = '{}' liefert nicht-endlichen Wert ({val}).",
                    b.feature_id, b.field, b.expr
                ));
            }
            Err(e) => {
                return Err(format!(
                    "Feature-Bindung #{} . {} = '{}' ist ungueltig: {e}",
                    b.feature_id, b.field, b.expr
                ));
            }
        }
    }

    // Dry-run rebuild check on the cloned document to catch invalid bound feature fields
    // (e.g. binding `thickness_mm` onto an ExtrudeBoss) or geometry-breaking parameter values
    // (e.g. negative/zero depth) BEFORE mutating the live document or pushing Undo history.
    if !dry.features.is_empty() {
        let dry_out = dry.rebuild(deflection_mm);
        if let Some(target_fid) = checked_binding_feature {
            if let Some(err_diag) = dry_out
                .diagnostics
                .iter()
                .find(|d| d.severity == Severity::Error && d.feature_id == target_fid)
            {
                return Err(format!(
                    "Ungueltige Feature-Bindung auf Feature #{target_fid}: {}",
                    err_diag.message
                ));
            }
            if dry_out.blocked_feature_ids.contains(&target_fid) {
                return Err(format!(
                    "Feature-Bindung blockiert Feature #{target_fid} im Rebuild."
                ));
            }
        }

        let existing_err_keys: HashSet<(FeatureId, String, String)> = existing_diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .map(error_diag_key)
            .collect();
        let new_errors: Vec<&FeatureDiagnostic> = dry_out
            .diagnostics
            .iter()
            .filter(|d| {
                d.severity == Severity::Error && !existing_err_keys.contains(&error_diag_key(d))
            })
            .collect();
        if !new_errors.is_empty() {
            let summary: Vec<String> = new_errors
                .iter()
                .take(3)
                .map(|d| d.message.clone())
                .collect();
            return Err(format!(
                "Rebuild-Validierung fehlgeschlagen: {}",
                summary.join(" | ")
            ));
        }
        if !existing_geometry_stale && dry_out.geometry_stale {
            return Err(
                "Aenderung wuerde die 3D-Geometrie ungueltig/blockiert machen (abgelehnt).".into(),
            );
        }
    }
    Ok(())
}

/// Validates a [`ParameterAction`] against a dry-run clone of `doc` without mutating `doc`.
/// Returns `Ok(None)` for clean no-ops (ZERO undo entry, ZERO rebuild), `Ok(Some(commit))` for
/// valid atomic commits, or `Err(reason)` if any syntax/cycle/symbol/div-zero/binding/rebuild error
/// occurs (leaving `doc`, `UndoHistory`, geometry, and selection 100% untouched).
pub fn validate_and_stage_parameter_action(
    doc: &PartDocument,
    existing_diagnostics: &[FeatureDiagnostic],
    existing_geometry_stale: bool,
    deflection_mm: f64,
    action: &ParameterAction,
) -> Result<Option<ValidatedParameterCommit>, String> {
    match action {
        ParameterAction::None => Ok(None),
        ParameterAction::CommitExpr { name, new_expr } => {
            let Some(existing) = doc.parameters.iter().find(|p| p.name == *name) else {
                return Err(format!("Parameter '{name}' existiert nicht im Dokument."));
            };
            let trimmed = new_expr.trim();
            if trimmed == existing.expr.trim() {
                return Ok(None);
            }
            if trimmed.is_empty() {
                return Err(format!(
                    "Gleichung fuer Parameter '{name}' darf nicht leer sein."
                ));
            }
            let mut dry = doc.clone();
            dry.set_parameter(
                name.clone(),
                trimmed,
                existing.unit.clone(),
                existing.comment.clone(),
            );
            validate_staged_doc(
                &dry,
                existing_diagnostics,
                existing_geometry_stale,
                deflection_mm,
                None,
            )?;
            Ok(Some(ValidatedParameterCommit {
                staged_doc: dry,
                undo_label: format!("Parameter {name} = {trimmed}"),
                toast_de: format!("Parameter '{name}' aktualisiert: {trimmed}"),
                clear_new_param_comment: false,
            }))
        }
        ParameterAction::AddParameter {
            name,
            expr,
            unit,
            comment,
        } => {
            let name = name.trim();
            let expr = expr.trim();
            let unit = if unit.trim().is_empty() {
                "mm"
            } else {
                unit.trim()
            };
            let comment = comment.trim();
            is_valid_param_name(name)?;
            if doc.parameters.iter().any(|p| p.name == name) {
                return Err(format!(
                    "Parameter '{name}' existiert bereits (bitte direkt in der Tabelle bearbeiten)."
                ));
            }
            if expr.is_empty() {
                return Err(format!(
                    "Gleichung fuer neuen Parameter '{name}' darf nicht leer sein."
                ));
            }
            let mut dry = doc.clone();
            dry.set_parameter(name, expr, unit, comment);
            validate_staged_doc(
                &dry,
                existing_diagnostics,
                existing_geometry_stale,
                deflection_mm,
                None,
            )?;
            Ok(Some(ValidatedParameterCommit {
                staged_doc: dry,
                undo_label: format!("Parameter hinzufuegen: {name}"),
                toast_de: format!("Parameter '{name} = {expr}' hinzugefuegt"),
                clear_new_param_comment: true,
            }))
        }
        ParameterAction::DeleteParameter { name } => {
            if !doc.parameters.iter().any(|p| p.name == *name) {
                return Err(format!("Parameter '{name}' existiert nicht."));
            }
            let mut dry = doc.clone();
            dry.parameters.retain(|p| p.name != *name);
            let (resolved, param_errs) = resolve_parameters(&dry.parameters);
            if !param_errs.is_empty() {
                let deps: Vec<String> = param_errs
                    .iter()
                    .map(|(pname, _)| format!("Parameter '{pname}'"))
                    .collect();
                return Err(format!(
                    "Parameter '{name}' wird noch verwendet von {} und kann nicht geloescht werden.",
                    deps.join(", ")
                ));
            }
            for b in &dry.parameter_bindings {
                if let Err(e) = eval_expression(&b.expr, &resolved) {
                    return Err(format!(
                        "Parameter '{name}' wird noch verwendet in Feature #{} . {} = '{}' ({e}).",
                        b.feature_id, b.field, b.expr
                    ));
                }
            }
            validate_staged_doc(
                &dry,
                existing_diagnostics,
                existing_geometry_stale,
                deflection_mm,
                None,
            )?;
            Ok(Some(ValidatedParameterCommit {
                staged_doc: dry,
                undo_label: format!("Parameter loeschen: {name}"),
                toast_de: format!("Parameter '{name}' geloescht"),
                clear_new_param_comment: false,
            }))
        }
        ParameterAction::BindParameter {
            feature_id,
            field,
            expr,
        } => {
            let field = field.trim();
            let expr = expr.trim();
            if field.is_empty() {
                return Err("Feature-Feld fuer Bindung darf nicht leer sein.".into());
            }
            if expr.is_empty() {
                return Err("Gleichung fuer Feature-Bindung darf nicht leer sein.".into());
            }
            if !doc.features.iter().any(|f| f.id == *feature_id) {
                return Err(format!("Ziel-Feature #{feature_id} existiert nicht."));
            }
            if doc
                .parameter_bindings
                .iter()
                .any(|b| b.feature_id == *feature_id && b.field == field && b.expr.trim() == expr)
            {
                return Ok(None);
            }
            let mut dry = doc.clone();
            dry.bind_parameter(*feature_id, field, expr);
            validate_staged_doc(
                &dry,
                existing_diagnostics,
                existing_geometry_stale,
                deflection_mm,
                Some(*feature_id),
            )?;
            Ok(Some(ValidatedParameterCommit {
                staged_doc: dry,
                undo_label: format!("Bindung Feature #{feature_id}.{field} = {expr}"),
                toast_de: format!("Feature #{feature_id} . {field} an '{expr}' gebunden"),
                clear_new_param_comment: false,
            }))
        }
        ParameterAction::UnbindParameter { feature_id, field } => {
            let exists = doc
                .parameter_bindings
                .iter()
                .any(|b| b.feature_id == *feature_id && b.field == *field);
            if !exists {
                return Ok(None);
            }
            let mut dry = doc.clone();
            dry.parameter_bindings
                .retain(|b| !(b.feature_id == *feature_id && b.field == *field));
            validate_staged_doc(
                &dry,
                existing_diagnostics,
                existing_geometry_stale,
                deflection_mm,
                None,
            )?;
            Ok(Some(ValidatedParameterCommit {
                staged_doc: dry,
                undo_label: format!("Bindung loesen: Feature #{feature_id}.{field}"),
                toast_de: format!("Bindung Feature #{feature_id} . {field} geloest"),
                clear_new_param_comment: false,
            }))
        }
    }
}

pub fn ui_parameters(
    state: &mut ParametersWorkspaceState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    resolved: &HashMap<String, f64>,
    selected_feature: Option<FeatureId>,
) -> ParameterAction {
    state.sync_from_doc(doc);

    // Capture Enter/Escape BEFORE TextEdit widgets run (singleline TextEdit may consume them).
    let esc_pressed = ui.input(|i| i.key_pressed(egui::Key::Escape));
    let enter_pressed = ui.input(|i| i.key_pressed(egui::Key::Enter));

    let mut explicit_action: Option<ParameterAction> = None;
    let mut pending_commit: Option<(String, String)> = None;
    let mut revert_param: Option<String> = None;

    let tk = active_theme_tokens();
    ui.heading(RichText::new("Globale Parameter & Gleichungen").color(tk.accent_primary));
    ui.label(
        RichText::new(
            "Unterstuetzt +, -, *, /, ^, Klammern, pi, sin, cos, tan, sqrt, abs, min, max mit Zyklenpruefung. Enter/Fokusverlust uebernimmt atomar; Esc verwirft Entwurf.",
        )
        .small()
        .color(tk.text_muted),
    );

    if let Some(ref err_msg) = state.last_error {
        ui.add_space(4.0);
        Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.2_f32, tk.accent_primary))
            .corner_radius(CornerRadius::same(4))
            .inner_margin(Margin::symmetric(8, 6))
            .show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(format!("Validierungsfehler: {err_msg}")).strong(),
                    );
                    if let Some(ref ep) = state.error_param {
                        if ui.small_button("Entwurf verwerfen").clicked() {
                            revert_param = Some(ep.clone());
                        }
                    }
                });
            });
    }
    ui.separator();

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

            for p in &doc.parameters {
                ui.label(RichText::new(&p.name).strong());
                let is_err_row = state.error_param.as_deref() == Some(p.name.as_str());
                let draft = state
                    .expr_drafts
                    .entry(p.name.clone())
                    .or_insert_with(|| p.expr.clone());

                let mut te = egui::TextEdit::singleline(draft)
                    .id_salt(("param_expr_edit", p.name.as_str()))
                    .desired_width(150.0);
                if is_err_row {
                    te = te.text_color(tk.accent_primary);
                }
                let resp = ui.add(te);

                if resp.gained_focus() {
                    state.active_edit_param = Some(p.name.clone());
                }

                if (resp.has_focus() || resp.lost_focus()) && esc_pressed {
                    *draft = p.expr.clone();
                    if resp.has_focus() {
                        ui.memory_mut(|m| m.surrender_focus(resp.id));
                    }
                    if state.active_edit_param.as_deref() == Some(p.name.as_str()) {
                        state.active_edit_param = None;
                    }
                    if is_err_row {
                        state.error_param = None;
                        state.last_error = None;
                    }
                } else if resp.lost_focus() || (resp.has_focus() && enter_pressed) {
                    if resp.has_focus() {
                        ui.memory_mut(|m| m.surrender_focus(resp.id));
                    }
                    if state.active_edit_param.as_deref() == Some(p.name.as_str()) {
                        state.active_edit_param = None;
                    }
                    let trimmed = draft.trim().to_string();
                    if trimmed == p.expr.trim() {
                        // Clean no-op focus/blur: normalize whitespace only, emit ZERO undo/rebuild.
                        *draft = p.expr.clone();
                        if is_err_row {
                            state.error_param = None;
                            state.last_error = None;
                        }
                    } else {
                        pending_commit = Some((p.name.clone(), trimmed));
                    }
                }

                let draft_differs = draft.trim() != p.expr.trim();
                if is_err_row {
                    ui.colored_label(tk.accent_primary, "Ungueltig");
                } else if let Some(val) = resolved.get(&p.name) {
                    if draft_differs {
                        ui.colored_label(
                            tk.accent_warning,
                            format!("{val:.3} {} (Entwurf)", p.unit),
                        );
                    } else {
                        ui.colored_label(tk.accent_success, format!("{val:.3} {}", p.unit));
                    }
                } else {
                    ui.colored_label(tk.accent_primary, "Fehler");
                }

                ui.label(&p.comment);
                ui.push_id(("del_param_btn", p.name.as_str()), |ui| {
                    if ui.small_button("X").clicked() {
                        explicit_action = Some(ParameterAction::DeleteParameter {
                            name: p.name.clone(),
                        });
                    }
                });
                ui.end_row();
            }
        });

    if let Some(rp) = revert_param {
        state.reset_draft_to_committed(doc, &rp);
    }

    ui.add_space(6.0);
    ui.horizontal(|ui| {
        ui.label("Neu:");
        ui.add(
            egui::TextEdit::singleline(&mut state.new_param_name)
                .id_salt("new_param_name_edit")
                .desired_width(110.0),
        );
        ui.label("=");
        ui.add(
            egui::TextEdit::singleline(&mut state.new_param_expr)
                .id_salt("new_param_expr_edit")
                .desired_width(140.0),
        );
        ui.add(
            egui::TextEdit::singleline(&mut state.new_param_comment)
                .id_salt("new_param_comment_edit")
                .hint_text("Kommentar")
                .desired_width(130.0),
        );
        if ui.button("+ Parameter").clicked() {
            explicit_action = Some(ParameterAction::AddParameter {
                name: state.new_param_name.clone(),
                expr: state.new_param_expr.clone(),
                unit: "mm".into(),
                comment: state.new_param_comment.clone(),
            });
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
            ui.add(
                egui::TextEdit::singleline(&mut state.bind_expr)
                    .id_salt("bind_param_expr_edit")
                    .desired_width(140.0),
            );
            if ui.button("Binden").clicked() {
                explicit_action = Some(ParameterAction::BindParameter {
                    feature_id: fid,
                    field: state.bind_field.clone(),
                    expr: state.bind_expr.clone(),
                });
            }
        });
    } else {
        ui.label(
            RichText::new(
                "Waehle links ein Feature aus, um eines seiner Felder an eine Gleichung zu binden.",
            )
            .small()
            .color(tk.text_muted),
        );
    }

    for b in &doc.parameter_bindings {
        ui.horizontal(|ui| {
            ui.label(format!(
                "Feature #{} . {} = {}",
                b.feature_id, b.field, b.expr
            ));
            ui.push_id(("del_bind_btn", b.feature_id, b.field.as_str()), |ui| {
                if ui.small_button("X").clicked() {
                    explicit_action = Some(ParameterAction::UnbindParameter {
                        feature_id: b.feature_id,
                        field: b.field.clone(),
                    });
                }
            });
        });
    }

    if let Some(act) = explicit_action {
        act
    } else if let Some((name, new_expr)) = pending_commit {
        ParameterAction::CommitExpr { name, new_expr }
    } else {
        ParameterAction::None
    }
}
