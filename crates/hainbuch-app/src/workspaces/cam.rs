//! Interactive CAM / CNC Workspace:
//! - Interactive Stock Allowance & Fixture Clamping Box (`FixtureBox`) editor
//! - Toolpath Operations Tree, Tool Library overview & 3D Interactive Toolpath Preview
//! - Continuous Swept-Capsule Cutter/Holder/Fixture Safety Diagnostics + Unverified Draft Guard

use crate::ui::theme::{active_theme_tokens, ThemeMode};
use crate::viewport::OrbitCamera;
use crate::workspaces::sanitize_ui_text;
use egui::{Color32, FontId, Pos2, RichText, Sense, Stroke, Vec2};
use glam::Vec4;
use hainbuch_core::cam::{
    compute_cam_build_identity, generate_cam_program_with_identity, mark_cam_result_cancelled,
    validate_cam_export_safety, CamBuildIdentity, CamConfig, CamExportSafetyVerdict,
    CamExportStatus, CamResult, FixtureBox, PostProcessor,
};
use hainbuch_core::PartDocument;
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use std::path::PathBuf;

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub enum CamUiAction {
    #[default]
    None,
    ExportGcode,
    Open3DOverlay,
}

#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct CamUiOutcome {
    pub cfg_mutated: bool,
    pub generated: bool,
    pub cancelled: bool,
    pub action: CamUiAction,
}

pub struct CamWorkspaceState {
    pub cam_cfg: CamConfig,
    pub cam_out: Option<CamResult>,
    pub cam_draft_ack: bool,
    pub preview_camera: OrbitCamera,
    pub show_3d_toolpath: bool,
    pub overlay_revision: u64,
    pub last_live_identity: Option<CamBuildIdentity>,
    pub last_export_verdict: Option<CamExportSafetyVerdict>,
    pub last_export_error: Option<String>,
    pub last_export_path: Option<PathBuf>,
    pub last_export_bytes: Option<usize>,
}

impl Default for CamWorkspaceState {
    fn default() -> Self {
        let mut cam = OrbitCamera::default();
        cam.distance = 220.0;
        Self {
            cam_cfg: CamConfig::default(),
            cam_out: None,
            cam_draft_ack: false,
            preview_camera: cam,
            show_3d_toolpath: false,
            overlay_revision: 0,
            last_live_identity: None,
            last_export_verdict: None,
            last_export_error: None,
            last_export_path: None,
            last_export_bytes: None,
        }
    }
}

impl CamWorkspaceState {
    pub fn clear_results(&mut self) {
        self.cam_out = None;
        self.cam_draft_ack = false;
        self.show_3d_toolpath = false;
        self.last_export_verdict = None;
        self.last_export_error = None;
        self.last_export_path = None;
        self.last_export_bytes = None;
        self.overlay_revision = self.overlay_revision.wrapping_add(1);
    }

    /// Evaluates live fail-closed CAM export safety & identity freshness on Frame 0.
    ///
    /// Whenever the active model, geometry B-Rep SHA-256, CAM setup/config, material, document
    /// revision, or cancellation state drifts, `last_export_verdict` flips immediately to a
    /// blocking status (`BlockedStaleOrMissing` / `BlockedCancelled` / collision / stock / modal)
    /// and clears `cam_draft_ack` so stale acknowledgement can never leak into export.
    pub fn sync_freshness(
        &mut self,
        live_identity: Option<&CamBuildIdentity>,
    ) -> Option<CamExportSafetyVerdict> {
        self.last_live_identity = live_identity.cloned();
        let Some(ref cam) = self.cam_out else {
            self.last_export_verdict = None;
            return None;
        };
        let verdict = match live_identity {
            Some(expected) => validate_cam_export_safety(cam, Some(expected)),
            None => CamExportSafetyVerdict {
                export_allowed: false,
                status: CamExportStatus::BlockedStaleOrMissing,
                blocking_reasons: vec![
                    "Kein gueltiger aktueller 3D-Volumenkoerper (Geometrie fehlt oder ist veraltet) - NC-Export blockiert."
                        .to_string(),
                ],
                disclaimer: cam.safety.disclaimer.clone(),
            },
        };
        if !verdict.is_safe_to_export() {
            self.cam_draft_ack = false;
        }
        self.last_export_verdict = Some(verdict.clone());
        Some(verdict)
    }

    /// Marks the currently loaded CAM result as cancelled (`BlockedCancelled`), resetting
    /// draft confirmation so every downstream NC export gate blocks fail-closed.
    pub fn mark_cancelled(&mut self, reason: impl Into<String>) {
        if let Some(ref mut cam) = self.cam_out {
            mark_cam_result_cancelled(cam, reason);
        }
        self.cam_draft_ack = false;
        self.last_export_error = None;
        let live_id = self.last_live_identity.clone();
        let _ = self.sync_freshness(live_id.as_ref());
    }

    /// Returns `true` iff the currently cached CAM result passes live fail-closed safety &
    /// identity verification against the last evaluated live identity.
    pub fn is_export_currently_allowed(&self) -> bool {
        self.cam_out.is_some()
            && self
                .last_export_verdict
                .as_ref()
                .is_some_and(CamExportSafetyVerdict::is_safe_to_export)
    }

    /// Builds GPU line segments `(a, b, rgba)` for rendering CAM toolpaths, stock box,
    /// and fixture clamps directly in the main `wgpu` 3D viewport (remains visible for
    /// collision/stock diagnostics even when NC export is blocked!).
    pub fn build_3d_overlay_lines(&self) -> Vec<([f32; 3], [f32; 3], [f32; 4])> {
        if !self.show_3d_toolpath {
            return Vec::new();
        }
        let Some(ref cam) = self.cam_out else {
            return Vec::new();
        };
        let mut out = Vec::with_capacity(cam.segments.len() + 24);
        // Stock wireframe (slate gray)
        push_box_lines(
            &mut out,
            [
                cam.stock_min[0] as f32,
                cam.stock_min[1] as f32,
                cam.stock_min[2] as f32,
            ],
            [
                cam.stock_max[0] as f32,
                cam.stock_max[1] as f32,
                cam.stock_max[2] as f32,
            ],
            [0.45, 0.50, 0.58, 0.72],
        );
        // Fixture boxes (alert red)
        for f in &self.cam_cfg.fixtures {
            push_box_lines(
                &mut out,
                [
                    f.min_cad[0] as f32,
                    f.min_cad[1] as f32,
                    f.min_cad[2] as f32,
                ],
                [
                    f.max_cad[0] as f32,
                    f.max_cad[1] as f32,
                    f.max_cad[2] as f32,
                ],
                [0.86, 0.14, 0.18, 0.92],
            );
        }
        // Toolpath segments: G0 rapid = amber, G1 cut = vivid CAD blue
        for seg in &cam.segments {
            let col = if seg.rapid {
                [0.95, 0.62, 0.08, 0.78]
            } else {
                [0.08, 0.46, 0.96, 0.98]
            };
            out.push((seg.from_cad, seg.to_cad, col));
        }
        out
    }
}

/// Synchronously generates a CAM draft bound to the authoritative live [`CamBuildIdentity`]
/// (`doc_name`, `geometry_brep_sha256`, `cam_config_sha256`, `doc_revision`) and evaluates
/// its fail-closed [`CamExportSafetyVerdict`].
#[allow(clippy::too_many_arguments)]
pub fn generate_cam_program_for_state(
    state: &mut CamWorkspaceState,
    doc: &PartDocument,
    solid: Option<&BrepSolid>,
    geometry_stale: bool,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    doc_revision: u64,
) -> Result<CamExportSafetyVerdict, String> {
    if solid.is_none() || geometry_stale {
        return Err(
            "Kein gueltiger aktueller 3D-Volumenkoerper fuer CAM-Berechnung vorhanden.".into(),
        );
    }
    let res = generate_cam_program_with_identity(
        doc,
        solid,
        mesh,
        mass_props,
        &state.cam_cfg,
        doc_revision,
    );
    let live_id = res.build_identity.clone().unwrap_or_else(|| {
        compute_cam_build_identity(doc, solid, mesh, mass_props, &state.cam_cfg, doc_revision)
    });
    let verdict = validate_cam_export_safety(&res, Some(&live_id));
    state.cam_out = Some(res);
    state.cam_draft_ack = false;
    state.show_3d_toolpath = true;
    state.last_live_identity = Some(live_id);
    state.last_export_verdict = Some(verdict.clone());
    state.last_export_error = None;
    state.overlay_revision = state.overlay_revision.wrapping_add(1).max(1);
    Ok(verdict)
}

pub fn cam_export_status_heading_de(status: CamExportStatus) -> &'static str {
    match status {
        CamExportStatus::SafeDraftExportable => {
            "OFFLINE-VORPRUEFUNG OK - ENTWURF EXPORTBEREIT (KEINE MASCHINENFREIGABE!)"
        }
        CamExportStatus::BlockedCollision => "NC-EXPORT BLOCKIERT - KOLLISION / GOUGE ERKANNT",
        CamExportStatus::BlockedUnremovedStock => {
            "NC-EXPORT BLOCKIERT - UNGESCHRUPPTES ROHMATERIAL"
        }
        CamExportStatus::BlockedControllerModal => "NC-EXPORT BLOCKIERT - STEUERUNGS-/MODALFEHLER",
        CamExportStatus::BlockedTravelOrSyntax => {
            "NC-EXPORT BLOCKIERT - VERFAHRWEG- / SYNTAXFEHLER"
        }
        CamExportStatus::BlockedStaleOrMissing => "VERALTET / STALE - NC-EXPORT BLOCKIERT",
        CamExportStatus::BlockedCancelled => "ABGEBROCHEN - NC-EXPORT BLOCKIERT",
    }
}

fn push_box_lines(
    out: &mut Vec<([f32; 3], [f32; 3], [f32; 4])>,
    lo: [f32; 3],
    hi: [f32; 3],
    color: [f32; 4],
) {
    let c = [
        [lo[0], lo[1], lo[2]],
        [hi[0], lo[1], lo[2]],
        [hi[0], hi[1], lo[2]],
        [lo[0], hi[1], lo[2]],
        [lo[0], lo[1], hi[2]],
        [hi[0], lo[1], hi[2]],
        [hi[0], hi[1], hi[2]],
        [lo[0], hi[1], hi[2]],
    ];
    for (i, j) in [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ] {
        out.push((c[i], c[j], color));
    }
}

/// Renders the offline CAM workspace with Frame-0 identity/freshness validation and fail-closed
/// NC export gating. File writes are NEVER performed directly here; clicking export emits
/// [`CamUiAction::ExportGcode`] routed through `app.rs` -> `write_verified_cam_gcode_file`.
#[allow(clippy::too_many_arguments)]
pub fn ui_cam(
    state: &mut CamWorkspaceState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    solid: Option<&BrepSolid>,
    geometry_stale: bool,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    doc_revision: u64,
    status_toast: &mut String,
) -> CamUiOutcome {
    let mut outcome = CamUiOutcome::default();

    // Frame-0 pre-render live identity & fail-closed safety evaluation.
    // Short-circuit when `state.cam_out.is_none()` so rendering an idle CAM workspace NEVER
    // acquires `g_occt_kernel_mutex` (`canonical_brep_sha256`) on the UI thread; export stays
    // strictly fail-closed because `is_export_currently_allowed()` requires `cam_out.is_some()`.
    let compute_live_id = |cfg: &CamConfig| -> Option<CamBuildIdentity> {
        if solid.is_none() || geometry_stale {
            None
        } else {
            Some(compute_cam_build_identity(
                doc,
                solid,
                mesh,
                mass_props,
                cfg,
                doc_revision,
            ))
        }
    };
    let mut live_identity = if state.cam_out.is_some() {
        compute_live_id(&state.cam_cfg)
    } else {
        None
    };
    let mut verdict = state.sync_freshness(live_identity.as_ref());
    let mut cfg_mutated = false;

    let tk = active_theme_tokens();
    ui.heading(
        RichText::new(
            "CAM / CNC-Fertigung, Spannmittel & Werkzeugweg-Vorschau (Offline-Vorpruefung)",
        )
        .color(tk.accent_primary),
    );

    // Row 1: Postprocessor, Stock, Operations, Generate & Fail-Closed Export Controls
    ui.horizontal_wrapped(|ui| {
        ui.label("Postprozessor:");
        egui::ComboBox::from_id_salt("cam_post_cb_v3")
            .selected_text(state.cam_cfg.post_processor.label())
            .show_ui(ui, |ui| {
                for p in [
                    PostProcessor::IsoFanuc,
                    PostProcessor::Siemens840D,
                    PostProcessor::HeidenhainTnc,
                ] {
                    if ui
                        .selectable_value(&mut state.cam_cfg.post_processor, p, p.label())
                        .changed()
                    {
                        cfg_mutated = true;
                    }
                }
            });
        cfg_mutated |= crate::ui::i18n::drag_length_mm_prefixed(
            ui,
            &mut state.cam_cfg.stock_allowance_mm,
            crate::ui::i18n::t("Rohteil +", "Stock +"),
            0.2,
            0.0..=50.0,
        )
        .changed();
        cfg_mutated |= crate::ui::i18n::drag_length_mm_prefixed(
            ui,
            &mut state.cam_cfg.stepdown_mm,
            "ap ",
            0.5,
            0.5..=30.0,
        )
        .changed();
        cfg_mutated |= crate::ui::i18n::drag_length_mm_prefixed(
            ui,
            &mut state.cam_cfg.safe_z_mm,
            crate::ui::i18n::t("Sicherheits-Z ", "Safe-Z "),
            1.0,
            2.0..=100.0,
        )
        .changed();
        cfg_mutated |= ui
            .checkbox(
                &mut state.cam_cfg.enable_facing,
                crate::ui::i18n::t("Planen", "Facing"),
            )
            .changed();
        cfg_mutated |= ui
            .checkbox(
                &mut state.cam_cfg.enable_contour_25d,
                crate::ui::i18n::t("2.5D Kontur", "2.5D Contour"),
            )
            .changed();
        cfg_mutated |= ui
            .checkbox(
                &mut state.cam_cfg.enable_drilling,
                crate::ui::i18n::t("Bohren", "Drilling"),
            )
            .changed();
        cfg_mutated |= ui
            .checkbox(
                &mut state.cam_cfg.enable_3axis_surface,
                crate::ui::i18n::t("3-Achs", "3-Axis"),
            )
            .changed();
        cfg_mutated |= ui
            .checkbox(
                &mut state.cam_cfg.enable_5axis_indexed,
                crate::ui::i18n::t("5-Achs 3+2", "5-Axis 3+2"),
            )
            .changed();
        cfg_mutated |= ui
            .checkbox(
                &mut state.cam_cfg.enable_adaptive_trochoidal,
                crate::ui::i18n::t("Adaptiv Trochoidal", "Adaptive Trochoidal"),
            )
            .changed();

        // Re-evaluate live identity IMMEDIATELY if any config widget changed on this frame
        if cfg_mutated && state.cam_out.is_some() {
            live_identity = compute_live_id(&state.cam_cfg);
            verdict = state.sync_freshness(live_identity.as_ref());
        }

        if ui
            .add_enabled(
                solid.is_some() && !geometry_stale,
                egui::Button::new("NC-Programm & Vorschau erzeugen"),
            )
            .clicked()
        {
            match generate_cam_program_for_state(
                state,
                doc,
                solid,
                geometry_stale,
                mesh,
                mass_props,
                doc_revision,
            ) {
                Ok(v) => {
                    outcome.generated = true;
                    live_identity = state.last_live_identity.clone();
                    if v.is_safe_to_export() {
                        *status_toast = format!(
                            "NC-Entwurf ({}) erzeugt (Offline-Vorpruefung OK - NICHT maschinengeprueft, keine Maschinenfreigabe!)",
                            state.cam_cfg.post_processor.label()
                        );
                    } else {
                        *status_toast = format!(
                            "NC-Export BLOCKIERT ({:?}): {} - Diagnose-Vorschau im 3D-Viewport sichtbar",
                            v.status,
                            v.blocking_reasons
                                .first()
                                .map(String::as_str)
                                .unwrap_or("Sicherheitspruefung nicht bestanden")
                        );
                    }
                    verdict = Some(v);
                }
                Err(msg) => {
                    state.last_export_error = Some(msg.clone());
                    *status_toast = msg;
                }
            }
        }
        if state.cam_out.is_some() {
            ui.checkbox(&mut state.show_3d_toolpath, "3D-Wege aktiv");
            if ui
                .button(
                    RichText::new("Im 3D-Viewport anzeigen")
                        .strong()
                        .color(tk.accent_info),
                )
                .clicked()
            {
                state.show_3d_toolpath = true;
                outcome.action = CamUiAction::Open3DOverlay;
            }
            let already_cancelled = verdict
                .as_ref()
                .is_some_and(|v| v.status == CamExportStatus::BlockedCancelled);
            if !already_cancelled
                && ui
                    .small_button("CAM abbrechen")
                    .on_hover_text(
                        "Markiert das aktuelle CAM-Ergebnis als abgebrochen und sperrt den NC-Export",
                    )
                    .clicked()
            {
                state.mark_cancelled("CAM-Ergebnis durch Benutzer abgebrochen.");
                verdict = state.last_export_verdict.clone();
                outcome.cancelled = true;
                *status_toast = "CAM-Ergebnis abgebrochen - NC-Export blockiert.".into();
            }
        }
        if let Some(ref cam) = state.cam_out {
            let ext = cam.post_processor.file_ext();
            let export_safe =
                solid.is_some() && !geometry_stale && !cfg_mutated && state.is_export_currently_allowed();
            if !export_safe {
                state.cam_draft_ack = false;
            }
            ui.add_enabled(
                export_safe,
                egui::Checkbox::new(
                    &mut state.cam_draft_ack,
                    "Bestaetige: ENTWURF / nicht maschinengeprueft",
                ),
            );
            let export_btn = ui
                .add_enabled(
                    export_safe && state.cam_draft_ack,
                    egui::Button::new(format!("Export .{ext}")),
                )
                .on_hover_text(
                    "Exportiert den geprueften NC-Entwurf atomar ueber write_verified_cam_gcode_file (keine Maschinenfreigabe!)",
                )
                .on_disabled_hover_text(if !export_safe {
                    "NC-Export GESPERRT: Offline-Sicherheitspruefung oder Modell-/Setup-Identitaet nicht erfuellt"
                } else {
                    "Bitte zuerst 'Bestaetige: ENTWURF / nicht maschinengeprueft' aktivieren"
                });
            if export_btn.clicked() {
                outcome.action = CamUiAction::ExportGcode;
            }
        }
    });

    // Fail-Closed Export Safety & Freshness Banner (red whenever blocked, never falsely green!)
    if solid.is_none() || geometry_stale {
        let frame = egui::Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.5_f32, tk.accent_primary))
            .inner_margin(egui::Margin::symmetric(8, 6));
        frame.show(ui, |ui| {
            ui.colored_label(
                tk.accent_primary,
                RichText::new("KEIN GUELTIGER 3D-KOERPER - CAM-EXPORT GESPERRT").strong(),
            );
        });
    } else if let Some(ref v) = verdict {
        if v.is_safe_to_export() {
            let id_tag = live_identity
                .as_ref()
                .map(|id| {
                    let g = &id.geometry_brep_sha256[..id.geometry_brep_sha256.len().min(8)];
                    let c = &id.cam_config_sha256[..id.cam_config_sha256.len().min(8)];
                    format!("Rev.{} | B-Rep:{g} | Setup:{c}", id.doc_revision)
                })
                .unwrap_or_default();
            let frame = egui::Frame::NONE
                .fill(tk.success_bg)
                .stroke(Stroke::new(1.2_f32, tk.accent_success))
                .inner_margin(egui::Margin::symmetric(8, 5));
            frame.show(ui, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.colored_label(
                        tk.accent_success,
                        RichText::new(cam_export_status_heading_de(v.status)).strong(),
                    );
                    if !id_tag.is_empty() {
                        ui.label(RichText::new(id_tag).small().color(tk.text_primary));
                    }
                });
            });
        } else {
            let reason_col = if tk.mode == ThemeMode::Light {
                Color32::from_rgb(127, 29, 29)
            } else {
                tk.text_primary
            };
            let frame = egui::Frame::NONE
                .fill(tk.error_bg)
                .stroke(Stroke::new(1.5_f32, tk.accent_primary))
                .inner_margin(egui::Margin::symmetric(8, 6));
            frame.show(ui, |ui| {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(cam_export_status_heading_de(v.status)).strong(),
                );
                for reason in v.blocking_reasons.iter().take(6) {
                    ui.colored_label(
                        reason_col,
                        RichText::new(format!("- {}", sanitize_ui_text(reason))).small(),
                    );
                }
                if v.blocking_reasons.len() > 6 {
                    ui.colored_label(
                        reason_col,
                        RichText::new(format!(
                            "... +{} weitere Blockiergruende",
                            v.blocking_reasons.len() - 6
                        ))
                        .small(),
                    );
                }
                ui.label(
                    RichText::new(
                        "Diagnose-Werkzeugwege & Spannmittel bleiben zur Fehlersuche im 3D-Viewport sichtbar. 0 Bytes exportierbar.",
                    )
                    .small()
                    .color(tk.text_primary),
                );
            });
        }
    }

    // Inline export error or last verified export status
    if let Some(err) = state.last_export_error.clone() {
        let mut dismiss = false;
        let err_frame = egui::Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.2_f32, tk.accent_primary))
            .inner_margin(egui::Margin::symmetric(8, 4));
        err_frame.show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(format!("Export-Fehler: {}", sanitize_ui_text(&err)))
                        .small()
                        .strong(),
                );
                if ui.small_button("Schliessen").clicked() {
                    dismiss = true;
                }
            });
        });
        if dismiss {
            state.last_export_error = None;
        }
    } else if let (Some(ref p), Some(bytes)) = (&state.last_export_path, state.last_export_bytes) {
        ui.label(
            RichText::new(format!(
                "Letzter atomarer NC-Entwurf-Export: {bytes} Bytes -> {}",
                p.display()
            ))
            .small()
            .color(tk.accent_success),
        );
    }

    // Interactive Fixture / Clamping Jaw Editor (FixtureBox collision testing!)
    egui::CollapsingHeader::new(format!(
        "Spannmittel / Schraubstock-Backen ({} aktiv - Kollisionspruefung)",
        state.cam_cfg.fixtures.len()
    ))
    .default_open(false)
    .show(ui, |ui| {
        let mut fixture_mutated = false;
        ui.horizontal(|ui| {
            if ui.small_button("+ Spannbacke links hinzufuegen").clicked() {
                let x_edge = mass_props.bbox_min[0] - state.cam_cfg.stock_allowance_mm - 2.0;
                state.cam_cfg.fixtures.push(FixtureBox {
                    name: format!("Spannbacke #{}", state.cam_cfg.fixtures.len() + 1),
                    min_cad: [
                        x_edge - 25.0,
                        mass_props.bbox_min[1],
                        mass_props.bbox_min[2] - 10.0,
                    ],
                    max_cad: [
                        x_edge,
                        mass_props.bbox_max[1] + 5.0,
                        mass_props.bbox_max[2] + 10.0,
                    ],
                });
                fixture_mutated = true;
            }
            if !state.cam_cfg.fixtures.is_empty() && ui.small_button("Alle entfernen").clicked() {
                state.cam_cfg.fixtures.clear();
                fixture_mutated = true;
            }
        });
        let mut del_fix = None;
        for (i, f) in state.cam_cfg.fixtures.iter_mut().enumerate() {
            ui.horizontal(|ui| {
                fixture_mutated |= ui
                    .add(egui::TextEdit::singleline(&mut f.name).desired_width(110.0))
                    .changed();
                ui.label("Min:");
                fixture_mutated |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    &mut f.min_cad[0],
                    "X ",
                    1.0,
                    -10_000.0..=10_000.0,
                )
                .changed();
                fixture_mutated |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    &mut f.min_cad[1],
                    "Y ",
                    1.0,
                    -10_000.0..=10_000.0,
                )
                .changed();
                fixture_mutated |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    &mut f.min_cad[2],
                    "Z ",
                    1.0,
                    -10_000.0..=10_000.0,
                )
                .changed();
                ui.label("Max:");
                fixture_mutated |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    &mut f.max_cad[0],
                    "X ",
                    1.0,
                    -10_000.0..=10_000.0,
                )
                .changed();
                fixture_mutated |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    &mut f.max_cad[1],
                    "Y ",
                    1.0,
                    -10_000.0..=10_000.0,
                )
                .changed();
                fixture_mutated |= crate::ui::i18n::drag_length_mm_prefixed(
                    ui,
                    &mut f.max_cad[2],
                    "Z ",
                    1.0,
                    -10_000.0..=10_000.0,
                )
                .changed();
                if ui.small_button("×").clicked() {
                    del_fix = Some(i);
                }
            });
        }
        if let Some(i) = del_fix {
            state.cam_cfg.fixtures.remove(i);
            fixture_mutated = true;
        }
        if fixture_mutated {
            cfg_mutated = true;
            state.overlay_revision = state.overlay_revision.wrapping_add(1).max(1);
            if state.cam_out.is_some() {
                live_identity = compute_live_id(&state.cam_cfg);
                verdict = state.sync_freshness(live_identity.as_ref());
            }
        }
    });

    ui.separator();

    if let Some(ref cam) = state.cam_out {
        let unit = crate::ui::i18n::active_unit_system();
        ui.colored_label(
            tk.accent_warning,
            RichText::new(sanitize_ui_text(&cam.safety.disclaimer)).strong(),
        );
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(format!("Laufzeit: {:.1} min", cam.estimated_time_min)).strong());
            ui.separator();
            ui.label(format!(
                "Schnittweg: {}",
                unit.format_length(cam.total_cut_length_mm)
            ));
            ui.separator();
            ui.label(format!("Bohrungen: {}", cam.detected_holes.len()));
            ui.separator();
            ui.label(format!(
                "Abtrag (2.5D): {}",
                unit.format_volume_mm3(cam.safety.removed_volume_cm3 * 1000.0)
            ));
            ui.separator();
            let stock_viol = cam
                .unremoved_stock_violations
                .len()
                .max(cam.safety.unremoved_stock_violations.len());
            let modal_err = cam
                .controller_modal_errors
                .len()
                .max(cam.safety.controller_modal_errors.len());
            if verdict
                .as_ref()
                .is_some_and(CamExportSafetyVerdict::is_safe_to_export)
            {
                ui.colored_label(
                    tk.accent_success,
                    format!(
                        "Offline-Vorpruefung OK | NC-Syntax: {} Verfahrsaetze geprueft{}",
                        cam.safety.nc_syntax_verified_blocks,
                        cam.safety
                            .kinematics_5axis
                            .as_ref()
                            .map(|k| format!(" | 5-Achs RTCP: {}", k.rtcp_on_command))
                            .unwrap_or_default()
                    ),
                );
            } else {
                ui.colored_label(
                    tk.accent_primary,
                    format!(
                        "[!] {} Verfahrweg / {} Eilgang / {} Halter / {} Spannmittel / {} Rohmaterial / {} Modal / {} Syntax / {} Kinematik-Konflikte!",
                        cam.safety.travel_violations.len(),
                        cam.safety.rapid_collisions.len(),
                        cam.safety.holder_collisions.len(),
                        cam.safety.fixture_collisions.len(),
                        stock_viol,
                        modal_err,
                        cam.safety.nc_syntax_errors.len(),
                        cam.safety
                            .kinematics_5axis
                            .as_ref()
                            .map(|k| k.travel_violations.len())
                            .unwrap_or(0)
                    ),
                );
            }
            if let Some(ref tri) = cam.safety.tridexel_verification {
                ui.separator();
                let tcol = if tri.safe_for_simulation {
                    tk.accent_success
                } else {
                    tk.accent_primary
                };
                ui.colored_label(
                    tcol,
                    format!(
                        "Tri-Dexel: {:.1} cm^3 Abtrag (Rapid {}, Halter {}, Gouge {})",
                        tri.removed_volume_mm3 / 1000.0,
                        tri.rapid_stock_collisions,
                        tri.holder_shank_collisions,
                        tri.finish_part_gouges
                    ),
                );
            }
        });

        // Interactive 3D Toolpath + Stock + Fixture Preview Canvas (always visible for diagnostics!)
        draw_cam_toolpath_preview(ui, cam, &state.cam_cfg.fixtures, &mut state.preview_camera);

        ui.add_space(4.0);
        ui.columns(2, |cols| {
            cols[0].strong("Werkzeugbibliothek & Halter");
            egui::Grid::new("cam_tools_v3")
                .striped(true)
                .show(&mut cols[0], |ui| {
                    ui.strong("T");
                    ui.strong("Werkzeug");
                    ui.strong("Ø");
                    ui.strong("Halter-Ø");
                    ui.strong("n (U/min)");
                    ui.end_row();
                    for t in &cam.tools {
                        ui.label(format!("T{}", t.number));
                        ui.label(&t.name);
                        ui.label(format!("{:.1}", t.diameter_mm));
                        ui.label(format!("{:.0}", t.holder_diameter_mm));
                        ui.label(format!("{}", t.rpm));
                        ui.end_row();
                    }
                });

            match cam.exportable_gcode(live_identity.as_ref()) {
                Ok(exportable) => {
                    cols[1].strong("NC-Programm Vorschau (ENTWURF - NICHT MASCHINENGEPRUEFT)");
                    let mut preview = exportable.to_string();
                    egui::ScrollArea::vertical()
                        .max_height(210.0)
                        .show(&mut cols[1], |ui| {
                            ui.add(
                                egui::TextEdit::multiline(&mut preview)
                                    .font(egui::TextStyle::Monospace)
                                    .desired_width(f32::INFINITY),
                            );
                        });
                }
                Err(blocked) => {
                    cols[1].colored_label(
                        tk.accent_primary,
                        RichText::new("NC-Programm-Ausgabe GESPERRT (0 Bytes exportierbar)")
                            .strong(),
                    );
                    let mut diag = format!(
                        "Status: {:?}\n{}",
                        blocked.status,
                        blocked
                            .blocking_reasons
                            .iter()
                            .map(|r| format!("- {}", sanitize_ui_text(r)))
                            .collect::<Vec<_>>()
                            .join("\n")
                    );
                    egui::ScrollArea::vertical()
                        .max_height(210.0)
                        .show(&mut cols[1], |ui| {
                            ui.add(
                                egui::TextEdit::multiline(&mut diag)
                                    .font(egui::TextStyle::Monospace)
                                    .desired_width(f32::INFINITY),
                            );
                        });
                }
            }
        });
    }
    outcome.cfg_mutated = cfg_mutated;
    outcome
}

fn draw_cam_toolpath_preview(
    ui: &mut egui::Ui,
    cam: &CamResult,
    fixtures: &[FixtureBox],
    camera: &mut OrbitCamera,
) {
    let w = (ui.available_width() - 4.0).max(320.0);
    let h = 210.0;
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click_and_drag());
    if resp.dragged() {
        let d = resp.drag_delta();
        camera.orbit(d.x, d.y);
    }
    let scroll = ui.input(|i| i.smooth_scroll_delta.y);
    if resp.hovered() && scroll.abs() > 0.1 {
        camera.zoom(scroll);
    }

    let tk = active_theme_tokens();
    let canvas_bg = if tk.mode == ThemeMode::Light {
        Color32::from_rgb(245, 248, 252)
    } else {
        tk.faint_bg
    };
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0_f32, canvas_bg);
    painter.rect_stroke(
        rect,
        4.0_f32,
        Stroke::new(1.0_f32, tk.border),
        egui::StrokeKind::Inside,
    );

    let aspect = rect.width() / rect.height().max(1.0);
    let vp = camera.view_proj(aspect);
    let project = |p: [f32; 3]| -> Option<Pos2> {
        let c = vp * Vec4::new(p[0], p[1], p[2], 1.0);
        if c.w <= 1e-4 {
            return None;
        }
        let ndc = c.truncate() / c.w;
        Some(Pos2::new(
            rect.left() + (ndc.x * 0.5 + 0.5) * rect.width(),
            rect.top() + (0.5 - ndc.y * 0.5) * rect.height(),
        ))
    };

    // Draw Stock Box wireframe (gray)
    draw_wire_box(
        &painter,
        &project,
        [
            cam.stock_min[0] as f32,
            cam.stock_min[1] as f32,
            cam.stock_min[2] as f32,
        ],
        [
            cam.stock_max[0] as f32,
            cam.stock_max[1] as f32,
            cam.stock_max[2] as f32,
        ],
        Stroke::new(1.0_f32, tk.text_muted),
    );

    // Draw Fixture Clamps (Alert Red)
    for f in fixtures {
        draw_wire_box(
            &painter,
            &project,
            [
                f.min_cad[0] as f32,
                f.min_cad[1] as f32,
                f.min_cad[2] as f32,
            ],
            [
                f.max_cad[0] as f32,
                f.max_cad[1] as f32,
                f.max_cad[2] as f32,
            ],
            Stroke::new(1.5_f32, tk.accent_primary),
        );
    }

    // Draw Toolpath Segments (G0 Rapid = Amber, G1 Cut = CAD Blue)
    for seg in &cam.segments {
        if let (Some(a), Some(b)) = (project(seg.from_cad), project(seg.to_cad)) {
            let stroke = if seg.rapid {
                Stroke::new(0.8_f32, tk.accent_warning)
            } else {
                Stroke::new(1.3_f32, tk.accent_info)
            };
            painter.line_segment([a, b], stroke);
        }
    }

    painter.text(
        rect.left_bottom() + Vec2::new(8.0, -6.0),
        egui::Align2::LEFT_BOTTOM,
        "3D Werkzeugweg-Vorschau: Blau = Schnitt G1 | Gelb = Eilgang G0 | Rot = Spannmittel | Ziehen = Orbit",
        FontId::proportional(10.0),
        tk.text_primary,
    );
}

fn draw_wire_box(
    painter: &egui::Painter,
    project: &impl Fn([f32; 3]) -> Option<Pos2>,
    lo: [f32; 3],
    hi: [f32; 3],
    stroke: Stroke,
) {
    let corners = [
        [lo[0], lo[1], lo[2]],
        [hi[0], lo[1], lo[2]],
        [hi[0], hi[1], lo[2]],
        [lo[0], hi[1], lo[2]],
        [lo[0], lo[1], hi[2]],
        [hi[0], lo[1], hi[2]],
        [hi[0], hi[1], hi[2]],
        [lo[0], hi[1], hi[2]],
    ];
    let edges = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    for (i, j) in edges {
        if let (Some(a), Some(b)) = (project(corners[i]), project(corners[j])) {
            painter.line_segment([a, b], stroke);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_core::{BasePlane, FeatureKind, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    fn lightweight_cam_block(height_mm: f64) -> (PartDocument, hainbuch_core::RebuildOutput) {
        let mut doc = PartDocument::empty("CamUnitBlock");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
        let sk_id = doc.push_feature(
            "SkBase",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "ExtBase",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: height_mm,
                symmetric: false,
                reverse: false,
            },
        );
        let out = doc.rebuild(0.4);
        assert!(out.solid.is_some());
        (doc, out)
    }

    #[test]
    fn cam_workspace_blocks_collision_stale_and_cancel_while_preserving_3d_diagnostics() {
        let (doc, out) = lightweight_cam_block(20.0);
        let solid = out.solid.as_ref().expect("block solid");
        let mut state = CamWorkspaceState::default();
        state.cam_cfg.stock_allowance_mm = 2.0;
        state.cam_cfg.stepdown_mm = 3.0;
        state.cam_cfg.enable_facing = true;
        state.cam_cfg.enable_contour_25d = true;
        state.cam_cfg.enable_drilling = false;
        state.cam_cfg.enable_3axis_surface = false;
        state.cam_cfg.enable_5axis_indexed = false;
        state.cam_cfg.enable_adaptive_trochoidal = false;

        // 0. Idle UI frame with cam_out=None performs 0 OCCT mutex acquisitions and stays fail-closed
        let ctx = egui::Context::default();
        let mut toast = String::new();
        hainbuch_kernel::reset_occt_thread_mutex_profile();
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = ui_cam(
                    &mut state,
                    ui,
                    &doc,
                    Some(solid),
                    false,
                    &out.mesh,
                    &out.mass_props,
                    1,
                    &mut toast,
                );
            });
        });
        assert_eq!(hainbuch_kernel::occt_thread_mutex_profile().acquisitions, 0);
        assert!(!state.is_export_currently_allowed());

        // 1. Safe draft passes offline pre-check and allows export only with live identity
        let v_safe = generate_cam_program_for_state(
            &mut state,
            &doc,
            Some(solid),
            false,
            &out.mesh,
            &out.mass_props,
            1,
        )
        .expect("safe cam generation");
        assert_eq!(v_safe.status, CamExportStatus::SafeDraftExportable);
        assert!(state.is_export_currently_allowed());
        assert!(!state.build_3d_overlay_lines().is_empty());

        // 2. Frame-0 STALE invalidation when doc_revision advances (e.g. Undo / Edit)
        state.cam_draft_ack = true;
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = ui_cam(
                    &mut state,
                    ui,
                    &doc,
                    Some(solid),
                    false,
                    &out.mesh,
                    &out.mass_props,
                    2, // drifted doc_revision
                    &mut toast,
                );
            });
        });
        assert!(!state.is_export_currently_allowed());
        assert!(!state.cam_draft_ack);
        assert_eq!(
            state.last_export_verdict.as_ref().map(|v| v.status),
            Some(CamExportStatus::BlockedStaleOrMissing)
        );

        // 3. Cancel blocks export fail-closed (`BlockedCancelled`)
        let _ = generate_cam_program_for_state(
            &mut state,
            &doc,
            Some(solid),
            false,
            &out.mesh,
            &out.mass_props,
            2,
        )
        .expect("regen safe cam");
        assert!(state.is_export_currently_allowed());
        state.mark_cancelled("Benutzerabbruch");
        assert!(!state.is_export_currently_allowed());
        assert_eq!(
            state.last_export_verdict.as_ref().map(|v| v.status),
            Some(CamExportStatus::BlockedCancelled)
        );

        // 4. Fixture collision blocks export (`BlockedCollision`) while 3D diagnostic overlay stays visible!
        state.cam_cfg.fixtures.push(FixtureBox {
            name: "Kollisions-Pratze".into(),
            min_cad: [-35.0, 0.0, -35.0],
            max_cad: [35.0, 28.0, 35.0],
        });
        let v_col = generate_cam_program_for_state(
            &mut state,
            &doc,
            Some(solid),
            false,
            &out.mesh,
            &out.mass_props,
            3,
        )
        .expect("collision cam generation");
        assert_eq!(v_col.status, CamExportStatus::BlockedCollision);
        assert!(!v_col.export_allowed);
        assert!(!state.is_export_currently_allowed());
        assert!(
            !state.build_3d_overlay_lines().is_empty(),
            "3D diagnostic toolpath & fixture lines must remain visible when export is blocked"
        );
    }
}
