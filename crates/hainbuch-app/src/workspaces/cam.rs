//! Interactive CAM / CNC Workspace:
//! - Interactive Stock Allowance & Fixture Clamping Box (`FixtureBox`) editor
//! - Toolpath Operations Tree, Tool Library overview & 3D Interactive Toolpath Preview
//! - Continuous Swept-Capsule Cutter/Holder/Fixture Safety Diagnostics + Unverified Draft Guard

use crate::ui::theme::{CAD_AMBER, CAD_BLUE, CAD_GREEN, CAD_NAVY, HAINBUCH_RED};
use crate::viewport::OrbitCamera;
use egui::{Color32, FontId, Pos2, RichText, Sense, Stroke, Vec2};
use glam::Vec4;
use hainbuch_core::cam::{generate_cam_program, CamConfig, CamResult, FixtureBox, PostProcessor};
use hainbuch_core::PartDocument;
use hainbuch_kernel::{MassProperties, RenderMesh};

pub struct CamWorkspaceState {
    pub cam_cfg: CamConfig,
    pub cam_out: Option<CamResult>,
    pub cam_draft_ack: bool,
    pub preview_camera: OrbitCamera,
    pub show_3d_toolpath: bool,
    pub overlay_revision: u64,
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
        }
    }
}

impl CamWorkspaceState {
    pub fn clear_results(&mut self) {
        self.cam_out = None;
        self.cam_draft_ack = false;
        self.show_3d_toolpath = false;
        self.overlay_revision = self.overlay_revision.wrapping_add(1);
    }

    /// Builds GPU line segments `(a, b, rgba)` for rendering CAM toolpaths, stock box,
    /// and fixture clamps directly in the main `wgpu` 3D viewport.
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

/// Renders the CAM workspace. Returns `true` when the user asks to view the 3D toolpath overlay in the main viewport.
pub fn ui_cam(
    state: &mut CamWorkspaceState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    mesh: &RenderMesh,
    mass_props: &MassProperties,
    status_toast: &mut String,
) -> bool {
    let mut open_3d_overlay = false;
    ui.heading(
        RichText::new("CAM / CNC-Fertigung, Spannmittel & Werkzeugweg-Vorschau")
            .color(HAINBUCH_RED),
    );

    // Row 1: Postprocessor, Stock, Operations & Export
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
                    ui.selectable_value(&mut state.cam_cfg.post_processor, p, p.label());
                }
            });
        crate::ui::i18n::drag_length_mm_prefixed(
            ui,
            &mut state.cam_cfg.stock_allowance_mm,
            crate::ui::i18n::t("Rohteil +", "Stock +"),
            0.2,
            0.0..=50.0,
        );
        crate::ui::i18n::drag_length_mm_prefixed(
            ui,
            &mut state.cam_cfg.stepdown_mm,
            "ap ",
            0.5,
            0.5..=30.0,
        );
        crate::ui::i18n::drag_length_mm_prefixed(
            ui,
            &mut state.cam_cfg.safe_z_mm,
            crate::ui::i18n::t("Sicherheits-Z ", "Safe-Z "),
            1.0,
            2.0..=100.0,
        );
        ui.checkbox(
            &mut state.cam_cfg.enable_facing,
            crate::ui::i18n::t("Planen", "Facing"),
        );
        ui.checkbox(
            &mut state.cam_cfg.enable_contour_25d,
            crate::ui::i18n::t("2.5D Kontur", "2.5D Contour"),
        );
        ui.checkbox(
            &mut state.cam_cfg.enable_drilling,
            crate::ui::i18n::t("Bohren", "Drilling"),
        );
        ui.checkbox(
            &mut state.cam_cfg.enable_3axis_surface,
            crate::ui::i18n::t("3-Achs", "3-Axis"),
        );
        ui.checkbox(
            &mut state.cam_cfg.enable_5axis_indexed,
            crate::ui::i18n::t("5-Achs 3+2", "5-Axis 3+2"),
        );
        ui.checkbox(
            &mut state.cam_cfg.enable_adaptive_trochoidal,
            crate::ui::i18n::t("Adaptiv Trochoidal", "Adaptive Trochoidal"),
        );

        if ui.button("NC-Programm & Vorschau erzeugen").clicked() {
            state.cam_out = Some(generate_cam_program(doc, mesh, mass_props, &state.cam_cfg));
            state.cam_draft_ack = false;
            state.show_3d_toolpath = true;
            state.overlay_revision = state.overlay_revision.wrapping_add(1).max(1);
            *status_toast = format!(
                "NC-Entwurf ({}) erzeugt - NICHT maschinengeprueft!",
                state.cam_cfg.post_processor.label()
            );
        }
        if state.cam_out.is_some() {
            ui.checkbox(&mut state.show_3d_toolpath, "3D-Wege aktiv");
            if ui
                .button(
                    RichText::new("Im 3D-Viewport anzeigen")
                        .strong()
                        .color(CAD_BLUE),
                )
                .clicked()
            {
                state.show_3d_toolpath = true;
                open_3d_overlay = true;
            }
        }
        if let Some(ref cam) = state.cam_out {
            let ext = cam.post_processor.file_ext();
            ui.checkbox(
                &mut state.cam_draft_ack,
                "Bestaetige: ENTWURF / nicht maschinengeprueft",
            );
            if ui
                .add_enabled(
                    state.cam_draft_ack,
                    egui::Button::new(format!("Export .{ext}")),
                )
                .clicked()
            {
                if let Some(p) = rfd::FileDialog::new()
                    .set_file_name(format!("{}_ENTWURF.{ext}", doc.name))
                    .add_filter("CNC Programm", &[ext])
                    .save_file()
                {
                    let _ = std::fs::write(&p, &cam.gcode);
                    *status_toast = format!("CNC-Entwurf exportiert: {}", p.display());
                }
            }
        }
    });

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
            state.overlay_revision = state.overlay_revision.wrapping_add(1).max(1);
        }
    });

    ui.separator();

    if let Some(ref cam) = state.cam_out {
        let unit = crate::ui::i18n::active_unit_system();
        ui.colored_label(CAD_AMBER, RichText::new(&cam.safety.disclaimer).strong());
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
            if cam.safety.envelope_checks_passed {
                ui.colored_label(
                    CAD_GREEN,
                    format!(
                        "Vorpruefung OK | NC-Syntax: {} Verfahrsaetze geprueft{}",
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
                    HAINBUCH_RED,
                    format!(
                        "[!] {} Verfahrweg / {} Eilgang / {} Halter / {} Spannmittel / {} Syntax / {} Kinematik-Konflikte!",
                        cam.safety.travel_violations.len(),
                        cam.safety.rapid_collisions.len(),
                        cam.safety.holder_collisions.len(),
                        cam.safety.fixture_collisions.len(),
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
                    CAD_GREEN
                } else {
                    HAINBUCH_RED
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

        // Interactive 3D Toolpath + Stock + Fixture Preview Canvas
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

            cols[1].strong("NC-Programm Vorschau (ENTWURF)");
            let mut preview = cam.gcode.clone();
            egui::ScrollArea::vertical()
                .max_height(210.0)
                .show(&mut cols[1], |ui| {
                    ui.add(
                        egui::TextEdit::multiline(&mut preview)
                            .font(egui::TextStyle::Monospace)
                            .desired_width(f32::INFINITY),
                    );
                });
        });
    }
    open_3d_overlay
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

    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 4.0_f32, Color32::from_rgb(245, 248, 252));
    painter.rect_stroke(
        rect,
        4.0_f32,
        Stroke::new(1.0_f32, Color32::from_rgb(205, 212, 224)),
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
        Stroke::new(1.0_f32, Color32::from_rgb(130, 140, 155)),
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
            Stroke::new(1.5_f32, HAINBUCH_RED),
        );
    }

    // Draw Toolpath Segments (G0 Rapid = Amber, G1 Cut = CAD Blue)
    for seg in &cam.segments {
        if let (Some(a), Some(b)) = (project(seg.from_cad), project(seg.to_cad)) {
            let stroke = if seg.rapid {
                Stroke::new(0.8_f32, CAD_AMBER)
            } else {
                Stroke::new(1.3_f32, CAD_BLUE)
            };
            painter.line_segment([a, b], stroke);
        }
    }

    painter.text(
        rect.left_bottom() + Vec2::new(8.0, -6.0),
        egui::Align2::LEFT_BOTTOM,
        "3D Werkzeugweg-Vorschau: Blau = Schnitt G1 | Gelb = Eilgang G0 | Rot = Spannmittel | Ziehen = Orbit",
        FontId::proportional(10.0),
        CAD_NAVY,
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
