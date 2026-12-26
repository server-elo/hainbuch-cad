//! Interactive 3D Direct-Manipulation Drag-Handle Gizmos (Hainbuch CAD Direct-3D Style):
//! - Projected 3D axis drag handle with live 2D Overlay Ruler (1 mm / 5 mm / 0.1 mm snapping)
//!   for `ExtrudeBoss`/`ExtrudeCut` depth, `RefPlane` offset, and `SectionView` plane offset.
//! - 3-Axis XYZ Interactive Triad Gizmo with XY/XZ/YZ plane-drag arc cues for direct
//!   component/plane translation.

use crate::ui::theme::{CAD_NAVY, HAINBUCH_RED};
use crate::viewport::picking::project_world_to_viewport;
use egui::{Align2, Color32, FontId, Id, Pos2, Rect, Sense, Shape, Stroke, Vec2};
use glam::{Mat4, Vec3};

#[derive(Debug, Clone)]
pub struct DragGizmoSpec {
    /// Base point on the geometry (e.g. sketch center or reference origin).
    pub base_world: Vec3,
    /// Unit direction of positive parameter increase in world space.
    pub axis_world: Vec3,
    /// Current signed value in millimeters along `axis_world`.
    pub value_mm: f64,
    /// Crisp label rendered next to the handle knob (strictly ASCII + Latin-1).
    pub label: String,
    /// Accent color for shaft, arrowhead, and knob.
    pub color: Color32,
}

/// Snaps a raw millimeter drag value according to Hainbuch CAD Direct-3D modifier keys:
/// - Default: `1.0` mm snap
/// - `shift`: `5.0` mm coarse snap
/// - `alt`: `0.1` mm fine precision
///
/// Returns `(snapped_mm, step_mm)`.
pub fn snap_value_mm(raw_mm: f64, shift: bool, alt: bool) -> (f64, f64) {
    let step = if alt {
        0.1
    } else if shift {
        5.0
    } else {
        1.0
    };
    if !raw_mm.is_finite() {
        return (0.0, step);
    }
    let snapped = (raw_mm / step).round() * step;
    // Eliminate -0.0 and tiny floating-point rounding residue (e.g. 0.30000000000000004)
    let clean = if snapped.abs() < 1e-12 {
        0.0
    } else if alt {
        (snapped * 10.0).round() / 10.0
    } else {
        snapped
    };
    (clean, step)
}

/// Converts a 2D viewport pixel drag vector into exact 3D millimeter displacement along `axis_dir`
/// at `handle_world_pos`, invariant to camera projection (Perspective or Orthographic) and zoom.
pub fn screen_drag_to_axis_delta_mm(
    view_proj: Mat4,
    viewport_w: f32,
    viewport_h: f32,
    handle_world_pos: Vec3,
    axis_dir: Vec3,
    drag_delta_px: glam::Vec2,
) -> Option<f64> {
    let axis = axis_dir.normalize_or_zero();
    if axis.length_squared() < 0.5 {
        return None;
    }
    let ref_mm = 10.0_f32;
    let s0 = project_world_to_viewport(view_proj, handle_world_pos, viewport_w, viewport_h)?;
    let s1 = project_world_to_viewport(
        view_proj,
        handle_world_pos + axis * ref_mm,
        viewport_w,
        viewport_h,
    )?;
    let axis_px = s1 - s0;
    let axis_px_len = axis_px.length();
    if axis_px_len < 1.2 || !axis_px_len.is_finite() {
        return None;
    }
    let axis_px_unit = axis_px / axis_px_len;
    let proj_px = drag_delta_px.dot(axis_px_unit);
    let delta_mm = (proj_px * (ref_mm / axis_px_len)) as f64;
    if delta_mm.is_finite() {
        Some(delta_mm)
    } else {
        None
    }
}

/// Converts a 2D viewport pixel drag vector into exact 3D millimeter displacements `(da, db)`
/// along two non-collinear world axes `axis_a` and `axis_b` using exact 2x2 screen-space Jacobian
/// inversion (prevents cross-axis double counting when projected axes are non-orthogonal on screen).
pub fn screen_drag_to_plane_delta_mm(
    view_proj: Mat4,
    viewport_w: f32,
    viewport_h: f32,
    handle_world_pos: Vec3,
    axis_a: Vec3,
    axis_b: Vec3,
    drag_delta_px: glam::Vec2,
) -> Option<(f64, f64)> {
    let ua = axis_a.normalize_or_zero();
    let ub = axis_b.normalize_or_zero();
    if ua.length_squared() < 0.5 || ub.length_squared() < 0.5 {
        return None;
    }
    let ref_mm = 10.0_f32;
    let s0 = project_world_to_viewport(view_proj, handle_world_pos, viewport_w, viewport_h)?;
    let sa = project_world_to_viewport(
        view_proj,
        handle_world_pos + ua * ref_mm,
        viewport_w,
        viewport_h,
    )?;
    let sb = project_world_to_viewport(
        view_proj,
        handle_world_pos + ub * ref_mm,
        viewport_w,
        viewport_h,
    )?;
    let ja = (sa - s0) / ref_mm;
    let jb = (sb - s0) / ref_mm;
    let det = (ja.x as f64) * (jb.y as f64) - (ja.y as f64) * (jb.x as f64);
    if !det.is_finite() || det.abs() < 1e-4 {
        return None;
    }
    let dx = drag_delta_px.x as f64;
    let dy = drag_delta_px.y as f64;
    let da = (dx * (jb.y as f64) - dy * (jb.x as f64)) / det;
    let db = ((ja.x as f64) * dy - (ja.y as f64) * dx) / det;
    if da.is_finite() && db.is_finite() {
        Some((da, db))
    } else {
        None
    }
}

/// Clears any persisted On-Canvas drag or inline-edit temporary state for `id_salt` when a
/// pending feature command is cancelled, committed, or invalidated by Undo/Redo.
pub fn clear_drag_gizmo_inline_state(ctx: &egui::Context, id_salt: &str) {
    ctx.data_mut(|d| {
        d.remove::<f64>(Id::unique((id_salt, "direct_drag_raw_mm")));
        d.remove::<bool>(Id::unique((id_salt, "on_canvas_edit_open")));
        d.remove::<bool>(Id::unique((id_salt, "on_canvas_edit_just_opened")));
        d.remove::<String>(Id::unique((id_salt, "on_canvas_edit_buf")));
        d.remove::<crate::ui::UnitSystem>(Id::unique((id_salt, "on_canvas_edit_unit")));
    });
}

/// Renders the Hainbuch CAD Direct-3D 2D Overlay Ruler parallel to the screen-space drag axis
/// with 1 mm / 5 mm / 10 mm tick marks and a live HAINBUCH-Red value indicator.
#[allow(clippy::too_many_arguments)]
fn draw_direct3d_ruler(
    painter: &egui::Painter,
    viewport_rect: Rect,
    handle_px: Pos2,
    axis_unit_2d: Vec2,
    px_per_mm: f32,
    current_value_mm: f64,
    step_mm: f64,
) {
    if !px_per_mm.is_finite() || px_per_mm < 0.05 {
        return;
    }

    let mut perp = Vec2::new(-axis_unit_2d.y, axis_unit_2d.x);
    // Keep ruler positioned inside viewport by choosing the side closer to viewport center
    let center = viewport_rect.center();
    let cand_pos = handle_px + perp * 28.0;
    let cand_neg = handle_px - perp * 28.0;
    if (cand_neg - center).length_sq() < (cand_pos - center).length_sq() {
        perp = -perp;
    }

    let ruler_origin = handle_px + perp * 26.0;
    let half_span_px = 96.0_f32;
    let strip_thick = 22.0_f32;

    // Translucent cream/white ruler strip quad aligned with axis_unit_2d
    let p_a = ruler_origin - axis_unit_2d * half_span_px;
    let p_b = ruler_origin + axis_unit_2d * half_span_px;
    let p_c = p_b + perp * strip_thick;
    let p_d = p_a + perp * strip_thick;
    painter.add(Shape::convex_polygon(
        vec![p_a, p_b, p_c, p_d],
        Color32::from_rgba_unmultiplied(255, 253, 246, 232),
        Stroke::new(1.0_f32, Color32::from_rgb(174, 186, 202)),
    ));

    // Baseline edge closest to the 3D shaft
    painter.line_segment(
        [p_a, p_b],
        Stroke::new(1.4_f32, Color32::from_rgb(92, 108, 130)),
    );

    // Choose tick spacing so marks stay crisp across zoom levels
    let (minor_mm, medium_mm, major_mm) = if px_per_mm >= 3.5 {
        (1_i64, 5_i64, 10_i64)
    } else if px_per_mm >= 1.2 {
        (5_i64, 10_i64, 25_i64)
    } else if px_per_mm >= 0.4 {
        (10_i64, 25_i64, 50_i64)
    } else {
        (25_i64, 50_i64, 100_i64)
    };

    let half_mm = (half_span_px / px_per_mm) as f64;
    let min_tick = ((current_value_mm - half_mm) / minor_mm as f64).ceil() as i64 * minor_mm;
    let max_tick = ((current_value_mm + half_mm) / minor_mm as f64).floor() as i64 * minor_mm;

    let mut tick_val = min_tick;
    let mut safety = 0usize;
    while tick_val <= max_tick && safety < 320 {
        safety += 1;
        let offset_px = ((tick_val as f64 - current_value_mm) as f32) * px_per_mm;
        if offset_px.abs() <= half_span_px - 2.0 {
            let base_pt = ruler_origin + axis_unit_2d * offset_px;
            let is_major = tick_val % major_mm == 0;
            let is_medium = tick_val % medium_mm == 0;
            let (tick_len, stroke) = if is_major {
                (12.5_f32, Stroke::new(1.3_f32, CAD_NAVY))
            } else if is_medium {
                (
                    8.5_f32,
                    Stroke::new(1.1_f32, Color32::from_rgb(76, 92, 112)),
                )
            } else {
                (
                    5.0_f32,
                    Stroke::new(0.8_f32, Color32::from_rgb(138, 150, 168)),
                )
            };
            painter.line_segment([base_pt, base_pt + perp * tick_len], stroke);

            if is_major {
                let lbl_pos = base_pt + perp * (strip_thick - 4.5);
                painter.text(
                    lbl_pos,
                    Align2::CENTER_CENTER,
                    format!("{tick_val}"),
                    FontId::proportional(8.8),
                    CAD_NAVY,
                );
            }
        }
        tick_val += minor_mm;
    }

    // Live HAINBUCH-Red indicator tick + pointer triangle at current value (offset 0)
    let tip = ruler_origin;
    let tip_end = ruler_origin + perp * strip_thick;
    painter.line_segment([tip, tip_end], Stroke::new(2.2_f32, HAINBUCH_RED));
    painter.add(Shape::convex_polygon(
        vec![
            tip - perp * 5.0,
            tip + axis_unit_2d * 4.0,
            tip - axis_unit_2d * 4.0,
        ],
        HAINBUCH_RED,
        Stroke::NONE,
    ));

    // Compact live readout pill with active snap step
    let unit = crate::ui::i18n::active_unit_system();
    let readout = format!(
        "{} [Raster {}]",
        unit.format_length(current_value_mm),
        unit.format_length(step_mm)
    );
    let galley = painter.layout_no_wrap(readout, FontId::proportional(10.8), Color32::WHITE);
    let pad = Vec2::new(7.0, 3.0);
    let sz = galley.size() + pad * 2.0;
    let anchor = ruler_origin + perp * (strip_thick + 8.0);
    let lx = (anchor.x - sz.x * 0.5).clamp(
        viewport_rect.left() + 8.0,
        (viewport_rect.right() - sz.x - 8.0).max(viewport_rect.left() + 8.0),
    );
    let ly = (anchor.y - sz.y * 0.5).clamp(
        viewport_rect.top() + 8.0,
        (viewport_rect.bottom() - sz.y - 8.0).max(viewport_rect.top() + 8.0),
    );
    let pill = Rect::from_min_size(Pos2::new(lx, ly), sz);
    painter.rect_filled(pill, 4.0, Color32::from_rgba_unmultiplied(24, 34, 48, 236));
    painter.rect_stroke(
        pill,
        4.0_f32,
        Stroke::new(1.2_f32, HAINBUCH_RED),
        egui::StrokeKind::Inside,
    );
    painter.galley(pill.min + pad, galley, Color32::WHITE);
}

/// Result of a live 3D drag-handle or On-Canvas typed edit.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DragGizmoEdit {
    pub delta_mm: f64,
    /// `true` when entered explicitly via the On-Canvas numeric editor (caller must NOT re-snap).
    pub exact_typed: bool,
}

/// Draws a live 3D drag-arrow gizmo in `viewport_rect` and returns `Some(DragGizmoEdit)`
/// while dragged or when an exact value is committed via the clickable On-Canvas badge.
pub fn draw_drag_gizmo(
    ui: &mut egui::Ui,
    viewport_rect: Rect,
    view_proj: Mat4,
    spec: &DragGizmoSpec,
    id_salt: &str,
) -> Option<DragGizmoEdit> {
    let axis = spec.axis_world.normalize_or_zero();
    if axis.length_squared() < 0.5 {
        return None;
    }
    let handle_world = spec.base_world + axis * (spec.value_mm as f32);
    let tip_world = handle_world + axis * 18.0;

    let vw = viewport_rect.width().max(1.0);
    let vh = viewport_rect.height().max(1.0);
    let base_px = project_world_to_viewport(view_proj, spec.base_world, vw, vh)
        .map(|p| Pos2::new(viewport_rect.left() + p.x, viewport_rect.top() + p.y));
    let handle_px = project_world_to_viewport(view_proj, handle_world, vw, vh)
        .map(|p| Pos2::new(viewport_rect.left() + p.x, viewport_rect.top() + p.y))?;
    let tip_px = project_world_to_viewport(view_proj, tip_world, vw, vh)
        .map(|p| Pos2::new(viewport_rect.left() + p.x, viewport_rect.top() + p.y))
        .unwrap_or(handle_px);

    if !viewport_rect.expand(40.0).contains(handle_px) {
        return None;
    }

    // Allocate foreground hit target over the arrow knob so dragging the gizmo NEVER orbits the camera
    let resp = egui::Area::new(Id::unique(id_salt))
        .order(egui::Order::Middle)
        .fixed_pos(handle_px - Vec2::splat(15.0))
        .constrain_to(viewport_rect)
        .show(ui.ctx(), |ui| {
            let (_, r) = ui.allocate_exact_size(Vec2::splat(30.0), Sense::click_and_drag());
            r
        })
        .inner;
    let hovered = resp.hovered() || resp.dragged();

    let painter = ui.painter_at(viewport_rect);
    let shaft_col = if hovered {
        Color32::from_rgb(235, 118, 12)
    } else {
        spec.color
    };

    // Stem from base_world to handle_world
    if let Some(bp) = base_px {
        painter.line_segment([bp, handle_px], Stroke::new(2.2_f32, shaft_col));
        painter.circle_filled(bp, 3.0, shaft_col);
    }

    // Arrowhead cone pointing along +axis
    let dir_2d = tip_px - handle_px;
    let dir_len = dir_2d.length();
    if dir_len > 2.0 {
        let u = dir_2d / dir_len;
        let perp = Vec2::new(-u.y, u.x);
        let arrow_tip = handle_px + u * dir_len.clamp(14.0, 26.0);
        let arrow_base = arrow_tip - u * 11.0;
        let left = arrow_base + perp * 5.2;
        let right = arrow_base - perp * 5.2;
        painter.line_segment([handle_px, arrow_base], Stroke::new(2.6_f32, shaft_col));
        painter.add(Shape::convex_polygon(
            vec![arrow_tip, left, right],
            shaft_col,
            Stroke::new(1.0_f32, Color32::WHITE),
        ));
    }

    // Draggable handle knob
    let knob_r = if hovered { 7.2 } else { 5.8 };
    painter.circle_filled(handle_px, knob_r, shaft_col);
    painter.circle_stroke(handle_px, knob_r, Stroke::new(1.6_f32, Color32::WHITE));

    let raw_state_id = Id::unique((id_salt, "direct_drag_raw_mm"));
    let edit_open_id = Id::unique((id_salt, "on_canvas_edit_open"));
    let edit_just_opened_id = Id::unique((id_salt, "on_canvas_edit_just_opened"));
    let edit_buf_id = Id::unique((id_salt, "on_canvas_edit_buf"));
    let edit_unit_id = Id::unique((id_salt, "on_canvas_edit_unit"));
    let (shift, alt) = ui.input(|i| (i.modifiers.shift, i.modifiers.alt));

    if resp.drag_started_by(egui::PointerButton::Primary) {
        ui.ctx().data_mut(|d| {
            d.insert_temp(raw_state_id, spec.value_mm);
            d.insert_temp(edit_open_id, false);
            d.insert_temp(edit_just_opened_id, false);
        });
    }

    if resp.dragged_by(egui::PointerButton::Primary) {
        let mut raw_mm = ui
            .ctx()
            .data(|d| d.get_temp::<f64>(raw_state_id))
            .unwrap_or(spec.value_mm);

        let d = resp.drag_delta();
        if d.length_sq() > 1e-4 {
            if let Some(delta_raw) = screen_drag_to_axis_delta_mm(
                view_proj,
                vw,
                vh,
                handle_world,
                axis,
                glam::Vec2::new(d.x, d.y),
            ) {
                raw_mm += delta_raw;
                ui.ctx()
                    .data_mut(|data| data.insert_temp(raw_state_id, raw_mm));
            }
        }

        let (snapped_mm, step_mm) = snap_value_mm(raw_mm, shift, alt);

        // Compute exact screen-space px_per_mm along the drag axis for the 2D Overlay Ruler
        if let (Some(s0), Some(s1)) = (
            project_world_to_viewport(view_proj, handle_world, vw, vh),
            project_world_to_viewport(view_proj, handle_world + axis * 10.0, vw, vh),
        ) {
            let axis_px = Vec2::new(s1.x - s0.x, s1.y - s0.y);
            let axis_px_len = axis_px.length();
            if axis_px_len > 1.2 && axis_px_len.is_finite() {
                draw_direct3d_ruler(
                    &painter,
                    viewport_rect,
                    handle_px,
                    axis_px / axis_px_len,
                    axis_px_len / 10.0,
                    snapped_mm,
                    step_mm,
                );
            }
        }

        let snapped_delta = snapped_mm - spec.value_mm;
        if snapped_delta.is_finite() && snapped_delta.abs() > 1e-9 {
            return Some(DragGizmoEdit {
                delta_mm: snapped_delta,
                exact_typed: false,
            });
        }
        return None;
    }

    if resp.drag_stopped() {
        ui.ctx().data_mut(|d| d.remove::<f64>(raw_state_id));
    }

    // Crisp interactive On-Canvas readout pill next to handle:
    // Clicking the pill opens an inline numeric editor directly on the 3D canvas (Enter applies, Esc or blur cancels).
    let tk = crate::ui::theme::active_theme_tokens();
    let mut is_editing = ui
        .ctx()
        .data(|d| d.get_temp::<bool>(edit_open_id))
        .unwrap_or(false);
    let mut just_opened = ui
        .ctx()
        .data(|d| d.get_temp::<bool>(edit_just_opened_id))
        .unwrap_or(false);

    let galley = painter.layout_no_wrap(
        spec.label.clone(),
        FontId::proportional(10.8),
        tk.text_primary,
    );
    let pad = Vec2::new(6.0, 2.5);
    let sz = galley.size() + pad * 2.0;
    let lx = (handle_px.x + 14.0).clamp(
        viewport_rect.left() + 8.0,
        (viewport_rect.right() - sz.x.max(125.0) - 8.0).max(viewport_rect.left() + 8.0),
    );
    let ly = (handle_px.y - sz.y * 0.5).clamp(
        viewport_rect.top() + 8.0,
        (viewport_rect.bottom() - sz.y.max(26.0) - 8.0).max(viewport_rect.top() + 8.0),
    );

    if is_editing {
        // Lock the unit captured when the editor opened so mid-edit MMGS/IPS switches never jump 25.4x
        let unit = ui
            .ctx()
            .data(|d| d.get_temp::<crate::ui::UnitSystem>(edit_unit_id))
            .unwrap_or_else(crate::ui::i18n::active_unit_system);
        let mut buf = ui
            .ctx()
            .data(|d| d.get_temp::<String>(edit_buf_id))
            .unwrap_or_else(|| format_on_canvas_initial_buf(spec.value_mm, unit));
        let mut committed: Option<DragGizmoEdit> = None;

        egui::Area::new(Id::unique((id_salt, "on_canvas_inline_area")))
            .order(egui::Order::Foreground)
            .fixed_pos(Pos2::new(lx, ly - 3.0))
            .constrain_to(viewport_rect)
            .show(ui.ctx(), |ui| {
                egui::Frame::new()
                    .fill(tk.surface_bg)
                    .stroke(Stroke::new(1.5_f32, shaft_col))
                    .corner_radius(4.0)
                    .inner_margin(egui::Margin::symmetric(5, 3))
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            let te = ui.add(
                                egui::TextEdit::singleline(&mut buf)
                                    .desired_width(68.0)
                                    .font(FontId::monospace(11.5)),
                            );
                            if just_opened {
                                te.request_focus();
                                just_opened = false;
                            }
                            ui.label(
                                egui::RichText::new(unit.length_suffix())
                                    .small()
                                    .color(tk.text_muted),
                            );
                            let enter =
                                te.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                            let esc = ui.input(|i| i.key_pressed(egui::Key::Escape));
                            let ok_resp = ui.small_button("OK");
                            let ok_clicked = ok_resp.clicked();
                            let ok_engaged = ok_clicked
                                || ok_resp.hovered()
                                || ok_resp.is_pointer_button_down_on();
                            if enter || ok_clicked {
                                if let Some(new_mm) = parse_on_canvas_value_mm(&buf, unit) {
                                    let d = new_mm - spec.value_mm;
                                    if d.is_finite() && d.abs() > 1e-9 {
                                        committed = Some(DragGizmoEdit {
                                            delta_mm: d,
                                            exact_typed: true,
                                        });
                                    }
                                }
                                is_editing = false;
                            } else if esc || (te.lost_focus() && !ok_engaged) {
                                is_editing = false;
                            }
                        });
                    });
            });

        ui.ctx().data_mut(|d| {
            d.insert_temp(edit_open_id, is_editing);
            d.insert_temp(edit_just_opened_id, just_opened);
            d.insert_temp(edit_buf_id, buf);
        });
        return committed;
    }

    let pill = Rect::from_min_size(Pos2::new(lx, ly), sz);
    let pill_resp = egui::Area::new(Id::unique((id_salt, "on_canvas_pill_hit")))
        .order(egui::Order::Middle)
        .fixed_pos(pill.min)
        .constrain_to(viewport_rect)
        .show(ui.ctx(), |ui| {
            let (_, r) = ui.allocate_exact_size(sz, Sense::click());
            r
        })
        .inner;
    if pill_resp.clicked() {
        let unit = crate::ui::i18n::active_unit_system();
        ui.ctx().data_mut(|d| {
            d.insert_temp(edit_open_id, true);
            d.insert_temp(edit_just_opened_id, true);
            d.insert_temp(edit_unit_id, unit);
            d.insert_temp(
                edit_buf_id,
                format_on_canvas_initial_buf(spec.value_mm, unit),
            );
        });
    }
    let pill_bg = if pill_resp.hovered() {
        tk.hover_bg
    } else {
        tk.surface_bg
    };
    painter.rect_filled(pill, 4.0, pill_bg);
    painter.rect_stroke(
        pill,
        4.0_f32,
        Stroke::new(
            if pill_resp.hovered() {
                1.6_f32
            } else {
                1.2_f32
            },
            shaft_col,
        ),
        egui::StrokeKind::Inside,
    );
    painter.galley(pill.min + pad, galley, tk.text_primary);
    let _ = pill_resp.on_hover_text("Klicken fuer direkte On-Canvas-Zahleneingabe");

    None
}

fn format_on_canvas_initial_buf(value_mm: f64, unit: crate::ui::UnitSystem) -> String {
    let disp = unit.display_from_mm(value_mm);
    match unit {
        crate::ui::UnitSystem::Mm => format!("{disp:.2}"),
        crate::ui::UnitSystem::Inch => format!("{disp:.4}"),
    }
}

/// Parses an On-Canvas typed numeric value (supporting both `.` and German `,` decimal separators)
/// and converts it from the active display [`UnitSystem`] back into millimeters.
pub fn parse_on_canvas_value_mm(raw: &str, unit: crate::ui::UnitSystem) -> Option<f64> {
    let cleaned = raw.trim().replace(',', ".");
    let parsed: f64 = cleaned.parse().ok()?;
    if !parsed.is_finite() {
        return None;
    }
    let mm = unit.to_mm(parsed);
    mm.is_finite().then_some(mm)
}

/// Visual 3D On-Canvas error callout anchored directly to a failing B-Rep edge or face.
#[derive(Debug, Clone)]
pub struct ViewportErrorCallout {
    pub anchor_world: Vec3,
    pub title: String,
    pub detail: String,
    pub repair_button_label: Option<String>,
}

/// Renders a 3D leader line + interactive On-Canvas error recovery callout in `viewport_rect`.
/// Returns `true` if the user clicked the 1-click On-Canvas repair button.
pub fn draw_viewport_error_callout(
    ui: &mut egui::Ui,
    viewport_rect: Rect,
    view_proj: Mat4,
    callout: &ViewportErrorCallout,
    id_salt: &str,
) -> bool {
    let vw = viewport_rect.width().max(1.0);
    let vh = viewport_rect.height().max(1.0);
    let Some(anchor_rel) = project_world_to_viewport(view_proj, callout.anchor_world, vw, vh)
    else {
        return false;
    };
    let anchor_px = Pos2::new(
        viewport_rect.left() + anchor_rel.x,
        viewport_rect.top() + anchor_rel.y,
    );
    if !viewport_rect.expand(40.0).contains(anchor_px) {
        return false;
    }

    let tk = crate::ui::theme::active_theme_tokens();
    let card_w = 235.0_f32;
    let card_h = 68.0_f32;
    let card_x = (anchor_px.x + 28.0).clamp(
        viewport_rect.left() + 10.0,
        (viewport_rect.right() - card_w - 10.0).max(viewport_rect.left() + 10.0),
    );
    let card_y = (anchor_px.y - card_h - 14.0).clamp(
        viewport_rect.top() + 44.0,
        (viewport_rect.bottom() - card_h - 12.0).max(viewport_rect.top() + 44.0),
    );
    let card_pos = Pos2::new(card_x, card_y);

    let painter = ui.painter_at(viewport_rect);
    painter.circle_filled(anchor_px, 5.5, tk.accent_primary);
    painter.circle_stroke(anchor_px, 8.5, Stroke::new(1.5_f32, tk.accent_primary));
    painter.line_segment(
        [anchor_px, Pos2::new(card_pos.x, card_pos.y + card_h * 0.5)],
        Stroke::new(1.5_f32, tk.accent_primary),
    );

    let mut repair_clicked = false;
    egui::Area::new(Id::unique(id_salt))
        .order(egui::Order::Foreground)
        .fixed_pos(card_pos)
        .constrain_to(viewport_rect)
        .show(ui.ctx(), |ui| {
            egui::Frame::new()
                .fill(tk.error_bg)
                .stroke(Stroke::new(1.4_f32, tk.accent_primary))
                .corner_radius(5.0)
                .inner_margin(egui::Margin::same(6))
                .show(ui, |ui| {
                    ui.set_max_width(card_w);
                    ui.colored_label(
                        tk.accent_primary,
                        egui::RichText::new(&callout.title).small().strong(),
                    );
                    ui.label(
                        egui::RichText::new(&callout.detail)
                            .small()
                            .color(tk.text_primary),
                    );
                    if let Some(ref btn_lbl) = callout.repair_button_label {
                        if ui
                            .small_button(egui::RichText::new(btn_lbl).strong())
                            .clicked()
                        {
                            repair_clicked = true;
                        }
                    }
                });
        });

    repair_clicked
}

// ================================================================================================
// 3-Axis Interactive XYZ Triad Gizmo (Direct Component / Plane Translation)
// ================================================================================================

/// Axis or planar handle selected on a 3-axis `TriadGizmoSpec`.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TriadAxis {
    X,
    Y,
    Z,
    PlaneXY,
    PlaneXZ,
    PlaneYZ,
}

#[allow(dead_code)]
impl TriadAxis {
    pub fn short_label(self) -> &'static str {
        match self {
            TriadAxis::X => "X",
            TriadAxis::Y => "Y",
            TriadAxis::Z => "Z",
            TriadAxis::PlaneXY => "XY",
            TriadAxis::PlaneXZ => "XZ",
            TriadAxis::PlaneYZ => "YZ",
        }
    }
}

/// Configuration for rendering an interactive 3-axis X/Y/Z Triad Gizmo.
#[allow(dead_code)]
#[derive(Debug, Clone)]
pub struct TriadGizmoSpec {
    /// World-space origin of the triad.
    pub origin_world: Vec3,
    /// Reference length in world millimeters used for screen-space axis projection.
    pub axis_length_mm: f32,
    /// Optional short label rendered near the triad origin (strictly ASCII + Latin-1).
    pub label: Option<String>,
}

/// Snapped world-space translation delta returned when dragging any triad axis or plane cue.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TriadDelta {
    pub axis: TriadAxis,
    pub delta_world_mm: Vec3,
    pub snap_step_mm: f64,
}

/// Screen-space projection of a triad's origin and its +X, +Y, +Z axis tips inside `viewport_rect`.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TriadProjection {
    pub origin_px: Pos2,
    pub x_tip_px: Option<Pos2>,
    pub y_tip_px: Option<Pos2>,
    pub z_tip_px: Option<Pos2>,
}

/// Projects a triad's origin and +X/+Y/+Z axis tips into `viewport_rect`, normalizing visible
/// arrow screen length into `[42, 66]` px so handles stay crisp and clickable at any zoom level.
#[allow(dead_code)]
pub fn project_triad_axes(
    view_proj: Mat4,
    viewport_rect: Rect,
    origin_world: Vec3,
    axis_length_mm: f32,
) -> Option<TriadProjection> {
    let vw = viewport_rect.width().max(1.0);
    let vh = viewport_rect.height().max(1.0);
    let len_mm = if axis_length_mm.is_finite() && axis_length_mm > 1.0 {
        axis_length_mm
    } else {
        25.0
    };

    let o = project_world_to_viewport(view_proj, origin_world, vw, vh)?;
    let origin_px = Pos2::new(viewport_rect.left() + o.x, viewport_rect.top() + o.y);

    let project_tip = |dir: Vec3| -> Option<Pos2> {
        let tip = project_world_to_viewport(view_proj, origin_world + dir * len_mm, vw, vh)?;
        let tip_px = Pos2::new(viewport_rect.left() + tip.x, viewport_rect.top() + tip.y);
        let delta = tip_px - origin_px;
        let dlen = delta.length();
        if !dlen.is_finite() || dlen < 3.0 {
            return None;
        }
        let clamped_len = dlen.clamp(42.0, 66.0);
        Some(origin_px + (delta / dlen) * clamped_len)
    };

    Some(TriadProjection {
        origin_px,
        x_tip_px: project_tip(Vec3::X),
        y_tip_px: project_tip(Vec3::Y),
        z_tip_px: project_tip(Vec3::Z),
    })
}

/// Renders an interactive 3-axis X (Red), Y (Green), Z (Blue) Triad Gizmo at `spec.origin_world`
/// with draggable axis arrows and XY/XZ/YZ plane-arc cues. Returns `Some(TriadDelta)` on drag.
#[allow(dead_code)]
pub fn draw_triad_gizmo(
    ui: &mut egui::Ui,
    viewport_rect: Rect,
    view_proj: Mat4,
    spec: &TriadGizmoSpec,
    id_salt: &str,
) -> Option<TriadDelta> {
    let proj = project_triad_axes(
        view_proj,
        viewport_rect,
        spec.origin_world,
        spec.axis_length_mm,
    )?;
    if !viewport_rect.expand(48.0).contains(proj.origin_px) {
        return None;
    }

    let vw = viewport_rect.width().max(1.0);
    let vh = viewport_rect.height().max(1.0);
    let painter = ui.painter_at(viewport_rect);
    let (shift, alt) = ui.input(|i| (i.modifiers.shift, i.modifiers.alt));

    let col_x = Color32::from_rgb(214, 38, 38);
    let col_y = Color32::from_rgb(28, 152, 68);
    let col_z = Color32::from_rgb(28, 108, 224);

    let mut result: Option<TriadDelta> = None;

    // 1. Planar XY / XZ / YZ arc cues between pairs of visible axes
    type PlaneSpec<'a> = (
        TriadAxis,
        Option<Pos2>,
        Option<Pos2>,
        Vec3,
        Vec3,
        Color32,
        &'a str,
    );
    let plane_specs: [PlaneSpec<'_>; 3] = [
        (
            TriadAxis::PlaneXY,
            proj.x_tip_px,
            proj.y_tip_px,
            Vec3::X,
            Vec3::Y,
            col_z,
            "plane_xy",
        ),
        (
            TriadAxis::PlaneXZ,
            proj.x_tip_px,
            proj.z_tip_px,
            Vec3::X,
            Vec3::Z,
            col_y,
            "plane_xz",
        ),
        (
            TriadAxis::PlaneYZ,
            proj.y_tip_px,
            proj.z_tip_px,
            Vec3::Y,
            Vec3::Z,
            col_x,
            "plane_yz",
        ),
    ];

    for (plane_axis, tip_a, tip_b, dir_a, dir_b, col, suffix) in plane_specs {
        let (Some(ta), Some(tb)) = (tip_a, tip_b) else {
            continue;
        };
        let va = (ta - proj.origin_px) * 0.44;
        let vb = (tb - proj.origin_px) * 0.44;
        if va.length() < 8.0 || vb.length() < 8.0 {
            continue;
        }

        // Quarter-arc polyline between va and vb
        let segs = 8usize;
        let mut arc_pts = Vec::with_capacity(segs + 1);
        for i in 0..=segs {
            let t = i as f32 / segs as f32;
            let ang = t * std::f32::consts::FRAC_PI_2;
            let pt = proj.origin_px + va * ang.cos() + vb * ang.sin();
            arc_pts.push(pt);
        }
        let mid_pt = arc_pts[segs / 2];

        let plane_resp = egui::Area::new(Id::unique((id_salt, suffix)))
            .order(egui::Order::Middle)
            .fixed_pos(mid_pt - Vec2::splat(9.0))
            .constrain_to(viewport_rect)
            .show(ui.ctx(), |ui| {
                let (_, r) = ui.allocate_exact_size(Vec2::splat(18.0), Sense::click_and_drag());
                r
            })
            .inner;

        let plane_hot = plane_resp.hovered() || plane_resp.dragged();
        let arc_col = if plane_hot {
            Color32::from_rgb(235, 118, 12)
        } else {
            Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 155)
        };
        painter.add(Shape::line(
            arc_pts,
            Stroke::new(if plane_hot { 2.4_f32 } else { 1.5_f32 }, arc_col),
        ));
        painter.circle_filled(mid_pt, if plane_hot { 4.2 } else { 3.0 }, arc_col);

        let accum_id = Id::unique((id_salt, suffix, "accum"));
        if plane_resp.drag_started_by(egui::PointerButton::Primary) {
            ui.ctx()
                .data_mut(|d| d.insert_temp(accum_id, (0.0_f64, 0.0_f64)));
        }
        if plane_resp.dragged_by(egui::PointerButton::Primary) {
            let dpx = plane_resp.drag_delta();
            let (mut acc_a, mut acc_b) = ui
                .ctx()
                .data(|d| d.get_temp::<(f64, f64)>(accum_id))
                .unwrap_or((0.0, 0.0));
            if dpx.length_sq() > 1e-4 {
                let g = glam::Vec2::new(dpx.x, dpx.y);
                if let Some((da, db)) = screen_drag_to_plane_delta_mm(
                    view_proj,
                    vw,
                    vh,
                    spec.origin_world,
                    dir_a,
                    dir_b,
                    g,
                ) {
                    acc_a += da;
                    acc_b += db;
                }
            }
            let (snap_a, step) = snap_value_mm(acc_a, shift, alt);
            let (snap_b, _) = snap_value_mm(acc_b, shift, alt);
            if snap_a.abs() > 1e-9 || snap_b.abs() > 1e-9 {
                acc_a -= snap_a;
                acc_b -= snap_b;
                result = Some(TriadDelta {
                    axis: plane_axis,
                    delta_world_mm: dir_a * (snap_a as f32) + dir_b * (snap_b as f32),
                    snap_step_mm: step,
                });
            }
            ui.ctx()
                .data_mut(|d| d.insert_temp(accum_id, (acc_a, acc_b)));
        }
        if plane_resp.drag_stopped() {
            ui.ctx().data_mut(|d| d.remove::<(f64, f64)>(accum_id));
        }
    }

    // 2. Draggable X / Y / Z Axis Arrows
    let axis_specs: [(TriadAxis, Option<Pos2>, Vec3, Color32, &str); 3] = [
        (TriadAxis::X, proj.x_tip_px, Vec3::X, col_x, "axis_x"),
        (TriadAxis::Y, proj.y_tip_px, Vec3::Y, col_y, "axis_y"),
        (TriadAxis::Z, proj.z_tip_px, Vec3::Z, col_z, "axis_z"),
    ];

    for (axis_kind, tip_opt, dir_world, base_col, suffix) in axis_specs {
        let Some(tip_px) = tip_opt else {
            continue;
        };
        let resp = egui::Area::new(Id::unique((id_salt, suffix)))
            .order(egui::Order::Middle)
            .fixed_pos(tip_px - Vec2::splat(13.0))
            .constrain_to(viewport_rect)
            .show(ui.ctx(), |ui| {
                let (_, r) = ui.allocate_exact_size(Vec2::splat(26.0), Sense::click_and_drag());
                r
            })
            .inner;

        let hot = resp.hovered() || resp.dragged();
        let col = if hot {
            Color32::from_rgb(235, 118, 12)
        } else {
            base_col
        };

        let d2 = tip_px - proj.origin_px;
        let d2_len = d2.length().max(1.0);
        let u = d2 / d2_len;
        let perp = Vec2::new(-u.y, u.x);
        let arrow_base = tip_px - u * 10.5;
        let left = arrow_base + perp * 4.8;
        let right = arrow_base - perp * 4.8;

        painter.line_segment(
            [proj.origin_px, arrow_base],
            Stroke::new(if hot { 3.0_f32 } else { 2.2_f32 }, col),
        );
        painter.add(Shape::convex_polygon(
            vec![tip_px, left, right],
            col,
            Stroke::new(0.9_f32, Color32::WHITE),
        ));
        painter.text(
            tip_px + u * 11.0,
            Align2::CENTER_CENTER,
            axis_kind.short_label(),
            FontId::proportional(10.5),
            col,
        );

        let accum_id = Id::unique((id_salt, suffix, "accum"));
        if resp.drag_started_by(egui::PointerButton::Primary) {
            ui.ctx().data_mut(|d| d.insert_temp(accum_id, 0.0_f64));
        }
        if resp.dragged_by(egui::PointerButton::Primary) {
            let mut acc = ui
                .ctx()
                .data(|d| d.get_temp::<f64>(accum_id))
                .unwrap_or(0.0);
            let dpx = resp.drag_delta();
            if dpx.length_sq() > 1e-4 {
                if let Some(delta_raw) = screen_drag_to_axis_delta_mm(
                    view_proj,
                    vw,
                    vh,
                    spec.origin_world,
                    dir_world,
                    glam::Vec2::new(dpx.x, dpx.y),
                ) {
                    acc += delta_raw;
                }
            }
            let (snapped, step) = snap_value_mm(acc, shift, alt);
            if snapped.abs() > 1e-9 {
                acc -= snapped;
                result = Some(TriadDelta {
                    axis: axis_kind,
                    delta_world_mm: dir_world * (snapped as f32),
                    snap_step_mm: step,
                });
            }
            ui.ctx().data_mut(|d| d.insert_temp(accum_id, acc));

            // Compact live axis badge while dragging
            let badge = format!(
                "{} [Raster {}]",
                axis_kind.short_label(),
                crate::ui::i18n::active_unit_system().format_length(step)
            );
            painter.text(
                tip_px + perp * 14.0,
                Align2::CENTER_CENTER,
                badge,
                FontId::proportional(9.8),
                CAD_NAVY,
            );
        }
        if resp.drag_stopped() {
            ui.ctx().data_mut(|d| d.remove::<f64>(accum_id));
        }
    }

    // 3. Center Origin Sphere + Optional Label
    painter.circle_filled(proj.origin_px, 5.2, Color32::WHITE);
    painter.circle_stroke(proj.origin_px, 5.2, Stroke::new(1.8_f32, CAD_NAVY));

    if let Some(ref lbl) = spec.label {
        if !lbl.is_empty() {
            painter.text(
                proj.origin_px + Vec2::new(0.0, 14.0),
                Align2::CENTER_TOP,
                lbl,
                FontId::proportional(10.0),
                CAD_NAVY,
            );
        }
    }

    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::viewport::camera::{OrbitCamera, ProjectionMode, StandardView};

    #[test]
    fn gizmo_screen_drag_maps_accurately_to_3d_axis_mm() {
        let mut cam = OrbitCamera::default();
        cam.target = Vec3::ZERO;
        cam.distance = 200.0;
        cam.set_standard_view(StandardView::Front);
        let vw = 800.0_f32;
        let vh = 600.0_f32;
        let aspect = vw / vh;

        for mode in [ProjectionMode::Perspective, ProjectionMode::Orthographic] {
            cam.projection = mode;
            let vp = cam.view_proj(aspect);
            let origin = Vec3::new(0.0, 20.0, 0.0);
            let axis = Vec3::Y;

            // Project +15 mm along +Y to exact screen pixels, then feed that pixel delta back into the solver
            let p0 = project_world_to_viewport(vp, origin, vw, vh).unwrap();
            let p1 = project_world_to_viewport(vp, origin + axis * 15.0, vw, vh).unwrap();
            let px_delta = p1 - p0;

            let solved_mm = screen_drag_to_axis_delta_mm(vp, vw, vh, origin, axis, px_delta)
                .expect("vertical axis in Front view must be draggable");
            assert!(
                (solved_mm - 15.0).abs() < 0.05,
                "expected +15.0 mm in {mode:?}, got {solved_mm}"
            );

            // Dragging perpendicular to axis (+X while axis is +Y) must produce ~0 mm delta
            let perp_mm =
                screen_drag_to_axis_delta_mm(vp, vw, vh, origin, axis, glam::Vec2::new(40.0, 0.0))
                    .unwrap();
            assert!(perp_mm.abs() < 1e-3, "perpendicular drag should yield 0 mm");

            // Viewing straight down +Z axis at screen center must cleanly return None (no NaN / blowup)
            let head_on = screen_drag_to_axis_delta_mm(
                vp,
                vw,
                vh,
                Vec3::ZERO,
                Vec3::Z,
                glam::Vec2::new(10.0, 0.0),
            );
            assert!(head_on.is_none(), "head-on axis must safely return None");
        }
    }

    #[test]
    fn snap_value_mm_supports_default_shift_and_alt_precision() {
        // Default: 1.0 mm snap
        assert_eq!(snap_value_mm(12.4, false, false), (12.0, 1.0));
        assert_eq!(snap_value_mm(12.6, false, false), (13.0, 1.0));
        assert_eq!(snap_value_mm(-3.7, false, false), (-4.0, 1.0));

        // Shift: 5.0 mm coarse snap
        assert_eq!(snap_value_mm(12.4, true, false), (10.0, 5.0));
        assert_eq!(snap_value_mm(12.6, true, false), (15.0, 5.0));
        assert_eq!(snap_value_mm(-7.6, true, false), (-10.0, 5.0));

        // Alt: 0.1 mm fine precision
        let (v, step) = snap_value_mm(12.34, false, true);
        assert!((v - 12.3).abs() < 1e-9 && (step - 0.1).abs() < 1e-9);
        let (v2, step2) = snap_value_mm(-0.04, false, true);
        assert_eq!(v2, 0.0);
        assert!((step2 - 0.1).abs() < 1e-9);

        // Non-finite input safely snaps to 0.0
        assert_eq!(snap_value_mm(f64::NAN, false, false), (0.0, 1.0));
        assert_eq!(snap_value_mm(f64::INFINITY, true, false), (0.0, 5.0));
    }

    #[test]
    fn triad_axis_projection_aligns_with_front_and_isometric_views() {
        let viewport_rect = Rect::from_min_size(Pos2::new(100.0, 50.0), Vec2::new(800.0, 600.0));
        let aspect = viewport_rect.width() / viewport_rect.height();

        // Front view: +X goes right (+dx), +Y goes up (-dy), +Z points head-on (so suppressed)
        let mut cam = OrbitCamera::default();
        cam.target = Vec3::ZERO;
        cam.distance = 220.0;
        cam.set_standard_view(StandardView::Front);
        let vp_front = cam.view_proj(aspect);

        let proj = project_triad_axes(vp_front, viewport_rect, Vec3::ZERO, 30.0)
            .expect("origin at center must project");
        let x_tip = proj.x_tip_px.expect("+X must be visible in Front view");
        let y_tip = proj.y_tip_px.expect("+Y must be visible in Front view");
        assert!(x_tip.x > proj.origin_px.x + 35.0, "+X should point right");
        assert!((x_tip.y - proj.origin_px.y).abs() < 2.0);
        assert!(y_tip.y < proj.origin_px.y - 35.0, "+Y should point up");
        assert!((y_tip.x - proj.origin_px.x).abs() < 2.0);
        assert!(
            proj.z_tip_px.is_none(),
            "+Z head-on at center should be omitted"
        );

        // Isometric view: all 3 axes X, Y, Z are clearly visible with normalized screen lengths
        cam.set_standard_view(StandardView::Isometric);
        let vp_iso = cam.view_proj(aspect);
        let iso = project_triad_axes(vp_iso, viewport_rect, Vec3::ZERO, 30.0)
            .expect("isometric origin must project");
        for (name, tip) in [
            ("X", iso.x_tip_px),
            ("Y", iso.y_tip_px),
            ("Z", iso.z_tip_px),
        ] {
            let t = tip.unwrap_or_else(|| panic!("{name} axis must be visible in Isometric view"));
            let len = (t - iso.origin_px).length();
            assert!(
                (41.5..=66.5).contains(&len),
                "{name} arrow screen length should stay clamped in [42, 66] px, got {len}"
            );
        }
    }

    #[test]
    fn parse_on_canvas_value_mm_supports_metric_inch_and_german_comma() {
        use crate::ui::UnitSystem;

        assert_eq!(parse_on_canvas_value_mm("12.5", UnitSystem::Mm), Some(12.5));
        assert_eq!(
            parse_on_canvas_value_mm(" 12,75 ", UnitSystem::Mm),
            Some(12.75)
        );
        let inch_mm = parse_on_canvas_value_mm("1,0", UnitSystem::Inch).expect("1 inch in mm");
        assert!((inch_mm - 25.4).abs() < 1e-9);
        assert_eq!(parse_on_canvas_value_mm("NaN", UnitSystem::Mm), None);
        assert_eq!(parse_on_canvas_value_mm("abc", UnitSystem::Mm), None);
    }

    #[test]
    fn screen_drag_to_plane_delta_mm_recovers_exact_non_orthogonal_isometric_plane_deltas() {
        let mut cam = OrbitCamera::default();
        cam.target = Vec3::ZERO;
        cam.distance = 220.0;
        cam.set_standard_view(StandardView::Isometric);
        let vw = 800.0_f32;
        let vh = 600.0_f32;
        let aspect = vw / vh;
        for mode in [ProjectionMode::Perspective, ProjectionMode::Orthographic] {
            cam.projection = mode;
            let vp = cam.view_proj(aspect);
            let origin = Vec3::new(10.0, 5.0, -8.0);
            let p0 = project_world_to_viewport(vp, origin, vw, vh).unwrap();
            let p1 = project_world_to_viewport(vp, origin + Vec3::X * 12.0 - Vec3::Z * 7.0, vw, vh)
                .unwrap();
            let (dx, dz) =
                screen_drag_to_plane_delta_mm(vp, vw, vh, origin, Vec3::X, Vec3::Z, p1 - p0)
                    .expect("isometric XZ plane drag must invert cleanly");
            assert!(
                (dx - 12.0).abs() < 0.25 && (dz + 7.0).abs() < 0.25,
                "expected (+12, -7) mm in {mode:?}, got ({dx:.3}, {dz:.3})"
            );
        }
    }
}
