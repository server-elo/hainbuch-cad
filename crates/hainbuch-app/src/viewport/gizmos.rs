//! Interactive 3D Direct-Manipulation Drag-Handle Gizmos:
//! Renders a projected 3D axis arrow handle directly inside the 3D viewport for live
//! dragging of `ExtrudeBoss`/`ExtrudeCut` depth, `RefPlane` offset, and `SectionView` plane offset.

use crate::viewport::picking::project_world_to_viewport;
use egui::{Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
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

/// Draws a live 3D drag-arrow gizmo in `viewport_rect` and returns `Some(delta_mm)` while dragged.
pub fn draw_drag_gizmo(
    ui: &mut egui::Ui,
    viewport_rect: Rect,
    view_proj: Mat4,
    spec: &DragGizmoSpec,
    id_salt: &str,
) -> Option<f64> {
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
    let resp = egui::Area::new(egui::Id::new(id_salt))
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

    // Dashed-feel stem from base_world to handle_world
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
        painter.add(egui::Shape::convex_polygon(
            vec![arrow_tip, left, right],
            shaft_col,
            Stroke::new(1.0_f32, Color32::WHITE),
        ));
    }

    // Draggable handle knob
    let knob_r = if hovered { 7.2 } else { 5.8 };
    painter.circle_filled(handle_px, knob_r, shaft_col);
    painter.circle_stroke(handle_px, knob_r, Stroke::new(1.6_f32, Color32::WHITE));

    // Crisp readout pill next to handle
    let galley = painter.layout_no_wrap(
        spec.label.clone(),
        FontId::proportional(10.8),
        Color32::from_rgb(22, 34, 52),
    );
    let pad = Vec2::new(6.0, 2.5);
    let sz = galley.size() + pad * 2.0;
    let lx = (handle_px.x + 14.0)
        .clamp(viewport_rect.left() + 8.0, (viewport_rect.right() - sz.x - 8.0).max(viewport_rect.left() + 8.0));
    let ly = (handle_px.y - sz.y * 0.5)
        .clamp(viewport_rect.top() + 8.0, (viewport_rect.bottom() - sz.y - 8.0).max(viewport_rect.top() + 8.0));
    let pill = Rect::from_min_size(Pos2::new(lx, ly), sz);
    painter.rect_filled(pill, 4.0, Color32::from_rgba_unmultiplied(255, 252, 244, 242));
    painter.rect_stroke(
        pill,
        4.0_f32,
        Stroke::new(1.2_f32, shaft_col),
        egui::StrokeKind::Inside,
    );
    painter.galley(pill.min + pad, galley, Color32::from_rgb(22, 34, 52));

    if resp.dragged_by(egui::PointerButton::Primary) {
        let d = resp.drag_delta();
        if d.length_sq() > 1e-4 {
            return screen_drag_to_axis_delta_mm(
                view_proj,
                vw,
                vh,
                handle_world,
                axis,
                glam::Vec2::new(d.x, d.y),
            );
        }
    }
    None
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
}
