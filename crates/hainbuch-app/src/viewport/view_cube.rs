//! Interactive 3D Projected View Cube & Coordinate Axis Triad in the top-right corner
//! of the 3D viewport (SOLIDWORKS / Fusion 360 style).

use crate::viewport::camera::{OrbitCamera, StandardView};
use egui::{Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use glam::{Mat3, Vec3};

struct CubeFace {
    label: &'static str,
    view: StandardView,
    normal: Vec3,
    verts: [Vec3; 4],
    base_col: Color32,
}

/// Renders an interactive 3D View Cube + XYZ triad in the top-right corner of `viewport_rect`.
/// Supports clicking faces to snap views, clicking the Home/Iso button, or dragging the cube to orbit.
pub fn draw_view_cube(ui: &mut egui::Ui, viewport_rect: Rect, camera: &mut OrbitCamera) {
    let cube_size = if viewport_rect.width() < 560.0 { 94.0 } else { 112.0 };
    let top_offset = if viewport_rect.width() < 580.0 { 66.0 } else { 46.0 };
    let cube_rect = Rect::from_min_size(
        Pos2::new(
            viewport_rect.right() - cube_size - 12.0,
            viewport_rect.top() + top_offset,
        ),
        Vec2::new(cube_size, cube_size + 22.0),
    );

    let resp = ui.allocate_rect(cube_rect, Sense::click_and_drag());
    if resp.dragged_by(egui::PointerButton::Primary) {
        let d = resp.drag_delta();
        camera.orbit(d.x * 1.4, d.y * 1.4);
    }

    let painter = ui.painter_at(cube_rect);
    let center = Pos2::new(cube_rect.center().x, cube_rect.top() + cube_size * 0.5);

    // Subtle glass pill backdrop
    painter.rect_filled(
        cube_rect,
        8.0,
        Color32::from_rgba_unmultiplied(248, 250, 253, 210),
    );
    painter.rect_stroke(
        cube_rect,
        8.0_f32,
        Stroke::new(1.0_f32, Color32::from_rgb(208, 214, 224)),
        egui::StrokeKind::Inside,
    );

    // Build rotation matrix matching OrbitCamera's view orientation
    let view = camera.view_matrix();
    let rot = Mat3::from_mat4(view);

    let r = 0.92_f32;
    let faces = [
        CubeFace {
            label: "VORNE",
            view: StandardView::Front,
            normal: Vec3::Z,
            verts: [
                Vec3::new(-r, -r, r),
                Vec3::new(r, -r, r),
                Vec3::new(r, r, r),
                Vec3::new(-r, r, r),
            ],
            base_col: Color32::from_rgb(236, 241, 248),
        },
        CubeFace {
            label: "HINTEN",
            view: StandardView::Back,
            normal: -Vec3::Z,
            verts: [
                Vec3::new(r, -r, -r),
                Vec3::new(-r, -r, -r),
                Vec3::new(-r, r, -r),
                Vec3::new(r, r, -r),
            ],
            base_col: Color32::from_rgb(225, 232, 242),
        },
        CubeFace {
            label: "RECHTS",
            view: StandardView::Right,
            normal: Vec3::X,
            verts: [
                Vec3::new(r, -r, r),
                Vec3::new(r, -r, -r),
                Vec3::new(r, r, -r),
                Vec3::new(r, r, r),
            ],
            base_col: Color32::from_rgb(232, 238, 246),
        },
        CubeFace {
            label: "LINKS",
            view: StandardView::Left,
            normal: -Vec3::X,
            verts: [
                Vec3::new(-r, -r, -r),
                Vec3::new(-r, -r, r),
                Vec3::new(-r, r, r),
                Vec3::new(-r, r, -r),
            ],
            base_col: Color32::from_rgb(228, 234, 244),
        },
        CubeFace {
            label: "OBEN",
            view: StandardView::Top,
            normal: Vec3::Y,
            verts: [
                Vec3::new(-r, r, r),
                Vec3::new(r, r, r),
                Vec3::new(r, r, -r),
                Vec3::new(-r, r, -r),
            ],
            base_col: Color32::from_rgb(245, 248, 252),
        },
        CubeFace {
            label: "UNTEN",
            view: StandardView::Bottom,
            normal: -Vec3::Y,
            verts: [
                Vec3::new(-r, -r, -r),
                Vec3::new(r, -r, -r),
                Vec3::new(r, -r, r),
                Vec3::new(-r, -r, r),
            ],
            base_col: Color32::from_rgb(218, 224, 234),
        },
    ];

    let scale = if cube_size < 100.0 { 25.0_f32 } else { 30.0_f32 };
    let project = |p: Vec3| -> Pos2 {
        let q = rot * p;
        let persp = 4.5 / (4.5 - q.z);
        Pos2::new(center.x + q.x * scale * persp, center.y - q.y * scale * persp)
    };

    let mut visible: Vec<(f32, &CubeFace, Vec<Pos2>, Pos2)> = Vec::new();
    for f in &faces {
        let n_cam = rot * f.normal;
        if n_cam.z > 0.05 {
            let pts: Vec<Pos2> = f.verts.iter().map(|&v| project(v)).collect();
            let c2 = project(f.normal * r);
            visible.push((n_cam.z, f, pts, c2));
        }
    }
    visible.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    let hover_pos = resp.hover_pos();
    let clicked = resp.clicked_by(egui::PointerButton::Primary);
    let mut hovered_view: Option<StandardView> = None;

    for &(nz, f, ref pts, c2) in &visible {
        let is_hov = hover_pos
            .map(|hp| point_in_quad(hp, pts))
            .unwrap_or(false);
        if is_hov {
            hovered_view = Some(f.view);
        }
        let fill = if is_hov {
            Color32::from_rgb(218, 234, 254)
        } else {
            let shade = (0.86 + 0.14 * nz).clamp(0.75, 1.0);
            Color32::from_rgb(
                (f.base_col.r() as f32 * shade) as u8,
                (f.base_col.g() as f32 * shade) as u8,
                (f.base_col.b() as f32 * shade) as u8,
            )
        };
        painter.add(egui::Shape::convex_polygon(
            pts.clone(),
            fill,
            Stroke::new(1.1_f32, Color32::from_rgb(105, 118, 138)),
        ));
        if nz > 0.25 {
            painter.text(
                c2,
                egui::Align2::CENTER_CENTER,
                f.label,
                FontId::proportional(8.5),
                if is_hov {
                    Color32::from_rgb(209, 18, 26)
                } else {
                    Color32::from_rgb(35, 45, 62)
                },
            );
        }
    }

    if clicked {
        if let Some(v) = hovered_view {
            camera.set_standard_view(v);
        } else if let Some(hp) = hover_pos {
            // Clicking ISO corner chip in bottom-bar of cube widget
            if hp.y > cube_rect.bottom() - 22.0 {
                camera.set_standard_view(StandardView::Isometric);
            }
        }
    }

    // Mini RGB XYZ Triad inside bottom strip of View Cube
    let triad_o = Pos2::new(cube_rect.left() + 22.0, cube_rect.bottom() - 12.0);
    for (axis, col, lbl) in [
        (Vec3::X, Color32::from_rgb(209, 28, 36), "X"),
        (Vec3::Y, Color32::from_rgb(28, 148, 68), "Y"),
        (Vec3::Z, Color32::from_rgb(28, 102, 214), "Z"),
    ] {
        let q = rot * axis;
        let tip = Pos2::new(triad_o.x + q.x * 11.0, triad_o.y - q.y * 11.0);
        painter.line_segment([triad_o, tip], Stroke::new(1.6_f32, col));
        painter.text(
            Pos2::new(tip.x + q.x * 4.5, tip.y - q.y * 4.5),
            egui::Align2::CENTER_CENTER,
            lbl,
            FontId::proportional(8.0),
            col,
        );
    }

    // ISO quick-snap label bottom-right of View Cube
    let iso_pos = Pos2::new(cube_rect.right() - 22.0, cube_rect.bottom() - 11.0);
    let iso_hov = hover_pos
        .map(|hp| hp.y > cube_rect.bottom() - 22.0 && hp.x > cube_rect.center().x)
        .unwrap_or(false);
    painter.text(
        iso_pos,
        egui::Align2::CENTER_CENTER,
        "ISO",
        FontId::proportional(9.5),
        if iso_hov {
            Color32::from_rgb(209, 18, 26)
        } else {
            Color32::from_rgb(55, 68, 88)
        },
    );
}

fn point_in_quad(p: Pos2, q: &[Pos2]) -> bool {
    if q.len() != 4 {
        return false;
    }
    let mut pos = 0;
    let mut neg = 0;
    for i in 0..4 {
        let a = q[i];
        let b = q[(i + 1) % 4];
        let cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        if cross > 0.0 {
            pos += 1;
        } else if cross < 0.0 {
            neg += 1;
        }
    }
    pos == 4 || neg == 4
}
