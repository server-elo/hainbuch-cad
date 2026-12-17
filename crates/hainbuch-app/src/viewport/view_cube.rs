//! Interactive 26-Hotzone 3D Projected View Cube & Coordinate Axis Triad (top-right corner
//! of the 3D viewport, SOLIDWORKS / Fusion 360 style):
//! - 6 clickable faces (Vorne, Hinten, Rechts, Links, Oben, Unten)
//! - 12 clickable edges (45-deg dimetric views)
//! - 8 clickable corners (all 8 true isometric octants)
//! - Drag to orbit, plus crisp RGB XYZ triad, ISO reset & Persp/Ortho toggle.

use crate::viewport::camera::{OrbitCamera, ProjectionMode, StandardView};
use egui::{Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use glam::{Mat3, Vec3};

struct CubeFace {
    label: &'static str,
    view: StandardView,
    normal: Vec3,
    verts: [Vec3; 4],
    base_col: Color32,
}

#[derive(Clone, Copy)]
enum Hotzone {
    Face(StandardView),
    Direction(Vec3, &'static str),
}

const CUBE_EDGES: [([i8; 3], [i8; 3], &str); 12] = [
    ([-1, 1, 1], [1, 1, 1], "Oben/Vorne"),
    ([-1, -1, 1], [1, -1, 1], "Unten/Vorne"),
    ([-1, 1, -1], [1, 1, -1], "Oben/Hinten"),
    ([-1, -1, -1], [1, -1, -1], "Unten/Hinten"),
    ([1, -1, 1], [1, 1, 1], "Rechts/Vorne"),
    ([-1, -1, 1], [-1, 1, 1], "Links/Vorne"),
    ([1, -1, -1], [1, 1, -1], "Rechts/Hinten"),
    ([-1, -1, -1], [-1, 1, -1], "Links/Hinten"),
    ([1, 1, -1], [1, 1, 1], "Oben/Rechts"),
    ([-1, 1, -1], [-1, 1, 1], "Oben/Links"),
    ([1, -1, -1], [1, -1, 1], "Unten/Rechts"),
    ([-1, -1, -1], [-1, -1, 1], "Unten/Links"),
];

const CUBE_CORNERS: [([i8; 3], &str); 8] = [
    ([1, 1, 1], "ISO V/O/R"),
    ([-1, 1, 1], "ISO V/O/L"),
    ([1, -1, 1], "ISO V/U/R"),
    ([-1, -1, 1], "ISO V/U/L"),
    ([1, 1, -1], "ISO H/O/R"),
    ([-1, 1, -1], "ISO H/O/L"),
    ([1, -1, -1], "ISO H/U/R"),
    ([-1, -1, -1], "ISO H/U/L"),
];

/// Renders an interactive 26-hotzone 3D View Cube + XYZ triad in the top-right corner of `viewport_rect`.
pub fn draw_view_cube(ui: &mut egui::Ui, viewport_rect: Rect, camera: &mut OrbitCamera) {
    let cube_size = if viewport_rect.width() < 560.0 {
        98.0
    } else {
        116.0
    };
    let top_offset = if viewport_rect.width() < 580.0 {
        66.0
    } else {
        46.0
    };
    let cube_rect = Rect::from_min_size(
        Pos2::new(
            viewport_rect.right() - cube_size - 12.0,
            viewport_rect.top() + top_offset,
        ),
        Vec2::new(cube_size, cube_size + 24.0),
    );

    let resp = ui.allocate_rect(cube_rect, Sense::click_and_drag());
    if resp.dragged_by(egui::PointerButton::Primary) {
        let d = resp.drag_delta();
        camera.orbit(d.x * 1.4, d.y * 1.4);
    }

    let painter = ui.painter_at(cube_rect);
    let center = Pos2::new(cube_rect.center().x, cube_rect.top() + cube_size * 0.5);

    // Clean industrial card backdrop
    painter.rect_filled(
        cube_rect,
        8.0,
        Color32::from_rgba_unmultiplied(248, 250, 253, 224),
    );
    painter.rect_stroke(
        cube_rect,
        8.0_f32,
        Stroke::new(1.0_f32, Color32::from_rgb(202, 210, 222)),
        egui::StrokeKind::Inside,
    );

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

    let scale = if cube_size < 104.0 {
        25.5_f32
    } else {
        30.5_f32
    };
    let project = |p: Vec3| -> (Pos2, f32) {
        let q = rot * p;
        let persp = 4.5 / (4.5 - q.z);
        (
            Pos2::new(
                center.x + q.x * scale * persp,
                center.y - q.y * scale * persp,
            ),
            q.z,
        )
    };

    let mut visible: Vec<(f32, &CubeFace, Vec<Pos2>, Pos2)> = Vec::new();
    for f in &faces {
        let n_cam = rot * f.normal;
        if n_cam.z > 0.05 {
            let pts: Vec<Pos2> = f.verts.iter().map(|&v| project(v).0).collect();
            let (c2, _) = project(f.normal * r);
            visible.push((n_cam.z, f, pts, c2));
        }
    }
    visible.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    let hover_pos = resp.hover_pos();
    let clicked = resp.clicked_by(egui::PointerButton::Primary);

    // 1. Check highest-priority hotzones: 8 front-facing Corners -> 12 front-facing Edges -> 6 Faces
    let mut active_hotzone: Option<Hotzone> = None;
    let mut hovered_corner_pos: Option<Pos2> = None;
    let mut hovered_edge_seg: Option<(Pos2, Pos2)> = None;
    let mut hovered_face_view: Option<StandardView> = None;

    if let Some(hp) = hover_pos {
        if hp.y < cube_rect.bottom() - 24.0 {
            // Check 8 corners
            let mut best_c_dist = 7.5_f32;
            let mut best_c_z = f32::NEG_INFINITY;
            for (c_xyz, lbl) in CUBE_CORNERS {
                let dir = Vec3::new(c_xyz[0] as f32, c_xyz[1] as f32, c_xyz[2] as f32);
                let (p2, z) = project(dir * r);
                if z < -0.15 {
                    continue;
                }
                let d = p2.distance(hp);
                if d < best_c_dist && (d < best_c_dist - 1.5 || z > best_c_z) {
                    best_c_dist = d;
                    best_c_z = z;
                    hovered_corner_pos = Some(p2);
                    active_hotzone = Some(Hotzone::Direction(dir, lbl));
                }
            }

            // Check 12 edges if no corner hovered
            if active_hotzone.is_none() {
                let mut best_e_dist = 5.5_f32;
                let mut best_e_z = f32::NEG_INFINITY;
                for (a_xyz, b_xyz, lbl) in CUBE_EDGES {
                    let va = Vec3::new(a_xyz[0] as f32, a_xyz[1] as f32, a_xyz[2] as f32) * r;
                    let vb = Vec3::new(b_xyz[0] as f32, b_xyz[1] as f32, b_xyz[2] as f32) * r;
                    let mid = (va + vb) * 0.5;
                    let (_, mz) = project(mid);
                    if mz < 0.0 {
                        continue;
                    }
                    let (pa, _) = project(va);
                    let (pb, _) = project(vb);
                    // Only trigger on the inner 70% of edge so corners stay crisp
                    let (d, t) = point_seg_dist(hp, pa, pb);
                    if (0.16..=0.84).contains(&t) && d < best_e_dist && mz > best_e_z - 0.1 {
                        best_e_dist = d;
                        best_e_z = mz;
                        hovered_edge_seg = Some((pa, pb));
                        active_hotzone = Some(Hotzone::Direction(mid, lbl));
                    }
                }
            }

            // Check 6 faces if neither corner nor edge hovered
            if active_hotzone.is_none() {
                for &(_, f, ref pts, _) in visible.iter().rev() {
                    if point_in_quad(hp, pts) {
                        hovered_face_view = Some(f.view);
                        active_hotzone = Some(Hotzone::Face(f.view));
                        break;
                    }
                }
            }
        }
    }

    // 2. Draw visible faces back-to-front
    for &(nz, f, ref pts, c2) in &visible {
        let is_hov = hovered_face_view == Some(f.view);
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
                FontId::proportional(8.2),
                if is_hov {
                    Color32::from_rgb(209, 18, 26)
                } else {
                    Color32::from_rgb(35, 45, 62)
                },
            );
        }
    }

    // 3. Draw highlighted edge or corner hotzone overlay + label chip
    if let Some((pa, pb)) = hovered_edge_seg {
        painter.line_segment(
            [pa, pb],
            Stroke::new(3.2_f32, Color32::from_rgb(209, 18, 26)),
        );
    }
    if let Some(cp) = hovered_corner_pos {
        painter.circle_filled(cp, 4.8, Color32::from_rgb(209, 18, 26));
        painter.circle_stroke(cp, 4.8, Stroke::new(1.2_f32, Color32::WHITE));
    }
    if let Some(Hotzone::Direction(_, lbl)) = active_hotzone {
        painter.text(
            Pos2::new(cube_rect.center().x, cube_rect.top() + 8.5),
            egui::Align2::CENTER_CENTER,
            lbl,
            FontId::proportional(8.0),
            Color32::from_rgb(209, 18, 26),
        );
    }

    // 4. Bottom control bar: RGB XYZ Triad | P/O Toggle | ISO
    let bar_y = cube_rect.bottom() - 12.0;
    let triad_o = Pos2::new(cube_rect.left() + 18.0, bar_y);
    for (axis, col, lbl) in [
        (Vec3::X, Color32::from_rgb(209, 28, 36), "X"),
        (Vec3::Y, Color32::from_rgb(28, 148, 68), "Y"),
        (Vec3::Z, Color32::from_rgb(28, 102, 214), "Z"),
    ] {
        let q = rot * axis;
        let tip = Pos2::new(triad_o.x + q.x * 10.5, triad_o.y - q.y * 10.5);
        painter.line_segment([triad_o, tip], Stroke::new(1.6_f32, col));
        painter.text(
            Pos2::new(tip.x + q.x * 4.5, tip.y - q.y * 4.5),
            egui::Align2::CENTER_CENTER,
            lbl,
            FontId::proportional(7.8),
            col,
        );
    }

    let proj_rect = Rect::from_center_size(
        Pos2::new(cube_rect.center().x + 12.0, bar_y),
        Vec2::new(34.0, 16.0),
    );
    let iso_rect = Rect::from_center_size(
        Pos2::new(cube_rect.right() - 17.0, bar_y),
        Vec2::new(26.0, 16.0),
    );
    let proj_hov = hover_pos.map(|hp| proj_rect.contains(hp)).unwrap_or(false);
    let iso_hov = hover_pos.map(|hp| iso_rect.contains(hp)).unwrap_or(false);

    painter.rect_filled(
        proj_rect,
        3.0,
        if proj_hov || camera.projection == ProjectionMode::Orthographic {
            Color32::from_rgb(224, 236, 252)
        } else {
            Color32::from_rgb(236, 240, 246)
        },
    );
    painter.text(
        proj_rect.center(),
        egui::Align2::CENTER_CENTER,
        camera.projection.short_label(),
        FontId::proportional(8.2),
        if proj_hov || camera.projection == ProjectionMode::Orthographic {
            Color32::from_rgb(20, 82, 180)
        } else {
            Color32::from_rgb(55, 68, 88)
        },
    );

    painter.text(
        iso_rect.center(),
        egui::Align2::CENTER_CENTER,
        "ISO",
        FontId::proportional(9.0),
        if iso_hov {
            Color32::from_rgb(209, 18, 26)
        } else {
            Color32::from_rgb(55, 68, 88)
        },
    );

    // 5. Handle primary clicks cleanly (smooth ease-in-out camera transitions)
    if clicked {
        if proj_hov {
            camera.projection = camera.projection.toggle();
        } else if iso_hov {
            camera.transition_to_standard_view(StandardView::Isometric);
        } else if let Some(hz) = active_hotzone {
            match hz {
                Hotzone::Face(v) => camera.transition_to_standard_view(v),
                Hotzone::Direction(dir, _) => camera.transition_to_direction(dir),
            }
        }
    }
}

fn point_seg_dist(p: Pos2, a: Pos2, b: Pos2) -> (f32, f32) {
    let ab = b - a;
    let len2 = ab.length_sq();
    if len2 < 1e-6 {
        return (p.distance(a), 0.0);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    let proj = a + ab * t;
    (p.distance(proj), t)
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
