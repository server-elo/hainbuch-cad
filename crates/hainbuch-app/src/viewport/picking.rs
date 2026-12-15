//! BVH-accelerated 3D B-Rep picking (exact faces, occlusion-aware edges, and Window/Crossing marquee).

use crate::viewport::bvh::MeshBvh;
use crate::viewport::camera::OrbitCamera;
use crate::viewport::selection::{MarqueeMode, SelectionFilter};
use glam::{Mat4, Vec2, Vec3, Vec4};
use hainbuch_kernel::RenderMesh;
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, Copy)]
pub struct RayPick {
    pub face_id: Option<u32>,
    pub edge_id: Option<u32>,
    pub hit_point: Vec3,
}

/// Ray-casts against the current B-Rep tessellation using the BVH acceleration structure.
pub fn pick_mesh_bvh(
    mesh: &RenderMesh,
    bvh: &MeshBvh,
    camera: &OrbitCamera,
    u: f32,
    v: f32,
    viewport_w: f32,
    viewport_h: f32,
    prefer_edges: bool,
    filter: SelectionFilter,
) -> Option<RayPick> {
    let aspect = viewport_w / viewport_h.max(1.0);
    let (ray_o, ray_d) = camera.screen_ray(u, v, aspect);

    // 1. O(log N) BVH ray-triangle intersection for exact B-Rep faces
    let (best_t, best_face) = match bvh.raycast(mesh, ray_o, ray_d) {
        Some((t, f)) => (t, Some(f)),
        None => (f32::MAX, None),
    };

    // 2. Occlusion-aware screen-space proximity test for exact B-Rep edges
    let mut best_edge: Option<u32> = None;
    let mut best_edge_pt = Vec3::ZERO;

    if filter != SelectionFilter::FacesOnly && filter != SelectionFilter::Body {
        let vp = camera.view_proj(aspect);
        let cursor_px = Vec2::new(u * viewport_w, v * viewport_h);
        let max_px_dist = if prefer_edges || filter == SelectionFilter::EdgesOnly {
            10.5
        } else {
            6.5
        };
        let mut best_edge_score = max_px_dist;

        let seg_count = mesh.edge_positions.len() / 2;
        for s in 0..seg_count {
            let a = Vec3::from_array(mesh.edge_positions[2 * s]);
            let b = Vec3::from_array(mesh.edge_positions[2 * s + 1]);
            let Some((sa, _)) = project_px(vp, a, viewport_w, viewport_h) else {
                continue;
            };
            let Some((sb, _)) = project_px(vp, b, viewport_w, viewport_h) else {
                continue;
            };

            let (dist_px, frac) = point_segment_dist_2d(cursor_px, sa, sb);
            if dist_px < best_edge_score {
                let pt3 = a.lerp(b, frac);
                let t_edge = (pt3 - ray_o).dot(ray_d);
                // Ignore back-side edges occluded behind the front hit face
                if best_face.is_some() && t_edge > best_t + camera.distance * 0.014 {
                    continue;
                }
                best_edge_score = dist_px;
                best_edge = Some(mesh.edge_segment_ids[2 * s]);
                best_edge_pt = pt3;
            }
        }
    }

    if prefer_edges || filter == SelectionFilter::EdgesOnly {
        if let Some(eid) = best_edge {
            return Some(RayPick {
                face_id: best_face,
                edge_id: Some(eid),
                hit_point: best_edge_pt,
            });
        }
        if filter == SelectionFilter::EdgesOnly {
            return None;
        }
    }

    if let Some(fid) = best_face {
        Some(RayPick {
            face_id: Some(fid),
            edge_id: best_edge,
            hit_point: ray_o + ray_d * best_t,
        })
    } else {
        best_edge.map(|eid| RayPick {
            face_id: None,
            edge_id: Some(eid),
            hit_point: best_edge_pt,
        })
    }
}

/// Window (enclosed) or Crossing (intersecting) 2D marquee box selection over B-Rep faces & edges.
/// `box_min_px` and `box_max_px` are viewport-relative pixel coordinates.
pub fn pick_marquee(
    mesh: &RenderMesh,
    camera: &OrbitCamera,
    viewport_w: f32,
    viewport_h: f32,
    box_min_px: Vec2,
    box_max_px: Vec2,
    mode: MarqueeMode,
) -> (Vec<u32>, Vec<u32>) {
    let aspect = viewport_w / viewport_h.max(1.0);
    let vp = camera.view_proj(aspect);

    let in_box = |p: Vec2| -> bool {
        p.x >= box_min_px.x && p.x <= box_max_px.x && p.y >= box_min_px.y && p.y <= box_max_px.y
    };

    // Faces: track whether every vertex is inside (Window) or any vertex is inside (Crossing)
    let mut face_any: HashSet<u32> = HashSet::new();
    let mut face_all: HashMap<u32, bool> = HashMap::new();
    for (idx, &pos) in mesh.positions.iter().enumerate() {
        let fid = mesh.vert_face_ids[idx];
        if fid == 0 {
            continue;
        }
        let inside = project_px(vp, Vec3::from_array(pos), viewport_w, viewport_h)
            .map(|(p, _)| in_box(p))
            .unwrap_or(false);
        if inside {
            face_any.insert(fid);
        }
        let entry = face_all.entry(fid).or_insert(true);
        *entry &= inside;
    }

    let mut selected_faces: Vec<u32> = match mode {
        MarqueeMode::Window => face_all
            .into_iter()
            .filter_map(|(fid, all_in)| all_in.then_some(fid))
            .collect(),
        MarqueeMode::Crossing => face_any.into_iter().collect(),
    };
    selected_faces.sort_unstable();

    // Edges: Window = all segment endpoints inside; Crossing = any segment intersects box
    let mut edge_any: HashSet<u32> = HashSet::new();
    let mut edge_all: HashMap<u32, bool> = HashMap::new();
    let seg_count = mesh.edge_positions.len() / 2;
    for s in 0..seg_count {
        let eid = mesh.edge_segment_ids[2 * s];
        if eid == 0 {
            continue;
        }
        let pa = project_px(
            vp,
            Vec3::from_array(mesh.edge_positions[2 * s]),
            viewport_w,
            viewport_h,
        );
        let pb = project_px(
            vp,
            Vec3::from_array(mesh.edge_positions[2 * s + 1]),
            viewport_w,
            viewport_h,
        );
        let (a_in, b_in, cross) = match (pa, pb) {
            (Some((sa, _)), Some((sb, _))) => {
                let ia = in_box(sa);
                let ib = in_box(sb);
                let cr = ia || ib || seg_intersects_rect(sa, sb, box_min_px, box_max_px);
                (ia, ib, cr)
            }
            _ => (false, false, false),
        };
        if cross {
            edge_any.insert(eid);
        }
        let entry = edge_all.entry(eid).or_insert(true);
        *entry &= a_in && b_in;
    }

    let mut selected_edges: Vec<u32> = match mode {
        MarqueeMode::Window => edge_all
            .into_iter()
            .filter_map(|(eid, all_in)| all_in.then_some(eid))
            .collect(),
        MarqueeMode::Crossing => edge_any.into_iter().collect(),
    };
    selected_edges.sort_unstable();

    (selected_faces, selected_edges)
}

fn project_px(vp: Mat4, p: Vec3, w: f32, h: f32) -> Option<(Vec2, f32)> {
    let clip = vp * Vec4::new(p.x, p.y, p.z, 1.0);
    if clip.w <= 1e-5 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    if ndc.z < 0.0 || ndc.z > 1.0 {
        return None;
    }
    let sx = (ndc.x * 0.5 + 0.5) * w;
    let sy = (0.5 - ndc.y * 0.5) * h;
    Some((Vec2::new(sx, sy), ndc.z))
}

fn point_segment_dist_2d(p: Vec2, a: Vec2, b: Vec2) -> (f32, f32) {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 < 1e-6 {
        return (p.distance(a), 0.0);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    let proj = a + ab * t;
    (p.distance(proj), t)
}

fn seg_intersects_rect(a: Vec2, b: Vec2, rmin: Vec2, rmax: Vec2) -> bool {
    let d = b - a;
    let mut t0 = 0.0_f32;
    let mut t1 = 1.0_f32;
    for (p, q) in [
        (-d.x, a.x - rmin.x),
        (d.x, rmax.x - a.x),
        (-d.y, a.y - rmin.y),
        (d.y, rmax.y - a.y),
    ] {
        if p.abs() < 1e-6 {
            if q < 0.0 {
                return false;
            }
        } else {
            let r = q / p;
            if p < 0.0 {
                if r > t1 {
                    return false;
                }
                if r > t0 {
                    t0 = r;
                }
            } else {
                if r < t0 {
                    return false;
                }
                if r < t1 {
                    t1 = r;
                }
            }
        }
    }
    t0 <= t1
}
