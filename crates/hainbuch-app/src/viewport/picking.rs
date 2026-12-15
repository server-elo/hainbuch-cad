//! BVH-accelerated 3D B-Rep picking (exact faces, occlusion-aware edges, and Window/Crossing marquee).

use crate::viewport::bvh::MeshBvh;
use crate::viewport::camera::OrbitCamera;
use crate::viewport::selection::{MarqueeMode, SelectionFilter};
use glam::{Mat4, Vec2, Vec3, Vec4};
use hainbuch_core::{BasePlane, FeatureId, ResolvedRefPlane};
use hainbuch_kernel::RenderMesh;
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlaneTarget {
    Standard(BasePlane),
    Feature(FeatureId),
}

#[derive(Debug, Clone, Copy)]
pub struct PlanePick {
    pub target: PlaneTarget,
    pub t: f32,
    pub on_border: bool,
}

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

/// Returns ALL visible `ResolvedRefPlane` hits under cursor `(u, v)` ordered by selection priority:
/// - In `planes_only` mode, interior hits are first-class and sorted strictly by distance `t`.
/// - In normal mode, hits near a plane border rank ahead of interior hits so overlapping borders are easy to pick.
pub fn pick_ref_planes_all(
    planes: &[ResolvedRefPlane],
    half_size: f32,
    camera: &OrbitCamera,
    u: f32,
    v: f32,
    viewport_w: f32,
    viewport_h: f32,
    planes_only: bool,
) -> Vec<PlanePick> {
    let aspect = viewport_w / viewport_h.max(1.0);
    let (ray_o, ray_d) = camera.screen_ray(u, v, aspect);
    let border_thresh = half_size * 0.78;
    let mut hits: Vec<PlanePick> = Vec::new();

    for plane in planes {
        if !plane.visible {
            continue;
        }
        let target = if let Some(fid) = plane.feature_id {
            PlaneTarget::Feature(fid)
        } else if let Some(bp) = plane.base_plane {
            PlaneTarget::Standard(bp)
        } else {
            continue;
        };

        let origin = Vec3::new(
            plane.frame.origin[0] as f32,
            plane.frame.origin[1] as f32,
            plane.frame.origin[2] as f32,
        );
        let normal = Vec3::new(
            plane.frame.normal[0] as f32,
            plane.frame.normal[1] as f32,
            plane.frame.normal[2] as f32,
        );
        let denom = ray_d.dot(normal);
        if denom.abs() < 1e-5 {
            continue;
        }
        let t = (origin - ray_o).dot(normal) / denom;
        if t <= 0.0 || !t.is_finite() {
            continue;
        }
        let hit = ray_o + ray_d * t;
        let rel = hit - origin;
        let u_ax = Vec3::new(
            plane.frame.u_axis[0] as f32,
            plane.frame.u_axis[1] as f32,
            plane.frame.u_axis[2] as f32,
        );
        let v_ax = Vec3::new(
            plane.frame.v_axis[0] as f32,
            plane.frame.v_axis[1] as f32,
            plane.frame.v_axis[2] as f32,
        );
        let lu = rel.dot(u_ax);
        let lv = rel.dot(v_ax);
        if lu.abs() > half_size || lv.abs() > half_size {
            continue;
        }
        let on_border = lu.abs() >= border_thresh || lv.abs() >= border_thresh;
        hits.push(PlanePick {
            target,
            t,
            on_border,
        });
    }

    hits.sort_by(|a, b| {
        if !planes_only && a.on_border != b.on_border {
            b.on_border.cmp(&a.on_border)
        } else {
            a.t.partial_cmp(&b.t).unwrap_or(std::cmp::Ordering::Equal)
        }
    });
    hits
}

/// Convenience helper returning the highest-priority visible reference plane hit under cursor.
#[cfg(test)]
pub fn pick_ref_plane(
    planes: &[ResolvedRefPlane],
    half_size: f32,
    camera: &OrbitCamera,
    u: f32,
    v: f32,
    viewport_w: f32,
    viewport_h: f32,
) -> Option<PlanePick> {
    pick_ref_planes_all(planes, half_size, camera, u, v, viewport_w, viewport_h, false)
        .into_iter()
        .next()
}

/// Projects a 3D world point to viewport-relative pixel coordinates (returns `None` if behind camera).
pub fn project_world_to_viewport(vp: Mat4, p: Vec3, w: f32, h: f32) -> Option<Vec2> {
    project_px(vp, p, w, h).map(|(pt, _)| pt)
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::viewport::camera::{ProjectionMode, StandardView};
    use hainbuch_core::PartDocument;

    #[test]
    fn ray_picks_visible_ref_plane_in_perspective_and_orthographic_modes() {
        let doc = PartDocument::empty("PickPlaneTest");
        let out = doc.rebuild(0.2);
        let mut cam = OrbitCamera::default();
        cam.target = Vec3::ZERO;
        cam.distance = 220.0;
        cam.set_standard_view(StandardView::Front);

        for mode in [ProjectionMode::Perspective, ProjectionMode::Orthographic] {
            cam.projection = mode;
            let hit = pick_ref_plane(&out.resolved_planes, 75.0, &cam, 0.5, 0.5, 800.0, 600.0)
                .expect("center ray in Front view must hit Front plane");
            assert_eq!(hit.target, PlaneTarget::Standard(BasePlane::Front));
            // Ray outside plane half-size must miss
            let miss = pick_ref_plane(&out.resolved_planes, 20.0, &cam, 0.02, 0.02, 800.0, 600.0);
            assert!(miss.is_none(), "corner ray far outside small plane should miss");
        }
    }
}
