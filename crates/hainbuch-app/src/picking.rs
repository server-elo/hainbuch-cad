use crate::camera::OrbitCamera;
use glam::Vec3;
use hainbuch_kernel::RenderMesh;

#[derive(Debug, Clone, Copy)]
pub struct RayPick {
    pub face_id: Option<u32>,
    pub edge_id: Option<u32>,
    pub hit_point: Vec3,
}

/// Ray-casts against the current B-Rep tessellation to pick exact faces and edges.
pub fn pick_mesh(
    mesh: &RenderMesh,
    camera: &OrbitCamera,
    u: f32,
    v: f32,
    viewport_w: f32,
    viewport_h: f32,
    prefer_edges: bool,
) -> Option<RayPick> {
    let aspect = viewport_w / viewport_h.max(1.0);
    let (ray_o, ray_d) = camera.screen_ray(u, v, aspect);

    // 1. Ray-triangle intersection (Möller-Trumbore) for faces
    let mut best_t = f32::MAX;
    let mut best_face: Option<u32> = None;

    for tri in mesh.indices.chunks_exact(3) {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        let p0 = Vec3::from_array(mesh.positions[i0]);
        let p1 = Vec3::from_array(mesh.positions[i1]);
        let p2 = Vec3::from_array(mesh.positions[i2]);

        if let Some(t) = ray_triangle(ray_o, ray_d, p0, p1, p2) {
            if t < best_t {
                best_t = t;
                best_face = Some(mesh.vert_face_ids[i0]);
            }
        }
    }

    // 2. Screen-space proximity test for B-Rep edges (feels crisp like SolidWorks edge hover)
    let vp = camera.view_proj(aspect);
    let cursor_px = glam::Vec2::new(u * viewport_w, v * viewport_h);
    let max_px_dist = if prefer_edges { 10.0 } else { 6.5 };

    let mut best_edge: Option<u32> = None;
    let mut best_edge_score = max_px_dist;
    let mut best_edge_pt = Vec3::ZERO;

    let seg_count = mesh.edge_positions.len() / 2;
    for s in 0..seg_count {
        let a = Vec3::from_array(mesh.edge_positions[2 * s]);
        let b = Vec3::from_array(mesh.edge_positions[2 * s + 1]);
        let Some((sa, za)) = project_px(vp, a, viewport_w, viewport_h) else {
            continue;
        };
        let Some((sb, zb)) = project_px(vp, b, viewport_w, viewport_h) else {
            continue;
        };

        let (dist_px, frac) = point_segment_dist_2d(cursor_px, sa, sb);
        if dist_px < best_edge_score {
            let pt3 = a.lerp(b, frac);
            let t_edge = (pt3 - ray_o).dot(ray_d);
            // Ignore back-side edges occluded behind the hit face
            if best_face.is_some() && t_edge > best_t + camera.distance * 0.012 {
                continue;
            }
            let _ = (za, zb);
            best_edge_score = dist_px;
            best_edge = Some(mesh.edge_segment_ids[2 * s]);
            best_edge_pt = pt3;
        }
    }

    if prefer_edges {
        if let Some(eid) = best_edge {
            return Some(RayPick {
                face_id: best_face,
                edge_id: Some(eid),
                hit_point: best_edge_pt,
            });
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

fn ray_triangle(o: Vec3, d: Vec3, v0: Vec3, v1: Vec3, v2: Vec3) -> Option<f32> {
    let e1 = v1 - v0;
    let e2 = v2 - v0;
    let h = d.cross(e2);
    let a = e1.dot(h);
    if a.abs() < 1e-7 {
        return None;
    }
    let f = 1.0 / a;
    let s = o - v0;
    let u = f * s.dot(h);
    if !(0.0..=1.0).contains(&u) {
        return None;
    }
    let q = s.cross(e1);
    let v = f * d.dot(q);
    if v < 0.0 || u + v > 1.0 {
        return None;
    }
    let t = f * e2.dot(q);
    (t > 1e-4).then_some(t)
}

fn project_px(vp: glam::Mat4, p: Vec3, w: f32, h: f32) -> Option<(glam::Vec2, f32)> {
    let clip = vp * glam::Vec4::new(p.x, p.y, p.z, 1.0);
    if clip.w <= 1e-5 {
        return None;
    }
    let ndc = clip.truncate() / clip.w;
    if ndc.z < 0.0 || ndc.z > 1.0 {
        return None;
    }
    let sx = (ndc.x * 0.5 + 0.5) * w;
    let sy = (0.5 - ndc.y * 0.5) * h;
    Some((glam::Vec2::new(sx, sy), ndc.z))
}

fn point_segment_dist_2d(p: glam::Vec2, a: glam::Vec2, b: glam::Vec2) -> (f32, f32) {
    let ab = b - a;
    let len2 = ab.length_squared();
    if len2 < 1e-6 {
        return (p.distance(a), 0.0);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    let proj = a + ab * t;
    (p.distance(proj), t)
}
