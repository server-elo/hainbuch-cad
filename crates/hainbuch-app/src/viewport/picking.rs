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

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SketchPlaneHover {
    Plane(PlaneTarget),
    PlanarFace(u32),
    NonPlanarFace(u32),
}

/// Resolves the `PlaneTarget` identity of a `ResolvedRefPlane`.
pub fn plane_target_of(plane: &ResolvedRefPlane) -> Option<PlaneTarget> {
    if let Some(fid) = plane.feature_id {
        Some(PlaneTarget::Feature(fid))
    } else {
        plane.base_plane.map(PlaneTarget::Standard)
    }
}

/// Computes the effective visible 3D reference planes for the current frame without mutating
/// persistent document visibility flags:
/// - During `awaiting_sketch_plane`: temporarily shows the 3 primary standard planes
///   (`Vorne`, `Oben`, `Rechts`) plus all user `RefPlane` features (and any already-visible plane).
/// - While hovering a plane in the FeatureManager tree or quick HUD (`preview_hover_plane`):
///   temporarily shows that plane even when globally or individually hidden.
/// - Otherwise: includes planes where `show_planes && plane.visible`.
pub fn effective_viewport_planes(
    planes: &[ResolvedRefPlane],
    show_planes: bool,
    awaiting_sketch_plane: bool,
    preview_hover_plane: Option<PlaneTarget>,
) -> Vec<ResolvedRefPlane> {
    let mut out = Vec::with_capacity(planes.len());
    for plane in planes {
        let tgt = plane_target_of(plane);
        let forced_by_sketch_mode = awaiting_sketch_plane
            && (plane.feature_id.is_some()
                || matches!(
                    plane.base_plane,
                    Some(BasePlane::Front | BasePlane::Top | BasePlane::Right)
                )
                || plane.visible);
        let forced_by_hover = preview_hover_plane.is_some() && tgt == preview_hover_plane;
        if (show_planes && plane.visible) || forced_by_sketch_mode || forced_by_hover {
            let mut copy = plane.clone();
            copy.visible = true;
            out.push(copy);
        }
    }
    out
}

/// Resolves live 3D hover/pick during interactive `awaiting_sketch_plane` mode.
/// Returns `(hover_target, overlapping_plane_hit_count)`.
#[allow(clippy::too_many_arguments)]
pub fn pick_sketch_plane_target(
    mesh: &RenderMesh,
    bvh: &MeshBvh,
    visible_planes: &[ResolvedRefPlane],
    plane_half_size: f32,
    camera: &OrbitCamera,
    u: f32,
    v: f32,
    viewport_w: f32,
    viewport_h: f32,
    plane_cycle_idx: usize,
    planes_only: bool,
) -> (Option<SketchPlaneHover>, usize) {
    let mesh_hit = if planes_only {
        None
    } else {
        pick_mesh_bvh(
            mesh,
            bvh,
            camera,
            u,
            v,
            viewport_w,
            viewport_h,
            false,
            SelectionFilter::FacesOnly,
        )
    };
    let plane_hits = pick_ref_planes_all(
        visible_planes,
        plane_half_size,
        camera,
        u,
        v,
        viewport_w,
        viewport_h,
        planes_only,
    );
    let hit_count = plane_hits.len();
    let plane_hit = plane_hits.get(plane_cycle_idx % hit_count.max(1)).copied();

    let plane_wins = if planes_only {
        plane_hit.is_some()
    } else {
        match (mesh_hit, plane_hit) {
            (None, Some(_)) => true,
            (Some(mh), Some(ph)) => {
                let aspect = viewport_w / viewport_h.max(1.0);
                let (ray_o, ray_d) = camera.screen_ray(u, v, aspect);
                let mesh_t = (mh.hit_point - ray_o).dot(ray_d);
                ph.on_border && ph.t <= mesh_t + 0.25
            }
            _ => false,
        }
    };

    if plane_wins {
        return (
            plane_hit.map(|ph| SketchPlaneHover::Plane(ph.target)),
            hit_count,
        );
    }

    if let Some(mh) = mesh_hit {
        if let Some(fid) = mh.face_id {
            let is_planar = mesh
                .faces
                .iter()
                .find(|f| f.id == fid)
                .map(|f| f.is_planar)
                .unwrap_or(false);
            let hover = if is_planar {
                SketchPlaneHover::PlanarFace(fid)
            } else {
                SketchPlaneHover::NonPlanarFace(fid)
            };
            return (Some(hover), hit_count);
        }
    }

    (None, hit_count)
}

#[derive(Debug, Clone, Copy)]
pub struct RayPick {
    pub face_id: Option<u32>,
    pub edge_id: Option<u32>,
    pub hit_point: Vec3,
}

/// Ray-casts against the current B-Rep tessellation using the BVH acceleration structure.
#[allow(clippy::too_many_arguments)]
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
    let fo = camera.floating_origin_frame(aspect);
    let (ray_o_rel, ray_d) = fo.screen_ray_rel(u, v);

    // 1. O(log N) floating-origin BVH ray-triangle intersection for exact B-Rep faces
    let (best_t, best_face) = match bvh.raycast_rel(mesh, ray_o_rel, ray_d, fo.origin_shift_mm) {
        Some((t, f)) => (t, Some(f)),
        None => (f32::MAX, None),
    };

    // 2. Occlusion-aware screen-space proximity test for exact B-Rep edges (floating-origin relative)
    let mut best_edge: Option<u32> = None;
    let mut best_edge_pt = Vec3::ZERO;

    if filter != SelectionFilter::FacesOnly && filter != SelectionFilter::Body {
        let vp_rel = fo.view_proj_rel;
        let cursor_px = Vec2::new(u * viewport_w, v * viewport_h);
        let max_px_dist = if prefer_edges || filter == SelectionFilter::EdgesOnly {
            10.5
        } else {
            6.5
        };
        let mut best_edge_score = max_px_dist;

        let seg_count = mesh.edge_positions.len() / 2;
        for s in 0..seg_count {
            let (Some(pa_rel), Some(pb_rel)) = (
                mesh.edge_position_relative_to_f64(2 * s, fo.origin_shift_mm),
                mesh.edge_position_relative_to_f64(2 * s + 1, fo.origin_shift_mm),
            ) else {
                continue;
            };
            let Some(&eid) = mesh.edge_segment_ids.get(2 * s) else {
                continue;
            };
            let a = Vec3::from_array(pa_rel);
            let b = Vec3::from_array(pb_rel);
            let Some((sa, _)) = project_px(vp_rel, a, viewport_w, viewport_h) else {
                continue;
            };
            let Some((sb, _)) = project_px(vp_rel, b, viewport_w, viewport_h) else {
                continue;
            };

            let (dist_px, frac) = point_segment_dist_2d(cursor_px, sa, sb);
            if dist_px < best_edge_score {
                let pt3_rel = a.lerp(b, frac);
                let t_edge = (pt3_rel - ray_o_rel).dot(ray_d);
                // Ignore back-side edges occluded behind the front hit face
                if best_face.is_some() && t_edge > best_t + camera.distance * 0.014 {
                    continue;
                }
                best_edge_score = dist_px;
                best_edge = Some(eid);
                best_edge_pt = Vec3::new(
                    (fo.origin_shift_mm[0] + f64::from(pt3_rel.x)) as f32,
                    (fo.origin_shift_mm[1] + f64::from(pt3_rel.y)) as f32,
                    (fo.origin_shift_mm[2] + f64::from(pt3_rel.z)) as f32,
                );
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
        let hit_rel = ray_o_rel + ray_d * best_t;
        Some(RayPick {
            face_id: Some(fid),
            edge_id: best_edge,
            hit_point: Vec3::new(
                (fo.origin_shift_mm[0] + f64::from(hit_rel.x)) as f32,
                (fo.origin_shift_mm[1] + f64::from(hit_rel.y)) as f32,
                (fo.origin_shift_mm[2] + f64::from(hit_rel.z)) as f32,
            ),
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
        let Some(&fid) = mesh.vert_face_ids.get(idx) else {
            continue;
        };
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
        let Some(&eid) = mesh.edge_segment_ids.get(2 * s) else {
            continue;
        };
        if eid == 0 {
            continue;
        }
        let (Some(&pa_pos), Some(&pb_pos)) = (
            mesh.edge_positions.get(2 * s),
            mesh.edge_positions.get(2 * s + 1),
        ) else {
            continue;
        };
        let pa = project_px(vp, Vec3::from_array(pa_pos), viewport_w, viewport_h);
        let pb = project_px(vp, Vec3::from_array(pb_pos), viewport_w, viewport_h);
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
#[allow(clippy::too_many_arguments)]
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
        let Some(target) = plane_target_of(plane) else {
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
        if denom.abs() < 0.045 {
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
    pick_ref_planes_all(
        planes, half_size, camera, u, v, viewport_w, viewport_h, false,
    )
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
            assert!(
                miss.is_none(),
                "corner ray far outside small plane should miss"
            );
        }
    }

    #[test]
    fn effective_planes_and_sketch_plane_picking_support_hover_preview_and_planar_faces() {
        use hainbuch_core::{FeatureKind, PlaneRef, RefPlaneDef};

        // 1. Part with a solid cylinder + a hidden user RefPlane + all standard planes hidden
        let mut doc = PartDocument::sample_hainbuch_flange();
        for bp in BasePlane::ALL_SIX {
            doc.set_standard_plane_visible(bp, false);
        }
        let rp_id = doc.push_feature(
            "Deckel_Ebene",
            FeatureKind::RefPlane {
                plane: PlaneRef::new(BasePlane::Top, 95.0),
                definition: Some(RefPlaneDef::OffsetAngle {
                    parent_plane_id: None,
                    base: BasePlane::Top,
                    offset_mm: 95.0,
                    angle_deg: 0.0,
                    angle_v_deg: 0.0,
                }),
                visible: false,
            },
        );
        let out = doc.rebuild(0.2);

        // Normal mode with show_planes=false: nothing visible
        let normal_vis = effective_viewport_planes(&out.resolved_planes, false, false, None);
        assert!(normal_vis.is_empty());

        // FeatureManager hover over hidden Back plane temporarily shows ONLY Back
        let hover_back = effective_viewport_planes(
            &out.resolved_planes,
            false,
            false,
            Some(PlaneTarget::Standard(BasePlane::Back)),
        );
        assert_eq!(hover_back.len(), 1);
        assert_eq!(
            plane_target_of(&hover_back[0]),
            Some(PlaneTarget::Standard(BasePlane::Back))
        );
        assert!(hover_back[0].visible);

        // FeatureManager hover over hidden user RefPlane temporarily shows ONLY that RefPlane
        let hover_rp = effective_viewport_planes(
            &out.resolved_planes,
            false,
            false,
            Some(PlaneTarget::Feature(rp_id)),
        );
        assert_eq!(hover_rp.len(), 1);
        assert_eq!(
            plane_target_of(&hover_rp[0]),
            Some(PlaneTarget::Feature(rp_id))
        );

        // awaiting_sketch_plane=true temporarily displays Front, Top, Right + user RefPlane even when hidden
        let sketch_vis = effective_viewport_planes(&out.resolved_planes, false, true, None);
        let targets: Vec<PlaneTarget> = sketch_vis.iter().filter_map(plane_target_of).collect();
        assert!(targets.contains(&PlaneTarget::Standard(BasePlane::Front)));
        assert!(targets.contains(&PlaneTarget::Standard(BasePlane::Top)));
        assert!(targets.contains(&PlaneTarget::Standard(BasePlane::Right)));
        assert!(targets.contains(&PlaneTarget::Feature(rp_id)));
        assert!(!targets.contains(&PlaneTarget::Standard(BasePlane::Back)));

        // 2. Picking during awaiting_sketch_plane:
        let bvh = MeshBvh::build(&out.mesh, 1);

        // 2a. Aiming at the protruding skirt of the floating RefPlane (outside the solid radius) -> RefPlane wins!
        let mut cam = OrbitCamera::default();
        cam.target = Vec3::new(95.0, 95.0, 40.0);
        cam.distance = 220.0;
        cam.set_standard_view(StandardView::Top);
        let (hit_rp, _) = pick_sketch_plane_target(
            &out.mesh,
            &bvh,
            &sketch_vis,
            120.0,
            &cam,
            0.5,
            0.5,
            800.0,
            600.0,
            0,
            false,
        );
        assert_eq!(
            hit_rp,
            Some(SketchPlaneHover::Plane(PlaneTarget::Feature(rp_id))),
            "protruding area of offset RefPlane must win in awaiting_sketch_plane mode"
        );

        // 2b. Aiming straight onto an actual triangle of a planar top face -> PlanarFace wins (even with triad visible)!
        let top_planar = out
            .mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[1] > 0.9 && f.centroid[1] > 5.0)
            .expect("flange must have an upper planar face");
        // Find an actual triangle center on `top_planar` (flange faces are annular rings, so centroid can lie in the bore)
        let tri_center = out
            .mesh
            .indices
            .as_chunks::<3>()
            .0
            .iter()
            .find_map(|tri| {
                let i0 = tri[0] as usize;
                let i1 = tri[1] as usize;
                let i2 = tri[2] as usize;
                if out.mesh.vert_face_ids[i0] == top_planar.id {
                    let p0 = Vec3::from_array(out.mesh.positions[i0]);
                    let p1 = Vec3::from_array(out.mesh.positions[i1]);
                    let p2 = Vec3::from_array(out.mesh.positions[i2]);
                    Some((p0 + p1 + p2) / 3.0)
                } else {
                    None
                }
            })
            .expect("top planar face must have triangles");
        cam.target = tri_center;
        cam.distance = 220.0;
        cam.set_standard_view(StandardView::Top);
        let (hit_face, _) = pick_sketch_plane_target(
            &out.mesh,
            &bvh,
            &sketch_vis,
            120.0,
            &cam,
            0.5,
            0.5,
            800.0,
            600.0,
            0,
            false,
        );
        assert_eq!(
            hit_face,
            Some(SketchPlaneHover::PlanarFace(top_planar.id)),
            "ray hitting planar top face must return PlanarFace even when standard planes are visible"
        );

        // 2c. Looking at a cylindrical outer face from the side -> NonPlanarFace (never silently treated as planar)
        let cyl_face = out
            .mesh
            .faces
            .iter()
            .find(|f| f.is_cylindrical && !f.is_planar && f.radius_mm > 30.0)
            .expect("flange must have outer cylindrical face");
        let cyl_y = cyl_face.centroid[1];
        cam.target = Vec3::new(0.0, cyl_y, 0.0);
        cam.yaw = 0.4;
        cam.pitch = 0.0;
        cam.distance = 240.0;
        let (hit_cyl, _) = pick_sketch_plane_target(
            &out.mesh,
            &bvh,
            &sketch_vis,
            120.0,
            &cam,
            0.5,
            0.5,
            800.0,
            600.0,
            0,
            false,
        );
        assert!(
            matches!(hit_cyl, Some(SketchPlaneHover::NonPlanarFace(_))),
            "ray hitting outer cylindrical wall must return NonPlanarFace, got {hit_cyl:?}"
        );
    }

    #[test]
    fn pick_mesh_bvh_and_marquee_handle_truncated_malformed_mesh_without_panic() {
        let malformed = RenderMesh {
            positions: vec![[-10.0, -10.0, 0.0], [10.0, -10.0, 0.0], [0.0, 10.0, 0.0]],
            // Includes both out-of-bounds indices and trailing incomplete triangle
            indices: vec![0, 1, 999, 0, 1, 2, 77],
            // Intentionally shorter than positions
            vert_face_ids: vec![5],
            // Edge segments with truncated edge_segment_ids and odd trailing vertex
            edge_positions: vec![
                [-10.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [0.0, -10.0, 0.0],
                [0.0, 10.0, 0.0],
                [5.0, 5.0, 0.0],
            ],
            edge_segment_ids: vec![11],
            ..RenderMesh::default()
        };

        let bvh = MeshBvh::build(&malformed, 1);
        let mut cam = OrbitCamera::default();
        cam.target = Vec3::ZERO;
        cam.distance = 80.0;
        cam.set_standard_view(StandardView::Front);

        let hit_all = pick_mesh_bvh(
            &malformed,
            &bvh,
            &cam,
            0.5,
            0.5,
            800.0,
            600.0,
            true,
            SelectionFilter::All,
        );
        assert!(hit_all.is_some());

        let _hit_edges = pick_mesh_bvh(
            &malformed,
            &bvh,
            &cam,
            0.5,
            0.5,
            800.0,
            600.0,
            true,
            SelectionFilter::EdgesOnly,
        );

        let (faces_w, edges_w) = pick_marquee(
            &malformed,
            &cam,
            800.0,
            600.0,
            Vec2::ZERO,
            Vec2::new(800.0, 600.0),
            MarqueeMode::Window,
        );
        assert_eq!(faces_w, vec![5]);
        assert_eq!(edges_w, vec![11]);

        // Also verify picking with a completely empty mesh never panics
        let empty = RenderMesh::default();
        let empty_bvh = MeshBvh::build(&empty, 2);
        assert!(pick_mesh_bvh(
            &empty,
            &empty_bvh,
            &cam,
            0.5,
            0.5,
            800.0,
            600.0,
            true,
            SelectionFilter::All,
        )
        .is_none());
    }

    #[test]
    fn orthographic_plane_border_in_front_of_solid_picks_plane_accurately() {
        use crate::viewport::ProjectionMode;
        use hainbuch_kernel::BrepSolid;

        // Solid box located BEHIND Front plane (Z in [-40, -10]) spanning X=[-80,80], Y=[-80,80]
        let bx = BrepSolid::make_box([160.0, 160.0, 30.0], [-80.0, -80.0, -40.0]).expect("box");
        let mesh = std::sync::Arc::new(bx.tessellate(0.25, 0.25));
        let bvh = MeshBvh::build(&mesh, 1);

        let doc = hainbuch_core::PartDocument::empty("OrthoPlanePick");
        let out = doc.rebuild(0.25);
        let eff = effective_viewport_planes(&out.resolved_planes, true, true, None);

        // Orthographic Front camera looking along -Z with plane_half_size = 50 (so border at X=50 is in front of solid Z=-10)
        let mut cam = OrbitCamera::default();
        cam.set_standard_view(StandardView::Front);
        cam.projection = ProjectionMode::Orthographic;
        cam.distance = 220.0;

        let vp = cam.view_proj(800.0 / 600.0);
        let border_px = project_world_to_viewport(vp, Vec3::new(50.0, 0.0, 0.0), 800.0, 600.0)
            .expect("project Front plane right border");
        let u = border_px.x / 800.0;
        let v = border_px.y / 600.0;

        let (hover, cnt) =
            pick_sketch_plane_target(&mesh, &bvh, &eff, 50.0, &cam, u, v, 800.0, 600.0, 0, false);
        assert!(cnt >= 1);
        assert_eq!(
            hover,
            Some(SketchPlaneHover::Plane(PlaneTarget::Standard(
                hainbuch_core::BasePlane::Front
            ))),
            "orthographic ray hitting Front plane border at Z=0 in front of solid at Z=-10 must pick Front plane"
        );
    }

    #[test]
    fn pick_mesh_bvh_floating_origin_picks_1um_step_at_250m() {
        use hainbuch_kernel::BrepSolid;

        let ox = 250_000.0_f64;
        let oy = 250_000.0_f64;
        let oz = -250_000.0_f64;
        let base = BrepSolid::make_box([10.0, 10.0, 10.0], [ox, oy, oz]).expect("base");
        let step = BrepSolid::make_box([5.0, 10.0, 0.001], [ox, oy, oz + 10.0]).expect("1um step");
        let solid = base.fuse(&step).expect("fuse");
        let mesh = solid.tessellate(0.05, 0.25);
        let bvh = MeshBvh::build(&mesh, 1);

        let mut cam = OrbitCamera::default();
        cam.set_standard_view(StandardView::Front);
        cam.set_target_f64([ox + 5.0, oy + 5.0, oz + 10.0]);
        cam.distance = 35.0;

        let w = 800.0_f32;
        let h = 600.0_f32;
        let fo = cam.floating_origin_frame(w / h);
        assert!(fo.active);

        let project_world = |pt: [f64; 3]| -> (f32, f32) {
            let clip = fo.project_world_f64(pt);
            let ndc = clip.truncate() / clip.w;
            (ndc.x * 0.5 + 0.5, 0.5 - ndc.y * 0.5)
        };

        let (u_step, v_step) = project_world([ox + 2.5, oy + 5.0, oz + 10.001]);
        let (u_base, v_base) = project_world([ox + 7.5, oy + 5.0, oz + 10.000]);

        let pick_step = pick_mesh_bvh(
            &mesh,
            &bvh,
            &cam,
            u_step,
            v_step,
            w,
            h,
            false,
            SelectionFilter::FacesOnly,
        )
        .expect("step face pick at 250 m");
        let pick_base = pick_mesh_bvh(
            &mesh,
            &bvh,
            &cam,
            u_base,
            v_base,
            w,
            h,
            false,
            SelectionFilter::FacesOnly,
        )
        .expect("base face pick at 250 m");

        let f_step = pick_step.face_id.expect("step face id");
        let f_base = pick_base.face_id.expect("base face id");
        assert_ne!(
            f_step, f_base,
            "Floating-origin viewport picking at 250 m must select distinct faces for the 1 um step"
        );
    }
}
