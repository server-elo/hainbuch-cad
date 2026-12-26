//! BVH-accelerated 3D B-Rep picking (exact faces, occlusion-aware edges, and Window/Crossing marquee).

use crate::viewport::bvh::MeshBvh;
use crate::viewport::camera::{FloatingOriginFrame, OrbitCamera};
use crate::viewport::selection::{MarqueeMode, SelectionFilter};
use glam::{Mat4, Vec2, Vec3, Vec4};
use hainbuch_core::{BasePlane, FeatureId, ResolvedRefPlane};
use hainbuch_kernel::{PlaneFrame, RenderMesh};
use std::collections::{HashMap, HashSet};

/// Precision provenance of an interactive 3D pick hit.
///
/// Surfaces honestly whether the underlying geometry carried lossless `f64` / floating-origin
/// local coordinates (`FloatingOriginF64`) or fell back to legacy global-`f32` buffers
/// (`LegacyWorldF32`), preventing unproven sub-micron guarantees on legacy meshes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PickPrecision {
    /// Analytical `f64` plane frame or lossless floating-origin local tessellation
    /// (`origin_offset_mm + local_positions/local_edge_positions`).
    FloatingOriginF64,
    /// Legacy global-`f32` mesh fallback (`local_positions` / `local_edge_positions` absent).
    /// Subject to IEEE-754 `f32` quantization at large world offsets (`> 1,000 mm`).
    LegacyWorldF32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PlaneTarget {
    Standard(BasePlane),
    Feature(FeatureId),
}

#[derive(Debug, Clone, Copy)]
pub struct PlanePick {
    pub target: PlaneTarget,
    /// Exact `f64` camera-relative hit depth along the picking ray (mm).
    pub t_mm: f64,
    /// Exact `f64` world-space intersection point on the reference plane (mm).
    pub hit_point_mm_f64: [f64; 3],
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
            (Some(mh), Some(ph)) => ph.on_border && ph.t_mm <= mh.hit_t_mm + 0.25,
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
    /// Exact `f64` world-space hit point (mm), reconstructed without global `f32` round-trip.
    pub hit_point_mm_f64: [f64; 3],
    /// Exact `f64` camera-relative hit depth along the picking ray (mm).
    pub hit_t_mm: f64,
    /// Precision provenance of the geometry underlying this pick hit.
    pub precision: PickPrecision,
}

/// Shared exact `f64` ray-plane intersection in camera-relative floating-origin space.
/// Returns `(t_mm, hit_world_mm_f64, [local_u_mm, local_v_mm])` when the ray hits in front
/// of the near plane and is not nearly parallel (`|dot(dir, normal)| >= min_abs_denom`).
pub fn intersect_plane_frame_f64(
    frame: &PlaneFrame,
    camera: &OrbitCamera,
    u: f32,
    v: f32,
    aspect: f32,
    min_abs_denom: f64,
) -> Option<(f64, [f64; 3], [f64; 2])> {
    let (origin_shift_mm, ray_o_rel, ray_d) = camera.screen_ray_rel_f64(u, v, aspect)?;
    let n = frame.normal;
    let denom = ray_d[0] * n[0] + ray_d[1] * n[1] + ray_d[2] * n[2];
    if !denom.is_finite() || denom.abs() < min_abs_denom {
        return None;
    }
    let plane_o_rel = [
        frame.origin[0] - origin_shift_mm[0],
        frame.origin[1] - origin_shift_mm[1],
        frame.origin[2] - origin_shift_mm[2],
    ];
    let diff = [
        plane_o_rel[0] - ray_o_rel[0],
        plane_o_rel[1] - ray_o_rel[1],
        plane_o_rel[2] - ray_o_rel[2],
    ];
    let t_mm = (diff[0] * n[0] + diff[1] * n[1] + diff[2] * n[2]) / denom;
    if !t_mm.is_finite() || t_mm <= 0.0 {
        return None;
    }
    let hit_rel = [
        ray_o_rel[0] + ray_d[0] * t_mm,
        ray_o_rel[1] + ray_d[1] * t_mm,
        ray_o_rel[2] + ray_d[2] * t_mm,
    ];
    let rel = [
        hit_rel[0] - plane_o_rel[0],
        hit_rel[1] - plane_o_rel[1],
        hit_rel[2] - plane_o_rel[2],
    ];
    let lu = rel[0] * frame.u_axis[0] + rel[1] * frame.u_axis[1] + rel[2] * frame.u_axis[2];
    let lv = rel[0] * frame.v_axis[0] + rel[1] * frame.v_axis[1] + rel[2] * frame.v_axis[2];
    let hit_world_mm_f64 = [
        origin_shift_mm[0] + hit_rel[0],
        origin_shift_mm[1] + hit_rel[1],
        origin_shift_mm[2] + hit_rel[2],
    ];
    Some((t_mm, hit_world_mm_f64, [lu, lv]))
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
    let (origin_shift_mm, ray_o_rel_f64, ray_d_f64) = camera.screen_ray_rel_f64(u, v, aspect)?;

    // 1. O(log N) full-`f64` floating-origin BVH ray-triangle intersection for exact B-Rep faces
    let face_hit = bvh.raycast_rel_f64(mesh, ray_o_rel_f64, ray_d_f64, origin_shift_mm);
    let best_t_f64 = face_hit.map(|h| h.t_mm).unwrap_or(f64::INFINITY);
    let best_face = face_hit.map(|h| h.face_id);

    // 2. Occlusion-aware screen-space proximity test for exact B-Rep edges (floating-origin relative)
    let mut best_edge: Option<u32> = None;
    let mut best_edge_pt_f64 = [0.0_f64; 3];
    let mut best_edge_t_f64 = f64::INFINITY;
    let edge_precision = if mesh.has_floating_origin_local_edges() {
        PickPrecision::FloatingOriginF64
    } else {
        PickPrecision::LegacyWorldF32
    };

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
                let (Some(wa_f64), Some(wb_f64)) = (
                    mesh.edge_world_position_f64(2 * s),
                    mesh.edge_world_position_f64(2 * s + 1),
                ) else {
                    continue;
                };
                let frac_f64 = f64::from(frac);
                let pt_world_f64 = [
                    wa_f64[0] + (wb_f64[0] - wa_f64[0]) * frac_f64,
                    wa_f64[1] + (wb_f64[1] - wa_f64[1]) * frac_f64,
                    wa_f64[2] + (wb_f64[2] - wa_f64[2]) * frac_f64,
                ];
                let pt_rel_f64 = [
                    pt_world_f64[0] - origin_shift_mm[0],
                    pt_world_f64[1] - origin_shift_mm[1],
                    pt_world_f64[2] - origin_shift_mm[2],
                ];
                let t_edge_f64 = (pt_rel_f64[0] - ray_o_rel_f64[0]) * ray_d_f64[0]
                    + (pt_rel_f64[1] - ray_o_rel_f64[1]) * ray_d_f64[1]
                    + (pt_rel_f64[2] - ray_o_rel_f64[2]) * ray_d_f64[2];
                // Ignore back-side edges occluded behind the front hit face
                if best_face.is_some()
                    && t_edge_f64 > best_t_f64 + f64::from(camera.distance) * 0.014
                {
                    continue;
                }
                best_edge_score = dist_px;
                best_edge = Some(eid);
                best_edge_pt_f64 = pt_world_f64;
                best_edge_t_f64 = t_edge_f64;
            }
        }
    }

    if prefer_edges || filter == SelectionFilter::EdgesOnly {
        if let Some(eid) = best_edge {
            return Some(RayPick {
                face_id: best_face,
                edge_id: Some(eid),
                hit_point_mm_f64: best_edge_pt_f64,
                hit_t_mm: best_edge_t_f64,
                precision: edge_precision,
            });
        }
        if filter == SelectionFilter::EdgesOnly {
            return None;
        }
    }

    if let Some(fh) = face_hit {
        Some(RayPick {
            face_id: Some(fh.face_id),
            edge_id: best_edge,
            hit_point_mm_f64: fh.hit_world_mm_f64,
            hit_t_mm: fh.t_mm,
            precision: if fh.uses_floating_origin_local {
                PickPrecision::FloatingOriginF64
            } else {
                PickPrecision::LegacyWorldF32
            },
        })
    } else {
        best_edge.map(|eid| RayPick {
            face_id: None,
            edge_id: Some(eid),
            hit_point_mm_f64: best_edge_pt_f64,
            hit_t_mm: best_edge_t_f64,
            precision: edge_precision,
        })
    }
}

/// Window (enclosed) or Crossing (intersecting) 2D marquee box selection over B-Rep faces & edges.
/// Uses camera-relative `FloatingOriginFrame` projection and `position_relative_to_f64` /
/// `edge_position_relative_to_f64` so marquee selection stays free of `f32` jitter at `250,000+ mm`.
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
    let fo = camera.floating_origin_frame(aspect);
    let vp_rel = fo.view_proj_rel;

    let in_box = |p: Vec2| -> bool {
        p.x >= box_min_px.x && p.x <= box_max_px.x && p.y >= box_min_px.y && p.y <= box_max_px.y
    };

    // Faces: track whether every vertex is inside (Window) or any vertex is inside (Crossing)
    let mut face_any: HashSet<u32> = HashSet::new();
    let mut face_all: HashMap<u32, bool> = HashMap::new();
    for idx in 0..mesh.positions.len() {
        let Some(&fid) = mesh.vert_face_ids.get(idx) else {
            continue;
        };
        if fid == 0 {
            continue;
        }
        let Some(pos_rel) = mesh.position_relative_to_f64(idx, fo.origin_shift_mm) else {
            continue;
        };
        let inside = project_px(vp_rel, Vec3::from_array(pos_rel), viewport_w, viewport_h)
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
        let (Some(pa_rel), Some(pb_rel)) = (
            mesh.edge_position_relative_to_f64(2 * s, fo.origin_shift_mm),
            mesh.edge_position_relative_to_f64(2 * s + 1, fo.origin_shift_mm),
        ) else {
            continue;
        };
        let pa = project_px(vp_rel, Vec3::from_array(pa_rel), viewport_w, viewport_h);
        let pb = project_px(vp_rel, Vec3::from_array(pb_rel), viewport_w, viewport_h);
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
/// - Evaluated completely in `f64` inside the camera-relative floating-origin frame (zero `f32`
///   plane origin/normal/axis truncation even at `250,000+ mm` / `750,000+ mm`).
/// - In `planes_only` mode, interior hits are first-class and sorted strictly by exact depth `t_mm`.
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
    let half_size_f64 = f64::from(half_size);
    let border_thresh = half_size_f64 * 0.78;
    let mut hits: Vec<PlanePick> = Vec::new();

    for plane in planes {
        if !plane.visible {
            continue;
        }
        let Some(target) = plane_target_of(plane) else {
            continue;
        };
        let Some((t_mm, hit_point_mm_f64, [lu, lv])) =
            intersect_plane_frame_f64(&plane.frame, camera, u, v, aspect, 0.045)
        else {
            continue;
        };
        if lu.abs() > half_size_f64 || lv.abs() > half_size_f64 {
            continue;
        }
        let on_border = lu.abs() >= border_thresh || lv.abs() >= border_thresh;
        hits.push(PlanePick {
            target,
            t_mm,
            hit_point_mm_f64,
            on_border,
        });
    }

    hits.sort_by(|a, b| {
        if !planes_only && a.on_border != b.on_border {
            b.on_border.cmp(&a.on_border)
        } else {
            a.t_mm
                .partial_cmp(&b.t_mm)
                .unwrap_or(std::cmp::Ordering::Equal)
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

/// Projects an exact `f64` world point (mm) through a camera-relative `FloatingOriginFrame` to
/// viewport-relative pixel coordinates without `f32` world-coordinate cancellation.
pub fn project_world_f64_to_viewport(
    fo: &FloatingOriginFrame,
    world_mm: [f64; 3],
    w: f32,
    h: f32,
) -> Option<Vec2> {
    let p_rel = fo.shift_point_f64(world_mm);
    project_px(fo.view_proj_rel, p_rel, w, h).map(|(pt, _)| pt)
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
        assert_eq!(pick_step.precision, PickPrecision::FloatingOriginF64);
        assert_eq!(pick_base.precision, PickPrecision::FloatingOriginF64);
        assert!(
            ((pick_step.hit_point_mm_f64[2] - pick_base.hit_point_mm_f64[2]) - 0.001).abs() < 1e-5,
            "hit_point_mm_f64 must preserve exact 1 um Z delta at 250 m: step={:?} base={:?}",
            pick_step.hit_point_mm_f64,
            pick_base.hit_point_mm_f64
        );
    }

    #[test]
    fn end_to_end_1um_step_at_250m_and_750m_across_perspectives_measure_and_edge_midpoints() {
        use crate::app::HainbuchCadApp;
        use crate::ui::dialogs::measure_picks_delta_mm;
        use crate::ui::i18n::UnitSystem;
        use hainbuch_kernel::BrepSolid;

        let w = 800.0_f32;
        let h = 600.0_f32;
        let aspect = w / h;

        for (label, origin) in [
            ("250m", [250_000.0_f64, 250_000.0, -250_000.0]),
            ("750m", [500_000.0_f64, 900_000.0, -750_000.0]),
        ] {
            let [ox, oy, oz] = origin;
            let base = BrepSolid::make_box([10.0, 10.0, 10.0], [ox, oy, oz]).expect("base box");
            let step =
                BrepSolid::make_box([5.0, 10.0, 0.001], [ox, oy, oz + 10.0]).expect("1um step");
            let solid = base.fuse(&step).expect("fuse step");
            let mesh = solid.tessellate(0.05, 0.25);
            let bvh = MeshBvh::build(&mesh, 1);
            assert!(mesh.has_floating_origin_local());
            assert!(mesh.has_floating_origin_local_edges());
            assert!(bvh.uses_local_positions());

            // Prove global f32 WOULD collapse the 1 um step at this offset
            assert_eq!(
                (oz + 10.001) as f32,
                (oz + 10.000) as f32,
                "{label}: sanity check that raw f32 collapses 1 um step"
            );

            let pt_step = [ox + 2.5, oy + 5.0, oz + 10.001];
            let pt_base = [ox + 7.5, oy + 5.0, oz + 10.000];

            // Test 4 distinct views: Front Perspective, Front Orthographic, Oblique 3D, Far Isometric
            let views = [
                (
                    "FrontPersp",
                    ProjectionMode::Perspective,
                    0.0_f32,
                    0.0_f32,
                    35.0_f32,
                    true,
                ),
                (
                    "FrontOrtho",
                    ProjectionMode::Orthographic,
                    0.0,
                    0.0,
                    35.0,
                    true,
                ),
                (
                    "Oblique3D",
                    ProjectionMode::Perspective,
                    0.42,
                    0.31,
                    45.0,
                    false,
                ),
                (
                    "FarIso",
                    ProjectionMode::Perspective,
                    0.785,
                    0.615,
                    220.0,
                    false,
                ),
            ];
            for (vlabel, mode, yaw, pitch, dist, is_front_z) in views {
                let mut cam = OrbitCamera::default();
                cam.projection = mode;
                cam.yaw = yaw;
                cam.pitch = pitch;
                cam.distance = dist;
                cam.set_target_f64([ox + 5.0, oy + 5.0, oz + 10.0]);

                let (u_s, v_s) = cam
                    .project_world_f64_to_uv(pt_step, aspect)
                    .expect("project step pt");
                let (u_b, v_b) = cam
                    .project_world_f64_to_uv(pt_base, aspect)
                    .expect("project base pt");

                let p_s = pick_mesh_bvh(
                    &mesh,
                    &bvh,
                    &cam,
                    u_s,
                    v_s,
                    w,
                    h,
                    false,
                    SelectionFilter::FacesOnly,
                )
                .unwrap_or_else(|| panic!("{label}/{vlabel}: step pick failed"));
                let p_b = pick_mesh_bvh(
                    &mesh,
                    &bvh,
                    &cam,
                    u_b,
                    v_b,
                    w,
                    h,
                    false,
                    SelectionFilter::FacesOnly,
                )
                .unwrap_or_else(|| panic!("{label}/{vlabel}: base pick failed"));

                assert_ne!(
                    p_s.face_id, p_b.face_id,
                    "{label}/{vlabel}: distinct faces required for 1 um step"
                );
                assert_eq!(p_s.precision, PickPrecision::FloatingOriginF64);
                assert_eq!(p_b.precision, PickPrecision::FloatingOriginF64);

                let dz_hit = p_s.hit_point_mm_f64[2] - p_b.hit_point_mm_f64[2];
                assert!(
                    (dz_hit - 0.001).abs() < 1e-5,
                    "{label}/{vlabel}: hit_point_mm_f64 Z delta expected 0.001 mm, got {dz_hit:.8} mm"
                );
                if is_front_z {
                    let dt = p_b.hit_t_mm - p_s.hit_t_mm;
                    assert!(
                        (dt - 0.001).abs() < 1e-5,
                        "{label}/{vlabel}: hit_t_mm depth delta expected 0.001 mm, got {dt:.8} mm"
                    );
                }

                // End-to-end production measurement path (`build_measure_pick` + `measure_picks_delta_mm`)
                let mp_s = HainbuchCadApp::build_measure_pick(
                    &mesh,
                    p_s.face_id,
                    None,
                    p_s.hit_point_mm_f64,
                    p_s.precision,
                )
                .expect("step measure pick");
                let mp_b = HainbuchCadApp::build_measure_pick(
                    &mesh,
                    p_b.face_id,
                    None,
                    p_b.hit_point_mm_f64,
                    p_b.precision,
                )
                .expect("base measure pick");
                assert_eq!(mp_s.precision, PickPrecision::FloatingOriginF64);
                assert_eq!(mp_b.precision, PickPrecision::FloatingOriginF64);
                let (delta_xyz, _euclid) = measure_picks_delta_mm(&mp_b, &mp_s);
                assert!(
                    (delta_xyz[2] - 0.001).abs() < 1e-5,
                    "{label}/{vlabel}: measured dZ expected 0.001 mm, got {:.8} mm",
                    delta_xyz[2]
                );
                let formatted = UnitSystem::Mm.format_length_measure(delta_xyz[2].abs());
                assert!(
                    formatted.contains("0.0010 mm") && formatted.contains("1.00 um"),
                    "{label}/{vlabel}: measure formatter must display 1 um accurately, got '{formatted}'"
                );
            }

            // End-to-end Edge Picking + exact f64 EdgeInfo::midpoint_world_f64() measurement!
            // Pick the left outer vertical-Y edge on the 1 um step (X=ox, Z=oz+10.001) and the
            // right outer vertical-Y edge on the base (X=ox+10, Z=oz+10.000).
            let e_step = mesh
                .edges
                .iter()
                .find(|e| {
                    let m = e.midpoint_world_f64();
                    (m[0] - ox).abs() < 0.05
                        && (m[1] - (oy + 5.0)).abs() < 0.05
                        && (m[2] - (oz + 10.001)).abs() < 1e-4
                })
                .unwrap_or_else(|| panic!("{label}: missing step top-left edge"));
            let e_base = mesh
                .edges
                .iter()
                .find(|e| {
                    let m = e.midpoint_world_f64();
                    (m[0] - (ox + 10.0)).abs() < 0.05
                        && (m[1] - (oy + 5.0)).abs() < 0.05
                        && (m[2] - (oz + 10.000)).abs() < 1e-4
                })
                .unwrap_or_else(|| panic!("{label}: missing base top-right edge"));
            assert!(e_step.has_exact_midpoint_f64());
            assert!(e_base.has_exact_midpoint_f64());

            let mut cam = OrbitCamera::default();
            cam.set_standard_view(StandardView::Front);
            cam.set_target_f64([ox + 5.0, oy + 5.0, oz + 10.0]);
            cam.distance = 35.0;

            let (ue_s, ve_s) = cam
                .project_world_f64_to_uv(e_step.midpoint_world_f64(), aspect)
                .expect("project step edge");
            let (ue_b, ve_b) = cam
                .project_world_f64_to_uv(e_base.midpoint_world_f64(), aspect)
                .expect("project base edge");

            let pe_s = pick_mesh_bvh(
                &mesh,
                &bvh,
                &cam,
                ue_s,
                ve_s,
                w,
                h,
                true,
                SelectionFilter::EdgesOnly,
            )
            .expect("pick step edge");
            let pe_b = pick_mesh_bvh(
                &mesh,
                &bvh,
                &cam,
                ue_b,
                ve_b,
                w,
                h,
                true,
                SelectionFilter::EdgesOnly,
            )
            .expect("pick base edge");
            assert_eq!(pe_s.edge_id, Some(e_step.id));
            assert_eq!(pe_b.edge_id, Some(e_base.id));
            assert_eq!(pe_s.precision, PickPrecision::FloatingOriginF64);
            assert_eq!(pe_b.precision, PickPrecision::FloatingOriginF64);
            assert!(
                ((pe_s.hit_point_mm_f64[2] - pe_b.hit_point_mm_f64[2]) - 0.001).abs() < 1e-5,
                "{label}: edge RayPick hit_point_mm_f64 Z delta expected 0.001 mm"
            );

            let me_s = HainbuchCadApp::build_measure_pick(
                &mesh,
                pe_s.face_id,
                pe_s.edge_id,
                pe_s.hit_point_mm_f64,
                pe_s.precision,
            )
            .expect("measure step edge");
            let me_b = HainbuchCadApp::build_measure_pick(
                &mesh,
                pe_b.face_id,
                pe_b.edge_id,
                pe_b.hit_point_mm_f64,
                pe_b.precision,
            )
            .expect("measure base edge");
            let (ed_xyz, _) = measure_picks_delta_mm(&me_b, &me_s);
            assert!(
                (ed_xyz[2] - 0.001).abs() < 1e-6,
                "{label}: edge midpoint measurement dZ expected 0.001 mm, got {:.8} mm",
                ed_xyz[2]
            );
        }
    }

    #[test]
    fn ref_planes_and_marquee_preserve_1um_precision_at_250m_and_750m() {
        use hainbuch_kernel::{BrepSolid, PlaneFrame};

        let w = 800.0_f32;
        let h = 600.0_f32;
        let aspect = w / h;

        for (label, origin) in [
            ("250m", [250_000.0_f64, 250_000.0, -250_000.0]),
            ("750m", [500_000.0_f64, 900_000.0, -750_000.0]),
        ] {
            let [ox, oy, oz] = origin;

            // Two parallel work planes separated by exact 1 um at 250 m / 750 m
            let plane_front = ResolvedRefPlane {
                feature_id: Some(101),
                base_plane: None,
                name: "Front_1um".into(),
                frame: PlaneFrame {
                    origin: [ox + 5.0, oy + 5.0, oz + 10.001],
                    u_axis: [1.0, 0.0, 0.0],
                    v_axis: [0.0, 1.0, 0.0],
                    normal: [0.0, 0.0, 1.0],
                },
                visible: true,
                color: [0.3, 0.6, 0.9],
                is_standard: false,
            };
            let plane_back = ResolvedRefPlane {
                feature_id: Some(102),
                base_plane: None,
                name: "Back_0um".into(),
                frame: PlaneFrame {
                    origin: [ox + 5.0, oy + 5.0, oz + 10.000],
                    u_axis: [1.0, 0.0, 0.0],
                    v_axis: [0.0, 1.0, 0.0],
                    normal: [0.0, 0.0, 1.0],
                },
                visible: true,
                color: [0.3, 0.6, 0.9],
                is_standard: false,
            };
            let planes = [plane_back, plane_front];

            for (mode, yaw, pitch) in [
                (ProjectionMode::Perspective, 0.0_f32, 0.0_f32),
                (ProjectionMode::Orthographic, 0.0, 0.0),
                (ProjectionMode::Perspective, 0.35, 0.25),
            ] {
                let mut cam = OrbitCamera::default();
                cam.projection = mode;
                cam.yaw = yaw;
                cam.pitch = pitch;
                cam.distance = 40.0;
                cam.set_target_f64([ox + 5.0, oy + 5.0, oz + 10.0]);

                let hits = pick_ref_planes_all(&planes, 12.0, &cam, 0.5, 0.5, w, h, true);
                assert_eq!(
                    hits.len(),
                    2,
                    "{label}/{mode:?}: both parallel planes must hit"
                );
                assert_eq!(
                    hits[0].target,
                    PlaneTarget::Feature(101),
                    "{label}/{mode:?}: nearer +1 um plane must sort ahead of 0 um plane"
                );
                assert_eq!(hits[1].target, PlaneTarget::Feature(102));
                assert!(
                    hits[1].t_mm > hits[0].t_mm,
                    "{label}/{mode:?}: strict f64 depth separation required"
                );
                let dz = hits[0].hit_point_mm_f64[2] - hits[1].hit_point_mm_f64[2];
                assert!(
                    (dz - 0.001).abs() < 1e-6,
                    "{label}/{mode:?}: plane f64 hit Z delta expected 0.001 mm, got {dz:.9} mm"
                );
                if yaw == 0.0 && pitch == 0.0 {
                    let dt = hits[1].t_mm - hits[0].t_mm;
                    assert!(
                        (dt - 0.001).abs() < 1e-6,
                        "{label}/{mode:?}: plane t_mm delta expected 0.001 mm, got {dt:.9} mm"
                    );
                }
            }

            // Marquee (Window + Crossing) at 250 m / 750 m using floating-origin projection:
            let base = BrepSolid::make_box([10.0, 10.0, 10.0], [ox, oy, oz]).expect("base");
            let step = BrepSolid::make_box([5.0, 10.0, 0.001], [ox, oy, oz + 10.0]).expect("step");
            let solid = base.fuse(&step).expect("fuse");
            let mesh = solid.tessellate(0.05, 0.25);
            let bvh = MeshBvh::build(&mesh, 1);

            let mut cam = OrbitCamera::default();
            cam.set_standard_view(StandardView::Front);
            cam.set_target_f64([ox + 5.0, oy + 5.0, oz + 10.0]);
            cam.distance = 35.0;

            let (u_s, v_s) = cam
                .project_world_f64_to_uv([ox + 2.5, oy + 5.0, oz + 10.001], aspect)
                .expect("step uv");
            let (u_b, v_b) = cam
                .project_world_f64_to_uv([ox + 7.5, oy + 5.0, oz + 10.000], aspect)
                .expect("base uv");
            let step_fid = pick_mesh_bvh(
                &mesh,
                &bvh,
                &cam,
                u_s,
                v_s,
                w,
                h,
                false,
                SelectionFilter::FacesOnly,
            )
            .and_then(|p| p.face_id)
            .expect("step face");
            let base_fid = pick_mesh_bvh(
                &mesh,
                &bvh,
                &cam,
                u_b,
                v_b,
                w,
                h,
                false,
                SelectionFilter::FacesOnly,
            )
            .and_then(|p| p.face_id)
            .expect("base face");

            // Window marquee tightly enclosing ONLY the left half (step face, X in [ox-0.2, ox+5.2])
            let (u0, v0) = cam
                .project_world_f64_to_uv([ox - 0.2, oy + 10.2, oz + 10.001], aspect)
                .expect("tl");
            let (u1, v1) = cam
                .project_world_f64_to_uv([ox + 5.2, oy - 0.2, oz + 10.001], aspect)
                .expect("br");
            let bmin = Vec2::new((u0 * w).min(u1 * w), (v0 * h).min(v1 * h));
            let bmax = Vec2::new((u0 * w).max(u1 * w), (v0 * h).max(v1 * h));
            let (win_faces, win_edges) =
                pick_marquee(&mesh, &cam, w, h, bmin, bmax, MarqueeMode::Window);
            assert!(
                win_faces.contains(&step_fid),
                "{label}: Window marquee at large world offset must select enclosed step face {step_fid}, got {win_faces:?}"
            );
            assert!(
                !win_faces.contains(&base_fid),
                "{label}: Window marquee over step half must NOT select base face {base_fid}"
            );
            assert!(
                !win_edges.is_empty(),
                "{label}: Window marquee over step half must select enclosed step edges"
            );

            // Crossing marquee across a tiny patch strictly inside the base face (X in [ox+6.5, ox+8.5])
            let (cu0, cv0) = cam
                .project_world_f64_to_uv([ox + 6.5, oy + 6.5, oz + 10.0], aspect)
                .expect("c tl");
            let (cu1, cv1) = cam
                .project_world_f64_to_uv([ox + 8.5, oy + 3.5, oz + 10.0], aspect)
                .expect("c br");
            let cbmin = Vec2::new((cu0 * w).min(cu1 * w), (cv0 * h).min(cv1 * h));
            let cbmax = Vec2::new((cu0 * w).max(cu1 * w), (cv0 * h).max(cv1 * h));
            let (cross_faces, _cross_edges) =
                pick_marquee(&mesh, &cam, w, h, cbmin, cbmax, MarqueeMode::Crossing);
            assert!(
                !cross_faces.contains(&step_fid),
                "{label}: Crossing marquee on right half must not select step face {step_fid}"
            );

            // Sketch-plane hover depth tie-break at 250 m / 750 m: border of plane at Z=oz+10.001
            // in front of base face at Z=oz+10.000 wins cleanly without f32 ray drift.
            let border_plane = ResolvedRefPlane {
                feature_id: Some(201),
                base_plane: None,
                name: "BorderPlane".into(),
                frame: PlaneFrame {
                    origin: [ox + 5.0, oy + 5.0, oz + 10.001],
                    u_axis: [1.0, 0.0, 0.0],
                    v_axis: [0.0, 1.0, 0.0],
                    normal: [0.0, 0.0, 1.0],
                },
                visible: true,
                color: [0.3, 0.6, 0.9],
                is_standard: false,
            };
            // Plane half_size = 5.0 -> border starts at 0.78 * 5.0 = 3.9 mm from center (X = ox + 5 + 4.4 = ox + 9.4)
            let (ubp, vbp) = cam
                .project_world_f64_to_uv([ox + 9.4, oy + 5.0, oz + 10.001], aspect)
                .expect("border uv");
            let (hover, cnt) = pick_sketch_plane_target(
                &mesh,
                &bvh,
                &[border_plane],
                5.0,
                &cam,
                ubp,
                vbp,
                w,
                h,
                0,
                false,
            );
            assert_eq!(cnt, 1);
            assert_eq!(
                hover,
                Some(SketchPlaneHover::Plane(PlaneTarget::Feature(201))),
                "{label}: plane border in front of solid must win via f64 depth tie-break"
            );
        }
    }

    #[test]
    fn legacy_f32_mesh_fallback_picks_safely_and_reports_degraded_precision() {
        use crate::app::HainbuchCadApp;
        use hainbuch_kernel::BrepSolid;

        let ox = 250_000.0_f64;
        let oy = 250_000.0_f64;
        let oz = -250_000.0_f64;
        let base = BrepSolid::make_box([10.0, 10.0, 10.0], [ox, oy, oz]).expect("base");
        let step = BrepSolid::make_box([5.0, 10.0, 0.001], [ox, oy, oz + 10.0]).expect("step");
        let solid = base.fuse(&step).expect("fuse");
        let mut legacy = solid.tessellate(0.05, 0.25);

        // Strip all floating-origin & f64 metadata to simulate a legacy global-f32 deserialized mesh
        legacy.origin_offset_mm = [0.0; 3];
        legacy.local_positions.clear();
        legacy.local_edge_positions.clear();
        for f in &mut legacy.faces {
            f.centroid_f64 = None;
            f.axis_origin_f64 = None;
            f.bbox_min_f64 = None;
            f.bbox_max_f64 = None;
        }
        for e in &mut legacy.edges {
            e.midpoint_f64 = None;
            e.bbox_min_f64 = None;
            e.bbox_max_f64 = None;
        }

        assert!(!legacy.has_floating_origin_local());
        assert!(!legacy.has_floating_origin_local_edges());
        let bvh = MeshBvh::build(&legacy, 1);
        assert!(!bvh.uses_local_positions());

        let w = 800.0_f32;
        let h = 600.0_f32;
        let aspect = w / h;
        let mut cam = OrbitCamera::default();
        cam.set_standard_view(StandardView::Front);
        cam.set_target_f64([ox + 5.0, oy + 5.0, oz + 10.0]);
        cam.distance = 35.0;

        let (u_s, v_s) = cam
            .project_world_f64_to_uv([ox + 2.5, oy + 5.0, oz + 10.001], aspect)
            .expect("step uv");
        let (u_b, v_b) = cam
            .project_world_f64_to_uv([ox + 7.5, oy + 5.0, oz + 10.000], aspect)
            .expect("base uv");

        let p_s = pick_mesh_bvh(
            &legacy,
            &bvh,
            &cam,
            u_s,
            v_s,
            w,
            h,
            false,
            SelectionFilter::FacesOnly,
        )
        .expect("legacy mesh face pick must still work without panic");
        let p_b = pick_mesh_bvh(
            &legacy,
            &bvh,
            &cam,
            u_b,
            v_b,
            w,
            h,
            false,
            SelectionFilter::FacesOnly,
        )
        .expect("legacy mesh base pick must still work without panic");

        // MUST honestly report LegacyWorldF32 rather than pretending FloatingOriginF64!
        assert_eq!(p_s.precision, PickPrecision::LegacyWorldF32);
        assert_eq!(p_b.precision, PickPrecision::LegacyWorldF32);

        // Demonstrate the real legacy f32 quantization: the 1 um Z step collapsed to 0.0 mm in legacy f32!
        assert!(
            (p_s.hit_point_mm_f64[2] - p_b.hit_point_mm_f64[2]).abs() < 1e-9,
            "legacy f32 mesh collapses 1 um Z step at 250 m (proving LegacyWorldF32 provenance is essential)"
        );

        let mp_face = HainbuchCadApp::build_measure_pick(
            &legacy,
            p_s.face_id,
            None,
            p_s.hit_point_mm_f64,
            p_s.precision,
        )
        .expect("legacy measure face pick");
        assert_eq!(mp_face.precision, PickPrecision::LegacyWorldF32);

        let first_eid = legacy.edges.first().expect("at least one edge").id;
        let mp_edge = HainbuchCadApp::build_measure_pick(
            &legacy,
            None,
            Some(first_eid),
            p_s.hit_point_mm_f64,
            PickPrecision::FloatingOriginF64,
        )
        .expect("legacy measure edge pick");
        assert_eq!(
            mp_edge.precision,
            PickPrecision::LegacyWorldF32,
            "edge without midpoint_f64 must honestly report LegacyWorldF32"
        );

        // Marquee on legacy mesh must also execute cleanly without panic
        let (mf, _me) = pick_marquee(
            &legacy,
            &cam,
            w,
            h,
            Vec2::ZERO,
            Vec2::new(w, h),
            MarqueeMode::Crossing,
        );
        assert!(!mf.is_empty());
    }
}
