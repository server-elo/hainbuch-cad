//! BVH-accelerated 3D B-Rep picking (exact faces, occlusion-aware edges, and Window/Crossing marquee).

use crate::viewport::bvh::MeshBvh;
use crate::viewport::camera::{FloatingOriginFrame, OrbitCamera};
use crate::viewport::selection::{MarqueeMode, SelectionFilter};
use glam::{Mat4, Vec2, Vec3, Vec4};
use hainbuch_core::{BasePlane, FeatureId, ResolvedRefPlane};
use hainbuch_kernel::{CurveKind, PlaneFrame, RenderMesh, SurfaceKind};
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

/// Identifies which geometric entity owns `RayPick::hit_point_mm_f64`, `hit_t_mm`, and `precision`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PickEntityKind {
    Face,
    Edge,
}

/// Entity-specific `f64` pick hit preserving exact per-entity coordinates, ray depth, and precision.
#[derive(Debug, Clone, Copy)]
pub struct EntityHitF64 {
    pub id: u32,
    pub hit_point_mm_f64: [f64; 3],
    pub hit_t_mm: f64,
    pub precision: PickPrecision,
}

#[derive(Debug, Clone, Copy)]
pub struct RayPick {
    pub face_id: Option<u32>,
    pub edge_id: Option<u32>,
    /// Exact face-hit geometry (id, 3D point, depth, precision) when a B-Rep face was intersected.
    pub face_hit: Option<EntityHitF64>,
    /// Exact edge-hit geometry (id, 3D point, depth, precision) when a visible B-Rep edge was matched.
    pub edge_hit: Option<EntityHitF64>,
    /// Which entity (`Face` or `Edge`) is the primary selection owning `hit_point_mm_f64`,
    /// `hit_t_mm`, and `precision`.
    pub primary_kind: PickEntityKind,
    /// Exact `f64` world-space hit point (mm) of the primary entity, without global `f32` round-trip.
    pub hit_point_mm_f64: [f64; 3],
    /// Exact `f64` camera-relative hit depth along the picking ray (mm) of the primary entity.
    pub hit_t_mm: f64,
    /// Precision provenance of the primary entity.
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

/// Clips a 3D edge segment `[wa_f64, wb_f64]` against the camera's near (`z >= 0`), far
/// (`w - z >= 0`), and positive-`w` frustum planes in exact homogeneous `f64` clip space,
/// measures 2D viewport pixel proximity in `f64`, and recovers the exact 3D point on the
/// segment via perspective-correct homogeneous rational interpolation:
/// `s_clipped = (f * w0) / ((1 - f) * w1 + f * w0)` (reducing identically to `f` in orthographic).
///
/// Returns `(dist_px_f64, pt_world_mm_f64, pt_rel_mm_f64)` when any visible portion lies in front
/// of the camera frustum.
#[allow(clippy::too_many_arguments)]
fn eval_edge_segment_perspective_f64(
    wa_f64: [f64; 3],
    wb_f64: [f64; 3],
    origin_shift_mm: [f64; 3],
    camera: &OrbitCamera,
    aspect: f32,
    cursor_px: [f64; 2],
    viewport_w: f64,
    viewport_h: f64,
) -> Option<(f64, [f64; 3], [f64; 3])> {
    let pa_rel = [
        wa_f64[0] - origin_shift_mm[0],
        wa_f64[1] - origin_shift_mm[1],
        wa_f64[2] - origin_shift_mm[2],
    ];
    let pb_rel = [
        wb_f64[0] - origin_shift_mm[0],
        wb_f64[1] - origin_shift_mm[1],
        wb_f64[2] - origin_shift_mm[2],
    ];
    let ca = camera.project_rel_f64_to_clip(pa_rel, aspect)?;
    let cb = camera.project_rel_f64_to_clip(pb_rel, aspect)?;

    // Exact homogeneous clipping of C(s) = ca + s * (cb - ca), s in [0, 1]
    // against w >= 1e-9, z >= 0 (near plane), and w - z >= 0 (far plane).
    let mut s0 = 0.0_f64;
    let mut s1 = 1.0_f64;
    let half_spaces = [
        (ca[3] - 1e-9, cb[3] - 1e-9),
        (ca[2], cb[2]),
        (ca[3] - ca[2], cb[3] - cb[2]),
    ];
    for (fa, fb) in half_spaces {
        let df = fb - fa;
        let f0 = fa + df * s0;
        let f1 = fa + df * s1;
        if f0 < 0.0 && f1 < 0.0 {
            return None;
        }
        if f0 < 0.0 {
            let denom = f1 - f0;
            if denom.abs() <= 1e-18 {
                return None;
            }
            s0 += (s1 - s0) * (-f0 / denom);
        } else if f1 < 0.0 {
            let denom = f0 - f1;
            if denom.abs() <= 1e-18 {
                return None;
            }
            s1 -= (s1 - s0) * (-f1 / denom);
        }
        if s0 > s1 {
            return None;
        }
    }

    let lerp4 = |t: f64| -> [f64; 4] {
        [
            ca[0] + (cb[0] - ca[0]) * t,
            ca[1] + (cb[1] - ca[1]) * t,
            ca[2] + (cb[2] - ca[2]) * t,
            ca[3] + (cb[3] - ca[3]) * t,
        ]
    };
    let c0 = lerp4(s0);
    let c1 = lerp4(s1);
    let w0 = c0[3];
    let w1 = c1[3];
    if !w0.is_finite() || !w1.is_finite() || w0 <= 1e-9 || w1 <= 1e-9 {
        return None;
    }

    let sa = [
        ((c0[0] / w0) * 0.5 + 0.5) * viewport_w,
        (0.5 - (c0[1] / w0) * 0.5) * viewport_h,
    ];
    let sb = [
        ((c1[0] / w1) * 0.5 + 0.5) * viewport_w,
        (0.5 - (c1[1] / w1) * 0.5) * viewport_h,
    ];
    let ab = [sb[0] - sa[0], sb[1] - sa[1]];
    let len2 = ab[0] * ab[0] + ab[1] * ab[1];
    let (dist_px, s_clipped) = if len2 < 1e-12 {
        // Segment projects onto a single screen point (pointing along view ray):
        // choose the nearer visible clipped endpoint in NDC depth.
        let dx = cursor_px[0] - sa[0];
        let dy = cursor_px[1] - sa[1];
        let z0 = c0[2] / w0;
        let z1 = c1[2] / w1;
        (dx.hypot(dy), if z0 <= z1 { 0.0 } else { 1.0 })
    } else {
        let ap = [cursor_px[0] - sa[0], cursor_px[1] - sa[1]];
        let frac = ((ap[0] * ab[0] + ap[1] * ab[1]) / len2).clamp(0.0, 1.0);
        let proj = [sa[0] + ab[0] * frac, sa[1] + ab[1] * frac];
        let dist_px = (cursor_px[0] - proj[0]).hypot(cursor_px[1] - proj[1]);
        // Exact perspective-correct 3D interpolation parameter along clipped segment [c0, c1]:
        // p_ndc(s) = ((1-s)*w0*p0 + s*w1*p1) / ((1-s)*w0 + s*w1) == (1-f)*p0 + f*p1
        // => s = (f * w0) / ((1 - f) * w1 + f * w0)
        let denom = (1.0 - frac) * w1 + frac * w0;
        let s_persp = if denom.abs() > 1e-18 {
            ((frac * w0) / denom).clamp(0.0, 1.0)
        } else {
            frac
        };
        (dist_px, s_persp)
    };

    let s_full = (s0 + s_clipped * (s1 - s0)).clamp(0.0, 1.0);
    let pt_world_f64 = [
        wa_f64[0] + (wb_f64[0] - wa_f64[0]) * s_full,
        wa_f64[1] + (wb_f64[1] - wa_f64[1]) * s_full,
        wa_f64[2] + (wb_f64[2] - wa_f64[2]) * s_full,
    ];
    let pt_rel_f64 = [
        pt_world_f64[0] - origin_shift_mm[0],
        pt_world_f64[1] - origin_shift_mm[1],
        pt_world_f64[2] - origin_shift_mm[2],
    ];
    Some((dist_px, pt_world_f64, pt_rel_f64))
}

/// Checks whether a 3D point `pt_rel_f64` on edge `eid` is occluded by the solid mesh along the
/// direct visibility ray from the camera frustum near plane to `pt_rel_f64`.
///
/// Eliminates both parallax bias (hovering beside a visible silhouette edge) and coarse
/// `camera.distance * 0.014` depth leaks (which falsely exposed occluded edges behind `1 µm` steps
/// and thin walls). Only curved self-adjacent faces get a bounded tessellation chord-sag allowance.
fn is_edge_point_occluded_f64(
    mesh: &RenderMesh,
    bvh: &MeshBvh,
    camera: &OrbitCamera,
    origin_shift_mm: [f64; 3],
    pt_rel_f64: [f64; 3],
    eid: u32,
) -> bool {
    let Some((vis_o, vis_dir, t_target)) = camera.visibility_ray_to_rel_point_f64(pt_rel_f64)
    else {
        return true;
    };
    let Some(vis_hit) = bvh.raycast_rel_f64(mesh, vis_o, vis_dir, origin_shift_mm) else {
        return false;
    };
    let depth_behind_mm = t_target - vis_hit.t_mm;
    if depth_behind_mm <= 5e-4 {
        // Point lies on or in front of the nearest surface (within 0.5 um numerical tolerance)
        return false;
    }

    // Check whether the blocking triangle belongs to a curved face adjacent to this very edge
    // (tessellation chord sag on convex cylindrical/curved rims, NOT an unrelated occluding wall).
    if let Some(edge_meta) = mesh.edges.iter().find(|e| e.id == eid) {
        let is_own_face = edge_meta.face_ids.contains(&vis_hit.face_id);
        if is_own_face {
            let blocking_is_planar = mesh
                .faces
                .iter()
                .find(|f| f.id == vis_hit.face_id)
                .map(|f| f.is_planar && f.surface_type == SurfaceKind::Plane)
                .unwrap_or(false);
            if !blocking_is_planar || edge_meta.curve_type != CurveKind::Line {
                // Bounded chord-sag tolerance for curved faces/edges only (never distance-scaled!)
                let sag_tol_mm = if edge_meta.is_circular && edge_meta.radius_mm > 0.0 {
                    (edge_meta.radius_mm * 0.02).clamp(0.05, 0.35)
                } else {
                    0.15
                };
                return depth_behind_mm > sag_tol_mm;
            }
        }
    }

    // Blocked strictly by an unrelated face (or an edge's own planar face) by > 0.5 um
    true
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
    let (origin_shift_mm, ray_o_rel_f64, ray_d_f64) = camera.screen_ray_rel_f64(u, v, aspect)?;

    // 1. O(log N) full-`f64` floating-origin BVH ray-triangle intersection for exact B-Rep faces
    let face_hit = bvh
        .raycast_rel_f64(mesh, ray_o_rel_f64, ray_d_f64, origin_shift_mm)
        .map(|fh| EntityHitF64 {
            id: fh.face_id,
            hit_point_mm_f64: fh.hit_world_mm_f64,
            hit_t_mm: fh.t_mm,
            precision: if fh.uses_floating_origin_local {
                PickPrecision::FloatingOriginF64
            } else {
                PickPrecision::LegacyWorldF32
            },
        });

    // 2. Perspective-correct `f64` edge picking with frustum near/far clipping & direct visibility check
    let mut edge_hit: Option<EntityHitF64> = None;
    let edge_precision = if mesh.has_floating_origin_local_edges() {
        PickPrecision::FloatingOriginF64
    } else {
        PickPrecision::LegacyWorldF32
    };

    if filter != SelectionFilter::FacesOnly && filter != SelectionFilter::Body {
        let w_f64 = f64::from(viewport_w);
        let h_f64 = f64::from(viewport_h);
        let cursor_px = [f64::from(u) * w_f64, f64::from(v) * h_f64];
        let max_px_dist = if prefer_edges || filter == SelectionFilter::EdgesOnly {
            10.5_f64
        } else {
            6.5_f64
        };
        let mut best_edge_score = max_px_dist;
        let mut best_edge_t = f64::INFINITY;

        let seg_count = mesh.edge_positions.len() / 2;
        for s in 0..seg_count {
            let Some(&eid) = mesh.edge_segment_ids.get(2 * s) else {
                continue;
            };
            let (Some(wa_f64), Some(wb_f64)) = (
                mesh.edge_world_position_f64(2 * s),
                mesh.edge_world_position_f64(2 * s + 1),
            ) else {
                continue;
            };
            let Some((dist_px, pt_world_f64, pt_rel_f64)) = eval_edge_segment_perspective_f64(
                wa_f64,
                wb_f64,
                origin_shift_mm,
                camera,
                aspect,
                cursor_px,
                w_f64,
                h_f64,
            ) else {
                continue;
            };
            // Fast reject segments outside current best screen radius (allow slight tie window
            // so a strictly nearer overlapping edge wins when two edges project to the same pixel)
            if dist_px > best_edge_score + 0.25 {
                continue;
            }
            let t_edge_f64 = (pt_rel_f64[0] - ray_o_rel_f64[0]) * ray_d_f64[0]
                + (pt_rel_f64[1] - ray_o_rel_f64[1]) * ray_d_f64[1]
                + (pt_rel_f64[2] - ray_o_rel_f64[2]) * ray_d_f64[2];
            if !t_edge_f64.is_finite() || t_edge_f64 <= 0.0 {
                continue;
            }
            let clearly_closer_px = dist_px + 0.25 < best_edge_score;
            let same_px_but_nearer_depth =
                (dist_px - best_edge_score).abs() <= 0.25 && t_edge_f64 < best_edge_t;
            if !clearly_closer_px && !same_px_but_nearer_depth {
                continue;
            }
            // Direct parallax-free visibility check against solid BVH
            if bvh.node_count() > 0
                && is_edge_point_occluded_f64(mesh, bvh, camera, origin_shift_mm, pt_rel_f64, eid)
            {
                continue;
            }
            best_edge_score = dist_px;
            best_edge_t = t_edge_f64;
            edge_hit = Some(EntityHitF64 {
                id: eid,
                hit_point_mm_f64: pt_world_f64,
                hit_t_mm: t_edge_f64,
                precision: edge_precision,
            });
        }
    }

    if filter == SelectionFilter::EdgesOnly {
        return edge_hit.map(|eh| RayPick {
            face_id: None,
            edge_id: Some(eh.id),
            face_hit: None,
            edge_hit: Some(eh),
            primary_kind: PickEntityKind::Edge,
            hit_point_mm_f64: eh.hit_point_mm_f64,
            hit_t_mm: eh.hit_t_mm,
            precision: eh.precision,
        });
    }

    // In SelectionFilter::All, an edge hit takes selection priority (matching SelectionEngine::apply_click),
    // while both `face_hit` and `edge_hit` remain cleanly separated for downstream consumers.
    if let Some(eh) = edge_hit {
        Some(RayPick {
            face_id: face_hit.map(|fh| fh.id),
            edge_id: Some(eh.id),
            face_hit,
            edge_hit: Some(eh),
            primary_kind: PickEntityKind::Edge,
            hit_point_mm_f64: eh.hit_point_mm_f64,
            hit_t_mm: eh.hit_t_mm,
            precision: eh.precision,
        })
    } else {
        face_hit.map(|fh| RayPick {
            face_id: Some(fh.id),
            edge_id: None,
            face_hit: Some(fh),
            edge_hit: None,
            primary_kind: PickEntityKind::Face,
            hit_point_mm_f64: fh.hit_point_mm_f64,
            hit_t_mm: fh.hit_t_mm,
            precision: fh.precision,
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

    #[test]
    fn oblique_edge_picking_is_perspective_correct_near_clipped_and_ortho_exact_at_0m_250m_750m() {
        let w = 800.0_f32;
        let h = 600.0_f32;
        let aspect = w / h;

        let make_single_edge_mesh = |pa: [f64; 3], pb: [f64; 3], eid: u32| -> RenderMesh {
            let off = [
                0.5 * (pa[0] + pb[0]),
                0.5 * (pa[1] + pb[1]),
                0.5 * (pa[2] + pb[2]),
            ];
            RenderMesh {
                edge_positions: vec![
                    [pa[0] as f32, pa[1] as f32, pa[2] as f32],
                    [pb[0] as f32, pb[1] as f32, pb[2] as f32],
                ],
                edge_segment_ids: vec![eid, eid],
                origin_offset_mm: off,
                local_edge_positions: vec![
                    [
                        (pa[0] - off[0]) as f32,
                        (pa[1] - off[1]) as f32,
                        (pa[2] - off[2]) as f32,
                    ],
                    [
                        (pb[0] - off[0]) as f32,
                        (pb[1] - off[1]) as f32,
                        (pb[2] - off[2]) as f32,
                    ],
                ],
                ..RenderMesh::default()
            }
        };

        for (label, shift) in [
            ("0m", [0.0_f64, 0.0, 0.0]),
            ("250m", [250_000.0_f64, 250_000.0, -250_000.0]),
            ("750m", [500_000.0_f64, 900_000.0, -750_000.0]),
        ] {
            // Eye sits at shift + (0, 0, +100) looking along -Z.
            // Endpoint A at depth w_a = 15 mm (z = +85), Endpoint B at depth w_b = 135 mm (z = -35) => 9x depth ratio.
            let pa = [shift[0] - 2.0, shift[1], shift[2] + 85.0];
            let pb = [shift[0] + 18.0, shift[1], shift[2] - 35.0];
            let edge_mesh = make_single_edge_mesh(pa, pb, 42);
            let bvh = MeshBvh::build(&edge_mesh, 1);

            // 1. Perspective mode: test screen midpoint (0.5), quarter points (0.25, 0.75), and both endpoints (0.0, 1.0)
            let mut cam_p = OrbitCamera::default();
            cam_p.set_standard_view(StandardView::Front);
            cam_p.projection = ProjectionMode::Perspective;
            cam_p.set_target_f64(shift);
            cam_p.distance = 100.0;

            let (ua, va) = cam_p.project_world_f64_to_uv(pa, aspect).expect("ua");
            let (ub, vb) = cam_p.project_world_f64_to_uv(pb, aspect).expect("ub");
            let wa_depth = 15.0_f64;
            let wb_depth = 135.0_f64;

            for frac_2d in [0.0_f64, 0.25, 0.5, 0.75, 1.0] {
                let u_q = (f64::from(ua) + (f64::from(ub) - f64::from(ua)) * frac_2d) as f32;
                let v_q = (f64::from(va) + (f64::from(vb) - f64::from(va)) * frac_2d) as f32;
                let expected_s =
                    (frac_2d * wa_depth) / ((1.0 - frac_2d) * wb_depth + frac_2d * wa_depth);
                let expected_pt = [
                    pa[0] + (pb[0] - pa[0]) * expected_s,
                    pa[1] + (pb[1] - pa[1]) * expected_s,
                    pa[2] + (pb[2] - pa[2]) * expected_s,
                ];

                let hit = pick_mesh_bvh(
                    &edge_mesh,
                    &bvh,
                    &cam_p,
                    u_q,
                    v_q,
                    w,
                    h,
                    true,
                    SelectionFilter::EdgesOnly,
                )
                .unwrap_or_else(|| panic!("{label}/persp frac={frac_2d}: edge pick failed"));
                assert_eq!(hit.primary_kind, PickEntityKind::Edge);
                assert_eq!(hit.edge_id, Some(42));
                assert!(hit.face_id.is_none() && hit.face_hit.is_none());
                assert_eq!(hit.precision, PickPrecision::FloatingOriginF64);

                let err_mm = ((hit.hit_point_mm_f64[0] - expected_pt[0]).powi(2)
                    + (hit.hit_point_mm_f64[1] - expected_pt[1]).powi(2)
                    + (hit.hit_point_mm_f64[2] - expected_pt[2]).powi(2))
                .sqrt();
                assert!(
                    err_mm < 1e-3,
                    "{label}/persp frac={frac_2d}: expected perspective-correct 3D point {expected_pt:?}, got {:?} (err={err_mm:.6} mm)",
                    hit.hit_point_mm_f64
                );

                // Verify recovered 3D hit lies directly ON the analytical picking ray at `hit_t_mm`
                let (oshift, ro, rd) = cam_p.screen_ray_rel_f64(u_q, v_q, aspect).expect("ray f64");
                let ray_pt = [
                    oshift[0] + ro[0] + rd[0] * hit.hit_t_mm,
                    oshift[1] + ro[1] + rd[1] * hit.hit_t_mm,
                    oshift[2] + ro[2] + rd[2] * hit.hit_t_mm,
                ];
                let ray_err = ((hit.hit_point_mm_f64[0] - ray_pt[0]).powi(2)
                    + (hit.hit_point_mm_f64[1] - ray_pt[1]).powi(2)
                    + (hit.hit_point_mm_f64[2] - ray_pt[2]).powi(2))
                .sqrt();
                assert!(
                    ray_err < 1e-3,
                    "{label}/persp frac={frac_2d}: edge hit must match picking ray depth (ray_err={ray_err:.6} mm)"
                );
            }

            // 2. Orthographic control case: equal clip w = 1 -> screen midpoint == 3D midpoint (s == 0.5)
            let mut cam_o = OrbitCamera::default();
            cam_o.set_standard_view(StandardView::Front);
            cam_o.projection = ProjectionMode::Orthographic;
            cam_o.set_target_f64(shift);
            cam_o.distance = 100.0;

            let (oua, ova) = cam_o.project_world_f64_to_uv(pa, aspect).expect("oua");
            let (oub, ovb) = cam_o.project_world_f64_to_uv(pb, aspect).expect("oub");
            let hit_o = pick_mesh_bvh(
                &edge_mesh,
                &bvh,
                &cam_o,
                0.5 * (oua + oub),
                0.5 * (ova + ovb),
                w,
                h,
                true,
                SelectionFilter::EdgesOnly,
            )
            .unwrap_or_else(|| panic!("{label}/ortho: edge pick failed"));
            let mid_3d = [
                0.5 * (pa[0] + pb[0]),
                0.5 * (pa[1] + pb[1]),
                0.5 * (pa[2] + pb[2]),
            ];
            let err_o = ((hit_o.hit_point_mm_f64[0] - mid_3d[0]).powi(2)
                + (hit_o.hit_point_mm_f64[1] - mid_3d[1]).powi(2)
                + (hit_o.hit_point_mm_f64[2] - mid_3d[2]).powi(2))
            .sqrt();
            assert!(
                err_o < 1e-3,
                "{label}/ortho: screen midpoint must match 3D midpoint {mid_3d:?}, got {:?} (err={err_o:.6} mm)",
                hit_o.hit_point_mm_f64
            );

            // 3. Near-plane clipping: endpoint A lies BEHIND camera eye (z = +120, eye at +100, w < 0),
            // endpoint B lies in front of near plane (z = -20, depth = 120). Clicking a visible point
            // on the segment (s = 0.75 => z = +15, depth = 85 mm) must succeed accurately!
            let pa_behind = [shift[0] - 4.0, shift[1], shift[2] + 120.0];
            let pb_front = [shift[0] + 12.0, shift[1], shift[2] - 20.0];
            let clipped_mesh = make_single_edge_mesh(pa_behind, pb_front, 77);
            let clipped_bvh = MeshBvh::build(&clipped_mesh, 2);
            let s_vis = 0.75_f64;
            let vis_pt = [
                pa_behind[0] + (pb_front[0] - pa_behind[0]) * s_vis,
                pa_behind[1] + (pb_front[1] - pa_behind[1]) * s_vis,
                pa_behind[2] + (pb_front[2] - pa_behind[2]) * s_vis,
            ];
            let (uv_x, uv_y) = cam_p
                .project_world_f64_to_uv(vis_pt, aspect)
                .expect("visible point on near-clipped edge projects");
            let hit_clip = pick_mesh_bvh(
                &clipped_mesh,
                &clipped_bvh,
                &cam_p,
                uv_x,
                uv_y,
                w,
                h,
                true,
                SelectionFilter::EdgesOnly,
            )
            .unwrap_or_else(|| {
                panic!("{label}/near-clip: visible portion of clipped edge must be pickable")
            });
            assert_eq!(hit_clip.edge_id, Some(77));
            let err_clip = ((hit_clip.hit_point_mm_f64[0] - vis_pt[0]).powi(2)
                + (hit_clip.hit_point_mm_f64[1] - vis_pt[1]).powi(2)
                + (hit_clip.hit_point_mm_f64[2] - vis_pt[2]).powi(2))
            .sqrt();
            assert!(
                err_clip < 1e-3,
                "{label}/near-clip: expected {vis_pt:?}, got {:?} (err={err_clip:.6} mm)",
                hit_clip.hit_point_mm_f64
            );

            // 4. Degenerate view-aligned edge (pointing straight along camera -Z ray):
            // must return the nearer visible endpoint, never the hidden far endpoint.
            let p_far = [shift[0], shift[1], shift[2] - 20.0];
            let p_near = [shift[0], shift[1], shift[2] + 40.0];
            // Put far endpoint FIRST in edge_positions to prove ordering doesn't pick the back end!
            let aligned_mesh = make_single_edge_mesh(p_far, p_near, 99);
            let aligned_bvh = MeshBvh::build(&aligned_mesh, 3);
            let hit_al = pick_mesh_bvh(
                &aligned_mesh,
                &aligned_bvh,
                &cam_p,
                0.5,
                0.5,
                w,
                h,
                true,
                SelectionFilter::EdgesOnly,
            )
            .expect("view-aligned edge pick");
            assert!(
                (hit_al.hit_point_mm_f64[2] - p_near[2]).abs() < 1e-4,
                "{label}/view-aligned: must return front endpoint Z={}, got {}",
                p_near[2],
                hit_al.hit_point_mm_f64[2]
            );
        }
    }

    #[test]
    fn edge_occlusion_rejects_hidden_1um_step_and_thin_wall_edges_while_preserving_visible_rims_and_provenance(
    ) {
        use hainbuch_kernel::BrepSolid;

        let w = 800.0_f32;
        let h = 600.0_f32;
        let aspect = w / h;

        for (label, shift) in [
            ("250m", [250_000.0_f64, 250_000.0, -250_000.0]),
            ("750m", [500_000.0_f64, 900_000.0, -750_000.0]),
        ] {
            let [ox, oy, oz] = shift;

            // 1. Real OCCT 1 um step viewed obliquely from -X (yaw = -0.6):
            // the vertical riser faces +X (away from camera), so `seam_bot` at Z = oz + 10.000 is
            // occluded behind the solid front step face at Z = oz + 10.001!
            let base = BrepSolid::make_box([10.0, 10.0, 10.0], [ox, oy, oz]).expect("base");
            let step =
                BrepSolid::make_box([5.0, 10.0, 0.001], [ox, oy, oz + 10.0]).expect("1um step");
            let solid = base.fuse(&step).expect("fuse");
            let mesh = solid.tessellate(0.05, 0.25);
            let bvh_step = MeshBvh::build(&mesh, 1);

            let seam_top = mesh
                .edges
                .iter()
                .find(|e| {
                    let m = e.midpoint_world_f64();
                    (m[0] - (ox + 5.0)).abs() < 0.05
                        && (m[1] - (oy + 5.0)).abs() < 0.05
                        && (m[2] - (oz + 10.001)).abs() < 1e-4
                })
                .expect("seam_top");
            let seam_bot = mesh
                .edges
                .iter()
                .find(|e| {
                    let m = e.midpoint_world_f64();
                    (m[0] - (ox + 5.0)).abs() < 0.05
                        && (m[1] - (oy + 5.0)).abs() < 0.05
                        && (m[2] - (oz + 10.000)).abs() < 1e-4
                })
                .expect("seam_bot");
            assert_ne!(seam_top.id, seam_bot.id);

            let mut cam_occ = OrbitCamera::default();
            cam_occ.set_target_f64([ox + 5.0, oy + 5.0, oz + 10.0]);
            cam_occ.yaw = -0.6;
            cam_occ.pitch = 0.0;
            cam_occ.distance = 35.0;
            let (ub_s, vb_s) = cam_occ
                .project_world_f64_to_uv(seam_bot.midpoint_world_f64(), aspect)
                .expect("project seam_bot");
            let pick_occ = pick_mesh_bvh(
                &mesh,
                &bvh_step,
                &cam_occ,
                ub_s,
                vb_s,
                w,
                h,
                true,
                SelectionFilter::All,
            )
            .expect("pick at 1 um seam");
            assert_ne!(
                pick_occ.edge_id,
                Some(seam_bot.id),
                "{label}: occluded 1 um bottom seam edge #{} must NOT be picked through the solid step face",
                seam_bot.id
            );
            assert_eq!(
                pick_occ.edge_id,
                Some(seam_top.id),
                "{label}: visible front 1 um step seam edge #{} must win over occluded bottom seam",
                seam_top.id
            );

            // 2. Occluded back-rib edge behind a 0.20 mm thin plate (total occlusion depth 0.25 mm,
            // which previously slipped past camera.distance * 0.014 = 0.49 mm!):
            let thin = BrepSolid::make_box([10.0, 10.0, 0.2], [ox, oy, oz]).expect("thin plate");
            let back_rib =
                BrepSolid::make_box([2.0, 10.0, 0.05], [ox + 4.0, oy, oz - 0.05]).expect("rib");
            let thin_solid = thin.fuse(&back_rib).expect("fuse thin");
            let tm = thin_solid.tessellate(0.05, 0.25);
            let tb = MeshBvh::build(&tm, 2);
            let back_edge = tm
                .edges
                .iter()
                .find(|e| {
                    let m = e.midpoint_world_f64();
                    (m[0] - (ox + 4.0)).abs() < 0.05
                        && (m[1] - (oy + 5.0)).abs() < 0.05
                        && (m[2] - (oz - 0.05)).abs() < 0.01
                })
                .expect("back rib edge");

            let mut cam_front = OrbitCamera::default();
            cam_front.set_standard_view(StandardView::Front);
            cam_front.set_target_f64([ox + 5.0, oy + 5.0, oz + 0.1]);
            cam_front.distance = 35.0;
            let (u_back, v_back) = cam_front
                .project_world_f64_to_uv(back_edge.midpoint_world_f64(), aspect)
                .expect("project back edge");
            let pick_back = pick_mesh_bvh(
                &tm,
                &tb,
                &cam_front,
                u_back,
                v_back,
                w,
                h,
                true,
                SelectionFilter::All,
            )
            .expect("front plate face pick");
            assert_eq!(
                pick_back.edge_id, None,
                "{label}: occluded back-side edge #{} behind 0.2 mm wall must NOT leak through front face",
                back_edge.id
            );
            assert_eq!(pick_back.primary_kind, PickEntityKind::Face);
            assert!(pick_back.face_hit.is_some() && pick_back.edge_hit.is_none());

            // 3. Provenance separation when hovering 4 px beside a visible front edge (both face & edge hit):
            let (ue_t, ve_t) = cam_front
                .project_world_f64_to_uv([ox + 0.0, oy + 5.0, oz + 0.2], aspect)
                .expect("front left edge uv");
            // Offset 4 px inward onto the front face (inside the 10.5 px edge halo)
            let u_near_edge = ue_t + 4.0 / w;
            let pick_both = pick_mesh_bvh(
                &tm,
                &tb,
                &cam_front,
                u_near_edge,
                ve_t,
                w,
                h,
                true,
                SelectionFilter::All,
            )
            .expect("near-edge pick hits both face and edge");
            assert_eq!(pick_both.primary_kind, PickEntityKind::Edge);
            let eh = pick_both.edge_hit.expect("edge_hit present");
            let fh = pick_both.face_hit.expect("face_hit present");
            assert_eq!(pick_both.edge_id, Some(eh.id));
            assert_eq!(pick_both.face_id, Some(fh.id));
            assert_eq!(pick_both.hit_point_mm_f64, eh.hit_point_mm_f64);
            assert_eq!(pick_both.hit_t_mm, eh.hit_t_mm);
            assert_eq!(pick_both.precision, eh.precision);
            // Face hit stays on the interior cursor ray (> 0.02 mm away from edge in X), never overwritten by edge point!
            assert!(
                (fh.hit_point_mm_f64[0] - eh.hit_point_mm_f64[0]).abs() > 0.02,
                "{label}: face_hit and edge_hit must remain strictly separated (face={:?}, edge={:?})",
                fh.hit_point_mm_f64,
                eh.hit_point_mm_f64
            );
        }

        // 4. UX preservation on curved B-Rep geometry (cylinder + sample Hainbuch flange):
        // hovering 4 px beside a visible top circular rim edge must STILL pick that circular edge,
        // while an occluded back-side circular rim behind the cylinder wall must stay rejected!
        let cyl = BrepSolid::make_cylinder(30.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0])
            .expect("cylinder");
        let cyl_mesh = cyl.tessellate(0.25, 0.25);
        let cyl_bvh = MeshBvh::build(&cyl_mesh, 8);
        let top_rim = cyl_mesh
            .edges
            .iter()
            .find(|e| e.is_circular && (e.midpoint_world_f64()[1] - 20.0).abs() < 0.1)
            .expect("cylinder top circular rim");
        let bot_rim = cyl_mesh
            .edges
            .iter()
            .find(|e| e.is_circular && e.midpoint_world_f64()[1].abs() < 0.1)
            .expect("cylinder bottom circular rim");
        assert_ne!(top_rim.id, bot_rim.id);

        let mut cam_cyl = OrbitCamera::default();
        cam_cyl.set_target_f64([0.0, 10.0, 0.0]);
        cam_cyl.yaw = 0.0;
        cam_cyl.pitch = 0.75; // oblique top-front view looking down along -Z/-Y
        cam_cyl.distance = 140.0;

        // Pick a point on the front of the top circular rim (0, 20, +30) hovered 4 px inward
        let (ut, vt) = cam_cyl
            .project_world_f64_to_uv([0.0, 20.0, 30.0], aspect)
            .expect("top rim front uv");
        let pick_top_rim = pick_mesh_bvh(
            &cyl_mesh,
            &cyl_bvh,
            &cam_cyl,
            ut,
            vt - 4.0 / h,
            w,
            h,
            true,
            SelectionFilter::All,
        )
        .expect("visible curved top rim pick");
        assert_eq!(
            pick_top_rim.edge_id,
            Some(top_rim.id),
            "visible curved circular rim edge must remain pickable when hovered 4 px off-center"
        );

        // Aim directly at the OCCLUDED back side of the bottom circular rim (0, 0, -30) through the cylinder
        let (ub_occ, vb_occ) = cam_cyl
            .project_world_f64_to_uv([0.0, 0.0, -30.0], aspect)
            .expect("occluded bottom rim back uv");
        let pick_bot_occ = pick_mesh_bvh(
            &cyl_mesh,
            &cyl_bvh,
            &cam_cyl,
            ub_occ,
            vb_occ,
            w,
            h,
            true,
            SelectionFilter::All,
        )
        .expect("cylinder body face pick");
        assert_ne!(
            pick_bot_occ.edge_id,
            Some(bot_rim.id),
            "occluded back side of bottom circular rim must not be picked through the cylinder body"
        );

        // Also confirm exact 0-px click on a visible top circular edge of `sample_hainbuch_flange` picks it
        let flange = PartDocument::sample_hainbuch_flange();
        let fout = flange.rebuild(0.25);
        let fbvh = MeshBvh::build(&fout.mesh, 9);
        let circ_edge = fout
            .mesh
            .edges
            .iter()
            .filter(|e| e.is_circular && e.radius_mm > 20.0)
            .max_by(|a, b| {
                a.midpoint_world_f64()[1]
                    .partial_cmp(&b.midpoint_world_f64()[1])
                    .unwrap_or(std::cmp::Ordering::Equal)
            })
            .expect("top circular rim edge on flange");
        let mut cam_flange = OrbitCamera::default();
        cam_flange.set_standard_view(StandardView::Top);
        cam_flange.set_target_f64([0.0, circ_edge.midpoint_world_f64()[1], 0.0]);
        cam_flange.distance = 220.0;
        let (uc, vc) = cam_flange
            .project_world_f64_to_uv(circ_edge.midpoint_world_f64(), aspect)
            .expect("flange rim uv");
        let pick_rim = pick_mesh_bvh(
            &fout.mesh,
            &fbvh,
            &cam_flange,
            uc,
            vc,
            w,
            h,
            true,
            SelectionFilter::All,
        )
        .expect("flange curved circular rim pick");
        assert_eq!(
            pick_rim.edge_id,
            Some(circ_edge.id),
            "exact click on visible top circular rim of sample flange must select that edge"
        );
    }
}
