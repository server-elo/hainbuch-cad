//! Bounding Volume Hierarchy (BVH) over OpenCASCADE B-Rep tessellation triangles for
//! O(log N) interactive raycasting on large CAD parts and assemblies.

use crate::viewport::camera::OrbitCamera;
use glam::{DMat4, DVec3, Vec3};
use hainbuch_core::assembly::{mat4_from_pose_f64, AssemblyBuildOutput};
use hainbuch_kernel::RenderMesh;
use std::collections::{HashMap, HashSet};
use std::sync::{Arc, Weak};
use std::time::Instant;

#[derive(Debug, Clone, Copy)]
pub struct Aabb {
    pub min: Vec3,
    pub max: Vec3,
}

impl Aabb {
    pub fn empty() -> Self {
        Self {
            min: Vec3::splat(f32::INFINITY),
            max: Vec3::splat(f32::NEG_INFINITY),
        }
    }

    #[inline]
    pub fn grow_point(&mut self, p: Vec3) {
        self.min = self.min.min(p);
        self.max = self.max.max(p);
    }

    #[inline]
    pub fn grow_aabb(&mut self, other: &Aabb) {
        self.min = self.min.min(other.min);
        self.max = self.max.max(other.max);
    }

    /// Exact Kay-Kajiya slab ray-AABB intersection (NaN-free for axis-aligned CAD views).
    #[cfg(test)]
    #[inline]
    pub fn intersect_ray(&self, origin: Vec3, dir: Vec3, t_max: f32) -> Option<f32> {
        let mut t_enter = 0.0_f32;
        let mut t_exit = t_max;
        for axis in 0..3 {
            let d = dir[axis];
            let o = origin[axis];
            let lo = self.min[axis];
            let hi = self.max[axis];
            if d.abs() < 1e-12 {
                if o < lo - 1e-5 || o > hi + 1e-5 {
                    return None;
                }
            } else {
                let inv = 1.0 / d;
                let mut t0 = (lo - o) * inv;
                let mut t1 = (hi - o) * inv;
                if t0 > t1 {
                    std::mem::swap(&mut t0, &mut t1);
                }
                t_enter = t_enter.max(t0);
                t_exit = t_exit.min(t1);
                if t_enter > t_exit {
                    return None;
                }
            }
        }
        Some(t_enter)
    }

    /// Exact Kay-Kajiya slab ray-AABB intersection in `f64` (with slight padding so `f32` AABB
    /// rounding never rejects valid sub-micron triangle hits).
    #[inline]
    pub fn intersect_ray_f64(&self, origin: [f64; 3], dir: [f64; 3], t_max: f64) -> Option<f64> {
        let mut t_enter = 0.0_f64;
        let mut t_exit = t_max;
        const PAD: f64 = 1e-4;
        for axis in 0..3 {
            let d = dir[axis];
            let o = origin[axis];
            let lo = f64::from(self.min[axis]) - PAD;
            let hi = f64::from(self.max[axis]) + PAD;
            if d.abs() < 1e-12 {
                if o < lo || o > hi {
                    return None;
                }
            } else {
                let inv = 1.0 / d;
                let mut t0 = (lo - o) * inv;
                let mut t1 = (hi - o) * inv;
                if t0 > t1 {
                    std::mem::swap(&mut t0, &mut t1);
                }
                t_enter = t_enter.max(t0);
                t_exit = t_exit.min(t1);
                if t_enter > t_exit {
                    return None;
                }
            }
        }
        Some(t_enter)
    }
}

/// Exact `f64` BVH ray-triangle hit preserving mesh-local barycentric coordinates and world anchor.
#[derive(Debug, Clone, Copy)]
pub struct BvhHitF64 {
    /// Ray parameter `t` (mm) along the caller's unit ray from `origin_rel_f64`.
    pub t_mm: f64,
    /// Picked B-Rep face ID from `mesh.vert_face_ids`.
    pub face_id: u32,
    /// Reconstructed `f64` world-space hit point (mm): `origin_offset_mm + hit_local_f64`.
    pub hit_world_mm_f64: [f64; 3],
    /// `true` when intersected against lossless floating-origin `mesh.local_positions`,
    /// `false` when falling back to legacy global-`f32` `mesh.positions`.
    pub uses_floating_origin_local: bool,
}

#[derive(Debug, Clone)]
struct BvhNode {
    bounds: Aabb,
    /// If `count > 0`, leaf spanning `tri_order[first..first + count]`.
    /// If `count == 0`, internal node with children `first` and `first + 1`.
    first: u32,
    count: u32,
}

#[derive(Debug, Clone, Default)]
pub struct MeshBvh {
    nodes: Vec<BvhNode>,
    tri_order: Vec<u32>,
    /// Floating-origin anchor (mm) in world `f64` coordinates when built from lossless `local_positions`.
    origin_offset_mm: [f64; 3],
    /// Exact `f64` mesh-frame bounding box (`min`, `max`) including `origin_offset_mm`.
    root_bounds_f64: Option<([f64; 3], [f64; 3])>,
    /// True when BVH node bounds and ray-triangle tests operate in `mesh.local_positions` space.
    uses_local_positions: bool,
    pub revision: u64,
    pub triangle_count: usize,
}

impl MeshBvh {
    pub fn build(mesh: &RenderMesh, revision: u64) -> Self {
        let uses_local_positions = mesh.has_floating_origin_local();
        let verts = if uses_local_positions {
            &mesh.local_positions
        } else {
            &mesh.positions
        };
        let origin_offset_mm = if uses_local_positions {
            mesh.origin_offset_mm
        } else {
            [0.0; 3]
        };

        let tri_count = mesh.indices.len() / 3;
        if tri_count == 0 || verts.is_empty() {
            return Self {
                nodes: Vec::new(),
                tri_order: Vec::new(),
                origin_offset_mm,
                root_bounds_f64: None,
                uses_local_positions,
                revision,
                triangle_count: 0,
            };
        }

        let mut valid_tri_indices = Vec::with_capacity(tri_count);
        let mut centroids = Vec::with_capacity(tri_count);
        let mut tri_aabbs = Vec::with_capacity(tri_count);
        let mut root_min_f64 = [f64::INFINITY; 3];
        let mut root_max_f64 = [f64::NEG_INFINITY; 3];
        for t in 0..tri_count {
            let (Some(&i0), Some(&i1), Some(&i2)) = (
                mesh.indices.get(3 * t),
                mesh.indices.get(3 * t + 1),
                mesh.indices.get(3 * t + 2),
            ) else {
                continue;
            };
            let (Some(&a0), Some(&a1), Some(&a2)) = (
                verts.get(i0 as usize),
                verts.get(i1 as usize),
                verts.get(i2 as usize),
            ) else {
                continue;
            };
            let p0 = Vec3::from_array(a0);
            let p1 = Vec3::from_array(a1);
            let p2 = Vec3::from_array(a2);
            if !p0.is_finite() || !p1.is_finite() || !p2.is_finite() {
                continue;
            }
            let mut b = Aabb::empty();
            b.grow_point(p0);
            b.grow_point(p1);
            b.grow_point(p2);
            for a in [a0, a1, a2] {
                for axis in 0..3 {
                    let w = origin_offset_mm[axis] + f64::from(a[axis]);
                    root_min_f64[axis] = root_min_f64[axis].min(w);
                    root_max_f64[axis] = root_max_f64[axis].max(w);
                }
            }
            valid_tri_indices.push(t as u32);
            tri_aabbs.push(b);
            centroids.push((p0 + p1 + p2) * (1.0 / 3.0));
        }

        let valid_count = valid_tri_indices.len();
        if valid_count == 0 {
            return Self {
                nodes: Vec::new(),
                tri_order: Vec::new(),
                origin_offset_mm,
                root_bounds_f64: None,
                uses_local_positions,
                revision,
                triangle_count: 0,
            };
        }

        let mut dense_order: Vec<u32> = (0..valid_count as u32).collect();
        let mut nodes = Vec::with_capacity(valid_count * 2);
        nodes.push(BvhNode {
            bounds: Aabb::empty(),
            first: 0,
            count: valid_count as u32,
        });

        Self::subdivide(0, 0, &mut nodes, &mut dense_order, &tri_aabbs, &centroids);

        let tri_order: Vec<u32> = dense_order
            .into_iter()
            .filter_map(|di| valid_tri_indices.get(di as usize).copied())
            .collect();

        let root_bounds_f64 = root_min_f64[0]
            .is_finite()
            .then_some((root_min_f64, root_max_f64));

        Self {
            nodes,
            tri_order,
            origin_offset_mm,
            root_bounds_f64,
            uses_local_positions,
            revision,
            triangle_count: valid_count,
        }
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    /// Floating-origin anchor (mm) subtracted from mesh vertices when `uses_local_positions_flag()` is true.
    pub fn origin_offset_mm(&self) -> [f64; 3] {
        self.origin_offset_mm
    }

    /// Returns `true` when this BLAS traverses lossless floating-origin `mesh.local_positions`.
    pub fn uses_local_positions_flag(&self) -> bool {
        self.uses_local_positions
    }

    /// Exact `f64` bounding box of the indexed triangles in mesh coordinates (including `origin_offset_mm`).
    pub fn root_bounds_world_f64(&self) -> Option<([f64; 3], [f64; 3])> {
        self.root_bounds_f64
    }

    #[cfg(test)]
    pub fn uses_local_positions(&self) -> bool {
        self.uses_local_positions
    }

    fn subdivide(
        node_idx: usize,
        depth: usize,
        nodes: &mut Vec<BvhNode>,
        tri_order: &mut [u32],
        tri_aabbs: &[Aabb],
        centroids: &[Vec3],
    ) {
        let first = nodes[node_idx].first as usize;
        let count = nodes[node_idx].count as usize;

        let mut bounds = Aabb::empty();
        let mut cent_bounds = Aabb::empty();
        for &ti in &tri_order[first..first + count] {
            let idx = ti as usize;
            bounds.grow_aabb(&tri_aabbs[idx]);
            cent_bounds.grow_point(centroids[idx]);
        }
        nodes[node_idx].bounds = bounds;

        const LEAF_MAX: usize = 6;
        const MAX_BVH_DEPTH: usize = 48;
        if count <= LEAF_MAX || depth >= MAX_BVH_DEPTH {
            return;
        }

        let extent = cent_bounds.max - cent_bounds.min;
        let axis = if extent.x >= extent.y && extent.x >= extent.z {
            0
        } else if extent.y >= extent.z {
            1
        } else {
            2
        };

        let axis_span = extent[axis];
        if axis_span < 1e-6 {
            return;
        }
        let split_pos = cent_bounds.min[axis] + axis_span * 0.5;

        // Partition tri_order[first..first + count] around midpoint
        let slice = &mut tri_order[first..first + count];
        let mut left = 0usize;
        let mut right = count;
        while left < right {
            let c = centroids[slice[left] as usize][axis];
            if c < split_pos {
                left += 1;
            } else {
                right -= 1;
                slice.swap(left, right);
            }
        }

        let left_count = if left == 0 || left == count {
            count / 2
        } else {
            left
        };

        let left_child = nodes.len();
        nodes.push(BvhNode {
            bounds: Aabb::empty(),
            first: first as u32,
            count: left_count as u32,
        });
        nodes.push(BvhNode {
            bounds: Aabb::empty(),
            first: (first + left_count) as u32,
            count: (count - left_count) as u32,
        });
        nodes[node_idx].first = left_child as u32;
        nodes[node_idx].count = 0;

        Self::subdivide(
            left_child,
            depth + 1,
            nodes,
            tri_order,
            tri_aabbs,
            centroids,
        );
        Self::subdivide(
            left_child + 1,
            depth + 1,
            nodes,
            tri_order,
            tri_aabbs,
            centroids,
        );
    }

    /// Exact ray-triangle hit returning `(t_hit, face_id)` using front-to-back BVH traversal.
    #[cfg(test)]
    pub fn raycast(&self, mesh: &RenderMesh, origin: Vec3, dir: Vec3) -> Option<(f32, u32)> {
        self.raycast_f64(
            mesh,
            [
                f64::from(origin.x),
                f64::from(origin.y),
                f64::from(origin.z),
            ],
            dir,
        )
    }

    /// Floating-origin `f64` raycast: subtracts the mesh's `f64` floating-origin anchor before
    /// traversing the local-space BVH, preserving sub-micron face-picking accuracy at `100,000+ mm`.
    #[cfg(test)]
    pub fn raycast_f64(
        &self,
        mesh: &RenderMesh,
        origin_world_f64: [f64; 3],
        dir: Vec3,
    ) -> Option<(f32, u32)> {
        let local_origin = if self.uses_local_positions {
            Vec3::new(
                (origin_world_f64[0] - self.origin_offset_mm[0]) as f32,
                (origin_world_f64[1] - self.origin_offset_mm[1]) as f32,
                (origin_world_f64[2] - self.origin_offset_mm[2]) as f32,
            )
        } else {
            Vec3::new(
                origin_world_f64[0] as f32,
                origin_world_f64[1] as f32,
                origin_world_f64[2] as f32,
            )
        };
        self.raycast_in_bvh_space(mesh, local_origin, dir)
    }

    /// Floating-origin camera-relative raycast: shifts a ray already expressed relative to
    /// `frame_origin_shift_mm` directly into mesh-local BVH space in `f64` with zero cancellation.
    #[cfg(test)]
    pub fn raycast_rel(
        &self,
        mesh: &RenderMesh,
        origin_rel: Vec3,
        dir: Vec3,
        frame_origin_shift_mm: [f64; 3],
    ) -> Option<(f32, u32)> {
        let hit = self.raycast_rel_f64(
            mesh,
            [
                f64::from(origin_rel.x),
                f64::from(origin_rel.y),
                f64::from(origin_rel.z),
            ],
            [f64::from(dir.x), f64::from(dir.y), f64::from(dir.z)],
            frame_origin_shift_mm,
        )?;
        Some((hit.t_mm as f32, hit.face_id))
    }

    /// Full-`f64` floating-origin camera-relative raycast: shifts `origin_rel_f64` into mesh-local
    /// BVH space in `f64`, runs Möller–Trumbore intersection in `f64`, and reconstructs the exact
    /// world hit point via mesh-local barycentric interpolation + `origin_offset_mm` in `f64`.
    pub fn raycast_rel_f64(
        &self,
        mesh: &RenderMesh,
        origin_rel_f64: [f64; 3],
        dir_f64: [f64; 3],
        frame_origin_shift_mm: [f64; 3],
    ) -> Option<BvhHitF64> {
        let origin_bvh = if self.uses_local_positions {
            [
                origin_rel_f64[0] + (frame_origin_shift_mm[0] - self.origin_offset_mm[0]),
                origin_rel_f64[1] + (frame_origin_shift_mm[1] - self.origin_offset_mm[1]),
                origin_rel_f64[2] + (frame_origin_shift_mm[2] - self.origin_offset_mm[2]),
            ]
        } else {
            [
                origin_rel_f64[0] + frame_origin_shift_mm[0],
                origin_rel_f64[1] + frame_origin_shift_mm[1],
                origin_rel_f64[2] + frame_origin_shift_mm[2],
            ]
        };
        self.raycast_in_bvh_space_f64(mesh, origin_bvh, dir_f64)
    }

    fn raycast_in_bvh_space_f64(
        &self,
        mesh: &RenderMesh,
        origin: [f64; 3],
        dir: [f64; 3],
    ) -> Option<BvhHitF64> {
        self.raycast_in_bvh_space_f64_bounded(mesh, origin, dir, f64::INFINITY)
    }

    /// Bounded, deterministic `f64` raycast directly in BLAS coordinate space (reused by `AssemblyBvh`
    /// TLAS traversal so BLASes prune against the current TLAS `t_max` with zero duplicate triangle BVH).
    pub fn raycast_in_bvh_space_f64_bounded(
        &self,
        mesh: &RenderMesh,
        origin: [f64; 3],
        dir: [f64; 3],
        t_max: f64,
    ) -> Option<BvhHitF64> {
        let root = self.nodes.first()?;
        let verts = if self.uses_local_positions && mesh.has_floating_origin_local() {
            &mesh.local_positions
        } else if !self.uses_local_positions {
            &mesh.positions
        } else {
            return None;
        };

        let mut best_t = t_max;
        let mut best_tie = (u32::MAX, u32::MAX);
        let mut best_hit_local = [0.0_f64; 3];
        let mut best_face: Option<u32> = None;

        let mut stack: Vec<usize> = Vec::with_capacity(64);
        root.bounds.intersect_ray_f64(origin, dir, best_t)?;
        stack.push(0);

        const TIE_EPS: f64 = 1e-12;
        while let Some(node_id) = stack.pop() {
            let Some(node) = self.nodes.get(node_id) else {
                continue;
            };
            if node.count > 0 {
                let start = node.first as usize;
                let Some(end) = start.checked_add(node.count as usize) else {
                    continue;
                };
                let Some(leaf_tris) = self.tri_order.get(start..end) else {
                    continue;
                };
                for &ti in leaf_tris {
                    let Some(t3) = (ti as usize).checked_mul(3) else {
                        continue;
                    };
                    let (Some(&i0), Some(&i1), Some(&i2)) = (
                        mesh.indices.get(t3),
                        mesh.indices.get(t3 + 1),
                        mesh.indices.get(t3 + 2),
                    ) else {
                        continue;
                    };
                    let (Some(&a0), Some(&a1), Some(&a2)) = (
                        verts.get(i0 as usize),
                        verts.get(i1 as usize),
                        verts.get(i2 as usize),
                    ) else {
                        continue;
                    };
                    let p0 = [f64::from(a0[0]), f64::from(a0[1]), f64::from(a0[2])];
                    let p1 = [f64::from(a1[0]), f64::from(a1[1]), f64::from(a1[2])];
                    let p2 = [f64::from(a2[0]), f64::from(a2[1]), f64::from(a2[2])];
                    if let Some((t, bu, bv)) = ray_triangle_f64(origin, dir, p0, p1, p2) {
                        let fid = mesh.vert_face_ids.get(i0 as usize).copied().unwrap_or(0);
                        let tie = (fid, ti);
                        let strictly_closer = t < best_t - TIE_EPS;
                        let tie_better = (t - best_t).abs() <= TIE_EPS && tie < best_tie;
                        if strictly_closer || tie_better {
                            let bw = 1.0 - bu - bv;
                            best_t = t;
                            best_tie = tie;
                            best_hit_local = [
                                bw * p0[0] + bu * p1[0] + bv * p2[0],
                                bw * p0[1] + bu * p1[1] + bv * p2[1],
                                bw * p0[2] + bu * p1[2] + bv * p2[2],
                            ];
                            best_face = Some(fid);
                        }
                    }
                }
            } else {
                let c0 = node.first as usize;
                let c1 = c0.saturating_add(1);
                let bound_t = best_t + TIE_EPS;
                let d0 = self
                    .nodes
                    .get(c0)
                    .and_then(|n| n.bounds.intersect_ray_f64(origin, dir, bound_t));
                let d1 = self
                    .nodes
                    .get(c1)
                    .and_then(|n| n.bounds.intersect_ray_f64(origin, dir, bound_t));
                match (d0, d1) {
                    (Some(t0), Some(t1)) => {
                        if t0 < t1 {
                            stack.push(c1);
                            stack.push(c0);
                        } else {
                            stack.push(c0);
                            stack.push(c1);
                        }
                    }
                    (Some(_), None) => stack.push(c0),
                    (None, Some(_)) => stack.push(c1),
                    (None, None) => {}
                }
            }
        }

        let anchor = if self.uses_local_positions {
            self.origin_offset_mm
        } else {
            [0.0; 3]
        };
        best_face.map(|face_id| BvhHitF64 {
            t_mm: best_t,
            face_id,
            hit_world_mm_f64: [
                anchor[0] + best_hit_local[0],
                anchor[1] + best_hit_local[1],
                anchor[2] + best_hit_local[2],
            ],
            uses_floating_origin_local: self.uses_local_positions,
        })
    }

    #[cfg(test)]
    fn raycast_in_bvh_space(
        &self,
        mesh: &RenderMesh,
        origin: Vec3,
        dir: Vec3,
    ) -> Option<(f32, u32)> {
        let root = self.nodes.first()?;
        let verts = if self.uses_local_positions && mesh.has_floating_origin_local() {
            &mesh.local_positions
        } else if !self.uses_local_positions {
            &mesh.positions
        } else {
            return None;
        };

        let mut best_t = f32::INFINITY;
        let mut best_face: Option<u32> = None;

        let mut stack: Vec<usize> = Vec::with_capacity(64);
        root.bounds.intersect_ray(origin, dir, best_t)?;
        stack.push(0);

        while let Some(node_id) = stack.pop() {
            let Some(node) = self.nodes.get(node_id) else {
                continue;
            };
            if node.count > 0 {
                let start = node.first as usize;
                let Some(end) = start.checked_add(node.count as usize) else {
                    continue;
                };
                let Some(leaf_tris) = self.tri_order.get(start..end) else {
                    continue;
                };
                for &ti in leaf_tris {
                    let Some(t3) = (ti as usize).checked_mul(3) else {
                        continue;
                    };
                    let (Some(&i0), Some(&i1), Some(&i2)) = (
                        mesh.indices.get(t3),
                        mesh.indices.get(t3 + 1),
                        mesh.indices.get(t3 + 2),
                    ) else {
                        continue;
                    };
                    let (Some(&a0), Some(&a1), Some(&a2)) = (
                        verts.get(i0 as usize),
                        verts.get(i1 as usize),
                        verts.get(i2 as usize),
                    ) else {
                        continue;
                    };
                    let p0 = Vec3::from_array(a0);
                    let p1 = Vec3::from_array(a1);
                    let p2 = Vec3::from_array(a2);
                    if let Some(t) = ray_triangle(origin, dir, p0, p1, p2) {
                        if t < best_t {
                            best_t = t;
                            best_face =
                                Some(mesh.vert_face_ids.get(i0 as usize).copied().unwrap_or(0));
                        }
                    }
                }
            } else {
                let c0 = node.first as usize;
                let c1 = c0.saturating_add(1);
                let d0 = self
                    .nodes
                    .get(c0)
                    .and_then(|n| n.bounds.intersect_ray(origin, dir, best_t));
                let d1 = self
                    .nodes
                    .get(c1)
                    .and_then(|n| n.bounds.intersect_ray(origin, dir, best_t));
                match (d0, d1) {
                    (Some(t0), Some(t1)) => {
                        // Push farther child first so nearer child is popped first
                        if t0 < t1 {
                            stack.push(c1);
                            stack.push(c0);
                        } else {
                            stack.push(c0);
                            stack.push(c1);
                        }
                    }
                    (Some(_), None) => stack.push(c0),
                    (None, Some(_)) => stack.push(c1),
                    (None, None) => {}
                }
            }
        }

        best_face.map(|f| (best_t, f))
    }
}

/// Exact `f64` Möller–Trumbore ray-triangle intersection returning `(t, bary_u, bary_v)`.
#[inline]
pub fn ray_triangle_f64(
    o: [f64; 3],
    d: [f64; 3],
    v0: [f64; 3],
    v1: [f64; 3],
    v2: [f64; 3],
) -> Option<(f64, f64, f64)> {
    let e1 = [v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]];
    let e2 = [v2[0] - v0[0], v2[1] - v0[1], v2[2] - v0[2]];
    let h = [
        d[1] * e2[2] - d[2] * e2[1],
        d[2] * e2[0] - d[0] * e2[2],
        d[0] * e2[1] - d[1] * e2[0],
    ];
    let a = e1[0] * h[0] + e1[1] * h[1] + e1[2] * h[2];
    if a.abs() < 1e-12 {
        return None;
    }
    let f = 1.0 / a;
    let s = [o[0] - v0[0], o[1] - v0[1], o[2] - v0[2]];
    let u = f * (s[0] * h[0] + s[1] * h[1] + s[2] * h[2]);
    if !(-1e-9..=1.0 + 1e-9).contains(&u) {
        return None;
    }
    let q = [
        s[1] * e1[2] - s[2] * e1[1],
        s[2] * e1[0] - s[0] * e1[2],
        s[0] * e1[1] - s[1] * e1[0],
    ];
    let v = f * (d[0] * q[0] + d[1] * q[1] + d[2] * q[2]);
    if v < -1e-9 || u + v > 1.0 + 1e-9 {
        return None;
    }
    let t = f * (e2[0] * q[0] + e2[1] * q[1] + e2[2] * q[2]);
    (t > 1e-4 && t.is_finite()).then_some((t, u.clamp(0.0, 1.0), v.clamp(0.0, 1.0)))
}

// ================================================================================================
// Two-Level Assembly BVH (Shared per-unique-geometry `MeshBvh` BLAS + Exact `f64` World TLAS)
// ================================================================================================

/// Exact `f64` axis-aligned bounding box for the Assembly TLAS (immune to `f32` quantization at
/// `250 m / 750 m` world coordinates and across far-separated nested subassembly leaves).
#[derive(Debug, Clone, Copy)]
pub struct AabbF64 {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl AabbF64 {
    #[inline]
    pub fn empty() -> Self {
        Self {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        }
    }

    #[inline]
    pub fn grow_point(&mut self, p: [f64; 3]) {
        for axis in 0..3 {
            self.min[axis] = self.min[axis].min(p[axis]);
            self.max[axis] = self.max[axis].max(p[axis]);
        }
    }

    #[inline]
    pub fn grow_aabb(&mut self, other: &AabbF64) {
        for axis in 0..3 {
            self.min[axis] = self.min[axis].min(other.min[axis]);
            self.max[axis] = self.max[axis].max(other.max[axis]);
        }
    }

    #[inline]
    pub fn centroid(&self) -> [f64; 3] {
        [
            0.5 * (self.min[0] + self.max[0]),
            0.5 * (self.min[1] + self.max[1]),
            0.5 * (self.min[2] + self.max[2]),
        ]
    }

    #[inline]
    pub fn surface_area(&self) -> f64 {
        if !self.min[0].is_finite() || !self.max[0].is_finite() {
            return 0.0;
        }
        let dx = (self.max[0] - self.min[0]).max(0.0);
        let dy = (self.max[1] - self.min[1]).max(0.0);
        let dz = (self.max[2] - self.min[2]).max(0.0);
        2.0 * (dx * dy + dy * dz + dz * dx)
    }

    /// Cancellation-free Kay-Kajiya slab intersection in floating-origin-shifted `f64` space.
    #[inline]
    pub fn intersect_ray_rel_f64(
        &self,
        origin_shift_mm: [f64; 3],
        origin_rel: [f64; 3],
        dir: [f64; 3],
        t_max: f64,
    ) -> Option<f64> {
        if self.min[0] > self.max[0] || !self.min[0].is_finite() || !self.max[0].is_finite() {
            return None;
        }
        let mut t_enter = 0.0_f64;
        let mut t_exit = t_max;
        const PAD: f64 = 1e-6;
        for axis in 0..3 {
            let d = dir[axis];
            let o = origin_rel[axis];
            let lo = (self.min[axis] - origin_shift_mm[axis]) - PAD;
            let hi = (self.max[axis] - origin_shift_mm[axis]) + PAD;
            if d.abs() < 1e-15 {
                if o < lo || o > hi {
                    return None;
                }
            } else {
                let inv = 1.0 / d;
                let mut t0 = (lo - o) * inv;
                let mut t1 = (hi - o) * inv;
                if t0 > t1 {
                    std::mem::swap(&mut t0, &mut t1);
                }
                t_enter = t_enter.max(t0);
                t_exit = t_exit.min(t1);
                if t_enter > t_exit {
                    return None;
                }
            }
        }
        Some(t_enter)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum AssemblyBvhBuildKind {
    #[default]
    CacheHit,
    TlasRefit,
    TlasRebuild,
    FullRebuild,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct AssemblyBvhStats {
    pub blas_count: usize,
    pub tlas_leaf_count: usize,
    pub tlas_node_count: usize,
    pub blas_reused: usize,
    pub blas_built: usize,
    pub last_build_kind: AssemblyBvhBuildKind,
    pub last_sync_ms: f64,
}

/// Exact `f64` ray hit against an assembly's two-level BLAS/TLAS hierarchy.
/// Separates the true ray-triangle intersection point (`hit_point_mm_f64`) from the B-Rep face
/// centroid anchor (`face_anchor_mm_f64`).
#[derive(Debug, Clone)]
pub struct AssemblyBvhHitF64 {
    pub comp_id: u32,
    pub comp_name: String,
    pub face_id: u32,
    pub leaf_id: u64,
    pub leaf_path: Vec<u32>,
    pub hit_t_mm: f64,
    pub hit_point_mm_f64: [f64; 3],
    pub face_anchor_mm_f64: [f64; 3],
    pub is_cylindrical: bool,
    pub radius_mm: f64,
    pub is_mirrored: bool,
    pub is_ldr: bool,
    pub uses_floating_origin_local: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
struct BlasKey {
    geometry_key: u64,
    vert_count: usize,
    index_count: usize,
    faces_len: usize,
    face_id_sig: u64,
    origin_bits: [u64; 3],
    has_local: bool,
    geom_sample_sig: u64,
}

/// Crate-private monotone version stamp paired with an immutable `Arc<AssemblyBuildOutput>`
/// pointer identity for O(1) warm cache-hit checks without atomic refcount traffic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct AssemblyBvhVersionStamp {
    pub(crate) workspace_id: u64,
    pub(crate) scene_epoch: u64,
    pub(crate) doc_revision: u64,
    pub(crate) solved_generation: u64,
    pub(crate) hidden_version: u64,
    pub(crate) hidden_len: usize,
}

/// Crate-private immutable scene token binding [`AssemblyBvh`]'s O(1) warm cache-hit fast path
/// exclusively to an immutable `Arc<AssemblyBuildOutput>` snapshot and private monotone counters
/// minted by [`crate::workspaces::assembly::AssemblyWorkspaceState`].
///
/// Holding a non-owning `Weak<AssemblyBuildOutput>`:
/// 1. Prevents `Arc::get_mut` in-place mutation of the published output snapshot at runtime.
/// 2. Keeps the `ArcInner` control-block address reserved (making `Weak::as_ptr == Arc::as_ptr`
///    strictly ABA-immune while held) while letting the heavy `AssemblyBuildOutput` payload drop
///    immediately as soon as the workspace publishes a replacement snapshot.
///
/// Any external caller without a workspace-minted token must invoke [`AssemblyBvh::sync`], which
/// unconditionally performs full O(N) validation across every component, mesh, and hidden ID.
#[derive(Debug, Clone)]
pub(crate) struct AssemblyBvhSceneToken {
    output_weak: Weak<AssemblyBuildOutput>,
    stamp: AssemblyBvhVersionStamp,
}

impl AssemblyBvhSceneToken {
    pub(crate) fn mint(output: &Arc<AssemblyBuildOutput>, stamp: AssemblyBvhVersionStamp) -> Self {
        Self {
            output_weak: Arc::downgrade(output),
            stamp,
        }
    }

    #[inline]
    pub(crate) fn matches_live(
        &self,
        output: &Arc<AssemblyBuildOutput>,
        stamp: &AssemblyBvhVersionStamp,
    ) -> bool {
        self.stamp == *stamp
            && self.output_weak.strong_count() > 0
            && std::ptr::eq(Weak::as_ptr(&self.output_weak), Arc::as_ptr(output))
    }

    #[inline]
    pub(crate) fn same_live_output(&self, output: &Arc<AssemblyBuildOutput>) -> bool {
        self.output_weak.strong_count() > 0
            && std::ptr::eq(Weak::as_ptr(&self.output_weak), Arc::as_ptr(output))
    }
}

#[derive(Debug, Clone)]
struct AssemblyTlasLeaf {
    comp_id: u32,
    comp_name: String,
    leaf_id: u64,
    leaf_path: Vec<u32>,
    blas_key: BlasKey,
    blas_index: usize,
    local_mesh: Arc<RenderMesh>,
    world_transform_f64: DMat4,
    inv_world_transform_f64: DMat4,
    world_aabb_f64: AabbF64,
    face_id_offset: u32,
    mirrored: bool,
    is_ldr: bool,
    hidden: bool,
}

#[derive(Debug, Clone)]
struct TlasNode {
    bounds: AabbF64,
    first: u32,
    count: u32,
    parent: u32,
}

/// Two-level Assembly Acceleration Structure:
/// - **BLAS cache**: reuses existing [`MeshBvh`] per unique local geometry (1 BLAS shared across
///   translated, rotated, nested, and mirrored instances of identical parts).
/// - **TLAS**: exact `f64` AABB BVH over visible leaf instances with front-to-back traversal,
///   cancellation-free `f64` world-to-local ray transforms, deterministic tie-breaking,
///   crate-private immutable-token O(1) cache-hit sync (`sync_with_token`), O(K log N) incremental
///   dirty-component sync (`sync_dirty_components_with_token`), and full O(N) public sync (`sync`).
#[derive(Debug, Clone, Default)]
pub struct AssemblyBvh {
    blas_cache: HashMap<BlasKey, Arc<MeshBvh>>,
    active_blases: Vec<Arc<MeshBvh>>,
    tlas_leaves: Vec<AssemblyTlasLeaf>,
    tlas_nodes: Vec<TlasNode>,
    leaf_order: Vec<u32>,
    leaf_to_tlas_node: Vec<u32>,
    comp_to_leaves: HashMap<u32, Vec<usize>>,
    comp_to_out_idx: HashMap<u32, usize>,
    visible_leaf_count: usize,
    synced_component_count: usize,
    scene_signature: u64,
    scene_signature_valid: bool,
    synced_token: Option<AssemblyBvhSceneToken>,
    has_built_once: bool,
    built_root_sa: f64,
    stats: AssemblyBvhStats,
}

#[inline]
fn fnv_mix_u64(h: &mut u64, v: u64) {
    for b in v.to_le_bytes() {
        *h ^= u64::from(b);
        *h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
}

#[inline]
fn fnv_mix_f64(h: &mut u64, v: f64) {
    // Normalize -0.0 -> +0.0 for deterministic hashing
    let norm = if v == 0.0 { 0.0_f64 } else { v };
    fnv_mix_u64(h, norm.to_bits());
}

#[inline]
fn fast_mix_u64(h: &mut u64, v: u64) {
    *h = (*h ^ v).wrapping_mul(0x9e37_79b9_7f4a_7c15).rotate_left(27);
}

#[inline]
fn norm_f32_bits(v: f32) -> u32 {
    if v == 0.0 {
        0.0_f32.to_bits()
    } else {
        v.to_bits()
    }
}

fn compute_mesh_blas_key(geometry_key: u64, mesh: &RenderMesh) -> BlasKey {
    let has_local = mesh.has_floating_origin_local();
    let origin = if has_local {
        mesh.origin_offset_mm
    } else {
        [0.0; 3]
    };
    let origin_bits = [
        (if origin[0] == 0.0 { 0.0 } else { origin[0] }).to_bits(),
        (if origin[1] == 0.0 { 0.0 } else { origin[1] }).to_bits(),
        (if origin[2] == 0.0 { 0.0 } else { origin[2] }).to_bits(),
    ];

    // Full exact face-ID / TNP fingerprint across every face descriptor and every vertex face ID
    // (zero partial-sampling blind spots; cached once per unique Arc<RenderMesh> per full sync).
    let mut face_id_sig = 0xcbf2_9ce4_8422_2325_u64;
    fast_mix_u64(&mut face_id_sig, mesh.faces.len() as u64);
    for f in &mesh.faces {
        fast_mix_u64(&mut face_id_sig, u64::from(f.id));
        fast_mix_u64(&mut face_id_sig, u64::from(f.is_cylindrical));
        fnv_mix_f64(&mut face_id_sig, f.radius_mm);
        let c = f.centroid_world_f64();
        fnv_mix_f64(&mut face_id_sig, c[0]);
        fnv_mix_f64(&mut face_id_sig, c[1]);
        fnv_mix_f64(&mut face_id_sig, c[2]);
    }
    fast_mix_u64(&mut face_id_sig, mesh.vert_face_ids.len() as u64);
    for &fid in &mesh.vert_face_ids {
        fast_mix_u64(&mut face_id_sig, u64::from(fid));
    }

    // Full exact geometry content fingerprint over every vertex and triangle index (zero sampling).
    let verts = if has_local {
        &mesh.local_positions
    } else {
        &mesh.positions
    };
    let mut geom_sample_sig = 0xcbf2_9ce4_8422_2325_u64;
    fast_mix_u64(&mut geom_sample_sig, verts.len() as u64);
    fast_mix_u64(&mut geom_sample_sig, mesh.indices.len() as u64);
    for &p in verts {
        let lo = u64::from(norm_f32_bits(p[0])) | (u64::from(norm_f32_bits(p[1])) << 32);
        fast_mix_u64(&mut geom_sample_sig, lo);
        fast_mix_u64(&mut geom_sample_sig, u64::from(norm_f32_bits(p[2])));
    }
    for pair in mesh.indices.chunks(2) {
        let packed = if pair.len() == 2 {
            u64::from(pair[0]) | (u64::from(pair[1]) << 32)
        } else {
            u64::from(pair[0])
        };
        fast_mix_u64(&mut geom_sample_sig, packed);
    }

    BlasKey {
        geometry_key,
        vert_count: verts.len(),
        index_count: mesh.indices.len(),
        faces_len: mesh.faces.len(),
        face_id_sig,
        origin_bits,
        has_local,
        geom_sample_sig,
    }
}

fn transform_aabb_dmat4(bmin: [f64; 3], bmax: [f64; 3], m: &DMat4) -> AabbF64 {
    let mut out = AabbF64::empty();
    for ix in 0..2 {
        let x = if ix == 0 { bmin[0] } else { bmax[0] };
        for iy in 0..2 {
            let y = if iy == 0 { bmin[1] } else { bmax[1] };
            for iz in 0..2 {
                let z = if iz == 0 { bmin[2] } else { bmax[2] };
                let p = m.transform_point3(DVec3::new(x, y, z));
                if p.is_finite() {
                    out.grow_point(p.to_array());
                }
            }
        }
    }
    out
}

impl AssemblyBvh {
    pub fn new() -> Self {
        Self::default()
    }

    /// Invalidates the cached TLAS and BLAS entries (e.g., on assembly reload).
    pub fn invalidate(&mut self) {
        self.blas_cache.clear();
        self.active_blases.clear();
        self.tlas_leaves.clear();
        self.tlas_nodes.clear();
        self.leaf_order.clear();
        self.leaf_to_tlas_node.clear();
        self.comp_to_leaves.clear();
        self.comp_to_out_idx.clear();
        self.visible_leaf_count = 0;
        self.synced_component_count = 0;
        self.scene_signature = 0;
        self.scene_signature_valid = false;
        self.synced_token = None;
        self.has_built_once = false;
        self.built_root_sa = 0.0;
        self.stats = AssemblyBvhStats::default();
    }

    /// Invalidates the crate-private scene token and full-scene signature while keeping the
    /// per-geometry BLAS cache warm (e.g., on undo/redo, batch visibility changes, or reparenting
    /// so identical part meshes reuse 100% of their BLASes on the next sync).
    pub(crate) fn invalidate_scene_token(&mut self) {
        self.synced_token = None;
        self.scene_signature_valid = false;
    }

    /// Records the immutable workspace scene token corresponding to the currently synced BVH state
    /// (paired with full-validation [`Self::sync`]).
    pub(crate) fn record_synced_token(
        &mut self,
        out: &Arc<AssemblyBuildOutput>,
        stamp: AssemblyBvhVersionStamp,
    ) {
        if self.has_built_once {
            self.synced_token = Some(AssemblyBvhSceneToken::mint(out, stamp));
        }
    }

    pub fn stats(&self) -> AssemblyBvhStats {
        self.stats
    }

    /// Crate-private O(1) immutable-token fast-path sync: returns `CacheHit` immediately ONLY when
    /// `self.synced_token` proves both the exact live `Arc<AssemblyBuildOutput>` identity
    /// (`Weak::as_ptr == Arc::as_ptr`, strictly ABA-free and immutable) AND all private workspace
    /// version counters (`workspace_id`, `scene_epoch`, `doc_revision`, `solved_generation`,
    /// `hidden_version`, `hidden_len`) match. Any mismatch runs full O(N) [`Self::sync`].
    pub(crate) fn sync_with_token(
        &mut self,
        out: &Arc<AssemblyBuildOutput>,
        hidden_comp_ids: &HashSet<u32>,
        stamp: AssemblyBvhVersionStamp,
    ) -> AssemblyBvhStats {
        let t0 = Instant::now();
        if self.has_built_once {
            if let Some(ref cached) = self.synced_token {
                if cached.matches_live(out, &stamp) {
                    self.stats.blas_reused = self.stats.blas_count;
                    self.stats.blas_built = 0;
                    self.stats.last_build_kind = AssemblyBvhBuildKind::CacheHit;
                    self.stats.last_sync_ms = t0.elapsed().as_secs_f64() * 1000.0;
                    return self.stats;
                }
            }
        }
        let stats = self.sync(out.as_ref(), hidden_comp_ids, stamp.doc_revision);
        self.synced_token = Some(AssemblyBvhSceneToken::mint(out, stamp));
        stats
    }

    /// Crate-private incremental O(K log N) dirty-component sync for small targeted visibility
    /// updates (`dirty_comp_ids.len() <= 32`) on the EXACT SAME immutable `Arc<AssemblyBuildOutput>`
    /// snapshot (`same_live_output(out)`). Automatically falls back to full O(N) [`Self::sync`]
    /// whenever the output snapshot changed or any dirty component is absent from the TLAS.
    pub(crate) fn sync_dirty_components_with_token(
        &mut self,
        out: &Arc<AssemblyBuildOutput>,
        hidden_comp_ids: &HashSet<u32>,
        dirty_comp_ids: &[u32],
        stamp: AssemblyBvhVersionStamp,
    ) -> AssemblyBvhStats {
        let t0 = Instant::now();
        if self.has_built_once {
            if let Some(ref cached) = self.synced_token {
                if cached.matches_live(out, &stamp) {
                    self.stats.blas_reused = self.stats.blas_count;
                    self.stats.blas_built = 0;
                    self.stats.last_build_kind = AssemblyBvhBuildKind::CacheHit;
                    self.stats.last_sync_ms = t0.elapsed().as_secs_f64() * 1000.0;
                    return self.stats;
                }
            }
        }

        let same_output_arc = self
            .synced_token
            .as_ref()
            .is_some_and(|prev| prev.same_live_output(out));
        let eligible = self.has_built_once
            && same_output_arc
            && !self.tlas_nodes.is_empty()
            && !dirty_comp_ids.is_empty()
            && dirty_comp_ids.len() <= 32
            && out.components.len() == self.synced_component_count;
        if !eligible {
            let stats = self.sync(out.as_ref(), hidden_comp_ids, stamp.doc_revision);
            self.synced_token = Some(AssemblyBvhSceneToken::mint(out, stamp));
            return stats;
        }

        // Pre-validate every dirty component in a read-only pass before mutating any TLAS state.
        enum DirtyUpdate {
            Hide {
                leaf_indices: Vec<usize>,
            },
            UpdateVisible {
                updates: Vec<(usize, DMat4, DMat4, AabbF64)>,
            },
        }
        let mut planned: Vec<DirtyUpdate> = Vec::with_capacity(dirty_comp_ids.len());
        let mut can_incremental = true;

        'validate: for &cid in dirty_comp_ids {
            let Some(leaf_indices) = self.comp_to_leaves.get(&cid) else {
                can_incremental = false;
                break 'validate;
            };
            if hidden_comp_ids.contains(&cid) {
                planned.push(DirtyUpdate::Hide {
                    leaf_indices: leaf_indices.clone(),
                });
                continue;
            }
            let Some(&out_idx) = self.comp_to_out_idx.get(&cid) else {
                can_incremental = false;
                break 'validate;
            };
            let Some(comp) = out.components.get(out_idx).filter(|c| c.id == cid) else {
                can_incremental = false;
                break 'validate;
            };

            let mut updates: Vec<(usize, DMat4, DMat4, AabbF64)> =
                Vec::with_capacity(leaf_indices.len());
            if !comp.leaf_instances.is_empty() {
                if comp.leaf_instances.len() != leaf_indices.len() {
                    can_incremental = false;
                    break 'validate;
                }
                for (&leaf_idx, leaf_in) in leaf_indices.iter().zip(comp.leaf_instances.iter()) {
                    let Some(existing) = self.tlas_leaves.get(leaf_idx) else {
                        can_incremental = false;
                        break 'validate;
                    };
                    if existing.leaf_id != leaf_in.leaf_id
                        || existing.face_id_offset != leaf_in.face_id_offset
                        || existing.mirrored != leaf_in.mirrored
                        || existing.is_ldr != leaf_in.is_ldr
                    {
                        can_incremental = false;
                        break 'validate;
                    }
                    let same_arc = Arc::ptr_eq(&existing.local_mesh, &leaf_in.local_mesh)
                        && existing.blas_key.geometry_key == leaf_in.geometry_key;
                    if !same_arc {
                        let bkey = compute_mesh_blas_key(leaf_in.geometry_key, &leaf_in.local_mesh);
                        if bkey != existing.blas_key {
                            can_incremental = false;
                            break 'validate;
                        }
                    }
                    let Some(blas) = self.active_blases.get(existing.blas_index) else {
                        can_incremental = false;
                        break 'validate;
                    };
                    let Some((lmin, lmax)) = blas.root_bounds_world_f64() else {
                        can_incremental = false;
                        break 'validate;
                    };
                    let world_m = DMat4::from_cols_array_2d(&leaf_in.world_transform_f64);
                    let det = world_m.determinant();
                    if !world_m.is_finite() || !det.is_finite() || det.abs() <= 1e-18 {
                        can_incremental = false;
                        break 'validate;
                    }
                    let inv_m = world_m.inverse();
                    let world_aabb = transform_aabb_dmat4(lmin, lmax, &world_m);
                    updates.push((leaf_idx, world_m, inv_m, world_aabb));
                }
            } else if let Some(ref lm) = comp.local_mesh {
                if leaf_indices.len() != 1 {
                    can_incremental = false;
                    break 'validate;
                }
                let leaf_idx = leaf_indices[0];
                let Some(existing) = self.tlas_leaves.get(leaf_idx) else {
                    can_incremental = false;
                    break 'validate;
                };
                let same_arc = Arc::ptr_eq(&existing.local_mesh, lm)
                    && existing.blas_key.geometry_key == comp.geometry_key;
                if !same_arc {
                    let bkey = compute_mesh_blas_key(comp.geometry_key, lm);
                    if bkey != existing.blas_key {
                        can_incremental = false;
                        break 'validate;
                    }
                }
                let Some(blas) = self.active_blases.get(existing.blas_index) else {
                    can_incremental = false;
                    break 'validate;
                };
                let Some((lmin, lmax)) = blas.root_bounds_world_f64() else {
                    can_incremental = false;
                    break 'validate;
                };
                let world_m = DMat4::from_cols_array_2d(&mat4_from_pose_f64(
                    comp.translation_mm,
                    comp.rotation_deg,
                ));
                let det = world_m.determinant();
                if !world_m.is_finite() || !det.is_finite() || det.abs() <= 1e-18 {
                    can_incremental = false;
                    break 'validate;
                }
                let inv_m = world_m.inverse();
                let world_aabb = transform_aabb_dmat4(lmin, lmax, &world_m);
                updates.push((leaf_idx, world_m, inv_m, world_aabb));
            } else {
                can_incremental = false;
                break 'validate;
            }
            planned.push(DirtyUpdate::UpdateVisible { updates });
        }

        if !can_incremental {
            let stats = self.sync(out.as_ref(), hidden_comp_ids, stamp.doc_revision);
            self.synced_token = Some(AssemblyBvhSceneToken::mint(out, stamp));
            return stats;
        }

        // Apply incremental updates & collect affected TLAS leaf nodes
        let mut dirty_tlas_nodes: Vec<u32> = Vec::with_capacity(dirty_comp_ids.len() * 2);
        for upd in planned {
            match upd {
                DirtyUpdate::Hide { leaf_indices } => {
                    for leaf_idx in leaf_indices {
                        if let Some(leaf) = self.tlas_leaves.get_mut(leaf_idx) {
                            if !leaf.hidden {
                                leaf.hidden = true;
                                leaf.world_aabb_f64 = AabbF64::empty();
                                self.visible_leaf_count = self.visible_leaf_count.saturating_sub(1);
                                if let Some(&nid) = self.leaf_to_tlas_node.get(leaf_idx) {
                                    if nid != u32::MAX {
                                        dirty_tlas_nodes.push(nid);
                                    }
                                }
                            }
                        }
                    }
                }
                DirtyUpdate::UpdateVisible { updates } => {
                    for (leaf_idx, world_m, inv_m, world_aabb) in updates {
                        if let Some(leaf) = self.tlas_leaves.get_mut(leaf_idx) {
                            if leaf.hidden {
                                leaf.hidden = false;
                                self.visible_leaf_count = self.visible_leaf_count.saturating_add(1);
                            }
                            leaf.world_transform_f64 = world_m;
                            leaf.inv_world_transform_f64 = inv_m;
                            leaf.world_aabb_f64 = world_aabb;
                            if let Some(&nid) = self.leaf_to_tlas_node.get(leaf_idx) {
                                if nid != u32::MAX {
                                    dirty_tlas_nodes.push(nid);
                                }
                            }
                        }
                    }
                }
            }
        }

        self.refit_tlas_ancestors(&dirty_tlas_nodes);
        let new_sa = self
            .tlas_nodes
            .first()
            .map(|n| n.bounds.surface_area())
            .unwrap_or(0.0);
        let build_kind = if self.built_root_sa > 1e-6 && new_sa > self.built_root_sa * 2.5 {
            self.rebuild_tlas_nodes();
            AssemblyBvhBuildKind::TlasRebuild
        } else {
            AssemblyBvhBuildKind::TlasRefit
        };

        self.scene_signature_valid = false;
        self.synced_token = Some(AssemblyBvhSceneToken::mint(out, stamp));
        self.stats = AssemblyBvhStats {
            blas_count: self.active_blases.len(),
            tlas_leaf_count: self.visible_leaf_count,
            tlas_node_count: self.tlas_nodes.len(),
            blas_reused: self.active_blases.len(),
            blas_built: 0,
            last_build_kind: build_kind,
            last_sync_ms: t0.elapsed().as_secs_f64() * 1000.0,
        };
        self.stats
    }

    /// Full-validation synchronization of the BLAS cache and `f64` TLAS against `out` and
    /// `hidden_comp_ids` (always validates every visible leaf's geometry key, TNP signature, and
    /// `f64` transform — safe even when external callers mutate `AssemblyBuildOutput` in-place
    /// without bumping a version token):
    /// - Identical state -> `CacheHit` (0 BLAS builds, 0 TLAS work).
    /// - Pose / exploded changes with identical leaf topology -> fast O(N) `TlasRefit` reusing 100% BLASes
    ///   (automatically upgrading to `TlasRebuild` if surface area degrades by > 2.5x).
    /// - Visibility / suppression / leaf-set changes -> `TlasRebuild` reusing cached BLASes.
    /// - Geometry / TNP / reload changes -> builds only affected BLASes (`FullRebuild`) and prunes unused BLASes.
    pub fn sync(
        &mut self,
        out: &AssemblyBuildOutput,
        hidden_comp_ids: &HashSet<u32>,
        revision: u64,
    ) -> AssemblyBvhStats {
        let t0 = Instant::now();
        // Any direct external call to `sync` detaches any previously recorded workspace token so
        // an unversioned external sync can never be mistaken for a workspace-owned token match.
        self.synced_token = None;

        // Compute full O(N) scene fingerprint across EVERY hidden ID, EVERY visible component,
        // EVERY leaf transform/path, and EVERY unique mesh's full content digest (cached once per
        // unique `Arc<RenderMesh>` pointer within this sync call — zero partial sampling!).
        let mut ptr_key_cache: HashMap<usize, BlasKey> = HashMap::new();
        let mut sig = 0xcbf2_9ce4_8422_2325_u64;
        fnv_mix_u64(&mut sig, revision);
        fnv_mix_u64(&mut sig, out.components.len() as u64);
        fnv_mix_u64(&mut sig, hidden_comp_ids.len() as u64);

        // Sort hidden IDs deterministically for signature stability (covers ALL hidden IDs, incl. > 64)
        if !hidden_comp_ids.is_empty() {
            let mut hids: Vec<u32> = hidden_comp_ids.iter().copied().collect();
            hids.sort_unstable();
            for hid in hids {
                fnv_mix_u64(&mut sig, u64::from(hid));
            }
        }

        let mut visible_leaf_cap = 0usize;
        for comp in &out.components {
            if hidden_comp_ids.contains(&comp.id) {
                continue;
            }
            fnv_mix_u64(&mut sig, u64::from(comp.id));
            fnv_mix_u64(&mut sig, comp.geometry_key);
            fnv_mix_u64(&mut sig, comp.name.len() as u64);
            for &b in comp.name.as_bytes() {
                fast_mix_u64(&mut sig, u64::from(b));
            }
            if !comp.leaf_instances.is_empty() {
                visible_leaf_cap += comp.leaf_instances.len();
                fnv_mix_u64(&mut sig, comp.leaf_instances.len() as u64);
                for leaf in &comp.leaf_instances {
                    let ptr = Arc::as_ptr(&leaf.local_mesh) as usize;
                    let bkey = *ptr_key_cache.entry(ptr).or_insert_with(|| {
                        compute_mesh_blas_key(leaf.geometry_key, &leaf.local_mesh)
                    });
                    fnv_mix_u64(&mut sig, leaf.leaf_id);
                    fnv_mix_u64(&mut sig, leaf.component_path.len() as u64);
                    for &pid in &leaf.component_path {
                        fast_mix_u64(&mut sig, u64::from(pid));
                    }
                    fnv_mix_u64(&mut sig, bkey.geometry_key);
                    fnv_mix_u64(&mut sig, bkey.face_id_sig);
                    fnv_mix_u64(&mut sig, bkey.geom_sample_sig);
                    fnv_mix_u64(&mut sig, u64::from(leaf.face_id_offset));
                    fnv_mix_u64(&mut sig, u64::from(leaf.mirrored));
                    fnv_mix_u64(&mut sig, u64::from(leaf.is_ldr));
                    for col in &leaf.world_transform_f64 {
                        for &val in col {
                            fnv_mix_f64(&mut sig, val);
                        }
                    }
                    for &ex in &leaf.exploded_offset_mm {
                        fnv_mix_f64(&mut sig, ex);
                    }
                }
            } else if let Some(ref lm) = comp.local_mesh {
                visible_leaf_cap += 1;
                let ptr = Arc::as_ptr(lm) as usize;
                let bkey = *ptr_key_cache
                    .entry(ptr)
                    .or_insert_with(|| compute_mesh_blas_key(comp.geometry_key, lm));
                fnv_mix_u64(&mut sig, bkey.geometry_key);
                fnv_mix_u64(&mut sig, bkey.face_id_sig);
                fnv_mix_u64(&mut sig, bkey.geom_sample_sig);
                fnv_mix_u64(&mut sig, u64::from(comp.mesh.positions.is_empty()));
                for &v in &comp.translation_mm {
                    fnv_mix_f64(&mut sig, v);
                }
                for &v in &comp.rotation_deg {
                    fnv_mix_f64(&mut sig, v);
                }
            } else if !comp.mesh.positions.is_empty() && !comp.mesh.indices.is_empty() {
                visible_leaf_cap += 1;
                let bkey = compute_mesh_blas_key(comp.geometry_key, &comp.mesh);
                fnv_mix_u64(&mut sig, bkey.geometry_key);
                fnv_mix_u64(&mut sig, bkey.face_id_sig);
                fnv_mix_u64(&mut sig, bkey.geom_sample_sig);
            }
        }

        if self.has_built_once && self.scene_signature_valid && sig == self.scene_signature {
            self.stats.blas_reused = self.stats.blas_count;
            self.stats.blas_built = 0;
            self.stats.last_build_kind = AssemblyBvhBuildKind::CacheHit;
            self.stats.last_sync_ms = t0.elapsed().as_secs_f64() * 1000.0;
            return self.stats;
        }

        // Collect active visible leaves & resolve/share BLASes
        let mut new_leaves: Vec<AssemblyTlasLeaf> = Vec::with_capacity(visible_leaf_cap);
        let mut active_blas_map: HashMap<BlasKey, usize> = HashMap::new();
        let mut active_blases: Vec<Arc<MeshBvh>> = Vec::new();
        let mut blas_reused = 0usize;
        let mut blas_built = 0usize;

        let mut resolve_blas = |bkey: BlasKey, mesh: &RenderMesh| -> (usize, Arc<MeshBvh>) {
            if let Some(&idx) = active_blas_map.get(&bkey) {
                return (idx, Arc::clone(&active_blases[idx]));
            }
            let blas = if let Some(cached) = self.blas_cache.get(&bkey) {
                blas_reused += 1;
                Arc::clone(cached)
            } else {
                blas_built += 1;
                let built = Arc::new(MeshBvh::build(mesh, revision));
                self.blas_cache.insert(bkey, Arc::clone(&built));
                built
            };
            let idx = active_blases.len();
            active_blases.push(Arc::clone(&blas));
            active_blas_map.insert(bkey, idx);
            (idx, blas)
        };

        let mut hidden_geom_keys: HashSet<u64> = HashSet::new();
        for comp in &out.components {
            if hidden_comp_ids.contains(&comp.id) {
                hidden_geom_keys.insert(comp.geometry_key);
                for leaf in &comp.leaf_instances {
                    hidden_geom_keys.insert(leaf.geometry_key);
                }
                continue;
            }
            if !comp.leaf_instances.is_empty() {
                for leaf in &comp.leaf_instances {
                    let ptr = Arc::as_ptr(&leaf.local_mesh) as usize;
                    let bkey = *ptr_key_cache.entry(ptr).or_insert_with(|| {
                        compute_mesh_blas_key(leaf.geometry_key, &leaf.local_mesh)
                    });
                    let (blas_index, blas) = resolve_blas(bkey, &leaf.local_mesh);
                    let Some((lmin, lmax)) = blas.root_bounds_world_f64() else {
                        continue;
                    };
                    let world_m = DMat4::from_cols_array_2d(&leaf.world_transform_f64);
                    let det = world_m.determinant();
                    if !world_m.is_finite() || !det.is_finite() || det.abs() <= 1e-18 {
                        continue;
                    }
                    let inv_m = world_m.inverse();
                    let world_aabb_f64 = transform_aabb_dmat4(lmin, lmax, &world_m);
                    new_leaves.push(AssemblyTlasLeaf {
                        comp_id: comp.id,
                        comp_name: comp.name.clone(),
                        leaf_id: leaf.leaf_id,
                        leaf_path: leaf.component_path.clone(),
                        blas_key: bkey,
                        blas_index,
                        local_mesh: Arc::clone(&leaf.local_mesh),
                        world_transform_f64: world_m,
                        inv_world_transform_f64: inv_m,
                        world_aabb_f64,
                        face_id_offset: leaf.face_id_offset,
                        mirrored: leaf.mirrored,
                        is_ldr: leaf.is_ldr,
                        hidden: false,
                    });
                }
            } else if let Some(ref lm) = comp.local_mesh {
                let ptr = Arc::as_ptr(lm) as usize;
                let bkey = *ptr_key_cache
                    .entry(ptr)
                    .or_insert_with(|| compute_mesh_blas_key(comp.geometry_key, lm));
                let (blas_index, blas) = resolve_blas(bkey, lm);
                let Some((lmin, lmax)) = blas.root_bounds_world_f64() else {
                    continue;
                };
                let world_m = DMat4::from_cols_array_2d(&mat4_from_pose_f64(
                    comp.translation_mm,
                    comp.rotation_deg,
                ));
                let det = world_m.determinant();
                if !world_m.is_finite() || !det.is_finite() || det.abs() <= 1e-18 {
                    continue;
                }
                let inv_m = world_m.inverse();
                let world_aabb_f64 = transform_aabb_dmat4(lmin, lmax, &world_m);
                new_leaves.push(AssemblyTlasLeaf {
                    comp_id: comp.id,
                    comp_name: comp.name.clone(),
                    leaf_id: u64::from(comp.id),
                    leaf_path: vec![comp.id],
                    blas_key: bkey,
                    blas_index,
                    local_mesh: Arc::clone(lm),
                    world_transform_f64: world_m,
                    inv_world_transform_f64: inv_m,
                    world_aabb_f64,
                    face_id_offset: 0,
                    mirrored: false,
                    is_ldr: comp.mesh.positions.is_empty(),
                    hidden: false,
                });
            } else if !comp.mesh.positions.is_empty() && !comp.mesh.indices.is_empty() {
                let bkey = compute_mesh_blas_key(comp.geometry_key, &comp.mesh);
                let mesh_arc = Arc::new(comp.mesh.clone());
                let (blas_index, blas) = resolve_blas(bkey, &mesh_arc);
                let Some((lmin, lmax)) = blas.root_bounds_world_f64() else {
                    continue;
                };
                let world_aabb_f64 = AabbF64 {
                    min: lmin,
                    max: lmax,
                };
                new_leaves.push(AssemblyTlasLeaf {
                    comp_id: comp.id,
                    comp_name: comp.name.clone(),
                    leaf_id: u64::from(comp.id),
                    leaf_path: vec![comp.id],
                    blas_key: bkey,
                    blas_index,
                    local_mesh: mesh_arc,
                    world_transform_f64: DMat4::IDENTITY,
                    inv_world_transform_f64: DMat4::IDENTITY,
                    world_aabb_f64,
                    face_id_offset: 0,
                    mirrored: false,
                    is_ldr: false,
                    hidden: false,
                });
            }
        }

        // Prune unused BLAS entries so reloads/edits never leak memory, while retaining cached
        // BLASes for temporarily hidden components still present in `out` so unhiding / undo-hide
        // reuses 100% of BLASes with zero rebuilds.
        self.blas_cache.retain(|k, _| {
            active_blas_map.contains_key(k) || hidden_geom_keys.contains(&k.geometry_key)
        });

        // Decide fast O(N) TLAS refit vs top-down TLAS rebuild
        let can_refit = self.has_built_once
            && blas_built == 0
            && !self.tlas_nodes.is_empty()
            && self.tlas_leaves.len() == new_leaves.len()
            && self
                .tlas_leaves
                .iter()
                .zip(new_leaves.iter())
                .all(|(a, b)| {
                    !a.hidden
                        && a.comp_id == b.comp_id
                        && a.leaf_id == b.leaf_id
                        && a.blas_key == b.blas_key
                });

        self.active_blases = active_blases;
        self.tlas_leaves = new_leaves;
        self.visible_leaf_count = self.tlas_leaves.len();
        self.synced_component_count = out.components.len();
        self.comp_to_out_idx.clear();
        self.comp_to_out_idx.reserve(out.components.len());
        for (idx, comp) in out.components.iter().enumerate() {
            self.comp_to_out_idx.insert(comp.id, idx);
        }
        self.comp_to_leaves.clear();
        for (leaf_idx, leaf) in self.tlas_leaves.iter().enumerate() {
            self.comp_to_leaves
                .entry(leaf.comp_id)
                .or_default()
                .push(leaf_idx);
        }
        self.scene_signature = sig;
        self.scene_signature_valid = true;
        self.synced_token = None;
        self.has_built_once = true;

        let build_kind = if can_refit {
            self.refit_tlas_nodes();
            let new_sa = self
                .tlas_nodes
                .first()
                .map(|n| n.bounds.surface_area())
                .unwrap_or(0.0);
            if self.built_root_sa > 1e-6 && new_sa > self.built_root_sa * 2.5 {
                self.rebuild_tlas_nodes();
                AssemblyBvhBuildKind::TlasRebuild
            } else {
                AssemblyBvhBuildKind::TlasRefit
            }
        } else {
            self.rebuild_tlas_nodes();
            if blas_built > 0 {
                AssemblyBvhBuildKind::FullRebuild
            } else {
                AssemblyBvhBuildKind::TlasRebuild
            }
        };

        self.stats = AssemblyBvhStats {
            blas_count: self.active_blases.len(),
            tlas_leaf_count: self.visible_leaf_count,
            tlas_node_count: self.tlas_nodes.len(),
            blas_reused,
            blas_built,
            last_build_kind: build_kind,
            last_sync_ms: t0.elapsed().as_secs_f64() * 1000.0,
        };
        self.stats
    }

    fn refit_tlas_ancestors(&mut self, dirty_leaf_nodes: &[u32]) {
        let mut frontier: Vec<usize> = Vec::with_capacity(dirty_leaf_nodes.len());
        for &nid_u32 in dirty_leaf_nodes {
            let nid = nid_u32 as usize;
            let Some(node) = self.tlas_nodes.get(nid) else {
                continue;
            };
            if node.count == 0 {
                continue;
            }
            let first = node.first as usize;
            let end = first
                .saturating_add(node.count as usize)
                .min(self.leaf_order.len());
            let mut bounds = AabbF64::empty();
            for &li in &self.leaf_order[first..end] {
                if let Some(leaf) = self.tlas_leaves.get(li as usize) {
                    if !leaf.hidden {
                        bounds.grow_aabb(&leaf.world_aabb_f64);
                    }
                }
            }
            if let Some(n) = self.tlas_nodes.get_mut(nid) {
                n.bounds = bounds;
                if n.parent != u32::MAX {
                    frontier.push(n.parent as usize);
                }
            }
        }
        while !frontier.is_empty() {
            frontier.sort_unstable();
            frontier.dedup();
            let Some(nid) = frontier.pop() else {
                break;
            };
            let Some(node) = self.tlas_nodes.get(nid) else {
                continue;
            };
            let first = node.first as usize;
            let parent = node.parent;
            let mut bounds = AabbF64::empty();
            if let Some(c0) = self.tlas_nodes.get(first) {
                bounds.grow_aabb(&c0.bounds);
            }
            if let Some(c1) = self.tlas_nodes.get(first.saturating_add(1)) {
                bounds.grow_aabb(&c1.bounds);
            }
            if let Some(n) = self.tlas_nodes.get_mut(nid) {
                n.bounds = bounds;
            }
            if parent != u32::MAX {
                frontier.push(parent as usize);
            }
        }
    }

    fn refit_tlas_nodes(&mut self) {
        // Post-order bottom-up refit: children always have strictly larger indices than parents!
        for idx in (0..self.tlas_nodes.len()).rev() {
            let count = self.tlas_nodes[idx].count as usize;
            let first = self.tlas_nodes[idx].first as usize;
            if count > 0 {
                let mut bounds = AabbF64::empty();
                let end = first.saturating_add(count).min(self.leaf_order.len());
                for &li in &self.leaf_order[first..end] {
                    if let Some(leaf) = self.tlas_leaves.get(li as usize) {
                        if !leaf.hidden {
                            bounds.grow_aabb(&leaf.world_aabb_f64);
                        }
                    }
                }
                self.tlas_nodes[idx].bounds = bounds;
            } else {
                let mut bounds = AabbF64::empty();
                if let Some(c0) = self.tlas_nodes.get(first) {
                    bounds.grow_aabb(&c0.bounds);
                }
                if let Some(c1) = self.tlas_nodes.get(first.saturating_add(1)) {
                    bounds.grow_aabb(&c1.bounds);
                }
                self.tlas_nodes[idx].bounds = bounds;
            }
        }
    }

    fn rebuild_tlas_nodes(&mut self) {
        self.tlas_nodes.clear();
        self.leaf_order.clear();
        self.leaf_to_tlas_node.clear();
        let n = self.tlas_leaves.len();
        if n == 0 {
            self.built_root_sa = 0.0;
            return;
        }
        let centroids: Vec<[f64; 3]> = self
            .tlas_leaves
            .iter()
            .map(|l| l.world_aabb_f64.centroid())
            .collect();
        self.leaf_order = (0..n as u32).collect();
        self.tlas_nodes.reserve(n * 2);
        self.tlas_nodes.push(TlasNode {
            bounds: AabbF64::empty(),
            first: 0,
            count: n as u32,
            parent: u32::MAX,
        });
        Self::subdivide_tlas(
            0,
            0,
            &mut self.tlas_nodes,
            &mut self.leaf_order,
            &self.tlas_leaves,
            &centroids,
        );
        self.leaf_to_tlas_node.resize(n, u32::MAX);
        for (node_idx, node) in self.tlas_nodes.iter().enumerate() {
            if node.count > 0 {
                let start = node.first as usize;
                let end = start
                    .saturating_add(node.count as usize)
                    .min(self.leaf_order.len());
                for &li in &self.leaf_order[start..end] {
                    if let Some(slot) = self.leaf_to_tlas_node.get_mut(li as usize) {
                        *slot = node_idx as u32;
                    }
                }
            }
        }
        self.built_root_sa = self
            .tlas_nodes
            .first()
            .map(|root| root.bounds.surface_area())
            .unwrap_or(0.0);
    }

    fn subdivide_tlas(
        node_idx: usize,
        depth: usize,
        nodes: &mut Vec<TlasNode>,
        leaf_order: &mut [u32],
        leaves: &[AssemblyTlasLeaf],
        centroids: &[[f64; 3]],
    ) {
        let first = nodes[node_idx].first as usize;
        let count = nodes[node_idx].count as usize;

        let mut bounds = AabbF64::empty();
        let mut cent_bounds = AabbF64::empty();
        for &li in &leaf_order[first..first + count] {
            let idx = li as usize;
            if !leaves[idx].hidden {
                bounds.grow_aabb(&leaves[idx].world_aabb_f64);
                cent_bounds.grow_point(centroids[idx]);
            }
        }
        nodes[node_idx].bounds = bounds;

        const TLAS_LEAF_MAX: usize = 2;
        const TLAS_MAX_DEPTH: usize = 48;
        if count <= TLAS_LEAF_MAX || depth >= TLAS_MAX_DEPTH {
            return;
        }

        let ex = cent_bounds.max[0] - cent_bounds.min[0];
        let ey = cent_bounds.max[1] - cent_bounds.min[1];
        let ez = cent_bounds.max[2] - cent_bounds.min[2];
        let axis = if ex >= ey && ex >= ez {
            0
        } else if ey >= ez {
            1
        } else {
            2
        };
        let span = cent_bounds.max[axis] - cent_bounds.min[axis];
        if !span.is_finite() || span < 1e-9 {
            return;
        }
        let split_pos = cent_bounds.min[axis] + 0.5 * span;

        let slice = &mut leaf_order[first..first + count];
        let mut left = 0usize;
        let mut right = count;
        while left < right {
            let c = centroids[slice[left] as usize][axis];
            if c < split_pos {
                left += 1;
            } else {
                right -= 1;
                slice.swap(left, right);
            }
        }
        let left_count = if left == 0 || left == count {
            count / 2
        } else {
            left
        };

        let left_child = nodes.len();
        nodes.push(TlasNode {
            bounds: AabbF64::empty(),
            first: first as u32,
            count: left_count as u32,
            parent: node_idx as u32,
        });
        nodes.push(TlasNode {
            bounds: AabbF64::empty(),
            first: (first + left_count) as u32,
            count: (count - left_count) as u32,
            parent: node_idx as u32,
        });
        nodes[node_idx].first = left_child as u32;
        nodes[node_idx].count = 0;

        Self::subdivide_tlas(left_child, depth + 1, nodes, leaf_order, leaves, centroids);
        Self::subdivide_tlas(
            left_child + 1,
            depth + 1,
            nodes,
            leaf_order,
            leaves,
            centroids,
        );
    }

    /// Exact `f64` camera raycast using `OrbitCamera::screen_ray_rel_f64` (perspective & orthographic).
    pub fn raycast_camera_f64(
        &self,
        camera: &OrbitCamera,
        u: f32,
        v: f32,
        aspect: f32,
    ) -> Option<AssemblyBvhHitF64> {
        let (origin_shift_mm, ray_o_rel, ray_d) = camera.screen_ray_rel_f64(u, v, aspect)?;
        self.raycast_rel_f64(origin_shift_mm, ray_o_rel, ray_d)
    }

    /// Exact `f64` floating-origin camera-relative raycast through the TLAS -> shared `MeshBvh` BLAS.
    pub fn raycast_rel_f64(
        &self,
        origin_shift_mm: [f64; 3],
        ray_origin_rel_f64: [f64; 3],
        ray_dir_f64: [f64; 3],
    ) -> Option<AssemblyBvhHitF64> {
        let root = self.tlas_nodes.first()?;
        if !origin_shift_mm.iter().all(|v| v.is_finite())
            || !ray_origin_rel_f64.iter().all(|v| v.is_finite())
            || !ray_dir_f64.iter().all(|v| v.is_finite())
        {
            return None;
        }
        let d_len = (ray_dir_f64[0] * ray_dir_f64[0]
            + ray_dir_f64[1] * ray_dir_f64[1]
            + ray_dir_f64[2] * ray_dir_f64[2])
            .sqrt();
        if !d_len.is_finite() || d_len <= 1e-15 {
            return None;
        }
        let dir = [
            ray_dir_f64[0] / d_len,
            ray_dir_f64[1] / d_len,
            ray_dir_f64[2] / d_len,
        ];
        let dir_dvec = DVec3::from_array(dir);

        let mut best_t = f64::INFINITY;
        let mut best_tie = (u32::MAX, u64::MAX, u32::MAX);
        let mut best_leaf_idx: Option<usize> = None;
        let mut best_local_face_id: u32 = 0;
        let mut best_hit_world_f64 = [0.0_f64; 3];
        let mut best_uses_fo_local = false;

        let mut stack: Vec<(usize, f64)> = Vec::with_capacity(64);
        let root_enter =
            root.bounds
                .intersect_ray_rel_f64(origin_shift_mm, ray_origin_rel_f64, dir, best_t)?;
        stack.push((0, root_enter));

        const TIE_EPS: f64 = 1e-12;
        while let Some((node_id, node_enter)) = stack.pop() {
            if node_enter > best_t + TIE_EPS {
                continue;
            }
            let Some(node) = self.tlas_nodes.get(node_id) else {
                continue;
            };
            if node.count > 0 {
                let start = node.first as usize;
                let Some(end) = start.checked_add(node.count as usize) else {
                    continue;
                };
                let Some(leaf_indices) = self.leaf_order.get(start..end) else {
                    continue;
                };
                for &li in leaf_indices {
                    let leaf_idx = li as usize;
                    let Some(leaf) = self.tlas_leaves.get(leaf_idx) else {
                        continue;
                    };
                    if leaf.hidden {
                        continue;
                    }
                    if leaf
                        .world_aabb_f64
                        .intersect_ray_rel_f64(
                            origin_shift_mm,
                            ray_origin_rel_f64,
                            dir,
                            best_t + TIE_EPS,
                        )
                        .is_none()
                    {
                        continue;
                    }
                    let Some(blas) = self.active_blases.get(leaf.blas_index) else {
                        continue;
                    };

                    // Cancellation-free world -> leaf-local `f64` ray transform:
                    // M = [ L | t ], so M^-1 * (origin_shift + ray_o_rel) = L^-1 * ((origin_shift - t) + ray_o_rel)
                    let t_leaf = leaf.world_transform_f64.w_axis.truncate().to_array();
                    let shift_minus_t = [
                        origin_shift_mm[0] - t_leaf[0],
                        origin_shift_mm[1] - t_leaf[1],
                        origin_shift_mm[2] - t_leaf[2],
                    ];
                    let o_minus_t = DVec3::new(
                        shift_minus_t[0] + ray_origin_rel_f64[0],
                        shift_minus_t[1] + ray_origin_rel_f64[1],
                        shift_minus_t[2] + ray_origin_rel_f64[2],
                    );
                    let o_local = leaf.inv_world_transform_f64.transform_vector3(o_minus_t);
                    let d_local = leaf.inv_world_transform_f64.transform_vector3(dir_dvec);
                    let o_bvh = if blas.uses_local_positions_flag() {
                        let lo = blas.origin_offset_mm();
                        [o_local.x - lo[0], o_local.y - lo[1], o_local.z - lo[2]]
                    } else {
                        o_local.to_array()
                    };

                    let Some(hit) = blas.raycast_in_bvh_space_f64_bounded(
                        &leaf.local_mesh,
                        o_bvh,
                        d_local.to_array(),
                        best_t + 1e-6,
                    ) else {
                        continue;
                    };

                    // Reconstruct exact world hit point and cancellation-free world ray depth `t_world`
                    let p_local = DVec3::from_array(hit.hit_world_mm_f64);
                    let p_rot = leaf.world_transform_f64.transform_vector3(p_local);
                    let p_world = [
                        t_leaf[0] + p_rot.x,
                        t_leaf[1] + p_rot.y,
                        t_leaf[2] + p_rot.z,
                    ];
                    let p_rel = [
                        (t_leaf[0] - origin_shift_mm[0]) + p_rot.x,
                        (t_leaf[1] - origin_shift_mm[1]) + p_rot.y,
                        (t_leaf[2] - origin_shift_mm[2]) + p_rot.z,
                    ];
                    let t_world = (p_rel[0] - ray_origin_rel_f64[0]) * dir[0]
                        + (p_rel[1] - ray_origin_rel_f64[1]) * dir[1]
                        + (p_rel[2] - ray_origin_rel_f64[2]) * dir[2];
                    if !t_world.is_finite() || t_world <= 1e-4 {
                        continue;
                    }

                    let global_fid = leaf.face_id_offset.saturating_add(hit.face_id);
                    let tie = (leaf.comp_id, leaf.leaf_id, global_fid);
                    let strictly_closer = t_world < best_t - TIE_EPS;
                    let tie_better = (t_world - best_t).abs() <= TIE_EPS && tie < best_tie;
                    if strictly_closer || tie_better {
                        best_t = t_world;
                        best_tie = tie;
                        best_leaf_idx = Some(leaf_idx);
                        best_local_face_id = hit.face_id;
                        best_hit_world_f64 = p_world;
                        best_uses_fo_local = hit.uses_floating_origin_local;
                    }
                }
            } else {
                let c0 = node.first as usize;
                let c1 = c0.saturating_add(1);
                let bound_t = best_t + TIE_EPS;
                let d0 = self.tlas_nodes.get(c0).and_then(|n| {
                    n.bounds.intersect_ray_rel_f64(
                        origin_shift_mm,
                        ray_origin_rel_f64,
                        dir,
                        bound_t,
                    )
                });
                let d1 = self.tlas_nodes.get(c1).and_then(|n| {
                    n.bounds.intersect_ray_rel_f64(
                        origin_shift_mm,
                        ray_origin_rel_f64,
                        dir,
                        bound_t,
                    )
                });
                match (d0, d1) {
                    (Some(t0), Some(t1)) => {
                        if t0 < t1 {
                            stack.push((c1, t1));
                            stack.push((c0, t0));
                        } else {
                            stack.push((c0, t0));
                            stack.push((c1, t1));
                        }
                    }
                    (Some(t0), None) => stack.push((c0, t0)),
                    (None, Some(t1)) => stack.push((c1, t1)),
                    (None, None) => {}
                }
            }
        }

        let leaf_idx = best_leaf_idx?;
        let leaf = self.tlas_leaves.get(leaf_idx)?;
        let global_face_id = leaf.face_id_offset.saturating_add(best_local_face_id);
        let fmeta = leaf
            .local_mesh
            .faces
            .iter()
            .find(|fm| fm.id == best_local_face_id);
        let face_anchor_mm_f64 = fmeta
            .map(|fm| {
                let c_local = DVec3::from_array(fm.centroid_world_f64());
                let t_leaf = leaf.world_transform_f64.w_axis.truncate().to_array();
                let c_rot = leaf.world_transform_f64.transform_vector3(c_local);
                [
                    t_leaf[0] + c_rot.x,
                    t_leaf[1] + c_rot.y,
                    t_leaf[2] + c_rot.z,
                ]
            })
            .unwrap_or(best_hit_world_f64);

        Some(AssemblyBvhHitF64 {
            comp_id: leaf.comp_id,
            comp_name: leaf.comp_name.clone(),
            face_id: global_face_id,
            leaf_id: leaf.leaf_id,
            leaf_path: leaf.leaf_path.clone(),
            hit_t_mm: best_t,
            hit_point_mm_f64: best_hit_world_f64,
            face_anchor_mm_f64,
            is_cylindrical: fmeta.map(|fm| fm.is_cylindrical).unwrap_or(false),
            radius_mm: fmeta.map(|fm| fm.radius_mm).unwrap_or(0.0),
            is_mirrored: leaf.mirrored,
            is_ldr: leaf.is_ldr,
            uses_floating_origin_local: best_uses_fo_local,
        })
    }
}

#[cfg(test)]
#[inline]
pub fn ray_triangle(o: Vec3, d: Vec3, v0: Vec3, v1: Vec3, v2: Vec3) -> Option<f32> {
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

#[cfg(test)]
mod tests {
    use super::*;
    use hainbuch_kernel::BrepSolid;

    #[test]
    fn bvh_raycast_matches_brute_force_across_many_rays() {
        let solid = BrepSolid::make_cylinder(40.0, 25.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let bore = BrepSolid::make_cylinder(15.0, 40.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let part = solid.cut(&bore).unwrap();
        let mesh = part.tessellate(0.15, 0.2);
        let bvh = MeshBvh::build(&mesh, 1);
        assert!(bvh.node_count() > 10);

        let mut hit_count = 0usize;
        for ix in -4..=4 {
            for iy in -2..=4 {
                let origin = Vec3::new(ix as f32 * 12.0, iy as f32 * 8.0, 120.0);
                let dir = Vec3::new(0.0, 0.0, -1.0);
                let bvh_res = bvh.raycast(&mesh, origin, dir);

                // Brute force reference
                let mut bf_t = f32::INFINITY;
                let mut bf_face = None;
                for tri in mesh.indices.as_chunks::<3>().0 {
                    let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
                    if let Some(t) = ray_triangle(
                        origin,
                        dir,
                        Vec3::from_array(mesh.positions[i0]),
                        Vec3::from_array(mesh.positions[i1]),
                        Vec3::from_array(mesh.positions[i2]),
                    ) {
                        if t < bf_t {
                            bf_t = t;
                            bf_face = Some(mesh.vert_face_ids[i0]);
                        }
                    }
                }
                match (bvh_res, bf_face) {
                    (Some((tb, fb)), Some(ff)) => {
                        hit_count += 1;
                        assert!((tb - bf_t).abs() < 1e-4, "t mismatch: {tb} vs {bf_t}");
                        assert_eq!(fb, ff, "face_id mismatch");
                    }
                    (None, None) => {}
                    (a, b) => panic!("BVH vs brute-force hit mismatch: {a:?} vs {b:?}"),
                }
            }
        }
        assert!(hit_count > 10, "expected >10 hits, got {hit_count}");
    }

    #[test]
    fn bvh_build_and_raycast_handle_malformed_and_truncated_meshes_without_panic() {
        // 1. Out-of-bounds indices, truncated vert_face_ids, non-multiple-of-3 indices, and NaN vertex
        let malformed = RenderMesh {
            positions: vec![
                [0.0, 0.0, 0.0],
                [10.0, 0.0, 0.0],
                [0.0, 10.0, 0.0],
                [f32::NAN, 0.0, 0.0],
            ],
            indices: vec![0, 1, 99, 0, 1, 3, 0, 1, 2, 42],
            vert_face_ids: vec![], // intentionally truncated shorter than positions
            ..RenderMesh::default()
        };

        let bvh = MeshBvh::build(&malformed, 7);
        assert_eq!(bvh.triangle_count, 1);
        let hit = bvh.raycast(
            &malformed,
            Vec3::new(2.0, 2.0, 20.0),
            Vec3::new(0.0, 0.0, -1.0),
        );
        assert!(hit.is_some());

        // 2. Raycast with a stale BVH against an even more truncated mesh must not panic
        let empty = RenderMesh::default();
        assert!(bvh
            .raycast(&empty, Vec3::new(2.0, 2.0, 20.0), Vec3::new(0.0, 0.0, -1.0))
            .is_none());

        // 3. Mesh where all triangles are invalid yields empty BVH cleanly
        let all_invalid = RenderMesh {
            positions: vec![[0.0, 0.0, 0.0]],
            indices: vec![0, 5, 10],
            ..RenderMesh::default()
        };
        let empty_bvh = MeshBvh::build(&all_invalid, 8);
        assert_eq!(empty_bvh.triangle_count, 0);
        assert!(empty_bvh
            .raycast(&all_invalid, Vec3::ZERO, Vec3::Z)
            .is_none());
    }

    #[test]
    fn v17_5_bvh_1000_ray_picking_benchmark_on_complex_flange() {
        let doc = hainbuch_core::PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.12);
        assert!(!out.has_errors());
        let mesh = &out.mesh;
        let tri_count = mesh.indices.len() / 3;
        let t_build = std::time::Instant::now();
        let bvh = MeshBvh::build(mesh, 1);
        let build_ms = t_build.elapsed().as_secs_f64() * 1000.0;

        let t_rays = std::time::Instant::now();
        let mut hits = 0usize;
        for ix in 0..40 {
            for iy in 0..25 {
                let x = -70.0 + (ix as f32) * 3.5;
                let y = -10.0 + (iy as f32) * 3.0;
                if bvh
                    .raycast(mesh, Vec3::new(x, y, 160.0), Vec3::new(0.0, 0.0, -1.0))
                    .is_some()
                {
                    hits += 1;
                }
            }
        }
        let rays_ms = t_rays.elapsed().as_secs_f64() * 1000.0;
        let us_per_ray = (rays_ms * 1000.0) / 1000.0;
        assert!(hits > 100, "Expected >100 ray hits on flange, got {hits}");
        println!(
            "=== BVH PICKING BENCHMARK (V17.5) ===\n\
             Mesh: {tri_count} tris | BVH build: {build_ms:.2} ms ({} nodes) | 1,000 rays: {rays_ms:.2} ms ({us_per_ray:.2} us/ray, {hits} hits)",
            bvh.node_count()
        );
    }

    #[test]
    fn bvh_floating_origin_picking_distinguishes_1um_step_at_750m() {
        let ox = 500_000.0_f64;
        let oy = 900_000.0_f64;
        let oz = -750_000.0_f64;
        let base = BrepSolid::make_box([10.0, 10.0, 10.0], [ox, oy, oz]).expect("base");
        let step = BrepSolid::make_box([5.0, 10.0, 0.001], [ox, oy, oz + 10.0]).expect("1um step");
        let solid = base.fuse(&step).expect("fuse");
        let mesh = solid.tessellate(0.05, 0.25);
        assert!(mesh.has_floating_origin_local());

        let bvh = MeshBvh::build(&mesh, 1);
        assert!(bvh.uses_local_positions);

        // Shoot vertical -Z rays from Z = oz + 30.0 mm onto step half (X = ox + 2.5) and base half (X = ox + 7.5)
        let (t_step, f_step) = bvh
            .raycast_f64(&mesh, [ox + 2.5, oy + 5.0, oz + 30.0], Vec3::NEG_Z)
            .expect("step hit");
        let (t_base, f_base) = bvh
            .raycast_f64(&mesh, [ox + 7.5, oy + 5.0, oz + 30.0], Vec3::NEG_Z)
            .expect("base hit");

        assert_ne!(
            f_step, f_base,
            "BVH floating-origin picking must distinguish step face #{f_step} from base face #{f_base}"
        );
        // Step is 0.001 mm (1 um) closer to the ray origin than the base top face
        let depth_diff_mm = f64::from(t_base) - f64::from(t_step);
        assert!(
            (depth_diff_mm - 0.001).abs() < 1e-4,
            "BVH raycast_f64 must preserve exact 1 um step height at -750,000 mm (got {depth_diff_mm:.6} mm)"
        );

        // Also verify camera-relative raycast_rel matches raycast_f64 identically
        let frame_shift = [ox + 5.0, oy + 5.0, oz + 5.0];
        let (t_step_rel, f_step_rel) = bvh
            .raycast_rel(&mesh, Vec3::new(-2.5, 0.0, 25.0), Vec3::NEG_Z, frame_shift)
            .expect("step rel hit");
        assert_eq!(f_step_rel, f_step);
        assert!((t_step_rel - t_step).abs() < 1e-5);
    }
}
