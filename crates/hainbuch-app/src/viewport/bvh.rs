//! Bounding Volume Hierarchy (BVH) over OpenCASCADE B-Rep tessellation triangles for
//! O(log N) interactive raycasting on large CAD parts and assemblies.

use glam::Vec3;
use hainbuch_kernel::RenderMesh;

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
                uses_local_positions,
                revision,
                triangle_count: 0,
            };
        }

        let mut valid_tri_indices = Vec::with_capacity(tri_count);
        let mut centroids = Vec::with_capacity(tri_count);
        let mut tri_aabbs = Vec::with_capacity(tri_count);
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

        Self {
            nodes,
            tri_order,
            origin_offset_mm,
            uses_local_positions,
            revision,
            triangle_count: valid_count,
        }
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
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
        let root = self.nodes.first()?;
        let verts = if self.uses_local_positions && mesh.has_floating_origin_local() {
            &mesh.local_positions
        } else if !self.uses_local_positions {
            &mesh.positions
        } else {
            return None;
        };

        let mut best_t = f64::INFINITY;
        let mut best_hit_local = [0.0_f64; 3];
        let mut best_face: Option<u32> = None;

        let mut stack: Vec<usize> = Vec::with_capacity(64);
        root.bounds.intersect_ray_f64(origin, dir, best_t)?;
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
                    let p0 = [f64::from(a0[0]), f64::from(a0[1]), f64::from(a0[2])];
                    let p1 = [f64::from(a1[0]), f64::from(a1[1]), f64::from(a1[2])];
                    let p2 = [f64::from(a2[0]), f64::from(a2[1]), f64::from(a2[2])];
                    if let Some((t, bu, bv)) = ray_triangle_f64(origin, dir, p0, p1, p2) {
                        if t < best_t {
                            let bw = 1.0 - bu - bv;
                            best_t = t;
                            best_hit_local = [
                                bw * p0[0] + bu * p1[0] + bv * p2[0],
                                bw * p0[1] + bu * p1[1] + bv * p2[1],
                                bw * p0[2] + bu * p1[2] + bv * p2[2],
                            ];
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
                    .and_then(|n| n.bounds.intersect_ray_f64(origin, dir, best_t));
                let d1 = self
                    .nodes
                    .get(c1)
                    .and_then(|n| n.bounds.intersect_ray_f64(origin, dir, best_t));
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
