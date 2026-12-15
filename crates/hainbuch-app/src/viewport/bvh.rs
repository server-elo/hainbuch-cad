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
    pub revision: u64,
    pub triangle_count: usize,
}

impl MeshBvh {
    pub fn build(mesh: &RenderMesh, revision: u64) -> Self {
        let tri_count = mesh.indices.len() / 3;
        if tri_count == 0 {
            return Self {
                nodes: Vec::new(),
                tri_order: Vec::new(),
                revision,
                triangle_count: 0,
            };
        }

        let mut centroids = Vec::with_capacity(tri_count);
        let mut tri_aabbs = Vec::with_capacity(tri_count);
        for t in 0..tri_count {
            let i0 = mesh.indices[3 * t] as usize;
            let i1 = mesh.indices[3 * t + 1] as usize;
            let i2 = mesh.indices[3 * t + 2] as usize;
            let p0 = Vec3::from_array(mesh.positions[i0]);
            let p1 = Vec3::from_array(mesh.positions[i1]);
            let p2 = Vec3::from_array(mesh.positions[i2]);
            let mut b = Aabb::empty();
            b.grow_point(p0);
            b.grow_point(p1);
            b.grow_point(p2);
            tri_aabbs.push(b);
            centroids.push((p0 + p1 + p2) * (1.0 / 3.0));
        }

        let mut tri_order: Vec<u32> = (0..tri_count as u32).collect();
        let mut nodes = Vec::with_capacity(tri_count * 2);
        nodes.push(BvhNode {
            bounds: Aabb::empty(),
            first: 0,
            count: tri_count as u32,
        });

        Self::subdivide(0, &mut nodes, &mut tri_order, &tri_aabbs, &centroids);

        Self {
            nodes,
            tri_order,
            revision,
            triangle_count: tri_count,
        }
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    fn subdivide(
        node_idx: usize,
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
        if count <= LEAF_MAX {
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

        Self::subdivide(left_child, nodes, tri_order, tri_aabbs, centroids);
        Self::subdivide(left_child + 1, nodes, tri_order, tri_aabbs, centroids);
    }

    /// Exact ray-triangle hit returning `(t_hit, face_id)` using front-to-back BVH traversal.
    pub fn raycast(&self, mesh: &RenderMesh, origin: Vec3, dir: Vec3) -> Option<(f32, u32)> {
        if self.nodes.is_empty() {
            return None;
        }

        let mut best_t = f32::INFINITY;
        let mut best_face: Option<u32> = None;

        let mut stack = [0usize; 64];
        let mut sp = 0usize;
        if self.nodes[0].bounds.intersect_ray(origin, dir, best_t).is_none() {
            return None;
        }
        stack[sp] = 0;
        sp += 1;

        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp]];
            if node.count > 0 {
                let start = node.first as usize;
                let end = start + node.count as usize;
                for &ti in &self.tri_order[start..end] {
                    let t3 = (ti as usize) * 3;
                    let i0 = mesh.indices[t3] as usize;
                    let i1 = mesh.indices[t3 + 1] as usize;
                    let i2 = mesh.indices[t3 + 2] as usize;
                    let p0 = Vec3::from_array(mesh.positions[i0]);
                    let p1 = Vec3::from_array(mesh.positions[i1]);
                    let p2 = Vec3::from_array(mesh.positions[i2]);
                    if let Some(t) = ray_triangle(origin, dir, p0, p1, p2) {
                        if t < best_t {
                            best_t = t;
                            best_face = Some(mesh.vert_face_ids[i0]);
                        }
                    }
                }
            } else {
                let c0 = node.first as usize;
                let c1 = c0 + 1;
                let d0 = self.nodes[c0].bounds.intersect_ray(origin, dir, best_t);
                let d1 = self.nodes[c1].bounds.intersect_ray(origin, dir, best_t);
                match (d0, d1) {
                    (Some(t0), Some(t1)) => {
                        // Push farther child first so nearer child is popped first
                        if t0 < t1 {
                            if sp + 2 <= stack.len() {
                                stack[sp] = c1;
                                stack[sp + 1] = c0;
                                sp += 2;
                            }
                        } else if sp + 2 <= stack.len() {
                            stack[sp] = c0;
                            stack[sp + 1] = c1;
                            sp += 2;
                        }
                    }
                    (Some(_), None) => {
                        if sp < stack.len() {
                            stack[sp] = c0;
                            sp += 1;
                        }
                    }
                    (None, Some(_)) => {
                        if sp < stack.len() {
                            stack[sp] = c1;
                            sp += 1;
                        }
                    }
                    (None, None) => {}
                }
            }
        }

        best_face.map(|f| (best_t, f))
    }
}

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
                for tri in mesh.indices.chunks_exact(3) {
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
}
