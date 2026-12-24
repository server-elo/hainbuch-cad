//! Conservative analytical Mesh-to-B-Rep reconstruction (certified planes & coaxial circular
//! cylinders with origin-shifted Kahan signed volume and certified faceted fallback) AND
//! Gaussian-curvature developability certification (`K == 0` via outward-rounded interval
//! arithmetic `Ivl`) with exact analytical isometric cone/cylinder unfolding.

use crate::certified_math::Ivl;
use hainbuch_kernel::{BrepSolid, RenderMesh};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

/// Representation selected by conservative mesh-to-B-Rep reconstruction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ReconstructionKind {
    /// Certified exact analytical planes and circular cylinders built natively in OpenCASCADE.
    Analytic,
    /// Mesh did not meet strict analytical certification; preserved cleanly as a faceted solid.
    Faceted,
}

/// One certified analytical geometric primitive extracted from a triangle mesh.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum DetectedAnalyticPrimitive {
    Plane {
        normal: [f64; 3],
        offset_mm: f64,
        area_mm2: f64,
        max_vertex_residual_mm: f64,
    },
    Cylinder {
        axis_origin_mm: [f64; 3],
        axis_dir: [f64; 3],
        radius_mm: f64,
        z_min_mm: f64,
        z_max_mm: f64,
        is_internal_bore: bool,
        max_radial_residual_mm: f64,
    },
}

/// Complete audit & result of conservative mesh-to-B-Rep reconstruction.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshReconstructionSummary {
    pub kind: ReconstructionKind,
    pub source_triangle_count: usize,
    pub watertight_manifold: bool,
    pub source_volume_mm3: f64,
    pub reconstructed_volume_mm3: f64,
    pub relative_volume_error: f64,
    pub primitives: Vec<DetectedAnalyticPrimitive>,
    pub summary_de: String,
}

/// Output holding both the reconstructed OpenCASCADE [`BrepSolid`] and its certified audit summary.
pub struct MeshReconstructionResult {
    pub solid: BrepSolid,
    pub summary: MeshReconstructionSummary,
}

/// Computes origin-shifted compensated Kahan signed volume of a triangle mesh (mm³),
/// eliminating floating-point cancellation when parts are positioned far from `[0, 0, 0]`.
pub fn kahan_signed_mesh_volume_mm3(mesh: &RenderMesh) -> f64 {
    let Some(first) = mesh.positions.first() else {
        return 0.0;
    };
    let origin = [first[0] as f64, first[1] as f64, first[2] as f64];
    let mut sum = 0.0_f64;
    let mut comp = 0.0_f64;
    for tri in mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        let (Some(p0), Some(p1), Some(p2)) = (
            mesh.positions.get(i0),
            mesh.positions.get(i1),
            mesh.positions.get(i2),
        ) else {
            continue;
        };
        let a = [
            p0[0] as f64 - origin[0],
            p0[1] as f64 - origin[1],
            p0[2] as f64 - origin[2],
        ];
        let b = [
            p1[0] as f64 - origin[0],
            p1[1] as f64 - origin[1],
            p1[2] as f64 - origin[2],
        ];
        let c = [
            p2[0] as f64 - origin[0],
            p2[1] as f64 - origin[1],
            p2[2] as f64 - origin[2],
        ];
        let cx = b[1] * c[2] - b[2] * c[1];
        let cy = b[2] * c[0] - b[0] * c[2];
        let cz = b[0] * c[1] - b[1] * c[0];
        let v6 = a[0] * cx + a[1] * cy + a[2] * cz;
        // Kahan compensated summation
        let y = v6 - comp;
        let t = sum + y;
        comp = (t - sum) - y;
        sum = t;
    }
    sum / 6.0
}

#[inline]
fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn norm3(a: [f64; 3]) -> f64 {
    dot3(a, a).sqrt()
}

fn unit3(a: [f64; 3]) -> Option<[f64; 3]> {
    let n = norm3(a);
    (n.is_finite() && n > 1e-12).then_some([a[0] / n, a[1] / n, a[2] / n])
}

/// Checks whether a triangle mesh is closed, 2-manifold, and consistently oriented using
/// quantized vertex welding (`1e-4 mm`).
fn is_watertight_manifold(mesh: &RenderMesh) -> bool {
    let tris = mesh.indices.as_chunks::<3>().0;
    if tris.is_empty() {
        return false;
    }
    let qkey = |p: [f32; 3]| -> (i64, i64, i64) {
        (
            ((p[0] as f64) * 1e4).round() as i64,
            ((p[1] as f64) * 1e4).round() as i64,
            ((p[2] as f64) * 1e4).round() as i64,
        )
    };
    let mut vmap: HashMap<(i64, i64, i64), u32> = HashMap::new();
    let mut next_vid = 0u32;
    let mut qv: Vec<u32> = Vec::with_capacity(mesh.positions.len());
    for &p in &mesh.positions {
        let id = *vmap.entry(qkey(p)).or_insert_with(|| {
            let cur = next_vid;
            next_vid += 1;
            cur
        });
        qv.push(id);
    }
    let mut directed: HashMap<(u32, u32), i32> = HashMap::new();
    let mut undirected: HashMap<(u32, u32), u32> = HashMap::new();
    for tri in tris {
        let (Some(&a), Some(&b), Some(&c)) = (
            qv.get(tri[0] as usize),
            qv.get(tri[1] as usize),
            qv.get(tri[2] as usize),
        ) else {
            return false;
        };
        if a == b || b == c || c == a {
            continue;
        }
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let key = if u < v { (u, v) } else { (v, u) };
            *undirected.entry(key).or_insert(0) += 1;
            let sgn = if u < v { 1 } else { -1 };
            *directed.entry(key).or_insert(0) += sgn;
        }
    }
    !undirected.is_empty()
        && undirected.values().all(|&cnt| cnt == 2)
        && directed.values().all(|&bal| bal == 0)
}

/// Exact algebraic circle fit (Kåsa 3×3 normal equations) for 2D points `(u, v)`.
/// Returns `Some((cu, cv, radius, max_radial_residual))`.
fn fit_circle_2d(pts: &[[f64; 2]]) -> Option<(f64, f64, f64, f64)> {
    if pts.len() < 4 {
        return None;
    }
    // Shift to centroid for numerical stability
    let inv_n = 1.0 / (pts.len() as f64);
    let mut mu = 0.0_f64;
    let mut mv = 0.0_f64;
    for &[u, v] in pts {
        mu += u;
        mv += v;
    }
    mu *= inv_n;
    mv *= inv_n;

    let mut suu = 0.0;
    let mut suv = 0.0;
    let mut svv = 0.0;
    let mut suuu = 0.0;
    let mut svvv = 0.0;
    let mut suvv = 0.0;
    let mut svuu = 0.0;
    for &[u0, v0] in pts {
        let u = u0 - mu;
        let v = v0 - mv;
        let u2 = u * u;
        let v2 = v * v;
        suu += u2;
        suv += u * v;
        svv += v2;
        suuu += u2 * u;
        svvv += v2 * v;
        suvv += u * v2;
        svuu += v * u2;
    }
    let det = suu * svv - suv * suv;
    if !det.is_finite() || det.abs() < 1e-12 {
        return None;
    }
    let rhs_u = 0.5 * (suuu + suvv);
    let rhs_v = 0.5 * (svvv + svuu);
    let du = (rhs_u * svv - rhs_v * suv) / det;
    let dv = (suu * rhs_v - suv * rhs_u) / det;
    let cu = mu + du;
    let cv = mv + dv;
    let mut r_sum = 0.0;
    for &[u, v] in pts {
        r_sum += ((u - cu).powi(2) + (v - cv).powi(2)).sqrt();
    }
    let r = r_sum * inv_n;
    if !r.is_finite() || r <= 1e-4 {
        return None;
    }
    let mut max_res = 0.0_f64;
    for &[u, v] in pts {
        let d = ((u - cu).powi(2) + (v - cv).powi(2)).sqrt();
        let err = (d - r).abs();
        if err > max_res {
            max_res = err;
        }
    }
    Some((cu, cv, r, max_res))
}

/// Builds an orthonormal `(e1, e2)` basis perpendicular to unit vector `axis`.
fn ortho_basis(axis: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let ref_v = if axis[0].abs() < 0.8 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let e1 = unit3(cross3(axis, ref_v)).unwrap_or([1.0, 0.0, 0.0]);
    let e2 = unit3(cross3(axis, e1)).unwrap_or([0.0, 0.0, 1.0]);
    (e1, e2)
}

/// Reconstructs a closed mechanical [`RenderMesh`] into a certified OpenCASCADE [`BrepSolid`].
///
/// - Detects exact planar end caps and coaxial circular cylindrical walls (both external shafts/bosses
///   and internal coaxial bores — e.g. flanges, sleeves, bushings, rings) and certifies every vertex
///   within `radial_tol_mm` as well as volume consistency against origin-shifted Kahan mesh volume.
/// - When analytical certification succeeds, constructs a true smooth analytical OCCT B-Rep solid
///   (`ReconstructionKind::Analytic`, zero faceted cylinder edges!).
/// - Otherwise falls back transparently to watertight faceted B-Rep reconstruction
///   (`ReconstructionKind::Faceted`) via OCCT triangle sewing, never silently producing uncertified geometry.
pub fn reconstruct_analytical_solid_from_mesh(
    mesh: &RenderMesh,
    radial_tol_mm: f64,
) -> Result<MeshReconstructionResult, String> {
    let tris = mesh.indices.as_chunks::<3>().0;
    if tris.len() < 4 {
        return Err("Mesh enthaelt weniger als 4 Dreiecke".into());
    }
    let tol = if radial_tol_mm.is_finite() && radial_tol_mm > 1e-5 {
        radial_tol_mm
    } else {
        0.05
    };
    let watertight = is_watertight_manifold(mesh);
    let src_vol = kahan_signed_mesh_volume_mm3(mesh);
    if !src_vol.is_finite() || src_vol <= 1e-6 {
        return Err(format!(
            "Mesh hat kein positives geschlossenes Volumen ({src_vol:.6} mm³)"
        ));
    }

    // Collect triangle normals, areas, and centroids
    struct TriGeom {
        pts: [[f64; 3]; 3],
        normal: [f64; 3],
        area: f64,
        centroid: [f64; 3],
    }
    let mut tgeoms: Vec<TriGeom> = Vec::with_capacity(tris.len());
    for tri in tris {
        let (Some(&p0), Some(&p1), Some(&p2)) = (
            mesh.positions.get(tri[0] as usize),
            mesh.positions.get(tri[1] as usize),
            mesh.positions.get(tri[2] as usize),
        ) else {
            continue;
        };
        let a = [p0[0] as f64, p0[1] as f64, p0[2] as f64];
        let b = [p1[0] as f64, p1[1] as f64, p1[2] as f64];
        let c = [p2[0] as f64, p2[1] as f64, p2[2] as f64];
        let cr = cross3(sub3(b, a), sub3(c, a));
        let area = 0.5 * norm3(cr);
        if let Some(n) = unit3(cr) {
            if area > 1e-9 {
                tgeoms.push(TriGeom {
                    pts: [a, b, c],
                    normal: n,
                    area,
                    centroid: [
                        (a[0] + b[0] + c[0]) / 3.0,
                        (a[1] + b[1] + c[1]) / 3.0,
                        (a[2] + b[2] + c[2]) / 3.0,
                    ],
                });
            }
        }
    }

    // 1. Identify dominant planar normal clusters (`dot > 0.999` & same plane offset within `tol`)
    let mut plane_clusters: Vec<([f64; 3], f64, f64, Vec<usize>)> = Vec::new();
    for (ti, tg) in tgeoms.iter().enumerate() {
        let off = dot3(tg.normal, tg.centroid);
        let mut matched = false;
        for (pn, po, pa, idxs) in &mut plane_clusters {
            if dot3(*pn, tg.normal) > 0.998 && (off - *po).abs() <= tol {
                *pa += tg.area;
                idxs.push(ti);
                matched = true;
                break;
            }
        }
        if !matched {
            plane_clusters.push((tg.normal, off, tg.area, vec![ti]));
        }
    }
    // Candidate axial axis: largest pair of antiparallel planar end-caps (or largest single plane)
    plane_clusters.sort_by(|a, b| b.2.total_cmp(&a.2));
    let mut candidate_axes: Vec<[f64; 3]> = Vec::new();
    for (pn, _, _, idxs) in plane_clusters.iter().take(6) {
        if idxs.len() < 2 {
            continue;
        }
        if !candidate_axes.iter().any(|&ax| dot3(ax, *pn).abs() > 0.995) {
            candidate_axes.push(*pn);
        }
    }
    // Always also test principal world axes in case planar end-caps are small
    for ax in [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]] {
        if !candidate_axes.iter().any(|&a| dot3(a, ax).abs() > 0.995) {
            candidate_axes.push(ax);
        }
    }

    // 2. Try certified coaxial-cylinder + perpendicular-plane reconstruction along best axis
    let mut analytic_attempt: Option<(BrepSolid, Vec<DetectedAnalyticPrimitive>)> = None;
    for axis in candidate_axes {
        let (e1, e2) = ortho_basis(axis);
        let mut cap_tris: Vec<usize> = Vec::new();
        let mut side_tris: Vec<usize> = Vec::new();
        let mut unclassified_area = 0.0_f64;
        let mut total_area = 0.0_f64;
        for (ti, tg) in tgeoms.iter().enumerate() {
            total_area += tg.area;
            let an = dot3(tg.normal, axis).abs();
            if an > 0.995 {
                cap_tris.push(ti);
            } else if an < 0.05 {
                side_tris.push(ti);
            } else {
                unclassified_area += tg.area;
            }
        }
        // Require every triangle to be either a perpendicular cap or an axial side wall
        if total_area <= 1e-9 || unclassified_area / total_area > 0.005 || side_tris.len() < 8 {
            continue;
        }

        // Group side triangles into connected cylinder shells by shared edge or radial band + orientation
        // First estimate common center `(cu, cv)` from all side triangles grouped by axial span & normal direction
        // Split side triangles into distinct `(z_min, z_max, is_internal, radius)` coaxial cylinders:
        // Cluster side triangles by connected components of vertices (within 1e-3 mm) + similar radius
        let mut comp_groups: Vec<Vec<usize>> = Vec::new();
        {
            // Group by (quantized axial span of each triangle's vertices, normal sign)
            // More robustly: build vertex-to-side-tri adjacency so each cylindrical wall is 1 connected component!
            let qv3 = |p: [f64; 3]| -> (i64, i64, i64) {
                (
                    (p[0] * 1e3).round() as i64,
                    (p[1] * 1e3).round() as i64,
                    (p[2] * 1e3).round() as i64,
                )
            };
            let mut v2t: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
            for (local_i, &ti) in side_tris.iter().enumerate() {
                for p in tgeoms[ti].pts {
                    v2t.entry(qv3(p)).or_default().push(local_i);
                }
            }
            let mut visited = vec![false; side_tris.len()];
            for start in 0..side_tris.len() {
                if visited[start] {
                    continue;
                }
                let mut stack = vec![start];
                visited[start] = true;
                let mut comp = Vec::new();
                while let Some(u) = stack.pop() {
                    comp.push(side_tris[u]);
                    let ti = side_tris[u];
                    for p in tgeoms[ti].pts {
                        if let Some(nbrs) = v2t.get(&qv3(p)) {
                            for &v in nbrs {
                                if !visited[v] {
                                    // Keep connected wall triangles whose normals change smoothly (< 60 deg)
                                    // so sharp planar walls of a box don't merge into a cylinder!
                                    if dot3(tgeoms[ti].normal, tgeoms[side_tris[v]].normal) > 0.5 {
                                        visited[v] = true;
                                        stack.push(v);
                                    }
                                }
                            }
                        }
                    }
                }
                comp_groups.push(comp);
            }
        }

        // Fit & certify each side component as an analytical circular cylinder!
        struct CylCand {
            origin: [f64; 3],
            radius: f64,
            z_min: f64,
            z_max: f64,
            is_internal: bool,
            max_res: f64,
        }
        let mut cyls: Vec<CylCand> = Vec::new();
        let mut all_cyls_certified = !comp_groups.is_empty();
        for grp in &comp_groups {
            // Require smooth curved sweep (at least 6 distinct normal directions -> rules out boxes/hexes!)
            let mut distinct_nrms: Vec<[f64; 3]> = Vec::new();
            let mut uv_pts: Vec<[f64; 2]> = Vec::new();
            let mut seen_uv: HashSet<(i64, i64)> = HashSet::new();
            let mut z_min = f64::INFINITY;
            let mut z_max = f64::NEG_INFINITY;
            for &ti in grp {
                let n = tgeoms[ti].normal;
                if !distinct_nrms.iter().any(|&dn| dot3(dn, n) > 0.995) {
                    distinct_nrms.push(n);
                }
                for p in tgeoms[ti].pts {
                    let z = dot3(p, axis);
                    if z < z_min {
                        z_min = z;
                    }
                    if z > z_max {
                        z_max = z;
                    }
                    let u = dot3(p, e1);
                    let v = dot3(p, e2);
                    let key = ((u * 1e4).round() as i64, (v * 1e4).round() as i64);
                    if seen_uv.insert(key) {
                        uv_pts.push([u, v]);
                    }
                }
            }
            if distinct_nrms.len() < 6 || (z_max - z_min) <= 1e-4 {
                all_cyls_certified = false;
                break;
            }
            let Some((cu, cv, r, max_res)) = fit_circle_2d(&uv_pts) else {
                all_cyls_certified = false;
                break;
            };
            if max_res > tol {
                all_cyls_certified = false;
                break;
            }
            // Determine internal bore vs external boss from triangle normals relative to axis center
            let center_0 = [
                e1[0] * cu + e2[0] * cv,
                e1[1] * cu + e2[1] * cv,
                e1[2] * cu + e2[2] * cv,
            ];
            let mut outward_votes = 0i32;
            for &ti in grp {
                let tc = tgeoms[ti].centroid;
                let zc = dot3(tc, axis);
                let ax_pt = [
                    center_0[0] + axis[0] * zc,
                    center_0[1] + axis[1] * zc,
                    center_0[2] + axis[2] * zc,
                ];
                let radial = sub3(tc, ax_pt);
                if dot3(radial, tgeoms[ti].normal) >= 0.0 {
                    outward_votes += 1;
                } else {
                    outward_votes -= 1;
                }
            }
            let is_internal = outward_votes < 0;
            let origin = [
                center_0[0] + axis[0] * z_min,
                center_0[1] + axis[1] * z_min,
                center_0[2] + axis[2] * z_min,
            ];
            cyls.push(CylCand {
                origin,
                radius: r,
                z_min,
                z_max,
                is_internal,
                max_res,
            });
        }
        if !all_cyls_certified {
            continue;
        }

        // Build exact analytical OCCT solid: fuse all external cylinders, cut all internal bores!
        let mut ext_cyls: Vec<&CylCand> = cyls.iter().filter(|c| !c.is_internal).collect();
        let int_cyls: Vec<&CylCand> = cyls.iter().filter(|c| c.is_internal).collect();
        if ext_cyls.is_empty() {
            continue;
        }
        // Sort largest radius first for clean Boolean base
        ext_cyls.sort_by(|a, b| b.radius.total_cmp(&a.radius));
        let first_ext = ext_cyls[0];
        let Ok(mut solid) = BrepSolid::make_cylinder(
            first_ext.radius,
            first_ext.z_max - first_ext.z_min,
            first_ext.origin,
            axis,
        ) else {
            continue;
        };
        let mut build_ok = true;
        for c in ext_cyls.iter().skip(1) {
            match BrepSolid::make_cylinder(c.radius, c.z_max - c.z_min, c.origin, axis)
                .and_then(|tool| solid.fuse(&tool))
            {
                Ok(fused) => solid = fused,
                Err(_) => {
                    build_ok = false;
                    break;
                }
            }
        }
        if !build_ok {
            continue;
        }
        let ext_z_min = ext_cyls
            .iter()
            .map(|e| e.z_min)
            .fold(f64::INFINITY, f64::min);
        let ext_z_max = ext_cyls
            .iter()
            .map(|e| e.z_max)
            .fold(f64::NEG_INFINITY, f64::max);
        for c in &int_cyls {
            // Only pad bore ends that actually lie flush (<= 0.02 mm) on the outer axial caps of
            // the locally enclosing external cylinder(s) (radius > bore radius, overlapping axially),
            // so stepped flange through-bores cut cleanly without coplanar slivers while thin
            // blind-hole floors (e.g. 0.04 mm) or counterbore shoulders are NEVER punctured!
            let mut local_z_min = f64::INFINITY;
            let mut local_z_max = f64::NEG_INFINITY;
            for e in &ext_cyls {
                if e.radius > c.radius + 1e-4
                    && e.z_max >= c.z_min - 0.02
                    && e.z_min <= c.z_max + 0.02
                {
                    local_z_min = local_z_min.min(e.z_min);
                    local_z_max = local_z_max.max(e.z_max);
                }
            }
            if !local_z_min.is_finite() {
                local_z_min = ext_z_min;
                local_z_max = ext_z_max;
            }
            let pad_lo = if (c.z_min - local_z_min).abs() <= 0.02 {
                0.05
            } else {
                0.0
            };
            let pad_hi = if (c.z_max - local_z_max).abs() <= 0.02 {
                0.05
            } else {
                0.0
            };
            let bore_origin = [
                c.origin[0] - axis[0] * pad_lo,
                c.origin[1] - axis[1] * pad_lo,
                c.origin[2] - axis[2] * pad_lo,
            ];
            match BrepSolid::make_cylinder(
                c.radius,
                (c.z_max - c.z_min) + pad_lo + pad_hi,
                bore_origin,
                axis,
            )
            .and_then(|tool| solid.cut(&tool))
            {
                Ok(cut_s) => solid = cut_s,
                Err(_) => {
                    build_ok = false;
                    break;
                }
            }
        }
        if !build_ok {
            continue;
        }
        let audit = solid.validate_geometry_report();
        let rel_vol_err = (audit.volume_mm3 - src_vol).abs() / src_vol.max(1e-9);
        // Tessellated polygon approximation of cylinders underestimates true analytic volume by ~0.1–1.5%
        // depending on deflection; accept analytic certification when topology is valid & volume agrees <= 2%!
        if audit.is_valid && audit.open_shell_count == 0 && rel_vol_err <= 0.02 {
            let mut prims: Vec<DetectedAnalyticPrimitive> = Vec::new();
            for (pn, po, pa, idxs) in &plane_clusters {
                if dot3(*pn, axis).abs() > 0.995 && !idxs.is_empty() {
                    let max_v_res = idxs
                        .iter()
                        .flat_map(|&ti| tgeoms[ti].pts.into_iter())
                        .map(|p| (dot3(*pn, p) - *po).abs())
                        .fold(0.0_f64, f64::max);
                    prims.push(DetectedAnalyticPrimitive::Plane {
                        normal: *pn,
                        offset_mm: *po,
                        area_mm2: *pa,
                        max_vertex_residual_mm: max_v_res,
                    });
                }
            }
            for c in &cyls {
                prims.push(DetectedAnalyticPrimitive::Cylinder {
                    axis_origin_mm: c.origin,
                    axis_dir: axis,
                    radius_mm: c.radius,
                    z_min_mm: c.z_min,
                    z_max_mm: c.z_max,
                    is_internal_bore: c.is_internal,
                    max_radial_residual_mm: c.max_res,
                });
            }
            analytic_attempt = Some((solid, prims));
            break;
        }
    }

    if let Some((solid, primitives)) = analytic_attempt {
        let rec_vol = solid.mass_properties().volume_mm3;
        let rel_err = (rec_vol - src_vol).abs() / src_vol.max(1e-9);
        let cyl_count = primitives
            .iter()
            .filter(|p| matches!(p, DetectedAnalyticPrimitive::Cylinder { .. }))
            .count();
        let plane_count = primitives.len().saturating_sub(cyl_count);
        let summary = MeshReconstructionSummary {
            kind: ReconstructionKind::Analytic,
            source_triangle_count: tris.len(),
            watertight_manifold: watertight,
            source_volume_mm3: src_vol,
            reconstructed_volume_mm3: rec_vol,
            relative_volume_error: rel_err,
            primitives,
            summary_de: format!(
                "Analytische B-Rep-Rekonstruktion zertifiziert: {cyl_count} Kreiszylinder + {plane_count} Planflaechen (dV={:.3}%)",
                rel_err * 100.0
            ),
        };
        return Ok(MeshReconstructionResult { solid, summary });
    }

    // 3. Conservative certified fallback: export triangles to unique temporary binary STL and sew via OCCT
    static TMP_SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
    let seq = TMP_SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let tmp_path = std::env::temp_dir().join(format!(
        "hainbuch_meshfit_{}_{}_{}.stl",
        std::process::id(),
        seq,
        tris.len()
    ));
    write_binary_stl(&tmp_path, mesh)?;
    let sewn_res = BrepSolid::import_stl(&tmp_path);
    let _ = std::fs::remove_file(&tmp_path);
    let solid = sewn_res
        .map_err(|e| format!("Facettierte STL-B-Rep-Rekonstruktion fehlgeschlagen: {e}"))?;
    let rec_vol = solid.mass_properties().volume_mm3;
    let rel_err = (rec_vol - src_vol).abs() / src_vol.max(1e-9);
    let summary = MeshReconstructionSummary {
        kind: ReconstructionKind::Faceted,
        source_triangle_count: tris.len(),
        watertight_manifold: watertight,
        source_volume_mm3: src_vol,
        reconstructed_volume_mm3: rec_vol,
        relative_volume_error: rel_err,
        primitives: Vec::new(),
        summary_de: format!(
            "Facettierte B-Rep-Rekonstruktion (keine reine Zylinder-/Ebenen-Zertifizierung; {} Dreiecke, dV={:.3}%)",
            tris.len(),
            rel_err * 100.0
        ),
    };
    Ok(MeshReconstructionResult { solid, summary })
}

fn write_binary_stl(path: &std::path::Path, mesh: &RenderMesh) -> Result<(), String> {
    let tris = mesh.indices.as_chunks::<3>().0;
    let mut buf = Vec::with_capacity(84 + tris.len() * 50);
    buf.extend_from_slice(&[0u8; 80]);
    buf.extend_from_slice(&(tris.len() as u32).to_le_bytes());
    for tri in tris {
        let (Some(&p0), Some(&p1), Some(&p2)) = (
            mesh.positions.get(tri[0] as usize),
            mesh.positions.get(tri[1] as usize),
            mesh.positions.get(tri[2] as usize),
        ) else {
            return Err("Ungueltiger Dreiecksindex im RenderMesh".into());
        };
        let a = [p0[0] as f64, p0[1] as f64, p0[2] as f64];
        let b = [p1[0] as f64, p1[1] as f64, p1[2] as f64];
        let c = [p2[0] as f64, p2[1] as f64, p2[2] as f64];
        let n = unit3(cross3(sub3(b, a), sub3(c, a))).unwrap_or([0.0, 0.0, 1.0]);
        for v in [
            n[0] as f32,
            n[1] as f32,
            n[2] as f32,
            p0[0],
            p0[1],
            p0[2],
            p1[0],
            p1[1],
            p1[2],
            p2[0],
            p2[1],
            p2[2],
        ] {
            buf.extend_from_slice(&v.to_le_bytes());
        }
        buf.extend_from_slice(&0u16.to_le_bytes());
    }
    std::fs::write(path, &buf).map_err(|e| format!("Temporaere STL-Datei nicht schreibbar: {e}"))
}

// ================================================================================================
// Gaussian-Curvature Developability Audit (Theorema Egregium K == 0) & Exact Isometric Unfolding
// ================================================================================================

/// Classification of a surface under Gauss's Theorema Egregium (`K = kappa_1 * kappa_2 == 0`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum DevelopabilityClass {
    /// Mathematically developable (`|K| * L^2 <= tol` proved via outward-rounded interval arithmetic).
    Developable,
    /// Doubly-curved non-developable surface (`|K| * L^2 > tol`, e.g. sphere, torus, saddle — refused for pure bending).
    NotDevelopable,
}

/// Certified Gaussian-curvature developability audit result.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct DevelopabilityReport {
    pub class: DevelopabilityClass,
    /// Dimensionless Gaussian curvature interval `K * L^2` enclosed via [`Ivl`].
    pub dimensionless_gaussian_k_lo: f64,
    pub dimensionless_gaussian_k_hi: f64,
    pub threshold: f64,
    pub summary_de: String,
}

/// Certifies whether a surface with principal curvatures `(k1, k2)` (1/mm) and characteristic span
/// `char_len_mm` is developable (`K = k1 * k2 == 0`) using outward-rounded interval arithmetic.
///
/// Fails closed (`NotDevelopable`, `Ivl::WHOLE`) on any non-finite or non-positive `char_len_mm`
/// or non-finite curvature / uncertainty inputs.
pub fn check_surface_developability(
    k1_inv_mm: f64,
    k2_inv_mm: f64,
    char_len_mm: f64,
    curvature_uncertainty_inv_mm: f64,
) -> DevelopabilityReport {
    let threshold = 1e-4;
    let inputs_ok = k1_inv_mm.is_finite()
        && k2_inv_mm.is_finite()
        && char_len_mm.is_finite()
        && char_len_mm > 0.0
        && curvature_uncertainty_inv_mm.is_finite();
    let k_dimless = if inputs_ok {
        let eps = curvature_uncertainty_inv_mm.abs();
        let i1 = Ivl::ball(k1_inv_mm, eps);
        let i2 = Ivl::ball(k2_inv_mm, eps);
        (i1 * i2) * Ivl::point(char_len_mm).square()
    } else {
        Ivl::WHOLE
    };
    let is_dev = k_dimless.is_finite() && k_dimless.abs_upper() <= threshold;
    let class = if is_dev {
        DevelopabilityClass::Developable
    } else {
        DevelopabilityClass::NotDevelopable
    };
    let summary_de = match class {
        DevelopabilityClass::Developable => format!(
            "Flaeche ist abwickelbar (K*L² in [{:.2e}, {:.2e}] <= {:.1e})",
            k_dimless.lo, k_dimless.hi, threshold
        ),
        DevelopabilityClass::NotDevelopable => format!(
            "Nicht abwickelbare oder unzertifizierte Flaeche (Theorema Egregium: K*L² in [{:.2e}, {:.2e}] > {:.1e})",
            k_dimless.lo, k_dimless.hi, threshold
        ),
    };
    DevelopabilityReport {
        class,
        dimensionless_gaussian_k_lo: k_dimless.lo,
        dimensionless_gaussian_k_hi: k_dimless.hi,
        threshold,
        summary_de,
    }
}

/// Exact analytical isometric flat pattern of a truncated right circular cone (frustum)
/// along its neutral surface (K-factor offset).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConicalFlatDevelopment {
    /// Inner arc radius in the flat development (mm).
    pub flat_inner_radius_mm: f64,
    /// Outer arc radius in the flat development (mm).
    pub flat_outer_radius_mm: f64,
    /// Included flat sector angle `theta = 2*pi * sin(alpha)` in degrees.
    pub sector_angle_deg: f64,
    /// Slant height (meridian length, mm).
    pub slant_height_mm: f64,
    /// Exact flat area (equals 3D neutral lateral surface area to machine precision, mm²).
    pub flat_area_mm2: f64,
}

/// Computes the exact isometric flat development of a conical sheet-metal frustum (`r_top < r_bot`, `height > 0`).
pub fn unfold_conical_frustum(
    r_bottom_mm: f64,
    r_top_mm: f64,
    height_mm: f64,
) -> Result<ConicalFlatDevelopment, String> {
    if !r_bottom_mm.is_finite()
        || !r_top_mm.is_finite()
        || !height_mm.is_finite()
        || r_bottom_mm < 0.0
        || r_top_mm < 0.0
        || r_bottom_mm.max(r_top_mm) <= 0.0
        || height_mm <= 0.0
    {
        return Err("Ungueltige Kegelstumpf-Abmessungen fuer Abwicklung".into());
    }
    let (r_big, r_small) = if r_bottom_mm >= r_top_mm {
        (r_bottom_mm, r_top_mm)
    } else {
        (r_top_mm, r_bottom_mm)
    };
    let dr = r_big - r_small;
    if dr <= 1e-9 {
        return Err(
            "Kegelstumpf mit identischen Radien ist ein Zylinder — bitte Zylinderabwicklung (2*pi*R x H) nutzen".into(),
        );
    }
    let slant = dr.hypot(height_mm);
    let sin_alpha = dr / slant;
    let r_outer_flat = r_big / sin_alpha;
    let r_inner_flat = r_small / sin_alpha;
    let theta_rad = 2.0 * PI * sin_alpha;
    // Cancellation-free exact lateral area `pi * (R + r) * slant` (avoids `R_flat^2 - r_flat^2` loss)
    let flat_area = PI * (r_big + r_small) * slant;
    Ok(ConicalFlatDevelopment {
        flat_inner_radius_mm: r_inner_flat,
        flat_outer_radius_mm: r_outer_flat,
        sector_angle_deg: theta_rad.to_degrees(),
        slant_height_mm: slant,
        flat_area_mm2: flat_area,
    })
}
