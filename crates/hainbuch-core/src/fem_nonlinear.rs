//! Nonlinear & Multi-Body Contact 3D FEM Solvers for Hainbuch CAD:
//! 1. **J2 von Mises Elastoplasticity** (Simo-Hughes radial-return mapping, consistent algorithmic
//!    tangent $D_{\text{alg}}$, RCM-permuted Sparse $LDL^T$ Newton-Raphson incremental load stepping).
//! 2. **Multi-Body Assembly Contact FEM** (`Bonded` and active-set `FrictionlessCompressionOnly`
//!    penalty springs with optional bolt pretension clamping force).

use crate::fem_direct::{
    solve_sparse_ldlt_spd, verify_rigid_body_constraints, SparseLdltFactor, SparseSymCsc,
};
use crate::fem_physics::{isotropic_d_matrix, tet4_b_matrix, tet4_vol_and_grads};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashSet, VecDeque};

/// Validates a `Tet4` element's signed Jacobian determinant
/// `det(J) = (p1 - p0) . ((p2 - p0) x (p3 - p0))`, explicitly rejecting both
/// degenerate/sliver elements and inverted elements (`det < 0`).
fn tet4_vol_and_grads_strict(pts: [[f64; 3]; 4]) -> Result<(f64, [[f64; 3]; 4]), &'static str> {
    let [p0, p1, p2, p3] = pts;
    let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let e3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
    let c00 = e2[1] * e3[2] - e2[2] * e3[1];
    let c01 = e2[2] * e3[0] - e2[0] * e3[2];
    let c02 = e2[0] * e3[1] - e2[1] * e3[0];
    let det = e1[0] * c00 + e1[1] * c01 + e1[2] * c02;
    if !det.is_finite() {
        return Err("non-finite Tet4 Jacobian determinant");
    }
    let Some((vol, grads)) = tet4_vol_and_grads(pts) else {
        return Err("degenerate or sliver Tet4 element (near-zero volume)");
    };
    if det < 0.0 {
        return Err("inverted Tet4 element (negative Jacobian/volume)");
    }
    Ok((vol, grads))
}

/// Exact closest point `q` on 3D triangle `(a, b, c)` to query point `p`,
/// returning `(q, [w_a, w_b, w_c], dist_sq)` with `w_a + w_b + w_c == 1.0`, `w_k >= 0.0`.
fn closest_point_on_triangle(
    p: [f64; 3],
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
) -> ([f64; 3], [f64; 3], f64) {
    let sub = |u: [f64; 3], v: [f64; 3]| [u[0] - v[0], u[1] - v[1], u[2] - v[2]];
    let dot = |u: [f64; 3], v: [f64; 3]| u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let ab = sub(b, a);
    let ac = sub(c, a);
    let ap = sub(p, a);

    let d1 = dot(ab, ap);
    let d2 = dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        let d = sub(p, a);
        return (a, [1.0, 0.0, 0.0], dot(d, d));
    }

    let bp = sub(p, b);
    let d3 = dot(ab, bp);
    let d4 = dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        let d = sub(p, b);
        return (b, [0.0, 1.0, 0.0], dot(d, d));
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3).max(1e-30);
        let q = [a[0] + v * ab[0], a[1] + v * ab[1], a[2] + v * ab[2]];
        let d = sub(p, q);
        return (q, [1.0 - v, v, 0.0], dot(d, d));
    }

    let cp = sub(p, c);
    let d5 = dot(ab, cp);
    let d6 = dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        let d = sub(p, c);
        return (c, [0.0, 0.0, 1.0], dot(d, d));
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6).max(1e-30);
        let q = [a[0] + w * ac[0], a[1] + w * ac[1], a[2] + w * ac[2]];
        let d = sub(p, q);
        return (q, [1.0 - w, 0.0, w], dot(d, d));
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let denom = ((d4 - d3) + (d5 - d6)).max(1e-30);
        let w = (d4 - d3) / denom;
        let q = [
            b[0] + w * (c[0] - b[0]),
            b[1] + w * (c[1] - b[1]),
            b[2] + w * (c[2] - b[2]),
        ];
        let d = sub(p, q);
        return (q, [0.0, 1.0 - w, w], dot(d, d));
    }

    let denom = (va + vb + vc).max(1e-30);
    let v = vb / denom;
    let w = vc / denom;
    let u = (1.0 - v - w).max(0.0);
    let q = [
        u * a[0] + v * b[0] + w * c[0],
        u * a[1] + v * b[1] + w * c[1],
        u * a[2] + v * b[2] + w * c[2],
    ];
    let d = sub(p, q);
    (q, [u, v, w], dot(d, d))
}

fn clean_barycentric_weights(mut w: [f64; 3]) -> [f64; 3] {
    for wk in &mut w {
        if *wk < 1e-12 {
            *wk = 0.0;
        }
    }
    let sum = w[0] + w[1] + w[2];
    if sum > 1e-12 {
        [w[0] / sum, w[1] / sum, w[2] / sum]
    } else {
        [1.0, 0.0, 0.0]
    }
}

/// Node-to-surface (NTS) contact pair coupling slave node `slave_node` on Body B
/// to the barycentric projection `(master_nodes, master_weights)` on an exterior triangle of Body A.
/// Reduces identically to node-to-node when `master_weights == [1, 0, 0]`.
#[derive(Clone, Copy)]
struct NtsContactPair {
    master_nodes: [usize; 3],
    master_weights: [f64; 3],
    slave_node: usize,
    n_pair: [f64; 3],
    g0: f64,
}

fn nts_pair_du(pair: &NtsContactPair, off_a: usize, off_b: usize, u: &[f64]) -> [f64; 3] {
    let db = 3 * (off_b + pair.slave_node);
    let mut du = [u[db], u[db + 1], u[db + 2]];
    for k in 0..3 {
        let w = pair.master_weights[k];
        if w > 0.0 {
            let da = 3 * (off_a + pair.master_nodes[k]);
            du[0] -= w * u[da];
            du[1] -= w * u[da + 1];
            du[2] -= w * u[da + 2];
        }
    }
    du
}

fn push_nts_pair_block(
    triplets: &mut Vec<(usize, usize, f64)>,
    fixed_dof_set: &HashSet<usize>,
    pair: &NtsContactPair,
    off_a: usize,
    off_b: usize,
    c_blk: &[[f64; 3]; 3],
) {
    let mut bases = [0usize; 4];
    let mut coeffs = [0.0_f64; 4];
    bases[0] = 3 * (off_b + pair.slave_node);
    coeffs[0] = 1.0;
    let mut count = 1usize;
    for k in 0..3 {
        let w = pair.master_weights[k];
        if w > 0.0 {
            bases[count] = 3 * (off_a + pair.master_nodes[k]);
            coeffs[count] = -w;
            count += 1;
        }
    }
    for m in 0..count {
        for n in m..count {
            let scale = coeffs[m] * coeffs[n];
            let bm = bases[m];
            let bn = bases[n];
            for (r, row) in c_blk.iter().enumerate() {
                let c_start = if m == n { r } else { 0 };
                for (c, &v) in row.iter().enumerate().skip(c_start) {
                    let val = scale * v;
                    if val.abs() < 1e-18 {
                        continue;
                    }
                    let di = bm + r;
                    let dj = bn + c;
                    if !fixed_dof_set.contains(&di) && !fixed_dof_set.contains(&dj) {
                        let (lo, hi) = if di <= dj { (di, dj) } else { (dj, di) };
                        triplets.push((lo, hi, val));
                    }
                }
            }
        }
    }
}

fn scatter_nts_gap_rhs(
    rhs: &mut [f64],
    fixed_dof_set: &HashSet<usize>,
    pair: &NtsContactPair,
    off_a: usize,
    off_b: usize,
    k_pen: f64,
) {
    let db_base = 3 * (off_b + pair.slave_node);
    for (axis, &nc_a) in pair.n_pair.iter().enumerate() {
        let f_gap = k_pen * pair.g0 * nc_a;
        let db = db_base + axis;
        if !fixed_dof_set.contains(&db) {
            rhs[db] -= f_gap;
        }
        for k in 0..3 {
            let w = pair.master_weights[k];
            if w > 0.0 {
                let da = 3 * (off_a + pair.master_nodes[k]) + axis;
                if !fixed_dof_set.contains(&da) {
                    rhs[da] += w * f_gap;
                }
            }
        }
    }
}

/// Scatters the tangential stick-origin RHS contribution `+k_t * P_t * u_ref` (on slave B) and
/// `-w * k_t * P_t * u_ref` (on master A) for an elastic-stick Signorini warm-start predictor,
/// ensuring open-to-closed recontact initializes traction-free at `u_t == u_ref`.
fn scatter_nts_stick_origin_rhs(
    rhs: &mut [f64],
    fixed_dof_set: &HashSet<usize>,
    pair: &NtsContactPair,
    off_a: usize,
    off_b: usize,
    k_t: f64,
    u_ref: [f64; 3],
) {
    let nc = pair.n_pair;
    let un = u_ref[0] * nc[0] + u_ref[1] * nc[1] + u_ref[2] * nc[2];
    let ut_ref = [
        u_ref[0] - un * nc[0],
        u_ref[1] - un * nc[1],
        u_ref[2] - un * nc[2],
    ];
    let db_base = 3 * (off_b + pair.slave_node);
    for (axis, &ur) in ut_ref.iter().enumerate() {
        let f_ref_t = k_t * ur;
        if f_ref_t == 0.0 {
            continue;
        }
        let db = db_base + axis;
        if !fixed_dof_set.contains(&db) {
            rhs[db] += f_ref_t;
        }
        for k in 0..3 {
            let w = pair.master_weights[k];
            if w > 0.0 {
                let da = 3 * (off_a + pair.master_nodes[k]) + axis;
                if !fixed_dof_set.contains(&da) {
                    rhs[da] -= w * f_ref_t;
                }
            }
        }
    }
}

fn orthonormal_tangent_basis(nc: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    let up = if nc[1].abs() < 0.9 {
        [0.0, 1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let t1 = [
        up[1] * nc[2] - up[2] * nc[1],
        up[2] * nc[0] - up[0] * nc[2],
        up[0] * nc[1] - up[1] * nc[0],
    ];
    let t1l = (t1[0] * t1[0] + t1[1] * t1[1] + t1[2] * t1[2])
        .sqrt()
        .max(1e-12);
    let t1 = [t1[0] / t1l, t1[1] / t1l, t1[2] / t1l];
    let t2 = [
        nc[1] * t1[2] - nc[2] * t1[1],
        nc[2] * t1[0] - nc[0] * t1[2],
        nc[0] * t1[1] - nc[1] * t1[0],
    ];
    (t1, t2)
}

/// Computes consistent area-lumped nodal weights `(node_idx, weight)` on the outer bearing/clamping
/// face of `body` facing `outward_dir` (opposite the mating contact interface) so bolt pretension
/// compresses the full flange bulk in static equilibrium instead of short-circuiting across
/// zero-thickness interface penalty springs. Sum of returned weights equals `1.0`.
#[allow(clippy::too_many_arguments)]
fn select_outer_bearing_face_weights(
    body: &ContactBodyMesh,
    surf: &BodyExteriorSurface,
    contact_nodes: &HashSet<usize>,
    outward_dir: [f64; 3],
    iface_point: [f64; 3],
    t1: [f64; 3],
    t2: [f64; 3],
    uv_bounds: (f64, f64, f64, f64),
) -> Vec<(usize, f64)> {
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let mut s_min = f64::INFINITY;
    let mut s_max = f64::NEG_INFINITY;
    for p in &body.nodes_mm {
        let s = dot(*p, outward_dir);
        s_min = s_min.min(s);
        s_max = s_max.max(s);
    }
    let thick = (s_max - s_min).max(1e-3);
    let iface_s = dot(iface_point, outward_dir);
    let plane_tol = (0.05 * thick).max(1e-2);
    let (u_min, u_max, v_min, v_max) = uv_bounds;

    let collect_from_tris = |require_uv_footprint: bool| -> Vec<(usize, f64)> {
        let mut cands: Vec<(&ExteriorTri, f64)> = Vec::new();
        let mut best_s = f64::NEG_INFINITY;
        for tri in &surf.triangles {
            if dot(tri.normal, outward_dir) <= 0.5 {
                continue;
            }
            if tri.verts.iter().any(|vid| contact_nodes.contains(vid)) {
                continue;
            }
            let p0 = body.nodes_mm[tri.verts[0]];
            let p1 = body.nodes_mm[tri.verts[1]];
            let p2 = body.nodes_mm[tri.verts[2]];
            let c = [
                (p0[0] + p1[0] + p2[0]) / 3.0,
                (p0[1] + p1[1] + p2[1]) / 3.0,
                (p0[2] + p1[2] + p2[2]) / 3.0,
            ];
            let s = dot(c, outward_dir);
            if s <= iface_s + 0.05 * thick {
                continue;
            }
            if require_uv_footprint {
                let u = dot(c, t1);
                let v = dot(c, t2);
                if u < u_min || u > u_max || v < v_min || v > v_max {
                    continue;
                }
            }
            best_s = best_s.max(s);
            cands.push((tri, s));
        }
        if !best_s.is_finite() {
            return Vec::new();
        }
        let mut weight_map: BTreeMap<usize, f64> = BTreeMap::new();
        for (tri, s) in cands {
            if s >= best_s - plane_tol {
                let w = tri.area / 3.0;
                for &vid in &tri.verts {
                    *weight_map.entry(vid).or_insert(0.0) += w;
                }
            }
        }
        let total_w: f64 = weight_map.values().sum();
        if total_w > 1e-12 {
            weight_map
                .into_iter()
                .map(|(nid, w)| (nid, w / total_w))
                .collect()
        } else {
            Vec::new()
        }
    };

    let pass1 = collect_from_tris(true);
    if !pass1.is_empty() {
        return pass1;
    }
    let pass2 = collect_from_tris(false);
    if !pass2.is_empty() {
        return pass2;
    }

    // Fallback for pointed/curved outer geometry without flat triangles along outward_dir
    let mut best_s = f64::NEG_INFINITY;
    for (nid, p) in body.nodes_mm.iter().enumerate() {
        if !contact_nodes.contains(&nid) {
            best_s = best_s.max(dot(*p, outward_dir));
        }
    }
    if !best_s.is_finite() {
        return Vec::new();
    }
    let nodes: Vec<usize> = body
        .nodes_mm
        .iter()
        .enumerate()
        .filter(|(nid, p)| {
            !contact_nodes.contains(nid) && dot(**p, outward_dir) >= best_s - plane_tol
        })
        .map(|(nid, _)| nid)
        .collect();
    if nodes.is_empty() {
        return Vec::new();
    }
    let w = 1.0 / (nodes.len() as f64);
    nodes.into_iter().map(|nid| (nid, w)).collect()
}

/// Applies self-equilibrating bolt pretension (`pretension_n` in N) across the outer bearing/clamping
/// faces of `body_a` (`+nc`) and `body_b` (`-nc`) so the bulk of both flanges develops realistic
/// axial compressive stress (`sigma_nn ≈ -F_bolt / A_flange`) rather than canceling across penalty springs.
#[allow(clippy::too_many_arguments)]
fn apply_outer_face_bolt_pretension(
    f_vec: &mut [f64],
    fixed_dof_set: &HashSet<usize>,
    body_a: &ContactBodyMesh,
    surf_a: &BodyExteriorSurface,
    off_a: usize,
    body_b: &ContactBodyMesh,
    surf_b: &BodyExteriorSurface,
    off_b: usize,
    contact_nodes_a: &HashSet<usize>,
    contact_nodes_b: &HashSet<usize>,
    contact_points: &[[f64; 3]],
    nc: [f64; 3],
    pretension_n: f64,
) -> Result<(), String> {
    if !pretension_n.is_finite() || pretension_n <= 0.0 {
        return Ok(());
    }
    let (t1, t2) = orthonormal_tangent_basis(nc);
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    let mut v_min = f64::INFINITY;
    let mut v_max = f64::NEG_INFINITY;
    let mut iface_pt = [0.0_f64; 3];
    for p in contact_points {
        let u = dot(*p, t1);
        let v = dot(*p, t2);
        u_min = u_min.min(u);
        u_max = u_max.max(u);
        v_min = v_min.min(v);
        v_max = v_max.max(v);
        iface_pt[0] += p[0];
        iface_pt[1] += p[1];
        iface_pt[2] += p[2];
    }
    let inv_cnt = 1.0 / (contact_points.len().max(1) as f64);
    iface_pt[0] *= inv_cnt;
    iface_pt[1] *= inv_cnt;
    iface_pt[2] *= inv_cnt;
    let pad_u = ((u_max - u_min) * 0.05).max(1e-2);
    let pad_v = ((v_max - v_min) * 0.05).max(1e-2);
    let uv_bounds = (u_min - pad_u, u_max + pad_u, v_min - pad_v, v_max + pad_v);

    let weights_b = select_outer_bearing_face_weights(
        body_b,
        surf_b,
        contact_nodes_b,
        nc,
        iface_pt,
        t1,
        t2,
        uv_bounds,
    );
    let neg_nc = [-nc[0], -nc[1], -nc[2]];
    let weights_a = select_outer_bearing_face_weights(
        body_a,
        surf_a,
        contact_nodes_a,
        neg_nc,
        iface_pt,
        t1,
        t2,
        uv_bounds,
    );
    if weights_a.is_empty() || weights_b.is_empty() {
        return Err(format!(
            "Unable to locate outer bearing/clamping faces for bolt pretension between '{}' and '{}'",
            body_a.name, body_b.name
        ));
    }
    for (nid, w) in weights_b {
        for (axis, &nc_a) in nc.iter().enumerate() {
            let db = 3 * (off_b + nid) + axis;
            if !fixed_dof_set.contains(&db) {
                f_vec[db] -= pretension_n * w * nc_a;
            }
        }
    }
    for (nid, w) in weights_a {
        for (axis, &nc_a) in nc.iter().enumerate() {
            let da = 3 * (off_a + nid) + axis;
            if !fixed_dof_set.contains(&da) {
                f_vec[da] += pretension_n * w * nc_a;
            }
        }
    }
    Ok(())
}

// ============================================================================
// 4. NONLINEAR ELASTOPLASTIC FEM (J2 VON MISES RADIAL-RETURN + NEWTON-RAPHSON)
// ============================================================================

/// Input for incremental 3D nonlinear elastoplastic FEM (`Tet4`, J2 von Mises isotropic linear hardening).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ElastoplasticInput {
    pub nodes_mm: Vec<[f64; 3]>,
    pub tets: Vec<[usize; 4]>,
    /// Elastic Young's modulus `E` in MPa.
    pub youngs_modulus_mpa: f64,
    /// Poisson's ratio `nu` (`0 < nu < 0.495`).
    pub poissons_ratio: f64,
    /// Initial yield stress `Rp0.2` in MPa.
    pub yield_strength_mpa: f64,
    /// Post-yield tangent modulus `E_t` in MPa (`0 < E_t < 0.99 * E`, e.g. `0.05 * E`).
    pub tangent_modulus_mpa: f64,
    pub fixed_nodes: Vec<usize>,
    #[serde(default)]
    pub fixed_dofs: Vec<(usize, usize)>,
    pub nodal_forces_n: Vec<(usize, [f64; 3])>,
    /// Number of incremental load steps (clamped `1..=20`).
    #[serde(default = "default_ep_load_steps")]
    pub num_load_steps: usize,
}

fn default_ep_load_steps() -> usize {
    6
}

/// Output of nonlinear J2 von Mises elastoplastic FEM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ElastoplasticResult {
    pub displacements_mm: Vec<[f64; 3]>,
    pub max_displacement_mm: f64,
    pub element_von_mises_mpa: Vec<f64>,
    pub element_equiv_plastic_strain: Vec<f64>,
    pub max_von_mises_mpa: f64,
    pub max_equiv_plastic_strain: f64,
    pub yielded_element_count: usize,
    pub total_element_count: usize,
    pub converged: bool,
    pub total_newton_iterations: usize,
    /// Incremental `(load_factor, max_displacement_mm)` equilibrium curve.
    pub load_disp_curve: Vec<(f64, f64)>,
    pub dof_count: usize,
    /// Relative final Newton-Raphson internal/external force equilibrium residual.
    #[serde(default)]
    pub equilibrium_error_rel: f64,
    /// Recoverable elastic strain energy at the final committed state (mJ = N*mm).
    #[serde(default)]
    pub elastic_strain_energy_mj: f64,
    /// Cumulative non-negative plastic energy dissipation across all committed steps (mJ = N*mm).
    #[serde(default)]
    pub plastic_dissipation_mj: f64,
    /// Cumulative external incremental mechanical work across all committed load steps (mJ = N*mm).
    #[serde(default)]
    pub incremental_work_mj: f64,
    /// Per-step final relative equilibrium residual history.
    #[serde(default)]
    pub max_residual_history: Vec<f64>,
    /// Optional Schema v3 cryptographic pre-solve & result-payload integrity certificate (boxed
    /// to keep `BackgroundResult` enum variants compact).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub integrity: Option<Box<crate::fem::MultiPhysicsIntegrityCertificate>>,
}

impl ElastoplasticResult {
    /// Pillar 1 verification: checks Schema v3 cryptographic seal, solver kind (`Elastoplastic`),
    /// non-forged validation level, discrete volume/BC digests, and live result-payload SHA-256.
    pub fn verify_integrity_detailed(&self) -> crate::fem::MultiPhysicsIntegrityReport {
        crate::fem::verify_elastoplastic_result_integrity_detailed(self)
    }

    pub fn verify_integrity(&self) -> bool {
        self.verify_integrity_detailed().valid
    }

    /// Pillar 1b verification: verifies cryptographic integrity AND exact pre-solve binding
    /// against `(expected_binding, expected_config, expected_mesh, expected_mass_props, expected_registry)`.
    pub fn verify_model_binding(
        &self,
        expected_binding: &crate::fem::FemModelBindingContext,
        expected_config: &crate::fem::ElastoplasticFemConfig,
        expected_mesh: &hainbuch_kernel::RenderMesh,
        expected_mass_props: &hainbuch_kernel::MassProperties,
        expected_registry: Option<&crate::tnp::TnpRegistry>,
    ) -> Result<(), Vec<String>> {
        crate::fem::verify_elastoplastic_result_model_binding(
            self,
            expected_binding,
            expected_config,
            expected_mesh,
            expected_mass_props,
            expected_registry,
        )
    }

    /// Pillar 2 verification: strict nonlinear convergence, equilibrium residual (`<= 1e-3`),
    /// non-negative elastic & plastic energies, positive incremental work on nonzero monotonic load,
    /// and internal vector/scalar consistency.
    pub fn verify_numerical_invariants(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if !self.converged {
            errs.push(
                "Elastoplastic Newton-Raphson did not converge across all load steps.".into(),
            );
        }
        if self.dof_count == 0 || self.total_element_count == 0 {
            errs.push("Elastoplastic mesh has zero DOFs or zero elements.".into());
        }
        if self.displacements_mm.len() * 3 != self.dof_count {
            errs.push(format!(
                "Elastoplastic displacement vector length ({}*3) != dof_count ({}).",
                self.displacements_mm.len(),
                self.dof_count
            ));
        }
        if self.element_von_mises_mpa.len() != self.total_element_count
            || self.element_equiv_plastic_strain.len() != self.total_element_count
        {
            errs.push(
                "Elastoplastic element stress / plastic-strain vector lengths disagree with total_element_count."
                    .into(),
            );
        }
        if !self.equilibrium_error_rel.is_finite()
            || self.equilibrium_error_rel < 0.0
            || self.equilibrium_error_rel > 1e-3
        {
            errs.push(format!(
                "Elastoplastic equilibrium residual gate failed: equilibrium_error_rel={} (limit <= 1e-3).",
                self.equilibrium_error_rel
            ));
        }
        if !self.elastic_strain_energy_mj.is_finite() || self.elastic_strain_energy_mj < 0.0 {
            errs.push(format!(
                "Invalid elastic_strain_energy_mj={} (must be finite and >= 0).",
                self.elastic_strain_energy_mj
            ));
        }
        if !self.plastic_dissipation_mj.is_finite() || self.plastic_dissipation_mj < 0.0 {
            errs.push(format!(
                "Invalid plastic_dissipation_mj={} (must be finite and >= 0; 2nd-Law violation).",
                self.plastic_dissipation_mj
            ));
        }
        if !self.incremental_work_mj.is_finite() {
            errs.push(format!(
                "Non-finite incremental_work_mj={}.",
                self.incremental_work_mj
            ));
        }
        for (idx, &(lam, disp)) in self.load_disp_curve.iter().enumerate() {
            if !lam.is_finite() || !disp.is_finite() || disp < 0.0 {
                errs.push(format!(
                    "Invalid elastoplastic load_disp_curve[{idx}]=({lam}, {disp}) (must be finite with disp >= 0)."
                ));
                break;
            }
        }
        for (idx, &r) in self.max_residual_history.iter().enumerate() {
            if !r.is_finite() || r < 0.0 {
                errs.push(format!(
                    "Invalid elastoplastic max_residual_history[{idx}]={r} (must be finite and >= 0)."
                ));
                break;
            }
        }
        let final_lam = self.load_disp_curve.last().map_or(0.0, |&(l, _)| l);
        let peak_lam = self
            .load_disp_curve
            .iter()
            .map(|&(l, _)| l.abs())
            .fold(0.0_f64, f64::max);
        if peak_lam > 1e-9 && self.incremental_work_mj <= 0.0 {
            errs.push(format!(
                "Non-positive incremental mechanical work ({:.6e} mJ) under nonzero peak load factor ({:.3}).",
                self.incremental_work_mj, peak_lam
            ));
        }
        if final_lam.abs() > 1e-9
            && (self.elastic_strain_energy_mj + self.plastic_dissipation_mj) <= 0.0
        {
            errs.push(
                "Total elastoplastic stored + dissipated energy must be strictly positive under nonzero final load."
                    .into(),
            );
        }
        if !self.max_displacement_mm.is_finite()
            || self.max_displacement_mm < 0.0
            || !self.max_von_mises_mpa.is_finite()
            || self.max_von_mises_mpa < 0.0
            || !self.max_equiv_plastic_strain.is_finite()
            || self.max_equiv_plastic_strain < 0.0
        {
            errs.push("Non-finite or negative elastoplastic scalar summary metric.".into());
        }
        let mut live_max_vm = 0.0_f64;
        for &vm in &self.element_von_mises_mpa {
            if !vm.is_finite() || vm < 0.0 {
                errs.push("Non-finite or negative element von Mises stress.".into());
                break;
            }
            live_max_vm = live_max_vm.max(vm);
        }
        let mut live_max_ep = 0.0_f64;
        let mut live_yielded = 0usize;
        for &ep in &self.element_equiv_plastic_strain {
            if !ep.is_finite() || ep < 0.0 {
                errs.push("Non-finite or negative element equivalent plastic strain.".into());
                break;
            }
            live_max_ep = live_max_ep.max(ep);
            if ep > 1e-8 {
                live_yielded += 1;
            }
        }
        if (self.max_von_mises_mpa - live_max_vm).abs() > 1e-6 * live_max_vm.max(1.0) {
            errs.push(format!(
                "max_von_mises_mpa ({:.6}) disagrees with element_von_mises_mpa peak ({:.6}).",
                self.max_von_mises_mpa, live_max_vm
            ));
        }
        if (self.max_equiv_plastic_strain - live_max_ep).abs() > 1e-9 * live_max_ep.max(1.0) {
            errs.push(format!(
                "max_equiv_plastic_strain ({:.8}) disagrees with element_equiv_plastic_strain peak ({:.8}).",
                self.max_equiv_plastic_strain, live_max_ep
            ));
        }
        if self.yielded_element_count != live_yielded {
            errs.push(format!(
                "yielded_element_count ({}) disagrees with element_equiv_plastic_strain count ({}).",
                self.yielded_element_count, live_yielded
            ));
        }
        let mut live_max_u = 0.0_f64;
        for u in &self.displacements_mm {
            if !u.iter().all(|v| v.is_finite()) {
                errs.push("Non-finite elastoplastic nodal displacement.".into());
                break;
            }
            live_max_u = live_max_u.max((u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt());
        }
        if (self.max_displacement_mm - live_max_u).abs() > 1e-6 * live_max_u.max(1.0) {
            errs.push(format!(
                "max_displacement_mm ({:.6}) disagrees with displacements_mm peak ({:.6}).",
                self.max_displacement_mm, live_max_u
            ));
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }
}

/// Exact J2 von Mises radial-return mapping with isotropic linear hardening `H = E_t * E / (E - E_t)`
/// and Simo-Hughes algorithmic consistent tangent modulus `D_alg` (6x6 Voigt).
#[allow(clippy::too_many_arguments)]
fn j2_radial_return(
    eps_total: [f64; 6],
    eps_p_prev: [f64; 6],
    eq_p_prev: f64,
    d_el: &[[f64; 6]; 6],
    k_bulk: f64,
    g_shear: f64,
    sigma_y0: f64,
    h_hard: f64,
) -> ([f64; 6], [f64; 6], f64, f64, [[f64; 6]; 6]) {
    let mut eps_e_tr = [0.0_f64; 6];
    for i in 0..6 {
        eps_e_tr[i] = eps_total[i] - eps_p_prev[i];
    }
    let mut sig_tr = [0.0_f64; 6];
    for i in 0..6 {
        let mut s = 0.0;
        for j in 0..6 {
            s += d_el[i][j] * eps_e_tr[j];
        }
        sig_tr[i] = s;
    }

    let p_mean = (sig_tr[0] + sig_tr[1] + sig_tr[2]) / 3.0;
    let s_dev = [
        sig_tr[0] - p_mean,
        sig_tr[1] - p_mean,
        sig_tr[2] - p_mean,
        sig_tr[3],
        sig_tr[4],
        sig_tr[5],
    ];
    let s_norm_sq = s_dev[0] * s_dev[0]
        + s_dev[1] * s_dev[1]
        + s_dev[2] * s_dev[2]
        + 2.0 * (s_dev[3] * s_dev[3] + s_dev[4] * s_dev[4] + s_dev[5] * s_dev[5]);
    let q_tr = (1.5 * s_norm_sq).sqrt();
    let sigma_y_cur = sigma_y0 + h_hard * eq_p_prev;

    if q_tr <= sigma_y_cur + 1e-10 || q_tr < 1e-12 {
        return (sig_tr, eps_p_prev, eq_p_prev, q_tr, *d_el);
    }

    let d_gamma = (q_tr - sigma_y_cur) / (3.0 * g_shear + h_hard);
    let eq_p_new = eq_p_prev + d_gamma;
    // Exact positive radial return factor: 1 - 3G*d_gamma/q_tr = (H + 3G*sigma_y/q_tr)/(3G + H) > 0
    let theta = (1.0 - (3.0 * g_shear * d_gamma) / q_tr).max(0.0);

    let sig_new = [
        p_mean + theta * s_dev[0],
        p_mean + theta * s_dev[1],
        p_mean + theta * s_dev[2],
        theta * s_dev[3],
        theta * s_dev[4],
        theta * s_dev[5],
    ];
    let q_new = theta * q_tr;

    // Engineering Voigt plastic strain increment (shear components multiplied by 2)
    let flow = 1.5 * d_gamma / q_tr;
    let eps_p_new = [
        eps_p_prev[0] + flow * s_dev[0],
        eps_p_prev[1] + flow * s_dev[1],
        eps_p_prev[2] + flow * s_dev[2],
        eps_p_prev[3] + 2.0 * flow * s_dev[3],
        eps_p_prev[4] + 2.0 * flow * s_dev[4],
        eps_p_prev[5] + 2.0 * flow * s_dev[5],
    ];

    // Exact consistent algorithmic tangent D_alg in Voigt notation:
    // D_alg = K * (1 o 1) + 2*G*theta * I_dev - 2*G*theta_bar * (n o n)
    // where n = sqrt(3/2) * s_dev / q_tr = s_dev / ||s_dev|| (unit deviatoric tensor)
    let s_norm = s_norm_sq.sqrt().max(1e-12);
    let n_vec = [
        s_dev[0] / s_norm,
        s_dev[1] / s_norm,
        s_dev[2] / s_norm,
        s_dev[3] / s_norm,
        s_dev[4] / s_norm,
        s_dev[5] / s_norm,
    ];
    let g_eff = g_shear * theta;
    let theta_bar = 1.0 / (1.0 + h_hard / (3.0 * g_shear)) - (1.0 - theta);
    let coeff_nn = 2.0 * g_shear * theta_bar;

    let mut d_alg = [[0.0_f64; 6]; 6];
    for i in 0..6 {
        for j in 0..6 {
            let vol_part = if i < 3 && j < 3 { k_bulk } else { 0.0 };
            let dev_part = if i < 3 && j < 3 {
                if i == j {
                    2.0 * g_eff * (2.0 / 3.0)
                } else {
                    2.0 * g_eff * (-1.0 / 3.0)
                }
            } else if i == j {
                // Engineering shear strain gamma = 2 * eps_xy -> factor G_eff (not 2*G_eff)
                g_eff
            } else {
                0.0
            };
            d_alg[i][j] = vol_part + dev_part - coeff_nn * n_vec[i] * n_vec[j];
        }
    }

    (sig_new, eps_p_new, eq_p_new, q_new, d_alg)
}

/// Solves 3D nonlinear elastoplastic FEM using incremental load stepping and Newton-Raphson
/// iterations with exact J2 radial-return mapping and Sparse $LDL^T$ tangent solves.
pub fn solve_elastoplastic_fem(input: &ElastoplasticInput) -> Result<ElastoplasticResult, String> {
    let n_steps = input.num_load_steps.clamp(1, 20);
    let schedule: Vec<f64> = (1..=n_steps)
        .map(|s| (s as f64) / (n_steps as f64))
        .collect();
    solve_elastoplastic_fem_with_schedule(input, &schedule, 1e-7)
}

/// Solves 3D nonlinear J2 von Mises elastoplastic FEM along an explicit load-factor schedule
/// (supporting monotonic loading, elastic unloading to `lam = 0.0`, and cyclic reloading hysteresis)
/// with strict `tet4_vol_and_grads_strict` validation, equilibrium tracking, and energy auditing.
pub fn solve_elastoplastic_fem_with_schedule(
    input: &ElastoplasticInput,
    load_factors: &[f64],
    rel_tol: f64,
) -> Result<ElastoplasticResult, String> {
    if load_factors.is_empty() || load_factors.len() > 64 {
        return Err("Elastoplastic load_factors schedule must contain 1..=64 finite steps".into());
    }
    if load_factors.iter().any(|&l| !l.is_finite()) {
        return Err("Elastoplastic load_factors schedule contains non-finite values".into());
    }
    if !rel_tol.is_finite() || rel_tol <= 0.0 || rel_tol > 1e-2 {
        return Err("Elastoplastic convergence rel_tol must be finite and in (0, 1e-2]".into());
    }
    let n_nodes = input.nodes_mm.len();
    let n_dof = n_nodes * 3;
    if n_nodes < 4 || input.tets.is_empty() {
        return Err("Elastoplastic FEM requires at least 4 nodes and 1 Tet4 element".into());
    }
    if input
        .nodes_mm
        .iter()
        .any(|p| p.iter().any(|v| !v.is_finite()))
    {
        return Err("Elastoplastic mesh contains non-finite node coordinates".into());
    }
    if !input.youngs_modulus_mpa.is_finite()
        || input.youngs_modulus_mpa <= 0.0
        || !input.poissons_ratio.is_finite()
        || input.poissons_ratio < 0.0
        || input.poissons_ratio >= 0.495
        || !input.yield_strength_mpa.is_finite()
        || input.yield_strength_mpa <= 0.0
        || !input.tangent_modulus_mpa.is_finite()
        || input.tangent_modulus_mpa < 0.0
        || input.tangent_modulus_mpa >= 0.99 * input.youngs_modulus_mpa
    {
        return Err(
            "Invalid elastic/yield/tangent parameters for elastoplastic FEM (require 0 <= E_t < 0.99 * E)"
                .into(),
        );
    }
    let e_mpa = input.youngs_modulus_mpa;
    let nu = input.poissons_ratio;
    let et_mpa = if input.tangent_modulus_mpa == 0.0 {
        1e-4 * e_mpa
    } else {
        input.tangent_modulus_mpa
    };
    let h_hard = (et_mpa * e_mpa) / (e_mpa - et_mpa);
    let k_bulk = e_mpa / (3.0 * (1.0 - 2.0 * nu));
    let g_shear = e_mpa / (2.0 * (1.0 + nu));
    let d_el = isotropic_d_matrix(e_mpa, nu);

    let mut fixed_dof_set: HashSet<usize> = HashSet::new();
    for &nid in &input.fixed_nodes {
        if nid >= n_nodes {
            return Err(format!(
                "Elastoplastic fixed node index {nid} out of bounds (num_nodes={n_nodes})"
            ));
        }
        fixed_dof_set.insert(3 * nid);
        fixed_dof_set.insert(3 * nid + 1);
        fixed_dof_set.insert(3 * nid + 2);
    }
    for &(nid, axis) in &input.fixed_dofs {
        if nid >= n_nodes || axis >= 3 {
            return Err(format!(
                "Elastoplastic fixed DOF ({nid}, {axis}) out of bounds (num_nodes={n_nodes})"
            ));
        }
        fixed_dof_set.insert(3 * nid + axis);
    }
    verify_rigid_body_constraints(&input.nodes_mm, &fixed_dof_set, &input.tets)?;

    let mut f_ext_full = vec![0.0_f64; n_dof];
    let mut f_norm_sq = 0.0_f64;
    for &(nid, f) in &input.nodal_forces_n {
        if nid >= n_nodes {
            return Err(format!(
                "Elastoplastic force node index {nid} out of bounds (num_nodes={n_nodes})"
            ));
        }
        for (c, &fc) in f.iter().enumerate() {
            if !fc.is_finite() {
                return Err(format!(
                    "Non-finite elastoplastic force component on node {nid} axis {c}"
                ));
            }
            let d = 3 * nid + c;
            if !fixed_dof_set.contains(&d) {
                f_ext_full[d] += fc;
            }
        }
    }
    for &v in &f_ext_full {
        f_norm_sq += v * v;
    }
    let f_full_norm = f_norm_sq.sqrt();
    if !f_full_norm.is_finite() || f_full_norm < 1e-12 {
        return Err("Elastoplastic FEM requires finite non-zero free nodal forces".into());
    }

    struct EpElem {
        dofs: [usize; 12],
        vol: f64,
        b: [[f64; 12]; 6],
        eps_p: [f64; 6],
        eq_p: f64,
    }
    let mut elems = Vec::with_capacity(input.tets.len());
    for &tet in &input.tets {
        if tet.iter().any(|&id| id >= n_nodes) {
            return Err("Tet4 node index out of bounds".into());
        }
        let pts = [
            input.nodes_mm[tet[0]],
            input.nodes_mm[tet[1]],
            input.nodes_mm[tet[2]],
            input.nodes_mm[tet[3]],
        ];
        let (vol, grads) = tet4_vol_and_grads_strict(pts).map_err(|reason| {
            format!(
                "Invalid Tet4 element {:?} in elastoplastic FEM: {reason}",
                tet
            )
        })?;
        let b = tet4_b_matrix(&grads);
        let dofs = [
            3 * tet[0],
            3 * tet[0] + 1,
            3 * tet[0] + 2,
            3 * tet[1],
            3 * tet[1] + 1,
            3 * tet[1] + 2,
            3 * tet[2],
            3 * tet[2] + 1,
            3 * tet[2] + 2,
            3 * tet[3],
            3 * tet[3] + 1,
            3 * tet[3] + 2,
        ];
        elems.push(EpElem {
            dofs,
            vol,
            b,
            eps_p: [0.0; 6],
            eq_p: 0.0,
        });
    }
    if elems.is_empty() {
        return Err("All Tet4 elements are degenerate in elastoplastic FEM".into());
    }

    // Pre-compute elastic stiffness matrix + RCM-permuted Sparse LDL^T factor once so all
    // purely elastic loading/unloading iterations solve in O(nnz) without re-factorization.
    let mut k_el_triplets: Vec<(usize, usize, f64)> =
        Vec::with_capacity(elems.len() * 78 + fixed_dof_set.len());
    for el in &elems {
        let mut db = [[0.0_f64; 12]; 6];
        for i in 0..6 {
            for j in 0..12 {
                let mut s = 0.0;
                for m in 0..6 {
                    s += d_el[i][m] * el.b[m][j];
                }
                db[i][j] = s;
            }
        }
        for i in 0..12 {
            if fixed_dof_set.contains(&el.dofs[i]) {
                continue;
            }
            for j in i..12 {
                if fixed_dof_set.contains(&el.dofs[j]) {
                    continue;
                }
                let mut ke = 0.0;
                for m in 0..6 {
                    ke += el.b[m][i] * db[m][j];
                }
                ke *= el.vol;
                if ke.abs() > 0.0 {
                    k_el_triplets.push((el.dofs[i], el.dofs[j], ke));
                }
            }
        }
    }
    for &fd in &fixed_dof_set {
        k_el_triplets.push((fd, fd, 1.0));
    }
    let k_el = SparseSymCsc::try_from_triplets(n_dof, &k_el_triplets)?;
    let k_el_factor = SparseLdltFactor::factorize(&k_el)?;
    if !k_el_factor.is_spd() {
        return Err(
            "Elastic stiffness matrix is not SPD in elastoplastic FEM (check supports)".into(),
        );
    }

    let mut u_vec = vec![0.0_f64; n_dof];
    let mut load_disp_curve = Vec::with_capacity(load_factors.len());
    let mut max_residual_history = Vec::with_capacity(load_factors.len());
    let mut total_iters = 0usize;
    let mut all_converged = true;
    let mut prev_lam = 0.0_f64;
    let mut incremental_work_mj = 0.0_f64;
    let mut plastic_dissipation_mj = 0.0_f64;
    let mut final_eq_err = 0.0_f64;
    let mut final_elastic_energy_mj = 0.0_f64;
    let mut final_vm = vec![0.0_f64; elems.len()];

    for &lam in load_factors {
        let f_step_norm = (f_full_norm * lam.abs()).max(f_full_norm * 1e-3).max(1e-12);
        let u_step_start = u_vec.clone();
        let mut step_eps_p = vec![[0.0_f64; 6]; elems.len()];
        let mut step_eq_p = vec![0.0_f64; elems.len()];
        let mut step_vm = vec![0.0_f64; elems.len()];
        let mut step_sig = vec![[0.0_f64; 6]; elems.len()];
        let mut step_eps_tot = vec![[0.0_f64; 6]; elems.len()];
        let mut step_converged = false;
        let mut step_rel_err = f64::INFINITY;

        for nr in 0..24 {
            let mut f_int = vec![0.0_f64; n_dof];
            let mut any_plastic_this_iter = false;
            let mut elem_d_alg: Vec<Option<[[f64; 6]; 6]>> = vec![None; elems.len()];

            for (ei, el) in elems.iter().enumerate() {
                let mut eps = [0.0_f64; 6];
                for i in 0..6 {
                    let mut s = 0.0;
                    for j in 0..12 {
                        s += el.b[i][j] * u_vec[el.dofs[j]];
                    }
                    eps[i] = s;
                }
                let (sig, ep_new, eq_new, vm, d_alg) = j2_radial_return(
                    eps,
                    el.eps_p,
                    el.eq_p,
                    &d_el,
                    k_bulk,
                    g_shear,
                    input.yield_strength_mpa,
                    h_hard,
                );
                if eq_new > el.eq_p + 1e-12 {
                    any_plastic_this_iter = true;
                    elem_d_alg[ei] = Some(d_alg);
                }
                step_eps_p[ei] = ep_new;
                step_eq_p[ei] = eq_new;
                step_vm[ei] = vm;
                step_sig[ei] = sig;
                step_eps_tot[ei] = eps;

                // Internal nodal force f_int += V * B^T * sig
                for j in 0..12 {
                    let d = el.dofs[j];
                    if !fixed_dof_set.contains(&d) {
                        let mut fj = 0.0;
                        for i in 0..6 {
                            fj += el.b[i][j] * sig[i];
                        }
                        f_int[d] += el.vol * fj;
                    }
                }
            }

            let mut residual = vec![0.0_f64; n_dof];
            let mut res_sq = 0.0_f64;
            for d in 0..n_dof {
                if !fixed_dof_set.contains(&d) {
                    let r = lam * f_ext_full[d] - f_int[d];
                    residual[d] = r;
                    res_sq += r * r;
                }
            }
            step_rel_err = res_sq.sqrt() / f_step_norm;
            if step_rel_err.is_finite() && step_rel_err <= rel_tol {
                step_converged = true;
                break;
            }
            // Do not update u_vec on the final evaluation pass so step_vm/eps_p always match u_vec
            if nr == 23 {
                break;
            }
            total_iters += 1;

            let du = if !any_plastic_this_iter {
                let mut d0 = k_el_factor.solve(&residual);
                let kd = k_el.matvec(&d0);
                let r1: Vec<f64> = residual.iter().zip(&kd).map(|(a, b)| a - b).collect();
                let dd = k_el_factor.solve(&r1);
                for (a, b) in d0.iter_mut().zip(&dd) {
                    *a += *b;
                }
                d0
            } else {
                let mut kt_triplets: Vec<(usize, usize, f64)> =
                    Vec::with_capacity(elems.len() * 78 + fixed_dof_set.len());
                for (ei, el) in elems.iter().enumerate() {
                    let d_use = elem_d_alg[ei].as_ref().unwrap_or(&d_el);
                    let mut db = [[0.0_f64; 12]; 6];
                    for i in 0..6 {
                        for j in 0..12 {
                            let mut s = 0.0;
                            for m in 0..6 {
                                s += d_use[i][m] * el.b[m][j];
                            }
                            db[i][j] = s;
                        }
                    }
                    for i in 0..12 {
                        if fixed_dof_set.contains(&el.dofs[i]) {
                            continue;
                        }
                        for j in i..12 {
                            if fixed_dof_set.contains(&el.dofs[j]) {
                                continue;
                            }
                            let mut ke = 0.0;
                            for m in 0..6 {
                                ke += el.b[m][i] * db[m][j];
                            }
                            ke *= el.vol;
                            if ke.abs() > 0.0 {
                                kt_triplets.push((el.dofs[i], el.dofs[j], ke));
                            }
                        }
                    }
                }
                for &fd in &fixed_dof_set {
                    kt_triplets.push((fd, fd, 1.0));
                }
                let k_tan = SparseSymCsc::try_from_triplets(n_dof, &kt_triplets)?;
                let (d_tan, _, _) = solve_sparse_ldlt_spd(&k_tan, &residual)?;
                d_tan
            };

            if du.iter().any(|v| !v.is_finite()) {
                return Err("Elastoplastic Newton update produced non-finite values".into());
            }
            for d in 0..n_dof {
                if !fixed_dof_set.contains(&d) {
                    u_vec[d] += du[d];
                }
            }
        }

        max_residual_history.push(step_rel_err);
        if step_converged {
            // Trapezoidal external incremental mechanical work: 0.5 * (lam_prev + lam) * f^T * (u - u_prev)
            let mut dw = 0.0_f64;
            for d in 0..n_dof {
                if !fixed_dof_set.contains(&d) {
                    dw += 0.5 * (prev_lam + lam) * f_ext_full[d] * (u_vec[d] - u_step_start[d]);
                }
            }
            incremental_work_mj += dw;
            // Commit converged plastic internal variables, stresses, and thermodynamic energies
            let mut elastic_e = 0.0_f64;
            for (ei, el) in elems.iter_mut().enumerate() {
                let d_eq_p = (step_eq_p[ei] - el.eq_p).max(0.0);
                if d_eq_p > 0.0 {
                    let sy_mid =
                        input.yield_strength_mpa + 0.5 * h_hard * (el.eq_p + step_eq_p[ei]);
                    plastic_dissipation_mj += el.vol * sy_mid * d_eq_p;
                }
                el.eps_p = step_eps_p[ei];
                el.eq_p = step_eq_p[ei];
                let mut e_dot_s = 0.0_f64;
                for i in 0..6 {
                    let eps_e_i = step_eps_tot[ei][i] - el.eps_p[i];
                    e_dot_s += eps_e_i * step_sig[ei][i];
                }
                elastic_e += 0.5 * el.vol * e_dot_s;
            }
            final_elastic_energy_mj = elastic_e;
            final_vm = step_vm;
            final_eq_err = step_rel_err;
            prev_lam = lam;
        } else {
            // Never commit unconverged plastic history into subsequent load steps
            u_vec = u_step_start;
            final_eq_err = step_rel_err;
            all_converged = false;
            break;
        }
        let mut step_max_disp = 0.0_f64;
        for i in 0..n_nodes {
            let mag =
                (u_vec[3 * i].powi(2) + u_vec[3 * i + 1].powi(2) + u_vec[3 * i + 2].powi(2)).sqrt();
            if !mag.is_finite() {
                return Err("Non-finite displacement in elastoplastic FEM".into());
            }
            step_max_disp = step_max_disp.max(mag);
        }
        load_disp_curve.push((lam, step_max_disp));
    }

    let mut displacements_mm = Vec::with_capacity(n_nodes);
    let mut max_disp = 0.0_f64;
    for i in 0..n_nodes {
        let u = [u_vec[3 * i], u_vec[3 * i + 1], u_vec[3 * i + 2]];
        max_disp = max_disp.max((u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt());
        displacements_mm.push(u);
    }
    let elem_eq_p: Vec<f64> = elems.iter().map(|e| e.eq_p).collect();
    let max_vm = final_vm.iter().copied().fold(0.0_f64, f64::max);
    let max_eq_p = elem_eq_p.iter().copied().fold(0.0_f64, f64::max);
    let yielded_count = elem_eq_p.iter().filter(|&&ep| ep > 1e-8).count();

    Ok(ElastoplasticResult {
        displacements_mm,
        max_displacement_mm: max_disp,
        element_von_mises_mpa: final_vm,
        element_equiv_plastic_strain: elem_eq_p,
        max_von_mises_mpa: max_vm,
        max_equiv_plastic_strain: max_eq_p,
        yielded_element_count: yielded_count,
        total_element_count: elems.len(),
        converged: all_converged,
        total_newton_iterations: total_iters,
        load_disp_curve,
        dof_count: n_dof,
        equilibrium_error_rel: final_eq_err,
        elastic_strain_energy_mj: final_elastic_energy_mj,
        plastic_dissipation_mj,
        incremental_work_mj,
        max_residual_history,
        integrity: None,
    })
}

// ============================================================================
// 5. MULTI-BODY ASSEMBLY CONTACT FEM (BONDED / COMPRESSION-ONLY + PRETENSION)
// ============================================================================

/// Lower bound of the near-slip incipient Coulomb yield-cone warning band (`||f_t|| / (mu * p_n) in [0.90, 0.975)`).
pub const CONTACT_COULOMB_NEAR_SLIP_THRESHOLD: f64 = 0.90;

/// Yield-cone saturation threshold (`||f_t|| / (mu * p_n) >= 0.975`) used by the monotonic
/// regularized Coulomb solver (`eps_t = 1e-4 mm`, where tangential tangent stiffness drops to
/// `(1 - 0.975^2)^(3/2) = 1.10%` of initial slope and `||u_t|| = 4.388 * eps_t`).
pub const CONTACT_COULOMB_SLIDING_THRESHOLD: f64 = 0.975;

/// Explicit assumption/caveat identifier documenting that single-shot displacement-regularized
/// Coulomb friction (`f_t = mu * p_n * u_t / sqrt(||u_t||^2 + eps_t^2)`) is monotonic and
/// path-independent/reversible upon unloading (use [`solve_multibody_contact_fem_incremental`] or
/// [`solve_nbody_contact_fem_incremental`] for irreversible Coulomb slip hysteresis and unloading).
pub const ASM_CONTACT_REGULARIZED_MONOTONIC: &str = "ASM-CONTACT-REGULARIZED-MONOTONIC";

/// Explicit assumption/caveat identifier documenting the SPD tangent approximation (omitting the
/// unsymmetric normal-tangential Jacobian coupling `-mu * k_pen * (t (x) n)`) and fixed-pair
/// small-sliding kinematics in incremental Coulomb return-mapping contact solves.
pub const ASM_CONTACT_INCREMENTAL_SPD_SMALL_SLIDING: &str =
    "ASM-CONTACT-INCREMENTAL-SPD-SMALL-SLIDING";

/// Serialized `contact_history_model` tag for single-shot monotonic regularized contact solves
/// (`path_history_supported == false`).
pub const CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED: &str = "monotonic_single_shot_regularized";

/// Serialized `contact_history_model` tag for multi-step incremental Coulomb return-mapping
/// contact solves (`path_history_supported == true`).
pub const CONTACT_HISTORY_MODEL_INCREMENTAL_RETURN_MAPPING: &str =
    "incremental_coulomb_return_mapping";

fn default_contact_history_model() -> String {
    CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED.to_string()
}

/// Constitutive friction formulation used in a multi-body contact solve.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub enum ContactFrictionFormulation {
    /// Single-shot smooth regularized Coulomb potential `f_t = mu * p_n * u_t / sqrt(||u_t||^2 + eps_t^2)`.
    /// Strictly monotonic and path-independent/reversible on unloading (`u_t^p = 0`).
    RegularizedMonotonicReversible {
        eps_t_mm: f64,
        near_slip_threshold: f64,
        sliding_threshold: f64,
    },
    /// Path-dependent incremental elastic-plastic Coulomb return-mapping
    /// `f_t^trial = k_t * P_t (u_t - u_ref)`, exact yield criterion `||f_t^trial|| > mu * p_n`,
    /// cleanly separating the traction-free stick-spring reference origin `u_ref` from committed
    /// true frictional plastic slip `u_p_fric` (`Delta u_p = 0` while gap is open) and
    /// non-negative frictional work across loading, unloading, liftoff/recontact, and reverse shear.
    IncrementalCoulombReturnMapping { tangent_penalty_k_t_n_per_mm: f64 },
    /// Bonded or frictionless contact without a Coulomb friction cone.
    NoCoulombFriction,
}

/// Explicit engineering assumption / physical model-limit caveat emitted by a contact solve.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ContactAssumptionCaveat {
    pub id: String,
    pub summary: String,
}

/// Granular Coulomb traction-utilization & stick/near-slip/sliding regime diagnostics.
///
/// # State Variable Separation (`u_ref` vs. `u_p_fric`)
/// In incremental return-mapping solves, three distinct per-pair states are maintained:
/// 1. **`tangential_stick_origin_mm` (`u_ref`):** Tangential spring reference origin for the elastic
///    trial traction `f_t^trial = k_t * P_t (u_t - u_ref)`. Updated to `u_t` when the gap is open
///    (`g >= 0`) so subsequent recontact starts traction-free, and incremented by `+Delta u_p` during
///    closed-contact Coulomb slip. Reported via `max_stick_origin_shift_mm` — NEVER as plastic slip.
/// 2. **`plastic_slip_vec_mm` (`u_p_fric`):** Vectorial cumulative **true frictional plastic slip**,
///    updated ONLY by closed-contact Coulomb return-mapping increments `Delta u_p` while `p_n > 0`
///    and `||f_t^trial|| > mu * p_n`. Strictly unchanged (`Delta u_p = 0`) while the gap is open.
///    Reported via `max_plastic_slip_mm`.
/// 3. **`cumulative_plastic_slip_path_mm` (`sum ||Delta u_p||`) & `cumulative_frictional_dissipation_mj`:**
///    Monotonically non-decreasing scalar frictional sliding path length and energy dissipation
///    (`sum f_t . Delta u_p >= 0`), strictly unchanged (`+0`) during open-gap travel.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ContactCoulombDiagnostics {
    pub formulation: ContactFrictionFormulation,
    pub total_candidate_pairs: usize,
    pub active_pairs: usize,
    pub open_pairs: usize,
    /// Active pairs strictly in stick (`utilization < 0.90`).
    pub stick_pairs: usize,
    /// Active pairs approaching the Coulomb yield cone (`0.90 <= utilization < 0.975` for
    /// regularized friction; `0.90 <= ||f_t^trial||/(mu*p_n) <= 1.0` in stick for return-mapping).
    pub near_slip_pairs: usize,
    /// Active pairs in Coulomb slip (`utilization >= 0.975` for regularized; exact `||f_t^trial|| > mu*p_n` for return-mapping).
    pub sliding_pairs: usize,
    /// Peak local pair Coulomb utilization `max_i (||f_{t,i}|| / (mu * p_{n,i}))` over active pairs.
    pub max_coulomb_utilization: f64,
    /// Mean local pair Coulomb utilization over active pairs.
    pub mean_coulomb_utilization: f64,
    /// Global resultant Coulomb utilization `||sum f_t|| / (mu * sum p_n)`.
    pub global_coulomb_utilization: f64,
    /// Peak relative tangential displacement `max_i ||u_{t,i}||` across active pairs (mm).
    pub max_tangential_slip_mm: f64,
    /// Peak committed vectorial **true frictional plastic slip** `max_i ||u_{p,fric,i}||` (mm;
    /// updated ONLY during closed compressive Coulomb slip, strictly unchanged while gap is open,
    /// and `0.0` for reversible regularized solves).
    pub max_plastic_slip_mm: f64,
    /// Peak cumulative scalar frictional sliding path length `max_i (sum ||Delta u_{p,fric,i}||)` (mm;
    /// monotonically non-decreasing across forward & reverse closed-contact slip, strictly unchanged
    /// during open-gap travel, and `0.0` for reversible regularized solves).
    #[serde(default)]
    pub max_cumulative_plastic_slip_path_mm: f64,
    /// Peak tangential stick-spring reference origin shift `max_i ||u_{ref,i}||` (mm), tracking both
    /// open-gap traction-free recontact resets (`u_ref <- u_t` when `g >= 0`) and closed-contact
    /// plastic slip (`+Delta u_p`). This is a spring-origin reference state, NOT physical plastic slip.
    #[serde(default)]
    pub max_stick_origin_shift_mm: f64,
    /// Frictional dissipation accumulated during this step (mJ = N*mm; `0.0` for reversible regularized solves).
    pub step_frictional_dissipation_mj: f64,
    /// Cumulative frictional dissipation across all committed steps (mJ = N*mm).
    pub cumulative_frictional_dissipation_mj: f64,
    /// Explicit engineering assumption caveats (including `ASM-CONTACT-REGULARIZED-MONOTONIC`
    /// for monotonic single-shot solves and `ASM-CONTACT-INCREMENTAL-SPD-SMALL-SLIDING` for
    /// incremental return-mapping solves).
    pub assumption_caveats: Vec<ContactAssumptionCaveat>,
}

/// Single load step for path-dependent incremental multi-step Coulomb contact return-mapping.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ContactLoadStep {
    pub label: String,
    /// External nodal forces on the loaded body for this step `(node_idx, [fx, fy, fz] in N)`.
    pub nodal_forces_n: Vec<(usize, [f64; 3])>,
    /// Bolt pretension clamping force active during this step (N, `>= 0`).
    #[serde(default)]
    pub bolt_pretension_n: f64,
}

/// Committed equilibrium state at one step of an incremental 2-body Coulomb return-mapping solve.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IncrementalContactStepResult {
    pub step_index: usize,
    pub label: String,
    pub result: MultiBodyContactResult,
    pub diagnostics: ContactCoulombDiagnostics,
    /// Total nodal displacements `[Body A..., Body B...]` at the end of this step (mm).
    pub displacements_mm: Vec<[f64; 3]>,
    /// Signed 3D resultant tangential shear force transmitted from Body B into Body A (N);
    /// matches external shear direction during loading and reverses sign under elastic snapback on unloading.
    pub signed_tangential_force_n: [f64; 3],
}

/// Complete multi-step 2-body incremental Coulomb return-mapping contact result.
///
/// Distinguishes true residual frictional plastic slip (`max_residual_plastic_slip_mm`,
/// `max_i ||u_{p,fric,i}||`), cumulative frictional sliding path (`max_cumulative_plastic_slip_path_mm`,
/// `max_i sum ||Delta u_{p,fric,i}||`), and stick-spring reference origin shift
/// (`max_stick_origin_shift_mm`, `max_i ||u_{ref,i}||` including open-gap resets).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IncrementalMultiBodyContactResult {
    pub steps: Vec<IncrementalContactStepResult>,
    pub all_steps_converged: bool,
    pub cumulative_frictional_dissipation_mj: f64,
    /// Peak committed vectorial **true frictional plastic slip** `max_i ||u_{p,fric,i}||` at the
    /// end of the load history (mm); strictly unaffected by open-gap travel.
    pub max_residual_plastic_slip_mm: f64,
    /// Peak cumulative scalar frictional sliding path length `max_i (sum ||Delta u_{p,fric,i}||)` (mm).
    #[serde(default)]
    pub max_cumulative_plastic_slip_path_mm: f64,
    /// Peak tangential stick-spring reference origin shift `max_i ||u_{ref,i}||` (mm), including
    /// open-gap recontact resets (`u_ref != u_p_fric` whenever open-gap tangential motion occurred).
    #[serde(default)]
    pub max_stick_origin_shift_mm: f64,
}

/// Committed equilibrium state at one step of an incremental N-body Coulomb return-mapping solve.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IncrementalNBodyContactStepResult {
    pub step_index: usize,
    pub label: String,
    pub result: NBodyContactResult,
    pub diagnostics: ContactCoulombDiagnostics,
    /// Total nodal displacements across all bodies concatenated in body order (mm).
    pub displacements_mm: Vec<[f64; 3]>,
    /// Signed 3D resultant tangential shear force summed across discovered interfaces (N).
    pub signed_tangential_force_n: [f64; 3],
}

/// Complete multi-step N-body incremental Coulomb return-mapping contact result.
///
/// Distinguishes true residual frictional plastic slip (`max_residual_plastic_slip_mm`,
/// `max_i ||u_{p,fric,i}||`), cumulative frictional sliding path (`max_cumulative_plastic_slip_path_mm`,
/// `max_i sum ||Delta u_{p,fric,i}||`), and stick-spring reference origin shift
/// (`max_stick_origin_shift_mm`, `max_i ||u_{ref,i}||` including open-gap resets).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IncrementalNBodyContactResult {
    pub steps: Vec<IncrementalNBodyContactStepResult>,
    pub all_steps_converged: bool,
    pub cumulative_frictional_dissipation_mj: f64,
    /// Peak committed vectorial **true frictional plastic slip** `max_i ||u_{p,fric,i}||` at the
    /// end of the load history (mm); strictly unaffected by open-gap travel.
    pub max_residual_plastic_slip_mm: f64,
    /// Peak cumulative scalar frictional sliding path length `max_i (sum ||Delta u_{p,fric,i}||)` (mm).
    #[serde(default)]
    pub max_cumulative_plastic_slip_path_mm: f64,
    /// Peak tangential stick-spring reference origin shift `max_i ||u_{ref,i}||` (mm), including
    /// open-gap recontact resets (`u_ref != u_p_fric` whenever open-gap tangential motion occurred).
    #[serde(default)]
    pub max_stick_origin_shift_mm: f64,
}

fn regularized_monotonic_caveats(mu: f64, eps_t_mm: f64) -> Vec<ContactAssumptionCaveat> {
    if mu > 0.0 {
        vec![ContactAssumptionCaveat {
            id: ASM_CONTACT_REGULARIZED_MONOTONIC.to_string(),
            summary: format!(
                "Single-shot contact uses smooth displacement-based Coulomb regularization f_t = mu*p_n*u_t/sqrt(||u_t||^2 + eps_t^2) (eps_t={eps_t_mm:.1e} mm, near-slip [{:.2}, {:.3}), sliding >= {:.3}) with an SPD tangent approximation (omitting unsymmetric -mu*k_pen*(t (x) n) coupling) and fixed-pair small-sliding kinematics. This formulation is monotonic and path-independent/reversible under unloading (path_history_supported=false, zero retained plastic slip u_p_fric) and introduces ~4.39*eps_t regularization compliance at 97.5% saturation; use solve_multibody_contact_fem_incremental / solve_nbody_contact_fem_incremental / run_incremental_nbody_contact_on_snapshot for unloading hysteresis, open-gap recontact, permanent slip, and reverse shear.",
                CONTACT_COULOMB_NEAR_SLIP_THRESHOLD,
                CONTACT_COULOMB_SLIDING_THRESHOLD,
                CONTACT_COULOMB_SLIDING_THRESHOLD
            ),
        }]
    } else {
        Vec::new()
    }
}

fn single_shot_result_caveats(
    is_bonded: bool,
    mu: f64,
    eps_t_mm: f64,
) -> Vec<ContactAssumptionCaveat> {
    if !is_bonded && mu > 0.0 {
        regularized_monotonic_caveats(mu, eps_t_mm)
    } else {
        let mode_desc = if is_bonded {
            "bonded single-shot"
        } else {
            "frictionless compression-only single-shot"
        };
        vec![ContactAssumptionCaveat {
            id: ASM_CONTACT_REGULARIZED_MONOTONIC.to_string(),
            summary: format!(
                "Single-shot {mode_desc} NTS penalty contact solve (path_history_supported=false, fixed-pair small-sliding kinematics, SPD tangent). Does not track multi-step load-path history, unloading hysteresis, or open-gap recontact slip; use incremental return-mapping for multi-step path-dependent contact history."
            ),
        }]
    }
}

fn incremental_return_mapping_caveats(
    is_bonded: bool,
    mu: f64,
    k_t: f64,
) -> Vec<ContactAssumptionCaveat> {
    let detail = if !is_bonded && mu > 0.0 {
        format!(
            "Incremental Coulomb return-mapping (k_t={k_t:.3e} N/mm) separates tangential_stick_origin_mm (u_ref, reset to u_t on open gap g>=0 for traction-free recontact) from true frictional plastic slip plastic_slip_vec_mm (u_p_fric, updated ONLY during closed compressive Coulomb slip). Newton tangent uses an SPD approximation omitting unsymmetric normal-tangential Jacobian coupling -mu*k_pen*(t (x) n) (globalized with secant/line-search against the exact Signorini/Coulomb residual) under fixed-pair small-sliding NTS kinematics. Internal state variables (u_ref, u_p_fric) are solver-internal and not equated 1:1 with CalculiX internal slip variables."
        )
    } else {
        "Incremental NTS penalty contact solve under fixed-pair small-sliding kinematics with SPD tangent (no Coulomb friction cone active in this mode).".to_string()
    };
    vec![ContactAssumptionCaveat {
        id: ASM_CONTACT_INCREMENTAL_SPD_SMALL_SLIDING.to_string(),
        summary: detail,
    }]
}

/// Contact interface formulation between mating bodies in a multi-body FEM solve.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub enum ContactMode {
    /// Tied/bonded interface transferring both normal and tangential tractions.
    Bonded,
    /// Compression-only frictionless contact solved via active-set iterations (releases under tension).
    FrictionlessCompressionOnly,
    /// Compression-only contact with Coulomb stick/slip friction (`|f_t| <= friction_mu * f_n`).
    FrictionalCompressionOnly { friction_mu: f64 },
}

/// Single body `Tet4` mesh & material specification inside a multi-body contact problem.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ContactBodyMesh {
    pub name: String,
    pub nodes_mm: Vec<[f64; 3]>,
    pub tets: Vec<[usize; 4]>,
    pub youngs_modulus_mpa: f64,
    pub poissons_ratio: f64,
    pub yield_strength_mpa: f64,
}

/// Input for multi-body contact FEM across 2 mating `Tet4` solids (`body_a` fixed, `body_b` loaded).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MultiBodyContactInput {
    pub body_a: ContactBodyMesh,
    pub body_b: ContactBodyMesh,
    pub contact_mode: ContactMode,
    /// Unit contact normal pointing from Body A into Body B (e.g. `[0, 1, 0]` for stacked blocks).
    pub contact_normal_a_to_b: [f64; 3],
    /// Maximum node-to-node search gap (mm) for mating interface pairs.
    pub contact_tolerance_mm: f64,
    /// Optional contact interface area (mm^2) used for contact pressure reporting (auto-estimated if <= 0).
    #[serde(default)]
    pub contact_area_mm2: f64,
    /// Optional bolt pretension clamping force (N) pulling Body B toward Body A along `-contact_normal`.
    #[serde(default)]
    pub bolt_pretension_n: f64,
    /// Clamped node indices on Body A (`ux=uy=uz=0`).
    pub fixed_nodes_a: Vec<usize>,
    /// Optional per-axis roller constraints on Body A `(node_idx, axis)`.
    #[serde(default)]
    pub fixed_dofs_a: Vec<(usize, usize)>,
    /// Optional per-axis roller constraints on Body B `(node_idx, axis)` (e.g. guide rails).
    #[serde(default)]
    pub fixed_dofs_b: Vec<(usize, usize)>,
    /// Applied external nodal forces on Body B `(node_idx, [fx, fy, fz] in N)`.
    pub nodal_forces_b_n: Vec<(usize, [f64; 3])>,
}

/// Output of multi-body assembly contact FEM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MultiBodyContactResult {
    pub total_candidate_pairs: usize,
    pub active_contact_pairs: usize,
    pub active_set_iterations: usize,
    pub converged: bool,
    /// Total compressive normal force transmitted across the contact interface (N, >= 0).
    pub transmitted_normal_force_n: f64,
    /// Total tangential friction/shear force transmitted across the contact interface (N, >= 0).
    #[serde(default)]
    pub transmitted_tangential_force_n: f64,
    /// Number of active contact pairs currently in Coulomb slip (`||f_t|| >= 0.975 * mu * f_n`
    /// for monotonic regularized friction; exact `||f_t^trial|| > mu * f_n` for incremental return-mapping).
    #[serde(default)]
    pub sliding_contact_pairs: usize,
    /// Mean contact pressure across the interface (MPa).
    pub mean_contact_pressure_mpa: f64,
    pub max_displacement_mm: f64,
    pub max_von_mises_mpa: f64,
    pub dof_count: usize,
    /// Number of candidate contact pairs currently open/separated (`g >= 0`).
    #[serde(default)]
    pub open_contact_pairs: usize,
    /// Peak nodal contact pressure across active interface nodes (MPa).
    #[serde(default)]
    pub max_contact_pressure_mpa: f64,
    /// Physical static equilibrium residual excluding artificial `k_stab` stabilization springs.
    #[serde(default)]
    pub equilibrium_error_rel: f64,
    /// Full nonlinear solver residual including `k_stab`.
    #[serde(default)]
    pub solver_residual_rel: f64,
    /// Maximum Coulomb friction cone excess `max_i max(0, ||f_t,i|| - mu * f_n,i)` (N; must be ~0).
    #[serde(default)]
    pub max_coulomb_violation_n: f64,
    /// Maximum artificial tensile contact force across unilateral compression-only pairs (N; must be 0).
    #[serde(default)]
    pub max_tension_contact_force_n: f64,
    /// Elastic bulk strain energy across all participating bodies (mJ = N*mm).
    #[serde(default)]
    pub strain_energy_mj: f64,
    /// Explicit contact history formulation tag: `"monotonic_single_shot_regularized"` for
    /// single-shot reversible solves or `"incremental_coulomb_return_mapping"` for path-dependent
    /// multi-step incremental return-mapping solves.
    #[serde(default = "default_contact_history_model")]
    pub contact_history_model: String,
    /// `false` for monotonic single-shot solves (reversible under unloading, no retained slip
    /// history); `true` ONLY for incremental multi-step return-mapping solves.
    #[serde(default)]
    pub path_history_supported: bool,
    /// Explicit solver/formulation caveats (monotonic reversibility, SPD tangent without
    /// unsymmetric normal-tangential Jacobian coupling, fixed-pair small-sliding kinematics).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub contact_model_caveats: Vec<ContactAssumptionCaveat>,
    /// Optional Schema v3 cryptographic pre-solve & result-payload integrity certificate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub integrity: Option<Box<crate::fem::MultiPhysicsIntegrityCertificate>>,
}

impl MultiBodyContactResult {
    pub fn verify_integrity_detailed(&self) -> crate::fem::MultiPhysicsIntegrityReport {
        crate::fem::verify_multibody_contact_result_integrity_detailed(self)
    }

    pub fn verify_integrity(&self) -> bool {
        self.verify_integrity_detailed().valid
    }

    pub fn verify_model_binding(
        &self,
        expected_snapshot: &crate::fem::MultiBodyContactSnapshot,
        expected_config: &crate::fem::MultiBodyContactFemConfig,
    ) -> Result<(), Vec<String>> {
        crate::fem::verify_multibody_contact_result_model_binding(
            self,
            expected_snapshot,
            expected_config,
        )
    }

    /// Pillar 2 verification: strict convergence, physical static equilibrium (`<= 1%`, rejecting
    /// unconstrained runaway slip/separation), no-tension unilateral contact, Coulomb cone bound
    /// (`|Ft| <= mu * Fn`), and non-negative elastic strain energy.
    pub fn verify_numerical_invariants(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if !self.converged {
            errs.push("Multi-body contact solver did not converge.".into());
        }
        if self.dof_count == 0 || self.total_candidate_pairs == 0 {
            errs.push("Multi-body contact result has zero DOFs or zero candidate pairs.".into());
        }
        if self.active_contact_pairs + self.open_contact_pairs != self.total_candidate_pairs {
            errs.push(format!(
                "Inconsistent contact pair counts: active ({}) + open ({}) != total ({}).",
                self.active_contact_pairs, self.open_contact_pairs, self.total_candidate_pairs
            ));
        }
        if self.sliding_contact_pairs > self.active_contact_pairs {
            errs.push(format!(
                "sliding_contact_pairs ({}) > active_contact_pairs ({}).",
                self.sliding_contact_pairs, self.active_contact_pairs
            ));
        }
        if !self.equilibrium_error_rel.is_finite()
            || self.equilibrium_error_rel < 0.0
            || self.equilibrium_error_rel > 1e-2
        {
            errs.push(format!(
                "Multi-body contact static equilibrium gate failed: equilibrium_error_rel={} (limit <= 1e-2; rejects unconstrained rigid-body slip or floating separation).",
                self.equilibrium_error_rel
            ));
        }
        if !self.solver_residual_rel.is_finite()
            || self.solver_residual_rel < 0.0
            || self.solver_residual_rel > 1e-3
        {
            errs.push(format!(
                "Multi-body contact nonlinear solver residual gate failed: solver_residual_rel={} (limit <= 1e-3).",
                self.solver_residual_rel
            ));
        }
        if !self.max_tension_contact_force_n.is_finite() || self.max_tension_contact_force_n > 1e-9
        {
            errs.push(format!(
                "Unilateral no-tension contact gate violated: max_tension_contact_force_n={:.6e} N > 0.",
                self.max_tension_contact_force_n
            ));
        }
        let coulomb_tol = 1e-4 * self.transmitted_normal_force_n.max(1.0);
        if !self.max_coulomb_violation_n.is_finite()
            || self.max_coulomb_violation_n < 0.0
            || self.max_coulomb_violation_n > coulomb_tol
        {
            errs.push(format!(
                "Coulomb slip cone gate violated: max_coulomb_violation_n={:.6e} N > {:.6e} N.",
                self.max_coulomb_violation_n, coulomb_tol
            ));
        }
        if !self.strain_energy_mj.is_finite() || self.strain_energy_mj < 0.0 {
            errs.push(format!(
                "Invalid contact elastic strain energy: strain_energy_mj={}.",
                self.strain_energy_mj
            ));
        }
        if !self.transmitted_normal_force_n.is_finite()
            || self.transmitted_normal_force_n < 0.0
            || !self.transmitted_tangential_force_n.is_finite()
            || self.transmitted_tangential_force_n < 0.0
            || !self.mean_contact_pressure_mpa.is_finite()
            || self.mean_contact_pressure_mpa < 0.0
            || !self.max_contact_pressure_mpa.is_finite()
            || self.max_contact_pressure_mpa < 0.0
            || !self.max_displacement_mm.is_finite()
            || self.max_displacement_mm < 0.0
            || !self.max_von_mises_mpa.is_finite()
            || self.max_von_mises_mpa < 0.0
        {
            errs.push("Non-finite or negative multi-body contact output metric.".into());
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }
}

/// Helper computing area-lumped tributary interface area (mm^2) of a slave surface node facing
/// `-n_pair` so local nodal contact pressure `p_i = f_n,i / A_trib,i` is physically consistent.
fn slave_node_tributary_area_mm2(
    surf: &BodyExteriorSurface,
    slave_node: usize,
    n_pair: [f64; 3],
) -> f64 {
    let mut area = 0.0_f64;
    if let Some(facets) = surf.incident_facets.get(slave_node) {
        for &(nf, tri_area) in facets {
            if nf[0] * n_pair[0] + nf[1] * n_pair[1] + nf[2] * n_pair[2] < -0.35 {
                area += tri_area / 3.0;
            }
        }
    }
    area
}

/// Solves multi-body contact FEM (`Body A <-> Body B`) using penalty interface springs and
/// Signorini active-set + regularized Coulomb Newton-Raphson iterations with Direct Sparse $LDL^T$.
pub fn solve_multibody_contact_fem(
    input: &MultiBodyContactInput,
) -> Result<MultiBodyContactResult, String> {
    solve_multibody_contact_fem_with_penalty_scale(input, 200.0)
}

/// Solves 2-body contact FEM with an explicit dimensionless penalty stiffness multiplier
/// `penalty_scale` (default `200.0`, must be finite and in `[10.0, 1e6]`).
pub fn solve_multibody_contact_fem_with_penalty_scale(
    input: &MultiBodyContactInput,
    penalty_scale: f64,
) -> Result<MultiBodyContactResult, String> {
    solve_multibody_contact_fem_with_diagnostics(input, penalty_scale).map(|(res, _)| res)
}

/// Solves 2-body contact FEM with explicit `penalty_scale` and returns BOTH the
/// [`MultiBodyContactResult`] and granular [`ContactCoulombDiagnostics`] (stick, near-slip
/// `[0.90, 0.975)`, sliding `>= 0.975`, peak/mean/global Coulomb utilization, max tangential
/// slip, and `ASM-CONTACT-REGULARIZED-MONOTONIC` model-limit caveat).
pub fn solve_multibody_contact_fem_with_diagnostics(
    input: &MultiBodyContactInput,
    penalty_scale: f64,
) -> Result<(MultiBodyContactResult, ContactCoulombDiagnostics), String> {
    if !penalty_scale.is_finite() || !(10.0..=1e6).contains(&penalty_scale) {
        return Err("Contact penalty_scale must be finite and in [10.0, 1e6]".into());
    }
    let na = input.body_a.nodes_mm.len();
    let nb = input.body_b.nodes_mm.len();
    if na < 4 || nb < 4 || input.body_a.tets.is_empty() || input.body_b.tets.is_empty() {
        return Err("Multi-body contact FEM requires valid Tet4 meshes for both bodies".into());
    }
    let n_len = (input.contact_normal_a_to_b[0].powi(2)
        + input.contact_normal_a_to_b[1].powi(2)
        + input.contact_normal_a_to_b[2].powi(2))
    .sqrt();
    if !n_len.is_finite() || n_len < 1e-9 {
        return Err("Contact normal must be finite and non-zero".into());
    }
    if let ContactMode::FrictionalCompressionOnly { friction_mu } = input.contact_mode {
        if !friction_mu.is_finite() || friction_mu < 0.0 {
            return Err("Coulomb friction coefficient friction_mu must be finite and >= 0".into());
        }
    }
    if !input.contact_tolerance_mm.is_finite() || input.contact_tolerance_mm <= 0.0 {
        return Err("Contact tolerance must be finite and positive".into());
    }
    if !input.bolt_pretension_n.is_finite() || input.bolt_pretension_n < 0.0 {
        return Err("Bolt pretension must be finite and >= 0 N".into());
    }
    let nc = [
        input.contact_normal_a_to_b[0] / n_len,
        input.contact_normal_a_to_b[1] / n_len,
        input.contact_normal_a_to_b[2] / n_len,
    ];
    let tol = input.contact_tolerance_mm;
    let tol_sq = tol * tol;

    // 1. Discover closest EXTERIOR node-to-surface (NTS) contact pairs strictly within `contact_tolerance_mm`
    //    (honors exact tolerance without air-gap inflation while pairing non-conforming touching faces cleanly).
    let surf_a = extract_body_exterior_surface(&input.body_a);
    let surf_b = extract_body_exterior_surface(&input.body_b);
    let mut pairs: Vec<NtsContactPair> = Vec::new();
    for (ib, pb) in input.body_b.nodes_mm.iter().enumerate() {
        if !surf_b.is_surface[ib] {
            continue;
        }
        // Only pair exterior nodes on Body B that actually belong to a facet facing Body A (-nc)
        let opposes_nc = surf_b.incident_facets[ib]
            .iter()
            .any(|&(nfb, _)| nfb[0] * nc[0] + nfb[1] * nc[1] + nfb[2] * nc[2] < -0.35);
        if !opposes_nc {
            continue;
        }
        let mut best_d2 = tol_sq;
        let mut best_hit: Option<([usize; 3], [f64; 3], [f64; 3])> = None;
        for tri in &surf_a.triangles {
            if tri.normal[0] * nc[0] + tri.normal[1] * nc[1] + tri.normal[2] * nc[2] <= 0.35 {
                continue;
            }
            if pb[0] < tri.bmin[0] - tol
                || pb[0] > tri.bmax[0] + tol
                || pb[1] < tri.bmin[1] - tol
                || pb[1] > tri.bmax[1] + tol
                || pb[2] < tri.bmin[2] - tol
                || pb[2] > tri.bmax[2] + tol
            {
                continue;
            }
            let pa0 = input.body_a.nodes_mm[tri.verts[0]];
            let pa1 = input.body_a.nodes_mm[tri.verts[1]];
            let pa2 = input.body_a.nodes_mm[tri.verts[2]];
            let (q, w, d2) = closest_point_on_triangle(*pb, pa0, pa1, pa2);
            if d2 <= best_d2 {
                best_d2 = d2;
                best_hit = Some((tri.verts, w, q));
            }
        }
        if let Some((verts, raw_w, q)) = best_hit {
            let weights = clean_barycentric_weights(raw_w);
            let raw_g0 = (pb[0] - q[0]) * nc[0] + (pb[1] - q[1]) * nc[1] + (pb[2] - q[2]) * nc[2];
            let g0 = if raw_g0.abs() < 1e-12 { 0.0 } else { raw_g0 };
            pairs.push(NtsContactPair {
                master_nodes: verts,
                master_weights: weights,
                slave_node: ib,
                n_pair: nc,
                g0,
            });
        }
    }
    if pairs.is_empty() {
        return Err(format!(
            "No mating contact node pairs found within {:.4} mm tolerance",
            tol
        ));
    }

    let total_nodes = na + nb;
    let n_dof = total_nodes * 3;
    let mut fixed_dof_set: HashSet<usize> = HashSet::new();
    for &nid in &input.fixed_nodes_a {
        if nid >= na {
            return Err(format!(
                "Contact Body A fixed node {nid} out of bounds (na={na})"
            ));
        }
        fixed_dof_set.insert(3 * nid);
        fixed_dof_set.insert(3 * nid + 1);
        fixed_dof_set.insert(3 * nid + 2);
    }
    for &(nid, axis) in &input.fixed_dofs_a {
        if nid >= na || axis >= 3 {
            return Err(format!(
                "Contact Body A fixed DOF ({nid}, {axis}) out of bounds"
            ));
        }
        fixed_dof_set.insert(3 * nid + axis);
    }
    for &(nid, axis) in &input.fixed_dofs_b {
        if nid >= nb || axis >= 3 {
            return Err(format!(
                "Contact Body B fixed DOF ({nid}, {axis}) out of bounds"
            ));
        }
        fixed_dof_set.insert(3 * (na + nid) + axis);
    }
    if fixed_dof_set.len() < 6 {
        return Err("Multi-body contact FEM requires at least 6 constrained DOFs".into());
    }

    // 2. Assemble elastic stiffness triplets of Body A + Body B once
    let mut base_triplets: Vec<(usize, usize, f64)> = Vec::new();
    struct ElemInfo {
        dofs: [usize; 12],
        b: [[f64; 12]; 6],
        d_mat: [[f64; 6]; 6],
    }
    let mut all_elems: Vec<ElemInfo> =
        Vec::with_capacity(input.body_a.tets.len() + input.body_b.tets.len());
    let mut max_diag_k = 0.0_f64;

    for (body, node_offset) in [(&input.body_a, 0usize), (&input.body_b, na)] {
        if !body.youngs_modulus_mpa.is_finite()
            || body.youngs_modulus_mpa <= 0.0
            || !body.poissons_ratio.is_finite()
            || body.poissons_ratio <= -0.95
            || body.poissons_ratio >= 0.495
        {
            return Err(format!(
                "Invalid elastic constants (E, nu) on body '{}'",
                body.name
            ));
        }
        let n_body = body.nodes_mm.len();
        let d_mat = isotropic_d_matrix(body.youngs_modulus_mpa, body.poissons_ratio);
        for &tet in &body.tets {
            if tet.iter().any(|&id| id >= n_body) {
                return Err(format!(
                    "Tet4 node index out of bounds on body '{}'",
                    body.name
                ));
            }
            let pts = [
                body.nodes_mm[tet[0]],
                body.nodes_mm[tet[1]],
                body.nodes_mm[tet[2]],
                body.nodes_mm[tet[3]],
            ];
            let (vol, grads) = tet4_vol_and_grads_strict(pts).map_err(|reason| {
                format!(
                    "Invalid Tet4 element {:?} on body '{}' in multi-body contact FEM: {reason}",
                    tet, body.name
                )
            })?;
            let b = tet4_b_matrix(&grads);
            let mut db = [[0.0_f64; 12]; 6];
            for i in 0..6 {
                for j in 0..12 {
                    let mut s = 0.0;
                    for m in 0..6 {
                        s += d_mat[i][m] * b[m][j];
                    }
                    db[i][j] = s;
                }
            }
            let dofs = [
                3 * (node_offset + tet[0]),
                3 * (node_offset + tet[0]) + 1,
                3 * (node_offset + tet[0]) + 2,
                3 * (node_offset + tet[1]),
                3 * (node_offset + tet[1]) + 1,
                3 * (node_offset + tet[1]) + 2,
                3 * (node_offset + tet[2]),
                3 * (node_offset + tet[2]) + 1,
                3 * (node_offset + tet[2]) + 2,
                3 * (node_offset + tet[3]),
                3 * (node_offset + tet[3]) + 1,
                3 * (node_offset + tet[3]) + 2,
            ];
            for i in 0..12 {
                if fixed_dof_set.contains(&dofs[i]) {
                    continue;
                }
                for j in i..12 {
                    if fixed_dof_set.contains(&dofs[j]) {
                        continue;
                    }
                    let mut ke = 0.0;
                    for m in 0..6 {
                        ke += b[m][i] * db[m][j];
                    }
                    ke *= vol;
                    if i == j {
                        max_diag_k = max_diag_k.max(ke);
                    }
                    if ke.abs() > 0.0 {
                        base_triplets.push((dofs[i], dofs[j], ke));
                    }
                }
            }
            all_elems.push(ElemInfo { dofs, b, d_mat });
        }
    }
    for &fd in &fixed_dof_set {
        base_triplets.push((fd, fd, 1.0));
    }
    if all_elems.is_empty() {
        return Err("All Tet4 elements are degenerate in multi-body contact FEM".into());
    }

    // 3. Build external load vector on Body B (+ optional bolt pretension clamping force)
    let mut f_vec = vec![0.0_f64; n_dof];
    for &(nid, f) in &input.nodal_forces_b_n {
        if nid >= nb {
            return Err(format!(
                "Contact Body B force node {nid} out of bounds (nb={nb})"
            ));
        }
        for (axis, &fc) in f.iter().enumerate() {
            if !fc.is_finite() {
                return Err(format!(
                    "Non-finite contact force on Body B node {nid} axis {axis}"
                ));
            }
            let d = 3 * (na + nid) + axis;
            if !fixed_dof_set.contains(&d) {
                f_vec[d] += fc;
            }
        }
    }
    if input.bolt_pretension_n.is_finite() && input.bolt_pretension_n > 0.0 {
        let mut contact_nodes_a: HashSet<usize> = HashSet::new();
        let mut contact_nodes_b: HashSet<usize> = HashSet::new();
        let mut contact_points: Vec<[f64; 3]> = Vec::with_capacity(pairs.len());
        for pair in &pairs {
            contact_nodes_b.insert(pair.slave_node);
            contact_points.push(input.body_b.nodes_mm[pair.slave_node]);
            for k in 0..3 {
                if pair.master_weights[k] > 0.0 {
                    contact_nodes_a.insert(pair.master_nodes[k]);
                }
            }
        }
        apply_outer_face_bolt_pretension(
            &mut f_vec,
            &fixed_dof_set,
            &input.body_a,
            &surf_a,
            0,
            &input.body_b,
            &surf_b,
            na,
            &contact_nodes_a,
            &contact_nodes_b,
            &contact_points,
            nc,
            input.bolt_pretension_n,
        )?;
    }

    let k_elastic = SparseSymCsc::try_from_triplets(n_dof, &base_triplets)?;

    // Penalty contact stiffness scaled cleanly relative to elastic diagonal stiffness (avoids ill-conditioning)
    let k_pen = (max_diag_k * penalty_scale).max(1e6);
    let k_stab = (max_diag_k * 1e-6).max(1e-2);
    const EPS_T_MM: f64 = 1e-4;
    let is_bonded = matches!(input.contact_mode, ContactMode::Bonded);
    let mu = match input.contact_mode {
        ContactMode::FrictionalCompressionOnly { friction_mu } => friction_mu.clamp(0.0, 2.0),
        _ => 0.0,
    };
    let mut active = vec![false; pairs.len()];
    let mut sliding = vec![false; pairs.len()];
    let mut u_vec = vec![0.0_f64; n_dof];
    let mut as_iters = 0usize;
    let mut converged = false;

    if is_bonded {
        as_iters = 1;
        let mut triplets = base_triplets.clone();
        let c_bonded = [[k_pen, 0.0, 0.0], [0.0, k_pen, 0.0], [0.0, 0.0, k_pen]];
        for pair in &pairs {
            push_nts_pair_block(&mut triplets, &fixed_dof_set, pair, 0, na, &c_bonded);
        }
        let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
        let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &f_vec)?;
        u_vec = u_sol;
        active.fill(true);
        converged = true;
    } else {
        // Stage 1: Signorini unilateral stick predictor honoring initial signed gap g0.
        let mut max_press_fit_force = 0.0_f64;
        for (pi, pair) in pairs.iter().enumerate() {
            if pair.g0 < 0.0 {
                active[pi] = true;
                max_press_fit_force = max_press_fit_force.max(-k_pen * pair.g0);
            }
        }
        for _pred_it in 0..8 {
            let mut triplets = base_triplets.clone();
            let mut rhs = f_vec.clone();
            for (pi, pair) in pairs.iter().enumerate() {
                let (kn, kt) = if active[pi] {
                    let kt_s = if mu > 0.0 { k_pen * 0.5 } else { k_stab };
                    (k_pen, kt_s)
                } else {
                    (k_stab, k_stab)
                };
                let mut kc = [[0.0_f64; 3]; 3];
                for r in 0..3 {
                    for c in 0..3 {
                        let nn = nc[r] * nc[c];
                        let delta = if r == c { 1.0 } else { 0.0 };
                        kc[r][c] = kn * nn + kt * (delta - nn);
                    }
                }
                push_nts_pair_block(&mut triplets, &fixed_dof_set, pair, 0, na, &kc);
                if active[pi] && pair.g0.abs() > 0.0 {
                    scatter_nts_gap_rhs(&mut rhs, &fixed_dof_set, pair, 0, na, k_pen);
                }
            }
            let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
            let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
            u_vec = u_sol;
            let mut changed = false;
            for (pi, pair) in pairs.iter().enumerate() {
                let du = nts_pair_du(pair, 0, na, &u_vec);
                let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                let now_active = (pair.g0 + du_n) < 0.0;
                if now_active != active[pi] {
                    active[pi] = now_active;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }

        // Stage 2: Exact Full Newton-Raphson with unilateral Signorini normal penalty
        // p_n = max(0, -k_pen * g) and smooth regularized Coulomb tangential traction
        //   t_f = mu * p_n * u_t / sqrt(||u_t||^2 + eps_t^2)
        // strictly guaranteeing ||t_f|| <= mu * p_n everywhere and zero tension across open gaps.
        let eval_contact_residual = |u: &[f64]| -> (Vec<f64>, f64, Vec<bool>) {
            let mut f_int = k_elastic.matvec(u);
            let mut act_flags = Vec::with_capacity(pairs.len());
            for pair in &pairs {
                let du = nts_pair_du(pair, 0, na, u);
                let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                let g = pair.g0 + du_n;
                let is_act = g < 0.0;
                act_flags.push(is_act);

                let mut fc_on_b = [k_stab * du[0], k_stab * du[1], k_stab * du[2]];
                if is_act {
                    let pn = -k_pen * g;
                    for axis in 0..3 {
                        fc_on_b[axis] -= pn * nc[axis];
                    }
                    if mu > 0.0 {
                        let ut = [
                            du[0] - du_n * nc[0],
                            du[1] - du_n * nc[1],
                            du[2] - du_n * nc[2],
                        ];
                        let r_reg =
                            (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2] + EPS_T_MM * EPS_T_MM)
                                .sqrt();
                        let scale = (mu * pn) / r_reg;
                        for axis in 0..3 {
                            fc_on_b[axis] += scale * ut[axis];
                        }
                    }
                }
                let db = 3 * (na + pair.slave_node);
                for (axis, &fc) in fc_on_b.iter().enumerate() {
                    f_int[db + axis] += fc;
                    for k in 0..3 {
                        let w = pair.master_weights[k];
                        if w > 0.0 {
                            let da = 3 * pair.master_nodes[k];
                            f_int[da + axis] -= w * fc;
                        }
                    }
                }
            }
            let mut res = vec![0.0_f64; n_dof];
            let mut norm_sq = 0.0_f64;
            for d in 0..n_dof {
                if !fixed_dof_set.contains(&d) {
                    let r = f_vec[d] - f_int[d];
                    res[d] = r;
                    norm_sq += r * r;
                }
            }
            (res, norm_sq.sqrt(), act_flags)
        };

        let f_ext_norm = f_vec
            .iter()
            .enumerate()
            .filter(|(d, _)| !fixed_dof_set.contains(d))
            .map(|(_, v)| v * v)
            .sum::<f64>()
            .sqrt();
        let f_ref = f_ext_norm.max(max_press_fit_force).max(1.0);
        let max_nr_iters = if mu > 0.0 { 36 } else { 16 };

        for _it in 0..max_nr_iters {
            as_iters += 1;
            let (rhs, r0, act_cur) = eval_contact_residual(&u_vec);
            active.clone_from(&act_cur);
            if r0 <= 1e-6 * f_ref {
                converged = true;
                break;
            }

            let mut triplets = base_triplets.clone();
            for pair in &pairs {
                let du = nts_pair_du(pair, 0, na, &u_vec);
                let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                let g = pair.g0 + du_n;

                let mut c_blk = [[k_stab, 0.0, 0.0], [0.0, k_stab, 0.0], [0.0, 0.0, k_stab]];
                if g < 0.0 {
                    let pn = -k_pen * g;
                    let ut = [
                        du[0] - du_n * nc[0],
                        du[1] - du_n * nc[1],
                        du[2] - du_n * nc[2],
                    ];
                    let r_reg =
                        (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2] + EPS_T_MM * EPS_T_MM)
                            .sqrt();
                    let inv_r = 1.0 / r_reg;
                    let inv_r3 = inv_r * inv_r * inv_r;
                    for (r, row) in c_blk.iter_mut().enumerate() {
                        for (c, cell) in row.iter_mut().enumerate() {
                            let nn = nc[r] * nc[c];
                            *cell += k_pen * nn;
                            if mu > 0.0 {
                                let p_t = (if r == c { 1.0 } else { 0.0 }) - nn;
                                *cell += mu * pn * (p_t * inv_r - ut[r] * ut[c] * inv_r3);
                            }
                        }
                    }
                }
                push_nts_pair_block(&mut triplets, &fixed_dof_set, pair, 0, na, &c_blk);
            }

            let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
            let (du, _, _) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
            let max_du = du
                .iter()
                .enumerate()
                .filter(|(d, _)| !fixed_dof_set.contains(d))
                .map(|(_, v)| v.abs())
                .fold(0.0_f64, f64::max);
            if max_du <= 1e-11 && r0 <= 1e-4 * f_ref {
                converged = true;
                break;
            }

            let mut alpha = 1.0_f64;
            let mut best_u: Option<(f64, Vec<f64>, Vec<bool>)> = None;
            let mut accepted = false;
            for _ls in 0..10 {
                let mut u_try = u_vec.clone();
                for d in 0..n_dof {
                    if !fixed_dof_set.contains(&d) {
                        u_try[d] += alpha * du[d];
                    }
                }
                let (_, r_try, act_try) = eval_contact_residual(&u_try);
                if r_try.is_finite() {
                    if r_try <= (1.0 - 1e-4 * alpha) * r0 || r_try <= 1e-6 * f_ref {
                        u_vec = u_try;
                        active = act_try;
                        if r_try <= 1e-6 * f_ref {
                            converged = true;
                        }
                        accepted = true;
                        break;
                    }
                    if best_u.as_ref().is_none_or(|(b, _, _)| r_try < *b) {
                        best_u = Some((r_try, u_try, act_try));
                    }
                }
                alpha *= 0.5;
            }
            if converged {
                break;
            }
            if !accepted {
                if let Some((_, u_best, act_best)) = best_u {
                    u_vec = u_best;
                    active = act_best;
                }
            }
        }

        // Populate final active & sliding flags consistently at converged displacement state
        for (pi, pair) in pairs.iter().enumerate() {
            let du = nts_pair_du(pair, 0, na, &u_vec);
            let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
            let g = pair.g0 + du_n;
            active[pi] = g < 0.0;
            if active[pi] && mu > 0.0 {
                let ut = [
                    du[0] - du_n * nc[0],
                    du[1] - du_n * nc[1],
                    du[2] - du_n * nc[2],
                ];
                let ut_mag = (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2]).sqrt();
                let coulomb_saturation = ut_mag / (ut_mag * ut_mag + EPS_T_MM * EPS_T_MM).sqrt();
                // Physical Coulomb yield-cone saturation: classify as sliding only when tangential
                // traction reaches >= 97.5% of the local Coulomb limit `mu * pn` (not at 89.4%).
                sliding[pi] = coulomb_saturation >= CONTACT_COULOMB_SLIDING_THRESHOLD;
            } else {
                sliding[pi] = false;
            }
        }
    }

    // 4. Compute transmitted compressive normal, true 3D vector resultant shear force,
    //    local peak pressure, physical equilibrium (excluding k_stab), Coulomb cone bound,
    //    no-tension invariant, and elastic bulk strain energy.
    let area_est = if input.contact_area_mm2 > 1e-6 {
        input.contact_area_mm2
    } else {
        let mut umin = f64::INFINITY;
        let mut umax = f64::NEG_INFINITY;
        let mut vmin = f64::INFINITY;
        let mut vmax = f64::NEG_INFINITY;
        let (t1, t2) = orthonormal_tangent_basis(nc);
        for pair in &pairs {
            let p = input.body_b.nodes_mm[pair.slave_node];
            let u = p[0] * t1[0] + p[1] * t1[1] + p[2] * t1[2];
            let v = p[0] * t2[0] + p[1] * t2[1] + p[2] * t2[2];
            umin = umin.min(u);
            umax = umax.max(u);
            vmin = vmin.min(v);
            vmax = vmax.max(v);
        }
        ((umax - umin) * (vmax - vmin)).max(1.0)
    };
    let min_trib_floor = (area_est / (pairs.len().max(1) as f64)) * 0.1;

    let mut f_int_phys = k_elastic.matvec(&u_vec);
    let mut f_int_full = f_int_phys.clone();
    let mut transmitted_normal_force_n = 0.0_f64;
    let mut ft_vec_sum = [0.0_f64; 3];
    let mut active_pairs = 0usize;
    let mut stick_pairs = 0usize;
    let mut near_slip_pairs = 0usize;
    let mut sliding_pairs = 0usize;
    let mut max_coulomb_utilization = 0.0_f64;
    let mut sum_coulomb_utilization = 0.0_f64;
    let mut max_tangential_slip_mm = 0.0_f64;
    let mut max_contact_pressure_mpa = 0.0_f64;
    let mut max_coulomb_violation_n = 0.0_f64;
    let max_tension_contact_force_n = 0.0_f64;
    let mut max_press_fit_ref = 0.0_f64;

    for (pi, pair) in pairs.iter().enumerate() {
        let du = nts_pair_du(pair, 0, na, &u_vec);
        let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
        let ut = [
            du[0] - du_n * nc[0],
            du[1] - du_n * nc[1],
            du[2] - du_n * nc[2],
        ];
        let ut_mag = (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2]).sqrt();
        let mut fc_phys_b = [0.0_f64; 3];
        let mut fc_stab_b = [0.0_f64; 3];
        if is_bonded {
            active_pairs += 1;
            stick_pairs += 1;
            max_tangential_slip_mm = max_tangential_slip_mm.max(ut_mag);
            let fn_comp = (-k_pen * du_n).max(0.0);
            transmitted_normal_force_n += fn_comp;
            let a_trib = slave_node_tributary_area_mm2(&surf_b, pair.slave_node, nc)
                .max(min_trib_floor)
                .max(1e-6);
            max_contact_pressure_mpa = max_contact_pressure_mpa.max(fn_comp / a_trib);
            for axis in 0..3 {
                fc_phys_b[axis] = k_pen * du[axis];
                ft_vec_sum[axis] += k_pen * ut[axis];
            }
        } else {
            if pair.g0 < 0.0 {
                max_press_fit_ref = max_press_fit_ref.max(-k_pen * pair.g0);
            }
            for axis in 0..3 {
                fc_stab_b[axis] = k_stab * du[axis];
            }
            let g = pair.g0 + du_n;
            if g < 0.0 {
                active_pairs += 1;
                max_tangential_slip_mm = max_tangential_slip_mm.max(ut_mag);
                let pn = -k_pen * g;
                transmitted_normal_force_n += pn;
                let a_trib = slave_node_tributary_area_mm2(&surf_b, pair.slave_node, nc)
                    .max(min_trib_floor)
                    .max(1e-6);
                max_contact_pressure_mpa = max_contact_pressure_mpa.max(pn / a_trib);
                for axis in 0..3 {
                    fc_phys_b[axis] -= pn * nc[axis];
                }
                if mu > 0.0 {
                    let r_reg = (ut_mag * ut_mag + EPS_T_MM * EPS_T_MM).sqrt();
                    let scale = (mu * pn) / r_reg;
                    let ft_pair_mag = scale * ut_mag;
                    let util = ut_mag / r_reg;
                    max_coulomb_utilization = max_coulomb_utilization.max(util);
                    sum_coulomb_utilization += util;
                    max_coulomb_violation_n = max_coulomb_violation_n.max(ft_pair_mag - mu * pn);
                    for axis in 0..3 {
                        let ft_c = scale * ut[axis];
                        fc_phys_b[axis] += ft_c;
                        ft_vec_sum[axis] += ft_c;
                    }
                    if sliding[pi] {
                        sliding_pairs += 1;
                    } else if util >= CONTACT_COULOMB_NEAR_SLIP_THRESHOLD {
                        near_slip_pairs += 1;
                    } else {
                        stick_pairs += 1;
                    }
                } else {
                    stick_pairs += 1;
                }
            }
        }
        let db = 3 * (na + pair.slave_node);
        for axis in 0..3 {
            let fp = fc_phys_b[axis];
            let ff = fp + fc_stab_b[axis];
            f_int_phys[db + axis] += fp;
            f_int_full[db + axis] += ff;
            for k in 0..3 {
                let w = pair.master_weights[k];
                if w > 0.0 {
                    let da = 3 * pair.master_nodes[k];
                    f_int_phys[da + axis] -= w * fp;
                    f_int_full[da + axis] -= w * ff;
                }
            }
        }
    }
    let transmitted_tangential_force_n = (ft_vec_sum[0] * ft_vec_sum[0]
        + ft_vec_sum[1] * ft_vec_sum[1]
        + ft_vec_sum[2] * ft_vec_sum[2])
        .sqrt();
    let open_contact_pairs = pairs.len().saturating_sub(active_pairs);

    let f_ext_norm_final = f_vec
        .iter()
        .enumerate()
        .filter(|(d, _)| !fixed_dof_set.contains(d))
        .map(|(_, v)| v * v)
        .sum::<f64>()
        .sqrt();
    let f_ref_final = f_ext_norm_final.max(max_press_fit_ref).max(1.0);
    let mut res_phys_sq = 0.0_f64;
    let mut res_full_sq = 0.0_f64;
    for d in 0..n_dof {
        if !fixed_dof_set.contains(&d) {
            let rp = f_vec[d] - f_int_phys[d];
            let rf = f_vec[d] - f_int_full[d];
            res_phys_sq += rp * rp;
            res_full_sq += rf * rf;
        }
    }
    let equilibrium_error_rel = res_phys_sq.sqrt() / f_ref_final;
    let solver_residual_rel = res_full_sq.sqrt() / f_ref_final;
    let ku_el = k_elastic.matvec(&u_vec);
    let mut strain_energy_mj = 0.0_f64;
    for d in 0..n_dof {
        if !fixed_dof_set.contains(&d) {
            strain_energy_mj += 0.5 * u_vec[d] * ku_el[d];
        }
    }
    if strain_energy_mj < 0.0 && strain_energy_mj > -1e-12 {
        strain_energy_mj = 0.0;
    }

    let mut max_disp = 0.0_f64;
    for i in 0..total_nodes {
        let mag =
            (u_vec[3 * i].powi(2) + u_vec[3 * i + 1].powi(2) + u_vec[3 * i + 2].powi(2)).sqrt();
        max_disp = max_disp.max(mag);
    }
    let mut max_vm = 0.0_f64;
    for el in &all_elems {
        let mut eps = [0.0_f64; 6];
        for i in 0..6 {
            let mut s = 0.0;
            for j in 0..12 {
                s += el.b[i][j] * u_vec[el.dofs[j]];
            }
            eps[i] = s;
        }
        let mut sig = [0.0_f64; 6];
        for i in 0..6 {
            let mut s = 0.0;
            for j in 0..6 {
                s += el.d_mat[i][j] * eps[j];
            }
            sig[i] = s;
        }
        let d01 = sig[0] - sig[1];
        let d12 = sig[1] - sig[2];
        let d20 = sig[2] - sig[0];
        let vm = (0.5
            * (d01 * d01
                + d12 * d12
                + d20 * d20
                + 6.0 * (sig[3] * sig[3] + sig[4] * sig[4] + sig[5] * sig[5])))
            .sqrt();
        max_vm = max_vm.max(vm);
    }

    let mean_coulomb_utilization = if active_pairs > 0 && mu > 0.0 {
        sum_coulomb_utilization / (active_pairs as f64)
    } else {
        0.0
    };
    let global_coulomb_utilization = if mu > 0.0 && transmitted_normal_force_n > 1e-12 {
        transmitted_tangential_force_n / (mu * transmitted_normal_force_n)
    } else {
        0.0
    };
    let result_caveats = single_shot_result_caveats(is_bonded, mu, EPS_T_MM);
    let diagnostics = ContactCoulombDiagnostics {
        formulation: if !is_bonded && mu > 0.0 {
            ContactFrictionFormulation::RegularizedMonotonicReversible {
                eps_t_mm: EPS_T_MM,
                near_slip_threshold: CONTACT_COULOMB_NEAR_SLIP_THRESHOLD,
                sliding_threshold: CONTACT_COULOMB_SLIDING_THRESHOLD,
            }
        } else {
            ContactFrictionFormulation::NoCoulombFriction
        },
        total_candidate_pairs: pairs.len(),
        active_pairs,
        open_pairs: open_contact_pairs,
        stick_pairs,
        near_slip_pairs,
        sliding_pairs,
        max_coulomb_utilization,
        mean_coulomb_utilization,
        global_coulomb_utilization,
        max_tangential_slip_mm,
        max_plastic_slip_mm: 0.0,
        max_cumulative_plastic_slip_path_mm: 0.0,
        max_stick_origin_shift_mm: 0.0,
        step_frictional_dissipation_mj: 0.0,
        cumulative_frictional_dissipation_mj: 0.0,
        assumption_caveats: if is_bonded {
            Vec::new()
        } else {
            regularized_monotonic_caveats(mu, EPS_T_MM)
        },
    };

    Ok((
        MultiBodyContactResult {
            total_candidate_pairs: pairs.len(),
            active_contact_pairs: active_pairs,
            active_set_iterations: as_iters,
            converged,
            transmitted_normal_force_n,
            transmitted_tangential_force_n,
            sliding_contact_pairs: sliding_pairs,
            mean_contact_pressure_mpa: transmitted_normal_force_n / area_est,
            max_displacement_mm: max_disp,
            max_von_mises_mpa: max_vm,
            dof_count: n_dof,
            open_contact_pairs,
            max_contact_pressure_mpa,
            equilibrium_error_rel,
            solver_residual_rel,
            max_coulomb_violation_n,
            max_tension_contact_force_n,
            strain_energy_mj,
            contact_history_model: CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED.to_string(),
            path_history_supported: false,
            contact_model_caveats: result_caveats,
            integrity: None,
        },
        diagnostics,
    ))
}

/// Solves path-dependent multi-step 2-body contact FEM using **exact incremental elastic-plastic
/// Coulomb return-mapping** (`f_t^trial = k_t * P_t (u_t - u_ref)`, exact yield criterion
/// `||f_t^trial|| > mu * p_n`, zero arbitrary `0.975` saturation threshold) with cleanly separated
/// per-pair state across loading, partial/full unloading, gap-open liftoff, open-gap tangential
/// translation, traction-free recontact, and reverse shear.
///
/// # State Variable Separation (`u_ref != u_p_fric`)
/// - `tangential_stick_origin_mm` (`u_ref`): spring reference origin for traction-free recontact;
///   reset to `u_t` while the gap is open (`g >= 0`) and advanced by `+Delta u_p` during
///   closed-contact Coulomb slip. NEVER reported as plastic slip.
/// - `plastic_slip_vec_mm` (`u_p_fric`): vectorial cumulative **true frictional plastic slip**,
///   advanced ONLY by physical Coulomb return-mapping increments `Delta u_p` while in closed
///   compressive contact (`g < 0`, `p_n > 0`, `||f_t^trial|| > mu * p_n`). Strictly unchanged
///   (`Delta u_p = 0`) when the gap is open.
/// - `cumulative_plastic_slip_path_mm` (`sum ||Delta u_p||`) & `cumulative_frictional_dissipation_mj`:
///   non-decreasing scalar sliding path and frictional work (`sum f_t . Delta u_p >= 0`), strictly
///   `0` during open-gap travel.
///
/// # Numerical Formulation & Honest Scope Boundaries
/// - **SPD Tangent Approximation:** The Newton tangent matrix uses a symmetric positive-definite
///   approximation omitting the unsymmetric normal-tangential Jacobian coupling `-mu * k_pen * (t (x) n)`,
///   globalized via secant fallback and backtracking line-search against the exact nonlinear
///   Signorini + Coulomb return-mapping residual `f_ext - f_int(u)`.
/// - **Small-Sliding Kinematics:** Contact pairs are projected once in the reference configuration
///   (no finite-sliding master-facet re-search).
/// - **No 1:1 Internal-Variable Equivalence:** Internal solver states (`u_ref`, `u_p_fric`) are
///   internal algorithmic state variables and are NOT equated 1:1 with CalculiX internal slip
///   variables; cross-verification compares physical observables (reactions, displacements, gap
///   clearance, contact status, and work balance).
pub fn solve_multibody_contact_fem_incremental(
    input: &MultiBodyContactInput,
    steps: &[ContactLoadStep],
    penalty_scale: f64,
) -> Result<IncrementalMultiBodyContactResult, String> {
    if steps.is_empty() {
        return Err("Incremental contact solve requires at least one ContactLoadStep".into());
    }
    if !penalty_scale.is_finite() || !(10.0..=1e6).contains(&penalty_scale) {
        return Err("Contact penalty_scale must be finite and in [10.0, 1e6]".into());
    }
    let na = input.body_a.nodes_mm.len();
    let nb = input.body_b.nodes_mm.len();
    if na < 4 || nb < 4 || input.body_a.tets.is_empty() || input.body_b.tets.is_empty() {
        return Err("Incremental contact FEM requires valid Tet4 meshes for both bodies".into());
    }
    let n_len = (input.contact_normal_a_to_b[0].powi(2)
        + input.contact_normal_a_to_b[1].powi(2)
        + input.contact_normal_a_to_b[2].powi(2))
    .sqrt();
    if !n_len.is_finite() || n_len < 1e-9 {
        return Err("Contact normal must be finite and non-zero".into());
    }
    if let ContactMode::FrictionalCompressionOnly { friction_mu } = input.contact_mode {
        if !friction_mu.is_finite() || friction_mu < 0.0 {
            return Err("Coulomb friction coefficient friction_mu must be finite and >= 0".into());
        }
    }
    if !input.contact_tolerance_mm.is_finite() || input.contact_tolerance_mm <= 0.0 {
        return Err("Contact tolerance must be finite and positive".into());
    }
    let nc = [
        input.contact_normal_a_to_b[0] / n_len,
        input.contact_normal_a_to_b[1] / n_len,
        input.contact_normal_a_to_b[2] / n_len,
    ];
    let tol = input.contact_tolerance_mm;
    let tol_sq = tol * tol;

    let surf_a = extract_body_exterior_surface(&input.body_a);
    let surf_b = extract_body_exterior_surface(&input.body_b);
    let mut pairs: Vec<NtsContactPair> = Vec::new();
    for (ib, pb) in input.body_b.nodes_mm.iter().enumerate() {
        if !surf_b.is_surface[ib] {
            continue;
        }
        let opposes_nc = surf_b.incident_facets[ib]
            .iter()
            .any(|&(nfb, _)| nfb[0] * nc[0] + nfb[1] * nc[1] + nfb[2] * nc[2] < -0.35);
        if !opposes_nc {
            continue;
        }
        let mut best_d2 = tol_sq;
        let mut best_hit: Option<([usize; 3], [f64; 3], [f64; 3])> = None;
        for tri in &surf_a.triangles {
            if tri.normal[0] * nc[0] + tri.normal[1] * nc[1] + tri.normal[2] * nc[2] <= 0.35 {
                continue;
            }
            if pb[0] < tri.bmin[0] - tol
                || pb[0] > tri.bmax[0] + tol
                || pb[1] < tri.bmin[1] - tol
                || pb[1] > tri.bmax[1] + tol
                || pb[2] < tri.bmin[2] - tol
                || pb[2] > tri.bmax[2] + tol
            {
                continue;
            }
            let pa0 = input.body_a.nodes_mm[tri.verts[0]];
            let pa1 = input.body_a.nodes_mm[tri.verts[1]];
            let pa2 = input.body_a.nodes_mm[tri.verts[2]];
            let (q, w, d2) = closest_point_on_triangle(*pb, pa0, pa1, pa2);
            if d2 <= best_d2 {
                best_d2 = d2;
                best_hit = Some((tri.verts, w, q));
            }
        }
        if let Some((verts, raw_w, q)) = best_hit {
            let weights = clean_barycentric_weights(raw_w);
            let raw_g0 = (pb[0] - q[0]) * nc[0] + (pb[1] - q[1]) * nc[1] + (pb[2] - q[2]) * nc[2];
            let g0 = if raw_g0.abs() < 1e-12 { 0.0 } else { raw_g0 };
            pairs.push(NtsContactPair {
                master_nodes: verts,
                master_weights: weights,
                slave_node: ib,
                n_pair: nc,
                g0,
            });
        }
    }
    if pairs.is_empty() {
        return Err(format!(
            "No mating contact node pairs found within {:.4} mm tolerance",
            tol
        ));
    }

    let total_nodes = na + nb;
    let n_dof = total_nodes * 3;
    let mut fixed_dof_set: HashSet<usize> = HashSet::new();
    for &nid in &input.fixed_nodes_a {
        if nid >= na {
            return Err(format!(
                "Contact Body A fixed node {nid} out of bounds (na={na})"
            ));
        }
        fixed_dof_set.insert(3 * nid);
        fixed_dof_set.insert(3 * nid + 1);
        fixed_dof_set.insert(3 * nid + 2);
    }
    for &(nid, axis) in &input.fixed_dofs_a {
        if nid >= na || axis >= 3 {
            return Err(format!(
                "Contact Body A fixed DOF ({nid}, {axis}) out of bounds"
            ));
        }
        fixed_dof_set.insert(3 * nid + axis);
    }
    for &(nid, axis) in &input.fixed_dofs_b {
        if nid >= nb || axis >= 3 {
            return Err(format!(
                "Contact Body B fixed DOF ({nid}, {axis}) out of bounds"
            ));
        }
        fixed_dof_set.insert(3 * (na + nid) + axis);
    }
    if fixed_dof_set.len() < 6 {
        return Err("Incremental contact FEM requires at least 6 constrained DOFs".into());
    }

    struct ElemInfo {
        dofs: [usize; 12],
        b: [[f64; 12]; 6],
        d_mat: [[f64; 6]; 6],
    }
    let mut base_triplets: Vec<(usize, usize, f64)> = Vec::new();
    let mut all_elems: Vec<ElemInfo> =
        Vec::with_capacity(input.body_a.tets.len() + input.body_b.tets.len());
    let mut max_diag_k = 0.0_f64;

    for (body, node_offset) in [(&input.body_a, 0usize), (&input.body_b, na)] {
        if !body.youngs_modulus_mpa.is_finite()
            || body.youngs_modulus_mpa <= 0.0
            || !body.poissons_ratio.is_finite()
            || body.poissons_ratio <= -0.95
            || body.poissons_ratio >= 0.495
        {
            return Err(format!(
                "Invalid elastic constants (E, nu) on body '{}'",
                body.name
            ));
        }
        let n_body = body.nodes_mm.len();
        let d_mat = isotropic_d_matrix(body.youngs_modulus_mpa, body.poissons_ratio);
        for &tet in &body.tets {
            if tet.iter().any(|&id| id >= n_body) {
                return Err(format!(
                    "Tet4 node index out of bounds on body '{}'",
                    body.name
                ));
            }
            let pts = [
                body.nodes_mm[tet[0]],
                body.nodes_mm[tet[1]],
                body.nodes_mm[tet[2]],
                body.nodes_mm[tet[3]],
            ];
            let (vol, grads) = tet4_vol_and_grads_strict(pts).map_err(|reason| {
                format!(
                    "Invalid Tet4 element {:?} on body '{}' in incremental contact FEM: {reason}",
                    tet, body.name
                )
            })?;
            let b = tet4_b_matrix(&grads);
            let mut db = [[0.0_f64; 12]; 6];
            for i in 0..6 {
                for j in 0..12 {
                    let mut s = 0.0;
                    for m in 0..6 {
                        s += d_mat[i][m] * b[m][j];
                    }
                    db[i][j] = s;
                }
            }
            let dofs = [
                3 * (node_offset + tet[0]),
                3 * (node_offset + tet[0]) + 1,
                3 * (node_offset + tet[0]) + 2,
                3 * (node_offset + tet[1]),
                3 * (node_offset + tet[1]) + 1,
                3 * (node_offset + tet[1]) + 2,
                3 * (node_offset + tet[2]),
                3 * (node_offset + tet[2]) + 1,
                3 * (node_offset + tet[2]) + 2,
                3 * (node_offset + tet[3]),
                3 * (node_offset + tet[3]) + 1,
                3 * (node_offset + tet[3]) + 2,
            ];
            for i in 0..12 {
                if fixed_dof_set.contains(&dofs[i]) {
                    continue;
                }
                for j in i..12 {
                    if fixed_dof_set.contains(&dofs[j]) {
                        continue;
                    }
                    let mut ke = 0.0;
                    for m in 0..6 {
                        ke += b[m][i] * db[m][j];
                    }
                    ke *= vol;
                    if i == j {
                        max_diag_k = max_diag_k.max(ke);
                    }
                    if ke.abs() > 0.0 {
                        base_triplets.push((dofs[i], dofs[j], ke));
                    }
                }
            }
            all_elems.push(ElemInfo { dofs, b, d_mat });
        }
    }
    for &fd in &fixed_dof_set {
        base_triplets.push((fd, fd, 1.0));
    }
    let k_elastic = SparseSymCsc::try_from_triplets(n_dof, &base_triplets)?;

    let k_pen = (max_diag_k * penalty_scale).max(1e6);
    let k_t = 0.5 * k_pen;
    let k_stab = (max_diag_k * 1e-6).max(1e-2);
    let is_bonded = matches!(input.contact_mode, ContactMode::Bonded);
    let mu = match input.contact_mode {
        ContactMode::FrictionalCompressionOnly { friction_mu } => friction_mu.clamp(0.0, 2.0),
        _ => 0.0,
    };

    let area_est = if input.contact_area_mm2 > 1e-6 {
        input.contact_area_mm2
    } else {
        let mut umin = f64::INFINITY;
        let mut umax = f64::NEG_INFINITY;
        let mut vmin = f64::INFINITY;
        let mut vmax = f64::NEG_INFINITY;
        let (t1, t2) = orthonormal_tangent_basis(nc);
        for pair in &pairs {
            let p = input.body_b.nodes_mm[pair.slave_node];
            let u = p[0] * t1[0] + p[1] * t1[1] + p[2] * t1[2];
            let v = p[0] * t2[0] + p[1] * t2[1] + p[2] * t2[2];
            umin = umin.min(u);
            umax = umax.max(u);
            vmin = vmin.min(v);
            vmax = vmax.max(v);
        }
        ((umax - umin) * (vmax - vmin)).max(1.0)
    };
    let min_trib_floor = (area_est / (pairs.len().max(1) as f64)) * 0.1;

    let mut contact_nodes_a: HashSet<usize> = HashSet::new();
    let mut contact_nodes_b: HashSet<usize> = HashSet::new();
    let mut contact_points: Vec<[f64; 3]> = Vec::with_capacity(pairs.len());
    for pair in &pairs {
        contact_nodes_b.insert(pair.slave_node);
        contact_points.push(input.body_b.nodes_mm[pair.slave_node]);
        for k in 0..3 {
            if pair.master_weights[k] > 0.0 {
                contact_nodes_a.insert(pair.master_nodes[k]);
            }
        }
    }

    // Cleanly separated per-pair incremental contact states (all vectors strictly orthogonal to nc):
    // 1. `tangential_stick_origin_mm` (`u_ref`): spring reference origin for traction-free recontact
    //    (reset to `ut` on open gap `g >= 0`, advanced by `+Delta u_p` on closed-contact Coulomb slip).
    // 2. `plastic_slip_vec_mm` (`u_p_fric`): vectorial cumulative TRUE frictional plastic slip
    //    (updated ONLY by closed-contact Coulomb return-mapping increments `Delta u_p`; strictly
    //    unchanged when gap is open).
    // 3. `cumulative_plastic_slip_path_mm` (`sum ||Delta u_p||`): non-decreasing scalar frictional
    //    sliding path length (strictly unchanged when gap is open).
    let mut tangential_stick_origin_mm: Vec<[f64; 3]> = vec![[0.0; 3]; pairs.len()];
    let mut plastic_slip_vec_mm: Vec<[f64; 3]> = vec![[0.0; 3]; pairs.len()];
    let mut cumulative_plastic_slip_path_mm: Vec<f64> = vec![0.0; pairs.len()];
    let mut prev_step_had_open_pairs = false;
    let mut u_vec = vec![0.0_f64; n_dof];
    let mut cumulative_frictional_dissipation_mj = 0.0_f64;
    let mut step_results: Vec<IncrementalContactStepResult> = Vec::with_capacity(steps.len());
    let mut all_steps_converged = true;
    let inc_caveats = incremental_return_mapping_caveats(is_bonded, mu, k_t);

    for (step_idx, step) in steps.iter().enumerate() {
        if !step.bolt_pretension_n.is_finite() || step.bolt_pretension_n < 0.0 {
            return Err(format!(
                "Incremental contact step {} ('{}') has invalid bolt_pretension_n={}",
                step_idx, step.label, step.bolt_pretension_n
            ));
        }
        let mut f_vec = vec![0.0_f64; n_dof];
        for &(nid, f) in &step.nodal_forces_n {
            if nid >= nb {
                return Err(format!(
                    "Incremental contact step {} force node {nid} out of bounds (nb={nb})",
                    step_idx
                ));
            }
            for (axis, &fc) in f.iter().enumerate() {
                if !fc.is_finite() {
                    return Err(format!(
                        "Non-finite incremental contact force on step {} node {nid} axis {axis}",
                        step_idx
                    ));
                }
                let d = 3 * (na + nid) + axis;
                if !fixed_dof_set.contains(&d) {
                    f_vec[d] += fc;
                }
            }
        }
        if step.bolt_pretension_n > 0.0 {
            apply_outer_face_bolt_pretension(
                &mut f_vec,
                &fixed_dof_set,
                &input.body_a,
                &surf_a,
                0,
                &input.body_b,
                &surf_b,
                na,
                &contact_nodes_a,
                &contact_nodes_b,
                &contact_points,
                nc,
                step.bolt_pretension_n,
            )?;
        }

        let f_ext_norm = f_vec
            .iter()
            .enumerate()
            .filter(|(d, _)| !fixed_dof_set.contains(d))
            .map(|(_, v)| v * v)
            .sum::<f64>()
            .sqrt();
        let max_press_fit_force = pairs
            .iter()
            .filter(|p| p.g0 < 0.0)
            .map(|p| -k_pen * p.g0)
            .fold(0.0_f64, f64::max);
        let f_ref = f_ext_norm.max(max_press_fit_force).max(1.0);

        let u_step_start = u_vec.clone();
        let mut as_iters = 0usize;
        let mut step_converged = false;

        if is_bonded {
            as_iters = 1;
            let mut triplets = base_triplets.clone();
            let c_bonded = [[k_pen, 0.0, 0.0], [0.0, k_pen, 0.0], [0.0, 0.0, k_pen]];
            for pair in &pairs {
                push_nts_pair_block(&mut triplets, &fixed_dof_set, pair, 0, na, &c_bonded);
            }
            let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
            let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &f_vec)?;
            u_vec = u_sol;
            step_converged = true;
        } else {
            // Exact incremental return-mapping residual evaluator at fixed tangential_stick_origin_mm (u_ref)
            let eval_rm_residual = |u: &[f64]| -> (Vec<f64>, f64) {
                let mut f_int = k_elastic.matvec(u);
                for (pi, pair) in pairs.iter().enumerate() {
                    let du = nts_pair_du(pair, 0, na, u);
                    let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                    let g = pair.g0 + du_n;
                    let mut fc_on_b = [k_stab * du[0], k_stab * du[1], k_stab * du[2]];
                    if g < 0.0 {
                        let pn = -k_pen * g;
                        for axis in 0..3 {
                            fc_on_b[axis] -= pn * nc[axis];
                        }
                        if mu > 0.0 {
                            let ut = [
                                du[0] - du_n * nc[0],
                                du[1] - du_n * nc[1],
                                du[2] - du_n * nc[2],
                            ];
                            let u_ref = tangential_stick_origin_mm[pi];
                            let raw_e = [ut[0] - u_ref[0], ut[1] - u_ref[1], ut[2] - u_ref[2]];
                            let en = raw_e[0] * nc[0] + raw_e[1] * nc[1] + raw_e[2] * nc[2];
                            let e_tr = [
                                raw_e[0] - en * nc[0],
                                raw_e[1] - en * nc[1],
                                raw_e[2] - en * nc[2],
                            ];
                            let f_tr = [k_t * e_tr[0], k_t * e_tr[1], k_t * e_tr[2]];
                            let f_tr_mag =
                                (f_tr[0] * f_tr[0] + f_tr[1] * f_tr[1] + f_tr[2] * f_tr[2]).sqrt();
                            let lim = mu * pn;
                            if f_tr_mag <= lim {
                                for axis in 0..3 {
                                    fc_on_b[axis] += f_tr[axis];
                                }
                            } else if f_tr_mag > 1e-18 {
                                let scale = lim / f_tr_mag;
                                for axis in 0..3 {
                                    fc_on_b[axis] += scale * f_tr[axis];
                                }
                            }
                        }
                    }
                    let db = 3 * (na + pair.slave_node);
                    for (axis, &fc) in fc_on_b.iter().enumerate() {
                        f_int[db + axis] += fc;
                        for k in 0..3 {
                            let w = pair.master_weights[k];
                            if w > 0.0 {
                                let da = 3 * pair.master_nodes[k];
                                f_int[da + axis] -= w * fc;
                            }
                        }
                    }
                }
                let mut res = vec![0.0_f64; n_dof];
                let mut norm_sq = 0.0_f64;
                for d in 0..n_dof {
                    if !fixed_dof_set.contains(&d) {
                        let r = f_vec[d] - f_int[d];
                        res[d] = r;
                        norm_sq += r * r;
                    }
                }
                (res, norm_sq.sqrt())
            };

            // Warm-start Stage 1 Signorini active-set predictor on initial step OR when reclosing
            // from a previously open contact state (bridges the open->closed stiffness jump cleanly
            // while respecting the committed tangential_stick_origin_mm `u_ref` for traction-free recontact).
            if step_idx == 0 || prev_step_had_open_pairs {
                let (_, r_before_pred) = eval_rm_residual(&u_vec);
                let mut u_pred = u_vec.clone();
                let mut pred_active: Vec<bool> = if step_idx == 0 {
                    pairs.iter().map(|p| p.g0 <= 0.0).collect()
                } else {
                    pairs
                        .iter()
                        .map(|p| {
                            let du = nts_pair_du(p, 0, na, &u_vec);
                            let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                            (p.g0 + du_n) < 0.0
                        })
                        .collect()
                };
                for _pred_it in 0..8 {
                    let mut triplets = base_triplets.clone();
                    let mut rhs = f_vec.clone();
                    for (pi, pair) in pairs.iter().enumerate() {
                        let (kn, kt_p) = if pred_active[pi] {
                            (k_pen, if mu > 0.0 { k_t } else { k_stab })
                        } else {
                            (k_stab, k_stab)
                        };
                        let mut kc = [[0.0_f64; 3]; 3];
                        for r in 0..3 {
                            for c in 0..3 {
                                let nn = nc[r] * nc[c];
                                let delta = if r == c { 1.0 } else { 0.0 };
                                kc[r][c] = kn * nn + kt_p * (delta - nn);
                            }
                        }
                        push_nts_pair_block(&mut triplets, &fixed_dof_set, pair, 0, na, &kc);
                        if pred_active[pi] {
                            if pair.g0.abs() > 0.0 {
                                scatter_nts_gap_rhs(&mut rhs, &fixed_dof_set, pair, 0, na, k_pen);
                            }
                            if mu > 0.0 {
                                scatter_nts_stick_origin_rhs(
                                    &mut rhs,
                                    &fixed_dof_set,
                                    pair,
                                    0,
                                    na,
                                    k_t,
                                    tangential_stick_origin_mm[pi],
                                );
                            }
                        }
                    }
                    let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
                    let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
                    u_pred = u_sol;
                    let mut changed = false;
                    for (pi, pair) in pairs.iter().enumerate() {
                        let du = nts_pair_du(pair, 0, na, &u_pred);
                        let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                        let now_act = (pair.g0 + du_n) < 0.0;
                        if now_act != pred_active[pi] {
                            pred_active[pi] = now_act;
                            changed = true;
                        }
                    }
                    if !changed {
                        break;
                    }
                }
                if step_idx == 0 {
                    u_vec = u_pred;
                } else {
                    let (_, r_after_pred) = eval_rm_residual(&u_pred);
                    if r_after_pred.is_finite() && r_after_pred < r_before_pred {
                        u_vec = u_pred;
                    }
                }
            }

            let mut use_secant_fallback = false;
            for _it in 0..64 {
                as_iters += 1;
                let (rhs, r0) = eval_rm_residual(&u_vec);
                if r0 <= 1e-6 * f_ref {
                    step_converged = true;
                    break;
                }

                let mut triplets = base_triplets.clone();
                for (pi, pair) in pairs.iter().enumerate() {
                    let du = nts_pair_du(pair, 0, na, &u_vec);
                    let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                    let g = pair.g0 + du_n;
                    let mut c_blk = [[k_stab, 0.0, 0.0], [0.0, k_stab, 0.0], [0.0, 0.0, k_stab]];
                    if g < 0.0 {
                        let pn = -k_pen * g;
                        let ut = [
                            du[0] - du_n * nc[0],
                            du[1] - du_n * nc[1],
                            du[2] - du_n * nc[2],
                        ];
                        let u_ref = tangential_stick_origin_mm[pi];
                        let raw_e = [ut[0] - u_ref[0], ut[1] - u_ref[1], ut[2] - u_ref[2]];
                        let en = raw_e[0] * nc[0] + raw_e[1] * nc[1] + raw_e[2] * nc[2];
                        let e_tr = [
                            raw_e[0] - en * nc[0],
                            raw_e[1] - en * nc[1],
                            raw_e[2] - en * nc[2],
                        ];
                        let e_mag =
                            (e_tr[0] * e_tr[0] + e_tr[1] * e_tr[1] + e_tr[2] * e_tr[2]).sqrt();
                        let lim = mu * pn;
                        let in_slip = mu > 0.0 && k_t * e_mag > lim && e_mag > 1e-18;
                        let t_hat = if in_slip {
                            [e_tr[0] / e_mag, e_tr[1] / e_mag, e_tr[2] / e_mag]
                        } else {
                            [0.0; 3]
                        };
                        let k_sec = if in_slip { (lim / e_mag).min(k_t) } else { k_t };
                        for (r, row) in c_blk.iter_mut().enumerate() {
                            for (c, cell) in row.iter_mut().enumerate() {
                                let nn = nc[r] * nc[c];
                                *cell += k_pen * nn;
                                if mu > 0.0 {
                                    let p_t = (if r == c { 1.0 } else { 0.0 }) - nn;
                                    if !in_slip {
                                        *cell += k_t * p_t;
                                    } else if use_secant_fallback {
                                        *cell += k_sec * p_t;
                                    } else {
                                        *cell += k_sec * (p_t - t_hat[r] * t_hat[c]);
                                    }
                                }
                            }
                        }
                    }
                    push_nts_pair_block(&mut triplets, &fixed_dof_set, pair, 0, na, &c_blk);
                }

                let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
                let (du_step, _, _) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
                let max_du = du_step
                    .iter()
                    .enumerate()
                    .filter(|(d, _)| !fixed_dof_set.contains(d))
                    .map(|(_, v)| v.abs())
                    .fold(0.0_f64, f64::max);
                if max_du <= 1e-12 && r0 <= 1e-4 * f_ref {
                    step_converged = true;
                    break;
                }

                let mut alpha = 1.0_f64;
                let mut best_u: Option<(f64, Vec<f64>)> = None;
                let mut accepted = false;
                for _ls in 0..12 {
                    let mut u_try = u_vec.clone();
                    for d in 0..n_dof {
                        if !fixed_dof_set.contains(&d) {
                            u_try[d] += alpha * du_step[d];
                        }
                    }
                    let (_, r_try) = eval_rm_residual(&u_try);
                    if r_try.is_finite() {
                        if r_try <= (1.0 - 1e-4 * alpha) * r0 || r_try <= 1e-6 * f_ref {
                            u_vec = u_try;
                            if r_try <= 1e-6 * f_ref {
                                step_converged = true;
                            }
                            accepted = true;
                            use_secant_fallback = false;
                            break;
                        }
                        if best_u.as_ref().is_none_or(|(b, _)| r_try < *b) {
                            best_u = Some((r_try, u_try));
                        }
                    }
                    alpha *= 0.5;
                }
                if step_converged {
                    break;
                }
                if !accepted {
                    use_secant_fallback = !use_secant_fallback;
                    if let Some((r_best, u_best)) = best_u {
                        if r_best < r0 * 1.05 {
                            u_vec = u_best;
                        }
                    }
                }
            }
        }

        // Evaluate post-solve forces, commit separated stick-origin (`u_ref`) and true frictional
        // plastic slip (`u_p_fric`, `cum_slip_path`) if converged, and compute diagnostics.
        let mut f_int_phys = k_elastic.matvec(&u_vec);
        let mut f_int_full = f_int_phys.clone();
        let mut transmitted_normal_force_n = 0.0_f64;
        let mut ft_vec_sum = [0.0_f64; 3];
        let mut active_pairs = 0usize;
        let mut stick_pairs = 0usize;
        let mut near_slip_pairs = 0usize;
        let mut sliding_pairs = 0usize;
        let mut max_coulomb_utilization = 0.0_f64;
        let mut sum_coulomb_utilization = 0.0_f64;
        let mut max_tangential_slip_mm = 0.0_f64;
        let mut step_frictional_dissipation_mj = 0.0_f64;
        let mut max_contact_pressure_mpa = 0.0_f64;
        let mut max_coulomb_violation_n = 0.0_f64;
        let max_tension_contact_force_n = 0.0_f64;
        let mut u_ref_next = tangential_stick_origin_mm.clone();
        let mut u_p_fric_next = plastic_slip_vec_mm.clone();
        let mut cum_slip_path_next = cumulative_plastic_slip_path_mm.clone();

        for (pi, pair) in pairs.iter().enumerate() {
            let du = nts_pair_du(pair, 0, na, &u_vec);
            let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
            let ut = [
                du[0] - du_n * nc[0],
                du[1] - du_n * nc[1],
                du[2] - du_n * nc[2],
            ];
            let ut_mag = (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2]).sqrt();
            let mut fc_phys_b = [0.0_f64; 3];
            let mut fc_stab_b = [0.0_f64; 3];
            if is_bonded {
                active_pairs += 1;
                stick_pairs += 1;
                max_tangential_slip_mm = max_tangential_slip_mm.max(ut_mag);
                let fn_comp = (-k_pen * du_n).max(0.0);
                transmitted_normal_force_n += fn_comp;
                let a_trib = slave_node_tributary_area_mm2(&surf_b, pair.slave_node, nc)
                    .max(min_trib_floor)
                    .max(1e-6);
                max_contact_pressure_mpa = max_contact_pressure_mpa.max(fn_comp / a_trib);
                for axis in 0..3 {
                    fc_phys_b[axis] = k_pen * du[axis];
                    ft_vec_sum[axis] += k_pen * ut[axis];
                }
            } else {
                for axis in 0..3 {
                    fc_stab_b[axis] = k_stab * du[axis];
                }
                let g = pair.g0 + du_n;
                if g < 0.0 {
                    active_pairs += 1;
                    max_tangential_slip_mm = max_tangential_slip_mm.max(ut_mag);
                    let pn = -k_pen * g;
                    transmitted_normal_force_n += pn;
                    let a_trib = slave_node_tributary_area_mm2(&surf_b, pair.slave_node, nc)
                        .max(min_trib_floor)
                        .max(1e-6);
                    max_contact_pressure_mpa = max_contact_pressure_mpa.max(pn / a_trib);
                    for axis in 0..3 {
                        fc_phys_b[axis] -= pn * nc[axis];
                    }
                    if mu > 0.0 {
                        let u_ref = tangential_stick_origin_mm[pi];
                        let raw_e = [ut[0] - u_ref[0], ut[1] - u_ref[1], ut[2] - u_ref[2]];
                        let en = raw_e[0] * nc[0] + raw_e[1] * nc[1] + raw_e[2] * nc[2];
                        let e_tr = [
                            raw_e[0] - en * nc[0],
                            raw_e[1] - en * nc[1],
                            raw_e[2] - en * nc[2],
                        ];
                        let f_tr = [k_t * e_tr[0], k_t * e_tr[1], k_t * e_tr[2]];
                        let f_tr_mag =
                            (f_tr[0] * f_tr[0] + f_tr[1] * f_tr[1] + f_tr[2] * f_tr[2]).sqrt();
                        let lim = mu * pn;
                        let (ft_vec, pair_slipped, util) = if f_tr_mag <= lim {
                            let u_ratio = if lim > 1e-12 { f_tr_mag / lim } else { 0.0 };
                            (f_tr, false, u_ratio)
                        } else if f_tr_mag > 1e-18 {
                            let t_hat =
                                [f_tr[0] / f_tr_mag, f_tr[1] / f_tr_mag, f_tr[2] / f_tr_mag];
                            let du_p_mag = (f_tr_mag - lim) / k_t;
                            let du_p_vec = [
                                du_p_mag * t_hat[0],
                                du_p_mag * t_hat[1],
                                du_p_mag * t_hat[2],
                            ];
                            u_ref_next[pi] = [
                                u_ref[0] + du_p_vec[0],
                                u_ref[1] + du_p_vec[1],
                                u_ref[2] + du_p_vec[2],
                            ];
                            u_p_fric_next[pi] = [
                                u_p_fric_next[pi][0] + du_p_vec[0],
                                u_p_fric_next[pi][1] + du_p_vec[1],
                                u_p_fric_next[pi][2] + du_p_vec[2],
                            ];
                            cum_slip_path_next[pi] += du_p_mag;
                            step_frictional_dissipation_mj += lim * du_p_mag;
                            ([lim * t_hat[0], lim * t_hat[1], lim * t_hat[2]], true, 1.0)
                        } else {
                            ([0.0; 3], false, 0.0)
                        };
                        let ft_mag =
                            (ft_vec[0] * ft_vec[0] + ft_vec[1] * ft_vec[1] + ft_vec[2] * ft_vec[2])
                                .sqrt();
                        max_coulomb_violation_n = max_coulomb_violation_n.max(ft_mag - lim);
                        max_coulomb_utilization = max_coulomb_utilization.max(util);
                        sum_coulomb_utilization += util;
                        for axis in 0..3 {
                            fc_phys_b[axis] += ft_vec[axis];
                            ft_vec_sum[axis] += ft_vec[axis];
                        }
                        if pair_slipped {
                            sliding_pairs += 1;
                        } else if util >= CONTACT_COULOMB_NEAR_SLIP_THRESHOLD {
                            near_slip_pairs += 1;
                        } else {
                            stick_pairs += 1;
                        }
                    } else {
                        stick_pairs += 1;
                    }
                } else if mu > 0.0 {
                    // Gap opened (g >= 0): shift ONLY the tangential stick-spring reference origin
                    // `u_ref` to current `ut` so subsequent recontact is traction-free.
                    // True frictional plastic slip `u_p_fric` and cumulative sliding path
                    // `cum_slip_path` are strictly unchanged (`Delta u_p = 0`).
                    u_ref_next[pi] = ut;
                }
            }

            let db = 3 * (na + pair.slave_node);
            for axis in 0..3 {
                let fp = fc_phys_b[axis];
                let ff = fp + fc_stab_b[axis];
                f_int_phys[db + axis] += fp;
                f_int_full[db + axis] += ff;
                for k in 0..3 {
                    let w = pair.master_weights[k];
                    if w > 0.0 {
                        let da = 3 * pair.master_nodes[k];
                        f_int_phys[da + axis] -= w * fp;
                        f_int_full[da + axis] -= w * ff;
                    }
                }
            }
        }

        let open_contact_pairs = pairs.len().saturating_sub(active_pairs);
        if step_converged {
            tangential_stick_origin_mm = u_ref_next;
            plastic_slip_vec_mm = u_p_fric_next;
            cumulative_plastic_slip_path_mm = cum_slip_path_next;
            cumulative_frictional_dissipation_mj += step_frictional_dissipation_mj;
            prev_step_had_open_pairs = open_contact_pairs > 0;
        } else {
            all_steps_converged = false;
            step_frictional_dissipation_mj = 0.0;
            u_vec = u_step_start;
        }

        let max_plastic_slip_mm = plastic_slip_vec_mm
            .iter()
            .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
            .fold(0.0_f64, f64::max);
        let max_cumulative_plastic_slip_path_mm = cumulative_plastic_slip_path_mm
            .iter()
            .copied()
            .fold(0.0_f64, f64::max);
        let max_stick_origin_shift_mm = tangential_stick_origin_mm
            .iter()
            .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
            .fold(0.0_f64, f64::max);

        let transmitted_tangential_force_n = (ft_vec_sum[0] * ft_vec_sum[0]
            + ft_vec_sum[1] * ft_vec_sum[1]
            + ft_vec_sum[2] * ft_vec_sum[2])
            .sqrt();

        let mut res_phys_sq = 0.0_f64;
        let mut res_full_sq = 0.0_f64;
        for d in 0..n_dof {
            if !fixed_dof_set.contains(&d) {
                let rp = f_vec[d] - f_int_phys[d];
                let rf = f_vec[d] - f_int_full[d];
                res_phys_sq += rp * rp;
                res_full_sq += rf * rf;
            }
        }
        let equilibrium_error_rel = res_phys_sq.sqrt() / f_ref;
        let solver_residual_rel = res_full_sq.sqrt() / f_ref;
        let ku_el = k_elastic.matvec(&u_vec);
        let mut strain_energy_mj = 0.0_f64;
        for d in 0..n_dof {
            if !fixed_dof_set.contains(&d) {
                strain_energy_mj += 0.5 * u_vec[d] * ku_el[d];
            }
        }
        if strain_energy_mj < 0.0 && strain_energy_mj > -1e-12 {
            strain_energy_mj = 0.0;
        }

        let mut displacements_mm = Vec::with_capacity(total_nodes);
        let mut max_disp = 0.0_f64;
        for i in 0..total_nodes {
            let u = [u_vec[3 * i], u_vec[3 * i + 1], u_vec[3 * i + 2]];
            max_disp = max_disp.max((u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt());
            displacements_mm.push(u);
        }
        let mut max_vm = 0.0_f64;
        for el in &all_elems {
            let mut eps = [0.0_f64; 6];
            for i in 0..6 {
                let mut s = 0.0;
                for j in 0..12 {
                    s += el.b[i][j] * u_vec[el.dofs[j]];
                }
                eps[i] = s;
            }
            let mut sig = [0.0_f64; 6];
            for i in 0..6 {
                let mut s = 0.0;
                for j in 0..6 {
                    s += el.d_mat[i][j] * eps[j];
                }
                sig[i] = s;
            }
            let d01 = sig[0] - sig[1];
            let d12 = sig[1] - sig[2];
            let d20 = sig[2] - sig[0];
            let vm = (0.5
                * (d01 * d01
                    + d12 * d12
                    + d20 * d20
                    + 6.0 * (sig[3] * sig[3] + sig[4] * sig[4] + sig[5] * sig[5])))
                .sqrt();
            max_vm = max_vm.max(vm);
        }

        let mean_coulomb_utilization = if active_pairs > 0 && mu > 0.0 {
            sum_coulomb_utilization / (active_pairs as f64)
        } else {
            0.0
        };
        let global_coulomb_utilization = if mu > 0.0 && transmitted_normal_force_n > 1e-12 {
            transmitted_tangential_force_n / (mu * transmitted_normal_force_n)
        } else {
            0.0
        };

        step_results.push(IncrementalContactStepResult {
            step_index: step_idx,
            label: step.label.clone(),
            result: MultiBodyContactResult {
                total_candidate_pairs: pairs.len(),
                active_contact_pairs: active_pairs,
                active_set_iterations: as_iters,
                converged: step_converged,
                transmitted_normal_force_n,
                transmitted_tangential_force_n,
                sliding_contact_pairs: sliding_pairs,
                mean_contact_pressure_mpa: transmitted_normal_force_n / area_est,
                max_displacement_mm: max_disp,
                max_von_mises_mpa: max_vm,
                dof_count: n_dof,
                open_contact_pairs,
                max_contact_pressure_mpa,
                equilibrium_error_rel,
                solver_residual_rel,
                max_coulomb_violation_n,
                max_tension_contact_force_n,
                strain_energy_mj,
                contact_history_model: CONTACT_HISTORY_MODEL_INCREMENTAL_RETURN_MAPPING.to_string(),
                path_history_supported: true,
                contact_model_caveats: inc_caveats.clone(),
                integrity: None,
            },
            diagnostics: ContactCoulombDiagnostics {
                formulation: if !is_bonded && mu > 0.0 {
                    ContactFrictionFormulation::IncrementalCoulombReturnMapping {
                        tangent_penalty_k_t_n_per_mm: k_t,
                    }
                } else {
                    ContactFrictionFormulation::NoCoulombFriction
                },
                total_candidate_pairs: pairs.len(),
                active_pairs,
                open_pairs: open_contact_pairs,
                stick_pairs,
                near_slip_pairs,
                sliding_pairs,
                max_coulomb_utilization,
                mean_coulomb_utilization,
                global_coulomb_utilization,
                max_tangential_slip_mm,
                max_plastic_slip_mm,
                max_cumulative_plastic_slip_path_mm,
                max_stick_origin_shift_mm,
                step_frictional_dissipation_mj,
                cumulative_frictional_dissipation_mj,
                assumption_caveats: inc_caveats.clone(),
            },
            displacements_mm,
            signed_tangential_force_n: ft_vec_sum,
        });
    }

    let max_residual_plastic_slip_mm = plastic_slip_vec_mm
        .iter()
        .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
        .fold(0.0_f64, f64::max);
    let max_cumulative_plastic_slip_path_mm = cumulative_plastic_slip_path_mm
        .iter()
        .copied()
        .fold(0.0_f64, f64::max);
    let max_stick_origin_shift_mm = tangential_stick_origin_mm
        .iter()
        .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
        .fold(0.0_f64, f64::max);

    Ok(IncrementalMultiBodyContactResult {
        steps: step_results,
        all_steps_converged,
        cumulative_frictional_dissipation_mj,
        max_residual_plastic_slip_mm,
        max_cumulative_plastic_slip_path_mm,
        max_stick_origin_shift_mm,
    })
}

// ============================================================================
// 6. FULL N-BODY AUTOMATIC ASSEMBLY CONTACT FEM (WITH COULOMB FRICTION)
// ============================================================================

/// Input for automatic N-body assembly contact FEM across `N >= 2` mating `Tet4` solids.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NBodyContactInput {
    pub bodies: Vec<ContactBodyMesh>,
    pub contact_mode: ContactMode,
    /// Maximum node-to-node search gap (`mm`) for automatic mating interface discovery.
    pub contact_tolerance_mm: f64,
    /// Index into `bodies` of the grounded/clamped body.
    pub fixed_body_index: usize,
    /// Clamped node indices on `bodies[fixed_body_index]`.
    pub fixed_nodes: Vec<usize>,
    /// Optional per-body roller/axis constraints `(body_idx, node_idx, axis)`.
    #[serde(default)]
    pub fixed_dofs: Vec<(usize, usize, usize)>,
    /// Index into `bodies` of the externally loaded body.
    pub loaded_body_index: usize,
    /// Applied external nodal forces `(node_idx, [fx, fy, fz] in N)` on `bodies[loaded_body_index]`.
    pub nodal_forces_n: Vec<(usize, [f64; 3])>,
    /// Optional bolt pretension clamping force (N) applied across discovered contact interfaces.
    #[serde(default)]
    pub bolt_pretension_n: f64,
}

/// Summary of one automatically discovered mating contact interface `(body_a <-> body_b)`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NBodyContactPairSummary {
    pub body_a_index: usize,
    pub body_b_index: usize,
    pub body_a_name: String,
    pub body_b_name: String,
    pub normal_a_to_b: [f64; 3],
    pub candidate_pairs: usize,
    pub active_pairs: usize,
    pub sliding_pairs: usize,
    pub normal_force_n: f64,
    pub tangential_force_n: f64,
}

/// Output of full N-body automatic assembly contact FEM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NBodyContactResult {
    pub body_count: usize,
    pub interface_count: usize,
    pub interfaces: Vec<NBodyContactPairSummary>,
    pub total_active_pairs: usize,
    pub total_sliding_pairs: usize,
    pub total_transmitted_normal_force_n: f64,
    pub total_transmitted_tangential_force_n: f64,
    pub max_displacement_mm: f64,
    pub max_von_mises_mpa: f64,
    pub active_set_iterations: usize,
    pub converged: bool,
    pub dof_count: usize,
    /// Total discovered candidate contact pairs across all interfaces.
    #[serde(default)]
    pub total_candidate_pairs: usize,
    /// Total currently open/separated contact pairs across all interfaces.
    #[serde(default)]
    pub total_open_pairs: usize,
    /// Peak nodal contact pressure across all active interface pairs (MPa).
    #[serde(default)]
    pub max_contact_pressure_mpa: f64,
    /// Physical static equilibrium residual excluding artificial `k_stab` stabilization springs.
    #[serde(default)]
    pub equilibrium_error_rel: f64,
    /// Full nonlinear solver residual including `k_stab`.
    #[serde(default)]
    pub solver_residual_rel: f64,
    /// Maximum Coulomb friction cone excess across all active pairs (N; must be ~0).
    #[serde(default)]
    pub max_coulomb_violation_n: f64,
    /// Maximum artificial tensile normal contact force across compression-only pairs (N; must be 0).
    #[serde(default)]
    pub max_tension_contact_force_n: f64,
    /// Elastic bulk strain energy across all participating assembly bodies (mJ = N*mm).
    #[serde(default)]
    pub strain_energy_mj: f64,
    /// Explicit contact history formulation tag: `"monotonic_single_shot_regularized"` for
    /// single-shot reversible solves or `"incremental_coulomb_return_mapping"` for path-dependent
    /// multi-step incremental return-mapping solves.
    #[serde(default = "default_contact_history_model")]
    pub contact_history_model: String,
    /// `false` for monotonic single-shot solves (reversible under unloading, no retained slip
    /// history); `true` ONLY for incremental multi-step return-mapping solves.
    #[serde(default)]
    pub path_history_supported: bool,
    /// Explicit solver/formulation caveats (monotonic reversibility, SPD tangent without
    /// unsymmetric normal-tangential Jacobian coupling, fixed-pair small-sliding kinematics).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub contact_model_caveats: Vec<ContactAssumptionCaveat>,
    /// Optional Schema v3 cryptographic pre-solve & result-payload integrity certificate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub integrity: Option<Box<crate::fem::MultiPhysicsIntegrityCertificate>>,
}

impl NBodyContactResult {
    pub fn verify_integrity_detailed(&self) -> crate::fem::MultiPhysicsIntegrityReport {
        crate::fem::verify_nbody_contact_result_integrity_detailed(self)
    }

    pub fn verify_integrity(&self) -> bool {
        self.verify_integrity_detailed().valid
    }

    pub fn verify_model_binding(
        &self,
        expected_snapshot: &crate::fem::MultiBodyContactSnapshot,
        expected_config: &crate::fem::MultiBodyContactFemConfig,
    ) -> Result<(), Vec<String>> {
        crate::fem::verify_nbody_contact_result_model_binding(
            self,
            expected_snapshot,
            expected_config,
        )
    }

    /// Pillar 2 verification: strict convergence, physical static equilibrium (`<= 1%`),
    /// no-tension unilateral contact, Coulomb cone bound (`|Ft| <= mu * Fn`), interface-sum
    /// consistency, and non-negative elastic strain energy.
    pub fn verify_numerical_invariants(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if !self.converged {
            errs.push("N-body contact solver did not converge.".into());
        }
        if self.body_count < 2 || self.interface_count == 0 || self.dof_count == 0 {
            errs.push("N-body contact result has insufficient bodies, interfaces, or DOFs.".into());
        }
        if self.interfaces.len() != self.interface_count {
            errs.push(format!(
                "interfaces.len() ({}) != interface_count ({}).",
                self.interfaces.len(),
                self.interface_count
            ));
        }
        if self.total_active_pairs + self.total_open_pairs != self.total_candidate_pairs {
            errs.push(format!(
                "Inconsistent N-body contact pair counts: active ({}) + open ({}) != candidate ({}).",
                self.total_active_pairs, self.total_open_pairs, self.total_candidate_pairs
            ));
        }
        if self.total_sliding_pairs > self.total_active_pairs {
            errs.push(format!(
                "total_sliding_pairs ({}) > total_active_pairs ({}).",
                self.total_sliding_pairs, self.total_active_pairs
            ));
        }
        let mut sum_cand: usize = 0;
        let mut sum_act: usize = 0;
        let mut sum_slp: usize = 0;
        let mut sum_fn: f64 = 0.0;
        let mut sum_ft: f64 = 0.0;
        for (idx, iface) in self.interfaces.iter().enumerate() {
            if iface.normal_a_to_b.iter().any(|c| !c.is_finite()) {
                errs.push(format!(
                    "Interface #{idx} ({} -> {}) has non-finite normal_a_to_b.",
                    iface.body_a_name, iface.body_b_name
                ));
            }
            if !iface.normal_force_n.is_finite() || iface.normal_force_n < 0.0 {
                errs.push(format!(
                    "Interface #{idx} ({} -> {}) has invalid normal_force_n={} (must be finite and >= 0).",
                    iface.body_a_name, iface.body_b_name, iface.normal_force_n
                ));
            }
            if !iface.tangential_force_n.is_finite() || iface.tangential_force_n < 0.0 {
                errs.push(format!(
                    "Interface #{idx} ({} -> {}) has invalid tangential_force_n={} (must be finite and >= 0).",
                    iface.body_a_name, iface.body_b_name, iface.tangential_force_n
                ));
            }
            if iface.active_pairs > iface.candidate_pairs
                || iface.sliding_pairs > iface.active_pairs
            {
                errs.push(format!(
                    "Interface #{idx} ({} -> {}) has inconsistent pair counts (sliding={} > active={} > candidate={}).",
                    iface.body_a_name,
                    iface.body_b_name,
                    iface.sliding_pairs,
                    iface.active_pairs,
                    iface.candidate_pairs
                ));
            }
            sum_cand = sum_cand.saturating_add(iface.candidate_pairs);
            sum_act = sum_act.saturating_add(iface.active_pairs);
            sum_slp = sum_slp.saturating_add(iface.sliding_pairs);
            sum_fn += iface.normal_force_n;
            sum_ft += iface.tangential_force_n;
        }
        if sum_cand != self.total_candidate_pairs
            || sum_act != self.total_active_pairs
            || sum_slp != self.total_sliding_pairs
        {
            errs.push(
                "N-body contact interface pair totals disagree with per-interface sums.".into(),
            );
        }
        if !sum_fn.is_finite()
            || !sum_ft.is_finite()
            || (sum_fn - self.total_transmitted_normal_force_n).abs()
                > 1e-4 * self.total_transmitted_normal_force_n.max(1.0)
            || (sum_ft - self.total_transmitted_tangential_force_n).abs()
                > 1e-4 * self.total_transmitted_tangential_force_n.max(1.0)
        {
            errs.push("N-body contact total forces disagree with per-interface force sums.".into());
        }
        if !self.equilibrium_error_rel.is_finite()
            || self.equilibrium_error_rel < 0.0
            || self.equilibrium_error_rel > 1e-2
        {
            errs.push(format!(
                "N-body contact static equilibrium gate failed: equilibrium_error_rel={} (limit <= 1e-2).",
                self.equilibrium_error_rel
            ));
        }
        if !self.solver_residual_rel.is_finite()
            || self.solver_residual_rel < 0.0
            || self.solver_residual_rel > 1e-3
        {
            errs.push(format!(
                "N-body contact solver residual gate failed: solver_residual_rel={} (limit <= 1e-3).",
                self.solver_residual_rel
            ));
        }
        if !self.max_tension_contact_force_n.is_finite() || self.max_tension_contact_force_n > 1e-9
        {
            errs.push(format!(
                "N-body no-tension contact gate violated: max_tension_contact_force_n={:.6e} N.",
                self.max_tension_contact_force_n
            ));
        }
        let coulomb_tol = 1e-4 * self.total_transmitted_normal_force_n.max(1.0);
        if !self.max_coulomb_violation_n.is_finite()
            || self.max_coulomb_violation_n < 0.0
            || self.max_coulomb_violation_n > coulomb_tol
        {
            errs.push(format!(
                "N-body Coulomb slip cone gate violated: max_coulomb_violation_n={:.6e} N > {:.6e} N.",
                self.max_coulomb_violation_n, coulomb_tol
            ));
        }
        if !self.strain_energy_mj.is_finite() || self.strain_energy_mj < 0.0 {
            errs.push(format!(
                "Invalid N-body contact elastic strain energy: strain_energy_mj={}.",
                self.strain_energy_mj
            ));
        }
        if !self.total_transmitted_normal_force_n.is_finite()
            || self.total_transmitted_normal_force_n < 0.0
            || !self.total_transmitted_tangential_force_n.is_finite()
            || self.total_transmitted_tangential_force_n < 0.0
            || !self.max_contact_pressure_mpa.is_finite()
            || self.max_contact_pressure_mpa < 0.0
            || !self.max_displacement_mm.is_finite()
            || self.max_displacement_mm < 0.0
            || !self.max_von_mises_mpa.is_finite()
            || self.max_von_mises_mpa < 0.0
        {
            errs.push("Non-finite or negative N-body contact output metric.".into());
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }
}

/// Explicit per-interface bolt pretension specification targeting one specific mating pair
/// `(body_a_index, body_b_index)` in an N-body assembly contact solve.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct InterfaceBoltPretension {
    pub body_a_index: usize,
    pub body_b_index: usize,
    pub pretension_n: f64,
}

#[derive(Clone, Copy)]
struct ExteriorTri {
    verts: [usize; 3],
    normal: [f64; 3],
    area: f64,
    bmin: [f64; 3],
    bmax: [f64; 3],
}

struct BodyExteriorSurface {
    is_surface: Vec<bool>,
    /// Per-node incident exterior boundary triangle `(unit_outward_normal, area_mm2)`.
    incident_facets: Vec<Vec<([f64; 3], f64)>>,
    /// All outward-oriented exterior boundary triangles.
    triangles: Vec<ExteriorTri>,
}

fn extract_body_exterior_surface(body: &ContactBodyMesh) -> BodyExteriorSurface {
    let n_nodes = body.nodes_mm.len();
    let mut face_counts: std::collections::HashMap<[usize; 3], ([usize; 3], usize, usize)> =
        std::collections::HashMap::with_capacity(body.tets.len() * 2);
    const TET_FACES: [([usize; 3], usize); 4] = [
        ([0, 1, 2], 3),
        ([0, 1, 3], 2),
        ([0, 2, 3], 1),
        ([1, 2, 3], 0),
    ];
    for &tet in &body.tets {
        if tet.iter().any(|&id| id >= n_nodes) {
            continue;
        }
        for &(f_loc, opp_loc) in &TET_FACES {
            let tri = [tet[f_loc[0]], tet[f_loc[1]], tet[f_loc[2]]];
            let mut key = tri;
            key.sort_unstable();
            let opp = tet[opp_loc];
            face_counts
                .entry(key)
                .and_modify(|e| e.2 += 1)
                .or_insert((tri, opp, 1));
        }
    }
    let mut is_surface = vec![false; n_nodes];
    let mut incident_facets: Vec<Vec<([f64; 3], f64)>> = vec![Vec::new(); n_nodes];
    let mut triangles: Vec<ExteriorTri> = Vec::new();
    for (_key, (tri, opp, count)) in face_counts {
        if count != 1 {
            continue; // strictly exclude shared interior faces!
        }
        let p0 = body.nodes_mm[tri[0]];
        let p1 = body.nodes_mm[tri[1]];
        let p2 = body.nodes_mm[tri[2]];
        let po = body.nodes_mm[opp];
        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
        let mut nf = [
            e1[1] * e2[2] - e1[2] * e2[1],
            e1[2] * e2[0] - e1[0] * e2[2],
            e1[0] * e2[1] - e1[1] * e2[0],
        ];
        let len = (nf[0] * nf[0] + nf[1] * nf[1] + nf[2] * nf[2]).sqrt();
        let e_max_sq = (e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2])
            .max(e2[0] * e2[0] + e2[1] * e2[1] + e2[2] * e2[2]);
        if !len.is_finite() || !e_max_sq.is_finite() || e_max_sq <= 0.0 || len <= 1e-10 * e_max_sq {
            continue;
        }
        let to_opp = [po[0] - p0[0], po[1] - p0[1], po[2] - p0[2]];
        if nf[0] * to_opp[0] + nf[1] * to_opp[1] + nf[2] * to_opp[2] > 0.0 {
            nf = [-nf[0], -nf[1], -nf[2]];
        }
        let unit_nf = [nf[0] / len, nf[1] / len, nf[2] / len];
        let area = 0.5 * len;
        let bmin = [
            p0[0].min(p1[0]).min(p2[0]),
            p0[1].min(p1[1]).min(p2[1]),
            p0[2].min(p1[2]).min(p2[2]),
        ];
        let bmax = [
            p0[0].max(p1[0]).max(p2[0]),
            p0[1].max(p1[1]).max(p2[1]),
            p0[2].max(p1[2]).max(p2[2]),
        ];
        triangles.push(ExteriorTri {
            verts: tri,
            normal: unit_nf,
            area,
            bmin,
            bmax,
        });
        for &vid in &tri {
            is_surface[vid] = true;
            incident_facets[vid].push((unit_nf, area));
        }
    }
    BodyExteriorSurface {
        is_surface,
        incident_facets,
        triangles,
    }
}

fn avg_unit_normal_and_spread(list: &[([f64; 3], f64)]) -> Option<([f64; 3], f64)> {
    let mut s = [0.0_f64; 3];
    for &(n, w) in list {
        s[0] += n[0] * w;
        s[1] += n[1] * w;
        s[2] += n[2] * w;
    }
    let l = (s[0] * s[0] + s[1] * s[1] + s[2] * s[2]).sqrt();
    if !l.is_finite() || l <= 1e-12 {
        return None;
    }
    let u = [s[0] / l, s[1] / l, s[2] / l];
    let mut max_spread = 0.0_f64;
    for &(n, _) in list {
        let dot = (n[0] * u[0] + n[1] * u[1] + n[2] * u[2]).clamp(-1.0, 1.0);
        max_spread = max_spread.max((2.0 * (1.0 - dot)).max(0.0).sqrt());
    }
    Some((u, max_spread))
}

type NtsOpposingNormal = ([f64; 3], [[f64; 3]; 3], [f64; 3], f64);
type BestNtsCandidate = ([usize; 3], [f64; 3], [f64; 3], [[f64; 3]; 3], [f64; 3], f64);

/// Computes the opposing surface normal and curvature spread between master exterior triangle `tri`
/// (with barycentric weights `weights`) on body `bi` and exterior node `nj` on body `bj`.
fn compute_nts_opposing_normal(
    tri: &ExteriorTri,
    weights: [f64; 3],
    surf_i: &BodyExteriorSurface,
    facets_j: &[([f64; 3], f64)],
) -> Option<NtsOpposingNormal> {
    if facets_j.is_empty() {
        return None;
    }
    let mut opp_j: Vec<([f64; 3], f64)> = Vec::new();
    for &(nfb, area_b) in facets_j {
        if tri.normal[0] * nfb[0] + tri.normal[1] * nfb[1] + tri.normal[2] * nfb[2] < -0.35 {
            opp_j.push((nfb, area_b));
        }
    }
    if opp_j.is_empty() {
        return None;
    }
    let (nb, spread_j) = avg_unit_normal_and_spread(&opp_j)?;

    let mut na_verts = [tri.normal; 3];
    let mut na_interp = [0.0_f64; 3];
    let mut spread_i = 0.0_f64;
    for k in 0..3 {
        let w = weights[k];
        if w <= 0.0 {
            continue;
        }
        let opp_k: Vec<([f64; 3], f64)> = surf_i.incident_facets[tri.verts[k]]
            .iter()
            .copied()
            .filter(|&(nfa, _)| nfa[0] * nb[0] + nfa[1] * nb[1] + nfa[2] * nb[2] < -0.35)
            .collect();
        let (na_k, sp_k) = if !opp_k.is_empty() {
            avg_unit_normal_and_spread(&opp_k).unwrap_or((tri.normal, 0.0))
        } else {
            (tri.normal, 0.0)
        };
        na_verts[k] = na_k;
        na_interp[0] += w * na_k[0];
        na_interp[1] += w * na_k[1];
        na_interp[2] += w * na_k[2];
        spread_i = spread_i.max(sp_k);
    }
    let nl =
        (na_interp[0] * na_interp[0] + na_interp[1] * na_interp[1] + na_interp[2] * na_interp[2])
            .sqrt();
    if !nl.is_finite() || nl <= 1e-12 {
        return None;
    }
    let na_q = [na_interp[0] / nl, na_interp[1] / nl, na_interp[2] / nl];
    if na_q[0] * nb[0] + na_q[1] * nb[1] + na_q[2] * nb[2] > -0.25 {
        return None;
    }
    let diff = [na_q[0] - nb[0], na_q[1] - nb[1], na_q[2] - nb[2]];
    let dl = (diff[0] * diff[0] + diff[1] * diff[1] + diff[2] * diff[2]).sqrt();
    if !dl.is_finite() || dl <= 1e-9 {
        return None;
    }
    let n_pair = [diff[0] / dl, diff[1] / dl, diff[2] / dl];
    Some((n_pair, na_verts, nb, spread_i + spread_j))
}

fn body_bbox_and_centroid(nodes: &[[f64; 3]]) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let mut bmin = [f64::INFINITY; 3];
    let mut bmax = [f64::NEG_INFINITY; 3];
    let mut c = [0.0_f64; 3];
    for p in nodes {
        for k in 0..3 {
            bmin[k] = bmin[k].min(p[k]);
            bmax[k] = bmax[k].max(p[k]);
            c[k] += p[k];
        }
    }
    let inv = 1.0 / (nodes.len().max(1) as f64);
    (bmin, bmax, [c[0] * inv, c[1] * inv, c[2] * inv])
}

/// Automatically discovers all mating contact interfaces across `N >= 2` bodies and solves the
/// coupled global Sparse $LDL^T$ contact system (`Bonded`, `FrictionlessCompressionOnly`, or
/// Coulomb `FrictionalCompressionOnly`).
///
/// When `input.bolt_pretension_n > 0`, pretension is bound ONLY to the unambiguous bolted
/// interface (single interface, direct `{fixed_body_index, loaded_body_index}` interface, or
/// unique collinear stack path between `fixed_body_index` and `loaded_body_index`) and applied
/// across outer bearing faces — NEVER blindly applied to unrelated interfaces.
pub fn solve_nbody_contact_fem(input: &NBodyContactInput) -> Result<NBodyContactResult, String> {
    solve_nbody_contact_fem_impl(input, None, 200.0).map(|(res, _)| res)
}

/// Solves N-body assembly contact FEM with explicit per-interface bolt pretension targets.
///
/// Each [`InterfaceBoltPretension`] is bound strictly to its configured `(body_a_index, body_b_index)`
/// interface and applied across outer bearing/clamping faces; `input.bolt_pretension_n` is ignored
/// in favor of the explicit `interface_pretensions` list.
pub fn solve_nbody_contact_fem_with_pretensions(
    input: &NBodyContactInput,
    interface_pretensions: &[InterfaceBoltPretension],
) -> Result<NBodyContactResult, String> {
    solve_nbody_contact_fem_impl(input, Some(interface_pretensions), 200.0).map(|(res, _)| res)
}

/// Solves N-body assembly contact FEM with optional explicit per-interface pretensions and
/// dimensionless penalty stiffness multiplier `penalty_scale` (default `200.0`).
pub fn solve_nbody_contact_fem_with_options(
    input: &NBodyContactInput,
    explicit_pretensions: Option<&[InterfaceBoltPretension]>,
    penalty_scale: f64,
) -> Result<NBodyContactResult, String> {
    solve_nbody_contact_fem_with_diagnostics(input, explicit_pretensions, penalty_scale)
        .map(|(res, _)| res)
}

/// Solves N-body assembly contact FEM and returns BOTH the [`NBodyContactResult`] and granular
/// [`ContactCoulombDiagnostics`] (stick, near-slip `[0.90, 0.975)`, sliding `>= 0.975`, peak/mean/
/// global Coulomb utilization, max tangential slip, and `ASM-CONTACT-REGULARIZED-MONOTONIC` caveat).
pub fn solve_nbody_contact_fem_with_diagnostics(
    input: &NBodyContactInput,
    explicit_pretensions: Option<&[InterfaceBoltPretension]>,
    penalty_scale: f64,
) -> Result<(NBodyContactResult, ContactCoulombDiagnostics), String> {
    solve_nbody_contact_fem_impl(input, explicit_pretensions, penalty_scale)
}

fn solve_nbody_contact_fem_impl(
    input: &NBodyContactInput,
    explicit_pretensions: Option<&[InterfaceBoltPretension]>,
    penalty_scale: f64,
) -> Result<(NBodyContactResult, ContactCoulombDiagnostics), String> {
    if !penalty_scale.is_finite() || !(10.0..=1e6).contains(&penalty_scale) {
        return Err("N-body contact penalty_scale must be finite and in [10.0, 1e6]".into());
    }
    let n_bodies = input.bodies.len();
    if n_bodies < 2 {
        return Err("N-body assembly contact FEM requires at least 2 bodies".into());
    }
    if input.fixed_body_index >= n_bodies || input.loaded_body_index >= n_bodies {
        return Err("fixed_body_index or loaded_body_index out of bounds".into());
    }
    if let ContactMode::FrictionalCompressionOnly { friction_mu } = input.contact_mode {
        if !friction_mu.is_finite() || friction_mu < 0.0 {
            return Err("Coulomb friction coefficient friction_mu must be finite and >= 0".into());
        }
    }
    if !input.contact_tolerance_mm.is_finite() || input.contact_tolerance_mm <= 0.0 {
        return Err("Contact tolerance must be finite and positive".into());
    }

    let mut node_offsets = Vec::with_capacity(n_bodies);
    let mut total_nodes = 0usize;
    let mut bboxes = Vec::with_capacity(n_bodies);
    let mut body_surfaces = Vec::with_capacity(n_bodies);
    for (bi, b) in input.bodies.iter().enumerate() {
        if b.nodes_mm.len() < 4 || b.tets.is_empty() {
            return Err(format!(
                "Body {} ('{}') has an invalid Tet4 mesh",
                bi, b.name
            ));
        }
        if !b.youngs_modulus_mpa.is_finite()
            || b.youngs_modulus_mpa <= 0.0
            || !b.poissons_ratio.is_finite()
            || b.poissons_ratio <= -0.95
            || b.poissons_ratio >= 0.495
        {
            return Err(format!(
                "Body {} ('{}') has invalid elastic constants (E, nu)",
                bi, b.name
            ));
        }
        let nb_nodes = b.nodes_mm.len();
        if b.tets.iter().any(|t| t.iter().any(|&id| id >= nb_nodes)) {
            return Err(format!(
                "Body {} ('{}') has Tet4 node index out of bounds",
                bi, b.name
            ));
        }
        node_offsets.push(total_nodes);
        total_nodes += b.nodes_mm.len();
        bboxes.push(body_bbox_and_centroid(&b.nodes_mm));
        body_surfaces.push(extract_body_exterior_surface(b));
    }

    let tol = input.contact_tolerance_mm;
    let tol_sq = tol * tol;

    struct DiscoveredInterface {
        bi: usize,
        bj: usize,
        normal: [f64; 3],
        pairs: Vec<NtsContactPair>,
    }

    let mut interfaces_raw: Vec<DiscoveredInterface> = Vec::new();
    for bi in 0..n_bodies {
        for bj in (bi + 1)..n_bodies {
            let (min_i, max_i, ci) = bboxes[bi];
            let (min_j, max_j, cj) = bboxes[bj];
            if max_i[0] + tol < min_j[0]
                || max_j[0] + tol < min_i[0]
                || max_i[1] + tol < min_j[1]
                || max_j[1] + tol < min_i[1]
                || max_i[2] + tol < min_j[2]
                || max_j[2] + tol < min_i[2]
            {
                continue;
            }
            let surf_i = &body_surfaces[bi];
            let surf_j = &body_surfaces[bj];
            let mut pairs: Vec<NtsContactPair> = Vec::new();
            let mut sum_n = [0.0_f64; 3];

            for (nj, pj) in input.bodies[bj].nodes_mm.iter().enumerate() {
                if !surf_j.is_surface[nj] {
                    continue;
                }
                let mut best_d2 = tol_sq;
                let mut best_cand: Option<BestNtsCandidate> = None;
                for tri in &surf_i.triangles {
                    if pj[0] < tri.bmin[0] - tol
                        || pj[0] > tri.bmax[0] + tol
                        || pj[1] < tri.bmin[1] - tol
                        || pj[1] > tri.bmax[1] + tol
                        || pj[2] < tri.bmin[2] - tol
                        || pj[2] > tri.bmax[2] + tol
                    {
                        continue;
                    }
                    let pi0 = input.bodies[bi].nodes_mm[tri.verts[0]];
                    let pi1 = input.bodies[bi].nodes_mm[tri.verts[1]];
                    let pi2 = input.bodies[bi].nodes_mm[tri.verts[2]];
                    let (_q, raw_w, d2) = closest_point_on_triangle(*pj, pi0, pi1, pi2);
                    if d2 <= best_d2 {
                        let weights = clean_barycentric_weights(raw_w);
                        if let Some((n_pair, na_verts, nb, spread)) = compute_nts_opposing_normal(
                            tri,
                            weights,
                            surf_i,
                            &surf_j.incident_facets[nj],
                        ) {
                            best_d2 = d2;
                            best_cand = Some((tri.verts, weights, n_pair, na_verts, nb, spread));
                        }
                    }
                }
                if let Some((master_nodes, master_weights, n_pair, na_verts, nb, spread)) =
                    best_cand
                {
                    let xj = *pj;
                    let mut g_i = 0.0_f64;
                    let mut g_j = 0.0_f64;
                    let mut t_off_weighted = 0.0_f64;
                    for k in 0..3 {
                        let w = master_weights[k];
                        if w <= 0.0 {
                            continue;
                        }
                        let xi = input.bodies[bi].nodes_mm[master_nodes[k]];
                        let dx = [xj[0] - xi[0], xj[1] - xi[1], xj[2] - xi[2]];
                        g_i += w
                            * (dx[0] * na_verts[k][0]
                                + dx[1] * na_verts[k][1]
                                + dx[2] * na_verts[k][2]);
                        g_j += w * (-(dx[0] * nb[0] + dx[1] * nb[1] + dx[2] * nb[2]));
                        let g_proj = dx[0] * n_pair[0] + dx[1] * n_pair[1] + dx[2] * n_pair[2];
                        let dt = [
                            dx[0] - g_proj * n_pair[0],
                            dx[1] - g_proj * n_pair[1],
                            dx[2] - g_proj * n_pair[2],
                        ];
                        t_off_weighted +=
                            w * (dt[0] * dt[0] + dt[1] * dt[1] + dt[2] * dt[2]).sqrt();
                    }
                    let g_sym = 0.5 * (g_i + g_j);
                    // Compensate curved-mesh tangential facet chord discretization error (0.0 on flat faces!)
                    let chord_relief = 0.25 * t_off_weighted * spread;
                    let raw_g0 = g_sym + chord_relief;
                    let g0 = if raw_g0.abs() < 1e-12 { 0.0 } else { raw_g0 };
                    sum_n[0] += n_pair[0];
                    sum_n[1] += n_pair[1];
                    sum_n[2] += n_pair[2];
                    pairs.push(NtsContactPair {
                        master_nodes,
                        master_weights,
                        slave_node: nj,
                        n_pair,
                        g0,
                    });
                }
            }
            if !pairs.is_empty() {
                let nl = (sum_n[0] * sum_n[0] + sum_n[1] * sum_n[1] + sum_n[2] * sum_n[2]).sqrt();
                let normal = if nl > 1e-6 {
                    [sum_n[0] / nl, sum_n[1] / nl, sum_n[2] / nl]
                } else {
                    let d = [cj[0] - ci[0], cj[1] - ci[1], cj[2] - ci[2]];
                    let dl = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                    if dl > 1e-9 {
                        [d[0] / dl, d[1] / dl, d[2] / dl]
                    } else {
                        pairs[0].n_pair
                    }
                };
                interfaces_raw.push(DiscoveredInterface {
                    bi,
                    bj,
                    normal,
                    pairs,
                });
            }
        }
    }
    if interfaces_raw.is_empty() {
        return Err(format!(
            "No mating contact interfaces discovered among {} bodies within {:.4} mm tolerance",
            n_bodies, tol
        ));
    }

    let n_dof = total_nodes * 3;
    let mut fixed_dof_set: HashSet<usize> = HashSet::new();
    let fix_off = node_offsets[input.fixed_body_index];
    let fix_n = input.bodies[input.fixed_body_index].nodes_mm.len();
    for &nid in &input.fixed_nodes {
        if nid >= fix_n {
            return Err(format!(
                "N-body contact fixed node {nid} out of bounds (fix_n={fix_n})"
            ));
        }
        fixed_dof_set.insert(3 * (fix_off + nid));
        fixed_dof_set.insert(3 * (fix_off + nid) + 1);
        fixed_dof_set.insert(3 * (fix_off + nid) + 2);
    }
    for &(bi, nid, axis) in &input.fixed_dofs {
        if bi >= n_bodies || nid >= input.bodies[bi].nodes_mm.len() || axis >= 3 {
            return Err(format!(
                "N-body contact fixed DOF ({bi}, {nid}, {axis}) out of bounds"
            ));
        }
        fixed_dof_set.insert(3 * (node_offsets[bi] + nid) + axis);
    }
    if fixed_dof_set.len() < 6 {
        return Err("N-body contact FEM requires at least 6 constrained DOFs".into());
    }
    if !input.bolt_pretension_n.is_finite() || input.bolt_pretension_n < 0.0 {
        return Err("N-body contact bolt_pretension_n must be finite and >= 0 N".into());
    }

    struct ElemInfo {
        dofs: [usize; 12],
        b: [[f64; 12]; 6],
        d_mat: [[f64; 6]; 6],
    }
    let mut base_triplets: Vec<(usize, usize, f64)> = Vec::new();
    let mut all_elems: Vec<ElemInfo> = Vec::new();
    let mut max_diag_k = 0.0_f64;

    for (bi, body) in input.bodies.iter().enumerate() {
        let off = node_offsets[bi];
        let d_mat = isotropic_d_matrix(body.youngs_modulus_mpa, body.poissons_ratio);
        for &tet in &body.tets {
            let pts = [
                body.nodes_mm[tet[0]],
                body.nodes_mm[tet[1]],
                body.nodes_mm[tet[2]],
                body.nodes_mm[tet[3]],
            ];
            let (vol, grads) = tet4_vol_and_grads_strict(pts).map_err(|reason| {
                format!(
                    "Invalid Tet4 element {:?} on body {} ('{}') in N-body contact FEM: {reason}",
                    tet, bi, body.name
                )
            })?;
            let b = tet4_b_matrix(&grads);
            let mut db = [[0.0_f64; 12]; 6];
            for i in 0..6 {
                for j in 0..12 {
                    let mut s = 0.0;
                    for m in 0..6 {
                        s += d_mat[i][m] * b[m][j];
                    }
                    db[i][j] = s;
                }
            }
            let dofs = [
                3 * (off + tet[0]),
                3 * (off + tet[0]) + 1,
                3 * (off + tet[0]) + 2,
                3 * (off + tet[1]),
                3 * (off + tet[1]) + 1,
                3 * (off + tet[1]) + 2,
                3 * (off + tet[2]),
                3 * (off + tet[2]) + 1,
                3 * (off + tet[2]) + 2,
                3 * (off + tet[3]),
                3 * (off + tet[3]) + 1,
                3 * (off + tet[3]) + 2,
            ];
            for i in 0..12 {
                if fixed_dof_set.contains(&dofs[i]) {
                    continue;
                }
                for j in i..12 {
                    if fixed_dof_set.contains(&dofs[j]) {
                        continue;
                    }
                    let mut ke = 0.0;
                    for m in 0..6 {
                        ke += b[m][i] * db[m][j];
                    }
                    ke *= vol;
                    if i == j {
                        max_diag_k = max_diag_k.max(ke);
                    }
                    if ke.abs() > 0.0 {
                        let (lo, hi) = if dofs[i] <= dofs[j] {
                            (dofs[i], dofs[j])
                        } else {
                            (dofs[j], dofs[i])
                        };
                        base_triplets.push((lo, hi, ke));
                    }
                }
            }
            all_elems.push(ElemInfo { dofs, b, d_mat });
        }
    }
    for &fd in &fixed_dof_set {
        base_triplets.push((fd, fd, 1.0));
    }
    if all_elems.is_empty() {
        return Err("All Tet4 elements are degenerate in N-body contact FEM".into());
    }
    let k_elastic = SparseSymCsc::try_from_triplets(n_dof, &base_triplets)?;

    let mut f_vec = vec![0.0_f64; n_dof];
    let load_off = node_offsets[input.loaded_body_index];
    let load_n = input.bodies[input.loaded_body_index].nodes_mm.len();
    for &(nid, f) in &input.nodal_forces_n {
        if nid >= load_n {
            return Err(format!(
                "N-body contact force node {nid} out of bounds (load_n={load_n})"
            ));
        }
        for (axis, &fc) in f.iter().enumerate() {
            if !fc.is_finite() {
                return Err(format!(
                    "Non-finite N-body contact force on node {nid} axis {axis}"
                ));
            }
            let d = 3 * (load_off + nid) + axis;
            if !fixed_dof_set.contains(&d) {
                f_vec[d] += fc;
            }
        }
    }
    let apply_interface_pretension =
        |f_vec: &mut [f64], iface: &DiscoveredInterface, pretension_n: f64| -> Result<(), String> {
            let mut contact_nodes_a: HashSet<usize> = HashSet::new();
            let mut contact_nodes_b: HashSet<usize> = HashSet::new();
            let mut contact_points: Vec<[f64; 3]> = Vec::with_capacity(iface.pairs.len());
            for pair in &iface.pairs {
                contact_nodes_b.insert(pair.slave_node);
                contact_points.push(input.bodies[iface.bj].nodes_mm[pair.slave_node]);
                for k in 0..3 {
                    if pair.master_weights[k] > 0.0 {
                        contact_nodes_a.insert(pair.master_nodes[k]);
                    }
                }
            }
            apply_outer_face_bolt_pretension(
                f_vec,
                &fixed_dof_set,
                &input.bodies[iface.bi],
                &body_surfaces[iface.bi],
                node_offsets[iface.bi],
                &input.bodies[iface.bj],
                &body_surfaces[iface.bj],
                node_offsets[iface.bj],
                &contact_nodes_a,
                &contact_nodes_b,
                &contact_points,
                iface.normal,
                pretension_n,
            )
        };

    if let Some(specs) = explicit_pretensions {
        let mut seen_pairs: HashSet<(usize, usize)> = HashSet::new();
        for spec in specs {
            if spec.body_a_index >= n_bodies
                || spec.body_b_index >= n_bodies
                || spec.body_a_index == spec.body_b_index
            {
                return Err(format!(
                    "Invalid InterfaceBoltPretension body indices ({}, {}) for {} bodies",
                    spec.body_a_index, spec.body_b_index, n_bodies
                ));
            }
            if !spec.pretension_n.is_finite() || spec.pretension_n < 0.0 {
                return Err(format!(
                    "Invalid InterfaceBoltPretension force {} N for bodies ({}, {})",
                    spec.pretension_n, spec.body_a_index, spec.body_b_index
                ));
            }
            let key = (
                spec.body_a_index.min(spec.body_b_index),
                spec.body_a_index.max(spec.body_b_index),
            );
            if !seen_pairs.insert(key) {
                return Err(format!(
                    "Duplicate InterfaceBoltPretension target for bodies ({}, {})",
                    key.0, key.1
                ));
            }
            if spec.pretension_n > 0.0 {
                let Some(iface) = interfaces_raw
                    .iter()
                    .find(|it| it.bi == key.0 && it.bj == key.1)
                else {
                    return Err(format!(
                        "No discovered contact interface between bodies ({}, {}) for configured bolt pretension {:.1} N",
                        key.0, key.1, spec.pretension_n
                    ));
                };
                apply_interface_pretension(&mut f_vec, iface, spec.pretension_n)?;
            }
        }
    } else if input.bolt_pretension_n.is_finite() && input.bolt_pretension_n > 0.0 {
        if interfaces_raw.len() == 1 {
            apply_interface_pretension(&mut f_vec, &interfaces_raw[0], input.bolt_pretension_n)?;
        } else if input.fixed_body_index != input.loaded_body_index {
            let direct_key = (
                input.fixed_body_index.min(input.loaded_body_index),
                input.fixed_body_index.max(input.loaded_body_index),
            );
            if let Some(iface) = interfaces_raw
                .iter()
                .find(|it| it.bi == direct_key.0 && it.bj == direct_key.1)
            {
                apply_interface_pretension(&mut f_vec, iface, input.bolt_pretension_n)?;
            } else {
                // Check for a unique collinear bolted stack connecting fixed_body_index -> loaded_body_index
                let cf = bboxes[input.fixed_body_index].2;
                let cl = bboxes[input.loaded_body_index].2;
                let d_fl = [cl[0] - cf[0], cl[1] - cf[1], cl[2] - cf[2]];
                let d_fl_len = (d_fl[0] * d_fl[0] + d_fl[1] * d_fl[1] + d_fl[2] * d_fl[2]).sqrt();
                let stack_axis = if d_fl_len > 1e-9 {
                    Some([d_fl[0] / d_fl_len, d_fl[1] / d_fl_len, d_fl[2] / d_fl_len])
                } else {
                    None
                };
                let mut stack_path: Option<Vec<usize>> = None;
                if let Some(axis) = stack_axis {
                    let mut adj: Vec<Vec<(usize, usize)>> = vec![Vec::new(); n_bodies];
                    for (idx, it) in interfaces_raw.iter().enumerate() {
                        let align = (it.normal[0] * axis[0]
                            + it.normal[1] * axis[1]
                            + it.normal[2] * axis[2])
                            .abs();
                        if align > 0.85 {
                            adj[it.bi].push((it.bj, idx));
                            adj[it.bj].push((it.bi, idx));
                        }
                    }
                    let mut prev: Vec<Option<(usize, usize)>> = vec![None; n_bodies];
                    let mut visited = vec![false; n_bodies];
                    let mut q = VecDeque::new();
                    visited[input.fixed_body_index] = true;
                    q.push_back(input.fixed_body_index);
                    while let Some(u) = q.pop_front() {
                        if u == input.loaded_body_index {
                            break;
                        }
                        for &(v, i_idx) in &adj[u] {
                            if !visited[v] {
                                visited[v] = true;
                                prev[v] = Some((u, i_idx));
                                q.push_back(v);
                            }
                        }
                    }
                    if visited[input.loaded_body_index] {
                        let mut edges = Vec::new();
                        let mut cur = input.loaded_body_index;
                        while let Some((p, i_idx)) = prev[cur] {
                            edges.push(i_idx);
                            cur = p;
                        }
                        stack_path = Some(edges);
                    }
                }
                if let (Some(axis), Some(edges)) = (stack_axis, stack_path) {
                    if let (Some(&load_edge), Some(&fix_edge)) = (edges.first(), edges.last()) {
                        let iface_fix = &interfaces_raw[fix_edge];
                        let iface_load = &interfaces_raw[load_edge];
                        let mut contact_nodes_fix: HashSet<usize> = HashSet::new();
                        let mut contact_nodes_load: HashSet<usize> = HashSet::new();
                        let mut contact_points: Vec<[f64; 3]> = Vec::new();
                        for pair in &iface_fix.pairs {
                            if iface_fix.bi == input.fixed_body_index {
                                for k in 0..3 {
                                    if pair.master_weights[k] > 0.0 {
                                        contact_nodes_fix.insert(pair.master_nodes[k]);
                                    }
                                }
                            } else {
                                contact_nodes_fix.insert(pair.slave_node);
                            }
                        }
                        for pair in &iface_load.pairs {
                            contact_points
                                .push(input.bodies[iface_load.bj].nodes_mm[pair.slave_node]);
                            if iface_load.bj == input.loaded_body_index {
                                contact_nodes_load.insert(pair.slave_node);
                            } else {
                                for k in 0..3 {
                                    if pair.master_weights[k] > 0.0 {
                                        contact_nodes_load.insert(pair.master_nodes[k]);
                                    }
                                }
                            }
                        }
                        apply_outer_face_bolt_pretension(
                            &mut f_vec,
                            &fixed_dof_set,
                            &input.bodies[input.fixed_body_index],
                            &body_surfaces[input.fixed_body_index],
                            node_offsets[input.fixed_body_index],
                            &input.bodies[input.loaded_body_index],
                            &body_surfaces[input.loaded_body_index],
                            node_offsets[input.loaded_body_index],
                            &contact_nodes_fix,
                            &contact_nodes_load,
                            &contact_points,
                            axis,
                            input.bolt_pretension_n,
                        )?;
                    }
                } else {
                    return Err(
                        "Ambiguous bolt_pretension_n across multiple N-body interfaces; use solve_nbody_contact_fem_with_pretensions to bind pretension to explicit (body_a_index, body_b_index) interface(s)"
                            .into(),
                    );
                }
            }
        } else {
            return Err(
                "Ambiguous bolt_pretension_n across multiple N-body interfaces (fixed_body_index == loaded_body_index); use solve_nbody_contact_fem_with_pretensions to specify explicit target interface(s)"
                    .into(),
            );
        }
    }

    let k_pen = (max_diag_k * penalty_scale).max(1e6);
    let k_stab = (max_diag_k * 1e-6).max(1e-2);
    const EPS_T_MM: f64 = 1e-4;
    let total_pair_count: usize = interfaces_raw.iter().map(|it| it.pairs.len()).sum();
    let mut active = vec![false; total_pair_count];
    let mut sliding = vec![false; total_pair_count];
    let mut u_vec = vec![0.0_f64; n_dof];
    let mut as_iters = 0usize;
    let mut converged = false;

    if matches!(input.contact_mode, ContactMode::Bonded) {
        as_iters = 1;
        let mut triplets = base_triplets.clone();
        let c_bonded = [[k_pen, 0.0, 0.0], [0.0, k_pen, 0.0], [0.0, 0.0, k_pen]];
        for iface in &interfaces_raw {
            let off_i = node_offsets[iface.bi];
            let off_j = node_offsets[iface.bj];
            for pair in &iface.pairs {
                push_nts_pair_block(&mut triplets, &fixed_dof_set, pair, off_i, off_j, &c_bonded);
            }
        }
        let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
        let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &f_vec)?;
        u_vec = u_sol;
        active.fill(true);
        converged = true;
    } else {
        let mu = match input.contact_mode {
            ContactMode::FrictionalCompressionOnly { friction_mu } => friction_mu.clamp(0.0, 2.0),
            _ => 0.0,
        };

        // Stage 1: Signorini unilateral stick predictor honoring initial signed gap g0.
        // Only initial interference pairs (g0 < 0) start active; open/flush gaps (g0 >= 0)
        // activate ONLY if the applied deformation produces true interpenetration g(u) < 0.
        let mut gp = 0usize;
        let mut max_press_fit_force = 0.0_f64;
        for iface in &interfaces_raw {
            for pair in &iface.pairs {
                if pair.g0 < 0.0 {
                    active[gp] = true;
                    max_press_fit_force = max_press_fit_force.max(-k_pen * pair.g0);
                }
                gp += 1;
            }
        }

        for _pred_it in 0..6 {
            let mut triplets = base_triplets.clone();
            let mut rhs = f_vec.clone();
            let mut gp = 0usize;
            for iface in &interfaces_raw {
                let off_i = node_offsets[iface.bi];
                let off_j = node_offsets[iface.bj];
                for pair in &iface.pairs {
                    let nc = pair.n_pair;
                    let (kn, kt) = if active[gp] {
                        let kt_s = if mu > 0.0 { k_pen * 0.5 } else { k_stab };
                        (k_pen, kt_s)
                    } else {
                        (k_stab, k_stab)
                    };
                    let mut c_blk = [[0.0_f64; 3]; 3];
                    for (r, row) in c_blk.iter_mut().enumerate() {
                        for (c, cell) in row.iter_mut().enumerate() {
                            let nn = nc[r] * nc[c];
                            let delta = if r == c { 1.0 } else { 0.0 };
                            *cell = kn * nn + kt * (delta - nn);
                        }
                    }
                    push_nts_pair_block(&mut triplets, &fixed_dof_set, pair, off_i, off_j, &c_blk);
                    if active[gp] && pair.g0.abs() > 0.0 {
                        scatter_nts_gap_rhs(&mut rhs, &fixed_dof_set, pair, off_i, off_j, k_pen);
                    }
                    gp += 1;
                }
            }
            let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
            let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
            u_vec = u_sol;

            let mut changed = false;
            let mut gp = 0usize;
            for iface in &interfaces_raw {
                let off_i = node_offsets[iface.bi];
                let off_j = node_offsets[iface.bj];
                for pair in &iface.pairs {
                    let nc = pair.n_pair;
                    let du = nts_pair_du(pair, off_i, off_j, &u_vec);
                    let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                    let g = pair.g0 + du_n;
                    let now_active = g < 0.0;
                    if now_active != active[gp] {
                        active[gp] = now_active;
                        changed = true;
                    }
                    gp += 1;
                }
            }
            if !changed {
                break;
            }
        }

        // Stage 2: Full Newton-Raphson with unilateral normal penalty p_n = k_pen * (-g) (only for g < 0)
        // and smooth regularized Coulomb tangential friction traction
        //   t_f = mu * p_n * u_t / sqrt(||u_t||^2 + eps_t^2)
        // included in BOTH internal force vector and consistent SPD tangent stiffness matrix.
        let eval_contact_residual = |u: &[f64]| -> (Vec<f64>, f64, Vec<bool>) {
            let mut f_int = k_elastic.matvec(u);
            let mut act_flags = Vec::with_capacity(total_pair_count);
            for iface in &interfaces_raw {
                let off_i = node_offsets[iface.bi];
                let off_j = node_offsets[iface.bj];
                for pair in &iface.pairs {
                    let nc = pair.n_pair;
                    let du = nts_pair_du(pair, off_i, off_j, u);
                    let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                    let g = pair.g0 + du_n;
                    let is_act = g < 0.0;
                    act_flags.push(is_act);

                    let mut fc_on_j = [k_stab * du[0], k_stab * du[1], k_stab * du[2]];
                    if is_act {
                        let pn = -k_pen * g; // pn > 0
                        for axis in 0..3 {
                            fc_on_j[axis] -= pn * nc[axis];
                        }
                        if mu > 0.0 {
                            let ut = [
                                du[0] - du_n * nc[0],
                                du[1] - du_n * nc[1],
                                du[2] - du_n * nc[2],
                            ];
                            let r_reg = (ut[0] * ut[0]
                                + ut[1] * ut[1]
                                + ut[2] * ut[2]
                                + EPS_T_MM * EPS_T_MM)
                                .sqrt();
                            let scale = (mu * pn) / r_reg;
                            for axis in 0..3 {
                                fc_on_j[axis] += scale * ut[axis];
                            }
                        }
                    }
                    let db = 3 * (off_j + pair.slave_node);
                    for (axis, &fc) in fc_on_j.iter().enumerate() {
                        f_int[db + axis] += fc;
                        for k in 0..3 {
                            let w = pair.master_weights[k];
                            if w > 0.0 {
                                let da = 3 * (off_i + pair.master_nodes[k]);
                                f_int[da + axis] -= w * fc;
                            }
                        }
                    }
                }
            }
            let mut res = vec![0.0_f64; n_dof];
            let mut norm_sq = 0.0_f64;
            for d in 0..n_dof {
                if !fixed_dof_set.contains(&d) {
                    let r = f_vec[d] - f_int[d];
                    res[d] = r;
                    norm_sq += r * r;
                }
            }
            (res, norm_sq.sqrt(), act_flags)
        };

        let f_ext_norm = f_vec
            .iter()
            .enumerate()
            .filter(|(d, _)| !fixed_dof_set.contains(d))
            .map(|(_, v)| v * v)
            .sum::<f64>()
            .sqrt();
        let f_ref = f_ext_norm.max(max_press_fit_force).max(1.0);
        let max_nr_iters = if mu > 0.0 { 36 } else { 16 };

        for _it in 0..max_nr_iters {
            as_iters += 1;
            let (rhs, r0, act_cur) = eval_contact_residual(&u_vec);
            active.clone_from(&act_cur);
            if r0 <= 1e-6 * f_ref {
                converged = true;
                break;
            }

            let mut triplets = base_triplets.clone();
            for iface in &interfaces_raw {
                let off_i = node_offsets[iface.bi];
                let off_j = node_offsets[iface.bj];
                for pair in &iface.pairs {
                    let nc = pair.n_pair;
                    let du = nts_pair_du(pair, off_i, off_j, &u_vec);
                    let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                    let g = pair.g0 + du_n;

                    let mut c_blk = [[k_stab, 0.0, 0.0], [0.0, k_stab, 0.0], [0.0, 0.0, k_stab]];
                    if g < 0.0 {
                        let pn = -k_pen * g;
                        let ut = [
                            du[0] - du_n * nc[0],
                            du[1] - du_n * nc[1],
                            du[2] - du_n * nc[2],
                        ];
                        let r_reg =
                            (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2] + EPS_T_MM * EPS_T_MM)
                                .sqrt();
                        let inv_r = 1.0 / r_reg;
                        let inv_r3 = inv_r * inv_r * inv_r;
                        for (r, row) in c_blk.iter_mut().enumerate() {
                            for (c, cell) in row.iter_mut().enumerate() {
                                let nn = nc[r] * nc[c];
                                *cell += k_pen * nn;
                                if mu > 0.0 {
                                    let p_t = (if r == c { 1.0 } else { 0.0 }) - nn;
                                    *cell += mu * pn * (p_t * inv_r - ut[r] * ut[c] * inv_r3);
                                }
                            }
                        }
                    }
                    push_nts_pair_block(&mut triplets, &fixed_dof_set, pair, off_i, off_j, &c_blk);
                }
            }

            let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
            let (du, _, _) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
            let max_du = du
                .iter()
                .enumerate()
                .filter(|(d, _)| !fixed_dof_set.contains(d))
                .map(|(_, v)| v.abs())
                .fold(0.0_f64, f64::max);
            if max_du <= 1e-11 && r0 <= 1e-4 * f_ref {
                converged = true;
                break;
            }

            let mut alpha = 1.0_f64;
            let mut best_u: Option<(f64, Vec<f64>, Vec<bool>)> = None;
            let mut accepted = false;
            for _ls in 0..10 {
                let mut u_try = u_vec.clone();
                for d in 0..n_dof {
                    if !fixed_dof_set.contains(&d) {
                        u_try[d] += alpha * du[d];
                    }
                }
                let (_, r_try, act_try) = eval_contact_residual(&u_try);
                if r_try.is_finite() {
                    if r_try <= (1.0 - 1e-4 * alpha) * r0 || r_try <= 1e-6 * f_ref {
                        u_vec = u_try;
                        active = act_try;
                        if r_try <= 1e-6 * f_ref {
                            converged = true;
                        }
                        accepted = true;
                        break;
                    }
                    if best_u.as_ref().is_none_or(|(b, _, _)| r_try < *b) {
                        best_u = Some((r_try, u_try, act_try));
                    }
                }
                alpha *= 0.5;
            }
            if converged {
                break;
            }
            if !accepted {
                if let Some((_, u_best, act_best)) = best_u {
                    u_vec = u_best;
                    active = act_best;
                }
            }
        }

        // Populate sliding flags at converged state
        let mut gp = 0usize;
        for iface in &interfaces_raw {
            let off_i = node_offsets[iface.bi];
            let off_j = node_offsets[iface.bj];
            for pair in &iface.pairs {
                let nc = pair.n_pair;
                let du = nts_pair_du(pair, off_i, off_j, &u_vec);
                let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                let g = pair.g0 + du_n;
                active[gp] = g < 0.0;
                if active[gp] && mu > 0.0 {
                    let ut = [
                        du[0] - du_n * nc[0],
                        du[1] - du_n * nc[1],
                        du[2] - du_n * nc[2],
                    ];
                    let ut_mag = (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2]).sqrt();
                    let coulomb_saturation =
                        ut_mag / (ut_mag * ut_mag + EPS_T_MM * EPS_T_MM).sqrt();
                    // Physical Coulomb yield-cone saturation: classify as sliding only when
                    // tangential traction reaches >= 97.5% of the local Coulomb limit `mu * pn`.
                    sliding[gp] = coulomb_saturation >= CONTACT_COULOMB_SLIDING_THRESHOLD;
                } else {
                    sliding[gp] = false;
                }
                gp += 1;
            }
        }
    }

    let mu_report = match input.contact_mode {
        ContactMode::FrictionalCompressionOnly { friction_mu } => friction_mu.clamp(0.0, 2.0),
        _ => 0.0,
    };
    let mut f_int_phys = k_elastic.matvec(&u_vec);
    let mut f_int_full = f_int_phys.clone();
    let mut summaries = Vec::with_capacity(interfaces_raw.len());
    let mut total_active = 0usize;
    let mut total_stick = 0usize;
    let mut total_near_slip = 0usize;
    let mut total_sliding = 0usize;
    let mut max_coulomb_utilization = 0.0_f64;
    let mut sum_coulomb_utilization = 0.0_f64;
    let mut max_tangential_slip_mm = 0.0_f64;
    let mut total_fn = 0.0_f64;
    let mut total_ft = 0.0_f64;
    let mut max_contact_pressure_mpa = 0.0_f64;
    let mut max_coulomb_violation_n = 0.0_f64;
    let max_tension_contact_force_n = 0.0_f64;
    let mut max_press_fit_ref = 0.0_f64;
    let mut gp = 0usize;
    for iface in &interfaces_raw {
        let off_i = node_offsets[iface.bi];
        let off_j = node_offsets[iface.bj];
        let surf_j = &body_surfaces[iface.bj];
        let mut act = 0usize;
        let mut slp = 0usize;
        let mut fn_sum = 0.0_f64;
        let mut ft_vec_sum = [0.0_f64; 3];
        for pair in &iface.pairs {
            let nc = pair.n_pair;
            let g0 = pair.g0;
            let du = nts_pair_du(pair, off_i, off_j, &u_vec);
            let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
            let ut = [
                du[0] - du_n * nc[0],
                du[1] - du_n * nc[1],
                du[2] - du_n * nc[2],
            ];
            let ut_mag = (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2]).sqrt();
            let mut fc_phys_j = [0.0_f64; 3];
            let mut fc_stab_j = [0.0_f64; 3];
            match input.contact_mode {
                ContactMode::Bonded => {
                    act += 1;
                    total_stick += 1;
                    max_tangential_slip_mm = max_tangential_slip_mm.max(ut_mag);
                    let fn_c = (-k_pen * du_n).max(0.0);
                    fn_sum += fn_c;
                    let a_trib =
                        slave_node_tributary_area_mm2(surf_j, pair.slave_node, nc).max(1e-2);
                    max_contact_pressure_mpa = max_contact_pressure_mpa.max(fn_c / a_trib);
                    for axis in 0..3 {
                        fc_phys_j[axis] = k_pen * du[axis];
                        ft_vec_sum[axis] += k_pen * ut[axis];
                    }
                }
                ContactMode::FrictionlessCompressionOnly
                | ContactMode::FrictionalCompressionOnly { .. } => {
                    if g0 < 0.0 {
                        max_press_fit_ref = max_press_fit_ref.max(-k_pen * g0);
                    }
                    for axis in 0..3 {
                        fc_stab_j[axis] = k_stab * du[axis];
                    }
                    let g = g0 + du_n;
                    if g < 0.0 {
                        act += 1;
                        max_tangential_slip_mm = max_tangential_slip_mm.max(ut_mag);
                        let pn = -k_pen * g;
                        fn_sum += pn;
                        let a_trib =
                            slave_node_tributary_area_mm2(surf_j, pair.slave_node, nc).max(1e-2);
                        max_contact_pressure_mpa = max_contact_pressure_mpa.max(pn / a_trib);
                        for axis in 0..3 {
                            fc_phys_j[axis] -= pn * nc[axis];
                        }
                        if mu_report > 0.0 {
                            let r_reg = (ut_mag * ut_mag + EPS_T_MM * EPS_T_MM).sqrt();
                            let scale = (mu_report * pn) / r_reg;
                            let ft_pair_mag = scale * ut_mag;
                            let util = ut_mag / r_reg;
                            max_coulomb_utilization = max_coulomb_utilization.max(util);
                            sum_coulomb_utilization += util;
                            max_coulomb_violation_n =
                                max_coulomb_violation_n.max(ft_pair_mag - mu_report * pn);
                            for axis in 0..3 {
                                let ft_c = scale * ut[axis];
                                fc_phys_j[axis] += ft_c;
                                ft_vec_sum[axis] += ft_c;
                            }
                            if sliding[gp] {
                                slp += 1;
                            } else if util >= CONTACT_COULOMB_NEAR_SLIP_THRESHOLD {
                                total_near_slip += 1;
                            } else {
                                total_stick += 1;
                            }
                        } else {
                            total_stick += 1;
                        }
                    }
                }
            }
            let db = 3 * (off_j + pair.slave_node);
            for axis in 0..3 {
                let fp = fc_phys_j[axis];
                let ff = fp + fc_stab_j[axis];
                f_int_phys[db + axis] += fp;
                f_int_full[db + axis] += ff;
                for k in 0..3 {
                    let w = pair.master_weights[k];
                    if w > 0.0 {
                        let da = 3 * (off_i + pair.master_nodes[k]);
                        f_int_phys[da + axis] -= w * fp;
                        f_int_full[da + axis] -= w * ff;
                    }
                }
            }
            gp += 1;
        }
        let ft_sum = (ft_vec_sum[0] * ft_vec_sum[0]
            + ft_vec_sum[1] * ft_vec_sum[1]
            + ft_vec_sum[2] * ft_vec_sum[2])
            .sqrt();
        total_active += act;
        total_sliding += slp;
        total_fn += fn_sum;
        total_ft += ft_sum;
        summaries.push(NBodyContactPairSummary {
            body_a_index: iface.bi,
            body_b_index: iface.bj,
            body_a_name: input.bodies[iface.bi].name.clone(),
            body_b_name: input.bodies[iface.bj].name.clone(),
            normal_a_to_b: iface.normal,
            candidate_pairs: iface.pairs.len(),
            active_pairs: act,
            sliding_pairs: slp,
            normal_force_n: fn_sum,
            tangential_force_n: ft_sum,
        });
    }
    let total_open_pairs = total_pair_count.saturating_sub(total_active);
    let f_ext_norm_final = f_vec
        .iter()
        .enumerate()
        .filter(|(d, _)| !fixed_dof_set.contains(d))
        .map(|(_, v)| v * v)
        .sum::<f64>()
        .sqrt();
    let f_ref_final = f_ext_norm_final.max(max_press_fit_ref).max(1.0);
    let mut res_phys_sq = 0.0_f64;
    let mut res_full_sq = 0.0_f64;
    for d in 0..n_dof {
        if !fixed_dof_set.contains(&d) {
            let rp = f_vec[d] - f_int_phys[d];
            let rf = f_vec[d] - f_int_full[d];
            res_phys_sq += rp * rp;
            res_full_sq += rf * rf;
        }
    }
    let equilibrium_error_rel = res_phys_sq.sqrt() / f_ref_final;
    let solver_residual_rel = res_full_sq.sqrt() / f_ref_final;
    let ku_el = k_elastic.matvec(&u_vec);
    let mut strain_energy_mj = 0.0_f64;
    for d in 0..n_dof {
        if !fixed_dof_set.contains(&d) {
            strain_energy_mj += 0.5 * u_vec[d] * ku_el[d];
        }
    }
    if strain_energy_mj < 0.0 && strain_energy_mj > -1e-12 {
        strain_energy_mj = 0.0;
    }

    let mut max_disp = 0.0_f64;
    for i in 0..total_nodes {
        let mag =
            (u_vec[3 * i].powi(2) + u_vec[3 * i + 1].powi(2) + u_vec[3 * i + 2].powi(2)).sqrt();
        max_disp = max_disp.max(mag);
    }
    let mut max_vm = 0.0_f64;
    for el in &all_elems {
        let mut eps = [0.0_f64; 6];
        for i in 0..6 {
            let mut s = 0.0;
            for j in 0..12 {
                s += el.b[i][j] * u_vec[el.dofs[j]];
            }
            eps[i] = s;
        }
        let mut sig = [0.0_f64; 6];
        for i in 0..6 {
            let mut s = 0.0;
            for j in 0..6 {
                s += el.d_mat[i][j] * eps[j];
            }
            sig[i] = s;
        }
        let d01 = sig[0] - sig[1];
        let d12 = sig[1] - sig[2];
        let d20 = sig[2] - sig[0];
        let vm = (0.5
            * (d01 * d01
                + d12 * d12
                + d20 * d20
                + 6.0 * (sig[3] * sig[3] + sig[4] * sig[4] + sig[5] * sig[5])))
            .sqrt();
        max_vm = max_vm.max(vm);
    }

    let is_bonded_n = matches!(input.contact_mode, ContactMode::Bonded);
    let mean_coulomb_utilization = if total_active > 0 && mu_report > 0.0 {
        sum_coulomb_utilization / (total_active as f64)
    } else {
        0.0
    };
    let global_coulomb_utilization = if mu_report > 0.0 && total_fn > 1e-12 {
        total_ft / (mu_report * total_fn)
    } else {
        0.0
    };
    let result_caveats = single_shot_result_caveats(is_bonded_n, mu_report, EPS_T_MM);
    let diagnostics = ContactCoulombDiagnostics {
        formulation: if !is_bonded_n && mu_report > 0.0 {
            ContactFrictionFormulation::RegularizedMonotonicReversible {
                eps_t_mm: EPS_T_MM,
                near_slip_threshold: CONTACT_COULOMB_NEAR_SLIP_THRESHOLD,
                sliding_threshold: CONTACT_COULOMB_SLIDING_THRESHOLD,
            }
        } else {
            ContactFrictionFormulation::NoCoulombFriction
        },
        total_candidate_pairs: total_pair_count,
        active_pairs: total_active,
        open_pairs: total_open_pairs,
        stick_pairs: total_stick,
        near_slip_pairs: total_near_slip,
        sliding_pairs: total_sliding,
        max_coulomb_utilization,
        mean_coulomb_utilization,
        global_coulomb_utilization,
        max_tangential_slip_mm,
        max_plastic_slip_mm: 0.0,
        max_cumulative_plastic_slip_path_mm: 0.0,
        max_stick_origin_shift_mm: 0.0,
        step_frictional_dissipation_mj: 0.0,
        cumulative_frictional_dissipation_mj: 0.0,
        assumption_caveats: if is_bonded_n {
            Vec::new()
        } else {
            regularized_monotonic_caveats(mu_report, EPS_T_MM)
        },
    };

    Ok((
        NBodyContactResult {
            body_count: n_bodies,
            interface_count: summaries.len(),
            interfaces: summaries,
            total_active_pairs: total_active,
            total_sliding_pairs: total_sliding,
            total_transmitted_normal_force_n: total_fn,
            total_transmitted_tangential_force_n: total_ft,
            max_displacement_mm: max_disp,
            max_von_mises_mpa: max_vm,
            active_set_iterations: as_iters,
            converged,
            dof_count: n_dof,
            total_candidate_pairs: total_pair_count,
            total_open_pairs,
            max_contact_pressure_mpa,
            equilibrium_error_rel,
            solver_residual_rel,
            max_coulomb_violation_n,
            max_tension_contact_force_n,
            strain_energy_mj,
            contact_history_model: CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED.to_string(),
            path_history_supported: false,
            contact_model_caveats: result_caveats,
            integrity: None,
        },
        diagnostics,
    ))
}

/// Solves path-dependent multi-step N-body assembly contact FEM using **exact incremental
/// elastic-plastic Coulomb return-mapping** (`f_t^trial = k_t * P_t (u_t - u_ref)`, exact yield
/// criterion `||f_t^trial|| > mu * p_n`) with cleanly separated per-pair state across loading,
/// partial/full unloading, gap-open liftoff, open-gap tangential translation, traction-free
/// recontact, and reverse shear.
///
/// See [`solve_multibody_contact_fem_incremental`] for the full state-separation contract
/// (`tangential_stick_origin_mm` `u_ref` vs. true frictional plastic slip `plastic_slip_vec_mm`
/// `u_p_fric` vs. cumulative sliding path `cumulative_plastic_slip_path_mm`), the SPD tangent
/// approximation (omitting unsymmetric `-mu * k_pen * (t (x) n)` coupling), and the fixed-pair
/// small-sliding kinematics boundary.
pub fn solve_nbody_contact_fem_incremental(
    input: &NBodyContactInput,
    steps: &[ContactLoadStep],
    penalty_scale: f64,
) -> Result<IncrementalNBodyContactResult, String> {
    if steps.is_empty() {
        return Err(
            "Incremental N-body contact solve requires at least one ContactLoadStep".into(),
        );
    }
    if !penalty_scale.is_finite() || !(10.0..=1e6).contains(&penalty_scale) {
        return Err("N-body contact penalty_scale must be finite and in [10.0, 1e6]".into());
    }
    let n_bodies = input.bodies.len();
    if n_bodies < 2 {
        return Err("N-body incremental contact FEM requires at least 2 bodies".into());
    }
    if input.fixed_body_index >= n_bodies || input.loaded_body_index >= n_bodies {
        return Err("fixed_body_index or loaded_body_index out of bounds".into());
    }
    if let ContactMode::FrictionalCompressionOnly { friction_mu } = input.contact_mode {
        if !friction_mu.is_finite() || friction_mu < 0.0 {
            return Err("Coulomb friction coefficient friction_mu must be finite and >= 0".into());
        }
    }
    if !input.contact_tolerance_mm.is_finite() || input.contact_tolerance_mm <= 0.0 {
        return Err("Contact tolerance must be finite and positive".into());
    }

    let mut node_offsets = Vec::with_capacity(n_bodies);
    let mut total_nodes = 0usize;
    let mut bboxes = Vec::with_capacity(n_bodies);
    let mut body_surfaces = Vec::with_capacity(n_bodies);
    for (bi, b) in input.bodies.iter().enumerate() {
        if b.nodes_mm.len() < 4 || b.tets.is_empty() {
            return Err(format!(
                "Body {} ('{}') has an invalid Tet4 mesh",
                bi, b.name
            ));
        }
        if !b.youngs_modulus_mpa.is_finite()
            || b.youngs_modulus_mpa <= 0.0
            || !b.poissons_ratio.is_finite()
            || b.poissons_ratio <= -0.95
            || b.poissons_ratio >= 0.495
        {
            return Err(format!(
                "Body {} ('{}') has invalid elastic constants (E, nu)",
                bi, b.name
            ));
        }
        let nb_nodes = b.nodes_mm.len();
        if b.tets.iter().any(|t| t.iter().any(|&id| id >= nb_nodes)) {
            return Err(format!(
                "Body {} ('{}') has Tet4 node index out of bounds",
                bi, b.name
            ));
        }
        node_offsets.push(total_nodes);
        total_nodes += b.nodes_mm.len();
        bboxes.push(body_bbox_and_centroid(&b.nodes_mm));
        body_surfaces.push(extract_body_exterior_surface(b));
    }

    let tol = input.contact_tolerance_mm;
    let tol_sq = tol * tol;
    struct DiscoveredInterface {
        bi: usize,
        bj: usize,
        normal: [f64; 3],
        pairs: Vec<NtsContactPair>,
    }

    let mut interfaces_raw: Vec<DiscoveredInterface> = Vec::new();
    for bi in 0..n_bodies {
        for bj in (bi + 1)..n_bodies {
            let (min_i, max_i, ci) = bboxes[bi];
            let (min_j, max_j, cj) = bboxes[bj];
            if max_i[0] + tol < min_j[0]
                || max_j[0] + tol < min_i[0]
                || max_i[1] + tol < min_j[1]
                || max_j[1] + tol < min_i[1]
                || max_i[2] + tol < min_j[2]
                || max_j[2] + tol < min_i[2]
            {
                continue;
            }
            let surf_i = &body_surfaces[bi];
            let surf_j = &body_surfaces[bj];
            let mut pairs: Vec<NtsContactPair> = Vec::new();
            let mut sum_n = [0.0_f64; 3];
            for (nj, pj) in input.bodies[bj].nodes_mm.iter().enumerate() {
                if !surf_j.is_surface[nj] {
                    continue;
                }
                let mut best_d2 = tol_sq;
                let mut best_cand: Option<BestNtsCandidate> = None;
                for tri in &surf_i.triangles {
                    if pj[0] < tri.bmin[0] - tol
                        || pj[0] > tri.bmax[0] + tol
                        || pj[1] < tri.bmin[1] - tol
                        || pj[1] > tri.bmax[1] + tol
                        || pj[2] < tri.bmin[2] - tol
                        || pj[2] > tri.bmax[2] + tol
                    {
                        continue;
                    }
                    let pi0 = input.bodies[bi].nodes_mm[tri.verts[0]];
                    let pi1 = input.bodies[bi].nodes_mm[tri.verts[1]];
                    let pi2 = input.bodies[bi].nodes_mm[tri.verts[2]];
                    let (_q, raw_w, d2) = closest_point_on_triangle(*pj, pi0, pi1, pi2);
                    if d2 <= best_d2 {
                        let weights = clean_barycentric_weights(raw_w);
                        if let Some((n_pair, na_verts, nb, spread)) = compute_nts_opposing_normal(
                            tri,
                            weights,
                            surf_i,
                            &surf_j.incident_facets[nj],
                        ) {
                            best_d2 = d2;
                            best_cand = Some((tri.verts, weights, n_pair, na_verts, nb, spread));
                        }
                    }
                }
                if let Some((master_nodes, master_weights, n_pair, na_verts, nb, spread)) =
                    best_cand
                {
                    let xj = *pj;
                    let mut g_i = 0.0_f64;
                    let mut g_j = 0.0_f64;
                    let mut t_off_weighted = 0.0_f64;
                    for k in 0..3 {
                        let w = master_weights[k];
                        if w <= 0.0 {
                            continue;
                        }
                        let xi = input.bodies[bi].nodes_mm[master_nodes[k]];
                        let dx = [xj[0] - xi[0], xj[1] - xi[1], xj[2] - xi[2]];
                        g_i += w
                            * (dx[0] * na_verts[k][0]
                                + dx[1] * na_verts[k][1]
                                + dx[2] * na_verts[k][2]);
                        g_j += w * (-(dx[0] * nb[0] + dx[1] * nb[1] + dx[2] * nb[2]));
                        let g_proj = dx[0] * n_pair[0] + dx[1] * n_pair[1] + dx[2] * n_pair[2];
                        let dt = [
                            dx[0] - g_proj * n_pair[0],
                            dx[1] - g_proj * n_pair[1],
                            dx[2] - g_proj * n_pair[2],
                        ];
                        t_off_weighted +=
                            w * (dt[0] * dt[0] + dt[1] * dt[1] + dt[2] * dt[2]).sqrt();
                    }
                    let raw_g0 = 0.5 * (g_i + g_j) + 0.25 * t_off_weighted * spread;
                    let g0 = if raw_g0.abs() < 1e-12 { 0.0 } else { raw_g0 };
                    sum_n[0] += n_pair[0];
                    sum_n[1] += n_pair[1];
                    sum_n[2] += n_pair[2];
                    pairs.push(NtsContactPair {
                        master_nodes,
                        master_weights,
                        slave_node: nj,
                        n_pair,
                        g0,
                    });
                }
            }
            if !pairs.is_empty() {
                let nl = (sum_n[0] * sum_n[0] + sum_n[1] * sum_n[1] + sum_n[2] * sum_n[2]).sqrt();
                let normal = if nl > 1e-6 {
                    [sum_n[0] / nl, sum_n[1] / nl, sum_n[2] / nl]
                } else {
                    let d = [cj[0] - ci[0], cj[1] - ci[1], cj[2] - ci[2]];
                    let dl = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
                    if dl > 1e-9 {
                        [d[0] / dl, d[1] / dl, d[2] / dl]
                    } else {
                        pairs[0].n_pair
                    }
                };
                interfaces_raw.push(DiscoveredInterface {
                    bi,
                    bj,
                    normal,
                    pairs,
                });
            }
        }
    }
    if interfaces_raw.is_empty() {
        return Err(format!(
            "No mating contact interfaces discovered among {} bodies within {:.4} mm tolerance",
            n_bodies, tol
        ));
    }

    let n_dof = total_nodes * 3;
    let mut fixed_dof_set: HashSet<usize> = HashSet::new();
    let fix_off = node_offsets[input.fixed_body_index];
    let fix_n = input.bodies[input.fixed_body_index].nodes_mm.len();
    for &nid in &input.fixed_nodes {
        if nid >= fix_n {
            return Err(format!(
                "N-body incremental contact fixed node {nid} out of bounds (fix_n={fix_n})"
            ));
        }
        fixed_dof_set.insert(3 * (fix_off + nid));
        fixed_dof_set.insert(3 * (fix_off + nid) + 1);
        fixed_dof_set.insert(3 * (fix_off + nid) + 2);
    }
    for &(bi, nid, axis) in &input.fixed_dofs {
        if bi >= n_bodies || nid >= input.bodies[bi].nodes_mm.len() || axis >= 3 {
            return Err(format!(
                "N-body incremental contact fixed DOF ({bi}, {nid}, {axis}) out of bounds"
            ));
        }
        fixed_dof_set.insert(3 * (node_offsets[bi] + nid) + axis);
    }
    if fixed_dof_set.len() < 6 {
        return Err("N-body incremental contact FEM requires at least 6 constrained DOFs".into());
    }

    struct ElemInfo {
        dofs: [usize; 12],
        b: [[f64; 12]; 6],
        d_mat: [[f64; 6]; 6],
    }
    let mut base_triplets: Vec<(usize, usize, f64)> = Vec::new();
    let mut all_elems: Vec<ElemInfo> = Vec::new();
    let mut max_diag_k = 0.0_f64;
    for (bi, body) in input.bodies.iter().enumerate() {
        let off = node_offsets[bi];
        let d_mat = isotropic_d_matrix(body.youngs_modulus_mpa, body.poissons_ratio);
        for &tet in &body.tets {
            let pts = [
                body.nodes_mm[tet[0]],
                body.nodes_mm[tet[1]],
                body.nodes_mm[tet[2]],
                body.nodes_mm[tet[3]],
            ];
            let (vol, grads) = tet4_vol_and_grads_strict(pts).map_err(|reason| {
                format!(
                    "Invalid Tet4 element {:?} on body {} ('{}') in N-body incremental contact FEM: {reason}",
                    tet, bi, body.name
                )
            })?;
            let b = tet4_b_matrix(&grads);
            let mut db = [[0.0_f64; 12]; 6];
            for i in 0..6 {
                for j in 0..12 {
                    let mut s = 0.0;
                    for m in 0..6 {
                        s += d_mat[i][m] * b[m][j];
                    }
                    db[i][j] = s;
                }
            }
            let dofs = [
                3 * (off + tet[0]),
                3 * (off + tet[0]) + 1,
                3 * (off + tet[0]) + 2,
                3 * (off + tet[1]),
                3 * (off + tet[1]) + 1,
                3 * (off + tet[1]) + 2,
                3 * (off + tet[2]),
                3 * (off + tet[2]) + 1,
                3 * (off + tet[2]) + 2,
                3 * (off + tet[3]),
                3 * (off + tet[3]) + 1,
                3 * (off + tet[3]) + 2,
            ];
            for i in 0..12 {
                if fixed_dof_set.contains(&dofs[i]) {
                    continue;
                }
                for j in i..12 {
                    if fixed_dof_set.contains(&dofs[j]) {
                        continue;
                    }
                    let mut ke = 0.0;
                    for m in 0..6 {
                        ke += b[m][i] * db[m][j];
                    }
                    ke *= vol;
                    if i == j {
                        max_diag_k = max_diag_k.max(ke);
                    }
                    if ke.abs() > 0.0 {
                        let (lo, hi) = if dofs[i] <= dofs[j] {
                            (dofs[i], dofs[j])
                        } else {
                            (dofs[j], dofs[i])
                        };
                        base_triplets.push((lo, hi, ke));
                    }
                }
            }
            all_elems.push(ElemInfo { dofs, b, d_mat });
        }
    }
    for &fd in &fixed_dof_set {
        base_triplets.push((fd, fd, 1.0));
    }
    let k_elastic = SparseSymCsc::try_from_triplets(n_dof, &base_triplets)?;

    let k_pen = (max_diag_k * penalty_scale).max(1e6);
    let k_t = 0.5 * k_pen;
    let k_stab = (max_diag_k * 1e-6).max(1e-2);
    let is_bonded = matches!(input.contact_mode, ContactMode::Bonded);
    let mu = match input.contact_mode {
        ContactMode::FrictionalCompressionOnly { friction_mu } => friction_mu.clamp(0.0, 2.0),
        _ => 0.0,
    };
    let total_pair_count: usize = interfaces_raw.iter().map(|it| it.pairs.len()).sum();
    // Cleanly separated per-pair states across all discovered interfaces:
    // 1. `tangential_stick_origin_mm` (`u_ref`): spring origin for traction-free recontact & slip.
    // 2. `plastic_slip_vec_mm` (`u_p_fric`): true frictional plastic slip (updated ONLY in closed slip).
    // 3. `cumulative_plastic_slip_path_mm` (`sum ||Delta u_p||`): non-decreasing frictional slip path.
    let mut tangential_stick_origin_mm: Vec<[f64; 3]> = vec![[0.0; 3]; total_pair_count];
    let mut plastic_slip_vec_mm: Vec<[f64; 3]> = vec![[0.0; 3]; total_pair_count];
    let mut cumulative_plastic_slip_path_mm: Vec<f64> = vec![0.0; total_pair_count];
    let mut prev_step_had_open_pairs = false;
    let mut u_vec = vec![0.0_f64; n_dof];
    let mut cumulative_frictional_dissipation_mj = 0.0_f64;
    let mut step_results: Vec<IncrementalNBodyContactStepResult> = Vec::with_capacity(steps.len());
    let mut all_steps_converged = true;
    let inc_caveats = incremental_return_mapping_caveats(is_bonded, mu, k_t);

    let load_off = node_offsets[input.loaded_body_index];
    let load_n = input.bodies[input.loaded_body_index].nodes_mm.len();

    for (step_idx, step) in steps.iter().enumerate() {
        if !step.bolt_pretension_n.is_finite() || step.bolt_pretension_n < 0.0 {
            return Err(format!(
                "N-body incremental step {} ('{}') has invalid bolt_pretension_n={}",
                step_idx, step.label, step.bolt_pretension_n
            ));
        }
        let mut f_vec = vec![0.0_f64; n_dof];
        for &(nid, f) in &step.nodal_forces_n {
            if nid >= load_n {
                return Err(format!(
                    "N-body incremental step {} force node {nid} out of bounds (load_n={load_n})",
                    step_idx
                ));
            }
            for (axis, &fc) in f.iter().enumerate() {
                if !fc.is_finite() {
                    return Err(format!(
                        "Non-finite N-body incremental force on step {} node {nid} axis {axis}",
                        step_idx
                    ));
                }
                let d = 3 * (load_off + nid) + axis;
                if !fixed_dof_set.contains(&d) {
                    f_vec[d] += fc;
                }
            }
        }
        if step.bolt_pretension_n > 0.0 {
            if interfaces_raw.len() == 1 {
                let iface = &interfaces_raw[0];
                let mut contact_nodes_a: HashSet<usize> = HashSet::new();
                let mut contact_nodes_b: HashSet<usize> = HashSet::new();
                let mut contact_points: Vec<[f64; 3]> = Vec::with_capacity(iface.pairs.len());
                for pair in &iface.pairs {
                    contact_nodes_b.insert(pair.slave_node);
                    contact_points.push(input.bodies[iface.bj].nodes_mm[pair.slave_node]);
                    for k in 0..3 {
                        if pair.master_weights[k] > 0.0 {
                            contact_nodes_a.insert(pair.master_nodes[k]);
                        }
                    }
                }
                apply_outer_face_bolt_pretension(
                    &mut f_vec,
                    &fixed_dof_set,
                    &input.bodies[iface.bi],
                    &body_surfaces[iface.bi],
                    node_offsets[iface.bi],
                    &input.bodies[iface.bj],
                    &body_surfaces[iface.bj],
                    node_offsets[iface.bj],
                    &contact_nodes_a,
                    &contact_nodes_b,
                    &contact_points,
                    iface.normal,
                    step.bolt_pretension_n,
                )?;
            } else {
                return Err(
                    "N-body incremental pretension with multiple interfaces requires explicit interface binding or nodal forces"
                        .into(),
                );
            }
        }

        let f_ext_norm = f_vec
            .iter()
            .enumerate()
            .filter(|(d, _)| !fixed_dof_set.contains(d))
            .map(|(_, v)| v * v)
            .sum::<f64>()
            .sqrt();
        let max_press_fit_force = interfaces_raw
            .iter()
            .flat_map(|it| it.pairs.iter())
            .filter(|p| p.g0 < 0.0)
            .map(|p| -k_pen * p.g0)
            .fold(0.0_f64, f64::max);
        let f_ref = f_ext_norm.max(max_press_fit_force).max(1.0);

        let u_step_start = u_vec.clone();
        let mut as_iters = 0usize;
        let mut step_converged = false;

        if is_bonded {
            as_iters = 1;
            let mut triplets = base_triplets.clone();
            let c_bonded = [[k_pen, 0.0, 0.0], [0.0, k_pen, 0.0], [0.0, 0.0, k_pen]];
            for iface in &interfaces_raw {
                let off_i = node_offsets[iface.bi];
                let off_j = node_offsets[iface.bj];
                for pair in &iface.pairs {
                    push_nts_pair_block(
                        &mut triplets,
                        &fixed_dof_set,
                        pair,
                        off_i,
                        off_j,
                        &c_bonded,
                    );
                }
            }
            let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
            let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &f_vec)?;
            u_vec = u_sol;
            step_converged = true;
        } else {
            let eval_rm_residual = |u: &[f64]| -> (Vec<f64>, f64) {
                let mut f_int = k_elastic.matvec(u);
                let mut gp = 0usize;
                for iface in &interfaces_raw {
                    let off_i = node_offsets[iface.bi];
                    let off_j = node_offsets[iface.bj];
                    for pair in &iface.pairs {
                        let nc = pair.n_pair;
                        let du = nts_pair_du(pair, off_i, off_j, u);
                        let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                        let g = pair.g0 + du_n;
                        let mut fc_on_j = [k_stab * du[0], k_stab * du[1], k_stab * du[2]];
                        if g < 0.0 {
                            let pn = -k_pen * g;
                            for axis in 0..3 {
                                fc_on_j[axis] -= pn * nc[axis];
                            }
                            if mu > 0.0 {
                                let ut = [
                                    du[0] - du_n * nc[0],
                                    du[1] - du_n * nc[1],
                                    du[2] - du_n * nc[2],
                                ];
                                let u_ref = tangential_stick_origin_mm[gp];
                                let raw_e = [ut[0] - u_ref[0], ut[1] - u_ref[1], ut[2] - u_ref[2]];
                                let en = raw_e[0] * nc[0] + raw_e[1] * nc[1] + raw_e[2] * nc[2];
                                let e_tr = [
                                    raw_e[0] - en * nc[0],
                                    raw_e[1] - en * nc[1],
                                    raw_e[2] - en * nc[2],
                                ];
                                let f_tr = [k_t * e_tr[0], k_t * e_tr[1], k_t * e_tr[2]];
                                let f_tr_mag =
                                    (f_tr[0] * f_tr[0] + f_tr[1] * f_tr[1] + f_tr[2] * f_tr[2])
                                        .sqrt();
                                let lim = mu * pn;
                                if f_tr_mag <= lim {
                                    for axis in 0..3 {
                                        fc_on_j[axis] += f_tr[axis];
                                    }
                                } else if f_tr_mag > 1e-18 {
                                    let scale = lim / f_tr_mag;
                                    for axis in 0..3 {
                                        fc_on_j[axis] += scale * f_tr[axis];
                                    }
                                }
                            }
                        }
                        let db = 3 * (off_j + pair.slave_node);
                        for (axis, &fc) in fc_on_j.iter().enumerate() {
                            f_int[db + axis] += fc;
                            for k in 0..3 {
                                let w = pair.master_weights[k];
                                if w > 0.0 {
                                    let da = 3 * (off_i + pair.master_nodes[k]);
                                    f_int[da + axis] -= w * fc;
                                }
                            }
                        }
                        gp += 1;
                    }
                }
                let mut res = vec![0.0_f64; n_dof];
                let mut norm_sq = 0.0_f64;
                for d in 0..n_dof {
                    if !fixed_dof_set.contains(&d) {
                        let r = f_vec[d] - f_int[d];
                        res[d] = r;
                        norm_sq += r * r;
                    }
                }
                (res, norm_sq.sqrt())
            };

            if step_idx == 0 || prev_step_had_open_pairs {
                let (_, r_before_pred) = eval_rm_residual(&u_vec);
                let mut u_pred = u_vec.clone();
                let mut pred_active: Vec<bool> = if step_idx == 0 {
                    interfaces_raw
                        .iter()
                        .flat_map(|it| it.pairs.iter().map(|p| p.g0 <= 0.0))
                        .collect()
                } else {
                    let mut v = Vec::with_capacity(total_pair_count);
                    for iface in &interfaces_raw {
                        let off_i = node_offsets[iface.bi];
                        let off_j = node_offsets[iface.bj];
                        for pair in &iface.pairs {
                            let nc = pair.n_pair;
                            let du = nts_pair_du(pair, off_i, off_j, &u_vec);
                            let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                            v.push((pair.g0 + du_n) < 0.0);
                        }
                    }
                    v
                };
                for _pred_it in 0..8 {
                    let mut triplets = base_triplets.clone();
                    let mut rhs = f_vec.clone();
                    let mut gp = 0usize;
                    for iface in &interfaces_raw {
                        let off_i = node_offsets[iface.bi];
                        let off_j = node_offsets[iface.bj];
                        for pair in &iface.pairs {
                            let nc = pair.n_pair;
                            let (kn, kt_p) = if pred_active[gp] {
                                (k_pen, if mu > 0.0 { k_t } else { k_stab })
                            } else {
                                (k_stab, k_stab)
                            };
                            let mut c_blk = [[0.0_f64; 3]; 3];
                            for (r, row) in c_blk.iter_mut().enumerate() {
                                for (c, cell) in row.iter_mut().enumerate() {
                                    let nn = nc[r] * nc[c];
                                    let delta = if r == c { 1.0 } else { 0.0 };
                                    *cell = kn * nn + kt_p * (delta - nn);
                                }
                            }
                            push_nts_pair_block(
                                &mut triplets,
                                &fixed_dof_set,
                                pair,
                                off_i,
                                off_j,
                                &c_blk,
                            );
                            if pred_active[gp] {
                                if pair.g0.abs() > 0.0 {
                                    scatter_nts_gap_rhs(
                                        &mut rhs,
                                        &fixed_dof_set,
                                        pair,
                                        off_i,
                                        off_j,
                                        k_pen,
                                    );
                                }
                                if mu > 0.0 {
                                    scatter_nts_stick_origin_rhs(
                                        &mut rhs,
                                        &fixed_dof_set,
                                        pair,
                                        off_i,
                                        off_j,
                                        k_t,
                                        tangential_stick_origin_mm[gp],
                                    );
                                }
                            }
                            gp += 1;
                        }
                    }
                    let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
                    let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
                    u_pred = u_sol;
                    let mut changed = false;
                    let mut gp = 0usize;
                    for iface in &interfaces_raw {
                        let off_i = node_offsets[iface.bi];
                        let off_j = node_offsets[iface.bj];
                        for pair in &iface.pairs {
                            let nc = pair.n_pair;
                            let du = nts_pair_du(pair, off_i, off_j, &u_pred);
                            let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                            let now_act = (pair.g0 + du_n) < 0.0;
                            if now_act != pred_active[gp] {
                                pred_active[gp] = now_act;
                                changed = true;
                            }
                            gp += 1;
                        }
                    }
                    if !changed {
                        break;
                    }
                }
                if step_idx == 0 {
                    u_vec = u_pred;
                } else {
                    let (_, r_after_pred) = eval_rm_residual(&u_pred);
                    if r_after_pred.is_finite() && r_after_pred < r_before_pred {
                        u_vec = u_pred;
                    }
                }
            }

            let mut use_secant_fallback = false;
            for _it in 0..64 {
                as_iters += 1;
                let (rhs, r0) = eval_rm_residual(&u_vec);
                if r0 <= 1e-6 * f_ref {
                    step_converged = true;
                    break;
                }

                let mut triplets = base_triplets.clone();
                let mut gp = 0usize;
                for iface in &interfaces_raw {
                    let off_i = node_offsets[iface.bi];
                    let off_j = node_offsets[iface.bj];
                    for pair in &iface.pairs {
                        let nc = pair.n_pair;
                        let du = nts_pair_du(pair, off_i, off_j, &u_vec);
                        let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                        let g = pair.g0 + du_n;
                        let mut c_blk =
                            [[k_stab, 0.0, 0.0], [0.0, k_stab, 0.0], [0.0, 0.0, k_stab]];
                        if g < 0.0 {
                            let pn = -k_pen * g;
                            let ut = [
                                du[0] - du_n * nc[0],
                                du[1] - du_n * nc[1],
                                du[2] - du_n * nc[2],
                            ];
                            let u_ref = tangential_stick_origin_mm[gp];
                            let raw_e = [ut[0] - u_ref[0], ut[1] - u_ref[1], ut[2] - u_ref[2]];
                            let en = raw_e[0] * nc[0] + raw_e[1] * nc[1] + raw_e[2] * nc[2];
                            let e_tr = [
                                raw_e[0] - en * nc[0],
                                raw_e[1] - en * nc[1],
                                raw_e[2] - en * nc[2],
                            ];
                            let e_mag =
                                (e_tr[0] * e_tr[0] + e_tr[1] * e_tr[1] + e_tr[2] * e_tr[2]).sqrt();
                            let lim = mu * pn;
                            let in_slip = mu > 0.0 && k_t * e_mag > lim && e_mag > 1e-18;
                            let t_hat = if in_slip {
                                [e_tr[0] / e_mag, e_tr[1] / e_mag, e_tr[2] / e_mag]
                            } else {
                                [0.0; 3]
                            };
                            let k_sec = if in_slip { (lim / e_mag).min(k_t) } else { k_t };
                            for (r, row) in c_blk.iter_mut().enumerate() {
                                for (c, cell) in row.iter_mut().enumerate() {
                                    let nn = nc[r] * nc[c];
                                    *cell += k_pen * nn;
                                    if mu > 0.0 {
                                        let p_t = (if r == c { 1.0 } else { 0.0 }) - nn;
                                        if !in_slip {
                                            *cell += k_t * p_t;
                                        } else if use_secant_fallback {
                                            *cell += k_sec * p_t;
                                        } else {
                                            *cell += k_sec * (p_t - t_hat[r] * t_hat[c]);
                                        }
                                    }
                                }
                            }
                        }
                        push_nts_pair_block(
                            &mut triplets,
                            &fixed_dof_set,
                            pair,
                            off_i,
                            off_j,
                            &c_blk,
                        );
                        gp += 1;
                    }
                }

                let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
                let (du_step, _, _) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
                let max_du = du_step
                    .iter()
                    .enumerate()
                    .filter(|(d, _)| !fixed_dof_set.contains(d))
                    .map(|(_, v)| v.abs())
                    .fold(0.0_f64, f64::max);
                if max_du <= 1e-12 && r0 <= 1e-4 * f_ref {
                    step_converged = true;
                    break;
                }

                let mut alpha = 1.0_f64;
                let mut best_u: Option<(f64, Vec<f64>)> = None;
                let mut accepted = false;
                for _ls in 0..12 {
                    let mut u_try = u_vec.clone();
                    for d in 0..n_dof {
                        if !fixed_dof_set.contains(&d) {
                            u_try[d] += alpha * du_step[d];
                        }
                    }
                    let (_, r_try) = eval_rm_residual(&u_try);
                    if r_try.is_finite() {
                        if r_try <= (1.0 - 1e-4 * alpha) * r0 || r_try <= 1e-6 * f_ref {
                            u_vec = u_try;
                            if r_try <= 1e-6 * f_ref {
                                step_converged = true;
                            }
                            accepted = true;
                            use_secant_fallback = false;
                            break;
                        }
                        if best_u.as_ref().is_none_or(|(b, _)| r_try < *b) {
                            best_u = Some((r_try, u_try));
                        }
                    }
                    alpha *= 0.5;
                }
                if step_converged {
                    break;
                }
                if !accepted {
                    use_secant_fallback = !use_secant_fallback;
                    if let Some((r_best, u_best)) = best_u {
                        if r_best < r0 * 1.05 {
                            u_vec = u_best;
                        }
                    }
                }
            }
        }

        let mut f_int_phys = k_elastic.matvec(&u_vec);
        let mut f_int_full = f_int_phys.clone();
        let mut summaries = Vec::with_capacity(interfaces_raw.len());
        let mut total_active = 0usize;
        let mut total_stick = 0usize;
        let mut total_near_slip = 0usize;
        let mut total_sliding = 0usize;
        let mut max_coulomb_utilization = 0.0_f64;
        let mut sum_coulomb_utilization = 0.0_f64;
        let mut max_tangential_slip_mm = 0.0_f64;
        let mut step_frictional_dissipation_mj = 0.0_f64;
        let mut total_fn = 0.0_f64;
        let mut total_ft = 0.0_f64;
        let mut total_signed_ft = [0.0_f64; 3];
        let mut max_contact_pressure_mpa = 0.0_f64;
        let mut max_coulomb_violation_n = 0.0_f64;
        let max_tension_contact_force_n = 0.0_f64;
        let mut u_ref_next = tangential_stick_origin_mm.clone();
        let mut u_p_fric_next = plastic_slip_vec_mm.clone();
        let mut cum_slip_path_next = cumulative_plastic_slip_path_mm.clone();
        let mut gp = 0usize;

        for iface in &interfaces_raw {
            let off_i = node_offsets[iface.bi];
            let off_j = node_offsets[iface.bj];
            let surf_j = &body_surfaces[iface.bj];
            let mut act = 0usize;
            let mut slp = 0usize;
            let mut fn_sum = 0.0_f64;
            let mut ft_vec_sum = [0.0_f64; 3];
            for pair in &iface.pairs {
                let nc = pair.n_pair;
                let du = nts_pair_du(pair, off_i, off_j, &u_vec);
                let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
                let ut = [
                    du[0] - du_n * nc[0],
                    du[1] - du_n * nc[1],
                    du[2] - du_n * nc[2],
                ];
                let ut_mag = (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2]).sqrt();
                let mut fc_phys_j = [0.0_f64; 3];
                let mut fc_stab_j = [0.0_f64; 3];
                if is_bonded {
                    act += 1;
                    total_stick += 1;
                    max_tangential_slip_mm = max_tangential_slip_mm.max(ut_mag);
                    let fn_c = (-k_pen * du_n).max(0.0);
                    fn_sum += fn_c;
                    let a_trib =
                        slave_node_tributary_area_mm2(surf_j, pair.slave_node, nc).max(1e-2);
                    max_contact_pressure_mpa = max_contact_pressure_mpa.max(fn_c / a_trib);
                    for axis in 0..3 {
                        fc_phys_j[axis] = k_pen * du[axis];
                        ft_vec_sum[axis] += k_pen * ut[axis];
                    }
                } else {
                    for axis in 0..3 {
                        fc_stab_j[axis] = k_stab * du[axis];
                    }
                    let g = pair.g0 + du_n;
                    if g < 0.0 {
                        act += 1;
                        max_tangential_slip_mm = max_tangential_slip_mm.max(ut_mag);
                        let pn = -k_pen * g;
                        fn_sum += pn;
                        let a_trib =
                            slave_node_tributary_area_mm2(surf_j, pair.slave_node, nc).max(1e-2);
                        max_contact_pressure_mpa = max_contact_pressure_mpa.max(pn / a_trib);
                        for axis in 0..3 {
                            fc_phys_j[axis] -= pn * nc[axis];
                        }
                        if mu > 0.0 {
                            let u_ref = tangential_stick_origin_mm[gp];
                            let raw_e = [ut[0] - u_ref[0], ut[1] - u_ref[1], ut[2] - u_ref[2]];
                            let en = raw_e[0] * nc[0] + raw_e[1] * nc[1] + raw_e[2] * nc[2];
                            let e_tr = [
                                raw_e[0] - en * nc[0],
                                raw_e[1] - en * nc[1],
                                raw_e[2] - en * nc[2],
                            ];
                            let f_tr = [k_t * e_tr[0], k_t * e_tr[1], k_t * e_tr[2]];
                            let f_tr_mag =
                                (f_tr[0] * f_tr[0] + f_tr[1] * f_tr[1] + f_tr[2] * f_tr[2]).sqrt();
                            let lim = mu * pn;
                            let (ft_vec, pair_slipped, util) = if f_tr_mag <= lim {
                                let u_ratio = if lim > 1e-12 { f_tr_mag / lim } else { 0.0 };
                                (f_tr, false, u_ratio)
                            } else if f_tr_mag > 1e-18 {
                                let t_hat =
                                    [f_tr[0] / f_tr_mag, f_tr[1] / f_tr_mag, f_tr[2] / f_tr_mag];
                                let du_p_mag = (f_tr_mag - lim) / k_t;
                                let du_p_vec = [
                                    du_p_mag * t_hat[0],
                                    du_p_mag * t_hat[1],
                                    du_p_mag * t_hat[2],
                                ];
                                u_ref_next[gp] = [
                                    u_ref[0] + du_p_vec[0],
                                    u_ref[1] + du_p_vec[1],
                                    u_ref[2] + du_p_vec[2],
                                ];
                                u_p_fric_next[gp] = [
                                    u_p_fric_next[gp][0] + du_p_vec[0],
                                    u_p_fric_next[gp][1] + du_p_vec[1],
                                    u_p_fric_next[gp][2] + du_p_vec[2],
                                ];
                                cum_slip_path_next[gp] += du_p_mag;
                                step_frictional_dissipation_mj += lim * du_p_mag;
                                ([lim * t_hat[0], lim * t_hat[1], lim * t_hat[2]], true, 1.0)
                            } else {
                                ([0.0; 3], false, 0.0)
                            };
                            let ft_mag = (ft_vec[0] * ft_vec[0]
                                + ft_vec[1] * ft_vec[1]
                                + ft_vec[2] * ft_vec[2])
                                .sqrt();
                            max_coulomb_violation_n = max_coulomb_violation_n.max(ft_mag - lim);
                            max_coulomb_utilization = max_coulomb_utilization.max(util);
                            sum_coulomb_utilization += util;
                            for axis in 0..3 {
                                fc_phys_j[axis] += ft_vec[axis];
                                ft_vec_sum[axis] += ft_vec[axis];
                            }
                            if pair_slipped {
                                slp += 1;
                            } else if util >= CONTACT_COULOMB_NEAR_SLIP_THRESHOLD {
                                total_near_slip += 1;
                            } else {
                                total_stick += 1;
                            }
                        } else {
                            total_stick += 1;
                        }
                    } else if mu > 0.0 {
                        // Gap opened (g >= 0): shift ONLY stick origin `u_ref` to `ut` for
                        // traction-free recontact; leave true plastic slip `u_p_fric` and
                        // cumulative sliding path strictly unchanged (`Delta u_p = 0`).
                        u_ref_next[gp] = ut;
                    }
                }

                let db = 3 * (off_j + pair.slave_node);
                for axis in 0..3 {
                    let fp = fc_phys_j[axis];
                    let ff = fp + fc_stab_j[axis];
                    f_int_phys[db + axis] += fp;
                    f_int_full[db + axis] += ff;
                    for k in 0..3 {
                        let w = pair.master_weights[k];
                        if w > 0.0 {
                            let da = 3 * (off_i + pair.master_nodes[k]);
                            f_int_phys[da + axis] -= w * fp;
                            f_int_full[da + axis] -= w * ff;
                        }
                    }
                }
                gp += 1;
            }
            let ft_sum = (ft_vec_sum[0] * ft_vec_sum[0]
                + ft_vec_sum[1] * ft_vec_sum[1]
                + ft_vec_sum[2] * ft_vec_sum[2])
                .sqrt();
            total_active += act;
            total_sliding += slp;
            total_fn += fn_sum;
            total_ft += ft_sum;
            for axis in 0..3 {
                total_signed_ft[axis] += ft_vec_sum[axis];
            }
            summaries.push(NBodyContactPairSummary {
                body_a_index: iface.bi,
                body_b_index: iface.bj,
                body_a_name: input.bodies[iface.bi].name.clone(),
                body_b_name: input.bodies[iface.bj].name.clone(),
                normal_a_to_b: iface.normal,
                candidate_pairs: iface.pairs.len(),
                active_pairs: act,
                sliding_pairs: slp,
                normal_force_n: fn_sum,
                tangential_force_n: ft_sum,
            });
        }

        let total_open_pairs = total_pair_count.saturating_sub(total_active);
        if step_converged {
            tangential_stick_origin_mm = u_ref_next;
            plastic_slip_vec_mm = u_p_fric_next;
            cumulative_plastic_slip_path_mm = cum_slip_path_next;
            cumulative_frictional_dissipation_mj += step_frictional_dissipation_mj;
            prev_step_had_open_pairs = total_open_pairs > 0;
        } else {
            all_steps_converged = false;
            step_frictional_dissipation_mj = 0.0;
            u_vec = u_step_start;
        }

        let max_plastic_slip_mm = plastic_slip_vec_mm
            .iter()
            .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
            .fold(0.0_f64, f64::max);
        let max_cumulative_plastic_slip_path_mm = cumulative_plastic_slip_path_mm
            .iter()
            .copied()
            .fold(0.0_f64, f64::max);
        let max_stick_origin_shift_mm = tangential_stick_origin_mm
            .iter()
            .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
            .fold(0.0_f64, f64::max);
        let mut res_phys_sq = 0.0_f64;
        let mut res_full_sq = 0.0_f64;
        for d in 0..n_dof {
            if !fixed_dof_set.contains(&d) {
                let rp = f_vec[d] - f_int_phys[d];
                let rf = f_vec[d] - f_int_full[d];
                res_phys_sq += rp * rp;
                res_full_sq += rf * rf;
            }
        }
        let equilibrium_error_rel = res_phys_sq.sqrt() / f_ref;
        let solver_residual_rel = res_full_sq.sqrt() / f_ref;
        let ku_el = k_elastic.matvec(&u_vec);
        let mut strain_energy_mj = 0.0_f64;
        for d in 0..n_dof {
            if !fixed_dof_set.contains(&d) {
                strain_energy_mj += 0.5 * u_vec[d] * ku_el[d];
            }
        }
        if strain_energy_mj < 0.0 && strain_energy_mj > -1e-12 {
            strain_energy_mj = 0.0;
        }

        let mut displacements_mm = Vec::with_capacity(total_nodes);
        let mut max_disp = 0.0_f64;
        for i in 0..total_nodes {
            let u = [u_vec[3 * i], u_vec[3 * i + 1], u_vec[3 * i + 2]];
            max_disp = max_disp.max((u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt());
            displacements_mm.push(u);
        }
        let mut max_vm = 0.0_f64;
        for el in &all_elems {
            let mut eps = [0.0_f64; 6];
            for i in 0..6 {
                let mut s = 0.0;
                for j in 0..12 {
                    s += el.b[i][j] * u_vec[el.dofs[j]];
                }
                eps[i] = s;
            }
            let mut sig = [0.0_f64; 6];
            for i in 0..6 {
                let mut s = 0.0;
                for j in 0..6 {
                    s += el.d_mat[i][j] * eps[j];
                }
                sig[i] = s;
            }
            let d01 = sig[0] - sig[1];
            let d12 = sig[1] - sig[2];
            let d20 = sig[2] - sig[0];
            let vm = (0.5
                * (d01 * d01
                    + d12 * d12
                    + d20 * d20
                    + 6.0 * (sig[3] * sig[3] + sig[4] * sig[4] + sig[5] * sig[5])))
                .sqrt();
            max_vm = max_vm.max(vm);
        }

        let mean_coulomb_utilization = if total_active > 0 && mu > 0.0 {
            sum_coulomb_utilization / (total_active as f64)
        } else {
            0.0
        };
        let global_coulomb_utilization = if mu > 0.0 && total_fn > 1e-12 {
            total_ft / (mu * total_fn)
        } else {
            0.0
        };

        step_results.push(IncrementalNBodyContactStepResult {
            step_index: step_idx,
            label: step.label.clone(),
            result: NBodyContactResult {
                body_count: n_bodies,
                interface_count: summaries.len(),
                interfaces: summaries,
                total_active_pairs: total_active,
                total_sliding_pairs: total_sliding,
                total_transmitted_normal_force_n: total_fn,
                total_transmitted_tangential_force_n: total_ft,
                max_displacement_mm: max_disp,
                max_von_mises_mpa: max_vm,
                active_set_iterations: as_iters,
                converged: step_converged,
                dof_count: n_dof,
                total_candidate_pairs: total_pair_count,
                total_open_pairs,
                max_contact_pressure_mpa,
                equilibrium_error_rel,
                solver_residual_rel,
                max_coulomb_violation_n,
                max_tension_contact_force_n,
                strain_energy_mj,
                contact_history_model: CONTACT_HISTORY_MODEL_INCREMENTAL_RETURN_MAPPING.to_string(),
                path_history_supported: true,
                contact_model_caveats: inc_caveats.clone(),
                integrity: None,
            },
            diagnostics: ContactCoulombDiagnostics {
                formulation: if !is_bonded && mu > 0.0 {
                    ContactFrictionFormulation::IncrementalCoulombReturnMapping {
                        tangent_penalty_k_t_n_per_mm: k_t,
                    }
                } else {
                    ContactFrictionFormulation::NoCoulombFriction
                },
                total_candidate_pairs: total_pair_count,
                active_pairs: total_active,
                open_pairs: total_open_pairs,
                stick_pairs: total_stick,
                near_slip_pairs: total_near_slip,
                sliding_pairs: total_sliding,
                max_coulomb_utilization,
                mean_coulomb_utilization,
                global_coulomb_utilization,
                max_tangential_slip_mm,
                max_plastic_slip_mm,
                max_cumulative_plastic_slip_path_mm,
                max_stick_origin_shift_mm,
                step_frictional_dissipation_mj,
                cumulative_frictional_dissipation_mj,
                assumption_caveats: inc_caveats.clone(),
            },
            displacements_mm,
            signed_tangential_force_n: total_signed_ft,
        });
    }

    let max_residual_plastic_slip_mm = plastic_slip_vec_mm
        .iter()
        .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
        .fold(0.0_f64, f64::max);
    let max_cumulative_plastic_slip_path_mm = cumulative_plastic_slip_path_mm
        .iter()
        .copied()
        .fold(0.0_f64, f64::max);
    let max_stick_origin_shift_mm = tangential_stick_origin_mm
        .iter()
        .map(|p| (p[0] * p[0] + p[1] * p[1] + p[2] * p[2]).sqrt())
        .fold(0.0_f64, f64::max);

    Ok(IncrementalNBodyContactResult {
        steps: step_results,
        all_steps_converged,
        cumulative_frictional_dissipation_mj,
        max_residual_plastic_slip_mm,
        max_cumulative_plastic_slip_path_mm,
        max_stick_origin_shift_mm,
    })
}

// ============================================================================
// 7. GEOMETRIC NONLINEARITY (NLGEOM) — TOTAL-LAGRANGIAN 3D TET4 SOLVER
// ============================================================================

/// Input for large-deformation geometrically nonlinear 3D `Tet4` FEM (`NLGEOM`,
/// Total-Lagrangian Green-Lagrange strain $E = \frac{1}{2}(F^T F - I)$, St. Venant-Kirchhoff
/// 2nd Piola-Kirchhoff stress $S = D : E$, full tangent $K_T = K_{\text{mat}}(u) + K_{\text{geo}}(S)$).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NlgeomInput {
    pub nodes_mm: Vec<[f64; 3]>,
    pub tets: Vec<[usize; 4]>,
    pub youngs_modulus_mpa: f64,
    pub poissons_ratio: f64,
    pub fixed_nodes: Vec<usize>,
    #[serde(default)]
    pub fixed_dofs: Vec<(usize, usize)>,
    pub nodal_forces_n: Vec<(usize, [f64; 3])>,
    #[serde(default = "default_nlgeom_steps")]
    pub num_load_steps: usize,
}

fn default_nlgeom_steps() -> usize {
    8
}

/// Output of Total-Lagrangian geometrically nonlinear (`NLGEOM`) 3D FEM.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NlgeomResult {
    pub displacements_mm: Vec<[f64; 3]>,
    pub max_displacement_mm: f64,
    /// Small-strain linear baseline max displacement (mm) under the identical full load.
    pub linear_max_displacement_mm: f64,
    /// Ratio `linear_max_displacement_mm / max_displacement_mm` (`> 1.0` indicates membrane stiffening).
    /// Set to `f64::NAN` when `converged == false` (or `max_displacement_mm <= 1e-12`) so partial-load
    /// displacements are never divided into the full-load linear baseline.
    pub geometric_stiffening_ratio: f64,
    pub element_cauchy_von_mises_mpa: Vec<f64>,
    pub max_cauchy_von_mises_mpa: f64,
    pub converged: bool,
    pub total_newton_iterations: usize,
    pub load_disp_curve: Vec<(f64, f64)>,
    pub dof_count: usize,
    /// Final relative Total-Lagrangian force equilibrium residual `||f_ext - f_int(u)|| / ||f_ext||`.
    #[serde(default)]
    pub equilibrium_error_rel: f64,
    /// Total St. Venant-Kirchhoff elastic strain energy `sum_e V0 * 0.5 * E : S` (mJ = N*mm).
    #[serde(default)]
    pub strain_energy_mj: f64,
    /// Minimum deformation-gradient Jacobian determinant `min_e det(F_e)` across all elements.
    #[serde(default)]
    pub min_det_f: f64,
    /// Maximum Green-Lagrange strain Frobenius norm `max_e ||E_e||_F` across all elements.
    #[serde(default)]
    pub max_green_lagrange_strain: f64,
    /// Optional Schema v3 cryptographic pre-solve & result-payload integrity certificate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub integrity: Option<Box<crate::fem::MultiPhysicsIntegrityCertificate>>,
}

impl NlgeomResult {
    pub fn verify_integrity_detailed(&self) -> crate::fem::MultiPhysicsIntegrityReport {
        crate::fem::verify_nlgeom_result_integrity_detailed(self)
    }

    pub fn verify_integrity(&self) -> bool {
        self.verify_integrity_detailed().valid
    }

    pub fn verify_model_binding(
        &self,
        expected_binding: &crate::fem::FemModelBindingContext,
        expected_config: &crate::fem::NlgeomFemConfig,
        expected_mesh: &hainbuch_kernel::RenderMesh,
        expected_mass_props: &hainbuch_kernel::MassProperties,
        expected_registry: Option<&crate::tnp::TnpRegistry>,
    ) -> Result<(), Vec<String>> {
        crate::fem::verify_nlgeom_result_model_binding(
            self,
            expected_binding,
            expected_config,
            expected_mesh,
            expected_mass_props,
            expected_registry,
        )
    }

    /// Pillar 2 verification: strict Newton convergence, Total-Lagrangian equilibrium (`<= 1e-3`),
    /// strictly positive elastic strain energy, St. Venant-Kirchhoff stability floor (`min_det_f >= 0.25`),
    /// and internal vector/scalar consistency.
    pub fn verify_numerical_invariants(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if !self.converged {
            errs.push("NLGEOM Total-Lagrangian Newton-Raphson did not converge.".into());
        }
        if self.dof_count == 0 || self.element_cauchy_von_mises_mpa.is_empty() {
            errs.push("NLGEOM result has zero DOFs or zero elements.".into());
        }
        if self.displacements_mm.len() * 3 != self.dof_count {
            errs.push(format!(
                "NLGEOM displacement count ({}*3) != dof_count ({}).",
                self.displacements_mm.len(),
                self.dof_count
            ));
        }
        if !self.equilibrium_error_rel.is_finite()
            || self.equilibrium_error_rel < 0.0
            || self.equilibrium_error_rel > 1e-3
        {
            errs.push(format!(
                "NLGEOM equilibrium residual gate failed: equilibrium_error_rel={} (limit <= 1e-3).",
                self.equilibrium_error_rel
            ));
        }
        if !self.strain_energy_mj.is_finite() || self.strain_energy_mj <= 0.0 {
            errs.push(format!(
                "NLGEOM positive strain energy gate failed: strain_energy_mj={}.",
                self.strain_energy_mj
            ));
        }
        if !self.min_det_f.is_finite() || self.min_det_f < 0.25 {
            errs.push(format!(
                "NLGEOM Jacobian / St. Venant-Kirchhoff stability gate failed: min_det_f={:.4} < 0.25.",
                self.min_det_f
            ));
        }
        if !self.max_green_lagrange_strain.is_finite() || self.max_green_lagrange_strain < 0.0 {
            errs.push(format!(
                "Invalid max_green_lagrange_strain={}.",
                self.max_green_lagrange_strain
            ));
        }
        if !self.geometric_stiffening_ratio.is_finite() || self.geometric_stiffening_ratio <= 0.0 {
            errs.push(format!(
                "Invalid geometric_stiffening_ratio={} (must be finite and > 0).",
                self.geometric_stiffening_ratio
            ));
        }
        if !self.max_displacement_mm.is_finite()
            || self.max_displacement_mm <= 0.0
            || !self.linear_max_displacement_mm.is_finite()
            || self.linear_max_displacement_mm <= 0.0
            || !self.max_cauchy_von_mises_mpa.is_finite()
            || self.max_cauchy_von_mises_mpa < 0.0
        {
            errs.push("Non-finite or non-positive NLGEOM displacement/stress summary.".into());
        }
        let mut live_vm = 0.0_f64;
        for &vm in &self.element_cauchy_von_mises_mpa {
            if !vm.is_finite() || vm < 0.0 {
                errs.push("Non-finite or negative NLGEOM Cauchy von Mises stress.".into());
                break;
            }
            live_vm = live_vm.max(vm);
        }
        if (self.max_cauchy_von_mises_mpa - live_vm).abs() > 1e-6 * live_vm.max(1.0) {
            errs.push(format!(
                "max_cauchy_von_mises_mpa ({:.6}) disagrees with element peak ({:.6}).",
                self.max_cauchy_von_mises_mpa, live_vm
            ));
        }
        let mut live_u = 0.0_f64;
        for u in &self.displacements_mm {
            if !u.iter().all(|v| v.is_finite()) {
                errs.push("Non-finite NLGEOM nodal displacement.".into());
                break;
            }
            live_u = live_u.max((u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt());
        }
        for (idx, &(lam, disp)) in self.load_disp_curve.iter().enumerate() {
            if !lam.is_finite() || !disp.is_finite() || disp < 0.0 {
                errs.push(format!(
                    "Invalid NLGEOM load_disp_curve[{idx}]=({lam}, {disp}) (must be finite with disp >= 0)."
                ));
                break;
            }
        }
        if (self.max_displacement_mm - live_u).abs() > 1e-6 * live_u.max(1.0) {
            errs.push(format!(
                "max_displacement_mm ({:.6}) disagrees with displacements_mm peak ({:.6}).",
                self.max_displacement_mm, live_u
            ));
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }
}

/// Builds the Total-Lagrangian nonlinear strain-displacement matrix `B_L(F)` (`6 x 12`)
/// such that `delta E_voigt = B_L(F) * delta u_elem` with engineering shear `2 E_xy, 2 E_yz, 2 E_xz`.
fn tet4_total_lagrangian_bl(f: &[[f64; 3]; 3], grads: &[[f64; 3]; 4]) -> [[f64; 12]; 6] {
    let mut bl = [[0.0_f64; 12]; 6];
    for (a, grad) in grads.iter().enumerate() {
        let gx = grad[0];
        let gy = grad[1];
        let gz = grad[2];
        for (i, fi) in f.iter().enumerate() {
            let col = 3 * a + i;
            // dE_XX / du_ai = F_{i0} * dN_a/dX
            bl[0][col] = fi[0] * gx;
            // dE_YY / du_ai = F_{i1} * dN_a/dY
            bl[1][col] = fi[1] * gy;
            // dE_ZZ / du_ai = F_{i2} * dN_a/dZ
            bl[2][col] = fi[2] * gz;
            // d(2 E_XY) / du_ai = F_{i0} * dN_a/dY + F_{i1} * dN_a/dX
            bl[3][col] = fi[0] * gy + fi[1] * gx;
            // d(2 E_YZ) / du_ai = F_{i1} * dN_a/dZ + F_{i2} * dN_a/dY
            bl[4][col] = fi[1] * gz + fi[2] * gy;
            // d(2 E_XZ) / du_ai = F_{i0} * dN_a/dZ + F_{i2} * dN_a/dX
            bl[5][col] = fi[0] * gz + fi[2] * gx;
        }
    }
    bl
}

/// Solves 3D Total-Lagrangian large-deformation (`NLGEOM`) FEM via incremental Newton-Raphson
/// with full material + geometric stress-stiffening tangent $K_T = K_{\text{mat}} + K_{\text{geo}}$.
pub fn solve_nlgeom_fem(input: &NlgeomInput) -> Result<NlgeomResult, String> {
    solve_nlgeom_fem_with_tol(input, 1e-7)
}

/// Solves 3D Total-Lagrangian large-deformation (`NLGEOM`) FEM with an explicit relative
/// Newton-Raphson equilibrium tolerance `rel_tol` (default `1e-7`, must be in `(0, 1e-2]`).
pub fn solve_nlgeom_fem_with_tol(
    input: &NlgeomInput,
    rel_tol: f64,
) -> Result<NlgeomResult, String> {
    if !rel_tol.is_finite() || rel_tol <= 0.0 || rel_tol > 1e-2 {
        return Err("NLGEOM convergence rel_tol must be finite and in (0, 1e-2]".into());
    }
    let n_nodes = input.nodes_mm.len();
    if n_nodes < 4 || input.tets.is_empty() {
        return Err("NLGEOM FEM requires at least 4 nodes and 1 Tet4 element".into());
    }
    if !input.youngs_modulus_mpa.is_finite()
        || input.youngs_modulus_mpa <= 0.0
        || !input.poissons_ratio.is_finite()
        || input.poissons_ratio <= -0.9
        || input.poissons_ratio >= 0.495
    {
        return Err("Invalid elastic constants for NLGEOM FEM".into());
    }
    let n_dof = n_nodes * 3;
    if input
        .nodes_mm
        .iter()
        .any(|p| p.iter().any(|v| !v.is_finite()))
    {
        return Err("NLGEOM mesh contains non-finite node coordinates".into());
    }
    let mut fixed_dof_set: HashSet<usize> = HashSet::new();
    for &nid in &input.fixed_nodes {
        if nid >= n_nodes {
            return Err(format!(
                "NLGEOM fixed node {nid} out of bounds (num_nodes={n_nodes})"
            ));
        }
        fixed_dof_set.insert(3 * nid);
        fixed_dof_set.insert(3 * nid + 1);
        fixed_dof_set.insert(3 * nid + 2);
    }
    for &(nid, axis) in &input.fixed_dofs {
        if nid >= n_nodes || axis >= 3 {
            return Err(format!(
                "NLGEOM fixed DOF ({nid}, {axis}) out of bounds (num_nodes={n_nodes})"
            ));
        }
        fixed_dof_set.insert(3 * nid + axis);
    }
    verify_rigid_body_constraints(&input.nodes_mm, &fixed_dof_set, &input.tets)?;

    let mut f_ext_full = vec![0.0_f64; n_dof];
    for &(nid, f) in &input.nodal_forces_n {
        if nid >= n_nodes {
            return Err(format!(
                "NLGEOM force node {nid} out of bounds (num_nodes={n_nodes})"
            ));
        }
        for (axis, &fc) in f.iter().enumerate() {
            if !fc.is_finite() {
                return Err(format!(
                    "Non-finite NLGEOM force component on node {nid} axis {axis}"
                ));
            }
            let d = 3 * nid + axis;
            if !fixed_dof_set.contains(&d) {
                f_ext_full[d] += fc;
            }
        }
    }
    let f_full_norm = f_ext_full.iter().map(|v| v * v).sum::<f64>().sqrt();
    if !f_full_norm.is_finite() || f_full_norm < 1e-12 {
        return Err("NLGEOM FEM requires finite non-zero external load on free DOFs".into());
    }

    let d_mat = isotropic_d_matrix(input.youngs_modulus_mpa, input.poissons_ratio);
    struct NlElem {
        dofs: [usize; 12],
        vol: f64,
        grads: [[f64; 3]; 4],
    }
    let mut elems = Vec::with_capacity(input.tets.len());
    for &tet in &input.tets {
        if tet.iter().any(|&id| id >= n_nodes) {
            return Err("Tet4 node index out of bounds in NLGEOM FEM".into());
        }
        let pts = [
            input.nodes_mm[tet[0]],
            input.nodes_mm[tet[1]],
            input.nodes_mm[tet[2]],
            input.nodes_mm[tet[3]],
        ];
        let (vol, grads) = tet4_vol_and_grads_strict(pts)
            .map_err(|reason| format!("Invalid Tet4 element {:?} in NLGEOM FEM: {reason}", tet))?;
        let dofs = [
            3 * tet[0],
            3 * tet[0] + 1,
            3 * tet[0] + 2,
            3 * tet[1],
            3 * tet[1] + 1,
            3 * tet[1] + 2,
            3 * tet[2],
            3 * tet[2] + 1,
            3 * tet[2] + 2,
            3 * tet[3],
            3 * tet[3] + 1,
            3 * tet[3] + 2,
        ];
        elems.push(NlElem { dofs, vol, grads });
    }
    if elems.is_empty() {
        return Err("All Tet4 elements in NLGEOM mesh are degenerate".into());
    }

    // Helper: assemble internal force vector, full Total-Lagrangian tangent K_T = K_mat + K_geo,
    // Cauchy von Mises stresses, St. Venant-Kirchhoff elastic strain energy, min det(F), and
    // max Green-Lagrange strain norm, strictly guarding against element inversion.
    struct TlAssemblyOut {
        f_int: Vec<f64>,
        k_t: SparseSymCsc,
        cauchy_vm: Vec<f64>,
        strain_energy_mj: f64,
        min_det_f: f64,
        max_gl_strain: f64,
    }
    let assemble_tl = |u: &[f64], diag_reg: f64| -> Result<TlAssemblyOut, String> {
        if u.iter().any(|v| !v.is_finite()) {
            return Err("Non-finite displacement vector encountered in NLGEOM FEM".into());
        }
        let mut f_int = vec![0.0_f64; n_dof];
        let mut triplets: Vec<(usize, usize, f64)> = Vec::with_capacity(elems.len() * 78);
        let mut cauchy_vm = Vec::with_capacity(elems.len());
        let mut strain_energy_mj = 0.0_f64;
        let mut min_det_f = f64::INFINITY;
        let mut max_gl_strain = 0.0_f64;

        for (e_idx, el) in elems.iter().enumerate() {
            // Deformation gradient F = I + sum_a u_a (x) grad_N_a
            let mut f = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            for a in 0..4 {
                let ua = [
                    u[el.dofs[3 * a]],
                    u[el.dofs[3 * a + 1]],
                    u[el.dofs[3 * a + 2]],
                ];
                let ga = el.grads[a];
                for i in 0..3 {
                    for j in 0..3 {
                        f[i][j] += ua[i] * ga[j];
                    }
                }
            }
            let det_f = f[0][0] * (f[1][1] * f[2][2] - f[1][2] * f[2][1])
                - f[0][1] * (f[1][0] * f[2][2] - f[1][2] * f[2][0])
                + f[0][2] * (f[1][0] * f[2][1] - f[1][1] * f[2][0]);
            if !det_f.is_finite() || det_f <= 1e-4 {
                return Err(format!(
                    "NLGEOM element #{e_idx} inversion detected: det(F) = {det_f:.6e} <= 1e-4"
                ));
            }
            min_det_f = min_det_f.min(det_f);

            // Right Cauchy-Green C = F^T F and Green-Lagrange strain E = 0.5 (C - I)
            let mut c = [[0.0_f64; 3]; 3];
            for i in 0..3 {
                for j in 0..3 {
                    c[i][j] = f[0][i] * f[0][j] + f[1][i] * f[1][j] + f[2][i] * f[2][j];
                }
            }
            let e_voigt = [
                0.5 * (c[0][0] - 1.0),
                0.5 * (c[1][1] - 1.0),
                0.5 * (c[2][2] - 1.0),
                c[0][1], // 2 * E_XY
                c[1][2], // 2 * E_YZ
                c[0][2], // 2 * E_XZ
            ];
            let gl_norm = (e_voigt[0] * e_voigt[0]
                + e_voigt[1] * e_voigt[1]
                + e_voigt[2] * e_voigt[2]
                + 0.5
                    * (e_voigt[3] * e_voigt[3]
                        + e_voigt[4] * e_voigt[4]
                        + e_voigt[5] * e_voigt[5]))
                .sqrt();
            max_gl_strain = max_gl_strain.max(gl_norm);

            // 2nd Piola-Kirchhoff stress S = D : E
            let mut s_voigt = [0.0_f64; 6];
            let mut e_dot_s = 0.0_f64;
            for i in 0..6 {
                let mut sum = 0.0;
                for j in 0..6 {
                    sum += d_mat[i][j] * e_voigt[j];
                }
                s_voigt[i] = sum;
                e_dot_s += e_voigt[i] * sum;
            }
            strain_energy_mj += 0.5 * el.vol * e_dot_s;
            let s_mat = [
                [s_voigt[0], s_voigt[3], s_voigt[5]],
                [s_voigt[3], s_voigt[1], s_voigt[4]],
                [s_voigt[5], s_voigt[4], s_voigt[2]],
            ];

            // Cauchy stress sigma = (1 / J) * F * S * F^T for physical von Mises stress
            let inv_j = 1.0 / det_f;
            let mut fs = [[0.0_f64; 3]; 3];
            for i in 0..3 {
                for j in 0..3 {
                    fs[i][j] =
                        f[i][0] * s_mat[0][j] + f[i][1] * s_mat[1][j] + f[i][2] * s_mat[2][j];
                }
            }
            let mut sig = [[0.0_f64; 3]; 3];
            for i in 0..3 {
                for j in 0..3 {
                    sig[i][j] =
                        inv_j * (fs[i][0] * f[j][0] + fs[i][1] * f[j][1] + fs[i][2] * f[j][2]);
                }
            }
            let d01 = sig[0][0] - sig[1][1];
            let d12 = sig[1][1] - sig[2][2];
            let d20 = sig[2][2] - sig[0][0];
            let vm = (0.5
                * (d01 * d01
                    + d12 * d12
                    + d20 * d20
                    + 6.0 * (sig[0][1].powi(2) + sig[1][2].powi(2) + sig[0][2].powi(2))))
            .sqrt();
            cauchy_vm.push(vm);

            let bl = tet4_total_lagrangian_bl(&f, &el.grads);
            // Internal force f_int = V0 * B_L^T * S
            for j in 0..12 {
                let dj = el.dofs[j];
                if !fixed_dof_set.contains(&dj) {
                    let mut fi = 0.0;
                    for m in 0..6 {
                        fi += bl[m][j] * s_voigt[m];
                    }
                    f_int[dj] += el.vol * fi;
                }
            }

            // Material tangent K_mat = V0 * B_L^T * D * B_L
            let mut d_bl = [[0.0_f64; 12]; 6];
            for i in 0..6 {
                for j in 0..12 {
                    let mut sum = 0.0;
                    for m in 0..6 {
                        sum += d_mat[i][m] * bl[m][j];
                    }
                    d_bl[i][j] = sum;
                }
            }
            // Geometric stress-stiffening scalars g_ab = V0 * (grad_a^T * S * grad_b)
            let mut g_ab = [[0.0_f64; 4]; 4];
            for a in 0..4 {
                let ga = el.grads[a];
                let s_ga = [
                    s_mat[0][0] * ga[0] + s_mat[0][1] * ga[1] + s_mat[0][2] * ga[2],
                    s_mat[1][0] * ga[0] + s_mat[1][1] * ga[1] + s_mat[1][2] * ga[2],
                    s_mat[2][0] * ga[0] + s_mat[2][1] * ga[1] + s_mat[2][2] * ga[2],
                ];
                for b in a..4 {
                    let gb = el.grads[b];
                    let val = el.vol * (gb[0] * s_ga[0] + gb[1] * s_ga[1] + gb[2] * s_ga[2]);
                    g_ab[a][b] = val;
                    g_ab[b][a] = val;
                }
            }

            for i in 0..12 {
                let di = el.dofs[i];
                if fixed_dof_set.contains(&di) {
                    continue;
                }
                let a = i / 3;
                let ci = i % 3;
                for j in i..12 {
                    let dj = el.dofs[j];
                    if fixed_dof_set.contains(&dj) {
                        continue;
                    }
                    let mut ke = 0.0;
                    for m in 0..6 {
                        ke += bl[m][i] * d_bl[m][j];
                    }
                    ke *= el.vol;
                    let b = j / 3;
                    let cj = j % 3;
                    if ci == cj {
                        ke += g_ab[a][b];
                    }
                    if ke.abs() > 0.0 {
                        let (lo, hi) = if di <= dj { (di, dj) } else { (dj, di) };
                        triplets.push((lo, hi, ke));
                    }
                }
            }
        }
        // Apply optional diagonal regularization ONCE per free DOF scaled by max assembled diagonal
        if diag_reg > 0.0 {
            let mut max_d = 0.0_f64;
            for &(r, c, v) in &triplets {
                if r == c {
                    max_d = max_d.max(v.abs());
                }
            }
            let scaled_reg = (diag_reg * max_d).max(1e-6);
            for d in 0..n_dof {
                if !fixed_dof_set.contains(&d) {
                    triplets.push((d, d, scaled_reg));
                }
            }
        }
        for &fd in &fixed_dof_set {
            triplets.push((fd, fd, 1.0));
        }
        Ok(TlAssemblyOut {
            f_int,
            k_t: SparseSymCsc::try_from_triplets(n_dof, &triplets)?,
            cauchy_vm,
            strain_energy_mj,
            min_det_f,
            max_gl_strain,
        })
    };

    // 1. Solve linear small-strain baseline at u = 0 for direct geometric stiffening comparison
    let u_zero = vec![0.0_f64; n_dof];
    let lin_asm = assemble_tl(&u_zero, 0.0)?;
    let (u_lin, _, _) = solve_sparse_ldlt_spd(&lin_asm.k_t, &f_ext_full)?;
    let mut linear_max_disp = 0.0_f64;
    for i in 0..n_nodes {
        let m = (u_lin[3 * i].powi(2) + u_lin[3 * i + 1].powi(2) + u_lin[3 * i + 2].powi(2)).sqrt();
        linear_max_disp = linear_max_disp.max(m);
    }

    // 2. Incremental Newton-Raphson Total-Lagrangian solution with det(F) > 1e-4 backtracking
    //    line search and adaptive load sub-stepping on severe deformations.
    let steps = input.num_load_steps.clamp(1, 24);
    let mut u = vec![0.0_f64; n_dof];
    let mut all_converged = true;
    let mut total_iters = 0usize;
    let mut load_disp_curve = Vec::with_capacity(steps);
    let mut final_vm = vec![0.0_f64; elems.len()];
    let mut final_strain_energy = 0.0_f64;
    let mut final_min_det_f = 1.0_f64;
    let mut final_max_gl = 0.0_f64;
    let mut final_eq_err = f64::INFINITY;
    let mut lam_cur = 0.0_f64;

    for step in 1..=steps {
        let lam_goal = (step as f64) / (steps as f64);
        let min_d_lam = (1.0 / (steps as f64)) / 64.0;
        let mut d_lam = lam_goal - lam_cur;

        while lam_cur + 1e-12 < lam_goal {
            d_lam = d_lam.min(lam_goal - lam_cur);
            let lam = lam_cur + d_lam;
            let target_norm = (f_full_norm * lam).max(1e-6);
            let mut u_sub = u.clone();
            let mut vm_sub = final_vm.clone();
            let mut se_sub = final_strain_energy;
            let mut det_sub = final_min_det_f;
            let mut gl_sub = final_max_gl;
            let mut eq_sub = f64::INFINITY;
            let mut step_conv = false;
            let mut inversion_blocked = false;
            let mut last_inv_err: Option<String> = None;

            for iter in 0..24 {
                let asm = assemble_tl(&u_sub, 0.0)?;
                vm_sub = asm.cauchy_vm;
                se_sub = asm.strain_energy_mj;
                det_sub = asm.min_det_f;
                gl_sub = asm.max_gl_strain;
                let mut rhs = vec![0.0_f64; n_dof];
                let mut r_norm_sq = 0.0_f64;
                for d in 0..n_dof {
                    if !fixed_dof_set.contains(&d) {
                        let r = lam * f_ext_full[d] - asm.f_int[d];
                        rhs[d] = r;
                        r_norm_sq += r * r;
                    }
                }
                let r0 = r_norm_sq.sqrt();
                eq_sub = r0 / target_norm;
                if r0.is_finite() && r0 <= rel_tol * target_norm {
                    step_conv = true;
                    break;
                }
                if iter == 23 {
                    break;
                }
                total_iters += 1;
                let du = match solve_sparse_ldlt_spd(&asm.k_t, &rhs) {
                    Ok((sol, _, _)) => sol,
                    Err(_) => {
                        let asm_reg = assemble_tl(&u_sub, 1e-3)?;
                        match solve_sparse_ldlt_spd(&asm_reg.k_t, &rhs) {
                            Ok((sol, _, _)) => sol,
                            Err(e) => {
                                last_inv_err = Some(e);
                                break;
                            }
                        }
                    }
                };
                // Strict backtracking line search: reject element inversion AND reject residual blow-up
                let mut alpha = 1.0_f64;
                let mut accepted = false;
                for _ls in 0..12 {
                    let mut u_try = u_sub.clone();
                    for d in 0..n_dof {
                        if !fixed_dof_set.contains(&d) {
                            u_try[d] += alpha * du[d];
                        }
                    }
                    match assemble_tl(&u_try, 0.0) {
                        Ok(asm_try) => {
                            let mut r_try_sq = 0.0_f64;
                            for d in 0..n_dof {
                                if !fixed_dof_set.contains(&d) {
                                    let r = lam * f_ext_full[d] - asm_try.f_int[d];
                                    r_try_sq += r * r;
                                }
                            }
                            let r_try = r_try_sq.sqrt();
                            if r_try.is_finite()
                                && (r_try <= (1.0 - 1e-4 * alpha) * r0
                                    || r_try <= rel_tol * target_norm)
                            {
                                u_sub = u_try;
                                vm_sub = asm_try.cauchy_vm;
                                se_sub = asm_try.strain_energy_mj;
                                det_sub = asm_try.min_det_f;
                                gl_sub = asm_try.max_gl_strain;
                                eq_sub = r_try / target_norm;
                                accepted = true;
                                break;
                            }
                        }
                        Err(inv_err) => {
                            last_inv_err = Some(inv_err);
                        }
                    }
                    alpha *= 0.5;
                }
                if !accepted {
                    if last_inv_err.is_some() {
                        inversion_blocked = true;
                    }
                    break;
                }
            }

            if step_conv {
                u = u_sub;
                final_vm = vm_sub;
                final_strain_energy = se_sub;
                final_min_det_f = det_sub;
                final_max_gl = gl_sub;
                final_eq_err = eq_sub;
                lam_cur = lam;
                d_lam = (d_lam * 1.5).min(lam_goal - lam_cur);
            } else if d_lam > min_d_lam * 1.01 {
                d_lam *= 0.5;
            } else if inversion_blocked || last_inv_err.is_some() {
                return Err(last_inv_err.unwrap_or_else(|| {
                    "NLGEOM solver aborted: element inversion det(F) <= 1e-4 could not be prevented via backtracking line search".into()
                }));
            } else {
                // Do not silently advance with unconverged displacement state; stop sub-stepping honestly
                final_eq_err = eq_sub;
                all_converged = false;
                break;
            }
        }

        if !all_converged {
            break;
        }

        let mut step_max = 0.0_f64;
        for i in 0..n_nodes {
            let m = (u[3 * i].powi(2) + u[3 * i + 1].powi(2) + u[3 * i + 2].powi(2)).sqrt();
            step_max = step_max.max(m);
        }
        load_disp_curve.push((lam_goal, step_max));
    }

    let mut displacements_mm = Vec::with_capacity(n_nodes);
    let mut max_disp = 0.0_f64;
    for i in 0..n_nodes {
        let ui = [u[3 * i], u[3 * i + 1], u[3 * i + 2]];
        max_disp = max_disp.max((ui[0] * ui[0] + ui[1] * ui[1] + ui[2] * ui[2]).sqrt());
        displacements_mm.push(ui);
    }
    let max_vm = final_vm.iter().copied().fold(0.0_f64, f64::max);
    let stiffening = if all_converged && max_disp > 1e-12 && linear_max_disp.is_finite() {
        linear_max_disp / max_disp
    } else {
        f64::NAN
    };

    Ok(NlgeomResult {
        displacements_mm,
        max_displacement_mm: max_disp,
        linear_max_displacement_mm: linear_max_disp,
        geometric_stiffening_ratio: stiffening,
        element_cauchy_von_mises_mpa: final_vm,
        max_cauchy_von_mises_mpa: max_vm,
        converged: all_converged,
        total_newton_iterations: total_iters,
        load_disp_curve,
        dof_count: n_dof,
        equilibrium_error_rel: final_eq_err,
        strain_energy_mj: final_strain_energy,
        min_det_f: final_min_det_f,
        max_green_lagrange_strain: final_max_gl,
        integrity: None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_rh_tet4_box(
        origin: [f64; 3],
        size: [f64; 3],
        n: [usize; 3],
    ) -> (Vec<[f64; 3]>, Vec<[usize; 4]>) {
        let (nx, ny, nz) = (n[0], n[1], n[2]);
        let mut nodes = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
        for k in 0..=nz {
            for j in 0..=ny {
                for i in 0..=nx {
                    nodes.push([
                        origin[0] + size[0] * (i as f64) / (nx as f64),
                        origin[1] + size[1] * (j as f64) / (ny as f64),
                        origin[2] + size[2] * (k as f64) / (nz as f64),
                    ]);
                }
            }
        }
        let idx = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;
        let mut tets = Vec::with_capacity(nx * ny * nz * 6);
        for k in 0..nz {
            for j in 0..ny {
                for i in 0..nx {
                    let n000 = idx(i, j, k);
                    let n100 = idx(i + 1, j, k);
                    let n110 = idx(i + 1, j + 1, k);
                    let n010 = idx(i, j + 1, k);
                    let n001 = idx(i, j, k + 1);
                    let n101 = idx(i + 1, j, k + 1);
                    let n111 = idx(i + 1, j + 1, k + 1);
                    let n011 = idx(i, j + 1, k + 1);
                    // Right-handed Kuhn 6-tet decomposition (all det > 0)
                    tets.push([n000, n100, n110, n111]);
                    tets.push([n000, n110, n010, n111]);
                    tets.push([n000, n010, n011, n111]);
                    tets.push([n000, n011, n001, n111]);
                    tets.push([n000, n001, n101, n111]);
                    tets.push([n000, n101, n100, n111]);
                }
            }
        }
        (nodes, tets)
    }

    fn steel_body(name: &str, nodes_mm: Vec<[f64; 3]>, tets: Vec<[usize; 4]>) -> ContactBodyMesh {
        ContactBodyMesh {
            name: name.into(),
            nodes_mm,
            tets,
            youngs_modulus_mpa: 210_000.0,
            poissons_ratio: 0.30,
            yield_strength_mpa: 650.0,
        }
    }

    #[test]
    fn multibody_bolt_pretension_develops_bulk_flange_axial_compression() {
        // Two stacked 20x20x20 mm steel flange blocks (A = 400 mm^2), zero external load,
        // F_bolt = 10,000 N -> analytical bulk axial compression sigma_yy = -25.0 MPa.
        let (na, ta) = make_rh_tet4_box([0.0, 0.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
        let (nb, tb) = make_rh_tet4_box([0.0, 20.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
        let fix_a: Vec<usize> = na
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let res = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: steel_body("LowerFlange", na, ta),
            body_b: steel_body("UpperFlange", nb, tb),
            contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.1,
            contact_area_mm2: 400.0,
            bolt_pretension_n: 10_000.0,
            fixed_nodes_a: fix_a,
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n: vec![],
        })
        .expect("bolt pretension contact solve");

        assert!(res.converged);
        assert!(
            ((res.transmitted_normal_force_n - 10_000.0) / 10_000.0).abs() < 0.03,
            "Expected ~10,000 N transmitted normal force, got {:.1} N",
            res.transmitted_normal_force_n
        );
        assert!(
            res.max_von_mises_mpa >= 20.0 && res.max_von_mises_mpa <= 35.0,
            "Flange bulk must develop realistic ~25 MPa compressive stress (not ~0 MPa short-circuit), got {:.3} MPa",
            res.max_von_mises_mpa
        );

        // Self-equilibrating side-supported case: Body A fixed on x = 0 side wall (NOT y = 0!)
        // so BOTH outer bearing faces (y = 0 on A and y = 40 on B) are free and receive equal
        // and opposite +/-10,000 N preload across the full flange bulk.
        let (na2, ta2) = make_rh_tet4_box([0.0, 0.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
        let (nb2, tb2) = make_rh_tet4_box([0.0, 20.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
        let fix_side_a: Vec<usize> = na2
            .iter()
            .enumerate()
            .filter(|(_, p)| p[0].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let res_side = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: steel_body("LowerFlangeSideFix", na2, ta2),
            body_b: steel_body("UpperFlangeSideFix", nb2, tb2),
            contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.1,
            contact_area_mm2: 400.0,
            bolt_pretension_n: 10_000.0,
            fixed_nodes_a: fix_side_a,
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n: vec![],
        })
        .expect("self-equilibrating side-supported bolt pretension solve");
        assert!(res_side.converged);
        assert!(
            ((res_side.transmitted_normal_force_n - 10_000.0) / 10_000.0).abs() < 0.03,
            "Side-supported self-equilibrating bolt pretension must transmit ~10,000 N, got {:.1} N",
            res_side.transmitted_normal_force_n
        );
        assert!(
            res_side.max_von_mises_mpa >= 20.0,
            "Side-supported flange bulk must develop >= 20 MPa compressive stress, got {:.3} MPa",
            res_side.max_von_mises_mpa
        );
    }

    #[test]
    fn nbody_bolt_pretension_does_not_preload_unrelated_interface() {
        // Base (0..40 x 0..10 x 0..20) supports TWO separate upper blocks:
        // Body 1 (BoltedFlange, x=0..20, y=10..20, loaded_body_index=1)
        // Body 2 (UnrelatedBlock, x=22..40, y=10..20, zero load, lateral rollers)
        let (n0, t0) = make_rh_tet4_box([0.0, 0.0, 0.0], [40.0, 10.0, 20.0], [4, 1, 2]);
        let (n1, t1) = make_rh_tet4_box([0.0, 10.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
        let (n2, t2) = make_rh_tet4_box([22.0, 10.0, 0.0], [18.0, 10.0, 20.0], [2, 1, 2]);
        let fix_0: Vec<usize> = n0
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let res = solve_nbody_contact_fem(&NBodyContactInput {
            bodies: vec![
                steel_body("Base", n0, t0),
                steel_body("BoltedFlange", n1, t1),
                steel_body("UnrelatedGuide", n2, t2),
            ],
            contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
            contact_tolerance_mm: 0.1,
            fixed_body_index: 0,
            fixed_nodes: fix_0,
            fixed_dofs: vec![],
            loaded_body_index: 1,
            nodal_forces_n: vec![],
            bolt_pretension_n: 10_000.0,
        })
        .expect("3-body selective pretension solve");

        assert!(res.converged);
        assert_eq!(res.interface_count, 2);
        let iface_bolted = res
            .interfaces
            .iter()
            .find(|i| i.body_a_index == 0 && i.body_b_index == 1)
            .expect("interface 0-1");
        let iface_unrelated = res
            .interfaces
            .iter()
            .find(|i| i.body_a_index == 0 && i.body_b_index == 2)
            .expect("interface 0-2");
        assert!(
            ((iface_bolted.normal_force_n - 10_000.0) / 10_000.0).abs() < 0.05,
            "Bolted interface 0-1 should carry ~10,000 N, got {:.1} N",
            iface_bolted.normal_force_n
        );
        assert!(
            iface_unrelated.normal_force_n < 1.0,
            "Unrelated interface 0-2 must NOT receive blind bolt pretension, got {:.1} N",
            iface_unrelated.normal_force_n
        );
        assert!(
            res.max_von_mises_mpa >= 20.0,
            "Bolted flange bulk must develop realistic axial stress (~25 MPa), got {:.3} MPa",
            res.max_von_mises_mpa
        );
    }

    #[test]
    fn contact_tangential_force_is_true_3d_vector_resultant() {
        // Pure axial compression [0, -10_000, 0] with nu = 0.30 produces symmetric radial Poisson
        // traction across the interface whose 3D vector resultant is 0 N (NOT sum of magnitudes!).
        let (na, ta) = make_rh_tet4_box([0.0, 0.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
        let (nb, tb) = make_rh_tet4_box([0.0, 20.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
        let fix_a: Vec<usize> = na
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let top_b: Vec<usize> = nb
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[1] - 40.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let fp = -10_000.0 / (top_b.len() as f64);
        let loads: Vec<(usize, [f64; 3])> = top_b.iter().map(|&i| (i, [0.0, fp, 0.0])).collect();

        let res2 = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: steel_body("A", na.clone(), ta.clone()),
            body_b: steel_body("B", nb.clone(), tb.clone()),
            contact_mode: ContactMode::Bonded,
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.1,
            contact_area_mm2: 400.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fix_a.clone(),
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n: loads.clone(),
        })
        .expect("2-body pure axial compression");
        assert!(
            res2.transmitted_tangential_force_n < 1.0,
            "Pure axial compression 3D vector resultant shear must be ~0 N, got {:.2} N",
            res2.transmitted_tangential_force_n
        );

        let resn = solve_nbody_contact_fem(&NBodyContactInput {
            bodies: vec![steel_body("A", na, ta), steel_body("B", nb, tb)],
            contact_mode: ContactMode::Bonded,
            contact_tolerance_mm: 0.1,
            fixed_body_index: 0,
            fixed_nodes: fix_a,
            fixed_dofs: vec![],
            loaded_body_index: 1,
            nodal_forces_n: loads,
            bolt_pretension_n: 0.0,
        })
        .expect("N-body pure axial compression");
        assert!(
            resn.total_transmitted_tangential_force_n < 1.0,
            "N-body pure axial compression 3D vector resultant shear must be ~0 N, got {:.2} N",
            resn.total_transmitted_tangential_force_n
        );
    }

    #[test]
    fn contact_rejects_inverted_and_degenerate_tet4_and_respects_air_gap_tolerance() {
        let (na, mut ta_inv) = make_rh_tet4_box([0.0, 0.0, 0.0], [10.0, 10.0, 10.0], [1, 1, 1]);
        let (nb, tb) = make_rh_tet4_box([0.0, 10.0, 0.0], [10.0, 10.0, 10.0], [1, 1, 1]);
        let fix_a: Vec<usize> = na
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let top_b: Vec<usize> = nb
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[1] - 20.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let loads: Vec<(usize, [f64; 3])> =
            top_b.iter().map(|&i| (i, [0.0, -250.0, 0.0])).collect();

        // 1. Inverted Tet4 (negative Jacobian via swapped vertices 1 and 2) MUST be rejected!
        ta_inv[0].swap(1, 2);
        let inv2 = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: steel_body("A_inv", na.clone(), ta_inv.clone()),
            body_b: steel_body("B", nb.clone(), tb.clone()),
            contact_mode: ContactMode::Bonded,
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.1,
            contact_area_mm2: 100.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fix_a.clone(),
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n: loads.clone(),
        });
        assert!(
            inv2.is_err(),
            "2-body contact must explicitly reject inverted Tet4 elements"
        );

        let inv_n = solve_nbody_contact_fem(&NBodyContactInput {
            bodies: vec![
                steel_body("A_inv", na.clone(), ta_inv),
                steel_body("B", nb.clone(), tb.clone()),
            ],
            contact_mode: ContactMode::Bonded,
            contact_tolerance_mm: 0.1,
            fixed_body_index: 0,
            fixed_nodes: fix_a.clone(),
            fixed_dofs: vec![],
            loaded_body_index: 1,
            nodal_forces_n: loads.clone(),
            bolt_pretension_n: 0.0,
        });
        assert!(
            inv_n.is_err(),
            "N-body contact must explicitly reject inverted Tet4 elements"
        );

        // 2. Degenerate (flat zero-volume) Tet4 MUST be rejected (not silently skipped)!
        let (na_ok, mut ta_deg) = make_rh_tet4_box([0.0, 0.0, 0.0], [10.0, 10.0, 10.0], [1, 1, 1]);
        ta_deg.push([0, 1, 2, 2]); // zero-volume degenerate tet
        let deg2 = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: steel_body("A_deg", na_ok.clone(), ta_deg.clone()),
            body_b: steel_body("B", nb.clone(), tb.clone()),
            contact_mode: ContactMode::Bonded,
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.1,
            contact_area_mm2: 100.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fix_a.clone(),
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n: loads.clone(),
        });
        assert!(
            deg2.is_err(),
            "2-body contact must reject degenerate Tet4 instead of silently continuing"
        );
        let deg_n = solve_nbody_contact_fem(&NBodyContactInput {
            bodies: vec![
                steel_body("A_deg", na_ok.clone(), ta_deg),
                steel_body("B", nb, tb.clone()),
            ],
            contact_mode: ContactMode::Bonded,
            contact_tolerance_mm: 0.1,
            fixed_body_index: 0,
            fixed_nodes: fix_a.clone(),
            fixed_dofs: vec![],
            loaded_body_index: 1,
            nodal_forces_n: loads.clone(),
            bolt_pretension_n: 0.0,
        });
        assert!(
            deg_n.is_err(),
            "N-body contact must reject degenerate Tet4 instead of silently continuing"
        );

        // 3. Respect explicit small contact_tolerance_mm (no silent 1e-3 inflation or air-gap gluing)
        let (_, ta_valid) = make_rh_tet4_box([0.0, 0.0, 0.0], [10.0, 10.0, 10.0], [1, 1, 1]);
        let (nb_gap, tb_gap) = make_rh_tet4_box([0.0, 10.0008, 0.0], [10.0, 10.0, 10.0], [1, 1, 1]);
        let gap_small = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: steel_body("A", na_ok.clone(), ta_valid.clone()),
            body_b: steel_body("B_gap", nb_gap, tb_gap),
            contact_mode: ContactMode::Bonded,
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 5e-4, // gap is 8e-4 > 5e-4, must NOT inflate tol to 1e-3!
            contact_area_mm2: 100.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fix_a.clone(),
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n: loads.clone(),
        });
        assert!(
            gap_small.is_err(),
            "0.0008 mm air gap with contact_tolerance_mm = 0.0005 must NOT be glued by silent 1e-3 floor"
        );

        // 4. Non-conforming touching faces (2x1x2 vs 3x1x3, gap = 0.0 mm) MUST pair cleanly
        //    even under tight contact_tolerance_mm = 0.05 mm!
        let (na_nc, ta_nc) = make_rh_tet4_box([0.0, 0.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
        let (nb_nc, tb_nc) = make_rh_tet4_box([0.0, 10.0, 0.0], [20.0, 10.0, 20.0], [3, 1, 3]);
        let fix_nc: Vec<usize> = na_nc
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let top_nc: Vec<usize> = nb_nc
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[1] - 20.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let fp_nc = -10_000.0 / (top_nc.len() as f64);
        let loads_nc: Vec<(usize, [f64; 3])> =
            top_nc.iter().map(|&i| (i, [0.0, fp_nc, 0.0])).collect();
        let nc_res = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: steel_body("A_nc", na_nc, ta_nc),
            body_b: steel_body("B_nc", nb_nc, tb_nc),
            contact_mode: ContactMode::Bonded,
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.05,
            contact_area_mm2: 400.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fix_nc,
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n: loads_nc,
        })
        .expect("non-conforming touching faces should pair within 0.05 mm");
        assert!(
            nc_res.active_contact_pairs >= 16,
            "All 16 mating nodes on 3x3 face must pair via surface projection, got {}",
            nc_res.active_contact_pairs
        );
        assert!(
            ((nc_res.transmitted_normal_force_n - 10_000.0) / 10_000.0).abs() < 0.03,
            "Non-conforming touching interface must transmit full 10,000 N, got {:.1} N",
            nc_res.transmitted_normal_force_n
        );
    }

    #[test]
    fn nbody_explicit_pretension_stack_isolation_and_2mm_air_gap_rejection() {
        // 1. Explicit per-interface pretension on 3-body Base + Flange + Guide targeting ONLY (0, 2)
        let (n0, t0) = make_rh_tet4_box([0.0, 0.0, 0.0], [40.0, 10.0, 20.0], [4, 1, 2]);
        let (n1, t1) = make_rh_tet4_box([0.0, 10.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
        let (n2, t2) = make_rh_tet4_box([22.0, 10.0, 0.0], [18.0, 10.0, 20.0], [2, 1, 2]);
        let fix_0: Vec<usize> = n0
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let base_input = NBodyContactInput {
            bodies: vec![
                steel_body("Base", n0, t0),
                steel_body("Flange1", n1, t1),
                steel_body("Flange2", n2, t2),
            ],
            contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
            contact_tolerance_mm: 0.1,
            fixed_body_index: 0,
            fixed_nodes: fix_0,
            fixed_dofs: vec![],
            loaded_body_index: 1,
            nodal_forces_n: vec![],
            bolt_pretension_n: 0.0,
        };
        let res_only_02 = solve_nbody_contact_fem_with_pretensions(
            &base_input,
            &[InterfaceBoltPretension {
                body_a_index: 0,
                body_b_index: 2,
                pretension_n: 6_000.0,
            }],
        )
        .expect("explicit pretension on (0, 2)");
        assert!(res_only_02.converged);
        let i01 = res_only_02
            .interfaces
            .iter()
            .find(|i| i.body_a_index == 0 && i.body_b_index == 1)
            .expect("0-1");
        let i02 = res_only_02
            .interfaces
            .iter()
            .find(|i| i.body_a_index == 0 && i.body_b_index == 2)
            .expect("0-2");
        assert!(
            i01.normal_force_n < 1.0,
            "0-1 must stay unloaded, got {:.1}",
            i01.normal_force_n
        );
        assert!(
            ((i02.normal_force_n - 6_000.0) / 6_000.0).abs() < 0.05,
            "0-2 must carry ~6,000 N, got {:.1}",
            i02.normal_force_n
        );

        // Missing target interface (1, 2) must fail closed
        assert!(solve_nbody_contact_fem_with_pretensions(
            &base_input,
            &[InterfaceBoltPretension {
                body_a_index: 1,
                body_b_index: 2,
                pretension_n: 5_000.0,
            }],
        )
        .is_err());

        // Ambiguous fixed_body_index == loaded_body_index with multiple interfaces & nonzero pretension must fail closed
        let mut ambig_input = base_input.clone();
        ambig_input.loaded_body_index = 0;
        ambig_input.bolt_pretension_n = 5_000.0;
        assert!(solve_nbody_contact_fem(&ambig_input).is_err());

        // 2. 3-body vertical stack (0-1-2) with explicit pretension ONLY on (0, 1):
        //    interface (0, 1) carries ~8,000 N while unbolted upper interface (1, 2) stays ~0 N!
        let (s0, st0) = make_rh_tet4_box([0.0, 0.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
        let (s1, st1) = make_rh_tet4_box([0.0, 10.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
        let (s2, st2) = make_rh_tet4_box([0.0, 20.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
        let sfix: Vec<usize> = s0
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let stack_input = NBodyContactInput {
            bodies: vec![
                steel_body("Base", s0, st0),
                steel_body("Middle", s1, st1),
                steel_body("Top", s2, st2),
            ],
            contact_mode: ContactMode::FrictionlessCompressionOnly,
            contact_tolerance_mm: 0.1,
            fixed_body_index: 0,
            fixed_nodes: sfix,
            fixed_dofs: vec![],
            loaded_body_index: 2,
            nodal_forces_n: vec![],
            bolt_pretension_n: 0.0,
        };
        let stack_01 = solve_nbody_contact_fem_with_pretensions(
            &stack_input,
            &[InterfaceBoltPretension {
                body_a_index: 0,
                body_b_index: 1,
                pretension_n: 8_000.0,
            }],
        )
        .expect("stack explicit (0, 1) pretension");
        assert!(stack_01.converged);
        let s_i01 = stack_01
            .interfaces
            .iter()
            .find(|i| i.body_a_index == 0 && i.body_b_index == 1)
            .expect("stack 0-1");
        let s_i12 = stack_01
            .interfaces
            .iter()
            .find(|i| i.body_a_index == 1 && i.body_b_index == 2)
            .expect("stack 1-2");
        assert!(
            ((s_i01.normal_force_n - 8_000.0) / 8_000.0).abs() < 0.05,
            "Stack 0-1 must carry ~8,000 N, got {:.1}",
            s_i01.normal_force_n
        );
        assert!(
            s_i12.normal_force_n < 1.0,
            "Unbolted stack 1-2 must stay unloaded (~0 N), got {:.1}",
            s_i12.normal_force_n
        );

        // 3. 2.0 mm air gap with contact_tolerance_mm = 0.05 mm MUST produce zero bonded pairs (Err)
        let (ga, gta) = make_rh_tet4_box([0.0, 0.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
        let (gb, gtb) = make_rh_tet4_box([0.0, 12.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
        let gfix: Vec<usize> = ga
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let gtop: Vec<usize> = gb
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[1] - 22.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let air_gap_nbody = solve_nbody_contact_fem(&NBodyContactInput {
            bodies: vec![steel_body("Low", ga, gta), steel_body("High", gb, gtb)],
            contact_mode: ContactMode::Bonded,
            contact_tolerance_mm: 0.05,
            fixed_body_index: 0,
            fixed_nodes: gfix,
            fixed_dofs: vec![],
            loaded_body_index: 1,
            nodal_forces_n: gtop.iter().map(|&i| (i, [0.0, -500.0, 0.0])).collect(),
            bolt_pretension_n: 0.0,
        });
        assert!(
            air_gap_nbody.is_err(),
            "2.0 mm air gap with 0.05 mm tolerance must NEVER glue as bonded contact"
        );
    }

    #[test]
    fn nlgeom_non_converged_reports_nan_geometric_stiffening_ratio() {
        // Construct a slender beam/column: moderate transverse load converges with finite stiffening
        // ratio, whereas severe axial buckling compression stalls Newton sub-stepping without
        // element inversion -> geometric_stiffening_ratio MUST be NaN (never bogus u_lin / u_partial).
        let (nodes, tets) = make_rh_tet4_box([0.0, 0.0, 0.0], [100.0, 3.0, 6.0], [6, 1, 1]);
        let ends: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[0].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let tip: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        // Moderate load: must converge with finite geometric_stiffening_ratio > 0
        let ok_res = solve_nlgeom_fem(&NlgeomInput {
            nodes_mm: nodes.clone(),
            tets: tets.clone(),
            youngs_modulus_mpa: 20_000.0,
            poissons_ratio: 0.30,
            fixed_nodes: ends.clone(),
            fixed_dofs: vec![],
            nodal_forces_n: tip.iter().map(|&i| (i, [0.0, -25.0, 0.0])).collect(),
            num_load_steps: 4,
        })
        .expect("moderate cantilever NLGEOM solve");
        assert!(ok_res.converged);
        assert!(
            ok_res.geometric_stiffening_ratio.is_finite()
                && ok_res.geometric_stiffening_ratio > 0.5
        );

        // Severe axial buckling load well past Euler critical load with tiny lateral imperfection:
        // must either return Err or Ok with converged == false and geometric_stiffening_ratio.is_nan()
        let mut saw_non_converged = false;
        for f_axial in [-6_000.0, -12_000.0, -24_000.0] {
            let f_per = f_axial / (tip.len() as f64);
            match solve_nlgeom_fem(&NlgeomInput {
                nodes_mm: nodes.clone(),
                tets: tets.clone(),
                youngs_modulus_mpa: 20_000.0,
                poissons_ratio: 0.30,
                fixed_nodes: ends.clone(),
                fixed_dofs: vec![],
                nodal_forces_n: tip.iter().map(|&i| (i, [f_per, -1.0, 0.0])).collect(),
                num_load_steps: 1,
            }) {
                Ok(res) if !res.converged => {
                    assert!(
                        res.geometric_stiffening_ratio.is_nan(),
                        "Non-converged NLGEOM must report NaN geometric_stiffening_ratio, got {}",
                        res.geometric_stiffening_ratio
                    );
                    saw_non_converged = true;
                    break;
                }
                Ok(_) | Err(_) => {}
            }
        }
        assert!(
            saw_non_converged,
            "Test should exercise the non-converged NLGEOM branch and verify NaN stiffening ratio"
        );
    }

    #[test]
    fn contact_history_metadata_and_serde_defaults_are_backwards_compatible() {
        let (na, ta) = make_rh_tet4_box([0.0, 0.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
        let (nb, tb) = make_rh_tet4_box([0.0, 10.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
        let fix_a: Vec<usize> = na
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let top_b: Vec<usize> = nb
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[1] - 20.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let loads: Vec<(usize, [f64; 3])> =
            top_b.iter().map(|&i| (i, [100.0, -1_000.0, 0.0])).collect();

        let (r2, d2) = solve_multibody_contact_fem_with_diagnostics(
            &MultiBodyContactInput {
                body_a: steel_body("A", na.clone(), ta.clone()),
                body_b: steel_body("B", nb.clone(), tb.clone()),
                contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
                contact_normal_a_to_b: [0.0, 1.0, 0.0],
                contact_tolerance_mm: 0.1,
                contact_area_mm2: 400.0,
                bolt_pretension_n: 0.0,
                fixed_nodes_a: fix_a.clone(),
                fixed_dofs_a: vec![],
                fixed_dofs_b: vec![],
                nodal_forces_b_n: loads.clone(),
            },
            200.0,
        )
        .expect("single-shot 2B");
        assert_eq!(
            r2.contact_history_model,
            CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED
        );
        assert!(!r2.path_history_supported);
        assert!(!r2.contact_model_caveats.is_empty());
        assert_eq!(d2.max_plastic_slip_mm, 0.0);
        assert_eq!(d2.max_cumulative_plastic_slip_path_mm, 0.0);
        assert_eq!(d2.max_stick_origin_shift_mm, 0.0);

        let rn = solve_nbody_contact_fem(&NBodyContactInput {
            bodies: vec![steel_body("A", na, ta), steel_body("B", nb, tb)],
            contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
            contact_tolerance_mm: 0.1,
            fixed_body_index: 0,
            fixed_nodes: fix_a,
            fixed_dofs: vec![],
            loaded_body_index: 1,
            nodal_forces_n: loads,
            bolt_pretension_n: 0.0,
        })
        .expect("single-shot NB");
        assert_eq!(
            rn.contact_history_model,
            CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED
        );
        assert!(!rn.path_history_supported);
        assert!(!rn.contact_model_caveats.is_empty());

        // Legacy JSON missing new #[serde(default)] fields must still deserialize cleanly!
        let mut val_2b = serde_json::to_value(&r2).expect("to_value 2B");
        if let Some(obj) = val_2b.as_object_mut() {
            obj.remove("contact_history_model");
            obj.remove("path_history_supported");
            obj.remove("contact_model_caveats");
        }
        let legacy_2b: MultiBodyContactResult =
            serde_json::from_value(val_2b).expect("legacy 2B deserialize");
        assert_eq!(
            legacy_2b.contact_history_model,
            CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED
        );
        assert!(!legacy_2b.path_history_supported);

        let mut val_nb = serde_json::to_value(&rn).expect("to_value NB");
        if let Some(obj) = val_nb.as_object_mut() {
            obj.remove("contact_history_model");
            obj.remove("path_history_supported");
            obj.remove("contact_model_caveats");
        }
        let legacy_nb: NBodyContactResult =
            serde_json::from_value(val_nb).expect("legacy NB deserialize");
        assert_eq!(
            legacy_nb.contact_history_model,
            CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED
        );
        assert!(!legacy_nb.path_history_supported);
    }
}
