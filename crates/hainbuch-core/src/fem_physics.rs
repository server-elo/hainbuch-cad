//! Advanced Multiphysics FEM Solvers for Hainbuch CAD:
//! 1. **3D Steady-State Heat Conduction** (`Tet4`, Dirichlet fixed temperatures, Neumann heat flux,
//!    Robin convective boundaries, volumetric heat generation) solved via Direct Sparse $LDL^T$.
//! 2. **3D Linear Eigenvalue Buckling** ($K \phi = -\lambda K_G \phi$) using exact `Tet4` geometric
//!    (initial-stress) stiffness $K_G = \int_\Omega G^T (I_3 \otimes \sigma_0) G \, dV$ and
//!    inverse-iteration subspace extraction with pre-factored Sparse $LDL^T$.

use crate::fem_direct::{solve_sparse_ldlt_spd, SparseLdltFactor, SparseSymCsc};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

/// Computes `Tet4` signed volume `V` (in mm^3) and shape-function spatial gradients `dN/dx, dN/dy, dN/dz` (1/mm).
/// Returns `None` for degenerate/inverted tetrahedra.
fn tet4_vol_and_grads(pts: [[f64; 3]; 4]) -> Option<(f64, [[f64; 3]; 4])> {
    let [p0, p1, p2, p3] = pts;
    let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let e3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];

    // Jacobian columns are [e1, e2, e3]; det(J) = e1 . (e2 x e3)
    let c00 = e2[1] * e3[2] - e2[2] * e3[1];
    let c01 = e2[2] * e3[0] - e2[0] * e3[2];
    let c02 = e2[0] * e3[1] - e2[1] * e3[0];
    let det = e1[0] * c00 + e1[1] * c01 + e1[2] * c02;
    if !det.is_finite() || det.abs() < 1e-12 {
        return None;
    }
    let inv_det = 1.0 / det;
    let vol = det.abs() / 6.0;

    // Rows of J^{-1} give gradients of N1, N2, N3; grad(N0) = -(grad(N1)+grad(N2)+grad(N3))
    let g1 = [c00 * inv_det, c01 * inv_det, c02 * inv_det];
    let g2 = [
        (e3[1] * e1[2] - e3[2] * e1[1]) * inv_det,
        (e3[2] * e1[0] - e3[0] * e1[2]) * inv_det,
        (e3[0] * e1[1] - e3[1] * e1[0]) * inv_det,
    ];
    let g3 = [
        (e1[1] * e2[2] - e1[2] * e2[1]) * inv_det,
        (e1[2] * e2[0] - e1[0] * e2[2]) * inv_det,
        (e1[0] * e2[1] - e1[1] * e2[0]) * inv_det,
    ];
    let g0 = [
        -(g1[0] + g2[0] + g3[0]),
        -(g1[1] + g2[1] + g3[1]),
        -(g1[2] + g2[2] + g3[2]),
    ];
    Some((vol, [g0, g1, g2, g3]))
}

fn tri_area_mm2(p0: [f64; 3], p1: [f64; 3], p2: [f64; 3]) -> f64 {
    let a = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let b = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let cx = a[1] * b[2] - a[2] * b[1];
    let cy = a[2] * b[0] - a[0] * b[2];
    let cz = a[0] * b[1] - a[1] * b[0];
    0.5 * (cx * cx + cy * cy + cz * cz).sqrt()
}

// ============================================================================
// 1. 3D STEADY-STATE THERMAL ANALYSIS (CONDUCTION + CONVECTION + HEAT FLUX)
// ============================================================================

/// Fixed temperature (Dirichlet) boundary condition on a set of mesh nodes.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalDirichletBc {
    pub node_indices: Vec<usize>,
    pub temperature_c: f64,
}

/// Convective (Robin) surface boundary condition: `q'' = h * (T - T_ambient)` on surface triangles.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalConvectionBc {
    pub surface_tris: Vec<[usize; 3]>,
    /// Heat transfer coefficient in `W / (m^2 * K)`.
    pub h_w_m2k: f64,
    pub t_ambient_c: f64,
}

/// Prescribed surface heat flux (Neumann) boundary condition in `W / m^2` (positive = heat into body).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalHeatFluxBc {
    pub surface_tris: Vec<[usize; 3]>,
    pub flux_w_m2: f64,
}

/// Input specification for 3D steady-state thermal finite element analysis on a `Tet4` mesh.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalAnalysisInput {
    /// Mesh node coordinates in millimeters.
    pub nodes_mm: Vec<[f64; 3]>,
    /// 0-based `Tet4` element connectivity.
    pub tets: Vec<[usize; 4]>,
    /// Isotropic thermal conductivity `k` in `W / (m * K)` (e.g. 42CrMo4 steel ~42, Al6061 ~167).
    pub conductivity_w_mk: f64,
    /// Optional uniform internal volumetric heat generation `q_dot` in `W / m^3`.
    pub internal_heat_w_m3: f64,
    pub dirichlet_bcs: Vec<ThermalDirichletBc>,
    pub convection_bcs: Vec<ThermalConvectionBc>,
    pub heat_flux_bcs: Vec<ThermalHeatFluxBc>,
}

/// Output of 3D steady-state thermal analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermalAnalysisResult {
    pub temperatures_c: Vec<f64>,
    pub min_temp_c: f64,
    pub max_temp_c: f64,
    /// Element heat flux vectors `[qx, qy, qz]` in `W / m^2` (`q = -k * grad(T)`).
    pub element_flux_w_m2: Vec<[f64; 3]>,
    pub max_heat_flux_w_m2: f64,
    pub relative_residual: f64,
    pub dof_count: usize,
}

/// Solves 3D steady-state heat conduction `K_th * T = Q` on a `Tet4` mesh using Direct Sparse $LDL^T$.
pub fn solve_steady_state_thermal(
    input: &ThermalAnalysisInput,
) -> Result<ThermalAnalysisResult, String> {
    let n = input.nodes_mm.len();
    if n < 4 || input.tets.is_empty() {
        return Err("Thermal FEM requires at least 4 nodes and 1 Tet4 element".into());
    }
    if !input.conductivity_w_mk.is_finite() || input.conductivity_w_mk <= 0.0 {
        return Err("Thermal conductivity must be finite and > 0 W/(m*K)".into());
    }

    // Consistent mm-W-K units:
    // k [W/(m*K)] = k * 1e-3 [W/(mm*K)]
    // h [W/(m^2*K)] = h * 1e-6 [W/(mm^2*K)]
    // q'' [W/m^2] = q'' * 1e-6 [W/mm^2]
    // q_dot [W/m^3] = q_dot * 1e-9 [W/mm^3]
    let k_mm = input.conductivity_w_mk * 1e-3;
    let q_dot_mm = input.internal_heat_w_m3 * 1e-9;

    // Collect Dirichlet map first for exact symmetric elimination
    let mut fixed_t: HashMap<usize, f64> = HashMap::new();
    for bc in &input.dirichlet_bcs {
        if !bc.temperature_c.is_finite() {
            return Err("Thermal Dirichlet temperature must be finite".into());
        }
        for &nid in &bc.node_indices {
            if nid < n {
                fixed_t.insert(nid, bc.temperature_c);
            }
        }
    }
    let has_convection = input
        .convection_bcs
        .iter()
        .any(|c| c.h_w_m2k > 0.0 && !c.surface_tris.is_empty());
    if fixed_t.is_empty() && !has_convection {
        return Err(
            "Thermal problem is singular: specify at least one fixed temperature or convection BC"
                .into(),
        );
    }

    let mut raw_triplets: Vec<(usize, usize, f64)> = Vec::with_capacity(input.tets.len() * 10);
    let mut rhs = vec![0.0_f64; n];

    // Assemble Tet4 conduction stiffness and volumetric heat load
    let mut valid_elems = 0usize;
    for &tet in &input.tets {
        if tet.iter().any(|&id| id >= n) {
            return Err("Tet4 node index out of bounds".into());
        }
        let pts = [
            input.nodes_mm[tet[0]],
            input.nodes_mm[tet[1]],
            input.nodes_mm[tet[2]],
            input.nodes_mm[tet[3]],
        ];
        let Some((vol, grads)) = tet4_vol_and_grads(pts) else {
            continue;
        };
        valid_elems += 1;
        for a in 0..4 {
            for b in a..4 {
                let dot = grads[a][0] * grads[b][0]
                    + grads[a][1] * grads[b][1]
                    + grads[a][2] * grads[b][2];
                let val = k_mm * vol * dot;
                raw_triplets.push((tet[a], tet[b], val));
            }
            if q_dot_mm != 0.0 {
                rhs[tet[a]] += q_dot_mm * vol * 0.25;
            }
        }
    }
    if valid_elems == 0 {
        return Err("All Tet4 elements are degenerate".into());
    }

    // Assemble Robin convective surface triangles
    for conv in &input.convection_bcs {
        if !conv.h_w_m2k.is_finite() || conv.h_w_m2k < 0.0 || !conv.t_ambient_c.is_finite() {
            return Err("Invalid thermal convection parameters".into());
        }
        let h_mm = conv.h_w_m2k * 1e-6;
        if h_mm == 0.0 {
            continue;
        }
        for &tri in &conv.surface_tris {
            if tri.iter().any(|&id| id >= n) {
                continue;
            }
            let area = tri_area_mm2(
                input.nodes_mm[tri[0]],
                input.nodes_mm[tri[1]],
                input.nodes_mm[tri[2]],
            );
            if area <= 1e-12 {
                continue;
            }
            let diag = h_mm * area / 6.0;
            let off = h_mm * area / 12.0;
            let load = h_mm * area * conv.t_ambient_c / 3.0;
            for a in 0..3 {
                rhs[tri[a]] += load;
                raw_triplets.push((tri[a], tri[a], diag));
                for b in (a + 1)..3 {
                    raw_triplets.push((tri[a], tri[b], off));
                }
            }
        }
    }

    // Assemble Neumann surface heat flux triangles
    for hf in &input.heat_flux_bcs {
        if !hf.flux_w_m2.is_finite() {
            return Err("Invalid thermal heat flux".into());
        }
        let q_mm = hf.flux_w_m2 * 1e-6;
        for &tri in &hf.surface_tris {
            if tri.iter().any(|&id| id >= n) {
                continue;
            }
            let area = tri_area_mm2(
                input.nodes_mm[tri[0]],
                input.nodes_mm[tri[1]],
                input.nodes_mm[tri[2]],
            );
            let load = q_mm * area / 3.0;
            for &nid in &tri {
                rhs[nid] += load;
            }
        }
    }

    // Exact symmetric Dirichlet elimination so fixed temperatures hold to machine precision
    let mut final_triplets: Vec<(usize, usize, f64)> = Vec::with_capacity(raw_triplets.len() + n);
    for &(r0, c0, v) in &raw_triplets {
        let r_fixed = fixed_t.get(&r0).copied();
        let c_fixed = fixed_t.get(&c0).copied();
        match (r_fixed, c_fixed) {
            (None, None) => final_triplets.push((r0, c0, v)),
            (None, Some(tc)) => {
                rhs[r0] -= v * tc;
            }
            (Some(tr), None) => {
                rhs[c0] -= v * tr;
            }
            (Some(_), Some(_)) => {}
        }
    }
    for (&nid, &t_val) in &fixed_t {
        final_triplets.push((nid, nid, 1.0));
        rhs[nid] = t_val;
    }

    let k_mat = SparseSymCsc::from_triplets(n, &final_triplets);
    let (temps, rel_res, _nnz) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;

    // Post-process element heat flux q = -k * grad(T) in W/m^2
    let mut min_t = f64::INFINITY;
    let mut max_t = f64::NEG_INFINITY;
    for &t in &temps {
        min_t = min_t.min(t);
        max_t = max_t.max(t);
    }

    let mut elem_flux = Vec::with_capacity(input.tets.len());
    let mut max_flux = 0.0_f64;
    for &tet in &input.tets {
        let pts = [
            input.nodes_mm[tet[0]],
            input.nodes_mm[tet[1]],
            input.nodes_mm[tet[2]],
            input.nodes_mm[tet[3]],
        ];
        if let Some((_vol, grads)) = tet4_vol_and_grads(pts) {
            // grad(T) in K/mm -> convert to K/m by * 1000.0
            let mut gx = 0.0;
            let mut gy = 0.0;
            let mut gz = 0.0;
            for a in 0..4 {
                let ta = temps[tet[a]];
                gx += grads[a][0] * ta;
                gy += grads[a][1] * ta;
                gz += grads[a][2] * ta;
            }
            let scale = -input.conductivity_w_mk * 1000.0;
            let qv = [scale * gx, scale * gy, scale * gz];
            let qmag = (qv[0] * qv[0] + qv[1] * qv[1] + qv[2] * qv[2]).sqrt();
            max_flux = max_flux.max(qmag);
            elem_flux.push(qv);
        } else {
            elem_flux.push([0.0, 0.0, 0.0]);
        }
    }

    Ok(ThermalAnalysisResult {
        temperatures_c: temps,
        min_temp_c: min_t,
        max_temp_c: max_t,
        element_flux_w_m2: elem_flux,
        max_heat_flux_w_m2: max_flux,
        relative_residual: rel_res,
        dof_count: n,
    })
}

// ============================================================================
// 2. 3D LINEAR EIGENVALUE BUCKLING ANALYSIS (K * phi = -lambda * K_G * phi)
// ============================================================================

/// Input for 3D linear eigenvalue buckling analysis on a `Tet4` mesh.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BucklingAnalysisInput {
    pub nodes_mm: Vec<[f64; 3]>,
    pub tets: Vec<[usize; 4]>,
    /// Young's modulus in MPa (`N / mm^2`).
    pub youngs_modulus_mpa: f64,
    /// Poisson's ratio (`0 < nu < 0.49`).
    pub poissons_ratio: f64,
    /// Fixed (clamped) node indices (`ux = uy = uz = 0`).
    pub fixed_nodes: Vec<usize>,
    /// Applied nodal force loads `(node_index, [fx, fy, fz] in N)`.
    pub nodal_forces_n: Vec<(usize, [f64; 3])>,
    /// Number of lowest buckling modes to extract (1..=6).
    pub num_modes: usize,
}

/// Single extracted linear buckling eigenmode.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BucklingMode {
    /// Critical buckling load multiplier `lambda_cr` (`P_cr = lambda_cr * P_applied`).
    pub load_factor: f64,
    /// Normalized 3D buckling mode displacement vector (length `3 * num_nodes`).
    pub mode_shape: Vec<f64>,
}

/// Output of 3D linear eigenvalue buckling analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BucklingAnalysisResult {
    /// Lowest positive critical buckling load factor (`> 1.0` means safe against linear buckling).
    pub critical_load_factor: f64,
    pub buckling_safe: bool,
    pub pre_buckling_max_disp_mm: f64,
    pub modes: Vec<BucklingMode>,
    pub dof_count: usize,
}

fn isotropic_d_matrix(e_mpa: f64, nu: f64) -> [[f64; 6]; 6] {
    let c = e_mpa / ((1.0 + nu) * (1.0 - 2.0 * nu));
    let d11 = c * (1.0 - nu);
    let d12 = c * nu;
    let g = c * (1.0 - 2.0 * nu) * 0.5;
    [
        [d11, d12, d12, 0.0, 0.0, 0.0],
        [d12, d11, d12, 0.0, 0.0, 0.0],
        [d12, d12, d11, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, g, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, g, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, g],
    ]
}

fn tet4_b_matrix(grads: &[[f64; 3]; 4]) -> [[f64; 12]; 6] {
    let mut b = [[0.0_f64; 12]; 6];
    for (a, &[gx, gy, gz]) in grads.iter().enumerate() {
        let c = 3 * a;
        b[0][c] = gx;
        b[1][c + 1] = gy;
        b[2][c + 2] = gz;
        b[3][c] = gy;
        b[3][c + 1] = gx;
        b[4][c + 1] = gz;
        b[4][c + 2] = gy;
        b[5][c] = gz;
        b[5][c + 2] = gx;
    }
    b
}

/// Solves 3D linear eigenvalue buckling `K * phi = -lambda * K_G * phi` on a `Tet4` mesh:
/// 1. Assembles elastic stiffness `K` with exact symmetric Dirichlet elimination.
/// 2. Factorizes `K` once via Direct Sparse $LDL^T$ and solves pre-buckling displacement `u_0`.
/// 3. Computes element Cauchy stresses `sigma_0` and exact geometric stiffness `K_G`.
/// 4. Extracts the smallest positive buckling load factors `lambda_cr` via `K`-orthogonal
///    inverse iteration on `A = K^{-1} (-K_G)` (largest positive eigenvalues `mu = 1 / lambda_cr`).
pub fn solve_linear_buckling(
    input: &BucklingAnalysisInput,
) -> Result<BucklingAnalysisResult, String> {
    let n_nodes = input.nodes_mm.len();
    let n_dof = n_nodes * 3;
    if n_nodes < 4 || input.tets.is_empty() {
        return Err("Buckling FEM requires at least 4 nodes and 1 Tet4 element".into());
    }
    if !input.youngs_modulus_mpa.is_finite()
        || input.youngs_modulus_mpa <= 0.0
        || !input.poissons_ratio.is_finite()
        || input.poissons_ratio <= 0.0
        || input.poissons_ratio >= 0.495
    {
        return Err("Invalid Young's modulus or Poisson's ratio for buckling analysis".into());
    }
    if input.fixed_nodes.is_empty() {
        return Err("Buckling FEM requires at least one fixed support node".into());
    }
    if input.nodal_forces_n.is_empty() {
        return Err("Buckling FEM requires non-zero applied loads".into());
    }

    let mut fixed_dofs: HashSet<usize> = HashSet::new();
    for &nid in &input.fixed_nodes {
        if nid < n_nodes {
            fixed_dofs.insert(3 * nid);
            fixed_dofs.insert(3 * nid + 1);
            fixed_dofs.insert(3 * nid + 2);
        }
    }

    let d_mat = isotropic_d_matrix(input.youngs_modulus_mpa, input.poissons_ratio);
    let mut k_triplets: Vec<(usize, usize, f64)> = Vec::with_capacity(input.tets.len() * 78);

    // Precompute element geometry + B matrices once
    struct ElemCache {
        tet: [usize; 4],
        vol: f64,
        grads: [[f64; 3]; 4],
        b: [[f64; 12]; 6],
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
        let Some((vol, grads)) = tet4_vol_and_grads(pts) else {
            continue;
        };
        let b = tet4_b_matrix(&grads);
        // Compute DB = D * B (6x12)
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
        let dofs: [usize; 12] = [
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
        for i in 0..12 {
            if fixed_dofs.contains(&dofs[i]) {
                continue;
            }
            for j in i..12 {
                if fixed_dofs.contains(&dofs[j]) {
                    continue;
                }
                let mut ke = 0.0;
                for m in 0..6 {
                    ke += b[m][i] * db[m][j];
                }
                ke *= vol;
                if ke.abs() > 0.0 {
                    k_triplets.push((dofs[i], dofs[j], ke));
                }
            }
        }
        elems.push(ElemCache { tet, vol, grads, b });
    }
    if elems.is_empty() {
        return Err("All Tet4 elements are degenerate".into());
    }
    for &fd in &fixed_dofs {
        k_triplets.push((fd, fd, 1.0));
    }

    let mut f_vec = vec![0.0_f64; n_dof];
    let mut f_norm_sq = 0.0_f64;
    for &(nid, f) in &input.nodal_forces_n {
        if nid < n_nodes {
            for (c, &fc) in f.iter().enumerate() {
                let d = 3 * nid + c;
                if !fixed_dofs.contains(&d) && fc.is_finite() {
                    f_vec[d] += fc;
                }
            }
        }
    }
    for &v in &f_vec {
        f_norm_sq += v * v;
    }
    if f_norm_sq < 1e-18 {
        return Err("Net applied buckling load on free DOFs is zero".into());
    }

    // Step 1: Factorize K once via Sparse LDL^T & verify strict SPD before solving pre-buckling u_0
    let k_mat = SparseSymCsc::from_triplets(n_dof, &k_triplets);
    let factor = SparseLdltFactor::factorize(&k_mat)?;
    if !factor.is_spd() {
        return Err(
            "Elastic stiffness matrix K is not symmetric positive definite (SPD) for buckling"
                .into(),
        );
    }
    let mut u0 = factor.solve(&f_vec);
    // 1 step of iterative refinement for high precision
    let ku0 = k_mat.matvec(&u0);
    let r0: Vec<f64> = f_vec.iter().zip(&ku0).map(|(a, b)| a - b).collect();
    let du0 = factor.solve(&r0);
    for (u, du) in u0.iter_mut().zip(&du0) {
        *u += *du;
    }
    let pre_max_disp = (0..n_nodes)
        .map(|i| {
            let ux = u0[3 * i];
            let uy = u0[3 * i + 1];
            let uz = u0[3 * i + 2];
            (ux * ux + uy * uy + uz * uz).sqrt()
        })
        .fold(0.0_f64, f64::max);

    // Step 2: Assemble negative geometric stiffness M_g = -K_G on free DOFs
    // Element contribution: K_G[3a+c, 3b+c] = V_e * (grad N_a)^T * sigma_0 * (grad N_b)
    // So M_g = -K_G has positive Rayleigh quotient for compressive stresses (sigma < 0)!
    let mut neg_kg_triplets: Vec<(usize, usize, f64)> = Vec::with_capacity(elems.len() * 30);
    for el in &elems {
        let ue: [f64; 12] = [
            u0[3 * el.tet[0]],
            u0[3 * el.tet[0] + 1],
            u0[3 * el.tet[0] + 2],
            u0[3 * el.tet[1]],
            u0[3 * el.tet[1] + 1],
            u0[3 * el.tet[1] + 2],
            u0[3 * el.tet[2]],
            u0[3 * el.tet[2] + 1],
            u0[3 * el.tet[2] + 2],
            u0[3 * el.tet[3]],
            u0[3 * el.tet[3] + 1],
            u0[3 * el.tet[3] + 2],
        ];
        // Strain eps = B * u_e
        let mut eps = [0.0_f64; 6];
        for i in 0..6 {
            let mut s = 0.0;
            for j in 0..12 {
                s += el.b[i][j] * ue[j];
            }
            eps[i] = s;
        }
        // Stress sigma = D * eps -> [sxx, syy, szz, txy, tyz, txz]
        let mut sig = [0.0_f64; 6];
        for i in 0..6 {
            let mut s = 0.0;
            for j in 0..6 {
                s += d_mat[i][j] * eps[j];
            }
            sig[i] = s;
        }
        let s_mat = [
            [sig[0], sig[3], sig[5]],
            [sig[3], sig[1], sig[4]],
            [sig[5], sig[4], sig[2]],
        ];

        for a in 0..4 {
            let ga = el.grads[a];
            let sga = [
                s_mat[0][0] * ga[0] + s_mat[0][1] * ga[1] + s_mat[0][2] * ga[2],
                s_mat[1][0] * ga[0] + s_mat[1][1] * ga[1] + s_mat[1][2] * ga[2],
                s_mat[2][0] * ga[0] + s_mat[2][1] * ga[1] + s_mat[2][2] * ga[2],
            ];
            for b in a..4 {
                let gb = el.grads[b];
                let kg_ab = el.vol * (gb[0] * sga[0] + gb[1] * sga[1] + gb[2] * sga[2]);
                let neg_val = -kg_ab;
                if neg_val.abs() < 1e-20 {
                    continue;
                }
                for c in 0..3 {
                    let da = 3 * el.tet[a] + c;
                    let db = 3 * el.tet[b] + c;
                    if !fixed_dofs.contains(&da) && !fixed_dofs.contains(&db) {
                        neg_kg_triplets.push((da, db, neg_val));
                    }
                }
            }
        }
    }
    let neg_kg = SparseSymCsc::from_triplets(n_dof, &neg_kg_triplets);

    // Step 3: Extract largest positive eigenvalues mu of K^{-1} (-K_G) via a K-orthonormal
    // Lanczos / Krylov subspace + symmetric Jacobi Rayleigh-Ritz diagonalization.
    // Unlike single-vector power iteration, Krylov Rayleigh-Ritz handles STRONGLY INDEFINITE
    // (-K_G) (e.g. transverse bending or torsion where |mu_neg| >= mu_pos) cleanly and always
    // finds the exact smallest positive compressive buckling load factor lambda_cr = 1 / mu_pos!
    let target_modes = input.num_modes.clamp(1, 6);
    let free_count = n_dof.saturating_sub(fixed_dofs.len());
    let subspace_dim = free_count.min((target_modes * 6).max(24)).min(48);

    // Build K-orthonormal Krylov basis V = [v_0, v_1, ..., v_{m-1}] with KV = [K*v_0, ...]
    let mut basis_v: Vec<Vec<f64>> = Vec::with_capacity(subspace_dim);
    let mut basis_kv: Vec<Vec<f64>> = Vec::with_capacity(subspace_dim);

    let k_orth_norm =
        |vec_v: &mut [f64], prev_v: &[Vec<f64>], prev_kv: &[Vec<f64>]| -> Option<Vec<f64>> {
            // Double classical Gram-Schmidt in the K-inner product for full numerical orthogonality
            for _pass in 0..2 {
                for (phi, kphi) in prev_v.iter().zip(prev_kv.iter()) {
                    let proj: f64 = vec_v.iter().zip(kphi).map(|(a, b)| a * b).sum();
                    for (vi, pi) in vec_v.iter_mut().zip(phi) {
                        *vi -= proj * pi;
                    }
                }
                for &fd in &fixed_dofs {
                    vec_v[fd] = 0.0;
                }
            }
            let kv = k_mat.matvec(vec_v);
            let knorm_sq: f64 = vec_v.iter().zip(&kv).map(|(a, b)| a * b).sum();
            if !knorm_sq.is_finite() || knorm_sq <= 1e-28 {
                return None;
            }
            let inv = 1.0 / knorm_sq.sqrt();
            for x in vec_v.iter_mut() {
                *x *= inv;
            }
            Some(kv.into_iter().map(|x| x * inv).collect())
        };

    let mut seed: u64 = 0x9E37_79B9_7F4A_7C15;
    let mut next_random_vec = || -> Vec<f64> {
        let mut v = vec![0.0_f64; n_dof];
        for (i, slot) in v.iter_mut().enumerate() {
            if fixed_dofs.contains(&i) {
                continue;
            }
            seed = seed
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            *slot = ((seed >> 11) as f64) / ((1u64 << 53) as f64) - 0.5;
        }
        v
    };

    let mut cur = next_random_vec();
    if let Some(kv0) = k_orth_norm(&mut cur, &basis_v, &basis_kv) {
        basis_v.push(cur);
        basis_kv.push(kv0);
    }
    if basis_v.is_empty() {
        return Err("Failed to initialize K-orthonormal buckling Krylov vector".into());
    }
    while basis_v.len() < subspace_dim {
        let Some(last) = basis_v.last() else {
            break;
        };
        let rhs_g = neg_kg.matvec(last);
        let mut w = factor.solve(&rhs_g);
        for &fd in &fixed_dofs {
            w[fd] = 0.0;
        }
        let next_kv = match k_orth_norm(&mut w, &basis_v, &basis_kv) {
            Some(kv) => Some((w, kv)),
            None => {
                // Invariant subspace hit: restart with a fresh deterministic random vector
                let mut r = next_random_vec();
                k_orth_norm(&mut r, &basis_v, &basis_kv).map(|kv| (r, kv))
            }
        };
        match next_kv {
            Some((v_new, kv_new)) => {
                basis_v.push(v_new);
                basis_kv.push(kv_new);
            }
            None => break,
        }
    }

    let m = basis_v.len();
    if m == 0 {
        return Err("Failed to build buckling Krylov subspace".into());
    }

    // Form projected symmetric matrix H[i][j] = v_i^T (-K_G) v_j (m x m)
    let neg_kg_v: Vec<Vec<f64>> = basis_v.iter().map(|v| neg_kg.matvec(v)).collect();
    let mut h_mat = vec![vec![0.0_f64; m]; m];
    for i in 0..m {
        for j in i..m {
            let val: f64 = basis_v[i]
                .iter()
                .zip(&neg_kg_v[j])
                .map(|(a, b)| a * b)
                .sum();
            h_mat[i][j] = val;
            h_mat[j][i] = val;
        }
    }

    // Scale-relative Jacobi eigendecomposition of H = Q * diag(mu) * Q^T
    let h_scale = h_mat
        .iter()
        .flat_map(|row| row.iter())
        .map(|v| v.abs())
        .fold(0.0_f64, f64::max)
        .max(1e-30);
    let jacobi_tol = 1e-12 * h_scale;
    let mut q_mat = vec![vec![0.0_f64; m]; m];
    for (i, row) in q_mat.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    let max_sweeps = 60 * m * m.max(1);
    for _ in 0..max_sweeps {
        let mut p = 0usize;
        let mut q = 0usize;
        let mut max_off = 0.0_f64;
        for (i, row) in h_mat.iter().enumerate() {
            for (j, &val) in row.iter().enumerate().skip(i + 1) {
                let a = val.abs();
                if a > max_off {
                    max_off = a;
                    p = i;
                    q = j;
                }
            }
        }
        if max_off <= jacobi_tol {
            break;
        }
        let app = h_mat[p][p];
        let aqq = h_mat[q][q];
        let apq = h_mat[p][q];
        let tau = (aqq - app) / (2.0 * apq);
        let t = if tau >= 0.0 {
            1.0 / (tau + (1.0 + tau * tau).sqrt())
        } else {
            -1.0 / (-tau + (1.0 + tau * tau).sqrt())
        };
        let c = 1.0 / (1.0 + t * t).sqrt();
        let s = t * c;

        h_mat[p][p] = app - t * apq;
        h_mat[q][q] = aqq + t * apq;
        h_mat[p][q] = 0.0;
        h_mat[q][p] = 0.0;
        for k in 0..m {
            if k == p || k == q {
                continue;
            }
            let hkp = h_mat[k][p];
            let hkq = h_mat[k][q];
            h_mat[k][p] = c * hkp - s * hkq;
            h_mat[p][k] = h_mat[k][p];
            h_mat[k][q] = s * hkp + c * hkq;
            h_mat[q][k] = h_mat[k][q];
        }
        for row in &mut q_mat {
            let rkp = row[p];
            let rkq = row[q];
            row[p] = c * rkp - s * rkq;
            row[q] = s * rkp + c * rkq;
        }
    }

    // Collect strictly positive eigenvalues mu = 1 / lambda_cr (scale-relative cutoff)
    let pos_cutoff = (1e-10 * h_scale).max(1e-18);
    let mut pos_eigs: Vec<(f64, usize)> = (0..m)
        .filter_map(|i| {
            let mu = h_mat[i][i];
            (mu.is_finite() && mu > pos_cutoff).then_some((mu, i))
        })
        .collect();
    // Largest positive mu corresponds to SMALLEST positive critical buckling load factor lambda_cr
    pos_eigs.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap_or(std::cmp::Ordering::Equal));

    let mut modes: Vec<BucklingMode> = Vec::new();
    for (mu, eig_col) in pos_eigs {
        if modes.len() >= target_modes {
            break;
        }
        let mut phi = vec![0.0_f64; n_dof];
        for r in 0..m {
            let coeff = q_mat[r][eig_col];
            if coeff.abs() < 1e-18 {
                continue;
            }
            for (dst, &vr) in phi.iter_mut().zip(&basis_v[r]) {
                *dst += coeff * vr;
            }
        }
        for &fd in &fixed_dofs {
            phi[fd] = 0.0;
        }
        // Verify eigenpair Rayleigh-Ritz residual ||(-K_G)phi - mu*K*phi|| / (mu*||K*phi||)
        let kg_phi = neg_kg.matvec(&phi);
        let k_phi = k_mat.matvec(&phi);
        let mut res_sq = 0.0_f64;
        let mut ref_sq = 0.0_f64;
        for i in 0..n_dof {
            if fixed_dofs.contains(&i) {
                continue;
            }
            let d = kg_phi[i] - mu * k_phi[i];
            res_sq += d * d;
            ref_sq += (mu * k_phi[i]).powi(2);
        }
        let rel_eig_res = if ref_sq > 1e-30 {
            (res_sq / ref_sq).sqrt()
        } else {
            f64::INFINITY
        };
        if !rel_eig_res.is_finite() || rel_eig_res > 0.25 {
            continue;
        }
        let max_amp = phi
            .iter()
            .map(|x| x.abs())
            .fold(0.0_f64, f64::max)
            .max(1e-12);
        let mode_shape = phi.into_iter().map(|x| x / max_amp).collect();
        modes.push(BucklingMode {
            load_factor: 1.0 / mu,
            mode_shape,
        });
    }

    if modes.is_empty() {
        return Err("No compressive buckling mode found (structure may be in pure tension)".into());
    }
    modes.sort_by(|a, b| {
        a.load_factor
            .partial_cmp(&b.load_factor)
            .unwrap_or(std::cmp::Ordering::Equal)
    });
    let critical = modes[0].load_factor;

    Ok(BucklingAnalysisResult {
        critical_load_factor: critical,
        buckling_safe: critical > 1.0,
        pre_buckling_max_disp_mm: pre_max_disp,
        modes,
        dof_count: n_dof,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Helper: builds a structured hexahedral block divided into 6-tet-per-hex `Tet4` mesh.
    fn make_box_tet4_mesh(
        lx: f64,
        ly: f64,
        lz: f64,
        nx: usize,
        ny: usize,
        nz: usize,
    ) -> (Vec<[f64; 3]>, Vec<[usize; 4]>) {
        let mut nodes = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
        for k in 0..=nz {
            for j in 0..=ny {
                for i in 0..=nx {
                    nodes.push([
                        lx * (i as f64) / (nx as f64),
                        ly * (j as f64) / (ny as f64),
                        lz * (k as f64) / (nz as f64),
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
                    // Kuhn 6-tet decomposition of cube (conforming across all shared faces)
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

    #[test]
    fn thermal_1d_conduction_matches_exact_analytical_linear_profile() {
        let (nodes, tets) = make_box_tet4_mesh(100.0, 20.0, 20.0, 5, 2, 2);
        let left: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[0] < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let right: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();

        let res = solve_steady_state_thermal(&ThermalAnalysisInput {
            nodes_mm: nodes.clone(),
            tets,
            conductivity_w_mk: 42.0,
            internal_heat_w_m3: 0.0,
            dirichlet_bcs: vec![
                ThermalDirichletBc {
                    node_indices: left,
                    temperature_c: 100.0,
                },
                ThermalDirichletBc {
                    node_indices: right,
                    temperature_c: 20.0,
                },
            ],
            convection_bcs: vec![],
            heat_flux_bcs: vec![],
        })
        .expect("thermal solve");

        assert!(res.relative_residual < 1e-10);
        for (i, p) in nodes.iter().enumerate() {
            let expected = 100.0 - 80.0 * (p[0] / 100.0);
            assert!(
                (res.temperatures_c[i] - expected).abs() < 1e-6,
                "Node {i} at x={}: expected {expected:.4}, got {:.4}",
                p[0],
                res.temperatures_c[i]
            );
        }
        // Exact Fourier heat flux q_x = -k * dT/dx = -42 * (-80 / 0.1 m) = 33,600 W/m^2
        assert!(
            (res.max_heat_flux_w_m2 - 33_600.0).abs() < 1.0,
            "Expected exact flux 33600 W/m^2, got {:.2}",
            res.max_heat_flux_w_m2
        );
    }

    #[test]
    fn thermal_robin_convection_wall_matches_exact_analytical_end_temperature() {
        let (nx, ny, nz) = (4, 2, 2);
        let (nodes, tets) = make_box_tet4_mesh(100.0, 20.0, 20.0, nx, ny, nz);
        let idx = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;
        let left: Vec<usize> = (0..=ny)
            .flat_map(|j| (0..=nz).map(move |k| idx(0, j, k)))
            .collect();
        let mut right_tris = Vec::new();
        for j in 0..ny {
            for k in 0..nz {
                let a = idx(nx, j, k);
                let b = idx(nx, j + 1, k);
                let c = idx(nx, j + 1, k + 1);
                let d = idx(nx, j, k + 1);
                right_tris.push([a, b, c]);
                right_tris.push([a, c, d]);
            }
        }
        let k_cond = 50.0; // W/(m*K)
        let l_m = 0.1; // 100 mm
        let h = 250.0; // W/(m^2*K)
        let t0 = 120.0;
        let t_inf = 20.0;
        let expected_t_end = ((k_cond / l_m) * t0 + h * t_inf) / (k_cond / l_m + h);

        let res = solve_steady_state_thermal(&ThermalAnalysisInput {
            nodes_mm: nodes.clone(),
            tets,
            conductivity_w_mk: k_cond,
            internal_heat_w_m3: 0.0,
            dirichlet_bcs: vec![ThermalDirichletBc {
                node_indices: left,
                temperature_c: t0,
            }],
            convection_bcs: vec![ThermalConvectionBc {
                surface_tris: right_tris,
                h_w_m2k: h,
                t_ambient_c: t_inf,
            }],
            heat_flux_bcs: vec![],
        })
        .expect("convective thermal solve");

        for j in 0..=ny {
            for k in 0..=nz {
                let t_node = res.temperatures_c[idx(nx, j, k)];
                assert!(
                    (t_node - expected_t_end).abs() < 1e-3,
                    "Expected analytical Robin end temp {expected_t_end:.4} C, got {t_node:.4} C"
                );
            }
        }
    }

    #[test]
    fn thermal_internal_heat_generation_matches_parabolic_analytical_peak() {
        let (nodes, tets) = make_box_tet4_mesh(100.0, 10.0, 10.0, 10, 1, 1);
        let ends: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[0] < 1e-6 || (p[0] - 100.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let k_cond = 40.0;
        let q_dot = 1.0e6; // 1 MW/m^3
        let l_m = 0.1;
        let t_wall = 25.0;
        // Analytical midplane peak: T_max = T_wall + q_dot * L^2 / (8 * k)
        let expected_peak = t_wall + q_dot * l_m * l_m / (8.0 * k_cond);

        let res = solve_steady_state_thermal(&ThermalAnalysisInput {
            nodes_mm: nodes,
            tets,
            conductivity_w_mk: k_cond,
            internal_heat_w_m3: q_dot,
            dirichlet_bcs: vec![ThermalDirichletBc {
                node_indices: ends,
                temperature_c: t_wall,
            }],
            convection_bcs: vec![],
            heat_flux_bcs: vec![],
        })
        .expect("heat generation thermal solve");

        assert!(
            (res.max_temp_c - expected_peak).abs() < 0.25,
            "Expected parabolic peak {expected_peak:.3} C, got {:.3} C",
            res.max_temp_c
        );
    }

    #[test]
    fn linear_buckling_column_scales_inversely_with_load_and_matches_euler_order() {
        // Slender square steel column: L = 120 mm along X, cross-section 10 x 10 mm
        let (nodes, tets) = make_box_tet4_mesh(120.0, 10.0, 10.0, 12, 2, 2);
        let fixed_nodes: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[0] < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let tip_nodes: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[0] - 120.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();

        // Apply total compressive axial load P = 1000 N in -X direction distributed across tip nodes
        let p_total = 1000.0;
        let f_each = -p_total / (tip_nodes.len() as f64);
        let forces_1x: Vec<(usize, [f64; 3])> = tip_nodes
            .iter()
            .map(|&nid| (nid, [f_each, 0.0, 0.0]))
            .collect();
        let forces_2x: Vec<(usize, [f64; 3])> = tip_nodes
            .iter()
            .map(|&nid| (nid, [2.0 * f_each, 0.0, 0.0]))
            .collect();

        let res1 = solve_linear_buckling(&BucklingAnalysisInput {
            nodes_mm: nodes.clone(),
            tets: tets.clone(),
            youngs_modulus_mpa: 210_000.0,
            poissons_ratio: 0.30,
            fixed_nodes: fixed_nodes.clone(),
            nodal_forces_n: forces_1x,
            num_modes: 2,
        })
        .expect("buckling 1x");

        let res2 = solve_linear_buckling(&BucklingAnalysisInput {
            nodes_mm: nodes,
            tets,
            youngs_modulus_mpa: 210_000.0,
            poissons_ratio: 0.30,
            fixed_nodes,
            nodal_forces_n: forces_2x,
            num_modes: 2,
        })
        .expect("buckling 2x");

        // Exact mathematical law: doubling applied load P halves critical load factor lambda_cr!
        assert!(
            (res1.critical_load_factor - 2.0 * res2.critical_load_factor).abs()
                < 1e-5 * res1.critical_load_factor,
            "Buckling load factor must scale strictly as 1/P: 1x={:.4}, 2x={:.4}",
            res1.critical_load_factor,
            res2.critical_load_factor
        );

        // Analytical Euler cantilever buckling load: P_cr = pi^2 * E * I / (4 * L^2)
        // By the Rayleigh-Ritz variational theorem, conforming Tet4 converges monotonically
        // from above toward P_Euler as mesh refines (reducing linear Tet4 bending shear locking).
        let i_mm4 = 10.0 * 10.0_f64.powi(3) / 12.0;
        let p_euler = std::f64::consts::PI.powi(2) * 210_000.0 * i_mm4 / (4.0 * 120.0_f64.powi(2));
        let p_coarse = res1.critical_load_factor * p_total;
        assert!(
            p_coarse > p_euler,
            "Conforming Tet4 buckling load {p_coarse:.0} N must be a Rayleigh-Ritz upper bound of Euler {p_euler:.0} N"
        );

        // Refine mesh (16 x 3 x 3) -> critical buckling load must drop closer to Euler analytical!
        let (fnodes, ftets) = make_box_tet4_mesh(120.0, 10.0, 10.0, 16, 3, 3);
        let f_fixed: Vec<usize> = fnodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[0] < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let f_tip: Vec<usize> = fnodes
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[0] - 120.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let f_load = -p_total / (f_tip.len() as f64);
        let res_fine = solve_linear_buckling(&BucklingAnalysisInput {
            nodes_mm: fnodes,
            tets: ftets,
            youngs_modulus_mpa: 210_000.0,
            poissons_ratio: 0.30,
            fixed_nodes: f_fixed,
            nodal_forces_n: f_tip.iter().map(|&nid| (nid, [f_load, 0.0, 0.0])).collect(),
            num_modes: 1,
        })
        .expect("refined buckling");
        let p_fine = res_fine.critical_load_factor * p_total;
        assert!(
            p_fine > 0.95 * p_euler && p_fine < p_coarse,
            "Refined Tet4 buckling {p_fine:.0} N must converge downward from {p_coarse:.0} N toward Euler {p_euler:.0} N"
        );
    }

    #[test]
    fn linear_buckling_handles_indefinite_bending_stress_field() {
        // Transverse tip load on a cantilever creates symmetric tension (top) + compression (bottom),
        // making -K_G strictly indefinite (+mu / -mu pairs). Krylov Rayleigh-Ritz must still extract
        // the exact positive compressive buckling load factor (lateral-torsional buckling)!
        let (nodes, tets) = make_box_tet4_mesh(100.0, 20.0, 4.0, 10, 2, 1);
        let fixed_nodes: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[0] < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let tip_nodes: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let f_y = -100.0 / (tip_nodes.len() as f64);
        let res = solve_linear_buckling(&BucklingAnalysisInput {
            nodes_mm: nodes,
            tets,
            youngs_modulus_mpa: 210_000.0,
            poissons_ratio: 0.30,
            fixed_nodes,
            nodal_forces_n: tip_nodes
                .iter()
                .map(|&nid| (nid, [0.0, f_y, 0.0]))
                .collect(),
            num_modes: 2,
        })
        .expect("indefinite bending buckling must find positive mode");
        assert!(res.critical_load_factor.is_finite() && res.critical_load_factor > 0.0);
        assert!(!res.modes.is_empty());
    }
}
