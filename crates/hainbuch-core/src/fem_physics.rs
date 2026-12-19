//! Advanced Multiphysics FEM Solvers for Hainbuch CAD:
//! 1. **3D Steady-State Heat Conduction** (`Tet4`, Dirichlet fixed temperatures, Neumann heat flux,
//!    Robin convective boundaries, volumetric heat generation) solved via Direct Sparse $LDL^T$.
//! 2. **3D Linear Eigenvalue Buckling** ($K \phi = -\lambda K_G \phi$) using exact `Tet4` geometric
//!    (initial-stress) stiffness $K_G = \int_\Omega G^T (I_3 \otimes \sigma_0) G \, dV$ and
//!    inverse-iteration subspace extraction with pre-factored Sparse $LDL^T$.
//! 3. **Coupled 3D Thermo-Mechanical Elasticity** (steady-state 3D temperature field $T(x,y,z)$
//!    coupled into isotropic thermal expansion $\varepsilon_{\text{th}} = \alpha (T - T_{\text{ref}}) I$,
//!    equivalent nodal load $f_{\text{th}} = \int B^T D \varepsilon_{\text{th}}\,dV$, Sparse $LDL^T$
//!    displacement solve, and exact elastic stress recovery $\sigma = D (B u - \varepsilon_{\text{th}})$).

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

// ============================================================================
// 3. COUPLED 3D THERMO-MECHANICAL ANALYSIS (THERMAL FIELD -> THERMAL STRESS)
// ============================================================================

/// Input for one-way coupled 3D steady-state thermo-mechanical analysis on a `Tet4` mesh.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermoMechanicalInput {
    /// 3D steady-state thermal problem defining the mesh (`nodes_mm`, `tets`) and thermal BCs.
    pub thermal: ThermalAnalysisInput,
    /// Stress-free reference temperature `T_ref` in degC (typically 20 degC).
    pub ref_temp_c: f64,
    /// Linear coefficient of thermal expansion `alpha` in `1/K` (e.g. `11.5e-6` for steel).
    pub alpha_per_k: f64,
    /// Young's modulus `E` in MPa (`N / mm^2`).
    pub youngs_modulus_mpa: f64,
    /// Poisson's ratio `nu` (`0 < nu < 0.495`).
    pub poissons_ratio: f64,
    /// Material yield strength `Rp0.2` in MPa for safety-factor evaluation.
    pub yield_strength_mpa: f64,
    /// Clamped structural nodes (`ux = uy = uz = 0`).
    pub fixed_nodes: Vec<usize>,
    /// Optional per-axis roller Dirichlet constraints `(node_index, axis)` with `axis in 0..=2`.
    #[serde(default)]
    pub fixed_dofs: Vec<(usize, usize)>,
    /// Optional superimposed mechanical nodal forces `(node_index, [fx, fy, fz] in N)`.
    #[serde(default)]
    pub nodal_forces_n: Vec<(usize, [f64; 3])>,
}

/// Output of coupled 3D thermo-mechanical analysis.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ThermoMechanicalResult {
    pub thermal: ThermalAnalysisResult,
    /// Nodal 3D displacements `[ux, uy, uz]` in mm.
    pub displacements_mm: Vec<[f64; 3]>,
    pub max_displacement_mm: f64,
    /// Per-element Cauchy stress in Voigt order `[sxx, syy, szz, txy, tyz, txz]` (MPa).
    pub element_stress_voigt_mpa: Vec<[f64; 6]>,
    /// Per-element von Mises equivalent stress (MPa).
    pub element_von_mises_mpa: Vec<f64>,
    pub max_von_mises_mpa: f64,
    pub min_safety_factor: f64,
    pub relative_residual: f64,
    pub dof_count: usize,
    pub ref_temp_c: f64,
    pub alpha_per_k: f64,
}

/// Solves coupled 3D thermo-mechanical elasticity on a `Tet4` mesh:
/// 1. Solves 3D steady-state thermal conduction `K_th * T = Q` via Direct Sparse $LDL^T$.
/// 2. Assembles elastic stiffness `K` and consistent thermal equivalent load vector
///    `f_th = sum_e V_e * B_e^T * (D * eps_th)` with `eps_th = alpha * (T_e - T_ref) * [1,1,1,0,0,0]^T`.
/// 3. Solves `K * u = f_mech + f_th` via Direct Sparse $LDL^T$ with exact Dirichlet elimination.
/// 4. Recovers true mechanical stress `sigma_e = D * (B_e * u_e - eps_th)` and von Mises stress.
pub fn solve_coupled_thermomechanical(
    input: &ThermoMechanicalInput,
) -> Result<ThermoMechanicalResult, String> {
    if !input.ref_temp_c.is_finite() {
        return Err("Reference temperature ref_temp_c must be finite".into());
    }
    if !input.alpha_per_k.is_finite() || input.alpha_per_k < 0.0 {
        return Err("Thermal expansion coefficient alpha_per_k must be finite and >= 0".into());
    }
    if !input.youngs_modulus_mpa.is_finite()
        || input.youngs_modulus_mpa <= 0.0
        || !input.poissons_ratio.is_finite()
        || input.poissons_ratio <= 0.0
        || input.poissons_ratio >= 0.495
    {
        return Err("Invalid Young's modulus or Poisson's ratio for thermo-mechanical FEM".into());
    }
    let n_nodes = input.thermal.nodes_mm.len();
    let n_dof = n_nodes * 3;
    if input.fixed_nodes.is_empty() && input.fixed_dofs.is_empty() {
        return Err(
            "Thermo-mechanical FEM requires at least one fixed support node or fixed DOF".into(),
        );
    }

    // 1. Solve 3D steady-state temperature field
    let thermal = solve_steady_state_thermal(&input.thermal)?;

    // 2. Collect fixed structural DOFs
    let mut fixed_dof_set: HashSet<usize> = HashSet::new();
    for &nid in &input.fixed_nodes {
        if nid < n_nodes {
            fixed_dof_set.insert(3 * nid);
            fixed_dof_set.insert(3 * nid + 1);
            fixed_dof_set.insert(3 * nid + 2);
        }
    }
    for &(nid, axis) in &input.fixed_dofs {
        if nid < n_nodes && axis < 3 {
            fixed_dof_set.insert(3 * nid + axis);
        }
    }
    if fixed_dof_set.len() < 6 {
        return Err(
            "Thermo-mechanical FEM requires at least 6 constrained DOFs to prevent rigid-body motion"
                .into(),
        );
    }

    let d_mat = isotropic_d_matrix(input.youngs_modulus_mpa, input.poissons_ratio);
    // Volumetric isotropic thermal stress multiplier: E / (1 - 2*nu) = d11 + 2*d12
    let bulk3_mpa = input.youngs_modulus_mpa / (1.0 - 2.0 * input.poissons_ratio);

    let mut k_triplets: Vec<(usize, usize, f64)> =
        Vec::with_capacity(input.thermal.tets.len() * 78 + fixed_dof_set.len());
    let mut f_vec = vec![0.0_f64; n_dof];

    struct TmElem {
        tet: [usize; 4],
        b: [[f64; 12]; 6],
        eps_th: f64,
    }
    let mut elems: Vec<TmElem> = Vec::with_capacity(input.thermal.tets.len());

    for &tet in &input.thermal.tets {
        let pts = [
            input.thermal.nodes_mm[tet[0]],
            input.thermal.nodes_mm[tet[1]],
            input.thermal.nodes_mm[tet[2]],
            input.thermal.nodes_mm[tet[3]],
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

        // Assemble upper-triangle elastic stiffness K with exact Dirichlet elimination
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
                if ke.abs() > 0.0 {
                    k_triplets.push((dofs[i], dofs[j], ke));
                }
            }
        }

        // Element mean temperature -> isotropic thermal strain eps_th = alpha * (T_e - T_ref)
        let t_mean = 0.25
            * (thermal.temperatures_c[tet[0]]
                + thermal.temperatures_c[tet[1]]
                + thermal.temperatures_c[tet[2]]
                + thermal.temperatures_c[tet[3]]);
        let eps_th = input.alpha_per_k * (t_mean - input.ref_temp_c);
        // D * eps_th = bulk3_mpa * eps_th * [1, 1, 1, 0, 0, 0]^T
        // f_th_i = vol * (B[0][i] + B[1][i] + B[2][i]) * bulk3_mpa * eps_th
        let coeff = vol * bulk3_mpa * eps_th;
        for i in 0..12 {
            if !fixed_dof_set.contains(&dofs[i]) {
                let div_i = b[0][i] + b[1][i] + b[2][i];
                f_vec[dofs[i]] += coeff * div_i;
            }
        }

        elems.push(TmElem { tet, b, eps_th });
    }
    if elems.is_empty() {
        return Err("All Tet4 elements are degenerate in thermo-mechanical FEM".into());
    }

    // Add optional external mechanical nodal loads
    for &(nid, force) in &input.nodal_forces_n {
        if nid < n_nodes {
            for (axis, &fc) in force.iter().enumerate() {
                let d = 3 * nid + axis;
                if !fixed_dof_set.contains(&d) && fc.is_finite() {
                    f_vec[d] += fc;
                }
            }
        }
    }
    for &fd in &fixed_dof_set {
        k_triplets.push((fd, fd, 1.0));
        f_vec[fd] = 0.0;
    }

    let k_mat = SparseSymCsc::from_triplets(n_dof, &k_triplets);
    let (u_vec, rel_res, _nnz) = solve_sparse_ldlt_spd(&k_mat, &f_vec)?;

    let mut displacements_mm = Vec::with_capacity(n_nodes);
    let mut max_disp = 0.0_f64;
    for i in 0..n_nodes {
        let u = [u_vec[3 * i], u_vec[3 * i + 1], u_vec[3 * i + 2]];
        let mag = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
        max_disp = max_disp.max(mag);
        displacements_mm.push(u);
    }

    // 4. Recover true mechanical Cauchy stress: sigma = D * (B * u_e - eps_th * [1,1,1,0,0,0])
    let mut elem_stress_voigt = Vec::with_capacity(elems.len());
    let mut elem_vm = Vec::with_capacity(elems.len());
    let mut max_vm = 0.0_f64;
    for el in &elems {
        let ue = [
            u_vec[3 * el.tet[0]],
            u_vec[3 * el.tet[0] + 1],
            u_vec[3 * el.tet[0] + 2],
            u_vec[3 * el.tet[1]],
            u_vec[3 * el.tet[1] + 1],
            u_vec[3 * el.tet[1] + 2],
            u_vec[3 * el.tet[2]],
            u_vec[3 * el.tet[2] + 1],
            u_vec[3 * el.tet[2] + 2],
            u_vec[3 * el.tet[3]],
            u_vec[3 * el.tet[3] + 1],
            u_vec[3 * el.tet[3] + 2],
        ];
        let mut eps_mech = [0.0_f64; 6];
        for i in 0..6 {
            let mut s = 0.0;
            for j in 0..12 {
                s += el.b[i][j] * ue[j];
            }
            if i < 3 {
                s -= el.eps_th;
            }
            eps_mech[i] = s;
        }
        let mut sig = [0.0_f64; 6];
        for i in 0..6 {
            let mut s = 0.0;
            for j in 0..6 {
                s += d_mat[i][j] * eps_mech[j];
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
        elem_stress_voigt.push(sig);
        elem_vm.push(vm);
    }

    let min_sf = if max_vm > 1e-9 && input.yield_strength_mpa > 0.0 {
        (input.yield_strength_mpa / max_vm).min(999.0)
    } else {
        999.0
    };

    Ok(ThermoMechanicalResult {
        thermal,
        displacements_mm,
        max_displacement_mm: max_disp,
        element_stress_voigt_mpa: elem_stress_voigt,
        element_von_mises_mpa: elem_vm,
        max_von_mises_mpa: max_vm,
        min_safety_factor: min_sf,
        relative_residual: rel_res,
        dof_count: n_dof,
        ref_temp_c: input.ref_temp_c,
        alpha_per_k: input.alpha_per_k,
    })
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
    let theta = (1.0 - (3.0 * g_shear * d_gamma) / q_tr).max(1e-6);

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
    let n_nodes = input.nodes_mm.len();
    let n_dof = n_nodes * 3;
    if n_nodes < 4 || input.tets.is_empty() {
        return Err("Elastoplastic FEM requires at least 4 nodes and 1 Tet4 element".into());
    }
    if !input.youngs_modulus_mpa.is_finite()
        || input.youngs_modulus_mpa <= 0.0
        || !input.poissons_ratio.is_finite()
        || input.poissons_ratio <= 0.0
        || input.poissons_ratio >= 0.495
        || !input.yield_strength_mpa.is_finite()
        || input.yield_strength_mpa <= 0.0
    {
        return Err("Invalid elastic/yield parameters for elastoplastic FEM".into());
    }
    let e_mpa = input.youngs_modulus_mpa;
    let nu = input.poissons_ratio;
    let et_mpa = input.tangent_modulus_mpa.clamp(1e-3 * e_mpa, 0.98 * e_mpa);
    let h_hard = (et_mpa * e_mpa) / (e_mpa - et_mpa);
    let k_bulk = e_mpa / (3.0 * (1.0 - 2.0 * nu));
    let g_shear = e_mpa / (2.0 * (1.0 + nu));
    let d_el = isotropic_d_matrix(e_mpa, nu);

    let mut fixed_dof_set: HashSet<usize> = HashSet::new();
    for &nid in &input.fixed_nodes {
        if nid < n_nodes {
            fixed_dof_set.insert(3 * nid);
            fixed_dof_set.insert(3 * nid + 1);
            fixed_dof_set.insert(3 * nid + 2);
        }
    }
    for &(nid, axis) in &input.fixed_dofs {
        if nid < n_nodes && axis < 3 {
            fixed_dof_set.insert(3 * nid + axis);
        }
    }
    if fixed_dof_set.len() < 6 {
        return Err("Elastoplastic FEM requires at least 6 constrained DOFs".into());
    }

    let mut f_ext_full = vec![0.0_f64; n_dof];
    let mut f_norm_sq = 0.0_f64;
    for &(nid, f) in &input.nodal_forces_n {
        if nid < n_nodes {
            for (c, &fc) in f.iter().enumerate() {
                let d = 3 * nid + c;
                if !fixed_dof_set.contains(&d) && fc.is_finite() {
                    f_ext_full[d] += fc;
                }
            }
        }
    }
    for &v in &f_ext_full {
        f_norm_sq += v * v;
    }
    if f_norm_sq < 1e-24 {
        return Err("Elastoplastic FEM requires non-zero free nodal forces".into());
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
        let Some((vol, grads)) = tet4_vol_and_grads(pts) else {
            continue;
        };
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
    // purely elastic steps/iterations solve in O(nnz) without re-factorization.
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
    let k_el = SparseSymCsc::from_triplets(n_dof, &k_el_triplets);
    let rcm_perm = k_el.rcm_permutation();
    let k_el_perm = k_el.permute(&rcm_perm);
    let k_el_factor = SparseLdltFactor::factorize(&k_el_perm)?;

    let n_steps = input.num_load_steps.clamp(1, 20);
    let mut u_vec = vec![0.0_f64; n_dof];
    let mut load_disp_curve = Vec::with_capacity(n_steps);
    let mut total_iters = 0usize;
    let mut all_converged = true;

    let mut final_vm = vec![0.0_f64; elems.len()];

    for step in 1..=n_steps {
        let lam = (step as f64) / (n_steps as f64);
        let f_step_norm = (f_norm_sq.sqrt() * lam).max(1e-12);
        let mut step_eps_p = vec![[0.0_f64; 6]; elems.len()];
        let mut step_eq_p = vec![0.0_f64; elems.len()];
        let mut step_converged = false;

        for _nr in 0..14 {
            total_iters += 1;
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
                final_vm[ei] = vm;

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
            let rel_err = res_sq.sqrt() / f_step_norm;
            if rel_err < 1e-5 {
                step_converged = true;
                break;
            }

            let du = if !any_plastic_this_iter {
                // Purely elastic tangent: reuse pre-factored RCM Sparse LDL^T
                let mut r_perm = vec![0.0_f64; n_dof];
                for (new_i, &old_i) in rcm_perm.iter().enumerate() {
                    r_perm[new_i] = residual[old_i];
                }
                let du_perm = k_el_factor.solve(&r_perm);
                let mut du_out = vec![0.0_f64; n_dof];
                for (new_i, &old_i) in rcm_perm.iter().enumerate() {
                    du_out[old_i] = du_perm[new_i];
                }
                du_out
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
                let k_tan = SparseSymCsc::from_triplets(n_dof, &kt_triplets);
                let k_tan_perm = k_tan.permute(&rcm_perm);
                let k_tan_factor = SparseLdltFactor::factorize(&k_tan_perm)?;
                let mut r_perm = vec![0.0_f64; n_dof];
                for (new_i, &old_i) in rcm_perm.iter().enumerate() {
                    r_perm[new_i] = residual[old_i];
                }
                let du_perm = k_tan_factor.solve(&r_perm);
                let mut du_out = vec![0.0_f64; n_dof];
                for (new_i, &old_i) in rcm_perm.iter().enumerate() {
                    du_out[old_i] = du_perm[new_i];
                }
                du_out
            };

            for d in 0..n_dof {
                if !fixed_dof_set.contains(&d) {
                    u_vec[d] += du[d];
                }
            }
        }

        if !step_converged {
            all_converged = false;
        }
        // Commit plastic internal variables at end of load step
        for (ei, el) in elems.iter_mut().enumerate() {
            el.eps_p = step_eps_p[ei];
            el.eq_p = step_eq_p[ei];
        }
        let mut step_max_disp = 0.0_f64;
        for i in 0..n_nodes {
            let mag =
                (u_vec[3 * i].powi(2) + u_vec[3 * i + 1].powi(2) + u_vec[3 * i + 2].powi(2)).sqrt();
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
    })
}

// ============================================================================
// 5. MULTI-BODY ASSEMBLY CONTACT FEM (BONDED / COMPRESSION-ONLY + PRETENSION)
// ============================================================================

/// Contact interface formulation between mating bodies in a multi-body FEM solve.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ContactMode {
    /// Tied/bonded interface transferring both normal and tangential tractions.
    Bonded,
    /// Compression-only frictionless contact solved via active-set iterations (releases under tension).
    FrictionlessCompressionOnly,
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
    /// Mean contact pressure across the interface (MPa).
    pub mean_contact_pressure_mpa: f64,
    pub max_displacement_mm: f64,
    pub max_von_mises_mpa: f64,
    pub dof_count: usize,
}

/// Solves multi-body contact FEM (`Body A <-> Body B`) using penalty interface springs and
/// active-set compression-only iterations with Direct Sparse $LDL^T$.
pub fn solve_multibody_contact_fem(
    input: &MultiBodyContactInput,
) -> Result<MultiBodyContactResult, String> {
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
    let nc = [
        input.contact_normal_a_to_b[0] / n_len,
        input.contact_normal_a_to_b[1] / n_len,
        input.contact_normal_a_to_b[2] / n_len,
    ];
    let tol = input.contact_tolerance_mm.max(1e-3);
    let tol_sq = tol * tol;

    // 1. Discover closest surface-node contact pairs within `contact_tolerance_mm`
    let mut pairs: Vec<(usize, usize)> = Vec::new();
    for (ib, pb) in input.body_b.nodes_mm.iter().enumerate() {
        let mut best_d2 = tol_sq;
        let mut best_ia: Option<usize> = None;
        for (ia, pa) in input.body_a.nodes_mm.iter().enumerate() {
            let d2 = (pb[0] - pa[0]).powi(2) + (pb[1] - pa[1]).powi(2) + (pb[2] - pa[2]).powi(2);
            if d2 <= best_d2 {
                best_d2 = d2;
                best_ia = Some(ia);
            }
        }
        if let Some(ia) = best_ia {
            pairs.push((ia, ib));
        }
    }
    if pairs.is_empty() {
        return Err(format!(
            "No mating contact node pairs found within {:.3} mm tolerance",
            tol
        ));
    }

    let total_nodes = na + nb;
    let n_dof = total_nodes * 3;
    let mut fixed_dof_set: HashSet<usize> = HashSet::new();
    for &nid in &input.fixed_nodes_a {
        if nid < na {
            fixed_dof_set.insert(3 * nid);
            fixed_dof_set.insert(3 * nid + 1);
            fixed_dof_set.insert(3 * nid + 2);
        }
    }
    for &(nid, axis) in &input.fixed_dofs_a {
        if nid < na && axis < 3 {
            fixed_dof_set.insert(3 * nid + axis);
        }
    }
    for &(nid, axis) in &input.fixed_dofs_b {
        if nid < nb && axis < 3 {
            fixed_dof_set.insert(3 * (na + nid) + axis);
        }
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
        let d_mat = isotropic_d_matrix(body.youngs_modulus_mpa, body.poissons_ratio);
        for &tet in &body.tets {
            let pts = [
                body.nodes_mm[tet[0]],
                body.nodes_mm[tet[1]],
                body.nodes_mm[tet[2]],
                body.nodes_mm[tet[3]],
            ];
            let Some((vol, grads)) = tet4_vol_and_grads(pts) else {
                continue;
            };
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

    // 3. Build external load vector on Body B (+ optional bolt pretension clamping force)
    let mut f_vec = vec![0.0_f64; n_dof];
    for &(nid, f) in &input.nodal_forces_b_n {
        if nid < nb {
            for (axis, &fc) in f.iter().enumerate() {
                let d = 3 * (na + nid) + axis;
                if !fixed_dof_set.contains(&d) && fc.is_finite() {
                    f_vec[d] += fc;
                }
            }
        }
    }
    if input.bolt_pretension_n.is_finite() && input.bolt_pretension_n > 0.0 {
        let f_per = input.bolt_pretension_n / (pairs.len() as f64);
        for &(ia, ib) in &pairs {
            for (axis, &nc_a) in nc.iter().enumerate() {
                let da = 3 * ia + axis;
                let db = 3 * (na + ib) + axis;
                // Pull Body B toward Body A (-nc) and pull Body A toward Body B (+nc)
                if !fixed_dof_set.contains(&db) {
                    f_vec[db] -= f_per * nc_a;
                }
                if !fixed_dof_set.contains(&da) {
                    f_vec[da] += f_per * nc_a;
                }
            }
        }
    }

    // Penalty contact stiffness scaled cleanly relative to elastic diagonal stiffness (avoids ill-conditioning)
    let k_pen = (max_diag_k * 200.0).max(1e6);
    let k_stab = (max_diag_k * 1e-6).max(1e-2);
    let mut active = vec![true; pairs.len()];
    let max_as_iters = match input.contact_mode {
        ContactMode::Bonded => 1,
        ContactMode::FrictionlessCompressionOnly => 10,
    };

    let mut u_vec = vec![0.0_f64; n_dof];
    let mut as_iters = 0usize;
    let mut converged = false;

    for _it in 0..max_as_iters {
        as_iters += 1;
        let mut triplets = base_triplets.clone();
        for (pi, &(ia, ib)) in pairs.iter().enumerate() {
            let da_base = 3 * ia;
            let db_base = 3 * (na + ib);
            let kn = if active[pi] { k_pen } else { k_stab };
            let kt = match input.contact_mode {
                ContactMode::Bonded => k_pen,
                ContactMode::FrictionlessCompressionOnly => k_stab,
            };
            // Symmetric 3x3 spring matrix K_c = kn * (n o n) + kt * (I - n o n)
            let mut kc = [[0.0_f64; 3]; 3];
            for r in 0..3 {
                for c in 0..3 {
                    let nn = nc[r] * nc[c];
                    let delta = if r == c { 1.0 } else { 0.0 };
                    kc[r][c] = kn * nn + kt * (delta - nn);
                }
            }
            for (r, kc_row) in kc.iter().enumerate() {
                for (c, &v) in kc_row.iter().enumerate() {
                    if v.abs() < 1e-18 {
                        continue;
                    }
                    let ra = da_base + r;
                    let ca = da_base + c;
                    let rb = db_base + r;
                    let cb = db_base + c;
                    if !fixed_dof_set.contains(&ra) && !fixed_dof_set.contains(&ca) && ra <= ca {
                        triplets.push((ra, ca, v));
                    }
                    if !fixed_dof_set.contains(&rb) && !fixed_dof_set.contains(&cb) && rb <= cb {
                        triplets.push((rb, cb, v));
                    }
                    if !fixed_dof_set.contains(&ra) && !fixed_dof_set.contains(&cb) {
                        triplets.push((ra, cb, -v));
                    }
                }
            }
        }

        let k_mat = SparseSymCsc::from_triplets(n_dof, &triplets);
        let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &f_vec)?;
        u_vec = u_sol;

        if input.contact_mode == ContactMode::Bonded {
            converged = true;
            break;
        }
        // Update compression-only active set: active iff normal gap g_n = (u_B - u_A) . nc <= 0
        let mut changed = false;
        for (pi, &(ia, ib)) in pairs.iter().enumerate() {
            let gn = (u_vec[3 * (na + ib)] - u_vec[3 * ia]) * nc[0]
                + (u_vec[3 * (na + ib) + 1] - u_vec[3 * ia + 1]) * nc[1]
                + (u_vec[3 * (na + ib) + 2] - u_vec[3 * ia + 2]) * nc[2];
            let should_be_active = gn <= 1e-9;
            if should_be_active != active[pi] {
                active[pi] = should_be_active;
                changed = true;
            }
        }
        if !changed {
            converged = true;
            break;
        }
    }

    // 4. Compute transmitted compressive contact force, pressure, max disp & max von Mises stress
    let mut transmitted_normal_force_n = 0.0_f64;
    let mut active_pairs = 0usize;
    for (pi, &(ia, ib)) in pairs.iter().enumerate() {
        let gn = (u_vec[3 * (na + ib)] - u_vec[3 * ia]) * nc[0]
            + (u_vec[3 * (na + ib) + 1] - u_vec[3 * ia + 1]) * nc[1]
            + (u_vec[3 * (na + ib) + 2] - u_vec[3 * ia + 2]) * nc[2];
        if active[pi] {
            active_pairs += 1;
            let fn_comp = (-k_pen * gn).max(0.0);
            transmitted_normal_force_n += fn_comp;
        }
    }

    let area_est = if input.contact_area_mm2 > 1e-6 {
        input.contact_area_mm2
    } else {
        // Estimate projected contact patch bounding area
        let mut umin = f64::INFINITY;
        let mut umax = f64::NEG_INFINITY;
        let mut vmin = f64::INFINITY;
        let mut vmax = f64::NEG_INFINITY;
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
            .max(1e-9);
        let t1 = [t1[0] / t1l, t1[1] / t1l, t1[2] / t1l];
        let t2 = [
            nc[1] * t1[2] - nc[2] * t1[1],
            nc[2] * t1[0] - nc[0] * t1[2],
            nc[0] * t1[1] - nc[1] * t1[0],
        ];
        for &(ia, _) in &pairs {
            let p = input.body_a.nodes_mm[ia];
            let u = p[0] * t1[0] + p[1] * t1[1] + p[2] * t1[2];
            let v = p[0] * t2[0] + p[1] * t2[1] + p[2] * t2[2];
            umin = umin.min(u);
            umax = umax.max(u);
            vmin = vmin.min(v);
            vmax = vmax.max(v);
        }
        ((umax - umin) * (vmax - vmin)).max(1.0)
    };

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

    Ok(MultiBodyContactResult {
        total_candidate_pairs: pairs.len(),
        active_contact_pairs: active_pairs,
        active_set_iterations: as_iters,
        converged,
        transmitted_normal_force_n,
        mean_contact_pressure_mpa: transmitted_normal_force_n / area_est,
        max_displacement_mm: max_disp,
        max_von_mises_mpa: max_vm,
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

    #[test]
    fn coupled_thermomechanical_free_expansion_matches_exact_alpha_dt_l_with_zero_stress() {
        // Uniformly heated 100x20x20 mm steel bar with kinematic roller constraints
        // (ux=0 at x=0, uy=0 at y=0, uz=0 at z=0) must expand freely with ZERO stress!
        let (nodes, tets) = make_box_tet4_mesh(100.0, 20.0, 20.0, 5, 2, 2);
        let all_nodes: Vec<usize> = (0..nodes.len()).collect();
        let mut fixed_dofs = Vec::new();
        for (i, p) in nodes.iter().enumerate() {
            if p[0] < 1e-6 {
                fixed_dofs.push((i, 0));
            }
            if p[1] < 1e-6 {
                fixed_dofs.push((i, 1));
            }
            if p[2] < 1e-6 {
                fixed_dofs.push((i, 2));
            }
        }
        let alpha = 11.5e-6;
        let dt = 100.0; // 120 degC - 20 degC
        let res = solve_coupled_thermomechanical(&ThermoMechanicalInput {
            thermal: ThermalAnalysisInput {
                nodes_mm: nodes.clone(),
                tets,
                conductivity_w_mk: 42.0,
                internal_heat_w_m3: 0.0,
                dirichlet_bcs: vec![ThermalDirichletBc {
                    node_indices: all_nodes,
                    temperature_c: 120.0,
                }],
                convection_bcs: vec![],
                heat_flux_bcs: vec![],
            },
            ref_temp_c: 20.0,
            alpha_per_k: alpha,
            youngs_modulus_mpa: 210_000.0,
            poissons_ratio: 0.29,
            yield_strength_mpa: 650.0,
            fixed_nodes: vec![],
            fixed_dofs,
            nodal_forces_n: vec![],
        })
        .expect("free thermal expansion must solve cleanly");

        // Exact tip expansion: dL = alpha * dT * L = 11.5e-6 * 100 * 100 = 0.115 mm
        let expected_dx = alpha * dt * 100.0;
        let expected_dy = alpha * dt * 20.0;
        let corner_idx = nodes
            .iter()
            .position(|p| {
                (p[0] - 100.0).abs() < 1e-6
                    && (p[1] - 20.0).abs() < 1e-6
                    && (p[2] - 20.0).abs() < 1e-6
            })
            .unwrap();
        let u_corner = res.displacements_mm[corner_idx];
        assert!(
            (u_corner[0] - expected_dx).abs() < 1e-9,
            "Free expansion ux mismatch: got {}, expected {}",
            u_corner[0],
            expected_dx
        );
        assert!(
            (u_corner[1] - expected_dy).abs() < 1e-9,
            "Free expansion uy mismatch: got {}, expected {}",
            u_corner[1],
            expected_dy
        );
        assert!(
            res.max_von_mises_mpa < 1e-6,
            "Free unconstrained thermal expansion must produce ~0 MPa stress, got {} MPa",
            res.max_von_mises_mpa
        );
    }

    #[test]
    fn coupled_thermomechanical_uniaxial_restrained_bar_matches_exact_e_alpha_dt() {
        // 100x20x20 mm steel bar restrained axially at x=0 and x=100 (ux=0), free laterally
        // (uy=0 on y=0, uz=0 on z=0) -> exact analytical uniaxial compressive stress:
        // sigma_xx = -E * alpha * dT, sigma_yy = sigma_zz = 0, sigma_vM = E * alpha * dT.
        let (nodes, tets) = make_box_tet4_mesh(100.0, 20.0, 20.0, 5, 2, 2);
        let all_nodes: Vec<usize> = (0..nodes.len()).collect();
        let mut fixed_dofs = Vec::new();
        for (i, p) in nodes.iter().enumerate() {
            if p[0] < 1e-6 || (p[0] - 100.0).abs() < 1e-6 {
                fixed_dofs.push((i, 0));
            }
            if p[1] < 1e-6 {
                fixed_dofs.push((i, 1));
            }
            if p[2] < 1e-6 {
                fixed_dofs.push((i, 2));
            }
        }
        let e_mpa = 210_000.0;
        let alpha = 11.5e-6;
        let dt = 100.0;
        let expected_sxx = -e_mpa * alpha * dt; // -241.5 MPa
        let res = solve_coupled_thermomechanical(&ThermoMechanicalInput {
            thermal: ThermalAnalysisInput {
                nodes_mm: nodes,
                tets,
                conductivity_w_mk: 42.0,
                internal_heat_w_m3: 0.0,
                dirichlet_bcs: vec![ThermalDirichletBc {
                    node_indices: all_nodes,
                    temperature_c: 120.0,
                }],
                convection_bcs: vec![],
                heat_flux_bcs: vec![],
            },
            ref_temp_c: 20.0,
            alpha_per_k: alpha,
            youngs_modulus_mpa: e_mpa,
            poissons_ratio: 0.29,
            yield_strength_mpa: 650.0,
            fixed_nodes: vec![],
            fixed_dofs,
            nodal_forces_n: vec![],
        })
        .expect("uniaxially restrained thermo-mechanical solve must succeed");

        for sig in &res.element_stress_voigt_mpa {
            assert!(
                (sig[0] - expected_sxx).abs() < 1e-4,
                "Expected sigma_xx={expected_sxx:.4} MPa, got {:.4} MPa",
                sig[0]
            );
            assert!(sig[1].abs() < 1e-4 && sig[2].abs() < 1e-4);
        }
        assert!((res.max_von_mises_mpa - expected_sxx.abs()).abs() < 1e-4);
    }

    #[test]
    fn elastoplastic_j2_uniaxial_bar_matches_exact_bilinear_hardening() {
        // 100x20x20 mm bar (A = 400 mm^2), E = 200,000 MPa, E_t = 10,000 MPa, sigma_y0 = 250 MPa.
        // Apply uniform uniaxial tension sigma = 300 MPa (F = 300 * 400 = 120,000 N).
        // Exact analytical total strain: eps = sigma_y0 / E + (sigma - sigma_y0) / E_t
        //   = 250/200000 + 50/10000 = 0.00125 + 0.00500 = 0.00625 -> dL = 0.625 mm!
        // Exact plastic strain: eps_p = (sigma - sigma_y0) * (1/E_t - 1/E) = 50 * 0.000095 = 0.00475!
        let (nodes, tets) = make_box_tet4_mesh(100.0, 20.0, 20.0, 4, 1, 1);
        let mut fixed_dofs = Vec::new();
        let mut load_nodes = Vec::new();
        for (i, p) in nodes.iter().enumerate() {
            if p[0] < 1e-6 {
                fixed_dofs.push((i, 0));
            }
            if p[1] < 1e-6 {
                fixed_dofs.push((i, 1));
            }
            if p[2] < 1e-6 {
                fixed_dofs.push((i, 2));
            }
            if (p[0] - 100.0).abs() < 1e-6 {
                load_nodes.push(i);
            }
        }
        // Exact consistent surface traction integration over the 2 triangles of the x=100 face:
        // Triangle 1: (100,0,0)-(100,20,0)-(100,20,20), Triangle 2: (100,0,0)-(100,20,20)-(100,0,20)
        // Diagonal vertices (y==z) belong to both triangles (1/3 each); off-diagonal corners get 1/6 each.
        let f_total = 120_000.0;
        let nodal_forces_n = load_nodes
            .iter()
            .map(|&nid| {
                let p = nodes[nid];
                let share = if (p[1] - p[2]).abs() < 1e-6 {
                    1.0 / 3.0
                } else {
                    1.0 / 6.0
                };
                (nid, [f_total * share, 0.0, 0.0])
            })
            .collect();

        let res = solve_elastoplastic_fem(&ElastoplasticInput {
            nodes_mm: nodes.clone(),
            tets,
            youngs_modulus_mpa: 200_000.0,
            poissons_ratio: 0.30,
            yield_strength_mpa: 250.0,
            tangent_modulus_mpa: 10_000.0,
            fixed_nodes: vec![],
            fixed_dofs,
            nodal_forces_n,
            num_load_steps: 6,
        })
        .expect("elastoplastic solve must converge");

        assert!(res.converged);
        assert_eq!(res.yielded_element_count, res.total_element_count);
        let tip_ux = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
            .map(|(i, _)| res.displacements_mm[i][0])
            .sum::<f64>()
            / (load_nodes.len() as f64);
        let expected_dl = 0.625;
        let expected_eq_p = 50.0 * (1.0 / 10_000.0 - 1.0 / 200_000.0); // 0.00475
        assert!(
            (tip_ux - expected_dl).abs() / expected_dl < 0.005,
            "Elastoplastic tip elongation mismatch: got {tip_ux:.6} mm, exact {expected_dl:.6} mm"
        );
        assert!(
            (res.max_equiv_plastic_strain - expected_eq_p).abs() / expected_eq_p < 0.005,
            "Equivalent plastic strain mismatch: got {:.6}, exact {:.6}",
            res.max_equiv_plastic_strain,
            expected_eq_p
        );
    }

    #[test]
    fn multibody_contact_transfers_compression_and_releases_tension() {
        // Two stacked 40x30x40 mm steel blocks (Body A: y in [0,30], Body B: y in [30,60], A = 1600 mm^2)
        let (nodes_a, tets_a) = make_box_tet4_mesh(40.0, 30.0, 40.0, 2, 2, 2);
        let (mut nodes_b, tets_b) = make_box_tet4_mesh(40.0, 30.0, 40.0, 2, 2, 2);
        for p in &mut nodes_b {
            p[1] += 30.0;
        }
        let fixed_a: Vec<usize> = nodes_a
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1] < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let top_b: Vec<usize> = nodes_b
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[1] - 60.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        // Lateral guide rollers on Body B (ux=0 on x=0, uz=0 on z=0) so vertical motion is free
        let mut rollers_b = Vec::new();
        for (i, p) in nodes_b.iter().enumerate() {
            if p[0] < 1e-6 {
                rollers_b.push((i, 0));
            }
            if p[2] < 1e-6 {
                rollers_b.push((i, 2));
            }
        }

        // Case 1: Compression F = -80,000 N -> pressure = 50.0 MPa across 1600 mm^2 interface
        let f_comp = -80_000.0;
        let fp = f_comp / (top_b.len() as f64);
        let comp_res = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: ContactBodyMesh {
                name: "BaseBlock".into(),
                nodes_mm: nodes_a.clone(),
                tets: tets_a.clone(),
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.29,
                yield_strength_mpa: 650.0,
            },
            body_b: ContactBodyMesh {
                name: "TopBlock".into(),
                nodes_mm: nodes_b.clone(),
                tets: tets_b.clone(),
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.29,
                yield_strength_mpa: 650.0,
            },
            contact_mode: ContactMode::FrictionlessCompressionOnly,
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.1,
            contact_area_mm2: 1600.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fixed_a.clone(),
            fixed_dofs_a: vec![],
            fixed_dofs_b: rollers_b.clone(),
            nodal_forces_b_n: top_b.iter().map(|&i| (i, [0.0, fp, 0.0])).collect(),
        })
        .expect("compression contact solve must converge");

        assert!(comp_res.converged);
        assert_eq!(
            comp_res.active_contact_pairs,
            comp_res.total_candidate_pairs
        );
        assert!(
            (comp_res.transmitted_normal_force_n - 80_000.0).abs() / 80_000.0 < 0.02,
            "Expected ~80000 N transmitted force, got {:.1} N",
            comp_res.transmitted_normal_force_n
        );
        assert!((comp_res.mean_contact_pressure_mpa - 50.0).abs() < 1.0);

        // Case 2: Tension F = +80,000 N under FrictionlessCompressionOnly -> contact MUST separate (0 active pairs!)
        let fp_tens = 80_000.0 / (top_b.len() as f64);
        let tens_res = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: ContactBodyMesh {
                name: "BaseBlock".into(),
                nodes_mm: nodes_a,
                tets: tets_a,
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.29,
                yield_strength_mpa: 650.0,
            },
            body_b: ContactBodyMesh {
                name: "TopBlock".into(),
                nodes_mm: nodes_b,
                tets: tets_b,
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.29,
                yield_strength_mpa: 650.0,
            },
            contact_mode: ContactMode::FrictionlessCompressionOnly,
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.1,
            contact_area_mm2: 1600.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fixed_a,
            fixed_dofs_a: vec![],
            fixed_dofs_b: rollers_b,
            nodal_forces_b_n: top_b.iter().map(|&i| (i, [0.0, fp_tens, 0.0])).collect(),
        })
        .expect("tension separation solve must converge");

        assert!(tens_res.converged);
        assert_eq!(
            tens_res.active_contact_pairs, 0,
            "Compression-only contact must fully release under tension"
        );
        assert!(tens_res.transmitted_normal_force_n < 1e-3);
    }
}
