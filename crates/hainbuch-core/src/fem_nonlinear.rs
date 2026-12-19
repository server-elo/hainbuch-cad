//! Nonlinear & Multi-Body Contact 3D FEM Solvers for Hainbuch CAD:
//! 1. **J2 von Mises Elastoplasticity** (Simo-Hughes radial-return mapping, consistent algorithmic
//!    tangent $D_{\text{alg}}$, RCM-permuted Sparse $LDL^T$ Newton-Raphson incremental load stepping).
//! 2. **Multi-Body Assembly Contact FEM** (`Bonded` and active-set `FrictionlessCompressionOnly`
//!    penalty springs with optional bolt pretension clamping force).

use crate::fem_direct::{solve_sparse_ldlt_spd, SparseLdltFactor, SparseSymCsc};
use crate::fem_physics::{isotropic_d_matrix, tet4_b_matrix, tet4_vol_and_grads};
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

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
