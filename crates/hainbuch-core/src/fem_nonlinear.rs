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
    if !f_norm_sq.is_finite() || f_norm_sq < 1e-24 {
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
        let Some((vol, grads)) = tet4_vol_and_grads(pts) else {
            return Err(format!(
                "Degenerate Tet4 element {:?} in elastoplastic FEM",
                tet
            ));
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
    let k_el = SparseSymCsc::try_from_triplets(n_dof, &k_el_triplets)?;
    let k_el_factor = SparseLdltFactor::factorize(&k_el)?;
    if !k_el_factor.is_spd() {
        return Err(
            "Elastic stiffness matrix is not SPD in elastoplastic FEM (check supports)".into(),
        );
    }

    let n_steps = input.num_load_steps.clamp(1, 20);
    let mut u_vec = vec![0.0_f64; n_dof];
    let mut load_disp_curve = Vec::with_capacity(n_steps);
    let mut total_iters = 0usize;
    let mut all_converged = true;

    let mut final_vm = vec![0.0_f64; elems.len()];

    for step in 1..=n_steps {
        let lam = (step as f64) / (n_steps as f64);
        let f_step_norm = (f_norm_sq.sqrt() * lam).max(1e-12);
        let u_step_start = u_vec.clone();
        let mut step_eps_p = vec![[0.0_f64; 6]; elems.len()];
        let mut step_eq_p = vec![0.0_f64; elems.len()];
        let mut step_vm = vec![0.0_f64; elems.len()];
        let mut step_converged = false;

        for nr in 0..16 {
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
            if rel_err.is_finite() && rel_err < 1e-5 {
                step_converged = true;
                break;
            }
            // Do not update u_vec on the final evaluation pass so step_vm/eps_p always match u_vec
            if nr == 15 {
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

        if step_converged {
            // Commit converged plastic internal variables and stresses
            for (ei, el) in elems.iter_mut().enumerate() {
                el.eps_p = step_eps_p[ei];
                el.eq_p = step_eq_p[ei];
            }
            final_vm = step_vm;
        } else {
            // Never commit unconverged plastic history into subsequent load steps
            u_vec = u_step_start;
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
    })
}

// ============================================================================
// 5. MULTI-BODY ASSEMBLY CONTACT FEM (BONDED / COMPRESSION-ONLY + PRETENSION)
// ============================================================================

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
    /// Number of active contact pairs currently in Coulomb slip (`|f_t| == mu * f_n`).
    #[serde(default)]
    pub sliding_contact_pairs: usize,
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
    let tol = input.contact_tolerance_mm.max(1e-3);
    let tol_sq = tol * tol;

    // 1. Discover closest EXTERIOR surface-node contact pairs within `contact_tolerance_mm`
    //    (excludes interior volume nodes so bulk nodes never create phantom internal press-fit springs).
    let surf_a = extract_body_exterior_surface(&input.body_a);
    let surf_b = extract_body_exterior_surface(&input.body_b);
    let mut pairs: Vec<(usize, usize, f64)> = Vec::new();
    for (ib, pb) in input.body_b.nodes_mm.iter().enumerate() {
        if !surf_b.is_surface[ib] {
            continue;
        }
        let mut best_d2 = tol_sq;
        let mut best_ia: Option<usize> = None;
        for (ia, pa) in input.body_a.nodes_mm.iter().enumerate() {
            if !surf_a.is_surface[ia] {
                continue;
            }
            let d2 = (pb[0] - pa[0]).powi(2) + (pb[1] - pa[1]).powi(2) + (pb[2] - pa[2]).powi(2);
            if d2 <= best_d2 {
                best_d2 = d2;
                best_ia = Some(ia);
            }
        }
        if let Some(ia) = best_ia {
            let pa = input.body_a.nodes_mm[ia];
            let raw_g0 =
                (pb[0] - pa[0]) * nc[0] + (pb[1] - pa[1]) * nc[1] + (pb[2] - pa[2]) * nc[2];
            let g0 = if raw_g0.abs() < 1e-12 { 0.0 } else { raw_g0 };
            pairs.push((ia, ib, g0));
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
        let f_per = input.bolt_pretension_n / (pairs.len() as f64);
        for &(ia, ib, _) in &pairs {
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
    let is_bonded = matches!(input.contact_mode, ContactMode::Bonded);
    let mut active: Vec<bool> = pairs
        .iter()
        .map(|&(_, _, g0)| is_bonded || g0 <= 1e-9)
        .collect();
    let mut kt_pair = vec![
        match input.contact_mode {
            ContactMode::Bonded => k_pen,
            ContactMode::FrictionlessCompressionOnly => k_stab,
            ContactMode::FrictionalCompressionOnly { friction_mu } => {
                if friction_mu > 0.0 {
                    k_pen * 0.5
                } else {
                    k_stab
                }
            }
        };
        pairs.len()
    ];
    let mut sliding = vec![false; pairs.len()];
    let max_as_iters = match input.contact_mode {
        ContactMode::Bonded => 1,
        ContactMode::FrictionlessCompressionOnly => 16,
        ContactMode::FrictionalCompressionOnly { .. } => 48,
    };

    let mut u_vec = vec![0.0_f64; n_dof];
    let mut as_iters = 0usize;
    let mut converged = false;

    for _it in 0..max_as_iters {
        as_iters += 1;
        let mut triplets = base_triplets.clone();
        let mut rhs = f_vec.clone();
        for (pi, &(ia, ib, g0)) in pairs.iter().enumerate() {
            let da_base = 3 * ia;
            let db_base = 3 * (na + ib);
            let kn = if active[pi] { k_pen } else { k_stab };
            let kt = match input.contact_mode {
                ContactMode::Bonded => k_pen,
                ContactMode::FrictionlessCompressionOnly => k_stab,
                ContactMode::FrictionalCompressionOnly { .. } => {
                    if active[pi] {
                        kt_pair[pi].max(k_stab)
                    } else {
                        k_stab
                    }
                }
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
            if !is_bonded && active[pi] && g0.abs() > 0.0 {
                for (axis, &nc_a) in nc.iter().enumerate() {
                    let f_gap = k_pen * g0 * nc_a;
                    let da = da_base + axis;
                    let db = db_base + axis;
                    if !fixed_dof_set.contains(&db) {
                        rhs[db] -= f_gap;
                    }
                    if !fixed_dof_set.contains(&da) {
                        rhs[da] += f_gap;
                    }
                }
            }
        }

        let k_mat = SparseSymCsc::try_from_triplets(n_dof, &triplets)?;
        let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
        u_vec = u_sol;

        if is_bonded {
            converged = true;
            break;
        }
        // Snapshot the state used for this solve so post-processing stays consistent if loop hits max_as_iters
        let solved_active = active.clone();
        let solved_kt = kt_pair.clone();
        let solved_sliding = sliding.clone();

        // Update compression-only active set + Coulomb stick/slip tangential secant stiffness
        let mut changed = false;
        let mu = match input.contact_mode {
            ContactMode::FrictionalCompressionOnly { friction_mu } => friction_mu.clamp(0.0, 2.0),
            _ => 0.0,
        };
        for (pi, &(ia, ib, g0)) in pairs.iter().enumerate() {
            let du = [
                u_vec[3 * (na + ib)] - u_vec[3 * ia],
                u_vec[3 * (na + ib) + 1] - u_vec[3 * ia + 1],
                u_vec[3 * (na + ib) + 2] - u_vec[3 * ia + 2],
            ];
            let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
            let g = g0 + du_n;
            // Strict compression-only Signorini condition: no artificial tension adhesion (g < 0)
            let should_be_active = g < 0.0;
            if should_be_active != active[pi] {
                active[pi] = should_be_active;
                changed = true;
            }
            if matches!(
                input.contact_mode,
                ContactMode::FrictionalCompressionOnly { .. }
            ) {
                if !should_be_active || mu <= 1e-9 {
                    if sliding[pi] {
                        sliding[pi] = false;
                        changed = true;
                    }
                    kt_pair[pi] = k_stab;
                } else {
                    let ut = [
                        du[0] - du_n * nc[0],
                        du[1] - du_n * nc[1],
                        du[2] - du_n * nc[2],
                    ];
                    let ut_mag = (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2]).sqrt();
                    let fn_comp = (-k_pen * g).max(0.0);
                    let ft_limit = mu * fn_comp;
                    let kt_stick = k_pen * 0.5;
                    let ft_trial = kt_stick * ut_mag;
                    let (raw_kt, is_slip) = if ut_mag > 1e-12 && ft_trial > ft_limit {
                        ((ft_limit / ut_mag).clamp(k_stab, kt_stick), true)
                    } else {
                        (kt_stick, false)
                    };
                    let new_kt = if is_slip && sliding[pi] {
                        (0.75 * raw_kt + 0.25 * kt_pair[pi]).clamp(k_stab, kt_stick)
                    } else {
                        raw_kt
                    };
                    let rel_diff = (new_kt - kt_pair[pi]).abs() / kt_pair[pi].max(1.0);
                    if is_slip != sliding[pi] || rel_diff > 0.03 {
                        changed = true;
                    }
                    sliding[pi] = is_slip;
                    kt_pair[pi] = new_kt;
                }
            }
        }
        if !changed {
            converged = true;
            break;
        }
        if _it + 1 == max_as_iters {
            // Keep state consistent with u_vec when active set didn't converge
            active = solved_active;
            kt_pair = solved_kt;
            sliding = solved_sliding;
        }
    }

    // 4. Compute transmitted compressive normal & tangential contact forces, pressure, max disp & stress
    let mut transmitted_normal_force_n = 0.0_f64;
    let mut transmitted_tangential_force_n = 0.0_f64;
    let mut active_pairs = 0usize;
    let mut sliding_pairs = 0usize;
    for (pi, &(ia, ib, g0)) in pairs.iter().enumerate() {
        let du = [
            u_vec[3 * (na + ib)] - u_vec[3 * ia],
            u_vec[3 * (na + ib) + 1] - u_vec[3 * ia + 1],
            u_vec[3 * (na + ib) + 2] - u_vec[3 * ia + 2],
        ];
        let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
        let g = if is_bonded { du_n } else { g0 + du_n };
        if active[pi] {
            active_pairs += 1;
            let fn_comp = (-k_pen * g).max(0.0);
            transmitted_normal_force_n += fn_comp;
            let ut = [
                du[0] - du_n * nc[0],
                du[1] - du_n * nc[1],
                du[2] - du_n * nc[2],
            ];
            let ut_mag = (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2]).sqrt();
            let kt_eff = match input.contact_mode {
                ContactMode::Bonded => k_pen,
                ContactMode::FrictionlessCompressionOnly => 0.0,
                ContactMode::FrictionalCompressionOnly { .. } => kt_pair[pi],
            };
            transmitted_tangential_force_n += kt_eff * ut_mag;
            if sliding[pi] {
                sliding_pairs += 1;
            }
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
        for &(ia, _, _) in &pairs {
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
        transmitted_tangential_force_n,
        sliding_contact_pairs: sliding_pairs,
        mean_contact_pressure_mpa: transmitted_normal_force_n / area_est,
        max_displacement_mm: max_disp,
        max_von_mises_mpa: max_vm,
        dof_count: n_dof,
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
}

struct BodyExteriorSurface {
    is_surface: Vec<bool>,
    /// Per-node incident exterior boundary triangle `(unit_outward_normal, area_mm2)`.
    incident_facets: Vec<Vec<([f64; 3], f64)>>,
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
        for &vid in &tri {
            is_surface[vid] = true;
            incident_facets[vid].push((unit_nf, area));
        }
    }
    BodyExteriorSurface {
        is_surface,
        incident_facets,
    }
}

type OpposingNormalPair = ([f64; 3], [f64; 3], [f64; 3], f64);
type BestOpposingCandidate = (usize, [f64; 3], [f64; 3], [f64; 3], f64);

/// Computes the opposing surface normal pair `(n_pair, na, nb, curvature_spread)` between exterior
/// boundary node `ni` (on `bi`) and `nj` (on `bj`), filtering out non-opposing side/back faces.
fn compute_opposing_pair_normal(
    facets_i: &[([f64; 3], f64)],
    facets_j: &[([f64; 3], f64)],
) -> Option<OpposingNormalPair> {
    if facets_i.is_empty() || facets_j.is_empty() {
        return None;
    }
    let mut opp_i: Vec<([f64; 3], f64)> = Vec::new();
    for &(nfa, area_a) in facets_i {
        let opposes = facets_j
            .iter()
            .any(|&(nfb, _)| nfa[0] * nfb[0] + nfa[1] * nfb[1] + nfa[2] * nfb[2] < -0.35);
        if opposes {
            opp_i.push((nfa, area_a));
        }
    }
    if opp_i.is_empty() {
        return None;
    }
    let mut opp_j: Vec<([f64; 3], f64)> = Vec::new();
    for &(nfb, area_b) in facets_j {
        let opposes = opp_i
            .iter()
            .any(|&(nfa, _)| nfa[0] * nfb[0] + nfa[1] * nfb[1] + nfa[2] * nfb[2] < -0.35);
        if opposes {
            opp_j.push((nfb, area_b));
        }
    }
    if opp_j.is_empty() {
        return None;
    }

    let avg_unit = |list: &[([f64; 3], f64)]| -> Option<([f64; 3], f64)> {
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
    };

    let (na, spread_i) = avg_unit(&opp_i)?;
    let (nb, spread_j) = avg_unit(&opp_j)?;
    if na[0] * nb[0] + na[1] * nb[1] + na[2] * nb[2] > -0.25 {
        return None;
    }
    let diff = [na[0] - nb[0], na[1] - nb[1], na[2] - nb[2]];
    let dl = (diff[0] * diff[0] + diff[1] * diff[1] + diff[2] * diff[2]).sqrt();
    if !dl.is_finite() || dl <= 1e-9 {
        return None;
    }
    let n_pair = [diff[0] / dl, diff[1] / dl, diff[2] / dl];
    Some((n_pair, na, nb, spread_i + spread_j))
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
pub fn solve_nbody_contact_fem(input: &NBodyContactInput) -> Result<NBodyContactResult, String> {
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

    let tol = input.contact_tolerance_mm.max(1e-3);
    let tol_sq = tol * tol;

    #[derive(Clone, Copy)]
    struct ContactNodePair {
        ni: usize,
        nj: usize,
        n_pair: [f64; 3],
        g0: f64,
    }

    struct DiscoveredInterface {
        bi: usize,
        bj: usize,
        normal: [f64; 3],
        pairs: Vec<ContactNodePair>,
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
            let mut pairs: Vec<ContactNodePair> = Vec::new();
            let mut sum_n = [0.0_f64; 3];

            for (nj, pj) in input.bodies[bj].nodes_mm.iter().enumerate() {
                if !surf_j.is_surface[nj] {
                    continue;
                }
                let mut best_d2 = tol_sq;
                let mut best_cand: Option<BestOpposingCandidate> = None;
                for (ni, pi) in input.bodies[bi].nodes_mm.iter().enumerate() {
                    if !surf_i.is_surface[ni] {
                        continue;
                    }
                    let d2 =
                        (pj[0] - pi[0]).powi(2) + (pj[1] - pi[1]).powi(2) + (pj[2] - pi[2]).powi(2);
                    if d2 <= best_d2 {
                        if let Some((n_pair, na, nb, spread)) = compute_opposing_pair_normal(
                            &surf_i.incident_facets[ni],
                            &surf_j.incident_facets[nj],
                        ) {
                            best_d2 = d2;
                            best_cand = Some((ni, n_pair, na, nb, spread));
                        }
                    }
                }
                if let Some((ni, n_pair, na, nb, spread)) = best_cand {
                    let xi = input.bodies[bi].nodes_mm[ni];
                    let xj = *pj;
                    let dx = [xj[0] - xi[0], xj[1] - xi[1], xj[2] - xi[2]];
                    let g_i = dx[0] * na[0] + dx[1] * na[1] + dx[2] * na[2];
                    let g_j = -(dx[0] * nb[0] + dx[1] * nb[1] + dx[2] * nb[2]);
                    let g_sym = 0.5 * (g_i + g_j);
                    let g_proj = dx[0] * n_pair[0] + dx[1] * n_pair[1] + dx[2] * n_pair[2];
                    let dt = [
                        dx[0] - g_proj * n_pair[0],
                        dx[1] - g_proj * n_pair[1],
                        dx[2] - g_proj * n_pair[2],
                    ];
                    let t_off = (dt[0] * dt[0] + dt[1] * dt[1] + dt[2] * dt[2]).sqrt();
                    // Compensate curved-mesh tangential facet chord discretization error (0.0 on flat faces!)
                    let chord_relief = 0.25 * t_off * spread;
                    let raw_g0 = g_sym + chord_relief;
                    let g0 = if raw_g0.abs() < 1e-12 { 0.0 } else { raw_g0 };
                    sum_n[0] += n_pair[0];
                    sum_n[1] += n_pair[1];
                    sum_n[2] += n_pair[2];
                    pairs.push(ContactNodePair { ni, nj, n_pair, g0 });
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
            "No mating contact interfaces discovered among {} bodies within {:.3} mm tolerance",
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
    if input.bolt_pretension_n.is_finite() && input.bolt_pretension_n > 0.0 {
        for iface in &interfaces_raw {
            let f_per = input.bolt_pretension_n / (iface.pairs.len() as f64);
            let off_i = node_offsets[iface.bi];
            let off_j = node_offsets[iface.bj];
            for pair in &iface.pairs {
                for (axis, &nc_a) in pair.n_pair.iter().enumerate() {
                    let da = 3 * (off_i + pair.ni) + axis;
                    let db = 3 * (off_j + pair.nj) + axis;
                    if !fixed_dof_set.contains(&db) {
                        f_vec[db] -= f_per * nc_a;
                    }
                    if !fixed_dof_set.contains(&da) {
                        f_vec[da] += f_per * nc_a;
                    }
                }
            }
        }
    }

    let k_pen = (max_diag_k * 200.0).max(1e6);
    let k_stab = (max_diag_k * 1e-6).max(1e-2);
    const EPS_T_MM: f64 = 1e-3;
    let total_pair_count: usize = interfaces_raw.iter().map(|it| it.pairs.len()).sum();
    let mut active = vec![false; total_pair_count];
    let mut sliding = vec![false; total_pair_count];
    let mut u_vec = vec![0.0_f64; n_dof];
    let mut as_iters = 0usize;
    let mut converged = false;

    let push_sym_pair_block = |triplets: &mut Vec<(usize, usize, f64)>,
                               da_base: usize,
                               db_base: usize,
                               c_blk: &[[f64; 3]; 3]| {
        for (r, row) in c_blk.iter().enumerate() {
            for (c, &v) in row.iter().enumerate() {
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
                    let (lo, hi) = if ra <= cb { (ra, cb) } else { (cb, ra) };
                    triplets.push((lo, hi, -v));
                }
            }
        }
    };

    if matches!(input.contact_mode, ContactMode::Bonded) {
        as_iters = 1;
        let mut triplets = base_triplets.clone();
        let c_bonded = [[k_pen, 0.0, 0.0], [0.0, k_pen, 0.0], [0.0, 0.0, k_pen]];
        for iface in &interfaces_raw {
            let off_i = node_offsets[iface.bi];
            let off_j = node_offsets[iface.bj];
            for pair in &iface.pairs {
                push_sym_pair_block(
                    &mut triplets,
                    3 * (off_i + pair.ni),
                    3 * (off_j + pair.nj),
                    &c_bonded,
                );
            }
        }
        let k_mat = SparseSymCsc::from_triplets(n_dof, &triplets);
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
                    let g0 = pair.g0;
                    let da_base = 3 * (off_i + pair.ni);
                    let db_base = 3 * (off_j + pair.nj);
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
                    push_sym_pair_block(&mut triplets, da_base, db_base, &c_blk);
                    if active[gp] && g0.abs() > 0.0 {
                        for (axis, &nc_a) in nc.iter().enumerate() {
                            let f_gap = k_pen * g0 * nc_a;
                            let da = da_base + axis;
                            let db = db_base + axis;
                            if !fixed_dof_set.contains(&db) {
                                rhs[db] -= f_gap;
                            }
                            if !fixed_dof_set.contains(&da) {
                                rhs[da] += f_gap;
                            }
                        }
                    }
                    gp += 1;
                }
            }
            let k_mat = SparseSymCsc::from_triplets(n_dof, &triplets);
            let (u_sol, _, _) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
            u_vec = u_sol;

            let mut changed = false;
            let mut gp = 0usize;
            for iface in &interfaces_raw {
                let off_i = node_offsets[iface.bi];
                let off_j = node_offsets[iface.bj];
                for pair in &iface.pairs {
                    let nc = pair.n_pair;
                    let da = 3 * (off_i + pair.ni);
                    let db = 3 * (off_j + pair.nj);
                    let du_n = (u_vec[db] - u_vec[da]) * nc[0]
                        + (u_vec[db + 1] - u_vec[da + 1]) * nc[1]
                        + (u_vec[db + 2] - u_vec[da + 2]) * nc[2];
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
                    let da = 3 * (off_i + pair.ni);
                    let db = 3 * (off_j + pair.nj);
                    let du = [u[db] - u[da], u[db + 1] - u[da + 1], u[db + 2] - u[da + 2]];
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
                    for (axis, &fc) in fc_on_j.iter().enumerate() {
                        f_int[db + axis] += fc;
                        f_int[da + axis] -= fc;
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
        let max_nr_iters = if mu > 0.0 { 28 } else { 12 };

        for _it in 0..max_nr_iters {
            as_iters += 1;
            let (rhs, r0, act_cur) = eval_contact_residual(&u_vec);
            active.clone_from(&act_cur);
            if r0 <= 1e-5 * f_ref {
                converged = true;
                break;
            }

            let mut triplets = base_triplets.clone();
            for iface in &interfaces_raw {
                let off_i = node_offsets[iface.bi];
                let off_j = node_offsets[iface.bj];
                for pair in &iface.pairs {
                    let nc = pair.n_pair;
                    let da_base = 3 * (off_i + pair.ni);
                    let db_base = 3 * (off_j + pair.nj);
                    let du = [
                        u_vec[db_base] - u_vec[da_base],
                        u_vec[db_base + 1] - u_vec[da_base + 1],
                        u_vec[db_base + 2] - u_vec[da_base + 2],
                    ];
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
                    push_sym_pair_block(&mut triplets, da_base, db_base, &c_blk);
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
            for _ls in 0..8 {
                let mut u_try = u_vec.clone();
                for d in 0..n_dof {
                    if !fixed_dof_set.contains(&d) {
                        u_try[d] += alpha * du[d];
                    }
                }
                let (_, r_try, act_try) = eval_contact_residual(&u_try);
                if r_try.is_finite() {
                    if r_try <= (1.0 - 1e-4 * alpha) * r0 || r_try <= 1e-5 * f_ref {
                        u_vec = u_try;
                        active = act_try;
                        if r_try <= 1e-5 * f_ref {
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
                let da = 3 * (off_i + pair.ni);
                let db = 3 * (off_j + pair.nj);
                let du = [
                    u_vec[db] - u_vec[da],
                    u_vec[db + 1] - u_vec[da + 1],
                    u_vec[db + 2] - u_vec[da + 2],
                ];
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
                    sliding[gp] = ut_mag > 2.0 * EPS_T_MM;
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
    let mut summaries = Vec::with_capacity(interfaces_raw.len());
    let mut total_active = 0usize;
    let mut total_sliding = 0usize;
    let mut total_fn = 0.0_f64;
    let mut total_ft = 0.0_f64;
    let mut gp = 0usize;
    for iface in &interfaces_raw {
        let off_i = node_offsets[iface.bi];
        let off_j = node_offsets[iface.bj];
        let mut act = 0usize;
        let mut slp = 0usize;
        let mut fn_sum = 0.0_f64;
        let mut ft_sum = 0.0_f64;
        for pair in &iface.pairs {
            let nc = pair.n_pair;
            let g0 = pair.g0;
            let da = 3 * (off_i + pair.ni);
            let db = 3 * (off_j + pair.nj);
            let du = [
                u_vec[db] - u_vec[da],
                u_vec[db + 1] - u_vec[da + 1],
                u_vec[db + 2] - u_vec[da + 2],
            ];
            let du_n = du[0] * nc[0] + du[1] * nc[1] + du[2] * nc[2];
            let ut = [
                du[0] - du_n * nc[0],
                du[1] - du_n * nc[1],
                du[2] - du_n * nc[2],
            ];
            let ut_mag = (ut[0] * ut[0] + ut[1] * ut[1] + ut[2] * ut[2]).sqrt();
            match input.contact_mode {
                ContactMode::Bonded => {
                    act += 1;
                    fn_sum += (-k_pen * du_n).max(0.0);
                    ft_sum += k_pen * ut_mag;
                }
                ContactMode::FrictionlessCompressionOnly
                | ContactMode::FrictionalCompressionOnly { .. } => {
                    let g = g0 + du_n;
                    if g < 0.0 {
                        act += 1;
                        let pn = -k_pen * g;
                        fn_sum += pn;
                        if mu_report > 0.0 {
                            let r_reg = (ut_mag * ut_mag + EPS_T_MM * EPS_T_MM).sqrt();
                            ft_sum += mu_report * pn * (ut_mag / r_reg);
                        }
                        if sliding[gp] {
                            slp += 1;
                        }
                    }
                }
            }
            gp += 1;
        }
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

    Ok(NBodyContactResult {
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
    pub geometric_stiffening_ratio: f64,
    pub element_cauchy_von_mises_mpa: Vec<f64>,
    pub max_cauchy_von_mises_mpa: f64,
    pub converged: bool,
    pub total_newton_iterations: usize,
    pub load_disp_curve: Vec<(f64, f64)>,
    pub dof_count: usize,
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
        let Some((vol, grads)) = tet4_vol_and_grads(pts) else {
            return Err(format!("Degenerate Tet4 element {:?} in NLGEOM FEM", tet));
        };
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

    // Helper: assemble internal force vector & full Total-Lagrangian tangent K_T = K_mat + K_geo,
    // strictly guarding against element inversion (det(F) <= 1e-4 or non-finite).
    let assemble_tl =
        |u: &[f64], diag_reg: f64| -> Result<(Vec<f64>, SparseSymCsc, Vec<f64>), String> {
            if u.iter().any(|v| !v.is_finite()) {
                return Err("Non-finite displacement vector encountered in NLGEOM FEM".into());
            }
            let mut f_int = vec![0.0_f64; n_dof];
            let mut triplets: Vec<(usize, usize, f64)> = Vec::with_capacity(elems.len() * 78);
            let mut cauchy_vm = Vec::with_capacity(elems.len());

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
                // 2nd Piola-Kirchhoff stress S = D : E
                let mut s_voigt = [0.0_f64; 6];
                for i in 0..6 {
                    let mut sum = 0.0;
                    for j in 0..6 {
                        sum += d_mat[i][j] * e_voigt[j];
                    }
                    s_voigt[i] = sum;
                }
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
            Ok((
                f_int,
                SparseSymCsc::try_from_triplets(n_dof, &triplets)?,
                cauchy_vm,
            ))
        };

    // 1. Solve linear small-strain baseline at u = 0 for direct geometric stiffening comparison
    let u_zero = vec![0.0_f64; n_dof];
    let (_, k0, _) = assemble_tl(&u_zero, 0.0)?;
    let (u_lin, _, _) = solve_sparse_ldlt_spd(&k0, &f_ext_full)?;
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
            let mut step_conv = false;
            let mut inversion_blocked = false;
            let mut last_inv_err: Option<String> = None;

            for iter in 0..19 {
                let (f_int, k_t, vm) = assemble_tl(&u_sub, 0.0)?;
                vm_sub = vm;
                let mut rhs = vec![0.0_f64; n_dof];
                let mut r_norm_sq = 0.0_f64;
                for d in 0..n_dof {
                    if !fixed_dof_set.contains(&d) {
                        let r = lam * f_ext_full[d] - f_int[d];
                        rhs[d] = r;
                        r_norm_sq += r * r;
                    }
                }
                let r0 = r_norm_sq.sqrt();
                if r0.is_finite() && r0 <= 1e-4 * target_norm {
                    step_conv = true;
                    break;
                }
                if iter == 18 {
                    break;
                }
                total_iters += 1;
                let du = match solve_sparse_ldlt_spd(&k_t, &rhs) {
                    Ok((sol, _, _)) => sol,
                    Err(_) => {
                        // Scale-relative diagonal Levenberg-Marquardt regularization; on persistent indefiniteness
                        // break out to trigger adaptive load sub-stepping instead of aborting immediately.
                        let (_, k_reg, _) = assemble_tl(&u_sub, 1e-3)?;
                        match solve_sparse_ldlt_spd(&k_reg, &rhs) {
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
                        Ok((fi_try, _, vm_try)) => {
                            let mut r_try_sq = 0.0_f64;
                            for d in 0..n_dof {
                                if !fixed_dof_set.contains(&d) {
                                    let r = lam * f_ext_full[d] - fi_try[d];
                                    r_try_sq += r * r;
                                }
                            }
                            let r_try = r_try_sq.sqrt();
                            if r_try.is_finite()
                                && (r_try <= r0 * 1.02 || r_try <= 1e-4 * target_norm)
                            {
                                u_sub = u_try;
                                vm_sub = vm_try;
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
    let stiffening = if max_disp > 1e-12 {
        linear_max_disp / max_disp
    } else {
        1.0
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
    })
}
