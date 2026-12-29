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

use crate::fem_direct::{
    compute_tet4_quality_and_zz_error, solve_sparse_ldlt_spd, verify_rigid_body_constraints,
    FemQualityReport, SparseLdltFactor, SparseSymCsc,
};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet, VecDeque};

/// Computes `Tet4` positive volume `V` (in mm^3) and shape-function spatial gradients
/// `dN/dx, dN/dy, dN/dz` (1/mm) using a **scale-invariant** degeneracy test (`|det| > 1e-10 * l_rms^3`).
/// Works identically for micro-parts (`< 0.1 mm`) and macro-structures while rejecting flat slivers.
pub(crate) fn tet4_vol_and_grads(pts: [[f64; 3]; 4]) -> Option<(f64, [[f64; 3]; 4])> {
    let [p0, p1, p2, p3] = pts;
    let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let e3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
    let e12 = [p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]];
    let e13 = [p3[0] - p1[0], p3[1] - p1[1], p3[2] - p1[2]];
    let e23 = [p3[0] - p2[0], p3[1] - p2[1], p3[2] - p2[2]];

    let norm2 = |v: [f64; 3]| v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    let sum_l2 = norm2(e1) + norm2(e2) + norm2(e3) + norm2(e12) + norm2(e13) + norm2(e23);
    let l_rms = (sum_l2 / 6.0).sqrt();
    if !l_rms.is_finite() || l_rms <= 0.0 {
        return None;
    }

    // Jacobian columns are [e1, e2, e3]; det(J) = e1 . (e2 x e3)
    let c00 = e2[1] * e3[2] - e2[2] * e3[1];
    let c01 = e2[2] * e3[0] - e2[0] * e3[2];
    let c02 = e2[0] * e3[1] - e2[1] * e3[0];
    let det = e1[0] * c00 + e1[1] * c01 + e1[2] * c02;
    let scale_floor = (1e-10 * l_rms * l_rms * l_rms).max(1e-300);
    if !det.is_finite() || det.abs() <= scale_floor {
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

fn tri_area_checked_mm2(p0: [f64; 3], p1: [f64; 3], p2: [f64; 3]) -> Option<f64> {
    let a = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
    let b = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
    let c = [p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]];
    let e_max_sq = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2])
        .max(b[0] * b[0] + b[1] * b[1] + b[2] * b[2])
        .max(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
    if !e_max_sq.is_finite() || e_max_sq <= 0.0 {
        return None;
    }
    let cx = a[1] * b[2] - a[2] * b[1];
    let cy = a[2] * b[0] - a[0] * b[2];
    let cz = a[0] * b[1] - a[1] * b[0];
    let two_area = (cx * cx + cy * cy + cz * cz).sqrt();
    if !two_area.is_finite() || two_area <= 1e-10 * e_max_sq {
        return None;
    }
    Some(0.5 * two_area)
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

/// Explicit First-Law energy-balance acceptance classification for steady-state thermal FEM.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum ThermalBalanceStatus {
    /// Global steady-state energy balance satisfied within strict industrial tolerance (`<= 1%`).
    #[default]
    Balanced,
    /// Energy balance residual elevated (`1% < err <= 5%`) — check mesh refinement and BC consistency.
    Warning,
    /// Energy balance violated (`> 5%` or non-finite) — thermal solution cannot be accepted as valid.
    Imbalanced,
}

/// Strict industrial acceptance thresholds for steady-state First-Law thermal energy conservation.
pub const THERMAL_BALANCE_STRICT_LIMIT: f64 = 0.01;
pub const THERMAL_BALANCE_FAIL_LIMIT: f64 = 0.05;

/// Classifies the relative global thermal energy-balance residual `|sum Q| / sum |Q|`.
pub fn classify_thermal_balance(heat_balance_error_rel: f64) -> ThermalBalanceStatus {
    if !heat_balance_error_rel.is_finite() || heat_balance_error_rel > THERMAL_BALANCE_FAIL_LIMIT {
        ThermalBalanceStatus::Imbalanced
    } else if heat_balance_error_rel > THERMAL_BALANCE_STRICT_LIMIT {
        ThermalBalanceStatus::Warning
    } else {
        ThermalBalanceStatus::Balanced
    }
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
    #[serde(default)]
    pub applied_dirichlet_nodes: usize,
    #[serde(default)]
    pub applied_convection_tris: usize,
    #[serde(default)]
    pub applied_heat_flux_tris: usize,
    /// Global First-Law steady-state heat conservation error `|sum Q| / sum |Q|`.
    #[serde(default)]
    pub heat_balance_error_rel: f64,
    /// Explicit energy-balance acceptance verdict (`<= 1%` Balanced, `<= 5%` Warning, `> 5%` Imbalanced).
    #[serde(default)]
    pub balance_status: ThermalBalanceStatus,
    /// True only when `balance_status != ThermalBalanceStatus::Imbalanced`.
    #[serde(default = "default_true_thermal")]
    pub energy_balance_passed: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub quality: Option<FemQualityReport>,
    #[serde(default)]
    pub warnings: Vec<String>,
    /// Optional Schema v3 cryptographic pre-solve & result-payload integrity certificate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub integrity: Option<crate::fem::MultiPhysicsIntegrityCertificate>,
}

impl ThermalAnalysisResult {
    /// Pillar 1 verification: checks Schema v3 cryptographic seal, solver kind (`Thermal`),
    /// non-forged validation level, discrete volume/BC digests, and live result-payload SHA-256.
    pub fn verify_integrity_detailed(&self) -> crate::fem::MultiPhysicsIntegrityReport {
        crate::fem::verify_thermal_result_integrity_detailed(self)
    }

    pub fn verify_integrity(&self) -> bool {
        self.verify_integrity_detailed().valid
    }

    /// Pillar 1b verification: verifies cryptographic integrity AND exact pre-solve binding
    /// against `(expected_binding, expected_config, expected_mesh, expected_mass_props, expected_registry)`.
    pub fn verify_model_binding(
        &self,
        expected_binding: &crate::fem::FemModelBindingContext,
        expected_config: &crate::fem::ThermalFemConfig,
        expected_mesh: &hainbuch_kernel::RenderMesh,
        expected_mass_props: &hainbuch_kernel::MassProperties,
        expected_registry: Option<&crate::tnp::TnpRegistry>,
    ) -> Result<(), Vec<String>> {
        crate::fem::verify_thermal_result_model_binding(
            self,
            expected_binding,
            expected_config,
            expected_mesh,
            expected_mass_props,
            expected_registry,
        )
    }

    /// Pillar 2 verification: internal numerical self-consistency (finite temperatures/fluxes,
    /// linear residual `<= 1e-5`, First-Law energy balance `<= 5%`, valid mesh quality).
    pub fn verify_numerical_invariants(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.dof_count < 4 || self.temperatures_c.len() != self.dof_count {
            errs.push(format!(
                "Ungueltige Thermal-DOF-Anzahl (dof_count={}, temperatures_c={}).",
                self.dof_count,
                self.temperatures_c.len()
            ));
        }
        if !self.min_temp_c.is_finite()
            || !self.max_temp_c.is_finite()
            || self.min_temp_c < -273.15
            || self.max_temp_c < self.min_temp_c - 1e-9
        {
            errs.push(format!(
                "Ungueltiger Temperaturbereich [{}, {}] C.",
                self.min_temp_c, self.max_temp_c
            ));
        }
        if self
            .temperatures_c
            .iter()
            .any(|t| !t.is_finite() || *t < -273.15)
        {
            errs.push("Nicht-endliche oder unphysikalische (< -273.15 C) Knotentemperatur.".into());
        }
        if !self.max_heat_flux_w_m2.is_finite() || self.max_heat_flux_w_m2 < 0.0 {
            errs.push(format!(
                "Ungueltiger maximaler Waermestrom ({}).",
                self.max_heat_flux_w_m2
            ));
        }
        if self
            .element_flux_w_m2
            .iter()
            .any(|q| q.iter().any(|c| !c.is_finite()))
        {
            errs.push("Nicht-endlicher Element-Waermestromvektor.".into());
        }
        if !self.relative_residual.is_finite() || self.relative_residual > 1e-5 {
            errs.push(format!(
                "Thermisches Solver-Residuum zu gross ({:.3e} > 1e-5).",
                self.relative_residual
            ));
        }
        let expected_status = classify_thermal_balance(self.heat_balance_error_rel);
        if !self.heat_balance_error_rel.is_finite()
            || !self.energy_balance_passed
            || self.balance_status == ThermalBalanceStatus::Imbalanced
            || expected_status == ThermalBalanceStatus::Imbalanced
        {
            errs.push(format!(
                "1. Hauptsatz Energiebilanz verletzt (rel_err={:.3e}, status={:?}).",
                self.heat_balance_error_rel, self.balance_status
            ));
        }
        if let Some(ref q) = self.quality {
            if q.inverted_elements > 0
                || !q.min_scaled_jacobian.is_finite()
                || q.min_scaled_jacobian < 0.0
            {
                errs.push(format!(
                    "Thermisches Netz enthaelt {} invertierte Elemente oder ungueltigen Jacobian ({}).",
                    q.inverted_elements, q.min_scaled_jacobian
                ));
            }
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }
}

fn default_true_thermal() -> bool {
    true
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
    if !input.internal_heat_w_m3.is_finite() {
        return Err("Thermal internal heat generation must be finite".into());
    }
    if input
        .nodes_mm
        .iter()
        .any(|p| p.iter().any(|v| !v.is_finite()))
    {
        return Err("Thermal mesh contains non-finite node coordinates".into());
    }

    let mut warnings: Vec<String> = Vec::new();

    // Consistent mm-W-K units:
    // k [W/(m*K)] = k * 1e-3 [W/(mm*K)]
    // h [W/(m^2*K)] = h * 1e-6 [W/(mm^2*K)]
    // q'' [W/m^2] = q'' * 1e-6 [W/mm^2]
    // q_dot [W/m^3] = q_dot * 1e-9 [W/mm^3]
    let k_mm = input.conductivity_w_mk * 1e-3;
    let q_dot_mm = input.internal_heat_w_m3 * 1e-9;

    // 1. Strictly validate ALL Dirichlet, convection, and heat-flux boundary conditions upfront
    let mut fixed_t: HashMap<usize, f64> = HashMap::new();
    let mut dup_dirichlet = 0usize;
    for bc in &input.dirichlet_bcs {
        if !bc.temperature_c.is_finite() || bc.temperature_c < -273.15 {
            return Err(format!(
                "Thermal Dirichlet temperature ({}) must be finite and >= -273.15 C",
                bc.temperature_c
            ));
        }
        for &nid in &bc.node_indices {
            if nid >= n {
                return Err(format!(
                    "Thermal Dirichlet node index {nid} out of bounds (num_nodes={n})"
                ));
            }
            if let Some(&prev) = fixed_t.get(&nid) {
                if (prev - bc.temperature_c).abs() > 1e-6 {
                    return Err(format!(
                        "Conflicting thermal Dirichlet temperatures on node {nid}: {prev:.4} C vs {:.4} C",
                        bc.temperature_c
                    ));
                }
                dup_dirichlet += 1;
            } else {
                fixed_t.insert(nid, bc.temperature_c);
            }
        }
    }
    if dup_dirichlet > 0 {
        warnings.push(format!(
            "{dup_dirichlet} identische doppelte Dirichlet-Temperaturbedingungen dedupliziert"
        ));
    }

    let mut conv_nodes: HashSet<usize> = HashSet::new();
    let mut applied_convection_tris = 0usize;
    for conv in &input.convection_bcs {
        if !conv.h_w_m2k.is_finite()
            || conv.h_w_m2k < 0.0
            || !conv.t_ambient_c.is_finite()
            || conv.t_ambient_c < -273.15
        {
            return Err(
                "Invalid thermal convection parameters (h >= 0, T_amb >= -273.15 C)".into(),
            );
        }
        for &tri in &conv.surface_tris {
            if tri.iter().any(|&id| id >= n) {
                return Err(format!(
                    "Thermal convection triangle {:?} references node index >= {n}",
                    tri
                ));
            }
            if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                return Err(format!(
                    "Thermal convection triangle {:?} contains duplicate vertices",
                    tri
                ));
            }
            if conv.h_w_m2k > 0.0
                && tri_area_checked_mm2(
                    input.nodes_mm[tri[0]],
                    input.nodes_mm[tri[1]],
                    input.nodes_mm[tri[2]],
                )
                .is_some()
            {
                applied_convection_tris += 1;
                for &id in &tri {
                    conv_nodes.insert(id);
                }
            }
        }
    }

    let mut applied_heat_flux_tris = 0usize;
    for hf in &input.heat_flux_bcs {
        if !hf.flux_w_m2.is_finite() {
            return Err("Invalid thermal heat flux (must be finite)".into());
        }
        for &tri in &hf.surface_tris {
            if tri.iter().any(|&id| id >= n) {
                return Err(format!(
                    "Thermal heat flux triangle {:?} references node index >= {n}",
                    tri
                ));
            }
            if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                return Err(format!(
                    "Thermal heat flux triangle {:?} contains duplicate vertices",
                    tri
                ));
            }
            if tri_area_checked_mm2(
                input.nodes_mm[tri[0]],
                input.nodes_mm[tri[1]],
                input.nodes_mm[tri[2]],
            )
            .is_some()
            {
                applied_heat_flux_tris += 1;
            }
        }
    }

    if fixed_t.is_empty() && applied_convection_tris == 0 {
        return Err(
            "Thermal problem is singular: specify at least one fixed temperature or positive-area convection BC"
                .into(),
        );
    }

    // Verify per-component thermal anchoring
    let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut active_node = vec![false; n];
    for &tet in &input.tets {
        if tet.iter().any(|&id| id >= n) {
            return Err("Tet4 node index out of bounds".into());
        }
        for &id in &tet {
            active_node[id] = true;
        }
        for a in 0..4 {
            for b in (a + 1)..4 {
                adj[tet[a]].push(tet[b]);
                adj[tet[b]].push(tet[a]);
            }
        }
    }
    let mut visited = vec![false; n];
    let mut queue = VecDeque::new();
    let mut comp_id = 0usize;
    for start in 0..n {
        if !active_node[start] || visited[start] {
            continue;
        }
        comp_id += 1;
        visited[start] = true;
        queue.push_back(start);
        let mut anchored = false;
        while let Some(u) = queue.pop_front() {
            if fixed_t.contains_key(&u) || conv_nodes.contains(&u) {
                anchored = true;
            }
            for &v in &adj[u] {
                if !visited[v] {
                    visited[v] = true;
                    queue.push_back(v);
                }
            }
        }
        if !anchored {
            return Err(format!(
                "Thermal problem is singular on disconnected component #{comp_id}: no fixed temperature or convection BC on component"
            ));
        }
    }

    let mut raw_triplets: Vec<(usize, usize, f64)> = Vec::with_capacity(input.tets.len() * 10);
    let mut rhs = vec![0.0_f64; n];

    // Assemble Tet4 conduction stiffness and volumetric heat load
    let mut valid_elems = 0usize;
    let mut q_gen_total_w = 0.0_f64;
    for &tet in &input.tets {
        let pts = [
            input.nodes_mm[tet[0]],
            input.nodes_mm[tet[1]],
            input.nodes_mm[tet[2]],
            input.nodes_mm[tet[3]],
        ];
        let Some((vol, grads)) = tet4_vol_and_grads(pts) else {
            return Err(format!(
                "Degenerate Tet4 element {:?} encountered in thermal FEM",
                tet
            ));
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
        q_gen_total_w += q_dot_mm * vol;
    }
    if valid_elems == 0 {
        return Err("All Tet4 elements are degenerate".into());
    }

    // Assemble Robin convective surface triangles
    for conv in &input.convection_bcs {
        let h_mm = conv.h_w_m2k * 1e-6;
        if h_mm == 0.0 {
            continue;
        }
        for &tri in &conv.surface_tris {
            let Some(area) = tri_area_checked_mm2(
                input.nodes_mm[tri[0]],
                input.nodes_mm[tri[1]],
                input.nodes_mm[tri[2]],
            ) else {
                continue;
            };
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
    let mut q_flux_total_w = 0.0_f64;
    for hf in &input.heat_flux_bcs {
        let q_mm = hf.flux_w_m2 * 1e-6;
        for &tri in &hf.surface_tris {
            let Some(area) = tri_area_checked_mm2(
                input.nodes_mm[tri[0]],
                input.nodes_mm[tri[1]],
                input.nodes_mm[tri[2]],
            ) else {
                continue;
            };
            let load = q_mm * area / 3.0;
            for &nid in &tri {
                rhs[nid] += load;
            }
            q_flux_total_w += q_mm * area;
        }
    }

    // Keep uneliminated matrix + rhs for exact Dirichlet heat-reaction & energy-balance verification
    let k_raw = SparseSymCsc::try_from_triplets(n, &raw_triplets)?;
    let rhs_raw = rhs.clone();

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

    let k_mat = SparseSymCsc::try_from_triplets(n, &final_triplets)?;
    let (temps, rel_res, _nnz) = solve_sparse_ldlt_spd(&k_mat, &rhs)?;
    if !rel_res.is_finite() || rel_res > 1e-5 {
        return Err(format!(
            "Thermal FEM solver residual too large (rel_res={rel_res:.3e} > 1e-5)"
        ));
    }
    if temps.iter().any(|t| !t.is_finite()) {
        return Err("Thermal FEM produced non-finite temperatures".into());
    }

    // Global First-Law steady-state heat conservation check:
    // At equilibrium K_raw * T = rhs_raw + R_dirichlet => sum_i (R_dirichlet)_i + Q_gen + Q_flux + Q_conv_net == 0
    let kt_raw = k_raw.matvec(&temps);
    let mut q_dir_in_w = 0.0_f64;
    let mut q_dir_abs_w = 0.0_f64;
    for &nid in fixed_t.keys() {
        let r_i = kt_raw[nid] - rhs_raw[nid];
        q_dir_in_w += r_i;
        q_dir_abs_w += r_i.abs();
    }
    let mut q_conv_in_w = 0.0_f64;
    let mut q_conv_abs_w = 0.0_f64;
    for conv in &input.convection_bcs {
        let h_mm = conv.h_w_m2k * 1e-6;
        if h_mm == 0.0 {
            continue;
        }
        for &tri in &conv.surface_tris {
            if let Some(area) = tri_area_checked_mm2(
                input.nodes_mm[tri[0]],
                input.nodes_mm[tri[1]],
                input.nodes_mm[tri[2]],
            ) {
                let t_avg = (temps[tri[0]] + temps[tri[1]] + temps[tri[2]]) / 3.0;
                let dq = h_mm * area * (conv.t_ambient_c - t_avg);
                q_conv_in_w += dq;
                q_conv_abs_w += dq.abs();
            }
        }
    }
    let q_net_w = q_gen_total_w + q_flux_total_w + q_conv_in_w + q_dir_in_w;
    let q_scale_w = q_gen_total_w.abs() + q_flux_total_w.abs() + q_conv_abs_w + q_dir_abs_w;
    // Scale-aware floating-point roundoff floor for isothermal / zero-flux fields (`K * T ~ 0`):
    // prevents dividing ~1e-12 W cancellation noise by ~1e-12 W into a spurious 100% error.
    let t_abs_max = temps.iter().copied().map(f64::abs).fold(1.0_f64, f64::max);
    let k_diag_sum: f64 = raw_triplets
        .iter()
        .filter(|&&(r, c, _)| r == c)
        .map(|&(_, _, v)| v.abs())
        .sum();
    let q_roundoff_floor_w = (k_diag_sum * t_abs_max * 1e-11).max(1e-9);
    let heat_balance_error_rel = if q_scale_w > q_roundoff_floor_w {
        q_net_w.abs() / q_scale_w
    } else {
        0.0
    };
    let balance_status = classify_thermal_balance(heat_balance_error_rel);
    let energy_balance_passed = balance_status != ThermalBalanceStatus::Imbalanced;
    if balance_status == ThermalBalanceStatus::Imbalanced {
        return Err(format!(
            "Thermal FEM energy balance violated: rel_err={heat_balance_error_rel:.3e} > {THERMAL_BALANCE_FAIL_LIMIT:.2} (net Q={q_net_w:.3e} W)"
        ));
    }
    if balance_status == ThermalBalanceStatus::Warning {
        warnings.push(format!(
            "Wärmebilanz-Residuum erhöht: {:.3e} > {:.2} (Netto={q_net_w:.3e} W)",
            heat_balance_error_rel, THERMAL_BALANCE_STRICT_LIMIT
        ));
    }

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

    let quality = compute_tet4_quality_and_zz_error(&input.nodes_mm, &input.tets, &[]);
    warnings.extend(quality.warnings.iter().cloned());

    Ok(ThermalAnalysisResult {
        temperatures_c: temps,
        min_temp_c: min_t,
        max_temp_c: max_t,
        element_flux_w_m2: elem_flux,
        max_heat_flux_w_m2: max_flux,
        relative_residual: rel_res,
        dof_count: n,
        applied_dirichlet_nodes: fixed_t.len(),
        applied_convection_tris,
        applied_heat_flux_tris,
        heat_balance_error_rel,
        balance_status,
        energy_balance_passed,
        quality: Some(quality),
        warnings,
        integrity: None,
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
    #[serde(default)]
    pub max_eigen_residual: f64,
    /// Optional Schema v3 cryptographic pre-solve & result-payload integrity certificate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub integrity: Option<crate::fem::MultiPhysicsIntegrityCertificate>,
}

impl BucklingAnalysisResult {
    /// Pillar 1 verification: checks Schema v3 cryptographic seal, solver kind (`Buckling`),
    /// non-forged validation level, discrete volume/BC digests, and live result-payload SHA-256.
    pub fn verify_integrity_detailed(&self) -> crate::fem::MultiPhysicsIntegrityReport {
        crate::fem::verify_buckling_result_integrity_detailed(self)
    }

    pub fn verify_integrity(&self) -> bool {
        self.verify_integrity_detailed().valid
    }

    /// Pillar 1b verification: verifies cryptographic integrity AND exact pre-solve binding
    /// against `(expected_binding, expected_config, expected_mesh, expected_mass_props, expected_registry)`.
    pub fn verify_model_binding(
        &self,
        expected_binding: &crate::fem::FemModelBindingContext,
        expected_config: &crate::fem::BucklingFemConfig,
        expected_mesh: &hainbuch_kernel::RenderMesh,
        expected_mass_props: &hainbuch_kernel::MassProperties,
        expected_registry: Option<&crate::tnp::TnpRegistry>,
    ) -> Result<(), Vec<String>> {
        crate::fem::verify_buckling_result_model_binding(
            self,
            expected_binding,
            expected_config,
            expected_mesh,
            expected_mass_props,
            expected_registry,
        )
    }

    /// Pillar 2 verification: internal numerical self-consistency (positive finite critical load
    /// factor, consistent leading eigenmode, Rayleigh-Ritz residual `<= 5%`, valid pre-buckling).
    pub fn verify_numerical_invariants(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if self.dof_count < 12 || !self.dof_count.is_multiple_of(3) {
            errs.push(format!("Ungueltige Beul-DOF-Anzahl ({}).", self.dof_count));
        }
        if !self.critical_load_factor.is_finite() || self.critical_load_factor <= 0.0 {
            errs.push(format!(
                "Ungueltiger kritischer Beullastfaktor ({}).",
                self.critical_load_factor
            ));
        }
        if self.buckling_safe != (self.critical_load_factor > 1.0) {
            errs.push(format!(
                "Inkonsistentes buckling_safe={} bei critical_load_factor={:.4}.",
                self.buckling_safe, self.critical_load_factor
            ));
        }
        if !self.pre_buckling_max_disp_mm.is_finite() || self.pre_buckling_max_disp_mm < 0.0 {
            errs.push(format!(
                "Ungueltige Vorbeul-Verschiebung ({}).",
                self.pre_buckling_max_disp_mm
            ));
        }
        if !self.max_eigen_residual.is_finite()
            || self.max_eigen_residual < 0.0
            || self.max_eigen_residual > 0.05
        {
            errs.push(format!(
                "Beul-Eigenwertresiduum zu gross ({:.3e} > 5e-2).",
                self.max_eigen_residual
            ));
        }
        if self.modes.is_empty() {
            errs.push("Keine Beul-Eigenmoden extrahiert.".into());
        } else {
            let lead = self.modes[0].load_factor;
            if !lead.is_finite()
                || (lead - self.critical_load_factor).abs() > 1e-6 * lead.abs().max(1.0)
            {
                errs.push(format!(
                    "Fuehrender Beulmode ({lead}) stimmt nicht mit critical_load_factor ({}) ueberein.",
                    self.critical_load_factor
                ));
            }
            for (idx, m) in self.modes.iter().enumerate() {
                if !m.load_factor.is_finite() || m.load_factor <= 0.0 {
                    errs.push(format!(
                        "Beulmode #{} hat ungueltigen Lastfaktor ({}).",
                        idx + 1,
                        m.load_factor
                    ));
                }
                if m.mode_shape.len() != self.dof_count
                    || m.mode_shape.iter().any(|v| !v.is_finite())
                {
                    errs.push(format!(
                        "Beulmode #{} hat ungueltige Eigenform-Laenge oder nicht-endliche Werte.",
                        idx + 1
                    ));
                }
                if idx > 0 && m.load_factor + 1e-9 < self.modes[idx - 1].load_factor {
                    errs.push(format!(
                        "Beul-Eigenmoden sind nicht monoton aufsteigend sortiert (Mode {} < Mode {}).",
                        idx + 1,
                        idx
                    ));
                }
            }
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }
}

pub(crate) fn isotropic_d_matrix(e_mpa: f64, nu: f64) -> [[f64; 6]; 6] {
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

pub(crate) fn tet4_b_matrix(grads: &[[f64; 3]; 4]) -> [[f64; 12]; 6] {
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
    if input
        .nodes_mm
        .iter()
        .any(|p| p.iter().any(|v| !v.is_finite()))
    {
        return Err("Buckling mesh contains non-finite node coordinates".into());
    }
    if !input.youngs_modulus_mpa.is_finite()
        || input.youngs_modulus_mpa <= 0.0
        || !input.poissons_ratio.is_finite()
        || input.poissons_ratio < 0.0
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
        if nid >= n_nodes {
            return Err(format!(
                "Buckling fixed node index {nid} out of bounds (num_nodes={n_nodes})"
            ));
        }
        fixed_dofs.insert(3 * nid);
        fixed_dofs.insert(3 * nid + 1);
        fixed_dofs.insert(3 * nid + 2);
    }
    verify_rigid_body_constraints(&input.nodes_mm, &fixed_dofs, &input.tets)?;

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
            return Err(
                "Degenerate or inverted Tet4 element encountered in linear buckling analysis"
                    .into(),
            );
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
        if nid >= n_nodes {
            return Err(format!(
                "Buckling force node index {nid} out of bounds (num_nodes={n_nodes})"
            ));
        }
        for (c, &fc) in f.iter().enumerate() {
            if !fc.is_finite() {
                return Err(format!(
                    "Non-finite buckling force component on node {nid} axis {c}"
                ));
            }
            let d = 3 * nid + c;
            if !fixed_dofs.contains(&d) {
                f_vec[d] += fc;
            }
        }
    }
    for &v in &f_vec {
        f_norm_sq += v * v;
    }
    if !f_norm_sq.is_finite() || f_norm_sq < 1e-18 {
        return Err("Net applied buckling load on free DOFs is zero or non-finite".into());
    }

    // Step 1: Factorize K once via Sparse LDL^T & verify strict SPD before solving pre-buckling u_0
    let k_mat = SparseSymCsc::try_from_triplets(n_dof, &k_triplets)?;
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
    if u0.iter().any(|v| !v.is_finite()) {
        return Err("Pre-buckling displacement vector contains non-finite values".into());
    }
    let ku0_chk = k_mat.matvec(&u0);
    let res0_sq: f64 = f_vec
        .iter()
        .zip(&ku0_chk)
        .map(|(a, b)| (a - b).powi(2))
        .sum();
    let pre_rel_res = (res0_sq / f_norm_sq).sqrt();
    if !pre_rel_res.is_finite() || pre_rel_res > 1e-4 {
        return Err(format!(
            "Pre-buckling linear solve failed tolerance (rel_res={pre_rel_res:.3e} > 1e-4)"
        ));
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
                if !neg_val.is_finite() || neg_val == 0.0 {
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
    let neg_kg = SparseSymCsc::try_from_triplets(n_dof, &neg_kg_triplets)?;

    // Step 3: Extract largest positive eigenvalues mu of K^{-1} (-K_G) via a K-orthonormal
    // Lanczos / Krylov subspace + symmetric Jacobi Rayleigh-Ritz diagonalization.
    let target_modes = input.num_modes.clamp(1, 6);
    let free_count = n_dof.saturating_sub(fixed_dofs.len());
    let subspace_dim = free_count.min((target_modes * 8).max(32)).min(64);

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
    let mut max_eigen_residual = 0.0_f64;
    for (idx_cand, (mu, eig_col)) in pos_eigs.into_iter().enumerate() {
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
        if !rel_eig_res.is_finite() || rel_eig_res > 0.05 {
            if idx_cand == 0 && modes.is_empty() {
                return Err(format!(
                    "Leading buckling eigenmode did not converge (rel_eig_res={rel_eig_res:.3e} > 5e-2)"
                ));
            }
            continue;
        }
        max_eigen_residual = max_eigen_residual.max(rel_eig_res);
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
        max_eigen_residual,
        integrity: None,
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
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub quality: Option<FemQualityReport>,
    /// Optional Schema v3 cryptographic pre-solve & result-payload integrity certificate.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub integrity: Option<crate::fem::MultiPhysicsIntegrityCertificate>,
}

impl ThermoMechanicalResult {
    /// Pillar 1 verification: checks Schema v3 cryptographic seal, solver kind (`ThermoMechanical`),
    /// non-forged validation level, discrete volume/BC digests, and live result-payload SHA-256.
    pub fn verify_integrity_detailed(&self) -> crate::fem::MultiPhysicsIntegrityReport {
        crate::fem::verify_thermomechanical_result_integrity_detailed(self)
    }

    pub fn verify_integrity(&self) -> bool {
        self.verify_integrity_detailed().valid
    }

    /// Pillar 1b verification: verifies cryptographic integrity AND exact pre-solve binding
    /// against `(expected_binding, expected_config, expected_mesh, expected_mass_props, expected_registry)`.
    pub fn verify_model_binding(
        &self,
        expected_binding: &crate::fem::FemModelBindingContext,
        expected_config: &crate::fem::ThermoMechanicalFemConfig,
        expected_mesh: &hainbuch_kernel::RenderMesh,
        expected_mass_props: &hainbuch_kernel::MassProperties,
        expected_registry: Option<&crate::tnp::TnpRegistry>,
    ) -> Result<(), Vec<String>> {
        crate::fem::verify_thermomechanical_result_model_binding(
            self,
            expected_binding,
            expected_config,
            expected_mesh,
            expected_mass_props,
            expected_registry,
        )
    }

    /// Pillar 2 verification: internal numerical self-consistency across both the coupled thermal
    /// field and mechanical stress/displacement solve.
    pub fn verify_numerical_invariants(&self) -> Result<(), Vec<String>> {
        let mut errs = Vec::new();
        if let Err(th_errs) = self.thermal.verify_numerical_invariants() {
            errs.extend(th_errs);
        }
        let expected_dofs = self.thermal.dof_count.saturating_mul(3);
        if self.dof_count < 12
            || self.dof_count != expected_dofs
            || self.displacements_mm.len() != self.thermal.dof_count
        {
            errs.push(format!(
                "Thermo-mechanische DOF-/Knotenanzahl inkonsistent (dof_count={}, thermal_dofs={}, displacements={}).",
                self.dof_count,
                self.thermal.dof_count,
                self.displacements_mm.len()
            ));
        }
        if !self.ref_temp_c.is_finite() || !self.alpha_per_k.is_finite() || self.alpha_per_k < 0.0 {
            errs.push(format!(
                "Ungueltige thermomechanische Werkstoffparameter (T_ref={}, alpha={}).",
                self.ref_temp_c, self.alpha_per_k
            ));
        }
        if !self.max_displacement_mm.is_finite() || self.max_displacement_mm < 0.0 {
            errs.push(format!(
                "Ungueltige maximale Verschiebung ({}).",
                self.max_displacement_mm
            ));
        }
        if !self.max_von_mises_mpa.is_finite() || self.max_von_mises_mpa < 0.0 {
            errs.push(format!(
                "Ungueltige maximale Von-Mises-Spannung ({}).",
                self.max_von_mises_mpa
            ));
        }
        if !self.min_safety_factor.is_finite() || self.min_safety_factor < 0.0 {
            errs.push(format!(
                "Ungueltiger Sicherheitsfaktor ({}).",
                self.min_safety_factor
            ));
        }
        if !self.relative_residual.is_finite() || self.relative_residual > 1e-5 {
            errs.push(format!(
                "Thermo-mechanisches Solver-Residuum zu gross ({:.3e} > 1e-5).",
                self.relative_residual
            ));
        }
        let mut live_max_disp = 0.0_f64;
        let mut disp_finite = true;
        for u in &self.displacements_mm {
            if u.iter().any(|c| !c.is_finite()) {
                errs.push("Nicht-endliche thermo-mechanische Verschiebungskomponente.".into());
                disp_finite = false;
                break;
            }
            let mag = (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt();
            live_max_disp = live_max_disp.max(mag);
        }
        if disp_finite
            && self.max_displacement_mm.is_finite()
            && (self.max_displacement_mm - live_max_disp).abs() > 1e-6 * live_max_disp.max(1.0)
        {
            errs.push(format!(
                "max_displacement_mm ({:.6}) stimmt nicht mit displacements_mm-Maximum ({:.6}) ueberein.",
                self.max_displacement_mm, live_max_disp
            ));
        }
        if self.element_stress_voigt_mpa.len() != self.element_von_mises_mpa.len()
            || self.element_von_mises_mpa.is_empty()
        {
            errs.push("Inkonsistente oder leere Element-Spannungsfelder.".into());
        }
        if !self.thermal.element_flux_w_m2.is_empty()
            && self.thermal.element_flux_w_m2.len() != self.element_von_mises_mpa.len()
        {
            errs.push(format!(
                "Elementanzahl im thermischen Flussfeld ({}) weicht von mechanischem Spannungsfeld ({}) ab.",
                self.thermal.element_flux_w_m2.len(),
                self.element_von_mises_mpa.len()
            ));
        }
        let mut live_max_vm = 0.0_f64;
        let mut vm_all_valid = true;
        for &vm in &self.element_von_mises_mpa {
            if !vm.is_finite() || vm < 0.0 {
                errs.push("Nicht-endliche oder negative Element-Von-Mises-Spannung.".into());
                vm_all_valid = false;
                break;
            }
            live_max_vm = live_max_vm.max(vm);
        }
        let mut voigt_all_finite = true;
        let mut voigt_mismatch = false;
        for (idx, sig) in self.element_stress_voigt_mpa.iter().enumerate() {
            if sig.iter().any(|c| !c.is_finite()) {
                errs.push(format!(
                    "Nicht-endliche Voigt-Spannungskomponente in Element #{idx}."
                ));
                voigt_all_finite = false;
                break;
            }
            if let Some(&vm) = self.element_von_mises_mpa.get(idx) {
                if vm.is_finite() && vm >= 0.0 {
                    let d01 = sig[0] - sig[1];
                    let d12 = sig[1] - sig[2];
                    let d20 = sig[2] - sig[0];
                    let expected_vm = (0.5
                        * (d01 * d01
                            + d12 * d12
                            + d20 * d20
                            + 6.0 * (sig[3] * sig[3] + sig[4] * sig[4] + sig[5] * sig[5])))
                        .sqrt();
                    if !expected_vm.is_finite()
                        || (expected_vm - vm).abs() > 1e-4 * expected_vm.max(vm).max(1.0)
                    {
                        errs.push(format!(
                            "Element #{idx} Voigt-Von-Mises-Spannung ({expected_vm:.6} MPa) weicht von element_von_mises_mpa ({vm:.6} MPa) ab."
                        ));
                        voigt_mismatch = true;
                        break;
                    }
                }
            }
        }
        if voigt_all_finite
            && !voigt_mismatch
            && vm_all_valid
            && self.max_von_mises_mpa.is_finite()
            && (self.max_von_mises_mpa - live_max_vm).abs() > 1e-6 * live_max_vm.max(1.0)
        {
            errs.push(format!(
                "max_von_mises_mpa ({:.6}) stimmt nicht mit element_von_mises_mpa-Maximum ({:.6}) ueberein.",
                self.max_von_mises_mpa, live_max_vm
            ));
        }
        if let Some(ref q) = self.quality {
            if q.inverted_elements > 0
                || !q.min_scaled_jacobian.is_finite()
                || q.min_scaled_jacobian < 0.0
            {
                errs.push(format!(
                    "Thermo-mechanisches Netz enthaelt {} invertierte Elemente oder ungueltigen Jacobian ({}).",
                    q.inverted_elements, q.min_scaled_jacobian
                ));
            }
        }
        if errs.is_empty() {
            Ok(())
        } else {
            Err(errs)
        }
    }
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
        || input.poissons_ratio < 0.0
        || input.poissons_ratio >= 0.495
    {
        return Err("Invalid Young's modulus or Poisson's ratio for thermo-mechanical FEM".into());
    }
    if !input.yield_strength_mpa.is_finite() || input.yield_strength_mpa <= 0.0 {
        return Err(
            "Yield strength yield_strength_mpa must be finite and > 0 MPa for thermo-mechanical FEM"
                .into(),
        );
    }
    let n_nodes = input.thermal.nodes_mm.len();
    let n_dof = n_nodes * 3;
    if input.fixed_nodes.is_empty() && input.fixed_dofs.is_empty() {
        return Err(
            "Thermo-mechanical FEM requires at least one fixed support node or fixed DOF".into(),
        );
    }

    // 1. Validate structural BCs and full 6-DOF rigid-body stability BEFORE solving
    let mut fixed_dof_set: HashSet<usize> = HashSet::new();
    for &nid in &input.fixed_nodes {
        if nid >= n_nodes {
            return Err(format!(
                "Thermo-mechanical fixed node index {nid} out of bounds (num_nodes={n_nodes})"
            ));
        }
        fixed_dof_set.insert(3 * nid);
        fixed_dof_set.insert(3 * nid + 1);
        fixed_dof_set.insert(3 * nid + 2);
    }
    for &(nid, axis) in &input.fixed_dofs {
        if nid >= n_nodes || axis >= 3 {
            return Err(format!(
                "Thermo-mechanical fixed DOF ({nid}, {axis}) out of bounds (num_nodes={n_nodes}, axis in 0..3)"
            ));
        }
        fixed_dof_set.insert(3 * nid + axis);
    }
    verify_rigid_body_constraints(&input.thermal.nodes_mm, &fixed_dof_set, &input.thermal.tets)?;

    // 2. Solve 3D steady-state temperature field
    let thermal = solve_steady_state_thermal(&input.thermal)?;
    if thermal.temperatures_c.len() != n_nodes {
        return Err("Thermal temperature vector length mismatch".into());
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
            return Err(format!(
                "Degenerate Tet4 element {:?} encountered in thermo-mechanical FEM",
                tet
            ));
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

    // Add optional external mechanical nodal loads (strict validation)
    for &(nid, force) in &input.nodal_forces_n {
        if nid >= n_nodes {
            return Err(format!(
                "Thermo-mechanical nodal force index {nid} out of bounds (num_nodes={n_nodes})"
            ));
        }
        for (axis, &fc) in force.iter().enumerate() {
            if !fc.is_finite() {
                return Err(format!(
                    "Non-finite mechanical force component on node {nid} axis {axis}"
                ));
            }
            let d = 3 * nid + axis;
            if !fixed_dof_set.contains(&d) {
                f_vec[d] += fc;
            }
        }
    }
    for &fd in &fixed_dof_set {
        k_triplets.push((fd, fd, 1.0));
        f_vec[fd] = 0.0;
    }
    if f_vec.iter().any(|v| !v.is_finite()) {
        return Err("Thermo-mechanical load vector overflowed to non-finite value".into());
    }

    let k_mat = SparseSymCsc::try_from_triplets(n_dof, &k_triplets)?;
    let (u_vec, rel_res, _nnz) = solve_sparse_ldlt_spd(&k_mat, &f_vec)?;
    if !rel_res.is_finite() || rel_res > 1e-5 {
        return Err(format!(
            "Thermo-mechanical linear solve exceeded residual tolerance (rel_res={rel_res:.3e} > 1e-5)"
        ));
    }

    let mut displacements_mm = Vec::with_capacity(n_nodes);
    let mut max_disp = 0.0_f64;
    for i in 0..n_nodes {
        let u = [u_vec[3 * i], u_vec[3 * i + 1], u_vec[3 * i + 2]];
        if u.iter().any(|v| !v.is_finite()) {
            return Err("Thermo-mechanical displacements contain non-finite values".into());
        }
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
        if !vm.is_finite() {
            return Err("Thermo-mechanical von Mises stress is non-finite".into());
        }
        max_vm = max_vm.max(vm);
        elem_stress_voigt.push(sig);
        elem_vm.push(vm);
    }

    let min_sf = if max_vm > 1e-9 {
        (input.yield_strength_mpa / max_vm).min(999.0)
    } else {
        999.0
    };
    let quality =
        compute_tet4_quality_and_zz_error(&input.thermal.nodes_mm, &input.thermal.tets, &elem_vm);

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
        quality: Some(quality),
        integrity: None,
    })
}

pub use crate::fem_nonlinear::*;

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

    #[test]
    fn concentric_cylindrical_clearance_fit_has_zero_ghost_press_fit_and_multibody_respects_g0_and_nan(
    ) {
        // Build two concentric annular rings (inner shaft r=6..10.00 mm, outer sleeve r=10.05..14 mm)
        // with staggered angular node positions AND interior radial layers (nr=2) so interior nodes
        // lie within contact_tolerance_mm = 3.0 mm of the mating surface!
        let make_annulus_tet4 =
            |r_in: f64, r_out: f64, z_len: f64, n_theta: usize, nr: usize, phase_rad: f64| {
                let nz = 2usize;
                let mut nodes = Vec::new();
                let idx = |ir: usize, it: usize, iz: usize| {
                    (ir * n_theta + (it % n_theta)) * (nz + 1) + iz
                };
                for ir in 0..=nr {
                    let r = r_in + (r_out - r_in) * (ir as f64) / (nr as f64);
                    for it in 0..n_theta {
                        let th =
                            phase_rad + 2.0 * std::f64::consts::PI * (it as f64) / (n_theta as f64);
                        for iz in 0..=nz {
                            let z = z_len * (iz as f64) / (nz as f64);
                            nodes.push([r * th.cos(), r * th.sin(), z]);
                        }
                    }
                }
                let mut tets = Vec::new();
                for ir in 0..nr {
                    for it in 0..n_theta {
                        for iz in 0..nz {
                            let n000 = idx(ir, it, iz);
                            let n100 = idx(ir + 1, it, iz);
                            let n110 = idx(ir + 1, it + 1, iz);
                            let n010 = idx(ir, it + 1, iz);
                            let n001 = idx(ir, it, iz + 1);
                            let n101 = idx(ir + 1, it, iz + 1);
                            let n111 = idx(ir + 1, it + 1, iz + 1);
                            let n011 = idx(ir, it + 1, iz + 1);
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
            };

        let (shaft_nodes, shaft_tets) = make_annulus_tet4(6.0, 10.00, 12.0, 16, 2, 0.0);
        // Staggered phase by half a facet (pi / 16) + radial clearance +0.05 mm!
        let (bore_nodes, bore_tets) =
            make_annulus_tet4(10.05, 14.0, 12.0, 16, 2, std::f64::consts::PI / 16.0);
        let fixed_bore: Vec<usize> = bore_nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[2] < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let fixed_shaft_z0: Vec<(usize, usize, usize)> = shaft_nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[2] < 1e-6)
            .flat_map(|(i, _)| {
                [
                    (1usize, i, 0usize),
                    (1usize, i, 1usize),
                    (1usize, i, 2usize),
                ]
            })
            .collect();

        let clear_res = solve_nbody_contact_fem(&NBodyContactInput {
            bodies: vec![
                ContactBodyMesh {
                    name: "OuterSleeve".into(),
                    nodes_mm: bore_nodes,
                    tets: bore_tets,
                    youngs_modulus_mpa: 210_000.0,
                    poissons_ratio: 0.3,
                    yield_strength_mpa: 650.0,
                },
                ContactBodyMesh {
                    name: "InnerShaft".into(),
                    nodes_mm: shaft_nodes,
                    tets: shaft_tets,
                    youngs_modulus_mpa: 210_000.0,
                    poissons_ratio: 0.3,
                    yield_strength_mpa: 650.0,
                },
            ],
            contact_mode: ContactMode::FrictionlessCompressionOnly,
            contact_tolerance_mm: 3.0,
            fixed_body_index: 0,
            fixed_nodes: fixed_bore,
            fixed_dofs: fixed_shaft_z0,
            loaded_body_index: 1,
            nodal_forces_n: vec![],
            bolt_pretension_n: 0.0,
        })
        .expect("concentric clearance fit solve");
        assert_eq!(
            clear_res.total_active_pairs, 0,
            "Concentric +0.05 mm clearance fit must have 0 ghost press-fit active pairs, got {}",
            clear_res.total_active_pairs
        );
        assert!(
            clear_res.total_transmitted_normal_force_n < 1e-3,
            "Ghost press-fit force must be 0, got {:.2} N",
            clear_res.total_transmitted_normal_force_n
        );

        // 2-body solve_multibody_contact_fem: reject NaN friction_mu & respect initial g0 > 0
        let (na, ta) = make_box_tet4_mesh(10.0, 10.0, 10.0, 1, 1, 1);
        let (mut nb, tb) = make_box_tet4_mesh(10.0, 10.0, 10.0, 1, 1, 1);
        for p in &mut nb {
            p[1] += 10.25; // +0.25 mm initial separation gap!
        }
        let fix_a: Vec<usize> = na
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1] < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let top_b: Vec<usize> = nb
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1] > 20.0)
            .map(|(i, _)| i)
            .collect();
        let nan_err = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: ContactBodyMesh {
                name: "A".into(),
                nodes_mm: na.clone(),
                tets: ta.clone(),
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
            body_b: ContactBodyMesh {
                name: "B".into(),
                nodes_mm: nb.clone(),
                tets: tb.clone(),
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
            contact_mode: ContactMode::FrictionalCompressionOnly {
                friction_mu: f64::NAN,
            },
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.5,
            contact_area_mm2: 100.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fix_a.clone(),
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n: vec![],
        });
        assert!(nan_err.is_err(), "NaN friction_mu must be rejected");

        // Downward force small enough that u_y < 0.25 mm gap -> stays separated (0 active pairs)!
        let rollers_b: Vec<(usize, usize)> = nb
            .iter()
            .enumerate()
            .flat_map(|(i, _)| [(i, 0usize), (i, 2usize)])
            .collect();
        let g0_res = solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: ContactBodyMesh {
                name: "A".into(),
                nodes_mm: na.clone(),
                tets: ta.clone(),
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
            body_b: ContactBodyMesh {
                name: "B".into(),
                nodes_mm: nb,
                tets: tb,
                youngs_modulus_mpa: 210_000.0,
                poissons_ratio: 0.3,
                yield_strength_mpa: 650.0,
            },
            contact_mode: ContactMode::FrictionlessCompressionOnly,
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.5,
            contact_area_mm2: 100.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fix_a.clone(),
            fixed_dofs_a: vec![],
            fixed_dofs_b: rollers_b,
            nodal_forces_b_n: top_b.iter().map(|&i| (i, [0.0, 10.0, 0.0])).collect(),
        })
        .expect("separated multibody solve");
        assert_eq!(g0_res.active_contact_pairs, 0);

        // NaN tangent_modulus_mpa in solve_elastoplastic_fem MUST be rejected!
        let ep_nan = solve_elastoplastic_fem(&ElastoplasticInput {
            nodes_mm: na,
            tets: ta,
            youngs_modulus_mpa: 210_000.0,
            poissons_ratio: 0.3,
            yield_strength_mpa: 300.0,
            tangent_modulus_mpa: f64::NAN,
            fixed_nodes: fix_a,
            fixed_dofs: vec![],
            nodal_forces_n: vec![(4, [0.0, 1000.0, 0.0])],
            num_load_steps: 2,
        });
        assert!(ep_nan.is_err(), "NaN tangent_modulus_mpa must be rejected");
    }

    #[test]
    fn fem_reliability_scale_invariant_tet_quality_thermal_bc_rigid_body_and_high_freq_modal() {
        // 1. Scale-invariant Tet4: micro 0.001 mm equilateral tet accepted; macro flat sliver rejected
        let h = 1e-4_f64;
        let micro_pts = [
            [0.0, 0.0, 0.0],
            [h, 0.0, 0.0],
            [0.5 * h, 0.8660254 * h, 0.0],
            [0.5 * h, 0.2886751 * h, 0.8164966 * h],
        ];
        assert!(
            tet4_vol_and_grads(micro_pts).is_some(),
            "Valid 0.0001 mm micro tet must NOT be dropped by an absolute 1e-12 cutoff"
        );
        let macro_sliver = [
            [0.0, 0.0, 0.0],
            [50.0, 0.0, 0.0],
            [0.0, 50.0, 0.0],
            [0.0, 0.0, 1e-11],
        ];
        assert!(
            tet4_vol_and_grads(macro_sliver).is_none(),
            "Flat 50x50x1e-11 mm macro sliver must be rejected"
        );

        // 2. All-4-vertex scaled Jacobian catches 100:1 needle tet; min dihedral catches flat cap tet
        let needle = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 100.0],
        ];
        let q = compute_tet4_quality_and_zz_error(&needle, &[[0, 1, 2, 3]], &[100.0]);
        assert!(
            q.min_scaled_jacobian < 0.01 && q.max_aspect_ratio > 99.0 && !q.warnings.is_empty(),
            "100:1 needle tet must fail quality check: {q:?}"
        );
        let flat_cap = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.3, 0.3, 0.01],
        ];
        let q_cap = compute_tet4_quality_and_zz_error(&flat_cap, &[[0, 1, 2, 3]], &[100.0]);
        assert!(
            q_cap.min_dihedral_deg < 3.0 && !q_cap.warnings.is_empty(),
            "Flat cap tet must report tiny dihedral angle: {q_cap:?}"
        );

        // 3. Thermal FEM rejects OOB node indices and conflicting Dirichlet temperatures; verifies heat balance
        let (nodes, tets) = make_box_tet4_mesh(10.0, 10.0, 10.0, 2, 2, 2);
        let bot_nodes: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let top_nodes: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[1] - 10.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let oob_th = solve_steady_state_thermal(&ThermalAnalysisInput {
            nodes_mm: nodes.clone(),
            tets: tets.clone(),
            conductivity_w_mk: 42.0,
            internal_heat_w_m3: 0.0,
            dirichlet_bcs: vec![ThermalDirichletBc {
                node_indices: vec![99999],
                temperature_c: 20.0,
            }],
            convection_bcs: vec![],
            heat_flux_bcs: vec![],
        });
        assert!(oob_th.is_err(), "OOB thermal Dirichlet node must error");

        let conflict_th = solve_steady_state_thermal(&ThermalAnalysisInput {
            nodes_mm: nodes.clone(),
            tets: tets.clone(),
            conductivity_w_mk: 42.0,
            internal_heat_w_m3: 0.0,
            dirichlet_bcs: vec![
                ThermalDirichletBc {
                    node_indices: vec![bot_nodes[0]],
                    temperature_c: 20.0,
                },
                ThermalDirichletBc {
                    node_indices: vec![bot_nodes[0]],
                    temperature_c: 100.0,
                },
            ],
            convection_bcs: vec![],
            heat_flux_bcs: vec![],
        });
        assert!(
            conflict_th.is_err(),
            "Conflicting Dirichlet temperatures on same node must error"
        );

        let good_th = solve_steady_state_thermal(&ThermalAnalysisInput {
            nodes_mm: nodes.clone(),
            tets: tets.clone(),
            conductivity_w_mk: 42.0,
            internal_heat_w_m3: 5e5,
            dirichlet_bcs: vec![
                ThermalDirichletBc {
                    node_indices: bot_nodes.clone(),
                    temperature_c: 20.0,
                },
                ThermalDirichletBc {
                    node_indices: top_nodes.clone(),
                    temperature_c: 80.0,
                },
            ],
            convection_bcs: vec![],
            heat_flux_bcs: vec![],
        })
        .expect("valid thermal solve");
        assert!(
            good_th.heat_balance_error_rel < 1e-6,
            "Global heat conservation error too large: {}",
            good_th.heat_balance_error_rel
        );
        assert_eq!(good_th.balance_status, ThermalBalanceStatus::Balanced);
        assert!(good_th.energy_balance_passed);
        assert_eq!(
            classify_thermal_balance(0.005),
            ThermalBalanceStatus::Balanced
        );
        assert_eq!(
            classify_thermal_balance(0.025),
            ThermalBalanceStatus::Warning
        );
        assert_eq!(
            classify_thermal_balance(0.06),
            ThermalBalanceStatus::Imbalanced
        );
        assert_eq!(
            classify_thermal_balance(f64::NAN),
            ThermalBalanceStatus::Imbalanced
        );
        assert_eq!(
            good_th.applied_dirichlet_nodes,
            bot_nodes.len() + top_nodes.len()
        );

        // 4. Rigid-body stability check rejects 2 collinear clamped nodes (6 fixed DOFs, free rotation!)
        // Find 2 distinct nodes along the same X line (y == 0, z == 0)
        let collinear_2: Vec<usize> = nodes
            .iter()
            .enumerate()
            .filter(|(_, p)| p[1].abs() < 1e-9 && p[2].abs() < 1e-9)
            .map(|(i, _)| i)
            .take(2)
            .collect();
        assert_eq!(collinear_2.len(), 2);
        let tm_collinear = solve_coupled_thermomechanical(&ThermoMechanicalInput {
            thermal: ThermalAnalysisInput {
                nodes_mm: nodes.clone(),
                tets: tets.clone(),
                conductivity_w_mk: 42.0,
                internal_heat_w_m3: 0.0,
                dirichlet_bcs: vec![ThermalDirichletBc {
                    node_indices: bot_nodes.clone(),
                    temperature_c: 60.0,
                }],
                convection_bcs: vec![],
                heat_flux_bcs: vec![],
            },
            ref_temp_c: 20.0,
            alpha_per_k: 11.5e-6,
            youngs_modulus_mpa: 210_000.0,
            poissons_ratio: 0.3,
            yield_strength_mpa: 650.0,
            fixed_nodes: collinear_2,
            fixed_dofs: vec![],
            nodal_forces_n: vec![],
        });
        assert!(
            tm_collinear.is_err(),
            "Collinear 6-DOF support leaves rotation unconstrained and MUST fail"
        );

        // 5. Thermomechanical rejects invalid yield_strength_mpa = 0.0 instead of reporting SF=999
        let tm_bad_yield = solve_coupled_thermomechanical(&ThermoMechanicalInput {
            thermal: ThermalAnalysisInput {
                nodes_mm: nodes.clone(),
                tets: tets.clone(),
                conductivity_w_mk: 42.0,
                internal_heat_w_m3: 0.0,
                dirichlet_bcs: vec![ThermalDirichletBc {
                    node_indices: bot_nodes.clone(),
                    temperature_c: 60.0,
                }],
                convection_bcs: vec![],
                heat_flux_bcs: vec![],
            },
            ref_temp_c: 20.0,
            alpha_per_k: 11.5e-6,
            youngs_modulus_mpa: 210_000.0,
            poissons_ratio: 0.3,
            yield_strength_mpa: 0.0,
            fixed_nodes: bot_nodes,
            fixed_dofs: vec![],
            nodal_forces_n: vec![],
        });
        assert!(tm_bad_yield.is_err(), "yield_strength_mpa=0 must error");

        // 6. High-frequency stiff system (f ~ 500 kHz, omega^4 ~ 1e26) does NOT collapse modal solver
        // k = 1e10, m = 1e-3 => omega^2 = 1e13, f = sqrt(1e13)/(2*pi) ~ 503 kHz
        let k_stiff = SparseSymCsc::try_from_triplets(2, &[(0, 0, 1.0e10), (1, 1, 4.0e10)])
            .expect("stiff matrix");
        let modes = crate::fem_direct::solve_modal_shift_invert_ldlt(&k_stiff, &[1e-3, 1e-3], 2)
            .expect("high-frequency modal solve must not underflow");
        assert_eq!(modes.len(), 2);
        let expected_f1 = (1.0e13_f64).sqrt() / (2.0 * std::f64::consts::PI);
        assert!(
            ((modes[0].0 - expected_f1) / expected_f1).abs() < 1e-4,
            "Expected f1={expected_f1:.1} Hz, got {:.1} Hz",
            modes[0].0
        );

        // 7. SparseSymCsc::try_from_triplets rejects NaN entries
        assert!(SparseSymCsc::try_from_triplets(2, &[(0, 0, f64::NAN)]).is_err());
    }
}
