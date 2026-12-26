# FEM Model Binding (Schema v2) & Engineering Benchmark 19 Comparison

> **Branch:** `feat/v19-5-fem-model-binding` (branched from `bb95640`, isolated worktree)
> **Scope:** Pre-solve cryptographic model binding (`FemIntegrityCertificate` v2), fail-closed Evidence Graph attach & release gates, explicit three-pillar verification separation, and reproducible 3-level Benchmark 19 solver comparison on identical hardware.

---

## 1. Three-Pillar Verification Separation

HAINBUCH CAD strictly separates three distinct levels of assurance and makes **zero** unproven industrial or laboratory accreditation claims from software solver output:

| Pillar | What It Proves | What It Does **NOT** Prove | Enforced In |
|---|---|---|---|
| **Pillar 1 — Integrity & Model Binding (Schema v2)** | Deterministic pre-solve SHA-256 binding of full floating-origin `f64` vertex coordinates, triangle connectivity/winding, vertex-face IDs, B-Rep face/edge topology, material properties, TNP registry, resolved BCs, and `PartDocument` revision; absence of `NaN`/infinite/corrupted fields; tamper detection; fail-closed rejection of legacy v0/v1 certificates & foreign/stale results. | Does not prove mesh convergence, physical modeling fidelity, or real-world safety. | `FemResult::verify_integrity_detailed()`, `FemResult::verify_model_binding()`, `EngineeringEvidenceGraph::attach_fem_evidence()`, `evaluate_policy_with_registries()` |
| **Pillar 2 — Internal Numerical Verification** | Linear solver convergence, 6-DOF static force & moment equilibrium (`<= 5%` gate; measured `< 2.1e-11` on Bench19), non-negative Clapeyron strain energy, and optional 3-/4-grid Richardson GCI discretization uncertainty. | Does not prove that boundary conditions, material laws, or linear-elastic assumptions match physical reality. | `FemResult::verify_numerical_invariants()`, `compute_richardson_gci()`, `FEM_NUMERICAL_VERIFICATION_FAILED` |
| **Pillar 3 — External Physical Validation** | Calibrated physical test-rig, strain-gauge, balancing machine, or CMM measurements recorded separately with `PhysicalCalibrationCertificate` (and optional accredited laboratory HMAC verification). | Software FEM alone **always** reports `externally_physically_validated = false` and `ValidationLevel::NumericalSimulation` and is blocked by any policy requiring `PhysicallyValidated`. | `EngineeringEvidenceGraph::record_calibrated_physical_validation()`, `per_node_min_level[NODE_STRUCTURAL_FEM]` |

---

## 2. Reproducible Benchmark 19 Comparison (Same Machine)

### Problem Definition (Existing Engineering Benchmark 19)
- **Geometry:** `200 × 20 × 20 mm` solid rectangular cantilever beam (`X ∈ [0, 20]`, `Y ∈ [0, 200]`, `Z ∈ [0, 20]`)
- **Material:** `42CrMo4` (`E = 210,000 MPa`, `ν = 0.29`, `R_p0.2 = 650 MPa`)
- **Boundary Conditions:** `Y = 0` (`BottomY`) fully clamped (`u_x = u_y = u_z = 0`); `Y = 200` (`TopY`) total transverse traction `F = [1,000, 0, 0] N` (`+X`)
- **Element Type:** Conformal quadratic 10-node tetrahedra (`Tet10` / `C3D10`) generated via `gmsh 4.15.2-git`
- **Analytical 1D Timoshenko Reference ($\kappa = 5/6$):**
  $$\delta_{\text{Timo}} = \frac{F L^3}{3 E I} + \frac{F L}{\kappa G A} = 0.959752\text{ mm}$$
  *(Note: exact 3D linear elasticity with fully clamped root $u_x = u_y = u_z = 0$ at $Y = 0$ and $\nu = 0.29$ restrains root Poisson contraction and therefore converges slightly stiffer at $\approx 0.954\text{ mm}$, i.e. $\approx -0.64\%$ vs. 1D Timoshenko — independently confirmed below by CalculiX `ccx_2.23` `C3D10`.)*
- **Profile & Command:**
  ```bash
  HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-core --test fem_model_binding_lab -- --test-threads=1 --nocapture
  ```

### Measured 3-Level Comparison Table (Same Host, `--release`)

| Solver / Build | Level | Order | Elements | Nodes | DOFs | `max\|\|u\|\|` (mm) | `+X` Tip Mean `u_x` (mm) | Err vs. Timoshenko (`max\|\|u\|\|` / `u_x`) | Strain Energy (mJ) | 6-DOF Eq. (Force / Moment) | Richardson GCI (`u` / `U`) | Meshing (ms) | Solve (ms) | Total (ms) |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|---|---:|---:|---:|
| **Baseline Hainbuch (`bb95640`)** | L1 (`res=8`) | Tet10 | 221 | 484 | 1,452 | 0.950646 | 0.947971 | `-0.949%` / `-1.228%` | 473.9778 | `0.00%` / `0.00%` | — | *nicht getrennt* | *nicht getrennt* | 162.66 |
| **Baseline Hainbuch (`bb95640`)** | L2 (`res=12`) | Tet10 | 314 | 731 | 2,193 | **0.889479** | **0.886854** | **`-7.322%`** / **`-7.596%`** | 443.4137 | `0.00%` / `0.00%` | — | *nicht getrennt* | *nicht getrennt* | 151.50 |
| **Baseline Hainbuch (`bb95640`)** | L3 (`res=16`) | Tet10 | 414 | 953 | 2,859 | **0.898230** | **0.895597** | **`-6.410%`** / **`-6.685%`** | 447.7849 | `0.00%` / `0.00%` | `14.44%` / `14.47%` (`Oscillatory`) | *nicht getrennt* | *nicht getrennt* | 166.12 |
| **Candidate Hainbuch (`feat/v19-5-fem-model-binding`)** | L1 (`res=8`) | Tet10 | 221 | 484 | 1,452 | **0.950646** | **0.947971** | `-0.949%` / `-1.228%` | 473.9778 | `2.04e-11` / `6.20e-12` | — | 125.36 | 15.70 | 141.35 |
| **Candidate Hainbuch (`feat/v19-5-fem-model-binding`)** | L2 (`res=12`) | Tet10 | 314 | 731 | 2,193 | **0.953058** | **0.950379** | `-0.698%` / `-0.977%` | 475.1765 | `1.21e-11` / `2.36e-12` | — | 119.73 | 23.00 | 142.92 |
| **Candidate Hainbuch (`feat/v19-5-fem-model-binding`)** | L3 (`res=16`) | Tet10 | 414 | 953 | 2,859 | **0.953620** | **0.950942** | `-0.639%` / `-0.918%` | 475.4572 | `1.38e-11` / `6.36e-12` | `0.095%` / `0.096%` (`NonAsymptoticMonotonic`) | 135.47 | 31.98 | 167.76 |
| **Independent Ref: CalculiX `ccx_2.23`** | L1 (`res=8`) | C3D10 | 221 | 484 | 1,452 | **0.950646** | — | `-0.949%` (`+0.0000%` vs. Candidate) | — | *external solver* | — | 109.73 | 125.01 | 234.74 |
| **Independent Ref: CalculiX `ccx_2.23`** | L2 (`res=12`) | C3D10 | 309 | 726 | 2,178 | **0.953019** | — | `-0.702%` (`+0.0041%` vs. Candidate) | — | *external solver* | — | 110.34 | 150.93 | 261.27 |
| **Independent Ref: CalculiX `ccx_2.23`** | L3 (`res=16`) | C3D10 | 401 | 938 | 2,814 | **0.953668** | — | `-0.634%` (`-0.0051%` vs. Candidate) | — | *external solver* | — | 117.72 | 162.70 | 280.42 |
| **SolidWorks Simulation** | L1–L3 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |
| **Siemens NX (Simcenter Nastran)** | L1–L3 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |
| **CATIA (3DEXPERIENCE / Abaqus)** | L1–L3 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |
| **PTC Creo Simulate** | L1–L3 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |

### Root Cause of Baseline `bb95640` Oscillation at L2/L3 (Fixed in Candidate)
In `bb95640`, conformal Gmsh boundary selection (`BoundarySide`) used a flat `2% * span` slab (`0.02 * 200 mm = 4.0 mm`). Once `grid_resolution >= 12` reduced element size so quadratic Tet10 mid-edge nodes fell inside `Y <= 4.0 mm` and `Y >= 196.0 mm`, interior side-wall mid-nodes were inadvertently clamped and loaded, artificially shortening the effective cantilever span and producing `-7.32%` error and `Oscillatory` GCI (`14.44%`).

Candidate `select_conformal_side_nodes()` tries tight conformal boundary-plane precision (`1e-4 * span`, capped at `0.05 mm`) first and falls back to wider bands only on curved tangent extremities with `< 3` non-collinear nodes. Result: strict monotonic convergence (`0.950646 -> 0.953058 -> 0.953620 mm`, GCI `0.095%`) matching live external CalculiX `ccx_2.23` `C3D10` within `0.0000%`–`0.0051%`.

---

## 3. Open Risks & Explicit Limitations

1. **Refinement Ratios on `res = 8, 12, 16`:** Effective mesh refinement ratios are `r12 = 1.124`, `r23 = 1.097` (below ASME V&V 20's recommended `r >= 1.3`), so Richardson GCI honestly classifies the result as `NonAsymptoticMonotonic` (conservative `Fs = 3.0`, `asymptotic_range_verified = false`) rather than claiming verified asymptotic convergence.
2. **Nodal Export Precision (`f32`):** Internal FEM assembly, PCG solve, reactions, and v2 geometry fingerprints run in `f64`, while `FemResult::vertex_von_mises_mpa` / `vertex_displacements` (for GPU heatmap rendering) remain `f32`.
3. **Scope of Pre-Solve Model Binding:** Schema v2 pre-solve model binding covers linear-static 3D FEM (`run_fem_analysis_for_document` / `run_fem_analysis_with_tnp_and_binding` / `NODE_STRUCTURAL_FEM`). Thermal, elastoplastic, NLGEOM, buckling, and modal results in `fem_physics.rs` / `fem.rs` do not yet carry equivalent v2 `FemIntegrityCertificate` evidence nodes.
4. **External Physical Validation:** Software FEM integrity and 6-DOF equilibrium are **not** physical validation; safety-critical sign-off still requires calibrated test-rig / strain-gauge measurements under Pillar 3.
5. **Commercial Benchmark Rows:** SolidWorks, Siemens NX, CATIA, and Creo Simulate were **not** executed on this machine and are explicitly marked `nicht gemessen`.
