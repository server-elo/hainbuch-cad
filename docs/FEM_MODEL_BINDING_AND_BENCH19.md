# FEM Model Binding (Schema v3) & Engineering Benchmark 19 Comparison

> **Branch:** `fix/v19-5-1-fem-binding-hardening` (branched from `7e0b1f6`, isolated worktree)
> **Scope:** Hardened pre-solve cryptographic FEM model binding (`FemIntegrityCertificate` Schema v3 with OCCT B-Rep solid, 3D volume-mesh, and discrete fixed-DOF/RHS load binding), coupled immutable `FemSolveSnapshot`, mandatory authoritative load-case/BC verification at BOTH attach and release, explicit three-pillar verification separation, and a **true single-pass same-mesh** apples-to-apples Benchmark 19 solver comparison (Hainbuch Tet10 vs. CalculiX `ccx_2.23` `C3D10`) with ASME V&V 20 refinement ratios `r >= 1.3`, median/p95 repeat timings, and separated process/I/O overhead.

---

## 1. Three-Pillar Verification Separation (Schema v3)

HAINBUCH CAD strictly separates three distinct levels of assurance and makes **zero** unproven industrial or laboratory accreditation claims from software solver output:

| Pillar | What It Proves | What It Does **NOT** Prove | Enforced In |
|---|---|---|---|
| **Pillar 1 — Integrity & Model Binding (Schema v3)** | Deterministic pre-solve SHA-256 binding of the actual solved OCCT `BrepSolid` (`brep_solid_sha256` via triangulation-stripped `BrepSolid::brep_ascii` + mass invariants), full floating-origin `f64` surface mesh coordinates/indices/topology (`input_geometry_sha256`), material constants (`material_sha256`), TNP registry (`tnp_registry_sha256`), resolved boundary/load configuration (`bc_provenance_sha256`), actual discretized 3D volume mesh nodes & connectivity (`volume_mesh_sha256`), actual resolved discrete `fixed_dof` mask & assembled load vector `rhs` (`discrete_bc_sha256`), and authoritative `PartDocument` revision (`model_revision_sha256`); coupled pre-solve ownership via immutable `FemSolveSnapshot`; fail-closed rejection of legacy v0/v1/v2 certificates, foreign solids/models, stale builds, missing/swapped load cases, and `NaN`/infinite/tampered fields. | Does not prove mesh convergence, physical modeling fidelity, or real-world safety. | `FemSolveSnapshot::capture()`, `FemResult::verify_integrity_detailed()`, `FemResult::verify_model_binding()`, `EngineeringEvidenceGraph::attach_fem_evidence()`, `set_expected_fem_load_case()`, `evaluate_policy_with_registries()` |
| **Pillar 2 — Internal Numerical Verification** | Linear solver convergence, 6-DOF static force & moment equilibrium (`<= 5%` gate; measured `2.0e-11`–`7.8e-8` on Bench19), non-negative Clapeyron strain energy $U = \frac{1}{2} f^T u$, and optional 3-/4-grid Richardson GCI discretization uncertainty (honestly reporting `NonAsymptoticMonotonic` when the asymptotic ratio deviates from `1.0`). | Does not prove that boundary conditions, material laws, or linear-elastic assumptions match physical reality. | `FemResult::verify_numerical_invariants()`, `compute_richardson_gci()`, `FEM_NUMERICAL_VERIFICATION_FAILED` |
| **Pillar 3 — External Physical Validation** | Calibrated physical test-rig, strain-gauge, balancing machine, or CMM measurements recorded separately with `PhysicalCalibrationCertificate` (and optional accredited laboratory HMAC verification). | Software FEM alone **always** reports `externally_physically_validated = false` and `ValidationLevel::NumericalSimulation` and is blocked by any policy requiring `PhysicallyValidated`. | `EngineeringEvidenceGraph::record_calibrated_physical_validation()`, `per_node_min_level[NODE_STRUCTURAL_FEM]` |

### Key Hardening Upgrades Over `7e0b1f6` (Schema v2 -> Schema v3)
1. **Coupled B-Rep + Volume-Mesh + Discrete-DOF/Load Binding (Gap 1):**
   - `FemModelBindingContext` fields are module-private and `Deserialize` is removed (read-only getters only; no fake hardcoded signing key / "Schein-Signatur").
   - Decoupled public `run_fem_analysis_with_tnp_and_binding` is removed and replaced by `FemSolveSnapshot` + `run_fem_analysis_on_snapshot` / `run_fem_analysis_for_document`, ensuring the solver exclusively consumes the snapshot's own verified deep-copied `BrepSolid`, `RenderMesh`, `MassProperties`, and `TnpRegistry`.
   - `compute_brep_solid_fingerprint_v3`, `verify_solid_matches_mass_props`, `compute_volume_mesh_fingerprint_v3`, and `compute_discrete_bc_fingerprint_v3` bind the true OCCT solid and exact pre-assembly volume mesh / `fixed_dof` / `rhs` vectors into Schema v3; Schema v0/v1/v2 certificates are rejected fail-closed (`FEM_LEGACY_CERT_UNSUPPORTED`).
   - Unbound exploratory solves (`run_fem_analysis`, `run_fem_analysis_with_tnp`) remain available for rapid exploration (still checking `solid` vs. `mass_props` and sealing v3 hashes with `model_revision_sha256 = None`), and are **never** attachable or release-eligible.
2. **Mandatory Authoritative Load-Case / BC Gate at Attach & Release (Gap 2):**
   - `attach_fem_evidence` and `verify_model_binding` require a mandatory non-Optional `expected_config: &FemConfig` (removing the `None` bypass).
   - `EngineeringScenario::structural_fem_load_case` and `EngineeringEvidenceGraph::set_expected_fem_load_case` store and seal `expected_fem_config` and `expected_fem_bc_sha256` directly into the graph certificate.
   - `evaluate_policy_with_registries` enforces `FEM_BC_BINDING_MISSING`, `FEM_BC_BINDING_MISMATCH`, `FEM_BREP_SOLID_BINDING_MISMATCH`, and `FEM_VOLUME_BINDING_MISSING` fail-closed at release, blocking swapped intact results under the same `model_hash` and invalidating attached FEM (`Stale`) on any post-attach BC edit.
3. **True Single-Pass Same-Mesh Benchmark 19 Comparison (Gap 3):**
   - Eliminated duplicate Gmsh execution by introducing `DiscreteTet10Problem`, `build_discrete_tet10_problem`, `solve_discrete_tet10_problem`, and `export_discrete_tet10_to_calculix_inp`.
   - Both Hainbuch Tet10 and CalculiX `ccx_2.23` `C3D10` solve the **numerically equivalent discrete problem exported from the same single-pass `DiscreteTet10Problem`** (same node topology, element connectivity, fixed-DOF mask, and consistent Tri6 load vector `rhs`; text `.inp` coordinates and nodal loads are serialized at `{:.11e}` precision to satisfy CalculiX's 20-character Fortran field width, so the `.inp` deck is numerically equivalent to ~11–12 significant digits rather than IEEE-754 bit-identical, and the commented `volume_mesh_sha256` / `discrete_bc_sha256` header lines are Hainbuch export provenance digests rather than hashes independently recomputed by CalculiX).

---

## 2. True Apples-to-Apples Same-Mesh Benchmark 19 Comparison (Same Host, `--release`)

### Problem Definition (Existing Engineering Benchmark 19)
- **Geometry:** `200 × 20 × 20 mm` solid rectangular cantilever beam (`X ∈ [0, 20]`, `Y ∈ [0, 200]`, `Z ∈ [0, 20]`)
- **Material:** `42CrMo4` (`E = 210,000 MPa`, `ν = 0.29`, `R_p0.2 = 650 MPa`)
- **Boundary Conditions:** `Y = 0` (`BottomY`) fully clamped (`u_x = u_y = u_z = 0`); `Y = 200` (`TopY`) total transverse traction `F = [1,000, 0, 0] N` (`+X`), distributed via exact consistent quadratic Tri6 surface integration
- **Element Type:** Identical single-pass conformal quadratic 10-node tetrahedra (`Tet10` / `C3D10`) generated ONCE per level via `gmsh 4.15.2-git`
- **Analytical 1D Timoshenko Reference ($\kappa = 5/6$):**
  $$\delta_{\text{Timo}} = \frac{F L^3}{3 E I} + \frac{F L}{\kappa G A} = 0.959752\text{ mm}$$
  *(Note: exact 3D linear elasticity with fully clamped root $u_x = u_y = u_z = 0$ at $Y = 0$ and $\nu = 0.29$ restrains root Poisson contraction and converges slightly stiffer around $\approx 0.9557\text{ mm}$, i.e. $\approx -0.42\%$ vs. 1D Timoshenko.)*
- **Profile & Reproducible Command (macOS arm64, `gmsh 4.15.2-git`, `ccx_2.23`, `reps = 5`):**
  ```bash
  HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-core --test fem_model_binding_lab -- --test-threads=1 --nocapture
  ```

### Table A — Exact Same-Mesh Accuracy, Energy, Reactions & GCI (`r12 = 1.5680`, `r23 = 1.4010`, Zero Duplicate Gmsh)

| Solver | Level (`clmax`) | Order | Elems / Nodes / DOFs | Exported `DiscreteTet10Problem` `mesh_sha[..12]` / `bc_sha[..12]` (Hainbuch provenance) | `max\|\|u\|\|` (mm) | `+X` Tip Mean `u_x` (mm) | `+X` Tip Max `u_x` (mm) | Clapeyron Energy $U$ (mJ) | Force Eq. Residual | Max Nodal Diff vs. CCX (mm) | Err vs. Timoshenko (`tip_ux`) |
|---|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| **Hainbuch Tet10 (PCG)** | L1 (`22.0 mm`) | Tet10 | 221 / 484 / 1,452 | `c0a792ee6c73` / `76c1f5ebf44e` | `0.950646` | `0.947959` | `0.947994` | `473.9778` | `2.04e-11` | `5.204e-7` (`+0.0000%`) | `-1.229%` |
| **CalculiX `ccx_2.23`** | L1 (`22.0 mm`) | C3D10 | 221 / 484 / 1,452 | `c0a792ee6c73` / `76c1f5ebf44e` | `0.950646` | `0.947959` | `0.947994` | `473.9778` | `1.85e-12` | *reference* | `-1.229%` |
| **Hainbuch Tet10 (PCG)** | L2 (`9.0 mm`) | Tet10 | 852 / 1,847 / 5,541 | `c933e3780b73` / `87e4d8654a8a` | `0.954580` | `0.951869` | `0.951926` | `475.9331` | `7.80e-8` | `5.165e-7` (`+0.0000%`) | `-0.821%` |
| **CalculiX `ccx_2.23`** | L2 (`9.0 mm`) | C3D10 | 852 / 1,847 / 5,541 | `c933e3780b73` / `87e4d8654a8a` | `0.954580` | `0.951869` | `0.951926` | `475.9331` | `5.91e-12` | *reference* | `-0.821%` |
| **Hainbuch Tet10 (PCG)** | L3 (`6.0 mm`) | Tet10 | 2,343 / 4,406 / 13,218 | `4dc3f8584546` / `02c5c1a2dad2` | `0.955354` | `0.952638` | `0.952699` | `476.3176` | `6.74e-8` | `5.248e-7` (`-0.0000%`) | `-0.741%` |
| **CalculiX `ccx_2.23`** | L3 (`6.0 mm`) | C3D10 | 2,343 / 4,406 / 13,218 | `4dc3f8584546` / `02c5c1a2dad2` | `0.955354` | `0.952638` | `0.952699` | `476.3176` | `3.56e-12` | *reference* | `-0.741%` |
| **SolidWorks Simulation** | L1–L3 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |
| **Siemens NX (Simcenter Nastran)** | L1–L3 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |
| **CATIA (3DEXPERIENCE / Abaqus)** | L1–L3 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |
| **PTC Creo Simulate** | L1–L3 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |

- **3-Level Richardson GCI (Identical on Both Solvers; `r12 = 1.5680 >= 1.3`, `r23 = 1.4010 >= 1.3`):**
  - **Hainbuch Tet10:** `p_disp = 3.301`, `u_extrap = 0.955733 mm`, `GCI_disp = 0.1189%`, `GCI_energy = 0.1185%`, `asymptotic_ratio = 1.711`, status = **`NonAsymptoticMonotonic`** (`asymptotic_range_verified = false`, `fourth_grid_verified = None`).
  - **CalculiX `ccx_2.23`:** `p_disp = 3.301`, `u_extrap = 0.955733 mm`, `GCI_disp = 0.1189%`, `GCI_energy = 0.1185%`, `asymptotic_ratio = 1.711`, status = **`NonAsymptoticMonotonic`** (`asymptotic_range_verified = false`, `fourth_grid_verified = None`).
  - **Honest Interpretation:** Even with `r >= 1.3`, the clamped 3D corner singularity and unstructured tetrahedral refinement yield `asymptotic_ratio ≈ 1.71 ≠ 1.0`, so GCI is **honestly** classified as `NonAsymptoticMonotonic` (conservative `Fs = 3.0`), **not** as verified asymptotic convergence or physical validation.
- **Total Support Reactions:** Both solvers recover `RF = [-1000.000, 0.000, 0.000] N` on all 3 levels (Hainbuch 6-DOF force/moment residual `<= 7.8e-8`; CalculiX `.dat` `RF` residual `<= 5.9e-12`).

### Table B — Separated Timing Breakdown (Median / p95 over `5` Repetitions, Same Host)

| Level | DOFs | Single-Pass Gmsh Mesh (ms) | Hainbuch In-Process Solve Median / p95 (ms) | CalculiX Wall Median / p95 (ms) | CalculiX Internal `Total CalculiX Time` Median (ms) | CalculiX Process Spawn + `.inp`/`.frd`/`.dat` I/O Overhead Median (ms) |
|---|---:|---:|---:|---:|---:|---:|
| **L1 (`22.0 mm`)** | 1,452 | `132.26` | `13.51` / `14.15` | `140.01` / `152.43` | `24.07` | `116.76` |
| **L2 (`9.0 mm`)** | 5,541 | `150.26` | `244.30` / `246.10` | `211.67` / `223.41` | `97.52` | `113.75` |
| **L3 (`6.0 mm`)** | 13,218 | `169.89` | `906.16` / `924.20` | `434.02` / `448.99` | `320.69` | `117.31` |

**Honest Timing Finding:**
- CalculiX incurs an almost constant `~114–117 ms` external process-spawn + file-I/O overhead per invocation, whereas Hainbuch solves in-process (`0 ms` spawn overhead).
- At `1,452 DOFs`, Hainbuch's in-process Jacobi-PCG is faster both wall-to-wall (`13.5 ms` vs. `140.0 ms`) and vs. CalculiX internal (`13.5 ms` vs. `24.1 ms`).
- At `5,541`–`13,218 DOFs`, CalculiX's direct sparse factorization (`Spooles`) scales significantly better than Hainbuch's Jacobi-preconditioned CG (`320.7 ms` internal / `434.0 ms` wall vs. `906.2 ms` for Hainbuch at `13,218 DOFs`), identifying sparse direct / algebraic-multigrid preconditioning as the clear next solver performance upgrade.

---

## 3. Historical Comparison Note: Baseline `bb95640` vs. `7e0b1f6` (*Separat generierte Netze gleicher nominaler Auflösung*)

> **Correction Notice:** In `7e0b1f6`, the historical `res = 8, 12, 16` table invoked Gmsh separately for CalculiX, producing **separat generierte Netze gleicher nominaler Auflösung** (L2: `314` vs. `309` Tet10 elements; L3: `414` vs. `401` Tet10 elements) with effective refinement ratios `r12 = 1.124`, `r23 = 1.097` (`< 1.3`). That historical run is preserved below solely to document the baseline `bb95640` boundary-slab oscillation bug fix; for true apples-to-apples solver comparison, use **Section 2 (Tables A & B)** above.

| Solver / Build (Historical `res = 8, 12, 16`) | Level | Elems / Nodes / DOFs | `max\|\|u\|\|` (mm) | Err vs. Timoshenko | GCI Status | Mesh Note |
|---|---|---:|---:|---:|---|---|
| **Baseline Hainbuch (`bb95640`)** | L1 / L2 / L3 | 221 / 314 / 414 elems | `0.950646` / `0.889479` / `0.898230` | `-0.95%` / **`-7.32%`** / **`-6.41%`** | `14.44%` (`Oscillatory`) | Flat `2%` slab clamped interior mid-nodes at `res >= 12` |
| **Candidate Hainbuch (`7e0b1f6`)** | L1 / L2 / L3 | 221 / 314 / 414 elems | `0.950646` / `0.953058` / `0.953620` | `-0.95%` / `-0.70%` / `-0.64%` | `0.095%` (`NonAsymptoticMonotonic`) | Tight boundary tolerance (`min(1e-4 * span, 0.05 mm)`); `r < 1.3` |
| **CalculiX `ccx_2.23` (`7e0b1f6` run)** | L1 / L2 / L3 | 221 / **309** / **401** elems | `0.950646` / `0.953019` / `0.953668` | `-0.95%` / `-0.70%` / `-0.63%` | *not computed* | **Separat generierte Netze gleicher nominaler Auflösung** (replaced by Section 2) |

---

## 4. Open Risks & Explicit Limitations

1. **Solver Scaling Beyond ~10k DOFs:** Hainbuch's built-in Tet10 solver uses Jacobi-preconditioned CG, which matches CalculiX `C3D10` to `<= 5.25e-7 mm` (`0.0000%`) on the same single-pass discrete problem (`{:.11e}` `.inp` export, numerically equivalent rather than IEEE-754 bit-identical; header SHA-256 comments record Hainbuch export provenance and are not independently recomputed by CalculiX), but is slower than CalculiX's sparse direct `Spooles` solver at `>= 5.5k–13.2k DOFs` (`906 ms` vs. `321 ms` internal at `13,218 DOFs`).
2. **Nodal Export Precision (`f32`):** Internal FEM assembly, PCG solve, reactions, discrete mesh/BC digests, and v3 B-Rep/geometry fingerprints run in `f64`, while `FemResult::vertex_von_mises_mpa` / `vertex_displacements` (for GPU heatmap rendering) remain `f32`.
3. **Scope of Pre-Solve Schema v3 Binding:** Schema v3 pre-solve model, B-Rep, volume-mesh, discrete-BC, and authoritative load-case binding covers linear-static 3D FEM (`run_fem_analysis_for_document` / `run_fem_analysis_on_snapshot` / `NODE_STRUCTURAL_FEM`). Thermal, elastoplastic, NLGEOM, buckling, and modal results in `fem_physics.rs` / `fem.rs` do not yet carry equivalent v3 `FemIntegrityCertificate` evidence nodes.
4. **External Physical Validation:** Software FEM integrity, exact cross-solver agreement, 6-DOF equilibrium, and GCI are **not** physical validation; safety-critical sign-off still requires calibrated test-rig / strain-gauge measurements under Pillar 3.
5. **Commercial Benchmark Rows:** SolidWorks Simulation, Siemens NX (Simcenter Nastran), CATIA (Abaqus), and PTC Creo Simulate were **not** executed on this machine and remain explicitly marked **`nicht gemessen`**.
