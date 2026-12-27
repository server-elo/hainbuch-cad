# FEM Model Binding (Schema v3), Cycle 1 & Cycle 2B Physics/Provenance Gates & Benchmark 19 Comparison

> **Branch:** `fix/v19-10-fem-solver-prov-web-ci` (base `f4c6f4f`, isolated worktree)
> **Scope:** Hardened pre-solve cryptographic FEM model binding (`FemIntegrityCertificate` Schema v3 with OCCT B-Rep solid, 3D volume-mesh, and discrete fixed-DOF/RHS load binding), coupled immutable `FemSolveSnapshot`, mandatory authoritative load-case/BC verification at BOTH attach and release, Cycle 1 physics & safety-gate hardening, Cycle 2B unforgeable authoritative tessellation provenance (`TessellationProvenance`) + 100% exhaustive zero-cap/zero-skip B-Rep-to-mesh verification + explicit separation of Statistical GUM-RSS vs. Deterministic Simultaneous Worst-Case clamping gates, **v19.10 FEM Numerical Scaling > 3,600 DOFs (Supervariable-AMD Ordered Supernodal Left-Looking Sparse Cholesky `LL^T` + 106-bit Compensated Iterative Refinement + Budget-Capped `FlatCSR-IC(0)/SSOR-PCG` Fallback + Zero-HashMap Direct CSC Tet10 Assembly + Fail-Closed `HAINBUCH_REQUIRE_CCX=1` Gate)**, explicit three-pillar verification separation, and true single-pass same-mesh apples-to-apples solver comparisons (Hainbuch Tet10 vs. live CalculiX `ccx_2.23` `C3D10`) across Bench19 L1–L3 (`1.45k`–`13.2k DOFs`) and realistic `Hainbuch_Spannflansch_DN110` (`24,021 DOFs`).

---

## 1. Three-Pillar Verification Separation (Schema v3)

HAINBUCH CAD strictly separates three distinct levels of assurance and makes **zero** unproven industrial or laboratory accreditation claims from software solver output:

| Pillar | What It Proves | What It Does **NOT** Prove | Enforced In |
|---|---|---|---|
| **Pillar 1 — Integrity & Model Binding (Schema v3)** | Deterministic pre-solve SHA-256 binding of the actual solved OCCT `BrepSolid` (`brep_solid_sha256` via triangulation-stripped `BrepSolid::brep_ascii` + mass invariants), full floating-origin `f64` surface mesh coordinates/indices/topology (`input_geometry_sha256`), material constants (`material_sha256`), TNP registry (`tnp_registry_sha256`), resolved boundary/load configuration (`bc_provenance_sha256`), actual discretized 3D volume mesh nodes & connectivity (`volume_mesh_sha256`), actual resolved discrete `fixed_dof` mask & assembled load vector `rhs` (`discrete_bc_sha256`), and authoritative `PartDocument` revision (`model_revision_sha256`); coupled pre-solve ownership via immutable `FemSolveSnapshot`; fail-closed rejection of legacy v0/v1/v2 certificates, foreign solids/models, stale builds, missing/swapped load cases, and `NaN`/infinite/tampered fields. | Does not prove mesh convergence, physical modeling fidelity, or real-world safety. | `FemSolveSnapshot::capture()`, `FemResult::verify_integrity_detailed()`, `FemResult::verify_model_binding()`, `EngineeringEvidenceGraph::attach_fem_evidence()`, `set_expected_fem_load_case()`, `evaluate_policy_with_registries()` |
| **Pillar 2 — Internal Numerical Verification** | Linear solver convergence, 6-DOF static force & moment equilibrium (`<= 5%` gate; measured `2.04e-11`–`3.76e-7` on Bench19), strictly positive signed Clapeyron strain energy $U = \frac{1}{2} f^T u > 0$, and optional 3-/4-grid Richardson GCI discretization uncertainty with conservative order clamping `p_eff = min(p_obs, formal_p)` (honestly reporting `NonAsymptoticMonotonic` when the asymptotic ratio deviates from `1.0`). | Does not prove that boundary conditions, material laws, or linear-elastic assumptions match physical reality. | `FemResult::verify_numerical_invariants()`, `compute_richardson_gci()`, `FEM_NUMERICAL_VERIFICATION_FAILED` |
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
- **Profile & Reproducible Command (macOS arm64, 10-core Apple Silicon / 64 GiB RAM, `gmsh 4.15.2-git`, `ccx_2.23`, `OMP_NUM_THREADS=1`, `CCX_NPROC_EQUATION_SOLVER=1`, Hainbuch `threads = 1`, Bench19 `reps = 5`, Flange `reps = 3`):**
  ```bash
  HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release -p hainbuch-core --test fem_model_binding_lab -- --test-threads=1 --nocapture
  ```
  *(Setting `HAINBUCH_REQUIRE_CCX=1` enforces a fail-closed gate: if `ccx` is absent, live-CCX tests panic with `HAINBUCH_REQUIRE_CCX=1 set, but CalculiX (ccx) binary not found!` instead of reporting a skipped comparison as passed. When unset and `ccx` is absent, tests emit an explicit `[SKIPPED_OPTIONAL_CCX]` notice.)*

### Table A — Exact Same-Mesh Accuracy, Energy, Reactions & GCI (`r12 = 1.5680`, `r23 = 1.4010`, Zero Duplicate Gmsh)

> **Linear Solver Architecture (`v19.10`):** `solve_sparse_spd_csc_with_telemetry` (`fem.rs`) & `fem_direct.rs` dispatch all SPD systems up to `60,000 DOFs` and symbolic factor memory `<= min(256 MiB, ctx.memory_budget_bytes / 2)` (checked **before** allocating numerical `L`) to **Supervariable-AMD Ordered, Etree Post-Ordered Supernodal Left-Looking Sparse Cholesky (`LL^T`)** with pure-Rust register-blocked `8×4` FMA panel updates, contiguous direct-panel fast-path, relaxed supernode amalgamation (`relax_max_zeros = 64`, `max_snode_width = 128`), and 1–2 steps of **106-bit compensated (`TwoProd`/`TwoSum`) iterative refinement** (`rel_res <= 1e-10`). Systems exceeding the direct memory/DOF budget seamlessly fall back to **Contiguous `FlatSymCsr` + Zero-Fill `IC(0)`-PCG** (adaptive Manteuffel diagonal shift + guaranteed-SPD SSOR fallback + 106-bit compensated true-residual convergence check). `DiscreteTet10Problem` additionally uses zero-`HashMap` direct nodal-pattern upper-triangular CSC assembly.

| Solver (Nachher `v19.10`, `threads = 1`) | Level (`clmax`) | Order | Elems / Nodes / DOFs | Exported `DiscreteTet10Problem` `mesh_sha[..12]` / `bc_sha[..12]` (Hainbuch provenance) | `max\|\|u\|\|` (mm) | `+X` Tip Mean `u_x` (mm) | Clapeyron Energy $U$ (mJ) | Linear Residual `\|\|Ku-f\|\|/\|\|f\|\|` | ForceEq / MomentEq | Max Nodal Diff vs. CCX (mm & %) | Err vs. Timoshenko (`tip_ux`) |
|---|---|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| **Hainbuch Tet10 (Supernodal `LL^T` AMD)** | L1 (`22.0 mm`) | Tet10 | 221 / 484 / **1,452** | `c0a792ee6c73` / `76c1f5ebf44e` | `0.950646` | `0.947959` | `473.9778` | **`7.56e-12`** | **`2.56e-12` / `6.68e-13`** | `5.204e-7` (`0.00005%`) | `-1.229%` |
| **CalculiX `ccx_2.23` (Spooles)** | L1 (`22.0 mm`) | C3D10 | 221 / 484 / **1,452** | `c0a792ee6c73` / `76c1f5ebf44e` | `0.950646` | `0.947959` | `473.9778` | *(internal direct)* | `1.85e-12` / — | *reference* | `-1.229%` |
| **Hainbuch Tet10 (Supernodal `LL^T` AMD)** | L2 (`9.0 mm`) | Tet10 | 852 / 1,847 / **5,541** | `c933e3780b73` / `83d839f0a1da` | `0.954580` | `0.951869` | `475.9331` | **`2.04e-11`** | **`7.10e-12` / `2.47e-12`** | `5.164e-7` (`0.00005%`) | `-0.821%` |
| **CalculiX `ccx_2.23` (Spooles)** | L2 (`9.0 mm`) | C3D10 | 852 / 1,847 / **5,541** | `c933e3780b73` / `83d839f0a1da` | `0.954580` | `0.951869` | `475.9331` | *(internal direct)* | `5.91e-12` / — | *reference* | `-0.821%` |
| **Hainbuch Tet10 (Supernodal `LL^T` AMD)** | L3 (`6.0 mm`) | Tet10 | 2,343 / 4,406 / **13,218** | `4dc3f8584546` / `2014277ab1f6` | `0.955354` | `0.952638` | `476.3176` | **`3.04e-11`** | **`1.26e-11` / `2.84e-12`** | `5.248e-7` (`0.00005%`) | `-0.741%` |
| **CalculiX `ccx_2.23` (Spooles)** | L3 (`6.0 mm`) | C3D10 | 2,343 / 4,406 / **13,218** | `4dc3f8584546` / `2014277ab1f6` | `0.955354` | `0.952638` | `476.3176` | *(internal direct)* | `3.56e-12` / — | *reference* | `-0.741%` |
| **Hainbuch Tet10 (Supernodal `LL^T` AMD)** | **`Spannflansch_DN110`** (`12.0 mm`) | Tet10 | 4,286 / 8,007 / **24,021** | `a673d51030d0` / `e9cafec4a74a` | `0.002842` | *(3D hub)* | `6.009995` | **`1.02e-14`** | **`1.54e-15` / `6.00e-16`** | `6.881e-9` (`0.00024%`) | *(no 1D formula)* |
| **Hainbuch Tet10 (Budget-Cap `FlatCSR-IC0-PCG`)** | **`Spannflansch_DN110`** (`12.0 mm`) | Tet10 | 4,286 / 8,007 / **24,021** | `a673d51030d0` / `e9cafec4a74a` | `0.002842` | *(3D hub)* | `6.009995` | **`9.63e-11`** | *matches Direct to `5.23e-14 mm`* | `6.881e-9` (`0.00024%`) | *(no 1D formula)* |
| **CalculiX `ccx_2.23` (Spooles)** | **`Spannflansch_DN110`** (`12.0 mm`) | C3D10 | 4,286 / 8,007 / **24,021** | `a673d51030d0` / `e9cafec4a74a` | `0.002842` | *(3D hub)* | `6.009995` | *(internal direct)* | `0.00e0` / — | *reference* | *(no 1D formula)* |
| **SolidWorks Simulation** | L1–L3 / DN110 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |
| **Siemens NX (Simcenter Nastran)** | L1–L3 / DN110 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |
| **CATIA (3DEXPERIENCE / Abaqus)** | L1–L3 / DN110 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |
| **PTC Creo Simulate** | L1–L3 / DN110 | — | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |

*(Realistic part definition: `Hainbuch_Spannflansch_DN110` from `PartDocument::sample_hainbuch_flange()` with cosmetic R1.0 mm all-edge fillet suppressed via standard FEA defeaturing — preserving the full stepped Ø110/Ø64 clamping flange, asymmetric keyway slot, Ø34 through-bore, and 6× M10 bolt circle — `BottomY` fully clamped, `TopY` combined load `F = [+4,000, -6,000, +2,000] N`, `42CrMo4`, `clmax = 12.0 mm`, `24,021 DOFs`, single-pass Gmsh `291.03 ms`. Note: `bc_sha` varies slightly between runs because Gmsh's surface mesh ordering perturbs `1e-16` floating-point load-weight sums, while `mesh_sha` is byte-identical (`a673d51030d0`) and BOTH Hainbuch and CalculiX always solve the exact same exported `DiscreteTet10Problem`.)*

- **3-Level Bench19 Richardson GCI (Identical on Both Solvers; `r12 = 1.5680 >= 1.3`, `r23 = 1.4010 >= 1.3`; clamped `p_eff = min(p_obs, formal_p = 2.0)`):**
  - **Hainbuch Tet10:** `p_obs_disp = 3.301` (`p_eff = 2.0` in GCI denominator), `u_extrap = 0.955733 mm`, `GCI_disp = 0.2523%`, `GCI_energy = 0.2515%`, `asymptotic_ratio = 1.711`, status = **`NonAsymptoticMonotonic`** (`asymptotic_range_verified = false`, `fourth_grid_verified = None`).
  - **CalculiX `ccx_2.23`:** `p_obs_disp = 3.301` (`p_eff = 2.0` in GCI denominator), `u_extrap = 0.955733 mm`, `GCI_disp = 0.2524%`, `GCI_energy = 0.2515%`, `asymptotic_ratio = 1.711`, status = **`NonAsymptoticMonotonic`** (`asymptotic_range_verified = false`, `fourth_grid_verified = None`).
  - **Honest Interpretation:** Even with `r >= 1.3`, the clamped 3D corner singularity and unstructured tetrahedral refinement yield `asymptotic_ratio ≈ 1.71 ≠ 1.0`, so GCI is **honestly** classified as `NonAsymptoticMonotonic` (conservative `Fs = 3.0`, clamped `p_eff = 2.0` rather than optimistic unclamped `p_obs = 3.301`), **not** as verified asymptotic convergence or physical validation.
- **Total Support Reactions:**
  - Bench19 L1–L3: Both solvers recover `RF = [-1000.000, 0.000, 0.000] N` (`Hainbuch ForceEq = 2.56e-12`–`1.26e-11`, `MomentEq = 6.68e-13`–`2.84e-12`; CalculiX `ForceEq = 1.85e-12`–`5.91e-12`).
  - `Hainbuch_Spannflansch_DN110` (`24,021 DOFs`): Both solvers recover `RF = [-4000.000, +6000.000, -2000.000] N` (`Hainbuch ForceEq = 1.54e-15`, `MomentEq = 6.00e-16`; CalculiX `ForceEq = 0.00e0`; `d_u = -0.00008%`, `d_U = +0.00000%`).

### Table B — Vorher (`f4c6f4f`) vs. Nachher (`v19.10`) Timing, Memory & Accuracy Comparison (Same Host, `threads = 1`, `--release`)

| Benchmark (`clmax`) | Elems / Nodes / DOFs | Vorher (`f4c6f4f`) Solver & Solve Med / p95 (ms) | **Nachher (`v19.10`) Solver & Solve Med / p95 (ms)** | **Nachher Breakdown (`asm / lin / post` ms)** | **Speedup vs. Vorher** | CalculiX `ccx_2.23` Internal / Wall Med (ms) | **Speedup vs. CCX Int / Wall** | Vorher `RSS_delta` / Nachher `fac_mem` & `RSS_delta` | Vorher `ForceEq` -> **Nachher `ForceEq` / `lin_res`** |
|---|---:|---|---|---|---:|---:|---:|---|---|
| **Bench19 L1 (`22.0 mm`)** | 221 / 484 / **1,452** | RCM $LDL^T$ (`1` it): `15.15 / 15.62` | **AMD Supernodal `LL^T`** (`1` it): **`5.53 / 5.66`** | `1.60 / 3.78 / 0.15` | **`2.74×`** | `25.12` / `147.45` *(p95 `154.86`)* | **`4.54×` / `26.7×`** | `+2.25 MiB` / **`0.9 MiB`** fac, `+0.61 MiB` RSS | `2.04e-11` -> **`2.56e-12` / `7.56e-12`** |
| **Bench19 L2 (`9.0 mm`)** | 852 / 1,847 / **5,541** | Jacobi-PCG (`899` it, `1e-6`): `253.69 / 260.80` | **AMD Supernodal `LL^T`** (`1` it): **`27.31 / 28.45`** | `5.98 / 20.76 / 0.55` | **`9.29×`** | `98.63` / `207.27` *(p95 `209.70`)* | **`3.61×` / `7.59×`** | `+15.27 MiB` / **`5.9 MiB`** fac, `+19.34 MiB` RSS | `4.08e-8` -> **`7.10e-12` / `2.04e-11`** |
| **Bench19 L3 (`6.0 mm`)** | 2,343 / 4,406 / **13,218** | Jacobi-PCG (`1,210` it, `1e-6`): `916.24 / 953.11` | **AMD Supernodal `LL^T`** (`1` it): **`102.77 / 106.42`** | `16.41 / 84.49 / 1.47` | **`8.92×`** | `323.26` / `450.28` *(p95 `453.89`)* | **`3.15×` / `4.38×`** | `+37.45 MiB` / **`21.1 MiB`** fac, `+63.89 MiB` RSS | `1.73e-7` -> **`1.26e-11` / `3.04e-11`** |
| **`Spannflansch_DN110` (`12.0 mm`)** | 4,286 / 8,007 / **24,021** | Jacobi-PCG (`321` it, `1e-6`): `482.81 / 483.14` | **AMD Supernodal `LL^T`** (`1` it): **`213.55 / 214.99`** | `33.18 / 177.32 / 4.44` | **`2.26×`** | `550.21` / `664.64` *(p95 `667.48`)* | **`2.58×` / `3.11×`** | `+95.80 MiB` / **`37.9 MiB`** fac, `+118.41 MiB` RSS | `1.85e-7` -> **`1.54e-15` / `1.02e-14`** |
| **`Spannflansch_DN110` (`8 MiB` Budget Cap)** | 4,286 / 8,007 / **24,021** | *(no preconditioned PCG fallback)* | **`FlatCSR-IC0-PCG`** (`121` it, `1e-10`): **`472.95`** | `32.5 / 436.1 / 4.3` | **`1.02×`** *(at `10,000×` tighter tol!)* | `550.21` / `664.64` | **`1.16×` / `1.41×`** | **`32.4 MiB`** CSR+IC(0) | -> **`9.63e-11`**, `max\|du\|=5.23e-14 mm` vs Direct |

### Table C — Head-to-Head Candidate Linear Solver Architecture Measurements (`rel_tol = 1e-10`, `threads = 1`, `--release`, Linear Solve Only)

All 5 candidate architectures were measured on identical assembled discrete Tet10 stiffness matrices (`bench_candidate_solver_architectures_gt_3600_dofs`):

| Mesh (`clmax`) | DOFs | RCM `nnz(L)` / Flops | **AMD `nnz(L)` / Flops** | **AMD Supernodal `LL^T`+IR (`relax=64`)** | `FlatCSR-IC(0)-PCG` | `FlatCSR-Block3×3-PCG` | `FlatCSR-SSOR-PCG` | `FlatCSR-Jacobi-PCG` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **Bench19 L1 (`22 mm`)** | 1,452 | 107.5k / `9.0M` | **88.3k / `6.4M`** | **`3.68 ms`** (`0.9 MiB`, `7.56e-12`) | `29.20 ms` (203 it) | `46.00 ms` (727 it) | `52.79 ms` (357 it) | `50.24 ms` (806 it) |
| **Bench19 L2 (`9 mm`)** | 5,541 | 836.9k / `149.6M` | **602.0k / `92.2M`** | **`20.38 ms`** (`5.9 MiB`, `2.09e-11`) | `150.44 ms` (278 it) | `246.57 ms` (1,009 it) | `242.88 ms` (424 it) | `261.31 ms` (1,086 it) |
| **Bench19 L3 (`6 mm`)** | 13,218 | 3.12M / `807.7M` | **2.31M / `631.5M`** | **`87.55 ms`** (`21.1 MiB`, `3.31e-11`) | `557.89 ms` (394 it) | `925.71 ms` (1,369 it) | `927.34 ms` (586 it) | `988.18 ms` (1,478 it) |
| **`Spannflansch_DN110` (`16 mm`)** | 17,391 | 8.90M / `6,649.4M` | **2.63M / `781.4M`** (*8.5× less!*) | **`97.58 ms`** (`23.7 MiB`, `8.90e-15`) | `228.17 ms` (110 it) | `264.67 ms` (372 it) | `281.71 ms` (169 it) | `292.53 ms` (419 it) |
| **`Spannflansch_DN110` (`12 mm`)** | 24,021 | 15.17M / `13,851.0M` | **4.25M / `1,513.6M`** (*9.1× less!*) | **`172.01 ms`** (`37.9 MiB`, `9.19e-15`) | `365.83 ms` (121 it) | `406.06 ms` (408 it) | `413.21 ms` (174 it) | `456.85 ms` (465 it) |

**Measured Engineering Conclusions:**
- **Supervariable-AMD Ordering** collapses 3-DOF FEM nodes automatically and cuts 3D bulky-part fill-in by **`3.5×–3.6×`** and factorization flops by **`8.5×–9.1×`** vs. RCM on `Hainbuch_Spannflansch_DN110` (`17.4k`–`24.0k DOFs`).
- **AMD Supernodal `LL^T` + 106-bit Compensated Iterative Refinement** is the fastest AND most accurate solver across **all 5 measured meshes** (`1.45k`–`24.0k DOFs`), achieving **`8.9×–9.3×` speedup** over Baseline `f4c6f4f` on Bench19 L2/L3, **`2.26×` speedup** on `24,021`-DOF `Hainbuch_Spannflansch_DN110`, and **`2.58×–4.54×` faster single-threaded solve** than live CalculiX `ccx_2.23` Spooles internal time (`3.11×–26.7×` faster wall-clock), while improving `ForceEq`/`MomentEq` from `~1e-7` to **`1e-11`–`1e-16`** and maintaining `<= 5.25e-7 mm` (`0.00005%` on Bench19) / `6.88e-9 mm` (`0.00024%` on DN110) nodal agreement with live CalculiX.
- **`FlatCSR-IC(0)-PCG`** (with adaptive Manteuffel shift, guaranteed-SPD SSOR fallback, and 106-bit compensated residual verification) is the fastest iterative solver across **all 5 measured meshes** (`1.77×` faster than Jacobi-PCG on Bench19-L3 at `1e-10` tol, `1.25×` faster on 24k DN110), providing a clean, low-memory fallback whenever symbolic fill exceeds the direct budget cap (`256 MiB` default or `ctx.memory_budget_bytes / 2`).
- **Trade-off Transparency:** Direct supernodal factorization uses slightly higher transient RSS than Jacobi-PCG on `13k`–`24k` DOFs (`+63.9 MiB` vs. `+37.5 MiB` at L3; `+118.4 MiB` vs. `+95.8 MiB` at 24k DN110; exact Cholesky factor is `21.1 MiB` / `37.9 MiB`), which is why symbolic pre-allocation budget gating (`BudgetExceeded` -> `FlatCSR-IC0-PCG`) is strictly enforced before allocating `L`.

---

## 3. Cycle 1 Hardening Gates (`fix/v19-7-fem-uncertainty-contact-clamping-gates`)

All Cycle 1 physics, uncertainty, and concurrency safety gates were verified end-to-end in `--release` (`fem_model_binding_lab`, `independent_validation_lab`, `engineering_benchmarks`, and crate unit suites) with measured results only:

1. **Honest FEM Stress Uncertainty & Guard-Banded Safety Factor (`evidence/compute.rs`):**
   - Replaced the legacy `2%` equilibrium-residual-only stress uncertainty floor with `assess_fem_stress_uncertainty_and_verdict`, combining Zienkiewicz-Zhu nodal stress recovery error, element-formulation & GCI status floor (`ConformalTet10` / `ConformalTet4` / `VoxelHex8`), `N^(-1/3)` coarse-mesh penalty, `min_scaled_jacobian` / `degenerate_elements` penalties, and `k = 2` 6-DOF force/moment equilibrium residuals.
   - Measured relative model stress uncertainty on `200 × 20 × 20 mm` `42CrMo4` beam (`grid_resolution = 6`): **`44.94%`** (`VoxelHex8`), **`45.48%`** (`ConformalTet4Gmsh`), and **`25.28%`** (`ConformalTet10Gmsh`, with genuine Tet10 ZZ error **`4.50%`**).
   - Guard-banded safety factor (`sigma_upper = max_von_mises_mpa + u_sigma`, `guard_banded_sf = min(min_safety_factor, Sy / sigma_upper)`) fails `NODE_STRUCTURAL_FEM` closed (`EvidenceStatus::Failed`, `release_allowed = false`) whenever `sigma + u_sigma > Sy` even if nominal `sigma < Sy` and nominal `SF > 1.0` (verified at `F_y = 200 kN` on `42CrMo4`, `Sy = 650 MPa`). Inverted elements (`inverted_elements > 0`), negative/non-finite Jacobian, `num_elements == 0`, and failed Pillar 2 invariants fail closed.
2. **Unified `NODE_STRUCTURAL_FEM` Release Enforcement & Fail-Closed Document Hashing (`evidence/mod.rs`, `evidence/policy.rs`):**
   - `NODE_STRUCTURAL_FEM` is evaluated inside the unified `analysis_ids` loop of `evaluate_policy_with_registries`, enforcing `min_validation_level`, `per_node_min_level`, `max_model_uncertainty`, `require_calibrated_physical_certificates`, `require_lab_signed_certificates`, and `physical_validation_history` (hash-chain integrity `PHYSICAL_HISTORY_TAMPERED` and FAIL-then-PASS `PHYSICAL_TEST_CONFLICT`).
   - Added `forbid_voxel_fem_fallback: true` to all 5 release-grade policy presets (`industrial_release`, `safety_critical_production`, `accredited_production_release`, `accredited_lab_signed_release`, `digital_twin_release`), emitting `FEM_VOXEL_FALLBACK_DISALLOWED` on `VoxelHex8` solves; `accredited_lab_signed_release()` requires conformal Tet10 + DAkkS lab-signed physical FEM validation (`val28` & `fem_model_binding_lab`).
   - Removed silent `.unwrap_or_default()` empty-hash fallbacks via `try_compute_document_model_hash_from_parts`, failing closed to `EvidenceStatus::SolverError` (`SOLVER_ERROR_PRESERVED`) on fingerprint error.
3. **Same-`MassProperties` Solid-vs-Mesh Snapshot Verification (`fem.rs`):**
   - `verify_solid_matches_mesh_and_mass_props` checks face count/IDs/area, floating-origin `f64` bbox, exact OCCT planar/cylindrical face frames, and batched `solid.project_points_to_faces` projection.
   - Rejects foreign `mesh_Z` and spoofed `mesh.faces` headers paired with `solid_X` despite identical `MassProperties` (`20 × 20 × 20 mm` cube with centered Ø8 hole along X vs. Z) at both `0 m` and `250 m` before solve (`FemSolveSnapshot::capture_from_parts`), at attach, and at release (`FEM_BREP_SOLID_BINDING_MISMATCH` + `FEM_GEOMETRY_BINDING_MISMATCH`).
4. **Adaptive Mesh Convergence with B-Rep Face BCs, Exact 3D Volume Probes & Genuine Tet10 ZZ Error (`fem.rs`, `fem_direct.rs`):**
   - Removed `eval_mesh` probe mutation/truncation (eliminating `InvalidNoFixedNodes` on B-Rep face BCs) and implemented exact `f64` 3D interior volume interpolation for `VoxelHex8`, `Tet4`, and quadratic `Tet10` (returning `None` outside the volume).
   - Measured on `60 × 15 × 15 mm` `42CrMo4` tension bar (`F_x = 1,000 N`, analytical `4.444 MPa` / `0.001270 mm`) at **both `0 m` and `250 m`**: `VoxelHex8` `4.444 MPa` (`0.001261 mm`), `Tet4` `4.448–4.449 MPa` (`0.001255–0.001257 mm`), `Tet10` `4.444 MPa` (`0.001261 mm`), and `None` on exterior out-of-volume probes.
   - Added genuine 4-point Gauss Tet10 ZZ stress recovery error (`compute_tet10_quality_and_zz_error`, measuring `4.50%` on coarse Bench19 bending instead of dummy `0.00%`), removed `.abs()` masking negative strain energy, clamped `p_eff = min(p_obs, formal_p)` in GCI, enforced bounded GCI checks in `verification_pillars()`, added `ln(r)` corner-singularity detection, and removed unsupported `"nach FKM"` wording from Nachweis reports.
5. **Stationary 0-RPM Clamping Crush Gate & 3-Interface Friction Uncertainty (`clamping.rs`):**
   - Removed high-RPM centrifugal-unloading rescue: stationary 0-RPM crush failure forces `ClampingVerdict::Fail`, `has_valid_window = false`, and `min_safe_rpm = max_safe_envelope_rpm = None`. Measured on thin-wall Al6061 tube (`OD 40 / ID 37.6 mm`, `F_ax = 16 kN`): `F_r0 = 42,662 N` (`F_r0_upper = 44,507 N`), `static_crush_sf = 0.310 < 1.0`, `op_crush_sf = 3.686` at `6,500 RPM` -> **`ClampingVerdict::Fail`**.
   - Propagated `friction_uncertainty_pct` across `mu_wp`, `mu_cone`, and `mu_guide` via 3-interface GUM RSS and low-friction upper-force envelope (`20%` friction uncertainty raised `F_r0` from `56,996 N` to `61,808 N` (`+8.4%`) and lowered `conservative_grip_safety_factor` from `2.497` to `1.965`, strictly below workpiece-only `1.998`), gating both `max_allowable_radial_crush_n` and `max_clamping_force_n`.
6. **Nonlinear Contact Bulk Pretension, Strict Gap Tolerance, 3D Vector Shear & Inverted-Tet Rejection (`fem_nonlinear.rs`, `fem.rs`):**
   - Area-lumped outer-bearing-face bolt pretension (`20 × 20 × 20 mm` steel flanges, `A = 400 mm^2`, `F_bolt = 10,000 N`) produces genuine bulk axial compression: measured `Fn = 10,000.0 N`, `p = 25.00 MPa`, bulk `VM = 25.50 MPa` (2-body) / `25.66 MPa` (N-body) vs. analytical `25.00 MPa`. Added selective N-body pretension binding (`InterfaceBoltPretension` / `solve_nbody_contact_fem_with_pretensions`).
   - Removed silent contact-tolerance inflation (`1e-3` floor and `0.75 * clmax` / `0.85 * clmax` inflation) and upgraded to exact exterior NTS barycentric projection: `2.0 mm` air gaps at `contact_tolerance_mm = 0.25 mm` fail closed (`Err`) with zero bonded pairs across 2-body, N-body, and B-Rep/Gmsh contact pipelines.
   - Replaced scalar tangential magnitude sums with true 3D vector resultants (pure axial compression `Ft = 0.000 N`; `1,500 N` stick shear `Ft = 1,500.0 N`), explicitly rejected inverted/degenerate Tet4 elements (`tet4_vol_and_grads_strict`), and enforced strict Armijo descent + `NaN` `geometric_stiffening_ratio` on NLGEOM non-convergence.
7. **Worker OCCT Cancellation, Classic Locale B-Rep Export & Cache Drop Outside Mutex (`worker.rs`, `preview_worker.rs`, `occt_bridge.cpp`, `cache.rs`):**
   - Unified all 11 `BackgroundWorker` submission paths through `spawn_job` entering `WorkerThreadGuard` before spawn, binding `ScopedOcctCancelGuard` at thread entry, bounding cancelled handles (`MAX_IN_FLIGHT_CANCELLED_HANDLES = 4`), and joining all worker threads cleanly on `Drop` (including `AsyncPreviewWorker::drop`).
   - Added `std::locale::classic()` before `BRepTools::Write` in `export_brep_ascii` and cancellable `OcctScopedLock` + `occt_is_cancelled()` checks in `project_hlr_view` and `classify_points_in_solid`.
   - Refactored `ContentCacheInner` so evicted, replaced, and rejected `ShapeHandle`s are returned and dropped strictly after releasing the global cache mutex.

---

## 4. Cycle 2B Hardening Gates (`fix/v19-8-1-fem-provenance-clamping-worstcase`, Base `974ddeb`)

All Cycle 2B provenance and clamping gates were verified end-to-end in `--release` (`fem_model_binding_lab`, `engineering_benchmarks`, `independent_validation_lab`, and workspace unit suites; zero unmeasured competitor claims):

### 4.1 Unforgeable Authoritative FEM Provenance & Zero-Cap/Zero-Skip Exhaustive B-Rep-to-Mesh Verification
- **Primary path (`TessellationProvenance` / `AuthoritativeTessellation`):** Minted strictly inside `BrepSolid::tessellate*` (`hainbuch-kernel`), binding cached `BrepSolid::canonical_brep_sha256()` to `RenderMesh::complete_geometry_sha256()` (every vertex in `f64` world + `positions`/`local_positions`, every normal, every `vert_face_ids`, every triangle triple in `indices`, and every `FaceInfo`). Any `1e-4 mm` vertex shift, single `vert_face_ids` flip, or single triangle winding swap immediately invalidates the provenance digest.
- **Cold fallback path (`verify_mesh_against_brep_exhaustive` / `verify_solid_mesh_exhaustive`):** Replaced the Baseline `974ddeb` sampling heuristic (which capped at 96 faces, checked only the largest triangle per face, silently `continue`d on missing face triangles, inspected only `vert_face_ids[i0]`, and omitted `proj.face_id == fid`) with 100% exhaustive checking across ALL `1..=num_faces` faces, ALL vertices, ALL triangles, ALL 3 `vert_face_ids[i0..i2]`, and per-face area/coverage, enforced across ALL public FEM entry points (including `run_adaptive_mesh_convergence` and `DiscreteTet10Problem`).

| Tampering / Attack Vector (E2E Solve, Attach & Release) | Baseline `974ddeb` | Candidate (`v19.8.1`) |
|---|---|---|
| `>96`-face manifold (`116` faces), rank-`#105` face vertices tampered | **Bypassed** (capped at 96 faces) | **Rejected** before Solve, Attach & Release |
| Non-largest triangle vertex perturbed (planar top face & cylindrical bore) | **Bypassed** (only largest triangle sampled) | **Rejected** before Solve, Attach & Release |
| Missing / 50%-deleted face `#1` triangles | **Bypassed** (silent `continue` on empty face) | **Rejected** before Solve, Attach & Release |
| Corrupted `vert_face_ids` on triangle slot 1/2 (cross-face / `0` / OOB) | **Bypassed** (only `i0` inspected) | **Rejected** before Solve, Attach & Release |
| Swapped equal-area small hole faces + `run_adaptive_mesh_convergence` foreign mesh | **Bypassed** (`.ok()` swallowed error; missing `face_id` match) | **Rejected** before Solve, Attach & Release |
| Equal-`MassProperties` foreign mesh + spoofed `mesh.faces` header | Rejected on sampled faces only | **Rejected** before Solve, Attach & Release |

**Measured Release Positive-Control Timings (`--release`, `--test-threads=1`, `fem_model_binding_lab` vs. Baseline `974ddeb` sampling):**

| Geometry / Realistic Hainbuch Part | Faces / Triangles | Baseline `974ddeb` (Sampling, cap=96) | Candidate Authoritative Provenance | Candidate Cold Exhaustive (100% Faces/Verts/Tris) | Max Vertex Error |
|---|---:|---:|---:|---:|---:|
| Floating-origin box+bore (`0 m`) | 7 / 184 | `111.57 ms` | `0.082 ms` | `0.194 ms` | `2.355e-7 mm` |
| Floating-origin box+bore (`250 m`) | 7 / 184 | `11.12 ms` | `0.081 ms` | `0.188 ms` | `2.354e-7 mm` |
| Floating-origin box+bore (`750 m`) | 7 / 184 | `84.76 ms` | `0.085 ms` | `0.216 ms` | `2.355e-7 mm` |
| Curved cone + cylinder + torus mandrel | 6 / 1,944 | — | `0.535 ms` | `18.073 ms` | `1.341e-6 mm` |
| `>96`-face multi-hole flange/manifold | 116 / 16,292 | `210.81 ms` *(96/116 only)* | `6.371 ms` | `13.052 ms` | `3.436e-6 mm` |
| `Hainbuch_Spannflansch_DN110` | 54 / 27,736 | `676.01 ms` | `6.949 ms` | `387.600 ms` | `9.829e-6 mm` |
| `toplus_65_spannfutter_iso702` | 525 / 15,064 | `1,639.35 ms` *(96/525 only; 429 skipped!)* | `6.361 ms` | `1,856.710 ms` | `1.774e-5 mm` |

### 4.2 Clamping Safety Gate: Explicit Statistical GUM-RSS vs. Deterministic Simultaneous Worst-Case
- Separated informational **Statistical GUM-RSS** (`gum_rss_*`, `conservative_grip_safety_factor`) from authoritative **Deterministic Simultaneous Worst-Case** corner bounds (`worst_case_*`) across workpiece/cone/guide friction, drawbar actuation tolerance, thermal envelope (`0 K` standstill + `[dT - u_T, dT + u_T]` with Lamé differential expansion & optional `thermal_preload_sensitivity_n_per_c`), and spindle speed overshoot (`rpm_uncertainty_pct`).
- Analytical worst-case corners match exhaustive $2^6 = 64$-corner sweeps to `<= 2.67e-16` relative error across 3 thermal/material regimes (`k_th > 0`, `k_th < 0`, negative preload sensitivity).
- Authoritative `ClampingVerdict`, `evaluate_coupled_engineering_envelope` (`engineering.rs`), `NODE_CLAMPING`, `EngineeringEvidenceGraph::evaluate_release`, and `optimize_workholding_system` (`workholding.rs`) NEVER approve when `!worst_case_passed`, emitting `CLAMPING_WORST_CASE_FAILED` (and `CLAMPING_WORST_CASE_UNVERIFIED` on stripped/missing bounds) even against forged/re-sealed `verdict = Pass` artifacts, while keeping software clamping strictly at `ValidationLevel::IndependentlyBenchmarked` (never `PhysicallyValidated`).

| Realistic Hainbuch Scenario | Nominal | Statistical GUM-RSS | Deterministic Worst-Case | Baseline `974ddeb` | Candidate (`v19.8.1`) |
|---|---:|---:|---:|---|---|
| **Grip-Limited (Evidence E2E, `35 kN, 112 Nm, ±25%, 6k rpm`)** | `SF = 2.7563` | `SF = 2.0338` *(Pass)* | `SF = 1.8877` *(Fail < 2.0)* | `Pass`, `release = true` | **`Fail`**, `rss_pass_but_worst_case_fail = true`, `release = false` (`CLAMPING_WORST_CASE_FAILED`) |
| **Crush-Limited (Thin Al6061 Tube `50/46 mm, 18.5 kN, ±15% frict, ±6% draw, ±15 K`)** | `F_r0 = 41,797.6 N` | `S_crush = 1.3191` *(Pass)* | `S_crush = 1.2166` (`50,550.6 N`, *Fail < 1.25*) | `Pass` *(RSS only)* | **`Fail`**, `rss_pass_but_worst_case_fail = true`, `has_valid_window = false` |
| **Force-Limit E2E (`max_clamping_force_n = 109,957.2 N`, Evidence + `engineering.rs`)** | `F_r0 = 104,649.7 N` | `F_r0_rss = 109,724.2 N` *(Pass)* | `F_r0_wc = 110,190.2 N` *(Fail > limit)* | `Pass`, `release = true` | **`Fail`** on BOTH `EvidenceGraph` & `engineering.rs`, `release = false` (`CLAMPING_WORST_CASE_FAILED`) |
| **Workholding Grid (`bench40` Gate 4, `144` candidates, `100 Nm, 8k rpm`)** | — | `60%`: `2.013` *(Pass)* | `60%`: `1.701` (`0/144`); `50%`: `11/132` survive, `1` verified | `60%`: finalists non-empty *(RSS blind spot)* | **`60%`: `0/144` rejected**; **`50%`: `11/132` survive (`91.7%` pruned), `worst_case_passed = true`** |
| **Positive Control (Symmetric Hainbuch Chuck E2E)** | `SF = 3.6784` | `SF = 3.0993` *(Pass)* | `SF = 2.9623` *(Pass >= 2.0)* | `Pass` | **`Pass`**, `SF_wc < SF_gum_rss < SF_nom`, `release = true`, `IndependentlyBenchmarked` |

---

## 5. Historical Comparison Note: Baseline `bb95640` vs. `7e0b1f6` (*Separat generierte Netze gleicher nominaler Auflösung*)

> **Correction Notice:** In `7e0b1f6`, the historical `res = 8, 12, 16` table invoked Gmsh separately for CalculiX, producing **separat generierte Netze gleicher nominaler Auflösung** (L2: `314` vs. `309` Tet10 elements; L3: `414` vs. `401` Tet10 elements) with effective refinement ratios `r12 = 1.124`, `r23 = 1.097` (`< 1.3`). That historical run is preserved below solely to document the baseline `bb95640` boundary-slab oscillation bug fix; for true apples-to-apples solver comparison, use **Section 2 (Tables A & B)** above.

| Solver / Build (Historical `res = 8, 12, 16`) | Level | Elems / Nodes / DOFs | `max\|\|u\|\|` (mm) | Err vs. Timoshenko | GCI Status | Mesh Note |
|---|---|---:|---:|---:|---|---|
| **Baseline Hainbuch (`bb95640`)** | L1 / L2 / L3 | 221 / 314 / 414 elems | `0.950646` / `0.889479` / `0.898230` | `-0.95%` / **`-7.32%`** / **`-6.41%`** | `14.44%` (`Oscillatory`) | Flat `2%` slab clamped interior mid-nodes at `res >= 12` |
| **Candidate Hainbuch (`7e0b1f6`)** | L1 / L2 / L3 | 221 / 314 / 414 elems | `0.950646` / `0.953058` / `0.953620` | `-0.95%` / `-0.70%` / `-0.64%` | `0.095%` (`NonAsymptoticMonotonic`) | Tight boundary tolerance (`min(1e-4 * span, 0.05 mm)`); `r < 1.3` |
| **CalculiX `ccx_2.23` (`7e0b1f6` run)** | L1 / L2 / L3 | 221 / **309** / **401** elems | `0.950646` / `0.953019` / `0.953668` | `-0.95%` / `-0.70%` / `-0.63%` | *not computed* | **Separat generierte Netze gleicher nominaler Auflösung** (replaced by Section 2) |

---

## 6. Open Risks & Explicit Limitations

1. **Solver Scaling Beyond In-Core Direct Budget (`> 60,000 DOFs` or `> 256 MiB` Symbolic Fill):** In `v19.10`, Hainbuch's built-in FEM solver runs single-threaded Supervariable-AMD Supernodal Sparse Cholesky (`LL^T`) + 106-bit compensated iterative refinement up to `60,000 DOFs` and `256 MiB` symbolic factor memory (verified up to `24,021 DOFs` on `Hainbuch_Spannflansch_DN110` at `213.55 ms` vs. CalculiX `550.21 ms` internal / `664.64 ms` wall, `rel_res = 1.02e-14`, `max_nodal_diff = 6.88e-9 mm`), and falls back cleanly before numerical allocation to `FlatCSR-IC(0)/SSOR-PCG`. For extreme `> 100k` DOF bulky 3D models exceeding the direct budget, adding multi-threaded algebraic multigrid (AMG) or parallel supernodal updates remains future work.
2. **Cosmetic Small-Fillet Defeaturing for Quadratic Tet10:** On `Hainbuch_Spannflansch_DN110` with its cosmetic `R1.0 mm` all-edge fillet enabled, Gmsh 2nd-order curved edge projection produced 2 locally inverted Tet10 elements out of `17,152` (rejected fail-closed by `tet10_stiffness_and_gp`); suppressing the cosmetic fillet yields a clean `24,021`-DOF Tet10 mesh with zero inverted elements.
3. **Nodal Export Precision (`f32`):** Internal FEM assembly, direct/PCG solve, reactions, discrete mesh/BC digests, and v3 B-Rep/geometry fingerprints run in `f64`, while `FemResult::vertex_von_mises_mpa` / `vertex_displacements` (for GPU heatmap rendering) remain `f32`.
4. **Scope of Pre-Solve Schema v3 Binding:** Schema v3 pre-solve model, B-Rep, volume-mesh, discrete-BC, and authoritative load-case binding covers linear-static 3D FEM (`run_fem_analysis_for_document` / `run_fem_analysis_on_snapshot` / `NODE_STRUCTURAL_FEM`). Thermal, elastoplastic, NLGEOM, buckling, and modal results in `fem_physics.rs` / `fem.rs` do not yet carry equivalent v3 `FemIntegrityCertificate` evidence nodes.
5. **External Physical Validation:** Software FEM integrity, exact cross-solver agreement, 6-DOF equilibrium, ZZ error estimation, and GCI are **not** physical validation; safety-critical sign-off still requires calibrated test-rig / strain-gauge measurements under Pillar 3.
6. **Commercial Benchmark Rows:** SolidWorks Simulation, Siemens NX (Simcenter Nastran), CATIA (Abaqus), and PTC Creo Simulate were **not** executed on this machine and remain explicitly marked **`nicht gemessen`**.
