# `bench55` Quiet-Host Performance & Concurrency Diagnosis (Cycle 13 Priority 4)

> **Audit Scope & Isolation:** 100% read-only quiet-host performance diagnosis of `engineering_benchmarks::bench55_v19_3_industrial_validation_tnp_transaction_and_perf_report` in `/Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-19-doc-safety`.
> **Code / Manifest / Sibling-Worktree Footprint:** Zero edits to `crates/*`, `Cargo.toml`, `Cargo.lock`, `examples/*`, or any sibling worktree. Only this report (`docs/BENCH55_PERF_DIAGNOSIS_CYCLE13.md`) was created. No commits or pushes were performed, and the temporary scratch directory (`/Users/lorenc/.gemini/antigravity/scratch/tmp/bench55_diag`) was removed after completion.
> **Threshold Policy:** The `< 10,000.0 ms` release ceiling at `crates/hainbuch-core/tests/engineering_benchmarks.rs:9816` is **NOT** weakened and should **NOT** be weakened.
> **Honesty Boundary:** No `> 10,000.0 ms` outlier reproduced on this quiet host (maximum observed under full 56-test default concurrency was `1,556.75 ms`). This report transparently documents the original Cycle 12 measurement (`24,650.5 ms` initial run, `151.53 ms` isolated, `56/56` rerun `524.84 s`), distinguishes directly measured mechanisms from plausible contributing factors without claiming unproven single-cause certainty for Cycle 12's spike, and makes zero commercial CAD comparisons or superiority claims.

---

## 1. Executive Summary

| Question | Verified Answer |
|---|---|
| **Did FEM, kernel, or benchmark code change across `b0368d7` → `81909fd` → Cycle 13?** | **No.** `git diff --stat` over `crates/hainbuch-core/src/fem*`, `crates/hainbuch-core/tests/engineering_benchmarks.rs`, and `crates/hainbuch-kernel/` is **empty (0 files, 0 lines)** for both `b0368d7..81909fd` and `81909fd..Cycle 13`. |
| **Is there any isolated `bench55` performance regression between `81909fd` and Cycle 13?** | **No.** Across 3 quiet-host repetitions each (`--release`, `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1`), `Tet10 Conformal FEM (Gmsh)` measured **median `153.57 ms`** (range `141.85–161.99 ms`) on `81909fd` vs. **median `151.77 ms`** (range `142.77–153.43 ms`) on Cycle 13 (`-1.17%` median; ~66× below the `10,000.0 ms` release gate), matching Cycle 12's isolated `151.53 ms`. |
| **Does Homebrew `gmsh 4.15.2` oversubscribe OpenMP threads in `bench55`?** | **No (in current `.geo` execution).** Although Homebrew `gmsh 4.15.2-git` is compiled with `OpenMP` and `fem.rs:6844-6855` omits `-nt 1` and `OMP_NUM_THREADS=1`, `fem.rs:6799` writes `General.NumThreads = 1;` into every `.geo` script. Direct `gmsh -v 5` verification confirmed `[Gmsh 4.15.2-git, 1 node, max. 1 thread]` (vs. `max. 10 threads` under `-nt 0`), and running all 12 Gmsh/FEM benchmarks concurrently (`max_concurrent_gmsh = 4`) increased `bench55` Tet10 FEM only from `150.39 ms` (`--test-threads=1`) to `174.10 ms` (`+23.7 ms`, `1.15×`). |
| **What caused significant `bench55` inflation during the full 56-test parallel run?** | **Process-wide `g_occt_kernel_mutex` (`OcctScopedLock`) serialization under `libtest` default concurrency (10 worker threads).** In the quiet-host full 56-test Cycle 13 run (`56/56 PASS` in `525.53 s`, `max_concurrent_gmsh = 1`, peak loadavg `5.15 / 10`), ONLY `OcctScopedLock`-acquiring timed sections of `bench55` inflated (`Boolean Cut`: `5.69 → 199.95 ms` [**35.1×**]; `Fillet`: `4.68 → 19.35 ms` [**4.1×**]; `Tet10 Conformal FEM`: `151.77 → 1,556.75 ms` [**10.3×**]; `bench55` total wall: `1.85 s → ~47.5 s` [**~25×**]), while pure-Rust timed sections (`1,000-Part Assembly`, `1,000-Constraint Sketch`, `Warm-Cache Rebuild`) stayed at **1.0×**. |
| **Did a `> 10,000 ms` outlier reproduce on the quiet host?** | **No.** Full 56-test default-concurrency passed `56/56` (`bench55` Tet10 FEM = `1,556.75 ms`, 6.4× under ceiling). Cycle 12's one-time `24,650.5 ms` failure during the 41-minute `--workspace` run is consistent with tail-latency `g_occt_kernel_mutex` queueing behind long OCCT calls (`bench36`/`bench38`/`bench56`) potentially compounded by transient host CPU/I/O contention, but single-cause certainty cannot be claimed without reproducing `> 10,000 ms`. |
| **Does `cargo -j1` prevent this intra-binary contention?** | **No.** `cargo -j1` controls Cargo's *compile-time* job count; **`libtest -- --test-threads=1`** (or `RUST_TEST_THREADS=1`) controls *runtime* test-thread concurrency inside each compiled test binary. |

---

## 2. Source & Git Diff Verification (Read-Only)

### 2.1 Exact Timed Scope of `bench55`

Inspected `crates/hainbuch-core/tests/engineering_benchmarks.rs` (`L9426–9820`):

- **Geometry timed for Tet10 FEM (`L9749–9765`):** A **`20 × 100 × 20 mm` prismatic cantilever bar** (`BrepSolid::make_box([20.0, 100.0, 20.0], [0.0, 0.0, 0.0])`) — **NOT** the DN110 flange (`sample_hainbuch_flange()` is used only for the preceding untimed/warm-cache `Arc<RenderMesh>` rebuild check at `L9737–9747`, and `TOPlus-mini-65` is used only in the untimed Section 1 calibration check at `L9447–9556`).
- **FEM Configuration (`L9753–9761`):**
  - `material`: `MaterialKind::AlloySteel42CrMo4`
  - `mesher`: `FemMesherKind::ConformalTet10Gmsh`
  - `grid_resolution`: `8`
  - `fixed_side`: `BoundarySide::BottomY`
  - `load_side`: `BoundarySide::TopY`
  - `force_n`: `[0.0, 0.0, -500.0]`
- **Exact Timed Call & Gate (`L9762–9765`, `L9791`, `L9816–9819`):**
  - `let t_fem = Instant::now();`
  - `let fem_res = run_fem_analysis(&bar, &bar_mesh, &bar_mp, &fem_cfg);`
  - `let fem_ms = t_fem.elapsed().as_secs_f64() * 1000.0;`
  - `assert_eq!(fem_res.status, FemStatus::Valid);`
  - `let scale = if cfg!(debug_assertions) { 10.0 } else { 1.0 };`
  - `assert!(fem_ms < 10_000.0 * scale, "Tet10 FEM too slow: {fem_ms:.1} ms");` (`L9816`)
- **What `bench55` Prints vs. What `fem.rs` Computes:**
  - `bench55` (`L9768–9788`) prints only the 7-row aggregate latency table (`Boolean Cut`, `Fillet 4 Edges`, `STEP AP214/242 Roundtrip`, `1,000-Part Sparse Assembly`, `1,000-Constraint 2D Sketch`, `Warm-Cache Zero-Copy Rebuild`, and total `Tet10 Conformal FEM (Gmsh)` = `fem_ms`).
  - Internally, `fem.rs` populates `FemResult::{meshing_ms, solve_ms, elapsed_ms, num_nodes, num_elements, num_dofs}` (`fem.rs:10648`, `11332`, `11339–11360`), where:
    - `meshing_ms` (`fem.rs:10625–10648`) covers `generate_validated_tet10_mesh` (OCCT STEP export, `gmsh` subprocess execution, MSH2 parsing, and Bernstein Jacobian certification),
    - `solve_ms` (`fem.rs:10970–11332`) covers Tet10 CSC stiffness assembly, single-threaded supernodal sparse Cholesky (`fem_direct::solve_sparse_cholesky_supernodal_spd`, `fem.rs:5802`), stress recovery, ZZ error estimator, and equilibrium checks,
    - Pre-solve proof (`capture_presolve_fem_proof`, `fem.rs:11764`, `1308–1328`) runs **inside `t_fem` before `t_mesh`**, calling `solid.mass_properties()` (`fem.rs:852`) and `solid.canonical_brep_sha256()` → `export_brep_ascii` (`occt_bridge.cpp:12494`).
  - Because `bench55` does **not** print `fem_res.meshing_ms`, `fem_res.solve_ms`, or `num_nodes`/`num_elements`/`num_dofs`, and this audit made zero code edits, mesh size and standalone `gmsh` time were measured directly by reproducing `fem.rs`'s exact `.geo` script against `/opt/homebrew/bin/gmsh` (see §2.2 & §5.3).

### 2.2 Exact `fem.rs` Gmsh Invocation & OCCT Lock Acquisitions Inside `t_fem`

1. **Characteristic Mesh Size (`fem.rs:6590–6602`):**
   - For the `20 × 100 × 20 mm` bar (`max_span = 100.0 mm`, `grid_resolution = 8`):
   - `base_clmax = (100.0 / (8.0 * 1.15)).clamp(2.0, 30.0) = 10.869565 mm` (`min_size = 0.25 * base_clmax = 2.717391 mm` in Stage 1).
2. **Generated `.geo` Directives (`fem.rs:6725–6818`, Stage 1 `Delaunay+OCC` + `StandardElasticOpt`):**
   - Explicitly emits **`General.NumThreads = 1;`** (`L6799`) and `Mesh.RandomSeed = 1;` (`L6800`), `Mesh.Algorithm = 6;`, `Mesh.Algorithm3D = 1;`, `Mesh.Optimize = 1;`, `Mesh.HighOrderOptimize = 2;`, `Mesh.HighOrderNumLayers = 1;`, `Mesh.HighOrderPassMax = 5;`, `Mesh.HighOrderIterMax = 25;`.
3. **Subprocess CLI & Environment (`fem.rs:6844–6855` in `run_gmsh_single_stage`, and `L6984–6994` in `run_gmsh_with_retry`):**
   - Command: `gmsh <attempt_stem>.geo -3 -order 2 -format msh2 -v 1 -o <attempt_stem>.msh`
   - Passes **no** `-nt 1` CLI flag and sets **no** `OMP_NUM_THREADS` environment variable (inherits parent environment; `OMP_NUM_THREADS` was `<unset>`).
4. **Process-Wide OCCT Mutex Acquisitions Inside `t_fem` (`crates/hainbuch-kernel/cpp/occt_bridge.cpp:343–385`):**
   - Every OCCT bridge call acquires `static std::recursive_timed_mutex g_occt_kernel_mutex` via `OcctScopedLock`.
   - Inside `run_fem_analysis(...)` (`t_fem` scope), `bench55` performs **3 synchronous `OcctScopedLock` acquisitions before `gmsh` even launches**:
     1. `verify_solid_matches_mass_props` → `solid.mass_properties()` (`OcctScopedLock`)
     2. `compute_brep_solid_fingerprint_v3_with_mp` → `export_brep_ascii` (`occt_bridge.cpp:12494`, `OcctScopedLock`)
     3. `generate_validated_tet10_mesh` → `solid.export_step(&step_path)` → `export_step_file_with_schema` (`occt_bridge.cpp:10787, 10792`, `OcctScopedLock` + `g_occt_exchange_mutex`)

### 2.3 Git Diff Audit (`b0368d7` → `81909fd` → Cycle 13)

| Diff Range & Path Scope | Measured Result |
|---|---|
| `git diff --stat b0368d7..81909fd -- crates/hainbuch-core/src/fem* crates/hainbuch-core/tests/engineering_benchmarks.rs crates/hainbuch-kernel/` | **Empty** (`0` files changed) |
| `git diff --stat 81909fd -- crates/hainbuch-core/src/fem* crates/hainbuch-core/tests/engineering_benchmarks.rs crates/hainbuch-kernel/` | **Empty** (`0` files changed) |
| `git diff --stat 81909fd -- crates/ Cargo.toml Cargo.lock` (context of Cycle 13 worktree edits by coding workers) | `8` files (`Cargo.toml` adding `serde_json` `["float_roundtrip", "raw_value"]`; `hainbuch-app/src/{app.rs,document/worker.rs}`; `hainbuch-core/src/{assembly.rs,document/mod.rs,evidence/mod.rs,naming.rs,project.rs}` — zero edits to `fem*`, `hainbuch-kernel`, or `engineering_benchmarks.rs`) |

---

## 3. Quiet-Host Environment Snapshot

Captured immediately before measurements on the idle developer host (all 3 coding workers parked in `waiting`; zero concurrent builds or competing test binaries):

| Component | Observed Value |
|---|---|
| **OS** | `macOS 26.4` (`Build 25E246`) |
| **CPU** | `Apple M1 Max` — `10` physical cores / `10` logical cores (`hw.physicalcpu=10`, `hw.logicalcpu=10`) |
| **RAM** | `64 GiB` (`hw.memsize = 68,719,476,736` bytes) |
| **Rust / Cargo** | `rustc 1.100.1 (20ddd0171 2026-11-25)` / `cargo 1.100.1 (3acc79c0c 2026-11-05)` (Homebrew) |
| **OCCT (linked)** | `7.9.3` (confirmed by `bench55` banner `OCCT 7.9.3`) |
| **Gmsh** | `/opt/homebrew/bin/gmsh` → `4.15.2-git` (Homebrew `gmsh 4.15.2`, `Build OS: MacOSARM`, `OCC version: 7.9.3`, compiled with `OpenMP`, `Hxt`, `OptHom`, `OpenCASCADE`) |
| **CalculiX** | `/opt/homebrew/bin/ccx_2.23` → `This is Version 2.23` (`which ccx` is absent; `find_calculix_binary()` resolves `ccx_2.23` in `crates/hainbuch-core/src/tolerance_scan.rs:9579`) |
| **Thread / Solver Env Vars** | `HAINBUCH_REQUIRE_GMSH=1`, `HAINBUCH_REQUIRE_CCX=1`; `OMP_NUM_THREADS=<unset>`, `RAYON_NUM_THREADS=<unset>`, `RUST_TEST_THREADS=<unset>`, `GMSH_BIN=<unset>`, `HAINBUCH_CCX_BIN=<unset>` |
| **Baseline Load & Competing Processes** | Pre-isolated `uptime`: `load averages: 2.87 3.12 3.52` (post-isolated: `2.77 3.08 3.50`); `ps aux \| grep -E 'cargo\|rustc\|gmsh\|ccx\|engineering_benchmarks'` confirmed **0 competing processes** |

---

## 4. Comparable Baseline `81909fd` vs. Cycle 13 Isolated Quiet-Host Measurements (3× Each)

### 4.1 Build Provenance (Completed Strictly Before All Timings)

- **Cycle 13 binary (`--release`, warm target):** `cargo test --release -p hainbuch-core --test engineering_benchmarks --no-run` finished in **`44.96 s`** (`real 44.98 s`) → `target/release/build/hainbuch-core/05d64c05d694ff34/out/engineering_benchmarks-05d64c05d694ff34`.
- **Isolated `81909fd` baseline binary (`--release`, clean scratch copy):** Exported via `git archive 81909fd | tar -x -C /Users/lorenc/.gemini/antigravity/scratch/tmp/bench55_diag/src_81909fd` (zero sibling worktree reads/writes) and built with identical `cargo test --release -p hainbuch-core --test engineering_benchmarks --no-run` (`lto = "thin"`, `codegen-units = 1`, `strip = "symbols"`) in **`2m 24s`** (`real 144.71 s`) → `.../engineering_benchmarks-ff815af3e9d67877`.

### 4.2 Exact 3-Repetition Isolated Results

Direct binary invocation: `./engineering_benchmarks-<hash> bench55_v19_3_industrial_validation_tnp_transaction_and_perf_report --exact --nocapture` with `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1`.

| Build | Rep | Exit | Test Time (`libtest`) | Process Wall Time | Boolean Cut (ms) | Fillet 4 Edges (ms) | STEP Roundtrip (ms) | 1k Assembly (ms) | 1k Sketch (ms) | Warm Rebuild (us) | **Tet10 Conformal FEM (Gmsh) (ms)** |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **`81909fd` baseline** | 1 | 0 | `1.85 s` | `2.4512 s` | `5.24` | `4.65` | `14.13` | `3.65` | `2.72` | `11.8` | **`153.57`** |
| **`81909fd` baseline** | 2 | 0 | `1.86 s` | `1.9269 s` | `5.34` | `4.61` | `14.07` | `3.33` | `2.65` | `12.0` | **`141.85`** |
| **`81909fd` baseline** | 3 | 0 | `1.90 s` | `1.9706 s` | `5.64` | `4.79` | `13.95` | `3.40` | `2.64` | `11.6` | **`161.99`** |
| **`81909fd` Summary** | **3×** | **3/3** | **med `1.86 s`** | **med `1.9706 s`** | **med `5.34`** | **med `4.65`** | **med `14.07`** | **med `3.40`** | **med `2.65`** | **med `11.8`** | **med `153.57` / mean `152.47`** |
| **Cycle 13 worktree** | 1 | 0 | `1.88 s` | `2.3214 s` | `5.97` | `4.68` | `14.47` | `4.42` | `2.50` | `11.8` | **`153.43`** |
| **Cycle 13 worktree** | 2 | 0 | `1.85 s` | `1.9174 s` | `5.52` | `4.56` | `13.93` | `3.20` | `2.50` | `12.8` | **`142.77`** |
| **Cycle 13 worktree** | 3 | 0 | `1.85 s` | `1.9275 s` | `5.69` | `4.85` | `14.78` | `3.23` | `2.50` | `11.9` | **`151.77`** |
| **Cycle 13 Summary** | **3×** | **3/3** | **med `1.85 s`** | **med `1.9275 s`** | **med `5.69`** | **med `4.68`** | **med `14.47`** | **med `3.23`** | **med `2.50`** | **med `11.9`** | **med `151.77` / mean `149.32`** |

- **Comparison (`Cycle 13` vs. `81909fd`):** Median Tet10 FEM delta is **`-1.80 ms` (`-1.17%`)**, mean delta is **`-3.15 ms` (`-2.07%`)** — statistically indistinguishable run-to-run variance, **~66× below** the `< 10,000.0 ms` ceiling, and consistent with Cycle 12's isolated check (`151.53 ms`, `1.85 s`).
- **Standalone Mesh & Meshing/Solve Breakdown (Read-Only Probe, Zero Code Edits):** Reproducing `fem.rs:6590,6798` directly against `/opt/homebrew/bin/gmsh` on an OpenCASCADE `Box(1) = {0, 0, 0, 20, 100, 20}` (`clmax = 10.869565 mm`, `min_size = 2.717391 mm`, Stage 1 `Delaunay+OCC` + `StandardElasticOpt`, `-3 -order 2 -format msh2`):
  - **Mesh size:** `579` nodes, `254` Tet10 elements, **`1,737` DOFs**.
  - **Standalone `gmsh` subprocess wall time (3× quiet host):** `109.45 ms`, `109.62 ms`, `109.30 ms` (median **`109.45 ms`**, ~72% of `bench55`'s `151.77 ms` total; inside `gmsh -v 5`, actual 1D+2D+3D+Order2+HighOrderElastic meshing/opt CPU is ~`18 ms`, with ~`91 ms` in process launch / dynamic library initialization / MSH2 I/O).
  - **Remaining ~`42 ms` (~28%):** OCCT pre-solve proof (`mass_properties()` + `export_brep_ascii()`), OCCT STEP export (`export_step()`), MSH2 parsing + Tet10 Bernstein Jacobian certification, `1,737`-DOF CSC assembly, supernodal sparse Cholesky solve, stress recovery, and integrity sealing.

---

## 5. Concurrency Diagnosis (`cargo -j1` ≠ `libtest -- --test-threads=1`)

### 5.1 Architectural Distinction: `cargo -j1` vs. `libtest -- --test-threads=1`

- **`cargo test -j1`** limits **Cargo's compile-time build graph parallelism** (number of parallel `rustc`/build-script jobs). Cargo already runs separate integration test *binaries* sequentially by default (unless an external runner like `cargo-nextest` is used), so `-j1` does **NOT** stop a compiled test binary from running its tests in parallel.
- **`cargo test ... -- --test-threads=1`** (equivalently passing `--test-threads=1` directly to the test binary or setting `RUST_TEST_THREADS=1`) controls **`libtest`'s runtime worker thread pool** inside each test binary. By default, `libtest` spawns `std::thread::available_parallelism()` worker threads — **`10` concurrent test threads** on this 10-core Apple M1 Max — all sharing a single process address space and a single **`g_occt_kernel_mutex`**.

### 5.2 Measured Concurrency Matrix (Compiled Cycle 13 Binary, Quiet Host, Zero Builds)

Three concurrency configurations were executed sequentially on the quiet host using the exact same compiled Cycle 13 binary (`engineering_benchmarks-05d64c05d694ff34`) with `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1`:

1. **Full 56-test binary — Default `libtest` concurrency (`10` worker threads):**
   - Result: **`56 passed; 0 failed`** in **`525.53 s`** (`wall = 526.12 s`, `0` CCX skips) — matching Cycle 12's clean rerun (`524.84 s`, wall `525.07 s`).
   - Process/load telemetry (`966` samples at `0.5 s` interval): `max_concurrent_gmsh = 1` (`0` Gmsh procs in `939/966` samples, `1` in `27/966`), peak 1-min loadavg = `5.15` (pre `2.97`, post `2.99`) on 10 cores.
   - Timeline around `bench55`: `bench55` started around `t ≈ 98.4 s` (immediately after `bench48`–`bench53` completed at `97.53–98.38 s`), printed its table at `t = 143.97 s`, and finished at `t = 145.95 s` (**`~47.5 s` wall time** vs. `1.85 s` isolated). During `bench55`'s entire execution window, all other pure Gmsh/FEM benchmarks except `bench44` (finished `118.23 s`) had already finished; the long-running tests concurrently executing alongside `bench55` were the OCCT-heavy suites: **`bench36`** (`~492 s`, finished `525.60 s`), **`bench38`** (`~308 s`, finished `342.76 s`), **`bench56`** (`~107 s`, finished `204.89 s`), plus `bench27` (finished `114.54 s`) and `bench54` (finished `141.61 s`).
2. **Targeted 12-Test Gmsh/FEM Subset — Concurrent (Default `10` Threads) vs. Sequential (`--test-threads=1`):**
   - Full 56-test `--test-threads=1` was estimated from the default run (`bench36` ~492 s + `bench38` ~308 s + `bench56` ~107 s + remaining 53 tests > 10 min) to exceed the 10-minute sequential bound, so per protocol the exact 12-test Gmsh/FEM subset was measured under both modes:
     - `bench10_analytical_multiphysics_fem_verification_suite`, `bench18_nafems_t1_thermal_and_coupled_thermomechanical_benchmark`, `bench19_nafems_le_cantilever_elasticity_and_fv_modal_benchmark`, `bench23_elastoplastic_j2_and_multibody_contact_fem`, `bench30_v14_independent_physics_cross_verification`, `bench31_v15_industrial_reliability_and_precision_engines`, `bench37_deep_refinement_12_regression_gates`, `bench39_v17_3_deep_audit_12_regression_gates`, `bench42_v17_6_core_hardening_sparse_solver_branch_policy_and_quality_lab`, `bench44_v17_8_pmi_fem_4grid_and_tnp_integrity`, `bench45_v17_9_pmi_tnp_fem_probes_and_industrial_cad`, `bench55_v19_3_industrial_validation_tnp_transaction_and_perf_report`.
   - **12-test concurrent (default `10` threads):** **`12/12 PASS`** in `18.66 s` (`wall = 18.76 s`), `max_concurrent_gmsh = 4` (`0: 144, 1: 4, 2: 1, 4: 1` across `150` samples at `0.1 s`), `max_os_threads_single_gmsh = 4`, `max_total_gmsh_os_threads = 5`, peak loadavg `2.92`.
   - **12-test sequential (`--test-threads=1`):** **`12/12 PASS`** in `22.01 s` (`wall = 22.21 s`), `max_concurrent_gmsh = 1` (`0: 165, 1: 11`), `max_os_threads_single_gmsh = 3`, peak loadavg `3.60`.

#### Side-by-Side `bench55` Subsystem Latency Across All 4 Regimes (Cycle 13 Binary)

| `bench55` Subsystem | Acquires `g_occt_kernel_mutex`? | Isolated Quiet-Host (Median 3×) | 12-Test Gmsh/FEM Sequential (`--test-threads=1`) | 12-Test Gmsh/FEM Concurrent (default `10` threads) | Full 56-Test Concurrent (default `10` threads) | Full-Run Inflation vs. Isolated |
|---|---|---:|---:|---:|---:|---:|
| **Boolean Cut (Box - Cyl)** | **Yes** | `5.69 ms` | `5.68 ms` | `5.93 ms` | **`199.95 ms`** | **35.1×** |
| **Fillet 4 Edges (R=2 mm)** | **Yes** | `4.68 ms` | `4.85 ms` | **`18.51 ms`** | **`19.35 ms`** | **4.1×** |
| **STEP AP214/242 Roundtrip** | **Yes** | `14.47 ms` | `12.06 ms` | `12.90 ms` | `13.05 ms` | `0.9×` |
| **1,000-Part Sparse Assembly** | **No** (pure Rust) | `3.23 ms` | `3.10 ms` | `3.13 ms` | `3.18 ms` | **`1.0×`** |
| **1,000-Constraint 2D Sketch** | **No** (pure Rust) | `2.50 ms` | `2.58 ms` | `2.59 ms` | `2.57 ms` | **`1.0×`** |
| **Warm-Cache Zero-Copy Rebuild** | **No** (`Arc` cache) | `11.9 us` | `12.7 us` | `13.3 us` | `12.6 us` | **`1.1×`** |
| **Tet10 Conformal FEM (Gmsh)** | **Yes (3× pre-Gmsh)** + `gmsh` + Rust solve | **`151.77 ms`** | **`150.39 ms`** | **`174.10 ms`** | **`1,556.75 ms`** | **10.3×** |
| **`bench55` Wall Duration** | Mixed | `1.85 s` | `1.89 s` | `~2–16 s` | **`~47.5 s`** | **~25×** |

### 5.3 Gmsh OpenMP Thread Verification (`-v 5` & `-nt 1` / `OMP_NUM_THREADS=1`)

Running standalone `/opt/homebrew/bin/gmsh` on the exact Stage 1 `.geo` file (`General.NumThreads = 1;`) from `fem.rs:6798`:

| Invocation Variant | Gmsh `-v 5` Startup Thread Banner | 3× Standalone Wall Time (ms) |
|---|---|---|
| Exact `fem.rs` (`General.NumThreads = 1;` in `.geo`, no `-nt`, no `OMP_NUM_THREADS`) | `[Gmsh 4.15.2-git, 1 node, max. 1 thread]` | `109.45`, `109.62`, `109.30` |
| Explicit `-nt 1` + `OMP_NUM_THREADS=1` | `[Gmsh 4.15.2-git, 1 node, max. 1 thread]` | `109.07`, `111.86`, `112.57` |
| Control override `-nt 0` (to prove OpenMP is active when uncapped) | `[Gmsh 4.15.2-git, 1 node, max. 10 threads]` | — |

Thus, Homebrew `gmsh 4.15.2` respects `General.NumThreads = 1;` in `.geo` and runs single-threaded for meshing/optimization; Gmsh OpenMP oversubscription was **not** occurring on this host.

---

## 6. Root-Cause Assessment & Transparent Cycle 12 Context

### 6.1 Original Cycle 12 Record (`docs/CROSS_PLATFORM_CI_STATUS.md:59,77`)

- **Initial Cycle 12 `--workspace --release --no-fail-fast` run** (`2454.23 s` / `40m 54s` wall): `bench55` panicked at `engineering_benchmarks.rs:9816:5` with **`Tet10 FEM too slow: 24,650.5 ms`** (vs. `< 10,000.0 ms`).
- **Immediate Cycle 12 isolated read-only check:** `1/1 PASS` in `1.85 s` with **`Tet10 Conformal FEM (Gmsh) = 151.53 ms`**.
- **Clean Cycle 12 full `engineering_benchmarks` rerun (default concurrency, zero edits):** **`56/56 PASS` in `524.84 s`** (`wall = 525.07 s`).

### 6.2 What Is Proven vs. What Remains Multi-Factor

1. **Proven directly by Cycle 13 measurements:**
   - **Zero code regression:** `b0368d7`, `81909fd`, and Cycle 13 have identical `fem*`, `hainbuch-kernel`, and `engineering_benchmarks.rs` sources and identical isolated latency (`153.57 ms` vs. `151.77 ms` median).
   - **Selective mutex-induced latency inflation under full-binary concurrency:** Even on a quiet host with `max_concurrent_gmsh = 1` and CPU loadavg `5.15 / 10`, running all 56 benchmarks in parallel inflated `bench55`'s `OcctScopedLock`-dependent operations by **4.1×–35.1×** (`Tet10 FEM`: **10.3×** to `1,556.75 ms`; `Boolean Cut`: **35.1×** to `199.95 ms`; `Fillet`: **4.1×** to `19.35 ms`) while pure-Rust operations stayed **1.0×**. Because `t_fem` wraps `run_fem_analysis(...)`, it includes 3 synchronous acquisitions of `g_occt_kernel_mutex` (`mass_properties`, `export_brep_ascii`, `export_step_file_with_schema`) before `gmsh` even starts, directly exposing `t_fem` to lock queueing behind concurrent long-running OCCT benchmarks (`bench36`, `bench38`, `bench56`).
   - **Pure Gmsh/FEM concurrency is minor on this host:** Running all 12 Gmsh/FEM benchmarks concurrently (`max_concurrent_gmsh = 4`) increased `bench55` Tet10 FEM by only `+23.7 ms` (`150.39 → 174.10 ms`).
   - **`--test-threads=1` completely eliminates the intra-binary inflation:** Under `--test-threads=1`, `bench55` returned to exact isolated performance (`Tet10 FEM = 150.39 ms`, `Boolean Cut = 5.68 ms`, `Fillet = 4.85 ms`).
2. **Honest boundary on Cycle 12's `24,650.5 ms` event:**
   - Because no `> 10,000.0 ms` outlier reproduced during this quiet-host diagnosis (`1,556.75 ms` max observed), this audit **does not claim unproven single-cause certainty** for Cycle 12's `24,650.5 ms` measurement. A worst-case `g_occt_kernel_mutex` queue behind a long multi-second OCCT call in `bench36`/`bench38`/`bench56` combined with transient host CPU/thermal/I/O contention during the 41-minute workspace run (or subprocess spawn/disk I/O stalls under load) are plausible contributing factors.

---

## 7. Actionable Recommendations (Zero Gate Weakening)

1. **Keep the `< 10,000.0 ms` release gate intact (`engineering_benchmarks.rs:9816`).** Isolated `bench55` Tet10 FEM runs at `~152 ms` (~66× headroom); weakening the gate would mask real future regressions.
2. **Use `-- --test-threads=1` (not `cargo -j1`) for latency-gated runs of `bench55`.** When verifying performance gates locally or in CI, execute `bench55` either in its own `--exact` invocation or with `-- --test-threads=1` so `libtest`'s default 10-thread pool does not serialize `bench55`'s timed `OcctScopedLock` calls behind `bench36`/`bench38`/`bench56`.
3. **Future-cycle diagnostic & hardening opportunities (out of scope for this read-only audit):**
   - **Observability in `bench55`:** Print `fem_res.meshing_ms`, `fem_res.solve_ms`, `fem_res.num_nodes`, `fem_res.num_elements`, `fem_res.num_dofs`, and the `occt_mutex_profile()` wait-time delta across `t_fem` in `bench55`'s `--nocapture` table so any future outlier immediately separates OCCT mutex wait from `gmsh` meshing and Rust solve time.
   - **Defense-in-depth Gmsh threading (`fem.rs:6844, 6984`):** In addition to `General.NumThreads = 1;` in `.geo`, pass `-nt 1` and `.env("OMP_NUM_THREADS", "1")` on the `gmsh` `Command` so startup/runtime thread pools stay deterministically capped across all platforms and future Gmsh versions.
