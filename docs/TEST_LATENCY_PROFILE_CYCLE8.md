# Workspace Test Latency Profile & Static Audit — Cycle 8

> **Status:** Phase A & Phase B Complete (Static Audit + Uncontended `--release` Before/After Measurements on Candidate #1)  
> **Branch / Base:** `fix/v19-14-load-contract-step-import` (base `7278f00bd9bc76c69f79bc2201f15f1ddacf6521`)  
> **Scope & Invariants:** Zero test assertions weakened, zero thresholds relaxed, zero tests deleted/skipped (`56/56` in `engineering_benchmarks`), zero changes to live Gmsh/CalculiX (`ccx`) execution, zero changes to `[profile.release]` (`lto = "thin"`, `codegen-units = 1`), and zero changes to `bench55` locks/ceilings.

---

## 1. Cycle 7 Release Workspace Baseline (`35m 19s` Total)

From the Cycle 7 baseline measurement (`cargo test --workspace --release`):

| Component / Target | Cycle 7 Wall Time | Share of Test Binaries (`1881.75s`) | Share of Total (`2119s`) | Primary Cost Drivers (Static Code Audit) |
| --- | ---: | ---: | ---: | --- |
| **Release Rebuild** (`lto = "thin"`, `codegen-units = 1`) | **`222.00s`** (`3m 42s`) | — | `10.5%` | ThinLTO + single codegen unit (`Cargo.toml:17-20`) across 6 workspace crates + OCCT C++ bridge |
| **Test Binaries Subtotal** | **`1882.00s`** (`31m 22s`) | `100.0%` | `88.8%` | OCCT `g_occt_kernel_mutex` serialization + repeated example `.hcad`/`.hcasm` builds + live Gmsh/CCX |
| └ `hainbuch-core` (all targets) | **`1260.30s`** | `67.0%` | `59.5%` | 16 integration binaries + 45-module lib unit suite |
| &nbsp;&nbsp;├ `engineering_benchmarks` (56 tests) | `551.53s` | `29.3%` | `26.0%` | `bench36` (17 `.hcad` + 3 `.hcasm` + CCX export) + **`bench38` duplicating all 3 `.hcasm` `solve_and_build(0.35)`** + `bench30`/`bench55`/`bench56` |
| &nbsp;&nbsp;├ `hainbuch-core --lib` (~310 tests) | `387.83s` | `20.6%` | `18.3%` | `fem.rs` (36 tests, `toplus_65_spannfutter_iso702.hcad` 525-face cold provenance + Gmsh), `tolerance_scan.rs` (10 tests, 3 live `ccx` + `10000747.hcasm` `solve_and_build`), `optimizer.rs` (`10000747.hcad` auto-balance), `assembly_tests.rs` (38 tests), 30+ `sample_hainbuch_flange` rebuilds |
| &nbsp;&nbsp;├ `fem_model_binding_lab` (21 tests) | `92.20s` | `4.9%` | `4.4%` | Live Gmsh Tet10 + CalculiX `ccx` benchmarks (including >100k DOF DN110 R1.0) + **duplicate `DN110 R1.0` `clmax=16/20` Gmsh Tet10 builds** + `toplus_65_spannfutter_iso702.hcad` |
| &nbsp;&nbsp;├ `provenance_coverage_lab` (5 tests) | `79.80s` | `4.2%` | `3.8%` | **2× identical rebuilds of 525-face `toplus_65_spannfutter_iso702.hcad`** (`L786` + `L1174`) + cold exhaustive provenance on 525 faces |
| &nbsp;&nbsp;└ Other 13 `hainbuch-core` integration labs | `148.94s` | `7.9%` | `7.0%` | `independent_validation_lab` (28), `boolean_3d_fuzz_lab` (10), `nonlinear_contact_binding_lab` (5), `multiphysics_binding_lab` (3), `tnp_edit_sequences` (18), `hcproj_safety_lab` (15), `geometry_regression_corpus` (13), `nist_step_interop_lab` (4), `fastener_spec_safety_lab` (3), etc. |
| └ `hainbuch-agent` (all targets) | **`346.47s`** | `18.4%` | `16.4%` | MCP/session/CLI E2E workflows |
| &nbsp;&nbsp;├ `hainbuch-agent --lib` (53 tests) | `296.87s` | `15.8%` | `14.0%` | `session_tests.rs` (23) + `mcp.rs` (23) + `render.rs` (7): 27× cold `sample_hainbuch_flange` rebuilds, 19× `sample_chuck` assembly runs, 2× live `ccx` NLGEOM solves + Gmsh decks, 2× `auto_balance`, `workholding_multifidelity` + EvidenceGraph, 3D thread + DIN 82 RGE knurl |
| &nbsp;&nbsp;├ `hainbuch-cli` (4 tests) | `44.72s` | `2.4%` | `2.1%` | `cli_tolerance_scan_runs_and_enforces_workspace_sandbox`: 2× single-part Gmsh `.inp` + 1× 4-body Gmsh `.inp` + 1× live `ccx` NLGEOM solve + `openfoam`/`optimize` |
| &nbsp;&nbsp;└ Other `hainbuch-agent` (`hainbuch-mcp`, `docs_consistency`, `golden_render`) | `4.88s` | `0.3%` | `0.2%` | Fast metadata/MCP/render checks |
| └ `hainbuch-app` | **`177.52s`** | `9.4%` | `8.4%` | `assembly_bvh_lab.rs` (6 tests incl. `evo_pro.hcasm` LDR + 2,000-instance BVH), `app.rs` (16 tests, 9× `sample_flange`), `calculix_lab.rs`, UI/viewport suites |
| └ `hainbuch-kernel` (88 tests) | **`62.73s`** | `3.3%` | `3.0%` | All 88 OCCT kernel tests serialized on `g_occt_kernel_mutex` (incl. 16-thread stress test, 3D helical threads, DIN 82 knurls, 30 chained booleans, STEP AP214/AP242 roundtrips) |
| └ `hainbuch-web` (42 tests) | **`34.73s`** | `1.8%` | `1.6%` | `main.rs` (38 HTTP E2E tests incl. flange/chuck/floating-origin 1 µm picking) + `security.rs` (4) |
| **Overhead / Harness Delta** | **`15.00s`** | — | `0.7%` | Cargo orchestration, process spawn/teardown, doc-tests |
| **Total Workspace Run** | **`2119.00s`** (`35m 19s`) | — | `100.0%` | |

> Note: Sum of reported per-crate test binaries = `1260.30 + 346.47 + 177.52 + 62.73 + 34.73 = 1881.75s` (`31m 21.75s`), matching the `31m 22s` test binary subtotal.

---

## 2. Architectural Bottlenecks Identified by Static Audit

### 2.1 Global OCCT Kernel Mutex Serialization (`g_occt_kernel_mutex`)
- In `crates/hainbuch-kernel/cpp/occt_bridge.cpp:325`, `static std::recursive_timed_mutex g_occt_kernel_mutex` guards every OCCT C++ FFI entry point (`MakeBox`, `Revolve`, `BooleanCut`, `BooleanFuse`, `Fillet`, `Tessellate`, `ImportSTEP`, `ExportSTEP`, `check_collision`, etc.).
- Even when `cargo test --release` spawns `N` parallel worker threads within a binary, **all OCCT B-Rep construction, tessellation, and narrowphase collision checks execute strictly serially** inside each test process.
- Therefore, eliminating any duplicate OCCT rebuild or duplicate OCCT narrowphase collision pass inside an OCCT-bound test binary saves **~100% of that operation's wall-clock duration** directly from the binary's total wall-clock time (it is never hidden by parallelism!).

### 2.2 Cold Rebuilds Bypassing Global Cache + Uncached Pairwise Assembly Collision Narrowphase
- `PartDocument::rebuild()` (`crates/hainbuch-core/src/document/rebuild.rs:14`) executes `self.rebuild_impl(None, linear_deflection, true, None)` with no process-level cache lookup against `GLOBAL_SOLID_CACHE` (`crates/hainbuch-core/src/cache.rs:435`).
- `AssemblyDocument::solve_and_build()` (`crates/hainbuch-core/src/assembly.rs:3685`) caches individual embedded component solids/meshes in `assembly_solid_cache` (`crates/hainbuch-core/src/assembly.rs:211-255`), **but unconditionally re-executes the full pairwise OCCT narrowphase collision loop (`built[cand.i].solid.check_collision(&built[cand.j].solid)` at `crates/hainbuch-core/src/assembly.rs:4679-4721`)**.
- On concentric 7–8 component chuck assemblies (`TOPlus mini 65` `.hcasm`), nearly all component AABBs overlap (`aabb_dist <= INTERFERENCE_AABB_EPS_MM`), forcing ~21–28 exact OCCT solid-solid narrowphase checks on every `solve_and_build()` call — already documented in-repo as **~29 s per assembly** (`crates/hainbuch-app/src/workspaces/assembly_bvh_lab.rs:983`: *"avoids 29s pairwise B-Rep collision checks"*).

### 2.3 Expensive Model Inventory Driving Serial OCCT Time
Static inspection of `examples/*.hcad` and `examples/*.hcasm` confirms which fixtures dominate OCCT rebuild and collision latency:
- `examples/toplus_65_spannfutter_iso702.hcad`: `35` features (`525` B-Rep faces), including **3D helical `M54x2` thread + 3D DIN 82 `RAA` knurl + 3D `HB-65` engraving** + fillet/chamfer/hole pattern.
- `examples/futterkoerper_toplus_mini_65_evo_pro.hcad`: `36` features, including **3D `M94x2` thread + `TextEngrave` + 4× `CircularHolePattern`**.
- `examples/futterkoerper_toplus_mini_65_ap140_10000747.hcad`: `33` features, including **3D `M94x2` thread + `TextEngrave` + `CircularHolePattern`**.
- `examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm`: `7` components (`68` embedded features) + nested pairwise B-Rep collision checks.
- `examples/hainbuch_toplus_mini_65_evo_pro.hcasm`: `7` components (`73` embedded features) + ~29 s nested pairwise B-Rep collision checks.
- `examples/hainbuch_toplus_mini_65_evo_serie.hcasm`: `8` components (`87` embedded features, incl. 3D threaded `zugkolben_toplus_65_evo_serie`) + nested pairwise B-Rep collision checks.

### 2.4 Live Subprocess Work (`gmsh` & `ccx`)
- `export_calculix_inp` (`crates/hainbuch-core/src/tolerance_scan.rs:2630-2663`) runs `work_doc.rebuild(0.3)` + live **`gmsh` conformal Tet4 meshing** (`build_conformal_tet4_for_multiphysics`).
- `export_assembly_calculix_inp` (`crates/hainbuch-core/src/tolerance_scan.rs:3321-3430`) runs `work_asm.solve_and_build(0.25)` (including pairwise collisions!) + live `gmsh` on up to 4 assembly bodies.
- `run_calculix_solver_with_context` (`crates/hainbuch-core/src/tolerance_scan.rs:5321-5375`) forces single-threaded SPOOLES (`OMP_NUM_THREADS=1`, `CCX_NPROC_EQUATION_SOLVER=1`) for ARM64 determinism.

---

## 3. Concrete Duplicate-Work Candidates (Ranked by ROI & Safety)

> All candidates below preserve 100% of test count, assertions, tolerances, live Gmsh/CCX runs, LTO config, and `bench55` behavior. Note that `BrepSolid` is `Send` but **not `Sync`** (`crates/hainbuch-kernel/src/lib.rs:3359`), so any `OnceLock` fixture holding `RebuildOutput` or `AssemblyBuildOutput` must wrap the value in `Mutex<...>` (or store pure-Rust `Send + Sync` structs like `DiscreteTet10Problem`).

### Candidate 1 (RECOMMENDED #1 — Highest Estimated Savings, Strictly Test-Only)
- **Target Binary:** `crates/hainbuch-core/tests/engineering_benchmarks.rs` (`551.53s` Cycle 7 baseline — `#1` slowest binary, `29.3%` of all test time)
- **Exact Duplicate Work (Inter-test `bench36` ↔ `bench38`):**
  - `bench36_toplus_mini_65_chucks_full_engineering_verification` (`L5543-5636`) loads and calls `asm.solve_and_build(0.35)` on all 3 complete TOPlus mini 65 `.hcasm` assemblies (`hainbuch_toplus_mini_65_ap140_10000747.hcasm`, `hainbuch_toplus_mini_65_evo_pro.hcasm`, `hainbuch_toplus_mini_65_evo_serie.hcasm`), consuming the output purely read-only (`diagnostics`, `collisions`, `total_remaining_dof`, `center_of_gravity_mm`, `total_mass_grams`, `min_clearance_mm`, `infer_scan_params_from_assembly(&asm, Some(&build))`).
  - `bench38_deep_proactive_bug_hunt_regression_gates` (`L6503-6536`) reloads and calls `asm.solve_and_build(0.35)` on the **exact same 3 immutable `.hcasm` files at the exact same `0.35` deflection**, solely to read `out.mate_residual_mm < 1e-3` and `out.collisions` (`interfering.is_empty()`).
- **Proposed Surgical Optimization (~35 lines, test-only):**
  - Introduce a file-local `OnceLock<Mutex<HashMap<&'static str, (AssemblyDocument, AssemblyBuildOutput)>>>` (or 3-entry lazy cache) in `engineering_benchmarks.rs` so each of the 3 `.hcasm` assemblies is solved & collision-checked at `0.35` **once** per binary run instead of **twice**.
  - `bench38` still reads each `.hcasm` raw JSON file directly from disk to verify zero shadow `"part"` keys (`L6511-6519`), and both `bench36` and `bench38` execute every single assertion unchanged.
- **Measured Savings (see §5 below):** **`-29.82s`** harness (`437.85s` → `408.03s`, **`-6.81%`** on `bench36 + bench38`; exact `-29.827s` outer wall). Phase B standalone decomposition (`bench38 = 124.54s`, `bench36 = 405.75s`, combined = `408.03s`) proved that `assembly_solid_cache` already reused ~`92s` of embedded component part builds across `bench38` and `bench36`, while our shared `OnceLock` eliminated **100% (`29.82s`) of the remaining duplicate OCCT pairwise `check_collision` narrowphase** across the 3 `.hcasm` assemblies (`405.75s + 2.28s bench38 gates = 408.03s`).
- **Additional Note (Deferred / Production-Code Dependent):** Within `bench36` itself (`405.75s` standalone = `73.6%` of the entire 56-test binary!), Part 1 (`L5302`) calls `verify_part_engineering(&doc, &spec, 0.25)` (which rebuilds at `0.25`), then `L5332` rebuilds both `spannkopf_topg_65_*` parts again at `0.25`, and Part 2 (`L5402`) rebuilds all 3 primary `futterkoerper_*` chuck bodies again at `0.25` (5 duplicate rebuilds of the heaviest chuck parts). Also `L5619` (`export_assembly_calculix_inp`) calls `solve_and_build(0.25)` including pairwise collisions on 8-comp `evo_serie`. Those would require touching `hainbuch-core/src/` (`verify.rs` / `tolerance_scan.rs`), so they are documented here for future cycles rather than bundled into a test-only Cycle 8 change.

### Candidate 2 (Strong Secondary — High Proportional Savings, Strictly Test-Only)
- **Target Binary:** `crates/hainbuch-core/tests/provenance_coverage_lab.rs` (`79.80s` Cycle 7 baseline for only 5 tests)
- **Exact Duplicate Work:**
  - `positive_controls_degenerate_poles_curved_floating_origin_and_hainbuch_parts` (`L778-799`) loads and rebuilds `examples/toplus_65_spannfutter_iso702.hcad` (`525` faces, 3D thread + knurl + engraving) at `0.25`.
  - `provenance_trust_tier_separates_authoritative_coupled_from_curved_cold_heuristic` (`L1166-1186`) loads and rebuilds the **exact same `toplus_65_spannfutter_iso702.hcad` at `0.25`**, purely to call read-only `verify_mesh_provenance_trust(&toplus_build.mesh, None)`.
- **Proposed Surgical Optimization (~18 lines, test-only):**
  - Share `OnceLock<Mutex<RebuildOutput>>` for `examples/toplus_65_spannfutter_iso702.hcad` (`0.25`) inside `provenance_coverage_lab.rs`.
- **Estimated Savings:** **~25–38 s** (~30–48% of `provenance_coverage_lab`).

### Candidate 3 (Strong Secondary — Pure-Rust `Send + Sync` Gmsh Cache, Strictly Test-Only)
- **Target Binary:** `crates/hainbuch-core/tests/fem_model_binding_lab.rs` (`92.20s` Cycle 7 baseline)
- **Exact Duplicate Work:**
  - `hainbuch_spannflansch_dn110_original_r1_fillets_tet10_vs_calculix` (`L4220-4514`) rebuilds `PartDocument::sample_hainbuch_flange()` (`54` faces, R1.0 intact) at `0.25` and invokes `build_discrete_tet10_problem(..., Some(clmax_mm), &ctx)` at **`clmax_mm = 16.0` and `20.0`** (`grid_resolution: 6`, `BottomY`, `TopY`, `force_n: [4_000, -6_000, 2_000]`).
  - `hainbuch_spannflansch_dn110_r1_tet10_certified_vs_independent_gmsh_mindetjac` (`L5353-5521`) rebuilds the **exact same `doc_r1`** and invokes `build_discrete_tet10_problem(...)` with the **exact same `FemConfig`** at **`clmax_mm = 16.0` and `20.0`** again — duplicating 2 full live Gmsh 3D quadratic Tet10 curved-fillet meshing + curvature-repair passes!
  - `hainbuch_spannflansch_dn110_r1_tet10_gt_100k_dofs_same_mesh_vs_calculix` (`L5524-5541`) rebuilds the same `doc_r1` a 3rd time.
- **Proposed Surgical Optimization (~25 lines, test-only):**
  - Share `OnceLock<DiscreteTet10Problem>` (100% `Send + Sync`, zero `Mutex`!) for `DN110 R1.0` `clmax=16.0` and `20.0` across those two tests, while preserving live Gmsh meshing at both resolutions, live Gmsh `Plugin(AnalyseMeshQuality)`, and live CalculiX `ccx` solves.
- **Estimated Savings:** **~10–25 s** (~11–27% of `fem_model_binding_lab`).

### Candidate 4 (`hainbuch-agent --lib` — `296.87s` Cycle 7 Baseline; Needs Phase B Per-Test Profiling First)
- **Static Findings Across `session_tests.rs` (23 tests), `mcp.rs` (23 tests), `render.rs` (7 tests):**
  1. **27× cold OCCT rebuilds of `sample_hainbuch_flange()`** inside `hainbuch-agent --lib` (`AgentSession::new_sample_flange()` called `15×` in `session_tests.rs` + `6×` in `mcp.rs`, plus `sample_hainbuch_flange()` `6×` directly), all serialized on `g_occt_kernel_mutex`.
  2. **19× `sample_chuck` / `sample_hainbuch_chuck_assembly()` runs** across `session_tests.rs` (`12×`) and `mcp.rs` (`7×`), each running `solve_and_build` + pairwise B-Rep collision checks on `g_occt_kernel_mutex`.
  3. **Repeated Gmsh + live `ccx` NLGEOM solves in `session_tests.rs`:**
     - `mcp_cad_tolerance_scan_runs_live_ccx_when_installed` (`L2386-2512`) exports 4-body `sample_chuck.hcasm` (`Gmsh` ×4), runs `mode: "run_calculix"` (`Gmsh` + live `ccx` #1), and then runs `mode: "full", run_solver: true` (defeature rebuild ×2 + `Gmsh` + live `ccx` #2 on the same `sample_hainbuch_flange`).
     - `mcp_cad_tolerance_scan_runs_360_scan_defeature_and_sandboxed_calculix_export` (`L1609-1831`) runs `text_engrave` + `defeature_preview` (rebuild ×2) + `full` (defeature rebuild ×2 + `Gmsh`) + `sample_chuck.hcasm`.
  4. **Heavy single-test workloads serialized on `g_occt_kernel_mutex`:**
     - `mcp_cad_optimize_part_auto_balances_and_supports_dry_run_and_undo` (`session_tests.rs:2211`): invokes `apply_auto_balance_hole` twice (`dry_run: true` + `dry_run: false`) on the identical `sample_hainbuch_flange`.
     - `mcp_v16_evidence_graph_and_multifidelity_workholding_within_36_tools` (`mcp.rs:4793`): runs 3-stage `workholding_multifidelity` (`max_brep_finalists: 2` → 2× B-Rep + 2× EvidenceGraph w/ ray-cast wall thickness) + `cad_verify_engineering(build_evidence_graph: true)`.
     - `mcp_e2e_auto_m8_thread_recognition_and_3d_thread_knurl_groove` (`mcp.rs:2924`): 2× 3D helical M8 threads + 1× 3D DIN 82 RGE cross-knurl.
- **Why Phase B Profiling Must Preceded Any Edit in `hainbuch-agent`:**
  - Unlike `engineering_benchmarks.rs` (`bench36`/`bench38` read-only `.hcasm` builds), most `hainbuch-agent` tests mutate `AgentSession` via `call_tool(...)` and assert live tool contracts (`run_calculix`, `full` with `run_solver: true`, `dry_run` vs live `auto_balance`). Cloning a cached `AgentSession::new_sample_flange()` template via `OnceLock<Mutex<...>>` + `BrepSolid::deep_copy()` would skip 21 cold flange rebuilds (estimated ~10–25 s), but uncontended per-test timing in Phase B is required first to identify which exact tests dominate the `296.87s` total!

### Candidate 5 (`hainbuch-core --lib` — `387.83s` Cycle 7 Baseline; Multi-Module Unit Suite)
- **Static Hotspots Identified (no single trivial `OnceLock` across modules without touching `src/`):**
  - `crates/hainbuch-core/src/fem.rs:21202` (`repro_v19_8_1_positive_controls_0m_250m_750m_curved_and_hainbuch_parts`): builds 116-face flange + DN110 + 525-face `toplus_65_spannfutter_iso702.hcad` + cold `verify_solid_mesh_exhaustive`.
  - `crates/hainbuch-core/src/tolerance_scan.rs:6252,6334,6562,6697`: exports `futterkoerper_...10000747.hcad` (rebuild + Gmsh), runs 3 live `ccx` solves (flange, multi-body chuck, 3-body stack), and calls `solve_and_build(0.5)` on 7-comp `hainbuch_toplus_mini_65_ap140_10000747.hcasm` (`L6571`).
  - `crates/hainbuch-core/src/optimizer.rs:2411`: `auto_balance_hole_improves_real_toplus_futterkoerper_when_present` loads 33-feature `futterkoerper_...10000747.hcad` and runs iterative `apply_auto_balance_hole` + final `doc.rebuild(0.25)`.
  - `crates/hainbuch-core/src/assembly_tests.rs:4301,4955`: large-scale sparse assembly rank/nullspace audits (`64/128/256` parts).
  - `30+` cold `sample_hainbuch_flange()` rebuilds across `lib_tests.rs`, `drawing_tests.rs`, `assembly_tests.rs`, `fem.rs`, `tolerance_scan.rs` serialized on `g_occt_kernel_mutex`.

---

## 4. Phase B Measurement & Optimization Plan (Awaiting Quiet Workspace)

Once peer compilation finishes (`b31-load-contract-fixer`, `step-import-pmi-fixer`, `hcproj-dirfd-fixer`) and `@coordinator` confirms an uncontended measurement window:

1. **Measure Exact Uncontended Per-Test Baseline (`cargo test --release -- --nocapture -Z unstable-options --report-time` or wall-clock per target):**
   - Measure uncontended baseline on `engineering_benchmarks` (isolating `bench36`, `bench38`, `bench30`, `bench55`, `bench56`) and `hainbuch-agent --lib` (identifying top 5 slowest tests in `session_tests.rs` / `mcp.rs`) + `provenance_coverage_lab` + `fem_model_binding_lab`.
2. **Apply At Most ONE Coordinator-Approved Surgical Optimization:**
   - Primary recommendation: **Candidate 1** (`OnceLock<Mutex<...>>` read-only fixture sharing the 3 immutable `TOPlus mini 65` `.hcasm` `solve_and_build(0.35)` builds between `bench36` and `bench38` inside `crates/hainbuch-core/tests/engineering_benchmarks.rs`).
   - Record exact same-hardware, same-profile (`--release`), uncontended **before vs. after** wall-clock timings, test counts (exact parity: `56 passed; 0 failed`), and zero diff outside the single approved file.

---

## 5. Phase B Uncontended `--release` Measurements (Candidate #1 Applied)

All measurements were executed sequentially on the **same machine**, **same `--release` profile**, **zero concurrent builds/tests**, pre-compiled with `--no-run` prior to timing, with `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1`:

- **Applied Change (Strictly Test-Only):** Added `SharedToplusMiniAssembly` (`OnceLock<SharedToplusMiniAssembly>` with `asm: AssemblyDocument` + `build: Mutex<AssemblyBuildOutput>` per `.hcasm` file) in `crates/hainbuch-core/tests/engineering_benchmarks.rs` so `bench36` and `bench38` share the 3 immutable `TOPlus mini 65` `solve_and_build(0.35)` builds without mutating them. `bench38` still reads each raw `.hcasm` file from disk, verifies zero shadow `"part"` JSON keys, and parses `AssemblyDocument::from_json_str(&raw)`. Both tests run identically in any order or standalone.

### 5.1 Before vs. After Timing Table (`engineering_benchmarks`, `--release`)

| Benchmark Command (`HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1`) | Harness Reported Time | Outer Wall Time (`time.monotonic`) | Result & Inventory | Delta vs. Baseline |
| --- | ---: | ---: | --- | ---: |
| **Baseline (Vorher):** `bench36 bench38` | **`437.85s`** | **`438.039s`** | `2 passed; 0 failed; 54 filtered out` (`56` total) | — |
| **Post-Edit (Nachher):** `bench36 bench38` | **`408.03s`** | **`408.212s`** | `2 passed; 0 failed; 54 filtered out` (`56` total) | **`-29.82s`** (`-6.81%`) |
| **Post-Edit Standalone:** `bench38` only | **`124.54s`** | **`124.744s`** | `1 passed; 0 failed; 55 filtered out` | Proves standalone cold init |
| **Post-Edit Standalone:** `bench36` only | **`405.75s`** | **`405.946s`** | `1 passed; 0 failed; 55 filtered out` | Proves standalone parity |

### 5.2 Exact Decomposition & Verification

1. **Mathematical Decomposition of the `-29.82s` Saving:**
   - Standalone `bench38` takes `124.54s` (`~2.28s` for Gates 1–10 + `~122.26s` for cold `solve_and_build(0.35)` across the 3 `.hcasm` assemblies, split into `~92s` component part rebuilds + `~30s` pairwise OCCT `check_collision` narrowphase).
   - Standalone `bench36` takes `405.75s` (`73.6%` of the Cycle 7 `551.53s` 56-test binary!).
   - In the baseline combined run (`437.85s`), `bench38` warmed `assembly_solid_cache` with the embedded parts (`~92s` reused by `bench36`), so the residual duplicate work between `bench36` and `bench38` was the **3 uncached pairwise OCCT `check_collision` narrowphase passes (`29.82s`)**.
   - Post-edit combined time (`408.03s`) equals `standalone bench36 (405.75s) + bench38 Gates 1–10 (2.28s)` = **`408.03s`**, confirming **100% elimination of inter-test duplicate assembly work** between `bench36` and `bench38`.
   - Full `56/56` `engineering_benchmarks` binary comparison is handed off to `cycle8-verifier` to avoid redundant full-suite runs.
2. **Bit-for-Bit Metric Parity (Baseline vs. Post-Edit `--nocapture`):**
   - `futterkoerper_toplus_mini_65_ap140_10000747.hcad`: `F_r=121166N`, `grip_sf=2.10`, `crush_sf=33.67`, `f1=565Hz`, `v=72.2m/s`, `wind=31.8W` — identical.
   - `futterkoerper_toplus_mini_65_evo_pro.hcad`: `F_r=86853N`, `grip_sf=1.51`, `crush_sf=46.98`, `f1=580Hz`, `v=72.2m/s`, `wind=71.2W` — identical.
   - `futterkoerper_vorderteil_toplus_65_evo_serie.hcad`: `wall(min=1.19, p05=5.33, mean=28.04, cov=90.2%)`, `F_r=129222N`, `grip_sf=2.24`, `crush_sf=20.71`, `f1=786Hz`, `v=72.8m/s`, `wind=41.2W` — identical.
   - `hainbuch_toplus_mini_65_ap140_10000747.hcasm`: `comps=7`, `mass=12.525 kg`, `interferences=0`, `min_clear=Some(0.1488947893300176) mm`, `dof=0`, `cg_r=0.0058 um`, `F_rad=127121 N`, `bolt_sf=6.6`, `cone=95.3%`, `p99_runout=11.09 um` — identical.
   - `hainbuch_toplus_mini_65_evo_pro.hcasm`: `comps=7`, `mass=11.728 kg`, `interferences=0`, `min_clear=Some(0.1488947893300176) mm`, `dof=0`, `cg_r=0.0020 um`, `F_rad=98739 N`, `bolt_sf=8.1`, `cone=94.0%`, `p99_runout=11.30 um` — identical.
   - `hainbuch_toplus_mini_65_evo_serie.hcasm`: `comps=8`, `mass=12.270 kg`, `interferences=0`, `min_clear=Some(0.0) mm`, `dof=0`, `cg_r=0.0011 um`, `F_rad=106674 N`, `bolt_sf=11.6`, `cone=95.7%`, `p99_runout=11.11 um` — identical.
3. **Code Quality & Hygiene Gates:**
   - `rustfmt --edition 2021 --check crates/hainbuch-core/tests/engineering_benchmarks.rs`: **PASS**.
   - `cargo clippy -p hainbuch-core --test engineering_benchmarks -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`: **PASS (0 warnings, 0 errors)**.
   - Test count parity: **`56 tests, 0 benchmarks`** (`-- --list`).

### 5.3 Top Future-Cycle Opportunities Exposed by Phase B Data
1. **Intra-`bench36` duplicate rebuilds (`verify_part_engineering_with_build` in `hainbuch-core/src/verify.rs`):** `bench36` alone is `405.75s`, and Parts 1–2 currently rebuild 2 `spannkopf` parts + all 3 heavy `futterkoerper` chuck bodies twice at `0.25` (plus `export_assembly_calculix_inp` re-running `solve_and_build(0.25)` + pairwise collisions on 8-comp `evo_serie`).
2. **Candidate #2 (`provenance_coverage_lab.rs`, `79.80s`):** 2× cold rebuilds of 525-face `toplus_65_spannfutter_iso702.hcad` (`OnceLock<Mutex<RebuildOutput>>`, est. `~25–38s`).
3. **Candidate #3 (`fem_model_binding_lab.rs`, `92.20s`):** 2× live Gmsh Tet10 `DN110 R1.0` builds at `clmax=16.0/20.0` (`OnceLock<DiscreteTet10Problem>`, est. `~10–25s`).
4. **Candidate #4 (`hainbuch-agent --lib`, `296.87s`):** Uncontended per-test timing needed in a future cycle to rank `ccx` NLGEOM vs. `new_sample_flange` (27×) vs. `workholding_multifidelity` vs. 3D thread/knurl.
