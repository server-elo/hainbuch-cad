# Cross-Platform CI & Build Verification Status

> **Branch:** `fix/v19-11-physics-mesh-and-large-assembly` (based on `3743a17`; isolated worktree — no merge to `main`, no tag/release)
> **Hosted GitHub CI Reality:** Live `gh api` query confirms **`0` observed check-runs** for baseline commit `3743a17`, and no hosted workflow has executed on `fix/v19-11-physics-mesh-and-large-assembly` yet. No hosted Linux (`ubuntu-latest`), hosted macOS (`macos-15`), or hosted Windows (`windows-latest`) CI pass is claimed without runner evidence.
> **Scope:** Integrated Cycle 5 (`v19.11`) verification across Multi-Physics FEM Integrity & Evidence Binding (Schema v3 for Thermal, Thermo-Mechanical, Modal, and Linear Buckling, with explicit fail-closed `ExploratoryNotReleaseBound` classification for Elastoplastic, NLGEOM, and N-Body Contact), Cold External Provenance Hardening & Release-Grade Trust-Tier Separation (`MeshProvenanceTrust::AuthoritativeCoupled` vs. `ColdExternalHeuristic`), Controlled Tet10 High-Order Meshing on Un-Defeatured DN110 `R1.0` Fillets (`inv_lin=0, inv_gp=0, inv_corner=0`, live `ccx_2.23` `C3D10` cross-check), and Large Assembly `> 64`-Mate Order-Invariant $\ker(J^T)$ Rank Diagnostics & O(1) Versioned 2,000-Component Picking Sync — plus retained `3743a17` mandatory live-CalculiX (`HAINBUCH_REQUIRE_CCX=1`) CI/test hardening — without weakening any CI gate or test threshold.
> **Explicit Non-Scope:** Independent graphics PR #11 is completely untouched. Zero unmeasured competitor claims; zero unproven industrial, cross-platform, or commercial release promises.

---

## 1. Cycle 5 Scope (`3743a17` -> `fix/v19-11-physics-mesh-and-large-assembly`) & Retained Baseline CI Hardening

### 1.1 Cycle 5 (`v19.11`) Verified Deliverables

| Priority | Area | Summary of Verified Changes & Local Proof |
|---|---|---|
| **Priority 1** | **Multi-Physics FEM Integrity & Evidence Binding (Schema v3)** | Added `MultiPhysicsIntegrityCertificate` (Schema v3), `MultiPhysicsReleaseClassification`, fail-closed snapshot/document binding, and Evidence Graph gating for Thermal, Thermo-Mechanical, Modal, and Linear Buckling across `hainbuch-core`, `hainbuch-agent` (preserving exact 36 MCP tools), and `hainbuch-app`; explicitly classified Elastoplastic, NLGEOM, and N-Body Contact as `ExploratoryNotReleaseBound` (`release_grade: false`, blocked on release policy with `MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND`). Verified analytically and against live CalculiX `ccx_2.23` in `crates/hainbuch-core/tests/multiphysics_binding_lab.rs` (`3/3` pass). |
| **Priority 2A** | **Controlled Tet10 Meshing on Original Un-Defeatured DN110 (`R1.0` Fillets)** | Added Netgen-free Gmsh high-order optimization (`Mesh.Optimize = 1; Mesh.HighOrderOptimize = 2`), bounded deterministic retry ladder, strict linear + 4-GP + 4-corner Jacobian audit (`audit_tet10_mesh`), and `TET10_INVERTED_ELEMENTS_REJECTED` diagnostics. Verified `inv_lin=0, inv_gp=0, inv_corner=0` on original un-defeatured DN110 `R1.0` (`clmax = 16.0 mm` & `20.0 mm`) against live `gmsh 4.15.2-git` + `ccx_2.23` `C3D10` (`max_nodal_diff <= 7.93e-9 mm`, `0.00028%`) in `crates/hainbuch-core/tests/fem_model_binding_lab.rs` (`18/18` pass). |
| **Priority 2B** | **Cold External Provenance Hardening & Trust-Tier Separation** | Hardened `verify_mesh_against_brep_exhaustive` in `crates/hainbuch-kernel/cpp/occt_bridge.cpp` with exact 2D Sutherland-Hodgman overlap detection and planar boundary half-edge chain + area conservation checks, and introduced `MeshProvenanceTrust` (`AuthoritativeCoupled` vs. `ColdExternalHeuristic`) with fail-closed `FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE` release gating across structural and multi-physics Evidence nodes. Verified in `crates/hainbuch-core/tests/provenance_coverage_lab.rs` (`5/5` pass) and `fem_model_binding_lab.rs` E2E tests. |
| **Priority 3** | **Large Assemblies (`> 64` Mates Order-Invariant $\ker(J^T)$ & 2,000-Component O(1) Picking Sync)** | Replaced sequential QR classification for `> 64`-mate clusters with single-factorization orthonormal $\ker(J^T)$ extraction in `crates/hainbuch-core/src/assembly.rs` (100% permutation-invariant at 64/68/128/256 single-cluster, 4x72=288 multi-cluster, and 96+16 closed loop + branch) and added O(1) versioned `AssemblyBvhSceneVersion` sync + O(K log N) incremental dirty-component TLAS refit + bounded undo/redo & subassembly reparenting in `crates/hainbuch-app`. Verified in `assembly_tests.rs` and `assembly_bvh_lab.rs`. |
| **Task 4** | **Separate Isolated Nightly Fuzz Execution** | Executed `qlab_nightly_1000_boolean_and_undo_redo_fuzz` (`#[ignore]`) in isolation in `--release` mode after the full workspace gate with zero threshold changes (see §2). |

### 1.2 Inherited CI & Live-CalculiX Baseline Hardening on `3743a17` (Retained Intact)

- **Mandatory Live-CalculiX (`HAINBUCH_REQUIRE_CCX=1`) on Linux & Windows CI:** `.github/workflows/ci.yml` (`test`) and `.github/workflows/build-windows.yml` (`release-gate`) verify `ccx` presence and version (`-v` banner check handling CalculiX exit `201`), export `HAINBUCH_CCX_BIN`, and enforce both `HAINBUCH_REQUIRE_GMSH=1` and `HAINBUCH_REQUIRE_CCX=1` with fail-closed test helpers (`resolve_calculix_for_test` in `crates/hainbuch-core/src/tolerance_scan.rs`) and Windows `.exe`/`.cmd`/`.bat` discovery.
- **Explicit Honest Optional macOS CI Fallback (`HAINBUCH_REQUIRE_CCX=0`):** Hosted `macos-15` runners explicitly run `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=0` (because `costerwi/calculix/calculix-ccx` publishes `"bottle": false`) and report optional skip status via `::notice::` and `$GITHUB_STEP_SUMMARY`.
- **3-Phase Split & Packaging Guards:** Parallel `lint` (45 min), `test` (60 min, `--release --no-fail-fast`), and `build-release` (60 min, untouched ThinLTO profile); explicit Linux `libocct-ocaf-dev`; MSVC `/bigobj`, fail-fast `winresource`, Windows `WIN_OS_DLLS` allowlist, and strict 4-job / 6-asset release gate.

---

## 2. Locally Executed Verification (macOS ARM64 Host Only)

All checks below were **actually executed on this local macOS ARM64 developer host** against `fix/v19-11-physics-mesh-and-large-assembly`. Because local macOS has Homebrew `ccx_2.23` (`/opt/homebrew/bin/ccx_2.23`) installed alongside `gmsh 4.15.2`, **all local live verification runs enforce BOTH `HAINBUCH_REQUIRE_GMSH=1` AND `HAINBUCH_REQUIRE_CCX=1`** (unlike hosted `macos-15` CI runners where `costerwi/calculix/calculix-ccx` has no prebuilt bottle).

### Verified Local Host Toolchain & External Solvers

| Component | Measured Local Version / Path | Status |
|---|---|---|
| **Rust / Cargo** | `rustc 1.100.1 (20ddd0171 2026-11-25)` / `cargo 1.100.1 (3acc79c0c 2026-11-05)` (Homebrew) | Live & verified |
| **OpenCASCADE (OCCT)** | Homebrew `opencascade 7.9.3_1` | Live & verified |
| **Gmsh** | Homebrew `gmsh 4.15.2` (`/opt/homebrew/bin/gmsh`, `4.15.2-git`) | Live & verified |
| **CalculiX** | Homebrew `ccx_2.23` (`/opt/homebrew/bin/ccx_2.23`, `This is Version 2.23`, `ccx_2.23 -v` exits `201`; `costerwi/calculix/calculix-ccx` bottle: `false`) | Live & verified |

### Executed Local Checks (`fix/v19-11-physics-mesh-and-large-assembly`)

| Check | Exact Command | Measured Result |
|---|---|---|
| **Workspace Rust Formatting (`cargo fmt`)** | `cargo fmt --all -- --check` | **PASS** (exit `0` across all 6 workspace crates) |
| **Workspace Strict Clippy (`--all-targets`)** | `cargo clippy --workspace --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS** (exit `0` in `15.17s`; `0` warnings, `0` errors across all 6 workspace crates and all lib/bin/test targets) |
| **Dependency Lockfile Isolation** | `git diff 3743a17 -- Cargo.lock` | **PASS** (`0` bytes diff; zero new or modified dependencies) |
| **Full Integrated Workspace `--release` Test Suite (Mandatory Gmsh + Live CalculiX)** | `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release --workspace --no-fail-fast` | **PASS** (**`930 passed; 0 failed; 1 ignored`** — only `#[ignore]` `qlab_nightly_1000_boolean_and_undo_redo_fuzz`; **`0` `[SKIPPED_OPTIONAL_CCX]` skips**; wall time **`2039.05s` (`33m 59s`)** incl. `3m 07s` `--release` ThinLTO build; test binary sum **`1838.57s`**; `engineering_benchmarks` incl. `bench55` passed **`56/56`** under full workspace parallelism with zero contention retries required) |
| **Separate Isolated Nightly Fuzz Test (Task 4, Untouched Thresholds)** | `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release -p hainbuch-core --test cad_quality_lab -- --ignored --nocapture qlab_nightly_1000_boolean_and_undo_redo_fuzz` | **PASS** (**`1 passed; 0 failed; 0 ignored; 6 filtered out`**; test runtime **`36.10s`**, wall time **`47.54s`** incl. `10.91s` release re-link; executed 1,000 deterministic LCG `0x5EED_1770_CAFE_BABE` `RefPlane`/undo/redo/truncate mutations on `sample_hainbuch_flange()` with 100 incremental B-Rep topology audits, `valid_rebuilds >= 95`, zero invalid B-Reps, zero threshold changes) |
| **Documentation Consistency Guard (Post-Edit)** | `cargo test --release -p hainbuch-agent --test docs_consistency` | **PASS** (**`2 passed; 0 failed; 0 ignored`**; verified after updating this document) |

### Final Integrated macOS ARM64 `--release` Per-Crate Test Breakdown (`HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1`)

| Crate | Targets Executed | Passed | Failed | Ignored | Test Runtime |
|---|---|---:|---:|---:|---:|
| **`hainbuch-agent`** | `lib` (53), `hainbuch-cli` (4), `hainbuch-mcp` (4), `docs_consistency` (2), `golden_render` (1), doc-tests (0) | **64** | 0 | 0 | `348.37s` |
| **`hainbuch-app`** | `hainbuch-cad` bin (171) | **171** | 0 | 0 | `177.63s` |
| **`hainbuch-core`** | `lib` (319), `cad_quality_lab` (6 / 1 ignored), `engineering_benchmarks` (56), `fem_model_binding_lab` (18), `geometry_regression_corpus` (13), `hcproj_safety_lab` (13), `independent_validation_lab` (28), `industrial_cad_lab` (10), `multiphysics_binding_lab` (3), `property_step_and_perf` (3), `proptest_core` (4), `provenance_coverage_lab` (5), `tnp_edit_sequences` (18), doc-tests (0) | **496** | 0 | 1 | `1214.89s` |
| **`hainbuch-kernel`** | `lib` (88), doc-tests (0) | **88** | 0 | 0 | `63.10s` |
| **`hainbuch-sketch`** | `lib` (63), `property_solver` (3), `proptest_constraints` (3), doc-tests (0) | **69** | 0 | 0 | `0.02s` |
| **`hainbuch-web`** | `hainbuch-web` bin (42, incl. live Node.js runtime precision & occlusion verification) | **42** | 0 | 0 | `34.56s` |
| **Workspace Total** | **24 test binaries + 4 doc-test targets (`0` optional CCX skips)** | **930** | **0** | **1** | **`1838.57s`** *(wall: `2039.05s`)* |

> **Separate Isolated Nightly Fuzz Note:** Running `qlab_nightly_1000_boolean_and_undo_redo_fuzz` separately in `--release` mode passed (`1/1` in `36.10s`, wall `47.54s`), bringing combined regular + isolated nightly local execution to `931` passed / `0` failed. Note honestly that `cad_quality_lab.rs`'s existing `qlab_nightly_1000_boolean_and_undo_redo_fuzz` exercises 1,000 deterministic `RefPlane` datum additions, undo/redo, feature truncations, and incremental B-Rep topology audits on `sample_hainbuch_flange()` rather than randomized arbitrary 3D boolean kernel fuzzing.

---

## 3. Hosted GitHub Actions Cross-Platform Matrix (`0` Observed Check-Runs on `3743a17`)

> **Honesty Notice:** Live `gh api` query confirms **`0` observed check-runs** for baseline commit `3743a17`, and no hosted GitHub Actions workflow has completed on Linux `ubuntu-latest`, hosted macOS `macos-15`, or Windows `windows-latest` runners for `fix/v19-11-physics-mesh-and-large-assembly`. Every row below describes **workflow YAML configuration awaiting hosted GitHub Actions execution** and MUST NOT be reported as a hosted CI pass until runner logs confirm passage.

| Target Runner | Workflow / Job | Solver Gate Policy | Configured Commands & Gates | Current Hosted Runner Status |
|---|---|---|---|---|
| **Linux x86_64** (`ubuntu-latest`) | `ci.yml` / `lint` | Static Compile & Lint | `apt-get` OCCT (`+ libocct-ocaf-dev`) + GTK3; `cargo fmt --check`; `cargo check --workspace --all-targets`; strict `cargo clippy --workspace --all-targets`; `docs_consistency`; C++17 ASan+UBSan cancellation harness | **Configured in YAML — `0` hosted check-runs observed on `3743a17`; awaiting runner execution** |
| **Linux x86_64** (`ubuntu-latest`) | `ci.yml` / `test` | **Mandatory Gmsh (`=1`) + Mandatory Live CalculiX (`=1`)** | `apt-get` OCCT (`+ libocct-ocaf-dev`) + `gmsh` + `calculix-ccx`; fail-closed `which ccx` + `-v` version check + `HAINBUCH_CCX_BIN`; `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release --workspace --no-fail-fast` (`timeout-minutes: 60`) | **Configured in YAML — `0` hosted check-runs observed on `3743a17`; awaiting runner execution** |
| **Linux x86_64** (`ubuntu-latest`) | `ci.yml` / `build-release` | Production LTO Build | `cargo build --release -p hainbuch-app -p hainbuch-agent -p hainbuch-web` (`timeout-minutes: 60`) | **Configured in YAML — `0` hosted check-runs observed on `3743a17`; awaiting runner execution** |
| **Windows x64 MSVC** (`windows-latest`) | `ci.yml` / `lint` | Static Compile & Lint | `conda-forge` `occt` + `tbb-devel`; MSVC `/bigobj` + fail-fast `winresource`; `cargo check --workspace --all-targets`; strict `cargo clippy --workspace --all-targets` (`timeout-minutes: 45`) | **Configured in YAML — `0` hosted check-runs observed on `3743a17`; awaiting runner execution** |
| **Windows x64 MSVC** (`windows-latest`) | `ci.yml` / `test` | **Mandatory Gmsh (`=1`) + Mandatory Live CalculiX (`=1`)** | `conda-forge` `occt` + `tbb-devel` + `gmsh` + `calculix`; fail-closed `ccx.exe`/`ccx*.exe`/`.cmd`/`.bat` discovery + `-v` version check + `HAINBUCH_CCX_BIN`; `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release --workspace --no-fail-fast` (`timeout-minutes: 60`) | **Configured in YAML — `0` hosted check-runs observed on `3743a17`; awaiting runner execution** |
| **Windows x64 MSVC** (`windows-latest`) | `ci.yml` / `build-release` | Production LTO Build | `cargo build --release -p hainbuch-app -p hainbuch-agent -p hainbuch-web` (`timeout-minutes: 60`) | **Configured in YAML — `0` hosted check-runs observed on `3743a17`; awaiting runner execution** |
| **macOS ARM64** (`macos-15`) | `ci.yml` / `lint` | Static Compile & Lint | Cached Homebrew `opencascade`; `cargo check --workspace --all-targets`; strict `cargo clippy --workspace --all-targets` (`timeout-minutes: 45`) | **Configured in YAML — `0` hosted check-runs observed on `3743a17`; awaiting runner execution** *(local macOS ARM64 Clippy verified in §2)* |
| **macOS ARM64** (`macos-15`) | `ci.yml` / `test` | **Mandatory Gmsh (`=1`) + Explicit Honest Optional CalculiX (`=0`)** | Cached Homebrew `opencascade gmsh`; `Report Optional macOS CalculiX Fallback Status` (`::notice::` + `$GITHUB_STEP_SUMMARY` noting `costerwi/calculix/calculix-ccx` lacks a macOS bottle); `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=0 cargo test --release --workspace --no-fail-fast` (`timeout-minutes: 60`) | **Configured in YAML — `0` hosted check-runs observed on `3743a17`; awaiting runner execution** *(local macOS ARM64 verified with BOTH `HAINBUCH_REQUIRE_GMSH=1` AND `HAINBUCH_REQUIRE_CCX=1` against live `ccx_2.23` in §2)* |
| **macOS ARM64** (`macos-15`) | `ci.yml` / `build-release` | Production LTO Build | `cargo build --release -p hainbuch-app -p hainbuch-agent -p hainbuch-web` (`timeout-minutes: 60`) | **Configured in YAML — `0` hosted check-runs observed on `3743a17`; awaiting runner execution** |
| **All 3 OSes** (Tagged `v*`) | `build-windows.yml` | **Release Gate (`HAINBUCH_REQUIRE_GMSH=1` + `HAINBUCH_REQUIRE_CCX=1` on Linux) & Packaging** | `release-gate` (Linux `which ccx` + `-v` check + `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1` incl. `tolerance_scan::tests::calculix_` & `bench30_`), `build-windows`, `build-macos` (bottle-only CalculiX guard), `build-linux`, `release` (fail-closed on all 4 jobs & 6 assets) | **Configured in YAML — `0` hosted check-runs observed on `3743a17`; awaiting runner execution** |

---

## 4. Explicit Boundaries & Remaining Cross-Platform / Physics Follow-Ups

1. **Independent Graphics PR #11:** Untouched; zero files belonging to PR #11 were modified.
2. **No Unmeasured Competitor Claims or Unproven Release Promises:** No external commercial CAD/FEA tools were executed or compared, no physical lab/specimen calibration (`PhysicallyValidated`) is claimed without a calibrated Pillar-3 certificate, and no hosted Linux/macOS/Windows CI green status is claimed until GitHub Actions runner logs exist for the pushed commit.
3. **Exploratory Nonlinear/Contact Solvers Explicitly Excluded from Release-Grade Binding:** Elastoplastic, NLGEOM, and N-Body Contact remain `ExploratoryNotReleaseBound` (`release_grade: false`) and are fail-closed blocked from release Evidence policies (`MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND`). Cold external meshes without authoritative coupled SHA-256 provenance are tagged `ColdExternalHeuristic` and fail-closed blocked from release policies (`FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE`).
4. **macOS Hosted Runner vs. Local Developer macOS CalculiX Policy:** Because `costerwi/calculix/calculix-ccx` currently publishes `"bottle": false` (source-only Fortran build), hosted `macos-15` CI runners explicitly run with `HAINBUCH_REQUIRE_CCX=0` and report the skip in both job logs and `$GITHUB_STEP_SUMMARY` rather than conflating optional fallback with a mandatory live-CCX pass. Mandatory `HAINBUCH_REQUIRE_CCX=1` live-CalculiX verification is enforced on Linux (`ubuntu-latest`) and Windows (`windows-latest`) CI runners, and locally on developer macOS hosts with `ccx_2.23` installed.
5. **Remaining Non-CI Windows Runtime Follow-Ups (Outside This Slice's Ownership):** Windows `CREATE_NO_WINDOW` (`0x08000000`) on GUI subprocess spawns, verifying `output.status.success()` in `find_gmsh_binary`, and porting `#[cfg(unix)]`-only symlink-escape/process-kill tests to Windows remain tracked separately.
