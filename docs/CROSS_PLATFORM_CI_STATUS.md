# Cross-Platform CI & Build Verification Status

> **Branch:** `fix/v19-9-assembly-ux-worker-ci` (based on `cff72d3`; isolated worktree — no merge to `main`, no tag/release)
> **Scope:** Hardening `.github/workflows/ci.yml`, `.github/workflows/build-windows.yml`, `crates/hainbuch-kernel/build.rs`, `crates/hainbuch-app/build.rs`, and `crates/hainbuch-app/Cargo.toml` without weakening any CI gate or test threshold.
> **Explicit Non-Scope:** Independent graphics PR #11 is completely untouched. No commercial CAD tools were executed or benchmarked (zero unmeasured competitor claims).

---

## 1. Root Causes Fixed in CI Workflows & Build Scripts

| Area | Root Cause on `cff72d3` | Fix Applied |
|---|---|---|
| **`ci.yml` macOS Timeouts & Monolithic Job** | Single 55-minute `build` job ran uncached `brew install opencascade gmsh` (without `HOMEBREW_NO_AUTO_UPDATE=1` / `HOMEBREW_NO_INSTALL_CLEANUP=1`), full unoptimized `opt-level=0` debug `cargo test --workspace` (including 2k-assembly & FEM benchmarks), AND full serial `codegen-units=1` + ThinLTO `cargo build --release` sequentially. | Split into 3 parallel, explicitly bounded jobs (`lint` 45 min, `test` 60 min, `build-release` 60 min); set `HOMEBREW_NO_AUTO_UPDATE=1`, `HOMEBREW_NO_INSTALL_CLEANUP=1`, `HOMEBREW_NO_INSTALLED_DEPENDENTS_CHECK=1`; added `actions/cache@v5` for `~/Library/Caches/Homebrew`; run 100% workspace tests in `--release --no-fail-fast` (`HAINBUCH_REQUIRE_GMSH=1`, enforcing strict `1.0×` release benchmark budgets) with `CARGO_PROFILE_RELEASE_LTO=off`, `CARGO_PROFILE_RELEASE_CODEGEN_UNITS=16`, `CARGO_PROFILE_RELEASE_STRIP=none`; kept untouched production LTO profile in dedicated `build-release` job. |
| **`ci.yml` Ubuntu-Only Clippy Blind Spot** | Strict `cargo clippy --workspace --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` ran only on `ubuntu-latest`, allowing macOS/Windows `#[cfg(...)]` warnings or compile errors to slip through. | Promoted `lint` to a full `[ubuntu-latest, macos-15, windows-latest]` matrix running `cargo check --workspace --all-targets` and the full strict `cargo clippy` gate on all three OSes, clearly separated from runtime test execution (`test`) and release binary compilation (`build-release`). |
| **Linux Implicit `libocct-ocaf-dev`** | Linux `apt-get install` steps in `ci.yml` and `build-windows.yml` relied on transitive installation of OCAF/XDE headers/libs even though `crates/hainbuch-kernel/build.rs` hard-requires `STEPCAFControl_Writer.hxx` and `TKXCAF`/`TKCAF`/`TKLCAF`/`TKCDF`. | Explicitly added `libocct-ocaf-dev` to every Linux `apt-get install` step in `.github/workflows/ci.yml` (`lint`, `test`, `build-release`) and `.github/workflows/build-windows.yml` (`release-gate`, `build-linux`). |
| **`build-windows.yml` `build-macos` Timeout & Cancelled-Job Masking** | `build-macos` ran `brew install costerwi/calculix/calculix-ccx` without bottle checking (`"bottle": false` on `costerwi/calculix/calculix-ccx`), triggering a 45–60 min Fortran/CalculiX source build that timed out the 60-min runner; `release` masked `needs.build-macos.result == 'cancelled'` and published releases missing `Hainbuch-CAD-macOS-arm64.dmg` while referencing a non-existent `./build-macos.sh`. | Added `HOMEBREW_NO_AUTO_UPDATE=1`, `HOMEBREW_NO_INSTALL_CLEANUP=1`, `HOMEBREW_NO_INSTALLED_DEPENDENTS_CHECK=1`, and Homebrew cache to `build-macos`; isolated CalculiX into a bounded (`timeout-minutes: 5`, `continue-on-error: true`), bottle-only check (`brew info --json=v2` + `brew install --force-bottle`); changed `release` `if:` to strictly require `success` from all 4 jobs (`release-gate`, `build-windows`, `build-macos`, `build-linux`) and fail hard if any of the 6 expected release assets is missing. |
| **Windows `WIN_OS_DLLS` Allowlist** | Strict packaging verifier in `build-windows.yml` omitted several standard built-in Windows 10/11 OS DLLs (`DXCORE`, `SHFOLDER`, `WINMMBASE`). | Added `DXCORE`, `SHFOLDER`, and `WINMMBASE` with inline documentation while intentionally retaining an explicit OS allowlist (not a `System32` glob) so runner-only DLLs cannot leak past packaging verification. |
| **Windows MSVC Build-Script & Cargo Drift** | `crates/hainbuch-kernel/build.rs` compiled the 15,174-line `occt_bridge.cpp` translation unit under MSVC without `/bigobj` (risking fatal COFF section overflow `C1128` in debug/test builds); `crates/hainbuch-app/build.rs` silently discarded `winresource::compile()` errors via `let _ = res.compile()` and called `.to_str().unwrap()`; `crates/hainbuch-app/Cargo.toml` duplicated `eframe = { version = "0.31", ... }` on Linux instead of inheriting workspace config. | Added `if build.get_compiler().is_like_msvc() { build.flag("/bigobj"); }` in `crates/hainbuch-kernel/build.rs`; replaced `let _ = res.compile()` and `.unwrap()` in `crates/hainbuch-app/build.rs` with zero-panic `eprintln!` + `std::process::exit(1)`; aligned Linux `eframe` dependency in `crates/hainbuch-app/Cargo.toml` to `eframe = { workspace = true, features = ["x11", "wayland"] }` with zero `Cargo.lock` drift. |

---

## 2. Locally Executed Verification (macOS ARM64 Host Only)

All checks in this table were **actually executed on this local macOS ARM64 machine** against the modified files on `fix/v19-9-assembly-ux-worker-ci`.

### Verified Local Host Toolchain & External Solvers

| Component | Measured Local Version / Path | Status |
|---|---|---|
| **Rust / Cargo** | `rustc 1.100.1` / `cargo 1.100.1` (Homebrew) | Live & verified |
| **OpenCASCADE (OCCT)** | Homebrew `opencascade 7.9.3_1` (dynamic `.dylib` linking) | Live & verified |
| **Gmsh** | Homebrew `gmsh 4.15.2` (`/opt/homebrew/bin/gmsh`, `4.15.2-git`) | Live & verified |
| **CalculiX** | Homebrew `ccx_2.23` (`/opt/homebrew/bin/ccx_2.23`, `Version 2.23`; `brew info --json=v2 costerwi/calculix/calculix-ccx` confirmed `"bottle": false`) | Live & verified |

### Executed Local Checks

| Check | Exact Command | Measured Result |
|---|---|---|
| **Workflow YAML & Embedded Python AST** | Python `yaml.safe_load` + structural invariant checks + `ast.parse` on embedded Python blocks in `.github/workflows/ci.yml` and `.github/workflows/build-windows.yml` | **PASS** (both workflows valid YAML; all invariants & embedded Python ASTs clean) |
| **Homebrew Bottle-Check Logic** | Local `brew info --json=v2` probe on `opencascade` and `costerwi/calculix/calculix-ccx` | **PASS** (`opencascade -> yes`, `costerwi/calculix/calculix-ccx -> no`) |
| **`eframe` Workspace Alignment & Lockfile Purity** | `cargo metadata --format-version 1 --no-deps` + `git diff --stat Cargo.lock` | **PASS** (default features `['default_fonts', 'wgpu', 'persistence', 'accesskit']`; Linux target adds `['x11', 'wayland']`; `default_features = false`; **0 bytes** `Cargo.lock` drift) |
| **Rust Formatting (`rustfmt`)** | `cargo fmt --all -- --check` and `rustfmt --check crates/hainbuch-kernel/build.rs crates/hainbuch-app/build.rs` | **PASS** (exit 0) |
| **Workspace Compile Check (macOS ARM64)** | `cargo check --workspace --all-targets` | **PASS** (exit 0; compiled `hainbuch-kernel` and `hainbuch-app` build scripts + all 6 crates) |
| **Strict Workspace Clippy (macOS ARM64)** | `cargo clippy --workspace --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS** (exit 0; 0 warnings, 0 errors across all 6 crates and `build.rs` scripts) |
| **Native OCCT Kernel Release Tests (macOS ARM64)** | `cargo test -p hainbuch-kernel --release` | **PASS** (`86 passed; 0 failed; 0 ignored`) |
| **Docs & 36-Tool MCP Consistency** | `cargo test -p hainbuch-agent --test docs_consistency` | **PASS** (`2 passed; 0 failed`) |
| **Full Integrated `--release` Workspace Suite (macOS ARM64, Live Gmsh & CalculiX)** | `HAINBUCH_REQUIRE_GMSH=1 cargo test --release --workspace --no-fail-fast` (full `Cargo.toml` ThinLTO `[profile.release]` with live `gmsh 4.15.2` & `ccx_2.23`) | **PASS** (**905 passed; 0 failed; 1 ignored** across 26 test binaries; cold release build `3m 07s`, test sum `1725.35s`, total wall time `1926s` / `32m 06s`; `bench55` passed under full workspace parallelism) |

### Final Integrated `--release` Workspace Test Breakdown (macOS ARM64 Host)

Executed on the final integrated tree of `fix/v19-9-assembly-ux-worker-ci` with `HAINBUCH_REQUIRE_GMSH=1 cargo test --release --workspace --no-fail-fast` (live OCCT `7.9.3_1`, live `gmsh 4.15.2`, live `ccx_2.23`):

| Crate | Test Binaries | Passed | Failed | Ignored | Sum Test Time | Notes |
|---|---:|---:|---:|---:|---:|---|
| **`hainbuch-agent`** | 6 (incl. doc-tests) | 64 | 0 | 0 | `346.90s` | `lib` 53, `hainbuch-cli` 4, `hainbuch-mcp` 4, `docs_consistency` 2, `golden_render` 1 |
| **`hainbuch-app`** | 1 | 169 | 0 | 0 | `177.08s` | Desktop binary suite (worker backpressure, `.hcproj` recovery, rollback-bar & atomic commit/undo, BVH, workspaces) |
| **`hainbuch-core`** | 12 (incl. doc-tests) | 479 | 0 | 1 | `1104.95s` | `lib` 315, `engineering_benchmarks` 56 (incl. `bench55`), `independent_validation_lab` 28, `tnp_edit_sequences` 18, `fem_model_binding_lab` 13, `geometry_regression_corpus` 13, `hcproj_safety_lab` 13, `industrial_cad_lab` 10, `cad_quality_lab` 6 (+1 pre-existing `#[ignore]` nightly fuzz `qlab_nightly_1000_boolean_and_undo_redo_fuzz`), `proptest_core` 4, `property_step_and_perf` 3 |
| **`hainbuch-kernel`** | 2 (incl. doc-tests) | 86 | 0 | 0 | `62.16s` | Native OCCT FFI & geometry kernel release tests |
| **`hainbuch-sketch`** | 4 (incl. doc-tests) | 69 | 0 | 0 | `0.02s` | `lib` 63, `property_solver` 3, `proptest_constraints` 3 |
| **`hainbuch-web`** | 1 | 38 | 0 | 0 | `34.24s` | HTTP server `4xx` atomicity, server Undo/Redo, frontend command routing, security & DoS caps |
| **Workspace Total** | **26** | **905** | **0** | **1** | **`1725.35s`** | **Exit 0; wall time `1926s` (`32m 06s`) incl. `3m 07s` ThinLTO build** |

---

## 3. CI-Configured Cross-Platform Matrix (Not Yet Executed on Hosted Runners)

> **Honesty Notice:** None of the GitHub Actions workflows below have completed execution on Linux `ubuntu-latest`, hosted macOS `macos-15`, or Windows `windows-latest` runners for this branch yet (hosted CI runs begin only after the branch is pushed). Linux, hosted `macos-15`, and Windows compile/lint/runtime behavior is **configured in workflow YAML — awaiting GitHub Actions runner execution on pushed branch** and MUST NOT be claimed as verified green until GitHub Actions runner logs confirm passage on the pushed branch.

| Target Runner | Workflow / Job | Check Type | Configured Commands & Gates | Current Status |
|---|---|---|---|---|
| **Linux x86_64** (`ubuntu-latest`) | `ci.yml` / `lint` | **Compile & Static Lint** | `apt-get` OCCT (`+ libocct-ocaf-dev`) + GTK3; `cargo fmt --check`; `cargo check --workspace --all-targets`; strict `cargo clippy --workspace --all-targets`; `docs_consistency`; C++17 ASan+UBSan cancellation harness | **Configured in workflow YAML — awaiting GitHub Actions runner execution on pushed branch** |
| **Linux x86_64** (`ubuntu-latest`) | `ci.yml` / `test` | **Runtime Tests** | OCCT (`+ libocct-ocaf-dev`) + live `gmsh` + live `calculix-ccx`; `HAINBUCH_REQUIRE_GMSH=1 cargo test --release --workspace --no-fail-fast` (`timeout-minutes: 60`) | **Configured in workflow YAML — awaiting GitHub Actions runner execution on pushed branch** |
| **Linux x86_64** (`ubuntu-latest`) | `ci.yml` / `build-release` | **Release Build** | `cargo build --release -p hainbuch-app -p hainbuch-agent -p hainbuch-web` (full `Cargo.toml` ThinLTO profile, `timeout-minutes: 60`) | **Configured in workflow YAML — awaiting GitHub Actions runner execution on pushed branch** |
| **macOS ARM64** (`macos-15`) | `ci.yml` / `lint` | **Compile & Static Lint** | Cached Homebrew `opencascade`; `cargo check --workspace --all-targets`; strict `cargo clippy --workspace --all-targets` (`timeout-minutes: 45`) | **Configured in workflow YAML — awaiting GitHub Actions runner execution on pushed branch** *(locally verified on macOS ARM64 host in §2)* |
| **macOS ARM64** (`macos-15`) | `ci.yml` / `test` | **Runtime Tests** | Cached Homebrew `opencascade gmsh`; `HAINBUCH_REQUIRE_GMSH=1 cargo test --release --workspace --no-fail-fast` (`timeout-minutes: 60`; live `ccx` not installed on hosted macOS runners due to missing bottle) | **Configured in workflow YAML — awaiting GitHub Actions runner execution on pushed branch** *(locally verified on macOS ARM64 host in §2 with live `gmsh 4.15.2` & `ccx_2.23`)* |
| **macOS ARM64** (`macos-15`) | `ci.yml` / `build-release` | **Release Build** | `cargo build --release -p hainbuch-app -p hainbuch-agent -p hainbuch-web` (full `Cargo.toml` ThinLTO profile, `timeout-minutes: 60`) | **Configured in workflow YAML — awaiting GitHub Actions runner execution on pushed branch** |
| **Windows x64 MSVC** (`windows-latest`) | `ci.yml` / `lint` | **Compile & Static Lint** | `conda-forge` `occt` + `tbb-devel`; MSVC `/bigobj` (`hainbuch-kernel/build.rs`) + fail-fast `winresource` (`hainbuch-app/build.rs`); `cargo check --workspace --all-targets`; strict `cargo clippy --workspace --all-targets` (`timeout-minutes: 45`) | **Configured in workflow YAML — awaiting GitHub Actions runner execution on pushed branch** |
| **Windows x64 MSVC** (`windows-latest`) | `ci.yml` / `test` | **Runtime Tests** | `conda-forge` `occt` + `tbb-devel` + live `gmsh` + live `calculix`; `HAINBUCH_REQUIRE_GMSH=1 cargo test --release --workspace --no-fail-fast` (`timeout-minutes: 60`) | **Configured in workflow YAML — awaiting GitHub Actions runner execution on pushed branch** |
| **Windows x64 MSVC** (`windows-latest`) | `ci.yml` / `build-release` | **Release Build** | `cargo build --release -p hainbuch-app -p hainbuch-agent -p hainbuch-web` (full `Cargo.toml` ThinLTO profile, `timeout-minutes: 60`) | **Configured in workflow YAML — awaiting GitHub Actions runner execution on pushed branch** |
| **All 3 OSes** (Tagged `v*`) | `build-windows.yml` | **Release Gate & Packaging** | `release-gate` (Linux `+ libocct-ocaf-dev`), `build-windows` (MSVC + `WIN_OS_DLLS` + NSIS), `build-macos` (cached Homebrew + bottle-only CalculiX guard + `.app`/DMG), `build-linux` (`+ libocct-ocaf-dev` + `patchelf` + `.tar.gz`/`.deb`), `release` (fail-closed on all 4 jobs & all 6 assets) | **Configured in workflow YAML — awaiting GitHub Actions runner execution on pushed tag/workflow_dispatch** |

---

## 4. Explicit Boundaries & Remaining Cross-Platform Follow-Ups

1. **Independent Graphics PR #11:** Untouched; zero files belonging to PR #11 were modified.
2. **No Unmeasured Competitor Claims:** No external or commercial CAD systems were executed or compared in this verification report (zero unmeasured competitor claims).
3. **macOS Hosted Runner `calculix-ccx` Parity:** Because `costerwi/calculix/calculix-ccx` currently publishes `"bottle": false` (source-only Fortran build), hosted `macos-15` runners intentionally skip building `ccx` from source to guarantee reliable completion within 60 minutes. Live CalculiX execution remains covered by Linux (`calculix-ccx` via apt) and Windows (`calculix` via conda-forge) CI runners as well as local macOS developer machines with pre-installed `ccx_2.23`; CalculiX `.inp` export remains functional on all platforms.
4. **Non-CI Windows Runtime Items (Outside This Slice's File Ownership):** Items noted in the cross-platform audit outside `.github/workflows/` and `build.rs` remain tracked separately: Windows `CREATE_NO_WINDOW` (`0x08000000`) on GUI subprocess spawns, verifying `output.status.success()` in `find_gmsh_binary`, supporting `.bat`/`.cmd` shims in `find_calculix_binary`, and porting `#[cfg(unix)]`-only symlink-escape/process-kill tests to Windows.
