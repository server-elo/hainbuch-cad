# Cycle 16 — Manual Assembly Motion Study Integrity, Conservative Interval Collision Certification, Async Worker & Contention Cancellation (`Priorities 1–5`)

- **Branch:** `fix/v19-22-manual-motion-integrity`
- **Base Commit:** `ecb874b7b3b11521deca61f85fcbab565c390731`
- **Host / Environment:** Apple M1 Max (macOS ARM64), `--release` (`opt-level=3`, ThinLTO), OpenCASCADE B-Rep kernel + Gmsh Tet10 FEM (`OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1`)
- **Companion Cycle 16 Report:**
  - UI/UX & Frame-0 Freshness (`workspaces/assembly.rs`): `docs/MOTION_STUDY_UI_CYCLE16.md`
- **Owned Files (Worker, App Integration & Consolidated Cycle 16 Report):**
  - `crates/hainbuch-app/src/document/worker.rs`
  - `crates/hainbuch-app/src/app.rs`
  - `docs/MANUAL_MOTION_STUDY_INTEGRITY_CYCLE16.md`
- **Partner Files Consolidated Here (Priorities 1–3 & 5 Core/UI):**
  - `crates/hainbuch-core/src/assembly.rs`
  - `crates/hainbuch-core/tests/motion_study_integrity_lab.rs`
  - `crates/hainbuch-app/src/workspaces/assembly.rs`
  - `docs/MOTION_STUDY_UI_CYCLE16.md`

> **Scope & Authority Boundaries:** Conservative rigid-body interval collision certification and kinematic motion studies provide **geometric rigid-body collision and clearance screening only**. Even `MotionStudyStatus::VerifiedRange` (`BEREICH KONSERVATIV GEPRUEFT (KEINE KOLLISION)`) does **NOT** constitute real CNC machine operating approval, shop-floor manufacturing release, or physical safety certification (no elastic/thermal compliance, inertia/dynamics, servo lag, CNC look-ahead kinematics, or real clamping/tooling deflection). No unmeasured SolidWorks, Siemens NX, or commercial CAD superiority claims are made.

---

## 1. Baseline Reproduction on Untouched `ecb874b7b3b11521deca61f85fcbab565c390731`

Before Cycle 16 edits, auditing `hainbuch-core` (`assembly.rs`) and `hainbuch-app` (`workspaces/assembly.rs`, `worker.rs`, `app.rs`) reproduced concrete baseline failures across all five priorities:

1. **False-Green Failure Masking (`assembly.rs`, `workspaces/assembly.rs:2144–2176`):**
   - Invalid/zero/NaN axes (`[0, 0, 0]`, `[NaN, 0, 0]`), missing target components, or missing B-Rep solids caused `run_motion_study(...)` to return `frames = []` and `any_collision = false`. The Assembly UI branched strictly on `if mrep.any_collision { red } else { CAD_GREEN "Kollisionsfrei!" }` — displaying green `"Kollisionsfrei!"` (and `0.00 mm` via `unwrap_or(0.0)`) on completely failed/empty runs.
2. **Silent Selector Ambiguity & Unenforced Mate / Fix Constraints (`assembly.rs`):**
   - Duplicate component names (`"Jaw"` × 2) silently matched the first component instead of failing closed on ambiguity.
   - Sweeping a `fixed = true` component or violating a `LimitDistance` mate (`[15..25 mm]` swept across `0..40 mm`) still emitted `5` frames with `any_collision = false` and `warnings = []`.
   - High kinematic residuals (`lin = 5..10 mm > 0.5 mm`) or follower transform failures (`assembly.rs:8419–8499`) only appended a warning, fell back to stale static `base_out.component_parts[i].solid`, and still marked frames collision-free.
3. **Missed Mid-Sample Obstacles (`assembly.rs`):**
   - Narrow obstacles sitting strictly between discrete samples — reproduced for both **translation** (2 mm pin at `X = 30 mm` inside `0..60 mm`, 4 steps; and 2 mm pin at `X = 15 mm` inside `0..60 mm`, 3 steps) and **rotation** (2×2 mm pin at `45°`, `R = 40 mm` inside `0..90°`, 4 steps) — were completely missed (`any_collision = false`, reporting `min_clearance = 8.0 mm` / `7.987 mm`).
4. **Synchronous UI Freeze, Missing Freshness & No Safe Pose Apply (`workspaces/assembly.rs:2041–2177`, `app.rs:10479–10503`):**
   - `ui_assembly` executed `run_motion_study(...)` synchronously on the UI thread (blocking the frame for `45.47 ms` uncontended on a 3-box synthetic rig and `4,568.13 ms` under parallel OCCT contention), with no progress indicator, no cancellation, and a hardcoded `2..=24` step cap.
   - `motion_report` had no request identity and was never invalidated on parameter, mate, component, pose, suppression, or Undo/Redo changes — leaving stale green `"Kollisionsfrei!"` visible indefinitely.
   - No non-mutating preview scrubber and no validated atomic 1-Undo pose adoption existed.
5. **No OCCT Contention Timing Split or Cancellation Verification:**
   - Motion studies did not expose `occt_mutex_wait_ms` vs `compute_ms` or support cooperative cancellation through `BackgroundWorker` + `ScopedOcctCancelGuard`.

---

## 2. Consolidated Cycle 16 Implementation — Vorher / Nachher (`Priorities 1–5`)

### 2.1 Core Semantics & Conservative Interval Certification (`crates/hainbuch-core/src/assembly.rs`)

| Area | Vorher (`ecb874b`) | Nachher (Cycle 16) |
|---|---|---|
| **Status & Coverage Types** | Binary `any_collision: bool` (empty/failed runs looked collision-free) | Explicit 6-state `MotionStudyStatus::{Colliding, VerifiedRange, SampledOnly, IncompleteUnverified, Cancelled, Failed}` (`is_collision_free_verified()` returns `true` **ONLY** for `VerifiedRange`) + `MotionCoverageMode::{ConservativeInterval, DiscreteSamplesOnly}` |
| **Config & Request Identity** | String selector only; no provenance fingerprint | `MotionStudyConfig` (`target_component_id: Option<ComponentId>`, finite `f64` axis origin/dir, `steps`, tolerances, evaluation budget, `allow_fixed_target = false`) + `MotionStudyRequestIdentity::compute(doc, base_out, cfg)` + `diff_reasons_de` |
| **Fail-Closed Validation & Kinematics** | Duplicate names picked first match; fixed/limit/residual errors warned only & fell back to static solids | Fail-closed rejection on non-finite/zero axes, invalid steps/tolerances, ambiguous duplicate names, missing/suppressed/no-B-Rep targets, `fixed = true`, `LimitDistance` / moving-vs-stationary mate violations, under-determined LM Jacobian rank/nullspace, and driver/gear/follower transform failures (zero stale-static fallback; invalid frames marked `valid = false`) |
| **Interval Collision Certification** | Discrete sample points only — narrow mid-sample obstacles missed | Mathematically conservative Lipschitz interval certification (`L = 1.0` translation, exact 8-corner AABB `R_max * π/180` rotation & aligned coupled gears; certifies `[a, b]` only when `d_a > ε && d_b > ε && d_a + d_b > L_ij * Δt + 2ε` or midpoint proof), deterministic largest-deficit worklist, exact `MotionCollisionDetail` (`value`, bracketing `interval`, `interval_tolerance`, colliding pair, points, interference volume), and fail-closed `IncompleteUnverified` on tolerance/budget cap or LM followers without analytical Lipschitz bounds |
| **Off-Live Pose Apply & Timing Split** | None | `apply_motion_frame_pose_validated(doc, report, frame_index)` stages on a clone, verifies status/frame/finite poses/`request_identity` hash/fixed guard/`doc.validate()`/clean rebuild before returning; `MotionTimingBreakdown` honestly separates `total_elapsed_ms`, `base_build_ms`, `occt_mutex_wait_ms`, and `compute_ms` via `occt_mutex_profile()` + cooperative `CancellationToken` |

### 2.2 Desktop Assembly Motion Study UI (`crates/hainbuch-app/src/workspaces/assembly.rs`)

- Removed synchronous `run_motion_study` call inside `ui_assembly`; added non-blocking `AssemblyUiAction::{RunMotionStudy { config, identity }, CancelMotionStudy, ApplyMotionPreviewPose { frame_index }}` (preserving `None` and `OpenCalculixLabFromAssembly`).
- Exposed unambiguous `ComponentId` selection (`#{id} {name}` with `[FIX]`/`[UNTERDR.]` tags), `Linear`/`Rotation`, `X`/`Y`/`Z` plus `Freie Achse (f64)` custom origin/direction, expanded `2..=360` step range with non-clamping finite validation guards, and `Konservative Intervallpruefung` vs `Nur Stichproben` coverage selector.
- Wired pre-render `sync_motion_freshness()` before status banners, scrubber, and Apply button so every input/mate/component/pose/suppression/Undo/Redo mutation displays **`VERALTET / STALE — NEUBERECHNUNG ERFORDERLICH`** on **Frame 0** (zero stale green frames).
- Implemented exhaustive 6-state status banners (green exclusively for fresh `VerifiedRange`), non-mutating preview scrubber (`motion_preview_frame_idx`, `0` Undo), and fail-closed `Vorschau-Position uebernehmen (1 Undo)` gating. See `docs/MOTION_STUDY_UI_CYCLE16.md` for full UI details.

### 2.3 Stamped Async Worker, Fail-Closed Harvest & Atomic 1-Undo Apply (`worker.rs`, `app.rs`)

| Capability | Vorher (`ecb874b`) | Nachher (Cycle 16) |
|---|---|---|
| **Background Worker (`worker.rs`)** | No async motion study job | Added `BackgroundResult::MotionStudy { assembly_name, job_generation, captured_identity, report: Box<MotionStudyReport> }` + `BackgroundWorker::submit_motion_study(...)` reusing the existing bounded pool (`<= 4` threads) + `CancellationToken` + `ScopedOcctCancelGuard` (ZERO edits to `FemAnalysis`, `DrawingGeneration`, `EvidenceGraphRefresh`, or `WorkholdingOptimization`). Added `#[cfg(test)] MotionJobTestGate` + `submit_motion_study_with_test_gate(...)` for deterministic barrier-gated race tests (zero sleep-only synchronization) |
| **Frame-0 Drift Cancel & Stamped Harvest (`app.rs`)** | `CenterMode::Assembly` handled only `OpenCalculixLabFromAssembly`; no motion generation tracking or harvest gate | Tracked `in_flight_motion_job` (`generation`, `assembly_name`, `doc_generation`, `config`, `identity`) + watermarks on `HainbuchCadApp`. `show_assembly_panel` runs `sync_motion_study_freshness()` before & after `ui_assembly` (immediately bumping generation & cancelling superseded in-flight jobs on any drift while avoiding self-cancellation when starting a fresh run over a stale prior report). `deliver_motion_study_result` rejects fail-closed on generation, assembly name, live `MotionStudyRequestIdentity`, or report digest mismatch **without ever clearing/consuming a newer `in_flight_motion_job`** |
| **Lifecycle Cancellation (`app.rs`)** | No motion cancellation on Undo/Redo/open/switch/clear | Wired generation bump + immediate in-flight cancel + freshness resync on `CancelMotionStudy` (installing honest `MotionStudyStatus::Cancelled` -> amber `ABGEBROCHEN`, `0` Undo, untouched geometry), `CenterMode::Assembly` `RibbonAction::Undo`/`UndoSteps`/`Redo` & `Ctrl+Z`/`Ctrl+Y`, `.hcasm`/`.hcproj`/`.hcad`/Autosave/LiveSync open/switch, Toolbox assembly insertion, `clear_analysis_overlays_keep_temp_dir`, and `WorkerAborted` |
| **Atomic 1-Undo Pose Apply (`app.rs`)** | Not supported | `apply_motion_preview_pose(frame_index)` enforces `can_apply_motion_preview_frame`, calls `apply_motion_frame_pose_validated` off-live FIRST, preserves `0` Undo and untouched assembly/Undo/Redo/files on error or identical-`ContentHash` no-op, and on valid change pushes **EXACTLY ONE** assembly Undo snapshot, rebuilds cleanly (`resolve_and_sync`), bumps generation, and invalidates prior motion freshness immediately on Frame 0 |

---

## 3. Vorher / Nachher Same-Host Performance & Contention Telemetry (macOS ARM64 `--release`)

All measurements below were collected on the same host (Apple M1 Max, macOS ARM64, `--release`, `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1`) using the synthetic 3-component OCCT motion rig (`BaseFrame`, `SliderCarriage`, `NarrowPin`, `LimitDistance` mate):

### 3.1 UI Submit Responsiveness (`c16_p4_integrated_manual_motion_study_multiframe_egui_e2e`)

| Scenario | Vorher: Synchronous UI Frame Block (`run_motion_study_with_config`) | Nachher: Async UI Submit `p50` | Nachher: Async UI Submit `p95` | UI Frame Improvement |
|---|---|---|---|---|
| **Solo Uncontended (`--test-threads=1`)** | `45.47 ms` (`compute_ms = 45.41`, `occt_wait = 0.00`) | **`0.123 ms`** | **`0.198 ms`** (`7` samples: `0.119–0.198 ms`) | **~230× faster** (`< 1.2%` of a 16.67 ms 60 Hz frame) |
| **Parallel 5-Test OCCT Contention** | `4,568.13 ms` (`compute_ms = 36.81`, `occt_wait = 3,686.99`) | **`0.124 ms`** | **`0.151 ms`** (`7` samples: `0.122–0.151 ms`) | **~30,250× reduction** in UI freeze |

### 3.2 Priority 5 — Deterministic Cancellation Under Active OCCT Mutex Contention

Controlled tests run a competing thread continuously exercising `g_occt_kernel_mutex` (`BrepSolid::project_hlr` on a cut solid) while measuring (a) an uncancelled motion study's honest `occt_mutex_wait_ms` vs `compute_ms` split and (b) non-blocking UI cancel latency + cooperative worker thread unwind **while the OCCT contender remains actively running**:

| Test / Load Regime | Uncancelled `total_elapsed_ms` | `base_build_ms` | `occt_mutex_wait_ms` | `compute_ms` | Kernel `contended` Locks (Wait Delta) | UI `cancel` Latency | Cooperative Worker Unwind (Contender Still Active!) |
|---|---|---|---|---|---|---|---|
| **App P5 Solo (`--test-threads=1`)** (`c16_p5_app_*`) | `1,310.53 ms` | `189.78 ms` | **`1,292.10 ms`** (`98.6%`) | **`18.43 ms`** (`1.4%`) | `12` (`1,318.23 ms`) | **`0.068 ms`** | **`0.00 ms`** (`0` leaked threads) |
| **Worker P5 Solo (`--test-threads=1`)** (`worker_motion_study_priority5_*`) | `3,066.95 ms` | `1,512.22 ms` | **`3,033.59 ms`** (`98.9%`) | **`33.36 ms`** (`1.1%`) | `20` (`3,066.76 ms`) | **`0.001 ms`** | **`7.51 ms`** (`0` leaked threads) |
| **App P5 Parallel (5 tests concurrent)** | `22,875.70 ms` | `942.23 ms` | **`22,856.78 ms`** (`99.9%`) | **`18.93 ms`** (`0.1%`) | `145` (`77,062.19 ms`) | **`0.085 ms`** | **`7.55 ms`** (`0` leaked threads) |
| **Worker P5 Parallel (5 tests concurrent)** | `27,684.34 ms` | `2,293.31 ms` | **`27,655.00 ms`** (`99.9%`) | **`29.34 ms`** (`0.1%`) | `250` (`122,131.98 ms`) | **`0.002 ms`** | **`7.54 ms`** (`0` leaked threads) |

> **Explicitly Open Parallel Timing Outliers (Zero Timing-Gate Weakening):** The telemetry above quantitatively confirms that global `g_occt_kernel_mutex` serialization dominates wall-clock duration under parallel OCCT contention (`98.6%–99.9%` wait vs `0.1%–1.4%` compute), while `ScopedOcctCancelGuard` + `OcctScopedLock::try_lock_for(1ms)` keeps cooperative cancellation prompt (`0.00–7.55 ms`). The pre-existing Cycle 15 default 10-thread parallel `engineering_benchmarks` wall-clock outliers — **`bench52` (`1,202.8 ms` vs `< 1,000 ms`)** and **`bench55` Fillet (`15,103.68 ms` vs `< 4,000 ms`)** — remain **explicitly open** under parallel OCCT mutex contention (not claimed resolved by Cycle 16 motion cancellation or `--test-threads=1` runs, and zero benchmark timing gates were weakened).

---

## 4. Priority 4 — Integrated Manual Desktop E2E & Deterministic Race Suite (`worker.rs`, `app.rs`)

Implemented in `--release` with **ZERO AI/MCP** involvement and read-only `examples/` SHA-256 verification:

1. **`worker_stamps_motion_study_and_deterministic_barrier_race_and_cancel` (`worker.rs`):**
   - Holds Job A deterministically at post-compute `MotionJobTestGate`, cancels, releases A -> confirms A is never delivered.
   - Holds Job A2 at pre-compute gate, supersedes with Job B -> confirms ONLY Job B (`job_generation`, `captured_identity`, `VerifiedRange`) completes and `active_thread_count() == 0` on drop.
2. **`worker_motion_study_priority5_deterministic_cancel_under_occt_contention` (`worker.rs`):**
   - Contended uncancelled sweep (`occt_mutex_wait_ms` vs `compute_ms`) + deterministic cancellation while OCCT contender remains active (`cancel_ui_ms = 0.001–0.002 ms`, unwind `7.51–7.54 ms`, `0` leaked threads).
3. **`c16_p4_integrated_manual_motion_study_multiframe_egui_e2e` (`app.rs`):**
   - Multi-frame `egui::Context::run` driving `show_assembly_panel`: manually selects `ComponentId`, `+X` axis, `0..=60 mm`, `steps = 3`, coverage mode.
   - Benchmarks baseline synchronous block vs async non-blocking `UI submit p95` (`0.198 ms` solo / `0.151 ms` contended) and verifies `CancelMotionStudy` -> amber `ABGEBROCHEN`, zero green banner, `0` Undo.
   - Proves `DiscreteSamplesOnly` (`steps = 3`: `0, 30, 60`) misses `NarrowPin` at `x = 15 mm` and honestly renders `NUR STICHPROBEN GEPRUEFT` (never green), while switching to `ConservativeInterval` triggers Frame-0 STALE and catches the exact mid-range collision (`Colliding`, `MotionCollisionDetail` pair/interval/volume/tolerance, red `KOLLISION ERKANNT`).
   - Suppresses `NarrowPin` -> Frame-0 STALE -> reruns to `VerifiedRange` (green `BEREICH KONSERVATIV GEPRUEFT (KEINE KOLLISION)`).
   - Edits `LimitDistance` mate (`max_mm: 70 -> 35`) -> Frame-0 STALE (zero stale green frame!) -> reruns to `IncompleteUnverified`; also verifies fixed-target fail-closed rejection.
   - Exercises pure non-mutating preview scrubbing across frames (`0` Undo, bit-identical `ContentHash`), fail-closed invalid frame apply (`0` Undo), no-op frame `0` apply (`0` Undo), and valid frame `2` atomic **`ApplyMotionPreviewPose`** (**EXACTLY 1** assembly Undo/Redo step via `RibbonAction::Undo` / `Redo`, Frame-0 STALE on prior report).
   - Saves & cold-reopens disposable temp **`.hcasm`** and **`.hcproj`** copies via Cycle 13 safe I/O -> verifies exact restored assembly `ContentHash`, bit-exact poses, preserved `LimitDistance` mate, zero stale motion report, and clean fresh async `VerifiedRange` rerun on both.
   - Proves `examples/` directory SHA-256 snapshot is 100% byte-identical before vs after.
4. **`c16_p4_deterministic_barrier_race_late_result_and_lifecycle_cancel` (`app.rs`):**
   - Deterministic `MotionJobTestGate` races (zero sleep as sole proof):
     - Input edit while Job A is held at post-compute barrier -> Frame-0 immediate cancel & generation bump; late Result A rejected fail-closed (both old gen and mismatched identity), never flips banner green.
     - Active newer Job B held at pre-compute barrier while real late Result A arrives -> rejects A **without consuming or clearing `in_flight_motion_job` for Job B**; releasing B completes cleanly to `VerifiedRange`.
     - Assembly Undo while Job C is held at barrier -> immediate cancel & generation bump; late Result C rejected.
     - `.hcasm` switch while Job D is held at barrier -> immediate cancel & generation bump; late Result D rejected.
5. **`c16_p5_app_deterministic_cancellation_under_occt_contention` (`app.rs`):**
   - Full `HainbuchCadApp` `RunMotionStudy` + `CancelMotionStudy` under live OCCT contention: paints `"Abbrechen"` while running, cancels non-blockingly (`0.068–0.085 ms`), unwinds worker thread while contender stays active (`0.00–7.55 ms`), paints amber `"ABGEBROCHEN"` (zero green), `0` Undo, untouched `ContentHash`.

---

## 5. Native Binary Launch Check vs Headless `egui::Context::run` Verification

Native binary launch and headless `egui::Context::run` verification are reported separately and honestly:

1. **Read-Only Native Binary Launch (`target/release/hainbuch-cad`, ZERO macOS TCC bypass):**
   - Built via `cargo build --release -p hainbuch-app` -> `target/release/hainbuch-cad` (`22.2 MB` Mach-O ARM64 release binary).
   - Launched directly without synthetic OS input injection or macOS TCC screen-recording/accessibility bypass:
     `NATIVE_LAUNCH size_mb=22.2 alive_at_2_5s=True exit_after_sigterm=-15 stdout=b'' stderr=b''`.
   - *Limitation:* Because macOS TCC permissions are never bypassed, live Metal/wgpu OS window pointer/keyboard input is not driven by this launch check; it proves clean release linkage, startup initialization, and panic-free runtime survival.
2. **Headless Multi-Frame `egui::Context::run` Verification (`--release`):**
   - Deterministically verifies widget trees, input validation, Frame-0 staleness, all 6 status banners, disabled Apply gating, async `BackgroundWorker` barrier races/cancellation, atomic 1-Undo pose apply, and Cycle 13 `.hcasm`/`.hcproj` roundtrip in-process.
   - *Limitation:* Does not measure live macOS Metal/wgpu display-compositor frame pacing.

---

## 6. Consolidated Verification Matrix (Same-Host macOS ARM64 `--release`)

### 6.1 Static Gates & Scope Invariants

| Gate | Command / Scope | Result |
|---|---|---|
| **Formatting (`rustfmt`)** | `rustfmt --check crates/hainbuch-app/src/document/worker.rs crates/hainbuch-app/src/app.rs` (plus `workspaces/assembly.rs`, `hainbuch-core/src/assembly.rs`, `motion_study_integrity_lab.rs`) | **PASS (`0` diffs)** |
| **Zero-Panic Non-Test Audit** | Non-test `worker.rs` (`1,457` lines), non-test `app.rs` (`11,338` lines), non-test `workspaces/assembly.rs`, non-test `hainbuch-core/src/assembly.rs` | **PASS (`0` hits)** |
| **Strict Clippy (`hainbuch-core`)** | `cargo clippy -p hainbuch-core --lib --test motion_study_integrity_lab -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings)** |
| **Strict Clippy (`hainbuch-app`)** | `cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings, `0.19s`)** |
| **Protected Paths & MCP Tool Count** | `Cargo.toml`, `Cargo.lock`, `examples/`, `crates/hainbuch-agent/`, `crates/hainbuch-sketch/`, Cycle 12 HLR, Cycle 13 FEM/I/O, Cycle 14 Sketch/Preview, Cycle 15 Workholding/Evidence untouched | **PASS (exact `36` MCP tools, `0` protected-path diffs)** |

### 6.2 Consolidated `--release` Test Results

| Suite | Command | Result | Highlights |
|---|---|---|---|
| **Core Motion Integrity Lab (`hainbuch-core`)** | `cargo test --release -p hainbuch-core --test motion_study_integrity_lab` | **PASS (`7/7`, `2.63s`)** | Fail-closed validation, fix/limit/residual/static-fallback prevention, narrow translation/rotation/coupled-gear mid-sample catches, `0.5`/`0.05 mm` analytical + dense reference gaps, budget cap, barrier OCCT contention cancel, off-live `apply_motion_frame_pose_validated` |
| **Core Assembly & Regression Labs (`hainbuch-core` + `hainbuch-agent`)** | `assembly::tests` (`38/38`), `industrial_cad_lab` (`10/10`), `assembly_constraint_undo_stress_lab` (`6/6`), `hainbuch-agent --lib` (`3/3`) | **PASS (`57/57`)** | 100% preservation of existing assembly, industrial CAD, constraint undo stress, and MCP `cad_motion_study` tests |
| **UI Motion Study Suite (`workspaces::assembly`)** | `OMP_NUM_THREADS=1 cargo test --release -p hainbuch-app workspaces::assembly::tests:: -- --test-threads=1` | **PASS (`11/11`, `22.29s`)** | 4 new multi-frame `egui` Cycle 16 motion UI tests + all 7 existing assembly/BVH/RSS tests |
| **Cycle 16 Worker + App E2E & Contention (`worker.rs`, `app.rs`)** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app -- --nocapture worker_stamps_motion_study_and_deterministic_barrier_race_and_cancel worker_motion_study_priority5_deterministic_cancel_under_occt_contention c16_p4_integrated_manual_motion_study_multiframe_egui_e2e c16_p4_deterministic_barrier_race_late_result_and_lifecycle_cancel c16_p5_app_deterministic_cancellation_under_occt_contention` | **PASS (`5/5`, `29.84s` parallel / `3/3` solo `8.55s`)** | Stamped async motion jobs, barrier races, Frame-0 staleness, 6-state UI, pure preview, atomic 1-Undo apply, `.hcasm`/`.hcproj` roundtrip, Priority 5 OCCT contention wait/compute split & prompt cancel |
| **Full `hainbuch-app` Suite (Cycle 11 + 12 + 13 + 14 + 15 + 16)** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app` | **PASS (`221 passed; 0 failed; 0 ignored`, `392.98s`)** | 100% preservation of all 212 Cycle 11–15 tests + all 9 new Cycle 16 UI/Worker/App tests |

---

## 7. Honest Residual Limits

1. **Geometric Rigid-Body Screening Only (No Machine Operating Release):** `MotionStudyStatus::VerifiedRange` certifies only rigid-body B-Rep collision clearance over the swept interval under the modeled kinematic assumptions. Elastic/thermal deflections, clamping stiffness, dynamic inertia, controller trajectories, and shop-floor safety interlocks are outside geometric motion screening and require physical verification and qualified engineering sign-off.
2. **LM Kinematic Followers Remain Uncertified When Collision-Free:** Non-gear Levenberg-Marquardt kinematic mate followers lack a closed-form global Lipschitz displacement bound; accordingly, `ConservativeInterval` detects collisions accurately when hit, and fails closed to `IncompleteUnverified` (never false-green `VerifiedRange`) when collision-free with active LM followers.
3. **Global `g_occt_kernel_mutex` Parallel Contention Remains Open:** While Cycle 16 isolates the UI thread completely (`UI submit p95 <= 0.198 ms`), exposes `occt_mutex_wait_ms` vs `compute_ms`, and unwinds cancelled motion jobs in `0.00–7.55 ms` under active contention, parallel multi-threaded OCCT throughput remains serialized by `g_occt_kernel_mutex`. Cycle 15 parallel `engineering_benchmarks` outliers (`bench52` `1,202.8 ms`, `bench55` Fillet `15,103.68 ms`) remain explicitly open.
4. **No Remote Commit/Push or Hosted CI Execution Claim:** Local macOS ARM64 `--release` verification only; uncommitted per Cycle 16 coordination rules, and no hosted Linux/Windows/macOS CI check-runs are claimed.
