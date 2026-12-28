# Manual Desktop CAD Contention, Cancellation & Freshness E2E — Cycle 18B (`v19.24.1`-Kandidat)

> **Scope & Strict Isolation:** Phase 2B desktop verification on branch `fix/v19-24b-occt-kernel-contention-integrity` in `/Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-24b-kernel-fairness`.
> **Purely Manual Desktop Path (ZERO AI / MCP, ZERO Mocks):** Every scenario drives `HainbuchCadApp` through real multi-frame `egui::Context::run` UI layouts, pointer clicks, `DocumentController`, `BackgroundWorker`, and `AsyncPreviewWorker` against the real OpenCASCADE `7.9.3` kernel (`FairOcctMutex` + `BoundedRetireQueue` from Phase 1).
> **Strict Disjoint File Footprint:** Only `crates/hainbuch-app/src/document/worker.rs`, `crates/hainbuch-app/src/app.rs`, and `docs/MANUAL_CONTENTION_DESKTOP_CYCLE18B.md` were touched in Phase 2B. Zero edits to `crates/hainbuch-kernel/*`, `crates/hainbuch-core/*`, `Cargo.toml`, `Cargo.lock`, `examples/*`, or any sibling worktree; zero `git commit` or `git push`.

---

## 1. Executive Summary & Production Desktop Finding Fixed

Phase 2B proves end-to-end on the real manual Desktop CAD path that Phase 1's `FairOcctMutex` (strict intrusive FIFO + event-driven cancel wakeup + TLS/global telemetry) and `BoundedRetireQueue` (deferred `noexcept` OCCT destructor retirement) eliminate UI starvation, hot-core lock monopolization, and cancel-unwind freezes while preserving **100 %** of C14–C18 Freshness, Preview, Drawing, FEM, Motion, Design-Table, and Surfacing gates.

### Production Desktop Contention Fix Uncovered by Phase 2B

1. **Non-Blocking Feature Command Open (`crates/hainbuch-app/src/app.rs`, `start_feature_command`):**
   - Writing Scenario 2 Part B exposed a real UI-thread OCCT contention bug: clicking `Verrundung (Fillet)` (or `Chamfer`, `ExtrudeBoss`, `ExtrudeCut`, etc.) in the Ribbon invoked **synchronous** `cmd.update_preview_if_needed_with_tnp(...)` on the UI thread, performing **`124` synchronous OCCT lock acquisitions** on the UI thread directly behind an active OCCT contender.
   - Switching `start_feature_command` to `cmd.poll_or_dispatch_async_preview_with_tnp(...)` (matching `draw_viewport`) reduced UI-thread OCCT acquisitions from **`124` → `0`** and UI submit latency to **`0.461 ms`**, while keeping instant metadata/RefPlane/prerequisite paths immediate and preserving `30/30` existing C14–C18 and worker tests.
2. **Per-Job Thread-Local OCCT Telemetry in `BackgroundWorker` (`crates/hainbuch-app/src/document/worker.rs`):**
   - `run_single_job` now resets and captures `hainbuch_kernel::occt_thread_mutex_profile()` per background job (completed or cancelled, *after* unwinding/dropping intermediates) with structured `log::debug!` tracing and zero-polling `pool_cvar` idle notification (`wait_until_idle` for tests), enabling exact separation of `UI submit`, `job cancel`, `kernel wait` (TLS), `kernel compute/hold` (TLS), and `total sweep` without process-wide cross-talk.

---

## 2. Quiet-Host Measurement Environment

| Parameter | Verified Live Value |
|---|---|
| **Host / OS** | `macOS 26.4` (`Build 25E246`), `Apple M1 Max` (`10` physical / `10` logical cores, `64 GiB` RAM) |
| **Toolchain / Kernel / Mesher** | `rustc 1.100.1` / `cargo 1.100.1`, OpenCASCADE **`7.9.3`**, `/opt/homebrew/bin/gmsh` **`4.15.2-git`** |
| **Env Flags** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1` (`--release`) |
| **Host Quietness (`uptime` / `ps aux`)** | `0` competing `cargo`/`rustc`/`gmsh`/`ccx` processes; load averages `2.85–3.07` during final solo runs (`3.49–3.75` during earlier verification runs) |

---

## 3. New Cycle 18B Manual Headless-`egui` Desktop Contention Scenarios

All three new tests were measured **solo** (`--exact --nocapture`) on the quiet host and verified under **parallel `libtest`** execution alongside all existing C14–C18 and worker suites (`33/33 PASS`).

### 3.1 Scenario Overview & Verified Invariants

| Test Target | Real Manual Desktop Workflow Exercised (ZERO AI/MCP) | Key Integrity, Undo/Redo & C14–C18 Freshness Proofs |
|---|---|---|
| **Scenario 1:** `app::tests::c18b_manual_desktop_long_occt_vs_measure_preview_commit_and_freshness_e2e` | Barrier-synchronized sustained OCCT contender (16-hole drilled/filleted plate looping `tessellate(0.012, 0.04)`) running concurrently with: (a) multi-frame `egui` `ViewportTool::Measure` (`Messen (MMGS)`, exact `60.0000 mm`) + `Masseneigenschaften` modal; (b) 3× short OCCT B-Rep queries (`measure_faces_distance`, `inertia_tensor`, `validate_geometry_report`); (c) real `AsyncPreviewWorker` C18 `BoundaryPatchG2` (`SupportedG1Tangent`) preview via PropertyManager; (d) real `egui` `"OK"` click commit. | `0` UI-thread OCCT locks on Measure/Mass/Preview submit/busy frames; FIFO prevents starvation (`short_measure`, `preview`, `commit`, and `contender` all make fair progress); exact Preview-vs-Commit `canonical_brep_sha256` & volume parity; **exact 1 Undo / 1 Redo** restoring bit-/volume-exact geometry; **ALL C14–C18 gates flip STALE on Frame 0** (FEM non-verified, Evidence `NODE_STRUCTURAL_FEM != Valid`, 2D Drawing `!is_current`, Linked Motion `motion_stale_reasons` non-empty, Design Table `can_commit().is_err()` + explicit `"VERALTET / STALE — NEUPRUEFUNG ERFORDERLICH"` banner, C18 G1 continuity verified). |
| **Scenario 2:** `app::tests::c18b_manual_desktop_cancel_unwind_retirement_and_undo_under_occt_contention_e2e` | **(Part A)** 8-hole parametric plate (`Plate_H = 20 mm`) + active face selection; multi-variant Design-Table rebuild (`BackgroundWorker` -> `stage_design_table_csv_cancellable`) queued behind a Barrier-synchronized `~315.5 ms` OCCT holder (`tessellate(0.008, 0.03)`), cancelled via real `egui` click on `"Validierung abbrechen"` with live `BrepSolid`s on stack. **(Part B)** Async `Fillet` preview (`AsyncPreviewWorker`) opened & cancelled via real `egui` `"Abbrechen"` click under active contention. **(Part C)** Valid manual edit (`Plate_H: 20 -> 28`) -> Undo -> Redo. | Worker unwinds & drops intermediate `BrepSolid`s in **`0.143 ms`** while the `315.50 ms` OCCT holder is STILL active (zero Unwind Destructor Freeze); `tls_cancel_wait_ms == global_cancel_wait_ms == 46.468 ms`; `deferred_during_hold = 2`, `drained_total_delta = 2`, `drain_retired_occt_resources()` -> **`pending_count == 0` & `pending_bytes == 0`**; **0 Undo / 0 Redo** on cancel; Doc/Solid/History/Selection **100 % unchanged**; **0 stale overwrite** after holder release & forced late batch delivery; Part C edit pushes **1 Undo**, Undo restores original state bit-/volume-exakt (`|ΔV| < 1e-9 mm³`, exact `canonical_brep_sha256`), Redo restores edited state bit-/volume-exakt. |
| **Worker TLS Test:** `document::worker::tests::c18b_worker_tls_contention_cancel_and_retirement_drain` | Direct `BackgroundWorker` deterministic cancellation of multi-variant Design-Table rebuild behind `~322.56 ms` OCCT holder, inspecting `last_job_occt_telemetry()` (TLS) vs. global mutex & retirement counters. | Worker exits in **`0.467 ms`** while `322.56 ms` holder is active; `tls_cancel_waits = 1`, `tls_cancel_wait_ms == global_cancel_wait_ms == 49.648 ms`; `deferred_hold = 2`, `drained_total = 2`, `pending_after_drain = 0`. |

### 3.2 Exact Separated Metrics Table (Solo Quiet-Host, `--release`)

Every latency dimension is reported strictly separated — `UI submit`, `job cancel`, `kernel wait` (TLS), `kernel compute/hold` (TLS), `total wall/sweep`, and Retirement Drain are never conflated:

| Scenario / Phase | UI Submit / Frame (`ms`) | UI OCCT Locks | Job Cancel Reaction (`ms`) | Kernel Wait — TLS (`ms`) | Kernel Cancelled Wait — TLS / Global (`ms`) | Kernel Compute / Hold — TLS (`ms`) | Total Wall / Sweep (`ms`) | Retirement Drain (`deferred` / `drained` / `pending`) |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| **S1 — Measure + Mass `egui` Frame** | **`0.148`** | **`0`** | — | `0.000` | `0.000` | `0.000` | `0.148` | — |
| **S1 — Async Preview UI Submit + Busy Frame** | **`0.141`** / **`0.152`** | **`0`** | — | `0.000` *(UI)* | `0.000` | `0.000` *(UI)* | `1,922.92` *(preview settle)* | — |
| **S1 — Short OCCT Measure (3× dist+inertia+audit)** | — | — | — | **`709.42`** *(9 contended)* | `0.000` | **`73.03`** | `782.48` | — |
| **S1 — Feature Commit (`egui` `"OK"` click)** | — *(sync rebuild)* | — | — | **`2,365.02`** *(13 contended)* | `0.000` | **`1,431.03`** | `3,839.68` | — |
| **S1 — Long OCCT Contender (24× `tessellate`)** | — | — | — | `2,194.62` | `0.000` | `4,334.60` | `6,548.04` *(total sweep)* | `pending = 0` |
| **S2 Part A — Design-Table Submit + `egui` Cancel** | **`0.164`** *(sub)* / **`0.301`** *(click)* | **`0`** | **`0.143`** *(holder `315.50 ms` still active!)* | `46.468` *(aborted)* | **`46.468`** (TLS) / **`46.468`** (Global, `1` wait) | `0.00` *(worker)* / `304.85` *(holder)* | `315.50` *(holder)* | **`2` deferred during hold / `2` drained / `0` pending** |
| **S2 Part B — Async Fillet Preview Submit + Cancel** | **`0.461`** *(sub)* / **`0.514`** *(cancel+join)* | **`0`** *(was `124`!)* | `0.514` *(incl. click + worker join)* | `0.000` *(UI)* | — | `0.000` *(UI)* | — | `pending = 0` |
| **Worker TLS Cancel Probe (`worker.rs`)** | **`0.132`** *(sub)* / **`0.080`** *(cancel API)* | **`0`** | **`0.467`** *(holder `322.56 ms` still active!)* | `49.648` *(aborted)* | **`49.648`** (TLS) / **`49.648`** (Global, `1` wait) | `0.00` *(worker)* / `311.79` *(holder)* | `66.96` *(worker)* / `322.56` *(holder)* | **`2` deferred during hold / `2` drained / `0` pending** |

> **Key Takeaways from Table 3.2:**
> - **Zero UI-Thread Contention Stall:** All manual UI submissions and `egui` frames (`Measure`, `Masseneigenschaften`, `AsyncPreviewWorker` dispatch, busy-frame redraw, `DesignTable` submit, and `Validierung abbrechen` click) complete in **`0.132–0.461 ms`** with **`0` OCCT lock acquisitions** on the UI thread.
> - **Zero Unwind Destructor Freeze:** Under a live `315.5–322.6 ms` OCCT hold, cancelling a job holding `2` live `BrepSolid`s completes unwind in **`0.143–0.467 ms`** (instead of stalling `~250–320 ms` in `~ShapeHandle()`), deferring all `2` drops into `BoundedRetireQueue` and auto-draining them on holder unlock (`explicit_drained = 0`, `pending = 0`).
> - **FIFO Fairness Without Starvation:** In Scenario 1, the sustained OCCT contender itself waited **`2,194.62 ms`** across its `24` holds (`4,334.60 ms` hold time) while short B-Rep queries (`9` contended waits, `709.42 ms` total = `~78.8 ms` avg wait), async surfacing preview, and final commit interleaved fairly.

---

## 4. Apples-to-Apples Quiet-Host Comparison of Existing C16/C17 Contention Probes

Executed solo (`--exact --nocapture`) on the **same quiet Apple M1 Max host** against the unmodified C16/C17 tests (`worker_motion_study_priority5_deterministic_cancel_under_occt_contention` and `c16_p5_app_deterministic_cancellation_under_occt_contention`), compared directly against Cycle 17's baseline recorded in [OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md §3.2](./OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md):

| Probe Target (`hainbuch-app`, `--release`, Solo Quiet Host) | Metric | Cycle 17 Before (`docs/...CYCLE17.md` §3.2) | Cycle 18B After (Run 3 Final / Range across 3 Solo Runs) | Delta (C17 → C18B) |
|---|---|---:|---:|---:|
| **`worker_motion_study_priority5_deterministic_cancel_under_occt_contention`** *(1× looping `project_hlr` contender)* | Wall (`libtest`) | `4.47 s` | **`0.08 s`** (`0.08–0.09 s`) | **`-98.2%` (`55.9×` faster)** |
| | `total_elapsed_ms` | `3,730.57 ms` | **`59.33 ms`** (`59.33–61.17 ms`) | **`-98.4%` (`62.9×` faster)** |
| | `base_build_ms` | `3,048.52 ms` | **`16.04 ms`** (`16.04–16.51 ms`) | **`-99.5%` (`190.1×` faster)** |
| | **`occt_mutex_wait_ms`** | **`3,697.59 ms`** | **`35.58 ms`** (`34.78–35.89 ms`) | **`-99.04%` (`103.9×` lower)** |
| | `compute_ms` | `32.98 ms` | `23.75 ms` (`23.75–25.28 ms`) | — *(OCCT compute unchanged)* |
| | **Wait Share / Wait÷Compute** | **`99.12%` (`112.1×`)** | **`59.97%` (`1.50×`)** (`1.38×–1.50×`) | **`112.1× → 1.50×` (`74.7×` reduction)** |
| | `kernel_contended_locks` / `kernel_total_wait_ms` | `29` / `4,452.67 ms` | `114` / `59.42 ms` (`58.86–61.31 ms`) | **`-98.7%` total kernel wait** |
| | `cancel_ui_ms` / `unwind_under_contention_ms` *(5 ms sleep-poll)* | `0.001 ms` / `7.51 ms` | `0.001 ms` / `7.51 ms` (`6.59–7.52 ms`) | Parity *(5 ms test poll loop)* |
| **`c16_p5_app_deterministic_cancellation_under_occt_contention`** *(1× looping `project_hlr` contender)* | Wall (`libtest`) | `0.58 s` | **`0.07 s`** (`0.07–0.07 s`) | **`-87.9%` (`8.3×` faster)** |
| | `total_elapsed_ms` | `541.43 ms` | **`35.09 ms`** (`35.09–35.81 ms`) | **`-93.5%` (`15.4×` faster)** |
| | `base_build_ms` | `465.27 ms` | **`5.69 ms`** (`5.63–5.79 ms`) | **`-98.8%` (`81.8×` faster)** |
| | **`occt_mutex_wait_ms`** | **`519.08 ms`** | **`22.46 ms`** (`22.46–23.09 ms`) | **`-95.67%` (`23.1×` lower)** |
| | `compute_ms` | `22.36 ms` | `12.63 ms` (`12.49–12.72 ms`) | — *(OCCT compute unchanged)* |
| | **Wait Share / Wait÷Compute** | **`95.87%` (`23.2×`)** | **`64.01%` (`1.78×`)** (`1.78×–1.83×`) | **`23.2× → 1.78×` (`13.0×` reduction)** |
| | `kernel_contended_locks` / `kernel_total_wait_ms` | `10` / `541.12 ms` | `80` / `35.22 ms` (`35.22–35.90 ms`) | **`-93.5%` total kernel wait** |
| | `cancel_ui_ms` / `unwind_under_contention_ms` *(5 ms sleep-poll)* | `0.068 ms` / `6.58 ms` | `0.074 ms` / `5.43 ms` (`5.43–6.44 ms`) | Parity *(5 ms test poll loop)* |

**Why `kernel_contended_locks` increased (`29 → 114` and `10 → 80`) while total wait dropped `93.5%–99.0%`:**
Under macOS libc++'s unfair `std::recursive_timed_mutex` in Cycle 17, the looping `project_hlr` contender repeatedly barged back into the lock via `try_lock()`, starving the motion study thread across only `10–29` multi-hundred-millisecond stalls (`519–3,698 ms`). Under `FairOcctMutex`, strict FIFO causes clean 1:1 alternation on every fine-grained OCCT call (`80–114` brief handoffs averaging `~0.3 ms` each instead of `~127 ms` starvation stalls), cutting wait/compute ratio from **`112.1× → 1.50×`** and **`23.2× → 1.78×`**.

*Note on `unwind_under_contention_ms` (`~5.4–7.5 ms`) in the untouched C16 probes:* Those tests intentionally remain unmodified for apples-to-apples fidelity and poll `while worker.active_thread_count() > 0 { std::thread::sleep(5ms); }`. When measured without sleep-polling jitter via `BackgroundWorker::wait_until_idle` (`pool_cvar`) in C18B Scenario 2 and the worker TLS probe, actual cancel+unwind reaction is **`0.143–0.467 ms`**.

---

## 5. Honest Platform, Scope & Real-Time Boundaries (Non-Claims)

1. **Headless `egui::Context::run` on macOS ARM64 Only:** All desktop tests run headlessly via `egui::Context::run` on `Apple M1 Max` (`macOS 26.4`). This report makes **no** claim of interactive OS windowing/winit/Metal-GPU frame pacing, human mouse-click qualification, or Linux/Windows desktop verification.
2. **No Hard Real-Time WCET Bound for Non-Interruptible OCCT Sub-Phases:** Once a thread enters an uninterruptible OpenCASCADE `7.9.3` critical section (`BRepExtrema_DistShapeShape`, `finalize_solid` / `BRepCheck_Analyzer`, `BRepOffsetAPI_MakePipeShell`, `STEPCAFControl_Writer/Reader`, `HLRBRep_Algo::Update/Hide`, or any of the `15` intentionally non-cancellable infallible query FFI calls documented in [OCCT_KERNEL_FAIRNESS_CYCLE18B.md §3.3](./OCCT_KERNEL_FAIRNESS_CYCLE18B.md)), queued FIFO waiters still wait up to the active holder's compute quantum plus queued FIFO peers ahead of them.
3. **Synchronous Document Commits Remain OCCT-Serialized:** While UI frames, Measure/Mass dialogs, `AsyncPreviewWorker` dispatch/cancel, and `BackgroundWorker` submit/cancel are strictly non-blocking (`0` UI OCCT locks, `< 0.5 ms`), synchronous document commits (`commit_pending_feature`, `DocumentController::rebuild`) still execute OCCT feature evaluation on the caller thread (`3,839.68 ms` under sustained contention in Scenario 1: `2,365.02 ms` FIFO wait + `1,431.03 ms` compute). Global OCCT mutual exclusion (`~1.0×` OCCT throughput) is intentionally preserved for OCCT `7.9.3` global state safety.
4. **No `10/10` Long-Run Soak Claim Here:** Full workspace `10/10` parallel `engineering_benchmarks` soak status remains explicitly tracked in [OCCT_KERNEL_FAIRNESS_CYCLE18B.md §6.4](./OCCT_KERNEL_FAIRNESS_CYCLE18B.md) (`7` runs still open).

---

## 6. Verification Gate Summary

- `rustfmt --edition 2021 --check` on `crates/hainbuch-app/src/document/worker.rs` and `crates/hainbuch-app/src/app.rs` → **PASS**
- `git diff --check` → **PASS (`0` whitespace/conflict issues)**
- Non-test Zero-Panic Audit (`unwrap()` / `expect()` / `panic!()` / `todo!()` / `unimplemented!()` / `unreachable!()` in non-test code of `crates/hainbuch-app/src/document/worker.rs` & `crates/hainbuch-app/src/app.rs`) → **`0` hits**
- Strict Clippy (`cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`) → **`0` warnings**
- Release Contention & C14–C18 Suite (`OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1`):
  - Targeted contention gate (`c18b_ c16_p5_ worker_motion_study_priority5`): **`5/5 PASS`**
  - Full C14–C18 + C18B + Worker parallel suite (`c14_ c15_ c16_ c17_ c18_ c18b_ worker_`): **`33/33 PASS`** (`104.57 s`)
