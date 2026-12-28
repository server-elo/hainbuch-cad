# Cycle 17 — Manual Configurations & CSV Design-Table Integrity, Off-Live Staged Validation, Async Worker, Cross-Workspace Stale Gates & Multi-Frame E2E (`Priorities 1–4`)

- **Branch:** `fix/v19-23-manual-configurations-integrity`
- **Base Commit:** `53835f41f825125e63398c4794d7df16c1516223`
- **Host / Environment:** Apple M1 Max (macOS ARM64), `--release` (`opt-level=3`, ThinLTO), OpenCASCADE B-Rep kernel + Gmsh Tet10 FEM (`OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1`)
- **Companion Cycle 17 Report:**
  - UI/UX & Staged Transactions (`transactions.rs`, `feature_manager.rs`, `manager_tabs.rs`): `docs/CONFIGURATIONS_UI_AND_TRANSACTIONS_CYCLE17.md`
- **Owned Files (Async Worker, Authoritative App Wiring & Consolidated Cycle 17 Report):**
  - `crates/hainbuch-app/src/document/worker.rs`
  - `crates/hainbuch-app/src/app.rs`
  - `docs/MANUAL_CONFIGURATIONS_INTEGRITY_CYCLE17.md`
- **Partner Files Consolidated Here (Priorities 1–3 Core, Transactions & UI):**
  - `crates/hainbuch-core/src/design_table.rs`
  - `crates/hainbuch-core/tests/design_table_integrity_lab.rs`
  - `crates/hainbuch-app/src/document/transactions.rs`
  - `crates/hainbuch-app/src/ui/feature_manager.rs`
  - `crates/hainbuch-app/src/ui/manager_tabs.rs`
  - `docs/CONFIGURATIONS_UI_AND_TRANSACTIONS_CYCLE17.md`

> **Scope & Authority Boundaries:** Staged off-live B-Rep/TNP/Sketch configuration validation, bounded RFC 4180 CSV design-table parsing, atomic 1-Undo transactions, and selective cross-workspace stale synchronization establish **geometric, topological, and transactional integrity inside the CAD application only**. Passing staged validation or switching configurations cleanly does **NOT** constitute real OEM product approval, industrial manufacturing release, structural certification, or shop-floor workholding qualification. No fabricated OEM specs and no unmeasured SolidWorks, Siemens NX, or commercial CAD superiority claims are made.

---

## 1. Baseline Reproduction on Untouched `53835f41f825125e63398c4794d7df16c1516223`

Before Cycle 17 edits, auditing `hainbuch-core` (`design_table.rs`) and `hainbuch-app` (`transactions.rs`, `feature_manager.rs`, `manager_tabs.rs`, `app.rs`) reproduced concrete failures across all four priorities:

1. **Loose CSV Parsing, Silent Truncation & Silent Collisions (`design_table.rs:45–74, 247, 272–398, 504–510`):**
   - `parse_csv_line` silently accepted unclosed quotes (`"DN110,110` -> `Ok` with corrupted name), blindly trimmed quoted strings (`"  DN110_Padded  "`), and `.lines()` split multiline quoted cells (`"Line1\nLine2",110`) into corrupted rows.
   - Ragged rows (`ShortRow,110`, or unquoted decimal comma `CommaDecimal,110,18,5`) returned `Ok`, silently dropping trailing cells or padding missing columns.
   - Duplicate header columns (`Flansch_H,flansch_h`, duplicate `$MATERIAL`/`$SUPPRESS`) and duplicate configuration row names silently overwrote earlier entries via `HashMap` / `iter_mut().find(...)`.
   - Unknown `$MATERIAL` (`Unobtainium`) and invalid `$SUPPRESS` values (`MAYBE`) emitted warnings only and still succeeded.
2. **No Staged Off-Live B-Rep/TNP/Sketch Verification & Divergent Suppression Cascade (`design_table.rs:403–490`):**
   - Geometrically impossible positive parameters (e.g. `Verrundung_R = 80.0` on the DN110 flange) passed expression validation without off-live OCCT B-Rep rebuild, only failing after mutation with `DiagCode::Kernel`.
   - `design_table.rs:435` called `DependencyGraph::suppression_cascade` without TNP (`[]`), diverging from `document/mod.rs:1827` (`suppression_cascade_with_tnp` -> `[5]`).
   - Invalid C14 sketch constraints and TNP reference losses were not checked during CSV staging or configuration switching.
3. **Unstaged Mutations, Duplicate Direct File I/O & `len() + 1` Collisions (`transactions.rs:481–517`, `feature_manager.rs:281–394`, `manager_tabs.rs:880–1030`, `app.rs:6448–6515, 10725–10746`):**
   - `activate_configuration_with_undo` mutated `ctrl.doc` and pushed Undo *before* rebuilding; broken variants corrupted live document & Undo state.
   - `RibbonAction::SaveNewConfiguration` (`app.rs:6448`), `feature_manager.rs:318`, and `manager_tabs.rs` used `configurations.len() + 1` naming — deleting `"Konfig 1"` while `"Konfig 2"` existed caused silent overwrite of `"Konfig 2"`.
   - Both `app.rs:6469, 6485` and `feature_manager.rs:338, 361` performed direct `std::fs::write` / `std::fs::read_to_string` (bypassing Cycle 13 atomic durable write and bounded regular-file read guards) and ran synchronous CSV import on the UI thread with zero preview, zero per-row diagnostics, and zero replacement confirmation.
   - `feature_manager.rs` and `manager_tabs.rs` called `ctrl.activate_configuration_with_undo` + `ctrl.rebuild()` directly inside UI rendering without informing `app.rs`, skipping BVH rebuild and leaving FEM, 2D Drawing, Evidence Graph, Optimize/Workholding, and linked Assembly/Motion workspaces stale without notification (`app.rs:6456–6502` also omitted `sync_pmi_from_part_to_drawing`, `sync_fem_and_evidence_freshness`, `sync_optimize_freshness`, `bvh` rebuild, and linked assembly sync).

---

## 2. Consolidated Cycle 17 Implementation — Vorher / Nachher (`Priorities 1–4`)

### 2.1 Bounded RFC 4180 CSV Engine & Off-Live Staged Validation (`crates/hainbuch-core/src/design_table.rs`)

| Area | Vorher (`53835f4`) | Nachher (Cycle 17) |
|---|---|---|
| **Bounded RFC 4180 Parser & Safe I/O** | `.lines()` + `parse_csv_line`; unbounded reads; direct `std::fs` in callers | Character-state-machine RFC 4180 parser with hard limits (`MAX_DESIGN_TABLE_CSV_BYTES = 16 MiB`, `MAX_DESIGN_TABLE_ROWS = 4,096`, `MAX_DESIGN_TABLE_COLS = 512`, `MAX_DESIGN_TABLE_CELL_BYTES = 64 KiB`), BOM/CRLF/multiline/`""`/verbatim quoted whitespace/`#` comments outside quotes, fail-closed unclosed/stray/trailing quotes & exact row width, plus Cycle 13 safe I/O (`export_configurations_csv_checked`, `export_configurations_csv_to_file`, `read_configurations_csv_file_bounded`) |
| **Delimiter, Locale & Collision Policies** | Implicit comma/semicolon guess; silent overwrites & warning-only unknown material/suppress | Explicit `DesignTableDelimiterPolicy::{Auto, Comma, Semicolon}`, `DesignTableDecimalLocale::{DotOnly, AllowCommaUnderSemicolon}` (preserving multi-arg functions like `min(10,20)`), 4 `DesignTableReplacePolicy` modes (`RequireExplicitConfirmation`, `RejectExisting`, `ReplaceExisting`, `AppendNewOnly`), hard structured `DesignTableDiagnostic` errors on duplicate headers/rows, unknown `$MATERIAL`, invalid `$SUPPRESS`, ambiguous/missing targets, and `next_unique_configuration_name` |
| **Off-Live Staged Validation & Activation** | Expression-only check; `suppression_cascade` without TNP; live mutation on switch | `DesignTableRequestIdentity` (document JSON + B-Rep SHA-256 + CSV SHA-256 + options), `DesignTableRowValidation`, `StagedDesignTableBatch`, `stage_design_table_csv_cancellable` (TNP-aware `suppression_cascade_with_tnp`, real OCCT rebuild per row under `ScopedOcctCancelGuard`, solid/error/C14-sketch/TNP/finite checks), `apply_staged_design_table_batch` (identity/replace/all-or-nothing gate), and `stage_configuration_activation_off_live` -> `StagedConfigActivation` |

### 2.2 Off-Live Transactions & Read-Only Intent UI (`transactions.rs`, `feature_manager.rs`, `manager_tabs.rs`)

- **`transactions.rs`**: Added `activate_configuration_staged_with_undo` (installs precomputed `staged.build` without a redundant 2nd OCCT rebuild; `1` Undo on valid change, `0` Undo & untouched doc/solid/mesh/TNP/dirty on error or no-op), `save_new_configuration_with_undo` (collision-free `next_unique_configuration_name`, rejects empty/control-char/case-insensitive duplicates), `duplicate_configuration_with_undo`, and `apply_staged_design_table_with_undo` (`0` Undo on error/drift/unconfirmed replace/no-op, `1` Undo on commit, direct `rebuilt_if_active_changed` install without redundant rebuild).
- **`feature_manager.rs`**: Removed all direct `std::fs`, `rfd`, `activate_configuration_with_undo`, `rebuild()`, and `len() + 1` code; emits `FeatureTreeAction::{ActivateConfiguration, SaveNewConfiguration, ExportConfigCsv, ImportConfigCsv}` + unambiguous `(Keine / Basis)` active label.
- **`manager_tabs.rs`**: Made `draw_configuration_manager_contents` strictly read-only (`&DocumentController`) emitting `ConfigManagerAction` intents only; added `DesignTableUiState` with Frame-0 pre-render `sync_freshness(&ctrl.doc, ctrl.solid.as_ref())`, per-row preview table (`Zeile`, `Konfiguration` + `Ersetzt`/`[Aktiv]`, `OK`/`FEHLER`, volume/mass or exact error), running badge + `Validierung abbrechen`, explicit `Bestehende Konfigurationen ersetzen bestaetigen` checkbox, fail-closed `Gueltige Tabelle atomar uebernehmen (1 Undo)`, and 0-mutation `Vorschau verwerfen`. See `docs/CONFIGURATIONS_UI_AND_TRANSACTIONS_CYCLE17.md`.

### 2.3 Stamped Async Worker, Authoritative App Wiring & Selective Cross-Workspace Stale Gates (`worker.rs`, `app.rs`)

| Capability | Vorher (`53835f4`) | Nachher (Cycle 17) |
|---|---|---|
| **Background Worker (`worker.rs`)** | No async Design-Table job | Added `BackgroundResult::DesignTableValidation { doc_name, job_generation, captured_identity, batch: Box<StagedDesignTableBatch> }` + `submit_design_table_validation(...)` reusing the bounded pool (`<= 4` threads) + `CancellationToken` + `ScopedOcctCancelGuard` (ZERO edits to FEM/Drawing/Evidence/Workholding/Motion jobs!). Added `#[cfg(test)] DesignTableJobTestGate` + `submit_design_table_validation_with_test_gate(...)` for deterministic barrier race tests |
| **Unified Authoritative App Paths (`app.rs`)** | 3 divergent code paths (`RibbonAction`, `FeatureTreeAction`, `ConfigManagerAction`) with direct `std::fs`, sync import, and missing stale sync | Routed ALL 3 entry points through ONE authoritative method set on `HainbuchCadApp`: `save_new_configuration_checked`, `duplicate_configuration_checked`, `delete_configuration_checked`, `activate_configuration_checked`, `export_config_csv_to_path` (Cycle 13 atomic write), `start_design_table_csv_validation_from_path` (Cycle 13 bounded read) / `start_design_table_csv_validation_str`, `cancel_design_table_validation`, `deliver_design_table_validation_result` (fail-closed generation + live identity harvest that NEVER consumes a newer `in_flight_design_table_job`), `commit_staged_design_table`, and `discard_staged_design_table` |
| **Selective Cross-Workspace Stale Sync (`app.rs`)** | No stale sync after config switch or CSV commit | `sync_after_configuration_geometry_change()` executes immediately whenever `geometry_changed == true`: rebuilds `self.bvh`, invalidates `pending_cmd` preview, syncs `parameters`, calls `sync_pmi_from_part_to_drawing()` (2D Drawing STALE), `sync_fem_and_evidence_freshness()` (FEM & Evidence STALE), `sync_optimize_freshness()` (Workholding/Optimize STALE), and selectively syncs `workspaces.assembly` / Motion ONLY when an embedded or file-linked component matches the edited part (leaving independent unrelated assembly/motion studies 100% intact). Inactive-only CSV commits (`active_geometry_changed == false`) skip geometry invalidation and preserve valid FEM/Drawing/Evidence/Motion state |
| **Lifecycle Cancel & Frame-0 Drift (`app.rs`)** | None | Undo, UndoSteps, Redo (both Ribbon & `Ctrl+Z`/`Ctrl+Y`), document open/switch (`clear_analysis_overlays_keep_temp_dir`), parameter edits, feature commits/deletions, optimizer mutations, material appearance edits, and per-frame `update()` immediately bump `design_table.job_generation`, cancel in-flight validation jobs, and mark staged previews STALE on Frame 0 |

---

## 3. Vorher / Nachher Same-Host Performance Telemetry (macOS ARM64 `--release`)

Measured on the same host (Apple M1 Max, macOS ARM64, `--release`, `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1`, `--test-threads=1`) on the synthetic 3-variant DN110/DN140 flange family (`DN110_Standard`, `DN140_Heavy`, `DN140_Alu_NoHoles`) via `c17_p4_integrated_manual_configurations_multiframe_egui_e2e`:

| Metric | Vorher: Synchronous UI-Thread Validation (`stage_design_table_csv_cancellable`) | Nachher: Async Non-Blocking UI Submit (`start_design_table_csv_validation_str`) | UI Frame Impact |
|---|---|---|---|
| **3-Variant Flange Family UI Block / Submit** | **`1,669.51 ms`** (`556.48 ms/variant`, ~100× a 16.67 ms 60 Hz frame) | **`p50 = 0.072 ms`**, **`p95 = 0.129 ms`** (`7` samples: `0.129, 0.080, 0.072, 0.070, 0.070, 0.072, 0.072 ms`) | **~12,940× reduction** in UI thread block (`< 0.8%` of a 60 Hz frame) |

---

## 4. Priority 4 — Integrated Manual Multi-Frame `egui::Context::run` E2E & Barrier Race Suite (`worker.rs`, `app.rs`)

Implemented in `--release` with **ZERO AI/MCP** involvement and read-only `examples/` SHA-256 verification:

1. **`worker_stamps_design_table_validation_and_deterministic_barrier_race_and_cancel` (`worker.rs`):**
   - Holds Job A deterministically at post-compute `DesignTableJobTestGate`, cancels, releases -> proves A is never delivered.
   - Holds Job A2 at pre-compute gate, cancels & supersedes with Job B -> proves ONLY Job B (`job_generation = 503`, `captured_identity`, `all_valid`, `2` rows, `staged_doc.is_some()`) completes and `active_thread_count() == 0` on drop.
2. **`c17_p4_integrated_manual_configurations_multiframe_egui_e2e` (`app.rs`):**
   - **Mixed Valid + Invalid CSV & Invalid Sketch:** Async validation of `DN110_OK`, `DN110_BadFillet` (`Verrundung_R = 80.0`), and `DN110_BadMat` (`Unobtainium`) via Cycle 13 bounded file read -> multi-frame `egui` renders running state, per-row `OK`/`FEHLER`, and `UEBERNAHME GESPERRT` (never `GUELTIG`). Failed commit & `DiscardDesignTablePreview` push `0` Undo and leave `PartDocument` `ContentHash`, solid, FEM (`CurrentVerified`), 2D Drawing (`is_current`), Evidence (`Valid`), and Motion (`VerifiedRange`) 100% untouched. Separate contradictory-sketch CSV test verifies C14 sketch conflict rejection (`0` Undo, untouched doc).
   - **Vorher/Nachher Metrics:** Records synchronous block (`1,669.51 ms`, `556.48 ms/variant`) vs async `UI submit p95` (`0.129 ms`).
   - **Inactive-Only CSV Commit & 1-Undo/1-Redo:** Imports 3 inactive variants (`DN110_Standard`, `DN140_Heavy`, `DN140_Alu_NoHoles`) with `active_geometry_changed == false`, exact `1` Undo / `1` Redo, unchanged `mesh_revision`, and preserves valid FEM, 2D Drawing, Evidence, and Motion.
   - **Explicit Replace Confirmation:** Replacing existing `DN140_Heavy` renders `Ersetzt` badge & confirmation checkbox; commit fails closed (`0` Undo) while unchecked, succeeds with `1` Undo once explicitly confirmed.
   - **Manual Variant Switching, Analytical Volume/Mass, 2D Drawing & TNP Continuity, Selective Stale Sync:**
     - `DN140_Heavy` (`Flansch_D = 140`, `Flansch_H = 24`, `Nabe_H = 34`, `42CrMo4`): verified bbox `140 mm × 58 mm`, analytical Steel density mass, immediate FEM & 2D Drawing STALE flip, independent unrelated Assembly/Motion preserved `VerifiedRange`, and regenerated 2D Drawing associative dimensions (`140 mm`, `58 mm`) with zero TNP missing/ambiguous errors.
     - `DN140_Alu_NoHoles` (`Aluminum6061`, `$SUPPRESS:Lochkreis1 = S`) via `FeatureTreeAction::ActivateConfiguration`: verified exact analytical 6× M10 bolt-hole volume delta (`6 * π * 5.25² * 24 = 12,468.98 mm³` within `< 2.0 mm³`) and analytical Aluminum6061 mass (`< 1e-3 g`).
     - Linked Assembly embedding `Hainbuch_Spannflansch_DN110`: verified switching `DN140_Alu_NoHoles` -> `DN110_Standard` immediately flips linked Motion STALE on Frame 0, supports exact `1` Undo / `1` Redo, and no-op re-activation pushes `0` Undo.
   - **Cycle 13 Safe I/O & Read-Only `examples/`:** Verifies atomic `.csv` export + bounded reread, `.hcad` & `.hcproj` save + cold reopen (exact `ContentHash`, all 4 configurations, clean switch on reopened document), and byte-identical `examples/` SHA-256 snapshot.
3. **`c17_p4_deterministic_barrier_race_and_lifecycle_cancel` (`app.rs`):**
   - Deterministic `DesignTableJobTestGate` races (zero sleep as sole synchronization):
     - Parameter edit while Job A is held at post-compute barrier -> immediate cancel & generation bump; late Result A rejected fail-closed (both old gen and mismatched identity).
     - Active newer Job B held at pre-compute barrier while real late Result A arrives -> rejects A **without consuming or clearing `in_flight_design_table_job` for Job B**; releasing B completes cleanly.
     - Parameter edit while Preview B is open -> Frame-0 `VERALTET / STALE — NEUPRUEFUNG ERFORDERLICH` banner & blocked commit (`0` Undo).
     - Part Undo while Job C is held at barrier -> immediate cancel & generation bump.
     - Document switch via `.hcad` open while Job D is held at barrier -> immediate cancel & preview clear.
     - Collision-free naming after deleting `Konfig 1` across `RibbonAction` & `FeatureTreeAction`, plus off-live broken config rollback (`0` Undo).

---

## 5. Native Binary Launch Check vs Headless `egui::Context::run` Verification

Native binary launch and headless `egui::Context::run` verification are reported separately and honestly:

1. **Read-Only Native Binary Launch (`target/release/hainbuch-cad`, ZERO macOS TCC bypass):**
   - Built via `cargo build --release -p hainbuch-app` (`1m 28s`) -> `target/release/hainbuch-cad` (`22.3 MB` Mach-O ARM64 release binary).
   - Launched directly without synthetic OS input injection or macOS TCC screen-recording/accessibility bypass:
     `NATIVE_LAUNCH size_mb=22.3 alive_at_2_5s=True exit_after_sigterm=-15 stdout=b'' stderr=b''`.
   - *Limitation:* Live macOS Metal/wgpu OS window pointer/keyboard input is not driven without TCC bypass; this check verifies clean release linkage, startup initialization, and panic-free runtime survival.
2. **Headless Multi-Frame `egui::Context::run` Verification (`--release`):**
   - Deterministically verifies painted widget labels, running/cancel/stale/invalid/valid banners, replace confirmation gating, async `BackgroundWorker` barrier races, atomic 1-Undo transactions, analytical B-Rep volumes/masses, 2D associative drawing & TNP continuity, selective cross-workspace stale sync, and Cycle 13 `.csv`/`.hcad`/`.hcproj` roundtrip in-process.
   - *Limitation:* Does not measure live macOS Metal/wgpu compositor frame pacing.

---

## 6. Consolidated Verification Matrix (Same-Host macOS ARM64 `--release`)

### 6.1 Static Gates & Scope Invariants

| Gate | Command / Scope | Result |
|---|---|---|
| **Formatting (`rustfmt`)** | `rustfmt --check` on `worker.rs`, `app.rs` (plus `design_table.rs`, `design_table_integrity_lab.rs`, `transactions.rs`, `feature_manager.rs`, `manager_tabs.rs`) | **PASS (`0` diffs)** |
| **Whitespace / Patch Hygiene** | `git diff --check` | **PASS (`0` errors)** |
| **Zero-Panic Non-Test Audit** | Non-test `worker.rs` (`1,638` lines), non-test `app.rs` (`11,941` lines), plus `design_table.rs`, `transactions.rs`, `feature_manager.rs`, `manager_tabs.rs` | **PASS (`0` hits)** |
| **Strict Clippy (`hainbuch-core`)** | `cargo clippy -p hainbuch-core --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings)** |
| **Strict Clippy (`hainbuch-app`)** | `cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings, `1.46s`)** |
| **Protected Paths & MCP Tool Count** | `Cargo.toml`, `Cargo.lock`, `examples/`, `crates/hainbuch-agent/`, `crates/hainbuch-sketch/`, `crates/hainbuch-app/src/workspaces/*`, Cycle 12–16 safety gates untouched; `cargo test --release -p hainbuch-agent --test docs_consistency` | **PASS (exact `36` MCP tools, `0` protected-path diffs)** |

### 6.2 Consolidated `--release` Test Results

| Suite | Command | Result | Highlights |
|---|---|---|---|
| **Core Design-Table Integrity Lab (`hainbuch-core`)** | `cargo test --release -p hainbuch-core --test design_table_integrity_lab` + `design_table::tests` | **PASS (`13/13` + `2/2`)** | RFC 4180 parser, locale/delimiter policies, duplicate/unknown rejections, Cycle 13 safe I/O, impossible Fillet/TNP/sketch staged rejection, cancel, replace gate, off-live activation |
| **Core & Agent Regression Labs** | `industrial_cad_lab` (`10/10`), `tnp_edit_sequences` (`18/18`), `hainbuch-agent` design-table & rollback tests (`3/3`) | **PASS (`31/31`)** | 100% preservation of existing core, TNP, and MCP design-table callers |
| **Priority 3 UI & Transactions Suite (`hainbuch-app`)** | `OMP_NUM_THREADS=1 cargo test --release -p hainbuch-app -- document::transactions::tests ui::feature_manager::tests ui::manager_tabs::tests --test-threads=1` | **PASS (`25/25`, `91.43s`)** | `transactions::tests` `12/12` (+3), `feature_manager::tests` `5/5` (+1), `manager_tabs::tests` `8/8` (+3) |
| **Priority 4 Worker + App E2E & Barrier Races (Solo)** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app -- --nocapture --test-threads=1 worker_stamps_design_table_validation_and_deterministic_barrier_race_and_cancel c17_p4_integrated_manual_configurations_multiframe_egui_e2e c17_p4_deterministic_barrier_race_and_lifecycle_cancel` | **PASS (`3/3`, `60.91s`)** | `sync_baseline_block_ms = 1,669.51 ms` (`556.48 ms/variant`) vs async `UI submit p95 = 0.129 ms`, analytical volume/mass & 6× M10 hole delta, 2D drawing & TNP continuity, selective stale sync, barrier races, `.csv`/`.hcad`/`.hcproj` roundtrip |
| **Full `hainbuch-app` Suite (Cycle 11–17)** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app` | **PASS (`231 passed; 0 failed; 0 ignored`, `485.38s`)** | 100% preservation of all `221` Cycle 11–16 tests + all `10` new Cycle 17 UI/Transactions/Worker/App tests |

---

## 7. Honest Residual Limits

1. **Geometric & Transactional Consistency Only (Not Industrial Release):** Staged off-live B-Rep/TNP/Sketch validation proves that every configuration row builds a valid, finite, error-free OCCT solid without mutating live state on error; it does not certify structural margins, fatigue, manufacturing tolerances, clamping forces, or OEM compliance for any variant until downstream engineering verification is executed on that active variant.
2. **Full-Document Provenance Hashing in Cycle 12/13 FEM & Drawing Workspaces:** Inactive-only configuration additions (`active_geometry_changed == false`) do not trigger redundant 3D rebuilds or cross-workspace invalidations from `app.rs` (preserving current FEM, 2D Drawing, Evidence, and Motion state in-place). Because untouched Cycle 12 `DrawingStateIdentity` and Cycle 13 `FemWorkspaceIdentity` cryptographically hash full `PartDocument` JSON (including `configurations` metadata) when `ui_fem` / `ui_drawing` actively re-evaluates live identity, opening those tabs after adding metadata-only configurations will conservatively flag a document-JSON hash change until regenerated/re-verified — intentionally preserving Cycle 12/13 tamper-detection guarantees untouched.
3. **Global `g_occt_kernel_mutex` Parallel Contention:** While Cycle 17 moves multi-variant OCCT validation completely off the UI thread (`UI submit p95 = 0.129 ms`) with cooperative `ScopedOcctCancelGuard` cancellation, wall-clock validation throughput under heavy parallel OCCT contention remains serialized by `g_occt_kernel_mutex` (test polling timeouts were set conservatively to `120–180 s` to avoid false timeouts under 10-thread parallel `cargo test`).
4. **Local macOS ARM64 Verification Only:** Verified locally on Apple M1 Max macOS ARM64 `--release`; uncommitted per Cycle 17 coordination rules, with no remote push or hosted Linux/Windows/macOS CI check-runs claimed.
