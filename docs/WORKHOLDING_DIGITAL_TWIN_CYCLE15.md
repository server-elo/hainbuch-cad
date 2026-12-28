# Cycle 15 — Precision Workholding Digital Twin, Honest OEM Provenance, Async Evidence Integrity & Manual Workflow (`Priorities 1–4`)

- **Branch:** `fix/v19-21-workholding-evidence-integrity`
- **Base Commit:** `0b81a095ff8a29ed49061af298ad82d7c0f2f513`
- **Host / Environment:** Apple M1 Max (macOS ARM64), `--release` (`opt-level=3`, ThinLTO), OpenCASCADE B-Rep kernel + Gmsh Tet10 FEM (`OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1`)
- **Companion Cycle 15 Report:**
  - UI/UX & Honest OEM Provenance (`workspaces/optimize.rs`): `docs/OPTIMIZE_UI_AND_OEM_UX_CYCLE15.md`
- **Owned Files (Worker, App Integration & Consolidated Cycle 15 Report):**
  - `crates/hainbuch-app/src/document/worker.rs`
  - `crates/hainbuch-app/src/app.rs`
  - `docs/WORKHOLDING_DIGITAL_TWIN_CYCLE15.md`

> **Scope & Authority Boundaries:** Multi-fidelity workholding screening, analytical envelopes, OCCT B-Rep validation, and Engineering Evidence Graph evaluation provide **digital engineering decision support and concept/design screening only**. They do **NOT** constitute real shop-floor manufacturing release, machine operating approval, or accredited physical test-rig certification. Physical clamping force measurement (DIN 6386), dynamic balancing machine testing (ISO 21940-11), verified manufacturer source datasheets, and qualified engineering sign-off remain mandatory for production/safety-critical release. No unmeasured commercial CAD superiority claims are made.

---

## 1. Baseline Reproduction on `0b81a095ff8a29ed49061af298ad82d7c0f2f513`

Before Cycle 15 edits, auditing `hainbuch-core` and `hainbuch-app` (`worker.rs`, `workspaces/optimize.rs`, `app.rs`) reproduced concrete baseline defects across all four priorities:

1. **Fabricated OEM Datasheet Defaults & Self-Hashed Provenance (`app.rs:896–939`, `engineering.rs:140–214`, `optimize.rs:93–96, 804–823`):**
   - `build_evidence_scenario()` in `app.rs:899–922` silently fabricated `product_family: "TOPlus"`, `product_revision: "Rev. 2026"`, `datasheet_ref: format!("DS-{}", opt.mfr_catalog_id)`, `max_axial_draw_force_n = 0.4 * max_clamping_force_n`, and `min/max_workpiece_od_mm = 4.0..120.0 mm`, then called `.with_computed_hash()` — self-hashing invented values into `spec_sha256` with **zero** real source file and passing `DigitalTwinRelease` / `AccreditedProductionRelease` `require_manufacturer_spec` with `0` `MANUFACTURER_SPEC*` violations.
   - `OptimizeAction::RunWorkholdingMultiFidelity` (`app.rs:2527–2529`) cloned `workholding_req` directly where `manufacturer_spec` stayed `None`, silently diverging from `EngineeringScenario`.
2. **Stage-1/2 OEM Filtering Gaps & Missing Screening vs Release Separation (`workholding.rs:360–537`):**
   - `operating_rpm = 8,000 > spec.max_rpm = 6,000` (while `manufacturer_max_rpm = 10,000`) leaked through Stage 1 (`132/144`) and Stage 2 (`77`) into `2` wasted Stage-3 B-Rep rebuilds (`verified = 0`).
   - `spec.max_axial_draw_force_n = 35 kN` leaked into Stage 2 (`77`) and filled both Top-K finalist slots with `56 kN` violators (`verified = 0`), starving valid `<= 35 kN` designs.
   - `structural_fem_load_case: None` left structural FEM unverified without clearly separating concept/analytical screening from policy-gated industrial release.
3. **Missing Frame-0 Scenario/OEM/Policy Freshness & Synchronous UI-Thread Execution (`app.rs:2275–2295, 2457–2544`):**
   - Editing RPM, torque, temperature, friction, workpiece dimensions/materials, limits, OEM binding, or policy without changing `mesh_revision` did **not** invalidate `evidence_graph` or `workholding_report` on Frame 0; raw `eg.release_allowed` still painted green `Freigabe=JA`, and Load stayed enabled.
   - `OptimizeAction::RefreshEvidenceGraph` and `OptimizeAction::RunWorkholdingMultiFidelity` executed full OCCT B-Rep rebuilds, multi-physics screening, and Evidence Graph evaluation synchronously on the UI thread with zero cancellation.
   - **Active-Document Evidence Corruption (`app.rs:2532–2535`):** `RunWorkholdingMultiFidelity` overwrote `self.workspaces.optimize.evidence_graph = Some(best.evidence_graph.clone())` — destroying the currently open document's Evidence Graph and FEM ledger with a candidate's graph before the user ever loaded the candidate.
   - On failed workholding runs (`Err(e)`), prior stale `workholding_report` remained installed and loadable.
4. **Unsafe Candidate Adoption (`app.rs:2545–2576`):**
   - `LoadBestWorkholdingCandidate` ignored `report.best_candidate_id` (searching `.find(|f| f.release_allowed)`), checked no freshness/staleness gate, ran no off-live B-Rep staging, and pushed an Undo snapshot **before** rebuilding the candidate document (corrupting Undo/document state on rebuild failure or no-op reload).

---

## 2. Cycle 15 Implementation — Consolidated Vorher / Nachher (`Priorities 1–4`)

### 2.1 Core OEM Provenance, Selective Invalidation & 3-Stage Workholding Parity (`hainbuch-core`)

| Area | Vorher (`0b81a09`) | Nachher (Cycle 15) |
|---|---|---|
| **OEM Provenance (`engineering.rs`, `evidence/`)** | Self-hashed `spec_sha256` accepted as verified datasheet with zero source file | Explicit `ManufacturerSpecProvenance::{UnverifiedLegacy, ManualAssumption, SyntheticTestFixture, VerifiedSourceDocument(VerifiedManufacturerDocument)}`; legacy JSON deserializes strictly as `UnverifiedLegacy` (never auto-re-attested); `from_verified_source_file` hashes real local file bytes via Cycle 13 bounded regular-file I/O (`read_regular_file_bounded_checked`) and verifies product family/code/revision match; `require_manufacturer_spec` policies fail closed with `MANUFACTURER_SPEC_PROVENANCE_UNVERIFIED` unless verified |
| **Selective Scenario Invalidation (`evidence/mod.rs`)** | No selective scenario-only invalidation helper; scenario drift either went undetected or risked discarding valid FEM | `EngineeringScenario::scenario_digest_sha256()`, `ValidationPolicy::policy_digest_sha256()`, `EvidenceWorkspaceIdentity`, and `EngineeringEvidenceGraph::invalidate_scenario_dependent_nodes(reason)` mark ONLY scenario-dependent nodes + `NODE_RELEASE_GATE` `Stale` while **preserving `NODE_STRUCTURAL_FEM` `Valid`** |
| **3-Stage Workholding Parity & Staging (`workholding.rs`)** | Stage 1/2 ignored stricter `manufacturer_spec` RPM/draw-force/clamping-force/OD bounds; no cancellation or off-live staging | Fail-closed `validate_requirements`; Stage 1 enforces `effective_max_rpm`, OEM OD range, and `max_axial_draw_force_n`; Stage 2 enforces `max_clamping_force_n` before Top-K; `WorkholdingFinalist` separates `screening_passed`, `fem_verified`, policy-evaluated `release_allowed`, `verification_level_label_de`, `policy_violations`; `WorkholdingOptimizationReport` stamped with `requirements_sha256`/`policy_digest_sha256` + exact `find_finalist`/`best_finalist`; cooperative `optimize_workholding_system_cancellable`; fail-closed `stage_workholding_candidate_off_live` |

### 2.2 Desktop UI & Honest OEM Provenance UX (`workspaces/optimize.rs`)

- Replaced `use_manufacturer_spec` + fabricated `Hainbuch GmbH` / `TOPlus-mini-65` defaults with explicit `OemSpecMode::{None, ManualAssumption, VerifiedSourceDocument}` (all OEM fields initialize empty/`0.0`).
- Exposed all 14 manual scenario/requirement inputs plus full OEM metadata and policy selection.
- Added immutable `OptimizeEvidenceIdentity` and `WorkholdingRunIdentity` evaluated by `evaluate_live_freshness` on Frame 0 before rendering banners or buttons.
- Replaced raw `eg.release_allowed` green coloring with 4-state policy-bound `EvidenceBannerStatus` (`AKTUELL / POLICY ERFUELLT`, `KONZEPT / ENTWURF (NICHT FREIGEGEBEN)`, `BLOCKIERT (POLICY NICHT ERFUELLT)`, `STALE / VERALTET — NICHT FREIGABEFAEHIG`) plus explicit `Nicht verifiziert:` gap callouts.
- Separated ranked candidate inspection from active `evidence_graph`, added explicit `Abbrechen` controls, and gated `Konzept-Kandidat uebernehmen (ohne Fertigungsfreigabe)` (`OptimizeAction::LoadWorkholdingCandidate(String)`).

### 2.3 Async Worker, App Freshness & Off-Live Atomic Adoption (`worker.rs`, `app.rs`)

| Capability | Vorher (`0b81a09`) | Nachher (Cycle 15) |
|---|---|---|
| **Single Source of Truth (`app.rs`)** | `build_evidence_scenario()` fabricated OEM fields; `RunWorkholdingMultiFidelity` dropped OEM spec (`None`) | Deleted all hardcoded `TOPlus`/`Rev. 2026`/`DS-`/`0.4×`/`4..120 mm` defaults; BOTH `EngineeringScenario` (`build_evidence_scenario()`) and `WorkholdingRequirements` (`effective_workholding_requirements()`) derive strictly from `OptimizeLabState::build_manufacturer_spec()` |
| **Local OEM File Binding (`app.rs`)** | Not supported | Wired `OptimizeAction::BindOemDatasheetFile(Option<String>)` (native file picker or explicit path via `bind_oem_datasheet_file_path`) and `ReverifyOemDatasheetFile`, surfacing SHA-256 verification errors cleanly with **0** model or Undo mutations |
| **Frame-0 Freshness & Selective Invalidation (`app.rs`)** | Checked only `policy_choice != prev_policy` *after* rendering `ui_optimize_lab` | `sync_optimize_freshness()` runs BEFORE and AFTER `ui_optimize_lab` in `show_optimize_panel` (and on every model/FEM/Undo/Redo/file-switch event via `sync_fem_and_evidence_freshness()` + `update()`): selectively calls `invalidate_scenario_dependent_nodes` when only scenario/OEM changed (**preserving `NODE_STRUCTURAL_FEM` `Valid`**), keeps stale policy switches blocked (never green), and immediately cancels superseded background jobs |
| **Off-UI-Thread Jobs (`worker.rs`, `app.rs`)** | Synchronous blocking calls on UI thread; no cancellation; `RunWorkholdingMultiFidelity` overwrote active `evidence_graph` | Added stamped `BackgroundResult::EvidenceGraphRefresh` and `BackgroundResult::WorkholdingOptimization` + `submit_evidence_graph_refresh` / `submit_workholding_optimization` reusing existing bounded worker pool & `ScopedOcctCancelGuard`/`CancellationToken` (leaving `FemAnalysis` and `DrawingGeneration` untouched). Tracked monotonic `evidence_job_generation`/`in_flight_evidence_job` and `workholding_job_generation`/`in_flight_workholding_job` with fail-closed harvest gates (`deliver_evidence_graph_result`, `deliver_workholding_report_result`) verifying generation + composite identity (catching same-`doc_name` different-model races) without consuming newer in-flight jobs. Active `evidence_graph` is **never** overwritten by workholding runs; failed workholding runs clear stale winners (`clear_workholding_report_on_error`); `active_evidence_envelope()` filters `g.part_name == self.ctrl.doc.name` |
| **Off-Live Staging & Atomic 1-Undo Adoption (`app.rs`)** | Untyped `LoadBestWorkholdingCandidate` pushed Undo before rebuild and ignored `best_candidate_id` | `load_workholding_candidate(candidate_id)` verifies live freshness, identity match, and exact `candidate_id` (`best_candidate_id` default, never first `release_allowed`), runs `stage_workholding_candidate_off_live` BEFORE touching live state, preserves `0` Undo on error or identical-`ContentHash` no-op, explicitly allows concept/draft adoption with clear `(ohne Fertigungsfreigabe / FEM nicht verifiziert)` labeling, and commits **EXACTLY ONE** atomic Undo snapshot + BVH/PMI/FEM/Drawing/Evidence resync |

---

## 3. Priority 4 — Integrated Manual Workholding Workflow & Deterministic Race Tests (`app.rs`)

Implemented and verified in `--release` inside `crates/hainbuch-app/src/app.rs` (`#[cfg(test)] mod tests`) with **ZERO AI/MCP** involvement:

1. **`c15_p2_p3_frame0_scenario_staleness_selective_fem_preservation_and_async_race_guards`:**
   - Attaches a live Schema v3 bound FEM solve (`NODE_STRUCTURAL_FEM == Valid`) + real async Workholding report (confirming active `evidence_graph` certificate SHA-256 is untouched by workholding runs).
   - Iterates 10 independent scenario/OEM mutations (`operating_rpm`, `cutting_torque`, `delta_temp_k`, `workpiece_friction_mu`, `friction_uncertainty_pct`, `workpiece_od`, `workpiece_material`, `min_wall_thickness_mm`, `max_runout_um`, `oem_spec_mode`) with **zero `mesh_revision` change**: proves Frame-0 `show_optimize_panel` immediately paints `STALE / VERALTET`, zero green `AKTUELL` badge, `release_decision.release_allowed == false`, Load disabled, `NODE_CLAMPING` & `NODE_RELEASE_GATE` flipped to `Stale`, and **`NODE_STRUCTURAL_FEM` preserved `Valid`** with intact graph certificate!
   - Proves policy switches while stale stay blocked (never green), and policy switches from fresh immediately flip both Evidence & Workholding to stale.
   - Proves deterministic late-result race rejection:
     - Same `doc_name` (`Hainbuch_Spannflansch_DN110`) with different parameter/B-Rep (`Flansch_H = 22 mm`) rejected fail-closed even with matching `doc_name`/`mesh_revision`/`job_generation`.
     - Late Evidence Result A (`gen_a < gen_b`) rejected without consuming active newer Evidence Job B (which subsequently polls to completion).
     - Late Workholding Result A rejected without consuming active newer Workholding Job B; old-policy late result rejected; failed run (`Err`) clears stale prior report & winner fail-closed.
   - Proves off-live staging fail-closed on non-existent candidate ID (`0` Undo, untouched doc), atomic `1` Undo adoption of valid concept candidate (`ohne Fertigungsfreigabe`), and `0` extra Undo on identical no-op reload.

2. **`c15_p4_integrated_manual_workholding_digital_twin_multiframe_egui_e2e`:**
   - Snapshots SHA-256 of every file under `examples/` before starting; copies `examples/spannflansch_dn110.hcad` into a disposable temp directory and opens via `open_part_or_project_path`.
   - Verifies clean unfabricated OEM defaults (`OemSpecMode::None`, empty product family/revision).
   - Configures manual requirements + `OemSpecMode::ManualAssumption` and runs async Evidence Graph refresh under `DigitalTwinRelease` -> proves fail-closed `MANUFACTURER_SPEC_PROVENANCE_UNVERIFIED`.
   - Tests missing datasheet path (fail-closed error, `0` Undo, model untouched), then binds a real synthetic local datasheet file via `OptimizeAction::BindOemDatasheetFile(Some(path))` (verifying exact 64-hex `source_document_sha256`, `0` Undo, tamper detection & clean recovery via `ReverifyOemDatasheetFile`).
   - Starts async `RunWorkholdingMultiFidelity`, verifies `Abbrechen` button painted in `egui`, cancels cleanly via `CancelBackgroundWorkholding`, edits requirements, verifies Frame-0 staleness & disabled Load button, then computes a fresh async Workholding report via `poll_background_worker_once()`.
   - Verifies active `evidence_graph` untouched before load, verified OEM spec propagated into `WorkholdingRequirements`, exact `best_finalist()`, honest `fem_verified == false`, and `nicht verifiziert` UI provenance.
   - Adopts the concept candidate via `LoadWorkholdingCandidate(best_id)` -> verifies exact `1` atomic Undo, concept toast (`ohne Fertigungsfreigabe`), mass match, Undo restoring original `spannflansch_dn110`, and Redo restoring exact adopted candidate.
   - Refreshes Evidence Graph on adopted candidate (`ConceptDraftNotReleased`), saves & reopens both `.hcad` and `.hcproj` via Cycle 13 safe I/O into fresh `HainbuchCadApp` instances, verifies exact `ContentHash`, B-Rep SHA-256, intact `evidence_graph`, and zero stale FEM/Drawing overlays.
   - Proves read-only `examples/` remained 100% byte-identical before vs after.

---

## 4. Native Binary Launch Check vs Headless `egui::Context::run` Verification

To keep verification boundaries strictly honest, native macOS launch verification and headless `egui::Context::run` testing are reported separately:

1. **Read-Only Native Binary Launch (`target/release/hainbuch-cad`, ZERO macOS TCC bypass):**
   - Built with `cargo build --release -p hainbuch-app` -> `target/release/hainbuch-cad` (`22M` Mach-O ARM64 release binary).
   - Launched directly without synthetic OS input injection or TCC screen/accessibility bypass:
     `NATIVE_LAUNCH alive_at_2_5s=True exit_after_sigterm=-15 stdout=b'' stderr=b''`.
   - *Limitation:* Because macOS TCC accessibility/screen-recording permissions are never bypassed, live Metal/wgpu OS window pointer/keyboard gestures are not driven by this launch check; it proves clean release linkage, startup initialization, and panic-free runtime survival.
2. **Headless Multi-Frame `egui::Context::run` Verification (`--release`):**
   - Exercises real `egui` widget trees, input controls, Frame-0 freshness evaluation, 4-state banners, disabled Load button gating, async `BackgroundWorker` polling/cancellation, off-live OCCT B-Rep staging, Undo/Redo, and Cycle 13 `.hcad`/`.hcproj` safe I/O deterministically in-process.
   - *Limitation:* Does not measure live macOS Metal/wgpu display-compositor frame pacing.

---

## 5. Consolidated Verification Matrix (Same-Host macOS ARM64 `--release`)

### 5.1 Static Gates & Scope Invariants

| Gate | Command / Scope | Result |
|---|---|---|
| **Formatting (`rustfmt`)** | `rustfmt --check crates/hainbuch-app/src/document/worker.rs crates/hainbuch-app/src/app.rs` (plus `optimize.rs` & all core files) | **PASS (`0` diffs)** |
| **Zero-Panic Non-Test Audit** | Non-test `worker.rs` (`1,316` lines), non-test `app.rs` (`10,809` lines), non-test `optimize.rs`, non-test core files | **PASS (`0` hits)** |
| **Strict Clippy (`hainbuch-core`)** | `cargo clippy -p hainbuch-core --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings)** |
| **Strict Clippy (`hainbuch-app`)** | `cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings, `0.20s`)** |
| **MCP Tool Count & Protected Paths** | `Cargo.toml`, `Cargo.lock`, `examples/`, `crates/hainbuch-agent/`, `crates/hainbuch-sketch/`, Cycle 12 `drawing.rs`, Cycle 13 `fem.rs`, Cycle 14 `sketch_2d.rs` / `commands/` untouched | **PASS (exact `36` MCP tools, `0` protected-path diffs)** |

### 5.2 Consolidated `--release` Test Results

| Suite | Command | Result | Highlights |
|---|---|---|---|
| **Core Priorities 1–3 (`hainbuch-core`)** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release -p hainbuch-core ...` | **PASS (`76/76` targeted suites)** | `workholding_evidence_integrity_lab` `3/3` (`1.17s`), `workholding::` `1/1`, `engineering::` `1/1`, `evidence::` `9/9`, `independent_validation_lab` `28/28`, `fem_model_binding_lab` `21/21`, `design_to_evidence_workflow_lab` `2/2`, `document_roundtrip_safety_lab` `5/5`, `engineering_benchmarks` (`bench33/34/35/39/40/41/55`) `7/7` (`bench55` Tet10 `266.74 ms < 10,000 ms`) |
| **UI Priorities 1–3 (`workspaces::optimize`)** | `OMP_NUM_THREADS=1 cargo test --release -p hainbuch-app workspaces::optimize::` | **PASS (`6/6`, `25.20s`)** | Honest `OemSpecMode`, 16-mutation Frame-0 staleness, 4-state `EvidenceBannerStatus`, candidate selection & Load/Cancel gating |
| **Worker + App Cycle 15 (`worker.rs`, `app.rs`)** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app -- c15_p worker_stamps_evidence_graph_refresh worker_stamps_workholding_optimization` | **PASS (`4/4`, `35.69s`)** | Stamped async Evidence & Workholding jobs, cooperative cancel, selective `NODE_STRUCTURAL_FEM` preservation, same-name/different-model race guard, full manual E2E with `.hcad`/`.hcproj` roundtrip |
| **Full `hainbuch-app` Suite (Cycle 11 + 12 + 13 + 14 + 15)** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app` | **PASS (`212 passed; 0 failed; 0 ignored`, `385.58s`)** | 100% preservation of all 204 Cycle 11/12/13/14 tests + all 8 new Cycle 15 UI/Worker/App tests |

---

## 6. Honest Residual Limits

1. **No Physical Machine or Shop-Floor Release:** Even when `OemSpecMode::VerifiedSourceDocument` binds a real SHA-256-verified local datasheet file and structural FEM is attached, `ValidationLevel::NumericalSimulation` remains below `ValidationLevel::PhysicallyValidated`. Policies requiring calibrated physical clamping/balancing test-rig records (`IndustrialRelease`, `SafetyCriticalProduction`, `AccreditedProductionRelease`, `AccreditedLabSignedRelease`, `DigitalTwinRelease`) remain fail-closed blocked until verified physical measurements are recorded.
2. **Stage-3 Workholding Candidates Remain Unverified by Structural FEM:** Multi-fidelity Stage-3 screening runs analytical/nonlinear clamping, wall-thickness, 2-plane balancing, 4-DOF Campbell, and 3D TIR Monte-Carlo on real OCCT B-Rep solids (`structural_fem_load_case: None`). Candidates explicitly display `fem_verified == false` (`"FEM: nicht verifiziert"`) and are adopted strictly as concept/draft 3D models (`"ohne Fertigungsfreigabe"`).
3. **Single-Slot Background Worker:** `BackgroundWorker` executes one foreground job channel at a time (with bounded `<= 4` thread cap for cancelled uncooperative jobs and latest-wins backpressure). Starting a Workholding run while an uncancelled FEM job is active returns an explicit busy notice rather than silently cancelling the active FEM solve.
4. **No Remote Commit/Push or Hosted CI Execution Claim:** Local macOS ARM64 `--release` verification only; no hosted Linux/Windows/macOS CI check-runs are claimed.
