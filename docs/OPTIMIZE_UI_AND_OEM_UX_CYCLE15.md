# Cycle 15 — Optimize Lab UI, Honest OEM Provenance UX & Frame-0 Freshness

> **Scope & Authority Notice:** Multi-fidelity workholding screening and analytical/B-Rep checks in `CenterMode::Optimize` provide digital concept/design screening and engineering decision support. They do **NOT** constitute real shop-floor manufacturing release, machine operating approval, or accredited physical test-rig validation (DIN 6386 clamping gauge, ISO 21940-11 balancing machine, or verified OEM manufacturer datasheet sign-off remain mandatory for production/safety-critical release policies).

---

## 1. Baseline Audit on `0b81a095ff8a29ed49061af298ad82d7c0f2f513`

Full audit of `crates/hainbuch-app/src/workspaces/optimize.rs` (`L1–1263`) identified five concrete UI/UX and freshness-integrity defects on the untouched baseline:

1. **Misleading OEM Checkbox & Fabricated Defaults (`optimize.rs:93–96, 122–125, 804–823`):**
   - `OptimizeLabState` stored only `use_manufacturer_spec: bool`, pre-filled `mfr_vendor = "Hainbuch GmbH"`, `mfr_catalog_id = "TOPlus-mini-65"`, and `mfr_max_force_kn = 110.0`.
   - The checkbox label `"Hersteller-Datenblatt binden"` (`L804`) implied binding a verified manufacturer datasheet while downstream wiring silently fabricated `product_family: "TOPlus"`, `product_revision: "Rev. 2026"`, `datasheet_ref: "DS-..."`, `max_axial_draw_force_n: 0.4 * max_clamping_force`, and `4..120 mm` workpiece bounds, self-hashing them into `spec_sha256` with zero external source file.
   - `workholding_req.manufacturer_spec` was left untouched (`None`), creating silent divergence between Evidence Graph checks and Workholding Optimization runs.
2. **Incomplete Manual Scenario & Requirements Controls (`optimize.rs:788–849`):**
   - Only four workholding inputs were exposed in the UI (`operating_rpm`, `manufacturer_max_rpm`, `min_clamping_force_kn`, `max_mass_kg`).
   - Engineers could not edit `cutting_torque`, `delta_temp_k`, `workpiece_friction_mu`, `friction_uncertainty_pct`, `workpiece_od`, `workpiece_id`, `workpiece_material`, `chuck_material`, `min_wall_thickness_mm`, or `max_runout_um` in the UI.
3. **Zero Frame-0 Staleness Tracking for Scenario, OEM, Policy & Workholding Reports (`optimize.rs:851–948`):**
   - `OptimizeLabState` had no captured composite identity for `evidence_graph` or `workholding_report`.
   - Mutating scenario parameters, OEM bindings, or validation policy without changing `mesh_revision` left prior Evidence Graph badges and Workholding reports looking current (including at least a 1-frame stale policy lag because policy re-evaluation occurred only after `ui_optimize_lab` returned).
4. **Raw `eg.release_allowed` Green Label Ignoring Policy (`optimize.rs:919–939`):**
   - `L919–939` colored the headline green and printed `Freigabe=JA` whenever raw `eg.release_allowed && cert_ok && !any_stale` held — even when the selected `ValidationPolicy` (`IndustrialRelease`, `SafetyCriticalProduction`, `AccreditedProductionRelease`, `DigitalTwinRelease`) rejected the graph with `release_decision.release_allowed == false`.
   - Missing 3D FEM (`NODE_STRUCTURAL_FEM` absent), unverified OEM provenance, and missing physical measurements were not explicitly surfaced as `"Nicht verifiziert"` in the active Evidence section.
5. **Stale Report Enabled Load Button & Conflated Candidate Preview (`optimize.rs:871–884, 1094–1129`):**
   - `has_winner` checked only `workholding_report.best_candidate_id.is_some()`, leaving `"Sieger-Futter als 3D-Modell laden"` enabled even after requirements/OEM/policy changed or while a background run was active.
   - `OptimizeAction::LoadBestWorkholdingCandidate` carried no explicit `candidate_id`; finalist rows lacked candidate selection, async running/cancel UX, FEM/OEM provenance badges, and clear concept-draft labeling.

---

## 2. Cycle 15 Implementation (`crates/hainbuch-app/src/workspaces/optimize.rs`)

### 2.1 Honest OEM Provenance UX (`OemSpecMode`)
- Replaced `use_manufacturer_spec` / `mfr_*` with explicit `OemSpecMode`:
  - **`OemSpecMode::None`** — *„Keine OEM-Grenzen (nur Konzept-/Analytik-Screening)“* (default; all OEM input fields initialize empty/`0.0` with **zero** fabricated `TOPlus`, `Rev. 2026`, `0.4×`, or `4..120 mm` values).
  - **`OemSpecMode::ManualAssumption`** — *„Manuelle Hersteller-Annahme (NICHT verifiziert)“* with explicit user-editable fields (`oem_vendor`, `oem_product_family`, `oem_product_code`, `oem_product_revision`, `oem_datasheet_ref`, `oem_assumption_note`, `oem_max_rpm`, `oem_max_axial_draw_force_kn`, `oem_max_clamping_force_kn`, `oem_min_workpiece_od_mm`, `oem_max_workpiece_od_mm`) and a prominent amber warning banner stating that manual assumptions **never** satisfy OEM-bound release policies.
  - **`OemSpecMode::VerifiedSourceDocument`** — *„Verifiziertes Hersteller-Datenblatt (Datei-SHA-256)“* with local file selection/path input (`OptimizeAction::BindOemDatasheetFile(Option<String>)` and `OptimizeAction::ReverifyOemDatasheetFile`), displaying the verified filename, 64-hex `source_document_sha256` prefix, product/revision/units match status, and fail-closed red error badges if the file is missing, modified on disk, or any form field diverges from the bound source document.
- Single source of truth builders on `OptimizeLabState`:
  - `build_manufacturer_spec(&self) -> Result<Option<ManufacturerSpecBinding>, String>`
  - `effective_workholding_requirements(&self) -> Result<WorkholdingRequirements, String>`
  - `build_engineering_scenario(&self) -> Result<EngineeringScenario, String>`
  - Both `EngineeringScenario` and `WorkholdingRequirements` are constructed from the exact same live requirements and validated OEM specification binding.

### 2.2 Full Manual Editing & Frame-0 Freshness Detection
- Exposed compact manual controls in `ui_optimize_lab` for all 14 scenario/requirement inputs (`operating_rpm`, `manufacturer_max_rpm`, `cutting_torque`, `delta_temp_k`, `workpiece_friction_mu`, `friction_uncertainty_pct`, `workpiece_od`, `workpiece_id`, `workpiece_material`, `chuck_material`, `min_wall_thickness_mm`, `max_runout_um`, `min_clamping_force_kn`, `max_mass_kg`) plus OEM provenance and `policy_choice`.
- Added immutable freshness identity types and tracking fields on `OptimizeLabState`:
  - `OptimizeEvidenceIdentity` (`doc_name`, `model_revision_sha256`, `brep_solid_sha256`, `fem_cert_sha256`, `scenario_sha256`, `policy_choice`, `combined_sha256`) with `diff_reasons_de` and `scenario_only_changed` (supporting selective scenario invalidation that preserves `NODE_STRUCTURAL_FEM`).
  - `WorkholdingRunIdentity` (`requirements_sha256`, `policy_choice`, `combined_sha256`) with `diff_reasons_de`.
  - State fields: `evidence_captured_identity`, `evidence_stale_reasons`, `evidence_job_running`, `workholding_captured_identity`, `workholding_stale_reasons`, `workholding_job_running`, `selected_candidate_id`, `last_discarded_stale_notice`.
- `evaluate_live_freshness(ctrl, active_fem_cert_sha256)` runs inside `ui_optimize_lab` **immediately after** rendering editable input widgets and **before** rendering status banners, policy details, and action buttons — ensuring **Frame-0** stale detection (zero stale green frames, `release_decision.release_allowed == false`, and Load button disabled immediately on the same frame).

### 2.3 Honest 4-State Policy-Bound Evidence Banner & Separate Candidate Screening
- Replaced raw `eg.release_allowed` coloring with `classify_evidence_banner_status(...)` cleanly separating 4 visual states:
  1. **`AKTUELL / POLICY ERFUELLT`** — green banner ONLY when live identity is current, certificate is intact, zero nodes are stale, policy is stricter than `ConceptDesign`, and `release_decision.release_allowed == true`.
  2. **`KONZEPT / ENTWURF (NICHT FREIGEGEBEN)`** — amber banner when current under `ConceptDesign` (never implying industrial or manufacturing release).
  3. **`BLOCKIERT (POLICY NICHT ERFUELLT)`** — red banner when current but policy rules fail, displaying exact violation codes/messages.
  4. **`STALE / VERALTET — NICHT FREIGABEFAEHIG`** — red banner listing exact drift causes whenever model, B-Rep, FEM certificate, scenario, OEM binding, or validation policy drifted.
- Always displays `eg.unverified_verification_gaps_de()` prefixed with **`Nicht verifiziert:`** for missing 3D FEM, missing/unverified OEM datasheet, or missing physical test-rig validation.
- Kept `workholding_report` candidate inspection strictly separate from the active document's `evidence_graph`:
  - Added async running indicators and explicit **`Abbrechen`** buttons (`CancelBackgroundEvidence`, `CancelBackgroundWorkholding`).
  - Ranked finalist table allows selecting a specific `candidate_id`, displays analytical/screening status plus explicit `FEM: nicht verifiziert` / OEM provenance tags, and opens a separate candidate preview box.
  - Renamed and gated the adoption button as **`Konzept-Kandidat uebernehmen (ohne Fertigungsfreigabe)`** (`OptimizeAction::LoadWorkholdingCandidate(String)`), strictly disabled via `can_load_selected_workholding_candidate()` whenever the report is missing, stale, running, inputs/OEM invalid, or the selected candidate failed screening/geometry.

---

## 3. Vorher / Nachher Comparison

| Aspect | Vorher (`0b81a09`) | Nachher (Cycle 15) |
|---|---|---|
| OEM Datasheet UX | Single `"Hersteller-Datenblatt binden"` checkbox with fabricated `Hainbuch GmbH` / `TOPlus-mini-65` / `Rev. 2026` / `0.4x` / `4..120 mm` defaults | Explicit 3-mode `OemSpecMode` (`None`, `ManualAssumption` with amber warning, `VerifiedSourceDocument` with local file SHA-256 + match check), zero fabricated defaults |
| Scenario vs Workholding Parity | OEM checkbox applied only to `EngineeringScenario`, ignored by `WorkholdingRequirements` | Single source of truth: `build_manufacturer_spec()`, `effective_workholding_requirements()`, and `build_engineering_scenario()` |
| Editable Requirement Inputs | Only 4 fields (RPM, Max RPM, Min Force, Max Mass) | All 14 scenario/requirement inputs + full OEM fields + Policy |
| Frame-0 Staleness | No captured identities; editing inputs or policy left stale green badge & enabled Load button | `OptimizeEvidenceIdentity` + `WorkholdingRunIdentity` evaluated on Frame 0 before badges/buttons; immediate `STALE / VERALTET` + disabled Load |
| Evidence Release Badge | Green `Freigabe=JA` from raw `eg.release_allowed` even when `IndustrialRelease` blocked | 4-state policy-bound `EvidenceBannerStatus` + explicit `Nicht verifiziert:` gaps |
| Workholding Candidate Load | Enabled when stale; untyped `LoadBestWorkholdingCandidate`; overwrote active `evidence_graph` | Strictly separated from active `evidence_graph`; explicit `LoadWorkholdingCandidate(id)` disabled when stale/running/invalid/failed; labeled `(ohne Fertigungsfreigabe)` + `Abbrechen` button |

---

## 4. Verification Results

Executed locally on macOS ARM64 on branch `fix/v19-21-workholding-evidence-integrity` (base `0b81a095ff8a29ed49061af298ad82d7c0f2f513`):

### Static Quality Gates
- **`rustfmt --edition 2021 --check crates/hainbuch-app/src/workspaces/optimize.rs`**: **PASS** (`0` diffs).
- **Zero-Panic Non-Test Audit** (`unwrap(` / `expect(` / `panic!(` / `todo!(` / `unimplemented!(` / `unreachable!(` across non-test code in `optimize.rs`): **PASS** (`0` hits).
- **Strict Clippy** (`cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`): **PASS** (`0` warnings, `1.38s`).

### `--release` Unit & Multi-Frame `egui::Context::run` Test Suite
Command: `OMP_NUM_THREADS=1 cargo test --release -p hainbuch-app workspaces::optimize:: -- --nocapture`

- **Result:** **`6 passed; 0 failed`** (`25.20s` execution time):
  1. `optimize_lab_headless_smoke_with_snapshot_and_delta_table` — **PASS**
  2. `optimize_sync_handles_22mm_part_without_clamp_panic_and_sanitizes_ui_text` — **PASS**
  3. `oem_spec_modes_enforce_honest_provenance_and_never_fabricate_defaults` — **PASS** (verifies zero fabricated defaults, fail-closed incomplete `ManualAssumption`, exact user fields preserved without `0.4x`/`4..120 mm`, single-source-of-truth parity across `WorkholdingRequirements` & `EngineeringScenario`, local file SHA-256 verification via `bind_verified_oem_datasheet_file`, form-field drift rejection, and on-disk file tampering rejection via `reverify_bound_oem_datasheet_file`)
  4. `frame0_stale_detection_covers_all_scenario_oem_policy_and_model_inputs` — **PASS** (verifies Frame-0 stale detection across all 16 scenario/requirement/OEM/policy mutations + active FEM certificate drift + same-`doc_name` model material drift with zero `mesh_revision` change, zero stale green frames, blocked `release_decision`, selective `evidence_scenario_only_drifted` classification, and disabled Load button click rejection)
  5. `policy_bound_banner_separates_all_four_states_and_never_uses_raw_release_allowed` — **PASS** (verifies all 4 distinct `EvidenceBannerStatus` banners, explicit `Nicht verifiziert` gaps, absence of raw green `Freigabe=JA`, and independent workholding-report staleness separation)
  6. `workholding_candidate_selection_cancel_and_load_button_gating` — **PASS** (verifies `workholding_report` never mutates `evidence_graph`, `FEM: nicht verifiziert` provenance display, concept Load button emitting `LoadWorkholdingCandidate(id)`, disabled Load while running or when `screening_passed == false`, and independent `Abbrechen` actions for both `CancelBackgroundWorkholding` and `CancelBackgroundEvidence`)

