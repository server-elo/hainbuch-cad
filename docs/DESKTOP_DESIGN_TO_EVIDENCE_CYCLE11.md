# Cycle 11 Desktop Design-to-Evidence Report (`Hainbuch_Spannflansch_DN110`)

> **Branch:** `fix/v19-17-desktop-evidence-workflow` (base `bf249a639d496b40e71ebc40f5ca9d7c88a9423b`)  
> **Host / Environment:** macOS `26.4` (`Build 25E246`), Apple M1 Max, 64 GiB RAM, Rust `--release` (ThinLTO, `codegen-units = 1`), `gmsh 4.15.2-git`, `OMP_NUM_THREADS=1`, `HAINBUCH_REQUIRE_GMSH=1`  
> **Target Model:** Disposable copy of built-in `PartDocument::sample_hainbuch_flange()` (`crates/hainbuch-core/src/document/samples.rs:7–150`, DN110, `AlloySteel42CrMo4`, 10 features, 1 asymmetric keyway, all-edge `R1.0 mm` fillet) loaded through `RibbonAction::LoadSampleFlange` — **explicitly NOT** `examples/spannflansch_dn110.hcad` (`R2.0 mm`, 11 features).

---

## 1. Strict Engineering Boundaries & Non-Transfer Guarantees

1. **No Operating or Manufacturing Recommendations:** The `Flansch_H: 18 mm -> 20 mm` edit is strictly a synthetic parametric revision used to verify transactional Desktop editing, fail-closed `Stale` propagation, job-generation race protection, cold `.hcad`/`.hcproj` persistence, and revision-scoped Undo/Redo switching. Do **not** derive operating limits, load ratings, or manufacturing guidance from these numbers.
2. **Three-Pillar Honesty Preserved:** Every software FEM result carries `ValidationLevel::NumericalSimulation` and `externally_physically_validated = false`. `ValidationPolicy::industrial_release()` remains strictly blocked with `VALIDATION_LEVEL_TOO_LOW` on both `18 mm` and `20 mm` revisions.
3. **No Benchmark Transfer:** Measured `18 mm` and `20 mm` results below are freshly computed live conformal Tet10 Gmsh solves on the exact built-in `R1.0` template copy; neither is transferred to `examples/spannflansch_dn110.hcad` (`R2.0`) or any other geometry.

---

## 2. Vorher / Nachher Code-Line Architecture Summary

### 2.1 Priority 1 — Transactional Manual Parameter Editing & Undo

| Aspect | Vorher (`bf249a6`) | Nachher (Cycle 11) |
|---|---|---|
| **Widget Binding** | `crates/hainbuch-app/src/workspaces/parameters.rs:58–62`: `ui.text_edit_singleline(&mut p.expr)` mutated `doc.parameters` live on every keystroke (`"18" -> "2" -> "20"`). | `crates/hainbuch-app/src/workspaces/parameters.rs:497–610`: `ui_parameters` takes immutable `doc: &PartDocument`, buffers keystrokes in `ParametersWorkspaceState::expr_drafts`, and emits atomic `ParameterAction` (`parameters.rs:18–41`). |
| **Undo Snapshot Timing** | `crates/hainbuch-app/src/app.rs:7856–7875`: cloned `pre_edit_snapshot = self.ctrl.doc.clone()` every frame and pushed only on `lost_focus()`, capturing `"20"` instead of `"18"`. | `crates/hainbuch-app/src/app.rs:1065–1113, 1203–1219`: `show_parameters_panel` -> `apply_parameter_action` validates upfront via dry-run `validate_and_stage_parameter_action` (`parameters.rs:307–495`), pushes the true pre-edit `"18"` snapshot once, rebuilds, updates BVH/PMI/Optimize/FEM/Evidence freshness atomically. |
| **No-Op Focus/Blur** | Triggered `changed = true`, pushed a duplicate Undo snapshot, and forced an OCCT rebuild. | Returns `ParameterAction::None` / `Ok(None)`: **0 Undo entries**, **0 rebuilds**. |
| **Escape Cancel** | Lost focus committed half-typed text into `doc.parameters`. | Captures `Key::Escape` before `TextEdit` (`parameters.rs:507`), reverts draft to committed `doc` expression, surrenders focus, **0 doc mutation**, **0 Undo entries**. |
| **Invalid / Cyclic / Broken Bindings** | Corrupted `doc.parameters` / `doc.parameter_bindings` directly with zero dry-run checks. | Rejects syntax errors, cycles, unknown identifiers, division by zero, non-finite results, duplicate/reserved names, deletion of referenced parameters, invalid feature-field bindings (e.g. `thickness_mm` on `ExtrudeBoss`), and geometry-breaking values atomically with inline red banner (`parameters.rs:521–542`) + `status_toast`, leaving `doc`, `UndoHistory`, geometry, and `selected_feature` untouched. |

**Baseline `bf249a6` Multi-Frame Reproduction Proof (captured prior to fix via real `egui::Context::run` pointer + keyboard events):**
```text
[BASELINE_REPRO_P1] live_after_frame2="2" live_after_frame3="20" after_commit="20" undo_count=1 undone=true after_undo="20" bbox_y=48.000
```
- Confirmed: typing `'2'` on Frame 2 and `'0'` on Frame 3 mutated `doc.parameters["Flansch_H"]` live; `Undo` returned `true` yet left `Flansch_H = "20"` and `bbox_y = 48.000 mm`.

### 2.2 Priority 2 — FEM Stale-Safety, Job-Generation Race Guard & Manual Evidence UI (G1, G2, G5)

| Aspect | Vorher (`bf249a6`) | Nachher (Cycle 11) |
|---|---|---|
| **Stale Detection & Badge (`ui_fem`)** | `workspaces/fem.rs:715–734`: ran only `r.verify_integrity_detailed()` (self-check of old result), keeping green `"Pre-Solve dokumentgebunden"` badge and stale 3D heatmap after editing `Flansch_H = 20`, load, material, or mesh config. | `workspaces/fem.rs:33–195, 419–550, 965–1360`: immutable composite `FemWorkspaceIdentity` (`model_revision_sha256`, `brep_solid_sha256`, `geometry_sha256`, `material_sha256`, `tnp_registry_sha256`, `bc_and_mesh_config_sha256`, plus split `load_bc_only_sha256` & `mesh_config_only_sha256`) evaluates `FemFreshnessStatus` on the exact mutation frame, displays red **`STALE / VERALTET — NICHT FREIGABEFAEHIG`** with exact `FemDriftCause` (`Geometrie / Parameter`, `Werkstoff`, `Lastfall / Randbedingung`, `Netzkonfiguration`, `FEM-Auftrag abgebrochen`), and suppresses any green badge. |
| **3D Stress Overlay Protection** | `app.rs:4586–4602` rendered `cached_vertex_stress` whenever `show_3d_heatmap` was true (only gated by vertex count later for legend). | `workspaces/fem.rs:332–360` (`clear_stress_overlay`, `is_overlay_fresh_for_viewport`) + `app.rs:1483, 5445`: stale/cancelled states immediately clear `cached_vertex_stress` & `show_3d_heatmap = false`; 3D viewport refuses non-`CurrentVerified` static overlays. |
| **Job-Generation Race Guard** | `app.rs:7171–7206` checked only `doc_name`, `mesh_revision`, and partial hashes; late results after load/mesh-config edits or superseded jobs could race. | `app.rs:101–104, 998–1063`: monotonic `fem_job_generation` + `InFlightFemJob` + 3-gate fail-closed `deliver_fem_analysis_result` (generation match, live composite `FemWorkspaceIdentity` match, full Schema v3 `verify_integrity` + `verify_model_binding`). |
| **Evidence Graph Attachment & Revision Ledger (G1/G4)** | `attach_fem_evidence` was never called in `hainbuch-app`; `RefreshEvidenceGraph` rebuilt with hardcoded `0.2` deflection (mismatched `0.15` controller mesh) and ignored `fem_out`; Undo/Redo never synced FEM/evidence. | `app.rs:790–995, 1123–1201`: `attach_active_fem_to_evidence_graph` attaches every verified static FEM into `workspaces.optimize.evidence_graph` using `attach_fem_evidence_to_ledger` at controller deflection (`0.15 mm`); `sync_fem_and_evidence_freshness` propagates `Stale` immediately on every mutation/cancel/material/load/mesh-config edit AND restores exact matching ledger revisions on Undo (`20 -> 18`) / Redo (`18 -> 20`). |
| **Cold `.hcad` & `.hcproj` Persistence (G3)** | `app.rs:2787–2869, 2028–2149`: saved only `PartDocument` / `ProjectPackage::from_part`; opening wiped `evidence_graph`. | `app.rs:1123–1201, 2930–3080`: `save_hcad_to_path` (`save_to_file_with_evidence`), `save_hcproj_to_path` (`ProjectPackage::from_part_with_evidence`), and `open_part_or_project_path` (`load_from_file_with_evidence` / `recover_and_open_hcproj` -> `restore_persisted_evidence_envelope`) preserve evidence cycle-free (`ContentHash::from_json(&doc)` invariant) and fail closed on disk/archive tampering. |
| **G5 Telemetry & Slider Parity** | `ui_fem` omitted `tet10_jacobian_cert`, short binding hashes, and B-Rep mass; slider was `6..=16`; `ui_optimize_lab` RPM DragValue floored at `500.0`. | `workspaces/fem.rs:823, 1080–1360` & `workspaces/optimize.rs:828, 895–1025`: displays `Tet10` Bernstein cert (`pos/inv/inconcl`, `min_bernstein_lb`), short SHA-256 hashes, declared load case & B-Rep mass (`kg`), DOFs/`meshing_ms`/`solve_ms`/`elapsed_ms`, explicit `ValidationLevel::NumericalSimulation` notice, ledger status counts, `grid_resolution` slider widened to `4..=18`, and `operating_rpm` DragValue widened to `0.0..=30_000.0`. |

**Baseline `bf249a6` G2 Reproduction Proof (captured prior to fix):**
```text
[BASELINE_REPRO_G2] bbox_y=48.000 shows_false_green=true shows_stale=false show_3d_heatmap=true cached_stress_some=true
```
- Confirmed: after solving `18 mm` and mutating `Flansch_H = 20`, `ui_fem` painted green `"Pre-Solve dokumentgebunden"`, painted zero stale banner, and kept `show_3d_heatmap = true` with cached vertex stresses intact.

---

## 3. Measured Live Conformal Tet10 Results (`18 mm` vs. `20 mm`)

**Declared Problem (identical across `18 mm` and `20 mm`):**
- Model: disposable copy of `PartDocument::sample_hainbuch_flange()` (`Hainbuch_Spannflansch_DN110`, `AlloySteel42CrMo4`, `E = 210,000 MPa`, `nu = 0.29`, `Rp0.2 = 650 MPa`, all-edge `R1.0 mm` fillet enabled, zero defeaturing).
- Solver / Mesher: `FemMesherKind::ConformalTet10Gmsh`, `grid_resolution = 6` (`max_span = 110.0 mm`, `clmax = 15.942 mm`).
- Boundary Conditions (equivalent geometric face roles verified on both revisions):
  - `fixed_side = BoundarySide::BottomY` (planar mounting flange cap at `Y = 0.0 mm`, normal `(0, -1, 0)`).
  - `load_side = BoundarySide::TopY` (planar hub cap at `Y = 46.0 mm` on `18 mm`, `Y = 48.0 mm` on `20 mm`, normal `(0, +1, 0)`).
  - `force_n = [+4,000, -6,000, +2,000] N`, `min_required_sf = 1.5`.
- Governance Scenario / Policies: low-speed screening scenario (`operating_rpm = 30.0`, `target_max_tir_um = 18.0`, `min_wall = 2.0 mm`, solid workpiece) evaluated under `ValidationPolicy::concept_design()` (primary digital gate) AND `ValidationPolicy::industrial_release()` (negative control).

| Metric (Measured Live in `--release`, `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1`) | Baseline (`Flansch_H = 18 mm`) | Edited (`Flansch_H = 20 mm`) | Delta (`20 mm - 18 mm`) |
|---|---|---|---|
| `model_hash[..12]` | `e57bab06990f` | `5812e48fce3a` | distinct |
| `brep_solid_sha256[..12]` | `b3a31ab4e500` | `ecbe600ca4d7` | distinct |
| `bc_provenance_sha256[..12]` | `792041d1043a` | `f10d3198d79a` | distinct |
| `volume_mesh_sha256[..12]` | `17ea35ebb247` | `cf11bdf6f44f` | distinct |
| `certificate_sha256[..12]` | `efb1012d9179` | `bacbcaa7d300` | distinct |
| B-Rep Volume (`mm³`) | `208,317.352` | `224,469.065` | `+16,151.713` (`+7.75%`) |
| B-Rep Mass (`kg`) | `1.63529` | `1.76208` | `+0.12679` (`+7.75%`) |
| Total Height `bbox_y` (`mm`) | `46.000` | `48.000` | `+2.000` |
| Tet10 Elements / Nodes / DOFs | `17,055` / `29,416` / `88,248` | `18,469` / `31,282` / `93,846` | `+1,414` / `+1,866` / `+5,598` |
| Cubic Bernstein Cert (`pos / inv / inconcl`) | `17,055 / 0 / 0` | `18,469 / 0 / 0` | `100%` certified positive |
| `min_bernstein_lb` | `1.7716e-2` | `8.1200e-2` | `> 0` (both strictly positive) |
| `max_displacement_mm` (`mm`) | `0.002865` | `0.002906` | `+0.000041` (`+1.43%`) |
| `max_von_mises_mpa` (`MPa`) | `21.961` | `22.068` | `+0.107` (`+0.49%`) |
| `min_safety_factor` | `29.597x` | `29.455x` | `-0.142x` |
| 6-DOF Equilibrium (`ForceEq` / `MomentEq`) | `3.049e-11` / `3.288e-12` | `4.148e-11` / `4.747e-12` | both `<< 5.0e-2` |
| Timing: `meshing_ms` / `solve_ms` / `elapsed_ms` | `24,450.8` / `3,284.1` / `27,769.3` ms | `6,701.1` / `5,262.9` / `12,000.3` ms | live Gmsh + PCG |
| `NODE_STRUCTURAL_FEM` Status / Validation | `Valid` / `NumericalSimulation` | `Valid` / `NumericalSimulation` | `externally_physically_validated = false` |
| `concept_design` (`30 rpm`) | `release_allowed = true` | `release_allowed = true` | `Stale` -> blocked in between |
| `industrial_release` (negative control) | **BLOCKED** (`VALIDATION_LEVEL_TOO_LOW`) | **BLOCKED** (`VALIDATION_LEVEL_TOO_LOW`) | Three-Pillar gate intact |

---

## 4. Automated Desktop Verification Log

### 4.1 New Cycle 11 Headless Multi-Frame UI & E2E Tests (`crates/hainbuch-app/src/app.rs`)
1. `p1_multiframe_egui_parameters_transactional_edit_undo_redo_noop_escape_and_validation` (`app.rs:11188`): **PASS**
   - Multi-frame pointer click + Ctrl+A + `'2'` + `'0'` + `Enter`: verified zero live mutation on intermediate frames, 1 atomic Undo restoring `"18"` (`46.0 mm`), Redo restoring `"20"` (`48.0 mm`).
   - Multi-frame typing + blur click outside: verified atomic commit & Undo.
   - No-op focus/blur: verified `0` new Undo entries, `0` rebuilds.
   - `Key::Escape` mid-edit: verified instant draft revert, `0` doc mutations, `0` Undo entries.
   - Invalid expressions (`"Flansch_H + 1"` cycle, `"1 / 0"`, `"Unbekannt_Var + 5"`, `"20 + *"`): verified inline red `"Validierungsfehler"` banner + `"Parameter-Fehler"` toast, `doc`/Undo/geometry/`selected_feature` untouched, and `"Entwurf verwerfen"` recovery.
   - Add parameter (`+ Parameter`, duplicate rejected, valid added + Undo/Redo), Delete parameter (`X`, referenced `Flansch_H` protected, unused deleted + Undo/Redo), and Feature Binding (`Binden`, broken `thickness_mm` field & unknown symbol rejected, valid binding committed + Undo reversed).
2. `p2_fem_stale_safety_all_drift_causes_overlay_clear_and_job_generation_race_guard` (`app.rs:11461`): **PASS**
   - Verified immediate `Stale` transition, exact `FemDriftCause`, 3D stress overlay clearing (`show_3d_heatmap == false`, `cached_vertex_stress.is_none()`, `is_overlay_fresh_for_viewport == false`), painted `STALE / VERALTET` banner (zero green badge), and `NODE_STRUCTURAL_FEM == Stale` / `release_allowed == false` for: load-only edit (`force_n`), mesh-config edit (`grid_resolution`), material edit (`MaterialChanged`), and explicit cancellation (`mark_cancelled`).
   - Verified late-arrival race guard: stale Job A (`gen = 1`, `18 mm`) delivered after Job B (`gen = 2`, `20 mm`) is explicitly rejected (`deliver_fem_analysis_result == false`), leaving `20 mm` result, freshness, and overlay untouched; also rejected late result with mismatched live load config.
3. `p3_full_manual_desktop_design_to_evidence_dn110_18mm_to_20mm_tet10_roundtrip` (`app.rs:11686`): **PASS**
   - Executed complete `LoadSampleFlange` (`18 mm`) -> live Tet10 FEM -> multi-frame egui `Flansch_H: 18 -> 20` -> immediate `STALE / VERALTET` in both `ui_fem` and `ui_optimize_lab` + cleared 3D overlay -> live Tet10 FEM (`20 mm`) -> cold `.hcad` Save/Reopen (invariant `ContentHash`, `Valid` restoration, `Flansch_H=21` disk tamper -> `Stale`, 1-byte envelope tamper -> rejected fail-closed) -> cold `.hcproj` Save/Reopen (`H20` `Valid` + `H18` preserved `Stale`, 1-byte `evidence.json` tamper -> `IntegrityOrOpenError`) -> `RibbonAction::Undo` (restores ONLY `H18` current, `H20` stale) -> `RibbonAction::Redo` (restores ONLY `H20` current, `H18` stale).

### 4.2 Static Checks & Full Crate Verification
- `rustfmt --edition 2021 --check` on `parameters.rs`, `fem.rs`, `optimize.rs`, `app.rs`: **PASS**
- Non-test `unwrap()`/`expect()`/`panic!()`/`todo!()`/`unimplemented!()` audit across all 4 owned files: **0 non-test occurrences**
- Strict Clippy (`cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`): **PASS (0 warnings)**
- `cargo build --release -p hainbuch-app`: **PASS** (`target/release/hainbuch-cad`, `21M` Mach-O arm64 binary)
- Full `hainbuch-app` `--release` suite (`OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app`): **179 passed; 0 failed; 0 ignored** (`255.65s`)

---

## 5. Honest Headless-vs-Native-GUI Verification Boundary

- **Verified by this Desktop cycle:** Every Desktop UI behavior above (`show_parameters_panel`, `show_fem_panel`, `show_optimize_panel`, `apply_parameter_action`, `deliver_fem_analysis_result`, `sync_fem_and_evidence_freshness`, `save_hcad_to_path`, `save_hcproj_to_path`, `open_part_or_project_path`, `RibbonAction::LoadSampleFlange`/`Undo`/`Redo`/`MaterialChanged`) was executed through the real production `HainbuchCadApp` state machine and real multi-frame `egui::Context::run` pointer/keyboard/text input events with direct assertions on egui's painted shapes/galley text.
- **Not claimed by headless tests:** Headless `egui::Context::run` does not drive a live macOS `winit`/`wgpu` Metal swapchain, native OS `rfd` file-dialog sheets, or live macOS window-server keystroke injection. Native macOS launch verification of the compiled `--release` `hainbuch-cad` binary (`21M`) was executed separately by `@mcp-parity-gui-check` (board `#258`): native startup on a disposable copy of `sample_hainbuch_flange()`, zero-panic stability (`RSS ~155 MiB`), LaunchServices `Foreground` registration, and live on-screen `1440×932` Metal/wgpu window creation were natively confirmed, while OS mouse/keystroke injection and screen capture remained blocked by macOS TCC (`-1743` System Events Automation / `CGPreflightScreenCaptureAccess = False`, zero bypasses attempted).
