# Cycle 14 — App-Level Integration & Integrated Manual CAD Workflow (`Priorities 4 & 5`)

- **Branch:** `fix/v19-20-manual-sketch-feature-integrity`
- **Base Commit:** `190a6dcef3abec799bb51ff25fd7d8b49a0c8588`
- **Host / Environment:** Apple M1 Max (macOS ARM64), `--release` (`opt-level=3`, ThinLTO), OpenCASCADE B-Rep kernel + Gmsh Tet10 FEM (`OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1`)
- **Companion Cycle 14 Reports:**
  - Priorities 1 & 2 (Sketch Transactions, Manual Precision & Idle-Solve Performance): `docs/SKETCH_TX_PRECISION_PERF_CYCLE14.md`
  - Priority 3 (Async Feature Preview Integrity & Preview-vs-Commit Parity): `docs/FEATURE_PREVIEW_INTEGRITY_CYCLE14.md`
- **Owned Files (App-Level Integration & Priority 4/5 Consolidation):**
  - `crates/hainbuch-core/src/eval.rs`
  - `crates/hainbuch-app/src/app.rs`
  - `docs/MANUAL_CAD_WORKFLOW_CYCLE14.md`

> **Scope & Design-Reference Framing:** Throughout Cycle 14, transactional sketch/feature editing, conflict/redundancy separation, and non-driving reference dimensions are modeled with **SolidWorks SketchXpert and transactional parametric CAD workflows strictly as a UX and architectural design reference**. No unmeasured competitive superiority claims are made. Interactive 3D Ghost Previews are strictly a visual/diagnostic modeling aid (`"3D-Vorschau aktuell (keine Fertigungsfreigabe)"`) and never a manufacturing release artifact.

---

## 1. App-Level Integration (`eval.rs` & `app.rs`) — Vorher / Nachher

### 1.1 Sketch Finish, Cancel, Atomic 1-Undo & No-op Protection (`app.rs`)

| Behavior | Vorher (`190a6dc`) | Nachher (Cycle 14) |
|---|---|---|
| **Edit existing sketch (`40 -> 50 mm`) + Finish** | Multi-frame edits inside `sketch_2d.rs` could leave partial state; `finish_active_sketch` did not immediately resync `bvh`, FEM, Evidence Graph, or 2D Drawing freshness. | Commits **EXACTLY ONE** atomic CAD Undo/Redo step restoring BOTH sketch and dependent B-Rep (`10,000 -> 8,000 -> 10,000 mm³`), invalidates sketch solve cache, refreshes `bvh`, and immediately synchronizes PMI, FEM, Evidence Graph, and 2D Drawing freshness. |
| **Open existing sketch -> No-op -> Finish** | Pure unmodified open pushed 0 Undo, but editing and pressing local Sketch Undo (`Ctrl+Z`) back to identical state left `tx.modified = true` and pushed a bogus no-op CAD Undo step. | `finish_active_sketch` checks `!tx.modified \|\| ContentHash::from_json(&doc) == ContentHash::from_json(&tx.snapshot)` for existing sketches and drops unchanged transactions with **0 CAD Undo entries**. |
| **Open sketch -> Edit -> Cancel (`Abbrechen`)** | Rolled back transaction without cancelling active pending dimension/drag edits or immediately resyncing FEM/Drawing freshness. | Calls `workspaces.sketch.cancel_pending_edits(sketch)`, clears history & solve cache, rolls back via `ctrl.rollback_transaction()` with **0 CAD Undo entries** and unchanged geometry, and resyncs downstream freshness immediately. |
| **Finish or hold invalid sketch** | `finish_active_sketch` blindly displayed `"waehle jetzt 'Austragen' oder 'Schnitt'"` even when the sketch was `Inconsistent`/`NotConverged`. | Surfaces exact conflict constraint IDs and solver reasons via `sketch_error_summary(sid)` + `workspaces.sketch.active_conflict_summary(sketch)` in `status_toast` AND renders a persistent red `show_invalid_sketch_banner(ctx)` outside Sketch2D until fixed. |

### 1.2 Invalid-Sketch Downstream Gating (`eval.rs` & `app.rs`)

| Layer | Vorher (`190a6dc`) | Nachher (Cycle 14) |
|---|---|---|
| **`eval.rs` (`FeatureKind::Sketch` & `SketchOnFace`)** | `SolveStatus::OverDefined` **unconditionally** called `sk.extract_profiles()` and populated `self.sketches`, even if `max_residual > 1e-6`, `has_non_finite == true`, or `!conflicting_constraints.is_empty()`. | Unified `EvalState::record_sketch_solve_outcome` rejects `Inconsistent`, `NotConverged`, non-finite, `max_residual > 1e-6` (`SKETCH_PROFILE_MAX_RESIDUAL`), or non-empty `conflicting_constraints` — including conflicting/non-converged `OverDefined` — removing any profile from `self.sketches` and registering `feat.id` in `self.failed_sketches`. Consistent redundant `OverDefined` (`max_residual <= 1e-6`, no conflicts) remains cleanly allowed with `DiagCode::SketchRedundant` warning. |
| **`eval.rs` (`ExtrudeBoss` selective cache & `MultiSketchLoft`)** | `ExtrudeBoss` selective branch cache checked `cache.get_branch_solid` before verifying `!failed_sketches.contains(sketch_id)`; `MultiSketchLoft` still built a partial loft if 2 of 3 sketches succeeded while 1 failed. | `ExtrudeBoss` guards branch-cache lookup on `!failed_sketches.contains(sketch_id)`; `MultiSketchLoft` tracks `any_sketch_failed` and fails closed with **no partial loft solid** if any referenced sketch fails. |
| **`app.rs` Downstream Release/Export Gate (`active_invalid_sketch_gate_reason`)** | When a base solid existed from valid Sketch 1 and a later Sketch 2 (feeding `ExtrudeCut`, etc.) became invalid, `ctrl.solid` remained `Some(...)` and `ctrl.geometry_stale` stayed `false`, allowing FEM, Evidence, 2D Drawing, and STEP/STL/AP242 export on an invalid model. | `active_invalid_sketch_gate_reason()` inspects active `Severity::Error` sketch diagnostics (`SketchInconsistent`, `SketchNotConverged`, or errors on active `Sketch`/`SketchOnFace`) and gates fail-closed across: `live_fem_binding`, `sync_fem_and_evidence_freshness` (invalidating `NODE_GEOMETRY`, blocking release, clearing 3D stress overlay), `submit_async_fem_analysis` + all FEM sub-solvers (Convergence/Modal/Thermal/ThermoMech/Elastoplastic/Nlgeom/Buckling), `live_drawing_identity`, `submit_async_drawing_hlr`, `show_drawing_panel` (`effective_geom_stale`), `export_drawing_to_path`, `export_step_ap242_to_path`, and `export_production_cad_gate` (STEP/STL/IGES/BREP/OBJ/glTF/3MF/STEP AP242). |

### 1.3 Preview Ghost Freshness, External Invalidation & Click-to-Commit Consistency (`app.rs`)

- **Strict Fresh Ghost Rendering (`viewport_ghost_preview` at `app.rs`):** 3D viewport ghost rendering uses `cmd.current_preview_mesh_if_fresh()` and `cmd.current_ref_plane_frame_if_fresh()`. Stale, dirty, debouncing, computing, cancelled, or error previews **never** pass a stale ghost mesh to wgpu.
- **Explicit Pending/Stale Viewport Pill & Callout Gate:** The viewport preview pill renders whenever `cmd.preview_is_stale_or_computing()` is `true`, displaying `cmd.preview_status_summary()` (with spinner while computing) and an explicit `"Abbrechen"` button. On-canvas `preview_failure_report` callouts are suppressed while a preview is stale/computing so superseded failure markers never linger.
- **TNP-Bound Polling & Pre-Debounce Invalidation:** `draw_viewport` calls `cmd.poll_or_dispatch_async_preview_with_tnp(..., Some(&self.ctrl.tnp_registry))`; `start_feature_command`, `place_hole_point`, and context-menu RefPlane creation call `update_preview_if_needed_with_tnp(...)`; all 3D drag gizmos and on-canvas repair actions call `cmd.mark_dirty()`.
- **Clean Cancellation / External Invalidation:** Every raw `self.pending_cmd = None` was replaced with `cancel_pending_cmd(ctx)` or `cancel_pending_cmd_headless()` (calling `invalidate_for_external_change()` + `cancel_preview()`), covering Undo, Redo, Escape, PropertyManager Cancel, HoleWizard Cancel, feature deletion, sketch open/create, document open/file switch, and `NewEmptyPart`/`LoadSampleFlange`. External document mutations (`apply_parameter_action`, `finish_optimize_mutation`, `change_sketch_plane`) also call `invalidate_for_external_change()`.
- **Click-to-Commit Consistency (`commit_pending_feature`):** Clicking OK even while an async preview is dirty/computing cancels the worker and executes an authoritative staged OCCT rebuild:
  - Valid features commit the exact B-Rep matching the finalized preview (identical `canonical_brep_sha256`, analytical volume `< 1e-3 mm³`, bbox `< 1e-3 mm`, identical Face IDs, identical `TnpRegistry` fingerprint count) and immediately refresh `bvh`, PMI, FEM, Evidence Graph, and Drawing freshness.
  - Impossible features (e.g. `Fillet R50 mm` on a `10 mm` plate) fail closed with a clear rollback toast, leaving `ctrl.doc`, `ctrl.undo_labels`, `ctrl.redo_labels`, `ctrl.mesh_revision`, and active `BrepSolid` **100% untouched**.

---

## 2. Priority 4 — Integrated Normal Manual CAD Workflow (`ZERO AI / MCP`)

Implemented and verified end-to-end in `crates/hainbuch-app/src/app.rs` (`app::tests::c14_p4_integrated_manual_cad_workflow_multiframe_egui_e2e`) driving the real manual Desktop UI across multi-frame `egui::Context::run` passes from an empty `PartDocument::empty("Cycle14_Platte")`:

| Step | Real Manual Workflow Exercised (`egui::Context::run`, ZERO AI/MCP) | Analytical & Integrity Assertions Proven |
|---|---|---|
| **1. New Sketch & Smart Dimensions** | Create Sketch1 on `BasePlane::Top`, draw `Rectangle2Pt`, apply real multi-frame `SmartDimension` text prompts (`"40"` + Enter, `"20"` + Enter), click Finish (`FinishActiveSketch`). | `SolveStatus::FullyDefined`, `0 DOF`, **EXACTLY 1** atomic CAD Undo (`undo_labels.len() == 1`). |
| **2. ExtrudeBoss `10 mm`** | Open PropertyManager `ExtrudeBoss`, set `depth_mm = 10.0`, step deterministically across 60 ms debounce (`update_preview_if_needed_with_tnp_at`), verify fresh ghost via `viewport_ghost_preview()`, click real `"OK"` button in `egui`. | Analytical volume = **`8,000.000 mm³`** (`± 1e-2`), exact sorted bounds **`10 × 20 × 40 mm`**, exact Preview-vs-Commit parity (`canonical_brep_sha256`, volume `< 1e-3 mm³`, Face IDs, `TnpRegistry`). |
| **3. Re-Open Sketch, No-op, Escape, Contradiction & `40 -> 50 mm` Edit** | (a) Re-open + idle frame + Finish -> **0** extra Undo. (b) Click chip `D#id=40.000 mm`, type `"9"`, `"9"`, press **Escape** -> **0** local/CAD Undo, volume stays `8,000 mm³`. (c) Enter contradictory `"60"` on the `40 mm` edge via `SmartDimension` -> rejected fail-closed with visible feedback, **0** Undo. (d) Click chip `D#id=40.000 mm`, type `"5"`, `"0"`, press **Enter**, click Finish -> `10,000 mm³`, **EXACTLY 1** CAD Undo. | `10,000.000 mm³` (`± 1e-2`), 1 CAD Undo -> `8,000.000 mm³`, 1 CAD Redo -> `10,000.000 mm³`. |
| **4. Second Sketch `Ø10 mm` Through-Cut** | Create Sketch2 on `BasePlane::Top` with fixed circle `(25, 10)`, `R = 5.0 mm` (`FullyDefined`, `0 DOF`), commit `ExtrudeCut` (`through_all = true`) via real `"OK"` button after Preview-vs-Commit verification. | Analytical volume = `10,000 - π·5²·10` = **`9,214.602 mm³`** (`± 0.05`), exact `canonical_brep_sha256` Preview-vs-Commit match, `7` faces (6 box + 1 `R=5.0 mm` cylindrical bore). |
| **5. Fillet `R2 mm` + Impossible `Fillet R50 mm` Rollback + Escape Cancel** | Select all 4 vertical `10 mm` corner edges, preview & commit `Fillet R2 mm` via real `"OK"` button; then attempt impossible `Fillet R50 mm` via real `"OK"` click; then start `Chamfer` and cancel via real `Key::Escape`. | `Fillet R2 mm` analytical volume = `9,214.602 - 4·(4 - π)·10` = **`9,180.266 mm³`** (`± 0.05`), exact Preview-vs-Commit parity (`canonical_brep_sha256`, Face IDs, `TnpRegistry`). Impossible `Fillet R50 mm` rolls back atomically with **0** mutation to `doc`, Undo/Redo, `mesh_revision`, or solid. `Escape` cancels pending `Chamfer` cleanly. |
| **6. Upstream Feature Edit & TNP Survival** | Select `ExtrudeBoss`, edit `depth_mm: 10.0 -> 14.0 mm`, click real `"Uebernehmen"` button in `egui` PropertyManager; run Undo -> Redo. | Downstream `Ø10 mm` through-cut & all 4 `R2 mm` fillets survive via TNP (`0` diagnostics, `11` faces). Analytical volume = `(1000 - 25π - 4(4 - π))·14` = **`12,852.372 mm³`** (`± 0.08`). Undo restores `9,180.266 mm³`; Redo restores `12,852.372 mm³`. |
| **7. Cycle 13 Safe Save & Reopen (`.hcad` & `.hcproj`)** | Save via `save_hcad_to_path` & `save_hcproj_to_path` to disposable temp directory; reopen both in fresh `HainbuchCadApp` instances via `open_part_or_project_path`. | Both `.hcad` and `.hcproj` preserve exact `canonical_brep_sha256`, analytical volume (`< 1e-3 mm³`), face/edge counts, feature count, and `0` diagnostics. |
| **8. Multi-Frame Banner / Focus / Read-Only `examples/` Check** | Open corrupt `.hcad` to paint real red rejection banner in `egui`, click `"Schliessen"` button to dismiss cleanly; compare SHA-256 of every file in `examples/` before vs after. | Rejection banner paints & closes cleanly with open model untouched; **all files in `examples/` remain byte-for-byte identical**. |

---

## 3. Native Binary Launch Check vs Headless `egui::Context::run` Verification

To keep verification claims strictly honest, native macOS launch verification and headless `egui::Context::run` UI testing are reported separately:

1. **Read-Only Native Binary Launch (`target/release/hainbuch-cad`, ZERO macOS TCC bypass):**
   - Built with `cargo build --release -p hainbuch-app` -> `target/release/hainbuch-cad` (`22M` Mach-O ARM64 release binary).
   - Launched directly without synthetic OS input injection or TCC screen/accessibility bypass; verified process stayed alive cleanly for `2.5 s` with zero crash/panic (`STDOUT: ""`, `STDERR: ""`) and terminated cleanly on `SIGTERM` (`exit_after_sigterm = -15`).
   - *Limitation:* Because macOS TCC accessibility/screen-recording permissions are never bypassed, interactive pointer/keyboard gestures on the live Metal/wgpu OS window are **not** asserted by this native launch check; it proves clean release linkage, startup initialization, and panic-free runtime survival.
2. **Headless Multi-Frame `egui::Context::run` Widget Verification (`--release`):**
   - Exercises the real `egui` widget trees, focus transitions, keyboard events (`Text`, `Enter`, `Escape`), button hit-tests, transactions, solver execution, and OpenCASCADE B-Rep/TNP/file-I/O pipelines deterministically in-process (`c14_app_sketch_finish_atomic_undo_noop_cancel_and_invalid_sketch_downstream_gate`, `c14_app_preview_ghost_freshness_invalidation_and_click_to_commit_parity`, `c14_p4_integrated_manual_cad_workflow_multiframe_egui_e2e`, plus all Cycle 11/12/13/14 headless tests).
   - *Limitation:* Does not measure live macOS Metal/wgpu GPU rasterization or display-compositor frame pacing.

---

## 4. Priority 5 — Consolidated Cycle 14 Verification Matrix

### 4.1 Static Quality & Scope Invariants

| Gate | Command / Scope | Result |
|---|---|---|
| **Formatting (`rustfmt`)** | `rustfmt --check crates/hainbuch-core/src/eval.rs crates/hainbuch-app/src/app.rs` (plus all peer Rust files) | **PASS (`0` diffs)** |
| **Zero-Panic Non-Test Policy** | Non-test `eval.rs` (`L1..6812`) & non-test `app.rs` (`L1..10023`) audit for `unwrap`/`expect`/`panic!`/`todo!`/`unimplemented!`/`unreachable!` | **PASS (`0` hits)** |
| **Strict Clippy (`hainbuch-core`)** | `cargo clippy -p hainbuch-core --tests -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings)** |
| **Strict Clippy (`hainbuch-app`)** | `cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings)** |
| **MCP Tool Count Invariant** | Read-only check (`crates/hainbuch-agent/src/mcp.rs` untouched; 0 tools added) | **PASS (exact `36` tools)** |
| **Read-Only `examples/` & Manifests** | `git status -sb` + SHA-256 invariance inside E2E test (`Cargo.toml`, `Cargo.lock`, `examples/` untouched) | **PASS (`0` modifications)** |

### 4.2 Consolidated `--release` Test & Benchmark Summary

| Suite / Priority | Command | Result | Key Verified Metrics |
|---|---|---|---|
| **Priority 1 & 2 (`hainbuch-sketch`)** | `cargo test --release -p hainbuch-sketch` | **PASS (`72 passed; 0 failed`)** | `MIN_SKETCH_DIM_MM = 1e-3 mm`, `MAX_SKETCH_DIM_MM = 1e6 mm`, backwards-compatible `driven_constraints`, zero-alloc `state_fingerprint()` |
| **Priority 1 & 2 (`sketch_2d`/`sketch_cmd`/`i18n`)** | `cargo test --release -p hainbuch-app -- sketch_2d sketch_cmd i18n --test-threads=1` | **PASS (`25 passed; 0 failed`)** | `100`-entity idle `0.332 -> 0.113–0.120 ms` (`0` solves/frame); `1,000`-entity idle `11.044 -> 0.462–0.481 ms` (**23–24× faster**, `0` solves/frame); `1,000`-entity drag `11.154 -> 5.006–5.425 ms` (**2.1–2.2× faster**, `1` solve/frame) |
| **Priority 3 (`preview_worker` + `feature_cmd`)** | `cargo test --release -p hainbuch-app -- commands::preview_worker::tests commands::feature_cmd::tests` | **PASS (`23 passed; 0 failed`)** | Deterministic Condvar barrier + injectable clock debounce race rejection (`Extrude 10->20`, `Fillet R1->R2`, `Fillet R1->R999`), identity-mismatch rejection, exact OCCT Preview-vs-Commit parity |
| **Core Invalid-Sketch Gating (`eval.rs`)** | `cargo test --release -p hainbuch-core eval` | **PASS (`4 passed; 0 failed`)** | Blocks `Inconsistent`, `NotConverged`, non-finite, `max_residual > 1e-6`, and conflicting `OverDefined` on `Sketch`, `SketchOnFace`, `ExtrudeBoss`, `ExtrudeCut`, and `MultiSketchLoft` |
| **Full `hainbuch-app` Suite (Cycle 11 + 12 + 13 + 14)** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app` | **PASS (`204 passed; 0 failed; 0 ignored`)** | Preserves all Cycle 11 (Parameters/FEM/Evidence), Cycle 12 (Drawing/HLR), Cycle 13 (0-ULP JSON/atomic I/O/FEM file-switch) tests + all new Cycle 14 Priority 1–4 integration & multi-frame E2E tests |

---

## 5. Honest Residual Limits

1. **Tessellation Deflection Difference Between Preview and Commit:** Interactive 3D previews tessellate at `0.28 mm` linear deflection for responsive dragging while committed models tessellate at `MeshQualityPreset::deflection_mm()` (default `0.15 mm` Standard). Triangle counts differ intentionally; the authoritative OCCT B-Rep solid (`canonical_brep_sha256`, analytical `MassProperties`, Face IDs, and `TnpRegistry`) is identical.
2. **Invalid-Sketch Base-Solid Visibility vs Downstream Blocking:** When a base feature (e.g., `ExtrudeBoss 1`) succeeds and a *subsequent* sketch (e.g., `Sketch 2` feeding `ExtrudeCut 2`) is invalid, `eval.rs` retains the last valid solid in the viewport for interactive inspection while skipping the invalid downstream feature and emitting `Severity::Error` diagnostics; `app.rs` then blocks all downstream FEM, Evidence Graph release, 2D Drawing generation/export, and production CAD exports fail-closed until the sketch error is resolved.
3. **Interactive GPU Compositor Latency:** Headless `egui::Context::run` multi-frame tests validate CPU layout/widget/transaction/solver/B-Rep behavior deterministically, while native Metal/wgpu GPU frame pacing requires interactive desktop profiling on a live display.
4. **No Solver Tolerance Relaxation:** Global sketch convergence tolerance remains `1e-6 mm` and `extract_profiles()` coincidence tolerance remains `1e-3 mm` (`1 µm`); degenerate loops below `1 µm` edge length or `1e-6 mm²` area remain rejected by design.
