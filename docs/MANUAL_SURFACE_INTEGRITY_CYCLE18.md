# Cycle 18 — Manual Freeform Surface Integrity, Real B-Rep Seam Continuity (G0/G1/G2), Fail-Closed Surfacing UI & Multi-Frame E2E (`Priorities 1–4`)

- **Branch:** `fix/v19-24-manual-surface-integrity`
- **Base Commit:** `2df1b9a2b1f0a55147dcbc845f3bfd9b5a8611e1`
- **Host / Environment:** Apple M1 Max (macOS ARM64), `--release` (`opt-level=3`, ThinLTO), OpenCASCADE `7.9.3` B-Rep kernel + Gmsh Tet10 FEM (`OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1`)
- **Companion Cycle 18 Report:**
  - Feature Command & PropertyManager UI (`feature_cmd.rs`, `property_manager.rs`, `icons.rs`): `docs/SURFACE_UI_AND_CONTINUITY_CYCLE18.md`
- **Open Companion Diagnosis Referenced (Unchanged in Cycle 18):**
  - Global OCCT mutex contention (`bench52` / `bench55` under parallel concurrency — **EXPLICITLY OPEN**, deferred to dedicated post-Cycle-18 Kernel-Fairness & Lock-Granularity cycle): `docs/OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md`
- **Owned Files (Preview Transport, Authoritative App Wiring, Priority 4 E2E & Consolidated Report):**
  - `crates/hainbuch-app/src/commands/preview_worker.rs`
  - `crates/hainbuch-app/src/app.rs`
  - `docs/MANUAL_SURFACE_INTEGRITY_CYCLE18.md`
- **Partner Files Consolidated Here (Priorities 1–3 Kernel, Core, Command & UI):**
  - `crates/hainbuch-kernel/cpp/occt_bridge.h`, `crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `crates/hainbuch-kernel/src/lib.rs`
  - `crates/hainbuch-core/src/surfacing.rs`, `crates/hainbuch-core/src/document/{mod,repair,rebuild}.rs`, `crates/hainbuch-core/src/dag.rs`, `crates/hainbuch-core/src/eval.rs`, `crates/hainbuch-core/src/design_table.rs` (`+1` field clone only), `crates/hainbuch-core/src/lib.rs` (re-exports), `crates/hainbuch-core/tests/surface_integrity_lab.rs`
  - Minimal `None` struct-literal field compatibility only in `crates/hainbuch-agent/src/session.rs` and `crates/hainbuch-core/tests/engineering_benchmarks.rs` (`bench52`/`bench55`/thresholds untouched)
  - `crates/hainbuch-app/src/commands/feature_cmd.rs`, `crates/hainbuch-app/src/ui/property_manager.rs`, `crates/hainbuch-app/src/ui/icons.rs`, `docs/SURFACE_UI_AND_CONTINUITY_CYCLE18.md`

> **Scope & Authority Boundaries:** Cycle 18 establishes fail-closed manual freeform surfacing input selection, persistent TNP provenance, deterministic discrete B-Rep seam continuity verification (`G0Position` / `G1Tangent` / `G2Curvature`), and visual-only diagnostic separation **inside the CAD application only**. Discrete seam sampling (`21 f64` stations/seam) is an engineering diagnostic check — **NOT** a symbolic global continuity proof, **NOT** an OEM / Class-A / industrial manufacturing release certification, and makes **ZERO** unmeasured superiority claims over SolidWorks, Siemens NX, Alias, or any commercial CAD system.

---

## 1. Baseline Reproduction on Untouched `2df1b9a2b1f0a55147dcbc845f3bfd9b5a8611e1`

Before Cycle 18 edits, auditing `hainbuch-kernel`, `hainbuch-core`, and `hainbuch-app` reproduced concrete surfacing integrity defects across all four priorities:

1. **Silent C0 Fallback & Unverified G1/G2 Claims in OCCT Kernel (`occt_bridge.cpp:6827–6865, 7004, 7065, 7118–7121`):**
   - When `g1_edge_count == 0` (e.g., boundary 50+ mm off a curved `R = 30 mm` cylinder), `make_g1_boundary_patch_on_face` (`L7118–7121`) silently fell back to free `make_g2_boundary_patch` and returned `Ok` (`vol = 2,545.535 mm³`).
   - Support-face qualification accepted hovering boundaries `1.2 mm` above a planar face (`Ok`, `806.000 mm³`, silently warping `y = 21.2000 -> 19.9847`) and overhanging boundaries extending past trimmed face bounds (`x = 34..43` on `[0..40]` top face -> `Ok`, `362.570 mm³`).
   - Free `GeomAbs_C0` plate fills (`L6827–6865`) were labeled free G2 despite achieving `g0 = 12, g1 = 0, g2 = 0, max_angle = 125.878°`; an impossible `116.5°` crease in `hainbuch-kernel/src/lib.rs:11792` previously passed as G1.
   - `surfacing.rs` (`loft_surface_sheet` `L62–122`) silently clamped collapsed inner radii via `.max(0.2)` (`r_outer = [10, 2], wall = 3` -> `Ok`, `1,537.762 mm³`), and `knit_surface_patches` (`L25–42`) returned fused fallbacks without `validate_geometry_report().is_valid`. Note transparently: `knit_surface_patches`, `trim_surface_by_plane`, and `loft_surface_sheet` are public `hainbuch-core::surfacing` APIs and are **not** invoked by `eval.rs`.
2. **Hardcoded Default Rectangles, Silent Face-1 Fallback & Discarded Support Signature (`feature_cmd.rs:822–918, 3357–3385`, `property_manager.rs:3952–4120, 4236–4303, 5170–5176`):**
   - `FillPatch`, `RuledSurface`, `BoundaryPatchG2`, and `GuideLoft` fabricated hardcoded centered rectangles (`[-25..25]`, `[-30..30]`) and hardcoded guide curves on empty start; `SurfaceExtend` silently defaulted to face `#1` via `.unwrap_or(1)`.
   - `rebind_feature_topo_refs_pre_fid` (`property_manager.rs:5170–5176`) discarded the mapped `FaceSignature` (`let (pfid, _) = map_face(*fid_ref)`).
   - `BoundaryPatchG2` UI displayed `"Keine (frei G2)"` (`L4035`), bound `support_face_id` without `support_face_signature`, exposed no Requested-vs-Achieved seam continuity report, and `RuledSurface` / `GuideLoft` / `FillPatch` offered no real 2D/3D sketch, 3D face outer loop, or 3D edge chain selectors.
3. **Missing Continuity Transport, Motion Stale Sync & Visual Diagnostic Separation (`preview_worker.rs:203–218, 789–850`, `app.rs:5696–5740, 8548–8586, 11886–11909`):**
   - `PreviewJobResult` carried no `surface_continuity: Option<SurfaceSeamContinuityReport>` field from `RebuildOutput::surface_continuity_reports`.
   - `HainbuchCadApp::commit_pending_feature` (`app.rs:5709–5718`) and the per-frame `last_fem_sync_watermark` path (`app.rs:11895–11897`) omitted `sync_linked_assembly_and_motion_if_affected()`, leaving linked Assembly/Motion studies unnotified on Frame 0 after surfacing commits or PropertyManager edits.
   - `app.rs` had no connection to `PendingFeatureCmd::show_surface_zebra_diagnostic` and no explicit *"nur visuelle Diagnose, kein Nachweis"* viewport diagnostic readout separating visual Zebra/Curvature shaders from numerical B-Rep continuity proofs.

---

## 2. Consolidated Cycle 18 Implementation — Vorher / Nachher (`Priorities 1–4`)

### 2.1 Kernel Seam Continuity Verification, Trimmed Qualification & Core TNP/DAG Wiring (`hainbuch-kernel`, `hainbuch-core`)

| Area | Vorher (`2df1b9a`) | Nachher (Cycle 18) |
|---|---|---|
| **Support Qualification & Fail-Closed Guard** | `g1_edge_count == 0` silently fell back to free `GeomAbs_C0` fill; `1.5 mm` hover snap & infinite-plane overhang passed | `BRepClass_FaceClassifier` (`TopAbs_IN \| TopAbs_ON` at 7 stations) + tight 3D vertex tolerance (`<= 0.05 mm`) + interior hole & chord sagitta checks; `0` qualified seams or unmet requested continuity fails closed (`OperationFailed` / `None` solid) with explicit per-edge diagnostics |
| **Real B-Rep Seam Continuity Report** | None; free C0 patch marketed as free G2 | `SeamContinuityLevel::{None, G0Position, G1Tangent, G2Curvature}`, `SeamContinuityTolerances` (`0.02 mm`, `1.0°`, `0.02 /mm`, `21` samples), `SeamEdgeContinuity`, `SurfaceSeamContinuityReport` populated into `RebuildOutput::surface_continuity_reports: BTreeMap<u32, SurfaceSeamContinuityReport>` (including fail-closed `meets_requested: false` reports). `max_curvature_diff_inv_mm` computed via `BRepLProp_SLProps` ONLY when G2 requested (unverified derivatives flagged, never zeroed) |
| **Exact `f64` Selection Extraction & Visual Comb** | Manual `f64` arrays only | `BrepSolid::face_outer_boundary_points_f64`, `BrepSolid::ordered_edge_chain_points_f64` (head-to-tail chaining; fail-closed on missing/duplicate/open/gap/branched degree >= 3 edges), and strictly visual-only `BrepSolid::sample_face_curvature_comb_f64` (`FaceCurvatureCombVisualDiagnostic`) |
| **Persistent Parametric Refs, DAG, TNP & Legacy Compat** | Hardcoded points; `SurfaceExtend` face-1 fallback; no `support_face_signature` | `#[serde(default)]` `SurfaceProfileRef::{SketchProfile, FaceOuterLoop, EdgeChain, ManualPoints3D}`, `SurfaceGuideRef::{SketchCurve, EdgeChain, ManualPoints3D}`, `BoundaryPatchMode::{FreeC0Plate, SupportedG1Tangent, SupportedG2Curvature}` (legacy defaults: `FreeC0Plate` without support, `SupportedG1Tangent` with support, NEVER G2), `support_face_signature`, DAG parent links, `auto_bind_tnp_for_feature` binding faces+edges across all 5 surfacing features, Cycle-2 missing-TNP-key fail-closed enforcement, and `SurfaceExtend` `face_id == 0` rejection |
| **`surfacing.rs` Standalone API Hardening** | Silent `.max(0.2)` inner-radius clamp; unvalidated fused knit fallback | `loft_surface_sheet` fails closed (`InvalidInput`, `Innenradius-Kollaps`) at/below `MIN_LOFT_INNER_RADIUS_MM = 0.2`; `cone_normal_wall_thickness_mm` (`t_normal = t_radial * cos(alpha)`) documented & tested; `knit_surface_patches` enforces `validate_geometry_report().is_valid` |

### 2.2 Fail-Closed Feature Commands & Real Manual Surfacing PropertyManager (`feature_cmd.rs`, `property_manager.rs`, `icons.rs`)

- **Zero Hardcoded Surfaces / Zero Face-1 Fallback:** Deleted all hardcoded default rectangles/guides from `FillPatch`, `RuledSurface`, `BoundaryPatchG2`, and `GuideLoft` and deleted `.unwrap_or(1)` from `SurfaceExtend`. Shared `validate_surfacing_kind()` enforces identical fail-closed rules across instant preview and commit (`0` Undo on error).
- **Preview Continuity State & Visual Toggle:** Added `PendingFeatureCmd::preview_surface_continuity`, `current_preview_surface_continuity_if_fresh()` (cleared on dirty/stale/cancel/external-change while preserving 100% of Cycle 14 `PreviewRequestIdentity` & debounce), and visual-only `show_surface_zebra_diagnostic: bool`.
- **Real Manual Surfacing UI & TNP Preservation:** Fixed `rebind_feature_topo_refs_pre_fid` to preserve `support_face_signature` and rebind `FaceOuterLoop`/`EdgeChain` refs. Replaced `"Keine (frei G2)"` with explicit `BoundaryPatchMode` selector, added 2D/3D sketch + 3D face loop + 3D edge chain selectors with live OCCT closure feedback, `Orientierung umkehren` toggle, Requested-vs-Achieved seam continuity card, honest `"Keine Flaeche gewaehlt — bitte 3D-Flaeche waehlen"` banner for `SurfaceExtend`, and the visual-only `"Zebra / Kruemmungskamm (nur visuelle Diagnose, kein Nachweis)"` checkbox. See `docs/SURFACE_UI_AND_CONTINUITY_CYCLE18.md`.

### 2.3 Preview Worker Continuity Transport & Authoritative App Wiring (`preview_worker.rs`, `app.rs`)

| Capability | Vorher (`2df1b9a`) | Nachher (Cycle 18) |
|---|---|---|
| **Async Continuity Transport (`preview_worker.rs`)** | `PreviewJobResult` dropped `surface_continuity_reports` | Added `pub surface_continuity: Option<SurfaceSeamContinuityReport>` on `PreviewJobResult`, populated from `out.surface_continuity_reports.get(&fid).cloned()` (preserving diagnostic reports on fail-closed continuity rejections too) while keeping 100% of Cycle 14 `PreviewRequestIdentity`, pre-debounce invalidation, `PublishGate` barriers, and cooperative cancellation |
| **App Surfacing & TNP Commit Wiring (`app.rs`)** | `commit_pending_feature` & per-frame watermark omitted `sync_linked_assembly_and_motion_if_affected()` | Live `selected_faces`, `selected_edges`, `doc` sketches, and `mesh` flow cleanly into `PendingFeatureCmd::try_start_with_mesh` and `draw_left_manager_panel`/`draw_property_manager_panel`; commits reuse the single existing `auto_bind_tnp_for_feature` TNP path (populating `doc.tnp_face_refs` and `doc.tnp_edge_refs`), push **exact 1 Undo** on valid commit / **0 Undo** on error/cancel/no-op, and trigger immediate Frame-0 stale invalidation across FEM, 2D Drawing, Evidence, Optimize, Design-Table, AND linked Assembly/Motion |
| **Visual-Only Zebra / Curvature Comb HUD (`app.rs`)** | No link to `show_surface_zebra_diagnostic`; no visual-only disclaimer HUD | Added `effective_viewport_display_mode()` (non-destructively promoting to `DisplayMode::ZebraStripes` while `show_surface_zebra_diagnostic == true`) and `draw_surface_visual_diagnostic_hud()` visibly labeled **`"Zebra / Kruemmungskamm — nur visuelle Diagnose, kein Nachweis"`** alongside any fresh numerical B-Rep continuity summary, with zero mutation to `PartDocument`, B-Rep SHA, or `request_generation` |

---

## 3. Vorher / Nachher Same-Host Performance & Geometric Deviation Telemetry (macOS ARM64 `--release`)

Measured on the same host (Apple M1 Max, macOS ARM64, `--release`, `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1`, `--test-threads=1`):

### 3.1 UI Responsiveness — Synchronous Surfacing Rebuild vs Async Non-Blocking Preview Submit

Measured in `c18_p4_invalid_chains_unselected_extend_and_stale_preview_race_e2e` on a curved `R = 30 mm` cylindrical `BoundaryPatchG2` (`SupportedG1Tangent`, `4/4` curved seams):

| Metric | Vorher: Synchronous Surfacing Rebuild (`doc.rebuild(0.25)`) | Nachher: Async Non-Blocking UI Submit (`poll_or_dispatch_async_preview_with_tnp_at`, `9` rapid edits) | UI Frame Impact |
|---|---|---|---|
| **Curved G1 Patch UI Block / Submit** | **`883.24 ms`** (~53× a 16.67 ms 60 Hz frame) | **`p50 = 0.088 ms`**, **`p95 = 0.184 ms`** (`9` samples: `0.138, 0.184, 0.096, 0.090, 0.087, 0.088, 0.087, 0.087, 0.087 ms`) | **~4,800× reduction** in UI thread block (`1.1%` of a 60 Hz frame) |

### 3.2 Measured Real B-Rep Seam Geometric Deviations vs Declared Tolerances (`21 f64` Stations/Seam)

Declared defaults: `pos_tol_mm = 0.020 mm`, `angle_tol_deg = 1.00°`, `curvature_tol_inv_mm = 0.020 /mm`.

| Test Case (Real OCCT B-Rep) | Requested | Achieved | Qualified Seams | `max_position_gap_mm` | `max_normal_angle_deg` | `max_curvature_diff_inv_mm` | Verdict |
|---|---|---|---|---|---|---|---|
| **Curved Fillet `R = 10 mm` 4-Edge Trimmed `EdgeChain` (`app.rs` E2E)** | `G1Tangent` | **`G1Tangent`** | **`26 / 26`** | **`0.000000 mm`** (`<= 0.020`) | **`0.0000°`** (`<= 1.00°`) | `None` *(G2 not requested)* | **PASS (`meets_requested = true`)** |
| **Curved Cylinder `R = 30 mm` Bulge Dome (`app.rs` E2E & `surface_integrity_lab`)** | `G1Tangent` | **`G1Tangent`** | **`4 / 4`** | **`0.000650 mm`** (`<= 0.020`) | **`0.1196°`** (`<= 1.00°`) | `None` *(G2 not requested)* | **PASS (`meets_requested = true`)** |
| **Curved Cylinder `R = 30 mm` Matched G2 (`surface_integrity_lab`)** | `G2Curvature` | **`G2Curvature`** | **`4 / 4`** | **`0.000000 mm`** (`<= 0.020`) | **`0.0000°`** (`<= 1.00°`) | **`0.000000 /mm`** (`<= 0.020`) | **PASS (`meets_requested = true`)** |
| **Deformed Planar `+0.35 mm` BSpline G2 Dome (`surface_integrity_lab`)** | `G2Curvature` | **`G2Curvature`** | **`4 / 4`** | **`0.000155 mm`** (`<= 0.020`) | **`0.0082°`** (`<= 1.00°`) | **`0.009007 /mm`** (`<= 0.020`) | **PASS (`meets_requested = true`)** |
| **Upstream Shrink `R = 30 -> 15 mm` While Support TNP-Bound (`app.rs` E2E)** | `G1Tangent` | **`None`** | **`0 / 4`** | n/a | n/a | `None` | **FAIL CLOSED (`meets_requested = false`, NO free fallback)** |
| **Mirrored Cylinder `116.5°` Crease (`hainbuch-kernel`)** | `G1Tangent` | **`G0Position`** | `>= 1` | within `0.020` | **`116.544°`** *(exact analytical `116.565°`)* | `None` | **FAIL CLOSED (`meets_requested = false`)** |
| **Explicit `FreeC0Plate` Mode (`app.rs` E2E & `surface_integrity_lab`)** | `G0Position` | **`G0Position`** | `0` | within `0.020` | `None` *(no support)* | `None` *(never G2)* | **HONEST C0 (`meets_requested = true`, NEVER G2)** |

---

## 4. Priority 4 — Integrated Headless Multi-Frame `egui::Context::run` E2E & Barrier Race Suite (`preview_worker.rs`, `app.rs`)

Implemented in `--release` with **ZERO AI/MCP** involvement and read-only `examples/` SHA-256 invariance checks:

1. **`worker_transports_surface_continuity_report_and_discards_stale_gated_surfacing_job` (`preview_worker.rs`):**
   - Verifies async `PreviewJobResult::surface_continuity` delivers verified `G1Tangent` (`4/4` seams) on curved cylinder, preserves diagnostic `SurfaceSeamContinuityReport` (`meets_requested = false`, `0` seams, `mesh = None`) on fail-closed rejection, and discards a `PublishGate`-held stale `FreeC0Plate` job fail-closed while a newer `SupportedG1Tangent` job succeeds.
2. **`c18_p4_asymmetric_ruled_and_guide_loft_multiframe_egui_e2e` (`app.rs`):**
   - **Asymmetric `RuledSurface`:** Off-center trapezoid (`X ∈ [10..52], Y = 0`) + shifted pentagon (`Y = 40`) selected via real multi-frame `egui` PropertyManager ComboBoxes + `Orientierung umkehren` checkbox. Proves empty start has zero hardcoded `[-25..25]` rectangles and fails closed (`0` Undo), exact Preview-vs-Commit parity (`brep_sha256`, `volume_mm3`, `bbox`, `face_ids`), analytical asymmetric bounds (`min_x ≈ 10`, `max_x ≈ 52`, `max_y ≈ 40`), exact `1` Undo / `1` Redo, and immediate Frame-0 stale sync across FEM, Drawing, and linked Motion.
   - **Asymmetric `GuideLoft`:** Two asymmetric 2D quads + curved `Sketch3D` guide spline (`56 mm` rail) selected via real PropertyManager ComboBoxes -> proves Preview-vs-Commit B-Rep SHA & volume parity (`> 10,000 mm³`), asymmetric user bounds (`min_x > 5`, `max_x > 42`, `max_y > 50`), exact `1` Undo, Cycle 13 `.hcad` & `.hcproj` Save/Reopen preserving `SurfaceProfileRef`/`SurfaceGuideRef`/volume, and byte-identical `examples/`.
3. **`c18_p4_boundary_patch_g1_positive_negative_and_free_c0_multiframe_egui_e2e` (`app.rs`):**
   - **Curved Filleted Body + 3D Trimmed `EdgeChain`:** `40 × 30 × 40 mm` box with `R = 10 mm` corner fillet -> selects the curved cylindrical fillet face + its 4 trimmed 3D boundary edges via UI -> proves positive G1 continuity (`26/26` seams, `0.000000 mm`, `0.0000°`), toggles visual-only Zebra checkbox in PropertyManager proving HUD displays `"Zebra / Kruemmungskamm — nur visuelle Diagnose, kein Nachweis"` with ZERO document or B-Rep SHA change, commits via real `"OK"` button (`1` Undo), verifies persistent TNP in BOTH `doc.tnp_face_refs` (1) and `doc.tnp_edge_refs` (4) + `support_face_signature`, immediate Frame-0 stale sync (FEM, Drawing, Motion), upstream `Fillet R10 -> R12` TNP survival (`achieved == G1Tangent`), exact `1` Undo / `1` Redo, and `.hcad`/`.hcproj` Save/Reopen preserving `SurfaceProfileRef::EdgeChain`, `support_face_signature`, volume, and G1 continuity.
   - **Curved Cylinder `R = 30 -> 15 mm` Upstream Drift Fail-Closed:** Commits positive G1 patch (`4/4` seams, `0.000650 mm`, `0.1196°`) -> shrinks cylinder radius `30 -> 15 mm` while support face stays TNP-bound -> proves **FAIL CLOSED** (`0` qualified seams, `achieved == None`, `meets_requested == false`, base `R = 15 mm` cylinder volume untouched, zero green `"ERFUELLT"` badge in PropertyManager).
   - **Explicit `FreeC0Plate` Honesty:** Verifies PropertyManager renders `"Freie C0-Plattenflaeche (kein G2-Nachweis)"` (never `"frei G2"`), and both preview and committed reports return `G0Position` (never G2).
4. **`c18_p4_invalid_chains_unselected_extend_and_stale_preview_race_e2e` (`app.rs`):**
   - **Invalid Chains & Unselected `SurfaceExtend`:** Open 2-edge chain, disconnected opposite 2-edge chain, degree-3 branched corner triple, and unselected `SurfaceExtend` (`face_id == 0`, warning `"Keine Flaeche gewaehlt — bitte 3D-Flaeche waehlen"`) all fail closed with **`0` Undo** and 100% untouched `PartDocument` `ContentHash`, `mesh_revision`, solid SHA, valid FEM, valid Drawing, and valid Motion. Selected `SurfaceExtend` captures `face_signature`, commits with `1` Undo + `tnp_face_refs`, marks Drawing & Motion stale, and Undo restores exact pre-state.
   - **Deterministic `PreviewTestGateHandle` Races (ZERO `thread::sleep`):** Holds `FreeC0Plate` Preview A at publish barrier while mutating to `SupportedG1Tangent` Preview B -> late A discarded fail-closed (`stale_discarded >= 1`), B delivers `G1Tangent`; holds Preview C -> Cancel clears cleanly; holds Preview D -> Undo cancels immediately; records same-host `sync_surface_rebuild_ms` vs `async_ui_submit_p95_ms` telemetry.

---

## 5. Native Binary Launch Check vs Headless `egui::Context::run` Verification

Native binary launch and headless `egui::Context::run` verification are reported separately and honestly:

1. **Read-Only Native Binary Launch (`target/release/hainbuch-cad`, ZERO macOS TCC bypass):**
   - Built via `cargo build --release -p hainbuch-app` (`1m 30s`) -> `target/release/hainbuch-cad` (`22.6 MB` Mach-O ARM64 release binary).
   - Launched directly without synthetic OS pointer/keyboard injection or macOS TCC screen-recording/accessibility bypass:
     `NATIVE_LAUNCH size_mb=22.6 alive_at_2_5s=True exit_after_sigterm=-15 stdout=b'' stderr=b''`.
   - *Limitation:* Live macOS Metal/wgpu OS window input is not driven without TCC bypass; this verifies clean release linkage, startup initialization, and panic-free runtime survival.
2. **Headless Multi-Frame `egui::Context::run` Verification (`--release`):**
   - Deterministically drives real PropertyManager ComboBoxes, checkboxes, buttons, visual-only Zebra HUD rendering, async `AsyncPreviewWorker` publish-gate races, atomic 1-Undo/0-Undo transactions, persistent TNP face+edge refs, real OCCT B-Rep seam continuity verification, Frame-0 cross-workspace stale sync, and Cycle 13 `.hcad`/`.hcproj` roundtrip in-process.
   - *Limitation:* Does not measure live macOS Metal/wgpu compositor frame pacing.

---

## 6. Consolidated Verification Matrix (Same-Host macOS ARM64 `--release`)

### 6.1 Static Gates & Scope Invariants

| Gate | Command / Scope | Result |
|---|---|---|
| **Formatting (`rustfmt`)** | `rustfmt --edition 2021 --check` on `preview_worker.rs`, `app.rs` (plus partner files `feature_cmd.rs`, `property_manager.rs`, `icons.rs`, kernel/core `.rs`) | **PASS (`0` diffs)** |
| **Whitespace / Patch Hygiene** | `git diff --check` | **PASS (`0` errors)** |
| **Zero-Panic Non-Test Audit** | Non-test `preview_worker.rs` (`890` lines), non-test `app.rs` (`12,048` lines), plus all Cycle 18 partner `.rs` files | **PASS (`0` hits)** |
| **Strict Clippy (`hainbuch-kernel`, `hainbuch-core`, `hainbuch-agent`)** | `cargo clippy -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings, `12.89s`)** |
| **Strict Clippy (`hainbuch-app --all-targets`)** | `cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings, `1.59s`)** |
| **Protected Paths & MCP Tool Count** | `Cargo.toml`, `Cargo.lock`, `examples/`, `g_occt_kernel_mutex`, Cycle 12–17 safety gates untouched; `cargo test --release -p hainbuch-agent --test docs_consistency` | **PASS (exact `36` MCP tools, `0` protected-path diffs)** |

### 6.2 Consolidated `--release` Test Results

| Suite | Command | Result | Highlights |
|---|---|---|---|
| **Kernel B-Rep & Seam Continuity (`hainbuch-kernel`)** | `cargo test --release -p hainbuch-kernel` | **PASS (`94 passed; 0 failed; 0 ignored`, `68.01s`)** | Trimmed support qualification, real 21-station G0/G1/G2 measurement, `116.544°` crease fail-closed, `f64` boundary & edge-chain extraction |
| **Core Surface Integrity Lab (`hainbuch-core`)** | `cargo test --release -p hainbuch-core --test surface_integrity_lab` + `--lib surfacing` + `--test engineering_benchmarks bench29` | **PASS (`6/6` + `1/1` + `1/1`, `6.87s`)** | Positive/negative G0/G1/G2, upstream drift fail-closed, asymmetric profiles/GuideLoft/DAG/TNP/Cycle-2 rule, `surfacing.rs` hardening, legacy `.hcad` compat |
| **Command & PropertyManager UI (`hainbuch-app`)** | `OMP_NUM_THREADS=1 cargo test --release -p hainbuch-app -- commands::feature_cmd::tests ui::property_manager::tests ui::icons::tests` | **PASS (`27 passed; 0 failed; 0 ignored`, `15.93s`)** | `feature_cmd` `20/20`, `property_manager` `5/5`, `icons` `2/2` |
| **Priority 4 Continuity Worker + Multi-Frame E2E (Solo)** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app -- --nocapture --test-threads=1 worker_transports_surface_continuity_report_and_discards_stale_gated_surfacing_job c18_p4_asymmetric_ruled_and_guide_loft_multiframe_egui_e2e c18_p4_boundary_patch_g1_positive_negative_and_free_c0_multiframe_egui_e2e c18_p4_invalid_chains_unselected_extend_and_stale_preview_race_e2e` | **PASS (`4 passed; 0 failed; 0 ignored`, `12.08s`)** | `sync_surface_rebuild_ms = 883.24 ms` vs async `UI submit p95 = 0.184 ms`; curved fillet `26/26` G1 (`0.000000 mm`, `0.0000°`); curved cylinder `4/4` G1 (`0.000650 mm`, `0.1196°`); fail-closed shrink/chains/extend; `PublishGate` races; `.hcad`/`.hcproj` roundtrip |
| **Full `hainbuch-app` Suite (Cycle 11–18)** | `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app` | **PASS (`239 passed; 0 failed; 0 ignored`, `504.76s`)** | 100% preservation of all `231` Cycle 11–17 tests + all `8` new Cycle 18 UI/PreviewWorker/App E2E tests |

---

## 7. Honest Residual Limits & Post-Cycle-18 Kernel-Fairness Plan

1. **Discrete Sampling Caveat (Not Symbolic Proof or OEM Release):** `SurfaceSeamContinuityReport` evaluates G0 position gap, G1 normal angle, and (when G2 is requested) G2 `BRepLProp_SLProps` curvature difference across `21` deterministic `f64` stations per qualified seam edge. This is an honest discrete engineering check — **not** a symbolic global continuity theorem, **not** Class-A automotive/aerospace surfacing certification, and **not** an OEM manufacturing release.
2. **Visual-Only Zebra / Curvature Comb:** Both `DisplayMode::ZebraStripes`/`CurvatureAnalysis` and `sample_face_curvature_comb_f64` are strictly visual inspection aids (*„nur visuelle Diagnose, kein Nachweis“*); they never alter geometry and never substitute for numerical B-Rep continuity checks.
3. **Standalone `surfacing.rs` APIs:** `knit_surface_patches`, `trim_surface_by_plane`, and `loft_surface_sheet` in `crates/hainbuch-core/src/surfacing.rs` are hardened public library APIs that are **not** currently dispatched from `eval.rs` (document feature evaluation uses `eval.rs` directly).
4. **Global `g_occt_kernel_mutex` Parallel Contention (Explicitly OPEN — Post-Cycle-18 Kernel-Fairness Plan):** As diagnosed in `docs/OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md`, `g_occt_kernel_mutex` (`std::recursive_timed_mutex` without FIFO fairness + non-cancellable `~ShapeHandle()` destructors and 26 non-cancellable query sites) was intentionally **not** refactored during Cycle 18. Parallel `bench52` / `bench55` lock-wait timeouts under multi-threaded `libtest` concurrency remain **EXPLICITLY OPEN** for a dedicated sanitizer-verified Kernel-Fairness & Lock-Granularity cycle (FIFO ticket lock, cancellable/deferred handle cleanup, lock-free `get_shape_history`, moving disk I/O outside the kernel lock).
5. **Local macOS ARM64 Verification Only:** Verified locally on Apple M1 Max macOS ARM64 `--release`; uncommitted per Cycle 18 coordination rules, with no remote push and zero hosted Linux/Windows/macOS CI check-runs claimed.
