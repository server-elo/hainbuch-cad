# Cycle 18 — Feature Command & PropertyManager Manual Surfacing UI & Continuity Integrity

- **Branch:** `fix/v19-24-manual-surface-integrity` (Base `2df1b9a2b1f0a55147dcbc845f3bfd9b5a8611e1`)
- **Scope:** Cycle 18 Priorities 1, 2 & 3 — UI/Command layer (`feature_cmd.rs`, `property_manager.rs`, `icons.rs`)
- **Status:** Local implementation & verification (NOT an OEM / manufacturing release)

---

## 1. Exact Baseline Audit (Commit `2df1b9a2b1f0a55147dcbc845f3bfd9b5a8611e1`)

Before Cycle 18, manual surfacing commands in the desktop PropertyManager violated fail-closed integrity and prevented real user-driven geometry construction:

1. **Hardcoded Default Rectangles & Fake Guides (`crates/hainbuch-app/src/commands/feature_cmd.rs`):**
   - `FillPatch` (`L822–833`): Fabricated a hardcoded 50×30 mm rectangle (`[-25..25] × [-15..15]`) on command start even with empty selection.
   - `RuledSurface` (`L840–857`): Fabricated two hardcoded centered rectangles (`[-25..25] × [-20..20]` at `Y = 0` and `[-15..15] × [-12..12]` at `Y = 30`).
   - `BoundaryPatchG2` (`L882–895`): Fabricated a hardcoded 60×40 mm rectangle (`[-30..30] × [-20..20]`) and a hardcoded dome guide `[0.0, 10.0, 0.0]`, without capturing `support_face_signature` or an explicit `BoundaryPatchMode`.
   - `GuideLoft` (`L896–915`): Fabricated hardcoded start/end rectangles and a hardcoded 3-point guide curve (`[0,0,0] -> [18,35,0] -> [0,70,0]`).
2. **Silent Fallback to Face `#1` (`feature_cmd.rs:865–881`):**
   - `SurfaceExtend` initialized `face_id = selected_faces.first().copied().unwrap_or(1)`, silently targeting face `#1` even when the user selected no 3D face, and had no `face_id == 0` guard in `instant_prerequisite_validation_error` or `validate_before_commit`.
3. **Discarded Support Face Signature on Pre-Feature Rebind (`crates/hainbuch-app/src/ui/property_manager.rs:5170–5176`):**
   - `rebind_feature_topo_refs_pre_fid` matched `FeatureKind::BoundaryPatchG2 { support_face_id: Some(fid_ref), .. }` and ran `let (pfid, _) = map_face(*fid_ref); *fid_ref = pfid;`, discarding the mapped `FaceSignature`.
4. **Misleading G2 Label & Non-Interactive Surfacing UI (`property_manager.rs:3952–4106`, `4236–4303`):**
   - `BoundaryPatchG2` displayed `"Keine (frei G2)"` / `"None (free G2)"` (`L4035`) when no support face was bound, falsely implying G2 continuity for a free C0 plate fill; clicking `"Flaeche binden"` wrote only `support_face_id` without `support_face_signature`; no Requested-vs-Achieved seam continuity report existed.
   - `RuledSurface` (`L3952–3970`) and `GuideLoft` (`L4070–4106`) rendered only read-only point counts (`Profil A: N Pkt. | Profil B: M Pkt.`) with zero way to select user sketches, B-Rep face loops, or B-Rep edge chains.
   - `FillPatch` (`L4236–4303`) offered hardcoded rectangle/saddle/triangle buttons instead of real 2D/3D sketch or 3D B-Rep boundary selectors.
   - `SurfaceExtend` (`L4000–4021`) always printed `"Ziel-Flaeche: F{}"` without an explicit missing-selection warning.
5. **Baseline Test Coupling (`feature_cmd.rs:3357–3385`):**
   - `pending_v5_sheet_metal_text_engrave_thicken_and_fill_patch_preview_and_commit` started `FillPatch` and `RuledSurface` with `&[], &[]` and asserted immediate success from the hardcoded default rectangles.

---

## 2. Cycle 18 Changes Implemented

### 2.1 Fail-Closed Command Initialization, Validation & Continuity State (`crates/hainbuch-app/src/commands/feature_cmd.rs`)

- **Zero Hardcoded Geometry:** Deleted all hardcoded default rectangles and guide curves from `PendingFeatureCmd::start_with_mesh` for `FillPatch`, `RuledSurface`, `BoundaryPatchG2`, and `GuideLoft`. Commands initialize with empty point vectors and `None` profile/guide refs, pre-filling **only** when the user made an unambiguous selection prior to invoking the command (e.g., 1 selected face on `BoundaryPatchG2` binds `support_face_id` + `support_face_signature` + `Some(BoundaryPatchMode::SupportedG1Tangent)` while keeping boundary empty so commit still blocks until a real boundary is chosen).
- **Zero Silent Face-1 Fallback:** `SurfaceExtend` initializes `face_id = selected_faces.first().copied().unwrap_or(0)` and captures `face_signature` only when `face_id > 0`.
- **Unified Fail-Closed Validation (`validate_surfacing_kind`):** Shared by both `instant_prerequisite_validation_error` and `validate_before_commit` so instant preview and commit enforce identical rules:
  - Missing profiles, loops, guide curves, `SurfaceExtend` target face (`face_id == 0`), or required support face in `SupportedG1Tangent` / `SupportedG2Curvature` mode fail closed with bilingual diagnostics.
  - Non-finite coordinates, degenerate/collinear manual loops (`< 3` distinct points or zero enclosed area), degenerate guide curves (`< 2` points or zero length), invalid edge IDs (`0`), and identical Profile A / Profile B bindings fail closed with `0` Undo steps and zero document mutation.
- **Cycle 14 Preview Identity & Continuity Transport Parity:**
  - Added `pub preview_surface_continuity: Option<SurfaceSeamContinuityReport>` and `pub fn current_preview_surface_continuity_if_fresh(&self) -> Option<&SurfaceSeamContinuityReport>` on `PendingFeatureCmd`.
  - Populated from both sync `RebuildOutput::surface_continuity_reports` and async `PreviewJobResult::surface_continuity`.
  - Cleared immediately inside `clear_stale_preview_output()` (on `mark_dirty()`, `invalidate_for_external_change()`, `cancel_preview()`, pre-debounce identity mismatch, and prerequisite validation failures) so stale continuity readouts can never resurface.
  - All new fields on `FeatureKind` (`SurfaceProfileRef`, `SurfaceGuideRef`, `BoundaryPatchMode`, `support_face_signature`) serialize canonically into Cycle 14's `PreviewRequestIdentity`.
  - Added `pub show_surface_zebra_diagnostic: bool` (default `false`) as a strictly visual-only viewport diagnostic toggle that never mutates geometry or `request_generation`.
- **Full Field Preservation on Commit:** `PendingFeatureCmd::commit` backfills any missing `FaceSignature` / `EdgeSignature` from the live mesh and commits the complete `FeatureKind` via `push_feature` + `auto_bind_tnp_for_feature`.

### 2.2 Real Manual Surfacing PropertyManager UI & TNP Signature Preservation (`crates/hainbuch-app/src/ui/property_manager.rs`)

- **Fixed `rebind_feature_topo_refs_pre_fid`:** Preserves and maps `support_face_signature` (`*fid_ref = pfid; *support_face_signature = psig;`) on `BoundaryPatchG2`, and rebinds `FaceOuterLoop` / `EdgeChain` topological IDs and signatures inside `SurfaceProfileRef` and `SurfaceGuideRef` across `FillPatch`, `RuledSurface`, `BoundaryPatchG2`, and `GuideLoft`.
- **Real `f64` Profile & Guide Selectors (`SurfacePickerCatalog`, `draw_surface_profile_selector`, `draw_surface_guide_selector`):**
  - Lists upstream 2D Sketches (`Sketch` / `SketchOnFace`, showing valid closed profile count vs explicit open/empty warning) and 3D Sketches (`Sketch3D`).
  - Supports binding live 3D B-Rep face outer loops (`SurfaceProfileRef::FaceOuterLoop` capturing `face_id` + `FaceSignature`) and 3D B-Rep edge chains (`SurfaceProfileRef::EdgeChain` / `SurfaceGuideRef::EdgeChain` capturing `edge_ids` + `EdgeSignature`s) with live OCCT `f64` chain closure and uniqueness feedback (`ordered_edge_chain_points_f64` / `face_outer_boundary_points_f64`).
  - Supports manual `f64` 3D point entry using `i18n` length controls (`mm` / `in`), explicit `Orientierung umkehren` / `Reverse Orientation` toggle, visible `f64` start/end/point-count/closure/bounds/length summaries, and prominent red missing-input warnings.
  - Disables the PropertyManager `OK` button with diagnostic hover text whenever required surfacing inputs fail `validate_before_commit()`.
- **Honest `BoundaryPatchG2` Mode & Continuity Readout:**
  - Replaced misleading `"Keine (frei G2)"` with explicit `BoundaryPatchMode` options:
    - `Freie C0-Plattenflaeche (kein G2-Nachweis)` (`FreeC0Plate`)
    - `G1-Tangential an Stuetzflaeche` (`SupportedG1Tangent`)
    - `G2-Kruemmungsstetig an Stuetzflaeche` (`SupportedG2Curvature`)
  - Binding a support face captures BOTH `support_face_id` and `support_face_signature`; clearing removes both.
  - `draw_surface_continuity_report_card` renders Requested vs. Achieved `SeamContinuityLevel`, qualified seam count, `max_position_gap_mm`, `max_normal_angle_deg`, `max_curvature_diff_inv_mm` **only** when `G2Curvature` is requested (explicitly flagging `UNVERIFIZIERT` if derivatives failed), declared tolerances, rejection diagnostics, and the explicit discrete-sampling caveat.
  - Exposes the optional visual-only checkbox: `Zebra / Kruemmungskamm (nur visuelle Diagnose, kein Nachweis)`.
- **`SurfaceExtend` Honesty:** Displays `"Keine Flaeche gewaehlt — bitte 3D-Flaeche waehlen"` whenever `face_id == 0` (never fabricating `F1`), captures `FaceSignature` on bind, and provides explicit `"Loesen"` reset.

### 2.3 Icon Test Compatibility (`crates/hainbuch-app/src/ui/icons.rs`)

- Updated the `FeatureKind::FillPatch` test literal at `L3529` with `boundary_ref: None`.

---

## 3. Verification & Honest Limits

### Local macOS ARM64 Verification Evidence

- **Formatting (`rustfmt --edition 2021 --check`):** PASS (`0` diffs across `feature_cmd.rs`, `property_manager.rs`, `icons.rs`).
- **Strict Clippy (`cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`):** PASS (`0` warnings in `1.54s`).
- **Zero-Panic Static Audit (non-test code):** `0` non-test `unwrap()`/`expect()`/`panic!()`/`todo!()`/`unimplemented!()`/`unreachable!()` hits across `feature_cmd.rs`, `property_manager.rs`, and `icons.rs`.
- **Release Unit & Headless `egui` Suite (`OMP_NUM_THREADS=1 cargo test --release -p hainbuch-app -- commands::feature_cmd::tests ui::property_manager::tests ui::icons::tests`):** **`27 passed; 0 failed; 0 ignored`** (`15.93s` test execution):
  - `commands::feature_cmd::tests`: **20/20 PASS** — including `surfacing_commands_start_empty_fail_closed_and_preselect_unambiguously`, `surfacing_asymmetric_guide_loft_and_boundary_patch_continuity_preview_identity`, and updated `pending_v5_sheet_metal_text_engrave_thicken_and_fill_patch_preview_and_commit` (verifying empty fail-closed rejection with `0` Undo, real asymmetric 2D/3D profiles, `GuideLoft` preview-vs-commit volume parity, `FreeC0Plate` honest `G0Position` report, `PreviewRequestIdentity` sensitivity, and fail-closed rejection of late cancelled `SurfaceSeamContinuityReport`).
  - `ui::property_manager::tests`: **5/5 PASS** — including updated `surface_extend_pending_command_syncs_3d_face_selection_live` (asserting `face_id == 0` fail-closed before selection), `rebind_feature_topo_refs_pre_fid_preserves_boundary_patch_support_signature`, and multi-frame headless `egui::Context::run` `property_manager_egui_manual_surfacing_ui_honest_continuity_and_visual_zebra`.
  - `ui::icons::tests`: **2/2 PASS**.

### Honest Engineering Limits

1. **Discrete Sampling Caveat:** Seam continuity metrics (`max_position_gap_mm`, `max_normal_angle_deg`, `max_curvature_diff_inv_mm`) are evaluated at deterministic discrete sample points along identified B-Rep seam edges (`samples_per_edge`); this is an engineering diagnostic check, **not** a symbolic global continuity proof and **not** a manufacturing / OEM release certification.
2. **Visual-Only Diagnostics:** The `Zebra / Kruemmungskamm (nur visuelle Diagnose, kein Nachweis)` toggle is purely visual and never modifies B-Rep geometry or proves G1/G2 continuity.
3. **Headless `egui` Testing:** PropertyManager UI tests execute via headless `egui::Context::run` without OS window-system or macOS TCC screen-capture interaction.
