# NIST FTC-07 STEP Interoperability Audit (`AP203` + `AP242` Semantic PMI) & Hainbuch AP242 Export Verification

**Branch / Baseline:** `fix/v19-16-assembly-step-reference` (based on `eb0a630`, upgrading Cycle 9 `fix/v19-15-contact-pmi-integrity` and Cycle 8 `fix/v19-14-load-contract-step-import`)  
**Host Kernel:** OpenCASCADE Technology (OCCT) `7.9.3` (macOS ARM64)  
**External Validator Availability:** Local NIST STEP File Analyzer (`sfa-cl`) is **NOT installed** on this macOS host and was **NOT executed**. All AP242 verification below relies transparently on:
1. Official public-domain NIST FTC-07 test data (`nist.gov`, SHA-256 verified) and NIST Feature & Specification Index (`nist_ftc_07_asme1_rd_fsi.pdf`, Rev. D), gated by `HAINBUCH_REQUIRE_NIST=1` when mandatory live NIST execution is required,
2. Strict ISO 10303-21 / AP242 Part-21 schema, unit, entity-graph, and semantic PMI hydration (`crates/hainbuch-core/src/step_validation.rs::audit_step_part21_graph`, `parse_step_ap242_semantic_pmi`, `verify_step_validation_properties_classified`, `hydrate_step_semantic_pmi_file`), and
3. Independent OpenCASCADE `STEPCAFControl_Reader` (`XCAFDoc_DimTolTool`) round-trip readback (`crates/hainbuch-kernel/cpp/occt_bridge.cpp::hainbuch_inspect_step_xcaf_pmi_json`) plus classified solid/surface separation with preserved supplemental B-Rep provenance (`hainbuch_import_step_classified_with_supplemental`).

---

## 1. Official NIST FTC-07 Dataset Provenance & Public-Domain Attribution

> **NIST Public-Domain Acknowledgement:** The FTC-07 test case definitions, drawings, and STEP files used in this interoperability audit were developed by the National Institute of Standards and Technology (NIST) under the **MBE PMI Validation and Conformance Testing Project** (<https://www.nist.gov/el/intelligent-systems-division-735/mbe-pmi-validation-and-conformance-testing-project>). Pursuant to 17 U.S.C. § 105, these NIST works are in the public domain and available without restriction. Their use in Hainbuch CAD interoperability testing does not imply any recommendation or endorsement by NIST. No NIST logo is used.

Downloaded directly from `nist.gov` over standard HTTPS (kept outside git tracking in local inspection scratch storage; CI tests run against both the live local files when `HAINBUCH_NIST_FTC07_DIR` is present and a compact, self-contained NIST FTC-07-schema AP242 regression fixture inside `crates/hainbuch-core/tests/nist_step_interop_lab.rs`):

| Artifact | Official NIST URL | Last-Modified (HTTP) | Size (bytes) | SHA-256 |
|---|---|---|---:|---|
| `NIST-PMI-STEP-Files.zip` | `https://www.nist.gov/document/nist-pmi-step-files` → `https://www.nist.gov/system/files/documents/noindex/2024/06/19/NIST-PMI-STEP-Files.zip` | `2024-06-19 16:43:59 GMT` | `13,976,599` | `8fa78429e6d8d9b0d7681d223b6aa9ec98c3772185c55b1a0e3679b21c181911` |
| `NIST_MBE_PMI_FTC_Definitions.zip` | `https://www.nist.gov/document/nist-ftc-test-case-definitions` → `https://www.nist.gov/system/files/documents/noindex/2022/07/19/NIST_MBE_PMI_FTC_Definitions.zip` | `2022-07-19 20:17:08 GMT` | `8,707,409` | `3762211e6c5e6c75055f56366abe59c43d5824468fb313d7818ba8ee6b777c15` |
| `AP203 geometry only/nist_ftc_07_asme1_rd.stp` | Inside `NIST-PMI-STEP-Files.zip` | `2022-06-13` (archive entry) | `402,531` | `a0bc551656780b26d7a0ee1beedbc07d43f41efa092f74f3c2d8383417f04481` |
| `nist_ftc_07_asme1_ap242-e2.stp` | Inside `NIST-PMI-STEP-Files.zip` (`AP242 Ed. 2`) | `2022-05-27` (archive entry) | `1,478,375` | `aa8115c12e12a99cc439477cbfd222916f9ec629fbb3c9002b18e0c264c9a892` |
| `PDF/nist_ftc_07_asme1_rd.pdf` | Inside `NIST-PMI-STEP-Files.zip` (Rev. D drawing) | `2016-04-14` (archive entry) | `720,347` | `fcb214aa1aee70040b11eed88b65ebe42104f2ce1d0e94cb06668a75f8ec2456` |
| `nist_ftc_07_asme1_rd_fsi.pdf` | Inside `NIST_MBE_PMI_FTC_Definitions.zip` (Rev. D FSI, `2016-12-16`) | `2016-12-16` (archive entry) | `108,355` | `60f98806b4621fb1a0229088dd699b250ffcd628f7272358f8df7e8b049e2a50` |

Note from NIST's `README.txt`: the STEP files in `NIST-PMI-STEP-Files.zip` were generated from the FTC CAD models and are explicitly noted by NIST as real-world translator outputs (not guaranteed error-free).

---

## 2. Exact Desktop STEP Import Path Trace (Cycle 8 Upgraded)

The Desktop application STEP import flow (both `File -> Import STEP` and direct file open / drag-and-drop) now performs classified solid-vs-supplemental-surface separation, exact solid/mixed CAx-IF GVP matching, and semantic AP242 PMI hydration with atomic Undo/Redo:

1. `crates/hainbuch-app/src/app.rs` (`HainbuchCadApp::import_step_path` and `HainbuchCadApp::open_part_or_project_path` for `StartupFileKind::ExternalCad`):
   - Captures an atomic undo checkpoint (`self.ctrl.push_undo_atomic()` / `replace_document(..., push_undo=true)`) BEFORE pushing `FeatureKind::ImportedStep { path }` and mutating PMI.
   - Rebuilds the imported B-Rep solid (`self.ctrl.rebuild()`), invokes `self.ctrl.doc.hydrate_step_semantic_pmi(path, &self.ctrl.mesh, &self.ctrl.tnp_registry)`, and syncs `self.workspaces.drawing.drawing_cfg.{datum_tags, gdt_callouts}` and `self.dimxpert` from `self.ctrl.doc`.
   - A single Undo (`Ctrl+Z`) atomically rolls back BOTH `ImportedStep` AND all hydrated `pmi_datums`, `pmi_gdt`, `pmi_dimensions`, `pmi_unsupported_or_complex`, `pmi_hydration_report`, and drawing/DimXpert state; Redo (`Ctrl+Y`) restores all of them cleanly.
2. `crates/hainbuch-core/src/eval.rs` (`FeatureKind::ImportedStep { path }`):
   - Calls `crate::document::import_cad_file_classified(path)` → `BrepSolid::import_step_classified(path)`.
   - Evaluates `step_validation::verify_step_validation_properties_classified(...)` against the extracted primary solid's volume, surface area, CoG, AND bounding-box corners, explicitly distinguishing `SolidOnly`, `SolidOnlySeparatedFromSupplemental`, `SolidWithAmbiguousMixedGeometry`, `ShellOnly`, and `PollutedWithOpenShells` (so polluted open shells can NEVER produce a misleading `Verified` status).
   - Stores per-feature `StepImportEvaluationReport` in `RebuildOutput::step_import_reports` and emits visible `FeatureDiagnostic::warning` entries for separated supplemental surfaces, ambiguous mixed geometry, shell-only imports, and CAx-IF GVP discrepancies.
3. `crates/hainbuch-kernel/src/lib.rs` (`BrepSolid::import_step_classified`) → `crates/hainbuch-kernel/cpp/occt_bridge.cpp` (`import_step_classified_impl` / `hainbuch_import_step_classified`):
   - Reads via `STEPControl_Reader` and inspects OCCT `StepData_StepModel` + `Transfer_TransientProcess` provenance (`ADVANCED_BREP_SHAPE_REPRESENTATION` vs `MANIFOLD_SURFACE_SHAPE_REPRESENTATION` / `GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION` / `SHELL_BASED_SURFACE_MODEL`).
   - Partitions transferred `TopAbs_SOLID` bodies from standalone `TopAbs_SHELL`/`TopAbs_FACE`/`TopAbs_EDGE` entities:
     - **Clean single/multi-solid (`CleanSingleSolid` / `CleanMultiSolid`):** preserves all solids intact (including multi-body/assembly compounds).
     - **Shell-only (`ShellOnly`, 0 solids, `>= 1` open shells):** validates via `finalize_open_surface_shape` and preserves open shell geometry without silent discard.
     - **Solid + small supplemental construction/PMI open shells (`SolidWithSupplementalSurfaces`, e.g. NIST FTC-07 `'Fill.1'`):** extracts the clean manifold solid(s) as the primary modeling/mass/GVP B-Rep while reporting exact supplemental shell/face counts, area, and STEP entity names.
     - **Unsupported/ambiguous mixed geometry (`AmbiguousMixedGeometry`, e.g. unattributed open shells, closed loose shells, or standalone surface area `> 5%` of primary solid area):** extracts the clean solid(s) AND flags ambiguity visibly fail-closed in `StepImportClassification::ambiguity_reasons`, diagnostics, and GVP.
4. `crates/hainbuch-core/src/document/mod.rs` (`PartDocument::hydrate_step_semantic_pmi`) → `crates/hainbuch-core/src/step_validation.rs` (`hydrate_step_semantic_pmi_file`):
   - Reuses `parse_step_ap242_semantic_pmi` (strict SI conversion `mm` / `rad`, immune to OCCT 7.9.3's unscaled inch dimension bug and silent flatness/general-profile drops) cross-checked by OCCT `inspect_step_xcaf_pmi` 6-DOF face geometry.
   - Binds every resolved datum, GD&T callout, and dimensional tolerance via pure 3D geometric correspondence (surface type, cylinder axis/diameter, plane normal/offset, boundary vertex bbox/centroid — NEVER blind index guessing) to live `target_face_id` + persistent `TnpFaceKey` + `FaceSignature`.
   - Persists hydrated dimensional tolerances (`PartDocument::pmi_dimensions`) and explicit fail-closed `PartDocument::pmi_unsupported_or_complex` records (`(P)` projected zone, `(M)`/`(L)` MMC/LMC, `<ST>`, unit-area, unequal bilateral, composite FCF, product-wide general profile without explicit face subset, unbound targets) with `#[serde(default)]` for 100% `.hcad`/`.hcproj` backwards compatibility and `StepPmiHydrationReport::is_release_grade_complete = false` whenever any complex/unsupported/unresolved item exists.

---

## 3. NIST FTC-07 Geometry & CAx-IF GVP Measurements vs Reference

Independent reference values come directly from the CAx-IF Geometric Validation Properties embedded in `nist_ftc_07_asme1_ap242-e2.stp` (`#13283–#13294`, `#13661–#13670`, declared in `INCH` units):
- **Reference Volume:** `105.34209 in³` = `1,726,247.570 mm³`
- **Reference Surface Area:** `606.626874 in²` = `391,371.394 mm²`
- **Reference Center of Gravity:** `(0.0302177316, -2.5415861506, 0.00138317) in` = `(0.767530, -64.556288, 0.035133) mm`
- **Reference Bounding Box:** `[-6.1339745962, -4.85, -4.3839745962]` to `[6.1339745962, 0.5, 4.3839745962] in` → Size `12.267949 × 5.350000 × 8.767949 in` = `311.605910 × 135.890000 × 222.705910 mm`

### Measured Results via Desktop Import Path — Vorher (Baseline `7278f00`) vs Nachher (Cycle 8)

| Metric | NIST Independent Reference (mm) | FTC-07 `AP203` (`nist_ftc_07_asme1_rd.stp`) | FTC-07 `AP242-e2` **Vorher** (`7278f00`) | FTC-07 `AP242-e2` **Nachher** (Cycle 8) | Improvement / Notes |
|---|---:|---:|---:|---:|---|
| Schema (`FILE_SCHEMA`) | — | `CONFIG_CONTROL_DESIGN` | `AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 3 1 4 }` | `AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 3 1 4 }` | SHA-256 verified (`a0bc5516…` / `aa8115c1…`) |
| `validate_geometry_report().is_valid` | Watertight | **`true`** | **`false`** (`Open shell(s) detected: 2`) | **`true`** (`0` open shells, `0` BRepCheck issues) | `'Fill.1'` helper shells cleanly separated |
| Solids / Shells / Open Shells | `1 / 1 / 0` | `1 / 1 / 0` | `1 / 3 / 2` | **`1 / 1 / 0`** | `2` supplemental `'Fill.1'` shells (`15.59 mm²`) reported separately |
| Faces / Edges | — | `269 / 630` | `306 / 909` | **`304 / 896`** | Exact `'Solid1'` closed B-Rep (`2` `'Fill.1'` faces segregated) |
| Volume (`mm³`) | `1,726,247.570` | `1,726,247.580` (`rel 5.42e-9`) | `1,726,618.424` (`+370.85 mm³`, `rel 2.15e-4`) | **`1,726,244.149`** (`-3.42 mm³`, `rel 1.98e-6`) | **108× smaller error** (`+370.8 mm³` contamination eliminated) |
| Surface Area (`mm²`) | `391,371.394` | `391,371.347` (`rel 1.19e-7`) | `391,386.830` (`+15.44 mm²`, `rel 3.94e-5`) | **`391,371.238`** (`-0.16 mm²`, `rel 3.98e-7`) | **99× smaller error** (`+15.59 mm²` `'Fill.1'` eliminated) |
| Center of Gravity (`mm`) | `[0.767530, -64.556288, 0.035133]` | `[0.767526, -64.556277, 0.035131]` (`err 0.000013 mm`) | `[0.749990, -64.543776, 0.056630]` (`err 0.0304 mm`) | **`[0.767582, -64.556620, 0.035063]`** (`err 0.000343 mm`) | **89× smaller error** (`0.34 µm`) |
| Bounding Box Size (`mm`) | `[311.6059, 135.8900, 222.7059]` | `[311.6059, 135.8900, 222.7059]` (`err < 1e-4 mm`) | `[352.0180, 135.8900, 263.1180]` (`+40.412 mm` X/Z) | **`[311.6059, 135.8900, 222.7059]`** (`dBBox = 1.02e-7 mm`) | **Exact AP203 match** (`+40.4 mm` contamination eliminated) |
| CAx-IF GVP (`verify_step_validation_properties_classified`) | Present in AP242-e2 only | `NotPresent` | Misleading `Verified` (`checked=6`) over open shells | **`Verified`** (`SolidOnlySeparatedFromSupplemental`, `checked=8` incl. bbox; polluted open shells fail closed as `Discrepancy`) | Both `#13292` (solid) & `#13668` (part) + bbox corners verified |
| Desktop `PartDocument` Hydrated PMI | `0` (AP203) / `5 datums, 27 GDT, 17 dims` (AP242-e2) | `0 / 0 / 0` | `0 / 0 / 0` (**not hydrated**) | **`5/5` datums, `26/27` face-bound GDTs, `17/17` SI dimensions, `0` unresolved targets, `23` fail-closed complex/unsupported records (`is_release_grade_complete=false`)** | Full TNP + `FaceSignature` bindings; `T19` product-wide profile + `(P)`/`(M)`/`<ST>`/unit-area/composite FCFs flagged transparently |

**Cycle 8 Solid-vs-Supplemental Geometry Resolution on `nist_ftc_07_asme1_ap242-e2.stp`:**  
`import_step_classified` inspects `StepData_StepModel` + `Transfer_TransientProcess` and separates `#13541 = ADVANCED_BREP_SHAPE_REPRESENTATION` (`1` closed `MANIFOLD_SOLID_BREP` `'Solid1'`, `304` faces) from `#13542 = MANIFOLD_SURFACE_SHAPE_REPRESENTATION` (`2` `'Fill.1'` `OPEN_SHELL` helper patches, `15.59 mm²` = `0.004%` of solid area), classifying the import as `SolidWithSupplementalSurfaces` while surfacing a clear non-error diagnostic and preserving full support for `ShellOnly`, `CleanMultiSolid`, and fail-closed `AmbiguousMixedGeometry` (`> 5%` surface area or unattributed shells).

**Cycle 8 Live NIST FTC-07 Lifecycle Proofs:**
- **Hydrated Key Specifications:** `T2` (`#13984`, `Perpendicularity Ø0.381 mm | A` on Datum B cylinder, `(P 10.795 mm)` flagged fail-closed), `T3` (`#14025`, `Position Ø0.508 mm | A|B` on Datum C cylinder, `(P 10.795 mm)` flagged fail-closed), `D1` (`#15130`, `Ø6.350 +0.0762/-0.0000 mm` on both Datum B half-cylinders), `T8` (`#14257`, `Flatness 0.254 mm` on F27 plane with `DEFINED_AREA_UNIT` flagged), `T9` (`#14290`, `Parallelism 0.762 mm | A` on F27 plane), and `T19` (`#13917`, general product profile flagged fail-closed as `ProductWideWithoutExplicitFaces`).
- **Save / Reopen:** `.hcad` JSON and `.hcproj` archive round-trips preserve all `5` datums, `26` GDTs, `17` SI dimensions, `23` fail-closed records, `TnpFaceKey`s, and `FaceSignature`s.
- **TNP-Edit:** Adding a live parametric `ExtrudeCut` pocket onto the imported NIST FTC-07 solid triggered OCCT `UnifySameDomain` merging the 2 Datum B half-cylinders (`76.01 mm²` each) into one 360° cylinder (`152.01 mm²`, renumbered `F#146 → F#147`); `TnpRegistry` merge-ancestry and `sync_pmi_bindings` tracked `T2`, `T3`, `D1`, and Datums `A..E` cleanly to their exact physical bores (`Datum B` at `[-142.875, 8.890, 98.425] mm`, `Ø6.350 mm`) with zero scrambling.
- **AP242 Export Round-Trip:** `export_step_ap242_with_pmi_verified(..., strict_bindings=true)` re-exported all `5` datums and `26` face-bound GDTs with `ExplicitTnp` bindings, `0` unbound items, `0` dangling Part-21 `#id`s, `0` invalid unit entities, and `26/26` OCCT `STEPCAFControl_Reader` readback (including diametral `T2` `Ø0.381 | A` and `T3` `Ø0.508 | A|B`).
- **Desktop Atomic Undo / Redo:** Verified in headless `HainbuchCadApp` (`app.rs::desktop_step_import_hydrates_pmi_syncs_drawing_and_atomic_undo_redo`) that `import_step_path` and `open_part_or_project_path` hydrate PMI into `ctrl.doc` + `workspaces.drawing.drawing_cfg`, and a single Undo/Redo cleanly rolls back and restores both `ImportedStep` and all hydrated PMI state.

---

## 4. NIST FTC-07 AP242-e2 Semantic PMI Audit (`nist_ftc_07_asme1_ap242-e2.stp`)

### 4.1 Part-21 Entity-Graph Audit (`audit_step_part21_graph`)
- **Total Part-21 entities:** `17,010`
- **Duplicate `#id`s:** `0`
- **Dangling `#id` references:** `0`
- **Invalid unit entities (`PLANE_ANGLE_UNIT/.METRE.`):** `0`
- **Semantic PMI inventory extracted by `parse_step_ap242_semantic_pmi`:**
  - **5 Datums** (`A`, `B`, `C`, `D`, `E`), all 5 linked via `DATUM_FEATURE` → `SHAPE_ASPECT_RELATIONSHIP` → `GEOMETRIC_ITEM_SPECIFIC_USAGE` → real `ADVANCED_FACE`s:
    - `A` (`#13680`, `DF #13681`): 2 planar faces (`#9659`, `#3338`, `Y = +12.700 mm`, normal `(0, 1, 0)`)
    - `B` (`#13725`, `DF #13726`): 2 cylindrical faces (`#8414`, `#8379`, `Ø6.350 mm` = `Ø0.250 in`)
    - `C` (`#13766`, `DF #13767`): 2 cylindrical faces (`#8582`, `#8547`, `Ø6.350 mm` = `Ø0.250 in`)
    - `D` (`#13807`, `DF #13808`): 4 planar faces (`#10681`, `#1210`, `#8892`, `#9979`)
    - `E` (`#13857`, `DF #13858`): 4 planar faces (`#12520`, `#179`, `#12476`, `#12564`)
  - **17 Semantic Dimensions** (`12 DIMENSIONAL_SIZE` + `5 DIMENSIONAL_LOCATION`), matching NIST FSI Rev. D `D1` through `D17` 1-to-1.
  - **27 Semantic Geometric Tolerances** (`1 FLATNESS_TOLERANCE`, `1 PERPENDICULARITY_TOLERANCE`, `1 PARALLELISM_TOLERANCE`, `12 POSITION_TOLERANCE`, `12 SURFACE_PROFILE_TOLERANCE`), covering all 19 NIST FSI Rev. D specifications `T1` through `T19` (composite two-segment callouts are represented as pairs of `GEOMETRIC_TOLERANCE` entities).

### 4.2 Detailed Check of Explicit Dimensions & Datum-Linked Tolerances vs NIST FSI Rev. D

| NIST FSI ID | Part-21 Entity | Specification (NIST FSI Rev. D, INCH) | `parse_step_ap242_semantic_pmi` (Native / mm) | Target `ADVANCED_FACE`s & Surface Geometry | OCCT `7.9.3` `STEPCAFControl_Reader` Cross-Check |
|---|---|---|---|---|---|
| **`D1`** (Dimension) | `#15130` (`DIMENSIONAL_SIZE`) | `Ø.250 +.003/-.000` on Datum B (`F3`) | `0.250 in` (`6.3500 mm`), `+0.003 / -0.000 in` (`+0.0762 / -0.0000 mm`) | `#8414`, `#8379` (`CYLINDRICAL_SURFACE`, measured `Ø6.3500 mm`) | **Upstream OCCT unit bug:** reads nominal `0.25` (unscaled **in**) with `hiTol=0.0762` (scaled **mm**), faces `[147, 146]` |
| **`D17`** (Range Dim) | `#16188` (`DIMENSIONAL_SIZE`) | `R.012 - .022` on face seal groove (`F51-F52`) | `lower=0.012 in` (`0.3048 mm`), `nom=0.017 in` (`0.4318 mm`), `upper=0.022 in` (`0.5588 mm`) | 32 fillet `ADVANCED_FACE`s | **Upstream OCCT bug:** drops `0.012` lower limit and reports `loB=0.017, hiB=0.022` (unscaled **in**) |
| **`T2`** (Datum-Linked GDT) | `#13984` (`PERPENDICULARITY_TOLERANCE`) | `Perpendicularity Ø.015 (P) .425 \| A` on Datum B (`F3`) | `0.015 in` (`0.3810 mm`), `diametral=true`, `DRF=[A]`, modifier `PROJECTED_ZONE` | `#8414`, `#8379` (`CYLINDRICAL_SURFACE`, Datum B) | **Match:** `perpendicularity`, `0.381 mm`, `diametral=true`, `datums=[A]`, 2 faces `[147, 146]` |
| **`T3`** (Datum-Linked GDT) | `#14025` (`POSITION_TOLERANCE`) | `Position Ø.020 (P) .425 \| A \| B` on Datum C (`F5`) | `0.020 in` (`0.5080 mm`), `diametral=true`, `DRF=[A, B]`, modifier `PROJECTED_ZONE` | `#8582`, `#8547` (`CYLINDRICAL_SURFACE`, Datum C) | **Match:** `position`, `0.508 mm`, `diametral=true`, `datums=[A, B]`, 2 faces `[151, 150]` |
| **`T8`** (Form GDT) | `#14257` (`FLATNESS_TOLERANCE`) | `Flatness .01 / Ø1.00` on Bottom Inside Surface (`F27`) | `0.010 in` (`0.2540 mm`), modifier `DEFINED_AREA_UNIT` | `#10770` (`PLANE`, `Y = -115.570 mm`) | **Dropped by OCCT `7.9.3`** (`0` flatness tolerances returned) |
| **`T9`** (Datum-Linked GDT) | `#14290` (`PARALLELISM_TOLERANCE`) | `Parallelism .03 \| A` on Bottom Inside Surface (`F27`) | `0.030 in` (`0.7620 mm`), `DRF=[A]` | `#10770` (`PLANE`, `Y = -115.570 mm`) | **Match:** `parallelism`, `0.762 mm`, `datums=[A]`, 1 face `[227]` |
| **`T19`** (General Profile) | `#13917` (`SURFACE_PROFILE_TOLERANCE`) | `Profile .06 \| A \| B \| C` (all untoleranced surfaces) | `0.060 in` (`1.5240 mm`), `DRF=[A, B, C]`, `applies_to_product_shape=true` | `#15` (`PRODUCT_DEFINITION_SHAPE`) | **Dropped by OCCT `7.9.3`** (25 of 27 tolerances returned) |

**Key Takeaway:** Adding our pure-Rust ISO 10303-242 semantic PMI extractor in `crates/hainbuch-core/src/step_validation.rs` avoids both upstream OCCT `7.9.3` `STEPCAFControl_Reader` bugs (inconsistent inch/mm scaling on dimensions and silent omission of `FLATNESS_TOLERANCE` with defined area unit + product-level profile tolerance) while resolving every datum, dimension, and tolerance to its exact target `ADVANCED_FACE`s and verified SI millimeter values.

---

## 5. Independent Verification of Hainbuch's Own AP242 Export (`drawing::export_step_ap242_with_pmi_verified`)

### 5.1 Real Defects Found During Initial Independent Audit (Baseline `c216464`)

Running independent Part-21 entity inspection AND OCCT `7.9.3` `STEPCAFControl_Reader` (`XCAFDoc_DimTolTool`) round-trip readback against Hainbuch's baseline `export_step_ap242_semantic_pmi_file` (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`) immediately exposed **three concrete ISO 10303-242 export bugs** (previously masked by a loose `|| text.contains("DATUM(")` assertion in unit tests):

1. **1000× Tolerance Unit Inflation (`SI_UNIT($,.METRE.)` instead of `SI_UNIT(.MILLI.,.METRE.)`):**  
   Even with `Interface_Static::SetCVal("write.step.unit", "MM")` and `XCAFDoc_DocumentTool::SetLengthUnit(doc, 1.0, UnitsMethods_LengthUnit_Millimeter)`, OCCT `7.9.3` `STEPCAFControl_Writer` emitted `LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(2.E-02), #u)` with `#u = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.) )`. On round-trip readback, OCCT `STEPCAFControl_Reader` therefore read `0.02 mm` flatness as **`20.0 mm`** (1000× too large).
2. **Dropped `DATUM_SYSTEM` and Dropped `PERPENDICULARITY_TOLERANCE`:**  
   Baseline `occt_bridge.cpp` never called `XCAFDimTolObjects_DatumObject::SetPosition(1..N)` (primary/secondary/tertiary compartment index). OCCT `STEPCAFControl_Writer` requires non-zero datum positions to build `DATUM_REFERENCE_COMPARTMENT` and `DATUM_SYSTEM`; without them, it emitted zero `DATUM_SYSTEM` entities, stripped datum references from `POSITION_TOLERANCE`, and **silently omitted `PERPENDICULARITY_TOLERANCE`** entirely (leaving orphan `LENGTH_MEASURE_WITH_UNIT` and `SHAPE_ASPECT` records).
3. **Invalid ISO 10303-41 `PLANE_ANGLE_UNIT() SI_UNIT($,.METRE.)`:**  
   For diametral tolerance zones (`Position` / `Concentricity`), OCCT `7.9.3` emitted `RUNOUT_ZONE_ORIENTATION` referencing `( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.METRE.) )` — pairing a plane-angle unit with `.METRE.` instead of `.RADIAN.`.

### 5.2 Targeted Fix Applied (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`)

1. Explicitly set `XCAFDoc_DocumentTool::SetLengthUnit(doc, 1.0, UnitsMethods_LengthUnit_Millimeter)` on the XCAF document.
2. Allocated cached per-`(datum_letter, position)` XCAF datum labels with explicit 1-based `dobj->SetPosition(pos)` for every datum reference frame compartment (handling arbitrary multi-order DRFs such as `A|B|C` and `B|A` in the same part while emitting standalone unreferenced datums at position `1`).
3. Normalized OCCT `7.9.3`'s transferred `StepData_StepModel` entities immediately before `writer.Write(...)`:
   - `StepDimTol_GeometricTolerance::Magnitude()` bare `.METRE.` `SI_UNIT` → `.MILLI.,.METRE.`
   - `StepBasic_SiUnitAndPlaneAngleUnit` erroneous `.METRE.` → `.RADIAN.` (no prefix)

### 5.3 Post-Fix Independent Verification Results

Verified in `crates/hainbuch-core/tests/nist_step_interop_lab.rs::hainbuch_ap242_export_independent_part21_and_occt_xcaf_roundtrip_audit` on a precision `80 × 30 × 50 mm` datum block with internal `Ø16 mm` bore (`3` TNP-bound datums `A, B, C`; `4` TNP-bound GD&T tolerances including swapped DRF `B|A`):

| Check | Method | Result |
|---|---|---|
| Envelope & Schema | `audit_step_part21_graph` | `ISO-10303-21;` valid; `FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'))` |
| Reference Integrity | `audit_step_part21_graph` | **`0` duplicate `#id`s, `0` dangling `#id` references, `0` invalid unit entities** |
| PMI Face Binding Integrity | `audit_step_part21_graph` | `3 DATUM`, `3 DATUM_FEATURE`, `3 DATUM_SYSTEM`, `4 GEOMETRIC_TOLERANCE`; **`0` unbound PMI aspects** |
| Pure-Rust AP242 Semantic Extraction | `parse_step_ap242_semantic_pmi` | All 3 datums (`A, B, C` on planes) & all 4 tolerances extracted in exact **`mm`**: Flatness `0.015 mm` (plane), Perpendicularity `0.025 mm \| A` (plane), Position `Ø0.040 mm \| A \| B \| C` (`Cylinder Ø16.0 mm`), Parallelism `0.030 mm \| B \| A` (plane) |
| Independent OCCT `7.9.3` XCAF Readback | `inspect_step_xcaf_pmi` (`STEPCAFControl_Reader`) | **4/4 tolerances read back with exact values (`0.015`, `0.025`, `0.040`, `0.030 mm`), exact `is_diametral`, exact DRF orders `[]`, `["A"]`, `["A","B","C"]`, `["B","A"]`, and valid 1-based B-Rep face IDs** |
| B-Rep Geometry Round-Trip | Desktop `PartDocument` + `ImportedStep` | `BRepCheck` valid, `0` open shells, volume & surface area drift `< 1e-5` |
| CAx-IF GVP on `export_step_ap242_with_pmi_verified` | `verify_step_validation_properties` | `NotPresent` on raw export (not yet auto-injected by `drawing.rs`); chaining `inject_step_validation_properties` produces `Verified` with `0` dangling `#id`s |

*(Note: NIST STEP File Analyzer `sfa-cl` was not available locally to run an external third-party EXPRESS schema validation pass; all Part-21 checks above are from Hainbuch's internal parser and OpenCASCADE `7.9.3` `STEPCAFControl_Reader`.)*

---

## 5.4 Cycle 9 Upgrade (`fix/v19-15-contact-pmi-integrity`, Base `3339c75`): Fail-Closed Export Fidelity Gate, Native XCAF `D1` + Verified Modifier Round-Trip, `HAINBUCH_REQUIRE_NIST=1` & `Fill.1` Provenance

### Baseline P1 Silent Semantic Degradation Reproduced (`3339c75` — Vorher)
1. **Desktop (`crates/hainbuch-app/src/app.rs`, `RibbonAction::ExportStepAp242`) & Agent/MCP (`crates/hainbuch-agent/src/session.rs`, `cad_export` `step_ap242`):** Both called `export_step_ap242_with_pmi_verified(..., false)` and ignored `PartDocument::pmi_dimensions`, `pmi_unsupported_or_complex`, `pmi_hydration_report`, and `step_import_provenance`. Exporting a hydrated NIST FTC-07 document (`23` unsupported/complex records, `17` dimensions, `is_release_grade_complete = false`) silently wrote a degraded STEP file with **`0/17` XCAF dimensions, `0` GDT modifiers, and omitted `T19 #13917`** while reporting clean success (`unbound_count = 0`).
2. **Silent Missing-NIST Pass (`nist_step_interop_lab.rs`):** When official NIST FTC-07 files were absent, the live test returned early with `ok` even if release/CI verification intended to enforce live NIST execution.
3. **Discarded `Fill.1` Supplemental Geometry (`import_step_classified`):** Separated `Fill.1` open shells (`2` shells, `15.59 mm²`) were discarded after counting without preserving recoverable B-Rep geometry or persisting explicit source provenance (`supplemental_geometry_omitted_from_primary_solid`) on `PartDocument`.

### Cycle 9 Fixes & Verified Results (Nachher)

| Area | Baseline (`3339c75` Vorher) | Cycle 9 (`fix/v19-15-contact-pmi-integrity` Nachher) | Verification Evidence |
|---|---|---|---|
| **Pre-Write Fail-Closed Fidelity Gate** | Silently wrote degraded STEP AP242 files with `0/17` dims and `0` modifiers | Unified `export_document_step_ap242_with_fidelity` (`StepAp242ExportFidelityPolicy::StrictLossless` vs `ExploratoryAllowLoss`) shared by Desktop (`HainbuchCadApp::export_step_ap242_to_path`) and Agent/MCP (`cad_export` `step_ap242`). `StrictLossless` refuses **BEFORE writing any byte** (`!step.exists() && !pmi_json.exists()`); `ExploratoryAllowLoss` (`allow_lossy_pmi_export=true`) surfaces quantified `StepAp242SemanticLossReport` in Desktop toast & MCP JSON. | Verified on live NIST FTC-07 (`nist_step_interop_lab`), Desktop (`app.rs`), and MCP (`session_tests.rs`). `T19 #13917` is never bound onto an arbitrary face. |
| **Native OCCT XCAF Dimensions (`D1`..`D17`)** | `0/17` native XCAF dimensions exported | Native `XCAFDimTolObjects_DimensionObject` export (`SizeDiameter`, `SizeRadius`, `SizeThickness`, `LocationLinearDistance`, `SizeAngular`, `LocationAngular`, multi-face `COMPOSITE_SHAPE_ASPECT`, negated signed `SetLowerTolValue(-lower_tol_si)` fix + `StepShape_ToleranceValue` `.MILLI.,.METRE.` normalization). Live NIST FTC-07 exports **`13/17`** face-bound dimensions natively (all `12 DIMENSIONAL_SIZE` incl. **`D1` `Ø6.350 +0.0762/-0.0000 mm`** on both Datum B half-cylinders & **`D17` `R0.3048..0.5588 mm`**, plus face-bound `DIMENSIONAL_LOCATION #15939`); the `4` `EDGE_CURVE`-targeted `DIMENSIONAL_LOCATION` specs (`#15178/#15285/#15466/#15545`) remain transparently omitted (`omitted_dimension_count = 4`, never guessed!). | Both pure-Rust Part-21 (`parse_step_ap242_semantic_pmi`) and independent OCCT `7.9.3` `STEPCAFControl_Reader` read back all `13/13` dimensions incl. `D1` (`Ø6.350`, `+0.0762`, `-0.0000 mm`, `2` faces). |
| **Verified OCCT XCAF GDT Modifiers** | `0` modifiers exported; `(M)`/`<ST>` grouped into `23` unsupported records | Verified native OCCT `7.9.3` export + round-trip for **`(M)`** (`SetMaterialRequirementModifier(M)`), **`(L)`** (`SetMaterialRequirementModifier(L)`), **`<ST>`** (`AddModifier(Statistical_Tolerance)`), **`(F)`** (`Free_State`), and **`(T)`** (`Tangent_Plane`). Live NIST FTC-07 hydrates & round-trips all **`5/5`** natively supported modifiers (**`4× (M)`** + **`1× <ST>`**) via BOTH Part-21 AND independent OCCT XCAF readback (reducing `unsupported_or_complex` from `23` → `18`). | **Honest OCCT `7.9.3` boundary proven via C++ probe:** `(P)` `ProjectedToleranceZone` is mangled by OCCT `7.9.3` `STEPCAFControl_Writer` into `RUNOUT_ZONE_DEFINITION` / `RUNOUT_ZONE_ORIENTATION(10.795 rad)` and reads back empty (`zoneMod = None`). Therefore `(P)` (`4×`), `DefinedAreaUnit` (`1×`), composite FCF (`12×`), and `T19` (`1×`) stay strictly fail-closed (`18` records). |
| **`HAINBUCH_REQUIRE_NIST=1` Gate** | Silently passed when official FTC-07 files were missing | `resolve_nist_ftc07_files` explicitly panics with searched paths when `HAINBUCH_REQUIRE_NIST=1` and SHA-256-pinned FTC-07 files are absent; unset env keeps self-contained CI path passing. | Verified via `require_nist_env_gate_fails_closed_when_official_files_missing` AND live CLI (`HAINBUCH_REQUIRE_NIST=1 HAINBUCH_NIST_FTC07_DIR=/tmp/hainbuch_nonexistent_nist_dir` → exit `101`; verified dataset → `8/8 PASS`). |
| **`Fill.1` Supplemental Surfaces Provenance** | Separated open shells discarded after counting | `import_step_classified_with_supplemental` preserves separated supplemental B-Rep (`supplemental_shape: Option<BrepSolid>`) + bbox + `source_sha256` + preview triangle count + recoverable `supplemental_brep_ascii` (`<= 256 KiB`) on `StepImportEvaluationReport` and `PartDocument::step_import_provenance` (`supplemental_geometry_omitted_from_primary_solid = true`), restorable via `restore_supplemental_shape()`. | Live NIST FTC-07 restores exact `'Fill.1'` (`2` open shells, `2` faces, `15.59 mm²`, SHA-256 `aa8115c1…`), persists across `.hcad`/`.hcproj`, and blocks `StrictLossless` export unless opted into `ExploratoryAllowLoss`. `ShellOnly`, `CleanMultiSolid`, and `AmbiguousMixedGeometry` controls stay intact. |

*(Note: NIST STEP File Analyzer `sfa-cl` is still NOT installed on this macOS host and was NOT executed; all checks above are backed by Hainbuch's ISO 10303-21/AP242 Part-21 graph & semantic PMI parser and independent OpenCASCADE `7.9.3` `STEPCAFControl_Reader` readback.)*

---

## 5.5 Cycle 10 Upgrade (`fix/v19-16-assembly-step-reference`, Base `eb0a630`): STEP Import Reference Integrity — Secondary Roles, Partial Multi-Face Scopes, Duplicate-GDT Entity Identity & Live NIST `13/17` / `4` `EDGE_CURVE` Audit

### Baseline P1 Reference-Integrity Gaps Reproduced (`eb0a630` — Vorher)
1. **Unchecked Required Secondary Role & Partial Multi-Face Hydration (`step_validation.rs:4717–4761`):** Baseline `eb0a630` resolved both `target_faces` (primary) and `secondary_faces`, **but only checked `if primary.is_none()`**. On a stepped twin-bore AP242 reproduction (`eb0a630` verbatim):
   - `(b1)` `DIMENSIONAL_LOCATION` with an unreachable off-body secondary plane (`Y = 999 mm`) reported `unresolved=0, unsupp=0, is_release_grade_complete=true` (`prim_res=1, sec_res=0/1`).
   - `(b2)` `DIMENSIONAL_LOCATION` with an `EDGE_CURVE` secondary target reported `unresolved=0, unsupp=0, is_release_grade_complete=true` (`sec_len=0`).
   - `(e)` 2-face composite aspect where only `1/2` faces resolved reported `unresolved=0, unsupp=0, is_release_grade_complete=true` (`prim_res=1/2`).
   - On live NIST FTC-07 AP242-e2, baseline `eb0a630` reported `unresolved=0` even though `4` `EDGE_CURVE` location dims (`#15178/#15285/#15466/#15545`) had `0` resolved secondary faces and composite profile GDTs `#15026/#15036` (aspect `#14886`) contained a non-face `EDGE_CURVE` member `#3048` (`31/32`).
2. **Arbitrary `FaceId` Tie-Breaker on Ambiguous Geometry (`step_validation.rs`):** On scenario `(f)` (an unbounded `Y = 30 mm` plane matching two congruent coplanar pads equally well), baseline `eb0a630` silently tie-broke via `a.0.cmp(&b.0)` and bound `gdt_face=Some(4)` with `unresolved=0, is_release_grade_complete=true`.
3. **Cross-Feature XCAF `(kind, value, datum)` Union Hints (`step_validation.rs`):** Baseline matched OCCT XCAF `STEPCAFControl_Reader` hints onto Part-21 GDTs by `(kind, value, datum)` union and granted XCAF-hinted faces a priority boost inside `resolve_step_face_to_live_solid`. Because `(kind, value, datum)` is **not** entity identity (live NIST FTC-07 itself contains **5 real duplicate-spec collision pairs**: `#13917/#14323`, `#14544/#14781`, `#14579/#14816`, `#14614/#15076`, `#14623/#15085`), a close or ambiguous candidate could be cross-wired onto another feature's face.
4. **Single-Face Datum/GDT Export Scope:** Baseline `PartDocument::pmi_datums` / `pmi_gdt` only persisted a single primary face binding per datum/GDT, dropping multi-pad / split-cylinder member scope across Save/Reopen, TNP edits, and AP242 re-export.

### Cycle 10 Fixes & Verified Results (Nachher)

| Area | Baseline (`eb0a630` Vorher) | Cycle 10 (`fix/v19-16-assembly-step-reference` Nachher) | Verification Evidence |
|---|---|---|---|
| **Secondary Roles, Partial Members & Ambiguity Gate (`step_validation.rs`, `drawing.rs`)** | `unresolved=0`, `complete=true` on missing secondary (`b1`/`b2`), partial `1/2` (`e`), and ambiguous match (`f`, arbitrary `FaceId` tie-breaker) | Tracks non-face `GEOMETRIC_ITEM_SPECIFIC_USAGE` items (`EDGE_CURVE`/`VERTEX_POINT`/`MISSING_ENTITY`), enforces complete primary + required `Location` secondary + all multi-face members, eliminates all `FaceId` tie-breakers, and fails closed with `StepPmiUnsupportedKind::{MissingRequiredSecondaryTarget, PartialMultiFaceResolution, AmbiguousTargetFace}` + `StepAp242SemanticLossCategory::{PartialMultiFaceBinding, AmbiguousTargetFace}` blocking `StrictLossless` pre-write (`!exists()`). | `cycle10_step_import_secondary_role_partial_member_and_ambiguity_gate` covers all 6 scenarios: `(a)` valid pair lossless, `(b1)`/`(b2)` missing/edge secondary blocked, `(c)` swapped STEP entity IDs & reversed face order identical live bindings, `(d)` single-feature `DIMENSIONAL_SIZE` lossless, `(e)` `1/2` partial member blocked, `(f)` ambiguous match fails closed (`0` GDTs bound). |
| **Half-Cylinder Geometry Separation (`extract_face_boundary_points_mm`)** | Half-cylinders sharing seam vertices (e.g. FTC-07 `#8414/#8379`, `#8582/#8547`) had identical vertex bboxes | Samples partial `CIRCLE` arcs (`25%/50%/75%` respecting `EDGE_CURVE` `same_sense`) AND `B_SPLINE_CURVE` / `B_SPLINE_CURVE_WITH_KNOTS` interior control points, separating split 180° half-cylinders by genuine 3D geometry (~4 mm centroid separation, `0` ambiguous targets on live FTC-07). | Verified on live NIST FTC-07 (`ambiguous_target_count == 0`, all 14/14 Datum `A..E` faces resolved cleanly without XCAF hints). |
| **Duplicate-GDT Entity Identity vs. XCAF Hints (`step_validation.rs`)** | XCAF `(kind, value, datum)` union could bias or cross-wire identical-spec GDTs across features | Pure 3D geometry resolves each Part-21 entity's own `ADVANCED_FACE`s first (fail-closed `Ambiguous` on near-ties); XCAF hints corroborate a Part-21 GDT **only** when the XCAF GDT's mapped live faces geometrically match that Part-21 GDT's own resolved faces (`corroborate_gdt_bindings_with_xcaf`, zero cross-feature union!). | `cycle10_duplicate_gdt_spec_entity_identity_vs_xcaf_hints` proves twin bores with identical `Perpendicularity Ø0.025 \| A` (real XCAF + partial XCAF), ambiguous GDT vs. XCAF-hinted twin fails closed, and adversarial `0.25 mm` close-pad XCAF hint never overrides genuine geometry. Live FTC-07 verifies all 4 face-bound collision pairs (`#14544/#14781`, `#14579/#14816`, `#14614/#15076`, `#14623/#15085`) bind strictly disjoint live faces. |
| **Multi-Face Datum & GDT Scope Across Save/Reopen, TNP-Edit & XCAF Export (`document/mod.rs`, `drawing.rs`, `occt_bridge.cpp`, `lib.rs`)** | Single primary face per Datum/GDT; multi-pad/split-cylinder member loss undetected | Persists explicit `PartDocument::{pmi_datum_scopes, pmi_gdt_scopes}` (`resolved_members / expected_members`, per-member `TnpFaceKey` + `FaceSignature`, `#[serde(default)]` backwards-compatible); syncs per-member TNP resolution in `sync_pmi_bindings`; exports native ISO 10303-242 multi-face `( COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() )` and multi-face `SetGeomTolerance(seq, gt_lab)`. Distinguishes valid `UnifySameDomain` merge (`2/2 -> 1 unified face`, lossless!) from destructive member deletion (`1/2`, blocks `StrictLossless` pre-write!). | `export_step_ap242_multiface_datum_and_gdt_xcaf_roundtrip` (`hainbuch-kernel`), `cycle10_multiface_datum_scope_save_reopen_tnp_merge_and_destructive_edit_undo` (`.hcad`/`.hcproj` Save/Reopen, Part-21 + XCAF 2-pad readback, `UnifySameDomain` merge, destructive cut `1/2` refusal, Undo restore `2/2`), and live FTC-07 `ExtrudeCut` Datum B `2/2` merge. |
| **Live Official NIST FTC-07 Audit (`HAINBUCH_REQUIRE_NIST=1`)** | `unresolved=0, unsupported_or_complex=18` (silently missed `4` `EDGE_CURVE` secondary dims and `#15026/#15036` `31/32` non-face member) | **`datums=5/5`** (`14/14` faces: A=2, B=2, C=2, D=4, E=4), **`dims=13/17`** face-bound (`12 DIMENSIONAL_SIZE` incl. `D1` 2/2 & `D17` 32/32 + `#15939 DIMENSIONAL_LOCATION` 4/4 primary + 4/4 secondary) 100% resolved and natively exported (`13/13` XCAF readback); **`4` `EDGE_CURVE` `DIMENSIONAL_LOCATION` specs** (`#15178/#15285/#15466/#15545`) caught fail-closed at import (`missing_secondary_target_count = 4`) AND export (`omitted_dimension_count = 4`); **`2` composite Surface Profile GDTs (`#15026`, `#15036` on `#14886`)** caught a real upstream NIST translator defect — 31 `ADVANCED_FACE`s + 1 **`EDGE_CURVE` (`#3048`, `'no 13472'`)** — reported fail-closed as `PartialMultiFaceResolution (31/32)` (`unresolved_target_count = 6`, `ambiguous_target_count = 0`, `partial_multi_face_count = 2`, `unsupported_or_complex = 24`). | Live `HAINBUCH_REQUIRE_NIST=1` test (`nist_ftc07_live_ap203_and_ap242_desktop_import_and_semantic_pmi_audit`) + missing-NIST CLI gate (`rc = 101`). |

**Honest Boundaries Documented in Cycle 10:**
1. **`4` `EDGE_CURVE`-targeted `DIMENSIONAL_LOCATION` specs on NIST FTC-07 (`#15178`, `#15285`, `#15466`, `#15545`):** Remain explicitly fail-closed (`MissingRequiredSecondaryTarget` at import, `omitted_dimension_count = 4` at export) rather than approximated onto adjacent faces, because their secondary `SHAPE_ASPECT` targets `EDGE_CURVE` entities (`2/2/8/4` edges) with no verified edge-target dimension round-trip in OCCT `7.9.3` `STEPCAFControl_Writer`/`Reader`.
2. **Upstream NIST FTC-07 translator defect on aspect `#14886` (`#15026`, `#15036`):** 31 of 32 `GEOMETRIC_ITEM_SPECIFIC_USAGE` items reference `ADVANCED_FACE`s while item #26 (`#3048`, `'no 13472'`) references an `EDGE_CURVE`; Hainbuch preserves the 31 valid face bindings visibly while failing closed (`PartialMultiFaceResolution 31/32`, blocking `StrictLossless`).
3. **OCCT `7.9.3` `STEPCAFControl_Reader` standalone unreferenced Datum behavior:** When Hainbuch exports a standalone multi-face `DATUM_FEATURE` (`COMPOSITE_SHAPE_ASPECT`) not referenced by any `DATUM_SYSTEM` / `GEOMETRIC_TOLERANCE`, valid ISO 10303-242 Part-21 entities are written (verified by `parse_step_ap242_semantic_pmi`), whereas OCCT `7.9.3`'s `STEPCAFControl_Reader` only populates `GetDatumLabels()` for datums linked to a `DATUM_SYSTEM`. Multi-face datums referenced by a GDT read back all member `face_ids` cleanly in both Part-21 and OCCT XCAF.
4. **External NIST `sfa-cl`:** Not installed on this macOS host and was **NOT executed**; all verification above is backed by Hainbuch's ISO 10303-21/AP242 Part-21 parser and OpenCASCADE `7.9.3` `STEPCAFControl_Reader`.

---

## 6. Supported vs Missing AP203 / AP242 Semantic PMI Coverage Matrix

| Capability | AP203 Import | AP242 Import | Hainbuch AP242 Export | Notes / Honest Boundaries |
|---|---|---|---|---|
| Exact B-Rep solid geometry & unit conversion (`mm`/`cm`/`m`/`in`) | Supported (`import_step_classified`) | Supported (`import_step_classified`) | Supported (`mm`, `AP242DIS`) | Verified to `< 1e-5` rel. error on FTC-07 AP203 & AP242-e2 |
| Supplemental `OPEN_SHELL` separation, `ShellOnly`, `MultiSolid`, & fail-closed `AmbiguousMixedGeometry` | Supported | **Supported (`import_step_classified`)** | N/A | FTC-07 AP242-e2 `'Fill.1'` cleanly separated; `ShellOnly` & `MultiSolid` preserved; `> 5%` or unattributed shells flagged visibly |
| CAx-IF Geometric Validation Properties (Volume, Area, CoG, BBox) | Supported when present | **Supported (`verify_step_validation_properties_classified`)** | **Manual** (`inject_step_validation_properties` not yet auto-called inside `drawing.rs`) | Distinguishes solid-only vs separated vs ambiguous vs polluted open shells |
| Part-21 AP242 Semantic Datums (`DATUM` / `DATUM_FEATURE` / `DATUM_SYSTEM`) | N/A | **Supported & Desktop-hydrated with multi-face scope** (`PartDocument::pmi_datums` + `pmi_datum_scopes` + `drawing_cfg.datum_tags`) | **Supported incl. multi-face `COMPOSITE_SHAPE_ASPECT`** (verified via Part-21 + OCCT XCAF) | Pure 3D geometric face binding + per-member TNP keys + `FaceSignature` (`5/5` datums, `14/14` member faces on FTC-07); partial member loss blocks `StrictLossless` |
| Part-21 AP242 Semantic Geometric Tolerances (12 `GdtSymbol` types) | N/A | **Supported & Desktop/Agent-hydrated with entity-identity XCAF corroboration & multi-face scope** (`PartDocument::pmi_gdt` + `pmi_gdt_scopes` + `pmi_gdt_modifiers` + `drawing_cfg.gdt_callouts`) | **Supported + multi-face `SetGeomTolerance` + OCCT-verified native modifiers** (`(M)`, `(L)`, `<ST>`, `(F)`, `(T)` round-trip verified via Part-21 + OCCT XCAF; diametral `Perpendicularity` on cylinders preserved) | Duplicate `(kind, value, datum)` specs never cross-wire via XCAF union; ambiguous targets fail closed (`AmbiguousTargetFace`). Modifiers OCCT `7.9.3` mangles or omits (`(P)` projected zone — mangled to `RUNOUT_ZONE_ORIENTATION` by OCCT writer; `DefinedAreaUnit` `T8`; `12` composite FCF segments; product-wide `T19 #13917`; `#15026/#15036` `31/32` non-face `#3048 EDGE_CURVE`; datum-level modifiers) stay strictly fail-closed in `pmi_unsupported_or_complex` and `StepAp242SemanticLossReport` (`StrictLossless` refuses before writing any file!) |
| Part-21 AP242 Semantic Dimensions (`DIMENSIONAL_SIZE` / `DIMENSIONAL_LOCATION` / `ANGULAR_*`) | N/A | **Supported & Desktop/Agent-hydrated with strict secondary-role & member completeness** (`PartDocument::pmi_dimensions`, strict SI `mm`/`rad` + per-member primary & secondary TNP face bindings) | **Supported for complete face-bound dimensions** (native OCCT XCAF `XCAFDimTolObjects_DimensionObject`: diameter, radius, thickness, linear/angular location, multi-face `COMPOSITE_SHAPE_ASPECT`, asymmetric plus-minus & range bounds; `13/17` live FTC-07 dims incl. `D1` `Ø6.350 +0.0762/-0.0000 mm`, `D17`, and `#15939` 4+4 location dim round-trip verified!) | Missing required secondary roles, partial multi-face subsets, and `EDGE_CURVE`-targeted `DIMENSIONAL_LOCATION` (`4/17` on FTC-07: `#15178/#15285/#15466/#15545`) fail closed at import (`MissingRequiredSecondaryTarget`) and export (`omitted_dimension_count = 4`, never guessed!); OCCT `7.9.3` reader converts angular nominal `rad → deg` on readback (Part-21 stays exact SI `rad`) |
| Separated Supplemental Surfaces (`Fill.1`) Provenance & Access | Supported | **Preserved (`import_step_classified_with_supplemental`)** | **Tracked fail-closed in `StepAp242SemanticLossReport`** (`supplemental_geometry_omitted = true`) | Separated open shells are preserved as recoverable B-Rep (`supplemental_shape` + `supplemental_brep_ascii`, capped `256 KiB`) with exact source SHA-256, entity names, bbox, area, preview triangle count, and `supplemental_geometry_omitted_from_primary_solid = true` |
| Fail-Closed Export Fidelity Gate (Desktop + Agent/MCP) | N/A | N/A | **Supported (`export_document_step_ap242_with_fidelity`)** | `StrictLossless` default refuses BEFORE creating STEP or `.pmi.json` (`!path.exists()`); explicit `ExploratoryAllowLoss` (`allow_lossy_pmi_export=true`) writes supported PMI and surfaces quantified `StepAp242SemanticLossReport` visibly in Desktop toast and MCP JSON |
| Mandatory Live NIST Gate (`HAINBUCH_REQUIRE_NIST=1`) | Supported | Supported | Supported | Explicitly panics (`rc = 101`) when `HAINBUCH_REQUIRE_NIST=1` and SHA-256-pinned NIST FTC-07 files are missing; keeps CI self-contained path passing when unset |
| Graphical / Tessellated PMI Presentation (`DRAUGHTING_MODEL` / `TESSELLATED_ANNOTATION_OCCURRENCE`) | **Missing** | **Missing** (counted by graph audit only) | **Missing** (not emitted) | Semantic PMI + `.pmi.json` sidecar only |
| External NIST `sfa-cl` Conformance Check | Not run | Not run | Not run | `sfa-cl` not installed on this macOS host |

---

## 7. Verification Artifacts & Reproducibility

- **Classified STEP Import, XCAF 6-DOF Face Inspector & AP242 Export Fixes:** `crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `crates/hainbuch-kernel/src/lib.rs`
  - New unit tests: `import_step_classified_preserves_shell_only_step_without_discard`, `import_step_classified_preserves_multi_solid_assembly_compound`, `import_step_classified_separates_small_supplemental_and_flags_ambiguous_mixed`
- **Pure-Rust AP242 Semantic PMI Parser, Classified CAx-IF GVP Verifier, 3D Face-Binding Hydrator & Part-21 Graph Auditor:** `crates/hainbuch-core/src/step_validation.rs`
- **Document Persistence, TNP Binding Sync & `ImportedStep` Evaluation Diagnostics:** `crates/hainbuch-core/src/document/mod.rs`, `crates/hainbuch-core/src/document/rebuild.rs`, `crates/hainbuch-core/src/eval.rs`
- **Desktop STEP Import / Open Hydration, Drawing Sync & Atomic Undo/Redo:** `crates/hainbuch-app/src/app.rs`
  - New headless Desktop test: `desktop_step_import_hydrates_pmi_syncs_drawing_and_atomic_undo_redo`
- **Interoperability Test Lab:** `crates/hainbuch-core/tests/nist_step_interop_lab.rs`
  - `nist_ftc07_live_ap203_and_ap242_desktop_import_and_semantic_pmi_audit` (live NIST FTC-07 AP203 + AP242-e2 SHA-256 verification, classified solid separation & GVP, live `5/5` datum / `26/27` GDT / `17/17` dim hydration incl. `T2`/`T3`/`D1`/`T19`, `.hcad`/`.hcproj` Save/Reopen, live parametric `ExtrudeCut` TNP-Edit with merge-ancestry tracking, and strict AP242 export + XCAF readback)
  - `nist_ftc07_schema_ci_reproducible_inch_ap242_semantic_pmi_regression` (CI-reproducible NIST FTC-07 schema fixture in `INCH` units)
  - `hainbuch_ap242_export_independent_part21_and_occt_xcaf_roundtrip_audit` (strict Part-21 graph + pure-Rust semantic PMI + independent OCCT XCAF round-trip + Desktop re-import + CAx-IF GVP)
  - `desktop_step_import_path_checks_caxif_gvp_and_surfaces_discrepancy_warnings` (end-to-end Desktop `eval.rs` CAx-IF GVP warning verification)
  - `ci_reproducible_shell_only_multi_solid_and_ambiguous_mixed_step_import` (CI-reproducible regression suite for `ShellOnly`, `CleanMultiSolid`, and fail-closed `AmbiguousMixedGeometry`)
  - `ci_reproducible_mixed_solid_pmi_hydration_and_full_lifecycle` (CI-reproducible `INCH` mixed solid + `'Fill.1'` supplemental shell fixture exercising clean separation, `T2`/`T3`/`D1` hydration, `.hcad`/`.hcproj` Save/Reopen, TNP-Edit, and strict AP242 export round-trip)
  - `cycle10_step_import_secondary_role_partial_member_and_ambiguity_gate` (Cycle 10 self-contained 6-scenario regression covering `(a)` valid pair, `(b)` unreachable & `EDGE_CURVE` missing secondary role, `(c)` swapped STEP entity IDs & reversed face order, `(d)` single-feature `DIMENSIONAL_SIZE`, `(e)` partial `1/2` multi-face member resolution, and `(f)` ambiguous geometric match fail-closed without `FaceId` tie-breaking)
  - `cycle10_duplicate_gdt_spec_entity_identity_vs_xcaf_hints` (Cycle 10 duplicate `(kind, value, datum)` GDT identity verification on twin bores with real/partial XCAF, ambiguous twin rejection, and adversarial `0.25 mm` close-pad XCAF override resistance)
  - `cycle10_multiface_datum_scope_save_reopen_tnp_merge_and_destructive_edit_undo` (Cycle 10 multi-face Datum A + Flatness + Location Dimension lifecycle across `.hcad`/`.hcproj` Save/Reopen, native Part-21 + OCCT XCAF multi-face round-trip, `UnifySameDomain` merge `2/2 -> 1 unified face`, destructive cut `2/2 -> 1/2` pre-write `StrictLossless` refusal, and Undo restoring `2/2`)

### Local Release Verification Summary (Cycle 10, macOS ARM64, OCCT `7.9.3`, Base `eb0a630`)
- `cargo test --release -p hainbuch-kernel`: **94 passed, 0 failed** (includes new `export_step_ap242_multiface_datum_and_gdt_xcaf_roundtrip`, plus Cycle 9 `export_step_ap242_xcaf_dimensions_and_verified_modifiers_roundtrip` and `import_step_classified_with_supplemental_preserves_fill1_geometry_and_brep_ascii`).
- `HAINBUCH_REQUIRE_NIST=1 cargo test --release -p hainbuch-core --test nist_step_interop_lab -- --nocapture`: **11 passed, 0 failed** (`17.36s` — live official NIST FTC-07 AP203 & AP242-e2 verifying `5/5` multi-face Datums `14/14`, `13/13` face-bound dims incl. `#15939` 4+4 & `D1`/`D17`, `4` `EDGE_CURVE` secondary dims fail-closed, `#15026/#15036` `31/32` `#3048 EDGE_CURVE` fail-closed, all 4 live face-bound duplicate-GDT collision pairs disjoint, multi-face XCAF round-trip, live Datum B TNP merge, plus all 3 new Cycle 10 regression suites & Cycle 9 gates).
- `HAINBUCH_REQUIRE_NIST=1 HAINBUCH_NIST_FTC07_DIR=/tmp/hainbuch_nonexistent_nist_dir cargo test --release -p hainbuch-core --test nist_step_interop_lab nist_ftc07_live_ap203_and_ap242_desktop_import_and_semantic_pmi_audit`: **exited nonzero (`rc = 101`)** with explicit searched-path panic diagnostic.
- `cargo test --release -p hainbuch-core --lib -- step_validation:: drawing::`: **25 passed, 0 failed**.
- `cargo test --release -p hainbuch-app -- desktop_step_import_hydrates_pmi_syncs_drawing_and_atomic_undo_redo open_part_or_project_path_routes_all_formats_and_clears_overlays`: **2 passed, 0 failed**.
- `cargo test --release -p hainbuch-agent --test docs_consistency`: **2 passed, 0 failed** (all 36 MCP tool names synchronized).
- `cargo test --release -p hainbuch-agent --lib -- mcp_v7_exports_3mf_step_ap242_pmi_and_urdf workspace_sandbox_rejects_step_ap242_pmi_sidecar_and_urdf_meshes_symlink_escapes mcp_step_ap242_export_fail_closed_vs_exploratory_and_lossless_d1_mmc_roundtrip`: **3 passed, 0 failed**.
- `rustfmt --edition 2021 --check` on all 6 modified Rust files: **PASS**.
- Strict Clippy (`cargo clippy -p hainbuch-kernel -p hainbuch-core -p hainbuch-app -p hainbuch-agent --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`): **0 warnings / 0 errors**.
- Non-test `unwrap()`/`expect()`/`panic!()` diff audit across all modified Rust `src/` files: **0 additions**.
