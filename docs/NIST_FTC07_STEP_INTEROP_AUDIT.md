# NIST FTC-07 STEP Interoperability Audit (`AP203` + `AP242` Semantic PMI) & Hainbuch AP242 Export Verification

**Branch / Baseline:** `fix/v19-13-tet10-recovery-step` (based on `c216464`)  
**Host Kernel:** OpenCASCADE Technology (OCCT) `7.9.3` (macOS ARM64)  
**External Validator Availability:** Local NIST STEP File Analyzer (`sfa-cl`) is **NOT installed** on this macOS host and was **NOT executed**. All AP242 verification below relies transparently on:
1. Official public-domain NIST FTC-07 test data (`nist.gov`) and NIST Feature & Specification Index (`nist_ftc_07_asme1_rd_fsi.pdf`, Rev. D),
2. Strict ISO 10303-21 / AP242 Part-21 schema, unit, and entity-graph verification (`crates/hainbuch-core/src/step_validation.rs::audit_step_part21_graph` and `parse_step_ap242_semantic_pmi`), and
3. Independent OpenCASCADE `STEPCAFControl_Reader` (`XCAFDoc_DimTolTool`) round-trip readback (`crates/hainbuch-kernel/cpp/occt_bridge.cpp::hainbuch_inspect_step_xcaf_pmi_json`).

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

## 2. Exact Desktop STEP Import Path Trace

The Desktop application STEP import flow was traced line-by-line:

1. `crates/hainbuch-app/src/app.rs:2263` (`HainbuchApp::import_step_path`):
   - Pushes `FeatureKind::ImportedStep { path }` into `self.ctrl.doc`, calls `self.ctrl.rebuild()`, and fits the 3D camera to `self.ctrl.mass_props`.
2. `crates/hainbuch-core/src/eval.rs:3901-3939` (`FeatureKind::ImportedStep { path }`):
   - Calls `crate::document::import_cad_file(path)`.
   - For `.step`/`.stp` files, reads the STEP text and calls `crate::step_validation::verify_step_validation_properties(...)` against OCCT-measured volume, surface area, and center of mass (`CAXIF_DEFAULT_REL_TOL = 1e-3`). If CAx-IF GVP returns `Discrepancy`, pushes a `FeatureDiagnostic::warning`.
   - Applies the solid via `apply_boolean_or_restore`.
   - **Important gap (documented honestly):** Does **NOT** extract or hydrate ISO 10303-242 semantic PMI entities into `PartDocument::pmi_datums` or `PartDocument::pmi_gdt`.
3. `crates/hainbuch-core/src/document/mod.rs:502-521` (`import_cad_file`):
   - Dispatches `.step`/`.stp` to `BrepSolid::import_step(path)`.
4. `crates/hainbuch-kernel/src/lib.rs:5060` → `crates/hainbuch-kernel/cpp/occt_bridge.cpp:11218` (`import_step_file`):
   - Uses OCCT `STEPControl_Reader` (`ReadFile` → `TransferRoots` → `OneShape` → `finalize_solid`).
   - Preserves B-Rep solid geometry and converts file units (e.g. `INCH` → `mm`) via OCCT's `STEPControl_Reader`.
   - Drops all XCAF/AP242 PMI metadata (`DATUM`, `DIMENSIONAL_SIZE`, `DIMENSIONAL_LOCATION`, `GEOMETRIC_TOLERANCE`, `DRAUGHTING_MODEL`, colors, names) because `STEPControl_Reader` only transfers geometric roots.

---

## 3. NIST FTC-07 Geometry & CAx-IF GVP Measurements vs Reference

Independent reference values come directly from the CAx-IF Geometric Validation Properties embedded in `nist_ftc_07_asme1_ap242-e2.stp` (`#13283–#13294`, `#13661–#13670`, declared in `INCH` units):
- **Reference Volume:** `105.34209 in³` = `1,726,247.570 mm³`
- **Reference Surface Area:** `606.626874 in²` = `391,371.394 mm²`
- **Reference Center of Gravity:** `(0.0302177316, -2.5415861506, 0.00138317) in` = `(0.767530, -64.556288, 0.035133) mm`
- **Reference Bounding Box:** `[-6.1339745962, -4.85, -4.3839745962]` to `[6.1339745962, 0.5, 4.3839745962] in` → Size `12.267949 × 5.350000 × 8.767949 in` = `311.605910 × 135.890000 × 222.705910 mm`

### Measured Results via Desktop Import Path (`PartDocument` + `FeatureKind::ImportedStep` → `STEPControl_Reader`)

| Metric | NIST Independent Reference (mm) | FTC-07 `AP203` (`nist_ftc_07_asme1_rd.stp`) | FTC-07 `AP242-e2` (`nist_ftc_07_asme1_ap242-e2.stp`) | Notes |
|---|---:|---:|---:|---|
| Schema (`FILE_SCHEMA`) | — | `CONFIG_CONTROL_DESIGN` | `AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 3 1 4 }` | Correctly detected |
| Declared File Length Unit | `INCH` (`25.4 mm`) | `INCH` (`2.54 cm` = `25.4 mm`) | `INCH` (`25.4 mm`) | Converted to `mm` by OCCT |
| `BRepCheck_Analyzer` Valid | Valid | **`true`** | **`true`** (`0` BRepCheck issues) | Pass on both |
| `validate_geometry_report().is_valid` | Watertight | **`true`** | **`false`** (`Open shell(s) detected: 2`; `Short edge(s) (< 0.05 mm) detected: 2`) | 2 supplemental `'Fill.1'` `OPEN_SHELL` patches + 2 short edges (`< 0.05 mm`) |
| Solids / Shells / Open Shells | `1 / 1 / 0` | `1 / 1 / 0` | `1 / 3 / 2` *(see note below)* | AP242-e2 has 2 supplemental `OPEN_SHELL`s |
| Faces / Edges | — | `269 / 630` | `306 / 909` (`304` on solid + `2` open shell faces) | Match Part-21 `ADVANCED_FACE` count |
| Volume (`mm³`) | `1,726,247.570` | `1,726,247.580` (`rel err = 5.42e-9`) | `1,726,618.424` (`rel err = 2.15e-4`, solid-only = `1,726,247.57`) | Supplemental open shells add `+370.8 mm³` in `BRepGProp` compound integration |
| Surface Area (`mm²`) | `391,371.394` | `391,371.347` (`rel err = 1.19e-7`) | `391,386.830` (`rel err = 3.94e-5`, solid-only = `391,371.3`) | `+15.59 mm²` from 2 supplemental `'Fill.1'` faces |
| Center of Gravity (`mm`) | `[0.767530, -64.556288, 0.035133]` | `[0.767526, -64.556277, 0.035131]` (`err = 0.000013 mm`) | `[0.749990, -64.543776, 0.056630]` (`err = 0.0304 mm`) | Within CAx-IF `0.1% * L` (`0.352 mm`) |
| Bounding Box Size (`mm`) | `[311.6059, 135.8900, 222.7059]` | `[311.6059, 135.8900, 222.7059]` (`err < 1e-4 mm`) | `[352.0180, 135.8900, 263.1180]` | Expanded by 2 supplemental `'Fill.1'` helper patches at `X=-7.725 in, Z=+5.975 in` |
| CAx-IF GVP (`step_validation.rs`) | Present in AP242-e2 only | `NotPresent` (expected) | **`Verified`** (`checked=6`, `0` warnings; 2× GVP sets: `#13292` solid + `#13668` part) | Inch `DERIVED_UNIT` (`#13287`/`#13290`) resolved accurately to mm |
| Desktop `PartDocument::{pmi_datums, pmi_gdt}` | `0` (AP203) / `5 datums, 27 GDT` (AP242-e2) | `0 / 0` | `0 / 0` (**not hydrated on import**) | Honest limitation of current Desktop `eval.rs` import |

**Supplemental Geometry Finding on `nist_ftc_07_asme1_ap242-e2.stp`:**  
`nist_ftc_07_asme1_ap242-e2.stp` defines `#13541 = ADVANCED_BREP_SHAPE_REPRESENTATION` (1 closed `MANIFOLD_SOLID_BREP` `'Solid1'`, `304` faces, exact volume `105.34209 in³`, exact bbox `311.606 × 135.890 × 222.706 mm`) **alongside** `#13542 = MANIFOLD_SURFACE_SHAPE_REPRESENTATION` containing two tiny helper `OPEN_SHELL`s (`#13407`, `#13451`, `'Fill.1'`, total area `15.59 mm²`). Because `STEPControl_Reader::OneShape()` merges all shape representations into one `TopoDS_Compound`, `BrepSolid::import_step` retains those two open shells (`open_shell_count = 2`), shifting compound bounding box and adding `+0.021%` to `BRepGProp::VolumeProperties` (still passing CAx-IF GVP `0.1%` verification). Filtering or segregating `MANIFOLD_SURFACE_SHAPE_REPRESENTATION` supplemental shells during solid-focused import is a clear future improvement.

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

## 6. Supported vs Missing AP203 / AP242 Semantic PMI Coverage Matrix

| Capability | AP203 Import | AP242 Import | Hainbuch AP242 Export | Notes / Current Gaps |
|---|---|---|---|---|
| Exact B-Rep solid geometry & unit conversion (`mm`/`cm`/`m`/`in`) | Supported (`STEPControl_Reader`) | Supported (`STEPControl_Reader`) | Supported (`mm`, `AP242DIS`) | Verified to `< 1e-5` rel. error on FTC-07 AP203 |
| Supplemental `OPEN_SHELL` separation on AP242 multi-rep files | N/A | **Partial** (retained in compound) | N/A | FTC-07 AP242-e2 retains 2 `'Fill.1'` helper patches |
| CAx-IF Geometric Validation Properties (Volume, Area, CoG) | Supported when present | Supported (`verify_step_validation_properties`) | **Manual** (`inject_step_validation_properties` not yet called inside `drawing.rs`) | Verified in `INCH` & `mm` |
| Part-21 AP242 Semantic Datums (`DATUM` / `DATUM_FEATURE` / `DATUM_SYSTEM`) | N/A | **Supported in `step_validation.rs`** (not yet wired into Desktop `PartDocument::pmi_datums`) | **Supported** (fixed in `occt_bridge.cpp`; verified via Part-21 + OCCT XCAF) | Supports single & multi-order composite DRFs (`A\|B\|C`, `B\|A`) |
| Part-21 AP242 Semantic Geometric Tolerances (15 ISO-GPS types) | N/A | **Supported in `step_validation.rs`** (not yet wired into Desktop `PartDocument::pmi_gdt`) | **Supported** (13 `PmiGdtKind` types; verified via Part-21 + OCCT XCAF) | Modifiers (`MMC`, `LMC`, `ST`, `PROJECTED_ZONE`, `DEFINED_AREA_UNIT`) parsed on read; not yet emitted on export |
| Part-21 AP242 Semantic Dimensions (`DIMENSIONAL_SIZE` / `DIMENSIONAL_LOCATION` / `PLUS_MINUS_TOLERANCE`) | N/A | **Supported in `step_validation.rs`** (not yet wired into Desktop UI) | **Missing** (manual dimensions written only in STEP comment + `.pmi.json` sidecar) | Export currently emits XCAF `DATUM` + `GEOMETRIC_TOLERANCE`, not XCAF `XCAFDoc_Dimension` |
| Graphical / Tessellated PMI Presentation (`DRAUGHTING_MODEL` / `TESSELLATED_ANNOTATION_OCCURRENCE`) | **Missing** | **Missing** (counted by graph audit only) | **Missing** (not emitted) | Semantic PMI + `.pmi.json` sidecar only |
| External NIST `sfa-cl` Conformance Check | Not run | Not run | Not run | `sfa-cl` not installed on this macOS host |

---

## 7. Verification Artifacts & Reproducibility

- **Pure-Rust AP242 Semantic PMI & Part-21 Graph Auditor:** `crates/hainbuch-core/src/step_validation.rs`
- **OCCT XCAF AP242 Export Fixes & Independent `STEPCAFControl_Reader` Inspector:** `crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `crates/hainbuch-kernel/src/lib.rs`
- **Interoperability Test Lab:** `crates/hainbuch-core/tests/nist_step_interop_lab.rs`
  - `nist_ftc07_live_ap203_and_ap242_desktop_import_and_semantic_pmi_audit` (live NIST FTC-07 AP203 + AP242-e2 verification when local files are present)
  - `nist_ftc07_schema_ci_reproducible_inch_ap242_semantic_pmi_regression` (CI-reproducible NIST FTC-07 schema fixture in `INCH` units)
  - `hainbuch_ap242_export_independent_part21_and_occt_xcaf_roundtrip_audit` (strict Part-21 graph + pure-Rust semantic PMI + independent OCCT XCAF round-trip + Desktop re-import + CAx-IF GVP)
  - `desktop_step_import_path_checks_caxif_gvp_and_surfaces_discrepancy_warnings` (end-to-end Desktop `eval.rs` CAx-IF GVP warning verification)

### Local Release Verification Summary (macOS ARM64, OCCT `7.9.3`)
- `cargo test --release -p hainbuch-kernel`: **88 passed, 0 failed** (`export_step_ap242_semantic_pmi_emits_real_iso_entities_and_roundtrips` verifies Part-21 millimeter units, `PERPENDICULARITY_TOLERANCE` + `DATUM_SYSTEM`, and independent OCCT `STEPCAFControl_Reader` round-trip readback).
- `cargo test --release -p hainbuch-core --lib -- step_validation:: --nocapture`: **3 passed, 0 failed**.
- `cargo test --release -p hainbuch-core --test nist_step_interop_lab -- --nocapture`: **4 passed, 0 failed** (including live official NIST FTC-07 AP203 & AP242-e2 verification).
- `rustfmt --edition 2021 --check`: **PASS** across all owned Rust files.
- Strict Clippy (`-D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`): **0 warnings / 0 errors** on `hainbuch-kernel --all-targets`, `crates/hainbuch-core/src/step_validation.rs`, and `crates/hainbuch-core/tests/nist_step_interop_lab.rs`.
