# Product Digital-Twin Audit: HAINBUCH `TOPlus mini Axzug 65 AP140` (`Mat.-Nr. 10000747`)

> **AUDIT CLASSIFICATION:** Strictly Read-Only Geometry, Interface & Verification Audit (Priority 4)  
> **APPROVAL STATUS:** **NOT APPROVED FOR MANUFACTURING, TOOLING PROCUREMENT, OR PRODUCTION RELEASE**  
> **REPOSITORY BASELINE:** Branch `fix/v19-12-bvh-invariants-nonlinear-fuzz` at commit `ee82eff`  
> **AUDITED ARTIFACTS (READ-ONLY):**
> - `examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm` (5,395 lines, 7 components, 12 mates)
> - `examples/futterkoerper_toplus_mini_65_ap140_10000747.hcad` (2,182 lines, 33 features)
> - `examples/spannkopf_topg_65_se_d40.hcad` (1,194 lines, 18 features)
> - `examples/zugkolben_toplus_65_axzug.hcad` (343 lines, 2 features)
> - `examples/anschlagscheibe_toplus_65_bg_m12.hcad` (591 lines, 6 features)
> - `examples/vulkanisationsgummi_topg_65.hcad` (238 lines, 3 features)
> - `examples/README.md` (lines 1–39)
> - `crates/hainbuch-core/tests/engineering_benchmarks.rs` (`bench36`: lines 5191–5637; parity check: lines 6503–6537)
> - Supporting read-only kernel/verification checks: `crates/hainbuch-core/src/eval.rs`, `crates/hainbuch-core/src/threads.rs`, `crates/hainbuch-core/src/tolerance_scan.rs`, `crates/hainbuch-core/src/verify.rs`, `crates/hainbuch-core/src/metrology.rs`, `crates/hainbuch-kernel/src/lib.rs`, `crates/hainbuch-kernel/cpp/occt_bridge.cpp`.

---

## Executive Summary

This read-only audit evaluates the local parametric CAD assembly `examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm` and its constituent `.hcad` parts against the user-cited OEM spindle-connection reference (`Spindle_connection_data_TOPlus_mini_chuck.pdf`, PDF S.3) and against the internal mechanical consistency of the 7-component assembly and existing automated test suite (`bench36`).

### Headline Findings

| Status | Count | Key Items |
| --- | --- | --- |
| **`MATCH`** | 3 | Overall chuck body axial height **`I = 111.0 mm`** (distinct from `Mat.-Nr. 10000748`'s `I = 120 mm`), outer diameter **`AW = Ø165.0 mm`**, AP140 bolt circle **`LK = Ø104.8 mm`** with **`count = 6`** (`Ø8.5 mm` M10 tap-drill nominal diameter). |
| **`PARTIAL / CAVEAT`** | 4 | AP140 `6 × M10` holes (`F24`) are unthreaded `CircularHolePattern` blind cuts starting at `Y = 0.0` (cutting `5.0 mm` of air + `17.0 mm` steel, no thread metadata, misclassified as `M8 12.9` by `tolerance_scan.rs:514`); AP140 axial seating datum (`Y = 0.0` outer rim vs `Y = 5.0` inner face) is ambiguous without OEM drawing; front nose `F = Ø129 × 20` is `18.5 mm` cylinder + `1.5 mm` chamfer; body/piston parameters have **zero** `parameter_bindings`. |
| **`MISMATCH` (Internal CAD / Claimed Spec)** | 6 | (1) `F36` **`Zugrohr_Adaptergewinde_M94x2_Pos5` (`16 mm`)** is cut on the chuck body's `Ø92 H8` sliding piston bore (`Y = 28.0..44.0 mm`), overlapping Component 3's sliding OD (`Y_asm = 29.3..58.5 mm`); (2) **`Ø92 H8` bore vs `Ø90 f7` piston** is a `2.0 mm` nominal mismatch despite PMI claiming ISO `H8/f7`; (3) **`F31` `Klemmschraube_Grundanschlag_Pos6_M8`** (`Y = 56.5 mm`) misses Component 4's V-groove (`Y_asm = 52.0 mm`) by `+4.5 mm` and is physically blocked by Component 3's unslotted wall; (4) Component 3 (`Zugkolben`) is a 360° solid revolution with **no bayonet slots** and **no drawtube thread**; (5) `F15/F16` mid-collar `M8` holes are drilled `Ø7.0 mm` (not `Ø6.8 mm` DIN 336) and `F14` `Ø13` pockets break radially out of the `r = 78 mm` collar; (6) `examples/README.md:11` claims `"100% catalog-authentic"` and `CHANGELOG.md:705` cites `11.321 kg` body mass, whereas exact Pappus integration of the gross revolved body (`F02`, before cuts) is only **`10.018 kg`**. |
| **`UNVERIFIED` (OEM Drawing / STEP Required)** | 5 | **`S = M80×1.5` drawtube/coupling interface** (completely absent from local CAD; relationship to `M94×2` cannot be established without OEM drawing), AP140 pilot depth/seating plane & front-vs-rear bolt access, exact 2-piece vs 1-piece chuck housing split (`9 × M8` mid-collar), internal draw-piston/endstop geometry & stroke, and official OEM mass / `n_max` (`6,000` vs `7,000 rpm`) / runout (`≤ 0.015 mm` vs local PMI `≤ 0.010 mm`). |

---

## OEM Reference Provenance & Transparency

1. **Primary OEM Reference Baseline (User-Cited):**  
   `Spindle_connection_data_TOPlus_mini_chuck.pdf` (PDF S.3) was checked via read-only public web search and is **not directly retrievable as a raw public PDF** (HAINBUCH gates official dimension sheets and native STEP downloads behind `hainbuch.com` / `shop.hainbuch.com`). Accordingly, this audit treats the user-cited PDF S.3 values as the authoritative OEM spindle-connection reference:
   - **`Mat.-Nr. 10000747` (`TOPlus mini Axzug 65 AP140`):** **`I = 111 mm`** — explicitly distinguished from **`Mat.-Nr. 10000748`** (`TOPlus mini Axzug 65 AP140`, **`I = 120 mm`**; never conflate the two AP140 variants!).
   - **`S = M80×1.5`:** Spindle-side drawtube / coupling thread interface.
   - **`LK = Ø104.8 mm`, `6 × M10`:** AP140 spindle mounting bolt circle and thread specification.
2. **Secondary Public Catalog Snippets (Corroborative Only — Not Authoritative):**  
   Read-only web search snippets from distributor catalogs corroborate `Mat.-Nr. 10000747` = `TOPlus mini` pull-back (`Axzug`) Size 65 AP140 with `I = 111 mm` (vs `10000748`: `I = 120 mm`), `AW = Ø165 mm`, `F = Ø129 f7`, `BQ = Ø66 mm`, `AP140` `LK = Ø104.8 mm` (`6 × M10`), clamping range `3–65 mm`, `F_ax,max = 45 kN`, `F_rad,max = 120 kN`, and catalog runout `≤ 0.015 mm`. However, unverified web index snippets conflict on secondary attributes (e.g., weight `11.3 kg` vs `10.9 kg`, `6,000 rpm` vs `7,000 rpm`, and one mis-indexed snippet listing `AP170`). Secondary web snippets are **never** used to certify any dimension as OEM-verified.

---

## 1. Complete 7-Component Inventory (`examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm`)

### 1.1 Coordinate System Convention (Verified in Kernel Source)

Per `crates/hainbuch-kernel/src/lib.rs:1351-1429` and `crates/hainbuch-core/src/eval.rs:2870-2918`:
- **Spindle / Chuck Axis:** World **`+Y`** (`Front` plane has `u = +X`, `v = +Y`, `normal = +Z`; `RevolveBoss` revolves sketch 2D `(x, y)` around `frame.v_axis = +Y`, so sketch `x` is radius `r` and sketch `y` is axial coordinate `Y`).
- **`Top` plane** (`lib.rs:1373-1380`): `origin = [0, offset_mm, 0]`, `u = +X`, `v = -Z`, `normal = +Y`.
- **`Bottom` plane** (`lib.rs:1383-1390`): `origin = [0, -offset_mm, 0]`, `u = +X`, `v = +Z`, `normal = -Y` (hence `offset_mm: -111.0` places the plane at `Y = +111.0 mm` with normal pointing inward in `-Y`).
- **`Left` plane** (`lib.rs:1403-1410`): `origin = [-offset_mm, 0, 0]`, `u = +Z`, `v = +Y`, `normal = -X` (hence `offset_mm: -80.0` places the plane at `X = +80.0 mm` pointing inward in `-X`).
- **`Right` plane** (`lib.rs:1393-1400`): `origin = [offset_mm, 0, 0]`, `u = -Z`, `v = +Y`, `normal = +X` (hence `offset_mm: -80.0` places the plane at `X = -80.0 mm` pointing inward in `+X`).
- **`extrude_circle`** (`crates/hainbuch-kernel/cpp/occt_bridge.cpp:1472-1513`): extrudes a circle along `+normal * depth` when `symmetric = false`.

### 1.2 Component Inventory Table

All 7 embedded parts inside `examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm` were verified byte/JSON-identical (`==`) to their corresponding standalone `.hcad` files in `examples/`.

| Comp ID | Assembly Line Range | Name | Part Number | Material | Fixed | Stored / Solved Transform (`translation_mm`, `rotation_deg`) | Feature Count | Params / Bindings | PMI Datums / GD&T | Local Axial `Y` Extent [mm] | Assembled World `Y` Extent [mm] | Radial Extent `r` [mm] | Standalone Parity File |
| :---: | :---: | --- | --- | --- | :---: | --- | :---: | :---: | :---: | :---: | :---: | :---: | --- |
| **1** | `hcasm:5-2211` | `Futterkoerper TOPlus mini 65 AP140` | `10000747` | `AlloySteel42CrMo4` | `true` | `[0.0, 0.0, 0.0]` / `[0°, 0°, 0°]` | **33** (`F01..F16`, `F24..F40`; IDs `17..23` absent) | `5` / **`0`** | `2` (`A`,`B`) / `6` | `0.0 .. 111.0` (`L = 111.0`) | **`0.0 .. 111.0`** | `33.0 .. 82.5` (`Ø66 .. Ø165`) | `futterkoerper_toplus_mini_65_ap140_10000747.hcad` (`identical=True`) |
| **2** | `hcasm:2212-3430` | `Spannkopf TOPG 65 SE Ø40,0 (3x Gummi, 4x Loch)` | `top65gr40,0` | `AlloySteel42CrMo4` | `false` | `[0.0, 62.0, 0.0]` / `[0°, 0°, 0°]` | **18** (`F01..F18`) | `6` / `2` | `1` (`A`) / `2` | `0.0 .. 49.0` (`L = 49.0`) | **`62.0 .. 111.0`** | `20.0 .. 54.77` (`Ø40` bore, hex pyramid) | `spannkopf_topg_65_se_d40.hcad` (`identical=True`) |
| **3** | `hcasm:3431-3798` | `Zugkolben Axzug TOPlus 65` | `10000747-ZK` | `AlloySteel42CrMo4` | `false` | `[0.0, 28.5, 0.0]` / `[0°, 0°, 0°]` | **2** (`F01` Sketch, `F02` RevolveBoss) | `3` / **`0`** | `1` (`A`) / `4` | `0.0 .. 41.5` (`L = 41.5`) | **`28.5 .. 70.0`** | `21.0 .. 45.0` (`Ø42 .. Ø90`) | `zugkolben_toplus_65_axzug.hcad` (`identical=True`) |
| **4** | `hcasm:3799-4414` | `Grundanschlag stehend (E=54, BG=M12)` | `10000747-GA` | `BrassCuZn39Pb3` | `false` | `[0.0, 47.0, 0.0]` / `[0°, 0°, 0°]` | **6** (`F01..F06`) | `5` / `1` | `1` (`A`) / `2` | `0.0 .. 10.0` (`H = 10.0`) | **`47.0 .. 57.0`** | `5.1 .. 38.0` (`M12` core `Ø10.2`, OD `Ø76`) | `anschlagscheibe_toplus_65_bg_m12.hcad` (`identical=True`) |
| **5** | `hcasm:4415-4677` | `Vulkanisationsgummi Pos.1 (0 deg)` | `top65-elastomer` | `RubberMotorsport` | `false` | `[0.0, 73.1, 0.0]` / `[0°, 0°, 0°]` | **3** (`F01..F03`) | `3` / `2` | `1` (`A`) / `1` | `0.0 .. 37.4` (`H = 37.4`) | **`73.1 .. 110.5`** | `21.0 .. 54.4` (width `5.4 mm`) | `vulkanisationsgummi_topg_65.hcad` (`identical=True`) |
| **6** | `hcasm:4678-4940` | `Vulkanisationsgummi Pos.2 (120 deg)` | `top65-elastomer` | `RubberMotorsport` | `false` | `[0.0, 73.1, 0.0]` / `[0°, 120°, 0°]` | **3** (`F01..F03`) | `3` / `2` | `1` (`A`) / `1` | `0.0 .. 37.4` (`H = 37.4`) | **`73.1 .. 110.5`** | `21.0 .. 54.4` (width `5.4 mm`) | `vulkanisationsgummi_topg_65.hcad` (`identical=True`) |
| **7** | `hcasm:4941-5203` | `Vulkanisationsgummi Pos.3 (240 deg)` | `top65-elastomer` | `RubberMotorsport` | `false` | `[0.0, 73.1, 0.0]` / `[0°, 240°, 0°]` | **3** (`F01..F03`) | `3` / `2` | `1` (`A`) / `1` | `0.0 .. 37.4` (`H = 37.4`) | **`73.1 .. 110.5`** | `21.0 .. 54.4` (width `5.4 mm`) | `vulkanisationsgummi_topg_65.hcad` (`identical=True`) |

### 1.3 Assembly Kinematic Mates (`examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm:5205-5386`)

All 12 mates are purely origin-relative (`anchor_a = null`, `anchor_b = null`) pairs of `Slider (axis: Y, angle_deg)` + `Distance (axis: Y, distance_mm)`, locking all 6 non-fixed components to `0` remaining DOF at `0.0 mm` residual against their stored transforms:
- **Comp 1 → Comp 2 (`Spannkopf`):** Mate 1 `Slider(Y, 0°)` + Mate 2 `Distance(Y, 62.0 mm)` (`hcasm:5206-5235`) → front face at `62.0 + 49.0 = 111.0 mm` (flush with chuck body).
- **Comp 1 → Comp 3 (`Zugkolben`):** Mate 3 `Slider(Y, 0°)` + Mate 4 `Distance(Y, 28.5 mm)` (`hcasm:5236-5265`) → `0.5 mm` axial gap above chuck inner step `Y = 28.0 mm`; bayonet flange (`Y_asm = 66.5..70.0 mm`, `Ø58`) sits inside Comp 2's coupling groove (`Y_asm = 66.0..70.5 mm`, `Ø60`).
- **Comp 1 → Comp 4 (`Grundanschlag`):** Mate 5 `Slider(Y, 0°)` + Mate 6 `Distance(Y, 47.0 mm)` (`hcasm:5266-5295`) → stop face at `Y_asm = 57.0 mm` (`E = 111.0 - 57.0 = 54.0 mm` from front face).
- **Comp 2 → Comp 5/6/7 (`Vulkanisationsgummi` 1–3):** Mates 7–12 `Slider(Y, 0°/120°/240°)` + `Distance(Y, 11.1 mm)` (`hcasm:5296-5385`) → world `Y = 73.1..110.5 mm`, sitting inside Comp 2's `6.0 mm` rubber slots (`Y_asm = 72.8..111.0 mm`) with `0.3 mm` bottom clearance and `0.5 mm` front recession.

---

## 2. OEM Reference vs. Local CAD Feature/Datum Comparison Table

> **Legend:**
> - `MATCH` — Local CAD feature coordinates match the OEM reference value directly.
> - `PARTIAL / CAVEAT` — Primary nominal dimension matches, but thread representation, datum plane, depth, or downstream inference has a concrete defect or ambiguity.
> - `MISMATCH` — Concrete discrepancy between OEM reference / claimed specification / internal assembly geometry and the modeled CAD features.
> - `UNVERIFIED` — Cannot be confirmed without an authorized HAINBUCH OEM detail drawing or official OEM STEP model.

| # | Interface / Dimension | OEM Reference (`Spindle_connection_data_TOPlus_mini_chuck.pdf` S.3 / Catalog Context) | Local CAD Model Value & Exact Geometry | Exact Source Citation (`file:line`) | Verdict |
| :---: | --- | --- | --- | --- | :---: |
| **1** | **Product Variant Identity** (`10000747` vs `10000748`) | `Mat.-Nr. 10000747` = `TOPlus mini Axzug 65 AP140`, **`I = 111 mm`** (explicitly **not** `Mat.-Nr. 10000748`, which is AP140 with **`I = 120 mm`**). | Assembly name `"Hainbuch TOPlus mini Axzug Gr. 65 AP140 (Mat.-Nr. 10000747)"`; Comp 1 `part_number: "10000747"`; body axial height `111.0 mm` (`Futter_L = 111.0`). | `hcasm:3,8,12`; `futterkoerper.hcad:3,2098-2101` | **`MATCH`** |
| **2** | **Overall Body Axial Length `I`** | **`I = 111 mm`** (PDF S.3; distinct from `10000748`'s `120 mm`). | `F01/F02` revolve profile spans **`Y = 0.0 mm`** (`P02=(70.0, 0.0)`, `P03=(81.5, 0.0)`) to **`Y = 111.0 mm`** (`P25=(63.0, 111.0)`, `P26=(46.0, 111.0)`). **Seating-plane caveat:** if AP140 mounts on the recessed inner face `Y = 5.0 mm` (`P29->P01`) rather than the outer rim `Y = 0.0 mm`, effective projection from the inner face would be `106.0 mm` (see §3.2). | `futterkoerper.hcad:20-53,245-261,520-530`; `hcasm:29-62,254-270` | **`MATCH`** *(seating-datum caveat)* |
| **3** | **Outer Body Diameter `AW`** | `AW = Ø165 mm` (secondary catalog snippets; user-cited `10000747`). | `F01/F02` outer cylinder `r = 82.5 mm` (**`Ø165.0 mm`**) from `Y = 1.0` to `Y = 51.0 mm` (`P04..P17`), with 3 circumferential grooves (`r = 81.3 mm`, `Ø162.6 mm`, widths `1.8 mm` flat / `3.0 mm` top at `Y = 12..15`, `23..26`, `34..37 mm`). | `futterkoerper.hcad:56-180`; `hcasm:65-189` | **`MATCH`** *(grooves `UNVERIFIED` vs OEM drawing)* |
| **4** | **Spindle Interface `AP140` Pilot Bore & Flange** | Cylindrical spindle nose `AP140` (pilot bore `Ø140 H6`, axial seating face, bolt mounting interface). | `F01/F02` models female recess `r = 70.0 mm` (**`Ø140.0 mm`**) × **`5.0 mm` deep** (`P01=(70.0, 5.0)` → `P02=(70.0, 0.0)`), outer rim `r = 70.0..81.5 mm` at `Y = 0.0`, inner floor `r = 33.0..70.0 mm` at `Y = 5.0 mm`. PMI notes claim `Ø140 H6` concentricity `0.008 mm` & perpendicularity `0.005 mm`. **Pilot depth (`5.0 mm`), seating plane (`Y=0` vs `Y=5`), and chamfer/relief details are not confirmed by an OEM drawing.** | `futterkoerper.hcad:20-53,272-279,2104-2108,2157-2167`; `hcasm:29-62,281-288` | **`PARTIAL / CAVEAT`** *(depth & seating `UNVERIFIED`)* |
| **5** | **Spindle Mounting Bolt Circle `LK` & `6 × M10`** | **`LK = Ø104.8 mm`, `6 × M10`** (PDF S.3). | `F24` `AP140_Spindellochkreis_LK104_8_6xM10_Kern` (`CircularHolePattern`): `plane = Top, offset = 0.0`, `bolt_circle_dia_mm = 104.8`, `count = 6`, `hole_dia_mm = 8.5`, `depth_mm = 22.0`, `through_all = false`. **Concrete issues:** (a) starts at `Y = 0.0` inside the `5.0 mm` recessed pilot air gap → actual cut in steel is **`17.0 mm`** (`Y = 5.0..22.0`, `6.0 mm` wall to `Y = 28.0`), not `22.0 mm`; (b) **unthreaded plain cylinders** (`CircularHolePattern` emits no `explicit_threads`, no countersink/lead chamfer); (c) `tolerance_scan.rs:514-525` misclassifies `hole_d = 8.5 ≤ 9.5` as **`6 × M8 12.9` (`21 kN`)** instead of `6 × M10`; (d) blind rear-tapped vs front-access through-bolt mounting direction is unverified against OEM drawing. | `futterkoerper.hcad:1624-1643`; `hcasm:1633-1652`; `eval.rs:2060-2128`; `tolerance_scan.rs:491-536` | **`PARTIAL / CAVEAT`** *(thread & mounting access `MISMATCH` / `UNVERIFIED`)* |
| **6** | **Drawtube / Coupling Thread `S = M80×1.5` vs `F36` `M94×2` & Comp 3 `Zugkolben`** | **`S = M80×1.5`** (PDF S.3 — spindle-side drawtube / coupling thread interface). | **No `M80×1.5` thread exists anywhere in the 7-component assembly.** Instead: (a) Comp 1 (`Futterkoerper`) has **`F36` `Zugrohr_Adaptergewinde_M94x2_Pos5`** (`Thread`: `M94x2`, `nominal = 94.0`, `pitch = 2.0`, `length = 16.0 mm`, `is_internal = true`, `modeled_3d = true`) cut into the chuck body's `Ø92.0 mm` internal bore (`face_id = 37`, `r = 46.0`, `bbox_y = [28.0, 62.0]`, cut across **`Y = 28.0..44.0 mm`**); (b) Comp 3 (`Zugkolben_TOPlus_65_Axzug`) has **only 2 features** (360° solid revolve), smooth `Ø66` rear bore (`Y_loc = 0..16.5 mm`), smooth `Ø80` pocket (`Y_loc = 16.5..30.0 mm`), and **zero thread features** (see §3.1). | `futterkoerper.hcad:1906-1960`; `hcasm:1915-1969`; `zugkolben.hcad:1-343`; `hcasm:3431-3798`; `eval.rs:4463-4642`; `threads.rs:1386-1404,1503-1555` | **`UNVERIFIED`** *(with concrete `MISMATCH`: `M80×1.5` missing; `M94×2` conflicts with sliding piston bore)* |
| **7** | **Front Centering Nose `F`** | `F = Ø129 f7 × 20` (catalog context / `examples/README.md:11`). | `F01/F02` nose `P23=(64.5, 91.0)` → `P24=(64.5, 109.5)` → `P25=(63.0, 111.0)`: **`Ø129.0 mm`** diameter, **`18.5 mm`** cylindrical length + **`1.5 × 45°`** front chamfer = `20.0 mm` total axial span (`Y = 91.0..111.0 mm`). Outer taper `P22=(72.0, 62.0)` → `P23=(64.5, 91.0)` has half-angle `14.50°`. | `futterkoerper.hcad:218-252,2151-2155`; `hcasm:227-261` | **`PARTIAL / CAVEAT`** *(chamfer split `18.5 + 1.5` `UNVERIFIED`)* |
| **8** | **Through-Bore `BQ`** | `BQ = Ø66 mm` (max bar capacity / through-bore, catalog context). | Comp 1 `F01` `P28=(33.0, 28.0)` → `P29=(33.0, 5.0)` = **`Ø66.0 mm`**; Comp 3 (`Zugkolben`) `P01=(33.0, 0.0)` → `P14=(33.0, 16.5)` = **`Ø66.0 mm`** (`Y_asm = 28.5..45.0 mm`), narrowing to **`Ø42.0 mm`** (`r = 21.0`) at the bayonet neck `Y_asm = 58.5..70.0 mm`. | `futterkoerper.hcad:263-279`; `zugkolben.hcad:20-27,101-144` | **`PARTIAL / CAVEAT`** *(Comp 3 narrows to `Ø42` — limits bar passage unless OEM piston differs; `UNVERIFIED`)* |
| **9** | **Front Endstop Mounting & Grease Ports (`LK Ø112`)** | `3 × M8` + `3 ×` grease ports on `LK Ø112` (`examples/README.md:11`). | `F25–F27` (`Frontanschlag_LK112_M8_Pos1..3`): `Bottom` `offset = -111.0`, `r = 56.0 mm` (`LK Ø112.0`), `Ø6.8 × 16.0 mm`, `M8`, `Ø9.0 × 90°` csk, `120°` spacing (`30°, 150°, 270°`), radial ligament to hex flat `2.72 mm` (`1.62 mm` at csk). `F28–F30` (`Schmiernippel_Pos7_LK112_1..3`): `r = 56.0 mm` (`90°, 210°, 330°`), `Ø5.5 × 14.0 mm`, `Ø8.0 × 90°` csk, unthreaded. | `futterkoerper.hcad:1644-1790`; `hcasm:1653-1799` | **`UNVERIFIED`** *(against OEM detail drawing)* |
| **10** | **TOPlus 6-Sided Clamping Pyramid & Collet (`TOPG 65 SE`)** | `TOPlus` hexagonal taper; `TOPG 65 SE Ø40` (`L = 49 mm`, `Mat.-Nr. top65gr40,0`). | Comp 1 `F03–F12`: hex pocket `Y = 62.0..111.0 mm` (`H = 49.0 mm`), 6 tapered flanks from apothem `44.00 mm` (`SW 88.00`) at `Y = 62` to `49.88 mm` (`SW 99.76`) at `Y = 111`, exact half-angle **`6.84277°`**. Comp 2 `F03–F05`: lofted pyramid `Y_asm = 64.0..111.0 mm`, apothem `44.090..49.730 mm` (`6.84287°`), uniform `0.150 mm` radial clearance; `Ø40.0` bore (`F06/F07`), 4× `Ø9 × 16` change-fixture holes (`F14–F17`), 3× `6 mm` vulcanized slots (`F12/F13`). | `futterkoerper.hcad:531-1247`; `spannkopf.hcad:58-520,776-1110` | **`UNVERIFIED`** *(exact OEM taper angle & `SW` tolerances require OEM drawing)* |
| **11** | **Mid-Collar `9 × DIN 912 M8` Pockets (`F13–F16`)** | 2-piece TOPlus mini chuck housing mid-flange fasteners (catalog visual feature). | Modeled on a **1-piece monolithic body**: `F13/F14` 9× `Ø13.0 mm` pockets on `LK Ø152.0 mm` (`r = 76.0`), `Y = 52.0..66.0 mm` (outer edge `r = 82.5 > 78.0`, breaking radially out of the collar); `F15/F16` 9× blind holes `Y = 36.0..52.0 mm` with **`Ø7.0 mm`** (`r = 3.5`, **not** DIN 336 `M8` core `Ø6.8 mm`) and **no thread metadata**. | `futterkoerper.hcad:1248-1623`; `hcasm:1257-1632` | **`MISMATCH`** *(monolithic body, `Ø7.0` vs `Ø6.8` M8 core, unthreaded, `UNVERIFIED` OEM split)* |
| **12** | **Piston Guide Fit (`Ø92 H8` vs `Ø90 f7`)** | Self-declared PMI on Comp 1 & Comp 3 claims ISO `H8/f7` floating fit (`keine Doppelpassung`). | Comp 1 bore `P26–P27`: `r = 46.0 mm` (**`Ø92.0 mm`**), PMI `"Ø92 H8"`. Comp 3 piston OD `P03–P04`: `r = 45.0 mm` (**`Ø90.0 mm`**), PMI `"Ø90 f7"`. **Nominal diameter mismatch of `2.0 mm`** (`1.0 mm` radial clearance — impossible as an ISO 286 `H8/f7` pairing!). | `futterkoerper.hcad:245-270,2110-2114,2174-2179`; `zugkolben.hcad:38-54,281-286,318-323` | **`MISMATCH`** |
| **13** | **Grundanschlag (`E = 54, BG = M12`) & Clamping Screw (`F31`)** | Stationary base endstop `E = 54 mm`, `BG = M12`, radial clamping screw `Pos. 6 M8`. | Comp 4 (`Y_asm = 47.0..57.0 mm`) gives `E = 111.0 - 57.0 = 54.0 mm` and `BG = M12` (`Ø10.2` through, `Ø13 × 90°` csk). **Concrete assembly conflict:** Comp 4's V-clamping groove (`P04–P06`) is centered at **`Y_asm = 52.0 mm`** (`50.2..53.8 mm`, OD ends at `Y_asm = 55.5 mm`), while Comp 1 `F31` (`Klemmschraube_Grundanschlag_Pos6_M8`) is drilled at **`Y = 56.5 mm`** (`+4.5 mm` axial offset, `1.0 mm` above the `Ø76` flange) AND Comp 3's unslotted cylindrical wall (`r = 40..45 mm`, `Y_asm = 45.0..58.5 mm`) completely blocks access between `F31` (`X = +42..+80`) and Comp 4 (`r = 38 mm`). | `futterkoerper.hcad:1791-1815`; `anschlagscheibe.hcad:47-89,226-249`; `zugkolben.hcad:46-54,119-135`; `hcasm:5251-5295` | **`MISMATCH`** |
| **14** | **Synthetic Balancing Cuts (`F34–F35`, `F38–F40`)** | Production OEM balancing per manufacturer specification (`G 2.5` / `G 0.4` as specified). | `F38` (`Wuchtbohrung_ISO1940_Auto`): `Ø10.1385 × 38 mm` + `Ø12 × 10 mm` csk at `Right` `Y = 56.1881 mm` (breaks into `Ø92` bore at `X = -46 mm`); `F39–F40` (`Feinwuchtung_Ebene1_ISO21940_1/2`): 2× `Ø4.5 × 1.139 mm` at `Y = 5.0 mm`, `r = 65.0 mm` (inside AP140 pilot recess); `F34–F35` rear balance flat (`offset = 81.7791 mm` vs `81.8000 mm` front laser flat). Auto-generated CAD artifacts from `optimizer.rs`, not OEM features. | `futterkoerper.hcad:1861-1905,2011-2085`; `hcasm:1870-1914,2020-2094` | **`MISMATCH`** *(synthetic CAD artifacts, `UNVERIFIED` vs OEM)* |
| **15** | **Body Mass, `Max_RPM`, & Runout Specification** | Secondary snippets: mass `~11.3 kg` (complete/body ambiguous), `n_max = 6,000 rpm` (vs `7,000 rpm`), runout `≤ 0.015 mm`. | Exact Pappus integration of Comp 1 gross revolve (`F02`, **before** subtracting hex pocket & holes) = **`1,276,154.7 mm³` = `10.018 kg`** (`42CrMo4` @ `7.85 g/cm³`), contradicting `CHANGELOG.md:705`'s claimed `11.321 kg` body mass. Comp 1 declares `Max_RPM = 6000` (`futterkoerper.hcad:2116`), whereas `bench36` passes `manufacturer_max_rpm = Some(7_000.0)` (`engineering_benchmarks.rs:5386`). Local PMI sets `Runout ≤ 0.010 mm` vs catalog `≤ 0.015 mm`. | `futterkoerper.hcad:18-279,2116-2119,2144-2149`; `CHANGELOG.md:705`; `engineering_benchmarks.rs:5384-5386` | **`MISMATCH` / `UNVERIFIED`** |

---

## 3. Deep-Dive Technical Analysis of Critical Interfaces

### 3.1 `S = M80×1.5` vs. `Zugrohr_Adaptergewinde_M94x2_Pos5 (16 mm)` vs. `Zugkolben_TOPlus_65_Axzug` — **Explicitly `UNVERIFIED`**

> **STATUS: `UNVERIFIED` — Do NOT modify or assume equivalence between `S = M80×1.5` and `M94×2` until an authorized HAINBUCH OEM detail drawing or official OEM STEP model for `Mat.-Nr. 10000747` is obtained.**

Careful coordinate inspection reveals that the OEM reference **`S = M80×1.5`** and the locally modeled **`F36` `Zugrohr_Adaptergewinde_M94x2_Pos5`** are **neither identical nor mechanically compatible** in the current CAD model:

1. **Where `F36` (`M94×2`, `16.0 mm`) actually sits in `futterkoerper_toplus_mini_65_ap140_10000747.hcad:1906-1960`:**
   - `F36` targets cylindrical face `face_id = 37` (`radius_mm = 46.0` → `Ø92.0 mm`, `bbox_y = [28.0, 62.0]`, `normal = [0, -1, 0]`, `is_internal = true`, `modeled_3d = true`).
   - Per `crates/hainbuch-core/src/eval.rs:4509-4522` and `crates/hainbuch-core/src/threads.rs:1386-1404,1503-1555`, `canonical_unit([0, -1, 0])` canonicalizes the cylinder axis to `[0, +1, 0]`, so the thread starts at `t_min = 28.0 mm` and runs `length_mm = 16.0 mm` along `+Y` — i.e., **from `Y = 28.0 mm` to `Y = 44.0 mm` on the chuck body (`Futterkoerper`) itself**.
   - Mechanically, an internal thread cut into the **fixed chuck body** (`Futterkoerper`) **cannot** directly actuate a pull-back (`Axzug`) chuck drawtube, because the lathe drawtube must translate axially relative to the chuck body to pull the collet (`Spannkopf`) into the clamping cone!
   - Even if `M94×2` were intended as a different internal chuck-body interface (for example, a threaded rear retainer ring, coupling housing, or endstop carrier — note the `Pos5` suffix in the feature name), placing `M94×2` at `Y = 28.0..44.0 mm` on `r = 46.0 mm` **directly conflicts** with:
     - Comp 1's own PMI callout (`futterkoerper.hcad:2174-2179`) designating that exact cylinder (`r = 46.0 mm`) as `"Zugkolben-Fuehrungsbohrung Ø92 H8"`;
     - Comp 3 (`Zugkolben_TOPlus_65_Axzug`, mated at `Y = 28.5 mm`), whose smooth `Ø90.0 mm` cylindrical guide (`P03–P04`, `Y_asm = 29.3..58.5 mm`) slides right across the `Y = 28.0..44.0 mm` helical thread crests!
2. **What Component 3 (`examples/zugkolben_toplus_65_axzug.hcad`) actually models:**
   - Comp 3 contains **only 2 features**: `F01` 14-point profile sketch (`zugkolben.hcad:6-264`) and `F02` 360° `RevolveBoss` (`zugkolben.hcad:265-275`).
   - Its rear internal bore (`P01–P14`, `Y_loc = 0.0..16.5 mm` → `Y_asm = 28.5..45.0 mm`) is a **plain smooth `Ø66.0 mm` bore** (`r = 33.0 mm`), stepping out to a **plain smooth `Ø80.0 mm` counterbore** (`P13–P12`, `r = 40.0 mm`, `Y_loc = 16.5..30.0 mm` → `Y_asm = 45.0..58.5 mm`) that houses Component 4 (`Grundanschlag`, OD `Ø76.0 mm`).
   - Its rear face (`Y_loc = 0.0 mm`, `Y_asm = 28.5 mm`) carries PMI `"Stirnanlage Zugrohr Y=0 mm"` (`zugkolben.hcad:337-341`), yet **no drawtube coupling thread (`S = M80×1.5` or any other thread) is modeled anywhere on `Zugkolben`**, nor is a separate drawtube adapter (`Zugrohradapter`) present in the 7-component assembly.
   - Its front collet-coupling head (`P06–P10`, neck `Ø50.0 mm` at `Y_asm = 61.5..66.5 mm`, flange `Ø58.0 mm` at `Y_asm = 66.5..70.0 mm`) is a **continuous 360° solid revolution** — it lacks the bayonet cutouts/lugs required to enter Comp 2's `Ø52.0 mm` coupling entry bore (`spannkopf.hcad:575-625`, `Y_asm = 62.0..70.5 mm`).
3. **Conclusion on `S = M80×1.5`:**
   - **`S = M80×1.5` (PDF S.3)** and **`Zugrohr_Adaptergewinde_M94x2_Pos5 (16 mm)`** differ in **diameter (`80 mm` vs `94 mm`)**, **pitch (`1.5 mm` vs `2.0 mm`)**, and **functional component** (drawtube/draw-sleeve coupling vs. chuck body guide bore).
   - Whether the real OEM `10000747` carries **`S = M80×1.5`** on the draw-sleeve/piston (or drawtube adapter) **and** separately uses an `M94×2` body thread elsewhere — or whether `M94×2` was mis-modeled entirely — **remains strictly `UNVERIFIED`** pending an authorized OEM detail drawing or OEM STEP file.

### 3.2 `AP140` Spindle Interface Analysis (`futterkoerper.hcad:20-53, 272-279, 1624-1643`)

1. **Pilot Bore & Axial Seating Datum Ambiguity:**
   - The rear profile steps from the outer ring `r = 70.0..81.5 mm` at `Y = 0.0 mm` inward across a `5.0 mm` cylindrical pilot wall (`r = 70.0 mm` = `Ø140.0 mm`) to the inner rear plane `r = 33.0..70.0 mm` at `Y = 5.0 mm`.
   - The `6 × M10` bolt circle (`LK = Ø104.8 mm`, `r = 52.4 mm`) lies **inside** the `Ø140` pilot recess (`52.4 + 4.25 = 56.65 mm < 70.0 mm`).
   - This leaves an **unverified axial-datum ambiguity**: if the chuck seats against the spindle face on the outer rim (`Y = 0.0`), the `6 × M10` clamp load pulls across an unsupported `5.0 mm` recessed span unless the spindle's male `Ø140` spigot contacts `Y = 5.0` (which would create over-constrained double axial contact or shift effective installed length `I` from `111.0 mm` to `106.0 mm`). Compare `examples/spindelflansch_ap140_evo_serie.hcad:18-72`, which models a `4.4 mm` pilot depth plus a face O-ring groove and front-counterbored `6 × Ø11` through-bolts (`Ø17` counterbores). Without the authorized OEM AP140 mounting drawing, the true seating plane, pilot depth, and bolt insertion direction (rear-tapped vs front-bolted adapter) remain **`UNVERIFIED`**.
2. **`F24` `AP140_Spindellochkreis_LK104_8_6xM10_Kern` Geometry & Downstream Defects:**
   - Because `plane = Top, offset_mm = 0.0` (`normal = +Y`) and `depth_mm = 22.0`, `extrude_circle` cuts `Y = 0.0..22.0 mm` (`eval.rs:2085-2101`, `occt_bridge.cpp:1504`). The first `5.0 mm` (`Y = 0.0..5.0`) is empty air inside the `Ø140` recess, so actual steel engagement depth is only **`17.0 mm`** (`Y = 5.0..22.0 mm`, leaving `6.0 mm` axial wall to the `Y = 28.0 mm` bore step, `15.15 mm` radial ligament to `Ø66` bore, `13.35 mm` radial ligament to `Ø140` pilot wall).
   - `CircularHolePattern` does not store a thread designation or chamfer lead; the 6 holes exist only as smooth `Ø8.5 mm` cylinders (DIN 336 core drill for M10).
   - **Downstream code bug exposed during audit (read-only observation):** In `crates/hainbuch-core/src/tolerance_scan.rs:511-535`, `infer_scan_params_from_assembly` inspects `CircularHolePattern.hole_dia_mm` using clearance-hole thresholds (`<= 7.0` → M6, `<= 9.5` → M8, `<= 11.5` → M10). Because `F24` has `hole_dia_mm = 8.5` (tap core drill, not `Ø11` clearance), `bench36`'s VDI 2230 bolt-joint tolerance scan evaluates `10000747` with **`6 × M8 12.9` (`21 kN/bolt`)** instead of **`6 × M10`** (`32 kN/bolt`).

### 3.3 Additional Internal Assembly & Feature-Tree Anomalies

- **Skipped Feature IDs in Component 1:** `futterkoerper_toplus_mini_65_ap140_10000747.hcad` contains 33 features (`F01..F16`, `F24..F40`, `next_id = 41`); IDs `17..23` were deleted during earlier manual modeling history.
- **Zero Parametric Bindings on Primary Parts:** Both Component 1 (`5` parameters: `Futter_OD`, `Futter_L`, `Spindel_AP`, `Zugkolben_ID`, `Max_RPM`; `futterkoerper.hcad:2090-2122`) and Component 3 (`3` parameters: `Kolben_OD`, `Bajonett_D`, `Durchgang_ID`; `zugkolben.hcad:280-300`) have **`"parameter_bindings": []`**. Editing any parameter has zero effect on rebuilt geometry.
- **Clamping Screw `F31` vs. `Grundanschlag` & `Zugkolben`:** `F31` (`Y = 56.5 mm`, `X = +42..+80 mm`, breaking `4 mm` inside the `Ø92` bore) misses Comp 4's V-groove (`Y_asm = 50.2..53.8 mm`, apex `52.0 mm`) by `+4.5 mm`, sits `1.0 mm` above Comp 4's `Ø76` outer rim (`Y_asm,max = 55.5 mm`), and cannot pass Comp 3's continuous wall (`r = 40..45 mm`, `Y_asm = 45.0..58.5 mm`).
- **Auto-Balancer Counter-Bore `F38` Breakthrough:** `F38` (`Wuchtbohrung_ISO1940_Auto`, `Ø10.1385 × 38 mm` from `X = -80` to `X = -42` at `Y = 56.1881 mm`) also breaks `4.0 mm` into the `Ø92` piston bore (`r = 46 mm`) directly opposite `F31`, while `F39–F40` drill two `Ø4.5 × 1.139 mm` balancing dimples directly into the AP140 rear recessed plane (`Y = 5.0 mm`, `r = 65.0 mm`).

---

## 4. Audit of Existing Codebase Documentation & `bench36` Coverage

Inspection of `examples/README.md:11`, `CHANGELOG.md:705`, `crates/hainbuch-core/tests/engineering_benchmarks.rs:5191-5637,6503-6537`, and `crates/hainbuch-core/src/verify.rs:582-663` shows a significant gap between **what the codebase actually tests** and **what documentation claims**:

| Artifact / Test | What It Actually Checks on `10000747` | What It Does **NOT** Check (Audit Gaps) |
| --- | --- | --- |
| **`bench36` Part 1** (`engineering_benchmarks.rs:5224-5341`) | Loads standalone `.hcad` parts (`futterkoerper_...10000747.hcad`, `spannkopf_topg_65_se_d40.hcad`, `zugkolben_toplus_65_axzug.hcad`, `anschlagscheibe_toplus_65_bg_m12.hcad`, `vulkanisationsgummi_topg_65.hcad`), verifies zero build errors, watertight zero-sliver mesh, DFM wall/L:D heuristics, ISO 21940-11 2-plane balancing (`G 0.4 @ 6,000 rpm`), and internal CAD-vs-CAD PMI metrology (`verify_pmi_gdt: true`, `0` failures / `0` `NOT_VERIFIED`). | `inspect_brep_metrology_adaptive` (`metrology.rs:606-730`) evaluates **form/orientation/concentricity on the CAD model's own ideal B-Rep faces** — it does **NOT** verify nominal OEM diameters (`Ø140 H6`, `Ø129 f7`, `Ø92 H8`), ISO 286 mating fits (`Ø92` vs `Ø90`), thread callouts (`M80×1.5`, `6 × M10`), or physical CMM data. |
| **`bench36` Part 2** (`engineering_benchmarks.rs:5382-5540`) | Runs analytical clamping envelope (`40 kN`, `6.8428°`, `op_rpm = 6,000`, `manufacturer_max_rpm = Some(7_000.0)`), 4-DOF Campbell diagram, and strict OpenFOAM KSS-CFD analytical checks on `futterkoerper_...10000747.hcad`. | Explicitly **skips** `EngineeringEvidenceGraph`, `ManufacturerSpecBinding` (`engineering_benchmarks.rs:7037-7085`), and B-Rep ray-cast wall thickness on `10000747` (`if file_name == "futterkoerper_vorderteil_toplus_65_evo_serie.hcad"` at line `5472`). Also passes `7_000.0 rpm` despite the part's own `Max_RPM = 6000`. |
| **`bench36` Part 3 & Parity Check** (`engineering_benchmarks.rs:5543-5636, 6503-6537`) | Loads `hainbuch_toplus_mini_65_ap140_10000747.hcasm`, verifies `7` components, `0` diagnostics, `0` solid-solid interferences, `0` remaining DOF, mate residual `< 1e-3 mm`, combined CG radial offset `< 2.0 µm`, and 360° elastic tolerance scan (`F_rad > 50 kN`, `bolt_sf > 5.0`, `cone > 80%`). | Does **NOT** assert any OEM catalog dimension (`I = 111`, `AW = 165`, `LK = 104.8`, `S = M80×1.5`, mass), does **NOT** check non-solid kinematic accessibility (`F31` blocked by Comp 3, unslotted bayonet assembly path), skips multi-body CalculiX export on `10000747` (line `5613`), and silently mis-infers `6 × M8 12.9` bolts for `F24` (`tolerance_scan.rs:514`). |
| **`examples/README.md:11` & `CHANGELOG.md:705`** | Claims `"100% catalog-authentic TOPlus mini Axzug Größe 65 AP140 (Mat.-Nr. 10000747, Pages 28/31/41)"`, `"100% ISO 1101 PMI-GD&T conformance"`, and `11.321 kg` body mass. | **Overstated:** Not backed by a revision-bound `ManufacturerSpecBinding` or OEM drawing/STEP audit; omits `S = M80×1.5`; contains unverified/conflicting `M94×2` body thread, `Ø92`/`Ø90` fit mismatch, `F31` screw misalignment, synthetic auto-balance holes, and `10.018 kg` gross body mass `< 11.321 kg`. |

---

## 5. Scope & Non-Approval Disclaimer + Follow-Up Checklist

### Scope & Non-Approval Disclaimer

- This document is a **strictly read-only engineering audit** of existing repository CAD files (`examples/*`) and test assertions (`crates/*`) at commit `ee82eff`.
- **Zero CAD files, zero tests, and zero Rust/C++ source files were modified; no remodeling was performed.**
- **NO manufacturing release, CNC CAM release, procurement approval, or OEM digital-twin certification is granted by this report.** The local CAD model `hainbuch_toplus_mini_65_ap140_10000747.hcasm` MUST be treated as an **unverified conceptual/benchmark demonstration assembly**, NOT a release-grade OEM product digital twin.

### Follow-Up Actions (Gated on Authorized OEM Documentation / Official OEM STEP)

Once an authorized HAINBUCH OEM detail drawing (including full `Spindle_connection_data_TOPlus_mini_chuck.pdf` S.3 + assembly section drawing) and/or official OEM STEP model for **`Mat.-Nr. 10000747`** (distinct from `10000748`) is received:

1. **Resolve `S = M80×1.5` vs. `M94×2` (`UNVERIFIED` → Verified Spec):**
   - Confirm exact location, thread length, pitch, and mating component of **`S = M80×1.5`** (draw-sleeve / drawtube adapter vs. chuck body).
   - Confirm whether `F36` (`Zugrohr_Adaptergewinde_M94x2_Pos5`, `16 mm`) belongs to a different interface/component or must be removed/relocated off the `Ø92` piston guide bore.
2. **Verify & Remodel `AP140` Spindle Interface:**
   - Confirm exact axial seating plane (`Y = 0.0` vs `Y = 5.0`), pilot bore tolerance/depth (`Ø140 H6 × ? mm`), and whether `LK = Ø104.8 mm`, `6 × M10` is rear-tapped (with proper `HoleWizard`/`Thread` feature + lead chamfer + exact steel engagement depth) or front-bolted through a separate AP140 flange.
   - Fix `crates/hainbuch-core/src/tolerance_scan.rs:511-535` so M10 tap-core holes (`Ø8.5 mm`) are not misclassified as `M8 12.9` bolts.
3. **Resolve Internal Mechanical & Assembly Mismatches:**
   - Reconcile `Ø92 H8` bore vs `Ø90 f7` piston (`2.0 mm` nominal mismatch) against OEM guide diameter & fit.
   - Reconcile Comp 3 (`Zugkolben`) bayonet cutouts, internal through-bore (`Ø66` vs `Ø42`), drawtube thread `S = M80×1.5`, and axial stroke.
   - Reconcile `F31` (`Klemmschraube_Grundanschlag_Pos6_M8` at `Y = 56.5`) vs Comp 4 V-groove (`Y_asm = 52.0`) and radial access past Comp 3.
   - Reconcile 1-piece vs 2-piece chuck body (`F13–F16` mid-collar `9 × M8`, `Ø7.0` vs `Ø6.8` core drill) and remove/replace synthetic auto-balance holes (`F38–F40`) if non-OEM.
4. **Bind Verification Gates & Correct Documentation Claims:**
   - Attach a revision-bound `ManufacturerSpecBinding` (`engineering.rs`) for `Mat.-Nr. 10000747` (verifying `I = 111 mm`, `AW = Ø165 mm`, `LK = Ø104.8 mm`, `6 × M10`, `S = M80×1.5`, verified `n_max`, verified OEM mass) and extend `bench36` to assert OEM interface dimensions + `EngineeringEvidenceGraph` on `10000747`.
   - Bind `parameter_bindings` on Comp 1 & Comp 3, and revise `examples/README.md:11` to accurately state verification scope instead of `"100% catalog-authentic"` until OEM STEP/drawing conformance is achieved.
