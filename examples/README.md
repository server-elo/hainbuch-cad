# Hainbuch CAD Examples

This directory contains ready-to-open parametric `.hcad` part documents (`schema_version = 2`) for exploring Hainbuch CAD across the Desktop GUI, Web CAD, CLI, and MCP server.

## Included Parts

| File | Material | Description |
| --- | --- | --- |
| [`hainbuch_toplus_mini_65_evo_serie.hcasm`](hainbuch_toplus_mini_65_evo_serie.hcasm) | `42CrMo4` + `Brass` + `NBR` (8-Comp Ultra-Precision Assembly) | Complete CNC-ready 8-component **`TOPlus mini 65 EVO SERIE` ULTRA-PRECISION** (`12.285 kg`, `0` DOF, `0` collisions, `0.002 mm` runout target, `Ø148` flange, `4× M5` micro-truing, `7500 rpm`, **`G 0.4`** 2-plane balanced, aligned continuous `6× Ø4.0` high-pressure KSS channels + `6× Ø8` endstop flushing) combining [`spindelflansch_ap140_evo_serie.hcad`](spindelflansch_ap140_evo_serie.hcad), [`futterkoerper_vorderteil_toplus_65_evo_serie.hcad`](futterkoerper_vorderteil_toplus_65_evo_serie.hcad), finish-machined TOPG 65 bayonet draw piston [`zugkolben_toplus_65_evo_serie.hcad`](zugkolben_toplus_65_evo_serie.hcad), [`anschlagscheibe_toplus_65_evo_serie.hcad`](anschlagscheibe_toplus_65_evo_serie.hcad), 6-hole collet [`spannkopf_topg_65_evo_6loch_d40.hcad`](spannkopf_topg_65_evo_6loch_d40.hcad), and `3×` [`vulkanisationsgummi_topg_65_evo_serie.hcad`](vulkanisationsgummi_topg_65_evo_serie.hcad). |
| [`hainbuch_toplus_mini_65_evo_pro.hcasm`](hainbuch_toplus_mini_65_evo_pro.hcasm) | `42CrMo4` + `Ti-6Al-4V` + `Brass` + `NBR` (7-Comp Assembly) | High-speed **`TOPlus mini 65 EVO PRO`** (`0` DOF, `0` collisions, verified **`G 0.4 @ 8000 rpm`** — `G_stat = 0.0017 mm/s`, `G_dyn = 0.0019 mm/s`, `C = 0.06 g·mm²`, 100% ISO 1101 PMI-GD&T conformance) combining [`futterkoerper_toplus_mini_65_evo_pro.hcad`](futterkoerper_toplus_mini_65_evo_pro.hcad) (12× solid-wall lightening pockets `≥ 3.1 mm`, collision-free `6× Ø4.5` KSS channels on `LK 114 @ 15°`, `2×` O-ring grooves, `M94x2` 3D thread, CNC-ordered feature tree), [`spannkopf_topg_65_evo_6loch_d40.hcad`](spannkopf_topg_65_evo_6loch_d40.hcad), standalone Ti-6Al-4V draw piston [`zugkolben_toplus_65_evo_ti6al4v.hcad`](zugkolben_toplus_65_evo_ti6al4v.hcad), [`anschlagscheibe_toplus_65_bg_m12.hcad`](anschlagscheibe_toplus_65_bg_m12.hcad), and `3×` [`vulkanisationsgummi_topg_65.hcad`](vulkanisationsgummi_topg_65.hcad). |
| [`hainbuch_toplus_mini_65_ap140_10000747.hcasm`](hainbuch_toplus_mini_65_ap140_10000747.hcasm) | `42CrMo4` + `Brass` + `NBR` (7-Comp Assembly) | Local parametric reference / reconstruction model targeting **`TOPlus mini Axzug Größe 65 AP140` (`Mat.-Nr. 10000747`)** — **partial catalog alignment only** (`I = 111.0 mm`, `AW = Ø165.0 mm`, `LK = Ø104.8 mm` / `6×` pattern) with known internal CAD/spec discrepancies documented in [`TWIN_AUDIT_TOPLUS_MINI_65_AP140_10000747.md`](../docs/TWIN_AUDIT_TOPLUS_MINI_65_AP140_10000747.md) (**not** an OEM release twin). Complete 7-component demonstration assembly (`0` DOF, `0` solid-solid collisions, internal CAD balance check **`G 0.4 @ 6000 rpm`** — `G_stat = 0.0048 mm/s`, `G_dyn = 0.0192 mm/s`, `C = 8.35 g·mm²`, internal CAD-vs-CAD PMI check) combining [`futterkoerper_toplus_mini_65_ap140_10000747.hcad`](futterkoerper_toplus_mini_65_ap140_10000747.hcad) (conical low-interference nose `AW = Ø165 × 111 mm`, `F = Ø129 × 20 mm` [`18.5 mm` cyl. + `1.5 mm` chamfer], 3 rear circumferential grooves, 9 mid-collar bolt pockets, radial `Grundanschlag` bore, `3 × M8` + `3 ×` grease ports on `LK Ø112`, `AP140 Ø140` pilot recess, `6.8428°` conical 6-sided TOPlus pyramid, unverified `M94x2` body thread — OEM `S = M80×1.5` not modeled), [`spannkopf_topg_65_se_d40.hcad`](spannkopf_topg_65_se_d40.hcad) (`Mat.-Nr. top65gr40,0`, `L = 49 mm`, `Ø40`), [`zugkolben_toplus_65_axzug.hcad`](zugkolben_toplus_65_axzug.hcad) (simplified 360° draw-piston reconstruction without bayonet slots or drawtube thread), [`anschlagscheibe_toplus_65_bg_m12.hcad`](anschlagscheibe_toplus_65_bg_m12.hcad) (`E = 54 mm`, `BG = M12`), and `3×` [`vulkanisationsgummi_topg_65.hcad`](vulkanisationsgummi_topg_65.hcad). |
| [`toplus_65_spannfutter_iso702.hcad`](toplus_65_spannfutter_iso702.hcad) | `42CrMo4` (Alloy Steel, 7.85 g/cm³) | 2-plane dynamically balanced (**`G 0.4 @ 6000 rpm`** — `G_stat = 0.00003 mm/s`, `G_dyn = 0.0075 mm/s`, `0` slivers, ISO 1101 PMI-GD&T) precision CNC spindle clamping chuck (`Ø160 × 96 mm`, `6.260 kg`) with `SW65` hexagonal clamping pocket, 3D helical `M54x2` internal thread, 3D DIN 82 `RAA` grip knurling, DIN 3771 O-ring groove, 6× DIN 912 M10 counterbores, 6× lightening pockets, 4× radial ports, symmetric counterweight boss, and 3D `HB-65` engraving. |
| [`spannflansch_dn110.hcad`](spannflansch_dn110.hcad) | `42CrMo4` (Alloy Steel, 7.85 g/cm³) | 2-plane balanced (**`G 0.4 @ 6000 rpm`** — `C = 0.0 g·mm²`, `F_c = 0.00 N`) parametric clamping flange DN110 (`1.626 kg`, 6 parameters / 8 bindings, ISO 1101 PMI-GD&T) with `Ø110` base flange, `Ø64` stepped hub, 180°-symmetric dual drive keyways, `R2.0` hub-root stress-relief fillet, `0.8 mm` deburr chamfers, `Ø34 H7` central bore, and `6× Ø10.5 mm` (`M10` clearance / `M12×1.5` core) bolt circle on `LK Ø88`. |
| [`haltewinkel_m8.hcad`](haltewinkel_m8.hcad) | `6061` (Aluminum 6061-T6, 2.70 g/cm³) | Fully parametric (`7` parameters / `6` bindings, **DFM 100/A**, ISO 1101 PMI-GD&T) `80 × 55 × 50 mm` L-shaped mounting bracket (`235.8 g`) with `12 mm` base & vertical walls, `R4.0 mm` inner stress-relief fillet, `0.8 mm` outer deburr chamfers, two 90°-countersunk `Ø8.4 mm` clearance holes, and an `M8` threaded cross-hole. |

> **OEM Provenance & Variant Scope Notice:** **No official HAINBUCH OEM CAD drawings or native OEM STEP files are included in this repository.** All `.hcad` and `.hcasm` models in `examples/` are local parametric reference/reconstruction models intended for CAD software evaluation, verification, and benchmarking — **not** for manufacturing release, tooling procurement, or OEM digital-twin certification.
> - **`Mat.-Nr. 10000747` (`TOPlus mini Axzug Größe 65 AP140`, `I = 111 mm`):** Partially aligned on key envelope dimensions (`I = 111.0 mm`, `AW = Ø165.0 mm`, `LK = Ø104.8 mm` / `6×` pattern), with known internal CAD/spec discrepancies and unverified OEM interfaces (such as `S = M80×1.5`) fully documented in [`TWIN_AUDIT_TOPLUS_MINI_65_AP140_10000747.md`](../docs/TWIN_AUDIT_TOPLUS_MINI_65_AP140_10000747.md).
> - **Do not conflate distinct HAINBUCH catalog variants:** **`Mat.-Nr. 10000747`** (`TOPlus mini Axzug Größe 65 AP140`, `I = 111 mm`) is distinct from **`Mat.-Nr. 10000748`** (`AP140`, `I = 120 mm`) and from **`Mat.-Nr. 10000767`**. Neither `10000748` nor `10000767` may be conflated with `10000747`; dimensions for `Mat.-Nr. 10000767` are not verified in this repository or its local audit and are not claimed here.

## Quick Usage

### Open in Desktop App
Double-click any `.hcad` file (after installing Hainbuch CAD on Windows/macOS) or open it from **Datei -> Öffnen...** inside `HainbuchCAD`.

### Inspect, Render, Analyze & Export via `hainbuch-cli`
```bash
# Inspect full parametric feature tree, mass properties & recognized threads (JSON)
hainbuch-cli inspect examples/spannflansch_dn110.hcad
hainbuch-cli inspect examples/haltewinkel_m8.hcad

# Render 4-view quad preview with Face-ID badges (zero GPU required)
hainbuch-cli render examples/haltewinkel_m8.hcad /tmp/haltewinkel_quad.png --preset quad --annotate-ids

# Run automated DFM manufacturability audit
hainbuch-cli dfm examples/spannflansch_dn110.hcad

# Export to STEP, IGES, STL, BREP, OBJ, or glTF 2.0
hainbuch-cli export examples/haltewinkel_m8.hcad /tmp/haltewinkel.step
hainbuch-cli export examples/haltewinkel_m8.hcad /tmp/haltewinkel.gltf

# Generate ISO 2D technical drawing (SVG, PDF, or DXF)
hainbuch-cli drawing examples/haltewinkel_m8.hcad /tmp/haltewinkel.pdf --sheet A4
```
