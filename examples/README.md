# Hainbuch CAD Examples

This directory contains ready-to-open parametric `.hcad` part documents (`schema_version = 2`) for exploring Hainbuch CAD across the Desktop GUI, Web CAD, CLI, and MCP server.

## Included Parts

| File | Material | Description |
| --- | --- | --- |
| [`hainbuch_toplus_mini_65_evo_serie.hcasm`](hainbuch_toplus_mini_65_evo_serie.hcasm) | `42CrMo4` + `Brass` (4-Part Rev.D Assembly) | CNC-ready 4-part **`TOPlus mini 65 EVO SERIE` Rev.D ULTRA-PRECISION** (`0.002 mm` runout target, `Ø148` cone, `4× M5` micro-truing, `7500 rpm`, `G 0.4`, `0` collisions) combining [`spindelflansch_ap140_evo_serie.hcad`](spindelflansch_ap140_evo_serie.hcad), [`futterkoerper_vorderteil_toplus_65_evo_serie.hcad`](futterkoerper_vorderteil_toplus_65_evo_serie.hcad), [`zugkolben_toplus_65_evo_serie.hcad`](zugkolben_toplus_65_evo_serie.hcad), and [`anschlagscheibe_toplus_65_evo_serie.hcad`](anschlagscheibe_toplus_65_evo_serie.hcad) (6× KSS flush channels). |
| [`hainbuch_toplus_mini_65_evo_pro.hcasm`](hainbuch_toplus_mini_65_evo_pro.hcasm) | `42CrMo4` + `Ti-6Al-4V` + `Brass` (7-Comp Assembly) | High-speed **`TOPlus mini 65 EVO PRO`** (`G 0.4 @ 8000 rpm`) combining [`futterkoerper_toplus_mini_65_evo_pro.hcad`](futterkoerper_toplus_mini_65_evo_pro.hcad) (12× lightening pockets, 6× KSS channels, 2× O-rings) with 6-hole collet [`spannkopf_topg_65_evo_6loch_d40.hcad`](spannkopf_topg_65_evo_6loch_d40.hcad) and Ti-6Al-4V draw piston. |
| [`hainbuch_toplus_mini_65_ap140_10000747.hcasm`](hainbuch_toplus_mini_65_ap140_10000747.hcasm) | `42CrMo4` + `Brass` (4-Part Assembly) | 100% catalog-authentic **`TOPlus mini Axzug Größe 65 AP140` (`Mat.-Nr. 10000747`, Pages 28/31/41)** complete 4-part chuck assembly (`12.579 kg`, `0` DOF, `0` collisions) combining [`futterkoerper_toplus_mini_65_ap140_10000747.hcad`](futterkoerper_toplus_mini_65_ap140_10000747.hcad) (conical low-interference nose `AW = Ø165 × 111 mm`, `F = Ø129 f7 × 20`, 3 rear circumferential grooves, 9 mid-collar DIN 912 bolt pockets, radial `Grundanschlag` clamping screw, `3 × M8` + `3 ×` grease ports on `LK Ø112`, `AP140 Ø140 H6`, `6.8428°` conical 6-sided TOPlus pyramid, `M94x2` 3D thread, ISO 1101 PMI `Rundlauf <= 0.010 mm`), [`spannkopf_topg_65_se_d40.hcad`](spannkopf_topg_65_se_d40.hcad) (`Mat.-Nr. top65gr40,0`, `L = 49 mm`, 6 corner quick-change holes + 6 mid-flat vulcanized slots, `Ø40 H6`), [`zugkolben_toplus_65_axzug.hcad`](zugkolben_toplus_65_axzug.hcad) (Axzug bayonet draw-sleeve), and [`anschlagscheibe_toplus_65_bg_m12.hcad`](anschlagscheibe_toplus_65_bg_m12.hcad) (stationary `Grundanschlag` with V-groove, `E = 54 mm`, `BG = M12`). |
| [`toplus_65_spannfutter_iso702.hcad`](toplus_65_spannfutter_iso702.hcad) | `42CrMo4` (Alloy Steel, 7.85 g/cm³) | 31-feature precision CNC spindle clamping chuck (`Ø160 × 96 mm`, `6.242 kg`, `517` B-Rep faces) with `SW65` hexagonal clamping pocket, 3D helical `M54x2` internal thread, 3D DIN 82 `RAA` grip knurling, DIN 3771 O-ring groove, 6× DIN 912 M10 counterbores, 6× lightening pockets, 4× radial ports, and 3D `HB-65` engraving. |
| [`spannflansch_dn110.hcad`](spannflansch_dn110.hcad) | `42CrMo4` (Alloy Steel, 7.85 g/cm³) | Parametric clamping flange DN110 featuring base flange, stepped hub, central bore, bolt-circle mounting holes (`M12x1.5` core bores), and parametric sketches. |
| [`haltewinkel_m8.hcad`](haltewinkel_m8.hcad) | `6061` (Aluminum 6061-T6, 2.70 g/cm³) | 80 × 55 × 50 mm L-shaped mounting bracket (`235.3 g`) with a 12 mm base plate, 55 mm vertical flange, two 90°-countersunk Ø8.4 mm clearance holes, and an M8 threaded cross-hole. |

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
