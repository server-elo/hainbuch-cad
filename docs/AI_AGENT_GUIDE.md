# Hainbuch CAD — AI-Agent Integration Guide (`hainbuch-mcp` & `hainbuch-cli`)

> **Versions- & Entwicklungsstand:**
> - **Letzter veröffentlichter GitHub-Release (`/releases/latest`):** **`v19.2.1`** (`2026-12-24`).
> - **Annotierter Git-Tag & Cargo-Paketversion auf `main`:** Tag **`v19.4.0`** auf `main @ 1fc67a9`, Cargo-Paketversion **`19.4.0`** (`Cargo.toml` unverändert `19.4.0`, **kein veröffentlichtes GitHub-Release**).
> - **Aktueller Entwicklungsstand (Kandidaten-Branch):** **Zyklus 19B2 (`v19.25.2`-Kandidat — „OK trotz falsch“, Punkte 1–7 auf isoliertem Branch `fix/v19-25b2-verdict-export-integrity`, Basis `c7b6e17`; unveröffentlicht / nicht auf `main` gemerged, kein Tag oder GitHub-Release; Offline-only korrigierende CAM-Prüfsicherheit — KEIN CAM-Feature-Ausbau, KEIN realer CNC-Maschinenlauf und KEINE Maschinen-/Fertigungsfreigabe)**.
> - Manuelle native Desktop-CAD-Workflows in `hainbuch-app` funktionieren vollständig eigenständig **ohne AI/MCP**; die optionale Agenten-Schnittstelle bleibt unverändert bei exakt **36 typisierten CAD-Werkzeugen** (`crates/hainbuch-agent/src/mcp.rs` 100 % unverändert). Verifikationsstand lokal auf macOS ARM64 (`--release`, ruhiger Host): nach 3 transparent dokumentierten Vorläufen (**Run 1 `#497`**: `hainbuch-app` `255/257` `582,80 s` -> UI-Thread-OCCT-Lock-Fix `#499` `idle_occt_acqs = 0`, `257/257` in `530,46 s`; **Run 2 `#503`**: `engineering_benchmarks` `54/56` `bench36` `15°`-Fase `F#283` + `bench55` `3.260,6 ms` -> ISO-1101-/Legacy-Heuristik-Fix `#507`, `56/56` PASS, `bench55` solo `5,31 ms`; **Run 3 `#509`**: `hainbuch-agent --lib` `58/59` `spec.require_authoritative_gdt_bindings` -> 27-Feld-Schema-Sync `#511`, `83/83` PASS) bestand **Run 4** mit **`1.214 passed; 0 failed; 1 ignored`** über **52 Targets** in **`2.957,39 s` (`49m 17s`)** (`0` Gmsh/CCX/NIST-Skips; `hainbuch-agent` `83/83` inkl. `verdict_batch_integrity_lab` `5/5`, `hainbuch-app` `257/257` in `533,12 s`, `hainbuch-core` `660/660` + `1 ignored` inkl. `engineering_benchmarks` `56/56` in `532,26 s`, `cam_safety_integrity_lab` `4/4`, `gdt_thread_integrity_lab` `7/7`, `nist_step_interop_lab` `11/11`, `hainbuch-kernel` `99/99` [unberührt], `hainbuch-sketch` `72/72`, `hainbuch-web` `43/43`), separater 1.000-Schritte-Nightly-Fuzz **`1/1 PASS` (`36,16 s`, Wall `52,01 s`)**, separater schreibgeschützter Native-Binary-Start (`23M`, `2.513,5 ms`, `0` TCC-Bypass), **`0` gehostete GitHub-Check-Runs** auf Basis `c7b6e17`. Ehrliche Restgrenzen: Offline-CAM-Vorprüfung ohne Maschinenfreigabe; Headless-`egui` + Read-Only-Start vs. unbestätigte native OS-Klicks / natives Linux Debian 13 (`OCCT 7.8.1 + Gmsh 4.13.1`) / Windows; C19B `30 s`-Cancel-Gate & C18B-Grenzen bleiben erhalten/offen (`BoundedRetireQueue`-Post-Drain-Enqueue-Fenster, `7/10` Default-10T-Langzeit-Soak offen, Rust+C++-OCCT-FFI-Sanitizer ABI-blockiert, globale OCCT-Exklusivität `~1,005×`, fehlendes WCET) und **Zyklus-19C- & Audit-Punkte-8–10-Abgrenzung** (Kernel Idle Retirement, Estimation/Invariant, Linux ABI & Version Metadata sowie Audit-Punkte 8–10/Medium offen & nicht vorgezogen) — siehe [CROSS_PLATFORM_CI_STATUS.md](CROSS_PLATFORM_CI_STATUS.md) und [VERDICT_EXPORT_INTEGRITY_CYCLE19B2.md](VERDICT_EXPORT_INTEGRITY_CYCLE19B2.md).

Ab **Version v19.4.0** (und durchgehend gehärtet in den isolierten Entwicklungszyklen 1 bis 19B2 inkl. Zusatzzyklus 18B & Zyklus 19B auf Basis `c7b6e17`) stellt Hainbuch CAD neben der nativen manuellen Desktop-GUI eine transaktionale Automationsschicht für KI-Agenten (Antigravity, Claude Code / Claude Desktop, Cursor, OpenCode, Codex und eigene Pipelines) bereit — inklusive Schema-v3-FEM-Modellbindung, `EngineeringEvidenceGraph` mit kryptografischer Integritätsprüfung & ehrlicher OEM-Provenienz (`ManufacturerSpecProvenance`), verlustfreiem 0-ULP-JSON-/`.hcproj`-I/O, STEP-AP242-Semantic-PMI (`StrictLossless`-Gate), `f64`-Floating-Origin-Präzision, assoziativer 2D-Zeichnungsableitung, Baugruppen-/Kontakt-FEM, sicheren 6-Zustands-Baugruppen-Bewegungsstudien mit konservativer Lipschitz-Intervallabdeckung (Zyklus 16), Off-Live-gestagedten Konfigurationen & begrenzten RFC-4180-CSV-Design-Tables mit atomaren 1-Undo-Transaktionen & selektiver Cross-Workspace-STALE-Synchronisation (Zyklus 17), Fail-Closed-Freiformflächenmodellierung mit getrimmter Stützflächenqualifikation, deterministischer 21-Stationen-B-Rep-Nahtstetigkeitsprüfung (`G0`/`G1`/`G2`) & rein visueller Zebra-/Krümmungskamm-Diagnose (Zyklus 18), strikter intrusiver FIFO-OCCT-Kernel-Fairness (`FairOcctMutex` + `BoundedRetireQueue` + TLS-Telemetrie + `rebuild.rs`-Warm-Cache-Fix + nicht-blockierendem Desktop-Feature-Start in Zusatzzyklus 18B), exakter `f64`-B-Rep-FeatureWorks-Bohrungserkennung (`Gate A PASS`, `HoleClassification`, `uncertain_holes`) & transparenter reversibler Direktbearbeitung importierter Bohrungen (`Gate B PASS`, `EditRecognizedHole`, nicht-blockierender `AsyncFeatureWorksWorker`, `FeatureWorksScanIdentity`, C14-Async-`f64`-Vorschau in Zyklus 19), CAD-gebundenem Toleranz-Scan, 2-stufiger Dry-Run-/bestätigter PMI-Optimierung, 4-stufigen Async-Solver-Probes (`gmsh`/`ccx`) & strikter Fail-Closed-`hainbuch-cli`-Flag-/Exit-Code-Integrität (Zyklus 19B), typisiertem `OverallEngineeringVerdict` + Batch-Stop-on-Fail + Stale-PASS-Invalidierung, echter 3D-B-Rep-GD&T-Bindung + Legacy-Heuristik-Release-Gate, striktem 27-Feld-`cad_verify_engineering`-Schema, Offline-only Fail-Closed-CAM-Exportsicherheit (Kollision, `43 mm` Rohmaterial, Modalzustände für Fanuc/Siemens 840D sl/Heidenhain TNC 640 — ohne Maschinenfreigabe!) und autoritativer Gewindetrennung (Zyklus 19B2) sowie Closed-Loop-Konzeptoptimierung (ohne physische Fertigungsfreigabe).

Statt UI-Klicks zu simulieren, steuern KI-Agenten direkt den nativen **OpenCASCADE B-Rep-Kern** über:

1. **`hainbuch-mcp`** — Offizieller **Model Context Protocol (MCP `2024-11-05`)** JSON-RPC-2.0-Server über `stdio` mit **36 typisierten CAD-Werkzeugen**, deterministischer Engineering-Planung & unabhängiger Verifikation, CAD-gebundenem 360°-Toleranz-Sensitivitätsscan (`ToleranceScanIdentity`, `halton_seed`, `calculix_probe`) & Live-Mehrkörper-CalculiX-`ccx`-Solver (`cad_tolerance_scan`), OpenFOAM-CFD-KSS/Windage & Case-Export (`cad_openfoam_cfd`), Closed-Loop-Bauteil-Optimierung mit Dry-Run-`tolerance_plan` & bestätigter PMI-Persistenz (`cad_optimize_part`), Topologie-/Metrologie-/Wuchtgüte-Abfrage, DIN-6935-Blechkonstruktion, ISO-286-Passungen, Modell-Diff, parametrischer DIN/ISO-Normteil-Toolbox, Direktbearbeitung & Deep-Healing, B-Rep-Feature-Erkennung, CSV-Design-Tables, exakter B-Rep-Messung, DFM-Prüfung, Baugruppen-/Kinematik-/CAM-/FEM-Statik-/Thermik-/Beul-/Modal-Pipeline, Multi-Format-Export (`step|iges|stl|brep|obj|gltf`), Dry-Run/Auto-Rollback-Schutz und **eingebettetem Zero-GPU 3D-PNG-Renderer** (`image/png` mit DEFLATE-Kompression, 2× SSAA und `F<id>`-Flächen-Badges).
2. **`hainbuch-cli`** — Fail-Closed Headless-`--json`-Kommandozeile über alle **18 Subkommandos** (`new`, `inspect`, `topology`, `render`, `export`, `dfm` [fail-closed + `--report-only`], `verify`, `tolerance-scan`, `openfoam`, `optimize`, `featureworks`, `cam`, `fem`, `modal`, `drawing`, `heal`, `direct-edit`, `batch` [Stop-on-Fail bei `OverallEngineeringVerdict != Pass`, `--continue-on-error` blockiert Release-Artefakt-Tools]) mit strengem `CommandSpec`-Flag-Parser (lehnt unbekannte Flags, Tippfehler, Duplikate, fehlende Werte, ungültige Enums/Bereiche und überzählige Positionals vor jeder Dateimutation mit JSON-Fehler & Exit `1` ab; Details in [CLI_INTEGRITY_CYCLE19B.md](CLI_INTEGRITY_CYCLE19B.md) & [VERDICT_EXPORT_INTEGRITY_CYCLE19B2.md](VERDICT_EXPORT_INTEGRITY_CYCLE19B2.md)) für Shell-Agenten, Batch-Skripte und CI/CD-Pipelines.

---

## 1. Einrichtung in KI-Clients (Copy & Paste)

Baue zuerst die Release-Binaries (oder nutze die offiziellen Plattform-Pakete für Windows, macOS und Linux, die `hainbuch-mcp` und `hainbuch-cli` direkt neben der Desktop-Anwendung mitliefern):

```bash
cargo build --release -p hainbuch-agent
```

### Antigravity / Claude Desktop / Cursor (`mcp_config.json` / `claude_desktop_config.json`)

**macOS / Linux:**
```json
{
  "mcpServers": {
    "hainbuch-cad": {
      "command": "/ABSOLUTE/PATH/TO/hainbuch-cad/target/release/hainbuch-mcp",
      "args": []
    }
  }
}
```

**Windows (nach Installation über `Hainbuch-CAD-Setup.exe`):**
```json
{
  "mcpServers": {
    "hainbuch-cad": {
      "command": "C:\\Program Files\\Hainbuch CAD\\hainbuch-mcp.exe",
      "args": []
    }
  }
}
```

Optionale Startparameter für `hainbuch-mcp`:
- `--sample` — startet direkt mit dem Hainbuch-Spannflansch DN110.
- `--open <DATEI.hcad|.hcproj>` — lädt ein bestehendes CAD-Projekt beim Serverstart.

---

## 2. Alle 36 MCP-Werkzeuge

| Tool | Zweck |
| --- | --- |
| `cad_new_part` | Neues leeres Teil oder `sample_flange` inkl. Werkstoff (`42CrMo4`, `6061`, `304`, `Ti6Al4V`, `Brass`, `POM`, `CFRP`, `Inconel718`, `AZ91D`, `CCMR`, `Rubber`) |
| `cad_open` | `.hcad`, `.hcasm`, `.step`/`.stp`, `.iges`/`.igs`, `.brep`, `.stl` oder portables `.hcproj`-Projektpaket öffnen & neu berechnen |
| `cad_save` | Als `.hcad` oder selbstständiges `.hcproj`-ZIP (mit SHA-256-Manifest) speichern |
| `cad_get_state` | Kompletter Modellzustand: Masse, Volumen, Bounding-Box, SHA-256-Geometrie-Hash, Feature-Baum + DAG, Per-Feature-Rebuild-Profiler (`feature_timings`), B-Rep-Geometrieprüfung (`geometry_audit`), Konfigurationen, 6+ Ebenen, Parameter, `detected_threads`, `detected_knurls`, Diagnosen |
| `cad_inspect_topology` | Exakte 3D-B-Rep-Flächen (inkl. `is_internal` Bohrung vs. Zapfen, `axis_origin` & `adjacency_hash`), Kanten, `detected_threads` & `detected_knurls` filtern (`planar_only`, `cylindrical_only`, `circular_only`, `normal_hint`, `min_y`/`max_y`) |
| `cad_add_ref_plane` | Parametrische Bezugsebene (`offset_angle`, `parallel_to_face`, `midplane_between_faces`, `tangent_to_cylinder`, `through_three_points`) |
| `cad_add_sketch` | 2D-Skizze auf einer der 6 Standardebenen, einer Benutzer-Ebene (`plane_feature_id`) oder einer 3D-Planfläche (`face_id`) inkl. `circle`, **`ellipse`**, **`spline`** (offener/geschlossener B-Spline), `rectangle`, `constrained_rect`, `slot`, `polygon`, `line`, `arc`, Constraints & QR-Solver-DOF-Bericht |
| `cad_edit_sketch` | Bestehende `Sketch`/`SketchOnFace`-Skizze in-place bearbeiten (`add_entities` inkl. **`ellipse`** & **`spline`**, `add_constraints`, `remove_entity_ids`, `set_circle_radius`, `set_rect_dims`, `auto_infer_relations`, Skizzen-Diagnose `auto_repair: true`, 3D-Kantenübernahme `convert_face_id`) inkl. `dry_run` & Auto-Rollback |
| `cad_add_feature` | Alle 3D-Features (`extrude_boss`, `extrude_cut`, `revolve_boss`, `revolve_cut`, `sweep_profile` [mit `spine_points` oder `spine_sketch_3d_id`], `hole_wizard` [inkl. `thread_designation`, `countersink_dia_mm`, `countersink_angle_deg`, `modeled_thread_3d`], `circular_hole_pattern`, `fillet`, `chamfer`, `asymmetric_chamfer`, `shell`, `loft_conic`, `multi_sketch_loft`, `mirror_body`, `sweep_pipe` [mit `spine_points` oder `spine_sketch_3d_id`], **`sketch_3d`** [`lines`, `splines`, `helices`], `draft`, `linear_pattern`, `circular_body_pattern`, `rib`, `ref_axis`, `ref_point`, `boolean_combine`, `import_step`, `thread`, `knurl` [RAA/RGE/RBL/RBR], `groove` [DIN 76/3771], **`text_engrave`** [3D-Gravur/-Prägung mit `text`, `height_mm`, `spacing_mm`, `emboss`, `plane`/`plane_feature_id`/`face_id`], **`thicken_surface`** [Flächen-Verdickung mit `face_id`, `thickness_mm`, `both_sides`], **`fill_patch`** [3D-Grenzflächen-Füllung mit `boundary_3d`, `thickness_mm`], `library_item` [7 DIN/ISO-Normbausteine]) |
| `cad_edit_feature` | Features unterdrücken, DAG-geprüft aktivieren, umbenennen, verschieben/löschen oder Felder ändern (`set_fields`, inkl. `thread`, `knurl`, `groove`, `hole_wizard`, `revolve_cut` & `sweep_profile`) |
| `cad_direct_edit` | Industrielle Direktbearbeitung & Tiefenheilung auf B-Rep-Flächen: `delete_face` (`BRepAlgoAPI_Defeaturing` zum Entfernen von Bohrungen/Verrundungen/Taschen mit Flächenheilung), `move_face` (planares Verschieben oder zylindrisches Radius-Aufweiten per `offset_mm`), `split_face` (wasserdichtes Teilen mit Ebene ohne T-Verzweigungen) und `deep_heal` (mehrstufige `ShapeFix`-/`UnifySameDomain`-Reparatur mit `DeepHealReport`) |
| `cad_sheet_metal` | Parametrische **DIN-6935-Blechkonstruktion** (`base_width_mm`, `base_depth_mm`, `thickness_mm`, `bend_radius_mm`, `k_factor`, `flanges` [`pos_x`/`neg_x`/`pos_z`/`neg_z`, `length_mm`, `angle_deg`, `direction: up|down`], `holes`, `sample_bracket`) mit echtem 3D-B-Rep-Körper, exakter 2D-Abwicklung (`FlatPattern2D`) sowie optionalem mehrlagigem **Laser-DXF** (`CUT_OUTER`, `CUT_HOLES`, `BEND_UP`, `BEND_DOWN`, `BEND_TEXT` via `dxf_out_path`) & SVG (`svg_out_path`) |
| `cad_toolbox` | Parametrische **DIN/ISO-Normteil-Toolbox** (`action: list | create_part | add_to_assembly`) für **`din912`** (Zylinderschraube), **`din933`** (Sechskantschraube), **`din934`** (Sechskantmutter), **`din125`** (Unterlegscheibe), **`din7`** (Zylinderstift) und **`din625`** (Rillenkugellager `608`..`6210`) mit `metric_size`, `length_mm`, `diameter_mm`, `code`, `material`, `translation_mm` & `rotation_deg` |
| `cad_set_parameter` | Globale Gleichungen (`GlobalParameter`) und Feature-/Skizzen-Bindungen (`ParameterBinding`, z. B. `circle_radius:<eid>`, `rect_w:<eid>`, `constraint:<cid>`) setzen |
| `cad_undo_redo` | Transaktionales Rückgängig / Wiederholen |
| `cad_render_views` | Zero-GPU 3D-Rendering (`quad`, `iso`, `front`, `back`, `top`, `bottom`, `right`, `left`, `section_z`, `section_x`) mit DEFLATE-PNG-Kompression (~20× kleiner), 2× SSAA (`ssaa: true` Standard) und optionalen `F<id>`-Flächen-Badges (`annotate_ids: true`) — liefert inline `image/png` direkt an multimodale KI-Agenten |
| `cad_measure` | Exakte OpenCASCADE-B-Rep-Messung (`BRepExtrema_DistShapeShape`) zwischen Flächen/Kanten (`min_brep_distance_mm`, Witness-Punkte `p1`/`p2`, Flächen-/Achswinkel, Zylinderdurchmesser & Achsabstand) |
| `cad_dfm_check` | Automatisierte Fertigungsprüfung (DFM): Rohteil-Bounding-Box, Buy-to-Fly-Verhältnis, Zerspanungsanteil, interne Bohrungen/Radien, `detected_threads` & `detected_knurls`, Dünnwand-/Tiefloch-/Kleinradius-Risiken, DFM-Score & Handlungsempfehlungen |
| `cad_featureworks` | Automatische STEP/B-Rep-Feature-Erkennung (Bohrungen, Gewinde, Verrundungen, Fasen, Taschen/Nuten) kombiniert mit detaillierter OCCT-Geometrieprüfung (`validate_geometry_report`: offene Schalen, kurze Kanten `< 0,05 mm`, Sliver-Flächen `< 0,05 mm²`) |
| `cad_design_table` | CSV-Konfigurationstabellen (`export_csv`, `import_csv`, `activate`, `list`) inkl. Parameter-Overrides, `$MATERIAL` und `$SUPPRESS:<FeatureName>` |
| `cad_run_fem` | 3D-FEM-Multiphysik (`analysis_type: "static" | "thermal" | "thermomechanical" | "elastoplastic" | "nlgeom" | "buckling"`, `mesher: auto|tet4|tet10|hex8`) mit optionalen B-Rep-Flächen-Randbedingungen (`fixed_face_ids`, `load_face_ids`), Direct Sparse $LDL^T$ SPD-Solver, 3D-Wärmeleitung, Thermo-Mechanik, J2-Elastoplastizität, geometrisch nichtlinearer `NLGEOM`-Verformung (`num_load_steps`/`load_steps`, `max_newton_iters`) und linearem Eigenwert-Beulen (`num_modes`) |
| `cad_modal_analysis` | Linear-elastische 3D-Modalanalyse (`K u = ω² M u`, `num_modes: 1..6`, `tet10`/`tet4`/`hex8`) zur Berechnung geordneter Eigenfrequenzen (`frequency_hz`, `omega_rad_s`) |
| `cad_assembly_run` | 6-DOF-Baugruppen-Solver (`sample_chuck`, `custom`, `open`, `inspect`, inkl. `lightweight`/`use_disk_cache` LDR-Modus & `run_nbody_contact` N-Körper-Coulomb-Kontakt-FEM) mit globaler Nullraum-DOF-Prüfung, `mate_diagnostics` (Ursache & Lösungsvorschlag), AABB-Broadphase + OCCT-Kollisionsprüfung, rekursiver Stückliste (BOM), Gesamtmasse/Schwerpunkt, `.hcasm`-Export & unexplodiertem Compound-STEP / URDF |
| `cad_motion_study` | Mehrframe-Kinematik-Bewegungsstudie (`rotate_deg` / `translate_mm` entlang beliebiger 3D-Achse) mit exakter OCCT-Kollisions- & Mindestabstandsprüfung pro Frame |
| `cad_cam_generate` | CNC-CAM-Programmierung (Fanuc/ISO `G84`, Siemens 840D sl `CYCLE83`/`CYCLE84`/`CYCLE800`, Heidenhain TNC 640 `CYCL DEF 200`/`CYCL DEF 207`/`PLANE SPATIAL` + `M8`) mit autoritativem Gewindebohren, interner Bohrungserkennung, Helix-Zirkularfräsen, Gouge-Check, 2.5D-Swept-Capsule-/Dexel-Rohmaterial- & blockweiser Modalzustandsprüfung sowie atomarem Fail-Closed-NC-Export (`0` Bytes bei Kollision/Rohmaterial/Modal-/Verfahrweg-/Stale-Fehler; ausschließlich Offline-Vorprüfung, **keine Maschinenfreigabe**) |
| `cad_drawing_annotate` | ISO-216-Blattformat (`sheet_size: A4|A3|A2|A1|A0`, `orientation: landscape|portrait`), automatische Bohrungstabelle (`show_hole_table`), Einzelheitsansichten (`detail_views`), Hilfsansichten (`auxiliary_views`), manuelle Fertigungsmaße (`manual_dimensions`), Bezugsbuchstaben (`datum_tags`) und alle **12 ISO-GPS-/GD&T-Symbole** (`straightness`, `flatness`, `circularity`, `cylindricity`, `profile_line`, `profile_surface`, `parallelism`, `perpendicularity`, `angularity`, `position`, `concentricity`, `runout`) auf dem aktiven `DrawingDocument` anlegen (inkl. SHA-256-Fingerabdruck-Status) |
| `cad_generate_drawing` | Technische 2D-Zeichnung mit OpenCASCADE-HLR, ISO-216-Formaten (`A4`–`A0`, `orientation: landscape|portrait`), Einzelheitsansichten (`detail_views`), Hilfsansichten (`auxiliary_views`), automatischer Bohrungstabelle (`show_hole_table`), DIN-ISO-6410-1-3/4-Gewindekreisen, DIN-82-Rändel-Callouts, skalierungsunabhängigem Halbschnitt & 45°-Schraffur sowie voller Parität für Maße/Datums/alle 12 GD&T-Symbole/BOM/Ballons als `svg`, `pdf` oder `dxf` |
| `cad_export` | Multi-Format-Export als `step` (ISO 10303), `iges`, `stl`, `brep`, `obj` (Wavefront Mesh) oder `gltf` (eigenständiges glTF 2.0 inkl. eingebettetem Base64-Binärpuffer & PBR-Material) mit SHA-256-Geometrie-Fingerabdruck |
| `cad_iso286_fit` | Exakte ISO-286-1:2010-Passungsberechnung (`nominal_dia_mm`, `hole_zone`, `shaft_zone`) mit Spiel-/Übergangs-/Übermaßpassung und Zeichnungs-Callout |
| `cad_diff_models` | Parametrischer & geometrischer Revisionsvergleich gegen `compare_path` (`.hcad`) oder inline `compare_doc` (Volumen-, Masse-, Bounding-Box-, Feature- & Topologie-Delta) |
| `cad_convert_sheet_metal` | Konvertiert einen aktiven 3D-B-Rep-Körper (inkl. importierter STEP-/IGES-Bleche) automatisch in ein parametrisches DIN-6935-`SheetMetalPart` mit optionalem Laser-DXF-Export |
| `cad_plan_engineering_design` | Deterministischer Engineering-Planer: prüft Anforderungen (`flange`, `shaft`, `bracket`, `housing`, `enclosure`, `custom`), meldet fehlende oder widersprüchliche Maße, berechnet DIN/ISO-Standardwerte und erzeugt ein fertiges `EngineeringSpec` |
| `cad_verify_engineering` | Unabhängige deterministische Engineering-Verifikation des aktiven Modells mit strikter 27-Feld-Schema-Prüfung (`parse_strict_verify_engineering_args`, lehnt Tippfehler/unbekannte/doppelte/falsch typisierte Keys fail-closed ab), Rebuild, B-Rep-Prüfung, **Watertight-Mesh-Qualitätsaudit**, Volumen/Masse/**Trägheitstensor & ISO-1940-1-Wuchtgüte**, **TNP-gebundener 3D-GD&T/Rundlauf-Prüfung** (`require_authoritative_gdt_bindings` + Fail-Closed-`NotVerified` auf Legacy-Heuristik unter Release-Policies), Bounding-Box, DFM, optionalem STEP-Roundtrip, ISO 286 & Statik-/Thermik-/Beul-FEM — liefert typisiertes `OverallEngineeringVerdict` (`PASS`/`FAIL`/`NOT_VERIFIED`/`RELEASE_BLOCKED`), `VerifiedModelBinding` und Korrekturhinweise |
| `cad_tolerance_scan` | **CAD-gebundener 360°-„Angst-Toleranzen“-Sensitivitätsscanner** (`infer_scan_params_from_part`/`_assembly`, `ToleranceScanIdentity`, deterministischer `halton_seed`, `calculix_probe`), **Auto-Defeaturing** (`defeature_preview`), **Einzelteil- & Mehrkörper-CalculiX-`.inp`-Export** (`export_calculix`) und **Live-CalculiX-`ccx`-Solver** (`run_calculix` / `full`) mit elastischem Ausmitteln, 1D-`B31`-Schraubenvorspannung (`*PRE-TENSION SECTION`), echtem 2-Körper-`*CONTACT PAIR`, `.frd`-Ergebnisparser, Überbestimmungs-Erkennung und Ampel-Ranking (`GRÜN/GELB/ROT`) |
| `cad_openfoam_cfd` | **OpenFOAM CFD (KSS, Späne & Windage)**: Sofort-Strömungsanalyse (`analyze`: `Re`, Druckverlust, Durchfluss, kubische `h³`-Spaltleckage, Windage-Verlustleistung `[W]`, Späne-Score), vollständiger **15-Datei-OpenFOAM-Case-Export** (`export_case` inkl. `MRFProperties`, `snappyHexMeshDict`, OCCT-STL, `Allrun`, sandboxed) und Live-Solver (`run_solver`) |
| `cad_optimize_part` | **Closed-Loop Bauteil-Optimierer** (`snapshot | auto_balance | apply_tolerances | add_kss_channels | tune_parameters`) mit `dry_run`, Auto-Rollback, Undo & Live-Sync: bohrt z. B. automatisch ISO-1940-1-Wuchtbohrungen (Vorher/Nachher-Scorecard), trennt `apply_tolerances` sauber in Dry-Run-`tolerance_plan` vs. explizit bestätigte `confirmed_spec_ids`-Persistenz direkt in `doc.pmi_dimensions` + `doc.pmi_tolerance_bindings` (0 erfundene GD&T-Rahmen), setzt symmetrische KSS-Spülkanäle und tunt Werkstoff/Parameter |

---

## 3. Transaktionale Sicherheit (`dry_run` & `auto_rollback_on_error`)

Jedes Modellierungs-, Blech- und Direktbearbeitungswerkzeug (`cad_add_ref_plane`, `cad_add_sketch`, `cad_edit_sketch`, `cad_add_feature`, `cad_edit_feature`, `cad_sheet_metal`, `cad_direct_edit`, `cad_set_parameter`) unterstützt:

- **`dry_run: true`**: Testet das Feature auf einer Kopie, berechnet Masse/Diagnosen und verwirft die Änderung danach.
- **`auto_rollback_on_error: true`** *(Standard)*: Erzeugt eine Operation einen Geometrie- oder Validierungsfehler (z. B. ungültige Verrundung, negative Tiefe, unterbrochene Flächenreferenz), wird der vorherige gültige Zustand automatisch wiederhergestellt — das 3D-Modell bleibt immer konsistent.

---

## 4. Headless CLI (`hainbuch-cli`) für Shell-Agenten & CI

```bash
# Beispiel-Flansch erstellen
hainbuch-cli new flansch.hcad --template sample_flange

# Modellzustand als reines JSON auslesen
hainbuch-cli inspect flansch.hcad

# Planare oder interne zylindrische Flächen abfragen
hainbuch-cli topology flansch.hcad --faces --planar

# 4-Ansichten-PNG (2x SSAA + DEFLATE + F<id>-Badges) und echte OpenCASCADE-Schnittansicht ohne GPU rendern
hainbuch-cli render flansch.hcad preview_quad.png --preset quad --width 960 --height 720 --annotate-ids
hainbuch-cli render flansch.hcad preview_fast.png --preset iso --no-ssaa
hainbuch-cli render flansch.hcad preview_section.png --preset section_z

# Automatisierte DFM-Fertigungsprüfung (Fail-Closed Exit 1 bei passed != true; --report-only für Berichtspipeline), Verifikation & B-Rep-Feature-Erkennung (JSON)
hainbuch-cli dfm flansch.hcad
hainbuch-cli dfm flansch.hcad --min-wall 1000 --report-only
hainbuch-cli verify flansch.hcad --step-roundtrip
hainbuch-cli featureworks flansch.hcad

# CAD-gebundener Toleranz-Scan (--seed), Dry-Run-Optimierungsplan & bestätigte PMI-Übernahme (--confirm-spec)
hainbuch-cli tolerance-scan flansch.hcad --seed 42
hainbuch-cli optimize flansch.hcad apply-tolerances --dry-run
hainbuch-cli optimize flansch.hcad apply-tolerances --confirm-spec <SPEC_ID> --out flansch_opt.hcad

# B-Rep-Tiefenheilung & industrielle Direktbearbeitung
hainbuch-cli heal flansch.hcad --out flansch_healed.hcad
hainbuch-cli direct-edit flansch.hcad move_face --face 1 --offset 2.5 --out flansch_moved.hcad
hainbuch-cli direct-edit flansch.hcad delete_face --faces 12,13 --out flansch_defeatured.hcad
hainbuch-cli direct-edit flansch.hcad split_face --face 1 --plane right --plane-offset 0.0 --out flansch_split.hcad

# CAM-NC-Programm generieren (Fanuc, Siemens 840D, Heidenhain TNC)
hainbuch-cli cam flansch.hcad --controller siemens_840d --out flansch.mpf
hainbuch-cli cam flansch.hcad --controller heidenhain --out flansch.h

# Multi-Format-Export (STEP, IGES, STL, BREP, OBJ, glTF 2.0) & 2D-PDF/DXF-Zeichnung
hainbuch-cli export flansch.hcad flansch.step
hainbuch-cli export flansch.hcad flansch.brep
hainbuch-cli export flansch.hcad flansch.obj
hainbuch-cli export flansch.hcad flansch.gltf
hainbuch-cli drawing flansch.hcad flansch.pdf --sheet A4

# Quadratische Tet10-FEM-Festigkeitsanalyse & Modalanalyse (Eigenfrequenzen Hz) ausführen
hainbuch-cli fem flansch.hcad --mesher tet10 --res 10 --fy -5000
hainbuch-cli modal flansch.hcad --modes 4 --mesher hex8 --fixed bottom

# Komplette Konstruktions-Pipeline als Batch-JSON ausführen
hainbuch-cli batch pipeline.json
```

Beispiel für `pipeline.json`:
```json
[
  { "tool": "cad_new_part", "args": { "name": "Halterung", "material": "42CrMo4" } },
  {
    "tool": "cad_add_sketch",
    "args": {
      "name": "Grundplatte",
      "plane": "top",
      "entities": [{ "type": "rectangle", "cx": 0, "cy": 0, "width": 80, "height": 50 }]
    }
  },
  { "tool": "cad_add_feature", "args": { "type": "extrude_boss", "depth_mm": 15 } },
  { "tool": "cad_add_feature", "args": { "type": "hole_wizard", "plane": "top", "diameter_mm": 12, "through_all": true } },
  { "tool": "cad_direct_edit", "args": { "action": "deep_heal" } },
  { "tool": "cad_render_views", "args": { "preset": "quad", "output_path": "halterung_quad.png" } },
  { "tool": "cad_export", "args": { "format": "step", "output_path": "halterung.step" } },
  { "tool": "cad_export", "args": { "format": "gltf", "output_path": "halterung.gltf" } }
]
```
