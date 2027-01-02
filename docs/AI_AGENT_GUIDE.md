# Hainbuch CAD — AI-Agent Integration Guide (`hainbuch-mcp` & `hainbuch-cli`)

> **Versions- & Entwicklungsstand:**
> - **Letzter veröffentlichter GitHub-Release (`/releases/latest`):** **`v19.2.1`** (`2026-12-24`).
> - **Annotierter Git-Tag & Cargo-Paketversion auf `main`:** Tag **`v19.4.0`** auf `main @ 1fc67a9`, Cargo-Paketversion **`19.4.0`** (`Cargo.toml` unverändert `19.4.0`, **kein veröffentlichtes GitHub-Release**).
> - **Aktueller Entwicklungsstand (Kandidaten-Branch):** **Zyklus 19C11 (`v19.25.16`-Kandidat — Mehrteil-CAM, persistenter Part-Disk-Cache, 2D-Zeichnungsmaßstab, Luftschnitt-Sperre, DIN-912-Gewinde & konsistente Freigabe-Sprache; Phase-3-Quiet-Host-`--release` auf macOS ARM64 verifiziert: `1.483` reguläre Tests + `1/1` Fuzz = `1.484` PASS kombiniert, `12/12` native Binary-Live-Smokes PASS, `41/41` Geschwister-Worktrees sauber, `0` gehostete CI-Runs)** auf isoliertem Branch `fix/v19-25c11-cam-partcache-scale-cut-din912-release`, Basis `b7b7c7560929d12326ecd103507354a55ce7eb04` (Zyklus 19C10); unveröffentlicht / nicht auf `main` gemerged, kein PR, kein Tag oder GitHub-Release; Zyklus 20+ strikt gesperrt; interne kryptografische Siegel ohne externe physikalische Validierung, Offline-only CFD/CAM ohne Fertigungs-/Maschinenfreigabe.
> - Manuelle native Desktop-CAD-Workflows in `hainbuch-app` funktionieren vollständig eigenständig **ohne AI/MCP** (in Zyklus 19C11 um alle 6 Kunden-Mehrteil-Korrekturen erweitert: 13/13 × 3 Steuerungen = **39/39 PASS** Offline-CAM ohne Schwächung der Sicherheitsprüfung, persistenter SHA-256-`PartRebuild`-Disk-Cache mit Live-`tessellate_authoritative`-Provenienz [`48,0×` Core-Speedup `42,36 s -> 0,882 s` / `25,1×` CLI-Subprozess `43,15 s -> 1,722 s` auf `Futterkörper`], `Spindelflansch`-Zeichnungsmaßstab `1:10 -> 1:2` mit kompakter gruppierter 46-Loch-`BOHRUNGSTABELLE` über SVG/PDF/DXF/Desktop-WYSIWYG & CLI-Auto-`A3`, Fail-Closed-Luftschnitt-Sperre [`0,00 mm³`], echte autoritative ISO-Gewinde auf `DIN 912`/`DIN 933`/`DIN 934`, widerspruchsfreie Trennung von `CAD-Pruefung OK` vs. `ENTWURF — noch keine formale Zeichnungsfreigabe` / `FREIGEGEBEN` in CLI & Desktop-GUI inkl. zentraler Version-SSOT `19C11 / v19.25.16-Kandidat`); die optionale Agenten-Schnittstelle bleibt bei exakt **36 typisierten CAD-Werkzeugen** (`crates/hainbuch-agent/src/mcp.rs` unverändert) — siehe [CROSS_PLATFORM_CI_STATUS.md](CROSS_PLATFORM_CI_STATUS.md), [CYCLE19C11_PARTS_CAM_CACHE_THREAD_INTEGRITY.md](CYCLE19C11_PARTS_CAM_CACHE_THREAD_INTEGRITY.md), [CYCLE19C10_SELLING_BLOCKERS_INTEGRITY.md](CYCLE19C10_SELLING_BLOCKERS_INTEGRITY.md), [CYCLE19C9_LIVE_GUI_6BUGS_INTEGRITY.md](CYCLE19C9_LIVE_GUI_6BUGS_INTEGRITY.md), [CYCLE19C8_CUSTOMER_FEM_THREADS_DRAWING_CLI.md](CYCLE19C8_CUSTOMER_FEM_THREADS_DRAWING_CLI.md), [CYCLE19C7_LIVE_GUI_CLI_KERNEL_HARDENING.md](CYCLE19C7_LIVE_GUI_CLI_KERNEL_HARDENING.md), [CYCLE19C6_LIVE_GUI_CLI_HARDENING.md](CYCLE19C6_LIVE_GUI_CLI_HARDENING.md), [CYCLE19C5B_VERSION_SSOT_INTEGRITY.md](CYCLE19C5B_VERSION_SSOT_INTEGRITY.md), [CYCLE19C5_ASYNC_LOADER_EPOCH_INTEGRITY.md](CYCLE19C5_ASYNC_LOADER_EPOCH_INTEGRITY.md), [CYCLE19C4_EMBEDDED_MATERIAL_OVERRIDE_INTEGRITY.md](CYCLE19C4_EMBEDDED_MATERIAL_OVERRIDE_INTEGRITY.md) und [CYCLE19C3_DESKTOP_GUI_HARDENING.md](CYCLE19C3_DESKTOP_GUI_HARDENING.md).

Ab **Version v19.4.0** (und durchgehend gehärtet in den isolierten Entwicklungszyklen 1 bis 19C11 inkl. Zusatzzyklus 18B sowie Zyklen 19B, 19B2, 19B3, 19B4, 19C, 19C2, 19C3, 19C4, 19C5, 19C5B, 19C6, 19C7, 19C8, 19C9 & 19C10 auf Basis `b7b7c756`) stellt Hainbuch CAD neben der nativen manuellen Desktop-GUI eine transaktionale Automationsschicht für KI-Agenten (Antigravity, Claude Code / Claude Desktop, Cursor, OpenCode, Codex und eigene Pipelines) bereit — inklusive Schema-v3-FEM-Modellbindung & eingebautem Zero-Dependency-Tet10-Vernetzer (`NativeConformalTet10`, Zyklus 19C8), `EngineeringEvidenceGraph` mit kryptografischer Integritätsprüfung & ehrlicher OEM-Provenienz (`ManufacturerSpecProvenance`), verlustfreiem 0-ULP-JSON-/`.hcproj`-I/O, STEP-AP242-Semantic-PMI (`StrictLossless`-Gate), `f64`-Floating-Origin-Präzision, assoziativer 2D-Zeichnungsableitung mit standardmäßig sichtbarer `BOHRUNGSTABELLE` (inkl. kompakter Gruppierung & Auto-`A3`-Empfehlung, Zyklus 19C11), gruppierten Lochkreis-Callouts & lokalem OS-Kalenderdatum (`current_local_date_iso()`, Zyklen 19C8/19C9), autoritativen DIN/ISO-Gewinden auf `CircularHolePattern` & Normteil-Toolbox `DIN 912`/`DIN 933`/`DIN 934` (Zyklen 19C8/19C11), persistentem SHA-256-`PartRebuild`-Disk-Cache (Zyklus 19C11), Fail-Closed-Luftschnitt-Sperre (Zyklus 19C11), Baugruppen-/Kontakt-FEM, sicheren 6-Zustands-Baugruppen-Bewegungsstudien (Zyklus 16), Off-Live-gestagedten Konfigurationen & begrenzten RFC-4180-CSV-Design-Tables (Zyklus 17), Fail-Closed-Freiformflächenmodellierung & 21-Stationen-B-Rep-Nahtstetigkeit (Zyklus 18), intrusiver FIFO-OCCT-Kernel-Fairness (`FairOcctMutex` + `BoundedRetireQueue`, Zusatzzyklus 18B), exakter `f64`-B-Rep-FeatureWorks-Bohrungserkennung & Direktbearbeitung (Zyklus 19), CAD-gebundenem Toleranz-Scan & strenger CLI-Integrität (Zyklus 19B), typisiertem `OverallEngineeringVerdict` + echter 3D-B-Rep-GD&T-Bindung + Offline-CAM-Exportsicherheit + autoritativer Gewindetrennung (Zyklus 19B2), kryptografischer Optimizer-Planbindung + Modal+Campbell-/FEM-/CCX-/DFM-/DrawingOnly-PMI-Härtung (Zyklus 19B3), 4-Schichten-OpenFOAM-CFD-Integrität + ISO-10303-STEP-Semantik-Werkstoffprovenienz + 3D-Vektor-/Subspace-Modal-MAC (Zyklus 19B4), atomarer Direktbearbeitung + `250 m`-Schrägbohrung + FairLock-Idle-Reclamation + `E1/E3`-Schließung + Linked-STEP-Provenienz (Zyklus 19C), autoritativer Baugruppen-Werkstoffidentität + inhaltsgebundenem Streaming-SHA-256-STEP-Baugruppen-Cache + autoritativer Per-Leaf-Baugruppen-Kontakt-FEM + gepinntem Linux-Gmsh-`4.15.2`-Packaging & `hainbuch-cli solver-info --json` (Zyklus 19C2), vollständig gehärtetem Desktop-GUI-Startverhalten + nicht-blockierendem Async-Dateiladen + Fail-Closed-STEP/STL-Import (Zyklus 19C3), unveränderlicher `EmbeddedPart`-Override-Trennung + portabler Linux-Fixture-Integrität (Zyklus 19C4), zweistufiger Async-File-Loader-Dokument-/Workspace-Epochenintegrität (Zyklus 19C5), zentraler Single-Source-Kandidatenversion-Metadaten-Synchronisation (Zyklus 19C5B), umfassender Live-GUI-UX-Härtung & Fail-Closed-CLI-FEM-/Modal-Urteilen (Zyklus 19C6), Workspace-weiter `hainbuch_core::version`-SSOT + `O(N)`-STL-Reimport + Export-Fallback + nicht-blockierendem Async-`.hcasm`-Pre-Solve + 3D-PBR-Dark-Theme-Studiobeleuchtung (Zyklus 19C7), eingebautem Zero-Dependency-Tet10-Vernetzer + autoritativen Gewinde-Lochkreisen + standardmäßig sichtbarer 2D-Bohrungstabelle + menschenfreundlicher CLI-UX (Zyklus 19C8), vollständiger Schließung aller 6 Live-Klick-Desktop-GUI-Mängel (Zyklus 19C9), vollständiger Schließung aller 8 Kunden-Verkaufsblocker (Zyklus 19C10) sowie in **Zyklus 19C11** vollständiger Schließung aller 6 Kunden-Mehrteil-Bugs über Core, CLI und Desktop-GUI (bei unveränderten `36` MCP-Tools).

Statt UI-Klicks zu simulieren, steuern KI-Agenten direkt den nativen **OpenCASCADE B-Rep-Kern** über:

1. **`hainbuch-mcp`** — Offizieller **Model Context Protocol (MCP `2024-11-05`)** JSON-RPC-2.0-Server über `stdio` mit **36 typisierten CAD-Werkzeugen**, deterministischer Engineering-Planung & unabhängiger Verifikation, CAD-gebundenem 360°-Toleranz-Sensitivitätsscan (`ToleranceScanIdentity`, `halton_seed`, `calculix_probe`) & Live-Mehrkörper-CalculiX-`ccx`-Solver (`cad_tolerance_scan`), OpenFOAM-CFD-KSS/Windage & Case-Export (`cad_openfoam_cfd`), Closed-Loop-Bauteil-Optimierung mit Dry-Run-`tolerance_plan` & bestätigter PMI-Persistenz (`cad_optimize_part`), Topologie-/Metrologie-/Wuchtgüte-Abfrage, DIN-6935-Blechkonstruktion, ISO-286-Passungen, Modell-Diff, parametrischer DIN/ISO-Normteil-Toolbox, Direktbearbeitung & Deep-Healing, B-Rep-Feature-Erkennung, CSV-Design-Tables, exakter B-Rep-Messung, DFM-Prüfung, Baugruppen-/Kinematik-/CAM-/FEM-Statik-/Thermik-/Beul-/Modal-Pipeline, Multi-Format-Export (`step|iges|stl|brep|obj|gltf`), Dry-Run/Auto-Rollback-Schutz und **eingebettetem Zero-GPU 3D-PNG-Renderer** (`image/png` mit DEFLATE-Kompression, 2× SSAA und `F<id>`-Flächen-Badges).
2. **`hainbuch-cli`** — Fail-Closed Human-First- & `--json`-Kommandozeile (`--human`/`--summary`/`--short` Standard im TTY, `--json` Standard in Pipes, Konflikt Exit `2`) über alle **21 Subkommandos** (`new` [inkl. `--template flange --thread M12x1.5`], `add-thread`, `inspect`, `topology`, `render`, `export`, `assembly` [inkl. `--set-material` & Fail-Closed-BOM/Mass-Report/URDF vs. STEP/STL], `solver-info` [`--human` mit eingebautem Tet10 zuerst, `--json`, `--refresh-probe`], `dfm` [fail-closed + `--report-only`], `verify`, `tolerance-scan`, `openfoam`, `optimize`, `featureworks`, `cam`, `fem` [`--mesher auto|native|tet4|tet10|hex8`], `modal`, `drawing` [standardmäßig mit `BOHRUNGSTABELLE`, optional `--no-hole-table`], `heal`, `direct-edit`, `batch` [Stop-on-Fail bei `OverallEngineeringVerdict != Pass`, `--continue-on-error` blockiert Release-Artefakt-Tools]) mit strengem `CommandSpec`-Flag-Parser (lehnt unbekannte Flags, Tippfehler, Duplikate, fehlende Werte, ungültige Enums/Bereiche und überzählige Positionals vor jeder Dateimutation mit Fehler & Exit `1`/`2` ab; Details in [CYCLE19C8_CUSTOMER_FEM_THREADS_DRAWING_CLI.md](CYCLE19C8_CUSTOMER_FEM_THREADS_DRAWING_CLI.md), [CLI_INTEGRITY_CYCLE19B.md](CLI_INTEGRITY_CYCLE19B.md), [VERDICT_EXPORT_INTEGRITY_CYCLE19B2.md](VERDICT_EXPORT_INTEGRITY_CYCLE19B2.md) & [CYCLE19C2_ASSEMBLY_MATERIAL_FEM_GMSH_INTEGRITY.md](CYCLE19C2_ASSEMBLY_MATERIAL_FEM_GMSH_INTEGRITY.md)) für menschliche Nutzer, Shell-Agenten, Batch-Skripte und CI/CD-Pipelines.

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
| `cad_open` | `.hcad`, `.hcasm`, `.step`/`.stp`, `.iges`/`.igs`, `.brep`, `.stl` oder portables `.hcproj`-Projektpaket öffnen, neu berechnen & externe Linked-CAD-Quellenprovenienz automatisch abgleichen (inkl. ISO-10303-STEP-Semantik-Werkstoffprovenienz, kryptografischer `.pmi.json`-Sidecar-Prüfung, explizitem `UnassignedUnknown` bei fehlendem Werkstoff/Drift/Legacy-`48f0bc81`-Neutralimport und optionalem `confirm_linked_source_refresh` + `material`) |
| `cad_save` | Als `.hcad` oder selbstständiges `.hcproj`-ZIP (mit SHA-256-Manifest) speichern |
| `cad_get_state` | Kompletter Modellzustand: Masse, Volumen, Bounding-Box, SHA-256-Geometrie-Hash, Feature-Baum + DAG, Per-Feature-Rebuild-Profiler (`feature_timings`), B-Rep-Geometrieprüfung (`geometry_audit`), Konfigurationen, 6+ Ebenen, Parameter, `detected_threads`, `detected_knurls`, Diagnosen |
| `cad_inspect_topology` | Exakte 3D-B-Rep-Flächen (inkl. `is_internal` Bohrung vs. Zapfen, `axis_origin` & `adjacency_hash`), Kanten, `detected_threads` & `detected_knurls` filtern (`planar_only`, `cylindrical_only`, `circular_only`, `normal_hint`, `min_y`/`max_y`) |
| `cad_add_ref_plane` | Parametrische Bezugsebene (`offset_angle`, `parallel_to_face`, `midplane_between_faces`, `tangent_to_cylinder`, `through_three_points`) |
| `cad_add_sketch` | 2D-Skizze auf einer der 6 Standardebenen, einer Benutzer-Ebene (`plane_feature_id`) oder einer 3D-Planfläche (`face_id`) inkl. `circle`, **`ellipse`**, **`spline`** (offener/geschlossener B-Spline), `rectangle`, `constrained_rect`, `slot`, `polygon`, `line`, `arc`, Constraints & QR-Solver-DOF-Bericht |
| `cad_edit_sketch` | Bestehende `Sketch`/`SketchOnFace`-Skizze in-place bearbeiten (`add_entities` inkl. **`ellipse`** & **`spline`**, `add_constraints`, `remove_entity_ids`, `set_circle_radius`, `set_rect_dims`, `auto_infer_relations`, Skizzen-Diagnose `auto_repair: true`, 3D-Kantenübernahme `convert_face_id`) inkl. `dry_run` & Auto-Rollback |
| `cad_add_feature` | Alle 3D-Features (`extrude_boss`, `extrude_cut`, `revolve_boss`, `revolve_cut`, `sweep_profile` [mit `spine_points` oder `spine_sketch_3d_id`], `hole_wizard` [inkl. `thread_designation`, `countersink_dia_mm`, `countersink_angle_deg`, `modeled_thread_3d`], `circular_hole_pattern`, `fillet`, `chamfer`, `asymmetric_chamfer`, `shell`, `loft_conic`, `multi_sketch_loft`, `mirror_body`, `sweep_pipe` [mit `spine_points` oder `spine_sketch_3d_id`], **`sketch_3d`** [`lines`, `splines`, `helices`], `draft`, `linear_pattern`, `circular_body_pattern`, `rib`, `ref_axis`, `ref_point`, `boolean_combine`, `import_step`, `thread`, `knurl` [RAA/RGE/RBL/RBR], `groove` [DIN 76/3771], **`text_engrave`** [3D-Gravur/-Prägung mit `text`, `height_mm`, `spacing_mm`, `emboss`, `plane`/`plane_feature_id`/`face_id`], **`thicken_surface`** [Flächen-Verdickung mit `face_id`, `thickness_mm`, `both_sides`], **`fill_patch`** [3D-Grenzflächen-Füllung mit `boundary_3d`, `thickness_mm`], `library_item` [7 DIN/ISO-Normbausteine]) |
| `cad_edit_feature` | Features unterdrücken, DAG-geprüft aktivieren, umbenennen, verschieben/löschen oder Felder ändern (`set_fields`, inkl. `thread`, `knurl`, `groove`, `hole_wizard`, `revolve_cut` & `sweep_profile`) |
| `cad_direct_edit` | Atomare fail-closed Direktbearbeitung & Tiefenheilung auf B-Rep-Flächen: `delete_face` (per-Fläche verifiziertes `BRepAlgoAPI_Defeaturing` ohne Teil-Commit bei unlöschbaren Flächen + kooperatives Cancel), `move_face` (planares, koaxial konisches/verjüngtes ohne gestufte Zylinder oder zylindrisches Versetzen per `offset_mm`, Spitzenüberschreitung & Torus-Deckflächen fail-closed), `split_face` (wasserdichtes Teilen mit Ebene ohne T-Verzweigungen) und `deep_heal` (mehrstufige `ShapeFix`-/`UnifySameDomain`-Reparatur mit `DeepHealReport`) |
| `cad_sheet_metal` | Parametrische **DIN-6935-Blechkonstruktion** (`base_width_mm`, `base_depth_mm`, `thickness_mm`, `bend_radius_mm`, `k_factor`, `flanges` [`pos_x`/`neg_x`/`pos_z`/`neg_z`, `length_mm`, `angle_deg`, `direction: up|down`], `holes`, `sample_bracket`) mit echtem 3D-B-Rep-Körper, exakter 2D-Abwicklung (`FlatPattern2D`) sowie optionalem mehrlagigem **Laser-DXF** (`CUT_OUTER`, `CUT_HOLES`, `BEND_UP`, `BEND_DOWN`, `BEND_TEXT` via `dxf_out_path`) & SVG (`svg_out_path`) |
| `cad_toolbox` | Parametrische **DIN/ISO-Normteil-Toolbox** (`action: list | create_part | add_to_assembly`) für **`din912`** (Zylinderschraube), **`din933`** (Sechskantschraube), **`din934`** (Sechskantmutter), **`din125`** (Unterlegscheibe), **`din7`** (Zylinderstift) und **`din625`** (Rillenkugellager `608`..`6210`) mit `metric_size`, `length_mm`, `diameter_mm`, `code`, `material`, `translation_mm` & `rotation_deg` |
| `cad_set_parameter` | Globale Gleichungen (`GlobalParameter`), Feature-/Skizzen-Bindungen (`ParameterBinding`, z. B. `circle_radius:<eid>`, `rect_w:<eid>`, `constraint:<cid>`), explizite Werkstoffzuweisung (`material`: `UnassignedUnknown -> ExplicitUserAssigned`, an Live-Linked-Quelle gebunden) und explizite Quellen-Refresh-Bestätigung (`confirm_linked_source_refresh: true`) setzen |
| `cad_undo_redo` | Transaktionales Rückgängig / Wiederholen |
| `cad_render_views` | Zero-GPU 3D-Rendering (`quad`, `iso`, `front`, `back`, `top`, `bottom`, `right`, `left`, `section_z`, `section_x`) mit DEFLATE-PNG-Kompression (~20× kleiner), 2× SSAA (`ssaa: true` Standard) und optionalen `F<id>`-Flächen-Badges (`annotate_ids: true`) — liefert inline `image/png` direkt an multimodale KI-Agenten |
| `cad_measure` | Exakte OpenCASCADE-B-Rep-Messung (`BRepExtrema_DistShapeShape`) zwischen Flächen/Kanten (`min_brep_distance_mm`, Witness-Punkte `p1`/`p2`, Flächen-/Achswinkel, Zylinderdurchmesser & Achsabstand) |
| `cad_dfm_check` | Automatisierte Fertigungsprüfung (DFM): Rohteil-Bounding-Box, Buy-to-Fly-Verhältnis, Zerspanungsanteil, interne Bohrungen/Radien, `detected_threads` & `detected_knurls`, Dünnwand-/Tiefloch-/Kleinradius-Risiken, blockierendes `DfmVerdictSummary`-Gesamturteil (`overall_verdict`, `blocking_failed`, `passed`) strikt entkoppelt vom rein beratenden Advisory-Score (`score_is_advisory_only: true`) |
| `cad_featureworks` | Automatische STEP/B-Rep-Feature-Erkennung (Bohrungen, Gewinde, Verrundungen, Fasen, Taschen/Nuten) mit Provenienz-Guard (`FacetedMeshNotAnalyticBRep` blockiert facettierte STL-Netze mit `0` halluzinierten Fasen; ehrliche `ImportedNeutralBRep`-Hinweise für IGES) kombiniert mit detaillierter OCCT-Geometrieprüfung (`validate_geometry_report`: offene Schalen, kurze Kanten `< 0,05 mm`, Sliver-Flächen `< 0,05 mm²`) |
| `cad_design_table` | CSV-Konfigurationstabellen (`export_csv`, `import_csv`, `activate`, `list`) inkl. Parameter-Overrides, `$MATERIAL` und `$SUPPRESS:<FeatureName>` |
| `cad_run_fem` | 3D-FEM-Multiphysik (`analysis_type: "static" | "thermal" | "thermomechanical" | "elastoplastic" | "nlgeom" | "buckling"`, `mesher: auto|tet4|tet10|hex8`) mit strenger Eingabeprüfung (kein stilles Clamping/Fallback auf `grid_resolution`/`fixed_side`/`load_side`), optionalen B-Rep-Flächen-Randbedingungen (`fixed_face_ids`, `load_face_ids`), Direct Sparse $LDL^T$ SPD-Solver, Gmsh-Auflösungsprovenienz (`gmsh_version`, `gmsh_resolved_path`, `gmsh_source`) sowie getrennter `numerical_solve_converged`- vs. `physical_validity`/`overall_verdict`/`safety_release_allowed`-Bewertung (Großverformung `> 5 %`, Fließgrenze, grobes `VoxelHex8` -> niemals grün) |
| `cad_modal_analysis` | Linear-elastische 3D-Modalanalyse (`K u = ω² M u`, `num_modes: 1..6`, `tet10`/`tet4`/`hex8`) mit strenger Eingabeprüfung, `3DContinuumFea`-Provenienz, vorzeichenbehafteter 3D-Vektor-/Subspace-MAC (`ModalVectorFieldSet` + `boundary_degenerate_companions`, Schema v3 versiegelt) + exakter Kuhn-Munkres-Zuordnung, Einzelnetz-`SingleMeshUnverified` (`release_bindable: false`) sowie kombiniertem Modal+Campbell-Fail-Closed-Urteil (`evaluate_combined_modal_campbell_verdict`, physikalische RPM-Grenzen & explizite 3D-vs.-1D-Diskrepanzausgabe) |
| `cad_assembly_run` | 6-DOF-Baugruppen-Solver (`sample_chuck`, `custom`, `open`, `inspect`, inkl. `lightweight`/`use_disk_cache` inhaltsgebundenem SHA-256-LDR-Cache, `component_materials` quellen-SHA-gebundenem Override mit unveränderlichem eingebettetem `PartDocument`, `"component_override"`/`"component_override_source_sha256"`-Ausgabe, strenger `clear`/`material`-Konfliktablehnung & `run_nbody_contact` autoritativer Per-Leaf-N-Körper-Coulomb-Kontakt-FEM ohne Active-Doc-Leckage) mit globaler Nullraum-DOF-Prüfung, `mate_diagnostics`, AABB-Broadphase + OCCT-Kollisionsprüfung, autoritativer Per-Leaf-Werkstoffprovenienz (`all_materials_verified`, `verified_total_mass_grams: null` wenn unverifiziert), rekursiver Stückliste (BOM), `.hcasm`-Export, fail-closed Massenexporten (BOM CSV/JSON, Mass Report, URDF) & nutzbarem Compound-STEP/STL (inkl. Re-Solve nach `lightweight: true`) |
| `cad_motion_study` | Mehrframe-Kinematik-Bewegungsstudie (`rotate_deg` / `translate_mm` entlang beliebiger 3D-Achse) mit exakter OCCT-Kollisions- & Mindestabstandsprüfung pro Frame |
| `cad_cam_generate` | CNC-CAM-Programmierung (Fanuc/ISO `G94 G97`/`G84`, Siemens 840D sl G-Gruppe 15 `G94`/`CYCLE83`/`CYCLE84`/`CYCLE800`, Heidenhain TNC 640 `CYCL DEF 200`/`CYCL DEF 207`/`PLANE SPATIAL` + `M8` mit ISO-Leak-Sperre) mit autoritativem Gewindebohren, interner Bohrungserkennung, Helix-Zirkularfräsen, Gouge-Check, 2.5D-Swept-Capsule-/Dexel-Rohmaterial- & blockweiser Modalzustandsprüfung inkl. `M05`/`M09` vor Werkzeugwechsel & Programmende sowie atomarem Fail-Closed-NC-Export (`0` Bytes bei Kollision/Rohmaterial/Modal-/Verfahrweg-/Stale-Fehler; ausschließlich Offline-Vorprüfung, **keine Maschinenfreigabe**) |
| `cad_drawing_annotate` | ISO-216-Blattformat (`sheet_size: A4|A3|A2|A1|A0`, `orientation: landscape|portrait`), automatische Bohrungstabelle (`show_hole_table`), Einzelheitsansichten (`detail_views`), Hilfsansichten (`auxiliary_views`), manuelle Fertigungsmaße (`manual_dimensions`), Bezugsbuchstaben (`datum_tags`) und alle **12 ISO-GPS-/GD&T-Symbole** (`straightness`, `flatness`, `circularity`, `cylindricity`, `profile_line`, `profile_surface`, `parallelism`, `perpendicularity`, `angularity`, `position`, `concentricity`, `runout`) auf dem aktiven `DrawingDocument` anlegen (inkl. SHA-256-Fingerabdruck-Status) |
| `cad_generate_drawing` | Technische 2D-Zeichnung mit OpenCASCADE-HLR, ISO-216-Formaten (`A4`–`A0`, `orientation: landscape|portrait`), Einzelheitsansichten (`detail_views`), Hilfsansichten (`auxiliary_views`), automatischer Bohrungstabelle (`show_hole_table`), DIN-ISO-6410-1-3/4-Gewindekreisen, DIN-82-Rändel-Callouts, skalierungsunabhängigem Halbschnitt & 45°-Schraffur, ehrlicher Schriftfeld-Masse (`"UNBEKANNT / N/A"` statt `"0.0 g"` bei unverifiziertem/gedriftetem STEP + Fail-Closed-Fertigungsfreigabesperre) sowie voller Parität für Maße/Datums/alle 12 GD&T-Symbole/BOM/Ballons als `svg`, `pdf` oder `dxf` |
| `cad_export` | Multi-Format-Export als `step` (ISO 10303 inkl. semantischer `MATERIAL_DESIGNATION`/`MASS_DENSITY_MEASURE`-Einbettung), `iges`, `stl`, `brep`, `obj` (Wavefront Mesh) oder `gltf` (eigenständiges glTF 2.0 inkl. eingebettetem Base64-Binärpuffer & PBR-Material) mit Pre-Write-Format-Endungs-Prüfung (`validate_export_format_extension` blockiert Konflikte wie `mislabeled.stl` mit `0` Bytes) und SHA-256-Geometrie-Fingerabdruck |
| `cad_iso286_fit` | Exakte ISO-286-1:2010-Passungsberechnung (`nominal_dia_mm`, `hole_zone`, `shaft_zone`) mit Spiel-/Übergangs-/Übermaßpassung und Zeichnungs-Callout |
| `cad_diff_models` | Parametrischer & geometrischer Revisionsvergleich gegen `compare_path` (`.hcad`) oder inline `compare_doc` (Volumen-, Masse-, Bounding-Box-, Feature- & Topologie-Delta) |
| `cad_convert_sheet_metal` | Konvertiert einen aktiven 3D-B-Rep-Körper (inkl. importierter STEP-/IGES-Bleche) automatisch in ein parametrisches DIN-6935-`SheetMetalPart` mit optionalem Laser-DXF-Export |
| `cad_plan_engineering_design` | Deterministischer Engineering-Planer: prüft Anforderungen (`flange`, `shaft`, `bracket`, `housing`, `enclosure`, `custom`), meldet fehlende oder widersprüchliche Maße, berechnet DIN/ISO-Standardwerte und erzeugt ein fertiges `EngineeringSpec` |
| `cad_verify_engineering` | Unabhängige deterministische Engineering-Verifikation des aktiven Modells mit strikter 27-Feld-Schema-Prüfung (`parse_strict_verify_engineering_args`, lehnt Tippfehler/unbekannte/doppelte/falsch typisierte Keys fail-closed ab), `pmi_verification_scope` (`model_and_drawing_annotations` [Default fail-closed `NOT_VERIFIED` bei unprüfbaren `DrawingOnly`-Callouts] vs. `model_pmi_only_concept` [weiterhin `drawing_release_allowed = false`]), Rebuild, B-Rep-Prüfung, **Watertight-Mesh-Qualitätsaudit**, Volumen/Masse/**Trägheitstensor & ISO-1940-1-Wuchtgüte**, **TNP-gebundener 3D-GD&T/Rundlauf-Prüfung** (`require_authoritative_gdt_bindings` + Fail-Closed-`NotVerified` auf Legacy-Heuristik unter Release-Policies), Bounding-Box, DFM, optionalem STEP-Roundtrip, ISO 286 & Statik-/Thermik-/Beul-FEM — liefert typisiertes `OverallEngineeringVerdict` (`PASS`/`FAIL`/`NOT_VERIFIED`/`RELEASE_BLOCKED`), `VerifiedModelBinding` und Korrekturhinweise |
| `cad_tolerance_scan` | **CAD-gebundener 360°-„Angst-Toleranzen“-Sensitivitätsscanner** (`run_tolerance_scan_with_context`, Live-B-Rep-/TNP-/PMI-Zielprüfung `target_binding_reports` gegen ungültige Face-IDs wie `999999`, `ToleranceScanIdentity`, deterministischer `halton_seed`, ausführungsverifizierte `detect_calculix_solver_verified`-CCX-Probe `VerifiedMinimalExecution` vs. `ExecutionProbeFailed`), **Auto-Defeaturing** (`defeature_preview`), **Einzelteil- & Mehrkörper-CalculiX-`.inp`-Export** (`export_calculix`) und **Live-CalculiX-`ccx`-Solver** (`run_calculix` / `full`) mit elastischem Ausmitteln, 1D-`B31`-Schraubenvorspannung (`*PRE-TENSION SECTION`), echtem 2-Körper-`*CONTACT PAIR`, `.frd`-Ergebnisparser, Überbestimmungs-Erkennung und Ampel-Ranking (`GRÜN/GELB/ROT`) |
| `cad_openfoam_cfd` | **OpenFOAM CFD (KSS, Späne & Windage — Offline-1D-Screening & Offline-Case-Entwürfe, kein 3D-CFD-Nachweis)**: 4 strikt getrennte Schichten (`estimation`, `model_validity`, `case_suitability`, `solver_outcome`) + `overall_verdict`, Live-B-Rep-Kandidatenerkennung (`BoltOrFastenerHoleExcluded` schließt Schraubenlöcher aus), explizite Bestätigung (`confirmed_passage_face_ids`, `confirmed_by`, `expected_geometry_brep_sha256`), Fail-Closed-Sperre vor Disk/Launch bei `0` bestätigten Kanälen / veralteter Geometrie / Luft `40 bar` (`Ma >= 0,30`, `BlockedBeforeExport`, `0` Dateien), Offline-Case-Export (`export_case` inkl. `hainbuch_case_manifest.json`) & Solver-Workflow (`run_solver`) |
| `cad_optimize_part` | **Closed-Loop Bauteil-Optimierer** (`snapshot | auto_balance | apply_tolerances | add_kss_channels | tune_parameters`) mit Read-Only-Default (`apply_tolerances` ohne `confirmed_spec_ids` -> `applied=false`, `0` Mutation), unveränderlicher kryptografischer Planbindung (`plan_id`, `plan_fingerprint_sha256`, B-Rep-/Dok-/PMI-/Einheiten-/Policy-Hashes), expliziter Bestätigung (`confirmed_spec_ids` + `plan_fingerprint_sha256` direkt in `doc.pmi_dimensions` + `doc.pmi_tolerance_bindings`, `0` erfundene GD&T-Rahmen, Ablehnung veralteter/funktionaler/`0,50 mm`-Kandidaten), Auto-Rollback, Undo & Live-Sync |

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

# Automatisierte DFM-Fertigungsprüfung (Fail-Closed Exit 1 bei passed != true; --report-only für Berichtspipeline), Verifikation (--pmi-verification-scope) & B-Rep-Feature-Erkennung (JSON)
hainbuch-cli dfm flansch.hcad
hainbuch-cli dfm flansch.hcad --min-wall 1000 --report-only
hainbuch-cli verify flansch.hcad --step-roundtrip --pmi-verification-scope model_and_drawing_annotations
hainbuch-cli featureworks flansch.hcad

# CAD-gebundener Toleranz-Scan (--seed), Read-Only-Optimierungsplan & plan-gebundene bestätigte PMI-Übernahme (--confirm-spec + --plan-fingerprint)
hainbuch-cli tolerance-scan flansch.hcad --seed 42
hainbuch-cli optimize flansch.hcad apply-tolerances
hainbuch-cli optimize flansch.hcad apply-tolerances --confirm-spec <SPEC_ID> --plan-fingerprint <PLAN_SHA256> --out flansch_opt.hcad

# B-Rep-Tiefenheilung & industrielle Direktbearbeitung
hainbuch-cli heal flansch.hcad --out flansch_healed.hcad
hainbuch-cli direct-edit flansch.hcad move_face --face 1 --offset 2.5 --out flansch_moved.hcad
hainbuch-cli direct-edit flansch.hcad delete_face --faces 12,13 --out flansch_defeatured.hcad
hainbuch-cli direct-edit flansch.hcad split_face --face 1 --plane right --plane-offset 0.0 --out flansch_split.hcad

# CAM-NC-Programm generieren (Fanuc, Siemens 840D, Heidenhain TNC)
hainbuch-cli cam flansch.hcad --controller siemens_840d --out flansch.mpf
hainbuch-cli cam flansch.hcad --controller heidenhain --out flansch.h

# OpenFOAM CFD 4-Schichten-Screening & explizite Kanalbestätigung (Offline-1D-Screening / Offline-Case-Entwurf)
hainbuch-cli openfoam flansch.hcad --action analyze --fluid emulsion --pressure-bar 2.0 --confirm-passage-face 7

# Multi-Format-Export (STEP inkl. ISO-10303-Werkstoff, IGES, STL, BREP, OBJ, glTF 2.0; Pre-Write-Format-Endungs-Schutz) & 2D-PDF/DXF-Zeichnung
hainbuch-cli export flansch.hcad flansch.step --format step
hainbuch-cli export flansch.hcad flansch.brep
hainbuch-cli export flansch.hcad flansch.obj
hainbuch-cli export flansch.hcad flansch.gltf
hainbuch-cli drawing flansch.hcad flansch.pdf --sheet A4

# Quadratische Tet10-FEM-Festigkeitsanalyse, Solver-Diagnose & Baugruppen-Material-/Kontakt-CLI ausführen
hainbuch-cli solver-info --json
hainbuch-cli assembly baugruppe.hcasm --set-material 1=Aluminum6061 --run-nbody-contact --export-bom-csv bom.csv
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
