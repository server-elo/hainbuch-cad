# Hainbuch CAD — AI-Agent Integration Guide (`hainbuch-mcp` & `hainbuch-cli`)

Ab **Version 4.1.0** ist Hainbuch CAD vollständig für KI-Agenten (Antigravity, Claude Code / Claude Desktop, Cursor, OpenCode, Codex und eigene Automations-Pipelines) optimiert — inklusive automatischer Mehrachs-ISO-Gewindeerkennung, echten 3D-Gewinden (`thread`), DIN-82-Rändelungen (`knurl`) und DIN-76-/O-Ring-Einstichen (`groove`).

Statt UI-Klicks zu simulieren, steuern KI-Agenten direkt den nativen **OpenCASCADE B-Rep-Kern** über:

1. **`hainbuch-mcp`** — Offizieller **Model Context Protocol (MCP `2024-11-05`)** JSON-RPC-2.0-Server über `stdio` mit **21 typisierten CAD-Werkzeugen**, Topologie-Abfrage, exakter B-Rep-Messung, DFM-Prüfung, Baugruppen-/CAM-/FEM-Tet10-Pipeline, Dry-Run/Auto-Rollback-Schutz und **eingebettetem Zero-GPU 3D-PNG-Renderer** (`image/png` mit DEFLATE-Kompression, 2× SSAA und `F<id>`-Flächen-Badges).
2. **`hainbuch-cli`** — Headless `--json`-Kommandozeile (`new`, `inspect`, `topology`, `render`, `dfm`, `cam`, `export`, `fem`, `drawing`, `batch`) für Shell-Agenten, Batch-Skripte und CI/CD-Pipelines.

---

## 1. Einrichtung in KI-Clients (Copy & Paste)

Baue zuerst die Release-Binaries (oder nutze den Windows-Installer, der `hainbuch-mcp.exe` und `hainbuch-cli.exe` direkt neben `HainbuchCAD.exe` mitliefert):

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

## 2. Alle 21 MCP-Werkzeuge

| Tool | Zweck |
| --- | --- |
| `cad_new_part` | Neues leeres Teil oder `sample_flange` inkl. Werkstoff (`42CrMo4`, `6061`, `304`, `Ti6Al4V`, `Brass`, `POM`) |
| `cad_open` | `.hcad` oder portables `.hcproj`-Projektpaket öffnen & neu berechnen |
| `cad_save` | Als `.hcad` oder selbstständiges `.hcproj`-ZIP (mit SHA-256-Manifest) speichern |
| `cad_get_state` | Kompletter Modellzustand: Masse, Volumen, Bounding-Box, SHA-256-Geometrie-Hash, Feature-Baum + DAG, 6+ Ebenen, Parameter, automatisch erkannte/explizite ISO-Gewinde (`detected_threads`), DIN-82-Rändelungen (`detected_knurls`), Diagnosen |
| `cad_inspect_topology` | Exakte 3D-B-Rep-Flächen (inkl. `is_internal` Bohrung vs. Zapfen & `axis_origin`), Kanten, `detected_threads` & `detected_knurls` filtern (`planar_only`, `cylindrical_only`, `circular_only`, `normal_hint`, `min_y`/`max_y`) |
| `cad_add_ref_plane` | Parametrische Bezugsebene (`offset_angle`, `parallel_to_face`, `midplane_between_faces`, `tangent_to_cylinder`, `through_three_points`) |
| `cad_add_sketch` | 2D-Skizze auf einer der 6 Standardebenen, einer Benutzer-Ebene (`plane_feature_id`) oder einer 3D-Planfläche (`face_id`) inkl. Constraints & QR-Solver-DOF-Bericht |
| `cad_edit_sketch` | Bestehende `Sketch`/`SketchOnFace`-Skizze in-place bearbeiten (`add_entities`, `add_constraints`, `remove_entity_ids`, `set_circle_radius`, `set_rect_dims`, `auto_infer_relations`) inkl. `dry_run` & Auto-Rollback |
| `cad_add_feature` | Alle 3D-Features (`extrude_boss`, `extrude_cut`, `revolve_boss`, `revolve_cut`, `sweep_profile`, `hole_wizard` [inkl. `thread_designation`, `countersink_dia_mm`, `countersink_angle_deg`, `modeled_thread_3d`], `circular_hole_pattern`, `fillet`, `chamfer`, `asymmetric_chamfer`, `shell`, `loft_conic`, `multi_sketch_loft`, `mirror_body`, `sweep_pipe`, `draft`, `linear_pattern`, `circular_body_pattern`, `rib`, `ref_axis`, `ref_point`, `boolean_combine`, `import_step`, **`thread`**, **`knurl`** [RAA/RGE/RBL/RBR], **`groove`** [DIN 76/3771]) |
| `cad_edit_feature` | Features unterdrücken, DAG-geprüft aktivieren, umbenennen, verschieben/löschen oder Felder ändern (`set_fields`, inkl. `thread`, `knurl`, `groove`, `hole_wizard`, `revolve_cut` & `sweep_profile`) |
| `cad_set_parameter` | Globale Gleichungen (`GlobalParameter`) und Feature-/Skizzen-Bindungen (`ParameterBinding`, z. B. `circle_radius:<eid>`, `rect_w:<eid>`, `constraint:<cid>`) setzen |
| `cad_undo_redo` | Transaktionales Rückgängig / Wiederholen |
| `cad_render_views` | Zero-GPU 3D-Rendering (`quad`, `iso`, `front`, `back`, `top`, `bottom`, `right`, `left`, `section_z`, `section_x`) mit **DEFLATE-PNG-Kompression (~20× kleiner)**, **2× SSAA** (`ssaa: true` Standard) und optionalen **`F<id>`-Flächen-Badges** (`annotate_ids: true`) — liefert **inline `image/png`** direkt an multimodale KI-Agenten |
| `cad_measure` | Exakte OpenCASCADE-B-Rep-Messung (`BRepExtrema_DistShapeShape`) zwischen Flächen/Kanten (`min_brep_distance_mm`, Witness-Punkte `p1`/`p2`, Flächen-/Achswinkel, Zylinderdurchmesser & Achsabstand) |
| `cad_dfm_check` | Automatisierte Fertigungsprüfung (DFM): Rohteil-Bounding-Box, Buy-to-Fly-Verhältnis, Zerspanungsanteil, interne Bohrungen/Radien, `detected_threads` & `detected_knurls`, Dünnwand-/Tiefloch-/Kleinradius-Risiken, DFM-Score & Handlungsempfehlungen |
| `cad_run_fem` | Linear-statische 3D-FEM (`auto`, `tet4`, **`tet10`** quadratische 10-Knoten-Tetraeder via Gmsh, `hex8`) mit optionalen **B-Rep-Flächen-Randbedingungen** (`fixed_face_ids`, `load_face_ids`), Spannungstensor-Mittelung, Gleichgewichtsprüfung & Sicherheitsfaktor |
| `cad_assembly_run` | 6-DOF-Baugruppen-Solver (`sample_chuck`, `custom`, `open`, `inspect`) mit globaler Nullraum-DOF-Prüfung, AABB-Broadphase + OCCT-Kollisionsprüfung, rekursiver Stückliste (BOM), Gesamtmasse/Schwerpunkt, `.hcasm`-Export & unexplodiertem Compound-STEP |
| `cad_cam_generate` | CNC-CAM-Programmierung (Fanuc/ISO `G84`, Siemens 840D `CYCLE83`/`CYCLE84`/`CYCLE800`, Heidenhain TNC `CYCL DEF 200`/`CYCL DEF 207`/`PLANE SPATIAL` + `M8`) mit Mehrachs-Gewindebohren, interner Bohrungserkennung, Helix-Zirkularfräsen, Gouge-Check, 2.5D-Swept-Capsule-Sicherheitsprüfung & optionalem NC-Dateiexport |
| `cad_drawing_annotate` | Manuelle Fertigungsmaße (`manual_dimensions`), Bezugsbuchstaben (`datum_tags`) und ISO-1101-GD&T-Rahmen (`gdt_callouts`) auf dem aktiven `DrawingDocument` anlegen (inkl. SHA-256-Fingerabdruck-Status) |
| `cad_generate_drawing` | Technische 2D-Zeichnung mit OpenCASCADE-HLR, DIN-ISO-6410-1-3/4-Gewindekreisen, DIN-82-Rändel-Callouts, skalierungsunabhängigem Halbschnitt & 45°-Schraffur sowie voller Parität für Maße/Datums/GD&T/BOM/Ballons als `svg`, `pdf` oder `dxf` |
| `cad_export` | Fertigungsexport als `step` (ISO 10303), `stl`, `iges` oder `brep` inkl. SHA-256-Geometrie-Fingerabdruck |

---

## 3. Transaktionale Sicherheit (`dry_run` & `auto_rollback_on_error`)

Jedes Modellierungswerkzeug (`cad_add_ref_plane`, `cad_add_sketch`, `cad_edit_sketch`, `cad_add_feature`, `cad_edit_feature`, `cad_set_parameter`) unterstützt:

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

# Automatisierte DFM-Fertigungsprüfung (JSON)
hainbuch-cli dfm flansch.hcad

# CAM-NC-Programm generieren (Fanuc, Siemens 840D, Heidenhain TNC)
hainbuch-cli cam flansch.hcad --post siemens840d -o flansch.mpf
hainbuch-cli cam flansch.hcad --post heidenhain -o flansch.h

# STEP-Fertigungsdatei & 2D-PDF/DXF-Zeichnung exportieren
hainbuch-cli export flansch.hcad flansch.step
hainbuch-cli drawing flansch.hcad flansch.pdf --sheet A4

# Quadratische Tet10-FEM-Festigkeitsanalyse ausführen
hainbuch-cli fem flansch.hcad --mesher tet10 --res 10 --fy -5000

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
  { "tool": "cad_render_views", "args": { "preset": "quad", "output_path": "halterung_quad.png" } },
  { "tool": "cad_export", "args": { "format": "step", "output_path": "halterung.step" } }
]
```
