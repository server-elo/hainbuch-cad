# Hainbuch CAD – Entwicklungs-Roadmap

> **Aktueller Versions- & Branch-Status:**
> - **Letzter veröffentlichter GitHub-Release (`/releases/latest`):** **`v19.2.1`** (`2026-12-24`).
> - **Annotierter Git-Tag & Cargo-Paketversion auf `main`:** Tag **`v19.4.0`** auf `main @ 1fc67a9`, Cargo-Paketversion **`19.4.0`** (`Cargo.toml` unverändert `19.4.0`, **kein veröffentlichtes GitHub-Release**).
> - **Aktueller Entwicklungsstand (Kandidaten-Branch):** **Post-Zyklus-18 Zusatzzyklus 18B (`v19.24.1`-Kandidat auf isoliertem Branch `fix/v19-24b-occt-kernel-contention-integrity`, Basis `b6aacf4`; unveröffentlicht / nicht auf `main` gemerged, kein Tag oder GitHub-Release)**. Nächster geplanter Zyklus: **Zyklus 19 (STEP-Feature-Erkennung)**.
> - Vollständiger Verifikations- und CI-Stand in [CROSS_PLATFORM_CI_STATUS.md](CROSS_PLATFORM_CI_STATUS.md).

Dieses Dokument beschreibt den strukturierten Ausbauplan von **Hainbuch CAD** hin zu einem verlässlichen, nativen mechanischen 3D-CAD-System – konsequent aufbauend auf dem nativen Rust-, OpenCASCADE-, `hainbuch-sketch`- und Desktop-/Web-/KI-Agenten-Kern.

---

## Phase 1 – Stabilität *(Umgesetzt)*

Fundament für verlässliche Geometrie, deterministische Fehlerdiagnose und sicheren Serverbetrieb:

- **OpenCASCADE B-Rep-Validierung & Fehlercodes (`hainbuch-kernel`):**
  - Automatische B-Rep-Prüfung über `BRepCheck_Analyzer` mit automatischem Heilungsversuch (`ShapeFix_Shape`) nach jeder Volumenoperation.
  - Prüfung auf leere Ergebnisse (`E_NULL_SHAPE`), ungültige Topologie (`E_INVALID_SHAPE`), fehlende Volumenkörper (`E_NO_SOLID`) und Nullvolumen (`E_ZERO_VOLUME`).
  - Strukturierte Fehlercodes (`KernelErrorCode`) bis in die Rust-Diagnosen und Thread-sicheres tiefes Kopieren (`BRepBuilderAPI_Copy` via `deep_copy()`).
- **2D-Constraint-Solver mit Rang-Analyse (`hainbuch-sketch`):**
  - Echte Freiheitsgradberechnung über den numerischen **Rang der Jacobi-Matrix** ($\text{DOF} = n - \text{Rang}(J)$, Gauß-Elimination mit Spaltenpivotisierung, zentrale Differenzen).
  - Saubere Trennung zwischen `UnderDefined` (Blau), `FullyDefined` (Schwarz), `OverDefined` (konsistent, aber redundant), `Inconsistent` (widersprüchliche Bedingungen) und `NotConverged` (numerisch nicht konvergiert).
  - Automatische Wiederherstellung der Ausgangsgeometrie bei steigenden Restkosten.
- **Parametrischer Kern & Schema v2 (`hainbuch-core`):**
  - Strukturierte Diagnosen (`Severity::Error | Warning`, `DiagCode`, optional `KernelErrorCode`) inklusive `SolveReport`-Durchreichung an den Nutzer.
  - Keine stillen Fehlschläge mehr: fehlgeschlagene Skizzen blockieren abhängige Extrusionen/Schnitte/Rotationen/Lofts, `ExtrudeCut` verliert keinen Grundkörper bei fehlender Skizze, Counterbore-/Fuse-Fehler und getrennte Solids (`MultipleSolids`) werden sauber gemeldet.
  - Versioniertes `.hcad`-JSON-Schema (`schema_version = 2`) mit automatischer Migration von v1-Dokumenten, Prüfung auf doppelte Feature-IDs und sauberer Ablehnung neuerer Versionen (`UnsupportedVersion`).
- **Abgesicherter Webserver & UI (`hainbuch-web`):**
  - Sperrfreie Rebuilds und OpenCASCADE-Exporte außerhalb des `Mutex` über Revisionsnummern (`request_seq` / `doc_revision` inkl. `X-Hainbuch-Stale`).
  - Verbindungs- und Anfragegrenzen (max. 64 parallele Verbindungen, 4 MiB Body-Limit, 8 KiB Zeilenlimit, max. 100 Header, Lese-/Schreib-Timeouts) sowie konsistente JSON-Fehlerantworten.
  - Farbige Solver-Statusanzeige (inkl. Warnung bei Redundanz und Sperre bei Widersprüchen) sowie Fehler-/Warnung-Markierung direkt im FeatureManager.

---

## Phase 2a – CAD-Kern: Inkrementeller Rebuild & Topological Naming *(Umgesetzt)*

- **Inkrementeller Rebuild (`RebuildCache` & `rebuild_incremental`):** Ketten-Hashing über `(id, suppressed, kind)`, automatische Erkennung des längsten unveränderten Feature-Präfix, `EvalState`-Snapshots per `deep_copy()` (bis zu 512 Einträge) und Rückfall auf sauberen Neuaufbau bei Cache-Bruch.
- **Erweitertes Topological Naming:**
  - OpenCASCADE-Tessellierung liefert zusätzlich Kurven- (`CurveKind`) und Flächentyp (`SurfaceKind`), Tangentenvektoren, Element-Bounding-Boxes und angrenzende Flächennormalen/-typen.
  - Gewichtete Ähnlichkeitsbewertung in `resolve_edges` und `resolve_faces` ohne stilles Raten.
  - Explizite Diagnosen bei Mehrdeutigkeit (`AmbiguousReference`), fehlender Referenz (`MissingReference`) und starker geometrischer Verschiebung (`ReferenceUncertain`).

---

## Phase 2b – Exakter Solver & Skizzen-Beziehungen *(Umgesetzt)*

- **Forward-Mode Automatic Differentiation (`crates/hainbuch-sketch/src/ad.rs`):** Exakte partielle Ableitungen über Dual-Zahlen statt numerischer Differenzen für alle 16 Bedingungstypen.
- **Dünnbesetzte Jacobi-Matrix (`jacobian_sparse`):** Schnelle Normalengleichungs-Akkumulation ($J^T J$ und $-J^T r$), die auch große Skizzen (z. B. 40 verknüpfte Rechtecke / 240 Variablen) im einstelligen Millisekundenbereich löst.
- **Redundanz-Lokalisierung (`redundant_constraints`):** Modifiziertes Gram-Schmidt identifiziert überzählige Bedingungs-IDs und zeigt sie direkt in Diagnose und UI an.
- **Automatische Beziehungen & Fangpunkte:** `infer_relations` (Horizontal, Vertikal, Deckungsgleich, Konzentrisch), `Auto-Bez.`-Werkzeug im Ribbon und interaktive Fangpunkte mit visuellem Fangring im Web-Skizzierer.

---

## Phase 2c – Referenzgeometrie *(Umgesetzt)*

- **Geneigte & versetzte Bezugsebenen (`PlaneRef.angle_deg`, `FeatureKind::RefPlane`):** Rotation um die lokale $u$-Achse nach Versatz entlang der Basisnormalen inklusive Validierung (`|Winkel| < 89,9°`).
- **Bezugsachsen & Bezugspunkte (`FeatureKind::RefAxis`, `FeatureKind::RefPoint`):** Normierte Richtungsvektoren, Nullvektor-Prüfung, 3D-Visualisierung (`RefGeometry`, blaue Standarddarstellung / Hainbuch-Rot bei Selektion) und Achsenauswahl in `CircularBodyPattern`.
- **Skizzieren auf Bezugsebenen:** Jede im FeatureManager erzeugte Bezugsebene lässt sich direkt im PropertyManager zum Skizzieren aktivieren und in der Web-UI mit Ebenen-Winkel bearbeiten.

---

## Phase 3 – Benutzeroberfläche *(Umgesetzt)*

- **Professioneller FeatureManager:** Drag-and-Drop-Reihenfolge, zusammenklappbare Ordner (`FeatureNode.folder` ohne Cache-Invalidierung), Konfigurationsvarianten (`PartConfiguration` mit Snapshot/Wechsel/Löschen), Multi-Selektion (`Strg/Umschalt`) sowie Doppelklick-Umbenennen und Undo/Redo-Verlauf.
- **Direkte 3D-Manipulation & Auswahl:** Ziehbarer 3D-Pfeil-Manipulator im Viewport für `ExtrudeBoss`, `ExtrudeCut`, `RefPlane`, `LoftConic` und `HoleWizard`; mehrfache Kanten- und Flächenselektion inkl. Hover-Hervorhebung (Kanten/Flächen in Rot bzw. Blau-Vorschau).
- **Kontextmenüs & Tastaturkürzel:** Kontextmenüs per Rechtsklick auf Kanten, ebene/zylindrische Flächen, Hintergrund und Modellbaum-Features sowie globale Tastaturkürzel (`F`, `1/2/3/7`, `E`, `P`, `W`, `X`, `S`, `Strg+Z`, `Strg+Y`, `Entf`, `Esc`, `?`) inkl. Übersichtsdialog.

---

## Phase 4 – Baugruppen (Assembly) *(Umgesetzt)*

- **Baugruppen-Dokumentformat (`.hcasm`, `crates/hainbuch-core/src/assembly.rs`):** Mehrkomponenten-Baugruppen mit eingebetteten `.hcad`-Teilen und STEP-Komponenten (`AssemblyDocument`, `AssemblyComponent`, `ComponentSource`).
- **Verknüpfungs-Solver (Mates):** `Rigid`, `Coincident`, `Concentric`, `Distance`, `Revolute` (Drehgelenk) und `Slider` (Schiebegelenk) inklusive Hainbuch-Spannsystem-Vorlage (`TOPlus 65` mit Spannflansch, Spannkopf SK65, Werkstückwelle und Schutzring).
- **Echtzeit-Kollisionsprüfung, Explosion & Stückliste:** OpenCASCADE `BRepExtrema_DistShapeShape` + `BRepAlgoAPI_Common` Schnittvolumen-Messung, Explosionsdarstellung (`exploded_factor`), Stücklisten-Generator (`BOM` inkl. CSV-Export) und Multi-Body-STEP-Export (`TopoDS_Compound`).

---

## Phase 5 – Engineering & Fertigung *(Umgesetzt)*

- **2D-Zeichnungsableitung (`.hcdrw`, `crates/hainbuch-core/src/drawing.rs`):** OpenCASCADE HLR (`HLRBRep_Algo` + `HLRBRep_HLRToShape`) für Vorder-, Seiten-, Drauf- und Schnittansicht (`Schnitt A–A`) inkl. sichtbarer & verdeckter Kanten, automatischer ISO-Hauptbemaßung, GD&T-Toleranzrahmen (ISO 1101), Hainbuch-Schriftfeld sowie nativem **SVG-, Vektor-PDF-1.4- und DXF-Export**.
- **3D-Strukturmechanik / Simulation (FEM, `crates/hainbuch-core/src/fem.rs`):** Automatische 3D-Hexaeder-Vernetzung (`H8`-Elemente via `BRepClass3d_SolidClassifier`), lineare 3D-Elastizität mit flächengewichteten Lasten, Jacobi-vorkonditioniertem Conjugate-Gradient-Solver (PCG), Von-Mises-Vergleichsspannung, Verformungsfeld und Sicherheitsfaktor-Farbskala direkt im 3D-Viewport.
- **CAM & Fertigungsübergabe (`crates/hainbuch-core/src/cam.rs`):** Werkzeugbibliothek (5 Werkzeuge mit werkstoffabhängigen Schnittdaten), 2,5D-Plan- und Konturfräsen, automatische Bohrungserkennung mit `G83`-Bohrzyklen, 3-Achs-Abzeilen auf dem B-Rep-Netz, 5-Achs-3+2-Anstellung (`G68.2` / `A`/`B`) für geneigte Flächen, animierte 3D-Werkzeugsimulation und DIN/ISO-**G-Code-Export (`.nc`)**.

---

## Release 3.0 – Professioneller Desktop-CAD-Workflow *(Umgesetzt)*

- **Modulare Desktop-Architektur (`crates/hainbuch-app/src/`):** Saubere Trennung in `document/` (atomares Transaktions-/Undo-System, Crash-Recovery), `viewport/` (NaN-freier AABB-BVH, `SelectionEngine`, View Cube, echte OpenCASCADE-Schnittflächen, Multi-Selektion + Ghost-Preview wgpu-Renderer), `commands/` (`PendingFeatureCmd` mit Live-Vorschau, interaktive `SketchEditorState`), `ui/` (separater linker hierarchischer FeatureManager + rechter PropertyManager + Ribbon + Statusleiste + Dialoge) und `workspaces/`.
- **Interaktiver 2D-Maus-Skizzierer (`hainbuch-sketch` + `workspaces/sketch_2d.rs`):** Linie/Kette, Mittellinie, 2-Punkt-Rechteck, Kreis (M+R), 3-Punkt-Bogen, Langloch, Power-Trim an Schnittpunkten, Verlängern, Teilen, Live-Ziehen mit Echtzeit-Solver, Intelligente Bemaßung, Fang-Engine (Ursprung, Endpunkt, Mittelpunkt, H/V-Inferenz, Raster) und parametrischer Farbstatus (Blau/Schwarz/Rot).
- **Portables Projektpaket `.hcproj` (`crates/hainbuch-core/src/project.rs`):** Standard-ZIP-Container mit `manifest.json` (SHA-256-Prüfsummen), `parts/*.hcad`, eingebetteten `imports/*.step`, `drawings/*.hcdrw`, `assembly/*.hcasm` und `history/revisions.json`.
- **Echte OpenCASCADE-Schnittansicht (`BrepSolid::section_half_space`):** Wasserdichter geschnittener B-Rep-Körper mit echten geschlossenen, schraffierten Schnittflächen (inkl. hohler Bohrungen), 2 gleichzeitigen Schnittebenen und Schnitt-Vorlagen.

---

## Release 3.1 – 6 Parametrische Referenzebenen, Dynamisches 3D-Ebenen-Rendering & View-Cube-Upgrade *(Umgesetzt)*

- **Alle 6 Standard-Referenzebenen (`BasePlane::ALL_SIX`):** `Vorne (+Z)`, `Hinten (-Z)`, `Oben (+Y)`, `Unten (-Y)`, `Rechts (+X)` und `Links (-X)` als exakte rechtshändige Koordinatensysteme (`u × v == n`) mit individueller Sichtbarkeitssteuerung (`PartDocument::standard_plane_visibility`), Auswahl und Kontextmenü.
- **Parametrische Benutzer-Ebenen & DAG-Kette (`RefPlaneDef` + `Sketch.plane_feature_id`):**
  - Drei konstruktive Modi: `OffsetAngle` (verkettbar auf Standard- oder andere `RefPlane`-Features), `ParallelToFace` (topologie-verfolgte Planfläche + Abstand) und `ThroughThreePoints` (mit Kollinearitätsprüfung).
  - Skizzen speichern optional `plane_feature_id` dauerhaft; Änderungen an übergeordneten Ebenen kaskadieren automatisch auf Skizzen und 3D-Volumenkörper, und der DAG schützt vor ungültigem Löschen, Verschieben oder Unterdrücken.
- **Dynamisches 3D-Ebenen-Rendering & 3D-Picking (`viewport/renderer.rs` + `picking.rs`):**
  - Ersetzt statische Ebenen durch dynamische, automatisch auf das Modell skalierte GPU-Linien- und transluzente Flächen-Buffer aus `RebuildOutput::resolved_planes` inkl. `+N`-Normalenpfeilen, 2D-Beschriftungen, Live-Vorschau beim Erstellen und 3D-Klick-/Rechtsklick-Interaktion.
- **Kamera & 26-Zonen-View-Cube (`viewport/camera.rs` + `view_cube.rs`):**
  - Perspektive / Orthografisch (`Taste O` / View-Cube), Orbit-Drehpunkt auf Auswahl (`Taste P` / HUD), persistent gespeicherte Ansichten (`PartDocument::saved_views` in `.hcad`/`.hcproj`) sowie interaktiver 26-Zonen-View-Cube (6 Flächen, 12 Kanten, 8 Ecken).
- **Release 3.1.1 — Ebenen-Feinschliff & Performance *(Umgesetzt)*:**
  - 2-Achsen-Drehung (`rotated_uv`), symmetrische Mittelebene (`MidplaneBetweenFaces`), exakte OCCT-Zylinder-Tangentialebene (`TangentToCylinder`), Auswahlfilter `PlanesOnly` (`Taste E` + `Tab`-Wechsel bei Überlagerung), überlappungsfreie Ebenen-Beschriftungen mit `[REF]`-Kennzeichnung & eigenem Schalter sowie gecachte Zero-Tessellation-Vorschau in `PendingFeatureCmd`.

---

## Release 3.2 – KI-Agenten-Plattform, Aufgeräumte UX & CAD-Zuverlässigkeit *(Umgesetzt)*

- **KI-Agenten-Schnittstelle (`crates/hainbuch-agent/`):**
  - Offizieller **MCP `2024-11-05` JSON-RPC-2.0-Server (`hainbuch-mcp`)** mit 15 typisierten CAD-Werkzeugen, Topologie-Filterabfrage (`cad_inspect_topology`), transaktionalem `dry_run` + `auto_rollback_on_error` sowie **Zero-GPU 3D-Software-Renderer (`render.rs`)** mit inline `image/png` (4-Ansichten-Quad, Einzelansichten & echte OpenCASCADE-Halbschnitte).
  - Headless `--json`-CLI (`hainbuch-cli`: `new`, `inspect`, `topology`, `render`, `export`, `fem`, `drawing`, `batch`) + `AGENTS.md` & `docs/AI_AGENT_GUIDE.md` + automatisches Windows-Installer-Bundling (`hainbuch-mcp.exe`, `hainbuch-cli.exe`).
- **Aufgeräumte Desktop-CAD-Bedienung & Navigation:**
  - Kompakte Menüleiste, strikter Schutz bestehender Skizzen (`active_sketch_id`) und direktes 3D-Drehen/Zoomen per Maus & Mac-Trackpad.
- **5 Strenge CAD-Zuverlässigkeits-Fixes:**
  - Sofortiger Abbruch bei fehlgeschlagenen Linear-/Kreismuster-Instanzen (inkl. Instanznummer & `<= 256`-Schutz), kein stiller ID-Fallback bei `RefPlane`-Vorschau, explizite Flächenauswahl für `Shell` & `Skizze auf Fläche` sowie vollständige `NaN`/`Inf`/Grenzwert-Validierung über `hainbuch-sketch`, `hainbuch-core` und `occt_bridge.cpp`.

---

## Release 4.0 – Top-Industrie-Upgrade *(Umgesetzt)*

Umfassende Härtung und industrielle Aufrüstung über alle 6 Crates (Kernel, 2D-Solver, Parametrischer Kern, Baugruppen, Zeichnung, FEM, CAM, Desktop-App & KI-Agenten-Plattform):

- **OpenCASCADE-Kernel-Härtung & neue Industrie-Geometrie (`hainbuch-kernel`):**
  - Vollständige Thread-Sicherheit durch durchgängige `g_occt_kernel_mutex`-Absicherung und `Standard_Failure`-Fehlerbehandlung über alle OCCT-Operationen (verifiziert im 16-Thread-Stresstest mit 0 Fehlern), sauberes Fehlercode-Mapping (`E_BOOLEAN_FAILED`, `E_INVALID_PARAM`, `E_OP_FAILED`) ohne Prefix-Leaks und Naht-/Degenerations-Schutz in `apply_chamfer_two_dist`.
  - Zylindrische Konkavitäts-Erkennung (`FaceInfo::is_internal` & `axis_origin`) zur exakten Unterscheidung zwischen Innenbohrungen und Außenzapfen, exakte B-Rep-Minimalabstands- & Winkelmessung (`BrepSolid::measure_faces_distance` via `BRepExtrema_DistShapeShape`) sowie beliebige 3D-Profil-Sweeps (`BrepSolid::sweep_polygon` via `BRepOffsetAPI_MakePipeShell`).
- **2D-Sketch-Solver der nächsten Generation (`hainbuch-sketch`):**
  - Zusammenhängende Komponentenzerlegung (`DisjointSet`) + zeilenäquilibrierte gedämpfte **Householder-QR-Lösung** (ohne $J^T J$-Konditionsverlust), spaltenpivotisierte QR-Rang-Analyse und 2-Pass-MGS-Redundanzlokalisierung (100 Rechtecke / 600 Variablen in < 0,5 s).
  - Singularitätsfreie `Real::atan2`-Winkel- und geglättete Tangential-Constraints, starre `Arc`-Radiengleichheit, ehrliche `Rectangle`/`Slot`-Validierung, deckungsgleiche Union-Find-Profil-Extraktion (`extract_profiles`) und Parameter-Bindungs-Hooks (`set_circle_radius`, `set_rectangle_dims`, `set_slot_dims`, `apply_named_dimensions`).
- **Parametrischer Kern, Baugruppen & Projekt-Pakete (`hainbuch-core`):**
  - Dynamische `through_all`-Tiefe aus der Bauteil-Diagonalen (schneidet auch 2000-mm-Bauteile vollständig), gecachte Grob-Tessellierung in `EvalState`, Inhalts-Hashing externer `ImportedStep`-Dateien für `RebuildCache`, vollständige globale Parameter-Bindungen (inkl. Skizzenmaße auf `sample_hainbuch_flange`), DAG-geschütztes Wiederaktivieren (`set_feature_suppressed_checked`) sowie neue 3D-Features **`FeatureKind::RevolveCut`** und **`FeatureKind::SweepProfile`**.
  - Globale RREF-Jacobi-Nullraum-DOF-Analyse in `assembly.rs` (unfixierte 2-Teile-Kette meldet ehrlich 6 offene Freiheitsgrade), AABB-Broadphase vor OCCT-Kollisionsprüfung, unexplodierter `compound_solid`-STEP-Export, rekursive `SubAssembly`-Stücklisten sowie `.hcproj`-Einbettung von Baugruppen-STEPs.
- **CAM, 2D-Zeichnungs-Parität & Quadratische Tet10-FEM (`hainbuch-core`):**
  - **CAM:** Konkave Bohrungserkennung über `FaceInfo::is_internal` + ≥270°-Bogenfilter, Helix-Zirkularfräsen (`HELIX-ZIRKULARFRAESEN`) für Großbohrungen, OP4-Kugelfräser mit Normalen-Versatz + Drop-Cutter-Gouge-Schutz sowie echte 3+2-Schwenkplanes auf lokalem `(u, v, n)`-Rahmen mit nicht-trivialen Winkeln in Siemens `CYCLE800` und Heidenhain `PLANE SPATIAL` + `M8`.
  - **Zeichnungen:** Skalierungsunabhängiger Halbschnitt (`section_half_space`), echte 45°-ISO-Schnittschraffur über **SVG, PDF und DXF**, vollständige PDF/DXF-Parität für manuelle Maße, Bezüge, GD&T, Stückliste, Ballons mit Bezugslinien (echte DXF-`CIRCLE`/`TEXT`-Entitäten) und Mittellinien sowie echter Baugruppen-Werkstoff & Fingerabdruck.
  - **FEM:** Exakte Außenflächen-Filterung (`count == 1`) für Tet4/Tet10-Flächenlasten, explizite B-Rep-Flächen-Randbedingungen (`fixed_face_ids`, `load_face_ids`), quadratische 10-Knoten-Tetraeder **`FemMesherKind::ConformalTet10Gmsh`** (`gmsh -3 -order 2`, 4-Punkt-Gauss-Quadratur, Timoshenko-Kragbalken < 10 % Fehler), 6-Komponenten-Spannungstensor-Mittelung, globaler Nearest-Node-Fallback und PCG-Budget 2500 Iterationen.
- **Desktop-App 4.0 mit GGX-PBR, 3D-Overlays & Non-Blocking UX (`hainbuch-app`):**
  - `wgpu`-GGX-Cook-Torrance-PBR-Shader mit Studio-Fresnel-Umgebungsreflexion, Hemisphären-AO und nativer 3D-FEM-Von-Mises-Heatmap + 3D-CAM-Werkzeugweg-Overlay direkt im Haupt-Viewport (strikt Naga-validiert).
  - Sanfte Ease-in-out-Kameraübergänge, interaktive 3D-Zieh-Gizmos (`Extrude`/`RefPlane`/`SectionView`), korrigierte Parameter-Undo-Snapshots, PID-isoliertes Crash-Autosave mit Beenden-Bestätigung, ruckelfreies 2D-Zeichnungs-Ansichtsverschieben, gedrosselte Ghost-Vorschau, nicht-blockierender FEM-Hintergrund-Worker sowie Desktop-Integration für **Tet10**, B-Rep-Flächen-Randbedingungen, **Rotationsschnitt** und **Profil-Sweep**.
- **KI-Agenten-Plattform 4.0 (21 MCP-Tools & komprimiertes 2×-SSAA-Rendering, `hainbuch-agent`):**
  - Pure-Rust RFC-1950/1951-DEFLATE-PNG-Encoder (~20× kleinere PNGs), vollständiger ASCII-5×7-Font, **2× SSAA** und **`annotate_ids`-Flächen-Badges (`F<id>`)** direkt im Zero-GPU-Renderer.
  - Ausbau von 15 auf **21 MCP-Tools** (`cad_edit_sketch`, `cad_measure`, `cad_dfm_check`, `cad_assembly_run`, `cad_cam_generate`, `cad_drawing_annotate`).

---

## Release 4.1 – ISO-Gewinde (Innen/Außen), DIN 82 Rändeln, Einstiche & 5-Zonen-Desktop-UI *(Umgesetzt)*

- **Echte 3D-OpenCASCADE-Gewinde, Rändelungen & Einstiche (`hainbuch-kernel`):**
  - `BrepSolid::apply_helical_thread`: Analytische 3D-Helix (`Geom_CylindricalSurface` + `Geom2d_Line`) mit ISO-68-1-/DIN-13-60°-Trapezprofil für Innen- und Außengewinde (Rechts- & Linksgewinde, Anlauf-/Auslauf-Überstand, 30-Gang-Schutz, wasserdichte `BRepCheck_Analyzer`-Prüfung).
  - `BrepSolid::apply_knurl`: Echte 3D-DIN-82-Rändelgeometrie für `RAA` (achsparallel), `RGE` (Kreuzrändel ±30°), `RBL` (-30°) und `RBR` (+30°) über gebündelte `TopoDS_Compound`-Fräswerkzeuge.
  - `BrepSolid::apply_revolved_groove`: 360°-Rotationseinstiche für DIN-76-Gewindefreistiche und DIN-3771-O-Ring-Nuten (außen & innen).
- **ISO-261-/DIN-13-/ISO-228-/DIN-82-/DIN-76-Datenbank & automatische Mehrachs-Gewindeerkennung (`hainbuch-core/src/threads.rs`):**
  - Vollständige Normtabelle (`ISO_THREAD_SPECS`: Regelgewinde `M2`..`M36`, Feingewinde `M6x0.75`..`M30x1.5`, Rohrgewinde `G1/8`..`G1/2`) mit exakten DIN-336-Kernlochdurchmessern, DIN-EN-20273-Durchgangslöchern, 90°-Senkdurchmessern und DIN-76-Freistichmaßen sowie `KnurlPattern` (`DIN82_PITCHES_MM`, Callouts wie `RGE 0,8 DIN 82`).
  - Koordinatenunabhängige Mehrachs-Erkennung (`recognize_threads_from_mesh`) auf X-, Y-, Z- und beliebigen geneigten 3D-Achsen sowie neue parametrische Features **`FeatureKind::Thread`**, **`FeatureKind::Knurl`** und **`FeatureKind::Groove`** + erweitertes **`FeatureKind::HoleWizard`**.
- **2D-Zeichnungsableitung nach DIN ISO 6410-1 & Mehrachs-CAM-Gewindebohren (`drawing.rs`, `cam.rs`):**
  - Automatische Darstellung dünner **270°-(3/4)-Gewindekreise** nach DIN ISO 6410-1 mit `M8`/`M8 LH`- und DIN-82-Rändel-Callouts in **SVG, PDF und DXF**.
  - Neue CAM-Operation **OP 3C: GEWINDEBOHREN** für vertikale und horizontale Innengewinde mit synchronisiertem Steigungsvorschub (`F = S * P`) für Fanuc (`G84`), Siemens 840D (`CYCLE84` + `CYCLE800`) und Heidenhain TNC (`CYCL DEF 207` + `PLANE SPATIAL`).
- **5-Zonen-Desktop-UI (`hainbuch-app`):**
  - Klassische Menüleiste (`Datei | Bearbeiten | Ansicht | Einfuegen | Extras | Fenster | Hilfe`), gruppierter CommandManager, einklapp- & skalierbarer FeatureManager (inkl. Drag-and-Drop-Reihenfolge & ziehbarer Rollback-Leiste) und PropertyManager, heller Studio-Viewport mit HAINBUCH-Rot-Selektion / CAD-Blau-Hover, Mittelmaustasten- + Mac-Trackpad-Navigation sowie dauerhafte Statusleiste mit Live-3D-Koordinaten.

---

## Release 4.2 – Erweiterter CAD-Workflow, Kernel-Selbstheilung, B-Rep-Feature-Erkennung, Modalanalyse & 25 MCP-Tools *(Umgesetzt)*

- **OpenCASCADE-Kernel-Selbstheilung, exakte 3D->2D-Projektion & Geometrieprüfung (`hainbuch-kernel`):**
  - 4-stufige Boolean-Selbstheilung (`run_boolean_with_healing<Op>` für `boolean_fuse`/`boolean_cut`/`boolean_common`: `fuzzy = 1e-5` -> `1e-4` -> `5e-4` -> `ShapeFix_Shape` auf Tiefenkopien + `5e-4`) mit automatischer Ablehnung degenerierter Sliver (`< 1e-5 mm³`).
  - Exakte analytische 3D-zu-2D-Projektion (`BrepSolid::project_face_boundary_2d` & `project_edges_to_plane_2d` -> `ProjectedCurve2D::{Line, Circle, Arc3Pt}`) für „Elemente übernehmen“ (Convert Entities) sowie detaillierte B-Rep-Geometrieprüfung (`validate_geometry_report` -> `GeometryAuditReport`).
- **Skizzen-Diagnose Auto-Repair & 3D-Kurven-Importer (`hainbuch-sketch`):**
  - Automatische Konflikt- & Redundanzreparatur (`Sketch2D::suggest_repairs` & `auto_repair`) sowie `Sketch2D::add_projected_entities` mit Endpunkt-Verschmelzung (`1e-3 mm`) für geschlossene 2D-Konturen.
- **Profiler, CSV-Konfigurationstabellen, Norm-Bibliothek, B-Rep-Feature-Erkennung, Modalanalyse & Kinematik (`hainbuch-core`):**
  - **Leistungsbewertung (`FeatureTiming`) & Geometrieprüfung (`geometry_audit`)** direkt auf `RebuildOutput` sowie per-Konfiguration Parameter- & Werkstoff-Overrides.
  - **CSV-Konfigurationstabellen (`design_table.rs`):** `export_configurations_csv` & atomar validierendes `import_configurations_csv`.
  - **DIN/ISO-Norm-Konstruktionsbibliothek (`library.rs`):** 7 sofort einfügbare Normbausteine (`din6885_keyway`, `din3771_oring_groove`, `din76_thread_undercut`, `iso4762_m8_cbore`, `iso4762_m10_cbore`, `bolt_circle_6x_m8`, `din82_knurl_rge08`).
  - **STEP/B-Rep-Feature-Erkennung (`recognize_brep_features`):** Automatische Erkennung von Bohrungen, ISO-Gewinden, Verrundungen, Fasen und Taschen/Nuten inkl. eingebettetem `GeometryAuditReport`.
  - **Baugruppen-Mate-Diagnose, Baugruppen-Features & Kinematik-Bewegungsstudie (`assembly.rs`)**, **Zeichnungs-Explosionsansichten & Schriftfeld-Vorlagen (`drawing.rs`)** sowie **FEM-Modalanalyse (`run_modal_analysis`, 1..6 Eigenmoden in Hz)**.
- **KI-Agenten-Plattform 4.2 — 25 MCP-Tools (`hainbuch-agent`):**
  - Ausbau auf 25 MCP-Tools inkl. B-Rep-Feature-Erkennung, `cad_design_table`, `cad_modal_analysis` und `cad_motion_study`.

---

## Release 4.3 – Natives Desktop-CAD-Bedienpaket *(Umgesetzt)*

- **Heads-Up-Ansichtsleiste & Kameraverlauf (`viewport/heads_up.rs`, `camera.rs`):** Transluzente schwebende Ansichtsleiste oben mittig im 3D-Viewport inkl. begrenztem 24-Schritte-Kameraverlauf („Vorherige Ansicht“ via `Alt+Links`).
- **Auswahl-Breadcrumbs (`viewport/breadcrumbs.rs`):** Interaktive Selektions-Hierarchie oben links im Viewport (`Bauteil > Volumenkörper > Feature > Ebene > Fläche > Kante`).
- **Vereinheitlichter linker 4-Tab-Manager (`ui/manager_tabs.rs`):** Nahtloser Wechsel zwischen **FeatureManager**, **PropertyManager**, **Konfigurations-Manager** und **Toleranz-Manager** mit automatischem Umschalten bei Feature-Befehlen und umschaltbarem klassischem Split-Modus.
- **Einklappbarer rechter Aufgabenbereich (`ui/task_pane.rs`):** Schneller Zugriff auf DIN/ISO-Norm-Konstruktionsbibliothek, Projekt-Dateiexplorer und 8 Live-PBR-Erscheinungsbilder.
- **Direktes 3D-Overlay-Lineal & XYZ-Triade (`viewport/gizmos.rs`):** Interaktives 2D-Ziehlineal beim Feature-Ziehen (`1 mm` / `Umschalt 5 mm` / `Alt 0,1 mm` Rasterung) plus 3-Achs-XYZ-Triade.
- **Kontextabhängiger CommandManager & Mausgesten (`ui/ribbon.rs`, `viewport/gestures.rs`):** Zustandsbewusste Ribbon-Hervorhebung sowie 4-/8-Richtungs-Mausgesten-Rad bei gezogenem Rechtsklick (unter Beibehaltung des kurzen Rechtsklick-Kontextmenüs).

---

## Release 4.4 – Industrieller CAD-Kern 2.0 & Direkte B-Rep-Bearbeitung *(Umgesetzt)*

- **OpenCASCADE Boolean Engine 2.0 (`hainbuch-kernel`):**
  - Nicht-destruktive parallele Booleans (`SetNonDestructive(true)` + `SetRunParallel(true)`), Multi-Body-Batch-Booleans (`TopTools_ListOfShape`), Single-Pass-Batch-Muster sowie volumen- und gültigkeitsgeprüftes `ShapeUpgrade_UnifySameDomain`.
  - Erweiterte Tiefenheilungs-Pipeline (`ShapeFix_Shape` -> `ShapeFix_Wireframe` -> geprüftes `ShapeFix_FixSmallFace` -> geprüftes `UnifySameDomain`) mit strukturiertem `DeepHealReport`.
  - Adaptive `IMeshTools_Parameters`-Tessellierung und deterministischer FNV-1a-`FaceInfo::adjacency_hash` für noch stabileres Topological Naming.
- **Industrielle Direktbearbeitung (Kernel, Core, Desktop-UI, CLI & MCP):**
  - **`DeleteFace`** via `BRepAlgoAPI_Defeaturing` (entfernt Bohrungen, Verrundungen und Taschen und heilt angrenzende Flächen nahtlos).
  - **`MoveFace`** (planares Verschieben mit Live-3D-Ziehlineal und zylindrische Radiusänderung).
  - **`SplitFace`** via `BRepAlgoAPI_Section` + `BOPAlgo_Splitter` (wasserdichter Einzelkörper ohne T-Verzweigungen).
  - **`DeepHeal`**-Feature und 1-Klick-Heilung direkt aus der Geometrieprüfung.
- **KI-Agenten-Plattform 4.4 — 26 MCP-Tools (`hainbuch-agent`):**
  - Neues MCP-Tool `cad_direct_edit` sowie die neuen CLI-Befehle `hainbuch-cli heal` und `hainbuch-cli direct-edit`.
- **100 % reines Hainbuch-CAD-Branding:** Vollständige Bereinigung aller UI-Texte und Installer-Metadaten auf durchgängige Hainbuch-CAD-Terminologie.

---

## Release 4.5 – Multi-Format-CAD-I/O, 100 % Offline Web-CAD, Cross-Platform-Releases & Open-Source-Governance *(Umgesetzt)*

- **Vollständige Open-Source-Lizenzierung & Repository-Governance:**
  - Duale Lizenzierung (`LICENSE-MIT`, `LICENSE-APACHE`), `THIRD_PARTY_NOTICES.md` (OCCT LGPL-2.1 mit OCCT-Ausnahme, Gmsh GPL-2.0-or-later inkl. Written Source Offer, vendortes Three.js MIT, Visual C++ Redistributable CRT, Rust-Crates), `SECURITY.md`, `CONTRIBUTING.md`, `rust-toolchain.toml`, `CHANGELOG.md`, GitHub-Vorlagen und Dependabot.
- **Erweitertes Multi-Format-CAD-I/O (`hainbuch-kernel`, `hainbuch-core`, `hainbuch-app`, `hainbuch-agent`):**
  - **Import:** Native Unterstützung für `.IGES`/`.IGS`, `.BREP` und wasserdichte `.STL`-Netze zusätzlich zu `.STEP`/`.STP`, `.hcad` und `.hcproj`.
  - **Export:** Neuer Export nach Wavefront **`.OBJ`**, eigenständigem **glTF 2.0 (`.gltf`)** und **`.BREP`** in Desktop-GUI, `hainbuch-mcp` (`cad_export`) und `hainbuch-cli`.
- **100 % Offline Web-CAD & HTTP-API-Testsuite (`hainbuch-web`):**
  - Lokales Vendoring von `three@0.168.0` unter `crates/hainbuch-web/web/vendor/three/`, direkt per `include_str!` eingebettet — null externe CDN-Zugriffe für abgeschottete Werks- und Intranet-Umgebungen.
  - Umfassende HTTP-API- & Offline-Asset-Integrationstests.
- **Plattformübergreifende Release-Pipeline & Windows-Dateizuordnungen:**
  - Einheitliche Versionierung (`4.5.0`) über alle 6 Crates, dynamische Release-Notes aus `CHANGELOG.md`, automatisierte Builds für **Windows** (Setup `.exe` mit `.hcad`/`.hcasm`/`.hcdrw`/`.hcproj`-Dateizuordnungen & offiziellem VS-Redist-CRT + Portable `.zip`), **macOS** (portables `.dmg` mit gebündelten & ad-hoc-signierten OCCT-Dylibs & `HainbuchCAD.icns`), **Linux** (`.tar.gz` inkl. `.desktop`-Datei) und `SHA256SUMS.txt`.
  - CI-Härtung mit `Swatinem/rust-cache@v2` und dediziertem `cargo clippy --workspace --all-targets`-Lint-Job sowie Beispiel-Bauteile unter `examples/`.

---

## Releases 4.6.0 – 4.8.1 – Security-Härtung, Portable Distribution, Clean Startup & 92 Vektor-Icons *(Umgesetzt)*

- **Release 4.6.0 – Web-/MCP-/Archiv-Sicherheit & CLI-Dateistart:**
  - Strenge Loopback-`Host`-Prüfung, Slowloris-Schutz (15 s Deadline) und SVG-Sanitizer in `hainbuch-web`, optionales `--workspace-root`-Sandboxing & JSON-RPC-2.0-Protokollvalidierung in `hainbuch-mcp`, `.hcproj`-ZIP-Bomb-Schutz (128 MiB + DEFLATE) und Gmsh-Timeout in `hainbuch-core`.
  - Direkter CLI-Dateistart (`HainbuchCAD <file>`), vollständige Lizenztexte (`LICENSE-LGPL-2.1`, `LICENSE-GPL-2.0`), `hainbuch-web`-Export-Parität (`OBJ`, `glTF`, `POST /api/import`), Null-Clippy-Status und NSIS-Härtung (`SetShellVarContext all`, explizite Uninstall-Dateiliste).
- **Release 4.7.0 – Solver-/FEM-/CAM-Zuverlässigkeit & Portable Linux `DT_RUNPATH`:**
  - Totale Winkelordnung in `extract_profiles`, gehärteter Tet4/Tet10/Hex8-FEM-Kernel, 3+2-Postprozessor-Prüfungen (Fanuc/Siemens/Heidenhain), exakte Swing-Twist-Zerlegung für `MateKind::GearRatio`, vereinheitlichtes Datei-Öffnen & Overlay-Cleanup in `hainbuch-app`, `patchelf`-gebündelte Linux-Distribution mit `$ORIGIN/../lib` (`ldd`-geprüft ohne `LD_LIBRARY_PATH`) sowie `otool -L`-Prüfung auf macOS.
- **Release 4.8.0 – Sauberer Leeres-Teil-Start, Skizzenebene ändern & 92 Vektor-Icons:**
  - Start direkt mit leerem Bauteil (`Neues_Bauteil`) und sichtbarer 3-Ebenen-Triade, interaktives Umhängen von Skizzenebenen (`Skizzenebene ändern...`), vollständige Skizzier-Werkzeuge im oberen `Skizze`-Ribbon sowie Umstellung der gesamten Desktop-UI auf **92** HiDPI-Vektor-CAD-Icons (`CadIcon`).
- **Release 4.8.1 – Security-, OCCT-FFI-, CAM-3+2-, FEM-PCG- & Packaging-Bugfixes:**
  - Verhinderung lokaler Dateizugriffe über `POST /api/doc` & `/api/assembly`, `<foreignObject>`-Normalisierung im Web-SVG-Sanitizer, strikte MCP-CLI-Flag-Prüfung, Exception-sichere `cxx`-FFI-Signaturen, nicht-destruktive Booleans, exakte Z-X-Z-/Z-Y-X-Euler-Zerlegung für 3+2-CAM, skalierungsinvariante FEM-PCG-Toleranzen, macOS-`.dmg`-Drag-to-Applications-Layout und `SetRegView 64` in `installer/hainbuch-cad.nsi`.

---

## Release 5.0.0 – Alle 5 Pro-CAD-Ausbaublöcke *(Umgesetzt)*

Umfassender Ausbau von **Hainbuch CAD** in fünf geschlossenen Profi-CAD-Funktionsblöcken über alle 6 Workspace-Crates, Desktop-GUI (`101` HiDPI-Vektor-Icons) und KI-Agenten-Plattform (`28` MCP-Tools):

- **Block 1 — Skizzierer 2.0 (2D-Ellipsen, B-Splines & 3D-Skizzen):**
  - Analytische 2D-**Ellipsen** (`gp_Elips`) und offene/geschlossene 2D-**B-Splines** (`GeomAPI_Interpolate`) durchgängig in `hainbuch-sketch`, `hainbuch-kernel`, `hainbuch-core`, Desktop-Skizzierer und MCP (`cad_add_sketch` / `cad_edit_sketch`).
  - Parametrische 3D-Skizzen **`Sketch3D`** (`Line3D`, `Spline3D`, `Helix3D`) sowie glatte $C^2$-3D-B-Spline-Sweeps (`sweep_pipe_bspline` / `sweep_polygon_bspline` über `spine_sketch_3d_id`).
- **Block 2 — Blechkonstruktion (Sheet Metal nach DIN 6935):**
  - Parametrische **DIN-6935**-Biegeverkürzungs-/-zugabe- und **K-Faktor**-Engine (`crates/hainbuch-core/src/sheet_metal.rs`) mit echten gebogenen 3D-B-Rep-Flanschen, Freischnitten und Laser-Bohrungen.
  - Exakte 2D-**Abwicklung (`FlatPattern2D`)** inklusive mehrlagigem **Laser-DXF**-Export (`CUT_OUTER`, `CUT_HOLES`, `BEND_UP`, `BEND_DOWN`, `BEND_TEXT`) und SVG-Export, eigenem **`Blech`**-Ribbon-Tab sowie neuem MCP-Werkzeug **`cad_sheet_metal`**.
- **Block 3 — Technische Zeichnungen 2.0 (ISO 216, Multi-Sheet, Einzelheits-/Hilfsansichten, Bohrungstabelle & 12 GD&T-Symbole):**
  - Alle **ISO-216**-Blattformate (**`A4`–`A0`** × Quer-/Hochformat) und **Multi-Sheet**-Zeichnungen.
  - **Einzelheitsansichten (`EINZELHEIT`)** mit Detailkreis & Zoom-Faktor, **Hilfsansichten (`HILFSANSICHT`)** über OpenCASCADE-HLR entlang beliebiger 3D-Richtungen sowie automatische **Bohrungstabellen (`BOHRUNGSTABELLE` `A1`, `A2`, ...)**.
  - Vollständiger Satz aller **12 ISO-GPS-/GD&T-Symbole** (`straightness`, `flatness`, `circularity`, `cylindricity`, `profile_line`, `profile_surface`, `parallelism`, `perpendicularity`, `angularity`, `position`, `concentricity`, `runout`) konsistent in SVG, PDF, DXF, Desktop-Toleranz-Manager und MCP (`cad_drawing_annotate` / `cad_generate_drawing`).
- **Block 4 — Baugruppen 2.0 & DIN/ISO-Normteil-Toolbox:**
  - Komponenten-**Linear-**, **Kreis-** und **Spiegelmuster** mit automatischer rekursiver **Stücklisten-Aggregation (BOM)** und vollständiger OCCT-Kollisionsprüfung.
  - **Flexible Unterbaugruppen (`flexible: bool`)**, deren interne Freiheitsgrade direkt im übergeordneten Baugruppen-Solver gelöst werden.
  - Parametrische 3D-**DIN/ISO-Normteil-Toolbox (`crates/hainbuch-core/src/toolbox.rs`)** für **`DIN 912`**, **`DIN 933`**, **`DIN 934`**, **`DIN 125`**, **`DIN 7`** und **`DIN 625`** direkt im Desktop-Aufgabenbereich und über das neue MCP-Werkzeug **`cad_toolbox`**.
- **Block 5 — 3D-Gravur, Flächen-Tools, Internationalisierung & 101 Vektor-Icons:**
  - 3D-Vektor-**Textgravur & -Prägung** (`FeatureKind::TextEngrave`), **Flächen-Verdickung** (`FeatureKind::ThickenSurface`, optional symmetrisch `both_sides`) und **3D-Grenzflächen-Füllung** (`FeatureKind::FillPatch`).
  - Live-Umschaltung des Einheitensystems (**MMGS (mm) / IPS (Inch)**), Live-Sprachumschaltung (**DE / EN**) in der Desktop-UI und **101** gestochen scharfe HiDPI-Vektor-CAD-Icons (`CadIcon`).
- **KI-Agenten-Plattform 5.0 — 28 MCP-Tools (`hainbuch-agent`):**
  - Ausbau auf **28 typisierte MCP-Werkzeuge** mit `cad_sheet_metal` und `cad_toolbox` sowie voller Schema-Unterstützung für Blöcke 1–5 (`ellipse`/`spline`, `sketch_3d`, `text_engrave`, `thicken_surface`, `fill_patch`, Zeichnungen 2.0).

---

## Releases 6.0.0 – 6.2.0 – OCCT-History-TNP, Multiphysik-FEM, Engineering-Benchmark-Suite & AI-Verifikation *(Umgesetzt)*

- **Release 6.0.0 – OCCT `BRepTools_History` TNP, Core-Modularisierung, ISO 286 & Multiphysik-FEM:**
  - Durchgängige OCCT-`BRepTools_History`-Verfolgung in `occt_bridge.cpp` + `tnp.rs` über Primitives, Extrusionen, Booleans, Fillets, Chamfers, Shells, Lofts, Sweeps, Patterns und Direct-Editing inkl. 8 TNP-Edit-Sequenz-Tests (`tnp_edit_sequences.rs`).
  - Aufteilung des `hainbuch-core`-Monolithen (`document.rs`, `eval.rs`, `naming.rs`, `history.rs`, `iso286.rs`, `diff.rs`, `fem_direct.rs`, `fem_physics.rs`), bidirektionaler Einheiten-Parser (`mm`/`cm`/`m`/`in`/Brüche), `proptest` + `criterion`-Benchmarks sowie neue MCP-Tools `cad_iso286_fit`, `cad_diff_models` und `cad_convert_sheet_metal` (31 MCP-Tools).
- **Releases 6.0.1 – 6.1.1 – Tiefen-Audit, Live-Thermik-/Beul-FEM, Ebenen-Auto-Hide & Dead-Code-Bereinigung:**
  - Live-Verdrahtung von 3D-Wärmeleitung (`run_thermal_analysis`) und linearem Eigenwert-Beulen (`run_buckling_analysis`) mit strenger SPD-Prüfung, Krylov-Rayleigh-Ritz-Filterung, Orphan-Node-Kompaktierung und expliziten `fixed_face_ids`/`load_face_ids` in `fem.rs` & `cad_run_fem`.
  - Entfernung aller 5 dateiweiten `#![allow(dead_code)]`-Pragmas, Bereinigung toter Module (`feature_meta.rs`), erweiterte Web-DoS-Grenzen, deterministischer Non-Finite-Cache-Hash (`cache.rs`), XCAF-Schutzprüfungen, Ebenen-Auto-Hide-UX mit sauberem Undo/Cycling sowie Linux-OCCT-7.6-Kompatibilität.
- **Release 6.2.0 – Industrielle Engineering-Benchmark-Suite, Sub-Mikron-`AddOptimal`-BBoxes & AI-Engineering-Verifikation (33 MCP-Tools):**
  - Exakte B-Rep-Bounding-Boxes via `BRepBndLib::AddOptimal` in `compute_mass_properties` (eliminiert Kontrollpolygon-/Triangulations-Drift bei B-Splines und STEP-Roundtrips).
  - Deterministische Engineering-Verifikations- & Planungs-Engine (`verify.rs`) plus **15 End-to-End-Maschinenbau-Benchmarks** (`engineering_benchmarks.rs`).
  - Neue KI-Engineering-Werkzeuge **`cad_plan_engineering_design`** und **`cad_verify_engineering`** (**33 MCP-Tools**) + `hainbuch-cli verify`, Modul-Extraktion (`eval_profiles.rs`, `hainbuch-web/src/security.rs`) sowie automatischer CI-Doku-/Versions-Konsistenztest (`docs_consistency.rs`).

---

## Releases 6.3.0 – 7.0.0 – Industrieller Maschinenbau & AI-Native Spitzenklasse *(Umgesetzt)*

- **Release 6.3.0 – Industrielle B-Rep-Features (Variable Verrundungen & Multi-Thickness-Schale):**
  - `BrepSolid::variable_fillet` (`R1 -> R2` entlang B-Rep-Kanten) und `BrepSolid::multi_thickness_shell` (`BRepOffset_MakeOffset::SetOffsetOnFace` mit `GeomAbs_Arc -> GeomAbs_Intersection` + `ShapeFix_Shape`-Recovery) inklusive vollständiger OCCT-`BRepTools_History`-TNP-Aufzeichnung in Kernel, Core, PropertyManager, MCP und `bench16`.
- **Release 6.4.0 – Große Baugruppen: Live-GPU-Instancing & Top-Down In-Context-Referenzen:**
  - Live-Hardware-GPU-Instancing (`vs_instanced` + `InstanceRaw` + `draw_indexed(0..idx, 0, 0..N)`) mit inhaltsadressierter Geometrie-Deduplizierung (`geometry_key` + geteiltes `Arc<RenderMesh>`) und Live-Draw-Call-Telemetrie im Baugruppen-Viewport.
  - Parametrische Top-Down-In-Context-Baugruppen-Referenzen (`InContextLink` / `InContextSource`) mit topologischer Kahn-Auflösung & Zykluserkennung in `AssemblyDocument::solve_and_build`, `cad_assembly_run` und `bench17`.
- **Release 6.5.0 – Gekoppelte 3D-Thermo-Mechanik-FEM & offizielle NAFEMS-Verifikations-Benchmarks:**
  - Einseitig gekoppelter 3D-Thermo-Mechanik-Solver (`solve_coupled_thermomechanical` & `run_thermomechanical_analysis`: 3D-Temperaturfeld -> Wärmedehnung $\varepsilon_{\text{th}} = \alpha \Delta T$ -> Sparse-$LDL^T$-Verschiebung & exakte Cauchy-/von-Mises-Spannung $\sigma = D (B u - \varepsilon_{\text{th}})$) plus Werkstoff-$\alpha$/$k$-Datenbank und MCP `cad_run_fem` (`analysis_type: "thermomechanical"`).
  - Offizielle NAFEMS-Verifikations-Benchmarks (`bench18` Thermik/Robin-Konvektion/Thermo-Mechanik & `bench19` `Tet10`-Timoshenko-Kragträger + Euler-Bernoulli-Modalanalyse).
- **Release 7.0.0 – Live-AI-Bridge (`--connect`), 3MF, URDF-Robotik, Stufenschnitte/Bruchansichten & STEP AP242 PMI:**
  - `hainbuch-mcp --connect [PATH]` für unmittelbare Echtzeit-Kopplung mit der Desktop-App, normkonformer **3MF**-OPC-ZIP-Export, ROS/MuJoCo/Isaac-**URDF**-Export aus gelösten 6-DOF-Baugruppen, **Stufenschnitte (`STUFENSCHNITT`)** & **Bruchansichten (`BRUCHANSICHT`)** in SVG/PDF/DXF sowie echter **STEP-AP242 (`AP242DIS`) + ISO-16792-PMI**-Export (`bench20`).

---

## Releases 7.1.0 – 8.0.0 – Tier-1-Industrie-CAD-Vollendung *(Umgesetzt)*

- **Release 7.1.0 – 3D-Assoziative Zeichnungsmaße, Auto-Mittellinien/Lochkreise & ISO-2553-Schweißsymbole:**
  - Verankerte `AssociativeDimTarget`-Maße (`BboxSpan`, `CylinderDiameter`, `FaceToFaceDistance` + automatisches Update / `[VERWAIST]`-Erkennung), automatische ISO-128-Mittellinien & Lochkreise (`LK Ø... (Nx)`), vollständige ISO-2553-Schweißsymbole (`WeldSymbolCallout`) in SVG/PDF/DXF/MCP (`bench21`).
- **Release 7.2.0 – Interaktives 3D-Baugruppen-Mate-Picking & Baugruppen-Konfigurationen:**
  - Exaktes Möller-Trumbore-3D-Flächen-Picking (`pick_assembly_face_ray`) mit intelligenter Mate-Ableitung (`infer_mate_from_picked_faces`) direkt im Hardware-Baugruppen-Viewport und benannte Baugruppen-Varianten (`AssemblyConfiguration`) in Core, Desktop-UI & MCP (`bench22`).
- **Release 7.3.0 – Nichtlineare J2-Elastoplastizität & Mehrkörper-Baugruppen-Kontakt-FEM:**
  - 3D-Elastoplastizitäts-Solver (`solve_elastoplastic_fem`, `run_elastoplastic_analysis`) mit Simo-Hughes-Radial-Return, konsistenter algorithmischer Tangente $D_{\text{alg}}$, RCM-Sparse-$LDL^T$-Faktor-Wiederverwendung und Newton-Raphson Load-Stepping sowie Mehrkörper-Kontakt-FEM (`Bonded` & Active-Set `FrictionlessCompressionOnly` + Schrauben-Vorspannkraft, `bench23`).
- **Release 8.0.0 – Natives OCCT XCAF STEP-AP242 Semantic PMI, Surfacing (`SurfaceKnit`/`RuledSurface`), Blech-Hem/-Jog & Live-GPU-Zebra-/Krümmungsshader:**
  - Echte ISO-10303-242-Semantik-Entities (`FLATNESS_TOLERANCE`, `PERPENDICULARITY_TOLERANCE`, `DATUM`) via `XCAFDoc_DimTolTool` + `STEPCAFControl_Writer::SetDimTolMode(true)`, parametrisches `SurfaceKnit` & `RuledSurface`, 3D+2D DIN-6935 Blech-Umschlag (`SheetHemSpec`) & Z-Abkröpfung (`SheetJogSpec`) sowie Echtzeit-GPU-**Zebrastreifen** (`DisplayMode::ZebraStripes`) & **Krümmungsanalyse** (`DisplayMode::CurvatureAnalysis`, naga-verifiziert, `bench24`).

---

## Releases 8.1.0 – 10.0.0 – Vollständige Desktop-Parität, Stahlbau, NLGEOM/N-Körper-Kontakt, 3D-Diff & 1.000-Teile-LOD *(Umgesetzt)*

- **Release 8.1.0 – Desktop-GUI-Parität für Multiphysik-FEM, Blech-Hem/-Jog, Surfacing, Zeichnung 2.2 & Baugruppen-Kontakt:**
  - Vollständige nicht-blockierende Multiphysik-FEM-GUI (Thermik, Thermo-Mechanik, J2-Elastoplastizität mit Kraft-Verschiebungs-Kurve, Eigenwert-Beulen), DIN-6935-Hem/-Jog-Editor, `SurfaceKnit`/`RuledSurface`-Befehle, ISO-2553-Schweißsymbole/Stufenschnitt/Bruchansicht-UI sowie In-Context-Links & Kontakt-FEM direkt im Desktop-Baugruppen-Workspace.
- **Release 8.2.0 – Interaktiver WYSIWYG-2D-Zeichnungs-Canvas & Live-3D-MBD-PMI-Overlay:**
  - Priorisiertes Hit-Testing & 0,5-mm-gerastertes Ziehen von Maßen, Bezugszeichen, Schweißsymbolen und Ansichten, HLR-Endpunkt-/Mittellinien-Fang beim Bemaßen sowie Live-Projektion von 3D-MBD-PMI-Rahmen direkt auf B-Rep-Flächen im 3D-Viewport (`pmi_overlay.rs`).
- **Release 8.3.0 – Generation-gesicherter Async-Worker, Interaktiver TNP-Reparatur-Assistent & FEM-Modularisierung:**
  - Race-freier `AtomicU64`-Generation-Token im `BackgroundWorker` (inkl. nicht-blockierender HLR-Zeichnungserzeugung & Abbruch), 1-Klick-TNP-Referenz-Reparatur-Assistent (`repair_broken_reference`) im PropertyManager und Extraktion von `fem_nonlinear.rs`.
- **Release 9.0.0 – DIN/EN-Stahlbau-Schweißkonstruktionen, N-Körper-Coulomb-Kontakt-FEM, Total-Lagrangian-`NLGEOM` & Erweiterte Flächenmodellierung:**
  - `weldments.rs` (`IPE 80/100/120`, `HEA 100`, `SHS`, `RHS`, `L-Profil`, `Rohr 48.3x3.2`, 45°-Gehrung, Werkstatt-Zuschnittliste), automatischer N-Körper-Baugruppen-Kontakt mit Coulomb-Haft-/Gleitreibung (`solve_nbody_contact_fem`), Total-Lagrangian-3D-`NLGEOM` (`solve_nlgeom_fem` mit Membranversteifung) sowie native OCCT-Operationen `SurfaceTrim`, `SurfaceExtend` und `BoundaryPatchG2` (`bench25`/`bench26`).
- **Release 10.0.0 – Visueller 3D-Revisionsvergleich, 1.000-Teile-Frustum-Culling/LOD & Portable Distribution (`.deb` + Signing-Hooks):**
  - Echter OCCT-Boolescher 3D-Diff-Viewport (`diff_overlay.rs`: Grün=Hinzugefügt, Rot=Entfernt, Grau=Unverändert), Gribb-Hartmann 6-Ebenen-Frustum-Culling + distanzbasiertes Coarse-LOD-Instancing für 1.000-Teile-Baugruppen (`<= 2` Draw-Calls), natives Linux-`.deb`-Paket + optionale macOS/Windows-Code-Signing-Hooks (`bench27`).
- **Release 11.0.0 – SHA-256 Disk-Cache (LDR), Pro-Surfacing (`G1`/`GuideLoft`/`CurvePattern`), Eingebautes Git-PDM, DIN-2605-Rohrleitungs-Routing & Modularisierung:**
  - Persistenter gzip-komprimierter SHA-256 Mesh-Disk-Cache (`disk_cache.rs`) + `solve_and_build_lightweight` LDR-Baugruppen-Modus, native OCCT-Operationen `GuideLoft`, `CurveDrivenPattern`, `project_curve_on_face` & `GeomAbs_G1`-Stützflächen-Patch, 5. Task-Pane-Tab **Versionen / Git-PDM** (`pdm.rs`) mit 1-Klick-3D-Diff gegen jeden Git-Commit, **DIN 2605 Rohrleitungs-Routing** (`routing.rs`, `DN15`–`DN100` + CNC-YBC-Biegeliste), erweiterte DE/EN- & IPS-Durchgängigkeit sowie Modularisierung der 4 größten Dateien (`bench28` & `bench29`).

---

## Releases 11.1.0 – 19.0.1 – Engineering Studio Labs, Multi-Body CalculiX `ccx`, OpenFOAM CFD, Closed-Loop Optimierer, Industrial Reliability, Engineering Trust, Sparse Core Hardening, Geometry/Numerical Excellence, Certified PMI, Industrial CAD Reference Lab, Kernel-to-Metrology Integrity Chain, Mathematical Identity, Industrial Hardening, UI/UX Excellence & Deep-Audit Hardening *(Umgesetzt)*

- **Release 11.1.0 – 74-Bug Deep-Audit-Härtung, Lokaler Skizzen-Undo, Native 3D-PMI & Katalog-Referenzbaugruppe:**
  - Dedizierter 2D-Skizzen-Undo/Redo-Stack, Schnittansicht-Rückprojektion, native `.hcad`-PMI-Persistenz (`pmi_datums` / `pmi_gdt`), Smartphone-Touch-Web-CAD (`HAINBUCH_REMOTE_TOKEN`), und kataloggetreue `TOPlus mini Axzug Gr. 65 AP140`-Baugruppe (`Mat.-Nr. 10000747`).
- **Release 12.0.0 – Industrielle Mesh-Engine, Exakter OCCT-Trägheitstensor, ISO 1940-1 Wuchtgüte, 3D-B-Rep-GD&T & 360°-Toleranzscanner:**
  - `BRepTools::Clean`-Re-Tessellierung, STL-Coplanar-Vereinigung, Wasserdichtigkeits-/Volumen-Audit, exakter OCCT-3×3-Trägheitstensor, ISO 1940-1 Wuchtgüte (`metrology.rs`), 3D-B-Rep-Rundlauf (`TIR`) & GD&T, ISO 2768-1/2 + 1D-Toleranzkette sowie 360°-„Angst-Toleranzen“-Scanner, Auto-Defeaturing & CalculiX-`.inp`-Export (`tolerance_scan.rs`, 34 MCP-Tools).
- **Release 13.0.0 – Getrenntes Engineering-Studio (4 Labs), Echter Multi-Body CalculiX-Solver, OpenFOAM CFD & Closed-Loop Bauteil-Optimierer (36 MCP-Tools):**
  - 4 fokussierte Desktop-Studio-Labs (`Messlabor & Wuchten`, `CalculiX & 360°-Toleranz`, `OpenFOAM CFD (KSS)` und `Bauteil-Optimierer`), gebündeltes `Gmsh` + `CalculiX (ccx)` auf Windows/macOS/Linux, echter 2-Körper-Oberflächenkontakt mit 1D-`B31`-Schraubenvorspannung & `.frd`/`.dat`-Auswertung, KSS-Strahl-/Spaltleckage-/Windage-CFD + 15-Datei-OpenFOAM-Case-Export (`openfoam.rs`) sowie Undo-sicherer Closed-Loop-Optimierer (`optimizer.rs`, 36 MCP-Tools + `hainbuch-cli`).
- **Release 14.0.0 – Engineering Reliability (FEM, Transaktionaler Sketch-Solver, OCCT FFI, GUM-Metrologie, All-Pair Multi-Body CalculiX & OpenFOAM-Konvergenz):**
  - Durchgängiges `NotVerified` (Metrologie → `verify.rs` → MCP → UI), GUM-Messunsicherheit mit gemessener Sehnenabweichung & striktem Innen-/Außenmerkmal-Filter, analytisch verifiziertes 2-Ebenen-Auswuchten, maßstabsinvarianter FEM-Kern mit 6×6-Starrkörperprüfung & Wärmebilanz, transaktionaler Sketch-Solver (`solve_transactional`), 100 % C++-Exception-/Null-Pointer-/TNP-gesicherte OCCT-FFI-Brücke, All-Pair-Multi-Body-CalculiX-Kontakt ohne ungeprüften Fallback (4-Körper-Futter live mit 0 Warnungen gelöst), 3-State OpenFOAM-Konvergenzprüfung und strikte Eingabe-/Sandbox-Härtung aller 36 MCP-Tools.
- **Release 14.1.0 – ISO 14253-1 Guard-Band, Exakte 2D-Kontaktüberlappung, Vollfeld-OpenFOAM-Konvergenz, Thermik-Bilanzgrenzen & Physik-Cross-Verification (`bench30`):**
  - ISO-14253-1:2017 Guard-Band-Entscheidungsregel (`Conformance / Indeterminate / NonConformance`) mit adaptiver Metrologie-Tessellierung (`inspect_brep_metrology_adaptive`), exaktes 2D-Sutherland-Hodgman-Polygon-Clipping in der CalculiX-Kontakterkennung (`contact_overlap_area_mm2`), strikte Vollfeld-Konvergenzprüfung aller `fvSolution`-Residuen (`p, Ux, Uy, Uz, k, omega`), expliziter `ThermalBalanceStatus` (`<= 1% Balanced / <= 5% Warning / > 5% Imbalanced`) sowie 5-Säulen-Physik-Cross-Verification (`bench30` inkl. Live-CalculiX-Abgleich auf identischem `C3D4`-Netz, Fourier/Robin-Thermik, analytischer `NLGEOM`-Großverformung, Coulomb-Stick/Slip-Kontakt & ISO-14253-1-GD&T).
- **Release 15.0.0 – Industrial Reliability & Next-Level Precision Engineering (`bench31`):**
  - Echter kooperativer `JobContext`-Abbruch inkl. Prozessbaum-Terminierung & 100-Zyklen-Leak-Test, persistente TNP-FEM-`BoundaryReference`s, Policy-basierte TNP-Kantenauflösung (`resolve_edge_with_policy`), strikte CFD-Eingabevalidierung (`ValidatedOpenFoamConfig`), vollständige `verification_certificate_sha256`, ausfallsicheres `fsync`-Autosave mit rotierendem `.prev`-Backup & `AutosaveSession` (Teil + Baugruppe + Zeichnung), automatische adaptive FEM-Netzkonvergenz mit Dehnenergie & Singularitätserkennung sowie 5 neue Präzisions-Engineering-Engines: nichtlineare Spannkraft-Drehzahlkurve + Lamé-Hohlrohrverformung (`clamping.rs`), 3D-Ray-Cast-Wandstärkenkarte (`wall_thickness.rs`), 4-DOF-Kreisel-Rotordynamik & Campbell-Diagramm (`rotordynamics.rs`), 3D-Toleranz-Monte-Carlo & CMM-Punktwolken-Soll-Ist-Abgleich mit Kabsch + Point-to-Plane-ICP (`metrology.rs`) — durchgängig in Desktop-Labs und die bestehenden 36 MCP-Tools integriert.
- **Release 15.1.0 – Windows-Packaging-Fix, Numerische Korrektheit & Engineering-Validierung (`bench32`):**
  - Windows-CI-Fix (`MSIMG32.dll` / `MSVCRT.dll` in `WIN_OS_DLLS` für conda-forge `cairo.dll`), ehrliche `ThicknessSample::Unmeasured`-Wandstärkenanalyse + 2-Stufen-B-Rep-Zylindersteg-Nachprüfung (`analyze_wall_thickness_with_brep`), null-sichere adaptive FEM-Konvergenz + fehlende Sonden als `NotVerified` + Vorab-DOF/RAM-Budget + Richardson/GCI-Diskretisierungsfehler, Spannkraft-`ClampingOperatingEnvelope` mit Hersteller-Maximaldrehzahl & Reibwert-Unsicherheit, geschlossene analytische & bidirektionale Campbell-Resonanzsuche (`separation_margin_pct: Option<f64>`), Monte-Carlo-95-%-Konfidenzgrenzen + Quantil-`Cpk` + exakter Kipphebel, typisierte Einheiten & gekoppeltes `EngineeringScenario` (`engineering.rs`) sowie 10 Audit-Regressionstests (`bench32`).
- **Release 16.0.0 – Engineering Trust: Evidence Graph, Unabhängiges Validierungslabor, Geometrie-Korpus, Unified Command Engine, Multi-Fidelity Spannmittel-Optimierung & Release-Gates (`bench33`):**
  - `EngineeringEvidenceGraph` (`evidence.rs`) mit orthogonalen SHA-256-Eingabe- & Modell-Hashes, selektiver DAG-Invalidierung & inkrementeller Wiederverwendung, `ValidationLevel`, `UncertaintyBudget`, dokumentierten Grenzen und `graph_certificate_sha256`, 10-Disziplinen-Validierungslabor (`independent_validation_lab.rs`), Geometrie- & Topologie-Regressionskorpus (`geometry_regression_corpus.rs`), `command_engine.rs` (atomarer `dry_run`/DAG/Batch-Ausführer), 3-stufiger Multi-Fidelity-Spannmittel-Optimierer (`workholding.rs` + Desktop Optimizer-Lab + MCP innerhalb der 36 Tools + End-to-End-Schleife `bench33`: Design -> Simulation -> Optimierung -> CAM-G-Code -> CMM-$SO(3)$-Abnahme) sowie gehärtete CI- & verpflichtende Release-Gates auf nativen Node-24-Actions ohne macOS-Runner-Überbuchung.
- **Release 17.0.0 – Engineering Excellence & Deep Refinement (`bench34`, unverändert 36 MCP-Tools):**
  - Messbare Vertiefung bestehender Engines ohne Feature-Bloat: gedämpfte & anisotrope 4-DOF-Rotordynamik + synchrone 1X-Orbit-Amplitude (`rotordynamics.rs`), Kontakt-Reihensteifigkeit, Futter-Aufweitung & DIN-6386-Messkurven-Kalibrierung (`clamping.rs`), 3D-AABB-BVH-CMM-Beschleunigung + ISO-5459-Datum-A+B-Ausrichtung + ISO-14253-1-GUM-Guard-Band (`metrology.rs`), `ValidationPolicy`-Freigaberegeln + SHA-256-Manipulationsschutz + physische Prüfstand-Sign-Offs im Evidence Graph (`evidence.rs`), deletionsbasierte Skizzen-MUS-Konfliktlokalisierung (`hainbuch-sketch`), OpenFOAM-Kontinuitätsfehler- & Energiebilanz-Gate (`openfoam.rs`), unsicherheits-robuste Worst-Case-Pareto-Auswahl (`workholding.rs`) sowie durchgängige Warm-Cache-Anbindung der Unified Command Engine in Desktop (`apply_domain_command`), Web (`POST /api/command`) und MCP (`cad_edit_feature`).
- **Release 17.1.0 – Numerical Integrity & Engineering Correctness (`FIX-01`–`FIX-12`, `bench35`, unverändert 36 MCP-Tools):**
  - Vollständige numerische & semantische Härtung bestehender Engines: physikalische Re-Evaluation jeder Spannkraft-Kalibrierung durch `analyze_clamping_system()` mit `CalibrationStatus` & 1-Sigma-Unsicherheiten (`clamping.rs`), explizite CFD-Massenbilanzprüfung `ConservationStatus::{Verified, Violated, Missing, Invalid}` (`openfoam.rs`), vollständig gekoppelte anisotrope 4-DOF-Rotordynamik mit komplexer elliptischer 1X-Frequenzantwort & expliziter Singularitätserkennung (`rotordynamics.rs`), getrenntes unveränderliches `solver_verdict` + `PhysicalValidationRecord` + vollständige Payload-Hashes + RFC-2104-HMAC-SHA256-Signierung + einheitliches `evaluate_release`-Gate (`evidence.rs`), typisierte Skizzen-`ConflictAnalysis` (`hainbuch-sketch`), 4-Eckpunkt-Worst-Case (inkl. negativer `-15 K`-Abkühlung) am finalen Stage-3-B-Rep-Modell + echte nicht-dominierte 4-Ziel-Pareto-Front (`workholding.rs`) sowie transaktionale Warm-Cache-Isolation in `command_engine.rs`.
- **Release 17.2.0 – Exact B-Rep Metrology, 12 Deep-Audit Fixes & 6-Crate Bug-Hunt Hardening (`bench37`, `bench38`, unverändert 36 MCP-Tools):**
  - Exakte OCCT-B-Rep-CMM-Flächenprojektion (`ReferenceGeometry = ExactBRep`), 3D-Zylinderachsen-Fit für Datum B, direkte 3×3-Jacobi-SVD ohne $H^T H$-Konditionsquadrierung, verbindlicher ICP-`RegistrationStatus`, exakte nicht-uniforme Richardson-GCI-Ordnungen getrennt für Verschiebung & Dehnungsenergie, PCG-True-Residual-Restart & Gleichgewichtsprüfung (`> 5 %`), 3-Ring-Wandstärken-Guard beim Auto-Auswuchten mit Außenflansch-Suchradien, dünnwandiges Ringbeulen (`p_cr`) in `clamping.rs`, kryptografische HMAC-/SI-Einheitenprüfung im Evidence Graph, TNP-Split-Geschwister für Flächen & Kanten, Diagnose-Preservation im In-Memory- & Disk-Cache (Schema v3), NSET-expandierter CalculiX-Validator, korrigierte TOPlus-mini-65-`.hcasm`-Baugruppen (0 Kollisionen, `< 1 µm` Mate-Residuum) sowie gehärtetes `fsync`-Autosave und Worker-Panic-Propagation.
- **Release 17.3.0 – Certified Exactness & Verification Integrity (Alle 15 V17.3 Deep-Audit-Gates, `val11`, `bench39`, unverändert 36 MCP-Tools):**
  - Strikter ExactBRep-CMM-Modus ohne stillen Mesh-Fallback (`PointProjectionSource`), globale OCCT-AABB-Untergrenzen-Distanzzertifizierung über alle B-Rep-Flächen, vollständiges ISO-14253-1-GUM-Unsicherheitsbudget (`U_probe + U_reg + U_therm + U_geom`), ungepolsterte 4-DOF-Rotordynamik-Eigenwerte mit Vieta-Prüfung + algebraischer Sturm-Vollständigkeitsbeweis (`sturm_distinct_real_root_count`), kryptografisches `artifact_manifest` über `self.artifacts` + schlüsselpflichtige HMAC-Prüfung (`SIGNATURE_KEY_MISSING`) + hash-verkettete unveränderliche physische Prüfhistorie (`PHYSICAL_TEST_CONFLICT`), FEM-Richardson-Residuumsprüfung (`OrderUnresolved`) + Stagnations-Trennung (`StationaryUnverified`) mit räumlicher Netzgröße `characteristic_h_mm` sowie reale native OCCT-NURBS-/Triangulations-Speichermessung (`native_memory_bytes`), Live-OS-RSS und externes `Arc`-Pinning-Tracking im Cache (`CacheStats`).
- **Release 17.4.0 – Full End-to-End Wiring, CAM 2.0 Integration, Deep Numerical Bug-Sweep & Dead-Code Cleanup (`val12`, `bench40`, unverändert 36 MCP-Tools):**
  - Vollständige End-to-End-Verdrahtung aller V17.1–V17.4-Engines in Desktop-Labs (`hainbuch-app`), Web CAD (`hainbuch-web` inkl. `run_fem_analysis_with_tnp`, `/api/health` `memory_telemetry` & `POST /api/command`), `hainbuch-cli` und die bestehenden 36 MCP-Tools (`digital_twin_release`, `physical_validations`, HMAC-Signierung, GUM `uncertainty_config`, `tnp_key` + `split_ancestry`, `conflict_analysis`), vollständige CAM-2.0-Integration (`cam_advanced.rs` -> `cam.rs`: NC-Syntax, 5-Achs-Kinematik, Adaptive Trochoidal & Tri-Dexel), P0-TNP-Fix beim Skizzenebenen-Wechsel, 15 numerische & physikalische Bug-Fixes (nicht-tautologischer GCI, skalierte Sturm-Störung & Doppelwurzeln, dimensionslose Kleinrotor-Quadratik, glatte `RenderMesh`-Normalen, konservative Spannkraft-Konsistenz, `Allrun`-Log-Reset), Dead-Code-Bereinigung über alle 6 Crates und resiliente CI-/Release-Workflows.
- **Release 17.5.0 – Hardened Verification Gates, Homotopy Branch Stability, 1,000-Part Assembly Optimization & Measured Performance Benchmarks (`val13`, `bench41`, unverändert 36 MCP-Tools):**
  - Schließt alle 5 verifizierten V17.4-Audit-Befunde: verbindliche 3-Netz-Richardson-Pflicht (`require_3grid_richardson = true`) + enge konfigurierbare GCI-Grenzen (`max_gci_disp_pct`/`max_gci_energy_pct`, ohne 10-%-Untergrenze) + exakte geometrische Voxel-Zellgröße `h_eff` auf schlanken Hex8-Netzen (`fem.rs`), B-Rep-Distanz-Gegenbeweis-Schutz gegen Stage-2-Überschreiben eines echten Stage-1-Wandstärken-`Fail` (`wall_thickness.rs`), echte kryptografische SHA-256-Inhaltsprüfung in `ManufacturerSpecBinding::validate_integrity()` (`engineering.rs`) sowie Fail-Closed-Schutz für gelöschte `MidplaneBetweenFaces`-TNP-Referenzen (`eval.rs`).
  - Residual-Homotopie-Lösungszweig-Stabilität (`solve_preserving_branch`, `branch_flips_detected`, `branch_preserved`) im 2D-Skizzierer (`hainbuch-sketch`), strukturierte Baugruppen-Fehler-/Materialdiagnosen (`missing_components`, `material_warnings`, `has_blocking_errors()`) inkl. Dekopplung unverküpfter Komponenten im 6-DOF-Kinematiklöser (~370× geringerer RAM-Delta-Verbrauch bei 1.000-Teile-Baugruppen!), 100-Schritt-Parametrik-/TNP- & Tangential-Boolean-Stresstests (`tnp_seq8`, `tnp_seq9`, `corpus07`), reproduzierbare Release-Performance- & Speicher-Benchmarks (`property_step_and_perf`, `bvh::tests::v17_5_`), strikte Ablehnung unbekannter Werkstück-Materialien im MCP sowie GitHub-Actions-Upgrade auf `macos-15`.
- **Release 17.6.0 – Core Hardening, Sparse Assembly & Sketch Solvers, Unified BranchPolicy, Cache 2.0, Geometry Quality Engine, TNP 3.0, FEM 6-DOF Moment & 4-Grid Verification, GPU Floating-Origin & Automated CAD Quality Lab (`val14`, `bench42`, `cad_quality_lab`, unverändert 36 MCP-Tools):**
  - **Sparse 6-DOF Baugruppen-Kinematik & 3D-AABB-BVH (`assembly.rs`):** Connected-Component-DSU-Clustering mit paralleler Auswertung, adaptiver charakteristischer Länge `l_char_mm`, lokaler 2-Körper-Block-Sparse-Jacobi, RCM-umsortiertem Sparse-LDLT (`n_vars > 24`), inkrementeller Row-Sparse-Givens-QR (`n_vars > 120`, 0 dichte $N\times N$-Allokationen!) und hierarchischer 3D-AABB-BVH-Broad-Phase (`query_assembly_broadphase_pairs`) für 1.000+ verknüpfte Komponenten.
  - **Einheitliche Sketch-`BranchPolicy` & 1.000-Constraint-Sparse-Löser (`hainbuch-sketch`, MCP, Web, Desktop):** `BranchPolicy::{Preserve, AllowExplicitFlip, ExploreAlternatives}` mit `solve_with_policy()`, Standard-Branch-Schutz in `solve_transactional()`, RCM-Sparse-LDLT + Row-Sparse-Givens-QR für große gekoppelte Skizzenkomponenten (`nc > 80`), plus Desktop-Toolbar-Toggle & Branch-Flip-Warnbanner.
  - **Geometry Quality Engine, Cache 2.0, TNP 3.0, FEM 6-DOF Moment & 4-Grid-Prüfung, GPU Floating-Origin & Windows-CI-Fix (`hainbuch-kernel`, `eval.rs`, `dag.rs`, `document.rs`, `tnp.rs`, `fem.rs`, `wall_thickness.rs`, `camera.rs`, `renderer.rs`, `cad_quality_lab.rs`):** `OperationQualityReport`, binäre `find_max_fillet_radius()`-Diagnose, Shell-Selbstüberschneidungs-Vorabprüfung & atomarer Rollback, Cache 2.0 (`Arc<RenderMesh>`, Byte-Budget-Eviction & Trailing-Non-Solid-Fast-Path), DAG `detect_cycles()`/`affected_downstream()`, TNP-3.0-Multifaktor-Fingerabdrücke, vollständiges 6-DOF-Kraft- & 3D-Momentengleichgewicht über Tet4/Tet10/Hex8, nicht-zirkuläre unabhängige 4-Netz-Richardson-Prüfung, Kamera-relativer `FloatingOriginFrame` (eliminierter `f32`-Jitter bei 100.000+ mm), 60°-Gegenwand-Kegel + exakte B-Rep-Normalenstrahl-Prüfung in `wall_thickness.rs` (schließt die Windows-CI-Regression an scharfen 79°-Nutkanten) sowie das 5-Säulen-CAD-Quality-Laboratory (`cad_quality_lab.rs`).
- **Release 17.7.0 – Geometry & Numerical Excellence: Exact Local Assembly DOFs, Bounded Worker Pool, Fail-Closed TNP Edges, Strict 4-Grid FEM Gate, Hybrid Sparse-QR Sketch Solver, OCCT G0/G1/G2 Continuity Audit & Zero-Copy Mesh Share (`val15`, `bench43`, `qlab06`, unverändert 36 MCP-Tools):**
  - **Exakte lokale Baugruppen-FHG & begrenzter Work-Stealing-Worker-Pool (`assembly.rs`, `hainbuch-app`):** `SparseGivensQr::movable_coordinates()` propagiert freie Spalten rückwärts in `O(nnz(R))` durch die obere Dreiecksmatrix `R` (schließt die falsche `FullyConstrained`-Klassifikation bei gekoppelten beweglichen Komponenten `x_A - x_B = 0` für `rem > 64`), führt `ComponentDofStatus::Unverified` durchgängig bis in die Desktop-DOF-Tabelle ein und ersetzt unbegrenztes Cluster-Spawning durch einen begrenzten Work-Stealing-Pool (`<= 16` Threads, `worker_threads_used`).
  - **Fail-Closed-TNP-Kantenschutz & skaleninvariante dimensionslose TNP-3.0-Fingerabdrücke (`tnp.rs`):** `resolve_edge_with_policy()` liefert `Missing` statt Geschwisterkanten-Hijacking, sobald keine der angrenzenden Flächen gespalten wurde; neue `TnpEdgeFingerprint` + dimensionslose 5-Faktor-Scores (`d / L_char`, relative Fläche, `adjacency_hash`, Normalen-/Tangentenwinkel) arbeiten 1.000× skaleninvariant vom 2-mm-Mikroteil bis zum 2.000-mm-Maschinenbett.
  - **Striktes 4-Netz-FEM-Verifikationsgate & explizite `FemVerificationLevel` (`fem.rs`):** Ein fehlgeschlagener 4-Netz-Check (`fourth_grid_verified == Some(false)`) blockiert `ConvergenceVerdict::Converged` bedingungslos; `require_4grid_verification = true` erzwingt >= 4 Netze mit unabhängiger 4-Netz-Verifikation und weist die explizite Stufe `FemVerificationLevel::{Unverified, NumericalConvergence, ThreeGridVerified, FourGridVerified, IndependentlyValidated}` aus.
  - **Original-bezogene Sketch-Zweigprüfung & Hybrid-Konditionierung mit orthogonalem Sparse-Givens-QR (`hainbuch-sketch`):** `ExploreAlternatives` vergleicht jede Alternativlösung gegen die unveränderte Original-Skizze (`count_branch_flips_vs`); Pivot-Spread-Konditionsgate (`> 1e10`) schaltet bei schlecht konditionierten großen Skizzen (`nc > 80`) nahtlos von Normalgleichungen auf orthogonalen Row-Sparse-Givens-QR (`solve_damped_sparse_qr`, ohne $\kappa(J)^2$-Quadrierung) um.
  - **Analytische OCCT-G0/G1/G2-Flächenstetigkeit, lokale B-Rep-Toleranzen, wasserdichter Boolean-Rollback & Zero-Copy-`rebuild_shared_mesh` (`occt_bridge.cpp`, `hainbuch-kernel`, `eval.rs`, `document.rs`, `qlab06`, `val15`, `bench43`):** `BrepSolid::audit_surface_continuity()` misst Diederwinkel, mittlere/Gaußsche Krümmungssprünge, 3D-Kanten-Spalt und lokale Vertex-/Edge-/Face-Toleranzen direkt am OCCT-B-Rep; `apply_boolean_or_restore` prüft zusätzlich `num_solids > 0 && num_faces > 0`; `PartDocument::rebuild_shared_mesh()` teilt warme Meshes in `O(1)` ohne OCCT- oder Vertex-Klon; erweitert um geschlossenen 4-Gelenk-Kinematik-Loop, differenziellen Sparse-vs.-Dense-Test und opt-in 1.000-Schritte-Fuzz-Harness (`qlab_nightly_`).
- **Release 17.7.1 – Hardening & End-to-End Wiring Polish (unverändert 36 MCP-Tools):**
  - Ersetzt die Cold-Baseline in `execute_domain_command_with_cache()` durch `O(1)`-Warm-Cache-Fehlerprüfung (`PartDocument::cached_error_count()`), korrigiert die `⚠`-Tofu-Glyphe in `sketch_2d.rs` auf Latin-1 (`[!]`), bricht unkonvergierte Skizzen-Homotopie-Minimalschritte (`dt <= 1/64`) sauber mit `None` ab, verdrahtet TNP-3.0-Fingerabdrücke produktiv in `eval.rs` inkl. realer `tnp_complete`-Qualitätstelemetrie für Booleans & Fasen, schaltet `FloatingOriginFrame` inkl. `f64`-Kameraziel vollständig bis in wgpu-Instanzmatrizen/Frustum/LOD durch, trennt CAM-2.0-Tri-Dexel-Werkzeughüllen für Schruppen vs. Restmaterial inkl. Fertigteil-Keep-Out-Prüfung und leitet Stage-3-Workholding-Spannparameter direkt aus dem gebauten Stage-3-B-Rep (`infer_clamping_config_from_part`) ab.
- **Release 17.8.0 – Verified STEP AP242 Semantic PMI Bindings, Strict 4-Grid FEM Displacement+Energy GCI Gate & Bijective Multi-Op TNP Completeness (`val16`, `bench44`, unverändert 36 MCP-Tools):**
  - Verifizierte STEP-AP242-Semantic-PMI-Flächenbindungen (`target_face_id` & `tnp_face_key` auf `DatumTag`/`GdtCallout`, `export_step_ap242_with_pmi_verified`, `StepPmiBindingSource`, `strict_pmi_bindings` im MCP und OCCT-`BRepAdaptor_Surface`-Validierung ohne `face_id == 0`- oder Round-Robin-Fallback), strenges 4-Netz-FEM-Verifikationsgate für **Verschiebung UND Dehnungsenergie** strikt im exakten 3-Netz-GCI-Band ohne `||`-Bypass/`1,5-%`-Floor (`fourth_grid_energy_relative_error_pct`) sowie bijektive & geometrische TNP-Vollständigkeitsprüfung (`verify_completeness()` / `completeness_issues()`) inkl. Root-Cause-Fix für Multi-Op-`CircularHolePattern`-TNP-Schlüsselkollisionen in `propagate_operation()`.
- **Release 17.9.0 – Certified PMI `FaceSignature` Defense, Precision TNP Completeness, True 3D Trilinear FEM Probe Verification & 10-Component Industrial CAD Reference Lab (`industrial_cad_lab`, `val17`, `bench45`, unverändert 36 MCP-Tools):**
  - `target_face_signature: Option<FaceSignature>` + `PartDocument::sync_pmi_bindings()` verhindern veraltete numerische PMI-Flächen-IDs (im Strict-Modus nur `ExplicitTnp`/`VerifiedFaceSignature`; im Non-Strict-Modus Ablehnung veralteter IDs als `Unbound`; `export_step_ap242_with_pmi()` liefert vollständigen `StepPmiExportReport`, Desktop-Toast zeigt gebundene/ungebundene PMI-Zahlen), strenge TNP-Präzisionsprüfung (`<= 0,25 mm` Schwerpunktkappung, Normalen-/Flächenabgleich & Pflicht-Fingerabdrücke), echte trilineare 3D-FEM-Volumen-Sondeninterpolation + 4-Netz-GCI-Verifikation lokaler 3D-Spannungssonden (`fourth_grid_probe_stress_verified`) sowie das 10-Komponenten-**Industrial Mechanical CAD Reference Lab** (`ind01`–`ind10`).
- **Release 18.0.0 – Kernel-to-Metrology Integrity Chain: Strict C++ Healing History, Scale-Aware Boolean Tolerance Policy, 3-State B-Rep Projection Certification, Parametric DAG Blocking & Selective Multi-Body Cache, 6×6 CMM Registration Covariance, Adaptive G2 Continuity & OCCT Mutex Profiling (`val18` 12-Gate Suite, `bench46`, unverändert 36 MCP-Tools):**
  - Strikter globaler 1:1-C++-Healing-Matcher (`match_healed_faces_strict()` / `audit_healing_face_match()`) mit harter Flächentyp-Gleichheit, Schwerpunkts-/Flächen-/Normalen-/Krümmungsgrenzen, Zeilen- & Spalten-Mehrdeutigkeitsablehnung und explizitem `Remove()`, skalen- & spaltbewusste `GeometryTolerancePolicy` (schützt 0,2-µm-Spalte & extreme Modellgrößen `0,05 mm`–`5.000 mm`) inkl. `BooleanRecoveryReport`, 3-Zustands-`BrepProjectionStatus` ohne `NaN -> 0,0`-Koerzierung, harte Blockierung zyklischer DAG-Abhängigkeiten & ungültiger Parameterbindungen (`blocked_feature_ids`, `geometry_stale` + Evidence-Gate-Sperre), selektive DAG-Multi-Body-Cache-Wiederverwendung (`selective_cache_hits`), 6×6-CMM-ICP-Registrierungskovarianz mit 2-Stufen-ICC-`N_eff` & Punkt-Unsicherheitsfortpflanzung, strikte `else`-Fehlerzweige in `TnpRegistry::completeness_issues()`, CAM-Multi-Keepout-Boss-Fix für gestufte Flansche, adaptive G2-Kantenverfeinerung und leichtgewichtiges `OcctScopedLock`-Mutex-Profiling.
- **Release 18.1.0 – Mathematical & Geometric Identity Hardening: Typed CMM `CovarianceResult`, $SO(3)$-Invariant Physical GLS Covariance, CMM Surface Coverage Scope, Boundary-Hausdorff C++ Healing Identity & Exact Global Kuhn-Munkres Bipartite Matcher (`val19` 9-Beweis-Suite, `bench47`, unverändert 36 MCP-Tools):**
  - Typisiertes `CovarianceResult::{Verified, RankDeficient, InsufficientData, NumericalFailure}` (eliminiert Null-Kovarianzmatrizen bei leeren/ungültigen Punktwolken), exakt $SO(3)$-rotationsinvariantes physikalisches GLS-Korrelationsmodell $\Sigma_\xi = (J^T C^{-1} J)^{-1}$ mit SPD-Raum+Orientierungs-Kernel, empirischem Moran's I $\rho_{\text{sys}}$, exakter Cholesky-GLS ($N \le 192$) und Farthest-Point-Medoid-Block-GLS ($N > 192$), CMM-`SurfaceCoverageReport` & `CmmConformanceScope::{SurfaceConformant, MeasuredPointsOnly, NonConformant, NotVerified}` (inkl. Desktop-Messlabor-Anzeige), strenge C++-Healing-Identität mit Pflicht-Normalen/-Krümmung, verschärften Toleranzen (`0,005..=0,20 mm`, `2%`, `1,62°`, `5%`), Wire-Anzahl, isoperimetrischem Quotient $4\pi A/P^2$, Kurventyp-Histogramm & bidirektionaler Rand-Hausdorff-Distanz sowie exakter globaler rechteckiger Kuhn-Munkres-(Hungarian-)Matcher mit globaler Second-Best-Mehrdeutigkeitsprüfung (`val19`, `bench47`).
- **Release 18.2.0 – Industrial Hardening: Zero-Panic 6-Crate Lint Gate, ISO 965-1 Thread Tolerances & DIN 103 Tr/UN/NPT, CAx-IF STEP Validation Properties, Typed `GeometryFailure`/`Fit`/`Remedy`, Exact `u128` Predicates & `Ivl` Certificates, Deterministic `Fuel` Budget, Analytical Mesh-to-B-Rep Reconstruction & Developability Audit (`val20` 7-Säulen-Suite, `bench48`, unverändert 36 MCP-Tools):**
  - Workspace-weite Zero-Panic-Produktionsgarantie (`#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used, clippy::panic))]`) über alle 6 Crates, vollständige ISO-965-1:2013-Gewindetoleranz-Engine (Tabellen 1–5 + R40 + Flankenspiel-Paarungsprüfung + DIN 103 `Tr` / ASME `UNC`/`UNF` / `NPT`, abrufbar über MCP `cad_measure(mode="iso965_thread")`), CAx-IF STEP Geometric Validation Properties für Import-Verifikation & Export-Einbettung (`step_validation.rs`), typisiertes `GeometryFailureReport` + `GeometryFit` + `GeometryRemedy` inkl. `find_max_chamfer_distance()`/`find_max_shell_thickness()` (`failure.rs`), exakte rundungsfreie `u128`-Vorzeichenprädikate (`diff_products_sign`, `orient2d_exact`), 1-ULP nach außen gerundete Intervallarithmetik (`Ivl`) mit `ToleranceGrowthReport` & `SurfaceApproximationCertificate` (`certified_math.rs`), deterministisches `Fuel`-Arbeitsbudget in `JobContext` + FEM (`JobError::OutOfFuel`), konservative analytische Mesh-zu-B-Rep-Rekonstruktion mit Kahan-Volumen & facettiertem Fallback sowie intervall-zertifizierte Gauß-Krümmungs-Abwicklungsprüfung (`mesh_fit.rs`, `val20`, `bench48`).
- **Release 18.3.0 – Certified Math Extremwert-Absicherung, Unclassed-Kernel-Fehlertrennung, Saturierendes Subtask-Fuel & Einheitliche Ein-Klick-Geometriereparatur in Desktop & Web-CAD (`val21`, `bench49`, unverändert 36 MCP-Tools):**
  - Strikte Auswärtsrundung (`Ivl::ball`) & nichtnegative Intervall-Addition/`Ivl::sqrt_nonneg` (identische Punkte liefern enges endliches Intervall statt `WHOLE`), überlauffreie exakte `orient2d_exact`/`orient2d_sign`-Prädikate bis `±f64::MAX` inkl. Subnormals mit unabhängiger rationaler BigInt-Referenz & Shewchuk-Grenzfällen, ehrliche `ErrorClass::Unclassed`-Klassifikation für unbewiesene Kernel-`OperationFailed`-Fehler + konsistente `<=`/`<`/`>=`/`>`-Operator-Formatierung (`failure.rs`), atomar saturierendes `JobContext`-Fuel (`compare_exchange_weak`, kein Wrap-Around) + deterministische parallele `subtask_budget`/`merge_subtask_fuel` sowie einheitliche Ein-Klick-`RepairFeatureGeometryFit`-Reparatur und 3D-Kanten-/Flächen-Hervorhebung (`entity_id`) in Desktop PropertyManager, Command Engine und Web-CAD (`val21`, `bench49`, Desktop- & Web-UI-Regressionstests).
- **Release 19.0.0 – UI/UX Excellence: Semantisches Light/Dark/High-Contrast-Designsystem, Einheitliche Command Registry & Globale `Ctrl+K` Command Palette (Desktop + Web), Asynchrone Abbrechbare 3D-Vorschau, On-Canvas Direct Editing 2.0 & 3D-Error-Recovery-Callout (unverändert 36 MCP-Tools):**
  - Nicht-blockierender wiederverwendbarer `AsyncPreviewWorker` mit `AtomicU64`-Latest-Wins-Koaleszierung, `< 1 µs` `CancellationToken`-Abbruch, warmem Worker-`RebuildCache` und Live-Viewport-Abbruch-Pill, einheitliche `CommandRegistry` (45+ CAD-Befehle) + globale `Ctrl+K` Command Palette mit Fuzzy-/DE-EN-Synonym-Suche, Favoriten, Verlauf & Kontext-Aktivierung in Desktop & Web-CAD, semantisches WCAG-AAA-Designsystem (`Light` / `Dark` / `High Contrast`) mit synchronisierten Desktop-/Web-Tokens & 3D-Studio-Backdrop, On-Canvas Direct Editing 2.0 (klickbare Inline-Zahleneingabe am 3D-Gizmo-Badge + 3D-Handles für Fillet/Chamfer/Shell), 3D-On-Canvas-Fehler-Callout (`draw_viewport_error_callout`) mit transaktionaler Ein-Klick-Reparatur sowie transitive DAG-Auswirkungsvorschau (`affected_downstream`) im PropertyManager.
- **Release 19.0.1 – Deep-Audit-Härtung: Grenztreue Sub-Mikrometer-Geometriereparatur, Kryptografische/TNP-`RepairProvenance`, Atomare Globale Subtask-Fuel-Reservierung & 19 Core-/Desktop-/Web-Bugfixes (`val22`, `bench50`, unverändert 36 MCP-Tools):**
  - Richtungsabhängige skalenadaptive `GeometryFit`-Rundung ohne `0,001 mm`-Floor inkl. variabler `Fillet`-, `AsymmetricChamfer`- & `Shell`-Override-Grenzen, kryptografisch/TNP-gestempelte `RepairProvenance` mit Stale-Ablehnung & transaktionaler Dry-Run-Vorschau in Desktop & Web-CAD, gemeinsam synchronisierter `FuelState` mit atomarer globaler Vorab-Subtask-Reservierung (`reserve_subtask_budget` + RAII-Rückgabe) sowie 19 gehärtete Core-, Desktop-UI- und Web-CAD-Fixes (Fail-Closed-`NaN`-Schutz in `certified_math`/`step_validation`/`mesh_fit`, UTF-8-/String-sicherer STEP-P21-Parser & SI-/Imperial-Skalierung, ISO-965-1-`LH`-Parsing, stets sichtbarer 3D-Error-Callout & Preview-Pill, exakte On-Canvas-Eingabe ohne Nachrasten, Umlaut-Command-Suche, nicht-blockierender Preview-Worker-Shutdown, themefähiges Web-`#viewport` & klicksichere Web-Command-Palette).

---

## Versionen 19.1.0 – 19.4.0 – GitHub-Release `v19.2.1` & annotierte `main`-Basis `v19.4.0` (`main` @ `1fc67a9`, Cargo `19.4.0`, unverändert 36 MCP-Tools) *(Umgesetzt)*

- **Releases 19.1.0 & 19.1.1 (`val23`/`val24`, `bench51`/`bench52`):** Check-Before-Write-Fuel-Invarianten, hierarchische Subtask-Fuel-Abrechnung, verpflichtende `RepairProvenance`, gemeinsame 7-Kriterien-`GeometryVerificationPolicy`, speichersicherer Owning-`shared_ptr`-TLS-OCCT-Abbruch (`Message_ProgressIndicator` + `recursive_timed_mutex` + ASan/UBSan-CI-Harness) und zyklusgeschützte Fail-Closed-STEP-Einheitenauflösung.
- **Releases 19.2.0 & 19.2.1 *(letzter veröffentlichter GitHub-Release `v19.2.1`, `2026-12-24`)* (`val25`/`val26`, `bench53`/`bench54`):** Ganzheitlicher 6-Crate-Deep-Bug-Sweep (Kuhn-Munkres-Bipartite-Härtung, atomares `StagedCacheCommit`, STEP-SI-Präfix-Potenzen, orthogonales `SparseGivensQr`, Desktop-Gizmo-/Web-/MCP-Parität) sowie Evidence-HMAC-Map-Key-Bindung, lückenlose `geometry_stale`-Release-Gates, deterministisches Gmsh/CalculiX und Floating-Origin-Kamera-Endlichkeitsgrenzen.
- **Versionen 19.3.0 & 19.4.0 *(annotierter Git-Tag `v19.4.0` & Cargo-Paketversion `19.4.0` auf `main` @ `1fc67a9`; kein veröffentlichtes GitHub-Release für `v19.4.0`)* (`val27`/`val28`, `bench55`/`bench56`):** Rückführbare Prüfstand-Kalibrierzertifikate + kryptografische DAkkS-/ISO-17025-Laborsignaturen, getrennte Modell- vs. Messunsicherheit (GUM RSS), Live-OCCT-Versionsbindung, transaktionale `ExactOne`-TNP-Reparatur, versiegelte `FemIntegrityCertificate` + `NODE_STRUCTURAL_FEM`-Anbindung, durchgängige Floating-Origin-Mesh-Architektur ab C++-Tessellierung (`origin_offset_mm`, `PRECISION_BUDGET.md`), 64-Feature-/2.000-Teile-Benchmarks und Core-Modularisierung (`document/`, `evidence/`).

---

## Entwicklungsstand Zyklen 1 – 18B (`v19.24.1`-Kandidat — unveröffentlicht auf Branch `fix/v19-24b-occt-kernel-contention-integrity`, Basis `b6aacf4`) *(Isolierter Entwicklungsstand, nicht gemerged / kein Tag oder Release)*

Aufbauend auf dem annotierten Git-Tag `v19.4.0` (`main` @ `1fc67a9`, Cargo-Paketversion unverändert `19.4.0`, kein veröffentlichtes GitHub-Release; letzter veröffentlichter GitHub-Release: `v19.2.1` vom `2026-12-24`) wurden in 18 isolierten Entwicklungszyklen + Zusatzzyklus 18B (`591d39e..HEAD`; vollständige Commit-Liste in [CHANGELOG.md](../CHANGELOG.md)) folgende Kernbereiche gehärtet:

- **Präzision, Picking & Großbaugruppen (`591d39e`, `bb95640`, `b3faaf8`, Zyklen 3, 5, 6, 10):** Durchgängiges `f64`-Picking mit Perspektivkorrektur & BVH-Sichtbarkeit, zweistufige `f64`-`AssemblyBvh` (BLAS+TLAS, [ASSEMBLY_BVH_PRECISION_AND_2K_BENCHMARK.md](ASSEMBLY_BVH_PRECISION_AND_2K_BENCHMARK.md)), `MateStatus::PartiallyRedundant` + spaltenpivotisierte `SparseGivensQr` + SplitMix64-Nullraum-Proben, 64×-RSS-Reduktion durch `PartInternPool`/`CompactAssemblySnapshot` ([LARGE_ASSEMBLY_STRESS_AUDIT_CYCLE10.md](LARGE_ASSEMBLY_STRESS_AUDIT_CYCLE10.md)) und exakte `f64`-`FaceSignature`/`EdgeSignature`.
- **FEM-Bindung, Solver-Skalierung & Kontakt-/Schraubenphysik (`7e0b1f6`, `8d44f25`, Zyklen 1, 2b, 4, 5, 6, 7, 8, 9):** Schema-v3-`FemIntegrityCertificate` mit unveränderlichem `FemSolveSnapshot`, supernodalem `LL^T`-Cholesky (`> 3.600` DOFs), kubischer Bernstein-Bézier-Tet10-Jacobi-Zertifizierung, B31-Schraubenlast-Vertrag (`ExactLoadWithinPlacementTolerance`), inkrementellem Coulomb-Kontakt & Same-Mesh-Cross-Verification gegen Live-CalculiX `ccx_2.23` ([FEM_MODEL_BINDING_AND_BENCH19.md](FEM_MODEL_BINDING_AND_BENCH19.md)).
- **Kernel, STEP AP242 PMI & Verlustfreie Dateisicherheit (Zyklen 2, 7, 8, 9, 10, 13):** Adversarielle B-Rep-/TNP-Härtung ([KERNEL_ADVERSARIAL_AUDIT_CYCLE9.md](KERNEL_ADVERSARIAL_AUDIT_CYCLE9.md)), NIST-FTC-07-STEP-AP242-PMI-Import/-Export mit `StrictLossless`-Gate ([NIST_FTC07_STEP_INTEROP_AUDIT.md](NIST_FTC07_STEP_INTEROP_AUDIT.md)), 0-ULP-`serde_json`-Roundtrip mit strengem RFC-8259-Vorvalidator sowie vereinheitlichtes atomares Regular-File-I/O für `.hcad`/`.hcasm`/`.hcproj` ([DOCUMENT_ROUNDTRIP_AND_FEM_SWITCH_CYCLE13.md](DOCUMENT_ROUNDTRIP_AND_FEM_SWITCH_CYCLE13.md)).
- **Manueller nativer Desktop-CAD-Workflow ohne AI/MCP (Zyklen 11, 12, 13, 14, 15, 16, 17, 18):** Transaktionaler Parameter-Workspace + sofortige FEM-STALE-Sperre & Dateiwahl-Schutz ([DESKTOP_DESIGN_TO_EVIDENCE_CYCLE11.md](DESKTOP_DESIGN_TO_EVIDENCE_CYCLE11.md)), assoziative 2D-Zeichnungsintegrität + Async-HLR-Race-Guard + atomarer SVG/PDF/DXF-Export ([DESKTOP_DRAWING_INTEGRITY_CYCLE12.md](DESKTOP_DRAWING_INTEGRITY_CYCLE12.md)), transaktionales 2D-Skizzieren (1-Undo, Referenzmaße, 0 Idle-Solves/Frame) + `PreviewRequestIdentity` ([SKETCH_TX_PRECISION_PERF_CYCLE14.md](SKETCH_TX_PRECISION_PERF_CYCLE14.md), [FEATURE_PREVIEW_INTEGRITY_CYCLE14.md](FEATURE_PREVIEW_INTEGRITY_CYCLE14.md), [MANUAL_CAD_WORKFLOW_CYCLE14.md](MANUAL_CAD_WORKFLOW_CYCLE14.md)), Workholding Digital Twin mit ehrlicher 3-Modi-OEM-Provenienz, Frame-0-Freshness, Off-UI-Thread-Async-Worker und Off-Live-Konzeptübernahme ohne Fertigungsfreigabe ([OPTIMIZE_UI_AND_OEM_UX_CYCLE15.md](OPTIMIZE_UI_AND_OEM_UX_CYCLE15.md), [WORKHOLDING_DIGITAL_TWIN_CYCLE15.md](WORKHOLDING_DIGITAL_TWIN_CYCLE15.md)), sichere manuelle 6-Zustands-Baugruppen-Bewegungsstudien mit konservativer Lipschitz-Intervallabdeckung (`f3ab4cd`, `53835f4`, [MOTION_STUDY_UI_CYCLE16.md](MOTION_STUDY_UI_CYCLE16.md), [MANUAL_MOTION_STUDY_INTEGRITY_CYCLE16.md](MANUAL_MOTION_STUDY_INTEGRITY_CYCLE16.md)), sichere manuelle Konfigurationen & CSV-Konfigurationstabellen (`2df1b9a`, [CONFIGURATIONS_UI_AND_TRANSACTIONS_CYCLE17.md](CONFIGURATIONS_UI_AND_TRANSACTIONS_CYCLE17.md), [MANUAL_CONFIGURATIONS_INTEGRITY_CYCLE17.md](MANUAL_CONFIGURATIONS_INTEGRITY_CYCLE17.md), plus unveränderte historische `g_occt_kernel_mutex`-Diagnose [OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md](OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md)) sowie **Zyklus 18 (`b6aacf4`) — Manuelle Freiformflächen-Integrität, echte diskrete B-Rep-Nahtstetigkeit (G0/G1/G2) & Fail-Closed-Surfacing-UI** ([MANUAL_SURFACE_INTEGRITY_CYCLE18.md](MANUAL_SURFACE_INTEGRITY_CYCLE18.md), [SURFACE_UI_AND_CONTINUITY_CYCLE18.md](SURFACE_UI_AND_CONTINUITY_CYCLE18.md)) — diskrete CAD-Nahtprüfung ohne symbolischen Globalbeweis und ohne Class-A-/OEM-/Fertigungsfreigabe.
- **Zusatzzyklus 18B (`fix/v19-24b-occt-kernel-contention-integrity`, `v19.24.1`-Kandidat — [OCCT_KERNEL_FAIRNESS_CYCLE18B.md](OCCT_KERNEL_FAIRNESS_CYCLE18B.md), [MANUAL_CONTENTION_DESKTOP_CYCLE18B.md](MANUAL_CONTENTION_DESKTOP_CYCLE18B.md)):** Intrusiver Stack-allokierter strikter FIFO-`FairOcctMutex` (`0` Heap-Allokationen, `0` Barge-in, Event-gesteuertes Cancel-Wakeup, globale + TLS-Telemetrie inkl. Cancelled-Wait-Buchung: `2T` Max-Wait `-99,5 %`, `10T` Max-Wait `-77,2 %`, Stall-Ratio `27,38× -> 1,00×`), begrenzte `noexcept`-`BoundedRetireQueue` gegen die `~ShapeHandle()`-Unwind-Destruktorfalle (`257,284 -> 0,002 ms`), 26-Site-Lock-Audit (inkl. Sperrfreigabe auf `get_shape_history`), stale-sicherer `rebuild.rs`-`chain_hash`-Warm-Cache-Fix (`30 -> 0` OCCT-Locks, `~5.320×` schneller unter 4T-`bench38`-Contention), 16-Thread-Core-Paritätstest, nicht-blockierender Desktop-Feature-Start in `app.rs` (`124 -> 0` UI-OCCT-Locks, `0,132–0,461 ms` UI-Frames, `0,143–0,467 ms` Cancel-Unwind), `BackgroundWorker`-TLS-Telemetrie und `-95,67 %` bis `-99,04 %` geringere Wartezeiten in den unveränderten C16/C17-Contention-Proben (`engineering_benchmarks.rs` 100 % unverändert).
- **Transparenter Zyklus-18B-Verifikationsstand (nur lokal macOS ARM64 `--release`, Details in [CROSS_PLATFORM_CI_STATUS.md](CROSS_PLATFORM_CI_STATUS.md)):** 10-Thread-Erstlauf auf ruhigem Host ohne Rerun **`1.150 passed; 0 failed; 1 ignored`** über **46 Targets** in **`48m 37s`** (`0` CCX-Skips, `0` NIST-Skips; `engineering_benchmarks` `56/56` in `526,95 s`, `occt_fairness_contention_lab` `4/4` in `12,32 s`, `kernel_fairness_core_lab` `3/3` in `27,69 s`, `hainbuch-app` `242/242` in `515,76 s`), separater 1.000-Schritte-Nightly-Fuzz **`1/1 PASS` (`36,20 s`, Wall `51 s`)**, **`0` gehostete GitHub-Check-Runs** auf Basis `b6aacf4`. Ehrliche Restgrenzen: Standalone-C++-ASan+UBSan (`9/9`), TSan (`9/9`) & direkte C++-OCCT-Dylib-Proben (Apple Clang 21) PASS vs. Rust+C++-OCCT-FFI-Sanitizer ABI-blockiert; Benchmark-Serie `5/5` PAR3, `3/3` PAR4, `3/3` Default-10T (**kein `10/10`-Soak behauptet**, `7` Langzeitläufe offen; `bench56` Cold `112,7–113,1 s` unter strengem FIFO; globale OCCT-Exklusivität `~1,005×` & kein WCET für ununterbrechbare OCCT-Phasen).

---

## Nächster geplanter Entwicklungsfokus (ab Zyklus 19 — reines CAD, kein CAM)

- **Strikter Fokus auf reines CAD (kein CAM):** Die nächsten Entwicklungszyklen konzentrieren sich ausschließlich auf reine CAD-Kern-, Desktop-GUI-, Baugruppen-, Skizzier-, Zeichnungs-, Datenintegritäts- und Verifikationsfähigkeiten. Eigenständige CAM-Weiterentwicklungen liegen außerhalb dieses Fokus (separates Companion-Repository `hainbuch-cam`).
- **Nächster Hauptzyklus — Zyklus 19 (STEP-Feature-Erkennung / STEP Feature Recognition):** Ausbau und deterministische Härtung der nativen STEP-/B-Rep-Feature-Erkennung (reines CAD, ohne AI/MCP-Abhängigkeit, mit strenger Fail-Closed-Geometrie- und Topologie-Verifikation).
- **Offene Verifikations- und Härtungspunkte (siehe [CROSS_PLATFORM_CI_STATUS.md](CROSS_PLATFORM_CI_STATUS.md) §4):**
  - Abschluss der offenen `7` aufeinanderfolgenden Default-10-Thread-`engineering_benchmarks`-Langzeitläufe für das `10/10`-Soak-Kriterium (aktuell `3/3` PASS) sowie Beobachtung des schmalen `bench56`-Cold-Headrooms (`112,7–113,1 s` vs. `< 120,0 s`) unter strenger FIFO-Fairness; vollständiges Rust+C++-OCCT-FFI-Sanitizer-Linking auf Linux (Clang/Rust + `-Zbuild-std` + Sanitizer-OCCT).
  - Ausführung gehosteter GitHub-Actions-CI-Läufe auf nativen Linux- (`ubuntu-latest`), macOS- (`macos-15`) und Windows- (`windows-latest`) Runnern (aktuell `0` Check-Runs auf `b6aacf4`).
  - Weitere native Desktop-CAD-Workflow-Härtung (interaktive OS-GUI-Verifikation, verbleibende reine CAD-Modellier-, Baugruppen-, STEP-AP242- und Windows-Runtime-Folgearbeiten).
