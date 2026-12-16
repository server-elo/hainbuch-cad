# Hainbuch CAD – Entwicklungs-Roadmap (SolidWorks-Niveau)

Dieses Dokument beschreibt den strukturierten Ausbauplan von **Hainbuch CAD** hin zu einem vollwertigen, industrietauglichen mechanischen 3D-CAD-System auf SolidWorks-Niveau – konsequent aufbauend auf dem bestehenden Rust-, OpenCASCADE-7.9.3-, `hainbuch-sketch`- und Web/Desktop-Kern.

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

- **2D-Zeichnungsableitung (`.hcdrw`, `crates/hainbuch-core/src/drawing.rs`):** OpenCASCADE HLR (`HLRBRep_Algo` + `HLRBRep_HLRToShape`) für Vorder-, Seiten-, Drauf- und Schnittansicht (`Schnitt A–A`) inkl. sichtbarer & verdeckter Kanten, automatischer ISO-Hauptbemaßung, GD&T-Toleranzrahmen (ISO 1101), Hainbuch-Schriftfeld sowie nativem **SVG-, Vektor-PDF-1.4- und AutoCAD-DXF-Export**.
- **3D-Strukturmechanik / Simulation (FEM, `crates/hainbuch-core/src/fem.rs`):** Automatische 3D-Hexaeder-Vernetzung (`H8`-Elemente via `BRepClass3d_SolidClassifier`), lineare 3D-Elastizität mit flächengewichteten Lasten, Jacobi-vorkonditioniertem Conjugate-Gradient-Solver (PCG), Von-Mises-Vergleichsspannung, Verformungsfeld und Sicherheitsfaktor-Farbskala direkt im 3D-Viewport.
- **CAM & Fertigungsübergabe (`crates/hainbuch-core/src/cam.rs`):** Werkzeugbibliothek (5 Werkzeuge mit werkstoffabhängigen Schnittdaten), 2,5D-Plan- und Konturfräsen, automatische Bohrungserkennung mit `G83`-Bohrzyklen, 3-Achs-Abzeilen auf dem B-Rep-Netz, 5-Achs-3+2-Anstellung (`G68.2` / `A`/`B`) für geneigte Flächen, animierte 3D-Werkzeugsimulation und DIN/ISO-**G-Code-Export (`.nc`)**.

---

## Release 3.0 – Professioneller Desktop-CAD-Workflow *(Umgesetzt)*

- **Modulare Desktop-Architektur (`crates/hainbuch-app/src/`):** Saubere Trennung in `document/` (atomares Transaktions-/Undo-System, Crash-Recovery), `viewport/` (NaN-freier AABB-BVH, `SelectionEngine`, View Cube, echte OpenCASCADE-Schnittflächen, Multi-Selektion + Ghost-Preview wgpu-Renderer), `commands/` (`PendingFeatureCmd` mit Live-Vorschau, interaktive `SketchEditorState`), `ui/` (separater linker hierarchischer FeatureManager + rechter PropertyManager + Ribbon + Statusleiste + Dialoge) und `workspaces/`.
- **Interaktiver 2D-Maus-Skizzierer (`hainbuch-sketch` + `workspaces/sketch_2d.rs`):** Linie/Kette, Mittellinie, 2-Punkt-Rechteck, Kreis (M+R), 3-Punkt-Bogen, Langloch, Power-Trim an Schnittpunkten, Verlängern, Teilen, Live-Ziehen mit Echtzeit-Solver, Intelligente Bemaßung, Fang-Engine (Ursprung, Endpunkt, Mittelpunkt, H/V-Inferenz, Raster) und SOLIDWORKS-Farbstatus.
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
- **Aufgeräumte SOLIDWORKS-Bedienung & Navigation:**
  - Kompakte 5-Punkte-Menüleiste, strikter Schutz bestehender Skizzen (`active_sketch_id`) und direktes 3D-Drehen/Zoomen per Maus & Mac-Trackpad.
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
  - **CAM:** Konkave Bohrungserkennung über `FaceInfo::is_internal` + ≥270°-Bogenfilter (exakt 7 Bohrungen auf dem Hainbuch-Flansch ohne Fehlklassifikation von Ø64-Nabe oder Passfeder-Radien), Helix-Zirkularfräsen (`HELIX-ZIRKULARFRAESEN`) für Großbohrungen, OP4-Kugelfräser mit Normalen-Versatz + Drop-Cutter-Gouge-Schutz sowie echte 3+2-Schwenkplanes auf lokalem `(u, v, n)`-Rahmen mit nicht-trivialen Winkeln in Siemens `CYCLE800` und Heidenhain `PLANE SPATIAL` + `M8`.
  - **Zeichnungen:** Skalierungsunabhängiger Halbschnitt (`section_half_space`), echte 45°-ISO-Schnittschraffur über **SVG, PDF und DXF**, vollständige PDF/DXF-Parität für manuelle Maße, Bezüge, GD&T, Stückliste, Ballons mit Bezugslinien (echte DXF-`CIRCLE`/`TEXT`-Entitäten) und Mittellinien sowie echter Baugruppen-Werkstoff & Fingerabdruck.
  - **FEM:** Exakte Außenflächen-Filterung (`count == 1`) für Tet4/Tet10-Flächenlasten, explizite B-Rep-Flächen-Randbedingungen (`fixed_face_ids`, `load_face_ids`), neue quadratische 10-Knoten-Tetraeder **`FemMesherKind::ConformalTet10Gmsh`** (`gmsh -3 -order 2`, 4-Punkt-Gauss-Quadratur, Timoshenko-Kragbalken < 10 % Fehler), 6-Komponenten-Spannungstensor-Mittelung, globaler Nearest-Node-Fallback und PCG-Budget 2500 Iterationen.
- **Desktop-App 4.0 mit GGX-PBR, 3D-Overlays & Non-Blocking UX (`hainbuch-app`):**
  - `wgpu`-GGX-Cook-Torrance-PBR-Shader mit Studio-Fresnel-Umgebungsreflexion, Hemisphären-AO und nativer 3D-FEM-Von-Mises-Heatmap + 3D-CAM-Werkzeugweg-Overlay direkt im Haupt-Viewport (strikt Naga-validiert).
  - Sanfte Ease-in-out-Kameraübergänge, interaktive 3D-Zieh-Gizmos (`Extrude`/`RefPlane`/`SectionView`), korrigierte Parameter-Undo-Snapshots inkl. Werkstoff/Umbenennen/Ebenensichtbarkeit, PID-isoliertes Crash-Autosave mit Beenden-Bestätigung, ruckelfreies 2D-Zeichnungs-Ansichtsverschieben mit GD&T/Schraffur/Ballons, gedrosselte Ghost-Vorschau, nicht-blockierender FEM-Hintergrund-Worker sowie Desktop-Integration für **Tet10**, B-Rep-Flächen-Randbedingungen, **Rotationsschnitt** und **Profil-Sweep**.
- **KI-Agenten-Plattform 4.0 (21 MCP-Tools & komprimiertes 2×-SSAA-Rendering, `hainbuch-agent`):**
  - Pure-Rust RFC-1950/1951-DEFLATE-PNG-Encoder (~20× kleinere PNGs), vollständiger ASCII-5×7-Font, **2× SSAA** und **`annotate_ids`-Flächen-Badges (`F<id>`)** direkt im Zero-GPU-Renderer.
  - Ausbau von 15 auf **21 MCP-Tools** (`cad_edit_sketch`, `cad_measure`, `cad_dfm_check`, `cad_assembly_run`, `cad_cam_generate`, `cad_drawing_annotate`) inklusive `revolve_cut`, `sweep_profile`, `tet10` & B-Rep-Flächen-BCs sowie `hainbuch-cli` `dfm`, `cam` und `render --annotate-ids/--no-ssaa`.

---

## Release 4.1 – ISO-Gewinde (Innen/Außen), DIN 82 Rändeln, Einstiche & SOLIDWORKS 5-Zonen-UI *(Umgesetzt)*

- **Echte 3D-OpenCASCADE-Gewinde, Rändelungen & Einstiche (`hainbuch-kernel`):**
  - `BrepSolid::apply_helical_thread`: Analytische 3D-Helix (`Geom_CylindricalSurface` + `Geom2d_Line`) mit ISO-68-1-/DIN-13-60°-Trapezprofil für Innen- und Außengewinde (Rechts- & Linksgewinde, Anlauf-/Auslauf-Überstand, 30-Gang-Schutz, wasserdichte `BRepCheck_Analyzer`-Prüfung).
  - `BrepSolid::apply_knurl`: Echte 3D-DIN-82-Rändelgeometrie für `RAA` (achsparallel), `RGE` (Kreuzrändel ±30°), `RBL` (-30°) und `RBR` (+30°) über gebündelte `TopoDS_Compound`-Fräswerkzeuge.
  - `BrepSolid::apply_revolved_groove`: 360°-Rotationseinstiche für DIN-76-Gewindefreistiche und DIN-3771-O-Ring-Nuten (außen & innen).
- **ISO-261-/DIN-13-/ISO-228-/DIN-82-/DIN-76-Datenbank & automatische Mehrachs-Gewindeerkennung (`hainbuch-core/src/threads.rs`):**
  - Vollständige Normtabelle (`ISO_THREAD_SPECS`: Regelgewinde `M2`..`M36`, Feingewinde `M6x0.75`..`M30x1.5`, Rohrgewinde `G1/8`..`G1/2`) mit exakten DIN-336-Kernlochdurchmessern, DIN-EN-20273-Durchgangslöchern, 90°-Senkdurchmessern und DIN-76-Freistichmaßen sowie `KnurlPattern` (`DIN82_PITCHES_MM`, Callouts wie `RGE 0,8 DIN 82`).
  - Koordinatenunabhängige Mehrachs-Erkennung (`recognize_threads_from_mesh`) auf X-, Y-, Z- und beliebigen geneigten 3D-Achsen: führt geteilte Halbzylinder zusammen, erkennt DIN-336-Kernlöcher (`±0,12 mm`), modellierte 3D-Helix-Flächencluster (`BSpline`/`Other`) sowie Außenschäfte und liefert `RebuildOutput::{detected_threads, detected_knurls}`.
  - Neue parametrische Features **`FeatureKind::Thread`**, **`FeatureKind::Knurl`** und **`FeatureKind::Groove`** sowie erweitertes **`FeatureKind::HoleWizard`** (Gewindebezeichnung mit automatischem DIN-336-Kernloch, konische 90°-Senkung & optionales echtes 3D-Gewinde) inklusive DAG- & Parameter-Unterstützung.
- **2D-Zeichnungsableitung nach DIN ISO 6410-1 & Mehrachs-CAM-Gewindebohren (`drawing.rs`, `cam.rs`):**
  - Automatische Darstellung dünner **270°-(3/4)-Gewindekreise** nach DIN ISO 6410-1 mit `M8`/`M8 LH`- und DIN-82-Rändel-Callouts in **SVG, PDF und DXF** (echte DXF-`ARC`- & `TEXT`-Entitäten).
  - Neue CAM-Operation **OP 3C: GEWINDEBOHREN** für vertikale und horizontale Innengewinde mit synchronisiertem Steigungsvorschub (`F = S * P`) für Fanuc (`G84`), Siemens 840D (`CYCLE84` + `CYCLE800`) und Heidenhain TNC (`CYCL DEF 207` + `PLANE SPATIAL`).
- **Authentische SOLIDWORKS 5-Zonen-Desktop-UI (`hainbuch-app`):**
  - Klassische Menüleiste (`Datei | Bearbeiten | Ansicht | Einfuegen | Extras | Fenster | Hilfe`), gruppierter CommandManager, einklapp- & skalierbarer FeatureManager (inkl. Drag-and-Drop-Reihenfolge & ziehbarer Rollback-Leiste) und PropertyManager, heller SOLIDWORKS-Studio-Viewport mit HAINBUCH-Rot-Selektion / CAD-Blau-Hover, SOLIDWORKS-Mittelmaustaste + Mac-Trackpad-Navigation sowie dauerhafte Statusleiste mit Live-3D-Koordinaten.
- **KI-Agenten-Plattform 4.1 (`hainbuch-mcp` & `hainbuch-cli`):**
  - Volle Unterstützung für `thread`, `knurl`, `groove` und Gewinde-/Senkbohrungen in `cad_add_feature` & `cad_edit_feature` sowie automatische Ausgabe von `detected_threads` und `detected_knurls` in `cad_get_state`, `cad_inspect_topology` und `cad_dfm_check`.

---

## Release 4.2 – Deep SOLIDWORKS Workflow, Kernel-Selbstheilung, FeatureWorks, Modalanalyse & 25 MCP-Tools *(Umgesetzt)*

- **OpenCASCADE-Kernel-Selbstheilung, exakte 3D->2D-Projektion & Geometrieprüfung (`hainbuch-kernel`):**
  - 4-stufige Boolean-Selbstheilung (`run_boolean_with_healing<Op>` für `boolean_fuse`/`boolean_cut`/`boolean_common`: `fuzzy = 1e-5` -> `1e-4` -> `5e-4` -> `ShapeFix_Shape` auf Tiefenkopien + `5e-4`) mit automatischer Ablehnung degenerierter Sliver (`< 1e-5 mm³`).
  - Exakte analytische 3D-zu-2D-Projektion (`BrepSolid::project_face_boundary_2d` & `project_edges_to_plane_2d` -> `ProjectedCurve2D::{Line, Circle, Arc3Pt}`) für „Elemente übernehmen“ (Convert Entities) inkl. `GCPnts_UniformDeflection`-Diskretisierung nicht-paralleler Kurven und Segment-Deduplizierung.
  - Detaillierte B-Rep-Geometrieprüfung (`BrepSolid::validate_geometry_report` -> `GeometryAuditReport`) mit `BRepCheck_Analyzer`, Wasserdichtheitsprüfung (`open_shell_count`), Kurz-Kanten (`< 0,05 mm`) und Sliver-Flächen (`< 0,05 mm²`).
- **SketchXpert Auto-Repair & 3D-Kurven-Importer (`hainbuch-sketch`):**
  - Automatische Konflikt- & Redundanzreparatur (`Sketch2D::suggest_repairs` & `auto_repair`) mit mehrstufiger minimaler Bereinigung überdefinierter/widersprüchlicher Skizzen sowie `Sketch2D::add_projected_entities` mit Endpunkt-Verschmelzung (`1e-3 mm`) für geschlossene 2D-Konturen.
- **Profiler, CSV-Konfigurationstabellen, Norm-Bibliothek, FeatureWorks, Modalanalyse & Kinematik (`hainbuch-core`):**
  - **Leistungsbewertung (`FeatureTiming`) & Geometrieprüfung (`geometry_audit`)** direkt auf `RebuildOutput` sowie per-Konfiguration Parameter- & Werkstoff-Overrides in `PartConfiguration`.
  - **CSV-Konfigurationstabellen (`design_table.rs`):** `export_configurations_csv` & atomar validierendes `import_configurations_csv` (`ConfigName`, globale Parameter, `$MATERIAL`, `$SUPPRESS:<FeatureName>`).
  - **DIN/ISO-Norm-Konstruktionsbibliothek (`library.rs`):** 7 sofort einfügbare Normbausteine (`din6885_keyway`, `din3771_oring_groove`, `din76_thread_undercut`, `iso4762_m8_cbore`, `iso4762_m10_cbore`, `bolt_circle_6x_m8`, `din82_knurl_rge08`).
  - **STEP/B-Rep-FeatureWorks (`featureworks.rs`):** Automatische Erkennung von Durchgangs-/Sacklochbohrungen, ISO-Gewinden, zylindrischen/toroidalen Verrundungen, Fasen und Taschen/Nuten inkl. eingebettetem `GeometryAuditReport`.
  - **Baugruppen-Mate-Diagnose, Baugruppen-Features & Kinematik-Bewegungsstudie (`assembly.rs`):** `MateDiagnostic` (Ursache & Vorschlag), `AssemblyFeature::CutHole` sowie Mehrframe-Bewegungsstudie (`run_motion_study`: Rotation/Translation mit Kollisions- & Mindestabstandsprüfung).
  - **Zeichnungs-Explosionsansichten & Schriftfeld-Vorlagen (`drawing.rs`):** `DrawingDocument::{exploded, title_block_template}` mit differenziertem Stil für assoziative vs. `(REF)`-Maße in SVG, PDF und DXF.
  - **FEM-Modalanalyse (`fem.rs`):** Linear-elastische 3D-Eigenfrequenzanalyse (`run_modal_analysis`, Shift-Invert-Subspace-Iteration mit Rayleigh-Ritz-Jacobi für 1..6 Eigenmoden in Hz).
- **Deep SOLIDWORKS Desktop-UX 4.2 (`hainbuch-app`):**
  - Kontextabhängige 3D-Rechtsklick-Menüs für Planflächen, Zylinderflächen, Kanten und Bezugsebenen, 2D-Skizzierer mit „3D-Kanten übernehmen“, allen 12 farbigen Relations-Symbolen & SketchXpert-Reparaturbanner, Leistungsbewertung, Geometrieprüfung & FeatureWorks, CSV-Konfigurationstabellen, Norm-Bibliothek, visuellem Undo-Verlauf, Modalanalyse, Bewegungsstudie und Explosionsansicht.
- **KI-Agenten-Plattform 4.2 — 25 MCP-Tools (`hainbuch-agent`):**
  - 4 neue MCP-Tools (`cad_featureworks`, `cad_design_table`, `cad_modal_analysis`, `cad_motion_study`), erweiterte bestehende Tools (`cad_get_state` mit `feature_timings`/`geometry_audit`, `cad_edit_sketch` mit `auto_repair`/`convert_face_id`, `cad_add_feature` mit `type="library_item"`) sowie neue CLI-Befehle `hainbuch-cli featureworks` und `hainbuch-cli modal`.
