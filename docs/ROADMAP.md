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
