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

## Phase 4 – Baugruppen (Assembly) *(Nächster Schritt)*

- Eigenes Baugruppen-Dokumentformat (`.hcasm`) mit Referenzierung mehrerer `.hcad`-Bauteile und STEP-Komponenten.
- Verknüpfungen (Mates: Konzentrisch, Deckungsgleich, Abstand, Parallel, Winkel) inklusive starrer, Dreh- und Schiebegelenke.
- Echtzeit-Kollisionsprüfung (`BRepExtrema_DistShapeShape`), Explosionsdarstellungen und automatische Stückliste (BOM).

---

## Phase 5 – Engineering & Fertigung

- **2D-Zeichnungsableitung (`.hcdrw`):** OpenCASCADE HLR (`HLRBRep_Algo`) für Vorder-, Seiten-, Drauf- und Schnittansichten, ISO-Bemaßungen, Form- und Lagetoleranzen (GD&T) sowie Vektor-PDF-, DXF- und DWG-Export.
- **Simulation (FEM):** Vernetzung, Lager- und Lastdefinition, Spannungs-, Verformungs- und Sicherheitsfaktor-Analyse.
- **CAM & Fertigungsübergabe:** 2,5D-, 3-Achs- und 5-Achs-Werkzeugwege, Werkzeugbibliothek, Materialabtragssimulation, G-Code-Ausgabe und STEP-basierte Fertigungsübergabe.
