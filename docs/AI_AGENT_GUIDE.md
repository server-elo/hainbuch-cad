# Hainbuch CAD — AI-Agent Integration Guide (`hainbuch-mcp` & `hainbuch-cli`)

Ab **Version v19.4.0** ist Hainbuch CAD vollständig für evidenzbasierte KI-Agenten (Antigravity, Claude Code / Claude Desktop, Cursor, OpenCode, Codex und eigene Automations-Pipelines) optimiert — inklusive **Durchgängiger Floating-Origin-Mesh-Architektur, kryptografischer DAkkS-/ISO-17025-Laborsignaturen, `FemIntegrityCertificate` + `NODE_STRUCTURAL_FEM`-Evidenzanbindung, komplexer Multi-Feature-TNP-Reparatur, 64-Feature-/2.000-Teile-Großskalen-Benchmarks & modularer `document/`-/`evidence/`-Architektur (C++-`tessellate_shape`-`origin_offset_mm` + verlustfreie `local_positions`/`local_edge_positions` für `1 µm`-Präzision bei `750.000+ mm` in `RenderMesh`, `wgpu`-Viewport & Headless-Renderer, `TrustedCalibrationLabRegistry` + `sign_as_laboratory()` + `ValidationPolicy::accredited_lab_signed_release()`, automatisches `FemIntegrityCertificate` mit 6-DOF- & Knotenfeld-Manipulationsschutz via `attach_fem_evidence()`, atomare 3-Feature-TNP-Reparatur auf gesplitteten Flanschen, 64-Feature- & 2.000-Teile-Benchmarks — abgesichert durch `val28` & `bench56`)**, **Akkreditierter Kalibrierzertifikate, GUM-Unsicherheitstrennung, OCCT-/Solver-Versionsbindung, transaktionaler TNP-Reparatur (`DomainCommand::RepairTnpReference`), STEP-Einheiten-Rekursionslimit (`64`), Headless-`f64`-Floating-Origin-Rendering & reproduzierbarem CAD-Performance-Benchmark-Report (`PhysicalCalibrationCertificate` + `PhysicalMeasuredSample` + `ValidationPolicy::accredited_production_release()` mit Typ-A/Typ-B-$k=2$-GUM-RSS, unveränderlicher `model_uncertainty` getrennt von `measurement_uncertainty` & `combined_rss_uncertainty`, Live-`hainbuch_kernel::occt_version()`-Bindung in `SolverIdentity`/Evidence/`RebuildCache`/`part_content_key`, transaktionaler Pre-Feature-`ExactOne`-TNP-Reparatur inkl. Dry-Run in Core & Desktop-Assistent, `MAX_STEP_UNIT_RECURSION_DEPTH = 64`, jitterfreiem `f64`-Floating-Origin-Software-Renderer bei `100.000+ mm` und 7-Subsystem-Performance-Report — abgesichert durch `val27` & `bench55`)**, **Evidence-HMAC-/Stale-Geometry-/History-Härtung, CommandEngine-/STEP-/Job-Fail-Closed-Schranken, deterministischem Gmsh/CalculiX & ToleranceScan-Sicherheit sowie Floating-Origin-Kamera-Präzision (HMAC-gebundene `nodes`-Map-Keys & `NODE_ID_MISMATCH`, lückenloses `geometry_stale`-Release-Gate, historische Physical-`FAIL`-Immunität bei Re-Test & Edit+Revert, rohes `manufacturer_max_rpm`-Hashing, strukturierte Fehleridentitäts-Diffs & verpflichtender Infeasible-Repair-Rollback unabhängig von `auto_rollback_on_error`, fail-closed `CONVERSION_BASED_UNIT` ohne `MEASURE_WITH_UNIT`, monotones `JobContext::with_resource_limits()`, deterministisches Gmsh `General.NumThreads = 1` + `Mesh.RandomSeed = 1`, `tolerance_scan`-Endlichkeits-/`.frd`-Härtung und auslöschungsfreies `camera.rs` `pan()`/`fit_bbox()` — abgesichert durch `val26` & `bench54`)**, **ganzheitlichem 6-Crate-Deep-Bug-Sweep (überlaufgesichertem C++-Kuhn-Munkres-Matcher ohne Dummy-Spalten-Fehlablehnung, 37 weiteren abbrechbaren OCCT-FFI-Locks, atomarem `StagedCacheCommit` ohne Abbruch-/Rollback-Cache-Verlust, aktiver Feature-Verifikation in `GeometryVerificationPolicy` & Batch-Provenance-Schutz, exakter quadrierter/kubierter STEP-SI-Präfix-Skalierung & fail-closed GVP-Prüfung, orthogonalem `SparseGivensQr`, ISO-965-1-Tabelle-2- & `LH`/`RH`-Gewindeprüfung, exaktem 2×2-Isometrie-Triad-Drag, Desktop-/Web-Dry-Run- & Preview-Härtung sowie MCP-`failure_report` + `cad_edit_feature(action="repair_fit")` + `caxif_gvp_injected` — abgesichert durch `val25` & `bench53`)**, **Memory-Safe Owning TLS Cancellation, Hierarchischer Mehrstufen-Fuel-Abrechnung, Strenger 7-Kriterien-Geometrie-Verifikation & Fail-Closed STEP-Einheitenauflösung (`!Send + !Sync` `ScopedOcctCancelGuard` + `with_occt_cancellation()` mit besitzendem C++-`shared_ptr`-TLS-Stack, abbrechbarer `recursive_timed_mutex`-OCCT-Warteschlange & nativem ASan+UBSan-CI-Gate, unveränderlichem `FuelState`-Limit + deadlock-freier 3-Ebenen-Abrechnung, gemeinsamer `GeometryVerificationPolicy` inkl. atomarer Cache-Übernahme & Batch-`RepairVerificationRecord`s sowie zyklusgeschützter Fail-Closed-STEP-Einheitenprüfung — abgesichert durch `val24` & `bench52`)**, **Strict Fuel Invariants, Transaktionaler Geometrie-Reparatur-Verifikation & End-to-End OpenCASCADE Cooperative Cancellation (Check-Before-Write-`FuelState` & versiegelte Subtask-Kontexte, verpflichtende kryptografische `RepairProvenance` + `RepairVerificationStatus::{GeometricallyVerified, BoundConformingButInfeasible}` mit atomarem OCCT-Rollback sowie echte C++-`Message_ProgressIndicator`-Abbruchpropagation über `ScopedOcctCancelGuard` & `rebuild_incremental_cancellable` — abgesichert durch `val23` & `bench51`)**, **Deep-Audit-Härtung (grenztreuer Sub-Mikrometer-`GeometryFit`-Rundung ohne `1e-3`-Untergrenze, kryptografischer/TNP-gebundener `RepairProvenance` mit Stale-Ablehnung & transaktionaler Dry-Run-Vorschau, atomarer globaler Vorab-Subtask-Fuel-Reservierung `reserve_subtask_budget` sowie 19 Core-/Desktop-/Web-CAD-Zuverlässigkeitsfixes — abgesichert durch `val22` & `bench50`)**, **UI/UX Excellence (semantischem Light-/Dark-/High-Contrast-Designsystem mit WCAG-AAA-Kontrast & synchronisiertem 3D-Studio-Backdrop für Desktop & Web-CAD, einheitlicher `CommandRegistry` + globaler `Ctrl+K`-Command-Palette mit Fuzzy-/DE-EN-Synonym-Suche, Favoriten & Verlauf, asynchronem abbrechbarem 3D-Feature-Preview-Worker ohne UI-Thread-Blockade, On-Canvas-Inline-Zahleneingabe + 3D-Handles für Fillet/Chamfer/Shell, 3D-On-Canvas-Fehler-Callout mit Ein-Klick-Reparatur & DAG-Auswirkungsvorschau)**, **Certified Math Extremwert-Absicherung, Fehlerklassifikation & Ein-Klick-Geometriereparatur (überlauffreie `orient2d_exact`/`orient2d_sign`-Prädikate bis `±f64::MAX` inkl. Subnormals mit unabhängiger rationaler BigInt-Referenz, strikt nach außen gerundetem `Ivl::ball` & nichtnegativem `Ivl::sqrt_nonneg`, `ErrorClass::Unclassed`-Trennung für unbewiesene Kernel-Fehler & exakter `<=`/`<`/`>=`/`>`-Grenzwertformatierung, atomar saturierendem `JobContext`-Fuel & deterministischen `subtask_budget`-Teilbudgets sowie einheitlicher Ein-Klick-`RepairFeatureGeometryFit`-Reparatur & 3D-Kanten-/Flächen-Hervorhebung in Desktop PropertyManager, Command Engine und Web-CAD — abgesichert durch `val21` & `bench49`)**, **Industrial Hardening (Workspace-weiter Zero-Panic-Produktionsgarantie über alle 6 Crates, normgerechter ISO-965-1:2013-Gewindetoleranz-Engine + DIN 103 `Tr` / ASME `UNC`/`UNF` / `NPT` via `cad_measure(mode="iso965_thread")`, CAx-IF STEP Geometric Validation Properties für Import-Verifikation & Export-Einbettung, typisiertem `GeometryFailureReport` + Binary-Search-`GeometryFit` + `GeometryRemedy` für Fillet/Chamfer/Shell, exakten `u128`-Vorzeichenprädikaten & nach außen gerundeten `Ivl`-Toleranzwachstums-/Approximations-Zertifikaten, deterministischem `JobContext`-`Fuel`-Budget, konservativer analytischer Mesh-zu-B-Rep-Rekonstruktion & Gauß-Krümmungs-Abwicklungsprüfung — abgesichert durch `val20` & `bench48`)**, **Mathematical & Geometric Identity Hardening (typisiertem CMM-`CovarianceResult` ohne Null-Unsicherheit bei ungültigen Daten, exakt $SO(3)$-rotationsinvariantem physikalischem GLS-Korrelationsmodell $\Sigma_\xi = (J^T C^{-1} J)^{-1}$, CMM-`SurfaceCoverageReport` & `CmmConformanceScope::{SurfaceConformant, MeasuredPointsOnly, NonConformant, NotVerified}`, strenger C++-Healing-Flächenidentität mit Pflicht-Normalen/-Krümmung, Wire-/Isoperimetrie-/Kurventyp- & bidirektionaler Rand-Hausdorff-Prüfung sowie exaktem globalem Kuhn-Munkres-Bipartite-Matcher mit globaler Second-Best-Mehrdeutigkeitsprüfung — abgesichert durch `val19` & `bench47`)**, **Kernel-to-Metrology Integrity Chain (striktem globalem 1:1-C++-Healing-History-Matcher mit Mehrdeutigkeitsablehnung, skalen- & spaltbewusster `GeometryTolerancePolicy` + `BooleanRecoveryReport`, 3-Zustands-`BrepProjectionStatus` ohne `NaN -> 0,0`-Koerzierung, harter Blockierung zyklischer DAGs & ungültiger Parameterbindungen mit `geometry_stale`-Evidenzgate, selektiver Multi-Body-DAG-Branch-Cache-Wiederverwendung, statistischer 6×6-CMM-ICP-Registrierungskovarianz mit 2-Stufen-ICC-`N_eff` & Punkt-Unsicherheitsfortpflanzung, adaptiver G2-Stetigkeitsverfeinerung & Live-OCCT-Mutex-Profiling — abgesichert durch `val18` & `bench46`)**, **zertifizierter STEP-AP242-PMI-`FaceSignature`-Stale-ID-Absicherung (`sync_pmi_bindings()`, `StepPmiBindingSource::VerifiedFaceSignature`, vollständigem `StepPmiExportReport`), Präzisions-TNP-Vollständigkeitsprüfung (`<= 0,25 mm` Schwerpunktkappung, strikte Normalen-/Flächenprüfung & Pflicht-Fingerabdrücke), echter trilinearer 3D-FEM-Volumen-Sondeninterpolation inkl. 4-Netz-GCI-Prüfung lokaler 3D-Spannungssonden sowie dem 10-Komponenten-Industrial-Mechanical-CAD-Reference-Lab (`industrial_cad_lab`, `val17`, `bench45`)**, **Geometry & Numerical Excellence** (exakte `O(nnz(R))`-Abhängigkeitspropagation & `ComponentDofStatus::Unverified` im Sparse-Assembly-Solver inkl. begrenztem Work-Stealing-Worker-Pool `<= 16`, Fail-Closed-TNP-Kantenschutz gegen Edge-Hijacking + skaleninvariante dimensionslose TNP-3.0-Flächen-/Kanten-Fingerabdrücke, striktes 4-Netz-FEM-Verifikationsgate & `FemVerificationLevel`, original-bezogene `ExploreAlternatives`-Zweigprüfung & orthogonaler Row-Sparse-Givens-QR-Skizzenlöser, exakter OCCT-G0/G1/G2-Flächenstetigkeits- & lokaler B-Rep-Toleranzprüfung `audit_surface_continuity()` sowie echtem Zero-Copy-`rebuild_shared_mesh()`), **Sparse 6-DOF Assembly Solver** (Connected-Component-DSU-Clustering, Block-Sparse-Jacobi, RCM-Sparse-LDLT, inkrementelle Sparse-Givens-QR & 3D-AABB-BVH-Broad-Phase für 1.000+ verknüpfte Komponenten), **einheitlicher Sketch-`BranchPolicy` (`preserve | allow_explicit_flip | explore_alternatives`) + RCM-Sparse-LDLT-Skizzenlöser für 1.000+ gekoppelte Constraints**, **Geometry Quality Engine** (`OperationQualityReport`, binäre `find_max_fillet_radius()`-Diagnose, Shell-Selbstüberschneidungs-Vorabprüfung & atomarer Rollback), **Cache 2.0** (`Arc<RenderMesh>`, Byte-Budget-Eviction, DAG-Zykluserkennung & Trailing-Non-Solid-Fast-Path), **TNP 3.0** (Multifaktor-Geometrie-Fingerabdrücke), **FEM 6-DOF-Momentengleichgewicht & unabhängiger 4-Netz-Richardson-Prüfung**, **GPU-Floating-Origin-Präzision**, **Automatisiertem CAD Quality Laboratory (`cad_quality_lab`)**, **Engineering Evidence Graph** (SHA-256-Vollpayload-Provenienz, RFC-2104-HMAC-SHA256-Signatur, selektive DAG-Invalidierung, getrenntes `solver_verdict` + `PhysicalValidationRecord`, einheitliches `evaluate_release`-Policy-Gate, `UncertaintyBudget`, `graph_certificate_sha256`), **4-Eckpunkt-Worst-Case- & echter Pareto-Front-Spannmittel-Optimierung** (`cad_optimize_part action="workholding_multifidelity"`), **Unified Command Engine** mit transaktionaler Warm-Cache-Isolation (einheitlich über Desktop, Web `POST /api/command`, CLI & MCP), vollständig gekoppelter anisotroper & gedämpfter 4-DOF-Rotordynamik mit elliptischer 1X-Orbit-Antwort & expliziter Singularitätserkennung, physikalisch nachgeprüfter DIN-6386-Spannkraftkurven-Kalibrierung inkl. Parameterunsicherheiten (`measured_rpm_force_n`), BVH-beschleunigtem CMM-Vergleich mit ISO-5459-Datum-A+B-Ausrichtung & ISO-14253-1-Guard-Band, typisierter Skizzen-`ConflictAnalysis`-MUS-Diagnose & Homotopie-Lösungszweig-Schutz (`solve_preserving_branch`), strikter OpenFOAM-Kontinuitätsprüfung (`ConservationStatus::Missing -> NotVerified`), 10-Disziplinen-Validierungslabor (`val01`–`val20`), Geometrie-Regressionskorpus, kooperativem `JobContext`-Abbruch, persistenten TNP-FEM-Randbedingungen, adaptiver 3-Netz-Richardson-FEM-Netzkonvergenz (mit Vorab-DOF/RAM-Budget, strengen GCI-Grenzen & Richardson/GCI), typisierten physikalischen Einheiten & gekoppeltem `EngineeringScenario`, nichtlinearer Spannkraft-Betriebsfenster-Analyse (`Lamé` + kryptografisch SHA-256-geprüfter Hersteller-Spezifikation), 2-Stufen-B-Rep-Wandstärkenanalyse, analytischer + bidirektionaler 4-DOF-Kreisel-Rotordynamik (`Campbell`), 3D-Toleranz-Monte-Carlo (inkl. 95-%-Konfidenzgrenzen & Quantil-`Cpk`), echtem CMM-Soll-Ist-Punktwolkenvergleich (`Kabsch` + Point-to-Plane-ICP), Live-GUI-Bridge (`hainbuch-mcp --connect`), **4 sauber getrennter Engineering-Studio-Labs** (**Messlabor & Wuchten**, **CalculiX `ccx` & 360°-Toleranz-Lab** mit gebündeltem Gmsh + CalculiX `ccx`, **OpenFOAM CFD KSS/Späne/Windage-Lab** und **Closed-Loop Bauteil- & Spannmittel-Optimierer**), **industrieller Mesh-Engine** (`BRepTools::Clean` Live-Tessellierung, STL-Coplanar-Unify, Wasserdichtigkeits-/Volumen-Audit & Triangle-Wireframe-Overlay), **exaktem OCCT-3×3-Trägheitstensor & ISO-1940-1-Wuchtgüte**, **3D-B-Rep-ISO-1101-Rundlauf-(`TIR`)- & ISO-14253-1-Guard-Band-GD&T-Prüfung**, **ISO 2768-1/2 & 1D-Toleranzkette (Worst-Case/RSS/`Cpk`)**, **360°-„Angst-Toleranzen“-Sensitivitätsscanner + Auto-Defeaturing + Mehrkörper-CalculiX-`.inp`-Export & Live-`ccx`-Solver (`cad_tolerance_scan`)**, **OpenFOAM CFD (`cad_openfoam_cfd`)**, **Closed-Loop Bauteil-Optimierung (`cad_optimize_part`)**, OCCT-`BRepTools_History`-Topological-Naming & TNP-Reparatur-Assistent, **Stahlbau-Schweißkonstruktionen** (`weldment_frame` DIN/EN `IPE`/`HEA`/`SHS`/`RHS`/`L` + Zuschnittliste), **DIN-2605-Rohrleitungs-Routing** (`pipe_routing` mit CNC-YBC-Biegeliste), variabler Verrundungen (`R1 -> R2`), Multi-Thickness-Schalen, **Persistentem SHA-256 Mesh-Disk-Cache (Lightweight LDR)**, **GPU-Instancing mit dynamischem PBR, 6-Ebenen-Frustum-Culling & Distanz-LOD**, **Eingebautem Git-PDM & 1-Klick-Visuellem 3D-Geometrie-Revisionsvergleich (Diff-Viewport)**, **Live-GPU-Zebrastreifen- & Krümmungsanalyse-Shadern**, **Live-3D-MBD-PMI-Overlay**, **3D-Flächen-Mate-Picking**, **Baugruppen-Konfigurationen** & **Top-Down In-Context Baugruppen-Referenzen** (`in_context_links`), exakter `BRepBndLib::AddOptimal`-Geometrie-Bounding-Boxes, deterministischer Engineering-Planung & -Verifikation (`cad_plan_engineering_design`, `cad_verify_engineering`), **Skizzierer 2.0** (analytische 2D-Ellipsen, offene/geschlossene 2D-B-Splines, `Sketch3D` & $C^2$-3D-B-Spline-Sweeps), **DIN-6935-Blechkonstruktion** (**Kantenlaschen, 180°-Umschläge/Hems & Z-Abkröpfungen/Jogs**) & B-Rep-zu-Blech-Konverter (`cad_sheet_metal`, `cad_convert_sheet_metal`), Pro-Flächenmodellierung (**`guide_loft`**, **`curve_driven_pattern`**, **`G1`-`boundary_patch_g2`**, `surface_trim`, `surface_extend`, `surface_knit`, `ruled_surface`, `thicken_surface`, `fill_patch`), **ISO-286-1:2010-Passungsrechner** (`cad_iso286_fit`), Modell-Revisionsvergleich (`cad_diff_models`), **Technischen Zeichnungen 2.2** (WYSIWYG-Canvas, ISO 216 `A4`–`A0`, **3D-assoziative Maße**, **automatische Mittellinien/Lochkreise**, **ISO-2553-Schweißsymbole**, Einzelheits-/Hilfsansichten, **Stufenschnitte**, **Bruchansichten**, Bohrungstabelle & alle **12 ISO-GPS/GD&T-Symbole**), **Baugruppen 2.0 & DIN/ISO-Normteil-Toolbox** (`cad_toolbox`), NAFEMS- & CalculiX-kreuzverifizierter Live-3D-Statik-/Modal-/Thermik-/**Thermo-Mechanik**-/**J2-Elastoplastizität**-/**Großer Verformung (`nlgeom`)**-/**N-Körper-Coulomb-Kontakt**-/Beul-FEM, Direktbearbeitung (`DeleteFace` / `MoveFace` / `SplitFace` / `DeepHeal`) sowie **nativem OCCT-XCAF-STEP-AP242-Semantic-PMI**, **3MF**, **URDF**-Robotik, IGES, STL, BREP, OBJ und glTF-2.0-I/O.

Statt UI-Klicks zu simulieren, steuern KI-Agenten direkt den nativen **OpenCASCADE B-Rep-Kern** über:

1. **`hainbuch-mcp`** — Offizieller **Model Context Protocol (MCP `2024-11-05`)** JSON-RPC-2.0-Server über `stdio` mit **36 typisierten CAD-Werkzeugen**, deterministischer Engineering-Planung & unabhängiger Verifikation, 360°-Toleranz-Sensitivitätsscan & Live-Mehrkörper-CalculiX-`ccx`-Solver (`cad_tolerance_scan`), OpenFOAM-CFD-KSS/Windage & Case-Export (`cad_openfoam_cfd`), Closed-Loop-Bauteil-Optimierung (`cad_optimize_part`), Topologie-/Metrologie-/Wuchtgüte-Abfrage, DIN-6935-Blechkonstruktion, ISO-286-Passungen, Modell-Diff, parametrischer DIN/ISO-Normteil-Toolbox, Direktbearbeitung & Deep-Healing, B-Rep-Feature-Erkennung, CSV-Design-Tables, exakter B-Rep-Messung, DFM-Prüfung, Baugruppen-/Kinematik-/CAM-/FEM-Statik-/Thermik-/Beul-/Modal-Pipeline, Multi-Format-Export (`step|iges|stl|brep|obj|gltf`), Dry-Run/Auto-Rollback-Schutz und **eingebettetem Zero-GPU 3D-PNG-Renderer** (`image/png` mit DEFLATE-Kompression, 2× SSAA und `F<id>`-Flächen-Badges).
2. **`hainbuch-cli`** — Headless `--json`-Kommandozeile (`new`, `inspect`, `topology`, `render`, `export`, `dfm`, `verify`, `featureworks`, `cam`, `fem`, `modal`, `drawing`, `heal`, `direct-edit`, `batch`) für Shell-Agenten, Batch-Skripte und CI/CD-Pipelines.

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
| `cad_cam_generate` | CNC-CAM-Programmierung (Fanuc/ISO `G84`, Siemens 840D `CYCLE83`/`CYCLE84`/`CYCLE800`, Heidenhain TNC `CYCL DEF 200`/`CYCL DEF 207`/`PLANE SPATIAL` + `M8`) mit Mehrachs-Gewindebohren, interner Bohrungserkennung, Helix-Zirkularfräsen, Gouge-Check, 2.5D-Swept-Capsule-Sicherheitsprüfung & optionalem NC-Dateiexport |
| `cad_drawing_annotate` | ISO-216-Blattformat (`sheet_size: A4|A3|A2|A1|A0`, `orientation: landscape|portrait`), automatische Bohrungstabelle (`show_hole_table`), Einzelheitsansichten (`detail_views`), Hilfsansichten (`auxiliary_views`), manuelle Fertigungsmaße (`manual_dimensions`), Bezugsbuchstaben (`datum_tags`) und alle **12 ISO-GPS-/GD&T-Symbole** (`straightness`, `flatness`, `circularity`, `cylindricity`, `profile_line`, `profile_surface`, `parallelism`, `perpendicularity`, `angularity`, `position`, `concentricity`, `runout`) auf dem aktiven `DrawingDocument` anlegen (inkl. SHA-256-Fingerabdruck-Status) |
| `cad_generate_drawing` | Technische 2D-Zeichnung mit OpenCASCADE-HLR, ISO-216-Formaten (`A4`–`A0`, `orientation: landscape|portrait`), Einzelheitsansichten (`detail_views`), Hilfsansichten (`auxiliary_views`), automatischer Bohrungstabelle (`show_hole_table`), DIN-ISO-6410-1-3/4-Gewindekreisen, DIN-82-Rändel-Callouts, skalierungsunabhängigem Halbschnitt & 45°-Schraffur sowie voller Parität für Maße/Datums/alle 12 GD&T-Symbole/BOM/Ballons als `svg`, `pdf` oder `dxf` |
| `cad_export` | Multi-Format-Export als `step` (ISO 10303), `iges`, `stl`, `brep`, `obj` (Wavefront Mesh) oder `gltf` (eigenständiges glTF 2.0 inkl. eingebettetem Base64-Binärpuffer & PBR-Material) mit SHA-256-Geometrie-Fingerabdruck |
| `cad_iso286_fit` | Exakte ISO-286-1:2010-Passungsberechnung (`nominal_dia_mm`, `hole_zone`, `shaft_zone`) mit Spiel-/Übergangs-/Übermaßpassung und Zeichnungs-Callout |
| `cad_diff_models` | Parametrischer & geometrischer Revisionsvergleich gegen `compare_path` (`.hcad`) oder inline `compare_doc` (Volumen-, Masse-, Bounding-Box-, Feature- & Topologie-Delta) |
| `cad_convert_sheet_metal` | Konvertiert einen aktiven 3D-B-Rep-Körper (inkl. importierter STEP-/IGES-Bleche) automatisch in ein parametrisches DIN-6935-`SheetMetalPart` mit optionalem Laser-DXF-Export |
| `cad_plan_engineering_design` | Deterministischer Engineering-Planer: prüft Anforderungen (`flange`, `shaft`, `bracket`, `housing`, `enclosure`, `custom`), meldet fehlende oder widersprüchliche Maße, berechnet DIN/ISO-Standardwerte und erzeugt ein fertiges `EngineeringSpec` |
| `cad_verify_engineering` | Unabhängige deterministische Engineering-Verifikation des aktiven Modells (Rebuild, B-Rep-Prüfung, **Watertight-Mesh-Qualitätsaudit**, Volumen/Masse/**Trägheitstensor & ISO-1940-1-Wuchtgüte**, **3D-GD&T/Rundlauf-Prüfung**, Bounding-Box, DFM, optionaler STEP-Roundtrip, ISO 286 & Statik-/Thermik-/Beul-FEM) mit SHA-256-Fingerabdruck, `PASS`/`WARN`/`FAIL`-Urteil und Korrekturhinweisen |
| `cad_tolerance_scan` | **360°-„Angst-Toleranzen“-Sensitivitätsscanner**, **Auto-Defeaturing** (`defeature_preview`), **Einzelteil- & Mehrkörper-CalculiX-`.inp`-Export** (`export_calculix`) und **Live-CalculiX-`ccx`-Solver** (`run_calculix` / `full`) mit elastischem Ausmitteln, 1D-`B31`-Schraubenvorspannung (`*PRE-TENSION SECTION`), echtem 2-Körper-`*CONTACT PAIR`, `.frd`-Ergebnisparser, Überbestimmungs-Erkennung und Ampel-Ranking (`GRÜN/GELB/ROT`) |
| `cad_openfoam_cfd` | **OpenFOAM CFD (KSS, Späne & Windage)**: Sofort-Strömungsanalyse (`analyze`: `Re`, Druckverlust, Durchfluss, kubische `h³`-Spaltleckage, Windage-Verlustleistung `[W]`, Späne-Score), vollständiger **15-Datei-OpenFOAM-Case-Export** (`export_case` inkl. `MRFProperties`, `snappyHexMeshDict`, OCCT-STL, `Allrun`, sandboxed) und Live-Solver (`run_solver`) |
| `cad_optimize_part` | **Closed-Loop Bauteil-Optimierer** (`snapshot | auto_balance | apply_tolerances | add_kss_channels | tune_parameters`) mit `dry_run`, Auto-Rollback, Undo & Live-Sync: bohrt z. B. automatisch ISO-1940-1-Wuchtbohrungen (Vorher/Nachher-Scorecard), übernimmt Angst-Toleranzen in `pmi_gdt`, setzt symmetrische KSS-Spülkanäle und tunt Werkstoff/Parameter |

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

# Automatisierte DFM-Fertigungsprüfung, Engineering-Verifikation & B-Rep-Feature-Erkennung (JSON)
hainbuch-cli dfm flansch.hcad
hainbuch-cli verify flansch.hcad --step-roundtrip
hainbuch-cli featureworks flansch.hcad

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
