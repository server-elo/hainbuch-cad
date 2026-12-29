# Changelog

All notable changes to **Hainbuch CAD** are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

---

## [Unreleased — Entwicklungsstand Zyklus 19B4 / v19.25.4-Kandidat]

> **Status & Versionsabgrenzung:**
> - **Letzter veröffentlichter GitHub-Release (`/releases/latest`):** **`v19.2.1`** (`2026-12-24`).
> - **Annotierter Git-Tag & Cargo-Paketversion auf `main`:** Tag **`v19.4.0`** auf `main @ 1fc67a9`, Cargo-Paketversion **`19.4.0`** (`Cargo.toml` / `Cargo.lock` unverändert `19.4.0`; **kein veröffentlichtes GitHub-Release**).
> - **Aktueller Entwicklungsstand (Kandidaten-Branch):** **Zyklus 19B4 (`v19.25.4`-Kandidat — OpenFOAM-CFD-4-Schichten-Integrität, STEP-Semantik-Werkstoffprovenienz, Format-Konflikt-Sperre & ehrliches STL/IGES/FeatureWorks, Cross-Platform-Linux-Modal-Mode-Matching-Addendum `#557` & manuelle Desktop-/CLI-/MCP-/Batch-Parität** auf isoliertem Branch `fix/v19-25b4-cfd-interchange-integrity`, Basis `48f0bc81e168e5e4c3bd50733b17e6171fd65c01`; **unveröffentlicht / nicht auf `main` gemerged, kein PR, kein Tag oder GitHub-Release**). Ausschließlich Offline-1D-CFD-Screening / Offline-Case-Entwürfe und Offline-CAM-Vorprüfungen (**kein realer OpenFOAM-Solver-Lauf, kein realer CNC-Maschinenlauf und keine Fertigungs-/Maschinenfreigabe**); `crates/hainbuch-kernel/*`, `Cargo.toml`/`Cargo.lock`/`crates/*/Cargo.toml`, `examples/*`, `.github/*`, PR #11, **29 Geschwister-Worktrees** und historische C17–C19B3-Berichte bleiben **100 % unverändert**; autorisierte chirurgische Ausnahmen beschränken sich exakt auf `engineering_benchmarks.rs` (`bench36` Zeilen `5245-5247` & `5492-5534`, Gate-Verschärfung für `ap140_10000747` ehrlich `0` KSS-Kanäle ohne Schwellenaufweichung) und `crates/hainbuch-agent/src/mcp.rs` (additive Parameterbeschreibungen bei **exakt 36 MCP-Tools**, `0` neue Tools).
> - **Verifikationsstand (nur lokal auf macOS ARM64, ruhiger Host, einzelner sauberer Komplettlauf ohne versteckte Wiederholungen):** `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 HAINBUCH_REQUIRE_NIST=1 cargo test --release --workspace --no-fail-fast` bestand im ersten sauberen Durchlauf mit **`1.260 passed; 0 failed; 1 ignored`** über **58 Targets** (`54` Test-Binaries + `4` Doc-Tests) in **`4.024 s` (`1h 07m 04s` inkl. `6m 32s` Release-Build; Testsumme `3.601,27 s`)** (`0` Gmsh/CCX/NIST-Skips; striktes Clippy `0` Warnungen in `24,69 s`; `hainbuch-agent` `96/96` inkl. `cfd_interchange_cli_lab` `9/9`, `optimizer_physics_cli_lab` `4/4` & `docs_consistency` `2/2`, `hainbuch-app` `262/262` in `604,70 s`, `hainbuch-core` `688/688` + `1 ignored` inkl. `engineering_benchmarks` `56/56` in `621,98 s`, `openfoam_cfd_integrity_lab` `7/7` in `88,12 s`, `step_material_format_integrity_lab` `6/6` in `69,47 s`, `modal_fem_physics_integrity_lab` `7/7` in `96,41 s`, `optimizer_tolerance_ccx_integrity_lab` `4/4`, `cam_safety_integrity_lab` `5/5`, `nist_step_interop_lab` `11/11` in `20,31 s`; `hainbuch-kernel` `99/99` [unberührt], `hainbuch-sketch` `72/72`, `hainbuch-web` `43/43` in `38,43 s`) plus separatem 1.000-Schritte-Nightly-Fuzz **`1/1 PASS` (`36,19 s` Test, Wall `53 s`)** und schreibgeschütztem Native-Binary-Start (`24,1 MiB` / `25.279.840 B`, `2.505,0 ms`, `0` TCC-Bypass); **`0` gehostete GitHub-Check-Runs** auf Basis `48f0bc81`. Ehrliche Grenzen: Offline-only CFD/CAM (kein OpenFOAM-Solver lokal installiert, kein CNC-Maschinenlauf, keine Fertigungsfreigabe); Headless-`egui` + Read-Only-Start vs. unbestätigte native OS-Klicks / natives Linux Debian 13 (`OCCT 7.8.1 + Gmsh 4.13.1`) / Windows; C19B `30 s`-Cancel-Gate, C19B2 `idle_occt_acqs = 0` & C18B-Restgrenzen (`BoundedRetireQueue`-Post-Drain-Enqueue-Fenster, `7/10` Default-10T-Soak offen, Rust+C++-OCCT-FFI-Sanitizer ABI-blockiert, globale OCCT-Exklusivität `~1,005×`, fehlendes WCET) bleiben erhalten; **explizit zurückgestellte Post-19B4-Folgepakete** (`delete_face` DN110 `15`/`16` No-Op & gemischt `15,4`/`16,4` SHA `eff9933c6354053f72d5a2be015b37265e06aa31447490a344314dca1fbf4bd4` -> atomare Per-Face-Prüfung + Lock-Release-/No-Late-Commit-Test, `move_face`-Schrittfehler, `250 m`-Schrägbohrung, **Zyklus 19C** Kernel Idle Retirement / `128 MiB` / Double-Unlock / Linux GLIBC & Evidenz-Re-Audit älterer Restbefunde) bleiben ausdrücklich offen — Details in [docs/CROSS_PLATFORM_CI_STATUS.md](docs/CROSS_PLATFORM_CI_STATUS.md) und [docs/CFD_INTERCHANGE_INTEGRITY_CYCLE19B4.md](docs/CFD_INTERCHANGE_INTEGRITY_CYCLE19B4.md).

### Vorlaufende Präzisions-, FEM-Binding- & Baugruppen-BVH-Härtung (`1fc67a9..b3faaf8`)
- **Durchgängiges `f64`-Picking & Sichtbarkeit (`591d39e`, `bb95640`, [PRECISION_BUDGET.md](docs/PRECISION_BUDGET.md)):** End-to-End-`f64`-Picking für Flächen, Kanten, Arbeitsebenen, Marquee, Messen, Bohrungen & Schnitte; perspektivkorrekte `f64`-Kanteninterpolation, Near-Plane-Clipping, direkte BVH-Sichtbarkeit und getrennte `RayPick`-Provenienz.
- **FEM-Modellbindung Schema v2/v3 & Same-Mesh-Bench19 (`7e0b1f6`, `8d44f25`, [FEM_MODEL_BINDING_AND_BENCH19.md](docs/FEM_MODEL_BINDING_AND_BENCH19.md)):** Pre-Solve-`FemModelBindingContext` / unveränderlicher `FemSolveSnapshot`, Schema-v3-Bindung von OCCT-`BrepSolid`, Volumennetz (`volume_mesh_sha256`) und diskreten Randbedingungen (`discrete_bc_sha256`), verpflichtende `expected_config`-Prüfung im Release-Gate, korrigierte konforme Gmsh-`BoundarySide`-Toleranz sowie exakter Same-Mesh-Bench19-Vergleich gegen Live-CalculiX `ccx_2.23`.
- **Zweistufige `f64`-Assembly-BVH & 2.000-Teile-Benchmark (`b3faaf8`, [ASSEMBLY_BVH_PRECISION_AND_2K_BENCHMARK.md](docs/ASSEMBLY_BVH_PRECISION_AND_2K_BENCHMARK.md)):** Zweistufige `AssemblyBvh` (`MeshBvh`-BLAS + `AabbF64`-TLAS), verlustfreie verschachtelte Leaf-Transformationsketten (`AssemblyLeafRenderData`), explizite Trennung echter Strahl-Schnittpunkte vs. B-Rep-Flächenanker sowie reproduzierbarer 2.000-Instanzen-OCCT-Benchmark.

### Entwicklungszyklen 1 bis 19B4 (`bfa2a08..HEAD`)
- **Zyklus 1 (`bfa2a08`, `v19.7`):** FEM-Spannungsunsicherheit & guard-banded Sicherheitsfaktor, einheitliches `NODE_STRUCTURAL_FEM`-Release-Gate, 0-RPM-Quetschprüfung & 3-Flächen-Reibungsunsicherheit beim Spannen, äußere Bolzenvorspannung, strikte Kontakttoleranzen + Armijo-NLGEOM-Line-Search sowie vereinheitlichter kooperativer OCCT-Abbruch im `BackgroundWorker`.
- **Zyklus 2 (`974ddeb`, `v19.8`):** Härtung von Kernel-Toleranzen, `ShapeFix` und Boolean-Invarianten, Fail-Closed-TNP-/Merge-Abstammung sowie `.hcproj`-Dateisicherheit (`hcproj_safety_lab`).
- **Zyklus 2b (`cff72d3`, `v19.8.1`, [FEM_MODEL_BINDING_AND_BENCH19.md](docs/FEM_MODEL_BINDING_AND_BENCH19.md)):** Autoritative FEM-Provenienz, Null-Cap-B-Rep-Verifikator und deterministische Worst-Case-Spannkraft-Gates.
- **Zyklus 3 (`f4c6f4f`, `v19.9`, [CROSS_PLATFORM_CI_STATUS.md](docs/CROSS_PLATFORM_CI_STATUS.md)):** Baugruppen-Löser-Härtung (`MateStatus::PartiallyRedundant`, LOO-Rangprüfung, spaltenpivotisierte `SparseGivensQr`), atomares Desktop-/Web-Undo & Rollback-Bar-Parität, nicht-blockierende Async-Latest-Wins-Worker-Queue + `.hcproj`-Recovery/Unicode-Normalisierung sowie 3-Phasen-CI-Split (`lint`/`test`/`build-release`).
- **Zyklus 4 (`3743a17`, `v19.10`):** Supernodales Left-Looking-Sparse-Cholesky (`LL^T`) mit 106-Bit-Nachiteration für FEM `> 3.600` DOFs, Cold-Provenance-Flächenabdeckung (`provenance_coverage_lab`), Web-CAD-`f64`-Floating-Origin-Picking/Okklusion und verpflichtendes Live-CalculiX-CI-Gate (`HAINBUCH_REQUIRE_CCX=1`) auf Linux/Windows.
- **Zyklus 5 (`ee82eff`, `v19.11`):** Multiphysik-FEM-Schema-v3-Bindung (`multiphysics_binding_lab`), Cold-Provenance-Vertrauensstufen, konforme DN110-R1,0-Tet10-Vernetzung sowie `> 64`-Mate-/2.000-Komponenten-Baugruppenskalierung.
- **Zyklus 6 (`c216464`, `v19.12`, [TWIN_AUDIT_TOPLUS_MINI_65_AP140_10000747.md](docs/TWIN_AUDIT_TOPLUS_MINI_65_AP140_10000747.md)):** BVH-Invarianten-Kapselung, LQ+LOO-Ranghärtung im Baugruppen-Löser, nichtlineare & Kontakt-Schema-v3-Bindung (`nonlinear_contact_binding_lab`), 3D-Boolean-Fuzzing (`boolean_3d_fuzz_lab`) + OCCT-Fixes sowie reines Lese-Audit der lokalen Referenzbaugruppe `Mat.-Nr. 10000747`.
- **Zyklus 7 (`7278f00`, `v19.13`, [NIST_FTC07_STEP_INTEROP_AUDIT.md](docs/NIST_FTC07_STEP_INTEROP_AUDIT.md)):** Zertifizierte kubische Bernstein-Bézier-Tet10-Jacobi-Prüfung mit adaptiver Bey-Unterteilung, Windows-`.hcproj`-Rollback-Sicherheit (`FileReplaceOps`, simuliert unter macOS) & Unicode-16.0.0-Härtung, Fail-Closed-`FastenerSpecProvenance` (VDI 2230), inkrementelles Coulomb-Return-Mapping gegen Live-`ccx_2.23` und NIST-FTC-07-STEP-AP242-Interoperabilitätsaudit.
- **Zyklus 8 (`3339c75`, `v19.14`, [TEST_LATENCY_PROFILE_CYCLE8.md](docs/TEST_LATENCY_PROFILE_CYCLE8.md)):** Gehärteter B31-Schraubenlast-Vertrag (`b31_load_contract_lab`, bis 64 Schrauben/Ring, ohne stille Klemmen), klassifizierter STEP-AP242-PMI-Import & Desktop-PMI-Hydration (`nist_step_interop_lab`), POSIX-`unix_dirfd`-`.hcproj`-Sicherheit (`openat`/`O_NOFOLLOW`) sowie Workspace-Latenzprofil und `bench36`/`bench38`-Read-Only-Fixture.
- **Zyklus 9 (`eb0a630`, `v19.15`, [KERNEL_ADVERSARIAL_AUDIT_CYCLE9.md](docs/KERNEL_ADVERSARIAL_AUDIT_CYCLE9.md)):** Getrennter Kontakt-Spalt-/Schlupf-/Dissipationszustand gegen Live-`ccx_2.23` (`TYPE=MORTAR`, `NLGEOM`), `StrictLossless`- vs. `ExploratoryAllowLoss`-STEP-AP242-PMI-Exportgate (`HAINBUCH_REQUIRE_NIST=1`), adversarielle B-Rep-/TNP-Tests (`kernel_adversarial_brep_lab`) und B31-Platzierungstoleranz (`ExactLoadWithinPlacementTolerance`).
- **Zyklus 10 (`bf249a6`, `v19.16`, [LARGE_ASSEMBLY_STRESS_AUDIT_CYCLE10.md](docs/LARGE_ASSEMBLY_STRESS_AUDIT_CYCLE10.md), [DESIGN_TO_EVIDENCE_DEMO_PREP_CYCLE11.md](docs/DESIGN_TO_EVIDENCE_DEMO_PREP_CYCLE11.md)):** Großbaugruppen-Stresstests, SplitMix64-Nullraum-Proben in `SparseGivensQr::movable_coordinates` & 64×-RSS-Reduktion durch `PartInternPool`/`CompactAssemblySnapshot`, STEP-AP242-Referenzintegrität (`COMPOSITE_SHAPE_ASPECT`), exakte `f64`-`FaceSignature`/`EdgeSignature` (`signature_f64_precision_lab`) und Cycle-11-Vorbereitungsaudit.
- **Zyklus 11 (`b0368d7`, `v19.17`, [DESKTOP_DESIGN_TO_EVIDENCE_CYCLE11.md](docs/DESKTOP_DESIGN_TO_EVIDENCE_CYCLE11.md)):** Transaktionaler Desktop-Parameter-Workspace (Entwurfspuffer, Dry-Run, 1-Undo), sofortige `FemWorkspaceIdentity`-STALE-Sperre & 3-Gate-Generationsschutz, revisionsgebundenes `StructuralFemRevisionLedger` + `PersistedEvidenceEnvelope` in `.hcad`/`.hcproj` sowie MCP-Evidenz-Parität innerhalb der 36 Tools.
- **Zyklus 12 (`81909fd`, `v19.18`, [DESKTOP_DRAWING_INTEGRITY_CYCLE12.md](docs/DESKTOP_DRAWING_INTEGRITY_CYCLE12.md), [EXACT_JSON_AND_FEM_RACE_AUDIT_CYCLE12.md](docs/EXACT_JSON_AND_FEM_RACE_AUDIT_CYCLE12.md)):** Assoziative Desktop-2D-Zeichnungsintegrität (`DrawingStateIdentity` & `evaluate_drawing_freshness`), 4-Gate-Async-HLR-Race-Guard, atomarer Fail-Closed-Export `export_drawing_file_atomic` (`CurrentOnly` vs. opt-in `ExplicitStaleDraft`-Wasserzeichen über SVG/PDF/DXF, `drawing_integrity_lab`) sowie Lese-Audit zu JSON-Präzision & FEM-Dateiwahl-Races.
- **Zyklus 13 (`190a6dc`, `v19.19`, [DOCUMENT_ROUNDTRIP_AND_FEM_SWITCH_CYCLE13.md](docs/DOCUMENT_ROUNDTRIP_AND_FEM_SWITCH_CYCLE13.md), [BENCH55_PERF_DIAGNOSIS_CYCLE13.md](docs/BENCH55_PERF_DIAGNOSIS_CYCLE13.md)):** Verlustfreier 0-ULP-`serde_json`-Roundtrip (`float_roundtrip` + `raw_value`) mit strengem RFC-8259-Vorvalidator (`document_roundtrip_safety_lab`), vereinheitlichtes atomares Regular-File-I/O für `.hcad`/`.hcasm`/`.hcproj` (`file_io_safety_lab`), Defense-in-Depth beim FEM-Dateiwechsel, transaktionssichere Desktop-Speichern-/Fehler-UX und schreibgeschützte `bench55`-Mutex-Diagnose.
- **Zyklus 14 (`0b81a09`, `v19.20`, [SKETCH_TX_PRECISION_PERF_CYCLE14.md](docs/SKETCH_TX_PRECISION_PERF_CYCLE14.md), [FEATURE_PREVIEW_INTEGRITY_CYCLE14.md](docs/FEATURE_PREVIEW_INTEGRITY_CYCLE14.md), [MANUAL_CAD_WORKFLOW_CYCLE14.md](docs/MANUAL_CAD_WORKFLOW_CYCLE14.md)):** Transaktionales manuelles 2D-Skizzieren (1-Undo-Koaleszierung, Fail-Closed-Rollback bei Widerspruch/Zweigwechsel, abgeleitete Referenzmaße `Referenzmass`, `f64`-Mikrometer-UI, 128-Bit-`state_fingerprint()`-Idle-Solve-Cache mit 0 Idle-Solves/Frame), kryptografische `PreviewRequestIdentity` + OCCT-Preview-vs.-Commit-Parität, einheitliches Invalid-Sketch-Gating und manueller Multi-Frame-`egui`-CAD-E2E-Workflow ohne AI/MCP.
- **Zyklus 15 (`333c8d8`, `v19.21`, [OPTIMIZE_UI_AND_OEM_UX_CYCLE15.md](docs/OPTIMIZE_UI_AND_OEM_UX_CYCLE15.md), [WORKHOLDING_DIGITAL_TWIN_CYCLE15.md](docs/WORKHOLDING_DIGITAL_TWIN_CYCLE15.md)):** Workholding Digital Twin & ehrliche OEM-Provenienz (`ManufacturerSpecProvenance::{UnverifiedLegacy, ManualAssumption, SyntheticTestFixture, VerifiedSourceDocument}`, lokale Regular-File-SHA-256-Prüfung, Fail-Closed-`MANUFACTURER_SPEC_PROVENANCE_UNVERIFIED`), selektive Szenario-Invalidierung bei Erhalt von `NODE_STRUCTURAL_FEM` (`Valid`), 3-Stufen-Workholding-OEM-Parität, Frame-0-Freshness im Optimize-Lab (`OptimizeEvidenceIdentity`/`WorkholdingRunIdentity`, 4-stufige Policy-Banner, 14 manuelle Eingabesteuerungen, 0 erfundene OEM-Defaults), Off-UI-Thread-Async-Evidence-/Workholding-Worker mit Fail-Closed-Harvest-Guards und Off-Live-Staging für atomare 1-Undo-Konzeptübernahme (`Konzept-Kandidat uebernehmen (ohne Fertigungsfreigabe)`, `fem_verified == false`; `workholding_evidence_integrity_lab`).
- **Zyklus 15 — Dokumentations-Sync (`e3e9b50`, `ecb874b`):** Reiner `.md`-Sync von `README.md`, `CHANGELOG.md`, `docs/ROADMAP.md`, `AGENTS.md`, `docs/AI_AGENT_GUIDE.md` und `SECURITY.md` auf Zyklus 15 sowie explizite 3-Wege-Versionsabgrenzung zwischen veröffentlichtem GitHub-Release `v19.2.1`, annotiertem `main`-Tag/Cargo `v19.4.0` und unveröffentlichtem Kandidaten-Branch.
- **Zyklus 16 (`f3ab4cd`, `53835f4`, `v19.22`-Kandidat, [MOTION_STUDY_UI_CYCLE16.md](docs/MOTION_STUDY_UI_CYCLE16.md), [MANUAL_MOTION_STUDY_INTEGRITY_CYCLE16.md](docs/MANUAL_MOTION_STUDY_INTEGRITY_CYCLE16.md)):** Sichere manuelle Baugruppen-Bewegungsstudien (ohne AI/MCP): expliziter 6-Zustands-`MotionStudyStatus` (`Colliding`, `VerifiedRange`, `SampledOnly`, `IncompleteUnverified`, `Cancelled`, `Failed`, null False-Green), eindeutige `ComponentId`-Auswahl + freie `f64`-Achse (`2..=360` Schritte) und Fail-Closed-Durchsetzung von `fixed`/`LimitDistance`/Mates/LM-Rang ohne Stale-Static-Fallback, mathematisch konservative adaptive Lipschitz-Intervall-Kollisionszertifizierung (`MotionCoverageMode::{ConservativeInterval, DiscreteSamplesOnly}` für Translation, Rotation & gekoppelte Zahnräder; Fail-Closed `IncompleteUnverified` bei LM-Followern/Budget-Cap), Frame-0-Pre-Render-`STALE`-Invalidierung (`MotionStudyRequestIdentity`/`sync_motion_freshness`), gestempelter Async-`BackgroundResult::MotionStudy`-Worker mit deterministischen Barrier-Race-Guards & Lifecycle-Abbruch, rein visuelle nicht-mutierende Frame-Vorschau (`0` Undo) + Off-Live-validierte atomare 1-Undo-Pose-Übernahme (`apply_motion_frame_pose_validated`, `Vorschau-Position uebernehmen (1 Undo)`) sowie `MotionTimingBreakdown` (`occt_mutex_wait_ms` vs. `compute_ms`) & kooperative Contention-Cancel-Metriken (`UI cancel 0,001–0,085 ms`, Unwind `0,00–7,55 ms`, `0` geleakte Threads; `motion_study_integrity_lab` `7/7` + `+9` `hainbuch-app`-UI-/Worker-/E2E-Tests) inkl. Zyklus-16-Doku-Sync (`53835f4`).
- **Zyklus 17 (`2df1b9a`, `v19.23`-Kandidat, [CONFIGURATIONS_UI_AND_TRANSACTIONS_CYCLE17.md](docs/CONFIGURATIONS_UI_AND_TRANSACTIONS_CYCLE17.md), [MANUAL_CONFIGURATIONS_INTEGRITY_CYCLE17.md](docs/MANUAL_CONFIGURATIONS_INTEGRITY_CYCLE17.md), [OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md](docs/OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md)):** Sichere manuelle Konfigurationen & CSV-Konfigurationstabellen (ohne AI/MCP): begrenzter RFC-4180-CSV-Zustandsautomat (`16 MiB`, `4.096` Zeilen, `512` Spalten, `64 KiB` Zelle) mit expliziten Trennzeichen-/Dezimal-/Ersetzungs-Policies (`DesignTableDelimiterPolicy`, `DesignTableDecimalLocale`, `DesignTableReplacePolicy`), harten strukturierten Fehlern auf doppelten Spalten/Zeilen, unbekanntem `$MATERIAL`, ungültigem `$SUPPRESS` und unregelmäßigen Zeilen, Zyklus-13-sicherem Atom-Export & begrenztem Lesen (`export_configurations_csv_to_file`, `read_configurations_csv_file_bounded`), kollisionsfreier Namensvergabe (`next_unique_configuration_name`), TNP-bewusster `suppression_cascade_with_tnp` sowie Off-Live-OCCT-B-Rep-/TNP-/C14-Skizzen-Staging (`stage_design_table_csv_cancellable`, `apply_staged_design_table_batch`, `stage_configuration_activation_off_live`); atomare Off-Live-1-Undo-Transaktionen (`activate_configuration_staged_with_undo`, `save_new_configuration_with_undo`, `duplicate_configuration_with_undo`, `apply_staged_design_table_with_undo` ohne doppelten OCCT-Rebuild), Entfernung direkter `std::fs`/`rfd`-Aufrufe aus `feature_manager.rs` und schreibgeschützter `&DocumentController`-Konfigurations-Manager (`manager_tabs.rs`) mit Frame-0-`STALE`-Invalidierung & expliziter `Ersetzt`-Bestätigung; gestempelter Async-`BackgroundResult::DesignTableValidation`-Worker (`UI submit p95 = 0,129 ms` vs. `1.669,51 ms` synchron, ~12.940× Entlastung), einheitliche App-Verdrahtung und selektive Cross-Workspace-STALE-Synchronisation (BVH, Zeichnung, FEM, Evidence, Optimize, verknüpfte Baugruppe/Bewegungsstudie bei Erhalt unabhängiger Baugruppen & inaktiver Commits; `+14` `hainbuch-core`-Tests inkl. `design_table_integrity_lab` `13/13` + `+10` `hainbuch-app`-UI-/Transaktions-/Worker-/E2E-Tests) sowie 100 % schreibgeschützte `g_occt_kernel_mutex`-Contention-Diagnose (`OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md`, parallele `bench52`/`bench55`-Ausreißer ausdrücklich offen für dedizierten Kernel-Fairness-Folgezyklus).
- **Zyklus 18 (`b6aacf4`, `v19.24`-Kandidat, [MANUAL_SURFACE_INTEGRITY_CYCLE18.md](docs/MANUAL_SURFACE_INTEGRITY_CYCLE18.md), [SURFACE_UI_AND_CONTINUITY_CYCLE18.md](docs/SURFACE_UI_AND_CONTINUITY_CYCLE18.md)):** Manuelle Freiformflächen-Integrität, echte diskrete B-Rep-Nahtstetigkeit (`G0`/`G1`/`G2`), Fail-Closed-Surfacing-UI & Multi-Frame-E2E (ohne AI/MCP): Beseitigung des stillen `g1_edge_count == 0`-C0-Fallbacks sowie `1,2 mm`-Hover-/Überhang-Akzeptanz durch `BRepClass_FaceClassifier`-Stützflächenqualifikation (7 Stationen + `<= 0,05 mm` 3D-Vertex-Toleranz + Loch-/Sehnenprüfung); deterministische 21-Stationen-`f64`-B-Rep-Nahtstetigkeitsprüfung (`SeamContinuityLevel::{None, G0Position, G1Tangent, G2Curvature}`, `SurfaceSeamContinuityReport` in `RebuildOutput::surface_continuity_reports`, `BRepLProp_SLProps`-Krümmung nur bei angefordertem G2, Fail-Closed auf `116,544°`-Knick, ehrliches `FreeC0Plate`; u. a. gekrümmte Verrundung `26/26` G1 `0,000000 mm` / `0,0000°`, Zylinder `4/4` G1 `0,000650 mm` / `0,1196°`, BSpline-G2 `4/4` `0,009007 /mm`, Upstream-Schrumpfung `R=30->15 mm` Fail-Closed `0/4`); exakte `f64`-Auswahl-Extraktion (`face_outer_boundary_points_f64`, fail-closed `ordered_edge_chain_points_f64`) & rein visuelles `sample_face_curvature_comb_f64`; persistente `#[serde(default)]`-Referenzen (`SurfaceProfileRef`, `SurfaceGuideRef`, `BoundaryPatchMode`, `support_face_signature`), DAG-/TNP-Flächen-+Kantenbindung, `SurfaceExtend` `face_id == 0`-Sperre und Härtung der eigenständigen `surfacing.rs`-APIs (`MIN_LOFT_INNER_RADIUS_MM = 0,2`, `knit_surface_patches`-Validierung); Löschung aller hartcodierten Standard-Rechtecke/-Leitkurven und des `.unwrap_or(1)`-Face-1-Fallbacks, `rebind_feature_topo_refs_pre_fid`-Signaturerhalt, expliziter 3-Modi-`BoundaryPatchMode` statt `"Keine (frei G2)"`, echte 2D/3D-Skizzen-/Flächenloop-/Kantenketten-Selektoren, gestempelter `PreviewJobResult::surface_continuity`-Transport (`UI submit p95 = 0,184 ms` vs. `883,24 ms` synchron, ~4.800× Entlastung), sofortige Frame-0-Cross-Workspace-STALE-Synchronisation inkl. `sync_linked_assembly_and_motion_if_affected()` und rein visuelles Zebra-/Krümmungskamm-HUD (`"Zebra / Kruemmungskamm — nur visuelle Diagnose, kein Nachweis"` — diskrete Nahtprüfung ist ausdrücklich kein symbolischer Stetigkeitsbeweis und keine Class-A-/OEM-/Fertigungsfreigabe; `+6` neue `surface_integrity_lab`-Tests + `+8` neue `hainbuch-app`-Command-/Worker-/PropertyManager-/E2E-Tests).
- **Zusatzzyklus 18B (`4290d84`, `v19.24.1`-Kandidat, [OCCT_KERNEL_FAIRNESS_CYCLE18B.md](docs/OCCT_KERNEL_FAIRNESS_CYCLE18B.md), [MANUAL_CONTENTION_DESKTOP_CYCLE18B.md](docs/MANUAL_CONTENTION_DESKTOP_CYCLE18B.md)):** OCCT-Kernel-Fairness, begrenzte `noexcept`-Verzögerungsfreigabe, `rebuild.rs`-Warm-Cache-Fix & manuelle Desktop-Contention-Integrität (ohne AI/MCP, `engineering_benchmarks.rs` und historische `OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md` 100 % unverändert): intrusiver Stack-allokierter strikter FIFO-`FairOcctMutex` (`0` Heap-Allokationen, `0` Barge-in, direkter FIFO-Handoff + Cancelled-Ticket-Skip, Event-gesteuertes `notify_cancel_waiters()`, globale + Thread-lokale TLS-Telemetrie inkl. Cancelled-Wait-Buchung: `2T` Max-Wait `900,06 -> 4,87 ms` / `-99,5 %`, `10T` Max-Wait `1.492,80 -> 340,65 ms` / `-77,2 %`, Stall-Ratio `27,38× -> 1,00×`, `CANCEL_QUEUED`-Reaktion `1,597 -> 0,276 ms`), begrenzte `noexcept`-`BoundedRetireQueue` (`256` Slots / `128 MiB`, strikte Lock-Ordnung `FairOcctMutex -> g_occt_exchange_mutex -> {state_mu_, retire_mu_}`) gegen die `~ShapeHandle()`/`~ShapeBatchBuilder()`/`~AssemblyStepBuilder()`-Unwind-Destruktorfalle (`257,284 -> 0,002 ms`), vollständiges 26-Site-Lock-Audit (`3` Destruktoren verzögert, `1` `get_shape_history`-Lock entfernt, `4` fallible Builder abbrechbar, `3` reentrante `DocCloser` + `15` unfehlbare Query-FFI bewusst nicht abbrechbar, `3` Nicht-OCCT-Blöcke ausgelagert); stale-sicherer `rebuild.rs`-`final_artifacts.chain_hash`-Fix (`30 -> 0` OCCT-Locks bei `10× rebuild_shared_mesh`, `63,9×` schneller solo, `~5.320×` schneller unter 4T-`bench38`-Contention mit 5 Negativ-Beweisen) & bit-exakter 16-Thread-Core-Stresstest; Behebung des UI-Thread-OCCT-Lock-Sturms in `app.rs::start_feature_command` (`124 -> 0` UI-OCCT-Locks, `0,132–0,461 ms` UI-Frames, `0,143–0,467 ms` Cancel-Unwind hinter laufendem `315,5–322,6 ms`-Holder, `BackgroundWorker`-TLS-Telemetrie + `pool_cvar` `wait_until_idle`, 100 % C14–C18-Freshness-Erhalt) sowie `-95,67 %` bis `-99,04 %` geringere Wartezeiten in den unveränderten C16/C17-Contention-Proben (`112,1× -> 1,50×` bzw. `23,2× -> 1,78×` Wait/Compute); `+10` neue reguläre Tests (`occt_fairness_contention_lab` `+4`, `kernel_fairness_core_lab` `+3`, `hainbuch-app` `+3`) plus Standalone-C++-ASan+UBSan (`9/9`), TSan (`9/9`) & direkte C++-OCCT-Dylib-Proben (Apple Clang 21 PASS vs. Rust+C++-FFI-Sanitizer ABI-blockiert); Benchmark-Serie `5/5` PAR3, `3/3` PAR4, `3/3` Default-10T (`7` Läufe offen für `10/10`-Soak; `bench56` Cold `112,7–113,1 s`; globale OCCT-Exklusivität `~1,005×`, fehlendes WCET & Lese-Folgeaudit-Seed `BoundedRetireQueue`-Post-Drain-Enqueue-Fenster offen dokumentiert).
- **Zyklus 19 (`4a2fd26`, `v19.25`-Kandidat, [FEATUREWORKS_RECOGNITION_AND_EDIT_CYCLE19.md](docs/FEATUREWORKS_RECOGNITION_AND_EDIT_CYCLE19.md)):** Exakte `f64`-B-Rep-FeatureWorks-Bohrungserkennung & transparente reversible Direktbearbeitung importierter Bohrungen (ohne AI/MCP; `mcp.rs`, `occt_fair_lock.hpp`, `engineering_benchmarks.rs` und historische C17/C18B-Berichte 100 % unverändert): **Gate A PASS** — ersetzt heuristisches Mesh-Bohrungs-Merging durch exakte `f64`-OpenCASCADE-B-Rep-Topologie + `BRepClass3d_SolidClassifier` (`BrepSolid::analyze_holes_f64`, `HoleClassification::{BlindFlat, Through, BlindRoundedSphere, BlindFilletedFlat, BlindConical, Uncertain}`, `FeatureWorksReport::uncertain_holes`, vollständige `all_face_ids`) verifiziert nach realem STEP-AP242-Export + `import_step_classified`-Re-Import auf reproduzierbaren Fixtures `A1`–`A5d` (A1 `21 mm`/`1,0 mm`-Steg & A2 `20 mm` `9,4`/`9,6 mm` -> `2× BlindFlat` statt falscher `1× Durchgang`-Verschmelzung; A3a/b/c `Sphere`/`Torus`/`Cone` -> klassifiziert & gesperrt `E_UNSUPPORTED`; A4a/b `2×180°`/axial gespalten -> `1× Through`; A5 `5 µm`-Stufe/Achsversatz/Senkung/`180°`-Kerbe/Querbohrung -> `uncertain_holes`; `5 µm`-Steg -> `2× BlindFlat`; A5d `750 m` -> `< 1e-5 mm` Drift statt `35,4 µm` `f32`-Drift); **Gate B PASS** — `BrepSolid::edit_recognized_hole` + `FeatureKind::EditRecognizedHole` (transparent als reversible Direktbearbeitung auf importiertem B-Rep via TNP + `FaceSignature`s ausgewiesen, keine erfundene Skizzenhistorie), nicht-blockierender `AsyncFeatureWorksWorker` (`0,021–0,051 ms` UI-Submit vs. `20,96–25,30 ms` B-Rep-Berechnung), unveränderliche stale-sichere `FeatureWorksScanIdentity` (Frame-0-`VERALTET / STALE`-Banner + `Neu analysieren`), vollständige `all_face_ids`-Hervorhebung (`DialogAction::HighlightFaceGroup`), C14-`AsyncPreviewWorker`-`f64`-Vorschau (`0,317–0,362 ms` UI-Submit vs. `45,48–59,15 ms` Berechnung) mit strengem OK-Gating, analytischen $\Delta V$-Nachweisen (Gate B(a) `+78,5398 mm³`, Gate B(b) `-155,0376 mm³`, A4 `-691,1504 mm³`), `Preview == Commit` (Volumen + `canonical_brep_sha256`), Frame-0-Stale-Sync, `1`-Undo/Redo, `.hcad`/`.hcproj`-Persistenz, unveränderter Quell-STEP-SHA-256 und Fail-Closed-Sperren auf Negativmatrix/Abbruch/`PreviewTestGateHandle`-Race/veraltete Scan-Identität (`+19` neue reguläre Tests: `hainbuch-kernel` `+1`, `featureworks_integrity_lab` `+11`, `hainbuch-app` `+7` inkl. `5` `c19_*`; keine Wettbewerbsüberlegenheitsbehauptung).
- **Zyklus 19B (`c7b6e17`, `v19.25.1`-Kandidat, [TOLERANCE_OPTIMIZER_SOLVER_CLI_CYCLE19B.md](docs/TOLERANCE_OPTIMIZER_SOLVER_CLI_CYCLE19B.md), [CLI_INTEGRITY_CYCLE19B.md](docs/CLI_INTEGRITY_CYCLE19B.md)):** Toleranz-Scan-Bindung, bestätigte Optimizer-Persistenz, 4-stufige Async-Solver-Probes, DN110-Tet10-Diagnose, strikte `hainbuch-cli`-Integrität & kooperative Evidence-Graph-Abbruchhärtung (`crates/hainbuch-kernel/*`, `mcp.rs` [`36` MCP-Tools], `engineering_benchmarks.rs`, Manifeste und historische C17/C18B-Dokus 100 % unverändert):
  - **Finding 1 — Toleranz-Scan-Bindung, Einheiten & Stale-Identität (`Valid`):** Echte Extraktion gebundener PMI-Maße, ISO-286-Passungen, PMI-GD&T & Baugruppen-`LimitDistance`-Mates (`infer_scan_params_from_part`/`_assembly`, typisiertes `ToleranceBindingTarget` & `ToleranceSpecProvenance`, einheitensicheres `convert_tolerance_to_category_unit`); bit-identische B-Reps mit `0,010 mm` vs. `0,020 mm` gebundener PMI verbrauchen exakt `0,010`/`0,020 mm` (`rigid = 49,0825` vs. `71,9575 µm`, `halton_seed = 42`, `all_tolerances_bound = true`); explizite Kennzeichnung explorativer Vorlagen (`ExploratoryTemplateDefault`, `release_grade_tolerance_verified = false`), Erhalt manueller Overrides (`ExplicitManualOverride`), Frame-0-`VERALTET / STALE`-Invalidierung (`ToleranceScanIdentity`) in `calculix_lab.rs`/`app.rs` und harte Ablehnung veralteter Scans im Optimierer.
  - **Finding 2 — Optimizer Dry-Run vs. Bestätigte typisierte PMI-Persistenz (`Valid`):** Strikte 2-Stufen-Trennung (`plan_tolerance_optimizations` Dry-Run mit `0` Mutation / `0` Undo, `TOLERANCE_OPT_DISCLAIMER_DE`, unmarkierten Einzel-Checkboxen und isolierten `recommendations_without_target` / `blocked_ambiguous_items` vs. `apply_tolerance_optimizations_confirmed`); direkte Persistenz `0,010 -> 0,020 mm` in `doc.pmi_dimensions` + `doc.pmi_tolerance_bindings` mit `0` erfundenen GD&T-Rahmen, exaktem `1`-Undo/Redo, Frame-0-Invalidierung von Scan, 2D-Zeichnung und Evidence Graph (inkl. Fix in `app.rs` gegen Überschreiben von `evidence_captured_identity` bei `FemSyncStatus::NoFemEvidence`), verlustfreiem `.hcad`/`.hcproj`/STEP-AP242-XCAF-/2D-SVG+PDF+DXF-Roundtrip und Folge-Rescan (`0,0200 mm`) sowie Negativ-Sperren (`PART_MISMATCH`, `FACE_MISMATCH`, `AMBIGUOUS_TARGET`, `dim-only`, leere Bestätigung, Cancel).
  - **Finding 3 — 4-stufige Solver-Probes, Async-Desktop-Refresh & DN110-Tet10-Audit (`Valid` auf macOS ARM64; Debian 13 offen):** Einheitlicher `SolverProbeStatus` (`NotFound`, `LocatedNotRunnable` [ROT, niemals grün!], `RunnableVersionCompatible` [BLAU], `VerifiedMinimalExecution` [GRÜN]) mit Fingerprint-Cache-Auto-Invalidierung (`canonical_path`, `file_len`, `mtime_ns`, Unix-Mode, Env) für `gmsh` (`>= 4.0`) und `ccx` (`>= 2.15`, Exit `0`/`201` nur mit authentischem Banner); nicht-blockierende Hintergrund-Probes in `workspaces/fem.rs` & `workspaces/calculix_lab.rs` mit strukturellem `in_flight == true`-Beweis (`0,28 ms` FEM / `0,54 ms` CalculiX bei `sleep 3` / `1.200 ms`-Timeout; `0` `std::env::set_var` in `app.rs`), `Solver neu pruefen` & `Minimal-Mesh/Solve verifizieren` (Host-Gmsh `4.15.2-git` `106 ms`, Host-CalculiX `2.23` `96 ms`); kombinierte `stdout+stderr`-Gmsh-Telemetrie & Weiterleitung vollständiger OptHom-Exit-1-Tet10-Netze an das unveränderte strenge Rust-Bernstein-Zertifikatsgate `audit_tet10_mesh` (DN110 `18 -> 20 mm` lokal auf macOS `OCCT 7.9.3 + Gmsh 4.15.2-git` `Valid` mit `0` invertierten Elementen; natives Linux Debian 13 `OCCT 7.8.1 + Gmsh 4.13.1` ausdrücklich nicht auf diesem Host ausführbar/verifiziert).
  - **Finding 4 — `hainbuch-cli` Fail-Closed-Exit-Codes & striktes Flag-Parsing (`Valid`):** Kommandospezifische `CommandSpec`-Validierung über alle 18 Subkommandos lehnt unbekannte Flags, Tippfehler, Duplikate (inkl. `--workspace-root` & doppelte `--param`-Keys), fehlende Werte, ungültige Enums/Bereiche und überzählige Positionals vor jeder Dateiöffnung/-mutation mit JSON-Fehler & Exit `1` ab (`0` Sentinel-Dateien erzeugt); `hainbuch-cli dfm` beendet standardmäßig fail-closed mit Exit `1` sobald `passed != Some(true)` (opt-in `--report-only` für Exit `0` bei Transport-OK-Berichten, weiterhin Exit `1` bei Parse-/Datei-/Transportfehlern), während `session.rs` `ToolResult` Transport-vs.-Urteils-Semantik und alle `36` MCP-Tools 100 % unverändert bleiben (`cad_tolerance_scan`/`cad_optimize_part` mit Kern-Findings 1–2 synchronisiert).
  - **Kooperativer Evidence-Graph-Abbruch (`crates/hainbuch-app/src/document/worker.rs`):** Behebt die letzte nicht-abbrechbare `doc.rebuild`-Stelle in `BackgroundWorker::submit_evidence_graph_refresh` (`L1271` -> `rebuild_incremental_cancellable(..., Some(&job_ctx.cancellation))`), gleicht den funktionalen Harness-Polling-Timeout (`worker.rs:2698`, `30 s -> 90 s`) an die Geschwister-Tests (`60 s`/`180 s`) an und ergänzt den separaten deterministischen 6-Phasen-Barrier-Akzeptanztest `c19b_worker_evidence_graph_deterministic_phase_cancel_and_30s_bound` auf voller `sample_hainbuch_flange()` innerhalb der ursprünglichen `30 s`-Schranke (`+22` neue reguläre Tests gesamt: `hainbuch-agent +10` inkl. `cli_integrity_lab` `5/5`, `hainbuch-core +8` via `tolerance_optimizer_solver_lab` `8/8`, `hainbuch-app +4`).
- **Zyklus 19B2 (`c757dc67`, `v19.25.2`-Kandidat — „OK trotz falsch“, Punkte 1–7, [VERDICT_EXPORT_INTEGRITY_CYCLE19B2.md](docs/VERDICT_EXPORT_INTEGRITY_CYCLE19B2.md)):** Urteils-, GD&T-Bindungs-, Verify-Schema-, Offline-CAM-Exportsicherheits- & autoritative Gewinde-Integrität (`crates/hainbuch-kernel/*`, `mcp.rs` [`36` MCP-Tools], `engineering_benchmarks.rs`, Manifeste, `examples/*`, `.github/*` und historische C17/C18B/C19/C19B-Dokus 100 % unverändert):
  - **Punkt 1 — Typisiertes `OverallEngineeringVerdict`, Batch Stop-on-Fail & Stale-PASS-Invalidierung (`Valid`):** Einheitliches fail-closed `OverallEngineeringVerdict` (`Pass`, `Fail`, `NotVerified` [Default], `ReleaseBlocked`); Standard-Batch bricht sofort bei Nicht-`Pass` mit `exit 1` ab (Sentinel unverändert); `--continue-on-error` setzt nur Read-Only-Diagnose fort und blockiert alle 4 Release-Artefakt-Tools (`cad_save`, `cad_export`, `cad_cam_generate`, `cad_generate_drawing`, `exit 1`); Entwurfsspeicherungen ohne vorheriges Verify bleiben zulässig; `VerifiedModelBinding` invalidiert sofort bei `cad_open`, `cad_new_part`, Edits, Undo/Redo und PMI-/Konfigurations-/Werkstoff-Drift; `industrial_release` (`release_allowed == false`) liefert `ReleaseBlocked` / `exit 1`.
  - **Punkt 2 — Echte 3D-B-Rep-GD&T-Bindung, Crossed-Datum-Kontrolle, Soll-Ist, Model-PMI vs. Drawing-Only & Legacy-Heuristik-Release-Gate (`Valid`, Desktop Headless-`egui` auf macOS ARM64):** `inspect_brep_metrology_adaptive_with_tnp(..., Some(&tnp_registry))` bindet `DatumTag`/`GdtCallout` strikt über `TnpKey` -> `FaceSignature` -> `ExplicitFaceId` (`GdtBindingTrace`, kein stiller Fallback bei strukturierten Bindungen); Crossed-Datum-Negativkontrolle (`Ø60`/`Ø30`/`Ø20` `+0,080 mm` Datum `A`, Tol `0,050 mm`) liefert deterministisches `FAIL` (`0,1598 mm` TIR), übersteht Face-ID-Umnummerierung + `.hcad`-Reopen, kippt auf `NOT_VERIFIED` bei gelöschtem Datum `A`, `0` Prüfungen oder `5` annotiert vs. `4` bestanden; Model-PMI vs. `DrawingOnly` sauber über `stable_pmi_id()` getrennt (`5 + 1 = 6`); ISO-1101-Schwellen (`0,985`/`0,15`) & explizit-gebundenes Planar-`Runout`, transparente `[LEGACY-HEURISTIK: ...]`-Provenienz, `EngineeringSpec::require_authoritative_gdt_bindings` und Fail-Closed-`NotVerified` unter Release-Policies (`industrial_release`).
  - **Punkt 3 — Striktes `cad_verify_engineering`-JSON-Schema (`Valid`):** `parse_strict_verify_engineering_args` validiert alle **27** `EngineeringSpec`-Felder (inkl. `require_authoritative_gdt_bindings`, abgesichert durch compile-time erschöpfenden Struct-Literal-Roundtrip-Test) + verschachtelte Strukturen und lehnt unbekannte/doppelte/falsch typisierte/widersprüchliche Keys fail-closed ab (`ToolResult`-Transportvertrag & `36` MCP-Tools in `mcp.rs` unverändert).
  - **Punkte 4–6 — Offline-Only Fail-Closed-CAM-Exportsperre, `43 mm`-Rohmaterial-Erkennung & Steuerungs-Modalzustandsprüfung (`Valid` — ausschließlich Offline-Vorprüfung, KEIN realer CNC-Maschinenlauf / KEINE Maschinenfreigabe!):** Einheitliche `CamBuildIdentity`, `validate_cam_export_safety`, atomares `write_verified_cam_gcode_file`, Web `GET /api/cam/export/gcode` ohne Auto-Generate (`409 Conflict` / `422 Unprocessable Entity`), CLI/Desktop `0`-Byte-Sperre & Sentinel-Erhalt über Kollision, `43,0 mm` unzerspantes Rohmaterial (Live-2.5D-Dexel `unremoved_stock_violations` -> `BlockedUnremovedStock`), Modal-/Verfahrwegfehler, Abbruch (`BlockedCancelled`) und Frame-0-Stale (Config/Geometrie/`Undo`/Dateitausch) mit `idle_occt_acqs = 0` bei `cam_out.is_none()`; blockweise `validate_controller_modal_states`- & Emitter-Härtung gegen offizielle Handbücher (**ISO 6983-1 / FANUC 0i-MF Plus & 31i-B5**, **Siemens SINUMERIK 840D sl**, **HEIDENHAIN TNC 640**).
  - **Punkt 7 — Autoritative Gewinde (`ExplicitFeature` \| `Modeled3DHelix`) vs. heuristische Kernloch-Hinweise (`Valid`, Desktop Headless-`egui` auf macOS ARM64):** `DetectedThread::is_authoritative()` schützt 3D-Kosmetikringe, 2D-SVG/PDF/DXF, Bohrungstabelle, STEP-AP242-`THREAD:`-Kommentare, PMI-JSON-`"threads"` und CAM-Gewindebohren (`0` `M12x1.5`-Leaks bei glatten `Ø10,5`-Bohrungen; getrennte Anzeige als *„Heuristischer Kernloch-Hinweis (kein verifiziertes Gewinde)“*; C19-`21 mm`-Gegenloch-Block `1` explizites `M12` + `2` Tabellenzeilen; 2×180°-Split-Deduplizierung auf `1` Gewinde; `+23` neue reguläre Tests: `hainbuch-core +11` via `cam_safety_integrity_lab` `4/4` & `gdt_thread_integrity_lab` `7/7`, `hainbuch-agent +7` inkl. `verdict_batch_integrity_lab` `5/5`, `hainbuch-app +4`, `hainbuch-web +1`).
- **Zyklus 19B3 (`48f0bc81`, `v19.25.3`-Kandidat, [OPTIMIZER_PHYSICS_VERDICT_INTEGRITY_CYCLE19B3.md](docs/OPTIMIZER_PHYSICS_VERDICT_INTEGRITY_CYCLE19B3.md)):** Optimizer-Planbindung, FEM-/Modal-/Campbell-Physikvalidität, strikte Eingaben, ehrliche CCX-Ausführungsprobe, blockierendes DFM-Urteil, Addendum `#522` (`5` annotiert / `4` geprüft `DrawingOnly`-PMI), gezieltes Offline-CAM-`G94`/`G97`- & `M05`/`M09`-Audit & manuelle Desktop-UI-Parität (`crates/hainbuch-kernel/*`, `engineering_benchmarks.rs`, Manifeste, `examples/*`, `.github/*` und historische C17–C19B2-Dokus 100 % unverändert; exakt `36` MCP-Tools bewahrt):
  - **Paket 1 — Unveränderliche kryptografische Optimizer-Planbindung, Read-Only-Default & Live-B-Rep-/TNP-/PMI-Face-ID-Prüfung (`Valid`, Desktop Headless-`egui` auf macOS ARM64):** `ToleranceOptimizationPlan` bindet `plan_id`, `plan_fingerprint_sha256`, `geometry_brep_sha256`, `document_revision_sha256`, `pmi_state_sha256`, `unit_system` (`mm`), `policy_name` (`hainbuch_precision_workholding_v1`), `policy_sha256` und `read_only_preview = true`; Standard-`apply-tolerances`/`RunApplyTolerances` bleibt strikt read-only (`0` Mutation, `0` Undo, `0` `--out`-Überschreibung); `apply_tolerance_optimization_plan_confirmed` weist veraltete B-Rep-/Dok-/PMI-/Scan-Pläne, leere/doppelte/unbekannte IDs, funktionale `EndstopFlatness`-Aufweitungen und unsichere `0,50 mm`-Kandidaten mit `0` Mutation ab (atomare 1-Undo-Übernahme auf gültigen `NonFunctionalPocket`-Zielen); `validate_binding_target_against_live_model` weist Phantom-`face_id = 999999` auf 25-Flächen-DN110 als `InvalidFaceId` ab (niemals grün).
  - **Paket 2 — Kombiniertes Modal+Campbell-Fail-Closed-Urteil, physikalische Drehzahl-Grenzen, 3D-vs.-1D-Provenienz, FEM-Nutzbarkeit & ehrliche Modal-Konvergenz (`Valid`, Desktop Headless-`egui` auf macOS ARM64):** `evaluate_combined_modal_campbell_verdict` sperrt `91.000 rpm` (`ResonanceDanger`) & `1e9 rpm` (`OutOfPhysicalValidity`) fail-closed (`FAIL`, `operational_release_allowed = false`, CLI `exit 1`) und weist explizite `3DContinuumFea`- vs. `Reduced1DLumpedTimoshenkoShaftBearing`-Provenienz (`16.759,8 Hz` vs. `1.451,1 Hz`, `11,55×`) aus; Statik-FEM trennt `numerical_solve_converged` strikt von `FemPhysicalValidityVerdict` (Großverformung `> 5 %` / `32×H`-Klasse & gemessen `-1e9 N` `2,77×H` `127,5137 mm` / Fließgrenze `SF 0,0007814` -> `FAIL`, grobes `VoxelHex8` -> `NOT_VERIFIED`, `safety_release_allowed = false`; ehrliche Notiz: früherer externer `59 elems / SF 999 / 1,2 km`-Bericht auf `c757dc67` nicht identisch reproduzierbar); 3D-Modal liefert Einzelnetz-`SingleMeshUnverified` (`release_bindable = false`, `NOT_VERIFIED`) und dokumentiert Alu-6061-`grid 4/6/10`-Drift (`+19,72 %` Mode 3 / `+13,04 %` Mode 1).
  - **Paket 3 — Strikte gemeinsame FEM-/Modal-/Campbell-Eingaben, ehrliche CCX-Ausführungsprobe & entkoppeltes DFM-Blocking-Urteil (`Valid`, Desktop Headless-`egui` auf macOS ARM64):** Gemeinsame strikte Core-Parser lehnen `grid_resolution=1, fixed_side="botom", load_side="tp"` fail-closed (`exit 1`) ab und entfernen stilles Desktop-`egui`-Clamping; `CalculixExecutionProbeReport` (`detect_calculix_solver_verified` / `refresh_calculix_solver_verified` / `probe_calculix_binary_verified_at`) erzwingt echten begrenzten `C3D4`-`.frd`-Rechennachweis und stuft Banner-Fake-`ccx` (`"This is Version 2.20"`, Exit `201`) als ROT `ExecutionProbeFailed` (`is_runnable() == false`, Live-Solve gesperrt) vs. Live-`ccx 2.23` GRÜN `VerifiedMinimalExecution` ein; `DfmVerdictSummary::evaluate_with_wall_thickness` trennt blockierendes Wandstärken-`FAIL` (DN110 `min_wall = 4,0 mm`, `passed = false`, `blocking_failed = true`, CLI `exit 1`) vom rein beratenden Advisory-Score `85/100 (Note B)` (`score_is_advisory_only = true`).
  - **Paket 4 — Manuelle Desktop-UI-Parität (`hainbuch-app`, ohne AI/MCP, Headless-`egui` auf macOS ARM64):** Vollständige Verdrahtung über `calculix_lab.rs`, `optimize.rs`, `fem.rs`, `metrology.rs`, `drawing.rs`, `app.rs` (`+3` neue Multi-Frame-`c19b3_desktop_*`-E2E-Tests, `0` `set_var`/`remove_var` in `app.rs`, `hainbuch-app` `260/260 PASS` in `581,05 s`).
  - **Addendum `#522` — Unabhängige Linux-Reproduktion `5` annotiert / `4` geprüft (`DrawingOnly`-PMI-Gate, `Valid`):** `PmiVerificationScope` (`ModelAndDrawingAnnotations` [Default] fail-closed `NOT_VERIFIED` / `drawing_release_allowed = false` / Batch `exit 1` vs. explizites `ModelPmiOnlyConcept` weiterhin mit `drawing_release_allowed = false` & `unverified_drawing_only_gdt_count = 1`), ohne Mutation von `doc.pmi_gdt` und bei vollem Erhalt legitimer Draft-Exporte (`SVG`/`PDF`/`DXF`).
  - **Gezieltes Offline-CAM-`G94`/`G97`- & `M05`/`M09`-Audit (`cam.rs`, `cam_safety_integrity_lab.rs` — ausschließlich Offline-Entwurfsprüfung, KEIN realer Maschinenlauf / KEINE Maschinenfreigabe!):** ISO/Fanuc (`G90 G17 G40 G49 G80 G21 G94 G97 G54`), Siemens SINUMERIK 840D sl G-Gruppe 15 (`G90 G17 G40 G71 G54 G94`; vermeidet bewusst `G94 G97` im selben Satz wegen NC-Alarm 12050/`G95`), Heidenhain TNC 640 (ISO-`G93`–`G97`-Leak-Sperre + defensives `hh_coolant_on`/Pre-`M30` `M9`/`M5`) sowie `M05`/`M09` (`M5`/`M9`) vor jedem Werkzeugwechsel & Programmende (`BlockedControllerModal`, `0` NC-Bytes, Sentinel unverändert; `+18` neue reguläre Tests gesamt: `hainbuch-core +11`, `hainbuch-agent +4`, `hainbuch-app +3`).
- **Zyklus 19B4 (`fix/v19-25b4-cfd-interchange-integrity`, Basis `48f0bc81`, `v19.25.4`-Kandidat, [CFD_INTERCHANGE_INTEGRITY_CYCLE19B4.md](docs/CFD_INTERCHANGE_INTEGRITY_CYCLE19B4.md)):** OpenFOAM-CFD-4-Schichten-Integrität, STEP-Semantik-Werkstoffprovenienz, Format-Konflikt-Sperre & ehrliches STL/IGES/FeatureWorks, Cross-Platform-Linux-Modal-Mode-Matching-Addendum `#557` & manuelle Desktop-/CLI-/MCP-/Batch-Parität (`crates/hainbuch-kernel/*`, Manifeste, `examples/*`, `.github/*` und historische C17–C19B3-Dokus 100 % unverändert; exakt `36` MCP-Tools bewahrt; einzige autorisierte Benchmark-Änderung ist die Gate-Verschärfung `bench36` für `ap140_10000747` ehrlich `0` KSS-Kanäle):
  - **Paket A — OpenFOAM-CFD-4-Schichten-Trennung, Live-B-Rep-Kanalerkennung/-Bestätigung & Kompressibilitäts-Sperre (`Valid` — Offline-1D-Screening + Offline-Case-Entwurf + hermetische Spy-Beweise; KEIN realer OpenFOAM-Solver-Lauf / KEINE Fertigungsfreigabe!):** Beseitigt Phantom-`6×Ø5`-KSS-Kanäle auf Vollblöcken (`flush_bore_count = 0`, `NoneConfirmed`, `Score 0,0`, `NotVerified`, `0` Dateien) und schließt DN110-`6×Ø10,5`-M10-Schraubenlöcher aus (`BoltOrFastenerHoleExcluded`, niemals automatisch angehakt); trennt 4 typisierte Schichten (`estimation` [`"1D analytical hydraulic screening estimate only (not a 3D CFD proof)"`], `model_validity`, `case_suitability`, `solver_outcome`) + `overall_verdict`; sperrt Luft `40 bar` (`IncompressibleModelInvalidCompressibleRegime`, `Ma ~ 6,00–6,09 >= 0,30`, `P_abs/P_atm > 1,07`, `BlockedBeforeExport`, `0` Dateien, `0` Spy-Aufrufe) und veraltete Geometrie (`StaleGeometryBinding`, `0` Dateien, `0` Spy-Aufrufe) fail-closed vor Disk-I/O & Launch; positive Kontrolle `50×40×20`-Block + `Ø5×20`-Durchgangsbohrung + Bestätigung + Emulsion `2 bar` liefert `v ~ 15,92 m/s`, `Q ~ 18,75 L/min`, `17`-Datei-Offline-Case-Entwurf (`NotVerified`), plus autorisierte `bench36`-Gate-Verschärfung für `ap140_10000747` ehrlich `0` KSS-Kanäle und volle Desktop-/CLI-/MCP-/Batch-Parität.
  - **Paket B — ISO-10303-214/AP242-Semantik-Werkstoffprovenienz, `UnassignedUnknown`-Sperre, Format-Konflikt & ehrliches STL/IGES/FeatureWorks (`Valid`, Desktop Headless-`egui` auf macOS ARM64):** Bettet Standard-ISO-10303-`MATERIAL_DESIGNATION` + `MASS_DENSITY_MEASURE` (`kg/m³`) ein und parst sie verlustfrei (unabhängiger STEP-Roundtrip ohne Sidecar stellt `Aluminum6061` `~0,5591 kg`, `ImportedStepSemanticVerified` wieder her); prüft `.pmi.json`-Sidecars kryptografisch (`step_sha256`, `sidecar_material_seal_sha256`) & geometrisch (`volume_mm3`, `face_count`, `density_g_cm3`) und weist manipulierte/fremde Sidecars fail-closed ab; versetzt neutrale Importe ohne verifizierten Werkstoff in `MaterialAssignmentStatus::UnassignedUnknown` (`verified_mass_kg = None`, `mass_grams = 0,0`, ROTE Desktop-Banner, Verify/Masse/FEM/Modal/Thermik/Beulen/Wuchten/Campbell fail-closed `NOT_VERIFIED` — niemals Fake-Stahl `1,6255 kg`!) bei voller Geometrie-Editierbarkeit und sofortiger Freischaltung nach manueller Werkstoffzuweisung (`assign_material_explicit` + Undo/Redo); weist Format-Endungs-Konflikte (`format="step"` / AP242 -> `mislabeled.stl`) vor Disk-I/O ab (`0` Bytes, Sentinel unverändert); blockiert analytisches FeatureWorks auf facettiertem STL (`FacetedMeshNotAnalyticBRep`, `0` halluzinierte Fasen statt `29`/`270`); dokumentiert IGES-Type-120-`Geom_SurfaceOfRevolution`-`BRepGProp`-Quadraturdrift (`-0,05326 mm` vs. Feinnetz-Divergenzsatz `+0,000434 mm`) ehrlich in `ImportedNeutralBRep` inkl. voller Desktop-/CLI-/MCP-/Batch-Parität.
  - **Addendum `#557` — Cross-Platform-Linux-Modal-Mode-Matching (`fem.rs`, `modal_fem_physics_integrity_lab.rs` — lokal auf macOS ARM64 verifiziert, natives Linux Debian 13 nicht erneut ausgeführt):** Ersetzt vorzeichenloses `RenderMesh`-Skalar-`|u|`-MAC + Greedy-Fallback durch vorzeichenbehaftete 3D-Volumen-Eigenvektorfelder (`ModalVectorFieldSet` + `boundary_degenerate_companions`, in Schema v3 versiegelt), direktionales `compute_modal_vector_mac`, kanonisches MGS/Jacobi-`compute_modal_subspace_mac`, exakte `O(n³)`-Kuhn-Munkres-Zuordnung (`solve_min_cost_assignment_hungarian`) und Fail-Closed-Prüfungen für fehlende Vektoren/Provenienz-Mismatch (`task5a`–`task5c`, `7/7 PASS`; `+28` neue reguläre Tests gesamt: `hainbuch-core +17`, `hainbuch-agent +9`, `hainbuch-app +2`).

---

## [v19.4.0] - 2026-12-24

> **Release-Hinweis:** Annotierter Git-Tag `v19.4.0` & Cargo-Paketversion `19.4.0` auf `main @ 1fc67a9` (**kein veröffentlichtes GitHub-Release**; letzter veröffentlichter GitHub-Release gemäß `GET /releases/latest` ist `v19.2.1` vom `2026-12-24`).

### Neu & Gehärtet in v19.4.0 — Durchgängige Floating-Origin-Mesh-Architektur, kryptografische DAkkS-/ISO-17025-Laborsignaturen, `FemIntegrityCertificate` + FEM-Evidenzanbindung, komplexe Multi-Feature-TNP-Reparatur, 64-Feature-/2.000-Teile-Benchmarks & Kern-Modularisierung (`val28`, `bench56`, unverändert 36 MCP-Tools)
- **P1 — Kryptografische Labor-Authentizität & Rückführbarkeit von Kalibrierzertifikaten** ([calibration.rs](crates/hainbuch-core/src/evidence/calibration.rs), [policy.rs](crates/hainbuch-core/src/evidence/policy.rs), [mod.rs](crates/hainbuch-core/src/evidence/mod.rs), [optimize.rs](crates/hainbuch-app/src/workspaces/optimize.rs)):
  - Neue Strukturen `TrustedCalibrationLab`, `TrustedCalibrationLabRegistry` (inkl. Schlüsselregistrierung & Widerruf `revoke_lab()`), `CalibrationVerificationTier::{SelfDeclared, AccreditedLabSigned}` sowie `PhysicalCalibrationCertificate::sign_as_laboratory()` und `verify_laboratory_signature()` (konstantzeit-HMAC-SHA256 über kanonische Zertifikatsdaten inkl. Akkreditierungsstelle/-nummer & 64-Hex-Dokument-SHA-256 `raw_certificate_sha256`).
  - Neue höchste Freigabestufe `ValidationPolicy::accredited_lab_signed_release()` (`evaluate_policy_with_registries` / `evaluate_release_with_registries`, auch im Desktop-Optimize-Studio auswählbar) mit `CALIBRATION_LAB_SIGNATURE_MISSING`, `CALIBRATION_LAB_SIGNATURE_INVALID` und `CALIBRATION_LAB_REGISTRY_MISSING`.
- **P1 — Versiegeltes `FemIntegrityCertificate` & `NODE_STRUCTURAL_FEM`-Evidenzintegration** ([fem.rs](crates/hainbuch-core/src/fem.rs), [compute.rs](crates/hainbuch-core/src/evidence/compute.rs), [mod.rs](crates/hainbuch-core/src/evidence/mod.rs)):
  - Versiegelt jedes Ergebnis aus `run_fem_analysis` / `run_fem_analysis_with_tnp` automatisch mit `FemIntegrityCertificate` (Engine- + OCCT-Version, Eingangsgeometrie-SHA-256, Randbedingungs-/TNP-SHA-256, vollständiger Knotenfeld-SHA-256 für Verschiebungen & von-Mises-Spannungen sowie kanonischer Ergebnis-Digest + 6-DOF-Gleichgewichtsinvarianten via `FemResult::verify_integrity()`).
  - Neue Methode `EngineeringEvidenceGraph::attach_fem_evidence()` bindet geprüfte FEM-Ergebnisse als `NODE_STRUCTURAL_FEM` in Graph & `artifact_manifest` ein, markiert sie bei Geometrie-/Werkstoffänderung automatisch `Stale` und prüft `FEM_INTEGRITY_INVALID` / `require_verified_fem`.
- **P2 — Durchgängige Floating-Origin-Mesh-Architektur ab C++-Tessellierung, `f64`-Flächenschwerpunkte, BVH-Picking & Präzisionsbudget** ([occt_bridge.cpp](crates/hainbuch-kernel/cpp/occt_bridge.cpp), [lib.rs](crates/hainbuch-kernel/src/lib.rs), [assembly.rs](crates/hainbuch-core/src/assembly.rs), [renderer.rs](crates/hainbuch-app/src/viewport/renderer.rs), [bvh.rs](crates/hainbuch-app/src/viewport/bvh.rs), [picking.rs](crates/hainbuch-app/src/viewport/picking.rs), [render.rs](crates/hainbuch-agent/src/render.rs), [PRECISION_BUDGET.md](docs/PRECISION_BUDGET.md)):
  - Zieht in C++ `tessellate_shape` den exakten `f64`-Bounding-Box-Ursprung `origin_offset_mm` bereits *vor* der `f32`-Konvertierung von jedem OCCT-`gp_Pnt`-Vertex und Kantenpunkt ab und speichert verlustfreie `local_positions` / `local_edge_positions` im `RenderMesh` (`world_position_f64`, `position_relative_to_f64`, `edge_position_relative_to_f64`), durchgängig angebunden an Baugruppen-Transforms, Desktop-`wgpu`-Renderer, Floating-Origin-`MeshBvh`/Kanten-Picking (`raycast_f64`, `raycast_rel`, `pick_mesh_bvh`) und Headless-Agent-Renderer — bewahrt `1 µm`-Details innerhalb `< 0,01 µm` selbst bei `750.000+ mm` Weltkoordinate (wo rohes `f32` `62,5 µm` Quantisierungsverlust erleidet).
  - Exportiert verlustfreie `f64`-Flächenschwerpunkte (`FaceInfo::centroid_f64` / `centroid_world_f64()`) direkt aus OCCT `BRepGProp::SurfaceProperties` für Headless-Face-ID-Annotationen und `cad_measure`, abgesichert durch geometrische 250 m-/750 m-Projektions- und BVH-Picking-Regressionstests sowie das verbindliche Subsystem-Präzisionsbudget in [docs/PRECISION_BUDGET.md](docs/PRECISION_BUDGET.md).
- **P1/P2 — Kern-Modularisierung, Komplexe TNP-Reparatur & Großskalen-Benchmarks** ([document/](crates/hainbuch-core/src/document/mod.rs), [evidence/](crates/hainbuch-core/src/evidence/mod.rs), [independent_validation_lab.rs](crates/hainbuch-core/tests/independent_validation_lab.rs), [engineering_benchmarks.rs](crates/hainbuch-core/tests/engineering_benchmarks.rs), [build-windows.yml](.github/workflows/build-windows.yml)):
  - Modularisiert `document.rs` (4.847 Zeilen) in `document/{mod,samples,repair,rebuild}.rs` und `evidence.rs` (3.357 Zeilen) in `evidence/{mod,calibration,policy,compute}.rs` bei 100 % unveränderter öffentlicher API.
  - Neues `val28_v19_4_floating_origin_lab_signatures_fem_integrity_and_complex_tnp_repair` prüft alle 4 Säulen inkl. atomarer 3-Feature-Batch-TNP-Reparatur (`SketchOnFace` + `MidplaneBetweenFaces` + `Fillet`) an einem abgestuften Flansch mit vorgelagertem `TopSplitSlotCut`.
  - Neues `bench56_v19_4_complex_60_feature_history_and_2000_part_assembly_benchmarks` (im Release-Gate verdrahtet) misst eine reale 64-Feature-Historie (`3,36 ms` inkrementelles Trailing-Edit, `1,65 ms` Zero-Copy-Warm-Cache) und eine 2.000-Teile-Baugruppe (`6,60 ms` Sparse-Solver, `0,65 ms` 2.000-Box-BVH) inkl. RSS-Speicherdelta.
  - Schließt zusätzlich ein Single-Flight-Double-Lock-TOCTOU in [cache.rs](crates/hainbuch-core/src/cache.rs) durch atomares `get_if_present()` innerhalb des `global_cache()`-Locks.

---

## [v19.3.0] - 2026-12-24

### Neu & Gehärtet in v19.3.0 — Akkreditierte Kalibrierzertifikate, GUM-Unsicherheitstrennung, OCCT-/Solver-Versionsbindung, Transaktionale TNP-Reparatur, STEP-Rekursionslimit, Headless-`f64`-Floating-Origin-Renderer & Reproduzierbare CAD-Benchmarks (`val27`, `bench55`, unverändert 36 MCP-Tools)
- **P0 — Rückführbare Prüfstand-Kalibrierzertifikate & Akkreditierte Produktionsfreigabe** ([evidence.rs](crates/hainbuch-core/src/evidence.rs), [optimize.rs](crates/hainbuch-app/src/workspaces/optimize.rs)):
  - Neue Datenstrukturen `PhysicalCalibrationCertificate` und `PhysicalMeasuredSample` sowie `EngineeringEvidenceGraph::record_calibrated_physical_validation()` und `ValidationPolicy::accredited_production_release()` (auch im Desktop-Optimize-Studio auswählbar).
  - Prüft kalendarisch echte ISO-8601-Daten & Gültigkeit (`test_date_iso <= calibration_valid_until_iso`), strikte Einheitenkonsistenz zwischen Messstichproben und `uncertainty_unit`, Bessel-korrigierte Typ-A-Stichprobenstatistik + Typ-B-Geräteunsicherheit ($k = 2$, JCGM 100:2008) sowie `CALIBRATION_CERTIFICATE_MISSING` / `CALIBRATION_CERTIFICATE_INVALID`.
- **P0 — Strikte Trennung Modell- vs. Messunsicherheit & GUM-RSS-Kombination** ([evidence.rs](crates/hainbuch-core/src/evidence.rs)):
  - Erweitert `UncertaintyBudget` um unveränderliche `model_uncertainty`/`model_unit`/`model_sources` strikt getrennt von physischer `measurement_uncertainty`/`measurement_unit`/`measurement_sources`, berechnet bei einheitenkompatiblen Budgets exakt die kombinierte GUM-Unsicherheit `combined_rss_uncertainty = hypot(u_model, u_meas)` und ergänzt getrennte Policy-Grenzwerte `max_model_uncertainty` / `max_measurement_uncertainty`.
- **P0 — Live-OCCT- & Solver-Versionsbindung** ([occt_bridge.h](crates/hainbuch-kernel/cpp/occt_bridge.h), [occt_bridge.cpp](crates/hainbuch-kernel/cpp/occt_bridge.cpp), [lib.rs](crates/hainbuch-kernel/src/lib.rs), [evidence.rs](crates/hainbuch-core/src/evidence.rs), [eval.rs](crates/hainbuch-core/src/eval.rs), [cache.rs](crates/hainbuch-core/src/cache.rs)):
  - Stellt `hainbuch_kernel::occt_version()` (`OCC_VERSION_COMPLETE`, per `OnceLock` gecacht) über Rust/C++-FFI bereit und bindet Engine- + OCCT-Version in `SolverIdentity.kernel_version`, `EngineeringEvidenceGraph::refresh_incremental()` (inkl. zwingender Neuberechnung von `NODE_RELEASE_GATE` sobald ein Analyseknoten neu berechnet wurde), `RebuildCache`-Ketten-/Branch-Hashes und den SHA-256-`part_content_key` ein.
- **P0 — Transaktionale & Eindeutige TNP-Referenzreparatur** ([document.rs](crates/hainbuch-core/src/document.rs), [command_engine.rs](crates/hainbuch-core/src/command_engine.rs), [property_manager.rs](crates/hainbuch-app/src/ui/property_manager.rs)):
  - Führt `PartDocument::repair_broken_reference_strict()` und `DomainCommand::RepairTnpReference` mit `expected_doc_hash`-Revisionsbindung, Ablehnung von `0`- & doppelten IDs, Upstream-`ExactOne`-Bijektionsprüfung auf dem Pre-Feature-B-Rep & `TnpRegistry`, atomarer `FaceSignature`/`EdgeSignature`- + persistenter TNP-Schlüsselbindung und verpflichtendem `StagedCacheCommit`-Rollback (auch bei `auto_rollback_on_error: false`) ein.
  - Verdrahtet den Desktop-TNP-Reparatur-Assistenten über die reine Lese-Zuordnung `map_selection_to_pre_fid()` (mit Abstands-/Eindeutigkeitsschranke) vollständig auf `ctrl.apply_domain_command(&DomainCommand::RepairTnpReference)` inkl. nicht-mutierender Dry-Run-Vorschau.
- **P1 — STEP-Einheiten-Rekursionslimit, Headless-`f64`-Floating-Origin-Renderer & Performance-Benchmark-Suite** ([step_validation.rs](crates/hainbuch-core/src/step_validation.rs), [render.rs](crates/hainbuch-agent/src/render.rs), [independent_validation_lab.rs](crates/hainbuch-core/tests/independent_validation_lab.rs), [engineering_benchmarks.rs](crates/hainbuch-core/tests/engineering_benchmarks.rs), [build-windows.yml](.github/workflows/build-windows.yml)):
  - Begrenzt STEP-CAx-IF-Einheitenketten fail-closed auf `MAX_STEP_UNIT_RECURSION_DEPTH = 64` (verhindert Stack-Overflows bei pathologischen azyklischen Ketten).
  - Rüstet `render_pane_geometry()` in `hainbuch-agent/src/render.rs` auf kamerarelative `f64`-Floating-Origin-Projektion für jitterfreies Headless-Rendering bei `100.000+ mm` Weltkoordinaten auf.
  - Ergänzt `val27_v19_3_calibration_gum_tnp_transaction_step_depth_and_version_binding` und `bench55_v19_3_industrial_validation_tnp_transaction_and_perf_report` (im Release-Gate verdrahtet) inkl. reproduzierbarem 7-Subsystem-CAD-Performance-Report.

---

## [v19.2.1] - 2026-12-24

> **Release-Hinweis:** Letzter veröffentlichter GitHub-Release (`GET /releases/latest`, `2026-12-24`).

### Behoben & Gehärtet in v19.2.1 — Evidence-HMAC-/Stale-Geometry-/History-Härtung, CommandEngine-/STEP-/Job-Fail-Closed-Schranken, deterministisches Gmsh/CalculiX & ToleranceScan-Sicherheit sowie Floating-Origin-Kamera-Präzision (`val26`, `bench54`, unverändert 36 MCP-Tools)
- **P0/P1 — Evidence Graph Kryptografie, `geometry_stale`-Gate & Prüfhistorie** ([evidence.rs](crates/hainbuch-core/src/evidence.rs)):
  - Bindet alle `nodes`-`BTreeMap`-Schlüssel (`map_key`) und typisierte kanonische Nicht-Endlichkeits-Tags (ohne `serde_json::json!`-`null`-Kollaps) direkt in `canonical_certificate_payload_bytes()` ein und prüft in `evaluate_policy_with_key()` für jeden Eintrag `map_key == node.id` (`NODE_ID_MISMATCH`) — schließt ordnungserhaltende HMAC-/Policy-Key-Shift-Bypässe.
  - Schließt alle drei gekoppelten `geometry_stale`-Release-Gate-Lücken: `compute_root_hashes()` umfasst nun `parameter_bindings`, `rollback_count`, `geometry_stale`, `blocked_feature_ids` und `has_solid`; `record_physical_validation()` blockiert Aufzeichnungen bei veralteten Upstream-Abhängigkeiten und bewahrt Root-Stale-Blocker beim Gate-Recompute; `evaluate_policy_with_key()` prüft unter `forbid_stale` auch alle 6 `input.*`-Wurzelknoten.
  - Schützt historische physische `FAIL`-Prüfberichte auf unverändertem `input_hash` sowohl gegen erneute `PASS`-Aufzeichnung (kein Upgrade auf `PhysicallyValidated`, `release_allowed = false`) als auch gegen Edit+Revert (`H_A → H_B → H_A`, erzwingt `Fail` und `PHYSICAL_TEST_FAILED`).
  - Hasht das rohe `scenario.manufacturer_max_rpm` zusätzlich zum effektiven Wert (verhindert Cache-Reuse bei Hersteller-Limit-Überschreitung), korrigiert die `NODE_MONTE_CARLO`-Einheiten-Beibehaltung (`"ppm (95% upper bound)"`) und lehnt `NaN`/negative `workpiece_od`/`delta_temp_k`-Werte fail-closed ab.
- **P1/P2 — Command Engine, STEP CAx-IF & Ressourcen-Schranken** ([document.rs](crates/hainbuch-core/src/document.rs), [command_engine.rs](crates/hainbuch-core/src/command_engine.rs), [step_validation.rs](crates/hainbuch-core/src/step_validation.rs), [job.rs](crates/hainbuch-core/src/job.rs)):
  - Vergleicht beim Auto-Rollback strukturierte Fehleridentitäten `(feature_id, code, kernel_code, message)` via `cached_error_identities()`, sodass auch ein Fehlerwechsel innerhalb desselben Features sauber zurückgerollt wird.
  - Erzwingt Rollback und gestaffelte Cache-Isolation (`StagedCacheCommit`) bei `BoundConformingButInfeasible`-Reparaturen unabhängig von `auto_rollback_on_error: false`.
  - Entfernt den stillen Namens-Fallback (`'INCH'`/`'FOOT'`) in `resolve_conversion_based_unit_scale` ohne auflösbare `MEASURE_WITH_UNIT`-Referenz (strikt fail-closed).
  - Macht `JobContext::with_resource_limits()` analog zu `with_fuel()` strikt monoton (nur enger ziehend, niemals abschwächend).
- **P1/P2 — Deterministisches Gmsh/CalculiX & ToleranceScan-Härtung** ([fem.rs](crates/hainbuch-core/src/fem.rs), [tolerance_scan.rs](crates/hainbuch-core/src/tolerance_scan.rs)):
  - Ergänzt `General.NumThreads = 1;` und `Mesh.RandomSeed = 1;` in `build_gmsh_healing_geo` sowie deterministische Bolzen-Auswahl und kanonisch sortierte `*NSET`-Karten für reproduzierbare Multi-Body-CalculiX-Läufe.
  - Klassifiziert nicht-endliche/`> 1e5` `candidate_wider_tol`-Werte fail-closed als `TrafficLight::RedKeepTight` mit `0.0` Kosteneinsparung (inkl. direkter Single-Item-Anwendung bei doppelten Kategorien), begrenzt `cone_angle_arcmin <= 2700` vor `tan()`, sichert `compute_rigid_worst_case_runout_um` & `classify_tolerance_item` gegen `NaN`/`Inf`, lehnt nicht-endliche `ScanLoadCase`/`BoltPreloadSpec`-Werte vor jedem `.inp`-Export ab, behebt Multi-Body-BCs für fixierte Sekundärkörper & `ComponentId`-Metadaten und verwirft korrupte `NaN`/`****`-Zeilen in `parse_frd_data_line` ohne Spaltenverschiebung.
- **P1/P2 — Viewport-Kamera Floating-Origin & Endlichkeits-Schranken** ([camera.rs](crates/hainbuch-app/src/viewport/camera.rs)):
  - Begrenzt `aspect` (`+Inf`/`NaN` bei eingeklappten Panels) und `fov_y_rad` in `proj_matrix()`, sichert `screen_ray()`/`screen_ray_rel()` gegen singuläre Matrizen und `w == 0`, leitet `pan()` und `view_matrix()` direkt aus `(yaw, pitch)` ohne `f32`-Auslöschung bei `1e8+ mm` her, schützt `orbit()`/`zoom()`/`start_transition_to(duration_s)` gegen `NaN`/`Inf` und bricht aktive Transitions inkl. `f64`-`target_f64`-Synchronisation in allen Sofort-Settern ab.
- **Validierung & Benchmarks**: Neues `val26_v19_2_1_evidence_command_step_job_and_tolerance_scan_hardening` (inkl. echtem Mid-Flight-Warm-Cache-Abbruchtest), `bench54_v19_2_1_evidence_tolerance_command_and_determinism_gate` (im Release-Gate verdrahtet) und neue `camera.rs`-Regressionstests.

---

## [v19.2.0] - 2026-12-24

### Behoben & Gehärtet in v19.2.0 — Ganzheitlicher 6-Crate Deep-Bug-Sweep: C++-FFI- & Bipartite-Härtung, Atomares Staged-Caching, STEP-SI-Präfix- & Parser-Korrekturen, Solver-Integrität, Desktop-UI/Gizmo-Präzision & Web-/MCP-End-to-End-Verdrahtung (`val25`, `bench53`, unverändert 36 MCP-Tools)
- **P0/P1 — C++-Kernel, FFI-Sicherheit & Abbrechbarkeit** ([occt_bridge.cpp](crates/hainbuch-kernel/cpp/occt_bridge.cpp), [lib.rs](crates/hainbuch-kernel/src/lib.rs)):
  - Härtet `solve_bipartite_face_assignment_ffi` gegen `std::bad_alloc`-Abbrüche & `int`-Überläufe (`<= 4096` + `uint64_t` + `try/catch`) und korrigiert `solve_bipartite_global_with_ambiguity` so, dass eindeutige 1:1-Treffer mit Kosten im Bereich `[6,567; 9,5)` nicht mehr fälschlich gegen die Dummy-Spalte (`UNMATCHED_COST = 10,0`) als mehrdeutig verworfen werden.
  - Propagiert `OcctCancelledError` vor generischen `catch`-Blöcken in `move_face_shape`, `apply_multi_thickness_shell` und `make_sweep_pipe_wire_segments`, ersetzt unbegrenzte periodische UV-`while`-Schleifen in `make_g1_boundary_patch_on_face` durch endlich abgesichertes `std::remainder`, schaltet 37 weitere `Result`-FFI-Operationen auf den abbrechbaren `OcctScopedLock` um, prüft Abbruch in `tessellate_shape`-Kanten-Schleifen und liefert bei abgebrochenem OBJ/glTF-Export sauber `KernelErrorCode::Cancelled` statt `NullShape`.
  - Kopiert `boolean_recovery` in `copy_shape`, berechnet `min_gap_guard` auch für Batch-Booleans und garantiert in `project_points_to_brep_faces` stets eine Rückgabelänge exakt gleich `n_pts` (inkl. Fehler-/Leer-Padding).
- **P0/P1 — Fuel- & Cancellation-Linearisierbarkeit, Staged-Cache-Atomarität & Aktive-Feature-Verifikation** ([job.rs](crates/hainbuch-core/src/job.rs), [eval_profiles.rs](crates/hainbuch-core/src/eval_profiles.rs), [eval.rs](crates/hainbuch-core/src/eval.rs), [document.rs](crates/hainbuch-core/src/document.rs), [failure.rs](crates/hainbuch-core/src/failure.rs), [command_engine.rs](crates/hainbuch-core/src/command_engine.rs)):
  - `CancellationToken::is_cancelled()` spiegelt direkte `kernel_flag().cancel()`-Aufrufe; `FuelState::reserve_checked` nutzt `checked_add` auch bei unbegrenzten Kontexten; `FuelState::store()` schützt aktive Reservierungen/Kindzustände; `JobContext::check()` arbeitet single-lock mit `checked_add`; `subtask_budget()` schließt Kinder auf geschlossenen/abgebrochenen Eltern; `merge_subtask_fuel()` verbucht `spent + reserved` und blockiert Doppel-Merges.
  - Neues `StagedCacheCommit` + `SelectiveCacheTarget`: abgebrochene Rebuilds und zurückgerollte `command_engine`-Transaktionen mutieren oder trunkieren den warmen `RebuildCache` niemals; abgebrochene Extrude-Löcher landen nie ungeschnitten im Branch-Cache.
  - `GeometryVerificationPolicy::verify_rebuild_for_feature_in_document()` blockiert unterdrückte, hinter dem Rollback-Balken liegende oder im Batch gelöschte Ziel-Features; `DomainCommand::Batch` verhindert Stale-Provenance-Bypass nach vorgelagerten Nicht-Reparatur-Edits, nutzt TNP-DAG-Prüfungen für `SetFeatureSuppressed`/`MoveFeature`, vergleicht pro Feature neue Fehler-Sets beim Auto-Rollback und prüft alle Zielmaße (`radius_end_mm`, `dist1_mm`/`dist2_mm`, `face_thickness_overrides`). `GeometryFit::suggested_repair_value` sichert große offene `AtLeast`-Grenzen mit `next_up()`.
- **P0/P1 — STEP CAx-IF Einheitenskalierung & Fail-Closed-Parser** ([step_validation.rs](crates/hainbuch-core/src/step_validation.rs), [verify.rs](crates/hainbuch-core/src/verify.rs)):
  - Korrigiert SI-Präfix-Potenzen für `.SQUARE_METRE.` (`(1000 * prefix)^2`) und `.CUBIC_METRE.` (`(1000 * prefix)^3`), unterstützt `DATA ;` / `DATA/*c*/;`, anführungszeichensicheres Klammer-Matching (`CONVERSION_BASED_UNIT('INCH (US)', ...)`), komplexe `MEASURE_WITH_UNIT`/`DERIVED_UNIT`, begrenzte `GLOBAL_UNIT_ASSIGNED_CONTEXT`-Extraktion und `checked_add` bei Exponenten.
  - Meldet nicht-positive/ungültige Volumen- & Flächenwerte, fehlende `#item_id`-Referenzen und fehlerhafte `CARTESIAN_POINT`-Koordinaten strikt als `Discrepancy` (ohne `1e-9`-Nenner-Verzerrung bei Mikrobauteilen); `verify.rs` verlangt bei STEP-Roundtrip nun `StepValidationStatus::Verified` und schluckt keine GVP-Injektionsfehler mehr.
- **P1 — Solver-Integrität (`assembly.rs`, `fem.rs`, `threads.rs`, `tnp.rs`, `mesh_fit.rs`)**:
  - `SparseGivensQr::insert_row` eliminiert kleine Einträge in bereits belegten Pivot-Spalten stets orthogonal statt vorzeitiger Verwerfung; `solve_dense_linear` & LM-Schleifen lehnen nicht-endliche (`NaN`/`Inf`) Schritte sauber ab.
  - FEM-3-Netz-Konvergenz prüft konfigurierte 3D-Spannungssonden nun strikt auf Monotonie & GCI-Limit (`gci_probe_stress_fine_pct`), und die 4-Netz-Prüfung lehnt unbegrenzte 3-Netz-GCI-Bänder (`> 50 %`) ab.
  - ISO 965-1 erzwingt Tabelle-2-Außengewinde-Scheitelgrade (`4 | 6 | 8`), speichert Gangrichtung (`left_hand: bool`), lehnt widersprüchliche `LH`/`RH`-Angaben sowie gegenläufige Paarungen (`-LH` vs `RH`) ab; TNP-3.0-Fingerprint-Tie-Breaking verlangt vollständige Fingerabdrücke aller Kandidaten (`scored.len() == cands.len()`); `mesh_fit.rs` begrenzt Bohrungs-Padding lokal auf bündige Außenkappen (`<= 0,02 mm`).
- **P0/P1/P2 — Desktop-UI, 3D-Gizmos, Web-CAD & MCP-Agent** ([feature_cmd.rs](crates/hainbuch-app/src/commands/feature_cmd.rs), [preview_worker.rs](crates/hainbuch-app/src/commands/preview_worker.rs), [gizmos.rs](crates/hainbuch-app/src/viewport/gizmos.rs), [app.rs](crates/hainbuch-app/src/app.rs), [property_manager.rs](crates/hainbuch-app/src/ui/property_manager.rs), [transactions.rs](crates/hainbuch-app/src/document/transactions.rs), [command_registry.rs](crates/hainbuch-app/src/ui/command_registry.rs), [hainbuch-web/src/main.rs](crates/hainbuch-web/src/main.rs), [index.html](crates/hainbuch-web/web/index.html), [session.rs](crates/hainbuch-agent/src/session.rs), [mcp.rs](crates/hainbuch-agent/src/mcp.rs)):
  - Behebt P0-Instant-Preview-Bug (`RefPlane` / Validierungen in `poll_or_dispatch_async_preview`), trennt Preview-Warnungen von Fehlern, richtet `rollback_count` über Sync-/Async-Vorschau & Commit aus, stoppt Background-Preview vor Commit/Undo/Redo/Rebuild und bereinigt On-Canvas-Gizmo-Status.
  - Exakte 2×2-Screen-Jakobi-Inversion für Triad-Ebenen-Drag (`screen_drag_to_plane_delta_mm`), korrekter Schnitt-Gizmo-Anker bei `flip == true`, symmetrischer Extrude-Gizmo-Griff, Erhalt der `Alt`-`0,1 mm`-Feinrastung, ehrliche Dry-Run-Meldungen in Desktop & Web, `X-Hainbuch-Stale` + isolierte Dry-Run-Ausführung im Web-Server, korrigiertes Web-Fehler-Parsing (`err?.error || err?.message`) & Undo/Redo-Stack-Erhalt, STEP-GVP-Export im Desktop-Ribbon sowie `failure_report`, `cad_edit_feature(action="repair_fit")`, Dry-Run-Kaskaden und `caxif_gvp_injected` im MCP-Server (exakt 36 MCP-Tools).

---

## [v19.1.1] - 2026-12-24

### Behoben & Gehärtet in v19.1.1 — Memory-Safe Owning TLS Cancellation, Hierarchische Fuel-Abrechnung, Strikte Geometrie-Verifikationspolitik, Fail-Closed STEP-Einheiten & Native ASan/UBSan-CI (`val24`, `bench52`, unverändert 36 MCP-Tools)
- **P0 — Speichersicherer OCCT-Cancellation-Guard (`!Send + !Sync`, Owning `shared_ptr`-TLS-Stack & `with_occt_cancellation`)** ([occt_bridge.h](crates/hainbuch-kernel/cpp/occt_bridge.h), [occt_bridge.cpp](crates/hainbuch-kernel/cpp/occt_bridge.cpp), [lib.rs](crates/hainbuch-kernel/src/lib.rs)):
  - Entfernt rohe Zeiger (`prev_ptr` / `occt_cancel_flag_addr`) aus TLS und `ThreadCancelProgress` vollständig; C++ hält nun einen besitzenden `std::shared_ptr<std::atomic<bool>>`-TLS-Stack mit monotonen `token_id`-Einträgen, wodurch Use-after-free selbst bei beliebiger Out-of-Order-Freigabe oder parallelen OCCT-TBB-Threads ausgeschlossen ist.
  - `ScopedOcctCancelGuard` ist über `PhantomData<std::rc::Rc<()>>` compile-time-geprüft `!Send` und `!Sync`; neue lexikalisch gekapselte API `with_occt_cancellation()` garantiert strukturierte Lebensdauern inkl. Unwind-Cleanup.
- **P2 — Abbrechbare OCCT-Kernel-Warteschlange & echte Mid-Flight-Cancellation-Tests** ([occt_bridge.cpp](crates/hainbuch-kernel/cpp/occt_bridge.cpp), [independent_validation_lab.rs](crates/hainbuch-core/tests/independent_validation_lab.rs), [engineering_benchmarks.rs](crates/hainbuch-core/tests/engineering_benchmarks.rs)):
  - Rüstet `g_occt_kernel_mutex` auf `std::recursive_timed_mutex` um, sodass wartende abbrechbare OCCT-Operationen innerhalb von `<= 1 ms` mit `KernelErrorCode::Cancelled` aus der Mutex-Warteschlange ausbrechen (Destruktoren bleiben nicht-werfend).
  - Neue synchronisierte Mid-Flight- & Queue-Abbruchtests mit P95-Latenzprüfung (`val24`, `bench52`) sowie nativer C++17-ASan+UBSan-Harness (`crates/hainbuch-kernel/cpp/test_cancel_safety_asan.cpp`), fest integriert in `.github/workflows/ci.yml`.
- **P1 — Hierarchische Mehrstufen-Fuel-Abrechnung & unveränderliches globales Limit** ([job.rs](crates/hainbuch-core/src/job.rs)):
  - Verschiebt `limit: Option<u64>` unveränderlich in `FuelState`, sodass `with_fuel(None)` oder `with_fuel(Some(larger))` bestehende Obergrenzen niemals aufweichen können (monoton verschärfend).
  - Rekursive `parent: Option<Arc<FuelState>>`-Abrechnung (`close_for_settlement` + `receive_settlement`) pinnt offene Grandchild-Reservierungen im Parent und propagiert verspätete oder parallele Abrechnungen über beliebige Ebenen (`Parent -> Child -> Grandchild -> ...`) deadlock-frei (Child-vor-Parent-Lock-Ordnung) ohne Fuel-Verlust.
- **P1/P2 — Gemeinsame strenge `GeometryVerificationPolicy`, atomare Cache-Übernahme & individuelle Batch-Reparaturzertifikate** ([failure.rs](crates/hainbuch-core/src/failure.rs), [document.rs](crates/hainbuch-core/src/document.rs), [command_engine.rs](crates/hainbuch-core/src/command_engine.rs)):
  - Einheitliches 7-Kriterien-Gate (`!cancelled`, `!geometry_stale`, `solid.is_some()`, `volume_mm3.is_finite() && > 0.0` gegen `NaN`/`Inf`, bestandenes B-Rep-Audit `is_valid && solid_count > 0 && open_shell_count == 0`, 0 Ziel-Fehler & 0 TNP-Referenzfehler, 0 neue Downstream-Fehler).
  - `PartDocument::apply_transactional_geometry_fit_repair()` übernimmt geprüfte Dokument- und `RebuildCache`-Artefakte atomar ohne ungesicherten zweiten Rebuild.
  - `CommandReceipt::repair_verifications: Vec<RepairVerificationRecord>` liefert individuelle Zertifikate je repariertem Feature inkl. Post-Batch-Parameterprüfung und konsistenter Transaktions-Hash-Provenance in `DomainCommand::Batch`.
- **P1 — Zyklische & unbekannte STEP-Einheiten fail-closed abgesichert** ([step_validation.rs](crates/hainbuch-core/src/step_validation.rs)):
  - Zyklenschutz (`visited: BTreeSet<u64>`) bei der STEP-Einheitenauflösung, Auflösung expliziter `LENGTH_MEASURE_WITH_UNIT`-Referenzen und striktes Fail-Closed (`StepValidationStatus::Discrepancy` bzw. `Err`) statt stillschweigender `1,0 mm`-Ersetzung bei zyklischen, fehlenden oder unbekannten STEP-Einheiten.

---

## [v19.1.0] - 2026-12-24

### Behoben & Gehärtet in v19.1.0 — Strict Fuel Invariants, Transaktionale Geometrie-Reparatur-Verifikation & End-to-End OpenCASCADE Cooperative Cancellation (`val23`, `bench51`, unverändert 36 MCP-Tools)
- **P0 — Strenge Check-Before-Write-Fuel-Invariante & nicht-wiederverwendbare abgerechnete Subtask-Kontexte (`crates/hainbuch-core/src/job.rs`)**:
  - `FuelState::consume_checked()` prüft `spent + delta + reserved <= limit` nun strikt **vor** jeder Mutation von `spent`, sodass fehlgeschlagene Aufrufe (`Err(JobError::OutOfFuel)`) niemals `spent` verfälschen oder die globale Obergrenze `spent + reserved <= limit` verletzen.
  - `ReservedSubtaskBudget::settle()` / `Drop` versiegelt den zugehörigen Kind-`FuelState` atomar (`closed = true`), sodass ein nach Abrechnung gehaltener Klon des Kind-`JobContext` dauerhaft mit `Err(JobError::OutOfFuel)` blockiert bleibt.
- **P0 — Verpflichtende `RepairProvenance` & Transaktionale Geometrie-Machbarkeitsprüfung (`failure.rs`, `document.rs`, `command_engine.rs`, `property_manager.rs`, `app.rs`, `hainbuch-web/web/index.html`)**:
  - Entfernt die ungesicherte `None`-Bypass-Methode `PartDocument::apply_geometry_fit_repair()`; `apply_verified_geometry_fit_repair()` und `DomainCommand::RepairFeatureGeometryFit` verlangen jetzt verpflichtend eine gültige kryptografische/TNP-`RepairProvenance`.
  - Neues Typ-Modell `RepairVerificationStatus::{BoundConformingUnverified, GeometricallyVerified, BoundConformingButInfeasible}` + `TransactionalRepairOutcome` sowie `PartDocument::apply_transactional_geometry_fit_repair()` trennen numerische Grenzwertkonformität explizit vom echten OpenCASCADE-Rebuild-Nachweis.
  - Schließt eine Rollback-Lücke in `command_engine.rs`: Reparaturen, bei denen das Ziel-Feature weiterhin einen Fehler liefert (auch bei unveränderter Gesamtfehlerzahl `1 -> 1`), werden atomar zurückgerollt (`BoundConformingButInfeasible`). Desktop PropertyManager, 3D-On-Canvas-Callout und Web-CAD deaktivieren Ein-Klick-Reparaturen ohne gültige Provenance und zeigen den verifizierten Status explizit an.
- **P1 — Echte End-to-End-Kooperativ-Abbruchpropagation bis in OpenCASCADE 7.5–7.9 (`occt_bridge.h`, `occt_bridge.cpp`, `hainbuch-kernel/src/lib.rs`, `job.rs`, `eval.rs`, `document.rs`, `preview_worker.rs`)**:
  - Neue C++ `OcctCancelFlag` + `ThreadCancelProgress : public Message_ProgressIndicator` + Rust RAII `ScopedOcctCancelGuard` propagieren `CancellationToken` direkt in OpenCASCADE Booleans (inkl. Sofortabbruch ohne Stage-2/3/4-Retry), Fillets, Variable Fillets, Chamfers, Asymmetric Chamfers, Shells und `BRepMesh_IncrementalMesh`-Tessellierung (`KernelErrorCode::Cancelled` -> `ErrorClass::ResourceLimit`).
  - Neue Methode `PartDocument::rebuild_incremental_cancellable()` bricht Feature-Schleife und Tessellierung frühzeitig ab (`RebuildOutput::cancelled == true`), ohne `RebuildCache` zu korrumpieren; `AsyncPreviewWorker` nutzt nun echten kooperativen Abbruch statt bloßem Ergebnisverwerfen.
- **P1 — Verschärftes UI-Performance- & Cancellation-Labor (`preview_worker.rs`, `command_registry.rs`, `val23`, `bench51`)**:
  - Verschärft das 100-Edits-Submission-Gate in `AsyncPreviewWorker` von `< 2 s` auf `< 100 ms`, prüft `cancellable_rebuild_aborts_early_and_preserves_cache_integrity` sowie die 60-FPS-Frame-Budget-P95-Latenz der `CommandRegistry`-Suche (`< 16,7 ms`) und verifiziert alle V19.1-Invarianten in `val23_v19_1_strict_fuel_invariants_transactional_repair_and_end_to_end_cancellation` & `bench51_v19_1_transactional_repair_strict_fuel_and_occt_cancellation`.

---

## [v19.0.1] - 2026-12-23

### Behoben & Gehärtet in v19.0.1 — Deep-Audit-Härtung: Grenztreue Sub-Mikrometer-Geometriereparatur, Kryptografische/TNP-`RepairProvenance`, Atomare Globale Subtask-Fuel-Reservierung & 19 Core-/Desktop-/Web-CAD-Bugfixes (`val22`, `bench50`, unverändert 36 MCP-Tools)
- **P0 — Grenztreue `GeometryFit`-Rundung ohne `0,001 mm`-Untergrenze (`crates/hainbuch-core/src/failure.rs`, `hainbuch-web/web/index.html`)**:
  - Neue Methoden `GeometryFit::is_satisfied_by()` & `GeometryFit::round_within_bound()` ersetzen die pauschale 3-Nachkommastellen-Abrundung und die starre `1e-3`-Untergrenze durch richtungsabhängige (`floor` für `AtMost`, `ceil` für `AtLeast`), skalenadaptive Rundung mit verpflichtender Nachbedingungsprüfung gegen den zertifizierten Grenzwert (inkl. Sub-Mikrometer-Grenzen wie `0,000800 mm` und 6-stelligem Format in `format_bound_de()`).
- **P0 — Kryptografische & TNP-gebundene `RepairProvenance` + transaktionale Dry-Run-Vorschau (`failure.rs`, `document.rs`, `command_engine.rs`, `property_manager.rs`, `app.rs`, `hainbuch-web/web/index.html`)**:
  - Jeder `GeometryFailureReport` wird beim Rebuild mit `RepairProvenance` (`doc_hash`, `feature_id`, `parameter_name`, `original_value`, `tnp_ref_keys`) gestempelt; `apply_verified_geometry_fit_repair()` lehnt veraltete Reparaturvorschläge nach zwischenzeitlichen Modelländerungen deterministisch ab.
  - Variable `Fillet` (`radius_end_mm`), `AsymmetricChamfer` (`dist1_mm`/`dist2_mm` proportional) und `Shell` (`face_thickness_overrides`) erzwingen jetzt alle geänderten Maße ohne `1e-3`-Floor oder Rundungs-Überschuss strikt innerhalb des `GeometryFit`-Grenzwerts.
  - Desktop PropertyManager und Web-CAD routen Ein-Klick-Reparaturen über die transaktionale Command Engine (automatischer Rollback) und bieten eine explizite **„Vorschau (Dry-Run)“**-Prüfung.
- **P0 — Atomare globale Vorab-Fuel-Reservierung für parallele Subtasks (`crates/hainbuch-core/src/job.rs`)**:
  - Gemeinsam synchronisierter `FuelState` (`Mutex<(u64, u64)>`) + `JobContext::reserve_subtask_budget()` + RAII-`ReservedSubtaskBudget` (`settle()` / `Drop`) verhindern globale Budget-Überbuchung über parallele Worker-Threads und geben ungenutztes Fuel sofort atomar frei.
- **P0/P1/P2 — 19 weitere tiefgehende Audit-Fixes über alle Ebenen**:
  - **Core (`certified_math.rs`, `step_validation.rs`, `mesh_fit.rs`, `threads.rs`)**: Fail-Closed bei `NaN`/negativen Eingaben in `SurfaceApproximationCertificate::certify`, `ToleranceGrowthReport::evaluate`, `Ivl::contains_zero`, `verify_step_validation_properties` und `check_surface_developability`; UTF-8-erhaltender STEP-P21-Kommentar-/Keyword-Parser (ignoriert `DATA;`/`ENDSEC;` in Strings), vollständige SI-/Imperial-Einheitenskalierung inkl. Schwerpunkt-Rückskalierung beim CAx-IF-Export; kollisionsfreie Temp-STL-Dateinamen (`AtomicU64`), Sackloch-schützendes Bohrungs-Padding und invertierte Vollkegel-Abwicklung (`r_bottom == 0`); Linksgewinde-/Leerzeichen-Parsing (`"M10-6g LH"`, `"Tr20x4 LH"`), Ablehnung unmöglicher negativer Kerndurchmesser (`M2x2-6g`) und korrigierte Außenkegel-Gewindeevidenz.
  - **Desktop UI (`app.rs`, `viewport/gizmos.rs`, `commands/preview_worker.rs`, `ui/command_palette.rs`, `ui/command_registry.rs`, `ui/theme.rs`)**: 3D-Vorschau-Lade-Pill & 3D-On-Canvas-Fehler-Callout außerhalb des `gizmo_spec`-`else`-Zweigs (jederzeit sichtbar bei aktiven Fillet-/Chamfer-/Shell-/Extrude-Vorschauen); On-Canvas-Inline-Editor mit einmaligem Fokus, Blur-Schließen, gesperrter Eingabeeinheit (MMGS/IPS), 4-stelliger Zoll-Formatierung & exakter Übernahme ohne nachträgliches Rasten; nicht-blockierender `AsyncPreviewWorker`-`Drop`, Erhalt von `rollback_count` & Fehler-Priorisierung vor Warnungen; vollständige Command-Palette-Ergebnisliste mit Auto-Scroll, Mausbewegungs-Gate, sauberem `Sketch2D`-Abschluss bei `Ctrl+K`-Wechsel & Umlaut-Normalisierung (`ä->ae`, `ö->oe`, `ü->ue`, `ß->ss`); korrigierte Theme-Textkontraste (`override_text_color` entfernt, `widgets.open` gestylt).
  - **Web CAD (`crates/hainbuch-web/web/index.html`)**: `try/catch`-geschützter `localStorage`-Zugriff; Entfernung des überschreibenden weißen `#viewport`-Verlaufs + dunkle/kontrastreiche `.solve-*`-Badges; klick-sichere Web-Command-Palette ohne DOM-Neuaufbau bei `mouseenter`, Auto-Scroll & globales `Escape`; atomarer Undo-Push erst nach erfolgreichem Repair-Commit und `try/finally`-geschützte Button-Entsperrung.
- **Verifikation (`val22`, `bench50`, Desktop- & Web-Regressionstests)**:
  - Neue Tests `val22_v19_0_1_verified_repair_provenance_global_fuel_and_deep_audit_hardening`, `bench50_v19_0_1_transactional_repair_provenance_and_reserved_fuel_end_to_end`, Umlaut-Command-Registry-Tests, transaktionale Provenance-/Dry-Run-Tests in Desktop & Web-CAD, eingebunden im CI-Release-Gate `.github/workflows/build-windows.yml`.

---

## [v19.0.0] - 2026-12-23

### Neu in v19.0.0 — UI/UX Excellence: Semantisches Light/Dark/High-Contrast-Designsystem, Einheitliche Command Registry & Globale `Ctrl+K` Command Palette (Desktop + Web), Asynchrone Abbrechbare 3D-Vorschau, On-Canvas Direct Editing 2.0 & 3D-Error-Recovery-Callout (unverändert 36 MCP-Tools)
- **P0 — Asynchrone, abbrechbare 3D-Feature-Vorschau ohne UI-Blockade (`crates/hainbuch-app/src/commands/preview_worker.rs`, `feature_cmd.rs`, `app.rs`)**:
  - Neuer wiederverwendbarer `AsyncPreviewWorker` mit `AtomicU64`-Latest-Wins-Koaleszierung, `CancellationToken`-Sofortabbruch (`< 1 µs`), persistentem warmem `RebuildCache` auf dem Hintergrund-Thread und sauberem `Drop`-Shutdown (0 geleakte Threads auch bei 100 schnellen Slider-Änderungen).
  - Nicht-blockierende 60-FPS-UI mit dezentem Live-Lade-Pill + `Abbrechen`-Button im 3D-Viewport.
- **P0 — Einheitliche `CommandRegistry` & globale `Ctrl+K` / `Cmd+K` Command Palette in Desktop & Web-CAD (`ui/command_registry.rs`, `ui/command_palette.rs`, `ui/ribbon.rs`, `hainbuch-web/web/index.html`)**:
  - 45+ zentrale CAD-Befehle (Features, Skizze, Blech, Auswerten, Ansichten, alle Engineering-Labs, Export, Undo/Redo, Themes, Einheiten/Sprache) mit Fuzzy- & DE/EN-Synonym-Suche, Shortcut-Anzeige, Favoriten (`[*]`), Zuletzt-verwendet-Verlauf und kontextabhängiger Aktivierung (`RibbonContext`), vollständig über bestehende Transaktions-/Undo-Pfade ausgeführt.
  - Identische globale `Ctrl+K`-Command-Palette + `Suche (Ctrl+K)`-Button im Web-CAD.
- **P1 — Semantisches Designsystem (`Light` / `Dark` / `High Contrast`) für Desktop & Web (`ui/theme.rs`, alle UI-Panels, 3D-Studio-Backdrop, `hainbuch-web/web/index.html`)**:
  - Zentrale `ThemeTokens` + `ThemeMode::{Light, Dark, HighContrast}` mit verifiziertem WCAG-2.1-AAA-Kontrast (`>= 10:1` Light/Dark, `>= 15:1` High Contrast), Live-Theme-Umschalter im Top-Menü und `Ctrl+K`, angepasstem 3D-Viewport- & Baugruppen-Studio-Gradient sowie 1:1 synchronisierten CSS-Custom-Properties (`data-theme="dark" | "high-contrast"`) im Web-CAD.
- **P1 — On-Canvas Direct Editing 2.0, 3D-Error-Recovery-Callout & DAG-Auswirkungsvorschau (`viewport/gizmos.rs`, `app.rs`, `ui/property_manager.rs`)**:
  - Klickbare Inline-Zahleneingabe direkt am 3D-Gizmo-Maßbadge (`Enter` übernimmt inkl. MMGS/IPS & deutschem Dezimalkomma `,`).
  - Direkte 3D-On-Canvas-Handles für **Fillet-Radius**, **Chamfer-Abstand**, **AsymmetricChamfer** und **Shell-Wandstärke** direkt an der gewählten Kante/Fläche.
  - 3D-On-Canvas-Fehler-Callout (`draw_viewport_error_callout`) mit Führungslinie direkt zur fehlerhaften Kante/Fläche (`entity_id`) und Ein-Klick-Reparatur via transaktionalem `DomainCommand::RepairFeatureGeometryFit`.
  - Transitive DAG-Auswirkungsvorschau (`ctrl.dag.affected_downstream(fid)`) im PropertyManager zeigt sofort alle betroffenen nachgelagerten Features.
- **Verifikation**:
  - Automatisierte UI/UX-Regressionstests für WCAG-AAA-Theme-Kontrast, Command-Registry-Fuzzy-/Synonym-Suche, Command-Palette-Favoriten/Verlauf, 100-Burst-Async-Preview-Koaleszierung & Abbruch, On-Canvas-Zahleneingabe, 3D-Ankerauflösung und Web-CAD-Theme-/Command-Palette-HTML.

---

## [v18.3.0] - 2026-12-23

### Neu in v18.3.0 — Certified Math Extremwert-Absicherung, Unclassed-Kernel-Fehlertrennung, Saturierendes Subtask-Fuel & Einheitliche Ein-Klick-Geometriereparatur in Desktop & Web-CAD (`val21`, `bench49`, unverändert 36 MCP-Tools)
- **P0 — `Ivl` Intervallarithmetik ohne falsche `WHOLE`-Ausweitung & strikte Auswärtsrundung (`crates/hainbuch-core/src/certified_math.rs`)**:
  - Nichtnegative Intervall-Additionen erhalten mathematisch beweisbar `lo >= 0.0` (kein `-5e-324`-Artefakt mehr bei Quadratsummen); ergänzt `Ivl::clamp_nonneg()`, `Ivl::sqrt_nonneg()` und strikt nach außen gerundetes `Ivl::ball(center, radius)` (sicher auch für Sub-ULP-Toleranzen), sodass `Ivl::distance3_certified` auf identischen Punkten ein enges endliches Intervall `[0.0, ~1e-162]` statt `Ivl::WHOLE` liefert.
- **P0 — Überlauffreie exakte `orient2d`-Prädikate bis `±f64::MAX` inkl. Subnormals (`crates/hainbuch-core/src/certified_math.rs`, `crates/hainbuch-sketch/src/exact.rs`)**:
  - Prüft alle `two_diff`-Zwischenwerte strikt auf Endlichkeit und schaltet bei Extremwert-Überlauf (z. B. `±1e308` / `±f64::MAX`) verlustfrei auf die algebraisch identische 6-Produkt-Integer-Limb-Summe der Originalkoordinaten um (`bx·cy - bx·ay - ax·cy - by·cx + by·ax + ay·cx`) — 100 % überlauffrei für alle endlichen `f64`-Werte und gegen eine unabhängige rationale BigInt-Referenz & Shewchuk-Grenzfälle verifiziert.
- **P1 — Präzise `GeometryFailureReport`-Klassifikation & Operator-Formatierung (`crates/hainbuch-core/src/failure.rs`)**:
  - `KernelErrorCode::OperationFailed` ohne nachgewiesenen `GeometryFit` wird jetzt ehrlich als `ErrorClass::Unclassed` statt pauschal als benutzerseitiges `Refusal` klassifiziert; alle 4 `(FitBound, inclusive)`-Operatoren (`<=`, `<`, `>=`, `>`) werden über `GeometryFit::operator_str()` / `format_bound_de()` konsistent formatiert, ergänzt um `GeometryFit::suggested_repair_value()`.
- **P1 — Überlauffreies atomar saturierendes Fuel & deterministische Subtask-Budgets (`crates/hainbuch-core/src/job.rs`)**:
  - Ersetzt `AtomicU64::fetch_add` durch atomares saturierendes `compare_exchange_weak` (kein Wrap-Around bei `u64::MAX` möglich) und ergänzt `JobContext::subtask_budget()` + `merge_subtask_fuel()` für thread-scheduling-unabhängige, deterministische Abbruchpunkte in parallelen Teilaufgaben.
- **UX — Einheitliche Ein-Klick-Geometriereparatur & 3D-Fehler-Hervorhebung in Desktop & Web-CAD (`document.rs`, `command_engine.rs`, `property_manager.rs`, `app.rs`, `hainbuch-web/web/index.html`)**:
  - Einheitliche Domänenlogik `PartDocument::apply_geometry_fit_repair()` & transaktionaler `DomainCommand::RepairFeatureGeometryFit`.
  - Desktop PropertyManager und Web-CAD zeigen strukturierte `GeometryFailureReport`-Karten inkl. Klassifikations-Badge, nachgewiesenem Grenzwert, Ein-Klick-Button **„Baubaren Wert übernehmen“** und direkter **3D-Viewport-Markierung der betroffenen Kante/Fläche (`entity_id`)**.
- **Verifikation (`val21`, `bench49` + Desktop/Web UI-Regressionstests)**:
  - Neue Tests `val21_v18_3_certified_math_extremes_unclassed_failures_saturating_fuel_and_unified_repair`, `bench49_v18_3_certified_math_unclassed_failures_saturating_fuel_and_repair_end_to_end`, `geometry_failure_one_click_repair_fixes_oversized_fillet_and_shell` (`hainbuch-app`) und `http_web_cad_surfaces_failure_report_and_repairs_via_command_engine` (`hainbuch-web`), verdrahtet im CI Release-Gate `.github/workflows/build-windows.yml`.

---

## [v18.2.0] - 2026-12-23

### Neu in v18.2.0 — Industrial Hardening: Workspace-Wide Zero-Panic Production Lint Gate, ISO 965-1 Thread Tolerances & DIN 103 Tr / UN / NPT, CAx-IF STEP Geometric Validation Properties, Typed `GeometryFailure`/`Fit`/`Remedy`, Exact `u128` Predicates & Outward-Rounded `Ivl` Certificates, Deterministic `JobContext` Fuel Budget, Analytical Mesh-to-B-Rep Reconstruction & Developability Audit (`val20` 7-Pillar Suite, `bench48`, unverändert 36 MCP-Tools)
- **P0 — Workspace-weite Zero-Panic-Produktionsgarantie über alle 6 Crates (`hainbuch-kernel`, `hainbuch-sketch`, `hainbuch-core`, `hainbuch-agent`, `hainbuch-app`, `hainbuch-web`)**:
  - Alle Produktions-`.unwrap()`, `.expect()` und `panic!()` über alle 6 Crates (223.000+ LOC) eliminiert und dauerhaft per `#![cfg_attr(not(test), deny(clippy::unwrap_used, clippy::expect_used, clippy::panic))]` auf Crate-Ebene abgesichert.
- **P0 — Normgerechte ISO-965-1:2013-Gewindetoleranz-Engine + DIN 103 Trapezgewinde (`Tr`), ASME `UNC`/`UNF` & `NPT` (`crates/hainbuch-core/src/threads.rs`, `crates/hainbuch-agent/src/session.rs`)**:
  - Berechnet exakte ISO-965-1-Tabellen 1–5 (`EI`/`es` Grundabmaße, `TD1`/`Td`/`TD2`/`Td2` mit ISO-3-R40-Rundung) für alle Klassen (`6g`, `6H`, `4h`, `5H`, `6e`, `4g6g`, etc.) inkl. exakter Flanken-/Außen-/Kerndurchmesser-Grenzmaße (`Iso965ThreadLimits`), DIN-336-Kernloch-Empfehlung und Paarungs-Spielprüfung (`check_iso965_thread_fit`) — direkt abrufbar über MCP `cad_measure(mode="iso965_thread")` (weiterhin exakt 36 MCP-Tools).
  - Ergänzt **DIN 103 Trapezgewinde (`Tr10x2`..`Tr60x9`)**, **ASME B1.1 `UNC`/`UNF`** und **ASME B1.20.1 `NPT`** im Standard-Lookup (`lookup_thread_spec`).
- **P0 — CAx-IF STEP Geometric Validation Properties für Import & Export (`crates/hainbuch-core/src/step_validation.rs`, `eval.rs`, `verify.rs`, `session.rs`)**:
  - Reiner Rust-ISO-10303-21-Parser & -Schreiber für CAx-IF `PROPERTY_DEFINITION('geometric validation property')` (`volume measure`, `surface area measure`, `wetted area measure`, `centre point`, inkl. Einheitenumrechnung m/cm/inch -> mm).
  - Prüft importierte STEP-Dateien (`FeatureKind::ImportedStep`) automatisch gegen OCCT-Volumen/Fläche/Schwerpunkt (`StepValidationStatus::{Verified, Discrepancy, NotPresent}`), bettet CAx-IF-Eigenschaften beim STEP-Export (`cad_export`, `verify_engineering_model`) ein und validiert den kompletten OCCT-Roundtrip.
- **P0 — Typisiertes `GeometryFailureReport` + `GeometryFit` + `GeometryRemedy` + Binary-Search-Sizing (`crates/hainbuch-core/src/failure.rs`, `eval.rs`, `hainbuch-kernel/src/lib.rs`)**:
  - Trennt geometrische Ablehnungen (`ErrorClass::Refusal`) sauber von Kernel-Defekten (`ErrorClass::Defect`) und Budget-Abbrüchen (`ErrorClass::ResourceLimit`).
  - Ergänzt `BrepSolid::find_max_chamfer_distance()` und `BrepSolid::find_max_shell_thickness()` neben `find_max_fillet_radius()` und liefert bei fehlgeschlagenem Fillet, Chamfer oder Shell direkt `GeometryFit { size, measure, bound: AtMost, inclusive: true }` + `GeometryRemedy::Resize` in `FeatureDiagnostic::failure_report`.
- **P1 — Exakte `u128`-Vorzeichenprädikate, nach außen gerundete Intervallarithmetik (`Ivl`), Toleranzwachstums-Zertifikate & deterministisches `Fuel`-Budget (`crates/hainbuch-core/src/certified_math.rs`, `crates/hainbuch-sketch/src/exact.rs`, `crates/hainbuch-core/src/job.rs`, `fem.rs`)**:
  - Rundungsfreie `u128`-Signifikanden-Arithmetik (`diff_products_sign`, `orient2d_exact`) resistent gegen Katastrophen-Auslöschung (verdrahtet in `hainbuch-sketch::count_branch_flips_vs`).
  - 1-ULP nach außen gerundete Intervallarithmetik (`Ivl`), `ToleranceGrowthReport` (`audit_brep_tolerance_growth` über `BrepSolid::max_local_tolerance_mm`) und `SurfaceApproximationCertificate`.
  - Deterministisches Arbeitsbudget `JobContext::with_fuel_limit` / `consume_fuel` (`JobError::OutOfFuel`) in FEM-PCG- und adaptiven Netzkonvergenz-Schleifen.
- **P1/P2 — Konservative analytische Mesh-zu-B-Rep-Rekonstruktion & Theorema-Egregium-Abwicklungsprüfung (`crates/hainbuch-core/src/mesh_fit.rs`)**:
  - `reconstruct_analytical_solid_from_mesh()` mit ursprungsverschobener Kahan-Volumenintegration, Wasserdichtigkeitsprüfung, zertifizierter Ebenen- & koaxialer Kreiszylinder-Erkennung (`ReconstructionKind::Analytic`, erzeugt glatte analytische OCCT-Zylinder/Bohrungen) sowie konservativem facettiertem Fallback (`ReconstructionKind::Faceted`).
  - `check_surface_developability()` beweist Gaußsche Krümmung $K = \kappa_1 \kappa_2 = 0$ per Intervallarithmetik (`DevelopabilityClass::{Developable, NotDevelopable}`) + exakte isometrische Kegelstumpf-Abwicklung (`unfold_conical_frustum`).
- **Verifikation (`val20` 7-Säulen-Suite + `bench48`)**:
  - Alle 7 neuen Regressionsbeweise in `crates/hainbuch-core/tests/independent_validation_lab.rs` (`val20_v18_2_zero_panic_iso965_caxif_fit_remedy_interval_fuel_and_meshfit`) und `bench48_v18_2_solidcore_inspired_industrial_hardening_end_to_end` in `engineering_benchmarks.rs` + verdrahtet im Release-Gate `.github/workflows/build-windows.yml`.

---

## [v18.1.0] - 2026-12-23

### Neu in v18.1.0 — Mathematical & Geometric Identity Hardening: Typed CMM `CovarianceResult`, SO(3)-Rotation-Invariant GLS Correlation Model, CMM Surface Coverage Scope, Boundary-Hausdorff C++ Healing Identity & Exact Global Kuhn-Munkres Bipartite Matcher (`val19` 9-Proof Suite, `bench47`, unverändert 36 MCP-Tools)
- **P0 — Typisiertes CMM-`CovarianceResult` ohne Null-Kovarianz bei ungültigen/leeren Messpunkten (`crates/hainbuch-core/src/metrology.rs`)**:
  - `compute_icp_registration_covariance()` gibt statt einer Null-Kovarianzmatrix (`[[0.0; 6]; 6]`, `max_point_u_reg_um: 0.0`) nun strikt das typisierte Enum `CovarianceResult::{Verified, RankDeficient, InsufficientData, NumericalFailure}` zurück. Leere, nicht-endliche oder ungültige Messpunkte liefern garantiert `CovarianceResult::InsufficientData` und niemals eine scheinbar perfekte Unsicherheit von `0,0 µm`.
- **P0 — Strenge C++-Healing-Flächenidentität mit Pflicht-Normalen/-Krümmung & Randgeometrie-Invarianten (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `occt_bridge.h`, `lib.rs`)**:
  - `check_healing_geom_prerequisites_cpp()` (auditierbar über `check_healing_geom_prerequisites()`) lehnt Flächenpaare mit fehlender Normale (`!has_normal_a || !has_normal_b`) oder fehlender Krümmung auf nicht-planaren Flächen strikt ab (kein stilles Überspringen mehr).
  - Verschärfte Healing-Toleranzen (`0,005..=0,20 mm` Schwerpunkt, `<= 2%` Fläche, `<= 1,62°` Normale `dot >= 0,9996`, `<= 5%` Krümmung) kombiniert mit echten Randgeometrie- & Topologie-Invarianten: exakte Wire-Anzahl (`wire_count`, unterscheidet z. B. 0 vs. 1 Innenbohrung), Randumfang (`perimeter_mm`), isoperimetrischer Quotient $4\pi A / P^2$ (trennt flächengleiches Quadrat vs. Kreis), Kurventyp-Histogramm (`curve_hist[4]`) und **bidirektionale Rand-Hausdorff-Distanz** (`bidirectional_boundary_hausdorff_mm`, erkennt verschobene Bohrungen und verdrehte Konturen).
- **P1 — Exakter globaler bipartiter Kuhn-Munkres-(Hungarian-)Matcher mit globaler Second-Best-Mehrdeutigkeitsprüfung (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `occt_bridge.h`, `lib.rs`)**:
  - Ersetzt die zeilenweise Gewinner-Auswahl in `match_healed_faces_strict()` durch zusammenhangskomponenten-zerlegte, exakte rechteckige Kuhn-Munkres-Zuordnung (`solve_hungarian_rect`, `solve_bipartite_global_with_ambiguity`, direkt testbar über `solve_bipartite_face_assignment()`).
  - Verifiziert für jede zugeordnete Kante die globale zweitbeste Gesamtlösung (Alternativkosten nach Sperrung dieser Kante): Unterschreitet die globale Kostenmarge das Akzeptanzband, wird die Zuordnung gezielt als `Ambiguous` verworfen statt still erzwungen.
- **P1 — $SO(3)$-rotationsinvariantes physikalisches GLS-Korrelationsmodell $\Sigma_\xi = (J^T C^{-1} J)^{-1}$ (`crates/hainbuch-core/src/metrology.rs`)**:
  - Ersetzt die achsenausgerichtete 3D-Zellrasterung und die 6 Hauptachsen-Normalenoktanten durch einen strikt positiv-definiten (SPD), exakt $SO(3)$-rotationsinvarianten Zwei-Komponenten-Raum+Orientierungs-Kernel $k(i,j) = 0{,}5\,e^{-\|n_i-n_j\|^2/(2\ell_n^2)} + 0{,}5\,e^{-\|p_i-p_j\|^2/(2\ell_p^2)-\|n_i-n_j\|^2/(2\ell_n^2)}$, empirische $SO(3)$-invariante Moran's-I-Korrelation $\rho_{\text{sys}}$, exakte Cholesky-GLS-Lösung für $N \le 192$ und $SO(3)$-invariante Farthest-Point-Medoid-Block-GLS für $N > 192$.
  - Exaktes $N_{\text{eff}} = \mathrm{tr}(M_{\text{GLS}})/\mathrm{tr}(H)$ verhindert den $1/\sqrt{N}$-Unsicherheitskollaps bei 105× korreliertem Oversampling und ist unter beliebigen 3D-Rotationen (z. B. 37° schräger Achse) vollständig invariant.
- **P1 — CMM-Oberflächenabdeckungs-Engine & expliziter Konformitätsbereich (`crates/hainbuch-core/src/metrology.rs`, `crates/hainbuch-app/src/workspaces/metrology.rs`)**:
  - Ergänzt `CmmInspectionReport` um `SurfaceCoverageReport` (`covered_area_fraction`, `max_uncovered_gap_mm`, `coverage_radius_mm`, `faces_probed_count`, `total_face_count`, `surface_coverage_sufficient`) und `CmmConformanceScope::{SurfaceConformant, MeasuredPointsOnly, NonConformant, NotVerified}` (durchgängig in JSON/MCP `cad_measure` und im Desktop-Messlabor angezeigt).
  - Sparsame Eckpunkt-Stichproben können niemals fälschlich Vollflächenkonformität behaupten, sondern werden explizit als `MeasuredPointsOnly` mit Warnhinweis und gemessener Abdeckung ausgewiesen.
- **Verifikation (`val19` 9-Beweis-Suite + `bench47`)**:
  - Alle 9 mathematischen und geometrischen Regressionsbeweise in `crates/hainbuch-core/tests/independent_validation_lab.rs` (`val19_v18_1_nine_mathematical_geometry_and_gls_regression_gates`) sowie `bench47_v18_1_hungarian_boundary_identity_so3_gls_and_surface_coverage` in `engineering_benchmarks.rs` + verdrahtet im Release-Gate `.github/workflows/build-windows.yml`.

---

## [v18.0.0] - 2026-12-23

### Neu in v18.0.0 — Kernel-to-Metrology Integrity Chain: Strict C++ Healing History, Scale-Aware Boolean Tolerance Policy, 3-State B-Rep Projection Certification, Parametric DAG Blocking & Selective Multi-Body Caching, 6×6 CMM Registration Covariance, Adaptive G2 Continuity & OCCT Mutex Profiling (`val18` 12-Gate Suite, `bench46`, unverändert 36 MCP-Tools)
- **P0 — C++ Healing History ohne erzwungene Flächenzuordnung (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `occt_bridge.h`, `lib.rs`)**:
  - Ersetzt den gierigen, unbegrenzten Fallback-Matcher in `heal_copy_recording_history()` durch den neuen strikten globalen 1:1-Matcher `match_healed_faces_strict()` (auch direkt auditierbar via `BrepSolid::audit_healing_face_match()`):
    - Harte Flächentyp-Gleichheit (`sg.stype == cg.stype`, kein `+50`-Soft-Penalty mehr).
    - Harte Akzeptanzgrenzen für Schwerpunktabstand (`clamp(0,5% * L_char, 0,01..=0,50) mm`), relative Flächenabweichung (`<= 5%`), Normalenausrichtung (`dot >= 0,995`) und mittlere Krümmung (`<= 15%`).
    - Zeilen- UND Spalten-Mehrdeutigkeitsprüfung: konkurrieren zwei nahezu identische Flächen innerhalb der Tie-Bandbreite, wird **keine** Fläche blind zugeordnet.
    - Nicht zugeordnete oder mehrdeutige Flächen werden explizit via `bridge_hist->Remove(...)` als entfernt/unaufgelöst markiert, sodass TNP niemals eine erfundene `Modified`-Identität erbt.
- **P0 — Skalen- & Feature-bewusste `GeometryTolerancePolicy` + Boolean-Recovery-Telemetrie (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `occt_bridge.h`, `lib.rs`)**:
  - Ersetzt feste Fuzzy-Toleranzen `{1e-5, 1e-4, 5e-4}` in `run_boolean_with_healing()` und `run_batch_boolean_with_healing()` durch `compute_geometry_tolerance_policy()` aus Modellmaßstab, kleinster Kantenlänge (`feature_cap = 0,25 * min_edge`), bestehenden B-Rep-Toleranzen und mikroskopischer Inter-Shape-Spalt-Prüfung (`min_gap_guard_mm`, schützt z. B. 0,2-µm-Spalte strikt mit `<= 0,05 µm` Fuzzy-Obergrenze).
  - Skalenbewusste Sliver-Volumengrenze in `finalize_boolean_result()` unterstützt nun auch valide Mikro-Komponenten (`0,05 mm` Baugröße) ohne falsche `E_ZERO_VOLUME`-Ablehnung.
  - Jede Boolean-Operation speichert ein `BooleanRecoveryReport` direkt am `ShapeHandle` (`BrepSolid::boolean_recovery_report()`), verdrahtet in `OperationQualityReport::boolean_recovery` und `cad_get_state`.
- **P0 — 3-Zustands-B-Rep-Projektionszertifizierung ohne `NaN -> 0,0`-Koerzierung (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `lib.rs`, `crates/hainbuch-core/src/metrology.rs`)**:
  - `project_points_to_brep_faces()` initialisiert `proj_residual_mm` mit `NaN` statt `0.0`, verifiziert Oberflächen-Residuen explizit und klassifiziert jeden Punkt über `BrepProjectionStatus::{Invalid, Unverified, Valid}` (`BrepPointProjection::classify_raw()`). Nicht-endliche Residuen oder Koordinaten setzen `valid = false`, `globally_certified = false` und `PointProjectionSource::Failed`.
- **P0 — Parametrische Engine blockiert zyklische DAG-Abhängigkeiten & ungültige Parameterbindungen (`crates/hainbuch-core/src/document.rs`, `eval.rs`, `evidence.rs`, `crates/hainbuch-agent/src/session.rs`)**:
  - Neue zentrale `PartDocument::prepare_eval_features()` erhebt fehlgeschlagene `apply_feature_field`-Bindungen, fehlende Ziel-Features und nicht-endliche Ausdrücke zu `Severity::Error` und blockiert zusammen mit `dag.detect_cycles()` alle betroffenen Features sowie deren transitive DAG-Nachfolger (`blocked_feature_ids`).
  - Die letzte gültige vorgelagerte Geometrie bleibt sichtbar, wird aber explizit als `geometry_stale = true` gekennzeichnet (`RebuildOutput::has_errors() == true`), sperrt Cache-Fast-Paths und blockiert das `EngineeringEvidenceGraph`-Release-Gate (`release_allowed = false`).
  - Behebt zugleich ein dadurch aufgedecktes Metadaten-Leck in `DomainCommand::DeleteFeature` (`command_engine.rs`): Löschen über die Unified Command Engine delegiert nun an `PartDocument::delete_feature_checked()`, sodass verwaiste `parameter_bindings`, TNP-Referenzen, `rollback_count` und `configurations` rückstandsfrei bereinigt werden.
- **P0 — Statistische 6×6-CMM-ICP-Registrierungskovarianz & punktindividuelle Unsicherheitsfortpflanzung (`crates/hainbuch-core/src/metrology.rs`)**:
  - Ersetzt das naive `2 * RMS / sqrt(N)` durch `compute_icp_registration_covariance()` mit voller 6×6-Kovarianzmatrix $\Sigma_\xi = (\sigma^2 / N_{\text{eff}}) H^+$, 2-stufiger Intraklassenkorrelations- & Raumcluster-Korrektur (`effective_sample_count` verhindert $1/\sqrt{N}$-Kollaps bei 10.000 korrelierten Punkten), voller 6-DOF-Pose-/3D-Kovarianz (`max_pose_u_reg_um`, `max_point_3d_u_reg_um` für schlecht beobachtbare Rotationen) sowie individueller Punkt-Unsicherheit $U_{\text{reg}}(p_i, k=2) = 2\sqrt{j_i^T \Sigma_\xi j_i}$ in `CmmPointDeviation::registration_uncertainty_um`.
- **P0 — CAM-Multi-Keepout-Fix für gestufte Flansche mit Zentralzapfen (`crates/hainbuch-core/src/cam.rs`)**:
  - Behebt den vom neuen `v17.9.0`-Multi-Keepout-Tri-Dexel-Verifizierer aufgedeckten realen CAM-Gouge-Bug auf `sample_hainbuch_flange()`: `pocket_floor` filtert gestufte Ringflächen mit hineinragendem Innenzapfen/Boss sowie kreisförmige Stufen mit `< 85%` Rechteck-Füllgrad sauber aus und schaltet auf kollisionsfreies Deckflächen-Clearing oberhalb `mp.bbox_max[1]` um (während echte hindernisfreie Rechtecktaschen weiterhin vollständig trochoidal bearbeitet und gegen Boden + 4 Wände geprüft werden).
- **P1 — Vollständige TNP-Geometrievalidierung, selektive DAG-Multi-Body-Cache-Invalidierung, adaptive G2-Stetigkeitsprüfung & OCCT-Mutex-Profiling (`tnp.rs`, `eval.rs`, `document.rs`, `occt_bridge.cpp`, `session.rs`, `hainbuch-web`)**:
  - `TnpRegistry::completeness_issues()` ergänzt die fehlenden `else`-Fehlerzweige und weist `NaN`/nicht-positive Flächeninhalte sowie Null-/nicht-endliche Normalen strikt zurück.
  - `RebuildCache` ergänzt selektive DAG-Zweig-Caches (`cached_ref_planes`, `cached_sketches`, `cached_branch_solids` inkl. Byte-Budget-Eviction und `RebuildOutput::selective_cache_hits`), sodass Bearbeitungen an Multi-Body-Zweig A den unabhängigen Zweig B selektiv wiederverwenden.
  - `audit_surface_continuity()` verfeinert Freiform-/NURBS-Kanten und Intervalle mit hohem Tangenten-/Krümmungsgradienten adaptiv (bis zu 2 Unterteilungsstufen + Endpunkt-Guards `0,02`/`0,98`; meldet `adaptive_refinements` & `total_samples_evaluated`).
  - `OcctScopedLock` misst nebenwirkungsfrei im Fast-Path alle `g_occt_kernel_mutex`-Akquisitionen, Konflikte und Wartezeiten (`occt_mutex_profile()`), live verdrahtet in MCP `cad_get_state` und Web `/api/health`.
- **Verifikation (`val18` 12-Gate V18 Regression Suite + `bench46`)**:
  - Alle 12 geforderten V18-Regressionsgates in `crates/hainbuch-core/tests/independent_validation_lab.rs` (`val18_v18_0_twelve_gate_kernel_dag_tnp_metrology_regression_suite`) sowie `bench46_v18_0_adaptive_g2_occt_mutex_cam_boss_and_boolean_policy` in `engineering_benchmarks.rs` + verdrahtet im Release-Gate `.github/workflows/build-windows.yml`.

---

## [v17.9.0] - 2026-12-23

### Neu in v17.9.0 — Certified PMI FaceSignature Defense, Precision TNP Completeness, True 3D FEM Probe Interpolation & 4-Grid Local Stress Verification + 10-Component Industrial CAD Reference Lab (`industrial_cad_lab`, `val17`, `bench45`, unverändert 36 MCP-Tools)
- **P0 — Schutz vor veralteten numerischen PMI-Flächen-IDs & vollständige `StepPmiExportReport`-Ausgabe (`crates/hainbuch-core/src/naming.rs`, `drawing.rs`, `document.rs`, `crates/hainbuch-agent/src/session.rs`, `crates/hainbuch-app/src/app.rs`, `ui/manager_tabs.rs`)**:
  - Erweitert `DatumTag` und `GdtCallout` um `target_face_signature: Option<FaceSignature>` (`FaceSignature::matches_live_face()` prüft Flächentyp, Innen-/Außenkrümmung, Normalenwinkel `< 5,7°`, Präzisions-Schwerpunktabstand `<= clamp(0,1% * L_char, 0,001..=0,25) mm`, relative Fläche `<= 5%` und Zylinderradius).
  - Neue `PartDocument::sync_pmi_bindings(&mut self, mesh, tnp_registry)` aktualisiert persistente `tnp_face_key`-Bindungen nach Rebuilds automatisch, hebt gültige numerische `target_face_id`s auf TNP + `FaceSignature` an und löscht veraltete numerische IDs sauber.
  - `export_step_ap242_with_pmi_verified()` unterscheidet explizit `StepPmiBindingSource::VerifiedFaceSignature` vs. `ExplicitFaceId`: nackte numerische Flächen-IDs ohne TNP-Schlüssel oder passende Geometriesignatur werden im strikten Modus (`strict_bindings = true`) abgelehnt; veraltete numerische Flächen-IDs mit abweichender `FaceSignature` werden selbst im Non-Strict-Modus abgelehnt (`Unbound`, nie an umnummerierte Fremdflächen gebunden).
  - `export_step_ap242_with_pmi()` liefert nun direkt `Result<StepPmiExportReport, String>` (kein stilles Verwerfen des Berichts mehr); der Desktop-Export in `app.rs` ruft `sync_pmi_bindings()` + `export_step_ap242_with_pmi_verified(..., Some(&self.ctrl.tnp_registry), false)` auf und zeigt gebundene/ungebundene PMI-Zahlen im Status-Toast an; auch `pmi_overlay.rs` eliminiert Round-Robin-Fallbacks und richtet 3D-PMI-Anker konsistent nach verifizierten/semantischen Bindungen aus (`drawing.rs` ergänzt zudem die fehlende Warnung bei `tnp_face_key.is_some() && tnp_registry.is_none()`).
- **P0 — Baugruppen-2D-Overlays & 3D-Mate-Picking bei aktivem `FloatingOriginFrame` (`> 1.000 mm`) (`crates/hainbuch-app/src/viewport/camera.rs`, `workspaces/assembly.rs`)**:
  - Projektion der Explosionslinien und des 3D-Mate-Pick-Markers `"A"` über `fo.project_world_f64(...)` sowie neues kamerarelatives `pick_assembly_face_ray_floating()` via `fo.screen_ray_rel(u, v)` — 100 % pixelgenaue Overlays und Ray-Picks selbst bei `100.000+ mm` Weltkoordinaten ohne `f32`-Auslöschungsjitter.
- **P1 — Reales `tnp_complete` für `Chamfer`/`Fillet`/`Shell`, atomarer BRepCheck-Boolean-Rollback, 5-Stützstellen-OCCT-G0/G1/G2-Stetigkeit & Multi-Keep-Out-CAM-Tri-Dexel (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `lib.rs`, `eval.rs`, `document.rs`, `cam_advanced.rs`, `cam.rs`)**:
  - `OperationQualityReport::set_tnp_complete()` synchronisiert `tnp_complete` und Warnungen nach `advance_tnp_after_feature()` für `Chamfer` (beseitigt falsches `false` / Falschwarnung), `Fillet`, `Shell` und `Boolean`; `apply_boolean_or_restore()` rollt nun auch bei `!q.topology_valid || !q.watertight` atomar zurück.
  - `BrepSolid::audit_surface_continuity()` wertet jede Innenkante jetzt an **5 Stützstellen** (`{0.1, 0.3, 0.5, 0.7, 0.9}`) statt nur am Mittelpunkt aus (Worst-Case über die gesamte Kante).
  - `TriDexelStock::simulate_toolpath_with_keepouts()` schützt in `OP2B`/`OP2C` neben dem Taschenboden auch alle **4 seitlichen Taschenwände** sowie erhöhte **Inneninseln/Zapfen** vor Gouging.
- **P1 — Strenge Präzisions-TNP-Vollständigkeitsprüfung (`crates/hainbuch-core/src/tnp.rs`, `document.rs`)**:
  - Fehlende `TnpGeometryFingerprint`-Einträge werden in `TnpRegistry::completeness_issues(face_count, Some(mesh))` nicht länger still übersprungen, sondern explizit als Verletzung gemeldet.
  - Verschärft die Schwerpunkttoleranz von `1 % * L_char + 0,01 mm` (`10,01 mm` bei 1 m) auf **`clamp(0,1 % * L_char, 0,001..=0,25) mm`** (max. `0,25 mm` selbst bei 1-m-Bauteilen) und ergänzt verbindliche Normalen- (`dot >= 0,995`) sowie relative Flächenprüfungen (`<= 5 %`).
- **P1 — Echte 3D-FEM-Volumen-Sondeninterpolation & 4-Netz-GCI-Verifikation lokaler Spannungssonden (`crates/hainbuch-core/src/fem.rs`)**:
  - Behebt einen gravierenden Messfehler bei 3D-Spannungssonden auf planaren Bauteilen: `run_adaptive_mesh_convergence()` wertet `probe_points_mm` nun direkt im gelösten 3D-FEM-Volumenfeld über neue **trilineare Hex8-Zelleninterpolation** (und 3D-Volumenknoten) aus statt auf den 8 groben Eck-Vertices des Anzeige-`RenderMesh` (keine Verfälschung mehr durch Eck-Singularitäten!).
  - Erweitert `DiscretizationEstimate` um `gci_probe_stress_fine_pct`, `fourth_grid_stress_relative_error_pct` und `fourth_grid_probe_stress_verified`: konfigurierte 3D-Spannungssonden müssen im 4. Netz zusätzlich strikt innerhalb ihres exakten 3-Netz-Richardson-GCI-Bands liegen und sich strikt dem extrapolierten Grenzwert annähern.
- **Konstruktive CAD-Reife — 10-Disziplinen Industrial Mechanical CAD Reference Laboratory (`crates/hainbuch-core/tests/industrial_cad_lab.rs`, `val17`, `bench45`)**:
  - 10 End-to-End-Maschinenbau-Referenzkomponenten (`ind01`–`ind10`): gestufte CNC-Spindelwelle + Wuchtgüte + zertifiziertes Strict-TNP-STEP-AP242-PMI, Flanschlagergehäuse über 3 Parameter-Resizes mit bijektivem TNP, importierter STEP-Ventilblock mit Direct Modelling (`MoveFace`/`DeleteFace`/`SplitFace`/`DeepHeal`), NURBS-`GuideLoft` + `BoundaryPatchG2` + variabler Verrundung mit OCCT-G1-Stetigkeitsaudit, DIN-6935-Blechgehäuse (Laschen, 180°-Umschlag, Z-Abkröpfung & Laser-DXF), 5-Varianten-Bauteilfamilie per CSV-Konfigurationstabelle, DIN-2605-KSS-Rohrleitung + $C^2$-3D-Schraubendruckfeder, Mehrkörper-Kinematik-Bewegungsstudie (Freigang & Kollisionserkennung), DIN/EN-Stahlbau-Schweißrahmen + Zuschnittliste sowie 4-Netz-FEM mit 3D-Spannungssonde + G2-Split-Stetigkeit; verdrahtet in `.github/workflows/build-windows.yml`.

---

## [v17.8.0] - 2026-12-23

### Neu in v17.8.0 — Verified STEP AP242 Semantic PMI Bindings, Strict 4-Grid FEM Displacement+Energy GCI Gate & Bijective Multi-Op TNP Completeness (`val16`, `bench44`, unverändert 36 MCP-Tools)
- **P0 — Verifizierte STEP-AP242-Semantic-PMI-Flächenbindungen ohne Round-Robin-Fallback (`crates/hainbuch-core/src/drawing.rs`, `crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `crates/hainbuch-kernel/src/lib.rs`, `crates/hainbuch-agent/src/session.rs`, `mcp.rs`, `crates/hainbuch-app/src/ui/manager_tabs.rs`, `viewport/pmi_overlay.rs`)**:
  - Erweitert `DatumTag` und `GdtCallout` um persistente optionale B-Rep-/TNP-Bindungen (`target_face_id: Option<u32>`, `tnp_face_key: Option<TnpFaceKey>` mit `#[serde(default)]` für 100 % Abwärtskompatibilität), durchgängig verdrahtet in `.hcad`, `DimXpert`, 3D-PMI-Overlay und MCP (`cad_drawing_annotate` / `cad_export`).
  - Entfernt das fehlerhafte Round-Robin-Mapping (`planar_ids[idx % len]`, `cyl_ids[idx % len]`, `fallback_fid`) aus dem STEP-AP242-Exporter vollständig und führt `export_step_ap242_with_pmi_verified(..., tnp_registry, strict_bindings) -> Result<StepPmiExportReport, String>` mit Provenienz (`StepPmiBindingSource::{ExplicitTnp, ExplicitFaceId, SemanticMatch, Unbound}`) ein: ungebundene oder flächeninkompatible Callouts werden im Strict-Modus mit Fehler abgelehnt und im Non-Strict-Modus ehrlich als `Unbound` markiert sowie von XCAF-PMI-Entitäten ausgeschlossen (inkl. `pmi_bindings` im `.pmi.json`-Sidecar).
  - Härtet die OCCT-C++-Brücke (`export_step_ap242_semantic_pmi_file`): verbietet `face_id == 0` (kein stiller Fallback auf Fläche #1) und validiert die `BRepAdaptor_Surface`-Flächenkompatibilität (`Flatness` erfordert `GeomAbs_Plane`; `Circularity`/`Cylindricity`/`Concentricity`/`CircularRunout` verbieten `GeomAbs_Plane`).
- **P1 — Strenges 4-Netz-FEM-Verifikationsgate für Verschiebung UND Dehnungsenergie im exakten GCI-Band (`crates/hainbuch-core/src/fem.rs`)**:
  - Erweitert `DiscretizationEstimate` um `fourth_grid_energy_relative_error_pct: Option<f64>` und verschärft `compute_richardson_gci()`: das unabhängige 4. Netz muss ab sofort **sowohl** bei der Verschiebung **als auch** bei der Dehnungsenergie **strikt innerhalb** des exakten 3-Netz-Richardson-GCI-Bands liegen, sich strikt der extrapolierten Grenze annähern (kein `||`-Bypass, kein künstlicher `1,5-%`-Floor, keine Stagnations-Akzeptanz) und auf den 3 feinsten Netzen monoton bleiben.
- **P0/P1 — Bijektive & geometrische TNP-Vollständigkeitsprüfung + Fix für Multi-Op-Lochkreis-TNP-Kollisionen (`crates/hainbuch-core/src/tnp.rs`, `eval.rs`, `document.rs`)**:
  - Führt `TnpRegistry::verify_completeness(face_count, mesh)` & `completeness_issues()` ein (prüft exakte Bijektion auf `1..=face_count`, Eindeutigkeit der `TnpFaceKey`s, Ausschluss von `TnpRole::Unknown`, Rückwärtsindex-Symmetrie sowie Live-Mesh-Flächentyp und Schwerpunkt-Übereinstimmung) und ersetzt alle alten `face_id_to_key.len() >= face_count`-Zählprüfungen.
  - Behebt den dabei direkt am `Hainbuch_Spannflansch_DN110` aufgedeckten P0-Bug in `TnpRegistry::propagate_operation()`: mehrstufige Features mit identischer `feature_id` (wie `CircularHolePattern` mit 6 Bohrungen, `LinearPattern`, Multi-Profil-Extrusionen) vergeben nun strikt eindeutige `local_index`-Slots pro Instanz statt alle 6 Bohrungen auf denselben `TnpFaceKey` zu kollidieren.
  - Refresht `face_fingerprints` direkt auf `mesh_arc_opt` vor dem finalen `verify_completeness()`-Audit (auch im Zero-Copy-Pfad `rebuild_shared_mesh()`).
- **Verifikations- & Release-Gates**: Neue unabhängige Validierung **`val16_v17_8_strict_step_pmi_4grid_energy_gci_and_bijective_tnp`** und Release-Benchmark **`bench44_v17_8_pmi_fem_4grid_and_tnp_integrity`** (in `.github/workflows/build-windows.yml` verdrahtet).

---

## [v17.7.1] - 2026-12-22

### Neu in v17.7.1 — Hardening & End-to-End Wiring Polish (Warm Command Baseline, Active TNP 3.0 Evaluator, End-to-End GPU Floating-Origin, CAM Tri-Dexel & Stage-3 Workholding — unverändert 36 MCP-Tools)
- **P1 — GUI Latin-1-Fix (`crates/hainbuch-app/src/workspaces/sketch_2d.rs`)**: Ersetzt die im Standard-`egui`-Font fehlende `⚠`-Glyphe (`U+26A0`) in den Branch-Flip-Warnhinweisen durch reines ASCII `[!]`.
- **P1 — Command Engine Warm-Cache-Baseline (`crates/hainbuch-core/src/document.rs`, `command_engine.rs`)**: Neue `PartDocument::cached_error_count()` liest vor `auto_rollback_on_error`-Kommandos den Fehler-Baseline-Stand direkt in `O(1)` (`~10 µs`) aus dem warmen `RebuildCache` statt bei jeder Bearbeitung einen kompletten Cold-Rebuild anzustoßen.
- **P1 — Strenger Sketch-Homotopie-Abbruch (`crates/hainbuch-sketch/src/lib.rs`)**: `solve_component_homotopy()` bricht sauber mit `None` ab, wenn selbst die minimale Schrittweite `dt <= 1/64` nicht konvergiert, statt den unkonvergierten Zustand entlang der Homotopie weiterzuschreiben.
- **P1 — Aktive TNP-3.0-Fingerabdrücke im Feature-Evaluator & reale Qualitäts-Telemetrie (`crates/hainbuch-core/src/eval.rs`, `document.rs`)**: Verdrahtet `resolve_face_with_full_fingerprint_hint()` / `resolve_face_with_fingerprint_hint()` direkt in `resolve_faces_for_feature`, `resolve_planar_face_frame_for_feature` und `MidplaneBetweenFaces` (streng Fail-Closed auf `Missing` und symmetrischen Splits); erweitert `OperationQualityReport` auf `BooleanFuse`/`BooleanCut` und `Chamfer` (inkl. atomarem Rollback) mit real berechneter `tnp_complete`-Abdeckung statt hartkodiertem `true`.
- **P1 — End-to-End verdrahteter GPU-`FloatingOriginFrame` & `f64`-Kameraziel (`camera.rs`, `renderer.rs`, `workspaces/assembly.rs`)**: `OrbitCamera` hält volle `f64`-Zielpräzision (`set_target_f64()` / `target_f64()`); `build_culled_lod_assembly_batches()` verschiebt Instanz-Matrizen, Frustum-Culling, LOD-Boxen und Kanten-Meshes in `f64` vor `f32`-Upload und übergibt `fo.view_proj_rel` / `fo.eye_rel` direkt an den wgpu-Renderpass (`CadViewportCallback`).
- **P1 — CAM-2.0-Tri-Dexel & Stage-3-Workholding-Konfiguration (`cam.rs`, `workholding.rs`)**: Stellt die Ecken-Restmaterialbearbeitung (`OP2C`) auf mehrstufige axiale Z-Zustellungen (`<= 0,85 × t_fin.flute_length_mm`, verhindert reale Schaftkollisionen bei tiefen Taschen) um, simuliert Schrupp- (`t_rough`) und Restmaterial-Züge (`t_fin`) getrennt mit dem jeweiligen realen Werkzeug-Hüllkörper sequenziell auf demselben `TriDexelStock` gegen die reale Fertigteil-Keep-Out-Zone; Stage-3-Workholding leitet `segment_mass_kg`, `segment_cg_radius_mm` und `clamping_length_mm` direkt über `infer_clamping_config_from_part(&doc, &build)` aus dem gebauten Stage-3-B-Rep ab.

---

## [v17.7.0] - 2026-12-22

### Neu in v17.7.0 — Geometry & Numerical Excellence: Exakte lokale Baugruppen-FHG, begrenzter Work-Stealing-Pool, Fail-Closed-TNP-Kanten, striktes 4-Netz-FEM-Gate, Hybrid-Sparse-QR-Skizzierer, OCCT-G0/G1/G2-Flächenstetigkeit & Zero-Copy-Mesh-Share (`val15`, `bench43`, `qlab06`, unverändert 36 MCP-Tools)
- **P0 — Exakte lokale Baugruppen-FHG (`rem > 64`) & begrenzter Work-Stealing-Worker-Pool (`crates/hainbuch-core/src/assembly.rs`, `assembly_tests.rs`, `hainbuch-app/src/workspaces/assembly.rs`)**:
  - Behebt das False-`FullyConstrained`-Risiko bei großen gekoppelten Nullräumen (`rem > 64`, z. B. schwimmende gekoppelte Paare `x_A - x_B = 0`): `SparseGivensQr::movable_coordinates()` propagiert freie Spalten rückwärts in `O(nnz(R))` durch die obere Dreiecksmatrix `R`, erhöht das exakte Nullraum-Limit auf `64` FHG und markiert bewegliche gekoppelte Komponenten bei `rem > 64` ehrlich als `ComponentDofStatus::Unverified` (durchgängig in der Desktop-Baugruppen-FHG-Tabelle).
  - Ersetzt unbegrenztes Thread-Spawning pro Cluster durch einen begrenzten **Work-Stealing-Worker-Pool** (`<= 16` Threads, `worker_threads_used` in `AssemblyKinematicsSummary`), der 1.000 verknüpfte Komponenten um **27 % schneller** löst (`3,09 ms` P50 statt `4,22 ms`).
- **P0 — Fail-Closed-TNP-Kantenschutz & 1.000× skaleninvariante dimensionslose TNP-3.0-Fingerabdrücke (`crates/hainbuch-core/src/tnp.rs`)**:
  - Schließt das Kanten-Hijacking in `resolve_edge_with_policy()`: Wurde keine der beiden angrenzenden Flächen gespalten und der exakte Schlüssel inkl. `intersection_index` existiert nicht mehr, liefert der Resolver zwingend `TnpResolutionOutcome::Missing` statt auf eine überlebende Geschwisterkante zurückzufallen.
  - Führt `TnpEdgeFingerprint`, `edge_fingerprints`, `characteristic_length_mm`, `resolve_face_with_full_fingerprint_hint()` und `resolve_edge_with_fingerprint_hint()` mit vollständig dimensionslosen 5-Faktor-Scores (`d / L_char`, relative Fläche `|A1 - A2| / max(A1, A2)`, `adjacency_hash`, Normalen-/Tangentenwinkel, Kurven-/Flächentyp) ein — 1.000× skaleninvariant vom 2-mm-Mikroteil bis zum 2.000-mm-Maschinenbett.
- **P0 — Striktes 4-Netz-FEM-Verifikationsgate & explizite `FemVerificationLevel`-Hierarchie (`crates/hainbuch-core/src/fem.rs`)**:
  - Führt `FemVerificationLevel::{Unverified, NumericalConvergence, ThreeGridVerified, FourGridVerified, IndependentlyValidated}` auf `AdaptiveConvergenceReport` und `require_4grid_verification: bool` auf `AdaptiveConvergenceConfig` ein.
  - Ein fehlgeschlagener unabhängiger 4-Netz-Check (`fourth_grid_verified == Some(false)`) blockiert `ConvergenceVerdict::Converged` ab sofort **bedingungslos** (auch wenn `require_4grid_verification == false`); bei `require_4grid_verification == true` sind >= 4 Netze mit bestandenem 4-Netz-Check zwingend erforderlich.
- **P0 — Original-bezogene Sketch-`ExploreAlternatives`-Prüfung & Hybrid-Konditionierung mit orthogonalem Sparse-Givens-QR (`crates/hainbuch-sketch/src/lib.rs`, `tests.rs`)**:
  - `Sketch2D::count_branch_flips_vs()` bewertet in `BranchPolicy::ExploreAlternatives` jede Alternativlösung strikt relativ zur **unveränderten Original-Skizze** (nie gegen den künstlich gespiegelten Startwert).
  - Ein Pivot-Spread-Konditionsgate (`max_diag / min_pivot > 1e10`) in `solve_damped_sparse_ldlt` schaltet bei schlecht konditionierten großen Skizzen (`nc > 80`) automatisch auf einen neuen orthogonalen **Row-Sparse-Givens-QR-Löser (`solve_damped_sparse_qr`)** direkt auf `[J; sqrt(lambda) I]` um — ohne `J^T J`-Konditionsquadrierung ($\kappa(J)^2$) und ohne dichte Matrixallokation.
- **P1 — Analytische OCCT-G0/G1/G2-Flächenstetigkeit, lokale B-Rep-Toleranzen, wasserdichter Boolean-Rollback & echtes Zero-Copy-`rebuild_shared_mesh` (`occt_bridge.cpp`, `hainbuch-kernel`, `eval.rs`, `document.rs`, `qlab06`, `val15`, `bench43`)**:
  - `BrepSolid::audit_surface_continuity()` (`SurfaceContinuityReport`) wertet per OCCT `BRepLProp_SLProps` & `BRep_Tool::Tolerance` an jeder Innenkante Diederwinkel (`G0`), Tangentenfehler (`G1`), mittlere & Gaußsche Krümmungssprünge (`G2`), 3D-Kanten-Spalt sowie maximale Vertex-/Edge-/Face-Toleranzen aus.
  - `apply_boolean_or_restore()` prüft zusätzlich `mp.num_solids > 0 && mp.num_faces > 0` mit atomarem Rollback bei offenen Schalen; `PartDocument::rebuild_shared_mesh()` + `RebuildOutput::shared_mesh()` liefern warme Cache-2.0-Meshes als `Arc<RenderMesh>` in **`7,0 µs` P50** ohne OCCT- oder Vertex-Buffer-Klon!
  - Erweitert das CAD Quality Lab (`qlab06`) um einen geschlossenen 4-Gelenk-Kinematik-Loop (exakt 1 FHG), differenziellen Sparse-LDLT-vs.-Dense-Pose-Abgleich (`< 1e-6 mm`) und einen optionalen `#[ignore]`-1.000-Schritte-Fuzz-Harness (`qlab_nightly_`).
- **Gemessene `--release`-Benchmarks (Apple M1 Max, macOS 26.4 arm64, `--test-threads=1`):**
  - **Zero-Copy `rebuild_shared_mesh` Warm-Hit (`O(1)` `Arc`-Share):** **`P50 = 0,0070 ms` (`7,0 µs`)** | `P95 = 0,0085 ms` | `P99 = 0,0266 ms`
  - **1.000-Teile verknüpfte 3D-Baugruppe (begrenzter Work-Stealing-Pool):** **`P50 = 3,09 ms`** (**27 % schneller als v17.6!**) | `P95 = 3,51 ms` | `P99 = 3,51 ms`
  - **1.000-Constraint gekoppelte 2D-Skizze (`BranchPolicy::Preserve`):** **`P50 = 2,43 ms`** | `P95 = 2,65 ms` | `P99 = 2,65 ms`
  - **1.000-Box-3D-BVH-Broad-Phase (2.700 exakte Paare):** **`P50 = 0,243 ms`** | `P95 = 0,378 ms` | `P99 = 0,382 ms`
  - **Warm-Cache-2.0-`rebuild_incremental`:** **`P50 = 0,839 ms`** | `P95 = 1,079 ms` | `P99 = 1,115 ms`; Trailing-Non-Solid-Fast-Path: **`P50 = 1,563 ms`**; OS-RSS-Delta: **`+5,44 MiB`**.

---

## [v17.6.0] - 2026-12-22

### Neu in v17.6.0 — Core Hardening, Sparse Assembly & Sketch Solvers, Unified BranchPolicy, Cache 2.0, Geometry Quality Engine, TNP 3.0, FEM 6-DOF Moment & 4-Grid Verification, GPU Floating-Origin & Automated CAD Quality Lab (`val14`, `bench42`, `cad_quality_lab`, unverändert 36 MCP-Tools)
- **P0 — Sparse 6-DOF Baugruppen-Kinematiklöser & Hierarchische 3D-AABB-BVH-Broad-Phase (`crates/hainbuch-core/src/assembly.rs`, `assembly_tests.rs`)**:
  - Ersetzt die globale dichte Finite-Differenzen-Jacobi und $O(N^3)$-Nullraum-Allokation durch Connected-Component-DSU-Clustering mit paralleler Cluster-Auswertung (`std::thread::scope` ab `>= 4` Clustern, deterministisch nach `mate_index` sortiert), adaptiver charakteristischer Länge `l_char_mm` pro Cluster, lokaler 2-Körper-Block-Sparse-Jacobi (`<= 12` Nicht-Nullen/Zeile), RCM-umsortiertem Sparse-`LDL^T` (`n_vars > 24`, mit iterativer Nachverbesserung) und inkrementeller Row-Sparse-Givens-QR (`n_vars > 120`, 0 dichte $N\times N$-Matrizen!).
  - Neue `AssemblyDocument::solve_kinematics_summary()`-API und hierarchische 3D-AABB-BVH-Broad-Phase (`query_assembly_broadphase_pairs`, aktiv in `solve_and_build` ab `n_built > 32`) mit 100 % Parität gegenüber $O(N^2)$-Brute-Force.
- **P0 — Einheitliche Sketch-`BranchPolicy` & 1.000-Constraint-Sparse-Skizzenlöser (`crates/hainbuch-sketch/src/lib.rs`, `hainbuch-agent`, `hainbuch-web`, `hainbuch-app`)**:
  - Führt `BranchPolicy::{Preserve, AllowExplicitFlip, ExploreAlternatives}` und `Sketch2D::solve_with_policy()` ein und leitet `solve_transactional()` nun standardmäßig über `BranchPolicy::Preserve` (schließt die V17.5-Lücke, bei der `solve_transactional()` Zweig-Umkehrungen noch zuließ).
  - Ergänzt RCM-umsortiertes Sparse-`LDL^T` (`solve_damped_sparse_ldlt`) und inkrementelle Row-Sparse-Givens-QR (`matrix_rank_sparse_qr`) für große gekoppelte Skizzenkomponenten (`nc > 80`) — 1.000 gekoppelte Constraints lösen in **`2,28 ms` P50**.
  - Verdrahtet `branch_policy` durchgängig in MCP `cad_edit_sketch` (unverändert 36 Tools), Web `POST /api/sketch/solve` & `POST /api/sketch/op` sowie Desktop-2D-Skizzierer (Toolbar-Toggle `Zweig erhalten` / `Spiegeln erlauben` + Branch-Flip-Warnanzeige).
- **P0 — Geometry Quality Engine, Max-Fillet-Binärsuche & Atomarer Rollback (`crates/hainbuch-kernel/src/lib.rs`, `crates/hainbuch-core/src/eval.rs`)**:
  - Neue `OperationQualityReport`-Telemetrie (`topology_valid`, `watertight`, `volume_before/after/delta`, `sliver_face_count`, `short_edge_count`, `self_intersection_risk`, `tnp_complete`) auf `BrepSolid::audit_operation_quality()` und `RebuildOutput::last_operation_quality`.
  - Binäre Radius-Suche `BrepSolid::find_max_fillet_radius()` schlägt bei fehlgeschlagenen Verrundungen direkt in der Feature-Diagnose den maximal geometrisch möglichen Radius vor; `Shell` prüft Wandstärken `>= 0,49 × min_span` vor OCCT gegen garantierte Selbstüberschneidung und führt bei ungültiger Topologie/Booleans einen atomaren Rollback ohne Körperkorruption durch.
- **P0 — Cache 2.0 (`Arc<RenderMesh>`, Byte-Budget-Eviction, Trailing-Non-Solid-Fast-Path) & DAG-Zykluserkennung (`eval.rs`, `dag.rs`, `document.rs`, `command_engine.rs`)**:
  - `CachedFinalArtifacts` teilt das gerenderte Mesh zero-copy per `Arc<RenderMesh>` (`RebuildOutput::mesh_arc`), überspringt bei reinen Trailing-Non-Solid-Änderungen (`RefPlane`, `RefAxis`, `RefPoint`, ungenutzte `Sketch`) jegliche OCCT-Re-Tessellation, verwaltet Cache-Speicher über `set_max_memory_bytes()` / `estimated_memory_bytes()` / `eviction_count()` mit Prefix-Eviction und prüft zyklische Feature-Abhängigkeiten über `DependencyGraph::detect_cycles()` & `affected_downstream()`.
- **P0 — TNP 3.0 Multifaktor-Fingerabdrücke, FEM 6-DOF-Momentengleichgewicht & Unabhängige 4-Netz-Richardson-Prüfung (`tnp.rs`, `fem.rs`, `val14`)**:
  - `TnpRegistry` erfasst TNP-3.0-Geometriefingerabdrücke (`surface_kind`, `adjacency_hash`, `area_mm2`, `centroid_mm`, `normal`) ohne Zusatz-Tessellation und unterstützt `resolve_face_with_fingerprint_hint()` für eindeutiges Multi-Split-Tie-Breaking bei striktem Fail-Closed (`Missing`) auf gelöschten Schlüsseln.
  - Alle drei statischen FEM-Löser (`Tet4`, `Tet10`, `VoxelHex8`) prüfen nun zusätzlich zum 3D-Kräftegleichgewicht das vollständige **3D-Momentengleichgewicht** (`reaction_moment_n_mm`, `moment_equilibrium_error_rel <= 5 %`) um den Netzschwerpunkt; `DiscretizationEstimate` ergänzt die nicht-zirkuläre **unabhängige 4-Netz-Prüfung** (`fourth_grid_verified`, `fourth_grid_relative_error_pct`).
- **P0 — Windows-CI-Bugfix in der Wandstärken-Engine & GPU-Floating-Origin-Präzision (`wall_thickness.rs`, `camera.rs`, `renderer.rs`)**:
  - Schließt den Windows-OCCT-7.8-Testfehler in `typed_units_guard_band_and_coupled_scenario_propagate_temperature_and_rpm`: hebt den Gegenwand-Strahlkegel auf industriestandardmäßige 60° (`dot(dir, n_hit) > 0.50`, lehnt scharfe 79°-Nutkanten sauber ab) und erweitert den Stage-2-B-Rep-Gegenbeweis um exakte lokale `project_points_to_faces` + 8-Punkt-`BRepClass3d_SolidClassifier`-Normalenstrahl-Verifikation für angrenzende Verrundungs-/Fasenflächen.
  - Kamera-relativer `FloatingOriginFrame` subtrahiert ab `> 1.000 mm` Zielabstand in `f64` vor `f32`-Matrixupload (verifiziert `< 1 µm` relative Genauigkeit bei `100.000 mm` Weltkoordinaten).
- **Automatisiertes 5-Säulen-CAD-Quality-Laboratory & Gemessene `--release`-Benchmarks (`cad_quality_lab.rs`, `val14`, `bench42`, Apple M1 Max, macOS 26.4 arm64, `--test-threads=1`):**
  - Warm-Cache-2.0-Rebuild: **`P50 = 0,746 ms`** | `P95 = 0,817 ms` | `P99 = 0,894 ms`
  - Trailing-Non-Solid-Fast-Path (`Arc<RenderMesh>` zero-copy): **`P50 = 1,400 ms`** | `P95 = 1,452 ms` | `P99 = 1,474 ms`
  - 1.000-Constraint gekoppelte 2D-Skizze (`BranchPolicy::Preserve`): **`P50 = 2,28 ms`** | `P95 = 2,67 ms` | `P99 = 2,67 ms`
  - 1.000-Teile verknüpfte 3D-Baugruppe (236 Cluster, 764 Mates, 354-DOF-Kette): **`P50 = 4,22 ms`** | `P95 = 4,44 ms` | `P99 = 4,44 ms`
  - 1.000-Box-3D-BVH-Broad-Phase (2.700 exakte Paare): **`P50 = 0,225 ms`** | `P95 = 0,268 ms` | `P99 = 0,386 ms`
  - 5× sequenzieller STEP-Roundtrip (`sample_hainbuch_flange`): **`< 1e-4` Volumen-/Flächen-/Trägheitsdrift**, **`< 1e-3 mm` Schwerpunkt-Drift**; 1.000-Mutationen-Parametrik-/TNP-Stress: **0 Paniks, 0 TNP-Hijacks**; OS-RSS `17,9 -> 70,4 MiB`.

---

## [v17.5.0] - 2026-12-22

### Neu in v17.5.0 — Hardened Verification Gates, Homotopy Branch Stability, 1,000-Part Assembly & Warm-Cache Speedups, 100-Step Stress Corpus & Measured Release Benchmarks (`val13`, `bench41`, unverändert 36 MCP-Tools)
- **P0 & P1 — Alle 5 verifizierten V17.4-Audit-Befunde geschlossen (`fem.rs`, `wall_thickness.rs`, `engineering.rs`, `eval.rs`)**:
  - **FEM 3-Netz-Richardson-Pflicht, enge GCI-Grenzen & schlanke Voxel-Zellgröße (`fem.rs`):** `AdaptiveConvergenceConfig` erzwingt standardmäßig `require_3grid_richardson = true` (niemals mehr `ConvergenceVerdict::Converged` nach nur 2 Netzen oder bei `discretization_estimate == None`), ersetzt die alte 10-%-GCI-Untergrenze durch konfigurierbare Grenzen `max_gci_disp_pct` / `max_gci_energy_pct` (Default `max(2 × target, 0.5 %)`, inkl. MCP-Verdrahtung in `cad_run_fem`), schließt `GciConvergenceStatus::InsufficientRefinement` aus `Converged` aus und korrigiert `characteristic_h_mm` für schlanke `VoxelHex8`-Netze auf das exakte geometrische Zellmittel $(h_x h_y h_z)^{1/3}$ aus `compute_adaptive_hex8_grid()`.
  - **Wandstärken-Stage-2-Gegenbeweis-Schutz (`wall_thickness.rs`):** `analyze_wall_thickness_with_brep()` überschreibt ein Stage-1-`Fail` niemals mehr still durch ein Stage-2-`Pass`/`NotVerified`, es sei denn, jeder dünne Stage-1-Hotspot wird durch exakte OCCT-B-Rep-Flächendistanz (`measure_faces_distance >= min_allowed_mm + uncertainty_mm`) mathematisch widerlegt.
  - **Kryptografische Herstellerdaten-Integrität (`engineering.rs`):** `ManufacturerSpecBinding::validate_integrity()` prüft `spec_sha256` nun kryptografisch gegen `compute_canonical_spec_sha256()` (erkennt manipulierte `max_rpm`, `max_axial_draw_force_n`, `max_clamping_force_n` oder Revisionen selbst bei formal gültigem 64-Zeichen-Hex-Hash).
  - **TNP-Fail-Closed für Mittelebenen (`eval.rs`):** `RefPlaneDef::MidplaneBetweenFaces` bricht bei gelöschter TNP-Flächenreferenz (`Missing`) in aktiver TNP-Historie hart mit `DiagCode::MissingReference` ab, statt per globalem `FaceSignature`-Fallback eine unbeteiligte parallele Ebene zu kapern.
- **2D-Skizzierer Lösungszweig-Stabilität via Residual-Homotopie (`hainbuch-sketch/src/lib.rs`, `tests.rs`):**
  - Verfolgt topologische Eckenorientierungen, nicht-winkelgetriebene Liniensegmente und Tangenten-Halbebenen (`BranchInvariants`) und führt bei erkanntem Lösungszweig-Sprung oder Nicht-Konvergenz eine adaptive Residual-Homotopie $H(x, t) = r(x) - (1 - t)\,r(x_0) = 0$ mit exakter AD-Jacobi-Matrix $J(x)$ aus.
  - Ergänzt `branch_flips_detected` & `branch_preserved` auf `SolveReport` (inkl. MCP `cad_edit_sketch`) sowie `Sketch2D::solve_preserving_branch()` (transaktionaler Rollback bei erzwungener Spiegelung/Inversion).
- **Baugruppen-Härtung & 1.000-Teile-Kinematik-/Cache-Optimierung (`assembly.rs`, `document.rs`, `eval.rs`, `workspaces/assembly.rs`, `session.rs`):**
  - Neue strukturierte Baugruppen-Diagnosen `missing_components`, `material_warnings` und `has_blocking_errors()` über `solve_and_build`, `solve_and_build_lightweight`, `build_lightweight`, MCP `cad_assembly_run` und die Desktop-Baugruppen-Toolbar (fehlende externe STEP-Dateien und fehlende STEP-Materialangaben gehen nie mehr still verloren; unbekanntes `workpiece_material` im MCP wird explizit abgelehnt).
  - **Performance- & Speicher-Durchbrüche (aufgedeckt durch reale Benchmarks):**
    - Dekopplung unverküpfter freier Komponenten in `solve_flattened_kinematics` eliminiert $O(N^2)$-Nullraum-Allokationen (1.000-Teile-Baugruppe: **+267 MiB → +0,91 MiB OS-RSS-Delta**, **2.572 ms → 69,1 ms**!).
    - Terminales `CachedFinalArtifacts`-Caching in `RebuildCache` (gekeyt über `(chain_hash, linear_deflection)`) eliminiert redundante OCCT-Re-Tessellation und `BRepCheck_Analyzer`-Läufe bei unverändertem Warm-Rebuild (**698 ms → 0,73 ms** — **954× schneller**!).
- **Geometrie-/TNP-Stresskorpus & Reproduzierbare Release-Benchmarks (`tnp_edit_sequences`, `geometry_regression_corpus`, `property_step_and_perf`, `bvh.rs`, `val13`, `bench41`):**
  - Neue Stresstests: `tnp_seq8` (Midplane Fail-Closed), `tnp_seq9` (100 deterministische verkettete Parametrik-Mutationen mit `RebuildCache`-Parität), `corpus07` (tangentiale Zylinder-Booleans, koplanare Stufentaschen & dünnwandige 2,2-mm-Verrundungen), `val13` und `bench41` (inkl. CI-`release-gate` + Upgrade auf `macos-15`).
  - **Reproduzierbare gemessene `--release`-Benchmarks (Apple M1 Max, macOS 26.4 arm64):**
    - Flansch Cold-Rebuild: `1.150 ms` | Warm-`RebuildCache`: **`0,73 ms`**
    - TOPlus-Spannfutterkörper Voll-Rebuild + Tessellation (10 Flächen, 1.656 Dreiecke): **`65,2 ms`**
    - 1.000-Instanzen-Baugruppe (`DIN 912 M8×25`, `unique_mesh_keys = 1`): **`69,1 ms`**, **`+0,91 MiB` OS-RSS-Delta** (`76,9 MiB` Gesamt-RSS, `0,05 MiB` OCCT-Cache)
    - 3D-BVH-Picking (29.844 Dreiecke): BVH-Bau **`2,46 ms`**, 1.000 Strahlen **`0,13 ms`** (**`0,13 µs/Strahl`**)
    - CMM-BVH (1.000 Messpunkte): **`0,81 ms`** (**`0,8 µs/Punkt`**)
    - 2D-Skizzierer (151 Elemente / 150 Constraints): **`5,68 ms`** (`Residuum = 4,62e-13`, 4 Iterationen)
    - CLI-Start (`hainbuch-cli --version`): `693 ms` kalt / **`69,9 ms` warm Median** (`new sample_flange`: `1.632 ms`, `inspect`: `1.890 ms`).

---

## [v17.4.0] - 2026-12-22

### Neu in v17.4.0 — Full End-to-End Wiring, CAM 2.0 Integration, Deep Numerical Bug-Sweep & Dead-Code Cleanup (`val12`, `bench40`, unverändert 36 MCP-Tools)
- **P0 & P1 — Tiefen-Bug-Sweep in Physik-, Numerik- & Geometrie-Kernen (`fem.rs`, `rotordynamics.rs`, `clamping.rs`, `metrology.rs`, `openfoam.rs`, `wall_thickness.rs`, `tolerance_scan.rs`, `engineering.rs`, `evidence.rs`, `workholding.rs`, `cache.rs`, `eval.rs`)**:
  - **FEM Richardson/GCI (`fem.rs`):** Behebt die algebraische Tautologie im asymptotischen Verhältnis (Prüfung nun gegen die formale Elementordnung `formal_p` mit `0.5*formal_p <= p_obs <= 1.5*formal_p` und `0.75 <= AR <= 1.25`, bevor `Fs` von `3.0` auf `1.25` gesenkt wird), behandelt `e23 ≈ 0` bei `e12 != 0` sauber als `OrderUnresolved`, prüft Endlichkeit von `s1..s3` und blockiert `ConvergenceVerdict::Converged` bei stagnierender/nicht-asymptotischer Lösung oder überhöhtem GCI.
  - **Rotordynamik (`rotordynamics.rs`):** Skaliert die Sturm-Endpunkt-Störung streng intervallproportional (`1e-11 * (b - a)` statt `.max(1.0)`), bereinigt den kubischen Degenerationspfad & bewahrt doppelte Wurzeln in der gekoppelten Quartik (Multiplizität `1 -> 2`), und ersetzt den einheitenabhängigen quadratischen Degenerationstest durch den dimensionslosen Test `4|ac| <= 1e-12 b^2` (kompakte Rotoren wie Ø32×40 lösen nun vollständig).
  - **Spannkraft, Evidence Graph & Workholding (`clamping.rs`, `engineering.rs`, `evidence.rs`, `workholding.rs`):** Bindet `eval_point.safe` bei `friction_uncertainty_pct > 0` an `conservative_grip_safety_factor` und verhindert `Pass` bei `has_valid_window == false`; validiert `min_workpiece_od_mm` / `max_workpiece_od_mm` unabhängig (fängt einseitiges `NaN`), prüft statische 0-rpm-Spitzenspannkräfte gegen `max_clamping_force_n`, nutzt `infer_clamping_config_from_part` deckungsgleich in `EngineeringEvidenceGraph` (`NODE_GEOMETRY -> NODE_CLAMPING`), und propagiert `manufacturer_spec` sowie `friction_uncertainty_pct < 80%` durch `WorkholdingRequirements`.
  - **Metrologie & CMM (`metrology.rs`):** Wertet Kegel-Konzentrizität an beiden axialen Endpunkten `[s_min, s_max]` aus, meldet `GdtSymbol::Angularity` ohne expliziten TED-Nennwinkel ehrlich als `NotVerified`, normiert `point_to_plane_step` mit `1/N` (N-unabhängige LM-Dämpfung), nutzt glatte Vertex-/Zylinder-Normalen im `RenderMesh`-BVH (verhindert falsche Rang-6-Inflation auf Zylindern) und prüft ungedämpfte LM-Schrittnormen gegen scheinbare Stagnations-Konvergenz.
  - **OpenFOAM, Wandstärke, Toleranzscan, Cache & Eval (`openfoam.rs`, `wall_thickness.rs`, `tolerance_scan.rs`, `cache.rs`, `eval.rs`):** Setzt `saw_end_marker` in gemeinsamen `Allrun`-Logs pro `Time =`-Zeile zurück und vergiftet `NaN`/`Inf` in `Final residual =`; übernimmt Stage-2-Wandstärken-`Fail` auch bei großen Feinnetzen; bereinigt nicht-endliche Schnittkräfte/Drehzahlen im 360°-Ensemble; ergänzt amortisiertes O(1)-Pruning für `evicted_live_refs` im Cache; ersetzt `.unwrap()`-Paniks bei Mesh-Auflösung und nutzt `coplanar_split_plane_frame` für `MidplaneBetweenFaces` ohne ungeprüften `FaceSignature`-Fallback bei `AmbiguousSplit`.
- **CAM 2.0 End-to-End Integration (`cam.rs`, `cam_advanced.rs`, `workspaces/cam.rs`, MCP & CLI):**
  - Verdrahtet `cam_advanced.rs` vollständig in `generate_cam_program`: verpflichtende NC-Syntaxprüfung (`verify_nc_program_syntax` -> `nc_syntax_verified_blocks` / `nc_syntax_errors`), 5-Achs-Kinematik- & Pol-Singularitätsprüfung (`validate_5axis_kinematics` -> `kinematics_5axis`) sowie optionales `enable_adaptive_trochoidal` (Trochoidal-Taschenfräsen + Ecken-Restmaterial + volumetrische `TriDexelStock`-Verifikation).
- **Vollständige UI-, Web-, CLI- & MCP-Verdrahtung aller V17.1–V17.4-Engines (exakt 36 MCP-Tools):**
  - **Desktop (`hainbuch-app`):** Behebt den P0-TNP-Bug beim Skizzenebenen-Wechsel (`apply_sketch_plane_change` nutzt nun `rebind_feature_topo_refs_pre_fid`), verdrahtet `CmmUncertaintyConfig` & 6-DOF-Scorecard + Campbell-Dämpfung/Anisotropie/Sturm-Status im `MetrologyLab`, `ValidationPolicy` + `ManufacturerSpecBinding` + inkrementelles Refresh + Pareto-Finalistentabelle im `OptimizeLab`, `DiscretizationEstimate`-Asymptotik im `FemLab`, `bore_roughness_um` + strenge Validierung + `ConservationStatus` im `OpenFoamLab`, Hersteller-Limit & konservative Sicherheiten im `CalculixLab`, `ConflictAnalysis` im `Sketch2D`, TNP-Reparatur-Fehlerfeedback im `PropertyManager`, Live-RAM/OCCT-Badge in der `StatusBar` und CAM-2.0-Anzeigen im `CamWorkspace`.
  - **MCP & CLI (`hainbuch-agent`):** Ergänzt `digital_twin_release`, `physical_validations` & `hmac_key_id`/`hmac_secret_env` in `cad_verify_engineering`, repariert `probe_uncertainty_um`-Default (`2.0`) + `uncertainty_config` in `cad_measure`, dokumentiert alle Campbell-/Monte-Carlo-/Kalibrierungs-/Rauheits-Parameter, liefert `memory_telemetry` in `cad_get_state`, `tnp_key` + `split_ancestry` in `cad_inspect_topology`, `conflict_analysis` in `cad_edit_sketch`, und verdrahtet entsprechende Flags in `hainbuch-cli`.
  - **Web CAD & CI (`hainbuch-web`, `.github/workflows/`):** Schaltet `POST /api/fem/run` auf `run_fem_analysis_with_tnp`, ergänzt `memory_telemetry` in `/api/health`, ruft `POST /api/command` direkt aus `web/index.html` auf, stellt macOS-Jobs auf `macos-14` um, ergänzt `bench40_` im `release-gate` und verhindert, dass GitHub-macOS-Runner-Ausfälle verifizierte Windows- + Linux-Releases blockieren.
- **Dead-Code-Bereinigung & neue Regressionstests (`val12`, `bench40`, MCP-v17.4-Test):**
  - Entfernt verifizierten 0-Referenz-Dead-Code über 5 Crates (inkl. ungenutzter `thiserror`-Abhängigkeit in `hainbuch-sketch`) sowie überflüssige `#[allow(dead_code)]`-Attribute bei 0 Clippy-Warnungen unter `-D warnings -D dead_code`.

---

## [v17.3.0] - 2026-12-22

### Neu in v17.3.0 — Computational Integrity, Geometry Reliability & Certified Exactness (Alle 15 V17.3 Deep-Audit-Gates, `val11`, `bench39`, unverändert 36 MCP-Tools)
- **P0 — TNP Persistente Split-Identitäten, Abstammungs-DAG & Koplanare Skizzenebenen (`crates/hainbuch-core/src/tnp.rs`, `crates/hainbuch-core/src/eval.rs`)**:
  - Trennt persistente Teilflächen-Identität sauber von Eltern-Abstammung (`TnpSplitLink` / `split_ancestry`): bei jeder realen Flächenaufteilung (`>= 2` Nachfolger) erhält jedes Split-Kind einen strikt eindeutigen, von `0` verschiedenen `split_index >= 1`, sodass mehrstufige sequenzielle Splits (`tnp_seq5`) kollisionsfrei und eindeutig unter `ExactOne` auflösen, während gelöschte Kinder niemals Geschwisterflächen kapern.
  - `resolve_faces_for_feature` fällt bei TNP-`AmbiguousSplit` niemals mehr still auf globale `FaceSignature`-Suche über den Gesamtkörper zurück (verhindert Sprünge auf Nutböden wie in `tnp_seq2`); `SketchOnFace` und `RefPlaneDef::ParallelToFace` lösen streng koplanare Split-Nachfolger über `coplanar_split_plane_frame` verlustfrei auf der gemeinsamen Trägerebene auf und lehnen nicht-koplanare Splits ehrlich als `AmbiguousReference` ab.
- **P0 & P1 — Exakte CMM-Projektion ohne stillen Mesh-Fallback, Globale B-Rep-Distanzzertifizierung & 6-DOF-Registrierungsbeobachtbarkeit (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `crates/hainbuch-core/src/metrology.rs`)**:
  - Jede CMM-Abweichung trägt explizite Herkunft (`PointProjectionSource::{ExactBRep, RenderMesh, MeshFallback, Failed}`), projektiertes Oberflächenresiduum und Zertifizierungsstatus (`globally_certified`).
  - Im strikten B-Rep-Modus (`inspect_cmm_point_cloud_on_brep`) erfolgt niemals ein stiller Rückfall auf das Dreiecksnetz: fehlgeschlagene oder unzertifizierte Projektionen setzen `reference_geometry = "BRepProjectionIncomplete"` und erzwingen `MetrologyStatus::NotVerified` (`passed = false`).
  - C++ `project_points_to_brep_faces` ergänzt die BVH-Kandidatensuche (12 Flächen) um einen globalen exakten OCCT-AABB-Untergrenzen-Zertifizierungslauf (`BRepBndLib::AddOptimal`) über alle B-Rep-Flächen — kleine Bohrungen, enge Spalte und Verrundungen werden auch bei falschen BVH-Startkandidaten mathematisch garantiert gefunden.
  - Neue 6×6-Jacobi-Eigenwertanalyse (`analyze_icp_registration_observability`) der längennormierten Point-to-Plane-Jacobi-Matrix $H = \frac{1}{N} J^T J$ weist exakten Rang (`observable_dof`), Konditionszahl (`registration_condition_number`) und unbeobachtbare Bewegungsrichtungen aus (z. B. offener Zylinder Rang 4, geschlossener Zylinder Rang 5 -> `RankDeficient` / `NotVerified`); erweiterte LM-Dämpfungsleiter und plattformunabhängige 6-DOF-B-Rep-Verifikation in `val08` & `bench33`.
- **P1 — Vollständiges ISO-14253-1 / GUM-CMM-Unsicherheitsbudget (`crates/hainbuch-core/src/metrology.rs`)**:
  - Neues `CmmUncertaintyBudget` + `CmmUncertaintyConfig` (`inspect_cmm_point_cloud_on_brep_with_budget`): kombiniert Taster-MPE (`U_probe`), Ausrichtungs-/Datum-/ICP-Unsicherheit (`U_reg`), thermische Längenausdehnungs-Unsicherheit (`U_therm = alpha * L * U_T`) sowie Referenzgeometrie-Unsicherheit (`U_geom` aus OCCT-Residuum bzw. Sehnenfehler) zu `combined_expanded_uncertainty_um` für die verbindliche ISO-14253-1-Konformitätsentscheidung.
- **P0 — Keine künstlich ergänzten 4-DOF-Eigenfrequenzen & Sturm-Vollständigkeitsbeweis (`crates/hainbuch-core/src/rotordynamics.rs`)**:
  - Entfernt die stille Duplikation/Auffüllung fehlender Eigenwerte (`solve_coupled_4dof_freqs -> Result<[f64; 4], String>` mit Polynom-Residuums- und Vieta-Summenprüfung).
  - Neuer algebraischer Vollständigkeitsnachweis nach dem **Satz von Sturm** (`sturm_distinct_real_root_count`) für die gekoppelte kritische Drehzahlsuche (`resonance_search_complete`, `resonance_search_method`, `resonance_residual_max_hz`): jeder fehlgeschlagene Nachweis oder ungematchte Ast blockiert `PASS` und liefert `CampbellStatus::NotVerified`.
- **P0 & P1 — Evidence Graph: Vollständige Artifact-Hashes, schlüsselpflichtige HMAC-Prüfung, unveränderliche Prüfhistorie & Revisionsgebundene Herstellerspezifikation (`crates/hainbuch-core/src/evidence.rs`, `crates/hainbuch-core/src/engineering.rs`)**:
  - Neues `artifact_manifest: BTreeMap<String, ArtifactManifestEntry>` bindet die kanonischen SHA-256-Hashes aller vollständigen Berechnungsartefakte (`self.artifacts`) direkt in `graph_certificate_sha256` und `verify_certificate_integrity()`.
  - `policy.require_signed_certificate == true` ohne übergebenen `hmac_key` wird strikt mit `SIGNATURE_KEY_MISSING` blockiert (`release_allowed == false`).
  - Append-only, hash-verkettete physische Prüfhistorie (`physical_validation_history`, `sequence`, `prev_record_sha256`) bleibt über inkrementelle Refreshes erhalten, erkennt Kettenmanipulation (`PHYSICAL_HISTORY_TAMPERED`) und blockiert widersprüchliches PASS-nach-FAIL auf identischer unveränderter Eingabe-Revision (`PHYSICAL_TEST_CONFLICT`).
  - Neues `ManufacturerSpecBinding` (`product_code`, `product_revision`, `datasheet_ref`, `spec_sha256`, `max_rpm`, `max_axial_draw_force_n`, `max_clamping_force_n`, Werkstück-AD-Bereich) sowie `ValidationPolicy::digital_twin_release()` versiegeln Herstellerdatenblätter kryptografisch in `EngineeringEvidenceGraph` und invalidieren abhängige Knoten automatisch bei Revisionswechsel.
- **P1 — FEM Nicht-uniforme Konvergenzklassifikation, Richardson-Residuum, Stagnations-Trennung & räumliche Netzgröße (`crates/hainbuch-core/src/fem.rs`)**:
  - Ersetzt die für ungleiche Gitterverfeinerungsverhältnisse fehlerhafte Bedingung `|e23| >= |e12|` durch das mathematisch exakte nicht-uniforme Monotoniekriterium $|e_{12}| / |e_{23}| > \ln(r_{12}) / \ln(r_{23})$ (verifiziert gegen $f(h) = 1 + h$ bei $h = [2.0, 1.8, 0.8]$).
  - `solve_richardson_order_nonuniform` liefert bei nicht eingeklammerter Nullstelle oder Residuum `> 1e-6` streng `None` (`GciConvergenceStatus::OrderUnresolved`, niemals künstliches `p = 25.0`).
  - Drei identische 3-Netz-Ergebnisse werden ehrlich als `GciConvergenceStatus::StationaryUnverified` (`asymptotic_range_verified = false`, `monotonic_convergence = false`) statt als `AsymptoticMonotonic` ausgewiesen; `AdaptiveConvergenceStep::characteristic_h_mm` liefert räumliche Verfeinerungsverhältnisse (`refinement_ratio_source`).
- **P1 — Reale native OCCT-Speichermessung, Live-OS-RSS & externes `Arc`-Pinning-Tracking (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `crates/hainbuch-core/src/cache.rs`)**:
  - `BrepSolid::native_memory_bytes()` durchläuft reale OCCT-Flächen, NURBS-/Bézier-Kontrollpunkte & Knotenvektoren, 2D-PCurves und eingebettete `Poly_Triangulation`-Puffer; `process_resident_memory_bytes()` misst den echten OS-RSS (macOS Mach `task_info`, Linux `/proc/self/status`, Windows `K32GetProcessMemoryInfo`); `CacheStats` weist `native_occt_bytes`, `process_rss_bytes`, `evicted_pinned_count` und `evicted_pinned_bytes` (via `Weak`-Tracker für extern gehaltene `Arc`-Klone) aus.
- **P1 — Unabhängige analytische Referenztests & 15-Gate-Suite (`independent_validation_lab::val08/val11`, `tnp_edit_sequences`, `bench39`, CI-`release-gate`)**:
  - Alle 15 V17.3-Gates dauerhaft gegen handberechnete analytische Referenzen verifiziert und ins verbindliche CI-`release-gate` aufgenommen.

---

## [v17.2.0] - 2026-12-22

### Neu in v17.2.0 — Exact B-Rep Metrology, Numerical Integrity Deep Audit & 6-Crate Bug-Hunt Hardening (`FIX-01`–`FIX-12`, `bench37`, `bench38`, unverändert 36 MCP-Tools)
- **FEM Richardson-GCI, PCG-Robustheit, Gleichgewichtsprüfung & Budgets (`crates/hainbuch-core/src/fem.rs`, `fem_direct.rs`, `fem_physics.rs`, `job.rs`)**:
  - Löst die exakte nicht-uniforme Richardson-Fixpunktgleichung getrennt für Verschiebung und Dehnungsenergie ohne künstliches 100-%-Cap, klassifiziert `MonotonicAsymptotic` / `Oscillatory` / `Divergent`, prüft Vorab-DOF- und Speicherbudgets (inkl. Modal- & Multiphysik-Solver), repariert den PCG-True-Residual-Restart und lehnt degenerierte/invertierte Elemente sowie Gleichgewichtsfehler `> 5 %` strikt als `NotConverged` ab.
- **Exakte B-Rep-CMM-Projektion, ISO-5459-Datum-A/B, Direkte Jacobi-SVD & ICP-Status (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `crates/hainbuch-core/src/metrology.rs`, `wall_thickness.rs`)**:
  - BVH-Kandidatensuche mit exakter OCCT-B-Rep-Flächenprojektion (`ReferenceGeometry = ExactBRep`) und `BRepClass3d_SolidClassifier`-Vorzeichen an Kanten/Ecken; vollständiger 3D-Zylinderachsen-Fit für Datum B inkl. Orthogonalitätsprüfung zu Ebene A und Ausweis verbleibender rotatorischer Freiheitsgrade; direkte 3×3-Jacobi-SVD im Kabsch-Solver (ohne $H^T H$-Konditionsquadrierung); verbindlicher `RegistrationStatus` (`Converged`, `RankDeficient`, `Stagnated`, `IterationLimit`, `InvalidCorrespondences`, `NumericalFailure`) — ohne gültige Registrierung niemals `PASS`; echte Koaxialitätsauswertung über die tatsächlichen Zylinder-Endpunkte `[s_min, s_max]` sowie korrekte Auto-Datum-Prüfung (`datum_axis_face_id_out`).
- **Auto-Auswuchten 3-Ring-Wandstärken-Guard & Außenflansch-Radien (`crates/hainbuch-core/src/optimizer.rs`)**:
  - Erweitert den 3D-Ligament-Guard auf 3 radiale Ringe (`[r_hole, r_hole + 0.5*wall_margin, r_hole + wall_margin]` × 12 Azimute), verhindert das Überspringen schmaler Spindel-/KSS-Bohrungen (z. B. M10-Lochkreis am TOPlus mini 65), erweitert die Suchradien auf den massiven Außenflansch (`0.81..0.88 * r_outer`), zieht `shift1 + shift2` vom 2-Ebenen-Tiefenbudget ab und sichert alle Optimierer-Snapshots transaktional vor Dokumentmutationen.
- **Spannkraft-Beulprüfung, Evidence-Graph-Härtung & TNP-Split-Geschwister (`clamping.rs`, `workholding.rs`, `evidence.rs`, `engineering.rs`, `tnp.rs`)**:
  - Integriert elastisches Dünnwand-Ringbeulen (`p_cr`) in `crush_safety_factor` und `max_allowable_radial_crush_n`; verhindert falsche `[0..0] rpm`-Fenster bei statischem Grip-Fehler; hasht `axial_cutting_force_n` & `cone_half_angle_deg`, bindet `NODE_CLAMPING_LOADS` an `NODE_MONTE_CARLO`, prüft HMAC-Signaturen kryptografisch (`evaluate_release_with_key`), normalisiert/validiert physische Unsicherheitseinheiten und liefert in TNP bei `split_index == 0` sämtliche Split-Nachfolger für Flächen und Kanten.
- **Cache-Diagnosen, OpenFOAM/CalculiX, Sketch-MUS, Command Engine, Baugruppen & Desktop-App (`cache.rs`, `disk_cache.rs`, `openfoam.rs`, `tolerance_scan.rs`, `assembly.rs`, `command_engine.rs`, `sheet_metal.rs`, `cam.rs`, `drawing.rs`, `hainbuch-sketch`, `hainbuch-agent`, `hainbuch-app`, `examples/hainbuch_toplus_mini_65_*.hcasm`)**:
  - Bewahrt Rebuild-Diagnosen im In-Memory- & Disk-Cache (Schema v3), härtet OpenFOAM-Log-Parsing gegen NaN/Non-Orthogonal-Corrector-Schritte und fehlende Kontinuität, expandiert NSETs im CalculiX-Validator für `*EQUATION`/`*BOUNDARY`-Konflikte, behebt Sketch-MUS `NumericalFailure`/Entity-Invalidität, ermöglicht Multi-Error-Recovery im Command-Engine, korrigiert DFM-90°-Verrundungserkennung (`CylCluster`), repariert alle 3 TOPlus-mini-65-`.hcasm`-Baugruppen (Übernahme der ignorierten Schatten-`"part"`-Blöcke in `source.EmbeddedPart` + 11,1-mm-Gummi-Mates mit 0 Kollisionen und `< 1 µm` Mate-Residuum), und härtet Worker-Panic-Propagation (`WorkerAborted`) sowie atomares `fsync`-Autosave (`.tmp`/`.prev`).
  - Dauerhaft abgesichert durch `bench37_deep_refinement_12_regression_gates` und `bench38_deep_proactive_bug_hunt_regression_gates` (inkl. Aufnahme ins CI-`release-gate`, alle 680 Workspace-Release-Tests inkl. `geometry_regression_corpus` 100 % grün).

---

## [v17.1.0] - 2026-12-22

### Neu in v17.1.0 — Numerical Integrity & Engineering Correctness (`FIX-01` bis `FIX-12`, `bench35`, unverändert 36 MCP-Tools)
- **FIX-01 & FIX-09 — Spannkraft-Kalibrierung mit physikalischer Re-Evaluation & Parameter-Unsicherheit (`crates/hainbuch-core/src/clamping.rs`, MCP `cad_tolerance_scan`)**:
  - Bewertet die zurückgegebene `calibrated_config` nach jeder Regression zwingend durch das reale physikalische Modell `analyze_clamping_system()` an jeder Messdrehzahl neu — RMS-Fehler, Maximalabweichung und `r_squared: Option<f64>` (bei konstanten Messreihen ehrlich `None` statt `1.0`) spiegeln stets das tatsächliche physikalische Modell wider.
  - Explizite Klassifikation `CalibrationStatus::{Full, Partial, InsufficientData, PhysicallyInvalid}` + `accepted: bool`: Einzelpunktmessungen liefern `Partial`, steigende Kraftkurven (`K_cf < 0`) oder Reibwerte jenseits physikalischer Grenzen `[0, 1.2]` liefern `PhysicallyInvalid` (`accepted == false`), und ab 3 Messpunkten werden die 1-Sigma-Parameterunsicherheiten `mu_uncertainty` & `k_cf_uncertainty` analytisch propagiert (verifiziert gegen unabhängige, handberechnete DIN-6386-Referenzdaten).
- **FIX-02 — Strikte CFD-Massenbilanzprüfung ohne False-PASS bei fehlenden Daten (`crates/hainbuch-core/src/openfoam.rs`, OpenFOAM-Lab UI)**:
  - Neuer Status `ConservationStatus::{Verified, Violated, Missing, Invalid}` sowie `OpenFoamConvergenceStatus::NotVerified`: parst sowohl lokale (`sum local`) als auch kumulative (`cumulative`) OpenFOAM-Kontinuitätsfehler. Fehlende Kontinuitätsdaten liefern streng `ConservationStatus::Missing` / `NotVerified` (`converged == false`, `continuity_ok == false`), und hohe lokale Fehler trotz kompensierter kumulativer Summe werden als `Violated` abgefangen.
- **FIX-05 & FIX-08 — Vollständig gekoppelte anisotrope 4-DOF-Rotordynamik & explizite Resonanz-Singularität (`crates/hainbuch-core/src/rotordynamics.rs`)**:
  - Ersetzt die getrennte Zwei-Rotor-Näherung durch die exakte gekoppelte 4-DOF-Charakteristik $\det(K - \omega^2 M + i\omega\Omega G) = 0$ (dimensionskonsistent skaliertes Rolle-Quartik-Verfahren für Eigenfrequenzen und gekoppelte kritische Drehzahlen) sowie die exakte komplexe 4-DOF-Frequenzantwort $[K - \Omega^2 M + i\Omega(C + \Omega G)]\hat q = F_{\text{unb}}$ mit elliptischer Haupt-/Nebenachse (`synchronous_orbit_amplitude_um: Option<f64>`, `synchronous_orbit_minor_um`, `synchronous_orbit_backward_whirl`).
  - Ungedämpfte exakte Resonanzen werden über `orbit_singular_resonance = true` & `synchronous_orbit_amplitude_um = None` explizit als singulär gemeldet (keine künstliche Nenner-Klemmung `max(1e-6)` mehr).
- **FIX-03, FIX-04 & FIX-12 — Getrennte physische Nachweise, vollständige Zertifikats-Hashes, HMAC-SHA256-Signatur & einheitliche Freigabepolicy (`crates/hainbuch-core/src/evidence.rs`, `drawing.rs`, MCP `cad_verify_engineering`)**:
  - Unveränderliches `solver_verdict` und separates `PhysicalValidationRecord` pro Evidenzknoten: ein positiver Prüfbericht überschreibt niemals einen zugrunde liegenden `SolverError` oder `Fail`.
  - Vollständiger kanonischer Zertifikatspayload (`key_metrics`, `assumptions`, `uncertainty`, `solver_verdict`, `physical_validation`, `limiting_factors`, `documented_limitations`) plus kryptografische RFC-2104-HMAC-SHA256-Signierung (`sign_certificate_hmac` / `verify_certificate_signature`) und einheitlicher Freigabe-Auswerter `evaluate_release(&policy) -> ReleaseDecision`.
- **FIX-07 — Typisierte Skizzen-Konfliktdiagnose (`crates/hainbuch-sketch/src/lib.rs`)**:
  - Neuer Rückgabetyp `ConflictAnalysis::{Consistent, VerifiedMinimalCore, SuspectedConflict, BudgetExceeded, NumericalFailure}` (`Sketch2D::analyze_conflicts` & `analyze_conflicts_with_budget`): trennt numerische Nichtkonvergenz (`NotConverged` -> `SuspectedConflict`) und erschöpfte Probe-Budgets (`BudgetExceeded`) strikt von mathematisch bewiesenen minimalen Konfliktkernen (`VerifiedMinimalCore`).
- **FIX-06 & FIX-10 — 4-Eckpunkt-Worst-Case am finalen B-Rep-Modell & echte 4-Ziel-Pareto-Front (`crates/hainbuch-core/src/workholding.rs`)**:
  - Prüft in Stage 2 UND erneut am finalen Stage-3-B-Rep-Modell alle 4 physikalischen Störecken (`+10 K` Spindelspitze & `-15 K` KSS-Abkühlung × `-5 %` Zugkraftabfall & `+5 %` Druckspitze inkl. Erkennung negativer Temperaturkritikalität bei Aluminium-in-Stahl) und berechnet die echte nicht-dominierte 4-Ziel-Pareto-Front (`is_pareto_optimal`, `pareto_frontier_ids`).
- **FIX-11 — Transaktionale Warm-Cache-Isolation & 10-Punkte-Regressions-Benchmark (`crates/hainbuch-core/src/command_engine.rs`, `bench35`)**:
  - `execute_domain_command_with_cache` isoliert den Aufrufer-`RebuildCache` vollständig bei `dry_run` (Scratch-Cache) und entfernt bei Auto-Rollback sämtliche während eines fehlgeschlagenen Kandidatenlaufs erzeugten Cache-Einträge. Vollständig abgesichert durch `bench35_v17_1_numerical_integrity_and_correctness_audit` (inkl. Aufnahme ins CI-`release-gate`).

---

## [v17.0.0] - 2026-12-21

### Neu in v17.0.0 — Engineering Excellence & Deep Refinement (`bench34`, unverändert 36 MCP-Tools)
- **Rotordynamik — Gedämpfte & Anisotrope Lagerung + Synchrone 1X-Orbit-Amplitude (`crates/hainbuch-core/src/rotordynamics.rs`, MCP `cad_modal_analysis`)**:
  - Erweitert `CampbellConfig` (abwärtskompatibel über `#[serde(default)]`) um Lehrsches Dämpfungsmaß `bearing_damping_ratio`, Lager-Anisotropieverhältnis `bearing_anisotropy_ratio` (`k_minor / k_major`) und Restunwucht `residual_unbalance_g_mm`.
  - Berechnet das exakte logarithmische Dekrement $\delta = 2\pi\zeta / \sqrt{1-\zeta^2}$, die Resonanzüberhöhung $Q = 1/(2\zeta)$, gedämpfte Eigenfrequenzen $f_d = f_n\sqrt{1-\zeta^2}$, aufgespaltene Nebenachsen-Resonanzen (`anisotropic_minor_static_mode1_hz`, inkl. kritischer Drehzahlen auf der weicheren Lagerachse) sowie die synchrone 1X-Orbit-Amplitude am Betriebspunkt (`synchronous_orbit_amplitude_um`).
- **Spannkraft-Engine — Kontakt-Reihensteifigkeit, Futter-Aufweitung & DIN-6386-Messkurven-Kalibrierung (`crates/hainbuch-core/src/clamping.rs`, MCP `cad_tolerance_scan mode="clamping_curve"`)**:
  - Ergänzt radiale Futter-Aufweitung (`chuck_radial_expansion_um`), Werkstück- und kombinierte Kontakt-Reihensteifigkeit (`workpiece_radial_stiffness_n_mm`, `series_radial_stiffness_n_mm`).
  - Neue exakte Kleinste-Quadrate-Kalibrierung `calibrate_clamping_from_measurements(base_cfg, measured_rpm_force_n)` invertiert reale Prüfstandsmessungen (`F_r(n)`) über $F_r = F_0 - K_{\text{cf}}\omega^2$ zurück auf effektiven Kegel-Reibwert `calibrated_cone_friction_mu`, `calibrated_k_cf_n_s2` und `calibrated_config.segment_mass_kg` inkl. RMS-Fehler und Bestimmtheitsmaß $R^2$.
- **Metrologie — 3D-AABB-BVH-Beschleunigung, ISO-5459-Bezugsausrichtung (Datum A+B) & ISO-14253-1-GUM-Guard-Band (`crates/hainbuch-core/src/metrology.rs`, MCP `cad_measure mode="cmm_compare"`)**:
  - Ersetzt die lineare Dreieckssuche in der CMM-Punktwolkenprüfung durch eine exakte, allokationsfreie 3D-AABB-BVH (`CmmTriBvh`, bit-exakt `< 1e-12 mm` gegenüber Brute-Force bei logarithmischer Komplexität $O(N_{\text{pts}}\log N_{\text{tris}})$).
  - Neue ISO-5459-Bezugsausrichtung `CmmAlignmentMode::DatumPlaneAndAxis(CmmDatumFrame)` (Primärbezug A Ebene + Sekundärbezug B Bohrungs-/Pilotachse per Kåsa-Kreisausgleich) sperrt 5 Freiheitsgrade streng auf Funktionsbezüge und deckt echten Rundlauf/Exzentrizität auf, den freies 6-DOF-Best-Fit-ICP maskieren würde.
  - Vollständige ISO-14253-1-GUM-Entscheidungsregel (`probe_uncertainty_um`, `decision_zone: Iso14253Zone`) markiert Grenzfälle im Unsicherheits-Schutzband als `Indeterminate` / `NotVerified` statt falschem `Pass`.
- **Engineering Evidence Graph — Freigabe-Policies, Manipulationsschutz & Physische Prüfstand-Validierung (`crates/hainbuch-core/src/evidence.rs`, MCP `cad_verify_engineering`)**:
  - Neue `ValidationPolicy` (Presets `concept_design()`, `industrial_release()`, `safety_critical_production()`), `evaluate_policy(&policy) -> PolicyEvaluationReport`, kryptografische Integritätsprüfung `verify_certificate_integrity(&self) -> bool` (erkennt nachträgliche Änderungen an Status, Verdict, Unsicherheit oder `release_allowed`) sowie `record_physical_validation(...)` zum rückverfolgbaren Hochstufen einzelner Knoten auf `ValidationLevel::PhysicallyValidated` (bei Designänderungen automatisch re-invalidiert).
- **Skizzierer — Minimal Unsatisfiable Subset (MUS) Konfliktlokalisierung (`crates/hainbuch-sketch/src/lib.rs`)**:
  - Neue Methode `Sketch2D::find_minimal_conflict_core()` isoliert per deletionsbasierter Minimierung exakt die minimale widersprüchliche Zwangsbedingungsgruppe (z. B. genau 2 widersprüchliche Maße innerhalb großer Skizzen).
- **OpenFOAM CFD — Kontinuitätsfehler- & Energiebilanz-Prüfung (`crates/hainbuch-core/src/openfoam.rs`)**:
  - Parst `time step continuity errors : ... cumulative = ...` im Solver-Log (`final_continuity_error`, `continuity_ok`) und sperrt `Converged` strikt bei divergierendem Massenbilanzfehler (`|cumulative| > 1e-2` oder nicht-endlich), selbst wenn `SIMPLE solution converged` im Log steht; analytische KSS-Bilanz ergänzt explizite `energy_balance_error_rel` & `conservation_passed`.
- **Spannmittel-Optimierer — Unsicherheits-robuste Eckpunkt-Auswahl (`crates/hainbuch-core/src/workholding.rs`)**:
  - Bewertet Stage-2- und Stage-3-Kandidaten zusätzlich am gestörten Worst-Case-Betriebspunkt (`-5 %` Zugkraft-Druckabfall, `+10 K` Spindel-Temperaturspitze, untere Reibwertgrenze, `-0,15 mm` Fertigungsaufmaß) und integriert `worst_case_grip_sf` & `robustness_margin` direkt in die Pareto-Bewertung.
- **Unified Command Engine über alle Clients (`crates/hainbuch-core/src/command_engine.rs`, `hainbuch-app`, `hainbuch-web`, `hainbuch-agent`)**:
  - Warm-Cache-Ausführung `execute_domain_command_with_cache` jetzt einheitlich angebunden in Desktop (`DocumentController::apply_domain_command` + `delete_feature_checked_with_undo`), Web (`POST /api/command` mit CSRF/CORS/Dry-Run/Rollback-Schutz) und MCP (`cad_edit_feature` `rename|move|delete` mit deterministischem `command_receipt`), bei strikt unveränderten **36 MCP-Tools** und vollständigem Regressions-Benchmark `bench34_v17_engineering_excellence_refinement`.

---

## [v16.0.0] - 2026-12-21

### Neu in v16.0.0 — Engineering Trust: Engineering Evidence Graph, Unabhängiges Validierungslabor, Geometrie-Regressionskorpus, Unified Command Engine, Multi-Fidelity Spannmittel-Optimierung & Gehärtete CI/Release-Gates (`bench33`)
- **Engineering Evidence Graph mit Provenienz & selektiver Abhängigkeits-Invalidierung (`crates/hainbuch-core/src/evidence.rs`, MCP `cad_verify_engineering`, Optimizer-Lab UI)**:
  - Typisierte Evidenzknoten `EngineeringEvidence<T>` & `EvidenceNodeRecord` mit kryptografischen SHA-256-Eingabe- & Modell-Hashes (`ContentHash`), expliziter `SolverIdentity`, DAG-Abhängigkeiten (`dependencies`), `UncertaintyBudget`, dokumentierten `ModelAssumption`s, 4-stufigem `ValidationLevel` (`AnalyticalEstimate`, `NumericalSimulation`, `IndependentlyBenchmarked`, `PhysicallyValidated`) sowie `EvidenceStatus` (`Valid`, `Stale`, `NotVerified`, `Failed`, `SolverError`).
  - Orthogonale Wurzel-Fingerprints (`input.geometry_brep`, `input.material_spec`, `input.scenario_thermal`, `input.scenario_kinematics`, `input.scenario_clamping_loads`, `input.scenario_requirements`) ermöglichen echte selektive Invalidierung (`invalidate_nodes`) und inkrementelle Aktualisierung (`refresh_incremental`): Temperaturänderungen rechnen nur Spannkraft, Monte-Carlo und Freigabe-Gate neu, während Wandstärke, Wuchten und Rotordynamik ohne Neuberechnung wiederverwendet werden; reine Werkstoffwechsel erhalten die Geometrie-Wandstärke.
  - Deterministisches `graph_certificate_sha256` & explizite Freigabesperre (`release_allowed == false` bei `Stale`/`NotVerified`/`Fail` oder Hersteller-Grenzwertüberschreitung) inkl. dokumentierter physikalischer Grenzen.
- **Unabhängiges Numerisches Validierungslabor (`crates/hainbuch-core/tests/independent_validation_lab.rs`)**:
  - Eigenständige, von Implementierungstests getrennte Referenz-Suite mit geschlossenen analytischen Lehrbuch- und Normlösungen über alle 10 Disziplinen: (1) Hohlzylinder-Volumen/Fläche/3×3-Trägheitstensor + STEP-Roundtrip, (2) Einachsiger Zugstab + Timoshenko-Kragträger (`Tet10`), (3) 1D-Fourier-Wärmeleitung & Robin-Konvektion mit Erster-Hauptsatz-Bilanz `< 1e-6`, (4) 2-Körper-Kontaktdruck & Coulomb-Haft-/Mikroschlupf-Schwelle, (5) 4-DOF-Rotordynamik-Rayleigh-Schranke, Kreiselaufspaltung & Resonanz-Residuum, (6) 2-Ebenen-Auswuchten (reine statische & reine Momentenunwucht bei `e ≈ 0`), (7) DIN-6386-Fliehkraftverlust & Lamé-Dickwand-Hohlrohr-Verformung/-Ringspannung (`< 0,01%`), (8) Exzentrische Rundlauf-Metrologie, ISO-14253-1-Guard-Band & $SO(3)$-Kabsch/ICP-CMM-Rückgewinnung, (9) Konzentrische/Exzentrische B-Rep-Wandstärke und (10) Darcy-Weisbach-Druckbilanz & Windage-Drehzahlskalierung.
- **Geometrie- & Topologie-Regressionskorpus (`crates/hainbuch-core/tests/geometry_regression_corpus.rs`)**:
  - 6 eigenständige Robustheits-Suiten: Dünnwände (`0,5 mm`/`0,8 mm`) & Multi-Thickness-Schalen, koplanare/bündige Booleans & sich kreuzende KSS-Querbohrungen, variable Verrundungen (`R1.5 -> R3.5`) & asymmetrische Fasen, Topologie-verändernde Edit-Sequenzen mit symmetrischen TNP-Flächen- & Kanten-Policies (`ExactOne`/`AmbiguousSplit`/`AllDescendants`), STEP/IGES/BREP-Roundtrip + `deep_heal` sowie ein deterministischer 24-Konfigurationen-Fuzz-Sweep über Spannfutter-Geometrien mit analytischer Volumen- und Trägheits-Dreiecksungleichungsprüfung.
- **Unified Command & Transaction Engine (`crates/hainbuch-core/src/command_engine.rs`)**:
  - Einheitlicher, transaktionaler Befehls-Ausführer (`DomainCommand`, `execute_domain_command`, `CommandReceipt`, `CommandError`) mit identischer Eingabevalidierung, DAG-Prüfung, `dry_run`-Simulation und atomarem All-or-Nothing-Rollback (inkl. mehrstufiger `Batch`-Befehle) für Desktop, Web, CLI und MCP.
- **Multi-Fidelity Präzisions-Spannmittel-Optimierung & End-to-End-Validierungskette (`crates/hainbuch-core/src/workholding.rs`, Optimizer-Lab UI, MCP `cad_optimize_part action="workholding_multifidelity"`, `bench33`)**:
  - 3-stufiger Screening-Trichter (`144` parametrische Kandidaten -> Geometrie-/Masse-/Steg-Screening -> unsicherheitsbehaftetes Physik-Screening -> echte 3D-OCCT-B-Rep-Körper + vollständiger `EngineeringEvidenceGraph` für die Top-K Pareto-Finalisten) inkl. 1-Klick-Übernahme ins 3D-Modell (Desktop & MCP innerhalb der bestehenden **36 MCP-Tools**).
  - Durchgängiger End-to-End-Benchmark `bench33_v16_engineering_evidence_graph_and_workholding_loop`: Anforderungen -> Multi-Fidelity-Optimierung -> Evidence-Graph-Invalidierung -> Unified Command Engine -> CAM-CNC-G-Code -> CMM-$SO(3)$-Soll-Ist-Abnahme.
- **Gehärtete CI- & Release-Gates (`.github/workflows/ci.yml`, `.github/workflows/build-windows.yml`)**:
  - Behebt die dreifache macOS-Runner-Überbuchung bei Tag-Pushes (`push: branches: [main]` in `ci.yml` + `concurrency`-Gruppen), eliminiert alle Node.js-20-Deprecation-Warnungen (Upgrade auf native Node-24-Actions `checkout@v7`, `upload-artifact@v7`, `download-artifact@v8`, `setup-micromamba@v3`, `action-gh-release@v3`), aktiviert striktes `-D dead_code` & Live-CalculiX in `ci.yml` und ergänzt ein verpflichtendes `release-gate` (Tag/`Cargo.toml`/`CHANGELOG.md`-Abgleich, `rustfmt`, striktes `clippy`, `docs_consistency`, `independent_validation_lab`, `geometry_regression_corpus`, `bench30`–`bench33`) vor jeder GitHub-Release-Veröffentlichung.

---

## [v15.1.0] - 2026-12-21

### Neu in v15.1.0 — Windows-Packaging-Fix, Numerische Korrektheit & Engineering-Validierung (`bench32`)
- **Windows-CI & Installer-DLL-Prüfung (`.github/workflows/build-windows.yml`)**:
  - `MSIMG32.dll` (und `MSVCRT.dll`) zu `WIN_OS_DLLS` im Windows-Packaging-Gate hinzugefügt: behebt den Windows-Release-Fehler `cairo.dll -> MSIMG32.dll (NOT FOUND in dist\HainbuchCAD)` (integrierte System32-GDI-AlphaBlend-DLL für conda-forge `cairo.dll` / `gmsh.exe`).
- **FIX-01 & ENG-02 — Ehrliche 3D-Wandstärkenanalyse & 2-Stufen-B-Rep-Nachprüfung (`crates/hainbuch-core/src/wall_thickness.rs`, Messlabor, MCP `cad_measure` / `cad_dfm_check`)**:
  - Unbekannte Wandstärken werden niemals durch den Mittelwert ersetzt: explizites `ThicknessSample::{Measured { value_mm, uncertainty_mm }, Unmeasured, InvalidGeometry}` sowie `vertex_thickness_mm: Vec<Option<f32>>`.
  - Strikte Stichproben- (`>= 99 %`) und Flächenabdeckungsprüfung (`>= 80 %`) sowie Diskretisierungs-Unsicherheits-Guard-Band vor jedem `Pass`; unstridetes Limit auf `64_000` Dreiecke angehoben.
  - Neue 2-Stufen-B-Rep-Analyse `analyze_wall_thickness_with_brep(solid, display_mesh, min_allowed_mm)` mit feiner Metrologie-Retessellierung bei kritischen Stellen und exakter analytischer OCCT-Zylinder-Bohrung-zu-Bohrung- sowie Bohrung-zu-Außenwand-Stegprüfung.
- **FIX-02, FIX-03, FIX-08 & Richardson/GCI — Harte Adaptive FEM-Netzkonvergenz (`crates/hainbuch-core/src/fem.rs`, FEM-UI, MCP `cad_run_fem`)**:
  - Symmetrische null-sichere `relative_change_pct(prev, cur, floor) -> Option<f64>`: ein Abfall von `100 -> 0` liefert exakt `100 %` statt falscher `0 %`-Konvergenz.
  - Fehlende oder außerhalb der Geometrie liegende Spannungssonden (`probe_von_mises_mpa: Vec<Option<f64>>`) werden niemals als `0 MPa` gewertet, sondern liefern explizit `ConvergenceVerdict::NotVerified`.
  - Vorab-DOF- und RAM-Budget-Prüfung (`estimate_fem_dofs_and_memory_bytes`, `max_memory_bytes`, Standard `512 MiB`) bricht kontrolliert **vor** dem Solver-Aufruf ab.
  - Automatische Richardson-Extrapolation & Roache-GCI (`DiscretizationEstimate`) ab 3 verfeinerten Netzen zur quantitativen Abschätzung des Diskretisierungsfehlers.
- **FIX-04 — Spannkraft-Betriebsfenster & Hersteller-Drehzahlgrenze (`crates/hainbuch-core/src/clamping.rs`, CalculiX-Lab, MCP `cad_tolerance_scan`)**:
  - `max_safe_rpm` umbenannt in `estimated_grip_limit_rpm` (mit abwärtskompatiblem `#[serde(alias = "max_safe_rpm")]`), ergänzt um explizite Hersteller-Maximaldrehzahl `manufacturer_max_rpm: Option<f64>` (blockiert `Pass` bei Überschreitung), Reibwert-Unsicherheit `friction_uncertainty_pct` (`conservative_grip_safety_factor`), Dünnwand-Ringbeul-Warnung (Bresse/Timoshenko) sowie gemeinsames `ClampingOperatingEnvelope` (`min_safe_rpm`, `max_safe_envelope_rpm`, `has_valid_window`, `limiting_factor`, `disclaimer_de`).
- **FIX-05 — Analytische & bidirektionale Campbell-Resonanzsuche (`crates/hainbuch-core/src/rotordynamics.rs`, Messlabor, MCP `cad_modal_analysis`)**:
  - Geschlossene analytische Eigenwert-Quadratik in $\Omega^2$ (`RotorSi::analytical_critical_rpms`) plus allgemeine bidirektionale & tangentiale Kreuzungssuche (`find_bidirectional_crossings`: `+ -> -`, `- -> +` und Tangentialberührungen) inkl. Frequenzresiduum.
  - `separation_margin_pct: Option<f64>` liefert `None` statt erfundener `100 %`, wenn im Suchintervall `[0, search_max_rpm]` keine kritische Drehzahl liegt (getrennt ausgewiesen als `verified_clearance_above_op_pct`).
- **FIX-06 & FIX-07 — Monte-Carlo-Konfidenzgrenzen & exakter Kipphebel (`crates/hainbuch-core/src/metrology.rs`)**:
  - Künstlicher Mindesthebel `.max(0.1)` bei `AngularTilt` entfernt (`eval_overhang_mm == 0.0` ergibt exakt `0.0 µm`).
  - Statistische Nachweisgrenze ergänzt: einseitige 95-%-Obergrenze `reject_ppm_upper_95` ($1 - 0{,}05^{1/N}$ bei `0` Ausschüssen, z. B. `59,91 ppm` bei `50 000` Stichproben; Wilson-95-%-Obergrenze bei $k > 0$), `yield_lower_95_pct`, nicht-normalverteilter ISO-22514-2-Quantil-`cpk_quantile` und Stichprobenlimit bis `250 000`.
- **ENG-01, ENG-03 & ENG-04 — Typisierte physikalische Einheiten, Gemeinsames Unsicherheitsmodell & Gekoppeltes `EngineeringScenario` (`crates/hainbuch-core/src/engineering.rs`, MCP `cad_verify_engineering`)**:
  - Neue typisierte Einheiten (`LengthMm`, `ForceN`, `TorqueNm`, `Rpm`, `TemperatureDeltaK`), einheitliche konservative ISO-14253-1-Guard-Band-Prüfung (`VerificationVerdict`, `UncertainQuantity`, `evaluate_upper_limit`, `evaluate_lower_limit`) und gekoppeltes `EngineeringScenario` (`evaluate_coupled_engineering_envelope`), das gemeinsame Temperatur-, Drehzahl-, Hersteller-, Last- und Werkstoffparameter konsistent über Spannkraft, B-Rep-Wandstärke, Rotordynamik und 3D-TIR-Monte-Carlo propagiert.
- **10 Audit-Regressionstests (`bench32_v15_1_numerical_correctness_regression_suite`)**: Vollständige Regressionstests für sämtliche P0/P1-Befunde (`100 -> 0` FEM, fehlende Sonde -> `NotVerified`, ungemessene Wandstärke, dünner Bohrungssteg, Hersteller-Drehzahlgrenze, Gegenrichtungs-Resonanzkreuzung, fehlende Resonanz -> `None`, `50 000` Stichproben `0` Ausschuss -> `59,91 ppm`, Null-Auskragung -> `0 µm`, RAM-Budget-Vorababbruch + gekoppeltes `EngineeringScenario`).

---

## [v15.0.0] - 2026-12-21

### Neu in v15.0.0 — Industrial Reliability & Next-Level Precision Engineering (`bench31`)
- **Echter kooperativer Job-Abbruch & Prozessbaum-Bereinigung (`crates/hainbuch-core/src/job.rs`, `fem.rs`, `tolerance_scan.rs`, `openfoam.rs`, `crates/hainbuch-app/src/document/worker.rs`)**:
  - Einheitliche `JobContext`-Architektur (`CancellationToken`, Deadline, atomarer Permille-Fortschritt `0..=1000`, `JobError`) mit kooperativem Abbruch direkt in PCG-/LDLT-Solver-Schleifen (`FemStatus::Cancelled`) und deterministischer Prozessgruppen-Terminierung (`kill -KILL -pgid` / `taskkill /F /T`) für `gmsh`, CalculiX `ccx` und OpenFOAM.
  - `BackgroundWorker` in `hainbuch-app` führt echten kooperativen `cancel_current()`-Abbruch samt Live-Fortschritt, RAII-Thread-Zählung (`active_thread_count()`) in der Statusleiste und 100-Zyklen-Start/Abbruch-Abnahmetest ohne verbleibende Threads.
- **Persistente TNP-FEM-Randbedingungen & Policy-basierte TNP-Kantenauflösung (`fem.rs`, `tnp.rs`, `eval.rs`, `workspaces/fem.rs`)**:
  - Neue `BoundaryReference` (`TnpFaceKey`, `FaceSignature`, `expected_surface`, `TnpResolutionPolicy`) auf `FemConfig::{fixed_refs, load_refs}` samt `resolve_fem_boundaries` und `run_fem_analysis_with_tnp`: Randbedingungen überleben Geometrieänderungen (wie zusätzliche Bohrungen/Fasen) und blockieren bei fehlender, mehrdeutig geteilter oder im Flächentyp veränderter Referenz explizit mit `FemStatus::InvalidBoundaryReference`.
  - Symmetrische `TnpRegistry::resolve_edge_with_policy(&TnpEdgeKey, TnpResolutionPolicy) -> TnpResolutionOutcome` (analog zu Flächen) mit eindeutiger Split-Erkennung (`AmbiguousSplit`) für Fasen, Verrundungen und CAM/Drawing-Aufrufer.
- **Strikte CFD-Eingabevalidierung, Vollständige Verifikations-Zertifikate & Ausfallsicheres Autosave (`openfoam.rs`, `verify.rs`, `autosave.rs`, `transactions.rs`, `status_bar.rs`)**:
  - Neue `ValidatedOpenFoamConfig`, `validate_openfoam_config` und `compute_kss_windage_analysis_strict` (mit expliziter `bore_roughness_um`) — ungültige CFD-Eingaben werden in Export, Optimizer und MCP strikt abgelehnt statt still durch Ersatzwerte korrigiert.
  - Neues `verification_certificate_sha256` auf `EngineeringVerificationReport` hasht Softwareversion, Modell-SHA-256, Material, kanonische `EngineeringSpec`, Gesamturteil und sämtliche Einzelprüfungen.
  - Ausfallsicheres Autosave mit `fsync` (`sync_all()`), rotierendem `.prev`-Backup (automatischer Fallback bei beschädigter Primärdatei), vereinter `AutosaveSession` (Teil + Baugruppe + Zeichnung), entprelltem Speichern (`tick_autosave_session`) und sichtbarem `AutosaveStatus`-Badge in der Desktop-Statusleiste.
- **Automatische Adaptive FEM-Netzkonvergenz mit Singularitätserkennung (`fem.rs`, `workspaces/fem.rs`, MCP `cad_run_fem`)**:
  - `run_adaptive_mesh_convergence` verfeinert das Netz automatisch bis Verschiebung, exakte Clapeyron-Dehnenergie (`strain_energy_mj`) und lokale Spannungen (inkl. optionaler 3D-Sondenpunkte `probe_points_mm`) konvergieren, und erkennt scharfkantige Spannungssingularitäten eigenständig (`ConvergenceVerdict::StressSingularityDetected`).
- **Next-Level Präzisions-Engineering-Engines (Desktop-Labs + bestehende 36 MCP-Tools ohne Tool-Bloat)**:
  - **Nichtlineare Spannkraft- & Drehzahlkurven-Analyse (`crates/hainbuch-core/src/clamping.rs`, CalculiX-Lab Tab 3, `cad_tolerance_scan mode="clamping_curve"`)**: Keilübersetzung mit Kegel-/Führungsreibung & Selbsthemmungsprüfung, DIN-6386-Fliehkraftverlust ($\propto \omega^2$), differenzielle thermische Ausdehnung ($\Delta T$), exakte Timoshenko/Lamé-Dickwand-Hohlrohrverformung & Vergleichsspannung, Griffsicherheit $S_{\text{grip}}$, Quetschsicherheit $S_{\text{crush}}$ und analytische `max_safe_rpm` / `zero_force_rpm`.
  - **3D-Lokale Wandstärken- & Mindeststeg-Analyse (`crates/hainbuch-core/src/wall_thickness.rs`, Messlabor Tab 3, `cad_measure mode="wall_thickness"`, `cad_dfm_check`)**: 3D-DDA-Voxelgitter-beschleunigtes Gegenwand-Ray-Casting mit `min / P05 / Mittel / max` Wandstärke, kritischen 3D-Hotspots (`face_id`) und Per-Vertex-Heatmap-Daten.
  - **Drehzahlabhängige Kreisel-Rotordynamik & Campbell-Diagramm (`crates/hainbuch-core/src/rotordynamics.rs`, Messlabor Tab 5, `cad_modal_analysis`)**: Exaktes gekoppeltes 4-DOF-Kreiselmodell direkt aus dem OCCT-Trägheitstensor ($I_p, I_t, m$, Auskragung $L$, Lagersteifigkeit $k_r$), Vorwärts-/Rückwärts-Gleichlauf-Aufspaltung (`FWD`/`BWD`), exakte `1X`/`2X`/Zahnpass-Resonanzkreuzungen und API-610-Sicherheitsabstandsprüfung.
  - **3D-Statistische Toleranz-Monte-Carlo & Echter CMM-Punktwolken-Soll-Ist-Vergleich (`metrology.rs`, Messlabor Tab 5, `cad_measure` / `cad_tolerance_scan`)**: Deterministische 3D-Vektor-Rundlauf-Monte-Carlo-Simulation (`P95`, `P99.73`, `Cpk`, Ausbeute, `ppm`, Varianz-Treiber-Ranking) sowie ASCII-XYZ/CSV-CMM-Import mit starrer $SO(3)$-Kabsch + Point-to-Plane-Gauss-Newton-ICP-Ausrichtung und exakter vorzeichenbehafteter ISO-1101-Flächenprofilabweichung.
- **End-to-End Referenz-Benchmark (`bench31_v15_industrial_reliability_and_precision_engines`)**: Verifiziert alle v15-Zuverlässigkeits- und Präzisions-Engines zusammenhängend bei `0` Compiler-/Clippy-Warnungen und `0` Dead Code.

---

## [v14.1.0] - 2026-12-21

### Neu in v14.1.0 — ISO 14253-1 Guard-Band Metrologie, Exakte 2D-Polygon-Kontaktüberlappung, Strikte OpenFOAM-Vollfeld-Konvergenz, Thermik-Energiebilanz-Abnahmegrenzen & Unabhängige Physik-Cross-Verification (`bench30`)
- **ISO 14253-1:2017 Guard-Band-Entscheidungsregel & Adaptive Metrologie (`crates/hainbuch-core/src/metrology.rs`, `verify.rs`, `optimizer.rs`, `hainbuch-agent`, `hainbuch-app`)**:
  - Neue `Iso14253Zone` (`CONFORMANCE`, `INDETERMINATE`, `NON_CONFORMANCE`, `NOT_APPLICABLE`) sowie `expanded_uncertainty_um` ($U = 2 \cdot u_c$) und `guard_band_mm` pro `GdtVerificationItem`.
  - Strikte Anwendung der ISO-14253-1-Guard-Band-Regel: `PASS` nur bei $\text{Ist} + U \le \text{Tol.}$, `FAIL` bei $\text{Ist} - U > \text{Tol.}$, und explizites `Indeterminate` (`NOT_VERIFIED`) sobald das Unsicherheitsband die Toleranzgrenze überlappt oder ein zu grobes Netz verwendet wird.
  - Neue `inspect_brep_metrology_adaptive(...)` für Produktions-Pipelines (`verify.rs`, `optimizer.rs`, MCP `cad_measure`, Messlabor- & DimXpert-UI), die gekrümmte Flächen automatisch auf metrologische Sehnenabweichung ($\le 10\,\%$ der engsten Toleranz) verfeinert, während `inspect_brep_metrology(...)` das übergebene Netz unverfälscht prüft.
- **Exakte 2D-Sutherland-Hodgman-Polygonüberlappung in der CalculiX-Kontakterkennung (`crates/hainbuch-core/src/tolerance_scan.rs`)**:
  - Ersetzt die alte Bounding-Circle-Heuristik (`r_m + r_s + 2.5 mm`) durch exakte Projektion jedes Master-/Slave-Dreieckspaares in die lokale Orthonormal-Tangentialebene `(u, v)` und allokationsfreies 2D-Sutherland-Hodgman-Polygon-Clipping mit Berechnung von exakter Überlappungsfläche (`contact_overlap_area_mm2`) und Flächenanteil ($\ge 1\,\%$).
  - Verifiziert per Unit-Test: 1 mm horizontal versetzte koplanare Blöcke liefern `0` Kontaktpaare (`0.0 mm²`), halb überlappende Blöcke messen exakt die analytische Kontaktfläche (`~800 mm²`), und 3-Körper-Stapel sowie das 4-Körper-Hainbuch-Spannfutter lösen weiterhin live mit CalculiX `ccx` (`exit=0`, `0` Warnungen).
- **Strikte OpenFOAM-Vollfeld-Konvergenzprüfung (`crates/hainbuch-core/src/openfoam.rs`)**:
  - `parse_openfoam_solver_log` verlangt beim regulären Solver-Ende (`End` ohne `SIMPLE solution converged`), dass **sämtliche** konfigurierten `fvSolution`-Residualfelder (`p`, `Ux`, `Uy`, `Uz`, `k`, `omega`) vorhanden, endlich und unter ihrem jeweiligen Zielwert liegen — fehlende Felder führen niemals zu `Converged`, sondern werden explizit als `NotConverged` ausgewiesen.
- **Explizite Thermik-FEM-Energiebilanz-Abnahmegrenzen (`crates/hainbuch-core/src/fem_physics.rs`, `verify.rs`)**:
  - Neues `ThermalBalanceStatus` (`BALANCED <= 1%`, `WARNING <= 5%`, `IMBALANCED > 5%`) mit `classify_thermal_balance`, `energy_balance_passed`, skalenabhängiger Isotherm-Rundungsschwelle (`K * T ~ 0`) und direkter Durchreichung in `verify_part_engineering`; bei Verletzung (`> 5%`) bricht `solve_steady_state_thermal` explizit mit Fehler ab.
  - Gedämpfte Coulomb-Sekanten-Konvergenz (`max_as_iters = 48`, Dämpfung `0.75 / 0.25`) in `solve_multibody_contact_fem` für zuverlässige Konvergenz bei partiellem Mikroschlupf.
- **Unabhängige Physik-Cross-Verification (`bench30_v14_independent_physics_cross_verification` in `crates/hainbuch-core/tests/engineering_benchmarks.rs`)**:
  - 5-Säulen-Referenzbenchmark: (1) Interner 3D-`Tet4`-FEM-Solver vs. externes Live-CalculiX (`ccx`) auf identischem `C3D4`-Netz (`< 0.5%` Verschiebungsabweichung) + analytischer Zugstab, (2) exakte 1D-Fourier-Leitung & Robin-Konvektion mit Erster-Hauptsatz-Bilanz `< 1e-6`, (3) geschlossene analytische 3D-Total-Lagrangian-`NLGEOM`-Großverformung ($\lambda = 1.15$, `< 0.2%`), (4) analytischer 2-Körper-Kontaktdruck & Coulomb-Haft-/Gleit-Nachweis und (5) ISO-14253-1-3-Zonen-GD&T-Verifikation.

---

## [v14.0.0] - 2026-12-21

### Neu in v14.0.0 — Engineering Reliability: Gehärteter FEM-Kern, Transaktionaler Sketch-Solver, C++17 OCCT FFI-Sicherheit, GUM-Metrologie, All-Pair Multi-Body CalculiX, OpenFOAM-Konvergenztrennung & Gehärteter Optimizer/MCP
- **3-State Metrologie, GUM-Messunsicherheit & ISO 21940-11 2-Ebenen-Wuchten (`crates/hainbuch-core/src/metrology.rs`, `verify.rs`)**:
  - **Kombinierte GUM-Messunsicherheit pro Fläche & GD&T-Prüfung**: Kombiniert `f32`-Koordinatenquantisierung, direkt aus den Netzdreiecken gemessene Sehnenabweichung (`tessellation_sag_um`) und Methoden-/Abtastfehler per Wurzel-Quadratsumme; jede GD&T-Prüfung weist `measurement_uncertainty_um`, `tessellation_uncertainty_um`, `selected_face_type` und `selection_reason` aus.
  - **Strikte Innen-/Außenmerkmal-Zuordnung (kein stiller Fallback)**: GD&T-Aufrufe mit semantischem Bohrungs-/Zapfen-Hinweis fallen niemals still auf den jeweils entgegengesetzten Flächentyp zurück, sondern liefern `MetrologyStatus::NotVerified`.
  - **Durchgängiger `CheckStatus::NotVerified`-Status**: `verify.rs`, MCP (`cad_verify_engineering` setzt `ok: false` bei `NOT_VERIFIED`) und Desktop-UI bewahren `NOT_VERIFIED` als eigenständigen Prüfzustand statt Kollaps auf `FAIL`.
  - **Analytisch referenzgetestetes 2-Ebenen-Wuchten**: Reine Momentenunwucht bei exakt `e = 0` (`G_stat = 0`) wird gegen geschlossene analytische Referenzlösung geprüft und korrekt als `FAIL` bewertet.
- **FEM-Kern, Sparse-LDLT, Thermik & Nichtlineare Mechanik (`fem.rs`, `fem_direct.rs`, `fem_physics.rs`, `fem_nonlinear.rs`)**:
  - Maßstabsinvariante `Tet4`/`Tet10`-Degenerationsprüfung, 4-Ecken-Minimal-Scaled-Jacobian, minimaler Diederwinkel, Invertierungszählung und `warnings` in `FemMeshQuality`.
  - Komponentenweise 6×6-Gram-Eigenwert-Starrkörperprüfung (`verify_rigid_body_constraints`) über alle Mechanik-, Modal-, Beul-, Elastoplastizitäts-, Kontakt- und `NLGEOM`-Solver.
  - Strenge Validierung thermischer Randbedingungen (keine stillschweigend verworfenen/überschriebenen BCs) + Erster-Hauptsatz-Wärmebilanzfehler (`heat_balance_error_rel`).
  - Maßstabsrelative Sparse-LDLT-Pivots mit Residuenprüfung, Außenflächen-Kontaktpaarung, sowie invertierungssichere `NLGEOM`-Backtracking-Liniensuche mit adaptivem Sub-Stepping.
- **Transaktionaler 2D/3D-Skizzensolver (`crates/hainbuch-sketch`)**:
  - Komponentenweises transaktionales Rollback in `Sketch2D::solve()` sowie All-or-Nothing-API `Sketch2D::solve_transactional()` (fehlgeschlagene/widersprüchliche Läufe korrumpieren niemals gültige Skizzenkoordinaten).
  - Ablehnung kollabierter Nulllängen-Linien, begrenzte Sattelpunkt-Ausweichschritte, rollbacksicheres `auto_repair()`, strikte `NaN`-Weitergabe in `Dual::div`/`Dual::sqrt` und Kontrollpunkt-Limit (`512`) in `Sketch3D`.
- **C++17 OCCT FFI-Brücke & TNP-Historie (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `crates/hainbuch-kernel/src/lib.rs`)**:
  - Lückenlose C++-Exception-Übersetzung (`OCCT_FFI_CATCH_ALL`) über alle 69 `Result`-FFI-Einstiegspunkte, Null-`UniquePtr`-Schutz (`BrepSolid::from_raw`), volumenbasierte Orientierungsreparatur pro Solid, tiefe Kopien in `combine_compound` und `TopLoc_Location`-Transformationsschutz bei Flächenprojektionen.
  - Vollständige TNP-Flächenhistorie über Fillet/Chamfer-Eckenblends, Shell-Splits, `MoveFace`/`SurfaceExtend` und No-Op-Identity-Pfade.
- **All-Pair Multi-Body CalculiX `ccx`, OpenFOAM-Konvergenztrennung & 2-Ebenen-Optimizer (`tolerance_scan.rs`, `openfoam.rs`, `optimizer.rs`)**:
  - **Strikte Kontaktflächen-Erkennung ohne ungeprüften Fallback**: Verlangt gegenüberliegende Normalen (`dot <= -0.35`), begrenzten Spalt und 2D-Überlappung; generiert `*CONTACT PAIR` für alle gepaarten Baugruppenkörper (live mit `ccx` auf 4-Körper-Futter mit 3 Kontaktpaaren bei 0 Warnungen gelöst) und dokumentiert jede Körper-Lagerung (`Fixed / ContactCoupled / StabilizedFallback`).
  - **OpenFOAM 3-State Konvergenz (`OpenFoamConvergenceStatus`)**: Trennt Prozessabschluss (`completed`, `End`) strikt von numerischer Konvergenz (`converged` nur bei `SIMPLE solution converged` oder erfüllter `fvSolution` `residualControl`), inkl. Iterationszahl, finaler Residuen und Abbruchgrund.
  - **Closed-Loop 2-Ebenen-Auswucht-Optimierer mit 3D-Wandstärkenprüfung**: Berücksichtigt `max(G_stat, G_dyn)`, sondiert lokale axiale Wandstärken bei abgesetzten Flanschen/Naben, nutzt direkten OCCT-Boolean-Schnitt im Suchloop und prüft exakte 3D-B-Rep-Mindestwandstärke + Wasserdichtigkeit vor Übernahme.
- **Härtung aller 36 MCP-Tools & Desktop-Labs (`crates/hainbuch-agent`, `crates/hainbuch-app`)**:
  - Strikte `u32`-Überlaufprüfung (kein stilles Trunkieren), DoS-Array-Limits, private Sandbox-Temp-Caches für Lightweight-Assemblies, Symlink-Ablehnung und atomares Rollback auf `cad_save`, `cad_generate_drawing`, `cad_design_table` und `cad_toolbox`.

## [v13.0.0] - 2026-12-20

### Neu in v13.0.0 — Getrenntes Engineering-Studio (4 fokussierte Labs ohne Ueberladung), Echter Multi-Body CalculiX (`ccx`) Kontakt-Solver & Bundling (Gmsh + CalculiX integriert), OpenFOAM CFD (KSS/Spaene/Windage) & Closed-Loop Bauteil-Optimierer
- **Echter CalculiX (`ccx`) Einzelteil- & Mehrkoerper-Baugruppen-Solver (`crates/hainbuch-core/src/tolerance_scan.rs`)**:
  - **100 % solver-konforme `.inp`-Decks (live gegen natives `ccx_2.23` bis Exit-Code `0` & `0` Warnungen verifiziert)**: Exakte `C3D4`-Aussenflaechen (`*SURFACE, TYPE=ELEMENT` mit `S1..S4`), echte 1D-`B31`-Schraubenelemente mit `*PRE-TENSION SECTION, ELEMENT=..., NODE=...`, gueltige 2-Wert-`*FRICTION`-Karten (`mu, lambda`), eingebauter strenger Deck-Validator (`validate_calculix_inp`) und **echter Mehrkoerper-Baugruppen-Export (`export_assembly_calculix_inp`)** mit 2-Koerper-`*CONTACT PAIR, TYPE=SURFACE TO SURFACE` zwischen Master-/Slave-Elementflaechen.
  - **Live-`ccx`-Ausfuehrung & `.frd`/`.dat`-Parser (`find_calculix_binary`, `run_calculix_solver`)**: Erkennt gebuendeltes `ccx` direkt neben der App-Binary (sowie `PATH` / Homebrew) und liest reale Verschiebungen, Radial-Rundlauf `TIR [µm]`, Von-Mises-Spannung `[MPa]`, Kontaktpressung `CSTR [MPa]` und Fugenklaffen `CDIS [µm]` direkt nach Hainbuch CAD zurueck.
- **OpenFOAM CFD — KSS, Spaeneabfuhr, Spalt-Leckage & Windage (`crates/hainbuch-core/src/openfoam.rs`)**:
  - Automatische Geometrie- & Spuelbohrungs-Erkennung aus dem B-Rep (`infer_openfoam_config_from_part`), exakte Rohrstroemung (`Re`, Haaland/Blasius-Druckverlust, Strahlgeschwindigkeit, Durchfluss `[l/min]`), kubisches Poiseuille-Spaltleckage-Gesetz (`∝ h³`), rotierende Hochdrehzahl-Windage-Verlustleistung `[W]` / Drehmoment `[Nm]`, Spaene-Ausspuel-Score (`0..100`), vollstaendiger **15-Datei-OpenFOAM-Case-Export (`export_openfoam_case`)** (`0/U..nut`, `constant/MRFProperties`, `constant/triSurface/*.stl`, `system/blockMeshDict`, `snappyHexMeshDict`, `controlDict`, `Allrun`) sowie Live-Solver-Runner (`run_openfoam_case`).
- **Closed-Loop Bauteil-Optimierer (`crates/hainbuch-core/src/optimizer.rs`)**:
  - Direktes parametrisches Aendern & Verbessern des aktiven `.hcad`-Modells mit vollem Undo & Vorher/Nachher-Scorecard: **Auto-Auswuchten (`apply_auto_balance_hole`)** (3-Pass-Sekanten-Kalibrierung ueber inkrementellen OCCT-`RebuildCache` — bringt z. B. den realen `TOPlus mini 65`-Futterkoerper von `G 100` [`61,5 mm/s`] auf **`G 0.4` [`0,000004 mm/s`]**!), **Angst-Toleranzen-Uebernahme (`apply_tolerance_optimizations`)** in `pmi_gdt`, **symmetrische KSS-Spuelkanaele (`apply_kss_flush_channels`)** und **Werkstoff-/Parameter-Tuning (`apply_material_and_parameters`)**.
- **Aufgeraeumtes, getrenntes Desktop-Engineering-Studio (`hainbuch-app`)**:
  - `FEM (Intern)` und `Baugruppe` wieder schlank und fokussiert; **4 sauber getrennte `CenterMode`-Arbeitsbereiche** mit ruhigem 2-Spalten-Layout und 1-Klick-Rueckkehr zum 3D-Modell: **`Messlabor & Wuchten`** (`workspaces/metrology.rs`), **`CalculiX & 360°-Toleranz`** (`workspaces/calculix_lab.rs`), **`OpenFOAM CFD (KSS)`** (`workspaces/openfoam_lab.rs`) und **`Bauteil-Optimierer`** (`workspaces/optimize.rs`).
- **36 MCP-Tools, CLI & Cross-Platform-Bundling von Gmsh + CalculiX (`hainbuch-agent`, `.github/workflows/build-windows.yml`, `THIRD_PARTY_NOTICES.md`)**:
  - Neue MCP-Tools **#35 `cad_openfoam_cfd`** & **#36 `cad_optimize_part`**, erweitertes **`cad_tolerance_scan`** (`run_calculix` + Mehrkoerper-Export) sowie CLI-Befehle `hainbuch-cli openfoam`, `hainbuch-cli optimize` und `hainbuch-cli tolerance-scan --run-ccx`.
  - Release-Pakete fuer Windows (`.exe`/`.zip`), macOS (`.app`/`.dmg`) und Linux (`.deb`/`.tar.gz`) buendeln nun **sowohl `Gmsh` als auch `CalculiX (ccx)`** direkt im Paket (inkl. GPL-2.0-Lizenzhinweis in `THIRD_PARTY_NOTICES.md`).

## [v12.0.0] - 2026-12-20

### Neu in v12.0.0 — Industrielle Mesh-Engine, Exakter OCCT-Traegheitstensor, ISO 1940-1 Wuchtguete, 3D-B-Rep-Rundlauf (TIR) & GD&T-Pruefer, ISO 2768 + 1D-Toleranzkette, 360°-„Angst-Toleranzen“-Scanner, Auto-Defeaturing & CalculiX-`.inp`-Export
- **Kernel Mesh-Engine & Exakter OCCT-Traegheitstensor (`hainbuch-kernel`)**:
  - **`BRepTools::Clean`-Tessellation-Fix (`occt_bridge.cpp`)**: Bereinigt veraltete OCCT-Triangulierungscaches vor `BRepMesh_IncrementalMesh` bei Re-Tessellierung und STL-Export, damit feinere Deflection-Stufen sofort wirksam werden.
  - **STL-Coplanar-Flaechenvereinigung**: Geschuetztes `ShapeUpgrade_UnifySameDomain` nach dem STL-Import mit Volumen- und `BRepCheck_Analyzer`-Validierung (reduziert importierte Dreiecksflaechen z. B. bei Quadern sauber auf 6 analytische Planflaechen).
  - **Exakter 3×3-Traegheitstensor & Haupttraegheitsmomente (`BrepSolid::inertia_tensor`)**: Direkte Auswertung von `BRepGProp::VolumeProperties::MatrixOfInertia()` und `PrincipalProperties()` (`Ixx..Iyz`, sortierte `I1 <= I2 <= I3`, rechtshaendige Hauptachsen, Traegheitsradien & physikalische `MassInertiaKgMm2`).
  - **Industrielles Mesh-Qualitaets-Audit (`RenderMesh::audit_mesh_quality`)**: 27-Nachbarn-Spatial-Hash-Vertex-Welding, Wasserdichtigkeits- (`watertight`), Randkanten- und Nicht-Mannigfaltigkeits-Pruefung, Minimalwinkel (`atan2`), normalisiertes Aspektverhaeltnis (`R/(2r)`), degenerierte Dreiecke, B-Rep-Volumenabweichung `[%]` und Einstufung (`Excellent / Good / Warning / Defective`).
  - **Konfigurierbare OBJ/glTF-Export-Deflection (`export_obj_with_deflection`, `export_gltf_with_deflection`)**.
- **Industrielle Metrologie, Wuchtguete & Toleranzrechnung (`crates/hainbuch-core/src/metrology.rs`)**:
  - **ISO 1940-1 / ISO 21940-11 Rotor-Wuchtguete (`compute_balancing_report`)**: Berechnet Exzentrizitaet `e [µm]`, statische Unwucht `U = m·e [g·mm]`, dynamische Hauptachsen-Kippung, Wuchtgeschwindigkeit `G = e·ω [mm/s]`, erreichte und zulaessige Wuchtklasse (`G 0.4` bis `G 40`), Korrekturmasse `[g]` am Aussenradius und Fliehkraft `[N]`.
  - **3D-B-Rep-ISO-1101-GD&T- & Rundlauf-(`TIR`)-Pruefer (`inspect_brep_metrology`)**: Automatische Bezugsachsen- (`A`) und Bezugsebenen-Erkennung (`B`), reale 3D-Messung von Radial-Rundlauf (`TIR`), Konzentrizitaet, Zylindrizitaet/Rundheit, Ebenheit, Planschlag/Rechtwinkligkeit und Parallelitaet inkl. direkter `PASS/FAIL`-Pruefung aller `pmi_gdt`-Eintraege.
  - **ISO 2768-1 (`f/m/c/v`) & ISO 2768-2 (`H/K/L`) Tabellen** sowie **1D-Toleranzkette (`compute_tolerance_stackup`)** mit Worst-Case, statistischem RSS-3σ, `Cpk`, Ausschuss-PPM und Varianzanteil pro Einzelmass.
- **360°-„Angst-Toleranzen“-Scanner, Auto-Defeaturing & CalculiX-`.inp`-Exporter (`crates/hainbuch-core/src/tolerance_scan.rs`)**:
  - **Auto-Defeaturing fuer Simulationen (`defeature_for_simulation`)**: Unterdrueckt automatisch nicht-strukturelle Details (`TextEngrave`, 3D-Gewinde, Raendelungen, kleine Fasen/Verrundungen `<= 1,5 mm`), waehrend geschliffene Funktionsflaechen (Kegel, Fuehrungen, Anschlaege) voll erhalten bleiben.
  - **360°-Elastischer Sensitivitaets- & Monte-Carlo-Toleranzscanner (`run_assembly_tolerance_scan`, `infer_scan_params_from_assembly`)**: Vergleicht starre Excel-Worst-Case-Ketten mit voller 360°-elastischer Ausmittelung unter 30–50 kN Einzugskraft, Fliehkraftverlust, Schnittkraft und 1D-Schraubenvorspannung — inkl. Fugenklaffen (`Klaffen` / Spaene- & KSS-Risiko), Kegel-Traganteil, Verschleissarbeit `[mJ/Zyklus]`, **Ueberbestimmungs-Erkennung** (Doppelpassung) und klarem **Ampel-Ranking (`GRUEN / GELB / ROT`)** zur Fertigungskosten-Optimierung.
  - **Echter CalculiX-`.inp`-Exporter (`export_calculix_inp`)**: Erzeugt komplette `ccx`-Eingabedecks (`*NODE`, `*ELEMENT, TYPE=C3D4`, `*MATERIAL`, `*SOLID SECTION`, `*SURFACE INTERACTION` + `*FRICTION`, `*CONTACT PAIR`, `*PRE-TENSION SECTION`, `*STEP, NLGEOM`, `*DLOAD CENTRIF`, `*CLOAD`, `*CONTACT FILE`) direkt aus konformen Gmsh-Tet4-Netzen.
- **Dynamisches GPU-PBR, Mesh-Wireframe-Overlay & Metrologie-/Scan-UI (`hainbuch-app`)**:
  - Echte dynamische `metalness`- & `roughness`-Uniforms im `wgpu`-PBR-Shader (Stahl/Messing/Gummi/Kunststoff visuell differenziert), 1-Klick-**Triangle-Mesh-Wireframe-Overlay** & **Live-Mesh-Qualitaets-Presets** (`Entwurf / Standard / Fein / Ultra-Fein`), erweiterter **Masseneigenschaften**-Dialog (Traegheitstensor, ISO 1940-1 Wuchtguete, Mesh-Audit), erweiterter **Tab 4 (Toleranz-Manager)** (3D-Rundlauf/GD&T, ISO 2768, 1D-Toleranzkette) sowie neues Panel **„Toleranz-Scan (Angst-Toleranzen) & CalculiX-Export“** in FEM & Baugruppe.
- **34. MCP-Tool `cad_tolerance_scan`, angereicherte Metrologie-Tools & CLI (`hainbuch-agent`)**:
  - Neues MCP-Tool **`cad_tolerance_scan`** (`scan | defeature_preview | export_calculix | full`, vollstaendig `--workspace-root`-sandboxed) + CLI-Befehl `hainbuch-cli tolerance-scan`; `cad_get_state`, `cad_measure` (`mass_inertia_balancing`, `mesh_quality`, `gdt_runout`, `iso2768`, `tolerance_stackup`), `cad_verify_engineering` (Watertight-Mesh, ISO 1940-1 Balancing & PMI-GD&T) und `cad_export` (`deflection_mm` fuer OBJ/glTF) erweitert.

## [v11.1.1] - 2026-12-20

### Neu in v11.1.1 — Windows-DLL-Systembibliothek-Whitelist (`WSOCK32.dll`) fuer Cross-Platform-Release-Paketierung
- **Windows-Release-Pipeline (`.github/workflows/build-windows.yml`)**: Ergaenzt `WSOCK32.dll` (sowie `WINSPOOL`/`MPR`/`OLEACC`/`HID`/`IMAGEHLP`) in der Windows-System-DLL-Whitelist der transitiven `dumpbin /dependents`-Pruefung fuer `TKernel.dll`, damit Windows-Setup (`.exe`) und Portable-ZIP gemeinsam mit macOS (`.dmg`) und Linux (`.deb`/`.tar.gz`) im offiziellen GitHub-Release veroeffentlicht werden.

## [v11.1.0] - 2026-12-20

### Neu in v11.1.0 — 74-Bug Deep-Audit-Haertung ueber alle 6 Crates, Lokaler 2D-Skizzen-Undo/Redo-Stack, Native `.hcad` 3D-PMI/GD&T-Persistenz, Echte Schnittansicht-Rueckprojektion, Volle Smartphone-Touch-Bedienung & Kataloggetreue TOPlus-mini-65-AP140-Baugruppe
- **2D-Skizzierer Undo/Redo & Geometrie-Haertung (`hainbuch-app`, `hainbuch-sketch`)**: Dedizierter lokaler Undo/Redo-Stack pro Linie, Bemassung, Beziehung und Trimmung innerhalb der offenen Skizze (1 atomarer Haupt-Undo-Schritt beim Bestaetigen), echte Stadion-Kontur fuer Langloecher (`Slot`), 0 verwaiste `Point`-Entities beim Abbrechen oder Trimmen, exakte Bogen-Winkel-Trefferpruefung, singulaerfreie `Distance`-Konvergenz bei identischen Startpunkten und `Arc`/`Slot`/`Ellipse`/`Spline`-Schnittpunkte beim Trimmen/Verlaengern.
- **3D-Picking in Schnittansicht, Baugruppen-Flach-Mates & Native 3D-PMI (`hainbuch-app`, `hainbuch-core`)**: Exakte Rueckprojektion aller 3D-Klicks/Kontextmenues/Skizzen-auf-Flaeche in aktiver `Schnittansicht` auf das ungeschnittene B-Rep-Solid (Schnittdeckel gesperrt); flaechenbuendige Planflaechen-Mates (`opposed` + `"Umkehren"`-Button) ohne 180°-Inversion; native Speicherung von Bezuegen (`pmi_datums`) und Form-/Lagetoleranzen (`pmi_gdt`) direkt im `.hcad`-Bauteil (1:1 synchron in Tab 4, 3D-PMI, 2D-Zeichnung & STEP AP242) sowie sauberer Workspace-/Worker-Reset beim Dokumentwechsel und Drag-and-Drop-Datei-Import.
- **C++/OCCT-Kernel & TNP-Provenienz (`hainbuch-kernel`)**: `FClass2d`-getrimmte Hohlraum-Klassifikation in `assemble_solids_with_cavities` (keine invertierten Ringkoerper), vollstaendige TNP-`face_history` fuer `LinearPattern`/`CircularPattern` (`2..=N`), `Mirror(fuse=false)`, Attempt-4-Boolean-Heilung, Mehrkontur-`ThickenSurface` & `SplitFace`, getrimmtes Zylinder-`MoveFace` und 3D-Helix-Gewinde bis 80 Gaenge.
- **CAM-, FEM-, Blech-, Zeichnungs- & Stahlbau-Sicherheit (`hainbuch-core`)**: `G84`-Gewindebohren strikt nur fuer explizite Gewinde-Features & 3D-Helices (keine Fehlbearbeitung glatter Durchgangsloecher), sichere 3+2-Freifahrbewegungen vor `G69`/`PLANE RESET`, korrigierte `TableTableAC`-5-Achs-Kinematik, `OnceLock`-Gmsh-Caching, strenger FKM-Nachweis (`NaN`/`0.0` -> `NICHT BESTANDEN`), oberflaechenbasierter N-Koerper-Kontakt ohne Zylinder-Geisterpressung, korrekte Blech-Eckenabwicklung bei Hem/Jog + `SheetUnfold`-Loecher, spitzwinklige Stahlbau-Gehrung (`R * cot(alpha/2)`) und exakte Zeichnungs-Massstaebe.
- **Smartphone-Touch-Web-CAD, MCP-Sandbox & Linux/Windows-Packaging (`hainbuch-web`, `hainbuch-agent`, `build-windows.yml`)**: HTTP/2 Multi-`Cookie`-Merging, `303 See Other` Token-Bereinigung + `Secure`-Cookie, `450 ms` Touch-Long-Press-Kontextmenue, sichtbares Mobile-Undo/Redo, `"Spline fertig"`-Touch-Button, Multi-Touch-Pinch-Schutz, `--workspace-root` Symlink-Schutz fuer `.pmi.json`- & URDF-Mesh-Sidecars, volle MCP-Schema-Paritaet sowie Bundling von `libGLU.so.1` & `libXft.so.2` + MIME-Registrierung im Linux-`.deb`/`.tar.gz`.
- **100 % Kataloggetreue Referenzbaugruppe `TOPlus mini Axzug Gr. 65 AP140` (`examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm`)**: Vollstaendig bestimmte (`0` Rest-DOF, `0` Kollisionen), nach offiziellen Katalogmassen (`Mat.-Nr. 10000747` + `top65gr40,0`) konstruierte 3-Teile-Spannfutter-Baugruppe (`13,817 kg`) mit Futterkoerper (`AW = Ø165 × 111 mm`, `BQ = Ø66`, `F = Ø129 f7 × 20`, `AP140 Ø140 H6 × 5`, `LK Ø104,8 [6 × M10]`, `LK Ø112 [3 × M8]`, `M94×2`-3D-Zugrohrgewinde, echte konische 6-Kant-Pyramidenaufnahme `6,8428°`, `11,321 kg`, 120-kN-Tet4-FEM `SF = 15,37`), 6-Segment-Spannkopf `TOPG 65 SE Ø40` (`L = 49 mm`, `2,178 kg`) und Anschlagscheibe (`E = 54 mm`, `BG = M12`, `0,318 kg`) inkl. nativer 3D-PMI (`Rundlauf <= 0,010 mm`).

## [v11.0.2] - 2026-12-20

### Neu in v11.0.2 — Authentifizierter Smartphone-/Remote-Web-Modus (`HAINBUCH_REMOTE_TOKEN`), Direktes Bauteil-Vorladen (`HAINBUCH_INITIAL_DOC`) & 31-Feature TOPlus-65-Referenzbauteil
- **Authentifizierter Smartphone- & Remote-Tunnel-Modus fuer `hainbuch-web` (`crates/hainbuch-web/src/main.rs`)**: Opt-in Token-Authentifizierung (`HAINBUCH_REMOTE_TOKEN` mit zeitkonstantem Token-Abgleich, `HttpOnly; SameSite=Lax`-Session-Cookie und strenger Same-Origin-CSRF-Pruefung) fuer sicheren mobilen 3D-CAD-Zugriff ueber HTTPS-Tunnel (Cloudflare Tunnel / Tailscale) auf Windows, macOS und Linux.
- **Direktes Start-Dokument in `hainbuch-web` (`HAINBUCH_INITIAL_DOC`)**: Laedt jedes beliebige `.hcad`-Bauteil direkt beim Start des Web-Servers in den OpenCASCADE-3D-Web-Viewport.
- **Neues 31-Feature Referenzbauteil (`examples/toplus_65_spannfutter_iso702.hcad`)**: Voll parametrisches `Hainbuch_TOPlus_65_Spannfutter_ISO702` (`42CrMo4`, `517` B-Rep-Flaechen, `6,242 kg`, 6-kantige `SW65`-Spannaufnahme, echtes 3D-Helix-Innengewinde `M54x2`, 3D-DIN-82-Griffraendelung `RAA`, DIN-3771-O-Ring-Dichtnut, `6x` DIN-912-M10-Senkungen, `6x` Erleichterungstaschen und 3D-Gravur `HB-65`).

## [v11.0.1] - 2026-12-19

### Neu in v11.0.1 — 61+ Stabilitaets- & Qualitaets-Fixes, Neues TOPlus-Spannkopf-App-Icon, Interaktive 2-Schritt-Bohrungsplatzierung, Echte 2D-PCurve-`G1`-Patches, Exaktes Linie+Bogen-Rohr-Routing, LDR-Kinematik-Paritaet, Async-Git-PDM-3D-Diff, Volle IPS-Einheiten & CI-Signing
- **Neues TOPlus-Rot/Weiss-Spannkopf-Marken-Icon (`assets/HainbuchCAD.*`, `ui/icons.rs`, `hainbuch-web`)**: Komplett neues hochaufloesendes App-Icon-Set (`.ico`, `.icns`, `512px` `.png`, prozedurales HiDPI-Fenster-/Ribbon-/About-Emblem und Offline-Web-Favicon) im markanten Hainbuch-TOPlus-Sechskant-Spannkopf-Design.
- **Interaktive 2-Schritt-Mausplatzierung im Bohrungsassistenten (`feature_cmd.rs`, `app.rs`, `property_manager.rs`)**: Schritt 1 waehlt jede beliebige planare 3D-B-Rep-Flaeche (inkl. exakter `PlaneRef::with_angle`-Aufloesung auf um 45° geneigten Fasen/Schraegen), Schritt 2 zeigt ein Live-3D-Fadenkreuz mit `u`/`v`-Koordinaten in `MMGS`/`IPS` und setzt das Bohrungszentrum per Mausklick senkrecht zur gewaehlten Flaeche (sauber integriert mit Escape-Abbruch, Marquee-Sperre und Tab-/Werkzeugwechsel).
- **Kernel- & Geometrie-Haertung (`occt_bridge.cpp`, `routing.rs`, `weldments.rs`)**:
  - **Echte 2D-PCurve `GeomAbs_G1`-Randflaechen (`make_g1_boundary_patch_on_face`)**: Konstruktion verifizierter 2D-Oberflaechen-PCurves (`BRepLib::BuildCurve3d` + `Add(edge, support_face, GeomAbs_G1)`) fuer tangential stetige Stuetzflaechen-Uebergaenge.
  - **Exaktes Linie+Kreisbogen-Rohrleitungs-Routing (`routing.rs`)**: Exakte analytische Tangentenboegen (Gerade + Kreisbogen ohne Sehnen-Abflachung) inkl. geometrischer Mindestradien-/Schenkellaengen-Validierung.
- **Lightweight-LDR-Kinematik, Sub-Assembly-Paritaet & Disk-Cache-Haertung (`disk_cache.rs`, `assembly.rs`, `viewport/renderer.rs`)**:
  - Volle 6-DOF-Kinematik-, Komponentenmuster-, Explosions- und Sub-Assembly-Paritaet in `solve_and_build_lightweight`, gehaertete SHA-256-Schluessel + Groessen-/LRU-Eviction im persistenten Disk-Cache sowie Live-Kamera-Frustum-Culling mit dynamischem Viewport-Seitenverhaeltnis und exakter rotierter 8-Ecken-Welt-AABB bei Orbit/Pan/Zoom.
- **Asynchroner Git-PDM-3D-Diff & Privates Temp-Verzeichnis (`pdm.rs`, `diff_overlay.rs`, `worker.rs`, `app.rs`)**: Nicht-blockierende Hintergrund-Berechnung (`BackgroundWorker::submit_visual_3d_diff`) ohne Dreifach-OCCT-Rebuild, `.hcproj`-Diff-Unterstuetzung, `--follow`-Dateihistorie nach Umbenennung, Git-LFS-Zeiger-Erkennung, Schutz bestehender Release-Tags (kein `git tag -f`), private `0o700`-Temp-Verzeichnisse und automatischer PDM-/Overlay-Reset beim Dokumentwechsel.
- **N-Koerper-Coulomb-Kontakt- & `NLGEOM`-FEM-Guards (`fem_nonlinear.rs`, `workspaces/fem.rs`, `mcp.rs`)**: Numerische Konvergenz- und Singularitaets-Waechter fuer N-Koerper-Reibkontakt und Total-Lagrangian-`NLGEOM`, vollstaendiger `nlgeom_out`-Reset sowie 100 % synchronisierte MCP-JSON-Schemata (`cad_run_fem` mit `"nlgeom"`/`load_steps`/`max_newton_iters`, `cad_assembly_run` mit `run_nbody_contact`/`lightweight`/`use_disk_cache`).
- **Vollstaendige IPS-Ingenieureinheiten, Web-DoS-Schutz & CI-Code-Signing (`ui/i18n.rs`, `hainbuch-web/src/security.rs`, `build-windows.yml`)**: Durchgaengige `IPS`-Formatierung fuer Flaeche (`in²`), Volumen (`in³`), Masse (`lb`), Kraft (`lbf`) und Spannung (`psi`/`ksi`); verkettete `CurveDrivenPattern`- und `asm.patterns`-DoS-Budgets (`HTTP 400`); sowie vor-NSIS `.exe`- + Installer-Authenticode-Signierung unter Windows und temporaere Keychain-Import-/Cleanup-Pipeline fuer macOS `codesign`.

## [v11.0.0] - 2026-12-19

### Neu in v11.0.0 — Persistenter SHA-256 Disk-Mesh-Cache (LDR), Pro-Surfacing (`G1`-Patch / `GuideLoft` / `CurveDrivenPattern` / `ProjectCurveOnFace`), Eingebautes Git-PDM, DIN-2605-Rohrleitungs-Routing, DE/EN- & IPS-Ausbau & Modularisierung
- **Persistenter SHA-256 Mesh-Disk-Cache & Lightweight Large-Design-Review (`crates/hainbuch-core/src/disk_cache.rs`, `assembly.rs`)**: Inhaltsadressierter, gzip-komprimierter Disk-Cache (`~/.hainbuch-cad/mesh_cache/*.hmesh.gz`, atomar geschrieben) fuer `RenderMesh` + `MassProperties` sowie `AssemblyDocument::solve_and_build_lightweight(...)` inkl. Live-Checkbox **`Lightweight (LDR-Cache)`** im Baugruppen-Workspace (100% Disk-Cache-Treffer ohne erneutes OCCT-Rebuild/STEP-Parsing).
- **Pro-Surfacing & Komplexe 3D-Geometrie (`occt_bridge.cpp`, `eval.rs`, `session.rs`)**:
  - **`BoundaryPatchG2` mit echtem `GeomAbs_G1`-Stuetzflaechen-Anschluss** (`make_g1_boundary_patch_on_face`, `support_face_id` direkt im PropertyManager bindbar).
  - **`GuideLoft`** (`make_guide_loft_solid`): Variablen-Querschnitts-Loft entlang einer glatten 3D-$C^2$-Leitkurve inkl. axialer Torsion (`twist_deg`).
  - **`CurveDrivenPattern`** (`curve_driven_pattern_shape`): 3D-kurvengeführtes Muster entlang beliebiger 3D-Kurven mit optionaler Tangenten-Ausrichtung (`align_tangent`).
  - **`project_curve_on_face`** (`GeomAPI_ProjectPointOnSurf`): Analytische 3D-Kurvenprojektion auf beliebige B-Rep-Flaechen (Ebene, Zylinder, Kegel, B-Spline).
- **Eingebautes Git-PDM im rechten Aufgabenbereich (`crates/hainbuch-app/src/document/pdm.rs`, `ui/task_pane.rs`)**: Neuer 5. Task-Pane-Tab **`Versionen / Git-PDM`** mit 1-Klick-Repo-Initialisierung, Revisions-Commit + Tag (`Rev_A`, `Rev_B`), Revisionshistorie und **1-Klick-„3D-Diff“** gegen jeden beliebigen frueheren Git-Commit direkt im visuellen 3D-Diff-Viewport!
- **DIN 2605 / EN 10255 3D-Rohrleitungs-Routing (`crates/hainbuch-core/src/routing.rs`)**: Standard-Nennweiten `DN15`–`DN100` (`R = 1.5 * D`), exakte 3D-Tangentenboegen, hohler OCCT-B-Rep-Rohrkoerper (`FeatureKind::PipeRouting`, Ribbon `Rohrleitung`, MCP `pipe_routing`) sowie fertigungsreife **CNC-Rohrbieger-YBC-Biegeliste** (`PipeBendScheduleReport`) direkt im PropertyManager!
- **DE/EN-Lokalisierung & IPS-Einheiten-Durchgaengigkeit (`ui/dialogs.rs`, `workspaces/fem.rs`, `workspaces/assembly.rs`, `ui/property_manager.rs`)**: Live-`MMGS`/`IPS`-Ausgabe im Mess-Inspektor, Masseneigenschaften-Dialog & Baugruppen-Schwerpunkt sowie erweiterte zweisprachige `t(de, en)`-Abdeckung.
- **Code-Modularisierung & Verifikation (`bench28`, `bench29`)**: Auslagerung von 7.271 Zeilen Test-Suiten aus den 4 groessten Monolithen (`hainbuch-sketch/src/tests.rs`, `assembly_tests.rs`, `drawing_tests.rs`, `session_tests.rs`) plus 2 neue End-to-End-Benchmarks (`bench28` & `bench29`).

## [v10.0.0] - 2026-12-19

### Neu in v10.0.0 — Visueller 3D-Revisionsvergleich (Diff-Viewport), 1.000-Teile Baugruppen Frustum-Culling & LOD-Modus, Linux `.deb` + Signing-Hooks & Voll-Verifikation (Phase 5)
- **Visueller 3D-Geometrie-Revisionsvergleich (`crates/hainbuch-app/src/viewport/diff_overlay.rs`)**: Echter OCCT-Boolescher 3D-Diff im Live-GPU-Viewport (`Hinzugefuegt = Aktuell \ Baseline` in Gruen, `Entfernt = Baseline \ Aktuell` in Rot, `Unveraendert` in Neutralgrau) mit schwebendem Diff-HUD (Ebenen-Schalter, ΔVolumen, ΔMasse, Feature-Diff-Zaehler) — direkt aus dem `Auswerten`-Ribbon (`3D-Diff (Revision)...`) fuer `.hcad`, `.step`, `.iges` und `.brep` aufrufbar.
- **1.000-Teile Grossbaugruppen Frustum-Culling & Distanz-LOD (`crates/hainbuch-app/src/viewport/renderer.rs`, `workspaces/assembly.rs`)**: Exakte Gribb-Hartmann 6-Ebenen-Kamerapyramide (`FrustumPlanes::from_view_proj` + `aabb_visible`) und distanzabhaengiges Coarse-LOD-Batching (`build_culled_lod_assembly_batches` mit geteilter Einheitswuerfel-Proxy-Instanzierung in einem einzigen Draw-Call) inklusive Live-Telemetrie (`sichtbar / culled / LOD`) und Toggle-Steuerung im Baugruppen-Workspace (verifiziert fuer 1.000-Komponenten-Baugruppe in `<= 2` Draw-Calls).
- **Plattformuebergreifende Distribution & Signing-Hooks (`.github/workflows/build-windows.yml`)**: Natives Linux-`.deb`-Paket (`Hainbuch-CAD-Linux-x86_64.deb` mit `/opt/hainbuch-cad`, `/usr/bin`-Symlinks, `.desktop` & 512px PNG-Icon) zusaetzlich zum portablen `.tar.gz`, sowie optional Secret-gesteuerte macOS-Developer-ID-Signierung (`APPLE_SIGNING_IDENTITY`) und Windows-Authenticode-Signierung (`WIN_CERT_P12`) mit sauberem Fallback.
- **Abschluss-Benchmark (`bench27`) & `docs/ROADMAP.md`**: Vollstaendige End-to-End-Verifikation der Booleschen 3D-Diff-Volumenerhaltung (`Added + Unchanged == RevB`) und Roadmap-Abschluss `v8.1.0`–`v10.0.0`.

## [v9.0.0] - 2026-12-19

### Neu in v9.0.0 — Stahlbau-Schweisskonstruktionen (DIN/EN + Zuschnittliste), N-Koerper Coulomb-Kontakt-FEM, Grosse Verformung (`NLGEOM`) & Erweiterte Flaechenmodellierung (Phase 4)
- **Stahlbau / Schweisskonstruktionen (`crates/hainbuch-core/src/weldments.rs`)**: Neuer DIN/EN-Stahlprofil-Katalog (`EN 10365 IPE 80/100/120`, `HEA 100`, `EN 10219 SHS 40x40x3 / 60x60x4 / RHS 80x40x3 / Rohr 48.3x3.2`, `EN 10056 L 50x50x5`) mit exakter 3D-B-Rep-Erzeugung, automatischem 45°-Gehrungsschnitt (`miter_corners`) und gruppierter Werkstatt-Zuschnittliste (`compute_weldment_cut_list`: Stueckzahl, Laenge, Schnittwinkel, Einzel-/Gesamtmasse) — voll integriert in `FeatureKind::WeldmentFrame`, Ribbon (`Stahlbau`), PropertyManager-Zuschnittliste und MCP `cad_add_feature(type: "weldment_frame")`.
- **N-Koerper Baugruppen-Kontakt-FEM mit Coulomb-Reibung (`crates/hainbuch-core/src/fem_nonlinear.rs`, `fem.rs`)**: Neuer `ContactMode::FrictionalCompressionOnly { friction_mu }` (Active-Set Haft-/Gleit-Sekantenverfahren $|f_t| \le \mu f_n$) sowie vollautomatischer `solve_nbody_contact_fem` & `run_nbody_assembly_contact_analysis` ueber beliebig viele Baugruppen-Bauteile ($N \ge 2$) mit automatischer Interface-Erkennung — live im Baugruppen-Workspace und MCP `cad_assembly_run(run_nbody_contact: true, contact_mode: "frictional")`.
- **Geometrisch nichtlineare FEM (`NLGEOM` Total-Lagrangian)**: Neuer 3D-`Tet4`-Solver `solve_nlgeom_fem` & `run_nlgeom_analysis` mit exaktem Deformationsgradienten $F = I + \nabla_X u$, Green-Lagrange-Verzerrung $E = \frac{1}{2}(F^T F - I)$, 2. Piola-Kirchhoff-/Cauchy-Spannung und voller Tangentensteifigkeit $K_T = K_{\text{mat}}(u) + K_{\text{geo}}(S)$ inkl. geometrischer Membranversteifung — live im FEM-Workspace (`BackgroundWorker::submit_fem_nlgeom`) und MCP `cad_run_fem(analysis_type: "nlgeom")`.
- **Erweiterte Flaechenmodellierung im OCCT-Kernel (`occt_bridge.cpp`)**: Neue native B-Rep-Operationen `SurfaceTrim` (`trim_solid_by_plane`), `SurfaceExtend` (`extend_face_solid` inkl. TNP-Aufloesung & Repair-Wizard) und `BoundaryPatchG2` (`make_g2_boundary_patch` mit inneren $G^2$-Kuppel-Leitpunkten).
- **Verifikation (`bench25` & `bench26`)**: Real-World-Torture-Benchmarks fuer DIN/EN-Stahlrahmen + Zuschnittliste, `SurfaceTrim`/`SurfaceExtend`/`BoundaryPatchG2`, 3-Koerper-Coulomb-Haft-/Gleitkontakt, `NLGEOM`-Membranversteifung und komplexes STEP-AP242-Semantic-PMI-Round-Trip.

## [v8.3.0] - 2026-12-19

### Neu in v8.3.0 — Generation-Gesicherter Async-Worker, Interaktiver TNP-Reparatur-Assistent & FEM-Modularisierung (Phase 3)

- **Generation-gesicherter Hintergrund-Worker & Async-HLR-Zeichnung (`crates/hainbuch-app/src/document/worker.rs`, `app.rs`):**
  - Atomarer `AtomicU64`-Generation-Token für sofortiges Abbrechen veralteter Hintergrund-Aufträge ohne Race Conditions sowie neue nicht-blockierende Hintergrund-Pipeline `submit_drawing_generation` für OCCT-HLR-Zeichnungen (verifiziert durch `worker_generation_token_cancels_stale_jobs_and_completes_async_hlr_drawing`).
- **Interaktiver TNP-Referenz-Reparatur-Assistent (`document.rs`, `ui/property_manager.rs`):**
  - `PartDocument::repair_broken_reference(...)` bindet fehlende oder mehrdeutige Flächen-/Kantenreferenzen (`MissingReference`, `AmbiguousReference`, `ReferenceUncertain`) mit 1 Klick im PropertyManager auf neu gewählte 3D-Geometrie um, bereinigt veraltete Signaturen/TNP-Bindungen und baut das Modell sauber neu auf (verifiziert durch `tnp_repair_wizard_rebinds_broken_fillet_and_shell_cleanly`).
- **Architektur-Modularisierung (`crates/hainbuch-core/src/fem_nonlinear.rs`):**
  - Saubere Extraktion der nichtlinearen J2-Elastoplastizitäts- und Mehrkörper-Kontakt-Solver (~940 LOC) aus `fem_physics.rs` in ein dediziertes Modul `fem_nonlinear.rs` bei 100 % API-Kompatibilität.

## [v8.2.0] - 2026-12-19

### Neu in v8.2.0 — Interaktives WYSIWYG-2D-Zeichnungsblatt & Live-3D-MBD-PMI-Viewport-Overlay (Phase 2)

- **Interaktives WYSIWYG-2D-Zeichnungsblatt (`crates/hainbuch-app/src/workspaces/drawing.rs`):**
  - Direkte Prioritäts-Selektion & 0,5-mm-Raster-Verschiebung (`SheetDragTarget`) für **Maßtexte**, **Bezugszeichen (`[A]`)**, **ISO-2553-Schweißsymbole** und **Ansichten** mit 60+ FPS.
  - **HLR-Endpunkt- & Mittellinien-Fang (`snap_sheet_to_hlr_or_centerline`)** beim interaktiven 2-Punkt-Bemaßen inklusive blauem Fang-Ring im Vorschau-Cursor.
  - Vollständige Live-Darstellung von **ISO-128-Mittellinien**, **Lochkreisen (`LK D...`)** und **ISO-2553-Schweißsymbolen** direkt im interaktiven 2D-Blatt.
- **Live-3D-MBD-PMI-Viewport-Overlay (`crates/hainbuch-app/src/viewport/pmi_overlay.rs`):**
  - Projiziert ISO-GPS-Bezugszeichen (`[A]`, `[B]`) und GD&T-Toleranzrahmen (`[SYM | 0.020 | A]`) direkt auf ihre zugeordneten 3D-B-Rep-Flächen im Live-3D-Viewport — 1:1 konsistent zum nativen OCCT-XCAF-STEP-AP242-Export (`3D PMI / MBD Annotationen` im Ansichts-Menü umschaltbar).

## [v8.1.0] - 2026-12-19

### Neu in v8.1.0 — Vollständige Desktop-GUI-Parität für alle v6.5–v8.0-Engines (Phase 1)

- **Multiphysik-FEM-Workspace & Hintergrund-Worker (`crates/hainbuch-app/src/document/worker.rs`, `workspaces/fem.rs`, `app.rs`):**
  - Direkte Desktop-GUI-Auswahl und nicht-blockierende Hintergrund-Ausführung aller 5 FEM-Physikmodi: **Linear-Statik**, **3D-Wärmeleitung (Thermik)**, **Gekoppelte 3D-Thermo-Mechanik**, **Nichtlineare J2-Elastoplastizität (Newton-Raphson)** mit interaktivem **Last-Verschiebungs-Diagramm** und **Lineares Eigenwert-Beulen** inkl. Abbrechen-Steuerung.
- **Blech-PropertyManager-Parität (`crates/hainbuch-app/src/ui/property_manager.rs`):**
  - Interaktive Editoren für **180°-Umschläge (Hems)**, **Z-Abkröpfungen (Jogs)** und **DIN-6935-Werkstoff-/V-Gesenk-Vorlagen** (`S235`, `1.4301`, `AlMg3`, `CuZn37`).
- **Flächenmodellierung im Ribbon & Live-Preview (`feature_cmd.rs`, `ribbon.rs`):**
  - Direkte Ribbon-/Menü-Befehle und Live-Geistervorschau für **`SurfaceKnit`** (`Flaechen-Knit`) und **`RuledSurface`** (`Regelflaeche`).
- **Zeichnungs- & Baugruppen-GUI-Parität (`workspaces/drawing.rs`, `workspaces/assembly.rs`):**
  - Interaktive Zeichnungs-Leiste für **ISO-2553-Schweißsymbole**, **3D-assoziative Maße** (inkl. `[VERWAIST]`-Indikator), **Stufenschnitt** & **Bruchansicht** sowie Baugruppen-Panels für **Top-Down `InContextLink`s** und **2-Körper-Kontakt-FEM** (`Bonded` / `Druckkontakt` + Schraubenvorspannkraft).

## [v8.0.0] - 2026-12-19

### Neu in v8.0.0 — Natives OCCT XCAF STEP-AP242 Semantic PMI, Surfacing (`SurfaceKnit`/`RuledSurface`), Blech-Umschlag/-Abkröpfung & Live-GPU-Zebra-/Krümmungsanalyse

- **Natives OCCT `XCAFDoc_DimTolTool` STEP-AP242 Semantic PMI (`occt_bridge.cpp`, `hainbuch-kernel`, `drawing.rs`):**
  - Echte ISO-10303-242-Semantik-Entities (`FLATNESS_TOLERANCE`, `PERPENDICULARITY_TOLERANCE`, `PARALLELISM_TOLERANCE`, `POSITION_TOLERANCE`, `CONCENTRICITY_TOLERANCE`, `CIRCULAR_RUNOUT_TOLERANCE`, `DATUM`) werden über OCCT `XCAFDoc_DimTolTool` + `STEPCAFControl_Writer::SetDimTolMode(Standard_True)` direkt an B-Rep-Flächen im STEP-`DATA;`-Abschnitt eingebettet (inkl. ISO-16792-`.pmi.json`-Sidecar und vollständiger Geometrie-Roundtrip-Verifikation).
- **Erweiterte Flächenmodellierung (`SurfaceKnit` & `RuledSurface`):**
  - Parametrisches **`FeatureKind::SurfaceKnit`** (`BRepBuilderAPI_Sewing` + wasserdichte Solid-Rekonstruktion) und **`FeatureKind::RuledSurface`** (abwickelbare Regelflächen-Volumenkörper/-Schalen via `BRepOffsetAPI_ThruSections(ruled=true)`) durchgängig in Kernel, Core, PropertyManager, Web-Security und MCP `cad_add_feature`.
- **Blechkonstruktion: 180°-Umschlag (`SheetHemSpec`) & Z-Abkröpfung (`SheetJogSpec`):**
  - Vollständige 3D-B-Rep-Erzeugung und exakte DIN-6935-2D-Abwicklung (`FlatPattern2D`) mit Laser-DXF-/SVG-Biegelinien (`UMSCHLAG 180.0 deg` & doppelte `KROEPFUNG 1/2`-Biegelinien) in `sheet_metal.rs` und MCP `cad_sheet_metal`.
- **Live-GPU-Class-A-Flächendiagnose (`DisplayMode::ZebraStripes` & `DisplayMode::CurvatureAnalysis`):**
  - Hardware-WGSL-Fragment-Shader für Echtzeit-**Zebrastreifen** (`reflect(-v, n)` für $G^0/G^1/G^2$-Stetigkeitsprüfung) und **Krümmungsanalyse-Heatmap** (`dpdx(n)/dpdy(n)`), direkt umschaltbar in Heads-Up-Toolbar, Ansichts-Menü und Ribbon (naga-verifiziert).
- **Verifikation:** Neue Engineering-Benchmark `bench24_v8_native_ap242_xcaf_pmi_surfacing_and_sheet_metal_hem_jog` sowie Kernel-Tests für XCAF-AP242-PMI, `knit_sew` & `make_ruled_surface`.

## [v7.3.0] - 2026-12-19

### Neu in v7.3.0 — Nichtlineare J2-Elastoplastizität & Mehrkörper-Baugruppen-Kontakt-FEM

- **Nichtlineare J2-von-Mises-Elastoplastizität (`crates/hainbuch-core/src/fem_physics.rs`, `fem.rs`, `hainbuch-agent`):**
  - Vollständiger 3D-Elastoplastizitäts-Solver (`solve_elastoplastic_fem`, `run_elastoplastic_analysis`) mit bilinearem isotropem Verfestigungsgesetz ($E_t$, $H = E_t E / (E - E_t)$), exaktem Simo-Hughes-Radial-Return-Mapping (`j2_radial_return`) mit konsistenter algorithmischer Tangentensteifigkeit $D_{\text{alg}}$, inkrementellem Load-Stepping (`load_disp_curve`) und Newton-Raphson-Iterationen über direkten Sparse-$LDL^T$-Solver.
  - Direkt über MCP `cad_run_fem(analysis_type: "elastoplastic", tangent_modulus_ratio, num_load_steps)` abrufbar.
- **Mehrkörper-Baugruppen-Kontakt-FEM (`solve_multibody_contact_fem`, `run_multibody_contact_analysis`):**
  - 3D-Mehrkörper-Kontakt-FEM über zwei gepaarte B-Rep-Volumenkörper mit `ContactMode::Bonded` (voll gekoppelt) und `ContactMode::FrictionlessCompressionOnly` (Active-Set-Druckkontakt, der unter Zug vollständig abhebt) inklusive Schrauben-Vorspannkraft (`bolt_pretension_n`), übertragener Normalkraft und mittlerer Flächenpressung (MPa).
- **Verifikation:** Analytische Unit-Tests (`elastoplastic_j2_uniaxial_bar_matches_exact_bilinear_hardening`, `multibody_contact_transfers_compression_and_releases_tension`), Engineering-Benchmark `bench23_elastoplastic_j2_and_multibody_contact_fem` sowie MCP-Schema-/Laufzeit-Test.

## [v7.2.0] - 2026-12-19

### Neu in v7.2.0 — Interaktives 3D-Baugruppen-Mate-Picking & Baugruppen-Konfigurationen

- **Interaktives 3D-Flächen-Mate-Picking (`crates/hainbuch-core/src/assembly.rs`, `hainbuch-app/src/workspaces/assembly.rs`):**
  - Exaktes Möller-Trumbore-Ray-Triangle-Picking (`pick_assembly_face_ray`) direkt im Hardware-3D-Baugruppen-Viewport mit 3D-projiziertem `A`-Marker und automatischer geometrischer Mate-Ableitung (`infer_mate_from_picked_faces`: `Zylinder+Zylinder -> Konzentrisch`, `Ebene+Ebene -> Deckungsgleich`, `Zylinder+Ebene -> Senkrecht` inkl. lokaler `MateAnchor`-Transformation).
  - Vollständig über Desktop-Toggle `3D-Mate-Picking` und MCP `cad_assembly_run(pick_mate_faces)` steuerbar.
- **Baugruppen-Konfigurationen (`AssemblyConfiguration`):**
  - Snapshot, Umschaltung und Löschen benannter Baugruppen-Varianten (Komponenten-/Mate-Unterdrückung, Mate-Werte & Explosionsfaktor) direkt im Desktop-Baugruppen-Header und via MCP (`save_configuration` / `activate_configuration`).
- **Verifikation:** Neue Engineering-Benchmark `bench22_assembly_configurations_and_3d_mate_anchor_picking` sowie Ray-Picking-Unit-Test `assembly_ray_pick_and_smart_mate_inference`.

## [v7.1.0] - 2026-12-19

### Neu in v7.1.0 — 3D-Assoziative Zeichnungsmaße, Automatische Mittellinien/Lochkreise & ISO-2553-Schweißsymbole

- **3D-Assoziative Zeichnungsbemaßung (`AssociativeDimTarget` in `drawing.rs`):**
  - Verifizierte Fertigungsmaße können direkt an 3D-Geometrie verankert werden (`BboxSpan`, `CylinderDiameter`, `FaceToFaceDistance`); bei jeder 3D-Änderung aktualisieren sich Maßwert und 2D-Blattkoordinaten automatisch, während gelöschte Referenzen explizit als `orphaned` (`[VERWAIST]`, Bernstein-Warnfarbe) markiert werden.
- **Automatische ISO-128-Mittellinien & Lochkreise (`CenterlineMark`, `PitchCircleMark`):**
  - Automatische Erkennung achsparalleler Bohrungen/Zylinder pro Ansicht mit Strichpunkt-Mittelkreuzen sowie automatischer Cluster-Erkennung von Bohrungsmustern (`≥ 3` ko-radiale Bohrungen → Lochkreis `LK Ø... (Nx)`) konsistent in **SVG**, **PDF** und **DXF** (eigener Layer `CENTERLINES`).
- **ISO-2553-Schweißsymbole (`WeldSymbolCallout`):**
  - Vollständige Schweißnaht-Annotation (`Fillet`/Kehlnaht, `VGroove`, `Bevel`, `UGroove`, `PlugSlot`, `Seam`) mit Nahtdicke `a`/`z`, Länge, Umlaufkreis, Baustellenfähnchen, Gegenseite und ISO-4063-Prozessnummer (z. B. `135` MAG / `141` WIG) in **SVG**, **PDF**, **DXF** (`WELDS`-Layer) und MCP `cad_drawing_annotate`.
- **Verifikation:** Neue Engineering-Benchmark `bench21_associative_drawing_dims_centerlines_and_iso2553_welds`.

## [v7.0.0] - 2026-12-19

### Neu in v7.0.0 — Live AI Bridge (`--connect`), 3MF, URDF-Robotik, Stufenschnitte/Bruchansichten & STEP AP242 PMI

- **Live-MCP-Bridge (`hainbuch-mcp --connect [PATH]`):**
  - Neuer ergonomischer `--connect` / `--connect=<PATH>`-CLI-Schalter verbindet KI-Agenten unmittelbar mit der laufenden `Hainbuch CAD.app` über den atomaren `live_sync`-Kanal für Echtzeit-3D-Viewport-Updates.
- **3MF-Export für Additive Fertigung (`crates/hainbuch-core/src/export_3mf.rs`):**
  - Normkonformer **3MF Core 1.2.3** OPC-ZIP-Exporter (`[Content_Types].xml`, `_rels/.rels`, `3D/3dmodel.model` mit `unit="millimeter"`, `<basematerials>`-sRGB-Materialfarbe, `<vertices>`, `<triangles>`, `<build>`), angebunden in Desktop (`Datei -> Exportieren -> 3MF`), `cad_export(format: "3mf")` und `hainbuch-cli export *.3mf`.
- **URDF-Robotik-Export (`crates/hainbuch-core/src/assembly.rs`, `cad_assembly_run`):**
  - Exportiert gelöste 6-DOF-Baugruppen direkt als gültige ROS/MuJoCo/Isaac-**URDF-XML** (SI-Einheiten Meter & Kilogramm) inklusive exakter OCCT-Masse, Schwerpunkt, Trägheitstensor, Begleit-STL-Meshes (`scale="0.001 0.001 0.001"`) und zyklenfreiem kinematischem Joint-Baum (`revolute`, `prismatic`, `fixed` direkt aus `AssemblyMate`).
- **Zeichnungen 2.1 — Stufenschnitte (`STUFENSCHNITT`) & Bruchansichten (`BRUCHANSICHT`) (`crates/hainbuch-core/src/drawing.rs`):**
  - `OffsetSectionSpec` schneidet den OCCT-B-Rep-Körper über mehrere parallele Schnittebenen zu einer kombinierten Stufenschnitt-Ansicht; `BrokenViewSpec` komprimiert lange Wellen/Profile geometrisch mit normgerechten ISO-128-Zickzack-Bruchlinien — konsistent in SVG, PDF, DXF und `cad_drawing_annotate`.
- **STEP AP242 (`AP242DIS`) + ISO-16792-PMI-Export (`crates/hainbuch-kernel`, `drawing.rs`, `hainbuch-app`, `hainbuch-agent`):**
  - Neuer OCCT-AP242-Writer (`BrepSolid::export_step_ap242` mit `write.step.schema = AP242DIS`) plus eingebetteter ISO-16792-PMI-Block und strukturierte `.pmi.json`-Sidecar-Datei (GD&T-Rahmen, Bezüge, ISO-286-Passungen, Gewinde) in Desktop, `cad_export(format: "step_ap242")` und `hainbuch-cli export --ap242`.
- **Verifikation:** Neue End-to-End-Benchmark `bench20_v7_full_industrial_formats_3mf_urdf_ap242_pmi_and_drawing_views` sowie Unit-Tests für `--connect`, `3MF`, `URDF`, `AP242DIS` und Stufenschnitt/Bruchansicht.

## [v6.5.0] - 2026-12-19

### Neu in v6.5.0 — Industrial FEM: Gekoppelte Thermo-Mechanik & NAFEMS-Verifikations-Benchmarks

- **Gekoppelte 3D-Thermo-Mechanik-FEM (`crates/hainbuch-core/src/fem_physics.rs`, `fem.rs`, `hainbuch-agent`):**
  - Neuer `solve_coupled_thermomechanical`-Solver auf konformen `Tet4`-Netzen: 3D-Stationäre Wärmeleitung ($T(x,y,z)$ via Sparse $LDL^T$) gekoppelt in isotrope Wärmedehnung ($\varepsilon_{\text{th}} = \alpha (T - T_{\text{ref}}) I$), konsistente äquivalente thermische Knotenkräfte $f_{\text{th}} = \sum_e V_e B_e^T D \varepsilon_{\text{th}}$, Sparse-$LDL^T$-Verschiebungslösung sowie exakte mechanische Cauchy-/von-Mises-Spannungsauswertung $\sigma = D (B u - \varepsilon_{\text{th}})$.
  - Werkstoffbibliothek (`MaterialKind`) erweitert um isotrope Wärmeausdehnungskoeffizienten `thermal_expansion_per_k()` ($\alpha$) und Wärmeleitfähigkeiten `thermal_conductivity_w_mk()` ($k$) für alle 11 Industriewerkstoffe.
  - Vollständig über `run_thermomechanical_analysis` und MCP `cad_run_fem` (`analysis_type: "thermomechanical"`, `ref_temp_c`, `alpha_per_k`) nutzbar.
- **Offizielle NAFEMS-Verifikations-Benchmarks (`crates/hainbuch-core/tests/engineering_benchmarks.rs`):**
  - `bench18_nafems_t1_thermal_and_coupled_thermomechanical_benchmark`: Verifiziert exakten 3D-Fourier-Wärmestrom, Robin-Konvektions-Wandtemperatur, freie & axial eingespannte Wärmedehnung ($\Delta L = \alpha \Delta T L$, $\sigma_{xx} = -E \alpha \Delta T$) sowie konforme B-Rep-Thermo-Mechanik.
  - `bench19_nafems_le_cantilever_elasticity_and_fv_modal_benchmark`: Verifiziert quadratische konforme `Tet10`-Kragträger-Durchbiegung gegen exakte Timoshenko-Balkentheorie (`< 6%`) sowie die erste Biegeeigenfrequenz gegen exakte Euler-Bernoulli-Eigenfrequenz (`< 8%`).

## [v6.4.0] - 2026-12-19

### Neu in v6.4.0 — Large Assemblies: Live GPU-Instancing & Top-Down In-Context References

- **Live Hardware GPU-Instancing (`crates/hainbuch-app/src/viewport/renderer.rs`, `workspaces/assembly.rs`):**
  - Neuer `vs_instanced` WGSL-Vertex-Entrypoint (geteilt mit dem Studio-PBR-Fragment-Shader) + `instanced_mesh_pipeline` & `instanced_transparent_pipeline` mit `VertexStepMode::Instance` (`InstanceRaw`).
  - Content-adressierte Geometrie-Deduplizierung (`geometry_key` + geteiltes `Arc<RenderMesh>` in `hainbuch-core::assembly`) gruppiert identische Bauteile und lineare/kreisförmige Normteil-Muster (z. B. 20× DIN 912 Schrauben) in **einen einzigen GPU-`draw_indexed(0..idx, 0, 0..N)`-Aufruf** und eliminiert redundante OCCT-Tessellierungen auf der CPU.
  - Live-Instancing-Telemetrie (`GPU-Instancing: N Inst. -> M Draw-Calls (K gespart)`) direkt im Baugruppen-Viewport und in `cad_assembly_run`.
- **Top-Down In-Context Baugruppen-Referenzen (`crates/hainbuch-core/src/assembly.rs`, `hainbuch-agent`):**
  - Neue `InContextLink` / `InContextSource` (`GlobalParam`, `FeatureDimension`, `BboxSizeX/Y/Z`, `BboxMin*`, `BboxMax*`) mit deterministischer topologischer Auflösung (Kahn-Algorithmus) und Zykluserkennung vor dem Baugruppen-Rebuild (`solve_and_build`).
  - Vollständig über `cad_assembly_run` (`in_context_links`) für KI-Agenten steuerbar inkl. Rückgabe aller aufgelösten Verknüpfungen (`in_context_resolved`).
- **Verifikation:** Neue Engineering-Benchmark `bench17_top_down_in_context_assembly_and_instanced_fasteners` sowie Unit- & Naga-Shader-Tests für GPU-Instancing und Top-Down-Ketten/Zyklen.

## [v6.3.0] - 2026-12-19

### Added
- **Stage 1 Industrial B-Rep — Variable-Radius Fillets (`R1 -> R2`) & Multi-Thickness Shell:**
  - **OpenCASCADE Kernel (`occt_bridge.cpp`, `hainbuch-kernel`):** Added `BrepSolid::variable_fillet` (`BRepFilletAPI_MakeFillet::Add(r1, r2, edge)`) and `BrepSolid::multi_thickness_shell` (`BRepOffset_MakeOffset::Initialize` + `AddFace` + `SetOffsetOnFace`) with full OCCT `BRepTools_History` recording and strict input validation.
  - **Parametric Core (`document.rs`, `eval.rs`):** Extended `FeatureKind::Fillet` with backwards-compatible `radius_end_mm: Option<f64>` and `FeatureKind::Shell` with `face_thickness_overrides: Vec<(u32, f64)>`.
  - **Desktop UI (`property_manager.rs`):** Added Variable Radius (`R1 -> R2`) toggle & bidirectional unit input on `Fillet`, and interactive per-face Multi-Thickness override controls on `Shell`.
  - **MCP (`mcp.rs`, `session.rs`):** Exposed `radius_end_mm` on `fillet` and `face_thickness_overrides` on `shell` in `cad_add_feature` & `cad_edit_feature`.
  - **Verification (`engineering_benchmarks.rs`):** Added `bench16_variable_radius_fillet_and_multi_thickness_shell_step_roundtrip` plus kernel & MCP tests.

---

## [v6.2.1] - 2026-12-19

### Fixed
- **Strict Shared Engineering Input Validation & Parameter Separation (`crates/hainbuch-core/src/verify.rs`):**
  - Replaced ad-hoc `unwrap_or` fallbacks across `bracket`, `housing`/`enclosure`, `shaft`, and `flange` branches with shared `validate_required_dim` / `validate_optional_dim` validators rejecting `NaN`, `Inf`, negative, zero, and out-of-range values consistently.
  - Separated `EngineeringDesignPlan` into `approved_parameters`, `derived_parameters`, and `suggested_defaults` so provisional fallback suggestions for missing dimensions never leak into `approved_parameters`, `computed_parameters`, or `verification_spec`.
  - Explicitly disclosed FEM `grid_resolution` clamping (`[4, 24]`) in verification check details, remediation hints, and `WARN` status across Static, Thermal, and Buckling FEM verification.
- **Canonical Geometric TNP Edge Ordering & Split-Face Resolution Policies (`crates/hainbuch-kernel`, `crates/hainbuch-core/src/tnp.rs`, `eval.rs`):**
  - Extended `EdgeFaceAdjacency` with exact OCCT 3D edge midpoint `(x, y, z)` and arc length (`occt_bridge.cpp`), sorting multi-edge face-pair intersections canonically by quantized geometry instead of OCCT traversal order.
  - Added `TnpResolutionPolicy` (`ExactOne`, `AllDescendants`, `RequireUserSelection`) and `resolve_face_with_policy`, wired into `eval.rs::resolve_faces_for_feature` so split parent faces flag `ambiguous` for single-face references instead of silently applying to arbitrary splits.
- **Exact 2D Profile Crossing & Self-Intersection Detection (`crates/hainbuch-core/src/eval_profiles.rs`):**
  - Added exact 2D segment-segment intersection (`segments_intersect_2d`), self-intersection detection (`polygon_has_self_intersection`), and cross-boundary intersection checks (`polygons_boundaries_intersect`) so overlapping/bowtie contours are rejected cleanly rather than misclassified as nested holes.
- **Global Assembly Security Budgets, Nesting Depth & Symlink Protection (`crates/hainbuch-web/src/security.rs`):**
  - Enforced `MAX_ASSEMBLY_NESTING_DEPTH = 8`, cumulative global assembly budgets (`<= 128` components, `<= 256` mates, `<= 1024` features, `<= 4096` sketch entities, `<= 1024` pattern instances), and `MAX_IMPORTED_FILE_BYTES = 64 MiB`, verified with depth-bomb, cumulative-budget, and symlink-escape unit tests.
- **MCP / Session Doc Comment Sync (`crates/hainbuch-agent`):**
  - Updated remaining stale `28 tools` comments in `mcp.rs` and `session.rs` to `33` and extended `docs_consistency.rs` to enforce `mcp.rs` and `session.rs` doc comments in CI.

---

## [v6.2.0] - 2026-12-19

### Added
- **Deterministic Engineering Verification & Design Planning Engine (`crates/hainbuch-core/src/verify.rs`):**
  - Added `verify_part_engineering(doc, spec, deflection)` performing independent, from-scratch verification of rebuild health, B-Rep topology & watertightness (zero slivers), volume/mass/bounding-box tolerances, DFM wall/hole rules, closed-loop STEP AP214 round-trip fidelity, ISO 286-1:2010 fits, and optional Static / Thermal / Buckling FEM acceptance criteria, returning a SHA-256-fingerprinted `PASS`/`WARN`/`FAIL` report with actionable remediation hints.
  - Added `plan_engineering_design(req)` for deterministic requirements validation (conflict & missing-spec detection, DIN/ISO parameter computation, modeling steps, and auto-generated `EngineeringSpec`).
- **Industrial CAD Engineering Benchmark Corpus (`crates/hainbuch-core/tests/engineering_benchmarks.rs`):**
  - Added 15 end-to-end mechanical engineering verification benchmarks covering DIN Flange DN110 (analytical volume + STEP round-trip), Stepped Transmission Shaft (analytical volume + CoG symmetry), Thin-Walled Shelled Enclosure, DIN 6935 Sheet-Metal Bracket + Laser-DXF, 3D B-Spline Swept Hydraulic Pipe, Conic Transition Nozzle, all 6 DIN/ISO Toolbox standards, BREP/IGES/STEP/glTF fidelity, Nested-Contour TNP Stress Resize, Analytical Multiphysics FEM (Static + Thermal + Buckling), ISO 286-1:2010 fit tables, 6-DOF Assembly + XCAF STEP, ISO 216 Drawing HLR + SHA-256 approval invalidation, closed-loop Plan->Model->Verify, and negative out-of-spec rejection.
- **AI-Native Engineering MCP Tools & CLI (`crates/hainbuch-agent`, now 33 MCP tools):**
  - Added `cad_plan_engineering_design` (Tool 32) and `cad_verify_engineering` (Tool 33) to `hainbuch-mcp`, plus `hainbuch-cli verify` for CI/CD and shell pipelines.
- **Automated Release Metadata & Docs Consistency CI Guard (`crates/hainbuch-agent/tests/docs_consistency.rs`):**
  - Enforces a single version & tool-count source of truth across `Cargo.toml`, `installer/hainbuch-cad.nsi`, `CHANGELOG.md`, `README.md`, `AGENTS.md`, `docs/AI_AGENT_GUIDE.md`, `crates/hainbuch-agent/src/lib.rs`, and `mcp::tool_definitions()`.

### Fixed
- **Sub-Micron Analytical Bounding Boxes in OpenCASCADE Kernel (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`):**
  - Replaced loose `BRepBndLib::Add` with exact `BRepBndLib::AddOptimal(..., Standard_False, Standard_False)` in `compute_mass_properties`, eliminating control-polygon and triangulation bounding-box inflation (e.g., 5.76 mm drift on 3D B-Spline pipes and 0.21 mm on flanges reduced to `0.0000 mm` across STEP round-trips).

### Refactored
- **Targeted Codebase Modularization:**
  - Extracted Web API DoS caps & path sandboxing from `crates/hainbuch-web/src/main.rs` into `crates/hainbuch-web/src/security.rs` with dedicated unit tests.
  - Extracted 2D profile polygonization, even-odd containment nesting, TNP-preserving nested extrusion, and sweep spine extension from `crates/hainbuch-core/src/eval.rs` into `crates/hainbuch-core/src/eval_profiles.rs`.

---

## [v6.1.1] - 2026-12-19

### Fixed
- **Cross-Platform Linux OCCT 7.6 `tnp_seq7` Test (`crates/hainbuch-core/tests/tnp_edit_sequences.rs`):**
  - Changed `tnp_seq7_configuration_switch_preserves_tnp_shell_and_fillet` to fillet a vertical `Side`-`Side` edge instead of a `CapTop` edge, eliminating the G1-tangent shell singularity when removing `CapTop` on Linux OCCT 7.6.
- **Live Multiphysics FEM & MCP Schema (`crates/hainbuch-core/src/fem.rs`, `fem_physics.rs`, `fem_direct.rs`, `crates/hainbuch-agent/src/mcp.rs`, `session.rs`):**
  - Updated `cad_run_fem` MCP schema with `analysis_type`, `hot_temp_c`, `cold_temp_c`, `conductivity_w_mk`, and `num_modes`, and enforced strict `analysis_type` validation (`"static" | "thermal" | "buckling"`).
  - Wired explicit `fixed_face_ids` / `load_face_ids` into `run_thermal_analysis` and `run_buckling_analysis`, compacted orphan `$Nodes` and degenerate tets out of Gmsh MSH2 meshes, tightened boundary-side tolerance from 4% to 0.1% (capped at 0.05 mm), excluded overlapping fixed nodes from load/hot boundaries before force division, and rejected non-finite forces/temperatures and identical thermal sides.
  - Fixed Krylov buckling candidate truncation so `rel_eig_res <= 0.25` filtering runs *before* taking `target_modes`.
  - Enforced strict SPD (`is_spd()`) verification across `fem.rs` (no PCG fallback on indefinite stiffness matrices), `fem_direct.rs` modal analysis, and `fem_physics.rs` thermal/buckling solves.
  - Validated inline `compare_doc` in `cad_diff_models` via `PartDocument::from_json_str`.
- **Desktop Plane Auto-Hide UX & Fail-Closed DAG Guard (`crates/hainbuch-app/src/app.rs`):**
  - Removed unintended plane auto-hide on plain 3D selection clicks (preserving overlapping plane Tab/Click cycling and user-enabled planes without Undo mutations).
  - Captured `push_undo_atomic()` *before* `isolate_standard_plane_visibility` in `create_new_sketch_on_plane` / `_ref_plane` / `_face_id` so Undo cleanly restores previous plane visibility.
  - Hardened `change_sketch_plane` to fail closed when a target `face_id` has no valid TNP provenance entry.
- **Complete TNP Propagation, Canonical Non-Finite Cache Hashing, XCAF & Web DoS Caps:**
  - Propagated per-op TNP inside `extrude_profiles_nested`, `BooleanCombine`, `SweepProfile`, `SheetMetal`, and `FillPatch` (`crates/hainbuch-core/src/eval.rs`).
  - Added non-finite float tagging (`NaN`, `+Inf`, `-Inf`) in `part_content_key` (`crates/hainbuch-core/src/cache.rs`) so non-finite floats never collide with `null`.
  - Added `comp_label.IsNull()` and `added_count == 0` guards in `write_assembly_step_builder` (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`).
  - Extended Web API DoS caps (`crates/hainbuch-web/src/main.rs`) to cover `SheetMetal.flanges`, `Sketch3D`, `SweepProfile`/`SweepPipe` spines, linear/circular pattern counts, and `/api/sketch/solve` + `/api/sketch/op`.

---

## [v6.1.0] - 2026-12-19

### Added
- **Live Multiphysics FEM (3D Thermal Conduction & Linear Buckling in `fem.rs` + MCP `cad_run_fem`):**
  - Added `hainbuch_core::fem::run_thermal_analysis` and `hainbuch_core::fem::run_buckling_analysis` using Gmsh conformal `Tet4` meshing + `fem_physics` Direct Sparse $LDL^T$ / Krylov Rayleigh-Ritz solvers.
  - Wired `analysis_type: "thermal" | "buckling"` directly into MCP `cad_run_fem` (`crates/hainbuch-agent/src/session.rs`).

### Fixed
- **TNP & Error-Restore Completeness (`crates/hainbuch-core/src/eval.rs`):**
  - Wired `SplitFace` and `TextEngrave` through `resolve_faces_for_feature` so TNP-bound face references resolve via OCCT `BRepTools_History` first.
  - Replaced all 9 remaining `set_solid` error-fallback arms (`LoftConic`, `RevolveBoss`, `RevolveCut`, `SweepPipe`, `Rib`, `MultiSketchLoft`, `ImportedStep`, `Groove`) with `apply_boolean_or_restore` / `restore_solid_unchanged` so failed operations never corrupt `TnpRegistry`.
- **Deterministic SHA-256 B-Rep Cache (`crates/hainbuch-core/src/cache.rs`):**
  - Replaced `serde_json::to_string` with key-sorted canonical JSON serialization (`write_canonical_json`) so `HashMap` fields never cause spurious cache misses across processes.
- **Web API DoS Caps, Zero Sheet-Metal Panics, DAG Guard & C++ Null Guards:**
  - Enforced feature (`<= 256`), spline (`<= 512`), sheet-hole (`<= 512`), FillPatch (`<= 512`), assembly component (`<= 128`), and mate (`<= 256`) DoS caps on `POST /api/doc` and `POST /api/assembly` (`crates/hainbuch-web/src/main.rs`).
  - Eliminated all 12 production `.unwrap()` calls in `crates/hainbuch-core/src/sheet_metal.rs` (proper `Result` propagation).
  - Added DAG ordering check in `HainbuchCadApp::change_sketch_plane` preventing re-hosting an earlier sketch onto a downstream solid face (`crates/hainbuch-app/src/app.rs`).
  - Added `curve.IsNull()` guards before `curve->D1(...)` in `crates/hainbuch-kernel/cpp/occt_bridge.cpp`.

### Removed
- **Dead-Code Purge & Strict Compiler Enforcement:**
  - Removed drifted, zero-caller `crates/hainbuch-core/src/feature_meta.rs`.
  - Stripped all 5 file-wide `#![allow(dead_code)]` pragmas (`gestures.rs`, `heads_up.rs`, `breadcrumbs.rs`, `manager_tabs.rs`, `task_pane.rs`) and all 4 `#[allow(unused_imports)]` in `viewport/mod.rs`, removed dead enum variants (`ConfigManagerAction::Toast`, `TaskPaneAction::Toast`), and gated test-only helpers behind `#[cfg(test)]`.

---

## [v6.0.2] - 2026-12-19

### Fixed
- **Cross-Platform CI (`tnp_seq7` on Linux OCCT 7.6 & macOS OCCT 7.9):** Updated `tnp_seq7_configuration_switch_preserves_tnp_shell_and_fillet` to use valid inward-offset geometry (`Fillet radius_mm = 4.0`, `Shell thickness_mm = 2.0`, so inner offset radius `+2.0 mm > 0`).
- **Desktop PropertyManager & UX Polish:**
  - Clearing stale `edge_signatures` / `face_signatures` when updating `Fillet`, `Chamfer`, `AsymmetricChamfer`, or `Shell` selections in `PropertyManager` so edits never snap back to old geometry.
  - Auto-hiding unselected standard planes once the user picks a plane or face (`isolate_standard_plane_visibility`), automatically re-showing `Vorne / Oben / Rechts` when picking another plane or swapping sketch planes.
- **Cosmetic `Thread`/`Knurl` TNP Protection (`eval.rs`):** Cosmetic (`modeled_3d == false`) or failed `Thread`/`Knurl` features now call `restore_solid_unchanged` instead of bumping `solid_generation` and corrupting `TnpRegistry`.
- **FEM Direct Sparse $LDL^T$ & Krylov Buckling Hardening (`fem.rs`, `fem_direct.rs`, `fem_physics.rs`):**
  - `solve_pcg_linear` rejects non-finite matrix entries instead of filtering them and enforces strictly positive pivots via `solve_sparse_ldlt_spd`.
  - `solve_linear_buckling` guards empty initial Krylov basis, uses scale-relative Jacobi/positive thresholds, and verifies Ritz eigenpair residuals.
- **Standard & Security Edge Cases:**
  - Exact ISO 286-1 odd-IT `JS`/`js` inward rounding (`±floor(IT/2)`, e.g. `Ø30 JS7 = ±10 µm`).
  - `cad_diff_models` checks the 256-feature DoS cap *before* path canonicalization; `parse_length_to_mm` rejects `"1-0/2 in"` and `"--1/2 in"`; XCAF STEP export checks `.IsNull()` on `part_label`, `root_label`, and `comp_label`.

---

## [v6.0.1] - 2026-12-19

### Fixed
- **P0 Security & TNP Hardening:**
  - **MCP `cad_diff_models` Sandbox Enforcement (`crates/hainbuch-agent/src/session.rs`):** Both `compare_path` and inline `compare_doc` now run `canonicalize_part_paths_in_place` + feature-count DoS caps before calling `diff_part_documents()`.
  - **MCP `cad_edit_feature` & Desktop TNP Binding Integrity (`session.rs`, `app.rs`, `property_manager.rs`, `document.rs`, `eval.rs`):** Auto-binding now runs strictly for newly created features (never re-binding edited features against post-tree indices); editing face/edge selections in `change_sketch_plane`, `PropertyManager`, or `cad_edit_feature` clears stale `tnp_face_refs`/`tnp_edge_refs`; `compute_feature_chain_hash` now hashes TNP bindings so `RebuildCache` never serves stale solids.
  - **Per-Op TNP Propagation & Error-Restore Protection (`eval.rs`, `document.rs`):** Multi-boolean features (`HoleWizard`, `CircularHolePattern`, multi-profile `ExtrudeBoss`/`ExtrudeCut`) now advance `TnpRegistry` on every intermediate kernel op (`step_tnp_on_solid`), and failed features restoring `base` (`restore_solid_unchanged`) never bump `solid_generation` or corrupt upstream provenance; deleted TNP keys with empty fallback signatures report `MissingReference` instead of falling back to stale raw IDs.
  - **OCCT XCAF Null `Handle` Checks & Non-Destructive Sectioning (`occt_bridge.cpp`):** Added strict `.IsNull()` guards on `app`, `doc`, `shape_tool`, and `color_tool` in both STEP export paths, plus `BRepAlgoAPI_Section::SetNonDestructive(Standard_True)`.
  - **Deterministic `tnp_seq7` Regression Test (`tnp_edit_sequences.rs`):** Eliminated `HashMap`-order non-determinism and bound Fillet/Shell against their actual pre-feature registries (verified 40/40 deterministic runs).
- **Bidirectional Unit Parser & GD&T Precision (`crates/hainbuch-app/src/ui/i18n.rs`, `drawing.rs`, `manager_tabs.rs`):**
  - Added `.update_while_editing(false)` to `drag_length_mm_precision` so typing `"25.4 mm"` never spikes 1000× on the first `'m'` or triggers per-keystroke OCCT rebuilds.
  - Added `drag_length_mm_precision(..., decimals_mm = 3)` for micron-level GD&T tolerances (`0.005 mm` / `0.0002 in`).
  - Hardened fraction parsing so `"1 - 1/2 in"` works cleanly while arithmetic expressions like `"100-20/2"` never misparse as `110`.
- **ISO 286-1:2010 Table & Formula Accuracy (`crates/hainbuch-core/src/iso286.rs`):**
  - Added all 22 official ISO 286-1 sub-bands above 50 mm for `r` and `s` (e.g. `Ø500 s6 = +252/+292 µm`).
  - Corrected ISO 286-1 Table 3 hole `Delta`/`ES` formulas for `K/M/N/P/R/S` including `IT5` (`IT4_UM`), `P8/R8/S8` (no `Delta` at `IT8`), and `K9+`/`N9+` (`ES = 0` above 3 mm, e.g. `Ø30 N9 = 0/-52 µm`).
- **Live FEM Direct Sparse $LDL^T$ & Indefinite Buckling Solver (`fem.rs`, `fem_physics.rs`):**
  - Wired `fem_direct::solve_sparse_ldlt` directly into `fem.rs::solve_pcg_linear` for meshes up to 3,600 DOFs (machine-precision direct solve in live FEM with automatic PCG fallback for larger meshes).
  - Upgraded `solve_linear_buckling` to a $K$-orthonormal Krylov / Lanczos subspace + symmetric Jacobi Rayleigh-Ritz eigensolver handling strongly indefinite `-K_G` (bending/torsion) cleanly.
- **Renderer, Live Sync & Installer P1 Fixes:**
  - Moved `INSTANCED_ID_PICK_SHADER` instance attributes to `@location(6..10)` (eliminating collision with `MeshVertex` `@location(4..5)`), switched `live_sync_watcher.rs` sequence updates to atomic `fetch_max`, and updated NSIS to 64-bit `SetRegView 64` in `.onInit`/`un.onInit` with `6.0.1` fallback.

---

## [v6.0.0] - 2026-12-19

### Added
- **100 % Live OCCT `BRepTools_History` Topological Naming (Kernel + Core + Desktop App + MCP):**
  - Extended `crates/hainbuch-kernel/cpp/occt_bridge.cpp` so **all** remaining B-Rep operations emit exact `BRepTools_History` / provenance records: `make_box`, `make_cylinder`, `delete_faces_shape`, `split_face_shape` (`BOPAlgo_Splitter::History()`), `thicken_face_shape`, `make_loft_circles`, `make_loft_polygons`, `mirror_shape` (both standalone & fused), `linear_pattern_shape`, `circular_pattern_shape`, plus history preservation inside `copy_shape`.
  - Added `PartDocument::auto_bind_tnp_for_feature()` and wired TNP-first resolution across `RefPlaneDef::ParallelToFace`, `MidplaneBetweenFaces`, and `TangentToCylinder` in addition to `Fillet`, `Chamfer`, `AsymmetricChamfer`, `Shell`, `SketchOnFace`, `DeleteFace`, `MoveFace`, `SplitFace`, and `ThickenSurface`.
  - Wired **automatic TNP binding on every feature creation** in Desktop App (`DocumentController::tnp_registry`, `PendingFeatureCmd::commit()`, `app.rs` SketchOnFace) and `hainbuch-agent` (`CadSession::run_transactional()` for all MCP/CLI tools).
  - Expanded **TNP Edit-Sequence Regression Suite** (`crates/hainbuch-core/tests/tnp_edit_sequences.rs`) to **8 end-to-end tests** covering 3.5× resizes, upstream slot face-splits, suppress/unsuppress + `RebuildCache`, `ParallelToFace` reorder + 2.75× resize, `MirrorBody` & `LinearPattern` history propagation, `SplitFace` + `MoveFace` chains, and multi-configuration switching.
- **Complete Bidirectional Unit Parser & Desktop i18n (`MMGS <-> IPS` & `DE / EN`):**
  - Added `parse_length_to_mm()` in `crates/hainbuch-app/src/ui/i18n.rs` accepting `"10 in"`, `"1.5\""`, `"3/8 in"`, `"1-1/2 in"`, `"25,4 mm"`, `"2.5 cm"`, and `"0.1 m"` directly inside every length control (`drag_length_mm` / `drag_length_mm_prefixed`).
  - Replaced **all 46 remaining hardcoded `suffix(" mm")` controls** across `property_manager.rs`, `sketch_2d.rs` (Smart Dimension), `task_pane.rs`, `manager_tabs.rs`, `drawing.rs`, and `cam.rs` — **0 hardcoded mm length inputs remain**.
- **Modular `hainbuch-core` Architecture (Monolith Split):**
  - Decomposed the 11,340-line `crates/hainbuch-core/src/lib.rs` monolith into clean, focused modules: `lib.rs` (596 lines facade + re-exports), `document.rs` (`PartDocument`, `FeatureKind`, `.hcad` persistence), `eval.rs` (`EvalState`, `RebuildCache`, geometry evaluation), `naming.rs` (`EdgeSignature`/`FaceSignature` fallback), `history.rs` (`UndoHistory`), and `lib_tests.rs` — with **100 % public API backward compatibility**.
- **Multiphysics FEM (`crates/hainbuch-core/src/fem_physics.rs`) & Industry Verification Frameworks:**
  - **3D Steady-State Thermal Solver** (`solve_steady_state_thermal`, `Tet4` conduction, exact symmetric Dirichlet elimination, Robin convection, Neumann heat flux, internal heat generation) verified against exact 1D conduction, Robin wall, and parabolic heat-generation analytical solutions.
  - **3D Linear Eigenvalue Buckling Solver** (`solve_linear_buckling`, $K\phi = -\lambda K_G \phi$ via exact `Tet4` geometric stiffness $K_G$ and pre-factored Sparse $LDL^T$ subspace iteration) verified for exact $1/P$ load-factor scaling and Rayleigh-Ritz mesh convergence toward Euler buckling.
  - Integrated **`proptest`** shrinking property-based suites (`crates/hainbuch-sketch/tests/proptest_constraints.rs`, `crates/hainbuch-core/tests/proptest_core.rs`) and **`criterion`** statistical benchmarks (`crates/hainbuch-core/benches/cad_benchmarks.rs`).

---

## [v5.2.0] - 2026-12-19

### Added
- **End-to-End `BRepTools_History` Topological Naming in `PartDocument::rebuild()`:**
  - Wired live OCCT `TnpRegistry` propagation directly inside `EvalState` (and incremental `RebuildCache` snapshots) for every feature step, exposed on `RebuildOutput::tnp_registry`.
  - Added `PartDocument::tnp_face_refs` / `tnp_edge_refs` (`bind_tnp_faces`, `bind_tnp_edges`) resolved **first** before geometric signature fallback across `Fillet`, `Chamfer`, `AsymmetricChamfer`, `Shell`, `SketchOnFace`, `DeleteFace`, `MoveFace`, and `SplitFace`.
  - Added dedicated **Naming Edit-Sequence Regression Suite** (`crates/hainbuch-core/tests/tnp_edit_sequences.rs`) proving TNP survival across 3.5× resizes, upstream slot face-splits, feature suppress/unsuppress, and incremental cache rebuilds.
- **Trust & Standards Polish (glTF, i18n, Bidirectional IPS Inch):**
  - Fixed **glTF 2.0** `POSITION` accessor `min`/`max` serialization to exact IEEE-754 `f64::from(f32)` with bit-for-bit `f64` Khronos-validator regression test (`crates/hainbuch-kernel/src/lib.rs`).
  - Implemented **bidirectional `MMGS <-> IPS (Inch)` numeric input & display** (`drag_length_mm` in `crates/hainbuch-app/src/ui/i18n.rs`, wired across `PropertyManager` feature editors so typing Inch values stores exact canonical millimeters).
  - Expanded live **DE / EN** localization (`t(de, en)`) across `PropertyManager`, `FeatureManager`, `ManagerTabs`, `HeadsUp` toolbar, and `TaskPane`.
- **Verification Infrastructure (Golden-Image, Property Tests & Performance Gates):**
  - **Zero-GPU Headless Golden-Image Visual Regression** (`crates/hainbuch-agent/tests/golden_render.rs`): deterministic SHA-256 PNG rendering & geometry-change sensitivity checks on reference parts.
  - **150+ Randomized 2D Constraint Solver Property Tests** (`crates/hainbuch-sketch/tests/property_solver.rs`) verifying convergence & exact DOF across random rectangles, ellipses (`EllipseRadii`), and concentric circles.
  - **Randomized STEP Round-Trip Fuzzing & Performance Benchmark Gates** (`crates/hainbuch-core/tests/property_step_and_perf.rs`) verifying `< 0.5%` STEP volume fidelity and rebuild/48-bolt-cache latency gates.
- **Tree-Native Sheet Metal Workflow & Modular Surfacing Workbench:**
  - Individual suppressible/editable FeatureManager Sheet Metal features: **`SheetBaseFlange`**, **`SheetEdgeFlange`**, and live **`SheetUnfold`** (Unfold/Refold directly in the feature tree!).
  - Modular **Surfacing Workbench** (`crates/hainbuch-core/src/surfacing.rs`): `knit_surface_patches`, `trim_surface_by_plane`, and `loft_surface_sheet`.

---

## [v5.1.0] - 2026-12-19

### Added
- **Phase 1 — Stability & Audit Hardening:**
  - True **Multi-Page Vector PDF 1.4** export (`export_drawing_pdf` / `export_drawing_pdf_sheets`) with per-sheet ISO `MediaBox` dimensions and continuation tables, plus DoS caps (`MAX_DRAWING_SHEETS`, `MAX_SHEET_HOLES`, `MAX_SPLINE_CONTROL_POINTS`, `MAX_MOTION_STEPS`, pattern count bounds).
  - Full **`EllipseRadii`** constraint support in `hainbuch-sketch` so 2D ellipses cleanly reach `FullyDefined` (`0 DOF`).
  - Sheet-metal holes cut strictly before flange fusion, plus automatic **flange-to-flange collision** and overlapping-hole detection (`detect_flange_collisions`).
  - Complete `cad_edit_feature` & equation parameter-binding support for `SheetMetal`, `TextEngrave`, `ThickenSurface`, and `FillPatch`.
  - Cleaner startup UX: empty new parts immediately open in **3D Plane Selection Mode** (`Vorne / Oben / Rechts`) without cluttering the left FeatureManager tree with standard planes.
- **Phase 2 — Core Engineering & Mathematical Foundation:**
  - **OCCT `BRepTools_History` Topological Naming (TNP)** (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, `crates/hainbuch-core/src/tnp.rs`): captures exact OCCT `Modified()`, `Generated()`, and `IsRemoved()` provenance across Extrude, Revolve, Booleans (composed with `ShapeUpgrade_UnifySameDomain::History()`), Fillet, Chamfer, and Shell, plus canonical edge-face adjacency keys surviving 3× resizes and face splits.
  - **Direct Sparse Cholesky ($LDL^T$) FEM Solver & NAFEMS Verification** (`crates/hainbuch-core/src/fem_direct.rs`): RCM bandwidth-reducing ordering + elimination-tree Sparse $LDL^T$ with iterative refinement (`rel_res < 1e-10`), **Shift-and-Invert Lanczos Modal Solver**, **Cylindrical Bearing Support**, **Remote Force/Torque Load (RBE3)**, **Bolt Preload**, **Bonded Contact**, Tet4 **Scaled Jacobian** + **Zienkiewicz-Zhu** stress error estimation, and 1-click PDF/Markdown **Festigkeitsnachweis**.
  - **Complete ISO 286-1 / ISO 286-2 Limits & Fits Engine** (`crates/hainbuch-core/src/iso286.rs`): IT5–IT16 tables, hole (`D..S`) & shaft (`d..s`) deviations, automatic Spiel-/Übergangs-/Presspassung classification, and automatic deviation expansion on 2D drawings (`Ø30 H7 (+0.021/+0.000)`).
  - **Content-Addressable SHA-256 B-Rep & Mesh Cache** (`crates/hainbuch-core/src/cache.rs`): deduplicates identical parts/fasteners across assemblies (48× DIN 912 built & tessellated 1×).
- **Phase 3 — Workshop-Ready Sheet Metal 2.0, Drawings 2.0 & CAM 2.0:**
  - **Sheet Metal 2.0**: DIN 6935 alloy/V-die bend table (`S235JR`, `1.4301`, `AlMg3`, `CuZn37`), Hem & Jog flat-pattern formulas, and **`convert_solid_to_sheet_metal`** auto-detecting wall thickness & through-holes on imported STEP solids for instant Laser-DXF export.
  - **Drawings 2.0**: ISO 128 material-specific section hatching styles, **ISO 6433 Assembly BOM Position Balloons** (SVG/PDF/DXF), TNP-anchored associative dimensions, and **STEP AP242 PMI** export (`export_step_ap242_with_pmi`).
  - **CAM 2.0** (`crates/hainbuch-core/src/cam_advanced.rs`): constant-engagement **Adaptive / Trochoidal Clearing** with helical ramp entry, automatic **Corner Rest-Machining**, **Tri-Dexel (X/Y/Z)** volumetric removal & flute/shank/holder/rapid gouge verification, and **5-Axis Machine Kinematics** (`TableTableAC`, `TableTableBC`, `HeadTableBC`) with pole-singularity checks, RTCP (`G43.4`/`TRAORI`/`M128`), and NC syntax verification.
- **Phase 4 — GPU Scaling, Architecture & 31 AI-Native MCP Tools:**
  - **Screen-Space Cavity/SSAO Shading** in `MESH_SHADER`, plus `naga`-validated **GPU Instancing (`InstanceRaw`)** & **`R32Uint` Offscreen ID-Picking** shader (`INSTANCED_ID_PICK_SHADER`) in `crates/hainbuch-app/src/viewport/renderer.rs`.
  - **Lightweight Assembly Mode** (`AssemblyDocument::build_lightweight`) producing SHA-256 deduplicated GPU-instancing manifests.
  - Compile-time exhaustive **`FeatureMeta`** descriptor trait (`crates/hainbuch-core/src/feature_meta.rs`) and deterministic **3D CAD Revision Diff** (`crates/hainbuch-core/src/diff.rs`).
  - Expanded `hainbuch-mcp` from 28 to **31 typed CAD tools** with **`cad_iso286_fit`**, **`cad_diff_models`**, and **`cad_convert_sheet_metal`**.

---

## [v5.0.0] - 2026-12-18

### Added
- **Block 1 — Skizzierer 2.0 (2D Ellipses, B-Splines & 3D Sketches):**
  - Analytical 2D **Ellipses** (`gp_Elips`, major/minor radii & rotation angle) and closed/open 2D **B-Splines** (`GeomAPI_Interpolate`) across `hainbuch-sketch`, `hainbuch-kernel`, `hainbuch-core`, Desktop 2D Sketcher, and MCP (`cad_add_sketch` / `cad_edit_sketch`).
  - Full parametric **`Sketch3D`** (`Line3D`, `Spline3D`, `Helix3D`) plus smooth $C^2$ 3D B-Spline sweeps (`sweep_pipe_bspline` / `sweep_polygon_bspline`) via `spine_sketch_3d_id` in `SweepPipe` and `SweepProfile`.
- **Block 2 — Blechkonstruktion (Sheet Metal, DIN 6935):**
  - Parametric **DIN 6935** bend allowance / bend deduction and **K-factor** engine (`crates/hainbuch-core/src/sheet_metal.rs`) generating true 3D bent B-Rep solids with corner reliefs and laser-cut holes.
  - Exact 2D **Flat Pattern (`FlatPattern2D`)** unfolding with industrial multi-layer **Laser-DXF** export (`CUT_OUTER`, `CUT_HOLES`, `BEND_UP`, `BEND_DOWN`, `BEND_TEXT`) and SVG flat-pattern export.
  - Dedicated **`Blech`** CommandManager Ribbon tab in `hainbuch-app` and new **`cad_sheet_metal`** MCP tool.
- **Block 3 — Technische Zeichnungen 2.0 (ISO 216, Multi-Sheet, Detail/Auxiliary Views, Hole Tables & 12 GD&T Symbols):**
  - Full **ISO 216** sheet formats (**`A4`–`A0`** × **Landscape / Portrait**) and **Multi-Sheet** drawing support.
  - **Detail Views (`EINZELHEIT`)** with circular callout boundary & configurable zoom scale, plus **Auxiliary Views (`HILFSANSICHT`)** projected along arbitrary 3D directions via OpenCASCADE HLR.
  - Automatic **Hole Tables (`BOHRUNGSTABELLE`)** with indexed hole markers (`A1`, `A2`, ...) and coordinate/diameter listings.
  - Complete set of all **12 ISO-GPS / GD&T** geometric tolerance symbols (`straightness`, `flatness`, `circularity`, `cylindricity`, `profile_line`, `profile_surface`, `parallelism`, `perpendicularity`, `angularity`, `position`, `concentricity`, `runout`) with full parity across SVG, PDF, DXF, Desktop Toleranz-Manager, and MCP (`cad_drawing_annotate` / `cad_generate_drawing`).
- **Block 4 — Baugruppen 2.0 & DIN/ISO Normteil-Toolbox:**
  - Component **Linear**, **Circular**, and **Mirror** assembly patterns with automatic recursive **BOM rollups** and full OCCT **collision checks**.
  - **Flexible Sub-Assemblies (`flexible: bool`)** allowing nested sub-assembly degrees of freedom to solve directly within the parent assembly.
  - Parametric 3D **DIN/ISO Standard Parts Toolbox (`crates/hainbuch-core/src/toolbox.rs`)** generating editable B-Rep parts and assembly components for **`DIN 912`** (socket head cap screw), **`DIN 933`** (hex bolt), **`DIN 934`** (hex nut), **`DIN 125`** (washer), **`DIN 7`** (dowel pin), and **`DIN 625`** (deep groove ball bearing), integrated in the Desktop Task Pane and new **`cad_toolbox`** MCP tool.
- **Block 5 — 3D-Gravur, Flächen-Tools, Internationalisierung & 101 Vektor-Icons:**
  - 3D vector stroke **Text Engraving & Embossing** (`FeatureKind::TextEngrave`, raised emboss or cut engrave on standard/reference planes or planar 3D faces).
  - **Surface Thicken (`FeatureKind::ThickenSurface`)** with optional symmetric `both_sides` thickening and **3D Boundary Fill (`FeatureKind::FillPatch`)** turning closed 3D boundary loops into thickened B-Rep solids.
  - Live **MMGS (mm) / IPS (Inch)** unit system switch and live **DE / EN** UI language toggle across the Desktop application.
  - Expanded HiDPI vector CAD iconography to **101** crisp `egui::Painter` icons (`CadIcon`).
- **AI-Agent Platform — 28 MCP Tools (`hainbuch-agent`):**
  - Expanded `hainbuch-mcp` from 26 to **28 typed CAD tools** with **`cad_sheet_metal`** and **`cad_toolbox`**, plus full schema support for `ellipse`/`spline` entities in `cad_add_sketch`/`cad_edit_sketch`, `sketch_3d`/`text_engrave`/`thicken_surface`/`fill_patch` in `cad_add_feature`, and Drawing 2.0 options (`A4`–`A0`, `orientation`, `detail_views`, `auxiliary_views`, `show_hole_table`, all 12 ISO-GPS GD&T symbols) in `cad_drawing_annotate` and `cad_generate_drawing`.

### Changed
- **Windows Installer (`installer/hainbuch-cad.nsi`):**
  - Updated default NSIS `PRODUCT_VERSION` to `5.0.0`.

---

## [v4.8.1] - 2026-12-18

### Security
- **Web CAD API Local File Read Prevention (`hainbuch-web`):**
  - Validated every embedded `ImportedStep { path }` in `POST /api/doc` and recursive `ComponentSource::StepFile { path }` in `POST /api/assembly`, allowing only paths already present in the active document or canonicalized strictly inside the server's private `POST /api/import` `PrivateTempDir`, and rejecting arbitrary host filesystem paths with `403 Forbidden` (`forbidden_step_path`).
- **Web SVG Preview Sanitizer XSS Fix (`hainbuch-web`):**
  - Normalized XML tag comparison in `sanitizeSvgPreview` via `(el.localName || el.tagName || '').toLowerCase()` so case-sensitive `<foreignObject>` elements in `image/svg+xml` are reliably stripped.
- **MCP CLI Strict Flag Validation (`hainbuch-agent`):**
  - Extracted `parse_mcp_cli_args` to reject unknown flags (e.g., typoed `--workspace_root`) and missing values after `--workspace-root` or `--open` with stderr diagnostics and exit code `2`, preventing accidental unsandboxed startup.

### Fixed
- **OCCT FFI Exception Safety, Bounds Checks & Non-Destructive Booleans (`hainbuch-kernel`, `hainbuch-sketch`):**
  - Converted throwing `cxx` FFI entry points (`new_shape_batch_builder`, `add_shape_to_batch`, and assembly STEP builders) to return `Result<...>` so C++ exceptions never cross `noexcept` FFI boundaries (`std::terminate()`).
  - Replaced signed `int` map-extent casts across `TopTools_IndexedMapOfShape` lookups with safe unsigned bounds checks so `u32::MAX` IDs are cleanly rejected, and made `apply_fillet`/`apply_chamfer` return explicit `E_INVALID_INPUT` errors when zero valid edges are selected instead of silently returning an unmodified solid.
  - Replaced all 2-argument destructive OCCT `BRepAlgoAPI_Fuse`/`Cut`/`Common` calls with `SetNonDestructive(Standard_True)` builders to avoid double-execution and in-place tolerance mutation.
  - Fixed `PlaneFrame::midplane` for non-parallel planes to compute the exact bisector plane passing through the intersection line of both planes.
  - Hardened OCCT curve extraction with per-edge `try/catch` and `IsNull()` guards, switched `move_face_shape` internal bore expansion to an annular sleeve cut (preserving coaxial inner pins), capped knurl helix turns (`<= 200`), fixed partial 3D circular pattern angular spacing (`count - 1`), copied shared XCAF STEP shapes with `BRepBuilderAPI_Copy`, and switched `build.rs` to `CARGO_CFG_TARGET_OS`.
  - Fixed `ArcEqualRadius` residual scaling (`r1 - r2` in `mm`), added `Arc`/`Slot`/`Rectangle` support to `linear_pattern_all` and `circular_pattern_all`, and added `is_finite()` input guards in `hainbuch-sketch`.
- **CAM 3+2/5-Axis Kinematics, FEM PCG & Core Engineering (`hainbuch-core`):**
  - Implemented exact orthonormal 3+2 tilted-plane Euler decomposition for Fanuc `G68.2` intrinsic Z-X-Z (`I, J, K`) and Siemens `CYCLE800` / Heidenhain `PLANE SPATIAL` intrinsic Z-Y-X (`SPA, SPB, SPC`).
  - Added Heidenhain `CYCL DEF 7.0 DATUM SHIFT` before `PLANE SPATIAL` and zero-datum reset after `PLANE RESET`, and fixed `CYCL DEF 200`/`207` Klartext continuation syntax (`~` placement, no block numbers on `Q`-parameter lines, clean signed formatting without `+-`).
  - Fixed Siemens `CYCLE83` relative peck depth slot 7 (`FDPR`), emitted negative pitch `-pitch` for left-hand `CYCLE84` rigid tapping, and added mandatory safe Z clearance retract before `G69` and rotary axis homing in `OP3C`.
  - Replaced absolute `1e-24` PCG breakdown thresholds across Voxel-Hex8, Tet4, and Tet10 FEM solvers with scale-invariant relative tolerances and explicit `is_finite()` `NaN`/`Inf` rejection so small loads (`1e-3 N`) converge cleanly, alongside multi-component rigid-body and modal convergence checks.
  - Applied active `parameter_bindings` and emitted axial thread midpoints in `collect_resolved_explicit_threads_and_knurls`.
  - Improved configuration material/baseline restoration, transitive DAG parent links across suppressed features, DXF approval/draft banner and `%%p`/`%%d` (plus PDF Latin-1 `±`/`°`) symbol preservation, deduplicated `.hcproj` `embed_step_file` ZIP entries, translation-invariant fillet recognition in `featureworks`, CSV design-table validation, and kinematic mate handling in `run_motion_study`.
- **Desktop App Stability & Web UI State Guards (`hainbuch-app`, `hainbuch-web`):**
  - Fixed 60-FPS GUI freeze on missed or failing OCCT section cuts by caching `cached_attempted` per `(mesh_revision, plane params)` key and resetting on parameter, revision, or `clear()` changes.
  - Replaced all unchecked mesh slice indexing in `MeshBvh` and `pick_mesh_bvh`/`pick_marquee` with bounds-checked `.get(...)` lookups so malformed, partial, or empty meshes never panic.
  - Preserved extracted `.hcproj` temporary directories while still referenced by either the active `PartDocument` or `AssemblyDocument` across `.hcasm` opens and MCP live-sync updates, and prevented `live_sync_watcher` from advancing `last_meta`/`watch_seq` on transient mid-write read/parse failures.
  - Added `featureKindKey` support for unit variant `FeatureKind::DeepHeal` (`"Geometrie heilen"`), backend revision guards on cached section/assembly/drawing/CAM builds, frontend `femReqSeq` request-sequence guarding, and vertex-count-safe `clearFemOverlay()` in `hainbuch-web`.

### Changed
- **macOS `.dmg` Layout, Full `otool` Audit, Linux `libmvec` Portability & NSIS Hardening (`.github/workflows/build-windows.yml`, `installer/hainbuch-cad.nsi`):**
  - Staged `Hainbuch CAD.app` together with an `/Applications` symlink inside `dist/dmg-stage/` so opening `Hainbuch-CAD-macOS-arm64.dmg` presents a standard drag-to-Applications layout.
  - Hardened macOS pre-`codesign` `otool -L` verification to reject any non-system dylib reference outside `/usr/lib/`, `/System/Library/`, or `@executable_path/../Frameworks/` and assert every referenced Frameworks dylib exists in `Contents/Frameworks/`.
  - Expanded Linux `SYSTEM_LIB_PREFIXES` with `libmvec.so`, `libgmodule-2.0`, `libharfbuzz`, `libpixman`, `libepoxy`, `libXft`, `libXinerama`, `libpcre`, `libffi`, `libuuid`, `libudev`, and `libsystemd` so glibc-coupled host desktop libraries are never copied into `lib/`.
  - Hardened `installer/hainbuch-cad.nsi` with `SetRegView 64` in Install and Uninstall sections, explicit per-file `Delete` entries replacing wildcard `*.exe`/`*.ico`/`LICENSE-*` deletions, and updated default `PRODUCT_VERSION` to `4.8.1`.

---

## [v4.8.0] - 2026-12-18

### Added
- **Clean Empty Part Startup (`hainbuch-app`):**
  - Hainbuch CAD now opens directly to a clean empty part (`Neues_Bauteil`) with the 3 standard planes (`Vorne`, `Oben`, `Rechts`) clearly visible and framed in isometric view on the 3-plane triad, instead of auto-loading the sample flange. The sample flange remains 1-click accessible via `Datei -> Neu aus Vorlage: HAINBUCH Spannflansch`.
- **Interactive 3D Plane Selection & "Skizzenebene aendern" (Edit Sketch Plane) (`hainbuch-app`):**
  - Added full interactive sketch-plane re-hosting (`Skizzenebene aendern...`) from the FeatureManager right-click context menu, PropertyManager **"Skizzenebene"** inspector card (6 standard planes, Ref-Planes, selected planar 3D face, and `[3D-Ebene waehlen]`), and the top `Skizze` CommandManager ribbon.
  - Selecting a new standard plane, user `RefPlane`, or planar 3D face preserves all 2D sketch entities, constraints, and construction lines, pushes exactly 1 atomic Undo snapshot, and rebuilds all downstream 3D features in the new orientation.
- **Full Sketch Tools Directly in Top `Skizze` CommandManager Ribbon (`hainbuch-app`):**
  - Exposed `Linie`, `Hilfslinie`, `Rechteck`, `Kreis`, `Bogen`, `Langloch`, `Polygon`, `Punkt`, `Bemassung`, `Trimmen`, and `Hilfslinie <-> Linie` directly in the top `Skizze` ribbon with smart plane-first arming (`pending_sketch_tool`) when clicked before opening a sketch.
- **92 Bespoke Vector CAD Icons Across the Entire UI (`hainbuch-app`):**
  - Upgraded the CommandManager ribbon (all 7 tabs + Quick Access), FeatureManager tree (root, solid body, reference geometry, origin, threads, folders, and all 33 feature types), unified Left 4-Tab Manager (strip + collapsed rail), Right-Edge Task Pane (rail, headers, file explorer), Heads-Up View Toolbar, and PropertyManager to HiDPI `egui::Painter` vector iconography (`CadIcon`) with zero Unicode dingbats or emojis.

### Changed
- **Windows Installer (`installer/hainbuch-cad.nsi`):**
  - Updated default NSIS `PRODUCT_VERSION` to `4.8.0`.

---

## [v4.7.0] - 2026-12-18

### Security
- **MCP Agent Sandbox & Strict Parameter Validation (`hainbuch-agent`):**
  - Canonicalized embedded `ImportedStep` and assembly `StepFile` paths in-place under `--workspace-root` so relative or uncanonicalized paths cannot escape the workspace sandbox.
  - Explicitly permitted each session's private `.hcproj` extraction temp directory inside `resolve_sandboxed_path`, enabling seamless opening and re-saving of `.hcproj` project packages with bundled STEP assemblies under `--workspace-root`.
  - Added strict `u32` ID validation in `cad_direct_edit` (`delete_face` `face_ids`) and `cad_edit_sketch` (`remove_entity_ids`), rejecting negative, fractional, non-integer, or out-of-range values with clear diagnostics.
  - Cleared stale assembly and rebuild caches cleanly in `cad_new_part` and `cad_motion_study`.

### Fixed
- **2D Sketch Solver & Geometry Engine (`hainbuch-sketch`, `hainbuch-kernel`):**
  - Replaced floating-point partial angle sorting in `extract_profiles` with strict total angle ordering (`u64` quantized modulo 2*pi + `f64::total_cmp`) to prevent boundary-angle panics or corrupted face loops.
  - Rejected collinear / 0-degree degenerate segments in `fillet_corner` and `chamfer_corner`, preserved axisymmetric arc sweep orientation in `mirror_all`, eliminated floating-point cancellation in `add_arc_3pt` / `add_projected_entities` circumcircle computation, bounded solver writeback with `MAX_SKETCH_DIM_MM`, and guarded pattern spacing/coordinate inputs.
  - Tightened tilted-circle projection alignment threshold to `0.999999`, added per-solid volume validation in `finalize_boolean_result` with pre-computed `known_v_old` in `unify_same_domain_guarded`, added `IsNull()` guards in `apply_draft_angle`, guarded `PlaneFrame::midplane` against anti-parallel/degenerate `NaN` axes, and added `VCPKG_ROOT` + `TKernel` probing in `build.rs`.
- **FEM, CAM, Assembly Kinematics & Core Persistence (`hainbuch-core`):**
  - Fixed Voxel-Hex8 FEM lockstep pruning (`elems`, `elem_nodes`, `visited`, `node_map`), anchored-node filtering, and CSR diagonal assembly; restricted `AutoConformalTet4` modal fallback strictly to Gmsh meshing failures so invalid boundary conditions are never silently swallowed.
  - Hardened CNC postprocessors: Fanuc 3+2 emits `G53.1` after `G68.2` and rotary home reset after `G69`; Siemens 840D emits modal feed `F...` before `CYCLE83`; postprocessor validator blocks any `G53.1` leak in Siemens 840D or Heidenhain TNC output.
  - Implemented exact Swing-Twist decomposition (`shaft_spin_angle`) for `MateKind::GearRatio` in both assembly solving and motion studies, plus atomic temp-file-and-rename persistence and finite quaternion/ID validation in `AssemblyDocument` and `DrawingDocument`.
  - Added baseline parameter reset (`config_baseline_parameters`) on configuration switches, unified mirrored/patterned thread & knurl callout updates (including RH/LH mirroring) across 2D drawings and CAM, extended internal sweep cutter spines by `0.5 mm`, sharpened feature recognition (`featureworks` blind-hole vs. sleeve discrimination, face-normal chamfer/pocket measurements, inclined-shaft thread detection), enforced structural DAG rules in `can_move`/`can_delete`, verified `.hcproj` `history/revisions.json` integrity, and added owner-token lockfile safety in `live_sync`.
- **Desktop App Unification, Overlay Cleanup & Undo Hygiene (`hainbuch-app`):**
  - Unified `OpenHcad`, `OpenProjectPackage`, Task Pane file explorer, and CLI startup file opening into `open_part_or_project_path(&mut self, path: &Path)` supporting `.hcad`/`.hcpart`, `.hcproj`, `.hcasm`, `.step`/`.stp`, `.iges`/`.igs`, `.brep`/`.brp`, and `.stl`.
  - Added unified `clear_analysis_overlays(&mut self)` clearing FEM heatmap/results, modal overlay, CAM toolpath overlay, geometry/feature-recognition modal report, section view, pending command, and extracted `.hcproj` temp directories on every document switch (`NewEmptyPart`, `LoadSampleFlange`, `open_part_or_project_path`, live-sync replace, and autosave restore).
  - Eliminated phantom Undo snapshots on blocked/failed feature deletions, no-op/failed configuration switches, and failed suppress/delete operations.
- **Web CAD State Guards & German Input Support (`hainbuch-web`):**
  - Clamped `doc.rollback_count <= doc.features.len()` across backend `POST /api/doc` and frontend feature deletion paths.
  - Added monotonic request-sequence guards for async CAM, preset loading, and Section-View requests, synchronized 3D deselect face/edge signatures, and added German decimal comma support in `parseMultiDim`.

### Changed
- **Portable Linux `DT_RUNPATH` & Verified macOS Release Packaging (`.github/workflows/build-windows.yml`, `installer/hainbuch-cad.nsi`):**
  - Upgraded Linux release packaging (`build-linux`) with `patchelf`, an explicit base-system `SYSTEM_LIB_PREFIXES` allowlist bundling all non-system shared libraries (OCCT, Gmsh, TBB, FreeImage, codecs) into `lib/`, embedded `$ORIGIN/../lib` & `$ORIGIN` `DT_RUNPATH` entries, strict `ldd` verification **without `LD_LIBRARY_PATH`**, native 512x512 `assets/HainbuchCAD.png`, and a portable `install-desktop.sh` installer script.
  - Added strict pre-`codesign` `otool -L` relocation verification in `build-macos` guaranteeing zero `/opt/homebrew/` or `/usr/local/` references remain across `Contents/MacOS/` and `Contents/Frameworks/`.
  - Updated default NSIS `PRODUCT_VERSION` in `installer/hainbuch-cad.nsi` to `4.7.0`.

---

## [v4.6.0] - 2026-12-17

### Security
- **Web CAD Hardening (`hainbuch-web`):**
  - Enforced strict loopback `Host` header validation (`localhost`, `127.0.0.1`, `[::1]`) rejecting DNS-rebinding requests with `403 Forbidden`.
  - Added Slowloris protection (15-second total request read deadline with `408 Request Timeout`) and bounded incremental request-body chunk reading.
  - Hardened frontend dynamic HTML escaping and SVG preview sanitization (stripping `<script>` and `on*` event attributes), plus private `0o700` RAII temporary directories for import/export.
- **MCP Server Sandboxing & Protocol Validation (`hainbuch-agent`):**
  - Added optional `--workspace-root <dir>` / `HAINBUCH_WORKSPACE_ROOT` path sandboxing rejecting NUL bytes, `..` traversal, and symlinks escaping the canonical workspace root.
  - Enforced strict JSON-RPC 2.0 validation (`-32600` Invalid Request / `-32602` Invalid Params) and dynamic MCP `initialize` protocol version negotiation (`2024-11-05`, `2025-03-26`, `2025-06-18`).
- **Archive, Subprocess & Expression Safety (`hainbuch-core`):**
  - Enforced strict `.hcproj` ZIP-bomb protection (`128 MiB` total uncompressed cap + bounded per-entry decompression) while adding full DEFLATE (method `8`) ZIP compatibility alongside STORE (method `0`).
  - Added configurable Gmsh subprocess timeout (`HAINBUCH_GMSH_TIMEOUT_SECS`, default `120s`) with deadlock-free stdout/stderr draining, `.geo` path escaping, and private `0o700` temp directories.
  - Added expression recursion depth guard (`MAX_EXPR_DEPTH = 64`), explicit live-sync lock timeout errors, deterministic `BTreeMap` drawing fingerprint hashing, and strict CAM gouge failure reporting.
- **NSIS Windows Installer Hardening (`installer/hainbuch-cad.nsi`):**
  - Added `SetShellVarContext all` across install and uninstall sections for consistent per-machine admin installs.
  - Removed `MUI_FINISHPAGE_RUN` so `HainbuchCAD.exe` is never launched elevated as Administrator from the installer finish page.
  - Replaced recursive `RMDir /r "$INSTDIR"` on uninstall with safe explicit file removal plus non-recursive `RMDir "$INSTDIR"` so user files in a shared folder can never be deleted.

### Added
- **Desktop CLI Startup File Opening (`hainbuch-app`):**
  - Launching `HainbuchCAD <file>` now opens `.hcad`, `.hcpart`, `.hcproj`, `.hcasm`, `.step`/`.stp`, `.iges`/`.igs`, `.brep`/`.brp`, and `.stl` directly on startup (completing end-to-end Windows file associations and macOS `CFBundleDocumentTypes`), while ignoring platform launcher flags such as `-psn_*`.
- **Web CAD Format Parity (`hainbuch-web`):**
  - Added `GET /api/export/obj`, `GET /api/export/gltf`, and `POST /api/import` (JSON base64 or raw body with `X-Filename`) for `.step`/`.stp`, `.iges`/`.igs`, `.brep`/`.brp`, and `.stl`.
- **Full Third-Party License Texts & Distribution Compliance:**
  - Added verbatim `LICENSE-LGPL-2.1` (GNU LGPL v2.1 + Open CASCADE Exception version 1.0) and `LICENSE-GPL-2.0` (GNU GPL v2.0 + Gmsh exception), explicitly referenced in `THIRD_PARTY_NOTICES.md` and bundled across Windows, macOS, and Linux release packages.
- **STL Scaling & Guards (`hainbuch-kernel`):**
  - Added `BrepSolid::import_stl_scaled(path, scale_factor)` (e.g., `25.4` for inch-to-mm), file-size (`<= 50 MiB`) and triangle-count (`<= 100,000`) DoS guards, and post-sewing `BRepCheck_Analyzer` validation.

### Fixed
- **OCCT C++ Bridge & glTF 2.0 Compliance (`hainbuch-kernel`, `hainbuch-sketch`):**
  - Moved `OcctShape`, `ShapeBatchBuilder`, and `AssemblyStepBuilder` destructors out-of-line under `g_occt_kernel_mutex` to prevent `TopoDS_TShape` ref-count races, added null-safe `occt_err_msg()` guards and try/catch wrappers, and added German umlaut ASCII transliteration for STEP AP214 entity names.
  - Fixed glTF 2.0 `POSITION` accessor `min`/`max` exact `f32` precision and added node `"scale": [0.001, 0.001, 0.001]` (mm to meters).
  - Hardened 2D sketch `Concentric` arc handling, non-singular `TangentLineCircle` derivatives, and finite/positive dimension validation.
- **WGSL Shader Safety & Temp Cleanup (`hainbuch-app`, `hainbuch-agent`):**
  - Guarded WGSL `normalize(...)` calls against zero-length normals/vectors (`select(vec3<f32>(0.0, 0.0, 1.0), normalize(n), dot(n, n) > 1e-12)`) so degenerate triangles never produce NaN pixels.
  - Added RAII / `Drop` and file-switch cleanup for extracted `.hcproj` temporary directories in both desktop app and MCP sessions.

### Changed
- **Zero-Clippy & CI/Release Pipeline Hardening (`.github/workflows/`):**
  - Resolved all `cargo clippy --workspace --all-targets -- -D warnings` warnings across every crate in the workspace.
  - Enforced both `cargo fmt --all -- --check` and `cargo clippy --workspace --all-targets -- -D warnings` in `.github/workflows/ci.yml`.
  - Upgraded `.github/workflows/build-windows.yml` with `timeout-minutes: 60` on build jobs, bundled `hainbuch-web` and all 5 license/notice files across Windows, macOS, and Linux, bundled `gmsh` + recursive dylib relocation into macOS `Hainbuch CAD.app`, and made Linux `.tar.gz` self-contained with bundled OCCT/TBB/Gmsh `.so` libraries in `lib/`, launcher wrapper scripts, PNG icon generation, and `README-INSTALL.txt`.

---

## [v4.5.0] - 2026-12-17

### Added
- **Open-Source Legal & Repository Governance:**
  - Dual licensing under `LICENSE-MIT` and `LICENSE-APACHE` (`MIT OR Apache-2.0`).
  - `THIRD_PARTY_NOTICES.md` with full license compliance notices for OpenCASCADE Technology (LGPL-2.1 with OCCT Exception, dynamic linking), Gmsh (GPL-2.0-or-later standalone subprocess boundary + written source offer), Three.js (MIT, vendored locally), Microsoft Visual C++ Redistributable CRT, and workspace Rust crates.
  - `SECURITY.md`, `CONTRIBUTING.md`, `rust-toolchain.toml`, `.github/dependabot.yml`, and GitHub issue/PR templates.
- **Expanded Multi-Format CAD Import & Export:**
  - **Import:** Added native `.IGES`/`.IGS` (`IGESControl_Reader`), `.BREP` (`BRepTools::Read`), and watertight `.STL` (`StlAPI_Reader` + sewing/solid validation) alongside `.STEP`/`.STP`, `.hcad`, and `.hcproj`.
  - **Export:** Added Wavefront `.OBJ`, self-contained **glTF 2.0** (`.gltf` with embedded base64 binary buffer & PBR material), and `.BREP` alongside `.STEP`, `.IGES`, `.STL`, `.SVG`, `.PDF`, `.DXF`, and CNC G-Code across Desktop GUI, `hainbuch-mcp` (`cad_export`), and `hainbuch-cli`.
- **100% Offline Vendored Three.js Web CAD & HTTP API Test Suite (`hainbuch-web`):**
  - Vendored `three@0.168.0` locally under `crates/hainbuch-web/web/vendor/three/` and embedded it directly into the `hainbuch-web` binary — zero external CDN calls for air-gapped factory and intranet environments.
  - Added comprehensive HTTP API and offline asset integration tests covering `/`, `/vendor/three/...`, `/api/state`, `/api/mesh`, STEP/STL exports, strict localhost CORS checks, and 404 handling.
- **Cross-Platform Release Pipeline & Packaging:**
  - Unified workspace crate version `4.5.0` propagated dynamically via `CARGO_PKG_VERSION` across Desktop UI, Web CAD, CLI, MCP, and NSIS installer.
  - Automated cross-platform release builds producing **Windows Setup (`.exe`) + Portable (`.zip`)**, **macOS `.dmg`** (portable `Hainbuch CAD.app` with `HainbuchCAD.icns` and recursively bundled, relocated, ad-hoc signed OCCT dylibs), **Linux `.tar.gz`**, and **`SHA256SUMS.txt`**.
  - Dynamic GitHub Release notes automatically extracted from `CHANGELOG.md`.
- **Windows File Associations & Installer Polish:**
  - NSIS installer registers `.hcad`, `.hcasm`, `.hcdrw`, and `.hcproj` file associations with `HainbuchCAD.exe` and `HainbuchCAD.ico`, displays `LICENSE-MIT`, bundles all license and notice files, and cleans up cleanly on uninstall.
  - Windows release builds copy VC++ runtime DLLs strictly from Visual Studio's official `VC\Redist\MSVC\...\x64\Microsoft.VC*.CRT` redistributable directory.
- **Examples Library:**
  - Added `examples/README.md` and ready-to-open parametric sample parts (`examples/spannflansch_dn110.hcad` and `examples/haltewinkel_m8.hcad`).

### Changed
- **CI Hardening:** Added `Swatinem/rust-cache@v2` across CI and release workflows plus a dedicated `cargo clippy --workspace --all-targets` lint job on Ubuntu.
- **100% Pure Hainbuch CAD Branding:** Removed all legacy third-party CAD trademark references across documentation, UI strings, diagnostics, templates, and release metadata.

---

## [v4.4.0] - 2026-12-17

### Added
- **OpenCASCADE Boolean Engine 2.0 (`hainbuch-kernel`):**
  - Non-destructive parallel booleans (`SetNonDestructive(true)` + `SetRunParallel(true)`), multi-body batch booleans (`TopTools_ListOfShape`), single-pass batch patterns, and volume/validity-guarded `ShapeUpgrade_UnifySameDomain`.
  - Extended deep geometry healing pipeline (`ShapeFix_Shape` -> `ShapeFix_Wireframe` -> guarded `ShapeFix_FixSmallFace` -> guarded `UnifySameDomain`) returning structured `DeepHealReport` diagnostics.
  - Adaptive `IMeshTools_Parameters` tessellation and deterministic FNV-1a `FaceInfo::adjacency_hash` for stronger topological naming stability.
- **Industrial Direct Editing (Kernel, Core, Desktop GUI, CLI & MCP):**
  - `DeleteFace` via `BRepAlgoAPI_Defeaturing` (removes holes, fillets, and pockets while healing neighboring faces).
  - `MoveFace` (planar push/pull with live 3D drag ruler and cylindrical radius resize).
  - `SplitFace` via `BRepAlgoAPI_Section` + `BOPAlgo_Splitter` (watertight single solid with zero T-junctions).
  - `DeepHeal` parametric feature and 1-click Geometry Audit healing action.
- **AI-Agent Expansion (26 MCP Tools + CLI):**
  - Added MCP tool `cad_direct_edit` (`delete_face`, `move_face`, `split_face`, `deep_heal`) and CLI subcommands `hainbuch-cli heal` and `hainbuch-cli direct-edit`.

### Changed
- Completed pure Hainbuch CAD terminology pass across desktop UI panels and Windows installer metadata.

---

## [v4.3.0] - 2026-12-17

### Added
- **Native-Feel Desktop CAD UI Pack (`hainbuch-app`):**
  - Translucent **Heads-Up View Toolbar** floating top-center in the 3D viewport plus a bounded 24-step Camera Previous View history (`Alt+Left`).
  - **Selection Breadcrumbs** in the top-left viewport (`Part > Solid > Feature > Plane > Face > Edge`).
  - Unified Left 4-Tab Manager (**FeatureManager** | **PropertyManager** | **ConfigurationManager** | **Toleranz-Manager**) with automatic switching during feature creation and a classic split-panel toggle.
  - Collapsible Right-Hand **Task Pane** (DIN/ISO Design Library, Project File Explorer, and 8 live PBR appearance presets).
  - **Direct 3D Overlay Ruler** with `1 mm` / `Shift 5 mm` / `Alt 0.1 mm` snapping plus a 3-axis XYZ Triad gizmo.
  - Context-sensitive CommandManager highlighting and solid-aware button states.
  - 4-/8-direction **Mouse Gestures** radial wheel on right-drag (preserving short right-click context menus and an optional classic pan mode).

---

## [v4.2.0] - 2026-12-16

### Added
- **4-Stage Boolean Self-Healing & 3D-to-2D Projection (`hainbuch-kernel`):**
  - Automatic fuzzy-tolerance recovery (`1e-5` -> `1e-4` -> `5e-4` -> `ShapeFix_Shape` on deep copies) with degenerate sliver rejection (`< 1e-5 mm³`).
  - Exact analytical 3D-to-2D projection (`project_face_boundary_2d`, `project_edges_to_plane_2d`) for Convert Entities (`Elemente übernehmen`) and full B-Rep geometry audit (`validate_geometry_report`).
- **Automatic Sketch Repair (`hainbuch-sketch`):**
  - Conflict and redundancy auto-repair (`suggest_repairs`, `auto_repair`) and 3D projected curve import (`add_projected_entities`) with endpoint merging.
- **Profiler, CSV Design Tables, Norm Library, Feature Recognition, Modal FEM & Motion Study (`hainbuch-core`):**
  - Per-feature rebuild profiler (`FeatureTiming`) and `GeometryAuditReport` on `RebuildOutput`.
  - CSV Configuration Design Tables (`export_configurations_csv`, `import_configurations_csv`) supporting parameter overrides, `$MATERIAL`, and `$SUPPRESS:<FeatureName>`.
  - 7 built-in DIN/ISO norm design library components (`din6885_keyway`, `din3771_oring_groove`, `din76_thread_undercut`, `iso4762_m8_cbore`, `iso4762_m10_cbore`, `bolt_circle_6x_m8`, `din82_knurl_rge08`).
  - Automatic STEP/B-Rep feature recognition (`recognize_brep_features`: holes, threads, fillets, chamfers, pockets/slots).
  - Linear-elastic 3D **Modal Analysis** (`run_modal_analysis`, ordered natural frequencies in Hz).
  - Assembly mate diagnostics (`MateDiagnostic`), assembly cut-hole features, multi-frame kinematic **Motion Study** (`run_motion_study`), and exploded drawing views + title block templates.
- **AI-Agent Platform (25 MCP Tools):**
  - Added `cad_design_table`, `cad_modal_analysis`, `cad_motion_study`, and B-Rep feature recognition tool + CLI commands.

---

## [v4.1.0] - 2026-12-16

### Added
- **True 3D Helical Threads, DIN 82 Knurling & Grooves (`hainbuch-kernel`, `hainbuch-core`):**
  - Analytical 3D ISO 68-1 / DIN 13 helical internal and external threads (`apply_helical_thread`, right-hand & left-hand).
  - True 3D DIN 82 knurling (`apply_knurl`: `RAA`, `RGE`, `RBL`, `RBR`) and 360° DIN 76 / DIN 3771 revolved grooves (`apply_revolved_groove`).
  - ISO 261 / DIN 13 / ISO 228 / DIN 82 / DIN 76 engineering database and coordinate-independent multi-axis thread & knurl recognizer (`threads.rs`).
- **DIN ISO 6410-1 Drawings & Synchronized CAM Tapping:**
  - Automatic 270° (3/4) thread arcs and DIN 82 knurl callouts in SVG, PDF, and DXF drawings.
  - Multi-axis CAM tapping operation (**OP 3C**) for Fanuc (`G84`), Siemens 840D (`CYCLE84` + `CYCLE800`), and Heidenhain TNC (`CYCL DEF 207` + `PLANE SPATIAL`).
- **5-Zone Desktop CAD Interface (`hainbuch-app`):**
  - Classic menu bar, grouped CommandManager, collapsible/resizable FeatureManager with drag-and-drop & rollback bar, PropertyManager, bright studio 3D viewport, and live-coordinate status bar.

---

## [v4.0.0] - 2026-12-16

### Added
- **Thread-Safe Kernel & Industrial Geometry (`hainbuch-kernel`):**
  - Recursive mutex hardening across all OCCT calls (verified under 16-thread stress testing), concave bore detection (`FaceInfo::is_internal`), exact `BRepExtrema_DistShapeShape` measurement, and arbitrary 3D profile sweeps (`BRepOffsetAPI_MakePipeShell`).
- **Next-Gen 2D Constraint Solver (`hainbuch-sketch`):**
  - Connected-component decomposition with row-equilibrated damped Householder QR solver, singularity-free `atan2` angle & smooth tangent constraints, and coincident-aware profile extraction.
- **Quadratic Tet10 Conformal FEM, 3+2 CAM & Drawing Parity (`hainbuch-core`):**
  - Conformal 10-node quadratic tetrahedra (`ConformalTet10Gmsh` via Gmsh) with B-Rep face boundary conditions (`fixed_face_ids`, `load_face_ids`) and stress-tensor averaging.
  - Helical circular milling, drop-cutter gouge protection, true 3+2 tilted planes, scale-independent half-section views, and 45° ISO hatching across SVG/PDF/DXF.
- **GGX PBR Desktop Viewport & 21 MCP Tools (`hainbuch-app`, `hainbuch-agent`):**
  - `wgpu` GGX Cook-Torrance PBR shader with 3D FEM Von-Mises heatmap and 3D CAM toolpath overlays, interactive 3D drag gizmos, async FEM worker, pure-Rust DEFLATE PNG software renderer with 2× SSAA and `F<id>` face badges, and expansion from 15 to 21 MCP tools.

---

## [v3.2.0] - 2026-12-15

### Added
- **AI-Agent Automation Platform (`crates/hainbuch-agent`):**
  - Official **MCP `2024-11-05`** JSON-RPC 2.0 stdio server (`hainbuch-mcp`) with 15 typed CAD tools, topological inspection, transactional `dry_run` + `auto_rollback_on_error`, and zero-GPU 3D PNG software renderer.
  - Headless `--json` CLI (`hainbuch-cli`), `AGENTS.md`, and `docs/AI_AGENT_GUIDE.md`.
- **6 Parametric Reference Planes & 26-Hotzone View Cube (`v3.1.x` – `v3.2.0`):**
  - Full 6 standard right-handed planes (`front`, `back`, `top`, `bottom`, `right`, `left`), parametric user planes (`OffsetAngle`, `ParallelToFace`, `MidplaneBetweenFaces`, `TangentToCylinder`, `ThroughThreePoints`), dynamic 3D plane rendering, and 26-zone interactive View Cube.
- **Strict CAD Reliability Fixes:**
  - Immediate abort on failed pattern instances (`<= 256` limit), elimination of silent numeric ID fallbacks for planes/shells/face sketches, and comprehensive `NaN`/`Inf`/dimension validation.

---

## [v2.0.0] - 2026-12-14

### Added
- **Parametric Mechanical CAD Foundation:**
  - Core 5-crate Rust + OpenCASCADE 7.9 architecture (`hainbuch-sketch`, `hainbuch-kernel`, `hainbuch-core`, `hainbuch-web`, `hainbuch-app`).
  - B-Rep solid validation and healing (`BRepCheck_Analyzer` + `ShapeFix_Shape`), incremental `RebuildCache`, topological edge/face naming, Forward-Mode AD sparse 2D constraint solver, `.hcad` schema v2, multi-part Assemblies (`.hcasm`), HLR 2D Technical Drawings (`.hcdrw` -> SVG/PDF/DXF), linear-elastic Hex8 FEM, 2.5D/3-Axis/5-Axis CAM with G-Code export, and portable `.hcproj` ZIP project packages.
