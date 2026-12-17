# Changelog

All notable changes to **Hainbuch CAD** are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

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
