# AGENTS.md — Hainbuch CAD Engineering & AI-Agent Handbook

Hainbuch CAD (annotated Git tag **`v19.4.0`** & Cargo package version **`19.4.0`** on `main @ 1fc67a9`, no published GitHub Release; latest published GitHub Release: **`v19.2.1`**, `2026-12-24`) is a native **Rust + C++ OpenCASCADE** parametric 3D mechanical CAD system with a standalone manual desktop GUI (`hainbuch-app`, working independently without AI/MCP and including 4 cleanly separated Engineering Studio Labs & bundled Gmsh + CalculiX `ccx`), an offline web CAD server (`hainbuch-web`, incl. transactional `POST /api/command`), and an optional AI-agent automation layer (`hainbuch-agent`: **`hainbuch-mcp --connect`** + **`hainbuch-cli`**).

> **Version & Branch Status:**
> - **Latest Published GitHub Release (`GET /releases/latest`):** **`v19.2.1`** (`2026-12-24`).
> - **Annotated Git Tag & Cargo Package Version on `main`:** Tag **`v19.4.0`** on `main @ 1fc67a9`, Cargo package version **`19.4.0`** (**no published GitHub Release**).
> - **Current Development State (Candidate Branch):** Isolated Cycle 15 development candidate (**`v19.21`-Kandidat** on branch `fix/v19-21-workholding-evidence-integrity` @ `333c8d8`; Cargo package version unchanged at **`19.4.0`**; **unreleased / not merged to `main`, no tag or GitHub Release**). Cycles 1–15 add `f64` picking/Assembly-BVH/signatures, Schema v3 FEM model binding, supernodal Cholesky & Bernstein Tet10 certification, STEP AP242 `StrictLossless` PMI, 0-ULP `serde_json` & durable atomic file I/O, transactional manual Desktop sketching/parameters/drawings/previews, and honest OEM provenance + async Workholding Digital Twin (within the unchanged **36 CAD tools**). Local macOS ARM64 verification (`1,086 passed; 0 failed; 1 ignored` via serialized `--test-threads=1` `engineering_benchmarks`, with default 10-thread parallel `g_occt_kernel_mutex` outliers explicitly open, plus separate `1/1` nightly fuzz; `0` hosted CI check-runs on `333c8d8`) and engineering disclaimers are documented in [docs/CROSS_PLATFORM_CI_STATUS.md](docs/CROSS_PLATFORM_CI_STATUS.md).

## Workspace Layout

| Crate | Purpose |
| --- | --- |
| `crates/hainbuch-kernel` | Safe Rust + `cxx` C++17 bridge to OpenCASCADE B-Rep (`occt_bridge.cpp`), 100% mutex-hardened thread safety, Boolean Engine 2.0 (non-destructive parallel & multi-body batch booleans, 4-stage self-healing `1e-5` -> `1e-4` -> `5e-4` -> `ShapeFix_Shape` + sliver rejection, guarded `ShapeUpgrade_UnifySameDomain`), Deep Healing pipeline (`DeepHealReport`), analytical 2D Ellipses (`gp_Elips`), open/closed 2D B-Splines (`GeomAPI_Interpolate`), smooth $C^2$ 3D B-Spline sweeps (`sweep_pipe_bspline` / `sweep_polygon_bspline`), 3D text engraving/embossing, Surface Thicken & 3D Boundary Fill patches, Direct Editing (`DeleteFace` via `BRepAlgoAPI_Defeaturing`, `MoveFace`, `SplitFace`), adaptive `IMeshTools_Parameters` tessellation & deterministic FNV-1a `adjacency_hash`, exact 3D-to-2D Convert-Entities projection (`project_face_boundary_2d`, `project_edges_to_plane_2d`), B-Rep geometry quality audit (`validate_geometry_report`), `is_internal` bore concavity, true 3D ISO 68-1 helical threads (`apply_helical_thread`), DIN 82 knurling (`apply_knurl`), DIN 76/3771 revolved grooves (`apply_revolved_groove`), exact `BRepExtrema_DistShapeShape` face distance/angle, `BRepOffsetAPI_MakePipeShell` polygon sweep, HLR, half-space sections, and **STEP/IGES/STL/BREP import + STEP/IGES/STL/BREP/OBJ/glTF 2.0 export** |
| `crates/hainbuch-sketch` | 2D parametric sketch model (lines, arcs, circles, analytical ellipses, open/closed B-splines, rectangles, slots, polygons), connected-component decomposition + damped Householder QR AD solver (`ad.rs`), Skizzen-Diagnose auto-repair engine (`suggest_repairs`, `auto_repair`), 3D projected curve importer (`add_projected_entities`), singularity-free `atan2` Angle & smooth Tangent constraints, rigid `Arc`, coincident-aware profile extraction, DOF/conflict analysis |
| `crates/hainbuch-core` | Parametric `PartDocument`, incremental `RebuildCache` with per-feature `FeatureTiming` profiler & `GeometryAuditReport`, `Sketch3D` (`Line3D`, `Spline3D`, `Helix3D`), DIN 6935 Sheet Metal & exact `FlatPattern2D` unfolding + layered Laser-DXF/SVG (`sheet_metal.rs`), parametric DIN/ISO Standard Parts Toolbox (`toolbox.rs`: `DIN 912`, `DIN 933`, `DIN 934`, `DIN 125`, `DIN 7`, `DIN 625`), CSV Configuration Design Tables (`design_table.rs`), DIN/ISO Norm Design Library (`library.rs`), STEP/B-Rep automatic feature recognition (`recognize_brep_features`), multi-format CAD import (`STEP`/`IGES`/`BREP`/`STL` with SHA-256 fingerprinting), dynamic `through_all`, `RevolveCut`, `SweepProfile`, `Thread`, `Knurl`, `Groove`, `TextEngrave`, `ThickenSurface`, `FillPatch`, `DeleteFace`, `MoveFace`, `SplitFace`, `DeepHeal`, ISO 261/DIN 13/ISO 228/DIN 82/DIN 76 database & multi-axis thread recognizer (`threads.rs`), topological naming, DAG, 6-DOF Assembly solver + component Linear/Circular/Mirror patterns + flexible sub-assemblies (`flexible: bool`) + `MateDiagnostic` + `AssemblyFeature::CutHole` + kinematic `run_motion_study`, ISO 216 Multi-Sheet HLR Drawings (`A4`–`A0` × Landscape/Portrait, detail views `EINZELHEIT`, auxiliary views `HILFSANSICHT`, automatic hole tables `BOHRUNGSTABELLE`, exploded views, associative vs `(REF)` style, `TitleBlockTemplate`, DIN ISO 6410-1 3/4 thread arcs, 45° hatch, all 12 ISO-GPS GD&T symbols), Conformal Tet10/Tet4/Hex8 Static & Linear Modal FEM (`run_modal_analysis`), CAM, `.hcproj` ZIP packaging |
| `crates/hainbuch-app` | Native 5-Zone Desktop CAD GUI (`egui/eframe` + `wgpu` GGX PBR + studio backdrop + HAINBUCH-Red selection / CAD-Blue hover), **101** HiDPI vector CAD icons, dedicated `Blech` Ribbon tab, live **MMGS (mm) / IPS (Inch)** unit switch & **DE / EN** UI language toggle, Heads-Up View Toolbar + 24-step Camera History, Selection Breadcrumbs, unified 4-tab Manager (Feature / Property / Configuration / Tolerance with all 12 ISO-GPS GD&T symbols), collapsible right-hand Task Pane (DIN/ISO Normteil-Toolbox, Design Library, File Explorer, PBR presets), direct 3D overlay ruler + XYZ Triad gizmo, 4-/8-direction Mouse Gestures, dynamic 3D right-click context menus, 2D Sketcher (ellipses, B-splines, Convert Entities, all 12 constraint badges, Skizzen-Diagnose banner), Performance Evaluation profiler, Geometry Audit & B-Rep Feature Recognition dialog, Direct Editing UI, CSV Design Tables, visual Undo history, Modal FEM, Motion Study, and Multi-Sheet 2D Drawing editor |
| `crates/hainbuch-agent` | **AI-Agent platform**: `hainbuch-mcp` (MCP `2024-11-05` JSON-RPC 2.0 stdio server with **36 tools**, incl. `cad_tolerance_scan` for 360° elastic tolerance optimization & live multi-body CalculiX `ccx` solving, `cad_openfoam_cfd` for KSS/chip/windage & OpenFOAM case export, `cad_optimize_part` for closed-loop parametric auto-balancing/KSS/tolerances/tuning, `cad_plan_engineering_design`, `cad_verify_engineering`, `cad_iso286_fit`, `cad_diff_models`, `cad_convert_sheet_metal`, `cad_sheet_metal`, `cad_toolbox`, `cad_direct_edit`, `cad_featureworks` B-Rep feature recognition, `cad_design_table`, `cad_modal_analysis`, `cad_motion_study`, `cad_export` for `step|iges|stl|brep|obj|gltf` with custom deflection, Skizzen-Diagnose `auto_repair`, Convert Entities `convert_face_id`, `ellipse`/`spline` sketch entities, `sketch_3d`/`text_engrave`/`thicken_surface`/`fill_patch` features, Drawing 2.0 options, and `library_item`), `hainbuch-cli` (headless `--json` CLI incl. `tolerance-scan`/`openfoam`/`optimize`/`verify`/`dfm`/`featureworks`/`cam`/`fem`/`modal`/`heal`/`direct-edit`/`export`), pure-Rust zero-GPU 3D software renderer (`render.rs`) with DEFLATE PNG compression, 2× SSAA & `annotate_ids` Face-ID badges |
| `crates/hainbuch-web` | Localhost HTTP CAD server with **100% offline** vendored Three.js (`0.168.0`) browser client and full HTTP API integration tests |

## Build & Test Commands

```bash
# Run full workspace tests (requires Gmsh installed for conformal Tet4/Tet10 FEM tests)
HAINBUCH_REQUIRE_GMSH=1 cargo test --workspace

# Run Clippy across all crates and test targets
cargo clippy --workspace --all-targets

# Build release Desktop app + AI-Agent binaries (MCP & CLI)
cargo build --release -p hainbuch-app -p hainbuch-agent

# Smoke-test headless CLI rendering, DFM audit, direct editing, healing, CAM & multi-format export
./target/release/hainbuch-cli new /tmp/flange.hcad --template sample_flange
./target/release/hainbuch-cli render /tmp/flange.hcad /tmp/flange_quad.png --preset quad --annotate-ids
./target/release/hainbuch-cli inspect /tmp/flange.hcad
./target/release/hainbuch-cli dfm /tmp/flange.hcad
./target/release/hainbuch-cli verify /tmp/flange.hcad --step-roundtrip
./target/release/hainbuch-cli featureworks /tmp/flange.hcad
./target/release/hainbuch-cli heal /tmp/flange.hcad --out /tmp/flange_healed.hcad
./target/release/hainbuch-cli direct-edit /tmp/flange.hcad move_face --face 1 --offset 2.0 --out /tmp/flange_moved.hcad
./target/release/hainbuch-cli export /tmp/flange.hcad /tmp/flange.gltf
./target/release/hainbuch-cli modal /tmp/flange.hcad --modes 4
./target/release/hainbuch-cli cam /tmp/flange.hcad --controller siemens_840d --out /tmp/flange.mpf
```

## Using Hainbuch CAD as an AI Agent (MCP Server)

Run `./target/release/hainbuch-mcp` over `stdio` (JSON-RPC 2.0, MCP `2024-11-05`).
All **36 CAD tools** are exposed via `tools/list`, plus `hainbuch://guide` and `hainbuch://part/state` resources:

1. **Coordinate System (Right-Handed, mm):**
   - `front` (+Z), `back` (-Z), `top` (+Y), `bottom` (-Y), `right` (+X), `left` (-X)
2. **Never guess face or edge IDs:** Always call `cad_inspect_topology` with geometric filters (`planar_only`, `cylindrical_only`, `circular_only`, `normal_hint`) or render with `cad_render_views(annotate_ids: true)` before creating `SketchOnFace`, `parallel_to_face`, `shell`, `fillet`, `chamfer`, `thicken_surface`, `text_engrave` on a face, `cad_direct_edit` (`delete_face` / `move_face` / `split_face`), `cad_measure`, `convert_face_id`, or B-Rep face FEM BCs (`fixed_face_ids` / `load_face_ids`).
3. **Full Engineering Loop (36 Tools):**
   - **Document Lifecycle & Parameters:** Create/load/save/undo/parameterize models with `cad_new_part`, `cad_open`, `cad_save`, `cad_set_parameter`, `cad_undo_redo`, and inspect complete state (incl. `mesh_quality` & `inertia_kg_mm2`) via `cad_get_state`.
   - **Engineering Planning, Metrology, CFD, Closed-Loop Optimization & Independent Verification:** Validate requirements & compute DIN/ISO defaults with `cad_plan_engineering_design`, calculate ISO 286-1:2010 tolerances with `cad_iso286_fit`, compare revisions with `cad_diff_models`, run 360° elastic assembly tolerance scans, auto-defeaturing, multi-body CalculiX `.inp` export & live `ccx` solves with `cad_tolerance_scan`, analyze KSS/chip/windage & export OpenFOAM cases with `cad_openfoam_cfd`, apply closed-loop parametric auto-balancing/KSS/tolerance/material improvements with `cad_optimize_part`, and run independent deterministic acceptance audits (`B-Rep`, watertight mesh quality, mass/inertia/ISO 1940-1 balancing, 3D GD&T/runout, DFM, STEP round-trip, ISO 286, Static/Thermal/Buckling FEM) with `cad_verify_engineering`.
   - **2D/3D Sketching & Part Modeling:** Model with `cad_add_sketch` / `cad_edit_sketch` (incl. `ellipse`, `spline`, Skizzen-Diagnose `auto_repair: true` & 3D Convert Entities `convert_face_id`) and `cad_add_feature` / `cad_edit_feature` (including `cad_add_ref_plane`, `sketch_3d` [`lines`, `splines`, `helices`], `revolve_cut`, `sweep_pipe` / `sweep_profile`, `thread`, `knurl`, `groove`, `text_engrave`, `thicken_surface`, `fill_patch`, `library_item`, and threaded/countersunk `hole_wizard`).
   - **Sheet Metal (DIN 6935) & Standard Parts Toolbox:** Build 3D bent sheet-metal parts with `cad_sheet_metal`, convert imported/solid plates to sheet metal via `cad_convert_sheet_metal`, and generate parametric DIN/ISO standard parts (`din912`, `din933`, `din934`, `din125`, `din7`, `din625`) via `cad_toolbox`.
   - **Direct Editing, Diagnostics & Variants:** Perform direct B-Rep modifications and healing with `cad_direct_edit` (`delete_face` | `move_face` | `split_face` | `deep_heal`), manage variant tables with `cad_design_table`, inspect topology, DFM & auto-recognized features via `cad_inspect_topology` / `cad_dfm_check` / `cad_featureworks`, and verify exact B-Rep clearances with `cad_measure`.
   - **Simulation, Assemblies, CAM, Drawing 2.0 & Export:** Run Static/Thermal/Thermo-Mechanical/Elastoplastic/NLGEOM/Buckling FEM (`cad_run_fem`) & natural frequency analysis (`cad_modal_analysis`), solve assemblies (`cad_assembly_run`, incl. Lightweight LDR disk cache & N-body Coulomb contact FEM) & kinematic collision sweeps (`cad_motion_study`), generate Fanuc/Siemens/Heidenhain NC (`cad_cam_generate`), annotate/export ISO 216 technical drawings (`cad_drawing_annotate` + `cad_generate_drawing`), and export files via `cad_export` (`step` | `iges` | `stl` | `brep` | `obj` | `gltf`).
4. **Use Transactional Safety:** Every modeling, sheet-metal, and direct-edit tool supports `dry_run: true` and `auto_rollback_on_error: true` (enabled by default). Failed operations never corrupt the active solid.
5. **Close the Visual Loop:** After major steps, call `cad_render_views` (`preset: "quad"` or `"section_z"`, `ssaa: true` default, optional `annotate_ids: true`) — the MCP server returns a DEFLATE-compressed inline `image/png` block directly with optional `F<id>` face badges so multimodal agents can inspect geometry visually without a GPU.

## Strict Engineering Invariants (For Contributors & Coding Agents)

- **Zero silent geometric fallbacks:**
  - `linear_pattern_shape` and `circular_pattern_shape` MUST abort immediately on any failed transform or boolean fuse.
  - `RefPlaneDef` face-based references MUST NOT fall back to stale numeric face IDs on missing/ambiguous signatures.
  - `Shell` requires explicit face selection (never auto-removes face #1 or top face).
  - `SketchOnFace` never silently falls back to an unrelated plane.
  - Reject `NaN`, `Inf`, zero/negative dimensions, and `> 256` pattern instances with `DiagCode::InvalidParameter` or `E_INVALID_INPUT`.
- **Stdout cleanliness in `hainbuch-mcp` / `hainbuch-cli`:** Never print logs to `stdout`; keep OCCT `Message::DefaultMessenger()` silenced so JSON-RPC and `--json` streams stay strictly parseable.
- **Windows GUI font safety (`hainbuch-app`):** Use ASCII + Latin-1 (`Ø`, `°`, `×`, `²`, `³`, `äöü`) only in UI strings — avoid Unicode dingbats (`✓✕▲▼`) that render as `□` boxes in Windows default fonts.
- **WGSL safety (`hainbuch-app`):** Never use WGSL reserved keywords (`target`, `ref`, `filter`, `output`, `in`, `out`, `type`); Naga shader validation runs in `cargo test -p hainbuch-app`.
- **Pure Hainbuch CAD branding:** Never introduce third-party CAD trademarks in UI strings, diagnostics, documentation, or installer metadata.
