# AGENTS.md — Hainbuch CAD Engineering & AI-Agent Handbook

Hainbuch CAD is a native **Rust + C++ OpenCASCADE 7.9** parametric 3D mechanical CAD system with a desktop GUI (`hainbuch-app`), web server (`hainbuch-web`), and first-class AI-agent automation layer (`hainbuch-agent`: **`hainbuch-mcp`** + **`hainbuch-cli`**).

## Workspace Layout

| Crate | Purpose |
| --- | --- |
| `crates/hainbuch-kernel` | Safe Rust + `cxx` C++ bridge to OpenCASCADE B-Rep (`occt_bridge.cpp`), 100% mutex-hardened thread safety, 4-stage boolean self-healing (`1e-5` -> `1e-4` -> `5e-4` -> `ShapeFix_Shape` + sliver rejection), exact 3D-to-2D Convert-Entities projection (`project_face_boundary_2d`, `project_edges_to_plane_2d`), B-Rep geometry quality audit (`validate_geometry_report`), `is_internal` bore concavity, true 3D ISO 68-1 helical threads (`apply_helical_thread`), DIN 82 knurling (`apply_knurl`), DIN 76/3771 revolved grooves (`apply_revolved_groove`), exact `BRepExtrema_DistShapeShape` face distance/angle, `BRepOffsetAPI_MakePipeShell` polygon sweep, tessellation, HLR, half-space sections, STEP/STL/IGES/BREP I/O |
| `crates/hainbuch-sketch` | 2D parametric sketch model, connected-component decomposition + damped Householder QR AD solver (`ad.rs`), SketchXpert auto-repair engine (`suggest_repairs`, `auto_repair`), 3D projected curve importer (`add_projected_entities`), singularity-free `atan2` Angle & smooth Tangent constraints, rigid `Arc`, coincident-aware profile extraction, DOF/conflict analysis |
| `crates/hainbuch-core` | Parametric `PartDocument`, incremental `RebuildCache` with per-feature `FeatureTiming` profiler & `GeometryAuditReport`, CSV Configuration Design Tables (`design_table.rs`), DIN/ISO Norm Design Library (`library.rs`), STEP/B-Rep FeatureWorks recognizer (`featureworks.rs`), dynamic `through_all`, `RevolveCut`, `SweepProfile`, `Thread`, `Knurl`, `Groove`, ISO 261/DIN 13/ISO 228/DIN 82/DIN 76 database & multi-axis thread recognizer (`threads.rs`), topological naming, DAG, 6-DOF Assembly solver + `MateDiagnostic` + `AssemblyFeature::CutHole` + kinematic `run_motion_study`, HLR Drawings (exploded views, associative vs `(REF)` style, `TitleBlockTemplate`, DIN ISO 6410-1 3/4 thread arcs, 45° hatch), Conformal Tet10/Tet4/Hex8 Static & Linear Modal FEM (`run_modal_analysis`), CAM, `.hcproj` ZIP packaging |
| `crates/hainbuch-app` | Native SOLIDWORKS 5-Zone Desktop CAD GUI v4.2 (`egui/eframe` + `wgpu` GGX PBR + light studio backdrop + HAINBUCH-Red selection / CAD-Blue hover), dynamic 3D right-click context menus, 2D Sketcher Convert Entities + all 12 constraint badges + SketchXpert banner, Leistungsbewertung profiler, Geometriepruefung & FeatureWorks dialog, CSV Design Tables, Norm Design Library, visual Undo history, Modal FEM, Motion Study, collapsible/resizable FeatureManager & PropertyManager, interactive 2D Drawing editor |
| `crates/hainbuch-agent` | **AI-Agent platform**: `hainbuch-mcp` (MCP `2024-11-05` JSON-RPC 2.0 stdio server with **25 tools**, incl. `cad_featureworks`, `cad_design_table`, `cad_modal_analysis`, `cad_motion_study`, SketchXpert `auto_repair`, Convert Entities `convert_face_id`, and `library_item`), `hainbuch-cli` (headless `--json` CLI incl. `dfm`/`featureworks`/`cam`/`fem`/`modal`), pure-Rust zero-GPU 3D software renderer (`render.rs`) with DEFLATE PNG compression, 2× SSAA & `annotate_ids` Face-ID badges |
| `crates/hainbuch-web` | Optional local HTTP server / browser preview |

## Build & Test Commands

```bash
# Run full workspace tests (requires Gmsh installed for conformal Tet4/Tet10 FEM tests)
HAINBUCH_REQUIRE_GMSH=1 cargo test --workspace

# Build release Desktop app + AI-Agent binaries (MCP & CLI)
cargo build --release -p hainbuch-app -p hainbuch-agent

# Smoke-test headless CLI rendering, DFM audit, CAM & inspection
./target/release/hainbuch-cli new /tmp/flange.hcad --template sample_flange
./target/release/hainbuch-cli render /tmp/flange.hcad /tmp/flange_quad.png --preset quad --annotate-ids
./target/release/hainbuch-cli inspect /tmp/flange.hcad
./target/release/hainbuch-cli dfm /tmp/flange.hcad
./target/release/hainbuch-cli featureworks /tmp/flange.hcad
./target/release/hainbuch-cli modal /tmp/flange.hcad --modes 4
./target/release/hainbuch-cli cam /tmp/flange.hcad --controller siemens_840d --out /tmp/flange.mpf
```

## Using Hainbuch CAD as an AI Agent (MCP Server)

Run `./target/release/hainbuch-mcp` over `stdio` (JSON-RPC 2.0, MCP `2024-11-05`).
All **25 CAD tools** are exposed via `tools/list`, plus `hainbuch://guide` and `hainbuch://part/state` resources:

1. **Coordinate System (Right-Handed, mm):**
   - `front` (+Z), `back` (-Z), `top` (+Y), `bottom` (-Y), `right` (+X), `left` (-X)
2. **Never guess face or edge IDs:** Always call `cad_inspect_topology` with geometric filters (`planar_only`, `cylindrical_only`, `circular_only`, `normal_hint`) or render with `cad_render_views(annotate_ids: true)` before creating `SketchOnFace`, `parallel_to_face`, `shell`, `fillet`, `chamfer`, `cad_measure`, `convert_face_id`, or B-Rep face FEM BCs (`fixed_face_ids` / `load_face_ids`).
3. **Full Engineering Loop (25 Tools):** Model with `cad_add_sketch` / `cad_edit_sketch` (incl. SketchXpert `auto_repair: true` & 3D Convert Entities `convert_face_id`) / `cad_add_feature` (including `revolve_cut`, `sweep_profile`, `thread`, `knurl`, `groove`, `library_item`, and threaded/countersunk `hole_wizard`), manage variant tables with `cad_design_table`, inspect profiler timings, geometry quality & auto-recognized ISO threads/knurls via `cad_get_state` / `cad_inspect_topology` / `cad_dfm_check` / `cad_featureworks`, verify exact B-Rep clearances with `cad_measure`, run static `tet10` FEM (`cad_run_fem`) & natural frequency analysis (`cad_modal_analysis`), solve assemblies (`cad_assembly_run`) & kinematic collision sweeps (`cad_motion_study`), generate Fanuc/Siemens/Heidenhain NC (`cad_cam_generate`), and annotate/export ISO drawings (`cad_drawing_annotate` + `cad_generate_drawing`).
4. **Use Transactional Safety:** Every modeling tool supports `dry_run: true` and `auto_rollback_on_error: true` (enabled by default). Failed operations never corrupt the active solid.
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
