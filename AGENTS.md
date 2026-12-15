# AGENTS.md — Hainbuch CAD Engineering & AI-Agent Handbook

Hainbuch CAD is a native **Rust + C++ OpenCASCADE 7.9** parametric 3D mechanical CAD system with a desktop GUI (`hainbuch-app`), web server (`hainbuch-web`), and first-class AI-agent automation layer (`hainbuch-agent`: **`hainbuch-mcp`** + **`hainbuch-cli`**).

## Workspace Layout

| Crate | Purpose |
| --- | --- |
| `crates/hainbuch-kernel` | Safe Rust + `cxx` C++ bridge to OpenCASCADE B-Rep (`occt_bridge.cpp`), 100% mutex-hardened thread safety, `is_internal` bore concavity, exact `BRepExtrema_DistShapeShape` face distance/angle, `BRepOffsetAPI_MakePipeShell` polygon sweep, tessellation, HLR, half-space sections, STEP/STL/IGES/BREP I/O |
| `crates/hainbuch-sketch` | 2D parametric sketch model, connected-component decomposition + damped Householder QR AD solver (`ad.rs`), singularity-free `atan2` Angle & smooth Tangent constraints, rigid `Arc`, coincident-aware profile extraction, DOF/conflict analysis |
| `crates/hainbuch-core` | Parametric `PartDocument`, incremental `RebuildCache`, dynamic `through_all`, `RevolveCut` & `SweepProfile`, topological naming, DAG, global-nullspace 6-DOF Assembly solver + AABB broadphase, HLR Drawings (SVG/PDF/DXF parity + 45° section hatching), Conformal Tet10/Tet4/Hex8 FEM with B-Rep face BCs, CAM (`is_internal` holes, helical bores, 3+2 Siemens/Heidenhain), `.hcproj` ZIP packaging |
| `crates/hainbuch-app` | Native `wgpu` GGX PBR + studio Fresnel + 3D FEM/CAM overlay desktop CAD GUI (`egui/eframe`), smooth camera transitions, 3D drag gizmos, PID-safe autosave, non-blocking FEM background worker, interactive 2D Drawing editor & 2D Sketcher |
| `crates/hainbuch-agent` | **AI-Agent platform**: `hainbuch-mcp` (MCP `2024-11-05` JSON-RPC 2.0 stdio server with **21 tools**), `hainbuch-cli` (headless `--json` CLI incl. `dfm`/`cam`), pure-Rust zero-GPU 3D software renderer (`render.rs`) with DEFLATE PNG compression, 2× SSAA & `annotate_ids` Face-ID badges |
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
./target/release/hainbuch-cli cam /tmp/flange.hcad --post siemens840d -o /tmp/flange.mpf
```

## Using Hainbuch CAD as an AI Agent (MCP Server)

Run `./target/release/hainbuch-mcp` over `stdio` (JSON-RPC 2.0, MCP `2024-11-05`).
All **21 CAD tools** are exposed via `tools/list`, plus `hainbuch://guide` and `hainbuch://part/state` resources:

1. **Coordinate System (Right-Handed, mm):**
   - `front` (+Z), `back` (-Z), `top` (+Y), `bottom` (-Y), `right` (+X), `left` (-X)
2. **Never guess face or edge IDs:** Always call `cad_inspect_topology` with geometric filters (`planar_only`, `cylindrical_only`, `circular_only`, `normal_hint`) or render with `cad_render_views(annotate_ids: true)` before creating `SketchOnFace`, `parallel_to_face`, `shell`, `fillet`, `chamfer`, `cad_measure`, or B-Rep face FEM BCs (`fixed_face_ids` / `load_face_ids`).
3. **Full Engineering Loop (21 Tools):** Model with `cad_add_sketch` / `cad_edit_sketch` / `cad_add_feature` (including `revolve_cut` and `sweep_profile`), verify exact B-Rep clearances with `cad_measure`, audit manufacturability with `cad_dfm_check`, run quadratic `tet10` FEM with `cad_run_fem` (with optional `fixed_face_ids` / `load_face_ids`), solve assemblies with `cad_assembly_run`, generate Fanuc/Siemens/Heidenhain NC with `cad_cam_generate`, and annotate/export ISO drawings with `cad_drawing_annotate` + `cad_generate_drawing`.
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
