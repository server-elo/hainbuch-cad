# AGENTS.md — Hainbuch CAD Engineering & AI-Agent Handbook

Hainbuch CAD is a native **Rust + C++ OpenCASCADE 7.9** parametric 3D mechanical CAD system with a desktop GUI (`hainbuch-app`), web server (`hainbuch-web`), and first-class AI-agent automation layer (`hainbuch-agent`: **`hainbuch-mcp`** + **`hainbuch-cli`**).

## Workspace Layout

| Crate | Purpose |
| --- | --- |
| `crates/hainbuch-kernel` | Safe Rust + `cxx` C++ bridge to OpenCASCADE B-Rep (`occt_bridge.cpp`), tessellation, HLR, half-space sections, STEP/STL/IGES/BREP I/O |
| `crates/hainbuch-sketch` | 2D parametric sketch model, analytical dual-number Jacobian Levenberg-Marquardt solver, DOF/conflict analysis, closed-profile extraction |
| `crates/hainbuch-core` | Parametric `PartDocument`, incremental `RebuildCache`, topological naming (`FaceSignature`/`EdgeSignature`), DAG, 6-DOF Assembly solver, HLR Drawings (SVG/PDF/DXF), Conformal Tet4/Hex8 FEM, CAM, `.hcproj` ZIP packaging |
| `crates/hainbuch-app` | Native `wgpu` + `egui/eframe` desktop CAD GUI (Ribbon, FeatureManager, PropertyManager, 2D Sketcher, 3D Viewport, View Cube) |
| `crates/hainbuch-agent` | **AI-Agent platform**: `hainbuch-mcp` (MCP `2024-11-05` JSON-RPC 2.0 stdio server), `hainbuch-cli` (headless `--json` CLI), pure-Rust zero-GPU 3D software renderer (`render.rs`) |
| `crates/hainbuch-web` | Optional local HTTP server / browser preview |

## Build & Test Commands

```bash
# Run full workspace tests (requires Gmsh installed for conformal Tet4 FEM tests)
HAINBUCH_REQUIRE_GMSH=1 cargo test --workspace

# Build release Desktop app + AI-Agent binaries (MCP & CLI)
cargo build --release -p hainbuch-app -p hainbuch-agent

# Smoke-test headless CLI rendering & inspection
./target/release/hainbuch-cli new /tmp/flange.hcad --template sample_flange
./target/release/hainbuch-cli render /tmp/flange.hcad /tmp/flange_quad.png --preset quad
./target/release/hainbuch-cli inspect /tmp/flange.hcad
```

## Using Hainbuch CAD as an AI Agent (MCP Server)

Run `./target/release/hainbuch-mcp` over `stdio` (JSON-RPC 2.0, MCP `2024-11-05`).
All 15 CAD tools are exposed via `tools/list`, plus `hainbuch://guide` and `hainbuch://part/state` resources:

1. **Coordinate System (Right-Handed, mm):**
   - `front` (+Z), `back` (-Z), `top` (+Y), `bottom` (-Y), `right` (+X), `left` (-X)
2. **Never guess face or edge IDs:** Always call `cad_inspect_topology` with geometric filters (`planar_only`, `cylindrical_only`, `circular_only`, `normal_hint`) before creating `SketchOnFace`, `parallel_to_face`, `shell`, `fillet`, or `chamfer`.
3. **Use Transactional Safety:** Every modeling tool supports `dry_run: true` and `auto_rollback_on_error: true` (enabled by default). Failed operations never corrupt the active solid.
4. **Close the Visual Loop:** After major steps, call `cad_render_views` (`preset: "quad"` or `"section_z"`) — the MCP server returns an inline `image/png` block directly so multimodal agents can inspect geometry visually without a GPU.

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
