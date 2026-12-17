# Hainbuch CAD

[![Cross-Platform CI](https://github.com/server-elo/hainbuch-cad/actions/workflows/ci.yml/badge.svg)](https://github.com/server-elo/hainbuch-cad/actions/workflows/ci.yml)
[![Cross-Platform Release](https://github.com/server-elo/hainbuch-cad/actions/workflows/build-windows.yml/badge.svg)](https://github.com/server-elo/hainbuch-cad/actions/workflows/build-windows.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](LICENSE-MIT)

Cross-platform parametric 3D mechanical CAD application built in **Rust** + **OpenCASCADE Technology (OCCT)** + **`wgpu` / `egui`** (native **Metal** on macOS, **DirectX 12 / Vulkan** on Windows, **Vulkan** on Linux), featuring direct B-Rep modeling, conformal Tet4/Tet10 FEM & modal analysis, 2.5D/3-axis/3+2 CAM, ISO technical drawings, an offline Web CAD server, and a first-class AI-agent automation platform (`hainbuch-mcp` & `hainbuch-cli`).

---

## Architecture (6 Workspace Crates)

| Crate | Purpose |
| --- | --- |
| **`crates/hainbuch-sketch`** | Pure-Rust 2D parametric sketch model, connected-component decomposition, exact Forward-Mode AD damped Householder QR constraint solver (`Horizontal`, `Vertical`, `Coincident`, `Distance`, `Radius`, `Parallel`, `Perpendicular`, `Concentric`, `Angle`, `Tangent`, etc.), rank-based DOF & redundancy localization, automatic geometric relation inference (`infer_relations`), automatic sketch conflict repair (`suggest_repairs` / `auto_repair`), and 3D-to-2D projected curve import. |
| **`crates/hainbuch-kernel`** | C++17 `cxx` FFI bridge over industrial **OpenCASCADE (`OCCT`)** B-Rep solid modeling: thread-safe mutex-hardened Boolean Engine 2.0 (4-stage self-healing, parallel multi-body batch booleans, guarded `ShapeUpgrade_UnifySameDomain`), extrusions, revolves, selective Fillets & Chamfers, Shell, Loft, Sweep, Draft, Patterns, true 3D ISO 68-1 helical threads, DIN 82 knurling, DIN 76/3771 grooves, direct editing (`DeleteFace` / `MoveFace` / `SplitFace` / `DeepHeal`), `BRepExtrema_DistShapeShape` measurement & collision detection, `HLRBRep_Algo` hidden-line removal, and multi-format CAD I/O. |
| **`crates/hainbuch-core`** | Parametric `FeatureManager` tree with incremental `RebuildCache` & per-feature profiler, deterministic topological edge/face naming (`adjacency_hash`), 6 standard & parametric reference planes/axes/points, CSV Configuration Design Tables, DIN/ISO Design Library, automatic STEP/B-Rep feature recognition, multi-part 6-DOF Assemblies (`.hcasm`, mates, collision, kinematic motion study, BOM), 2D ISO Technical Drawings (`.hcdrw` -> SVG/PDF/DXF), conformal Tet10/Tet4/Hex8 static & modal FEM, 2.5D/3-Axis/3+2 CAM + DIN/ISO G-Code, and portable `.hcproj` ZIP project packages. |
| **`crates/hainbuch-app`** | Native 5-zone cross-platform Desktop CAD GUI (`eframe` + `egui` + custom `wgpu` GGX PBR 3D viewport) with Heads-Up View Toolbar, Selection Breadcrumbs, unified 4-tab Manager (Feature / Property / Configuration / Tolerance), collapsible right-hand Task Pane, direct 3D drag ruler & gizmos, 4-/8-direction mouse gestures, interactive 2D Sketcher, and 2D Drawing editor. |
| **`crates/hainbuch-web`** | Lock-free Rust localhost HTTP CAD server + **100% offline** vendored Three.js (`0.168.0`) Web CAD client (`Features`, `Skizze`, `Baugruppe`, `Zeichnung`, `FEM`, `CAM`, `Auswerten`, `Vorlagen`, `Export`) — zero external CDN dependencies. |
| **`crates/hainbuch-agent`** | First-class **AI-Agent Automation Platform**: official MCP `2024-11-05` JSON-RPC 2.0 stdio server (`hainbuch-mcp`) exposing **26 typed CAD tools** + headless `--json` CLI (`hainbuch-cli`) + pure-Rust zero-GPU 3D software PNG renderer (DEFLATE, 2× SSAA, `F<id>` face badges). See [AGENTS.md](AGENTS.md) and [docs/AI_AGENT_GUIDE.md](docs/AI_AGENT_GUIDE.md). |

---

## Supported File Formats (Import & Export)

| Direction | Formats |
| --- | --- |
| **Import** | `.STEP` / `.STP` (ISO 10303), `.IGES` / `.IGS`, `.STL` (watertight solid recovery), `.BREP`, `.hcad` (Part), `.hcasm` (Assembly), `.hcproj` (Portable Project ZIP) |
| **Export** | `.STEP` (ISO 10303), `.IGES`, `.STL`, `.BREP`, `.OBJ` (Wavefront), `.glTF` (glTF 2.0 with embedded buffer & PBR material), `.SVG` / `.PDF` / `.DXF` (ISO 2D Technical Drawings), CNC G-Code (`.nc` Fanuc/ISO, `.mpf` Siemens 840D, `.h` Heidenhain TNC), `.hcad` / `.hcasm` / `.hcproj` |

---

## Build Prerequisites

Hainbuch CAD requires **Rust (stable)**, **OpenCASCADE (OCCT)**, and **Gmsh** (used as an external CLI subprocess for conformal Tet4/Tet10 FEM meshing; a built-in pure-Rust Hex8 mesher is used as fallback if Gmsh is absent).

### macOS (Apple Silicon & Intel)
```bash
brew install opencascade gmsh
HAINBUCH_REQUIRE_GMSH=1 cargo test --workspace
cargo run --release -p hainbuch-app
```

### Linux (Ubuntu / Debian)
```bash
sudo apt-get update
sudo apt-get install -y \
  libocct-data-exchange-dev \
  libocct-modeling-algorithms-dev \
  libocct-modeling-data-dev \
  libgtk-3-dev \
  gmsh
HAINBUCH_REQUIRE_GMSH=1 cargo test --workspace
cargo run --release -p hainbuch-app
```

### Windows (x64)

**Option A — conda-forge / micromamba (recommended, matches CI):**
```powershell
micromamba create -n occt-env -c conda-forge occt tbb-devel gmsh -y
$env:OCCT_ROOT = "$env:MAMBA_ROOT_PREFIX\envs\occt-env\Library"
$env:PATH = "$env:OCCT_ROOT\bin;$env:PATH"
$env:HAINBUCH_REQUIRE_GMSH = "1"
cargo test --workspace
cargo run --release -p hainbuch-app
```

**Option B — vcpkg + Gmsh:**
```powershell
vcpkg install opencascade:x64-windows
$env:OCCT_ROOT = "$env:VCPKG_ROOT\installed\x64-windows"
# Install Gmsh (https://gmsh.info/) and add gmsh.exe to PATH for Tet4/Tet10 FEM
cargo run --release -p hainbuch-app
```

---

## Viewport Controls

- **Middle-drag:** Orbit 3D camera
- **Shift + Middle-drag:** Pan
- **Right-click / Right-drag:** Context menu (short click) or 4-/8-direction Mouse Gestures radial wheel (drag)
- **Scroll / Mac Trackpad Pinch:** Zoom
- **F:** Zoom to Fit
- **Alt + Left:** Previous Camera View
- **Space:** View Orientation popup
- **O:** Toggle Perspective / Orthographic projection
- **Ctrl/Cmd + B:** Rebuild model

---

## Documentation, Examples & Governance

- **[Examples](examples/README.md)** — Ready-to-open parametric `.hcad` parts (`spannflansch_dn110.hcad`, `haltewinkel_m8.hcad`)
- **[AGENTS.md](AGENTS.md)** & **[AI-Agent Integration Guide](docs/AI_AGENT_GUIDE.md)** — Setup and reference for all **26 MCP tools** (`hainbuch-mcp`) and `hainbuch-cli`
- **[Development Roadmap](docs/ROADMAP.md)** — Milestone history from Phase 1 through v4.5.0
- **[Changelog](CHANGELOG.md)** — Detailed release notes per version
- **[Contributing](CONTRIBUTING.md)** & **[Security Policy](SECURITY.md)** — Build checks, engineering invariants, and vulnerability disclosure

---

## Licensing

Hainbuch CAD is dual-licensed under your choice of:
- **[MIT License](LICENSE-MIT)**
- **[Apache License, Version 2.0](LICENSE-APACHE)**

For attribution and compliance notices regarding OpenCASCADE Technology (LGPL-2.1 with OCCT Exception), Gmsh (GPL-2.0-or-later), vendored Three.js (MIT), Visual C++ Redistributable CRT, and Rust crate dependencies, see **[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)**.
