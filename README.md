# Hainbuch CAD

Cross-platform parametric 3D mechanical CAD application built in **Rust** + **OpenCASCADE (OCCT)** + **`wgpu` / `egui`** (native **Metal** on macOS, **DirectX 12 / Vulkan** on Windows, **Vulkan** on Linux).

## Architecture

- **`crates/hainbuch-sketch`** — Pure-Rust 2D parametric sketch model, exact Forward-Mode AD sparse Levenberg-Marquardt constraint solver (`Horizontal`, `Vertical`, `Coincident`, `Distance`, `Radius`, `Parallel`, `Perpendicular`, `Concentric`, etc.), rank-based DOF & redundancy localization, and automatic geometric relations (`infer_relations`).
- **`crates/hainbuch-kernel`** — C++17 `cxx` FFI bridge over industrial **OpenCASCADE 7.9 (`OCCT`)** B-Rep solid modeling: analytical circle/polygon/wire extrusions, revolves, boolean Fuse/Cut/Common, selective/full Fillets & Chamfers, Shell, Loft, Sweep, Draft, Patterns, B-Rep validation & healing, rigid transforms, `BRepExtrema_DistShapeShape` collision detection, `HLRBRep_Algo` hidden-line removal, `BRepClass3d_SolidClassifier`, and **`.STEP` / `.IGES` / `.STL` / `.BREP`** import & export.
- **`crates/hainbuch-core`** — SOLIDWORKS-style parametric `FeatureManager` tree with incremental rebuild cache, topological edge/face naming, reference geometry (`RefPlane`, `RefAxis`, `RefPoint`), folders & part configurations (`.hcad`), multi-part Assemblies (`.hcasm`, Mates, Collision, BOM), 2D Technical Drawings (`.hcdrw`, SVG/PDF/DXF), 3D H8 linear-elastic FEM solver, and 2.5D/3-Axis/5-Axis CAM + DIN/ISO G-Code generator.
- **`crates/hainbuch-web`** — Lock-free Rust HTTP CAD server + Three.js industrial Web CAD client (`Features`, `Skizze`, `Baugruppe`, `Zeichnung`, `FEM`, `CAM`, `Auswerten`, `Vorlagen`, `Export`).
- **`crates/hainbuch-app`** — Native cross-platform GUI (`eframe` + `egui` + custom `wgpu` 3D CAD viewport).

## Build Prerequisites

### macOS (Apple Silicon & Intel)
```bash
brew install opencascade
cargo run --release -p hainbuch-app
```

### Windows (x64 / ARM64)
```powershell
vcpkg install opencascade:x64-windows
$env:OCCT_ROOT = "$env:VCPKG_ROOT\installed\x64-windows"
cargo run --release -p hainbuch-app
```

### Linux (Ubuntu / Debian)
```bash
sudo apt install libocct-data-exchange-dev libocct-modeling-algorithms-dev libocct-modeling-data-dev libgtk-3-dev
cargo run --release -p hainbuch-app
```

## Controls
- **Middle-drag or Right-drag:** Orbit 3D camera
- **Shift + Middle/Right-drag:** Pan
- **Scroll:** Zoom
- **F:** Zoom to Fit
- **Space:** View Orientation popup
- **Ctrl/Cmd + B:** Rebuild model

## Roadmap
- **[Entwicklungs-Roadmap (SolidWorks-Niveau)](docs/ROADMAP.md)** — Phasenplan für Kernel-Stabilität, inkrementellen Rebuild, Topological Naming, Baugruppen, technische Zeichnungen und CAM.
