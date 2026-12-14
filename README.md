# Hainbuch CAD

Cross-platform parametric 3D mechanical CAD application built in **Rust** + **OpenCASCADE (OCCT)** + **`wgpu` / `egui`** (native **Metal** on macOS, **DirectX 12 / Vulkan** on Windows, **Vulkan** on Linux).

## Architecture

- **`crates/hainbuch-sketch`** — Pure-Rust 2D parametric sketch model, Levenberg-Marquardt constraint solver (`Horizontal`, `Vertical`, `Coincident`, `Distance`, `Radius`, `Parallel`, `Perpendicular`), and closed-profile extraction.
- **`crates/hainbuch-kernel`** — C++17 `cxx` FFI bridge over industrial **OpenCASCADE (`OCCT`)** B-Rep solid modeling: analytical circle/polygon extrusions, revolves, boolean Fuse/Cut/Common, selective/full Fillets & Chamfers, exact tessellation with per-face & per-edge IDs, exact Mass Properties, and **`.STEP` (AP214)** / **`.STL`** import & export.
- **`crates/hainbuch-core`** — SOLIDWORKS-style parametric `FeatureManager` tree, draggable Rollback Bar, ISO Metric Hole Wizard, Circular Bolt Patterns, engineering material library, undo/redo, and portable `.hcad` JSON project files.
- **`crates/hainbuch-app`** — Native cross-platform GUI (`eframe` + `egui` + custom `wgpu` 3D CAD viewport with 3-point studio lighting, crisp B-Rep edge rendering, face/edge ray-picking, live Section View clipping plane, Measure Tool, and Heads-Up View Toolbar).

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
