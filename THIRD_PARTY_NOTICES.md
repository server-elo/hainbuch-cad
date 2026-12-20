# Third-Party Notices and License Compliance

Hainbuch CAD itself is dual-licensed under the **MIT License** (`LICENSE-MIT`) and the **Apache License, Version 2.0** (`LICENSE-APACHE`), at your option.

Hainbuch CAD integrates or redistributes the following third-party software components, each governed by its own license terms.

---

## 1. OpenCASCADE Technology (OCCT)

- **License:** GNU Lesser General Public License, Version 2.1 (LGPL-2.1) with the Open CASCADE Exception version 1.0 (full text included in `LICENSE-LGPL-2.1`)
- **Upstream Project & Source Code:** <https://dev.opencascade.org/>
- **Copyright:** Open CASCADE SAS and contributors
- **Integration & Dynamic Linking Notice:**
  - Hainbuch CAD links **dynamically** against unmodified OpenCASCADE Technology shared libraries (`.dll` on Windows, `.dylib` on macOS, `.so` on Linux) through the C++ FFI bridge in `crates/hainbuch-kernel`.
  - Users may replace the bundled OpenCASCADE shared libraries with a binary-compatible version built from upstream or modified OCCT source code in accordance with LGPL-2.1 and the Open CASCADE Exception (`LICENSE-LGPL-2.1`).
  - Full OCCT source code and license text are available in `LICENSE-LGPL-2.1` and upstream at <https://dev.opencascade.org/> and <https://github.com/Open-Cascade-SAS/OCCT>.

---

## 2. Gmsh

- **License:** GNU General Public License, Version 2.0 or later (GPL-2.0-or-later) with the Gmsh linking exception (full text included in `LICENSE-GPL-2.0`)
- **Upstream Project & Source Code:** <https://gmsh.info/>
- **Copyright:** Christophe Geuzaine, Jean-Francois Remacle, and Gmsh contributors
- **Standalone Process Boundary:**
  - Hainbuch CAD does **not** link against `libgmsh`. Instead, `crates/hainbuch-core` invokes the standalone `gmsh` command-line executable as an independent external subprocess (exchanging `.brep` / `.msh` files on disk) for optional conformal Tet4/Tet10 FEM meshing.
  - If `gmsh` is not present, Hainbuch CAD falls back to its built-in pure-Rust Hex8 voxel mesher.
- **GPL-2.0 Written Offer for Corresponding Source Code:**
  - Where prebuilt Hainbuch CAD release packages (Windows Setup/Portable, macOS `.app`/`.dmg`, Linux `.tar.gz`) bundle an unmodified `gmsh` binary alongside Hainbuch CAD, a verbatim copy of the GNU GPL v2.0 license is included in `LICENSE-GPL-2.0`, and you may obtain the exact corresponding source code for the bundled Gmsh version directly from <https://gmsh.info/src/> or <https://gitlab.onelab.info/gmsh/gmsh>, or request a copy of the corresponding source code by opening an issue at <https://github.com/server-elo/hainbuch-cad/issues> for a period of at least three (3) years from the date of distribution, for a charge no more than the cost of physically performing source distribution.

---

## 3. CalculiX CrunchiX (`ccx`)

- **License:** GNU General Public License, Version 2.0 (GPL-2.0, full text included in `LICENSE-GPL-2.0`)
- **Upstream Project & Source Code:** <https://www.calculix.de/> / <https://www.dhondt.de/>
- **Copyright:** Guido Dhondt, Klaus Wittig, and CalculiX contributors (with SPOOLES / ARPACK solver libraries)
- **Standalone Process Boundary:**
  - Hainbuch CAD does **not** link against CalculiX source or libraries. Instead, `crates/hainbuch-core` exports standard `.inp` decks and invokes the standalone `ccx` command-line executable as an independent external subprocess (exchanging `.inp` / `.frd` / `.dat` files on disk) for optional nonlinear contact & bolt pre-tension FEA.
- **GPL-2.0 Written Offer for Corresponding Source Code:**
  - Where prebuilt Hainbuch CAD release packages (Windows Setup/Portable, macOS `.app`/`.dmg`, Linux `.deb`/`.tar.gz`) bundle an unmodified `ccx` binary alongside Hainbuch CAD, a verbatim copy of the GNU GPL v2.0 license is included in `LICENSE-GPL-2.0`, and you may obtain the exact corresponding source code directly from <https://www.dhondt.de/>, or request a copy of the corresponding source code by opening an issue at <https://github.com/server-elo/hainbuch-cad/issues> for a period of at least three (3) years from the date of distribution, for a charge no more than the cost of physically performing source distribution.

---

## 4. Three.js

- **License:** MIT License
- **Upstream Project:** <https://threejs.org/> (<https://github.com/mrdoob/three.js>)
- **Copyright:** Copyright © 2010–2026 three.js authors
- **Distribution:** Vendored locally in `crates/hainbuch-web/web/vendor/three/` so the Hainbuch Web CAD client runs 100% offline without external CDN dependencies.

---

## 5. Microsoft Visual C++ Redistributable CRT (Windows Releases Only)

- **License:** Microsoft Software License Terms for Visual Studio Redistributable Code
- **Source:** Redistributed strictly from Microsoft Visual Studio's official `VC\Redist\MSVC\<version>\x64\Microsoft.VC*.CRT` directory during official GitHub Actions release builds (never copied from `C:\Windows\System32`).
- **Scope:** Includes only the permitted Visual C++ runtime libraries (`vcruntime140*.dll`, `msvcp140*.dll`, `concrt140*.dll`) required by OpenCASCADE and native Windows binaries.

---

## 6. Key Rust Crate Dependencies

Hainbuch CAD depends on open-source Rust crates from [crates.io](https://crates.io/), all licensed under permissive **MIT** and/or **Apache-2.0** licenses (and compatible permissive licenses such as `Unicode-3.0` / `BSD-3-Clause` / `Zlib` for transitive dependencies):

| Crate | Purpose | License |
| --- | --- | --- |
| `eframe` / `egui` / `egui-wgpu` | Native cross-platform immediate-mode GUI framework | MIT OR Apache-2.0 |
| `wgpu` / `naga` | Cross-platform GPU rendering (Metal / DX12 / Vulkan) & WGSL validation | MIT OR Apache-2.0 |
| `cxx` / `cxx-build` | Safe Rust–C++17 FFI bridge for OpenCASCADE | MIT OR Apache-2.0 |
| `glam` | 3D linear algebra vectors & matrices | MIT OR Apache-2.0 |
| `serde` / `serde_json` | Document serialization (`.hcad`, `.hcasm`, `.hcdrw`, JSON-RPC) | MIT OR Apache-2.0 |
| `bytemuck` | Zero-copy GPU vertex/uniform buffer casting | Zlib OR Apache-2.0 OR MIT |
| `thiserror` | Structured Rust error types | MIT OR Apache-2.0 |
| `rfd` | Native OS file open/save dialogs | MIT |
| `log` / `env_logger` | Diagnostic logging | MIT OR Apache-2.0 |

For the complete transitive dependency graph and exact crate versions, inspect `Cargo.lock` or run `cargo metadata --format-version 1`.
