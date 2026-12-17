# Contributing to Hainbuch CAD

Thank you for your interest in contributing to **Hainbuch CAD**! This guide covers local environment setup, testing, code style, and engineering invariants across all 6 workspace crates.

## Development Setup

### Prerequisites
- **Rust stable toolchain** (managed automatically via `rust-toolchain.toml`, including `rustfmt` and `clippy`)
- **C++17 compiler** (Clang on macOS, GCC/Clang on Linux, MSVC Build Tools on Windows)
- **OpenCASCADE Technology (OCCT) 7.7–7.9** development headers and libraries
- **Gmsh** (required for conformal Tet4/Tet10 FEM integration tests)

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
Option A — **conda-forge / micromamba** (matches CI):
```powershell
micromamba create -n occt-env -c conda-forge occt tbb-devel gmsh -y
$env:OCCT_ROOT = "$env:MAMBA_ROOT_PREFIX\envs\occt-env\Library"
$env:PATH = "$env:OCCT_ROOT\bin;$env:PATH"
$env:HAINBUCH_REQUIRE_GMSH = "1"
cargo test --workspace
```

Option B — **vcpkg**:
```powershell
vcpkg install opencascade:x64-windows
$env:OCCT_ROOT = "$env:VCPKG_ROOT\installed\x64-windows"
# Install Gmsh (https://gmsh.info/) and ensure gmsh.exe is on PATH
cargo test --workspace
```

## Verification Commands

Before opening a pull request, run:

```bash
# 1. Format check
cargo fmt --all -- --check

# 2. Linter across all crates and test targets
cargo clippy --workspace --all-targets

# 3. Full workspace test suite (including mandatory Gmsh conformal Tet4/Tet10 tests)
HAINBUCH_REQUIRE_GMSH=1 cargo test --workspace

# 4. Release build verification for Desktop + AI-Agent binaries
cargo build --release -p hainbuch-app -p hainbuch-agent
```

## Strict Engineering Rules

1. **Pure Hainbuch CAD Branding:** Keep all UI strings, docs, comments, and installer metadata 100% Hainbuch CAD branded without third-party CAD trademarks.
2. **ASCII / Latin-1 Desktop UI Rule (`hainbuch-app`):** All user-facing strings in `crates/hainbuch-app` MUST use strictly ASCII + Latin-1 characters (`Ø`, `°`, `×`, `²`, `³`, `äöüÄÖÜß`). Never introduce Unicode dingbats, arrows, or emoji (`✓`, `✕`, `▲`, `▼`, `⚙`) that render as missing-glyph `□` boxes on default Windows fonts.
3. **Zero Silent Geometric Fallbacks:** Pattern transforms/booleans must abort on error; `RefPlaneDef` face references must never fall back to stale numeric face IDs; `Shell` and `SketchOnFace` require explicit selections; reject `NaN`, `Inf`, zero/negative dimensions, and pattern counts `> 256`.
4. **WGSL Shader Safety (`hainbuch-app`):** Never use WGSL reserved keywords (`target`, `ref`, `filter`, `output`, `in`, `out`, `type`) in shaders. The test suite validates all shaders with `naga`.
5. **Stdout Cleanliness (`hainbuch-agent`):** `hainbuch-mcp` and `hainbuch-cli` emit machine-parseable JSON on `stdout`; direct all diagnostic logs to `stderr` and keep OCCT `Message::DefaultMessenger()` silenced.
6. **Thread-Safe OCCT Access (`hainbuch-kernel`):** Guard all OCCT modeling and data-exchange calls under `g_occt_kernel_mutex` and catch `Standard_Failure` cleanly.

## Pull Request Checklist

- [ ] Changes are scoped cleanly and follow `rustfmt` formatting
- [ ] `HAINBUCH_REQUIRE_GMSH=1 cargo test --workspace` passes with 0 failures
- [ ] `cargo clippy --workspace --all-targets` runs cleanly
- [ ] New UI strings obey the ASCII / Latin-1 rule and pure Hainbuch CAD branding
- [ ] New features or breaking changes are documented in `CHANGELOG.md` and `docs/`
- [ ] Licensing: Contributions are submitted under the dual `MIT OR Apache-2.0` license
