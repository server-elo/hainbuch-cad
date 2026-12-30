# Cycle 19C2 — Assembly Material Identity, Content-Bound STEP Cache, Per-Leaf Assembly FEM & Gmsh 4.15.2 Integrity

> **Status:** Cycle 19C2 Pure Bug-Fix Candidate — **P0 A (Assembly Material Identity, BOM, CoG, Draft Drawing & Fail-Closed Mass Exports), P1 B (Content-Bound STEP Assembly Cache), P0 C (Authoritative Per-Leaf Assembly FEM Material Binding), Package D (Pinned Linux Gmsh `4.15.2` Packaging, Honest Solver Resolution Diagnostics & Tet10 Reliability), CLI/Batch/MCP Parity (exact `36` MCP tools unchanged), and Manual Desktop UI Parity (`hainbuch-app`)** implemented and verified locally on macOS ARM64 (`Apple Silicon`, OCCT `7.9.3`, Gmsh `4.15.2-git`, CalculiX `ccx_2.23`).
> **Branch & Base:** `fix/v19-25c2-assembly-material-fem-gmsh-integrity`, base SHA `5145c17feb84f62f66e68da7412dce2ebb18870e` (`fix/v19-25c-kernel-directedit-abi-integrity`), isolated worktree `/Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-25c2-asm-mat-gmsh` (`Cargo.toml` unchanged at `19.4.0`).
> **3-Way Release & Version Distinction:**
> - Latest published GitHub Release (`/releases/latest`): **`v19.2.1`** (`2026-12-24T11:20:59Z`).
> - Annotated Git tag & Cargo package version on `main`: tag **`v19.4.0`** (`main @ 1fc67a9bf9ff94b4c57a05631e8ac06c6718e304`), Cargo **`19.4.0`** (no published GitHub Release).
> - Current branch state: unreleased **Cycle 19C2 (`v19.25.6`-Kandidat)** pure bug-fix candidate branch (`0` hosted GitHub Actions CI runs executed on this branch; no merge to `main`, no PR, no tag/release; zero production/CAM/machine approval; Cycle 20+ strictly locked).
> **Honest Platform & Validation Boundary:**
> - All runtime tests executed locally on **macOS ARM64 (`macOS 26.4`, OCCT `7.9.3`, Gmsh `4.15.2-git`, CalculiX `ccx_2.23`)**.
> - Hosted GitHub Actions **Ubuntu 22.04 (`ubuntu-22.04`) Docker `.deb`/`.tar.gz` verification**, native Linux **Debian 13 (`OCCT 7.8.1 + Gmsh 4.13.1`)**, and **Windows (`windows-latest`)** CI runners have **`0` hosted runs** on this branch and are NOT claimed as runner-verified.
> - Native desktop binary check on macOS ARM64 is a **read-only launch + `SIGTERM` smoke check only (`0` TCC bypass)**; interactive UI coverage comes from real multi-frame headless `egui` integration tests.
> - Internal cryptographic sealing (`composite_material_sha256`, `composite_model_hash`, `material_provenance_sha256`, Schema v3 FEM certificates) verifies CAD model, B-Rep, pose, mesh, and per-leaf material provenance integrity **only** — it does **NOT** constitute external physical/experimental validation (`INTERNAL_INTEGRITY_SEAL_BOUNDARY_NOTE`).

---

## 1. Executive Summary (Packages P0 A, P1 B, P0 C, Package D)

| Package | Theme & Scope | Status (Local macOS ARM64) | Key Verified Post-Fix Proof |
|---|---|---|---|
| **P0 A** | Authoritative Assembly Material Identity, BOM, CoG, Draft Assembly Drawing & Fail-Closed Mass Exports | **VERIFIED** | Direct semantic Alu6061 STEP (`examples/spannflansch_dn110.hcad`, `207,070.11 mm³`) resolves to `ImportedStepSemanticVerified` **`559.089 g`** (never `1,625.500 g` Steel); plain STEP, pre-19B4 legacy `.hcad`, and linked drifted `.hcad` resolve fail-closed to `UnassignedUnknown` (`verified_total_mass_grams = None`, `verified_center_of_gravity_mm = None`, RED **`UNBEKANNT / N/A`** across Assembly Manager, BOM, CoG, LDR, and SVG/PDF/DXF drawings with `approval_valid == false`). Mass-dependent exports (BOM CSV/JSON, URDF, mass report) fail closed leaving pre-existing sentinels **100% untouched (`0` bytes written)** while geometry-only exports (STEP, STL, draft assembly drawing) stay usable (`has_blocking_errors() == false`). Explicit source-SHA-bound manual component overrides (`assign_component_material_explicit` / `clear_component_material_override`) work with full Undo/Redo across Core, CLI/MCP, and Desktop UI. |
| **P1 B** | Content-Bound STEP Assembly Cache (`SHA-256` of CAD Bytes + Companion Sidecar) | **VERIFIED** | Replaced all `path + len + mtime` keys (`SolidCacheKey::StepFile`, disk LDR `step_content_v2`, manifest, embedded, motion, in-context) with O(1)-RAM bounded streaming FIPS 180-4 SHA-256 + companion `.pmi.json` sidecar presence/SHA-256 and concurrent-swap immutable temp-snapshot import. Replacing a STEP component with different geometry padded to **identical `179,852` B length AND identical `mtime`** immediately invalidates Full, LDR, Manifest, CLI, and Desktop caches (`207,070.11 -> 208,317.35 mm³`), while unchanged bytes preserve warm cache hits and `0` idle-frame OCCT acquisitions. |
| **P0 C** | Authoritative Per-Leaf Assembly Multi-Body Contact FEM (Core, CLI/MCP, Desktop Pair & All-Body) | **VERIFIED** | Eliminated `vec![self.doc.material; n]` in `session.rs`, `unwrap_or(config.material)` in `fem.rs`, and ALL hardcoded `MaterialKind::AlloySteel42CrMo4` in BOTH Desktop Pair (`workspaces/assembly.rs`) and All-Body UI paths. Wired `MultiBodyContactSnapshot::capture_from_assembly_authoritative` and `capture_pair_from_assembly` directly to `BuiltAssemblyPart::authoritative_material()?` + `leaf_id` + `material_provenance_sha256`. Stacked-Y `[Steel, Steel]` (`15.70 g`) vs `[Steel, Alu]` (`10.55 g`) vs `[Alu, Alu]` (`5.40 g`) produce strictly distinct `composite_material_sha256` digests and exact stiffness ordering (`disp(All-Steel) < disp(Mixed) < disp(All-Alu)`: Desktop Pair & All-Body `0.005804 < 0.012933 < 0.017594 mm`). Switching unrelated active `PartDocument` between Alu DN110 and Steel leaves hashes & displacements byte-identical (`|Δu| < 1e-12`; `3.03×` leakage eliminated). Plain STEP / legacy `.hcad` / drifted STEP fail closed while assembly geometry remains editable. |
| **Package D** | Pinned Linux Gmsh `4.15.2` Packaging, Honest Solver Resolution Diagnostics & Tet10 Reliability | **VERIFIED (Local macOS + CI Syntax/ELF Audit; Hosted Linux Runner Pending)** | Independently verified official `gmsh-4.15.2-Linux64.tgz` SHA-256 (`6c62116e...`) and extracted `bin/gmsh` SHA-256 (`9dccade5...`, `90,543,288` B, `GLIBC_2.23 <= 2.35`). Replaced Jammy APT `gmsh 4.8.4` in `build-linux` with dual-SHA-256-verified cached `4.15.2` + upgraded clean `ubuntu:22.04` Docker verification for both `.deb` and `.tar.gz` (beating competing distro `gmsh 4.8.4` on `PATH` without `GMSH_BIN`). Added typed `GmshResolutionReport`, `hainbuch-cli solver-info --json`, `cad_run_fem` `gmsh_*` provenance, Desktop FEM resolution/provenance banner + actionable `MeshingFailed` box, and 3 gate-preserving Tet10 diagnostic/untangle improvements (zero loosening of Bernstein positivity or `0`-inversion gates). |

---

## 2. Package P0 A — Assembly Material Identity, BOM, CoG, Draft Drawing & Fail-Closed Mass Exports

### 2.1 Baseline Reproduced on `5145c17feb84f62f66e68da7412dce2ebb18870e`
- **Direct semantic Alu6061 STEP (`examples/spannflansch_dn110.hcad`, `vol = 207,070.10956279 mm³`):**
  - Baseline `assembly.rs` ignored ISO 10303 semantic material metadata and misclassified direct STEP components as default `AlloySteel42CrMo4`, reporting **`1,625.500360 g`** instead of the true Alu6061 mass **`559.089296 g`** (`drw_mass = 1625.500360`, `drw_approval_valid = false`).
- **Plain STEP / active or embedded unassigned part / pre-19B4 legacy `.hcad`:**
  - Plain STEP reported an unverified Steel mass estimate; active/embedded unassigned parts and pre-19B4 legacy neutral-import `.hcad` files reported **`1,625.500360 g` Steel with `0` warnings**.
- **Desktop Assembly UI (`workspaces/assembly.rs`) & Drawing (`drawing.rs`):**
  - Rendered raw `out.total_mass_grams`, `out.center_of_gravity_mm`, `row.total_mass_grams`, and `c.mass_grams` unconditionally, and wrote `bom_to_csv(&out.bom)` directly via `std::fs::write` without fail-closed verification.

### 2.2 Post-Fix Implementation & Verified Measurements
- **Core (`crates/hainbuch-core/src/assembly.rs`, `drawing.rs`, `assembly_tests.rs`, `tests/assembly_material_cache_lab.rs`):**
  - Extended `BuiltAssemblyPart` with deterministic `leaf_id` (`"root/comp_1#0"`, nested subassembly/pattern/mirror paths), `material_status`, `verified_material`, `verified_mass_grams`, `material_provenance_detail`, `material_provenance_sha256`, `source_sha256`, `sidecar_sha256`, `source_drift_detected`, and `authoritative_material() -> Result<MaterialKind, String>`.
  - Extended `AssemblyBuildOutput` with `all_materials_verified`, `unverified_material_components`, `verified_total_mass_grams: Option<f64>`, `verified_center_of_gravity_mm: Option<[f64; 3]>`, `verified_per_leaf_materials()`, `has_any_material_source_drift()`, `export_bom_csv_checked()`, `export_bom_json_checked()`, and fail-closed gating in `export_urdf()` — intentionally NOT adding a blanket material gate to `has_blocking_errors()` so geometry stays editable and STEP/STL/draft drawing exports remain usable.
  - Added source-SHA-bound `AssemblyDocument::assign_component_material_explicit(comp_id, mat)` and `clear_component_material_override(comp_id)` with `component_material_source_bindings` preserved across JSON and `CompactAssemblySnapshot` (Undo/Redo).
  - Propagated per-leaf provenance across Full, LDR hot/cold, Manifest, BOM (`BomItem::is_mass_verified()`, `total_mass_display()`, `unit_mass_display()`), nested subassemblies, linear/circular patterns, mirrors, and `generate_assembly_drawing` / `compute_assembly_drawing_state_identity` (SVG/PDF/DXF render `"UNBEKANNT / N/A"` on unverified/drifted assemblies, zero `"0.0 g"` / `"1625.5 g"`, `approval_valid == false`; verified Alu6061 DN110 prints `"559.1 g"`).
- **CLI / Batch / MCP (`crates/hainbuch-agent/src/{session.rs, bin/hainbuch-cli.rs, mcp.rs}`, `tests/assembly_material_fem_cli_lab.rs`):**
  - Surfaced `all_materials_verified`, `unverified_material_components`, `verified_total_mass_grams` (`null` when unverified), `verified_mass_kg`, `verified_center_of_gravity_mm`, `has_material_source_drift`, and per-leaf provenance across `cad_assembly_run`, `cad_open`, `cad_get_state`, `cad_generate_drawing`, `cad_export`, and CLI `inspect`/`assembly`/`export`/`drawing`.
  - Wired `--set-material <COMP_ID|NAME>=<MAT|clear>` and `component_materials`; fail-closed mass exports (`--export-bom-csv`, `--export-bom-json`, `--export-mass-report`, `--export-urdf`) exit non-zero with `file_written: false`, `bytes_written: 0`, and pre-existing sentinels byte-identical.
  - **Exact `36` MCP tools preserved unchanged (`0` new tools).**
- **Manual Desktop UI (`crates/hainbuch-app/src/workspaces/{assembly.rs, drawing.rs}`, `app.rs`):**
  - Assembly Manager, Mass/CoG bar, LDR status badge, BOM table, per-component inspector, DOF/leaf list, and Assembly Drawing workspace (`DrawingSourceMode::ActiveAssembly` via `"2D-Baugruppenzeichnung"`) render RED/AMBER **`UNBEKANNT / N/A`** with explicit unverified/drifted component lists when `!all_materials_verified` (zero fake Steel `1,625.5 g` and zero literal `0.0 g`).
  - Wired explicit component material assignment (`assign_component_material_explicit` + `clear_component_material_override`) into the Assembly Manager inspector with full Undo/Redo support.
  - Unified fail-closed Desktop exports (`export_bom_csv_to_path`, `export_bom_json_to_path`, `export_mass_report_to_path`, `export_urdf_to_path`) reject unverified/drifted assemblies BEFORE touching disk (4/4 sentinels untouched, no `_meshes` directory created), while geometry-only `export_assembly_step_to_path`, `export_assembly_stl_to_path`, and draft assembly SVG/PDF/DXF drawing exports succeed.

---

## 3. Package P1 B — Content-Bound STEP Assembly Cache

### 3.1 Baseline Reproduced on `5145c17feb84f62f66e68da7412dce2ebb18870e`
- Padding two distinct valid STEP geometries (`examples/spannflansch_dn110.hcad` `207,070.1095627852 mm³` vs `sample_hainbuch_flange` `208,317.3516882818 mm³`) to **identical `179,852` bytes** and restoring the **exact same `mtime`** caused BOTH full warm-cache AND disk LDR warm-cache to return stale `207,070.1095627852 mm³`.

### 3.2 Post-Fix Implementation & Verified Measurements
- Replaced all `path + len + mtime` keys in `crates/hainbuch-core/src/assembly.rs` (`SolidCacheKey::StepFile`, `embedded_part_geometry_sha256`, `step_file_geometry_sha256`, disk LDR `step_content_v2:...`, manifest, motion hash, in-context BBox) with O(1)-RAM bounded streaming FIPS 180-4 SHA-256 of actual CAD bytes + companion `.pmi.json` sidecar presence & SHA-256.
- Added concurrent-swap fail-safe: single bounded regular-file read -> exact `sha256` -> immutable `create_new` RAII temp snapshot -> OCCT import + `parse_step_semantic_material` + `verify_step_material_sidecar` strictly on those exact bytes.
- Verified across Core (`assembly_material_cache_lab`), CLI (`assembly_material_fem_cli_lab`), and Desktop (`c19c2_desktop_assembly_material_identity_bom_drawing_override_and_cache_e2e`):
  - Identical `179,852` B + identical `mtime` STEP replacement invalidates warm caches immediately: **`207,070.11 -> 208,317.35 mm³`** (and material updates `Aluminum6061 -> AlloySteel42CrMo4`).
  - Unchanged STEP bytes still hit warm caches cleanly; Desktop idle Assembly frames incur **`idle_occt_acqs == 0`**.

---

## 4. Package P0 C — Authoritative Per-Leaf Assembly FEM Material Binding

### 4.1 Baseline Reproduced on `5145c17feb84f62f66e68da7412dce2ebb18870e`
- **Core (`fem.rs`):** On a stacked-Y `[Steel, Alu]` (`10.55 g`) 2-cube assembly (`2 × 10×10×10 mm`), `MultiBodyContactSnapshot::capture_from_assembly` silently accepted swapped `[Alu, Steel]` (`is_ok = true`) and wrong `[Alu, Alu]` (`is_ok = true`); `run_nbody_assembly_contact_analysis` silently fell back to `unwrap_or(config.material)` on short `len = 1` material vectors.
- **CLI/Agent (`session.rs`):** Passed `vec![self.doc.material; n]` from the unrelated active `PartDocument`, causing up to a **`3.03×`** stiffness/displacement corruption when an unrelated Aluminum vs Steel part was open.
- **Manual Desktop UI (`workspaces/assembly.rs`):** BOTH 2-body pair contact (`L2681-2695`) AND N-body all-body contact (`L2747-2751`) hardcoded `MaterialKind::AlloySteel42CrMo4`.

### 4.2 Post-Fix Implementation & Verified Measurements
- **Core (`crates/hainbuch-core/src/fem.rs`, `tests/assembly_fem_gmsh_integrity_lab.rs`):**
  - Added `leaf_id` and `material_provenance_sha256` to `ContactBodyBindingSummary` (hashed into `composite_material_sha256` and `composite_model_hash`) plus `INTERNAL_INTEGRITY_SEAL_BOUNDARY_NOTE`.
  - Added `MultiBodyContactSnapshot::capture_from_assembly_authoritative(&asm.name, &out)` and `capture_pair_from_assembly(&asm.name, &out, idx_a, idx_b)`.
  - Hardened `capture_from_assembly` and `run_nbody_assembly_contact_analysis` to reject swapped `[Alu, Steel]`, short vectors, plain STEP, pre-19B4 legacy `.hcad`, and drifted linked STEP fail-closed (zero `unwrap_or(config.material)` fallback).
- **CLI/Batch/MCP (`session.rs`, `assembly_material_fem_cli_lab.rs`):**
  - Wired `capture_from_assembly_authoritative` directly; surfaces ordered `body_materials`, `composite_material_sha256`, `composite_model_hash`, `internal_integrity_boundary_note`, and `externally_physically_validated: false`.
- **Manual Desktop UI (`workspaces/assembly.rs`):**
  - Eliminated ALL non-test hardcoded `MaterialKind::AlloySteel42CrMo4` in BOTH Pair and All-Body paths:
    - Pair UI (`"Kontakt-FEM berechnen"`) wired strictly to `MultiBodyContactSnapshot::capture_pair_from_assembly` + `run_multibody_contact_on_snapshot`.
    - All-Body UI (`"N-Koerper Kontakt-FEM (Alle)"`) wired strictly to `MultiBodyContactSnapshot::capture_from_assembly_authoritative` + `run_nbody_contact_on_snapshot`.
  - Displays per-leaf `(leaf_id, material)`, `composite_material_sha256`, `composite_model_hash`, and `INTERNAL_INTEGRITY_SEAL_BOUNDARY_NOTE`.
  - **Verified Desktop Multi-Frame `egui` Measurements** (`2 × 10×10×10 mm` stacked-Y, Bonded, `Fy = -5,000 N`, `grid_resolution = 5`, live Gmsh `4.15.2-git`):
    - **All-Steel `[Steel, Steel]` (`15.70 g`):** Pair `u_max = 0.005804 mm` | All-Body `u_max = 0.005804 mm`
    - **Mixed `[Steel, Alu]` (`10.55 g`):** Pair `u_max = 0.012933 mm` | All-Body `u_max = 0.012933 mm`
    - **All-Alu `[Alu, Alu]` (`5.40 g`):** Pair `u_max = 0.017594 mm` | All-Body `u_max = 0.017594 mm`
    - Strict ordering verified (`0.005804 < 0.012933 < 0.017594 mm`) with 3 strictly distinct `composite_material_sha256` digests in both paths.
    - Active unrelated `PartDocument` switch (DN110 `Aluminum6061` vs `AlloySteel42CrMo4`): byte-identical `composite_material_sha256` and `|Δu| < 1e-12` in BOTH Pair and All-Body paths.
    - Plain STEP & externally drifted STEP components fail closed with RED error banners while `set_component_pose` and assembly geometry remain 100% editable.

---

## 5. Package D — Pinned Linux Gmsh `4.15.2` Packaging, Honest Solver Diagnostics & Tet10 Reliability

### 5.1 Independent Verification of Official `gmsh-4.15.2-Linux64.tgz`
Independently fetched in `/tmp` (deleted after inspection; `0` stray files in repository):
- **Official URL:** `https://gmsh.info/bin/Linux/gmsh-4.15.2-Linux64.tgz`
- **Archive SHA-256:** `6c62116e072db29fd1f701fdb9d3d34b46ed5373545063e177b965a008274745` (**EXACT MATCH**)
- **Extracted `bin/gmsh` (`90,543,288` B) SHA-256:** `9dccade5dd1374b28c18af9085d7ce63216cf7ac39d3cefbc0adbfabafba2c7f` (**EXACT MATCH**)
- **ELF64 ABI Maxima (`.gnu.version_r` + all `1,364` `.dynsym` `*UND*` entries):**
  - `GLIBC_2.23` (`<= 2.35`), `GLIBCXX_3.4.21` (`<= 3.4.30`), `CXXABI_1.3.9` (`<= 1.3.13`), `GCC_4.3.0` (`<= 12.0.0`), `GLIBC_PRIVATE = 0`, `trailing_bytes = 0`.
- **`DT_NEEDED` Closure (20 libraries):** `17` covered directly by `SYSTEM_LIB_PREFIXES` & `DEBIAN/control` `Depends:`; `3` bundled cleanly into `$STAGE/lib/` (`libGLU.so.1`, `libXft.so.2`, `libgomp.so.1`, whose unbundled deps `libOpenGL.so.0`/`libGLX.so.0` are in `DEBIAN/control` `Depends:`). `patchelf --set-rpath '$ORIGIN/../lib'` cleanly replaces upstream RUNPATH.

### 5.2 Ubuntu 22.04 CI Packaging & Docker `.deb` / `.tar.gz` Verification Contract (`.github/workflows/build-windows.yml`, `build-linux` Only)
- Removed APT `gmsh` (`4.8.4`) from `build-linux`; added `actions/cache@v5` (`~/.local/gmsh-4.15.2`) with unconditional dual-SHA-256 verification (archive + binary, re-verified on every cache hit + `--version == 4.15.2`).
- Added `"gmsh"` to `required_bins` in the ELF ABI / `.deb Depends` provider audit + post-`patchelf` `gmsh --version == 4.15.2` assertion without `LD_LIBRARY_PATH`.
- Clean `ubuntu:22.04` Docker verification for **BOTH `.deb` AND `.tar.gz`**:
  1. **Phase 1 (Zero Dependency Masking):** Install `.deb` on bare `ubuntu:22.04` and run `verify_tree_ldd /opt/hainbuch-cad` BEFORE adding any test-harness packages.
  2. **Phase 2 (Competing Distro Gmsh Test):** Install Ubuntu Jammy distro `gmsh` (`4.8.4+ds2-2build1`) onto `/usr/bin/gmsh` and execute ALL checks under sanitized `env -u GMSH_BIN -u HAINBUCH_GMSH_BIN -u HAINBUCH_CCX_BIN -u LD_LIBRARY_PATH`.
  3. **CAD-Resolved Solver Proof:** Assert `hainbuch-cli solver-info --json` (wrapper & direct `bin/hainbuch-cli`) resolves `/opt/hainbuch-cad/bin/gmsh` (`.deb`) and `$PORTABLE/bin/gmsh` (`.tar.gz`) with `source == "BundledExeDir"` and `version == "4.15.2"` (beating `/usr/bin/gmsh` `4.8.4`).
  4. **Real Curved `Tet10` FEM Capability Proof:** Run DN110 R1.0 (`sample_flange`, `Flansch_H = 18 -> 20 mm`) conformal `Tet10` via `HAINBUCH_REQUIRE_GMSH=1 hainbuch-cli batch`, asserting `status == "Valid"`, `converged == true`, `certified_inverted_elements == 0`, `inconclusive_elements == 0`, `all_certified_positive == true`, `min_bernstein_lb > 0`, `brep_solid_sha256` change, `mass_kg(20mm) > mass_kg(18mm)`, and `gmsh_version == "4.15.2"` / `gmsh_source == "BundledExeDir"`.
  5. **Separate Virtual-Display Smoke (`virtual_display_xvfb_gui_smoke`):** Launch `/usr/bin/hainbuch-cad` and `$PORTABLE/bin/hainbuch-cad` under `xvfb-run -a -s "-screen 0 1600x1000x24"` (~2.5 s alive check, clean `SIGTERM`, `rc in {0, 143}`, zero crash signatures; clearly labeled virtual display only).
  6. **Release Guard Unchanged:** `release` job stays strictly guarded by `startsWith(github.ref, 'refs/tags/v')` (branch-only artifact uploads on non-tag / `workflow_dispatch`).
- Local workflow validation: `yaml.safe_load` PASS, `bash -n` `9/9` PASS, `ast.parse` `5/5` PASS, `json.loads` `1/1` PASS.

### 5.3 Honest Solver Diagnostics & Debian `4.13.1` vs `4.15.2` Tet10 Reliability (`fem.rs`, `hainbuch-cli.rs`, `workspaces/fem.rs`)
- Exposed `PREFERRED_VERIFIED_GMSH_VERSION = "4.15.2"`, `GmshResolutionSource` (`EnvOverride`, `BundledExeDir`, `SystemPath`, `StandardFallback`), `GmshResolutionReport`, `resolve_gmsh_solver_report()`, and honest non-monotonic `gmsh_version_provenance_note` (never claiming a false monotonic `>= 4.8` guarantee: `4.15.2` verified on Linux Debian 13 & macOS ARM64; `4.8.4` Jammy untested; `4.13.1` Debian known curved DN110 `20 mm` R1.0 single-shot failure). Broken bundled binaries in `exe-dir/bin` are probed honestly and logged in `candidates_checked` / `diagnostic`.
- Fixed 3 gate-preserving Tet10 reliability/diagnostic bugs in `fem.rs` (zero weakening of Bernstein positivity, `0`-inversion, `0`-inconclusive, or volume bounds):
  1. `extract_gmsh_diagnostic_snippet` prioritizes hard error/OptHom/Jacobian lines ahead of OCC warnings; `gmsh_output_indicates_opthom_threshold_exit` inspects untruncated `stdout+stderr`.
  2. `generate_validated_tet10_mesh` runs bounded local mid-edge untangling (`try_untangle_curved_tet10_midnodes`, unchanged strict Bernstein + volume gates) on `best_linear_valid` right after Stages 1–2 before burning `2×120 s` timeouts on Stages 3–4.
  3. All `MeshingFailed` errors carry `[gmsh_path | source | version | preferred_verified=4.15.2]` + actionable `4.15.2` upgrade guidance.
- Surfaced `GmshResolutionReport` (`source`, `resolved_path`, `version_string`, `preferred_verified_version`, `version_provenance_note`) in the Desktop FEM banner and added a structured RED `MeshingFailed` diagnostic frame in `crates/hainbuch-app/src/workspaces/fem.rs`.

---

## 6. Transparent Quiet-Host Verification Evidence Matrix (Local macOS ARM64)

All verification commands below were executed locally on **macOS ARM64 (`rustc 1.100.1`, `cargo 1.100.1`, OCCT `7.9.3`, Gmsh `4.15.2-git`, CalculiX `ccx_2.23`)** with out-of-repo NIST FTC-07 cache (`HAINBUCH_NIST_FTC07_DIR=/Users/lorenc/.gemini/antigravity/scratch/tmp/nist_ftc07_cache`, AP203 `a0bc5516...`, AP242-e2 `aa8115c1...`), enforcing `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 HAINBUCH_REQUIRE_NIST=1`. **Every run (including parallel OCCT-contention failures and the pre-existing C19C test-isolation bug caught during Run 2) is documented transparently with zero hidden retries and zero gate weakening.**

| Layer / Run | Exact Scope / Command | Result | Exact Measured Notes |
|---|---|---|---|
| **Pre-Flight Hygiene, Protected Paths & Safety Audit** | NIST SHA-256, `git diff 5145c17` protected paths, `.github/workflows/build-windows.yml` (`yaml.safe_load`, `bash -n` 9/9, `ast.parse` 5/5, `json.loads` 1/1), `mcp.rs` tool count, non-test panic & env-mutation audit | **PASS** | `0` diffs on `Cargo.toml`, `Cargo.lock`, `crates/*/Cargo.toml`, `examples/*`, `crates/hainbuch-kernel/*`, `engineering_benchmarks.rs`, `worker.rs`, and historical C17–C19C docs; `.github/workflows/build-windows.yml` strictly `build-linux` (`release` tag-only intact); exact **`36` MCP tools** (`0` new); `0` non-test panics across all 11 modified `src/` files; `0` `set_var`/`remove_var` in `app.rs` & `fem.rs`. |
| **Formatting & Strict Workspace Clippy (`--release` & dev)** | `cargo fmt --all -- --check`, `git diff --check`, `cargo clippy [--release] --workspace --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` | **PASS (`0` warnings)** | Dev Clippy `24.57 s`, `--release` Clippy `22.99 s`; `0` warnings across all 6 workspace crates and all targets. |
| **Run 1 — Full Default-Parallel `--release --workspace --no-fail-fast`** | `HAINBUCH_NIST_FTC07_DIR=... HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 HAINBUCH_REQUIRE_NIST=1 cargo test --release --workspace --no-fail-fast` | **`1,317 / 1,318` PASS (`1` failed, `1` ignored)** | Wall **`4,276 s` (`1h 11m 16s` incl. `7m 43s` compile; test sum `3,780.34 s`)** across **60 test binaries + 4 doc-tests = 64 targets**, `0` Gmsh/CCX/NIST skips: `hainbuch-agent` **`111/111`** (`708.11 s`, incl. `assembly_material_fem_cli_lab` `4/4` in `50.24 s`, `docs_consistency` `2/2`), `hainbuch-core` **`721/721` + `1` ignored** (`2,317.31 s`, incl. `engineering_benchmarks` **`56/56`** in `617.34 s` [untouched], `nist_step_interop_lab` **`11/11`** in `20.36 s`, `assembly_fem_gmsh_integrity_lab` **`6/6`** in `13.75 s`, `assembly_material_cache_lab` **`5/5`** in `17.75 s`), `hainbuch-kernel` **`103/103`** (`77.31 s`), `hainbuch-sketch` **`72/72`** (`0.01 s`), `hainbuch-web` **`45/45`** (`40.16 s`), `hainbuch-app` **`265/266`** (`637.44 s`; both new `c19c2_desktop_*` PASSED; single failure: untouched `document::worker::tests::c19b_worker_evidence_graph_deterministic_phase_cancel_and_30s_bound` at `worker.rs:3288:22`, `elapsed=30001.4ms` due to 16-thread process-global OCCT FIFO mutex queueing). |
| **Solo Uncontended Measurement (`c19b_worker_evidence_graph_*`)** | `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release -p hainbuch-app c19b_worker_evidence_graph_deterministic_phase_cancel_and_30s_bound -- --nocapture` | **1/1 PASS (`12.31 s`)** | `winning_refresh_30s_bound = 2,912.48 ms` (< `3,000 ms` vs. `30,000 ms` bound; `pre_rebuild=0.41ms`, `during_rebuild=1.39ms(occt_acq=22 cancel_waits=0)`), proving `0` production regression vs. Cycle 19C (`12.22 s`). |
| **Run 2 — Default-Parallel `hainbuch-app` Confirmation** | `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release -p hainbuch-app` | **`265 / 266` PASS (`1` failed)** (`622.97 s`) | `c19b_worker_evidence_graph_*` **PASSED**; caught pre-existing C19C parallel test-isolation bug at `crates/hainbuch-app/src/app.rs:34083,34085` (`c19c_desktop_linked_step_reopen_drift_block_save_and_explicit_refresh_e2e` called process-global `occt_mutex_profile().acquisitions` instead of thread-local `occt_thread_mutex_profile().acquisitions`, observing `3 != 0` from concurrent test threads) -> fixed with 2-line test-only switch to `occt_thread_mutex_profile()` (matching `L30608`, `L32562`, `L34725`; solo `1/1 PASS` in `21.50 s`, `0` idle OCCT locks). |
| **Run 3 — Post-Fix Default-Parallel `hainbuch-app`** | `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release -p hainbuch-app` | **`265 / 266` PASS (`1` failed)** (`633.31 s`) | `c19c_desktop_linked_step_*` **PASSED**; untouched `c19b_worker_evidence_graph_*` hit `30007.5 ms` again under 16-thread OCCT FIFO mutex queueing. `worker.rs` and its `30 s` bound were deliberately left **100% untouched** (documented honestly in §7.1). |
| **Post-Fix Serial Quiet-Host `hainbuch-app` (`--test-threads=1`)** | `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release -p hainbuch-app -- --test-threads=1` | **`266 / 266` PASS** (`828.99 s`) | `0` failed, `0` ignored with untouched `worker.rs` `30 s` gate, confirming **`1,318 / 1,318`** regular workspace tests across all **64 targets** (`+20` new regular tests vs. Cycle 19C `1,298`). |
| **Separate `1,000`-Step Nightly Fuzz (`cad_quality_lab`)** | `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release -p hainbuch-core --test cad_quality_lab qlab_nightly_1000_boolean_and_undo_redo_fuzz -- --ignored --nocapture` | **1/1 PASS (`36.19 s`)** | `0` failed; reported strictly separately from the `1,318` regular test total. |
| **Native macOS ARM64 Release Binary Smoke (`target/release/hainbuch-cad`)** | Read-only launch, 2.5 s alive check, clean `SIGTERM` (`0` TCC bypass) | **PASS** | `size=25,862,608 B`, `alive_2.5s=true`, `sigterm_rc=-15`, `elapsed=2.52 s`, `0` panic/crash signatures, `tcc_bypass=0`. |
| **Docs Consistency, Relative Links & `CHANGELOG.md` Tail Invariant** | `cargo test --release -p hainbuch-agent --test docs_consistency`, relative `.md` link audit, `CHANGELOG.md` `## [v19.4.0]`..EOF SHA-256 | **PASS** | `docs_consistency` **`2/2 PASS`** (exact `36` MCP tools & `v19.4.0`), `0` broken active relative links, `CHANGELOG.md` tail SHA-256 byte-identical `9af2eb1c648f8d73b350f410716fd2397f138c0a38f90bc92941959d8d3bcf91`. |

---

## 7. Honest Open Platform Limits & Next Cycle Backlog (Cycle 19C3)

### 7.1 Open Platform, Contention & Governance Limits (Explicitly NOT Claimed Complete)
1. **Zero Hosted CI Runs Yet:** Neither `ubuntu-22.04` (`build-linux` + Docker `.deb`/`.tar.gz` + `xvfb` smoke), `macos-15`, nor `windows-latest` (incl. PR #11 `OPEN`, untouched) has executed on GitHub Actions for this branch yet (`0` observed check-runs).
2. **Linux Debian 13 (`OCCT 7.8.1 + Gmsh 4.13.1`) Runtime:** Local tests ran on macOS ARM64 (`OCCT 7.9.3 + Gmsh 4.15.2-git + ccx_2.23`); live Debian 13 execution of the updated Tet10 untangle/diagnostic path awaits a native Linux host.
3. **16-Thread Parallel OCCT FIFO Queueing in Monolithic `hainbuch-cad` Unit-Test Binary:** Under default 16-thread `cargo test --release -p hainbuch-app`, untouched `document::worker::tests::c19b_worker_evidence_graph_deterministic_phase_cancel_and_30s_bound` (`2,912.48 ms` uncontended solo) exceeded its raw `30 s` wall-clock timeout in 2 of 3 default-parallel runs (`30,001.4 ms` Run 1; `PASSED` Run 2; `30,007.5 ms` Run 3) due to FIFO queueing behind 15 concurrent heavy OCCT tests, while passing **`266/266` (`828.99 s`)** under `--test-threads=1` with `worker.rs` and its `30 s` gate 100% untouched.
4. **Read-Only Native Binary Smoke Only:** Native binary verification on macOS ARM64 is limited to process start, 2.5 s liveness, and clean `SIGTERM` (`0` TCC/Accessibility automation bypass).
5. **No External Physical Validation or Production Approval:** Internal cryptographic seals verify software model/material/mesh integrity only; external physical/experimental validation, CAM/production/machine release approval, and **Cycle 20+** features remain strictly locked.
6. **Retained Cycle 18B Boundaries:** `7` remaining consecutive default-10-thread `engineering_benchmarks` runs for the `10/10` soak bar, narrow `bench56` Cold Build headroom, macOS ARM64 Rust+C++ OCCT-FFI sanitizer ABI block, global OCCT exclusivity (`~1.005×`), and lack of hard real-time WCET remain explicitly open.

### 7.2 Scheduled Immediately Next — Cycle 19C3 (Desktop GUI Hardening Backlog)
Lorenc's reported interactive **Desktop GUI hardening backlog** (remaining GUI layout/interaction ergonomics, viewport/HUD polish, and desktop workflow hardening items surfaced during manual testing) is explicitly scheduled as the immediate next pure bug-fix cycle (**Cycle 19C3**), keeping Cycle 19C2 cleanly scoped to Assembly Material Identity (P0 A), Content-Bound STEP Cache (P1 B), Per-Leaf Assembly FEM (P0 C), and Gmsh `4.15.2` Packaging & Resolution Integrity (Package D).
