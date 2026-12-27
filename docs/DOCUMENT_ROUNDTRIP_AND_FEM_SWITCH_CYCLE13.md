# Cycle 13 Engineering Report: Document Round-Trip Precision, Durable Atomic File I/O, FEM File-Switch Defense-in-Depth & Desktop UX

> **Branch:** `fix/v19-19-document-roundtrip-safety` (base `81909fd8e573c4946074e0ead28252110357eb2e`)  
> **Scope:** Cycle 13 Priorities 1, 2, 3, and 5 across `hainbuch-core` and `hainbuch-app`.  
> **Invariants Preserved:** `git diff Cargo.lock` = `0` lines (zero new crates); `git diff examples/` = `0` lines (all 17 `examples/*.hcad` + `examples/*.hcasm` verified read-only); Cycle 12 HLR (`DrawingGeneration`, `deliver_drawing_generation_result`, `export_drawing_to_path`, `crates/hainbuch-app/src/workspaces/drawing.rs`) = `0` changes; MCP tool count unchanged (`36`); validation level unchanged (`ValidationLevel::NumericalSimulation` only); zero non-test `unwrap()`/`expect()`/`panic!()`/`todo!()`/`unimplemented!()`/`unreachable!()`; strict Clippy `-D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` = `0` warnings/errors; zero macOS TCC bypass.

---

## 1. Priority 1 — Exact 0-ULP JSON Round-Trip, Strict RFC 8259 Scanner & `exact_json` Retirement

**Touched Files:** `Cargo.toml` (line 26 only), `crates/hainbuch-core/src/evidence/mod.rs`, `crates/hainbuch-core/src/naming.rs`, `crates/hainbuch-core/tests/document_roundtrip_safety_lab.rs` (new).

### 1.1 Vorher (Verified Baseline on Untouched `81909fd`, Default `serde_json 1.0.157`)

| Finding | Concrete Baseline Reproduction | Impact |
|---|---|---|
| **1-ULP `f64` drift (`P1-1`)** | `15.500000000000005` (`0x402f000000000003`) -> `15.500000000000004` (`0x402f000000000002`, `-1 ULP`); `950000.3700000001` (`0x412cfde0bd70a3d8`) -> `950000.37` (`0x412cfde0bd70a3d7`, `-1 ULP`); `1.7500000000000007` (`0x3ffc000000000003`) -> `1.7500000000000009` (`0x3ffc000000000004`, `+1 ULP`) | Cold reopen of untouched `.hcad`/`.hcproj` drifted `ExtrudeBoss.depth_mm` (`0x402f000000000003 -> 0x402f000000000002`), mutating `ContentHash` (`841cf2514345433e -> 44a2f6e4ebf65b32`) and `model_hash` (`ee7b405fd1f37f4f -> 29b81194174799bb`) and flipping `sync_fem_evidence_for_live_model` to **`FemSyncStatus::Stale` (`[ModelGeometryChanged]`)**. `.hcasm` `exploded_factor` drifted `0x3ffc000000000003 -> 0x3ffc000000000004` (`ContentHash` `a7eabdf72f96b674 -> 36bd70c13717439f`). |
| **`f32` double-rounding & overflow** | `"7.038531e-26"` exact `f32` = `0x15ae43fd` vs `f64 as f32` = `0x15ae43fe` (`+1 ULP`); `serde_json::from_str::<f32>("3.5e38")` returned `Ok(f32::INFINITY)` | Routing `f32` payloads through `serde_json::Value` perturbed sealed `f32` values by 1 ULP; `f32` overflow silently injected `inf`. |
| **Duplicate `BTreeMap` keys & unknown-field smuggling (`P1-2`)** | Prepending forged `"max_von_mises_mpa": 999999.0` inside `key_metrics` `BTreeMap` + `"smuggled_unknown_field"` passed `from_json_str`, `verify_integrity()`, and HMAC `verify_certificate_signature()` | RFC 8259 §4 first-key-wins vs last-key-wins parser differential bypassed canonical payload seals. |
| **Huge integer `deserialize_any` infinity leak (`P1-3`)** | `"9".repeat(310)` failed `parse::<u64>()` (`PosOverflow`) and fell back to `Ok(f64::INFINITY)` (`is_finite() == false`) | Unguarded fallback leaked `±f64::INFINITY` into `deserialize_any`. |
| **Illegal `\u+XXX` escape (`P2-1`)** | `"\u+041lphaPrecisionPart"` accepted by `exact_json` as `"AlphaPrecisionPart"`; `"hainbuch_evidence_\u+065nvelope"` stripped by extractor (`env_some = true`) | Violated RFC 8259 §7 `4HEXDIG` and diverged from `serde_json`. |

### 1.2 Nachher (Post-Fix Architecture & Guarantees)

1. **`Cargo.toml:26`:** Enabled `serde_json = { version = "1.0", features = ["float_roundtrip", "raw_value"] }`. Verified `git diff Cargo.lock` = `0` lines (built-in `mod lexical`, zero new dependencies).
2. **`crates/hainbuch-core/src/evidence/mod.rs`:**
   - **Retired ~850-LOC custom `mod exact_json` parser** completely. `PersistedEvidenceEnvelope::from_json_str` now pre-validates with the audited strict RFC 8259 scanner and deserializes directly via typed `serde_json::from_str` (0-ULP `f64` and `f32`, never routing envelopes through `serde_json::Value`).
   - Exported audited public strict JSON pre-validation & raw extraction helpers (zero `unsafe`, zero panics):
     - `MAX_STRICT_JSON_DEPTH = 128` (consistent across both validator and extractor — off-by-1 fixed: depth `128` accepted, `129` rejected identically)
     - `MAX_ENVELOPE_JSON_BYTES = 64 MiB`, `MAX_HCAD_JSON_BYTES = 128 MiB`
     - `MAX_STRICT_JSON_OBJECT_MEMBERS = 262_144`, `MAX_STRICT_JSON_ARRAY_ELEMENTS = 8_388_608`, `MAX_STRICT_JSON_TOTAL_VALUES = 16_777_216`
     - `validate_strict_json_str`, `validate_strict_json_str_with_limits`, `extract_hcad_evidence_envelope_json`, `validate_all_floats_finite`
   - Single-pass scanner rejects BOM (`\u{FEFF}`), non-RFC whitespace, trailing tokens (including after `{}`), depth `> 128`, raw control chars `0x00..=0x1F`, malformed `\uXXXX` (strict 4 ASCII hex digits — rejects `\u+041`), unpaired surrogates, non-finite `f64` overflow (`1e309`, `"9".repeat(310)`), non-object/`null` envelope, oversized payloads/collections, and **recursive duplicate keys at every nesting level including escaped-equivalent keys** (`"a"` vs `"\u0061"`, `"schema_\u0076ersion"` vs `"schema_version"`).
   - Hardened sealed envelope structs with `#[serde(deny_unknown_fields)]`, bounded `deserialize_bounded_fem_ledger_entries` (cap `16`), and zero-alloc `validate_all_floats_finite` in `verify_integrity()` rejecting `f32::INFINITY` (`3.5e38`) and `NaN` fail-closed.
   - Clarified doc comments (`evidence/mod.rs`) separating **canonical semantic payload seal** (`-0.0 -> +0.0` normalization in `cache.rs`) from **raw-byte integrity** (`.hcproj` `manifest.json` `sha256_inventory`).
3. **`crates/hainbuch-core/src/naming.rs`:** Retired artificial `canonicalize_json_f64` rounding workaround in favor of `-0.0 -> +0.0`-only `normalize_json_f64` (**zero geometry rounding** on non-zero `f64`); tightened 2010-probe test to assert exact bit equality (`c.to_bits() == x.to_bits()`).

---

## 2. Priority 2 — Unified Durable Atomic File I/O, Bounded Reads & Direct v2 Load

**Touched Files:** `crates/hainbuch-core/src/project.rs`, `crates/hainbuch-core/src/document/mod.rs`, `crates/hainbuch-core/src/assembly.rs`, `crates/hainbuch-core/tests/file_io_safety_lab.rs` (new).

### 2.1 Vorher (Verified Baseline Vulnerabilities on `81909fd`)

- `document/mod.rs:1913-1934` (`.hcad`) & `assembly.rs:2088-2111` (`.hcasm`): predictable `.{stem}.{pid}.{seq}.tmp` written with `std::fs::write` + `std::fs::rename` (no `O_CREAT|O_EXCL`, no `O_NOFOLLOW`, no `dirfd`, no file/parent `fsync`, no target symlink check, no durable backup/rollback).
- `document/mod.rs:1936-1949` & `assembly.rs:2113-2116`: unbounded `std::fs::read_to_string(path)` (followed symlinks, blocked indefinitely on Unix FIFOs, read directories/oversized files without cap).
- `document/mod.rs:1986-2013`: routed **all** v2 `.hcad` documents through `serde_json::Value` (silently collapsed duplicate keys last-key-wins and double-rounded `f32`, e.g., `7.038531e-26_f32` drifted `0x15ae43fd -> 0x15ae43fe`, `+1 ULP`, with no finite-float check on `3.5e38`).
- `assembly.rs:2118-2461`: lacked recursive duplicate-key validation (`mate_value_overrides` `BTreeMap` / nested structs), accepted `schema_version == 0`, and `validate()` omitted `AssemblyConfiguration` floats and nested `EmbeddedPart` finite checks.

### 2.2 Nachher (Unified Safe File I/O & Direct Typed Deserialization)

1. **`crates/hainbuch-core/src/project.rs`:**
   - Promoted battle-tested durable atomic I/O primitives into shared public APIs: `MAX_DOCUMENT_JSON_BYTES = 128 MiB`, `save_file_atomic_durable`, `#[doc(hidden)] save_file_atomic_durable_with_faults`, `read_regular_file_bounded_checked`, `read_regular_text_bounded`, `open_verified_regular_file`, `backup_path_for_file`, `inspect_preserved_backup_file`, `cleanup_stale_sibling_temps`.
   - Added weak-referenced per-target `(dev, ino, stem)` commit mutex (`acquire_target_save_lock`) while performing exclusive `O_CREAT|O_EXCL|O_NOFOLLOW` SplitMix64 `.tmp` staging outside the lock — concurrent multi-threaded saves to the same `.hcad`/`.hcasm` target never corrupt the file, never race on `.bak`, and leave zero stray `.tmp`/`.bak`.
   - Added `open_dir_pinned_root_allow_parent` / `walk_existing_prefix_pinned_allow_parent` for caller-supplied document paths (supporting legitimate relative `..` paths while rejecting `symlink/../x` fail-closed with `ELOOP`, keeping `.hcproj` archive extraction strictly `ParentDir`-free).
   - Wired `validate_strict_json_str` to `.hcproj` `manifest.json`, `drawing.hcdrw`, and `history/revisions.json` plus finite-float checks on `.hcproj` save.
2. **`crates/hainbuch-core/src/document/mod.rs`:**
   - Replaced both `.hcad` write/read paths with `save_file_atomic_durable*` and `read_regular_text_bounded(..., MAX_DOCUMENT_JSON_BYTES, ...)`.
   - Wired `from_json_str`, `from_json_slice`, and `from_json_str_with_evidence` to `validate_strict_json_str` + lightweight `SchemaVersionProbe`: v2 (`CURRENT_SCHEMA_VERSION == 2`) deserializes **directly** via `serde_json::from_str::<Self>(s)` (0-ULP `f64` AND `f32`, preserving `7.038531e-26_f32` = `0x15ae43fd`); `serde_json::Value` is used strictly for legacy v1 migration.
   - Enforced `validate_finite_fields()` (via `validate_all_floats_finite` + rejecting `ParamError::NonFinite`) on both load and save.
3. **`crates/hainbuch-core/src/assembly.rs`:**
   - Replaced `.hcasm` write/read paths with shared `project.rs` durable atomic save and bounded regular-file reader.
   - Wired `from_json_str` to `validate_strict_json_str`, rejected `schema_version == 0` fail-closed, and extended `validate()` to cover `AssemblyConfiguration` (`exploded_factor`, `mate_value_overrides`), nested `EmbeddedPart::validate_finite_fields()`, and exhaustive `validate_finite_floats()`.

---

## 3. Priority 3 — FEM Defense-in-Depth on File Switch (Zero C12 HLR Changes)

**Touched Files:** `crates/hainbuch-app/src/document/worker.rs`, `crates/hainbuch-app/src/app.rs`.

### 3.1 Vorher (Baseline Gaps Confirmed from `docs/EXACT_JSON_AND_FEM_RACE_AUDIT_CYCLE12.md §3`)

1. **Gate 2 fail-open on `None` (`app.rs:1049`):** `if job_identity.as_ref().is_some_and(|jid| *jid != live_id)` skipped Gate 2 whenever `job_identity` was `None`.
2. **Gate 3 validated stale `job_cfg` instead of live `fem_cfg` (`app.rs:1057-1065`):** `effective_cfg` was built from stale `job_cfg` rather than live `self.workspaces.fem.fem_cfg`. With bit-identical geometry/B-Rep/mesh + matching generation + `job_identity: None` + mismatched load case `cfg_a` vs live `cfg_b`, stale Result A passed all 3 gates and overwrote Result B.
3. **Unconditional `in_flight_fem_job.take()` (`app.rs:8485`):** `poll_result` consumed `self.in_flight_fem_job` before checking whether the arriving `BackgroundResult::FemAnalysis` belonged to the tracked generation.
4. **Premature `last_job_cancelled` reset & optional identity on submit (`app.rs:1708-1731`):** `FemAction::RunAnalysis` cleared `last_job_cancelled` before confirming worker submission succeeded and allowed submitting even if `live_fem_identity()` returned `None`.

### 3.2 Nachher (Stamped Results & 3 Independent Fail-Closed Gates)

1. **Stamped `BackgroundResult::FemAnalysis` (`worker.rs`):**
   - Extended ONLY `BackgroundResult::FemAnalysis` (leaving Cycle 12 `DrawingGeneration` untouched) to carry `job_generation: u64`, `captured_identity: FemWorkspaceIdentity`, and `job_cfg: FemConfig` captured at `submit_fem_analysis` time.
2. **Fail-Closed Submission & Identity Drift Watermark (`app.rs`):**
   - Added `submit_async_fem_analysis(&mut self) -> Result<u64, String>` (wired to `FemAction::RunAnalysis`): rejects submission fail-closed if `solid.is_none() || geometry_stale` or `live_fem_identity().is_none()`, and commits `last_job_cancelled = false`, `fem_job_generation`, `last_fem_identity_key`, and `in_flight_fem_job` ONLY inside `Ok(())`.
   - Added `last_fem_identity_key: Option<FemWorkspaceIdentity>` watermark in `sync_fem_and_evidence_freshness`: bumps `fem_job_generation` on any live identity drift (geometry, material, load/BC, mesh config, Undo/Redo) and calls `self.worker.cancel_current()` ONLY when `self.in_flight_fem_job.take().is_some()` (zero interference with unrelated Cycle 12 HLR jobs).
3. **3 Independent Fail-Closed Delivery Gates (`deliver_fem_analysis_result`, `verify_fem_result_against_live_config`):**
   - **Gate 1:** `job_generation != self.fem_job_generation` -> reject fail-closed (`"Job-Gen #... != #... verworfen"`).
   - **Gate 2 (NO `None` fail-open):** `let Some(jid) = job_identity else { ... return false; }` explicitly rejects `None` (`"fehlende Job-Identitaet / Fail-Closed"`), and `if jid != live_id` rejects any composite identity mismatch.
   - **Gate 3 (LIVE config bind):** `verify_fem_result_against_live_config` builds `live_effective_cfg` from **live `self.workspaces.fem.fem_cfg`** (with `material = self.ctrl.doc.material`), enforces `fem_configs_equivalent(&job_cfg, &live_effective_cfg)` (canonical `-0.0 -> 0.0` bit-equal `force_n`, sorted+deduped face IDs, `ContentHash` ref equality, `grid_resolution`, sides, material, mesher), verifies `res.verify_integrity()`, AND verifies `res.verify_model_binding(&live_bind, &live_effective_cfg, &self.ctrl.mesh, Some(&self.ctrl.tnp_registry)).is_ok()`. Even if Gate 2 were bypassed, Gate 3 independently blocks any stale `job_cfg` or cross-load-case `FemResult`.
4. **Protected `in_flight_fem_job` (`handle_polled_fem_analysis_result`):**
   - On arrival of a stamped `BackgroundResult::FemAnalysis`, `self.in_flight_fem_job` is ONLY taken/cleared when `in_flight.generation == job_generation` (and cross-checked against `captured_identity` and `job_cfg`). A late Result A for Job A can NEVER consume or clear an active newer in-flight Job B.

---

## 4. Priority 5 — Manual Desktop File Save/Open/Error/Undo/Redo Multi-Frame `egui` UX

**Touched File:** `crates/hainbuch-app/src/app.rs`.

### 4.1 Real Desktop State-Corruption & UX Bugs Found & Fixed

1. **Premature `commit_transaction()` on Save Error / Dialog Cancel (`app.rs:1566, 1592, 4106, 4118, 4145, 9050`):**
   - **Vorher:** `RibbonAction::SaveHcad`, `SaveAsHcad`, `SaveProjectPackage`, `save_hcad_to_path`, `save_hcproj_to_path`, and `TaskPaneAction::PdmSaveRevision` called `self.ctrl.commit_transaction()` **before** the file dialog / disk write. Cancelling Save-As or saving to an invalid/read-only/symlink/directory target prematurely committed any open transaction, polluted `undo_labels`, and wiped `redo_labels`. `save_hcproj_to_path` also mutated `drawing_cfg` before `pkg.save_hcproj(path)` succeeded.
   - **Nachher:** Removed premature pre-dialog commits and moved `self.ctrl.commit_transaction()` strictly inside the `Ok(...)` branch (before `self.ctrl.dirty = false; autosave::clear_autosave();`), and cloned `drawing_cfg` prior to `pkg.save_hcproj(path)`. Any failed or cancelled save leaves `self.ctrl.doc`, `undo`/`redo` stacks, `active_tx`, `current_file`, `dirty`, active geometry/mesh, FEM Evidence, and any existing disk target 100% untouched.
2. **Visible Error Banner Consistency for `.hcad` & `.hcasm` Save/Open Errors:**
   - **Vorher:** Only `.hcproj` open errors raised the prominent red `project_open_notice` banner (`ProjectOpenNoticeKind::IntegrityOrOpenError`); failed `.hcad`/`.hcasm` opens and failed `.hcad`/`.hcproj` saves only updated `status_toast`.
   - **Nachher:** All `.hcad`, `.hcproj`, and `.hcasm` open/save failures raise BOTH the prominent dismissible red `project_open_notice` banner (`IntegrityOrOpenError`, explicitly stating that the currently open document remains unchanged) AND `status_toast`, while successful saves/opens clear `project_open_notice`. Extracted `show_status_bar` and `show_project_open_notice_banner` from `eframe::App::update` so multi-frame headless `egui::Context::run` tests exercise the exact live status bar and dismissible red banner.

---

## 5. Verification Matrix (macOS ARM64, `OMP_NUM_THREADS=1`, `HAINBUCH_REQUIRE_GMSH=1`)

### 5.1 Formatting, Strict Clippy & Workspace Invariants

| Gate | Command / Scope | Result |
|---|---|---|
| **`rustfmt --check`** | All modified/added `.rs` files in `hainbuch-core` & `hainbuch-app` | **PASS** |
| **Strict Clippy** | `-D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code` on `hainbuch-core` (lib + labs) & `hainbuch-app --all-targets` | **0 warnings / 0 errors** |
| **`git diff Cargo.lock`** | Lockfile stability after enabling `serde_json/float_roundtrip` + `raw_value` | **`0` lines** |
| **`git diff examples/`** | Read-only compatibility check across all 17 `examples/*.hcad` + `examples/*.hcasm` | **`0` lines** |
| **Cycle 12 HLR / Drawing Export** | `crates/hainbuch-app/src/workspaces/drawing.rs` & `DrawingGeneration` / `export_drawing_to_path` | **`0` changes** |

### 5.2 Automated Core & Desktop Test Suites (`--release`)

| Suite / Test | Scope | Result |
|---|---|---|
| `document_roundtrip_safety_lab` (`hainbuch-core`) | 3x repeated `.hcad`/`.hcproj`/`.hcasm` 0-ULP round-trips (`CurrentVerified`), `7.038531e-26_f32` (`0x15ae43fd` direct/envelope vs `0x15ae43fe` via `Value`), RFC 8259 adversarial / dup-key / smuggling / oversized-ledger / non-finite suite, 17 `examples/*.hcad` + `examples/*.hcasm` + v1 compat | **5/5 PASS** (0.24s) |
| `file_io_safety_lab` (`hainbuch-core`) | Predictable `.tmp` & symlink traps, `7.038531e-26_f32` direct load, Unix symlinks (`ELOOP` on `symlink/../x`), non-blocking `mkfifo`, directory / sparse `>128 MiB` / invalid UTF-8, 8-thread concurrent saves, `SaveIoFaultPlan` rollback matrix (incl. simulated Windows delete-before-rename, explicitly labeled as simulated on macOS/Linux) | **7/7 PASS** (0.06s) |
| `signature_f64_precision_lab` (`hainbuch-core`) | Large-coordinate `5 µm` precision at `0 m`, `250 m`, `750 m` | **4/4 PASS** |
| `design_to_evidence_workflow_lab` (`hainbuch-core`) | Live Gmsh `ConformalTet10Gmsh` end-to-end Evidence lifecycle | **2/2 PASS** (69.24s) |
| `hcproj_safety_lab` (`hainbuch-core`) | `.hcproj` atomic persistence, `.bak` recovery, tamper rejection | **19/19 PASS** (29.73s) |
| `drawing_integrity_lab` (`hainbuch-core`) | Cycle 12 drawing identity, freshness, atomic export | **4/4 PASS** (11.91s) |
| `assembly_constraint_undo_stress_lab` (`hainbuch-core`) | Assembly solver, constraints, undo stress | **6/6 PASS** (9.01s) |
| `fastener_spec_safety_lab` (`hainbuch-core`) | Fastener safety invariants | **3/3 PASS** (6.63s) |
| `hainbuch-core` unit tests (`evidence::`, `naming::`, `project::`, `lib_tests::`) | Sealed envelopes, 2010 `naming` probes, project I/O, schema/dup-ID | **32/32 PASS** |
| **`hainbuch-app` full release suite** (`OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app`) | Includes ALL Cycle 11 (`p1_*`, `p2_*`, `p3_*`), Cycle 12 (`p1_drawing_*`, `p2_drawing_hlr_*`, `p3_drawing_signoff_*`), plus 4 new Cycle 13 tests:<br>• `worker_stamps_fem_analysis_result_with_generation_identity_and_cfg`<br>• `c13_p3_fem_file_switch_same_geometry_different_load_case_defense_in_depth_voxel`<br>• `c13_p3_fem_file_switch_same_geometry_different_load_case_live_tet10`<br>• `c13_p5_multiframe_desktop_save_open_edit_undo_redo_and_error_resilience` | **186/186 PASS** (0 failed, 0 ignored; 353.63s) |

### 5.3 Honest Separation: Headless Multi-Frame `egui::Context::run` vs. Native Binary Launch Check

- **Headless Multi-Frame `egui::Context::run` (`c13_p5_*`, `c13_p3_*`, Cycle 11/12 UI tests):** Drives real multi-frame `egui` text editing (`Flansch_H: 18 -> 20`), button clicks (`"Schliessen"`), Undo/Redo, `.hcad`/`.hcproj`/`.hcasm` save/reopen with exact `to_bits()` float assertions, FEM/Evidence panel rendering (`AKTUELL & VERIFIZIERT`), and red error banner + status bar verification across save/open failure matrices (`directory`, `ENOTDIR`, Unix symlink, read-only dir, corrupt JSON, escaped-equivalent duplicate keys, `1e309`, sparse `129 MiB` oversize).
- **Read-Only Native Binary Launch Check (Zero macOS TCC Bypass):** Built `target/release/hainbuch-cad` (`22 MiB`, `0` warnings) and launched `./target/release/hainbuch-cad examples/anschlagscheibe_toplus_65_bg_m12.hcad` read-only for 2 seconds (`NATIVE_LAUNCH_ALIVE=true`, clean `SIGTERM` exit `rc=143`, zero stderr/panic output, `git diff examples/` = `0` lines). This verifies native startup and read-only `.hcad` load stability only; no synthetic OS window/accessibility automation was performed, and macOS TCC boundaries were strictly respected.
