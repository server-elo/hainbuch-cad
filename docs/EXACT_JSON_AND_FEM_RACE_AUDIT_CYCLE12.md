# Cycle 12 Read-Only Audit: `exact_json`, Cycle 11 FEM Late-Result Guard & Out-of-Repo NIST FTC-07 Staging

> **Scope:** 100% read-only audit on branch `fix/v19-18-desktop-drawing-integrity` (base `b0368d7578c370c27279cfbacbde34a9f741f0d7`). Zero repo source, `Cargo.toml`, `Cargo.lock`, or `examples/*` edits.  
> **Audited Targets:**
> 1. `crates/hainbuch-core/src/evidence/mod.rs:584-1630` (`PersistedEvidenceEnvelope`, `extract_hcad_evidence_envelope_json`, `mod exact_json`) + callers in `crates/hainbuch-core/src/document/mod.rs:1884-2026` and `crates/hainbuch-core/src/project.rs:2438-2513`.
> 2. `crates/hainbuch-app/src/app.rs:614-648, 998-1063, 1179-1201, 2896-3023, 8033-8058, 11461-11683` (Cycle 11 FEM late-result race guard).
> 3. Out-of-repo official NIST FTC-07 cache staging at `/Users/lorenc/.gemini/antigravity/scratch/tmp/nist_ftc07_cache`.

---

## 1. Why Cycle 11 Wrote `mod exact_json` vs. Enabling `serde_json/float_roundtrip`

### 1.1 Why Cycle 11 Wrote a Custom Parser (`evidence/mod.rs:777-1630`)
1. **Default `serde_json` 1–2 ULP Drift:** Workspace `Cargo.toml:26` declares `serde_json = "1.0"` (locked to `serde_json 1.0.157` at `Cargo.lock:3493-3499`) with default features (`["std"]`) only. Without `float_roundtrip`, `serde_json 1.0.157` (`src/de.rs:638-672, 834-853`) scales decimals via approximate `POW10` multiply/divide, truncates significands overflowing `u64`, and parses `f32` via `f64 as f32` (double-rounding).
2. **Cryptographic Seal Sensitivity:** `PersistedEvidenceEnvelope::to_json_string()` (`evidence/mod.rs:740-744`) emits shortest round-trip decimals via `serde_json::to_string`, while `verify_integrity()` (`evidence/mod.rs:650-731`) and `verify_certificate_integrity()` (`evidence/mod.rs:3498-3502`) recompute SHA-256 over canonicalized `f64`/`f32` payloads (`cache.rs:583-596, 824`). Any 1-ULP perturbation on reload (including in `FemResult::vertex_von_mises_mpa: Vec<f32>`) invalidates `artifact_manifest`, `graph_certificate_sha256`, `FemIntegrityCertificate::certificate_sha256`, and `envelope_sha256`.
3. **Cycle 11 Dependency Freeze:** Cycle 11 enforced a hard `0`-diff policy on `Cargo.toml` and `Cargo.lock`, precluding feature-flag changes in workspace `Cargo.toml`.
4. **Avoiding `serde_json::Value` Intermediary on `.hcad`:** `PartDocument::from_json_str` (`document/mod.rs:1986-1988`) parses into `serde_json::Value` first (for schema v1->v2 migration), which would have rounded floats inside `"hainbuch_evidence_envelope"` prior to envelope deserialization — motivating `extract_top_level_object_field` (`evidence/mod.rs:820-898`).

### 1.2 Honest Trade-Off: Enabling `serde_json/float_roundtrip` in a Future Cycle
Direct inspection of `serde_json 1.0.157` (`Cargo.toml:65, 71`, `src/lib.rs:442-448`, `src/de.rs:623-636, 876-897, 1630-1631`, `src/number.rs:26-34`) establishes:

| Dimension | Custom `mod exact_json` (`evidence/mod.rs:781-1630`) | `serde_json` with `features = ["float_roundtrip"]` (optional `"raw_value"`) |
|---|---|---|
| **Lockfile / Supply-Chain Impact** | `0` diffs in `Cargo.toml` / `Cargo.lock` | **`0` new crates & `0` `Cargo.lock` diff** (`float_roundtrip = []`, `raw_value = []` use `serde_json`'s built-in `mod lexical`); only 1 line in workspace `Cargo.toml:26` |
| **`f64` & `f32` 0-ULP Fidelity** | Exact for `PersistedEvidenceEnvelope` only (breaks `f32` if buffered via `deserialize_any`); **does NOT cover `PartDocument`** | Exact for BOTH `f64` and `f32` (`single_precision = true` in `lexical`) on direct deserialization **workspace-wide**, including `PartDocument`, `DrawingDocument`, `AssemblyDocument`, and `serde_json::Value` (`f64`) |
| **`.hcad` `Value` Caveat for `f32`** | Handled by raw top-level slice extractor | `serde_json::Number` (`src/number.rs:28-34`) stores floats as `f64` (unless `arbitrary_precision`), so `"hainbuch_evidence_envelope"` must **still** be extracted raw (via `Box<serde_json::value::RawValue>` or a tiny top-level extractor) rather than routed through `serde_json::Value`, to avoid `f32` double-rounding |
| **Maintenance & RFC 8259 Conformance** | ~850 LOC custom deserializer with confirmed RFC/Serde edge-case bugs (P1-3, P2-1, P2-3 below) | Deletes ~850 LOC custom parser; battle-tested RFC 8259 + full Serde data model (`i128`/`u128`, non-string map keys, `-0`, tagged/untagged/flattened enums) |
| **What Neither Solves Automatically** | Duplicate keys in `BTreeMap` / unknown fields / `.hcad` file & collection DoS caps | Same: duplicate map keys, unknown-field smuggling, and input/collection size caps still require explicit visitor/schema/file-read bounds |
| **Compile / Runtime Cost** | Negligible; custom slow-path string escape loop (`L1061-1068`) | Small increase in `serde_json` compile time/binary size for built-in `lexical`; float parsing slightly slower on long decimals (negligible vs OCCT/Gmsh/FEM) |

**Recommendation:** When `Cargo.toml` is next un-frozen, enable `serde_json = { version = "1.0", features = ["float_roundtrip", "raw_value"] }` in `Cargo.toml:26`, retire `mod exact_json`, use `serde_json::from_str` directly for `PersistedEvidenceEnvelope`, extract `"hainbuch_evidence_envelope"` via `RawValue` (or a ~60-line top-level extractor), and retain explicit duplicate-key / bounded-read hardening.

---

## 2. Line-by-Line Audit of `mod exact_json` & Callers

### 2.1 Ranked Confirmed Findings

#### `P1-1` — Asymmetric 0-ULP Protection: `PartDocument` Still Reloads via Default `serde_json::Value` (`document/mod.rs:1954-1988`, `project.rs:2445`)
- **Mechanism:** `PartDocument::from_json_str_with_evidence` (`document/mod.rs:1954-1984`) parses only the extracted envelope via `exact_json`, then passes `doc_json` to `PartDocument::from_json_str` -> `serde_json::from_str::<serde_json::Value>` (`document/mod.rs:1986-1988`). `.hcproj` open (`project.rs:2445`) does the same for `part.hcad`.
- **Impact:** Any finite `f64` inside `PartDocument` that is not a default-`serde_json` fixed point (e.g., sketch coordinates, feature dimensions, PMI values, or parameters outside `naming.rs:68`'s `canonicalize_json_f64`) can drift by 1 ULP on cold reload. The envelope passes `verify_integrity()`, yet `ContentHash::from_json(&reloaded_doc) != envelope.active_graph.model_hash`, causing spurious `Stale` (`ModelGeometryChanged`) invalidation on cold reopen.
- **Future-Cycle Fix:** Enable `serde_json/float_roundtrip` in workspace `Cargo.toml:26` (resolves `PartDocument`, `DrawingDocument`, `AssemblyDocument`, `PersistedEvidenceEnvelope`, and allows retiring `naming.rs:68`'s `canonicalize_json_f64` workaround).

#### `P1-2` — Duplicate Keys in `BTreeMap` Fields & Unknown-Field Smuggling Pass Valid Seals (`evidence/mod.rs:259, 582, 584-590, 1460-1466, 1494-1526, 1681, 1695`; `document/mod.rs:1987`)
- **Mechanism:**
  1. `ExactMapAccess` (`evidence/mod.rs:1494-1526`) performs no duplicate-key check. While `serde_derive` rejects duplicate **known struct fields** (`duplicate_field`), `serde`'s standard `BTreeMap` `Visitor` silently overwrites duplicates (last-key-wins) for `EngineeringEvidenceGraph::nodes` (`mod.rs:1681`), `artifact_manifest` (`mod.rs:1695`), and `EvidenceNodeRecord::key_metrics` (`mod.rs:259`).
  2. None of `PersistedEvidenceEnvelope`, `EngineeringEvidenceGraph`, `EvidenceNodeRecord`, `EvidenceArtifactStore`, or `StructuralFemLedgerEntry` use `#[serde(deny_unknown_fields)]`; unknown (and duplicate unknown) keys are silently discarded via `deserialize_ignored_any` -> `skip_value()` (`mod.rs:1460-1466`).
  3. Top-level `.hcad` extraction (`extract_top_level_object_field`, `mod.rs:849-858`) properly rejects duplicate `"hainbuch_evidence_envelope"`, **but** forwards any other duplicated top-level `.hcad` keys into `PartDocument::from_json_str` (`document/mod.rs:1987`), where `serde_json::Value` silently collapses them (last-key-wins) before `serde_derive` sees them.
- **Impact (Certificate/Envelope Confusion & Overstated Doc Claim):** In `.hcad` files (which unlike `.hcproj` lack an outer byte-level `sha256_inventory`), an adversary can prepend a forged duplicate entry in `"key_metrics"` or `"nodes"` (e.g., `{"min_safety_factor": 999.0, "min_safety_factor": 29.455}`), inject arbitrary unknown fields, or flip `0.0` <-> `-0.0` (`cache.rs:584, 591` normalizes `-0.0` to `0.0`), and **both `verify_integrity()` and keyed HMAC `verify_certificate_signature()` still PASS**. Any downstream first-key-wins JSON parser/auditor then reads the forged first value (RFC 8259 §4 parser differential). Note also that `evidence/mod.rs:582` overstates *"Any 1-byte modification anywhere in the serialized envelope fails closed in `verify_integrity`"* — `verify_integrity` seals the canonicalized Rust struct, not raw JSON bytes.
- **Future-Cycle Fix:** Reject duplicate object keys inside `BTreeMap` deserialization (via a `deserialize_with` unique-map helper or strict map deserializer), consider `#[serde(deny_unknown_fields)]` on strict envelope structs (balanced against forward-compatibility policy), and clarify `evidence/mod.rs:582` to state canonical payload integrity (while `.hcproj` enforces raw-byte integrity via `manifest.json`).

#### `P1-3` — Missing `!v.is_finite()` Check on `deserialize_any` Huge-Integer Fallback Leaks `±f64::INFINITY` (`evidence/mod.rs:1243-1259`)
- **Mechanism:** `deserialize_any` checks `if !v.is_finite()` on the `is_float == true` path (`L1239-1241`), **but omits it** in both integer-overflow fallback branches (`L1247-1251` for negative integers `< i64::MIN`; `L1255-1259` for positive integers `> u64::MAX`).
- **Verified Probe:** `"9".repeat(310)` (`is_float == false`) fails `parse::<u64>()` (`PosOverflow`), then `parse::<f64>()` returns `Ok(f64::INFINITY)` (`is_finite() == false`) — delivered straight to `visitor.visit_f64(f64::INFINITY)` (and `"-"` + `"9".repeat(310)` delivers `f64::NEG_INFINITY`).
- **Reachability:** Latent for `PersistedEvidenceEnvelope` today (grep across `hainbuch-core`, `hainbuch-kernel`, and `hainbuch-sketch` confirms zero reachable `#[serde(tag/content/untagged/flatten)]` or `serde_json::Value` fields inside `PersistedEvidenceEnvelope`), but immediately triggers if any buffered enum, flattened struct, or dynamic value is ever deserialized through `exact_json`.
- **Future-Cycle Fix:** Add `if !v.is_finite() { return Err(...); }` to `L1247-1251` and `L1255-1259` (or retire `exact_json` for `serde_json/float_roundtrip`).

#### `P2-1` — `parse_hex4` Accepts Illegal Leading `+` Sign in `\uXXXX` Escapes (`evidence/mod.rs:972-983`)
- **Mechanism:** `parse_hex4` (`L979`) calls `u16::from_str_radix(s, 16)` on the 4-byte slice without enforcing `slice.iter().all(u8::is_ascii_hexdigit)`.
- **Verified Probe:** Rust `std` `u16::from_str_radix("+041", 16) == Ok(0x0041)` (`'A'`), `"+000" == Ok(0)`, `"+fff" == Ok(0x0FFF)` (negative `"-001"` returns `Err(InvalidDigit)`).
- **Impact:** Violates RFC 8259 §7 (`4HEXDIG`) and diverges from `serde_json`: `"\u+041"` is accepted as `"A"` inside `PersistedEvidenceEnvelope` (where `serde_json` never runs), and `"hainbuch_evidence_\u+065nvelope"` is recognized and stripped by `extract_top_level_object_field`.
- **Future-Cycle Fix:** Gate `parse_hex4` on `slice.iter().all(u8::is_ascii_hexdigit)` before `from_str_radix` (or retire `exact_json`).

#### `P2-2` — Unbounded `.hcad` File Read & Missing Input/Collection Size Caps Before `verify_integrity()` (`document/mod.rs:1936-1949`; `evidence/mod.rs:754-765, 807-898`)
- **Mechanism:**
  1. Unlike `.hcproj` (`project.rs:25-29, 294, 4448`: `MAX_ENTRY_BYTES = 128 MiB`, `MAX_TOTAL_UNCOMPRESSED_BYTES = 128 MiB`, `read_regular_file_bounded` rejecting symlinks/FIFOs/oversized files), `PartDocument::load_from_file_with_evidence` (`document/mod.rs:1944-1949`) calls unbounded `std::fs::read_to_string(path)`.
  2. `extract_top_level_object_field` (`evidence/mod.rs:855, 888-897`) allocates both `extracted_val` and `rebuilt` (`String::with_capacity(input.len())`), peaking at ~3× raw file bytes before `PartDocument::from_json_str` builds a `serde_json::Value` DOM.
  3. `PersistedEvidenceEnvelope::from_json_str` (`mod.rs:754-758`) imposes zero input byte-size, string-length, or `Vec`/`BTreeMap` entry caps prior to `verify_integrity()`. A forged envelope with huge `fem_ledger_entries`, `vertex_von_mises_mpa`, `nodes`, or huge ignored unknown fields is fully allocated/parsed before `verify_integrity()` checks `schema_version`, `envelope_sha256`, or `STRUCTURAL_FEM_LEDGER_CAPACITY (16)` (`mod.rs:651-688`).
  4. Minor CPU note: after the first `\`, `parse_string_cow` (`L1061-1068`) copies unescaped characters one `char` at a time via `rest.chars().next()` rather than slicing unescaped chunks.
- **Future-Cycle Fix:** Reuse bounded regular-file reading for `.hcad` loads, enforce an explicit `MAX_ENVELOPE_JSON_BYTES` guard at `PersistedEvidenceEnvelope::from_json_str`, and bound `fem_ledger_entries` deserialization length to `STRUCTURAL_FEM_LEDGER_CAPACITY` (or pre-validate envelope metadata).

#### `P2-3` — Serde Data-Model Parity Gaps for Future Schema Evolution (`evidence/mod.rs:1194-1287, 1494-1526`)
All four items below are **latent today** (verified by grepping all structs/enums reachable from `PersistedEvidenceEnvelope`), but are concrete footguns if the schema grows while `exact_json` remains:
1. **`f32` double-rounding under `#[serde(tag)]` / `#[serde(tag, content)]` / `#[serde(untagged)]` / `#[serde(flatten)]` (`L1234-1242`):** Serde buffers these through `deserialize_any` -> `visit_f64` -> `Content::F64`, then narrows `f64 as f32`. Verified witness: `"7.038531e-26"` parses directly to `f32` `0x15ae43fd`, vs via `f64` `0x15ae43fe` (1-ULP drift).
2. **Non-string map keys fail (`L1515`):** `ExactMapAccess::next_key_seed` delegates directly to `&mut ExactJsonDeserializer` without a string-unwrapping `MapKey` deserializer (unlike `serde_json/src/de.rs:2345-2420`). Any future `BTreeMap<u32, _>` / `HashMap<usize, _>` serialized as `{"42": ...}` fails with `ungueltige JSON-Zahl`. (Currently all maps in `PersistedEvidenceEnvelope` use `String` keys.)
3. **Missing `deserialize_i128` / `deserialize_u128` (`L1280-1287`):** Unimplemented; inherits Serde's default unsupported error.
4. **`-0` signed-integer & `deserialize_any` parity (`L1194-1210, 1243-1245`):** `exact_json` parses `"-0"` as `i64(0)` in both `impl_int_deser!` and `deserialize_any`, whereas `serde_json` (`src/de.rs:519-522`) classifies `"-0"` as `ParserNumber::F64(-0.0)` (rejecting `"-0"` for `i8..i64` and visiting `-0.0` in `deserialize_any`).

### 2.2 Verification Matrix (Confirmed Clean & Minor Notes)

| Boundary | Exact Code Location | Audit Result |
|---|---|---|
| **Externally-tagged & nested enums** | `evidence/mod.rs:1430-1451, 1528-1629` | **Clean:** Unit (`"Valid"` & `{"Valid": null}`, matching `serde_json/src/de.rs:2192-2194`), newtype, tuple, struct, and nested externally-tagged variants round-trip cleanly; extra keys in `{"V":1,"X":2}` rejected at `L1446`. |
| **Typed `f64`/`f32` overflow, underflow, subnormals, `-0.0`** | `evidence/mod.rs:1289-1309` | **Clean:** `1e309`, `-1e309`, `3.5e38` (for `f32` — stricter than default `serde_json` which narrows to `f32::INFINITY`), `NaN`, `Infinity` all rejected fail-closed; `1e-400`/`-1e-400` underflow to `±0.0`; subnormals (`5e-324` `f64`, `1.4012985e-45` `f32`) parse 0-ULP exact; `-0.0` preserves sign bit (`0x8000_0000_0000_0000`); 1M-digit fractional strings parse in `<3 ms` via Rust `std`. |
| **Malformed numbers (`01`, `-01`, `.5`, `1.`, `+1`, `-`, `1e`, `1e+`, `1e-`)** | `evidence/mod.rs:1081-1124` | **Clean:** All rejected fail-closed in both `from_str` and `extract_top_level_object_field`. (`Note`: `01`/`-01` stops after `0` and fails at container delimiter/EOF rather than inside `scan_number_token`.) |
| **Unicode escapes, surrogates, control chars, UTF-8** | `evidence/mod.rs:761-765, 986-1071` | **Clean (except `P2-1` `\u+XXX`):** Valid UTF-16 surrogate pairs (`\uD83D\uDE00`), unpaired high surrogates (`\uD800`), isolated low surrogates (`\uDC00`), raw `0x00..=0x1F` in both fast & slow loops, `\u0000` (RFC-valid), invalid/truncated escapes, and invalid/overlong UTF-8 (rejected upstream by `std::str::from_utf8` / `read_to_string`) handled cleanly; zero `unsafe` and zero UTF-8 boundary panic risk. |
| **Whitespace, BOM, trailing bytes** | `evidence/mod.rs:810-816, 825-833, 877-883, 930-938` | **Clean (`Note N-2`):** Strict RFC 8259 §2 whitespace (` `, `\t`, `\n`, `\r`); rejects leading UTF-8 BOM (`\u{FEFF}`), `\x0B`, `\x0C`, NBSP, and trailing bytes in `from_str`. Minor `Note N-2`: `extract_top_level_object_field` returns early on empty `{}` (`L831-833`) without checking trailing bytes (`"{} junk"`), though downstream `PartDocument::from_json_str` still rejects it. |
| **Depth limit (`MAX_JSON_DEPTH = 128`)** | `evidence/mod.rs:788, 829, 949-961, 1141, 1164, 1377, 1409, 1441` | **Clean (`Note N-1`):** Bounds stack recursion safely (~25 KB max) and always calls `leave_depth()` before `?` in `deserialize_seq`/`map`/`enum`. Minor `Note N-1`: `extract_top_level_object_field` (`L829`) omits `enter_depth()` for the outer `{`, permitting nesting depth 129 in `skip_value` vs 128 in `from_str`. |
| **Legacy `.hcad` compatibility** | `document/mod.rs:1954-2026` | **Clean:** All 17 `examples/*.hcad` (`schema_version: 2`, no envelope) and legacy v1/missing-version `.hcad` files pass unchanged through `extract_top_level_object_field` into `migrate_value`. Intentional fail-closed difference: `"hainbuch_evidence_envelope": null` is rejected (`document/mod.rs:1968-1973`) while `PartDocument::from_json_str` ignores unknown keys. |
| **`deserialize_bytes` / `byte_buf`** | `evidence/mod.rs:1331-1340` | **Note:** Accepts JSON arrays only (matches `Vec<u8>` serialization; differs from `serde_json`, which also accepts strings). |

---

## 3. Cycle 11 FEM Late-Result Audit Note (`crates/hainbuch-app/src/app.rs:11540-11665`)

### 3.1 What Cycle 11 Already Covers
Inside `p2_fem_stale_safety_all_drift_causes_overlay_clear_and_job_generation_race_guard` (`app.rs:11461-11683`):
1. **Same generation + old load config (in-place edit, no file switch) — `app.rs:11557-11567`:** After solving `18 mm` (`fem_job_generation = 1`, `base_cfg` with `force_n = [4000, -6000, 2000]`) and editing live `force_n[0] = 6500.0`, calls `deliver_fem_analysis_result(app.fem_job_generation, Some(id_18), base_cfg, fem_18)` -> returns `false` (rejected by Gate 2 `jid != live_id` at `app.rs:1022`), keeping `freshness.is_stale()`.
2. **Old generation + different geometry (parameter edit `Flansch_H: 18 -> 20 mm`, no file switch) — `app.rs:11636-11682`:** Installs Job B (`gen = 2`, `id_20`, `fem_20` at `20 mm`), then delivers late Result A (`gen = 1`, `id_18`, `fem_18` at `18 mm`) -> returns `false` (rejected by Gate 1 `job_generation != self.fem_job_generation` at `app.rs:1005`), leaving `fem_out == cert_20`, `freshness.is_current_verified()`, and `last_discarded_stale_job_notice` populated.

### 3.2 Remaining Coverage Gap & Subtle Defense-in-Depth Findings
Cycle 11 does **not** yet test a **late Result A with the exact same geometry/mesh but a different load-case arriving after a file switch (`open_part_or_project_path`)**, and code inspection reveals two subtle defense-in-depth weaknesses exposed specifically by that scenario:

1. **Gate 2 fail-open on `None` + Gate 3 checks `job_cfg` rather than live `self.workspaces.fem.fem_cfg` (`app.rs:1022, 1030-1040`):**
   - `if job_identity.as_ref().is_some_and(|jid| *jid != live_id)` (`app.rs:1022`) skips Gate 2 whenever `job_identity` is `None`.
   - Gate 3 (`app.rs:1030-1040`) then verifies `res.verify_model_binding(&live_bind, &effective_cfg, ...)` using `effective_cfg = job_cfg` (the stale job's config) instead of live `self.workspaces.fem.fem_cfg`.
   - **Consequence:** If geometry/B-Rep/mesh match identically across two load cases (`live_bind` & `mesh` identical) and `deliver_fem_analysis_result` were ever invoked with matching `job_generation` and `job_identity: None`, stale Result A (solved for Load Case A) would pass all 3 gates and be installed under `live_id` (Load Case B)! (In current `poll_result` at `app.rs:8042-8049`, `in_flight = None` passes `self.fem_job_generation.wrapping_sub(1)`, so Gate 1 blocks it today; hardening Gate 2 to `job_identity.as_ref() != Some(&live_id)` and Gate 3 to bind against live `self.workspaces.fem.fem_cfg` makes all 3 gates independently fail-closed.)
2. **Implicit channel coupling in `poll_result` (`app.rs:8035-8058`):** `let in_flight = self.in_flight_fem_job.take();` (`L8040`) executes before checking `doc_name`/`mesh_revision` (`L8041`), relying on `BackgroundWorker::spawn_job` (`worker.rs:322, 396`) creating a fresh `mpsc::channel()` per submission. Carrying `job_generation` + `FemWorkspaceIdentity` inside `BackgroundResult::FemAnalysis` removes this coupling.
3. **File-switch `fem_cfg` state (`app.rs:614-624, 1185-1188`):** `clear_analysis_overlays_keep_temp_dir` bumps `fem_job_generation`, clears `in_flight_fem_job`, calls `worker.cancel_current()`, and clears face/ref vectors, while scalar `force_n`/`fixed_side`/`load_side`/`grid_resolution`/`mesher` persist until overwritten by File B's `restore_persisted_evidence_envelope` (`app.rs:1185-1188`) or user edit.

### 3.3 Deterministic Future-Cycle Test Recipe (Same Geometry/Mesh, Different Load-Case After File Switch)
Add a fast (`<2 s` using `FemMesherKind::VoxelHex8`, `grid_resolution = 6`) unit test in `crates/hainbuch-app/src/app.rs` (`#[cfg(test)]`):
1. **Stage two temp `.hcad` files with bit-identical geometry and distinct sealed load cases:**
   - Clone `PartDocument::sample_hainbuch_flange()` (`18 mm`) once (`doc`). Build once (`build`).
   - Solve `fem_a` under `cfg_a` (`force_n = [4000.0, -6000.0, 2000.0]`) and `fem_b` under `cfg_b` (`force_n = [9000.0, -3000.0, 1000.0]`, distinct `cert_a != cert_b`).
   - Save `case_a.hcad` with `graph_a.to_persisted_envelope()` (`expected_fem_config = Some(cfg_a)`) and `case_b.hcad` with `graph_b.to_persisted_envelope()` (`expected_fem_config = Some(cfg_b)`).
2. **Open File A, capture in-flight Job A identity/generation, then switch to File B via `open_part_or_project_path`:**
   - `app.open_part_or_project_path(&case_a_path)`: assert `cfg_a` restored, `cert_a` active, record `gen_a = app.fem_job_generation` and `(_, id_a) = app.live_fem_identity()`.
   - `app.open_part_or_project_path(&case_b_path)`: assert:
     - `app.fem_job_generation > gen_a` (`clear_analysis_overlays_keep_temp_dir` bumped gen) and `app.in_flight_fem_job.is_none()`,
     - `restore_persisted_evidence_envelope` installed `cfg_b` and `cert_b` (`freshness.is_current_verified()`),
     - **Same geometry/mesh invariant:** `id_b.model_revision_sha256 == id_a.model_revision_sha256`, `id_b.brep_solid_sha256 == id_a.brep_solid_sha256`, `id_b.geometry_sha256 == id_a.geometry_sha256`,
     - **Different load-case invariant:** `id_b.load_bc_only_sha256 != id_a.load_bc_only_sha256` and `id_b.bc_and_mesh_config_sha256 != id_a.bc_and_mesh_config_sha256`.
3. **Assert all three fail-closed rejection modes on late Result A:**
   - **Post-switch stale generation (Gate 1):** `assert!(!app.deliver_fem_analysis_result(gen_a, Some(id_a.clone()), cfg_a.clone(), fem_a.clone()))` -> active `fem_out` stays `cert_b`, `evidence_graph` stays `Valid` with `cert_b`, `freshness.is_current_verified()`.
   - **Hypothetical matching generation, same geometry / mismatched load-case (Gate 2):** `assert!(!app.deliver_fem_analysis_result(app.fem_job_generation, Some(id_a.clone()), cfg_a.clone(), fem_a.clone()))` -> `cert_b` untouched.
   - **Post-hardening Gate 2+3 check (after tightening `app.rs:1022, 1030-1040`):** `assert!(!app.deliver_fem_analysis_result(app.fem_job_generation, None, cfg_a, fem_a))` -> rejected fail-closed, `cert_b` untouched.

---

## 4. Verified Out-of-Repo NIST FTC-07 Cache Staging

Staged strictly outside all git worktrees for `HAINBUCH_REQUIRE_NIST=1`:

- **Environment Variable:** `HAINBUCH_NIST_FTC07_DIR=/Users/lorenc/.gemini/antigravity/scratch/tmp/nist_ftc07_cache`
- **Resolver Match:** Flat layout matches `crates/hainbuch-core/tests/nist_step_interop_lab.rs:94-97`.
- **Source:** Official public-domain `https://www.nist.gov/document/nist-pmi-step-files` (`NIST-PMI-STEP-Files.zip`).

| File | Size (bytes) | Verified SHA-256 | Status |
|---|---|---|---|
| `NIST-PMI-STEP-Files.zip` | `13,976,599` | `8fa78429e6d8d9b0d7681d223b6aa9ec98c3772185c55b1a0e3679b21c181911` | **EXACT MATCH** |
| `nist_ftc_07_asme1_rd.stp` (AP203) | `402,531` | `a0bc551656780b26d7a0ee1beedbc07d43f41efa092f74f3c2d8383417f04481` | **EXACT MATCH** |
| `nist_ftc_07_asme1_ap242-e2.stp` (AP242-e2) | `1,478,375` | `aa8115c12e12a99cc439477cbfd222916f9ec629fbb3c9002b18e0c264c9a892` | **EXACT MATCH** |
