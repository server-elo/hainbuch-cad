# Cycle 19B — `hainbuch-cli` Exit-Code & Strict Flag-Parsing Integrity (`v19.25.1`-Kandidat)

- **Branch:** `fix/v19-25b-tolerance-solver-cli-integrity`
- **Baseline Commit:** `4a2fd2633e18b3e1bb13496d75baa16d1f5f2d05`
- **Scope (Finding 4 + Findings 1–2 Agent/CLI Consistency):**
  - [hainbuch-cli.rs](../crates/hainbuch-agent/src/bin/hainbuch-cli.rs)
  - [session.rs](../crates/hainbuch-agent/src/session.rs)
  - [session_tests.rs](../crates/hainbuch-agent/src/session_tests.rs)
  - [cli_integrity_lab.rs](../crates/hainbuch-agent/tests/cli_integrity_lab.rs)
- **Protected Contracts Preserved:**
  - `mcp.rs` unchanged (**36** MCP tools preserved 1:1).
  - Global `ToolResult` transport semantics in `session.rs` unchanged (`ToolResult::ok` with `ok: true, passed: false` preserves API/MCP transport-OK vs. engineering-verdict separation).

---

## 1. Reproducible Baseline Subprocess Evidence (Unmodified `4a2fd26`)

Measured directly against the compiled `--release` binary built on unmodified `4a2fd26` (`cargo build --release -p hainbuch-agent --bin hainbuch-cli`) using `examples/spannflansch_dn110.hcad` (unmodified):

| # | Invocation (Baseline `4a2fd26`) | Exit Code | Measured JSON Summary | Observed Defect |
|---|---|---:|---|---|
| 0 | `hainbuch-cli dfm examples/spannflansch_dn110.hcad --workspace-root <wt>` | `0` | `ok=true, passed=true, dfm_score=94, grade="A"` (`MODERATE_BUY_TO_FLY`) | Control (passing case) |
| 1 | `hainbuch-cli dfm examples/spannflansch_dn110.hcad --min-wall 1000 --workspace-root <wt>` | **`0`** | `ok=true, passed=false, dfm_score=64, grade="C"` (`MODERATE_BUY_TO_FLY`, `THIN_OVERALL_SECTION`, `THIN_LOCAL_WALL_3D`) | **Silent CI false-green:** engineering DFM failure exited `0` |
| 2 | `hainbuch-cli dfm examples/spannflansch_dn110.hcad --bogus-flag --workspace-root <wt>` | **`0`** | `ok=true, passed=true, dfm_score=94, grade="A"` | **Unknown flag silently ignored** |
| 3 | `hainbuch-cli dfm examples/spannflansch_dn110.hcad --min-wal 1000 --workspace-root <wt>` | **`0`** | `ok=true, passed=true, dfm_score=94, grade="A"` | **Typo flag + argument silently ignored** (used default `min_wall=1.5`) |
| 4a | `hainbuch-cli dfm examples/spannflansch_dn110.hcad --min-wall 1.5 --min-wall 1000 --workspace-root <wt>` | **`0`** | `ok=true, passed=true, dfm_score=94, grade="A"` | **Duplicate flag silently took first value (`1.5`), ignored `1000`** |
| 4b | `hainbuch-cli dfm examples/spannflansch_dn110.hcad --min-wall=1.5 --min-wall 1000 --workspace-root <wt>` | **`0`** | `ok=true, passed=true, dfm_score=94, grade="A"` | **Mixed inline/space duplicate flag silently ignored** |
| 5 | `hainbuch-cli dfm examples/spannflansch_dn110.hcad stray_extra_arg --workspace-root <wt>` | **`0`** | `ok=true, passed=true, dfm_score=94, grade="A"` | **Stray positional argument silently ignored** |
| 6a | `hainbuch-cli dfm examples/spannflansch_dn110.hcad --min-wall --workspace-root <wt>` | **`0`** | `ok=true, passed=true, dfm_score=94, grade="A"` | **Missing trailing value silently fell back to default `1.5`** |
| 6b | `hainbuch-cli dfm examples/spannflansch_dn110.hcad --min-wall --stock-allow 2.0 --workspace-root <wt>` | `1` | `ok=false, error="Invalid numeric value '--stock-allow' for flag '--min-wall'"` | String flags would silently swallow the next flag token as their value |
| 6c | `hainbuch-cli dfm examples/spannflansch_dn110.hcad --workspace-root <wt> --workspace-root <wt>` | **`0`** | `ok=true, passed=true, dfm_score=94, grade="A"` | **Duplicate global `--workspace-root` silently overwritten** |
| 7 | `hainbuch-cli export examples/spannflansch_dn110.hcad <tmp>/bogus_export.stl --bogus-flag` | **`0`** | `ok=true, bytes_written=233184` | **Wrote `233,184`-byte STL output despite unknown flag** |

---

## 2. Exact CLI Exit-Code & Transport-vs-Verdict Contract (All 18 Subcommands)

### 2.1 API / MCP vs. CLI Separation (`dfm`)

- **`session.rs` (`cad_dfm_check`) — Unchanged:** Returns `ToolResult::ok` (`is_error = false`, `payload["ok"] = true`) with engineering verdict `payload["passed"] = high_risk_count == 0`. Genuine preconditions (e.g., missing 3D solid) return `ToolResult::err` (`is_error = true`, `payload["ok"] = false`).
- **`hainbuch-cli dfm` — Default (CI/Gate Fail-Closed):**
  - Exits **`0` (`ExitCode::SUCCESS`)** **if and only if** `res.is_error == false` AND `payload["ok"] == Some(true)` AND `payload["passed"] == Some(true)`.
  - Exits **non-zero (`ExitCode::FAILURE`)** whenever `res.is_error == true`, `payload["ok"] != Some(true)`, `payload["passed"] == Some(false)`, OR `payload["passed"]` is missing/null/non-boolean (**fail-closed**).
- **`hainbuch-cli dfm --report-only` — Explicit Report-Pipeline Opt-In:**
  - Exits **`0`** when transport/file/parse succeeded (`res.is_error == false` AND `payload["ok"] == Some(true)`), even when `payload["passed"] == Some(false)`.
  - **Still exits non-zero** on any flag parse error, missing/invalid file, workspace-sandbox violation, or missing-solid error (`res.is_error == true` or `payload["ok"] != Some(true)`).

### 2.2 Per-Command Exit-Code Matrix (All 18 Subcommands + Global Meta-Commands)

Every subcommand validates ALL flags, enums, numeric ranges, duplicates, and positional bounds **before** opening files or touching any output target. Any parse error prints a structured JSON error (`{"ok": false, "error": "..."}`) to `stdout` and exits non-zero without creating or modifying output files.

| Subcommand | Allowed Positionals | Exit `0` Condition | Exit Non-Zero Condition | Output-Target Guard |
|---|---|---|---|---|
| *(no args)* / `--help` / `-h` / `<cmd> --help` / `<cmd> -h` | `0` (or `1` valid `<cmd>` after `--help`) | Valid usage request | Stray/unknown arguments with `--help`/`-h` | Read-only |
| `--version` / `-V` | `0` | Exact version request | Stray arguments after `--version`/`-V` | Read-only |
| `new` | `1` (`<out.hcad\|.hcproj>`) | Parse OK, `cad_new_part` OK, `cad_save` OK (`ok == true`) | Parse/enum/material/sandbox/build/save error | Validated before creation |
| `inspect` | `1` (`<file>`) | Parse OK, open OK, `cad_get_state` (`ok == true`), optional `cad_measure` OK | Parse/open/measure error or rebuild error (`ok != true`) | Read-only |
| `topology` | `1` (`<file>`) | Parse OK (`--faces` and `--edges` mutually exclusive), `ok == true` | Parse error, conflicting `--faces`+`--edges`, open/tool error | Read-only |
| `render` | `2` (`<file>`, `<out.png>`) | Parse/preset/size OK, render + PNG write OK (`ok == true`) | Parse/preset/sandbox/render/write error | Target untouched on parse error |
| `export` | `2` (`<file>`, `<out>`) | Parse/deflection OK, export OK (`ok == true`) | Parse/sandbox/format/export error | Target untouched on parse error |
| `dfm` | `1` (`<file>`) | Default: `!is_error && ok == true && passed == true`; `--report-only`: `!is_error && ok == true` | Default: any error or `passed != true` (fail-closed); `--report-only`: any transport/parse/open error | Read-only |
| `verify` | `1` (`<file>`) | Parse/policy/scenario OK AND `!is_error && ok == true` (fail-closed) | Parse/open/policy/HMAC error OR verification verdict failed (`ok != true`) | Read-only |
| `tolerance-scan` | `0..=1` (`[file]`) | Parse/mode OK, `!is_error && ok == true`, `passed != Some(false)`, `deck_valid != Some(false)`, and (if solver ran) `converged == true && exit_code == 0` | Parse/incompatible flags (`--run-ccx` + non-FEM mode), sandbox/export/deck validation failure, or non-converged/non-zero solver exit (both JSON and human output modes) | `--calculix-out` untouched on parse error |
| `openfoam` | `1` (`<file>`) | Parse/fluid OK, `!is_error && ok == true`, and (if solver ran) `converged == true && exit_code == 0` | Parse/fluid/sandbox/export/solver error (both JSON and human output modes) | `--export-dir` untouched on parse error |
| `optimize` | `2` (`<file>`, `<action>`) | Parse/action/param OK, `!is_error && ok == true` (`applied == false` recommendation-only is valid `ok == true`), optional `--out` save OK | Parse/action/duplicate `--param` key/sandbox/rollback error or `ok != true` (both JSON and human output modes) | `--out` untouched on parse error or `--dry-run` |
| `featureworks` | `1` (`<file>`) | Parse OK, `ok == true` | Parse/open/no-solid error | Read-only |
| `cam` | `1` (`<file>`) | Parse/controller OK, `ok == true` | Parse/controller/sandbox/write error | `--out` untouched on parse error |
| `fem` | `1` (`<file>`) | Parse/mesher/sides/analysis-type OK AND `!is_error && ok == true` (converged + valid + integrity verified) | Parse/enum/open/solve error OR solver/convergence failure (`ok != true`) | Read-only |
| `modal` | `1` (`<file>`) | Parse/mesher/fixed OK AND `!is_error && ok == true` (valid modes / Campbell passed) | Parse/enum/open/solve error OR modal/Campbell failure (`ok != true`) | Read-only |
| `drawing` | `2` (`<file>`, `<out>`) | Parse/sheet OK, drawing write OK (`ok == true`) | Parse/sheet/format/sandbox/write error | `<out>` untouched on parse error |
| `heal` | `1` (`<file>`) | Parse OK, `deep_heal` OK (`ok == true`), optional `--out` save OK | Parse/sandbox/heal/save error | `--out` untouched on parse error |
| `direct-edit` | `2` (`<file>`, `<action>`) | Parse/action/plane/faces OK, edit OK (`ok == true`), optional `--out` save OK | Parse/action/empty `--faces`/sandbox/edit/save error | `--out` untouched on parse error |
| `batch` | `1` (`<steps.json>`) | Parse OK, sandboxed script read/parse OK, all steps `is_error == false` (`ok == true`) | Parse/sandbox/JSON error OR any step `is_error == true` | Sandbox enforced before reading script |

---

## 3. Strict Flag-Parsing Guarantees (`CommandSpec` Engine)

- **Rejected (JSON `{"ok": false, "error": "..."}` + non-zero exit + zero output mutation):**
  - Unknown long or short flags (`--bogus-flag`, `-x`) and typos (`--min-wal`)
  - Duplicate non-repeatable flags in any form (`--min-wall 1.5 --min-wall 2.0`, `--min-wall=1.5 --min-wall 2.0`, duplicate boolean flags `--report-only --report-only`, duplicate global `--workspace-root`)
  - Duplicate parameter key across repeatable `--param` flags (`--param A=1 --param A=2`)
  - Values passed to boolean flags (`--report-only=true`)
  - Missing flag values at end-of-argv (`--min-wall`), empty inline (`--min-wall=`), or immediately followed by another flag (`--min-wall --stock-allow 2.0`, `--min-wall --help`)
  - Non-finite (`NaN`, `inf`, `-inf`), non-numeric, or out-of-domain values (`--min-wall -2.0`, `--min-wall 0`, `--res 0`, empty `--faces`)
  - Invalid enum values (`--template`, `--preset`, `--mesher`, `--fixed`, `--load`, `--analysis-type`, `--controller`, `--sheet`, `--plane`, `--axis`, `--balancing-grade`, `--target-grade`, `--validation-policy`, `--fluid`, `--mode`, `--material`)
  - Stray / extra positional arguments (`dfm part.hcad stray.hcad`) and unknown subcommands
- **Preserved Legitimate Forms:**
  - Global `--workspace-root <DIR>` and `--workspace-root=<DIR>` at any position before `--`
  - Negative finite numeric values (`--fx -100.5`, `--fy -5000`, `--fz -0.1`, `--offset -2.5`, `--plane-offset -0.1`, `--angle -15`)
  - Signed axis / boundary tokens (`--fixed -y`, `--load +y`, `--axis -x`)
  - Repeatable `--param K=V` and `--param=K=V` on `optimize`
  - Global and per-command `--help` / `-h` and `--version` / `-V`

---

## 4. Post-Fix Measured Subprocess & Verification Results (`v19.25.1`-Kandidat)

### 4.1 Baseline (`4a2fd26`) vs. Post-Fix Real-Subprocess Matrix (`target/release/hainbuch-cli`)

| # | Invocation | Baseline `4a2fd26` Exit / Outcome | Post-Fix Exit / Outcome |
|---|---|---|---|
| 0 | `dfm examples/spannflansch_dn110.hcad --workspace-root <wt>` | `0` (`ok=true, passed=true, score=94`) | **`0`** (`ok=true, passed=true, score=94`) |
| 1 | `dfm examples/spannflansch_dn110.hcad --min-wall 1000 --workspace-root <wt>` | **`0`** (`ok=true, passed=false, score=64` — **BUG**) | **`1`** (`ok=true, passed=false, score=64` — **fail-closed!**) |
| 1b | `dfm examples/spannflansch_dn110.hcad --min-wall 1000 --report-only --workspace-root <wt>` | *(flag unsupported)* | **`0`** (`ok=true, passed=false, score=64` — explicit report opt-in; transport/file error still exits `1`) |
| 2 | `dfm examples/spannflansch_dn110.hcad --bogus-flag --workspace-root <wt>` | **`0`** (`passed=true, score=94` — **BUG**) | **`1`** (`{"ok": false, "error": "Unknown flag '--bogus-flag' for command 'dfm'"}`) |
| 3 | `dfm examples/spannflansch_dn110.hcad --min-wal 1000 --workspace-root <wt>` | **`0`** (`passed=true, score=94` — **BUG**) | **`1`** (`{"ok": false, "error": "Unknown flag '--min-wal' for command 'dfm'"}`) |
| 4a | `dfm examples/spannflansch_dn110.hcad --min-wall 1.5 --min-wall 1000 --workspace-root <wt>` | **`0`** (`passed=true, score=94` — **BUG**) | **`1`** (`{"ok": false, "error": "Duplicate flag '--min-wall' for command 'dfm'"}`) |
| 4b | `dfm examples/spannflansch_dn110.hcad --min-wall=1.5 --min-wall 1000 --workspace-root <wt>` | **`0`** (`passed=true, score=94` — **BUG**) | **`1`** (`{"ok": false, "error": "Duplicate flag '--min-wall' for command 'dfm'"}`) |
| 5 | `dfm examples/spannflansch_dn110.hcad stray_extra_arg --workspace-root <wt>` | **`0`** (`passed=true, score=94` — **BUG**) | **`1`** (`{"ok": false, "error": "Unexpected extra positional argument(s) for 'dfm': stray_extra_arg"}`) |
| 6a | `dfm examples/spannflansch_dn110.hcad --min-wall --workspace-root <wt>` | **`0`** (`passed=true, score=94` — **BUG**) | **`1`** (`{"ok": false, "error": "Missing value for flag '--min-wall'"}`) |
| 6b | `dfm examples/spannflansch_dn110.hcad --min-wall --stock-allow 2.0 --workspace-root <wt>` | `1` (numeric parse accident) | **`1`** (`{"ok": false, "error": "Missing value for flag '--min-wall' (unexpected token '--stock-allow')"}`) |
| 6c | `dfm examples/spannflansch_dn110.hcad --workspace-root <wt> --workspace-root <wt>` | **`0`** (**BUG**) | **`1`** (`{"ok": false, "error": "Duplicate global flag '--workspace-root'"}`) |
| 7 | `export examples/spannflansch_dn110.hcad <tmp>/bogus_export.stl --bogus-flag` | **`0`** (wrote **`233,184 B`** — **BUG**) | **`1`** (`{"ok": false, "error": "Unknown flag '--bogus-flag' for command 'export'"}`, **file NOT created**) |

### 4.2 Agent / CLI Consistency with Core Findings 1 & 2 (`session.rs` & `hainbuch-cli.rs`)

- **`cad_tolerance_scan` (`session.rs`) & `hainbuch-cli tolerance-scan`:**
  - Replaced hardcoded `default_chuck_tolerance_specs()` on single parts with `infer_scan_params_from_part(&self.doc)`.
  - Computes and attaches `ToleranceScanIdentity` (`compute_tolerance_scan_identity_part` / `compute_tolerance_scan_identity_assembly`) and deterministic `halton_seed` (`--seed` CLI flag / `halton_seed` MCP arg) via `run_assembly_tolerance_scan_with_options`.
  - Uses `probe_calculix_solver()` (`status.is_runnable()`) instead of raw `find_calculix_binary()`, exposing `calculix_probe` in payload.
  - Preserves `ExplicitManualOverride` provenance for legacy `custom_tolerances` inputs without explicit `provenance`, and never disguises `ExploratoryTemplateDefault` specs as CAD-bound (`all_tolerances_bound=false`, `release_grade_tolerance_verified=false`).
  - Two identical B-Reps with bound `0.010 mm` vs. `0.020 mm` PMI tolerances share identical `scan_identity.geometry_brep_sha256`, produce distinct `scan_identity.tolerance_specs_sha256`, and consume exact `0.010` vs. `0.020 mm` with `BoundPmiDimension` provenance and concrete `binding_target`.
- **`cad_optimize_part` (`action="apply_tolerances"`) & `hainbuch-cli optimize ... apply-tolerances`:**
  - Uses `infer_scan_params_from_part(&working)` + `run_assembly_tolerance_scan_with_options`, computes read-only `plan_tolerance_optimizations` (`tolerance_plan` attached to JSON payload), and supports explicit spec confirmation (`confirmed_spec_ids` / repeatable `--confirm-spec <SPEC_ID>`).
  - `--dry-run` and `confirmed_spec_ids: []` guarantee `0` mutation (and `--out` is not written on `--dry-run`).
  - Confirmed persistence updates `doc.pmi_dimensions` (`0.010 -> 0.020 mm`), survives `.hcad` save/reopen, and is consumed as `0.020 mm` by subsequent `tolerance-scan` calls.

### 4.3 Gate & Test Verification Summary (Quiet Host, `0` Reruns)

| Gate / Target | Result | Measured Details |
|---|---|---|
| `rustfmt --check` & `git diff --check` | **PASS** | `0` formatting or whitespace issues across all modified/new files |
| Non-test Zero-Panic Diff-Audit (`hainbuch-cli.rs`, `session.rs`) | **PASS (`0` hits)** | `0` added non-test `unwrap`/`expect`/`panic!`/`todo!`/`unimplemented!`/`unreachable!` (removed 2 pre-existing `unreachable!()` in `session.rs`) |
| Strict Clippy (`cargo clippy -p hainbuch-agent --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`) | **PASS (`0` warnings)** | `5.41 s` |
| `cargo test --release -p hainbuch-agent --test docs_consistency` | **PASS (`2/2`)** | `0.00 s` (`36` MCP tools intact, `mcp.rs` untouched) |
| `cargo test --release -p hainbuch-agent --test cli_integrity_lab` | **PASS (`5/5`)** | `17.03 s` (real compiled `hainbuch-cli` subprocess tests incl. DFM fail-closed & `--report-only`, strict flag rejection, output-target sentinel guards, negative numbers/repeatable `--param`/`--help`, 2-B-Rep bound PMI consistency) |
| `cargo test --release -p hainbuch-agent --bin hainbuch-cli` | **PASS (`7/7`)** | `44.85 s` (`HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1`) |
| `cargo test --release -p hainbuch-agent --lib` | **PASS (`57/57`)** | `371.24 s` (`HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1`, incl. `c19b_dfm_check_preserves_transport_ok_vs_engineering_verdict_separation` & `c19b_tolerance_scan_and_optimize_consume_bound_pmi_and_separate_plan_from_confirmed_apply`) |
| **Total `hainbuch-agent` `--release` Tests** | **PASS (`71 / 0 / 0`)** | `0` failures, `0` ignored |

