# Cycle 19C5B — App-Only Single-Source Candidate Version Metadata Hotfix

> **Status:** Cycle 19C5B Pure Bug-Fix Candidate — Eliminates version metadata drift between live documentation (`README.md` + `CHANGELOG.md`) and compiled desktop CLI/GUI surfaces by consolidating all candidate version constants and formatters into a single authoritative source of truth in `crates/hainbuch-app/src/startup.rs`, deleting duplicated hardcoded `19C3` / `v19.25.7-Kandidat` literals from `crates/hainbuch-app/src/ui/i18n.rs`, and adding non-circular `README.md` + `CHANGELOG.md` head-parser anti-drift tests across the compiled `hainbuch-cad` binary and headless `egui` desktop surfaces (`7` modified files in `crates/hainbuch-app/` + `7` `.md` docs; `0` diffs on `Cargo.toml`, `Cargo.lock`, `crates/*/Cargo.toml`, `examples/*`, `.github/*`, `crates/hainbuch-core/*`, `crates/hainbuch-agent/*`, `crates/hainbuch-kernel/*`, `crates/hainbuch-sketch/*`, `crates/hainbuch-web/*`, `crates/hainbuch-app/src/document/worker.rs`, and `crates/hainbuch-agent/src/mcp.rs`; exact **`36` MCP tools** preserved).
> **Branch & Base:** `fix/v19-25c5b-single-source-candidate-version-integrity`, base SHA `7b512d8d72bacb21ca1f4fbf5d019c4131a5d815` (Cycle 19C5 `fix/v19-25c5-async-loader-document-epoch-integrity`), isolated App-only worktree `/Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-25c5b-version-ssot` (`Cargo.toml` unchanged at `19.4.0`).
> **3-Way Release & Version Distinction:**
> - Latest published GitHub Release (`GET /releases/latest`): **`v19.2.1`** (`2026-12-24`).
> - Annotated Git tag & Cargo package version on `main`: tag **`v19.4.0`** (`main @ 1fc67a9bf9ff94b4c57a05631e8ac06c6718e304`), Cargo **`19.4.0`** (no published GitHub Release).
> - Current branch state: unreleased **Cycle 19C5B (`v19.25.10`-Kandidat)** pure App-only version-metadata hotfix candidate branch (`0` hosted GitHub Actions CI runs executed on this branch; no merge to `main`, no PR, no tag/release; zero production/CAM/machine approval; Cycle 20+ strictly locked).
> **Verification Status Note:** Phase 3 final verification completed locally on a quiet macOS ARM64 host (`cargo fmt --all -- --check` & `git diff --check` PASS, strict `--release` workspace Clippy `0` warnings, full quiet-host serial `--release -p hainbuch-app -- --test-threads=1` **`300/300 PASS`** in `984.53 s` summed / `984.85 s` wall [`0` retries], `docs_consistency` `2/2 PASS`, and real compiled Mach-O ARM64 release binary `target/release/hainbuch-cad` [`26,012,192 B`] CLI & bare GUI smoke `4/4 PASS`). Independent external Linux verification previously passed parent Cycle 19C5 (`297/297` + `4/4` async-loader cases), whereas Cycle 19C5B itself is verified locally on macOS ARM64 ONLY with `0` hosted GitHub Actions CI runs.

---

## 1. Verbatim BEFORE-FIX Baseline Drift Evidence (Unmodified Parent `7b512d8`)

Before editing any production constant or `.md` doc on unmodified `7b512d8d72bacb21ca1f4fbf5d019c4131a5d815`:

1. **Freshly Compiled Release Binary (`target/release/hainbuch-cad`) on Unmodified `7b512d8`:**
   - `target/release/hainbuch-cad --version` (and `-V`):
     ```text
     Hainbuch CAD 19.4.0 (Zyklus 19C3 / v19.25.7-Kandidat)
     ```
   - `target/release/hainbuch-cad --help` (line 1):
     ```text
     Hainbuch CAD 19.4.0 (Zyklus 19C3 / v19.25.7-Kandidat)
     ```
   - Meanwhile unmodified `README.md` L12 declared **`Cycle 19C5` (`v19.25.9` candidate)** and unmodified `CHANGELOG.md` L9 declared **`## [Unreleased — Entwicklungsstand Zyklus 19C5 / v19.25.9-Kandidat]`** — a live 2-cycle / 2-candidate version drift caused by stale hardcoded `"19C3"` / `"v19.25.7-Kandidat"` literals duplicated across `startup.rs` and `ui/i18n.rs`.

2. **Non-Circular Head-Only Doc-vs-Binary/UI Validator Failing Verbatim on Unmodified `7b512d8`:**
   - `cli_startup_integrity_lab` (`2 passed; 2 failed`, exit `101`):
     ```text
     assertion `left == right` failed: CLI --help header must match declared README.md + CHANGELOG.md candidate metadata (declared 19C5 / v19.25.9-Kandidat, got 'Hainbuch CAD 19.4.0 (Zyklus 19C3 / v19.25.7-Kandidat)')
       left: "Hainbuch CAD 19.4.0 (Zyklus 19C3 / v19.25.7-Kandidat)"
      right: "Hainbuch CAD 19.4.0 (Zyklus 19C5 / v19.25.9-Kandidat)"

     Real compiled hainbuch-cad binary drifted from declared README.md + CHANGELOG.md metadata: CLI --version drift: docs declare '19C5 / v19.25.9-Kandidat' (expected 'Hainbuch CAD 19.4.0 (Zyklus 19C5 / v19.25.9-Kandidat)'), but binary emitted 'Hainbuch CAD 19.4.0 (Zyklus 19C3 / v19.25.7-Kandidat)' | CLI --help header drift: docs declare '19C5 / v19.25.9-Kandidat' (expected 'Hainbuch CAD 19.4.0 (Zyklus 19C5 / v19.25.9-Kandidat)'), but binary emitted 'Hainbuch CAD 19.4.0 (Zyklus 19C3 / v19.25.7-Kandidat)'
     ```
   - `startup::tests::version_surfaces_match_declared_docs_non_circular` (`0 passed; 1 failed`, exit `101`):
     Caught all **8** drifting surface checks simultaneously (`CLI --version`, `CLI --help`, `Window title (clean)`, `Window title (dirty)`, `Ribbon full badge`, `Ribbon compact badge`, `About title`, `About subtitle`) comparing declared `19C5 / v19.25.9-Kandidat` against actual `19C3 / v19.25.7-Kandidat`.

---

## 2. Single-Source-of-Truth Root Fix (`crates/hainbuch-app/` ONLY)

| File / Location | Exact Fix & Invariants | Anti-Drift Verification |
|---|---|---|
| [startup.rs](../crates/hainbuch-app/src/startup.rs) | Consolidated ALL authoritative candidate version constants (`APP_CARGO_VERSION = env!("CARGO_PKG_VERSION")` [`"19.4.0"`], `APP_CYCLE_TAG = "19C5B"`, `APP_CANDIDATE_VERSION = "v19.25.10-Kandidat"`) and formatters (`display_version_short`, `display_version_long`, `display_version_badge`, `display_version_badge_compact`, `display_version_about_title`, `display_version_about_subtitle`, `default_startup_ready_toast`, `window_title_for_doc`) into `startup.rs` as the sole production source of truth. | `startup::tests::version_surfaces_match_declared_docs_non_circular` (`+1` new test), `version_constants_and_window_title_match_declared_docs`, `parse_cli_args_handles_help_version_flags_umlauts_and_errors` |
| [ui/i18n.rs](../crates/hainbuch-app/src/ui/i18n.rs) & [ui/mod.rs](../crates/hainbuch-app/src/ui/mod.rs) | Deleted all duplicated `UI_CYCLE_TAG` / `UI_CANDIDATE_VERSION` / `display_version_*` definitions from `ui/i18n.rs` and re-exported strictly from `crate::startup` (zero `"19C..."` / `"v19.25...."` literals in non-test `ui/i18n.rs`). | `ui::i18n::tests`, `ui::ribbon::tests`, `ui::dialogs::tests` + source-level SSOT guard in `app.rs` |
| [cli_startup_integrity_lab.rs](../crates/hainbuch-app/tests/cli_startup_integrity_lab.rs) | Added strict head-only `parse_declared_current_candidate_from_docs` (parses `README.md` top status block before first `---` AND `CHANGELOG.md` first `## [` heading only, verifying 3-way separation `v19.2.1` vs `19.4.0` vs candidate and README/CHANGELOG agreement) + real compiled binary `--version`/`-V`/`--help`/`-h` checks + explicit `stale_19c3_version_output_is_explicitly_rejected_against_declared_docs` negative self-test (`+1` new test). | `cli_startup_integrity_lab` **`4/4 PASS`** |
| [app.rs](../crates/hainbuch-app/src/app.rs), [ui/ribbon.rs](../crates/hainbuch-app/src/ui/ribbon.rs), [ui/dialogs.rs](../crates/hainbuch-app/src/ui/dialogs.rs) | Wired `default_startup_ready_toast()`, replaced stale hardcoded `"19C3"` expectations in `ui/ribbon.rs`, `ui/dialogs.rs`, and `c19c3_desktop_ctrl_o_*` (preserving historical C3 doc comments) with live parsed `README.md`/`CHANGELOG.md` checks, and added `c19c5b_desktop_version_ssot_matches_declared_readme_changelog_and_rejects_stale_19c3` (`+1` new E2E test) validating all 5 surfaces + 8-check stale-`19C3` rejection + `ui/i18n.rs` source-level SSOT. | `c19c5b_*` **`1/1 PASS`**, `c19c3_desktop_ctrl_o_*` **`1/1 PASS`**, `ui::*` PASS |

---

## 3. Verification Summary (Local macOS ARM64 `--release` — Approved Option 2 App-Only Scope, Finalized)

- **Code, Hygiene & Static Safety Checks (Executed on Cycle 19C5B):**
  - `cargo fmt --all -- --check` & `git diff --check`: **PASS**
  - Strict `--release` workspace Clippy (`--workspace --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`): **`0` warnings** across all 6 crates and all targets
  - Non-test static safety scan across all `6` modified `crates/hainbuch-app/src/*.rs` files: **`0`** non-test `unwrap`/`expect`/`panic!`/`todo!`/`unimplemented!`/`unreachable!`, **`0`** `set_var`/`remove_var`, and **`0`** non-test `"19C3"`/`"v19.25.7"` literals (`ui/i18n.rs` delegates strictly to `crate::startup`)
  - Protected-path diff (`Cargo.toml`, `Cargo.lock`, `crates/*/Cargo.toml`, `examples/*`, `.github/*`, all 5 other crates, `worker.rs`, `mcp.rs`, historical C17–C19C5 reports): **`0` files**; exact **`36` MCP tools** confirmed in `crates/hainbuch-agent/src/mcp.rs`
  - `CHANGELOG.md` `## [v19.4.0]`..EOF SHA-256: byte-identical **`9af2eb1c648f8d73b350f410716fd2397f138c0a38f90bc92941959d8d3bcf91`**; `0` broken local relative markdown links across all 7 touched `.md` files
- **Full Quiet-Host Serial `--release` Verification (`0` Retries):**
  - `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 cargo test --release -p hainbuch-app -- --test-threads=1`: **`300 passed; 0 failed; 0 ignored; 0 retries`** in **`984.53 s` summed / `984.85 s` wall** (`+3` new C19C5B tests vs. C19C5 `297`):
    - `bin/hainbuch-cad`: **`296 / 296 PASS`** (`983.01 s`, untouched `worker.rs` `30 s` gate passing on first run, including `startup::tests::version_surfaces_match_declared_docs_non_circular` and `c19c5b_desktop_version_ssot_matches_declared_readme_changelog_and_rejects_stale_19c3`)
    - `tests/cli_startup_integrity_lab`: **`4 / 4 PASS`** (`1.52 s`, incl. `stale_19c3_version_output_is_explicitly_rejected_against_declared_docs`)
  - `cargo test --release -p hainbuch-agent --test docs_consistency`: **`2 / 2 PASS`** (`0.00 s`, exact `36` MCP tools & `v19.4.0`), plus post-doc-finalization re-verification of `cli_startup_integrity_lab` (`4/4`), `c19c5b_` (`1/1`), and `docs_consistency` (`2/2`)
- **Real Compiled Release Binary CLI & Read-Only Bare GUI Smoke (`target/release/hainbuch-cad`, `26,012,192` bytes):**
  - `--version` (exit `0`, `0.657 s`; `-V` exit `0`, `0.070 s`): exact stdout `'Hainbuch CAD 19.4.0 (Zyklus 19C5B / v19.25.10-Kandidat)'`
  - `--help` (exit `0`, `0.070 s`): line 1 `'Hainbuch CAD 19.4.0 (Zyklus 19C5B / v19.25.10-Kandidat)'` (`22` lines, empty stderr)
  - `--bogus /tmp/dummy.hcad` (exit `2`, `0.071 s`): German stderr `"Fehler: Unbekannte Option '--bogus'. Verwenden Sie '--help' für alle gültigen Optionen."`, no GUI
  - Bare read-only GUI launch: `alive_2.5s = True`, clean `SIGTERM` (`rc = -15`, elapsed `2.513 s`; `2.528 s` with `--allow-multiple-instances`), `0` crash signatures, `0` TCC bypass
- **Option-2 Combined Scope (`5` Untouched Crates Carried Forward Unchanged — `0` Code Diffs):**
  - Directly verified on Cycle 19C5B: **`300`** (`hainbuch-app` serial `--release`, plus `docs_consistency` `2/2` re-verified directly)
  - Carried forward unchanged from verified Cycle 19C4 `0deb6baa`: **`839`** (`hainbuch-core` `726/726 + 1 ignored` [`2,327.24 s` / `2,333 s` wall] + separate `1,000`-step nightly fuzz `1/1 PASS` [`36.20 s`]; `hainbuch-agent` `113/113` [`705.78 s` / `791 s` wall])
  - Carried forward unchanged from verified Cycle 19C2 `c5e28581`: **`220`** (`hainbuch-kernel` `103/103` [`77.31 s`], `hainbuch-sketch` `72/72` [`0.01 s`], `hainbuch-web` `45/45` [`40.16 s`])
  - **Combined Option-2 Total:** **`1,359` regular workspace tests** (`300 + 839 + 220`) + **`1` separate `1,000`-step nightly fuzz (`1/1 PASS`, `36.20 s` on `0deb6baa`)**.

---

## 4. Honest Open Platform & Governance Boundaries

1. **Zero Hosted GitHub Actions CI Runs & Local macOS ARM64 Scope Only:** Independent Linux verification previously confirmed parent Cycle 19C5 (`297/297` + `4/4` async-loader cases), whereas Cycle 19C5B itself is verified **locally on macOS ARM64 ONLY** with **`0` hosted GitHub check-runs** executed on `fix/v19-25c5b-single-source-candidate-version-integrity`; Ubuntu Jammy `.deb`/`.tar.gz` execution and interactive native Linux/Windows GUI clicks remain unexecuted locally.
2. **Retained Open Caveats:** The macOS 16-thread monolithic `hainbuch-app` parallel OCCT FIFO queueing caveat (`worker.rs` untouched), C18B `7/10` default-10T soak obligation, narrow `bench56` cold headroom, macOS ARM64 Rust+C++ OCCT-FFI sanitizer ABI block, and pre-`main()` OS `ld.so` exit `127` boundary remain explicitly OPEN; **Cycle 20+** stays strictly locked.
3. **Strict Isolation:** All **`35/35`** sibling worktrees (including `main @ 1fc67a9bf9`, C19C2 `c5e28581`, C19C3 `63662f90`, C19C4 `0deb6baa`, C19C5 `7b512d8d`, and all 30 older siblings), PR #11 (`OPEN`), manifests, `examples/*`, `.github/*`, all 5 other crates, `worker.rs`, `mcp.rs` (exact `36` MCP tools), and all historical Cycle 17–19C5 reports remain 100% untouched.
