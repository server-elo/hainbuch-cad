# Cycle 12 Desktop Drawing Integrity Report (`Hainbuch_Spannflansch_DN110`)

> **Branch:** `fix/v19-18-desktop-drawing-integrity` (base `b0368d7578c370c27279cfbacbde34a9f741f0d7`)  
> **Host / Environment:** macOS `26.4` (`Build 25E246`), Apple M1 Max (`arm64`), Rust `--release` (ThinLTO, `codegen-units = 1`), `OMP_NUM_THREADS=1`, `HAINBUCH_REQUIRE_GMSH=1`  
> **Target Model:** Disposable copy of built-in `PartDocument::sample_hainbuch_flange()` (`DN110`, `AlloySteel42CrMo4`, `10` features, `Flansch_H = 18 mm`, all-edge `Verrundung_R = 1.0 mm`) loaded via `RibbonAction::LoadSampleFlange` (headless multi-frame tests) and `hainbuch-cli new --template sample_flange` (native launch check) — **explicitly NOT** `examples/spannflansch_dn110.hcad` (`R2.0 mm`, 11 features).  
> **Zero AI / MCP Dependency:** Every Desktop test and export verification below runs purely through manual Desktop `HainbuchCadApp` state transitions, headless multi-frame `egui::Context::run` inputs, and direct `hainbuch-core` HLR/export pipelines.

---

## 1. Strict Engineering Boundaries & Non-Transfer Guarantees

1. **Synthetic Revision Verification Only:** The `Flansch_H: 18 mm -> 20 mm` (and `22 mm` first-frame auto-update check) parametric edits exist solely to verify associative 2D drawing freshness, deferred update safety (`auto_update_3d == false`), fail-closed export protection, async HLR race guards, signoff invalidation, Undo/Redo, and cold `.hcad`/`.hcproj` persistence. Do **not** derive manufacturing release claims or operating limits from synthetic test signoffs.
2. **Deferred Update Workflow Preserved:** `Auto-Update 3D == false` is intentionally preserved (matching professional CAD deferred drawing update workflows). Stale cached previews remain viewable on the 2D sheet canvas with unmistakable stale banners/badges, while regular `SVG`/`PDF`/`DXF` exports fail closed before touching disk unless updated (atomically via `Aktualisieren & Exportieren` or manually via `Jetzt aktualisieren (HLR)` / `Ableiten (HLR)`), with a clearly separated opt-in watermarked stale-draft export path.
3. **Protected Paths Untouched:** Zero edits to `examples/*`, `Cargo.toml`, `Cargo.lock`, `main`, or any sibling worktree.

---

## 2. Verbatim Baseline `b0368d7` Bug Reproduction Proof

Executed directly on unmodified `b0368d7578c370c27279cfbacbde34a9f741f0d7` prior to applying Cycle 12 Desktop fixes:

```text
[BASELINE_18MM] mesh_rev=1 bbox_y=46.000 svg_dim46=true svg_dim48=false pdf_dim46=true pdf_dim48=false dxf_dim46=true dxf_dim48=false
[BASELINE_BUG_1A] live_bbox_y=48.000 live_rev=2 cached_rev=1 svg_dim46=true svg_dim48=false pdf_dim46=true pdf_dim48=false dxf_dim46=true dxf_dim48=false shows_stale_badge=false
[BASELINE_BUG_1B] auto_update_3d=true live_rev=2 cached_rev=1 pre_row1_export_reads_stale_46=true
[BASELINE_BUG_1C] write_to_dir_is_err=true baseline_code_ignores_err_at=workspaces/drawing.rs:322,332,342
[BASELINE_BUG_2] same_doc_and_mesh_rev_guard_accepted=true live_cfg_title='DN110_NEU_RevB' live_cfg_rev='B' overwritten_out_title='DN110_Baseline_Title' overwritten_out_rev='A'
```

Additional baseline defects confirmed during line-by-line audit of `b0368d7`:
- **Bug 1D (`app.rs:666`):** `sync_pmi_from_part_to_drawing()` unconditionally set `self.workspaces.drawing.drawing_out = None`, erasing the deferred preview on parameter/Undo/Redo edits even when `auto_update_3d == false` and forcing automatic regeneration on return to Drawing.
- **Bug 1E (`workspaces/drawing.rs:684`):** Clicking `"Fertigungsfreigabe erteilen"` unconditionally overwrote `state.drawing_cfg.title = doc.name.clone()`, clobbering user-edited custom titles immediately before SHA-256 signoff.
- **Bug 1F (`workspaces/drawing.rs:1501-1515`):** Sheet drag/placement regeneration updated `state.drawing_out` without updating `state.last_mesh_revision`.

---

## 3. Vorher / Nachher Code-Line Architecture Summary

| Area | Vorher (`b0368d7`) | Nachher (Cycle 12) |
|---|---|---|
| **Async HLR Job Stamp (`worker.rs`)** | `worker.rs:193-197, 1001-1024`: `BackgroundResult::DrawingGeneration` carried only `{ doc_name, mesh_revision, output }`; `submit_drawing_generation` called `generate_drawing` without `job_generation`, `DrawingStateIdentity`, or live `tnp_registry`. | `worker.rs:195-201, 1006-1042`: `BackgroundResult::DrawingGeneration` carries `{ doc_name, mesh_revision, job_generation, captured_identity: DrawingStateIdentity, output }`; `submit_drawing_generation` stamps every async job with monotonic `job_generation`, captured composite `DrawingStateIdentity`, and live `Option<TnpRegistry>` via `generate_drawing_with_tnp`. |
| **Async HLR Race Guard (`app.rs`)** | `app.rs:8204-8215`: Accepted `BackgroundResult::DrawingGeneration` whenever `doc_name == self.ctrl.doc.name && mesh_revision == self.ctrl.mesh_revision`, letting a late Result A with stale title/rev/PMI/sheet overwrite newer State B. | `app.rs:147-150, 1105-1293, 8620-8635`: Monotonic `drawing_job_generation`, `in_flight_drawing_job`, and `last_drawing_identity_sha256` watermark bump generation & cancel superseded in-flight HLR jobs on ANY geometry/B-Rep/material/title/rev/sheet/PMI/BOM/approval/Undo/Redo/file-switch drift. `deliver_drawing_generation_result` (`app.rs:1223`) enforces 4 fail-closed gates (`job_generation`, `doc_name`/`mesh_revision`, `captured_identity == live_drawing_identity`, `evaluate_drawing_freshness.is_current`) with explicit discard banner & toast. |
| **Frame-Order Race & Deferred Stale UX (`workspaces/drawing.rs`)** | `workspaces/drawing.rs:122-123, 315-355, 727-742`: Checked only `last_mesh_revision != mesh_revision`, rendered `SVG`/`PDF`/`DXF` buttons reading stale `state.drawing_out` BEFORE `if need_regen` at `L732`, and showed zero stale indicator when `auto_update_3d == false`. | `workspaces/drawing.rs:23-39, 145-186, 188-475, 1875-1935`: Computes live `DrawingStateIdentity` & `evaluate_drawing_freshness` **before** Row 1 toolbar & export buttons. When `auto_update_3d == true`, regenerates synchronously before toolbar rendering (zero first-frame stale leak). When `auto_update_3d == false` and stale, keeps the cached preview visible with prominent red banner **`VERALTETER ENTWURF / STALE — NICHT EXPORTBEREIT`** listing exact `DrawingDriftCause`s, sheet-canvas watermark (`STALE_DRAFT_BANNER_TEXT`), **`Jetzt aktualisieren (HLR)`**, atomic **`Aktualisieren & Exportieren`** (`SVG`/`PDF`/`DXF`), and separate opt-in **`Veralteten Entwurf exportieren (Wasserzeichen)`**. |
| **Atomic Export & Error Handling (`workspaces/drawing.rs`, `app.rs`)** | `workspaces/drawing.rs:322, 332, 342`: `let _ = std::fs::write(&p, ...)` silently discarded all I/O errors and unconditionally reported `"SVG/PDF/DXF exportiert"`. | Zero `std::fs::write` calls remain in `workspaces/drawing.rs`. UI file-dialog handlers and headless tests share `HainbuchCadApp::export_drawing_to_path` (`app.rs:1306-1435`) -> `hainbuch_core::drawing::export_drawing_file_atomic`: blocks `CurrentOnly` fail-closed before touching disk when stale, supports atomic `auto_regen_if_stale`, supports opt-in watermarked `ExplicitStaleDraft`, surfaces real I/O errors in `status_toast` + inline red `Export-Fehler:` banner (`workspaces/drawing.rs:428-450`), and preserves existing files byte-identical on write failure. |
| **Deferred Preview Preservation & Title-Block Signoff (`app.rs`, `workspaces/drawing.rs`)** | `app.rs:666` wiped `drawing_out = None` on PMI/parameter/Undo sync; `workspaces/drawing.rs:684` clobbered custom `drawing_cfg.title` on approval; canvas title block omitted `Rev.`. | `app.rs:677-683` (`sync_pmi_from_part_to_drawing`) preserves deferred `drawing_out` while bumping `drawing_job_generation` & recomputing freshness; `workspaces/drawing.rs:1060-1114` guards empty title only and binds signoff via `approve_for_manufacturing_with_identity` / `approval_invalidation_reason_for_identity`; canvas title block renders `Rev. {}` and never masks stale sheets as approved. |

---

## 4. Measured & Independently Parsed SVG / PDF / DXF Artifacts (`--release`)

Captured from `p1_drawing_stale_auto_update_off_and_on_frame_race_and_atomic_export` in `--release` on a disposable copy of `PartDocument::sample_hainbuch_flange()` (`DN110 R1.0`) with custom title, part number, revision, PMI (`Datum A`, `FLAT 0.020`), and 3D-associative `BboxSpan(front, Y)` dimension:

| State | Format | Bytes | SHA-256 (`[..12]`) | Independently Parsed Content Verification |
|---|---|---:|---|---|
| **Baseline `Flansch_H = 18 mm`** (`46.0 mm`, Rev `A`) | **SVG** | `96,382` | `03981b30ed03` | `<text>` contains `(46.0) (REF)` & associative `46.00`; zero `(48.0) (REF)` |
| **Baseline `Flansch_H = 18 mm`** (`46.0 mm`, Rev `A`) | **PDF** | `121,612` | `e8ebf5eefcc9` | `(...) Tj` stream contains `(46.0) (REF)` & `46.00` |
| **Baseline `Flansch_H = 18 mm`** (`46.0 mm`, Rev `A`) | **DXF** | `278,778` | `c60080a644be` | `TEXT` group-1 values contain `(46.0) (REF)` & `46.00` |
| **Stale `Flansch_H = 20 mm` (`Auto-Update OFF`, `CurrentOnly`)** | **SVG / PDF / DXF** | `0` (blocked) | N/A | Fail-closed `Err(...)` BEFORE touching disk; `!new_file.exists()`; existing 43-byte sentinel files stayed **byte-identical** |
| **Stale `Flansch_H = 20 mm` (`ExplicitStaleDraft`)** | **SVG / PDF / DXF** | written | opt-in draft | All 3 parsed payloads contain `VERALTETER ENTWURF / STALE DRAFT` watermark (`receipt.is_stale_draft == true`) |
| **Updated `Flansch_H = 20 mm`** (`48.0 mm`, Rev `B`, `DN110_Spannflansch_20mm`, `HB-DN110-C12-R20`, `ID: 4183c7547f07`) | **SVG** | `96,414` | `9be924c662a6` | `<text>` parsed: `(48.0) (REF)`, `48.00`, zero `(46.0) (REF)` / `46.00`, `DN110_Spannflansch_20mm`, `Rev.: B`, `HB-DN110-C12-R20`, Datum `A`, `0.020`, `ID:4183c7547f07` + `BREP:`, zero `STALE DRAFT` |
| **Updated `Flansch_H = 20 mm`** (`48.0 mm`, Rev `B`, `ID: 4183c7547f07`) | **PDF** | `121,650` | `8b4e1c946c2e` | `%PDF-1.4` `(...) Tj` parsed: `(48.0) (REF)`, `48.00`, zero `(46.0) (REF)` / `46.00`, `DN110_Spannflansch_20mm`, `Rev: B`, `HB-DN110-C12-R20`, `0.020`, `ID:4183c7547f07` + `BREP:`, zero `STALE DRAFT` |
| **Updated `Flansch_H = 20 mm`** (`48.0 mm`, Rev `B`, `ID: 4183c7547f07`) | **DXF** | `278,858` | `eae507563862` | `$ACADVER` R12 `TEXT` parsed: `(48.0) (REF)`, `48.00`, zero `(46.0) (REF)` / `46.00`, `DN110_Spannflansch_20mm`, `Rev: B`, `HB-DN110-C12-R20`, Datum `A`, `0.020`, `ID:4183c7547f07` + `BREP:`, zero `STALE DRAFT` |
| **First-Frame `Flansch_H = 22 mm` (`Auto-Update ON`)** | **SVG** | fresh frame 1 | verified | First frame back on Drawing regenerated before toolbar export; parsed `<text>` contains `(50.0) (REF)` & `50.00`, zero `(48.0) (REF)` |
| **Write Failure Safety (dir target, missing parent, Unix `0o555` read-only dir)** | **SVG / PDF / DXF** | `0` (aborted) | N/A | Returned `Err(...)`, surfaced `Export-Fehler:` banner + `"fehlgeschlagen"` toast; existing target file in read-only dir remained **byte-identical** (`EXISTING_READONLY_DXF_SENTINEL_999`) |

---

## 5. Automated Verification & Static Gates

### 5.1 New Cycle 12 Headless Multi-Frame `egui` Desktop Tests (`crates/hainbuch-app/src/app.rs`)
1. `p1_drawing_stale_auto_update_off_and_on_frame_race_and_atomic_export` (`app.rs:12813`): **PASS** — Real egui click toggling `Auto-Update 3D` OFF/ON, real multi-frame egui parameter edits (`18 -> 20 -> 22 mm`), deferred `46 mm` stale banner + canvas watermark, fail-closed regular export blocking & sentinel preservation, explicit watermarked stale-draft opt-in, atomic Update-and-Export, manual `"Ableiten (HLR)"` click, independent SVG/PDF/DXF file parsing, first-frame Auto-Update ON safety, and directory/missing-parent/read-only write-error safety.
2. `p2_drawing_hlr_async_race_identity_and_generation_guard` (`app.rs:13333`): **PASS** — Rejects late HLR Result A with **identical `doc_name` and identical `mesh_revision`** after title/rev/sheet/PMI edits (both with old generation AND adversarially with current generation + stale `DrawingStateIdentity`), supersedes/cancels in-flight async HLR on `Flansch_H: 18 -> 20 mm` edit, rejects late result after file/template switch (`NewEmptyPart`), and accepts real `BackgroundWorker` HLR Result B with matching `job_generation` + `DrawingStateIdentity`.
3. `p3_drawing_signoff_undo_redo_save_reopen_lifecycle` (`app.rs:13541`): **PASS** — Verifies no-op frames (`0` Undo entries, `0` rebuilds), real egui `"Fertigungsfreigabe erteilen"` preserving custom title, immediate signoff invalidation on title/rev/PMI/`Flansch_H: 18 -> 20 mm` edits with visible red `UNGUELTIG:` label, `Undo` (`20 -> 18 mm`) restoring exact `18 mm` Rev A signoff validity, `Redo` (`18 -> 20 mm`) re-invalidating and re-approving Rev B, and cold `.hcproj` + `.hcad` Save & Reopen preserving drawing config, PMI, signoff state, and associative `48.0 mm` output.

### 5.2 Static Gates & `--release` Test Counts
- `rustfmt --edition 2021 --check` (`worker.rs`, `workspaces/drawing.rs`, `app.rs`): **PASS**
- Non-test `unwrap()`/`expect()`/`panic!()`/`todo!()`/`unimplemented!()`/`unreachable!()` audit across all 3 owned Rust files: **PASS (`0` non-test matches)**
- Strict Clippy (`cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`): **PASS (`0` warnings)**
- `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app -- drawing --nocapture`: **7 passed; 0 failed; 0 ignored** (`37.16s`)
- `OMP_NUM_THREADS=1 HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-app`: **182 passed; 0 failed; 0 ignored** (`287.03s`, `+3` new tests over Cycle 11's `179`)
- `cargo build --release -p hainbuch-app`: **PASS** (`target/release/hainbuch-cad`, `21M` Mach-O arm64 binary)

---

## 6. Honest Headless-vs-Native macOS Desktop Launch Check

- **Verified via Headless Multi-Frame `egui::Context::run` (`182/182` `--release`):** All interactive widget flows (`show_drawing_panel`, `show_parameters_panel`, checkbox clicks, multi-frame parameter typing, `"Ableiten (HLR)"`, `"Fertigungsfreigabe erteilen"`, banner/watermark/error rendering, `export_drawing_to_path`, `submit_async_drawing_hlr`, `deliver_drawing_generation_result`, `RibbonAction::Undo`/`Redo`/`LoadSampleFlange`/`NewEmptyPart`, `save_hcproj_to_path`, `save_hcad_to_path`, `open_part_or_project_path`) ran through the real production `HainbuchCadApp` state machine with direct assertions on painted egui text and parsed disk files.
- **Verified Natively on Compiled Release Binary (`target/release/hainbuch-cad`, `21M`):**
  - **Disposable Target:** `/tmp/hainbuch_cycle12_native_check/dn110_sample_copy.hcad` generated via `target/release/hainbuch-cli new --template sample_flange --name DN110_Cycle12_NativeCheck` (`10` features, `Flansch_H = 18`, `Verrundung_R = 1.0`; isolated `HAINBUCH_LIVE_SYNC_PATH`, zero MCP/AI connection).
  - **Observed Native Runtime (`pid = 53536`):**
    - Clean startup with zero crash, zero panic, and `0` bytes of error output (`alive = True`, `RSS = 157,440 KiB`, state `S+`).
    - Registered natively as a foreground macOS GUI app (`lsappinfo`: `"LSDisplayName"="hainbuch-cad"`, `"ApplicationType"="Foreground"`).
    - Confirmed live on-screen layer-0 Metal/wgpu window via sanctioned read-only `CGWindowListCopyWindowInfo` (`window #287`, `layer = 0`, `onscreen = 1`, bounds `1440×932` at `(239, 76)`).
    - Cleanly terminated via `SIGTERM` (`exit_code = -15`), `pgrep` confirmed `0` stray `hainbuch-cad` processes, and `/tmp/hainbuch_cycle12_native_check` was removed (`tmp_exists = False`).
- **Honest Boundary (Zero macOS TCC Bypasses):** `CGPreflightScreenCaptureAccess() == False`. No screenshot capture, OS mouse/keystroke injection, native `rfd` save-sheet clicking, or macOS TCC bypass was attempted; native checks verify binary launch, isolated file load, real Metal/wgpu window creation, and clean shutdown, while interactive multi-frame UI behavior is verified deterministically via headless `egui::Context::run`.
