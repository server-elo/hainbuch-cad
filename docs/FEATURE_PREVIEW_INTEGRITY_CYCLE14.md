# Cycle 14 Priority 3 — Async Feature Preview Integrity & Preview-vs-Commit Parity

> **Scope & Authority Notice:** Interactive 3D Ghost Previews in Hainbuch CAD are a visual and diagnostic aid for PropertyManager modeling workflows and are **NOT an authoritative manufacturing release artifact**. Only committed, deterministically rebuilt OpenCASCADE B-Rep solids verified through the engineering evidence and export release gates constitute production release artifacts.

---

## 1. Phase 1 — Baseline Reproduction on Untouched `190a6dc`

Before modifying any production code in `crates/hainbuch-app/src/commands/preview_worker.rs` or `crates/hainbuch-app/src/commands/feature_cmd.rs`, all three baseline preview race bugs on commit `190a6dcef3abec799bb51ff25fd7d8b49a0c8588` were reproduced concretely against the untouched `190a6dc` implementation:

### Root Causes Confirmed on `190a6dc`
1. **Harvest-before-dirty-check (`feature_cmd.rs:1905–1931`):** `PendingFeatureCmd::poll_or_dispatch_async_preview` called `worker.poll_result()` at lines `1916–1931` *before* inspecting `self.preview_dirty` (line `1943`) or verifying that the worker result matched the live document/feature state.
2. **Debounce generation gap (`feature_cmd.rs:1995–2008` + `preview_worker.rs:127–137`):** After a user mutated Input A (`Extrude 10 mm` or `Fillet R1`) to Input B (`Extrude 20 mm`, `Fillet R2`, or impossible `Fillet R999`), the 60 ms drag debounce returned early at line `2001`/`2004` without incrementing `worker.latest_gen`. Any late completion of Job A during the 60 ms window therefore satisfied `res.generation == cur_gen`, overwrote `self.preview_mesh` / `preview_error` / `preview_warning` with stale Ghost A, and bumped `self.preview_revision`.
3. **Unnoticed external document changes (`feature_cmd.rs:1943–1950`):** When the underlying `PartDocument` changed externally (Undo/Redo, global parameter edit, or file switch) without setting `cmd.preview_dirty = true`, `poll_or_dispatch_async_preview` exited early at `!self.preview_dirty`, leaving the previous document's Ghost mesh displayed as current indefinitely.

### Measured Baseline Output on Untouched `190a6dc`

Running a reproduction harness against untouched `190a6dc` production code produced:

```text
[BASELINE_BUG_1] Extrude 10->20 during debounce:
  preview_mesh_some=true, stale_y_max=Some(10.0) (expected None, NOT 10.0),
  rev_before=500000, rev_after=500001
[BASELINE_BUG_2] Fillet R1->R999 during debounce:
  preview_mesh_some=true, preview_error=None,
  rev_before=500000, rev_after=500001
[BASELINE_BUG_3] External doc switch without mark_dirty:
  busy=false, old_x_max=20.0, still_x_max=Some(20.0)
```

---

## 2. Phase 2 — Architecture & Implementation

### 2.1 Immutable `PreviewRequestIdentity` (`preview_worker.rs`)
Every preview request (`PreviewJobRequest`) and every worker result (`PreviewJobResult`) is now stamped with BOTH a monotonic `generation: u64` AND an immutable cryptographic `PreviewRequestIdentity`:

- `doc_name: String` — active `PartDocument.name`
- `doc_content_hash: String` — canonical SHA-256 via `hainbuch_core::evidence::ContentHash::from_json(doc)` (key-sorted canonical JSON with distinct `NaN`/`±Inf` tags covering feature tree, sketches, parameters, bindings, rollback bar, material, configurations, and TNP refs)
- `brep_solid_sha256: String` — cached FIPS 180-4 SHA-256 via `BrepSolid::canonical_brep_sha256()` (backed by `OnceLock` on `BrepSolid`, or `"NONE"` when absent)
- `tnp_fingerprint_sha256: String` — deterministic SHA-256 over `resolved_planes`, `doc.tnp_face_refs` / `doc.tnp_edge_refs`, optional live `TnpRegistry`, and a fast `RenderMesh` face/edge topology digest
- `feature_name: String` — pending feature name
- `feature_kind_sha256: String` — canonical SHA-256 of `(self.kind, self.edit_index, hole_pick_stage_tag)` covering operation, all numeric/boolean parameters, selected edges/faces/signatures, edit index, and 2-step hole placement stage
- `combined_sha256: String` — domain-separated SHA-256 (`"hainbuch-preview-request-identity-v1"`) over all six components

### 2.2 Pre-Debounce Generation Ownership & Fail-Closed Worker Mailbox (`preview_worker.rs`, `feature_cmd.rs`)
`PendingFeatureCmd` is the authoritative monotonic owner of `request_generation: u64` (starting at `1`), alongside `current_identity`, `mesh_identity`, `mesh_generation`, `dispatched_generation`, and explicit `preview_stale: bool`.

1. **Pre-debounce invalidation (`reconcile_live_identity_pre_debounce`):**
   - Runs at the very top of `poll_or_dispatch_async_preview_with_tnp_at` and `update_preview_if_needed_with_tnp_at` **before** harvesting any worker result and **before** the 60 ms debounce timer.
   - Any input edit (`mark_dirty()` or direct `cmd.preview_dirty = true`) OR any detected `PreviewRequestIdentity` mismatch (including external Undo/Redo, parameter edit, TNP change, or document switch) immediately:
     - Increments `request_generation`,
     - Updates `current_identity = Some(live_id)`,
     - Calls `worker.invalidate_before_generation(self.request_generation)` (cancelling/purging only jobs with `generation < min_valid_gen`, **never** cancelling or deleting any newer job with `generation >= min_valid_gen`),
     - Clears any displayed `preview_mesh` / error / warning / reports whose `(mesh_generation, mesh_identity)` no longer matches `(request_generation, live_id)`, and sets `preview_stale = true` + `preview_dirty = true`.
2. **Fail-closed harvesting (`worker.poll_result_for(self.request_generation, &live_id)`):**
   - Executed **only** when `!self.preview_dirty`.
   - Requires BOTH exact `res.generation == self.request_generation` AND exact `res.identity == live_id`.
   - Results with `res.generation < expected_gen` or mismatched `res.identity` (even at matching generation!) are discarded fail-closed and counted in `stale_discarded` (with `log::debug!` telemetry).
   - Results with `res.generation > expected_gen` are left intact in the mailbox so a newer job's result is never lost.
   - While `self.preview_dirty == true` (e.g., inside the 60 ms debounce), results are never installed; `worker.discard_stale_results(self.request_generation, Some(&live_id))` drains only older/mismatched arrivals fail-closed.
3. **Freshness & external invalidation API for `app.rs`:**
   - `is_preview_current(&self) -> bool`
   - `current_preview_mesh_if_fresh(&self) -> Option<&Arc<RenderMesh>>`
   - `current_ref_plane_frame_if_fresh(&self) -> Option<PlaneFrame>` (backed by `cached_ref_plane_frame`)
   - `preview_is_stale_or_computing(&self) -> bool`
   - `preview_status_summary(&self) -> &'static str` (explicitly prints `"3D-Vorschau aktuell (keine Fertigungsfreigabe)"` when fresh)
   - `mark_dirty(&mut self)`, `invalidate_for_external_change(&mut self)`, `cancel_preview(&mut self)`
   - `poll_or_dispatch_async_preview_with_tnp(...)` & `update_preview_if_needed_with_tnp(...)`

### 2.3 Deterministic Testability Hooks (Zero `thread::sleep` as Sole Proof)
- **Injectable clock:** `poll_or_dispatch_async_preview_with_tnp_at(..., now: Instant)` and `update_preview_if_needed_with_tnp_at(..., now: Instant)` allow exact sub-millisecond control of the 60 ms debounce window without sleeping.
- **Deterministic worker publish barrier (`#[cfg(test)] PreviewTestGateHandle`):** `AsyncPreviewWorker::install_publish_gate_for_test(target_gen)` pauses the worker thread via `Condvar` immediately after OCCT finishes evaluating `target_gen` and immediately before its publish/drop decision (`wait_until_arrived`, `release`, `wait_until_finished`).
- **Result injection & completion Condvar (`#[cfg(test)]`):** `inject_completed_result_for_test(...)` deterministically tests post-publish late arrivals and generation-collision/identity-mismatch attacks; `wait_until_generation_settled_for_test(...)` awaits real OCCT completion via `Condvar` without polling sleeps.

---

## 3. Vorher / Nachher Comparison

| Scenario | Vorher (`190a6dc`) | Nachher (Cycle 14 Priority 3) |
|---|---|---|
| `Extrude 10 mm -> 20 mm`, Job A finishes during 60 ms debounce | Stale 10 mm Ghost A installed (`y_max = 10.0`), `preview_revision` bumped `500000 -> 500001` | Job A rejected fail-closed before & during debounce; `preview_mesh = None`, `is_preview_current() = false`, `preview_revision` unchanged until 20 mm Job B completes (`16,000 mm³`) |
| Valid `Fillet R1 -> R2` during 60 ms debounce | Late R1 ghost could overwrite pending R2 and bump `preview_revision` | R1 dropped fail-closed; newer R2 job preserved intact and finalized (`is_preview_current() = true`) |
| Valid `Fillet R1 -> invalid R999` during 60 ms debounce | Stale valid R1 ghost installed (`preview_error = None`), `preview_revision` bumped `500000 -> 500001` | Stale R1 mesh & warning rejected fail-closed; R999 surfaces real OCCT `preview_error`, `preview_mesh = None`, `preview_revision` unchanged |
| Late Result A after `cancel_preview()` | Stale result could survive if `latest_gen` race occurred | `cancel_preview()` bumps `request_generation`, cancels worker `< gen`, clears stale output; late A rejected fail-closed |
| External doc switch / Undo / Redo without `mark_dirty()` | `!self.preview_dirty` returned `false`; stale `40 mm` ghost remained indefinitely | Live `PreviewRequestIdentity` detects `doc_name` / `doc_content_hash` / `brep_solid_sha256` / `tnp_fingerprint_sha256` change immediately, clears old ghost, rejects late old-doc results, and rebuilds |
| Matching generation with mismatched `PreviewRequestIdentity` | Generation-only check (`res.generation == cur_gen`) accepted mismatched payloads | `poll_result_for(gen, &live_id)` rejects identity mismatch fail-closed (independent of generation, including `edit_index`) |
| Real OCCT Preview vs Commit Parity (`Extrude`, `ExtrudeCut`, `Fillet`, `Chamfer`) | Preview discarded `MassProperties`, `canonical_brep_sha256`, and `TnpRegistry` | Proven bit-identical `canonical_brep_sha256`, `< 1e-4 mm³` analytical volume parity, `< 1e-4 mm` bbox parity, identical Face IDs, and identical `TnpRegistry` bindings |
| Impossible `Fillet R999` preview & commit rollback | Atomic commit rollback existed; preview could still leak prior valid ghost during debounce | Preview shows clean OCCT error (`preview_mesh = None`); failed commit rolls back atomically with 0 mutation to `doc`, Undo/Redo stacks, active `BrepSolid`, `mesh_revision`, or `TnpRegistry` |

---

## 4. Verification Results

All static gates and `--release` tests were executed locally on macOS ARM64 against the live OpenCASCADE B-Rep kernel on branch `fix/v19-20-manual-sketch-feature-integrity` (based on `190a6dcef3abec799bb51ff25fd7d8b49a0c8588`):

### Static Quality Gates
- **`rustfmt --edition 2021 --check`** on `preview_worker.rs` and `feature_cmd.rs`: **PASS** (0 diffs).
- **Strict Clippy** (`cargo clippy -p hainbuch-app --all-targets -- -D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`): **PASS (`0` warnings)**.
- **Zero-Panic Non-Test Audit** (`unwrap(`/`expect(`/`panic!(`/`todo!(`/`unimplemented!(`/`unreachable!(` across non-test code in `preview_worker.rs` and `feature_cmd.rs`): **PASS (`0` non-test hits)**.

### `--release` Test Suite (`commands::preview_worker::tests` + `commands::feature_cmd::tests`)
Command:
```bash
cargo test --release -p hainbuch-app -- commands::preview_worker::tests commands::feature_cmd::tests
```
Result: **`23 passed; 0 failed; 0 ignored`** (`15.69s` test execution):

- **`commands::preview_worker::tests` (`5/5` passed):**
  - `async_preview_worker_coalesces_100_rapid_edits_and_cancels_cleanly` — PASS
  - `cancellable_rebuild_aborts_early_and_preserves_cache_integrity` — PASS
  - `async_preview_worker_drop_while_busy_joins_thread_cleanly` — PASS
  - `worker_pre_debounce_invalidation_rejects_gated_job_a_without_losing_newer_job_b` *(new deterministic Condvar publish-barrier test)* — PASS
  - `worker_rejects_matching_generation_with_mismatched_identity_fail_closed` *(new generation-collision/identity-mismatch test)* — PASS
- **`commands::feature_cmd::tests` (`18/18` passed, incl. `5` new Priority 3 tests + all `13` existing tests):**
  - `deterministic_debounce_race_extrude_10_to_20_rejects_stale_ghost_a_without_sleep` *(new deterministic Condvar barrier + injectable clock test)* — PASS
  - `deterministic_debounce_race_fillet_r1_to_r2_and_invalid_r999_preserves_newer_job` *(new deterministic Condvar barrier + injectable clock test covering valid R1->R2 and valid R1->impossible R999)* — PASS
  - `late_result_rejected_after_cancel_doc_switch_undo_redo_and_identity_mismatch` *(new deterministic cancel, external doc switch, DocumentController Undo/Redo, `edit_index`, and matching-generation identity-mismatch test)* — PASS
  - `preview_vs_commit_real_occt_parity_extrude_cut_fillet_chamfer_and_impossible_fillet_rollback` *(new real OCCT B-Rep parity test proving identical `canonical_brep_sha256`, `< 1e-4 mm³` analytical volume parity, `< 1e-4 mm` bbox parity, identical Face IDs, and identical `TnpRegistry` bindings for Extrude `8,000 mm³`, ExtrudeCut `7,214.602 mm³`, Fillet `R2`, and Chamfer `1.5 mm`, plus atomic rollback of impossible Fillet `R999` leaving doc/Undo/Redo/solid 100% unchanged)* — PASS
  - `sync_update_preview_if_needed_at_tracks_identity_and_pre_debounce_staleness` *(new injectable-clock sync-path consistency test)* — PASS
  - All `13` pre-existing `feature_cmd::tests` (direct editing, 3D sketches, V5/V8.1 surfacing, 2-step HoleWizard on cardinal/45°-chamfer/250 m/750 m, instant RefPlane, rollback-bar parity, atomic failed-commit rollback) — **13/13 PASS**

---

## 5. Honest Limits & Non-Goals

1. **Tessellation Deflection vs Analytical B-Rep:** Interactive 3D preview tessellates at `0.28 mm` linear deflection for 60 FPS responsiveness, whereas `DocumentController::commit` tessellates using `ctrl.mesh_quality_preset.deflection_mm()` (default `0.15 mm` Standard). Triangle counts therefore differ intentionally between preview and high-detail commit meshes, while the underlying OCCT B-Rep solid (`canonical_brep_sha256`, analytical `MassProperties`, Face IDs, and `TnpRegistry`) is identical.
2. **Not a Manufacturing Release:** Ghost previews exist strictly for interactive modeling feedback (`"3D-Vorschau aktuell (keine Fertigungsfreigabe)"`). Manufacturing/CAM/drawing/FEM releases always operate solely on committed, rebuilt `PartDocument` B-Rep artifacts.
3. **Cooperative OCCT Cancellation Granularity:** OpenCASCADE native operations abort cooperatively at feature boundaries and `Message_ProgressIndicator` checkpoints; if a single C++ kernel call completes after cancellation or an edit, the generation floor and `PreviewRequestIdentity` checks guarantee the superseded result is discarded fail-closed without ever touching UI state.
4. **Owned Scope:** Only `crates/hainbuch-app/src/commands/preview_worker.rs`, `crates/hainbuch-app/src/commands/feature_cmd.rs`, and `docs/FEATURE_PREVIEW_INTEGRITY_CYCLE14.md` were edited for Priority 3. App-level viewport rendering and Undo/Redo/file-switch wiring in `crates/hainbuch-app/src/app.rs` is integrated separately by `@manual-cad-integrator`.
