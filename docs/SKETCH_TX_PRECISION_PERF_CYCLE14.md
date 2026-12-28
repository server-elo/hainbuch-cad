# Cycle 14 — Sketch Transactions, Manual Precision & Idle-Solve Elimination (`Priorities 1 & 2`)

- **Branch:** `fix/v19-20-manual-sketch-feature-integrity`
- **Base Commit:** `190a6dcef3abec799bb51ff25fd7d8b49a0c8588`
- **Host / Environment:** Apple M1 Max (10 cores), macOS 26.4, `--release` (`opt-level=3`, ThinLTO)
- **Owned Files:**
  - `crates/hainbuch-sketch/src/lib.rs`
  - `crates/hainbuch-app/src/ui/i18n.rs`
  - `crates/hainbuch-app/src/commands/sketch_cmd.rs`
  - `crates/hainbuch-app/src/workspaces/sketch_2d.rs`
  - `docs/SKETCH_TX_PRECISION_PERF_CYCLE14.md`

---

## 1. Phase 1 — Concrete Baseline Reproduction (Untouched `190a6dc`)

Before editing any production line, all four baseline defects were reproduced on untouched `190a6dc`:

| # | Location (`190a6dc`) | Concrete Baseline Defect Reproduced |
|---|---|---|
| **B1** | `sketch_2d.rs:739–816`, `L1903–1915` | Multi-frame dragging of `D#5=` pushed **4 separate Undo snapshots** (`multi_frame_dim_drag_undo_count=4`) for a single drag gesture. Furthermore, non-branch-flip solver errors (`Inconsistent`/`NotConverged`) fell through `Err(_) => { sk.solve(); true }` (`L807–810`), leaving the live `Sketch2D` mutated in an inconsistent state and pushing an Undo snapshot. |
| **B2** | `sketch_cmd.rs:946–972` | `apply_dim_prompt` rejected valid micro-dimension `0.02 mm` silently (`if p.value_mm <= 0.05 { return false; }`, zero user feedback), allowed `f64::NAN` to slip past `<= 0.05` (inserting a `NaN` constraint into `sk`, pushing Undo, and returning `true`), and blindly added a contradictory `60.0 mm` second driving dimension on an already `40.0 mm`-constrained edge (mutating `sk` to `SolveStatus::Inconsistent`, pushing Undo, and returning `true`). |
| **B3** | `sketch_2d.rs:711, 757, 778`; `hainbuch-sketch/src/lib.rs:539, 582, 613` | Smart Dimension (`drag_length_mm`) and active distance widgets silently clamped inputs to `0.1..=2000.0 mm`; diameter widgets silently clamped to `0.2..=2000.0 mm`; `SmartDimension` click creation rounded initial values via `(len * 100.0).round() / 100.0`; `Sketch2D::add_circle` silently inflated `r = 0.01 mm` (`Ø0.02 mm`) to `r = 0.05 mm` (`Ø0.10 mm`). |
| **B4** | `sketch_2d.rs:158` & `L1007` | Every idle frame called `sk.solve()` **twice** (`2 solves/frame`), plus linear `O(N)` `point_coords()`/`line_endpoints()` lookups inside `O(N)` entity/constraint paint loops (`O(N²)` per frame), plus unpaginated layout of hundreds of `DragValue` widgets (`1,000`-entity idle `p50 = 11.044 ms`, `p95 = 11.297 ms`). |

---

## 2. Phase 2 — Vorher / Nachher Engineering Changes

### 2.1 Coalesced 1-Transaction = 1-Undo/Redo & Transactional Solver Semantics
*(Inspired by SolidWorks SketchXpert's conflict/redundancy/reference UX strictly as a design reference — no superiority claims.)*

| Capability | Vorher (`190a6dc`) | Nachher (Cycle 14) |
|---|---|---|
| **Multi-frame Dimension Text Edit (`D#id`, `Ø#id`)** | `DragValue` silently clamped typed values and swallowed parse errors; no explicit transaction boundary. | Clicking a dimension chip opens an isolated inline `TextEdit` (`ActiveDimEdit` with `pre_snapshot`, `ui.push_id(("sketch_dim_item", cid))`). Mid-typing performs **0** mutations, **0** solves, **0** Undo pushes. `Enter` / `Blur` commits **exactly 1** Undo snapshot; `Escape` restores exact `pre_snapshot` with **0** Undo; unchanged text/value (`<= 1e-12 mm`) is a **No-op (0 Undo, 0 solves)**. |
| **Multi-frame Dimension Drag (`D#id`, `Ø#id`)** | Pushed **1 Undo per changed frame** (`4` frames -> `4` Undo snapshots). | Captures **1** `pre_snapshot` on `drag_started`, previews live via transactional `solve_with_policy` (`push_undo = false`), commits **exactly 1** coalesced Undo snapshot on `drag_stopped` only if `state_fingerprint()` changed, and rolls back cleanly on `Escape` (**0** Undo). |
| **Canvas Entity Drag (`SelectDrag`)** | Pushed Undo on frame 1 of drag; `Escape` left `sk` mutated and Undo polluted; dragging a `FullyDefined` point still pushed Undo. | Captures `drag_pre_snapshot` on `drag_started`, evaluates drag steps transactionally via `solve_with_policy` (1 solve/frame, updating solve cache), restores `drag_pre_snapshot` on `Escape` (**0** Undo), and commits **1** Undo on `drag_stopped` ONLY when `state_fingerprint()` actually changed (dragging a `FullyDefined` point = **0** Undo). |
| **Contradictory Constraint / Dimension Edit** | `apply_dim_prompt` & `sketch_2d.rs:807` left live `sk` mutated in `Inconsistent` state and pushed Undo. | Always evaluates on a clone via `solve_with_policy(self.branch_policy)`. Contradictions (`Inconsistent`, `NotConverged`, residual `> 1e-6`, conflicts) and branch inversions under `BranchPolicy::Preserve` **roll back fail-closed** (live `sk` untouched, **0** Undo pushed), extracting conflicting constraint IDs via `analyze_conflicts()` and surfacing them prominently in `SketchEditorState::last_feedback` & UI banners. |
| **Consistent Redundant Dimension & Driven Reference (`Referenzmass`)** | Conflated with red error badges; no non-driving reference dimension support. | Added backwards-compatible `driven_constraints: Vec<ConstraintId>` (`#[serde(default, skip_serializing_if = "Vec::is_empty")]`) to `Sketch2D`. Consistent `OverDefined` (`max_residual <= 1e-6`, `conflicting_constraints.is_empty()`) is explicitly distinguished in Amber (`Konsistent ueberbestimmt (redundant, kein Widerspruch)`) with 1-click **`#id -> Referenzmass`** conversion and a `Referenzmass` checkbox in Smart Dimension. Driven dimensions are excluded from solver equations, displayed as `(40.000 mm)` / `[REF]`, auto-synchronized from solved geometry on every `solve()`, and **no constraint is ever silently deleted**. |
| **Under-Defined & Loaded Invalid Sketches** | Loaded invalid sketches re-ran `analyze_conflicts()` + `suggest_repairs()` every idle frame. | `UnderDefined` sketches remain 100% allowed and editable. Loaded invalid sketches preserve all constraints without silent deletion, display `Widerspruechlich!` + MUS conflict IDs from the cached analysis, and support constraint delete + Undo restore cleanly. |

### 2.2 Manual UI Precision, Unit Round-Trip & Strict Validation

- **Verified Numerical Bounds (`crates/hainbuch-sketch/src/lib.rs`):**
  - `MIN_SKETCH_DIM_MM = 1e-3` (`0.001 mm` = `1 µm`, providing a `10×` safety margin above OCCT `Precision::Confusion() = 1e-4 mm` and matching `extract_profiles()` coincidence scale).
  - `MIN_SKETCH_RADIUS_MM = 5e-4` (`0.0005 mm`, corresponding to `Ø0.001 mm`, `5×` above OCCT confusion tolerance).
  - `MAX_SKETCH_DIM_MM = 1_000_000.0` (`1 km`, preventing IEEE-754 coordinate blowups).
  - Relaxed silent entity creation clamps in `add_circle` (`0.05 -> 5e-4`), `add_rectangle` (`0.1 -> 1e-3`), `add_slot` (`0.2 -> 1e-3`), and `add_arc_3pt` (`0.05..=50_000 -> 5e-4..=1_000_000`).
- **End-to-End `f64` & Bilingual Strict Parsing (`crates/hainbuch-app/src/ui/i18n.rs`):**
  - Default manual sketch display precision aligned to **`0.001 mm`** (`3` decimals in `MMGS` / `4` decimals in `IPS`, adjustable `1..=6` in the sketch toolbar via `dim_decimals_mm`), while `format_sketch_edit_value` preserves full sub-micron `f64` precision on edit.
  - Added `parse_positive_length_strict_mm` + `validate_positive_length_mm` + `LengthParseError` (bilingual DE/EN messages) supporting `"mm"`, `"um"`/`"µm"`, `"cm"`, `"m"`, `"in"`, `'"'`, and imperial fractions with exact `25.4 mm/in` `f64` round-trip.
  - Strictly rejects `""`, `"NaN"`, `±"Inf"`, overflow (`"1e400"`), `<= 0`, `< MIN_SKETCH_DIM_MM`, `> MAX_SKETCH_DIM_MM`, syntax garbage, and wrong/missing entity targets (`Sketch2D::validate_constraint_targets`) with explicit error banners — **never silently drops, never silently clamps, never pushes Undo**.

### 2.3 Idle Double-`solve()` Elimination & 100/1,000-Entity Performance

- Added zero-allocation deterministic 128-bit `Sketch2D::state_fingerprint(&self) -> u128` covering every entity coordinate/flag, constraint value/ID, `driven_constraints`, and ID allocator state.
- Added fingerprint-and-`branch_policy`-keyed `CachedSolveEntry` (`SolveReport` + lazy `ConflictAnalysis` + lazy `Vec<SketchRepairSuggestion>`) on `SketchEditorState` via `cached_or_solve` and `update_solve_cache`:
  - Eliminated BOTH idle `sk.solve()` calls (`sketch_2d.rs:158` and `L1007`) -> **0 `sk.solve()` calls/frame** and **0 `sk.clone()`s/frame** when idle.
  - Mutated/drag frames run **exact 1 `sk.solve()`/frame** (down from 2–3 in baseline) and immediately populate the cache for the paint pass; external mutations, Undo/Redo, document reload, or `branch_policy` toggles invalidate automatically via fingerprint mismatch.
- Replaced `O(N²)` `sk.point_coords()` / `sk.line_endpoints()` linear scans during entity & constraint badge rendering with per-frame `O(N)` `HashMap`/`HashSet` indexing.
- Added compact dimension-bar prioritization/pagination (`<= 24` dimensions shown directly, always prioritizing actively edited, conflicting, and redundant dimensions, with 1-click `+ N weitere` expand) so 1,000-entity sketches remain sub-millisecond while idle.

---

## 3. Measured Performance (Before vs After, `--release`, Apple M1 Max)

Deterministic benchmark (`workspaces::sketch_2d::tests::cycle14_perf_idle_zero_solve_and_drag_100_1000_entities`) using identical 100-entity (`80` constraints) and 1,000-entity (`840` constraints, incl. three 50-segment coupled chains exercising sparse QR/LDLT) sketches across **120 idle frames** and **30 interactive drag frames**:

| Benchmark Case | Baseline (`190a6dc`) Solves/Frame | Baseline `p50` / `p95` (ms) | Cycle 14 After Solves/Frame | Cycle 14 Run 1 `p50` / `p95` (ms) | Cycle 14 Run 2 (Quiet) `p50` / `p95` (ms) | Speedup (`p50`) |
|---|---:|---:|---:|---:|---:|---:|
| **100 entities (`80` constraints) — 120 Idle** | `2` (`240` total) | `0.332` / `0.380` | **`0`** (`0` total) | `0.113` / `0.122` | `0.120` / `0.129` | **2.8–2.9× faster** |
| **100 entities (`80` constraints) — 30 Drag** | `2` (`60` total) | `0.329` / `0.422` | **`1`** (`30` total) | `0.218` / `0.243` | `0.233` / `0.316` | **1.4–1.5× faster** |
| **1,000 entities (`840` constraints) — 120 Idle** | `2` (`240` total) | `11.044` / `11.297` | **`0`** (`0` total) | `0.462` / `0.491` | `0.481` / `0.545` | **23.0–23.9× faster** |
| **1,000 entities (`840` constraints) — 30 Drag** | `2` (`60` total) | `11.154` / `11.338` | **`1`** (`30` total) | `5.006` / `5.115` | `5.425` / `5.606` | **2.1–2.2× faster** |

---

## 4. Verification Summary

- **`rustfmt --check`** on all 4 modified Rust files: **PASS (0 diffs)**
- **Zero-Panic Policy audit** across non-test code of all 4 modified Rust files: **PASS (0 non-test `unwrap`/`expect`/`panic!`/`todo!`/`unimplemented!`/`unreachable!` hits)**
- **Strict Clippy** (`-D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`):
  - `cargo clippy -p hainbuch-sketch --tests`: **PASS (0 warnings)**
  - `cargo clippy -p hainbuch-app --tests`: **PASS (0 warnings)**
  - `cargo clippy -p hainbuch-app --bin hainbuch-cad`: **PASS (0 warnings)**
- **Release Tests:**
  - `cargo test --release -p hainbuch-sketch`: **PASS (`66` unit + `3` property + `3` proptest = `72 passed; 0 failed`)**
  - `cargo test --release -p hainbuch-app -- sketch_2d sketch_cmd i18n --test-threads=1`: **PASS (`25 passed; 0 failed`)**, covering:
    - Multi-frame `egui::Context::run` text editing (`40 -> 50 mm` = 1 Undo/Redo), multi-frame horizontal drag (5 frames = 1 Undo), `Escape` rollback (0 Undo), No-op Enter & Blur (0 Undo), and `egui` per-constraint widget ID isolation.
    - Real UI text input of `0.02 mm` width, `0.025 mm` (`5 µm` step), `Ø0.02 mm` circle diameter, `mm`/`in` (`1.5 in <-> 38.1 mm`) round-trip, and explicit rejection of `"NaN"`, `"Inf"`, `"-5"`, `"0"`, `"0.0001"`, `"2000000"`, wrong-kind entity targets, and missing entity IDs with visible error banners and 0 Undo.
    - Contradictory second driving dimension (`60 mm` on `40 mm` edge -> fail-closed rollback + conflict IDs, 0 Undo) vs consistent redundant dimension (`40 mm` -> Amber `OverDefined` + 1-click `#7 -> Referenzmass` -> `FullyDefined` `[REF]`), loaded invalid sketch MUS display without silent deletion, canvas drag coalescing + `Escape` rollback, constraint delete + Undo restore, and triangle branch-flip rollback under `BranchPolicy::Preserve`.

---

## 5. Honest Scope & Limits

- **No global solver tolerance relaxation:** Solver convergence tolerance remains `1e-6 mm`, closed-loop endpoint merge tolerance in `Sketch2D::extract_profiles()` remains `COINCIDENT_TOL_MM = 1e-3 mm` (`1 µm`), and minimum closed polygon signed area remains `1e-6 mm²`. Accordingly, `0.02 mm` and `0.005 mm` (`5 µm`) dimensions solve accurately and extract valid profiles, while closed multi-line loops with edge lengths `<= 1e-3 mm` or area `<= 1e-6 mm²` remain guarded against geometric degeneracy.
- **Headless UI tests vs native window compositor:** Multi-frame UI tests execute the real `ui_sketch_canvas` widget, input, focus, keyboard, and painting pipeline inside `egui::Context::run`, which deterministically proves widget state/transaction logic and CPU frame time, but does not measure macOS Metal/wgpu GPU rasterization or window compositor latency.
- **Design reference framing:** SolidWorks SketchXpert and driven/reference dimension workflows are referenced purely as UX and transactional architecture inspiration; no competitive superiority claims are made.
