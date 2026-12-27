# Cycle 10 Large Assembly Constraint / Undo / Redo Stress Audit (`v19.16`)

> **Branch:** `fix/v19-16-assembly-step-reference` (Pinned Baseline `eb0a6301a6834b7ea1db4ae2cb862e986fd0ee8e`)
> **New Core Stress Suite:** `crates/hainbuch-core/tests/assembly_constraint_undo_stress_lab.rs` (`6` tests, `12.66 s` in `--release --test-threads=1`)
> **New Desktop Workspace Probe:** `crates/hainbuch-app/src/workspaces/assembly.rs` (`probe_4_*` & `probe_4b_*`, `2` tests, `17.31 s` in `--release --test-threads=1`)
> **Combined 5-Probe + `N = 256` Telemetry Runtime (`--release --test-threads=1`):** **`29.97 s`** (inside `< 25–35 s` budget)
> **Modified Source Files:** `crates/hainbuch-core/src/assembly.rs` (2 surgical fixes), `crates/hainbuch-core/src/assembly_tests.rs` (algebraic Givens cancellation unit test), `crates/hainbuch-app/src/workspaces/assembly.rs` (structurally shared `CompactAssemblySnapshot` undo/redo)

---

## 1. Scope & Differentiation from Existing Coverage

Following `docs/KERNEL_ADVERSARIAL_AUDIT_CYCLE9.md` §6, this audit deliberately does **not** repeat static single-solve sparse scaling or static 2,000-instance BVH picking (`assembly_bvh_lab.rs`), and makes zero unmeasured speed or commercial CAD superiority claims. Instead, all measurements run deterministically on identical hardware and `--release` profile across multi-step **stateful** edit, Undo/Redo, branch-truncation, reparenting, visibility solve-skip, BVH sync, OS RSS (`cache_stats().process_rss_bytes`), and `.hcasm`/`.hcproj` Save/Reopen workflows crossing every internal threshold:

- `n_vars = 24` (dense vs. RCM Sparse `LDL^T` normal equations)
- `n_vars = 120` (dense Gauss-Jordan vs. column-pivoted `SparseGivensQr`)
- `rem = 64` (exact per-component nullspace basis vs. `ComponentDofStatus::Unverified` detection)
- `MAX_UNDO = 64` (`AssemblyWorkspaceState` ring eviction, `doc_generation` vs. `hidden_version` solve-skipping, `AssemblyBvh` sync & `< 1 µm` ray-pick parity)

---

## 2. Baseline (`eb0a630`) vs. Candidate Measured Matrix (`--release --test-threads=1`)

All Baseline numbers were executed on untouched `eb0a630` before any non-test production code edits.

| Probe | Scale & Solver Regime | Baseline (`eb0a630`) Measured Outcome | Candidate Measured Outcome | Key Metric Delta |
|---|---|---|---|---|
| **Probe 1 (`N = 32`)** Serial & branched mixed-mate chain (`Rigid`/`Revolute`/`Slider`/`Coincident`/`Concentric`/`Distance`/`Angle`/`Perpendicular`) | `n_vars = 186 > 120`, `used_sparse_ldlt = true`, `used_sparse_qr = true`, `rem <= 64`, 20 edits + 20 Undo + branch@10 + Undo->0 + Redo->tip | **PASS** (`0.66 s`) — `max_lin = 4.37e-9 mm`, `max_ang = 1.71e-9 deg`, Undo/Redo pose drift `(0.00e0 mm, 0.00e0 deg)`, RSS `31.4 MiB` (`+13.3 MiB`) | **PASS** (`0.66 s`) — `max_lin = 4.37e-9 mm`, `max_ang = 1.71e-9 deg`, Undo/Redo pose drift `(0.00e0 mm, 0.00e0 deg)`, RSS `31.5 MiB` (`+13.4 MiB`) | Bit-identical Undo/Redo + exact `redo_stack` branch truncation verified |
| **Probe 1 (`N = 96`)** Serial & branched mixed-mate chain | `n_vars = 570 > 120`, `used_sparse_ldlt = true`, `used_sparse_qr = true`, `rem <= 64`, 20 edits + 20 Undo + branch@10 + Undo->0 + Redo->tip | **PASS** (`2.68 s`) — `max_lin = 4.64e-9 mm`, `max_ang = 5.68e-10 deg`, Undo/Redo pose drift `(0.00e0 mm, 0.00e0 deg)`, RSS `39.0 MiB` (`+7.6 MiB`) | **PASS** (`2.36 s`) — `max_lin = 4.64e-9 mm`, `max_ang = 5.68e-10 deg`, Undo/Redo pose drift `(0.00e0 mm, 0.00e0 deg)`, RSS `38.9 MiB` (`+7.4 MiB`) | Bit-identical Undo/Redo across 96 coupled components |
| **Probe 2 (`N = 36` & `N = 72`)** Closed-loop rings + diagonal cross-brace + loop closure + duplicate + conflict | `n_vars = 210` & `426`, `Fully -> Over(partial) -> Over(dup+close) -> Inconsistent -> Undo -> Redo`, forward vs. reversed mate permutation | **PASS** (`0.14 s` / `0.24 s`) — `partial = 10 / 19`, `red_eqs = 218 / 434`, `rank + rem == n_vars`, Undo/Redo drift `0.00e0`, `perm_invariant = true` | **PASS** (`0.14 s` / `0.23 s`) — `partial = 10 / 19`, `red_eqs = 218 / 434`, `rank + rem == n_vars`, Undo/Redo drift `0.00e0`, `perm_invariant = true` | Zero lingering conflict drift; 100% permutation invariant before & after Undo/Redo |
| **Probe 3A (`N = 25`)** Large-nullspace `Unverified` boundary (`rem: 72 -> 66 -> 60 -> 0` + Undo/Redo) | `n_vars = 144 > 120`, `used_sparse_qr = true`, locked subset (`Comp 1`, `Comp 2`) inside `rem = 66 > 64` single cluster | **FAIL (`Bug #1`)** — At `rem = 66`: `comp1 = Some(Unverified)`, `comp2 = Some(Unverified)` (false `Unverified` on locked subset grounded to fixed `Comp 0`) | **PASS** (`0.06 s`) — `rem = 72` (all 24 `Unverified`) -> `rem = 66` (`Comp 1, 2 = FullyConstrained`, `Comp 3..24 = Unverified`) -> `rem = 60` (`0` `Unverified`, exact `UnderConstrained(3)`) -> `rem = 0` + Undo/Redo | Fixed false `Unverified` on locked subsets inside `rem > 64` clusters |
| **Probe 3B (`N = 26`)** Adversarial tilted coupling inserted before grounding `Rigid` | `n_vars = 150 > 120`, `rem = 74 > 64`, `TiltedDist([1,1,0])` inserted before `GroundRigid(Comp 0, Comp 1)` | **FAIL (`Bug #1`)** — `comp1_status = Some(Unverified)` despite `Comp 1` being `Rigid`-bolted to fixed `Comp 0` with `0.0` residual | **PASS** (`0.00 s`) — `comp1_status = Some(FullyConstrained)`, `comp2..25 = Some(Unverified)` | Exact algebraic Givens fill-in cancellation verified |
| **Probe 4 (`N = 48 + 2 SubAssemblies`)** Real OCCT `AssemblyWorkspaceState` 72 mixed mutations + 64 Undos + 64 Redos | 4 unique OCCT parts × 12 instances + 2 nested `SubAssembly` containers, `MAX_UNDO = 64`, visibility solve-skip, reparent Undo/Redo, BVH `< 1 µm` picking | **PASS** (`16.54 s`: `5.78s + 5.34s + 5.33s`) — `evicted = 8`, `vis_solve_skips = (12, 10, 10)`, `max_bvh_pick_err = 0.00e0 mm`, **`rss_72_delta = +13.3 MiB`**, `rss_end = 50.1 MiB` | **PASS** (`16.59 s`: `5.87s + 5.25s + 5.38s`) — `evicted = 8`, `interned = 4`, `vis_solve_skips = (12, 10, 10)`, `max_bvh_pick_err = 0.00e0 mm`, **`rss_72_delta = +5.6 MiB`**, `rss_end = 43.4 MiB` | **`2.4×` lower** 72-mutation workspace RSS delta; `0.00e0 mm` BVH pick parity |
| **Probe 4B (`N = 256 × 64`)** Workspace Snapshot RSS Scaling (`vis_only` & `pose_edits`) | 4 unique multi-feature OCCT parts × 64 instances (`256` components), `64` pure visibility snapshots + `64` pose snapshots + 64 Undo/Redo hash check | **MEMORY DEFECT (`Defect #2`)** — `vis_only`: **`+77.8 MiB`** (`27.7 ms`, RSS `128.8 MiB`); `pose_edits`: **`+83.3 MiB`** (`15.9 ms`, RSS `212.1 MiB`) | **PASS** — `vis_only`: **`+0.0 MiB`** (`3.4 ms`, `interned = 3`, RSS `45.2 MiB`); `pose_edits`: **`+1.3 MiB`** (`216.2 ms`, `interned = 3`, RSS `54.5 MiB`); 64 Undo/Redo bit-identical `ContentHash` | **`+77.8 MiB -> +0.0 MiB`** (`vis_only`, `8.1×` faster); **`+83.3 MiB -> +1.3 MiB`** (`64×` lower `pose_edits` RSS); `-157.6 MiB` peak RSS saved |
| **Core `N = 256 × 64` Telemetry** `CompactAssemblySnapshot` vs. raw `AssemblyDocument::clone()` | `single_doc_json = 472.3 KiB`, 4 unique parts × 64 instances, 64 snapshots | Raw `AssemblyDocument::clone()`: **`+62.9 MiB`** (`12.8 ms`) | `CompactSnapshot (interned = 4)`: **`+0.9 MiB`** (`172.2 ms`) vs. RawClone: `+62.6 MiB` (`11.8 ms`); weak pool releases to `0` on drop | **`70×` lower** memory growth for structurally shared snapshots |
| **Probe 5** `.hcasm` & `.hcproj` mid-edit Save/Reopen + post-reopen edit | Probe 2 `N = 36` over-constrained ring (`Over -> Fully` post-edit) + Nested `SubAssembly` (`rigid + flexible + suppressed + exploded = 0.35`) | **PASS** (`9.02 s`, RSS `+31.7 MiB`) — exact poses, status, DOF, mate diagnostics, BOM, mass/CoG, and post-reopen solve parity (see §4 note on `serde_json` 1-ULP decimal parse) | **PASS** (`9.01 s`, RSS `+18.2 MiB`) — exact round-trip and post-reopen edit parity across `.hcasm` and `.hcproj` | Zero dropped mates, subassembly flags, or diagnostics |

---

## 3. Genuine Bugs & Memory Defects Uncovered + Minimal Surgical Fixes

### Bug #1 — False `ComponentDofStatus::Unverified` on Locked Subsets Inside `rem > 64` Clusters (`crates/hainbuch-core/src/assembly.rs`)

- **Baseline Reproduction (`eb0a630`):**
  - **Probe 3A (`N = 25`, `n_vars = 144`, `rem = 66 > 64`):** Single coupled cluster linked by `Coincident(Y)` with `Comp 1` and `Comp 2` genuinely locked (`0 DOF`) to fixed ground `Comp 0` via `Concentric(Y) + Angle(Y)`:
    ```text
    [PROBE 3A rem=66 Locked Subset] n_vars=144 clusters=1 sparse_qr=true rem=66 comp1=Some(Unverified) comp2=Some(Unverified) comp3=Some(Unverified)
    assertion `left == right` failed: [rem=66] locked Comp 1 inside rem>64 cluster MUST report FullyConstrained (got Unverified)
    ```
  - **Probe 3B (`N = 26`, `n_vars = 150`, `rem = 74 > 64`, exact `0.0` residual):** `Comp 1` coupled to floating chain `Comp 2..25` via `TiltedDist([1,1,0])` inserted before `GroundRigid(Comp 0, Comp 1)`:
    ```text
    [PROBE 3B Adversarial Tilted Locked Subset] n_vars=150 clusters=1 sparse_qr=true rem=74 comp1_status=Some(Unverified) comp2_status=Some(Unverified)
    ```
- **Root Cause:** `SparseGivensQr::movable_coordinates()` (`assembly.rs:10134-10155`) computed **boolean symbolic transitive reachability** in upper-triangular `R` (`if cols.iter().any(|&(c, v)| c != piv_col && v.abs() > coup_tol && movable[c]) { movable[piv_col] = true; }`). Because orthogonal Givens rotations leave non-RREF off-diagonal fill-in in `R` whenever a constraint connecting a locked body to a floating body interacts with grounding constraints (or whenever LM's `1e-8` convergence floor leaves `~1e-10` residual tilt coupling into a free axis), symbolic reachability propagated `movable = true` backwards into locked components even though those off-diagonal entries **algebraically cancel identically to `0.0`** across the entire nullspace `ker(R)`.
- **Minimal Surgical Fix (`crates/hainbuch-core/src/assembly.rs`):**
  - Retain the `O(nnz(R))` symbolic reachability pass as a zero-cost pre-filter (`sym_movable`) so unreachable pivot columns are skipped in `O(1)` and free columns (`pivot_rank[c].is_none()`) remain unconditionally `movable = true`.
  - For symbolically reachable pivot columns, run `8` deterministic, independent SplitMix64 continuous-mantissa back-substitution probes `v^(k) ∈ ker(R)` (`R v^(k) = 0`) in reverse pivot order (`O(8 · nnz(R))`).
  - Mark `piv_col` movable iff `|v_piv| > (row_scale * 1e-10).max(1e-12)` (or fail-closed `movable = true` on any singular/non-finite pivot so a movable body is NEVER falsely marked `FullyConstrained`).
  - Preserves weak uncancelled couplings (e.g., `1e-7 * x0 + x1 = 0` in `assembly_tests.rs`) and ungrounded coupled chains (`v17_7_large_nullspace_*`) while eliminating false `Unverified` on locked subsets via exact algebraic cancellation.

### Defect #2 — Quadratic `O(MAX_UNDO · N)` Memory Growth in `AssemblyWorkspaceSnapshot` (`crates/hainbuch-core/src/assembly.rs` + `crates/hainbuch-app/src/workspaces/assembly.rs`)

- **Baseline Reproduction (`eb0a630`):**
  - **Probe 4B (`N = 256` components from 4 unique parametric parts × 64 snapshots):**
    - `64` pure visibility toggles (`set_component_visibility`): **`+77.8 MiB`** RSS delta (`27.7 ms`, RSS `128.8 MiB`) — deep-cloning untouched `AssemblyDocument` 64 times.
    - `64` pose mutations (`set_component_pose`): **`+83.3 MiB`** RSS delta (`15.9 ms`, RSS `212.1 MiB`) — deep-cloning `256 × 64 = 16,384` copies of 3–4 unique `PartDocument` structs.
  - **Probe 4 (`N = 48 + 2 SubAssemblies`, 72 mixed mutations):** `+13.3 MiB` RSS delta (`rss_end = 50.1 MiB`).
- **Root Cause:** `AssemblyWorkspaceSnapshot` stored a raw owned `AssemblyDocument` clone (`self.assembly.clone()`) on every push, including pure visibility toggles (`doc_generation` unchanged) and pose/suppression/reparent edits that never mutate embedded `PartDocument` payloads.
- **Minimal Surgical Fix (`crates/hainbuch-core/src/assembly.rs`, `crates/hainbuch-app/src/workspaces/assembly.rs`):**
  - Added lossless, zero-breaking-change `PartInternPool` (`HashMap<String, Weak<PartDocument>>` keyed by exact SHA-256 over full `PartDocument` JSON, auto-pruned on eviction/drop for zero memory leaks) and `CompactAssemblySnapshot` (`Arc<PartDocument>` + `Arc<CompactAssemblySnapshot>` for subassemblies, preserving all fields and private `next_*_id` counters bit-for-bit).
  - Updated private `AssemblyWorkspaceSnapshot` in `AssemblyWorkspaceState` to store `Arc<CompactAssemblySnapshot>`, reusing the cached `Arc` in `O(1)` (`+0.0 MiB`) across pure visibility snapshots and visibility-only Undo/Redo (skipping `to_document()` when `!doc_changed`), while deduplicating embedded `PartDocument`s across all 64 pose/reparent/suppression snapshots.
- **Measured Candidate Improvement:**
  - `Probe 4B vis_only (N = 256 × 64)`: **`+77.8 MiB -> +0.0 MiB`** (`27.7 ms -> 3.5 ms`, `interned = 3`, all 64 snapshots share 1 `Arc`).
  - `Probe 4B pose_edits (N = 256 × 64)`: **`+83.3 MiB -> +1.3 MiB`** (**`64×` reduction**, `interned = 3`, bit-identical 64-step Undo/Redo `ContentHash`, peak RSS `212.1 MiB -> 53.6 MiB`).
  - `Probe 4 (N = 48 + 2 SubAssemblies, 72 mutations)`: **`+13.3 MiB -> +5.5 MiB`** (`rss_end`: `50.1 MiB -> 42.9 MiB`).

---

## 4. Honest Notes & Observed Boundaries

1. **First-Parse `f64` 1-ULP Rounding in `serde_json` (Probe 5):** `serde_json` (default features without `float_roundtrip`) parsed the irrational diagonal unit vector component `180 / sqrt(32800) = 0.9938837346736189` as `0.9938837346736188` (`1.11e-16`, 1 ULP) on first JSON text parse. Solved poses, `AssemblySolveStatus`, `total_remaining_dof`, `mate_diagnostics`, BOM, and mass properties remain identical within `< 1e-9 mm`, `.hcasm` and `.hcproj` deserialize to identical `ContentHash`, and subsequent save/reopen cycles are 100% bit-identical.
2. **Trade-Off on `pose_edits` Snapshot Latency at `N = 256`:** SHA-256 content-addressed interning of 256 embedded `PartDocument`s across 64 pose snapshots runs in `212.0 ms` total (`~3.3 ms` per user edit) vs. `15.9 ms` (`~0.25 ms` per edit) for raw cloning — trading `~3 ms` per edit for a **`64×` RSS reduction** (`+83.3 MiB -> +1.3 MiB`) with zero risk of hash-collision data corruption.

---

## 5. Verification Summary (`--release`)

| Check / Test Suite | Result | Elapsed / Notes |
|---|---:|---|
| `cargo test --release -p hainbuch-core --test assembly_constraint_undo_stress_lab -- --nocapture --test-threads=1` | **6/6 PASS** | `12.66 s` (Probes 1, 2, 3A, 3B, 5 + `N=256` RSS telemetry) |
| `cargo test --release -p hainbuch-app -- probe_4 --nocapture --test-threads=1` | **2/2 PASS** | `17.31 s` (Probe 4 `N=48+2Sub`: `16.59 s`, `rss_72_delta=+5.6 MiB`, `interned=4`; Probe 4B `N=256`: `vis_only +0.0 MiB` / `pose_edits +1.3 MiB`, `interned=3`) |
| `cargo test --release -p hainbuch-core --lib -- assembly` | **43/43 PASS** | `84.85 s` (includes new algebraic Givens fill-in cancellation unit test + all existing assembly/solver/URDF/STEP/drawing tests) |
| `cargo test --release -p hainbuch-app -- assembly` | **14/14 PASS** | `58.52 s` (all existing BVH/picking/LDR/floating-origin/2k-instance tests + Probe 4/4B with zero parallel-test flakes) |
| `rustfmt --edition 2021 --check` on all 4 owned Rust files | **PASS (0 diffs)** | `assembly.rs`, `assembly_tests.rs`, `assembly_constraint_undo_stress_lab.rs`, `workspaces/assembly.rs` |
| Strict Clippy (`-D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`) | **PASS (0 warnings)** | Verified on `hainbuch-core --lib --test assembly_constraint_undo_stress_lab` and `hainbuch-app --all-targets`; `0` non-test `unwrap()`/`expect()`/`panic!()` added in `src/` |
