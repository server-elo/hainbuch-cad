# Cycle 9 Deep Adversarial 3D B-Rep Edit-Sequence & TNP Audit (`v19.15`)

> **Branch:** `fix/v19-15-contact-pmi-integrity` (Baseline `3339c7507fa599913d6133de2589f1ce97fc9f0b`)
> **Test Suite:** `crates/hainbuch-core/tests/kernel_adversarial_brep_lab.rs` (`5` tests, `23.58 s` in `--release --test-threads=1`)
> **Modified Source Files:** `crates/hainbuch-core/src/tnp.rs` (2 surgical TNP fixes), `crates/hainbuch-kernel/cpp/occt_bridge.cpp` (1 coordinated surgical Shell history fix)

---

## 1. Scope & Differentiation from Cycle 6 (`boolean_3d_fuzz_lab.rs`)

Cycle 6 (`crates/hainbuch-core/tests/boolean_3d_fuzz_lab.rs`) focused on direct-kernel randomized 3D Boolean chains, inclusion-exclusion identities, direct translated primitives at `250 m / 750 m`, basic Undo/Redo, and mid-chain delete/suppress TNP safety.

Cycle 9 (`crates/hainbuch-core/tests/kernel_adversarial_brep_lab.rs`) pushes strictly deeper across **full multi-step parametric `PartDocument` edit chains** combining live `GlobalParameter` / `ParameterBinding` mutations, `RebuildCache` incremental-vs-cold parity, `TnpRegistry` completeness + `FaceSignature` / `EdgeSignature` stability, full `UndoHistory` unwind/rewind cycles, native `.hcad` AND portable `.hcproj` Save/Reopen bit-identical parity, and post-reopen parametric edits across four adversarial regimes:

| Regime | Target Failure Surface | Exact New Coverage Beyond Cycle 6 |
|---|---|---|
| **Regime A** (`regime_a_*`) | Tangential & near-coincident Booleans (`+0.01`, `+0.001`, `0.0`, `-0.001 mm`) | Parametric bore-to-planar-face gap sweep (`+0.01 -> +0.001 -> 0.0 -> -0.001 -> +0.01 mm`) with Undo/Redo + `.hcad`/`.hcproj` Save/Reopen + post-reopen edit (`+0.005 mm`); coaxial equal-radius flush & overlapping fuse + stepped coaxial cut (`R = 19.999 / 20.000 / 20.001 mm`); grazing parallel & perpendicular boss-on-cylinder; quadric-quadric eccentric cylinder internal tangency (`+0.01 / +0.001 / 0.0 / -0.001 mm`); `1 µm` planar floor membrane breakthrough sweep — all verified against exact analytical volumes or independent direct OCCT construction. |
| **Regime B** (`regime_b_*`) | Ultra-thin residual workholding walls (`0.15–0.50 mm`) & shell/pocket transitions | Stepped machined workholding collar (`RevolveBoss` + twin counterbored `HoleWizard` + TNP `SketchOnFace` index pin) driven by `wall_t` leaving simultaneous **radial** AND **axial** residual webs (`0.50 -> 0.25 -> 0.15 -> 0.25 -> 0.50 mm`, post-reopen `0.20 mm`), plus thin `Shell` (`0.50 -> 0.25 -> 0.15 -> 0.50 mm`, post-reopen `0.30 mm`) + drain hole + `R = 0.08 mm` exterior thin-wall edge fillet — verifying exact analytical volume, TNP `FaceId` (`ExactOne`), and `FaceSignature` survival. |
| **Regime C** (`regime_c_*`) | Complex multi-edge fillet transitions, splits, `UnifySameDomain` merges & over-radius fail-closed | 3-edge trihedral corner fillet (`R = 2.0 -> 3.0 -> 1.5 mm`) verified against exact closed-form analytical volume `(1 - π/4) R² Σ(L_i - R) + (1 - π/6) R³`; unequal-radius adjacent fillet chain (`R3.0` meeting `R1.0`); fillet directly on boolean pocket cut edges + flush coplanar `UnifySameDomain` merge + downstream TNP `SketchOnFace` & `Chamfer` + Undo/Redo + `.hcad`/`.hcproj` Save/Reopen + post-reopen edit; end-to-end TNP 3.0 asymmetric 80%/8% split (`Shell` & `MultiThicknessShell`) vs. symmetric 50%/50% split fail-closed negative control; Split-then-ReMerge (`SlotCut -> FillBoss -> UnifySameDomain`); impossible over-radius fillet (`R = 2.5 mm` on `1.5 mm` wall) fail-closed + bit-identical atomic rollback. |
| **Regime D1 & D2** (`regime_d_*`) | Full multi-feature parametric edit chains at `0 m`, `250 m`, and `750 m` (integer + fractional shifts) | Identical 6-feature parametric `PartDocument` (`ExtrudeBoss` + `ExtrudeCut` + counterbored `HoleWizard` + TNP `Fillet` on outer & cut edges + TNP `Chamfer` + TNP `SketchOnFace` pin + parameter edits + Undo/Redo + `.hcad`/`.hcproj` Save/Reopen + post-reopen edit) at `0 m`, `250 m`, `750 m`, and fractional `[750_000.37, -375_000.19, 562_500.83] mm`, plus `D2` curved circular-bore rim fillet (`R = 1.8 mm`), variable-radius fillet (`R = 1.0 -> 2.4 mm`), and thin `0.25 mm` `Shell` at `750 m` — verifying volume, area, centroid, `characteristic_length_mm`, TNP face/edge key, `TnpGeometryFingerprint`, `TnpEdgeFingerprint`, and `FaceSignature` invariance. |

---

## 2. Baseline (`3339c75`) vs. Candidate Measured Results

Baseline measurements were executed on untouched `3339c75` before any `src/` or `cpp/` changes (`cargo test --release -p hainbuch-core --test kernel_adversarial_brep_lab -- --nocapture --test-threads=1`).

| Test / Regime | Baseline (`3339c75`) Measured Outcome | Candidate Measured Outcome | Key Metric Delta |
|---|---|---|---|
| **Regime A** (A1–A4: tangential, near-coincident, coaxial, grazing, quadric-quadric, `1 µm` floor) | **PASS** (`1.27 s`) — A1 `rel <= 1.56e-12` (`tol=1.0e-7`), A2 `rel <= 4.71e-16`, A3 `rel <= 2.23e-11` (`S=2` at `par_d=0`), A4 quadric `rel <= 4.94e-12`, A4 floor `rel <= 4.01e-16` | **PASS** (`1.18 s`) — identical analytical accuracy (`rel <= 2.23e-11`), `0` open shells, `0` TNP completeness issues | Verified clean across all 19 tangential/sliver states + Undo/Redo + `.hcad`/`.hcproj` Save/Reopen |
| **Regime B** (B1 workholding webs + B2 thin shell + `R0.08` edge fillet) | **PASS** (`2.84 s`) — B1 `rel <= 1.57e-16` (`F=14`), B2 `rel <= 1.17e-12` (`F=13`) | **PASS** (`2.60 s`) — B1 `rel <= 1.57e-16` (`F=14`), B2 `rel <= 1.17e-12` (`F=13`) | 100% TNP `FaceId` & `FaceSignature` survival across `0.50 -> 0.25 -> 0.15 -> 0.25 -> 0.50` + Undo/Redo + Save/Reopen + post-edit |
| **Regime C** (`C2_AsymSplitShell` + `C2_AsymSplitMultiShell` + C1/C2/C3) | **FAIL** — (1) `C2_AsymSplitShell` emitted false `DiagCode::AmbiguousReference` on 80%/8% asymmetric `CapTop` split (`Bug #2` in `tnp.rs`); (2) after resolving `CapTop`, shelling concave slotted body left `face_id 15` & `face_id 20` with `TnpRole::Unknown` (`Bug #3` in `occt_bridge.cpp`). | **PASS** (`14.83 s`) — `C1a_trihedral=3_radii_OK`, `C1b_R3_meets_R1=OK`, `C2_bool_fillet_merge=OK`, `C2_asym_split=Resolved(TNP3.0_fingerprint)` (`0` completeness issues on both `Shell` & `MultiThicknessShell`), symmetric 50%/50% split still fail-closed `AmbiguousReference`, Split-then-ReMerge `ExactOne` OK, `C3_over_radius_fail_closed=OK` | Fixed both TNP 3.0 asymmetric split deadlock and concave `Shell` `TnpRole::Unknown` provenance drop |
| **Regime D1** (`0 m / 250 m / 750 m` + fractional `750 m` full parametric edit chains) | **FAIL** — `RegimeD[250m][stage0] TnpGeometryFingerprint centroid translation drift 0.006443 mm >= 1e-3 mm` (`Bug #1` in `tnp.rs`) | **PASS** (`4.48 s`) — `750m_vol_rel = 3.18e-14`, `com_err_250m = 6.70e-11 mm`, `com_err_750m = 1.79e-10 mm`, **`fp_err_250m = 7.37e-11 mm`**, **`fp_err_750m = 1.42e-10 mm`**, `750m_frac_vrel = 1.36e-13`, `faces=19 edges=42` | **`8.7 × 10⁷×` tighter** face-fingerprint translation accuracy at `250 m` (`6.44e-3 mm -> 7.37e-11 mm`) |
| **Regime D2** (`750 m` curved bore rim fillet, variable-radius fillet, thin `0.25 mm` shell, edge fingerprints) | **FAIL** — `D2[750m] TnpEdgeFingerprint midpoint translation drift 0.012501 mm >= 1e-4 mm` (`Bug #1` in `tnp.rs`) | **PASS** (`0.48 s`) — `curved_vrel = 1.93e-13`, `var_fillet_vrel = 8.44e-13`, `thin_shell_vrel = 0.00e0`, `com_err = 1.65e-10 mm`, `char_len_err = 0.00e0 mm`, **`edge_fp_err = 4.66e-11 mm`**, **`edge_bbox_err = 6.69e-11 mm`** | **`2.68 × 10⁸×` tighter** edge-fingerprint translation accuracy at `750 m` (`1.25e-2 mm -> 4.66e-11 mm`) |

---

## 3. Genuine Bugs Uncovered & Minimal Surgical Fixes

### Bug #1 — `f32` World-Coordinate Quantization Leak in `TnpRegistry` Fingerprints (`crates/hainbuch-core/src/tnp.rs`)

- **Baseline Reproduction (`3339c75`):**
  - `RegimeD[250m][stage0]`: `TnpGeometryFingerprint::centroid_mm` drifted **`0.006443 mm`** relative to `0 m` (`f32` ULP at `250 m` is `15.625 µm`).
  - `D2[750m]`: `TnpEdgeFingerprint::midpoint_mm` drifted **`0.012501 mm`** relative to `0 m` (`f32` ULP at `750 m` is `62.5 µm`).
- **Root Cause:** `TnpRegistry::populate_fingerprints_from_mesh` computed `characteristic_length_mm` from raw `f32` `mesh.positions`, stored `centroid_mm` from `f32` `FaceInfo::centroid`, and stored `midpoint_mm` / `bbox_min_mm` / `bbox_max_mm` from `f32` `EdgeInfo::{midpoint, bbox_min, bbox_max}`, discarding the exact OCCT `f64` fields (`FaceInfo::centroid_world_f64()`, `EdgeInfo::{midpoint,bbox_min,bbox_max}_world_f64()`, and `mesh.local_positions`) already populated by `occt_bridge.cpp`. `TnpRegistry::completeness_issues` likewise compared `fp.centroid_mm` against `f32` `f.centroid`.
- **Minimal Fix (`crates/hainbuch-core/src/tnp.rs`):**
  1. Compute `characteristic_length_mm` from `mesh.local_positions` whenever `mesh.has_floating_origin_local()` is true (falling back to `mesh.positions` for legacy meshes).
  2. Populate `TnpGeometryFingerprint::centroid_mm` via `f.centroid_world_f64()`, and `TnpEdgeFingerprint::{midpoint_mm, bbox_min_mm, bbox_max_mm}` via `e.{midpoint, bbox_min, bbox_max}_world_f64()`.
  3. Compare `fp.centroid_mm` against `f.centroid_world_f64()` in `TnpRegistry::completeness_issues`.
- **Verification:** Drift dropped from `0.006443 mm` / `0.012501 mm` to **`7.37e-11 mm`** (`250 m` face), **`1.42e-10 mm`** (`750 m` face), **`4.66e-11 mm`** (`750 m` edge midpoint), **`6.69e-11 mm`** (`750 m` edge bbox), and **`0.00e0 mm`** (`characteristic_length_mm`).

### Bug #2 — Unconditional `+0.35` `adjacency_hash` Penalty Deadlocked TNP 3.0 Split Disambiguation (`crates/hainbuch-core/src/tnp.rs`)

- **Baseline Reproduction (`3339c75`):**
  - `C2_AsymSplitShell`: `50 × 40 × 24 mm` block with an asymmetric slot (`X ∈ [15, 21]`, splitting `CapTop` into an 80% left face `[-25, 15]` and an 8% right face `[21, 25]`) failed on a downstream TNP-bound `Shell` carrying `FaceSignature` with:
    `FeatureDiagnostic { feature_id: 5, severity: Error, code: AmbiguousReference, message: "Flächenreferenz #0 [TNP F2:CapTop[0]] mehrdeutig – bitte neu auswählen" }`.
- **Root Cause:** In `TnpRegistry::resolve_face_dimensionless_inner`, any non-zero `hint_adjacency_hash` added `+0.35` to `score` whenever `fp.adjacency_hash != hh`, before testing `best_score < 0.25 && best_score < 0.25 * second_score`. Because (a) every real boolean split adds the cut wall as a new neighbor of *every* split child, and (b) `eval.rs` forwards OCCT's FNV-1a `FaceInfo::adjacency_hash` while `TnpRegistry` hashes `Vec<TnpFaceKey>` via `DefaultHasher`, **zero** split candidates ever matched `hh` in live rebuilds — unconditionally forcing `best_score >= 0.35 > 0.25` and disabling TNP 3.0 multi-factor tie-breaking in production.
- **Minimal Fix (`crates/hainbuch-core/src/tnp.rs`):** Gate the `+0.35` `adjacency_hash` mismatch penalty on `adj_discriminates` (whether at least one split candidate actually matches `hint_adjacency_hash`).
  - Existing unit tests where a candidate preserves `adjacency_hash` (`cad_quality_lab`, `independent_validation_lab`) retain identical scoring.
  - Symmetric 50%/50% splits still produce equal candidate scores (`score_1 == score_2`), failing `best_score < 0.25 * second_score` and remaining strictly fail-closed (`AmbiguousSplit` / `AmbiguousReference`).
  - Deleted faces (`Missing`) still short-circuit before scoring and never hijack surviving faces.
  - Decisively asymmetric real splits (80%/8%) now resolve cleanly via dimensionless surface/normal/centroid/area scoring.

### Bug #3 — Missing `GeomAbs_Arc` Concave Interior Edge/Vertex History in OCCT Shell (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`)

- **Baseline Reproduction (exposed immediately once Bug #2 resolved `C2_AsymSplitShell`):**
  - Shelling a concave slotted block (`50 × 40 × 24 mm` with `6 × 50 × 6 mm` top slot, `thickness_mm = 1.2 mm`) produced a valid watertight solid, but `TnpRegistry::completeness_issues` failed with:
    `["face_id 15 has TnpRole::Unknown (TnpFaceKey { feature_id: 5, role: Unknown, local_index: 15, split_index: 0 })", "face_id 20 has TnpRole::Unknown (...)"]`.
- **Root Cause:** Both `apply_shell` and `apply_multi_thickness_shell` only queried `mk.Generated(edge)` for boundary edges of `remove_face_ids`, omitting `mk.Generated(edge)` and `mk.Generated(vertex)` over the full input solid `shape.shape` (which `GeomAbs_Arc` uses to generate cylindrical/spherical inner arc-join `ShellOffset` faces along concave edges and vertices). By contrast, `attach_fillet_chamfer_history` already captured both `in_edges` and `in_verts`.
- **Minimal Fix (`crates/hainbuch-kernel/cpp/occt_bridge.cpp`, coordinated with `@coordinator` and `@step-pmi-export-fixer`):** Added `attach_shell_join_edge_vertex_history`, invoked at the end of both `apply_shell` and `apply_multi_thickness_shell`, recording `mk.Generated(in_edges(ei))`, `mk.Generated(in_verts(vi))`, and deterministic `ShellOffset` (`role = 6`) fallback for any unrecorded internal `GeomAbs_Arc` join cap face.
- **Verification:** Both `C2_AsymSplitShell` (single-thickness `apply_shell`) and `C2_AsymSplitMultiShell` (`apply_multi_thickness_shell` with `1.8 mm` floor override) pass `BRepCheck` and `TnpRegistry::completeness_issues == []` with `0` `TnpRole::Unknown` faces; full `hainbuch-kernel` test suite passes `93/93`.

---

## 4. Verified Fail-Closed Boundaries & Remaining Known Limits

1. **Zero-Thickness Exterior Tangency (`A3 par_d = 0.0`):** Fusing two exterior-tangent cylinders sharing only a 1D tangency line produces a valid 2-solid compound (`solid_count = 2`, `open_shell_count = 0`, exact sum volume `rel = 9.03e-12`) rather than a corrupted non-manifold single shell.
2. **Impossible Over-Radius Fillet (`C3 R = 2.5 mm` on `1.5 mm` thin wall):** Strictly rejected with `Severity::Error`, `DiagCode::Kernel`, populated `GeometryFailureReport` (with `find_max_fillet_radius` bound), and bit-identical atomic rollback of pre-fillet B-Rep SHA-256 and volume.
3. **Symmetric Face Splits (`C2_SymmetricSplitFailClosed`):** 50%/50% slot split of a TNP-referenced `CapTop` strictly emits `DiagCode::AmbiguousReference` without selecting an arbitrary half.
4. **Legacy `FaceSignature::centroid` (`[f32; 3]`):** `TnpGeometryFingerprint` and `TnpEdgeFingerprint` are now exact `f64` end-to-end (`~1e-10 mm` at `750 m`), whereas legacy `FaceSignature::centroid` / `EdgeSignature::midpoint` in `crates/hainbuch-core/src/naming.rs` remain `[f32; 3]` for wire-format compatibility on legacy non-TNP documents (explicitly bounded by `f32` ULP `62.5 µm` at `750 m`).

---

## 5. Verification Summary (`--release`)

| Check / Test Suite | Result | Elapsed / Notes |
|---|---:|---|
| `cargo test --release -p hainbuch-core --test kernel_adversarial_brep_lab -- --nocapture --test-threads=1` | **5/5 PASS** | `23.58 s` (well inside `< 35–45 s` budget) |
| `cargo test --release -p hainbuch-core --test tnp_edit_sequences -- --nocapture` | **18/18 PASS** | `4.69 s` (verified post-`occt_bridge.cpp` & `tnp.rs` edits) |
| `cargo test --release -p hainbuch-core --lib tnp:: -- --nocapture` | **2/2 PASS** | `0.04 s` |
| `cargo test --release -p hainbuch-core --test cad_quality_lab -- --nocapture` | **6/6 PASS** | `29.38 s` (`1` nightly fuzz test ignored) |
| `cargo test --release -p hainbuch-kernel` | **93/93 PASS** | `65.65 s` (confirms zero regressions from `occt_bridge.cpp` fix) |
| `rustfmt --edition 2021 --check` & strict Clippy (`-D warnings -D dead_code -D unused_imports -D unused_variables -D unused_mut -D unreachable_code`) | **PASS (0 warnings)** | Verified on all modified/added Rust files; `0` non-test `unwrap()`/`expect()`/`panic!()` in `src/` |

---

## 6. Cycle 10 Preparation: Large Assembly Constraint / Undo / Redo Stress Probe Specification

### 6.1 Gap Analysis of Current Assembly Test Coverage

Read-only inspection of `crates/hainbuch-core/src/assembly.rs`, `crates/hainbuch-core/src/assembly_tests.rs`, `crates/hainbuch-core/tests/engineering_benchmarks.rs` (`bench56`), and `crates/hainbuch-app/src/workspaces/assembly.rs` shows:

- **Already covered (do NOT duplicate):**
  - Single-solve sparse kinematic scaling (`64 / 128 / 256 / 1,000 / 2,000` parts), permutation-invariant left-nullspace block-rank redundancy classification (`assembly_v19_12_left_nullspace_block_rank_vs_leave_one_out_audit`), `rem > 64` `ComponentDofStatus::Unverified` detection (`v17_7_large_nullspace_*`), and static 2,000-instance rendered `AssemblyBvh` picking (`assembly_bvh_lab.rs`).
- **Currently UNTESTED (Cycle 10 Stress Probe Target):**
  - **Multi-step stateful constraint editing + Undo/Redo cycles on large assemblies (`N = 32..256` coupled components)** crossing every internal solver threshold in `assembly.rs` (`n_vars = 24` dense/sparse LDL^T, `n_vars = 120` dense/sparse Givens QR, `rem = 64` exact-DOF/`Unverified` cap) and `AssemblyWorkspaceState` (`MAX_UNDO = 64` snapshot ring buffer, `doc_generation` vs. `hidden_version` solve-skipping, `AssemblyBvh` scene-token invalidation/refit, and `reparent_component_into_subassembly` / `out_of_subassembly`).

### 6.2 Concrete Bounded Test Matrix for Cycle 10 (`crates/hainbuch-core/tests/assembly_constraint_undo_stress_lab.rs` + `hainbuch-app` workspace probe)

No unmeasured speed claims or commercial CAD claims; every probe is deterministic, seed-fixed, and bounded to `< 25–30 s` total in `--release`.

| Probe | Topology & Scale | Solver Regime Exercised | Mutation + Undo/Redo Sequence | Required Invariants |
|---|---|---|---|---|
| **Probe 1: Serial & Branched Chain Across Sparse Thresholds** | `N = 32` (`n_vars = 186 > 120`) and `N = 96` (`n_vars = 570`) mixed `Rigid` / `Revolute` / `Slider` / `Coincident` / `Concentric` / `Distance` / `Angle` / `Perpendicular` chain grounded at component 0. | `used_sparse_ldlt == true`, `used_sparse_qr == true`, exact per-component DOF (`rem <= 64`). | 20 sequential edits (distance/angle changes, mate suppress/unsuppress, component suppress/unsuppress, adding a grounding `Rigid` mate to lock a free chain, removing it) -> full 20-step Undo -> branch edit at step 10 (verifying `redo_stack` truncation!) -> Undo to 0 -> Redo to branch tip. | At every Undo & Redo step: exact `ContentHash` match, bit-identical `translation_mm` & `rotation_deg` (`max_pose_diff == 0.0`), identical `AssemblySolveStatus`, `total_remaining_dof`, `dof_status`, `mate_diagnostics` (`status`, `independent_rank_contribution`, `redundant_equation_count`), linear residual `< 1e-5 mm`, angular residual `< 1e-4 deg`. |
| **Probe 2: Closed-Loop Over-Constrained Truss & Redundancy Toggle** | `N = 36` (`n_vars = 210 > 120`) and `N = 72` (`n_vars = 426`) closed kinematic rings with diagonal `Distance` / `Coincident` cross-braces + deliberate duplicate mate. | Left-nullspace column-pivoted sparse Givens QR (`ker(J_kept^T)`), `OverConstrained`, `PartiallyRedundant`, `Redundant`. | Start `FullyConstrained` (`rem = 0`) -> add loop-closing mate (`OverConstrained`, `redundant_equation_count > 0`, `rem = 0`) -> add conflicting mate (`Inconsistent`, conflicting rows excluded from rank) -> Undo conflict (back to exact `OverConstrained`, residual `< 1e-5 mm`) -> Undo loop closure (back to exact `FullyConstrained`) -> Redo both. | Exact rank-nullity law `rank + total_remaining_dof == n_vars` at every state; conflicting mate removal restores exact pre-conflict pose & diagnostics with zero lingering drift; forward vs. reversed mate-list order invariance holds before & after Undo/Redo. |
| **Probe 3: Large-Nullspace `Unverified` Boundary Transition** | Single coupled cluster of `N = 25` (`n_vars = 144`) linked only by `Coincident(Y)` (3 DOF/part -> `rem = 72 > 64`, triggering `ComponentDofStatus::Unverified` via `qr.movable_coordinates()`). | `used_sparse_qr == true`, transition across `rem > 64` (`Unverified`) <-> `rem <= 64` (`UnderConstrained(k)` / `FullyConstrained`). | Sequentially add `Concentric` / `Angle` mates reducing `rem` from `72 -> 60 -> 0`, then Undo back `0 -> 60 -> 72` and Redo `72 -> 60 -> 0`. | `Unverified` appears strictly when `rem > 64` and disappears deterministically once `rem <= 64`; grounded/locked subset inside a `rem > 64` cluster still reports `FullyConstrained` (never falsely `Unverified`). |
| **Probe 4: Workspace Undo/Redo Ring Buffer (`> 64`), Visibility Fast-Path, Reparenting & BVH Sync** | `AssemblyWorkspaceState` (`crates/hainbuch-app/src/workspaces/assembly.rs`) with `N = 48` real OCCT shared-geometry components (4 unique parts × 12 instances) + 2 nested `SubAssembly` containers. | `MAX_UNDO = 64` ring eviction, `doc_generation` vs. `hidden_version` gating, `reparent_component_into_subassembly` / `out_of_subassembly`, `AssemblyBvh::sync` invalidation. | Execute `72` mixed mutations (`set_component_pose`, `set_component_suppressed`, `set_exploded_factor`, `set_component_visibility`, `reparent_component_into_subassembly`, `reparent_component_out_of_subassembly`) -> verify oldest `8` evicted (`undo_stack.len() == 64`), undo `64` times, redo `64` times; verify pure visibility Undo/Redo leaves `solved_generation` unchanged (zero redundant solve!) while pose/reparent Undo/Redo bumps `solved_generation`, resyncs `AssemblyBvh`, and preserves `< 1 µm` ray-pick parity. | Exact `MAX_UNDO == 64` bound; zero stale BVH leaf transforms after reparent Undo/Redo; bounded OS RSS delta (`< 128 MiB`) across `72` snapshot pushes (explicitly flagging whether full `AssemblyDocument::clone()` in `AssemblyWorkspaceSnapshot` causes quadratic memory growth at `N = 256`, informing whether persistent structural sharing / `Arc<PartDocument>` is warranted in Cycle 10!). |
| **Probe 5: `.hcasm` & `.hcproj` Save/Reopen Equivalence Mid-Edit** | Mid-chain snapshot from Probe 2 (`N = 36` over-constrained) and Probe 4 (nested subassembly). | `AssemblyDocument::save_to_file`/`load_from_file` + `ProjectPackage::save_hcproj`/`open_hcproj`. | Save mid-sequence -> Reopen -> verify bit-identical solved poses, `AssemblySolveStatus`, `total_remaining_dof`, `mate_diagnostics`, BOM, and mass properties -> apply post-reopen mate edit -> verify clean solve & rank update. | Exact round-trip equivalence across `.hcasm` and `.hcproj`, zero dropped mates/subassembly flags/DOF diagnostics. |

### 6.3 Recommended Cycle 10 Measurement Protocol

- Run in `--release` with `--test-threads=1` and OS RSS telemetry (`cache_stats().process_rss_bytes`), reporting measured `N`, `n_vars`, `used_sparse_ldlt`, `used_sparse_qr`, `total_remaining_dof`, max linear/angular residual, Undo/Redo pose bit-identity (`0.0` drift), `MAX_UNDO` RSS delta (MiB), and wall-clock time — strictly excluding unmeasured comparisons against commercial CAD systems.
