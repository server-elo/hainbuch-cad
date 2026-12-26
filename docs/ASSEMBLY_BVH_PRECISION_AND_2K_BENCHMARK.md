# Assembly-BVH (Shared BLAS + `f64` TLAS), Micro-Precision & 2,000-Instance Viewport Benchmark

> **Branch:** `feat/v19-6-assembly-bvh-precision` (branched cleanly from `8d44f25` in an isolated worktree; no merge to `main`, no tag/release)
> **Scope:** Two-level Assembly Acceleration Structure reusing existing [`MeshBvh`](../crates/hainbuch-app/src/viewport/bvh.rs) as per-unique-geometry BLAS with an exact `f64` world TLAS, lossless per-leaf `f64` transformation chains (`AssemblyLeafRenderData`) across direct, nested, rotated, mirrored, far-separated, and LDR subassemblies, true `f64` ray-hit vs. B-Rep face-anchor separation, full cache invalidation/refit, real `hainbuch_toplus_mini_65_evo_pro.hcasm` validation, and a deterministic 2,000-instance rendered OCCT benchmark.

---

## 1. Architecture Upgrades Over `8d44f25`

| Subsystem | Baseline (`8d44f25`) | Candidate (`feat/v19-6-assembly-bvh-precision`) |
|---|---|---|
| **Assembly Picking Traversal** | Linear scan over all visible components & all triangles in `f32` (`pick_assembly_face_ray_floating` / `pick_assembly_face_ray`); LDR used `f32` `component_pose_mat4.inverse()` on `lm.positions`. | Two-level **`AssemblyBvh`** (`crates/hainbuch-app/src/viewport/bvh.rs`) reusing existing `MeshBvh` as a deduplicated per-unique-geometry **BLAS** + exact `f64` world-AABB **TLAS** (`AabbF64`), front-to-back traversal, cancellation-free `f64` world-to-local ray transform `L⁻¹((origin_shift - t) + o_rel)`, deterministic `(t, comp_id, leaf_id, face_id)` tie-breaking, and `t_max` pruning into `MeshBvh::raycast_in_bvh_space_f64_bounded`. |
| **True Ray Hit vs. Face Anchor** | `AssemblyFacePick::world_point_mm_f64` returned the B-Rep face centroid instead of the actual ray intersection (`1.58–2.15 mm` error on off-center rays). | Explicitly separated: `hit_point_mm_f64` (TRUE `f64` ray-surface intersection, `world_point_mm_f64 == hit_point_mm_f64`) vs. `face_anchor_mm_f64` (exact `f64` B-Rep face centroid for 2-click Mate overlay `"A"` and `measure_assembly_anchor_distance_mm_f64`), plus `measure_assembly_pick_distance_mm_f64` and `PickPrecision` provenance. |
| **Nested Subassemblies & Far-Separated Children** | `merge_component_meshes` dropped `origin_offset_mm`, `local_positions`, `local_edge_positions`, and `edges`; both Full (`compound_solid.tessellate`) and LDR flattened children into one `f32` mesh, collapsing a `1 µm` step to **`0.000 µm`** when sibling children spanned `250 m` or `750 m`. | `ComponentRenderData::leaf_instances: Vec<AssemblyLeafRenderData>` preserves each leaf's untouched lossless floating-origin `Arc<RenderMesh>` alongside its exact composed column-major `f64` affine transform (`world_transform_f64`, supporting SE(3) poses and exact Householder mirror reflections `det = -1`), consistent `face_id_offset`/`edge_id_offset` across Full & LDR, and BLAS sharing across translated, rotated, nested, and mirrored instances. `merge_component_meshes_with_offsets`, `transform_render_mesh_pose`, and `reflect_render_mesh` also retain `origin_offset_mm`, `local_positions`, `local_edge_positions`, and `edges` (`EdgeInfo` with `midpoint_f64`). |
| **Invalidation & Refit** | Re-scanned every triangle on every click; no component visibility toggle or cached acceleration structure. | `AssemblyBvh::sync` tracks revision, visibility (`hidden_components`), suppression, per-leaf geometry/TNP face-ID fingerprint, transforms, mirrors, exploded offset, and LDR state: O(1) `CacheHit`, O(N) bottom-up `TlasRefit` on pose/exploded moves (with automatic `2.5×` surface-area degradation guard -> `TlasRebuild`), `TlasRebuild` on visibility changes reusing 100% BLASes, and selective `FullRebuild` + unused-BLAS pruning on geometry/TNP/reload changes. |

---

## 2. Reproduced Micro-Precision Verification (`0 m`, `250 m`, `750 m`)

Asymmetric OCCT B-Rep test part (`AsymStep1um`: `10 × 8 × 10.000 mm` base fused with asymmetric `4.5 × 8 × 10.001 mm` pad -> exact `1.000 µm` step; 8 faces, 18 edges, 20 triangles) probed with deliberate **off-center** rays (`[-3.25, 10.001, +1.75]` vs. `[+2.75, 10.000, -1.50]`, `> 1.5 mm` from face centroids):

| Scenario | Baseline (`8d44f25`) Measured Result | Candidate (`feat/v19-6-assembly-bvh-precision`) Measured Result |
|---|---|---|
| **Direct (`0 / 250 / 750 m`, Persp & Ortho, Full / LDR / Pure-LDR)** | True-hit error = **`1.58–1.82 mm`** (returned face centroid); `edges = 0` at `250 m / 750 m`. | True-hit error **`< 0.1 µm`**, measured `1 µm` step delta within **`< 0.05 µm`**, `edges = 18` preserved, `hit_point_mm_f64 != face_anchor_mm_f64` separated, `PickPrecision::FloatingOriginF64`. |
| **Nested Rigid SubAssembly (2-level, Full & LDR, `0 / 250 / 750 m`)** | LDR `has_floating_origin_local() = false`, `edges = 0`, Full vs. LDR face IDs mismatched (`14` vs. `15`). | Both Full & LDR preserve lossless leaf buffers, `edges > 0`, identical `face_id` & `leaf_path`, true-hit error **`< 0.1 µm`**, step delta **`1.000 ± 0.05 µm`**. |
| **Far-Separated Nested Children (`0 m` + `250 m` / `750 m` inside ONE SubAssembly)** | Single recentered `origin_offset_mm = [375_000, 375_005, -375_000]` -> `1 µm` step collapsed to **`0.000 µm`** (both Full and LDR!). | **Both** NearChild (`0 m`) and FarChild (`250 m` & `750 m`) retain exact `1.000 ± 0.05 µm` step height and `< 1 µm` true ray-hit & measurement error in Full and LDR. |
| **Rotated (`[15°, 35°, -20°]`) & Mirrored (`Householder det=-1`) at `0 / 250 / 750 m`** | LDR ignored mirror transform; `world_point_mm_f64` returned centroid. | Exact rotated normal step height `1.000 ± 0.05 µm`, exact mirrored hit (`is_mirrored = true`, **`blas_count = 1`** shared with source!), `infer_mate_from_picked_faces` works even on pure-LDR (`comp.mesh` empty). |
| **Occluded Distractor & Multi-Component Stacked Ray (`250 m`)** | Linear scan without visibility toggle. | Nearest component wins deterministically; hiding front/middle via `set_component_visibility` triggers `TlasRebuild` (`0` BLAS builds) and reveals occluded `1 µm` target cleanly. |

---

## 3. Real Industrial Assembly Workflow: `examples/hainbuch_toplus_mini_65_evo_pro.hcasm`

- **Model:** 7 real OCCT HAINBUCH TOPlus mini 65 EVO PRO components (`Pos1_Futterkoerper_TOPlus_mini_65_EVO_PRO`, `Pos2_Spannkopf_TOPG_65_EVO_6Loch_D40`, `Pos3_Zugkolben_EVO_Ti6Al4V`, `Grundanschlag stehend`, `Vulkanisationsgummi Pos.1–3`), 12 mates, **572 B-Rep faces**, **27,892 triangles**.
- **Acceleration Structure:** `6` shared BLASes, `7` TLAS leaves, Cold-Build **`2.297 ms`**.
- **Measured Ray Verification (50 rays across isometric + spindle-nose views, 35 hits):**
  - **100% agreement (`35/35`)** against independent brute-force `f64` leaf raycaster on `(comp_id, face_id, hit_t_mm < 1e-4 mm)`.
  - **Warm Pick Latency:** **`p50 = 0.0018 ms (1.8 µs)`**, **`p95 = 0.0041 ms (4.1 µs)`** (vs. `8d44f25` linear scan `p50 = 0.105 ms / p95 = 0.110 ms` -> **`~27×` speedup**).
  - **True Hit vs. Face Anchor:** `35/35` off-center hits separated from face centroid; 3 distinct chuck components picked (`Pos1`, `Pos2`, `Pos3`); `infer_mate_from_picked_faces` succeeded cleanly (`d_hit = 30.307 mm`, `d_anchor = 33.109 mm`).

---

## 4. Deterministic 2,000 Truly Rendered Instances Benchmark (Same Host, `--release`)

> **Important Distinction from Bench56:** `bench56` in `engineering_benchmarks.rs` measures sparse kinematic assembly solving on 2,000 empty `PartDocument`s and remains separate and unmodified. The benchmark below measures **2,000 truly rendered real OCCT B-Rep instances** strictly excluding GUI frame and kinematic solver times.

### Documented Real OCCT B-Rep Geometries (`4` Unique Parts × `500` Instances = `2,000` Visible Components on `20 × 10 × 10` Grid, `80 mm` Spacing, Deterministic Rotations)

| Unique OCCT Part | Vertices | Triangles | B-Rep Faces | Instances | Total Triangles |
|---|---:|---:|---:|---:|---:|
| `FlangeStep1um` (stepped flange + `1 µm` pad + Ø8 bore) | 260 | 240 | 12 | 500 | 120,000 |
| `ColletSleeve` (stepped hollow cylindrical sleeve) | 618 | 612 | 6 | 500 | 306,000 |
| `PrecisionClampBlock` (asymmetric L-block with pocket) | 48 | 28 | 11 | 500 | 14,000 |
| `SocketBoltM8` (stepped cap screw with recessed socket) | 436 | 420 | 10 | 500 | 210,000 |
| **Total Rendered Assembly** | **681,000** | — | **19,500** | **2,000** | **650,000** |

### Reproducible Command (macOS arm64, `--release`, isolated binary under `/usr/bin/time -l`)

```bash
BIN=$(cargo test --release -p hainbuch-app --bin hainbuch-cad --no-run --message-format=json \
  | python3 -c "import sys,json; [print(j['executable']) for l in sys.stdin for j in [json.loads(l)] if j.get('executable')]")
/usr/bin/time -l "$BIN" assembly_bvh_2000_rendered_instances_benchmark_baseline_vs_candidate --nocapture --test-threads=1
```

### Measured Results (64/64 Verified Surface Target Rays + 32 Pairwise `f64` Measurements)

| Implementation | Cold-Build / Materialize | CacheHit / Refit / Rebuild | Warm Pick p50 | Warm Pick p95 | Warm Measure p95 | Target Identity (`comp_id` + `face_id`) | Max True-Hit Error | Live RSS (Delta) |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| **Baseline `8d44f25` (Pure-LDR Linear Scan)** | `0.00 ms` (no BVH) | N/A | `2.2265 ms` | `2.2960 ms` | *returned centroid* | `64 / 64` | *centroid (`>1 mm`)* | `36.8 MiB (+0.1 MiB)` |
| **Baseline `8d44f25` (World-Mesh Linear Scan)** | `16.10 ms` (`ensure_world_meshes`) | N/A | `3.5670 ms` | `3.6547 ms` | *returned centroid* | `64 / 64` | *centroid (`>1 mm`)* | `108.7 MiB (+76.1 MiB)` |
| **Candidate `AssemblyBvh` (`4` Shared BLAS + `2,000`-Leaf `f64` TLAS)** | **`1.214 ms`** (`2,417` TLAS nodes) | Hit `0.542 ms` / Refit `1.020 ms` / Rebuild `1.045 ms` | **`0.0009 ms` (`0.9 µs`)** | **`0.0016 ms` (`1.6 µs`)** | **`0.000042 ms` (`42 ns`)** | **`64 / 64`** | **`0.0000 µm`** | **`34.6 MiB (+1.9 MiB)`** |
| **SolidWorks / Siemens NX / CATIA / PTC Creo** | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* | *nicht gemessen* |

- **Measured Speedup (p95 Warm Pick):** **`1,449.5×`** vs. Baseline `8d44f25` Pure-LDR Linear Scan (`2.2960 ms` -> `0.0016 ms`) and **`2,307.2×`** vs. Baseline `8d44f25` World-Mesh Linear Scan (`3.6547 ms` -> `0.0016 ms`), well below `< 5 ms`.
- **Memory Footprint:** Candidate `AssemblyBvh` (4 shared `MeshBvh` BLASes + 2,000-leaf `f64` TLAS) adds **`+1.9 MiB`** live RSS (`34.6 MiB` total) without materializing 2,000 world meshes, compared to `+76.1 MiB` (`108.7 MiB` total) when materializing 2,000 world meshes; combined-process OS `ru_maxrss` via `/usr/bin/time -l` was `110.0 MiB` (`115,310,592 bytes`, dominated by the Baseline world-mesh materialization step).

---

## 5. Remaining Open Boundaries & Risks

1. **Non-Rigid Scale Transforms:** `AssemblyBvh` supports arbitrary invertible `f64` affine transforms (`|det| > 1e-18`), including SE(3) rigid poses and Householder mirror reflections (`det = -1`). Non-uniform scale matrices are not produced by CAD mates/patterns, and `MeshBvh::raycast_in_bvh_space_f64_bounded` prunes against world `t_max` under the invariant that `M` is orthogonal (`||L⁻¹ d|| == ||d||`).
2. **Legacy Global-`f32` Meshes:** Synthetic or deserialized meshes lacking `local_positions` / `origin_offset_mm` still pick safely via `AssemblyBvh` and honestly report `PickPrecision::LegacyWorldF32` without claiming sub-micron accuracy beyond `1,000 mm`.
3. **Mirrored Multi-Leaf GPU Winding:** `build_culled_lod_assembly_batches_with_visibility` uses per-leaf GPU instancing for non-mirrored multi-leaf subassemblies and falls back to the reflected world mesh (`comp.mesh`, with swapped triangle indices) for mirrored components to preserve CCW backface culling.
4. **Commercial CAD Comparison:** SolidWorks, Siemens NX, CATIA, and PTC Creo were **not** executed on this machine and remain explicitly marked **`nicht gemessen`**.
