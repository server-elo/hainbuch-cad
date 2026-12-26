# Hainbuch CAD — End-to-End Numerical Precision Budget

This document defines the binding numerical precision architecture and error budget across the full Hainbuch CAD data path — from analytical OpenCASCADE B-Rep modeling through tessellation, GPU/headless rendering, BVH/edge picking, metrology, FEM, and CNC/CAM export.

## 1. End-to-End Pipeline Architecture

```text
OCCT B-Rep Kernel (f64 world coordinates, mm)
        │
        ├── Mass Properties & Analytical Queries (f64)
        │     • BRepGProp::VolumeProperties / SurfaceProperties -> f64
        │     • FaceInfo::centroid_f64, axis_origin_f64, bbox_min/max_f64 (exact OCCT f64)
        │     • EdgeInfo::midpoint_f64, bbox_min/max_f64 (exact OCCT f64)
        │     • BRepExtrema / analytical face-to-face metrology -> f64
        │
        └── Floating-Origin Tessellation (occt_bridge.cpp::tessellate_shape)
              • Computes exact f64 bbox center -> origin_offset_mm: [f64; 3]
              • Subtracts origin_offset_mm from every OCCT gp_Pnt IN f64
                BEFORE the very first f32 conversion:
                  local_positions[i]      = (gp_Pnt - origin_offset_mm) as f32
                  local_edge_positions[j] = (gp_Pnt - origin_offset_mm) as f32
              │
              ├── Desktop wgpu Viewport (crates/hainbuch-app/src/viewport/renderer.rs)
              │     • Camera target stored in f64 (OrbitCamera::target_f64)
              │     • FloatingOriginFrame shifts origin in f64 (> 1,000 mm)
              │     • Mesh-to-frame offset: (mesh.origin_offset_mm - frame.origin_shift_mm) in f64
              │     • GPU uploads local_positions / local_edge_positions (f32 near 0)
              │
              ├── Interactive Picking, Reference Planes, Marquee & Downstream Tools
              │     • Analytical f64 camera ray (OrbitCamera::screen_ray_rel_f64) & f64 clip projection
              │     • MeshBvh::raycast_rel_f64: f64 Möller–Trumbore + local barycentric hit -> f64 world
              │     • Perspective-correct homogeneous f64 edge picking with near/far clipping & direct visibility check
              │     • RayPick separates face_hit/edge_hit (EntityHitF64) + PickEntityKind + PickPrecision provenance
              │     • PlanePick / intersect_plane_frame_f64: pure f64 plane intersection & depth tie-break
              │     • pick_marquee: FloatingOriginFrame + position_relative_to_f64 / edge_position_relative_to_f64
              │     • Downstream consumers stay in f64: MeasurePick (record_measure_pick),
              │       HoleWizard placement, SectionViewManager mapping, and assembly transforms
              │
              └── Headless Software Renderer (crates/hainbuch-agent/src/render.rs)
                    • Reads RenderMesh::position_relative_to_f64 / edge_position_relative_to_f64
                    • Projects FaceInfo::centroid_world_f64() relative to f64 origin_shift
                    • Zero f32 world-coordinate quantization before projection
```

## 2. Why Raw `f32` World Coordinates Fail on Large Assemblies

IEEE 754 `f32` has 24 bits of significand (~7.2 decimal digits). At large world offsets (e.g. factory floor layouts, multi-meter fixtures, or Digital Twin machine-tool coordinates), the ULP (spacing between adjacent representable floats) grows proportionally:

| World Coordinate Magnitude | Raw `f32` ULP (Step Size) | Floating-Origin Local `f32` ULP (100 mm Part) | Floating-Origin `f64` Anchor ULP |
|---------------------------:|--------------------------:|----------------------------------------------:|---------------------------------:|
| 1 m (`1,000 mm`)           | 0.061 µm                  | 0.0038 µm                                     | 1.1 × 10⁻¹⁰ µm                  |
| 10 m (`10,000 mm`)         | 0.977 µm                  | 0.0038 µm                                     | 1.8 × 10⁻⁹ µm                   |
| 100 m (`100,000 mm`)       | 7.813 µm                  | 0.0038 µm                                     | 1.5 × 10⁻⁸ µm                   |
| 250 m (`250,000 mm`)       | 15.625 µm                 | 0.0038 µm                                     | 2.9 × 10⁻⁸ µm                   |
| 750 m (`750,000 mm`)       | 62.500 µm                 | 0.0038 µm                                     | 1.2 × 10⁻⁷ µm                   |
| 1,000 m (`1,000,000 mm`)   | 62.500 µm                 | 0.0038 µm                                     | 1.2 × 10⁻⁷ µm                   |

Without pre-conversion `f64` subtraction in C++, a `1 µm` (`0.001 mm`) mechanical step or sealing groove at `250 m` (`250,000 mm`) collapses completely into a flat plane in `f32`, and converting back to `f64` afterwards cannot recover lost mantissa bits.

## 3. Subsystem Precision Budget

| Subsystem | Data Representation | Guaranteed Precision Target | Primary Implementation |
|---|---|---|---|
| **OCCT B-Rep Kernel** | `double` (`f64`), mm | ≤ 10⁻⁷ mm (`0.0001 µm`) analytical tolerance (`Precision::Confusion`) | `crates/hainbuch-kernel/cpp/occt_bridge.cpp` |
| **B-Rep Tessellation** | `origin_offset_mm: [f64; 3]` + `local_positions: Vec<[f32; 3]>` | < 0.01 µm local vertex error for a 10 mm part even at `1,000,000 mm` world offset | `tessellate_shape` (`occt_bridge.cpp`), `RenderMesh` (`hainbuch-kernel/src/lib.rs`) |
| **Face & Edge Metadata** | `FaceInfo::{centroid_f64, axis_origin_f64, bbox_min/max_f64}`, `EdgeInfo::{midpoint_f64, bbox_min/max_f64}` | Full IEEE `f64` (`< 10⁻⁹ µm` at 250 m / 750 m); preserved across assembly pose transforms | `occt_bridge.cpp`, `hainbuch-kernel/src/lib.rs`, `hainbuch-core/src/assembly.rs` |
| **Headless Renderer** | `f64` anchor + `position_relative_to_f64` + `centroid_world_f64` | Projected vertex & face-centroid invariance `< 0.01 px` between origin and `250,000 mm` | `crates/hainbuch-agent/src/render.rs` |
| **Desktop `wgpu` Viewport** | `OrbitCamera::target_f64` + `FloatingOriginFrame` + `local_positions` | Zero GPU vertex/edge jitter up to `10⁸+ mm` world offset | `crates/hainbuch-app/src/viewport/{camera,renderer}.rs` |
| **Interactive BVH, Edge, Plane & Marquee Picking** | Analytical `screen_ray_rel_f64` + `MeshBvh::raycast_rel_f64` + `RayPick::{hit_point_mm_f64, hit_t_mm, precision}` + `PlanePick::{hit_point_mm_f64, t_mm}` + Floating-Origin `pick_marquee` | Distinguishes and measures `1 µm` (`0.001 mm`) B-Rep steps, edges, and parallel reference planes at `250,000 mm` & `750,000 mm` within `< 0.01 µm` across Perspective/Ortho/Oblique/Far-Iso views (`0.13 µs/ray` on 29,844 tris) | `crates/hainbuch-app/src/viewport/{camera,bvh,picking}.rs` |
| **Interactive Measure, Hole Placement & Section Mapping** | `MeasurePick::point_mm_f64` + `measure_picks_delta_mm`, `PendingFeatureCmd` `f64` plane/point projection, `SectionViewManager` `f64` offset/cap/face/edge mapping | Preserves `1 µm` face/edge deltas in `record_measure_pick`, `HoleWizard` plane & unsnapped local UV projection, and boolean section face/edge back-mapping at `250 m` & `750 m` | `app.rs`, `dialogs.rs`, `feature_cmd.rs`, `section_view.rs`, `property_manager.rs` |
| **Assembly Viewport BLAS/TLAS Picking & Nested Leaf Chains** | `AssemblyLeafRenderData` (`local_mesh` + exact composed `f64` 4×4 `world_transform_f64` incl. Householder mirror) + `AssemblyBvh` (shared `MeshBvh` BLAS + `AabbF64` TLAS) + `AssemblyFacePick::{hit_point_mm_f64, face_anchor_mm_f64, precision}` | Distinguishes and measures `1 µm` steps across `0 / 250 / 750 m`, direct, 2-level nested, rotated, mirrored, occluded, and far-separated (`0 m` + `750 m`) subassembly children (`< 0.05 µm` step error, `0.0000 µm` max hit error; `0.9 µs` p50 / `1.6 µs` p95 on 2,000 real OCCT instances / 650k tris) | `crates/hainbuch-core/src/assembly.rs`, `crates/hainbuch-app/src/viewport/bvh.rs`, `crates/hainbuch-app/src/workspaces/assembly.rs` |
| **Metrology (`cad_measure`)** | Analytical OCCT + `FaceInfo::centroid_world_f64()` | Sub-micron face-to-face / coaxial / plane-distance accuracy independent of world offset | `crates/hainbuch-agent/src/session.rs` |
| **STEP / IGES / DXF / CAM Export** | Native `f64` B-Rep & CNC coordinates | Full `f64` export; G-code formatted to `0.001 mm` (`1 µm`) | `crates/hainbuch-kernel`, `crates/hainbuch-cam`, `crates/hainbuch-drawing` |
| **FEM (CalculiX / Tet4 & Tet10)** | `f64` Gmsh mesh & CalculiX `.inp` nodes | `f64` nodal coordinates; verified via `FemIntegrityCertificate` | `crates/hainbuch-fem` |

## 4. Automated Verification Gates

The precision invariants above are enforced continuously by automated regression tests:

- **`end_to_end_floating_origin_tessellation_preserves_1_micron_detail_at_1m_mm`** (`crates/hainbuch-agent/src/render.rs`): Proves raw `f32` collapses a `1 µm` OCCT B-Rep step at `[500,000, 900,000, -750,000] mm` while `local_positions` preserves it within `< 0.01 µm`.
- **`floating_origin_preserves_projected_vertices_and_face_centroids_at_250m`** (`crates/hainbuch-agent/src/render.rs`): Verifies exact 2D projected vertex coordinate invariance (`< 0.01 px`), exact `1 µm` separation of `FaceInfo::centroid_world_f64()`, and identical face-ID badge annotation coordinates between `[0, 0, 0]` and `[250,000, 250,000, -250,000] mm`.
- **`bvh_floating_origin_picking_distinguishes_1um_step_at_750m`** (`crates/hainbuch-app/src/viewport/bvh.rs`): Proves `MeshBvh::raycast_f64` and `MeshBvh::raycast_rel` distinguish the `1 µm` step face from the base face with exact hit-depth separation at `[500,000, 900,000, -750,000] mm`.
- **`pick_mesh_bvh_floating_origin_picks_1um_step_at_250m`** (`crates/hainbuch-app/src/viewport/picking.rs`): Verifies end-to-end camera picking, `PickPrecision::FloatingOriginF64`, and `< 0.01 µm` `hit_point_mm_f64` Z separation on a `1 µm` step at `250,000 mm`.
- **`analytical_screen_ray_rel_f64_matches_matrix_and_preserves_sub_micron_at_750m`** (`crates/hainbuch-app/src/viewport/camera.rs`): Proves analytical `screen_ray_rel_f64` matches an independent `DMat4::inverse` reference to `< 1e-11` (avoiding `f32` `Mat4::inverse` `~1e-5` far/near conditioning drift) and round-trips `1 µm` separation at `750 m` across 4 views/distances.
- **`end_to_end_1um_step_at_250m_and_750m_across_perspectives_measure_and_edge_midpoints`** (`crates/hainbuch-app/src/viewport/picking.rs`): Verifies `1 µm` face hits, `hit_point_mm_f64`, `hit_t_mm`, production `build_measure_pick` + `measure_picks_delta_mm` + `format_length_measure`, and edge picking + `EdgeInfo::midpoint_world_f64()` measurement at both `250 m` and `750 m` across Front Perspective, Front Orthographic, Oblique 3D, and Far Isometric views.
- **`ref_planes_and_marquee_preserve_1um_precision_at_250m_and_750m`** (`crates/hainbuch-app/src/viewport/picking.rs`): Verifies `pick_ref_planes_all` distinguishes two parallel `1 µm`-spaced work planes in exact `t_mm` and `hit_point_mm_f64`, `pick_sketch_plane_target` resolves border/solid depth tie-breaks in `f64`, and floating-origin `pick_marquee` (Window & Crossing) isolates faces/edges at `250 m` & `750 m`.
- **`oblique_edge_picking_is_perspective_correct_near_clipped_and_ortho_exact_at_0m_250m_750m`** (`crates/hainbuch-app/src/viewport/picking.rs`): Verifies perspective-correct homogeneous rational interpolation (`s = (f * w0) / ((1 - f) * w1 + f * w0)`) on 9×-depth-ratio receding edges at `0 m`, `250 m`, and `750 m` (`< 1 µm` error vs `48.66 mm` linear-`frac` error), orthographic `s == f` equivalence, near-plane clipping with behind-camera endpoints, and front-endpoint selection on view-aligned edges.
- **`edge_occlusion_rejects_hidden_1um_step_and_thin_wall_edges_while_preserving_visible_rims_and_provenance`** (`crates/hainbuch-app/src/viewport/picking.rs`): Verifies direct parallax-free `f64` visibility raycasting rejects occluded `1 µm` step seams and thin-wall back edges at `250 m` & `750 m`, keeps curved circular rims pickable 4 px off-center while rejecting occluded back rims, and separates `RayPick::{face_hit, edge_hit, primary_kind}` provenance cleanly.
- **`legacy_f32_mesh_fallback_picks_safely_and_reports_degraded_precision`** (`crates/hainbuch-app/src/viewport/picking.rs`): Proves meshes lacking `local_positions`/`local_edge_positions`/`centroid_f64`/`midpoint_f64` still pick and marquee-select without panicking, honestly report `PickPrecision::LegacyWorldF32`, and do not claim sub-micron fidelity where raw `f32` collapses the `1 µm` step.
- **`hole_placement_preserves_1um_offset_and_local_coords_at_250m_and_750m`** (`crates/hainbuch-app/src/commands/feature_cmd.rs`): Verifies `HoleWizard` face plane selection, exact unsnapped local UV projection (`1 µm` X separation), and `hole_center_world()` (`f64`) at `250 m` & `750 m`.
- **`section_view_mapping_preserves_1um_step_faces_and_edges_at_250m_and_750m`** (`crates/hainbuch-app/src/viewport/section_view.rs`): Verifies `f64` cap-face detection, cap rejection, exact `1 µm` step face & edge back-mapping at `250 m` & `750 m`, plus safe legacy-mesh fallback.
- **`transform_local_mesh_to_world_and_assembly_pick_preserve_1um_f64_at_250m`** (`crates/hainbuch-app/src/workspaces/assembly.rs`): Verifies `f64` assembly pose transforms preserve `centroid_f64`, `midpoint_f64`, `local_positions`, and `local_edge_positions` at `250 m`.
- **`v19_6_nested_subassembly_preserves_leaf_f64_transforms_edges_and_far_children_1um_step`** (`crates/hainbuch-core/src/assembly_tests.rs`): Proves Full and LDR nested rotated/mirrored subassemblies with far-separated children (`0 m` + `750 m`) retain per-leaf `f64` transforms, `edges`, consistent `face_id_offset`, pure-LDR `infer_mate_from_picked_faces`, and exact `1.000 µm` step geometry.
- **`assembly_bvh_1um_step_precision_at_0m_250m_750m_direct_nested_rotated_mirrored_and_far_children`**, **`assembly_bvh_occluded_distractor_multi_component_ray_and_invalidation_matrix`**, **`assembly_bvh_real_example_hainbuch_toplus_mini_65_evo_pro_hcasm_workflow`**, and **`assembly_bvh_2000_rendered_instances_benchmark_baseline_vs_candidate`** (`crates/hainbuch-app/src/workspaces/assembly_bvh_lab.rs`): Verify `< 1 µm` true ray-hit & measurement accuracy, explicit hit-vs-anchor separation, full cache invalidation/refit, real 7-part chuck workflow, and 2,000-instance BLAS/TLAS speedup (`1.6 µs` p95, `0.0000 µm` max hit error).

## 5. Legacy Fallbacks & Explicitly Bounded Limitations

To avoid unproven precision claims, the following boundaries remain explicitly documented:

- **Legacy Global-`f32` Meshes (`PickPrecision::LegacyWorldF32`)**: Deserialized or synthetic `RenderMesh` instances without `local_positions` / `local_edge_positions` / `centroid_f64` / `midpoint_f64` remain safely pickable without panics, but are bounded by IEEE-754 `f32` world quantization (`15.625 µm` ULP at `250 m`, `62.5 µm` at `750 m`). Both `RayPick` and `MeasurePick` propagate `PickPrecision::LegacyWorldF32` explicitly, and the Measure dialog warns when measuring a legacy mesh beyond `1,000 mm`.
- **Interactive Grid Snapping**: `HoleWizard::place_hole_point` intentionally snaps interactive clicks to `0.5 mm` (`0.1 mm` with Alt); unsnapped projection (`project_world_onto_plane_exact`) and the resolved plane `offset_mm` preserve `f64` precision.
- **Screen-Space Input & GPU Uploads**: Viewport cursor coordinates `(u, v)` are `f32` in `[0, 1]` (corresponding to `~1.2 nm` per ULP across a `20 mm` FOV), and GPU vertex/edge buffers upload camera-relative `f32` offsets (`local_positions`). For very large single parts whose own bounding-box extent exceeds `~10,000 mm` around `origin_offset_mm`, `local_positions` (`f32`) still incurs local `f32` ULP (`~0.5 µm` at `5 m` from the part's own center).
- **Assembly Viewport Legacy Fallback & Non-Orthogonal Matrices**: `AssemblyBvh` preserves full `f64` precision for all floating-origin leaf instances (`PickPrecision::FloatingOriginF64`) across orthogonal SE(3) rigid poses and Householder mirror reflections (`det = ±1`); legacy global-`f32` assembly meshes lacking `local_positions` remain safely pickable and explicitly report `PickPrecision::LegacyWorldF32`.
