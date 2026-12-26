# Hainbuch CAD — End-to-End Numerical Precision Budget

This document defines the binding numerical precision architecture and error budget across the full Hainbuch CAD data path — from analytical OpenCASCADE B-Rep modeling through tessellation, GPU/headless rendering, BVH/edge picking, metrology, FEM, and CNC/CAM export.

## 1. End-to-End Pipeline Architecture

```text
OCCT B-Rep Kernel (f64 world coordinates, mm)
        │
        ├── Mass Properties & Analytical Queries (f64)
        │     • BRepGProp::VolumeProperties / SurfaceProperties -> f64
        │     • FaceInfo::centroid_f64 (exact gp_Pnt in f64)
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
              ├── Interactive BVH & Edge Picking (crates/hainbuch-app/src/viewport/bvh.rs, picking.rs)
              │     • MeshBvh builds AABBs and triangles in mesh-local space (local_positions)
              │     • Ray origin shifted in f64 into mesh-local space before f32 traversal
              │     • Screen-space edge picking projects local_edge_positions via FloatingOriginFrame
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
| **Face Metadata / Centroids** | `FaceInfo::centroid_f64: Option<[f64; 3]>` | Full IEEE `f64` (`< 10⁻⁹ µm` at 250 m) | `FaceInfo::centroid_world_f64()` (`hainbuch-kernel/src/lib.rs`) |
| **Headless Renderer** | `f64` anchor + `position_relative_to_f64` + `centroid_world_f64` | Projected vertex & face-centroid invariance `< 0.01 px` between origin and `250,000 mm` | `crates/hainbuch-agent/src/render.rs` |
| **Desktop `wgpu` Viewport** | `OrbitCamera::target_f64` + `FloatingOriginFrame` + `local_positions` | Zero GPU vertex/edge jitter up to `10⁸+ mm` world offset | `crates/hainbuch-app/src/viewport/{camera,renderer}.rs` |
| **Interactive BVH & Edge Picking** | Mesh-local `MeshBvh` (`local_positions`) + `f64` ray-origin shift | Distinguishes `1 µm` (`0.001 mm`) B-Rep step faces & exact depth at `750,000 mm` | `crates/hainbuch-app/src/viewport/{bvh,picking}.rs` |
| **Metrology (`cad_measure`)** | Analytical OCCT + `FaceInfo::centroid_world_f64()` | Sub-micron face-to-face / coaxial / plane-distance accuracy independent of world offset | `crates/hainbuch-agent/src/session.rs` |
| **STEP / IGES / DXF / CAM Export** | Native `f64` B-Rep & CNC coordinates | Full `f64` export; G-code formatted to `0.001 mm` (`1 µm`) | `crates/hainbuch-kernel`, `crates/hainbuch-cam`, `crates/hainbuch-drawing` |
| **FEM (CalculiX / Tet4 & Tet10)** | `f64` Gmsh mesh & CalculiX `.inp` nodes | `f64` nodal coordinates; verified via `FemIntegrityCertificate` | `crates/hainbuch-fem` |

## 4. Automated Verification Gates

The precision invariants above are enforced continuously by automated regression tests:

- **`end_to_end_floating_origin_tessellation_preserves_1_micron_detail_at_1m_mm`** (`crates/hainbuch-agent/src/render.rs`): Proves raw `f32` collapses a `1 µm` OCCT B-Rep step at `[500,000, 900,000, -750,000] mm` while `local_positions` preserves it within `< 0.01 µm`.
- **`floating_origin_preserves_projected_vertices_and_face_centroids_at_250m`** (`crates/hainbuch-agent/src/render.rs`): Verifies exact 2D projected vertex coordinate invariance (`< 0.01 px`), exact `1 µm` separation of `FaceInfo::centroid_world_f64()`, and identical face-ID badge annotation coordinates between `[0, 0, 0]` and `[250,000, 250,000, -250,000] mm`.
- **`bvh_floating_origin_picking_distinguishes_1um_step_at_750m`** (`crates/hainbuch-app/src/viewport/bvh.rs`): Proves `MeshBvh::raycast_f64` and `MeshBvh::raycast_rel` distinguish the `1 µm` step face from the base face with exact hit-depth separation at `[500,000, 900,000, -750,000] mm`.
- **`pick_mesh_bvh_floating_origin_picks_1um_step_at_250m`** (`crates/hainbuch-app/src/viewport/picking.rs`): Verifies end-to-end camera `FloatingOriginFrame::screen_ray_rel` + `pick_mesh_bvh` face selection on a precision part at `250,000 mm`.
