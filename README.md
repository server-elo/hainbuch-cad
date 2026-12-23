# Hainbuch CAD

[![Cross-Platform CI](https://github.com/server-elo/hainbuch-cad/actions/workflows/ci.yml/badge.svg)](https://github.com/server-elo/hainbuch-cad/actions/workflows/ci.yml)
[![Cross-Platform Release](https://github.com/server-elo/hainbuch-cad/actions/workflows/build-windows.yml/badge.svg)](https://github.com/server-elo/hainbuch-cad/actions/workflows/build-windows.yml)
[![License: MIT OR Apache-2.0](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue.svg)](LICENSE-MIT)

Cross-platform parametric 3D mechanical CAD application (**v17.9.0**) built in **Rust** + **OpenCASCADE Technology (OCCT)** + **`wgpu` / `egui`** (native **Metal** on macOS, **DirectX 12 / Vulkan** on Windows, **Vulkan** on Linux), featuring **Certified STEP AP242 PMI `FaceSignature` Stale-ID Defense (`sync_pmi_bindings()`, `StepPmiBindingSource::VerifiedFaceSignature`, full `StepPmiExportReport`), Precision Geometric TNP Completeness (`<= 0.25 mm` centroid cap, normal & area checks, mandatory fingerprints), True 3D Trilinear FEM Volume Probe Interpolation + 4-Grid Local Stress-Probe GCI Verification, and a 10-Component Industrial Mechanical CAD Reference Laboratory (`industrial_cad_lab`, `val17`, `bench45`)**, **Geometry & Numerical Excellence + Sparse Multi-Solver Architecture** (**Exact `O(nnz(R))` Local Component DOF Propagation & `ComponentDofStatus::Unverified` for `rem > 64` + Bounded Work-Stealing Worker Pool (`<= 16`) + Block-Sparse Jacobian + RCM Sparse LDLT + Incremental Row-Sparse Givens QR + 3D AABB BVH Broad-Phase Assembly Solver solving 1,000 mated parts in `3.09 ms` P50**, **Unified Sketch `BranchPolicy` (`preserve | allow_explicit_flip | explore_alternatives` with original-branch comparison) + Hybrid Condition-Aware Sparse `LDL^T` / Orthogonal Row-Sparse Givens QR Sketch Solver solving 1,000 coupled constraints in `2.43 ms` P50**, **Exact Analytical OCCT G0/G1/G2 Surface Continuity & Local B-Rep Tolerance Audit (`audit_surface_continuity()`) + Geometry Quality Engine (`OperationQualityReport`, binary-search `find_max_fillet_radius()` diagnostics, Shell/Boolean watertight atomic rollback)**, **Cache 2.0 True Zero-Copy `rebuild_shared_mesh()` (`7.0 µs` P50 `Arc<RenderMesh>` share), byte-budgeted prefix eviction, DAG `detect_cycles()`/`affected_downstream()` & trailing non-solid fast path**, **Fail-Closed TNP 3.0 Deleted-Edge Guard & 1,000× Scale-Invariant Dimensionless Face/Edge Fingerprints**, **FEM 6-DOF 3D Moment Equilibrium (`Tet4`/`Tet10`/`Hex8`), Mandatory 4-Grid Verification Gate & `FemVerificationLevel`**, **GPU Camera-Relative Floating-Origin Precision**, and an **Automated 6-Suite CAD Quality Laboratory (`cad_quality_lab`, incl. 4-bar closed kinematic loop, differential sparse-vs-dense tests & nightly fuzz harness)**), **Evidence-Driven Engineering Trust & Numerical Integrity Architecture** (**`EngineeringEvidenceGraph` with orthogonal SHA-256 input/model provenance, selective DAG invalidation & incremental reuse, separated immutable `solver_verdict` + `PhysicalValidationRecord`, full-payload SHA-256 + RFC 2104 HMAC-SHA256 signatures, unified `evaluate_release` policy gates, `UncertaintyBudget`, `ModelAssumption`s & `graph_certificate_sha256`**, **10-discipline Independent Numerical Validation Laboratory (`val01`–`val17`)**, **Geometry & Topology Regression Corpus (`corpus01`–`corpus07`, 1,000-mutation parametric/TNP stress)**, **Unified Transactional `CommandEngine` with strict warm-cache rollback isolation across Desktop, Web `POST /api/command`, CLI & MCP**, **Uncertainty-Aware Multi-Corner & True Pareto-Frontier Precision Workholding Optimizer**, **cooperative `JobContext` solver & subprocess cancellation**, **persistent TNP-bound FEM `BoundaryReference`s**, **policy-based TNP edge resolution**, **strict CFD input validation & local/cumulative mass-continuity `ConservationStatus` gates**, **durable `fsync` + rotating `.prev` unified session autosave**, **pre-solve DOF/RAM-budgeted adaptive 3-grid/4-grid Richardson/GCI FEM mesh convergence with configurable GCI limits & stress-singularity detection**, and **typed physical units + coupled `EngineeringScenario` guard-band verification**), **Next-Level Precision Engineering Engines** (**nonlinear clamping force & operating-envelope curve with contact series radial stiffness, physically re-evaluated DIN 6386 shop-floor curve calibration with parameter uncertainties, cryptographically SHA-256-verified manufacturer RPM limits, friction uncertainty & Lamé hollow-workpiece elasticity**, **2-stage 3D ray-cast + analytical B-Rep local wall-thickness & minimum-ligament map with explicit `Unmeasured` coverage & B-Rep disproof gates**, **coupled 4-DOF anisotropic & damped gyroscopic rotordynamics with complex elliptical 1X orbit frequency response & explicit singular-resonance detection**, **3D statistical TIR Monte-Carlo with 95% upper confidence bounds, ISO 22514-2 quantile Cpk & sensitivity ranking**, **BVH-accelerated CMM / 3D-scan point-cloud vs. CAD inspection with ISO 5459 Datum A+B alignment, SO(3) Kabsch/Point-to-Plane ICP & ISO 14253-1 GUM guard bands**, and **Residual-Homotopy branch-preserving 2D Sketch solver (`solve_with_policy` / `solve_transactional`) with typed `ConflictAnalysis` MUS localization**), **4 Cleanly Separated Engineering Studio Labs** (**Metrology & Balancing Lab**, **CalculiX `ccx` Multi-Body Contact & 360° „Angst-Toleranzen“ Lab** with **bundled Gmsh + CalculiX `ccx`**, **OpenFOAM CFD KSS/Chip/Windage Lab**, and **Closed-Loop Parametric Part & Workholding Optimizer** with 2-plane ISO 21940-11 dynamic auto-balancing & KSS flush channel drilling), OCCT `BRepTools_History` Topological Naming & Interactive TNP Repair Wizard, **Industrial Mesh Quality Engine (`BRepTools::Clean` live re-tessellation, STL coplanar unification, watertightness/volume audit & Triangle Wireframe Overlay)**, **Exact OCCT 3×3 Inertia Tensor & ISO 1940-1 / ISO 21940-11 2-Plane Dynamic Rotor Balancing**, **Live 3D B-Rep ISO 1101 Runout (`TIR`) & ISO 14253-1 Guard-Band GD&T Metrology (`PASS / FAIL / NOT_VERIFIED` with GUM chordal-sag uncertainty & adaptive metrology tessellation)**, **ISO 2768-1/2 & 1D Worst-Case/RSS/`Cpk` Tolerance Stack-Up**, Structural Weldments (DIN/EN `IPE`/`HEA`/`SHS`/`RHS`/`L`/`Tube` mitered frames + Saw Cut List), **DIN 2605 3D Pipe Routing** (`DN15`–`DN100` hollow bent pipes + CNC YBC Bend Schedule), Variable-Radius Fillets & Multi-Thickness Shells, **Persistent SHA-256 Disk Mesh Cache & Lightweight Large-Design-Review (LDR) Assembly Mode**, live **GPU-Instanced 3D Assembly Rendering with Dynamic PBR (`metalness`/`roughness`), 6-Plane Frustum Culling & Coarse LOD**, **Built-in Git-PDM Revision Manager & 1-Click Visual 3D Geometric Revision Diff Viewport** (Green=Added, Red=Removed, Gray=Unchanged), live **GPU Zebra-Stripe ($G^1/G^2$) & Surface Curvature Analysis Shaders**, live **3D MBD PMI Viewport Overlay**, **Interactive 3D Face-Pick Mating**, **Assembly Configurations** & **Top-Down In-Context Assembly References**, sub-micron `BRepBndLib::AddOptimal` mass/envelope calculations, transactional 2D/3D sketching (ellipses, B-splines & 3D sketches), DIN 6935 sheet metal (**Edge Flanges, 180° Hems & Z-Step Jogs** with flat-pattern Laser-DXF export), direct B-Rep & Pro Surfacing (**`GuideLoft`**, **`CurveDrivenPattern`**, **`ProjectCurveOnFace`**, **`G1`-tangent `BoundaryPatchG2`**, `SurfaceTrim`, `SurfaceExtend`, `SurfaceKnit`, `RuledSurface`, `ThickenSurface`, `FillPatch`), 3D text engraving, ISO 286-1:2010 fit engineering, ISO 216 multi-sheet WYSIWYG technical drawings (A4–A0, **3D-associative dimensions**, **auto-centerlines & bolt-circle pitch circles**, **ISO 2553 weld symbols**, detail/auxiliary views, **Offset Sections / Stufenschnitte**, **Broken Views / Bruchansichten**, hole tables, all 12 ISO-GPS GD&T symbols), flexible assemblies & parametric DIN/ISO toolbox, conformal Tet4/Tet10 Static, Modal, 3D Thermal, **Coupled 3D Thermo-Mechanical**, **Nonlinear J2 Elastoplasticity**, **Large-Deformation Total-Lagrangian `NLGEOM`**, **N-Body Coulomb Frictional Assembly Contact FEM** & Linear Buckling FEM (NAFEMS- & CalculiX-cross-verified), **Native OCCT XCAF STEP AP242 Semantic PMI**, **3MF** additive manufacturing & **URDF** robotics exports, 2.5D/3-axis/3+2 CAM, an industrial **Engineering Verification & Benchmark Suite**, live **MMGS (mm) / IPS (Inch)** & **DE / EN** UI switching, an offline Web CAD server, and a first-class AI-agent automation platform (`hainbuch-mcp --connect` with **36 MCP tools** & `hainbuch-cli`).

> **Companion CAM Repository:** For standalone dedicated CAM workflows, see **[hainbuch-cam](https://github.com/server-elo/hainbuch-cam)**.

---

## What's New in v17.9.0 (Certified PMI `FaceSignature` Stale-ID Defense, Precision TNP Completeness, True 3D Trilinear FEM Probe Interpolation & 4-Grid Local Stress Verification + 10-Component Industrial CAD Reference Lab — `industrial_cad_lab`, `val17`, `bench45`, Exact 36 MCP Tools)

- **Certified STEP AP242 PMI Stale-ID Defense & Full Report Propagation (`naming.rs`, `drawing.rs`, `document.rs`, `session.rs`, `app.rs`, `manager_tabs.rs`):** Adds `target_face_signature: Option<FaceSignature>` (`FaceSignature::matches_live_face()`), `PartDocument::sync_pmi_bindings()` (auto-upgrades numeric face IDs to TNP + geometric signature and prunes stale IDs on rebuild), rejects bare unverified numeric face IDs in `strict_bindings = true` mode, rejects stale mismatched face IDs even in non-strict mode, returns full `StepPmiExportReport` from `export_step_ap242_with_pmi()`, and surfaces bound/unbound PMI counts directly in the Desktop UI toast.
- **Precision Geometric TNP Completeness (`tnp.rs`, `document.rs`):** Missing `TnpGeometryFingerprint` entries are now reported as explicit completeness failures (never silently skipped), centroid drift is capped tightly at `clamp(0.1% * L_char, 0.001..=0.25) mm` (vs. `10 mm` at 1 m), and normal alignment (`dot >= 0.995`) + relative area (`<= 5%`) are strictly verified.
- **True 3D Trilinear FEM Volume Probes & 4-Grid Local Stress-Probe GCI (`fem.rs`):** Evaluates 3D `probe_points_mm` directly from the solved 3D FEM volume field via exact trilinear Hex8 cell interpolation (eliminating coarse 8-vertex display-mesh singularity pollution) and enforces strict 4-grid exact GCI-band verification across every configured 3D stress probe (`gci_probe_stress_fine_pct`, `fourth_grid_stress_relative_error_pct`, `fourth_grid_probe_stress_verified`).
- **10-Component Industrial Mechanical CAD Reference Lab (`industrial_cad_lab.rs`, `val17`, `bench45`):** Validates end-to-end mechanical workflows across stepped CNC spindle shafts, resized bearing housings, direct-edited imported STEP valve blocks, NURBS `GuideLoft`/`BoundaryPatchG2`/variable-fillet continuity, DIN 6935 sheet-metal enclosures, 5-variant CSV design-table part families, DIN 2605 bent pipes + $C^2$ helical springs, kinematic motion studies, DIN/EN weldments, and closed-loop 4-grid probe-stress FEM.

---

## What's New in v17.8.0 (Verified STEP AP242 Semantic PMI Face Bindings, Strict 4-Grid FEM Displacement + Strain-Energy Exact GCI Band & Bijective Multi-Op TNP Completeness — `val16`, `bench44`, Exact 36 MCP Tools)

- **Verified STEP AP242 Semantic PMI Face Bindings (`drawing.rs`, `occt_bridge.cpp`, `session.rs`, `mcp.rs`, `manager_tabs.rs`, `pmi_overlay.rs`):** Adds persistent optional `target_face_id` and `tnp_face_key` bindings to `DatumTag` and `GdtCallout` across `.hcad`, DimXpert, 3D PMI overlay, and MCP (`cad_drawing_annotate` / `cad_export`). Eliminates arbitrary round-robin (`idx % len`) and silent `face_id == 0 -> Face #1` fallbacks via `export_step_ap242_with_pmi_verified()` with explicit `StepPmiBindingSource` provenance (`ExplicitTnp | ExplicitFaceId | SemanticMatch | Unbound`) and OCCT `BRepAdaptor_Surface` surface-type compatibility validation.
- **Strict 4-Grid FEM Displacement + Strain-Energy Exact GCI-Band Verification (`fem.rs`):** Extends `DiscretizationEstimate` with `fourth_grid_energy_relative_error_pct` and requires the independent 4th grid to land strictly inside the exact 3-grid Richardson GCI band and advance monotonically for **both** displacement and strain energy (removes the old `||` bypass and `1.5%` floor).
- **Bijective & Geometric TNP Completeness + Multi-Op Pattern Collision Fix (`tnp.rs`, `eval.rs`, `document.rs`):** Replaces `face_id_to_key.len() >= face_count` count checks with `TnpRegistry::verify_completeness()` / `completeness_issues()` checking exact `1..=face_count` bijection, reverse symmetry, non-`Unknown` roles, and live mesh surface/centroid agreement — and fixes the real P0 multi-op key collision in `propagate_operation()` where sequential sub-ops of `CircularHolePattern` / patterns previously aliased all hole faces onto one `TnpFaceKey`.

---

## What's New in v17.7.1 (Hardening & End-to-End Wiring Polish — Warm Command Baseline, Active TNP 3.0 Evaluator, End-to-End GPU Floating-Origin, CAM Tri-Dexel & Stage-3 Workholding, Exact 36 MCP Tools)

- **Warm Command Baseline & Strict Homotopy Abort (`document.rs`, `command_engine.rs`, `hainbuch-sketch`):** Replaces the per-edit cold baseline rebuild in `execute_domain_command_with_cache()` with `O(1)` warm-cache error counting (`PartDocument::cached_error_count()`), fixes `egui` Latin-1 tofu glyphs (`⚠` -> `[!]`) in `sketch_2d.rs`, and aborts residual homotopy cleanly when the minimum `dt <= 1/64` step fails to converge.
- **Active TNP 3.0 Evaluator & Real `OperationQualityReport` (`eval.rs`, `document.rs`):** Wires dimensionless TNP 3.0 fingerprint tie-breaking directly into `resolve_faces_for_feature`, `resolve_planar_face_frame_for_feature`, and `MidplaneBetweenFaces` (strictly fail-closed on `Missing` & symmetric splits), extends quality auditing + atomic rollback to Booleans and Chamfers, and computes real `tnp_complete` coverage.
- **End-to-End GPU `FloatingOriginFrame`, CAM Tri-Dexel & Stage-3 Workholding (`camera.rs`, `renderer.rs`, `workspaces/assembly.rs`, `cam.rs`, `workholding.rs`):** Adds `f64` `OrbitCamera::set_target_f64()` and wires `fo.view_proj_rel` / `fo.eye_rel` / `f64`-shifted instance matrices, frustum culling, LOD boxes, and edge meshes directly into wgpu assembly rendering; simulates CAM roughing (`t_rough`) and rest-finishing (`t_fin`) sequentially with their true tool envelopes against the finish-part floor keep-out zone; derives Stage-3 workholding clamping parameters from the actual built Stage-3 B-Rep via `infer_clamping_config_from_part()`.

---

## What's New in v17.7 (Geometry & Numerical Excellence: Exact Local Assembly DOFs, Bounded Worker Pool, Fail-Closed TNP Edges, Strict 4-Grid FEM Gate, Hybrid Sparse-QR Sketch Solver, OCCT G0/G1/G2 Continuity Audit & Zero-Copy Mesh Share — `val15`, `bench43`, `qlab06`, Exact 36 MCP Tools)

- **Exact Local Component DOFs (`rem > 64`) & Bounded Work-Stealing Pool (`assembly.rs`, Desktop UI):** Eliminates false `FullyConstrained` classification on coupled movable parts (`x_A - x_B = 0`) in large nullspaces via `O(nnz(R))` reverse dependency propagation (`SparseGivensQr::movable_coordinates()`), introduces `ComponentDofStatus::Unverified` through the Desktop DOF table, and replaces unbounded per-cluster thread spawning with a bounded work-stealing pool (`<= 16` threads) that cuts 1,000-part assembly solve latency by **27%** (`3.09 ms` P50).
- **Fail-Closed TNP Deleted-Edge Guard & 1,000× Scale-Invariant Fingerprints (`tnp.rs`):** Prevents edge hijacking when neither adjacent face split (deleted `intersection_index` strictly returns `Missing`), adds `TnpEdgeFingerprint` + dimensionless 5-factor face/edge scoring (`d / L_char`, relative area, `adjacency_hash`, normal/tangent angle) verified across `2 mm` micro-parts to `2,000 mm` machine beds.
- **Mandatory 4-Grid FEM Verification Gate & `FemVerificationLevel` (`fem.rs`):** Adds explicit `FemVerificationLevel::{Unverified, NumericalConvergence, ThreeGridVerified, FourGridVerified, IndependentlyValidated}` and `require_4grid_verification`; any failed 4th-grid check (`fourth_grid_verified == Some(false)`) now unconditionally blocks `ConvergenceVerdict::Converged`.
- **Original-Branch Sketch Verification & Hybrid Orthogonal Sparse-QR (`hainbuch-sketch`):** `ExploreAlternatives` evaluates branch flips strictly against the unmodified original sketch (`count_branch_flips_vs`); a pivot-spread conditioning gate (`> 1e10`) seamlessly switches ill-conditioned large sketches (`nc > 80`) from normal equations to orthogonal Row-Sparse Givens QR (`solve_damped_sparse_qr`), eliminating `J^T J` condition squaring without dense matrix allocation.
- **OCCT G0/G1/G2 Continuity Audit, Watertight Boolean Rollback, True Zero-Copy `rebuild_shared_mesh` & Expanded Quality Lab (`occt_bridge.cpp`, `hainbuch-kernel`, `eval.rs`, `document.rs`, `qlab06`, `val15`, `bench43`):** Adds `BrepSolid::audit_surface_continuity()` measuring exact dihedral angles, mean/Gaussian curvature jumps, 3D edge gaps, and local vertex/edge/face tolerances; enforces `num_solids > 0 && num_faces > 0` atomic Boolean rollback; adds `PartDocument::rebuild_shared_mesh()` delivering warm `Arc<RenderMesh>` hits in **`7.0 µs` P50** with zero OCCT or vertex cloning; adds 4-bar closed kinematic loop, differential sparse-vs-dense tests, and an opt-in 1,000-step fuzz harness (`qlab_nightly_`).
- **Measured `--release` Benchmarks (Apple M1 Max, macOS 26.4 arm64, `--test-threads=1`):**
  - **Zero-Copy `rebuild_shared_mesh` warm hit (`O(1)` `Arc` share):** **`P50 = 0.0070 ms` (`7.0 µs`)** | `P95 = 0.0085 ms` | `P99 = 0.0266 ms`
  - **1,000-mated-component 3D assembly (bounded work-stealing pool):** **`P50 = 3.09 ms`** (**27% faster than v17.6**) | `P95 = 3.51 ms` | `P99 = 3.51 ms`
  - **1,000-constraint single coupled 2D sketch (`BranchPolicy::Preserve`):** **`P50 = 2.43 ms`** | `P95 = 2.65 ms` | `P99 = 2.65 ms`
  - **1,000-box 3D AABB BVH broad-phase (2,700 exact pairs):** **`P50 = 0.243 ms`** | `P95 = 0.378 ms` | `P99 = 0.382 ms`
  - **Warm Cache 2.0 `rebuild_incremental`:** **`P50 = 0.839 ms`** | `P95 = 1.079 ms` | `P99 = 1.115 ms`; trailing non-solid fast path: **`P50 = 1.563 ms`**; OS RSS delta: **`+5.44 MiB`**.

---

## What's New in v17.6 (Core Hardening, Sparse Assembly & Sketch Solvers, Unified BranchPolicy, Cache 2.0, Geometry Quality Engine, TNP 3.0, FEM 6-DOF Moment & 4-Grid Verification, GPU Floating-Origin & Automated CAD Quality Lab — `val14`, `bench42`, `cad_quality_lab`, Exact 36 MCP Tools)

- **Sparse 6-DOF Assembly Kinematics Solver & Hierarchical 3D BVH Broad-Phase (`assembly.rs`):** Replaces the dense $O(N^3)$ assembly solver with connected-component DSU clustering (parallelized across independent clusters), adaptive characteristic length `l_char_mm`, O(M) local 2-body block-sparse Jacobians (`<= 12` nonzeros/row), RCM-reordered Sparse `LDL^T` (`n_vars > 24`), incremental row-sparse Givens QR (`n_vars > 120`, zero dense $N\times N$ allocation), and hierarchical 3D AABB BVH broad-phase collision queries (`query_assembly_broadphase_pairs`).
- **Unified Sketch `BranchPolicy` & 1,000-Constraint Sparse Sketch Solver (`hainbuch-sketch`, MCP, Web & Desktop):** Introduces `BranchPolicy::{Preserve, AllowExplicitFlip, ExploreAlternatives}` with `solve_with_policy()`, routes `solve_transactional()` through `BranchPolicy::Preserve` by default (preventing silent mirror inversions across all entry points), adds RCM-reordered Sparse `LDL^T` + row-sparse Givens QR for large coupled sketch components (`nc > 80`), and wires `BranchPolicy` controls & amber flip-warning badges into Desktop Sketcher, Web `/api/sketch/solve` + `/api/sketch/op`, and MCP `cad_edit_sketch`.
- **Geometry Quality Engine, Cache 2.0, TNP 3.0, FEM 6-DOF Moment & 4-Grid Verification, GPU Floating-Origin & Windows CI Fix (`hainbuch-kernel`, `eval.rs`, `dag.rs`, `document.rs`, `tnp.rs`, `fem.rs`, `wall_thickness.rs`, `camera.rs`, `renderer.rs`):** Adds `OperationQualityReport`, binary-search `BrepSolid::find_max_fillet_radius()` diagnostics on failed fillets, Shell self-intersection pre-validation & atomic rollback, Cache 2.0 (`Arc<RenderMesh>` zero-copy, byte-budgeted prefix eviction, DAG `detect_cycles()`/`affected_downstream()`, trailing non-solid fast path), TNP 3.0 multi-factor geometric fingerprints (strict fail-closed on deleted keys), full 6-DOF static force + 3D moment equilibrium across Tet4/Tet10/Hex8, non-circular independent 4-grid Richardson verification, camera-relative `FloatingOriginFrame` eliminating `f32` GPU jitter at `100,000+ mm`, and a 60° opposing-wall cone + exact B-Rep normal-ray check in `wall_thickness.rs` fixing the Windows OCCT acute-corner regression.
- **Automated 5-Pillar CAD Quality Laboratory & Measured `--release` P50/P95/P99 Benchmarks (Apple M1 Max, macOS 26.4 arm64, `--test-threads=1`):**
  - Warm Cache 2.0 rebuild: **`P50 = 0.746 ms`** | `P95 = 0.817 ms` | `P99 = 0.894 ms`
  - Trailing non-solid datum fast path (`Arc<RenderMesh>` zero-copy): **`P50 = 1.400 ms`** | `P95 = 1.452 ms` | `P99 = 1.474 ms`
  - 1,000-constraint single coupled 2D sketch (`BranchPolicy::Preserve`): **`P50 = 2.28 ms`** | `P95 = 2.67 ms` | `P99 = 2.67 ms`
  - 1,000-mated-component 3D assembly (236 clusters, 764 mates, 354-DOF coupled chain): **`P50 = 4.22 ms`** | `P95 = 4.44 ms` | `P99 = 4.44 ms`
  - 1,000-box 3D AABB BVH broad-phase (2,700 exact pairs): **`P50 = 0.225 ms`** | `P95 = 0.268 ms` | `P99 = 0.386 ms`
  - 5× consecutive STEP roundtrip on `sample_hainbuch_flange`: **`< 1e-4` volume/area/inertia drift**, **`< 1e-3 mm` CoG drift**; 1,000-mutation parametric/TNP stress test: **0 panics, 0 TNP hijacks**; OS RSS `17.9 -> 70.4 MiB`.

---

## What's New in v17.5 (Hardened Verification Gates, Homotopy Branch Stability, 1,000-Part Assembly & Warm-Cache Optimization & Measured Benchmarks — `val13`, `bench41`, Exact 36 MCP Tools)

- **Closed All 5 P0/P1 V17.4 Audit Findings (`fem.rs`, `wall_thickness.rs`, `engineering.rs`, `eval.rs`):** Enforces 3-grid Richardson verification (`require_3grid_richardson = true`), tight configurable GCI caps (`max_gci_disp_pct` / `max_gci_energy_pct`, no loose 10% floor), true geometric-mean `h_eff` on slender `VoxelHex8` meshes, exact OCCT B-Rep disproof guarding against Stage-2 overwriting genuine Stage-1 wall-thickness `Fail`, cryptographic canonical SHA-256 verification in `ManufacturerSpecBinding::validate_integrity()`, and fail-closed `DiagCode::MissingReference` on deleted `MidplaneBetweenFaces` TNP keys.
- **2D Sketch Residual-Homotopy Branch Stability (`hainbuch-sketch`):** Traces $H(x, t) = r(x) - (1-t)\,r(x_0) = 0$ with exact AD Jacobians whenever direct Gauss-Newton flips a geometric branch, exposes `branch_preserved` / `branch_flips_detected`, and adds transactional `solve_preserving_branch()`.
- **Assembly Diagnostics, 1,000-Part Solver Optimization & Warm-Cache Speedup (`assembly.rs`, `document.rs`, `eval.rs`, Desktop UI & MCP):** Adds `missing_components`, `material_warnings` and `has_blocking_errors()` across full/LDR/lightweight builds, rejects unknown `workpiece_material` in MCP, decouples unmated free components from dense Jacobian nullspace allocation (**37× faster & 294× lower RSS delta** on 1,000-instance assemblies), caches terminal `RebuildCache` artifacts (**954× faster** warm rebuilds), adds 100-step parametric TNP & tangent-Boolean stress tests (`tnp_seq8`, `tnp_seq9`, `corpus07`), and upgrades CI/Release macOS runners to `macos-15`.
- **Reproducible Measured `--release` Benchmarks (Apple M1 Max, macOS 26.4 arm64):** Warm `RebuildCache` **`0.73 ms`** (cold flange `1,150 ms`), TOPlus chuck rebuild **`65.2 ms`**, 1,000-instance assembly **`69.1 ms`** (`+0.91 MiB` RSS delta, `76.9 MiB` total), 3D BVH picking on 29,844 tris **`0.13 µs/ray`** (`2.46 ms` build), CMM BVH **`0.8 µs/pt`**, 150-constraint 2D sketch **`5.68 ms`**, `hainbuch-cli --version` **`69.9 ms`** warm median (`693 ms` cold).

---

## What's New in v17.4 (Full End-to-End Wiring, CAM 2.0 Integration, Deep Numerical Bug-Sweep & Dead-Code Cleanup — `val12`, `bench40`, Exact 36 MCP Tools)

- **Deep Numerical & Physics Bug-Sweep (`fem.rs`, `rotordynamics.rs`, `clamping.rs`, `metrology.rs`, `openfoam.rs`, `wall_thickness.rs`, `tolerance_scan.rs`, `engineering.rs`, `evidence.rs`, `workholding.rs`, `cache.rs`, `eval.rs`):** Non-tautological Roache GCI asymptotic check against `formal_p`, interval-scaled Sturm endpoint perturbation + double-root quartic preservation + dimensionless compact-rotor quadratic check, conservative clamping grip & `has_valid_window` parity, `Angularity` honest `NotVerified`, smooth `RenderMesh` cylinder normals preventing false rank-6 ICP inflation, `Allrun` shared-log `Time =` reset & `Final residual = NaN` poisoning, `EngineeringEvidenceGraph` part-inferred clamping parity & static 0-rpm peak clamping checks, `WorkholdingRequirements.manufacturer_spec` propagation, amortized O(1) `evicted_live_refs` pruning, and coplanar split resolution for `MidplaneBetweenFaces`.
- **Full CAM 2.0 Integration (`cam.rs`, `cam_advanced.rs`, `workspaces/cam.rs`, MCP & CLI):** Wires `verify_nc_program_syntax`, `validate_5axis_kinematics`, and optional `enable_adaptive_trochoidal` (adaptive trochoidal pocket clearing + corner rest-machining + volumetric `TriDexelStock` verification) directly into `generate_cam_program`, Desktop CAM workspace, MCP `cad_cam_generate`, and `hainbuch-cli cam`.
- **Complete Desktop UI, Web CAD, CLI & 36-Tool MCP Wiring (`hainbuch-app`, `hainbuch-web`, `hainbuch-agent`):** Fixes P0 TNP re-binding in `apply_sketch_plane_change` (`rebind_feature_topo_refs_pre_fid`), wires `CmmUncertaintyConfig`, Campbell damping/anisotropy/Sturm status, `ValidationPolicy` + `ManufacturerSpecBinding` + incremental Evidence Graph refresh, `ConflictAnalysis`, live OS RSS/OCCT memory telemetry across StatusBar/`cad_get_state`/`/api/health`, Web `run_fem_analysis_with_tnp` + `POST /api/command`, `digital_twin_release`/`physical_validations`/`hmac_secret_env` in `cad_verify_engineering`, resilient Release CI, and zero-dead-code cleanup across all 6 crates.

---

## What's New in v17.3 (Computational Integrity, Geometry Reliability & Certified Exactness — All 15 V17.3 Deep-Audit Gates, `val11`, `bench39`, Exact 36 MCP Tools)

- **Unique Persistent TNP Split Identities, Ancestry DAG & Coplanar Sketch Planes (`tnp.rs`, `eval.rs`):** Separates persistent child face identity (strictly unique non-zero `split_index >= 1` for every split child) from parent split lineage (`split_ancestry`), preventing sequential double-split collisions (`tnp_seq5`), preventing deleted children from hijacking surviving siblings, and resolving coplanar split descendants for `SketchOnFace` / `ParallelToFace` without falling back to unrelated faces (`tnp_seq2`).
- **Zero Silent CMM Mesh Fallback, Certified Global B-Rep Projection, 6-DOF ICP Observability & Complete GUM Budget (`occt_bridge.cpp`, `metrology.rs`, `val08`, `bench39`):** Per-point `PointProjectionSource` provenance blocks silent mesh fallback in strict `ExactBRep` mode (`BRepProjectionIncomplete -> NotVerified`), C++ `project_points_to_brep_faces` certifies global nearest-face optimality via exact `BRepBndLib::AddOptimal` face-AABB lower bounds across all faces, 6×6 Jacobi eigenanalysis of $H = \frac{1}{N} J^T J$ verifies observable registration DOFs & conditioning (`RankDeficient` on open/capped cylinders), and `CmmUncertaintyBudget` combines probe, registration, thermal, and reference-geometry uncertainties into ISO 14253-1 conformance decisions.
- **Unpadded 4-DOF Rotordynamics & Sturm-Certified Resonance Completeness (`rotordynamics.rs`):** Removes silent eigenvalue duplication (`solve_coupled_4dof_freqs -> Result<[f64; 4], String>` with polynomial residual & Vieta checks) and proves critical-speed search completeness algebraically via Sturm's Theorem (`sturm_distinct_real_root_count`, `resonance_search_complete`).
- **Evidence Graph Artifact Manifest, Keyed HMAC Enforcement, Immutable Physical History & Revision-Bound Manufacturer Specs (`evidence.rs`, `engineering.rs`):** Binds canonical SHA-256 hashes of every stored artifact (`self.artifacts`) and revision-bound `ManufacturerSpecBinding` (product revision + datasheet SHA-256 + `ValidationPolicy::digital_twin_release()`) into `graph_certificate_sha256`; blocks `require_signed_certificate` without an explicit key (`SIGNATURE_KEY_MISSING`); and preserves a hash-chained append-only `physical_validation_history` detecting history tampering and same-revision FAIL->PASS conflicts (`PHYSICAL_TEST_CONFLICT`).
- **FEM Non-Uniform Refinement Classification, Richardson Residual, Stagnation Separation & Native OCCT + OS RSS Cache Accounting (`fem.rs`, `occt_bridge.cpp`, `cache.rs`, `val11`):** Replaces the equal-ratio divergence check with the exact non-uniform threshold $|e_{12}| / |e_{23}| > \ln(r_{12}) / \ln(r_{23})$, rejects unbracketed Richardson orders (`OrderUnresolved`), and classifies identical 3-grid outputs as `StationaryUnverified` using spatial `characteristic_h_mm` ratios; walks real OCCT NURBS/triangulation/PCurve native allocations (`native_memory_bytes`), measures live OS process RSS (`process_resident_memory_bytes`), and tracks externally pinned evicted `Arc` handles in `CacheStats`.

---

## What's New in v17.2 (Exact B-Rep Metrology, 12 Deep-Audit Fixes & 6-Crate Bug-Hunt Hardening — `bench37`, `bench38`, Exact 36 MCP Tools)

- **Exact B-Rep CMM Projection, ISO 5459 Datum A/B, Direct Jacobi SVD & Mandatory ICP Status (`occt_bridge.cpp`, `metrology.rs`, `bench37`):** BVH candidate filtering followed by exact OCCT B-Rep face projection (`ReferenceGeometry = ExactBRep`) with edge/vertex `BRepClass3d_SolidClassifier` sign disambiguation, full 3D cylinder-axis fitting & orthogonality checks for Datum B, direct 3×3 Jacobi SVD without $H^T H$ condition squaring, and strict `RegistrationStatus` gating (no `PASS` on `RankDeficient` / `Stagnated` / `IterationLimit`).
- **FEM Non-Uniform Richardson GCI, Equilibrium & Budget Guards (`fem.rs`, `fem_direct.rs`, `fem_physics.rs`, `job.rs`):** Exact non-uniform fixed-point Richardson order separately for displacement and strain energy (no artificial 100% cap), explicit `Oscillatory` / `Divergent` classification, true-residual PCG restarts, static equilibrium (`> 5%`) and degenerate Tet4/Tet10 rejection, plus pre-solve DOF/RAM budgets across modal & multiphysics solvers.
- **3-Ring Balance-Hole Wall-Ligament Guard, Thin-Wall Buckling & Evidence Graph Hardening (`optimizer.rs`, `clamping.rs`, `evidence.rs`, `tnp.rs`, `bench38`):** 3-ring (`r_hole`, `r_hole + 0.5*margin`, `r_hole + margin`) × 12-azimuth ligament checks prevent drilling through adjacent spindle bolt holes while expanding outer-flange radii (`0.81..0.88 * r_outer`); elastic thin-wall ring buckling (`p_cr`) folded into clamping safety factors; full HMAC-key & SI-unit validation in `EngineeringEvidenceGraph`; TNP split-sibling preservation for both faces and edges.
- **6-Crate Reliability & TOPlus mini 65 `.hcasm` Parity (`cache.rs`, `disk_cache.rs`, `openfoam.rs`, `tolerance_scan.rs`, `assembly.rs`, `command_engine.rs`, `hainbuch-sketch`, `hainbuch-agent`, `hainbuch-app`, `examples/hainbuch_toplus_mini_65_*.hcasm`):** Diagnostic-preserving in-memory & disk caches (schema v3), NSET-expanded CalculiX `*EQUATION`/`*BOUNDARY` validation, NaN/non-orthogonal-corrector OpenFOAM log hardening, Sketch MUS `NumericalFailure` guard, multi-error Command Engine recovery, DFM concave-fillet fix, merged upgraded `EmbeddedPart` + 11.1 mm rubber mates across all 3 TOPlus mini 65 `.hcasm` assemblies (0 interferences, `< 1 µm` mate residual), and atomic `fsync` autosave + `WorkerAborted` panic propagation.

---

## What's New in v17.1 (Numerical Integrity & Engineering Correctness — All 12 Deep-Audit Fixes, `bench35`, Exact 36 MCP Tools)

- **Clamping Calibration Re-Evaluation & Uncertainty (`clamping.rs`, FIX-01/09):** Re-evaluates the returned `calibrated_config` through `analyze_clamping_system()` at every measured RPM for honest physical RMS/$R^2$, classifies `CalibrationStatus::{Full, Partial, InsufficientData, PhysicallyInvalid}`, rejects rising/clamped unphysical curves, and propagates 1-sigma `mu_uncertainty` & `k_cf_uncertainty`.
- **Strict CFD Mass Conservation Gate (`openfoam.rs`, FIX-02):** Explicit `ConservationStatus::{Verified, Violated, Missing, Invalid}` checks both `sum local` and `cumulative` continuity errors; missing continuity diagnostics strictly yield `OpenFoamConvergenceStatus::NotVerified` (`converged = false`).
- **Coupled 4-DOF Anisotropic Rotordynamics & Singular Resonance Gate (`rotordynamics.rs`, FIX-05/08):** Solves the exact coupled 4-DOF anisotropic gyroscopic quartic `det(K - w^2 M + i w Omega G) = 0` and full complex 4-DOF damped 1X elliptical orbit response `[K - Omega^2 M + i Omega(C + Omega G)] q = F`; undamped exact resonance explicitly reports `orbit_singular_resonance = true` and `synchronous_orbit_amplitude_um = None`.
- **Evidence Separation, Full-Payload HMAC-SHA256 Signing & Unified Release Gate (`evidence.rs`, FIX-03/04/12):** Immutable `solver_verdict` + separate `PhysicalValidationRecord` (positive test reports never erase `SolverError`), full-payload SHA-256 + RFC 2104 HMAC-SHA256 `sign_certificate_hmac` / `verify_certificate_signature`, and authoritative `evaluate_release(&policy)`.
- **Typed Sketch `ConflictAnalysis`, Multi-Corner/Pareto Workholding & Transactional Cache Isolation (`hainbuch-sketch`, `workholding.rs`, `command_engine.rs`, FIX-06/07/10/11):** Distinguishes `VerifiedMinimalCore` vs `SuspectedConflict` vs `BudgetExceeded`; re-evaluates all 4 hot/cold (`+10 K` / `-15 K`) & draw-droop/surge corners directly on Stage-3 B-Rep finalists with true non-dominated Pareto frontier detection; isolates caller `RebuildCache` strictly across dry-runs and rolled-back commands.

---

## What's New in v17.0 (Engineering Excellence & Deep Refinement — Zero Tool Bloat, Measurable Depth Across Every Engine)

- **Damped & Anisotropic Rotordynamics + 1X Synchronous Orbit (`rotordynamics.rs`):** Adds viscous damping ratio (`Q`, logarithmic decrement $\delta$, damped frequencies $f_d$), anisotropic bearing stiffness ratio (catching split minor-axis critical speeds), and synchronous 1X unbalance orbit amplitude response.
- **Clamping Series Stiffness & DIN 6386 Shop-Floor Curve Calibration (`clamping.rs`):** Models chuck radial expansion and workpiece/chuck series radial stiffness, plus exact least-squares `calibrate_clamping_from_measurements` inverting shop-floor RPM–force gauge curves to effective `cone_friction_mu` and `segment_mass_kg` with RMS error & $R^2$.
- **BVH-Accelerated CMM, ISO 5459 Datum A+B Alignment & ISO 14253-1 Guard Band (`metrology.rs`):** Exact 3D AABB BVH accelerates CMM point-to-triangle queries (`O(N_pts * log N_tris)`, bit-exact `< 1e-12 mm`), ISO 5459 Primary Plane + Secondary Axis alignment exposes runout that best-fit ICP masks, and GUM probe uncertainty enforces `Conformance / Indeterminate / NonConformance`.
- **Evidence Graph Policies, Physical Test Sign-Off & Tamper Detection (`evidence.rs`):** `ValidationPolicy` presets (`concept_design`, `industrial_release`, `safety_critical_production`), `verify_certificate_integrity()` SHA-256 tamper detection, and `record_physical_validation()` (automatically invalidated on upstream design edits).
- **Sketch MUS Conflict Core, OpenFOAM Mass Continuity & Uncertainty-Aware Workholding (`hainbuch-sketch`, `openfoam.rs`, `workholding.rs`):** Deletion-based `find_minimal_conflict_core()` pinpoints exact contradictory constraints; OpenFOAM rejects exploding cumulative continuity errors even on `SIMPLE solution converged` banners; workholding optimizer ranks Pareto finalists on perturbed worst-case operating corners (`worst_case_grip_sf`, `robustness_margin`).
- **Unified Command Engine Across Desktop, Web & MCP (`command_engine.rs`, `hainbuch-app`, `hainbuch-web`, `hainbuch-agent`, `bench34`):** Warm-cache transactional `execute_domain_command_with_cache` unified across `DocumentController::apply_domain_command`, `POST /api/command`, and MCP `cad_edit_feature` — staying at **exact 36 MCP tools**.

---

## What's New in v16.0 (Engineering Trust — Evidence Graph, Independent Validation Lab, Geometry Corpus, Unified Command Engine & Multi-Fidelity Workholding)

- **Engineering Evidence Graph (`crates/hainbuch-core/src/evidence.rs`, MCP `cad_verify_engineering`, Optimizer Lab):** Orthogonal SHA-256 input & model provenance (`input.geometry_brep`, `material`, `thermal`, `kinematics`, `clamping_loads`, `requirements`), selective transitive dependency invalidation (`invalidate_nodes`), incremental reuse of unaffected evidence nodes (`refresh_incremental`), explicit `ValidationLevel`, `UncertaintyBudget`, `ModelAssumption`s, documented physical limitations, and deterministic `graph_certificate_sha256` release gates.
- **Independent Numerical Validation Laboratory (`tests/independent_validation_lab.rs`):** 10 standalone closed-form textbook & ISO reference checks separated from implementation tests across Geometry/Inertia/STEP, Structural FEM (uniaxial + Timoshenko `Tet10`), Thermal FEM (Fourier + Robin First-Law), Contact Mechanics (Coulomb stick/slip), Gyroscopic Rotordynamics, 2-Plane Balancing (static + pure couple), DIN 6386 + Lamé Clamping Elasticity, ISO 14253-1 Metrology + Kabsch $SO(3)$ CMM, B-Rep Wall Thickness, and Darcy-Weisbach/Windage CFD.
- **Geometry & Topology Regression Corpus (`tests/geometry_regression_corpus.rs`):** Thin walls (`0.5 mm`/`0.8 mm`) & multi-thickness shells, coplanar/cross-bore Booleans, variable fillets & asymmetric chamfers, policy-based TNP Face & Edge split sequences, STEP/IGES/BREP + `deep_heal` roundtrips, and a 24-configuration parametric fuzz sweep with analytical volume & inertia triangle-inequality invariants.
- **Unified Command & Transaction Engine (`command_engine.rs`) & 3-Stage Multi-Fidelity Precision Workholding Optimizer (`workholding.rs`, `bench33`):** Shared dry-run/DAG/atomic-batch rollback executor plus a 3-stage workholding screening funnel (`144` parametric designs -> geometry -> physics -> real 3D OCCT B-Rep + Evidence Graph finalists -> CAM G-code -> CMM $SO(3)$ inspection), all inside the existing **36 MCP tools**.
- **Hardened CI & Mandatory Release Gates (`.github/workflows/ci.yml`, `build-windows.yml`):** Eliminates triple macOS runner starvation on tag pushes, upgrades all actions to native Node 24 (`checkout@v7`, `upload-artifact@v7`, `download-artifact@v8`, `setup-micromamba@v3`, `action-gh-release@v3`), enforces `-D dead_code` + live CalculiX in CI, and gates every GitHub Release on tag/version/CHANGELOG sync, `rustfmt`, strict `clippy`, `docs_consistency`, `independent_validation_lab`, `geometry_regression_corpus`, and `bench30`–`bench33`.

---

## Architecture (6 Workspace Crates)

| Crate | Purpose |
| --- | --- |
| **`crates/hainbuch-sketch`** | Pure-Rust 2D parametric sketch model (lines, arcs, circles, analytical ellipses, open/closed B-splines, rectangles, slots, polygons), connected-component decomposition, exact Forward-Mode AD damped Householder QR constraint solver, rank-based DOF & redundancy localization, automatic geometric relation inference (`infer_relations`), automatic sketch conflict repair (`suggest_repairs` / `auto_repair`), and 3D-to-2D projected curve import. |
| **`crates/hainbuch-kernel`** | C++17 `cxx` FFI bridge over industrial **OpenCASCADE (`OCCT`)** B-Rep solid modeling: thread-safe mutex-hardened Boolean Engine 2.0 (4-stage self-healing, parallel multi-body batch booleans, guarded `ShapeUpgrade_UnifySameDomain`), extrusions, revolves, analytical ellipses & B-splines, smooth $C^2$ 3D B-spline sweeps, selective Fillets & Chamfers, Shell, Loft, Sweep, Draft, Patterns, true 3D ISO 68-1 helical threads, DIN 82 knurling, DIN 76/3771 grooves, 3D text engraving/embossing, surface thickening & 3D boundary fill patches, direct editing (`DeleteFace` / `MoveFace` / `SplitFace` / `DeepHeal`), `BRepExtrema_DistShapeShape` measurement & collision detection, `HLRBRep_Algo` hidden-line removal, and multi-format CAD I/O. |
| **`crates/hainbuch-core`** | Parametric `FeatureManager` tree with incremental `RebuildCache` & per-feature profiler, deterministic topological edge/face naming (`adjacency_hash`), 6 standard & parametric reference planes/axes/points, `Sketch3D`, DIN 6935 Sheet Metal & Flat Pattern Laser-DXF/SVG engine (`sheet_metal.rs`), parametric DIN/ISO Standard Parts Toolbox (`toolbox.rs`), CSV Configuration Design Tables, DIN/ISO Design Library, automatic STEP/B-Rep feature recognition, multi-part 6-DOF Assemblies (`.hcasm`, mates, component patterns, flexible sub-assemblies, collision, kinematic motion study, BOM), ISO 216 Multi-Sheet 2D Technical Drawings (`.hcdrw` -> SVG/PDF/DXF, detail/auxiliary views, hole tables, all 12 ISO-GPS GD&T symbols), conformal Tet10/Tet4/Hex8 static & modal FEM, 2.5D/3-Axis/3+2 CAM + DIN/ISO G-Code, and portable `.hcproj` ZIP project packages. |
| **`crates/hainbuch-app`** | Native 5-zone cross-platform Desktop CAD GUI (`eframe` + `egui` + custom `wgpu` GGX PBR 3D viewport) with **101** HiDPI vector CAD icons, dedicated `Blech` Ribbon tab, live **MMGS (mm) / IPS (Inch)** & **DE / EN** switching, Heads-Up View Toolbar, Selection Breadcrumbs, unified 4-tab Manager (Feature / Property / Configuration / Tolerance), collapsible right-hand Task Pane (DIN/ISO Normteil-Toolbox, Design Library, File Explorer, PBR presets), direct 3D drag ruler & gizmos, 4-/8-direction mouse gestures, interactive 2D Sketcher, and Multi-Sheet 2D Drawing editor. |
| **`crates/hainbuch-web`** | Lock-free Rust localhost HTTP CAD server + **100% offline** vendored Three.js (`0.168.0`) Web CAD client (`Features`, `Skizze`, `Baugruppe`, `Zeichnung`, `FEM`, `CAM`, `Auswerten`, `Vorlagen`, `Export`) — zero external CDN dependencies. |
| **`crates/hainbuch-agent`** | First-class **AI-Agent Automation Platform**: official MCP `2024-11-05` JSON-RPC 2.0 stdio server (`hainbuch-mcp`) exposing **36 typed CAD tools** (incl. `cad_tolerance_scan`, `cad_openfoam_cfd`, `cad_optimize_part`, `cad_plan_engineering_design`, `cad_verify_engineering`, `cad_iso286_fit`, `cad_diff_models`, `cad_convert_sheet_metal`, `cad_sheet_metal`, `cad_toolbox`) + headless `--json` CLI (`hainbuch-cli`, incl. `verify`, `tolerance-scan`, `openfoam` & `optimize`) + pure-Rust zero-GPU 3D software PNG renderer (DEFLATE, 2× SSAA, `F<id>` face badges). See [AGENTS.md](AGENTS.md) and [docs/AI_AGENT_GUIDE.md](docs/AI_AGENT_GUIDE.md). |

---

## Supported File Formats (Import & Export)

| Direction | Formats |
| --- | --- |
| **Import** | `.STEP` / `.STP` (ISO 10303), `.IGES` / `.IGS`, `.STL` (watertight solid recovery), `.BREP`, `.hcad` (Part), `.hcasm` (Assembly), `.hcproj` (Portable Project ZIP) |
| **Export** | `.STEP` (ISO 10303), `.IGES`, `.STL`, `.BREP`, `.OBJ` (Wavefront), `.glTF` (glTF 2.0 with embedded buffer & PBR material), `.SVG` / `.PDF` / `.DXF` (ISO 216 2D Technical Drawings & layered Sheet-Metal Laser-DXF Flat Patterns), CNC G-Code (`.nc` Fanuc/ISO, `.mpf` Siemens 840D, `.h` Heidenhain TNC), `.hcad` / `.hcasm` / `.hcproj` |

---

## Build Prerequisites

Hainbuch CAD requires **Rust (stable)**, **OpenCASCADE (OCCT)**, and **Gmsh** (used as an external CLI subprocess for conformal Tet4/Tet10 FEM meshing; a built-in pure-Rust Hex8 mesher is used as fallback if Gmsh is absent).

### macOS (Apple Silicon & Intel)
```bash
brew install opencascade gmsh
HAINBUCH_REQUIRE_GMSH=1 cargo test --workspace
cargo run --release -p hainbuch-app
```

### Linux (Ubuntu / Debian)
```bash
sudo apt-get update
sudo apt-get install -y \
  libocct-data-exchange-dev \
  libocct-modeling-algorithms-dev \
  libocct-modeling-data-dev \
  libgtk-3-dev \
  gmsh
HAINBUCH_REQUIRE_GMSH=1 cargo test --workspace
cargo run --release -p hainbuch-app
```

### Windows (x64)

**Option A — conda-forge / micromamba (recommended, matches CI):**
```powershell
micromamba create -n occt-env -c conda-forge occt tbb-devel gmsh -y
$env:OCCT_ROOT = "$env:MAMBA_ROOT_PREFIX\envs\occt-env\Library"
$env:PATH = "$env:OCCT_ROOT\bin;$env:PATH"
$env:HAINBUCH_REQUIRE_GMSH = "1"
cargo test --workspace
cargo run --release -p hainbuch-app
```

**Option B — vcpkg + Gmsh:**
```powershell
vcpkg install opencascade:x64-windows
$env:OCCT_ROOT = "$env:VCPKG_ROOT\installed\x64-windows"
# Install Gmsh (https://gmsh.info/) and add gmsh.exe to PATH for Tet4/Tet10 FEM
cargo run --release -p hainbuch-app
```

---

## Viewport Controls

- **Middle-drag:** Orbit 3D camera
- **Shift + Middle-drag:** Pan
- **Right-click / Right-drag:** Context menu (short click) or 4-/8-direction Mouse Gestures radial wheel (drag)
- **Scroll / Mac Trackpad Pinch:** Zoom
- **F:** Zoom to Fit
- **Alt + Left:** Previous Camera View
- **Space:** View Orientation popup
- **O:** Toggle Perspective / Orthographic projection
- **Ctrl/Cmd + B:** Rebuild model

---

## Documentation, Examples & Governance

- **[Examples](examples/README.md)** — Ready-to-open parametric `.hcad` parts (`spannflansch_dn110.hcad`, `haltewinkel_m8.hcad`)
- **[AGENTS.md](AGENTS.md)** & **[AI-Agent Integration Guide](docs/AI_AGENT_GUIDE.md)** — Setup and reference for all **36 MCP tools** (`hainbuch-mcp`) and `hainbuch-cli`
- **[Development Roadmap](docs/ROADMAP.md)** — Milestone history from Phase 1 through v16.0.0
- **[Changelog](CHANGELOG.md)** — Detailed release notes per version
- **[Hainbuch CAM](https://github.com/server-elo/hainbuch-cam)** — Standalone companion CAM repository
- **[Contributing](CONTRIBUTING.md)** & **[Security Policy](SECURITY.md)** — Build checks, engineering invariants, and vulnerability disclosure

---

## Licensing

Hainbuch CAD is dual-licensed under your choice of:
- **[MIT License](LICENSE-MIT)**
- **[Apache License, Version 2.0](LICENSE-APACHE)**

For attribution and compliance notices regarding OpenCASCADE Technology (LGPL-2.1 with OCCT Exception), Gmsh (GPL-2.0-or-later), vendored Three.js (MIT), Visual C++ Redistributable CRT, and Rust crate dependencies, see **[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)**.
