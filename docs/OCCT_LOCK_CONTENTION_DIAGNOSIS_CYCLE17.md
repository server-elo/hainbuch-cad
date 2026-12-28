# OCCT Global Kernel Mutex Contention Diagnosis (`bench52` / `bench55`) — Cycle 17 Priority 5

> **Audit Scope & Strict Isolation:** 100% read-only quiet-host static architecture audit and empirical Lock-Wait vs. Compute diagnosis of the recurring Cycle 15 / Cycle 16 parallel `bench52` and `bench55` latency-gate timeouts in `/Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-23-configs`.
> **Code / Manifest / Sibling-Worktree Footprint:** Zero edits to `crates/*`, `Cargo.toml`, `Cargo.lock`, `examples/*`, `engineering_benchmarks.rs`, or any of the 22 sibling worktrees. Only this report (`docs/OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md`) was created. No commits or pushes were performed, and zero temporary files remain.
> **Threshold & Parallelism Policy:** **Zero** timing ceilings are weakened or removed (`bench52` `< 1,000 ms`, `bench55` Boolean `< 2,500 ms` / Fillet `< 4,000 ms` / STEP `< 3,000 ms` / Tet10 FEM `< 10,000 ms`). Serial `-- --test-threads=1` is **NOT** claimed as a fix for parallel contention — it only suppresses intra-binary test parallelism without curing real multi-threaded desktop/worker/HTTP contention on `g_occt_kernel_mutex`.
> **Open Issue Status:** Parallel `bench52` / `bench55` timeouts under default 10-thread `libtest` concurrency remain **EXPLICITLY OPEN** pending a dedicated Kernel-Fairness & Lock-Granularity cycle (§5).

---

## 1. Executive Summary

| Diagnostic Question | Verified Cycle 17 Finding |
|---|---|
| **What lock primitive guards OCCT FFI?** | Process-wide **`static std::recursive_timed_mutex g_occt_kernel_mutex`** (`occt_bridge.cpp:343`) plus a nested **`static std::mutex g_occt_exchange_mutex`** (`occt_bridge.cpp:10647`) on 8 STEP/IGES/STL/XCAF exchange entry points. On macOS libc++ (`<mutex>:277–320`), `recursive_timed_mutex` is a **non-fair** wrapper around Darwin `std::mutex` + `std::condition_variable` with **no FIFO ticket queue**, allowing hot-core barge-in via `m.try_lock()` and starvation of waiting threads. |
| **How many FFI sites acquire `g_occt_kernel_mutex`, and which block cancellation?** | **`96` `OcctScopedLock` sites** across `occt_bridge.cpp`: **`70`** pass `cancellable_op` (polling `m.try_lock_for(1ms)` in a loop, dropping out of the condvar queue every `1 ms`) and **`26` omit `cancellable_op`** (unconditional non-cancellable `m.lock()`), including **all 3 C++ destructors (`~ShapeHandle`, `~ShapeBatchBuilder`, `~AssemblyStepBuilder`)**, `compute_mass_props`, `validate_geometry_report`, `check_collision`, `get_edge_face_adjacency`, `estimate_shape_native_memory_bytes`, and `get_shape_history` (which touches **zero** OCCT APIs!). |
| **Why does `bench52` (`< 1,000 ms` cancel gate) time out under parallel load despite `try_lock_for(1ms)`?** | **Unwind Destructor Trap + Non-Cancellable Per-Feature Calls:** Even when `OcctScopedLock` aborts a queued Boolean in `< 1 ms`, `rebuild_staged_impl` returns `make_cancelled(...)` and drops `EvalState::current_solid` + `StagedCacheCommit` snapshots. Every dropped `BrepSolid` executes `ShapeHandle::~ShapeHandle()` (`occt_bridge.cpp:396`), which acquires `g_occt_kernel_mutex` via **non-cancellable `m.lock()`** — stalling behind multi-second OCCT holders (`bench36`/`bench38`/`bench56`). Mid-feature calls (`compute_mass_props`, `get_shape_history`, `get_edge_face_adjacency`, `estimate_shape_native_memory_bytes`, `validate_geometry_report`) and non-interruptible sub-phases (`BRepExtrema`, `finalize_solid`) also ignore `occt_is_cancelled()`. |
| **Why do `bench55` Fillet (`< 4,000 ms`) and Tet10 FEM (`< 10,000 ms`) spike 100×–3,150× under parallel load?** | `bench55` solo compute is fast (`Fillet 4.79 ms`, `Tet10 FEM 153.08 ms`). Under parallel load, `Fillet` requires 1 `OcctScopedLock` and `t_fem` executes **3 synchronous `OcctScopedLock` calls before `gmsh` even launches** (`compute_mass_props` [non-cancellable] → `export_brep_ascii` → `export_step_file_with_schema` [+ `g_occt_exchange_mutex`]). Under unfair barge-in behind long OCCT holders (`bench36`/`bench38`/`bench56`), short `< 10 ms` ops queue for seconds while pure-Rust sections (`1k Assembly`, `1k Sketch`, `Warm Rebuild`) stay at **`1.0×`**. |
| **Quiet-host Lock-Wait vs. Compute ratio (Cycle 17 empirical)?** | **Deterministic 2-thread probes:** `worker` motion probe = **`3,697.59 ms` wait (`99.12%`) vs. `32.98 ms` compute (`0.88%`) [`112.1×`]**; `app` motion probe = **`519.08 ms` wait (`95.87%`) vs. `22.36 ms` compute (`4.13%`) [`23.2×`]**. **Controlled 3-test (`bench52+55+56`) & 4-test (`bench52+55+38+56`) runs:** `bench55` Fillet **`4.79 ms → 689.62 / 699.75 ms` (`144×–146×`)**; Tet10 FEM **`153.08 ms → 612.97 / 1,265.44 ms` (`4.0×–8.3×`)**; `bench52` wall **`0.04 s → 1.10 s` (`27.5×`)**; 4-thread parallel speedup on 10 cores = **`1.005×`** (`99.5%` serialized!). |
| **Should C++ mutex/fairness/thread-safety edits be rushed into Cycle 17?** | **No.** OCCT `7.9.3` global state (`Standard_MMgt`, `Interface_Static`, `XCAFApp_Application`, `BOPAlgo`/`ChFi3d` static caches) makes speculative lock changes high-risk for silent corruption or `SIGSEGV`. Keep parallel `bench52`/`bench55` timeouts **explicitly OPEN** and execute a dedicated, sanitizer-verified Kernel-Fairness & Lock-Granularity cycle (§5). |

---

## 2. Static C++ / Rust Lock Architecture Audit

### 2.1 Lock Primitives & macOS libc++ `recursive_timed_mutex` Internals

Inspected [`occt_bridge.cpp`](file:///Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-23-configs/crates/hainbuch-kernel/cpp/occt_bridge.cpp#L339-L416), [`occt_bridge.cpp`](file:///Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-23-configs/crates/hainbuch-kernel/cpp/occt_bridge.cpp#L10645-L10655), [`occt_bridge.cpp`](file:///Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-23-configs/crates/hainbuch-kernel/cpp/occt_bridge.cpp#L15252-L15266), [`hainbuch-kernel/src/lib.rs`](file:///Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-23-configs/crates/hainbuch-kernel/src/lib.rs#L2131-L2162), and the host macOS SDK libc++ header (`/Library/Developer/CommandLineTools/SDKs/MacOSX.sdk/usr/include/c++/v1/mutex:277–320`):

1. **Primary Global Lock (`occt_bridge.cpp:343`):**
   - `static std::recursive_timed_mutex g_occt_kernel_mutex;` — guards **every** OCCT C++ FFI call in the entire process.
   - Contrary to a plain `std::mutex`, `std::recursive_timed_mutex` in macOS libc++ is implemented as:
     ```cpp
     class recursive_timed_mutex {
       mutex __m_;
       condition_variable __cv_;
       size_t __count_;
       __thread_id __id_;
     };
     ```
   - **No FIFO fairness guarantee:** `__m_` wraps Darwin `pthread_mutex_t` (unfair adaptive/first-fit handoff on macOS `ulock`), and `__cv_.notify_one()` / `wait_until` provides zero FIFO ordering.
2. **Secondary Exchange Lock (`occt_bridge.cpp:10647`):**
   - `static std::mutex g_occt_exchange_mutex;` protects OCCT's global `XSControl` / `Interface_Static` state in 8 exchange functions (`export_step_file_with_schema`, `export_step_ap242_semantic_pmi_impl`, `write_assembly_step_builder`, `import_step_classified_impl`, `import_iges_shape`, `import_stl_shape_scaled`, `export_iges_file`, `inspect_step_xcaf_pmi_json_impl`).
   - All 8 acquire `g_occt_kernel_mutex` first and `g_occt_exchange_mutex` second (strict hierarchy; no deadlock, though `g_occt_exchange_mutex` is currently redundant while `g_occt_kernel_mutex` is process-global). Note also that `DocCloser::~DocCloser()` at `L10830`, `L11002`, and `L11541` recursively re-acquires `g_occt_kernel_mutex` via non-cancellable `OcctScopedLock`.
3. **Barge-In & 1 ms Polling Starvation Mechanics in `OcctScopedLock` (`occt_bridge.cpp:349–392`):**
   - On entry, every caller executes `if (m.try_lock()) return;` (`L360`). When a heavy thread (e.g., `bench36`, `bench38`, `bench56`) unlocks `g_occt_kernel_mutex` and immediately enters its next OCCT call microseconds later on the same hot CPU core, its `m.try_lock()` **barges ahead** of threads waking from `__cv_.wait` / `__cv_.wait_until`.
   - On contention:
     - **Cancellable callers (`70` sites):** execute `while (!m.try_lock_for(std::chrono::milliseconds(1))) { occt_throw_if_cancelled(cancellable_op); }` (`L366–368`). Every `1 ms` timeout exits `__cv_.wait_until`, contends on `__m_`, checks TLS cancellation, and re-enters `__cv_`. Under 10 concurrent threads (`libtest` default on M1 Max), this creates up to **~9,000 internal `__m_` wakeups/second** AND repeatedly ejects waiting short operations (`Fillet`, `BooleanCut`, `ExportSTEP`) from the condvar wait list while hot-core barge-in threads keep grabbing `try_lock()`.
     - **Non-cancellable callers (`26` sites):** block unconditionally on `m.lock()` (`L370`), completely ignoring `occt_is_cancelled()` until the lock is granted.
4. **Telemetry Counters & Observability Gaps (`occt_bridge.cpp:344–347, 373–383, 15252–15266`):**
   - Four process-wide relaxed `std::atomic<uint64_t>` counters (`acquisitions`, `contended`, `total_wait_ns`, `max_wait_ns`) exposed to Rust via `hainbuch_kernel::occt_mutex_profile()`.
   - **Gap A (Cancelled Wait Blind Spot):** When `occt_throw_if_cancelled` throws inside `try_lock_for(1ms)` (`L367`), `L377–383` is never reached, so aborted wait time is omitted from `g_occt_mutex_wait_ns` (already worked around on the Rust side in [`assembly.rs`](file:///Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-23-configs/crates/hainbuch-core/src/assembly.rs#L8758-L8782)).
   - **Gap B (Process-Wide Attribution):** Counters are global rather than `thread_local`, so under 10 concurrent threads, a single thread's `prof_after - prof_before` aggregates wait time across all threads (clamped by `delta_wait_ms.min(call_dt_ms)` in `assembly.rs:8754`).
5. **Internal OCCT Parallelism Inside the Global Lock:**
   - `14` call sites in `occt_bridge.cpp` (`L2806, 3597, 3787, 4171, 4803, 4838, 4884, 9397, 9429, 9511, 9543, 9694, 12404, 13392`) enable `SetRunParallel(Standard_True)` or `mesh_params.InParallel = Standard_True` **while holding `g_occt_kernel_mutex`**, allowing OCCT's internal `OSD_Parallel` worker pool to fan out across cores while up to 9 other `libtest` threads wait on the single mutex.

---

### 2.2 Complete Inventory of `OcctScopedLock` Sites (`96` Total) & Long-Hold Critical Sections

Static audit of all `18,476` lines of [`occt_bridge.cpp`](file:///Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-23-configs/crates/hainbuch-kernel/cpp/occt_bridge.cpp):

- **`70` Cancellable Sites (`OcctScopedLock(g_occt_kernel_mutex, "OpName")`):**
  - Solid construction & transforms: `make_box` (`L1527`), `make_cylinder` (`L1567`), `extrude_polygon` (`L1625`), `extrude_circle` (`L1690`), `make_extrude_ellipse_on_frame` (`L1743`), `make_extrude_bspline_on_frame` (`L1818`), `extrude_wire_segments` (`L1967`), `revolve_polygon` (`L2079`), `copy_shape` (`L9646`), `transform_shape` (`L12526`), `combine_compound` (`L12592`), `mirror_shape` (`L8128`).
  - Booleans, healing & direct modeling: `boolean_fuse` (`L3892`), `boolean_cut` (`L3899`), `boolean_common` (`L3906`), `unify_same_domain_shape` (`L3915`), `fuse_many_shapes` (`L3983`), `cut_many_shapes` (`L3999`), `deep_heal_shape` (`L4035`), `delete_faces_shape` (`L4138`), `move_face_shape` (`L4274`), `split_face_shape` (`L4705`).
  - Fillets, chamfers, shells, sweeps, lofts, threads, knurls: `apply_fillet` (`L4957`), `apply_variable_fillet` (`L5041`), `apply_chamfer` (`L5119`), `apply_chamfer_two_dist` (`L12889`), `apply_shell` (`L5260`), `apply_multi_thickness_shell` (`L5411`), `apply_draft_angle` (`L9267`), `linear_pattern_shape` (`L9345`), `circular_pattern_shape` (`L9460`), `curve_driven_pattern_shape` (`L7896`), `make_sweep_*` (`L8336, 8501, 8780, 8896, 9170`), `make_loft_*` / `make_guide_loft_solid` (`L7441, 8075, 9572`), surfacing (`L6006, 6083, 6462, 6516, 6618, 6685, 6775, 6948, 7278`), `section_half_space` (`L13317`), `apply_helical_thread` (`L13503`), `apply_knurl` (`L13734`), `apply_revolved_groove` (`L13851`).
  - Tessellation, HLR, classification, verification, & file exchange: `tessellate_shape` (`L9678`), `project_hlr_view` (`L12761`), `classify_points_in_solid` (`L12831`), `verify_mesh_against_brep_exhaustive` (`L15298`), `export_step_file_with_schema` (`L10787`), `export_step_ap242_semantic_pmi_impl` (`L10959`), `write_assembly_step_builder` (`L11510`), `import_step_classified_impl` (`L11696`), `import_iges_shape` (`L12159`), `import_brep_shape` (`L12193`), `import_stl_shape_scaled` (`L12216`), `export_stl_file` (`L12389`), `export_iges_file` (`L12432`), `export_brep_file` (`L12456`), `export_brep_ascii` (`L12494`), `inspect_step_xcaf_pmi_json_impl` (`L17730`), `hainbuch_import_brep_ascii` (`L18396`).
- **`26` Non-Cancellable Sites (`OcctScopedLock(g_occt_kernel_mutex)` — unconditional `m.lock()`):**
  - **Destructors (3):** `ShapeHandle::~ShapeHandle()` (`L396`), `ShapeBatchBuilder::~ShapeBatchBuilder()` (`L404`), `AssemblyStepBuilder::~AssemblyStepBuilder()` (`L412`).
  - **High-frequency rebuild/TNP/FEM/audit queries (13):** `compute_mass_props` (`L10365`), `compute_inertia_props` (`L10424`), `check_collision` (`L12622`), `get_planar_face_frame` (`L12963`), `get_cylindrical_face_tangent` (`L13024`), `measure_min_distance` (`L13121`), `section_slice_2d` (`L13202`), `project_face_boundary_2d` (`L14130`), `project_edges_to_plane_2d` (`L14165`), `validate_geometry_report` (`L14194`), `get_shape_history` (`L14353`), `get_edge_face_adjacency` (`L14377`), `project_points_to_brep_faces` (`L14470`), `estimate_shape_native_memory_bytes` (`L14746`), `audit_surface_continuity` (`L14874`), `audit_healing_face_match` (`L15144`). *(16 sites total across query/audit.)*
  - **Builders & XCAF DocCloser destructors (7):** `new_shape_batch_builder` (`L3951`), `add_shape_to_batch` (`L3965`), `new_assembly_step_builder` (`L11463`), `add_assembly_step_part` (`L11486`), plus recursive `DocCloser::~DocCloser()` inside STEP writers (`L10830, L11002, L11541`).

#### Longest Uninterrupted `g_occt_kernel_mutex` Holders (Hundreds of ms to Multi-Second)

| FFI Entry Point (`occt_bridge.cpp`) | Core OCCT Algorithms Held Under Lock | `Message_ProgressRange` Wired? | Primary Parallel Test / App Callers |
|---|---|---|---|
| `apply_helical_thread` (`L13503`), `apply_knurl` (`L13734`) | `BRepOffsetAPI_MakePipeShell` + multi-pass `BRepAlgoAPI_Cut` | Partial (Boolean cut only; helical pipe & loop uninterruptible) | `bench36`, `bench38` (`toplus_65_spannfutter_iso702.hcad`, `futterkoerper_*`, `zugkolben_*`) |
| `boolean_cut` / `fuse` / `cut_many_shapes` / `fuse_many_shapes` (`L3892–4001`) | `compute_geometry_tolerance_policy` (`BRepExtrema_DistShapeShape` `L807`), `BRepAlgoAPI_*::Build`, multi-stage healing (`ShapeFix_Shape`), `finalize_solid` (`BRepCheck_Analyzer`) | `op.Build(progress)` only (**not** `BRepExtrema`, `ShapeFix`, `finalize_solid`) | `bench56` (64-feature build: `~685 ms` individual holds), `bench36`, `bench38`, `bench52`, `bench55` |
| `check_collision` (`L12622`) | `BRepExtrema_DistShapeShape` (`L12639`) + `BRepAlgoAPI_Common` (`L12649`) | **No** (lock acquisition is also non-cancellable!) | `bench36`, `bench38` (`~29 s` pairwise B-Rep collisions per `.hcasm` `solve_and_build`), Motion Study |
| `tessellate_shape` (`L9678`) | `BRepTools::Clean` + `BRepMesh_IncrementalMesh` (`InParallel=True`) + per-face `BRepGProp::SurfaceProperties` | Yes (`BRepMesh` + face loop checks `occt_is_cancelled`) | All part rebuilds, `motion_study_integrity_lab` contender (`tessellate(0.015, 0.05)`) |
| `export_step_*` / `import_step_*` / `import_stl_shape_scaled` / `inspect_step_xcaf_pmi_json_impl` (`L10787–12453, 17730`) | `STEPCAFControl_Writer/Reader`, `STEPControl_Reader`, `XCAF` build, `BRepBuilderAPI_Sewing`, `ShapeFix_Shape`, `ShapeUpgrade_UnifySameDomain` + **synchronous disk I/O** | **No** (holds **both** `g_occt_kernel_mutex` & `g_occt_exchange_mutex`) | `bench24`, `bench26`, `bench36`, `bench55` (STEP roundtrip + pre-Gmsh STEP export) |
| `deep_heal_shape` (`L4035`) | `BRepBuilderAPI_Copy` + `ShapeFix_Shape` + `ShapeFix_Wireframe` + `ShapeFix_FixSmallFace` + `BRepCheck_Analyzer` | **No** | STEP/STL repair & `bench26` / `bench31` |
| `apply_fillet` (`L4957`) / `apply_shell` (`L5260`) | `BRepFilletAPI_MakeFillet` / `BRepOffsetAPI_MakeThickSolid` + `finalize_solid` | `mk.Build(progress)` only (`finalize_solid` uninterruptible) | `bench55` (`Fillet`), `bench36`, `bench38`, `bench56` |
| `project_hlr_view` (`L12761`) | `HLRBRep_Algo::Update()` + `Hide()` + segment collection | Between phases only (**not** inside `Update()`/`Hide()`) | 2D Drawings, `worker.rs` & `app.rs` C16 P5 contenders |
| `verify_mesh_against_brep_exhaustive` (`L15298`) | Exhaustive per-face / per-vertex `BRepExtrema_DistShapeShape` (`L15997, L16567`) | **No** (no mid-loop `occt_is_cancelled` check) | Pre-solve FEM verification (`toplus_65_spannfutter_iso702.hcad` 525 faces) |

---

### 2.3 Non-OCCT Work: Held INSIDE vs. Strictly OUTSIDE `g_occt_kernel_mutex`

| Phase / Operation | Location | Held Inside `g_occt_kernel_mutex`? | Notes |
|---|---|---|---|
| **Disk I/O (STEP / IGES / STL / BREP read & write)** | `occt_bridge.cpp:10861, 11413, 11623, 11701, 12165, 12198, 12228–12256, 12419, 12443, 12462, 17767` | **YES** | Includes `std::ifstream` 50 MiB file-size stat (`L12228`) and all filesystem `open`/`read`/`write` syscalls inside OCCT readers/writers. |
| **ASCII B-Rep & PMI JSON string formatting / copy** | `occt_bridge.cpp:12509–12512` (`export_brep_ascii`), `L17730+` (`inspect_step_xcaf_pmi_json_impl`), `L10806` (`sanitize_step_name`) | **YES** | `std::ostringstream` formatting + `rust::String(oss.str())` allocation and STEP name transliteration execute while holding the global kernel mutex. |
| **Pure C++ `std::vector` copy (`get_shape_history`)** | `occt_bridge.cpp:14351–14373` | **YES (unnecessary!)** | Copies `shape.face_history`, `deleted_a_faces`, `deleted_b_faces` on an immutable `ShapeHandle` with **zero OCCT calls** — yet blocks non-cancellably on `g_occt_kernel_mutex` during every feature rebuild! |
| **Rust SHA-256 hashing (`canonical_brep_sha256_bytes`)** | `hainbuch-kernel/src/lib.rs:3544–3563` | **NO (strictly outside)** | `export_brep_ascii` runs under lock, then `KernelSha256` runs lock-free in Rust and caches in `OnceLock`. |
| **Rust `RenderMesh` conversion & provenance ledger** | `hainbuch-kernel/src/lib.rs:4423–4439` | **NO (strictly outside)** | `ffi::tessellate_shape` releases `g_occt_kernel_mutex` before Rust vertex/face conversion, `complete_geometry_sha256_bytes()`, and `provenance_ledger().lock()`. |
| **Gmsh & CalculiX (`ccx_2.23`) subprocess execution & FEM solve** | `hainbuch-core/src/fem.rs:6844, 6984`, `tolerance_scan.rs:5321` | **NO (strictly outside)** | Subprocess spawn, MSH2 parsing, Bernstein Jacobian check, and supernodal sparse Cholesky solve run lock-free — **except** the 3 synchronous pre-Gmsh OCCT calls inside `t_fem` (§2.4). |
| **Pure-Rust CAD solvers (1k/2k Assembly, 1k Sketch, 2k BVH)** | `engineering_benchmarks.rs:9748–9793, 10025–10046` | **NO (strictly outside)** | Verified empirically at `0.93×–1.18×` (zero inflation) under heavy OCCT lock contention (§3.2). |

---

### 2.4 Exact Mechanism of `bench52`, `bench55`, and Concurrent Heavy Peers

1. **`bench52` (`engineering_benchmarks.rs:9023–9203`, `< 1,000 ms` cancel gate at `L9126`):**
   - Spawns a worker running `doc_w.rebuild_incremental_cancellable(&mut c, 0.15, Some(&tok_w))` on an 18-feature part (`BaseBlock` + 8× `HoleCut_i`). Main thread sleeps `5 ms`, stamps `t_trip`, calls `tok.cancel()`, joins the worker, and asserts `(t_ret - t_trip) < 1,000.0 ms`.
   - `rebuild_incremental_cancellable` routes to `rebuild_staged_impl` ([`rebuild.rs`](file:///Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-23-configs/crates/hainbuch-core/src/document/rebuild.rs#L450-L459), [`L1004–1455`](file:///Users/lorenc/.gemini/antigravity/scratch/hainbuch-cad-v19-23-configs/crates/hainbuch-core/src/document/rebuild.rs#L1190-L1435)).
   - **Three concrete stall paths when `tok.cancel()` fires under parallel OCCT contention:**
     - **Path 1 — The Unwind Destructor Trap (`occt_bridge.cpp:394–400`):** Even when `OcctScopedLock` aborts a queued `boolean_cut` in `<= 1 ms` via `OcctCancelledError`, `rebuild_staged_impl` calls `make_cancelled(state, ..., staged)` and drops `state.current_solid` plus all `BrepSolid` snapshots accumulated in `staged.append_entries` / `selective_overlay`. **Every dropped `BrepSolid` calls `ShapeHandle::~ShapeHandle()` -> `OcctScopedLock lock(g_occt_kernel_mutex);` WITHOUT `cancellable_op`**, blocking unconditionally on `m.lock()` until the current multi-second OCCT holder releases the mutex!
     - **Path 2 — Non-Cancellable Post-Feature Metadata Calls (`rebuild.rs:1268–1315, 1420–1421`):** Between `HoleCut_i` and the next loop iteration, the worker calls `get_shape_history` (`L14353`), `get_edge_face_adjacency` (`L14377`), `compute_mass_props` (`L10365`), `estimate_shape_native_memory_bytes` (`L14746`), and post-tessellation `validate_geometry_report` (`L14194`) — **all 5 acquire `g_occt_kernel_mutex` non-cancellably (`m.lock()`)**.
     - **Path 3 — Non-Interruptible OCCT Sub-Phases:** If the worker already holds the lock inside `compute_geometry_tolerance_policy` (`BRepExtrema_DistShapeShape`), `finalize_solid` (`BRepCheck_Analyzer` + `ShapeFix_Shape`), or `BRepPrimAPI_MakePrism`, `UserBreak()` is not polled until that phase completes.
2. **`bench55` (`engineering_benchmarks.rs:9455–9865`):**
   - **Boolean Cut (`L9684–9689`, ceiling `< 2,500 ms` at `L9837`):** 3 `OcctScopedLock` acquisitions (`make_box`, `make_cylinder`, `boolean_cut`). Solo compute: **`5.38–5.76 ms`**.
   - **Fillet 4 Edges (`L9695–9697`, ceiling `< 4,000 ms` at `L9841`):** 1 `OcctScopedLock` acquisition (`apply_fillet`). Solo compute: **`4.66–4.92 ms`**. Cycle 15 parallel outlier **`15,103.68 ms`** represents **`~15,099 ms` (`99.97%`) lock-wait starvation** (`3,153×` solo compute).
   - **STEP AP214/242 Roundtrip (`L9701–9704`, ceiling `< 3,000 ms` at `L9845`):** 2 acquisitions (`export_step_file_with_schema`, `import_step_classified_impl`) acquiring both `g_occt_kernel_mutex` and `g_occt_exchange_mutex`. Solo compute: **`13.98–14.16 ms`**.
   - **Tet10 Conformal FEM (`L9807–9810`, ceiling `< 10,000 ms` at `L9861`):** Solo compute **`150.57–155.59 ms`** (~`109 ms` single-threaded `gmsh 4.15.2` + `~44 ms` OCCT/solve, confirmed in `docs/BENCH55_PERF_DIAGNOSIS_CYCLE13.md`). Critically, `t_fem` wraps **3 synchronous `OcctScopedLock` acquisitions before `gmsh` even starts**:
     1. `verify_solid_matches_mass_props` -> `compute_mass_props` (`L10365`, **NON-cancellable**),
     2. `canonical_brep_sha256` -> `export_brep_ascii` (`L12494`),
     3. `generate_validated_tet10_mesh` -> `export_step_file_with_schema` (`L10787` + `g_occt_exchange_mutex`).
     Any queue/starvation event across those 3 lock acquisitions directly inflates `fem_ms` (Cycle 16 parallel outlier: **`16,133.14 ms`** = `105.4×` solo compute; Cycle 12: **`24,650.5 ms`**).
3. **Heavy Concurrent OCCT Lock Holders in `engineering_benchmarks.rs`:**
   - **`bench36` (`L5234–5688`, `~405.75 s` solo):** Rebuilds `17` `.hcad` parts (including 525-face `toplus_65_spannfutter_iso702.hcad` with 3D helical `M54x2` thread + DIN 82 `RAA` knurl + 3D engraving and 3 multi-feature `futterkoerper_*` bodies with 3D `M94x2` threads), 3 `.hcasm` assemblies (`shared_toplus_mini_65_assembly`), plus `export_assembly_calculix_inp` (`solve_and_build(0.25)`).
   - **`bench38` (`L6150–6593`, `~124.54 s` solo):** Solves all 3 TOPlus mini 65 `.hcasm` assemblies at `0.35` deflection (including `~29 s` of non-cancellable pairwise `check_collision` `BRepExtrema_DistShapeShape` + `BRepAlgoAPI_Common` loops across 7–8 concentric chuck components, shared with `bench36` via `OnceLock` at `L45–50`).
   - **`bench56` (`L9872–10168`, `21.76 s` solo):** Executes a 64-feature parametric cold build (`21,537.82 ms` solo of continuous Booleans, bosses, and `4×` 6-hole `CircularHolePattern` cuts, with individual lock holds reaching `~685–700 ms`) + Tet10 FEM.
   - **Bonus Cycle 17 Discovery in `bench56` (`rebuild_shared_mesh` Cache-Miss Lock Amplification):** In `bench56` (`L9963–9983`), after editing the trailing `RefPlane` (`inc_out = doc60.rebuild_incremental(...)`), `rebuild.rs:817–821` takes the `cached_hit` branch via `solid_generation`/`solid_chain_hash` without updating `final_artifacts.chain_hash`. Consequently, all 10 iterations of `doc60.rebuild_shared_mesh(&mut cache60, 0.30)` miss `prev_hash == Some(fa.chain_hash)` (`rebuild.rs:182`) and fall into `rebuild_impl`, executing `copy_shape()` + `~ShapeHandle()` (`20× OcctScopedLock` calls!). Solo this costs `1,627.6 us/iter`, but under `bench38` contention it blew up **`133.8×`** to **`217,741.4 us/iter` (`2.18 s` total)** (see §3.2).

---

## 3. Quiet-Host Empirical Lock-Wait vs. Compute Measurements (Cycle 17)

### 3.1 Quiet-Host Environment Baseline

Captured live on the idle host (all 3 coding workers parked in `waiting`, **0 competing `cargo`/`rustc`/`gmsh`/`ccx` processes** confirmed via `ps aux` before and after every measurement):

| Component | Live Verified Value |
|---|---|
| **OS / Host** | `macOS 26.4` (`Build 25E246`), `Apple M1 Max` (`10` physical / `10` logical cores: `8P + 2E`, `64 GiB` RAM) |
| **Toolchain / Kernel / Mesher** | `rustc 1.100.1` / `cargo 1.100.1`, **OCCT `7.9.3`**, `/opt/homebrew/bin/gmsh` **`4.15.2-git`** |
| **HEAD / Env** | Commit `53835f4` (working tree read-only for this audit); `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 OMP_NUM_THREADS=1` |
| **Host Load Averages (`uptime`)** | Pre-probes `2.28 3.34 3.50`; Post-probes `2.26 3.32 3.49`; Pre-Exp A `2.81`; Pre-Exp B `2.69`; Post-Exp B `3.52` |

### 3.2 Deterministic OCCT Contention Probes (`occt_mutex_wait_ms` vs. `compute_ms`)

Executed directly on the compiled `--release` binaries sequentially (`--exact --nocapture`) with zero competing processes:

| Test Target & Contender Workload | Result | Wall (`libtest`) | `total_elapsed_ms` | `base_build_ms` | **`occt_mutex_wait_ms`** | **`compute_ms`** | **Wait Share** | **Wait / Compute** | `kernel_contended_locks` | `kernel_total_wait_ms` | `cancel_ui_ms` | `unwind_under_contention_ms` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `hainbuch-app` `worker_motion_study_priority5_deterministic_cancel_under_occt_contention` (1× `project_hlr` contender) | PASS | `4.47 s` | `3,730.57` | `3,048.52` | **`3,697.59`** | **`32.98`** | **`99.12%`** | **`112.1×`** | `29` | `4,452.67` | `0.001` | `7.51` |
| `hainbuch-app` `c16_p5_app_deterministic_cancellation_under_occt_contention` (1× `project_hlr` contender) | PASS | `0.58 s` | `541.43` | `465.27` | **`519.08`** | **`22.36`** | **`95.87%`** | **`23.2×`** | `10` | `541.12` | `0.068` | `6.58` |
| `motion_study_integrity_lab` `p5_cooperative_cancellation_and_occt_mutex_contention_breakdown` (1× barrier `tessellate(0.015, 0.05)` contender) | PASS | `0.02 s` | *(internal assert: `wait > 0` & `wait + compute == total`)* | — | **`> 0`** | `>= 0` | — | — | — | — | — | — |

> **Takeaway:** Even with only **ONE** competing OCCT thread (`2` threads total on a 10-core M1 Max), **`95.9%–99.1%`** of a motion study's elapsed wall time is pure `g_occt_kernel_mutex` lock-wait (`23.2×–112.1×` larger than actual geometry compute!).

### 3.3 Isolated Solo vs. Controlled 3-Test & 4-Test Concurrent `engineering_benchmarks` (Same Quiet Host)

Executed sequentially against the compiled `--release` binary (`target/release/build/hainbuch-core/05d64c05d694ff34/out/engineering_benchmarks-05d64c05d694ff34`):
- **Solo Baselines (`--exact --nocapture`):** `bench52`, `bench55` (2× reps), `bench56` (`bench38` solo baseline `124.54 s` from `docs/TEST_LATENCY_PROFILE_CYCLE8.md` §3).
- **Exp A — 3-Test Concurrent (`bench52_ bench55_ bench56_ --nocapture`):** `3/3 PASS` in `23.49 s` (`real 23.56 s`, `user 25.02 s`, `sys 1.43 s`).
- **Exp B — 4-Test Concurrent (`bench52_ bench55_ bench38_ bench56_ --nocapture`):** `4/4 PASS` in `147.49 s` (`wall 147.57 s`, timestamped per-test completion).

| Benchmark / Metric | Acquires `g_occt_kernel_mutex`? | Release Ceiling | Solo Quiet-Host | Exp A: 3-Test Concurrent (`bench52+55+56`) | Exp A vs. Solo | Exp B: 4-Test Concurrent (`bench52+55+38+56`) | Exp B vs. Solo |
|---|---|---:|---:|---:|---:|---:|---:|
| **`bench52` Total Wall** | Yes (cancel + `~ShapeHandle` + repair) | `< 1,000 ms` cancel | **`0.04 s`** | `< 1.0 s` | — | **`1.10 s`** (`+1.17s` stamp) | **`27.5×`** |
| **`bench55` Total Wall** | Mixed | — | **`1.88 s / 1.92 s`** (`1.90 s` mean) | `~18–20 s` | `~10×` | **`19.16 s`** (`+19.23s` stamp) | **`10.1×`** |
| ├ `Boolean Cut (Box - Cyl)` | **Yes** (`3×`) | `< 2,500 ms` | `5.38 / 5.76 ms` (`5.57` mean) | **`339.80 ms`** | **`61.0×`** | `6.62 ms` | `1.19×` |
| ├ **`Fillet 4 Edges (R=2 mm)`** | **Yes** (`1×`) | **`< 4,000 ms`** | `4.66 / 4.92 ms` (`4.79` mean) | **`689.62 ms`** | **`144.0×`** | **`699.75 ms`** | **`146.1×`** |
| ├ `STEP AP214/242 Roundtrip` | **Yes** (`2×` + `exchange`) | `< 3,000 ms` | `13.98 / 14.16 ms` (`14.07` mean) | `13.81 ms` | `0.98×` | `14.30 ms` | `1.02×` |
| ├ `1,000-Part Sparse Assembly` | **No** (pure Rust) | `< 1,500 ms` | `3.47 / 3.27 ms` (`3.37` mean) | `3.15 ms` | **`0.93×`** | `3.98 ms` | **`1.18×`** |
| ├ `1,000-Constraint 2D Sketch` | **No** (pure Rust) | `< 300 ms` | `2.51 / 2.52 ms` (`2.52` mean) | `2.70 ms` | **`1.07×`** | `2.63 ms` | **`1.04×`** |
| ├ `Warm-Cache Zero-Copy Rebuild` | **No** (`Arc` cache) | `< 25,000 us` | `12.3 / 12.1 us` (`12.2` mean) | `12.6 us` | **`1.03×`** | `13.1 us` | **`1.07×`** |
| └ **`Tet10 Conformal FEM (Gmsh)`** | **Yes** (`3×` pre-Gmsh) | **`< 10,000 ms`** | `150.57 / 155.59 ms` (`153.08` mean) | **`612.97 ms`** | **`4.00×`** | **`1,265.44 ms`** | **`8.27×`** |
| **`bench56` Total Wall** | Yes | — | **`21.76 s`** | `23.49 s` | `1.08×` | **`30.91 s`** (`+30.98s` stamp) | `1.42×` |
| ├ `64-Feature Cold Build` | **Yes** | `< 120,000 ms` | `21,537.82 ms` | `23,284.25 ms` | `1.08×` | **`27,654.99 ms`** | `1.28×` |
| ├ `64-Feature Trailing Edit` | **Yes** (cache miss clone) | `< cold & 30,000 ms` | `3.26 ms` | `3.73 ms` | `1.14×` | **`102.44 ms`** | **`31.4×`** |
| ├ `64-Feature Warm Cache (Arc)` | **Yes (bug: 20× lock miss!)** | `< 5,000,000 us` | `1,627.6 us` | `1,656.1 us` | `1.02×` | **`217,741.4 us`** | **`133.8×`** |
| ├ `2,000-Part Sparse Assembly` | **No** (pure Rust) | `< 5,000 ms` | `7.52 ms` | `5.04 ms` | **`0.67×`** | `5.26 ms` | **`0.70×`** |
| └ `2,000-Box AABB BVH` | **No** (pure Rust) | `< 1,000 ms` | `0.73 ms` | `0.66 ms` | **`0.90×`** | `0.70 ms` | **`0.96×`** |
| **`bench38` Total Wall** | Yes (3× `.hcasm` + collisions) | — | `~124.54 s` *(C8 ref)* | — | — | **`147.50 s`** (`+147.57s` stamp) | `1.18×` |
| **Combined Parallel Speedup** | — | — | Sum: `23.70 s` (3-test) / `148.24 s` (4-test) | **`23.49 s`** (**`1.009×`**) | — | **`147.57 s`** (**`1.005×`**) | — |

**Key Empirical Observations:**
1. **Near-Total Serialization (`1.005×` speedup across 4 threads on 10 cores):** Exp B's 4-test wall time (`147.57 s`) equals the linear sum of solo durations (`0.04 + 1.90 + 21.76 + 124.54 = 148.24 s`). Effective OCCT parallelism is **`1.005×`** (`99.5%` serialized).
2. **Exact Lock-Hold Quantum Fingerprinting:** `bench55` `Fillet 4 Edges` (`4.79 ms` solo) hit **`689.62 ms`** in Exp A, **`699.75 ms`** in Exp B, and **`690.26 ms`** in Cycle 16's 10-thread run — identically matching a single `~690 ms` uninterrupted `CircularHolePattern` / Boolean lock hold inside `bench56`! Under 10 concurrent threads (`bench36` + `bench38` + `bench56` + 7 peers), stacking 15–22 back-to-back holds via unfair hot-core barge-in directly produces the `15,103.68 ms` Fillet and `16,133.14 ms` Tet10 FEM spikes.
3. **Zero Pure-Rust Inflation:** Every pure-Rust benchmark (`1k Assembly`, `1k Sketch`, `bench55 Warm Rebuild`, `2k Assembly`, `2k BVH`) stayed within `0.67×–1.18×` across all runs — proving CPU/memory/Gmsh saturation was **not** the driver.

### 3.4 Consolidated Record of Explicitly OPEN Parallel Contention Outliers (Cycles 12–17)

| Cycle / Run | Concurrency Mode | Failing Gate & Measured Latency | Release Ceiling | Isolated Solo Baseline | Status |
|---|---|---|---|---|---|
| **Cycle 12** (`--workspace --release`) | Default `10` threads | `bench55` (`L9861`) Tet10 Conformal FEM: **`24,650.5 ms`** | `< 10,000.0 ms` | `151.53 ms` (`162.7×`) | **OPEN** |
| **Cycle 13** (56-test quiet-host) | Default `10` threads | `56/56 PASS`, but `bench55` Tet10 inflated `10.3×` to **`1,556.75 ms`** (`Boolean Cut` `35.1×` to `199.95 ms`, wall `~47.5 s`) | `< 10,000.0 ms` | `151.77 ms` | Diagnostic evidence |
| **Cycle 15 Run 1** (56-test) | Default `10` threads | `bench52` (`L9126`) Mid-Flight Cancel: **`1,202.8 ms`** | `< 1,000.0 ms` | `0.04 s` total test | **OPEN** |
| **Cycle 15 Run 2** (56-test) | Default `10` threads | `bench55` (`L9841`) Fillet 4 Edges: **`15,103.68 ms`** | `< 4,000.0 ms` | `4.71 ms` (`3,207×`) | **OPEN** |
| **Cycle 16** (56-test) | Default `10` threads | `bench55` (`L9861`) Tet10 Conformal FEM: **`16,133.14 ms`** (`Fillet 690.26 ms`, `Boolean 340.89 ms`) | `< 10,000.0 ms` | `152.64 ms` (`105.7×`) | **OPEN** |
| **Cycle 17 Exp A & B** (3-test / 4-test) | `3` / `4` threads (quiet host) | `3/3` & `4/4 PASS`, with **`146.1×`** `bench55` Fillet (`699.75 ms`), **`8.27×`** Tet10 (`1,265.44 ms`), **`27.5×`** `bench52` wall (`1.10 s`), **`133.8×`** `bench56` warm-cache miss (`217.7 ms`) | All ceilings preserved | `4.79 ms` / `153.08 ms` / `0.04 s` | **OPEN** (reproduced mechanism) |

---

## 4. Engineering Verdict — Why NOT to Rush C++ Mutex / Thread-Safety Changes in Cycle 17

1. **OCCT 7.9.3 Process-Global Mutable State Prevents Naive Lock Removal or Per-Shape Sharding:**
   - OpenCASCADE `7.9.3` is **not** universally thread-safe across independent `TopoDS_Shape` instances without exhaustive per-algorithm verification:
     - `Standard_MMgt` / `Standard_MemoryManager` allocator pools and `Handle(Standard_Transient)` reference-counting/destruction paths (`~ShapeHandle()` currently locks `g_occt_kernel_mutex` specifically to avoid concurrent destruction races with active OCCT algorithms).
     - Global mutable static parameters in `Interface_Static` (`write.step.schema`, `write.step.unit`, `write.step.product.name`), `XCAFApp_Application::GetApplication()` global document registry, `STEPControl_Controller` / `XSControl` static tables, and `Message::DefaultMessenger()`.
     - Internal static caches / tolerance / intersection tables inside `BOPAlgo` (`BRepAlgoAPI_*`), `ChFi3d` (`BRepFilletAPI_*`), `BRepOffsetAPI_*`, and `ShapeFix_*` (explicitly documented at `occt_bridge.cpp:339–341` and `L10645–10646` as prior sources of `SIGBUS`/`SIGSEGV` under concurrent Rust test threads).
2. **Even a Pure Fairness Wrapper Requires Sanitizer & Multi-Hour Stress Qualification:**
   - Replacing `std::recursive_timed_mutex` with a custom `FairOcctMutex` + condition-variable cancel wakeup + deferred `~ShapeHandle()` retirement changes the process-wide concurrency core across all `96` C++ FFI entry points, C++ exception unwinding, and recursive lock re-entrancy (`DocCloser::~DocCloser`, `run_boolean_with_healing` floating-origin recursion, `finalize_solid`).
   - Shipping an unverified C++ lock rewrite inside Cycle 17 (whose scope is Configurations & Design Tables) would risk deadlocks, recursion-count bugs, or use-after-free in `~ShapeHandle()`.
3. **Honest Disposition:** Parallel `bench52` / `bench55` timeouts remain **EXPLICITLY OPEN** in Cycle 17 — neither hidden behind relaxed ceilings nor falsely declared "fixed" by serial `-- --test-threads=1` runs.

---

## 5. Concrete Proposal: Dedicated Kernel-Fairness & Lock-Granularity Follow-Up Cycle

Scope a dedicated, bounded C++/Rust hardening cycle with zero threshold relaxation, split into 4 cleanly verifiable workstreams:

### Workstream 1 — `FairOcctMutex`: Strict FIFO Ticket Queue + Event-Driven Cancel Wakeup
- Replace `static std::recursive_timed_mutex g_occt_kernel_mutex` (`occt_bridge.cpp:343`) and `OcctScopedLock`'s `1 ms` `try_lock_for` polling loop (`L366–368`) with a custom **`FairOcctMutex`** (`std::mutex` + `std::condition_variable` + `owner_thread_id` + `recursion_depth` + monotonic `next_ticket` / `serving_ticket`):
  - **Eliminates hot-core barge-in completely:** `try_lock()` succeeds ONLY when `owner == self` OR (`owner == none && next_ticket == serving_ticket`), guaranteeing that a thread looping consecutive OCCT calls immediately goes to the **back of the FIFO queue** behind any waiting `Fillet`, `ExportSTEP`, or `MotionStudy` thread.
  - **Bounded priority lane (optional, anti-starvation aged):** Optionally allow short interactive queries (`< 10 ms` class, e.g., `Fillet`, `mass_properties`) to enter a bounded high-priority ticket lane capped at e.g. `2` grants per normal ticket so short ops never starve behind 20-second batch ops without starving long ops either.
  - **Event-driven cancel wakeup (zero 1 ms polling):** Register each waiting thread's cancel flag (or broadcast on `set_occt_cancel_flag()` at `occt_bridge.cpp:232`) to call `FairOcctMutex::notify_cancel()`, waking blocked cancellable waiters immediately (`< 0.1 ms` instead of `<= 1 ms` polling + 9,000 wakeups/s). A cancelled waiter marks its ticket skipped and advances `serving_ticket` atomically before throwing `OcctCancelledError`.

### Workstream 2 — Eliminate the `bench52` Unwind Destructor Trap & Audit All 26 Non-Cancellable Lock Sites
- **Deferred OCCT Shape Retirement Queue for `~ShapeHandle()` / `~ShapeBatchBuilder()` / `~AssemblyStepBuilder()` (`occt_bridge.cpp:394–416`):**
  - When `g_occt_kernel_mutex` is already held by another thread (especially when `occt_is_cancelled()` is true during unwind!), push the `TopoDS_Shape` into a tiny `std::mutex`-protected retirement vector (microsecond lock, zero OCCT calls!) and return immediately from `~ShapeHandle()`.
  - Drain the retirement queue inside `FairOcctMutex::unlock()` (or via bounded batch drain when the lock transitions to uncontended). Result: **cancelling threads in `bench52` / UI jobs NEVER block on `~ShapeHandle()` during stack unwind!**
- **Remove unnecessary lock on `get_shape_history` (`occt_bridge.cpp:14351–14373`):** Copies immutable `std::vector` fields with zero OCCT API calls — safe to execute lock-free.
- **Wire `cancellable_op` into the remaining read/query/eval lock sites:** `compute_mass_props` (`L10365`), `validate_geometry_report` (`L14194`), `get_edge_face_adjacency` (`L14377`), `estimate_shape_native_memory_bytes` (`L14746`), `check_collision` (`L12622`), `project_points_to_brep_faces` (`L14470`), `audit_surface_continuity` (`L14874`), plus mid-loop `occt_is_cancelled()` checks in `verify_mesh_against_brep_exhaustive` (`L15298`) and `deep_heal_shape` (`L4035`).

### Workstream 3 — Shrink Critical Sections (Move Provably Non-OCCT I/O & Formatting Outside Lock)
- Move strictly non-OCCT work outside `g_occt_kernel_mutex`:
  1. `import_stl_shape_scaled` (`L12228–12240`): `std::ifstream` open + `tellg()` 50 MiB size guard before lock acquisition.
  2. `export_step_file_with_schema` / `export_step_ap242_semantic_pmi_impl` / `write_assembly_step_builder`: `sanitize_step_name`, `stem_from_path`, and input struct conversions before lock acquisition; investigate OCCT `STEPControl_Writer::WriteStream` / `BRepTools::Write(shape, ostringstream)` -> unlock -> flush `std::ofstream` to disk outside the global lock (separating slow filesystem flushes from kernel serialization).
  3. `export_brep_ascii` (`L12512`): move `rust::String(oss.str())` allocation/copy outside the lock after `BRepTools::Write(clean, oss)` completes; likewise build the JSON string in `inspect_step_xcaf_pmi_json_impl` (`L17730+`) from extracted plain C++ structs after releasing `g_occt_kernel_mutex`.
  4. **Fix `bench56` `rebuild_shared_mesh` `final_artifacts.chain_hash` update (`rebuild.rs:811–896`):** Update `final_artifacts.chain_hash` when `solid_generation`/`solid_chain_hash` hits after a non-geometric trailing feature (`RefPlane`), eliminating `20` unnecessary `OcctScopedLock` acquisitions during warm-cache lookups (`217.7 ms → ~15 us`).

### Workstream 4 — Per-Thread Wait Telemetry & Mandatory Verification Gate
- Add `thread_local` wait counters alongside process-wide `occt_mutex_profile()`, record aborted/cancelled wait duration in `OcctScopedLock` before throwing `OcctCancelledError`, and print `occt_mutex_wait_ms` delta + `fem_res.{meshing_ms, solve_ms}` inside `bench55`'s `--nocapture` table.
- **Release Gate (Zero Weakened Ceilings):**
  1. `ASan` + `UBSan` + `TSan` validation of `FairOcctMutex` + deferred `~ShapeHandle()` retirement under a dedicated 16-thread OCCT stress + rapid-cancel test in `hainbuch-kernel`.
  2. Deterministic `worker` / `app` contention probes verifying dramatic reduction in `occt_mutex_wait_ms / compute_ms` ratio under FIFO fairness.
  3. **`10/10` consecutive default-concurrency (`10`-thread) runs** of `cargo test --release -p hainbuch-core --test engineering_benchmarks` achieving **`56/56 PASS` (`0` `bench52` `< 1,000 ms` or `bench55` Fillet/Tet10 timeouts)** with **zero** changes to any latency threshold.
