# OCCT Kernel Fairness, Bounded Retirement & Core Contention Integrity — Cycle 18B (`v19.24.1`-Kandidat)

> **Scope & Branch Isolation:** Consolidated Cycle 18B (`v19.24.1`-Kandidat) engineering and measurement report on isolated branch `fix/v19-24b-occt-kernel-contention-integrity` (base commit `b6aacf4e4fdbabc30e74588b4d3dbc6568d1ad22`), addressing the explicitly open parallel OCCT lock-contention findings documented in [OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md](./OCCT_LOCK_CONTENTION_DIAGNOSIS_CYCLE17.md).
> **Strict Integrity Guarantees:** Zero timing thresholds weakened or edited (`crates/hainbuch-core/tests/engineering_benchmarks.rs` is **100 % untouched**), zero changes to `Cargo.toml`/`Cargo.lock`/`examples/*` or sibling worktrees, zero global OCCT lock removal (process-wide exclusive OCCT serialization and strict lock order `FairOcctMutex -> g_occt_exchange_mutex -> {state_mu_, retire_mu_}` remain intact), zero non-test panics in `crates/*/src/**/*.rs`, and strict Clippy `0` warnings.
> **Honest Long-Run Soak Status:** This report documents **`2/2`** consecutive full default-10-thread `engineering_benchmarks` runs (**`56/56 PASS`** each) under quiet-host conditions. Combined with `1` planned full release verification run (`= 3` total), **`7` additional consecutive default-10-thread runs remain explicitly OPEN** before the Cycle 17 §5 **`10/10`** soak gate can be closed. This report does **not** claim `10/10`.

---

## 1. Executive Summary & Latency/Throughput Separation

To avoid conflating unrelated runtime layers, all Cycle 18B measurements strictly separate **five distinct performance and responsiveness dimensions**:

| Dimension | Definition | Pre-C18B (`b6aacf4`) Behavior | Post-C18B (`v19.24.1`-Kandidat) Behavior |
|---|---|---|---|
| **1. UI-Submit** | Enqueuing a cancel token or submitting a non-blocking job request | Atomic flag store (`< 0.1 ms`), no lock wakeup notification | Lock-free atomic flag store + event-driven `FairOcctMutex::notify_cancel_waiters()` (`< 0.1 ms`) |
| **2. Job-Cancel (Queued & Unwind)** | Time from `CancellationToken::cancel()` until worker exits queued lock wait **and** unwinds/drops intermediate `BrepSolid` handles | Queued: `1.597 ms` (1 ms polling); Unwind `~ShapeHandle` × 3: **`257.284 ms`** blocked behind active holder; `bench52` 4T wall: **`1.10 s`** | Queued: **`0.276–0.334 ms`** (event-driven); Unwind `~ShapeHandle` × 3: **`0.002 ms`** (no-throw bounded deferred retirement); `bench52` 4T wall: **`0.25–0.27 s`** (**`-76.7%`**) |
| **3. Kernel-Wait** | Time spent waiting to acquire `g_occt_kernel_mutex` | Unfair `std::recursive_timed_mutex` + hot-core barge-in (`2T` max wait **`900.06 ms`**, `10T` max wait **`1,492.80 ms`**, stall ratio **`27.38×`**); cancelled waits **blind (`0.000 ms`)** | Strict intrusive FIFO `FairOcctMutex` (`0` barge-in, `0` heap alloc): `2T` max wait **`4.87 ms`** (**`-99.5%`**), `10T` max wait **`340.65 ms`** (**`-77.2%`**), stall ratio **`1.00×`**; cancelled waits accurately accounted in global & TLS telemetry |
| **4. Kernel-Compute** | Actual exclusive C++ OCCT execution time while holding `g_occt_kernel_mutex` | Exclusive process-global execution (`bench55` Fillet solo `4.79 ms`, Tet10 solo `153.08 ms`, `bench56` cold `21.54 s`) | **Intentionally unchanged** (OCCT `7.9.3` global state remains exclusively serialized; non-OCCT pre/post work trimmed outside lock where safe) |
| **5. Gesamt-Throughput** | Total parallel speedup of multi-thread OCCT-bound workloads across 10 cores | `1.005×` on 4-test OCCT load (`147.57 s` vs. `148.24 s` solo sum) | **`~1.005×` intentionally unchanged** (`147.15–147.58 s` in Serie B): global exclusivity is preserved for memory/allocator/static-state safety while fairness, tail wait, and cancel unwind improve dramatically |

Additional high-leverage Core fix verified in Cycle 18B:
- **`rebuild.rs` Warm-Cache `final_artifacts.chain_hash` Fix:** Eliminated **`30` → `0`** unnecessary OCCT lock acquisitions across `10×` `PartDocument::rebuild_shared_mesh` after a clean trailing `RefPlane` edit (`908.70 us/iter → 14.21 us/iter`, **`63.9×`** faster solo; `bench56` 64-feature warm cache under 4-thread `bench38` contention dropped from **`217,741.4 us` → `39.8–42.9 us`**, **`~5,320×`** faster!), backed by 5 negative stale-safety proofs.

---

## 2. Host, Environment & Measurement Discipline

| Parameter | Verified Value |
|---|---|
| **Host / OS** | `macOS 26.4` (`Build 25E246`), `Apple M1 Max` (`10` physical / `10` logical cores, `64 GiB` RAM) |
| **Toolchain / Kernel / Solvers** | `rustc 1.100.1` / `cargo 1.100.1`, OpenCASCADE **`7.9.3`**, `/opt/homebrew/bin/gmsh` **`4.15.2-git`**, `/opt/homebrew/bin/ccx_2.23` |
| **NIST FTC-07 Cache** | `HAINBUCH_NIST_FTC07_DIR=/Users/lorenc/.gemini/antigravity/scratch/tmp/nist_ftc07_cache` |
| **Mandatory Solver Flags** | `HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 HAINBUCH_REQUIRE_NIST=1` (`0` skips) |
| **Host Quietness** | Sequential execution, `0` competing `cargo`/`rustc`/`gmsh`/`ccx` processes; load averages `2.82–3.74` across all series |

---

## 3. Phase 1 — Kernel Fairness, Bounded Retirement & Lock-Site Audit

Implemented in [occt_fair_lock.hpp](../crates/hainbuch-kernel/cpp/occt_fair_lock.hpp), [occt_bridge.h](../crates/hainbuch-kernel/cpp/occt_bridge.h), [occt_bridge.cpp](../crates/hainbuch-kernel/cpp/occt_bridge.cpp), [lib.rs](../crates/hainbuch-kernel/src/lib.rs), [test_fair_lock_sanitizers.cpp](../crates/hainbuch-kernel/cpp/test_fair_lock_sanitizers.cpp), and [occt_fairness_contention_lab.rs](../crates/hainbuch-kernel/tests/occt_fairness_contention_lab.rs) (Phase 1, `@occt-fair-lock-core`, Board `#409`).

### 3.1 `FairOcctMutex` & `BoundedRetireQueue` Architecture

1. **Strict Reentrant FIFO Mutex (`FairOcctMutex`, `occt_fair_lock.hpp:64–411`):**
   - **Intrusive stack-allocated `WaiterNode` doubly-linked list** protected by leaf mutex `state_mu_` with one `std::condition_variable` per waiter (`0` heap allocations on `lock`/`unlock`, `0` `std::bad_alloc` paths, `0` thundering herd).
   - **Zero hot-core barge-in:** Immediate fast path succeeds **only** when `owner_ == self` (reentrant `++recursion_depth_`) **or** (`owner_ == empty && head_ == nullptr`). Any arrival while `head_ != nullptr` strictly appends to `tail_`.
   - **Direct FIFO handoff & canceled-ticket skip:** Outermost `unlock()` directly hands ownership to `head_` while holding `state_mu_` before `notify_one()` (preventing use-after-return on stack-allocated `WaiterNode`). A cancelled waiter unlinks from head/mid/tail; if cancel races with direct handoff (`node.granted && is_cancelled()`), ownership passes immediately to the next FIFO waiter (`handoff_head_locked()`), preventing lost wakeups and deadlocks.
   - **Event-driven cancel wakeup:** `set_occt_cancel_flag()` triggers `notify_cancel_waiters()` under `state_mu_`, waking cancellable waiters immediately (`~0.28–0.33 ms`) instead of `1 ms` polling (with a `10 ms` safety fallback timeout that preserves queue position).
   - **Global & Thread-Local Telemetry:** Exposes backward-compatible `occt_mutex_profile()` (now including cancelled waits in `contended`, `total_wait_ns`, `max_wait_ns`), detailed `occt_global_mutex_profile()`, and per-thread `occt_thread_mutex_profile()` / `reset_occt_thread_mutex_profile()` (tracking `acquisitions`, `contended`, `cancelled_waits`, `total_wait_ns`, `cancelled_wait_ns`, `max_wait_ns`, `total_hold_ns`).

2. **Bounded No-Throw Deferred Retirement (`BoundedRetireQueue`, `occt_fair_lock.hpp:426–670`):**
   - Strict lock hierarchy: **`FairOcctMutex` → `g_occt_exchange_mutex` → `{state_mu_, retire_mu_}`** (pure leaves; never invoke OCCT or destructors while holding leaf locks).
   - Preallocated ring buffer with **`MAX_RING_SLOTS = 256`**, **`DEFAULT_MAX_BYTES = 128 MiB`**, and **`DRAIN_BATCH_LIMIT = 24`** (stack array drain, `0` heap allocations).
   - `~ShapeHandle()`, `~ShapeBatchBuilder()`, and `~AssemblyStepBuilder()` own plain heap boxes (`OwnedShapeBox`, `OwnedShapeBatchBox`, `OwnedAssemblyPartsBox`). If `g_occt_kernel_mutex` is uncontended/reentrant, they destroy inline; if contended, they defer into `BoundedRetireQueue` (`noexcept`, microsecond leaf lock, zero OCCT calls) and return immediately so cancelling threads never stall on unwind.
   - If slot or byte capacity is exhausted, `retire_mu_` is released **before** synchronously acquiring `FairOcctMutex` in FIFO order (`backpressure_sync_total++`), destroying inline, and draining the queue (zero unbounded growth, zero silent leaks).
   - Outermost `FairOcctMutex::unlock()` runs `pre_unlock_drain_hook` while still holding exclusive logical ownership (`owner_ == self`, `recursion_depth_ == 1`) outside `state_mu_`, draining up to `24` entries per release; `drain_retired_occt_resources()` drains completely until `pending_count == 0`; `atexit` drain + immortal Meyer singleton ensures clean shutdown.

### 3.2 Kernel Contention Lab — Before (`b6aacf4`) vs. After (C18B, `--release`, Quiet Host)

| Fixture | Before Wall max / p95 | After Wall max / p95 | Before Stall Ratio (B/V) | After Stall Ratio (B/V) | Before Mutex Max-Wait | After Mutex Max-Wait |
|---|---:|---:|---:|---:|---:|---:|
| `1T` Serial Victim | `8.11 ms` / `7.75 ms` | `8.17 ms` / `8.07 ms` | — | — | `0.00 ms` | `0.00 ms` |
| `2T` Barger + Victim | `907.59 ms` / `7.91 ms` | **`14.34 ms`** (`-98.4%`) / `14.24 ms` | `8.94×` (`b=143`, `v=16`) | **`0.75×`** (`b=12`, `v=16`) | `900.06 ms` | **`4.87 ms`** (`-99.5%`) |
| `3T` Holder + Barger + Victim | `179.62 ms` / `179.62 ms` (`h=1` starved) | `316.97 ms` / `316.97 ms` (`h=7` fair) | `3.38×` | **`0.88×`** | `231.91 ms` | `305.42 ms` (~1 holder quantum) |
| `4T` Holder + Barger + 2 Victims | `53.30 ms` / `7.89 ms` (`b=1,h=1` starved) | `610.11 ms` / `609.88 ms` (`b=5,h=8` fair) | `0.17×` (convoy) | **`0.83×`** | `383.19 ms` | `320.31 ms` (~1 holder quantum) |
| `10T` Holder + 2 Bargers + 7 Victims | `1,500.56 ms` / `1,485.27 ms` | **`693.37 ms`** (`-53.8%`) / **`693.36 ms`** (`-53.3%`) | **`27.38×`** (`b=219`, `v=28`) | **`1.00×`** (`b=8`, `v=28`, `h=9`) | `1,492.80 ms` | **`340.65 ms`** (`-77.2%`) |
| `CANCEL_QUEUED` | Reaction `1.597 ms`; `occt_mutex_profile()` **blind (`cont=0, wait=0.000 ms`)** | Reaction **`0.276 ms`** (event-driven); **recorded** global (`cont=1, wait=42.418 ms, cancel_waits=1`) + TLS (`cancel_wait=42.418 ms, hold=0 ms`) | — | — | — | — |
| `CANCEL_UNWIND` (`~ShapeHandle` × 3) | `cancel_to_unwind=257.764 ms`, **`destructor_block=257.284 ms`** | `cancel_to_unwind=0.047 ms`, **`destructor_block=0.002 ms`** (`deferred=3, pending_after_drain=0`) | — | — | — | — |

Additional Phase 1 Kernel Verification (`cargo test --release -p hainbuch-kernel`: **`94/94` Unit + `4/4` Integration = `98/98 PASS`**, strict Clippy `0` warnings):
- **Lock-free `get_shape_history`:** `200` parallel reads across `4` threads during an active `330.8 ms` holder + concurrent drops completed in **`0.082 ms`** max.
- **All 3 Destructors & Backpressure Proof:** `batch_cancel_and_drop=0.332 ms`, `asm_cancel_and_drop=0.342 ms`; slot-cap test (`max_slots=4`: `deferred=4, drained=4, bp_sync=1, hw_cnt=4, pending=0`); byte-cap test (`max_bytes=1,070,304`: `deferred=1, drained=1, bp_sync=1, hw_bytes=609,760, pending=0`).
- **16-Thread Kernel Stress & Exact Parity:** `36/36` concurrent kernel jobs (Box/Cut/Fillet, `cut_many`/Chamfer, STEP roundtrip + surface continuity, `export_assembly_step`/Extrude/Fillet/Tessellate) bit-exact against 1-thread serial references (`canonical_brep_sha256`, `complete_geometry_sha256`, `volume_mm3 <= 1e-9`, `surface_area_mm2 <= 1e-9`, `num_faces`, `num_edges`, `operation_history`) with `1,380` concurrent cancels (`1,377` queued cancel waits) and `150` deferred/drained drops (`pending == 0`).

### 3.3 Complete Disposition of All 26 Formerly Non-Cancellable Lock Sites & Critical-Section Trimming

| Category | Count | Sites in `occt_bridge.cpp` | C18B Disposition & Rationale |
|---|---:|---|---|
| **C++ Handle Destructors** | **3** | `~ShapeHandle`, `~ShapeBatchBuilder`, `~AssemblyStepBuilder` | **Converted to bounded `noexcept` deferred retirement** (`MAX_SLOTS=256`, `MAX_BYTES=128 MiB`, leaf lock `retire_mu_`). Eliminates the `bench52` Unwind Destructor Trap while keeping OCCT destruction serialized. |
| **Pure C++ Immutable History Read** | **1** | `get_shape_history` (`occt_bridge.cpp:15520`) | **Lock completely removed** after verifying `face_history`, `deleted_a_faces`, `deleted_b_faces` are plain `std::vector` fields never mutated after `ShapeHandle` construction. |
| **Fallible Batch/Assembly Builders** | **4** | `new_shape_batch_builder`, `add_shape_to_batch`, `new_assembly_step_builder`, `add_assembly_step_part` | **Upgraded to cancellable** (`cancellable_op` wired); Rust callers (`fuse_many`, `cut_many`, `export_assembly_step`) cleanly propagate `Result<..., KernelError>`. |
| **Reentrant XCAF `DocCloser` RAII** | **3** | `DocCloser::~DocCloser()` in `export_step_file_with_schema`, `export_step_ap242_semantic_pmi_impl`, `write_assembly_step_builder` | **Intentionally kept non-cancellable** (`noexcept` RAII cleanup executing reentrantly inside an already-held outer `kernel_lock`). |
| **Infallible Query / Audit FFI Functions** | **15** | `compute_mass_props`, `compute_inertia_props`, `check_collision`, `get_planar_face_frame`, `get_cylindrical_face_tangent`, `measure_min_distance`, `section_slice_2d`, `project_face_boundary_2d`, `project_edges_to_plane_2d`, `validate_geometry_report`, `get_edge_face_adjacency`, `project_points_to_brep_faces`, `estimate_shape_native_memory_bytes`, `audit_surface_continuity`, `audit_healing_face_match` | **Intentionally kept non-cancellable:** Rust FFI wrappers are infallible (no `Result` error channel); throwing `OcctCancelledError` inside these sites would be silently caught and converted to bogus default values (`0.0` volume / `false` collision). |
| **Non-OCCT Work Moved Outside Lock** | **3 groups** | `import_stl_shape_scaled` (`std::ifstream` + 50 MiB size check before lock); `export_brep_ascii` (`rust::String` allocation/copy after lock); `export_step_*` (`stem_from_path` / `sanitize_step_name` before lock) | Reduces hold duration with zero semantic change to OCCT or Safe-I/O behavior. |

### 3.4 Honest Sanitizer Verification Split

| Sanitizer Target | Compiler / Runtime | Scope Tested | Status & Caveat |
|---|---|---|---|
| **Standalone C++ ASan + UBSan** | Apple `clang++` 21 (`-std=c++17 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined`) | Real `occt_fair_lock.hpp` + `test_fair_lock_sanitizers.cpp` (9/9 suites: reentrancy depth 1..8, FIFO vs. hot barger, head/mid/tail cancel skip, exception unwind, backpressure storm `bp=140`, exact 1× destruction, 16T stress, finite shutdown) | **PASS (`exit 0`)** |
| **Standalone C++ TSan** | Apple `clang++` 21 (`-std=c++17 -O1 -g -Wall -Wextra -Werror -fsanitize=thread`) | Same 9/9 suites on real `occt_fair_lock.hpp` (incl. `bp=143` backpressure storm & 16T stress) | **PASS (`exit 0`)** |
| **C++ OCCT-dylib Probe (ASan+UBSan & TSan)** | Apple `clang++` 21 linked directly against Homebrew `libTKernel`/`TKMath`/`TKBRep`/`TKTopAlgo`/`TKPrim`/`TKBO.dylib` | `occt_fair_lock.hpp` + 4-thread OCCT Boolean Cut + deferred `TopoDS_Shape` retirement | **PASS (`exit 0`)** — *Honest caveat: Homebrew `libTK*.dylib` binaries themselves are not TSan-instrumented.* |
| **Full Rust+C++ OCCT-FFI Sanitizer Probe** | Nightly `rustc 1.99.0` (`aarch64-apple-darwin`) | Full `hainbuch-kernel` Rust+C++ FFI linking | **BLOCKED (explicitly NOT counted as PASS):** (1) ASan link error `Undefined symbols: ___asan_version_mismatch_check_apple_clang_2100` (Apple clang 21 C++ ASan ABI vs. rustc-bundled `-lrustc-nightly_rt.asan`); (2) TSan compile error `mixing -Zsanitizer will cause an ABI mismatch` against prebuilt uninstrumented `std` (requires `-Zbuild-std` + sanitizer-instrumented OCCT build). |

---

## 4. Phase 2A — `rebuild.rs` Warm-Cache `chain_hash` Audit & Stale-Safe Fix

### 4.1 Baseline Reproduction (Before Any Edit to `rebuild.rs`)

Before touching [rebuild.rs](../crates/hainbuch-core/src/document/rebuild.rs), a deterministic baseline probe (`sample_hainbuch_flange` + 2 bosses + trailing `RefPlane`, followed by trailing `RefPlane` offset edit → incremental rebuild → `10×` `rebuild_shared_mesh(&mut cache, 0.25)`) was executed in `--release`:

| Path (`10× rebuild_shared_mesh` after trailing `RefPlane` edit) | Baseline (`b6aacf4`) OCCT Locks | Baseline Hold Time | Baseline Avg Latency | Post-Fix (C18B) OCCT Locks | Post-Fix Hold Time | Post-Fix Avg Latency | Improvement |
|---|---:|---:|---:|---:|---:|---:|---:|
| `rebuild_incremental` → `10× rebuild_shared_mesh` | **`30`** | `8,033.75 us` | `908.70 us/iter` | **`0`** | **`0.00 us`** | **`14.21 us/iter`** | **`-100%` locks / `63.9×` faster** |
| `rebuild_incremental_cancellable` (staged) → `10× rebuild_shared_mesh` | **`30`** | `8,167.54 us` | `923.30 us/iter` | **`0`** | **`0.00 us`** | **`14.04 us/iter`** | **`-100%` locks / `65.8×` faster** |

**Root Cause Confirmed:** On a non-geometric trailing edit (`RefPlane`), `rebuild_impl` (`L812–833`) and `rebuild_staged_impl` (`L1379–1398`) hit `final_artifacts` via `solid_generation == fa.solid_generation && last_solid_chain_hash == fa.solid_chain_hash`, returning the cached `Arc<RenderMesh>` without advancing `fa.chain_hash` to `final_chain_hash`. Every subsequent `rebuild_shared_mesh` call missed `prev_hash == Some(fa.chain_hash)` (`L182`), fell into `rebuild_impl`, cloned `EvalState` (`copy_shape` + `~ShapeHandle` + memory query = `3` OCCT locks per lookup = `30` locks per 10 calls), and suffered `133.8×` blowup under `bench38` contention (`217,741.4 us/iter` in C17 Exp B).

### 4.2 Minimal Stale-Safe Fix & Negative Safety Proofs

In [rebuild.rs](../crates/hainbuch-core/src/document/rebuild.rs) (`rebuild_shared_mesh`, `rebuild_impl`, `rebuild_staged_impl`):
1. `fa.chain_hash` is advanced to `final_chain_hash` **if and only if** `!geometry_stale`, clean `solid_generation` + `last_solid_chain_hash` + `deflection_bits` match (`current_solid.is_some()`, `solid_generation > 0`, `last_solid_chain_hash != 0`), **AND** `!has_errors` (zero `Severity::Error` diagnostics in `state.diagnostics`, which already includes `pre_diagnostics`).
2. On cold tessellation (`rebuild_impl` & `rebuild_staged_impl`), if `has_errors` is true, `final_artifacts` is explicitly set to `None` so an errored document can never establish an `O(1)` warm-cache shortcut.
3. In `rebuild_shared_mesh`, the fast path additionally checks `!has_pre_errors` alongside `!prep.geometry_stale` so even an unbound invalid global parameter expression bypasses the `O(1)` shortcut.

Verified in [kernel_fairness_core_lab.rs](../crates/hainbuch-core/tests/kernel_fairness_core_lab.rs) (`warm_cache_trailing_ref_plane_zero_occt_locks_and_stale_safety`):
- **Positive:** `0` OCCT locks, `0 ns` hold time, exact `Arc::ptr_eq`, and bit-identical mesh SHA-256 on both `rebuild_incremental` (`14.21 us/iter`) and staged `rebuild_incremental_cancellable` (`14.04 us/iter`); pre-cancelled staged rebuild preserves cache untouched.
- **Negative 1 — Real Geometric Edit (`Boss_1` `depth_mm += 8.0`):** Direct `rebuild_shared_mesh` cache-misses (`23` OCCT locks), returns new `Arc` + new mesh SHA-256 matching a fresh uncached `doc.rebuild(0.25)` bit-for-bit (`|ΔV| <= 1e-9 mm³`).
- **Negative 2 — Failing Trailing Feature (Warm Cache, `Fillet R=500 mm`):** Emits `Severity::Error` with unchanged `solid_generation` → `rebuild_shared_mesh` cache-misses (`3` OCCT locks; `final_artifacts.chain_hash` NOT poisoned). Removing the failing trailing feature cleanly restores `0`-lock warm hit on the prior valid prefix.
- **Negative 3 — Failing Trailing Feature (Cold Cache):** Fresh cache on errored doc → `rebuild_shared_mesh` cache-misses (`6` OCCT locks).
- **Negative 4 — Unbound Invalid Global Parameter (`"1 / 0"`):** `geometry_stale == false`, `has_pre_errors == true` → `rebuild_shared_mesh` cache-misses (`3` OCCT locks).
- **Negative 5 — Broken Parameter Binding (`"UNKNOWN_PARAM + 5"`):** `geometry_stale == true` → `rebuild_shared_mesh` cache-misses (`8` OCCT locks).

---

## 5. Phase 2A — 16-Thread Mixed Core Stress, Exact Serial Parity & Telemetry Isolation

Implemented and verified in [kernel_fairness_core_lab.rs](../crates/hainbuch-core/tests/kernel_fairness_core_lab.rs) (`HAINBUCH_REQUIRE_GMSH=1 cargo test --release -p hainbuch-core --test kernel_fairness_core_lab`: **`3/3 PASS`** in `27.54 s`).

### 5.1 16-Thread Simultaneous Core Stress (`sixteen_thread_mixed_core_stress_and_exact_serial_parity`)

All 16 threads start on an `Arc<Barrier>` and execute simultaneously against 1-thread serial ground-truth references:

| Thread Group | Concurrency | Core Subsystem Workload | Exact Parity Gate (vs. 1-Thread Serial Reference) | Result |
|---|---:|---|---|---|
| **Group 1** | `3` threads (×2 iters) | Parametric B-Rep rebuild + upstream resize (`40×40×20 → 70×55×32`) + TNP-bound `Fillet` (stale raw ID `999`) + through-hole | `|ΔV| <= 1e-9 mm³`, `|ΔA| <= 1e-9 mm²`, exact `canonical_brep_sha256`, exact `face_id_to_key` & `edge_id_to_key` `BTreeMap`s | **100 % Exact Match** |
| **Group 2** | `2` threads (×2 iters) | STEP AP214/242 export/import roundtrip + geometry validation | `|ΔV| <= 1e-9 mm³`, `|ΔA| <= 1e-9 mm²`, exact `num_faces`/`num_edges`, exact exported & reimported `canonical_brep_sha256` | **100 % Exact Match** |
| **Group 3** | `3` threads | C18 Surfacing: curved cylinder `BoundaryPatchG2` (`SupportedG1Tangent`), planar `SupportedG2Curvature`, and `FreeC0Plate` honesty mode | `|ΔV| <= 1e-9 mm³`, exact `canonical_brep_sha256`, exact `SurfaceSeamContinuityReport` (continuity levels, seam counts, `meets_requested`, position/angle/curvature diffs `<= 1e-12`) | **100 % Exact Match** |
| **Group 4** | `2` threads (×10 iters) | `hainbuch-sketch` 60-segment coupled 2D constraint solve (`BranchPolicy::Preserve`) | Exact `SolveStatus::FullyDefined`, `degrees_of_freedom`, residual `<= 1e-12`, all 61 `(x, y)` coords `<= 1e-12`, AND **`0`** thread-local OCCT acquisitions | **100 % Exact Match** |
| **Group 5** | `2` threads | Conformal B-Rep mass + `canonical_brep_sha256` + `run_fem_analysis` (`ConformalTet10Gmsh`) | `FemStatus::Valid`, `verify_integrity() == true`, exact `num_elements`/`num_nodes`/`num_dofs`, `max_displacement_mm`, `max_von_mises_mpa`, `strain_energy_mj` (`<= 1e-9`) | **100 % Exact Match** |
| **Group 6** | `4` threads (×4 rounds) | Mid-flight cooperative `CancellationToken` aborts on 18-feature `rebuild_incremental_cancellable` + post-cancel clean rebuild on same `RebuildCache` | `16` real mid-flight cancels (`10` queued cancel wait events), `0` panics/hangs, post-cancel clean rebuild bit-exact (`|ΔV| <= 1e-9`, `canonical_brep_sha256`) | **100 % Exact Match** |

**Summary Metrics (`MIXED_16T_CORE_PARITY`):** Wall **`3.73 s`**, `global_acq=1,227`, `global_contended=981`, `global_cancel_waits=10`, `global_max_wait_ms=1,173.90 ms`, `deferred_total=295`, `drain_retired_occt_resources()` → **`pending_count == 0` & `pending_bytes == 0`**, `ScopedOcctCancelGuard::current_thread_stack_depth() == 0` on all 16 threads.

### 5.2 Per-Thread vs. Global Telemetry & Cancelled-Wait Accounting (`per_thread_vs_global_occt_mutex_profile_and_cancelled_wait_accounting`)

- **Pure-Rust 2D Sketch Thread (concurrent with active `341.68 ms` OCCT holder + queued victim):** Observed **`acquisitions=0`**, `contended=0`, `total_wait_ns=0`, `cancelled_waits=0`, `total_hold_ns=0` — proving clean per-thread isolation.
- **Cancelled Core Rebuild Victim:** Queued behind the `341.68 ms` OCCT holder, cancelled after ~35 ms, reacted in **`0.334 ms`**, and recorded `victim_cancel_waits=1`, `victim_cancel_wait_ms=44.36 ms` consistently in `occt_thread_mutex_profile()`, `occt_global_mutex_profile()`, **and** backward-compatible `occt_mutex_profile()` (`global_wait_ms=44.36 ms`, eliminating the Cycle 17 cancelled-wait blind spot).

---

## 6. Controlled Repeated `engineering_benchmarks` Contention Probes (Quiet Host, `engineering_benchmarks.rs` 100 % Unchanged)

### 6.1 Post-Fix Solo Baselines (`--test-threads=1`)

| Benchmark | Key Metrics (Solo Quiet Host, Post-C18B) | Comparison vs. C17 Solo |
|---|---|---|
| `bench52` | Wall `0.04 s` (`0.613 s` proc wall) — **PASS** | `0.04 s` (parity) |
| `bench55` | Wall `1.83 s` (`1.901 s` proc): Bool `5.62 ms`, Fillet `4.67 ms`, STEP `13.96 ms`, 1k Asm `3.46 ms`, 1k Sketch `2.59 ms`, Warm `12.0 us`, Tet10 FEM `138.04 ms` — **PASS** | `1.90 s` mean (parity; Tet10 `153.08 → 138.04 ms`) |
| `bench56` | Wall `21.65 s` (`21.719 s` proc): 64-Feat Cold `21,459.95 ms`, Trailing Edit `3.47 ms`, **Warm Cache `38.6 us`**, 2k Asm `5.28 ms`, 2k BVH `0.70 ms`, RSS `+89.44 MiB` — **PASS** | **Warm Cache `1,627.6 us → 38.6 us` (`42.2×` faster!)** |

### 6.2 Serie A — 5 Consecutive 3-Test Parallel Runs (`bench52_ bench55_ bench56_ --nocapture --test-threads=3`)

*Note: `bench52` asserts `< 1,000 ms` cancel latency internally without printing `lat_ms` on PASS (`engineering_benchmarks.rs` untouched); wall completion time (`test_ok_stamp - runner_start_stamp`) is recorded for every run.*

| Run | Result | `bench52` Wall | `bench55` Bool (`<2500`) | `bench55` Fillet (`<4000`) | `bench55` STEP (`<3000`) | `bench55` Tet10 (`<10000`) | `bench56` Cold (`<120000`) | `bench56` Inc (`<30000`) | `bench56` Warm (`<5e6 us`) | Total Wall |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| *C17 Exp A (Ref)* | *3/3 PASS* | *`< 1.0 s`* | *`339.80 ms`* | *`689.62 ms`* | *`13.81 ms`* | *`612.97 ms`* | *`23,284.25 ms`* | *`3.73 ms`* | *`1,656.1 us`* | *`23.49 s`* |
| **Serie A Run 1** | **3/3 PASS** | `0.157 s` (`+0.226s`) | **`6.66 ms`** | **`4.68 ms`** | `14.01 ms` | **`162.98 ms`** | `23,246.22 ms` | `3.46 ms` | **`40.0 us`** | `23.45 s` (`23.522 s`) |
| **Serie A Run 2** | **3/3 PASS** | `0.161 s` (`+0.232s`) | **`5.90 ms`** | `693.50 ms` | `345.47 ms` | **`153.63 ms`** | `23,198.89 ms` | `3.33 ms` | **`39.1 us`** | `23.39 s` (`23.466 s`) |
| **Serie A Run 3** | **3/3 PASS** | `0.156 s` (`+0.224s`) | **`6.55 ms`** | `704.84 ms` | `357.30 ms` | **`161.38 ms`** | `23,136.69 ms` | `3.75 ms` | **`39.1 us`** | `23.33 s` (`23.403 s`) |
| **Serie A Run 4** | **3/3 PASS** | `0.157 s` (`+0.226s`) | **`6.09 ms`** | `707.05 ms` | `355.27 ms` | **`149.26 ms`** | `23,161.77 ms` | `3.92 ms` | **`39.5 us`** | `23.35 s` (`23.421 s`) |
| **Serie A Run 5** | **3/3 PASS** | `0.160 s` (`+0.231s`) | **`6.13 ms`** | `687.96 ms` | `345.57 ms` | **`162.43 ms`** | `23,209.31 ms` | `3.50 ms` | **`39.3 us`** | `23.40 s` (`23.471 s`) |

**Serie A Verdict (`5/5 PASS`):** `bench55` Boolean Cut dropped from `339.80 ms` to **`5.90–6.66 ms` (`~54×`)**; Tet10 FEM dropped from `612.97 ms` to **`149.26–162.98 ms` (`~3.9×`, near-solo)**; `bench56` warm cache dropped from `1,656.1 us` to **`39.1–40.0 us` (`~42×`)**. When `bench55` Fillet or STEP lands mid-hold behind a single `bench56` `CircularHolePattern` (`~690 ms`) or Boolean (`~345 ms`), FIFO bounds the wait cleanly to **1** single holder quantum (zero multi-hold barge-in stacking).

### 6.3 Serie B — 3 Consecutive 4-Test Parallel Runs (`bench52_ bench55_ bench38_ bench56_ --nocapture --test-threads=4`)

| Run | Result | `bench52` Wall | `bench55` Bool | `bench55` Fillet | `bench55` STEP | `bench55` Tet10 | `bench56` Cold | `bench56` Inc | `bench56` Warm | `bench56` Wall | `bench38` / Total Wall |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| *C17 Exp B (Ref)* | *4/4 PASS* | *`1.10 s`* | *`6.62 ms`* | *`699.75 ms`* | *`14.30 ms`* | *`1,265.44 ms`* | *`27,654.99 ms`* | *`102.44 ms`* | *`217,741.4 us`* | *`30.91 s`* | *`147.50 s` (`147.57 s`)* |
| **Serie B Run 1** | **4/4 PASS** | **`0.265 s`** (`+0.336s`) | `6.07 ms` | `692.76 ms` | `356.40 ms` | **`170.32 ms`** | `27,346.44 ms` | `188.03 ms` | **`40.0 us`** | `27.90 s` | `147.15 s` (`147.231 s`) |
| **Serie B Run 2** | **4/4 PASS** | **`0.256 s`** (`+0.325s`) | `6.20 ms` | `709.65 ms` | `359.51 ms` | **`190.87 ms`** | `27,323.46 ms` | `198.57 ms` | **`42.9 us`** | `27.91 s` | `147.58 s` (`147.659 s`) |
| **Serie B Run 3** | **4/4 PASS** | **`0.249 s`** (`+0.319s`) | `5.96 ms` | `693.82 ms` | `349.18 ms` | **`183.30 ms`** | `27,371.20 ms` | `189.62 ms` | **`39.8 us`** | `27.94 s` | `147.58 s` (`147.655 s`) |

**Serie B Verdict (`3/3 PASS`):**
- **`bench52` Wall:** **`1.10 s` → `0.249–0.265 s`** (**`4.3×` faster / `-76.7%`**) via deferred `~ShapeHandle` retirement + event-driven cancel wakeup.
- **`bench55` Tet10 FEM:** **`1,265.44 ms` → `170.32–190.87 ms`** (**`6.6×–7.4×` faster / `-85.7%`**).
- **`bench56` 64-Feature Warm Cache:** **`217,741.4 us` → `39.8–42.9 us`** (**`~5,320×` faster / `-99.98%`**).
- **Total 4-Test Wall (`bench38`):** `147.15–147.58 s` (`~1.005×` parallel throughput — confirms global OCCT exclusivity is preserved with zero hidden shortcuts).

### 6.4 Serie C — 2 Consecutive Full Default-10-Thread `engineering_benchmarks` Runs (`56` Tests)

Command: `HAINBUCH_NIST_FTC07_DIR=/Users/lorenc/.gemini/antigravity/scratch/tmp/nist_ftc07_cache HAINBUCH_REQUIRE_GMSH=1 HAINBUCH_REQUIRE_CCX=1 HAINBUCH_REQUIRE_NIST=1 cargo test --release -p hainbuch-core --test engineering_benchmarks --no-fail-fast -- --nocapture`

| Run | Result | `bench52` | `bench55` Bool (`<2500`) | `bench55` Fillet (`<4000`) | `bench55` STEP (`<3000`) | `bench55` Tet10 (`<10000`) | `bench56` Cold (`<120000`) | `bench56` Inc (`<30000`) | `bench56` Warm (`<5e6 us`) | `bench38` Stamp | `bench36` / Total Wall |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| *C15/C16 Historic Outliers* | *FAIL* | *`1,202.8 ms` FAIL (C15 R1)* | *`340.89 ms`* | *`15,103.68 ms` FAIL (C15 R2)* | — | *`16,133.14 ms` FAIL (C16)* | — | — | — | — | — |
| **Serie C Run 1** | **`56/56 PASS`** | **PASS** (`+134.83s`) | `1,455.58 ms` | **`7.90 ms`** | `50.69 ms` | **`358.36 ms`** | **`112,696.49 ms`** *(note below)* | `75.66 ms` | **`39.8 us`** | `+343.93s` | `523.75 s` (`523.943 s`) |
| **Serie C Run 2** | **`56/56 PASS`** | **PASS** (`+134.99s`) | `879.56 ms` | **`8.64 ms`** | `124.72 ms` | **`849.52 ms`** | **`113,094.43 ms`** *(note below)* | `79.23 ms` | **`41.9 us`** | `+345.54s` | `525.52 s` (`525.714 s`) |

**Honest Analysis of Serie C (`2/2` × `56/56 PASS`):**
1. **Previously Failing Gates (`bench52` cancel, `bench55` Fillet & Tet10 FEM):** Both runs passed with huge safety margin (`bench52` PASS, `bench55` Fillet `7.90 / 8.64 ms` vs. `< 4,000 ms`, `bench55` Tet10 FEM `358.36 / 849.52 ms` vs. `< 10,000 ms`, `bench55` STEP `50.69 / 124.72 ms` vs. `< 3,000 ms`, `bench56` warm cache `39.8 / 41.9 us`).
2. **Important Honest Observation — `bench56` 64-Feature Cold Build Headroom (`112.70 s` / `113.09 s` vs. `< 120.00 s`):** Under strict 10-thread FIFO fairness alongside `bench36` + `bench38` + 7 active peers, `bench56` no longer barges ahead of shorter tests across its 64 sequential OCCT feature calls; every lock acquisition faithfully waits its turn behind concurrent peers. This keeps `bench52`/`bench55` responsive while pushing `bench56` Cold Build to `93.9%–94.2%` of its `120.0 s` release ceiling (`~6.9–7.3 s` headroom on a quiet M1 Max). Under additional background host load or slower CPUs, `bench56` Cold Build could approach its `120 s` wall-clock ceiling — an inherent consequence of preserving global OCCT serialization (`~1.005×` throughput) under strict FIFO sharing.
3. **Explicit Soak Status (NO `10/10` Claim):** Only **`2`** consecutive Serie C runs (+ `1` planned in the full workspace release run = **`3`** total) have been executed in Cycle 18B. **`7` additional consecutive default-10-thread runs remain OPEN** to satisfy Cycle 17 §5's `10/10` soak criterion.

---

## 7. Open Residual Boundaries & Non-Claims

1. **Global OCCT Serialization Preserved (~`1.005×` Parallel OCCT Throughput):** `FairOcctMutex` eliminates starvation, hot-core barge-in, polling wakeups, and destructor unwind traps, but **does not** parallelize concurrent OCCT C++ algorithms across threads (`libTKernel`/`Standard_MMgt`/`Interface_Static`/`BOPAlgo`/`ChFi3d` global state in OCCT `7.9.3` remains exclusively protected). Multi-thread wall time for purely OCCT-bound workloads stays `~1.0×` the sum of individual compute times.
2. **No Hard Real-Time WCET Bound for Non-Interruptible OCCT Sub-Phases:** Once a thread owns `g_occt_kernel_mutex` inside an uninterruptible OCCT kernel call (`BRepExtrema_DistShapeShape`, `finalize_solid` / `BRepCheck_Analyzer`, `BRepOffsetAPI_MakePipeShell`, `STEPCAFControl_Writer/Reader`, `HLRBRep_Algo::Update/Hide`, `bench56`'s `~690 ms` `CircularHolePattern`, or any of the `15` intentionally non-cancellable infallible query/audit calls), queued FIFO waiters still wait up to that active holder's compute quantum (plus queued peers ahead of them in FIFO order).
3. **`bench56` 64-Feature Cold Build Narrow Headroom Under 10-Thread FIFO Load:** Observed at `112.70–113.09 s` vs. `< 120.00 s` ceiling (`~7 s` margin on a quiet M1 Max); no ceiling was weakened (`engineering_benchmarks.rs` untouched).
4. **Full Rust+C++ OCCT-FFI Sanitizer Linking Blocked on macOS ARM64:** Standalone C++ ASan+UBSan, Standalone C++ TSan, and direct C++ OCCT-dylib ASan+UBSan/TSan probes all passed (`exit 0`), whereas full Rust+C++ OCCT-FFI ASan/TSan remains **blocked** by Apple clang 21 vs. `rustc` ASan runtime symbol mismatch and uninstrumented `std`/Homebrew `libTK*.dylib` (requires Linux Clang/Rust matching toolchain + `-Zbuild-std` + sanitizer-built OCCT).
5. **Long-Run `10/10` Soak & Cross-Platform Coverage:** `7` consecutive full default-10-thread `engineering_benchmarks` runs remain open for the `10/10` soak bar; Linux/Windows CI runs and interactive OS GUI verification remain open.
