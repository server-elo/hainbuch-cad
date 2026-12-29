//! Controlled OCCT kernel contention, fairness, cancellation, bounded retirement,
//! lock-free history read, and 16-thread deterministic parity lab.

use hainbuch_kernel::{
    acquire_occt_kernel_lock_for_test, drain_retired_occt_resources, occt_global_mutex_profile,
    occt_kernel_mutex_queued_waiters_for_test, occt_memory_ledger, occt_mutex_profile,
    occt_retirement_telemetry, occt_thread_mutex_profile, reset_occt_memory_ledger_high_water,
    reset_occt_mutex_profile, reset_occt_retirement_telemetry, reset_occt_thread_mutex_profile,
    set_occt_retirement_caps_for_test, try_unlock_occt_kernel_mutex_for_test,
    with_occt_cancellation, AssemblyStepPart, BrepSolid, KernelCancelFlag, KernelErrorCode,
    OcctUnlockStatus, PlaneFrame, DEFAULT_OCCT_RETIRE_MAX_BYTES, DEFAULT_OCCT_RETIRE_MAX_SLOTS,
};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Barrier, Mutex, MutexGuard};
use std::thread;
use std::time::{Duration, Instant};

/// Serializes tests within this integration binary that mutate global telemetry or retirement
/// caps so `cargo test --release -p hainbuch-kernel` passes reliably under default parallel
/// test execution without inter-test global state interference.
static LAB_GLOBAL_STATE_LOCK: Mutex<()> = Mutex::new(());

fn lock_lab_global_state() -> MutexGuard<'static, ()> {
    LAB_GLOBAL_STATE_LOCK
        .lock()
        .unwrap_or_else(|e| e.into_inner())
}

fn percentile_ns(sorted: &[u64], p: f64) -> u64 {
    if sorted.is_empty() {
        return 0;
    }
    let idx = (((sorted.len() - 1) as f64) * p).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

fn ns_to_ms(ns: u64) -> f64 {
    (ns as f64) / 1_000_000.0
}

fn build_victim_fixture() -> (BrepSolid, BrepSolid) {
    let base = BrepSolid::make_box([40.0, 30.0, 20.0], [0.0, 0.0, 0.0]).expect("base box");
    let cyl =
        BrepSolid::make_cylinder(5.0, 26.0, [20.0, 15.0, -3.0], [0.0, 0.0, 1.0]).expect("cyl");
    (base, cyl)
}

fn run_victim_step(base: &BrepSolid, cyl: &BrepSolid) -> (u64, u64, u64, f64) {
    let before = occt_thread_mutex_profile();
    let t0 = Instant::now();
    let cut = base.cut(cyl).expect("victim cut");
    let filleted = cut.fillet(&[1], 1.5).expect("victim fillet");
    let mp = filleted.mass_properties();
    drop(filleted);
    drop(cut);
    let elapsed_ns = t0.elapsed().as_nanos() as u64;
    let after = occt_thread_mutex_profile();
    let wait_ns = after.total_wait_ns.saturating_sub(before.total_wait_ns);
    let hold_ns = after.total_hold_ns.saturating_sub(before.total_hold_ns);
    (elapsed_ns, wait_ns, hold_ns, mp.volume_mm3)
}

fn run_hot_barger_step() -> u64 {
    let t0 = Instant::now();
    let b = BrepSolid::make_box([18.0, 14.0, 10.0], [0.0, 0.0, 0.0]).expect("barger box");
    let c = BrepSolid::make_cylinder(3.0, 14.0, [9.0, 7.0, -2.0], [0.0, 0.0, 1.0]).expect("cyl");
    let res = b.cut(&c).expect("barger cut");
    let _ = res.mass_properties();
    t0.elapsed().as_nanos() as u64
}

/// Builds a deterministic multi-hole plate whose fine tessellation holds the OCCT kernel lock
/// for a sustained, predictable window (~250-350 ms in `--release`) without randomness.
fn build_long_holder_solid() -> BrepSolid {
    let plate = BrepSolid::make_box([120.0, 120.0, 16.0], [0.0, 0.0, 0.0]).expect("holder plate");
    let mut holes = Vec::new();
    for ix in 0..4 {
        for iy in 0..4 {
            let x = 20.0 + (ix as f64) * 26.0;
            let y = 20.0 + (iy as f64) * 26.0;
            let hole = BrepSolid::make_cylinder(5.5, 22.0, [x, y, -3.0], [0.0, 0.0, 1.0])
                .expect("holder hole");
            holes.push(hole);
        }
    }
    let refs: Vec<&BrepSolid> = holes.iter().collect();
    let drilled = plate.cut_many(&refs).expect("holder cut_many");
    drilled.fillet(&[1, 2, 3, 4], 1.2).unwrap_or(drilled)
}

fn run_long_holder_op(solid: &BrepSolid) -> (u64, usize) {
    let t0 = Instant::now();
    let mesh = solid.tessellate(0.008, 0.03);
    (t0.elapsed().as_nanos() as u64, mesh.indices.len() / 3)
}

#[derive(Debug, Clone)]
struct ScenarioReport {
    name: &'static str,
    threads: usize,
    victim_ops_total: usize,
    barger_ops_total: usize,
    holder_ops_total: usize,
    victim_wall_p50_ms: f64,
    victim_wall_p95_ms: f64,
    victim_wall_max_ms: f64,
    exact_wait_p50_ms: f64,
    exact_wait_p95_ms: f64,
    exact_wait_max_ms: f64,
    exact_hold_p50_ms: f64,
    stall_ratio_barger_vs_victim: f64,
    mutex_acquisitions: u64,
    mutex_contended: u64,
    mutex_total_wait_ms: f64,
    mutex_max_wait_ms: f64,
}

fn run_contention_scenario(
    name: &'static str,
    n_holders: usize,
    n_bargers: usize,
    n_victims: usize,
    victim_iters_each: usize,
) -> ScenarioReport {
    let total_threads = n_holders + n_bargers + n_victims;
    let barrier = Arc::new(Barrier::new(total_threads));
    let stop = Arc::new(AtomicBool::new(false));
    let active_victims = Arc::new(AtomicU64::new(n_victims as u64));

    let victim_fixtures: Vec<(BrepSolid, BrepSolid)> =
        (0..n_victims).map(|_| build_victim_fixture()).collect();
    let holder_solids: Vec<BrepSolid> = (0..n_holders).map(|_| build_long_holder_solid()).collect();

    let _ = drain_retired_occt_resources();
    reset_occt_mutex_profile();

    let mut holder_handles = Vec::with_capacity(n_holders);
    for solid in holder_solids {
        let b = Arc::clone(&barrier);
        let st = Arc::clone(&stop);
        holder_handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            let mut ops = 0usize;
            b.wait();
            while !st.load(Ordering::Acquire) {
                let _ = run_long_holder_op(&solid);
                ops += 1;
            }
            ops
        }));
    }

    let mut barger_handles = Vec::with_capacity(n_bargers);
    for _ in 0..n_bargers {
        let b = Arc::clone(&barrier);
        let st = Arc::clone(&stop);
        barger_handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            let mut ops = 0usize;
            b.wait();
            while !st.load(Ordering::Acquire) {
                let _ = run_hot_barger_step();
                ops += 1;
            }
            ops
        }));
    }

    let mut victim_handles = Vec::with_capacity(n_victims);
    for fix in victim_fixtures {
        let b = Arc::clone(&barrier);
        let st = Arc::clone(&stop);
        let rem = Arc::clone(&active_victims);
        victim_handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            let mut samples = Vec::with_capacity(victim_iters_each);
            b.wait();
            for _ in 0..victim_iters_each {
                let (wall_ns, wait_ns, hold_ns, vol) = run_victim_step(&fix.0, &fix.1);
                assert!(vol > 10_000.0 && vol.is_finite());
                samples.push((wall_ns, wait_ns, hold_ns));
            }
            if rem.fetch_sub(1, Ordering::AcqRel) == 1 {
                st.store(true, Ordering::Release);
            }
            samples
        }));
    }

    let mut all_wall_ns = Vec::new();
    let mut all_wait_ns = Vec::new();
    let mut all_hold_ns = Vec::new();
    for h in victim_handles {
        for (w, wt, hd) in h.join().expect("victim join") {
            all_wall_ns.push(w);
            all_wait_ns.push(wt);
            all_hold_ns.push(hd);
        }
    }
    let mut barger_ops_total = 0usize;
    for h in barger_handles {
        barger_ops_total += h.join().expect("barger join");
    }
    let mut holder_ops_total = 0usize;
    for h in holder_handles {
        holder_ops_total += h.join().expect("holder join");
    }

    let prof = occt_mutex_profile();
    let _ = drain_retired_occt_resources();

    all_wall_ns.sort_unstable();
    all_wait_ns.sort_unstable();
    all_hold_ns.sort_unstable();

    let barger_per_thread = if n_bargers > 0 {
        (barger_ops_total as f64) / (n_bargers as f64)
    } else {
        0.0
    };
    let victim_per_thread = if n_victims > 0 {
        (all_wall_ns.len() as f64) / (n_victims as f64)
    } else {
        1.0
    };
    let stall_ratio = barger_per_thread / victim_per_thread.max(1.0);

    ScenarioReport {
        name,
        threads: total_threads,
        victim_ops_total: all_wall_ns.len(),
        barger_ops_total,
        holder_ops_total,
        victim_wall_p50_ms: ns_to_ms(percentile_ns(&all_wall_ns, 0.50)),
        victim_wall_p95_ms: ns_to_ms(percentile_ns(&all_wall_ns, 0.95)),
        victim_wall_max_ms: ns_to_ms(*all_wall_ns.last().unwrap_or(&0)),
        exact_wait_p50_ms: ns_to_ms(percentile_ns(&all_wait_ns, 0.50)),
        exact_wait_p95_ms: ns_to_ms(percentile_ns(&all_wait_ns, 0.95)),
        exact_wait_max_ms: ns_to_ms(*all_wait_ns.last().unwrap_or(&0)),
        exact_hold_p50_ms: ns_to_ms(percentile_ns(&all_hold_ns, 0.50)),
        stall_ratio_barger_vs_victim: stall_ratio,
        mutex_acquisitions: prof.acquisitions,
        mutex_contended: prof.contended,
        mutex_total_wait_ms: ns_to_ms(prof.total_wait_ns),
        mutex_max_wait_ms: ns_to_ms(prof.max_wait_ns),
    }
}

#[test]
fn contention_fairness_and_cancel_lab() {
    let _lab_guard = lock_lab_global_state();
    let (v_base, v_cyl) = build_victim_fixture();
    let _ = run_victim_step(&v_base, &v_cyl);
    let warm_holder = build_long_holder_solid();
    let (holder_warm_ns, holder_tris) = run_long_holder_op(&warm_holder);
    drop(warm_holder);
    let _ = drain_retired_occt_resources();
    println!(
        "HOLDER_OP_SERIAL: {:.2} ms (tris={})",
        ns_to_ms(holder_warm_ns),
        holder_tris
    );

    // 1. Serial baseline (1 thread)
    reset_occt_mutex_profile();
    reset_occt_thread_mutex_profile();
    let mut serial_wall_ns = Vec::with_capacity(12);
    let mut serial_hold_ns = Vec::with_capacity(12);
    for _ in 0..12 {
        let (wall_ns, wait_ns, hold_ns, _) = run_victim_step(&v_base, &v_cyl);
        assert_eq!(wait_ns, 0, "serial 1T run must have zero lock wait");
        serial_wall_ns.push(wall_ns);
        serial_hold_ns.push(hold_ns);
    }
    serial_wall_ns.sort_unstable();
    serial_hold_ns.sort_unstable();
    let serial_prof = occt_mutex_profile();
    let serial_tl = occt_thread_mutex_profile();
    assert_eq!(serial_prof.contended, 0);
    assert_eq!(serial_tl.contended, 0);
    assert!(serial_tl.total_hold_ns > 0);

    let mut serial_barger_ns = Vec::with_capacity(12);
    for _ in 0..12 {
        serial_barger_ns.push(run_hot_barger_step());
    }
    serial_barger_ns.sort_unstable();

    println!(
        "SERIAL_1T_VICTIM: wall(p50={:.2}ms p95={:.2}ms max={:.2}ms) hold_p50={:.2}ms acq={} contended={} wait={:.2}ms",
        ns_to_ms(percentile_ns(&serial_wall_ns, 0.50)),
        ns_to_ms(percentile_ns(&serial_wall_ns, 0.95)),
        ns_to_ms(*serial_wall_ns.last().unwrap_or(&0)),
        ns_to_ms(percentile_ns(&serial_hold_ns, 0.50)),
        serial_prof.acquisitions,
        serial_prof.contended,
        ns_to_ms(serial_prof.total_wait_ns),
    );
    println!(
        "SERIAL_1T_BARGER: p50={:.2}ms p95={:.2}ms max={:.2}ms",
        ns_to_ms(percentile_ns(&serial_barger_ns, 0.50)),
        ns_to_ms(percentile_ns(&serial_barger_ns, 0.95)),
        ns_to_ms(*serial_barger_ns.last().unwrap_or(&0)),
    );

    // 2. Controlled 2 / 3 / 4 / 10-thread contention loads
    let scenarios = [
        run_contention_scenario("2T_barger_victim", 0, 1, 1, 16),
        run_contention_scenario("3T_holder_barger_victim", 1, 1, 1, 8),
        run_contention_scenario("4T_holder_barger_2victims", 1, 1, 2, 6),
        run_contention_scenario("10T_holder_2bargers_7victims", 1, 2, 7, 4),
    ];

    for r in &scenarios {
        println!(
            "SCENARIO {}: threads={} v_ops={} b_ops={} h_ops={} | wall(p50={:.2}ms p95={:.2}ms max={:.2}ms) | exact_wait(p50={:.2}ms p95={:.2}ms max={:.2}ms) hold_p50={:.2}ms | stall_ratio={:.2}x | mutex(acq={} cont={} tot_wait={:.2}ms max_wait={:.2}ms)",
            r.name,
            r.threads,
            r.victim_ops_total,
            r.barger_ops_total,
            r.holder_ops_total,
            r.victim_wall_p50_ms,
            r.victim_wall_p95_ms,
            r.victim_wall_max_ms,
            r.exact_wait_p50_ms,
            r.exact_wait_p95_ms,
            r.exact_wait_max_ms,
            r.exact_hold_p50_ms,
            r.stall_ratio_barger_vs_victim,
            r.mutex_acquisitions,
            r.mutex_contended,
            r.mutex_total_wait_ms,
            r.mutex_max_wait_ms,
        );
    }

    // Strict FIFO fairness assertions vs baseline starvation (2T was 8.94x / 907ms max; 10T was 27.38x / 1500ms max!)
    assert!(
        scenarios[0].stall_ratio_barger_vs_victim < 3.0,
        "2T hot-barger must not starve victim under strict FIFO (got {:.2}x)",
        scenarios[0].stall_ratio_barger_vs_victim
    );
    assert!(
        scenarios[0].victim_wall_max_ms < 150.0,
        "2T victim max wall latency must not suffer multi-hundred-ms starvation (got {:.2}ms)",
        scenarios[0].victim_wall_max_ms
    );
    assert!(
        scenarios[3].stall_ratio_barger_vs_victim < 4.0,
        "10T hot-bargers must not starve victims under strict FIFO (got {:.2}x)",
        scenarios[3].stall_ratio_barger_vs_victim
    );

    // 3. Queued cancel + exact cancelled-wait telemetry verification (global AND per-thread!)
    {
        let start_barrier = Arc::new(Barrier::new(2));
        let holder_entered = Arc::new(AtomicBool::new(false));
        let h_solid = build_long_holder_solid();
        let h_bar = Arc::clone(&start_barrier);
        let h_flag = Arc::clone(&holder_entered);

        let holder = thread::spawn(move || {
            h_bar.wait();
            h_flag.store(true, Ordering::Release);
            run_long_holder_op(&h_solid)
        });

        let cancel_flag = KernelCancelFlag::new();
        let v_cancel = cancel_flag.clone();
        let v_bar = Arc::clone(&start_barrier);
        let v_hflag = Arc::clone(&holder_entered);

        let victim = thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            v_bar.wait();
            while !v_hflag.load(Ordering::Acquire) {
                std::hint::spin_loop();
            }
            thread::sleep(Duration::from_millis(15));
            reset_occt_mutex_profile();
            let t_enter = Instant::now();
            let res = with_occt_cancellation(&v_cancel, || {
                BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0])
            });
            let t_exit = Instant::now();
            let prof_compat = occt_mutex_profile();
            let prof_global = occt_global_mutex_profile();
            let prof_thread = occt_thread_mutex_profile();
            (res, t_enter, t_exit, prof_compat, prof_global, prof_thread)
        });

        while !holder_entered.load(Ordering::Acquire) {
            thread::sleep(Duration::from_millis(1));
        }
        thread::sleep(Duration::from_millis(50));
        let t_cancel = Instant::now();
        cancel_flag.cancel();

        let (res, t_enter, t_exit, prof_compat, prof_global, prof_thread) =
            victim.join().expect("queued victim join");
        let (holder_ns, _) = holder.join().expect("queued holder join");
        let err = match res {
            Err(e) => e,
            Ok(_) => panic!("queued victim must be cancelled"),
        };
        assert_eq!(err.code, KernelErrorCode::Cancelled);

        let queued_total_ms = ns_to_ms(t_exit.duration_since(t_enter).as_nanos() as u64);
        let reaction_ms = ns_to_ms(t_exit.saturating_duration_since(t_cancel).as_nanos() as u64);
        println!(
            "CANCEL_QUEUED: holder={:.2}ms queued_total={:.2}ms cancel_reaction={:.3}ms | compat(acq={} cont={} wait={:.3}ms max={:.3}ms) | global(cancel_waits={} cancel_wait={:.3}ms) | thread(cancel_waits={} cancel_wait={:.3}ms hold={:.3}ms)",
            ns_to_ms(holder_ns),
            queued_total_ms,
            reaction_ms,
            prof_compat.acquisitions,
            prof_compat.contended,
            ns_to_ms(prof_compat.total_wait_ns),
            ns_to_ms(prof_compat.max_wait_ns),
            prof_global.cancelled_waits,
            ns_to_ms(prof_global.cancelled_wait_ns),
            prof_thread.cancelled_waits,
            ns_to_ms(prof_thread.cancelled_wait_ns),
            ns_to_ms(prof_thread.total_hold_ns),
        );

        // Cancelled wait time MUST now be accounted in BOTH global and thread-local telemetry!
        assert!(prof_compat.contended >= 1);
        assert!(prof_compat.total_wait_ns >= 10_000_000); // waited ~35 ms
        assert!(prof_compat.max_wait_ns >= 10_000_000);
        assert!(prof_global.cancelled_waits >= 1);
        assert!(prof_global.cancelled_wait_ns >= 10_000_000);
        assert_eq!(prof_thread.cancelled_waits, 1);
        assert_eq!(prof_thread.contended, 1);
        assert!(prof_thread.cancelled_wait_ns >= 10_000_000);
        assert_eq!(prof_thread.total_wait_ns, prof_thread.cancelled_wait_ns);
        assert_eq!(prof_thread.total_hold_ns, 0);
    }

    // 4. Cancel during Stack-Unwind (`~ShapeHandle` Destructor Trap eliminated via bounded retirement!)
    {
        let owned_before = vec![
            BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("local 1"),
            BrepSolid::make_cylinder(6.0, 18.0, [5.0, 5.0, 0.0], [0.0, 0.0, 1.0]).expect("local 2"),
            BrepSolid::make_box([12.0, 14.0, 16.0], [30.0, 0.0, 0.0]).expect("local 3"),
        ];
        let _ = drain_retired_occt_resources();
        reset_occt_retirement_telemetry();

        let start_barrier = Arc::new(Barrier::new(2));
        let holder_entered = Arc::new(AtomicBool::new(false));
        let h_solid = build_long_holder_solid();
        let h_bar = Arc::clone(&start_barrier);
        let h_flag = Arc::clone(&holder_entered);

        let holder = thread::spawn(move || {
            h_bar.wait();
            h_flag.store(true, Ordering::Release);
            run_long_holder_op(&h_solid)
        });

        let cancel_flag = KernelCancelFlag::new();
        let v_cancel = cancel_flag.clone();
        let v_bar = Arc::clone(&start_barrier);
        let v_hflag = Arc::clone(&holder_entered);

        let victim = thread::spawn(move || {
            let local_shapes = owned_before;
            v_bar.wait();
            while !v_hflag.load(Ordering::Acquire) {
                std::hint::spin_loop();
            }
            thread::sleep(Duration::from_millis(15));
            let (res, t_ffi_err) = with_occt_cancellation(&v_cancel, || {
                let r = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]);
                (r, Instant::now())
            });
            drop(local_shapes);
            let t_unwind_done = Instant::now();
            let retire_during_hold = occt_retirement_telemetry();
            (res, t_ffi_err, t_unwind_done, retire_during_hold)
        });

        while !holder_entered.load(Ordering::Acquire) {
            thread::sleep(Duration::from_millis(1));
        }
        thread::sleep(Duration::from_millis(50));
        let t_cancel = Instant::now();
        cancel_flag.cancel();

        let (res, t_ffi_err, t_unwind_done, retire_during_hold) =
            victim.join().expect("unwind victim join");
        let (holder_ns, _) = holder.join().expect("unwind holder join");
        let err = match res {
            Err(e) => e,
            Ok(_) => panic!("unwind victim must be cancelled"),
        };
        assert_eq!(err.code, KernelErrorCode::Cancelled);

        let cancel_to_err_ms =
            ns_to_ms(t_ffi_err.saturating_duration_since(t_cancel).as_nanos() as u64);
        let cancel_to_unwind_ms =
            ns_to_ms(t_unwind_done.saturating_duration_since(t_cancel).as_nanos() as u64);
        let destructor_block_ms = ns_to_ms(
            t_unwind_done
                .saturating_duration_since(t_ffi_err)
                .as_nanos() as u64,
        );
        let _ = drain_retired_occt_resources();
        let retire_after_drain = occt_retirement_telemetry();
        println!(
            "CANCEL_UNWIND_DESTRUCTOR_TRAP: holder={:.2}ms cancel_to_ffi_err={:.3}ms cancel_to_unwind_done={:.3}ms destructor_block={:.3}ms | deferred_during_hold={} pending_after_drain={}",
            ns_to_ms(holder_ns),
            cancel_to_err_ms,
            cancel_to_unwind_ms,
            destructor_block_ms,
            retire_during_hold.deferred_total,
            retire_after_drain.pending_count,
        );
        assert!(
            retire_during_hold.deferred_total >= 3,
            "all 3 local ShapeHandles must have retired non-blockingly while holder held lock"
        );
        assert!(
            destructor_block_ms < 25.0,
            "stack-unwind destructor trap must be eliminated (baseline was ~257ms, got {:.3}ms)",
            destructor_block_ms
        );
        assert_eq!(retire_after_drain.pending_count, 0);
        assert_eq!(retire_after_drain.pending_bytes, 0);
    }
}

#[test]
fn retirement_all_three_destructors_rapid_cancel_and_backpressure() {
    let _lab_guard = lock_lab_global_state();
    let _ = drain_retired_occt_resources();
    reset_occt_retirement_telemetry();
    let defaults = occt_retirement_telemetry();
    assert_eq!(defaults.max_slots, DEFAULT_OCCT_RETIRE_MAX_SLOTS);
    assert_eq!(defaults.max_bytes, DEFAULT_OCCT_RETIRE_MAX_BYTES);

    // 1. Rapid cancel exercising ShapeBatchBuilder (`cut_many`) and AssemblyStepBuilder (`export_assembly_step`)
    //    destructors while a long holder holds the OCCT kernel lock.
    {
        let h_solid = build_long_holder_solid();
        let base_for_batch = BrepSolid::make_box([40.0, 40.0, 20.0], [0.0, 0.0, 0.0]).expect("b");
        let tools_for_batch: Vec<BrepSolid> = (0..4)
            .map(|i| {
                BrepSolid::make_cylinder(
                    3.0,
                    24.0,
                    [10.0 + (i as f64) * 6.0, 20.0, -2.0],
                    [0.0, 0.0, 1.0],
                )
                .expect("tool")
            })
            .collect();
        let part_for_asm = BrepSolid::make_box([15.0, 15.0, 15.0], [0.0, 0.0, 0.0]).expect("p");

        let start_barrier = Arc::new(Barrier::new(3));
        let holder_entered = Arc::new(AtomicBool::new(false));
        let h_bar = Arc::clone(&start_barrier);
        let h_flag = Arc::clone(&holder_entered);
        let holder = thread::spawn(move || {
            h_bar.wait();
            h_flag.store(true, Ordering::Release);
            run_long_holder_op(&h_solid)
        });

        let c_batch = KernelCancelFlag::new();
        let c_batch_w = c_batch.clone();
        let b_bar = Arc::clone(&start_barrier);
        let b_hflag = Arc::clone(&holder_entered);
        let batch_worker = thread::spawn(move || {
            b_bar.wait();
            while !b_hflag.load(Ordering::Acquire) {
                std::hint::spin_loop();
            }
            thread::sleep(Duration::from_millis(15));
            let refs: Vec<&BrepSolid> = tools_for_batch.iter().collect();
            let res = with_occt_cancellation(&c_batch_w, || base_for_batch.cut_many(&refs));
            drop(tools_for_batch);
            drop(base_for_batch);
            (res, Instant::now())
        });

        let c_asm = KernelCancelFlag::new();
        let c_asm_w = c_asm.clone();
        let a_bar = Arc::clone(&start_barrier);
        let a_hflag = Arc::clone(&holder_entered);
        let asm_path =
            std::env::temp_dir().join(format!("hb_c18b_cancel_asm_{}.step", std::process::id()));
        let asm_path_w = asm_path.clone();
        let asm_worker = thread::spawn(move || {
            a_bar.wait();
            while !a_hflag.load(Ordering::Acquire) {
                std::hint::spin_loop();
            }
            thread::sleep(Duration::from_millis(15));
            let parts = [AssemblyStepPart {
                solid: &part_for_asm,
                name: "PartA".to_string(),
                rgba: [0.5, 0.5, 0.5, 1.0],
            }];
            let res = with_occt_cancellation(&c_asm_w, || {
                BrepSolid::export_assembly_step(&asm_path_w, "CancelAsm", &parts)
            });
            drop(part_for_asm);
            (res, Instant::now())
        });

        while !holder_entered.load(Ordering::Acquire) {
            thread::sleep(Duration::from_millis(1));
        }
        thread::sleep(Duration::from_millis(45));
        let t_cancel = Instant::now();
        c_batch.cancel();
        c_asm.cancel();

        let (batch_res, t_batch_done) = batch_worker.join().expect("batch join");
        let (asm_res, t_asm_done) = asm_worker.join().expect("asm join");
        let (holder_ns, _) = holder.join().expect("holder join");
        let _ = std::fs::remove_file(&asm_path);

        let batch_err = match batch_res {
            Err(e) => e,
            Ok(_) => panic!("batch worker should cancel cleanly"),
        };
        let asm_err = match asm_res {
            Err(e) => e,
            Ok(_) => panic!("assembly worker should cancel cleanly"),
        };
        assert_eq!(batch_err.code, KernelErrorCode::Cancelled);
        assert_eq!(asm_err.code, KernelErrorCode::Cancelled);

        let batch_ms = ns_to_ms(t_batch_done.saturating_duration_since(t_cancel).as_nanos() as u64);
        let asm_ms = ns_to_ms(t_asm_done.saturating_duration_since(t_cancel).as_nanos() as u64);
        println!(
            "RAPID_CANCEL_BUILDERS: holder={:.2}ms batch_cancel_and_drop={:.3}ms asm_cancel_and_drop={:.3}ms",
            ns_to_ms(holder_ns),
            batch_ms,
            asm_ms
        );
        assert!(
            batch_ms < 50.0,
            "batch cancel + drop must not wait on holder"
        );
        assert!(
            asm_ms < 50.0,
            "assembly cancel + drop must not wait on holder"
        );

        // Also exercise successful `cut_many` and `export_assembly_step` so `~ShapeBatchBuilder`
        // and `~AssemblyStepBuilder` destroy populated native OCCT lists/vectors cleanly.
        let s1 = BrepSolid::make_box([30.0, 30.0, 15.0], [0.0, 0.0, 0.0]).expect("s1");
        let s2 =
            BrepSolid::make_cylinder(4.0, 20.0, [15.0, 15.0, -2.0], [0.0, 0.0, 1.0]).expect("s2");
        let cut = s1.cut_many(&[&s2]).expect("populated cut_many");
        assert!(cut.mass_properties().volume_mm3 > 10_000.0);
        let ok_asm_path =
            std::env::temp_dir().join(format!("hb_c18b_ok_asm_{}.step", std::process::id()));
        let ok_parts = [
            AssemblyStepPart {
                solid: &s1,
                name: "Base".to_string(),
                rgba: [0.4, 0.5, 0.6, 1.0],
            },
            AssemblyStepPart {
                solid: &cut,
                name: "Drilled".to_string(),
                rgba: [0.6, 0.4, 0.3, 1.0],
            },
        ];
        BrepSolid::export_assembly_step(&ok_asm_path, "OkAsm", &ok_parts)
            .expect("populated export_assembly_step");
        let _ = std::fs::remove_file(&ok_asm_path);
    }

    // 2. Bounded backpressure proof (both slot cap AND byte cap with large tessellated shapes!)
    {
        let _ = drain_retired_occt_resources();
        reset_occt_retirement_telemetry();

        // Pre-build 10 tessellated shapes (each has substantial `retire_bytes_hint`!).
        let shapes_slot_test: Vec<BrepSolid> = (0..10)
            .map(|i| {
                let s = BrepSolid::make_box([25.0 + (i as f64), 20.0, 15.0], [0.0, 0.0, 0.0])
                    .expect("bp box");
                let _ = s.tessellate(0.1, 0.2);
                s
            })
            .collect();

        let _cap_guard = set_occt_retirement_caps_for_test(4, 128 * 1024 * 1024);
        let h_solid = build_long_holder_solid();
        let barrier = Arc::new(Barrier::new(2));
        let holder_entered = Arc::new(AtomicBool::new(false));
        let h_bar = Arc::clone(&barrier);
        let h_flag = Arc::clone(&holder_entered);
        let holder = thread::spawn(move || {
            h_bar.wait();
            h_flag.store(true, Ordering::Release);
            run_long_holder_op(&h_solid)
        });

        let d_bar = Arc::clone(&barrier);
        let d_flag = Arc::clone(&holder_entered);
        let dropper = thread::spawn(move || {
            d_bar.wait();
            while !d_flag.load(Ordering::Acquire) {
                std::hint::spin_loop();
            }
            thread::sleep(Duration::from_millis(15));
            drop(shapes_slot_test);
        });

        dropper.join().expect("slot bp dropper");
        let _ = holder.join().expect("slot bp holder");
        let _ = drain_retired_occt_resources();
        let rt_slot = occt_retirement_telemetry();
        println!(
            "BACKPRESSURE_SLOTS: deferred={} drained={} inline={} bp_sync={} hw_cnt={} pending={} pending_bytes={}",
            rt_slot.deferred_total,
            rt_slot.drained_total,
            rt_slot.inline_destroyed_total,
            rt_slot.backpressure_sync_total,
            rt_slot.high_water_count,
            rt_slot.pending_count,
            rt_slot.pending_bytes,
        );
        assert!(rt_slot.deferred_total >= 4);
        assert!(rt_slot.backpressure_sync_total >= 1);
        assert!(rt_slot.high_water_count <= 4);
        assert_eq!(rt_slot.pending_count, 0);
        assert_eq!(rt_slot.pending_bytes, 0);
        drop(_cap_guard);

        // Byte-cap backpressure with large tessellated shapes: cap sized so >= 1 shape defers
        // (`hw_bytes > 0`) and subsequent drops hit byte-cap backpressure (`bp_sync >= 1`).
        reset_occt_retirement_telemetry();
        let large_shapes: Vec<BrepSolid> = (0..6)
            .map(|_| {
                let s = build_long_holder_solid();
                let _ = s.tessellate(0.05, 0.1);
                s
            })
            .collect();
        let approx_one_shape = (large_shapes[0].native_memory_bytes() as u64).max(64 * 1024);
        let byte_cap = approx_one_shape.saturating_mul(2) + 16 * 1024;
        let _byte_cap_guard = set_occt_retirement_caps_for_test(256, byte_cap);
        let h_solid2 = build_long_holder_solid();
        let barrier2 = Arc::new(Barrier::new(2));
        let holder_entered2 = Arc::new(AtomicBool::new(false));
        let h2_bar = Arc::clone(&barrier2);
        let h2_flag = Arc::clone(&holder_entered2);
        let holder2 = thread::spawn(move || {
            h2_bar.wait();
            h2_flag.store(true, Ordering::Release);
            run_long_holder_op(&h_solid2)
        });
        let d2_bar = Arc::clone(&barrier2);
        let d2_flag = Arc::clone(&holder_entered2);
        let dropper2 = thread::spawn(move || {
            d2_bar.wait();
            while !d2_flag.load(Ordering::Acquire) {
                std::hint::spin_loop();
            }
            thread::sleep(Duration::from_millis(15));
            drop(large_shapes);
        });
        dropper2.join().expect("byte bp dropper");
        let _ = holder2.join().expect("byte bp holder");
        let _ = drain_retired_occt_resources();
        let rt_bytes = occt_retirement_telemetry();
        println!(
            "BACKPRESSURE_BYTES: deferred={} drained={} inline={} bp_sync={} hw_bytes={} max_bytes={} pending={} pending_bytes={}",
            rt_bytes.deferred_total,
            rt_bytes.drained_total,
            rt_bytes.inline_destroyed_total,
            rt_bytes.backpressure_sync_total,
            rt_bytes.high_water_bytes,
            rt_bytes.max_bytes,
            rt_bytes.pending_count,
            rt_bytes.pending_bytes,
        );
        assert!(rt_bytes.deferred_total >= 1);
        assert!(rt_bytes.high_water_bytes > 0);
        assert!(rt_bytes.backpressure_sync_total >= 1);
        assert!(rt_bytes.high_water_bytes <= byte_cap);
        assert_eq!(rt_bytes.pending_count, 0);
        assert_eq!(rt_bytes.pending_bytes, 0);
    }

    // Verify caps restored to defaults after RAII guard drop.
    let restored = occt_retirement_telemetry();
    assert_eq!(restored.max_slots, DEFAULT_OCCT_RETIRE_MAX_SLOTS);
    assert_eq!(restored.max_bytes, DEFAULT_OCCT_RETIRE_MAX_BYTES);
}

#[test]
fn get_shape_history_lock_free_parallel_read_while_holder_and_drops_active() {
    let _lab_guard = lock_lab_global_state();
    let base = BrepSolid::make_box([50.0, 40.0, 25.0], [0.0, 0.0, 0.0]).expect("box");
    let cyl =
        BrepSolid::make_cylinder(6.0, 30.0, [25.0, 20.0, -2.5], [0.0, 0.0, 1.0]).expect("cyl");
    let drilled = base.cut(&cyl).expect("cut");
    let expected_history = drilled.operation_history();
    assert!(
        !expected_history.entries.is_empty(),
        "boolean cut must populate operation_history"
    );

    // Prepare 4 independent reader solids with identical history + 16 sacrificial solids for drops.
    let reader_solids: Vec<BrepSolid> = (0..4)
        .map(|_| {
            let b = BrepSolid::make_box([50.0, 40.0, 25.0], [0.0, 0.0, 0.0]).expect("rbox");
            let c = BrepSolid::make_cylinder(6.0, 30.0, [25.0, 20.0, -2.5], [0.0, 0.0, 1.0])
                .expect("rcyl");
            b.cut(&c).expect("rcut")
        })
        .collect();
    let drop_solids: Vec<BrepSolid> = (0..16)
        .map(|i| {
            BrepSolid::make_box([10.0 + (i as f64), 10.0, 10.0], [0.0, 0.0, 0.0]).expect("drop")
        })
        .collect();

    let h_solid = build_long_holder_solid();
    let barrier = Arc::new(Barrier::new(6));
    let holder_entered = Arc::new(AtomicBool::new(false));

    let h_bar = Arc::clone(&barrier);
    let h_flag = Arc::clone(&holder_entered);
    let holder = thread::spawn(move || {
        h_bar.wait();
        h_flag.store(true, Ordering::Release);
        run_long_holder_op(&h_solid)
    });

    let d_bar = Arc::clone(&barrier);
    let d_flag = Arc::clone(&holder_entered);
    let dropper = thread::spawn(move || {
        d_bar.wait();
        while !d_flag.load(Ordering::Acquire) {
            std::hint::spin_loop();
        }
        thread::sleep(Duration::from_millis(15));
        drop(drop_solids);
    });

    let mut readers = Vec::new();
    for s in reader_solids {
        let r_bar = Arc::clone(&barrier);
        let r_flag = Arc::clone(&holder_entered);
        let exp = expected_history.clone();
        readers.push(thread::spawn(move || {
            r_bar.wait();
            while !r_flag.load(Ordering::Acquire) {
                std::hint::spin_loop();
            }
            thread::sleep(Duration::from_millis(20));
            let t0 = Instant::now();
            for _ in 0..200 {
                let got = s.operation_history();
                assert_eq!(got, exp);
            }
            let elapsed_ms = ns_to_ms(t0.elapsed().as_nanos() as u64);
            // Drop reader solid after timing
            drop(s);
            elapsed_ms
        }));
    }

    let mut max_reader_ms = 0.0_f64;
    for r in readers {
        let ms = r.join().expect("reader join");
        if ms > max_reader_ms {
            max_reader_ms = ms;
        }
    }
    dropper.join().expect("dropper join");
    let (holder_ns, _) = holder.join().expect("holder join");
    let _ = drain_retired_occt_resources();

    println!(
        "LOCK_FREE_HISTORY_READ: holder={:.2}ms max_200_parallel_reads={:.3}ms",
        ns_to_ms(holder_ns),
        max_reader_ms
    );
    assert!(
        max_reader_ms < 25.0,
        "200 parallel lock-free get_shape_history reads must NOT block behind 300ms holder (got {:.3}ms)",
        max_reader_ms
    );
}

#[derive(Debug, Clone)]
struct ParitySnapshot {
    volume_mm3: f64,
    surface_area_mm2: f64,
    num_faces: u32,
    num_edges: u32,
    history_len: usize,
    brep_sha256: String,
    mesh_sha256: Option<String>,
}

fn run_parity_job_a() -> ParitySnapshot {
    let b = BrepSolid::make_box([45.0, 35.0, 22.0], [0.0, 0.0, 0.0]).expect("A box");
    let c =
        BrepSolid::make_cylinder(6.0, 28.0, [22.5, 17.5, -3.0], [0.0, 0.0, 1.0]).expect("A cyl");
    let cut = b.cut(&c).expect("A cut");
    let fil = cut.fillet(&[1, 2], 1.5).expect("A fillet");
    let mp = fil.mass_properties();
    let hist = fil.operation_history();
    let sha = fil.canonical_brep_sha256().expect("A sha");
    ParitySnapshot {
        volume_mm3: mp.volume_mm3,
        surface_area_mm2: mp.surface_area_mm2,
        num_faces: mp.num_faces,
        num_edges: mp.num_edges,
        history_len: hist.entries.len(),
        brep_sha256: sha,
        mesh_sha256: None,
    }
}

fn run_parity_job_b() -> ParitySnapshot {
    let plate = BrepSolid::make_box([60.0, 40.0, 14.0], [0.0, 0.0, 0.0]).expect("B plate");
    let h1 = BrepSolid::make_cylinder(4.0, 20.0, [15.0, 20.0, -3.0], [0.0, 0.0, 1.0]).expect("h1");
    let h2 = BrepSolid::make_cylinder(4.0, 20.0, [45.0, 20.0, -3.0], [0.0, 0.0, 1.0]).expect("h2");
    let drilled = plate.cut_many(&[&h1, &h2]).expect("B cut_many");
    let cham = drilled.chamfer(&[1], 1.0).expect("B chamfer");
    let mp = cham.mass_properties();
    let hist = cham.operation_history();
    let sha = cham.canonical_brep_sha256().expect("B sha");
    ParitySnapshot {
        volume_mm3: mp.volume_mm3,
        surface_area_mm2: mp.surface_area_mm2,
        num_faces: mp.num_faces,
        num_edges: mp.num_edges,
        history_len: hist.entries.len(),
        brep_sha256: sha,
        mesh_sha256: None,
    }
}

fn run_parity_job_c(tag: &str) -> ParitySnapshot {
    let b = BrepSolid::make_box([32.0, 26.0, 18.0], [0.0, 0.0, 0.0]).expect("C box");
    let fil = b.fillet(&[1], 2.0).expect("C fillet");
    let step_path = std::env::temp_dir().join(format!(
        "hb_c18b_parity_{}_{}.step",
        std::process::id(),
        tag
    ));
    fil.export_step(&step_path).expect("C export_step");
    let reimp = BrepSolid::import_step(&step_path).expect("C import_step");
    let _ = std::fs::remove_file(&step_path);
    let cont = reimp.audit_surface_continuity();
    assert!(cont.evaluated_edge_count > 0);
    let mp = reimp.mass_properties();
    let sha = reimp.canonical_brep_sha256().expect("C sha");
    ParitySnapshot {
        volume_mm3: mp.volume_mm3,
        surface_area_mm2: mp.surface_area_mm2,
        num_faces: mp.num_faces,
        num_edges: mp.num_edges,
        history_len: reimp.operation_history().entries.len(),
        brep_sha256: sha,
        mesh_sha256: None,
    }
}

fn run_parity_job_d(tag: &str) -> ParitySnapshot {
    let pts = [
        [0.0, 0.0],
        [36.0, 0.0],
        [36.0, 12.0],
        [14.0, 12.0],
        [14.0, 28.0],
        [0.0, 28.0],
    ];
    let ext = BrepSolid::extrude_polygon(PlaneFrame::front(), &pts, 15.0, false).expect("D ext");
    let fil = ext.fillet(&[1], 1.2).expect("D fillet");
    let asm_path = std::env::temp_dir().join(format!(
        "hb_c18b_parity_asm_{}_{}.step",
        std::process::id(),
        tag
    ));
    let parts = [AssemblyStepPart {
        solid: &fil,
        name: "Bracket".to_string(),
        rgba: [0.3, 0.5, 0.7, 1.0],
    }];
    BrepSolid::export_assembly_step(&asm_path, "ParityAsm", &parts).expect("D asm step");
    let _ = std::fs::remove_file(&asm_path);

    let mesh = fil.tessellate(0.05, 0.15);
    let mesh_sha = mesh.complete_geometry_sha256().expect("D mesh sha");
    let mp = fil.mass_properties();
    let hist = fil.operation_history();
    let sha = fil.canonical_brep_sha256().expect("D sha");
    ParitySnapshot {
        volume_mm3: mp.volume_mm3,
        surface_area_mm2: mp.surface_area_mm2,
        num_faces: mp.num_faces,
        num_edges: mp.num_edges,
        history_len: hist.entries.len(),
        brep_sha256: sha,
        mesh_sha256: Some(mesh_sha),
    }
}

fn assert_parity_exact(label: &str, got: &ParitySnapshot, expected: &ParitySnapshot) {
    assert_eq!(
        got.num_faces, expected.num_faces,
        "{label} face count drift"
    );
    assert_eq!(
        got.num_edges, expected.num_edges,
        "{label} edge count drift"
    );
    assert_eq!(
        got.history_len, expected.history_len,
        "{label} history len drift"
    );
    assert!(
        (got.volume_mm3 - expected.volume_mm3).abs() <= 1e-9,
        "{label} volume drift: got={} expected={}",
        got.volume_mm3,
        expected.volume_mm3
    );
    assert!(
        (got.surface_area_mm2 - expected.surface_area_mm2).abs() <= 1e-9,
        "{label} area drift: got={} expected={}",
        got.surface_area_mm2,
        expected.surface_area_mm2
    );
    assert_eq!(
        got.brep_sha256, expected.brep_sha256,
        "{label} canonical B-Rep SHA-256 mismatch!"
    );
    assert_eq!(
        got.mesh_sha256, expected.mesh_sha256,
        "{label} complete mesh SHA-256 mismatch!"
    );
}

#[test]
fn stress_16_threads_mixed_ops_cancel_and_exact_sha256_parity() {
    let _lab_guard = lock_lab_global_state();
    let _ = drain_retired_occt_resources();
    reset_occt_mutex_profile();
    reset_occt_retirement_telemetry();

    // 1. Compute single-threaded serial ground-truth references
    let ref_a = Arc::new(run_parity_job_a());
    let ref_b = Arc::new(run_parity_job_b());
    let ref_c = Arc::new(run_parity_job_c("serial_ref"));
    let ref_d = Arc::new(run_parity_job_d("serial_ref"));
    let _ = drain_retired_occt_resources();

    // 2. Launch 16 concurrent threads behind a barrier:
    //    - 12 deterministic geometry parity workers (3 per job family A/B/C/D, 3 iters each)
    //    - 4 cancel-storm threads issuing cancellable OCCT calls & dropping intermediate handles
    let barrier = Arc::new(Barrier::new(16));
    let stop_cancels = Arc::new(AtomicBool::new(false));
    let remaining_workers = Arc::new(AtomicU64::new(12));
    let cancelled_hits = Arc::new(AtomicU64::new(0));

    let mut worker_handles = Vec::with_capacity(12);
    for wid in 0..12usize {
        let bar = Arc::clone(&barrier);
        let st = Arc::clone(&stop_cancels);
        let rem = Arc::clone(&remaining_workers);
        let ra = Arc::clone(&ref_a);
        let rb = Arc::clone(&ref_b);
        let rc = Arc::clone(&ref_c);
        let rd = Arc::clone(&ref_d);
        worker_handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            bar.wait();
            for iter in 0..3usize {
                match wid % 4 {
                    0 => assert_parity_exact("JobA", &run_parity_job_a(), &ra),
                    1 => assert_parity_exact("JobB", &run_parity_job_b(), &rb),
                    2 => {
                        let tag = format!("w{wid}_i{iter}");
                        assert_parity_exact("JobC", &run_parity_job_c(&tag), &rc);
                    }
                    _ => {
                        let tag = format!("w{wid}_i{iter}");
                        assert_parity_exact("JobD", &run_parity_job_d(&tag), &rd);
                    }
                }
            }
            if rem.fetch_sub(1, Ordering::AcqRel) == 1 {
                st.store(true, Ordering::Release);
            }
            occt_thread_mutex_profile()
        }));
    }

    let mut cancel_handles = Vec::with_capacity(4);
    for cid in 0..4usize {
        let bar = Arc::clone(&barrier);
        let st = Arc::clone(&stop_cancels);
        let hits = Arc::clone(&cancelled_hits);
        cancel_handles.push(thread::spawn(move || {
            reset_occt_thread_mutex_profile();
            bar.wait();
            let mut round = 0u64;
            while !st.load(Ordering::Acquire) {
                let flag = KernelCancelFlag::new();
                let flag_pulse = flag.clone();
                let delay_us = 200 + ((cid as u64 + round) % 5) * 250;
                let pulser = thread::spawn(move || {
                    thread::sleep(Duration::from_micros(delay_us));
                    flag_pulse.cancel();
                });
                let res = with_occt_cancellation(&flag, || {
                    let b = BrepSolid::make_box([24.0, 24.0, 16.0], [0.0, 0.0, 0.0])?;
                    let c =
                        BrepSolid::make_cylinder(5.0, 20.0, [12.0, 12.0, -2.0], [0.0, 0.0, 1.0])?;
                    b.cut(&c)
                });
                pulser.join().expect("pulser join");
                if let Err(e) = res {
                    assert_eq!(e.code, KernelErrorCode::Cancelled);
                    hits.fetch_add(1, Ordering::Relaxed);
                }
                round += 1;
            }
            occt_thread_mutex_profile()
        }));
    }

    let mut total_worker_acq = 0u64;
    for h in worker_handles {
        let tp = h.join().expect("parity worker join");
        total_worker_acq += tp.acquisitions;
    }
    let mut total_cancel_waits = 0u64;
    for h in cancel_handles {
        let tp = h.join().expect("cancel worker join");
        total_cancel_waits += tp.cancelled_waits;
    }

    let _ = drain_retired_occt_resources();
    let rt = occt_retirement_telemetry();
    let gp = occt_global_mutex_profile();
    println!(
        "STRESS_16T_PARITY_PASS: parity_jobs=36 worker_acq={} cancel_hits={} cancel_waits={} | retire(deferred={} drained={} inline={} bp={} pending={} pending_bytes={}) | global(acq={} cont={} cancel_waits={})",
        total_worker_acq,
        cancelled_hits.load(Ordering::Relaxed),
        total_cancel_waits,
        rt.deferred_total,
        rt.drained_total,
        rt.inline_destroyed_total,
        rt.backpressure_sync_total,
        rt.pending_count,
        rt.pending_bytes,
        gp.acquisitions,
        gp.contended,
        gp.cancelled_waits,
    );
    assert_eq!(rt.pending_count, 0);
    assert_eq!(rt.pending_bytes, 0);
    assert!(total_worker_acq > 0);
}

#[test]
fn idle_reclamation_25_and_256_and_late_enqueue_race_barrier() {
    let _lab_guard = lock_lab_global_state();
    let _ = drain_retired_occt_resources();

    // 1. Deterministic 25-entry and 256-entry barrier tests with real `BrepSolid` drops:
    //    After holder's final unlock to idle (WITHOUT calling `drain_retired_occt_resources()`),
    //    pending_count and pending_bytes MUST immediately be 0!
    for entry_count in [25usize, 256usize] {
        let solids: Vec<BrepSolid> = (0..entry_count)
            .map(|i| {
                BrepSolid::make_box([12.0 + (i as f64) * 0.1, 10.0, 8.0], [0.0, 0.0, 0.0])
                    .expect("idle reclaim box")
            })
            .collect();
        let expected_retired_bytes: u64 = solids.iter().map(|s| s.accounted_memory_bytes()).sum();
        assert!(
            expected_retired_bytes > (entry_count as u64) * 4096,
            "untessellated solids must account realistic > 4096 bytes each (got {expected_retired_bytes} for {entry_count})"
        );

        let _ = drain_retired_occt_resources();
        reset_occt_retirement_telemetry();

        let lock_acquired = Arc::new(Barrier::new(2));
        let ready_to_release = Arc::new(Barrier::new(2));
        let h_acq = Arc::clone(&lock_acquired);
        let h_rel = Arc::clone(&ready_to_release);

        let holder = thread::spawn(move || {
            let guard = acquire_occt_kernel_lock_for_test();
            h_acq.wait();
            h_rel.wait();
            // Final unlock to idle (zero waiters, zero manual drain_retired_occt_resources)!
            drop(guard);
        });

        lock_acquired.wait();
        drop(solids);
        let during_hold = occt_retirement_telemetry();
        assert_eq!(during_hold.pending_count, entry_count as u64);
        assert_eq!(during_hold.pending_bytes, expected_retired_bytes);
        assert_eq!(during_hold.backpressure_sync_total, 0);

        ready_to_release.wait();
        holder.join().expect("idle holder join");

        // NO drain_retired_occt_resources() call! Idle transition MUST reclaim 100%!
        let after_idle = occt_retirement_telemetry();
        println!(
            "IDLE_RECLAIM_{entry_count}: deferred={} drained={} pending={} pending_bytes={} expected_bytes={}",
            after_idle.deferred_total,
            after_idle.drained_total,
            after_idle.pending_count,
            after_idle.pending_bytes,
            expected_retired_bytes
        );
        assert_eq!(after_idle.pending_count, 0);
        assert_eq!(after_idle.pending_bytes, 0);
        assert_eq!(after_idle.deferred_total, entry_count as u64);
        assert_eq!(after_idle.drained_total, entry_count as u64);
    }

    // 2. Active-waiter bounded handoff proof: with 60 retired `BrepSolid`s AND an actively queued
    //    waiter, holder drains only ONE bounded batch (24) before handing off to waiter; then
    //    waiter's final unlock to idle reclaims the remaining 36 with ZERO stranded entries!
    {
        let solids: Vec<BrepSolid> = (0..60usize)
            .map(|i| {
                BrepSolid::make_box([14.0 + (i as f64) * 0.1, 10.0, 8.0], [0.0, 0.0, 0.0])
                    .expect("waiter handoff box")
            })
            .collect();
        let _ = drain_retired_occt_resources();
        reset_occt_retirement_telemetry();

        let lock_acquired = Arc::new(Barrier::new(2));
        let ready_to_release = Arc::new(Barrier::new(2));
        let h_acq = Arc::clone(&lock_acquired);
        let h_rel = Arc::clone(&ready_to_release);

        let holder = thread::spawn(move || {
            let guard = acquire_occt_kernel_lock_for_test();
            h_acq.wait();
            h_rel.wait();
            drop(guard);
        });

        lock_acquired.wait();
        drop(solids);
        assert_eq!(occt_retirement_telemetry().pending_count, 60);

        let waiter = thread::spawn(move || {
            let guard = acquire_occt_kernel_lock_for_test();
            let pending_on_handoff = occt_retirement_telemetry().pending_count;
            drop(guard);
            pending_on_handoff
        });

        while occt_kernel_mutex_queued_waiters_for_test() < 1 {
            thread::yield_now();
        }
        ready_to_release.wait();
        holder.join().expect("handoff holder join");
        let pending_on_handoff = waiter.join().expect("handoff waiter join");

        let after_idle = occt_retirement_telemetry();
        println!(
            "WAITER_BOUNDED_HANDOFF: pending_on_handoff={} after_idle_pending={} after_idle_bytes={}",
            pending_on_handoff, after_idle.pending_count, after_idle.pending_bytes
        );
        assert_eq!(
            pending_on_handoff,
            60 - 24,
            "active waiter must receive handoff after bounded 24-item batch, not starve behind all 60"
        );
        assert_eq!(after_idle.pending_count, 0);
        assert_eq!(after_idle.pending_bytes, 0);
    }

    // 3. Deterministic concurrent late-enqueue race barrier test (48 rounds):
    //    Thread B drops `BrepSolid`s right as Thread A releases final ownership to idle.
    //    ZERO manual `drain_retired_occt_resources()` calls — MUST leave 0 stranded entries every round!
    for round in 0..48usize {
        let batch: Vec<BrepSolid> = (0..4usize)
            .map(|k| {
                BrepSolid::make_box([10.0 + ((round + k) as f64) * 0.05, 10.0, 10.0], [0.0; 3])
                    .expect("race box")
            })
            .collect();
        let locked_bar = Arc::new(Barrier::new(2));
        let race_bar = Arc::new(Barrier::new(2));
        let h_locked = Arc::clone(&locked_bar);
        let h_race = Arc::clone(&race_bar);

        let holder = thread::spawn(move || {
            let guard = acquire_occt_kernel_lock_for_test();
            h_locked.wait();
            h_race.wait();
            drop(guard);
        });

        locked_bar.wait();
        race_bar.wait();
        drop(batch);
        holder.join().expect("race holder join");

        let rt = occt_retirement_telemetry();
        assert_eq!(
            rt.pending_count, 0,
            "late-enqueue race round {round} left {} entries stranded in idle",
            rt.pending_count
        );
        assert_eq!(
            rt.pending_bytes, 0,
            "late-enqueue race round {round} left {} bytes stranded in idle",
            rt.pending_bytes
        );
    }
}

#[test]
fn honest_128mib_memory_ledger_no_4096_placeholder_and_tessellation_deltas() {
    let _lab_guard = lock_lab_global_state();
    let _ = drain_retired_occt_resources();
    reset_occt_retirement_telemetry();
    reset_occt_memory_ledger_high_water();

    let base_ledger = occt_memory_ledger();
    assert_eq!(base_ledger.cap_bytes, DEFAULT_OCCT_RETIRE_MAX_BYTES);
    assert_eq!(base_ledger.cap_slots, DEFAULT_OCCT_RETIRE_MAX_SLOTS);
    assert_eq!(base_ledger.retired_count, 0);
    assert_eq!(base_ledger.retired_bytes, 0);
    assert_eq!(base_ledger.live_underflow_guards, 0);
    assert!(
        base_ledger.real_rss_bytes > 1_000_000,
        "honest ledger must report real OS RSS > 1 MiB (got {})",
        base_ledger.real_rss_bytes
    );

    // (a) Newly built untessellated solids IMMEDIATELY report realistic topological/geometric bytes
    //     proportional to real complexity (NOT static placeholder 4096!) without calling tessellate()!
    let simple_box = BrepSolid::make_box([25.0, 20.0, 15.0], [0.0, 0.0, 0.0]).expect("box");
    let box_accounted = simple_box.accounted_memory_bytes();
    let after_box = occt_memory_ledger();
    assert!(
        box_accounted > 4096,
        "untessellated box must measure realistic topological bytes > 4096 (got {box_accounted})"
    );
    assert_eq!(
        after_box.live_handle_count,
        base_ledger.live_handle_count + 1
    );
    assert_eq!(
        after_box.live_measured_bytes,
        base_ledger.live_measured_bytes + box_accounted
    );
    assert_eq!(box_accounted, simple_box.native_memory_bytes() as u64);

    let complex_plate = build_long_holder_solid();
    let complex_untess = complex_plate.accounted_memory_bytes();
    let after_complex = occt_memory_ledger();
    assert!(
        complex_untess > box_accounted * 2,
        "untessellated 16-hole plate ({complex_untess} B) must measure far more than 6-face box ({box_accounted} B)"
    );
    assert_eq!(
        after_complex.live_handle_count,
        base_ledger.live_handle_count + 2
    );
    assert_eq!(
        after_complex.live_measured_bytes,
        base_ledger.live_measured_bytes + box_accounted + complex_untess
    );

    // (b) Tessellation updates the live ledger delta accurately (no double-counting, shrinks on
    //     coarser re-tessellation after BRepTools::Clean, and zero underflow on drop!).
    let _fine_mesh = complex_plate.tessellate(0.04, 0.08);
    let complex_fine = complex_plate.accounted_memory_bytes();
    let after_fine = occt_memory_ledger();
    assert!(
        complex_fine > complex_untess,
        "fine tessellation ({complex_fine} B) must increase measured bytes above untessellated ({complex_untess} B)"
    );
    assert_eq!(
        after_fine.live_handle_count,
        base_ledger.live_handle_count + 2,
        "tessellation must not double-count live handles"
    );
    assert_eq!(
        after_fine.live_measured_bytes,
        base_ledger.live_measured_bytes + box_accounted + complex_fine,
        "fine tessellation must apply exact delta to live ledger"
    );

    let _coarse_mesh = complex_plate.tessellate(0.5, 0.5);
    let complex_coarse = complex_plate.accounted_memory_bytes();
    let after_coarse = occt_memory_ledger();
    assert!(
        complex_coarse < complex_fine,
        "coarser re-tessellation ({complex_coarse} B) must shrink measured bytes below fine ({complex_fine} B)"
    );
    assert_eq!(
        after_coarse.live_measured_bytes,
        base_ledger.live_measured_bytes + box_accounted + complex_coarse,
        "coarser re-tessellation must apply exact negative delta to live ledger"
    );

    println!(
        "HONEST_LEDGER_MEASUREMENTS: box_untess={}B plate_untess={}B plate_fine={}B plate_coarse={}B real_rss={}B cap={}B",
        box_accounted,
        complex_untess,
        complex_fine,
        complex_coarse,
        after_coarse.real_rss_bytes,
        after_coarse.cap_bytes
    );

    drop(complex_plate);
    drop(simple_box);
    let after_drop = occt_memory_ledger();
    assert_eq!(after_drop.live_handle_count, base_ledger.live_handle_count);
    assert_eq!(
        after_drop.live_measured_bytes,
        base_ledger.live_measured_bytes
    );
    assert_eq!(after_drop.retired_count, 0);
    assert_eq!(after_drop.retired_bytes, 0);
    assert_eq!(
        after_drop.measured_estimated_bytes,
        after_drop.live_measured_bytes
    );
    assert_eq!(after_drop.live_underflow_guards, 0);

    // (c) Deterministic byte-cap backpressure on UNTESSSELLATED complex solids:
    //     With honest topological bytes (~60+ KiB each, NOT 4096 B!), dropping 6 untessellated
    //     drilled plates against a cap of `2 * one_plate + 1024` MUST trigger deterministic
    //     backpressure (`backpressure_sync_total >= 1`) and preserve live+retired byte conservation!
    reset_occt_retirement_telemetry();
    let untess_plates: Vec<BrepSolid> = (0..6).map(|_| build_long_holder_solid()).collect();
    let one_plate_bytes = untess_plates[0].accounted_memory_bytes();
    assert!(
        one_plate_bytes > 20_000,
        "untessellated plate must measure > 20 KiB (got {one_plate_bytes})"
    );
    let byte_cap = one_plate_bytes.saturating_mul(2) + 1024;
    let _cap_guard = set_occt_retirement_caps_for_test(256, byte_cap);

    let lock_acquired = Arc::new(Barrier::new(2));
    let h_acq = Arc::clone(&lock_acquired);
    let release_flag = Arc::new(AtomicBool::new(false));
    let h_rel = Arc::clone(&release_flag);

    let holder = thread::spawn(move || {
        let guard = acquire_occt_kernel_lock_for_test();
        h_acq.wait();
        while !h_rel.load(Ordering::Acquire) {
            thread::sleep(Duration::from_millis(1));
        }
        drop(guard);
    });

    lock_acquired.wait();
    let dropper = thread::spawn(move || {
        drop(untess_plates);
    });

    // Wait until dropper hits byte-cap backpressure and queues on the kernel mutex!
    let t_wait = Instant::now();
    while occt_kernel_mutex_queued_waiters_for_test() < 1 {
        assert!(
            t_wait.elapsed() < Duration::from_secs(5),
            "untessellated plates must engage deterministic byte-cap backpressure"
        );
        thread::yield_now();
    }
    let mid_ledger = occt_memory_ledger();
    assert!(mid_ledger.retired_count >= 2);
    assert!(mid_ledger.retired_bytes >= one_plate_bytes * 2);
    assert!(mid_ledger.retired_bytes <= byte_cap);
    assert_eq!(
        mid_ledger.measured_estimated_bytes,
        mid_ledger.live_measured_bytes + mid_ledger.retired_bytes
    );

    release_flag.store(true, Ordering::Release);
    holder.join().expect("untess bp holder join");
    dropper.join().expect("untess bp dropper join");

    let rt = occt_retirement_telemetry();
    let final_ledger = occt_memory_ledger();
    println!(
        "UNTESSELLATED_BACKPRESSURE: one_plate={}B cap={}B deferred={} drained={} inline={} bp_sync={} hw_bytes={} final_pending={} final_live={}B underflows={}",
        one_plate_bytes,
        byte_cap,
        rt.deferred_total,
        rt.drained_total,
        rt.inline_destroyed_total,
        rt.backpressure_sync_total,
        rt.high_water_bytes,
        rt.pending_count,
        final_ledger.live_measured_bytes,
        final_ledger.live_underflow_guards
    );
    assert!(rt.backpressure_sync_total >= 1);
    assert!(rt.high_water_bytes >= one_plate_bytes * 2);
    assert!(rt.high_water_bytes <= byte_cap);
    assert_eq!(rt.pending_count, 0);
    assert_eq!(rt.pending_bytes, 0);
    assert_eq!(
        final_ledger.live_handle_count,
        base_ledger.live_handle_count
    );
    assert_eq!(
        final_ledger.live_measured_bytes,
        base_ledger.live_measured_bytes
    );
    assert_eq!(final_ledger.live_underflow_guards, 0);
}

#[test]
fn wrong_owner_and_double_unlock_observably_rejected() {
    let _lab_guard = lock_lab_global_state();
    let _ = drain_retired_occt_resources();
    reset_occt_mutex_profile();
    reset_occt_thread_mutex_profile();

    // 1. Idle double unlock -> observably rejected fail-closed!
    assert_eq!(
        try_unlock_occt_kernel_mutex_for_test(),
        OcctUnlockStatus::DoubleUnlock
    );
    let gp1 = occt_global_mutex_profile();
    let tp1 = occt_thread_mutex_profile();
    assert_eq!(gp1.double_unlock_rejections, 1);
    assert_eq!(gp1.wrong_owner_unlock_rejections, 0);
    assert_eq!(tp1.double_unlock_rejections, 1);
    assert_eq!(tp1.wrong_owner_unlock_rejections, 0);

    // 2. Holder holds lock -> non-owner thread calls unlock -> rejected as WrongOwner without
    //    corrupting ownership or waking a queued waiter prematurely!
    let locked_bar = Arc::new(Barrier::new(2));
    let release_flag = Arc::new(AtomicBool::new(false));
    let h_bar = Arc::clone(&locked_bar);
    let h_rel = Arc::clone(&release_flag);

    let holder = thread::spawn(move || {
        let guard = acquire_occt_kernel_lock_for_test();
        h_bar.wait();
        while !h_rel.load(Ordering::Acquire) {
            thread::yield_now();
        }
        drop(guard);
    });

    locked_bar.wait();

    // First wrong-owner unlock from a separate thread.
    let intruder = thread::spawn(|| {
        reset_occt_thread_mutex_profile();
        let status = try_unlock_occt_kernel_mutex_for_test();
        let tp = occt_thread_mutex_profile();
        (status, tp)
    });
    let (intruder_status, intruder_tp) = intruder.join().expect("intruder join");
    assert_eq!(intruder_status, OcctUnlockStatus::WrongOwner);
    assert_eq!(intruder_tp.wrong_owner_unlock_rejections, 1);
    assert_eq!(intruder_tp.double_unlock_rejections, 0);

    // Queue a real OCCT operation behind the holder and confirm a second wrong-owner unlock
    // leaves ownership intact and does NOT prematurely release the waiter!
    let waiter_done = Arc::new(AtomicBool::new(false));
    let w_done = Arc::clone(&waiter_done);
    let waiter = thread::spawn(move || {
        let s = BrepSolid::make_box([10.0, 10.0, 10.0], [0.0, 0.0, 0.0]).expect("waiter box");
        let vol = s.mass_properties().volume_mm3;
        w_done.store(true, Ordering::Release);
        vol
    });

    while occt_kernel_mutex_queued_waiters_for_test() < 1 {
        thread::yield_now();
    }
    assert_eq!(
        try_unlock_occt_kernel_mutex_for_test(),
        OcctUnlockStatus::WrongOwner
    );
    assert!(
        !waiter_done.load(Ordering::Acquire),
        "wrong-owner unlock must never prematurely wake a queued waiter"
    );

    // Release true owner -> waiter acquires cleanly and produces exact geometry!
    release_flag.store(true, Ordering::Release);
    holder.join().expect("unlock test holder join");
    let waiter_vol = waiter.join().expect("unlock test waiter join");
    assert!((waiter_vol - 1000.0).abs() < 1e-6);

    // 3. Second idle double unlock -> observably rejected, lock remains healthy!
    assert_eq!(
        try_unlock_occt_kernel_mutex_for_test(),
        OcctUnlockStatus::DoubleUnlock
    );
    let gp_final = occt_global_mutex_profile();
    let tp_final = occt_thread_mutex_profile();
    println!(
        "UNLOCK_REJECTIONS_PASS: global(wrong_owner={} double={}) main_thread(wrong_owner={} double={})",
        gp_final.wrong_owner_unlock_rejections,
        gp_final.double_unlock_rejections,
        tp_final.wrong_owner_unlock_rejections,
        tp_final.double_unlock_rejections
    );
    assert_eq!(gp_final.wrong_owner_unlock_rejections, 2);
    assert_eq!(gp_final.double_unlock_rejections, 2);
    assert_eq!(tp_final.wrong_owner_unlock_rejections, 1);
    assert_eq!(tp_final.double_unlock_rejections, 2);

    // Verify subsequent OCCT modeling operation works cleanly.
    let probe = BrepSolid::make_box([5.0, 5.0, 5.0], [0.0, 0.0, 0.0]).expect("post-rejection box");
    assert!((probe.mass_properties().volume_mm3 - 125.0).abs() < 1e-6);
}
