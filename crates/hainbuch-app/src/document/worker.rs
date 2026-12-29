//! Non-blocking background engineering worker thread for heavy FEM & Mesh Convergence computations.
//! Keeps the desktop egui / wgpu UI running smoothly at 60+ FPS while Gmsh / PCG solves run.

use crate::document::pdm::cleanup_pdm_temp_file;
use crate::viewport::{compute_visual_3d_diff_with_solid, VisualDiffState};
use crate::workspaces::fem::FemWorkspaceIdentity;
use crate::workspaces::optimize::EvidencePolicyChoice;
use hainbuch_core::assembly::{
    run_motion_study_with_config, AssemblyDocument, MotionStudyConfig, MotionStudyReport,
    MotionStudyRequestIdentity,
};
use hainbuch_core::design_table::{
    stage_design_table_csv_cancellable, DesignTableRequestIdentity, DesignTableValidationOptions,
    StagedDesignTableBatch,
};
use hainbuch_core::drawing::{
    generate_drawing_with_tnp, DrawingDocument, DrawingOutput, DrawingStateIdentity,
};
use hainbuch_core::engineering::EngineeringScenario;
use hainbuch_core::evidence::{
    EngineeringEvidenceGraph, EvidenceStatus, ReleaseDecision, ValidationPolicy,
    NODE_STRUCTURAL_FEM,
};
use hainbuch_core::fem::{
    run_adaptive_mesh_convergence, run_buckling_analysis_on_snapshot,
    run_buckling_analysis_with_context, run_elastoplastic_analysis_on_snapshot,
    run_elastoplastic_analysis_with_context, run_fem_analysis_on_snapshot,
    run_fem_analysis_with_tnp, run_mesh_convergence_with_context, run_modal_analysis_on_snapshot,
    run_modal_analysis_with_context, run_nlgeom_analysis_on_snapshot,
    run_nlgeom_analysis_with_context, run_thermal_analysis_on_snapshot,
    run_thermal_analysis_with_context, run_thermomechanical_analysis_on_snapshot,
    run_thermomechanical_analysis_with_context, AdaptiveConvergenceConfig,
    AdaptiveConvergenceReport, BucklingFemConfig, ElastoplasticFemConfig, FemConfig, FemResult,
    FemSolveSnapshot, MeshConvergenceReport, MeshConvergenceTolerance, ModalAnalysisResult,
    ModalFemConfig, MultiPhysicsReleaseClassification, MultiPhysicsSolverKind, NlgeomFemConfig,
    ThermalFemConfig, ThermoMechanicalFemConfig,
};
use hainbuch_core::fem_physics::{
    BucklingAnalysisResult, ElastoplasticResult, NlgeomResult, ThermalAnalysisResult,
    ThermoMechanicalResult,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::tnp::TnpRegistry;
use hainbuch_core::workholding::{
    optimize_workholding_system_cancellable, WorkholdingOptimizationReport, WorkholdingRequirements,
};
use hainbuch_core::PartDocument;
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, Sender, TryRecvError};
use std::sync::{Arc, Condvar, Mutex, MutexGuard};
use std::thread::JoinHandle;

/// Hard upper bound on simultaneously live background worker threads.
/// When all slots are occupied by uncooperative cancelled jobs, a new submission is placed into
/// the single latest-wins pending slot and dispatched automatically as soon as an in-flight
/// worker finishes — never blocking the UI thread on `JoinHandle::join()` and never spawning
/// unbounded OS threads.
const MAX_IN_FLIGHT_CANCELLED_HANDLES: usize = 4;

type JobClosure = Box<dyn FnOnce(&JobContext) -> Option<BackgroundResult> + Send + 'static>;

struct QueuedJob {
    job_gen: u64,
    label: String,
    job_ctx: JobContext,
    tx: Sender<(u64, BackgroundResult)>,
    work: JobClosure,
}

/// Shared serializer for Cycle 18B contention tests in `hainbuch-app` that observe process-wide
/// OCCT mutex/retirement deltas alongside per-thread TLS profiles.
#[cfg(test)]
pub(crate) fn lock_c18b_contention_test_serializer() -> MutexGuard<'static, ()> {
    static LOCK: Mutex<()> = Mutex::new(());
    LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

/// Thread-local OCCT kernel mutex & wall-time telemetry captured on the OS worker thread
/// for the most recently finished (completed or cooperatively cancelled) background job.
#[cfg(test)]
#[derive(Debug, Clone)]
pub(crate) struct WorkerJobOcctTelemetry {
    pub(crate) job_gen: u64,
    pub(crate) wall_ms: f64,
    pub(crate) cancelled: bool,
    pub(crate) occt_profile: hainbuch_kernel::OcctThreadMutexProfile,
}

struct WorkerPoolInner {
    active_slots: usize,
    pending: Option<QueuedJob>,
    shutting_down: bool,
    #[cfg(test)]
    last_job_telemetry: Option<WorkerJobOcctTelemetry>,
}

fn lock_pool(mutex: &Mutex<WorkerPoolInner>) -> MutexGuard<'_, WorkerPoolInner> {
    match mutex.lock() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    }
}

/// RAII guard for a reserved worker slot.
/// Entered synchronously BEFORE `std::thread::Builder::spawn` so `active_thread_count()` is
/// immediately `>= 1` and live OS threads stay strictly `<= MAX_IN_FLIGHT_CANCELLED_HANDLES`.
/// Released atomically under `pool` mutex once no pending job remains (or on spawn error / panic).
struct WorkerSlotGuard {
    pool: Arc<Mutex<WorkerPoolInner>>,
    pool_cvar: Arc<Condvar>,
    live_threads: Arc<AtomicUsize>,
    disarmed: bool,
}

impl WorkerSlotGuard {
    fn new(
        pool: Arc<Mutex<WorkerPoolInner>>,
        pool_cvar: Arc<Condvar>,
        live_threads: Arc<AtomicUsize>,
    ) -> Self {
        Self {
            pool,
            pool_cvar,
            live_threads,
            disarmed: false,
        }
    }

    fn disarm(&mut self) {
        self.disarmed = true;
    }
}

impl Drop for WorkerSlotGuard {
    fn drop(&mut self) {
        if self.disarmed {
            return;
        }
        let mut inner = lock_pool(&self.pool);
        self.live_threads.fetch_sub(1, Ordering::AcqRel);
        inner.active_slots = inner.active_slots.saturating_sub(1);
        self.pool_cvar.notify_all();
    }
}

fn record_worker_job_telemetry(
    #[cfg_attr(not(test), allow(unused_variables))] pool: &Arc<Mutex<WorkerPoolInner>>,
    job_gen: u64,
    label: &str,
    wall_ms: f64,
    cancelled: bool,
    occt_profile: hainbuch_kernel::OcctThreadMutexProfile,
) {
    log::debug!(
        "bg-worker job '{label}' (gen={job_gen}, cancelled={cancelled}) wall={wall_ms:.2}ms \
         occt_acq={} contended={} cancel_waits={} wait={:.2}ms cancel_wait={:.2}ms hold={:.2}ms",
        occt_profile.acquisitions,
        occt_profile.contended,
        occt_profile.cancelled_waits,
        occt_profile.total_wait_ns as f64 / 1_000_000.0,
        occt_profile.cancelled_wait_ns as f64 / 1_000_000.0,
        occt_profile.total_hold_ns as f64 / 1_000_000.0,
    );
    #[cfg(test)]
    {
        let mut inner = lock_pool(pool);
        inner.last_job_telemetry = Some(WorkerJobOcctTelemetry {
            job_gen,
            wall_ms,
            cancelled,
            occt_profile,
        });
    }
}

fn run_single_job(job: QueuedJob, gen_arc: &Arc<AtomicU64>, pool: &Arc<Mutex<WorkerPoolInner>>) {
    let QueuedJob {
        job_gen,
        label,
        job_ctx,
        tx,
        work,
    } = job;
    hainbuch_kernel::reset_occt_thread_mutex_profile();
    let job_t0 = std::time::Instant::now();
    let outcome = {
        let _occt_cancel_guard =
            hainbuch_kernel::ScopedOcctCancelGuard::bind(job_ctx.cancellation.kernel_flag());
        if job_ctx.is_cancelled() || gen_arc.load(Ordering::Acquire) != job_gen {
            drop(work);
            record_worker_job_telemetry(
                pool,
                job_gen,
                &label,
                job_t0.elapsed().as_secs_f64() * 1000.0,
                true,
                hainbuch_kernel::occt_thread_mutex_profile(),
            );
            return;
        }
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| work(&job_ctx)))
    };
    if job_ctx.is_cancelled() || gen_arc.load(Ordering::Acquire) != job_gen {
        drop(outcome);
        record_worker_job_telemetry(
            pool,
            job_gen,
            &label,
            job_t0.elapsed().as_secs_f64() * 1000.0,
            true,
            hainbuch_kernel::occt_thread_mutex_profile(),
        );
        return;
    }
    record_worker_job_telemetry(
        pool,
        job_gen,
        &label,
        job_t0.elapsed().as_secs_f64() * 1000.0,
        false,
        hainbuch_kernel::occt_thread_mutex_profile(),
    );
    match outcome {
        Ok(Some(res)) => {
            let _ = tx.send((job_gen, res));
        }
        Ok(None) | Err(_) => {
            let _ = tx.send((job_gen, BackgroundResult::WorkerAborted { label }));
        }
    }
}

struct PdmTempGuard(Option<PathBuf>);
impl Drop for PdmTempGuard {
    fn drop(&mut self) {
        if let Some(ref tp) = self.0 {
            cleanup_pdm_temp_file(tp);
        }
    }
}

#[allow(clippy::enum_variant_names, clippy::large_enum_variant)]
pub enum BackgroundResult {
    FemAnalysis {
        doc_name: String,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity: FemWorkspaceIdentity,
        job_cfg: FemConfig,
        result: Box<FemResult>,
    },
    FemConvergence {
        doc_name: String,
        mesh_revision: u64,
        report: MeshConvergenceReport,
    },
    FemAdaptiveConvergence {
        doc_name: String,
        mesh_revision: u64,
        report: Box<AdaptiveConvergenceReport>,
    },
    FemModal {
        doc_name: String,
        mesh_revision: u64,
        result: ModalAnalysisResult,
    },
    FemThermal {
        doc_name: String,
        mesh_revision: u64,
        result: Result<ThermalAnalysisResult, String>,
    },
    FemThermoMechanical {
        doc_name: String,
        mesh_revision: u64,
        result: Result<ThermoMechanicalResult, String>,
    },
    FemBuckling {
        doc_name: String,
        mesh_revision: u64,
        result: Result<BucklingAnalysisResult, String>,
    },
    FemElastoplastic {
        doc_name: String,
        mesh_revision: u64,
        result: Result<ElastoplasticResult, String>,
    },
    FemNlgeom {
        doc_name: String,
        mesh_revision: u64,
        result: Result<NlgeomResult, String>,
    },
    DrawingGeneration {
        doc_name: String,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity: DrawingStateIdentity,
        output: Box<DrawingOutput>,
    },
    Visual3dDiff {
        doc_name: String,
        mesh_revision: u64,
        result: Result<VisualDiffState, String>,
    },
    EvidenceGraphRefresh {
        doc_name: String,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity_sha256: String,
        scenario_sha256: String,
        policy_choice: EvidencePolicyChoice,
        graph: Box<EngineeringEvidenceGraph>,
        decision: ReleaseDecision,
        refresh_note: String,
    },
    WorkholdingOptimization {
        doc_name: String,
        job_generation: u64,
        captured_identity_sha256: String,
        result: Result<Box<WorkholdingOptimizationReport>, String>,
    },
    MotionStudy {
        assembly_name: String,
        job_generation: u64,
        captured_identity: MotionStudyRequestIdentity,
        report: Box<MotionStudyReport>,
    },
    DesignTableValidation {
        doc_name: String,
        job_generation: u64,
        captured_identity: DesignTableRequestIdentity,
        batch: Box<StagedDesignTableBatch>,
    },
    WorkerAborted {
        label: String,
    },
}

pub struct BackgroundWorker {
    active_label: Option<String>,
    active_gen: u64,
    gen_counter: Arc<AtomicU64>,
    active_job: Option<JobContext>,
    live_threads: Arc<AtomicUsize>,
    pool: Arc<Mutex<WorkerPoolInner>>,
    pool_cvar: Arc<Condvar>,
    rx: Option<Receiver<(u64, BackgroundResult)>>,
    handles: Vec<JoinHandle<()>>,
}

impl Default for BackgroundWorker {
    fn default() -> Self {
        Self {
            active_label: None,
            active_gen: 0,
            gen_counter: Arc::new(AtomicU64::new(0)),
            active_job: None,
            live_threads: Arc::new(AtomicUsize::new(0)),
            pool: Arc::new(Mutex::new(WorkerPoolInner {
                active_slots: 0,
                pending: None,
                shutting_down: false,
                #[cfg(test)]
                last_job_telemetry: None,
            })),
            pool_cvar: Arc::new(Condvar::new()),
            rx: None,
            handles: Vec::new(),
        }
    }
}

impl Drop for BackgroundWorker {
    fn drop(&mut self) {
        self.cancel_current();
        let dropped_pending = {
            let mut inner = lock_pool(&self.pool);
            inner.shutting_down = true;
            inner.pending.take()
        };
        if let Some(pending) = dropped_pending {
            pending.job_ctx.cancel();
            drop(pending);
        }
        for handle in self.handles.drain(..) {
            let _ = handle.join();
        }
        // Guarantee every slot (including any finished handle detached by non-blocking reap)
        // has fully decremented `live_threads` and exited before Drop completes.
        let mut inner = lock_pool(&self.pool);
        while inner.active_slots > 0 {
            inner = match self.pool_cvar.wait(inner) {
                Ok(guard) => guard,
                Err(poisoned) => poisoned.into_inner(),
            };
        }
    }
}

impl BackgroundWorker {
    pub fn is_busy(&self) -> bool {
        self.rx.is_some()
    }

    pub fn active_label(&self) -> Option<&str> {
        self.active_label.as_deref()
    }

    /// Cooperative job progress in `[0.0, 1.0]` for the currently running background solver.
    pub fn progress_fraction(&self) -> f32 {
        self.active_job
            .as_ref()
            .map(JobContext::progress_fraction)
            .unwrap_or(0.0)
    }

    /// Number of currently live background worker threads (drops to `0` once cancelled jobs exit).
    pub fn active_thread_count(&self) -> usize {
        self.live_threads.load(Ordering::Acquire)
    }

    /// Returns the thread-local OCCT mutex & wall-time telemetry captured for the most recently
    /// finished (completed or cooperatively cancelled) background worker job.
    #[cfg(test)]
    pub(crate) fn last_job_occt_telemetry(&self) -> Option<WorkerJobOcctTelemetry> {
        lock_pool(&self.pool).last_job_telemetry.clone()
    }

    /// Deterministic test helper: blocks on `pool_cvar` (zero sleep-polling jitter) until all
    /// worker threads have finished unwinding and no pending job remains.
    #[cfg(test)]
    pub(crate) fn wait_until_idle(&self, timeout: std::time::Duration) -> bool {
        let deadline = std::time::Instant::now() + timeout;
        let mut inner = lock_pool(&self.pool);
        while inner.active_slots > 0 || inner.pending.is_some() {
            let Some(rem) = deadline.checked_duration_since(std::time::Instant::now()) else {
                return false;
            };
            match self.pool_cvar.wait_timeout(inner, rem) {
                Ok((guard, _)) => inner = guard,
                Err(poisoned) => inner = poisoned.into_inner().0,
            }
        }
        true
    }

    /// Non-blocking cleanup of already-exited `JoinHandle`s.
    /// NEVER calls `.join()` on the UI thread; live handles stay tracked for `Drop`.
    fn reap_finished_handles(&mut self) {
        self.handles.retain(|handle| !handle.is_finished());
    }

    fn next_job(&mut self) -> (u64, Arc<AtomicU64>, JobContext) {
        if let Some(prev) = self.active_job.take() {
            prev.cancel();
        }
        let g = self.gen_counter.fetch_add(1, Ordering::AcqRel) + 1;
        self.active_gen = g;
        let job = JobContext::new();
        self.active_job = Some(job.clone());
        (g, Arc::clone(&self.gen_counter), job)
    }

    /// Schedules a tracked background job with bounded asynchronous backpressure + latest-wins:
    /// - NEVER calls `.join()` on the UI thread (sub-millisecond submit latency even when all
    ///   slots are busy with uncooperative cancelled jobs),
    /// - Strictly bounds live OS worker threads to `<= MAX_IN_FLIGHT_CANCELLED_HANDLES`,
    /// - Places overflow submissions into a single latest-wins pending slot (immediately cancelling
    ///   and dropping any older superseded pending closure) that is automatically dispatched by
    ///   the first exiting worker thread without requiring constant UI polling,
    /// - Binds `ScopedOcctCancelGuard` per job so C++ `occt_is_cancelled()` observes cancellation,
    /// - Catches panics and propagates failures cleanly as `BackgroundResult::WorkerAborted` for
    ///   the active winning generation while ignoring cancelled/superseded aborts.
    fn spawn_job<F>(&mut self, label: String, work: F) -> Result<(), String>
    where
        F: FnOnce(&JobContext) -> Option<BackgroundResult> + Send + 'static,
    {
        self.reap_finished_handles();
        let (job_gen, gen_arc, job_ctx) = self.next_job();
        let (tx, rx) = mpsc::channel();
        let queued = QueuedJob {
            job_gen,
            label: label.clone(),
            job_ctx,
            tx,
            work: Box::new(work),
        };

        let (slot_guard, superseded_pending) = {
            let mut inner = lock_pool(&self.pool);
            let old_pending = inner.pending.take();
            if inner.active_slots >= MAX_IN_FLIGHT_CANCELLED_HANDLES {
                inner.pending = Some(queued);
                drop(inner);
                if let Some(old) = old_pending {
                    old.job_ctx.cancel();
                    drop(old);
                }
                self.active_label = Some(label);
                self.rx = Some(rx);
                return Ok(());
            }
            inner.active_slots += 1;
            self.live_threads.fetch_add(1, Ordering::AcqRel);
            (
                WorkerSlotGuard::new(
                    Arc::clone(&self.pool),
                    Arc::clone(&self.pool_cvar),
                    Arc::clone(&self.live_threads),
                ),
                old_pending,
            )
        };

        // Drop any superseded pending closure outside the pool mutex.
        if let Some(old) = superseded_pending {
            old.job_ctx.cancel();
            drop(old);
        }

        let pool_arc = Arc::clone(&self.pool);
        let cvar_arc = Arc::clone(&self.pool_cvar);
        let live_arc = Arc::clone(&self.live_threads);
        let handle = std::thread::Builder::new()
            .name("hainbuch-bg-worker".to_string())
            .spawn(move || {
                let mut slot_guard = slot_guard;
                let mut current = queued;
                loop {
                    run_single_job(current, &gen_arc, &pool_arc);
                    let mut inner = lock_pool(&pool_arc);
                    if !inner.shutting_down {
                        if let Some(next_job) = inner.pending.take() {
                            current = next_job;
                            continue;
                        }
                    }
                    // Release slot atomically inside the same critical section where `pending`
                    // was observed empty so no pending job can ever be stranded without a worker.
                    live_arc.fetch_sub(1, Ordering::AcqRel);
                    inner.active_slots = inner.active_slots.saturating_sub(1);
                    slot_guard.disarm();
                    cvar_arc.notify_all();
                    break;
                }
            })
            .map_err(|e| {
                if let Some(job) = self.active_job.take() {
                    job.cancel();
                }
                format!("Hintergrund-Thread konnte nicht gestartet werden: {e}")
            })?;
        self.active_label = Some(label);
        self.rx = Some(rx);
        self.handles.push(handle);
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_fem_analysis(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity: FemWorkspaceIdentity,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        cfg: FemConfig,
        tnp_registry: Option<TnpRegistry>,
        bound_snapshot: Option<FemSolveSnapshot>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        enum WorkerFemInput {
            Bound(FemSolveSnapshot),
            Exploratory {
                solid: BrepSolid,
                mesh: Arc<RenderMesh>,
                mass_props: MassProperties,
                tnp_registry: Option<TnpRegistry>,
            },
        }
        let worker_input = match bound_snapshot {
            Some(snap) => {
                if cfg.material != snap.material() {
                    return Err(format!(
                        "Werkstoff-Mismatch vor FEM-Solve: FemConfig.material={:?} vs. Snapshot.material={:?}",
                        cfg.material,
                        snap.material()
                    ));
                }
                WorkerFemInput::Bound(snap)
            }
            None => WorkerFemInput::Exploratory {
                solid: solid.deep_copy().map_err(|e| e.to_string())?,
                mesh,
                mass_props,
                tnp_registry,
            },
        };
        self.spawn_job("FEM-Analyse".into(), move |job_ctx| {
            let result = match worker_input {
                WorkerFemInput::Bound(snap) => {
                    match run_fem_analysis_on_snapshot(&snap, &cfg, job_ctx) {
                        Ok(r) => r,
                        Err(e) => {
                            return if job_ctx.is_cancelled() {
                                None
                            } else {
                                Some(BackgroundResult::WorkerAborted {
                                    label: format!("FEM-Analyse: {e}"),
                                })
                            };
                        }
                    }
                }
                WorkerFemInput::Exploratory {
                    solid,
                    mesh,
                    mass_props,
                    tnp_registry,
                } => run_fem_analysis_with_tnp(
                    &solid,
                    &mesh,
                    &mass_props,
                    &cfg,
                    tnp_registry.as_ref(),
                    job_ctx,
                ),
            };
            Some(BackgroundResult::FemAnalysis {
                doc_name,
                mesh_revision,
                job_generation,
                captured_identity,
                job_cfg: cfg,
                result: Box::new(result),
            })
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_fem_convergence(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        cfg: FemConfig,
        levels: Vec<usize>,
        tnp_registry: Option<TnpRegistry>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        self.spawn_job("Netzkonvergenz (3 Stufen)".into(), move |job_ctx| {
            let report = run_mesh_convergence_with_context(
                &solid_copy,
                &mesh,
                &mass_props,
                &cfg,
                &levels,
                MeshConvergenceTolerance::default(),
                tnp_registry.as_ref(),
                job_ctx,
            );
            Some(BackgroundResult::FemConvergence {
                doc_name,
                mesh_revision,
                report,
            })
        })
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_fem_adaptive_convergence(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        cfg: FemConfig,
        adaptive_cfg: AdaptiveConvergenceConfig,
        tnp_registry: Option<TnpRegistry>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        self.spawn_job("Adaptive Netzkonvergenz".into(), move |job_ctx| {
            let report = run_adaptive_mesh_convergence(
                &solid_copy,
                &mesh,
                &mass_props,
                &cfg,
                &adaptive_cfg,
                tnp_registry.as_ref(),
                job_ctx,
            );
            Some(BackgroundResult::FemAdaptiveConvergence {
                doc_name,
                mesh_revision,
                report: Box::new(report),
            })
        })
    }

    /// Explicit release-governance tier for multi-physics worker jobs.
    pub fn multiphysics_release_classification(
        kind: MultiPhysicsSolverKind,
    ) -> MultiPhysicsReleaseClassification {
        kind.release_classification()
    }

    /// Snapshot-bound 3D modal FEM submission sealing a document-bound Schema v3
    /// `MultiPhysicsIntegrityCertificate` (fails closed synchronously on material mismatch).
    #[allow(dead_code)]
    pub fn submit_fem_modal_on_snapshot(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        snapshot: FemSolveSnapshot,
        cfg: ModalFemConfig,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        if cfg.base.material != snapshot.material() {
            return Err(format!(
                "Werkstoff-Mismatch vor Modal-FEM-Solve: ModalFemConfig.base.material={:?} vs. Snapshot.material={:?}",
                cfg.base.material,
                snapshot.material()
            ));
        }
        let num_modes = cfg.num_modes;
        self.spawn_job(
            format!("Modalanalyse ({num_modes} Moden, modellgebunden v3)"),
            move |job_ctx| match run_modal_analysis_on_snapshot(&snapshot, &cfg, job_ctx) {
                Ok(result) => Some(BackgroundResult::FemModal {
                    doc_name,
                    mesh_revision,
                    result,
                }),
                Err(e) => {
                    if job_ctx.is_cancelled() {
                        None
                    } else {
                        Some(BackgroundResult::WorkerAborted {
                            label: format!("Modalanalyse: {e}"),
                        })
                    }
                }
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_fem_modal(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        cfg: FemConfig,
        num_modes: usize,
        tnp_registry: Option<TnpRegistry>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        self.spawn_job(
            format!("Modalanalyse ({num_modes} Moden)"),
            move |job_ctx| {
                let result = run_modal_analysis_with_context(
                    &solid_copy,
                    &mesh,
                    &mass_props,
                    &cfg,
                    num_modes,
                    tnp_registry.as_ref(),
                    job_ctx,
                );
                Some(BackgroundResult::FemModal {
                    doc_name,
                    mesh_revision,
                    result,
                })
            },
        )
    }

    /// Snapshot-bound 3D steady-state thermal FEM submission sealing a document-bound Schema v3
    /// `MultiPhysicsIntegrityCertificate` (fails closed synchronously on material mismatch).
    #[allow(dead_code)]
    pub fn submit_fem_thermal_on_snapshot(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        snapshot: FemSolveSnapshot,
        cfg: ThermalFemConfig,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        if cfg.base.material != snapshot.material() {
            return Err(format!(
                "Werkstoff-Mismatch vor Thermal-FEM-Solve: ThermalFemConfig.base.material={:?} vs. Snapshot.material={:?}",
                cfg.base.material,
                snapshot.material()
            ));
        }
        self.spawn_job(
            "3D-Thermik-FEM (modellgebunden v3)".into(),
            move |job_ctx| {
                let result = run_thermal_analysis_on_snapshot(&snapshot, &cfg, job_ctx);
                Some(BackgroundResult::FemThermal {
                    doc_name,
                    mesh_revision,
                    result,
                })
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_fem_thermal(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        cfg: FemConfig,
        hot_temp_c: f64,
        cold_temp_c: f64,
        conductivity_w_mk: f64,
        tnp_registry: Option<TnpRegistry>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        self.spawn_job("3D-Thermik-FEM".into(), move |job_ctx| {
            let result = run_thermal_analysis_with_context(
                &solid_copy,
                &mesh,
                &mass_props,
                &cfg,
                hot_temp_c,
                cold_temp_c,
                conductivity_w_mk,
                tnp_registry.as_ref(),
                job_ctx,
            );
            Some(BackgroundResult::FemThermal {
                doc_name,
                mesh_revision,
                result,
            })
        })
    }

    /// Snapshot-bound coupled 3D thermo-mechanical FEM submission sealing a document-bound
    /// Schema v3 `MultiPhysicsIntegrityCertificate` (fails closed synchronously on material mismatch).
    #[allow(dead_code)]
    pub fn submit_fem_thermomechanical_on_snapshot(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        snapshot: FemSolveSnapshot,
        cfg: ThermoMechanicalFemConfig,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        if cfg.base.material != snapshot.material() {
            return Err(format!(
                "Werkstoff-Mismatch vor ThermoMechanical-FEM-Solve: ThermoMechanicalFemConfig.base.material={:?} vs. Snapshot.material={:?}",
                cfg.base.material,
                snapshot.material()
            ));
        }
        self.spawn_job(
            "Thermo-Mechanik-FEM (modellgebunden v3)".into(),
            move |job_ctx| {
                let result = run_thermomechanical_analysis_on_snapshot(&snapshot, &cfg, job_ctx);
                Some(BackgroundResult::FemThermoMechanical {
                    doc_name,
                    mesh_revision,
                    result,
                })
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_fem_thermomechanical(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        cfg: FemConfig,
        hot_temp_c: f64,
        cold_temp_c: f64,
        ref_temp_c: f64,
        conductivity_w_mk: f64,
        alpha_per_k: f64,
        tnp_registry: Option<TnpRegistry>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        self.spawn_job("Thermo-Mechanik-FEM".into(), move |job_ctx| {
            let result = run_thermomechanical_analysis_with_context(
                &solid_copy,
                &mesh,
                &mass_props,
                &cfg,
                hot_temp_c,
                cold_temp_c,
                ref_temp_c,
                conductivity_w_mk,
                alpha_per_k,
                tnp_registry.as_ref(),
                job_ctx,
            );
            Some(BackgroundResult::FemThermoMechanical {
                doc_name,
                mesh_revision,
                result,
            })
        })
    }

    /// Snapshot-bound 3D linear eigenvalue buckling FEM submission sealing a document-bound
    /// Schema v3 `MultiPhysicsIntegrityCertificate` (fails closed synchronously on material mismatch).
    #[allow(dead_code)]
    pub fn submit_fem_buckling_on_snapshot(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        snapshot: FemSolveSnapshot,
        cfg: BucklingFemConfig,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        if cfg.base.material != snapshot.material() {
            return Err(format!(
                "Werkstoff-Mismatch vor Buckling-FEM-Solve: BucklingFemConfig.base.material={:?} vs. Snapshot.material={:?}",
                cfg.base.material,
                snapshot.material()
            ));
        }
        let num_modes = cfg.num_modes;
        self.spawn_job(
            format!("Eigenwert-Beulen ({num_modes} Moden, modellgebunden v3)"),
            move |job_ctx| {
                let result = run_buckling_analysis_on_snapshot(&snapshot, &cfg, job_ctx);
                Some(BackgroundResult::FemBuckling {
                    doc_name,
                    mesh_revision,
                    result,
                })
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_fem_buckling(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        cfg: FemConfig,
        num_modes: usize,
        tnp_registry: Option<TnpRegistry>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        self.spawn_job(
            format!("Eigenwert-Beulen ({num_modes} Moden)"),
            move |job_ctx| {
                let result = run_buckling_analysis_with_context(
                    &solid_copy,
                    &mesh,
                    &mass_props,
                    &cfg,
                    num_modes,
                    tnp_registry.as_ref(),
                    job_ctx,
                );
                Some(BackgroundResult::FemBuckling {
                    doc_name,
                    mesh_revision,
                    result,
                })
            },
        )
    }

    /// Snapshot-bound 3D Total-Lagrangian NLGEOM FEM submission sealing a document-bound Schema v3
    /// `MultiPhysicsIntegrityCertificate` (fails closed synchronously on material mismatch).
    #[allow(dead_code)]
    pub fn submit_fem_nlgeom_on_snapshot(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        snapshot: FemSolveSnapshot,
        cfg: NlgeomFemConfig,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        if cfg.base.material != snapshot.material() {
            return Err(format!(
                "Werkstoff-Mismatch vor NLGEOM-FEM-Solve: NlgeomFemConfig.base.material={:?} vs. Snapshot.material={:?}",
                cfg.base.material,
                snapshot.material()
            ));
        }
        let num_load_steps = cfg.num_load_steps;
        self.spawn_job(
            format!("NLGEOM ({num_load_steps} Schritte, modellgebunden v3)"),
            move |job_ctx| {
                let result = run_nlgeom_analysis_on_snapshot(&snapshot, &cfg, job_ctx);
                Some(BackgroundResult::FemNlgeom {
                    doc_name,
                    mesh_revision,
                    result,
                })
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_fem_nlgeom(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        cfg: FemConfig,
        num_load_steps: usize,
        tnp_registry: Option<TnpRegistry>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let cls = Self::multiphysics_release_classification(MultiPhysicsSolverKind::Nlgeom);
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        self.spawn_job(
            format!("NLGEOM ({num_load_steps} Schritte, {cls:?}, unbound)"),
            move |job_ctx| {
                let result = run_nlgeom_analysis_with_context(
                    &solid_copy,
                    &mesh,
                    &mass_props,
                    &cfg,
                    num_load_steps,
                    tnp_registry.as_ref(),
                    job_ctx,
                );
                Some(BackgroundResult::FemNlgeom {
                    doc_name,
                    mesh_revision,
                    result,
                })
            },
        )
    }

    /// Snapshot-bound 3D J2 elastoplastic FEM submission sealing a document-bound Schema v3
    /// `MultiPhysicsIntegrityCertificate` (fails closed synchronously on material mismatch).
    #[allow(dead_code)]
    pub fn submit_fem_elastoplastic_on_snapshot(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        snapshot: FemSolveSnapshot,
        cfg: ElastoplasticFemConfig,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        if cfg.base.material != snapshot.material() {
            return Err(format!(
                "Werkstoff-Mismatch vor Elastoplastic-FEM-Solve: ElastoplasticFemConfig.base.material={:?} vs. Snapshot.material={:?}",
                cfg.base.material,
                snapshot.material()
            ));
        }
        let num_load_steps = cfg.num_load_steps;
        self.spawn_job(
            format!("Elastoplastizitaet J2 ({num_load_steps} Lastschritte, modellgebunden v3)"),
            move |job_ctx| {
                let result = run_elastoplastic_analysis_on_snapshot(&snapshot, &cfg, job_ctx);
                Some(BackgroundResult::FemElastoplastic {
                    doc_name,
                    mesh_revision,
                    result,
                })
            },
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn submit_fem_elastoplastic(
        &mut self,
        doc_name: String,
        mesh_revision: u64,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        cfg: FemConfig,
        tangent_modulus_mpa: f64,
        num_load_steps: usize,
        tnp_registry: Option<TnpRegistry>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let cls = Self::multiphysics_release_classification(MultiPhysicsSolverKind::Elastoplastic);
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        self.spawn_job(
            format!("Elastoplastizitaet J2 ({num_load_steps} Lastschritte, {cls:?}, unbound)"),
            move |job_ctx| {
                let result = run_elastoplastic_analysis_with_context(
                    &solid_copy,
                    &mesh,
                    &mass_props,
                    &cfg,
                    tangent_modulus_mpa,
                    num_load_steps,
                    tnp_registry.as_ref(),
                    job_ctx,
                );
                Some(BackgroundResult::FemElastoplastic {
                    doc_name,
                    mesh_revision,
                    result,
                })
            },
        )
    }

    /// Generates an ISO 216 technical drawing (OCCT HLR projection + SVG/DXF) off the UI thread,
    /// stamped with a monotonic `job_generation` and immutable composite `DrawingStateIdentity`.
    #[allow(clippy::too_many_arguments)]
    pub fn submit_drawing_generation(
        &mut self,
        doc: PartDocument,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity: DrawingStateIdentity,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        mass_grams: f64,
        cfg: DrawingDocument,
        tnp_registry: Option<TnpRegistry>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let doc_name = doc.name.clone();
        self.spawn_job("2D-Zeichnung (OCCT HLR)".into(), move |_job_ctx| {
            let output = generate_drawing_with_tnp(
                &doc,
                &solid_copy,
                &mesh,
                &mass_props,
                mass_grams,
                &cfg,
                tnp_registry.as_ref(),
            );
            Some(BackgroundResult::DrawingGeneration {
                doc_name,
                mesh_revision,
                job_generation,
                captured_identity,
                output: Box::new(output),
            })
        })
    }

    /// Runs a 3D OCCT boolean revision diff off the UI thread and automatically removes any
    /// private Git-PDM temporary checkout file via RAII guard (even on worker panic or cancellation).
    #[allow(clippy::too_many_arguments)]
    pub fn submit_visual_3d_diff(
        &mut self,
        current_doc: PartDocument,
        mesh_revision: u64,
        current_solid: &BrepSolid,
        baseline_path: PathBuf,
        baseline_label: String,
        diff_revision: u64,
        cleanup_temp_path: Option<PathBuf>,
    ) -> Result<(), String> {
        let temp_guard = PdmTempGuard(cleanup_temp_path);
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = current_solid.deep_copy().map_err(|e| e.to_string())?;
        let doc_name = current_doc.name.clone();
        self.spawn_job("3D-Revisionsvergleich".into(), move |_job_ctx| {
            let _pdm_guard = temp_guard;
            let result = compute_visual_3d_diff_with_solid(
                &current_doc,
                Some(&solid_copy),
                &baseline_path,
                baseline_label,
                diff_revision,
            );
            Some(BackgroundResult::Visual3dDiff {
                doc_name,
                mesh_revision,
                result,
            })
        })
    }

    /// Rebuilds/synchronizes the active document's [`EngineeringEvidenceGraph`] off the UI thread,
    /// stamped with a monotonic `job_generation`, `captured_identity_sha256`, `scenario_sha256`,
    /// and `policy_choice`. Reuses unaffected valid nodes (including `NODE_STRUCTURAL_FEM`) via
    /// incremental sync and attaches an already-verified active FEM solve when present.
    #[allow(clippy::too_many_arguments)]
    pub fn submit_evidence_graph_refresh(
        &mut self,
        doc: PartDocument,
        deflection_mm: f64,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity_sha256: String,
        scenario: EngineeringScenario,
        policy_choice: EvidencePolicyChoice,
        existing_graph: Option<EngineeringEvidenceGraph>,
        expected_fem_cfg: Option<FemConfig>,
        active_verified_fem: Option<(FemResult, FemConfig)>,
    ) -> Result<(), String> {
        self.submit_evidence_graph_refresh_impl(
            doc,
            deflection_mm,
            mesh_revision,
            job_generation,
            captured_identity_sha256,
            scenario,
            policy_choice,
            existing_graph,
            expected_fem_cfg,
            active_verified_fem,
            #[cfg(test)]
            None,
        )
    }

    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn submit_evidence_graph_refresh_with_test_gate(
        &mut self,
        doc: PartDocument,
        deflection_mm: f64,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity_sha256: String,
        scenario: EngineeringScenario,
        policy_choice: EvidencePolicyChoice,
        existing_graph: Option<EngineeringEvidenceGraph>,
        expected_fem_cfg: Option<FemConfig>,
        active_verified_fem: Option<(FemResult, FemConfig)>,
        gate: EvidenceJobTestGate,
    ) -> Result<(), String> {
        self.submit_evidence_graph_refresh_impl(
            doc,
            deflection_mm,
            mesh_revision,
            job_generation,
            captured_identity_sha256,
            scenario,
            policy_choice,
            existing_graph,
            expected_fem_cfg,
            active_verified_fem,
            Some(gate),
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn submit_evidence_graph_refresh_impl(
        &mut self,
        doc: PartDocument,
        deflection_mm: f64,
        mesh_revision: u64,
        job_generation: u64,
        captured_identity_sha256: String,
        scenario: EngineeringScenario,
        policy_choice: EvidencePolicyChoice,
        existing_graph: Option<EngineeringEvidenceGraph>,
        expected_fem_cfg: Option<FemConfig>,
        active_verified_fem: Option<(FemResult, FemConfig)>,
        #[cfg(test)] gate: Option<EvidenceJobTestGate>,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let doc_name = doc.name.clone();
        let scenario_sha256 = scenario.scenario_digest_sha256();
        let policy = policy_choice.to_policy();
        self.spawn_job(
            "Evidence Graph (Inkrementell + SHA-256)".into(),
            move |job_ctx| {
                #[cfg(test)]
                if let Some(ref g) = gate {
                    if g.stage == EvidenceJobTestStage::BeforeRebuild {
                        let _ = g.entered_tx.send(());
                        if let Some(ref rx) = g.release_rx {
                            let _ = rx.recv();
                        }
                    }
                }
                if job_ctx.is_cancelled() {
                    return None;
                }
                job_ctx.set_progress(0.10);
                #[cfg(test)]
                if let Some(ref g) = gate {
                    if g.stage == EvidenceJobTestStage::DuringRebuildStart {
                        let _ = g.entered_tx.send(());
                    }
                }
                let mut doc = doc;
                let mut rebuild_cache = hainbuch_core::RebuildCache::default();
                let mut build = doc.rebuild_incremental_cancellable(
                    &mut rebuild_cache,
                    deflection_mm,
                    Some(&job_ctx.cancellation),
                );
                #[cfg(test)]
                if build.cancelled {
                    if let Some(ref g) = gate {
                        g.observed_rebuild_cancelled.store(true, Ordering::Release);
                    }
                }
                if build.cancelled || job_ctx.is_cancelled() {
                    return None;
                }
                if doc.has_external_linked_cad_sources() {
                    let audit = doc.reconcile_linked_cad_sources(Some(&build));
                    if !audit.effective_material_verified {
                        build.mass_grams = 0.0;
                    }
                }
                job_ctx.set_progress(0.35);
                let (mut graph, mut refresh_note) = match existing_graph {
                    Some(mut existing) if existing.part_name == doc.name => {
                        #[cfg(test)]
                        if let Some(ref g) = gate {
                            g.observed_graph_sync_entered.store(true, Ordering::Release);
                        }
                        let outcome = existing.sync_fem_evidence_for_live_model(
                            &doc,
                            &build,
                            expected_fem_cfg.as_ref(),
                            &scenario,
                            &policy,
                        );
                        (
                            existing,
                            format!("Inkrementell synchronisiert ({:?})", outcome.status),
                        )
                    }
                    _ => {
                        #[cfg(test)]
                        if let Some(ref g) = gate {
                            g.observed_graph_build_entered
                                .store(true, Ordering::Release);
                        }
                        (
                            EngineeringEvidenceGraph::build(&doc, &build, &scenario),
                            "Erstaufbau abgeschlossen".to_string(),
                        )
                    }
                };
                #[cfg(test)]
                if let Some(ref g) = gate {
                    if g.stage == EvidenceJobTestStage::AfterGraphBuildOrSync {
                        let _ = g.entered_tx.send(());
                        if let Some(ref rx) = g.release_rx {
                            let _ = rx.recv();
                        }
                    }
                }
                if job_ctx.is_cancelled() {
                    return None;
                }
                job_ctx.set_progress(0.80);
                if let Some((fem_res, mut fem_cfg)) = active_verified_fem {
                    let already_valid = graph
                        .nodes
                        .get(NODE_STRUCTURAL_FEM)
                        .is_some_and(|n| n.status == EvidenceStatus::Valid);
                    if !already_valid && build.solid.is_some() && !build.geometry_stale {
                        #[cfg(test)]
                        if let Some(ref g) = gate {
                            g.observed_fem_attach_entered.store(true, Ordering::Release);
                        }
                        fem_cfg.material = doc.material;
                        match graph.attach_fem_evidence_to_ledger(
                            &doc, &build, &fem_res, &fem_cfg, 1.5,
                        ) {
                            Ok(rev_key) => {
                                let short_rev =
                                    &rev_key.model_hash.0[..rev_key.model_hash.0.len().min(12)];
                                refresh_note = format!(
                                    "{refresh_note} | FEM-Nachweis fuer Revision {short_rev} verankert"
                                );
                            }
                            Err(err) => {
                                refresh_note =
                                    format!("{refresh_note} | FEM-Attach blockiert: {err}");
                            }
                        }
                    }
                }
                #[cfg(test)]
                if let Some(ref g) = gate {
                    if g.stage == EvidenceJobTestStage::AfterFemAttach {
                        let _ = g.entered_tx.send(());
                        if let Some(ref rx) = g.release_rx {
                            let _ = rx.recv();
                        }
                    }
                }
                if job_ctx.is_cancelled() {
                    return None;
                }
                let decision = graph.evaluate_release(&policy);
                job_ctx.set_progress(1.0);
                Some(BackgroundResult::EvidenceGraphRefresh {
                    doc_name,
                    mesh_revision,
                    job_generation,
                    captured_identity_sha256,
                    scenario_sha256,
                    policy_choice,
                    graph: Box::new(graph),
                    decision,
                    refresh_note,
                })
            },
        )
    }

    /// Runs the 3-stage multi-fidelity precision workholding optimization funnel off the UI thread,
    /// cooperatively observing [`JobContext::cancellation`] and stamping the result with a monotonic
    /// `job_generation` and `captured_identity_sha256`.
    pub fn submit_workholding_optimization(
        &mut self,
        doc_name: String,
        job_generation: u64,
        captured_identity_sha256: String,
        req: WorkholdingRequirements,
        policy: ValidationPolicy,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        self.spawn_job(
            "Multi-Fidelity Spannmittel-Optimierung".into(),
            move |job_ctx| {
                if job_ctx.is_cancelled() {
                    return None;
                }
                job_ctx.set_progress(0.15);
                let res = optimize_workholding_system_cancellable(
                    &req,
                    &policy,
                    Some(&job_ctx.cancellation),
                );
                if job_ctx.is_cancelled() {
                    return None;
                }
                job_ctx.set_progress(1.0);
                Some(BackgroundResult::WorkholdingOptimization {
                    doc_name,
                    job_generation,
                    captured_identity_sha256,
                    result: res.map(Box::new),
                })
            },
        )
    }

    /// Runs a kinematic assembly motion study off the UI thread, cooperatively observing
    /// [`JobContext::cancellation`] (bound to `ScopedOcctCancelGuard` inside `spawn_job`) and
    /// stamping the result with a monotonic `job_generation` and immutable
    /// [`MotionStudyRequestIdentity`].
    pub fn submit_motion_study(
        &mut self,
        assembly: AssemblyDocument,
        job_generation: u64,
        captured_identity: MotionStudyRequestIdentity,
        config: MotionStudyConfig,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let assembly_name = assembly.name.clone();
        self.spawn_job(
            format!("Bewegungsstudie ({assembly_name})"),
            move |job_ctx| {
                if job_ctx.is_cancelled() {
                    return None;
                }
                job_ctx.set_progress(0.10);
                let report =
                    run_motion_study_with_config(&assembly, &config, Some(&job_ctx.cancellation));
                if job_ctx.is_cancelled() {
                    return None;
                }
                job_ctx.set_progress(1.0);
                Some(BackgroundResult::MotionStudy {
                    assembly_name,
                    job_generation,
                    captured_identity,
                    report: Box::new(report),
                })
            },
        )
    }

    /// Deterministic test-only submission helper holding a motion study job at a barrier gate
    /// either before or after running `run_motion_study_with_config`, eliminating timing-fragile
    /// sleeps in async race and cancellation tests.
    #[cfg(test)]
    pub(crate) fn submit_motion_study_with_test_gate(
        &mut self,
        assembly: AssemblyDocument,
        job_generation: u64,
        captured_identity: MotionStudyRequestIdentity,
        config: MotionStudyConfig,
        gate: MotionJobTestGate,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let assembly_name = assembly.name.clone();
        self.spawn_job(
            format!("Bewegungsstudie ({assembly_name})"),
            move |job_ctx| {
                if gate.before_compute {
                    let _ = gate.entered_tx.send(());
                    let _ = gate.release_rx.recv();
                }
                if job_ctx.is_cancelled() {
                    return None;
                }
                job_ctx.set_progress(0.10);
                let report =
                    run_motion_study_with_config(&assembly, &config, Some(&job_ctx.cancellation));
                if !gate.before_compute {
                    let _ = gate.entered_tx.send(());
                    let _ = gate.release_rx.recv();
                }
                if job_ctx.is_cancelled() {
                    return None;
                }
                job_ctx.set_progress(1.0);
                Some(BackgroundResult::MotionStudy {
                    assembly_name,
                    job_generation,
                    captured_identity,
                    report: Box::new(report),
                })
            },
        )
    }

    /// Runs off-live staged CSV Design-Table validation (strict RFC 4180 parse + per-variant
    /// B-Rep/TNP/Sketch verification) off the UI thread, cooperatively observing
    /// [`JobContext::cancellation`] (bound to `ScopedOcctCancelGuard` inside `spawn_job`) and
    /// stamping the result with monotonic `job_generation` and immutable
    /// [`DesignTableRequestIdentity`].
    pub fn submit_design_table_validation(
        &mut self,
        doc: PartDocument,
        job_generation: u64,
        captured_identity: DesignTableRequestIdentity,
        csv: String,
        opts: DesignTableValidationOptions,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let doc_name = doc.name.clone();
        self.spawn_job(
            format!("Design-Tabelle pruefen ({doc_name})"),
            move |job_ctx| {
                if job_ctx.is_cancelled() {
                    return None;
                }
                job_ctx.set_progress(0.10);
                let mut batch = stage_design_table_csv_cancellable(
                    &doc,
                    None,
                    &csv,
                    &opts,
                    Some(&job_ctx.cancellation),
                );
                if job_ctx.is_cancelled() || batch.cancelled {
                    return None;
                }
                if !design_table_identities_match_without_brep(
                    &batch.request_identity,
                    &captured_identity,
                ) {
                    return None;
                }
                batch.request_identity = captured_identity.clone();
                job_ctx.set_progress(1.0);
                Some(BackgroundResult::DesignTableValidation {
                    doc_name,
                    job_generation,
                    captured_identity,
                    batch: Box::new(batch),
                })
            },
        )
    }

    /// Deterministic test-only submission helper holding a Design-Table validation job at a
    /// barrier gate either before or after running `stage_design_table_csv_cancellable`,
    /// eliminating timing-fragile sleeps in async race and cancellation tests.
    #[cfg(test)]
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn submit_design_table_validation_with_test_gate(
        &mut self,
        doc: PartDocument,
        job_generation: u64,
        captured_identity: DesignTableRequestIdentity,
        csv: String,
        opts: DesignTableValidationOptions,
        gate: DesignTableJobTestGate,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let doc_name = doc.name.clone();
        self.spawn_job(
            format!("Design-Tabelle pruefen ({doc_name})"),
            move |job_ctx| {
                if gate.before_compute {
                    let _ = gate.entered_tx.send(());
                    let _ = gate.release_rx.recv();
                }
                if job_ctx.is_cancelled() {
                    return None;
                }
                let unwind_solids = gate.unwind_solids;
                let live_solid_ref = unwind_solids.first();
                job_ctx.set_progress(0.10);
                let mut batch = stage_design_table_csv_cancellable(
                    &doc,
                    live_solid_ref,
                    &csv,
                    &opts,
                    Some(&job_ctx.cancellation),
                );
                if !gate.before_compute {
                    let _ = gate.entered_tx.send(());
                    let _ = gate.release_rx.recv();
                }
                if job_ctx.is_cancelled() || batch.cancelled {
                    drop(unwind_solids);
                    return None;
                }
                drop(unwind_solids);
                if !design_table_identities_match_without_brep(
                    &batch.request_identity,
                    &captured_identity,
                ) {
                    return None;
                }
                batch.request_identity = captured_identity.clone();
                job_ctx.set_progress(1.0);
                Some(BackgroundResult::DesignTableValidation {
                    doc_name,
                    job_generation,
                    captured_identity,
                    batch: Box::new(batch),
                })
            },
        )
    }

    /// Signals real cooperative cancellation via [`JobContext::cancel`] to the active solver/subprocess,
    /// atomically invalidates its generation so no stale results are accepted, and immediately drops
    /// any superseded pending job closure. Strictly non-blocking on the UI thread (zero `.join()`).
    pub fn cancel_current(&mut self) {
        if let Some(job) = self.active_job.take() {
            job.cancel();
        }
        self.gen_counter.fetch_add(1, Ordering::AcqRel);
        self.rx = None;
        self.active_label = None;
        let dropped_pending = {
            let mut inner = lock_pool(&self.pool);
            inner.pending.take()
        };
        if let Some(pending) = dropped_pending {
            pending.job_ctx.cancel();
            drop(pending);
        }
        self.reap_finished_handles();
    }

    pub fn poll_result(&mut self) -> Option<BackgroundResult> {
        self.reap_finished_handles();
        let rx = self.rx.as_ref()?;
        match rx.try_recv() {
            Ok((job_gen, res)) => {
                self.rx = None;
                self.active_label = None;
                self.active_job = None;
                self.reap_finished_handles();
                if job_gen == self.active_gen {
                    Some(res)
                } else {
                    None
                }
            }
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                let was_cancelled = self
                    .active_job
                    .as_ref()
                    .is_some_and(JobContext::is_cancelled);
                let label = self
                    .active_label
                    .take()
                    .unwrap_or_else(|| "Hintergrund-Job".into());
                self.rx = None;
                self.active_job = None;
                self.reap_finished_handles();
                if was_cancelled {
                    None
                } else {
                    Some(BackgroundResult::WorkerAborted { label })
                }
            }
        }
    }
}

fn design_table_identities_match_without_brep(
    worker_id: &DesignTableRequestIdentity,
    captured_id: &DesignTableRequestIdentity,
) -> bool {
    worker_id.doc_name == captured_id.doc_name
        && worker_id.doc_content_hash == captured_id.doc_content_hash
        && worker_id.csv_sha256 == captured_id.csv_sha256
        && worker_id.delimiter_policy == captured_id.delimiter_policy
        && worker_id.decimal_locale == captured_id.decimal_locale
        && worker_id.replace_policy == captured_id.replace_policy
        && worker_id.deflection_mm_bits == captured_id.deflection_mm_bits
}

#[cfg(test)]
pub(crate) struct MotionJobTestGate {
    entered_tx: Sender<()>,
    release_rx: Receiver<()>,
    before_compute: bool,
}

#[cfg(test)]
pub(crate) struct MotionJobTestGateHandle {
    entered_rx: Receiver<()>,
    release_tx: Option<Sender<()>>,
}

#[cfg(test)]
impl MotionJobTestGate {
    pub(crate) fn pair(before_compute: bool) -> (Self, MotionJobTestGateHandle) {
        let (entered_tx, entered_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel();
        (
            Self {
                entered_tx,
                release_rx,
                before_compute,
            },
            MotionJobTestGateHandle {
                entered_rx,
                release_tx: Some(release_tx),
            },
        )
    }
}

#[cfg(test)]
impl MotionJobTestGateHandle {
    pub(crate) fn wait_entered(&self, timeout: std::time::Duration) -> bool {
        self.entered_rx.recv_timeout(timeout).is_ok()
    }

    pub(crate) fn release(&mut self) {
        if let Some(tx) = self.release_tx.take() {
            let _ = tx.send(());
        }
    }
}

#[cfg(test)]
pub(crate) struct DesignTableJobTestGate {
    entered_tx: Sender<()>,
    release_rx: Receiver<()>,
    before_compute: bool,
    unwind_solids: Vec<BrepSolid>,
}

#[cfg(test)]
pub(crate) struct DesignTableJobTestGateHandle {
    entered_rx: Receiver<()>,
    release_tx: Option<Sender<()>>,
}

#[cfg(test)]
impl DesignTableJobTestGate {
    pub(crate) fn pair(before_compute: bool) -> (Self, DesignTableJobTestGateHandle) {
        Self::pair_with_unwind_solids(before_compute, Vec::new())
    }

    pub(crate) fn pair_with_unwind_solids(
        before_compute: bool,
        unwind_solids: Vec<BrepSolid>,
    ) -> (Self, DesignTableJobTestGateHandle) {
        let (entered_tx, entered_rx) = mpsc::channel();
        let (release_tx, release_rx) = mpsc::channel();
        (
            Self {
                entered_tx,
                release_rx,
                before_compute,
                unwind_solids,
            },
            DesignTableJobTestGateHandle {
                entered_rx,
                release_tx: Some(release_tx),
            },
        )
    }
}

#[cfg(test)]
impl DesignTableJobTestGateHandle {
    pub(crate) fn wait_entered(&self, timeout: std::time::Duration) -> bool {
        self.entered_rx.recv_timeout(timeout).is_ok()
    }

    pub(crate) fn release(&mut self) {
        if let Some(tx) = self.release_tx.take() {
            let _ = tx.send(());
        }
    }
}

#[cfg(test)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum EvidenceJobTestStage {
    BeforeRebuild,
    DuringRebuildStart,
    AfterGraphBuildOrSync,
    AfterFemAttach,
}

#[cfg(test)]
pub(crate) struct EvidenceJobTestGate {
    stage: EvidenceJobTestStage,
    entered_tx: Sender<()>,
    release_rx: Option<Receiver<()>>,
    observed_rebuild_cancelled: Arc<std::sync::atomic::AtomicBool>,
    observed_graph_build_entered: Arc<std::sync::atomic::AtomicBool>,
    observed_graph_sync_entered: Arc<std::sync::atomic::AtomicBool>,
    observed_fem_attach_entered: Arc<std::sync::atomic::AtomicBool>,
}

#[cfg(test)]
pub(crate) struct EvidenceJobTestGateHandle {
    entered_rx: Receiver<()>,
    release_tx: Option<Sender<()>>,
    observed_rebuild_cancelled: Arc<std::sync::atomic::AtomicBool>,
    observed_graph_build_entered: Arc<std::sync::atomic::AtomicBool>,
    observed_graph_sync_entered: Arc<std::sync::atomic::AtomicBool>,
    observed_fem_attach_entered: Arc<std::sync::atomic::AtomicBool>,
}

#[cfg(test)]
impl EvidenceJobTestGate {
    pub(crate) fn pair(stage: EvidenceJobTestStage) -> (Self, EvidenceJobTestGateHandle) {
        let (entered_tx, entered_rx) = mpsc::channel();
        let (release_tx, release_rx) = if stage == EvidenceJobTestStage::DuringRebuildStart {
            (None, None)
        } else {
            let (tx, rx) = mpsc::channel();
            (Some(tx), Some(rx))
        };
        let observed_rebuild_cancelled = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let observed_graph_build_entered = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let observed_graph_sync_entered = Arc::new(std::sync::atomic::AtomicBool::new(false));
        let observed_fem_attach_entered = Arc::new(std::sync::atomic::AtomicBool::new(false));
        (
            Self {
                stage,
                entered_tx,
                release_rx,
                observed_rebuild_cancelled: Arc::clone(&observed_rebuild_cancelled),
                observed_graph_build_entered: Arc::clone(&observed_graph_build_entered),
                observed_graph_sync_entered: Arc::clone(&observed_graph_sync_entered),
                observed_fem_attach_entered: Arc::clone(&observed_fem_attach_entered),
            },
            EvidenceJobTestGateHandle {
                entered_rx,
                release_tx,
                observed_rebuild_cancelled,
                observed_graph_build_entered,
                observed_graph_sync_entered,
                observed_fem_attach_entered,
            },
        )
    }
}

#[cfg(test)]
impl EvidenceJobTestGateHandle {
    pub(crate) fn wait_entered(&self, timeout: std::time::Duration) -> bool {
        self.entered_rx.recv_timeout(timeout).is_ok()
    }

    pub(crate) fn release(&mut self) {
        if let Some(tx) = self.release_tx.take() {
            let _ = tx.send(());
        }
    }

    pub(crate) fn observed_rebuild_cancelled(&self) -> bool {
        self.observed_rebuild_cancelled.load(Ordering::Acquire)
    }

    pub(crate) fn observed_graph_build_entered(&self) -> bool {
        self.observed_graph_build_entered.load(Ordering::Acquire)
    }

    pub(crate) fn observed_graph_sync_entered(&self) -> bool {
        self.observed_graph_sync_entered.load(Ordering::Acquire)
    }

    pub(crate) fn observed_fem_attach_entered(&self) -> bool {
        self.observed_fem_attach_entered.load(Ordering::Acquire)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_fem_identity(doc_name: &str, cfg: &FemConfig) -> FemWorkspaceIdentity {
        FemWorkspaceIdentity {
            doc_name: doc_name.to_string(),
            doc_content_sha256: "test-doc-sha256".to_string(),
            model_revision_sha256: "test-model-rev-sha256".to_string(),
            brep_solid_sha256: "test-brep-sha256".to_string(),
            geometry_sha256: "test-geom-sha256".to_string(),
            material: cfg.material,
            material_sha256: "test-mat-sha256".to_string(),
            tnp_registry_sha256: "test-tnp-sha256".to_string(),
            bc_and_mesh_config_sha256: format!("test-bc-{}-{:?}", cfg.grid_resolution, cfg.force_n),
            load_bc_only_sha256: format!("test-load-{:?}", cfg.force_n),
            mesh_config_only_sha256: format!("test-mesh-{}", cfg.grid_resolution),
        }
    }

    #[test]
    fn worker_generation_token_cancels_stale_jobs_and_completes_async_hlr_drawing() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.45);
        let solid = out.solid.as_ref().expect("solid");
        let cfg = DrawingDocument::default();
        let id = DrawingStateIdentity::for_part(
            &doc,
            Some(solid),
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        let mut worker = BackgroundWorker::default();

        // 1. Submit an async HLR drawing job and immediately cancel -> must NOT be busy
        worker
            .submit_drawing_generation(
                doc.clone(),
                1,
                11,
                id.clone(),
                solid,
                Arc::new(out.mesh.clone()),
                out.mass_props,
                out.mass_grams,
                cfg.clone(),
                Some(out.tnp_registry.clone()),
            )
            .expect("submit drawing");
        assert!(worker.is_busy());
        worker.cancel_current();
        assert!(!worker.is_busy());
        assert!(worker.poll_result().is_none());

        // 2. Submit a fresh generation and wait for completion
        worker
            .submit_drawing_generation(
                doc,
                2,
                12,
                id.clone(),
                solid,
                Arc::new(out.mesh),
                out.mass_props,
                out.mass_grams,
                cfg,
                Some(out.tnp_registry),
            )
            .expect("submit fresh drawing");
        let mut got = None;
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        while std::time::Instant::now() < deadline {
            if let Some(res) = worker.poll_result() {
                got = Some(res);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(15));
        }
        match got {
            Some(BackgroundResult::DrawingGeneration {
                mesh_revision,
                job_generation,
                captured_identity,
                output,
                ..
            }) => {
                assert_eq!(mesh_revision, 2);
                assert_eq!(job_generation, 12);
                assert_eq!(captured_identity, id);
                assert_eq!(output.source_identity.as_ref(), Some(&id));
            }
            _ => {
                panic!("expected BackgroundResult::DrawingGeneration with matching gen & identity")
            }
        }
    }

    #[test]
    fn worker_100_start_cancel_cycles_leave_zero_leaked_threads() {
        let bar = BrepSolid::make_box([60.0, 15.0, 15.0], [0.0, 0.0, 0.0]).expect("box");
        let mesh = Arc::new(bar.tessellate(0.5, 0.3));
        let mp = bar.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 8,
            mesher: hainbuch_core::fem::FemMesherKind::VoxelHex8,
            ..FemConfig::default()
        };
        let mut worker = BackgroundWorker::default();
        for cycle in 0..100u64 {
            worker
                .submit_fem_analysis(
                    "CancelStressBar".into(),
                    cycle,
                    cycle + 1,
                    test_fem_identity("CancelStressBar", &cfg),
                    &bar,
                    Arc::clone(&mesh),
                    mp,
                    cfg.clone(),
                    None,
                    None,
                )
                .expect("submit cycle");
            assert!(worker.is_busy());
            worker.cancel_current();
            assert!(!worker.is_busy());
            assert!(worker.poll_result().is_none());
        }
        // Wait briefly for all cancelled threads to unwind cooperatively -> zero leaked threads!
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(10);
        while worker.active_thread_count() > 0 && std::time::Instant::now() < deadline {
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert_eq!(
            worker.active_thread_count(),
            0,
            "100 start/cancel cycles must leave zero lingering worker threads"
        );
    }

    #[test]
    fn worker_binds_occt_cancel_guard_and_enters_thread_guard_before_spawn() {
        let mut worker = BackgroundWorker::default();
        let live_counter = Arc::clone(&worker.live_threads);
        let (entered_tx, entered_rx) = mpsc::channel();
        let (report_tx, report_rx) = mpsc::channel();

        worker
            .spawn_job("CancelGuardProbe".into(), move |job_ctx| {
                let stack_depth =
                    hainbuch_kernel::ScopedOcctCancelGuard::current_thread_stack_depth();
                let initially_cancelled =
                    hainbuch_kernel::ScopedOcctCancelGuard::current_thread_is_cancelled();
                let _ = entered_tx.send(());
                let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
                while !hainbuch_kernel::ScopedOcctCancelGuard::current_thread_is_cancelled()
                    && std::time::Instant::now() < deadline
                {
                    std::thread::sleep(std::time::Duration::from_millis(2));
                }
                let observed_occt_cancel =
                    hainbuch_kernel::ScopedOcctCancelGuard::current_thread_is_cancelled();
                let observed_job_cancel = job_ctx.is_cancelled();
                let _ = report_tx.send((
                    stack_depth,
                    initially_cancelled,
                    observed_occt_cancel,
                    observed_job_cancel,
                ));
                None
            })
            .expect("spawn probe job");

        // WorkerThreadGuard MUST be entered synchronously BEFORE spawn returns (no == 0 race).
        assert_eq!(
            worker.active_thread_count(),
            1,
            "active_thread_count must immediately be >= 1 upon start"
        );
        entered_rx
            .recv_timeout(std::time::Duration::from_secs(5))
            .expect("worker thread entered");

        let t_cancel = std::time::Instant::now();
        worker.cancel_current();
        assert!(
            t_cancel.elapsed() < std::time::Duration::from_millis(100),
            "cancel_current must remain non-blocking, took {:?}",
            t_cancel.elapsed()
        );
        assert!(!worker.is_busy());

        let (stack_depth, initially_cancelled, observed_occt_cancel, observed_job_cancel) =
            report_rx
                .recv_timeout(std::time::Duration::from_secs(5))
                .expect("worker reported cancel state");
        assert!(
            stack_depth >= 1,
            "BackgroundWorker thread must bind ScopedOcctCancelGuard"
        );
        assert!(!initially_cancelled);
        assert!(
            observed_occt_cancel,
            "C++ occt_is_cancelled() must observe BackgroundWorker::cancel_current()"
        );
        assert!(observed_job_cancel);

        // Drop must join all tracked handles cleanly so live thread count is immediately 0.
        drop(worker);
        assert_eq!(
            live_counter.load(Ordering::Acquire),
            0,
            "BackgroundWorker::drop must cleanly join all spawned threads"
        );

        // Verify rapid submit/cancel cycles on public FEM submission keep handles bounded
        // and immediately observe active_thread_count() >= 1 on every submit.
        let bar = BrepSolid::make_box([50.0, 15.0, 15.0], [0.0, 0.0, 0.0]).expect("box");
        let mesh = Arc::new(bar.tessellate(0.5, 0.3));
        let mp = bar.mass_properties();
        let cfg = FemConfig {
            grid_resolution: 8,
            mesher: hainbuch_core::fem::FemMesherKind::VoxelHex8,
            ..FemConfig::default()
        };
        let mut bounded_worker = BackgroundWorker::default();
        let bounded_live = Arc::clone(&bounded_worker.live_threads);
        for cycle in 0..16u64 {
            bounded_worker
                .submit_fem_analysis(
                    "BoundedCancelBar".into(),
                    cycle,
                    cycle + 1,
                    test_fem_identity("BoundedCancelBar", &cfg),
                    &bar,
                    Arc::clone(&mesh),
                    mp,
                    cfg.clone(),
                    None,
                    None,
                )
                .expect("submit fem");
            assert!(
                bounded_worker.active_thread_count() >= 1,
                "active_thread_count must be >= 1 immediately after submit_fem_analysis"
            );
            assert!(
                bounded_worker.handles.len() <= MAX_IN_FLIGHT_CANCELLED_HANDLES + 1,
                "tracked handles must remain bounded (got {})",
                bounded_worker.handles.len()
            );
            bounded_worker.cancel_current();
        }
        drop(bounded_worker);
        assert_eq!(
            bounded_live.load(Ordering::Acquire),
            0,
            "all threads must be joined and exited once BackgroundWorker drops"
        );
    }

    #[test]
    fn occt_precancelled_guard_aborts_hlr_and_classify_points_and_brep_ascii_is_classic_locale() {
        let solid = BrepSolid::make_box([40.0, 20.0, 15.0], [0.0, 0.0, 0.0]).expect("box");

        // Uncancelled baseline: classify_points_in_solid, project_hlr, and export_brep_ascii work.
        let sample_pts = vec![[20.0, 10.0, 7.5]; 128];
        let base_cls = solid.classify_points_in_solid(&sample_pts);
        assert_eq!(base_cls.len(), 128);
        assert!(base_cls.iter().all(|&inside| inside));

        let base_hlr = solid.project_hlr([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.25);
        assert!(
            !base_hlr.visible.is_empty(),
            "uncancelled HLR projection must produce visible edges"
        );

        let brep_a = solid.brep_ascii().expect("brep ascii A");
        let brep_b = solid.brep_ascii().expect("brep ascii B");
        assert!(!brep_a.is_empty());
        assert_eq!(
            brep_a, brep_b,
            "classic-locale BREP ASCII must be deterministic"
        );

        // Pre-cancelled ScopedOcctCancelGuard must abort both classify_points_in_solid and
        // project_hlr_view immediately with clean empty results.
        let flag = hainbuch_kernel::KernelCancelFlag::new();
        flag.cancel();
        {
            let _guard = hainbuch_kernel::ScopedOcctCancelGuard::bind(&flag);
            let many_pts = vec![[20.0, 10.0, 7.5]; 4096];

            let t0 = std::time::Instant::now();
            let aborted_cls = solid.classify_points_in_solid(&many_pts);
            assert!(
                aborted_cls.is_empty(),
                "pre-cancelled classify_points_in_solid must return empty Vec, got len={}",
                aborted_cls.len()
            );
            assert!(
                t0.elapsed() < std::time::Duration::from_millis(200),
                "pre-cancelled classify_points_in_solid took {:?}",
                t0.elapsed()
            );

            let t1 = std::time::Instant::now();
            let aborted_hlr = solid.project_hlr([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.25);
            assert!(
                aborted_hlr.visible.is_empty() && aborted_hlr.hidden.is_empty(),
                "pre-cancelled project_hlr_view must return empty HlrView2D"
            );
            assert!(
                t1.elapsed() < std::time::Duration::from_millis(200),
                "pre-cancelled project_hlr_view took {:?}",
                t1.elapsed()
            );
        }

        // After ScopedOcctCancelGuard drops, subsequent OCCT calls succeed normally.
        let after_cls = solid.classify_points_in_solid(&[[20.0, 10.0, 7.5], [100.0, 100.0, 100.0]]);
        assert_eq!(after_cls, vec![true, false]);
        let after_hlr = solid.project_hlr([0.0, 0.0, 1.0], [0.0, 1.0, 0.0], 0.25);
        assert!(!after_hlr.visible.is_empty());
    }

    #[test]
    fn worker_uncooperative_jobs_never_block_ui_submit_and_dispatch_latest_wins() {
        let mut worker = BackgroundWorker::default();
        let live_counter = Arc::clone(&worker.live_threads);
        let uncoop_sleep = std::time::Duration::from_millis(200);
        let total_submits: usize = 8;
        let mut submit_latencies_ms: Vec<f64> = Vec::with_capacity(total_submits);
        let mut cancel_latencies_ms: Vec<f64> = Vec::with_capacity(total_submits);
        let mut peak_live_threads: usize = 0;

        let executed_ids = Arc::new(std::sync::Mutex::new(Vec::<usize>::new()));
        let dropped_superseded = Arc::new(AtomicUsize::new(0));

        struct DropCounter(Arc<AtomicUsize>);
        impl Drop for DropCounter {
            fn drop(&mut self) {
                self.0.fetch_add(1, Ordering::AcqRel);
            }
        }

        for idx in 0..total_submits {
            if idx > 0 {
                let t_cancel = std::time::Instant::now();
                worker.cancel_current();
                cancel_latencies_ms.push(t_cancel.elapsed().as_secs_f64() * 1000.0);
            }
            let exec_ref = Arc::clone(&executed_ids);
            let drop_guard = DropCounter(Arc::clone(&dropped_superseded));
            let is_final = idx + 1 == total_submits;
            let (entered_tx, entered_rx) = if idx < MAX_IN_FLIGHT_CANCELLED_HANDLES {
                let (tx, rx) = mpsc::channel();
                (Some(tx), Some(rx))
            } else {
                (None, None)
            };
            let t_sub = std::time::Instant::now();
            worker
                .spawn_job(format!("UncoopJob-{idx}"), move |_job_ctx| {
                    let _keep = drop_guard;
                    if let Some(tx) = entered_tx {
                        let _ = tx.send(());
                    }
                    if let Ok(mut g) = exec_ref.lock() {
                        g.push(idx);
                    }
                    if !is_final {
                        // Intentionally ignore cancellation to simulate an uncooperative C++/OCCT step.
                        std::thread::sleep(uncoop_sleep);
                        None
                    } else {
                        Some(BackgroundResult::Visual3dDiff {
                            doc_name: format!("Winner-{idx}"),
                            mesh_revision: 777,
                            result: Err("intentional-test-error-payload".into()),
                        })
                    }
                })
                .expect("spawn uncooperative job");
            submit_latencies_ms.push(t_sub.elapsed().as_secs_f64() * 1000.0);
            peak_live_threads = peak_live_threads.max(worker.active_thread_count());

            // Ensure the first MAX_IN_FLIGHT_CANCELLED_HANDLES jobs have genuinely entered their
            // uncooperative blocking section before the user cancels and submits the next job.
            if let Some(rx) = entered_rx {
                rx.recv_timeout(std::time::Duration::from_secs(2))
                    .expect("uncooperative job entered blocking section");
            }
        }

        let mut sorted = submit_latencies_ms.clone();
        sorted.sort_by(|a, b| a.total_cmp(b));
        let p50 = sorted[sorted.len() / 2];
        let p95 = sorted[(sorted.len() * 95 / 100).min(sorted.len() - 1)];
        let max_ms = *sorted.last().expect("non-empty latencies");
        let max_cancel_ms = cancel_latencies_ms.iter().copied().fold(0.0_f64, f64::max);

        eprintln!(
            "[WORKER_LATENCY_BENCH] submits={} sleep_ms={} per_submit_ms={:?} p50={:.3}ms p95={:.3}ms max={:.3}ms max_cancel={:.3}ms peak_live_threads={}",
            total_submits,
            uncoop_sleep.as_millis(),
            submit_latencies_ms
                .iter()
                .map(|v| format!("{v:.3}"))
                .collect::<Vec<_>>(),
            p50,
            p95,
            max_ms,
            max_cancel_ms,
            peak_live_threads
        );

        // Wait WITHOUT polling first to prove the winning pending job dispatches asynchronously
        // as soon as an in-flight slot completes (not gated on UI poll_result()).
        std::thread::sleep(std::time::Duration::from_millis(320));
        let mut winning_result = worker.poll_result();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while winning_result.is_none() && std::time::Instant::now() < deadline {
            std::thread::sleep(std::time::Duration::from_millis(10));
            winning_result = worker.poll_result();
        }

        assert!(
            matches!(
                winning_result,
                Some(BackgroundResult::Visual3dDiff {
                    mesh_revision: 777,
                    result: Err(ref msg),
                    ..
                }) if msg == "intentional-test-error-payload"
            ),
            "winning latest job result/error must be delivered intact, got: {:?}",
            winning_result.as_ref().map(|r| match r {
                BackgroundResult::Visual3dDiff {
                    doc_name,
                    mesh_revision,
                    result,
                } => format!(
                    "Visual3dDiff({doc_name}, rev={mesh_revision}, err={})",
                    result.is_err()
                ),
                BackgroundResult::WorkerAborted { label } => format!("WorkerAborted({label})"),
                _ => "Other".into(),
            })
        );

        assert!(
            max_ms < 20.0,
            "UI submit must NEVER block synchronously on oldest.join() (max={max_ms:.3} ms, per_submit={submit_latencies_ms:?})"
        );
        assert!(
            max_cancel_ms < 5.0,
            "cancel_current must remain non-blocking (max={max_cancel_ms:.3} ms)"
        );
        assert!(
            peak_live_threads <= MAX_IN_FLIGHT_CANCELLED_HANDLES,
            "peak live threads must stay strictly bounded <= {MAX_IN_FLIGHT_CANCELLED_HANDLES}, got {peak_live_threads}"
        );

        drop(worker);
        assert_eq!(
            live_counter.load(Ordering::Acquire),
            0,
            "all threads must cleanly exit on Drop"
        );
        assert_eq!(
            dropped_superseded.load(Ordering::Acquire),
            total_submits,
            "every submitted job closure (including superseded pending ones) must be dropped cleanly with zero leaks"
        );
        // Verify latest-wins: intermediate overflow jobs (#4, #5, #6) were superseded before execution!
        let ran = executed_ids.lock().expect("lock executed_ids").clone();
        assert!(
            ran.contains(&(total_submits - 1)),
            "winning final job must execute, ran={ran:?}"
        );
        for skipped in MAX_IN_FLIGHT_CANCELLED_HANDLES..(total_submits - 1) {
            assert!(
                !ran.contains(&skipped),
                "superseded overflow job #{skipped} must not execute, ran={ran:?}"
            );
        }
    }

    #[test]
    fn worker_backpressure_distinguishes_superseded_panics_from_winning_job_failures() {
        let mut worker = BackgroundWorker::default();
        let live_counter = Arc::clone(&worker.live_threads);
        let uncoop_sleep = std::time::Duration::from_millis(120);

        // Helper to saturate all MAX_IN_FLIGHT_CANCELLED_HANDLES slots with uncooperative cancelled jobs
        // (half panicking, half returning None) so the next submission MUST enter the pending slot.
        let saturate_slots = |w: &mut BackgroundWorker| {
            for i in 0..MAX_IN_FLIGHT_CANCELLED_HANDLES {
                let (entered_tx, entered_rx) = mpsc::channel();
                w.spawn_job(format!("CancelledSlot-{i}"), move |_ctx| {
                    let _ = entered_tx.send(());
                    std::thread::sleep(uncoop_sleep);
                    if i % 2 == 0 {
                        panic!("intentional panic inside cancelled slot {i}");
                    }
                    None
                })
                .expect("spawn saturated slot");
                entered_rx
                    .recv_timeout(std::time::Duration::from_secs(2))
                    .expect("slot entered");
                w.cancel_current();
            }
        };

        // Case 1: Cancelled slots panic, superseded pending jobs drop cleanly, winning pending job succeeds!
        saturate_slots(&mut worker);
        let superseded_dropped = Arc::new(AtomicUsize::new(0));
        struct DropFlag(Arc<AtomicUsize>);
        impl Drop for DropFlag {
            fn drop(&mut self) {
                self.0.fetch_add(1, Ordering::AcqRel);
            }
        }
        let d1 = DropFlag(Arc::clone(&superseded_dropped));
        let t_q1 = std::time::Instant::now();
        worker
            .spawn_job("SupersededPending1".into(), move |_ctx| {
                let _d = d1;
                panic!("superseded pending job 1 must never execute");
            })
            .expect("queue pending 1");
        assert!(t_q1.elapsed() < std::time::Duration::from_millis(10));

        // Directly supersede pending 1 with winning job (without calling cancel_current first)
        let t_q2 = std::time::Instant::now();
        worker
            .spawn_job("WinningAfterSupersededPanics".into(), move |_ctx| {
                Some(BackgroundResult::Visual3dDiff {
                    doc_name: "CleanWin".into(),
                    mesh_revision: 901,
                    result: Err("explicit-winning-error".into()),
                })
            })
            .expect("queue winning job");
        assert!(t_q2.elapsed() < std::time::Duration::from_millis(10));
        assert_eq!(
            superseded_dropped.load(Ordering::Acquire),
            1,
            "superseded pending job closure must drop immediately upon replacement"
        );
        assert!(worker.active_thread_count() <= MAX_IN_FLIGHT_CANCELLED_HANDLES);

        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        let mut res1 = None;
        while std::time::Instant::now() < deadline {
            if let Some(r) = worker.poll_result() {
                res1 = Some(r);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(
            matches!(
                res1,
                Some(BackgroundResult::Visual3dDiff {
                    mesh_revision: 901,
                    result: Err(ref msg),
                    ..
                }) if msg == "explicit-winning-error"
            ),
            "cancelled panics must not abort winning job; winning error must be delivered"
        );

        // Wait briefly for remaining cancelled slots to drain before Case 2
        let drain_deadline = std::time::Instant::now() + std::time::Duration::from_secs(3);
        while worker.active_thread_count() > 0 && std::time::Instant::now() < drain_deadline {
            std::thread::sleep(std::time::Duration::from_millis(10));
        }

        // Case 2: Winning job queued in pending slot PANICS (uncancelled) -> MUST deliver WorkerAborted!
        saturate_slots(&mut worker);
        worker
            .spawn_job("WinningPanicJob".into(), move |_ctx| {
                panic!("simulated uncancelled solver panic");
            })
            .expect("queue winning panic job");

        let deadline2 = std::time::Instant::now() + std::time::Duration::from_secs(5);
        let mut res2 = None;
        while std::time::Instant::now() < deadline2 {
            if let Some(r) = worker.poll_result() {
                res2 = Some(r);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(
            matches!(
                res2,
                Some(BackgroundResult::WorkerAborted { ref label }) if label == "WinningPanicJob"
            ),
            "uncancelled winning job panic must NEVER be silently lost (must deliver WorkerAborted)"
        );

        // Case 3: Winning job queued in pending slot returns None (uncancelled) -> MUST deliver WorkerAborted!
        let drain_deadline2 = std::time::Instant::now() + std::time::Duration::from_secs(3);
        while worker.active_thread_count() > 0 && std::time::Instant::now() < drain_deadline2 {
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        saturate_slots(&mut worker);
        worker
            .spawn_job("WinningNoneAbortJob".into(), move |_ctx| None)
            .expect("queue winning none-abort job");

        let deadline3 = std::time::Instant::now() + std::time::Duration::from_secs(5);
        let mut res3 = None;
        while std::time::Instant::now() < deadline3 {
            if let Some(r) = worker.poll_result() {
                res3 = Some(r);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        assert!(
            matches!(
                res3,
                Some(BackgroundResult::WorkerAborted { ref label }) if label == "WinningNoneAbortJob"
            ),
            "uncancelled winning job returning None must NEVER be silently lost (must deliver WorkerAborted)"
        );

        drop(worker);
        assert_eq!(live_counter.load(Ordering::Acquire), 0);
    }

    #[test]
    fn multiphysics_worker_snapshot_binding_and_exploratory_classification() {
        use hainbuch_core::fem::{BoundarySide, FemMesherKind, FemStatus};
        use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        assert_eq!(
            BackgroundWorker::multiphysics_release_classification(MultiPhysicsSolverKind::Thermal),
            MultiPhysicsReleaseClassification::ReleaseBindable
        );
        assert_eq!(
            BackgroundWorker::multiphysics_release_classification(
                MultiPhysicsSolverKind::ThermoMechanical
            ),
            MultiPhysicsReleaseClassification::ReleaseBindable
        );
        assert_eq!(
            BackgroundWorker::multiphysics_release_classification(MultiPhysicsSolverKind::Modal),
            MultiPhysicsReleaseClassification::ReleaseBindable
        );
        assert_eq!(
            BackgroundWorker::multiphysics_release_classification(MultiPhysicsSolverKind::Buckling),
            MultiPhysicsReleaseClassification::ReleaseBindable
        );
        assert_eq!(
            BackgroundWorker::multiphysics_release_classification(
                MultiPhysicsSolverKind::Elastoplastic
            ),
            MultiPhysicsReleaseClassification::ReleaseBindable
        );
        assert_eq!(
            BackgroundWorker::multiphysics_release_classification(MultiPhysicsSolverKind::Nlgeom),
            MultiPhysicsReleaseClassification::ReleaseBindable
        );
        assert_eq!(
            BackgroundWorker::multiphysics_release_classification(
                MultiPhysicsSolverKind::MultibodyContact
            ),
            MultiPhysicsReleaseClassification::ReleaseBindable
        );
        assert_eq!(
            BackgroundWorker::multiphysics_release_classification(
                MultiPhysicsSolverKind::ExploratoryScreening
            ),
            MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound
        );

        let mut doc = PartDocument::empty("WorkerMPBar");
        doc.material = MaterialKind::AlloySteel42CrMo4;
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let sid = doc.push_feature(
            "Rect",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Bar",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: 80.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out = doc.rebuild(0.25);
        let snap_bad = FemSolveSnapshot::capture(&doc, &out).expect("capture snapshot");
        let mut worker = BackgroundWorker::default();

        // Fail closed synchronously on material mismatch BEFORE spawning
        let wrong_mat_cfg = ModalFemConfig::from_fem_config(
            FemConfig {
                material: MaterialKind::Aluminum6061,
                mesher: FemMesherKind::VoxelHex8,
                grid_resolution: 4,
                fixed_side: BoundarySide::BottomY,
                ..Default::default()
            },
            2,
        );
        assert!(worker
            .submit_fem_modal_on_snapshot("WorkerMPBar".into(), 1, snap_bad, wrong_mat_cfg)
            .is_err());

        // Matching snapshot submission produces a valid document-bound Schema v3 Modal certificate
        let snap_ok = FemSolveSnapshot::capture(&doc, &out).expect("capture snapshot");
        let expected_binding = snap_ok.binding().clone();
        let modal_cfg = ModalFemConfig::from_fem_config(
            FemConfig {
                material: MaterialKind::AlloySteel42CrMo4,
                mesher: FemMesherKind::VoxelHex8,
                grid_resolution: 4,
                fixed_side: BoundarySide::BottomY,
                ..Default::default()
            },
            2,
        );
        worker
            .submit_fem_modal_on_snapshot("WorkerMPBar".into(), 2, snap_ok, modal_cfg.clone())
            .expect("submit modal on snapshot");
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(15);
        let mut modal_out = None;
        while std::time::Instant::now() < deadline {
            if let Some(res) = worker.poll_result() {
                modal_out = Some(res);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(15));
        }
        let Some(BackgroundResult::FemModal {
            mesh_revision: 2,
            result: modal_res,
            ..
        }) = modal_out
        else {
            panic!("expected BackgroundResult::FemModal from snapshot-bound worker");
        };
        assert_eq!(modal_res.status, FemStatus::Valid);
        assert!(modal_res.verify_integrity());
        assert!(modal_res
            .verify_model_binding(
                &expected_binding,
                &modal_cfg,
                &out.mesh,
                &out.mass_props,
                Some(&out.tnp_registry),
            )
            .is_ok());

        // Also test pre-spawn material mismatch fail-closed on thermal, thermomechanical, buckling
        let snap_t = FemSolveSnapshot::capture(&doc, &out).expect("capture snapshot");
        assert!(worker
            .submit_fem_thermal_on_snapshot(
                "WorkerMPBar".into(),
                3,
                snap_t,
                ThermalFemConfig::from_fem_config(
                    FemConfig {
                        material: MaterialKind::Aluminum6061,
                        ..Default::default()
                    },
                    100.0,
                    20.0,
                    167.0,
                ),
            )
            .is_err());
        let snap_tm = FemSolveSnapshot::capture(&doc, &out).expect("capture snapshot");
        assert!(worker
            .submit_fem_thermomechanical_on_snapshot(
                "WorkerMPBar".into(),
                4,
                snap_tm,
                ThermoMechanicalFemConfig::from_fem_config(
                    FemConfig {
                        material: MaterialKind::Aluminum6061,
                        ..Default::default()
                    },
                    100.0,
                    20.0,
                    20.0,
                    167.0,
                    23.1e-6,
                ),
            )
            .is_err());
        let snap_bk = FemSolveSnapshot::capture(&doc, &out).expect("capture snapshot");
        assert!(worker
            .submit_fem_buckling_on_snapshot(
                "WorkerMPBar".into(),
                5,
                snap_bk,
                BucklingFemConfig::from_fem_config(
                    FemConfig {
                        material: MaterialKind::Aluminum6061,
                        ..Default::default()
                    },
                    2,
                ),
            )
            .is_err());
    }

    #[test]
    fn worker_stamps_fem_analysis_result_with_generation_identity_and_cfg() {
        use hainbuch_core::fem::{BoundarySide, FemMesherKind, FemStatus};

        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.45);
        let solid = out.solid.as_ref().expect("solid");
        let snap = FemSolveSnapshot::capture(&doc, &out).expect("capture fem snapshot");
        let cfg = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [4500.0, -5500.0, 1500.0],
            material: doc.material,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let captured_id =
            FemWorkspaceIdentity::compute(&doc, snap.binding(), &cfg, &out.mesh, &out.tnp_registry)
                .expect("compute fem workspace identity");
        let mut worker = BackgroundWorker::default();
        worker
            .submit_fem_analysis(
                doc.name.clone(),
                7,
                42,
                captured_id.clone(),
                solid,
                Arc::new(out.mesh.clone()),
                out.mass_props,
                cfg.clone(),
                Some(out.tnp_registry.clone()),
                Some(snap),
            )
            .expect("submit stamped fem job");

        let mut got = None;
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(15);
        while std::time::Instant::now() < deadline {
            if let Some(res) = worker.poll_result() {
                got = Some(res);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(15));
        }
        match got {
            Some(BackgroundResult::FemAnalysis {
                doc_name,
                mesh_revision,
                job_generation,
                captured_identity,
                job_cfg,
                result,
            }) => {
                assert_eq!(doc_name, doc.name);
                assert_eq!(mesh_revision, 7);
                assert_eq!(job_generation, 42);
                assert_eq!(captured_identity, captured_id);
                assert_eq!(job_cfg.force_n, cfg.force_n);
                assert_eq!(job_cfg.grid_resolution, cfg.grid_resolution);
                assert_eq!(job_cfg.material, cfg.material);
                assert_eq!(result.status, FemStatus::Valid);
                assert!(result.verify_integrity());
            }
            _ => panic!("expected stamped BackgroundResult::FemAnalysis"),
        }
    }

    #[test]
    fn worker_stamps_evidence_graph_refresh_and_cancels_cleanly() {
        let doc = PartDocument::sample_hainbuch_flange();
        let scenario = EngineeringScenario::default();
        let expected_scenario_sha = scenario.scenario_digest_sha256();
        let mut worker = BackgroundWorker::default();

        // 1. Submit & immediately cancel -> non-blocking, not busy, no stale result delivered
        worker
            .submit_evidence_graph_refresh(
                doc.clone(),
                0.45,
                1,
                101,
                "id-cancel".into(),
                scenario.clone(),
                EvidencePolicyChoice::ConceptDesign,
                None,
                None,
                None,
            )
            .expect("submit evidence cancel");
        assert!(worker.is_busy());
        worker.cancel_current();
        assert!(!worker.is_busy());
        assert!(worker.poll_result().is_none());

        // 2. Submit fresh stamped job and verify all stamped fields & intact graph certificate
        worker
            .submit_evidence_graph_refresh(
                doc.clone(),
                0.45,
                2,
                102,
                "id-fresh-evidence".into(),
                scenario,
                EvidencePolicyChoice::ConceptDesign,
                None,
                None,
                None,
            )
            .expect("submit evidence fresh");
        let poll_t0 = std::time::Instant::now();
        let mut got = None;
        let deadline = poll_t0 + std::time::Duration::from_secs(90);
        while std::time::Instant::now() < deadline {
            if let Some(res) = worker.poll_result() {
                got = Some(res);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(15));
        }
        let elapsed_ms = poll_t0.elapsed().as_secs_f64() * 1000.0;
        match got {
            Some(BackgroundResult::EvidenceGraphRefresh {
                doc_name,
                mesh_revision,
                job_generation,
                captured_identity_sha256,
                scenario_sha256,
                policy_choice,
                graph,
                decision,
                refresh_note,
            }) => {
                assert_eq!(doc_name, doc.name);
                assert_eq!(mesh_revision, 2);
                assert_eq!(job_generation, 102);
                assert_eq!(captured_identity_sha256, "id-fresh-evidence");
                assert_eq!(scenario_sha256, expected_scenario_sha);
                assert_eq!(policy_choice, EvidencePolicyChoice::ConceptDesign);
                assert!(graph.verify_certificate_integrity());
                assert_eq!(graph.scenario_sha256, expected_scenario_sha);
                assert_eq!(decision.policy_report.policy_name, "concept_design");
                assert!(!refresh_note.is_empty());
            }
            other => panic!(
                "expected stamped BackgroundResult::EvidenceGraphRefresh (elapsed={elapsed_ms:.1}ms, got={})",
                match other {
                    None => "None (timeout)".to_string(),
                    Some(BackgroundResult::WorkerAborted { label }) => {
                        format!("WorkerAborted({label})")
                    }
                    Some(_) => "other BackgroundResult variant".to_string(),
                }
            ),
        }
    }

    /// Deterministic multi-phase cancellation & original `30 s` completion acceptance test for
    /// [`BackgroundWorker::submit_evidence_graph_refresh`] on the full heavy
    /// [`PartDocument::sample_hainbuch_flange()`] B-Rep (zero production overhead via `#[cfg(test)]`
    /// barrier/checkpoint hooks):
    /// 1. Cancel BEFORE rebuild -> measures `t_cancel -> worker_idle`, proves `0` OCCT acquisitions
    ///    and `0` stale publish.
    /// 2. Cancel DURING active `sample_hainbuch_flange()` rebuild -> proves cooperative mid-rebuild
    ///    cancellation via `rebuild_incremental_cancellable(..., Some(&job_ctx.cancellation))`
    ///    (`build.cancelled == true`), measures `t_cancel -> worker_idle`, `0` stale publish.
    /// 3. Cancel AFTER rebuild during cold Graph-Build (`existing_graph = None`) -> `0` stale publish.
    /// 4. Cancel AFTER rebuild during incremental Graph-Sync (`existing_graph = Some(...)`) -> `0` stale publish.
    /// 5. Cancel AFTER rebuild during FEM-Attach (`active_verified_fem = Some(...)`) -> `0` stale publish.
    /// 6. Fresh stamped cold `EvidenceGraphRefresh` (with FEM attach) completes within the original
    ///    `30 s` bound with intact SHA-256 certificate and zero leaked worker threads.
    #[test]
    fn c19b_worker_evidence_graph_deterministic_phase_cancel_and_30s_bound() {
        use hainbuch_core::fem::{BoundarySide, FemMesherKind, FemStatus};

        let doc = PartDocument::sample_hainbuch_flange();
        let scenario = EngineeringScenario::default();
        let expected_scenario_sha = scenario.scenario_digest_sha256();

        // Prepare one authentic seed graph & verified VoxelHex8 FemResult on `sample_hainbuch_flange()`
        // so Graph-Sync and FEM-Attach phases exercise real production paths.
        let seed_build = doc.rebuild(0.45);
        let seed_graph = EngineeringEvidenceGraph::build(&doc, &seed_build, &scenario);
        let fem_snap =
            FemSolveSnapshot::capture(&doc, &seed_build).expect("capture fem snapshot for attach");
        let fem_cfg = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [4500.0, -5500.0, 1500.0],
            material: doc.material,
            mesher: FemMesherKind::VoxelHex8,
            ..Default::default()
        };
        let fem_res = run_fem_analysis_on_snapshot(&fem_snap, &fem_cfg, &JobContext::new())
            .expect("verified VoxelHex8 fem solve for attach");
        assert_eq!(fem_res.status, FemStatus::Valid);
        assert!(fem_res.verify_integrity());

        let mut worker = BackgroundWorker::default();
        let live_counter = Arc::clone(&worker.live_threads);

        // Phase 1: Deterministic barrier BEFORE rebuild -> cancel -> release -> 0 OCCT, 0 stale publish
        let (gate_pre, mut handle_pre) =
            EvidenceJobTestGate::pair(EvidenceJobTestStage::BeforeRebuild);
        worker
            .submit_evidence_graph_refresh_with_test_gate(
                doc.clone(),
                0.45,
                1,
                501,
                "id-cancel-before-rebuild".into(),
                scenario.clone(),
                EvidencePolicyChoice::ConceptDesign,
                None,
                None,
                None,
                gate_pre,
            )
            .expect("submit phase 1 pre-rebuild cancel");
        assert!(worker.is_busy());
        assert!(
            handle_pre.wait_entered(std::time::Duration::from_secs(15)),
            "Phase 1 must reach BeforeRebuild barrier"
        );
        worker.cancel_current();
        assert!(!worker.is_busy());
        let t_cancel_pre = std::time::Instant::now();
        handle_pre.release();
        assert!(
            worker.wait_until_idle(std::time::Duration::from_secs(10)),
            "Phase 1 pre-rebuild cancelled worker must unwind promptly"
        );
        let cancel_before_rebuild_ms = t_cancel_pre.elapsed().as_secs_f64() * 1000.0;
        assert!(
            worker.poll_result().is_none(),
            "Phase 1 cancelled job must NEVER publish a stale result"
        );
        let tel_pre = worker
            .last_job_occt_telemetry()
            .expect("Phase 1 job telemetry recorded");
        assert!(
            tel_pre.cancelled,
            "Phase 1 telemetry must record cancelled=true"
        );
        assert_eq!(
            tel_pre.occt_profile.acquisitions, 0,
            "Phase 1 cancelled before rebuild must perform 0 OCCT acquisitions"
        );
        assert!(!handle_pre.observed_graph_build_entered());
        assert!(!handle_pre.observed_fem_attach_entered());

        // Phase 2: Deterministic start-checkpoint DURING active `sample_hainbuch_flange()` rebuild
        let acq_before_mid = hainbuch_kernel::occt_global_mutex_profile().acquisitions;
        let (gate_mid, handle_mid) =
            EvidenceJobTestGate::pair(EvidenceJobTestStage::DuringRebuildStart);
        worker
            .submit_evidence_graph_refresh_with_test_gate(
                doc.clone(),
                0.45,
                2,
                502,
                "id-cancel-during-rebuild".into(),
                scenario.clone(),
                EvidencePolicyChoice::ConceptDesign,
                None,
                None,
                None,
                gate_mid,
            )
            .expect("submit phase 2 mid-rebuild cancel");
        assert!(
            handle_mid.wait_entered(std::time::Duration::from_secs(15)),
            "Phase 2 must deterministically enter rebuild start checkpoint"
        );
        // Observe live OCCT entry (bounded to 25 ms so cancellation lands cleanly inside the
        // ~1.5-2.0 s `sample_hainbuch_flange()` rebuild rather than after completion).
        let occt_wait_t0 = std::time::Instant::now();
        while occt_wait_t0.elapsed() < std::time::Duration::from_millis(25) {
            if hainbuch_kernel::occt_global_mutex_profile().acquisitions
                >= acq_before_mid.saturating_add(2)
            {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        let t_cancel_mid = std::time::Instant::now();
        worker.cancel_current();
        assert!(!worker.is_busy());
        assert!(
            worker.wait_until_idle(std::time::Duration::from_secs(30)),
            "Phase 2 mid-rebuild cancelled worker must unwind cooperatively"
        );
        let cancel_during_rebuild_ms = t_cancel_mid.elapsed().as_secs_f64() * 1000.0;
        assert!(
            worker.poll_result().is_none(),
            "Phase 2 mid-rebuild cancelled job must NEVER publish a stale result"
        );
        assert!(
            handle_mid.observed_rebuild_cancelled(),
            "Phase 2 must prove `rebuild_incremental_cancellable` returned `build.cancelled == true`"
        );
        assert!(
            !handle_mid.observed_graph_build_entered(),
            "Phase 2 mid-rebuild cancel must skip EvidenceGraph::build"
        );
        let tel_mid = worker
            .last_job_occt_telemetry()
            .expect("Phase 2 job telemetry recorded");
        assert!(
            tel_mid.cancelled,
            "Phase 2 telemetry must record cancelled=true"
        );

        // Phase 3: Deterministic barrier AFTER rebuild during cold Graph-Build (`existing_graph = None`)
        let (gate_build, mut handle_build) =
            EvidenceJobTestGate::pair(EvidenceJobTestStage::AfterGraphBuildOrSync);
        worker
            .submit_evidence_graph_refresh_with_test_gate(
                doc.clone(),
                0.45,
                3,
                503,
                "id-cancel-after-graph-build".into(),
                scenario.clone(),
                EvidencePolicyChoice::ConceptDesign,
                None,
                None,
                None,
                gate_build,
            )
            .expect("submit phase 3 post-graph-build cancel");
        assert!(
            handle_build.wait_entered(std::time::Duration::from_secs(90)),
            "Phase 3 must reach AfterGraphBuildOrSync barrier (cold Graph-Build)"
        );
        assert!(handle_build.observed_graph_build_entered());
        assert!(!handle_build.observed_graph_sync_entered());
        worker.cancel_current();
        assert!(!worker.is_busy());
        let t_cancel_build = std::time::Instant::now();
        handle_build.release();
        assert!(
            worker.wait_until_idle(std::time::Duration::from_secs(10)),
            "Phase 3 post-graph-build cancelled worker must unwind immediately"
        );
        let cancel_after_graph_build_ms = t_cancel_build.elapsed().as_secs_f64() * 1000.0;
        assert!(
            worker.poll_result().is_none(),
            "Phase 3 cancelled cold Graph-Build must NEVER publish a stale result"
        );
        assert!(!handle_build.observed_fem_attach_entered());

        // Phase 4: Deterministic barrier AFTER rebuild during incremental Graph-Sync (`existing_graph = Some(...)`)
        let (gate_sync, mut handle_sync) =
            EvidenceJobTestGate::pair(EvidenceJobTestStage::AfterGraphBuildOrSync);
        worker
            .submit_evidence_graph_refresh_with_test_gate(
                doc.clone(),
                0.45,
                4,
                504,
                "id-cancel-after-graph-sync".into(),
                scenario.clone(),
                EvidencePolicyChoice::ConceptDesign,
                Some(seed_graph.clone()),
                Some(fem_cfg.clone()),
                None,
                gate_sync,
            )
            .expect("submit phase 4 post-graph-sync cancel");
        assert!(
            handle_sync.wait_entered(std::time::Duration::from_secs(90)),
            "Phase 4 must reach AfterGraphBuildOrSync barrier (incremental Graph-Sync)"
        );
        assert!(handle_sync.observed_graph_sync_entered());
        assert!(!handle_sync.observed_graph_build_entered());
        worker.cancel_current();
        assert!(!worker.is_busy());
        let t_cancel_sync = std::time::Instant::now();
        handle_sync.release();
        assert!(
            worker.wait_until_idle(std::time::Duration::from_secs(10)),
            "Phase 4 post-graph-sync cancelled worker must unwind immediately"
        );
        let cancel_after_graph_sync_ms = t_cancel_sync.elapsed().as_secs_f64() * 1000.0;
        assert!(
            worker.poll_result().is_none(),
            "Phase 4 cancelled Graph-Sync must NEVER publish a stale result"
        );
        assert!(!handle_sync.observed_fem_attach_entered());

        // Phase 5: Deterministic barrier AFTER rebuild during FEM-Attach (`active_verified_fem = Some(...)`)
        let (gate_fem, mut handle_fem) =
            EvidenceJobTestGate::pair(EvidenceJobTestStage::AfterFemAttach);
        worker
            .submit_evidence_graph_refresh_with_test_gate(
                doc.clone(),
                0.45,
                5,
                505,
                "id-cancel-after-fem-attach".into(),
                scenario.clone(),
                EvidencePolicyChoice::ConceptDesign,
                Some(seed_graph),
                Some(fem_cfg.clone()),
                Some((fem_res.clone(), fem_cfg.clone())),
                gate_fem,
            )
            .expect("submit phase 5 post-fem-attach cancel");
        assert!(
            handle_fem.wait_entered(std::time::Duration::from_secs(90)),
            "Phase 5 must reach AfterFemAttach barrier"
        );
        assert!(handle_fem.observed_fem_attach_entered());
        worker.cancel_current();
        assert!(!worker.is_busy());
        let t_cancel_fem = std::time::Instant::now();
        handle_fem.release();
        assert!(
            worker.wait_until_idle(std::time::Duration::from_secs(10)),
            "Phase 5 post-fem-attach cancelled worker must unwind immediately"
        );
        let cancel_after_fem_attach_ms = t_cancel_fem.elapsed().as_secs_f64() * 1000.0;
        assert!(
            worker.poll_result().is_none(),
            "Phase 5 cancelled FEM-Attach must NEVER publish a stale result"
        );

        // Phase 6: Fresh stamped production refresh on full `sample_hainbuch_flange()` within the
        // ORIGINAL `30 s` bound!
        let win_t0 = std::time::Instant::now();
        worker
            .submit_evidence_graph_refresh(
                doc.clone(),
                0.45,
                6,
                506,
                "id-c19b-30s-bound".into(),
                scenario,
                EvidencePolicyChoice::ConceptDesign,
                None,
                Some(fem_cfg.clone()),
                Some((fem_res, fem_cfg)),
            )
            .expect("submit phase 6 fresh stamped evidence refresh");
        let mut got = None;
        let deadline_30s = win_t0 + std::time::Duration::from_secs(30);
        while std::time::Instant::now() < deadline_30s {
            if let Some(res) = worker.poll_result() {
                got = Some(res);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        let winning_refresh_ms = win_t0.elapsed().as_secs_f64() * 1000.0;
        match got {
            Some(BackgroundResult::EvidenceGraphRefresh {
                doc_name,
                mesh_revision,
                job_generation,
                captured_identity_sha256,
                scenario_sha256,
                policy_choice,
                graph,
                decision,
                refresh_note,
            }) => {
                assert_eq!(doc_name, doc.name);
                assert_eq!(mesh_revision, 6);
                assert_eq!(job_generation, 506);
                assert_eq!(captured_identity_sha256, "id-c19b-30s-bound");
                assert_eq!(scenario_sha256, expected_scenario_sha);
                assert_eq!(policy_choice, EvidencePolicyChoice::ConceptDesign);
                assert!(graph.verify_certificate_integrity());
                assert_eq!(graph.scenario_sha256, expected_scenario_sha);
                assert_eq!(decision.policy_report.policy_name, "concept_design");
                assert_eq!(
                    graph.nodes.get(NODE_STRUCTURAL_FEM).map(|n| n.status),
                    Some(EvidenceStatus::Valid),
                    "Phase 6 winning refresh must anchor NODE_STRUCTURAL_FEM cleanly"
                );
                assert!(!refresh_note.is_empty());
            }
            other => panic!(
                "Phase 6 expected stamped BackgroundResult::EvidenceGraphRefresh within original 30s bound (elapsed={winning_refresh_ms:.1}ms, got={})",
                match other {
                    None => "None (30s timeout)".to_string(),
                    Some(BackgroundResult::WorkerAborted { label }) => {
                        format!("WorkerAborted({label})")
                    }
                    Some(_) => "other BackgroundResult variant".to_string(),
                }
            ),
        }

        eprintln!(
            "[c19b-worker-cancel-30s] pre_rebuild={cancel_before_rebuild_ms:.2}ms \
             during_rebuild={cancel_during_rebuild_ms:.2}ms(occt_acq={} cancel_waits={}) \
             after_graph_build={cancel_after_graph_build_ms:.2}ms \
             after_graph_sync={cancel_after_graph_sync_ms:.2}ms \
             after_fem_attach={cancel_after_fem_attach_ms:.2}ms \
             winning_refresh_30s_bound={winning_refresh_ms:.2}ms",
            tel_mid.occt_profile.acquisitions, tel_mid.occt_profile.cancelled_waits,
        );

        drop(worker);
        assert_eq!(
            live_counter.load(Ordering::Acquire),
            0,
            "all evidence worker threads must exit cleanly on Drop"
        );
    }

    #[test]
    fn worker_stamps_workholding_optimization_cancel_and_error_payloads() {
        let mut worker = BackgroundWorker::default();
        let req = WorkholdingRequirements {
            max_brep_finalists: 2,
            ..WorkholdingRequirements::default()
        };
        let policy = ValidationPolicy::concept_design();

        // 1. Submit & cancel cooperatively
        worker
            .submit_workholding_optimization(
                "DocCancel".into(),
                201,
                "wh-id-cancel".into(),
                req.clone(),
                policy.clone(),
            )
            .expect("submit workholding cancel");
        assert!(worker.is_busy());
        worker.cancel_current();
        assert!(!worker.is_busy());
        assert!(worker.poll_result().is_none());

        // 2. Submit valid job -> delivers Ok(report) stamped with exact generation & identity
        worker
            .submit_workholding_optimization(
                "DocFresh".into(),
                202,
                "wh-id-fresh".into(),
                req.clone(),
                policy.clone(),
            )
            .expect("submit workholding fresh");
        let mut got_ok = None;
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(60);
        while std::time::Instant::now() < deadline {
            if let Some(res) = worker.poll_result() {
                got_ok = Some(res);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        match got_ok {
            Some(BackgroundResult::WorkholdingOptimization {
                doc_name,
                job_generation,
                captured_identity_sha256,
                result: Ok(rep),
            }) => {
                assert_eq!(doc_name, "DocFresh");
                assert_eq!(job_generation, 202);
                assert_eq!(captured_identity_sha256, "wh-id-fresh");
                assert_eq!(rep.requirements_sha256, req.compute_digest_sha256());
                assert!(!rep.finalists.is_empty());
            }
            _ => panic!("expected Ok BackgroundResult::WorkholdingOptimization"),
        }

        // 3. Submit invalid requirements -> cleanly delivers Err(...) payload (not WorkerAborted)
        let bad_req = WorkholdingRequirements {
            operating_rpm: hainbuch_core::engineering::Rpm(-500.0),
            ..WorkholdingRequirements::default()
        };
        worker
            .submit_workholding_optimization(
                "DocErr".into(),
                203,
                "wh-id-err".into(),
                bad_req,
                policy,
            )
            .expect("submit invalid workholding");
        let mut got_err = None;
        let deadline_err = std::time::Instant::now() + std::time::Duration::from_secs(15);
        while std::time::Instant::now() < deadline_err {
            if let Some(res) = worker.poll_result() {
                got_err = Some(res);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(15));
        }
        assert!(
            matches!(
                got_err,
                Some(BackgroundResult::WorkholdingOptimization {
                    job_generation: 203,
                    result: Err(_),
                    ..
                })
            ),
            "invalid workholding requirements must cleanly deliver Err payload"
        );
    }

    fn make_test_motion_box_part(name: &str, lx: f64, ly: f64, lz: f64) -> PartDocument {
        use hainbuch_core::{BasePlane, FeatureKind, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        let mut doc = PartDocument::empty(name);
        let mut sk = Sketch2D::new();
        sk.add_rectangle(-lx * 0.5, -lz * 0.5, lx * 0.5, lz * 0.5, false);
        let sid = doc.push_feature(
            "Rect",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Pad",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: ly,
                symmetric: false,
                reverse: false,
            },
        );
        doc
    }

    fn make_test_motion_assembly() -> (AssemblyDocument, u32) {
        let mut asm = AssemblyDocument::empty("WorkerMotionTestAsm");
        let base_part = make_test_motion_box_part("BaseBlock", 20.0, 20.0, 20.0);
        let slider_part = make_test_motion_box_part("SliderBlock", 10.0, 10.0, 10.0);
        let _base_id = asm.add_part_component(
            "BaseBlock",
            "BASE-1",
            base_part,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.5, 0.5, 0.6],
        );
        let slider_id = asm.add_part_component(
            "SliderBlock",
            "SLIDER-1",
            slider_part,
            [0.0, 40.0, 0.0],
            [0.0, 0.0, 0.0],
            false,
            [0.2, 0.6, 0.8],
        );
        (asm, slider_id)
    }

    #[test]
    fn worker_stamps_motion_study_and_deterministic_barrier_race_and_cancel() {
        use hainbuch_core::assembly::{MotionCoverageMode, MotionKind, MotionStudyStatus};

        let (asm, slider_id) = make_test_motion_assembly();
        let mut cfg_a = MotionStudyConfig::for_component_id(
            slider_id,
            [0.0, 40.0, 0.0],
            [0.0, 1.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            25.0,
            6,
        );
        cfg_a.coverage_mode = MotionCoverageMode::ConservativeInterval;
        let id_a = MotionStudyRequestIdentity::compute(&asm, None, &cfg_a);

        let mut cfg_b = cfg_a.clone();
        cfg_b.end_val = 40.0;
        cfg_b.steps = 9;
        let id_b = MotionStudyRequestIdentity::compute(&asm, None, &cfg_b);
        assert_ne!(id_a.combined_sha256, id_b.combined_sha256);

        let mut worker = BackgroundWorker::default();
        let live_counter = Arc::clone(&worker.live_threads);

        // 1. Hold Job A deterministically at barrier AFTER compute -> cancel -> release A -> A must never be delivered
        let (gate_a, mut handle_a) = MotionJobTestGate::pair(false);
        worker
            .submit_motion_study_with_test_gate(
                asm.clone(),
                301,
                id_a.clone(),
                cfg_a.clone(),
                gate_a,
            )
            .expect("submit barrier-held motion job A");
        assert!(worker.is_busy());
        assert!(
            handle_a.wait_entered(std::time::Duration::from_secs(15)),
            "Job A must deterministically reach post-compute barrier"
        );
        worker.cancel_current();
        assert!(!worker.is_busy());
        handle_a.release();
        assert!(
            worker.poll_result().is_none(),
            "cancelled barrier-held Job A must NEVER be delivered"
        );

        // 2. Hold Job A2 at pre-compute barrier -> supersede with Job B -> release A2 -> ONLY Job B delivered!
        let (gate_a2, mut handle_a2) = MotionJobTestGate::pair(true);
        worker
            .submit_motion_study_with_test_gate(asm.clone(), 302, id_a.clone(), cfg_a, gate_a2)
            .expect("submit barrier-held motion job A2");
        assert!(
            handle_a2.wait_entered(std::time::Duration::from_secs(10)),
            "Job A2 must deterministically reach pre-compute barrier"
        );
        worker.cancel_current();
        let t_sub = std::time::Instant::now();
        worker
            .submit_motion_study(asm.clone(), 303, id_b.clone(), cfg_b)
            .expect("submit winning motion job B");
        assert!(
            t_sub.elapsed() < std::time::Duration::from_millis(50),
            "submit_motion_study must remain non-blocking, took {:?}",
            t_sub.elapsed()
        );
        handle_a2.release();

        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        let mut got = None;
        while std::time::Instant::now() < deadline {
            if let Some(res) = worker.poll_result() {
                got = Some(res);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        match got {
            Some(BackgroundResult::MotionStudy {
                assembly_name,
                job_generation,
                captured_identity,
                report,
            }) => {
                assert_eq!(assembly_name, asm.name);
                assert_eq!(job_generation, 303);
                assert_eq!(captured_identity, id_b);
                assert_eq!(report.status, MotionStudyStatus::VerifiedRange);
                assert_eq!(report.resolved_component_id, Some(slider_id));
                assert!(!report.any_collision);
            }
            _ => panic!("expected stamped BackgroundResult::MotionStudy for winning Job B"),
        }

        drop(worker);
        assert_eq!(
            live_counter.load(Ordering::Acquire),
            0,
            "all motion worker threads must exit cleanly on Drop"
        );
    }

    #[test]
    fn worker_motion_study_priority5_deterministic_cancel_under_occt_contention() {
        use hainbuch_core::assembly::{MotionCoverageMode, MotionKind, MotionStudyStatus};
        use std::sync::atomic::AtomicBool;

        let (asm, slider_id) = make_test_motion_assembly();
        let mut cfg = MotionStudyConfig::for_component_id(
            slider_id,
            [0.0, 40.0, 0.0],
            [0.0, 1.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            30.0,
            12,
        );
        cfg.coverage_mode = MotionCoverageMode::ConservativeInterval;
        let id = MotionStudyRequestIdentity::compute(&asm, None, &cfg);

        // Spawn a competing thread continuously holding OCCT kernel work (`g_occt_kernel_mutex`)
        let stop_contender = Arc::new(AtomicBool::new(false));
        let (started_tx, started_rx) = mpsc::channel();
        let stop_clone = Arc::clone(&stop_contender);
        let contender = std::thread::Builder::new()
            .name("occt-contention-driver".into())
            .spawn(move || {
                let block = BrepSolid::make_box([45.0, 35.0, 25.0], [0.0, 0.0, 0.0])
                    .expect("contender box");
                let bore =
                    BrepSolid::make_cylinder(10.0, 40.0, [22.5, -2.0, 12.5], [0.0, 1.0, 0.0])
                        .expect("contender cyl");
                let cut = block.cut(&bore).expect("contender cut");
                let _ = started_tx.send(());
                while !stop_clone.load(Ordering::Acquire) {
                    let _ = cut.project_hlr([0.4, 0.6, 0.7], [0.0, 1.0, 0.0], 0.35);
                }
            })
            .expect("spawn contender");
        started_rx
            .recv_timeout(std::time::Duration::from_secs(15))
            .expect("contender active");

        // 1. Measure real uncancelled motion sweep under OCCT mutex contention (wait vs compute split)
        let prof_before = hainbuch_kernel::occt_mutex_profile();
        let mut worker = BackgroundWorker::default();
        worker
            .submit_motion_study(asm.clone(), 401, id.clone(), cfg.clone())
            .expect("submit contended motion study");
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(45);
        let mut contended_report = None;
        while std::time::Instant::now() < deadline {
            if let Some(BackgroundResult::MotionStudy { report, .. }) = worker.poll_result() {
                contended_report = Some(*report);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        let prof_after = hainbuch_kernel::occt_mutex_profile();
        let report = contended_report.expect("contended motion study must complete");
        assert_eq!(report.status, MotionStudyStatus::VerifiedRange);
        let delta_contended = prof_after.contended.saturating_sub(prof_before.contended);
        let delta_wait_ms = prof_after
            .total_wait_ns
            .saturating_sub(prof_before.total_wait_ns) as f64
            / 1_000_000.0;

        // 2. Deterministic cancellation while contender is STILL actively holding OCCT mutex:
        //    hold pre-compute gate, release into contended OCCT work, trigger cancel_current(),
        //    and prove both non-blocking UI cancel (< 10 ms) AND prompt worker thread exit while
        //    OCCT contention remains active!
        let (gate_c, mut handle_c) = MotionJobTestGate::pair(true);
        let mut heavy_cfg = cfg;
        heavy_cfg.steps = 36;
        let heavy_id = MotionStudyRequestIdentity::compute(&asm, None, &heavy_cfg);
        worker
            .submit_motion_study_with_test_gate(asm, 402, heavy_id, heavy_cfg, gate_c)
            .expect("submit contended cancellable motion study");
        assert!(
            handle_c.wait_entered(std::time::Duration::from_secs(10)),
            "contended cancellable motion study entered worker"
        );
        handle_c.release();
        // Give the worker thread a brief deterministic opportunity to contend on OCCT, then cancel
        // while the contender is STILL running.
        std::thread::yield_now();
        let t_cancel_ui = std::time::Instant::now();
        worker.cancel_current();
        let cancel_ui_ms = t_cancel_ui.elapsed().as_secs_f64() * 1000.0;
        assert!(!worker.is_busy());
        assert!(worker.poll_result().is_none());
        assert!(
            cancel_ui_ms < 10.0,
            "UI cancel_current under OCCT contention must be non-blocking, took {cancel_ui_ms:.3} ms"
        );

        let t_unwind_under_contention = std::time::Instant::now();
        let unwind_deadline = std::time::Instant::now() + std::time::Duration::from_secs(15);
        while worker.active_thread_count() > 0 && std::time::Instant::now() < unwind_deadline {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let unwind_under_contention_ms = t_unwind_under_contention.elapsed().as_secs_f64() * 1000.0;
        assert_eq!(
            worker.active_thread_count(),
            0,
            "cancelled motion study worker must exit cleanly even while OCCT contender stays active"
        );

        stop_contender.store(true, Ordering::Release);
        let _ = contender.join();

        let live_counter = Arc::clone(&worker.live_threads);
        drop(worker);
        assert_eq!(live_counter.load(Ordering::Acquire), 0);

        eprintln!(
            "[CYCLE16_P5_WORKER_CONTENTION] total_elapsed_ms={:.2} base_build_ms={:.2} occt_mutex_wait_ms={:.2} compute_ms={:.2} kernel_contended_locks={} kernel_total_wait_ms={:.2} cancel_ui_ms={:.3} unwind_under_contention_ms={:.2}",
            report.timing.total_elapsed_ms,
            report.timing.base_build_ms,
            report.timing.occt_mutex_wait_ms,
            report.timing.compute_ms,
            delta_contended,
            delta_wait_ms,
            cancel_ui_ms,
            unwind_under_contention_ms
        );
    }

    #[test]
    fn worker_stamps_design_table_validation_and_deterministic_barrier_race_and_cancel() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.35);
        let solid = out.solid.as_ref().expect("flange solid");
        let opts = DesignTableValidationOptions {
            deflection_mm: 0.35,
            ..DesignTableValidationOptions::default()
        };
        let csv_a = "\
ConfigName,Flansch_D,Flansch_H,$MATERIAL
DN110_Bad,110,18,Unobtainium
";
        let csv_b = "\
ConfigName,Flansch_D,Flansch_H,$MATERIAL
DN110_Std,110,18,42CrMo4
DN140_Heavy,140,24,Aluminum6061
";
        let id_a = DesignTableRequestIdentity::compute(&doc, Some(solid), csv_a, &opts);
        let id_b = DesignTableRequestIdentity::compute(&doc, Some(solid), csv_b, &opts);
        assert_ne!(id_a.combined_sha256, id_b.combined_sha256);

        let mut worker = BackgroundWorker::default();
        let live_counter = Arc::clone(&worker.live_threads);

        // 1. Hold Job A deterministically at post-compute barrier -> cancel -> release -> A never delivered
        let (gate_a, mut handle_a) = DesignTableJobTestGate::pair(false);
        worker
            .submit_design_table_validation_with_test_gate(
                doc.clone(),
                501,
                id_a.clone(),
                csv_a.to_string(),
                opts.clone(),
                gate_a,
            )
            .expect("submit barrier design table job A");
        assert!(worker.is_busy());
        assert!(
            handle_a.wait_entered(std::time::Duration::from_secs(120)),
            "Job A must deterministically reach post-compute barrier"
        );
        worker.cancel_current();
        assert!(!worker.is_busy());
        handle_a.release();
        assert!(
            worker.poll_result().is_none(),
            "cancelled barrier-held Job A must NEVER be delivered"
        );

        // 2. Hold Job A2 at pre-compute barrier -> cancel & supersede with Job B -> release A2 -> ONLY B delivered!
        let (gate_a2, mut handle_a2) = DesignTableJobTestGate::pair(true);
        worker
            .submit_design_table_validation_with_test_gate(
                doc.clone(),
                502,
                id_a,
                csv_a.to_string(),
                opts.clone(),
                gate_a2,
            )
            .expect("submit barrier design table job A2");
        assert!(
            handle_a2.wait_entered(std::time::Duration::from_secs(60)),
            "Job A2 must deterministically reach pre-compute barrier"
        );
        worker.cancel_current();
        let t_sub = std::time::Instant::now();
        worker
            .submit_design_table_validation(doc.clone(), 503, id_b.clone(), csv_b.to_string(), opts)
            .expect("submit winning design table job B");
        assert!(
            t_sub.elapsed() < std::time::Duration::from_millis(50),
            "submit_design_table_validation must remain non-blocking, took {:?}",
            t_sub.elapsed()
        );
        handle_a2.release();

        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(180);
        let mut got = None;
        while std::time::Instant::now() < deadline {
            if let Some(res) = worker.poll_result() {
                got = Some(res);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        match got {
            Some(BackgroundResult::DesignTableValidation {
                doc_name,
                job_generation,
                captured_identity,
                batch,
            }) => {
                assert_eq!(doc_name, doc.name);
                assert_eq!(job_generation, 503);
                assert_eq!(captured_identity, id_b);
                assert_eq!(batch.request_identity, id_b);
                assert!(batch.all_valid);
                assert!(!batch.cancelled);
                assert_eq!(batch.row_reports.len(), 2);
                assert!(batch.staged_doc.is_some());
            }
            Some(BackgroundResult::WorkerAborted { label }) => {
                panic!("Job B unexpectedly returned WorkerAborted({label})");
            }
            None => {
                panic!(
                    "Job B timed out after 180s (is_busy={}, active_threads={})",
                    worker.is_busy(),
                    worker.active_thread_count()
                );
            }
            _ => panic!("expected stamped BackgroundResult::DesignTableValidation for Job B"),
        }

        drop(worker);
        assert_eq!(
            live_counter.load(Ordering::Acquire),
            0,
            "all design table worker threads must exit cleanly on Drop"
        );
    }

    #[test]
    fn c18b_worker_tls_contention_cancel_and_retirement_drain() {
        use hainbuch_core::{BasePlane, FeatureKind, PlaneRef};
        use hainbuch_sketch::Sketch2D;
        use std::sync::atomic::AtomicBool;
        use std::sync::Barrier;

        let _serial_guard = lock_c18b_contention_test_serializer();

        // Build a deterministic 8-hole parametric plate whose Design-Table rebuild creates multiple
        // intermediate BrepSolids across sequential OCCT boolean cuts.
        let mut doc = PartDocument::empty("C18B_WorkerCancelPlate");
        doc.set_parameter("Plate_H", "20", "mm", "plate thickness");
        let mut sk = Sketch2D::new();
        sk.add_rectangle(-30.0, -30.0, 60.0, 60.0, false);
        let sk_id = doc.push_feature(
            "BaseSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let base_fid = doc.push_feature(
            "BaseBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        doc.bind_parameter(base_fid, "depth_mm", "Plate_H");
        for i in 0..8 {
            let mut hsk = Sketch2D::new();
            let angle = (i as f64) * std::f64::consts::TAU / 8.0;
            hsk.add_circle(18.0 * angle.cos(), 18.0 * angle.sin(), 3.2, false);
            let h_id = doc.push_feature(
                format!("HoleSk_{i}"),
                FeatureKind::Sketch {
                    plane: PlaneRef::new(BasePlane::Top, 20.0),
                    plane_feature_id: None,
                    sketch: hsk,
                },
            );
            doc.push_feature(
                format!("HoleCut_{i}"),
                FeatureKind::ExtrudeCut {
                    sketch_id: h_id,
                    depth_mm: 35.0,
                    through_all: true,
                    symmetric: false,
                    reverse: true,
                },
            );
        }
        let baseline = doc.rebuild(0.35);
        let baseline_solid = baseline.solid.as_ref().expect("baseline plate solid");
        let unwind_solid_1 = baseline_solid.deep_copy().expect("unwind solid 1");
        let _ = unwind_solid_1.canonical_brep_sha256().expect("warm sha 1");
        let unwind_solid_2 = baseline_solid.deep_copy().expect("unwind solid 2");
        let _ = unwind_solid_2.canonical_brep_sha256().expect("warm sha 2");

        // Pre-build a deterministic 16-hole drilled plate whose fine tessellation holds
        // `FairOcctMutex` cleanly for ~300-400 ms on this host.
        let holder_plate =
            BrepSolid::make_box([120.0, 120.0, 16.0], [0.0, 0.0, 0.0]).expect("holder plate");
        let mut holes = Vec::new();
        for ix in 0..4 {
            for iy in 0..4 {
                let x = 20.0 + (ix as f64) * 26.0;
                let y = 20.0 + (iy as f64) * 26.0;
                holes.push(
                    BrepSolid::make_cylinder(5.5, 22.0, [x, y, -3.0], [0.0, 0.0, 1.0])
                        .expect("holder hole"),
                );
            }
        }
        let hole_refs: Vec<&BrepSolid> = holes.iter().collect();
        let holder_solid = holder_plate
            .cut_many(&hole_refs)
            .expect("holder cut_many")
            .fillet(&[1, 2, 3, 4], 1.2)
            .expect("holder fillet");
        drop(holes);
        drop(holder_plate);

        let csv = "\
ConfigName,Plate_H
P_22,22
P_24,24
P_26,26
P_28,28
";
        let opts = DesignTableValidationOptions {
            deflection_mm: 0.35,
            ..DesignTableValidationOptions::default()
        };
        let req_id = DesignTableRequestIdentity::compute(&doc, Some(baseline_solid), csv, &opts);

        let _ = hainbuch_kernel::drain_retired_occt_resources();
        let global_before = hainbuch_kernel::occt_global_mutex_profile();
        let retire_before = hainbuch_kernel::occt_retirement_telemetry();

        let holder_go = Arc::new(Barrier::new(2));
        let holder_started = Arc::new(AtomicBool::new(false));
        let holder_done = Arc::new(AtomicBool::new(false));
        let go_clone = Arc::clone(&holder_go);
        let started_clone = Arc::clone(&holder_started);
        let done_clone = Arc::clone(&holder_done);
        let holder_thread = std::thread::Builder::new()
            .name("c18b-worker-occt-holder".into())
            .spawn(move || {
                hainbuch_kernel::reset_occt_thread_mutex_profile();
                go_clone.wait();
                started_clone.store(true, Ordering::Release);
                let t0 = std::time::Instant::now();
                let _mesh = holder_solid.tessellate(0.008, 0.03);
                let holder_ms = t0.elapsed().as_secs_f64() * 1000.0;
                done_clone.store(true, Ordering::Release);
                (holder_ms, hainbuch_kernel::occt_thread_mutex_profile())
            })
            .expect("spawn holder");

        let mut worker = BackgroundWorker::default();
        let (gate, mut handle) = DesignTableJobTestGate::pair_with_unwind_solids(
            true,
            vec![unwind_solid_1, unwind_solid_2],
        );
        let t_sub = std::time::Instant::now();
        worker
            .submit_design_table_validation_with_test_gate(
                doc,
                601,
                req_id,
                csv.to_string(),
                opts,
                gate,
            )
            .expect("submit worker cancel job");
        let ui_submit_ms = t_sub.elapsed().as_secs_f64() * 1000.0;
        assert!(
            ui_submit_ms < 10.0,
            "UI submit must be non-blocking, took {ui_submit_ms:.3} ms"
        );
        assert!(handle.wait_entered(std::time::Duration::from_secs(10)));

        // Start the sustained ~350 ms OCCT holder FIRST so it enters FIFO ahead of our worker,
        // then release the worker into Row 1 Feature 1 (`extrude_polygon`, 100% cancellable!)
        // so it deterministically queues in `FairOcctMutex::lock_cancellable` even under 10-thread
        // parallel libtest load!
        holder_go.wait();
        let started_deadline = std::time::Instant::now() + std::time::Duration::from_secs(5);
        while !holder_started.load(Ordering::Acquire)
            && std::time::Instant::now() < started_deadline
        {
            std::thread::yield_now();
        }
        std::thread::sleep(std::time::Duration::from_millis(15));
        handle.release();
        std::thread::sleep(std::time::Duration::from_millis(45));

        // Cancel while holder is STILL active and measure condvar-woken unwind reaction time!
        let t_cancel_ui = std::time::Instant::now();
        worker.cancel_current();
        let cancel_ui_ms = t_cancel_ui.elapsed().as_secs_f64() * 1000.0;

        let t_unwind = std::time::Instant::now();
        assert!(
            worker.wait_until_idle(std::time::Duration::from_secs(10)),
            "cancelled worker must exit promptly under active OCCT hold"
        );
        let job_cancel_ms = t_unwind.elapsed().as_secs_f64() * 1000.0;
        let holder_still_active_on_exit = !holder_done.load(Ordering::Acquire);
        let retire_during_hold = hainbuch_kernel::occt_retirement_telemetry();
        let worker_tel = worker
            .last_job_occt_telemetry()
            .expect("worker must record TLS OCCT telemetry on cancel");
        let global_during_hold = hainbuch_kernel::occt_global_mutex_profile();

        let (holder_ms, holder_tls) = holder_thread.join().expect("join holder");
        let explicit_drained = hainbuch_kernel::drain_retired_occt_resources();
        let mut retire_after_drain = hainbuch_kernel::occt_retirement_telemetry();
        if retire_after_drain.pending_count > 0 {
            let _ = hainbuch_kernel::drain_retired_occt_resources();
            retire_after_drain = hainbuch_kernel::occt_retirement_telemetry();
        }

        assert!(
            holder_still_active_on_exit,
            "worker must cancel & unwind intermediate BrepSolids BEFORE holder finishes \
             (job_cancel_ms={job_cancel_ms:.2}, holder_ms={holder_ms:.2})"
        );
        assert!(worker_tel.cancelled);
        assert_eq!(worker_tel.job_gen, 1);
        assert!(
            worker_tel.occt_profile.cancelled_waits >= 1,
            "worker TLS must record cancelled_waits >= 1, got {:?}",
            worker_tel.occt_profile
        );
        assert!(
            worker_tel.occt_profile.cancelled_wait_ns > 0,
            "worker TLS must record cancelled_wait_ns > 0"
        );
        assert!(
            global_during_hold.cancelled_waits > global_before.cancelled_waits
                && global_during_hold.cancelled_wait_ns > global_before.cancelled_wait_ns,
            "global profile must account for cancelled wait"
        );
        let deferred_delta_hold = retire_during_hold
            .deferred_total
            .saturating_sub(retire_before.deferred_total);
        let deferred_delta_total = retire_after_drain
            .deferred_total
            .saturating_sub(retire_before.deferred_total);
        let drained_delta_total = retire_after_drain
            .drained_total
            .saturating_sub(retire_before.drained_total);
        assert!(
            deferred_delta_hold >= 1,
            "stack-unwind BrepSolid drops under active hold must defer (delta={deferred_delta_hold})"
        );
        assert!(
            drained_delta_total >= deferred_delta_hold,
            "all deferred drops must be drained (deferred={deferred_delta_total}, drained={drained_delta_total})"
        );
        assert_eq!(retire_after_drain.pending_count, 0);
        assert_eq!(retire_after_drain.pending_bytes, 0);
        assert!(worker.poll_result().is_none());

        eprintln!(
            "[C18B_WORKER_CANCEL_TLS] ui_submit_ms={ui_submit_ms:.3} cancel_ui_ms={cancel_ui_ms:.3} \
             job_cancel_ms={job_cancel_ms:.3} holder_ms={holder_ms:.2} holder_hold_ms={:.2} \
             worker_wall_ms={:.2} tls_cancel_waits={} tls_cancel_wait_ms={:.3} tls_hold_ms={:.2} \
             global_cancel_wait_ms={:.3} deferred_hold={} deferred_total={} drained_total={} \
             explicit_drained={} pending_after_drain={}",
            holder_tls.total_hold_ns as f64 / 1_000_000.0,
            worker_tel.wall_ms,
            worker_tel.occt_profile.cancelled_waits,
            worker_tel.occt_profile.cancelled_wait_ns as f64 / 1_000_000.0,
            worker_tel.occt_profile.total_hold_ns as f64 / 1_000_000.0,
            global_during_hold
                .cancelled_wait_ns
                .saturating_sub(global_before.cancelled_wait_ns) as f64
                / 1_000_000.0,
            deferred_delta_hold,
            deferred_delta_total,
            drained_delta_total,
            explicit_drained,
            retire_after_drain.pending_count,
        );
    }
}
