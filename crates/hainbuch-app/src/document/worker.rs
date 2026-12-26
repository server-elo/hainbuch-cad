//! Non-blocking background engineering worker thread for heavy FEM & Mesh Convergence computations.
//! Keeps the desktop egui / wgpu UI running smoothly at 60+ FPS while Gmsh / PCG solves run.

use crate::document::pdm::cleanup_pdm_temp_file;
use crate::viewport::{compute_visual_3d_diff_with_solid, VisualDiffState};
use hainbuch_core::drawing::{generate_drawing, DrawingDocument, DrawingOutput};
use hainbuch_core::fem::{
    run_adaptive_mesh_convergence, run_buckling_analysis_with_context,
    run_elastoplastic_analysis_with_context, run_fem_analysis_on_snapshot,
    run_fem_analysis_with_tnp, run_mesh_convergence_with_context, run_modal_analysis_with_context,
    run_nlgeom_analysis_with_context, run_thermal_analysis_with_context,
    run_thermomechanical_analysis_with_context, AdaptiveConvergenceConfig,
    AdaptiveConvergenceReport, FemConfig, FemResult, FemSolveSnapshot, MeshConvergenceReport,
    MeshConvergenceTolerance, ModalAnalysisResult,
};
use hainbuch_core::fem_physics::{
    BucklingAnalysisResult, ElastoplasticResult, NlgeomResult, ThermalAnalysisResult,
    ThermoMechanicalResult,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::tnp::TnpRegistry;
use hainbuch_core::PartDocument;
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::Arc;
use std::thread::JoinHandle;

/// Hard upper bound on previously-cancelled in-flight background worker threads kept alive
/// simultaneously before a new submission joins the oldest cancelled handle for backpressure.
const MAX_IN_FLIGHT_CANCELLED_HANDLES: usize = 4;

struct WorkerThreadGuard(Arc<AtomicUsize>);
impl WorkerThreadGuard {
    fn enter(counter: &Arc<AtomicUsize>) -> Self {
        counter.fetch_add(1, Ordering::AcqRel);
        Self(Arc::clone(counter))
    }
}
impl Drop for WorkerThreadGuard {
    fn drop(&mut self) {
        self.0.fetch_sub(1, Ordering::AcqRel);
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

#[allow(clippy::enum_variant_names)]
pub enum BackgroundResult {
    FemAnalysis {
        doc_name: String,
        mesh_revision: u64,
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
        output: Box<DrawingOutput>,
    },
    Visual3dDiff {
        doc_name: String,
        mesh_revision: u64,
        result: Result<VisualDiffState, String>,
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
            rx: None,
            handles: Vec::new(),
        }
    }
}

impl Drop for BackgroundWorker {
    fn drop(&mut self) {
        self.cancel_current();
        for handle in self.handles.drain(..) {
            let _ = handle.join();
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

    fn reap_finished_handles(&mut self) {
        let mut pending = Vec::with_capacity(self.handles.len());
        for handle in self.handles.drain(..) {
            if handle.is_finished() {
                let _ = handle.join();
            } else {
                pending.push(handle);
            }
        }
        self.handles = pending;
    }

    fn reap_and_bound_handles(&mut self) {
        self.reap_finished_handles();
        while self.handles.len() >= MAX_IN_FLIGHT_CANCELLED_HANDLES {
            let oldest = self.handles.remove(0);
            let _ = oldest.join();
            self.reap_finished_handles();
        }
    }

    fn next_job(&mut self) -> (u64, Arc<AtomicU64>, JobContext, Arc<AtomicUsize>) {
        if let Some(prev) = self.active_job.take() {
            prev.cancel();
        }
        let g = self.gen_counter.fetch_add(1, Ordering::AcqRel) + 1;
        self.active_gen = g;
        let job = JobContext::new();
        self.active_job = Some(job.clone());
        (
            g,
            Arc::clone(&self.gen_counter),
            job,
            Arc::clone(&self.live_threads),
        )
    }

    /// Spawns a tracked background job with:
    /// - Race-free `WorkerThreadGuard` entered BEFORE thread spawn (and dropped strictly AFTER
    ///   closure-owned OCCT handles / RAII guards unwind),
    /// - Thread-local `ScopedOcctCancelGuard` bound at thread entry so C++ `occt_is_cancelled()`
    ///   observes user cancellation across HLR, voxel classification, FEM, STEP, and booleans,
    /// - Bounded reaping of cancelled `JoinHandle`s to prevent unbounded detached OS threads.
    fn spawn_job<F>(&mut self, label: String, work: F) -> Result<(), String>
    where
        F: FnOnce(&JobContext) -> Option<BackgroundResult> + Send + 'static,
    {
        self.reap_and_bound_handles();
        let (job_gen, gen_arc, job_ctx, threads_arc) = self.next_job();
        let (tx, rx) = mpsc::channel();
        let thread_guard = WorkerThreadGuard::enter(&threads_arc);
        let handle = std::thread::Builder::new()
            .name("hainbuch-bg-worker".to_string())
            .spawn(move || {
                let _guard = thread_guard;
                let work = work;
                let maybe_result = {
                    let _occt_cancel_guard = hainbuch_kernel::ScopedOcctCancelGuard::bind(
                        job_ctx.cancellation.kernel_flag(),
                    );
                    if job_ctx.is_cancelled() || gen_arc.load(Ordering::Acquire) != job_gen {
                        drop(work);
                        None
                    } else {
                        work(&job_ctx)
                    }
                };
                if let Some(res) = maybe_result {
                    if !job_ctx.is_cancelled() && gen_arc.load(Ordering::Acquire) == job_gen {
                        let _ = tx.send((job_gen, res));
                    }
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
                        Err(_) => return None,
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
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        self.spawn_job(
            format!("NLGEOM ({num_load_steps} Schritte)"),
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
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        self.spawn_job(
            format!("Elastoplastizitaet J2 ({num_load_steps} Lastschritte)"),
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

    /// Generates an ISO 216 technical drawing (OCCT HLR projection + SVG/DXF) off the UI thread.
    #[allow(clippy::too_many_arguments)]
    pub fn submit_drawing_generation(
        &mut self,
        doc: PartDocument,
        mesh_revision: u64,
        solid: &BrepSolid,
        mesh: Arc<RenderMesh>,
        mass_props: MassProperties,
        mass_grams: f64,
        cfg: DrawingDocument,
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let doc_name = doc.name.clone();
        self.spawn_job("2D-Zeichnung (OCCT HLR)".into(), move |_job_ctx| {
            let output = generate_drawing(&doc, &solid_copy, &mesh, &mass_props, mass_grams, &cfg);
            Some(BackgroundResult::DrawingGeneration {
                doc_name,
                mesh_revision,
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

    /// Signals real cooperative cancellation via [`JobContext::cancel`] to the active solver/subprocess
    /// and atomically invalidates its generation so no stale results are accepted.
    /// Non-blocking on the UI thread (reaps only already-finished handles).
    pub fn cancel_current(&mut self) {
        if let Some(job) = self.active_job.take() {
            job.cancel();
        }
        self.gen_counter.fetch_add(1, Ordering::AcqRel);
        self.rx = None;
        self.active_label = None;
        self.reap_finished_handles();
    }

    pub fn poll_result(&mut self) -> Option<BackgroundResult> {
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn worker_generation_token_cancels_stale_jobs_and_completes_async_hlr_drawing() {
        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.45);
        let solid = out.solid.as_ref().expect("solid");
        let mut worker = BackgroundWorker::default();

        // 1. Submit an async HLR drawing job and immediately cancel -> must NOT be busy
        worker
            .submit_drawing_generation(
                doc.clone(),
                1,
                solid,
                Arc::new(out.mesh.clone()),
                out.mass_props,
                out.mass_grams,
                DrawingDocument::default(),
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
                solid,
                Arc::new(out.mesh),
                out.mass_props,
                out.mass_grams,
                DrawingDocument::default(),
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
        assert!(matches!(
            got,
            Some(BackgroundResult::DrawingGeneration {
                mesh_revision: 2,
                ..
            })
        ));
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
}
