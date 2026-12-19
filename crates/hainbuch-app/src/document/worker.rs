//! Non-blocking background engineering worker thread for heavy FEM & Mesh Convergence computations.
//! Keeps the desktop egui / wgpu UI running smoothly at 60+ FPS while Gmsh / PCG solves run.

use crate::document::pdm::cleanup_pdm_temp_file;
use crate::viewport::{compute_visual_3d_diff_with_solid, VisualDiffState};
use hainbuch_core::drawing::{generate_drawing, DrawingDocument, DrawingOutput};
use hainbuch_core::fem::{
    run_buckling_analysis, run_elastoplastic_analysis, run_fem_analysis, run_mesh_convergence,
    run_modal_analysis, run_nlgeom_analysis, run_thermal_analysis, run_thermomechanical_analysis,
    FemConfig, FemResult, MeshConvergenceReport, ModalAnalysisResult,
};
use hainbuch_core::fem_physics::{
    BucklingAnalysisResult, ElastoplasticResult, NlgeomResult, ThermalAnalysisResult,
    ThermoMechanicalResult,
};
use hainbuch_core::PartDocument;
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::Arc;

#[allow(clippy::enum_variant_names)]
pub enum BackgroundResult {
    FemAnalysis {
        doc_name: String,
        mesh_revision: u64,
        result: FemResult,
    },
    FemConvergence {
        doc_name: String,
        mesh_revision: u64,
        report: MeshConvergenceReport,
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
}

pub struct BackgroundWorker {
    active_label: Option<String>,
    active_gen: u64,
    gen_counter: Arc<AtomicU64>,
    rx: Option<Receiver<(u64, BackgroundResult)>>,
}

impl Default for BackgroundWorker {
    fn default() -> Self {
        Self {
            active_label: None,
            active_gen: 0,
            gen_counter: Arc::new(AtomicU64::new(0)),
            rx: None,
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

    fn next_generation(&mut self) -> (u64, Arc<AtomicU64>) {
        let g = self.gen_counter.fetch_add(1, Ordering::AcqRel) + 1;
        self.active_gen = g;
        (g, Arc::clone(&self.gen_counter))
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
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let (job_gen, gen_arc) = self.next_generation();
        let (tx, rx) = mpsc::channel();
        self.active_label = Some("FEM-Analyse".into());
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = run_fem_analysis(&solid_copy, &mesh, &mass_props, &cfg);
            if gen_arc.load(Ordering::Acquire) == job_gen {
                let _ = tx.send((
                    job_gen,
                    BackgroundResult::FemAnalysis {
                        doc_name,
                        mesh_revision,
                        result,
                    },
                ));
            }
        });
        Ok(())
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
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let (job_gen, gen_arc) = self.next_generation();
        let (tx, rx) = mpsc::channel();
        self.active_label = Some("Netzkonvergenz (3 Stufen)".into());
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let report = run_mesh_convergence(&solid_copy, &mesh, &mass_props, &cfg, &levels);
            if gen_arc.load(Ordering::Acquire) == job_gen {
                let _ = tx.send((
                    job_gen,
                    BackgroundResult::FemConvergence {
                        doc_name,
                        mesh_revision,
                        report,
                    },
                ));
            }
        });
        Ok(())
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
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let (job_gen, gen_arc) = self.next_generation();
        let (tx, rx) = mpsc::channel();
        self.active_label = Some(format!("Modalanalyse ({num_modes} Moden)"));
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = run_modal_analysis(&solid_copy, &mesh, &mass_props, &cfg, num_modes);
            if gen_arc.load(Ordering::Acquire) == job_gen {
                let _ = tx.send((
                    job_gen,
                    BackgroundResult::FemModal {
                        doc_name,
                        mesh_revision,
                        result,
                    },
                ));
            }
        });
        Ok(())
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
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let (job_gen, gen_arc) = self.next_generation();
        let (tx, rx) = mpsc::channel();
        self.active_label = Some("3D-Thermik-FEM".into());
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = run_thermal_analysis(
                &solid_copy,
                &mesh,
                &mass_props,
                &cfg,
                hot_temp_c,
                cold_temp_c,
                conductivity_w_mk,
            );
            if gen_arc.load(Ordering::Acquire) == job_gen {
                let _ = tx.send((
                    job_gen,
                    BackgroundResult::FemThermal {
                        doc_name,
                        mesh_revision,
                        result,
                    },
                ));
            }
        });
        Ok(())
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
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let (job_gen, gen_arc) = self.next_generation();
        let (tx, rx) = mpsc::channel();
        self.active_label = Some("Thermo-Mechanik-FEM".into());
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = run_thermomechanical_analysis(
                &solid_copy,
                &mesh,
                &mass_props,
                &cfg,
                hot_temp_c,
                cold_temp_c,
                ref_temp_c,
                conductivity_w_mk,
                alpha_per_k,
            );
            if gen_arc.load(Ordering::Acquire) == job_gen {
                let _ = tx.send((
                    job_gen,
                    BackgroundResult::FemThermoMechanical {
                        doc_name,
                        mesh_revision,
                        result,
                    },
                ));
            }
        });
        Ok(())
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
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let (job_gen, gen_arc) = self.next_generation();
        let (tx, rx) = mpsc::channel();
        self.active_label = Some(format!("Eigenwert-Beulen ({num_modes} Moden)"));
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = run_buckling_analysis(&solid_copy, &mesh, &mass_props, &cfg, num_modes);
            if gen_arc.load(Ordering::Acquire) == job_gen {
                let _ = tx.send((
                    job_gen,
                    BackgroundResult::FemBuckling {
                        doc_name,
                        mesh_revision,
                        result,
                    },
                ));
            }
        });
        Ok(())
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
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let (job_gen, gen_arc) = self.next_generation();
        let (tx, rx) = mpsc::channel();
        self.active_label = Some(format!("NLGEOM ({num_load_steps} Schritte)"));
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = run_nlgeom_analysis(&solid_copy, &mesh, &mass_props, &cfg, num_load_steps);
            if gen_arc.load(Ordering::Acquire) == job_gen {
                let _ = tx.send((
                    job_gen,
                    BackgroundResult::FemNlgeom {
                        doc_name,
                        mesh_revision,
                        result,
                    },
                ));
            }
        });
        Ok(())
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
    ) -> Result<(), String> {
        if self.is_busy() {
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let (job_gen, gen_arc) = self.next_generation();
        let (tx, rx) = mpsc::channel();
        self.active_label = Some(format!(
            "Elastoplastizitaet J2 ({num_load_steps} Lastschritte)"
        ));
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = run_elastoplastic_analysis(
                &solid_copy,
                &mesh,
                &mass_props,
                &cfg,
                tangent_modulus_mpa,
                num_load_steps,
            );
            if gen_arc.load(Ordering::Acquire) == job_gen {
                let _ = tx.send((
                    job_gen,
                    BackgroundResult::FemElastoplastic {
                        doc_name,
                        mesh_revision,
                        result,
                    },
                ));
            }
        });
        Ok(())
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
        let solid_copy = solid.deep_copy().map_err(|e| e.to_string())?;
        let doc_name = doc.name.clone();
        let (job_gen, gen_arc) = self.next_generation();
        let (tx, rx) = mpsc::channel();
        self.active_label = Some("2D-Zeichnung (OCCT HLR)".into());
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let output = generate_drawing(&doc, &solid_copy, &mesh, &mass_props, mass_grams, &cfg);
            if gen_arc.load(Ordering::Acquire) == job_gen {
                let _ = tx.send((
                    job_gen,
                    BackgroundResult::DrawingGeneration {
                        doc_name,
                        mesh_revision,
                        output: Box::new(output),
                    },
                ));
            }
        });
        Ok(())
    }

    /// Runs a 3D OCCT boolean revision diff off the UI thread and automatically removes any
    /// private Git-PDM temporary checkout file once loaded.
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
        if self.is_busy() && self.active_label.as_deref() != Some("3D-Revisionsvergleich") {
            if let Some(ref tp) = cleanup_temp_path {
                cleanup_pdm_temp_file(tp);
            }
            return Err("Hintergrund-Berechnung laeuft bereits".into());
        }
        let solid_copy = match current_solid.deep_copy() {
            Ok(s) => s,
            Err(e) => {
                if let Some(ref tp) = cleanup_temp_path {
                    cleanup_pdm_temp_file(tp);
                }
                return Err(e.to_string());
            }
        };
        let doc_name = current_doc.name.clone();
        let (job_gen, gen_arc) = self.next_generation();
        let (tx, rx) = mpsc::channel();
        self.active_label = Some("3D-Revisionsvergleich".into());
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = compute_visual_3d_diff_with_solid(
                &current_doc,
                Some(&solid_copy),
                &baseline_path,
                baseline_label,
                diff_revision,
            );
            if let Some(ref tp) = cleanup_temp_path {
                cleanup_pdm_temp_file(tp);
            }
            if gen_arc.load(Ordering::Acquire) == job_gen {
                let _ = tx.send((
                    job_gen,
                    BackgroundResult::Visual3dDiff {
                        doc_name,
                        mesh_revision,
                        result,
                    },
                ));
            }
        });
        Ok(())
    }

    /// Atomically invalidates any in-flight background worker generation so stale results are ignored.
    pub fn cancel_current(&mut self) {
        self.gen_counter.fetch_add(1, Ordering::AcqRel);
        self.rx = None;
        self.active_label = None;
    }

    pub fn poll_result(&mut self) -> Option<BackgroundResult> {
        let rx = self.rx.as_ref()?;
        match rx.try_recv() {
            Ok((job_gen, res)) => {
                self.rx = None;
                self.active_label = None;
                if job_gen == self.active_gen {
                    Some(res)
                } else {
                    None
                }
            }
            Err(TryRecvError::Empty) => None,
            Err(TryRecvError::Disconnected) => {
                self.rx = None;
                self.active_label = None;
                None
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
}
