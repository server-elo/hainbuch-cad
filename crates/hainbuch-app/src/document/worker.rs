//! Non-blocking background engineering worker thread for heavy FEM & Mesh Convergence computations.
//! Keeps the desktop egui / wgpu UI running smoothly at 60+ FPS while Gmsh / PCG solves run.

use hainbuch_core::fem::{
    run_buckling_analysis, run_elastoplastic_analysis, run_fem_analysis, run_mesh_convergence,
    run_modal_analysis, run_thermal_analysis, run_thermomechanical_analysis, FemConfig, FemResult,
    MeshConvergenceReport, ModalAnalysisResult,
};
use hainbuch_core::fem_physics::{
    BucklingAnalysisResult, ElastoplasticResult, ThermalAnalysisResult, ThermoMechanicalResult,
};
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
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
}

#[derive(Default)]
pub struct BackgroundWorker {
    active_label: Option<String>,
    rx: Option<Receiver<BackgroundResult>>,
}

impl BackgroundWorker {
    pub fn is_busy(&self) -> bool {
        self.rx.is_some()
    }

    pub fn active_label(&self) -> Option<&str> {
        self.active_label.as_deref()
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
        let (tx, rx) = mpsc::channel();
        self.active_label = Some("FEM-Analyse".into());
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = run_fem_analysis(&solid_copy, &mesh, &mass_props, &cfg);
            let _ = tx.send(BackgroundResult::FemAnalysis {
                doc_name,
                mesh_revision,
                result,
            });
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
        let (tx, rx) = mpsc::channel();
        self.active_label = Some("Netzkonvergenz (3 Stufen)".into());
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let report = run_mesh_convergence(&solid_copy, &mesh, &mass_props, &cfg, &levels);
            let _ = tx.send(BackgroundResult::FemConvergence {
                doc_name,
                mesh_revision,
                report,
            });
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
        let (tx, rx) = mpsc::channel();
        self.active_label = Some(format!("Modalanalyse ({num_modes} Moden)"));
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = run_modal_analysis(&solid_copy, &mesh, &mass_props, &cfg, num_modes);
            let _ = tx.send(BackgroundResult::FemModal {
                doc_name,
                mesh_revision,
                result,
            });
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
            let _ = tx.send(BackgroundResult::FemThermal {
                doc_name,
                mesh_revision,
                result,
            });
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
            let _ = tx.send(BackgroundResult::FemThermoMechanical {
                doc_name,
                mesh_revision,
                result,
            });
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
        let (tx, rx) = mpsc::channel();
        self.active_label = Some(format!("Eigenwert-Beulen ({num_modes} Moden)"));
        self.rx = Some(rx);
        std::thread::spawn(move || {
            let result = run_buckling_analysis(&solid_copy, &mesh, &mass_props, &cfg, num_modes);
            let _ = tx.send(BackgroundResult::FemBuckling {
                doc_name,
                mesh_revision,
                result,
            });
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
            let _ = tx.send(BackgroundResult::FemElastoplastic {
                doc_name,
                mesh_revision,
                result,
            });
        });
        Ok(())
    }

    pub fn cancel_current(&mut self) {
        self.rx = None;
        self.active_label = None;
    }

    pub fn poll_result(&mut self) -> Option<BackgroundResult> {
        let rx = self.rx.as_ref()?;
        match rx.try_recv() {
            Ok(res) => {
                self.rx = None;
                self.active_label = None;
                Some(res)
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
