//! Non-blocking background engineering worker thread for heavy FEM & Mesh Convergence computations.
//! Keeps the desktop egui / wgpu UI running smoothly at 60+ FPS while Gmsh / PCG solves run.

use hainbuch_core::fem::{
    run_fem_analysis, run_mesh_convergence, FemConfig, FemResult, MeshConvergenceReport,
};
use hainbuch_kernel::{BrepSolid, MassProperties, RenderMesh};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::sync::Arc;

pub enum BackgroundResult {
    FemAnalysis(FemResult),
    FemConvergence(MeshConvergenceReport),
}

pub struct BackgroundWorker {
    active_label: Option<String>,
    rx: Option<Receiver<BackgroundResult>>,
}

impl Default for BackgroundWorker {
    fn default() -> Self {
        Self {
            active_label: None,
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

    pub fn submit_fem_analysis(
        &mut self,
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
            let res = run_fem_analysis(&solid_copy, &mesh, &mass_props, &cfg);
            let _ = tx.send(BackgroundResult::FemAnalysis(res));
        });
        Ok(())
    }

    pub fn submit_fem_convergence(
        &mut self,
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
            let res = run_mesh_convergence(&solid_copy, &mesh, &mass_props, &cfg, &levels);
            let _ = tx.send(BackgroundResult::FemConvergence(res));
        });
        Ok(())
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
