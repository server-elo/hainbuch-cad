//! Structural 3D FEM Simulation Workspace (Built-In Native Tet10 / Conformal Tet10-Tet4 Gmsh / Voxel Hex8 + Mesh Convergence)
//! with 3D Viewport Face-Selection Binding for Fixed & Load Boundary Conditions.

use crate::ui::i18n::{active_unit_system, t};
use crate::ui::theme::active_theme_tokens;
#[cfg(test)]
use crate::ui::theme::{CAD_GREEN, CAD_NAVY, HAINBUCH_RED};
use crate::viewport::SelectionEngine;
use crate::workspaces::sanitize_ui_text;
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::evidence::{ContentHash, EngineeringEvidenceGraph, ReleaseDecision};
use hainbuch_core::fem::{
    compute_fem_bc_provenance_fingerprint_v2, evaluate_combined_modal_campbell_verdict,
    probe_gmsh_solver, refresh_gmsh_probe, resolve_gmsh_solver_report,
    validate_fem_grid_resolution, validate_modal_num_modes, verify_gmsh_minimal_mesh,
    AdaptiveConvergenceReport, BoundaryReference, BoundarySide, ConvergenceVerdict, FemConfig,
    FemMesherKind, FemModelBindingContext, FemPhysicalValidityVerdict, FemResult, FemStatus,
    GmshResolutionReport, MeshConvergenceReport, ModalAnalysisResult, ModalConvergenceStatus,
    ModalModelKind, SolverProbeReport, SolverProbeStatus, FEM_GRID_RESOLUTION_MAX,
    FEM_GRID_RESOLUTION_MIN, MODAL_NUM_MODES_DEFAULT, MODAL_NUM_MODES_MAX, MODAL_NUM_MODES_MIN,
};
#[cfg(test)]
use hainbuch_core::fem::{
    gmsh_version_provenance_note, parse_gmsh_version_triplet, probe_gmsh_binary_at,
    GmshCandidateCheck, GmshResolutionSource, PREFERRED_VERIFIED_GMSH_VERSION,
};
use hainbuch_core::fem_physics::{
    BucklingAnalysisResult, ElastoplasticResult, NlgeomResult, ThermalAnalysisResult,
    ThermoMechanicalResult,
};
use hainbuch_core::rotordynamics::CampbellReport;
use hainbuch_core::tnp::TnpRegistry;
use hainbuch_core::verify::OverallEngineeringVerdict;
use hainbuch_core::{MaterialKind, PartDocument};
use hainbuch_kernel::RenderMesh;
use serde::Serialize;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, UNIX_EPOCH};

/// Authoritative immutable composite identity tying a FEM solve or live workspace state to:
/// - Document content & pre-solve model revision (`doc_content_sha256`, `model_revision_sha256`),
/// - Exact OCCT B-Rep solid (`brep_solid_sha256`) and surface mesh/topology (`geometry_sha256`),
/// - Material specification (`material`, `material_sha256`),
/// - Every boundary condition, load vector, face binding, TNP ref, mesher, and resolution knob
///   (`bc_and_mesh_config_sha256` plus split load/BC vs mesh-config digests for precise drift diagnosis).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FemWorkspaceIdentity {
    pub doc_name: String,
    pub doc_content_sha256: String,
    pub model_revision_sha256: String,
    pub brep_solid_sha256: String,
    pub geometry_sha256: String,
    pub material: MaterialKind,
    pub material_sha256: String,
    pub tnp_registry_sha256: String,
    pub bc_and_mesh_config_sha256: String,
    pub load_bc_only_sha256: String,
    pub mesh_config_only_sha256: String,
}

#[inline]
fn canonical_f64_bits(v: f64) -> Result<u64, String> {
    if !v.is_finite() {
        return Err(format!("Nicht-endlicher FEM-Parameterwert ({v})"));
    }
    let norm = if v == 0.0 { 0.0_f64 } else { v };
    Ok(norm.to_bits())
}

fn compute_load_bc_only_sha256(cfg: &FemConfig) -> Result<String, String> {
    let mut fixed_ids = cfg.fixed_face_ids.clone();
    fixed_ids.sort_unstable();
    fixed_ids.dedup();
    let mut load_ids = cfg.load_face_ids.clone();
    load_ids.sort_unstable();
    load_ids.dedup();
    let force_bits = [
        canonical_f64_bits(cfg.force_n[0])?,
        canonical_f64_bits(cfg.force_n[1])?,
        canonical_f64_bits(cfg.force_n[2])?,
    ];
    #[derive(Serialize)]
    struct LoadBcPayload<'a> {
        schema: &'static str,
        fixed_side: BoundarySide,
        load_side: BoundarySide,
        fixed_face_ids: &'a [u32],
        load_face_ids: &'a [u32],
        fixed_refs: &'a [BoundaryReference],
        load_refs: &'a [BoundaryReference],
        force_bits: [u64; 3],
    }
    let payload = LoadBcPayload {
        schema: "hainbuch-fem-load-bc-v1",
        fixed_side: cfg.fixed_side,
        load_side: cfg.load_side,
        fixed_face_ids: &fixed_ids,
        load_face_ids: &load_ids,
        fixed_refs: &cfg.fixed_refs,
        load_refs: &cfg.load_refs,
        force_bits,
    };
    Ok(ContentHash::from_json(&payload).0)
}

fn compute_mesh_config_only_sha256(cfg: &FemConfig) -> String {
    #[derive(Serialize)]
    struct MeshCfgPayload {
        schema: &'static str,
        mesher: FemMesherKind,
        grid_resolution: usize,
    }
    let payload = MeshCfgPayload {
        schema: "hainbuch-fem-mesh-cfg-v1",
        mesher: cfg.mesher,
        grid_resolution: cfg.grid_resolution,
    };
    ContentHash::from_json(&payload).0
}

impl FemWorkspaceIdentity {
    pub fn compute(
        doc: &PartDocument,
        binding: &FemModelBindingContext,
        fem_cfg: &FemConfig,
        mesh: &RenderMesh,
        tnp_registry: &TnpRegistry,
    ) -> Result<Self, String> {
        let mut effective_cfg = fem_cfg.clone();
        effective_cfg.material = doc.material;
        let doc_content_sha256 = ContentHash::from_json(doc).0;
        let bc_and_mesh_config_sha256 =
            compute_fem_bc_provenance_fingerprint_v2(&effective_cfg, mesh, Some(tnp_registry))?;
        let load_bc_only_sha256 = compute_load_bc_only_sha256(&effective_cfg)?;
        let mesh_config_only_sha256 = compute_mesh_config_only_sha256(&effective_cfg);
        Ok(Self {
            doc_name: doc.name.clone(),
            doc_content_sha256,
            model_revision_sha256: binding.model_hash().to_string(),
            brep_solid_sha256: binding.brep_solid_sha256().to_string(),
            geometry_sha256: binding.geometry_sha256().to_string(),
            material: doc.material,
            material_sha256: binding.material_sha256().to_string(),
            tnp_registry_sha256: binding.tnp_registry_sha256().to_string(),
            bc_and_mesh_config_sha256,
            load_bc_only_sha256,
            mesh_config_only_sha256,
        })
    }
}

/// Specific drift cause explaining why a cached FEM result is stale relative to the live workspace.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FemDriftCause {
    GeometryOrParameters,
    Material,
    LoadOrBoundaryCondition,
    MeshConfiguration,
    Cancelled,
    DocumentOrBindingMissing,
    CertificateIntegrityFailed,
}

impl FemDriftCause {
    pub fn label_de(self) -> &'static str {
        match self {
            Self::GeometryOrParameters => "Geometrie / Parameter geaendert",
            Self::Material => "Werkstoff geaendert",
            Self::LoadOrBoundaryCondition => "Lastfall / Randbedingung geaendert",
            Self::MeshConfiguration => "Netzkonfiguration (Vernetzer / Netzfeinheit) geaendert",
            Self::Cancelled => "FEM-Auftrag abgebrochen",
            Self::DocumentOrBindingMissing => "Dokumentbindung / 3D-Solid fehlt",
            Self::CertificateIntegrityFailed => "Zertifikatsintegritaet fehlgeschlagen",
        }
    }
}

/// Authoritative live freshness state of the active FEM workspace result.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum FemFreshnessStatus {
    #[default]
    None,
    CurrentVerified {
        model_revision_sha256: String,
        brep_solid_sha256: String,
        bc_and_mesh_config_sha256: String,
    },
    Stale {
        causes: Vec<FemDriftCause>,
        detail_de: String,
    },
}

impl FemFreshnessStatus {
    pub fn is_current_verified(&self) -> bool {
        matches!(self, Self::CurrentVerified { .. })
    }

    #[cfg(test)]
    pub fn is_stale(&self) -> bool {
        matches!(self, Self::Stale { .. })
    }

    #[cfg(test)]
    pub fn has_cause(&self, cause: FemDriftCause) -> bool {
        match self {
            Self::Stale { causes, .. } => causes.contains(&cause),
            _ => false,
        }
    }
}

fn short_hash(h: &str) -> &str {
    &h[..h.len().min(12)]
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FemPhysicsMode {
    #[default]
    Static,
    Thermal,
    ThermoMechanical,
    Elastoplastic,
    Nlgeom,
    Buckling,
}

impl FemPhysicsMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::Static => t(
                "Linear-Statik (Tet10/Tet4/Hex8)",
                "Linear Static (Tet10/Tet4/Hex8)",
            ),
            Self::Thermal => t("3D-Waermeleitung (Thermik)", "3D Heat Conduction (Thermal)"),
            Self::ThermoMechanical => t("Thermo-Mechanik (gekoppelt)", "Coupled Thermo-Mechanical"),
            Self::Elastoplastic => t(
                "Elastoplastizitaet (J2 Newton-Raphson)",
                "Elastoplasticity (J2 Newton-Raphson)",
            ),
            Self::Nlgeom => t(
                "Grosse Verformung (NLGEOM Total-Lagrangian)",
                "Large Deformation (NLGEOM Total-Lagrangian)",
            ),
            Self::Buckling => t("Lineares Eigenwert-Beulen", "Linear Eigenvalue Buckling"),
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FemAction {
    None,
    RunAnalysis,
    RunConvergence,
    RunAdaptiveConvergence,
    RunModal,
    RunThermal,
    RunThermoMechanical,
    RunElastoplastic,
    RunNlgeom,
    RunBuckling,
    CancelWorker,
    OpenHeatmapIn3D,
    OpenCalculixLab,
    ConfirmLinkedSourceRefresh,
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct GmshEnvSnapshot {
    env_override: Option<String>,
    path_env: Option<String>,
    probed_path_stat: Option<(PathBuf, u64, u128, u32)>,
}

#[derive(Debug, Default)]
struct AsyncGmshProbeSlot {
    generation: u64,
    in_flight: bool,
    verifying_minimal: bool,
    latest_report: Option<SolverProbeReport>,
    latest_resolution: Option<GmshResolutionReport>,
    latest_env: Option<GmshEnvSnapshot>,
}

fn lock_gmsh_slot(
    mutex: &Mutex<AsyncGmshProbeSlot>,
) -> std::sync::MutexGuard<'_, AsyncGmshProbeSlot> {
    match mutex.lock() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    }
}

fn stat_gmsh_path(path: &Path) -> Option<(PathBuf, u64, u128, u32)> {
    let meta = std::fs::metadata(path).ok()?;
    let mtime_ns = meta
        .modified()
        .ok()
        .and_then(|t| t.duration_since(UNIX_EPOCH).ok())
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    #[cfg(unix)]
    let mode = {
        use std::os::unix::fs::PermissionsExt;
        meta.permissions().mode()
    };
    #[cfg(not(unix))]
    let mode = 0u32;
    Some((path.to_path_buf(), meta.len(), mtime_ns, mode))
}

fn capture_gmsh_env_snapshot(
    probed_path: Option<&Path>,
    override_path: Option<&Path>,
) -> GmshEnvSnapshot {
    let env_override = match override_path {
        Some(p) => Some(p.to_string_lossy().to_string()),
        None => std::env::var("GMSH_BIN")
            .ok()
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty()),
    };
    let path_env = if override_path.is_some() {
        None
    } else {
        std::env::var("PATH").ok()
    };
    let target_path = override_path
        .map(Path::to_path_buf)
        .or_else(|| env_override.as_deref().map(PathBuf::from))
        .or_else(|| probed_path.map(Path::to_path_buf));
    let probed_path_stat = target_path.as_deref().and_then(stat_gmsh_path);
    GmshEnvSnapshot {
        env_override,
        path_env,
        probed_path_stat,
    }
}

fn gmsh_status_path(status: &SolverProbeStatus) -> Option<&Path> {
    match status {
        SolverProbeStatus::NotFound => None,
        SolverProbeStatus::LocatedNotRunnable { path, .. }
        | SolverProbeStatus::RunnableVersionCompatible { path, .. }
        | SolverProbeStatus::VerifiedMinimalExecution { path, .. } => Some(path.as_path()),
    }
}

pub struct FemWorkspaceState {
    pub physics_mode: FemPhysicsMode,
    pub fem_cfg: FemConfig,
    pub fem_out: Option<FemResult>,
    pub solved_identity: Option<FemWorkspaceIdentity>,
    pub solved_cfg: Option<FemConfig>,
    pub freshness: FemFreshnessStatus,
    pub last_job_cancelled: bool,
    pub last_discarded_stale_job_notice: Option<String>,
    pub modal_mesh_revision: Option<u64>,
    pub fem_conv: Option<MeshConvergenceReport>,
    pub adaptive_conv: Option<AdaptiveConvergenceReport>,
    pub modal_out: Option<ModalAnalysisResult>,
    pub thermal_out: Option<Result<ThermalAnalysisResult, String>>,
    pub thermomech_out: Option<Result<ThermoMechanicalResult, String>>,
    pub buckling_out: Option<Result<BucklingAnalysisResult, String>>,
    pub elastoplastic_out: Option<Result<ElastoplasticResult, String>>,
    pub nlgeom_out: Option<Result<NlgeomResult, String>>,
    pub hot_temp_c: f64,
    pub cold_temp_c: f64,
    pub ref_temp_c: f64,
    pub tangent_modulus_ratio: f64,
    pub num_load_steps: usize,
    pub buckling_modes: usize,
    pub modal_num_modes: usize,
    pub last_validation_error: Option<String>,
    pub selected_modal_mode: usize,
    pub show_modal_in_3d: bool,
    pub show_3d_heatmap: bool,
    pub cached_vertex_stress: Option<Arc<Vec<f32>>>,
    pub cached_overlay_max: f32,
    pub overlay_revision: u64,
    gmsh_probe_report: Option<SolverProbeReport>,
    gmsh_resolution_report: Option<GmshResolutionReport>,
    gmsh_probe_env: Option<GmshEnvSnapshot>,
    gmsh_probe_slot: Arc<(Mutex<AsyncGmshProbeSlot>, Condvar)>,
    #[cfg(test)]
    test_probe_override: Option<(PathBuf, Duration)>,
}

impl Default for FemWorkspaceState {
    fn default() -> Self {
        Self {
            physics_mode: FemPhysicsMode::Static,
            fem_cfg: FemConfig::default(),
            fem_out: None,
            solved_identity: None,
            solved_cfg: None,
            freshness: FemFreshnessStatus::None,
            last_job_cancelled: false,
            last_discarded_stale_job_notice: None,
            modal_mesh_revision: None,
            fem_conv: None,
            adaptive_conv: None,
            modal_out: None,
            thermal_out: None,
            thermomech_out: None,
            buckling_out: None,
            elastoplastic_out: None,
            nlgeom_out: None,
            hot_temp_c: 120.0,
            cold_temp_c: 20.0,
            ref_temp_c: 20.0,
            tangent_modulus_ratio: 0.05,
            num_load_steps: 6,
            buckling_modes: 3,
            modal_num_modes: MODAL_NUM_MODES_DEFAULT,
            last_validation_error: None,
            selected_modal_mode: 0,
            show_modal_in_3d: false,
            show_3d_heatmap: false,
            cached_vertex_stress: None,
            cached_overlay_max: 1.0,
            overlay_revision: 0,
            gmsh_probe_report: None,
            gmsh_resolution_report: None,
            gmsh_probe_env: None,
            gmsh_probe_slot: Arc::new((Mutex::new(AsyncGmshProbeSlot::default()), Condvar::new())),
            #[cfg(test)]
            test_probe_override: None,
        }
    }
}

impl FemWorkspaceState {
    pub fn is_gmsh_probe_verifying_minimal(&self) -> bool {
        let slot = lock_gmsh_slot(&self.gmsh_probe_slot.0);
        slot.in_flight && slot.verifying_minimal
    }

    #[cfg(test)]
    pub fn is_gmsh_probe_in_flight(&self) -> bool {
        lock_gmsh_slot(&self.gmsh_probe_slot.0).in_flight
    }

    /// Read-only access to the latest typed Gmsh resolution report (resolved path, source,
    /// version, preferred verified version, and non-monotonic provenance note).
    #[cfg(test)]
    pub fn gmsh_resolution_report(&self) -> Option<&GmshResolutionReport> {
        self.gmsh_resolution_report.as_ref()
    }

    #[cfg(test)]
    pub fn gmsh_probe_report(&self) -> Option<&SolverProbeReport> {
        self.gmsh_probe_report.as_ref()
    }

    /// Configures an instance-local Gmsh binary + timeout override for parallel-safe tests
    /// without touching process-global `GMSH_BIN`. Passing `None` restores normal discovery.
    #[cfg(test)]
    pub fn set_test_gmsh_probe_override(&mut self, override_spec: Option<(PathBuf, Duration)>) {
        self.test_probe_override = override_spec;
        self.gmsh_probe_report = None;
        self.gmsh_resolution_report = None;
        self.gmsh_probe_env = None;
        let mut slot = lock_gmsh_slot(&self.gmsh_probe_slot.0);
        slot.generation = slot.generation.wrapping_add(1).max(1);
        slot.latest_report = None;
        slot.latest_resolution = None;
        slot.latest_env = None;
        slot.in_flight = false;
        slot.verifying_minimal = false;
    }

    fn current_test_override_path(&self) -> Option<&Path> {
        #[cfg(test)]
        {
            self.test_probe_override.as_ref().map(|(p, _)| p.as_path())
        }
        #[cfg(not(test))]
        {
            None
        }
    }

    /// Polls the background Gmsh probe thread without blocking the UI thread.
    /// Automatically triggers the initial probe on first call AND automatically invalidates and
    /// re-probes whenever `GMSH_BIN`, `PATH`, or the target binary's size/mtime/mode changes.
    /// Returns `true` while a background probe is still running.
    pub fn poll_gmsh_probe(&mut self) -> bool {
        let mut need_initial_probe = false;
        let mut need_refresh_probe = false;
        let override_path = self.current_test_override_path().map(Path::to_path_buf);
        let in_flight = {
            let mut slot = lock_gmsh_slot(&self.gmsh_probe_slot.0);
            if let Some(rep) = slot.latest_report.take() {
                self.gmsh_probe_report = Some(rep);
                self.gmsh_resolution_report = slot.latest_resolution.take();
                self.gmsh_probe_env = slot.latest_env.take();
            }
            if !slot.in_flight {
                if self.gmsh_probe_report.is_none() {
                    need_initial_probe = true;
                } else {
                    let current_path = self
                        .gmsh_probe_report
                        .as_ref()
                        .and_then(|r| gmsh_status_path(&r.status));
                    let live_env =
                        capture_gmsh_env_snapshot(current_path, override_path.as_deref());
                    if self.gmsh_probe_env.as_ref() != Some(&live_env) {
                        self.gmsh_probe_report = None;
                        self.gmsh_resolution_report = None;
                        self.gmsh_probe_env = None;
                        need_refresh_probe = true;
                    }
                }
            }
            slot.in_flight
        };

        if need_refresh_probe {
            self.spawn_gmsh_probe(true);
            return true;
        }
        if need_initial_probe {
            self.spawn_gmsh_probe(false);
            return true;
        }
        in_flight
    }

    /// Explicitly clears cached Gmsh probe state and spawns a fresh bounded background probe.
    pub fn refresh_gmsh_probe_async(&mut self) {
        self.gmsh_probe_report = None;
        self.gmsh_resolution_report = None;
        self.gmsh_probe_env = None;
        self.spawn_gmsh_probe(true);
    }

    /// Spawns a bounded background minimal Gmsh box-mesh verification run on the currently located
    /// runnable binary so `VerifiedMinimalExecution` (green) is backed by real mesh output.
    pub fn verify_gmsh_minimal_mesh_async(&mut self) {
        let Some(path) = self
            .gmsh_probe_report
            .as_ref()
            .and_then(|r| r.executable_path().map(Path::to_path_buf))
        else {
            self.refresh_gmsh_probe_async();
            return;
        };
        let slot_arc = Arc::clone(&self.gmsh_probe_slot);
        let override_path = self.current_test_override_path().map(Path::to_path_buf);
        let gen = {
            let mut slot = lock_gmsh_slot(&slot_arc.0);
            slot.generation = slot.generation.wrapping_add(1).max(1);
            slot.in_flight = true;
            slot.verifying_minimal = true;
            slot.generation
        };
        let base_candidates = self
            .gmsh_probe_report
            .as_ref()
            .map(|r| r.candidate_paths_checked.clone())
            .unwrap_or_else(|| vec![path.clone()]);
        let prev_resolution = self.gmsh_resolution_report.clone();
        let _ = std::thread::Builder::new()
            .name("hainbuch-gmsh-verify".into())
            .spawn(move || {
                let status = verify_gmsh_minimal_mesh(&path, Duration::from_secs(15));
                let env_snap =
                    capture_gmsh_env_snapshot(gmsh_status_path(&status), override_path.as_deref());
                let diag = match &status {
                    SolverProbeStatus::VerifiedMinimalExecution { diagnostic, .. }
                    | SolverProbeStatus::RunnableVersionCompatible { diagnostic, .. } => {
                        vec![diagnostic.clone()]
                    }
                    SolverProbeStatus::LocatedNotRunnable { reason, .. } => vec![reason.clone()],
                    SolverProbeStatus::NotFound => vec!["gmsh nicht gefunden".into()],
                };
                let updated_resolution = prev_resolution.map(|mut r| {
                    r.status = status.clone();
                    if let Some(d) = diag.first() {
                        r.diagnostic = d.clone();
                    }
                    r
                });
                let report = SolverProbeReport {
                    solver_name: "gmsh".into(),
                    status,
                    candidate_paths_checked: base_candidates,
                    diagnostics: diag,
                };
                let mut slot = lock_gmsh_slot(&slot_arc.0);
                if slot.generation == gen {
                    slot.latest_report = Some(report);
                    slot.latest_resolution = updated_resolution;
                    slot.latest_env = Some(env_snap);
                    slot.in_flight = false;
                    slot.verifying_minimal = false;
                }
                slot_arc.1.notify_all();
            });
    }

    fn spawn_gmsh_probe(&mut self, force_refresh: bool) {
        let slot_arc = Arc::clone(&self.gmsh_probe_slot);
        #[cfg(test)]
        let test_override = self.test_probe_override.clone();
        let gen = {
            let mut slot = lock_gmsh_slot(&slot_arc.0);
            slot.generation = slot.generation.wrapping_add(1).max(1);
            slot.in_flight = true;
            slot.verifying_minimal = false;
            slot.generation
        };
        let _ = std::thread::Builder::new()
            .name("hainbuch-gmsh-probe".into())
            .spawn(move || {
                #[cfg(test)]
                let (report, resolution_report, env_snap) =
                    if let Some((override_path, timeout)) = test_override {
                        let status = probe_gmsh_binary_at(&override_path, timeout);
                        let diag_str = match &status {
                            SolverProbeStatus::VerifiedMinimalExecution { diagnostic, .. }
                            | SolverProbeStatus::RunnableVersionCompatible { diagnostic, .. } => {
                                diagnostic.clone()
                            }
                            SolverProbeStatus::LocatedNotRunnable { reason, .. } => reason.clone(),
                            SolverProbeStatus::NotFound => "gmsh nicht gefunden".into(),
                        };
                        let ver_str = status.version_string().map(ToOwned::to_owned);
                        let parsed = ver_str.as_deref().and_then(parse_gmsh_version_triplet);
                        let (maj, min, patch) = match parsed {
                            Some((a, b, c)) => (Some(a), Some(b), c),
                            None => (None, None, None),
                        };
                        let prov_note =
                            gmsh_version_provenance_note(ver_str.as_deref(), maj, min, patch);
                        let runnable = status.is_runnable();
                        let res_rep = GmshResolutionReport {
                            resolved_path: if runnable {
                                Some(override_path.clone())
                            } else {
                                None
                            },
                            source: Some(GmshResolutionSource::EnvOverride),
                            version_string: ver_str,
                            version_major: maj,
                            version_minor: min,
                            version_patch: patch,
                            min_declared_version: "4.8".into(),
                            preferred_verified_version: PREFERRED_VERIFIED_GMSH_VERSION.into(),
                            version_provenance_note: prov_note,
                            status: status.clone(),
                            candidates_checked: vec![GmshCandidateCheck {
                                path: override_path.clone(),
                                source: GmshResolutionSource::EnvOverride,
                                runnable,
                                detail: diag_str.clone(),
                            }],
                            diagnostic: diag_str.clone(),
                        };
                        let env = capture_gmsh_env_snapshot(
                            gmsh_status_path(&status),
                            Some(override_path.as_path()),
                        );
                        (
                            SolverProbeReport {
                                solver_name: "gmsh".into(),
                                status,
                                candidate_paths_checked: vec![override_path],
                                diagnostics: vec![diag_str],
                            },
                            res_rep,
                            env,
                        )
                    } else {
                        let rep = if force_refresh {
                            refresh_gmsh_probe()
                        } else {
                            probe_gmsh_solver()
                        };
                        let res_rep = resolve_gmsh_solver_report();
                        let env = capture_gmsh_env_snapshot(gmsh_status_path(&rep.status), None);
                        (rep, res_rep, env)
                    };
                #[cfg(not(test))]
                let (report, resolution_report, env_snap) = {
                    let rep = if force_refresh {
                        refresh_gmsh_probe()
                    } else {
                        probe_gmsh_solver()
                    };
                    let res_rep = resolve_gmsh_solver_report();
                    let env = capture_gmsh_env_snapshot(gmsh_status_path(&rep.status), None);
                    (rep, res_rep, env)
                };
                let mut slot = lock_gmsh_slot(&slot_arc.0);
                if slot.generation == gen {
                    slot.latest_report = Some(report);
                    slot.latest_resolution = Some(resolution_report);
                    slot.latest_env = Some(env_snap);
                    slot.in_flight = false;
                    slot.verifying_minimal = false;
                }
                slot_arc.1.notify_all();
            });
    }

    #[cfg(test)]
    pub fn wait_gmsh_probe_settled(&mut self, timeout: Duration) -> Option<SolverProbeReport> {
        let _ = self.poll_gmsh_probe();
        let deadline = std::time::Instant::now() + timeout;
        {
            let mut slot = lock_gmsh_slot(&self.gmsh_probe_slot.0);
            while slot.in_flight {
                let Some(rem) = deadline.checked_duration_since(std::time::Instant::now()) else {
                    break;
                };
                slot = match self.gmsh_probe_slot.1.wait_timeout(slot, rem) {
                    Ok((g, _)) => g,
                    Err(poisoned) => poisoned.into_inner().0,
                };
            }
        }
        let _ = self.poll_gmsh_probe();
        self.gmsh_probe_report.clone()
    }

    /// Immediately hides and clears the 3D stress/modal overlay so stale stresses can NEVER render
    /// onto edited geometry or mutated load/material/mesh configurations.
    pub fn clear_stress_overlay(&mut self) {
        let had_overlay =
            self.show_3d_heatmap || self.show_modal_in_3d || self.cached_vertex_stress.is_some();
        self.show_3d_heatmap = false;
        self.show_modal_in_3d = false;
        self.cached_vertex_stress = None;
        self.cached_overlay_max = 1.0;
        if had_overlay {
            self.overlay_revision = self.overlay_revision.wrapping_add(1).max(1);
        }
    }

    /// Defense-in-depth viewport check: only allows rendering the 3D stress heatmap when the
    /// active static FEM result is cryptographically `CurrentVerified` (or a fresh modal overlay).
    pub fn is_overlay_fresh_for_viewport(&self, current_mesh_revision: u64) -> bool {
        if self.show_modal_in_3d {
            self.modal_mesh_revision == Some(current_mesh_revision)
                && self
                    .modal_out
                    .as_ref()
                    .is_some_and(|m| m.status == FemStatus::Valid)
        } else {
            self.freshness.is_current_verified()
                && self
                    .fem_out
                    .as_ref()
                    .is_some_and(|r| r.status == FemStatus::Valid)
        }
    }

    /// Installs a cryptographically verified, live-identity-matched static FEM result and enables
    /// its 3D von Mises stress overlay.
    pub fn apply_verified_result(
        &mut self,
        res: FemResult,
        identity: FemWorkspaceIdentity,
        cfg: FemConfig,
    ) {
        self.last_job_cancelled = false;
        self.last_discarded_stale_job_notice = None;
        let integ_ok = res.status == FemStatus::Valid && res.verify_integrity();
        if integ_ok && !res.vertex_von_mises_mpa.is_empty() {
            self.cached_vertex_stress = Some(Arc::new(res.vertex_von_mises_mpa.clone()));
            self.cached_overlay_max = res.max_von_mises_mpa.max(1e-3) as f32;
            self.show_3d_heatmap = true;
            self.show_modal_in_3d = false;
            self.overlay_revision = self.overlay_revision.wrapping_add(1).max(1);
        } else {
            self.clear_stress_overlay();
        }
        if integ_ok {
            self.freshness = FemFreshnessStatus::CurrentVerified {
                model_revision_sha256: identity.model_revision_sha256.clone(),
                brep_solid_sha256: identity.brep_solid_sha256.clone(),
                bc_and_mesh_config_sha256: identity.bc_and_mesh_config_sha256.clone(),
            };
        } else {
            self.freshness = FemFreshnessStatus::Stale {
                causes: vec![FemDriftCause::CertificateIntegrityFailed],
                detail_de: "FEM-Ergebnis fehlgeschlagen oder Zertifikat unvollstaendig.".into(),
            };
        }
        self.solved_identity = Some(identity);
        self.solved_cfg = Some(cfg);
        self.fem_out = Some(res);
    }

    /// Marks the FEM workspace stale immediately after an explicit job cancellation and disables
    /// any active 3D stress heatmap overlay.
    pub fn mark_cancelled(&mut self) {
        self.last_job_cancelled = true;
        self.clear_stress_overlay();
        let detail = if self.fem_out.is_some() {
            "FEM-Auftrag abgebrochen — vorheriges Ergebnis ist veraltet und nicht freigabefaehig."
        } else {
            "FEM-Auftrag abgebrochen — kein gueltiger aktueller Nachweis vorhanden."
        };
        self.freshness = FemFreshnessStatus::Stale {
            causes: vec![FemDriftCause::Cancelled],
            detail_de: detail.into(),
        };
    }

    /// Re-evaluates `self.freshness` against the authoritative live `FemWorkspaceIdentity` &
    /// `FemModelBindingContext` (NEVER just vertex count!). Immediately clears/hides the 3D
    /// stress heatmap whenever ANY source drift (geometry/parameters, material, load/BC,
    /// mesh config, cancellation, or certificate failure) is detected.
    pub fn evaluate_freshness(
        &mut self,
        live_identity: Option<&FemWorkspaceIdentity>,
        live_binding: Option<&FemModelBindingContext>,
        live_mesh: &RenderMesh,
        live_tnp: &TnpRegistry,
        current_mesh_revision: u64,
    ) -> &FemFreshnessStatus {
        // Clear modal overlay if mesh revision drifted
        if self.show_modal_in_3d && self.modal_mesh_revision != Some(current_mesh_revision) {
            self.clear_stress_overlay();
        }

        let Some(ref res) = self.fem_out else {
            if self.last_job_cancelled {
                self.clear_stress_overlay();
                self.freshness = FemFreshnessStatus::Stale {
                    causes: vec![FemDriftCause::Cancelled],
                    detail_de: "FEM-Auftrag abgebrochen — kein gueltiger aktueller Nachweis."
                        .into(),
                };
            } else {
                self.freshness = FemFreshnessStatus::None;
            }
            return &self.freshness;
        };

        let mut causes: Vec<FemDriftCause> = Vec::new();
        fn push_cause(causes: &mut Vec<FemDriftCause>, c: FemDriftCause) {
            if !causes.contains(&c) {
                causes.push(c);
            }
        }

        if self.last_job_cancelled {
            push_cause(&mut causes, FemDriftCause::Cancelled);
        }

        let integ = res.verify_integrity_detailed();
        if res.status != FemStatus::Valid || !integ.valid || !integ.document_bound {
            push_cause(&mut causes, FemDriftCause::CertificateIntegrityFailed);
        }

        match (live_identity, live_binding) {
            (Some(live_id), Some(live_bind)) => {
                let mut effective_live_cfg = self.fem_cfg.clone();
                effective_live_cfg.material = live_id.material;

                if let Some(ref cert) = res.integrity {
                    let mat_changed = cert.material_sha256 != live_id.material_sha256
                        || self
                            .solved_identity
                            .as_ref()
                            .is_some_and(|s| s.material_sha256 != live_id.material_sha256);
                    if mat_changed {
                        push_cause(&mut causes, FemDriftCause::Material);
                    }

                    let geom_changed = cert.brep_solid_sha256 != live_id.brep_solid_sha256
                        || cert.input_geometry_sha256 != live_id.geometry_sha256
                        || cert.tnp_registry_sha256 != live_id.tnp_registry_sha256
                        || (!mat_changed
                            && cert.model_revision_sha256.as_deref()
                                != Some(live_id.model_revision_sha256.as_str()));
                    if geom_changed {
                        push_cause(&mut causes, FemDriftCause::GeometryOrParameters);
                    }

                    if let Some(ref solved_id) = self.solved_identity {
                        if solved_id.load_bc_only_sha256 != live_id.load_bc_only_sha256 {
                            push_cause(&mut causes, FemDriftCause::LoadOrBoundaryCondition);
                        }
                        if solved_id.mesh_config_only_sha256 != live_id.mesh_config_only_sha256 {
                            push_cause(&mut causes, FemDriftCause::MeshConfiguration);
                        }
                        if solved_id.doc_content_sha256 != live_id.doc_content_sha256
                            && !mat_changed
                            && !geom_changed
                        {
                            push_cause(&mut causes, FemDriftCause::GeometryOrParameters);
                        }
                    }

                    if cert.bc_provenance_sha256 != live_id.bc_and_mesh_config_sha256
                        && !causes.contains(&FemDriftCause::LoadOrBoundaryCondition)
                        && !causes.contains(&FemDriftCause::MeshConfiguration)
                        && !causes.contains(&FemDriftCause::Material)
                        && !causes.contains(&FemDriftCause::GeometryOrParameters)
                    {
                        push_cause(&mut causes, FemDriftCause::LoadOrBoundaryCondition);
                    }
                } else {
                    push_cause(&mut causes, FemDriftCause::CertificateIntegrityFailed);
                }

                if res
                    .verify_model_binding(live_bind, &effective_live_cfg, live_mesh, Some(live_tnp))
                    .is_err()
                    && causes.is_empty()
                {
                    push_cause(&mut causes, FemDriftCause::GeometryOrParameters);
                }

                if causes.is_empty() {
                    self.freshness = FemFreshnessStatus::CurrentVerified {
                        model_revision_sha256: live_id.model_revision_sha256.clone(),
                        brep_solid_sha256: live_id.brep_solid_sha256.clone(),
                        bc_and_mesh_config_sha256: live_id.bc_and_mesh_config_sha256.clone(),
                    };
                } else {
                    if !self.show_modal_in_3d {
                        self.clear_stress_overlay();
                    }
                    let labels: Vec<&str> = causes.iter().map(|c| c.label_de()).collect();
                    self.freshness = FemFreshnessStatus::Stale {
                        causes,
                        detail_de: labels.join(" | "),
                    };
                }
            }
            _ => {
                push_cause(&mut causes, FemDriftCause::DocumentOrBindingMissing);
                self.clear_stress_overlay();
                let labels: Vec<&str> = causes.iter().map(|c| c.label_de()).collect();
                self.freshness = FemFreshnessStatus::Stale {
                    causes,
                    detail_de: labels.join(" | "),
                };
            }
        }
        &self.freshness
    }

    #[cfg(test)]
    pub fn apply_modal_result(&mut self, res: ModalAnalysisResult) {
        self.apply_modal_result_for_revision(res, None);
    }

    pub fn apply_modal_result_for_revision(
        &mut self,
        res: ModalAnalysisResult,
        mesh_revision: Option<u64>,
    ) {
        self.selected_modal_mode = 0;
        self.modal_mesh_revision = mesh_revision;
        if res.status == FemStatus::Valid {
            if let Some(m0) = res.modes.first() {
                if !m0.vertex_amplitudes.is_empty() {
                    self.cached_vertex_stress = Some(Arc::new(m0.vertex_amplitudes.clone()));
                    self.cached_overlay_max = 1.0;
                    self.show_3d_heatmap = true;
                    self.show_modal_in_3d = true;
                    self.overlay_revision = self.overlay_revision.wrapping_add(1).max(1);
                }
            }
        }
        self.modal_out = Some(res);
    }

    pub fn clear_results(&mut self) {
        self.fem_out = None;
        self.solved_identity = None;
        self.solved_cfg = None;
        self.freshness = FemFreshnessStatus::None;
        self.last_job_cancelled = false;
        self.last_discarded_stale_job_notice = None;
        self.last_validation_error = None;
        self.modal_mesh_revision = None;
        self.fem_conv = None;
        self.adaptive_conv = None;
        self.modal_out = None;
        self.thermal_out = None;
        self.thermomech_out = None;
        self.buckling_out = None;
        self.elastoplastic_out = None;
        self.nlgeom_out = None;
        self.selected_modal_mode = 0;
        self.show_modal_in_3d = false;
        self.show_3d_heatmap = false;
        self.cached_vertex_stress = None;
        self.cached_overlay_max = 1.0;
        self.overlay_revision = self.overlay_revision.wrapping_add(1);
    }

    /// Strictly validates FEM grid resolution, finite loads, and boundary selection without
    /// silent clamping or fallback.
    pub fn validate_fem_inputs(&self, require_distinct_load_bc: bool) -> Result<(), String> {
        let _ = validate_fem_grid_resolution(self.fem_cfg.grid_resolution)?;
        if !self.fem_cfg.force_n.iter().all(|v| v.is_finite()) {
            return Err("Ungueltige FEM-Last: Kraftkomponenten muessen endlich sein.".into());
        }
        if self.fem_cfg.fixed_face_ids.contains(&0) || self.fem_cfg.load_face_ids.contains(&0) {
            return Err(
                "Ungueltige B-Rep Randbedingung: Face-ID 0 ist ungueltig (1-basierte Face-IDs erforderlich)."
                    .into(),
            );
        }
        let no_explicit_faces = self.fem_cfg.fixed_face_ids.is_empty()
            && self.fem_cfg.fixed_refs.is_empty()
            && self.fem_cfg.load_face_ids.is_empty()
            && self.fem_cfg.load_refs.is_empty();
        if require_distinct_load_bc
            && no_explicit_faces
            && self.fem_cfg.fixed_side == self.fem_cfg.load_side
        {
            return Err(format!(
                "Ungueltige Randbedingung: Lagerseite ({:?}) und Lastseite ({:?}) duerfen ohne getrennte B-Rep-Flaechen nicht identisch sein.",
                self.fem_cfg.fixed_side, self.fem_cfg.load_side
            ));
        }
        Ok(())
    }

    /// Strictly validates 3D Modal FEM grid resolution and requested eigenmode count (`1..=6`).
    pub fn validate_modal_inputs(&self) -> Result<usize, String> {
        let _ = validate_fem_grid_resolution(self.fem_cfg.grid_resolution)?;
        if self.fem_cfg.fixed_face_ids.contains(&0) {
            return Err("Ungueltige B-Rep Lager-Randbedingung: Face-ID 0 ist ungueltig.".into());
        }
        validate_modal_num_modes(self.modal_num_modes)
    }

    pub fn select_modal_mode_overlay(&mut self, idx: usize) {
        if let Some(ref mres) = self.modal_out {
            if let Some(m) = mres.modes.get(idx) {
                self.selected_modal_mode = idx;
                if !m.vertex_amplitudes.is_empty() {
                    self.cached_vertex_stress = Some(Arc::new(m.vertex_amplitudes.clone()));
                    self.cached_overlay_max = 1.0;
                    self.show_3d_heatmap = true;
                    self.show_modal_in_3d = true;
                    self.overlay_revision = self.overlay_revision.wrapping_add(1).max(1);
                }
            }
        }
    }
}

fn normal_to_boundary_side(n: [f32; 3]) -> BoundarySide {
    let ax = n[0].abs();
    let ay = n[1].abs();
    let az = n[2].abs();
    if ay >= ax && ay >= az {
        if n[1] >= 0.0 {
            BoundarySide::TopY
        } else {
            BoundarySide::BottomY
        }
    } else if ax >= az {
        if n[0] >= 0.0 {
            BoundarySide::RightX
        } else {
            BoundarySide::LeftX
        }
    } else if n[2] >= 0.0 {
        BoundarySide::FrontZ
    } else {
        BoundarySide::BackZ
    }
}

#[allow(clippy::too_many_arguments)]
pub fn ui_fem(
    state: &mut FemWorkspaceState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    has_solid: bool,
    mass_grams: f64,
    mesh: &RenderMesh,
    mesh_revision: u64,
    tnp_registry: &TnpRegistry,
    live_binding: Option<&FemModelBindingContext>,
    evidence_graph: Option<&EngineeringEvidenceGraph>,
    release_decision: Option<&ReleaseDecision>,
    campbell_report: Option<&CampbellReport>,
    selection: &SelectionEngine,
    worker_busy: bool,
    worker_label: Option<&str>,
    worker_progress: f32,
    status_toast: &mut String,
) -> FemAction {
    let mut action = FemAction::None;
    let tk = active_theme_tokens();
    ui.heading(
        RichText::new(t(
            "Multiphysik 3D-FEM Simulation (Statik / Thermik / Thermo-Mechanik / J2-Plastizitaet / NLGEOM / Beulen)",
            "Multiphysics 3D FEM Simulation (Static / Thermal / Thermo-Mechanical / J2 Plasticity / NLGEOM / Buckling)",
        ))
        .color(tk.accent_primary),
    );
    ui.horizontal_wrapped(|ui| {
        ui.strong(t("Physik-Modus:", "Physics Mode:"));
        for mode in [
            FemPhysicsMode::Static,
            FemPhysicsMode::Thermal,
            FemPhysicsMode::ThermoMechanical,
            FemPhysicsMode::Elastoplastic,
            FemPhysicsMode::Nlgeom,
            FemPhysicsMode::Buckling,
        ] {
            ui.selectable_value(&mut state.physics_mode, mode, mode.label());
        }
    });
    ui.colored_label(
        tk.accent_warning,
        RichText::new(
            "Hinweis: NAFEMS-verifizierte Sparse-LDL^T & PCG Solver (Tet4/Tet10/Hex8). Fuer sicherheitskritische Bauteile Ergebnisse extern gegenpruefen.",
        )
        .small(),
    );
    state.fem_cfg.material = doc.material;
    let gmsh_probe_busy = state.poll_gmsh_probe();
    let gmsh_verifying_minimal = state.is_gmsh_probe_verifying_minimal();
    if gmsh_probe_busy {
        ui.ctx().request_repaint_after(Duration::from_millis(50));
    }
    let gmsh_status = state.gmsh_probe_report.as_ref().map(|r| r.status.clone());
    let uses_builtin_tet10 = matches!(
        state.fem_cfg.mesher,
        FemMesherKind::AutoConformalTet4 | FemMesherKind::NativeConformalTet10
    );
    let requires_external_gmsh = matches!(
        state.fem_cfg.mesher,
        FemMesherKind::ConformalTet10Gmsh | FemMesherKind::ConformalTet4Gmsh
    );
    let is_broken_gmsh = matches!(
        gmsh_status.as_ref(),
        Some(SolverProbeStatus::LocatedNotRunnable { .. })
    );

    let (g_bg, g_stroke, g_col, g_txt, g_detail) = if gmsh_verifying_minimal {
        (
            tk.info_bg,
            tk.accent_info,
            tk.accent_info,
            "Gmsh: Minimaler Mesh-Test laeuft im Hintergrund...".to_string(),
            None,
        )
    } else {
        match gmsh_status.as_ref() {
            None => (
                tk.info_bg,
                tk.accent_info,
                tk.accent_info,
                "Gmsh: Solver-Pruefung laeuft im Hintergrund...".to_string(),
                None,
            ),
            Some(SolverProbeStatus::NotFound) if requires_external_gmsh => (
                tk.error_bg,
                tk.accent_primary,
                tk.accent_primary,
                "Gmsh nicht gefunden — fuer den explizit gewaehlten Gmsh-Vernetzer erforderlich"
                    .to_string(),
                Some(
                    "Abhilfe: Auf 'Auto' oder 'Integriert: Konformes Tet10 (ohne Zusatzprogramm)' wechseln oder Gmsh 4.15.2 bereitstellen."
                        .to_string(),
                ),
            ),
            Some(SolverProbeStatus::NotFound) => (
                tk.faint_bg,
                tk.border,
                tk.text_muted,
                if uses_builtin_tet10 {
                    "Optionales externes Gmsh: Nicht installiert (integrierter Tet10-Vernetzer aktiv)"
                        .to_string()
                } else {
                    "Optionales externes Gmsh: Nicht installiert (Voxel Hex8 aktiv)".to_string()
                },
                None,
            ),
            Some(SolverProbeStatus::LocatedNotRunnable { path, reason }) => (
                tk.error_bg,
                tk.accent_primary,
                tk.accent_primary,
                format!("Gmsh: Gefunden, aber nicht lauffaehig ({})", path.display()),
                Some(format!("Ursache: {}", sanitize_ui_text(reason))),
            ),
            Some(SolverProbeStatus::RunnableVersionCompatible {
                path,
                version_string,
                ..
            }) => (
                tk.info_bg,
                tk.accent_info,
                tk.accent_info,
                format!(
                    "Gmsh: Lauffaehig & versionskompatibel (Version {}) - noch kein Minimal-Mesh verifiziert",
                    sanitize_ui_text(version_string)
                ),
                Some(format!("Pfad: {}", path.display())),
            ),
            Some(SolverProbeStatus::VerifiedMinimalExecution {
                path,
                version_string,
                minimal_check_ms,
                ..
            }) => (
                tk.success_bg,
                tk.accent_success,
                tk.accent_success,
                format!(
                    "Gmsh: Minimaler Mesh-Test verifiziert (Version {}, {} ms)",
                    sanitize_ui_text(version_string),
                    minimal_check_ms
                ),
                Some(format!("Pfad: {}", path.display())),
            ),
        }
    };

    let render_external_gmsh_details =
        |ui: &mut egui::Ui,
         state: &mut FemWorkspaceState,
         status_toast: &mut String,
         g_col: Color32,
         g_txt: &str,
         g_detail: Option<&str>| {
            ui.horizontal_wrapped(|ui| {
            ui.vertical(|ui| {
                ui.colored_label(g_col, RichText::new(g_txt).strong().small());
                if let Some(detail) = g_detail {
                    ui.label(RichText::new(detail).small().color(tk.text_primary));
                }
                if let Some(ref res_rep) = state.gmsh_resolution_report {
                    let src_str = res_rep.source.map(|s| s.as_str()).unwrap_or("None");
                    let path_str = res_rep
                        .resolved_path
                        .as_ref()
                        .map(|p| p.display().to_string())
                        .unwrap_or_else(|| "nicht gefunden".to_string());
                    let ver_str = res_rep.version_string.as_deref().unwrap_or("unbekannt");
                    ui.label(
                        RichText::new(format!(
                            "Gmsh-Aufloesung: source={src_str} | Pfad={} | Version={} | bevorzugt verifiziert={}",
                            sanitize_ui_text(&path_str),
                            sanitize_ui_text(ver_str),
                            sanitize_ui_text(&res_rep.preferred_verified_version),
                        ))
                        .small()
                        .color(tk.text_primary),
                    );
                    let prov_col = if res_rep.is_known_problematic_debian_4_13_1() {
                        tk.accent_warning
                    } else if !res_rep.is_runnable() {
                        if matches!(gmsh_status, Some(SolverProbeStatus::NotFound))
                            && !requires_external_gmsh
                        {
                            tk.text_muted
                        } else {
                            tk.accent_primary
                        }
                    } else {
                        tk.text_muted
                    };
                    ui.colored_label(
                        prov_col,
                        RichText::new(format!(
                            "Versions-Provenienz: {}",
                            sanitize_ui_text(&res_rep.version_provenance_note)
                        ))
                        .small(),
                    );
                    let skipped_broken = res_rep
                        .candidates_checked
                        .iter()
                        .filter(|c| !c.runnable)
                        .count();
                    if skipped_broken > 0 && !res_rep.diagnostic.trim().is_empty() {
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(format!(
                                "Kandidaten-Diagnose ({} uebersprungen/fehlerhaft): {}",
                                skipped_broken,
                                sanitize_ui_text(&res_rep.diagnostic)
                            ))
                            .small(),
                        );
                    }
                }
            });
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .add_enabled(
                        !gmsh_probe_busy,
                        egui::Button::new("Solver neu pruefen").small(),
                    )
                    .clicked()
                {
                    state.refresh_gmsh_probe_async();
                    *status_toast = "Gmsh Solver-Pruefung im Hintergrund gestartet...".into();
                }
                if matches!(
                    gmsh_status,
                    Some(SolverProbeStatus::RunnableVersionCompatible { .. })
                ) && ui
                    .add_enabled(
                        !gmsh_probe_busy,
                        egui::Button::new("Minimal-Mesh verifizieren").small(),
                    )
                    .clicked()
                {
                    state.verify_gmsh_minimal_mesh_async();
                    *status_toast =
                        "Minimaler Gmsh-Mesh-Test im Hintergrund gestartet...".into();
                }
            });
        });
        };

    // Single clean solver readiness box:
    // - Built-in Tet10 active with settled `NotFound` optional Gmsh (not probing / not verifying):
    //   ONE calm green bar + collapsed optional external Gmsh details (NEVER stacked conflicting
    //   "Bereit" + "Nicht installiert"!).
    // - Any in-flight background probe (`gmsh_probe_busy` / `gmsh_verifying_minimal`), unsettled
    //   `None` state, runnable/verified external Gmsh, broken `LocatedNotRunnable` binary, or
    //   explicit Gmsh mesher mode renders the standard Gmsh probe banner cleanly.
    let collapse_optional_gmsh = !requires_external_gmsh
        && !gmsh_probe_busy
        && !gmsh_verifying_minimal
        && matches!(gmsh_status, Some(SolverProbeStatus::NotFound));

    if uses_builtin_tet10 && collapse_optional_gmsh {
        Frame::NONE
            .fill(tk.success_bg)
            .stroke(Stroke::new(1.2_f32, tk.accent_success))
            .corner_radius(CornerRadius::same(5))
            .inner_margin(Margin::symmetric(10, 5))
            .show(ui, |ui| {
                ui.colored_label(
                    tk.accent_success,
                    RichText::new(
                        "Vernetzer bereit: Integrierter Tet10-Vernetzer aktiv (kein Zusatzprogramm noetig)",
                    )
                    .strong()
                    .small(),
                );
                let builtin_detail = match state.fem_cfg.mesher {
                    FemMesherKind::NativeConformalTet10 => {
                        "Konformes quadratisches Tet10 laeuft direkt eingebaut (Bernstein-Jacobi-zertifiziert, 0 externe Abhaengigkeiten)."
                    }
                    _ => {
                        "Auto-Modus nutzt den eingebauten konformen Tet10-Vernetzer (Bernstein-Jacobi-zertifiziert, kein Zusatzprogramm noetig)."
                    }
                };
                ui.label(RichText::new(builtin_detail).small().color(tk.text_primary));
                egui::CollapsingHeader::new(
                    RichText::new("Erweitert: Externes Gmsh (optional)")
                        .small()
                        .color(tk.text_muted),
                )
                .id_salt("fem_optional_gmsh_details")
                .default_open(false)
                .show(ui, |ui| {
                    render_external_gmsh_details(
                        ui,
                        state,
                        status_toast,
                        g_col,
                        &g_txt,
                        g_detail.as_deref(),
                    );
                });
            });
    } else if !uses_builtin_tet10 && collapse_optional_gmsh {
        egui::CollapsingHeader::new(
            RichText::new("Erweitert: Externes Gmsh (optional)")
                .small()
                .color(tk.text_muted),
        )
        .id_salt("fem_optional_gmsh_details")
        .default_open(false)
        .show(ui, |ui| {
            Frame::NONE
                .fill(g_bg)
                .stroke(Stroke::new(1.0_f32, g_stroke))
                .corner_radius(CornerRadius::same(5))
                .inner_margin(Margin::symmetric(10, 5))
                .show(ui, |ui| {
                    render_external_gmsh_details(
                        ui,
                        state,
                        status_toast,
                        g_col,
                        &g_txt,
                        g_detail.as_deref(),
                    );
                });
        });
    } else {
        Frame::NONE
            .fill(g_bg)
            .stroke(Stroke::new(1.2_f32, g_stroke))
            .corner_radius(CornerRadius::same(5))
            .inner_margin(Margin::symmetric(10, 5))
            .show(ui, |ui| {
                if uses_builtin_tet10 && !is_broken_gmsh {
                    ui.colored_label(
                        tk.accent_success,
                        RichText::new(
                            "Vernetzer bereit: Integrierter Tet10-Vernetzer aktiv (kein Zusatzprogramm noetig)",
                        )
                        .strong()
                        .small(),
                    );
                }
                render_external_gmsh_details(
                    ui,
                    state,
                    status_toast,
                    g_col,
                    &g_txt,
                    g_detail.as_deref(),
                );
            });
    }

    // Direct 3D-Viewport B-Rep Face Selection binding (supports exact fixed_face_ids / load_face_ids!)
    let sel_faces: Vec<u32> = selection.selected_faces.clone();
    let sel_face_info = selection
        .primary_face()
        .ne(&0)
        .then(|| mesh.faces.iter().find(|f| f.id == selection.primary_face()))
        .flatten();
    if let Some(fmeta) = sel_face_info {
        let mapped = normal_to_boundary_side(fmeta.normal);
        ui.horizontal_wrapped(|ui| {
            ui.colored_label(
                tk.accent_info,
                format!(
                    "3D-Auswahl: {} Flaeche(n) (Primaer #{}, {:?}):",
                    sel_faces.len().max(1),
                    fmeta.id,
                    mapped
                ),
            );
            if ui.small_button("Als Lager-Flaeche(n) binden").clicked() {
                state.fem_cfg.fixed_side = mapped;
                let picked = if sel_faces.is_empty() {
                    vec![fmeta.id]
                } else {
                    sel_faces.clone()
                };
                state.fem_cfg.fixed_face_ids = picked.clone();
                state.fem_cfg.fixed_refs = picked
                    .iter()
                    .filter_map(|&fid| {
                        BoundaryReference::capture_from_mesh(fid, mesh, Some(tnp_registry))
                    })
                    .collect();
                *status_toast = format!(
                    "FEM B-Rep Lager-Flaechen {:?} TNP-persistent gebunden ({} Refs)",
                    state.fem_cfg.fixed_face_ids,
                    state.fem_cfg.fixed_refs.len()
                );
            }
            if ui.small_button("Als Last-Flaeche(n) binden").clicked() {
                state.fem_cfg.load_side = mapped;
                let picked = if sel_faces.is_empty() {
                    vec![fmeta.id]
                } else {
                    sel_faces.clone()
                };
                state.fem_cfg.load_face_ids = picked.clone();
                state.fem_cfg.load_refs = picked
                    .iter()
                    .filter_map(|&fid| {
                        BoundaryReference::capture_from_mesh(fid, mesh, Some(tnp_registry))
                    })
                    .collect();
                *status_toast = format!(
                    "FEM B-Rep Last-Flaechen {:?} TNP-persistent gebunden ({} Refs)",
                    state.fem_cfg.load_face_ids,
                    state.fem_cfg.load_refs.len()
                );
            }
        });
    }
    if !state.fem_cfg.fixed_face_ids.is_empty()
        || !state.fem_cfg.load_face_ids.is_empty()
        || !state.fem_cfg.fixed_refs.is_empty()
        || !state.fem_cfg.load_refs.is_empty()
    {
        ui.horizontal_wrapped(|ui| {
            let tnp_tag =
                if !state.fem_cfg.fixed_refs.is_empty() || !state.fem_cfg.load_refs.is_empty() {
                    " [TNP-persistent]"
                } else {
                    ""
                };
            ui.label(
                RichText::new(format!(
                    "B-Rep Randbedingungen aktiv{tnp_tag}: Lager={:?} | Last={:?}",
                    state.fem_cfg.fixed_face_ids, state.fem_cfg.load_face_ids
                ))
                .small()
                .color(tk.accent_success),
            );
            if ui.small_button("B-Rep-Flaechen leeren").clicked() {
                state.fem_cfg.fixed_face_ids.clear();
                state.fem_cfg.load_face_ids.clear();
                state.fem_cfg.fixed_refs.clear();
                state.fem_cfg.load_refs.clear();
                *status_toast =
                    "FEM B-Rep-Flaechenbindungen geleert (Fallback auf Seitenwahl)".into();
            }
        });
    }

    ui.horizontal_wrapped(|ui| {
        ui.label("Vernetzer:");
        egui::ComboBox::from_id_salt("fem_mesher_cb_v3")
            .selected_text(match state.fem_cfg.mesher {
                FemMesherKind::AutoConformalTet4 => "Auto: Konformes Tet10 (Gmsh / Integriert)",
                FemMesherKind::NativeConformalTet10 => {
                    "Integriert: Konformes Tet10 (ohne Zusatzprogramm)"
                }
                FemMesherKind::ConformalTet10Gmsh => "Konformes Tet10 (Quadratisch via Gmsh)",
                FemMesherKind::ConformalTet4Gmsh => "Konformes Tet4 (via Gmsh)",
                FemMesherKind::VoxelHex8 => "Voxel Hex8 (Schnell-Naeherung)",
            })
            .show_ui(ui, |ui| {
                ui.selectable_value(
                    &mut state.fem_cfg.mesher,
                    FemMesherKind::AutoConformalTet4,
                    "Auto: Konformes Tet10 (Gmsh / Integriert)",
                );
                ui.selectable_value(
                    &mut state.fem_cfg.mesher,
                    FemMesherKind::NativeConformalTet10,
                    "Integriert: Konformes Tet10 (ohne Zusatzprogramm)",
                );
                ui.selectable_value(
                    &mut state.fem_cfg.mesher,
                    FemMesherKind::ConformalTet10Gmsh,
                    "Konformes Tet10 (Quadratisch via Gmsh)",
                );
                ui.selectable_value(
                    &mut state.fem_cfg.mesher,
                    FemMesherKind::ConformalTet4Gmsh,
                    "Konformes Tet4 (via Gmsh)",
                );
                ui.selectable_value(
                    &mut state.fem_cfg.mesher,
                    FemMesherKind::VoxelHex8,
                    "Voxel Hex8 (Schnell-Naeherung)",
                );
            });
        ui.separator();
        ui.label("Netzfeinheit:");
        ui.add(
            egui::Slider::new(
                &mut state.fem_cfg.grid_resolution,
                FEM_GRID_RESOLUTION_MIN..=FEM_GRID_RESOLUTION_MAX,
            )
            .clamping(egui::SliderClamping::Never),
        )
        .on_hover_text(format!(
            "Strikter Bereich: {FEM_GRID_RESOLUTION_MIN}..={FEM_GRID_RESOLUTION_MAX} (ungueltige Werte werden ohne stilles Klemmen abgewiesen)"
        ));
        ui.label("Modal-Moden:");
        ui.add(egui::DragValue::new(&mut state.modal_num_modes).speed(1.0))
            .on_hover_text(format!(
                "Strikter Bereich: {MODAL_NUM_MODES_MIN}..={MODAL_NUM_MODES_MAX} Moden"
            ));
        ui.label("Lager:");
        egui::ComboBox::from_id_salt("fem_fix_v3")
            .selected_text(format!("{:?}", state.fem_cfg.fixed_side))
            .show_ui(ui, |ui| {
                for s in [
                    BoundarySide::BottomY,
                    BoundarySide::TopY,
                    BoundarySide::LeftX,
                    BoundarySide::RightX,
                    BoundarySide::BackZ,
                    BoundarySide::FrontZ,
                ] {
                    ui.selectable_value(&mut state.fem_cfg.fixed_side, s, format!("{s:?}"));
                }
            });
        ui.label("Lastseite:");
        egui::ComboBox::from_id_salt("fem_load_v3")
            .selected_text(format!("{:?}", state.fem_cfg.load_side))
            .show_ui(ui, |ui| {
                for s in [
                    BoundarySide::TopY,
                    BoundarySide::BottomY,
                    BoundarySide::RightX,
                    BoundarySide::LeftX,
                    BoundarySide::FrontZ,
                    BoundarySide::BackZ,
                ] {
                    ui.selectable_value(&mut state.fem_cfg.load_side, s, format!("{s:?}"));
                }
            });
        crate::ui::i18n::drag_force_n_prefixed(
            ui,
            &mut state.fem_cfg.force_n[0],
            "Fx ",
            50.0,
            -5_000_000.0..=5_000_000.0,
        );
        crate::ui::i18n::drag_force_n_prefixed(
            ui,
            &mut state.fem_cfg.force_n[1],
            "Fy ",
            50.0,
            -5_000_000.0..=5_000_000.0,
        );
        crate::ui::i18n::drag_force_n_prefixed(
            ui,
            &mut state.fem_cfg.force_n[2],
            "Fz ",
            50.0,
            -5_000_000.0..=5_000_000.0,
        );
    });

    // Mode-specific Multiphysics parameters
    match state.physics_mode {
        FemPhysicsMode::Thermal | FemPhysicsMode::ThermoMechanical => {
            ui.horizontal_wrapped(|ui| {
                ui.strong("Thermik-Parameter:");
                ui.add(
                    egui::DragValue::new(&mut state.hot_temp_c)
                        .prefix("T_heiss ")
                        .suffix(" C")
                        .speed(1.0)
                        .range(-100.0..=1200.0),
                );
                ui.add(
                    egui::DragValue::new(&mut state.cold_temp_c)
                        .prefix("T_kalt ")
                        .suffix(" C")
                        .speed(1.0)
                        .range(-100.0..=1200.0),
                );
                if state.physics_mode == FemPhysicsMode::ThermoMechanical {
                    ui.add(
                        egui::DragValue::new(&mut state.ref_temp_c)
                            .prefix("T_ref ")
                            .suffix(" C")
                            .speed(1.0)
                            .range(-100.0..=1200.0),
                    );
                }
                if doc.has_verified_material() {
                    ui.label(
                        RichText::new(format!(
                            "Werkstoff: {} | k={:.1} W/(m*K), alpha={:.2e} 1/K",
                            doc.material_display_name(),
                            doc.material.thermal_conductivity_w_mk(),
                            doc.material.thermal_expansion_per_k()
                        ))
                        .small(),
                    );
                } else {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(
                            "Werkstoff: UNBEKANNT / nicht zugeordnet — thermische Stoffwerte gesperrt",
                        )
                        .small()
                        .strong(),
                    );
                }
            });
        }
        FemPhysicsMode::Elastoplastic => {
            ui.horizontal_wrapped(|ui| {
                ui.strong("J2-Elastoplastizitaet:");
                ui.add(
                    egui::DragValue::new(&mut state.tangent_modulus_ratio)
                        .prefix("Et/E ")
                        .speed(0.005)
                        .range(0.005..=0.50),
                );
                ui.label("Lastschritte:");
                ui.add(egui::Slider::new(&mut state.num_load_steps, 2..=12));
                let unit = active_unit_system();
                if doc.has_verified_material() {
                    ui.label(
                        RichText::new(format!(
                            "Streckgrenze Rp0.2 = {}, Et = {}",
                            unit.format_stress_mpa(doc.material.yield_strength_mpa()),
                            unit.format_stress_mpa(
                                doc.material.youngs_modulus_mpa() * state.tangent_modulus_ratio
                            )
                        ))
                        .small(),
                    );
                } else {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(
                            "Werkstoff: UNBEKANNT / nicht zugeordnet — Streckgrenze/E-Modul gesperrt",
                        )
                        .small()
                        .strong(),
                    );
                }
            });
        }
        FemPhysicsMode::Nlgeom => {
            ui.horizontal_wrapped(|ui| {
                ui.strong("NLGEOM (Green-Lagrange Total-Lagrangian):");
                ui.label("Lastschritte:");
                ui.add(egui::Slider::new(&mut state.num_load_steps, 2..=16));
                ui.label(
                    RichText::new("Inkl. geometrischer Spannungsversteifung K_T = K_mat + K_geo")
                        .small(),
                );
            });
        }
        FemPhysicsMode::Buckling => {
            ui.horizontal_wrapped(|ui| {
                ui.strong("Eigenwert-Beulen:");
                ui.label("Beulmoden:");
                ui.add(egui::Slider::new(&mut state.buckling_modes, 1..=6));
            });
        }
        FemPhysicsMode::Static => {}
    }

    // Re-evaluate live FEM freshness immediately AFTER all load/BC/material/mesh controls on this
    // frame so editing Fx/Fy/Fz, fixed/load faces, mesher, or grid_resolution flips to STALE and
    // clears the 3D stress heatmap on the EXACT same frame with zero stale flash!
    let live_identity = live_binding.and_then(|b| {
        FemWorkspaceIdentity::compute(doc, b, &state.fem_cfg, mesh, tnp_registry).ok()
    });
    state.evaluate_freshness(
        live_identity.as_ref(),
        live_binding,
        mesh,
        tnp_registry,
        mesh_revision,
    );

    let linked_drift_prov = doc
        .material_provenance
        .as_ref()
        .filter(|p| p.source_drift_detected || doc.is_legacy_unbound_neutral_import());
    let linked_drift_active = linked_drift_prov.is_some() || doc.is_legacy_unbound_neutral_import();
    let material_verified = doc.has_verified_material() && !linked_drift_active;
    if !material_verified {
        Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.4_f32, tk.accent_primary))
            .corner_radius(CornerRadius::same(5))
            .inner_margin(Margin::symmetric(10, 6))
            .show(ui, |ui| {
                if linked_drift_active {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(
                            "DRIFT: Verknuepfte CAD-Quelle geaendert — NOT_VERIFIED / MATERIAL_UNASSIGNED_UNKNOWN",
                        )
                        .strong(),
                    );
                    if let Some(prov) = linked_drift_prov {
                        if let Some(ref reason) = prov.source_drift_reason {
                            ui.label(
                                RichText::new(format!("Ursache: {}", sanitize_ui_text(reason)))
                                    .small()
                                    .color(tk.text_primary),
                            );
                        }
                        if let Some(ref live_sha) = prov.detected_live_source_sha256 {
                            let short_live = &live_sha[..live_sha.len().min(12)];
                            let live_mat = prov
                                .detected_live_material
                                .map(|m| m.name())
                                .unwrap_or("UNBEKANNT");
                            ui.label(
                                RichText::new(format!(
                                    "Live-SHA-256: {short_live} | Erkanntes Live-Material: {live_mat}"
                                ))
                                .small()
                                .color(tk.text_muted),
                            );
                        }
                    }
                }
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(
                        "NOT_VERIFIED / GESPERRT — Material: UNBEKANNT / nicht zugeordnet (Masse nicht verifiziert)",
                    )
                    .strong(),
                );
                ui.label(
                    RichText::new(
                        "Statik-FEM, Modalanalyse, Thermik, J2-Plastizitaet, NLGEOM und Beulen sind blockiert, bis ein verifizierter Werkstoff manuell zugewiesen wird.",
                    )
                    .small()
                    .color(tk.text_primary),
                );
                if linked_drift_active
                    && ui
                        .add(
                            egui::Button::new(
                                RichText::new("Verknüpfte Quelle bestätigen / aktualisieren")
                                    .strong()
                                    .color(Color32::WHITE),
                            )
                            .fill(tk.selection_fill),
                        )
                        .clicked()
                {
                    action = FemAction::ConfirmLinkedSourceRefresh;
                }
            });
        ui.add_space(4.0);
    }

    let require_distinct_bc = matches!(
        state.physics_mode,
        FemPhysicsMode::Static
            | FemPhysicsMode::Elastoplastic
            | FemPhysicsMode::Nlgeom
            | FemPhysicsMode::Buckling
    );
    let live_fem_input_err = state.validate_fem_inputs(require_distinct_bc).err();
    let live_modal_input_err = state.validate_modal_inputs().err();
    if let Some(err) = live_fem_input_err
        .as_deref()
        .or(live_modal_input_err.as_deref())
        .or(state.last_validation_error.as_deref())
    {
        Frame::NONE
            .fill(tk.error_bg)
            .stroke(Stroke::new(1.3_f32, tk.accent_primary))
            .corner_radius(CornerRadius::same(4))
            .inner_margin(Margin::symmetric(8, 5))
            .show(ui, |ui| {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(format!(
                        "UNGUELTIGE FEM/MODAL-EINGABE (Start blockiert): {}",
                        sanitize_ui_text(err)
                    ))
                    .small()
                    .strong(),
                );
            });
    }

    ui.horizontal_wrapped(|ui| {
        let primary_label = match state.physics_mode {
            FemPhysicsMode::Static => t("Statik-FEM starten", "Run Static FEM"),
            FemPhysicsMode::Thermal => t("3D-Thermik starten", "Run 3D Thermal"),
            FemPhysicsMode::ThermoMechanical => {
                t("Thermo-Mechanik starten", "Run Thermo-Mechanical")
            }
            FemPhysicsMode::Elastoplastic => {
                t("J2-Elastoplastizitaet starten", "Run J2 Elastoplasticity")
            }
            FemPhysicsMode::Nlgeom => t("NLGEOM (Grosse Verformung) starten", "Run NLGEOM Solver"),
            FemPhysicsMode::Buckling => t("Beulanalyse starten", "Run Buckling Analysis"),
        };
        if ui
            .add_enabled(
                has_solid && material_verified && !worker_busy && live_fem_input_err.is_none(),
                egui::Button::new(RichText::new(primary_label).strong()),
            )
            .clicked()
        {
            action = match state.physics_mode {
                FemPhysicsMode::Static => FemAction::RunAnalysis,
                FemPhysicsMode::Thermal => FemAction::RunThermal,
                FemPhysicsMode::ThermoMechanical => FemAction::RunThermoMechanical,
                FemPhysicsMode::Elastoplastic => FemAction::RunElastoplastic,
                FemPhysicsMode::Nlgeom => FemAction::RunNlgeom,
                FemPhysicsMode::Buckling => FemAction::RunBuckling,
            };
        }
        if worker_busy
            && ui
                .button(format!("Abbrechen ({:.0}%)", worker_progress * 100.0))
                .clicked()
        {
            action = FemAction::CancelWorker;
        }
        if ui
            .add_enabled(
                has_solid && material_verified && !worker_busy && live_fem_input_err.is_none(),
                egui::Button::new("3-Stufen Netzkonvergenz (6 / 9 / 12)"),
            )
            .clicked()
        {
            action = FemAction::RunConvergence;
        }
        if ui
            .add_enabled(
                has_solid && material_verified && !worker_busy && live_fem_input_err.is_none(),
                egui::Button::new("Adaptive Konvergenz (Auto)"),
            )
            .on_hover_text(
                "Verfeinert automatisch bis Verschiebung, Dehnenergie & Spannung konvergieren und erkennt Spannungssingularitaeten",
            )
            .clicked()
        {
            action = FemAction::RunAdaptiveConvergence;
        }
        if ui
            .add_enabled(
                has_solid && material_verified && !worker_busy && live_modal_input_err.is_none(),
                egui::Button::new(
                    RichText::new(format!("Modalanalyse ({} Moden)", state.modal_num_modes))
                        .strong()
                        .color(tk.accent_info),
                ),
            )
            .on_hover_text("Berechnet die niedrigsten Eigenfrequenzen (Hz) und Schwingungsformen")
            .clicked()
        {
            action = FemAction::RunModal;
        }
        let overlay_allowed = state.cached_vertex_stress.is_some()
            && state.is_overlay_fresh_for_viewport(mesh_revision);
        if overlay_allowed {
            ui.separator();
            let overlay_lbl = if state.show_modal_in_3d {
                "3D-Modal-Amplitude aktiv"
            } else {
                "3D-Heatmap aktiv"
            };
            ui.checkbox(&mut state.show_3d_heatmap, overlay_lbl);
            if ui
                .button(
                    RichText::new("Im 3D-Viewport anzeigen")
                        .strong()
                        .color(tk.accent_info),
                )
                .clicked()
            {
                state.show_3d_heatmap = true;
                action = FemAction::OpenHeatmapIn3D;
            }
        }
        if worker_busy {
            ui.colored_label(
                tk.accent_info,
                RichText::new(format!(
                    "Hintergrund-Berechnung laeuft: {}...",
                    worker_label.unwrap_or("FEM")
                ))
                .strong(),
            );
        }
    });
    ui.separator();

    if let Some(ref notice) = state.last_discarded_stale_job_notice {
        ui.colored_label(tk.accent_warning, RichText::new(notice).small());
    }

    let is_unified_green_pass = material_verified
        && state.freshness.is_current_verified()
        && state.fem_out.as_ref().is_some_and(|r| {
            r.status == FemStatus::Valid
                && r.overall_verdict == OverallEngineeringVerdict::Pass
                && r.safety_release_allowed
        });

    // Prominent Freshness & Stale-Safety Banner (merged into the single clean green PASS box
    // on valid PASS solves; strict separate RED/AMBER banners preserved for STALE/FAIL/NOT_VERIFIED!)
    let mut current_verified_hashes: Option<(&str, &str, &str)> = None;
    match &state.freshness {
        FemFreshnessStatus::Stale { detail_de, .. } => {
            Frame::NONE
                .fill(tk.error_bg)
                .stroke(Stroke::new(1.5_f32, tk.accent_primary))
                .corner_radius(CornerRadius::same(5))
                .inner_margin(Margin::symmetric(10, 8))
                .show(ui, |ui| {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new("STALE / VERALTET — NICHT FREIGABEFAEHIG")
                            .strong()
                            .size(13.5),
                    );
                    ui.label(
                        RichText::new(format!("Ursache: {detail_de}"))
                            .small()
                            .color(tk.text_primary),
                    );
                    ui.label(
                        RichText::new(
                            "3D-Spannungs-Overlay automatisch ausgeblendet. Bitte FEM fuer den aktuellen Zustand neu berechnen.",
                        )
                        .small()
                        .color(tk.accent_warning),
                    );
                });
            ui.add_space(4.0);
        }
        FemFreshnessStatus::CurrentVerified {
            model_revision_sha256,
            brep_solid_sha256,
            bc_and_mesh_config_sha256,
        } => {
            current_verified_hashes = Some((
                model_revision_sha256.as_str(),
                brep_solid_sha256.as_str(),
                bc_and_mesh_config_sha256.as_str(),
            ));
            if !is_unified_green_pass {
                let (ban_bg, ban_col, ban_title) = match state.fem_out.as_ref() {
                    Some(r)
                        if r.status == FemStatus::Valid
                            && r.overall_verdict == OverallEngineeringVerdict::NotVerified =>
                    {
                        (
                            tk.warning_bg,
                            tk.accent_warning,
                            "MODELLBINDUNG AKTUELL & VERIFIZIERT (Schema v3) - PHYSIKALISCHE EIGNUNG: NOT_VERIFIED (safety_release_allowed=false)",
                        )
                    }
                    _ => (
                        tk.error_bg,
                        tk.accent_primary,
                        "MODELLBINDUNG AKTUELL - PHYSIKALISCH UNGUELTIG / FAIL (safety_release_allowed=false)",
                    ),
                };
                Frame::NONE
                    .fill(ban_bg)
                    .stroke(Stroke::new(1.3_f32, ban_col))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        ui.colored_label(ban_col, RichText::new(ban_title).strong());
                        ui.label(
                            RichText::new(format!(
                                "Modell: {} | B-Rep: {} | BC/Netz: {}",
                                short_hash(model_revision_sha256),
                                short_hash(brep_solid_sha256),
                                short_hash(bc_and_mesh_config_sha256),
                            ))
                            .small()
                            .color(tk.text_primary),
                        );
                    });
                ui.add_space(4.0);
            }
        }
        FemFreshnessStatus::None => {}
    }

    if let Some(ref r) = state.fem_out {
        let is_current = state.freshness.is_current_verified();
        if r.status != FemStatus::Valid {
            Frame::NONE
                .fill(tk.error_bg)
                .stroke(Stroke::new(1.4_f32, tk.accent_primary))
                .corner_radius(CornerRadius::same(5))
                .inner_margin(Margin::symmetric(10, 6))
                .show(ui, |ui| {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(format!(
                            "FEM-ABBRUCH ({:?}): {}",
                            r.status,
                            sanitize_ui_text(&r.errors.join(" | "))
                        ))
                        .strong(),
                    );
                    if r.status == FemStatus::MeshingFailed {
                        if let Some(ref res_rep) = state.gmsh_resolution_report {
                            let src_str = res_rep.source.map(|s| s.as_str()).unwrap_or("None");
                            let path_str = res_rep
                                .resolved_path
                                .as_ref()
                                .map(|p| p.display().to_string())
                                .unwrap_or_else(|| "nicht gefunden".to_string());
                            let ver_str = res_rep.version_string.as_deref().unwrap_or("unbekannt");
                            ui.label(
                                RichText::new(format!(
                                    "Gmsh-Diagnose: Pfad={} | Quelle={src_str} | Version={} | bevorzugt verifiziert={}",
                                    sanitize_ui_text(&path_str),
                                    sanitize_ui_text(ver_str),
                                    sanitize_ui_text(&res_rep.preferred_verified_version),
                                ))
                                .small()
                                .color(tk.text_primary),
                            );
                            ui.colored_label(
                                tk.accent_warning,
                                RichText::new(format!(
                                    "Hinweis: {}",
                                    sanitize_ui_text(&res_rep.version_provenance_note)
                                ))
                                .small(),
                            );
                        }
                        ui.label(
                            RichText::new(
                                "Abhilfe: Auf 'Auto' oder 'Integriert: Konformes Tet10 (ohne Zusatzprogramm)' wechseln oder offizielles Gmsh 4.15.2 ueber GMSH_BIN / PATH bereitstellen (Bernstein-Tet10-Positivitaetspruefung bleibt strikt aktiv).",
                            )
                            .small()
                            .color(tk.text_primary),
                        );
                    }
                });
        } else {
            let unit = active_unit_system();
            let displayed_cfg = state.solved_cfg.as_ref().unwrap_or(&state.fem_cfg);
            let mass_kg = mass_grams / 1000.0;

            let pass_and_verified = r.overall_verdict == OverallEngineeringVerdict::Pass
                && is_current
                && r.safety_release_allowed
                && material_verified;

            let human_verdict_tag = if !material_verified {
                "NICHT VERIFIZIERT"
            } else {
                match r.overall_verdict {
                    OverallEngineeringVerdict::Pass if is_current && r.safety_release_allowed => {
                        "GEHT (PASS)"
                    }
                    OverallEngineeringVerdict::Fail | OverallEngineeringVerdict::ReleaseBlocked => {
                        "GEHT NICHT (FAIL)"
                    }
                    _ => "NICHT VERIFIZIERT",
                }
            };
            let human_verdict_header = format!(
                "{human_verdict_tag} — Max. Von-Mises: {} | Sicherheit: {:.2}x | Vernetzer: {}",
                unit.format_stress_mpa(r.max_von_mises_mpa),
                r.min_safety_factor,
                sanitize_ui_text(&r.mesher_used),
            );

            if pass_and_verified {
                // Single calm, non-contradictory green PASS verdict box (ZERO "KEIN physikalischer Eignungsnachweis"!)
                let tet10_certified = r
                    .integrity
                    .as_ref()
                    .and_then(|c| c.tet10_jacobian_cert.as_ref())
                    .is_some_and(|t| t.all_certified_positive());
                let pass_subline = if tet10_certified {
                    "Modellbindung (Schema v3) & physikalische Eignung bestanden — Solver konvergiert, Bernstein-Tet10 zertifiziert (0 invertiert)."
                } else {
                    "Modellbindung (Schema v3) & physikalische Eignung bestanden — Solver konvergiert."
                };
                Frame::NONE
                    .fill(tk.success_bg)
                    .stroke(Stroke::new(1.3_f32, tk.accent_success))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_success,
                            RichText::new(human_verdict_header).strong().size(14.0),
                        );
                        ui.label(RichText::new(pass_subline).small().color(tk.text_primary));
                        if let Some((m_sha, b_sha, bc_sha)) = current_verified_hashes {
                            ui.label(
                                RichText::new(format!(
                                    "AKTUELL & VERIFIZIERT | Modell: {} | B-Rep: {} | BC/Netz: {} | u_max/L_char={:.4} (Limit: {:.3})",
                                    short_hash(m_sha),
                                    short_hash(b_sha),
                                    short_hash(bc_sha),
                                    r.physical_validity.max_displacement_to_char_len_ratio,
                                    r.physical_validity.small_deformation_ratio_limit
                                ))
                                .small()
                                .color(tk.text_muted),
                            );
                        }
                    });
            } else {
                // Fail-closed RED/AMBER verdict box preserving strict numerical-vs-physical separation
                // whenever `safety_release_allowed == false` or `overall_verdict != Pass`!
                let (ov_bg, ov_col, ov_lbl) = if !material_verified {
                    (
                        tk.error_bg,
                        tk.accent_primary,
                        "STATIK-FEM GESAMT-VERDICT: NOT_VERIFIED (Werkstoff unbekannt | safety_release_allowed=false)",
                    )
                } else {
                    match r.overall_verdict {
                        OverallEngineeringVerdict::Fail => (
                            tk.error_bg,
                            tk.accent_primary,
                            "STATIK-FEM GESAMT-VERDICT: FAIL (safety_release_allowed=false)",
                        ),
                        OverallEngineeringVerdict::ReleaseBlocked => (
                            tk.error_bg,
                            tk.accent_primary,
                            "STATIK-FEM GESAMT-VERDICT: RELEASE_BLOCKED (safety_release_allowed=false)",
                        ),
                        _ => (
                            tk.warning_bg,
                            tk.accent_warning,
                            "STATIK-FEM GESAMT-VERDICT: NOT_VERIFIED (safety_release_allowed=false)",
                        ),
                    }
                };
                let (pv_col, pv_lbl) = match r.physical_validity.verdict {
                    FemPhysicalValidityVerdict::ValidSmallStrainWithinYield => (
                        tk.accent_warning,
                        "VALID_SMALL_STRAIN_WITHIN_YIELD",
                    ),
                    FemPhysicalValidityVerdict::FailYieldExceeded => (
                        tk.accent_primary,
                        "FEM_PHYSICAL_VALIDITY_FAILED / FAIL_YIELD_EXCEEDED (Streckgrenze ueberschritten, SF < 1.0)",
                    ),
                    FemPhysicalValidityVerdict::FailLargeDeformationInvalidatesLinearTheory => (
                        tk.accent_primary,
                        "FEM_PHYSICAL_VALIDITY_FAILED / FAIL_LARGE_DEFORMATION_INVALIDATES_LINEAR_THEORY (lineare Theorie ungueltig!)",
                    ),
                    FemPhysicalValidityVerdict::NotVerifiedCoarseOrUnconvergedMesh => (
                        tk.accent_warning,
                        "NOT_VERIFIED / NOT_VERIFIED_COARSE_OR_UNCONVERGED_MESH (grobes / unkonvergiertes Netz)",
                    ),
                    FemPhysicalValidityVerdict::NotVerifiedMissingAssumptions => (
                        tk.accent_warning,
                        "NOT_VERIFIED / NOT_VERIFIED_MISSING_ASSUMPTIONS",
                    ),
                    FemPhysicalValidityVerdict::NumericalFailure => (
                        tk.accent_primary,
                        "FEM_PHYSICAL_VALIDITY_FAILED / NUMERICAL_FAILURE",
                    ),
                };
                Frame::NONE
                    .fill(ov_bg)
                    .stroke(Stroke::new(1.3_f32, ov_col))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(10, 6))
                    .show(ui, |ui| {
                        ui.colored_label(
                            ov_col,
                            RichText::new(human_verdict_header).strong().size(14.0),
                        );
                        ui.colored_label(ov_col, RichText::new(ov_lbl).strong());
                        ui.colored_label(
                            if r.numerical_solve_converged {
                                tk.accent_info
                            } else {
                                tk.accent_primary
                            },
                            RichText::new(format!(
                                "Numerische Solver-Konvergenz (getrennt von Eignung): {} | safety_release_allowed={}",
                                if r.numerical_solve_converged {
                                    "KONVERGIERT (rein numerisch, KEIN physikalischer Eignungsnachweis)"
                                } else {
                                    "NICHT KONVERGIERT"
                                },
                                r.safety_release_allowed
                            ))
                            .small(),
                        );
                        ui.colored_label(
                            pv_col,
                            RichText::new(format!("Physikalische Eignung: {pv_lbl}"))
                                .small()
                                .strong(),
                        );
                        ui.label(
                            RichText::new(format!(
                                "Verformungsverhaeltnis: u_max/L_char={:.4} | u_max/min_span={:.4} (Kleinverformungs-Limit: {:.3})",
                                r.physical_validity.max_displacement_to_char_len_ratio,
                                r.physical_validity.max_displacement_to_min_span_ratio,
                                r.physical_validity.small_deformation_ratio_limit
                            ))
                            .small()
                            .color(tk.text_primary),
                        );
                        for reason in &r.physical_validity.reasons {
                            ui.colored_label(
                                if r.overall_verdict == OverallEngineeringVerdict::Fail {
                                    tk.accent_primary
                                } else {
                                    tk.accent_warning
                                },
                                RichText::new(format!("- {}", sanitize_ui_text(reason))).small(),
                            );
                        }
                    });
            }
            ui.add_space(4.0);

            egui::Grid::new("fem_res_grid_v3")
                .striped(true)
                .show(ui, |ui| {
                    ui.strong("Vernetzer:");
                    ui.label(&r.mesher_used);
                    ui.end_row();
                    ui.strong("Deklarierter Lastfall & Masse:");
                    ui.label(format!(
                        "Masse {:.4} kg (B-Rep) | Lager {:?} | Lastseite {:?} | F=[{:.0}, {:.0}, {:.0}] N | {:?} (Aufl. {})",
                        mass_kg,
                        displayed_cfg.fixed_side,
                        displayed_cfg.load_side,
                        displayed_cfg.force_n[0],
                        displayed_cfg.force_n[1],
                        displayed_cfg.force_n[2],
                        displayed_cfg.mesher,
                        displayed_cfg.grid_resolution
                    ));
                    ui.end_row();
                    ui.strong("Max. Von-Mises-Spannung:");
                    ui.label(format!(
                        "{} (Streckgrenze: {})",
                        unit.format_stress_mpa(r.max_von_mises_mpa),
                        unit.format_stress_mpa(r.yield_strength_mpa)
                    ));
                    ui.end_row();
                    ui.strong("Max. Verformung:");
                    ui.label(format!(
                        "{:.5} {}",
                        unit.display_from_mm(r.max_displacement_mm),
                        unit.length_suffix()
                    ));
                    ui.end_row();
                    ui.strong("Min. Sicherheitsfaktor:");
                    let col = if r.overall_verdict == OverallEngineeringVerdict::Fail
                        || r.min_safety_factor < 1.0
                    {
                        tk.accent_primary
                    } else if !is_current
                        || !r.safety_release_allowed
                        || r.overall_verdict != OverallEngineeringVerdict::Pass
                    {
                        tk.accent_warning
                    } else if r.min_safety_factor >= 2.0 {
                        tk.accent_success
                    } else {
                        tk.accent_primary
                    };
                    ui.colored_label(col, format!("{:.2}x", r.min_safety_factor));
                    ui.end_row();
                    ui.strong("Netz / Solver:");
                    ui.label(format!(
                        "{} Elemente, {} Knoten, {} DOFs, {} PCG-It. (Meshing {:.1} ms | Solve {:.1} ms | Gesamt {:.1} ms) | Fallback-V: {}",
                        r.num_elements,
                        r.num_nodes,
                        r.num_dofs,
                        r.cg_iterations,
                        r.meshing_ms,
                        r.solve_ms,
                        r.elapsed_ms,
                        r.fallback_vertex_count
                    ));
                    ui.end_row();
                    if let Some(ref cert) = r.integrity {
                        if let Some(ref t10) = cert.tet10_jacobian_cert {
                            ui.strong("Tet10 Bernstein-Zertifikat:");
                            let t10_col = if t10.all_certified_positive() {
                                if is_current {
                                    tk.accent_success
                                } else {
                                    tk.accent_warning
                                }
                            } else {
                                tk.accent_primary
                            };
                            ui.colored_label(
                                t10_col,
                                format!(
                                    "{}/{} positiv | {} invertiert | {} unentschieden | min_bernstein_lb={:.4e} (affin={}, unterteilt={})",
                                    t10.certified_positive_elements,
                                    t10.total_elements,
                                    t10.certified_inverted_elements,
                                    t10.inconclusive_elements,
                                    t10.min_bernstein_lb,
                                    t10.fast_affine_elements,
                                    t10.subdivided_elements
                                ),
                            );
                            ui.end_row();
                        }
                    }
                    ui.strong("Numerik (6-DOF Gleichgewicht):");
                    let num_ver = r.verify_numerical_invariants();
                    let eq_col = if num_ver.valid {
                        if is_current {
                            tk.accent_success
                        } else {
                            tk.accent_warning
                        }
                    } else {
                        tk.accent_primary
                    };
                    ui.colored_label(
                        eq_col,
                        format!(
                            "Reaktion ({}, {}, {}) | Kraft {:.2e} | Moment {:.2e}",
                            unit.format_force_n(r.reaction_force_n[0]),
                            unit.format_force_n(r.reaction_force_n[1]),
                            unit.format_force_n(r.reaction_force_n[2]),
                            r.equilibrium_error_rel,
                            r.moment_equilibrium_error_rel,
                        ),
                    );
                    ui.end_row();
                    ui.strong("Integritaet / Bindung (Saeule 1):");
                    let integ = r.verify_integrity_detailed();
                    if !is_current {
                        ui.colored_label(
                            tk.accent_primary,
                            format!(
                                "VERALTET / STALE (Schema v{} gehoert zu frueherer Modell-/Lastfall-Revision — NICHT aktuell)",
                                integ.schema_version
                            ),
                        );
                    } else {
                        let integ_col = if integ.valid && integ.document_bound {
                            tk.accent_success
                        } else if integ.valid {
                            tk.accent_warning
                        } else {
                            tk.accent_primary
                        };
                        ui.colored_label(
                            integ_col,
                            if integ.valid && integ.document_bound {
                                format!(
                                    "Schema v{} integer & Pre-Solve dokumentgebunden (aktuell)",
                                    integ.schema_version
                                )
                            } else if integ.valid {
                                format!(
                                    "Schema v{} integer (ohne Dokumentbindung / abweichender Werkstoff)",
                                    integ.schema_version
                                )
                            } else {
                                "FEHLGESCHLAGEN (ungueltiges oder veraltetes Zertifikat)".into()
                            },
                        );
                    }
                    ui.end_row();
                    if let Some(ref cert) = r.integrity {
                        ui.strong("Bindungs-Hashes (SHA-256):");
                        ui.label(
                            RichText::new(format!(
                                "Modell {} | B-Rep {} | BC/Netz {} | Zertifikat {}",
                                cert.model_revision_sha256
                                    .as_deref()
                                    .map(short_hash)
                                    .unwrap_or("-"),
                                short_hash(&cert.brep_solid_sha256),
                                short_hash(&cert.bc_provenance_sha256),
                                short_hash(&cert.certificate_sha256),
                            ))
                            .small()
                            .color(tk.text_muted),
                        );
                        ui.end_row();
                    }
                    ui.strong("Validierungsstufe (Saeule 3):");
                    ui.colored_label(
                        tk.accent_warning,
                        "ValidationLevel::NumericalSimulation — reine Software-FEM, NICHT physisch validiert (IndustrialRelease bleibt mit VALIDATION_LEVEL_TOO_LOW blockiert)",
                    );
                    ui.end_row();
                });
        }
        let suppress_gmsh_fallback_noise =
            is_unified_green_pass && r.mesher_used.contains("Built-in Native");
        for w in &r.warnings {
            if suppress_gmsh_fallback_noise
                && (w.contains("Externes Gmsh nicht installiert")
                    || w.contains("integrierter konformer Tet10-Vernetzer"))
            {
                continue;
            }
            let trimmed = w.trim_start_matches("Hinweis:").trim();
            ui.colored_label(tk.accent_warning, format!("Hinweis: {trimmed}"));
        }
    }

    if let Some(eg) = evidence_graph {
        ui.add_space(6.0);
        let fem_node = eg.nodes.get(hainbuch_core::evidence::NODE_STRUCTURAL_FEM);
        let fem_node_txt = match fem_node {
            Some(n) => format!(
                "NODE_STRUCTURAL_FEM: [{:?} / {:?} / {:?}]",
                n.verdict, n.status, n.validation
            ),
            None => "NODE_STRUCTURAL_FEM: nicht angehaengt".into(),
        };
        let policy_txt = match release_decision {
            Some(rd) => format!(
                " | Policy '{}': {} ({} Verstoess(e))",
                rd.policy_report.policy_name,
                if rd.release_allowed {
                    "KONFORM"
                } else {
                    "BLOCKIERT"
                },
                rd.policy_report.violations.len()
            ),
            None => String::new(),
        };
        let gate_col = if material_verified
            && eg.release_allowed
            && release_decision.is_none_or(|rd| rd.release_allowed)
            && state.freshness.is_current_verified()
            && state
                .fem_out
                .as_ref()
                .is_none_or(|r| r.safety_release_allowed)
        {
            tk.accent_success
        } else {
            tk.accent_primary
        };
        ui.colored_label(
            gate_col,
            RichText::new(format!(
                "Evidence Graph ({}): {fem_node_txt}{policy_txt}",
                short_hash(&eg.graph_certificate_sha256)
            ))
            .small()
            .strong(),
        );
        if let Some(rd) = release_decision {
            for v in rd.policy_report.violations.iter().filter(|v| {
                matches!(
                    v.code.as_str(),
                    "MATERIAL_UNASSIGNED_UNKNOWN"
                        | "FEM_PHYSICAL_VALIDITY_FAILED"
                        | "FEM_PHYSICAL_VALIDITY_NOT_VERIFIED"
                        | "MODAL_CONVERGENCE_UNVERIFIED"
                        | "MODAL_EIGEN_NOT_CONVERGED"
                )
            }) {
                ui.colored_label(
                    tk.accent_primary,
                    RichText::new(format!(
                        "  [{}] {}: {}",
                        v.code,
                        v.node_id,
                        sanitize_ui_text(&v.message_de)
                    ))
                    .small()
                    .strong(),
                );
            }
        }
    }

    if let Some(ref arep) = state.adaptive_conv {
        let (badge, col) = match arep.verdict {
            ConvergenceVerdict::Converged => {
                ("ADAPTIVE KONVERGENZ: KONVERGIERT", tk.accent_success)
            }
            ConvergenceVerdict::StressSingularityDetected => (
                "ADAPTIVE KONVERGENZ: SPANNUNGSSINGULARITAET ERKANNT",
                tk.accent_warning,
            ),
            ConvergenceVerdict::BudgetExhausted => {
                ("ADAPTIVE KONVERGENZ: BUDGET ERREICHT", tk.accent_warning)
            }
            ConvergenceVerdict::NotVerified => {
                ("ADAPTIVE KONVERGENZ: NOT_VERIFIED", tk.accent_warning)
            }
            ConvergenceVerdict::Cancelled => ("ADAPTIVE KONVERGENZ: ABGEBROCHEN", tk.text_muted),
            ConvergenceVerdict::Failed => ("ADAPTIVE KONVERGENZ: FEHLER", tk.accent_primary),
        };
        ui.add_space(4.0);
        ui.colored_label(col, RichText::new(badge).strong());
        ui.label(RichText::new(&arep.summary_de).small());
        if let Some(ref gci) = arep.discretization_estimate {
            ui.label(
                RichText::new(format!(
                    "Richardson/GCI: u_ext={:.4} mm (GCI={:.2}%, p={:.2}, {:?}) | E_ext={:.3} mJ (GCI={:.2}%, p={:.2}, {:?})",
                    gci.extrapolated_displacement_mm,
                    gci.gci_disp_fine_pct,
                    gci.observed_order_disp,
                    gci.disp_status,
                    gci.extrapolated_strain_energy_mj,
                    gci.gci_energy_fine_pct,
                    gci.observed_order_energy,
                    gci.energy_status
                ))
                .small()
                .color(tk.text_muted),
            );
            let res_txt = gci
                .richardson_residual_disp
                .map(|r| format!(" | Residuum={r:.2e}"))
                .unwrap_or_default();
            let asym_col = if gci.asymptotic_range_verified {
                tk.accent_success
            } else {
                tk.accent_warning
            };
            ui.colored_label(
                asym_col,
                RichText::new(format!(
                    "Asymptotik: {} | Verfeinerung r12={:.2}, r23={:.2} ({}){res_txt}",
                    if gci.asymptotic_range_verified {
                        "VERIFIZIERT"
                    } else {
                        "NICHT ASYMPTOTISCH"
                    },
                    gci.r12,
                    gci.r23,
                    gci.refinement_ratio_source
                ))
                .small(),
            );
        }
        for w in &arep.warnings {
            ui.colored_label(tk.accent_warning, RichText::new(w).small());
        }
    }

    if let Some(ref mres) = state.modal_out.clone() {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("Modalanalyse - Eigenfrequenzen (K * u = omega^2 * M * u)")
                .color(tk.accent_info),
        );
        let combined = evaluate_combined_modal_campbell_verdict(mres, campbell_report);
        let (comb_bg, comb_col, comb_lbl) = match combined.overall_verdict {
            OverallEngineeringVerdict::Pass
                if combined.overall_passed && combined.operational_release_allowed =>
            {
                (
                    tk.success_bg,
                    tk.accent_success,
                    "MODAL/CAMPBELL GESAMT-VERDICT: PASS (operational_release_allowed=true)",
                )
            }
            OverallEngineeringVerdict::Fail => (
                tk.error_bg,
                tk.accent_primary,
                "MODAL/CAMPBELL GESAMT-VERDICT: FAIL (operational_release_allowed=false)",
            ),
            OverallEngineeringVerdict::ReleaseBlocked => (
                tk.error_bg,
                tk.accent_primary,
                "MODAL/CAMPBELL GESAMT-VERDICT: RELEASE_BLOCKED (operational_release_allowed=false)",
            ),
            _ => (
                tk.warning_bg,
                tk.accent_warning,
                "MODAL/CAMPBELL GESAMT-VERDICT: NOT_VERIFIED (operational_release_allowed=false)",
            ),
        };
        Frame::NONE
            .fill(comb_bg)
            .stroke(Stroke::new(1.3_f32, comb_col))
            .corner_radius(CornerRadius::same(5))
            .inner_margin(Margin::symmetric(10, 6))
            .show(ui, |ui| {
                ui.colored_label(comb_col, RichText::new(comb_lbl).strong());
                let modal_kind_str = match mres.model_provenance.model_kind {
                    ModalModelKind::Continuum3DFea => "3DContinuumFea",
                };
                ui.label(
                    RichText::new(format!(
                        "Modal-Provenienz: {} ({:?}) | Lager: {} | not_equivalent_to_1d_campbell={} | release_bindable={}",
                        modal_kind_str,
                        mres.model_provenance.element_type,
                        sanitize_ui_text(&mres.model_provenance.boundary_condition),
                        mres.model_provenance.not_equivalent_to_1d_campbell,
                        mres.release_bindable
                    ))
                    .small()
                    .color(tk.text_primary),
                );
                let (conv_col, conv_lbl) = if !mres.numerical_eigen_converged {
                    (
                        tk.accent_primary,
                        "MODAL_EIGEN_NOT_CONVERGED (Eigenloeser nicht konvergiert, release_bindable=false)",
                    )
                } else {
                    match mres.convergence.status {
                        ModalConvergenceStatus::SingleMeshUnverified => (
                            tk.accent_warning,
                            "MODAL_CONVERGENCE_UNVERIFIED / SINGLE_MESH_UNVERIFIED (Netzkonvergenz NICHT verifiziert, release_bindable=false)",
                        ),
                        ModalConvergenceStatus::MultiMeshUnconverged => (
                            tk.accent_primary,
                            "MODAL_CONVERGENCE_UNVERIFIED / MULTI_MESH_UNCONVERGED (nicht konvergiert, release_bindable=false)",
                        ),
                        ModalConvergenceStatus::MultiMeshConvergedWithModeTracking => (
                            if mres.release_bindable && material_verified {
                                tk.accent_success
                            } else {
                                tk.accent_warning
                            },
                            "MULTI_MESH_CONVERGED_WITH_MODE_TRACKING",
                        ),
                    }
                };
                ui.colored_label(
                    conv_col,
                    RichText::new(format!(
                        "Modal-Konvergenz: {conv_lbl} | {}",
                        sanitize_ui_text(&mres.convergence.summary)
                    ))
                    .small()
                    .strong(),
                );
                if let Some(ref cprov) = combined.campbell_provenance {
                    ui.label(
                        RichText::new(format!(
                            "Campbell-Provenienz: {:?} | not_equivalent_to_3d_continuum_modal={} | campbell_operational_release_allowed={}",
                            cprov.model_kind,
                            cprov.not_equivalent_to_3d_continuum_modal,
                            combined.campbell_operational_release_allowed.unwrap_or(false)
                        ))
                        .small()
                        .color(tk.text_primary),
                    );
                }
                if let Some(ref disc) = combined.frequency_discrepancy {
                    ui.colored_label(
                        tk.accent_warning,
                        RichText::new(format!(
                            "FREQUENZ-DISKREPANZ (models_are_not_equivalent={}): 3D-Modal f1={:.2} Hz vs. 1D-Campbell f1={:.2} Hz (Faktor {:.2}x) | {}",
                            disc.models_are_not_equivalent,
                            disc.modal_3d_first_mode_hz,
                            disc.campbell_1d_static_mode1_hz,
                            disc.frequency_ratio_modal_over_campbell,
                            sanitize_ui_text(&disc.diagnostic_warning)
                        ))
                        .small()
                        .strong(),
                    );
                }
                for reason in &combined.blocking_reasons {
                    ui.colored_label(
                        if combined.overall_verdict == OverallEngineeringVerdict::Fail {
                            tk.accent_primary
                        } else {
                            tk.accent_warning
                        },
                        RichText::new(format!("- {}", sanitize_ui_text(reason))).small(),
                    );
                }
            });
        ui.add_space(4.0);

        if mres.status != FemStatus::Valid {
            ui.colored_label(
                tk.accent_primary,
                format!(
                    "Modalanalyse fehlgeschlagen ({:?}): {}",
                    mres.status,
                    mres.warnings.join(" | ")
                ),
            );
        } else {
            ui.label(
                RichText::new(format!(
                    "Vernetzer: {} | {} Elemente, {} Knoten ({:.1} ms) | Numerik-Eigenloeser konvergiert: {}",
                    mres.mesher_used,
                    mres.num_elements,
                    mres.num_nodes,
                    mres.elapsed_ms,
                    mres.numerical_eigen_converged
                ))
                .small(),
            );
            let mut pick_mode: Option<usize> = None;
            let freq_col = if combined.overall_verdict == OverallEngineeringVerdict::Fail {
                tk.accent_primary
            } else if mres.release_bindable && combined.overall_passed {
                tk.accent_success
            } else {
                tk.accent_warning
            };
            egui::Grid::new("fem_modal_grid_v42")
                .striped(true)
                .show(ui, |ui| {
                    ui.strong("Mode");
                    ui.strong("Eigenfrequenz");
                    ui.strong("Kreisfrequenz");
                    ui.strong("3D-Darstellung");
                    ui.end_row();
                    for (idx, m) in mres.modes.iter().enumerate() {
                        ui.label(format!("Mode {}", m.mode_index));
                        ui.colored_label(freq_col, format!("{:.2} Hz", m.frequency_hz));
                        ui.label(format!("{:.1} rad/s", m.omega_rad_s));
                        let active = state.show_modal_in_3d && state.selected_modal_mode == idx;
                        if ui.selectable_label(active, "3D-Amplitude zeigen").clicked() {
                            pick_mode = Some(idx);
                        }
                        ui.end_row();
                    }
                });
            if let Some(idx) = pick_mode {
                state.select_modal_mode_overlay(idx);
                action = FemAction::OpenHeatmapIn3D;
            }
            for w in &mres.warnings {
                let trimmed = w.trim_start_matches("Hinweis:").trim();
                ui.colored_label(tk.accent_warning, format!("Hinweis: {trimmed}"));
            }
        }
    }

    if let Some(ref c) = state.fem_conv {
        ui.add_space(8.0);
        ui.strong(format!(
            "Netzkonvergenz (>=3 Stufen): dSpannung={:.1}% ({}), dVerformung={:.1}% ({}) -> {}",
            c.stress_delta_pct,
            if c.stress_converged { "OK" } else { "OFFEN" },
            c.displacement_delta_pct,
            if c.displacement_converged {
                "OK"
            } else {
                "OFFEN"
            },
            if c.mesh_converged {
                "KONVERGIERT"
            } else {
                "NICHT KONVERGIERT"
            }
        ));
        for (res, st, err) in &c.failed_levels {
            ui.colored_label(
                tk.accent_primary,
                format!("Stufe {res} fehlgeschlagen ({st:?}): {err}"),
            );
        }
        egui::Grid::new("fem_conv_grid_v3")
            .striped(true)
            .show(ui, |ui| {
                ui.strong("Gitter");
                ui.strong("Elemente");
                ui.strong("DOFs");
                ui.strong("Max. Spannung");
                ui.strong("Max. Verformung");
                ui.strong("Sicherheit");
                ui.end_row();
                let unit = active_unit_system();
                for l in &c.levels {
                    ui.label(format!("{}", l.grid_resolution));
                    ui.label(format!("{}", l.num_elements));
                    ui.label(format!("{}", l.num_dofs));
                    ui.label(unit.format_stress_mpa(l.max_von_mises_mpa));
                    ui.label(format!(
                        "{:.5} {}",
                        unit.display_from_mm(l.max_displacement_mm),
                        unit.length_suffix()
                    ));
                    ui.label(format!("{:.2}x", l.min_safety_factor));
                    ui.end_row();
                }
            });
    }

    // 3D Thermal Result Card
    if let Some(ref res) = state.thermal_out {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("3D-Waermeleitung (Stationaer, Direct Sparse LDL^T)")
                .color(tk.accent_info),
        );
        match res {
            Err(e) => {
                ui.colored_label(tk.accent_primary, format!("Thermik-Fehler: {e}"));
            }
            Ok(t) => {
                egui::Grid::new("fem_thermal_grid_v81")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("Temperaturbereich:");
                        ui.label(format!("{:.2} C .. {:.2} C", t.min_temp_c, t.max_temp_c));
                        ui.end_row();
                        ui.strong("Max. Waermestromdichte:");
                        ui.label(format!("{:.1} W/m2", t.max_heat_flux_w_m2));
                        ui.end_row();
                        ui.strong("DOFs / Residuum:");
                        ui.label(format!(
                            "{} DOFs | rel. {:.2e}",
                            t.dof_count, t.relative_residual
                        ));
                        ui.end_row();
                    });
            }
        }
    }

    // Coupled 3D Thermo-Mechanical Result Card
    if let Some(ref res) = state.thermomech_out {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("Gekoppelte 3D-Thermo-Mechanik (T -> eps_th -> Spannung)")
                .color(tk.accent_info),
        );
        match res {
            Err(e) => {
                ui.colored_label(tk.accent_primary, format!("Thermo-Mechanik-Fehler: {e}"));
            }
            Ok(tm) => {
                let unit = active_unit_system();
                egui::Grid::new("fem_tm_grid_v81")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("Temperaturfeld:");
                        ui.label(format!(
                            "{:.1} .. {:.1} C (T_ref = {:.1} C, alpha = {:.2e} 1/K)",
                            tm.thermal.min_temp_c,
                            tm.thermal.max_temp_c,
                            tm.ref_temp_c,
                            tm.alpha_per_k
                        ));
                        ui.end_row();
                        ui.strong("Max. Waermedehnung / Verformung:");
                        ui.label(format!(
                            "{:.5} {}",
                            unit.display_from_mm(tm.max_displacement_mm),
                            unit.length_suffix()
                        ));
                        ui.end_row();
                        ui.strong("Max. Thermische Von-Mises-Spannung:");
                        ui.label(unit.format_stress_mpa(tm.max_von_mises_mpa));
                        ui.end_row();
                        ui.strong("Min. Sicherheitsfaktor:");
                        let col = if tm.min_safety_factor >= 2.0 {
                            tk.accent_success
                        } else {
                            tk.accent_primary
                        };
                        ui.colored_label(col, format!("{:.2}x", tm.min_safety_factor));
                        ui.end_row();
                    });
            }
        }
    }

    // Nonlinear J2 Elastoplasticity Result Card + Interactive Load-Displacement Curve
    if let Some(ref res) = state.elastoplastic_out {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("Nichtlineare J2-Elastoplastizitaet (Simo-Hughes Newton-Raphson)")
                .color(tk.accent_primary),
        );
        match res {
            Err(e) => {
                ui.colored_label(tk.accent_primary, format!("Elastoplastizitaet-Fehler: {e}"));
            }
            Ok(ep) => {
                egui::Grid::new("fem_ep_grid_v81")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("Konvergenz / NR-Iterationen:");
                        let col = if ep.converged {
                            tk.accent_success
                        } else {
                            tk.accent_warning
                        };
                        ui.colored_label(
                            col,
                            format!(
                                "{} ({} Iterationen, {} DOFs)",
                                if ep.converged {
                                    "KONVERGIERT"
                                } else {
                                    "TEILWEISE"
                                },
                                ep.total_newton_iterations,
                                ep.dof_count
                            ),
                        );
                        ui.end_row();
                        ui.strong("Max. Von-Mises / Verformung:");
                        let unit = active_unit_system();
                        ui.label(format!(
                            "{} | u_max = {:.5} {}",
                            unit.format_stress_mpa(ep.max_von_mises_mpa),
                            unit.display_from_mm(ep.max_displacement_mm),
                            unit.length_suffix()
                        ));
                        ui.end_row();
                        ui.strong("Plastische Dehnung (eps_p,eq):");
                        ui.label(format!(
                            "{:.5} ({:.3}%) | {}/{} Elemente plastifiziert",
                            ep.max_equiv_plastic_strain,
                            ep.max_equiv_plastic_strain * 100.0,
                            ep.yielded_element_count,
                            ep.total_element_count
                        ));
                        ui.end_row();
                    });

                // Interactive Kraft-Verschiebungs-Diagramm (Load-Displacement Curve)
                if ep.load_disp_curve.len() >= 2 {
                    ui.add_space(4.0);
                    ui.label(
                        RichText::new(format!(
                            "Last-Verschiebungs-Kurve (Lambda vs. u_max [{}]):",
                            active_unit_system().length_suffix()
                        ))
                        .small()
                        .strong(),
                    );
                    let plot_size = egui::vec2(320.0, 120.0);
                    let (rect, _) = ui.allocate_exact_size(plot_size, egui::Sense::hover());
                    let painter = ui.painter_at(rect);
                    painter.rect_filled(rect, 3.0, tk.surface_bg);
                    painter.rect_stroke(
                        rect,
                        3.0,
                        egui::Stroke::new(1.0_f32, tk.border),
                        egui::StrokeKind::Inside,
                    );
                    let inner = rect.shrink2(egui::vec2(18.0, 14.0));
                    let max_u = ep
                        .load_disp_curve
                        .iter()
                        .map(|(_, u)| *u)
                        .fold(1e-9_f64, f64::max);
                    let mut pts = Vec::with_capacity(ep.load_disp_curve.len() + 1);
                    pts.push(egui::pos2(inner.left(), inner.bottom()));
                    for &(lam, u) in &ep.load_disp_curve {
                        let px =
                            inner.left() + ((u / max_u) as f32).clamp(0.0, 1.0) * inner.width();
                        let py = inner.bottom() - (lam as f32).clamp(0.0, 1.0) * inner.height();
                        pts.push(egui::pos2(px, py));
                    }
                    for win in pts.windows(2) {
                        painter.line_segment(
                            [win[0], win[1]],
                            egui::Stroke::new(2.0_f32, tk.accent_primary),
                        );
                    }
                    for &p in &pts[1..] {
                        painter.circle_filled(p, 3.0, tk.accent_info);
                    }
                }
            }
        }
    }

    // Geometrically Nonlinear (NLGEOM) Result Card
    if let Some(ref res) = state.nlgeom_out {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("NLGEOM Grosse Verformung (Total-Lagrangian Green-Lagrange)")
                .color(tk.accent_info),
        );
        match res {
            Err(e) => {
                ui.colored_label(tk.accent_primary, format!("NLGEOM-Fehler: {e}"));
            }
            Ok(nl) => {
                let unit = active_unit_system();
                let col = if nl.converged {
                    tk.accent_success
                } else {
                    tk.accent_warning
                };
                ui.colored_label(
                    col,
                    format!(
                        "Konvergiert: {} ({} Newton-It.) | u_NL = {:.4} {} vs. u_lin = {:.4} {} | Versteifungsfaktor = {:.3}x | s_Cauchy = {} ({} DOFs)",
                        if nl.converged { "JA" } else { "TEILWEISE" },
                        nl.total_newton_iterations,
                        unit.display_from_mm(nl.max_displacement_mm),
                        unit.length_suffix(),
                        unit.display_from_mm(nl.linear_max_displacement_mm),
                        unit.length_suffix(),
                        nl.geometric_stiffening_ratio,
                        unit.format_stress_mpa(nl.max_cauchy_von_mises_mpa),
                        nl.dof_count
                    ),
                );
            }
        }
    }

    // Linear Eigenvalue Buckling Result Card
    if let Some(ref res) = state.buckling_out {
        ui.add_space(8.0);
        ui.separator();
        ui.strong(
            RichText::new("Lineares Eigenwert-Beulen (K * phi = -lambda * K_G * phi)")
                .color(tk.accent_info),
        );
        match res {
            Err(e) => {
                ui.colored_label(tk.accent_primary, format!("Beulanalyse-Fehler: {e}"));
            }
            Ok(b) => {
                let unit = active_unit_system();
                let col = if b.buckling_safe {
                    tk.accent_success
                } else {
                    tk.accent_primary
                };
                ui.colored_label(
                    col,
                    RichText::new(format!(
                        "Kritischer Lastfaktor lambda_cr = {:.3} -> {} (Vorbeul-u = {:.5} {}, {} DOFs)",
                        b.critical_load_factor,
                        if b.buckling_safe { "BEULSICHER (> 1.0)" } else { "BEULGEFAHR (<= 1.0)" },
                        unit.display_from_mm(b.pre_buckling_max_disp_mm),
                        unit.length_suffix(),
                        b.dof_count
                    ))
                    .strong(),
                );
                egui::Grid::new("fem_buckling_grid_v81")
                    .striped(true)
                    .show(ui, |ui| {
                        ui.strong("Beulmode");
                        ui.strong("Lastfaktor lambda");
                        ui.end_row();
                        for (i, m) in b.modes.iter().enumerate() {
                            ui.label(format!("Mode {}", i + 1));
                            ui.label(format!("{:.4}", m.load_factor));
                            ui.end_row();
                        }
                    });
            }
        }
    }

    ui.add_space(10.0);
    ui.separator();
    Frame::NONE
        .fill(tk.surface_bg)
        .stroke(Stroke::new(1.0_f32, tk.border))
        .corner_radius(CornerRadius::same(5))
        .inner_margin(Margin::symmetric(10, 6))
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(
                    RichText::new("Fuer 360-Grad Angst-Toleranzen & CalculiX ccx:")
                        .small()
                        .color(tk.text_muted),
                );
                if ui
                    .button(
                        RichText::new("CalculiX-Lab oeffnen ->")
                            .strong()
                            .color(tk.accent_primary),
                    )
                    .clicked()
                {
                    action = FemAction::OpenCalculixLab;
                }
            });
        });
    action
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fem_workspace_headless_smoke_is_decluttered() {
        let doc = PartDocument::sample_hainbuch_flange();
        let mut state = FemWorkspaceState::default();
        let mesh = RenderMesh::default();
        let sel = SelectionEngine::default();
        let ctx = egui::Context::default();
        let tnp = TnpRegistry::default();
        let mut toast = String::new();
        let _ = ctx.run(egui::RawInput::default(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let act = ui_fem(
                    &mut state, ui, &doc, true, 0.0, &mesh, 0, &tnp, None, None, None, None, &sel,
                    false, None, 0.0, &mut toast,
                );
                assert_eq!(act, FemAction::None);
            });
        });
    }

    #[test]
    fn c19c8_desktop_fem_builtin_tet10_ready_and_solves_without_gmsh() {
        use hainbuch_core::fem::{
            capture_fem_model_binding_from_parts, run_fem_analysis_for_document_without_gmsh,
        };
        use hainbuch_core::job::JobContext;
        use hainbuch_core::{BasePlane, FeatureKind, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        fn collect_texts_and_colors(out: &egui::FullOutput) -> Vec<(String, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Color32)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let col = ts
                            .galley
                            .job
                            .sections
                            .first()
                            .map(|s| s.format.color)
                            .unwrap_or(ts.fallback_color);
                        acc.push((ts.galley.text().to_string(), col));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        // Build real 200x20x20 mm 42CrMo4 cantilever beam (fast, analytical, watertight B-Rep)
        let mut doc = PartDocument::empty("C19C8_DesktopFemBeam");
        doc.material = MaterialKind::AlloySteel42CrMo4;
        let mut sk = Sketch2D::new();
        sk.add_rectangle(100.0, 0.0, 200.0, 20.0, false);
        let sk_id = doc.push_feature(
            "BeamSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "BeamExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out_part = doc.rebuild(0.25);
        let solid = out_part.solid.as_ref().expect("beam solid");
        let binding = capture_fem_model_binding_from_parts(
            &doc,
            out_part.geometry_stale,
            &out_part.blocked_feature_ids,
            solid,
            &out_part.mesh,
            &out_part.mass_props,
            &out_part.tnp_registry,
        )
        .expect("fem model binding");

        let mut state = FemWorkspaceState::default();
        // Force deterministic NotFound without touching process-global PATH/GMSH_BIN!
        state.set_test_gmsh_probe_override(Some((
            PathBuf::from("/nonexistent/hainbuch_c19c8_gmsh_absent"),
            Duration::from_secs(1),
        )));
        let rep = state
            .wait_gmsh_probe_settled(Duration::from_secs(5))
            .expect("settled probe report");
        assert!(
            matches!(rep.status, SolverProbeStatus::NotFound),
            "Expected SolverProbeStatus::NotFound, got {:?}",
            rep.status
        );

        let sel = SelectionEngine::default();
        let ctx = egui::Context::default();
        let raw = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::Vec2::new(1280.0, 1200.0),
            )),
            ..Default::default()
        };
        let mut toast = String::new();

        // 1. Both AutoConformalTet4 & NativeConformalTet10 show calm GREEN built-in readiness
        //    WITHOUT any scary red "Gmsh nicht gefunden" blocker!
        for mesher in [
            FemMesherKind::AutoConformalTet4,
            FemMesherKind::NativeConformalTet10,
        ] {
            state.fem_cfg.mesher = mesher;
            let frame_out = ctx.run(raw.clone(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = ui_fem(
                        &mut state,
                        ui,
                        &doc,
                        true,
                        out_part.mass_grams,
                        &out_part.mesh,
                        1,
                        &out_part.tnp_registry,
                        Some(&binding),
                        None,
                        None,
                        None,
                        &sel,
                        false,
                        None,
                        0.0,
                        &mut toast,
                    );
                });
            });
            let items = collect_texts_and_colors(&frame_out);
            assert!(
                items.iter().any(|(t, c)| {
                    t.contains(
                        "Vernetzer bereit: Integrierter Tet10-Vernetzer aktiv (kein Zusatzprogramm noetig)",
                    ) && *c == CAD_GREEN
                }),
                "{mesher:?} must show calm GREEN built-in Tet10 readiness badge without Gmsh: {items:?}"
            );
            assert!(
                !items
                    .iter()
                    .any(|(t, c)| t.contains("Gmsh nicht gefunden") && *c == HAINBUCH_RED),
                "{mesher:?} must NEVER display a scary red 'Gmsh nicht gefunden' blocker: {items:?}"
            );
        }

        // 2. Explicit Gmsh mode WITHOUT Gmsh keeps strict RED diagnostic!
        state.fem_cfg.mesher = FemMesherKind::ConformalTet10Gmsh;
        let frame_gmsh_req = ctx.run(raw.clone(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = ui_fem(
                    &mut state,
                    ui,
                    &doc,
                    true,
                    out_part.mass_grams,
                    &out_part.mesh,
                    1,
                    &out_part.tnp_registry,
                    Some(&binding),
                    None,
                    None,
                    None,
                    &sel,
                    false,
                    None,
                    0.0,
                    &mut toast,
                );
            });
        });
        let gmsh_req_items = collect_texts_and_colors(&frame_gmsh_req);
        assert!(
            gmsh_req_items
                .iter()
                .any(|(t, c)| t.contains("Gmsh nicht gefunden") && *c == HAINBUCH_RED),
            "Explicit ConformalTet10Gmsh without Gmsh must show RED diagnostic: {gmsh_req_items:?}"
        );

        // 3. Solve real part WITHOUT Gmsh via NativeConformalTet10 -> FemStatus::Valid + GEHT (PASS)!
        let cfg = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -500.0, 0.0],
            material: doc.material,
            mesher: FemMesherKind::NativeConformalTet10,
            ..FemConfig::default()
        };
        state.fem_cfg = cfg.clone();
        let res =
            run_fem_analysis_for_document_without_gmsh(&doc, &out_part, &cfg, &JobContext::new())
                .expect("native tet10 solve without gmsh");
        assert_eq!(res.status, FemStatus::Valid, "errors: {:?}", res.errors);
        assert!(res.mesher_used.contains("Tet10"));
        assert_eq!(res.overall_verdict, OverallEngineeringVerdict::Pass);
        assert!(res.safety_release_allowed);

        let identity = FemWorkspaceIdentity::compute(
            &doc,
            &binding,
            &cfg,
            &out_part.mesh,
            &out_part.tnp_registry,
        )
        .expect("identity");
        state.apply_verified_result(res, identity, cfg);
        let frame_pass = ctx.run(raw.clone(), |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = ui_fem(
                    &mut state,
                    ui,
                    &doc,
                    true,
                    out_part.mass_grams,
                    &out_part.mesh,
                    1,
                    &out_part.tnp_registry,
                    Some(&binding),
                    None,
                    None,
                    None,
                    &sel,
                    false,
                    None,
                    0.0,
                    &mut toast,
                );
            });
        });
        let pass_items = collect_texts_and_colors(&frame_pass);
        assert!(
            pass_items.iter().any(|(t, c)| {
                t.contains("GEHT (PASS)")
                    && t.contains("Max. Von-Mises:")
                    && t.contains("Sicherheit:")
                    && t.contains("Tet10")
                    && *c == CAD_GREEN
            }),
            "PASS result banner must show unmistakable GREEN 'GEHT (PASS)' with stress/SF/mesher: {pass_items:?}"
        );

        // 4. Negative physics check: overloaded force -> GEHT NICHT (FAIL) in RED!
        let cfg_fail = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -50_000.0, 0.0],
            material: doc.material,
            mesher: FemMesherKind::NativeConformalTet10,
            ..FemConfig::default()
        };
        state.fem_cfg = cfg_fail.clone();
        let res_fail = run_fem_analysis_for_document_without_gmsh(
            &doc,
            &out_part,
            &cfg_fail,
            &JobContext::new(),
        )
        .expect("overloaded native tet10 solve");
        assert_eq!(res_fail.status, FemStatus::Valid);
        assert_eq!(res_fail.overall_verdict, OverallEngineeringVerdict::Fail);
        let id_fail = FemWorkspaceIdentity::compute(
            &doc,
            &binding,
            &cfg_fail,
            &out_part.mesh,
            &out_part.tnp_registry,
        )
        .expect("fail identity");
        state.apply_verified_result(res_fail, id_fail, cfg_fail);
        let frame_fail = ctx.run(raw, |ctx| {
            egui::CentralPanel::default().show(ctx, |ui| {
                let _ = ui_fem(
                    &mut state,
                    ui,
                    &doc,
                    true,
                    out_part.mass_grams,
                    &out_part.mesh,
                    1,
                    &out_part.tnp_registry,
                    Some(&binding),
                    None,
                    None,
                    None,
                    &sel,
                    false,
                    None,
                    0.0,
                    &mut toast,
                );
            });
        });
        let fail_items = collect_texts_and_colors(&frame_fail);
        assert!(
            fail_items
                .iter()
                .any(|(t, c)| t.contains("GEHT NICHT (FAIL)") && *c == HAINBUCH_RED),
            "Overloaded FAIL result banner must show unmistakable RED 'GEHT NICHT (FAIL)': {fail_items:?}"
        );
    }

    #[test]
    fn c19c9_bug6_fem_pass_without_gmsh_has_zero_contradictory_text_and_dark_theme_ok() {
        use crate::ui::theme::{apply_hainbuch_theme_mode, ThemeMode, ThemeTokens};
        use hainbuch_core::fem::{
            capture_fem_model_binding_from_parts, run_fem_analysis_for_document_without_gmsh,
        };
        use hainbuch_core::job::JobContext;
        use hainbuch_core::{BasePlane, FeatureKind, PlaneRef};
        use hainbuch_sketch::Sketch2D;

        fn collect_texts_and_colors(out: &egui::FullOutput) -> Vec<(String, Color32)> {
            fn walk(shape: &egui::Shape, acc: &mut Vec<(String, Color32)>) {
                match shape {
                    egui::Shape::Text(ts) => {
                        let col = ts
                            .galley
                            .job
                            .sections
                            .first()
                            .map(|s| s.format.color)
                            .unwrap_or(ts.fallback_color);
                        acc.push((ts.galley.text().to_string(), col));
                    }
                    egui::Shape::Vec(list) => {
                        for s in list {
                            walk(s, acc);
                        }
                    }
                    _ => {}
                }
            }
            let mut acc = Vec::new();
            for clipped in &out.shapes {
                walk(&clipped.shape, &mut acc);
            }
            acc
        }

        let mut doc = PartDocument::empty("C19C9_Bug6_FemBeam");
        doc.material = MaterialKind::AlloySteel42CrMo4;
        let mut sk = Sketch2D::new();
        sk.add_rectangle(100.0, 0.0, 200.0, 20.0, false);
        let sk_id = doc.push_feature(
            "BeamSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "BeamExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 20.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out_part = doc.rebuild(0.25);
        let solid = out_part.solid.as_ref().expect("beam solid");
        let binding = capture_fem_model_binding_from_parts(
            &doc,
            out_part.geometry_stale,
            &out_part.blocked_feature_ids,
            solid,
            &out_part.mesh,
            &out_part.mass_props,
            &out_part.tnp_registry,
        )
        .expect("fem binding");

        let cfg = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -500.0, 0.0],
            material: doc.material,
            mesher: FemMesherKind::NativeConformalTet10,
            ..FemConfig::default()
        };
        let mut res =
            run_fem_analysis_for_document_without_gmsh(&doc, &out_part, &cfg, &JobContext::new())
                .expect("native tet10 pass solve");
        assert_eq!(res.status, FemStatus::Valid);
        assert_eq!(res.overall_verdict, OverallEngineeringVerdict::Pass);
        assert!(res.safety_release_allowed);
        // Simulate AutoConformalTet4 fallback notice to verify PASS UI suppresses redundant amber Gmsh noise
        res.warnings.push(
            "Hinweis: Externes Gmsh nicht installiert — integrierter konformer Tet10-Vernetzer (ohne Zusatzprogramm) verwendet."
                .into(),
        );

        let identity = FemWorkspaceIdentity::compute(
            &doc,
            &binding,
            &cfg,
            &out_part.mesh,
            &out_part.tnp_registry,
        )
        .expect("identity");

        let mut state = FemWorkspaceState {
            fem_cfg: cfg.clone(),
            ..FemWorkspaceState::default()
        };
        state.set_test_gmsh_probe_override(Some((
            PathBuf::from("/nonexistent/hainbuch_c19c9_gmsh_absent"),
            Duration::from_secs(1),
        )));
        let rep = state
            .wait_gmsh_probe_settled(Duration::from_secs(5))
            .expect("probe settled");
        assert!(matches!(rep.status, SolverProbeStatus::NotFound));
        state.apply_verified_result(res, identity, cfg);

        let sel = SelectionEngine::default();
        let raw = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::Vec2::new(1280.0, 1200.0),
            )),
            ..Default::default()
        };

        for mode in [ThemeMode::Light, ThemeMode::Dark] {
            let ctx = egui::Context::default();
            apply_hainbuch_theme_mode(&ctx, mode);
            let tk = ThemeTokens::for_mode(mode);
            let mut toast = String::new();
            let frame = ctx.run(raw.clone(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let _ = ui_fem(
                        &mut state,
                        ui,
                        &doc,
                        true,
                        out_part.mass_grams,
                        &out_part.mesh,
                        1,
                        &out_part.tnp_registry,
                        Some(&binding),
                        None,
                        None,
                        None,
                        &sel,
                        false,
                        None,
                        0.0,
                        &mut toast,
                    );
                });
            });
            let items = collect_texts_and_colors(&frame);
            assert!(
                items.iter().any(|(t, c)| {
                    t.contains(
                        "Vernetzer bereit: Integrierter Tet10-Vernetzer aktiv (kein Zusatzprogramm noetig)",
                    ) && *c == tk.accent_success
                }),
                "{mode:?}: expected single calm green readiness bar: {items:?}"
            );
            assert!(
                items.iter().any(|(t, c)| {
                    t.contains("GEHT (PASS)")
                        && t.contains("Max. Von-Mises:")
                        && t.contains("Sicherheit:")
                        && *c == tk.accent_success
                }),
                "{mode:?}: expected green GEHT (PASS) header: {items:?}"
            );
            assert!(
                items.iter().any(|(t, _)| {
                    t.contains("Modellbindung (Schema v3) & physikalische Eignung bestanden")
                }),
                "{mode:?}: expected non-contradictory PASS subline: {items:?}"
            );
            assert!(
                !items
                    .iter()
                    .any(|(t, _)| t.contains("KEIN physikalischer Eignungsnachweis")),
                "{mode:?}: PASS result MUST NEVER paint contradictory 'KEIN physikalischer Eignungsnachweis': {items:?}"
            );
            assert!(
                !items
                    .iter()
                    .any(|(t, _)| t.contains("Gmsh: Nicht installiert")
                        || t.contains("Gmsh nicht gefunden")
                        || t.contains("Externes Gmsh nicht installiert")),
                "{mode:?}: PASS without Gmsh MUST NOT paint conflicting Gmsh-missing banner/warning outside collapsed header: {items:?}"
            );
            assert!(
                items
                    .iter()
                    .any(|(t, _)| t.contains("Erweitert: Externes Gmsh (optional)")),
                "{mode:?}: optional external Gmsh details must sit inside collapsed header: {items:?}"
            );
            if mode == ThemeMode::Dark {
                let bad_navy: Vec<&str> = items
                    .iter()
                    .filter(|(_, c)| *c == CAD_NAVY)
                    .map(|(t, _)| t.as_str())
                    .collect();
                assert!(
                    bad_navy.is_empty(),
                    "Dark mode ui_fem MUST render 0 CAD_NAVY texts, found: {bad_navy:?}"
                );
            }
        }
    }
}
