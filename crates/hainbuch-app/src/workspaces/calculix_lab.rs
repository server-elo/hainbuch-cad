//! Separated Engineering Studio Lab: CalculiX & 360-Grad Toleranz (`CenterMode::CalculixLab`).
//!
//! Calm, single-focus sub-tabs (only ONE tool visible at a time):
//! 1. 360-Grad Angst-Toleranzen (Auto-Defeaturing + 360-deg Elastic vs. Rigid Scan + Traffic-Light Ranking)
//! 2. CalculiX (`ccx`) Export & Live-Solver (Single-Part & Multi-Body Surface-to-Surface Contact `.inp`,
//!    strict `validate_calculix_inp` check, and real `.frd` results scorecard when `ccx` is installed).

use crate::ui::theme::{active_theme_tokens, ThemeMode, CAD_GREEN, CAD_MUTED};
use crate::ui::CenterMode;
use crate::workspaces::{
    draw_studio_header, draw_subtab_pill, sanitize_ui_text, studio_card, LabTempDir,
    StudioNavAction,
};
use egui::{Color32, CornerRadius, Frame, Margin, RichText, Stroke};
use hainbuch_core::assembly::{AssemblyBuildOutput, AssemblyDocument};
use hainbuch_core::clamping::{
    analyze_clamping_system, ClampingAnalysisReport, ClampingSystemConfig, ClampingVerdict,
};
use hainbuch_core::eval::RebuildOutput;
#[cfg(test)]
use hainbuch_core::tolerance_scan::probe_calculix_binary_at;
use hainbuch_core::tolerance_scan::{
    compute_tolerance_scan_identity_assembly, compute_tolerance_scan_identity_part,
    default_chuck_tolerance_specs, defeature_for_simulation, detect_calculix_solver_verified,
    export_assembly_calculix_inp, export_calculix_inp, infer_scan_params_from_assembly,
    infer_scan_params_from_part, is_scan_fresh_for_identity, probe_calculix_binary_verified_at,
    probe_calculix_solver, refresh_calculix_probe, refresh_calculix_solver_verified,
    run_assembly_tolerance_scan_bound, run_calculix_solver, run_part_tolerance_scan,
    run_tolerance_scan_with_context, validate_calculix_inp, CalculixExecutionProbeReport,
    CalculixExportConfig, CalculixExportReport, CalculixProbeTier, CalculixSolveResult,
    DefeatureConfig, DefeatureReport, ScanLoadCase, SolverProbeReport, SolverProbeStatus,
    ToleranceParameterSpec, ToleranceScanIdentity, ToleranceScanReport, ToleranceSpecProvenance,
    ToleranceTargetBindingReport, ToleranceTargetValidationStatus, TrafficLight,
};
use hainbuch_core::verify::OverallEngineeringVerdict;
use hainbuch_core::{MaterialKind, PartDocument};
use hainbuch_kernel::BrepSolid;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Condvar, Mutex};
use std::time::{Duration, UNIX_EPOCH};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CalculixSubTab {
    #[default]
    ToleranceScan360,
    CalculixSolver,
    ClampingForceCurve,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CalculixExportMode {
    #[default]
    SinglePart,
    MultiBodyAssembly,
}

/// Live freshness state of the 360-degree tolerance scan report relative to the active document,
/// B-Rep geometry, tolerance specs, load case, configuration, sample count, and Halton seed.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum ToleranceScanFreshness {
    #[default]
    None,
    Current {
        identity_sha256: String,
        all_tolerances_bound: bool,
        release_grade_verified: bool,
    },
    Stale {
        reasons_de: Vec<String>,
    },
}

impl ToleranceScanFreshness {
    pub fn is_current(&self) -> bool {
        matches!(self, Self::Current { .. })
    }

    #[cfg(test)]
    pub fn is_stale(&self) -> bool {
        matches!(self, Self::Stale { .. })
    }

    pub fn stale_reasons(&self) -> &[String] {
        match self {
            Self::Stale { reasons_de } => reasons_de.as_slice(),
            _ => &[],
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
struct CcxEnvSnapshot {
    env_override: Option<String>,
    path_env: Option<String>,
    probed_path_stat: Option<(PathBuf, u64, u128, u32)>,
}

#[derive(Debug, Default)]
struct AsyncCcxProbeSlot {
    generation: u64,
    in_flight: bool,
    verifying_minimal: bool,
    latest_report: Option<SolverProbeReport>,
    latest_exec_report: Option<CalculixExecutionProbeReport>,
    latest_env: Option<CcxEnvSnapshot>,
}

fn lock_ccx_slot(mutex: &Mutex<AsyncCcxProbeSlot>) -> std::sync::MutexGuard<'_, AsyncCcxProbeSlot> {
    match mutex.lock() {
        Ok(guard) => guard,
        Err(poisoned) => poisoned.into_inner(),
    }
}

fn stat_binary_path(path: &Path) -> Option<(PathBuf, u64, u128, u32)> {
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

fn capture_ccx_env_snapshot(
    probed_path: Option<&Path>,
    override_path: Option<&Path>,
) -> CcxEnvSnapshot {
    let env_override = match override_path {
        Some(p) => Some(p.to_string_lossy().to_string()),
        None => std::env::var("HAINBUCH_CCX_BIN")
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
    let probed_path_stat = target_path.as_deref().and_then(stat_binary_path);
    CcxEnvSnapshot {
        env_override,
        path_env,
        probed_path_stat,
    }
}

fn probe_status_path(status: &SolverProbeStatus) -> Option<&Path> {
    match status {
        SolverProbeStatus::NotFound => None,
        SolverProbeStatus::LocatedNotRunnable { path, .. }
        | SolverProbeStatus::RunnableVersionCompatible { path, .. }
        | SolverProbeStatus::VerifiedMinimalExecution { path, .. } => Some(path.as_path()),
    }
}

/// Persistent UI state for the separated CalculiX & 360-Degree Tolerance Studio Lab.
#[derive(Debug, Clone)]
pub struct CalculixLabState {
    pub active_tab: CalculixSubTab,
    pub defeature_cfg: DefeatureConfig,
    pub defeature_report: Option<DefeatureReport>,
    pub load_case: ScanLoadCase,
    pub tol_specs: Vec<ToleranceParameterSpec>,
    pub tol_specs_manually_overridden: bool,
    pub sample_count: usize,
    pub halton_seed: u64,
    pub auto_infer_from_assembly: bool,
    pub scan_report: Option<ToleranceScanReport>,
    pub scan_report_identity: Option<ToleranceScanIdentity>,
    pub scan_freshness: ToleranceScanFreshness,
    pub export_mode: CalculixExportMode,
    pub ccx_cfg: CalculixExportConfig,
    pub solver_timeout_secs: u64,
    pub last_ccx_report: Option<CalculixExportReport>,
    pub last_ccx_validation_errors: Option<Vec<String>>,
    pub last_ccx_solve: Option<CalculixSolveResult>,
    pub last_ccx_error: Option<String>,
    pub clamping_cfg: ClampingSystemConfig,
    pub clamping_report: Option<ClampingAnalysisReport>,
    pub clamping_error: Option<String>,
    live_temp_dir: Option<Arc<LabTempDir>>,
    ccx_probe_report: Option<SolverProbeReport>,
    ccx_exec_probe_report: Option<CalculixExecutionProbeReport>,
    ccx_probe_env: Option<CcxEnvSnapshot>,
    ccx_probe_slot: Arc<(Mutex<AsyncCcxProbeSlot>, Condvar)>,
    #[cfg(test)]
    test_probe_override: Option<(PathBuf, Duration)>,
}

impl Default for CalculixLabState {
    fn default() -> Self {
        Self {
            active_tab: CalculixSubTab::ToleranceScan360,
            defeature_cfg: DefeatureConfig::default(),
            defeature_report: None,
            load_case: ScanLoadCase::default(),
            tol_specs: Vec::new(),
            tol_specs_manually_overridden: false,
            sample_count: 128,
            halton_seed: 0,
            auto_infer_from_assembly: false,
            scan_report: None,
            scan_report_identity: None,
            scan_freshness: ToleranceScanFreshness::None,
            export_mode: CalculixExportMode::SinglePart,
            ccx_cfg: CalculixExportConfig::default(),
            solver_timeout_secs: 120,
            last_ccx_report: None,
            last_ccx_validation_errors: None,
            last_ccx_solve: None,
            last_ccx_error: None,
            clamping_cfg: ClampingSystemConfig::default(),
            clamping_report: None,
            clamping_error: None,
            live_temp_dir: None,
            ccx_probe_report: None,
            ccx_exec_probe_report: None,
            ccx_probe_env: None,
            ccx_probe_slot: Arc::new((Mutex::new(AsyncCcxProbeSlot::default()), Condvar::new())),
            #[cfg(test)]
            test_probe_override: None,
        }
    }
}

impl CalculixLabState {
    pub fn is_ccx_probe_verifying_minimal(&self) -> bool {
        let slot = lock_ccx_slot(&self.ccx_probe_slot.0);
        slot.in_flight && slot.verifying_minimal
    }

    #[cfg(test)]
    pub fn is_ccx_probe_in_flight(&self) -> bool {
        lock_ccx_slot(&self.ccx_probe_slot.0).in_flight
    }

    #[cfg(test)]
    pub fn ccx_probe_report(&self) -> Option<&SolverProbeReport> {
        self.ccx_probe_report.as_ref()
    }

    pub fn ccx_execution_probe_report(&self) -> Option<&CalculixExecutionProbeReport> {
        self.ccx_exec_probe_report.as_ref()
    }

    /// Configures an instance-local CalculiX binary + timeout override for parallel-safe tests
    /// without mutating process-global `HAINBUCH_CCX_BIN`. Passing `None` restores normal discovery.
    #[cfg(test)]
    pub fn set_test_ccx_probe_override(&mut self, override_spec: Option<(PathBuf, Duration)>) {
        self.test_probe_override = override_spec;
        self.ccx_probe_report = None;
        self.ccx_exec_probe_report = None;
        self.ccx_probe_env = None;
        let mut slot = lock_ccx_slot(&self.ccx_probe_slot.0);
        slot.generation = slot.generation.wrapping_add(1).max(1);
        slot.latest_report = None;
        slot.latest_exec_report = None;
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

    #[cfg(test)]
    pub fn set_manual_tolerance_override_for_test(
        &mut self,
        index: usize,
        current_tol: f64,
        candidate_wider_tol: f64,
    ) -> bool {
        let Some(spec) = self.tol_specs.get_mut(index) else {
            return false;
        };
        spec.current_tol = current_tol;
        spec.candidate_wider_tol = candidate_wider_tol;
        spec.provenance = ToleranceSpecProvenance::ExplicitManualOverride;
        spec.binding_target = None;
        self.tol_specs_manually_overridden = true;
        true
    }

    /// Polls the background CalculiX probe thread without blocking the UI thread.
    /// Automatically starts the initial probe on first call AND automatically invalidates and
    /// re-probes whenever `HAINBUCH_CCX_BIN`, `PATH`, or the target binary's size/mtime/mode changes.
    /// Returns `true` when a background probe is still running.
    pub fn poll_ccx_probe(&mut self) -> bool {
        let mut need_initial_probe = false;
        let mut need_refresh_probe = false;
        let override_path = self.current_test_override_path().map(Path::to_path_buf);
        let in_flight = {
            let mut slot = lock_ccx_slot(&self.ccx_probe_slot.0);
            if let Some(rep) = slot.latest_report.take() {
                self.ccx_probe_report = Some(rep);
                self.ccx_probe_env = slot.latest_env.take();
            }
            if let Some(exec_rep) = slot.latest_exec_report.take() {
                self.ccx_exec_probe_report = Some(exec_rep);
            }
            if !slot.in_flight {
                if self.ccx_probe_report.is_none() {
                    need_initial_probe = true;
                } else {
                    let current_path = self
                        .ccx_probe_report
                        .as_ref()
                        .and_then(|r| probe_status_path(&r.status));
                    let live_env = capture_ccx_env_snapshot(current_path, override_path.as_deref());
                    if self.ccx_probe_env.as_ref() != Some(&live_env) {
                        self.ccx_probe_report = None;
                        self.ccx_exec_probe_report = None;
                        self.ccx_probe_env = None;
                        need_refresh_probe = true;
                    }
                }
            }
            slot.in_flight
        };

        if need_refresh_probe {
            self.spawn_ccx_probe(true);
            return true;
        }
        if need_initial_probe {
            self.spawn_ccx_probe(false);
            return true;
        }
        in_flight
    }

    /// Explicitly clears cached CalculiX probe state and spawns a fresh bounded background probe.
    pub fn refresh_ccx_probe_async(&mut self) {
        self.ccx_probe_report = None;
        self.ccx_exec_probe_report = None;
        self.ccx_probe_env = None;
        self.spawn_ccx_probe(true);
    }

    /// Runs the authoritative execution-verified CalculiX probe in the background using
    /// `detect_calculix_solver_verified()` (or `refresh_calculix_solver_verified()` when
    /// `force_refresh == true`, or `probe_calculix_binary_verified_at()` when a test override is set).
    /// NEVER treats a banner-only fake `ccx` binary as runnable or green!
    pub fn spawn_ccx_verified_probe_async(&mut self, force_refresh: bool) {
        self.ccx_exec_probe_report = None;
        let slot_arc = Arc::clone(&self.ccx_probe_slot);
        let override_path = self.current_test_override_path().map(Path::to_path_buf);
        #[cfg(test)]
        let test_override = self.test_probe_override.clone();
        let explicit_path = self
            .ccx_probe_report
            .as_ref()
            .and_then(|r| r.executable_path().map(Path::to_path_buf));
        let gen = {
            let mut slot = lock_ccx_slot(&slot_arc.0);
            slot.generation = slot.generation.wrapping_add(1).max(1);
            slot.in_flight = true;
            slot.verifying_minimal = true;
            slot.generation
        };
        let _ = std::thread::Builder::new()
            .name("hainbuch-ccx-verify".into())
            .spawn(move || {
                #[cfg(test)]
                let exec_report = if let Some((ov_path, timeout)) = test_override {
                    probe_calculix_binary_verified_at(&ov_path, timeout.max(Duration::from_secs(2)))
                } else if force_refresh {
                    refresh_calculix_solver_verified()
                } else {
                    detect_calculix_solver_verified()
                };
                #[cfg(not(test))]
                let exec_report = if force_refresh {
                    refresh_calculix_solver_verified()
                } else if let Some(ref p) = explicit_path {
                    probe_calculix_binary_verified_at(p, Duration::from_secs(15))
                } else {
                    detect_calculix_solver_verified()
                };
                let _ = explicit_path;
                let report = exec_report.to_solver_probe_report();
                let env_snap = capture_ccx_env_snapshot(
                    probe_status_path(&report.status),
                    override_path.as_deref(),
                );
                let mut slot = lock_ccx_slot(&slot_arc.0);
                if slot.generation == gen {
                    slot.latest_report = Some(report);
                    slot.latest_exec_report = Some(exec_report);
                    slot.latest_env = Some(env_snap);
                    slot.in_flight = false;
                    slot.verifying_minimal = false;
                }
                slot_arc.1.notify_all();
            });
    }

    /// Explicitly refreshes the execution-verified CalculiX solver probe (`refresh_calculix_solver_verified`).
    pub fn refresh_ccx_verified_async(&mut self) {
        self.spawn_ccx_verified_probe_async(true);
    }

    /// Spawns a bounded background minimal CalculiX 1-element `C3D4` verification run on the
    /// currently located runnable binary so `VerifiedMinimalExecution` (green) is backed by proof.
    pub fn verify_ccx_minimal_solve_async(&mut self) {
        if self
            .ccx_probe_report
            .as_ref()
            .and_then(|r| r.executable_path())
            .is_none()
            && self.current_test_override_path().is_none()
        {
            self.refresh_ccx_verified_async();
            return;
        }
        self.spawn_ccx_verified_probe_async(true);
    }

    fn spawn_ccx_probe(&mut self, force_refresh: bool) {
        let slot_arc = Arc::clone(&self.ccx_probe_slot);
        #[cfg(test)]
        let test_override = self.test_probe_override.clone();
        let gen = {
            let mut slot = lock_ccx_slot(&slot_arc.0);
            slot.generation = slot.generation.wrapping_add(1).max(1);
            slot.in_flight = true;
            slot.verifying_minimal = false;
            slot.generation
        };
        let _ = std::thread::Builder::new()
            .name("hainbuch-ccx-probe".into())
            .spawn(move || {
                #[cfg(test)]
                let (report, env_snap) = if let Some((override_path, timeout)) = test_override {
                    let status = probe_calculix_binary_at(&override_path, timeout);
                    let diag = match &status {
                        SolverProbeStatus::VerifiedMinimalExecution { diagnostic, .. }
                        | SolverProbeStatus::RunnableVersionCompatible { diagnostic, .. } => {
                            vec![diagnostic.clone()]
                        }
                        SolverProbeStatus::LocatedNotRunnable { reason, .. } => {
                            vec![reason.clone()]
                        }
                        SolverProbeStatus::NotFound => vec!["ccx nicht gefunden".into()],
                    };
                    let env = capture_ccx_env_snapshot(
                        probe_status_path(&status),
                        Some(override_path.as_path()),
                    );
                    (
                        SolverProbeReport {
                            solver_name: "calculix".into(),
                            status,
                            candidate_paths_checked: vec![override_path],
                            diagnostics: diag,
                        },
                        env,
                    )
                } else {
                    let rep = if force_refresh {
                        refresh_calculix_probe()
                    } else {
                        probe_calculix_solver()
                    };
                    let env = capture_ccx_env_snapshot(probe_status_path(&rep.status), None);
                    (rep, env)
                };
                #[cfg(not(test))]
                let (report, env_snap) = {
                    let rep = if force_refresh {
                        refresh_calculix_probe()
                    } else {
                        probe_calculix_solver()
                    };
                    let env = capture_ccx_env_snapshot(probe_status_path(&rep.status), None);
                    (rep, env)
                };
                let mut slot = lock_ccx_slot(&slot_arc.0);
                if slot.generation == gen {
                    slot.latest_report = Some(report);
                    slot.latest_env = Some(env_snap);
                    slot.in_flight = false;
                    slot.verifying_minimal = false;
                }
                slot_arc.1.notify_all();
            });
    }

    #[cfg(test)]
    pub fn wait_ccx_probe_settled(&mut self, timeout: Duration) -> Option<SolverProbeReport> {
        let _ = self.poll_ccx_probe();
        let deadline = std::time::Instant::now() + timeout;
        {
            let mut slot = lock_ccx_slot(&self.ccx_probe_slot.0);
            while slot.in_flight {
                let Some(rem) = deadline.checked_duration_since(std::time::Instant::now()) else {
                    break;
                };
                slot = match self.ccx_probe_slot.1.wait_timeout(slot, rem) {
                    Ok((g, _)) => g,
                    Err(poisoned) => poisoned.into_inner().0,
                };
            }
        }
        let _ = self.poll_ccx_probe();
        self.ccx_probe_report.clone()
    }

    #[cfg(test)]
    pub fn wait_ccx_exec_probe_settled(
        &mut self,
        timeout: Duration,
    ) -> Option<CalculixExecutionProbeReport> {
        let _ = self.wait_ccx_probe_settled(timeout);
        self.ccx_exec_probe_report.clone()
    }

    /// Synchronizes `self.tol_specs` from real CAD-bound PMI/ISO-286/GD&T or assembly tolerances
    /// unless the user explicitly enabled manual tolerance overrides.
    pub fn sync_tolerances_from_source(
        &mut self,
        doc: &PartDocument,
        assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    ) {
        if self.tol_specs_manually_overridden {
            return;
        }
        let inferred_specs = if let Some((asm, _)) = assembly_ctx {
            if self.auto_infer_from_assembly {
                infer_scan_params_from_assembly(asm, None).1
            } else {
                infer_scan_params_from_part(doc).1
            }
        } else {
            infer_scan_params_from_part(doc).1
        };
        if self.tol_specs != inferred_specs {
            self.tol_specs = inferred_specs;
        }
    }

    /// Resets explicit manual tolerance overrides so bound CAD/PMI/assembly tolerances are loaded
    /// directly from the active document again.
    pub fn clear_manual_tolerance_overrides(
        &mut self,
        doc: &PartDocument,
        assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    ) {
        self.tol_specs_manually_overridden = false;
        self.sync_tolerances_from_source(doc, assembly_ctx);
    }

    pub fn infer_from_assembly(
        &mut self,
        asm: &AssemblyDocument,
        build: Option<&AssemblyBuildOutput>,
    ) {
        self.auto_infer_from_assembly = true;
        let (inferred_lc, inferred_specs) = infer_scan_params_from_assembly(asm, build);
        merge_assembly_geometry_into_load_case(&mut self.load_case, &inferred_lc);
        if !self.tol_specs_manually_overridden {
            self.tol_specs = inferred_specs;
        }
        if asm.components.len() >= 2 {
            self.export_mode = CalculixExportMode::MultiBodyAssembly;
        }
    }

    /// Computes the authoritative live [`ToleranceScanIdentity`] for the active part or assembly.
    pub fn compute_live_scan_identity(
        &self,
        doc: &PartDocument,
        solid: Option<&BrepSolid>,
        assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    ) -> ToleranceScanIdentity {
        if let Some((asm, build_opt)) = assembly_ctx {
            if self.auto_infer_from_assembly {
                return compute_tolerance_scan_identity_assembly(
                    asm,
                    build_opt,
                    &self.load_case,
                    &self.tol_specs,
                    self.sample_count,
                    self.halton_seed,
                );
            }
        }
        compute_tolerance_scan_identity_part(
            doc,
            solid,
            &self.load_case,
            &self.tol_specs,
            self.sample_count,
            self.halton_seed,
        )
    }

    /// Evaluates Frame-0 freshness of `self.scan_report` against the live document, B-Rep,
    /// tolerances, load case, active configuration, sample count, and deterministic Halton seed.
    pub fn evaluate_scan_freshness(
        &mut self,
        doc: &PartDocument,
        solid: Option<&BrepSolid>,
        assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    ) -> &ToleranceScanFreshness {
        let Some(ref rep) = self.scan_report else {
            self.scan_freshness = ToleranceScanFreshness::None;
            return &self.scan_freshness;
        };
        let live_id = self.compute_live_scan_identity(doc, solid, assembly_ctx);
        let stored_matches = self
            .scan_report_identity
            .as_ref()
            .is_some_and(|cid| cid.combined_identity_sha256 == live_id.combined_identity_sha256);
        if is_scan_fresh_for_identity(rep, &live_id) && stored_matches {
            self.scan_freshness = ToleranceScanFreshness::Current {
                identity_sha256: live_id.combined_identity_sha256,
                all_tolerances_bound: rep.all_tolerances_bound,
                release_grade_verified: rep.release_grade_tolerance_verified,
            };
            return &self.scan_freshness;
        }

        let mut reasons: Vec<String> = Vec::new();
        let captured = rep
            .scan_identity
            .as_ref()
            .or(self.scan_report_identity.as_ref());
        if let Some(old_id) = captured {
            if old_id.scope != live_id.scope || old_id.target_name != live_id.target_name {
                reasons.push(format!(
                    "Dokument / Baugruppe gewechselt ('{}' -> '{}')",
                    old_id.target_name, live_id.target_name
                ));
            }
            if old_id.geometry_brep_sha256 != live_id.geometry_brep_sha256 {
                reasons.push("3D-Geometrie / B-Rep geaendert".into());
            }
            if old_id.tolerance_specs_sha256 != live_id.tolerance_specs_sha256 {
                reasons
                    .push("Toleranz-Spezifikationen (PMI / ISO-286 / Override) geaendert".into());
            }
            if old_id.load_case_sha256 != live_id.load_case_sha256 {
                reasons.push("Lastfall / Spannfutter-Parameter geaendert".into());
            }
            if old_id.active_configuration != live_id.active_configuration {
                reasons.push("Aktive Konfiguration geaendert".into());
            }
            if old_id.sample_count != live_id.sample_count
                || old_id.halton_seed != live_id.halton_seed
            {
                reasons.push(format!(
                    "Scan-Konfiguration geaendert (Samples {}->{}, Seed {}->{})",
                    old_id.sample_count,
                    live_id.sample_count,
                    old_id.halton_seed,
                    live_id.halton_seed
                ));
            }
            if reasons.is_empty() && old_id.revision_sha256 != live_id.revision_sha256 {
                reasons.push("Dokument-Revision (Undo/Redo/PMI/Reopen) geaendert".into());
            }
            if reasons.is_empty() {
                reasons.push("Scan-Identitaets-Hash abgewichen".into());
            }
        } else {
            reasons.push("Scan-Identitaet fehlt (veralteter oder ungebundener Bericht)".into());
        }
        self.scan_freshness = ToleranceScanFreshness::Stale {
            reasons_de: reasons,
        };
        &self.scan_freshness
    }

    /// Executes a deterministic 360-degree tolerance scan bound directly to the live part or
    /// assembly, capturing and storing its exact [`ToleranceScanIdentity`] and live
    /// `target_binding_reports`.
    pub fn run_tolerance_scan(
        &mut self,
        doc: &PartDocument,
        solid: Option<&BrepSolid>,
        assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    ) -> ToleranceScanReport {
        self.run_tolerance_scan_with_build(doc, None, solid, assembly_ctx)
    }

    /// Executes a deterministic 360-degree tolerance scan using an optional already-built
    /// [`RebuildOutput`] (avoiding extra OCCT rebuilds while running full live B-Rep/TNP/feature/PMI
    /// target verification via [`run_tolerance_scan_with_context`]).
    pub fn run_tolerance_scan_with_build(
        &mut self,
        doc: &PartDocument,
        build: Option<&RebuildOutput>,
        solid: Option<&BrepSolid>,
        assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    ) -> ToleranceScanReport {
        self.sync_tolerances_from_source(doc, assembly_ctx);
        let rep = if let Some((asm, build_opt)) = assembly_ctx {
            if self.auto_infer_from_assembly {
                let (inferred_lc, inferred_specs) = infer_scan_params_from_assembly(asm, build_opt);
                merge_assembly_geometry_into_load_case(&mut self.load_case, &inferred_lc);
                if !self.tol_specs_manually_overridden {
                    self.tol_specs = inferred_specs;
                }
                run_assembly_tolerance_scan_bound(
                    asm,
                    build_opt,
                    &self.load_case,
                    &self.tol_specs,
                    self.sample_count,
                    self.halton_seed,
                )
            } else if let Some(live_build) = build {
                run_tolerance_scan_with_context(
                    doc,
                    live_build,
                    &self.load_case,
                    &self.tol_specs,
                    self.sample_count,
                    self.halton_seed,
                )
            } else {
                run_part_tolerance_scan(
                    doc,
                    solid,
                    &self.load_case,
                    &self.tol_specs,
                    self.sample_count,
                    self.halton_seed,
                )
            }
        } else if let Some(live_build) = build {
            run_tolerance_scan_with_context(
                doc,
                live_build,
                &self.load_case,
                &self.tol_specs,
                self.sample_count,
                self.halton_seed,
            )
        } else {
            run_part_tolerance_scan(
                doc,
                solid,
                &self.load_case,
                &self.tol_specs,
                self.sample_count,
                self.halton_seed,
            )
        };
        self.scan_report_identity = rep.scan_identity.clone();
        self.scan_freshness = ToleranceScanFreshness::Current {
            identity_sha256: rep
                .scan_identity
                .as_ref()
                .map(|id| id.combined_identity_sha256.clone())
                .unwrap_or_default(),
            all_tolerances_bound: rep.all_tolerances_bound,
            release_grade_verified: rep.release_grade_tolerance_verified,
        };
        self.scan_report = Some(rep.clone());
        rep
    }

    /// Returns the most recent calculated bolted-joint / contact gap opening (`um`)
    /// so OpenFOAM CFD can auto-link Poiseuille gap leakage seamlessly.
    pub fn latest_joint_gap_um(&self) -> Option<f64> {
        if let Some(ref solve) = self.last_ccx_solve {
            if solve.converged && solve.max_gap_opening_um > 0.0 {
                return Some(solve.max_gap_opening_um);
            }
        }
        self.scan_report
            .as_ref()
            .map(|rep| rep.max_joint_gap_opening_um)
    }

    pub fn clear_results(&mut self) {
        self.defeature_report = None;
        self.scan_report = None;
        self.scan_report_identity = None;
        self.scan_freshness = ToleranceScanFreshness::None;
        self.last_ccx_report = None;
        self.last_ccx_validation_errors = None;
        self.last_ccx_solve = None;
        self.last_ccx_error = None;
        self.clamping_report = None;
        self.clamping_error = None;
        self.live_temp_dir = None;
    }

    pub fn reset_for_new_document(&mut self) {
        self.clear_results();
        self.load_case = ScanLoadCase::default();
        self.tol_specs.clear();
        self.tol_specs_manually_overridden = false;
        self.auto_infer_from_assembly = false;
        self.export_mode = CalculixExportMode::SinglePart;
    }
}

/// Maps a live [`ToleranceTargetValidationStatus`] to a strictly fail-closed ASCII badge & color.
/// ONLY `BoundVerified` renders green; invalid Face-IDs, stale TNP keys, and unbound specs NEVER render green.
pub fn tolerance_target_validation_badge(
    status: ToleranceTargetValidationStatus,
) -> (&'static str, Color32) {
    let tk = active_theme_tokens();
    match status {
        ToleranceTargetValidationStatus::BoundVerified => ("BoundVerified", tk.accent_success),
        ToleranceTargetValidationStatus::Unbound => ("Unbound", tk.accent_primary),
        ToleranceTargetValidationStatus::PartMismatch => ("PartMismatch", tk.accent_primary),
        ToleranceTargetValidationStatus::InvalidFaceId => ("InvalidFaceId", tk.accent_primary),
        ToleranceTargetValidationStatus::StaleOrUnresolvedTnp => {
            ("StaleOrUnresolvedTnp", tk.accent_primary)
        }
        ToleranceTargetValidationStatus::RenumberedFaceMismatch => {
            ("RenumberedFaceMismatch", tk.accent_primary)
        }
        ToleranceTargetValidationStatus::InvalidFeatureId => {
            ("InvalidFeatureId", tk.accent_primary)
        }
        ToleranceTargetValidationStatus::InvalidPmiReference => {
            ("InvalidPmiReference", tk.accent_primary)
        }
        ToleranceTargetValidationStatus::NotVerifiedNoLiveModel => {
            ("NotVerifiedNoLiveModel", tk.accent_warning)
        }
    }
}

/// Maps a [`ToleranceSpecProvenance`] to an honest, strictly ASCII German badge label and color.
pub fn tolerance_provenance_badge(prov: ToleranceSpecProvenance) -> (&'static str, Color32) {
    let tk = active_theme_tokens();
    match prov {
        ToleranceSpecProvenance::BoundPmiDimension => ("Gebunden (PMI-Mass)", tk.accent_success),
        ToleranceSpecProvenance::BoundIso286Fit => ("Gebunden (ISO-286)", tk.accent_success),
        ToleranceSpecProvenance::BoundPmiGdt => ("Gebunden (PMI GD&T)", tk.accent_success),
        ToleranceSpecProvenance::BoundAssemblyConstraint => {
            ("Gebunden (Baugruppe)", tk.accent_success)
        }
        ToleranceSpecProvenance::ExplicitManualOverride => ("Manueller Override", tk.accent_info),
        ToleranceSpecProvenance::ExploratoryTemplateDefault => (
            "Explorative Vorlage - keine Fertigungsfreigabe",
            tk.accent_warning,
        ),
        ToleranceSpecProvenance::UnknownUnbound => {
            ("Unbekannt / Nicht gebunden - gesperrt", tk.accent_primary)
        }
    }
}

/// Maps a `TrafficLight` tolerance verdict to a crisp German badge label and color (strictly ASCII).
pub fn traffic_light_badge(tl: TrafficLight) -> (&'static str, Color32) {
    let tk = active_theme_tokens();
    match tl {
        TrafficLight::GreenLoosen => ("GRUEN (Aufweiten)", tk.accent_success),
        TrafficLight::YellowControlDirection => ("GELB (Richtung)", tk.accent_warning),
        TrafficLight::RedKeepTight => ("ROT (Eng halten)", tk.accent_primary),
        TrafficLight::RedOverconstrained => ("ROT (Doppelpassung)", tk.accent_primary),
    }
}

/// Merges assembly-inferred physical geometry (segments, bore, cone length, bolts) into a user's
/// `ScanLoadCase` while keeping the user's edited load, speed, angle, friction, and target TIR intact.
pub fn merge_assembly_geometry_into_load_case(user_lc: &mut ScanLoadCase, inferred: &ScanLoadCase) {
    user_lc.segment_count = inferred.segment_count;
    user_lc.segment_mass_kg = inferred.segment_mass_kg;
    user_lc.segment_cg_radius_mm = inferred.segment_cg_radius_mm;
    user_lc.cone_contact_length_mm = inferred.cone_contact_length_mm;
    user_lc.workpiece_dia_mm = inferred.workpiece_dia_mm;
    if !inferred.bolts.is_empty() {
        user_lc.bolts = inferred.bolts.clone();
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CalculixLabAction {
    None,
    BackTo3D,
    SwitchMode(CenterMode),
    ApplyTolerancesInOptimizer,
}

#[allow(clippy::too_many_arguments)]
pub fn ui_calculix_lab(
    state: &mut CalculixLabState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    solid: Option<&BrepSolid>,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    status_toast: &mut String,
) -> CalculixLabAction {
    let has_solid = solid.is_some();
    let mut action = CalculixLabAction::None;

    let nav = draw_studio_header(
        ui,
        "CalculiX (ccx) & 360-Grad Toleranz-Lab",
        "Auto-Defeaturing, 360-Grad Elastische Mittelung (Angst-Toleranzen), Mehrkoerper-Kontakt .inp & Live-ccx-Solver",
        Some(("Im Optimierer verbessern ->", CenterMode::Optimize)),
    );
    match nav {
        StudioNavAction::None => {}
        StudioNavAction::BackTo3D => return CalculixLabAction::BackTo3D,
        StudioNavAction::SwitchMode(m) => return CalculixLabAction::SwitchMode(m),
    }

    ui.add_space(8.0);

    // Calm horizontal segmented sub-tabs (ONLY 1 focused tool visible at a time)
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            CalculixSubTab::ToleranceScan360,
            "1. 360-Grad Angst-Toleranzen",
        );
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            CalculixSubTab::CalculixSolver,
            "2. CalculiX (ccx) Export & Live-Solver",
        );
        draw_subtab_pill(
            ui,
            &mut state.active_tab,
            CalculixSubTab::ClampingForceCurve,
            "3. Spannkraft-Kurve (RPM & Lame)",
        );
    });

    ui.add_space(10.0);

    match state.active_tab {
        CalculixSubTab::ToleranceScan360 => {
            draw_tolerance_scan_tab(
                state,
                ui,
                doc,
                solid,
                assembly_ctx,
                status_toast,
                &mut action,
            );
        }
        CalculixSubTab::CalculixSolver => {
            draw_calculix_solver_tab(state, ui, doc, has_solid, assembly_ctx, status_toast);
        }
        CalculixSubTab::ClampingForceCurve => {
            draw_clamping_force_curve_tab(state, ui, doc, status_toast);
        }
    }

    action
}

#[allow(clippy::too_many_arguments)]
fn draw_tolerance_scan_tab(
    state: &mut CalculixLabState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    solid: Option<&BrepSolid>,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    status_toast: &mut String,
    action: &mut CalculixLabAction,
) {
    let has_solid = solid.is_some();
    let tk = active_theme_tokens();
    state.sync_tolerances_from_source(doc, assembly_ctx);
    ui.columns(2, |cols| {
        // Left Column: Auto-Defeaturing Preview + 360-deg Load Case Inputs
        studio_card(
            &mut cols[0],
            "Auto-Defeaturing Vorschau (aendert CAD-Modell nicht)",
            |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.checkbox(&mut state.defeature_cfg.suppress_engravings, "Gravuren");
                    ui.checkbox(&mut state.defeature_cfg.suppress_threads, "Gewinde");
                    ui.checkbox(&mut state.defeature_cfg.suppress_knurls, "Raendel");
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label("Max. Fase/Verrundung:");
                    ui.add(
                        egui::DragValue::new(&mut state.defeature_cfg.max_chamfer_fillet_mm)
                            .speed(0.1)
                            .range(0.0..=10.0)
                            .suffix(" mm"),
                    );
                    if ui
                        .add_enabled(
                            has_solid,
                            egui::Button::new(
                                RichText::new("Auto-Defeaturing Vorschau")
                                    .strong()
                                    .color(tk.accent_info),
                            ),
                        )
                        .clicked()
                    {
                        let (_def, rep) =
                            defeature_for_simulation(doc, &state.defeature_cfg, true);
                        let red = rep.triangle_reduction_pct.unwrap_or(0.0);
                        *status_toast = format!(
                            "Auto-Defeaturing Vorschau: {} Features unterdrueckt | Reduktion {:.1}%",
                            rep.suppressed_feature_ids.len(),
                            red
                        );
                        state.defeature_report = Some(rep);
                    }
                });
                if let Some(ref rep) = state.defeature_report {
                    ui.add_space(4.0);
                    let red_str = match (
                        rep.triangle_count_before,
                        rep.triangle_count_after,
                        rep.triangle_reduction_pct,
                    ) {
                        (Some(b), Some(a), Some(pct)) => {
                            format!("{b} -> {a} Dreiecke ({pct:+.1}%)")
                        }
                        _ => "nicht gemessen".to_string(),
                    };
                    ui.colored_label(
                        tk.accent_success,
                        RichText::new(format!(
                            "Unterdrueckt: {}/{} (Geschuetzt: {}) | Mesh: {red_str}",
                            rep.suppressed_feature_ids.len(),
                            rep.original_feature_count,
                            rep.preserved_functional_features
                        ))
                        .small(),
                    );
                    if !rep.suppressed_names.is_empty() {
                        ui.label(
                            RichText::new(format!("Features: {}", rep.suppressed_names.join(", ")))
                                .small()
                                .color(tk.text_muted),
                        );
                    }
                }
            },
        );

        cols[0].add_space(10.0);

        studio_card(
            &mut cols[0],
            "360-Grad Elastischer Scan - Lastfall & Spannfutter",
            |ui| {
                if let Some((asm, build_opt)) = assembly_ctx {
                    ui.horizontal_wrapped(|ui| {
                        let scope_lbl = if state.auto_infer_from_assembly {
                            format!(
                                "Scan-Ziel: Baugruppe '{}' ({} Komp.)",
                                sanitize_ui_text(&asm.name),
                                asm.components.len()
                            )
                        } else {
                            format!(
                                "Scan-Ziel: Aktives Einzelteil '{}' (Baugruppe '{}' verfuegbar)",
                                sanitize_ui_text(&doc.name),
                                sanitize_ui_text(&asm.name)
                            )
                        };
                        ui.colored_label(
                            tk.accent_info,
                            RichText::new(scope_lbl).small().strong(),
                        );
                        ui.checkbox(
                            &mut state.auto_infer_from_assembly,
                            "Baugruppe statt Einzelteil scannen",
                        );
                        if ui.small_button("Aus Baugruppe ableiten").clicked() {
                            state.infer_from_assembly(asm, build_opt);
                            *status_toast = format!(
                                "Parameter aus Baugruppe '{}' abgeleitet (D={:.1} mm, {} Segmente)",
                                asm.name,
                                state.load_case.workpiece_dia_mm,
                                state.load_case.segment_count
                            );
                        }
                    });
                    ui.add_space(4.0);
                } else {
                    ui.label(
                        RichText::new(format!(
                            "Scan-Ziel: Aktives Einzelteil '{}' (keine aktive Baugruppe geladen)",
                            sanitize_ui_text(&doc.name)
                        ))
                        .small()
                        .color(tk.text_muted),
                    );
                    ui.add_space(4.0);
                }

                egui::Grid::new("ccx_scan_inputs_grid")
                    .num_columns(2)
                    .spacing([12.0, 5.0])
                    .show(ui, |ui| {
                        let mut draw_kn = state.load_case.axial_draw_force_n / 1000.0;
                        ui.label("Einzugskraft:");
                        if ui
                            .add(
                                egui::DragValue::new(&mut draw_kn)
                                    .speed(0.5)
                                    .range(1.0..=200.0)
                                    .suffix(" kN"),
                            )
                            .changed()
                        {
                            state.load_case.axial_draw_force_n = draw_kn * 1000.0;
                        }
                        ui.end_row();

                        ui.label("Spindeldrehzahl:");
                        ui.add(
                            egui::DragValue::new(&mut state.load_case.spindle_rpm)
                                .speed(100.0)
                                .range(0.0..=25_000.0)
                                .suffix(" 1/min"),
                        );
                        ui.end_row();

                        ui.label("Kegel-Halbwinkel:");
                        ui.add(
                            egui::DragValue::new(&mut state.load_case.cone_half_angle_deg)
                                .speed(0.1)
                                .range(1.0..=30.0)
                                .fixed_decimals(2)
                                .suffix(" deg"),
                        );
                        ui.end_row();

                        ui.label("Kegel-Reibwert mu:");
                        ui.add(
                            egui::DragValue::new(&mut state.load_case.cone_friction_mu)
                                .speed(0.005)
                                .range(0.01..=0.45)
                                .fixed_decimals(3),
                        );
                        ui.end_row();

                        ui.label("Radial-Schnittkraft:");
                        ui.add(
                            egui::DragValue::new(&mut state.load_case.radial_cutting_force_n)
                                .speed(50.0)
                                .range(0.0..=50_000.0)
                                .suffix(" N"),
                        );
                        ui.end_row();

                        ui.label("Ziel-Rundlauf (TIR):");
                        ui.add(
                            egui::DragValue::new(&mut state.load_case.target_max_runout_um)
                                .speed(0.5)
                                .range(1.0..=100.0)
                                .suffix(" um"),
                        );
                        ui.end_row();

                        ui.label("Halton-Samples:");
                        ui.add(egui::Slider::new(&mut state.sample_count, 32..=256));
                        ui.end_row();

                        ui.label("Halton-Seed (deterministisch):");
                        ui.add(
                            egui::DragValue::new(&mut state.halton_seed)
                                .speed(1.0)
                                .range(0..=1_000_000),
                        );
                        ui.end_row();
                    });

                ui.add_space(8.0);
                ui.separator();
                ui.add_space(4.0);

                // Active Tolerance Specs & Provenance Inspector (CAD-bound vs Manual Override vs Exploratory)
                ui.horizontal_wrapped(|ui| {
                    ui.strong(
                        RichText::new("Aktive Toleranz-Spezifikationen:").color(tk.text_primary),
                    );
                    if state.tol_specs_manually_overridden {
                        ui.colored_label(
                            tk.accent_info,
                            RichText::new("[Manueller Override aktiv]").small().strong(),
                        );
                    }
                    if ui.small_button("Aus CAD/PMI neu laden").clicked() {
                        state.clear_manual_tolerance_overrides(doc, assembly_ctx);
                        *status_toast = format!(
                            "Toleranzen aus CAD/PMI neu geladen ({} Eintraege)",
                            state.tol_specs.len()
                        );
                    }
                    if ui.small_button("Vorlage laden (explorativ)").clicked() {
                        state.tol_specs = default_chuck_tolerance_specs();
                        state.tol_specs_manually_overridden = true;
                        *status_toast =
                            "Explorative 65mm-Spannfutter-Vorlage geladen (keine Fertigungsfreigabe)"
                                .into();
                    }
                });

                let any_template = state.tol_specs.iter().any(|s| {
                    s.provenance == ToleranceSpecProvenance::ExploratoryTemplateDefault
                });
                let any_unbound = state
                    .tol_specs
                    .iter()
                    .any(|s| s.provenance == ToleranceSpecProvenance::UnknownUnbound);
                let live_failed_binding_count = state
                    .scan_report
                    .as_ref()
                    .filter(|_| state.scan_freshness.is_current())
                    .map(|rep| {
                        rep.target_binding_reports
                            .iter()
                            .filter(|r| !r.is_bound_verified())
                            .count()
                    })
                    .unwrap_or(0);
                let all_cad_bound = !state.tol_specs.is_empty()
                    && live_failed_binding_count == 0
                    && state.tol_specs.iter().all(|s| s.provenance.is_cad_bound());
                if live_failed_binding_count > 0 {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(format!(
                            "BINDUNGSFEHLER: {live_failed_binding_count} Toleranzziel(e) gegen Live-B-Rep/TNP ungueltig - NICHT gebunden!"
                        ))
                        .small()
                        .strong(),
                    );
                } else if all_cad_bound {
                    ui.colored_label(
                        tk.accent_success,
                        RichText::new(format!(
                            "OK: {} echte CAD-gebundene Toleranz(en) aus PMI / ISO-286 / Baugruppe aktiv.",
                            state.tol_specs.len()
                        ))
                        .small()
                        .strong(),
                    );
                } else if any_unbound {
                    ui.colored_label(
                        tk.accent_primary,
                        RichText::new(
                            "WARNUNG: Unbekannte / nicht gebundene Toleranzen vorhanden - gesperrt fuer Freigabe!",
                        )
                        .small()
                        .strong(),
                    );
                } else if any_template {
                    ui.colored_label(
                        tk.accent_warning,
                        RichText::new(
                            "HINWEIS: Explorative Vorlage - keine Fertigungsfreigabe (keine gebundenen CAD/PMI-Toleranzen im Modell).",
                        )
                        .small()
                        .strong(),
                    );
                }

                egui::ScrollArea::horizontal()
                    .id_salt("ccx_tol_specs_input_scroll")
                    .max_height(180.0)
                    .show(ui, |ui| {
                        egui::Grid::new("ccx_tol_specs_input_grid")
                            .striped(true)
                            .spacing([8.0, 4.0])
                            .show(ui, |ui| {
                                ui.strong("Herkunft");
                                ui.strong("Parameter / Ziel");
                                ui.strong("Ist");
                                ui.strong("Kandidat");
                                ui.end_row();

                                let mut edited_idx: Option<usize> = None;
                                for (idx, spec) in state.tol_specs.iter_mut().enumerate() {
                                    let (prov_lbl, prov_col) =
                                        tolerance_provenance_badge(spec.provenance);
                                    ui.colored_label(
                                        prov_col,
                                        RichText::new(prov_lbl).small().strong(),
                                    );
                                    let target_str = spec
                                        .binding_target
                                        .as_ref()
                                        .map(|t| t.canonical_summary())
                                        .unwrap_or_else(|| "kein CAD-Ziel".into());
                                    ui.label(
                                        RichText::new(format!(
                                            "{} [{}]",
                                            sanitize_ui_text(&spec.name),
                                            sanitize_ui_text(&target_str)
                                        ))
                                        .small(),
                                    );
                                    let unit_sfx = format!(" {}", sanitize_ui_text(&spec.unit));
                                    let c1 = ui
                                        .add(
                                            egui::DragValue::new(&mut spec.current_tol)
                                                .speed(0.001)
                                                .range(0.0001..=100.0)
                                                .fixed_decimals(4)
                                                .suffix(unit_sfx.clone()),
                                        )
                                        .changed();
                                    let c2 = ui
                                        .add(
                                            egui::DragValue::new(&mut spec.candidate_wider_tol)
                                                .speed(0.001)
                                                .range(0.0001..=100.0)
                                                .fixed_decimals(4)
                                                .suffix(unit_sfx),
                                        )
                                        .changed();
                                    if c1 || c2 {
                                        edited_idx = Some(idx);
                                    }
                                    ui.end_row();
                                }
                                if let Some(idx) = edited_idx {
                                    if let Some(spec) = state.tol_specs.get_mut(idx) {
                                        spec.provenance =
                                            ToleranceSpecProvenance::ExplicitManualOverride;
                                        spec.binding_target = None;
                                        state.tol_specs_manually_overridden = true;
                                    }
                                }
                            });
                    });

                ui.add_space(8.0);
                let run_btn = egui::Button::new(
                    RichText::new("360-Grad Toleranz-Scan starten")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(tk.selection_fill)
                .corner_radius(CornerRadius::same(4));
                if ui.add(run_btn).clicked() {
                    let rep = state.run_tolerance_scan(doc, solid, assembly_ctx);
                    if !rep.geometry_valid {
                        let reason = rep
                            .geometry_rejection_reason
                            .as_deref()
                            .unwrap_or(&rep.verdict_reason);
                        *status_toast = format!(
                            "360-Grad Scan abgelehnt (ungueltige/leere Geometrie): {}",
                            sanitize_ui_text(reason)
                        );
                    } else if rep.overall_verdict == OverallEngineeringVerdict::Fail
                        || !rep.target_runout_met
                        || !rep.passed
                    {
                        *status_toast = format!(
                            "360-Grad Scan FAIL (Rundlauf-Ziel verfehlt: P99 {:.2} um vs. Ziel {:.2} um — {})",
                            rep.elastic_p99_runout_um,
                            rep.target_max_runout_um,
                            sanitize_ui_text(&rep.verdict_reason)
                        );
                    } else {
                        let bound_tag = if rep.all_tolerances_bound {
                            "CAD-gebunden"
                        } else {
                            "nicht vollstaendig gebunden / explorativ"
                        };
                        *status_toast = format!(
                            "360-Grad Scan fertig ({bound_tag}, Seed={}): Elastisch P99 {:.2} um vs. Starr {:.2} um (Sparpotenzial {:.0}%)",
                            rep.halton_seed,
                            rep.elastic_p99_runout_um,
                            rep.rigid_worst_case_runout_um,
                            rep.total_safe_cost_saving_pct
                        );
                    }
                }
            },
        );

        // Evaluate Frame-0 freshness AFTER all inputs/edits/scan button so ANY change flips STALE immediately!
        state.evaluate_scan_freshness(doc, solid, assembly_ctx);

        // Right Column: Traffic-Light Scorecard & Ranking Table + Apply in Optimizer Button
        studio_card(&mut cols[1], "360-Grad Ergebnis & Ampel-Ranking", |ui| {
            let scan_is_fresh = state.scan_freshness.is_current();
            if let ToleranceScanFreshness::Stale { ref reasons_de } = state.scan_freshness {
                Frame::NONE
                    .fill(tk.error_bg)
                    .stroke(Stroke::new(1.5_f32, tk.accent_primary))
                    .corner_radius(CornerRadius::same(5))
                    .inner_margin(Margin::symmetric(10, 7))
                    .show(ui, |ui| {
                        ui.colored_label(
                            tk.accent_primary,
                            RichText::new(
                                "VERALTET / STALE - Scan ungueltig, Weiterverwendung gesperrt",
                            )
                            .strong()
                            .size(13.0),
                        );
                        for reason in reasons_de {
                            ui.label(
                                RichText::new(format!("- {}", sanitize_ui_text(reason)))
                                    .small()
                                    .color(tk.text_primary),
                            );
                        }
                        ui.label(
                            RichText::new(
                                "Bitte links '360-Grad Toleranz-Scan starten' klicken, um einen aktuellen Bericht zu berechnen.",
                            )
                            .small()
                            .color(tk.accent_warning),
                        );
                    });
                ui.add_space(6.0);
            }

            if let Some(ref rep) = state.scan_report {
                let failed_bindings: Vec<&ToleranceTargetBindingReport> = rep
                    .target_binding_reports
                    .iter()
                    .filter(|r| !r.is_bound_verified())
                    .collect();
                let all_live_targets_verified =
                    rep.all_tolerances_bound && failed_bindings.is_empty();
                let scan_failed_verdict = !rep.geometry_valid
                    || rep.overall_verdict == OverallEngineeringVerdict::Fail
                    || !rep.target_runout_met
                    || !rep.passed;

                if !rep.geometry_valid {
                    let reason = rep
                        .geometry_rejection_reason
                        .as_deref()
                        .filter(|s| !s.trim().is_empty())
                        .unwrap_or(&rep.verdict_reason);
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.5_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 7))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new("FAIL — ABGELEHNT / UNGUELTIGE GEOMETRIE")
                                    .strong()
                                    .size(13.0),
                            );
                            ui.label(
                                RichText::new(sanitize_ui_text(reason))
                                    .small()
                                    .color(tk.text_primary),
                            );
                        });
                    ui.add_space(6.0);
                } else {
                    if scan_is_fresh {
                        let (id_bg, id_stroke, id_col, id_txt) = if scan_failed_verdict {
                            (
                                tk.error_bg,
                                tk.accent_primary,
                                tk.accent_primary,
                                format!(
                                    "AKTUELL (NICHT BESTANDEN / FAIL) | Seed {} | ID {}",
                                    rep.halton_seed,
                                    rep.scan_identity
                                        .as_ref()
                                        .map(|i| {
                                            let s = i.combined_identity_sha256.as_str();
                                            &s[..s.len().min(12)]
                                        })
                                        .unwrap_or("-")
                                ),
                            )
                        } else if all_live_targets_verified {
                            (
                                tk.success_bg,
                                tk.accent_success,
                                tk.accent_success,
                                format!(
                                    "AKTUELL: Alle {} Toleranz(en) CAD-gebunden (BoundVerified) | Seed {} | ID {}",
                                    rep.items.len(),
                                    rep.halton_seed,
                                    rep.scan_identity
                                        .as_ref()
                                        .map(|i| {
                                            let s = i.combined_identity_sha256.as_str();
                                            &s[..s.len().min(12)]
                                        })
                                        .unwrap_or("-")
                                ),
                            )
                        } else if !failed_bindings.is_empty() {
                            (
                                tk.error_bg,
                                tk.accent_primary,
                                tk.accent_primary,
                                format!(
                                    "AKTUELL (NICHT GEBUNDEN: {} ungueltige Zielbindung(en)!) | Seed {} | ID {}",
                                    failed_bindings.len(),
                                    rep.halton_seed,
                                    rep.scan_identity
                                        .as_ref()
                                        .map(|i| {
                                            let s = i.combined_identity_sha256.as_str();
                                            &s[..s.len().min(12)]
                                        })
                                        .unwrap_or("-")
                                ),
                            )
                        } else {
                            (
                                tk.warning_bg,
                                tk.accent_warning,
                                tk.accent_warning,
                                format!(
                                    "AKTUELL (NICHT freigabefaehig: Vorlage/Override/Ungebunden) | Seed {} | ID {}",
                                    rep.halton_seed,
                                    rep.scan_identity
                                        .as_ref()
                                        .map(|i| {
                                            let s = i.combined_identity_sha256.as_str();
                                            &s[..s.len().min(12)]
                                        })
                                        .unwrap_or("-")
                                ),
                            )
                        };
                        Frame::NONE
                            .fill(id_bg)
                            .stroke(Stroke::new(1.0_f32, id_stroke))
                            .corner_radius(CornerRadius::same(4))
                            .inner_margin(Margin::symmetric(8, 5))
                            .show(ui, |ui| {
                                ui.colored_label(id_col, RichText::new(id_txt).small().strong());
                            });
                        ui.add_space(5.0);
                    }

                    // Authoritative Runout-Target & Engineering Verdict Banner (NEVER green on missed target!)
                    let (v_bg, v_col, v_title) = if scan_failed_verdict {
                        let title = if !rep.target_runout_met {
                            format!(
                                "FAIL — Rundlauf-Ziel verfehlt (P99 {:.2} um > Ziel {:.2} um)",
                                rep.elastic_p99_runout_um, rep.target_max_runout_um
                            )
                        } else {
                            "FAIL — Toleranz-Scan nicht bestanden".to_string()
                        };
                        (tk.error_bg, tk.accent_primary, title)
                    } else if rep.overall_verdict == OverallEngineeringVerdict::NotVerified {
                        (
                            tk.warning_bg,
                            tk.accent_warning,
                            format!(
                                "NICHT VERIFIZIERT (NOT_VERIFIED — explorative Vorlage): P99 {:.2} um <= Ziel {:.2} um",
                                rep.elastic_p99_runout_um, rep.target_max_runout_um
                            ),
                        )
                    } else {
                        (
                            tk.success_bg,
                            tk.accent_success,
                            format!(
                                "PASS — Rundlauf-Ziel eingehalten (P99 {:.2} um <= Ziel {:.2} um)",
                                rep.elastic_p99_runout_um, rep.target_max_runout_um
                            ),
                        )
                    };
                    Frame::NONE
                        .fill(v_bg)
                        .stroke(Stroke::new(1.4_f32, v_col))
                        .corner_radius(CornerRadius::same(5))
                        .inner_margin(Margin::symmetric(10, 6))
                        .show(ui, |ui| {
                            ui.set_width(ui.available_width());
                            ui.colored_label(v_col, RichText::new(v_title).strong());
                            if !rep.verdict_reason.trim().is_empty() {
                                ui.label(
                                    RichText::new(sanitize_ui_text(&rep.verdict_reason))
                                        .small()
                                        .color(tk.text_primary),
                                );
                            }
                        });
                    ui.add_space(5.0);
                }

                if !failed_bindings.is_empty() {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.3_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 5))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(format!(
                                    "Live-Bindungspruefung: {} ungueltiges / ungebundenes Ziel (NIEMALS gruen):",
                                    failed_bindings.len()
                                ))
                                .small()
                                .strong(),
                            );
                            for tbr in failed_bindings.iter().take(6) {
                                let (st_lbl, st_col) =
                                    tolerance_target_validation_badge(tbr.status);
                                let spec_lbl = if !tbr.spec_name.is_empty() {
                                    tbr.spec_name.as_str()
                                } else {
                                    tbr.spec_id.as_deref().unwrap_or("-")
                                };
                                ui.colored_label(
                                    st_col,
                                    RichText::new(format!(
                                        "- [{st_lbl}] {} (Live-Flaechen: {}): {}",
                                        sanitize_ui_text(spec_lbl),
                                        tbr.live_face_count,
                                        sanitize_ui_text(&tbr.detail)
                                    ))
                                    .small(),
                                );
                            }
                        });
                    ui.add_space(5.0);
                }

                if !rep.tolerance_binding_diagnostics.is_empty() {
                    for diag in rep.tolerance_binding_diagnostics.iter().take(4) {
                        ui.colored_label(
                            tk.accent_warning,
                            RichText::new(format!("- {}", sanitize_ui_text(diag))).small(),
                        );
                    }
                    ui.add_space(4.0);
                }

                if rep.overconstraint_detected {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.2_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 6))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(format!(
                                    "UEBERBESTIMMUNG (DOPPELPASSUNG): Aufweiten der engen Hinterfuehrung verbessert P99-Rundlauf um {:.2} um!",
                                    rep.overconstraint_relief_um
                                ))
                                .strong(),
                            );
                        });
                    ui.add_space(5.0);
                }
                if rep.chip_coolant_ingress_risk {
                    Frame::NONE
                        .fill(tk.warning_bg)
                        .stroke(Stroke::new(1.2_f32, tk.accent_warning))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 6))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(format!(
                                    "WARNUNG SPAENE/KSS-RISIKO: Fugenklaffen {:.2} um > {:.1} um (Schrauben-SF {:.2}x)!",
                                    rep.max_joint_gap_opening_um,
                                    state.load_case.max_allowed_gap_um,
                                    rep.bolt_lift_off_safety_factor
                                ))
                                .strong(),
                            );
                        });
                    ui.add_space(5.0);
                }

                egui::Grid::new("ccx_lab_scan_kpi_grid")
                    .striped(true)
                    .spacing([12.0, 4.0])
                    .show(ui, |ui| {
                        ui.strong("Starr Worst-Case vs. Elastisch P99:");
                        ui.label(
                            RichText::new(format!(
                                "{:.2} um vs. {:.2} um (Gewinn {:.1}%)",
                                rep.rigid_worst_case_runout_um,
                                rep.elastic_p99_runout_um,
                                rep.elastic_averaging_gain_pct
                            ))
                            .strong()
                            .color(if scan_is_fresh {
                                tk.accent_info
                            } else {
                                tk.text_muted
                            }),
                        );
                        ui.end_row();

                        ui.strong("Eff. Spannkraft / Fliehkraftverlust:");
                        ui.label(format!(
                            "{:.1} kN radial | Verlust {:.2} kN",
                            rep.effective_radial_clamping_force_n * 1e-3,
                            rep.centrifugal_loss_n * 1e-3
                        ));
                        ui.end_row();

                        ui.strong("Kegel-Traganteil / Reibarbeit:");
                        let bcol = if !rep.geometry_valid || rep.cone_edge_loading_risk {
                            tk.accent_primary
                        } else if scan_is_fresh && !scan_failed_verdict {
                            tk.accent_success
                        } else {
                            tk.text_muted
                        };
                        ui.colored_label(
                            bcol,
                            format!(
                                "{:.1}% {} | {:.0} mJ/Zyklus",
                                rep.cone_contact_bearing_pct,
                                if !rep.geometry_valid {
                                    "(abgelehnt)"
                                } else if rep.cone_edge_loading_risk {
                                    "(Kantentragen)"
                                } else {
                                    "(OK)"
                                },
                                rep.cone_wear_work_mj_per_cycle
                            ),
                        );
                        ui.end_row();

                        ui.strong("Fugenklaffen / Kostenersparnis:");
                        ui.label(format!(
                            "{:.2} um (SF {:.2}x) | Geschaetzte Ersparnis (unverbindlich): {:.0}%",
                            rep.max_joint_gap_opening_um,
                            rep.bolt_lift_off_safety_factor,
                            rep.total_safe_cost_saving_pct
                        ));
                        ui.end_row();
                    });

                ui.add_space(8.0);
                ui.strong(
                    RichText::new("Ampel-Ranking (Hover: Begruendung):").color(tk.text_primary),
                );
                ui.add_space(4.0);

                egui::ScrollArea::horizontal()
                    .id_salt("ccx_scan_ranking_scroll")
                    .show(ui, |ui| {
                        egui::Grid::new("ccx_lab_ranking_grid")
                            .striped(true)
                            .spacing([8.0, 4.0])
                            .show(ui, |ui| {
                                ui.strong("Ampel");
                                ui.strong("Parameter");
                                ui.strong("Herkunft / Ziel");
                                ui.strong("Ist -> Neu");
                                ui.strong("dTIR [um]");
                                ui.strong("Kosten");
                                ui.end_row();

                                for item in &rep.items {
                                    let (badge_txt, badge_col) =
                                        traffic_light_badge(item.traffic_light);
                                    ui.colored_label(
                                        badge_col,
                                        RichText::new(badge_txt).strong().small(),
                                    )
                                    .on_hover_text(sanitize_ui_text(&item.recommendation_de));
                                    ui.label(
                                        RichText::new(sanitize_ui_text(&item.name)).small().strong(),
                                    )
                                    .on_hover_text(sanitize_ui_text(&item.engineering_reason_de));
                                    let matching_tbr = rep.target_binding_reports.iter().find(|r| {
                                        (item.spec_id.is_some() && r.spec_id == item.spec_id)
                                            || (!r.spec_name.is_empty() && r.spec_name == item.name)
                                    });
                                    let target_sum = item
                                        .binding_target
                                        .as_ref()
                                        .map(|t| t.canonical_summary())
                                        .unwrap_or_else(|| "-".into());
                                    if let Some(tbr) =
                                        matching_tbr.filter(|r| !r.is_bound_verified())
                                    {
                                        let (st_lbl, st_col) =
                                            tolerance_target_validation_badge(tbr.status);
                                        ui.colored_label(
                                            st_col,
                                            RichText::new(format!(
                                                "[{st_lbl}] ({})",
                                                sanitize_ui_text(&target_sum)
                                            ))
                                            .small()
                                            .strong(),
                                        )
                                        .on_hover_text(sanitize_ui_text(&tbr.detail));
                                    } else {
                                        let (prov_lbl, prov_col) =
                                            tolerance_provenance_badge(item.provenance);
                                        ui.colored_label(
                                            prov_col,
                                            RichText::new(format!(
                                                "{prov_lbl} ({})",
                                                sanitize_ui_text(&target_sum)
                                            ))
                                            .small(),
                                        );
                                    }
                                    ui.label(
                                        RichText::new(format!(
                                            "{:.4} -> {:.4} {}",
                                            item.current_tol,
                                            item.candidate_wider_tol,
                                            sanitize_ui_text(&item.unit)
                                        ))
                                        .small(),
                                    );
                                    let dtir_col = if item.delta_runout_um < -0.2 {
                                        tk.accent_success
                                    } else if item.delta_runout_um <= 0.6 {
                                        tk.accent_info
                                    } else {
                                        tk.accent_primary
                                    };
                                    ui.colored_label(
                                        dtir_col,
                                        RichText::new(format!("{:+.2}", item.delta_runout_um))
                                            .small()
                                            .strong(),
                                    );
                                    ui.colored_label(
                                        tk.accent_success,
                                        RichText::new(format!(
                                            "-{:.0}%",
                                            item.estimated_cost_saving_pct
                                        ))
                                        .small(),
                                    );
                                    ui.end_row();
                                }
                            });
                    });

                ui.add_space(10.0);
                let disabled_fill = if tk.mode == ThemeMode::Light {
                    CAD_MUTED
                } else {
                    tk.faint_bg
                };
                let disabled_txt = if tk.mode == ThemeMode::Light {
                    Color32::WHITE
                } else {
                    tk.disabled_text
                };
                let apply_enabled = scan_is_fresh && rep.geometry_valid;
                let apply_btn = egui::Button::new(
                    RichText::new("GRUEN/UEBERBESTIMMT im Optimierer pruefen ->")
                        .strong()
                        .color(if apply_enabled {
                            Color32::WHITE
                        } else {
                            disabled_txt
                        }),
                )
                .fill(if apply_enabled {
                    CAD_GREEN
                } else {
                    disabled_fill
                })
                .corner_radius(CornerRadius::same(4));
                if ui.add_enabled(apply_enabled, apply_btn).clicked() {
                    *action = CalculixLabAction::ApplyTolerancesInOptimizer;
                }
            } else {
                ui.label(
                    RichText::new(
                        "Starte links den 360-Grad Toleranz-Scan, um Angst-Toleranzen, elastische Ausmittelung und statische Doppelpassungen zu identifizieren.",
                    )
                    .color(tk.text_muted),
                );
            }
        });
    });
}

fn draw_calculix_solver_tab(
    state: &mut CalculixLabState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    has_solid: bool,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    status_toast: &mut String,
) {
    let tk = active_theme_tokens();
    let probe_busy = state.poll_ccx_probe();
    let verifying_minimal = state.is_ccx_probe_verifying_minimal();
    if probe_busy {
        ui.ctx().request_repaint_after(Duration::from_millis(50));
    }
    let ccx_status = state.ccx_probe_report.as_ref().map(|r| r.status.clone());
    let ccx_exec = state.ccx_execution_probe_report();
    // Strict execution-verified gate: banner-only RunnableVersionCompatible is NEVER treated as
    // runnable or green! Live CalculiX solve requires VerifiedMinimalExecution proof.
    let ccx_runnable = ccx_status
        .as_ref()
        .is_some_and(SolverProbeStatus::is_verified_execution)
        && ccx_exec.is_none_or(CalculixExecutionProbeReport::is_execution_verified);
    let has_asm = assembly_ctx.is_some_and(|(a, _)| !a.components.is_empty());

    // Honest 4-tier CalculiX solver probe banner (NEVER green or runnable from banner-only fake ccx!)
    let (ban_bg, ban_stroke, ban_col, ban_txt, ban_detail) = if verifying_minimal {
        (
            tk.info_bg,
            tk.accent_info,
            tk.accent_info,
            "CalculiX (ccx): Minimaler Solve-Test laeuft im Hintergrund...".to_string(),
            None,
        )
    } else if let Some(exec_rep) =
        ccx_exec.filter(|r| r.tier == CalculixProbeTier::ExecutionProbeFailed)
    {
        let reason = exec_rep
            .diagnostics
            .first()
            .cloned()
            .unwrap_or_else(|| "Minimal-Solve-Ausfuehrung fehlgeschlagen".into());
        (
            tk.error_bg,
            tk.accent_primary,
            tk.accent_primary,
            format!(
                "CalculiX (ccx): ExecutionProbeFailed - Ausfuehrung NICHT verifiziert ({})",
                exec_rep
                    .binary_path
                    .as_ref()
                    .map(|p| p.display().to_string())
                    .unwrap_or_else(|| "-".into())
            ),
            Some(format!(
                "Banner kompatibel: {} | Ausfuehrung verifiziert: false | Ursache: {}",
                exec_rep.version_banner_compatible,
                sanitize_ui_text(&reason)
            )),
        )
    } else {
        match ccx_status.as_ref() {
            None => (
                tk.info_bg,
                tk.accent_info,
                tk.accent_info,
                "CalculiX (ccx): Pruefung laeuft im Hintergrund...".to_string(),
                None,
            ),
            Some(SolverProbeStatus::NotFound) => (
                tk.faint_bg,
                tk.border,
                tk.text_muted,
                "CalculiX (ccx): Nicht gefunden (Export jederzeit moeglich; fuer Live-Rechnung z. B. brew install calculix-ccx)"
                    .to_string(),
                None,
            ),
            Some(SolverProbeStatus::LocatedNotRunnable { path, reason }) => (
                tk.error_bg,
                tk.accent_primary,
                tk.accent_primary,
                format!(
                    "CalculiX (ccx): Gefunden, aber nicht lauffaehig ({})",
                    path.display()
                ),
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
                    "CalculiX (ccx): Lauffaehig & versionskompatibel (Version {}) - noch kein Minimal-Solve verifiziert (Live-Solve gesperrt)",
                    sanitize_ui_text(version_string)
                ),
                Some(format!(
                    "Pfad: {} | Version-Banner allein genuegt NICHT fuer Ausfuehrungsfreigabe",
                    path.display()
                )),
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
                    "CalculiX (ccx): Minimaler Solve-Test verifiziert (Version {}, {} ms)",
                    sanitize_ui_text(version_string),
                    minimal_check_ms
                ),
                Some(format!(
                    "Pfad: {} | Ausfuehrung verifiziert (VerifiedMinimalExecution)",
                    path.display()
                )),
            ),
        }
    };
    Frame::NONE
        .fill(ban_bg)
        .stroke(Stroke::new(1.2_f32, ban_stroke))
        .corner_radius(CornerRadius::same(5))
        .inner_margin(Margin::symmetric(10, 6))
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.vertical(|ui| {
                    ui.colored_label(ban_col, RichText::new(ban_txt).strong().small());
                    if let Some(detail) = ban_detail {
                        ui.label(RichText::new(detail).small().color(tk.text_primary));
                    }
                    if let Some(exec_rep) = state.ccx_exec_probe_report.as_ref() {
                        ui.label(
                            RichText::new(format!(
                                "CCX-Probe-Tier: {:?} | Banner: {} | Ausfuehrung verifiziert: {} | Live-Solve: {}",
                                exec_rep.tier,
                                exec_rep.version_banner_compatible,
                                exec_rep.execution_verified,
                                exec_rep.is_runnable()
                            ))
                            .small()
                            .color(if exec_rep.is_execution_verified() {
                                tk.accent_success
                            } else {
                                tk.accent_primary
                            }),
                        );
                    }
                });
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if ui
                        .add_enabled(
                            !probe_busy,
                            egui::Button::new("CCX-Ausfuehrung neu pruefen").small(),
                        )
                        .clicked()
                    {
                        state.refresh_ccx_verified_async();
                        *status_toast =
                            "CalculiX (ccx) Ausfuehrungs-Verifizierung (Refresh) gestartet..."
                                .into();
                    }
                    if ui
                        .add_enabled(!probe_busy, egui::Button::new("Solver neu pruefen").small())
                        .clicked()
                    {
                        state.refresh_ccx_probe_async();
                        *status_toast =
                            "CalculiX (ccx) Solver-Pruefung im Hintergrund gestartet...".into();
                    }
                    if matches!(
                        ccx_status,
                        Some(SolverProbeStatus::RunnableVersionCompatible { .. })
                    ) && ui
                        .add_enabled(
                            !probe_busy,
                            egui::Button::new("Minimal-Solve verifizieren").small(),
                        )
                        .clicked()
                    {
                        state.verify_ccx_minimal_solve_async();
                        *status_toast =
                            "Minimaler CalculiX-Solve-Test im Hintergrund gestartet...".into();
                    }
                });
            });
        });

    ui.add_space(10.0);

    ui.columns(2, |cols| {
        // Left Column: Export Mode + Settings + Export & Live Solve Buttons
        studio_card(&mut cols[0], "CalculiX (.inp) Deck & Live-Solver", |ui| {
            ui.strong("Export-Modus:");
            ui.add_space(3.0);
            ui.horizontal_wrapped(|ui| {
                ui.selectable_value(
                    &mut state.export_mode,
                    CalculixExportMode::SinglePart,
                    "Einzelteil (.inp)",
                );
                let asm_lbl = match assembly_ctx {
                    Some((a, _)) if !a.components.is_empty() => format!(
                        "Mehrkoerper-Baugruppe ({} Komp., 2-Koerper Kontakt)",
                        a.components.len()
                    ),
                    _ => "Mehrkoerper-Baugruppe (keine aktiv)".to_string(),
                };
                ui.add_enabled(
                    has_asm,
                    egui::SelectableLabel::new(
                        state.export_mode == CalculixExportMode::MultiBodyAssembly,
                        asm_lbl,
                    ),
                )
                .clicked()
                .then(|| state.export_mode = CalculixExportMode::MultiBodyAssembly);
            });
            if state.export_mode == CalculixExportMode::MultiBodyAssembly && !has_asm {
                state.export_mode = CalculixExportMode::SinglePart;
            }

            ui.add_space(8.0);
            egui::Grid::new("ccx_export_cfg_grid")
                .num_columns(2)
                .spacing([12.0, 5.0])
                .show(ui, |ui| {
                    ui.label("Netzfeinheit (4..16):");
                    ui.add(egui::Slider::new(&mut state.ccx_cfg.grid_resolution, 4..=16));
                    ui.end_row();

                    ui.label("Solver-Timeout:");
                    ui.add(
                        egui::DragValue::new(&mut state.solver_timeout_secs)
                            .speed(5.0)
                            .range(15..=600)
                            .suffix(" s"),
                    );
                    ui.end_row();
                });

            ui.add_space(4.0);
            ui.checkbox(
                &mut state.ccx_cfg.auto_defeature,
                "Auto-Defeaturing vor Vernetzung",
            );
            ui.checkbox(
                &mut state.ccx_cfg.include_bolt_pretension,
                "1D B31 Schraubenvorspannung (*PRE-TENSION SECTION)",
            );
            if state.export_mode == CalculixExportMode::MultiBodyAssembly {
                ui.checkbox(
                    &mut state.ccx_cfg.include_contact_pair,
                    "2-Koerper Surface-to-Surface Kontakt (*CONTACT PAIR)",
                );
            }
            ui.checkbox(
                &mut state.ccx_cfg.include_centrifugal,
                "Fliehkraft (*DLOAD CENTRIF)",
            );

            ui.add_space(10.0);
            let can_run = match state.export_mode {
                CalculixExportMode::SinglePart => has_solid,
                CalculixExportMode::MultiBodyAssembly => has_asm,
            };

            ui.horizontal_wrapped(|ui| {
                let exp_btn = egui::Button::new(
                    RichText::new("CalculiX .inp exportieren...")
                        .strong()
                        .color(Color32::WHITE),
                )
                .fill(tk.info_button_fill)
                .corner_radius(CornerRadius::same(4));
                if ui.add_enabled(can_run, exp_btn).clicked() {
                    state.ccx_cfg.defeature_config = state.defeature_cfg.clone();
                    let default_fname = match state.export_mode {
                        CalculixExportMode::SinglePart => format!("{}_ccx.inp", doc.name),
                        CalculixExportMode::MultiBodyAssembly => assembly_ctx
                            .map(|(a, _)| format!("{}_assembly_ccx.inp", a.name))
                            .unwrap_or_else(|| "assembly_ccx.inp".to_string()),
                    };
                    if let Some(path) = rfd::FileDialog::new()
                        .set_file_name(&default_fname)
                        .add_filter("CalculiX Input Deck", &["inp"])
                        .save_file()
                    {
                        run_export_and_validate(state, doc, assembly_ctx, &path, status_toast);
                    }
                }

                if ccx_runnable {
                    let solve_btn = egui::Button::new(
                        RichText::new("Live mit CalculiX (ccx) rechnen")
                            .strong()
                            .color(Color32::WHITE),
                    )
                    .fill(tk.selection_fill)
                    .corner_radius(CornerRadius::same(4));
                    if ui.add_enabled(can_run, solve_btn).clicked() {
                        run_live_calculix_solve(state, doc, assembly_ctx, status_toast);
                    }
                } else {
                    ui.label(
                        RichText::new(
                            "Live-Solve gesperrt bis CalculiX-Minimal-Solve verifiziert ist.",
                        )
                        .small()
                        .color(tk.text_muted),
                    );
                }
            });
        });

        // Right Column: Export/Validation Scorecard + Real .frd Live Results
        studio_card(
            &mut cols[1],
            "CalculiX Validierung & Live-Ergebnisse (.frd)",
            |ui| {
                if let Some(ref err) = state.last_ccx_error {
                    Frame::NONE
                        .fill(tk.error_bg)
                        .stroke(Stroke::new(1.2_f32, tk.accent_primary))
                        .corner_radius(CornerRadius::same(4))
                        .inner_margin(Margin::symmetric(8, 6))
                        .show(ui, |ui| {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(sanitize_ui_text(err)).strong().small(),
                            );
                        });
                    ui.add_space(6.0);
                }

                if let Some(ref rep) = state.last_ccx_report {
                    ui.strong(RichText::new("Letzter .inp Export:").color(tk.text_primary));
                    egui::Grid::new("ccx_export_report_grid")
                        .striped(true)
                        .spacing([12.0, 4.0])
                        .show(ui, |ui| {
                            ui.strong("Datei:");
                            ui.label(RichText::new(&rep.output_path).small());
                            ui.end_row();
                            ui.strong("Netz / Elemente:");
                            ui.label(format!(
                                "{} Knoten | {} Elemente | {} B31-Schrauben | {} Kontaktpaare",
                                rep.node_count,
                                rep.element_count,
                                rep.bolt_pretension_sections,
                                rep.contact_pairs_count
                            ));
                            ui.end_row();
                            if !rep.body_bc_summary.is_empty() {
                                ui.strong("Koerper-Lagerung:");
                                ui.label(
                                    RichText::new(sanitize_ui_text(&rep.body_bc_summary.join(" | ")))
                                        .small()
                                        .color(tk.text_muted),
                                );
                                ui.end_row();
                            }
                            ui.strong("Vernetzer / Groesse:");
                            ui.label(format!(
                                "{} ({:.1} KB)",
                                rep.mesher_used,
                                rep.file_size_bytes as f64 / 1024.0
                            ));
                            ui.end_row();
                            if let Some(ref val_errs) = state.last_ccx_validation_errors {
                                ui.strong("Deck-Validierung:");
                                if val_errs.is_empty() {
                                    ui.colored_label(
                                        tk.accent_success,
                                        RichText::new("OK: 0 Fehler (ccx-konform)").strong(),
                                    );
                                } else {
                                    ui.colored_label(
                                        tk.accent_primary,
                                        RichText::new(format!("FAIL: {} Fehler", val_errs.len()))
                                            .strong(),
                                    );
                                }
                                ui.end_row();
                            }
                        });
                    if let Some(ref val_errs) = state.last_ccx_validation_errors {
                        for ve in val_errs.iter().take(6) {
                            ui.colored_label(
                                tk.accent_primary,
                                RichText::new(format!("- {ve}")).small(),
                            );
                        }
                    }
                    ui.add_space(10.0);
                    ui.separator();
                    ui.add_space(6.0);
                }

                if let Some(ref solve) = state.last_ccx_solve {
                    let (conv_txt, conv_col) = if solve.converged {
                        ("KONVERGIERT (OK)", tk.accent_success)
                    } else {
                        ("NICHT KONVERGIERT (FAIL)", tk.accent_primary)
                    };
                    ui.horizontal_wrapped(|ui| {
                        ui.strong(
                            RichText::new("Live CalculiX (.frd) Auswertung:")
                                .color(tk.text_primary),
                        );
                        ui.colored_label(conv_col, RichText::new(conv_txt).strong());
                    });
                    ui.add_space(4.0);

                    egui::Grid::new("ccx_live_solve_grid")
                        .striped(true)
                        .spacing([14.0, 5.0])
                        .show(ui, |ui| {
                            ui.strong("Exit-Code / Laufzeit:");
                            ui.label(format!(
                                "Exit {} | {:.2} s ({} Knoten, {} Elem.)",
                                solve.exit_code,
                                solve.elapsed_s,
                                solve.node_count,
                                solve.element_count
                            ));
                            ui.end_row();

                            ui.strong("Max. Verschiebung:");
                            ui.label(
                                RichText::new(format!("{:.4} mm", solve.max_displacement_mm))
                                    .strong(),
                            );
                            ui.end_row();

                            ui.strong("Radial-Rundlauf TIR:");
                            ui.colored_label(
                                tk.accent_info,
                                RichText::new(format!("{:.2} um", solve.max_radial_tir_um))
                                    .strong(),
                            );
                            ui.end_row();

                            ui.strong("Max. Von Mises Spannung:");
                            ui.label(
                                RichText::new(format!("{:.1} MPa", solve.max_von_mises_mpa))
                                    .strong(),
                            );
                            ui.end_row();

                            ui.strong("Max. Kontaktpressung:");
                            ui.label(format!("{:.1} MPa", solve.max_contact_pressure_mpa));
                            ui.end_row();

                            ui.strong("Max. Klaffen (Gap):");
                            let gap_col = if solve.max_gap_opening_um > 5.0 {
                                tk.accent_primary
                            } else {
                                tk.accent_success
                            };
                            ui.colored_label(
                                gap_col,
                                RichText::new(format!("{:.2} um", solve.max_gap_opening_um))
                                    .strong(),
                            );
                            ui.end_row();
                        });

                    if !solve.warnings.is_empty() {
                        ui.add_space(6.0);
                        egui::CollapsingHeader::new(
                            RichText::new(format!("CalculiX Warnungen ({})", solve.warnings.len()))
                                .small()
                                .color(tk.accent_warning),
                        )
                        .show(ui, |ui| {
                            for w in solve.warnings.iter().take(15) {
                                ui.label(RichText::new(w).small().color(tk.accent_warning));
                            }
                        });
                    }
                    if !solve.stdout_tail.trim().is_empty() {
                        egui::CollapsingHeader::new(
                            RichText::new("Solver-Protokoll (stdout)").small(),
                        )
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(&solve.stdout_tail)
                                    .monospace()
                                    .small()
                                    .color(tk.text_muted),
                            );
                        });
                    }
                } else if state.last_ccx_report.is_none() && state.last_ccx_error.is_none() {
                    ui.label(
                        RichText::new(
                            "Exportiere ein solver-konformes CalculiX .inp Deck oder starte direkt eine Live-Rechnung mit ccx.",
                        )
                        .color(tk.text_muted),
                    );
                }
            },
        );
    });
}

fn run_export_and_validate(
    state: &mut CalculixLabState,
    doc: &PartDocument,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    out_path: &Path,
    status_toast: &mut String,
) -> bool {
    let res = match state.export_mode {
        CalculixExportMode::SinglePart => {
            export_calculix_inp(doc, &state.load_case, &state.ccx_cfg, out_path)
        }
        CalculixExportMode::MultiBodyAssembly => {
            if let Some((asm, _)) = assembly_ctx {
                export_assembly_calculix_inp(asm, &state.load_case, &state.ccx_cfg, out_path)
            } else {
                export_calculix_inp(doc, &state.load_case, &state.ccx_cfg, out_path)
            }
        }
    };
    match res {
        Ok(rep) => {
            let val_errs = std::fs::read_to_string(out_path)
                .map(|txt| validate_calculix_inp(&txt))
                .unwrap_or_else(|e| vec![format!("Deck konnte nicht geprueft werden: {e}")]);
            *status_toast = format!(
                "CalculiX .inp exportiert: {} Knoten, {} Elem. | Validierung: {} Fehler",
                rep.node_count,
                rep.element_count,
                val_errs.len()
            );
            state.last_ccx_report = Some(rep);
            state.last_ccx_validation_errors = Some(val_errs);
            state.last_ccx_error = None;
            true
        }
        Err(e) => {
            let msg = format!("CalculiX .inp Export fehlgeschlagen: {e}");
            *status_toast = msg.clone();
            state.last_ccx_error = Some(msg);
            false
        }
    }
}

fn run_live_calculix_solve(
    state: &mut CalculixLabState,
    doc: &PartDocument,
    assembly_ctx: Option<(&AssemblyDocument, Option<&AssemblyBuildOutput>)>,
    status_toast: &mut String,
) {
    state.ccx_cfg.defeature_config = state.defeature_cfg.clone();
    let temp_dir = match LabTempDir::new("ccx_job") {
        Ok(d) => Arc::new(d),
        Err(e) => {
            let msg = format!("CalculiX Temp-Ordner konnte nicht angelegt werden: {e}");
            *status_toast = msg.clone();
            state.last_ccx_error = Some(msg);
            return;
        }
    };
    let inp_path = temp_dir.path().join("hainbuch_live.inp");
    state.live_temp_dir = Some(temp_dir);

    if !run_export_and_validate(state, doc, assembly_ctx, &inp_path, status_toast) {
        return;
    }

    match run_calculix_solver(&inp_path, state.solver_timeout_secs) {
        Ok(solve) => {
            *status_toast = format!(
                "CalculiX (ccx) fertig: {} | u_max={:.4} mm | TIR={:.2} um | s_vM={:.1} MPa ({:.1} s)",
                if solve.converged { "OK" } else { "WARN" },
                solve.max_displacement_mm,
                solve.max_radial_tir_um,
                solve.max_von_mises_mpa,
                solve.elapsed_s
            );
            state.last_ccx_solve = Some(solve);
            state.last_ccx_error = None;
        }
        Err(e) => {
            let msg = format!("CalculiX Live-Solver Fehler: {e}");
            *status_toast = msg.clone();
            state.last_ccx_error = Some(msg);
        }
    }
}

fn draw_clamping_force_curve_tab(
    state: &mut CalculixLabState,
    ui: &mut egui::Ui,
    doc: &PartDocument,
    status_toast: &mut String,
) {
    let tk = active_theme_tokens();
    state.clamping_cfg.chuck_material = doc.material;
    ui.columns(2, |cols| {
        studio_card(&mut cols[0], "Nichtlineare Spannkraft- & Werkstueck-Parameter", |ui| {
            egui::Grid::new("clamping_curve_inputs")
                .num_columns(2)
                .spacing([10.0, 4.0])
                .show(ui, |ui| {
                    ui.label("Zugkraft F_ax:");
                    ui.add(
                        egui::DragValue::new(&mut state.clamping_cfg.axial_draw_force_n)
                            .speed(500.0)
                            .range(1_000.0..=250_000.0)
                            .suffix(" N"),
                    );
                    ui.end_row();

                    ui.label("Keilwinkel (Halbwinkel):");
                    ui.add(
                        egui::DragValue::new(&mut state.clamping_cfg.cone_half_angle_deg)
                            .speed(0.25)
                            .range(2.0..=40.0)
                            .suffix(" deg"),
                    );
                    ui.end_row();

                    ui.label("Reibwert Kegel / Werkstueck:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.cone_friction_mu)
                                .speed(0.01)
                                .range(0.0..=0.5),
                        );
                        ui.label("/");
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.workpiece_friction_mu)
                                .speed(0.01)
                                .range(0.02..=0.6),
                        );
                    });
                    ui.end_row();

                    ui.label("Werkstueck OD / ID (Rohr):");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.workpiece_od_mm)
                                .speed(0.5)
                                .range(4.0..=300.0)
                                .suffix(" mm"),
                        );
                        ui.label("/");
                        let max_id = (state.clamping_cfg.workpiece_od_mm - 0.5).max(0.0);
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.workpiece_id_mm)
                                .speed(0.5)
                                .range(0.0..=max_id)
                                .suffix(" mm"),
                        );
                    });
                    ui.end_row();

                    ui.label("Werkstueck-Material:");
                    egui::ComboBox::from_id_salt("clamping_wp_mat")
                        .selected_text(sanitize_ui_text(state.clamping_cfg.workpiece_material.name()))
                        .show_ui(ui, |ui| {
                            for m in MaterialKind::ALL {
                                ui.selectable_value(
                                    &mut state.clamping_cfg.workpiece_material,
                                    m,
                                    sanitize_ui_text(m.name()),
                                );
                            }
                        });
                    ui.end_row();

                    ui.label("Schnittmoment / Temperatur dT:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.cutting_torque_nm)
                                .speed(5.0)
                                .range(0.0..=5_000.0)
                                .suffix(" Nm"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.delta_temp_c)
                                .speed(1.0)
                                .range(-60.0..=150.0)
                                .suffix(" K"),
                        );
                    });
                    ui.end_row();

                    ui.label("Betriebs- / Max-Drehzahl:");
                    ui.horizontal(|ui| {
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.operating_rpm)
                                .speed(100.0)
                                .range(0.0..=30_000.0)
                                .suffix(" rpm"),
                        );
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.max_rpm)
                                .speed(250.0)
                                .range(1_000.0..=40_000.0)
                                .suffix(" rpm"),
                        );
                    });
                    ui.end_row();

                    ui.label("Hersteller-Limit / Reib-Unsich.:");
                    ui.horizontal(|ui| {
                        let mut has_mfr = state.clamping_cfg.manufacturer_max_rpm.is_some();
                        if ui.checkbox(&mut has_mfr, "n_max").changed() {
                            state.clamping_cfg.manufacturer_max_rpm = if has_mfr {
                                Some(state.clamping_cfg.max_rpm.min(8_000.0))
                            } else {
                                None
                            };
                        }
                        if let Some(ref mut mfr_rpm) = state.clamping_cfg.manufacturer_max_rpm {
                            ui.add(
                                egui::DragValue::new(mfr_rpm)
                                    .speed(100.0)
                                    .range(500.0..=40_000.0)
                                    .suffix(" rpm"),
                            );
                        }
                        ui.add(
                            egui::DragValue::new(&mut state.clamping_cfg.friction_uncertainty_pct)
                                .prefix("+/-")
                                .speed(1.0)
                                .range(0.0..=75.0)
                                .suffix(" %"),
                        );
                    });
                    ui.end_row();
                });

            ui.add_space(8.0);
            if ui
                .button(
                    RichText::new("Spannkraft-Kurve berechnen")
                        .strong()
                        .color(tk.text_primary),
                )
                .clicked()
            {
                match analyze_clamping_system(&state.clamping_cfg) {
                    Ok(rep) => {
                        *status_toast = sanitize_ui_text(&rep.summary_de);
                        state.clamping_report = Some(rep);
                        state.clamping_error = None;
                    }
                    Err(e) => {
                        state.clamping_error = Some(sanitize_ui_text(&e));
                        state.clamping_report = None;
                    }
                }
            }
            if let Some(ref err) = state.clamping_error {
                ui.colored_label(tk.accent_primary, RichText::new(err).small());
            }
        });

        studio_card(&mut cols[1], "Spannkraft-Scorecard & Drehzahlkurve", |ui| {
            if let Some(ref rep) = state.clamping_report {
                let col = match rep.verdict {
                    ClampingVerdict::Pass => tk.accent_success,
                    ClampingVerdict::Fail => tk.accent_primary,
                    ClampingVerdict::NotVerified => tk.accent_warning,
                };
                ui.colored_label(
                    col,
                    RichText::new(sanitize_ui_text(&rep.summary_de)).strong().small(),
                );
                ui.add_space(6.0);
                egui::Grid::new("clamping_kpi_grid")
                    .num_columns(2)
                    .spacing([12.0, 3.0])
                    .show(ui, |ui| {
                        ui.label("Keiluebersetzung / Wirkungsgrad:");
                        ui.strong(format!(
                            "{:.2}x ({:.1}%)",
                            rep.wedge_amplification_ratio, rep.wedge_efficiency_pct
                        ));
                        ui.end_row();

                        ui.label("Thermischer Kraftshift:");
                        ui.label(format!(
                            "{:+.0} N ({:+.2} um)",
                            rep.thermal_radial_shift_n, rep.thermal_radial_interference_um
                        ));
                        ui.end_row();

                        ui.label("Lame-Einfall OD / Bohrung:");
                        ui.label(format!(
                            "{:.2} um / {:.2} um (sigma_vM={:.1} MPa)",
                            rep.operating_point.workpiece_outer_collapse_um,
                            rep.operating_point.workpiece_bore_collapse_um,
                            rep.operating_point.workpiece_von_mises_mpa
                        ));
                        ui.end_row();

                        ui.label("Sicherheit Grip (konserv.) / Crush:");
                        let sf_col = if rep.operating_point.conservative_grip_safety_factor
                            >= state.clamping_cfg.min_safety_factor
                            && rep.operating_point.crush_safety_factor >= 1.25
                        {
                            tk.accent_success
                        } else {
                            tk.accent_primary
                        };
                        ui.colored_label(
                            sf_col,
                            RichText::new(format!(
                                "S_grip_kons={:.2} | S_crush={:.2}",
                                rep.operating_point.conservative_grip_safety_factor,
                                rep.operating_point.crush_safety_factor
                            ))
                            .strong(),
                        );
                        ui.end_row();

                        ui.label("Futter-Aufweitung / Seriensteifigk.:");
                        ui.label(format!(
                            "{:.2} um | {:.0} N/mm",
                            rep.operating_point.chuck_radial_expansion_um,
                            rep.series_radial_stiffness_n_mm
                        ));
                        ui.end_row();

                        ui.label("Geschaetztes Grifflimit / Nulldurchgang:");
                        ui.strong(format!(
                            "{:.0} rpm / {:.0} rpm",
                            rep.estimated_grip_limit_rpm, rep.zero_force_rpm
                        ));
                        ui.end_row();

                        ui.label("Betriebsfenster / Begrenzer:");
                        let env_str = match (
                            rep.operating_envelope.min_safe_rpm,
                            rep.operating_envelope.max_safe_envelope_rpm,
                        ) {
                            (Some(lo), Some(hi)) => format!(
                                "{lo:.0}..{hi:.0} rpm ({})",
                                sanitize_ui_text(&rep.operating_envelope.limiting_factor)
                            ),
                            _ => sanitize_ui_text(&rep.operating_envelope.limiting_factor),
                        };
                        ui.label(env_str);
                        ui.end_row();
                    });

                for w in &rep.warnings {
                    ui.colored_label(
                        tk.accent_warning,
                        RichText::new(format!("- {}", sanitize_ui_text(w))).small(),
                    );
                }
                ui.add_space(4.0);
                ui.label(
                    RichText::new(sanitize_ui_text(&rep.operating_envelope.disclaimer_de))
                        .small()
                        .color(tk.text_muted),
                );
            } else {
                ui.label(
                    RichText::new("Klicken Sie auf 'Spannkraft-Kurve berechnen', um Fliehkraftverlust, Lame-Rohrverformung und sichere Grenzdrehzahl zu pruefen.")
                        .color(tk.text_muted),
                );
            }
        });
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn calculix_lab_badges_merge_and_headless_smoke() {
        for tl in [
            TrafficLight::GreenLoosen,
            TrafficLight::YellowControlDirection,
            TrafficLight::RedKeepTight,
            TrafficLight::RedOverconstrained,
        ] {
            let (lbl, _) = traffic_light_badge(tl);
            assert!(lbl.is_ascii());
        }

        let mut user_lc = ScanLoadCase {
            axial_draw_force_n: 55_000.0,
            spindle_rpm: 8_000.0,
            target_max_runout_um: 6.0,
            ..Default::default()
        };
        let inferred = ScanLoadCase {
            axial_draw_force_n: 40_000.0,
            segment_count: 6,
            workpiece_dia_mm: 52.0,
            cone_contact_length_mm: 48.0,
            ..Default::default()
        };
        merge_assembly_geometry_into_load_case(&mut user_lc, &inferred);
        assert!((user_lc.axial_draw_force_n - 55_000.0).abs() < 1e-9);
        assert_eq!(user_lc.segment_count, 6);

        let doc = PartDocument::sample_hainbuch_flange();
        let out = doc.rebuild(0.3);
        let mut state = CalculixLabState::default();
        let (_def, def_rep) = defeature_for_simulation(&doc, &state.defeature_cfg, false);
        state.defeature_report = Some(def_rep);
        let _ = state.run_tolerance_scan(&doc, out.solid.as_ref(), None);
        state.clamping_report = analyze_clamping_system(&state.clamping_cfg).ok();
        assert!(state.latest_joint_gap_um().is_some());

        let ctx = egui::Context::default();
        let mut toast = String::new();
        for tab in [
            CalculixSubTab::ToleranceScan360,
            CalculixSubTab::CalculixSolver,
            CalculixSubTab::ClampingForceCurve,
        ] {
            state.active_tab = tab;
            let _ = ctx.run(egui::RawInput::default(), |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| {
                    let act =
                        ui_calculix_lab(&mut state, ui, &doc, out.solid.as_ref(), None, &mut toast);
                    assert_eq!(act, CalculixLabAction::None);
                });
            });
        }
    }

    #[test]
    fn c19c10_calculix_gui_missed_runout_and_empty_part_paint_red_fail() {
        use crate::ui::theme::{set_active_theme_mode, ThemeMode, ThemeTokens};

        fn collect_colored_texts(out: &egui::FullOutput) -> Vec<(String, Color32)> {
            fn walk(shape: &egui::epaint::Shape, acc: &mut Vec<(String, Color32)>) {
                match shape {
                    egui::epaint::Shape::Text(ts) => {
                        let col = ts
                            .override_text_color
                            .or_else(|| {
                                ts.galley
                                    .job
                                    .sections
                                    .first()
                                    .map(|s| s.format.color)
                                    .filter(|c| *c != Color32::PLACEHOLDER)
                            })
                            .unwrap_or(ts.fallback_color);
                        acc.push((ts.galley.text().to_string(), col));
                    }
                    egui::epaint::Shape::Vec(v) => {
                        for s in v {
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

        set_active_theme_mode(ThemeMode::Light);
        let tk = ThemeTokens::for_mode(ThemeMode::Light);

        // 1. Empty 0-feature part -> RED rejected banner, ZERO green PASS!
        {
            let empty_doc = PartDocument::empty("C19C10_EmptyPart");
            let mut state = CalculixLabState {
                active_tab: CalculixSubTab::ToleranceScan360,
                ..Default::default()
            };
            let rep = state.run_tolerance_scan(&empty_doc, None, None);
            assert!(!rep.geometry_valid);
            assert_eq!(rep.overall_verdict, OverallEngineeringVerdict::Fail);
            assert!(!rep.passed);

            let ctx = egui::Context::default();
            let mut toast = String::new();
            let out = ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::Vec2::new(1280.0, 1400.0),
                    )),
                    ..Default::default()
                },
                |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        let _ = ui_calculix_lab(&mut state, ui, &empty_doc, None, None, &mut toast);
                    });
                },
            );
            let texts = collect_colored_texts(&out);
            assert!(
                texts.iter().any(|(t, c)| {
                    *c == tk.accent_primary && t.contains("ABGELEHNT / UNGUELTIGE GEOMETRIE")
                }),
                "Empty part must paint RED rejected geometry banner: {texts:?}"
            );
            assert!(
                !texts
                    .iter()
                    .any(|(t, c)| *c == tk.accent_success && t.contains("PASS")),
                "Empty part must NEVER paint green PASS: {texts:?}"
            );
        }

        // 2. Missed runout target (target = 5.0 um on sample_hainbuch_flange -> P99 > 5.0 um)
        //    -> RED FAIL 'Rundlauf-Ziel verfehlt' banner, ZERO green PASS!
        {
            let doc = PartDocument::sample_hainbuch_flange();
            let out_build = doc.rebuild(0.3);
            let mut state = CalculixLabState {
                active_tab: CalculixSubTab::ToleranceScan360,
                ..Default::default()
            };
            state.load_case.target_max_runout_um = 5.0;
            let rep = state.run_tolerance_scan(&doc, out_build.solid.as_ref(), None);
            assert!(rep.geometry_valid);
            assert!(!rep.target_runout_met);
            assert_eq!(rep.overall_verdict, OverallEngineeringVerdict::Fail);
            assert!(!rep.passed);

            let ctx = egui::Context::default();
            let mut toast = String::new();
            let out = ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::Vec2::new(1280.0, 1400.0),
                    )),
                    ..Default::default()
                },
                |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        let _ = ui_calculix_lab(
                            &mut state,
                            ui,
                            &doc,
                            out_build.solid.as_ref(),
                            None,
                            &mut toast,
                        );
                    });
                },
            );
            let texts = collect_colored_texts(&out);
            assert!(
                texts.iter().any(|(t, c)| {
                    *c == tk.accent_primary && t.contains("FAIL — Rundlauf-Ziel verfehlt")
                }),
                "Missed runout target must paint RED 'FAIL — Rundlauf-Ziel verfehlt': {texts:?}"
            );
            assert!(
                !texts
                    .iter()
                    .any(|(t, c)| *c == tk.accent_success && t.contains("PASS")),
                "Missed runout target must NEVER paint green PASS: {texts:?}"
            );
        }

        // 3. Positive control: achievable target = 25.0 um -> target_runout_met == true, no FAIL!
        {
            let doc = PartDocument::sample_hainbuch_flange();
            let out_build = doc.rebuild(0.3);
            let mut state = CalculixLabState {
                active_tab: CalculixSubTab::ToleranceScan360,
                ..Default::default()
            };
            state.load_case.target_max_runout_um = 25.0;
            let rep = state.run_tolerance_scan(&doc, out_build.solid.as_ref(), None);
            assert!(rep.geometry_valid);
            assert!(rep.target_runout_met);
            assert_ne!(rep.overall_verdict, OverallEngineeringVerdict::Fail);

            let ctx = egui::Context::default();
            let mut toast = String::new();
            let out = ctx.run(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::Vec2::new(1280.0, 1400.0),
                    )),
                    ..Default::default()
                },
                |ctx| {
                    egui::CentralPanel::default().show(ctx, |ui| {
                        let _ = ui_calculix_lab(
                            &mut state,
                            ui,
                            &doc,
                            out_build.solid.as_ref(),
                            None,
                            &mut toast,
                        );
                    });
                },
            );
            let texts = collect_colored_texts(&out);
            assert!(
                !texts
                    .iter()
                    .any(|(t, _)| t.contains("FAIL — Rundlauf-Ziel verfehlt")),
                "Achievable target must NOT paint missed-runout FAIL banner: {texts:?}"
            );
        }
    }
}
