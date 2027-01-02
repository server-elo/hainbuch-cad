//! Stateful transactional CAD session providing 36 typed, schema-driven tools for AI agents
//! (via MCP `hainbuch-mcp` or headless JSON CLI `hainbuch-cli`).

use crate::render::{encode_base64, render_part_png_detailed, RenderOptions, RenderViewPreset};
use hainbuch_core::assembly::{
    run_motion_study, AssemblyBuildOutput, AssemblyDocument, ComponentSource, MateAnchor, MateAxis,
    MateKind, MotionKind,
};
use hainbuch_core::cam::{
    compute_cam_build_identity, generate_cam_program_with_identity, validate_cam_export_safety,
    write_verified_cam_gcode_file, CamConfig, CamVerificationStatus, PostProcessor,
};
use hainbuch_core::design_table::{export_configurations_csv, import_configurations_csv};
use hainbuch_core::drawing::{
    compute_drawing_fingerprint, compute_part_model_fingerprint, export_drawing_dxf,
    export_drawing_pdf, generate_assembly_drawing, generate_drawing,
    partition_model_vs_drawing_pmi, render_drawing_svg, AuxiliaryViewSpec, DatumTag,
    DetailViewSpec, DrawingDocument, DrawingStateIdentity, GdtCallout, GdtSymbol, ManualDimension,
    ManualDimensionKind, SheetOrientation, SheetSize,
};
use hainbuch_core::featureworks::recognize_brep_features_with_provenance;
use hainbuch_core::fem::{
    evaluate_combined_modal_campbell_verdict, resolve_gmsh_solver_report,
    validate_opt_fem_grid_resolution, validate_opt_modal_num_modes, BoundarySide,
    BucklingFemConfig, ElastoplasticFemConfig, FemConfig, FemMesherKind, FemSolveSnapshot,
    FemStatus, ModalFemConfig, MultiBodyContactFemConfig, MultiBodyContactSnapshot,
    MultiPhysicsReleaseClassification, NlgeomFemConfig, ThermalFemConfig,
    ThermoMechanicalFemConfig,
};
use hainbuch_core::library::{builtin_library, insert_library_item};
use hainbuch_core::metrology::{
    compute_balancing_report, compute_tolerance_stackup, inspect_brep_metrology_adaptive_with_tnp,
    iso2768_angular_limit_deg, iso2768_chamfer_radius_limit_mm, iso2768_flatness_straightness_mm,
    iso2768_linear_limit_mm, iso2768_perpendicularity_mm, iso2768_runout_mm, iso2768_symmetry_mm,
    BalancingAxis, Iso1940Grade, Iso2768GeomClass, Iso2768LinearClass, ToleranceChainLink,
};
use hainbuch_core::openfoam::{
    confirm_coolant_passages_for_part, evaluate_openfoam_for_part, export_openfoam_case,
    find_openfoam_binary, infer_openfoam_config_from_part, run_openfoam_workflow_for_part,
    CoolantFluid, OpenFoamConfig, OpenFoamOverallVerdict, OpenFoamSolverOutcome,
};
use hainbuch_core::optimizer::{
    apply_kss_flush_channels, apply_material_and_parameters,
    apply_tolerance_optimization_plan_confirmed, apply_tolerance_optimizations,
    auto_balance_part_verified, capture_engineering_snapshot,
    plan_tolerance_optimizations_with_build, AutoBalanceConfig, BalancingOptimizationReport,
    ToleranceOptimizationPlan, ToleranceOptimizationPolicy,
};
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::rotordynamics::{
    validate_campbell_rpm_inputs, CAMPBELL_MAX_PHYSICAL_OPERATING_RPM,
    CAMPBELL_MAX_PHYSICAL_SEARCH_RPM,
};
use hainbuch_core::sheet_metal::{
    compute_flat_pattern, export_flat_pattern_dxf, export_flat_pattern_svg, BendDirection,
    EdgeFlangeSpec, FlangeEdge, SheetHemSpec, SheetHoleSpec, SheetJogSpec, SheetMetalParams,
    SheetMetalPart,
};
use hainbuch_core::tolerance_scan::{
    default_part_monte_carlo_config, defeature_for_simulation, detect_calculix_solver_verified,
    export_assembly_calculix_inp, export_calculix_inp, infer_scan_params_from_assembly,
    infer_scan_params_from_part, refresh_calculix_solver_verified,
    run_3d_monte_carlo_for_assembly_checked, run_3d_monte_carlo_for_part_checked,
    run_assembly_tolerance_scan_bound_checked, run_calculix_solver,
    run_tolerance_scan_with_context_checked, validate_assembly_geometry_for_tolerance_scan,
    validate_calculix_inp, validate_part_geometry_for_tolerance_scan, CalculixExportConfig,
    CalculixExportReport, CalculixProbeTier, DefeatureConfig, ScanLoadCase, ToleranceParameterSpec,
    ToleranceScanIdentity, ToleranceSpecProvenance, ToleranceTargetBindingReport,
    TOLERANCE_GEOMETRY_INVALID_CODE,
};
use hainbuch_core::toolbox::{generate_toolbox_part_document, list_toolbox_catalog, ToolboxSpec};
use hainbuch_core::verify::{DfmVerdictSummary, OverallEngineeringVerdict, PmiVerificationScope};
use hainbuch_core::{
    assess_neutral_export_loss, assess_neutral_import_loss, export_step_with_semantic_material,
    lookup_thread_spec, validate_export_format_extension, BasePlane, BooleanOp,
    CanonicalExportFormat, DependencyGraph, DiagCode, EdgeSignature, FaceSignature,
    FeatureDiagnostic, FeatureId, FeatureKind, KnurlPattern, LinkedCadSourceAuditReport,
    MaterialAssignmentStatus, MaterialKind, NeutralInterchangeLossReport, PartDocument, PlaneRef,
    ProjectedCurve2D, RebuildCache, RebuildOutput, RefPlaneDef, Severity, Sketch3D, SurfaceKind,
    UndoHistory,
};
use hainbuch_sketch::{EntityId, ProjectedInput2D, Sketch2D, SketchConstraint, SketchEntity};
use serde_json::{json, Value};
use std::collections::HashSet;
use std::path::{Component, Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{SystemTime, UNIX_EPOCH};

static SESSION_TEMP_COUNTER: AtomicU64 = AtomicU64::new(1);

/// RAII private (`0o700` on Unix) temporary directory cleaned up automatically on Drop.
struct PrivateTempDir {
    path: PathBuf,
}

impl PrivateTempDir {
    fn new(prefix: &str) -> std::io::Result<Self> {
        let base = std::env::temp_dir();
        let pid = std::process::id();
        for _ in 0..64 {
            let seq = SESSION_TEMP_COUNTER.fetch_add(1, Ordering::Relaxed);
            let nanos = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .map(|d| d.subsec_nanos())
                .unwrap_or(0);
            let candidate = base.join(format!("hainbuch_agent_{prefix}_{pid}_{seq}_{nanos:09}"));
            #[cfg(unix)]
            {
                use std::os::unix::fs::DirBuilderExt;
                let mut builder = std::fs::DirBuilder::new();
                builder.mode(0o700);
                match builder.create(&candidate) {
                    Ok(()) => return Ok(Self { path: candidate }),
                    Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                    Err(e) => return Err(e),
                }
            }
            #[cfg(not(unix))]
            {
                match std::fs::create_dir(&candidate) {
                    Ok(()) => return Ok(Self { path: candidate }),
                    Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
                    Err(e) => return Err(e),
                }
            }
        }
        Err(std::io::Error::new(
            std::io::ErrorKind::AlreadyExists,
            "Failed to allocate unique private temp directory",
        ))
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for PrivateTempDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn normalize_lexical(path: &Path) -> Option<PathBuf> {
    let mut out = PathBuf::new();
    for comp in path.components() {
        match comp {
            Component::Prefix(p) => out.push(p.as_os_str()),
            Component::RootDir => out.push(comp.as_os_str()),
            Component::CurDir => {}
            Component::Normal(c) => out.push(c),
            Component::ParentDir => {
                if !out.pop() {
                    return None;
                }
            }
        }
    }
    Some(out)
}

fn resolve_within_single_root(
    raw: &str,
    root: &Path,
    allow_relative: bool,
    allow_ancestor_canon: bool,
) -> Result<PathBuf, String> {
    let canon_root = std::fs::canonicalize(root).map_err(|e| {
        format!(
            "Workspace root '{}' cannot be resolved: {e}",
            root.display()
        )
    })?;
    let norm_root = normalize_lexical(root).unwrap_or_else(|| root.to_path_buf());
    let raw_path = Path::new(raw);

    let rel_inside_root: PathBuf = if raw_path.is_relative() {
        if !allow_relative {
            return Err(format!(
                "Path '{raw}' is outside workspace root '{}'",
                canon_root.display()
            ));
        }
        let joined = canon_root.join(raw_path);
        let Some(norm) = normalize_lexical(&joined) else {
            return Err(format!("Path '{raw}' escapes workspace root"));
        };
        let Ok(rel) = norm.strip_prefix(&canon_root) else {
            return Err(format!(
                "Path '{raw}' escapes workspace root '{}'",
                canon_root.display()
            ));
        };
        rel.to_path_buf()
    } else {
        let Some(norm) = normalize_lexical(raw_path) else {
            return Err(format!("Path '{raw}' escapes workspace root"));
        };
        if let Ok(rel) = norm.strip_prefix(&canon_root) {
            rel.to_path_buf()
        } else if let Ok(rel) = norm.strip_prefix(&norm_root) {
            rel.to_path_buf()
        } else if allow_ancestor_canon {
            // Handle platform symlinked parent roots (e.g. /var -> /private/var on macOS)
            let mut ancestor = norm.as_path();
            let mut tail: Vec<std::ffi::OsString> = Vec::new();
            let mut resolved_rel: Option<PathBuf> = None;
            loop {
                if let Ok(canon_anc) = std::fs::canonicalize(ancestor) {
                    if let Ok(base_rel) = canon_anc.strip_prefix(&canon_root) {
                        let mut combined = base_rel.to_path_buf();
                        for seg in tail.iter().rev() {
                            combined.push(seg);
                        }
                        resolved_rel = Some(combined);
                    }
                    break;
                }
                let Some(name) = ancestor.file_name() else {
                    break;
                };
                tail.push(name.to_os_string());
                let Some(parent) = ancestor.parent() else {
                    break;
                };
                ancestor = parent;
            }
            match resolved_rel {
                Some(rel) => rel,
                None => {
                    return Err(format!(
                        "Path '{raw}' is outside workspace root '{}'",
                        canon_root.display()
                    ));
                }
            }
        } else {
            return Err(format!(
                "Path '{raw}' is outside workspace root '{}'",
                canon_root.display()
            ));
        }
    };

    // Walk each path component from canonical root, rejecting symlinks escaping root or dangling symlinks
    let mut cur = canon_root.clone();
    for comp in rel_inside_root.components() {
        match comp {
            Component::Normal(seg) => {
                cur.push(seg);
                match std::fs::symlink_metadata(&cur) {
                    Ok(meta) if meta.file_type().is_symlink() => {
                        let target = std::fs::canonicalize(&cur).map_err(|_| {
                            format!(
                                "Symlink '{}' is dangling or unreadable inside workspace root",
                                cur.display()
                            )
                        })?;
                        if !target.starts_with(&canon_root) {
                            return Err(format!(
                                "Symlink '{raw}' escapes workspace root '{}'",
                                canon_root.display()
                            ));
                        }
                        cur = target;
                    }
                    Ok(_) => {}
                    Err(e) if e.kind() == std::io::ErrorKind::NotFound => {}
                    Err(e) => {
                        return Err(format!("Failed to validate path '{}': {e}", cur.display()));
                    }
                }
            }
            Component::CurDir => {}
            _ => {
                return Err(format!(
                    "Path '{raw}' contains disallowed traversal component"
                ));
            }
        }
    }

    if !cur.starts_with(&canon_root) {
        return Err(format!(
            "Path '{raw}' escapes workspace root '{}'",
            canon_root.display()
        ));
    }
    Ok(cur)
}

fn validate_existing_dir_no_escaping_symlinks(
    dir: &Path,
    canon_root: &Path,
    dir_label: &str,
) -> Result<(), String> {
    let entries = std::fs::read_dir(dir)
        .map_err(|e| format!("Failed to inspect directory '{}': {e}", dir.display()))?;
    for entry_res in entries {
        let entry = entry_res
            .map_err(|e| format!("Failed to read entry inside '{}': {e}", dir.display()))?;
        let entry_path = entry.path();
        let meta = std::fs::symlink_metadata(&entry_path)
            .map_err(|e| format!("Failed to stat '{}': {e}", entry_path.display()))?;
        if meta.file_type().is_symlink() {
            let target = std::fs::canonicalize(&entry_path).map_err(|_| {
                format!(
                    "Symlink '{}' is dangling or unreadable inside {dir_label}",
                    entry_path.display()
                )
            })?;
            if !target.starts_with(canon_root) {
                return Err(format!(
                    "Symlink '{}' inside {dir_label} escapes workspace root '{}'",
                    entry_path.display(),
                    canon_root.display()
                ));
            }
            return Err(format!(
                "Symlink '{}' is not permitted inside {dir_label}",
                entry_path.display()
            ));
        }
        if meta.is_dir() {
            let canon_sub = std::fs::canonicalize(&entry_path).map_err(|e| {
                format!(
                    "Failed to canonicalize subdirectory '{}': {e}",
                    entry_path.display()
                )
            })?;
            if !canon_sub.starts_with(canon_root) {
                return Err(format!(
                    "Subdirectory '{}' escapes workspace root '{}'",
                    entry_path.display(),
                    canon_root.display()
                ));
            }
            validate_existing_dir_no_escaping_symlinks(&canon_sub, canon_root, dir_label)?;
        }
    }
    Ok(())
}

fn sanitize_urdf_ident_for_sandbox(raw: &str, fallback: &str) -> String {
    let mut out = String::with_capacity(raw.len());
    for ch in raw.chars() {
        if ch.is_ascii_alphanumeric() || ch == '_' {
            out.push(ch.to_ascii_lowercase());
        } else if (ch == '-' || ch == ' ' || ch == '.' || ch == '/') && !out.ends_with('_') {
            out.push('_');
        }
    }
    let trimmed = out.trim_matches('_').to_string();
    if trimmed.is_empty() {
        fallback.to_string()
    } else if trimmed.chars().next().is_some_and(|c| c.is_ascii_digit()) {
        format!("l_{trimmed}")
    } else {
        trimmed
    }
}

/// Structured outcome of a single agent tool call.
#[derive(Debug, Clone)]
pub struct ToolResult {
    pub payload: Value,
    pub image_png_base64: Option<String>,
    pub is_error: bool,
}

impl ToolResult {
    pub fn ok(payload: Value) -> Self {
        Self {
            payload,
            image_png_base64: None,
            is_error: false,
        }
    }

    pub fn ok_with_image(payload: Value, png_base64: String) -> Self {
        Self {
            payload,
            image_png_base64: Some(png_base64),
            is_error: false,
        }
    }

    pub fn err(message: impl Into<String>, details: Value) -> Self {
        Self {
            payload: json!({
                "ok": false,
                "error": message.into(),
                "details": details,
            }),
            image_png_base64: None,
            is_error: true,
        }
    }
}

/// Cryptographic identity snapshot of the active model state in an [`AgentSession`].
/// Covers B-Rep geometry SHA-256, full canonical document/mesh fingerprint, part name,
/// active configuration, material, PMI digest (`pmi_datums`, `pmi_gdt`, `pmi_dimensions`,
/// scopes, modifiers, tolerance bindings), and monotonic session document revision.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct ModelVerificationIdentity {
    pub doc_revision: u64,
    pub doc_name: String,
    pub brep_sha256: Option<String>,
    pub model_fingerprint_sha256: Option<String>,
    pub active_configuration: Option<String>,
    pub material: String,
    pub pmi_digest_sha256: String,
}

/// Immutable binding produced by a passing `cad_verify_engineering` call.
/// Any subsequent model mutation, `cad_open`, `cad_new_part`, configuration switch,
/// PMI/material/parameter edit, or Undo/Redo invalidates this binding immediately,
/// preventing stale-PASS release artifacts (`open A -> verify -> open B -> save`).
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct VerifiedModelBinding {
    pub identity: ModelVerificationIdentity,
    pub criteria_digest_sha256: String,
    pub validation_policy: Option<String>,
    pub overall_verdict: OverallEngineeringVerdict,
    pub release_allowed: bool,
    pub verification_certificate_sha256: String,
}

/// Active headless CAD session for one agent conversation or CLI invocation.
pub struct AgentSession {
    pub doc: PartDocument,
    pub cache: RebuildCache,
    pub history: UndoHistory,
    pub last_build: RebuildOutput,
    pub deflection: f64,
    pub last_drawing: Option<DrawingDocument>,
    pub last_assembly: Option<AssemblyDocument>,
    pub last_assembly_build: Option<AssemblyBuildOutput>,
    /// Tracks whether the most recently opened/built active session target is an assembly (`.hcasm`
    /// or `cad_assembly_run`) rather than a single part document.
    active_target_is_assembly: bool,
    /// Persistent Engineering Evidence Graph (with bounded LRU structural FEM revision ledger)
    /// bound to the active document/session across FEM solves, edits, Undo/Redo, and Save/Open.
    pub evidence_graph: Option<hainbuch_core::evidence::EngineeringEvidenceGraph>,
    /// Last declared structural FEM configuration attached or synced in this session.
    pub last_fem_config: Option<FemConfig>,
    /// Active engineering scenario used for session Evidence Graph synchronization.
    pub evidence_scenario: hainbuch_core::engineering::EngineeringScenario,
    /// Optional workspace directory sandbox for all read/write/import/export tool paths.
    pub workspace_root: Option<PathBuf>,
    /// Monotonic document revision incremented on every committed document/model/config/PMI
    /// mutation, `cad_open`, `cad_new_part`, or `cad_undo_redo`.
    pub doc_revision: u64,
    /// Set once a verification gate (`cad_verify_engineering` or failed `cad_dfm_check`) has run in
    /// this session. Draft saves without any prior verification remain unrestricted.
    verification_gate_engaged: bool,
    /// When `true` (enabled by `hainbuch-cli batch` or explicit session opt-in), release-gated
    /// artifact writes (`cad_save`, `cad_export`, `cad_cam_generate`, `cad_generate_drawing`) are
    /// fail-closed blocked whenever `verification_gate_engaged` is `true` and the live model lacks
    /// an exact, uninvalidated `OverallEngineeringVerdict::Pass` binding.
    enforce_verification_gate: bool,
    /// Immutable binding from the most recent passing `cad_verify_engineering` on the active model.
    verified_model_binding: Option<VerifiedModelBinding>,
    /// Diagnostic reason recorded when the active verification binding was failed or invalidated.
    last_verification_invalidation_reason: Option<String>,
    hcproj_temp_dir: Option<PrivateTempDir>,
    lightweight_cache_dir: Option<PrivateTempDir>,
    /// Optional explicit OpenFOAM solver binary override (used by hermetic tests without `env::set_var`).
    openfoam_solver_bin_override: Option<PathBuf>,
    /// Structured neutral CAD interchange loss report captured when opening/importing a neutral
    /// CAD file (`.igs`/`.iges`, `.stl`, `.step`/`.stp`, `.brep`/`.brp`), cleared on native open/new.
    pub last_import_loss_report: Option<NeutralInterchangeLossReport>,
    /// Exact committed Undo stack depth tracked in lockstep with `self.history` (capped at 50).
    undo_depth: usize,
    /// Exact committed Redo stack depth tracked in lockstep with `self.history`.
    redo_depth: usize,
}

impl Default for AgentSession {
    fn default() -> Self {
        Self::new_empty("AgentPart")
    }
}

impl AgentSession {
    pub fn new_empty(name: impl Into<String>) -> Self {
        let doc = PartDocument::empty(name);
        let mut cache = RebuildCache::default();
        let last_build = doc.rebuild_incremental(&mut cache, 0.22);
        Self {
            doc,
            cache,
            history: UndoHistory::default(),
            last_build,
            deflection: 0.22,
            last_drawing: None,
            last_assembly: None,
            last_assembly_build: None,
            active_target_is_assembly: false,
            evidence_graph: None,
            last_fem_config: None,
            evidence_scenario: hainbuch_core::engineering::EngineeringScenario::default(),
            workspace_root: None,
            doc_revision: 1,
            verification_gate_engaged: false,
            enforce_verification_gate: false,
            verified_model_binding: None,
            last_verification_invalidation_reason: None,
            hcproj_temp_dir: None,
            lightweight_cache_dir: None,
            openfoam_solver_bin_override: None,
            last_import_loss_report: None,
            undo_depth: 0,
            redo_depth: 0,
        }
    }

    pub fn new_sample_flange() -> Self {
        let doc = PartDocument::sample_hainbuch_flange();
        let mut cache = RebuildCache::default();
        let last_build = doc.rebuild_incremental(&mut cache, 0.22);
        Self {
            doc,
            cache,
            history: UndoHistory::default(),
            last_build,
            deflection: 0.22,
            last_drawing: None,
            last_assembly: None,
            last_assembly_build: None,
            active_target_is_assembly: false,
            evidence_graph: None,
            last_fem_config: None,
            evidence_scenario: hainbuch_core::engineering::EngineeringScenario::default(),
            workspace_root: None,
            doc_revision: 1,
            verification_gate_engaged: false,
            enforce_verification_gate: false,
            verified_model_binding: None,
            last_verification_invalidation_reason: None,
            hcproj_temp_dir: None,
            lightweight_cache_dir: None,
            openfoam_solver_bin_override: None,
            last_import_loss_report: None,
            undo_depth: 0,
            redo_depth: 0,
        }
    }

    /// Returns the number of committed snapshots currently stored on the Undo stack.
    pub fn undo_len(&self) -> usize {
        if self.history.can_undo() {
            self.undo_depth
        } else {
            0
        }
    }

    /// Returns the number of snapshots currently stored on the Redo stack.
    pub fn redo_len(&self) -> usize {
        if self.history.can_redo() {
            self.redo_depth
        } else {
            0
        }
    }

    fn push_undo_snapshot(&mut self, snapshot: PartDocument) {
        self.history.push(snapshot);
        self.undo_depth = self.undo_depth.saturating_add(1).min(50);
        self.redo_depth = 0;
    }

    /// Configures an optional explicit OpenFOAM solver binary override (hermetic, zero `env::set_var`).
    pub fn with_openfoam_solver_bin_override(mut self, path: Option<PathBuf>) -> Self {
        self.openfoam_solver_bin_override = path;
        self
    }

    /// Sets or clears an explicit OpenFOAM solver binary override on this session.
    pub fn set_openfoam_solver_bin_override(&mut self, path: Option<PathBuf>) {
        self.openfoam_solver_bin_override = path;
    }

    /// Explicitly assigns a verified engineering material on the active document, transitioning
    /// `UnassignedUnknown` -> `ExplicitUserAssigned` (binding to current live linked STEP bytes &
    /// rebuilt geometry when external linked CAD sources exist), updating mass properties, and
    /// invalidating any stale verification binding.
    pub fn set_material(&mut self, mat: MaterialKind) {
        self.push_undo_snapshot(self.doc.clone());
        self.doc
            .assign_material_explicit_with_build(mat, &self.last_build);
        if self.doc.has_external_linked_cad_sources() {
            let _ = self
                .doc
                .reconcile_linked_cad_sources(Some(&self.last_build));
        }
        self.last_build.mass_grams = Self::compute_verified_mass_grams(&self.doc, &self.last_build);
        self.bump_doc_revision_and_invalidate_verification("set_material");
        self.sync_session_evidence_if_present();
    }

    /// Explicit user-confirmed refresh of external linked CAD source(s) against live bytes on disk.
    /// Routes strictly through [`PartDocument::confirm_linked_cad_source_refresh`], failing closed
    /// with zero mutation if any linked file is missing/unreadable or has no verified material
    /// (or a tampered/conflicting sidecar) without an explicit material override.
    pub fn confirm_linked_source_refresh(
        &mut self,
        explicit_material: Option<MaterialKind>,
    ) -> Result<LinkedCadSourceAuditReport, String> {
        let prev_doc = self.doc.clone();
        let mut working = self.doc.clone();
        self.canonicalize_part_paths_in_place(
            &mut working,
            self.hcproj_temp_dir.as_ref().map(|d| d.path()),
        )?;
        let mut next_cache = RebuildCache::default();
        let mut next_build = working.rebuild_incremental(&mut next_cache, self.deflection);
        let audit = working.confirm_linked_cad_source_refresh(&next_build, explicit_material)?;
        next_build.mass_grams = Self::compute_verified_mass_grams(&working, &next_build);
        self.push_undo_snapshot(prev_doc);
        self.doc = working;
        self.cache = next_cache;
        self.last_build = next_build;
        self.bump_doc_revision_and_invalidate_verification("confirm_linked_source_refresh");
        self.sync_session_evidence_if_present();
        Ok(audit)
    }

    fn compute_verified_mass_grams(doc: &PartDocument, build: &RebuildOutput) -> f64 {
        if doc.has_verified_material()
            && build.solid.is_some()
            && build.mass_props.volume_mm3.is_finite()
            && build.mass_props.volume_mm3 > 0.0
        {
            (build.mass_props.volume_mm3 / 1000.0) * doc.material.density_g_cm3()
        } else {
            0.0
        }
    }

    /// Enables or disables fail-closed release-artifact gating inside `call_tool` once a
    /// verification step has occurred in this session.
    pub fn with_verification_gate(mut self, enforce: bool) -> Self {
        self.enforce_verification_gate = enforce;
        self
    }

    /// Sets fail-closed release-artifact gating for subsequent `call_tool` invocations.
    pub fn set_enforce_verification_gate(&mut self, enforce: bool) {
        self.enforce_verification_gate = enforce;
    }

    /// Returns `true` if a verification gate has been engaged in this session.
    pub fn verification_gate_engaged(&self) -> bool {
        self.verification_gate_engaged
    }

    /// Returns the active immutable [`VerifiedModelBinding`], if present and not invalidated.
    pub fn verified_model_binding(&self) -> Option<&VerifiedModelBinding> {
        self.verified_model_binding.as_ref()
    }

    /// Returns the diagnostic reason for the most recent verification failure or invalidation.
    pub fn last_verification_invalidation_reason(&self) -> Option<&str> {
        self.last_verification_invalidation_reason.as_deref()
    }

    /// Returns `true` for release-gated artifact-writing tools that require a valid live PASS
    /// binding once a verification gate is active in the session/batch.
    pub fn is_release_gated_artifact_tool(name: &str) -> bool {
        matches!(
            name,
            "cad_save" | "cad_export" | "cad_cam_generate" | "cad_generate_drawing"
        )
    }

    /// Returns `true` iff this session holds an uninvalidated [`VerifiedModelBinding`] with
    /// `OverallEngineeringVerdict::Pass` and `release_allowed == true` matching the LIVE model
    /// identity (B-Rep SHA-256, model fingerprint, configuration, material, PMI digest, revision).
    pub fn is_verification_valid_for_current_model(&self) -> bool {
        let Some(ref binding) = self.verified_model_binding else {
            return false;
        };
        if self.doc.has_external_linked_cad_sources()
            && self
                .doc
                .audit_linked_cad_sources(Some(&self.last_build))
                .drift_detected
        {
            return false;
        }
        binding.overall_verdict.is_pass()
            && binding.release_allowed
            && binding.identity == self.current_model_verification_identity()
    }

    /// Checks whether `tool_name` is permitted to write a release artifact under the active
    /// verification gate. Normal draft saves without any prior verification (`!verification_gate_engaged`)
    /// are always allowed.
    pub fn check_release_artifact_gate(&self, tool_name: &str) -> Result<(), String> {
        if !Self::is_release_gated_artifact_tool(tool_name) || !self.verification_gate_engaged {
            return Ok(());
        }
        let Some(ref binding) = self.verified_model_binding else {
            let reason = self
                .last_verification_invalidation_reason
                .as_deref()
                .unwrap_or("verification did not pass or was invalidated");
            return Err(format!(
                "Blocked '{tool_name}': verification gate active with no valid PASS binding for current model ({reason}) — re-run cad_verify_engineering on the current model before writing release artifacts"
            ));
        };
        if !binding.overall_verdict.is_pass() || !binding.release_allowed {
            return Err(format!(
                "Blocked '{tool_name}': verification verdict is {} (release_allowed={}) — release artifacts are blocked",
                binding.overall_verdict.as_str(),
                binding.release_allowed
            ));
        }
        if self.doc.has_external_linked_cad_sources() {
            let audit = self.doc.audit_linked_cad_sources(Some(&self.last_build));
            if audit.drift_detected {
                let reason = audit.drift_reason.as_deref().unwrap_or(
                    "linked external CAD source drifted on disk since last verification",
                );
                return Err(format!(
                    "Blocked '{tool_name}': linked external CAD source drifted since last PASS ({reason}) — confirm refresh and re-run cad_verify_engineering"
                ));
            }
        }
        let live = self.current_model_verification_identity();
        if binding.identity != live {
            let mut diffs = Vec::new();
            if binding.identity.doc_revision != live.doc_revision {
                diffs.push(format!(
                    "doc_revision {} -> {}",
                    binding.identity.doc_revision, live.doc_revision
                ));
            }
            if binding.identity.brep_sha256 != live.brep_sha256 {
                diffs.push("brep_sha256 changed".to_string());
            }
            if binding.identity.model_fingerprint_sha256 != live.model_fingerprint_sha256 {
                diffs.push("model_fingerprint_sha256 changed".to_string());
            }
            if binding.identity.active_configuration != live.active_configuration {
                diffs.push(format!(
                    "active_configuration {:?} -> {:?}",
                    binding.identity.active_configuration, live.active_configuration
                ));
            }
            if binding.identity.material != live.material {
                diffs.push(format!(
                    "material {} -> {}",
                    binding.identity.material, live.material
                ));
            }
            if binding.identity.pmi_digest_sha256 != live.pmi_digest_sha256 {
                diffs.push("pmi_digest_sha256 changed".to_string());
            }
            if binding.identity.doc_name != live.doc_name {
                diffs.push(format!(
                    "doc_name '{}' -> '{}'",
                    binding.identity.doc_name, live.doc_name
                ));
            }
            return Err(format!(
                "Blocked '{tool_name}': stale PASS verification binding — model identity drifted since last PASS ({}) — re-run cad_verify_engineering",
                diffs.join(", ")
            ));
        }
        Ok(())
    }

    /// Engages the session verification gate in a failed/blocked state, invalidating any previous
    /// PASS binding (e.g. when `cad_dfm_check` fails or `cad_verify_engineering` rejects invalid args).
    pub fn engage_verification_gate_failed(&mut self, reason: impl Into<String>) {
        self.verification_gate_engaged = true;
        self.verified_model_binding = None;
        self.last_verification_invalidation_reason = Some(reason.into());
    }

    /// Configures an optional workspace sandbox root directory on this session.
    pub fn with_workspace_root(mut self, root: Option<PathBuf>) -> Self {
        self.workspace_root = root;
        self
    }

    /// Sets or clears the optional workspace sandbox root directory.
    pub fn set_workspace_root(&mut self, root: Option<PathBuf>) {
        self.workspace_root = root;
    }

    /// Returns `true` if `name` is one of the 36 official Hainbuch CAD agent tools.
    pub fn is_known_tool(name: &str) -> bool {
        matches!(
            name,
            "cad_new_part"
                | "cad_open"
                | "cad_save"
                | "cad_get_state"
                | "cad_inspect_topology"
                | "cad_add_ref_plane"
                | "cad_add_sketch"
                | "cad_edit_sketch"
                | "cad_add_feature"
                | "cad_edit_feature"
                | "cad_direct_edit"
                | "cad_sheet_metal"
                | "cad_convert_sheet_metal"
                | "cad_toolbox"
                | "cad_iso286_fit"
                | "cad_diff_models"
                | "cad_plan_engineering_design"
                | "cad_verify_engineering"
                | "cad_tolerance_scan"
                | "cad_openfoam_cfd"
                | "cad_optimize_part"
                | "cad_set_parameter"
                | "cad_undo_redo"
                | "cad_measure"
                | "cad_dfm_check"
                | "cad_featureworks"
                | "cad_design_table"
                | "cad_render_views"
                | "cad_run_fem"
                | "cad_modal_analysis"
                | "cad_assembly_run"
                | "cad_motion_study"
                | "cad_cam_generate"
                | "cad_drawing_annotate"
                | "cad_generate_drawing"
                | "cad_export"
        )
    }

    /// Validates and resolves a filesystem path against `self.workspace_root` when set,
    /// while also permitting absolute paths inside the session's active `.hcproj` extraction temp dir.
    /// Rejects NUL bytes, `..` traversal escaping the root, and symlinks escaping the canonical root.
    pub fn resolve_sandboxed_path(&self, raw: &str) -> Result<PathBuf, String> {
        self.resolve_sandboxed_path_with_extra_root(
            raw,
            self.hcproj_temp_dir.as_ref().map(|d| d.path()),
        )
    }

    /// Validates and resolves an output filesystem path strictly against `self.workspace_root`
    /// when set (never permitting writes into temporary `.hcproj` extraction directories).
    /// Rejects NUL bytes, `..` traversal escaping the root, dangling symlinks, and symlinks escaping the canonical root.
    pub fn resolve_sandboxed_output_path(&self, raw: &str) -> Result<PathBuf, String> {
        let resolved = self.resolve_sandboxed_path_with_extra_root(raw, None)?;
        if std::fs::symlink_metadata(&resolved).is_ok_and(|m| m.file_type().is_symlink()) {
            return Err(format!(
                "Output target '{}' cannot be a symlink",
                resolved.display()
            ));
        }
        Ok(resolved)
    }

    /// Validates a URDF output path and its companion `<parent>/<stem>_meshes` directory
    /// (including any pre-existing directory entries inside `<stem>_meshes`) against `self.workspace_root`.
    fn validate_urdf_output_and_meshes_sandbox(
        &self,
        raw_urdf_path: &str,
    ) -> Result<PathBuf, String> {
        let urdf_path = self.resolve_sandboxed_output_path(raw_urdf_path)?;
        if std::fs::symlink_metadata(&urdf_path).is_ok_and(|m| m.file_type().is_symlink()) {
            return Err(format!(
                "Symlink '{}' is not permitted for URDF output target",
                urdf_path.display()
            ));
        }
        let parent_dir = urdf_path
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("."));
        let stem = urdf_path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("hainbuch_robot");
        let sanitized_meshes_rel =
            format!("{}_meshes", sanitize_urdf_ident_for_sandbox(stem, "robot"));
        let raw_meshes_rel = format!("{stem}_meshes");

        let mut candidate_dirs = vec![parent_dir.join(&sanitized_meshes_rel)];
        if raw_meshes_rel != sanitized_meshes_rel {
            candidate_dirs.push(parent_dir.join(&raw_meshes_rel));
        }

        let canon_root_opt = match self.workspace_root {
            Some(ref root) => Some(std::fs::canonicalize(root).map_err(|e| {
                format!(
                    "Workspace root '{}' cannot be resolved: {e}",
                    root.display()
                )
            })?),
            None => None,
        };

        for meshes_dir in candidate_dirs {
            if std::fs::symlink_metadata(&meshes_dir).is_ok_and(|m| m.file_type().is_symlink()) {
                return Err(format!(
                    "Companion URDF meshes directory '{}' cannot be a symlink",
                    meshes_dir.display()
                ));
            }
            let meshes_str = meshes_dir.to_str().ok_or_else(|| {
                "Invalid non-UTF-8 URDF companion meshes directory path".to_string()
            })?;
            let resolved_meshes = self.resolve_sandboxed_output_path(meshes_str)?;
            if resolved_meshes.exists() {
                if let Some(ref canon_root) = canon_root_opt {
                    let canon_meshes = std::fs::canonicalize(&resolved_meshes).map_err(|e| {
                        format!(
                            "Failed to canonicalize companion URDF meshes directory '{}': {e}",
                            resolved_meshes.display()
                        )
                    })?;
                    if !canon_meshes.starts_with(canon_root) {
                        return Err(format!(
                            "Companion URDF meshes directory '{}' escapes workspace root '{}'",
                            resolved_meshes.display(),
                            canon_root.display()
                        ));
                    }
                    validate_existing_dir_no_escaping_symlinks(
                        &canon_meshes,
                        canon_root,
                        "URDF companion meshes directory",
                    )?;
                }
            }
        }

        Ok(urdf_path)
    }

    /// Validates an output directory path strictly against `self.workspace_root` (when set),
    /// rejecting symlinks at the target path and any pre-existing symlinks inside the directory.
    fn validate_sandboxed_output_dir(
        &self,
        raw_dir: &str,
        dir_label: &str,
    ) -> Result<PathBuf, String> {
        let resolved = self.resolve_sandboxed_output_path(raw_dir)?;
        if std::fs::symlink_metadata(&resolved).is_ok_and(|m| m.file_type().is_symlink()) {
            return Err(format!(
                "Symlink '{}' is not permitted for {dir_label}",
                resolved.display()
            ));
        }
        if resolved.exists() {
            if !resolved.is_dir() {
                return Err(format!(
                    "{dir_label} '{}' exists and is not a directory",
                    resolved.display()
                ));
            }
            if let Some(ref root) = self.workspace_root {
                let canon_root = std::fs::canonicalize(root).map_err(|e| {
                    format!(
                        "Workspace root '{}' cannot be resolved: {e}",
                        root.display()
                    )
                })?;
                let canon_dir = std::fs::canonicalize(&resolved).map_err(|e| {
                    format!(
                        "Failed to canonicalize {dir_label} '{}': {e}",
                        resolved.display()
                    )
                })?;
                if !canon_dir.starts_with(&canon_root) {
                    return Err(format!(
                        "{dir_label} '{}' escapes workspace root '{}'",
                        resolved.display(),
                        canon_root.display()
                    ));
                }
                validate_existing_dir_no_escaping_symlinks(&canon_dir, &canon_root, dir_label)?;
            }
        }
        Ok(resolved)
    }

    fn resolve_sandboxed_path_with_extra_root(
        &self,
        raw: &str,
        extra_root: Option<&Path>,
    ) -> Result<PathBuf, String> {
        if raw.contains('\0') {
            return Err("Invalid path: contains NUL byte".into());
        }
        if raw.trim().is_empty() {
            return Err("Invalid path: empty path".into());
        }
        let Some(ref root) = self.workspace_root else {
            return Ok(PathBuf::from(raw));
        };

        match resolve_within_single_root(raw, root, true, true) {
            Ok(resolved) => Ok(resolved),
            Err(ws_err) => {
                if let Some(extra) = extra_root {
                    if Path::new(raw).is_absolute() {
                        if let Ok(resolved) = resolve_within_single_root(raw, extra, false, false) {
                            return Ok(resolved);
                        }
                    }
                }
                Err(ws_err)
            }
        }
    }

    /// Validates and canonicalizes all embedded `ImportedStep` paths in `doc` in-place
    /// when `self.workspace_root` is enabled.
    pub fn canonicalize_part_paths_in_place(
        &self,
        doc: &mut PartDocument,
        extra_root: Option<&Path>,
    ) -> Result<(), String> {
        if self.workspace_root.is_none() {
            return Ok(());
        }
        for feat in &mut doc.features {
            if let FeatureKind::ImportedStep { path } = &mut feat.kind {
                let raw = path.to_str().ok_or_else(|| {
                    format!(
                        "Feature #{} ('{}') has non-UTF-8 ImportedStep path",
                        feat.id, feat.name
                    )
                })?;
                let resolved = self
                    .resolve_sandboxed_path_with_extra_root(raw, extra_root)
                    .map_err(|e| {
                        format!(
                            "Feature #{} ('{}') embedded STEP path rejected: {e}",
                            feat.id, feat.name
                        )
                    })?;
                *path = resolved;
            }
        }
        Ok(())
    }

    /// Recursively validates and canonicalizes all embedded `StepFile` and `ImportedStep`
    /// paths in `asm` in-place when `self.workspace_root` is enabled.
    pub fn canonicalize_assembly_paths_in_place(
        &self,
        asm: &mut AssemblyDocument,
        extra_root: Option<&Path>,
    ) -> Result<(), String> {
        if self.workspace_root.is_none() {
            return Ok(());
        }
        for comp in &mut asm.components {
            match &mut comp.source {
                hainbuch_core::assembly::ComponentSource::StepFile { path } => {
                    let raw = path.to_str().ok_or_else(|| {
                        format!(
                            "Assembly component #{} ('{}') has non-UTF-8 StepFile path",
                            comp.id, comp.name
                        )
                    })?;
                    let resolved = self
                        .resolve_sandboxed_path_with_extra_root(raw, extra_root)
                        .map_err(|e| {
                            format!(
                                "Assembly component #{} ('{}') embedded STEP path rejected: {e}",
                                comp.id, comp.name
                            )
                        })?;
                    *path = resolved;
                }
                hainbuch_core::assembly::ComponentSource::EmbeddedPart(part) => {
                    self.canonicalize_part_paths_in_place(part, extra_root)
                        .map_err(|e| {
                            format!("Assembly component #{} ('{}'): {e}", comp.id, comp.name)
                        })?;
                }
                hainbuch_core::assembly::ComponentSource::SubAssembly(sub) => {
                    self.canonicalize_assembly_paths_in_place(sub, extra_root)?;
                }
            }
        }
        Ok(())
    }

    /// Clears all assembly/project/evidence state tied to a previous document.
    pub fn clear_auxiliary_session_caches(&mut self) {
        self.last_assembly = None;
        self.last_assembly_build = None;
        self.active_target_is_assembly = false;
        self.last_drawing = None;
        self.hcproj_temp_dir = None;
        self.evidence_graph = None;
        self.last_fem_config = None;
        self.evidence_scenario = hainbuch_core::engineering::EngineeringScenario::default();
        self.last_import_loss_report = None;
    }

    /// Synchronizes any active session [`EngineeringEvidenceGraph`] against the live
    /// `(self.doc, self.last_build)` using the bounded revision-keyed structural FEM ledger.
    ///
    /// - After edits (parameter, feature, material, configuration): immediately marks
    ///   `NODE_STRUCTURAL_FEM` `Stale` and sets `release_allowed = false` fail-closed.
    /// - After Undo/Redo or cold `.hcad`/`.hcproj` reopen: restores ONLY the exact matching
    ///   re-verified ledger revision as active/`Valid` while leaving all other revisions `Stale`.
    fn sync_session_evidence_if_present(
        &mut self,
    ) -> Option<hainbuch_core::evidence::FemEvidenceSyncOutcome> {
        let eg = self.evidence_graph.as_mut()?;
        let expected_cfg_arg = if self.evidence_scenario.structural_fem_load_case.is_some() {
            None
        } else {
            self.last_fem_config.as_ref()
        };
        let policy = hainbuch_core::evidence::ValidationPolicy::concept_design();
        let outcome = eg.sync_fem_evidence_for_live_model(
            &self.doc,
            &self.last_build,
            expected_cfg_arg,
            &self.evidence_scenario,
            &policy,
        );
        if let Some(ref restored_cfg) = outcome.restored_fem_config {
            self.last_fem_config = Some(restored_cfg.clone());
        }
        Some(outcome)
    }

    pub fn rebuild(&mut self) {
        let (out, _audit) = self
            .doc
            .rebuild_incremental_and_reconcile(&mut self.cache, self.deflection);
        self.last_build = out;
    }

    /// Reconciles live external linked CAD sources on `self.doc` against `self.last_build`.
    /// When drift is detected, immediately demotes material status, zeroes `mass_grams`,
    /// bumps doc revision, invalidates any stale verification binding, and syncs session evidence.
    fn reconcile_linked_sources_live(&mut self, trigger: &str) -> LinkedCadSourceAuditReport {
        if !self.doc.has_external_linked_cad_sources() {
            return self.doc.audit_linked_cad_sources(Some(&self.last_build));
        }
        let was_verified = self.doc.has_verified_material();
        let report = self
            .doc
            .reconcile_linked_cad_sources(Some(&self.last_build));
        if report.drift_detected || !report.effective_material_verified {
            self.last_build.mass_grams = 0.0;
            if was_verified || self.verified_model_binding.is_some() {
                self.bump_doc_revision_and_invalidate_verification(trigger);
            }
            self.sync_session_evidence_if_present();
        }
        report
    }

    /// Dispatches any of the 36 official Hainbuch CAD agent tools by name.
    pub fn call_tool(&mut self, name: &str, args: &Value) -> ToolResult {
        if self.enforce_verification_gate && Self::is_release_gated_artifact_tool(name) {
            if let Err(reason) = self.check_release_artifact_gate(name) {
                return ToolResult::err(
                    reason,
                    json!({
                        "blocked_tool": name,
                        "verification_gate_engaged": self.verification_gate_engaged,
                        "doc_revision": self.doc_revision,
                        "overall_verdict": OverallEngineeringVerdict::ReleaseBlocked,
                        "invalidation_reason": self.last_verification_invalidation_reason,
                    }),
                );
            }
        }
        match name {
            "cad_new_part" => self.tool_new_part(args),
            "cad_open" => self.tool_open(args),
            "cad_save" => self.tool_save(args),
            "cad_get_state" => self.tool_get_state(),
            "cad_inspect_topology" => self.tool_inspect_topology(args),
            "cad_add_ref_plane" => self.tool_add_ref_plane(args),
            "cad_add_sketch" => self.tool_add_sketch(args),
            "cad_edit_sketch" => self.tool_edit_sketch(args),
            "cad_add_feature" => self.tool_add_feature(args),
            "cad_edit_feature" => self.tool_edit_feature(args),
            "cad_direct_edit" => self.tool_direct_edit(args),
            "cad_sheet_metal" => self.tool_sheet_metal(args),
            "cad_convert_sheet_metal" => self.tool_convert_sheet_metal(args),
            "cad_toolbox" => self.tool_toolbox(args),
            "cad_iso286_fit" => self.tool_iso286_fit(args),
            "cad_diff_models" => self.tool_diff_models(args),
            "cad_plan_engineering_design" => self.tool_plan_engineering_design(args),
            "cad_verify_engineering" => self.tool_verify_engineering(args),
            "cad_tolerance_scan" => self.tool_tolerance_scan(args),
            "cad_openfoam_cfd" => self.tool_openfoam_cfd(args),
            "cad_optimize_part" => self.tool_optimize_part(args),
            "cad_set_parameter" => self.tool_set_parameter(args),
            "cad_undo_redo" => self.tool_undo_redo(args),
            "cad_measure" => self.tool_measure(args),
            "cad_dfm_check" => self.tool_dfm_check(args),
            "cad_featureworks" => self.tool_featureworks(),
            "cad_design_table" => self.tool_design_table(args),
            "cad_render_views" => self.tool_render_views(args),
            "cad_run_fem" => self.tool_run_fem(args),
            "cad_modal_analysis" => self.tool_modal_analysis(args),
            "cad_assembly_run" => self.tool_assembly_run(args),
            "cad_motion_study" => self.tool_motion_study(args),
            "cad_cam_generate" => self.tool_cam_generate(args),
            "cad_drawing_annotate" => self.tool_drawing_annotate(args),
            "cad_generate_drawing" => self.tool_generate_drawing(args),
            "cad_export" => self.tool_export(args),
            _ => ToolResult::err(format!("Unknown CAD tool '{name}'"), json!({})),
        }
    }

    fn model_fingerprint(&self) -> Option<String> {
        self.last_build.solid.as_ref().map(|s| {
            compute_part_model_fingerprint(
                &self.doc,
                Some(s),
                &self.last_build.mass_props,
                &self.last_build.mesh,
            )
        })
    }

    /// Returns the deduplicated count of `DrawingOnly` GD&T annotations present on the active
    /// 2D [`DrawingDocument`] that are NOT backed by persistent 3D Model-PMI (`self.doc.pmi_gdt`).
    /// Never mutates or merges `self.doc.pmi_gdt`.
    pub fn drawing_only_gdt_count(&self) -> usize {
        let Some(ref drw) = self.last_drawing else {
            return 0;
        };
        partition_model_vs_drawing_pmi(&self.doc, drw).drawing_only_gdt_count
    }

    fn classify_drawing_release_status(
        has_recorded_approval: bool,
        approval_valid: bool,
    ) -> &'static str {
        if approval_valid {
            "APPROVED_RELEASED"
        } else if has_recorded_approval {
            "INVALIDATED_STALE"
        } else {
            "DRAFT_UNAPPROVED"
        }
    }

    /// Evaluates whether the active session's [`DrawingDocument`] holds a valid formal
    /// manufacturing approval against the live part build, distinguishing `"APPROVED_RELEASED"`,
    /// `"INVALIDATED_STALE"`, and `"DRAFT_UNAPPROVED"`.
    fn evaluate_drawing_release_state(&self) -> (bool, &'static str, Option<String>) {
        let Some(ref drw) = self.last_drawing else {
            return (false, "DRAFT_UNAPPROVED", None);
        };
        if drw.approval.is_none() {
            return (false, "DRAFT_UNAPPROVED", None);
        }
        let live_identity = DrawingStateIdentity::for_part(
            &self.doc,
            self.last_build.solid.as_ref(),
            &self.last_build.mesh,
            &self.last_build.mass_props,
            self.last_build.mass_grams,
            drw,
        );
        match drw.approval_invalidation_reason_for_identity(&live_identity) {
            None => (true, "APPROVED_RELEASED", None),
            Some(reason) => (false, "INVALIDATED_STALE", Some(reason)),
        }
    }

    /// Counts 2D `DrawingOnly` annotations present in `self.last_drawing` that are NOT persisted
    /// by `.hcad` (`PartDocument` only): `(total, gdt_only, datum_only, manual_dims, weld_symbols)`.
    fn unpersisted_drawing_only_counts(&self) -> (usize, usize, usize, usize, usize) {
        let Some(ref drw) = self.last_drawing else {
            return (0, 0, 0, 0, 0);
        };
        let gdt_only = partition_model_vs_drawing_pmi(&self.doc, drw).drawing_only_gdt_count;
        let datum_only = drw
            .datum_tags
            .iter()
            .filter(|d| {
                !self.doc.pmi_datums.iter().any(|m| {
                    m.letter.eq_ignore_ascii_case(&d.letter) && m.target_face_id == d.target_face_id
                })
            })
            .count();
        let manual_dims = drw.manual_dimensions.len();
        let weld_syms = drw.weld_symbols.len();
        let total = gdt_only + datum_only + manual_dims + weld_syms;
        (total, gdt_only, datum_only, manual_dims, weld_syms)
    }

    /// Computes a deterministic SHA-256 digest covering all persistent model PMI annotations
    /// (`pmi_datums`, `pmi_gdt`, `pmi_dimensions`, scopes, modifiers, tolerance bindings, and
    /// unsupported records) on the active `PartDocument`.
    pub fn pmi_digest_sha256(&self) -> String {
        let payload = json!({
            "pmi_datums": &self.doc.pmi_datums,
            "pmi_datum_scopes": &self.doc.pmi_datum_scopes,
            "pmi_gdt": &self.doc.pmi_gdt,
            "pmi_gdt_scopes": &self.doc.pmi_gdt_scopes,
            "pmi_gdt_modifiers": &self.doc.pmi_gdt_modifiers,
            "pmi_dimensions": &self.doc.pmi_dimensions,
            "pmi_tolerance_bindings": &self.doc.pmi_tolerance_bindings,
            "pmi_unsupported_or_complex": &self.doc.pmi_unsupported_or_complex,
        });
        hainbuch_core::evidence::ContentHash::from_json(&payload).0
    }

    /// Captures the live cryptographic model verification identity of this session.
    pub fn current_model_verification_identity(&self) -> ModelVerificationIdentity {
        let brep_sha256 = self
            .last_build
            .solid
            .as_ref()
            .and_then(|s| s.canonical_brep_sha256().ok());
        ModelVerificationIdentity {
            doc_revision: self.doc_revision,
            doc_name: self.doc.name.clone(),
            brep_sha256,
            model_fingerprint_sha256: self.model_fingerprint(),
            active_configuration: self.doc.active_configuration.clone(),
            material: if self.doc.has_verified_material() {
                format!("{:?}", self.doc.material)
            } else {
                format!("{:?}", self.doc.material_status)
            },
            pmi_digest_sha256: self.pmi_digest_sha256(),
        }
    }

    fn geometry_provenance_json(&self) -> Value {
        let mut val =
            serde_json::to_value(&self.doc.geometry_provenance).unwrap_or_else(|_| json!({}));
        if let Some(obj) = val.as_object_mut() {
            obj.entry("has_native_feature_history").or_insert_with(|| {
                json!(self.doc.geometry_provenance.has_native_feature_history())
            });
            obj.entry("is_faceted_mesh")
                .or_insert_with(|| json!(self.doc.geometry_provenance.is_faceted_mesh()));
            obj.entry("format_limitations").or_insert_with(|| json!([]));
        }
        val
    }

    fn attach_document_provenance_fields_with_audit(
        &self,
        obj: &mut serde_json::Map<String, Value>,
        audit: &LinkedCadSourceAuditReport,
    ) {
        let mut prov = self.doc.material_provenance_effective();
        let effective_verified = self.doc.has_verified_material()
            && (!audit.has_linked_sources
                || (!audit.drift_detected && audit.effective_material_verified));
        let effective_status = if audit.has_linked_sources {
            audit.effective_material_status
        } else {
            self.doc.material_status
        };
        if audit.has_linked_sources && audit.drift_detected {
            prov.status = MaterialAssignmentStatus::UnassignedUnknown;
            prov.source_drift_detected = true;
            if prov.source_drift_reason.is_none() {
                prov.source_drift_reason = audit.drift_reason.clone();
            }
            if audit.detected_live_source_sha256.is_some() {
                prov.detected_live_source_sha256 = audit.detected_live_source_sha256.clone();
            }
            if audit.detected_live_material.is_some() {
                prov.detected_live_material = audit.detected_live_material;
            }
        }
        let drift_detected = audit.drift_detected || prov.source_drift_detected;
        let drift_reason = audit
            .drift_reason
            .clone()
            .or_else(|| prov.source_drift_reason.clone());
        let detected_live_sha = audit
            .detected_live_source_sha256
            .clone()
            .or_else(|| prov.detected_live_source_sha256.clone());
        let detected_live_mat = audit.detected_live_material.or(prov.detected_live_material);
        let verified_mass_kg = if effective_verified {
            self.doc.verified_mass_kg(&self.last_build)
        } else {
            None
        };
        let display_name = if effective_verified {
            self.doc.material_display_name()
        } else {
            "Unassigned / Unknown"
        };

        obj.insert(
            "material_status".into(),
            serde_json::to_value(effective_status).unwrap_or_default(),
        );
        obj.insert(
            "material_provenance".into(),
            serde_json::to_value(&prov).unwrap_or_default(),
        );
        obj.insert("verified_mass_kg".into(), json!(verified_mass_kg));
        obj.insert("material_display_name".into(), json!(display_name));
        obj.insert(
            "geometry_provenance".into(),
            self.geometry_provenance_json(),
        );
        obj.insert(
            "linked_source_audit".into(),
            if audit.has_linked_sources {
                serde_json::to_value(audit).unwrap_or(Value::Null)
            } else {
                Value::Null
            },
        );
        obj.insert("source_drift_detected".into(), json!(drift_detected));
        obj.insert("source_drift_reason".into(), json!(drift_reason));
        obj.insert(
            "detected_live_source_sha256".into(),
            json!(detected_live_sha),
        );
        obj.insert("detected_live_material".into(), json!(detected_live_mat));
    }

    fn attach_document_provenance_fields(&self, obj: &mut serde_json::Map<String, Value>) {
        let audit = self.doc.audit_linked_cad_sources(Some(&self.last_build));
        self.attach_document_provenance_fields_with_audit(obj, &audit);
    }

    fn bump_doc_revision_and_invalidate_verification(&mut self, trigger: &str) {
        self.doc_revision = self.doc_revision.saturating_add(1);
        let had_binding = self.verified_model_binding.take().is_some();
        if had_binding || self.verification_gate_engaged {
            self.last_verification_invalidation_reason = Some(format!(
                "Model changed via '{trigger}' (doc_revision={})",
                self.doc_revision
            ));
        }
    }

    fn diagnostics_json(out: &RebuildOutput) -> Value {
        Value::Array(
            out.diagnostics
                .iter()
                .map(|d| {
                    let mut obj = json!({
                        "feature_id": d.feature_id,
                        "severity": format!("{:?}", d.severity),
                        "code": format!("{:?}", d.code),
                        "kernel_code": d.kernel_code.map(|k| format!("{k:?}")),
                        "message": d.message,
                    });
                    if let Some(ref rep) = d.failure_report {
                        if let Some(map) = obj.as_object_mut() {
                            map.insert(
                                "failure_report".to_string(),
                                serde_json::to_value(rep).unwrap_or(Value::Null),
                            );
                        }
                    }
                    obj
                })
                .collect(),
        )
    }

    fn detected_threads_json(out: &RebuildOutput) -> Value {
        serde_json::to_value(&out.detected_threads).unwrap_or_else(|_| json!([]))
    }

    fn split_threads_authoritative_vs_inferred(
        threads: &[hainbuch_core::threads::DetectedThread],
    ) -> (Value, Value, usize, usize) {
        let authoritative: Vec<&hainbuch_core::threads::DetectedThread> = threads
            .iter()
            .filter(|t| t.is_authoritative && t.verified && !t.inferred)
            .collect();
        let inferred: Vec<&hainbuch_core::threads::DetectedThread> = threads
            .iter()
            .filter(|t| !t.is_authoritative || !t.verified || t.inferred)
            .collect();
        let auth_count = authoritative.len();
        let inf_count = inferred.len();
        (
            serde_json::to_value(&authoritative).unwrap_or_else(|_| json!([])),
            serde_json::to_value(&inferred).unwrap_or_else(|_| json!([])),
            auth_count,
            inf_count,
        )
    }

    /// Single authoritative B-Rep topology count `(face_count, edge_count)` aligned with
    /// OpenCASCADE `TopExp::MapShapes` (`geometry_audit` / `mass_props` / `verify`) so
    /// `topology`, `inspect`, `cad_get_state`, and `verify` never contradict each other.
    fn authoritative_brep_counts(out: &RebuildOutput) -> (usize, usize) {
        let face_count = out
            .geometry_audit
            .as_ref()
            .map(|a| a.face_count as usize)
            .or_else(|| (out.mass_props.num_faces > 0).then_some(out.mass_props.num_faces as usize))
            .unwrap_or(out.mesh.faces.len());
        let edge_count = out
            .geometry_audit
            .as_ref()
            .map(|a| a.edge_count as usize)
            .or_else(|| (out.mass_props.num_edges > 0).then_some(out.mass_props.num_edges as usize))
            .unwrap_or(out.mesh.edges.len());
        (face_count, edge_count)
    }

    fn detected_knurls_json(out: &RebuildOutput) -> Value {
        serde_json::to_value(&out.detected_knurls).unwrap_or_else(|_| json!([]))
    }

    fn mass_props_json(out: &RebuildOutput) -> Value {
        let mp = &out.mass_props;
        let (face_count, edge_count) = Self::authoritative_brep_counts(out);
        let selectable_edge_count = out.mesh.edges.len();
        json!({
            "has_solid": out.solid.is_some(),
            "volume_mm3": mp.volume_mm3,
            "surface_area_mm2": mp.surface_area_mm2,
            "mass_grams": out.mass_grams,
            "center_of_mass_mm": mp.center_of_mass,
            "bbox_min_mm": mp.bbox_min,
            "bbox_max_mm": mp.bbox_max,
            "bbox_size_mm": [
                mp.bbox_max[0] - mp.bbox_min[0],
                mp.bbox_max[1] - mp.bbox_min[1],
                mp.bbox_max[2] - mp.bbox_min[2],
            ],
            "face_count": face_count,
            "edge_count": edge_count,
            "selectable_edge_count": selectable_edge_count,
            "seam_or_degenerated_edge_count": edge_count.saturating_sub(selectable_edge_count),
            "triangle_count": out.mesh.indices.len() / 3,
        })
    }

    fn state_summary_json(&self) -> Value {
        let dag = DependencyGraph::build(&self.doc.features);
        let features: Vec<Value> = self
            .doc
            .features
            .iter()
            .enumerate()
            .map(|(idx, f)| {
                let deps: Vec<FeatureId> = dag.parents_of(f.id).to_vec();
                let sk_report = self.last_build.sketch_reports.get(&f.id).map(|r| {
                    json!({
                        "status": format!("{:?}", r.status),
                        "dof": r.degrees_of_freedom,
                        "max_residual": r.max_residual,
                        "conflicting_constraints": r.conflicting_constraints,
                        "redundant_constraints": r.redundant_constraints,
                    })
                });
                json!({
                    "index": idx,
                    "id": f.id,
                    "name": f.name,
                    "badge": f.icon(),
                    "suppressed": f.suppressed,
                    "explicit_deps": deps,
                    "sketch_report": sk_report,
                })
            })
            .collect();

        let planes: Vec<Value> = self
            .last_build
            .resolved_planes
            .iter()
            .map(|p| {
                json!({
                    "name": p.name,
                    "is_standard": p.is_standard,
                    "feature_id": p.feature_id,
                    "base_plane": p.base_plane.map(|b| format!("{b:?}")),
                    "origin": p.frame.origin,
                    "u_axis": p.frame.u_axis,
                    "v_axis": p.frame.v_axis,
                    "normal": p.frame.normal,
                    "visible": p.visible,
                })
            })
            .collect();

        let params: Vec<Value> = self
            .doc
            .parameters
            .iter()
            .map(|p| {
                json!({
                    "name": p.name,
                    "expr": p.expr,
                    "value": self.last_build.resolved_parameters.get(&p.name).copied(),
                    "unit": p.unit,
                    "comment": p.comment,
                })
            })
            .collect();

        let bindings: Vec<Value> = self
            .doc
            .parameter_bindings
            .iter()
            .map(|b| {
                json!({
                    "feature_id": b.feature_id,
                    "field": b.field,
                    "expr": b.expr,
                })
            })
            .collect();

        let feature_timings =
            serde_json::to_value(&self.last_build.feature_timings).unwrap_or_else(|_| json!([]));
        let geometry_audit =
            serde_json::to_value(&self.last_build.geometry_audit).unwrap_or(Value::Null);
        let linked_audit = self.doc.audit_linked_cad_sources(Some(&self.last_build));
        let effective_verified = self.doc.has_verified_material()
            && (!linked_audit.has_linked_sources
                || (!linked_audit.drift_detected && linked_audit.effective_material_verified));
        let effective_status = if linked_audit.has_linked_sources {
            linked_audit.effective_material_status
        } else {
            self.doc.material_status
        };
        let effective_verified_mass = if effective_verified {
            self.doc.verified_mass_kg(&self.last_build)
        } else {
            None
        };
        let effective_display_name = if effective_verified {
            self.doc.material_display_name()
        } else {
            "Unassigned / Unknown"
        };
        let mut effective_prov = self.doc.material_provenance_effective();
        if linked_audit.has_linked_sources && linked_audit.drift_detected {
            effective_prov.status = MaterialAssignmentStatus::UnassignedUnknown;
            effective_prov.source_drift_detected = true;
            if effective_prov.source_drift_reason.is_none() {
                effective_prov.source_drift_reason = linked_audit.drift_reason.clone();
            }
            if linked_audit.detected_live_source_sha256.is_some() {
                effective_prov.detected_live_source_sha256 =
                    linked_audit.detected_live_source_sha256.clone();
            }
            if linked_audit.detected_live_material.is_some() {
                effective_prov.detected_live_material = linked_audit.detected_live_material;
            }
        }
        let drift_detected = linked_audit.drift_detected || effective_prov.source_drift_detected;
        let drift_reason = linked_audit
            .drift_reason
            .clone()
            .or_else(|| effective_prov.source_drift_reason.clone());
        let detected_live_sha = linked_audit
            .detected_live_source_sha256
            .clone()
            .or_else(|| effective_prov.detected_live_source_sha256.clone());
        let detected_live_mat = linked_audit
            .detected_live_material
            .or(effective_prov.detected_live_material);

        let (mesh_quality, inertia_kg_mm2) = if let Some(ref solid) = self.last_build.solid {
            let mp = &self.last_build.mass_props;
            let mq = self.last_build.mesh.audit_mesh_quality(Some(mp.volume_mm3));
            let mq_json = json!({
                "watertight": mq.watertight,
                "triangle_count": mq.triangle_count,
                "boundary_edge_count": mq.boundary_edge_count,
                "non_manifold_edge_count": mq.non_manifold_edge_count,
                "min_angle_deg": mq.min_angle_deg,
                "max_aspect_ratio": mq.max_aspect_ratio,
                "brep_volume_error_pct": mq.brep_volume_error_pct,
                "grade": mq.grade,
            });
            let inertia_json = if effective_verified {
                let inertia = solid.inertia_tensor();
                let mi = inertia.mass_inertia_kg_mm2(self.doc.material.density_g_cm3());
                let rog = inertia.radii_of_gyration_mm(mp.volume_mm3);
                json!({
                    "ixx": mi.ixx,
                    "iyy": mi.iyy,
                    "izz": mi.izz,
                    "i1": mi.i1,
                    "i2": mi.i2,
                    "i3": mi.i3,
                    "radii_of_gyration_mm": rog,
                })
            } else {
                Value::Null
            };
            (mq_json, inertia_json)
        } else {
            (Value::Null, Value::Null)
        };
        let config_names: Vec<String> = self
            .doc
            .configurations
            .iter()
            .map(|c| c.name.clone())
            .collect();

        let cstats = hainbuch_core::cache::cache_stats();
        let occt_mtx = hainbuch_kernel::occt_mutex_profile();
        let memory_telemetry = json!({
            "cache_entries": cstats.entries,
            "memory_bytes": cstats.memory_bytes,
            "native_occt_bytes": cstats.native_occt_bytes,
            "memory_budget_bytes": cstats.memory_budget_bytes,
            "evicted_pinned_count": cstats.evicted_pinned_count,
            "evicted_pinned_bytes": cstats.evicted_pinned_bytes,
            "process_rss_bytes": cstats.process_rss_bytes,
            "cache_hits": cstats.hits,
            "cache_misses": cstats.misses,
            "cache_evictions": cstats.evictions,
            "single_flight_coalesced": cstats.single_flight_coalesced,
            "occt_mutex": {
                "acquisitions": occt_mtx.acquisitions,
                "contended": occt_mtx.contended,
                "total_wait_ns": occt_mtx.total_wait_ns,
                "max_wait_ns": occt_mtx.max_wait_ns,
            },
        });

        let mut mass_props = Self::mass_props_json(&self.last_build);
        if let Some(mp_obj) = mass_props.as_object_mut() {
            if !effective_verified {
                mp_obj.insert("mass_grams".into(), json!(0.0));
            }
            mp_obj.insert("verified_mass_kg".into(), json!(effective_verified_mass));
            mp_obj.insert(
                "material_status".into(),
                serde_json::to_value(effective_status).unwrap_or_default(),
            );
        }
        let (
            authoritative_threads,
            inferred_thread_hints,
            authoritative_thread_count,
            inferred_thread_hint_count,
        ) = Self::split_threads_authoritative_vs_inferred(&self.last_build.detected_threads);
        let mut summary = json!({
            "ok": !self.last_build.has_errors(),
            "geometry_stale": self.last_build.geometry_stale,
            "blocked_feature_ids": self.last_build.blocked_feature_ids,
            "selective_cache_hits": self.last_build.selective_cache_hits,
            "part_name": self.doc.name,
            "material": if effective_verified {
                json!(format!("{:?}", self.doc.material))
            } else {
                Value::Null
            },
            "material_label": effective_display_name,
            "material_display_name": effective_display_name,
            "material_status": effective_status,
            "material_provenance": effective_prov,
            "verified_mass_kg": effective_verified_mass,
            "geometry_provenance": self.geometry_provenance_json(),
            "linked_source_audit": if linked_audit.has_linked_sources {
                serde_json::to_value(&linked_audit).unwrap_or(Value::Null)
            } else {
                Value::Null
            },
            "source_drift_detected": drift_detected,
            "source_drift_reason": drift_reason,
            "detected_live_source_sha256": detected_live_sha,
            "detected_live_material": detected_live_mat,
            "model_fingerprint_sha256": self.model_fingerprint(),
            "mass_properties": mass_props,
            "mesh_quality": mesh_quality,
            "inertia_kg_mm2": inertia_kg_mm2,
            "memory_telemetry": memory_telemetry,
            "last_operation_quality": self.last_build.last_operation_quality,
            "features": features,
            "feature_timings": feature_timings,
            "geometry_audit": geometry_audit,
            "configurations": config_names,
            "active_configuration": self.doc.active_configuration,
            "reference_planes": planes,
            "parameters": params,
            "parameter_bindings": bindings,
            "detected_threads": Self::detected_threads_json(&self.last_build),
            "authoritative_threads": authoritative_threads,
            "authoritative_thread_count": authoritative_thread_count,
            "inferred_thread_hints": inferred_thread_hints,
            "inferred_thread_hint_count": inferred_thread_hint_count,
            "detected_knurls": Self::detected_knurls_json(&self.last_build),
            "diagnostics": Self::diagnostics_json(&self.last_build),
            "has_drawing": self.last_drawing.is_some(),
            "drawing_only_gdt_count": self.drawing_only_gdt_count(),
            "can_undo": self.history.can_undo(),
            "can_redo": self.history.can_redo(),
            "undo_len": self.undo_len(),
            "redo_len": self.redo_len(),
            "doc_revision": self.doc_revision,
            "verification_gate_engaged": self.verification_gate_engaged,
            "verification_valid_for_current_model": self.is_verification_valid_for_current_model(),
        });
        if let Some(ref loss) = self.last_import_loss_report {
            if let Some(obj) = summary.as_object_mut() {
                obj.insert(
                    "lossy_neutral_format".into(),
                    json!(loss.lossy_neutral_format),
                );
                obj.insert("warnings".into(), json!(loss.warnings));
                obj.insert(
                    "interchange_loss_report".into(),
                    serde_json::to_value(loss).unwrap_or_default(),
                );
            }
        }
        if let Some(ref eg) = self.evidence_graph {
            let fem_node = eg.nodes.get(hainbuch_core::evidence::NODE_STRUCTURAL_FEM);
            if let Some(obj) = summary.as_object_mut() {
                obj.insert(
                    "evidence_summary".into(),
                    json!({
                        "model_hash": eg.model_hash.as_str(),
                        "overall_verdict": eg.overall_verdict,
                        "release_allowed": eg.release_allowed,
                        "graph_certificate_sha256": eg.graph_certificate_sha256,
                        "structural_fem_status": fem_node.map(|n| n.status),
                        "structural_fem_verdict": fem_node.map(|n| n.verdict),
                        "structural_fem_validation": fem_node.map(|n| n.validation),
                        "active_revision_key": eg.active_structural_fem_revision_key(),
                        "ledger_revision_count": eg.artifacts.structural_fem_ledger.len(),
                        "limiting_factors": eg.limiting_factors,
                    }),
                );
            }
        }
        if let (Some(ref asm), Some(ref asm_build)) =
            (&self.last_assembly, &self.last_assembly_build)
        {
            let asm_summary = Self::assembly_state_summary_json(asm, asm_build);
            if let Some(obj) = summary.as_object_mut() {
                obj.insert("assembly".into(), asm_summary);
                if self.active_target_is_assembly {
                    let has_drift = asm_build.has_any_material_source_drift();
                    let verified_mass_kg = asm_build.verified_total_mass_grams.map(|g| g / 1000.0);
                    obj.insert("active_document_kind".into(), json!("assembly"));
                    obj.insert("ok".into(), json!(!asm_build.has_blocking_errors()));
                    obj.insert("assembly_name".into(), json!(asm.name));
                    obj.insert(
                        "all_materials_verified".into(),
                        json!(asm_build.all_materials_verified),
                    );
                    obj.insert(
                        "unverified_material_components".into(),
                        json!(asm_build.unverified_material_components),
                    );
                    obj.insert(
                        "verified_total_mass_grams".into(),
                        json!(asm_build.verified_total_mass_grams),
                    );
                    obj.insert("verified_mass_kg".into(), json!(verified_mass_kg));
                    obj.insert(
                        "verified_center_of_gravity_mm".into(),
                        json!(asm_build.verified_center_of_gravity_mm),
                    );
                    obj.insert("has_material_source_drift".into(), json!(has_drift));
                    obj.insert(
                        "total_mass_grams".into(),
                        json!(asm_build.verified_total_mass_grams),
                    );
                    obj.insert(
                        "center_of_gravity_mm".into(),
                        json!(asm_build.verified_center_of_gravity_mm),
                    );
                    obj.insert(
                        "leaves".into(),
                        json!(Self::assembly_leaves_json(asm, asm_build)),
                    );
                    obj.insert(
                        "components".into(),
                        json!(Self::assembly_components_json(asm, asm_build)),
                    );
                    obj.insert("bom".into(), json!(asm_build.bom));
                    obj.insert(
                        "material_warnings".into(),
                        json!(asm_build.material_warnings),
                    );
                    obj.insert(
                        "has_blocking_errors".into(),
                        json!(asm_build.has_blocking_errors()),
                    );
                    if self.last_build.solid.is_none() {
                        obj.insert("material".into(), Value::Null);
                        let asm_mat_label = if asm_build.all_materials_verified && !has_drift {
                            "Assembly (All Materials Verified)"
                        } else {
                            "Unassigned / Unknown (Assembly Material Unverified)"
                        };
                        obj.insert("material_label".into(), json!(asm_mat_label));
                        obj.insert("material_display_name".into(), json!(asm_mat_label));
                        obj.insert(
                            "mass_properties".into(),
                            json!({
                                "mass_grams": asm_build.verified_total_mass_grams,
                                "verified_total_mass_grams": asm_build.verified_total_mass_grams,
                                "verified_mass_kg": verified_mass_kg,
                                "center_of_gravity_mm": asm_build.verified_center_of_gravity_mm,
                                "all_materials_verified": asm_build.all_materials_verified,
                                "has_material_source_drift": has_drift,
                            }),
                        );
                    }
                }
            }
        }
        summary
    }

    fn lookup_component_override_by_leaf_id(
        asm: &AssemblyDocument,
        fallback_comp_id: Option<u32>,
        leaf_id: &str,
    ) -> (Option<MaterialKind>, Option<String>) {
        let mut comp_ids: Vec<u32> = Vec::new();
        for raw_seg in leaf_id.split('/') {
            let clean = raw_seg.split(['#', '~']).next().unwrap_or(raw_seg);
            if clean == "root" {
                continue;
            }
            if let Some(id_str) = clean.strip_prefix("comp_") {
                if let Ok(cid) = id_str.parse::<u32>() {
                    comp_ids.push(cid);
                    continue;
                }
            }
            // Pattern/mirror suffix (`linpat_*`, `circpat_*`, `mirror_*`): stop descending.
            break;
        }
        if !comp_ids.is_empty() {
            let mut cur_asm = asm;
            for (i, &cid) in comp_ids.iter().enumerate() {
                let Some(comp) = cur_asm.components.iter().find(|c| c.id == cid) else {
                    return (None, None);
                };
                if i + 1 == comp_ids.len() {
                    let sha = cur_asm
                        .component_material_source_bindings
                        .get(&cid)
                        .cloned();
                    return (comp.material, sha);
                }
                match &comp.source {
                    ComponentSource::SubAssembly(sub) => {
                        cur_asm = sub;
                    }
                    _ => return (None, None),
                }
            }
        }
        if let Some(cid) = fallback_comp_id {
            if let Some(comp) = asm.components.iter().find(|c| c.id == cid) {
                let sha = asm.component_material_source_bindings.get(&cid).cloned();
                return (comp.material, sha);
            }
        }
        (None, None)
    }

    fn assembly_leaves_json(asm: &AssemblyDocument, build: &AssemblyBuildOutput) -> Vec<Value> {
        if !build.component_parts.is_empty() {
            build
                .component_parts
                .iter()
                .map(|p| {
                    let (comp_override, comp_override_sha) =
                        Self::lookup_component_override_by_leaf_id(asm, None, &p.leaf_id);
                    json!({
                        "leaf_id": p.leaf_id,
                        "name": p.name,
                        "part_number": p.part_number,
                        "component_override": comp_override,
                        "component_override_source_sha256": comp_override_sha,
                        "material_status": p.material_status,
                        "verified_material": p.verified_material,
                        "verified_mass_grams": p.verified_mass_grams,
                        "material_provenance_detail": p.material_provenance_detail,
                        "material_provenance_sha256": p.material_provenance_sha256,
                        "source_sha256": p.source_sha256,
                        "sidecar_sha256": p.sidecar_sha256,
                        "source_drift_detected": p.source_drift_detected,
                    })
                })
                .collect()
        } else {
            build
                .components
                .iter()
                .map(|c| {
                    let (comp_override, comp_override_sha) =
                        Self::lookup_component_override_by_leaf_id(asm, Some(c.id), &c.leaf_id);
                    json!({
                        "leaf_id": c.leaf_id,
                        "name": c.name,
                        "part_number": c.part_number,
                        "component_override": comp_override,
                        "component_override_source_sha256": comp_override_sha,
                        "material_status": c.material_status,
                        "verified_material": c.verified_material,
                        "verified_mass_grams": c.verified_mass_grams,
                        "source_drift_detected": c.source_drift_detected,
                    })
                })
                .collect()
        }
    }

    fn assembly_components_json(asm: &AssemblyDocument, build: &AssemblyBuildOutput) -> Vec<Value> {
        build
            .components
            .iter()
            .map(|c| {
                let (comp_override, comp_override_sha) =
                    Self::lookup_component_override_by_leaf_id(asm, Some(c.id), &c.leaf_id);
                json!({
                    "id": c.id,
                    "name": c.name,
                    "part_number": c.part_number,
                    "leaf_id": c.leaf_id,
                    "translation_mm": c.translation_mm,
                    "rotation_deg": c.rotation_deg,
                    "mass_grams": c.verified_mass_grams,
                    "component_override": comp_override,
                    "component_override_source_sha256": comp_override_sha,
                    "material_status": c.material_status,
                    "verified_material": c.verified_material,
                    "verified_mass_grams": c.verified_mass_grams,
                    "source_drift_detected": c.source_drift_detected,
                    "volume_mm3": c.volume_mm3,
                    "interferes": c.interferes,
                    "dof_status": build.dof_status.get(&c.id).map(|d| format!("{d:?}")),
                })
            })
            .collect()
    }

    fn assembly_state_summary_json(asm: &AssemblyDocument, build: &AssemblyBuildOutput) -> Value {
        let has_drift = build.has_any_material_source_drift();
        let verified_mass_kg = build.verified_total_mass_grams.map(|g| g / 1000.0);
        json!({
            "assembly_name": asm.name,
            "solve_status": format!("{:?}", build.solve_status),
            "total_remaining_dof": build.total_remaining_dof,
            "mate_residual_mm": build.mate_residual_mm,
            "mate_angular_residual_deg": build.mate_angular_residual_deg,
            "component_count": build.components.len(),
            "components": Self::assembly_components_json(asm, build),
            "leaves": Self::assembly_leaves_json(asm, build),
            "all_materials_verified": build.all_materials_verified,
            "unverified_material_components": build.unverified_material_components,
            "verified_total_mass_grams": build.verified_total_mass_grams,
            "verified_mass_kg": verified_mass_kg,
            "verified_center_of_gravity_mm": build.verified_center_of_gravity_mm,
            "has_material_source_drift": has_drift,
            "total_mass_grams": build.verified_total_mass_grams,
            "center_of_gravity_mm": build.verified_center_of_gravity_mm,
            "bom": build.bom,
            "missing_components": build.missing_components,
            "material_warnings": build.material_warnings,
            "has_blocking_errors": build.has_blocking_errors(),
            "has_compound_solid": build.compound_solid.is_some(),
        })
    }

    fn export_assembly_mass_report_checked(
        asm: &AssemblyDocument,
        build: &AssemblyBuildOutput,
        path: &Path,
    ) -> Result<usize, String> {
        if !build.all_materials_verified
            || build.has_any_material_source_drift()
            || build.verified_total_mass_grams.is_none()
            || build.verified_center_of_gravity_mm.is_none()
            || build.bom.iter().any(|b| !b.is_mass_verified())
        {
            let detail = if !build.unverified_material_components.is_empty() {
                build.unverified_material_components.join("; ")
            } else if !build.material_warnings.is_empty() {
                build.material_warnings.join("; ")
            } else {
                "assembly contains unverified or drifted component materials".to_string()
            };
            return Err(format!(
                "Cannot execute offline mass-report export (fail-closed): unverified or drifted assembly material provenance — {detail}"
            ));
        }
        if std::fs::symlink_metadata(path).is_ok_and(|m| m.file_type().is_symlink()) {
            return Err(format!(
                "Cannot export mass report: target path '{}' is a symlink",
                path.display()
            ));
        }
        let verified_mass_kg = build.verified_total_mass_grams.map(|g| g / 1000.0);
        let report = json!({
            "report_kind": "assembly_mass_report",
            "assembly_name": asm.name,
            "all_materials_verified": build.all_materials_verified,
            "has_material_source_drift": false,
            "unverified_material_components": build.unverified_material_components,
            "verified_total_mass_grams": build.verified_total_mass_grams,
            "verified_mass_kg": verified_mass_kg,
            "verified_center_of_gravity_mm": build.verified_center_of_gravity_mm,
            "bom": build.bom,
            "leaves": Self::assembly_leaves_json(asm, build),
        });
        let serialized = serde_json::to_string_pretty(&report)
            .map_err(|e| format!("Failed to serialize offline assembly mass report: {e}"))?;
        if let Some(parent) = path.parent().filter(|p| !p.as_os_str().is_empty()) {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("Failed to create mass report parent directory: {e}"))?;
        }
        std::fs::write(path, serialized.as_bytes())
            .map_err(|e| format!("Failed to write mass report '{}': {e}", path.display()))?;
        Ok(serialized.len())
    }

    /// Helper: executes a transactional mutation on `self.doc` supporting both `dry_run`
    /// and `auto_rollback_on_error` (default `true`).
    fn run_transactional<F>(
        &mut self,
        dry_run: bool,
        auto_rollback: bool,
        mutate: F,
    ) -> Result<(Option<FeatureId>, Value), ToolResult>
    where
        F: FnOnce(&mut PartDocument) -> Result<(Option<FeatureId>, Value), String>,
    {
        self.run_transactional_with_commit_hook(dry_run, auto_rollback, mutate, |_| Ok(()))
    }

    /// Helper: executes a transactional mutation on `self.doc` with a pre-commit side-effect hook
    /// (such as writing companion DXF/SVG exports). If `before_commit` fails, neither `self.doc`
    /// nor `self.history` (undo/redo stacks) is modified.
    fn run_transactional_with_commit_hook<F, B>(
        &mut self,
        dry_run: bool,
        auto_rollback: bool,
        mutate: F,
        before_commit: B,
    ) -> Result<(Option<FeatureId>, Value), ToolResult>
    where
        F: FnOnce(&mut PartDocument) -> Result<(Option<FeatureId>, Value), String>,
        B: FnOnce(&RebuildOutput) -> Result<(), ToolResult>,
    {
        let prev_doc = self.doc.clone();
        let prev_had_solid = self.last_build.solid.is_some();
        let prev_err_count = self
            .last_build
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .count();

        let mut working = self.doc.clone();
        let (created_id, extra) = match mutate(&mut working) {
            Ok(v) => v,
            Err(msg) => {
                return Err(ToolResult::err(msg, json!({ "rolled_back": true })));
            }
        };
        let new_fids: Vec<FeatureId> = working
            .features
            .iter()
            .map(|f| f.id)
            .filter(|fid| !prev_doc.features.iter().any(|pf| pf.id == *fid))
            .collect();
        for &nfid in &new_fids {
            if !working.tnp_face_refs.contains_key(&nfid)
                && !working.tnp_edge_refs.contains_key(&nfid)
            {
                working.auto_bind_tnp_for_feature(nfid, &self.last_build.tnp_registry);
            }
        }
        if let Some(fid) = created_id {
            let is_new_feature = !prev_doc.features.iter().any(|f| f.id == fid);
            if !is_new_feature {
                // Edited existing feature: clear stale TNP keys if its explicit face/edge references changed
                let prev_refs = prev_doc
                    .feature(fid)
                    .map(|f| f.kind.explicit_topo_ref_ids());
                let new_refs = working.feature(fid).map(|f| f.kind.explicit_topo_ref_ids());
                if prev_refs != new_refs {
                    working.tnp_face_refs.remove(&fid);
                    working.tnp_edge_refs.remove(&fid);
                }
            }
        }
        if let Err(msg) = self.canonicalize_part_paths_in_place(
            &mut working,
            self.hcproj_temp_dir.as_ref().map(|d| d.path()),
        ) {
            return Err(ToolResult::err(msg, json!({ "rolled_back": true })));
        }

        let (test_out, _linked_audit) = if dry_run {
            let mut dry_cache = RebuildCache::default();
            working.rebuild_incremental_and_reconcile(&mut dry_cache, self.deflection)
        } else {
            working.rebuild_incremental_and_reconcile(&mut self.cache, self.deflection)
        };
        let new_err_count = test_out
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .count();
        let any_new_feature_failed = new_fids.iter().any(|&fid| {
            test_out
                .diagnostics
                .iter()
                .any(|d| d.feature_id == fid && d.severity == Severity::Error)
        }) || created_id
            .map(|fid| {
                test_out
                    .diagnostics
                    .iter()
                    .any(|d| d.feature_id == fid && d.severity == Severity::Error)
            })
            .unwrap_or(false);
        let solid_destroyed_by_addition =
            prev_had_solid && test_out.solid.is_none() && !new_fids.is_empty();
        let failed =
            any_new_feature_failed || new_err_count > prev_err_count || solid_destroyed_by_addition;

        let solve_report_json = created_id.and_then(|fid| {
            test_out.sketch_reports.get(&fid).map(|rep| {
                json!({
                    "status": format!("{:?}", rep.status),
                    "degrees_of_freedom": rep.degrees_of_freedom,
                    "max_residual": rep.max_residual,
                    "conflicting_constraints": rep.conflicting_constraints,
                    "redundant_constraints": rep.redundant_constraints,
                })
            })
        });

        if dry_run {
            let mut resp = json!({
                "ok": !failed,
                "dry_run": true,
                "committed": false,
                "feature_id": created_id,
                "extra": extra,
                "evaluated_parameters": test_out.resolved_parameters,
                "mass_properties": Self::mass_props_json(&test_out),
                "diagnostics": Self::diagnostics_json(&test_out),
            });
            if let Some(sr) = solve_report_json {
                resp["solve_report"] = sr;
            }
            if let Some(ref hr) = test_out.last_heal_report {
                resp["heal_report"] = json!(hr);
            }
            return Ok((created_id, resp));
        }

        if failed && auto_rollback {
            // Preserve valid solid & history untouched; clear cache so next rebuild re-seeds cleanly
            self.cache.clear();
            return Err(ToolResult::err(
                "Operation produced CAD errors and was automatically rolled back",
                json!({
                    "rolled_back": true,
                    "attempted_feature_id": created_id,
                    "diagnostics": Self::diagnostics_json(&test_out),
                }),
            ));
        }

        if let Err(hook_err) = before_commit(&test_out) {
            self.cache.clear();
            return Err(hook_err);
        }

        self.push_undo_snapshot(prev_doc);
        self.doc = working;
        self.last_build = test_out;
        self.bump_doc_revision_and_invalidate_verification("document_edit");
        self.sync_session_evidence_if_present();

        let mut resp = json!({
            "ok": !failed,
            "dry_run": false,
            "committed": true,
            "rolled_back": false,
            "feature_id": created_id,
            "extra": extra,
            "mass_properties": Self::mass_props_json(&self.last_build),
            "diagnostics": Self::diagnostics_json(&self.last_build),
        });
        if let Some(sr) = solve_report_json {
            resp["solve_report"] = sr;
        }
        if let Some(ref hr) = self.last_build.last_heal_report {
            resp["heal_report"] = json!(hr);
        }
        Ok((created_id, resp))
    }

    // -------------------------------------------------------------------------
    // Tool 1: cad_new_part
    // -------------------------------------------------------------------------
    fn tool_new_part(&mut self, args: &Value) -> ToolResult {
        let template = args
            .get("template")
            .and_then(|v| v.as_str())
            .unwrap_or("empty");
        let name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or("AgentPart");

        let parsed_material = if let Some(mat_str) = args.get("material").and_then(|v| v.as_str()) {
            if let Some(m) = parse_material(mat_str) {
                Some(m)
            } else {
                return ToolResult::err(
                    format!("Unknown material '{mat_str}'"),
                    json!({ "valid": ["42CrMo4", "6061", "304", "Ti6Al4V", "Brass", "POM", "CFRP", "Inconel718", "AZ91D", "CCMR", "Rubber"] }),
                );
            }
        } else {
            None
        };

        let thread_designation = match args.get("thread_designation") {
            None | Some(Value::Null) => None,
            Some(Value::String(s)) => {
                let t = s.trim();
                if t.is_empty() {
                    None
                } else {
                    Some(t.to_string())
                }
            }
            Some(_) => {
                return ToolResult::err(
                    "'thread_designation' must be a string",
                    json!({ "field": "thread_designation" }),
                );
            }
        };
        let modeled_thread_3d = match args.get("modeled_thread_3d") {
            None | Some(Value::Null) => false,
            Some(Value::Bool(b)) => *b,
            Some(_) => {
                return ToolResult::err(
                    "'modeled_thread_3d' must be a boolean",
                    json!({ "field": "modeled_thread_3d" }),
                );
            }
        };
        if modeled_thread_3d && thread_designation.is_none() {
            return ToolResult::err(
                "'modeled_thread_3d' requires 'thread_designation'",
                json!({ "field": "modeled_thread_3d" }),
            );
        }

        let mut next_doc = match template.to_ascii_lowercase().as_str() {
            "sample_flange" | "flange" | "hainbuch_flange" => {
                let mut d = if let Some(ref desig) = thread_designation {
                    match PartDocument::sample_hainbuch_flange_threaded(desig, modeled_thread_3d) {
                        Ok(doc) => doc,
                        Err(e) => {
                            return ToolResult::err(
                                e,
                                json!({
                                    "template": template,
                                    "thread_designation": desig,
                                    "modeled_thread_3d": modeled_thread_3d,
                                }),
                            );
                        }
                    }
                } else {
                    PartDocument::sample_hainbuch_flange()
                };
                if args.get("name").is_some() {
                    d.name = name.to_string();
                }
                d
            }
            _ => {
                if let Some(ref desig) = thread_designation {
                    return ToolResult::err(
                        format!(
                            "'thread_designation' ('{desig}') requires template 'flange' or 'sample_flange'"
                        ),
                        json!({
                            "template": template,
                            "thread_designation": desig,
                        }),
                    );
                }
                PartDocument::empty(name)
            }
        };
        if let Some(m) = parsed_material {
            next_doc.assign_material_explicit(m);
        }

        self.push_undo_snapshot(self.doc.clone());
        self.doc = next_doc;
        self.cache = RebuildCache::default();
        self.clear_auxiliary_session_caches();
        self.bump_doc_revision_and_invalidate_verification("cad_new_part");
        self.rebuild();
        ToolResult::ok(self.state_summary_json())
    }

    // -------------------------------------------------------------------------
    // Tool 2: cad_open
    // -------------------------------------------------------------------------
    fn tool_open(&mut self, args: &Value) -> ToolResult {
        let Some(path_str) = args.get("path").and_then(|v| v.as_str()) else {
            return ToolResult::err("Missing required 'path' string", json!({}));
        };
        let confirm_linked_refresh = match args.get("confirm_linked_source_refresh") {
            None | Some(Value::Null) => false,
            Some(v) => match v.as_bool() {
                Some(b) => b,
                None => {
                    return ToolResult::err(
                        "'confirm_linked_source_refresh' must be a boolean",
                        json!({ "path": path_str }),
                    );
                }
            },
        };
        let explicit_material: Option<MaterialKind> = match args.get("material") {
            None | Some(Value::Null) => None,
            Some(v) => {
                let Some(mat_str) = v.as_str() else {
                    return ToolResult::err(
                        "'material' must be a string",
                        json!({ "path": path_str }),
                    );
                };
                match parse_material(mat_str) {
                    Some(mat) => Some(mat),
                    None => {
                        return ToolResult::err(
                            format!("Unknown material '{mat_str}'"),
                            json!({ "path": path_str, "material": mat_str }),
                        );
                    }
                }
            }
        };
        let path = match self.resolve_sandboxed_path(path_str) {
            Ok(p) => p,
            Err(e) => return ToolResult::err(e, json!({ "path": path_str })),
        };
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();

        if ext == "hcasm" {
            let res = self.tool_assembly_run(&json!({
                "mode": "open",
                "path": path_str,
            }));
            if !res.is_error {
                self.bump_doc_revision_and_invalidate_verification("cad_open:hcasm");
            }
            return res;
        }

        if matches!(
            ext.as_str(),
            "step" | "stp" | "iges" | "igs" | "brep" | "brp" | "stl"
        ) {
            if !path.is_file() {
                return ToolResult::err(
                    format!("CAD file not found: {}", path.display()),
                    json!({ "path": path_str }),
                );
            }
            let stem = path
                .file_stem()
                .and_then(|s| s.to_str())
                .filter(|s| !s.is_empty())
                .unwrap_or("ImportedCAD");
            let mut imported_doc = PartDocument::empty(stem);
            // Fail closed upfront until verified ISO 10303 material or verified sidecar is proven.
            imported_doc.material_status = MaterialAssignmentStatus::UnassignedUnknown;
            imported_doc.push_feature(
                format!("CAD_Import_{stem}"),
                FeatureKind::ImportedStep { path: path.clone() },
            );
            let prev_doc = std::mem::replace(&mut self.doc, imported_doc);
            let prev_cache = std::mem::take(&mut self.cache);
            self.rebuild();
            if self.last_build.solid.is_none() {
                let diags = Self::diagnostics_json(&self.last_build);
                self.doc = prev_doc;
                self.cache = prev_cache;
                self.rebuild();
                return ToolResult::err(
                    format!(
                        "Failed to import CAD file '{}': no valid solid produced",
                        path.display()
                    ),
                    json!({ "diagnostics": diags }),
                );
            }
            self.doc
                .record_step_import_provenance(&self.last_build.step_import_reports);
            self.doc
                .apply_cad_import_provenance(&path, &self.last_build);
            if let Some(mat) = explicit_material {
                self.doc
                    .assign_material_explicit_with_build(mat, &self.last_build);
            }
            self.last_build.mass_grams =
                Self::compute_verified_mass_grams(&self.doc, &self.last_build);
            if matches!(ext.as_str(), "step" | "stp") {
                let _ = self.doc.hydrate_step_semantic_pmi(
                    &path,
                    &self.last_build.mesh,
                    &self.last_build.tnp_registry,
                );
            }
            let import_loss = assess_neutral_import_loss(&self.doc, &path, Some(&self.last_build));
            if matches!(ext.as_str(), "iges" | "igs") {
                let fid = self.doc.features.first().map(|f| f.id).unwrap_or(1);
                for warn_msg in &import_loss.warnings {
                    self.last_build.diagnostics.push(FeatureDiagnostic::warning(
                        fid,
                        DiagCode::Kernel,
                        warn_msg.clone(),
                    ));
                }
            }
            self.push_undo_snapshot(prev_doc);
            self.clear_auxiliary_session_caches();
            self.last_import_loss_report = Some(import_loss);
            self.bump_doc_revision_and_invalidate_verification("cad_open:cad_import");
            return ToolResult::ok(self.state_summary_json());
        }

        let (mut loaded, loaded_drawing, loaded_assembly, next_hcproj_dir, loaded_evidence) = if ext
            == "hcproj"
        {
            let extract_dir = match PrivateTempDir::new("hcproj") {
                Ok(d) => d,
                Err(e) => {
                    return ToolResult::err(
                        format!("Failed to allocate private temp dir for .hcproj: {e}"),
                        json!({}),
                    );
                }
            };
            match ProjectPackage::open_hcproj(&path, extract_dir.path()) {
                Ok(mut pkg) => {
                    if let Err(e) = self
                        .canonicalize_part_paths_in_place(&mut pkg.part, Some(extract_dir.path()))
                    {
                        return ToolResult::err(e, json!({ "path": path_str }));
                    }
                    if let Some(ref mut asm) = pkg.assembly {
                        if let Err(e) =
                            self.canonicalize_assembly_paths_in_place(asm, Some(extract_dir.path()))
                        {
                            return ToolResult::err(e, json!({ "path": path_str }));
                        }
                    }
                    let restored_graph = match pkg.evidence_envelope {
                        Some(env) => match env.into_verified_graph() {
                            Ok(g) => Some(g),
                            Err(e) => {
                                return ToolResult::err(
                                        format!(
                                            "Failed to verify persisted evidence envelope in .hcproj: {e}"
                                        ),
                                        json!({ "path": path_str }),
                                    );
                            }
                        },
                        None => None,
                    };
                    (
                        pkg.part,
                        pkg.drawing,
                        pkg.assembly,
                        Some(extract_dir),
                        restored_graph,
                    )
                }
                Err(e) => {
                    return ToolResult::err(format!("Failed to open .hcproj: {e}"), json!({}))
                }
            }
        } else {
            match PartDocument::load_from_file_with_evidence(&path) {
                Ok((mut doc, opt_env)) => {
                    if let Err(e) = self.canonicalize_part_paths_in_place(&mut doc, None) {
                        return ToolResult::err(e, json!({ "path": path_str }));
                    }
                    let restored_graph = match opt_env {
                        Some(env) => match env.into_verified_graph() {
                            Ok(g) => Some(g),
                            Err(e) => {
                                return ToolResult::err(
                                        format!(
                                            "Failed to verify persisted evidence envelope in .hcad: {e}"
                                        ),
                                        json!({ "path": path_str }),
                                    );
                            }
                        },
                        None => None,
                    };
                    (doc, None, None, None, restored_graph)
                }
                Err(e) => return ToolResult::err(format!("Failed to open .hcad: {e}"), json!({})),
            }
        };

        let mut next_cache = RebuildCache::default();
        let (mut next_build, _open_audit) =
            loaded.rebuild_incremental_and_reconcile(&mut next_cache, self.deflection);
        if confirm_linked_refresh {
            if let Err(e) = loaded.confirm_linked_cad_source_refresh(&next_build, explicit_material)
            {
                let audit = loaded.audit_linked_cad_sources(Some(&next_build));
                return ToolResult::err(
                    e,
                    json!({
                        "path": path_str,
                        "confirm_linked_source_refresh": true,
                        "rolled_back": true,
                        "material_status": loaded.material_status,
                        "material_provenance": loaded.material_provenance_effective(),
                        "linked_source_audit": if audit.has_linked_sources {
                            serde_json::to_value(&audit).unwrap_or(Value::Null)
                        } else {
                            Value::Null
                        },
                        "source_drift_detected": audit.drift_detected,
                        "source_drift_reason": audit.drift_reason,
                        "detected_live_source_sha256": audit.detected_live_source_sha256,
                        "detected_live_material": audit.detected_live_material,
                    }),
                );
            }
            next_build.mass_grams = Self::compute_verified_mass_grams(&loaded, &next_build);
        } else if let Some(mat) = explicit_material {
            loaded.assign_material_explicit_with_build(mat, &next_build);
            let _ = loaded.reconcile_linked_cad_sources(Some(&next_build));
            next_build.mass_grams = Self::compute_verified_mass_grams(&loaded, &next_build);
        }

        self.push_undo_snapshot(self.doc.clone());
        self.doc = loaded;
        self.cache = next_cache;
        self.last_build = next_build;
        self.last_drawing = loaded_drawing;
        self.last_assembly = loaded_assembly;
        self.last_assembly_build = None;
        self.active_target_is_assembly = false;
        self.hcproj_temp_dir = next_hcproj_dir;
        self.evidence_graph = loaded_evidence;
        self.last_import_loss_report = None;
        self.last_fem_config = self
            .evidence_graph
            .as_ref()
            .and_then(|g| g.expected_fem_config.clone());
        self.bump_doc_revision_and_invalidate_verification(if confirm_linked_refresh {
            "cad_open:confirm_linked_source_refresh"
        } else {
            "cad_open"
        });
        self.sync_session_evidence_if_present();
        let mut summary = self.state_summary_json();
        if confirm_linked_refresh {
            if let Some(obj) = summary.as_object_mut() {
                obj.insert("linked_source_refresh_confirmed".into(), json!(true));
            }
        }
        ToolResult::ok(summary)
    }

    // -------------------------------------------------------------------------
    // Tool 3: cad_save
    // -------------------------------------------------------------------------
    fn tool_save(&mut self, args: &Value) -> ToolResult {
        let Some(path_str) = args
            .get("path")
            .or_else(|| args.get("output_path"))
            .and_then(|v| v.as_str())
        else {
            return ToolResult::err("Missing required 'path' string", json!({}));
        };
        let path = match self.resolve_sandboxed_output_path(path_str) {
            Ok(p) => p,
            Err(e) => return ToolResult::err(e, json!({ "path": path_str })),
        };
        let ext = path
            .extension()
            .and_then(|s| s.to_str())
            .unwrap_or("")
            .to_ascii_lowercase();
        if !matches!(ext.as_str(), "hcad" | "hcproj") {
            return ToolResult::err(
                format!(
                    "Unsupported save file extension '{}' for '{}' (expected '.hcad' or '.hcproj')",
                    if ext.is_empty() {
                        "<none>".to_string()
                    } else {
                        format!(".{ext}")
                    },
                    path.display()
                ),
                json!({
                    "path": path_str,
                    "extension": ext,
                    "valid_extensions": ["hcad", "hcproj"],
                    "file_written": false,
                }),
            );
        }
        let allow_discard_drawing_annotations = match args.get("allow_discard_drawing_annotations")
        {
            None | Some(Value::Null) => false,
            Some(v) => match v.as_bool() {
                Some(b) => b,
                None => {
                    return ToolResult::err(
                        "'allow_discard_drawing_annotations' must be a boolean",
                        json!({ "path": path_str, "file_written": false }),
                    );
                }
            },
        };
        let (
            unpersisted_drawing_total,
            drawing_only_gdt_count,
            drawing_only_datum_count,
            manual_dimensions_count,
            weld_symbols_count,
        ) = self.unpersisted_drawing_only_counts();
        let drawing_loss_warning = if ext == "hcad" && unpersisted_drawing_total > 0 {
            Some(format!(
                "Format '.hcad' speichert nur das 3D-PartDocument (Model-PMI), NICHT das 2D-DrawingDocument: {unpersisted_drawing_total} DrawingOnly-Annotation(en) ({drawing_only_gdt_count} GD&T, {drawing_only_datum_count} Bezuege, {manual_dimensions_count} manuelle Masse, {weld_symbols_count} Schweissnahtsymbole) wuerden verloren gehen. Bitte als '.hcproj' speichern oder GD&T in Model-PMI uebernehmen."
            ))
        } else {
            None
        };
        if ext == "hcad" && unpersisted_drawing_total > 0 && !allow_discard_drawing_annotations {
            let warn = drawing_loss_warning.unwrap_or_default();
            return ToolResult::err(
                format!(
                    "Refusing silent loss of {unpersisted_drawing_total} unpersisted DrawingOnly annotation(s) when saving to '.hcad' ({drawing_only_gdt_count} GD&T callout(s), {drawing_only_datum_count} datum tag(s), {manual_dimensions_count} manual dimension(s), {weld_symbols_count} weld symbol(s)). Save as '.hcproj' to preserve all drawing annotations losslessly, or explicitly pass 'allow_discard_drawing_annotations': true."
                ),
                json!({
                    "path": path_str,
                    "format": "hcad",
                    "file_written": false,
                    "recommended_format": "hcproj",
                    "unpersisted_drawing_annotations_count": unpersisted_drawing_total,
                    "drawing_only_gdt_count": drawing_only_gdt_count,
                    "drawing_only_datum_count": drawing_only_datum_count,
                    "manual_dimensions_count": manual_dimensions_count,
                    "weld_symbols_count": weld_symbols_count,
                    "warnings": [warn],
                }),
            );
        }
        let mut doc_to_save = self.doc.clone();
        let extra_root = self
            .hcproj_temp_dir
            .as_ref()
            .map(|d| d.path().to_path_buf());
        if let Err(e) =
            self.canonicalize_part_paths_in_place(&mut doc_to_save, extra_root.as_deref())
        {
            return ToolResult::err(e, json!({ "path": path_str }));
        }
        // Fail-closed reconciliation before save (for BOTH .hcad and .hcproj): never persist stale
        // linked_source_sha256 or stale Verified/Explicit material status when a linked STEP drifted!
        let save_audit = doc_to_save.reconcile_linked_cad_sources(Some(&self.last_build));
        if save_audit.has_linked_sources && save_audit.drift_detected {
            let _ = self.reconcile_linked_sources_live("linked_source_drift_on_save");
        }
        let mut asm_to_save = self.last_assembly.clone();
        if let Some(ref mut asm) = asm_to_save {
            if let Err(e) = self.canonicalize_assembly_paths_in_place(asm, extra_root.as_deref()) {
                return ToolResult::err(e, json!({ "path": path_str }));
            }
        }
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = std::fs::create_dir_all(parent);
            }
        }

        let evidence_envelope = self
            .evidence_graph
            .as_ref()
            .map(hainbuch_core::evidence::EngineeringEvidenceGraph::to_persisted_envelope);

        if ext == "hcproj" {
            let pkg = ProjectPackage::from_part_with_evidence(
                doc_to_save.clone(),
                self.last_drawing.clone(),
                asm_to_save.clone(),
                evidence_envelope,
            );
            match pkg.save_hcproj(&path) {
                Ok(manifest) => {
                    self.doc = doc_to_save;
                    self.last_assembly = asm_to_save;
                    let mut payload = json!({
                        "ok": true,
                        "format": "hcproj",
                        "path": path.to_string_lossy(),
                        "model_fingerprint_sha256": self.model_fingerprint(),
                        "manifest_entries": manifest.sha256_inventory.len(),
                        "evidence_persisted": self.evidence_graph.is_some(),
                        "drawing_persisted": self.last_drawing.is_some(),
                        "drawing_only_gdt_count": drawing_only_gdt_count,
                    });
                    if let Some(obj) = payload.as_object_mut() {
                        self.attach_document_provenance_fields_with_audit(obj, &save_audit);
                    }
                    ToolResult::ok(payload)
                }
                Err(e) => ToolResult::err(format!("Failed to save .hcproj: {e}"), json!({})),
            }
        } else {
            match doc_to_save.save_to_file_with_evidence(&path, evidence_envelope.as_ref()) {
                Ok(()) => {
                    self.doc = doc_to_save;
                    self.last_assembly = asm_to_save;
                    let mut payload = json!({
                        "ok": true,
                        "format": "hcad",
                        "path": path.to_string_lossy(),
                        "model_fingerprint_sha256": self.model_fingerprint(),
                        "evidence_persisted": self.evidence_graph.is_some(),
                        "drawing_only_gdt_count": drawing_only_gdt_count,
                        "discarded_drawing_annotations_count": unpersisted_drawing_total,
                    });
                    if let Some(obj) = payload.as_object_mut() {
                        if let Some(warn) = drawing_loss_warning {
                            obj.insert("warnings".into(), json!([warn]));
                        }
                        self.attach_document_provenance_fields_with_audit(obj, &save_audit);
                    }
                    ToolResult::ok(payload)
                }
                Err(e) => ToolResult::err(format!("Failed to save .hcad: {e}"), json!({})),
            }
        }
    }

    // -------------------------------------------------------------------------
    // Tool 4: cad_get_state
    // -------------------------------------------------------------------------
    fn tool_get_state(&self) -> ToolResult {
        ToolResult::ok(self.state_summary_json())
    }

    // -------------------------------------------------------------------------
    // Tool 5: cad_inspect_topology
    // -------------------------------------------------------------------------
    fn tool_inspect_topology(&self, args: &Value) -> ToolResult {
        let kind = args.get("kind").and_then(|v| v.as_str()).unwrap_or("both");
        let planar_only = args
            .get("planar_only")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let cylindrical_only = args
            .get("cylindrical_only")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let circular_only = args
            .get("circular_only")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let normal_hint = parse_vec3_opt(args.get("normal_hint"));
        let normal_dot_min = args
            .get("normal_dot_min")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.7);
        let min_y = args.get("min_y").and_then(|v| v.as_f64());
        let max_y = args.get("max_y").and_then(|v| v.as_f64());
        let explicit_limit: Option<usize> = match args.get("limit") {
            None | Some(Value::Null) => None,
            Some(v) => match v.as_u64() {
                Some(n) if n >= 1 => Some((n as usize).clamp(1, 100_000)),
                _ => {
                    return ToolResult::err(
                        "'limit' must be a positive integer >= 1",
                        json!({ "limit": v }),
                    );
                }
            },
        };

        let include_faces = matches!(kind, "both" | "faces" | "face");
        let include_edges = matches!(kind, "both" | "edges" | "edge");

        let all_matched_faces: Vec<Value> = if include_faces {
            self.last_build
                .mesh
                .faces
                .iter()
                .filter(|f| {
                    if planar_only && !f.is_planar {
                        return false;
                    }
                    if cylindrical_only && !f.is_cylindrical {
                        return false;
                    }
                    if let Some(nh) = normal_hint {
                        let nlen = (nh[0] * nh[0] + nh[1] * nh[1] + nh[2] * nh[2]).sqrt();
                        if nlen > 1e-6 {
                            let dot = (f.normal[0] as f64 * nh[0]
                                + f.normal[1] as f64 * nh[1]
                                + f.normal[2] as f64 * nh[2])
                                / nlen;
                            if dot < normal_dot_min {
                                return false;
                            }
                        }
                    }
                    if let Some(lo) = min_y {
                        if (f.centroid[1] as f64) < lo {
                            return false;
                        }
                    }
                    if let Some(hi) = max_y {
                        if (f.centroid[1] as f64) > hi {
                            return false;
                        }
                    }
                    true
                })
                .map(|f| {
                    let tnp_key = self
                        .last_build
                        .tnp_registry
                        .face_id_to_key
                        .get(&f.id)
                        .and_then(|k| serde_json::to_value(k).ok())
                        .unwrap_or(Value::Null);
                    json!({
                        "id": f.id,
                        "tnp_key": tnp_key,
                        "surface_type": format!("{:?}", f.surface_type),
                        "is_planar": f.is_planar,
                        "is_cylindrical": f.is_cylindrical,
                        "is_internal": f.is_internal,
                        "radius_mm": f.radius_mm,
                        "axis_origin_mm": f.axis_origin,
                        "area_mm2": f.area_mm2,
                        "centroid_mm": f.centroid,
                        "normal": f.normal,
                        "bbox_min_mm": f.bbox_min,
                        "bbox_max_mm": f.bbox_max,
                    })
                })
                .collect()
        } else {
            Vec::new()
        };

        let all_matched_edges: Vec<Value> = if include_edges {
            self.last_build
                .mesh
                .edges
                .iter()
                .filter(|e| {
                    if circular_only && !e.is_circular {
                        return false;
                    }
                    if let Some(lo) = min_y {
                        if (e.midpoint[1] as f64) < lo {
                            return false;
                        }
                    }
                    if let Some(hi) = max_y {
                        if (e.midpoint[1] as f64) > hi {
                            return false;
                        }
                    }
                    true
                })
                .map(|e| {
                    json!({
                        "id": e.id,
                        "curve_type": format!("{:?}", e.curve_type),
                        "is_circular": e.is_circular,
                        "radius_mm": e.radius_mm,
                        "length_mm": e.length_mm,
                        "midpoint_mm": e.midpoint,
                        "tangent": e.tangent,
                        "face_ids": e.face_ids,
                        "bbox_min_mm": e.bbox_min,
                        "bbox_max_mm": e.bbox_max,
                    })
                })
                .collect()
        } else {
            Vec::new()
        };

        let matched_faces_total = all_matched_faces.len();
        let matched_edges_total = all_matched_edges.len();
        let faces_truncated = explicit_limit.is_some_and(|lim| matched_faces_total > lim);
        let edges_truncated = explicit_limit.is_some_and(|lim| matched_edges_total > lim);
        let faces: Vec<Value> = match explicit_limit {
            Some(lim) => all_matched_faces.into_iter().take(lim).collect(),
            None => all_matched_faces,
        };
        let edges: Vec<Value> = match explicit_limit {
            Some(lim) => all_matched_edges.into_iter().take(lim).collect(),
            None => all_matched_edges,
        };
        let (total_faces, total_edges) = Self::authoritative_brep_counts(&self.last_build);
        let selectable_edges = self.last_build.mesh.edges.len();
        let (
            authoritative_threads,
            inferred_thread_hints,
            authoritative_thread_count,
            inferred_thread_hint_count,
        ) = Self::split_threads_authoritative_vs_inferred(&self.last_build.detected_threads);

        ToolResult::ok(json!({
            "ok": true,
            "has_solid": self.last_build.solid.is_some(),
            "total_faces": total_faces,
            "total_edges": total_edges,
            "selectable_edges": selectable_edges,
            "seam_or_degenerated_edges": total_edges.saturating_sub(selectable_edges),
            "matched_faces": matched_faces_total,
            "matched_edges": matched_edges_total,
            "returned_faces": faces.len(),
            "returned_edges": edges.len(),
            "faces_truncated": faces_truncated,
            "edges_truncated": edges_truncated,
            "truncated": faces_truncated || edges_truncated,
            "limit": explicit_limit,
            "faces": faces,
            "edges": edges,
            "split_ancestry": serde_json::to_value(&self.last_build.tnp_registry.split_ancestry)
                .unwrap_or_else(|_| json!([])),
            "detected_threads": Self::detected_threads_json(&self.last_build),
            "authoritative_threads": authoritative_threads,
            "authoritative_thread_count": authoritative_thread_count,
            "inferred_thread_hints": inferred_thread_hints,
            "inferred_thread_hint_count": inferred_thread_hint_count,
            "detected_knurls": Self::detected_knurls_json(&self.last_build),
        }))
    }

    // -------------------------------------------------------------------------
    // Tool 6: cad_add_ref_plane
    // -------------------------------------------------------------------------
    fn tool_add_ref_plane(&mut self, args: &Value) -> ToolResult {
        let name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or("Ebene")
            .to_string();
        let mode = args
            .get("mode")
            .and_then(|v| v.as_str())
            .unwrap_or("offset_angle");
        let visible = args
            .get("visible")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);

        let (plane_ref, def) = match mode {
            "offset_angle" => {
                let base = parse_base_plane(
                    args.get("base_plane")
                        .or_else(|| args.get("plane"))
                        .and_then(|v| v.as_str())
                        .unwrap_or("top"),
                )
                .unwrap_or(BasePlane::Top);
                let parent_plane_id = match parse_opt_strict_u32(args, "parent_plane_id") {
                    Ok(v) => v,
                    Err(e) => return ToolResult::err(e, json!({})),
                };
                let offset_mm = args
                    .get("offset_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                let angle_deg = args
                    .get("angle_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                let angle_v_deg = args
                    .get("angle_v_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                if !offset_mm.is_finite()
                    || offset_mm.abs() > 1.0e6
                    || !angle_deg.is_finite()
                    || !angle_v_deg.is_finite()
                {
                    return ToolResult::err(
                        "offset_mm (|offset| <= 1e6), angle_deg, and angle_v_deg must be finite",
                        json!({}),
                    );
                }
                (
                    PlaneRef::with_angle(base, offset_mm, angle_deg),
                    RefPlaneDef::OffsetAngle {
                        parent_plane_id,
                        base,
                        offset_mm,
                        angle_deg,
                        angle_v_deg,
                    },
                )
            }
            "parallel_to_face" => {
                let Some(fid_val) = args.get("face_id") else {
                    return ToolResult::err(
                        "parallel_to_face requires integer 'face_id'",
                        json!({}),
                    );
                };
                let fid = match parse_strict_u32(fid_val, "face_id") {
                    Ok(v) => v,
                    Err(e) => return ToolResult::err(e, json!({})),
                };
                let Some(fi) = self.last_build.mesh.faces.iter().find(|f| f.id == fid) else {
                    return ToolResult::err(
                        format!("Face #{fid} not found in active solid"),
                        json!({}),
                    );
                };
                let offset_mm = args
                    .get("offset_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                if !offset_mm.is_finite() || offset_mm.abs() > 1.0e6 {
                    return ToolResult::err(
                        "parallel_to_face offset_mm must be finite and |offset| <= 1e6",
                        json!({}),
                    );
                }
                (
                    PlaneRef::new(BasePlane::Top, offset_mm),
                    RefPlaneDef::ParallelToFace {
                        face_id: fid,
                        face_signature: FaceSignature::from(fi),
                        offset_mm,
                    },
                )
            }
            "midplane_between_faces" => {
                let (Some(v1), Some(v2)) = (
                    args.get("face1_id").or_else(|| args.get("face_a")),
                    args.get("face2_id").or_else(|| args.get("face_b")),
                ) else {
                    return ToolResult::err(
                        "midplane_between_faces requires 'face1_id' and 'face2_id'",
                        json!({}),
                    );
                };
                let f1 = match parse_strict_u32(v1, "face1_id") {
                    Ok(v) => v,
                    Err(e) => return ToolResult::err(e, json!({})),
                };
                let f2 = match parse_strict_u32(v2, "face2_id") {
                    Ok(v) => v,
                    Err(e) => return ToolResult::err(e, json!({})),
                };
                let (Some(fi1), Some(fi2)) = (
                    self.last_build.mesh.faces.iter().find(|f| f.id == f1),
                    self.last_build.mesh.faces.iter().find(|f| f.id == f2),
                ) else {
                    return ToolResult::err(
                        "One or both face IDs not found in active solid",
                        json!({}),
                    );
                };
                (
                    PlaneRef::new(BasePlane::Top, 0.0),
                    RefPlaneDef::MidplaneBetweenFaces {
                        face1_id: f1,
                        face1_signature: FaceSignature::from(fi1),
                        face2_id: f2,
                        face2_signature: FaceSignature::from(fi2),
                    },
                )
            }
            "tangent_to_cylinder" => {
                let Some(fid_val) = args.get("face_id") else {
                    return ToolResult::err(
                        "tangent_to_cylinder requires cylindrical 'face_id'",
                        json!({}),
                    );
                };
                let fid = match parse_strict_u32(fid_val, "face_id") {
                    Ok(v) => v,
                    Err(e) => return ToolResult::err(e, json!({})),
                };
                let Some(fi) = self.last_build.mesh.faces.iter().find(|f| f.id == fid) else {
                    return ToolResult::err(
                        format!("Face #{fid} not found in active solid"),
                        json!({}),
                    );
                };
                let angle_deg = args
                    .get("angle_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                if !angle_deg.is_finite() {
                    return ToolResult::err(
                        "tangent_to_cylinder angle_deg must be finite",
                        json!({}),
                    );
                }
                (
                    PlaneRef::new(BasePlane::Right, 0.0),
                    RefPlaneDef::TangentToCylinder {
                        face_id: fid,
                        face_signature: FaceSignature::from(fi),
                        angle_deg,
                    },
                )
            }
            "through_three_points" => {
                let (Some(p1), Some(p2), Some(p3)) = (
                    parse_vec3_opt(args.get("p1")),
                    parse_vec3_opt(args.get("p2")),
                    parse_vec3_opt(args.get("p3")),
                ) else {
                    return ToolResult::err(
                        "through_three_points requires 3D arrays 'p1', 'p2', 'p3'",
                        json!({}),
                    );
                };
                (
                    PlaneRef::new(BasePlane::Top, 0.0),
                    RefPlaneDef::ThroughThreePoints { p1, p2, p3 },
                )
            }
            other => {
                return ToolResult::err(
                    format!("Unknown ref plane mode '{other}'"),
                    json!({ "valid": ["offset_angle", "parallel_to_face", "midplane_between_faces", "tangent_to_cylinder", "through_three_points"] }),
                );
            }
        };

        let kind = FeatureKind::RefPlane {
            plane: plane_ref,
            definition: Some(def),
            visible,
        };
        match self.run_transactional(dry_run, auto_rollback, |doc| {
            let fid = doc.push_feature(name, kind);
            Ok((Some(fid), json!({ "mode": mode })))
        }) {
            Ok((_fid, payload)) => ToolResult::ok(payload),
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 7: cad_add_sketch
    // -------------------------------------------------------------------------
    fn tool_add_sketch(&mut self, args: &Value) -> ToolResult {
        let name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or("Skizze")
            .to_string();
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);

        let mut sketch = Sketch2D::new();
        let created_entities = if let Some(ents) = args.get("entities").and_then(|v| v.as_array()) {
            if ents.len() > 2048 {
                return ToolResult::err(
                    format!(
                        "Sketch entities count {} exceeds safe limit (2048)",
                        ents.len()
                    ),
                    json!({}),
                );
            }
            match add_sketch_entities_from_json(&mut sketch, ents) {
                Ok(v) => v,
                Err(msg) => return ToolResult::err(msg, json!({})),
            }
        } else {
            Vec::new()
        };

        if let Some(cons) = args.get("constraints").and_then(|v| v.as_array()) {
            if cons.len() > 4096 {
                return ToolResult::err(
                    format!(
                        "Sketch constraints count {} exceeds safe limit (4096)",
                        cons.len()
                    ),
                    json!({}),
                );
            }
            for (idx, c) in cons.iter().enumerate() {
                if let Err(msg) = add_sketch_constraint_from_json(&mut sketch, c) {
                    return ToolResult::err(format!("Constraint #{idx}: {msg}"), json!({}));
                }
            }
        }

        if args
            .get("auto_infer_relations")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            sketch.infer_relations(0.5, 2.0);
        }

        let validation_errs = sketch.validate_inputs();
        if !validation_errs.is_empty() {
            return ToolResult::err(
                "Sketch input validation failed",
                json!({ "errors": validation_errs }),
            );
        }

        // Determine sketch support: 3D face_id (SketchOnFace), RefPlane feature_id, or standard plane
        let face_id_opt = match parse_opt_strict_u32(args, "face_id") {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        let kind = if let Some(fid) = face_id_opt {
            let Some(fi) = self.last_build.mesh.faces.iter().find(|f| f.id == fid) else {
                return ToolResult::err(
                    format!("Face #{fid} not found in active solid for SketchOnFace"),
                    json!({}),
                );
            };
            if !fi.is_planar {
                return ToolResult::err(
                    format!("Face #{fid} is not planar — SketchOnFace requires a planar face"),
                    json!({}),
                );
            }
            FeatureKind::SketchOnFace {
                face_id: fid,
                face_signature: FaceSignature::from(fi),
                fallback_plane: PlaneRef::new(BasePlane::Top, 0.0),
                sketch,
            }
        } else {
            let base =
                parse_base_plane(args.get("plane").and_then(|v| v.as_str()).unwrap_or("top"))
                    .unwrap_or(BasePlane::Top);
            let offset_mm = args
                .get("offset_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            if !offset_mm.is_finite() || offset_mm.abs() > 1.0e6 {
                return ToolResult::err(
                    "Sketch offset_mm must be finite and |offset| <= 1e6",
                    json!({}),
                );
            }
            let plane_feature_id = match parse_opt_strict_u32(args, "plane_feature_id") {
                Ok(v) => v,
                Err(e) => return ToolResult::err(e, json!({})),
            };
            FeatureKind::Sketch {
                plane: PlaneRef::new(base, offset_mm),
                plane_feature_id,
                sketch,
            }
        };

        let result = self.run_transactional(dry_run, auto_rollback, |doc| {
            let fid = doc.push_feature(name, kind);
            Ok((Some(fid), json!({ "entities": created_entities })))
        });
        match result {
            Ok((_fid, payload)) => ToolResult::ok(payload),
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 7b: cad_edit_sketch
    // -------------------------------------------------------------------------
    fn tool_edit_sketch(&mut self, args: &Value) -> ToolResult {
        let Some(fid_val) = args.get("feature_id") else {
            return ToolResult::err("Missing required 'feature_id'", json!({}));
        };
        let fid = match parse_strict_u32(fid_val, "feature_id") {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);

        // Optional Convert Entities: project 3D face boundary curves onto the sketch plane
        let convert_face_id = match parse_opt_strict_u32(args, "convert_face_id") {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        let projected_curves_for_convert: Option<Vec<ProjectedInput2D>> =
            if let Some(cfid) = convert_face_id {
                let Some(ref solid) = self.last_build.solid else {
                    return ToolResult::err(
                        "convert_face_id requires an active 3D solid",
                        json!({ "convert_face_id": cfid }),
                    );
                };
                let Some(feat) = self.doc.feature(fid) else {
                    return ToolResult::err(format!("Feature #{fid} not found"), json!({}));
                };
                let target_frame = match &feat.kind {
                    FeatureKind::Sketch {
                        plane,
                        plane_feature_id,
                        ..
                    } => {
                        if let Some(pfid) = plane_feature_id {
                            self.last_build
                                .resolved_planes
                                .iter()
                                .find(|p| p.feature_id == Some(*pfid))
                                .map(|p| p.frame)
                                .unwrap_or_else(|| plane.to_frame())
                        } else {
                            plane.to_frame()
                        }
                    }
                    FeatureKind::SketchOnFace {
                        face_id,
                        fallback_plane,
                        ..
                    } => solid
                        .planar_face_frame(*face_id)
                        .unwrap_or_else(|| fallback_plane.to_frame()),
                    _ => {
                        return ToolResult::err(
                            format!(
                                "Feature #{fid} ('{}') is not a Sketch or SketchOnFace",
                                feat.name
                            ),
                            json!({}),
                        );
                    }
                };
                let curves = solid.project_face_boundary_2d(cfid, target_frame);
                if curves.is_empty() {
                    return ToolResult::err(
                        format!("Face #{cfid} produced no projected 2D curves on sketch #{fid}"),
                        json!({ "convert_face_id": cfid }),
                    );
                }
                Some(
                    curves
                        .into_iter()
                        .map(|c| match c {
                            ProjectedCurve2D::Line { start, end } => {
                                ProjectedInput2D::Line { start, end }
                            }
                            ProjectedCurve2D::Circle { cx, cy, radius } => {
                                ProjectedInput2D::Circle { cx, cy, radius }
                            }
                            ProjectedCurve2D::Arc3Pt { start, mid, end } => {
                                ProjectedInput2D::Arc3Pt { start, mid, end }
                            }
                        })
                        .collect(),
                )
            } else {
                None
            };

        let args_cloned = args.clone();

        match self.run_transactional(dry_run, auto_rollback, move |doc| {
            let feat = doc
                .feature_mut(fid)
                .ok_or_else(|| format!("Feature #{fid} not found"))?;
            let sketch = match &mut feat.kind {
                FeatureKind::Sketch { sketch, .. } | FeatureKind::SketchOnFace { sketch, .. } => {
                    sketch
                }
                _ => {
                    return Err(format!(
                        "Feature #{fid} ('{}') is not a Sketch or SketchOnFace",
                        feat.name
                    ));
                }
            };

            let mut removed_ids: Vec<EntityId> = Vec::new();
            if let Some(rem_val) = args_cloned.get("remove_entity_ids") {
                if !rem_val.is_null() {
                    let parsed_ids = parse_strict_u32_array(rem_val, "remove_entity_ids")?;
                    let mut to_remove: HashSet<EntityId> = parsed_ids.into_iter().collect();
                    // Cascade removal for entities referencing removed points
                    let mut changed = true;
                    while changed {
                        changed = false;
                        for ent in &sketch.entities {
                            if to_remove.contains(&ent.id()) {
                                continue;
                            }
                            let refs_removed = match ent {
                                SketchEntity::Line { start, end, .. } => {
                                    to_remove.contains(start) || to_remove.contains(end)
                                }
                                SketchEntity::Circle { center, .. }
                                | SketchEntity::Ellipse { center, .. } => {
                                    to_remove.contains(center)
                                }
                                SketchEntity::Arc {
                                    center, start, end, ..
                                } => {
                                    to_remove.contains(center)
                                        || to_remove.contains(start)
                                        || to_remove.contains(end)
                                }
                                SketchEntity::Spline { control_points, .. } => {
                                    control_points.iter().any(|p| to_remove.contains(p))
                                }
                                _ => false,
                            };
                            if refs_removed {
                                to_remove.insert(ent.id());
                                changed = true;
                            }
                        }
                    }
                    let before_len = sketch.entities.len();
                    sketch.entities.retain(|e| {
                        if to_remove.contains(&e.id()) {
                            removed_ids.push(e.id());
                            false
                        } else {
                            true
                        }
                    });
                    let _ = before_len;
                    sketch
                        .constraints
                        .retain(|c| !constraint_refs_any(c, &to_remove));
                }
            }

            let mut added_entities = Vec::new();
            if let Some(ents) = args_cloned.get("add_entities").and_then(|v| v.as_array()) {
                if ents.len() > 512 {
                    return Err(format!(
                        "add_entities length {} exceeds safe limit (512)",
                        ents.len()
                    ));
                }
                added_entities = add_sketch_entities_from_json(sketch, ents)?;
            }

            let mut updated_circles = Vec::new();
            if let Some(sc_val) = args_cloned.get("set_circle_radius") {
                let items: Vec<&Value> = if let Some(arr) = sc_val.as_array() {
                    arr.iter().collect()
                } else if sc_val.is_object() {
                    vec![sc_val]
                } else {
                    return Err("'set_circle_radius' must be an object or array of objects".into());
                };
                if items.len() > 256 {
                    return Err(format!(
                        "set_circle_radius length {} exceeds safe limit (256)",
                        items.len()
                    ));
                }
                for item in items {
                    let target_id = parse_opt_strict_u32(item, "entity_id")?
                        .or_else(|| {
                            sketch.entities.iter().find_map(|e| match *e {
                                SketchEntity::Circle { id, .. } => Some(id),
                                _ => None,
                            })
                        })
                        .ok_or("set_circle_radius: no matching circle entity found")?;
                    let new_r = match item.get("radius").and_then(|v| v.as_f64()) {
                        Some(r) => r,
                        None => match item.get("diameter").and_then(|v| v.as_f64()) {
                            Some(d) => d * 0.5,
                            None => {
                                return Err(
                                    "set_circle_radius requires 'radius' or 'diameter'".into()
                                );
                            }
                        },
                    };
                    if !new_r.is_finite() || new_r <= 0.0 {
                        return Err(format!(
                            "set_circle_radius: radius must be finite and > 0 (got {new_r})"
                        ));
                    }
                    let mut found = false;
                    for ent in &mut sketch.entities {
                        if let SketchEntity::Circle { id, radius, .. } = ent {
                            if *id == target_id {
                                *radius = new_r;
                                found = true;
                                break;
                            }
                        }
                    }
                    if !found {
                        return Err(format!(
                            "Circle entity #{target_id} not found in sketch #{fid}"
                        ));
                    }
                    // Keep any existing Radius constraint on this circle synchronized
                    for c in &mut sketch.constraints {
                        if let SketchConstraint::Radius { circle, value, .. } = c {
                            if *circle == target_id {
                                *value = new_r;
                            }
                        }
                    }
                    updated_circles.push(json!({ "entity_id": target_id, "radius": new_r }));
                }
            }

            let mut updated_rects = Vec::new();
            if let Some(sr_val) = args_cloned.get("set_rect_dims") {
                let items: Vec<&Value> = if let Some(arr) = sr_val.as_array() {
                    arr.iter().collect()
                } else if sr_val.is_object() {
                    vec![sr_val]
                } else {
                    return Err("'set_rect_dims' must be an object or array of objects".into());
                };
                if items.len() > 256 {
                    return Err(format!(
                        "set_rect_dims length {} exceeds safe limit (256)",
                        items.len()
                    ));
                }
                for item in items {
                    let target_id = parse_opt_strict_u32(item, "entity_id")?
                        .or_else(|| {
                            sketch.entities.iter().find_map(|e| match *e {
                                SketchEntity::Rectangle { id, .. } => Some(id),
                                _ => None,
                            })
                        })
                        .ok_or("set_rect_dims: no matching rectangle entity found")?;
                    let mut found = false;
                    for ent in &mut sketch.entities {
                        if let SketchEntity::Rectangle {
                            id,
                            cx,
                            cy,
                            width,
                            height,
                            ..
                        } = ent
                        {
                            if *id == target_id {
                                if let Some(w) = item.get("width").and_then(|v| v.as_f64()) {
                                    if !w.is_finite() || w <= 0.0 {
                                        return Err(format!("set_rect_dims: invalid width {w}"));
                                    }
                                    *width = w;
                                }
                                if let Some(h) = item.get("height").and_then(|v| v.as_f64()) {
                                    if !h.is_finite() || h <= 0.0 {
                                        return Err(format!("set_rect_dims: invalid height {h}"));
                                    }
                                    *height = h;
                                }
                                if let Some(x) = item.get("cx").and_then(|v| v.as_f64()) {
                                    if !x.is_finite() {
                                        return Err(format!("set_rect_dims: invalid cx {x}"));
                                    }
                                    *cx = x;
                                }
                                if let Some(y) = item.get("cy").and_then(|v| v.as_f64()) {
                                    if !y.is_finite() {
                                        return Err(format!("set_rect_dims: invalid cy {y}"));
                                    }
                                    *cy = y;
                                }
                                updated_rects.push(json!({
                                    "entity_id": target_id,
                                    "cx": *cx,
                                    "cy": *cy,
                                    "width": *width,
                                    "height": *height,
                                }));
                                found = true;
                                break;
                            }
                        }
                    }
                    if !found {
                        return Err(format!(
                            "Rectangle entity #{target_id} not found in sketch #{fid}"
                        ));
                    }
                }
            }

            let mut added_constraints = 0usize;
            if let Some(cons) = args_cloned
                .get("add_constraints")
                .and_then(|v| v.as_array())
            {
                if cons.len() > 512 {
                    return Err(format!(
                        "add_constraints length {} exceeds safe limit (512)",
                        cons.len()
                    ));
                }
                for (idx, c) in cons.iter().enumerate() {
                    add_sketch_constraint_from_json(sketch, c)
                        .map_err(|msg| format!("Constraint #{idx}: {msg}"))?;
                    added_constraints += 1;
                }
            }

            if args_cloned
                .get("auto_infer_relations")
                .and_then(|v| v.as_bool())
                .unwrap_or(false)
            {
                sketch.infer_relations(0.5, 2.0);
            }

            let mut converted_entity_ids: Vec<EntityId> = Vec::new();
            if let Some(ref projected) = projected_curves_for_convert {
                let construction = args_cloned
                    .get("convert_construction")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let fix_points = args_cloned
                    .get("convert_fix_points")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                converted_entity_ids =
                    sketch.add_projected_entities(projected, construction, fix_points);
            }

            let applied_repair = if args_cloned
                .get("auto_repair")
                .and_then(|v| v.as_bool())
                .unwrap_or(false)
            {
                sketch.auto_repair()
            } else {
                None
            };

            let validation_errs = sketch.validate_inputs();
            if !validation_errs.is_empty() {
                return Err(format!(
                    "Sketch validation failed: {}",
                    validation_errs.join("; ")
                ));
            }

            let branch_policy = match args_cloned
                .get("branch_policy")
                .and_then(|v| v.as_str())
                .map(|s| s.trim().to_ascii_lowercase())
                .as_deref()
            {
                Some("allow_explicit_flip" | "allow_flip") => {
                    hainbuch_sketch::BranchPolicy::AllowExplicitFlip
                }
                Some("explore_alternatives" | "explore") => {
                    hainbuch_sketch::BranchPolicy::ExploreAlternatives
                }
                Some("preserve") | None => hainbuch_sketch::BranchPolicy::Preserve,
                Some(other) => {
                    return Err(format!(
                        "Unsupported branch_policy '{other}'. Expected 'preserve', 'allow_explicit_flip', or 'explore_alternatives'."
                    ));
                }
            };
            let explicit_policy_requested = args_cloned.get("branch_policy").is_some();
            let (solve_report, branch_policy_rejected) = if explicit_policy_requested {
                match sketch.solve_with_policy(branch_policy) {
                    Ok(rep) => (rep, false),
                    Err(rep) => (*rep, true),
                }
            } else {
                // Default parametric edit runs preserve-branch check and warns if a flip occurred;
                // rollback is triggered when the caller sets strict `branch_policy: "preserve"`.
                let rep = sketch.solve();
                (rep, false)
            };
            if branch_policy_rejected && !solve_report.branch_preserved {
                return Err(format!(
                    "Sketch edit rejected by branch_policy=preserve: {} geometric branch inversion(s) detected (rolled back). Pass branch_policy='allow_explicit_flip' to permit intentional mirroring.",
                    solve_report.branch_flips_detected
                ));
            }
            let conflict_analysis = if matches!(
                solve_report.status,
                hainbuch_sketch::SolveStatus::Inconsistent
                    | hainbuch_sketch::SolveStatus::NotConverged
            ) {
                serde_json::to_value(sketch.analyze_conflicts()).ok()
            } else {
                None
            };

            Ok((
                Some(fid),
                json!({
                    "added_entities": added_entities,
                    "removed_entity_ids": removed_ids,
                    "updated_circles": updated_circles,
                    "updated_rects": updated_rects,
                    "added_constraints": added_constraints,
                    "converted_entity_ids": converted_entity_ids,
                    "applied_repair": serde_json::to_value(&applied_repair).unwrap_or(Value::Null),
                    "solve_status": format!("{:?}", solve_report.status),
                    "branch_policy": branch_policy,
                    "branch_preserved": solve_report.branch_preserved,
                    "branch_flips_detected": solve_report.branch_flips_detected,
                    "conflict_analysis": conflict_analysis,
                    "entity_count": sketch.entities.len(),
                    "constraint_count": sketch.constraints.len(),
                }),
            ))
        }) {
            Ok((_fid, payload)) => ToolResult::ok(payload),
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 8: cad_add_feature
    // -------------------------------------------------------------------------
    fn tool_add_feature(&mut self, args: &Value) -> ToolResult {
        let Some(ftype) = args.get("type").and_then(|v| v.as_str()) else {
            return ToolResult::err("Missing required 'type' field", json!({}));
        };
        let name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or(ftype)
            .to_string();
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);

        if ftype == "library_item" {
            let Some(item_id) = args.get("item_id").and_then(|v| v.as_str()) else {
                let valid_ids: Vec<String> = builtin_library().into_iter().map(|i| i.id).collect();
                return ToolResult::err(
                    "library_item requires 'item_id'",
                    json!({ "valid_item_ids": valid_ids }),
                );
            };
            let base =
                parse_base_plane(args.get("plane").and_then(|v| v.as_str()).unwrap_or("top"))
                    .unwrap_or(BasePlane::Top);
            let offset_mm = args
                .get("offset_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0);
            let plane_ref = PlaneRef::new(base, offset_mm);
            let selected_face_id = match parse_opt_strict_u32(args, "face_id") {
                Ok(v) => v,
                Err(e) => return ToolResult::err(e, json!({})),
            };
            let selected_face = selected_face_id.and_then(|fid| {
                self.last_build
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.id == fid)
                    .map(|fi| (fid, FaceSignature::from(fi)))
            });
            let item_id_owned = item_id.to_string();
            let pre_tnp = self.last_build.tnp_registry.clone();
            return match self.run_transactional(dry_run, auto_rollback, move |doc| {
                let created_ids =
                    insert_library_item(doc, &item_id_owned, plane_ref, selected_face)?;
                for &cid in &created_ids {
                    doc.auto_bind_tnp_for_feature(cid, &pre_tnp);
                }
                let primary_id = created_ids.last().copied();
                Ok((
                    primary_id,
                    json!({
                        "type": "library_item",
                        "item_id": item_id_owned,
                        "created_feature_ids": created_ids,
                    }),
                ))
            }) {
                Ok((_fid, payload)) => ToolResult::ok(payload),
                Err(err_res) => err_res,
            };
        }

        let pattern_thread_spec: Option<(String, bool, bool)> = if ftype == "circular_hole_pattern"
        {
            let desig_opt = match args.get("thread_designation") {
                None | Some(Value::Null) => None,
                Some(Value::String(s)) => {
                    let t = s.trim();
                    if t.is_empty() {
                        None
                    } else {
                        Some(t.to_string())
                    }
                }
                Some(_) => {
                    return ToolResult::err(
                        "circular_hole_pattern field 'thread_designation' must be a string",
                        json!({ "type": ftype, "field": "thread_designation" }),
                    );
                }
            };
            let modeled_3d = match args.get("modeled_thread_3d") {
                None | Some(Value::Null) => false,
                Some(Value::Bool(b)) => *b,
                Some(_) => {
                    return ToolResult::err(
                        "circular_hole_pattern field 'modeled_thread_3d' must be a boolean",
                        json!({ "type": ftype, "field": "modeled_thread_3d" }),
                    );
                }
            };
            let left_hand = match args.get("left_hand") {
                None | Some(Value::Null) => false,
                Some(Value::Bool(b)) => *b,
                Some(_) => {
                    return ToolResult::err(
                        "circular_hole_pattern field 'left_hand' must be a boolean",
                        json!({ "type": ftype, "field": "left_hand" }),
                    );
                }
            };
            match desig_opt {
                Some(desig) => match lookup_thread_spec(&desig) {
                    Some(spec) => {
                        let eff_lh = left_hand || desig.to_ascii_uppercase().contains("LH");
                        Some((spec.designation.to_string(), modeled_3d, eff_lh))
                    }
                    None => {
                        return ToolResult::err(
                            format!(
                                "Unbekannte ISO/DIN-Gewindebezeichnung '{desig}' (nicht in ISO_THREAD_SPECS)"
                            ),
                            json!({
                                "type": ftype,
                                "field": "thread_designation",
                                "value": desig,
                            }),
                        );
                    }
                },
                None => {
                    if modeled_3d || left_hand {
                        return ToolResult::err(
                            "circular_hole_pattern fields 'modeled_thread_3d'/'left_hand' require 'thread_designation'",
                            json!({ "type": ftype }),
                        );
                    }
                    None
                }
            }
        } else {
            None
        };

        let kind = match self.build_feature_kind_from_json(ftype, args) {
            Ok(k) => k,
            Err(msg) => return ToolResult::err(msg, json!({ "type": ftype })),
        };

        let imported_cad_path = match &kind {
            FeatureKind::ImportedStep { path } if !dry_run => Some(path.clone()),
            _ => None,
        };
        let had_no_prior_features = self.doc.features.is_empty();
        let prior_explicit_mat = (had_no_prior_features
            && self.doc.material_status == MaterialAssignmentStatus::ExplicitUserAssigned)
            .then_some(self.doc.material);

        match self.run_transactional(dry_run, auto_rollback, |doc| {
            let fid = doc.push_feature(name, kind);
            let mut extra = json!({ "type": ftype });
            if let Some((ref desig, modeled_3d, left_hand)) = pattern_thread_spec {
                doc.set_circular_hole_pattern_thread(fid, desig.clone(), modeled_3d, left_hand)?;
                if let Some(obj) = extra.as_object_mut() {
                    obj.insert("thread_designation".into(), json!(desig));
                    obj.insert("modeled_thread_3d".into(), json!(modeled_3d));
                    obj.insert("left_hand".into(), json!(left_hand));
                }
            }
            Ok((Some(fid), extra))
        }) {
            Ok((_fid, mut payload)) => {
                if let Some(cad_path) = imported_cad_path {
                    let is_step = cad_path
                        .extension()
                        .and_then(|e| e.to_str())
                        .is_some_and(|e| {
                            e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp")
                        });
                    self.doc
                        .record_step_import_provenance(&self.last_build.step_import_reports);
                    if had_no_prior_features {
                        self.doc
                            .apply_cad_import_provenance(&cad_path, &self.last_build);
                        if let Some(prev_mat) = prior_explicit_mat {
                            self.doc
                                .assign_material_explicit_with_build(prev_mat, &self.last_build);
                        }
                        self.last_build.mass_grams =
                            Self::compute_verified_mass_grams(&self.doc, &self.last_build);
                    }
                    if is_step
                        && self.last_build.solid.is_some()
                        && !self.last_build.mesh.faces.is_empty()
                    {
                        if let Ok(hyd_rep) = self.doc.hydrate_step_semantic_pmi(
                            &cad_path,
                            &self.last_build.mesh,
                            &self.last_build.tnp_registry,
                        ) {
                            if let Some(obj) = payload.as_object_mut() {
                                obj.insert(
                                    "pmi_hydration_report".into(),
                                    serde_json::to_value(&hyd_rep).unwrap_or(Value::Null),
                                );
                            }
                        }
                    }
                    if let Some(obj) = payload.as_object_mut() {
                        self.attach_document_provenance_fields(obj);
                        if !self.doc.step_import_provenance.is_empty() {
                            obj.insert(
                                "step_import_provenance".into(),
                                serde_json::to_value(&self.doc.step_import_provenance)
                                    .unwrap_or(Value::Null),
                            );
                        }
                    }
                }
                ToolResult::ok(payload)
            }
            Err(err_res) => err_res,
        }
    }

    fn build_feature_kind_from_json(
        &self,
        ftype: &str,
        args: &Value,
    ) -> Result<FeatureKind, String> {
        let mesh = &self.last_build.mesh;
        let last_sketch_id = || -> Option<FeatureId> {
            self.doc
                .features
                .iter()
                .rev()
                .find(|f| {
                    matches!(
                        f.kind,
                        FeatureKind::Sketch { .. } | FeatureKind::SketchOnFace { .. }
                    )
                })
                .map(|f| f.id)
        };
        let get_plane_ref_with_fallback = |primary: &str, secondary: Option<&str>| -> PlaneRef {
            let val = args
                .get(primary)
                .or_else(|| secondary.and_then(|s| args.get(s)));
            if let Some(obj) = val.and_then(|v| v.as_object()) {
                let base =
                    parse_base_plane(obj.get("base").and_then(|v| v.as_str()).unwrap_or("top"))
                        .unwrap_or(BasePlane::Top);
                let offset = obj
                    .get("offset_mm")
                    .and_then(|v| v.as_f64())
                    .or_else(|| args.get("offset_mm").and_then(|v| v.as_f64()))
                    .unwrap_or(0.0);
                let angle = obj.get("angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
                PlaneRef::with_angle(base, offset, angle)
            } else {
                let base = parse_base_plane(val.and_then(|v| v.as_str()).unwrap_or("top"))
                    .unwrap_or(BasePlane::Top);
                let offset = args
                    .get("offset_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                PlaneRef::new(base, offset)
            }
        };
        let get_plane_ref = |key: &str| -> PlaneRef { get_plane_ref_with_fallback(key, None) };
        let collect_edge_sigs = |ids: &[u32]| -> Vec<EdgeSignature> {
            ids.iter()
                .filter_map(|&id| {
                    mesh.edges
                        .iter()
                        .find(|e| e.id == id)
                        .map(EdgeSignature::from)
                })
                .collect()
        };
        let collect_face_sigs = |ids: &[u32]| -> Vec<FaceSignature> {
            ids.iter()
                .filter_map(|&id| {
                    mesh.faces
                        .iter()
                        .find(|f| f.id == id)
                        .map(FaceSignature::from)
                })
                .collect()
        };

        match ftype {
            "extrude_boss" => {
                let sketch_id = parse_opt_strict_u32(args, "sketch_id")?
                    .or_else(last_sketch_id)
                    .ok_or("extrude_boss requires 'sketch_id' (no sketch in document)")?;
                let depth_mm = args
                    .get("depth_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("extrude_boss requires 'depth_mm'")?;
                Ok(FeatureKind::ExtrudeBoss {
                    sketch_id,
                    depth_mm,
                    symmetric: args.get("symmetric").and_then(|v| v.as_bool()).unwrap_or(false),
                    reverse: args.get("reverse").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "extrude_cut" => {
                let sketch_id = parse_opt_strict_u32(args, "sketch_id")?
                    .or_else(last_sketch_id)
                    .ok_or("extrude_cut requires 'sketch_id'")?;
                let through_all = args
                    .get("through_all")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let depth_mm = args
                    .get("depth_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(if through_all { 100.0 } else { 0.0 });
                Ok(FeatureKind::ExtrudeCut {
                    sketch_id,
                    depth_mm,
                    through_all,
                    symmetric: args.get("symmetric").and_then(|v| v.as_bool()).unwrap_or(false),
                    reverse: args.get("reverse").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "revolve_boss" => {
                let sketch_id = parse_opt_strict_u32(args, "sketch_id")?
                    .or_else(last_sketch_id)
                    .ok_or("revolve_boss requires 'sketch_id'")?;
                let angle_deg = args
                    .get("angle_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(360.0);
                Ok(FeatureKind::RevolveBoss {
                    sketch_id,
                    angle_deg,
                })
            }
            "revolve_cut" => {
                let sketch_id = parse_opt_strict_u32(args, "sketch_id")?
                    .or_else(last_sketch_id)
                    .ok_or("revolve_cut requires 'sketch_id'")?;
                let angle_deg = args
                    .get("angle_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(360.0);
                Ok(FeatureKind::RevolveCut {
                    sketch_id,
                    angle_deg,
                })
            }
            "sweep_profile" => {
                let sketch_id = parse_opt_strict_u32(args, "sketch_id")?
                    .or_else(last_sketch_id)
                    .ok_or("sweep_profile requires 'sketch_id'")?;
                let spine_sketch_3d_id = parse_opt_strict_u32(args, "spine_sketch_3d_id")?;
                let pts = if let Some(arr) = args.get("spine_points").and_then(|v| v.as_array()) {
                    if arr.len() > 512 {
                        return Err(format!(
                            "sweep_profile spine_points length {} exceeds safe limit (512)",
                            arr.len()
                        ));
                    }
                    if spine_sketch_3d_id.is_none() && arr.len() < 2 {
                        return Err("sweep_profile requires at least 2 'spine_points'".into());
                    }
                    let mut pts = Vec::with_capacity(arr.len());
                    for p in arr {
                        let v = parse_vec3_opt(Some(p))
                            .ok_or("Every spine point must be a [x, y, z] triple")?;
                        pts.push(v);
                    }
                    pts
                } else if spine_sketch_3d_id.is_some() {
                    Vec::new()
                } else {
                    return Err(
                        "sweep_profile requires 'spine_points': [[x,y,z], ...] or 'spine_sketch_3d_id'"
                            .into(),
                    );
                };
                Ok(FeatureKind::SweepProfile {
                    sketch_id,
                    spine_points: pts,
                    spine_sketch_3d_id,
                    cut: args.get("cut").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "hole_wizard" => {
                let thread_designation = args
                    .get("thread_designation")
                    .and_then(|v| v.as_str())
                    .map(|s| s.trim().to_string())
                    .filter(|s| !s.is_empty());
                let diameter_mm = match args.get("diameter_mm").and_then(|v| v.as_f64()) {
                    Some(d) => d,
                    None => {
                        if let Some(spec) = thread_designation
                            .as_deref()
                            .and_then(lookup_thread_spec)
                        {
                            spec.core_drill_mm
                        } else {
                            return Err("hole_wizard requires 'diameter_mm'".into());
                        }
                    }
                };
                Ok(FeatureKind::HoleWizard {
                    plane: get_plane_ref("plane"),
                    x_mm: args.get("x_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                    y_mm: args.get("y_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                    diameter_mm,
                    depth_mm: args.get("depth_mm").and_then(|v| v.as_f64()).unwrap_or(20.0),
                    through_all: args
                        .get("through_all")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(true),
                    counterbore_dia_mm: args
                        .get("counterbore_dia_mm")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0),
                    counterbore_depth_mm: args
                        .get("counterbore_depth_mm")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0),
                    thread_designation,
                    countersink_dia_mm: args
                        .get("countersink_dia_mm")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0),
                    countersink_angle_deg: args
                        .get("countersink_angle_deg")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(90.0),
                    modeled_thread_3d: args
                        .get("modeled_thread_3d")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(false),
                })
            }
            "circular_hole_pattern" => {
                let thread_designation = args
                    .get("thread_designation")
                    .and_then(|v| v.as_str())
                    .map(str::trim)
                    .filter(|s| !s.is_empty());
                let iso_spec = match thread_designation {
                    Some(desig) => match lookup_thread_spec(desig) {
                        Some(spec) => Some(spec),
                        None => {
                            return Err(format!(
                                "Unbekannte ISO/DIN-Gewindebezeichnung '{desig}' (nicht in ISO_THREAD_SPECS)"
                            ));
                        }
                    },
                    None => None,
                };
                let hole_dia_mm = match args
                    .get("hole_dia_mm")
                    .or_else(|| args.get("diameter_mm"))
                    .and_then(|v| v.as_f64())
                {
                    Some(d) => d,
                    None => match iso_spec {
                        Some(spec) => spec.core_drill_mm,
                        None => return Err("circular_hole_pattern requires 'hole_dia_mm'".into()),
                    },
                };
                Ok(FeatureKind::CircularHolePattern {
                    plane: get_plane_ref("plane"),
                    bolt_circle_dia_mm: args
                        .get("bolt_circle_dia_mm")
                        .and_then(|v| v.as_f64())
                        .ok_or("circular_hole_pattern requires 'bolt_circle_dia_mm'")?,
                    hole_dia_mm,
                    count: parse_strict_u32(
                        args.get("count")
                            .ok_or("circular_hole_pattern requires 'count'")?,
                        "count",
                    )?,
                    start_angle_deg: args
                        .get("start_angle_deg")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0),
                    depth_mm: args.get("depth_mm").and_then(|v| v.as_f64()).unwrap_or(20.0),
                    through_all: args
                        .get("through_all")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(true),
                })
            }
            "fillet" => {
                let edge_ids = parse_opt_strict_u32_array(args, "edge_ids", 4096)?;
                let edge_signatures = collect_edge_sigs(&edge_ids);
                let radius_mm = args
                    .get("radius_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("fillet requires 'radius_mm'")?;
                let radius_end_mm = args.get("radius_end_mm").and_then(|v| v.as_f64());
                Ok(FeatureKind::Fillet {
                    edge_ids,
                    edge_signatures,
                    radius_mm,
                    radius_end_mm,
                })
            }
            "chamfer" => {
                let edge_ids = parse_opt_strict_u32_array(args, "edge_ids", 4096)?;
                let edge_signatures = collect_edge_sigs(&edge_ids);
                let distance_mm = args
                    .get("distance_mm")
                    .or_else(|| args.get("dist_mm"))
                    .and_then(|v| v.as_f64())
                    .ok_or("chamfer requires 'distance_mm'")?;
                Ok(FeatureKind::Chamfer {
                    edge_ids,
                    edge_signatures,
                    distance_mm,
                })
            }
            "asymmetric_chamfer" => {
                let edge_ids = parse_opt_strict_u32_array(args, "edge_ids", 4096)?;
                let edge_signatures = collect_edge_sigs(&edge_ids);
                let dist1_mm = args
                    .get("dist1_mm")
                    .or_else(|| args.get("d1_mm"))
                    .and_then(|v| v.as_f64())
                    .ok_or("asymmetric_chamfer requires 'dist1_mm' (or 'd1_mm')")?;
                let dist2_mm = args
                    .get("dist2_mm")
                    .or_else(|| args.get("d2_mm"))
                    .and_then(|v| v.as_f64())
                    .ok_or("asymmetric_chamfer requires 'dist2_mm' (or 'd2_mm')")?;
                Ok(FeatureKind::AsymmetricChamfer {
                    edge_ids,
                    edge_signatures,
                    dist1_mm,
                    dist2_mm,
                })
            }
            "shell" => {
                let remove_face_ids = parse_opt_strict_u32_array(args, "remove_face_ids", 4096)?;
                if remove_face_ids.is_empty() {
                    return Err(
                        "shell requires non-empty 'remove_face_ids' (use cad_inspect_topology first)"
                            .into(),
                    );
                }
                let face_signatures = collect_face_sigs(&remove_face_ids);
                let thickness_mm = args
                    .get("thickness_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("shell requires 'thickness_mm'")?;
                let mut face_thickness_overrides = Vec::new();
                if let Some(arr) = args
                    .get("face_thickness_overrides")
                    .and_then(|v| v.as_array())
                {
                    for item in arr {
                        let fid = item
                            .get("face_id")
                            .and_then(|v| v.as_u64())
                            .ok_or("face_thickness_overrides item requires integer 'face_id'")?;
                        let fid_u32 = u32::try_from(fid)
                            .map_err(|_| "face_thickness_overrides face_id out of u32 range")?;
                        let thk = item
                            .get("thickness_mm")
                            .and_then(|v| v.as_f64())
                            .ok_or("face_thickness_overrides item requires number 'thickness_mm'")?;
                        face_thickness_overrides.push((fid_u32, thk));
                    }
                }
                Ok(FeatureKind::Shell {
                    remove_face_ids,
                    face_signatures,
                    thickness_mm,
                    face_thickness_overrides,
                })
            }
            "loft_conic" => Ok(FeatureKind::LoftConic {
                plane: get_plane_ref("plane"),
                bottom_dia_mm: args
                    .get("bottom_dia_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("loft_conic requires 'bottom_dia_mm'")?,
                mid_dia_mm: args
                    .get("mid_dia_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("loft_conic requires 'mid_dia_mm'")?,
                top_dia_mm: args
                    .get("top_dia_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("loft_conic requires 'top_dia_mm'")?,
                height_mm: args
                    .get("height_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("loft_conic requires 'height_mm'")?,
                ruled: args.get("ruled").and_then(|v| v.as_bool()).unwrap_or(false),
            }),
            "multi_sketch_loft" => {
                let sketch_ids = parse_opt_strict_u32_array(args, "sketch_ids", 256)?;
                if sketch_ids.len() < 2 {
                    return Err("multi_sketch_loft requires at least 2 'sketch_ids'".into());
                }
                Ok(FeatureKind::MultiSketchLoft {
                    sketch_ids,
                    ruled: args.get("ruled").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "mirror_body" | "mirror" => {
                if let Some(raw_pl) = args
                    .get("mirror_plane")
                    .or_else(|| args.get("plane"))
                    .and_then(|v| v.as_str())
                {
                    if parse_base_plane(raw_pl).is_none() {
                        return Err(format!(
                            "Unknown mirror plane '{raw_pl}' (expected front|back|top|bottom|right|left)"
                        ));
                    }
                }
                Ok(FeatureKind::MirrorBody {
                    plane: get_plane_ref_with_fallback("mirror_plane", Some("plane")),
                    fuse: args.get("fuse").and_then(|v| v.as_bool()).unwrap_or(true),
                })
            }
            "sweep_pipe" => {
                let spine_sketch_3d_id = parse_opt_strict_u32(args, "spine_sketch_3d_id")?;
                let pts = if let Some(arr) = args.get("spine_points").and_then(|v| v.as_array()) {
                    if arr.len() > 512 {
                        return Err(format!(
                            "sweep_pipe spine_points length {} exceeds safe limit (512)",
                            arr.len()
                        ));
                    }
                    let mut pts = Vec::with_capacity(arr.len());
                    for p in arr {
                        let v = parse_vec3_opt(Some(p))
                            .ok_or("Every spine point must be a [x, y, z] triple")?;
                        pts.push(v);
                    }
                    pts
                } else if spine_sketch_3d_id.is_some() {
                    Vec::new()
                } else {
                    return Err(
                        "sweep_pipe requires 'spine_points': [[x,y,z], ...] or 'spine_sketch_3d_id'"
                            .into(),
                    );
                };
                Ok(FeatureKind::SweepPipe {
                    spine_points: pts,
                    spine_sketch_3d_id,
                    outer_dia_mm: args
                        .get("outer_dia_mm")
                        .and_then(|v| v.as_f64())
                        .ok_or("sweep_pipe requires 'outer_dia_mm'")?,
                    wall_mm: args.get("wall_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                    cut: args.get("cut").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "sketch_3d" => {
                let mut sketch = Sketch3D::new();
                if let Some(lines) = args.get("lines").and_then(|v| v.as_array()) {
                    if lines.len() > 512 {
                        return Err(format!(
                            "sketch_3d.lines length {} exceeds safe limit (512)",
                            lines.len()
                        ));
                    }
                    for (idx, line) in lines.iter().enumerate() {
                        let start = parse_vec3_opt(
                            line.get("start").or_else(|| line.get("start_mm")),
                        )
                        .ok_or_else(|| {
                            format!("sketch_3d.lines[{idx}] requires 'start': [x,y,z]")
                        })?;
                        let end =
                            parse_vec3_opt(line.get("end").or_else(|| line.get("end_mm")))
                                .ok_or_else(|| {
                                    format!("sketch_3d.lines[{idx}] requires 'end': [x,y,z]")
                                })?;
                        let construction = line
                            .get("construction")
                            .and_then(|v| v.as_bool())
                            .unwrap_or(false);
                        sketch
                            .add_line(start, end, construction)
                            .map_err(|e| format!("sketch_3d.lines[{idx}]: {e}"))?;
                    }
                }
                if let Some(splines) = args.get("splines").and_then(|v| v.as_array()) {
                    if splines.len() > 128 {
                        return Err(format!(
                            "sketch_3d.splines length {} exceeds safe limit (128)",
                            splines.len()
                        ));
                    }
                    for (idx, sp) in splines.iter().enumerate() {
                        let pts_arr = sp
                            .get("points")
                            .and_then(|v| v.as_array())
                            .ok_or_else(|| {
                                format!("sketch_3d.splines[{idx}] requires 'points': [[x,y,z], ...]")
                            })?;
                        if pts_arr.len() > 512 {
                            return Err(format!(
                                "sketch_3d.splines[{idx}].points length {} exceeds safe limit (512)",
                                pts_arr.len()
                            ));
                        }
                        let mut pts = Vec::with_capacity(pts_arr.len());
                        for p in pts_arr {
                            let v = parse_vec3_opt(Some(p)).ok_or_else(|| {
                                format!("sketch_3d.splines[{idx}]: every point must be [x,y,z]")
                            })?;
                            pts.push(v);
                        }
                        let closed = sp.get("closed").and_then(|v| v.as_bool()).unwrap_or(false);
                        let construction = sp
                            .get("construction")
                            .and_then(|v| v.as_bool())
                            .unwrap_or(false);
                        sketch
                            .add_spline(&pts, closed, construction)
                            .map_err(|e| format!("sketch_3d.splines[{idx}]: {e}"))?;
                    }
                }
                if let Some(helices) = args.get("helices").and_then(|v| v.as_array()) {
                    if helices.len() > 64 {
                        return Err(format!(
                            "sketch_3d.helices length {} exceeds safe limit (64)",
                            helices.len()
                        ));
                    }
                    for (idx, hx) in helices.iter().enumerate() {
                        let origin = parse_vec3_opt(hx.get("origin")).unwrap_or([0.0, 0.0, 0.0]);
                        let axis = parse_vec3_opt(hx.get("axis")).unwrap_or([0.0, 1.0, 0.0]);
                        let radius_mm = hx
                            .get("radius_mm")
                            .and_then(|v| v.as_f64())
                            .ok_or_else(|| {
                                format!("sketch_3d.helices[{idx}] requires 'radius_mm'")
                            })?;
                        let pitch_mm = hx
                            .get("pitch_mm")
                            .and_then(|v| v.as_f64())
                            .ok_or_else(|| {
                                format!("sketch_3d.helices[{idx}] requires 'pitch_mm'")
                            })?;
                        let turns = hx
                            .get("turns")
                            .and_then(|v| v.as_f64())
                            .ok_or_else(|| format!("sketch_3d.helices[{idx}] requires 'turns'"))?;
                        let right_hand = hx
                            .get("right_hand")
                            .and_then(|v| v.as_bool())
                            .unwrap_or(true);
                        sketch
                            .add_helix(origin, axis, radius_mm, pitch_mm, turns, right_hand)
                            .map_err(|e| format!("sketch_3d.helices[{idx}]: {e}"))?;
                    }
                }
                if sketch.entities.is_empty() {
                    return Err(
                        "sketch_3d requires at least one entry in 'lines', 'splines', or 'helices'"
                            .into(),
                    );
                }
                Ok(FeatureKind::Sketch3D { sketch })
            }
            "draft" => Ok(FeatureKind::Draft {
                neutral_plane: get_plane_ref_with_fallback("neutral_plane", Some("plane")),
                angle_deg: args
                    .get("angle_deg")
                    .and_then(|v| v.as_f64())
                    .ok_or("draft requires 'angle_deg'")?,
            }),
            "linear_pattern" => Ok(FeatureKind::LinearPattern {
                count_x: match args
                    .get("count_x")
                    .or_else(|| args.get("count_1"))
                    .or_else(|| args.get("count"))
                {
                    Some(v) if !v.is_null() => parse_strict_u32(v, "count_x")?,
                    _ => 2,
                },
                spacing_x_mm: args
                    .get("spacing_x_mm")
                    .or_else(|| args.get("spacing_1_mm"))
                    .or_else(|| args.get("spacing_mm"))
                    .and_then(|v| v.as_f64())
                    .unwrap_or(30.0),
                count_z: match args
                    .get("count_z")
                    .or_else(|| args.get("count_y"))
                    .or_else(|| args.get("count_2"))
                {
                    Some(v) if !v.is_null() => parse_strict_u32(v, "count_z")?,
                    _ => 1,
                },
                spacing_z_mm: args
                    .get("spacing_z_mm")
                    .or_else(|| args.get("spacing_y_mm"))
                    .or_else(|| args.get("spacing_2_mm"))
                    .and_then(|v| v.as_f64())
                    .unwrap_or(30.0),
            }),
            "circular_body_pattern" => Ok(FeatureKind::CircularBodyPattern {
                axis_plane: get_plane_ref_with_fallback("axis_plane", Some("plane")),
                axis_ref: parse_opt_strict_u32(args, "axis_ref")?,
                count: parse_strict_u32(
                    args.get("count")
                        .ok_or("circular_body_pattern requires 'count'")?,
                    "count",
                )?,
                total_angle_deg: args
                    .get("total_angle_deg")
                    .or_else(|| args.get("angle_deg"))
                    .and_then(|v| v.as_f64())
                    .unwrap_or(360.0),
            }),
            "rib" => Ok(FeatureKind::Rib {
                plane: get_plane_ref("plane"),
                x1_mm: args.get("x1_mm").and_then(|v| v.as_f64()).unwrap_or(-20.0),
                y1_mm: args.get("y1_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                x2_mm: args.get("x2_mm").and_then(|v| v.as_f64()).unwrap_or(20.0),
                y2_mm: args.get("y2_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                thickness_mm: args
                    .get("thickness_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(5.0),
                height_mm: args
                    .get("height_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(15.0),
            }),
            "ref_axis" => Ok(FeatureKind::RefAxis {
                origin: parse_vec3_opt(args.get("origin")).unwrap_or([0.0, 0.0, 0.0]),
                direction: parse_vec3_opt(args.get("direction")).unwrap_or([0.0, 1.0, 0.0]),
            }),
            "ref_point" => Ok(FeatureKind::RefPoint {
                position: parse_vec3_opt(args.get("position").or_else(|| args.get("point")))
                    .ok_or("ref_point requires 'position': [x, y, z]")?,
            }),
            "boolean_combine" => {
                let op = match args
                    .get("op")
                    .or_else(|| args.get("operation"))
                    .and_then(|v| v.as_str())
                    .unwrap_or("fuse")
                    .to_ascii_lowercase()
                    .as_str()
                {
                    "fuse" | "union" => BooleanOp::Fuse,
                    "cut" | "subtract" => BooleanOp::Cut,
                    "common" | "intersect" => BooleanOp::Common,
                    other => return Err(format!("Unknown boolean op '{other}' (fuse|cut|common)")),
                };
                let secondary_sketch_id = parse_strict_u32(
                    args.get("secondary_sketch_id")
                        .or_else(|| args.get("sketch_id"))
                        .ok_or("boolean_combine requires 'secondary_sketch_id'")?,
                    "secondary_sketch_id",
                )?;
                let depth_mm = args
                    .get("depth_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("boolean_combine requires 'depth_mm'")?;
                Ok(FeatureKind::BooleanCombine {
                    op,
                    secondary_sketch_id,
                    depth_mm,
                    symmetric: args.get("symmetric").and_then(|v| v.as_bool()).unwrap_or(false),
                })
            }
            "import_step" => {
                let p = args
                    .get("path")
                    .and_then(|v| v.as_str())
                    .ok_or("import_step requires 'path'")?;
                let resolved = self.resolve_sandboxed_path(p)?;
                Ok(FeatureKind::ImportedStep { path: resolved })
            }
            "thread" => {
                let face_id = parse_opt_strict_u32(args, "face_id")?.unwrap_or(0);
                let resolved_face = if face_id > 0 {
                    mesh.faces.iter().find(|f| f.id == face_id)
                } else {
                    None
                };
                let face_signature = resolved_face.map(FaceSignature::from);
                let raw_desig = args
                    .get("designation")
                    .and_then(|v| v.as_str())
                    .map(str::trim)
                    .filter(|s| !s.is_empty());
                let spec = raw_desig.and_then(lookup_thread_spec);
                let nominal_dia_mm = args
                    .get("nominal_dia_mm")
                    .and_then(|v| v.as_f64())
                    .or_else(|| spec.map(|s| s.nominal_dia_mm))
                    .or_else(|| resolved_face.filter(|f| f.radius_mm > 0.5).map(|f| 2.0 * f.radius_mm))
                    .ok_or("thread requires 'designation' (e.g. 'M8') or 'nominal_dia_mm'")?;
                let pitch_mm = args
                    .get("pitch_mm")
                    .and_then(|v| v.as_f64())
                    .or_else(|| spec.map(|s| s.pitch_mm))
                    .ok_or("thread requires 'designation' (e.g. 'M8') or 'pitch_mm'")?;
                let designation = raw_desig
                    .map(str::to_string)
                    .unwrap_or_else(|| format!("M{nominal_dia_mm:.0}x{pitch_mm}"));
                let through_all = args
                    .get("through_all")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let length_mm = args
                    .get("length_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(if through_all { 0.0 } else { 15.0 });
                let is_internal = args
                    .get("is_internal")
                    .and_then(|v| v.as_bool())
                    .or_else(|| resolved_face.map(|f| f.is_internal))
                    .unwrap_or(false);
                let base_plane = parse_base_plane(
                    args.get("plane").and_then(|v| v.as_str()).unwrap_or("top"),
                )
                .unwrap_or(BasePlane::Top);
                Ok(FeatureKind::Thread {
                    face_id,
                    face_signature,
                    plane: PlaneRef::new(base_plane, 0.0),
                    x_mm: args.get("x_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                    y_mm: args.get("y_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
                    designation,
                    nominal_dia_mm,
                    pitch_mm,
                    length_mm,
                    through_all,
                    is_internal,
                    left_hand: args
                        .get("left_hand")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(false),
                    modeled_3d: args
                        .get("modeled_3d")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(false),
                    add_chamfer_lead: args
                        .get("add_chamfer_lead")
                        .and_then(|v| v.as_bool())
                        .unwrap_or(false),
                })
            }
            "knurl" => {
                let face_id = parse_opt_strict_u32(args, "face_id")?.unwrap_or(0);
                let face_signature = if face_id > 0 {
                    mesh.faces
                        .iter()
                        .find(|f| f.id == face_id)
                        .map(FaceSignature::from)
                } else {
                    None
                };
                let pat_str = args
                    .get("pattern")
                    .and_then(|v| v.as_str())
                    .unwrap_or("RGE");
                let pattern = KnurlPattern::from_code(pat_str).ok_or_else(|| {
                    format!("Unknown knurl pattern '{pat_str}' (expected RAA, RGE, RBL, or RBR)")
                })?;
                let pitch_mm = args.get("pitch_mm").and_then(|v| v.as_f64()).unwrap_or(0.8);
                let length_mm = args.get("length_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let offset_mm = args.get("offset_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let depth_mm = args
                    .get("depth_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or((pitch_mm * 0.35).clamp(0.15, 1.0));
                let modeled_3d = args
                    .get("modeled_3d")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(true);
                let base_plane = parse_base_plane(
                    args.get("plane").and_then(|v| v.as_str()).unwrap_or("top"),
                )
                .unwrap_or(BasePlane::Top);
                Ok(FeatureKind::Knurl {
                    face_id,
                    face_signature,
                    plane: PlaneRef::new(base_plane, 0.0),
                    pattern,
                    pitch_mm,
                    length_mm,
                    offset_mm,
                    depth_mm,
                    modeled_3d,
                })
            }
            "groove" => {
                let face_id = parse_opt_strict_u32(args, "face_id")?.unwrap_or(0);
                let resolved_face = if face_id > 0 {
                    mesh.faces.iter().find(|f| f.id == face_id)
                } else {
                    None
                };
                let face_signature = resolved_face.map(FaceSignature::from);
                let width_mm = args
                    .get("width_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("groove requires 'width_mm'")?;
                let depth_mm = args
                    .get("depth_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("groove requires 'depth_mm'")?;
                let offset_mm = args.get("offset_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let is_internal = args
                    .get("is_internal")
                    .and_then(|v| v.as_bool())
                    .or_else(|| resolved_face.map(|f| f.is_internal))
                    .unwrap_or(false);
                let base_plane = parse_base_plane(
                    args.get("plane").and_then(|v| v.as_str()).unwrap_or("top"),
                )
                .unwrap_or(BasePlane::Top);
                Ok(FeatureKind::Groove {
                    face_id,
                    face_signature,
                    plane: PlaneRef::new(base_plane, 0.0),
                    offset_mm,
                    width_mm,
                    depth_mm,
                    is_internal,
                })
            }
            "text_engrave" => {
                let text = args
                    .get("text")
                    .and_then(|v| v.as_str())
                    .ok_or("text_engrave requires 'text'")?
                    .to_string();
                let height_mm = args
                    .get("height_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(8.0);
                let depth_mm = args
                    .get("depth_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(1.0);
                let spacing_mm = args
                    .get("spacing_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(1.5);
                let emboss = args
                    .get("emboss")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let plane_feature_id = parse_opt_strict_u32(args, "plane_feature_id")?;
                let face_id = parse_opt_strict_u32(args, "face_id")?.filter(|&id| id > 0);
                let face_signature = face_id.and_then(|fid| {
                    mesh.faces
                        .iter()
                        .find(|f| f.id == fid)
                        .map(FaceSignature::from)
                });
                let plane = if let Some(obj) = args.get("plane").and_then(|v| v.as_object()) {
                    let base = parse_base_plane(
                        obj.get("base").and_then(|v| v.as_str()).unwrap_or("top"),
                    )
                    .unwrap_or(BasePlane::Top);
                    let offset = obj
                        .get("offset_mm")
                        .and_then(|v| v.as_f64())
                        .or_else(|| args.get("offset_mm").and_then(|v| v.as_f64()))
                        .unwrap_or(0.0);
                    let angle = obj
                        .get("angle_deg")
                        .and_then(|v| v.as_f64())
                        .or_else(|| args.get("angle_deg").and_then(|v| v.as_f64()))
                        .unwrap_or(0.0);
                    PlaneRef::with_angle(base, offset, angle)
                } else {
                    let base = parse_base_plane(
                        args.get("plane").and_then(|v| v.as_str()).unwrap_or("top"),
                    )
                    .unwrap_or(BasePlane::Top);
                    let offset = args
                        .get("offset_mm")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0);
                    let angle = args
                        .get("angle_deg")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0);
                    PlaneRef::with_angle(base, offset, angle)
                };
                Ok(FeatureKind::TextEngrave {
                    text,
                    plane,
                    plane_feature_id,
                    face_id,
                    face_signature,
                    height_mm,
                    depth_mm,
                    spacing_mm,
                    emboss,
                })
            }
            "thicken_surface" => {
                let raw_fid = args
                    .get("face_id")
                    .and_then(|v| v.as_u64())
                    .ok_or("thicken_surface requires positive integer 'face_id'")?;
                let face_id = u32::try_from(raw_fid)
                    .ok()
                    .filter(|&id| id > 0)
                    .ok_or("thicken_surface requires positive 1-based 'face_id'")?;
                let face_signature = mesh
                    .faces
                    .iter()
                    .find(|f| f.id == face_id)
                    .map(FaceSignature::from);
                let thickness_mm = args
                    .get("thickness_mm")
                    .and_then(|v| v.as_f64())
                    .ok_or("thicken_surface requires 'thickness_mm'")?;
                let both_sides = args
                    .get("both_sides")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                Ok(FeatureKind::ThickenSurface {
                    face_id,
                    face_signature,
                    thickness_mm,
                    both_sides,
                })
            }
            "fill_patch" => {
                let pts_arr = args
                    .get("boundary_3d")
                    .and_then(|v| v.as_array())
                    .ok_or("fill_patch requires 'boundary_3d' array of [x, y, z] points")?;
                if pts_arr.len() < 3 {
                    return Err("fill_patch requires at least 3 points in 'boundary_3d'".into());
                }
                if pts_arr.len() > 512 {
                    return Err(format!(
                        "fill_patch boundary_3d length {} exceeds safe limit (512)",
                        pts_arr.len()
                    ));
                }
                let mut boundary_3d = Vec::with_capacity(pts_arr.len());
                for (i, pt) in pts_arr.iter().enumerate() {
                    let coords = pt
                        .as_array()
                        .filter(|a| a.len() == 3)
                        .ok_or_else(|| format!("boundary_3d[{i}] must be [x, y, z]"))?;
                    let x = coords[0]
                        .as_f64()
                        .ok_or_else(|| format!("boundary_3d[{i}][0] must be numeric"))?;
                    let y = coords[1]
                        .as_f64()
                        .ok_or_else(|| format!("boundary_3d[{i}][1] must be numeric"))?;
                    let z = coords[2]
                        .as_f64()
                        .ok_or_else(|| format!("boundary_3d[{i}][2] must be numeric"))?;
                    boundary_3d.push([x, y, z]);
                }
                let thickness_mm = args
                    .get("thickness_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(2.0);
                Ok(FeatureKind::FillPatch {
                    boundary_3d,
                    boundary_ref: None,
                    thickness_mm,
                })
            }
            "surface_knit" | "knit_surface" => {
                let tolerance_mm = args
                    .get("tolerance_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(1e-3);
                Ok(FeatureKind::SurfaceKnit { tolerance_mm })
            }
            "ruled_surface" => {
                let parse_loop = |field: &str| -> Result<Vec<[f64; 3]>, String> {
                    let arr = args
                        .get(field)
                        .and_then(|v| v.as_array())
                        .ok_or_else(|| format!("ruled_surface requires '{field}' array of [x,y,z]"))?;
                    if arr.len() > 512 {
                        return Err(format!(
                            "ruled_surface {field} length {} exceeds safe limit (512)",
                            arr.len()
                        ));
                    }
                    let mut out = Vec::with_capacity(arr.len());
                    for (i, pt) in arr.iter().enumerate() {
                        let c = pt
                            .as_array()
                            .filter(|a| a.len() == 3)
                            .ok_or_else(|| format!("{field}[{i}] must be [x,y,z]"))?;
                        out.push([
                            c[0].as_f64().ok_or_else(|| format!("{field}[{i}][0] numeric"))?,
                            c[1].as_f64().ok_or_else(|| format!("{field}[{i}][1] numeric"))?,
                            c[2].as_f64().ok_or_else(|| format!("{field}[{i}][2] numeric"))?,
                        ]);
                    }
                    Ok(out)
                };
                let loop_a_3d = parse_loop("loop_a_3d")?;
                let loop_b_3d = parse_loop("loop_b_3d")?;
                let thickness_mm = args
                    .get("thickness_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                Ok(FeatureKind::RuledSurface {
                    loop_a_3d,
                    loop_b_3d,
                    profile_a_ref: None,
                    profile_b_ref: None,
                    thickness_mm,
                })
            }
            "surface_trim" => {
                let plane_origin_mm =
                    parse_vec3_opt(args.get("plane_origin_mm")).unwrap_or([0.0, 0.0, 0.0]);
                let plane_normal =
                    parse_vec3_opt(args.get("plane_normal")).unwrap_or([0.0, 1.0, 0.0]);
                Ok(FeatureKind::SurfaceTrim {
                    plane_origin_mm,
                    plane_normal,
                })
            }
            "surface_extend" => {
                let face_id = parse_strict_u32(
                    args.get("face_id")
                        .ok_or("surface_extend requires 'face_id' (1-based)")?,
                    "face_id",
                )?;
                let distance_mm = args
                    .get("distance_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(10.0);
                let face_signature = self
                    .last_build
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.id == face_id)
                    .map(FaceSignature::from);
                Ok(FeatureKind::SurfaceExtend {
                    face_id,
                    face_signature,
                    distance_mm,
                })
            }
            "boundary_patch_g2" | "g2_patch" => {
                let parse_pts = |field: &str| -> Result<Vec<[f64; 3]>, String> {
                    let Some(arr) = args.get(field).and_then(|v| v.as_array()) else {
                        return Ok(Vec::new());
                    };
                    if arr.len() > 512 {
                        return Err(format!("{field} length {} exceeds safe limit (512)", arr.len()));
                    }
                    let mut out = Vec::with_capacity(arr.len());
                    for (i, pt) in arr.iter().enumerate() {
                        let p = parse_vec3_opt(Some(pt))
                            .filter(|v| v.iter().all(|c| c.abs() <= 1.0e6))
                            .ok_or_else(|| format!("{field}[{i}] must be finite [x,y,z] within ±1e6"))?;
                        out.push(p);
                    }
                    Ok(out)
                };
                let boundary_3d = parse_pts("boundary_3d")?;
                if boundary_3d.len() < 3 {
                    return Err("boundary_patch_g2 requires at least 3 boundary_3d points".into());
                }
                let interior_guides_3d = parse_pts("interior_guides_3d")?;
                let thickness_mm = args
                    .get("thickness_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(3.0);
                let support_face_id = parse_opt_strict_u32(args, "support_face_id")?;
                Ok(FeatureKind::BoundaryPatchG2 {
                    boundary_3d,
                    boundary_ref: None,
                    interior_guides_3d,
                    thickness_mm,
                    support_face_id,
                    support_face_signature: None,
                    continuity_mode: None,
                })
            }
            "guide_loft" => {
                let parse_pts = |field: &str| -> Result<Vec<[f64; 3]>, String> {
                    let arr = args
                        .get(field)
                        .and_then(|v| v.as_array())
                        .ok_or_else(|| format!("guide_loft requires '{field}' array of [x,y,z]"))?;
                    if arr.len() > 512 {
                        return Err(format!("{field} length {} exceeds safe limit (512)", arr.len()));
                    }
                    let mut out = Vec::with_capacity(arr.len());
                    for (i, pt) in arr.iter().enumerate() {
                        let p = parse_vec3_opt(Some(pt))
                            .filter(|v| v.iter().all(|c| c.abs() <= 1.0e6))
                            .ok_or_else(|| format!("{field}[{i}] must be finite [x,y,z] within ±1e6"))?;
                        out.push(p);
                    }
                    Ok(out)
                };
                let start_loop_3d = parse_pts("start_loop_3d")?;
                let end_loop_3d = parse_pts("end_loop_3d")?;
                let guide_curve_3d = parse_pts("guide_curve_3d")?;
                let num_sections = args
                    .get("num_sections")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(8)
                    .clamp(3, 24) as u32;
                let twist_deg = args
                    .get("twist_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.0);
                Ok(FeatureKind::GuideLoft {
                    start_loop_3d,
                    end_loop_3d,
                    guide_curve_3d,
                    start_profile_ref: None,
                    end_profile_ref: None,
                    guide_ref: None,
                    num_sections,
                    twist_deg,
                })
            }
            "curve_driven_pattern" => {
                let arr = args
                    .get("curve_3d")
                    .and_then(|v| v.as_array())
                    .ok_or("curve_driven_pattern requires 'curve_3d' array of [x,y,z]")?;
                if arr.len() > 512 {
                    return Err(format!("curve_3d length {} exceeds safe limit (512)", arr.len()));
                }
                let mut curve_3d = Vec::with_capacity(arr.len());
                for (i, pt) in arr.iter().enumerate() {
                    let p = parse_vec3_opt(Some(pt))
                        .filter(|v| v.iter().all(|c| c.abs() <= 1.0e6))
                        .ok_or_else(|| format!("curve_3d[{i}] must be finite [x,y,z] within ±1e6"))?;
                    curve_3d.push(p);
                }
                let count = args
                    .get("count")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(4)
                    .clamp(2, 64) as u32;
                let align_tangent = args
                    .get("align_tangent")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(true);
                Ok(FeatureKind::CurveDrivenPattern {
                    curve_3d,
                    count,
                    align_tangent,
                })
            }
            "pipe_routing" | "pipe_route" => {
                use hainbuch_core::routing::{PipeRouteSpec, PipeScheduleKind};
                let schedule = args
                    .get("schedule")
                    .and_then(|v| v.as_str())
                    .and_then(PipeScheduleKind::from_name)
                    .unwrap_or(PipeScheduleKind::Dn25);
                let custom_bend_radius_mm = args
                    .get("bend_radius_mm")
                    .or_else(|| args.get("custom_bend_radius_mm"))
                    .and_then(|v| v.as_f64());
                let waypoints_mm = if let Some(arr) = args
                    .get("waypoints_mm")
                    .or_else(|| args.get("waypoints"))
                    .and_then(|v| v.as_array())
                {
                    if arr.len() > 512 {
                        return Err(format!("waypoints_mm length {} exceeds safe limit (512)", arr.len()));
                    }
                    let mut out = Vec::with_capacity(arr.len());
                    for (i, pt) in arr.iter().enumerate() {
                        let p = parse_vec3_opt(Some(pt))
                            .filter(|v| v.iter().all(|c| c.abs() <= 1.0e6))
                            .ok_or_else(|| format!("waypoints_mm[{i}] must be finite [x,y,z] within ±1e6"))?;
                        out.push(p);
                    }
                    out
                } else {
                    PipeRouteSpec::default().waypoints_mm
                };
                Ok(FeatureKind::PipeRouting {
                    spec: PipeRouteSpec {
                        schedule,
                        waypoints_mm,
                        custom_bend_radius_mm,
                    },
                })
            }
            "weldment_frame" | "weldment" => {
                use hainbuch_core::weldments::{
                    WeldmentFrameSpec, WeldmentMember, WeldmentProfileKind,
                };
                let profile = args
                    .get("profile")
                    .and_then(|v| v.as_str())
                    .and_then(WeldmentProfileKind::from_name)
                    .unwrap_or(WeldmentProfileKind::Shs40x40x3);
                let miter_corners = args
                    .get("miter_corners")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(true);
                let members_val = args.get("members").or_else(|| args.get("segments"));
                let members = if let Some(arr) = members_val.and_then(|v| v.as_array()) {
                    if arr.len() > 512 {
                        return Err(format!("weldment members length {} exceeds safe limit (512)", arr.len()));
                    }
                    let mut out = Vec::with_capacity(arr.len());
                    for (i, mv) in arr.iter().enumerate() {
                        if let Some(pair) = mv.as_array().filter(|a| a.len() == 2) {
                            let start_mm = parse_vec3_opt(Some(&pair[0])).ok_or_else(|| {
                                format!("segments[{i}][0] must be [x,y,z]")
                            })?;
                            let end_mm = parse_vec3_opt(Some(&pair[1])).ok_or_else(|| {
                                format!("segments[{i}][1] must be [x,y,z]")
                            })?;
                            out.push(WeldmentMember {
                                start_mm,
                                end_mm,
                                roll_deg: 0.0,
                            });
                        } else {
                            let start_mm = parse_vec3_opt(
                                mv.get("start_mm").or_else(|| mv.get("start")),
                            )
                            .ok_or_else(|| {
                                format!("members[{i}].start_mm (or start) must be [x,y,z]")
                            })?;
                            let end_mm =
                                parse_vec3_opt(mv.get("end_mm").or_else(|| mv.get("end")))
                                    .ok_or_else(|| {
                                        format!("members[{i}].end_mm (or end) must be [x,y,z]")
                                    })?;
                            let roll_deg =
                                mv.get("roll_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
                            out.push(WeldmentMember {
                                start_mm,
                                end_mm,
                                roll_deg,
                            });
                        }
                    }
                    out
                } else {
                    WeldmentFrameSpec::default().members
                };
                Ok(FeatureKind::WeldmentFrame {
                    spec: WeldmentFrameSpec {
                        profile,
                        members,
                        miter_corners,
                    },
                })
            }
            "sheet_base_flange" => {
                let base_width_mm = args
                    .get("base_width_mm")
                    .or_else(|| args.get("width_mm"))
                    .and_then(|v| v.as_f64())
                    .unwrap_or(100.0);
                let base_depth_mm = args
                    .get("base_depth_mm")
                    .or_else(|| args.get("depth_mm"))
                    .and_then(|v| v.as_f64())
                    .unwrap_or(60.0);
                let mut params = SheetMetalParams::default();
                if let Some(t) = args.get("thickness_mm").and_then(|v| v.as_f64()) {
                    params.thickness_mm = t;
                }
                if let Some(r) = args.get("bend_radius_mm").and_then(|v| v.as_f64()) {
                    params.bend_radius_mm = r;
                }
                if let Some(k) = args.get("k_factor").and_then(|v| v.as_f64()) {
                    params.k_factor = k;
                }
                if let Some(rw) = args.get("relief_width_mm").and_then(|v| v.as_f64()) {
                    params.relief_width_mm = rw;
                }
                if let Some(rd) = args.get("relief_depth_mm").and_then(|v| v.as_f64()) {
                    params.relief_depth_mm = rd;
                }
                Ok(FeatureKind::SheetBaseFlange {
                    base_width_mm,
                    base_depth_mm,
                    params,
                })
            }
            "sheet_edge_flange" => {
                let edge_str = args.get("edge").and_then(|v| v.as_str()).unwrap_or("pos_x");
                let edge = parse_flange_edge(edge_str)?;
                let length_mm = args
                    .get("length_mm")
                    .or_else(|| args.get("height_mm"))
                    .and_then(|v| v.as_f64())
                    .ok_or("sheet_edge_flange requires numeric 'length_mm'")?;
                let angle_deg = args
                    .get("angle_deg")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(90.0);
                let dir_str = args
                    .get("direction")
                    .and_then(|v| v.as_str())
                    .unwrap_or("up");
                let direction = parse_bend_direction(dir_str)?;
                Ok(FeatureKind::SheetEdgeFlange {
                    flange: EdgeFlangeSpec {
                        edge,
                        length_mm,
                        angle_deg,
                        direction,
                        bend_radius_mm: args.get("bend_radius_mm").and_then(|v| v.as_f64()),
                        relief_width_mm: args.get("relief_width_mm").and_then(|v| v.as_f64()),
                        relief_depth_mm: args.get("relief_depth_mm").and_then(|v| v.as_f64()),
                    },
                })
            }
            "sheet_unfold" => {
                let unfolded = args
                    .get("unfolded")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(true);
                Ok(FeatureKind::SheetUnfold { unfolded })
            }
            other => Err(format!(
                "Unknown feature type '{other}'. Supported: extrude_boss, extrude_cut, revolve_boss, revolve_cut, sweep_profile, hole_wizard, circular_hole_pattern, fillet, chamfer, asymmetric_chamfer, shell, loft_conic, multi_sketch_loft, mirror_body, mirror, sweep_pipe, sketch_3d, draft, linear_pattern, circular_body_pattern, rib, ref_axis, ref_point, boolean_combine, import_step, thread, knurl, groove, text_engrave, thicken_surface, fill_patch, surface_knit, ruled_surface, surface_trim, surface_extend, boundary_patch_g2, guide_loft, curve_driven_pattern, weldment_frame, pipe_routing, sheet_base_flange, sheet_edge_flange, sheet_unfold, library_item"
            )),
        }
    }

    // -------------------------------------------------------------------------
    // Tool 9: cad_edit_feature
    // -------------------------------------------------------------------------
    fn tool_edit_feature(&mut self, args: &Value) -> ToolResult {
        let Some(fid_val) = args.get("feature_id") else {
            return ToolResult::err("Missing required 'feature_id'", json!({}));
        };
        let fid = match parse_strict_u32(fid_val, "feature_id") {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        let Some(action) = args.get("action").and_then(|v| v.as_str()) else {
            return ToolResult::err(
                "Missing required 'action' (suppress|unsuppress|rename|move|delete|set_fields|repair_fit)",
                json!({}),
            );
        };
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        // Route rename/move/delete/suppress/unsuppress/repair_fit directly through the unified
        // hainbuch_core::command_engine (shared identically with Desktop & Web /api/command)
        // for consistent validation, receipts, provenance enforcement, and hash-gated undo hygiene.
        if matches!(
            action,
            "rename" | "move" | "delete" | "suppress" | "unsuppress" | "repair_fit"
        ) {
            let cmd = match action {
                "rename" => {
                    let Some(new_name) = args.get("name").and_then(|v| v.as_str()) else {
                        return ToolResult::err(
                            "rename requires 'name'",
                            json!({ "rolled_back": true }),
                        );
                    };
                    hainbuch_core::command_engine::DomainCommand::RenameFeature {
                        feature_id: fid,
                        new_name: new_name.to_string(),
                    }
                }
                "move" => {
                    let Some(target_index) = args
                        .get("target_index")
                        .and_then(|v| v.as_u64())
                        .filter(|&n| n <= 100_000)
                        .map(|n| n as usize)
                    else {
                        return ToolResult::err(
                            "move requires integer 'target_index' in 0..=100000",
                            json!({ "rolled_back": true }),
                        );
                    };
                    hainbuch_core::command_engine::DomainCommand::MoveFeature {
                        feature_id: fid,
                        target_index,
                    }
                }
                "suppress" => hainbuch_core::command_engine::DomainCommand::SetFeatureSuppressed {
                    feature_id: fid,
                    suppressed: true,
                },
                "unsuppress" => {
                    hainbuch_core::command_engine::DomainCommand::SetFeatureSuppressed {
                        feature_id: fid,
                        suppressed: false,
                    }
                }
                "repair_fit" => {
                    let diag_rep = self
                        .last_build
                        .diagnostics
                        .iter()
                        .filter(|d| d.feature_id == fid)
                        .find_map(|d| d.failure_report.as_ref().filter(|r| r.fit.is_some()));
                    let fit: hainbuch_core::failure::GeometryFit = if let Some(fit_val) =
                        args.get("fit")
                    {
                        match serde_json::from_value(fit_val.clone()) {
                            Ok(f) => f,
                            Err(e) => {
                                return ToolResult::err(
                                    format!("Invalid 'fit' payload for repair_fit: {e}"),
                                    json!({ "rolled_back": true }),
                                );
                            }
                        }
                    } else if let Some(f) = diag_rep.and_then(|r| r.fit) {
                        f
                    } else {
                        return ToolResult::err(
                            format!(
                                "repair_fit requires explicit 'fit' or an active GeometryFailureReport with fit on feature #{fid}"
                            ),
                            json!({ "rolled_back": true }),
                        );
                    };
                    let provenance: Option<hainbuch_core::failure::RepairProvenance> =
                        if let Some(prov_val) = args.get("provenance") {
                            if prov_val.is_null() {
                                None
                            } else {
                                match serde_json::from_value(prov_val.clone()) {
                                    Ok(p) => Some(p),
                                    Err(e) => {
                                        return ToolResult::err(
                                            format!(
                                                "Invalid 'provenance' payload for repair_fit: {e}"
                                            ),
                                            json!({ "rolled_back": true }),
                                        );
                                    }
                                }
                            }
                        } else {
                            diag_rep.and_then(|r| r.provenance.clone())
                        };
                    hainbuch_core::command_engine::DomainCommand::RepairFeatureGeometryFit {
                        feature_id: fid,
                        fit,
                        provenance,
                    }
                }
                _ => {
                    hainbuch_core::command_engine::DomainCommand::DeleteFeature { feature_id: fid }
                }
            };
            let prev_doc = self.doc.clone();
            let prev_suppressed: std::collections::HashMap<FeatureId, bool> = self
                .doc
                .features
                .iter()
                .map(|f| (f.id, f.suppressed))
                .collect();
            let opts = hainbuch_core::command_engine::CommandExecutionOptions {
                dry_run,
                auto_rollback_on_error: auto_rollback,
                deflection_mm: self.deflection,
            };
            let mut dry_cache = RebuildCache::default();
            let cache_ref = if dry_run {
                &mut dry_cache
            } else {
                &mut self.cache
            };
            return match hainbuch_core::command_engine::execute_domain_command_with_cache(
                &mut self.doc,
                cache_ref,
                &cmd,
                &opts,
            ) {
                Ok((receipt, build_out)) => {
                    let mass_props_json = Self::mass_props_json(&build_out);
                    let diagnostics_json = Self::diagnostics_json(&build_out);
                    let cascaded_ids: Vec<FeatureId> =
                        if matches!(action, "suppress" | "unsuppress") {
                            if receipt.committed {
                                self.doc
                                    .features
                                    .iter()
                                    .filter(|f| {
                                        f.id != fid
                                            && prev_suppressed.get(&f.id).copied()
                                                != Some(f.suppressed)
                                    })
                                    .map(|f| f.id)
                                    .collect()
                            } else {
                                let mut preview_doc = self.doc.clone();
                                let _ = preview_doc
                                    .set_feature_suppressed_checked(fid, action == "suppress");
                                preview_doc
                                    .features
                                    .iter()
                                    .filter(|f| {
                                        f.id != fid
                                            && prev_suppressed.get(&f.id).copied()
                                                != Some(f.suppressed)
                                    })
                                    .map(|f| f.id)
                                    .collect()
                            }
                        } else {
                            Vec::new()
                        };
                    if receipt.committed {
                        if receipt.before_doc_hash != receipt.after_doc_hash {
                            self.push_undo_snapshot(prev_doc);
                        }
                        self.last_build = build_out;
                        self.bump_doc_revision_and_invalidate_verification("cad_edit_feature");
                        self.sync_session_evidence_if_present();
                    }
                    let repair_verified = receipt.repair_verification.as_ref().is_none_or(|st| {
                        matches!(
                            st,
                            hainbuch_core::failure::RepairVerificationStatus::GeometricallyVerified { .. }
                        )
                    });
                    ToolResult::ok(json!({
                        "ok": receipt.error_count == 0 && repair_verified,
                        "dry_run": receipt.dry_run,
                        "committed": receipt.committed,
                        "feature_id": Some(fid),
                        "extra": {
                            "action": action,
                            "cascaded_feature_ids": cascaded_ids,
                        },
                        "command_receipt": receipt,
                        "mass_properties": mass_props_json,
                        "diagnostics": diagnostics_json,
                    }))
                }
                Err(cmd_err) => {
                    // Preserve warm `self.cache` on dry_run, pre-rebuild validation errors, and
                    // staged auto-rollback failures (only clear if non-rollback RebuildFailed mutated it).
                    if !dry_run
                        && !auto_rollback
                        && matches!(
                            cmd_err,
                            hainbuch_core::command_engine::CommandError::RebuildFailed(_)
                        )
                    {
                        self.cache.clear();
                    }
                    ToolResult::err(cmd_err.to_string(), json!({ "rolled_back": true }))
                }
            };
        }

        let args_cloned = args.clone();
        let action_str = action.to_string();

        match self.run_transactional(dry_run, auto_rollback, move |doc| {
            let cascaded_ids: Vec<FeatureId> = Vec::new();
            match action_str.as_str() {
                "set_fields" => {
                    let fields = args_cloned
                        .get("fields")
                        .and_then(|v| v.as_object())
                        .ok_or("set_fields requires 'fields' JSON object")?;
                    let f = doc
                        .feature_mut(fid)
                        .ok_or_else(|| format!("Feature #{fid} not found"))?;
                    for (k, v) in fields {
                        apply_edit_field(&mut f.kind, k, v)?;
                    }
                }
                other => {
                    return Err(format!(
                        "Unknown edit action '{other}' (suppress|unsuppress|rename|move|delete|set_fields)"
                    ));
                }
            }
            Ok((
                Some(fid),
                json!({
                    "action": action_str,
                    "cascaded_feature_ids": cascaded_ids,
                }),
            ))
        }) {
            Ok((_fid, payload)) => ToolResult::ok(payload),
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 10: cad_set_parameter
    // -------------------------------------------------------------------------
    fn tool_set_parameter(&mut self, args: &Value) -> ToolResult {
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        let confirm_linked_refresh = match args.get("confirm_linked_source_refresh") {
            None | Some(Value::Null) => false,
            Some(v) => match v.as_bool() {
                Some(b) => b,
                None => {
                    return ToolResult::err(
                        "'confirm_linked_source_refresh' must be a boolean",
                        json!({}),
                    );
                }
            },
        };
        let explicit_material: Option<MaterialKind> = match args.get("material") {
            None | Some(Value::Null) => None,
            Some(v) => {
                let Some(mat_str) = v.as_str() else {
                    return ToolResult::err("'material' must be a string", json!({}));
                };
                match parse_material(mat_str) {
                    Some(mat) => Some(mat),
                    None => {
                        return ToolResult::err(
                            format!("Unknown material '{mat_str}'"),
                            json!({ "material": mat_str }),
                        );
                    }
                }
            }
        };
        let args_cloned = args.clone();

        if confirm_linked_refresh {
            let prev_doc = self.doc.clone();
            let mut working = self.doc.clone();
            if let (Some(name), Some(expr)) = (
                args_cloned.get("name").and_then(|v| v.as_str()),
                args_cloned.get("expr").and_then(|v| v.as_str()),
            ) {
                let unit = args_cloned
                    .get("unit")
                    .and_then(|v| v.as_str())
                    .unwrap_or("mm");
                let comment = args_cloned
                    .get("comment")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                working.set_parameter(name, expr, unit, comment);
            }
            if let Some(binds) = args_cloned.get("bindings").and_then(|v| v.as_array()) {
                if binds.len() > 1024 {
                    return ToolResult::err(
                        format!("bindings count {} exceeds safe limit (1024)", binds.len()),
                        json!({ "confirm_linked_source_refresh": true, "rolled_back": true }),
                    );
                }
                for b in binds {
                    let fid = match b.get("feature_id") {
                        Some(v) => match parse_strict_u32(v, "binding.feature_id") {
                            Ok(id) => id,
                            Err(msg) => {
                                return ToolResult::err(
                                    msg,
                                    json!({ "confirm_linked_source_refresh": true, "rolled_back": true }),
                                );
                            }
                        },
                        None => {
                            return ToolResult::err(
                                "binding requires 'feature_id'",
                                json!({ "confirm_linked_source_refresh": true, "rolled_back": true }),
                            );
                        }
                    };
                    let Some(field) = b.get("field").and_then(|v| v.as_str()) else {
                        return ToolResult::err(
                            "binding requires 'field'",
                            json!({ "confirm_linked_source_refresh": true, "rolled_back": true }),
                        );
                    };
                    let Some(expr) = b.get("expr").and_then(|v| v.as_str()) else {
                        return ToolResult::err(
                            "binding requires 'expr'",
                            json!({ "confirm_linked_source_refresh": true, "rolled_back": true }),
                        );
                    };
                    working.bind_parameter(fid, field, expr);
                }
            }
            if let Err(msg) = self.canonicalize_part_paths_in_place(
                &mut working,
                self.hcproj_temp_dir.as_ref().map(|d| d.path()),
            ) {
                return ToolResult::err(
                    msg,
                    json!({ "confirm_linked_source_refresh": true, "rolled_back": true }),
                );
            }
            let mut next_cache = RebuildCache::default();
            let mut test_out = working.rebuild_incremental(&mut next_cache, self.deflection);
            match working.confirm_linked_cad_source_refresh(&test_out, explicit_material) {
                Ok(refresh_audit) => {
                    test_out.mass_grams = Self::compute_verified_mass_grams(&working, &test_out);
                    if dry_run {
                        let mut payload = json!({
                            "ok": !test_out.has_errors(),
                            "dry_run": true,
                            "committed": false,
                            "rolled_back": false,
                            "linked_source_refresh_confirmed": true,
                            "parameter_count": working.parameters.len(),
                            "evaluated_parameters": test_out.resolved_parameters,
                            "material": if working.has_verified_material() {
                                json!(format!("{:?}", working.material))
                            } else {
                                Value::Null
                            },
                            "material_status": working.material_status,
                            "material_provenance": working.material_provenance_effective(),
                            "verified_mass_kg": working.verified_mass_kg(&test_out),
                            "linked_source_audit": if refresh_audit.has_linked_sources {
                                serde_json::to_value(&refresh_audit).unwrap_or(Value::Null)
                            } else {
                                Value::Null
                            },
                            "source_drift_detected": refresh_audit.drift_detected,
                            "source_drift_reason": refresh_audit.drift_reason,
                            "detected_live_source_sha256": refresh_audit.detected_live_source_sha256,
                            "detected_live_material": refresh_audit.detected_live_material,
                            "mass_properties": Self::mass_props_json(&test_out),
                            "diagnostics": Self::diagnostics_json(&test_out),
                        });
                        if let Some(mp_obj) = payload["mass_properties"].as_object_mut() {
                            mp_obj.insert(
                                "verified_mass_kg".into(),
                                json!(working.verified_mass_kg(&test_out)),
                            );
                            mp_obj.insert(
                                "material_status".into(),
                                serde_json::to_value(working.material_status).unwrap_or_default(),
                            );
                        }
                        return ToolResult::ok(payload);
                    }
                    self.push_undo_snapshot(prev_doc);
                    self.doc = working;
                    self.cache = next_cache;
                    self.last_build = test_out;
                    self.bump_doc_revision_and_invalidate_verification(
                        "cad_set_parameter:confirm_linked_source_refresh",
                    );
                    self.sync_session_evidence_if_present();
                    let mut payload = json!({
                        "ok": !self.last_build.has_errors(),
                        "dry_run": false,
                        "committed": true,
                        "rolled_back": false,
                        "linked_source_refresh_confirmed": true,
                        "parameter_count": self.doc.parameters.len(),
                        "evaluated_parameters": self.last_build.resolved_parameters,
                        "material": if self.doc.has_verified_material() {
                            json!(format!("{:?}", self.doc.material))
                        } else {
                            Value::Null
                        },
                        "mass_properties": Self::mass_props_json(&self.last_build),
                        "diagnostics": Self::diagnostics_json(&self.last_build),
                    });
                    if let Some(obj) = payload.as_object_mut() {
                        self.attach_document_provenance_fields_with_audit(obj, &refresh_audit);
                        if let Some(ref eg) = self.evidence_graph {
                            obj.insert("model_hash".into(), json!(eg.model_hash.as_str()));
                            obj.insert(
                                "evidence_release_allowed".into(),
                                json!(eg.release_allowed),
                            );
                            obj.insert(
                                "structural_fem_status".into(),
                                json!(eg
                                    .nodes
                                    .get(hainbuch_core::evidence::NODE_STRUCTURAL_FEM)
                                    .map(|n| n.status)),
                            );
                        }
                    }
                    return ToolResult::ok(payload);
                }
                Err(msg) => {
                    let live_audit = self.doc.audit_linked_cad_sources(Some(&self.last_build));
                    let mut details = json!({
                        "confirm_linked_source_refresh": true,
                        "rolled_back": true,
                    });
                    if let Some(obj) = details.as_object_mut() {
                        self.attach_document_provenance_fields_with_audit(obj, &live_audit);
                    }
                    return ToolResult::err(msg, details);
                }
            }
        }

        match self.run_transactional(dry_run, auto_rollback, move |doc| {
            if let Some(mat) = explicit_material {
                doc.assign_material_explicit(mat);
            }
            if let (Some(name), Some(expr)) = (
                args_cloned.get("name").and_then(|v| v.as_str()),
                args_cloned.get("expr").and_then(|v| v.as_str()),
            ) {
                let unit = args_cloned
                    .get("unit")
                    .and_then(|v| v.as_str())
                    .unwrap_or("mm");
                let comment = args_cloned
                    .get("comment")
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                doc.set_parameter(name, expr, unit, comment);
            }
            if let Some(binds) = args_cloned.get("bindings").and_then(|v| v.as_array()) {
                if binds.len() > 1024 {
                    return Err(format!(
                        "bindings count {} exceeds safe limit (1024)",
                        binds.len()
                    ));
                }
                for b in binds {
                    let fid = parse_strict_u32(
                        b.get("feature_id").ok_or("binding requires 'feature_id'")?,
                        "binding.feature_id",
                    )?;
                    let field = b
                        .get("field")
                        .and_then(|v| v.as_str())
                        .ok_or("binding requires 'field'")?;
                    let expr = b
                        .get("expr")
                        .and_then(|v| v.as_str())
                        .ok_or("binding requires 'expr'")?;
                    doc.bind_parameter(fid, field, expr);
                }
            }
            Ok((None, json!({ "parameter_count": doc.parameters.len() })))
        }) {
            Ok((_, mut payload)) => {
                if !dry_run {
                    if let Some(mat) = explicit_material {
                        if self.doc.has_external_linked_cad_sources()
                            && self.last_build.solid.is_some()
                            && !self
                                .doc
                                .audit_linked_cad_sources(Some(&self.last_build))
                                .drift_detected
                        {
                            self.doc
                                .assign_material_explicit_with_build(mat, &self.last_build);
                            self.last_build.mass_grams =
                                Self::compute_verified_mass_grams(&self.doc, &self.last_build);
                            self.sync_session_evidence_if_present();
                            payload["mass_properties"] = Self::mass_props_json(&self.last_build);
                        }
                    }
                    payload["evaluated_parameters"] = json!(self.last_build.resolved_parameters);
                    if let Some(obj) = payload.as_object_mut() {
                        self.attach_document_provenance_fields(obj);
                    }
                    if let Some(ref eg) = self.evidence_graph {
                        payload["model_hash"] = json!(eg.model_hash.as_str());
                        payload["evidence_release_allowed"] = json!(eg.release_allowed);
                        payload["structural_fem_status"] = json!(eg
                            .nodes
                            .get(hainbuch_core::evidence::NODE_STRUCTURAL_FEM)
                            .map(|n| n.status));
                    }
                }
                ToolResult::ok(payload)
            }
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 11: cad_undo_redo
    // -------------------------------------------------------------------------
    fn tool_undo_redo(&mut self, args: &Value) -> ToolResult {
        let action = args
            .get("action")
            .and_then(|v| v.as_str())
            .unwrap_or("undo");
        let switched = match action {
            "undo" => self.history.undo(self.doc.clone()),
            "redo" => self.history.redo(self.doc.clone()),
            other => {
                return ToolResult::err(
                    format!("Unknown undo/redo action '{other}' (expected 'undo' or 'redo')"),
                    json!({}),
                );
            }
        };
        let Some(mut new_doc) = switched else {
            return ToolResult::err(
                format!("Nothing to {action}"),
                json!({
                    "can_undo": self.history.can_undo(),
                    "can_redo": self.history.can_redo(),
                    "undo_len": self.undo_len(),
                    "redo_len": self.redo_len(),
                }),
            );
        };
        if let Err(e) = self.canonicalize_part_paths_in_place(
            &mut new_doc,
            self.hcproj_temp_dir.as_ref().map(|d| d.path()),
        ) {
            // Put document back in history stack cleanly
            match action {
                "undo" => {
                    let _ = self.history.redo(new_doc);
                }
                "redo" => {
                    let _ = self.history.undo(new_doc);
                }
                _ => {}
            }
            return ToolResult::err(e, json!({ "action": action }));
        }
        match action {
            "undo" => {
                self.undo_depth = self.undo_depth.saturating_sub(1);
                self.redo_depth = self.redo_depth.saturating_add(1);
            }
            "redo" => {
                self.redo_depth = self.redo_depth.saturating_sub(1);
                self.undo_depth = self.undo_depth.saturating_add(1).min(50);
            }
            _ => {}
        }
        let prev_pmi_gdt = self.doc.pmi_gdt.clone();
        let prev_pmi_datums = self.doc.pmi_datums.clone();
        self.doc = new_doc;
        if self.doc.pmi_gdt != prev_pmi_gdt || self.doc.pmi_datums != prev_pmi_datums {
            if let Some(ref mut drw) = self.last_drawing {
                drw.datum_tags = self.doc.pmi_datums.clone();
                drw.gdt_callouts = self.doc.pmi_gdt.clone();
            }
        }
        self.rebuild();
        self.bump_doc_revision_and_invalidate_verification("cad_undo_redo");
        self.sync_session_evidence_if_present();
        ToolResult::ok(self.state_summary_json())
    }

    // -------------------------------------------------------------------------
    // Tool 12: cad_render_views
    // -------------------------------------------------------------------------
    fn tool_render_views(&self, args: &Value) -> ToolResult {
        let preset_str = args
            .get("preset")
            .and_then(|v| v.as_str())
            .unwrap_or("quad");
        let Some(preset) = RenderViewPreset::parse(preset_str) else {
            return ToolResult::err(
                format!("Unknown render preset '{preset_str}'"),
                json!({ "valid": ["quad", "iso", "front", "back", "top", "bottom", "right", "left", "section_z", "section_x"] }),
            );
        };
        let width = args
            .get("width")
            .and_then(|v| v.as_u64())
            .unwrap_or(960)
            .clamp(160, 2048) as u32;
        let height = args
            .get("height")
            .and_then(|v| v.as_u64())
            .unwrap_or(720)
            .clamp(120, 2048) as u32;
        let ssaa = args.get("ssaa").and_then(|v| v.as_bool()).unwrap_or(true);
        let annotate_ids = args
            .get("annotate_ids")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);

        let render_res = render_part_png_detailed(
            self.last_build.solid.as_ref(),
            &self.last_build.mesh,
            &self.last_build.mass_props,
            self.doc.material.base_color(),
            preset,
            width,
            height,
            RenderOptions { ssaa, annotate_ids },
        );
        let png_bytes = render_res.png_bytes;

        let saved_path = if let Some(out_path) = args.get("output_path").and_then(|v| v.as_str()) {
            let p = match self.resolve_sandboxed_output_path(out_path) {
                Ok(p) => p,
                Err(e) => return ToolResult::err(e, json!({ "output_path": out_path })),
            };
            if let Some(parent) = p.parent() {
                if !parent.as_os_str().is_empty() {
                    let _ = std::fs::create_dir_all(parent);
                }
            }
            if let Err(e) = std::fs::write(&p, &png_bytes) {
                return ToolResult::err(format!("Failed to write PNG: {e}"), json!({}));
            }
            Some(p.to_string_lossy().to_string())
        } else {
            None
        };

        let b64 = encode_base64(&png_bytes);
        let mut payload = json!({
            "ok": true,
            "preset": preset_str,
            "width": width,
            "height": height,
            "ssaa": ssaa,
            "annotate_ids": annotate_ids,
            "section_fallback": render_res.section_fallback,
            "png_bytes": png_bytes.len(),
            "output_path": saved_path,
            "mass_properties": Self::mass_props_json(&self.last_build),
        });
        if render_res.section_fallback {
            payload["warning"] =
                json!("OCCT section cut failed; rendered unsectioned part as fallback");
        }
        ToolResult::ok_with_image(payload, b64)
    }

    // -------------------------------------------------------------------------
    // Tool 13: cad_run_fem
    // -------------------------------------------------------------------------
    fn tool_run_fem(&mut self, args: &Value) -> ToolResult {
        const FEM_ALLOWED_KEYS: &[&str] = &[
            "analysis_type",
            "adaptive_convergence",
            "target_disp_pct",
            "target_stress_pct",
            "require_3grid_richardson",
            "max_gci_disp_pct",
            "max_gci_energy_pct",
            "probe_points_mm",
            "max_dofs",
            "max_memory_mb",
            "start_resolution",
            "min_resolution",
            "max_resolution",
            "resolution_step",
            "max_steps",
            "fixed_refs",
            "load_refs",
            "timeout_secs",
            "mesher",
            "grid_resolution",
            "fixed_side",
            "load_side",
            "fixed_face_ids",
            "load_face_ids",
            "force_n",
            "hot_temp_c",
            "cold_temp_c",
            "ref_temp_c",
            "conductivity_w_mk",
            "alpha_per_k",
            "tangent_modulus_ratio",
            "tangent_modulus_mpa",
            "num_load_steps",
            "load_steps",
            "max_newton_iters",
            "num_modes",
            "min_safety_factor",
            "attach_evidence",
        ];
        let obj = match validate_allowed_tool_keys(args, "cad_run_fem", FEM_ALLOWED_KEYS) {
            Ok(o) => o,
            Err(e) => return e,
        };
        let linked_audit = self.reconcile_linked_sources_live("cad_run_fem:linked_source_drift");
        let Some(ref solid) = self.last_build.solid else {
            return ToolResult::err("No valid 3D solid available for FEM analysis", json!({}));
        };
        if !self.doc.has_verified_material() || linked_audit.drift_detected {
            let mut details = json!({});
            if let Some(obj) = details.as_object_mut() {
                self.attach_document_provenance_fields_with_audit(obj, &linked_audit);
            }
            return ToolResult::err(
                format!(
                    "FEM analysis rejected: active part material is unassigned/unknown ({}). Explicitly assign a verified engineering material or confirm linked-source refresh first.",
                    self.doc.material_display_name()
                ),
                details,
            );
        }
        let mut cfg = FemConfig {
            material: self.doc.material,
            ..Default::default()
        };
        let raw_grid_res = match parse_opt_strict_usize(obj, "grid_resolution") {
            Ok(v) => v,
            Err(e) => return e,
        };
        cfg.grid_resolution = match validate_opt_fem_grid_resolution(raw_grid_res) {
            Ok(res) => res,
            Err(msg) => {
                return ToolResult::err(msg, json!({ "field": "grid_resolution" }));
            }
        };
        let raw_mesher = match parse_opt_strict_str(obj, "mesher") {
            Ok(v) => v,
            Err(e) => return e,
        };
        cfg.mesher = match FemMesherKind::parse_optional_strict(
            raw_mesher,
            FemMesherKind::AutoConformalTet4,
        ) {
            Ok(m) => m,
            Err(msg) => return ToolResult::err(msg, json!({ "field": "mesher" })),
        };
        let raw_fixed_side = match parse_opt_strict_str(obj, "fixed_side") {
            Ok(v) => v,
            Err(e) => return e,
        };
        cfg.fixed_side =
            match BoundarySide::parse_optional_strict(raw_fixed_side, BoundarySide::BottomY) {
                Ok(side) => side,
                Err(msg) => return ToolResult::err(msg, json!({ "field": "fixed_side" })),
            };
        let raw_load_side = match parse_opt_strict_str(obj, "load_side") {
            Ok(v) => v,
            Err(e) => return e,
        };
        cfg.load_side = match BoundarySide::parse_optional_strict(raw_load_side, BoundarySide::TopY)
        {
            Ok(side) => side,
            Err(msg) => return ToolResult::err(msg, json!({ "field": "load_side" })),
        };
        let fixed_face_ids = match parse_opt_strict_u32_array(args, "fixed_face_ids", 4096) {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        if !fixed_face_ids.is_empty() {
            cfg.fixed_face_ids = fixed_face_ids;
        }
        let load_face_ids = match parse_opt_strict_u32_array(args, "load_face_ids", 4096) {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        if !load_face_ids.is_empty() {
            cfg.load_face_ids = load_face_ids;
        }
        let mut fixed_refs: Vec<hainbuch_core::fem::BoundaryReference> = match args
            .get("fixed_refs")
        {
            None | Some(Value::Null) => Vec::new(),
            Some(v) => match serde_json::from_value(v.clone()) {
                Ok(r) => r,
                Err(e) => return ToolResult::err(format!("Invalid 'fixed_refs': {e}"), json!({})),
            },
        };
        let mut load_refs: Vec<hainbuch_core::fem::BoundaryReference> = match args.get("load_refs")
        {
            None | Some(Value::Null) => Vec::new(),
            Some(v) => match serde_json::from_value(v.clone()) {
                Ok(r) => r,
                Err(e) => return ToolResult::err(format!("Invalid 'load_refs': {e}"), json!({})),
            },
        };
        if fixed_refs.is_empty() && !cfg.fixed_face_ids.is_empty() {
            for &fid in &cfg.fixed_face_ids {
                if let Some(br) = hainbuch_core::fem::BoundaryReference::capture_from_mesh(
                    fid,
                    &self.last_build.mesh,
                    Some(&self.last_build.tnp_registry),
                ) {
                    fixed_refs.push(br);
                }
            }
        }
        if load_refs.is_empty() && !cfg.load_face_ids.is_empty() {
            for &fid in &cfg.load_face_ids {
                if let Some(br) = hainbuch_core::fem::BoundaryReference::capture_from_mesh(
                    fid,
                    &self.last_build.mesh,
                    Some(&self.last_build.tnp_registry),
                ) {
                    load_refs.push(br);
                }
            }
        }
        cfg.fixed_refs = fixed_refs;
        cfg.load_refs = load_refs;
        if let Some(fvec) = match parse_opt_strict_vec3_f64(obj, "force_n") {
            Ok(v) => v,
            Err(e) => return e,
        } {
            cfg.force_n = fvec;
        }
        let job_ctx = match parse_opt_strict_f64_range(obj, "timeout_secs", 0.0, 600.0, false) {
            Ok(Some(secs)) => hainbuch_core::job::JobContext::with_deadline(
                std::time::Instant::now() + std::time::Duration::from_secs_f64(secs),
            ),
            Ok(None) => hainbuch_core::job::JobContext::new(),
            Err(e) => return e,
        };

        let adaptive_convergence = match parse_opt_strict_bool(obj, "adaptive_convergence") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return e,
        };
        let analysis_type = match parse_opt_strict_str(obj, "analysis_type") {
            Ok(Some(s)) => s.trim().to_ascii_lowercase(),
            Ok(None) => {
                if adaptive_convergence {
                    "adaptive_convergence".to_string()
                } else {
                    "static".to_string()
                }
            }
            Err(e) => return e,
        };
        if adaptive_convergence || analysis_type == "adaptive_convergence" {
            let mut acfg = hainbuch_core::fem::AdaptiveConvergenceConfig::default();
            let start_res_opt = if obj.contains_key("start_resolution") {
                match parse_opt_strict_usize(obj, "start_resolution") {
                    Ok(v) => v,
                    Err(e) => return e,
                }
            } else {
                match parse_opt_strict_usize(obj, "min_resolution") {
                    Ok(v) => v,
                    Err(e) => return e,
                }
            };
            if let Some(v) = start_res_opt {
                if !(4..=18).contains(&v) {
                    return ToolResult::err(
                        format!(
                            "Invalid 'start_resolution'={v}: must be in [4, 18] (silent clamping is prohibited)"
                        ),
                        json!({ "field": "start_resolution", "value": v }),
                    );
                }
                acfg.start_resolution = v;
            }
            if let Some(v) = match parse_opt_strict_usize(obj, "max_resolution") {
                Ok(v) => v,
                Err(e) => return e,
            } {
                if v < acfg.start_resolution || v > 20 {
                    return ToolResult::err(
                        format!(
                            "Invalid 'max_resolution'={v}: must be in [{}, 20] (silent clamping is prohibited)",
                            acfg.start_resolution
                        ),
                        json!({ "field": "max_resolution", "value": v }),
                    );
                }
                acfg.max_resolution = v;
            }
            if let Some(v) = match parse_opt_strict_usize(obj, "resolution_step") {
                Ok(v) => v,
                Err(e) => return e,
            } {
                if !(1..=6).contains(&v) {
                    return ToolResult::err(
                        format!("Invalid 'resolution_step'={v}: must be in [1, 6]"),
                        json!({ "field": "resolution_step", "value": v }),
                    );
                }
                acfg.resolution_step = v;
            } else if let Some(steps) = match parse_opt_strict_usize(obj, "max_steps") {
                Ok(v) => v,
                Err(e) => return e,
            } {
                if !(2..=6).contains(&steps) {
                    return ToolResult::err(
                        format!("Invalid 'max_steps'={steps}: must be in [2, 6]"),
                        json!({ "field": "max_steps", "value": steps }),
                    );
                }
                let span = acfg.max_resolution.saturating_sub(acfg.start_resolution);
                acfg.resolution_step = (span / (steps - 1).max(1)).max(1);
            }
            if let Some(v) =
                match parse_opt_strict_f64_range(obj, "target_disp_pct", 0.0, 100.0, false) {
                    Ok(v) => v,
                    Err(e) => return e,
                }
            {
                acfg.target_disp_rel_pct = v;
            }
            if let Some(v) =
                match parse_opt_strict_f64_range(obj, "target_stress_pct", 0.0, 100.0, false) {
                    Ok(v) => v,
                    Err(e) => return e,
                }
            {
                acfg.target_stress_rel_pct = v;
            }
            if let Some(req3) = match parse_opt_strict_bool(obj, "require_3grid_richardson") {
                Ok(v) => v,
                Err(e) => return e,
            } {
                acfg.require_3grid_richardson = req3;
            }
            if let Some(v) =
                match parse_opt_strict_f64_range(obj, "max_gci_disp_pct", 0.0, 50.0, false) {
                    Ok(v) => v,
                    Err(e) => return e,
                }
            {
                acfg.max_gci_disp_pct = Some(v);
            }
            if let Some(v) =
                match parse_opt_strict_f64_range(obj, "max_gci_energy_pct", 0.0, 50.0, false) {
                    Ok(v) => v,
                    Err(e) => return e,
                }
            {
                acfg.max_gci_energy_pct = Some(v);
            }
            if let Some(v) = match parse_opt_strict_usize(obj, "max_memory_mb") {
                Ok(v) => v,
                Err(e) => return e,
            } {
                if !(1..=16_384).contains(&v) {
                    return ToolResult::err(
                        format!("Invalid 'max_memory_mb'={v}: must be in [1, 16384]"),
                        json!({ "field": "max_memory_mb", "value": v }),
                    );
                }
                acfg.max_memory_bytes = v * 1024 * 1024;
            }
            if let Some(v) = match parse_opt_strict_usize(obj, "max_dofs") {
                Ok(v) => v,
                Err(e) => return e,
            } {
                if !(300..=1_000_000).contains(&v) {
                    return ToolResult::err(
                        format!("Invalid 'max_dofs'={v}: must be in [300, 1000000]"),
                        json!({ "field": "max_dofs", "value": v }),
                    );
                }
                acfg.max_dofs = v;
            }
            if let Some(arr_val) = obj.get("probe_points_mm").filter(|v| !v.is_null()) {
                let Some(arr) = arr_val.as_array() else {
                    return ToolResult::err(
                        "Field 'probe_points_mm' must be an array of [x, y, z] vectors",
                        json!({ "field": "probe_points_mm" }),
                    );
                };
                for (idx, item) in arr.iter().enumerate() {
                    let Some(p) = parse_vec3_opt(Some(item)) else {
                        return ToolResult::err(
                            format!("Invalid 'probe_points_mm[{idx}]': expected finite [x, y, z]"),
                            json!({ "field": "probe_points_mm", "index": idx }),
                        );
                    };
                    acfg.probe_points_mm.push(p);
                }
            }
            let report = hainbuch_core::fem::run_adaptive_mesh_convergence(
                solid,
                &self.last_build.mesh,
                &self.last_build.mass_props,
                &cfg,
                &acfg,
                Some(&self.last_build.tnp_registry),
                &job_ctx,
            );
            let converged = matches!(
                report.verdict,
                hainbuch_core::fem::ConvergenceVerdict::Converged
                    | hainbuch_core::fem::ConvergenceVerdict::StressSingularityDetected
            );
            let mut payload = serde_json::to_value(&report).unwrap_or_default();
            let used_gmsh = report
                .final_result
                .as_ref()
                .is_some_and(|r| r.mesher_used.contains("Gmsh"));
            let gmsh_prov = if used_gmsh {
                Some(resolve_gmsh_solver_report())
            } else {
                None
            };
            if let Some(obj) = payload.as_object_mut() {
                obj.insert("ok".into(), json!(converged));
                obj.insert("converged".into(), json!(converged));
                obj.insert("analysis_type".into(), json!("adaptive_convergence"));
                obj.insert(
                    "gmsh_version".into(),
                    json!(gmsh_prov.as_ref().and_then(|r| r.version_string.clone())),
                );
                obj.insert(
                    "gmsh_resolved_path".into(),
                    json!(gmsh_prov
                        .as_ref()
                        .and_then(|r| r.resolved_path.as_ref())
                        .map(|p| p.to_string_lossy().to_string())),
                );
                obj.insert(
                    "gmsh_source".into(),
                    json!(gmsh_prov
                        .as_ref()
                        .and_then(|r| r.source)
                        .map(|s| s.as_str())),
                );
            }
            return ToolResult::ok(payload);
        }
        match analysis_type.as_str() {
            "static" => {}
            "thermal" => {
                let hot_c = match parse_opt_strict_f64_finite(obj, "hot_temp_c") {
                    Ok(v) => v.unwrap_or(100.0),
                    Err(e) => return e,
                };
                let cold_c = match parse_opt_strict_f64_finite(obj, "cold_temp_c") {
                    Ok(v) => v.unwrap_or(20.0),
                    Err(e) => return e,
                };
                let k_cond =
                    match parse_opt_strict_f64_range(obj, "conductivity_w_mk", 0.0, 1.0e6, false) {
                        Ok(v) => v.unwrap_or_else(|| self.doc.material.thermal_conductivity_w_mk()),
                        Err(e) => return e,
                    };
                let th_cfg = ThermalFemConfig::from_fem_config(cfg.clone(), hot_c, cold_c, k_cond);
                let (bound_snapshot, solve_res) = if cfg.material == self.doc.material {
                    match FemSolveSnapshot::capture(&self.doc, &self.last_build) {
                        Ok(snap) => {
                            let res = hainbuch_core::fem::run_thermal_analysis_on_snapshot(
                                &snap, &th_cfg, &job_ctx,
                            );
                            (Some(snap), res)
                        }
                        Err(e) => {
                            return ToolResult::err(
                                format!("Thermal FEM pre-solve snapshot binding blocked: {e}"),
                                json!({ "analysis_type": "thermal" }),
                            );
                        }
                    }
                } else {
                    (
                        None,
                        hainbuch_core::fem::run_thermal_analysis_with_context(
                            solid,
                            &self.last_build.mesh,
                            &self.last_build.mass_props,
                            &cfg,
                            hot_c,
                            cold_c,
                            k_cond,
                            Some(&self.last_build.tnp_registry),
                            &job_ctx,
                        ),
                    )
                };
                return match solve_res {
                    Ok(tres) => {
                        let integrity_verified = tres.verify_integrity();
                        let model_binding_verified = bound_snapshot.as_ref().is_some_and(|s| {
                            tres.verify_model_binding(
                                s.binding(),
                                &th_cfg,
                                &self.last_build.mesh,
                                &self.last_build.mass_props,
                                Some(&self.last_build.tnp_registry),
                            )
                            .is_ok()
                        });
                        ToolResult::ok(json!({
                            "ok": integrity_verified && tres.energy_balance_passed,
                            "analysis_type": "thermal",
                            "dof_count": tres.dof_count,
                            "min_temp_c": tres.min_temp_c,
                            "max_temp_c": tres.max_temp_c,
                            "max_heat_flux_w_m2": tres.max_heat_flux_w_m2,
                            "relative_residual": tres.relative_residual,
                            "heat_balance_error_rel": tres.heat_balance_error_rel,
                            "energy_balance_passed": tres.energy_balance_passed,
                            "integrity_schema_version": tres.integrity.as_ref().map(|c| c.schema_version).unwrap_or(0),
                            "integrity_verified": integrity_verified,
                            "model_binding_verified": model_binding_verified,
                            "release_binding_supported": true,
                            "release_classification": MultiPhysicsReleaseClassification::ReleaseBindable,
                            "externally_physically_validated": false,
                            "model_hash": tres.integrity.as_ref().and_then(|c| c.model_hash.clone()),
                            "physics_config_sha256": tres.integrity.as_ref().map(|c| c.physics_config_sha256.clone()),
                            "result_payload_sha256": tres.integrity.as_ref().map(|c| c.result_payload_sha256.clone()),
                        }))
                    }
                    Err(e) => ToolResult::err(e, json!({ "analysis_type": "thermal" })),
                };
            }
            "thermomechanical" | "thermo_mechanical" => {
                let hot_c = match parse_opt_strict_f64_finite(obj, "hot_temp_c") {
                    Ok(v) => v.unwrap_or(120.0),
                    Err(e) => return e,
                };
                let cold_c = match parse_opt_strict_f64_finite(obj, "cold_temp_c") {
                    Ok(v) => v.unwrap_or(20.0),
                    Err(e) => return e,
                };
                let ref_c = match parse_opt_strict_f64_finite(obj, "ref_temp_c") {
                    Ok(v) => v.unwrap_or(cold_c),
                    Err(e) => return e,
                };
                let k_cond =
                    match parse_opt_strict_f64_range(obj, "conductivity_w_mk", 0.0, 1.0e6, false) {
                        Ok(v) => v.unwrap_or_else(|| self.doc.material.thermal_conductivity_w_mk()),
                        Err(e) => return e,
                    };
                let alpha = match parse_opt_strict_f64_range(obj, "alpha_per_k", 0.0, 1.0, false) {
                    Ok(v) => v.unwrap_or_else(|| self.doc.material.thermal_expansion_per_k()),
                    Err(e) => return e,
                };
                if args.get("force_n").is_none() {
                    cfg.force_n = [0.0, 0.0, 0.0];
                }
                let tm_cfg = ThermoMechanicalFemConfig::from_fem_config(
                    cfg.clone(),
                    hot_c,
                    cold_c,
                    ref_c,
                    k_cond,
                    alpha,
                );
                let (bound_snapshot, solve_res) = if cfg.material == self.doc.material {
                    match FemSolveSnapshot::capture(&self.doc, &self.last_build) {
                        Ok(snap) => {
                            let res = hainbuch_core::fem::run_thermomechanical_analysis_on_snapshot(
                                &snap, &tm_cfg, &job_ctx,
                            );
                            (Some(snap), res)
                        }
                        Err(e) => {
                            return ToolResult::err(
                                format!(
                                    "Thermo-mechanical FEM pre-solve snapshot binding blocked: {e}"
                                ),
                                json!({ "analysis_type": "thermomechanical" }),
                            );
                        }
                    }
                } else {
                    (
                        None,
                        hainbuch_core::fem::run_thermomechanical_analysis_with_context(
                            solid,
                            &self.last_build.mesh,
                            &self.last_build.mass_props,
                            &cfg,
                            hot_c,
                            cold_c,
                            ref_c,
                            k_cond,
                            alpha,
                            Some(&self.last_build.tnp_registry),
                            &job_ctx,
                        ),
                    )
                };
                return match solve_res {
                    Ok(tm) => {
                        let integrity_verified = tm.verify_integrity();
                        let model_binding_verified = bound_snapshot.as_ref().is_some_and(|s| {
                            tm.verify_model_binding(
                                s.binding(),
                                &tm_cfg,
                                &self.last_build.mesh,
                                &self.last_build.mass_props,
                                Some(&self.last_build.tnp_registry),
                            )
                            .is_ok()
                        });
                        ToolResult::ok(json!({
                            "ok": integrity_verified && tm.verify_numerical_invariants().is_ok(),
                            "analysis_type": "thermomechanical",
                            "dof_count": tm.dof_count,
                            "min_temp_c": tm.thermal.min_temp_c,
                            "max_temp_c": tm.thermal.max_temp_c,
                            "ref_temp_c": tm.ref_temp_c,
                            "alpha_per_k": tm.alpha_per_k,
                            "max_heat_flux_w_m2": tm.thermal.max_heat_flux_w_m2,
                            "max_displacement_mm": tm.max_displacement_mm,
                            "max_von_mises_mpa": tm.max_von_mises_mpa,
                            "min_safety_factor": tm.min_safety_factor,
                            "relative_residual": tm.relative_residual,
                            "integrity_schema_version": tm.integrity.as_ref().map(|c| c.schema_version).unwrap_or(0),
                            "integrity_verified": integrity_verified,
                            "model_binding_verified": model_binding_verified,
                            "release_binding_supported": true,
                            "release_classification": MultiPhysicsReleaseClassification::ReleaseBindable,
                            "externally_physically_validated": false,
                            "model_hash": tm.integrity.as_ref().and_then(|c| c.model_hash.clone()),
                            "physics_config_sha256": tm.integrity.as_ref().map(|c| c.physics_config_sha256.clone()),
                            "result_payload_sha256": tm.integrity.as_ref().map(|c| c.result_payload_sha256.clone()),
                        }))
                    }
                    Err(e) => ToolResult::err(e, json!({ "analysis_type": "thermomechanical" })),
                };
            }
            "elastoplastic" | "nonlinear" | "plasticity" => {
                let et_ratio = match parse_opt_strict_f64_range(
                    obj,
                    "tangent_modulus_ratio",
                    0.001,
                    0.95,
                    true,
                ) {
                    Ok(v) => v.unwrap_or(0.05),
                    Err(e) => return e,
                };
                let tangent_modulus_mpa =
                    match parse_opt_strict_f64_range(obj, "tangent_modulus_mpa", 0.0, 1.0e9, false)
                    {
                        Ok(v) => {
                            v.unwrap_or_else(|| self.doc.material.youngs_modulus_mpa() * et_ratio)
                        }
                        Err(e) => return e,
                    };
                let num_load_steps = match parse_nonlinear_fem_steps(args, 6, 20) {
                    Ok(n) => n,
                    Err(msg) => {
                        return ToolResult::err(msg, json!({ "analysis_type": "elastoplastic" }));
                    }
                };
                let max_newton_iters = match parse_nonlinear_max_newton_iters(args) {
                    Ok(n) => n,
                    Err(msg) => {
                        return ToolResult::err(msg, json!({ "analysis_type": "elastoplastic" }));
                    }
                };
                let ep_cfg = ElastoplasticFemConfig::from_fem_config(
                    cfg.clone(),
                    tangent_modulus_mpa,
                    num_load_steps,
                );
                let (bound_snapshot, solve_res) = if cfg.material == self.doc.material {
                    match FemSolveSnapshot::capture(&self.doc, &self.last_build) {
                        Ok(snap) => {
                            let res = hainbuch_core::fem::run_elastoplastic_analysis_on_snapshot(
                                &snap, &ep_cfg, &job_ctx,
                            );
                            (Some(snap), res)
                        }
                        Err(e) => {
                            return ToolResult::err(
                                format!(
                                    "Elastoplastic FEM pre-solve snapshot binding blocked: {e}"
                                ),
                                json!({ "analysis_type": "elastoplastic" }),
                            );
                        }
                    }
                } else {
                    (
                        None,
                        hainbuch_core::fem::run_elastoplastic_analysis_with_context(
                            solid,
                            &self.last_build.mesh,
                            &self.last_build.mass_props,
                            &cfg,
                            tangent_modulus_mpa,
                            num_load_steps,
                            Some(&self.last_build.tnp_registry),
                            &job_ctx,
                        ),
                    )
                };
                return match solve_res {
                    Ok(ep) => {
                        let within_budget = ep.total_newton_iterations
                            <= num_load_steps.saturating_mul(max_newton_iters);
                        let converged = ep.converged && within_budget;
                        let integrity_verified = ep.verify_integrity();
                        let invariants_ok = ep.verify_numerical_invariants().is_ok();
                        let model_binding_verified = bound_snapshot.as_ref().is_some_and(|s| {
                            ep.verify_model_binding(
                                s.binding(),
                                &ep_cfg,
                                &self.last_build.mesh,
                                &self.last_build.mass_props,
                                Some(&self.last_build.tnp_registry),
                            )
                            .is_ok()
                        });
                        let authoritative_provenance = ep.integrity.as_deref().is_some_and(|c| {
                            c.provenance_trust
                                == Some(hainbuch_kernel::MeshProvenanceTrust::AuthoritativeCoupled)
                        });
                        let release_grade = converged
                            && integrity_verified
                            && model_binding_verified
                            && invariants_ok
                            && authoritative_provenance;
                        ToolResult::ok(json!({
                            "ok": converged && integrity_verified && invariants_ok,
                            "analysis_type": "elastoplastic",
                            "converged": converged,
                            "within_newton_budget": within_budget,
                            "num_load_steps": num_load_steps,
                            "max_newton_iters": max_newton_iters,
                            "dof_count": ep.dof_count,
                            "max_displacement_mm": ep.max_displacement_mm,
                            "max_von_mises_mpa": ep.max_von_mises_mpa,
                            "max_equiv_plastic_strain": ep.max_equiv_plastic_strain,
                            "yielded_element_count": ep.yielded_element_count,
                            "total_element_count": ep.total_element_count,
                            "total_newton_iterations": ep.total_newton_iterations,
                            "equilibrium_error_rel": ep.equilibrium_error_rel,
                            "elastic_strain_energy_mj": ep.elastic_strain_energy_mj,
                            "plastic_dissipation_mj": ep.plastic_dissipation_mj,
                            "load_disp_curve": ep.load_disp_curve,
                            "integrity_schema_version": ep.integrity.as_deref().map(|c| c.schema_version).unwrap_or(0),
                            "integrity_verified": integrity_verified,
                            "model_binding_verified": model_binding_verified,
                            "numerical_invariants_verified": invariants_ok,
                            "release_grade": release_grade,
                            "release_binding_supported": true,
                            "release_classification": MultiPhysicsReleaseClassification::ReleaseBindable,
                            "externally_physically_validated": false,
                            "model_hash": ep.integrity.as_deref().and_then(|c| c.model_hash.clone()),
                            "physics_config_sha256": ep.integrity.as_deref().map(|c| c.physics_config_sha256.clone()),
                            "result_payload_sha256": ep.integrity.as_deref().map(|c| c.result_payload_sha256.clone()),
                        }))
                    }
                    Err(e) => ToolResult::err(e, json!({ "analysis_type": "elastoplastic" })),
                };
            }
            "nlgeom" | "large_deformation" | "geometric_nonlinear" => {
                let num_load_steps = match parse_nonlinear_fem_steps(args, 8, 24) {
                    Ok(n) => n,
                    Err(msg) => {
                        return ToolResult::err(msg, json!({ "analysis_type": "nlgeom" }));
                    }
                };
                let max_newton_iters = match parse_nonlinear_max_newton_iters(args) {
                    Ok(n) => n,
                    Err(msg) => {
                        return ToolResult::err(msg, json!({ "analysis_type": "nlgeom" }));
                    }
                };
                let nl_cfg = NlgeomFemConfig::from_fem_config(cfg.clone(), num_load_steps);
                let (bound_snapshot, solve_res) = if cfg.material == self.doc.material {
                    match FemSolveSnapshot::capture(&self.doc, &self.last_build) {
                        Ok(snap) => {
                            let res = hainbuch_core::fem::run_nlgeom_analysis_on_snapshot(
                                &snap, &nl_cfg, &job_ctx,
                            );
                            (Some(snap), res)
                        }
                        Err(e) => {
                            return ToolResult::err(
                                format!("NLGEOM FEM pre-solve snapshot binding blocked: {e}"),
                                json!({ "analysis_type": "nlgeom" }),
                            );
                        }
                    }
                } else {
                    (
                        None,
                        hainbuch_core::fem::run_nlgeom_analysis_with_context(
                            solid,
                            &self.last_build.mesh,
                            &self.last_build.mass_props,
                            &cfg,
                            num_load_steps,
                            Some(&self.last_build.tnp_registry),
                            &job_ctx,
                        ),
                    )
                };
                return match solve_res {
                    Ok(nl) => {
                        let within_budget = nl.total_newton_iterations
                            <= num_load_steps.saturating_mul(max_newton_iters);
                        let converged = nl.converged && within_budget;
                        let integrity_verified = nl.verify_integrity();
                        let invariants_ok = nl.verify_numerical_invariants().is_ok();
                        let model_binding_verified = bound_snapshot.as_ref().is_some_and(|s| {
                            nl.verify_model_binding(
                                s.binding(),
                                &nl_cfg,
                                &self.last_build.mesh,
                                &self.last_build.mass_props,
                                Some(&self.last_build.tnp_registry),
                            )
                            .is_ok()
                        });
                        let authoritative_provenance = nl.integrity.as_deref().is_some_and(|c| {
                            c.provenance_trust
                                == Some(hainbuch_kernel::MeshProvenanceTrust::AuthoritativeCoupled)
                        });
                        let release_grade = converged
                            && integrity_verified
                            && model_binding_verified
                            && invariants_ok
                            && authoritative_provenance;
                        ToolResult::ok(json!({
                            "ok": converged && integrity_verified && invariants_ok,
                            "analysis_type": "nlgeom",
                            "converged": converged,
                            "within_newton_budget": within_budget,
                            "num_load_steps": num_load_steps,
                            "max_newton_iters": max_newton_iters,
                            "dof_count": nl.dof_count,
                            "max_displacement_mm": nl.max_displacement_mm,
                            "linear_max_displacement_mm": nl.linear_max_displacement_mm,
                            "geometric_stiffening_ratio": nl.geometric_stiffening_ratio,
                            "max_cauchy_von_mises_mpa": nl.max_cauchy_von_mises_mpa,
                            "equilibrium_error_rel": nl.equilibrium_error_rel,
                            "strain_energy_mj": nl.strain_energy_mj,
                            "min_det_f": nl.min_det_f,
                            "total_newton_iterations": nl.total_newton_iterations,
                            "load_disp_curve": nl.load_disp_curve,
                            "integrity_schema_version": nl.integrity.as_deref().map(|c| c.schema_version).unwrap_or(0),
                            "integrity_verified": integrity_verified,
                            "model_binding_verified": model_binding_verified,
                            "numerical_invariants_verified": invariants_ok,
                            "release_grade": release_grade,
                            "release_binding_supported": true,
                            "release_classification": MultiPhysicsReleaseClassification::ReleaseBindable,
                            "externally_physically_validated": false,
                            "model_hash": nl.integrity.as_deref().and_then(|c| c.model_hash.clone()),
                            "physics_config_sha256": nl.integrity.as_deref().map(|c| c.physics_config_sha256.clone()),
                            "result_payload_sha256": nl.integrity.as_deref().map(|c| c.result_payload_sha256.clone()),
                        }))
                    }
                    Err(e) => ToolResult::err(e, json!({ "analysis_type": "nlgeom" })),
                };
            }
            "buckling" => {
                let num_modes = match parse_opt_strict_usize(obj, "num_modes") {
                    Ok(Some(n)) if (1..=12).contains(&n) => n,
                    Ok(Some(n)) => {
                        return ToolResult::err(
                            format!("Invalid buckling 'num_modes'={n}: must be in [1, 12]"),
                            json!({ "field": "num_modes", "value": n }),
                        );
                    }
                    Ok(None) => 2,
                    Err(e) => return e,
                };
                let bk_cfg = BucklingFemConfig::from_fem_config(cfg.clone(), num_modes);
                let (bound_snapshot, solve_res) = if cfg.material == self.doc.material {
                    match FemSolveSnapshot::capture(&self.doc, &self.last_build) {
                        Ok(snap) => {
                            let res = hainbuch_core::fem::run_buckling_analysis_on_snapshot(
                                &snap, &bk_cfg, &job_ctx,
                            );
                            (Some(snap), res)
                        }
                        Err(e) => {
                            return ToolResult::err(
                                format!("Buckling FEM pre-solve snapshot binding blocked: {e}"),
                                json!({ "analysis_type": "buckling" }),
                            );
                        }
                    }
                } else {
                    (
                        None,
                        hainbuch_core::fem::run_buckling_analysis_with_context(
                            solid,
                            &self.last_build.mesh,
                            &self.last_build.mass_props,
                            &cfg,
                            num_modes,
                            Some(&self.last_build.tnp_registry),
                            &job_ctx,
                        ),
                    )
                };
                return match solve_res {
                    Ok(bres) => {
                        let integrity_verified = bres.verify_integrity();
                        let model_binding_verified = bound_snapshot.as_ref().is_some_and(|s| {
                            bres.verify_model_binding(
                                s.binding(),
                                &bk_cfg,
                                &self.last_build.mesh,
                                &self.last_build.mass_props,
                                Some(&self.last_build.tnp_registry),
                            )
                            .is_ok()
                        });
                        ToolResult::ok(json!({
                            "ok": integrity_verified && bres.verify_numerical_invariants().is_ok(),
                            "analysis_type": "buckling",
                            "dof_count": bres.dof_count,
                            "critical_load_factor": bres.critical_load_factor,
                            "buckling_safe": bres.buckling_safe,
                            "pre_buckling_max_disp_mm": bres.pre_buckling_max_disp_mm,
                            "mode_load_factors": bres.modes.iter().map(|m| m.load_factor).collect::<Vec<_>>(),
                            "integrity_schema_version": bres.integrity.as_ref().map(|c| c.schema_version).unwrap_or(0),
                            "integrity_verified": integrity_verified,
                            "model_binding_verified": model_binding_verified,
                            "release_binding_supported": true,
                            "release_classification": MultiPhysicsReleaseClassification::ReleaseBindable,
                            "externally_physically_validated": false,
                            "model_hash": bres.integrity.as_ref().and_then(|c| c.model_hash.clone()),
                            "physics_config_sha256": bres.integrity.as_ref().map(|c| c.physics_config_sha256.clone()),
                            "result_payload_sha256": bres.integrity.as_ref().map(|c| c.result_payload_sha256.clone()),
                        }))
                    }
                    Err(e) => ToolResult::err(e, json!({ "analysis_type": "buckling" })),
                };
            }
            other => {
                return ToolResult::err(
                    format!(
                        "Unknown analysis_type '{other}': expected 'static', 'thermal', 'thermomechanical', 'elastoplastic', 'nlgeom', or 'buckling'"
                    ),
                    json!({ "analysis_type": other }),
                );
            }
        }

        let min_required_sf =
            match parse_opt_strict_f64_range(obj, "min_safety_factor", 0.0, 1.0e6, false) {
                Ok(v) => v.unwrap_or(1.5),
                Err(e) => return e,
            };
        let attach_evidence = match parse_opt_strict_bool(obj, "attach_evidence") {
            Ok(v) => v.unwrap_or(true),
            Err(e) => return e,
        };
        let bound_snapshot = if cfg.material == self.doc.material {
            match hainbuch_core::fem::FemSolveSnapshot::capture(&self.doc, &self.last_build) {
                Ok(snap) => Some(snap),
                Err(e) => {
                    return ToolResult::err(
                        format!("Static FEM pre-solve snapshot binding blocked: {e}"),
                        json!({
                            "analysis_type": "static",
                            "material_status": self.doc.material_status,
                            "verified_mass_kg": self.doc.verified_mass_kg(&self.last_build),
                        }),
                    );
                }
            }
        } else {
            None
        };
        let res = if let Some(ref snap) = bound_snapshot {
            match hainbuch_core::fem::run_fem_analysis_on_snapshot(snap, &cfg, &job_ctx) {
                Ok(r) => r,
                Err(e) => return ToolResult::err(e, json!({ "analysis_type": "static" })),
            }
        } else {
            hainbuch_core::fem::run_fem_analysis_with_tnp(
                solid,
                &self.last_build.mesh,
                &self.last_build.mass_props,
                &cfg,
                Some(&self.last_build.tnp_registry),
                &job_ctx,
            )
        };
        let pillars = res.verification_pillars(
            bound_snapshot.as_ref().map(|s| {
                (
                    s.binding(),
                    &cfg,
                    &self.last_build.mesh,
                    Some(&self.last_build.tnp_registry),
                )
            }),
            None,
        );
        let mass_kg =
            (self.last_build.mass_props.volume_mm3 * self.doc.material.density_g_cm3() * 1e-6)
                .max(0.0);
        let cert = res.integrity.as_ref();
        let tet10_cert_json = cert.and_then(|c| c.tet10_jacobian_cert.as_ref()).map(|jc| {
            json!({
                "total_elements": jc.total_elements,
                "certified_positive_elements": jc.certified_positive_elements,
                "certified_inverted_elements": jc.certified_inverted_elements,
                "inconclusive_elements": jc.inconclusive_elements,
                "fast_affine_elements": jc.fast_affine_elements,
                "subdivided_elements": jc.subdivided_elements,
                "max_subdivisions": jc.max_subdivisions,
                "min_bernstein_lb": jc.min_bernstein_lb,
                "min_sample_det": jc.min_sample_det,
                "all_certified_positive": jc.all_certified_positive(),
            })
        });

        let mut evidence_attached = false;
        let mut evidence_attach_error: Option<String> = None;
        let mut attached_revision_key: Option<hainbuch_core::evidence::StructuralFemRevisionKey> =
            None;
        if attach_evidence
            && bound_snapshot.is_some()
            && res.converged
            && matches!(res.status, hainbuch_core::fem::FemStatus::Valid)
        {
            let mut sync_scenario = self.evidence_scenario.clone();
            sync_scenario.structural_fem_load_case = None;
            let eg = self.evidence_graph.get_or_insert_with(|| {
                hainbuch_core::evidence::EngineeringEvidenceGraph::build(
                    &self.doc,
                    &self.last_build,
                    &sync_scenario,
                )
            });
            let policy = hainbuch_core::evidence::ValidationPolicy::concept_design();
            let _ = eg.sync_fem_evidence_for_live_model(
                &self.doc,
                &self.last_build,
                Some(&cfg),
                &sync_scenario,
                &policy,
            );
            match eg.attach_fem_evidence_to_ledger(
                &self.doc,
                &self.last_build,
                &res,
                &cfg,
                min_required_sf,
            ) {
                Ok(rev_key) => {
                    self.last_fem_config = Some(cfg.clone());
                    self.evidence_scenario.structural_fem_load_case = None;
                    evidence_attached = true;
                    attached_revision_key = Some(rev_key);
                }
                Err(err) => {
                    evidence_attach_error = Some(err);
                }
            }
        }

        let gmsh_prov = if res.mesher_used.contains("Gmsh") {
            Some(resolve_gmsh_solver_report())
        } else {
            None
        };
        let gmsh_version = gmsh_prov.as_ref().and_then(|r| r.version_string.clone());
        let gmsh_resolved_path = gmsh_prov
            .as_ref()
            .and_then(|r| r.resolved_path.as_ref())
            .map(|p| p.to_string_lossy().to_string());
        let gmsh_source = gmsh_prov
            .as_ref()
            .and_then(|r| r.source)
            .map(|s| s.as_str());

        let fem_ok = res.converged
            && matches!(res.status, hainbuch_core::fem::FemStatus::Valid)
            && res.overall_verdict != OverallEngineeringVerdict::Fail;
        ToolResult::ok(json!({
            "ok": fem_ok,
            "status": format!("{:?}", res.status),
            "overall_verdict": res.overall_verdict,
            "safety_release_allowed": res.safety_release_allowed,
            "numerical_solve_converged": res.numerical_solve_converged,
            "physical_validity": res.physical_validity,
            "validation_level": "NumericalSimulation",
            "mesher_used": res.mesher_used,
            "gmsh_version": gmsh_version,
            "gmsh_resolved_path": gmsh_resolved_path,
            "gmsh_source": gmsh_source,
            "fixed_face_ids": cfg.fixed_face_ids,
            "load_face_ids": cfg.load_face_ids,
            "fixed_ref_count": cfg.fixed_refs.len(),
            "load_ref_count": cfg.load_refs.len(),
            "mass_kg": mass_kg,
            "num_elements": res.num_elements,
            "num_nodes": res.num_nodes,
            "num_dofs": res.num_dofs,
            "cg_iterations": res.cg_iterations,
            "converged": res.converged,
            "youngs_modulus_mpa": res.youngs_modulus_mpa,
            "poissons_ratio": res.poissons_ratio,
            "yield_strength_mpa": res.yield_strength_mpa,
            "max_displacement_mm": res.max_displacement_mm,
            "max_von_mises_mpa": res.max_von_mises_mpa,
            "strain_energy_mj": res.strain_energy_mj,
            "min_safety_factor": res.min_safety_factor,
            "reaction_force_n": res.reaction_force_n,
            "equilibrium_error_rel": res.equilibrium_error_rel,
            "reaction_moment_n_mm": res.reaction_moment_n_mm,
            "moment_equilibrium_error_rel": res.moment_equilibrium_error_rel,
            "integrity_schema_version": cert.map(|c| c.schema_version).unwrap_or(0),
            "integrity_verified": pillars.integrity_verified,
            "model_binding_verified": pillars.model_binding_verified,
            "numerical_equilibrium_verified": pillars.numerical_equilibrium_verified,
            "externally_physically_validated": pillars.externally_physically_validated,
            "model_revision_sha256": cert.and_then(|c| c.model_revision_sha256.clone()),
            "brep_solid_sha256": cert.map(|c| c.brep_solid_sha256.clone()),
            "input_geometry_sha256": cert.map(|c| c.input_geometry_sha256.clone()),
            "material_sha256": cert.map(|c| c.material_sha256.clone()),
            "tnp_registry_sha256": cert.map(|c| c.tnp_registry_sha256.clone()),
            "bc_provenance_sha256": cert.map(|c| c.bc_provenance_sha256.clone()),
            "volume_mesh_sha256": cert.and_then(|c| c.volume_mesh_sha256.clone()),
            "discrete_bc_sha256": cert.and_then(|c| c.discrete_bc_sha256.clone()),
            "certificate_sha256": cert.map(|c| c.certificate_sha256.clone()),
            "tet10_jacobian_cert": tet10_cert_json,
            "evidence_attached": evidence_attached,
            "attached_revision_key": attached_revision_key,
            "evidence_attach_error": evidence_attach_error,
            "errors": res.errors,
            "warnings": res.warnings,
            "elapsed_ms": res.elapsed_ms,
            "meshing_ms": res.meshing_ms,
            "solve_ms": res.solve_ms,
        }))
    }

    // -------------------------------------------------------------------------
    // Tool 14: cad_generate_drawing
    // -------------------------------------------------------------------------
    fn tool_generate_drawing(&mut self, args: &Value) -> ToolResult {
        let format = args
            .get("format")
            .and_then(|v| v.as_str())
            .unwrap_or("svg")
            .to_ascii_lowercase();
        let Some(out_path) = args
            .get("output_path")
            .or_else(|| args.get("path"))
            .and_then(|v| v.as_str())
        else {
            return ToolResult::err("Missing required 'output_path'", json!({}));
        };
        let p = match self.resolve_sandboxed_output_path(out_path) {
            Ok(p) => p,
            Err(e) => return ToolResult::err(e, json!({ "output_path": out_path })),
        };
        let target_arg = match args.get("target") {
            None | Some(Value::Null) => None,
            Some(v) => {
                match v.as_str() {
                    Some(s) => match s.trim().to_ascii_lowercase().as_str() {
                        "assembly" | "asm" => Some("assembly"),
                        "part" => Some("part"),
                        other => {
                            return ToolResult::err(
                            format!("Unknown drawing target '{other}' (expected 'part' or 'assembly')"),
                            json!({ "target": other }),
                        );
                        }
                    },
                    None => {
                        return ToolResult::err(
                            "'target' must be a string ('part' or 'assembly')",
                            json!({}),
                        );
                    }
                }
            }
        };
        let use_assembly = match target_arg {
            Some("assembly") => true,
            Some("part") => false,
            None => {
                self.active_target_is_assembly
                    || (self.last_build.solid.is_none() && self.last_assembly.is_some())
            }
            _ => false,
        };

        if use_assembly {
            let Some(asm) = self.last_assembly.clone() else {
                return ToolResult::err(
                    "No active assembly available for assembly technical drawing",
                    json!({ "target": "assembly" }),
                );
            };
            // Re-solve freshly from live disk sources so any external STEP/sidecar change or
            // drift is reflected immediately in title block, BOM, and approval gates.
            let asm_build = asm.solve_and_build(self.deflection);
            if asm_build.has_blocking_errors() || asm_build.compound_solid.is_none() {
                let err_details = json!({
                    "assembly_name": asm.name,
                    "missing_components": asm_build.missing_components,
                    "solve_status": format!("{:?}", asm_build.solve_status),
                    "has_blocking_errors": asm_build.has_blocking_errors(),
                });
                self.last_assembly_build = Some(asm_build);
                return ToolResult::err(
                    "No valid 3D assembly compound solid available for assembly technical drawing",
                    err_details,
                );
            }
            let mut drw_cfg = self.last_drawing.clone().unwrap_or_default();
            if let Some(t) = args.get("title").and_then(|v| v.as_str()) {
                drw_cfg.title = t.to_string();
            } else {
                drw_cfg.title = asm.name.clone();
            }
            if let Some(pn) = args.get("part_number").and_then(|v| v.as_str()) {
                drw_cfg.part_number = pn.to_string();
            }
            if let Some(rev) = args.get("revision").and_then(|v| v.as_str()) {
                drw_cfg.revision = rev.to_string();
            }
            if let Some(sz) = args.get("sheet_size").and_then(|v| v.as_str()) {
                match parse_sheet_size(sz) {
                    Ok(parsed) => drw_cfg.sheet_size = parsed,
                    Err(e) => return ToolResult::err(e, json!({ "sheet_size": sz })),
                }
            }
            if let Some(orient) = args.get("orientation").and_then(|v| v.as_str()) {
                match parse_sheet_orientation(orient) {
                    Ok(parsed) => drw_cfg.orientation = parsed,
                    Err(e) => return ToolResult::err(e, json!({ "orientation": orient })),
                }
            }
            if let Some(sec) = args.get("include_section_view").and_then(|v| v.as_bool()) {
                drw_cfg.include_section_view = sec;
            }
            if let Some(hid) = args.get("show_hidden_lines").and_then(|v| v.as_bool()) {
                drw_cfg.show_hidden_lines = hid;
            }
            if let Some(ht) = args.get("show_hole_table").and_then(|v| v.as_bool()) {
                drw_cfg.show_hole_table = ht;
            }
            if let Some(exp) = args.get("exploded").and_then(|v| v.as_bool()) {
                drw_cfg.exploded = exp;
            }
            if let Some(dv_arr) = args.get("detail_views").and_then(|v| v.as_array()) {
                match parse_detail_views(dv_arr) {
                    Ok(parsed) => drw_cfg.detail_views = parsed,
                    Err(e) => return ToolResult::err(e, json!({})),
                }
            }
            if let Some(av_arr) = args.get("auxiliary_views").and_then(|v| v.as_array()) {
                match parse_auxiliary_views(av_arr) {
                    Ok(parsed) => drw_cfg.auxiliary_views = parsed,
                    Err(e) => return ToolResult::err(e, json!({})),
                }
            }
            let title_for_asm = drw_cfg.title.clone();
            let Some(drw_out) =
                generate_assembly_drawing(&title_for_asm, &asm_build, Some(&drw_cfg))
            else {
                self.last_assembly_build = Some(asm_build);
                return ToolResult::err(
                    "Failed to generate assembly technical drawing",
                    json!({ "assembly_name": asm.name }),
                );
            };
            let rendered_bytes: Vec<u8> = match format.as_str() {
                "svg" => render_drawing_svg(&drw_out).into_bytes(),
                "pdf" => export_drawing_pdf(&drw_out),
                "dxf" => export_drawing_dxf(&drw_out).into_bytes(),
                other => {
                    self.last_assembly_build = Some(asm_build);
                    return ToolResult::err(
                        format!("Unsupported drawing format '{other}' (svg|pdf|dxf)"),
                        json!({}),
                    );
                }
            };
            if let Some(parent) = p.parent() {
                if !parent.as_os_str().is_empty() {
                    let _ = std::fs::create_dir_all(parent);
                }
            }
            if let Err(e) = std::fs::write(&p, &rendered_bytes) {
                self.last_assembly_build = Some(asm_build);
                return ToolResult::err(
                    format!("Failed to write {}: {e}", format.to_ascii_uppercase()),
                    json!({}),
                );
            }
            let bytes_written = rendered_bytes.len();
            let title_block_mass_display = drw_out.title_block_mass_display();
            let title_block_material_display = drw_out.title_block_material_display().to_string();
            let sheet_size_code = drw_cfg.sheet_size.format_code();
            let orientation_str = match drw_cfg.orientation {
                SheetOrientation::Landscape => "landscape",
                SheetOrientation::Portrait => "portrait",
            };
            let has_drift = asm_build.has_any_material_source_drift();
            let verified_mass_kg = asm_build.verified_total_mass_grams.map(|g| g / 1000.0);
            let leaves_json = Self::assembly_leaves_json(&asm, &asm_build);
            let drawing_release_status = Self::classify_drawing_release_status(
                drw_cfg.approval.is_some(),
                drw_out.approval_valid,
            );
            let payload = json!({
                "ok": true,
                "drawing_kind": "assembly",
                "assembly_name": asm.name,
                "format": format,
                "output_path": p.to_string_lossy(),
                "bytes_written": bytes_written,
                "sheet_size": sheet_size_code,
                "scale_label": drw_out.scale_label,
                "orientation": orientation_str,
                "exploded": drw_cfg.exploded,
                "view_count": drw_out.views.len(),
                "auto_dimensions_count": drw_out.dimensions.len(),
                "bom_count": asm_build.bom.len(),
                "bom": asm_build.bom,
                "all_materials_verified": asm_build.all_materials_verified,
                "unverified_material_components": asm_build.unverified_material_components,
                "verified_total_mass_grams": asm_build.verified_total_mass_grams,
                "verified_mass_kg": verified_mass_kg,
                "verified_center_of_gravity_mm": asm_build.verified_center_of_gravity_mm,
                "has_material_source_drift": has_drift,
                "leaves": leaves_json,
                "mass_verified": drw_out.mass_verified,
                "title_block_mass_display": title_block_mass_display,
                "title_block_material_display": title_block_material_display,
                "material_status": drw_out.material_status,
                "linked_source_drift_detected": drw_out.linked_source_drift_detected,
                "linked_source_drift_reason": drw_out.linked_source_drift_reason,
                "model_fingerprint_sha256": drw_out.model_fingerprint,
                "drawing_fingerprint_sha256": drw_out.content_fingerprint,
                "approval_valid": drw_out.approval_valid,
                "is_approved": drw_out.approval_valid,
                "is_draft_unapproved": !drw_out.approval_valid,
                "drawing_release_status": drawing_release_status,
                "approval_invalidation_reason": drw_out.approval_invalidation_reason,
            });
            self.last_drawing = Some(drw_cfg);
            self.last_assembly_build = Some(asm_build);
            return ToolResult::ok(payload);
        }

        let linked_audit =
            self.reconcile_linked_sources_live("cad_generate_drawing:linked_source_drift");
        let Some(ref solid) = self.last_build.solid else {
            return ToolResult::err(
                "No valid 3D solid available for technical drawing",
                json!({}),
            );
        };

        let explicit_sheet_arg = args.get("sheet_size").and_then(|v| v.as_str());
        let had_existing_drawing = self.last_drawing.is_some();
        let mut drw_cfg = self
            .last_drawing
            .clone()
            .unwrap_or_else(|| DrawingDocument::for_part(&self.doc));
        if let Some(t) = args.get("title").and_then(|v| v.as_str()) {
            drw_cfg.title = t.to_string();
        }
        if let Some(pn) = args.get("part_number").and_then(|v| v.as_str()) {
            drw_cfg.part_number = pn.to_string();
        }
        if let Some(rev) = args.get("revision").and_then(|v| v.as_str()) {
            drw_cfg.revision = rev.to_string();
        }
        if let Some(sz) = explicit_sheet_arg {
            match parse_sheet_size(sz) {
                Ok(parsed) => drw_cfg.sheet_size = parsed,
                Err(e) => return ToolResult::err(e, json!({ "sheet_size": sz })),
            }
        }
        if let Some(orient) = args.get("orientation").and_then(|v| v.as_str()) {
            match parse_sheet_orientation(orient) {
                Ok(parsed) => drw_cfg.orientation = parsed,
                Err(e) => return ToolResult::err(e, json!({ "orientation": orient })),
            }
        }
        if let Some(sec) = args.get("include_section_view").and_then(|v| v.as_bool()) {
            drw_cfg.include_section_view = sec;
        }
        if let Some(hid) = args.get("show_hidden_lines").and_then(|v| v.as_bool()) {
            drw_cfg.show_hidden_lines = hid;
        }
        if let Some(ht) = args.get("show_hole_table").and_then(|v| v.as_bool()) {
            drw_cfg.show_hole_table = ht;
        }
        if let Some(dv_arr) = args.get("detail_views").and_then(|v| v.as_array()) {
            match parse_detail_views(dv_arr) {
                Ok(parsed) => drw_cfg.detail_views = parsed,
                Err(e) => return ToolResult::err(e, json!({})),
            }
        }
        if let Some(av_arr) = args.get("auxiliary_views").and_then(|v| v.as_array()) {
            match parse_auxiliary_views(av_arr) {
                Ok(parsed) => drw_cfg.auxiliary_views = parsed,
                Err(e) => return ToolResult::err(e, json!({})),
            }
        }

        // Auto-select recommended ISO sheet format when neither the caller nor an existing
        // drawing configuration explicitly chose a sheet size.
        let mp = &self.last_build.mass_props;
        let bbox_mm = [
            (mp.bbox_max[0] - mp.bbox_min[0]).abs(),
            (mp.bbox_max[1] - mp.bbox_min[1]).abs(),
            (mp.bbox_max[2] - mp.bbox_min[2]).abs(),
        ];
        let auto_sheet_enabled = explicit_sheet_arg.is_none() && !had_existing_drawing;
        if auto_sheet_enabled {
            drw_cfg.sheet_size = DrawingDocument::recommended_sheet_size_for_part(bbox_mm, 0);
        }

        let mut drw_out = generate_drawing(
            &self.doc,
            solid,
            &self.last_build.mesh,
            &self.last_build.mass_props,
            self.last_build.mass_grams,
            &drw_cfg,
        );
        if auto_sheet_enabled {
            let recommended =
                DrawingDocument::recommended_sheet_size_for_part(bbox_mm, drw_out.hole_table.len());
            if recommended != drw_cfg.sheet_size {
                drw_cfg.sheet_size = recommended;
                drw_out = generate_drawing(
                    &self.doc,
                    solid,
                    &self.last_build.mesh,
                    &self.last_build.mass_props,
                    self.last_build.mass_grams,
                    &drw_cfg,
                );
            }
        }
        let model_fp = self.model_fingerprint().unwrap_or_default();
        let drawing_fp = compute_drawing_fingerprint(&drw_cfg, &model_fp);
        let approval_invalidation_reason = match drw_out.source_identity.as_ref() {
            Some(id) => drw_cfg.approval_invalidation_reason_for_identity(id),
            None => drw_cfg.approval_invalidation_reason(&model_fp),
        };
        let is_approved = approval_invalidation_reason.is_none();
        let drawing_release_status =
            Self::classify_drawing_release_status(drw_cfg.approval.is_some(), is_approved);
        let title_block_mass_display = drw_out.title_block_mass_display();
        let title_block_material_display = drw_out.title_block_material_display().to_string();
        let manual_dims_count = drw_cfg.manual_dimensions.len();
        let datum_tags_count = drw_cfg.datum_tags.len();
        let gdt_callouts_count = drw_cfg.gdt_callouts.len();
        let sheet_size_code = drw_cfg.sheet_size.format_code();
        let orientation_str = match drw_cfg.orientation {
            SheetOrientation::Landscape => "landscape",
            SheetOrientation::Portrait => "portrait",
        };
        let show_hole_table = drw_cfg.show_hole_table;
        let detail_views_count = drw_cfg.detail_views.len();
        let auxiliary_views_count = drw_cfg.auxiliary_views.len();

        let rendered_bytes: Vec<u8> = match format.as_str() {
            "svg" => render_drawing_svg(&drw_out).into_bytes(),
            "pdf" => export_drawing_pdf(&drw_out),
            "dxf" => export_drawing_dxf(&drw_out).into_bytes(),
            other => {
                return ToolResult::err(
                    format!("Unsupported drawing format '{other}' (svg|pdf|dxf)"),
                    json!({}),
                );
            }
        };
        if let Some(parent) = p.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = std::fs::create_dir_all(parent);
            }
        }
        if let Err(e) = std::fs::write(&p, &rendered_bytes) {
            return ToolResult::err(
                format!("Failed to write {}: {e}", format.to_ascii_uppercase()),
                json!({}),
            );
        }
        let bytes_written = rendered_bytes.len();
        self.last_drawing = Some(drw_cfg);

        let mut payload = json!({
            "ok": true,
            "format": format,
            "output_path": p.to_string_lossy(),
            "bytes_written": bytes_written,
            "sheet_size": sheet_size_code,
            "scale_label": drw_out.scale_label,
            "orientation": orientation_str,
            "show_hole_table": show_hole_table,
            "hole_table_count": drw_out.hole_table.len(),
            "hole_table": drw_out.hole_table,
            "detected_threads": drw_out.detected_threads,
            "authoritative_thread_count": drw_out.detected_threads.len(),
            "heuristic_thread_hints": drw_out.heuristic_thread_hints,
            "pmi_partition": drw_out.pmi_partition,
            "detail_views_count": detail_views_count,
            "auxiliary_views_count": auxiliary_views_count,
            "view_count": drw_out.views.len(),
            "auto_dimensions_count": drw_out.dimensions.len(),
            "manual_dimensions_count": manual_dims_count,
            "datum_tags_count": datum_tags_count,
            "gdt_callouts_count": gdt_callouts_count,
            "mass_verified": drw_out.mass_verified,
            "title_block_mass_display": title_block_mass_display,
            "title_block_material_display": title_block_material_display,
            "material_status": drw_out.material_status,
            "linked_source_drift_detected": drw_out.linked_source_drift_detected,
            "linked_source_drift_reason": drw_out.linked_source_drift_reason,
            "model_fingerprint_sha256": model_fp,
            "drawing_fingerprint_sha256": drawing_fp,
            "approval_valid": is_approved,
            "is_approved": is_approved,
            "is_draft_unapproved": !is_approved,
            "drawing_release_status": drawing_release_status,
            "approval_invalidation_reason": approval_invalidation_reason,
        });
        if let Some(obj) = payload.as_object_mut() {
            self.attach_document_provenance_fields_with_audit(obj, &linked_audit);
            // Preserve exact drawing-level provenance fields from DrawingOutput
            obj.insert("mass_verified".into(), json!(drw_out.mass_verified));
            obj.insert(
                "linked_source_drift_detected".into(),
                json!(drw_out.linked_source_drift_detected),
            );
            obj.insert(
                "linked_source_drift_reason".into(),
                json!(drw_out.linked_source_drift_reason),
            );
        }
        ToolResult::ok(payload)
    }

    // -------------------------------------------------------------------------
    // Tool 16: cad_measure
    // -------------------------------------------------------------------------
    fn tool_measure(&self, args: &Value) -> ToolResult {
        let mut res = self.tool_measure_inner(args);
        if !res.is_error {
            if let Some(obj) = res.payload.as_object_mut() {
                self.attach_document_provenance_fields(obj);
            }
        }
        res
    }

    fn tool_measure_inner(&self, args: &Value) -> ToolResult {
        let face_a_id = match parse_opt_strict_u32(args, "face_a") {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        let face_b_id = match parse_opt_strict_u32(args, "face_b") {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        let edge_a_id = match parse_opt_strict_u32(args, "edge_a") {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        let edge_b_id = match parse_opt_strict_u32(args, "edge_b") {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };

        let has_topo_ids = face_a_id.is_some()
            || face_b_id.is_some()
            || edge_a_id.is_some()
            || edge_b_id.is_some();

        let explicit_mode = args
            .get("mode")
            .and_then(|v| v.as_str())
            .map(|s| s.trim().to_ascii_lowercase());

        let inferred_mode: Option<&str> = if explicit_mode.is_none() && !has_topo_ids {
            if args.get("links").is_some() {
                Some("tolerance_stackup")
            } else if args.get("nominal_mm").is_some()
                || args.get("linear_class").is_some()
                || args.get("geom_class").is_some()
            {
                Some("iso2768")
            } else if args.get("datum_axis_face_id").is_some() {
                Some("gdt_runout")
            } else if args.get("rpm").is_some()
                || args.get("axis").is_some()
                || args.get("axis_origin_mm").is_some()
                || args.get("target_grade").is_some()
                || args.get("correction_radius_mm").is_some()
            {
                Some("mass_inertia_balancing")
            } else {
                None
            }
        } else {
            None
        };

        let active_metrology_mode = explicit_mode.as_deref().or(inferred_mode);

        // Solid-independent metrology modes first (ISO 2768 table lookup & 1D tolerance stack-up)
        match active_metrology_mode {
            Some("iso2768" | "iso_2768" | "general_tolerance") => {
                let lin_cls = match args.get("linear_class") {
                    None | Some(Value::Null) => Iso2768LinearClass::Medium,
                    Some(v) => match v.as_str() {
                        Some(s) => match parse_iso2768_linear_class(s) {
                            Some(c) => c,
                            None => {
                                return ToolResult::err(
                                    format!(
                                        "Unknown ISO 2768-1 linear_class '{s}' (valid: f, m, c, v)"
                                    ),
                                    json!({ "linear_class": s }),
                                );
                            }
                        },
                        None => {
                            return ToolResult::err(
                                "ISO 2768-1 'linear_class' must be a string (f, m, c, v)",
                                json!({}),
                            );
                        }
                    },
                };
                let geom_cls = match args.get("geom_class") {
                    None | Some(Value::Null) => Iso2768GeomClass::K,
                    Some(v) => match v.as_str() {
                        Some(s) => match parse_iso2768_geom_class(s) {
                            Some(c) => c,
                            None => {
                                return ToolResult::err(
                                    format!("Unknown ISO 2768-2 geom_class '{s}' (valid: H, K, L)"),
                                    json!({ "geom_class": s }),
                                );
                            }
                        },
                        None => {
                            return ToolResult::err(
                                "ISO 2768-2 'geom_class' must be a string (H, K, L)",
                                json!({}),
                            );
                        }
                    },
                };
                let nominal_mm = match args.get("nominal_mm") {
                    None | Some(Value::Null) => None,
                    Some(v) => match v.as_f64() {
                        Some(n) if n.is_finite() && n > 0.0 => Some(n),
                        _ => {
                            return ToolResult::err(
                                "ISO 2768 'nominal_mm' must be a finite positive number",
                                json!({}),
                            );
                        }
                    },
                };
                let linear_limit_mm = nominal_mm.and_then(|n| iso2768_linear_limit_mm(n, lin_cls));
                let chamfer_radius_limit_mm =
                    nominal_mm.and_then(|n| iso2768_chamfer_radius_limit_mm(n, lin_cls));
                let angular_limit_deg =
                    nominal_mm.and_then(|n| iso2768_angular_limit_deg(n, lin_cls));
                let flatness_straightness_mm =
                    nominal_mm.and_then(|n| iso2768_flatness_straightness_mm(n, geom_cls));
                let perpendicularity_mm =
                    nominal_mm.and_then(|n| iso2768_perpendicularity_mm(n, geom_cls));
                let symmetry_mm = nominal_mm.and_then(|n| iso2768_symmetry_mm(n, geom_cls));
                let runout_mm = iso2768_runout_mm(geom_cls);
                return ToolResult::ok(json!({
                    "ok": true,
                    "mode": "iso2768",
                    "designation": format!("ISO 2768-{}{}", lin_cls.code(), geom_cls.code()),
                    "nominal_mm": nominal_mm,
                    "linear_class": lin_cls.code(),
                    "geom_class": geom_cls.code(),
                    "linear_limit_mm": linear_limit_mm,
                    "chamfer_radius_limit_mm": chamfer_radius_limit_mm,
                    "angular_limit_deg": angular_limit_deg,
                    "flatness_straightness_mm": flatness_straightness_mm,
                    "perpendicularity_mm": perpendicularity_mm,
                    "symmetry_mm": symmetry_mm,
                    "runout_mm": runout_mm,
                }));
            }
            Some("tolerance_stackup" | "stackup" | "tolerance_chain") => {
                let Some(links_val) = args.get("links") else {
                    return ToolResult::err(
                        "cad_measure mode='tolerance_stackup' requires a non-empty 'links' array",
                        json!({}),
                    );
                };
                let links: Vec<ToleranceChainLink> = match serde_json::from_value(links_val.clone())
                {
                    Ok(v) => v,
                    Err(e) => {
                        return ToolResult::err(
                            format!("Invalid tolerance_stackup 'links' array: {e}"),
                            json!({}),
                        );
                    }
                };
                if links.is_empty() {
                    return ToolResult::err(
                        "cad_measure mode='tolerance_stackup' requires at least one link",
                        json!({}),
                    );
                }
                if links.len() > 256 {
                    return ToolResult::err(
                        format!(
                            "tolerance_stackup links count {} exceeds safe limit (256)",
                            links.len()
                        ),
                        json!({}),
                    );
                }
                for (i, link) in links.iter().enumerate() {
                    if !link.nominal_mm.is_finite()
                        || !link.plus_tol_mm.is_finite()
                        || !link.minus_tol_mm.is_finite()
                        || !link.process_cpk.is_finite()
                        || link.process_cpk <= 0.0
                        || link.nominal_mm.abs() > 1.0e6
                        || link.plus_tol_mm.abs() > 1.0e5
                        || link.minus_tol_mm.abs() > 1.0e5
                    {
                        return ToolResult::err(
                            format!("tolerance_stackup links[{i}] contains non-finite, out-of-range, or non-positive process_cpk"),
                            json!({}),
                        );
                    }
                }
                let target_min_mm = match args.get("target_min_mm") {
                    None | Some(Value::Null) => None,
                    Some(v) => match v.as_f64() {
                        Some(n) if n.is_finite() => Some(n),
                        _ => {
                            return ToolResult::err(
                                "'target_min_mm' must be a finite number",
                                json!({}),
                            );
                        }
                    },
                };
                let target_max_mm = match args.get("target_max_mm") {
                    None | Some(Value::Null) => None,
                    Some(v) => match v.as_f64() {
                        Some(n) if n.is_finite() => Some(n),
                        _ => {
                            return ToolResult::err(
                                "'target_max_mm' must be a finite number",
                                json!({}),
                            );
                        }
                    },
                };
                let report = compute_tolerance_stackup(&links, target_min_mm, target_max_mm);
                let mut payload = serde_json::to_value(&report).unwrap_or_default();
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(true));
                    obj.insert("mode".into(), json!("tolerance_stackup"));
                }
                return ToolResult::ok(payload);
            }
            _ => {}
        }

        let Some(ref solid) = self.last_build.solid else {
            return ToolResult::err("No valid 3D solid available for measurement", json!({}));
        };
        let mesh = &self.last_build.mesh;

        // Solid-dependent metrology modes
        match active_metrology_mode {
            Some("mesh_quality") => {
                let report = mesh.audit_mesh_quality(Some(self.last_build.mass_props.volume_mm3));
                let mut payload = serde_json::to_value(&report).unwrap_or_default();
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(true));
                    obj.insert("mode".into(), json!("mesh_quality"));
                }
                return ToolResult::ok(payload);
            }
            Some(
                "mass_inertia_balancing" | "balancing" | "inertia" | "mass_inertia" | "iso1940",
            ) => {
                let rpm = match args.get("rpm") {
                    None | Some(Value::Null) => 6_000.0,
                    Some(v) => match v.as_f64() {
                        Some(r) if r.is_finite() && r >= 0.0 => r,
                        _ => {
                            return ToolResult::err(
                                "'rpm' must be a finite non-negative number",
                                json!({}),
                            );
                        }
                    },
                };
                let axis = match args.get("axis") {
                    None | Some(Value::Null) => BalancingAxis::Y,
                    Some(v) => match v.as_str() {
                        Some(s) => match parse_balancing_axis(s) {
                            Some(a) => a,
                            None => {
                                return ToolResult::err(
                                    format!("Unknown balancing axis '{s}' (valid: X, Y, Z)"),
                                    json!({ "axis": s }),
                                );
                            }
                        },
                        None => {
                            return ToolResult::err(
                                "Balancing 'axis' must be a string (X, Y, Z)",
                                json!({}),
                            );
                        }
                    },
                };
                let axis_origin_mm =
                    parse_vec3_opt(args.get("axis_origin_mm")).unwrap_or([0.0, 0.0, 0.0]);
                let target_grade = match args.get("target_grade") {
                    None | Some(Value::Null) => Iso1940Grade::G2_5,
                    Some(v) => match v.as_str() {
                        Some(s) => match parse_iso1940_grade(s) {
                            Some(g) => g,
                            None => {
                                return ToolResult::err(
                                    format!(
                                        "Unknown ISO 1940-1 target_grade '{s}' (valid: G0_4/G0.4, G1_0/G1.0, G2_5/G2.5, G6_3/G6.3, G16, G40)"
                                    ),
                                    json!({ "target_grade": s }),
                                );
                            }
                        },
                        None => {
                            return ToolResult::err(
                                "ISO 1940-1 'target_grade' must be a string (e.g. G2_5)",
                                json!({}),
                            );
                        }
                    },
                };
                let correction_radius_mm = match args.get("correction_radius_mm") {
                    None | Some(Value::Null) => None,
                    Some(v) => match v.as_f64() {
                        Some(r) if r.is_finite() && r > 0.0 => Some(r),
                        _ => {
                            return ToolResult::err(
                                "'correction_radius_mm' must be a finite positive number",
                                json!({}),
                            );
                        }
                    },
                };
                let mp = &self.last_build.mass_props;
                let linked_audit = self.doc.audit_linked_cad_sources(Some(&self.last_build));
                if !self.doc.has_verified_material() || linked_audit.drift_detected {
                    let mut details = json!({
                        "mode": "mass_inertia_balancing",
                        "material": Value::Null,
                        "volume_mm3": mp.volume_mm3,
                        "center_of_mass_mm": mp.center_of_mass,
                    });
                    if let Some(obj) = details.as_object_mut() {
                        self.attach_document_provenance_fields_with_audit(obj, &linked_audit);
                    }
                    return ToolResult::err(
                        format!(
                            "Mass, inertia, and ISO 1940-1 balancing require a verified material (current status: {}). Explicitly assign a verified engineering material or confirm linked-source refresh first.",
                            self.doc.material_display_name()
                        ),
                        details,
                    );
                }
                let density = self.doc.material.density_g_cm3();
                let inertia_tensor = solid.inertia_tensor();
                let inertia_kg_mm2 = inertia_tensor.mass_inertia_kg_mm2(density);
                let radii_of_gyration_mm = inertia_tensor.radii_of_gyration_mm(mp.volume_mm3);
                let balancing = compute_balancing_report(
                    mp,
                    &inertia_tensor,
                    density,
                    axis,
                    axis_origin_mm,
                    rpm,
                    target_grade,
                    correction_radius_mm,
                );
                return ToolResult::ok(json!({
                    "ok": true,
                    "mode": "mass_inertia_balancing",
                    "material": format!("{:?}", self.doc.material),
                    "density_g_cm3": density,
                    "volume_mm3": mp.volume_mm3,
                    "mass_kg": balancing.mass_kg,
                    "center_of_mass_mm": mp.center_of_mass,
                    "inertia_tensor_mm5": inertia_tensor,
                    "inertia_kg_mm2": inertia_kg_mm2,
                    "radii_of_gyration_mm": radii_of_gyration_mm,
                    "balancing_iso1940": balancing,
                }));
            }
            Some("gdt_runout" | "gdt" | "runout" | "metrology" | "brep_metrology") => {
                let datum_axis_face_id = match parse_opt_strict_u32(args, "datum_axis_face_id") {
                    Ok(v) => v,
                    Err(e) => return ToolResult::err(e, json!({})),
                };
                let report = inspect_brep_metrology_adaptive_with_tnp(
                    solid,
                    mesh,
                    &self.doc.pmi_datums,
                    &self.doc.pmi_gdt,
                    datum_axis_face_id,
                    Some(&self.last_build.tnp_registry),
                );
                let mut payload = serde_json::to_value(&report).unwrap_or_default();
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(true));
                    obj.insert("mode".into(), json!("gdt_runout"));
                    obj.insert("soll_ist_summary".into(), json!(report.soll_ist_summary()));
                }
                return ToolResult::ok(payload);
            }
            Some("wall_thickness" | "wall_map" | "ligament") => {
                let min_wall_mm = args
                    .get("min_wall_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(2.0);
                let rep = hainbuch_core::wall_thickness::analyze_wall_thickness_with_brep(
                    solid,
                    mesh,
                    min_wall_mm,
                );
                return ToolResult::ok(json!({
                    "ok": true,
                    "mode": "wall_thickness",
                    "status": format!("{:?}", rep.status),
                    "passed": rep.passed,
                    "brep_verified": rep.brep_verified,
                    "min_allowed_mm": rep.min_allowed_mm,
                    "min_thickness_mm": rep.min_thickness_mm,
                    "uncertainty_mm": rep.uncertainty_mm,
                    "p05_thickness_mm": rep.p05_thickness_mm,
                    "mean_thickness_mm": rep.mean_thickness_mm,
                    "max_thickness_mm": rep.max_thickness_mm,
                    "thin_area_mm2": rep.thin_area_mm2,
                    "total_measured_area_mm2": rep.total_measured_area_mm2,
                    "thin_area_pct": rep.thin_area_pct,
                    "total_triangles": rep.total_triangles,
                    "sampled_triangles": rep.sampled_triangles,
                    "measured_triangles": rep.measured_triangles,
                    "sampling_coverage_pct": rep.sampling_coverage_pct,
                    "measurement_coverage_pct": rep.measurement_coverage_pct,
                    "area_coverage_pct": rep.area_coverage_pct,
                    "unmeasured_vertex_count": rep.unmeasured_vertex_count,
                    "thin_region_count": rep.thin_region_count,
                    "vertex_count": rep.vertex_thickness_mm.len(),
                    "hotspots": rep.hotspots,
                    "warnings": rep.warnings,
                    "summary_de": rep.summary_de,
                }));
            }
            Some("cmm_compare" | "cmm" | "point_cloud") => {
                let pts: Vec<[f64; 3]> = if let Some(csv) =
                    args.get("points_csv").and_then(|v| v.as_str())
                {
                    match hainbuch_core::metrology::parse_cmm_xyz_csv(csv) {
                        Ok(p) => p,
                        Err(e) => return ToolResult::err(e, json!({ "mode": "cmm_compare" })),
                    }
                } else if let Some(arr) = args.get("points_xyz").and_then(|v| v.as_array()) {
                    let mut out = Vec::with_capacity(arr.len());
                    for item in arr {
                        let Some(p) = parse_vec3_opt(Some(item)) else {
                            return ToolResult::err(
                                "cad_measure mode='cmm_compare': each entry in 'points_xyz' must be [x, y, z]",
                                json!({}),
                            );
                        };
                        out.push(p);
                    }
                    out
                } else {
                    return ToolResult::err(
                        "cad_measure mode='cmm_compare' requires 'points_xyz' or 'points_csv'",
                        json!({}),
                    );
                };
                let profile_tol_mm = args
                    .get("profile_tolerance_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(0.05);
                let align_best_fit = args
                    .get("align_best_fit")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(true);
                let max_icp_iters = args
                    .get("max_icp_iters")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(25) as usize;
                let probe_uncertainty_um = args
                    .get("probe_uncertainty_um")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(2.0);
                let uncertainty_cfg = match args.get("uncertainty_config") {
                    Some(uc_val) if !uc_val.is_null() => {
                        match serde_json::from_value::<hainbuch_core::metrology::CmmUncertaintyConfig>(
                            uc_val.clone(),
                        ) {
                            Ok(mut uc) => {
                                if uc_val.get("probe_uncertainty_um").is_none()
                                    && args.get("probe_uncertainty_um").is_some()
                                {
                                    uc.probe_uncertainty_um = probe_uncertainty_um;
                                }
                                uc
                            }
                            Err(e) => {
                                return ToolResult::err(
                                    format!("Invalid 'uncertainty_config': {e}"),
                                    json!({}),
                                );
                            }
                        }
                    }
                    _ => hainbuch_core::metrology::CmmUncertaintyConfig {
                        probe_uncertainty_um,
                        ..Default::default()
                    },
                };
                let alignment_mode = match args.get("datum_frame") {
                    Some(df_val) if !df_val.is_null() => {
                        match serde_json::from_value::<hainbuch_core::metrology::CmmDatumFrame>(
                            df_val.clone(),
                        ) {
                            Ok(df) => {
                                hainbuch_core::metrology::CmmAlignmentMode::DatumPlaneAndAxis(df)
                            }
                            Err(e) => {
                                return ToolResult::err(
                                    format!("Invalid 'datum_frame': {e}"),
                                    json!({}),
                                );
                            }
                        }
                    }
                    _ if align_best_fit => hainbuch_core::metrology::CmmAlignmentMode::BestFitIcp,
                    _ => hainbuch_core::metrology::CmmAlignmentMode::FixedNominal,
                };
                let rep = if let Some(ref solid) = self.last_build.solid {
                    hainbuch_core::metrology::inspect_cmm_point_cloud_on_brep_with_budget(
                        solid,
                        mesh,
                        &pts,
                        profile_tol_mm,
                        &alignment_mode,
                        max_icp_iters,
                        uncertainty_cfg,
                    )
                } else {
                    hainbuch_core::metrology::inspect_cmm_point_cloud_with_options(
                        mesh,
                        &pts,
                        profile_tol_mm,
                        &alignment_mode,
                        max_icp_iters,
                        uncertainty_cfg.probe_uncertainty_um,
                    )
                };
                let mut payload = serde_json::to_value(&rep).unwrap_or_default();
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(true));
                    obj.insert("mode".into(), json!("cmm_compare"));
                }
                return ToolResult::ok(payload);
            }
            Some("monte_carlo_3d" | "tolerance_3d") => {
                let mut mc_cfg = hainbuch_core::metrology::MonteCarlo3DConfig::default();
                if let Some(src_val) = args.get("sources") {
                    match serde_json::from_value(src_val.clone()) {
                        Ok(s) => mc_cfg.sources = s,
                        Err(e) => {
                            return ToolResult::err(
                                format!("Invalid monte_carlo_3d 'sources': {e}"),
                                json!({}),
                            );
                        }
                    }
                }
                if let Some(v) = args.get("eval_overhang_mm").and_then(|v| v.as_f64()) {
                    mc_cfg.eval_overhang_mm = v;
                }
                if let Some(v) = args.get("target_max_tir_um").and_then(|v| v.as_f64()) {
                    mc_cfg.target_max_tir_um = v;
                }
                if let Some(v) = args.get("min_required_cpk").and_then(|v| v.as_f64()) {
                    mc_cfg.min_required_cpk = v;
                }
                if let Some(v) = args.get("sample_count").and_then(|v| v.as_u64()) {
                    mc_cfg.sample_count = v as usize;
                }
                if let Some(v) = args.get("seed").and_then(|v| v.as_u64()) {
                    mc_cfg.seed = v;
                }
                let rep = hainbuch_core::metrology::run_3d_tolerance_monte_carlo(&mc_cfg);
                let mut payload = serde_json::to_value(&rep).unwrap_or_default();
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(true));
                    obj.insert("mode".into(), json!("monte_carlo_3d"));
                }
                return ToolResult::ok(payload);
            }
            Some("iso965_thread" | "thread_tolerance") => {
                let desig = args
                    .get("designation")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .trim();
                if desig.is_empty() {
                    return ToolResult::err(
                        "cad_measure mode 'iso965_thread' requires 'designation' (e.g. 'M12x1.5-6g' or 'M10-6H')",
                        json!({}),
                    );
                }
                if let Some(mating) = args
                    .get("mating_internal")
                    .and_then(|v| v.as_str())
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                {
                    return match hainbuch_core::threads::check_iso965_thread_fit(desig, mating) {
                        Ok(rep) => {
                            let mut payload = serde_json::to_value(&rep).unwrap_or_default();
                            if let Some(obj) = payload.as_object_mut() {
                                obj.insert("ok".into(), json!(true));
                                obj.insert("mode".into(), json!("iso965_thread"));
                            }
                            ToolResult::ok(payload)
                        }
                        Err(e) => ToolResult::err(e, json!({})),
                    };
                }
                return match hainbuch_core::threads::parse_iso965_thread_limits(desig) {
                    Ok(lim) => {
                        let mut payload = serde_json::to_value(&lim).unwrap_or_default();
                        if let Some(obj) = payload.as_object_mut() {
                            obj.insert("ok".into(), json!(true));
                            obj.insert("mode".into(), json!("iso965_thread"));
                        }
                        ToolResult::ok(payload)
                    }
                    Err(e) => ToolResult::err(e, json!({})),
                };
            }
            Some(
                "face_to_face" | "edge_to_edge" | "face_to_edge" | "single_face" | "single_edge",
            )
            | None => {}
            Some(other) => {
                return ToolResult::err(
                    format!("Unknown cad_measure mode '{other}'"),
                    json!({
                        "valid": [
                            "face_to_face",
                            "edge_to_edge",
                            "face_to_edge",
                            "single_face",
                            "single_edge",
                            "mass_inertia_balancing",
                            "mesh_quality",
                            "gdt_runout",
                            "iso2768",
                            "tolerance_stackup",
                            "wall_thickness",
                            "cmm_compare",
                            "monte_carlo_3d",
                            "iso965_thread"
                        ]
                    }),
                );
            }
        }

        let f64_vec3 = |v: [f32; 3]| [v[0] as f64, v[1] as f64, v[2] as f64];
        let v3_sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
        let v3_dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let v3_cross = |a: [f64; 3], b: [f64; 3]| {
            [
                a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0],
            ]
        };
        let v3_len = |a: [f64; 3]| (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        let v3_norm = |a: [f64; 3]| -> [f64; 3] {
            let l = v3_len(a);
            if l > 1e-12 {
                [a[0] / l, a[1] / l, a[2] / l]
            } else {
                [0.0, 0.0, 0.0]
            }
        };
        let bbox_mid = |bmin: [f32; 3], bmax: [f32; 3]| {
            [
                0.5 * (bmin[0] + bmax[0]) as f64,
                0.5 * (bmin[1] + bmax[1]) as f64,
                0.5 * (bmin[2] + bmax[2]) as f64,
            ]
        };

        // Strict validation when caller specifies an explicit geometry mode
        match explicit_mode.as_deref() {
            Some("face_to_face") if face_a_id.is_none() || face_b_id.is_none() => {
                return ToolResult::err(
                    "cad_measure mode='face_to_face' requires both 'face_a' and 'face_b'",
                    json!({}),
                );
            }
            Some("edge_to_edge") if edge_a_id.is_none() || edge_b_id.is_none() => {
                return ToolResult::err(
                    "cad_measure mode='edge_to_edge' requires both 'edge_a' and 'edge_b'",
                    json!({}),
                );
            }
            Some("face_to_edge")
                if face_a_id.or(face_b_id).is_none() || edge_a_id.or(edge_b_id).is_none() =>
            {
                return ToolResult::err(
                    "cad_measure mode='face_to_edge' requires one face (face_a/face_b) and one edge (edge_a/edge_b)",
                    json!({}),
                );
            }
            Some("single_face") if face_a_id.or(face_b_id).is_none() => {
                return ToolResult::err(
                    "cad_measure mode='single_face' requires 'face_a' or 'face_b'",
                    json!({}),
                );
            }
            Some("single_edge") if edge_a_id.or(edge_b_id).is_none() => {
                return ToolResult::err(
                    "cad_measure mode='single_edge' requires 'edge_a' or 'edge_b'",
                    json!({}),
                );
            }
            _ => {}
        }

        // Case 1: Face-to-Face
        let allow_f2f = explicit_mode.as_deref().is_none_or(|m| m == "face_to_face");
        if allow_f2f {
            if let (Some(fa_id), Some(fb_id)) = (face_a_id, face_b_id) {
                let Some(fa) = mesh.faces.iter().find(|f| f.id == fa_id) else {
                    return ToolResult::err(format!("face_a #{fa_id} not found"), json!({}));
                };
                let Some(fb) = mesh.faces.iter().find(|f| f.id == fb_id) else {
                    return ToolResult::err(format!("face_b #{fb_id} not found"), json!({}));
                };
                let pa = fa.centroid_world_f64();
                let pb = fb.centroid_world_f64();
                let delta = v3_sub(pb, pa);
                let centroid_dist = v3_len(delta);
                let na = v3_norm(f64_vec3(fa.normal));
                let nb = v3_norm(f64_vec3(fb.normal));

                let mut planar_angle_deg: Option<f64> = None;
                let mut parallel_plane_dist: Option<f64> = None;
                let mut are_parallel: Option<bool> = None;
                let mut are_perpendicular: Option<bool> = None;
                if fa.is_planar && fb.is_planar {
                    let d = v3_dot(na, nb).clamp(-1.0, 1.0);
                    planar_angle_deg = Some(d.acos().to_degrees());
                    let par = d.abs() > 0.9995;
                    are_parallel = Some(par);
                    are_perpendicular = Some(d.abs() < 0.005);
                    if par {
                        parallel_plane_dist = Some(v3_dot(delta, na).abs());
                    }
                }

                let mut axis_angle_deg: Option<f64> = None;
                let mut axis_separation_mm: Option<f64> = None;
                let mut are_coaxial: Option<bool> = None;
                if fa.is_cylindrical && fb.is_cylindrical {
                    let fa_orig = f64_vec3(fa.axis_origin);
                    let ca = if fa_orig.iter().all(|v| v.is_finite()) {
                        fa_orig
                    } else {
                        bbox_mid(fa.bbox_min, fa.bbox_max)
                    };
                    let fb_orig = f64_vec3(fb.axis_origin);
                    let cb = if fb_orig.iter().all(|v| v.is_finite()) {
                        fb_orig
                    } else {
                        bbox_mid(fb.bbox_min, fb.bbox_max)
                    };
                    let dc = v3_sub(cb, ca);
                    let dot_ax = v3_dot(na, nb).abs().clamp(0.0, 1.0);
                    axis_angle_deg = Some(dot_ax.acos().to_degrees());
                    let cross = v3_cross(na, nb);
                    let cross_len = v3_len(cross);
                    let sep = if cross_len < 1e-4 {
                        // Parallel axes: perpendicular distance between the two lines
                        let along = v3_dot(dc, na);
                        let perp = [
                            dc[0] - along * na[0],
                            dc[1] - along * na[1],
                            dc[2] - along * na[2],
                        ];
                        v3_len(perp)
                    } else {
                        // Skew axes: exact shortest distance between two 3D lines
                        v3_dot(dc, cross).abs() / cross_len
                    };
                    axis_separation_mm = Some(sep);
                    are_coaxial = Some(cross_len < 1e-4 && sep < 1e-2);
                } else if (fa.is_planar && fb.is_cylindrical) || (fa.is_cylindrical && fb.is_planar)
                {
                    let dot_ax = v3_dot(na, nb).abs().clamp(0.0, 1.0);
                    axis_angle_deg = Some(dot_ax.acos().to_degrees());
                }

                let brep_dist = self
                    .last_build
                    .solid
                    .as_ref()
                    .and_then(|s| s.measure_faces_distance(fa.id, fb.id));

                return ToolResult::ok(json!({
                    "ok": true,
                    "mode": "face_to_face",
                    "face_a": {
                        "id": fa.id,
                        "surface_type": format!("{:?}", fa.surface_type),
                        "is_planar": fa.is_planar,
                        "is_cylindrical": fa.is_cylindrical,
                        "is_internal": fa.is_internal,
                        "area_mm2": fa.area_mm2,
                        "radius_mm": if fa.is_cylindrical { Some(fa.radius_mm) } else { None },
                        "diameter_mm": if fa.is_cylindrical { Some(fa.radius_mm * 2.0) } else { None },
                        "centroid_mm": pa,
                        "normal": na,
                    },
                    "face_b": {
                        "id": fb.id,
                        "surface_type": format!("{:?}", fb.surface_type),
                        "is_planar": fb.is_planar,
                        "is_cylindrical": fb.is_cylindrical,
                        "is_internal": fb.is_internal,
                        "area_mm2": fb.area_mm2,
                        "radius_mm": if fb.is_cylindrical { Some(fb.radius_mm) } else { None },
                        "diameter_mm": if fb.is_cylindrical { Some(fb.radius_mm * 2.0) } else { None },
                        "centroid_mm": pb,
                        "normal": nb,
                    },
                    "delta_mm": delta,
                    "centroid_distance_mm": centroid_dist,
                    "min_brep_distance_mm": brep_dist.as_ref().map(|d| d.min_distance_mm),
                    "closest_point_a_mm": brep_dist.as_ref().map(|d| d.p1),
                    "closest_point_b_mm": brep_dist.as_ref().map(|d| d.p2),
                    "planar_normal_angle_deg": planar_angle_deg,
                    "are_parallel": are_parallel,
                    "are_perpendicular": are_perpendicular,
                    "parallel_plane_distance_mm": parallel_plane_dist,
                    "axis_angle_deg": axis_angle_deg,
                    "axis_separation_mm": axis_separation_mm,
                    "are_coaxial": are_coaxial,
                }));
            }
        }

        // Case 2: Edge-to-Edge
        let allow_e2e = explicit_mode.as_deref().is_none_or(|m| m == "edge_to_edge");
        if allow_e2e {
            if let (Some(ea_id), Some(eb_id)) = (edge_a_id, edge_b_id) {
                let Some(ea) = mesh.edges.iter().find(|e| e.id == ea_id) else {
                    return ToolResult::err(format!("edge_a #{ea_id} not found"), json!({}));
                };
                let Some(eb) = mesh.edges.iter().find(|e| e.id == eb_id) else {
                    return ToolResult::err(format!("edge_b #{eb_id} not found"), json!({}));
                };
                let pa = f64_vec3(ea.midpoint);
                let pb = f64_vec3(eb.midpoint);
                let delta = v3_sub(pb, pa);
                let dist = v3_len(delta);
                let ta = v3_norm(f64_vec3(ea.tangent));
                let tb = v3_norm(f64_vec3(eb.tangent));
                let tangent_angle_deg = if v3_len(ta) > 0.5 && v3_len(tb) > 0.5 {
                    Some(v3_dot(ta, tb).clamp(-1.0, 1.0).acos().to_degrees())
                } else {
                    None
                };
                let center_sep = if ea.is_circular && eb.is_circular {
                    let ca = bbox_mid(ea.bbox_min, ea.bbox_max);
                    let cb = bbox_mid(eb.bbox_min, eb.bbox_max);
                    Some(v3_len(v3_sub(cb, ca)))
                } else {
                    None
                };

                return ToolResult::ok(json!({
                    "ok": true,
                    "mode": "edge_to_edge",
                    "edge_a": {
                        "id": ea.id,
                        "curve_type": format!("{:?}", ea.curve_type),
                        "is_circular": ea.is_circular,
                        "length_mm": ea.length_mm,
                        "radius_mm": if ea.is_circular { Some(ea.radius_mm) } else { None },
                        "diameter_mm": if ea.is_circular { Some(ea.radius_mm * 2.0) } else { None },
                        "midpoint_mm": pa,
                        "tangent": ta,
                    },
                    "edge_b": {
                        "id": eb.id,
                        "curve_type": format!("{:?}", eb.curve_type),
                        "is_circular": eb.is_circular,
                        "length_mm": eb.length_mm,
                        "radius_mm": if eb.is_circular { Some(eb.radius_mm) } else { None },
                        "diameter_mm": if eb.is_circular { Some(eb.radius_mm * 2.0) } else { None },
                        "midpoint_mm": pb,
                        "tangent": tb,
                    },
                    "delta_mm": delta,
                    "centroid_distance_mm": dist,
                    "tangent_angle_deg": tangent_angle_deg,
                    "axis_separation_mm": center_sep,
                }));
            }
        }

        // Case 3: Mixed Face-to-Edge
        let allow_f2e = explicit_mode.as_deref().is_none_or(|m| m == "face_to_edge");
        if allow_f2e {
            if let (Some(f_id), Some(e_id)) = (face_a_id.or(face_b_id), edge_a_id.or(edge_b_id)) {
                let Some(f) = mesh.faces.iter().find(|x| x.id == f_id) else {
                    return ToolResult::err(format!("Face #{f_id} not found"), json!({}));
                };
                let Some(e) = mesh.edges.iter().find(|x| x.id == e_id) else {
                    return ToolResult::err(format!("Edge #{e_id} not found"), json!({}));
                };
                let pf = f64_vec3(f.centroid);
                let pe = f64_vec3(e.midpoint);
                let delta = v3_sub(pe, pf);
                let nf = v3_norm(f64_vec3(f.normal));
                let plane_dist = if f.is_planar {
                    Some(v3_dot(delta, nf).abs())
                } else {
                    None
                };
                return ToolResult::ok(json!({
                    "ok": true,
                    "mode": "face_to_edge",
                    "face_id": f.id,
                    "edge_id": e.id,
                    "delta_mm": delta,
                    "centroid_distance_mm": v3_len(delta),
                    "parallel_plane_distance_mm": plane_dist,
                    "face_radius_mm": if f.is_cylindrical { Some(f.radius_mm) } else { None },
                    "edge_radius_mm": if e.is_circular { Some(e.radius_mm) } else { None },
                }));
            }
        }

        // Case 4: Single Face or Single Edge inspection
        let allow_sf = explicit_mode.as_deref().is_none_or(|m| m == "single_face");
        if allow_sf {
            if let Some(f_id) = face_a_id.or(face_b_id) {
                let Some(f) = mesh.faces.iter().find(|x| x.id == f_id) else {
                    return ToolResult::err(format!("Face #{f_id} not found"), json!({}));
                };
                return ToolResult::ok(json!({
                    "ok": true,
                    "mode": "single_face",
                    "face_id": f.id,
                    "surface_type": format!("{:?}", f.surface_type),
                    "is_planar": f.is_planar,
                    "is_cylindrical": f.is_cylindrical,
                    "area_mm2": f.area_mm2,
                    "radius_mm": if f.is_cylindrical { Some(f.radius_mm) } else { None },
                    "diameter_mm": if f.is_cylindrical { Some(f.radius_mm * 2.0) } else { None },
                    "centroid_mm": f64_vec3(f.centroid),
                    "normal": v3_norm(f64_vec3(f.normal)),
                }));
            }
        }
        let allow_se = explicit_mode.as_deref().is_none_or(|m| m == "single_edge");
        if allow_se {
            if let Some(e_id) = edge_a_id.or(edge_b_id) {
                let Some(e) = mesh.edges.iter().find(|x| x.id == e_id) else {
                    return ToolResult::err(format!("Edge #{e_id} not found"), json!({}));
                };
                return ToolResult::ok(json!({
                    "ok": true,
                    "mode": "single_edge",
                    "edge_id": e.id,
                    "curve_type": format!("{:?}", e.curve_type),
                    "is_circular": e.is_circular,
                    "length_mm": e.length_mm,
                    "radius_mm": if e.is_circular { Some(e.radius_mm) } else { None },
                    "diameter_mm": if e.is_circular { Some(e.radius_mm * 2.0) } else { None },
                    "midpoint_mm": f64_vec3(e.midpoint),
                    "tangent": v3_norm(f64_vec3(e.tangent)),
                }));
            }
        }

        ToolResult::err(
            "cad_measure requires face_a/face_b or edge_a/edge_b",
            json!({}),
        )
    }

    // -------------------------------------------------------------------------
    // Tool 17: cad_dfm_check
    // -------------------------------------------------------------------------
    fn tool_dfm_check(&self, args: &Value) -> ToolResult {
        const DFM_ALLOWED_KEYS: &[&str] = &[
            "stock_allowance_mm",
            "min_wall_mm",
            "min_fillet_mm",
            "max_hole_aspect_ratio",
        ];
        let obj = match validate_allowed_tool_keys(args, "cad_dfm_check", DFM_ALLOWED_KEYS) {
            Ok(o) => o,
            Err(e) => return e,
        };
        if self.last_build.solid.is_none() {
            return ToolResult::err("No valid 3D solid available for DFM check", json!({}));
        }
        let mp = &self.last_build.mass_props;
        let mesh = &self.last_build.mesh;
        let stock_allow =
            match parse_opt_strict_f64_range(obj, "stock_allowance_mm", 0.0, 25.0, true) {
                Ok(v) => v.unwrap_or(2.0),
                Err(e) => return e,
            };
        let min_wall_mm = match parse_opt_strict_f64_range(obj, "min_wall_mm", 0.0, 1_000.0, false)
        {
            Ok(v) => v.unwrap_or(1.5),
            Err(e) => return e,
        };
        let min_fillet_mm =
            match parse_opt_strict_f64_range(obj, "min_fillet_mm", 0.0, 500.0, false) {
                Ok(v) => v.unwrap_or(0.5),
                Err(e) => return e,
            };
        let max_hole_aspect =
            match parse_opt_strict_f64_range(obj, "max_hole_aspect_ratio", 1.0, 100.0, true) {
                Ok(v) => v.unwrap_or(6.0),
                Err(e) => return e,
            };

        let dx = (mp.bbox_max[0] - mp.bbox_min[0]).max(0.0);
        let dy = (mp.bbox_max[1] - mp.bbox_min[1]).max(0.0);
        let dz = (mp.bbox_max[2] - mp.bbox_min[2]).max(0.0);
        let stock_dx = dx + 2.0 * stock_allow;
        let stock_dy = dy + stock_allow;
        let stock_dz = dz + 2.0 * stock_allow;

        let part_vol = mp.volume_mm3.max(1e-6);
        let bbox_vol = (dx * dy * dz).max(1e-6);
        let stock_vol = (stock_dx * stock_dy * stock_dz).max(1e-6);
        let buy_to_fly_bbox = bbox_vol / part_vol;
        let buy_to_fly_stock = stock_vol / part_vol;
        let removal_pct = ((1.0 - (part_vol / stock_vol)).clamp(0.0, 1.0)) * 100.0;
        let stock_mass_g = if self.doc.has_verified_material() {
            Some(stock_vol * 1e-3 * self.doc.material.density_g_cm3())
        } else {
            None
        };

        // Deduplicate coaxial cylindrical surfaces using exact OCCT B-Rep parametric UV spans
        // and circular-edge topology (FIX-11) to distinguish true bores (closed circular edge or
        // >= 190° coaxial wrap) from concave corner fillets (90°) and half-round slot ends (180°).
        struct CylCluster {
            face_ids: Vec<u32>,
            center: [f64; 3],
            axis_origin: [f64; 3],
            axis: [f64; 3],
            radius_mm: f64,
            min_s: f64,
            max_s: f64,
            total_area_mm2: f64,
            face_slices: Vec<(f64, f64, f64)>, // (s_min, s_max, u_span_rad) per face
            brep_u_span_rad: f64,
            brep_v_span_mm: f64,
            has_closed_circular_edge: bool,
            is_internal: bool,
            depth_mm: f64,
            sweep_deg: f64,
            is_likely_bore: bool,
        }
        let mut cyls: Vec<CylCluster> = Vec::new();
        let mut small_surface_radii: Vec<(u32, f64, String)> = Vec::new();

        for f in &mesh.faces {
            if matches!(f.surface_type, SurfaceKind::Cylinder | SurfaceKind::Torus)
                && f.radius_mm > 1e-4
                && f.radius_mm < min_fillet_mm
            {
                small_surface_radii.push((f.id, f.radius_mm, format!("{:?}", f.surface_type)));
            }
            if !f.is_cylindrical || !f.radius_mm.is_finite() || f.radius_mm <= 1e-4 {
                continue;
            }
            let cx = 0.5 * (f.bbox_min[0] + f.bbox_max[0]) as f64;
            let cy = 0.5 * (f.bbox_min[1] + f.bbox_max[1]) as f64;
            let cz = 0.5 * (f.bbox_min[2] + f.bbox_max[2]) as f64;
            let ax = [f.normal[0] as f64, f.normal[1] as f64, f.normal[2] as f64];
            let ax_len = (ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2])
                .sqrt()
                .max(1e-9);
            let mut axis = [ax[0] / ax_len, ax[1] / ax_len, ax[2] / ax_len];
            // Canonicalize axis sign so coaxial opposite-sign faces project consistently.
            if axis[0] < -1e-6
                || (axis[0].abs() <= 1e-6 && axis[1] < -1e-6)
                || (axis[0].abs() <= 1e-6 && axis[1].abs() <= 1e-6 && axis[2] < 0.0)
            {
                axis = [-axis[0], -axis[1], -axis[2]];
            }
            let ao = [
                f.axis_origin[0] as f64,
                f.axis_origin[1] as f64,
                f.axis_origin[2] as f64,
            ];
            let axis_origin = if ao.iter().all(|v| v.is_finite()) {
                ao
            } else {
                [cx, cy, cz]
            };
            let mut s_min = f64::INFINITY;
            let mut s_max = f64::NEG_INFINITY;
            for ix in 0..2 {
                let x = if ix == 0 {
                    f.bbox_min[0]
                } else {
                    f.bbox_max[0]
                } as f64;
                for iy in 0..2 {
                    let y = if iy == 0 {
                        f.bbox_min[1]
                    } else {
                        f.bbox_max[1]
                    } as f64;
                    for iz in 0..2 {
                        let z = if iz == 0 {
                            f.bbox_min[2]
                        } else {
                            f.bbox_max[2]
                        } as f64;
                        let s = x * axis[0] + y * axis[1] + z * axis[2];
                        s_min = s_min.min(s);
                        s_max = s_max.max(s);
                    }
                }
            }
            let face_area = if f.area_mm2.is_finite() && f.area_mm2 > 0.0 {
                f.area_mm2
            } else {
                0.0
            };

            let face_u_span = if f.cyl_u_span_rad.is_finite() && f.cyl_u_span_rad > 0.0 {
                f.cyl_u_span_rad.min(2.0 * std::f64::consts::PI)
            } else {
                0.0
            };
            let face_v_span = if f.cyl_v_span_mm.is_finite() && f.cyl_v_span_mm > 0.0 {
                f.cyl_v_span_mm
            } else {
                0.0
            };

            if let Some(ex) = cyls.iter_mut().find(|c| {
                if c.is_internal != f.is_internal || (c.radius_mm - f.radius_mm).abs() >= 0.25 {
                    return false;
                }
                let dot = (c.axis[0] * axis[0] + c.axis[1] * axis[1] + c.axis[2] * axis[2]).abs();
                if dot <= 0.96 {
                    return false;
                }
                let dv = [
                    axis_origin[0] - c.axis_origin[0],
                    axis_origin[1] - c.axis_origin[1],
                    axis_origin[2] - c.axis_origin[2],
                ];
                let along = dv[0] * c.axis[0] + dv[1] * c.axis[1] + dv[2] * c.axis[2];
                let perp_sq = (dv[0] - along * c.axis[0]).powi(2)
                    + (dv[1] - along * c.axis[1]).powi(2)
                    + (dv[2] - along * c.axis[2]).powi(2);
                let axial_overlap = s_min <= c.max_s + 1.5 && s_max >= c.min_s - 1.5;
                perp_sq.sqrt() < 0.75 && axial_overlap
            }) {
                ex.face_ids.push(f.id);
                ex.min_s = ex.min_s.min(s_min);
                ex.max_s = ex.max_s.max(s_max);
                ex.total_area_mm2 += face_area;
                ex.face_slices.push((s_min, s_max, face_u_span));
                ex.brep_v_span_mm = ex.brep_v_span_mm.max(face_v_span);
                ex.has_closed_circular_edge |= f.has_closed_circular_edge;
            } else {
                cyls.push(CylCluster {
                    face_ids: vec![f.id],
                    center: [cx, cy, cz],
                    axis_origin,
                    axis,
                    radius_mm: f.radius_mm,
                    min_s: s_min,
                    max_s: s_max,
                    total_area_mm2: face_area,
                    face_slices: vec![(s_min, s_max, face_u_span)],
                    brep_u_span_rad: face_u_span,
                    brep_v_span_mm: face_v_span,
                    has_closed_circular_edge: f.has_closed_circular_edge,
                    is_internal: f.is_internal,
                    depth_mm: if face_v_span > 1e-4 {
                        face_v_span
                    } else {
                        (s_max - s_min).max(0.1)
                    },
                    sweep_deg: 0.0,
                    is_likely_bore: false,
                });
            }
        }
        for c in &mut cyls {
            // Compute peak angular wrap at any axial cross-section: sums seam-halves that overlap
            // at the same axial station (`180° + 180° = 360°`), while NEVER inflating an axially
            // segmented 90° corner fillet (`90° + 90° + 90°` along different Z slices stays `90°`).
            let mut max_slice_u_rad = 0.0_f64;
            for &(a_lo, a_hi, _) in &c.face_slices {
                let s_mid = 0.5 * (a_lo + a_hi);
                let mut sum_at_mid = 0.0_f64;
                for &(b_lo, b_hi, b_u) in &c.face_slices {
                    if s_mid >= b_lo - 0.05 && s_mid <= b_hi + 0.05 {
                        sum_at_mid += b_u;
                    }
                }
                max_slice_u_rad = max_slice_u_rad.max(sum_at_mid);
            }
            c.brep_u_span_rad = max_slice_u_rad.min(2.0 * std::f64::consts::PI);

            let bbox_depth = (c.max_s - c.min_s).max(0.1);
            // Prefer exact OCCT B-Rep V-span on single-face cylinders (avoids tilted-AABB inflation),
            // and projected span for axially chained multi-face bores.
            c.depth_mm = if c.face_ids.len() == 1 && c.brep_v_span_mm > 1e-4 {
                c.brep_v_span_mm.max(0.1)
            } else if c.brep_v_span_mm > 1e-4 {
                c.brep_v_span_mm.max(bbox_depth)
            } else {
                bbox_depth
            };
            c.sweep_deg = if c.brep_u_span_rad > 1e-4 {
                c.brep_u_span_rad
                    .clamp(0.0, 2.0 * std::f64::consts::PI)
                    .to_degrees()
            } else {
                let denom = (c.radius_mm * c.depth_mm).max(1e-9);
                (c.total_area_mm2 / denom)
                    .clamp(0.0, 2.0 * std::f64::consts::PI)
                    .to_degrees()
            };
            // Exact topological criterion:
            // - Internal cylinder with a closed 360° circular boundary edge is ALWAYS a true bore
            //   (even micro-bores with `r < min_fillet_mm` so SMALL_BORE_DIAMETER fires honestly!).
            // - Otherwise require `radius >= min_fillet_mm && sweep_deg >= 190°` to exclude 90° fillets & 180° slot ends.
            c.is_likely_bore = c.is_internal
                && (c.has_closed_circular_edge
                    || (c.radius_mm >= min_fillet_mm && c.sweep_deg >= 190.0));
        }

        let mut risk_flags: Vec<Value> = Vec::new();
        let mut recommendations: Vec<String> = Vec::new();
        let mut score: i32 = 100;

        // 1. Multiple solids / rebuild errors
        if mp.num_solids > 1 {
            score -= 20;
            risk_flags.push(json!({
                "severity": "high",
                "category": "topology",
                "code": "MULTIPLE_SOLIDS",
                "message": format!("Part contains {} disjoint solid bodies", mp.num_solids),
                "value": mp.num_solids,
            }));
            recommendations.push(
                "Unite disjoint solid bodies into a single watertight solid or model them as separate assembly components."
                    .into(),
            );
        }
        if self.last_build.has_errors() {
            score -= 25;
            risk_flags.push(json!({
                "severity": "high",
                "category": "rebuild",
                "code": "REBUILD_ERRORS",
                "message": "Active feature tree has unresolved CAD rebuild errors",
            }));
            recommendations.push(
                "Resolve all feature-tree diagnostics before releasing to CAM/manufacturing."
                    .into(),
            );
        }

        // 2. Buy-to-fly material utilization check
        if buy_to_fly_stock > 5.0 {
            score -= 15;
            risk_flags.push(json!({
                "severity": "medium",
                "category": "material_efficiency",
                "code": "HIGH_BUY_TO_FLY",
                "message": format!(
                    "High buy-to-fly ratio ({buy_to_fly_stock:.2}:1, {removal_pct:.1}% chip removal)"
                ),
                "value": buy_to_fly_stock,
            }));
            recommendations.push(format!(
                "Consider near-net-shape stock, casting/forging, or splitting into welded/bolted sub-parts (stock buy-to-fly = {buy_to_fly_stock:.2}:1)."
            ));
        } else if buy_to_fly_stock > 3.0 {
            score -= 6;
            risk_flags.push(json!({
                "severity": "low",
                "category": "material_efficiency",
                "code": "MODERATE_BUY_TO_FLY",
                "message": format!(
                    "Moderate buy-to-fly ratio ({buy_to_fly_stock:.2}:1, {removal_pct:.1}% chip removal)"
                ),
                "value": buy_to_fly_stock,
            }));
        }

        // 3. Thin part / Shell / Rib feature thickness checks
        let min_bbox_dim = dx.min(dy).min(dz);
        if min_bbox_dim < min_wall_mm {
            score -= 15;
            risk_flags.push(json!({
                "severity": "high",
                "category": "thin_feature",
                "code": "THIN_OVERALL_SECTION",
                "message": format!(
                    "Minimum part bounding dimension ({min_bbox_dim:.2} mm) is below {min_wall_mm:.2} mm minimum wall threshold"
                ),
                "value": min_bbox_dim,
            }));
            recommendations.push(format!(
                "Increase overall section thickness above {min_wall_mm:.2} mm to prevent machining chatter and distortion."
            ));
        }
        let mut has_edge_relief = false;
        for f in &self.doc.features {
            if f.suppressed {
                continue;
            }
            match &f.kind {
                FeatureKind::Shell { thickness_mm, .. } if *thickness_mm < min_wall_mm => {
                    score -= 15;
                    risk_flags.push(json!({
                        "severity": "high",
                        "category": "thin_feature",
                        "code": "THIN_SHELL_WALL",
                        "message": format!(
                            "Shell feature '{}' (#{}) has wall thickness {:.2} mm < {:.2} mm",
                            f.name, f.id, thickness_mm, min_wall_mm
                        ),
                        "value": thickness_mm,
                    }));
                    recommendations.push(format!(
                        "Increase Shell '{}' thickness from {:.2} mm to at least {:.2} mm.",
                        f.name, thickness_mm, min_wall_mm
                    ));
                }
                FeatureKind::Rib { thickness_mm, .. } if *thickness_mm < min_wall_mm => {
                    score -= 10;
                    risk_flags.push(json!({
                        "severity": "medium",
                        "category": "thin_feature",
                        "code": "THIN_RIB",
                        "message": format!(
                            "Rib feature '{}' (#{}) has thickness {:.2} mm < {:.2} mm",
                            f.name, f.id, thickness_mm, min_wall_mm
                        ),
                        "value": thickness_mm,
                    }));
                    recommendations.push(format!(
                        "Thicken Rib '{}' to >= {:.2} mm for CNC stability.",
                        f.name, min_wall_mm
                    ));
                }
                FeatureKind::Fillet { radius_mm, .. } => {
                    has_edge_relief = true;
                    if *radius_mm < min_fillet_mm {
                        score -= 10;
                        risk_flags.push(json!({
                            "severity": "medium",
                            "category": "small_fillet",
                            "code": "SMALL_FILLET_RADIUS",
                            "message": format!(
                                "Fillet '{}' (#{}) radius {:.2} mm < {:.2} mm minimum tooling threshold",
                                f.name, f.id, radius_mm, min_fillet_mm
                            ),
                            "value": radius_mm,
                        }));
                        recommendations.push(format!(
                            "Increase Fillet '{}' radius to >= {:.2} mm to avoid fragile micro-endmills.",
                            f.name, min_fillet_mm
                        ));
                    }
                }
                FeatureKind::Chamfer { .. } | FeatureKind::AsymmetricChamfer { .. } => {
                    has_edge_relief = true;
                }
                _ => {}
            }
        }

        if !small_surface_radii.is_empty() {
            let min_r = small_surface_radii
                .iter()
                .map(|x| x.1)
                .fold(f64::INFINITY, f64::min);
            score -= 8;
            risk_flags.push(json!({
                "severity": "medium",
                "category": "small_fillet",
                "code": "SMALL_BREP_RADIUS",
                "message": format!(
                    "Detected {} curved face(s) with radius below {:.2} mm (min R={:.2} mm)",
                    small_surface_radii.len(),
                    min_fillet_mm,
                    min_r
                ),
                "value": min_r,
            }));
        }

        // 4. Cylindrical bore checks (micro-drills & deep-hole aspect ratio)
        let mut bores_json = Vec::new();
        for c in &cyls {
            let dia = c.radius_mm * 2.0;
            let aspect = c.depth_mm / dia.max(1e-6);
            bores_json.push(json!({
                "face_ids": c.face_ids,
                "radius_mm": c.radius_mm,
                "diameter_mm": dia,
                "depth_mm": c.depth_mm,
                "depth_to_diameter_ratio": aspect,
                "sweep_deg": c.sweep_deg,
                "has_closed_circular_edge": c.has_closed_circular_edge,
                "axis": c.axis,
                "center_mm": c.center,
                "is_likely_bore": c.is_likely_bore,
            }));
            if c.is_likely_bore {
                if dia < 2.0 {
                    score -= 12;
                    risk_flags.push(json!({
                        "severity": "medium",
                        "category": "micro_bore",
                        "code": "SMALL_BORE_DIAMETER",
                        "message": format!("Small bore D={dia:.2} mm (< 2.0 mm micro-drill risk)"),
                        "value": dia,
                    }));
                    recommendations.push(format!(
                        "Widen small bore D={dia:.2} mm to >= 2.5 mm if functionally permissible."
                    ));
                }
                if aspect > max_hole_aspect {
                    score -= 12;
                    risk_flags.push(json!({
                        "severity": "medium",
                        "category": "deep_bore",
                        "code": "DEEP_HOLE_ASPECT_RATIO",
                        "message": format!(
                            "Deep bore D={dia:.2} mm x {:.1} mm (L/D={aspect:.1} > {max_hole_aspect:.1})",
                            c.depth_mm
                        ),
                        "value": aspect,
                    }));
                    recommendations.push(format!(
                        "Bore D={dia:.2} mm has L/D={aspect:.1}; plan G83 peck drilling with through-spindle coolant or reduce depth."
                    ));
                }
            }
        }

        // 5. Deburring / sharp edge relief recommendation
        if !has_edge_relief && !mesh.edges.is_empty() {
            score -= 4;
            risk_flags.push(json!({
                "severity": "low",
                "category": "edge_condition",
                "code": "NO_EDGE_RELIEF",
                "message": "No Fillet or Chamfer features found; sharp machined edges require manual deburring",
            }));
            recommendations.push(
                "Add 0.5-1.0 mm chamfers or fillets on exposed functional edges for safety and assembly lead-in."
                    .into(),
            );
        }

        // 6. 3D Local Wall-Thickness & Minimum-Ligament Ray-Cast + Stage-2 B-Rep Audit
        let wt_report = if let Some(ref solid) = self.last_build.solid {
            hainbuch_core::wall_thickness::analyze_wall_thickness_with_brep(
                solid,
                mesh,
                min_wall_mm,
            )
        } else {
            hainbuch_core::wall_thickness::analyze_wall_thickness(mesh, min_wall_mm)
        };
        if wt_report.status == hainbuch_core::wall_thickness::WallThicknessStatus::Fail {
            score -= 15;
            risk_flags.push(json!({
                "severity": "high",
                "category": "thin_feature",
                "code": "THIN_LOCAL_WALL_3D",
                "message": format!(
                    "3D local wall-thickness audit found t_min={:.2} mm < {:.2} mm across {} critical region(s) ({:.1}% area)",
                    wt_report.min_thickness_mm,
                    min_wall_mm,
                    wt_report.thin_region_count,
                    wt_report.thin_area_pct
                ),
                "value": wt_report.min_thickness_mm,
            }));
            recommendations.push(format!(
                "Reinforce thin 3D wall ligament (t_min={:.2} mm) to >= {:.2} mm before balance-hole drilling or high-load clamping.",
                wt_report.min_thickness_mm, min_wall_mm
            ));
        }

        // 7. Machinability notice for hard alloys (only when material is verified)
        if self.doc.has_verified_material()
            && matches!(
                self.doc.material,
                MaterialKind::TitaniumTi6Al4V
                    | MaterialKind::Stainless304
                    | MaterialKind::Inconel718
            )
        {
            recommendations.push(format!(
                "{} exhibits low thermal conductivity / work hardening — use rigid clamping, climb milling, and high-pressure coolant.",
                self.doc.material.name()
            ));
        }

        let mut extra_blocking_reasons: Vec<String> = Vec::new();
        let mut advisory_warning_count: usize = 0;
        for f in &risk_flags {
            let sev = f.get("severity").and_then(|v| v.as_str()).unwrap_or("");
            let code = f.get("code").and_then(|v| v.as_str()).unwrap_or("");
            let msg = f.get("message").and_then(|v| v.as_str()).unwrap_or("");
            if sev == "high" {
                if code != "THIN_LOCAL_WALL_3D" {
                    extra_blocking_reasons.push(format!("{code}: {msg}"));
                }
            } else {
                advisory_warning_count += 1;
            }
        }
        let verdict_summary = DfmVerdictSummary::evaluate_with_wall_thickness(
            score,
            Some(&wt_report),
            extra_blocking_reasons,
            Vec::new(),
            advisory_warning_count,
        );

        let (
            authoritative_threads,
            inferred_thread_hints,
            authoritative_thread_count,
            inferred_thread_hint_count,
        ) = Self::split_threads_authoritative_vs_inferred(&self.last_build.detected_threads);

        ToolResult::ok(json!({
            "ok": true,
            "overall_verdict": verdict_summary.overall_verdict,
            "passed": verdict_summary.passed,
            "blocking_failed": verdict_summary.blocking_failed,
            "blocking_reasons": verdict_summary.blocking_reasons,
            "not_verified_reasons": verdict_summary.not_verified_reasons,
            "advisory_warning_count": verdict_summary.advisory_warning_count,
            "advisory_score": verdict_summary.advisory_score,
            "advisory_grade": verdict_summary.advisory_grade,
            "score_is_advisory_only": verdict_summary.score_is_advisory_only,
            "dfm_verdict_summary": verdict_summary.summary,
            "dfm_score": verdict_summary.advisory_score,
            "dfm_score_note": "advisory_only_non_gating",
            "grade": verdict_summary.advisory_grade,
            "part_name": self.doc.name,
            "material": if self.doc.has_verified_material() {
                json!(format!("{:?}", self.doc.material))
            } else {
                Value::Null
            },
            "material_label": self.doc.material_display_name(),
            "material_display_name": self.doc.material_display_name(),
            "material_status": self.doc.material_status,
            "verified_mass_kg": self.doc.verified_mass_kg(&self.last_build),
            "mass_grams": self.last_build.mass_grams,
            "stock_mass_grams": stock_mass_g,
            "part_bbox_mm": [dx, dy, dz],
            "stock_bbox_mm": [stock_dx, stock_dy, stock_dz],
            "stock_allowance_mm": stock_allow,
            "part_volume_mm3": mp.volume_mm3,
            "bbox_volume_mm3": bbox_vol,
            "stock_volume_mm3": stock_vol,
            "buy_to_fly_bbox_ratio": buy_to_fly_bbox,
            "buy_to_fly_stock_ratio": buy_to_fly_stock,
            "material_removal_pct": removal_pct,
            "detected_cylindrical_features": bores_json,
            "detected_bore_count": cyls.iter().filter(|c| c.is_likely_bore).count(),
            "detected_threads": Self::detected_threads_json(&self.last_build),
            "authoritative_threads": authoritative_threads,
            "authoritative_thread_count": authoritative_thread_count,
            "inferred_thread_hints": inferred_thread_hints,
            "inferred_thread_hint_count": inferred_thread_hint_count,
            "detected_knurls": Self::detected_knurls_json(&self.last_build),
            "wall_thickness_3d": {
                "status": format!("{:?}", wt_report.status),
                "passed": wt_report.passed,
                "min_allowed_mm": wt_report.min_allowed_mm,
                "min_thickness_mm": wt_report.min_thickness_mm,
                "p05_thickness_mm": wt_report.p05_thickness_mm,
                "mean_thickness_mm": wt_report.mean_thickness_mm,
                "max_thickness_mm": wt_report.max_thickness_mm,
                "thin_area_pct": wt_report.thin_area_pct,
                "thin_region_count": wt_report.thin_region_count,
                "hotspots": wt_report.hotspots,
                "summary_de": wt_report.summary_de,
            },
            "risk_flags": risk_flags,
            "recommendations": recommendations,
        }))
    }

    // -------------------------------------------------------------------------
    // Tool 18: cad_assembly_run
    // -------------------------------------------------------------------------
    fn tool_assembly_run(&mut self, args: &Value) -> ToolResult {
        let mode = args
            .get("mode")
            .and_then(|v| v.as_str())
            .unwrap_or_else(|| {
                if args.get("components").is_some() {
                    "custom"
                } else if args.get("path").is_some() {
                    "open"
                } else {
                    "sample_chuck"
                }
            });

        let mut asm = match mode.to_ascii_lowercase().as_str() {
            "sample_chuck" | "sample" | "chuck" => {
                AssemblyDocument::sample_hainbuch_chuck_assembly()
            }
            "inspect" => match self.last_assembly.clone() {
                Some(mut a) => {
                    if let Err(e) = self.canonicalize_assembly_paths_in_place(
                        &mut a,
                        self.hcproj_temp_dir.as_ref().map(|d| d.path()),
                    ) {
                        return ToolResult::err(e, json!({ "mode": "inspect" }));
                    }
                    a
                }
                None => {
                    return ToolResult::err(
                        "No active assembly in session; run mode='sample_chuck', 'custom', or 'open' first",
                        json!({}),
                    );
                }
            },
            "open" => {
                let Some(path_str) = args.get("path").and_then(|v| v.as_str()) else {
                    return ToolResult::err("mode='open' requires 'path' (.hcasm)", json!({}));
                };
                let resolved = match self.resolve_sandboxed_path(path_str) {
                    Ok(p) => p,
                    Err(e) => return ToolResult::err(e, json!({ "path": path_str })),
                };
                let mut loaded_asm = match AssemblyDocument::load_from_file(&resolved) {
                    Ok(a) => a,
                    Err(e) => {
                        return ToolResult::err(format!("Failed to load assembly: {e}"), json!({}));
                    }
                };
                if let Err(e) = self.canonicalize_assembly_paths_in_place(&mut loaded_asm, None) {
                    return ToolResult::err(e, json!({ "path": path_str }));
                }
                loaded_asm
            }
            "custom" => match self.build_custom_assembly(args) {
                Ok(mut doc) => {
                    if let Err(e) = self.canonicalize_assembly_paths_in_place(
                        &mut doc,
                        self.hcproj_temp_dir.as_ref().map(|d| d.path()),
                    ) {
                        return ToolResult::err(e, json!({ "mode": "custom" }));
                    }
                    doc
                }
                Err(err_res) => return err_res,
            },
            other => {
                return ToolResult::err(
                    format!("Unknown assembly mode '{other}'"),
                    json!({ "valid": ["sample_chuck", "custom", "open", "inspect"] }),
                );
            }
        };

        if let Some(exp) = args.get("exploded_factor").and_then(|v| v.as_f64()) {
            asm.exploded_factor = exp.clamp(0.0, 3.0);
        }
        if let Some(mat_overrides) = args.get("component_materials") {
            let Some(arr) = mat_overrides.as_array() else {
                return ToolResult::err(
                    "'component_materials' must be an array of {component_id|name, material|clear} objects",
                    json!({}),
                );
            };
            for (idx, item) in arr.iter().enumerate() {
                let Some(obj) = item.as_object() else {
                    return ToolResult::err(
                        format!("component_materials[{idx}] must be a JSON object"),
                        json!({ "index": idx }),
                    );
                };
                let comp_id = if let Some(cid_val) = obj.get("component_id") {
                    match parse_strict_u32(cid_val, "component_materials.component_id") {
                        Ok(id) => id,
                        Err(e) => return ToolResult::err(e, json!({ "index": idx })),
                    }
                } else if let Some(cname) = obj.get("name").and_then(|v| v.as_str()) {
                    let matches: Vec<u32> = asm
                        .components
                        .iter()
                        .filter(|c| c.name == cname)
                        .map(|c| c.id)
                        .collect();
                    match matches.as_slice() {
                        [id] => *id,
                        [] => {
                            return ToolResult::err(
                                format!(
                                    "component_materials[{idx}]: component name '{cname}' not found in assembly"
                                ),
                                json!({ "index": idx, "name": cname }),
                            );
                        }
                        _ => {
                            return ToolResult::err(
                                format!(
                                    "component_materials[{idx}]: component name '{cname}' is ambiguous; specify integer 'component_id'"
                                ),
                                json!({ "index": idx, "name": cname }),
                            );
                        }
                    }
                } else {
                    return ToolResult::err(
                        format!(
                            "component_materials[{idx}] requires integer 'component_id' or string 'name'"
                        ),
                        json!({ "index": idx }),
                    );
                };
                let clear_flag = match obj.get("clear") {
                    None | Some(Value::Null) => None,
                    Some(v) => match v.as_bool() {
                        Some(b) => Some(b),
                        None => {
                            return ToolResult::err(
                                format!("component_materials[{idx}]: 'clear' must be a boolean"),
                                json!({ "index": idx, "component_id": comp_id }),
                            );
                        }
                    },
                };
                let mat_val = obj.get("material");
                if clear_flag == Some(true) && mat_val.is_some_and(|v| !v.is_null()) {
                    return ToolResult::err(
                        format!(
                            "component_materials[{idx}]: cannot specify both 'clear': true and a non-null 'material'"
                        ),
                        json!({ "index": idx, "component_id": comp_id }),
                    );
                }
                if clear_flag == Some(false) && matches!(mat_val, Some(Value::Null)) {
                    return ToolResult::err(
                        format!(
                            "component_materials[{idx}]: conflicting 'clear': false with 'material': null"
                        ),
                        json!({ "index": idx, "component_id": comp_id }),
                    );
                }
                let clear_override =
                    clear_flag.unwrap_or(false) || matches!(mat_val, Some(Value::Null));
                if clear_override {
                    if !asm.clear_component_material_override(comp_id) {
                        return ToolResult::err(
                            format!(
                                "component_materials[{idx}]: component ID {comp_id} not found in assembly"
                            ),
                            json!({ "index": idx, "component_id": comp_id }),
                        );
                    }
                } else {
                    let Some(mat_str) = obj.get("material").and_then(|v| v.as_str()) else {
                        return ToolResult::err(
                            format!(
                                "component_materials[{idx}] requires string 'material' (or 'clear': true)"
                            ),
                            json!({ "index": idx, "component_id": comp_id }),
                        );
                    };
                    let Some(mat) = parse_material(mat_str) else {
                        return ToolResult::err(
                            format!("component_materials[{idx}]: unknown material '{mat_str}'"),
                            json!({ "index": idx, "component_id": comp_id, "material": mat_str }),
                        );
                    };
                    if let Err(e) = asm.assign_component_material_explicit(comp_id, mat) {
                        return ToolResult::err(
                            format!("component_materials[{idx}]: {e}"),
                            json!({ "index": idx, "component_id": comp_id, "material": mat_str }),
                        );
                    }
                }
            }
        }
        if let Some(cfg_name) = args.get("save_configuration").and_then(|v| v.as_str()) {
            let desc = args
                .get("configuration_description")
                .and_then(|v| v.as_str())
                .unwrap_or("");
            asm.save_configuration(cfg_name, desc);
        }
        if let Some(act_name) = args.get("activate_configuration").and_then(|v| v.as_str()) {
            if let Err(e) = asm.activate_configuration(act_name) {
                return ToolResult::err(e, json!({ "activate_configuration": act_name }));
            }
        }

        let defl = args
            .get("deflection")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.28)
            .clamp(0.05, 2.0);
        let use_lightweight = args
            .get("lightweight")
            .and_then(|v| v.as_bool())
            .or_else(|| args.get("use_disk_cache").and_then(|v| v.as_bool()))
            .unwrap_or(false)
            && !args
                .get("run_nbody_contact")
                .and_then(|v| v.as_bool())
                .unwrap_or(false)
            && args.get("export_step_path").is_none()
            && args.get("export_stl_path").is_none()
            && args.get("export_bom_csv_path").is_none()
            && args.get("export_bom_json_path").is_none()
            && args.get("export_mass_report_path").is_none()
            && args.get("export_urdf_path").is_none()
            && args.get("pick_mate_faces").is_none();
        let mut build = if use_lightweight {
            if self.workspace_root.is_some() {
                if self.lightweight_cache_dir.is_none() {
                    match PrivateTempDir::new("mesh_cache") {
                        Ok(d) => self.lightweight_cache_dir = Some(d),
                        Err(e) => {
                            return ToolResult::err(
                                format!("Failed to allocate sandboxed lightweight mesh cache: {e}"),
                                json!({}),
                            );
                        }
                    }
                }
                let cache_path = self.lightweight_cache_dir.as_ref().map(|d| d.path());
                asm.solve_and_build_lightweight(defl, cache_path)
            } else {
                asm.solve_and_build_lightweight(defl, None)
            }
        } else {
            asm.solve_and_build(defl)
        };

        if let Some(pm) = args.get("pick_mate_faces").and_then(|v| v.as_object()) {
            let ca_id = match pm
                .get("comp_a")
                .ok_or_else(|| "pick_mate_faces requires integer 'comp_a'".to_string())
                .and_then(|v| parse_strict_u32(v, "pick_mate_faces.comp_a"))
            {
                Ok(v) => v,
                Err(e) => return ToolResult::err(e, json!({})),
            };
            let fa_id = match pm
                .get("face_a_id")
                .ok_or_else(|| "pick_mate_faces requires integer 'face_a_id'".to_string())
                .and_then(|v| parse_strict_u32(v, "pick_mate_faces.face_a_id"))
            {
                Ok(v) => v,
                Err(e) => return ToolResult::err(e, json!({})),
            };
            let cb_id = match pm
                .get("comp_b")
                .ok_or_else(|| "pick_mate_faces requires integer 'comp_b'".to_string())
                .and_then(|v| parse_strict_u32(v, "pick_mate_faces.comp_b"))
            {
                Ok(v) => v,
                Err(e) => return ToolResult::err(e, json!({})),
            };
            let fb_id = match pm
                .get("face_b_id")
                .ok_or_else(|| "pick_mate_faces requires integer 'face_b_id'".to_string())
                .and_then(|v| parse_strict_u32(v, "pick_mate_faces.face_b_id"))
            {
                Ok(v) => v,
                Err(e) => return ToolResult::err(e, json!({})),
            };
            let ca = build.components.iter().find(|c| c.id == ca_id);
            let cb = build.components.iter().find(|c| c.id == cb_id);
            let (Some(comp_a), Some(comp_b)) = (ca, cb) else {
                return ToolResult::err(
                    format!("pick_mate_faces: component #{ca_id} or #{cb_id} not found"),
                    json!({}),
                );
            };
            match hainbuch_core::infer_mate_from_picked_faces(comp_a, fa_id, comp_b, fb_id) {
                Ok((kind, anchor_a, anchor_b, label)) => {
                    asm.add_geometric_mate(
                        label,
                        ca_id,
                        cb_id,
                        kind,
                        Some(anchor_a),
                        Some(anchor_b),
                    );
                    build = asm.solve_and_build(defl);
                }
                Err(e) => return ToolResult::err(e, json!({})),
            }
        }

        let validated_save_path = if let Some(sp) = args.get("save_path").and_then(|v| v.as_str()) {
            match self.resolve_sandboxed_output_path(sp) {
                Ok(p) => Some(p),
                Err(e) => return ToolResult::err(e, json!({ "save_path": sp })),
            }
        } else {
            None
        };
        let validated_export_step_path =
            if let Some(ep) = args.get("export_step_path").and_then(|v| v.as_str()) {
                match self.resolve_sandboxed_output_path(ep) {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "export_step_path": ep })),
                }
            } else {
                None
            };
        let validated_export_stl_path =
            if let Some(sp) = args.get("export_stl_path").and_then(|v| v.as_str()) {
                match self.resolve_sandboxed_output_path(sp) {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "export_stl_path": sp })),
                }
            } else {
                None
            };
        let validated_export_bom_csv_path =
            if let Some(bp) = args.get("export_bom_csv_path").and_then(|v| v.as_str()) {
                match self.resolve_sandboxed_output_path(bp) {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "export_bom_csv_path": bp })),
                }
            } else {
                None
            };
        let validated_export_bom_json_path =
            if let Some(bp) = args.get("export_bom_json_path").and_then(|v| v.as_str()) {
                match self.resolve_sandboxed_output_path(bp) {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "export_bom_json_path": bp })),
                }
            } else {
                None
            };
        let validated_export_mass_report_path =
            if let Some(mp) = args.get("export_mass_report_path").and_then(|v| v.as_str()) {
                match self.resolve_sandboxed_output_path(mp) {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "export_mass_report_path": mp })),
                }
            } else {
                None
            };
        let validated_export_urdf_path =
            if let Some(up) = args.get("export_urdf_path").and_then(|v| v.as_str()) {
                match self.validate_urdf_output_and_meshes_sandbox(up) {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "export_urdf_path": up })),
                }
            } else {
                None
            };

        let saved_hcasm_path = if let Some(p) = validated_save_path {
            if let Some(parent) = p.parent() {
                if !parent.as_os_str().is_empty() {
                    let _ = std::fs::create_dir_all(parent);
                }
            }
            if let Err(e) = asm.save_to_file(&p) {
                return ToolResult::err(format!("Failed to save .hcasm: {e}"), json!({}));
            }
            Some(p.to_string_lossy().to_string())
        } else {
            None
        };

        let exported_step_path = if let Some(p) = validated_export_step_path {
            if let Some(parent) = p.parent() {
                if !parent.as_os_str().is_empty() {
                    let _ = std::fs::create_dir_all(parent);
                }
            }
            if let Err(e) = build.export_assembly_step(&p, &asm.name) {
                return ToolResult::err(format!("Failed to export assembly STEP: {e}"), json!({}));
            }
            Some(p.to_string_lossy().to_string())
        } else {
            None
        };

        let exported_stl_path = if let Some(p) = validated_export_stl_path {
            let Some(ref compound) = build.compound_solid else {
                return ToolResult::err(
                    "Failed to export assembly STL: assembly produced no compound geometry",
                    json!({ "export_stl_path": p.to_string_lossy() }),
                );
            };
            if let Some(parent) = p.parent() {
                if !parent.as_os_str().is_empty() {
                    let _ = std::fs::create_dir_all(parent);
                }
            }
            if let Err(e) = compound.export_stl(&p, defl.clamp(0.01, 2.0)) {
                return ToolResult::err(format!("Failed to export assembly STL: {e}"), json!({}));
            }
            Some(p.to_string_lossy().to_string())
        } else {
            None
        };

        let has_drift = build.has_any_material_source_drift();
        let mass_export_err_details = |key: &str, p: &Path| {
            json!({
                key: p.to_string_lossy(),
                "file_written": false,
                "bytes_written": 0,
                "all_materials_verified": build.all_materials_verified,
                "unverified_material_components": build.unverified_material_components,
                "verified_total_mass_grams": build.verified_total_mass_grams,
                "verified_mass_kg": build.verified_total_mass_grams.map(|g| g / 1000.0),
                "has_material_source_drift": has_drift,
                "material_warnings": build.material_warnings,
            })
        };

        let exported_bom_csv_path = if let Some(p) = validated_export_bom_csv_path {
            match build.export_bom_csv_checked(&p) {
                Ok(_written) => Some(p.to_string_lossy().to_string()),
                Err(e) => {
                    let details = mass_export_err_details("export_bom_csv_path", &p);
                    self.last_assembly = Some(asm);
                    self.last_assembly_build = Some(build);
                    self.active_target_is_assembly = true;
                    return ToolResult::err(format!("Failed to export BOM CSV: {e}"), details);
                }
            }
        } else {
            None
        };

        let exported_bom_json_path = if let Some(p) = validated_export_bom_json_path {
            match build.export_bom_json_checked(&p) {
                Ok(_written) => Some(p.to_string_lossy().to_string()),
                Err(e) => {
                    let details = mass_export_err_details("export_bom_json_path", &p);
                    self.last_assembly = Some(asm);
                    self.last_assembly_build = Some(build);
                    self.active_target_is_assembly = true;
                    return ToolResult::err(format!("Failed to export BOM JSON: {e}"), details);
                }
            }
        } else {
            None
        };

        let exported_mass_report_path = if let Some(p) = validated_export_mass_report_path {
            match Self::export_assembly_mass_report_checked(&asm, &build, &p) {
                Ok(_written) => Some(p.to_string_lossy().to_string()),
                Err(e) => {
                    let details = mass_export_err_details("export_mass_report_path", &p);
                    self.last_assembly = Some(asm);
                    self.last_assembly_build = Some(build);
                    self.active_target_is_assembly = true;
                    return ToolResult::err(
                        format!("Failed to export offline mass report: {e}"),
                        details,
                    );
                }
            }
        } else {
            None
        };

        let urdf_export = if let Some(p) = validated_export_urdf_path {
            match build.export_urdf(&asm, &p) {
                Ok(rep) => Some(rep),
                Err(e) => {
                    let details = mass_export_err_details("export_urdf_path", &p);
                    self.last_assembly = Some(asm);
                    self.last_assembly_build = Some(build);
                    self.active_target_is_assembly = true;
                    return ToolResult::err(format!("Failed to export URDF: {e}"), details);
                }
            }
        } else {
            None
        };

        let comps_json = Self::assembly_components_json(&asm, &build);
        let leaves_json = Self::assembly_leaves_json(&asm, &build);

        let pairwise_clearances: Vec<Value> = build
            .collisions
            .iter()
            .map(|col| {
                json!({
                    "comp_a_id": col.comp_a_id,
                    "comp_a_name": col.comp_a_name,
                    "comp_b_id": col.comp_b_id,
                    "comp_b_name": col.comp_b_name,
                    "interferes": col.report.interferes,
                    "min_distance_mm": col.report.min_distance_mm,
                    "interference_volume_mm3": col.report.interference_volume_mm3,
                })
            })
            .collect();
        let collisions_json: Vec<Value> = pairwise_clearances
            .iter()
            .filter(|v| v.get("interferes").and_then(|b| b.as_bool()) == Some(true))
            .cloned()
            .collect();

        let unique_geom_keys: std::collections::HashSet<u64> =
            build.components.iter().map(|c| c.geometry_key).collect();
        let total_instances = build.components.len();
        let unique_meshes = unique_geom_keys.len();

        let parsed_friction_mu = match args.get("friction_mu") {
            None | Some(Value::Null) => 0.2,
            Some(v) => match v.as_f64() {
                Some(mu) if mu.is_finite() && (0.0..=5.0).contains(&mu) => mu,
                _ => {
                    return ToolResult::err(
                        "Invalid 'friction_mu': must be finite and in [0.0, 5.0]",
                        json!({ "friction_mu": v }),
                    );
                }
            },
        };
        let parsed_pretension_n = match args.get("bolt_pretension_n") {
            None | Some(Value::Null) => 0.0,
            Some(v) => match v.as_f64() {
                Some(p) if p.is_finite() && (0.0..=1.0e9).contains(&p) => p,
                _ => {
                    return ToolResult::err(
                        "Invalid 'bolt_pretension_n': must be finite and in [0.0, 1e9]",
                        json!({ "bolt_pretension_n": v }),
                    );
                }
            },
        };

        let nbody_contact_json = if args
            .get("run_nbody_contact")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            let mode_str = args
                .get("contact_mode")
                .and_then(|v| v.as_str())
                .unwrap_or("bonded")
                .to_ascii_lowercase();
            let friction_mu = parsed_friction_mu;
            let cmode = match mode_str.as_str() {
                "frictionless" | "compression_only" => {
                    hainbuch_core::fem_physics::ContactMode::FrictionlessCompressionOnly
                }
                "frictional" | "coulomb" => {
                    hainbuch_core::fem_physics::ContactMode::FrictionalCompressionOnly {
                        friction_mu,
                    }
                }
                _ => hainbuch_core::fem_physics::ContactMode::Bonded,
            };
            let fix_i_u64 = args
                .get("fixed_body_index")
                .and_then(|v| v.as_u64())
                .unwrap_or(0);
            let load_i_u64 = args
                .get("loaded_body_index")
                .and_then(|v| v.as_u64())
                .unwrap_or(build.component_parts.len().saturating_sub(1) as u64);
            let n_bodies = build.component_parts.len();
            if n_bodies == 0 || fix_i_u64 >= n_bodies as u64 || load_i_u64 >= n_bodies as u64 {
                return ToolResult::err(
                    format!(
                        "fixed_body_index ({fix_i_u64}) and loaded_body_index ({load_i_u64}) must be < {n_bodies}"
                    ),
                    json!({}),
                );
            }
            let fix_i = fix_i_u64 as usize;
            let load_i = load_i_u64 as usize;
            let force_n = parse_vec3_opt(args.get("force_n")).unwrap_or([0.0, -10_000.0, 0.0]);
            let pretension_n = parsed_pretension_n;
            // Strictly independent of `self.doc.material` or any unrelated open part document:
            // per-leaf materials come exclusively from `MultiBodyContactSnapshot::capture_from_assembly_authoritative`.
            let cfg = FemConfig {
                grid_resolution: args
                    .get("grid_resolution")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(5)
                    .clamp(4, 12) as usize,
                fixed_side: BoundarySide::BottomY,
                load_side: BoundarySide::TopY,
                force_n,
                mesher: FemMesherKind::ConformalTet4Gmsh,
                ..Default::default()
            };
            let mut contact_cfg = MultiBodyContactFemConfig::from_fem_config(
                cfg,
                cmode,
                [0.0, 1.0, 0.0],
                2.0,
                pretension_n,
            );
            contact_cfg.fixed_body_index = fix_i;
            contact_cfg.loaded_body_index = load_i;
            match MultiBodyContactSnapshot::capture_from_assembly_authoritative(&asm.name, &build)
                .and_then(|snap| {
                    let job_ctx = hainbuch_core::job::JobContext::new();
                    let nr = hainbuch_core::fem::run_nbody_contact_on_snapshot(
                        &snap,
                        &contact_cfg,
                        &job_ctx,
                    )?;
                    Ok((snap, nr))
                }) {
                Ok((snap, nr)) => {
                    let integrity_verified = nr.verify_integrity();
                    let model_binding_verified =
                        nr.verify_model_binding(&snap, &contact_cfg).is_ok();
                    let invariants_ok = nr.verify_numerical_invariants().is_ok();
                    let authoritative_provenance = snap.aggregate_provenance_trust()
                        == hainbuch_kernel::MeshProvenanceTrust::AuthoritativeCoupled;
                    let release_grade = nr.converged
                        && integrity_verified
                        && model_binding_verified
                        && invariants_ok
                        && authoritative_provenance;
                    let gmsh_rep = resolve_gmsh_solver_report();
                    let body_materials_json: Vec<Value> = snap
                        .body_bindings()
                        .into_iter()
                        .enumerate()
                        .map(|(idx, b)| {
                            json!({
                                "index": idx,
                                "name": b.name,
                                "leaf_id": b.leaf_id,
                                "material": b.material,
                                "material_sha256": b.material_sha256,
                                "material_provenance_sha256": b.material_provenance_sha256,
                                "brep_solid_sha256": b.brep_solid_sha256,
                                "provenance_trust": b.provenance_trust,
                            })
                        })
                        .collect();
                    let mut val = serde_json::to_value(&nr).unwrap_or(Value::Null);
                    if let Some(obj) = val.as_object_mut() {
                        obj.insert(
                            "composite_material_sha256".into(),
                            json!(snap.composite_material_sha256()),
                        );
                        obj.insert(
                            "composite_model_hash".into(),
                            json!(snap.composite_model_hash()),
                        );
                        obj.insert(
                            "composite_brep_sha256".into(),
                            json!(snap.composite_brep_sha256()),
                        );
                        obj.insert(
                            "composite_geometry_sha256".into(),
                            json!(snap.composite_geometry_sha256()),
                        );
                        obj.insert("body_materials".into(), json!(body_materials_json));
                        obj.insert(
                            "internal_integrity_boundary_note".into(),
                            json!(snap.integrity_boundary_note()),
                        );
                        obj.insert("gmsh_version".into(), json!(gmsh_rep.version_string));
                        obj.insert(
                            "gmsh_resolved_path".into(),
                            json!(gmsh_rep
                                .resolved_path
                                .as_ref()
                                .map(|p| p.to_string_lossy().to_string())),
                        );
                        obj.insert(
                            "gmsh_source".into(),
                            json!(gmsh_rep.source.map(|s| s.as_str())),
                        );
                        obj.insert(
                            "integrity_schema_version".into(),
                            json!(nr
                                .integrity
                                .as_deref()
                                .map(|c| c.schema_version)
                                .unwrap_or(0)),
                        );
                        obj.insert("integrity_verified".into(), json!(integrity_verified));
                        obj.insert(
                            "model_binding_verified".into(),
                            json!(model_binding_verified),
                        );
                        obj.insert("numerical_invariants_verified".into(), json!(invariants_ok));
                        obj.insert("release_grade".into(), json!(release_grade));
                        obj.insert("release_binding_supported".into(), json!(true));
                        obj.insert(
                            "release_classification".into(),
                            json!(MultiPhysicsReleaseClassification::ReleaseBindable),
                        );
                        obj.insert("externally_physically_validated".into(), json!(false));
                    }
                    val
                }
                Err(e) => {
                    let asm_name = asm.name.clone();
                    let verified_mass_kg = build.verified_total_mass_grams.map(|g| g / 1000.0);
                    let err_details = json!({
                        "assembly_name": asm_name,
                        "solve_status": format!("{:?}", build.solve_status),
                        "has_compound_solid": build.compound_solid.is_some(),
                        "has_blocking_errors": build.has_blocking_errors(),
                        "all_materials_verified": build.all_materials_verified,
                        "unverified_material_components": build.unverified_material_components,
                        "verified_total_mass_grams": build.verified_total_mass_grams,
                        "verified_mass_kg": verified_mass_kg,
                        "verified_center_of_gravity_mm": build.verified_center_of_gravity_mm,
                        "has_material_source_drift": has_drift,
                        "leaves": leaves_json,
                        "material_warnings": build.material_warnings,
                        "nbody_contact_fem": {
                            "ok": false,
                            "error": e,
                        },
                    });
                    // Keep solved assembly geometry loaded and usable in the session even when
                    // multi-body FEM fails closed due to unverified/drifted component materials.
                    self.last_assembly = Some(asm);
                    self.last_assembly_build = Some(build);
                    self.active_target_is_assembly = true;
                    return ToolResult::err(
                        format!("Multi-body assembly FEM rejected (fail-closed): {e}"),
                        err_details,
                    );
                }
            }
        } else {
            Value::Null
        };

        let asm_name = asm.name.clone();
        let active_configuration = asm.active_configuration.clone();
        let config_names: Vec<String> = asm.configurations.iter().map(|c| c.name.clone()).collect();
        self.last_assembly = Some(asm);
        self.active_target_is_assembly = true;

        let verified_mass_kg = build.verified_total_mass_grams.map(|g| g / 1000.0);
        let payload = json!({
            "ok": true,
            "assembly_name": asm_name,
            "lightweight": use_lightweight,
            "active_configuration": active_configuration,
            "configurations": config_names,
            "solve_status": format!("{:?}", build.solve_status),
            "total_remaining_dof": build.total_remaining_dof,
            "mate_residual_mm": build.mate_residual_mm,
            "mate_angular_residual_deg": build.mate_angular_residual_deg,
            "component_count": comps_json.len(),
            "components": comps_json,
            "leaves": leaves_json,
            "all_materials_verified": build.all_materials_verified,
            "unverified_material_components": build.unverified_material_components,
            "verified_total_mass_grams": build.verified_total_mass_grams,
            "verified_mass_kg": verified_mass_kg,
            "verified_center_of_gravity_mm": build.verified_center_of_gravity_mm,
            "has_material_source_drift": has_drift,
            "nbody_contact_fem": nbody_contact_json,
            "instancing": {
                "unique_meshes": unique_meshes,
                "total_instances": total_instances,
                "draw_calls_saved": total_instances.saturating_sub(unique_meshes),
            },
            "in_context_resolved": build.in_context_resolved,
            "mate_diagnostics": build.mate_diagnostics,
            "collision_count": collisions_json.len(),
            "collisions": collisions_json,
            "pairwise_clearances": pairwise_clearances,
            "min_clearance_mm": build.min_clearance_mm,
            "total_mass_grams": build.verified_total_mass_grams,
            "center_of_gravity_mm": build.verified_center_of_gravity_mm,
            "bom": build.bom,
            "has_compound_solid": build.compound_solid.is_some(),
            "saved_hcasm_path": saved_hcasm_path,
            "exported_step_path": exported_step_path,
            "exported_stl_path": exported_stl_path,
            "exported_bom_csv_path": exported_bom_csv_path,
            "exported_bom_json_path": exported_bom_json_path,
            "exported_mass_report_path": exported_mass_report_path,
            "urdf_export": urdf_export,
            "missing_components": build.missing_components,
            "material_warnings": build.material_warnings,
            "has_blocking_errors": build.has_blocking_errors(),
            "diagnostics": build.diagnostics,
            "elapsed_ms": build.elapsed_ms,
        });
        self.last_assembly_build = Some(build);
        ToolResult::ok(payload)
    }

    // -------------------------------------------------------------------------
    // Tool 19: cad_cam_generate
    // -------------------------------------------------------------------------
    fn tool_cam_generate(&self, args: &Value) -> ToolResult {
        if self.last_build.solid.is_none() {
            return ToolResult::err(
                "No valid 3D solid available for CAM toolpath generation",
                json!({}),
            );
        }
        let controller_str = args
            .get("controller")
            .and_then(|v| v.as_str())
            .unwrap_or("fanuc");
        let post = match controller_str.trim().to_ascii_lowercase().as_str() {
            "fanuc" | "iso" | "iso_fanuc" => PostProcessor::IsoFanuc,
            "siemens_840d" | "siemens" | "sinumerik" | "840d" => PostProcessor::Siemens840D,
            "heidenhain" | "heidenhain_tnc" | "tnc" | "tnc640" => PostProcessor::HeidenhainTnc,
            other => {
                return ToolResult::err(
                    format!("Unknown CAM controller '{other}'"),
                    json!({ "valid": ["fanuc", "siemens_840d", "heidenhain"] }),
                );
            }
        };

        let mut cfg = CamConfig {
            post_processor: post,
            ..Default::default()
        };
        if let Some(v) = args.get("stock_allowance_mm").and_then(|v| v.as_f64()) {
            cfg.stock_allowance_mm = v.clamp(0.0, 15.0);
        }
        if let Some(v) = args.get("stepdown_mm").and_then(|v| v.as_f64()) {
            cfg.stepdown_mm = v.clamp(0.5, 25.0);
        }
        if let Some(v) = args.get("stepover_ratio").and_then(|v| v.as_f64()) {
            cfg.stepover_ratio = v.clamp(0.15, 0.85);
        }
        if let Some(v) = args.get("safe_z_mm").and_then(|v| v.as_f64()) {
            cfg.safe_z_mm = v.clamp(5.0, 100.0);
        }
        if let Some(v) = args.get("enable_facing").and_then(|v| v.as_bool()) {
            cfg.enable_facing = v;
        }
        if let Some(v) = args.get("enable_contour_25d").and_then(|v| v.as_bool()) {
            cfg.enable_contour_25d = v;
        }
        if let Some(v) = args.get("enable_drilling").and_then(|v| v.as_bool()) {
            cfg.enable_drilling = v;
        }
        if let Some(v) = args.get("enable_3axis_surface").and_then(|v| v.as_bool()) {
            cfg.enable_3axis_surface = v;
        }
        if let Some(v) = args.get("enable_5axis_indexed").and_then(|v| v.as_bool()) {
            cfg.enable_5axis_indexed = v;
        }
        if let Some(v) = args
            .get("enable_adaptive_trochoidal")
            .and_then(|v| v.as_bool())
        {
            cfg.enable_adaptive_trochoidal = v;
        }

        let resolved_out_path = if let Some(op) = args.get("output_path").and_then(|v| v.as_str()) {
            match self.resolve_sandboxed_output_path(op) {
                Ok(p) => Some(p),
                Err(e) => return ToolResult::err(e, json!({ "output_path": op })),
            }
        } else {
            None
        };

        let expected_identity = compute_cam_build_identity(
            &self.doc,
            self.last_build.solid.as_ref(),
            &self.last_build.mesh,
            &self.last_build.mass_props,
            &cfg,
            self.doc_revision,
        );
        let res = generate_cam_program_with_identity(
            &self.doc,
            self.last_build.solid.as_ref(),
            &self.last_build.mesh,
            &self.last_build.mass_props,
            &cfg,
            self.doc_revision,
        );
        let export_safety = validate_cam_export_safety(&res, Some(&expected_identity));

        let mut output_path: Option<String> = None;
        let mut requested_output_path: Option<String> = None;
        let mut export_blocked_error: Option<String> = None;
        let mut file_written = false;
        let mut bytes_written: usize = 0;

        if let Some(p) = resolved_out_path {
            let p_str = p.to_string_lossy().to_string();
            requested_output_path = Some(p_str.clone());
            if export_safety.export_allowed {
                if let Some(parent) = p.parent() {
                    if !parent.as_os_str().is_empty() {
                        let _ = std::fs::create_dir_all(parent);
                    }
                }
                match write_verified_cam_gcode_file(&p, &res, Some(&expected_identity)) {
                    Ok(written) => {
                        file_written = true;
                        bytes_written = written;
                        output_path = Some(p_str);
                    }
                    Err(e) => {
                        return ToolResult::err(
                            format!("Failed to write G-code file: {e}"),
                            json!({
                                "output_path": p_str,
                                "file_written": false,
                                "export_safety": export_safety,
                            }),
                        );
                    }
                }
            } else {
                // Fail-closed core gate confirms 0 bytes written and leaves any pre-existing
                // sentinel file 100% untouched while keeping diagnostic metadata readable.
                let block_err = write_verified_cam_gcode_file(&p, &res, Some(&expected_identity))
                    .err()
                    .unwrap_or_else(|| {
                        format!(
                            "CAM NC-Export blockiert ({:?}): {}",
                            export_safety.status,
                            export_safety.blocking_reasons.join("; ")
                        )
                    });
                export_blocked_error = Some(block_err);
            }
        }

        let op_specs: [(u8, &str, usize); 5] = [
            (1, "2.5D Facing", 0),
            (2, "2.5D Contour Roughing", 1),
            (3, "Drilling Cycle", 3),
            (4, "3-Axis Surface Finishing", 2),
            (5, "5-Axis 3+2 Indexed", 4),
        ];
        let mut operations = Vec::new();
        for (op_idx, op_name, tool_idx) in op_specs {
            let cut_segs = res
                .segments
                .iter()
                .filter(|s| s.op_index == op_idx && !s.rapid)
                .count();
            let rapid_segs = res
                .segments
                .iter()
                .filter(|s| s.op_index == op_idx && s.rapid)
                .count();
            if cut_segs + rapid_segs > 0 {
                let tool = res.tools.get(tool_idx);
                operations.push(json!({
                    "op_index": op_idx,
                    "name": op_name,
                    "tool_number": tool.map(|t| t.number),
                    "tool_name": tool.map(|t| t.name.as_str()),
                    "diameter_mm": tool.map(|t| t.diameter_mm),
                    "rpm": tool.map(|t| t.rpm),
                    "feed_mm_min": tool.map(|t| t.feed_mm_min),
                    "cut_segments": cut_segs,
                    "rapid_segments": rapid_segs,
                    "total_segments": cut_segs + rapid_segs,
                }));
            }
        }

        let is_unverified_draft = matches!(
            res.safety.verification_status,
            CamVerificationStatus::UnverifiedDraft
        );
        let exportable_gcode = res.exportable_gcode(Some(&expected_identity)).ok();
        let gcode_lines = exportable_gcode.map_or(0, |g| g.lines().count());
        let gcode_bytes = exportable_gcode.map_or(0, str::len);
        let gcode_preview = if args
            .get("include_gcode_preview")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            exportable_gcode.map(|g| g.lines().take(40).collect::<Vec<_>>().join("\n"))
        } else {
            None
        };

        let (
            cam_authoritative_threads,
            cam_inferred_thread_hints,
            cam_authoritative_thread_count,
            cam_inferred_thread_hint_count,
        ) = Self::split_threads_authoritative_vs_inferred(&res.detected_threads);

        ToolResult::ok(json!({
            "ok": export_safety.export_allowed,
            "export_allowed": export_safety.export_allowed,
            "export_safety": export_safety,
            "build_identity": res.build_identity,
            "controller": controller_str,
            "controller_label": post.label(),
            "file_ext": post.file_ext(),
            "is_unverified_draft": is_unverified_draft,
            "verification_status": format!("{:?}", res.safety.verification_status),
            "disclaimer": res.safety.disclaimer,
            "operations": operations,
            "estimated_cycle_time_min": res.estimated_time_min,
            "total_cut_length_mm": res.total_cut_length_mm,
            "total_rapid_length_mm": res.total_rapid_length_mm,
            "total_segments": res.segments.len(),
            "detected_holes": res.detected_holes,
            "detected_threads": res.detected_threads,
            "authoritative_threads": cam_authoritative_threads,
            "authoritative_thread_count": cam_authoritative_thread_count,
            "inferred_thread_hints": cam_inferred_thread_hints,
            "inferred_thread_hint_count": cam_inferred_thread_hint_count,
            "detected_tilted_faces": res.detected_tilted_faces,
            "stock_min_mm": res.stock_min,
            "stock_max_mm": res.stock_max,
            "safety_report": {
                "envelope_checks_passed": res.safety.envelope_checks_passed,
                "travel_violations": res.safety.travel_violations,
                "rapid_collisions": res.safety.rapid_collisions,
                "holder_collisions": res.safety.holder_collisions,
                "fixture_collisions": res.safety.fixture_collisions,
                "gouge_warnings": res.safety.gouge_warnings,
                "unremoved_stock_violations": res.safety.unremoved_stock_violations,
                "controller_modal_errors": res.safety.controller_modal_errors,
                "postprocessor_warnings": res.safety.postprocessor_warnings,
                "nc_syntax_verified_blocks": res.safety.nc_syntax_verified_blocks,
                "nc_syntax_errors": res.safety.nc_syntax_errors,
                "kinematics_5axis": res.safety.kinematics_5axis,
                "tridexel_verification": res.safety.tridexel_verification,
                "removed_volume_cm3": res.safety.removed_volume_cm3,
            },
            "gcode_lines": gcode_lines,
            "gcode_bytes": gcode_bytes,
            "gcode_preview": gcode_preview,
            "file_written": file_written,
            "bytes_written": bytes_written,
            "output_path": output_path,
            "requested_output_path": requested_output_path,
            "export_blocked_error": export_blocked_error,
        }))
    }

    // -------------------------------------------------------------------------
    // Tool 20: cad_drawing_annotate
    // -------------------------------------------------------------------------
    fn tool_drawing_annotate(&mut self, args: &Value) -> ToolResult {
        let mut drw = self
            .last_drawing
            .clone()
            .unwrap_or_else(|| DrawingDocument::for_part(&self.doc));

        if args
            .get("clear_existing")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            drw.manual_dimensions.clear();
            drw.datum_tags.clear();
            drw.gdt_callouts.clear();
            drw.detail_views.clear();
            drw.auxiliary_views.clear();
            drw.offset_sections.clear();
            drw.broken_views.clear();
            drw.weld_symbols.clear();
        }

        if let Some(t) = args.get("title").and_then(|v| v.as_str()) {
            drw.title = t.to_string();
        }
        if let Some(pn) = args.get("part_number").and_then(|v| v.as_str()) {
            drw.part_number = pn.to_string();
        }
        if let Some(rev) = args.get("revision").and_then(|v| v.as_str()) {
            drw.revision = rev.to_string();
        }
        if let Some(sf) = args.get("surface_finish").and_then(|v| v.as_str()) {
            drw.surface_finish = sf.to_string();
        }
        if let Some(gt) = args.get("general_tolerance").and_then(|v| v.as_str()) {
            drw.general_tolerance = gt.to_string();
        }
        if let Some(sz) = args.get("sheet_size").and_then(|v| v.as_str()) {
            match parse_sheet_size(sz) {
                Ok(parsed) => drw.sheet_size = parsed,
                Err(e) => return ToolResult::err(e, json!({ "sheet_size": sz })),
            }
        }
        if let Some(orient) = args.get("orientation").and_then(|v| v.as_str()) {
            match parse_sheet_orientation(orient) {
                Ok(parsed) => drw.orientation = parsed,
                Err(e) => return ToolResult::err(e, json!({ "orientation": orient })),
            }
        }
        if let Some(ht) = args.get("show_hole_table").and_then(|v| v.as_bool()) {
            drw.show_hole_table = ht;
        }
        if let Some(sc) = args.get("show_centerlines").and_then(|v| v.as_bool()) {
            drw.show_centerlines = sc;
        }
        let mut added_details = 0usize;
        if let Some(dv_arr) = args.get("detail_views").and_then(|v| v.as_array()) {
            match parse_detail_views(dv_arr) {
                Ok(parsed) => {
                    added_details = parsed.len();
                    drw.detail_views.extend(parsed);
                }
                Err(e) => return ToolResult::err(e, json!({})),
            }
        }
        let mut added_aux = 0usize;
        if let Some(av_arr) = args.get("auxiliary_views").and_then(|v| v.as_array()) {
            match parse_auxiliary_views(av_arr) {
                Ok(parsed) => {
                    added_aux = parsed.len();
                    drw.auxiliary_views.extend(parsed);
                }
                Err(e) => return ToolResult::err(e, json!({})),
            }
        }
        if let Some(os_arr) = args.get("offset_sections").and_then(|v| v.as_array()) {
            if os_arr.len() > 256 {
                return ToolResult::err("offset_sections exceeds safe limit (256)", json!({}));
            }
            for (idx, item) in os_arr.iter().enumerate() {
                let label = item
                    .get("label")
                    .and_then(|v| v.as_str())
                    .map(String::from)
                    .unwrap_or_else(|| format!("S{}", idx + 1));
                let axis = item
                    .get("axis")
                    .and_then(|v| v.as_str())
                    .unwrap_or("Z")
                    .to_string();
                let step_offsets_mm: Vec<f64> = item
                    .get("step_offsets_mm")
                    .and_then(|v| v.as_array())
                    .map(|arr| {
                        arr.iter()
                            .filter_map(|x| x.as_f64())
                            .filter(|v| v.is_finite())
                            .collect()
                    })
                    .unwrap_or_default();
                if step_offsets_mm.is_empty() || step_offsets_mm.len() > 64 {
                    return ToolResult::err(
                        format!("offset_sections[{idx}] requires 1..=64 finite 'step_offsets_mm'"),
                        json!({}),
                    );
                }
                drw.offset_sections
                    .push(hainbuch_core::drawing::OffsetSectionSpec {
                        label,
                        step_offsets_mm,
                        axis,
                    });
            }
        }
        if let Some(bv_arr) = args.get("broken_views").and_then(|v| v.as_array()) {
            if bv_arr.len() > 256 {
                return ToolResult::err("broken_views exceeds safe limit (256)", json!({}));
            }
            for (idx, item) in bv_arr.iter().enumerate() {
                let view_name = item
                    .get("view_name")
                    .and_then(|v| v.as_str())
                    .unwrap_or("front")
                    .to_string();
                let axis = item
                    .get("axis")
                    .and_then(|v| v.as_str())
                    .unwrap_or("X")
                    .to_string();
                let (Some(start), Some(end)) = (
                    item.get("break_start_mm").and_then(|v| v.as_f64()),
                    item.get("break_end_mm").and_then(|v| v.as_f64()),
                ) else {
                    return ToolResult::err(
                        format!(
                            "broken_views[{idx}] requires numeric 'break_start_mm' and 'break_end_mm'"
                        ),
                        json!({}),
                    );
                };
                let visual_gap_mm = item
                    .get("visual_gap_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(6.0);
                if !start.is_finite()
                    || !end.is_finite()
                    || start >= end
                    || !visual_gap_mm.is_finite()
                    || visual_gap_mm <= 0.0
                {
                    return ToolResult::err(
                        format!("broken_views[{idx}] requires finite break_start_mm < break_end_mm and visual_gap_mm > 0"),
                        json!({}),
                    );
                }
                drw.broken_views
                    .push(hainbuch_core::drawing::BrokenViewSpec {
                        view_name,
                        axis,
                        break_start_mm: start,
                        break_end_mm: end,
                        visual_gap_mm,
                    });
            }
        }

        let mut added_dims = 0usize;
        if let Some(dims) = args.get("manual_dimensions").and_then(|v| v.as_array()) {
            if dims.len() > 256 {
                return ToolResult::err("manual_dimensions exceeds safe limit (256)", json!({}));
            }
            let base_id = drw
                .manual_dimensions
                .iter()
                .map(|m| m.id)
                .max()
                .unwrap_or(0)
                + 1;
            for (idx, d) in dims.iter().enumerate() {
                let next_id = base_id.saturating_add(idx as u32);
                let kind_str = d.get("kind").and_then(|v| v.as_str()).unwrap_or("linear");
                let kind = match kind_str.to_ascii_lowercase().as_str() {
                    "linear" => ManualDimensionKind::Linear,
                    "diameter" | "dia" => ManualDimensionKind::Diameter,
                    "radius" | "rad" => ManualDimensionKind::Radius,
                    "angle" => ManualDimensionKind::Angle,
                    other => {
                        return ToolResult::err(
                            format!("manual_dimensions[{idx}]: unknown kind '{other}'"),
                            json!({ "valid": ["linear", "diameter", "radius", "angle"] }),
                        );
                    }
                };
                let (Some(x1), Some(y1), Some(x2), Some(y2)) = (
                    d.get("x1_mm").and_then(|v| v.as_f64()),
                    d.get("y1_mm").and_then(|v| v.as_f64()),
                    d.get("x2_mm").and_then(|v| v.as_f64()),
                    d.get("y2_mm").and_then(|v| v.as_f64()),
                ) else {
                    return ToolResult::err(
                        format!(
                            "manual_dimensions[{idx}] requires numeric x1_mm, y1_mm, x2_mm, y2_mm"
                        ),
                        json!({}),
                    );
                };
                if !x1.is_finite() || !y1.is_finite() || !x2.is_finite() || !y2.is_finite() {
                    return ToolResult::err(
                        format!("manual_dimensions[{idx}] coordinates must be finite"),
                        json!({}),
                    );
                }
                let text_x = d
                    .get("text_x_mm")
                    .and_then(|v| v.as_f64())
                    .filter(|v| v.is_finite())
                    .unwrap_or(0.5 * (x1 + x2));
                let text_y = d
                    .get("text_y_mm")
                    .and_then(|v| v.as_f64())
                    .filter(|v| v.is_finite())
                    .unwrap_or(0.5 * (y1 + y2) - 4.0);
                let value_text = d
                    .get("value_text")
                    .and_then(|v| v.as_str())
                    .map(String::from)
                    .unwrap_or_else(|| format!("{:.2}", (x2 - x1).hypot(y2 - y1)));
                let tolerance_fit = d
                    .get("tolerance_fit")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                let associative = if let Some(a) = d.get("associative") {
                    if a.is_null() {
                        None
                    } else if let Some(kind_str) = a.get("kind").and_then(|v| v.as_str()) {
                        let view_name = a
                            .get("view_name")
                            .and_then(|v| v.as_str())
                            .unwrap_or("front")
                            .to_string();
                        match kind_str.to_ascii_lowercase().as_str() {
                            "bbox_span" => {
                                Some(hainbuch_core::drawing::AssociativeDimTarget::BboxSpan {
                                    view_name,
                                    axis: a
                                        .get("axis")
                                        .and_then(|v| v.as_str())
                                        .unwrap_or("X")
                                        .to_string(),
                                })
                            }
                            "cylinder_diameter" => match parse_opt_strict_u32(a, "face_id") {
                                Ok(Some(fid)) => Some(
                                    hainbuch_core::drawing::AssociativeDimTarget::CylinderDiameter {
                                        view_name,
                                        face_id: fid,
                                        tnp_face_key: None,
                                    },
                                ),
                                Ok(None) => None,
                                Err(e) => return ToolResult::err(e, json!({})),
                            },
                            "face_to_face" => {
                                let fa = match parse_opt_strict_u32(a, "face_a_id") {
                                    Ok(v) => v,
                                    Err(e) => return ToolResult::err(e, json!({})),
                                };
                                let fb = match parse_opt_strict_u32(a, "face_b_id") {
                                    Ok(v) => v,
                                    Err(e) => return ToolResult::err(e, json!({})),
                                };
                                match (fa, fb) {
                                    (Some(face_a_id), Some(face_b_id)) => Some(
                                        hainbuch_core::drawing::AssociativeDimTarget::FaceToFaceDistance {
                                            view_name,
                                            face_a_id,
                                            face_b_id,
                                            tnp_face_a: None,
                                            tnp_face_b: None,
                                        },
                                    ),
                                    _ => None,
                                }
                            }
                            _ => None,
                        }
                    } else {
                        None
                    }
                } else {
                    None
                };
                drw.manual_dimensions.push(ManualDimension {
                    id: next_id,
                    kind,
                    x1_mm: x1,
                    y1_mm: y1,
                    x2_mm: x2,
                    y2_mm: y2,
                    text_x_mm: text_x,
                    text_y_mm: text_y,
                    value_text,
                    tolerance_fit,
                    tnp_face_key: None,
                    associative,
                    orphaned: false,
                });
                added_dims += 1;
            }
        }

        if let Some(welds) = args.get("weld_symbols").and_then(|v| v.as_array()) {
            if welds.len() > 256 {
                return ToolResult::err("weld_symbols exceeds safe limit (256)", json!({}));
            }
            for (idx, w) in welds.iter().enumerate() {
                let kind = match w
                    .get("kind")
                    .and_then(|v| v.as_str())
                    .unwrap_or("fillet")
                    .to_ascii_lowercase()
                    .as_str()
                {
                    "fillet" | "kehlnaht" => hainbuch_core::drawing::WeldSymbolKind::Fillet,
                    "v_groove" | "v" => hainbuch_core::drawing::WeldSymbolKind::VGroove,
                    "bevel" | "hv" => hainbuch_core::drawing::WeldSymbolKind::Bevel,
                    "u_groove" | "u" => hainbuch_core::drawing::WeldSymbolKind::UGroove,
                    "plug_slot" | "plug" => hainbuch_core::drawing::WeldSymbolKind::PlugSlot,
                    "seam" => hainbuch_core::drawing::WeldSymbolKind::Seam,
                    other => {
                        return ToolResult::err(
                            format!("weld_symbols[{idx}]: unknown weld kind '{other}'"),
                            json!({}),
                        );
                    }
                };
                let size_mm = w.get("size_mm").and_then(|v| v.as_f64()).unwrap_or(4.0);
                if !size_mm.is_finite() || size_mm <= 0.0 || size_mm > 500.0 {
                    return ToolResult::err(
                        format!("weld_symbols[{idx}]: size_mm must be finite and in (0, 500]"),
                        json!({}),
                    );
                }
                let size_prefix = w
                    .get("size_prefix")
                    .and_then(|v| v.as_str())
                    .unwrap_or("a")
                    .to_string();
                let length_mm = w.get("length_mm").and_then(|v| v.as_f64());
                if let Some(l) = length_mm {
                    if !l.is_finite() || l <= 0.0 {
                        return ToolResult::err(
                            format!("weld_symbols[{idx}]: length_mm must be finite and > 0"),
                            json!({}),
                        );
                    }
                }
                let all_around = w
                    .get("all_around")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let field_weld = w
                    .get("field_weld")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let other_side = w
                    .get("other_side")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let process_iso4063 = w
                    .get("process_iso4063")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                let arrow_x_mm = w.get("arrow_x_mm").and_then(|v| v.as_f64()).unwrap_or(80.0);
                let arrow_y_mm = w.get("arrow_y_mm").and_then(|v| v.as_f64()).unwrap_or(80.0);
                let ref_x_mm = w
                    .get("ref_x_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(arrow_x_mm + 16.0);
                let ref_y_mm = w
                    .get("ref_y_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(arrow_y_mm - 12.0);
                if !arrow_x_mm.is_finite()
                    || !arrow_y_mm.is_finite()
                    || !ref_x_mm.is_finite()
                    || !ref_y_mm.is_finite()
                {
                    return ToolResult::err(
                        format!("weld_symbols[{idx}]: arrow/ref coordinates must be finite"),
                        json!({}),
                    );
                }
                drw.weld_symbols
                    .push(hainbuch_core::drawing::WeldSymbolCallout {
                        kind,
                        size_mm,
                        size_prefix,
                        length_mm,
                        all_around,
                        field_weld,
                        other_side,
                        process_iso4063,
                        arrow_x_mm,
                        arrow_y_mm,
                        ref_x_mm,
                        ref_y_mm,
                    });
            }
        }

        let mut added_datums = 0usize;
        if let Some(tags) = args.get("datum_tags").and_then(|v| v.as_array()) {
            if tags.len() > 256 {
                return ToolResult::err("datum_tags exceeds safe limit (256)", json!({}));
            }
            for (idx, t) in tags.iter().enumerate() {
                let Some(letter) = t.get("letter").and_then(|v| v.as_str()) else {
                    return ToolResult::err(
                        format!("datum_tags[{idx}] requires 'letter'"),
                        json!({}),
                    );
                };
                let trimmed = letter.trim().to_uppercase();
                if trimmed.is_empty() || trimmed.len() > 8 {
                    return ToolResult::err(
                        format!("datum_tags[{idx}] 'letter' must be 1..=8 non-whitespace chars"),
                        json!({}),
                    );
                }
                let (Some(x), Some(y)) = (
                    t.get("x_mm").and_then(|v| v.as_f64()),
                    t.get("y_mm").and_then(|v| v.as_f64()),
                ) else {
                    return ToolResult::err(
                        format!("datum_tags[{idx}] requires numeric 'x_mm' and 'y_mm'"),
                        json!({}),
                    );
                };
                if !x.is_finite() || !y.is_finite() {
                    return ToolResult::err(
                        format!("datum_tags[{idx}] x_mm and y_mm must be finite"),
                        json!({}),
                    );
                }
                let target_face_id = t
                    .get("face_id")
                    .and_then(|v| v.as_u64())
                    .and_then(|v| u32::try_from(v).ok())
                    .filter(|&id| id > 0);
                let tnp_face_key = target_face_id.and_then(|fid| {
                    self.last_build
                        .tnp_registry
                        .face_id_to_key
                        .get(&fid)
                        .cloned()
                });
                let target_face_signature = target_face_id.and_then(|fid| {
                    self.last_build
                        .mesh
                        .faces
                        .iter()
                        .find(|f| f.id == fid)
                        .map(hainbuch_core::FaceSignature::from)
                });
                drw.datum_tags.push(DatumTag {
                    letter: trimmed,
                    x_mm: x,
                    y_mm: y,
                    target_face_id,
                    tnp_face_key,
                    target_face_signature,
                });
                added_datums += 1;
            }
        }

        let mut added_gdt = 0usize;
        if let Some(gdts) = args.get("gdt_callouts").and_then(|v| v.as_array()) {
            if gdts.len() > 256 {
                return ToolResult::err("gdt_callouts exceeds safe limit (256)", json!({}));
            }
            for (idx, g) in gdts.iter().enumerate() {
                let sym_str = g
                    .get("symbol")
                    .and_then(|v| v.as_str())
                    .unwrap_or("flatness");
                let symbol = match parse_gdt_symbol(sym_str) {
                    Ok(s) => s,
                    Err(e) => {
                        return ToolResult::err(
                            format!("gdt_callouts[{idx}]: {e}"),
                            json!({ "valid": [
                                "straightness", "flatness", "circularity", "cylindricity",
                                "profile_line", "profile_surface", "parallelism",
                                "perpendicularity", "angularity", "position",
                                "concentricity", "runout"
                            ] }),
                        );
                    }
                };
                let Some(tol) = g.get("tolerance_mm").and_then(|v| v.as_f64()) else {
                    return ToolResult::err(
                        format!("gdt_callouts[{idx}] requires numeric 'tolerance_mm'"),
                        json!({}),
                    );
                };
                if !tol.is_finite() || tol <= 0.0 {
                    return ToolResult::err(
                        format!("gdt_callouts[{idx}]: tolerance_mm must be finite and > 0"),
                        json!({}),
                    );
                }
                let datum = g
                    .get("datum")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .trim()
                    .to_uppercase();
                let note = g
                    .get("note")
                    .and_then(|v| v.as_str())
                    .unwrap_or("")
                    .to_string();
                let target_face_id = g
                    .get("face_id")
                    .and_then(|v| v.as_u64())
                    .and_then(|v| u32::try_from(v).ok())
                    .filter(|&id| id > 0);
                let tnp_face_key = target_face_id.and_then(|fid| {
                    self.last_build
                        .tnp_registry
                        .face_id_to_key
                        .get(&fid)
                        .cloned()
                });
                let target_face_signature = target_face_id.and_then(|fid| {
                    self.last_build
                        .mesh
                        .faces
                        .iter()
                        .find(|f| f.id == fid)
                        .map(hainbuch_core::FaceSignature::from)
                });
                drw.gdt_callouts.push(GdtCallout {
                    symbol,
                    tolerance_mm: tol,
                    datum,
                    note,
                    target_face_id,
                    tnp_face_key,
                    target_face_signature,
                });
                added_gdt += 1;
            }
        }

        let model_fp = self.model_fingerprint().unwrap_or_default();
        let drawing_fp = compute_drawing_fingerprint(&drw, &model_fp);
        let invalidation_reason = drw.approval_invalidation_reason(&model_fp);
        let is_approved = invalidation_reason.is_none();
        let pmi_partition = partition_model_vs_drawing_pmi(&self.doc, &drw);

        let orientation_str = match drw.orientation {
            SheetOrientation::Landscape => "landscape",
            SheetOrientation::Portrait => "portrait",
        };
        let payload = json!({
            "ok": true,
            "title": drw.title,
            "part_number": drw.part_number,
            "revision": drw.revision,
            "sheet_size": format!("{:?}", drw.sheet_size),
            "sheet_size_code": drw.sheet_size.format_code(),
            "orientation": orientation_str,
            "show_hole_table": drw.show_hole_table,
            "surface_finish": drw.surface_finish,
            "general_tolerance": drw.general_tolerance,
            "added": {
                "manual_dimensions": added_dims,
                "datum_tags": added_datums,
                "gdt_callouts": added_gdt,
                "detail_views": added_details,
                "auxiliary_views": added_aux,
            },
            "manual_dimensions_count": drw.manual_dimensions.len(),
            "datum_tags_count": drw.datum_tags.len(),
            "gdt_callouts_count": drw.gdt_callouts.len(),
            "model_pmi_gdt_count": pmi_partition.model_pmi_gdt_count,
            "drawing_only_gdt_count": pmi_partition.drawing_only_gdt_count,
            "deduplicated_total_gdt_count": pmi_partition.deduplicated_total_gdt_count,
            "detail_views_count": drw.detail_views.len(),
            "auxiliary_views_count": drw.auxiliary_views.len(),
            "manual_dimensions": drw.manual_dimensions,
            "datum_tags": drw.datum_tags,
            "gdt_callouts": drw.gdt_callouts,
            "detail_views": drw.detail_views,
            "auxiliary_views": drw.auxiliary_views,
            "model_fingerprint_sha256": model_fp,
            "drawing_fingerprint_sha256": drawing_fp,
            "is_approved": is_approved,
            "is_draft_unapproved": !is_approved,
            "approval_invalidation_reason": invalidation_reason,
        });
        self.last_drawing = Some(drw);
        if added_gdt > 0 && self.verification_gate_engaged {
            self.verified_model_binding = None;
            self.last_verification_invalidation_reason = Some(
                "DrawingOnly GD&T annotations modified via cad_drawing_annotate after verification — re-verify before release"
                    .to_string(),
            );
        }
        ToolResult::ok(payload)
    }

    // -------------------------------------------------------------------------
    // Tool 15: cad_export
    // -------------------------------------------------------------------------
    fn tool_export(&mut self, args: &Value) -> ToolResult {
        let _ = self.reconcile_linked_sources_live("cad_export:linked_source_drift");
        let Some(out_path) = args
            .get("output_path")
            .or_else(|| args.get("path"))
            .and_then(|v| v.as_str())
        else {
            return ToolResult::err("Missing required 'output_path'", json!({}));
        };
        let p = match self.resolve_sandboxed_output_path(out_path) {
            Ok(p) => p,
            Err(e) => return ToolResult::err(e, json!({ "output_path": out_path })),
        };
        let format = match args.get("format") {
            None | Some(Value::Null) => p
                .extension()
                .and_then(|s| s.to_str())
                .unwrap_or("")
                .trim()
                .to_ascii_lowercase(),
            Some(v) => {
                let Some(s) = v.as_str() else {
                    return ToolResult::err(
                        "'format' must be a string (step|step_ap242|iges|stl|3mf|brep|obj|gltf)",
                        json!({ "output_path": out_path, "file_written": false, "bytes_written": 0 }),
                    );
                };
                s.trim().to_ascii_lowercase()
            }
        };

        // Fail closed on format-vs-extension conflict BEFORE creating any directory or touching/truncating any file!
        let canonical_format = match validate_export_format_extension(&format, &p) {
            Ok(fmt) => fmt,
            Err(e) => {
                return ToolResult::err(
                    e,
                    json!({
                        "format": format,
                        "output_path": out_path,
                        "file_written": false,
                        "bytes_written": 0,
                    }),
                );
            }
        };
        if !matches!(
            canonical_format,
            CanonicalExportFormat::Step
                | CanonicalExportFormat::StepAp242
                | CanonicalExportFormat::Stl
                | CanonicalExportFormat::Iges
                | CanonicalExportFormat::ThreeMf
                | CanonicalExportFormat::Brep
                | CanonicalExportFormat::Obj
                | CanonicalExportFormat::Gltf
        ) {
            return ToolResult::err(
                format!(
                    "Unsupported export format '{format}' for cad_export (supported: step|step_ap242|iges|stl|3mf|brep|obj|gltf)"
                ),
                json!({
                    "format": format,
                    "output_path": out_path,
                    "file_written": false,
                    "bytes_written": 0,
                }),
            );
        }

        if canonical_format == CanonicalExportFormat::StepAp242 {
            let pmi_candidate = p.with_extension("pmi.json");
            let Some(pmi_str) = pmi_candidate.to_str() else {
                return ToolResult::err(
                    "Invalid non-UTF-8 STEP AP242 PMI sidecar path",
                    json!({ "output_path": out_path }),
                );
            };
            if let Err(e) = self.resolve_sandboxed_output_path(pmi_str) {
                return ToolResult::err(
                    e,
                    json!({ "output_path": out_path, "pmi_sidecar_path": pmi_str }),
                );
            }
            if std::fs::symlink_metadata(&pmi_candidate).is_ok_and(|m| m.file_type().is_symlink()) {
                return ToolResult::err(
                    format!(
                        "STEP AP242 PMI sidecar target '{}' cannot be a symlink",
                        pmi_candidate.display()
                    ),
                    json!({ "output_path": out_path, "pmi_sidecar_path": pmi_str }),
                );
            }
            let raw_pmi_candidate = Path::new(out_path).with_extension("pmi.json");
            if raw_pmi_candidate != pmi_candidate {
                if let Some(raw_pmi_str) = raw_pmi_candidate.to_str() {
                    if let Err(e) = self.resolve_sandboxed_output_path(raw_pmi_str) {
                        return ToolResult::err(
                            e,
                            json!({ "output_path": out_path, "pmi_sidecar_path": raw_pmi_str }),
                        );
                    }
                }
            }
        }

        if canonical_format == CanonicalExportFormat::Step
            && self.last_assembly.is_some()
            && self.last_assembly_build.is_some()
        {
            if let Some(ref asm) = self.last_assembly {
                let needs_full_solve = self
                    .last_assembly_build
                    .as_ref()
                    .is_some_and(|b| b.component_parts.is_empty() && !asm.components.is_empty());
                if needs_full_solve {
                    self.last_assembly_build = Some(asm.solve_and_build(self.deflection));
                }
            }
            if let (Some(ref asm_build), Some(ref asm)) =
                (&self.last_assembly_build, &self.last_assembly)
            {
                if let Some(parent) = p.parent() {
                    if !parent.as_os_str().is_empty() {
                        let _ = std::fs::create_dir_all(parent);
                    }
                }
                return match asm_build.export_assembly_step(&p, &asm.name) {
                    Ok(()) => {
                        let size = std::fs::metadata(&p).map(|m| m.len()).unwrap_or(0);
                        ToolResult::ok(json!({
                            "ok": true,
                            "format": "step",
                            "output_path": p.to_string_lossy(),
                            "bytes_written": size,
                            "assembly_name": asm.name,
                            "component_count": asm_build.component_parts.len(),
                            "all_materials_verified": asm_build.all_materials_verified,
                            "unverified_material_components": asm_build.unverified_material_components,
                            "verified_total_mass_grams": asm_build.verified_total_mass_grams,
                            "verified_mass_kg": asm_build.verified_total_mass_grams.map(|g| g / 1000.0),
                            "has_material_source_drift": asm_build.has_any_material_source_drift(),
                        }))
                    }
                    Err(e) => {
                        ToolResult::err(format!("Assembly STEP export failed: {e}"), json!({}))
                    }
                };
            }
        }

        if canonical_format == CanonicalExportFormat::Stl
            && (self.active_target_is_assembly || self.last_build.solid.is_none())
            && self.last_assembly.is_some()
            && self.last_assembly_build.is_some()
        {
            if let Some(ref asm) = self.last_assembly {
                let needs_full_solve = self
                    .last_assembly_build
                    .as_ref()
                    .is_some_and(|b| b.compound_solid.is_none() && !asm.components.is_empty());
                if needs_full_solve {
                    self.last_assembly_build = Some(asm.solve_and_build(self.deflection));
                }
            }
            if let (Some(ref asm_build), Some(ref asm)) =
                (&self.last_assembly_build, &self.last_assembly)
            {
                let Some(ref compound) = asm_build.compound_solid else {
                    return ToolResult::err(
                        "Assembly STL export failed: assembly produced no compound geometry",
                        json!({ "assembly_name": asm.name }),
                    );
                };
                if let Some(parent) = p.parent() {
                    if !parent.as_os_str().is_empty() {
                        let _ = std::fs::create_dir_all(parent);
                    }
                }
                let defl = args
                    .get("deflection_mm")
                    .or_else(|| args.get("deflection"))
                    .and_then(|v| v.as_f64())
                    .filter(|v| v.is_finite())
                    .unwrap_or(0.1)
                    .clamp(0.005, 5.0);
                return match compound.export_stl(&p, defl) {
                    Ok(()) => {
                        let size = std::fs::metadata(&p).map(|m| m.len()).unwrap_or(0);
                        ToolResult::ok(json!({
                            "ok": true,
                            "format": "stl",
                            "output_path": p.to_string_lossy(),
                            "bytes_written": size,
                            "assembly_name": asm.name,
                            "component_count": asm_build.component_parts.len(),
                            "all_materials_verified": asm_build.all_materials_verified,
                            "unverified_material_components": asm_build.unverified_material_components,
                            "verified_total_mass_grams": asm_build.verified_total_mass_grams,
                            "verified_mass_kg": asm_build.verified_total_mass_grams.map(|g| g / 1000.0),
                            "has_material_source_drift": asm_build.has_any_material_source_drift(),
                        }))
                    }
                    Err(e) => {
                        ToolResult::err(format!("Assembly STL export failed: {e}"), json!({}))
                    }
                };
            }
        }

        let Some(ref solid) = self.last_build.solid else {
            return ToolResult::err("No valid 3D solid available to export", json!({}));
        };

        if let Some(parent) = p.parent() {
            if !parent.as_os_str().is_empty() {
                let _ = std::fs::create_dir_all(parent);
            }
        }

        if canonical_format == CanonicalExportFormat::ThreeMf {
            let defl = args
                .get("deflection_mm")
                .or_else(|| args.get("deflection"))
                .and_then(|v| v.as_f64())
                .filter(|v| v.is_finite())
                .unwrap_or(0.1)
                .clamp(0.005, 5.0);
            let mesh_3mf = solid.tessellate(defl, 0.25);
            return match hainbuch_core::export_3mf::export_mesh_3mf(
                &mesh_3mf,
                self.doc.material,
                &self.doc.name,
                &p,
            ) {
                Ok(rep) => ToolResult::ok(json!({
                    "ok": true,
                    "format": "3mf",
                    "output_path": rep.path,
                    "bytes_written": rep.archive_bytes,
                    "vertex_count": rep.vertex_count,
                    "triangle_count": rep.triangle_count,
                    "material_name": if self.doc.has_verified_material() {
                        rep.material_name
                    } else {
                        self.doc.material_display_name().to_string()
                    },
                    "material_status": self.doc.material_status,
                    "verified_mass_kg": self.doc.verified_mass_kg(&self.last_build),
                    "color_hex": rep.color_hex,
                    "model_fingerprint_sha256": self.model_fingerprint(),
                    "mass_properties": Self::mass_props_json(&self.last_build),
                })),
                Err(e) => ToolResult::err(format!("3MF export failed: {e}"), json!({})),
            };
        }

        if canonical_format == CanonicalExportFormat::StepAp242 {
            let mut drw_cfg = self
                .last_drawing
                .clone()
                .unwrap_or_else(|| DrawingDocument::for_part(&self.doc));
            // Keep hydrated document PMI synchronized into drawing config when no custom drawing
            // annotations overrode them, so imported STEP AP242 PMI flows end-to-end into export.
            if drw_cfg.datum_tags.is_empty() && !self.doc.pmi_datums.is_empty() {
                drw_cfg.datum_tags = self.doc.pmi_datums.clone();
            }
            if drw_cfg.gdt_callouts.is_empty() && !self.doc.pmi_gdt.is_empty() {
                drw_cfg.gdt_callouts = self.doc.pmi_gdt.clone();
            }
            let drw_out = generate_drawing(
                &self.doc,
                solid,
                &self.last_build.mesh,
                &self.last_build.mass_props,
                self.last_build.mass_grams,
                &drw_cfg,
            );
            let strict_pmi = args
                .get("strict_pmi_bindings")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            let allow_lossy = args
                .get("allow_lossy_pmi_export")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            let fidelity_policy = if allow_lossy {
                hainbuch_core::drawing::StepAp242ExportFidelityPolicy::ExploratoryAllowLoss
            } else {
                hainbuch_core::drawing::StepAp242ExportFidelityPolicy::StrictLossless
            };
            return match hainbuch_core::drawing::export_document_step_ap242_with_fidelity(
                &self.doc,
                solid,
                &drw_out,
                &p,
                Some(&self.last_build.tnp_registry),
                strict_pmi,
                fidelity_policy,
            ) {
                Ok(pmi_rep) => {
                    let size = std::fs::metadata(&p).map(|m| m.len()).unwrap_or(0);
                    let pmi_json_path = p.with_extension("pmi.json");
                    ToolResult::ok(json!({
                        "ok": true,
                        "format": "step_ap242",
                        "schema": "AP242DIS",
                        "output_path": p.to_string_lossy(),
                        "pmi_sidecar_path": pmi_json_path.to_string_lossy(),
                        "bytes_written": size,
                        "material_status": self.doc.material_status,
                        "material_display_name": self.doc.material_display_name(),
                        "verified_mass_kg": self.doc.verified_mass_kg(&self.last_build),
                        "semantic_material_injected": self.doc.has_verified_material(),
                        "fidelity_policy": pmi_rep.semantic_loss_report.policy,
                        "is_lossless_pmi": pmi_rep.semantic_loss_report.is_lossless,
                        "semantic_loss_report": pmi_rep.semantic_loss_report,
                        "bound_datum_count": pmi_rep.bound_datum_count,
                        "bound_gdt_count": pmi_rep.bound_gdt_count,
                        "bound_gdt_modifier_count": pmi_rep.bound_gdt_modifier_count,
                        "bound_dimension_count": pmi_rep.bound_dimension_count,
                        "unbound_pmi_count": pmi_rep.unbound_count,
                        "pmi_bindings": pmi_rep.bindings,
                        "pmi_warnings": pmi_rep.warnings,
                        "detected_threads": drw_out.detected_threads,
                        "heuristic_thread_hints": drw_out.heuristic_thread_hints,
                        "pmi_partition": drw_out.pmi_partition,
                        "model_fingerprint_sha256": self.model_fingerprint(),
                        "mass_properties": Self::mass_props_json(&self.last_build),
                    }))
                }
                Err(e) => {
                    let loss_rep = hainbuch_core::drawing::evaluate_document_step_ap242_fidelity(
                        &self.doc,
                        solid,
                        &drw_out,
                        Some(&self.last_build.tnp_registry),
                        strict_pmi,
                        fidelity_policy,
                    );
                    ToolResult::err(
                        format!("STEP AP242 PMI export failed: {e}"),
                        json!({
                            "format": "step_ap242",
                            "fidelity_policy": fidelity_policy,
                            "is_lossless_pmi": loss_rep.is_lossless,
                            "semantic_loss_report": loss_rep,
                            "file_written": false,
                            "hint": "Set allow_lossy_pmi_export=true only for conscious exploratory (non-release) export."
                        }),
                    )
                }
            };
        }

        if canonical_format == CanonicalExportFormat::Step {
            return match export_step_with_semantic_material(&self.doc, solid, &p) {
                Ok(rep) => {
                    let size = std::fs::metadata(&p).map(|m| m.len()).unwrap_or(0);
                    let loss_report = assess_neutral_export_loss(&self.doc, canonical_format);
                    ToolResult::ok(json!({
                        "ok": true,
                        "format": "step",
                        "output_path": p.to_string_lossy(),
                        "bytes_written": size,
                        "step_sha256": rep.step_sha256,
                        "caxif_gvp_injected": rep.caxif_gvp_injected,
                        "semantic_material_injected": rep.semantic_material_injected,
                        "material_status": rep.material_status,
                        "material_display_name": self.doc.material_display_name(),
                        "exported_material": rep.exported_material.map(|m| format!("{m:?}")),
                        "exported_density_g_cm3": rep.exported_density_g_cm3,
                        "verified_mass_kg": self.doc.verified_mass_kg(&self.last_build),
                        "model_fingerprint_sha256": self.model_fingerprint(),
                        "mass_properties": Self::mass_props_json(&self.last_build),
                        "lossy_neutral_format": loss_report.lossy_neutral_format,
                        "original_feature_count": loss_report.original_feature_count,
                        "resulting_feature_count": loss_report.resulting_feature_count,
                        "dropped_parametric_features": loss_report.dropped_parametric_features,
                        "warnings": loss_report.warnings,
                        "interchange_loss_report": loss_report,
                    }))
                }
                Err(e) => ToolResult::err(
                    format!("Export failed: {e}"),
                    json!({ "format": "step", "output_path": out_path, "file_written": false }),
                ),
            };
        }

        let res = match canonical_format {
            CanonicalExportFormat::Stl => {
                let defl = args
                    .get("deflection_mm")
                    .or_else(|| args.get("deflection"))
                    .and_then(|v| v.as_f64())
                    .filter(|v| v.is_finite())
                    .unwrap_or(0.1)
                    .clamp(0.005, 5.0);
                solid.export_stl(&p, defl)
            }
            CanonicalExportFormat::Iges => solid.export_iges(&p),
            CanonicalExportFormat::Brep => solid.export_brep(&p),
            CanonicalExportFormat::Obj => {
                if let Some(d) = args
                    .get("deflection_mm")
                    .or_else(|| args.get("deflection"))
                    .and_then(|v| v.as_f64())
                    .filter(|v| v.is_finite())
                {
                    solid.export_obj_with_deflection(&p, d.clamp(0.005, 2.0))
                } else {
                    solid.export_obj(&p)
                }
            }
            CanonicalExportFormat::Gltf => {
                if let Some(d) = args
                    .get("deflection_mm")
                    .or_else(|| args.get("deflection"))
                    .and_then(|v| v.as_f64())
                    .filter(|v| v.is_finite())
                {
                    solid.export_gltf_with_deflection(&p, d.clamp(0.005, 2.0))
                } else {
                    solid.export_gltf(&p)
                }
            }
            _ => {
                return ToolResult::err(
                    format!("Unsupported export format '{format}' (step|step_ap242|iges|stl|3mf|brep|obj|gltf)"),
                    json!({ "format": format, "file_written": false, "bytes_written": 0 }),
                );
            }
        };

        match res {
            Ok(()) => {
                let size = std::fs::metadata(&p).map(|m| m.len()).unwrap_or(0);
                let loss_report = assess_neutral_export_loss(&self.doc, canonical_format);
                ToolResult::ok(json!({
                    "ok": true,
                    "format": canonical_format.as_str(),
                    "output_path": p.to_string_lossy(),
                    "bytes_written": size,
                    "material_status": self.doc.material_status,
                    "verified_mass_kg": self.doc.verified_mass_kg(&self.last_build),
                    "model_fingerprint_sha256": self.model_fingerprint(),
                    "mass_properties": Self::mass_props_json(&self.last_build),
                    "lossy_neutral_format": loss_report.lossy_neutral_format,
                    "preserves_parametric_features": loss_report.preserves_parametric_features,
                    "preserves_analytic_surfaces": loss_report.preserves_analytic_surfaces,
                    "preserves_threads_and_pmi": loss_report.preserves_threads_and_pmi,
                    "preserves_material": loss_report.preserves_material,
                    "original_feature_count": loss_report.original_feature_count,
                    "resulting_feature_count": loss_report.resulting_feature_count,
                    "dropped_parametric_features": loss_report.dropped_parametric_features,
                    "dropped_sketches_count": loss_report.dropped_sketches_count,
                    "dropped_hole_features_count": loss_report.dropped_hole_features_count,
                    "dropped_thread_features_count": loss_report.dropped_thread_features_count,
                    "dropped_pmi_count": loss_report.dropped_pmi_count,
                    "lost_capabilities": loss_report.lost_capabilities,
                    "warnings": loss_report.warnings,
                    "interchange_loss_report": loss_report,
                }))
            }
            Err(e) => ToolResult::err(format!("Export failed: {e}"), json!({})),
        }
    }

    fn build_custom_assembly(&self, args: &Value) -> Result<AssemblyDocument, ToolResult> {
        let asm_name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or("AgentAssembly");
        let mut doc = AssemblyDocument::empty(asm_name);
        let Some(comps) = args.get("components").and_then(|v| v.as_array()) else {
            return Err(ToolResult::err(
                "mode='custom' requires 'components' array",
                json!({}),
            ));
        };
        if comps.len() > 256 {
            return Err(ToolResult::err(
                format!(
                    "Custom assembly components count {} exceeds safe limit (256)",
                    comps.len()
                ),
                json!({}),
            ));
        }
        for (idx, c) in comps.iter().enumerate() {
            let cname = c
                .get("name")
                .and_then(|v| v.as_str())
                .unwrap_or("Component")
                .to_string();
            let pn = c
                .get("part_number")
                .and_then(|v| v.as_str())
                .map(String::from)
                .unwrap_or_else(|| format!("PART-{:03}", idx + 1));
            let translation = parse_vec3_opt(c.get("translation_mm")).unwrap_or([0.0, 0.0, 0.0]);
            let rotation = parse_vec3_opt(c.get("rotation_deg")).unwrap_or([0.0, 0.0, 0.0]);
            let fixed = c.get("fixed").and_then(|v| v.as_bool()).unwrap_or(idx == 0);
            let color = parse_vec3_opt(c.get("color"))
                .map(|v| [v[0] as f32, v[1] as f32, v[2] as f32])
                .unwrap_or([0.72, 0.76, 0.80]);
            let src = c
                .get("source")
                .and_then(|v| v.as_str())
                .unwrap_or("active_part");

            let explicit_comp_material: Option<MaterialKind> = match c.get("material") {
                None | Some(Value::Null) => None,
                Some(v) => {
                    let Some(ms) = v.as_str() else {
                        return Err(ToolResult::err(
                            format!("Component #{idx}: 'material' must be a string"),
                            json!({ "component_index": idx }),
                        ));
                    };
                    match parse_material(ms) {
                        Some(m) => Some(m),
                        None => {
                            return Err(ToolResult::err(
                                format!("Component #{idx}: unknown material '{ms}'"),
                                json!({ "component_index": idx, "material": ms }),
                            ));
                        }
                    }
                }
            };

            let comp_id = match src.to_ascii_lowercase().as_str() {
                "active_part" | "current" => doc.add_part_component(
                    cname,
                    pn,
                    self.doc.clone(),
                    translation,
                    rotation,
                    fixed,
                    color,
                ),
                "sample_flange" | "flange" => doc.add_part_component(
                    cname,
                    pn,
                    PartDocument::sample_hainbuch_flange(),
                    translation,
                    rotation,
                    fixed,
                    color,
                ),
                "box" => {
                    let sz = parse_vec3_opt(c.get("size_mm")).unwrap_or([40.0, 20.0, 40.0]);
                    if !sz.iter().all(|v| v.is_finite() && *v > 0.0 && *v <= 1.0e5) {
                        return Err(ToolResult::err(
                            format!("Component #{idx} (box): size_mm components must be finite and in (0, 1e5]"),
                            json!({}),
                        ));
                    }
                    let mut part = PartDocument::empty(&cname);
                    let mut sk = Sketch2D::new();
                    sk.add_rectangle(0.0, 0.0, sz[0], sz[2], false);
                    let sid = part.push_feature(
                        "BoxSketch",
                        FeatureKind::Sketch {
                            plane: PlaneRef::new(BasePlane::Top, 0.0),
                            plane_feature_id: None,
                            sketch: sk,
                        },
                    );
                    let eid = part.push_feature(
                        "BoxExtrude",
                        FeatureKind::ExtrudeBoss {
                            sketch_id: sid,
                            depth_mm: sz[1],
                            symmetric: false,
                            reverse: false,
                        },
                    );
                    if let Some(depth_param) = c.get("depth_param").and_then(|v| v.as_str()) {
                        part.parameters.push(hainbuch_core::GlobalParameter::new(
                            depth_param,
                            format!("{}", sz[1]),
                        ));
                        part.parameter_bindings
                            .push(hainbuch_core::ParameterBinding {
                                feature_id: eid,
                                field: "depth_mm".to_string(),
                                expr: depth_param.to_string(),
                            });
                    }
                    doc.add_part_component(cname, pn, part, translation, rotation, fixed, color)
                }
                "cylinder" => {
                    let dia = c
                        .get("diameter_mm")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(30.0);
                    let height = c.get("height_mm").and_then(|v| v.as_f64()).unwrap_or(40.0);
                    if !dia.is_finite()
                        || !height.is_finite()
                        || dia <= 0.0
                        || height <= 0.0
                        || dia > 1.0e5
                        || height > 1.0e5
                    {
                        return Err(ToolResult::err(
                            format!("Component #{idx} (cylinder): diameter_mm and height_mm must be finite and in (0, 1e5]"),
                            json!({}),
                        ));
                    }
                    let mut part = PartDocument::empty(&cname);
                    let mut sk = Sketch2D::new();
                    sk.add_circle(0.0, 0.0, dia * 0.5, false);
                    let sid = part.push_feature(
                        "CylSketch",
                        FeatureKind::Sketch {
                            plane: PlaneRef::new(BasePlane::Top, 0.0),
                            plane_feature_id: None,
                            sketch: sk,
                        },
                    );
                    let eid = part.push_feature(
                        "CylExtrude",
                        FeatureKind::ExtrudeBoss {
                            sketch_id: sid,
                            depth_mm: height,
                            symmetric: false,
                            reverse: false,
                        },
                    );
                    if let Some(depth_param) = c.get("depth_param").and_then(|v| v.as_str()) {
                        part.parameters.push(hainbuch_core::GlobalParameter::new(
                            depth_param,
                            format!("{height}"),
                        ));
                        part.parameter_bindings
                            .push(hainbuch_core::ParameterBinding {
                                feature_id: eid,
                                field: "depth_mm".to_string(),
                                expr: depth_param.to_string(),
                            });
                    }
                    doc.add_part_component(cname, pn, part, translation, rotation, fixed, color)
                }
                "hcad_path" => {
                    let Some(p) = c.get("path").and_then(|v| v.as_str()) else {
                        return Err(ToolResult::err(
                            format!("Component #{idx} source='hcad_path' requires 'path'"),
                            json!({}),
                        ));
                    };
                    let resolved = match self.resolve_sandboxed_path(p) {
                        Ok(rp) => rp,
                        Err(e) => {
                            return Err(ToolResult::err(
                                format!("Component #{idx}: {e}"),
                                json!({ "path": p }),
                            ));
                        }
                    };
                    let mut part = match PartDocument::load_from_file(&resolved) {
                        Ok(d) => d,
                        Err(e) => {
                            return Err(ToolResult::err(
                                format!("Component #{idx}: failed to load '{p}': {e}"),
                                json!({}),
                            ));
                        }
                    };
                    if let Err(e) = self.canonicalize_part_paths_in_place(&mut part, None) {
                        return Err(ToolResult::err(
                            format!("Component #{idx}: {e}"),
                            json!({ "path": p }),
                        ));
                    }
                    doc.add_part_component(cname, pn, part, translation, rotation, fixed, color)
                }
                "step_path" => {
                    let Some(p) = c.get("path").and_then(|v| v.as_str()) else {
                        return Err(ToolResult::err(
                            format!("Component #{idx} source='step_path' requires 'path'"),
                            json!({}),
                        ));
                    };
                    let resolved = match self.resolve_sandboxed_path(p) {
                        Ok(rp) => rp,
                        Err(e) => {
                            return Err(ToolResult::err(
                                format!("Component #{idx}: {e}"),
                                json!({ "path": p }),
                            ));
                        }
                    };
                    doc.add_step_component(cname, pn, resolved, translation, rotation, fixed, color)
                }
                other => {
                    return Err(ToolResult::err(
                        format!("Component #{idx}: unknown source '{other}'"),
                        json!({ "valid": ["active_part", "sample_flange", "box", "cylinder", "hcad_path", "step_path"] }),
                    ));
                }
            };
            if let Some(mat) = explicit_comp_material {
                if let Err(e) = doc.assign_component_material_explicit(comp_id, mat) {
                    return Err(ToolResult::err(
                        format!("Component #{idx}: failed to bind explicit material: {e}"),
                        json!({ "component_index": idx, "component_id": comp_id }),
                    ));
                }
            }
        }

        if let Some(mates) = args.get("mates").and_then(|v| v.as_array()) {
            if mates.len() > 512 {
                return Err(ToolResult::err(
                    "Assembly mates exceeds safe limit (512)",
                    json!({}),
                ));
            }
            for (idx, m) in mates.iter().enumerate() {
                let mname = m
                    .get("name")
                    .and_then(|v| v.as_str())
                    .map(String::from)
                    .unwrap_or_else(|| format!("Mate_{}", idx + 1));
                let ca = match m
                    .get("comp_a")
                    .ok_or_else(|| format!("Mate #{idx} requires integer 'comp_a'"))
                    .and_then(|v| parse_strict_u32(v, "comp_a"))
                {
                    Ok(v) => v,
                    Err(e) => return Err(ToolResult::err(e, json!({}))),
                };
                let cb = match m
                    .get("comp_b")
                    .ok_or_else(|| format!("Mate #{idx} requires integer 'comp_b'"))
                    .and_then(|v| parse_strict_u32(v, "comp_b"))
                {
                    Ok(v) => v,
                    Err(e) => return Err(ToolResult::err(e, json!({}))),
                };
                let mkind = match parse_mate_kind(m) {
                    Ok(k) => k,
                    Err(msg) => {
                        return Err(ToolResult::err(format!("Mate #{idx}: {msg}"), json!({})));
                    }
                };
                let anchor_a = parse_mate_anchor(m.get("anchor_a"));
                let anchor_b = parse_mate_anchor(m.get("anchor_b"));
                doc.add_geometric_mate(mname, ca, cb, mkind, anchor_a, anchor_b);
            }
        }

        if let Some(links) = args.get("in_context_links").and_then(|v| v.as_array()) {
            if links.len() > 512 {
                return Err(ToolResult::err(
                    "in_context_links exceeds safe limit (512)",
                    json!({}),
                ));
            }
            for (idx, l) in links.iter().enumerate() {
                let lname = l
                    .get("name")
                    .and_then(|v| v.as_str())
                    .map(String::from)
                    .unwrap_or_else(|| format!("InContextLink_{}", idx + 1));
                let src_id = match l
                    .get("source_comp_id")
                    .ok_or_else(|| {
                        format!("in_context_links[{idx}] requires integer 'source_comp_id'")
                    })
                    .and_then(|v| parse_strict_u32(v, "source_comp_id"))
                {
                    Ok(v) => v,
                    Err(e) => return Err(ToolResult::err(e, json!({}))),
                };
                let dst_id = match l
                    .get("target_comp_id")
                    .ok_or_else(|| {
                        format!("in_context_links[{idx}] requires integer 'target_comp_id'")
                    })
                    .and_then(|v| parse_strict_u32(v, "target_comp_id"))
                {
                    Ok(v) => v,
                    Err(e) => return Err(ToolResult::err(e, json!({}))),
                };
                let Some(target_param) = l.get("target_param").and_then(|v| v.as_str()) else {
                    return Err(ToolResult::err(
                        format!("in_context_links[{idx}] requires string 'target_param'"),
                        json!({}),
                    ));
                };
                let src_kind = l
                    .get("source_kind")
                    .and_then(|v| v.as_str())
                    .unwrap_or("global_param");
                let source = match src_kind.to_ascii_lowercase().as_str() {
                    "global_param" => {
                        let Some(pname) = l.get("source_param").and_then(|v| v.as_str()) else {
                            return Err(ToolResult::err(
                                format!(
                                    "in_context_links[{idx}] source_kind='global_param' requires 'source_param'"
                                ),
                                json!({}),
                            ));
                        };
                        hainbuch_core::InContextSource::GlobalParam {
                            name: pname.to_string(),
                        }
                    }
                    "feature_dimension" => {
                        let Some(fname) = l.get("feature_name").and_then(|v| v.as_str()) else {
                            return Err(ToolResult::err(
                                format!(
                                    "in_context_links[{idx}] source_kind='feature_dimension' requires 'feature_name'"
                                ),
                                json!({}),
                            ));
                        };
                        hainbuch_core::InContextSource::FeatureDimension {
                            feature_name: fname.to_string(),
                        }
                    }
                    "bbox_size_x" => hainbuch_core::InContextSource::BboxSizeX,
                    "bbox_size_y" => hainbuch_core::InContextSource::BboxSizeY,
                    "bbox_size_z" => hainbuch_core::InContextSource::BboxSizeZ,
                    "bbox_min_x" => hainbuch_core::InContextSource::BboxMinX,
                    "bbox_min_y" => hainbuch_core::InContextSource::BboxMinY,
                    "bbox_min_z" => hainbuch_core::InContextSource::BboxMinZ,
                    "bbox_max_x" => hainbuch_core::InContextSource::BboxMaxX,
                    "bbox_max_y" => hainbuch_core::InContextSource::BboxMaxY,
                    "bbox_max_z" => hainbuch_core::InContextSource::BboxMaxZ,
                    other => {
                        return Err(ToolResult::err(
                            format!("in_context_links[{idx}]: unknown source_kind '{other}'"),
                            json!({
                                "valid": [
                                    "global_param", "feature_dimension",
                                    "bbox_size_x", "bbox_size_y", "bbox_size_z",
                                    "bbox_min_x", "bbox_min_y", "bbox_min_z",
                                    "bbox_max_x", "bbox_max_y", "bbox_max_z"
                                ]
                            }),
                        ));
                    }
                };
                let scale = l.get("scale").and_then(|v| v.as_f64()).unwrap_or(1.0);
                let offset_mm = l.get("offset_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                doc.add_in_context_link(
                    lname,
                    src_id,
                    source,
                    dst_id,
                    target_param,
                    scale,
                    offset_mm,
                );
            }
        }
        Ok(doc)
    }

    // -------------------------------------------------------------------------
    // Tool 22: cad_featureworks
    // -------------------------------------------------------------------------
    fn tool_featureworks(&self) -> ToolResult {
        let Some(ref solid) = self.last_build.solid else {
            return ToolResult::err(
                "No valid 3D solid available for Feature-Erkennung",
                json!({}),
            );
        };
        let report = recognize_brep_features_with_provenance(
            solid,
            &self.last_build.mesh,
            &self.last_build.detected_threads,
            Some(&self.doc.geometry_provenance),
        );
        let (
            authoritative_threads,
            inferred_thread_hints,
            authoritative_thread_count,
            inferred_thread_hint_count,
        ) = Self::split_threads_authoritative_vs_inferred(&report.threads);
        ToolResult::ok(json!({
            "ok": true,
            "part_name": self.doc.name,
            "recognition_status": report.recognition_status,
            "recognition_diagnostic": report.recognition_diagnostic,
            "geometry_provenance": self.geometry_provenance_json(),
            "material_status": self.doc.material_status,
            "material_provenance": self.doc.material_provenance_effective(),
            "verified_mass_kg": self.doc.verified_mass_kg(&self.last_build),
            "material_display_name": self.doc.material_display_name(),
            "hole_count": report.holes.len(),
            "thread_count": authoritative_thread_count,
            "authoritative_thread_count": authoritative_thread_count,
            "inferred_thread_hint_count": inferred_thread_hint_count,
            "fillet_count": report.fillets.len(),
            "chamfer_count": report.chamfers.len(),
            "pocket_count": report.pockets.len(),
            "holes": report.holes,
            "threads": authoritative_threads,
            "authoritative_threads": authoritative_threads,
            "inferred_thread_hints": inferred_thread_hints,
            "detected_threads": report.threads,
            "fillets": report.fillets,
            "chamfers": report.chamfers,
            "pockets": report.pockets,
            "geometry_audit": report.geometry_audit,
            "summary_de": report.summary_de,
        }))
    }

    // -------------------------------------------------------------------------
    // Tool 23: cad_design_table
    // -------------------------------------------------------------------------
    fn tool_design_table(&mut self, args: &Value) -> ToolResult {
        let action = args
            .get("action")
            .and_then(|v| v.as_str())
            .unwrap_or("list")
            .trim()
            .to_ascii_lowercase();

        match action.as_str() {
            "list" => {
                let configs: Vec<Value> = self
                    .doc
                    .configurations
                    .iter()
                    .map(|c| {
                        json!({
                            "name": c.name,
                            "suppressed_features": c.suppressed_features,
                            "parameter_overrides": c.parameter_overrides,
                            "material_override": c.material_override.map(|m| format!("{m:?}")),
                        })
                    })
                    .collect();
                ToolResult::ok(json!({
                    "ok": true,
                    "action": "list",
                    "active_configuration": self.doc.active_configuration,
                    "configuration_count": configs.len(),
                    "configurations": configs,
                }))
            }
            "export_csv" => {
                let csv = export_configurations_csv(&self.doc);
                ToolResult::ok(json!({
                    "ok": true,
                    "action": "export_csv",
                    "configuration_count": self.doc.configurations.len(),
                    "csv": csv,
                }))
            }
            "import_csv" => {
                let Some(csv_str) = args.get("csv").and_then(|v| v.as_str()) else {
                    return ToolResult::err("action='import_csv' requires 'csv' string", json!({}));
                };
                let mut working = self.doc.clone();
                match import_configurations_csv(&mut working, csv_str) {
                    Ok(report) => {
                        self.push_undo_snapshot(self.doc.clone());
                        self.doc = working;
                        self.bump_doc_revision_and_invalidate_verification(
                            "cad_design_table:import_csv",
                        );
                        let config_names: Vec<String> = self
                            .doc
                            .configurations
                            .iter()
                            .map(|c| c.name.clone())
                            .collect();
                        ToolResult::ok(json!({
                            "ok": true,
                            "action": "import_csv",
                            "configs_imported": report.configs_imported,
                            "parameters_mapped": report.parameters_mapped,
                            "warnings": report.warnings,
                            "configurations": config_names,
                        }))
                    }
                    Err(msg) => ToolResult::err(msg, json!({ "action": "import_csv" })),
                }
            }
            "activate" => {
                let cfg_name = args
                    .get("config_name")
                    .or_else(|| args.get("name"))
                    .and_then(|v| v.as_str());
                let Some(cfg_name) = cfg_name else {
                    return ToolResult::err(
                        "action='activate' requires 'config_name' string",
                        json!({}),
                    );
                };
                if !self.doc.configurations.iter().any(|c| c.name == cfg_name) {
                    let available: Vec<String> = self
                        .doc
                        .configurations
                        .iter()
                        .map(|c| c.name.clone())
                        .collect();
                    return ToolResult::err(
                        format!("Configuration '{cfg_name}' not found"),
                        json!({ "available": available }),
                    );
                }
                let mut working = self.doc.clone();
                if !working.activate_configuration(cfg_name) {
                    let available: Vec<String> = self
                        .doc
                        .configurations
                        .iter()
                        .map(|c| c.name.clone())
                        .collect();
                    return ToolResult::err(
                        format!("Configuration '{cfg_name}' not found"),
                        json!({ "available": available }),
                    );
                }
                let mat_override = working
                    .configurations
                    .iter()
                    .find(|c| c.name == cfg_name)
                    .and_then(|c| c.material_override);
                if let Some(m) = mat_override {
                    working.assign_material_explicit(m);
                }
                if let Err(msg) = self.canonicalize_part_paths_in_place(
                    &mut working,
                    self.hcproj_temp_dir.as_ref().map(|d| d.path()),
                ) {
                    return ToolResult::err(msg, json!({ "action": "activate" }));
                }
                let auto_rollback = args
                    .get("auto_rollback_on_error")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(true);
                let mut test_cache = RebuildCache::default();
                let (mut test_build, _audit) =
                    working.rebuild_incremental_and_reconcile(&mut test_cache, self.deflection);
                if let Some(m) = mat_override {
                    if !test_build.has_errors()
                        && test_build.solid.is_some()
                        && working.has_external_linked_cad_sources()
                        && !working
                            .audit_linked_cad_sources(Some(&test_build))
                            .drift_detected
                    {
                        working.assign_material_explicit_with_build(m, &test_build);
                        test_build.mass_grams =
                            Self::compute_verified_mass_grams(&working, &test_build);
                    }
                }
                if test_build.has_errors() && auto_rollback {
                    return ToolResult::err(
                        format!(
                            "Activating configuration '{cfg_name}' produced CAD rebuild errors and was rolled back"
                        ),
                        json!({
                            "action": "activate",
                            "rolled_back": true,
                            "diagnostics": Self::diagnostics_json(&test_build),
                        }),
                    );
                }
                let prev = std::mem::replace(&mut self.doc, working);
                self.push_undo_snapshot(prev);
                self.cache = test_cache;
                self.last_build = test_build;
                self.bump_doc_revision_and_invalidate_verification("cad_design_table:activate");
                self.sync_session_evidence_if_present();
                ToolResult::ok(json!({
                    "ok": !self.last_build.has_errors(),
                    "action": "activate",
                    "active_configuration": self.doc.active_configuration,
                    "material": format!("{:?}", self.doc.material),
                    "mass_properties": Self::mass_props_json(&self.last_build),
                    "resolved_parameters": self.last_build.resolved_parameters,
                    "diagnostics": Self::diagnostics_json(&self.last_build),
                }))
            }
            other => ToolResult::err(
                format!("Unknown design_table action '{other}'"),
                json!({ "valid": ["export_csv", "import_csv", "activate", "list"] }),
            ),
        }
    }

    // -------------------------------------------------------------------------
    // Tool 24: cad_modal_analysis
    // -------------------------------------------------------------------------
    fn tool_modal_analysis(&mut self, args: &Value) -> ToolResult {
        const MODAL_ALLOWED_KEYS: &[&str] = &[
            "num_modes",
            "mesher",
            "grid_resolution",
            "fixed_side",
            "fixed_face_ids",
            "include_campbell",
            "campbell_only",
            "operating_rpm",
            "campbell_max_rpm",
            "bearing_stiffness_n_mm",
            "bearing_span_mm",
            "overhang_mm",
            "harmonic_order",
            "min_separation_margin_pct",
            "spin_axis",
            "bearing_damping_ratio",
            "bearing_anisotropy_ratio",
            "residual_unbalance_g_mm",
        ];
        let obj = match validate_allowed_tool_keys(args, "cad_modal_analysis", MODAL_ALLOWED_KEYS) {
            Ok(o) => o,
            Err(e) => return e,
        };
        let linked_audit =
            self.reconcile_linked_sources_live("cad_modal_analysis:linked_source_drift");
        let Some(ref solid) = self.last_build.solid else {
            return ToolResult::err("No valid 3D solid available for modal analysis", json!({}));
        };
        if !self.doc.has_verified_material() || linked_audit.drift_detected {
            let mut details = json!({});
            if let Some(dobj) = details.as_object_mut() {
                self.attach_document_provenance_fields_with_audit(dobj, &linked_audit);
            }
            return ToolResult::err(
                format!(
                    "Modal analysis rejected: active part material is unassigned/unknown ({}). Explicitly assign a verified engineering material or confirm linked-source refresh first.",
                    self.doc.material_display_name()
                ),
                details,
            );
        }
        let raw_num_modes = match parse_opt_strict_usize(obj, "num_modes") {
            Ok(v) => v,
            Err(e) => return e,
        };
        let num_modes = match validate_opt_modal_num_modes(raw_num_modes) {
            Ok(n) => n,
            Err(msg) => return ToolResult::err(msg, json!({ "field": "num_modes" })),
        };
        let mut cfg = FemConfig {
            material: self.doc.material,
            ..Default::default()
        };
        let raw_grid_res = match parse_opt_strict_usize(obj, "grid_resolution") {
            Ok(v) => v,
            Err(e) => return e,
        };
        cfg.grid_resolution = match validate_opt_fem_grid_resolution(raw_grid_res) {
            Ok(res) => res,
            Err(msg) => return ToolResult::err(msg, json!({ "field": "grid_resolution" })),
        };
        let raw_mesher = match parse_opt_strict_str(obj, "mesher") {
            Ok(v) => v,
            Err(e) => return e,
        };
        cfg.mesher = match FemMesherKind::parse_optional_strict(
            raw_mesher,
            FemMesherKind::AutoConformalTet4,
        ) {
            Ok(m) => m,
            Err(msg) => return ToolResult::err(msg, json!({ "field": "mesher" })),
        };
        let raw_fixed_side = match parse_opt_strict_str(obj, "fixed_side") {
            Ok(v) => v,
            Err(e) => return e,
        };
        cfg.fixed_side =
            match BoundarySide::parse_optional_strict(raw_fixed_side, BoundarySide::BottomY) {
                Ok(side) => side,
                Err(msg) => return ToolResult::err(msg, json!({ "field": "fixed_side" })),
            };
        let fixed_face_ids = match parse_opt_strict_u32_array(args, "fixed_face_ids", 4096) {
            Ok(v) => v,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        if !fixed_face_ids.is_empty() {
            cfg.fixed_face_ids = fixed_face_ids;
        }

        let include_campbell = match parse_opt_strict_bool(obj, "include_campbell") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return e,
        };
        let campbell_only = match parse_opt_strict_bool(obj, "campbell_only") {
            Ok(v) => v.unwrap_or(false),
            Err(e) => return e,
        };
        let operating_rpm_opt = match parse_opt_strict_f64_finite(obj, "operating_rpm") {
            Ok(v) => v,
            Err(e) => return e,
        };
        let campbell_max_rpm_opt = match parse_opt_strict_f64_finite(obj, "campbell_max_rpm") {
            Ok(v) => v,
            Err(e) => return e,
        };
        let spin_axis_opt = match parse_opt_strict_str(obj, "spin_axis") {
            Ok(Some(ax)) => match parse_balancing_axis(ax) {
                Some(a) => Some(a),
                None => {
                    return ToolResult::err(
                        format!("Invalid 'spin_axis'='{ax}' (expected X, Y, or Z)"),
                        json!({ "field": "spin_axis", "value": ax, "valid": ["X", "Y", "Z"] }),
                    );
                }
            },
            Ok(None) => None,
            Err(e) => return e,
        };
        let bearing_stiffness_opt =
            match parse_opt_strict_f64_range(obj, "bearing_stiffness_n_mm", 0.0, 1.0e12, false) {
                Ok(v) => v,
                Err(e) => return e,
            };
        let bearing_span_opt =
            match parse_opt_strict_f64_range(obj, "bearing_span_mm", 0.0, 1.0e6, false) {
                Ok(v) => v,
                Err(e) => return e,
            };
        let overhang_opt = match parse_opt_strict_f64_range(obj, "overhang_mm", 0.0, 1.0e6, true) {
            Ok(v) => v,
            Err(e) => return e,
        };
        let harmonic_order_opt = match parse_opt_strict_usize(obj, "harmonic_order") {
            Ok(Some(v)) if v <= 64 => Some(v as u32),
            Ok(Some(v)) => {
                return ToolResult::err(
                    format!("Invalid 'harmonic_order'={v}: must be in [0, 64]"),
                    json!({ "field": "harmonic_order", "value": v }),
                );
            }
            Ok(None) => None,
            Err(e) => return e,
        };
        let min_sep_opt =
            match parse_opt_strict_f64_range(obj, "min_separation_margin_pct", 0.0, 100.0, true) {
                Ok(v) => v,
                Err(e) => return e,
            };
        let damping_opt =
            match parse_opt_strict_f64_range(obj, "bearing_damping_ratio", 0.0, 0.7, true) {
                Ok(Some(v)) if v < 0.7 => Some(v),
                Ok(Some(v)) => {
                    return ToolResult::err(
                        format!("Invalid 'bearing_damping_ratio'={v}: must be in [0.0, 0.7)"),
                        json!({ "field": "bearing_damping_ratio", "value": v }),
                    );
                }
                Ok(None) => None,
                Err(e) => return e,
            };
        let anisotropy_opt =
            match parse_opt_strict_f64_range(obj, "bearing_anisotropy_ratio", 0.1, 1.0, true) {
                Ok(v) => v,
                Err(e) => return e,
            };
        let unbalance_opt =
            match parse_opt_strict_f64_range(obj, "residual_unbalance_g_mm", 0.0, 1.0e9, true) {
                Ok(v) => v,
                Err(e) => return e,
            };

        let want_campbell = include_campbell || campbell_max_rpm_opt.is_some() || campbell_only;
        // Always validate explicitly supplied RPM inputs even if want_campbell is false
        // so non-positive / inconsistent RPM inputs never fail silently.
        if !want_campbell {
            if let Some(op) = operating_rpm_opt {
                if let Err(msg) = validate_campbell_rpm_inputs(op, None) {
                    return ToolResult::err(msg, json!({ "field": "operating_rpm", "value": op }));
                }
            }
        }

        let mut campbell_rpm_ceiling_error: Option<String> = None;
        let campbell_report = if want_campbell {
            let mut ccfg = hainbuch_core::rotordynamics::CampbellConfig::default();
            if let Some(ax) = spin_axis_opt {
                ccfg.spin_axis = ax;
            }
            let req_op_rpm = operating_rpm_opt.unwrap_or(ccfg.operating_rpm);
            match validate_campbell_rpm_inputs(req_op_rpm, campbell_max_rpm_opt) {
                Ok(validated) => {
                    ccfg.operating_rpm = validated.operating_rpm;
                    ccfg.max_rpm = validated.max_rpm;
                }
                Err(msg) => {
                    let is_domain_error = !req_op_rpm.is_finite()
                        || req_op_rpm <= 0.0
                        || campbell_max_rpm_opt
                            .is_some_and(|m| !m.is_finite() || m <= 0.0 || m < req_op_rpm);
                    if is_domain_error {
                        return ToolResult::err(
                            msg,
                            json!({
                                "field": "operating_rpm",
                                "operating_rpm": req_op_rpm,
                                "campbell_max_rpm": campbell_max_rpm_opt,
                            }),
                        );
                    }
                    let exceeds_ceiling = req_op_rpm > CAMPBELL_MAX_PHYSICAL_OPERATING_RPM
                        || campbell_max_rpm_opt
                            .is_some_and(|m| m > CAMPBELL_MAX_PHYSICAL_SEARCH_RPM);
                    if !exceeds_ceiling {
                        return ToolResult::err(
                            msg,
                            json!({
                                "field": "operating_rpm",
                                "operating_rpm": req_op_rpm,
                                "campbell_max_rpm": campbell_max_rpm_opt,
                            }),
                        );
                    }
                    // Exceeded physical operating/search RPM ceiling (e.g. 1e9 rpm):
                    // preserve exact OutOfPhysicalValidity CampbellReport diagnostics while
                    // failing closed (overall_verdict=FAIL, ok=false, operational_release_allowed=false)!
                    campbell_rpm_ceiling_error = Some(msg);
                    ccfg.operating_rpm = req_op_rpm;
                    if let Some(m) = campbell_max_rpm_opt {
                        ccfg.max_rpm = m;
                    } else {
                        ccfg.max_rpm = (req_op_rpm * 2.5).max(ccfg.max_rpm);
                    }
                }
            }
            if let Some(v) = bearing_stiffness_opt {
                ccfg.bearing_stiffness_n_mm = v;
            }
            if let Some(v) = bearing_span_opt {
                ccfg.bearing_span_mm = v;
            }
            if let Some(v) = overhang_opt {
                ccfg.overhang_mm = v;
            }
            if let Some(v) = harmonic_order_opt {
                ccfg.harmonic_order = v;
            }
            if let Some(v) = min_sep_opt {
                ccfg.min_separation_margin_pct = v;
            }
            if let Some(v) = damping_opt {
                ccfg.bearing_damping_ratio = v;
            }
            if let Some(v) = anisotropy_opt {
                ccfg.bearing_anisotropy_ratio = v;
            }
            if let Some(v) = unbalance_opt {
                ccfg.residual_unbalance_g_mm = v;
            }
            let inertia = solid.inertia_tensor();
            Some(hainbuch_core::rotordynamics::compute_campbell_diagram(
                &self.last_build.mass_props,
                &inertia,
                self.doc.material.density_g_cm3(),
                &ccfg,
            ))
        } else {
            None
        };
        if campbell_only {
            if let Some(campbell) = campbell_report {
                let campbell_ok = campbell.passed
                    && campbell.overall_verdict.is_pass()
                    && campbell.operational_release_allowed;
                let mut payload = json!({
                    "ok": campbell_ok,
                    "mode": "campbell_rotordynamics",
                    "passed": campbell.passed,
                    "overall_verdict": campbell.overall_verdict,
                    "within_reduced_1d_operating_envelope": campbell.within_reduced_1d_operating_envelope,
                    "operational_release_allowed": campbell.operational_release_allowed,
                    "physical_validity": campbell.physical_validity,
                    "model_provenance": campbell.model_provenance,
                    "campbell_diagram": campbell,
                });
                if let (Some(err_msg), Some(pobj)) =
                    (campbell_rpm_ceiling_error, payload.as_object_mut())
                {
                    pobj.insert("rpm_input_validation_error".into(), json!(err_msg));
                }
                return ToolResult::ok(payload);
            }
        }

        let modal_cfg = ModalFemConfig::from_fem_config(cfg.clone(), num_modes);
        let snap = match FemSolveSnapshot::capture(&self.doc, &self.last_build) {
            Ok(s) => s,
            Err(e) => {
                return ToolResult::err(
                    format!("Modal FEM pre-solve snapshot binding blocked: {e}"),
                    json!({}),
                );
            }
        };
        let job_ctx = hainbuch_core::job::JobContext::new();
        let res =
            match hainbuch_core::fem::run_modal_analysis_on_snapshot(&snap, &modal_cfg, &job_ctx) {
                Ok(r) => r,
                Err(e) => return ToolResult::err(e, json!({})),
            };
        let integrity_verified = res.verify_integrity();
        let model_binding_verified = res
            .verify_model_binding(
                snap.binding(),
                &modal_cfg,
                &self.last_build.mesh,
                &self.last_build.mass_props,
                Some(&self.last_build.tnp_registry),
            )
            .is_ok();
        let combined = evaluate_combined_modal_campbell_verdict(&res, campbell_report.as_ref());
        let modal_num_ok = matches!(res.status, FemStatus::Valid)
            && !res.modes.is_empty()
            && res.numerical_eigen_converged
            && integrity_verified;
        let campbell_failed_or_unverified = campbell_report.as_ref().is_some_and(|c| {
            if res.release_bindable {
                !c.within_reduced_1d_operating_envelope
                    || c.overall_verdict == OverallEngineeringVerdict::Fail
            } else {
                !c.passed || !c.overall_verdict.is_pass() || !c.operational_release_allowed
            }
        });
        let modal_ok = modal_num_ok
            && combined.overall_verdict != OverallEngineeringVerdict::Fail
            && !campbell_failed_or_unverified;
        let release_classification = if res.release_bindable {
            MultiPhysicsReleaseClassification::ReleaseBindable
        } else {
            MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound
        };
        let modes_json: Vec<Value> = res
            .modes
            .iter()
            .map(|m| {
                json!({
                    "mode_index": m.mode_index,
                    "frequency_hz": m.frequency_hz,
                    "omega_rad_s": m.omega_rad_s,
                    "vertex_count": m.vertex_amplitudes.len(),
                })
            })
            .collect();
        let mut out = json!({
            "ok": modal_ok,
            "status": format!("{:?}", res.status),
            "overall_verdict": combined.overall_verdict,
            "numerical_eigen_converged": res.numerical_eigen_converged,
            "release_bindable": res.release_bindable,
            "operational_release_allowed": combined.operational_release_allowed,
            "model_provenance": res.model_provenance,
            "convergence": res.convergence,
            "combined_verdict": combined,
            "mesher_used": res.mesher_used,
            "num_elements": res.num_elements,
            "num_nodes": res.num_nodes,
            "fixed_face_ids": cfg.fixed_face_ids,
            "mode_count": modes_json.len(),
            "modes": modes_json,
            "elapsed_ms": res.elapsed_ms,
            "warnings": res.warnings,
            "integrity_schema_version": res.integrity.as_ref().map(|c| c.schema_version).unwrap_or(0),
            "integrity_verified": integrity_verified,
            "model_binding_verified": model_binding_verified,
            "release_binding_supported": res.release_bindable,
            "release_classification": release_classification,
            "externally_physically_validated": false,
            "model_hash": res.integrity.as_ref().and_then(|c| c.model_hash.clone()),
            "physics_config_sha256": res.integrity.as_ref().map(|c| c.physics_config_sha256.clone()),
            "result_payload_sha256": res.integrity.as_ref().map(|c| c.result_payload_sha256.clone()),
        });
        if let Some(pobj) = out.as_object_mut() {
            if let Some(ref disc) = combined.frequency_discrepancy {
                pobj.insert(
                    "frequency_discrepancy".into(),
                    serde_json::to_value(disc).unwrap_or_default(),
                );
            }
            if let Some(err_msg) = campbell_rpm_ceiling_error {
                pobj.insert("rpm_input_validation_error".into(), json!(err_msg));
            }
            if let Some(campbell) = campbell_report {
                pobj.insert(
                    "campbell_diagram".into(),
                    serde_json::to_value(campbell).unwrap_or_default(),
                );
            }
        }
        ToolResult::ok(out)
    }

    // -------------------------------------------------------------------------
    // Tool 25: cad_motion_study
    // -------------------------------------------------------------------------
    fn tool_motion_study(&mut self, args: &Value) -> ToolResult {
        let mode = args
            .get("mode")
            .and_then(|v| v.as_str())
            .unwrap_or_else(|| {
                if args.get("components").is_some() {
                    "custom"
                } else if self.last_assembly.is_some() {
                    "active"
                } else {
                    "sample_chuck"
                }
            });

        let mode_lower = mode.to_ascii_lowercase();
        let switched_assembly = !matches!(mode_lower.as_str(), "active" | "inspect");
        let asm = match mode_lower.as_str() {
            "sample_chuck" | "sample" | "chuck" => {
                AssemblyDocument::sample_hainbuch_chuck_assembly()
            }
            "active" | "inspect" => match self.last_assembly.clone() {
                Some(mut a) => {
                    if let Err(e) = self.canonicalize_assembly_paths_in_place(
                        &mut a,
                        self.hcproj_temp_dir.as_ref().map(|d| d.path()),
                    ) {
                        return ToolResult::err(e, json!({ "mode": mode }));
                    }
                    a
                }
                None => {
                    return ToolResult::err(
                        "No active assembly in session; pass mode='sample_chuck' or mode='custom'",
                        json!({}),
                    );
                }
            },
            "custom" => match self.build_custom_assembly(args) {
                Ok(mut doc) => {
                    if let Err(e) = self.canonicalize_assembly_paths_in_place(
                        &mut doc,
                        self.hcproj_temp_dir.as_ref().map(|d| d.path()),
                    ) {
                        return ToolResult::err(e, json!({ "mode": "custom" }));
                    }
                    doc
                }
                Err(err_res) => return err_res,
            },
            other => {
                return ToolResult::err(
                    format!("Unknown motion_study mode '{other}'"),
                    json!({ "valid": ["sample_chuck", "custom", "active"] }),
                );
            }
        };

        let component_id = match args.get("component_id") {
            Some(Value::String(s)) if !s.trim().is_empty() => s.trim().to_string(),
            Some(Value::Number(n)) => n.to_string(),
            _ => asm
                .components
                .iter()
                .find(|c| !c.fixed && !c.suppressed)
                .or_else(|| asm.components.first())
                .map(|c| c.id.to_string())
                .unwrap_or_else(|| "1".to_string()),
        };

        let motion_kind_str = args
            .get("motion_kind")
            .and_then(|v| v.as_str())
            .unwrap_or("translate_mm")
            .trim()
            .to_ascii_lowercase();
        let kind = match motion_kind_str.as_str() {
            "rotate_deg" | "rotate" | "rotation" => MotionKind::RotateDeg,
            "translate_mm" | "translate" | "translation" => MotionKind::TranslateMm,
            other => {
                return ToolResult::err(
                    format!("Unknown motion_kind '{other}'"),
                    json!({ "valid": ["rotate_deg", "translate_mm"] }),
                );
            }
        };

        let axis_origin = parse_vec3_opt(args.get("axis_origin")).unwrap_or([0.0, 0.0, 0.0]);
        let axis_dir = parse_vec3_opt(args.get("axis_dir")).unwrap_or([0.0, 1.0, 0.0]);
        let axis_len =
            (axis_dir[0] * axis_dir[0] + axis_dir[1] * axis_dir[1] + axis_dir[2] * axis_dir[2])
                .sqrt();
        if !axis_len.is_finite() || axis_len < 1.0e-9 {
            return ToolResult::err(
                "motion_study 'axis_dir' must be a non-zero finite 3D vector",
                json!({}),
            );
        }
        let start_val = args
            .get("start_val")
            .and_then(|v| v.as_f64())
            .unwrap_or(0.0);
        let default_end = match kind {
            MotionKind::RotateDeg => 90.0,
            MotionKind::TranslateMm => 20.0,
        };
        let end_val = args
            .get("end_val")
            .and_then(|v| v.as_f64())
            .unwrap_or(default_end);
        if !start_val.is_finite() || !end_val.is_finite() {
            return ToolResult::err(
                "motion_study 'start_val' and 'end_val' must be finite numbers",
                json!({}),
            );
        }
        let steps = args
            .get("steps")
            .and_then(|v| v.as_u64())
            .unwrap_or(5)
            .clamp(1, 60) as usize;

        let report = run_motion_study(
            &asm,
            &component_id,
            axis_origin,
            axis_dir,
            kind,
            start_val,
            end_val,
            steps,
        );
        let asm_name = asm.name.clone();
        self.last_assembly = Some(asm);
        if switched_assembly {
            self.last_assembly_build = None;
        }

        ToolResult::ok(json!({
            "ok": !report.frames.is_empty(),
            "assembly_name": asm_name,
            "component_id": report.component_id,
            "component_name": report.component_name,
            "motion_kind": match report.kind {
                MotionKind::RotateDeg => "rotate_deg",
                MotionKind::TranslateMm => "translate_mm",
            },
            "start_val": report.start_val,
            "end_val": report.end_val,
            "steps": report.steps,
            "any_collision": report.any_collision,
            "first_collision_value": report.first_collision_value,
            "overall_min_clearance_mm": report.overall_min_clearance_mm,
            "frames": report.frames,
            "elapsed_ms": report.elapsed_ms,
            "warnings": report.warnings,
        }))
    }

    // -------------------------------------------------------------------------
    // Tool 26: cad_direct_edit
    // -------------------------------------------------------------------------
    fn tool_direct_edit(&mut self, args: &Value) -> ToolResult {
        let Some(action) = args.get("action").and_then(|v| v.as_str()) else {
            return ToolResult::err(
                "cad_direct_edit requires 'action' (delete_face | move_face | split_face | deep_heal)",
                json!({}),
            );
        };
        if self.last_build.solid.is_none() {
            return ToolResult::err(
                "No active solid body available for direct editing",
                json!({ "action": action }),
            );
        }
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        // Cycle 19C Package A: cad_direct_edit ALWAYS enforces atomic fail-closed rollback on any
        // kernel/rebuild error (never committing a broken DeleteFace/MoveFace or pushing Undo).
        let auto_rollback = true;
        let faces_before = self.last_build.mass_props.num_faces;
        let mesh = &self.last_build.mesh;

        let (default_name, kind) = match action {
            "delete_face" => {
                let mut ids: Vec<u32> = if let Some(fids_val) = args.get("face_ids") {
                    if fids_val.is_null() {
                        Vec::new()
                    } else {
                        match parse_strict_u32_array(fids_val, "face_ids") {
                            Ok(v) => v,
                            Err(msg) => {
                                return ToolResult::err(msg, json!({ "action": action }));
                            }
                        }
                    }
                } else {
                    Vec::new()
                };
                if ids.is_empty() {
                    if let Some(fid_val) = args.get("face_id") {
                        if !fid_val.is_null() {
                            match parse_strict_u32(fid_val, "face_id") {
                                Ok(fid) => ids.push(fid),
                                Err(msg) => {
                                    return ToolResult::err(msg, json!({ "action": action }));
                                }
                            }
                        }
                    }
                }
                if ids.is_empty() {
                    return ToolResult::err(
                        "delete_face requires non-empty 'face_ids' (or 'face_id')",
                        json!({ "action": action }),
                    );
                }
                let mut sigs = Vec::with_capacity(ids.len());
                for &fid in &ids {
                    let Some(fi) = mesh.faces.iter().find(|f| f.id == fid) else {
                        return ToolResult::err(
                            format!(
                                "Face #{fid} not found in current mesh ({} faces available)",
                                mesh.faces.len()
                            ),
                            json!({ "action": action, "face_id": fid }),
                        );
                    };
                    sigs.push(FaceSignature::from(fi));
                }
                (
                    "Flaeche loeschen",
                    FeatureKind::DeleteFace {
                        face_ids: ids,
                        face_signatures: sigs,
                    },
                )
            }
            "move_face" => {
                let Some(fid_val) = args.get("face_id") else {
                    return ToolResult::err(
                        "move_face requires 'face_id'",
                        json!({ "action": action }),
                    );
                };
                let face_id = match parse_strict_u32(fid_val, "face_id") {
                    Ok(fid) => fid,
                    Err(msg) => {
                        return ToolResult::err(msg, json!({ "action": action }));
                    }
                };
                let Some(offset_mm) = args.get("offset_mm").and_then(|v| v.as_f64()) else {
                    return ToolResult::err(
                        "move_face requires numeric 'offset_mm'",
                        json!({ "action": action }),
                    );
                };
                if !offset_mm.is_finite() {
                    return ToolResult::err(
                        "move_face requires finite numeric 'offset_mm'",
                        json!({ "action": action }),
                    );
                }
                let Some(fi) = mesh.faces.iter().find(|f| f.id == face_id) else {
                    return ToolResult::err(
                        format!(
                            "Face #{face_id} not found in current mesh ({} faces available)",
                            mesh.faces.len()
                        ),
                        json!({ "action": action, "face_id": face_id }),
                    );
                };
                (
                    "Flaeche verschieben",
                    FeatureKind::MoveFace {
                        face_id,
                        face_signature: Some(FaceSignature::from(fi)),
                        offset_mm,
                    },
                )
            }
            "split_face" => {
                let Some(fid_val) = args.get("face_id") else {
                    return ToolResult::err(
                        "split_face requires 'face_id'",
                        json!({ "action": action }),
                    );
                };
                let face_id = match parse_strict_u32(fid_val, "face_id") {
                    Ok(fid) => fid,
                    Err(msg) => {
                        return ToolResult::err(msg, json!({ "action": action }));
                    }
                };
                let Some(fi) = mesh.faces.iter().find(|f| f.id == face_id) else {
                    return ToolResult::err(
                        format!(
                            "Face #{face_id} not found in current mesh ({} faces available)",
                            mesh.faces.len()
                        ),
                        json!({ "action": action, "face_id": face_id }),
                    );
                };
                let plane_feature_id = match parse_opt_strict_u32(args, "plane_feature_id") {
                    Ok(v) => v,
                    Err(msg) => return ToolResult::err(msg, json!({ "action": action })),
                };
                let plane = if let Some(pobj) = args.get("plane").and_then(|v| v.as_object()) {
                    let base_str = pobj.get("base").and_then(|v| v.as_str()).unwrap_or("right");
                    let Some(base) = parse_base_plane(base_str) else {
                        return ToolResult::err(
                            format!("Unknown split plane '{base_str}'"),
                            json!({ "action": action }),
                        );
                    };
                    let offset = pobj
                        .get("offset_mm")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0);
                    let angle = pobj
                        .get("angle_deg")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0);
                    PlaneRef::with_angle(base, offset, angle)
                } else {
                    let plane_str = args
                        .get("plane")
                        .and_then(|v| v.as_str())
                        .unwrap_or("right");
                    let Some(base) = parse_base_plane(plane_str) else {
                        return ToolResult::err(
                            format!("Unknown split plane '{plane_str}'"),
                            json!({ "action": action }),
                        );
                    };
                    let offset = args
                        .get("plane_offset_mm")
                        .or_else(|| args.get("offset_mm"))
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0);
                    let angle = args
                        .get("angle_deg")
                        .and_then(|v| v.as_f64())
                        .unwrap_or(0.0);
                    PlaneRef::with_angle(base, offset, angle)
                };
                (
                    "Flaeche teilen",
                    FeatureKind::SplitFace {
                        face_id,
                        face_signature: Some(FaceSignature::from(fi)),
                        plane,
                        plane_feature_id,
                    },
                )
            }
            "deep_heal" => ("Geometrie heilen", FeatureKind::DeepHeal),
            other => {
                return ToolResult::err(
                    format!(
                        "Unknown direct_edit action '{other}' (expected delete_face | move_face | split_face | deep_heal)"
                    ),
                    json!({ "action": other }),
                );
            }
        };

        let feat_name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or(default_name)
            .to_string();

        match self.run_transactional(dry_run, auto_rollback, |doc| {
            let fid = doc.push_feature(feat_name, kind);
            Ok((Some(fid), json!({ "action": action })))
        }) {
            Ok((fid, mut payload)) => {
                let faces_after = payload["mass_properties"]["face_count"]
                    .as_u64()
                    .unwrap_or(0);
                let volume_mm3 = payload["mass_properties"]["volume_mm3"]
                    .as_f64()
                    .unwrap_or(0.0);
                payload["action"] = json!(action);
                payload["feature_id"] = json!(fid);
                payload["faces_before"] = json!(faces_before);
                payload["faces_after"] = json!(faces_after);
                payload["volume_mm3"] = json!(volume_mm3);
                if action != "deep_heal" {
                    if let Some(obj) = payload.as_object_mut() {
                        obj.remove("heal_report");
                    }
                }
                ToolResult::ok(payload)
            }
            Err(mut err_res) => {
                let attempted_fid = err_res
                    .payload
                    .get("details")
                    .and_then(|d| d.get("attempted_feature_id"))
                    .and_then(Value::as_u64);
                let mut err_msgs: Vec<String> = Vec::new();
                if let Some(diags) = err_res
                    .payload
                    .get("details")
                    .and_then(|d| d.get("diagnostics"))
                    .and_then(Value::as_array)
                {
                    for d in diags {
                        let is_err = d.get("severity").and_then(Value::as_str) == Some("Error");
                        let matches_feat = attempted_fid.is_none_or(|afid| {
                            d.get("feature_id").and_then(Value::as_u64) == Some(afid)
                        });
                        if is_err && matches_feat {
                            if let Some(msg) = d.get("message").and_then(Value::as_str) {
                                err_msgs.push(msg.to_string());
                            }
                        }
                    }
                    if err_msgs.is_empty() {
                        for d in diags {
                            if d.get("severity").and_then(Value::as_str) == Some("Error") {
                                if let Some(msg) = d.get("message").and_then(Value::as_str) {
                                    err_msgs.push(msg.to_string());
                                }
                            }
                        }
                    }
                }
                if let Some(obj) = err_res.payload.as_object_mut() {
                    if !err_msgs.is_empty() {
                        obj.insert(
                            "error".into(),
                            json!(format!(
                                "cad_direct_edit '{action}' failed and was rolled back atomically: {}",
                                err_msgs.join("; ")
                            )),
                        );
                    }
                    if let Some(det) = obj.get_mut("details").and_then(Value::as_object_mut) {
                        det.insert("action".into(), json!(action));
                        det.insert("faces_before".into(), json!(faces_before));
                        det.insert("undo_len".into(), json!(self.undo_len()));
                    }
                }
                err_res
            }
        }
    }

    // -------------------------------------------------------------------------
    // Tool 27: cad_sheet_metal
    // -------------------------------------------------------------------------
    fn tool_sheet_metal(&mut self, args: &Value) -> ToolResult {
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);

        // Validate optional export paths before mutating the document or undo history
        let dxf_path = match args
            .get("dxf_out_path")
            .or_else(|| args.get("export_dxf_path"))
        {
            None | Some(Value::Null) => None,
            Some(v) => {
                let Some(raw) = v.as_str() else {
                    return ToolResult::err(
                        "dxf_out_path / export_dxf_path must be a string",
                        json!({}),
                    );
                };
                match self.resolve_sandboxed_output_path(raw) {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "dxf_out_path": raw })),
                }
            }
        };
        let svg_path = match args
            .get("svg_out_path")
            .or_else(|| args.get("export_svg_path"))
        {
            None | Some(Value::Null) => None,
            Some(v) => {
                let Some(raw) = v.as_str() else {
                    return ToolResult::err(
                        "svg_out_path / export_svg_path must be a string",
                        json!({}),
                    );
                };
                match self.resolve_sandboxed_output_path(raw) {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "svg_out_path": raw })),
                }
            }
        };

        let mut part = if args
            .get("sample_bracket")
            .and_then(|v| v.as_bool())
            .unwrap_or(false)
        {
            SheetMetalPart::sample_bracket()
        } else {
            SheetMetalPart {
                name: args
                    .get("name")
                    .and_then(|v| v.as_str())
                    .unwrap_or("Blechbauteil")
                    .to_string(),
                params: SheetMetalParams::default(),
                base_width_mm: args
                    .get("base_width_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(100.0),
                base_depth_mm: args
                    .get("base_depth_mm")
                    .and_then(|v| v.as_f64())
                    .unwrap_or(60.0),
                flanges: Vec::new(),
                hems: Vec::new(),
                jogs: Vec::new(),
                holes: Vec::new(),
            }
        };

        if let Some(n) = args.get("name").and_then(|v| v.as_str()) {
            part.name = n.to_string();
        }
        if let Some(w) = args.get("base_width_mm").and_then(|v| v.as_f64()) {
            part.base_width_mm = w;
        }
        if let Some(d) = args.get("base_depth_mm").and_then(|v| v.as_f64()) {
            part.base_depth_mm = d;
        }
        if let Some(t) = args.get("thickness_mm").and_then(|v| v.as_f64()) {
            part.params.thickness_mm = t;
        }
        if let Some(r) = args.get("bend_radius_mm").and_then(|v| v.as_f64()) {
            part.params.bend_radius_mm = r;
        }
        if let Some(k) = args.get("k_factor").and_then(|v| v.as_f64()) {
            part.params.k_factor = k;
        }
        if let Some(rw) = args.get("relief_width_mm").and_then(|v| v.as_f64()) {
            part.params.relief_width_mm = rw;
        }
        if let Some(rd) = args.get("relief_depth_mm").and_then(|v| v.as_f64()) {
            part.params.relief_depth_mm = rd;
        }

        if !part.base_width_mm.is_finite()
            || !part.base_depth_mm.is_finite()
            || !part.params.thickness_mm.is_finite()
            || part.base_width_mm <= 0.0
            || part.base_depth_mm <= 0.0
            || part.params.thickness_mm <= 0.0
            || part.base_width_mm > 50_000.0
            || part.base_depth_mm > 50_000.0
            || part.params.thickness_mm > 500.0
        {
            return ToolResult::err(
                "Sheet metal base dimensions (<= 50000 mm) and thickness (<= 500 mm) must be finite and > 0",
                json!({}),
            );
        }

        if let Some(flanges_arr) = args.get("flanges").and_then(|v| v.as_array()) {
            if flanges_arr.len() > 128 {
                return ToolResult::err("sheet_metal flanges exceeds safe limit (128)", json!({}));
            }
            let mut parsed_flanges = Vec::with_capacity(flanges_arr.len());
            for (idx, fl) in flanges_arr.iter().enumerate() {
                let edge_str = fl.get("edge").and_then(|v| v.as_str()).unwrap_or("pos_x");
                let edge = match parse_flange_edge(edge_str) {
                    Ok(e) => e,
                    Err(e) => return ToolResult::err(format!("flanges[{idx}]: {e}"), json!({})),
                };
                let Some(length_mm) = fl.get("length_mm").and_then(|v| v.as_f64()) else {
                    return ToolResult::err(
                        format!("flanges[{idx}] requires numeric 'length_mm'"),
                        json!({}),
                    );
                };
                let angle_deg = fl.get("angle_deg").and_then(|v| v.as_f64()).unwrap_or(90.0);
                let dir_str = fl.get("direction").and_then(|v| v.as_str()).unwrap_or("up");
                let direction = match parse_bend_direction(dir_str) {
                    Ok(d) => d,
                    Err(e) => return ToolResult::err(format!("flanges[{idx}]: {e}"), json!({})),
                };
                parsed_flanges.push(EdgeFlangeSpec {
                    edge,
                    length_mm,
                    angle_deg,
                    direction,
                    bend_radius_mm: fl.get("bend_radius_mm").and_then(|v| v.as_f64()),
                    relief_width_mm: fl.get("relief_width_mm").and_then(|v| v.as_f64()),
                    relief_depth_mm: fl.get("relief_depth_mm").and_then(|v| v.as_f64()),
                });
            }
            part.flanges = parsed_flanges;
        }

        if let Some(holes_arr) = args.get("holes").and_then(|v| v.as_array()) {
            if holes_arr.len() > 128 {
                return ToolResult::err("sheet_metal holes exceeds safe limit (128)", json!({}));
            }
            let mut parsed_holes = Vec::with_capacity(holes_arr.len());
            for (idx, h) in holes_arr.iter().enumerate() {
                let (Some(x_mm), Some(z_mm), Some(diameter_mm)) = (
                    h.get("x_mm").and_then(|v| v.as_f64()),
                    h.get("z_mm")
                        .or_else(|| h.get("y_mm"))
                        .and_then(|v| v.as_f64()),
                    h.get("diameter_mm").and_then(|v| v.as_f64()),
                ) else {
                    return ToolResult::err(
                        format!("holes[{idx}] requires numeric 'x_mm', 'z_mm', and 'diameter_mm'"),
                        json!({}),
                    );
                };
                parsed_holes.push(SheetHoleSpec {
                    x_mm,
                    z_mm,
                    diameter_mm,
                });
            }
            part.holes = parsed_holes;
        }

        if let Some(hems_arr) = args.get("hems").and_then(|v| v.as_array()) {
            let mut parsed_hems = Vec::with_capacity(hems_arr.len());
            for (idx, h) in hems_arr.iter().enumerate() {
                let edge_str = h.get("edge").and_then(|v| v.as_str()).unwrap_or("pos_x");
                let edge = match parse_flange_edge(edge_str) {
                    Ok(e) => e,
                    Err(e) => return ToolResult::err(format!("hems[{idx}]: {e}"), json!({})),
                };
                let Some(leg_length_mm) = h.get("leg_length_mm").and_then(|v| v.as_f64()) else {
                    return ToolResult::err(
                        format!("hems[{idx}] requires numeric 'leg_length_mm'"),
                        json!({}),
                    );
                };
                let gap_mm = h.get("gap_mm").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let dir_str = h.get("direction").and_then(|v| v.as_str()).unwrap_or("up");
                let direction = match parse_bend_direction(dir_str) {
                    Ok(d) => d,
                    Err(e) => return ToolResult::err(format!("hems[{idx}]: {e}"), json!({})),
                };
                parsed_hems.push(SheetHemSpec {
                    edge,
                    leg_length_mm,
                    gap_mm,
                    direction,
                });
            }
            part.hems = parsed_hems;
        }

        if let Some(jogs_arr) = args.get("jogs").and_then(|v| v.as_array()) {
            let mut parsed_jogs = Vec::with_capacity(jogs_arr.len());
            for (idx, j) in jogs_arr.iter().enumerate() {
                let edge_str = j.get("edge").and_then(|v| v.as_str()).unwrap_or("pos_x");
                let edge = match parse_flange_edge(edge_str) {
                    Ok(e) => e,
                    Err(e) => return ToolResult::err(format!("jogs[{idx}]: {e}"), json!({})),
                };
                let (Some(offset_mm), Some(run_mm)) = (
                    j.get("offset_mm").and_then(|v| v.as_f64()),
                    j.get("run_mm").and_then(|v| v.as_f64()),
                ) else {
                    return ToolResult::err(
                        format!("jogs[{idx}] requires numeric 'offset_mm' and 'run_mm'"),
                        json!({}),
                    );
                };
                let angle_deg = j.get("angle_deg").and_then(|v| v.as_f64()).unwrap_or(45.0);
                let dir_str = j.get("direction").and_then(|v| v.as_str()).unwrap_or("up");
                let direction = match parse_bend_direction(dir_str) {
                    Ok(d) => d,
                    Err(e) => return ToolResult::err(format!("jogs[{idx}]: {e}"), json!({})),
                };
                parsed_jogs.push(SheetJogSpec {
                    edge,
                    offset_mm,
                    run_mm,
                    angle_deg,
                    direction,
                });
            }
            part.jogs = parsed_jogs;
        }

        let flat_pattern = match compute_flat_pattern(&part) {
            Ok(fp) => fp,
            Err(e) => return ToolResult::err(e, json!({ "name": part.name })),
        };

        let feat_name = part.name.clone();
        let part_for_doc = part.clone();
        let mut written_dxf: Option<String> = None;
        let mut written_svg: Option<String> = None;
        match self.run_transactional_with_commit_hook(
            dry_run,
            auto_rollback,
            |doc| {
                let fid = doc.add_sheet_metal(feat_name, part_for_doc);
                Ok((Some(fid), json!({ "type": "sheet_metal" })))
            },
            |_out| {
                let mut created_new_dxf: Option<PathBuf> = None;
                if let Some(ref p) = dxf_path {
                    let existed = p.exists();
                    if let Some(parent) = p.parent() {
                        if !parent.as_os_str().is_empty() {
                            let _ = std::fs::create_dir_all(parent);
                        }
                    }
                    let dxf = export_flat_pattern_dxf(&flat_pattern);
                    if let Err(e) = std::fs::write(p, dxf.as_bytes()) {
                        return Err(ToolResult::err(
                            format!("Failed to write Laser-DXF: {e}"),
                            json!({ "dxf_out_path": p.to_string_lossy(), "rolled_back": true }),
                        ));
                    }
                    if !existed {
                        created_new_dxf = Some(p.clone());
                    }
                    written_dxf = Some(p.to_string_lossy().into_owned());
                }
                if let Some(ref p) = svg_path {
                    if let Some(parent) = p.parent() {
                        if !parent.as_os_str().is_empty() {
                            let _ = std::fs::create_dir_all(parent);
                        }
                    }
                    let svg = export_flat_pattern_svg(&flat_pattern);
                    if let Err(e) = std::fs::write(p, svg.as_bytes()) {
                        if let Some(new_dxf) = created_new_dxf {
                            let _ = std::fs::remove_file(new_dxf);
                        }
                        return Err(ToolResult::err(
                            format!("Failed to write Flat-Pattern SVG: {e}"),
                            json!({ "svg_out_path": p.to_string_lossy(), "rolled_back": true }),
                        ));
                    }
                    written_svg = Some(p.to_string_lossy().into_owned());
                }
                Ok(())
            },
        ) {
            Ok((fid, mut payload)) => {
                let volume_mm3 = payload["mass_properties"]["volume_mm3"]
                    .as_f64()
                    .unwrap_or(0.0);
                payload["feature_id"] = json!(fid);
                payload["name"] = json!(part.name);
                payload["flat_width_mm"] = json!(flat_pattern.flat_width_mm);
                payload["flat_height_mm"] = json!(flat_pattern.flat_height_mm);
                payload["blank_area_mm2"] = json!(flat_pattern.blank_area_mm2);
                payload["bend_lines"] = json!(flat_pattern.bend_lines);
                payload["holes_count"] = json!(flat_pattern.holes.len());
                payload["volume_mm3"] = json!(volume_mm3);
                if let Some(p) = written_dxf {
                    payload["dxf_out_path"] = json!(p);
                }
                if let Some(p) = written_svg {
                    payload["svg_out_path"] = json!(p);
                }
                ToolResult::ok(payload)
            }
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 29: cad_iso286_fit
    // -------------------------------------------------------------------------
    fn tool_iso286_fit(&self, args: &Value) -> ToolResult {
        let nominal = match args
            .get("nominal_mm")
            .or_else(|| args.get("nominal_dia_mm"))
            .and_then(|v| v.as_f64())
        {
            Some(v) if v.is_finite() && v > 0.0 => v,
            _ => {
                return ToolResult::err(
                    "cad_iso286_fit requires finite positive 'nominal_mm' (or 'nominal_dia_mm')",
                    json!({}),
                );
            }
        };
        if let (Some(hole), Some(shaft)) = (
            args.get("hole_zone").and_then(|v| v.as_str()),
            args.get("shaft_zone").and_then(|v| v.as_str()),
        ) {
            match hainbuch_core::iso286::evaluate_fit_pair(nominal, hole, shaft) {
                Ok(fit) => ToolResult::ok(serde_json::to_value(&fit).unwrap_or_default()),
                Err(e) => ToolResult::err(e, json!({})),
            }
        } else if let Some(zone) = args
            .get("zone")
            .or_else(|| args.get("hole_zone"))
            .or_else(|| args.get("shaft_zone"))
            .and_then(|v| v.as_str())
        {
            match hainbuch_core::iso286::evaluate_iso286(nominal, zone) {
                Ok(dev) => ToolResult::ok(serde_json::to_value(&dev).unwrap_or_default()),
                Err(e) => ToolResult::err(e, json!({})),
            }
        } else {
            ToolResult::err(
                "cad_iso286_fit requires 'zone' (e.g. 'H7') or ('hole_zone' + 'shaft_zone')",
                json!({}),
            )
        }
    }

    // -------------------------------------------------------------------------
    // Tool 30: cad_diff_models
    // -------------------------------------------------------------------------
    fn tool_diff_models(&self, args: &Value) -> ToolResult {
        let mut other_doc = if let Some(path_str) =
            args.get("compare_path").and_then(|v| v.as_str())
        {
            let p = match self.resolve_sandboxed_path(path_str) {
                Ok(p) => p,
                Err(e) => return ToolResult::err(e, json!({})),
            };
            match PartDocument::load_from_file(&p) {
                Ok(d) => d,
                Err(e) => {
                    return ToolResult::err(format!("Failed to load compare_path: {e}"), json!({}))
                }
            }
        } else if let Some(doc_val) = args.get("compare_doc") {
            let serialized = match serde_json::to_string(doc_val) {
                Ok(s) => s,
                Err(e) => {
                    return ToolResult::err(format!("Invalid compare_doc JSON: {e}"), json!({}))
                }
            };
            match PartDocument::from_json_str(&serialized) {
                Ok(d) => d,
                Err(e) => {
                    return ToolResult::err(format!("Invalid compare_doc JSON: {e}"), json!({}))
                }
            }
        } else {
            return ToolResult::err(
                "cad_diff_models requires 'compare_path' (.hcad) or 'compare_doc' (PartDocument JSON)",
                json!({}),
            );
        };
        if other_doc.features.len() > 256 {
            return ToolResult::err(
                "compare_doc exceeds maximum allowed feature count (256)",
                json!({}),
            );
        }
        // Security: enforce workspace sandbox & path canonicalization on ImportedStep paths inside compare_doc/compare_path
        if let Err(msg) = self.canonicalize_part_paths_in_place(
            &mut other_doc,
            self.hcproj_temp_dir.as_ref().map(|d| d.path()),
        ) {
            return ToolResult::err(msg, json!({}));
        }
        let report =
            hainbuch_core::diff::diff_part_documents(&self.doc, &other_doc, self.deflection);
        ToolResult::ok(serde_json::to_value(&report).unwrap_or_default())
    }

    // -------------------------------------------------------------------------
    // Tool 31: cad_convert_sheet_metal
    // -------------------------------------------------------------------------
    fn tool_convert_sheet_metal(&mut self, args: &Value) -> ToolResult {
        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        let dxf_path = match args
            .get("dxf_out_path")
            .or_else(|| args.get("export_dxf_path"))
        {
            None | Some(Value::Null) => None,
            Some(v) => {
                let Some(dxf_str) = v.as_str() else {
                    return ToolResult::err(
                        "dxf_out_path / export_dxf_path must be a string",
                        json!({}),
                    );
                };
                match self.resolve_sandboxed_output_path(dxf_str) {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "dxf_out_path": dxf_str })),
                }
            }
        };
        let svg_path = match args
            .get("svg_out_path")
            .or_else(|| args.get("export_svg_path"))
        {
            None | Some(Value::Null) => None,
            Some(v) => {
                let Some(svg_str) = v.as_str() else {
                    return ToolResult::err(
                        "svg_out_path / export_svg_path must be a string",
                        json!({}),
                    );
                };
                match self.resolve_sandboxed_output_path(svg_str) {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "svg_out_path": svg_str })),
                }
            }
        };
        let Some(solid) = self.last_build.solid.as_ref() else {
            return ToolResult::err("No active 3D solid to convert to sheet metal", json!({}));
        };
        let name = args
            .get("name")
            .and_then(|v| v.as_str())
            .unwrap_or(&self.doc.name);
        let sm_part = match hainbuch_core::sheet_metal::convert_solid_to_sheet_metal(solid, name) {
            Ok(p) => p,
            Err(e) => return ToolResult::err(e, json!({})),
        };
        let fp = match hainbuch_core::sheet_metal::compute_flat_pattern(&sm_part) {
            Ok(f) => f,
            Err(e) => return ToolResult::err(e, json!({})),
        };

        let feat_name = sm_part.name.clone();
        let part_for_doc = sm_part.clone();
        let mut written_dxf: Option<String> = None;
        let mut written_svg: Option<String> = None;
        match self.run_transactional_with_commit_hook(
            dry_run,
            auto_rollback,
            move |doc| {
                for f in &mut doc.features {
                    f.suppressed = true;
                }
                let fid = doc.add_sheet_metal(feat_name, part_for_doc);
                Ok((Some(fid), json!({ "type": "sheet_metal" })))
            },
            |_out| {
                let mut created_new_dxf: Option<PathBuf> = None;
                if let Some(ref p) = dxf_path {
                    let existed = p.exists();
                    if let Some(parent) = p.parent() {
                        if !parent.as_os_str().is_empty() {
                            let _ = std::fs::create_dir_all(parent);
                        }
                    }
                    let dxf = hainbuch_core::sheet_metal::export_flat_pattern_dxf(&fp);
                    if let Err(e) = std::fs::write(p, dxf) {
                        return Err(ToolResult::err(
                            format!("Failed writing Laser-DXF: {e}"),
                            json!({ "dxf_out_path": p.to_string_lossy(), "rolled_back": true }),
                        ));
                    }
                    if !existed {
                        created_new_dxf = Some(p.clone());
                    }
                    written_dxf = Some(p.display().to_string());
                }
                if let Some(ref p) = svg_path {
                    if let Some(parent) = p.parent() {
                        if !parent.as_os_str().is_empty() {
                            let _ = std::fs::create_dir_all(parent);
                        }
                    }
                    let svg = export_flat_pattern_svg(&fp);
                    if let Err(e) = std::fs::write(p, svg.as_bytes()) {
                        if let Some(new_dxf) = created_new_dxf {
                            let _ = std::fs::remove_file(new_dxf);
                        }
                        return Err(ToolResult::err(
                            format!("Failed writing Flat-Pattern SVG: {e}"),
                            json!({ "svg_out_path": p.to_string_lossy(), "rolled_back": true }),
                        ));
                    }
                    written_svg = Some(p.display().to_string());
                }
                Ok(())
            },
        ) {
            Ok((fid, mut payload)) => {
                payload["feature_id"] = json!(fid);
                payload["name"] = json!(sm_part.name);
                payload["thickness_mm"] = json!(sm_part.params.thickness_mm);
                payload["k_factor"] = json!(sm_part.params.k_factor);
                payload["base_width_mm"] = json!(sm_part.base_width_mm);
                payload["base_depth_mm"] = json!(sm_part.base_depth_mm);
                payload["holes_detected"] = json!(sm_part.holes.len());
                payload["flat_width_mm"] = json!(fp.flat_width_mm);
                payload["flat_height_mm"] = json!(fp.flat_height_mm);
                payload["dxf_out_path"] = json!(written_dxf);
                if let Some(p) = written_svg {
                    payload["svg_out_path"] = json!(p);
                }
                ToolResult::ok(payload)
            }
            Err(err_res) => err_res,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 32: cad_plan_engineering_design
    // -------------------------------------------------------------------------
    fn tool_plan_engineering_design(&self, args: &Value) -> ToolResult {
        let mut req_val = args.clone();
        if let Some(mat_str) = args.get("material").and_then(|v| v.as_str()) {
            let Some(mat) = MaterialKind::from_str_alias(mat_str) else {
                return ToolResult::err(
                    format!("Unknown material alias '{mat_str}'"),
                    json!({ "material": mat_str }),
                );
            };
            if let Some(obj) = req_val.as_object_mut() {
                obj.insert(
                    "material".into(),
                    serde_json::to_value(mat).unwrap_or_default(),
                );
            }
        }
        let req: hainbuch_core::verify::DesignRequirements = match serde_json::from_value(req_val) {
            Ok(r) => r,
            Err(e) => {
                return ToolResult::err(
                    format!("Invalid design requirements payload: {e}"),
                    json!({}),
                );
            }
        };
        let plan = hainbuch_core::verify::plan_engineering_design(&req);
        ToolResult::ok(serde_json::to_value(&plan).unwrap_or_default())
    }

    // -------------------------------------------------------------------------
    // Tool 33: cad_verify_engineering
    // -------------------------------------------------------------------------
    fn tool_verify_engineering(&mut self, args: &Value) -> ToolResult {
        let parsed = match parse_strict_verify_engineering_args(args) {
            Ok(p) => p,
            Err((msg, details)) => {
                self.engage_verification_gate_failed(format!(
                    "Invalid verification arguments: {msg}"
                ));
                return ToolResult::err(msg, details);
            }
        };
        let effective_deflection = parsed.deflection_mm.unwrap_or(self.deflection);
        if self.doc.has_external_linked_cad_sources() {
            let pre_audit = self.doc.audit_linked_cad_sources(Some(&self.last_build));
            if pre_audit.drift_detected {
                self.rebuild();
                self.bump_doc_revision_and_invalidate_verification("linked_source_drift");
                self.sync_session_evidence_if_present();
            }
        }
        let mut report = hainbuch_core::verify::verify_part_engineering(
            &self.doc,
            &parsed.spec,
            effective_deflection,
        );
        let drawing_only_gdt_count = self.drawing_only_gdt_count();
        let _ = report.apply_drawing_only_gdt_gate(
            drawing_only_gdt_count,
            parsed.pmi_verification_scope,
            parsed.spec.verify_pmi_gdt,
        );
        let parsed_scenario = parsed.coupled_scenario;
        let coupled_envelope = parsed_scenario.as_ref().map(|sc| {
            hainbuch_core::engineering::evaluate_coupled_engineering_envelope(
                &self.doc,
                &self.last_build,
                sc,
            )
        });
        let selected_policy = parsed.selected_policy;
        let hmac_key_id = parsed.hmac_key_id.as_deref();
        if hmac_key_id.is_some() && parsed.hmac_secret_env.is_none() {
            let msg = "HMAC signing requested via 'hmac_key_id' without required 'hmac_secret_env' — refusing unsigned verification".to_string();
            self.engage_verification_gate_failed(msg.clone());
            return ToolResult::err(
                msg,
                json!({
                    "hmac_key_id": hmac_key_id,
                    "hmac_secret_env": Value::Null,
                    "overall_verdict": OverallEngineeringVerdict::Fail,
                }),
            );
        }
        let hmac_secret_bytes: Option<Vec<u8>> = match parsed.hmac_secret_env.as_deref() {
            Some(env_name) => match std::env::var(env_name) {
                Ok(val) if !val.trim().is_empty() && val.len() >= 16 => Some(val.into_bytes()),
                Ok(_) => {
                    let msg = format!(
                        "Environment variable '{env_name}' for HMAC signing is empty or shorter than 16 bytes"
                    );
                    self.engage_verification_gate_failed(msg.clone());
                    return ToolResult::err(
                        msg,
                        json!({
                            "hmac_key_id": hmac_key_id,
                            "hmac_secret_env": env_name,
                            "overall_verdict": OverallEngineeringVerdict::Fail,
                        }),
                    );
                }
                Err(_) => {
                    let msg =
                        format!("Environment variable '{env_name}' for HMAC signing is not set");
                    self.engage_verification_gate_failed(msg.clone());
                    return ToolResult::err(
                        msg,
                        json!({
                            "hmac_key_id": hmac_key_id,
                            "hmac_secret_env": env_name,
                            "overall_verdict": OverallEngineeringVerdict::Fail,
                        }),
                    );
                }
            },
            None => None,
        };
        let build_evidence_graph = parsed.build_evidence_graph
            || selected_policy.is_some()
            || !parsed.physical_validations.is_empty()
            || hmac_secret_bytes.is_some();

        let mut fem_sync_outcome: Option<hainbuch_core::evidence::FemEvidenceSyncOutcome> = None;
        let mut evidence_graph = if build_evidence_graph {
            let sc = parsed_scenario
                .clone()
                .unwrap_or_else(|| self.evidence_scenario.clone());
            let eval_policy = selected_policy
                .clone()
                .unwrap_or_else(hainbuch_core::evidence::ValidationPolicy::concept_design);
            let mut working_eg = match self.evidence_graph.clone() {
                Some(mut existing) => {
                    let expected_cfg_arg = if sc.structural_fem_load_case.is_some() {
                        None
                    } else {
                        self.last_fem_config.as_ref()
                    };
                    let outcome = existing.sync_fem_evidence_for_live_model(
                        &self.doc,
                        &self.last_build,
                        expected_cfg_arg,
                        &sc,
                        &eval_policy,
                    );
                    fem_sync_outcome = Some(outcome);
                    existing
                }
                None => hainbuch_core::evidence::EngineeringEvidenceGraph::build(
                    &self.doc,
                    &self.last_build,
                    &sc,
                ),
            };
            for item in &parsed.physical_validations {
                if let Err(e) = working_eg.record_physical_validation(
                    &item.node_id,
                    &item.test_report_ref,
                    item.measured_uncertainty,
                    item.unit.as_deref(),
                    item.passed_physical_test,
                ) {
                    let msg = format!(
                        "Invalid physical validation record for '{}': {e}",
                        item.node_id
                    );
                    self.engage_verification_gate_failed(msg.clone());
                    return ToolResult::err(msg, json!({ "node_id": item.node_id }));
                }
            }
            if let Some(ref secret) = hmac_secret_bytes {
                let key_id = hmac_key_id.unwrap_or("hainbuch-mcp-hmac-v1");
                if let Err(e) = working_eg.sign_certificate_hmac(key_id, secret) {
                    let msg = format!("Failed to sign Evidence Graph certificate: {e}");
                    self.engage_verification_gate_failed(msg.clone());
                    return ToolResult::err(msg, json!({}));
                }
            }
            if let Some(ref outcome) = fem_sync_outcome {
                if let Some(ref restored_cfg) = outcome.restored_fem_config {
                    self.last_fem_config = Some(restored_cfg.clone());
                }
            }
            if let Some(explicit_sc) = parsed_scenario {
                self.evidence_scenario = explicit_sc;
            }
            self.evidence_graph = Some(working_eg.clone());
            Some(working_eg)
        } else {
            None
        };
        let release_decision = match (&evidence_graph, &selected_policy) {
            (Some(eg), Some(policy)) => {
                Some(eg.evaluate_release_with_key(policy, hmac_secret_bytes.as_deref()))
            }
            _ => None,
        };
        let overall_verdict = report.apply_evidence_gates(
            coupled_envelope.as_ref().map(|c| c.passed),
            evidence_graph.as_ref(),
            release_decision.as_ref(),
        );
        let release_allowed = overall_verdict.is_pass()
            && report.drawing_release_allowed
            && report.unverified_drawing_only_gdt_count == 0
            && evidence_graph.as_ref().is_none_or(|g| g.release_allowed)
            && release_decision.as_ref().is_none_or(|d| d.release_allowed);
        let passed = report.overall_passed && overall_verdict.is_pass() && release_allowed;

        // Bind or invalidate session-level VerifiedModelBinding immediately!
        self.verification_gate_engaged = true;
        let recorded_binding = if passed {
            let binding = VerifiedModelBinding {
                identity: self.current_model_verification_identity(),
                criteria_digest_sha256: parsed.criteria_digest_sha256.clone(),
                validation_policy: parsed.validation_policy_name.clone(),
                overall_verdict,
                release_allowed: true,
                verification_certificate_sha256: report.verification_certificate_sha256.clone(),
            };
            self.verified_model_binding = Some(binding.clone());
            self.last_verification_invalidation_reason = None;
            Some(binding)
        } else {
            self.verified_model_binding = None;
            self.last_verification_invalidation_reason = Some(format!(
                "Verification did not pass (overall_verdict={}, release_allowed={release_allowed})",
                overall_verdict.as_str()
            ));
            None
        };

        let fem_telemetry = evidence_graph
            .as_ref()
            .and_then(|eg| eg.structural_fem_telemetry());
        let fem_ledger_statuses = evidence_graph
            .as_ref()
            .map(|eg| eg.structural_fem_ledger_statuses())
            .filter(|v| !v.is_empty());
        let annotated_model_pmi_count = report
            .gdt_metrology
            .as_ref()
            .map_or(self.doc.pmi_gdt.len(), |g| g.annotated_model_pmi_count);
        let evaluated_gdt_count = report
            .gdt_metrology
            .as_ref()
            .map_or(0, |g| g.evaluated_gdt_count);
        let cad_check_passed = overall_verdict.is_pass();
        let (drawing_approval_valid, drawing_release_status, drawing_approval_invalidation_reason) =
            self.evaluate_drawing_release_state();
        let release_scope_note = if release_allowed && drawing_approval_valid {
            "Automatische CAD-Pruefung bestanden und formale Fertigungszeichnung ist gueltig freigegeben"
        } else if release_allowed && drawing_release_status == "INVALIDATED_STALE" {
            "Automatische CAD-Pruefung bestanden (bereit fuer neue Zeichnungsfreigabe); bestehende Zeichnungsfreigabe ist nach Aenderung ungueltig (ENTWURF)"
        } else if release_allowed {
            "Automatische CAD-Pruefung bestanden (bereit fuer Zeichnungsfreigabe); Fertigungszeichnung ist noch ENTWURF ohne formale Freigabe"
        } else {
            "Automatische CAD-Pruefung/Freigabe-Gate nicht bestanden — Freigabe gesperrt"
        };

        let mut payload = serde_json::to_value(&report).unwrap_or_default();
        if let Some(obj) = payload.as_object_mut() {
            obj.insert("ok".into(), json!(passed));
            obj.insert(
                "overall_verdict".into(),
                serde_json::to_value(overall_verdict)
                    .unwrap_or_else(|_| json!(overall_verdict.as_str())),
            );
            obj.insert("overall_passed".into(), json!(passed));
            obj.insert("cad_check_passed".into(), json!(cad_check_passed));
            obj.insert("release_allowed".into(), json!(release_allowed));
            obj.insert(
                "drawing_approval_valid".into(),
                json!(drawing_approval_valid),
            );
            obj.insert(
                "drawing_release_status".into(),
                json!(drawing_release_status),
            );
            obj.insert("release_scope_note".into(), json!(release_scope_note));
            if let Some(ref drw_inv_reason) = drawing_approval_invalidation_reason {
                obj.insert(
                    "drawing_approval_invalidation_reason".into(),
                    json!(drw_inv_reason),
                );
            }
            if let Some(ref rep_audit) = report.linked_source_audit {
                self.attach_document_provenance_fields_with_audit(obj, rep_audit);
            } else {
                self.attach_document_provenance_fields(obj);
            }
            obj.insert(
                "annotated_model_pmi_count".into(),
                json!(annotated_model_pmi_count),
            );
            obj.insert("evaluated_gdt_count".into(), json!(evaluated_gdt_count));
            let (
                ver_authoritative_threads,
                ver_inferred_thread_hints,
                ver_authoritative_thread_count,
                ver_inferred_thread_hint_count,
            ) = Self::split_threads_authoritative_vs_inferred(&self.last_build.detected_threads);
            obj.insert("authoritative_threads".into(), ver_authoritative_threads);
            obj.insert(
                "authoritative_thread_count".into(),
                json!(ver_authoritative_thread_count),
            );
            obj.insert("inferred_thread_hints".into(), ver_inferred_thread_hints);
            obj.insert(
                "inferred_thread_hint_count".into(),
                json!(ver_inferred_thread_hint_count),
            );
            obj.insert(
                "criteria_digest_sha256".into(),
                json!(parsed.criteria_digest_sha256),
            );
            obj.insert(
                "verified_model_binding".into(),
                match recorded_binding {
                    Some(ref b) => serde_json::to_value(b).unwrap_or(Value::Null),
                    None => Value::Null,
                },
            );
            if let Some(ref pol_name) = parsed.validation_policy_name {
                obj.insert("validation_policy".into(), json!(pol_name));
            }
            if let Some(ce) = coupled_envelope {
                obj.insert(
                    "coupled_envelope".into(),
                    serde_json::to_value(&ce).unwrap_or_default(),
                );
            }
            if let Some(eg) = evidence_graph.take() {
                obj.insert(
                    "evidence_graph".into(),
                    serde_json::to_value(&eg).unwrap_or_default(),
                );
            }
            if let Some(rd) = release_decision {
                obj.insert(
                    "policy_evaluation".into(),
                    serde_json::to_value(&rd.policy_report).unwrap_or_default(),
                );
                obj.insert(
                    "release_decision".into(),
                    serde_json::to_value(&rd).unwrap_or_default(),
                );
            }
            if let Some(tel) = fem_telemetry {
                obj.insert(
                    "structural_fem_telemetry".into(),
                    serde_json::to_value(&tel).unwrap_or_default(),
                );
            }
            if let Some(ledger) = fem_ledger_statuses {
                obj.insert(
                    "structural_fem_ledger".into(),
                    serde_json::to_value(&ledger).unwrap_or_default(),
                );
            }
            if let Some(outcome) = fem_sync_outcome {
                obj.insert(
                    "fem_sync_status".into(),
                    json!(format!("{:?}", outcome.status)),
                );
                obj.insert(
                    "fem_stale_reasons".into(),
                    serde_json::to_value(&outcome.stale_reasons).unwrap_or_default(),
                );
            }
        }
        ToolResult {
            payload,
            image_png_base64: None,
            is_error: false,
        }
    }

    // -------------------------------------------------------------------------
    // Tool 34: cad_tolerance_scan
    // -------------------------------------------------------------------------
    fn tool_tolerance_scan(&self, args: &Value) -> ToolResult {
        let mode = args
            .get("mode")
            .and_then(|v| v.as_str())
            .unwrap_or("scan")
            .trim()
            .to_ascii_lowercase();

        if mode == "clamping_curve" {
            let geom_check = if self.active_target_is_assembly {
                if let Some(ref asm) = self.last_assembly {
                    validate_assembly_geometry_for_tolerance_scan(
                        asm,
                        self.last_assembly_build.as_ref(),
                    )
                } else {
                    validate_part_geometry_for_tolerance_scan(&self.doc, &self.last_build)
                }
            } else {
                validate_part_geometry_for_tolerance_scan(&self.doc, &self.last_build)
            };
            if let Err(e) = geom_check {
                return ToolResult::err(
                    e.to_string(),
                    json!({
                        "mode": "clamping_curve",
                        "geometry_valid": false,
                        "passed": false,
                        "overall_verdict": OverallEngineeringVerdict::Fail,
                        "verdict_reason": e.to_string(),
                        "error_code": TOLERANCE_GEOMETRY_INVALID_CODE,
                    }),
                );
            }
            let mut ccfg = hainbuch_core::clamping::infer_clamping_config_from_part(
                &self.doc,
                &self.last_build,
            );
            if let Some(v) = args.get("axial_draw_force_n").and_then(|v| v.as_f64()) {
                ccfg.axial_draw_force_n = v;
            }
            if let Some(v) = args.get("cone_half_angle_deg").and_then(|v| v.as_f64()) {
                ccfg.cone_half_angle_deg = v;
            }
            if let Some(v) = args.get("cone_friction_mu").and_then(|v| v.as_f64()) {
                ccfg.cone_friction_mu = v;
            }
            if let Some(v) = args.get("guide_friction_mu").and_then(|v| v.as_f64()) {
                ccfg.guide_friction_mu = v;
            }
            if let Some(v) = args.get("collet_return_force_n").and_then(|v| v.as_f64()) {
                ccfg.collet_return_force_n = v;
            }
            if let Some(v) = args.get("segment_count").and_then(|v| v.as_u64()) {
                ccfg.segment_count = v as u32;
            }
            if let Some(v) = args.get("segment_mass_kg").and_then(|v| v.as_f64()) {
                ccfg.segment_mass_kg = v;
            }
            if let Some(v) = args.get("segment_cg_radius_mm").and_then(|v| v.as_f64()) {
                ccfg.segment_cg_radius_mm = v;
            }
            if let Some(v) = args
                .get("workpiece_od_mm")
                .or_else(|| args.get("workpiece_dia_mm"))
                .and_then(|v| v.as_f64())
            {
                ccfg.workpiece_od_mm = v;
            }
            if let Some(v) = args.get("workpiece_id_mm").and_then(|v| v.as_f64()) {
                ccfg.workpiece_id_mm = v;
            }
            if let Some(v) = args
                .get("clamping_length_mm")
                .or_else(|| args.get("cone_contact_length_mm"))
                .and_then(|v| v.as_f64())
            {
                ccfg.clamping_length_mm = v;
            }
            if let Some(mat_s) = args.get("workpiece_material").and_then(|v| v.as_str()) {
                if let Some(mk) = MaterialKind::from_str_alias(mat_s) {
                    ccfg.workpiece_material = mk;
                } else {
                    return ToolResult::err(
                        format!(
                            "Unbekanntes Werkstück-Material '{mat_s}'. Unterstützte Materialien: 42CrMo4, Aluminum6061, Stainless304, TitaniumTi6Al4V, BrassCuZn39Pb3, PomDelrin, CarbonFiberCFRP, Inconel718, MagnesiumAZ91D, CarbonCeramicCCMR, RubberMotorsport."
                        ),
                        json!({ "workpiece_material": mat_s }),
                    );
                }
            }
            if let Some(v) = args.get("workpiece_friction_mu").and_then(|v| v.as_f64()) {
                ccfg.workpiece_friction_mu = v;
            }
            if let Some(v) = args.get("cutting_torque_nm").and_then(|v| v.as_f64()) {
                ccfg.cutting_torque_nm = v;
            }
            if let Some(v) = args.get("axial_cutting_force_n").and_then(|v| v.as_f64()) {
                ccfg.axial_cutting_force_n = v;
            }
            if let Some(v) = args.get("delta_temp_c").and_then(|v| v.as_f64()) {
                ccfg.delta_temp_c = v;
            }
            if let Some(v) = args
                .get("operating_rpm")
                .or_else(|| args.get("spindle_rpm"))
                .and_then(|v| v.as_f64())
            {
                ccfg.operating_rpm = v;
            }
            if let Some(v) = args.get("max_rpm").and_then(|v| v.as_f64()) {
                ccfg.max_rpm = v;
            }
            if let Some(v) = args.get("min_safety_factor").and_then(|v| v.as_f64()) {
                ccfg.min_safety_factor = v;
            }
            if let Some(v) = args.get("manufacturer_max_rpm").and_then(|v| v.as_f64()) {
                ccfg.manufacturer_max_rpm = Some(v);
            }
            if let Some(v) = args
                .get("friction_uncertainty_pct")
                .and_then(|v| v.as_f64())
            {
                ccfg.friction_uncertainty_pct = v;
            }
            let calibration_report = match args.get("measured_rpm_force_n") {
                Some(arr_val) if !arr_val.is_null() => {
                    let pts: Vec<(f64, f64)> = match serde_json::from_value(arr_val.clone()) {
                        Ok(p) => p,
                        Err(e) => {
                            return ToolResult::err(
                                format!("Invalid 'measured_rpm_force_n' (expected [[rpm, force_n], ...]): {e}"),
                                json!({ "mode": "clamping_curve" }),
                            );
                        }
                    };
                    match hainbuch_core::clamping::calibrate_clamping_from_measurements(&ccfg, &pts)
                    {
                        Ok(cal) => {
                            if cal.accepted {
                                ccfg = cal.calibrated_config.clone();
                            }
                            Some(cal)
                        }
                        Err(e) => {
                            return ToolResult::err(e, json!({ "mode": "clamping_curve" }));
                        }
                    }
                }
                _ => None,
            };
            return match hainbuch_core::clamping::analyze_clamping_system(&ccfg) {
                Ok(rep) => {
                    let cal_ok = calibration_report.as_ref().is_none_or(|c| c.accepted);
                    let mut payload = serde_json::to_value(&rep).unwrap_or_default();
                    if let Some(obj) = payload.as_object_mut() {
                        obj.insert("ok".into(), json!(cal_ok));
                        obj.insert("mode".into(), json!("clamping_curve"));
                        if let Some(cal) = calibration_report {
                            obj.insert(
                                "calibration".into(),
                                serde_json::to_value(&cal).unwrap_or_default(),
                            );
                        }
                    }
                    ToolResult::ok(payload)
                }
                Err(e) => ToolResult::err(e, json!({ "mode": "clamping_curve" })),
            };
        }
        if mode == "monte_carlo_3d" {
            let mut mc_cfg = default_part_monte_carlo_config();
            if let Some(src_val) = args.get("sources") {
                match serde_json::from_value(src_val.clone()) {
                    Ok(s) => mc_cfg.sources = s,
                    Err(e) => {
                        return ToolResult::err(
                            format!("Invalid monte_carlo_3d 'sources': {e}"),
                            json!({}),
                        );
                    }
                }
            }
            if let Some(v) = args
                .get("eval_overhang_mm")
                .or_else(|| args.get("cutting_overhang_mm"))
                .and_then(|v| v.as_f64())
            {
                mc_cfg.eval_overhang_mm = v;
            }
            if let Some(v) = args
                .get("target_max_tir_um")
                .or_else(|| args.get("target_max_runout_um"))
                .and_then(|v| v.as_f64())
            {
                mc_cfg.target_max_tir_um = v;
            }
            if let Some(v) = args.get("min_required_cpk").and_then(|v| v.as_f64()) {
                mc_cfg.min_required_cpk = v;
            }
            if let Some(v) = args.get("sample_count").and_then(|v| v.as_u64()) {
                mc_cfg.sample_count = v as usize;
            }
            if let Some(v) = args
                .get("seed")
                .or_else(|| args.get("halton_seed"))
                .and_then(|v| v.as_u64())
            {
                mc_cfg.seed = v;
            }
            let mc_res = if self.active_target_is_assembly {
                if let Some(ref asm) = self.last_assembly {
                    run_3d_monte_carlo_for_assembly_checked(
                        asm,
                        self.last_assembly_build.as_ref(),
                        &mc_cfg,
                    )
                } else {
                    run_3d_monte_carlo_for_part_checked(&self.doc, &self.last_build, &mc_cfg)
                }
            } else {
                run_3d_monte_carlo_for_part_checked(&self.doc, &self.last_build, &mc_cfg)
            };
            let rep = match mc_res {
                Ok(r) => r,
                Err(e) => {
                    return ToolResult::err(
                        e.to_string(),
                        json!({
                            "mode": "monte_carlo_3d",
                            "geometry_valid": false,
                            "passed": false,
                            "target_runout_met": false,
                            "overall_verdict": OverallEngineeringVerdict::Fail,
                            "verdict_reason": e.to_string(),
                            "error_code": TOLERANCE_GEOMETRY_INVALID_CODE,
                        }),
                    );
                }
            };
            let mc_ok = rep.geometry_valid
                && rep.report.passed
                && rep.target_runout_met
                && rep.cpk_target_met
                && rep.overall_verdict != OverallEngineeringVerdict::Fail;
            let mut payload = serde_json::to_value(&rep).unwrap_or_default();
            if let Some(obj) = payload.as_object_mut() {
                obj.insert("ok".into(), json!(mc_ok));
                obj.insert("mode".into(), json!("monte_carlo_3d"));
                obj.insert("p99_runout_um".into(), json!(rep.report.p9973_tir_um));
            }
            return ToolResult::ok(payload);
        }

        if !matches!(
            mode.as_str(),
            "scan" | "defeature_preview" | "export_calculix" | "run_calculix" | "full"
        ) {
            return ToolResult::err(
                format!("Unknown cad_tolerance_scan mode '{mode}'"),
                json!({ "valid": ["scan", "defeature_preview", "export_calculix", "run_calculix", "full", "clamping_curve", "monte_carlo_3d"] }),
            );
        }

        // Security: validate output_path against workspace sandbox immediately if supplied
        let validated_out_path: Option<PathBuf> = match args.get("output_path") {
            None | Some(Value::Null) => None,
            Some(v) => {
                let Some(raw_out) = v.as_str() else {
                    return ToolResult::err("'output_path' must be a string", json!({}));
                };
                let resolved = match self.resolve_sandboxed_output_path(raw_out) {
                    Ok(p) => p,
                    Err(e) => return ToolResult::err(e, json!({ "output_path": raw_out })),
                };
                if std::fs::symlink_metadata(&resolved).is_ok_and(|m| m.file_type().is_symlink()) {
                    return ToolResult::err(
                        format!(
                            "CalculiX output target '{}' cannot be a symlink",
                            resolved.display()
                        ),
                        json!({ "output_path": raw_out }),
                    );
                }
                Some(resolved)
            }
        };

        if mode == "export_calculix" && validated_out_path.is_none() {
            return ToolResult::err(
                "cad_tolerance_scan mode='export_calculix' requires 'output_path' (.inp)",
                json!({}),
            );
        }

        // Security: if assembly_path is supplied, validate through workspace sandbox & canonicalize embedded paths
        let loaded_asm_opt: Option<(AssemblyDocument, String)> = match args.get("assembly_path") {
            None | Some(Value::Null) => None,
            Some(v) => {
                let Some(raw_asm) = v.as_str() else {
                    return ToolResult::err("'assembly_path' must be a string", json!({}));
                };
                if raw_asm.trim().is_empty() {
                    None
                } else {
                    let resolved_asm = match self.resolve_sandboxed_path(raw_asm) {
                        Ok(p) => p,
                        Err(e) => return ToolResult::err(e, json!({ "assembly_path": raw_asm })),
                    };
                    let mut asm = match AssemblyDocument::load_from_file(&resolved_asm) {
                        Ok(a) => a,
                        Err(e) => {
                            return ToolResult::err(
                                format!("Failed to load assembly '{raw_asm}': {e}"),
                                json!({ "assembly_path": raw_asm }),
                            );
                        }
                    };
                    if let Err(e) = self.canonicalize_assembly_paths_in_place(&mut asm, None) {
                        return ToolResult::err(e, json!({ "assembly_path": raw_asm }));
                    }
                    Some((asm, resolved_asm.to_string_lossy().into_owned()))
                }
            }
        };

        let active_asm_ref: Option<&AssemblyDocument> = loaded_asm_opt
            .as_ref()
            .map(|(a, _)| a)
            .or(self.last_assembly.as_ref());

        // Determine baseline load case, tolerance specs, and target PartDocument
        let loaded_asm_build = loaded_asm_opt
            .as_ref()
            .map(|(asm, _)| asm.solve_and_build(self.deflection.max(0.2)));
        let active_asm_build: Option<&AssemblyBuildOutput> = if loaded_asm_opt.is_some() {
            loaded_asm_build.as_ref()
        } else {
            self.last_assembly_build.as_ref()
        };

        // Fail-closed 3D geometry gate across ALL modes (scan, full, defeature_preview,
        // export_calculix, run_calculix): empty 0-feature / zero-volume parts or assemblies
        // MUST NEVER fabricate synthetic clamping force, runout, or PASS reports!
        let geom_check = if let Some(asm) = active_asm_ref {
            validate_assembly_geometry_for_tolerance_scan(asm, active_asm_build)
        } else {
            validate_part_geometry_for_tolerance_scan(&self.doc, &self.last_build)
        };
        if let Err(e) = geom_check {
            return ToolResult::err(
                e.to_string(),
                json!({
                    "mode": mode,
                    "geometry_valid": false,
                    "passed": false,
                    "target_runout_met": false,
                    "overall_verdict": OverallEngineeringVerdict::Fail,
                    "verdict_reason": e.to_string(),
                    "error_code": TOLERANCE_GEOMETRY_INVALID_CODE,
                }),
            );
        }

        let (mut load_case, mut specs, source_label, target_part_doc): (
            ScanLoadCase,
            Vec<ToleranceParameterSpec>,
            String,
            &PartDocument,
        ) = if let Some((ref asm, ref asm_path_label)) = loaded_asm_opt {
            let (lc, sp) = infer_scan_params_from_assembly(asm, loaded_asm_build.as_ref());
            let part_doc = first_embedded_part_in_assembly(asm).unwrap_or(&self.doc);
            (lc, sp, format!("assembly_file:{asm_path_label}"), part_doc)
        } else if let Some(ref asm) = self.last_assembly {
            let (lc, sp) = infer_scan_params_from_assembly(asm, self.last_assembly_build.as_ref());
            let part_doc = if self.last_build.solid.is_some() {
                &self.doc
            } else {
                first_embedded_part_in_assembly(asm).unwrap_or(&self.doc)
            };
            (lc, sp, "active_assembly".to_string(), part_doc)
        } else {
            let (lc, sp) = infer_scan_params_from_part(&self.doc);
            (lc, sp, "active_part".to_string(), &self.doc)
        };

        // Parse & apply optional load-case overrides
        let apply_f64 = |key: &str, min: f64, max: f64| -> Result<Option<f64>, ToolResult> {
            match args.get(key) {
                None | Some(Value::Null) => Ok(None),
                Some(v) => match v.as_f64() {
                    Some(n) if n.is_finite() && n >= min && n <= max => Ok(Some(n)),
                    _ => Err(ToolResult::err(
                        format!("Parameter '{key}' must be a finite number in [{min}, {max}]"),
                        json!({ "parameter": key }),
                    )),
                },
            }
        };

        if let Some(v) = match apply_f64("axial_draw_force_n", 0.0, 1_000_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.axial_draw_force_n = v;
        }
        if let Some(v) = match apply_f64("spindle_rpm", 0.0, 200_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.spindle_rpm = v;
        }
        if let Some(v) = match apply_f64("cone_half_angle_deg", 0.5, 60.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.cone_half_angle_deg = v;
        }
        if let Some(v) = match apply_f64("cone_friction_mu", 0.0, 1.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.cone_friction_mu = v;
        }
        if let Some(v) = match apply_f64("radial_cutting_force_n", 0.0, 500_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.radial_cutting_force_n = v;
        }
        if let Some(v) = match apply_f64("axial_cutting_force_n", 0.0, 500_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.axial_cutting_force_n = v;
        }
        if let Some(v) = match apply_f64("cutting_overhang_mm", 0.0, 2_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.cutting_overhang_mm = v;
        }
        if let Some(v) = match apply_f64("target_max_runout_um", 0.1, 1_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.target_max_runout_um = v;
        }
        if let Some(v) = match apply_f64("max_allowed_gap_um", 0.0, 1_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.max_allowed_gap_um = v;
        }
        if let Some(v) = match apply_f64("workpiece_dia_mm", 1.0, 2_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.workpiece_dia_mm = v;
        }
        if let Some(v) = match apply_f64("cone_contact_length_mm", 1.0, 1_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.cone_contact_length_mm = v;
        }
        if let Some(v) = match apply_f64("segment_mass_kg", 0.001, 500.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.segment_mass_kg = v;
        }
        if let Some(v) = match apply_f64("segment_cg_radius_mm", 1.0, 2_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            load_case.segment_cg_radius_mm = v;
        }

        if let Some(ct_val) = args.get("custom_tolerances") {
            if !ct_val.is_null() {
                match serde_json::from_value::<Vec<ToleranceParameterSpec>>(ct_val.clone()) {
                    Ok(mut custom) if !custom.is_empty() => {
                        if custom.len() > 64 {
                            return ToolResult::err(
                                format!(
                                    "custom_tolerances count {} exceeds safe limit (64)",
                                    custom.len()
                                ),
                                json!({}),
                            );
                        }
                        let raw_arr = ct_val.as_array();
                        for (i, sp) in custom.iter_mut().enumerate() {
                            if !sp.current_tol.is_finite()
                                || !sp.candidate_wider_tol.is_finite()
                                || sp.current_tol <= 0.0
                                || sp.candidate_wider_tol <= 0.0
                                || sp.current_tol > 1.0e4
                                || sp.candidate_wider_tol > 1.0e4
                            {
                                return ToolResult::err(
                                    format!(
                                        "custom_tolerances[{i}] tolerance values must be finite and in (0, 1e4]"
                                    ),
                                    json!({}),
                                );
                            }
                            let has_explicit_prov = raw_arr
                                .and_then(|arr| arr.get(i))
                                .and_then(|item| item.get("provenance"))
                                .is_some_and(|v| !v.is_null());
                            if !has_explicit_prov
                                && sp.provenance == ToleranceSpecProvenance::UnknownUnbound
                            {
                                sp.provenance = ToleranceSpecProvenance::ExplicitManualOverride;
                            }
                        }
                        specs = custom;
                    }
                    Ok(_) => {}
                    Err(e) => {
                        return ToolResult::err(
                            format!("Invalid 'custom_tolerances' specification: {e}"),
                            json!({}),
                        );
                    }
                }
            }
        }

        let sample_count = args
            .get("sample_count")
            .and_then(|v| v.as_u64())
            .unwrap_or(128)
            .clamp(16, 100_000) as usize;
        let halton_seed = args
            .get("halton_seed")
            .or_else(|| args.get("seed"))
            .and_then(|v| v.as_u64())
            .unwrap_or(0);
        let auto_defeature = args
            .get("auto_defeature")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        let grid_resolution = args
            .get("grid_resolution")
            .and_then(|v| v.as_u64())
            .unwrap_or(8)
            .clamp(4, 20) as usize;
        let multi_body_requested = args
            .get("multi_body")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        let use_multi_body = active_asm_ref.is_some() && multi_body_requested;
        let timeout_secs = args
            .get("timeout_secs")
            .and_then(|v| v.as_u64())
            .unwrap_or(120)
            .clamp(10, 300);
        let run_solver = args
            .get("run_solver")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);

        let mut defeature_cfg = DefeatureConfig::default();
        if let Some(v) = match apply_f64("max_chamfer_fillet_mm", 0.0, 50.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            defeature_cfg.max_chamfer_fillet_mm = v;
        }
        if let Some(b) = args.get("suppress_engravings").and_then(|v| v.as_bool()) {
            defeature_cfg.suppress_engravings = b;
        }
        if let Some(b) = args.get("suppress_threads").and_then(|v| v.as_bool()) {
            defeature_cfg.suppress_threads = b;
        }
        if let Some(b) = args.get("suppress_knurls").and_then(|v| v.as_bool()) {
            defeature_cfg.suppress_knurls = b;
        }

        let ccx_cfg = CalculixExportConfig {
            auto_defeature,
            defeature_config: defeature_cfg.clone(),
            grid_resolution,
            include_bolt_pretension: args
                .get("include_bolt_pretension")
                .and_then(|v| v.as_bool())
                .unwrap_or(true),
            include_contact_pair: args
                .get("include_contact_pair")
                .and_then(|v| v.as_bool())
                .unwrap_or(true),
            include_centrifugal: args
                .get("include_centrifugal")
                .and_then(|v| v.as_bool())
                .unwrap_or(true),
        };

        let refresh_probe = match args.get("refresh_solver_probe") {
            None | Some(Value::Null) => false,
            Some(Value::Bool(b)) => *b,
            Some(other) => {
                return ToolResult::err(
                    format!(
                        "Field 'refresh_solver_probe' must be a boolean (got {})",
                        json_type_label(other)
                    ),
                    json!({ "field": "refresh_solver_probe" }),
                );
            }
        };
        let calculix_probe = if refresh_probe {
            refresh_calculix_solver_verified()
        } else {
            detect_calculix_solver_verified()
        };
        let calculix_installed = calculix_probe.is_execution_verified();
        let calculix_diagnostic = calculix_probe.diagnostics.join(" | ");
        let calculix_not_ready_msg = if calculix_probe.tier
            == CalculixProbeTier::ExecutionProbeFailed
        {
            format!(
                "CalculiX (ccx) failed minimal-solve execution probe (tier=ExecutionProbeFailed, execution_verified=false): {calculix_diagnostic}"
            )
        } else {
            "CalculiX (ccx) solver binary not found or not execution-verified. Install CalculiX (e.g. `brew install calculix-ccx`) or set `HAINBUCH_CCX_BIN`.".to_string()
        };

        let export_and_validate =
            |out_p: &Path| -> Result<(CalculixExportReport, Vec<String>), ToolResult> {
                let rep = if use_multi_body {
                    let Some(asm) = active_asm_ref else {
                        return Err(ToolResult::err(
                            "No active assembly loaded for multi-body CalculiX export",
                            json!({}),
                        ));
                    };
                    export_assembly_calculix_inp(asm, &load_case, &ccx_cfg, out_p)
                } else {
                    export_calculix_inp(target_part_doc, &load_case, &ccx_cfg, out_p)
                }
                .map_err(|e| {
                    ToolResult::err(
                        format!("CalculiX .inp export failed: {e}"),
                        json!({
                            "output_path": out_p.to_string_lossy(),
                            "multi_body_assembly": use_multi_body
                        }),
                    )
                })?;
                let deck_text = std::fs::read_to_string(out_p).map_err(|e| {
                    ToolResult::err(
                        format!("Failed to read exported CalculiX .inp deck for validation: {e}"),
                        json!({ "output_path": out_p.to_string_lossy() }),
                    )
                })?;
                let validation_errors = validate_calculix_inp(&deck_text);
                Ok((rep, validation_errors))
            };

        let validate_solve_inp_target = |inp_p: &Path| -> Result<(), ToolResult> {
            let has_lowercase_inp_ext = inp_p
                .extension()
                .and_then(|s| s.to_str())
                .is_some_and(|e| e == "inp");
            if !has_lowercase_inp_ext {
                return Err(ToolResult::err(
                    "CalculiX solver 'output_path' must end with lowercase '.inp'",
                    json!({ "output_path": inp_p.to_string_lossy() }),
                ));
            }
            if let Some(stem_str) = inp_p.file_stem().and_then(|s| s.to_str()) {
                if stem_str.is_empty() || stem_str.starts_with('-') {
                    return Err(ToolResult::err(
                        "CalculiX solver 'output_path' filename stem cannot be empty or start with '-'",
                        json!({ "output_path": inp_p.to_string_lossy() }),
                    ));
                }
            }
            if let (Some(parent), Some(stem)) = (inp_p.parent(), inp_p.file_stem()) {
                for ext in ["frd", "dat", "sta", "cvg", "12d", "rout", "msh", "nam"] {
                    let mut sibling_name = stem.to_os_string();
                    sibling_name.push(".");
                    sibling_name.push(ext);
                    let sibling = parent.join(sibling_name);
                    if std::fs::symlink_metadata(&sibling).is_ok_and(|m| m.file_type().is_symlink())
                    {
                        return Err(ToolResult::err(
                            format!(
                                "CalculiX solver companion file '{}' cannot be a symlink",
                                sibling.display()
                            ),
                            json!({ "output_path": inp_p.to_string_lossy() }),
                        ));
                    }
                }
            }
            Ok(())
        };

        match mode.as_str() {
            "defeature_preview" => {
                let (_def_doc, report) =
                    defeature_for_simulation(target_part_doc, &defeature_cfg, true);
                let mut payload = serde_json::to_value(&report).unwrap_or_default();
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(true));
                    obj.insert("mode".into(), json!("defeature_preview"));
                    obj.insert("part_name".into(), json!(target_part_doc.name));
                    obj.insert("source".into(), json!(source_label));
                    obj.insert("calculix_installed".into(), json!(calculix_installed));
                    obj.insert(
                        "calculix_probe_tier".into(),
                        serde_json::to_value(calculix_probe.tier).unwrap_or_default(),
                    );
                    obj.insert(
                        "version_banner_compatible".into(),
                        json!(calculix_probe.version_banner_compatible),
                    );
                    obj.insert(
                        "execution_verified".into(),
                        json!(calculix_probe.execution_verified),
                    );
                    obj.insert("diagnostic".into(), json!(calculix_diagnostic));
                    obj.insert(
                        "calculix_probe".into(),
                        serde_json::to_value(&calculix_probe).unwrap_or_default(),
                    );
                }
                ToolResult::ok(payload)
            }
            "export_calculix" => {
                let Some(out_p) = validated_out_path else {
                    return ToolResult::err(
                        "Missing 'out_path' for export_calculix action",
                        json!({}),
                    );
                };
                let (report, validation_errors) = match export_and_validate(&out_p) {
                    Ok(v) => v,
                    Err(e) => return e,
                };
                let deck_valid = validation_errors.is_empty();
                let mut payload = serde_json::to_value(&report).unwrap_or_default();
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(true));
                    obj.insert("mode".into(), json!("export_calculix"));
                    obj.insert("part_name".into(), json!(target_part_doc.name));
                    obj.insert("source".into(), json!(source_label));
                    obj.insert("multi_body_assembly".into(), json!(use_multi_body));
                    obj.insert("calculix_installed".into(), json!(calculix_installed));
                    obj.insert(
                        "calculix_probe_tier".into(),
                        serde_json::to_value(calculix_probe.tier).unwrap_or_default(),
                    );
                    obj.insert(
                        "version_banner_compatible".into(),
                        json!(calculix_probe.version_banner_compatible),
                    );
                    obj.insert(
                        "execution_verified".into(),
                        json!(calculix_probe.execution_verified),
                    );
                    obj.insert("diagnostic".into(), json!(calculix_diagnostic));
                    obj.insert(
                        "calculix_probe".into(),
                        serde_json::to_value(&calculix_probe).unwrap_or_default(),
                    );
                    obj.insert("deck_valid".into(), json!(deck_valid));
                    obj.insert("validation_errors".into(), json!(validation_errors));
                    obj.insert("load_case".into(), json!(load_case));
                }
                ToolResult::ok(payload)
            }
            "run_calculix" => {
                let _temp_dir: Option<PrivateTempDir>;
                let inp_path = if let Some(out_p) = validated_out_path {
                    if let Err(e) = validate_solve_inp_target(&out_p) {
                        return e;
                    }
                    _temp_dir = None;
                    out_p
                } else {
                    let td = match PrivateTempDir::new("ccx_solve") {
                        Ok(d) => d,
                        Err(e) => {
                            return ToolResult::err(
                                format!("Failed to create private temp directory for CalculiX solve: {e}"),
                                json!({}),
                            );
                        }
                    };
                    let p = td.path().join("hainbuch_solve.inp");
                    _temp_dir = Some(td);
                    p
                };

                let (export_report, validation_errors) = match export_and_validate(&inp_path) {
                    Ok(v) => v,
                    Err(e) => return e,
                };
                if !validation_errors.is_empty() {
                    return ToolResult::err(
                        "Exported CalculiX .inp deck failed syntax validation before solve",
                        json!({
                            "mode": "run_calculix",
                            "multi_body_assembly": use_multi_body,
                            "calculix_installed": calculix_installed,
                            "validation_errors": validation_errors,
                            "export_report": export_report,
                        }),
                    );
                }
                if !calculix_installed {
                    return ToolResult::err(
                        calculix_not_ready_msg.clone(),
                        json!({
                            "mode": "run_calculix",
                            "multi_body_assembly": use_multi_body,
                            "calculix_installed": false,
                            "calculix_probe_tier": calculix_probe.tier,
                            "version_banner_compatible": calculix_probe.version_banner_compatible,
                            "execution_verified": calculix_probe.execution_verified,
                            "diagnostic": calculix_diagnostic,
                            "calculix_probe": calculix_probe,
                            "validation_errors": validation_errors,
                            "export_report": export_report,
                        }),
                    );
                }
                let solve_result = match run_calculix_solver(&inp_path, timeout_secs) {
                    Ok(r) => r,
                    Err(e) => {
                        return ToolResult::err(
                            format!("CalculiX solver execution failed: {e}"),
                            json!({
                                "mode": "run_calculix",
                                "multi_body_assembly": use_multi_body,
                                "calculix_installed": calculix_installed,
                                "calculix_probe_tier": calculix_probe.tier,
                                "version_banner_compatible": calculix_probe.version_banner_compatible,
                                "execution_verified": calculix_probe.execution_verified,
                                "diagnostic": calculix_diagnostic,
                                "calculix_probe": calculix_probe,
                                "validation_errors": validation_errors,
                                "export_report": export_report,
                            }),
                        );
                    }
                };
                let mut payload = serde_json::to_value(&solve_result).unwrap_or_default();
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(true));
                    obj.insert("mode".into(), json!("run_calculix"));
                    obj.insert("source".into(), json!(source_label));
                    obj.insert("part_name".into(), json!(target_part_doc.name));
                    obj.insert("multi_body_assembly".into(), json!(use_multi_body));
                    obj.insert("calculix_installed".into(), json!(true));
                    obj.insert(
                        "calculix_probe_tier".into(),
                        serde_json::to_value(calculix_probe.tier).unwrap_or_default(),
                    );
                    obj.insert(
                        "version_banner_compatible".into(),
                        json!(calculix_probe.version_banner_compatible),
                    );
                    obj.insert(
                        "execution_verified".into(),
                        json!(calculix_probe.execution_verified),
                    );
                    obj.insert("diagnostic".into(), json!(calculix_diagnostic));
                    obj.insert(
                        "calculix_probe".into(),
                        serde_json::to_value(&calculix_probe).unwrap_or_default(),
                    );
                    obj.insert("load_case".into(), json!(load_case));
                    obj.insert("validation_errors".into(), json!(validation_errors));
                    obj.insert(
                        "export_report".into(),
                        serde_json::to_value(&export_report).unwrap_or_default(),
                    );
                    obj.insert(
                        "calculix_export".into(),
                        serde_json::to_value(&export_report).unwrap_or_default(),
                    );
                    obj.insert(
                        "solve_result".into(),
                        serde_json::to_value(&solve_result).unwrap_or_default(),
                    );
                }
                ToolResult::ok(payload)
            }
            "scan" => {
                let scan_res = if let Some(asm) = active_asm_ref {
                    run_assembly_tolerance_scan_bound_checked(
                        asm,
                        active_asm_build,
                        &load_case,
                        &specs,
                        sample_count,
                        halton_seed,
                    )
                } else {
                    run_tolerance_scan_with_context_checked(
                        target_part_doc,
                        &self.last_build,
                        &load_case,
                        &specs,
                        sample_count,
                        halton_seed,
                    )
                };
                let scan_report = match scan_res {
                    Ok(r) => r,
                    Err(e) => {
                        return ToolResult::err(
                            e.to_string(),
                            json!({
                                "mode": "scan",
                                "geometry_valid": false,
                                "passed": false,
                                "target_runout_met": false,
                                "overall_verdict": OverallEngineeringVerdict::Fail,
                                "verdict_reason": e.to_string(),
                                "error_code": TOLERANCE_GEOMETRY_INVALID_CODE,
                            }),
                        );
                    }
                };
                let (calculix_export, validation_errors) =
                    if let Some(ref out_p) = validated_out_path {
                        match export_and_validate(out_p) {
                            Ok((rep, errs)) => (Some(rep), Some(errs)),
                            Err(e) => return e,
                        }
                    } else {
                        (None, None)
                    };
                let scan_ok = scan_report.geometry_valid
                    && scan_report.passed
                    && scan_report.target_runout_met
                    && scan_report.overall_verdict != OverallEngineeringVerdict::Fail;
                let mut payload = serde_json::to_value(&scan_report).unwrap_or_default();
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(scan_ok));
                    obj.insert("mode".into(), json!("scan"));
                    obj.insert("source".into(), json!(source_label));
                    obj.insert(
                        "p99_runout_um".into(),
                        json!(scan_report.elastic_p99_runout_um),
                    );
                    obj.insert("multi_body_assembly".into(), json!(use_multi_body));
                    obj.insert("calculix_installed".into(), json!(calculix_installed));
                    obj.insert(
                        "calculix_probe_tier".into(),
                        serde_json::to_value(calculix_probe.tier).unwrap_or_default(),
                    );
                    obj.insert(
                        "version_banner_compatible".into(),
                        json!(calculix_probe.version_banner_compatible),
                    );
                    obj.insert(
                        "execution_verified".into(),
                        json!(calculix_probe.execution_verified),
                    );
                    obj.insert("diagnostic".into(), json!(calculix_diagnostic));
                    obj.insert(
                        "calculix_probe".into(),
                        serde_json::to_value(&calculix_probe).unwrap_or_default(),
                    );
                    obj.insert("load_case".into(), json!(load_case));
                    if let Some(ccx) = calculix_export {
                        obj.insert(
                            "calculix_export".into(),
                            serde_json::to_value(&ccx).unwrap_or_default(),
                        );
                    }
                    if let Some(errs) = validation_errors {
                        obj.insert("validation_errors".into(), json!(errs));
                    }
                }
                ToolResult::ok(payload)
            }
            "full" => {
                let (_def_doc, defeature_report) =
                    defeature_for_simulation(target_part_doc, &defeature_cfg, true);
                let scan_res = if let Some(asm) = active_asm_ref {
                    run_assembly_tolerance_scan_bound_checked(
                        asm,
                        active_asm_build,
                        &load_case,
                        &specs,
                        sample_count,
                        halton_seed,
                    )
                } else {
                    run_tolerance_scan_with_context_checked(
                        target_part_doc,
                        &self.last_build,
                        &load_case,
                        &specs,
                        sample_count,
                        halton_seed,
                    )
                };
                let scan_report = match scan_res {
                    Ok(r) => r,
                    Err(e) => {
                        return ToolResult::err(
                            e.to_string(),
                            json!({
                                "mode": "full",
                                "geometry_valid": false,
                                "passed": false,
                                "target_runout_met": false,
                                "overall_verdict": OverallEngineeringVerdict::Fail,
                                "verdict_reason": e.to_string(),
                                "error_code": TOLERANCE_GEOMETRY_INVALID_CODE,
                            }),
                        );
                    }
                };

                let _temp_dir: Option<PrivateTempDir>;
                let (calculix_export, validation_errors, solve_result) = if validated_out_path
                    .is_some()
                    || run_solver
                {
                    let inp_path = if let Some(out_p) = validated_out_path {
                        if run_solver {
                            if let Err(e) = validate_solve_inp_target(&out_p) {
                                return e;
                            }
                        }
                        _temp_dir = None;
                        out_p
                    } else {
                        let td = match PrivateTempDir::new("ccx_solve_full") {
                            Ok(d) => d,
                            Err(e) => {
                                return ToolResult::err(
                                        format!(
                                            "Failed to create private temp directory for CalculiX solve: {e}"
                                        ),
                                        json!({}),
                                    );
                            }
                        };
                        let p = td.path().join("hainbuch_solve.inp");
                        _temp_dir = Some(td);
                        p
                    };

                    let (rep, errs) = match export_and_validate(&inp_path) {
                        Ok(v) => v,
                        Err(e) => return e,
                    };

                    let solve_res = if run_solver {
                        if !errs.is_empty() {
                            return ToolResult::err(
                                "Exported CalculiX .inp deck failed syntax validation before solve",
                                json!({
                                    "mode": "full",
                                    "multi_body_assembly": use_multi_body,
                                    "calculix_installed": calculix_installed,
                                    "defeature_report": defeature_report,
                                    "scan_report": scan_report,
                                    "export_report": rep,
                                    "validation_errors": errs,
                                }),
                            );
                        }
                        if !calculix_installed {
                            return ToolResult::err(
                                calculix_not_ready_msg.clone(),
                                json!({
                                    "mode": "full",
                                    "multi_body_assembly": use_multi_body,
                                    "calculix_installed": false,
                                    "calculix_probe_tier": calculix_probe.tier,
                                    "version_banner_compatible": calculix_probe.version_banner_compatible,
                                    "execution_verified": calculix_probe.execution_verified,
                                    "diagnostic": calculix_diagnostic,
                                    "calculix_probe": calculix_probe,
                                    "defeature_report": defeature_report,
                                    "scan_report": scan_report,
                                    "export_report": rep,
                                    "validation_errors": errs,
                                }),
                            );
                        }
                        match run_calculix_solver(&inp_path, timeout_secs) {
                            Ok(sr) => Some(sr),
                            Err(e) => {
                                return ToolResult::err(
                                    format!("CalculiX solver execution failed: {e}"),
                                    json!({
                                        "mode": "full",
                                        "multi_body_assembly": use_multi_body,
                                        "calculix_installed": calculix_installed,
                                        "calculix_probe_tier": calculix_probe.tier,
                                        "version_banner_compatible": calculix_probe.version_banner_compatible,
                                        "execution_verified": calculix_probe.execution_verified,
                                        "diagnostic": calculix_diagnostic,
                                        "calculix_probe": calculix_probe,
                                        "defeature_report": defeature_report,
                                        "scan_report": scan_report,
                                        "export_report": rep,
                                        "validation_errors": errs,
                                    }),
                                );
                            }
                        }
                    } else {
                        None
                    };
                    (Some(rep), Some(errs), solve_res)
                } else {
                    _temp_dir = None;
                    (None, None, None)
                };

                let using_exploratory_template_defaults =
                    scan_report.using_exploratory_template_defaults;
                let pmi_bound_spec_count = scan_report.pmi_bound_spec_count;
                let exploratory_template_warning = scan_report.exploratory_template_warning.clone();
                let scan_ok = scan_report.geometry_valid
                    && scan_report.passed
                    && scan_report.target_runout_met
                    && scan_report.overall_verdict != OverallEngineeringVerdict::Fail;
                ToolResult::ok(json!({
                    "ok": scan_ok,
                    "mode": "full",
                    "source": source_label,
                    "part_name": target_part_doc.name,
                    "geometry_valid": scan_report.geometry_valid,
                    "target_max_runout_um": scan_report.target_max_runout_um,
                    "elastic_p99_runout_um": scan_report.elastic_p99_runout_um,
                    "p99_runout_um": scan_report.elastic_p99_runout_um,
                    "target_runout_met": scan_report.target_runout_met,
                    "passed": scan_report.passed,
                    "overall_verdict": scan_report.overall_verdict,
                    "verdict_reason": scan_report.verdict_reason,
                    "multi_body_assembly": use_multi_body,
                    "calculix_installed": calculix_installed,
                    "calculix_probe_tier": calculix_probe.tier,
                    "version_banner_compatible": calculix_probe.version_banner_compatible,
                    "execution_verified": calculix_probe.execution_verified,
                    "diagnostic": calculix_diagnostic,
                    "calculix_probe": calculix_probe,
                    "load_case": load_case,
                    "sample_count": scan_report.sample_count,
                    "using_exploratory_template_defaults": using_exploratory_template_defaults,
                    "pmi_bound_spec_count": pmi_bound_spec_count,
                    "exploratory_template_warning": exploratory_template_warning,
                    "defeature_report": defeature_report,
                    "scan_report": scan_report,
                    "calculix_export": calculix_export,
                    "export_report": calculix_export,
                    "validation_errors": validation_errors,
                    "solve_result": solve_result,
                }))
            }
            other => ToolResult::err(
                format!("Unknown cad_tolerance_scan mode '{other}'"),
                json!({ "mode": other }),
            ),
        }
    }

    // -------------------------------------------------------------------------
    // Tool 35: cad_openfoam_cfd
    // -------------------------------------------------------------------------
    fn tool_openfoam_cfd(&self, args: &Value) -> ToolResult {
        let mode = args
            .get("mode")
            .and_then(|v| v.as_str())
            .unwrap_or("analyze")
            .trim()
            .to_ascii_lowercase();

        if !matches!(mode.as_str(), "analyze" | "export_case" | "run_solver") {
            return ToolResult::err(
                format!("Unknown cad_openfoam_cfd mode '{mode}'"),
                json!({ "valid": ["analyze", "export_case", "run_solver"] }),
            );
        }

        // Security: validate output_dir strictly through workspace sandbox + symlink guard (read-only!)
        let validated_out_dir: Option<PathBuf> = match args.get("output_dir") {
            None | Some(Value::Null) => None,
            Some(v) => {
                let Some(raw_dir) = v.as_str() else {
                    return ToolResult::err("'output_dir' must be a string", json!({}));
                };
                match self.validate_sandboxed_output_dir(raw_dir, "OpenFOAM output directory") {
                    Ok(p) => Some(p),
                    Err(e) => return ToolResult::err(e, json!({ "output_dir": raw_dir })),
                }
            }
        };

        if mode == "export_case" && validated_out_dir.is_none() {
            return ToolResult::err(
                "cad_openfoam_cfd mode='export_case' requires 'output_dir'",
                json!({}),
            );
        }

        let confirmed_passage_face_ids =
            match parse_opt_strict_u32_array(args, "confirmed_passage_face_ids", 256) {
                Ok(v) => v,
                Err(e) => {
                    return ToolResult::err(e, json!({ "parameter": "confirmed_passage_face_ids" }))
                }
            };
        if confirmed_passage_face_ids.contains(&0) {
            return ToolResult::err(
                "'confirmed_passage_face_ids' must contain 1-based positive B-Rep face IDs (>= 1)",
                json!({ "parameter": "confirmed_passage_face_ids" }),
            );
        }
        let confirmed_by: Option<String> = match args.get("confirmed_by") {
            None | Some(Value::Null) => Some("user".to_string()),
            Some(v) => match v.as_str().map(str::trim).filter(|s| !s.is_empty()) {
                Some(s) => Some(s.to_string()),
                None => {
                    return ToolResult::err(
                        "'confirmed_by' must be a non-empty string",
                        json!({ "parameter": "confirmed_by" }),
                    );
                }
            },
        };
        let expected_geometry_brep_sha256: Option<String> =
            match args.get("expected_geometry_brep_sha256") {
                None | Some(Value::Null) => None,
                Some(v) => match v.as_str().map(str::trim).filter(|s| !s.is_empty()) {
                    Some(s) => Some(s.to_string()),
                    None => {
                        return ToolResult::err(
                            "'expected_geometry_brep_sha256' must be a non-empty SHA-256 string",
                            json!({ "parameter": "expected_geometry_brep_sha256" }),
                        );
                    }
                },
            };

        let live_build = if self.last_build.solid.is_some() {
            Some(&self.last_build)
        } else {
            None
        };
        let mut cfg: OpenFoamConfig = infer_openfoam_config_from_part(&self.doc, live_build);
        let live_sha = cfg.expected_geometry_brep_sha256.clone();

        let sha_mismatched = expected_geometry_brep_sha256
            .as_ref()
            .is_some_and(|exp| live_sha.as_deref() != Some(exp.as_str()));

        if !confirmed_passage_face_ids.is_empty() {
            if sha_mismatched {
                // Preserve stale-SHA mismatch so evaluate_openfoam_for_part / run_openfoam_workflow_for_part
                // reports structured StaleGeometryBinding fail-closed across all 4 layers without touching disk.
                cfg.confirmed_passage_face_ids = confirmed_passage_face_ids;
                cfg.expected_geometry_brep_sha256 = expected_geometry_brep_sha256.clone();
            } else if let Err(e) = confirm_coolant_passages_for_part(
                &self.doc,
                live_build,
                &mut cfg,
                &confirmed_passage_face_ids,
                confirmed_by.as_deref(),
            ) {
                return ToolResult::err(
                    format!("Coolant passage confirmation failed: {e}"),
                    json!({
                        "mode": mode,
                        "part_name": self.doc.name,
                        "overall_verdict": OpenFoamOverallVerdict::Fail,
                        "solver_outcome": OpenFoamSolverOutcome::BlockedBeforeExport,
                        "files_written_count": 0,
                        "confirmed_passage_face_ids": confirmed_passage_face_ids,
                        "discovered_candidates": cfg.discovered_candidates,
                        "confirmed_passages": cfg.confirmed_passages,
                        "config": cfg,
                    }),
                );
            }
        } else if let Some(ref exp_sha) = expected_geometry_brep_sha256 {
            cfg.expected_geometry_brep_sha256 = Some(exp_sha.clone());
        }

        let parse_f64_opt = |key: &str, min: f64, max: f64| -> Result<Option<f64>, ToolResult> {
            match args.get(key) {
                None | Some(Value::Null) => Ok(None),
                Some(v) => match v.as_f64() {
                    Some(n) if n.is_finite() && n >= min && n <= max => Ok(Some(n)),
                    _ => Err(ToolResult::err(
                        format!("Parameter '{key}' must be a finite number in [{min}, {max}]"),
                        json!({ "parameter": key }),
                    )),
                },
            }
        };

        if let Some(fluid_val) = args.get("fluid") {
            if !fluid_val.is_null() {
                let Some(raw_fluid) = fluid_val.as_str() else {
                    return ToolResult::err(
                        "'fluid' must be a string ('emulsion', 'oil', or 'air')",
                        json!({}),
                    );
                };
                cfg.fluid = match raw_fluid.trim().to_ascii_lowercase().as_str() {
                    "emulsion" | "emulsion5pct" | "kss" | "water" => CoolantFluid::Emulsion5Pct,
                    "oil" | "neat_oil" | "cutting_oil" | "neatcuttingoil" => {
                        CoolantFluid::NeatCuttingOil
                    }
                    "air" | "compressed_air" | "compressedair" => CoolantFluid::CompressedAir,
                    other => {
                        return ToolResult::err(
                            format!("Unknown coolant fluid '{other}'"),
                            json!({ "valid": ["emulsion", "oil", "air"] }),
                        );
                    }
                };
            }
        }
        if let Some(v) = match parse_f64_opt("supply_pressure_bar", 0.0, 1_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            cfg.supply_pressure_bar = v;
        }
        if let Some(v) = match parse_f64_opt("spindle_rpm", 0.0, 200_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            cfg.spindle_rpm = v;
        }
        if let Some(cnt_val) = args.get("flush_bore_count") {
            if !cnt_val.is_null() {
                let Some(cnt) = cnt_val.as_u64().filter(|&n| n <= 256) else {
                    return ToolResult::err(
                        "'flush_bore_count' must be an integer in [0, 256]",
                        json!({}),
                    );
                };
                cfg.flush_bore_count = cnt as u32;
            }
        }
        if let Some(v) = match parse_f64_opt("flush_bore_dia_mm", 0.5, 200.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            cfg.flush_bore_dia_mm = v;
        }
        if let Some(v) = match parse_f64_opt("flush_bore_length_mm", 1.0, 2_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            cfg.flush_bore_length_mm = v;
        }
        if let Some(v) = match parse_f64_opt("bore_roughness_um", 0.0, 500.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            cfg.bore_roughness_um = v;
        }
        if let Some(v) = match parse_f64_opt("joint_gap_um", 0.0, 5_000.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            cfg.joint_gap_um = v;
        }
        if let Some(v) = match parse_f64_opt("gap_seal_length_mm", 0.5, 500.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            cfg.gap_seal_length_mm = v;
        }
        if let Some(v) = match parse_f64_opt("domain_padding_factor", 1.15, 5.0) {
            Ok(v) => v,
            Err(e) => return e,
        } {
            cfg.domain_padding_factor = v;
        }
        if let Some(iters) = args.get("end_time_iters").and_then(|v| v.as_u64()) {
            cfg.end_time_iters = iters.clamp(10, 50_000) as u32;
        }
        if let Some(b) = args.get("auto_defeature").and_then(|v| v.as_bool()) {
            cfg.auto_defeature = b;
        }
        if let Some(name) = args
            .get("case_name")
            .and_then(|v| v.as_str())
            .filter(|s| !s.trim().is_empty())
        {
            cfg.case_name = name.trim().to_string();
        }
        let timeout_secs = args
            .get("timeout_secs")
            .and_then(|v| v.as_u64())
            .unwrap_or(300)
            .clamp(10, 3600);

        let openfoam_bin = match self.openfoam_solver_bin_override {
            Some(ref p) if p.is_file() => Some(p.clone()),
            Some(_) => None,
            None => find_openfoam_binary(),
        };
        let openfoam_installed = openfoam_bin.is_some();

        match mode.as_str() {
            "analyze" => {
                let quick = match evaluate_openfoam_for_part(&self.doc, live_build, &cfg) {
                    Ok(q) => q,
                    Err(msg) => {
                        return ToolResult::err(
                            format!("OpenFOAM analysis failed: {msg}"),
                            json!({
                                "mode": "analyze",
                                "part_name": self.doc.name,
                                "overall_verdict": OpenFoamOverallVerdict::Fail,
                                "solver_outcome": OpenFoamSolverOutcome::BlockedBeforeExport,
                                "files_written_count": 0,
                                "config": cfg,
                            }),
                        );
                    }
                };
                let analyze_ok = quick.overall_verdict != OpenFoamOverallVerdict::Fail
                    && quick.model_validity.incompressible_model_valid
                    && quick.estimation.estimate_valid
                    && quick.case_suitability.case_export_allowed;
                let mut payload = serde_json::to_value(&quick).unwrap_or_default();
                if let Some(obj) = payload.as_object_mut() {
                    obj.insert("ok".into(), json!(analyze_ok));
                    obj.insert("mode".into(), json!("analyze"));
                    obj.insert("part_name".into(), json!(self.doc.name));
                    obj.insert("openfoam_installed".into(), json!(openfoam_installed));
                    obj.insert("files_written_count".into(), json!(0));
                    if let Some(ref bin) = openfoam_bin {
                        obj.insert(
                            "openfoam_binary".into(),
                            json!(bin.to_string_lossy().to_string()),
                        );
                    }
                    obj.insert(
                        "config".into(),
                        serde_json::to_value(&cfg).unwrap_or_default(),
                    );
                }
                ToolResult::ok(payload)
            }
            "export_case" => {
                let Some(out_dir) = validated_out_dir else {
                    return ToolResult::err(
                        "Missing 'output_dir' for export_case action",
                        json!({}),
                    );
                };
                // Fail-closed in-memory pre-export gate BEFORE touching disk!
                let quick = match evaluate_openfoam_for_part(&self.doc, live_build, &cfg) {
                    Ok(q) => q,
                    Err(e) => {
                        return ToolResult::err(
                            format!("OpenFOAM case export blocked before writing files (0 files written): {e}"),
                            json!({
                                "mode": "export_case",
                                "part_name": self.doc.name,
                                "output_dir": out_dir.to_string_lossy(),
                                "openfoam_installed": openfoam_installed,
                                "overall_verdict": OpenFoamOverallVerdict::Fail,
                                "solver_outcome": OpenFoamSolverOutcome::BlockedBeforeExport,
                                "files_written_count": 0,
                                "config": cfg,
                            }),
                        );
                    }
                };
                if !quick.case_suitability.case_export_allowed
                    || !quick.model_validity.incompressible_model_valid
                {
                    let reasons = if quick.case_suitability.blocking_reasons.is_empty() {
                        quick.model_validity.reason.clone()
                    } else {
                        quick.case_suitability.blocking_reasons.join("; ")
                    };
                    return ToolResult::err(
                        format!("OpenFOAM case export blocked before writing files (0 files written): {reasons}"),
                        json!({
                            "mode": "export_case",
                            "part_name": self.doc.name,
                            "output_dir": out_dir.to_string_lossy(),
                            "openfoam_installed": openfoam_installed,
                            "overall_verdict": quick.overall_verdict,
                            "flushing_verdict": quick.flushing_verdict,
                            "estimation": quick.estimation,
                            "model_validity": quick.model_validity,
                            "case_suitability": quick.case_suitability,
                            "solver_outcome": OpenFoamSolverOutcome::BlockedBeforeExport,
                            "discovered_candidates": quick.discovered_candidates,
                            "confirmed_passages": quick.confirmed_passages,
                            "quick_analysis": quick,
                            "files_written_count": 0,
                            "config": cfg,
                        }),
                    );
                }
                match export_openfoam_case(&self.doc, &cfg, &out_dir) {
                    Ok(report) => {
                        let files_written_count = report.files_written.len();
                        let mut payload = serde_json::to_value(&report).unwrap_or_default();
                        if let Some(obj) = payload.as_object_mut() {
                            obj.insert("ok".into(), json!(true));
                            obj.insert("mode".into(), json!("export_case"));
                            obj.insert("part_name".into(), json!(self.doc.name));
                            obj.insert("openfoam_installed".into(), json!(openfoam_installed));
                            obj.insert("files_written_count".into(), json!(files_written_count));
                            obj.insert(
                                "flushing_verdict".into(),
                                serde_json::to_value(report.quick_analysis.flushing_verdict)
                                    .unwrap_or_default(),
                            );
                            obj.insert(
                                "discovered_candidates".into(),
                                serde_json::to_value(&report.quick_analysis.discovered_candidates)
                                    .unwrap_or_default(),
                            );
                            obj.insert(
                                "confirmed_passages".into(),
                                serde_json::to_value(&report.quick_analysis.confirmed_passages)
                                    .unwrap_or_default(),
                            );
                            obj.insert("offline_case_draft_only".into(), json!(true));
                            obj.insert("is_3d_cfd_proof".into(), json!(false));
                            obj.insert("grants_production_approval".into(), json!(false));
                            obj.insert(
                                "config".into(),
                                serde_json::to_value(&cfg).unwrap_or_default(),
                            );
                        }
                        ToolResult::ok(payload)
                    }
                    Err(e) => ToolResult::err(
                        format!("OpenFOAM case export failed (0 files written): {e}"),
                        json!({
                            "mode": "export_case",
                            "part_name": self.doc.name,
                            "output_dir": out_dir.to_string_lossy(),
                            "openfoam_installed": openfoam_installed,
                            "overall_verdict": OpenFoamOverallVerdict::Fail,
                            "solver_outcome": OpenFoamSolverOutcome::BlockedBeforeExport,
                            "files_written_count": 0,
                            "config": cfg,
                        }),
                    ),
                }
            }
            "run_solver" => {
                // Fail-closed in-memory pre-export gate BEFORE allocating temp dirs, writing ANY file,
                // or checking/invoking any solver binary!
                let pre_quick = match evaluate_openfoam_for_part(&self.doc, live_build, &cfg) {
                    Ok(q) => q,
                    Err(e) => {
                        return ToolResult::err(
                            format!("OpenFOAM solver workflow blocked before export (0 files written, 0 solver invocations): {e}"),
                            json!({
                                "mode": "run_solver",
                                "part_name": self.doc.name,
                                "openfoam_installed": openfoam_installed,
                                "overall_verdict": OpenFoamOverallVerdict::Fail,
                                "solver_outcome": OpenFoamSolverOutcome::BlockedBeforeExport,
                                "files_written_count": 0,
                                "export_report": Value::Null,
                                "solve_result": Value::Null,
                                "config": cfg,
                            }),
                        );
                    }
                };
                if !pre_quick.case_suitability.case_export_allowed
                    || !pre_quick.case_suitability.solver_launch_allowed
                    || !pre_quick.model_validity.incompressible_model_valid
                {
                    let reasons = if pre_quick.case_suitability.blocking_reasons.is_empty() {
                        pre_quick.model_validity.reason.clone()
                    } else {
                        pre_quick.case_suitability.blocking_reasons.join("; ")
                    };
                    return ToolResult::err(
                        format!("OpenFOAM solver workflow blocked before export (0 files written, 0 solver invocations): {reasons}"),
                        json!({
                            "mode": "run_solver",
                            "part_name": self.doc.name,
                            "openfoam_installed": openfoam_installed,
                            "overall_verdict": pre_quick.overall_verdict,
                            "flushing_verdict": pre_quick.flushing_verdict,
                            "estimation": pre_quick.estimation,
                            "model_validity": pre_quick.model_validity,
                            "case_suitability": pre_quick.case_suitability,
                            "solver_outcome": OpenFoamSolverOutcome::BlockedBeforeExport,
                            "discovered_candidates": pre_quick.discovered_candidates,
                            "confirmed_passages": pre_quick.confirmed_passages,
                            "quick_analysis": pre_quick,
                            "export_report": Value::Null,
                            "solve_result": Value::Null,
                            "files_written_count": 0,
                            "config": cfg,
                        }),
                    );
                }

                let _temp_dir: Option<PrivateTempDir>;
                let case_dir = if let Some(out_dir) = validated_out_dir {
                    _temp_dir = None;
                    out_dir
                } else {
                    let td = match PrivateTempDir::new("openfoam_case") {
                        Ok(d) => d,
                        Err(e) => {
                            return ToolResult::err(
                                format!(
                                    "Failed to create private temp directory for OpenFOAM case: {e}"
                                ),
                                json!({}),
                            );
                        }
                    };
                    let p = td.path().to_path_buf();
                    _temp_dir = Some(td);
                    p
                };

                let job_ctx = hainbuch_core::job::JobContext::new();
                let wf = run_openfoam_workflow_for_part(
                    &self.doc,
                    &cfg,
                    &case_dir,
                    timeout_secs,
                    &job_ctx,
                    self.openfoam_solver_bin_override.as_deref(),
                );
                let wf_discovered = wf
                    .quick_analysis
                    .as_ref()
                    .map(|q| q.discovered_candidates.clone())
                    .unwrap_or_default();
                let wf_confirmed = wf
                    .quick_analysis
                    .as_ref()
                    .map(|q| q.confirmed_passages.clone())
                    .unwrap_or_default();
                let wf_flushing = wf
                    .quick_analysis
                    .as_ref()
                    .map(|q| q.flushing_verdict)
                    .unwrap_or(wf.estimation.flushing_verdict);

                let mut wf_payload = serde_json::to_value(&wf).unwrap_or_default();
                if let Some(obj) = wf_payload.as_object_mut() {
                    obj.insert("mode".into(), json!("run_solver"));
                    obj.insert("part_name".into(), json!(self.doc.name));
                    obj.insert("openfoam_installed".into(), json!(openfoam_installed));
                    obj.insert("verified_cfd_score".into(), json!(wf.verified_cfd_score()));
                    obj.insert(
                        "screening_index_0_100".into(),
                        json!(wf.screening_index_0_100()),
                    );
                    obj.insert(
                        "flushing_verdict".into(),
                        serde_json::to_value(wf_flushing).unwrap_or_default(),
                    );
                    obj.insert(
                        "discovered_candidates".into(),
                        serde_json::to_value(&wf_discovered).unwrap_or_default(),
                    );
                    obj.insert(
                        "confirmed_passages".into(),
                        serde_json::to_value(&wf_confirmed).unwrap_or_default(),
                    );
                    obj.insert(
                        "config".into(),
                        serde_json::to_value(&cfg).unwrap_or_default(),
                    );
                    if let Some(ref bin) = openfoam_bin {
                        obj.insert(
                            "openfoam_binary".into(),
                            json!(bin.to_string_lossy().to_string()),
                        );
                    }
                    if let Some(ref sr) = wf.solve_result {
                        obj.insert("exit_code".into(), json!(sr.exit_code));
                        obj.insert("completed".into(), json!(sr.completed));
                        obj.insert("converged".into(), json!(sr.converged));
                        obj.insert("continuity_ok".into(), json!(sr.continuity_ok));
                        obj.insert("elapsed_s".into(), json!(sr.elapsed_s));
                        obj.insert("pressure_drop_bar".into(), json!(sr.pressure_drop_bar));
                        obj.insert("drag_torque_nm".into(), json!(sr.drag_torque_nm));
                    }
                }

                let solve_passed = wf.solver_outcome == OpenFoamSolverOutcome::Completed
                    && wf.overall_verdict == OpenFoamOverallVerdict::Pass
                    && wf
                        .solve_result
                        .as_ref()
                        .is_some_and(|s| s.converged && s.continuity_ok && s.exit_code == 0);

                if solve_passed {
                    if let Some(obj) = wf_payload.as_object_mut() {
                        obj.insert("ok".into(), json!(true));
                    }
                    ToolResult::ok(wf_payload)
                } else {
                    ToolResult::err(wf.summary.clone(), wf_payload)
                }
            }
            other => ToolResult::err(
                format!("Unknown cad_openfoam_cfd mode '{other}'"),
                json!({ "mode": other }),
            ),
        }
    }

    // -------------------------------------------------------------------------
    // Tool 36: cad_optimize_part
    // -------------------------------------------------------------------------
    fn tool_optimize_part(&mut self, args: &Value) -> ToolResult {
        let action = args
            .get("action")
            .and_then(|v| v.as_str())
            .unwrap_or("snapshot")
            .trim()
            .to_ascii_lowercase();

        if !matches!(
            action.as_str(),
            "snapshot"
                | "auto_balance"
                | "apply_tolerances"
                | "add_kss_channels"
                | "tune_parameters"
                | "workholding_multifidelity"
        ) {
            return ToolResult::err(
                format!("Unknown cad_optimize_part action '{action}'"),
                json!({
                    "valid": [
                        "snapshot",
                        "auto_balance",
                        "apply_tolerances",
                        "add_kss_channels",
                        "tune_parameters",
                        "workholding_multifidelity"
                    ]
                }),
            );
        }

        // Fail-closed 3D geometry gate across ALL optimize actions: empty 0-feature / zero-volume
        // documents MUST NEVER fabricate workholding finalists, balance results, or PASS!
        if let Err(geom_err) =
            validate_part_geometry_for_tolerance_scan(&self.doc, &self.last_build)
        {
            return ToolResult::err(
                format!(
                    "Part optimization '{action}' rejected: active document '{}' has no valid 3D solid ({geom_err})",
                    self.doc.name
                ),
                json!({
                    "action": action,
                    "part_name": self.doc.name,
                    "geometry_valid": false,
                    "committed": false,
                    "applied": false,
                    "persisted_to_disk": false,
                    "saved_to": Value::Null,
                    "overall_verdict": OverallEngineeringVerdict::Fail,
                    "error_code": TOLERANCE_GEOMETRY_INVALID_CODE,
                }),
            );
        }

        let dry_run = args
            .get("dry_run")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let auto_rollback = args
            .get("auto_rollback_on_error")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);

        let parse_f64_opt = |key: &str, min: f64, max: f64| -> Result<Option<f64>, ToolResult> {
            match args.get(key) {
                None | Some(Value::Null) => Ok(None),
                Some(v) => match v.as_f64() {
                    Some(n) if n.is_finite() && n >= min && n <= max => Ok(Some(n)),
                    _ => Err(ToolResult::err(
                        format!("Parameter '{key}' must be a finite number in [{min}, {max}]"),
                        json!({ "parameter": key }),
                    )),
                },
            }
        };

        let rpm = match args.get("rpm").or_else(|| args.get("spindle_rpm")) {
            None | Some(Value::Null) => 6000.0,
            Some(v) => match v.as_f64() {
                Some(n) if n.is_finite() && (0.0..=200_000.0).contains(&n) => n,
                _ => {
                    return ToolResult::err(
                        "Parameter 'rpm' must be a finite number in [0, 200000]",
                        json!({}),
                    );
                }
            },
        };

        let axis = match args.get("axis") {
            None | Some(Value::Null) => BalancingAxis::Y,
            Some(v) => match v.as_str().and_then(parse_balancing_axis) {
                Some(a) => a,
                None => {
                    return ToolResult::err(
                        "Invalid 'axis' (expected 'X', 'Y', or 'Z')",
                        json!({ "valid": ["X", "Y", "Z"] }),
                    );
                }
            },
        };

        let target_grade = match args.get("target_grade") {
            None | Some(Value::Null) => Iso1940Grade::G2_5,
            Some(v) => match v.as_str().and_then(parse_iso1940_grade) {
                Some(g) => g,
                None => {
                    return ToolResult::err(
                        "Invalid 'target_grade' (expected G0_4, G1_0, G2_5, G6_3, G16, or G40)",
                        json!({ "valid": ["G0_4", "G1_0", "G2_5", "G6_3", "G16", "G40"] }),
                    );
                }
            },
        };

        if action == "workholding_multifidelity" {
            let mut req = match args.get("workholding_requirements") {
                Some(v) if !v.is_null() => match serde_json::from_value::<
                    hainbuch_core::workholding::WorkholdingRequirements,
                >(v.clone())
                {
                    Ok(r) => r,
                    Err(e) => {
                        return ToolResult::err(
                            format!("Invalid 'workholding_requirements': {e}"),
                            json!({ "action": "workholding_multifidelity" }),
                        );
                    }
                },
                _ => hainbuch_core::workholding::WorkholdingRequirements::default(),
            };
            if let Some(v) = args.get("operating_rpm").and_then(|v| v.as_f64()) {
                req.operating_rpm = hainbuch_core::engineering::Rpm(v);
            }
            if let Some(v) = args.get("manufacturer_max_rpm").and_then(|v| v.as_f64()) {
                req.manufacturer_max_rpm = hainbuch_core::engineering::Rpm(v);
            }
            if let Some(v) = args.get("max_runout_um").and_then(|v| v.as_f64()) {
                req.max_runout_um = v;
            }
            if let Some(v) = args.get("min_clamping_force_kn").and_then(|v| v.as_f64()) {
                req.min_clamping_force_kn = v;
            }
            if let Some(v) = args.get("min_wall_thickness_mm").and_then(|v| v.as_f64()) {
                req.min_wall_thickness_mm = hainbuch_core::engineering::LengthMm(v);
            }
            if let Some(v) = args.get("max_mass_kg").and_then(|v| v.as_f64()) {
                req.max_mass_kg = v;
            }
            if let Some(n) = args.get("max_brep_finalists").and_then(|v| v.as_u64()) {
                req.max_brep_finalists = (n as usize).clamp(1, 6);
            }
            let report = match hainbuch_core::workholding::optimize_workholding_system(&req) {
                Ok(r) => r,
                Err(e) => {
                    return ToolResult::err(
                        format!("Multi-fidelity workholding optimization failed: {e}"),
                        json!({ "action": "workholding_multifidelity" }),
                    );
                }
            };
            let commit_best = args
                .get("commit_best_candidate")
                .and_then(|v| v.as_bool())
                .unwrap_or(false);
            let mut committed = false;
            if commit_best && !dry_run {
                if let Some(best) = report.finalists.iter().find(|f| f.release_allowed) {
                    let prev_doc = self.doc.clone();
                    let new_doc = hainbuch_core::workholding::build_workholding_part_document(
                        &best.params,
                        req.chuck_material,
                    );
                    let new_build = new_doc.rebuild(self.deflection);
                    if new_build.solid.is_some() {
                        self.push_undo_snapshot(prev_doc);
                        self.cache.clear();
                        self.doc = new_doc;
                        self.last_build = new_build;
                        self.last_drawing = None;
                        self.hcproj_temp_dir = None;
                        self.bump_doc_revision_and_invalidate_verification(
                            "cad_optimize_part:workholding",
                        );
                        self.sync_session_evidence_if_present();
                        committed = true;
                    }
                }
            }
            let mut payload = serde_json::to_value(&report).unwrap_or_default();
            if let Some(obj) = payload.as_object_mut() {
                obj.insert("ok".into(), json!(report.stage3_verified_count > 0));
                obj.insert("action".into(), json!("workholding_multifidelity"));
                obj.insert("dry_run".into(), json!(dry_run));
                obj.insert("committed".into(), json!(committed));
                obj.insert("can_undo".into(), json!(self.history.can_undo()));
            }
            return ToolResult::ok(payload);
        }

        if action == "snapshot" {
            return match capture_engineering_snapshot(&self.doc, rpm, axis, target_grade) {
                Ok(snap) => {
                    let mut payload = serde_json::to_value(&snap).unwrap_or_default();
                    if let Some(obj) = payload.as_object_mut() {
                        obj.insert("ok".into(), json!(true));
                        obj.insert("action".into(), json!("snapshot"));
                        obj.insert("part_name".into(), json!(self.doc.name));
                        obj.insert(
                            "snapshot".into(),
                            serde_json::to_value(&snap).unwrap_or_default(),
                        );
                    }
                    ToolResult::ok(payload)
                }
                Err(e) => ToolResult::err(
                    format!("Failed to capture engineering snapshot: {e}"),
                    json!({ "action": "snapshot" }),
                ),
            };
        }

        let prev_doc = self.doc.clone();
        let prev_err_count = self
            .last_build
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .count();
        struct ToleranceOptMeta {
            plan: ToleranceOptimizationPlan,
            scan_identity: Option<ToleranceScanIdentity>,
            all_tolerances_bound: bool,
            release_grade_tolerance_verified: bool,
            diagnostics: Vec<String>,
            target_binding_reports: Vec<ToleranceTargetBindingReport>,
        }
        let mut working = self.doc.clone();
        let mut tolerance_opt_meta: Option<ToleranceOptMeta> = None;
        let mut balancing_report_opt: Option<BalancingOptimizationReport> = None;
        let require_confirmation = args
            .get("require_confirmation")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        let explicit_confirmed = args.get("confirmed").and_then(|v| v.as_bool());
        let auto_balance_unconfirmed_preview = action == "auto_balance"
            && ((require_confirmation && explicit_confirmed != Some(true))
                || explicit_confirmed == Some(false));

        let opt_res = match action.as_str() {
            "auto_balance" => {
                let mut cfg = AutoBalanceConfig {
                    rpm,
                    axis,
                    target_grade,
                    ..AutoBalanceConfig::default()
                };
                if let Some(b) = args.get("drill_from_top").and_then(|v| v.as_bool()) {
                    cfg.drill_from_top = b;
                }
                if let Some(v) = match parse_f64_opt("max_hole_dia_mm", 4.0, 100.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    cfg.max_hole_dia_mm = v;
                }
                if let Some(v) = match parse_f64_opt("max_hole_depth_mm", 3.0, 500.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    cfg.max_hole_depth_mm = v;
                }
                if let Some(v) = match parse_f64_opt("min_wall_margin_mm", 1.0, 100.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    cfg.min_wall_margin_mm = v;
                }
                match auto_balance_part_verified(&mut working, &cfg) {
                    Ok(bal_rep) => {
                        balancing_report_opt = Some(bal_rep.clone());
                        Ok(bal_rep.into_action_result())
                    }
                    Err(e) => Err(e),
                }
            }
            "apply_tolerances" => {
                // Optionally infer scan parameters from sandboxed assembly_path or active assembly
                let loaded_asm_opt: Option<AssemblyDocument> = match args.get("assembly_path") {
                    None | Some(Value::Null) => None,
                    Some(v) => {
                        let Some(raw_asm) = v.as_str() else {
                            return ToolResult::err("'assembly_path' must be a string", json!({}));
                        };
                        if raw_asm.trim().is_empty() {
                            None
                        } else {
                            let resolved_asm = match self.resolve_sandboxed_path(raw_asm) {
                                Ok(p) => p,
                                Err(e) => {
                                    return ToolResult::err(e, json!({ "assembly_path": raw_asm }));
                                }
                            };
                            let mut asm = match AssemblyDocument::load_from_file(&resolved_asm) {
                                Ok(a) => a,
                                Err(e) => {
                                    return ToolResult::err(
                                        format!("Failed to load assembly '{raw_asm}': {e}"),
                                        json!({ "assembly_path": raw_asm }),
                                    );
                                }
                            };
                            if let Err(e) =
                                self.canonicalize_assembly_paths_in_place(&mut asm, None)
                            {
                                return ToolResult::err(e, json!({ "assembly_path": raw_asm }));
                            }
                            Some(asm)
                        }
                    }
                };

                let confirmed_spec_ids_opt: Option<Vec<String>> = match args
                    .get("confirmed_spec_ids")
                {
                    None | Some(Value::Null) => None,
                    Some(v) => {
                        let Some(arr) = v.as_array() else {
                            return ToolResult::err(
                                "'confirmed_spec_ids' must be an array of spec_id strings",
                                json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                            );
                        };
                        let mut out = Vec::with_capacity(arr.len());
                        let mut seen = HashSet::with_capacity(arr.len());
                        for item in arr {
                            let Some(s) = item.as_str() else {
                                return ToolResult::err(
                                    "Each entry in 'confirmed_spec_ids' must be a string",
                                    json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                                );
                            };
                            let trimmed = s.trim();
                            if trimmed.is_empty() {
                                return ToolResult::err(
                                        "INVALID_CONFIRMATION_ID: Each entry in 'confirmed_spec_ids' must be a non-empty string — 0 mutation",
                                        json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                                    );
                            }
                            if !seen.insert(trimmed.to_string()) {
                                return ToolResult::err(
                                        format!("DUPLICATE_CONFIRMATION_ID: Duplicate spec_id '{trimmed}' in 'confirmed_spec_ids' — 0 mutation"),
                                        json!({ "action": "apply_tolerances", "spec_id": trimmed, "committed": false, "applied": false }),
                                    );
                            }
                            out.push(trimmed.to_string());
                        }
                        Some(out)
                    }
                };
                let plan_fingerprint_opt: Option<String> = match args.get("plan_fingerprint_sha256")
                {
                    None | Some(Value::Null) => None,
                    Some(v) => {
                        let Some(s) = v.as_str() else {
                            return ToolResult::err(
                                "'plan_fingerprint_sha256' must be a 64-char hex SHA-256 string",
                                json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                            );
                        };
                        let trimmed = s.trim();
                        if trimmed.is_empty() {
                            return ToolResult::err(
                                "INVALID_PLAN_FINGERPRINT: 'plan_fingerprint_sha256' cannot be empty",
                                json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                            );
                        }
                        Some(trimmed.to_string())
                    }
                };
                if plan_fingerprint_opt.is_some() && confirmed_spec_ids_opt.is_none() && !dry_run {
                    return ToolResult::err(
                        "EMPTY_CONFIRMATION: 'plan_fingerprint_sha256' requires explicit non-empty 'confirmed_spec_ids' — 0 mutation",
                        json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                    );
                }

                let mut policy = match args.get("tolerance_policy") {
                    None | Some(Value::Null) => ToleranceOptimizationPolicy::default(),
                    Some(v) => {
                        match serde_json::from_value::<ToleranceOptimizationPolicy>(v.clone()) {
                            Ok(p) => p,
                            Err(e) => {
                                return ToolResult::err(
                                    format!("Invalid 'tolerance_policy': {e}"),
                                    json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                                );
                            }
                        }
                    }
                };
                if let Some(pn_val) = args.get("policy_name").filter(|v| !v.is_null()) {
                    let Some(pn) = pn_val.as_str() else {
                        return ToolResult::err(
                            "'policy_name' must be a string",
                            json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                        );
                    };
                    policy.policy_name = pn.trim().to_string();
                }
                if let Some(us_val) = args.get("unit_system").filter(|v| !v.is_null()) {
                    let Some(us) = us_val.as_str() else {
                        return ToolResult::err(
                            "'unit_system' must be a string",
                            json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                        );
                    };
                    policy.unit_system = us.trim().to_string();
                }
                if let Err(p_err) = policy.validate() {
                    return ToolResult::err(
                        format!("INVALID_POLICY: {p_err}"),
                        json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                    );
                }

                let halton_seed = args
                    .get("halton_seed")
                    .or_else(|| args.get("seed"))
                    .and_then(|v| v.as_u64())
                    .unwrap_or(0);

                let loaded_asm_build = loaded_asm_opt
                    .as_ref()
                    .map(|asm| asm.solve_and_build(self.deflection.max(0.2)));
                let active_asm_for_opt = loaded_asm_opt.is_some() || self.last_assembly.is_some();
                let (mut load_case, mut specs) = if let Some(ref asm) = loaded_asm_opt {
                    infer_scan_params_from_assembly(asm, loaded_asm_build.as_ref())
                } else if let Some(ref asm) = self.last_assembly {
                    infer_scan_params_from_assembly(asm, self.last_assembly_build.as_ref())
                } else {
                    infer_scan_params_from_part(&working)
                };
                if let Some(ct_val) = args.get("custom_tolerances").filter(|v| !v.is_null()) {
                    match serde_json::from_value::<Vec<ToleranceParameterSpec>>(ct_val.clone()) {
                        Ok(mut custom) if !custom.is_empty() => {
                            if custom.len() > 64 {
                                return ToolResult::err(
                                    format!(
                                        "custom_tolerances count {} exceeds safe limit (64)",
                                        custom.len()
                                    ),
                                    json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                                );
                            }
                            let raw_arr = ct_val.as_array();
                            for (i, sp) in custom.iter_mut().enumerate() {
                                if !sp.current_tol.is_finite()
                                    || !sp.candidate_wider_tol.is_finite()
                                    || sp.current_tol <= 0.0
                                    || sp.candidate_wider_tol <= 0.0
                                    || sp.current_tol > 1.0e4
                                    || sp.candidate_wider_tol > 1.0e4
                                {
                                    return ToolResult::err(
                                        format!(
                                            "custom_tolerances[{i}] tolerance values must be finite and in (0, 1e4]"
                                        ),
                                        json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                                    );
                                }
                                let has_explicit_prov = raw_arr
                                    .and_then(|arr| arr.get(i))
                                    .and_then(|item| item.get("provenance"))
                                    .is_some_and(|v| !v.is_null());
                                if !has_explicit_prov
                                    && sp.provenance == ToleranceSpecProvenance::UnknownUnbound
                                {
                                    sp.provenance = ToleranceSpecProvenance::ExplicitManualOverride;
                                }
                            }
                            specs = custom;
                        }
                        Ok(_) => {}
                        Err(e) => {
                            return ToolResult::err(
                                format!("Invalid 'custom_tolerances' specification: {e}"),
                                json!({ "action": "apply_tolerances", "committed": false, "applied": false }),
                            );
                        }
                    }
                }

                load_case.spindle_rpm = rpm;
                if let Some(v) = match parse_f64_opt("axial_draw_force_n", 0.0, 1_000_000.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    load_case.axial_draw_force_n = v;
                }
                if let Some(v) = match parse_f64_opt("cone_half_angle_deg", 0.5, 60.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    load_case.cone_half_angle_deg = v;
                }
                if let Some(v) = match parse_f64_opt("cone_friction_mu", 0.0, 1.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    load_case.cone_friction_mu = v;
                }
                if let Some(v) = match parse_f64_opt("radial_cutting_force_n", 0.0, 500_000.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    load_case.radial_cutting_force_n = v;
                }
                if let Some(v) = match parse_f64_opt("axial_cutting_force_n", 0.0, 500_000.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    load_case.axial_cutting_force_n = v;
                }
                if let Some(v) = match parse_f64_opt("cutting_overhang_mm", 0.0, 2_000.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    load_case.cutting_overhang_mm = v;
                }
                if let Some(v) = match parse_f64_opt("target_max_runout_um", 0.1, 1_000.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    load_case.target_max_runout_um = v;
                }
                if let Some(v) = match parse_f64_opt("max_allowed_gap_um", 0.0, 1_000.0) {
                    Ok(v) => v,
                    Err(e) => return e,
                } {
                    load_case.max_allowed_gap_um = v;
                }
                let sample_count = args
                    .get("sample_count")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(128)
                    .clamp(16, 100_000) as usize;
                let scan_res = if !active_asm_for_opt {
                    run_tolerance_scan_with_context_checked(
                        &working,
                        &self.last_build,
                        &load_case,
                        &specs,
                        sample_count,
                        halton_seed,
                    )
                } else if let Some(ref asm) = loaded_asm_opt {
                    run_assembly_tolerance_scan_bound_checked(
                        asm,
                        loaded_asm_build.as_ref(),
                        &load_case,
                        &specs,
                        sample_count,
                        halton_seed,
                    )
                } else if let Some(ref asm) = self.last_assembly {
                    run_assembly_tolerance_scan_bound_checked(
                        asm,
                        self.last_assembly_build.as_ref(),
                        &load_case,
                        &specs,
                        sample_count,
                        halton_seed,
                    )
                } else {
                    run_tolerance_scan_with_context_checked(
                        &working,
                        &self.last_build,
                        &load_case,
                        &specs,
                        sample_count,
                        halton_seed,
                    )
                };
                let scan_report = match scan_res {
                    Ok(r) => r,
                    Err(e) => {
                        return ToolResult::err(
                            format!("Part optimization 'apply_tolerances' failed: {e}"),
                            json!({
                                "action": "apply_tolerances",
                                "geometry_valid": false,
                                "committed": false,
                                "applied": false,
                                "overall_verdict": OverallEngineeringVerdict::Fail,
                                "error_code": TOLERANCE_GEOMETRY_INVALID_CODE,
                            }),
                        );
                    }
                };
                let plan = plan_tolerance_optimizations_with_build(
                    &working,
                    &self.last_build,
                    &scan_report,
                    &policy,
                );
                let live_plan_fp = plan.plan_fingerprint_sha256.clone();
                tolerance_opt_meta = Some(ToleranceOptMeta {
                    plan: plan.clone(),
                    scan_identity: scan_report.scan_identity.clone(),
                    all_tolerances_bound: scan_report.all_tolerances_bound,
                    release_grade_tolerance_verified: scan_report.release_grade_tolerance_verified,
                    diagnostics: scan_report.tolerance_binding_diagnostics.clone(),
                    target_binding_reports: scan_report.target_binding_reports.clone(),
                });
                if dry_run || confirmed_spec_ids_opt.is_none() {
                    // Strictly read-only preview: NEVER mutates document when unconfirmed or dry_run!
                    apply_tolerance_optimizations(
                        &mut working,
                        &scan_report,
                        rpm,
                        axis,
                        target_grade,
                    )
                } else if let Some(ref confirmed_ids) = confirmed_spec_ids_opt {
                    let expected_fp = plan_fingerprint_opt.as_deref().unwrap_or(&live_plan_fp);
                    apply_tolerance_optimization_plan_confirmed(
                        &mut working,
                        &scan_report,
                        &plan,
                        expected_fp,
                        confirmed_ids,
                        &policy,
                        rpm,
                        axis,
                        target_grade,
                    )
                } else {
                    apply_tolerance_optimizations(
                        &mut working,
                        &scan_report,
                        rpm,
                        axis,
                        target_grade,
                    )
                }
            }
            "add_kss_channels" => {
                let count = match args.get("count") {
                    None | Some(Value::Null) => 6_u32,
                    Some(v) => match v.as_u64().filter(|&n| (1..=64).contains(&n)) {
                        Some(n) => n as u32,
                        None => {
                            return ToolResult::err(
                                "'count' must be an integer in [1, 64]",
                                json!({}),
                            );
                        }
                    },
                };
                let dia_mm = match parse_f64_opt("dia_mm", 0.5, 100.0) {
                    Ok(Some(v)) => v,
                    Ok(None) => 5.0,
                    Err(e) => return e,
                };
                let default_bcd = {
                    let mp = &self.last_build.mass_props;
                    let outer_d = (mp.bbox_max[0] - mp.bbox_min[0])
                        .abs()
                        .max((mp.bbox_max[2] - mp.bbox_min[2]).abs());
                    if outer_d.is_finite() && outer_d > 20.0 {
                        let max_safe = (outer_d - 2.0 * dia_mm - 4.0).max(12.0);
                        (outer_d * 0.62).clamp(12.0, max_safe)
                    } else {
                        95.0
                    }
                };
                let bcd_mm = match parse_f64_opt("bcd_mm", 0.0, 2_000.0) {
                    Ok(Some(v)) => v,
                    Ok(None) => default_bcd,
                    Err(e) => return e,
                };
                let depth_mm = match parse_f64_opt("depth_mm", 0.5, 1_000.0) {
                    Ok(Some(v)) => v,
                    Ok(None) => 25.0,
                    Err(e) => return e,
                };
                let drill_from_top = args
                    .get("drill_from_top")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                apply_kss_flush_channels(
                    &mut working,
                    count,
                    dia_mm,
                    bcd_mm,
                    depth_mm,
                    drill_from_top,
                    rpm,
                    axis,
                    target_grade,
                )
            }
            "tune_parameters" => {
                let material_opt = match args.get("material") {
                    None | Some(Value::Null) => None,
                    Some(v) => {
                        let Some(mat_str) = v.as_str() else {
                            return ToolResult::err("'material' must be a string", json!({}));
                        };
                        match parse_material(mat_str) {
                            Some(m) => Some(m),
                            None => {
                                return ToolResult::err(
                                    format!("Unknown material '{mat_str}'"),
                                    json!({ "material": mat_str }),
                                );
                            }
                        }
                    }
                };
                let mut param_updates: Vec<(String, f64)> = Vec::new();
                if let Some(params_val) = args.get("parameters") {
                    if !params_val.is_null() {
                        let Some(map) = params_val.as_object() else {
                            return ToolResult::err(
                                "'parameters' must be a JSON object mapping parameter name -> finite number",
                                json!({}),
                            );
                        };
                        let mut keys: Vec<&String> = map.keys().collect();
                        keys.sort();
                        for k in keys {
                            let val = &map[k];
                            let Some(num) = val.as_f64().filter(|n| n.is_finite()) else {
                                return ToolResult::err(
                                    format!("Parameter '{k}' must have a finite numeric value"),
                                    json!({ "parameter": k }),
                                );
                            };
                            param_updates.push((k.clone(), num));
                        }
                    }
                }
                if !param_updates.is_empty() {
                    let valid_params: Vec<String> =
                        working.parameters.iter().map(|p| p.name.clone()).collect();
                    let unknown: Vec<String> = param_updates
                        .iter()
                        .filter(|(k, _)| !working.parameters.iter().any(|p| p.name == *k))
                        .map(|(k, _)| k.clone())
                        .collect();
                    if !unknown.is_empty() {
                        return ToolResult::err(
                            format!(
                                "Unknown parameter(s) {:?} for tune_parameters (valid parameters: {:?})",
                                unknown, valid_params
                            ),
                            json!({
                                "action": "tune_parameters",
                                "unknown_parameters": unknown,
                                "valid_parameters": valid_params,
                                "committed": false,
                                "applied": false,
                                "rolled_back": true,
                            }),
                        );
                    }
                }
                let res = apply_material_and_parameters(
                    &mut working,
                    material_opt,
                    &param_updates,
                    rpm,
                    axis,
                    target_grade,
                );
                if res.is_ok() {
                    if let Some(mat) = material_opt {
                        working.assign_material_explicit(mat);
                    }
                }
                res
            }
            other => {
                return ToolResult::err(
                    format!("Unknown cad_optimize_part action '{other}'"),
                    json!({ "action": other }),
                );
            }
        };

        let attach_tolerance_meta =
            |payload: &mut Value, meta: Option<&ToleranceOptMeta>, committed: bool| {
                if let (Some(m), Some(obj)) = (meta, payload.as_object_mut()) {
                    obj.insert(
                        "tolerance_plan".into(),
                        serde_json::to_value(&m.plan).unwrap_or_default(),
                    );
                    obj.insert("plan_id".into(), json!(m.plan.plan_id));
                    obj.insert(
                        "plan_fingerprint_sha256".into(),
                        json!(m.plan.plan_fingerprint_sha256),
                    );
                    obj.insert("read_only_preview".into(), json!(!committed));
                    obj.insert(
                        "tolerance_scan_identity".into(),
                        serde_json::to_value(&m.scan_identity).unwrap_or_default(),
                    );
                    obj.insert("all_tolerances_bound".into(), json!(m.all_tolerances_bound));
                    obj.insert(
                        "release_grade_tolerance_verified".into(),
                        json!(m.release_grade_tolerance_verified),
                    );
                    obj.insert("tolerance_binding_diagnostics".into(), json!(m.diagnostics));
                    obj.insert(
                        "target_binding_reports".into(),
                        serde_json::to_value(&m.target_binding_reports).unwrap_or_default(),
                    );
                }
            };

        let attach_balancing_meta =
            |payload: &mut Value, bal: Option<&BalancingOptimizationReport>| {
                if let (Some(b), Some(obj)) = (bal, payload.as_object_mut()) {
                    obj.insert(
                        "target_grade".into(),
                        serde_json::to_value(b.target_grade).unwrap_or_default(),
                    );
                    obj.insert("target_g_mm_s".into(), json!(b.target_g_mm_s));
                    obj.insert(
                        "before_effective_g_mm_s".into(),
                        json!(b.before_effective_g_mm_s),
                    );
                    obj.insert("residual_g_stat_mm_s".into(), json!(b.residual_g_stat_mm_s));
                    obj.insert("residual_g_dyn_mm_s".into(), json!(b.residual_g_dyn_mm_s));
                    obj.insert(
                        "residual_effective_g_mm_s".into(),
                        json!(b.residual_effective_g_mm_s),
                    );
                    obj.insert(
                        "residual_grade_achieved".into(),
                        json!(b.residual_grade_achieved),
                    );
                    obj.insert("target_achieved".into(), json!(b.target_achieved));
                    obj.insert("verify_clean".into(), json!(b.verify_clean));
                    obj.insert(
                        "overall_verdict".into(),
                        serde_json::to_value(b.overall_verdict).unwrap_or_default(),
                    );
                    obj.insert("passed".into(), json!(b.passed));
                    obj.insert("already_balanced".into(), json!(b.already_balanced));
                    obj.insert("failure_reasons".into(), json!(b.failure_reasons));
                    if let Some(gs) = b.candidate_best_g_stat_mm_s {
                        obj.insert("candidate_best_g_stat_mm_s".into(), json!(gs));
                    }
                    if let Some(gd) = b.candidate_best_g_dyn_mm_s {
                        obj.insert("candidate_best_g_dyn_mm_s".into(), json!(gd));
                    }
                    if let Some(ref gr) = b.candidate_best_grade {
                        obj.insert("candidate_best_grade".into(), json!(gr));
                    }
                }
            };

        let opt_res = match opt_res {
            Ok(r) => r,
            Err(e) => {
                let mut details = json!({
                    "action": action,
                    "committed": false,
                    "applied": false,
                    "rolled_back": true,
                });
                attach_tolerance_meta(&mut details, tolerance_opt_meta.as_ref(), false);
                return ToolResult::err(
                    format!("Part optimization '{action}' failed: {e}"),
                    details,
                );
            }
        };

        let balancing_target_ok = balancing_report_opt
            .as_ref()
            .is_none_or(|b| b.target_achieved && b.verify_clean);

        if dry_run || auto_balance_unconfirmed_preview {
            let mut payload = serde_json::to_value(&opt_res).unwrap_or_default();
            if let Some(obj) = payload.as_object_mut() {
                obj.insert("ok".into(), json!(balancing_target_ok));
                obj.insert("action".into(), json!(action));
                obj.insert("dry_run".into(), json!(dry_run));
                obj.insert("committed".into(), json!(false));
                obj.insert("rolled_back".into(), json!(false));
                obj.insert("can_undo".into(), json!(self.history.can_undo()));
                if auto_balance_unconfirmed_preview {
                    obj.insert("confirmation_required".into(), json!(true));
                    obj.insert("read_only_preview".into(), json!(true));
                }
            }
            attach_tolerance_meta(&mut payload, tolerance_opt_meta.as_ref(), false);
            attach_balancing_meta(&mut payload, balancing_report_opt.as_ref());
            return ToolResult::ok(payload);
        }

        if !opt_res.applied || !balancing_target_ok {
            let mut payload = serde_json::to_value(&opt_res).unwrap_or_default();
            if let Some(obj) = payload.as_object_mut() {
                obj.insert("ok".into(), json!(balancing_target_ok));
                obj.insert("action".into(), json!(action));
                obj.insert("dry_run".into(), json!(false));
                obj.insert("committed".into(), json!(false));
                obj.insert("rolled_back".into(), json!(!balancing_target_ok));
                obj.insert("can_undo".into(), json!(self.history.can_undo()));
            }
            attach_tolerance_meta(&mut payload, tolerance_opt_meta.as_ref(), false);
            attach_balancing_meta(&mut payload, balancing_report_opt.as_ref());
            return ToolResult::ok(payload);
        }

        if let Some(fid) = opt_res.feature_id_added {
            working.auto_bind_tnp_for_feature(fid, &self.last_build.tnp_registry);
        }
        if let Err(msg) = self.canonicalize_part_paths_in_place(
            &mut working,
            self.hcproj_temp_dir.as_ref().map(|d| d.path()),
        ) {
            return ToolResult::err(msg, json!({ "action": action, "rolled_back": true }));
        }

        let (mut test_out, _opt_audit) =
            working.rebuild_incremental_and_reconcile(&mut self.cache, self.deflection);
        if action == "tune" && !test_out.has_errors() && test_out.solid.is_some() {
            if let Some(mat_str) = args.get("material").and_then(|v| v.as_str()) {
                if let Some(mat) = parse_material(mat_str) {
                    if working.has_external_linked_cad_sources()
                        && !working
                            .audit_linked_cad_sources(Some(&test_out))
                            .drift_detected
                    {
                        working.assign_material_explicit_with_build(mat, &test_out);
                        test_out.mass_grams =
                            Self::compute_verified_mass_grams(&working, &test_out);
                    }
                }
            }
        }
        let new_err_count = test_out
            .diagnostics
            .iter()
            .filter(|d| d.severity == Severity::Error)
            .count();
        let new_feature_failed = opt_res
            .feature_id_added
            .map(|fid| {
                test_out
                    .diagnostics
                    .iter()
                    .any(|d| d.feature_id == fid && d.severity == Severity::Error)
            })
            .unwrap_or(false);
        let failed =
            test_out.solid.is_none() || new_feature_failed || new_err_count > prev_err_count;

        if failed && auto_rollback {
            self.cache.clear();
            return ToolResult::err(
                "Optimization produced CAD rebuild errors and was automatically rolled back",
                json!({
                    "action": action,
                    "rolled_back": true,
                    "attempted_feature_id": opt_res.feature_id_added,
                    "diagnostics": Self::diagnostics_json(&test_out),
                }),
            );
        }

        self.push_undo_snapshot(prev_doc);
        self.doc = working;
        self.last_build = test_out;
        self.bump_doc_revision_and_invalidate_verification("cad_optimize_part");
        self.sync_session_evidence_if_present();
        // Keep cached drawing PMI synchronized whenever native 3D PMI GD&T tolerances are updated.
        if action == "apply_tolerances" {
            if let Some(ref mut drw) = self.last_drawing {
                drw.datum_tags = self.doc.pmi_datums.clone();
                drw.gdt_callouts = self.doc.pmi_gdt.clone();
            }
        }

        let mut payload = serde_json::to_value(&opt_res).unwrap_or_default();
        if let Some(obj) = payload.as_object_mut() {
            obj.insert("ok".into(), json!(!failed && balancing_target_ok));
            obj.insert("action".into(), json!(action));
            obj.insert("dry_run".into(), json!(false));
            obj.insert("committed".into(), json!(true));
            obj.insert("rolled_back".into(), json!(false));
            obj.insert("can_undo".into(), json!(self.history.can_undo()));
            self.attach_document_provenance_fields(obj);
        }
        attach_tolerance_meta(&mut payload, tolerance_opt_meta.as_ref(), true);
        attach_balancing_meta(&mut payload, balancing_report_opt.as_ref());
        ToolResult::ok(payload)
    }

    // -------------------------------------------------------------------------
    // Tool 28: cad_toolbox
    // -------------------------------------------------------------------------
    fn tool_toolbox(&mut self, args: &Value) -> ToolResult {
        let action = args
            .get("action")
            .and_then(|v| v.as_str())
            .unwrap_or("list")
            .trim()
            .to_ascii_lowercase();

        match action.as_str() {
            "list" => {
                let catalog = list_toolbox_catalog();
                ToolResult::ok(json!({
                    "ok": true,
                    "action": "list",
                    "count": catalog.len(),
                    "catalog": catalog,
                }))
            }
            "create_part" | "add_to_assembly" => {
                let spec = match parse_toolbox_spec(args) {
                    Ok(s) => s,
                    Err(e) => return ToolResult::err(e, json!({ "action": action })),
                };
                let mut part_doc = match generate_toolbox_part_document(&spec) {
                    Ok(d) => d,
                    Err(e) => {
                        return ToolResult::err(
                            format!("Toolbox generation failed: {e}"),
                            json!({ "action": action, "spec": spec }),
                        );
                    }
                };
                if let Some(custom_name) = args.get("name").and_then(|v| v.as_str()) {
                    if !custom_name.trim().is_empty() {
                        part_doc.name = custom_name.trim().to_string();
                    }
                }
                if let Some(mat_str) = args.get("material").and_then(|v| v.as_str()) {
                    if let Some(mat) = parse_material(mat_str) {
                        part_doc.assign_material_explicit(mat);
                    } else {
                        return ToolResult::err(
                            format!("Unknown material '{mat_str}'"),
                            json!({}),
                        );
                    }
                }

                if action == "create_part" {
                    let mut next_cache = RebuildCache::default();
                    let next_build =
                        part_doc.rebuild_incremental(&mut next_cache, self.deflection);
                    if next_build.solid.is_none() || next_build.has_errors() {
                        return ToolResult::err(
                            "Toolbox part rebuild failed — active session document left unchanged",
                            json!({
                                "action": "create_part",
                                "spec": spec,
                                "diagnostics": Self::diagnostics_json(&next_build),
                            }),
                        );
                    }
                    self.push_undo_snapshot(self.doc.clone());
                    self.doc = part_doc;
                    self.cache = next_cache;
                    self.last_build = next_build;
                    self.clear_auxiliary_session_caches();
                    self.bump_doc_revision_and_invalidate_verification("cad_toolbox:create_part");
                    let mut payload = self.state_summary_json();
                    payload["ok"] = json!(true);
                    payload["action"] = json!("create_part");
                    payload["spec"] = json!(spec);
                    payload["volume_mm3"] = json!(self.last_build.mass_props.volume_mm3);
                    payload["mass_grams"] = json!(self.last_build.mass_grams);
                    ToolResult::ok(payload)
                } else {
                    let translation_mm = parse_vec3_opt(args.get("translation_mm"))
                        .unwrap_or([0.0, 0.0, 0.0]);
                    let rotation_deg = parse_vec3_opt(args.get("rotation_deg"))
                        .unwrap_or([0.0, 0.0, 0.0]);
                    let fixed = args.get("fixed").and_then(|v| v.as_bool()).unwrap_or(false);
                    let color = parse_vec3_opt(args.get("color"))
                        .map(|c| [c[0] as f32, c[1] as f32, c[2] as f32])
                        .unwrap_or([0.66, 0.70, 0.75]);
                    let comp_name = args
                        .get("component_name")
                        .or_else(|| args.get("name"))
                        .and_then(|v| v.as_str())
                        .filter(|s| !s.trim().is_empty())
                        .map(|s| s.trim().to_string())
                        .unwrap_or_else(|| part_doc.name.clone());
                    let part_number = args
                        .get("part_number")
                        .and_then(|v| v.as_str())
                        .filter(|s| !s.trim().is_empty())
                        .map(|s| s.trim().to_string())
                        .unwrap_or_else(|| part_doc.name.clone());

                    let mut asm = self
                        .last_assembly
                        .clone()
                        .unwrap_or_else(|| AssemblyDocument::empty("Normteile-Baugruppe"));
                    let comp_id = asm.add_part_component(
                        comp_name.clone(),
                        part_number.clone(),
                        part_doc,
                        translation_mm,
                        rotation_deg,
                        fixed,
                        color,
                    );
                    let build = asm.solve_and_build(self.deflection);
                    let asm_name = asm.name.clone();
                    let comp_count = asm.components.len();
                    let payload = json!({
                        "ok": true,
                        "action": "add_to_assembly",
                        "spec": spec,
                        "assembly_name": asm_name,
                        "component_id": comp_id,
                        "component_name": comp_name,
                        "part_number": part_number,
                        "component_count": comp_count,
                        "all_materials_verified": build.all_materials_verified,
                        "unverified_material_components": build.unverified_material_components,
                        "verified_total_mass_grams": build.verified_total_mass_grams,
                        "verified_mass_kg": build.verified_total_mass_grams.map(|g| g / 1000.0),
                        "verified_center_of_gravity_mm": build.verified_center_of_gravity_mm,
                        "has_material_source_drift": build.has_any_material_source_drift(),
                        "leaves": Self::assembly_leaves_json(&asm, &build),
                        "total_mass_grams": build.verified_total_mass_grams,
                        "bom": build.bom,
                        "diagnostics": build.diagnostics,
                    });
                    self.last_assembly = Some(asm);
                    self.last_assembly_build = Some(build);
                    self.active_target_is_assembly = true;
                    ToolResult::ok(payload)
                }
            }
            other => ToolResult::err(
                format!(
                    "Unknown toolbox action '{other}' (expected list | create_part | add_to_assembly)"
                ),
                json!({ "action": other }),
            ),
        }
    }
}

// =============================================================================
// Parsing Helpers
// =============================================================================

fn parse_sheet_size(s: &str) -> Result<SheetSize, String> {
    match s.trim().to_ascii_uppercase().as_str() {
        "A4" | "A4LANDSCAPE" => Ok(SheetSize::A4Landscape),
        "A3" | "A3LANDSCAPE" => Ok(SheetSize::A3Landscape),
        "A2" | "A2LANDSCAPE" => Ok(SheetSize::A2),
        "A1" | "A1LANDSCAPE" => Ok(SheetSize::A1),
        "A0" | "A0LANDSCAPE" => Ok(SheetSize::A0),
        other => Err(format!(
            "Unknown sheet_size '{other}' (expected A4, A3, A2, A1, or A0)"
        )),
    }
}

fn parse_sheet_orientation(s: &str) -> Result<SheetOrientation, String> {
    match s.trim().to_ascii_lowercase().as_str() {
        "landscape" | "quer" | "querformat" => Ok(SheetOrientation::Landscape),
        "portrait" | "hoch" | "hochformat" => Ok(SheetOrientation::Portrait),
        other => Err(format!(
            "Unknown orientation '{other}' (expected landscape or portrait)"
        )),
    }
}

fn parse_gdt_symbol(s: &str) -> Result<GdtSymbol, String> {
    match s.trim().to_ascii_lowercase().as_str() {
        "straightness" | "str" | "geradheit" => Ok(GdtSymbol::Straightness),
        "flatness" | "flat" | "ebenheit" => Ok(GdtSymbol::Flatness),
        "circularity" | "circ" | "roundness" | "rundheit" => Ok(GdtSymbol::Circularity),
        "cylindricity" | "cyl" | "zylinderform" => Ok(GdtSymbol::Cylindricity),
        "profile_line" | "profileline" | "profl" | "linienprofil" => Ok(GdtSymbol::ProfileLine),
        "profile_surface" | "profilesurface" | "profs" | "flaechenprofil" => {
            Ok(GdtSymbol::ProfileSurface)
        }
        "parallelism" | "par" | "parallelitaet" => Ok(GdtSymbol::Parallelism),
        "perpendicularity" | "perp" | "rechtwinkligkeit" => Ok(GdtSymbol::Perpendicularity),
        "angularity" | "ang" | "neigung" => Ok(GdtSymbol::Angularity),
        "position" | "pos" => Ok(GdtSymbol::Position),
        "concentricity" | "conc" | "konzentrizitaet" => Ok(GdtSymbol::Concentricity),
        "runout" | "run" | "rundlauf" => Ok(GdtSymbol::Runout),
        other => Err(format!("unknown GD&T symbol '{other}'")),
    }
}

fn parse_detail_views(arr: &[Value]) -> Result<Vec<DetailViewSpec>, String> {
    let mut out = Vec::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let default_label = char::from(b'A' + (idx % 26) as u8).to_string();
        let label = item
            .get("label")
            .and_then(|v| v.as_str())
            .filter(|s| !s.trim().is_empty())
            .map(|s| s.trim().to_string())
            .unwrap_or(default_label);
        let source_view = item
            .get("source_view")
            .and_then(|v| v.as_str())
            .unwrap_or("Front")
            .to_string();
        let center_u_mm = item
            .get("center_u_mm")
            .and_then(|v| v.as_f64())
            .ok_or_else(|| format!("detail_views[{idx}] requires numeric 'center_u_mm'"))?;
        let center_v_mm = item
            .get("center_v_mm")
            .and_then(|v| v.as_f64())
            .ok_or_else(|| format!("detail_views[{idx}] requires numeric 'center_v_mm'"))?;
        let radius_mm = item
            .get("radius_mm")
            .and_then(|v| v.as_f64())
            .ok_or_else(|| format!("detail_views[{idx}] requires numeric 'radius_mm'"))?;
        let zoom_scale = item
            .get("zoom_scale")
            .and_then(|v| v.as_f64())
            .unwrap_or(2.0);
        if !center_u_mm.is_finite()
            || !center_v_mm.is_finite()
            || !radius_mm.is_finite()
            || radius_mm <= 0.0
            || !zoom_scale.is_finite()
            || zoom_scale <= 0.0
        {
            return Err(format!(
                "detail_views[{idx}] has invalid numeric parameters"
            ));
        }
        out.push(DetailViewSpec {
            label,
            source_view,
            center_u_mm,
            center_v_mm,
            radius_mm,
            zoom_scale,
        });
    }
    Ok(out)
}

fn parse_auxiliary_views(arr: &[Value]) -> Result<Vec<AuxiliaryViewSpec>, String> {
    let mut out = Vec::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let default_label = char::from(b'A' + (idx % 26) as u8).to_string();
        let label = item
            .get("label")
            .and_then(|v| v.as_str())
            .filter(|s| !s.trim().is_empty())
            .map(|s| s.trim().to_string())
            .unwrap_or(default_label);
        let direction = parse_vec3_opt(item.get("direction")).ok_or_else(|| {
            format!("auxiliary_views[{idx}] requires numeric 3-element 'direction' [x, y, z]")
        })?;
        let norm_sq =
            direction[0] * direction[0] + direction[1] * direction[1] + direction[2] * direction[2];
        if !norm_sq.is_finite() || norm_sq <= 1e-12 {
            return Err(format!(
                "auxiliary_views[{idx}]: direction must be a finite non-zero vector"
            ));
        }
        out.push(AuxiliaryViewSpec { label, direction });
    }
    Ok(out)
}

fn parse_flange_edge(s: &str) -> Result<FlangeEdge, String> {
    match s.trim().to_ascii_lowercase().as_str() {
        "pos_x" | "posx" | "+x" | "right" | "rechts" => Ok(FlangeEdge::PosX),
        "neg_x" | "negx" | "-x" | "left" | "links" => Ok(FlangeEdge::NegX),
        "pos_z" | "posz" | "+z" | "front" | "vorne" => Ok(FlangeEdge::PosZ),
        "neg_z" | "negz" | "-z" | "back" | "hinten" => Ok(FlangeEdge::NegZ),
        other => Err(format!(
            "Unknown flange edge '{other}' (expected pos_x, neg_x, pos_z, or neg_z)"
        )),
    }
}

fn parse_bend_direction(s: &str) -> Result<BendDirection, String> {
    match s.trim().to_ascii_lowercase().as_str() {
        "up" | "+y" | "hoch" => Ok(BendDirection::Up),
        "down" | "-y" | "runter" => Ok(BendDirection::Down),
        other => Err(format!(
            "Unknown bend direction '{other}' (expected up or down)"
        )),
    }
}

fn parse_metric_size(args: &Value, default_m: u32) -> Result<u32, String> {
    let Some(val) = args.get("metric_size") else {
        return Ok(default_m);
    };
    if let Some(n) = val.as_u64() {
        return u32::try_from(n).map_err(|_| "metric_size out of range".to_string());
    }
    if let Some(s) = val.as_str() {
        let stripped = s.trim().trim_start_matches(['M', 'm']).trim();
        return stripped
            .parse::<u32>()
            .map_err(|_| format!("Invalid metric_size '{s}' (expected e.g. 8 or 'M8')"));
    }
    Err("metric_size must be an integer or string like 'M8'".to_string())
}

fn parse_toolbox_spec(args: &Value) -> Result<ToolboxSpec, String> {
    let family = args
        .get("family")
        .or_else(|| args.get("standard"))
        .or_else(|| args.get("type"))
        .and_then(|v| v.as_str())
        .ok_or("cad_toolbox requires 'family' (din912|din933|din934|din125|din7|din625)")?
        .trim()
        .to_ascii_lowercase()
        .replace([' ', '-', '_'], "");

    match family.as_str() {
        "din912" | "iso4762" | "socketscrew" | "din912socketscrew" => {
            let metric_size = parse_metric_size(args, 8)?;
            let length_mm = args
                .get("length_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(30.0);
            Ok(ToolboxSpec::Din912SocketScrew {
                metric_size,
                length_mm,
            })
        }
        "din933" | "iso4017" | "hexbolt" | "din933hexbolt" => {
            let metric_size = parse_metric_size(args, 8)?;
            let length_mm = args
                .get("length_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(30.0);
            Ok(ToolboxSpec::Din933HexBolt {
                metric_size,
                length_mm,
            })
        }
        "din934" | "iso4032" | "hexnut" | "din934hexnut" => {
            let metric_size = parse_metric_size(args, 8)?;
            Ok(ToolboxSpec::Din934HexNut { metric_size })
        }
        "din125" | "iso7089" | "washer" | "din125washer" => {
            let metric_size = parse_metric_size(args, 8)?;
            Ok(ToolboxSpec::Din125Washer { metric_size })
        }
        "din7" | "iso2338" | "dowelpin" | "din7dowelpin" => {
            let diameter_mm = args
                .get("diameter_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(6.0);
            let length_mm = args
                .get("length_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(24.0);
            Ok(ToolboxSpec::Din7DowelPin {
                diameter_mm,
                length_mm,
            })
        }
        "din625" | "iso15" | "ballbearing" | "din625ballbearing" => {
            let code = args
                .get("code")
                .and_then(|v| {
                    v.as_str()
                        .map(str::to_string)
                        .or_else(|| v.as_u64().map(|n| n.to_string()))
                })
                .unwrap_or_else(|| "6204".to_string());
            Ok(ToolboxSpec::Din625BallBearing { code })
        }
        other => Err(format!(
            "Unknown toolbox family '{other}' (expected din912, din933, din934, din125, din7, or din625)"
        )),
    }
}

fn parse_base_plane(s: &str) -> Option<BasePlane> {
    match s.trim().to_ascii_lowercase().as_str() {
        "front" | "vorne" | "xy" => Some(BasePlane::Front),
        "back" | "hinten" => Some(BasePlane::Back),
        "top" | "oben" | "xz" => Some(BasePlane::Top),
        "bottom" | "unten" => Some(BasePlane::Bottom),
        "right" | "rechts" | "yz" => Some(BasePlane::Right),
        "left" | "links" => Some(BasePlane::Left),
        _ => None,
    }
}

fn parse_material(s: &str) -> Option<MaterialKind> {
    MaterialKind::from_str_alias(s)
}

fn parse_nonlinear_fem_steps(
    args: &Value,
    default_steps: usize,
    max_steps: usize,
) -> Result<usize, String> {
    let Some(raw) = args
        .get("num_load_steps")
        .or_else(|| args.get("load_steps"))
    else {
        return Ok(default_steps);
    };
    if raw.is_null() {
        return Ok(default_steps);
    }
    let Some(n) = raw.as_u64() else {
        return Err(format!(
            "Invalid 'load_steps' / 'num_load_steps': expected positive integer in 1..={max_steps}, got {raw}"
        ));
    };
    if n < 1 || n as usize > max_steps {
        return Err(format!(
            "Invalid 'load_steps' / 'num_load_steps': value {n} must be within 1..={max_steps}"
        ));
    }
    Ok(n as usize)
}

fn parse_nonlinear_max_newton_iters(args: &Value) -> Result<usize, String> {
    let Some(raw) = args
        .get("max_newton_iters")
        .or_else(|| args.get("max_newton_iterations"))
    else {
        return Ok(25);
    };
    if raw.is_null() {
        return Ok(25);
    }
    let Some(n) = raw.as_u64() else {
        return Err(format!(
            "Invalid 'max_newton_iters': expected integer in 2..=100, got {raw}"
        ));
    };
    if !(2..=100).contains(&n) {
        return Err(format!(
            "Invalid 'max_newton_iters': value {n} must be within 2..=100"
        ));
    }
    Ok(n as usize)
}

fn validate_allowed_tool_keys<'a>(
    args: &'a Value,
    tool_name: &str,
    allowed: &[&str],
) -> Result<&'a serde_json::Map<String, Value>, ToolResult> {
    let Some(obj) = args.as_object() else {
        return Err(ToolResult::err(
            format!(
                "{tool_name} arguments must be a JSON object (got {})",
                json_type_label(args)
            ),
            json!({
                "tool": tool_name,
                "expected_type": "object",
                "actual_type": json_type_label(args),
            }),
        ));
    };
    for key in obj.keys() {
        if !allowed.contains(&key.as_str()) {
            return Err(ToolResult::err(
                format!("Unknown parameter '{key}' in {tool_name}"),
                json!({
                    "tool": tool_name,
                    "unknown_key": key,
                    "allowed_keys": allowed,
                }),
            ));
        }
    }
    Ok(obj)
}

fn parse_opt_strict_str<'a>(
    obj: &'a serde_json::Map<String, Value>,
    field: &str,
) -> Result<Option<&'a str>, ToolResult> {
    match obj.get(field) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::String(s)) => Ok(Some(s.as_str())),
        Some(other) => Err(ToolResult::err(
            format!(
                "Field '{field}' must be a string (got {})",
                json_type_label(other)
            ),
            json!({
                "field": field,
                "expected_type": "string",
                "actual_type": json_type_label(other),
            }),
        )),
    }
}

fn parse_opt_strict_bool(
    obj: &serde_json::Map<String, Value>,
    field: &str,
) -> Result<Option<bool>, ToolResult> {
    match obj.get(field) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Bool(b)) => Ok(Some(*b)),
        Some(other) => Err(ToolResult::err(
            format!(
                "Field '{field}' must be a boolean (got {})",
                json_type_label(other)
            ),
            json!({
                "field": field,
                "expected_type": "boolean",
                "actual_type": json_type_label(other),
            }),
        )),
    }
}

fn parse_opt_strict_usize(
    obj: &serde_json::Map<String, Value>,
    field: &str,
) -> Result<Option<usize>, ToolResult> {
    match obj.get(field) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Number(n)) => {
            let Some(u) = n.as_u64() else {
                return Err(ToolResult::err(
                    format!("Field '{field}' must be a non-negative integer (got {n})"),
                    json!({ "field": field, "expected_type": "non_negative_integer" }),
                ));
            };
            usize::try_from(u).map(Some).map_err(|_| {
                ToolResult::err(
                    format!("Field '{field}' value {u} exceeds platform usize range"),
                    json!({ "field": field, "value": u }),
                )
            })
        }
        Some(other) => Err(ToolResult::err(
            format!(
                "Field '{field}' must be a non-negative integer (got {})",
                json_type_label(other)
            ),
            json!({
                "field": field,
                "expected_type": "non_negative_integer",
                "actual_type": json_type_label(other),
            }),
        )),
    }
}

fn parse_opt_strict_f64_finite(
    obj: &serde_json::Map<String, Value>,
    field: &str,
) -> Result<Option<f64>, ToolResult> {
    match obj.get(field) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Number(n)) => match n.as_f64() {
            Some(x) if x.is_finite() => Ok(Some(x)),
            _ => Err(ToolResult::err(
                format!("Field '{field}' must be a finite number"),
                json!({ "field": field, "expected_type": "finite_number" }),
            )),
        },
        Some(other) => Err(ToolResult::err(
            format!(
                "Field '{field}' must be a finite number (got {})",
                json_type_label(other)
            ),
            json!({
                "field": field,
                "expected_type": "finite_number",
                "actual_type": json_type_label(other),
            }),
        )),
    }
}

fn parse_opt_strict_f64_range(
    obj: &serde_json::Map<String, Value>,
    field: &str,
    min: f64,
    max: f64,
    min_inclusive: bool,
) -> Result<Option<f64>, ToolResult> {
    let Some(x) = parse_opt_strict_f64_finite(obj, field)? else {
        return Ok(None);
    };
    let lower_ok = if min_inclusive { x >= min } else { x > min };
    if !lower_ok || x > max {
        let lb = if min_inclusive { "[" } else { "(" };
        return Err(ToolResult::err(
            format!("Invalid '{field}'={x}: must be finite and in {lb}{min}, {max}]"),
            json!({ "field": field, "value": x, "min": min, "max": max }),
        ));
    }
    Ok(Some(x))
}

fn parse_opt_strict_vec3_f64(
    obj: &serde_json::Map<String, Value>,
    field: &str,
) -> Result<Option<[f64; 3]>, ToolResult> {
    match obj.get(field) {
        None | Some(Value::Null) => Ok(None),
        Some(Value::Array(arr)) => {
            if arr.len() != 3 {
                return Err(ToolResult::err(
                    format!(
                        "Field '{field}' must be a 3-element numeric array [x, y, z] (got len {})",
                        arr.len()
                    ),
                    json!({ "field": field, "expected_len": 3, "actual_len": arr.len() }),
                ));
            }
            let mut out = [0.0_f64; 3];
            for (idx, item) in arr.iter().enumerate() {
                let Some(n) = item.as_f64().filter(|v| v.is_finite()) else {
                    return Err(ToolResult::err(
                        format!(
                            "Field '{field}[{idx}]' must be a finite number (got {})",
                            json_type_label(item)
                        ),
                        json!({ "field": field, "index": idx }),
                    ));
                };
                out[idx] = n;
            }
            Ok(Some(out))
        }
        Some(other) => Err(ToolResult::err(
            format!(
                "Field '{field}' must be a 3-element numeric array [x, y, z] (got {})",
                json_type_label(other)
            ),
            json!({
                "field": field,
                "expected_type": "array[3]",
                "actual_type": json_type_label(other),
            }),
        )),
    }
}

fn parse_vec3_opt(v: Option<&Value>) -> Option<[f64; 3]> {
    let arr = v?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    let out = [arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?];
    if out.iter().all(|x| x.is_finite()) {
        Some(out)
    } else {
        None
    }
}

fn parse_strict_u32(val: &Value, field: &str) -> Result<u32, String> {
    let Some(n) = val.as_u64() else {
        return Err(format!(
            "Invalid '{field}': expected non-negative integer in 0..={}, got {val}",
            u32::MAX
        ));
    };
    u32::try_from(n).map_err(|_| {
        format!(
            "Invalid '{field}': value {n} exceeds maximum u32 ID ({})",
            u32::MAX
        )
    })
}

fn parse_opt_strict_u32(args: &Value, field: &str) -> Result<Option<u32>, String> {
    match args.get(field) {
        None | Some(Value::Null) => Ok(None),
        Some(v) => parse_strict_u32(v, field).map(Some),
    }
}

fn parse_opt_strict_u32_array(
    args: &Value,
    field: &str,
    max_len: usize,
) -> Result<Vec<u32>, String> {
    match args.get(field) {
        None | Some(Value::Null) => Ok(Vec::new()),
        Some(v) => {
            let parsed = parse_strict_u32_array(v, field)?;
            if parsed.len() > max_len {
                return Err(format!(
                    "Invalid '{field}': array length {} exceeds safe limit ({max_len})",
                    parsed.len()
                ));
            }
            Ok(parsed)
        }
    }
}

fn parse_strict_u32_array(val: &Value, field: &str) -> Result<Vec<u32>, String> {
    let Some(arr) = val.as_array() else {
        return Err(format!(
            "Invalid '{field}': expected an array of non-negative u32 integers, got {val}"
        ));
    };
    let mut out = Vec::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        out.push(parse_strict_u32(item, &format!("{field}[{idx}]"))?);
    }
    Ok(out)
}

fn parse_mate_axis(s: &str) -> Option<MateAxis> {
    match s.trim().to_ascii_lowercase().as_str() {
        "x" | "+x" | "-x" => Some(MateAxis::X),
        "y" | "+y" | "-y" => Some(MateAxis::Y),
        "z" | "+z" | "-z" => Some(MateAxis::Z),
        _ => None,
    }
}

fn parse_mate_anchor(v: Option<&Value>) -> Option<MateAnchor> {
    let obj = v?.as_object()?;
    let origin_mm = parse_vec3_opt(obj.get("origin_mm"))?;
    let axis = parse_vec3_opt(obj.get("axis"))?;
    Some(MateAnchor::new(origin_mm, axis))
}

fn parse_mate_kind(m: &Value) -> Result<MateKind, String> {
    let kind = m
        .get("type")
        .and_then(|v| v.as_str())
        .ok_or("missing mate 'type'")?
        .to_ascii_lowercase();
    let axis = parse_mate_axis(m.get("axis").and_then(|v| v.as_str()).unwrap_or("y"))
        .ok_or("invalid mate 'axis' (expected x|y|z)")?;
    match kind.as_str() {
        "rigid" => Ok(MateKind::Rigid {
            offset_mm: parse_vec3_opt(m.get("offset_mm")).unwrap_or([0.0, 0.0, 0.0]),
        }),
        "coincident" => Ok(MateKind::Coincident {
            axis,
            offset_mm: m.get("offset_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
        }),
        "concentric" => Ok(MateKind::Concentric { axis }),
        "distance" => Ok(MateKind::Distance {
            axis,
            distance_mm: m
                .get("distance_mm")
                .and_then(|v| v.as_f64())
                .ok_or("distance mate requires 'distance_mm'")?,
        }),
        "revolute" => Ok(MateKind::Revolute {
            axis,
            axial_offset_mm: m
                .get("axial_offset_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(0.0),
        }),
        "slider" | "prismatic" => Ok(MateKind::Slider {
            axis,
            angle_deg: m.get("angle_deg").and_then(|v| v.as_f64()).unwrap_or(0.0),
        }),
        "parallel" => Ok(MateKind::Parallel { axis }),
        "perpendicular" => Ok(MateKind::Perpendicular { axis }),
        "angle" => Ok(MateKind::Angle {
            axis,
            angle_deg: m
                .get("angle_deg")
                .and_then(|v| v.as_f64())
                .ok_or("angle mate requires 'angle_deg'")?,
        }),
        "limit_distance" => Ok(MateKind::LimitDistance {
            axis,
            min_mm: m.get("min_mm").and_then(|v| v.as_f64()).unwrap_or(0.0),
            max_mm: m.get("max_mm").and_then(|v| v.as_f64()).unwrap_or(50.0),
        }),
        "gear_ratio" | "gear" => Ok(MateKind::GearRatio {
            axis,
            ratio: m.get("ratio").and_then(|v| v.as_f64()).unwrap_or(1.0),
        }),
        other => Err(format!(
            "unknown mate type '{other}' (rigid|coincident|concentric|distance|revolute|slider|parallel|perpendicular|angle|limit_distance|gear_ratio)"
        )),
    }
}

fn constraint_refs_any(c: &SketchConstraint, removed: &HashSet<EntityId>) -> bool {
    match *c {
        SketchConstraint::Fixed { point, .. } => removed.contains(&point),
        SketchConstraint::Coincident { a, b, .. }
        | SketchConstraint::Horizontal { a, b, .. }
        | SketchConstraint::Vertical { a, b, .. }
        | SketchConstraint::Distance { a, b, .. }
        | SketchConstraint::HorizontalDistance { a, b, .. }
        | SketchConstraint::VerticalDistance { a, b, .. } => {
            removed.contains(&a) || removed.contains(&b)
        }
        SketchConstraint::Radius { circle, .. } => removed.contains(&circle),
        SketchConstraint::Parallel { line_a, line_b, .. }
        | SketchConstraint::Perpendicular { line_a, line_b, .. }
        | SketchConstraint::EqualLength { line_a, line_b, .. }
        | SketchConstraint::Angle { line_a, line_b, .. } => {
            removed.contains(&line_a) || removed.contains(&line_b)
        }
        SketchConstraint::EqualRadius {
            circle_a, circle_b, ..
        }
        | SketchConstraint::Concentric {
            circle_a, circle_b, ..
        } => removed.contains(&circle_a) || removed.contains(&circle_b),
        SketchConstraint::TangentLineCircle { line, circle, .. } => {
            removed.contains(&line) || removed.contains(&circle)
        }
        SketchConstraint::Symmetric {
            a, b, axis_line, ..
        } => removed.contains(&a) || removed.contains(&b) || removed.contains(&axis_line),
        SketchConstraint::EllipseRadii { ellipse, .. } => removed.contains(&ellipse),
    }
}

fn add_sketch_entities_from_json(
    sketch: &mut Sketch2D,
    ents: &[Value],
) -> Result<Vec<Value>, String> {
    let mut created_entities: Vec<Value> = Vec::new();
    for (idx, item) in ents.iter().enumerate() {
        let kind = item.get("type").and_then(|v| v.as_str()).unwrap_or("");
        let construction = item
            .get("construction")
            .and_then(|v| v.as_bool())
            .unwrap_or(false);
        match kind {
            "circle" => {
                let cx = item.get("cx").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let cy = item.get("cy").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let radius = match item.get("radius").and_then(|v| v.as_f64()) {
                    Some(r) => r,
                    None => match item.get("diameter").and_then(|v| v.as_f64()) {
                        Some(d) => d * 0.5,
                        None => {
                            return Err(format!(
                                "Entity #{idx} (circle) requires 'radius' or 'diameter'"
                            ));
                        }
                    },
                };
                if !radius.is_finite() || radius <= 0.0 {
                    return Err(format!(
                        "Entity #{idx} (circle): radius must be finite and > 0"
                    ));
                }
                let eid = sketch.add_circle(cx, cy, radius, construction);
                created_entities.push(json!({ "index": idx, "type": "circle", "id": eid }));
            }
            "rectangle" => {
                let cx = item.get("cx").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let cy = item.get("cy").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let Some(width) = item.get("width").and_then(|v| v.as_f64()) else {
                    return Err(format!("Entity #{idx} (rectangle) requires 'width'"));
                };
                let Some(height) = item.get("height").and_then(|v| v.as_f64()) else {
                    return Err(format!("Entity #{idx} (rectangle) requires 'height'"));
                };
                if !width.is_finite() || !height.is_finite() || width <= 0.0 || height <= 0.0 {
                    return Err(format!(
                        "Entity #{idx} (rectangle): width and height must be > 0"
                    ));
                }
                let eid = sketch.add_rectangle(cx, cy, width, height, construction);
                created_entities.push(json!({ "index": idx, "type": "rectangle", "id": eid }));
            }
            "constrained_rect" => {
                let x0 = item.get("x0").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let y0 = item.get("y0").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let Some(width) = item.get("width").and_then(|v| v.as_f64()) else {
                    return Err(format!("Entity #{idx} (constrained_rect) requires 'width'"));
                };
                let Some(height) = item.get("height").and_then(|v| v.as_f64()) else {
                    return Err(format!(
                        "Entity #{idx} (constrained_rect) requires 'height'"
                    ));
                };
                if !x0.is_finite()
                    || !y0.is_finite()
                    || !width.is_finite()
                    || !height.is_finite()
                    || width <= 0.0
                    || height <= 0.0
                {
                    return Err(format!(
                        "Entity #{idx} (constrained_rect): x0, y0, width (>0), and height (>0) must be finite"
                    ));
                }
                let ids = sketch.add_constrained_rect(x0, y0, width, height);
                created_entities
                    .push(json!({ "index": idx, "type": "constrained_rect", "line_ids": ids }));
            }
            "slot" => {
                let x1 = item.get("x1").and_then(|v| v.as_f64()).unwrap_or(-10.0);
                let y1 = item.get("y1").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let x2 = item.get("x2").and_then(|v| v.as_f64()).unwrap_or(10.0);
                let y2 = item.get("y2").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let width = item.get("width").and_then(|v| v.as_f64()).unwrap_or(8.0);
                if !width.is_finite() || width <= 0.0 {
                    return Err(format!("Entity #{idx} (slot): width must be > 0"));
                }
                let eid = sketch.add_slot(x1, y1, x2, y2, width, construction);
                created_entities.push(json!({ "index": idx, "type": "slot", "id": eid }));
            }
            "polygon" => {
                let cx = item.get("cx").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let cy = item.get("cy").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let radius = item.get("radius").and_then(|v| v.as_f64()).unwrap_or(20.0);
                if !cx.is_finite() || !cy.is_finite() || !radius.is_finite() || radius <= 0.0 {
                    return Err(format!(
                        "Entity #{idx} (polygon): cx, cy, and radius (>0) must be finite"
                    ));
                }
                let sides = item
                    .get("sides")
                    .and_then(|v| v.as_u64())
                    .unwrap_or(6)
                    .clamp(3, 64) as usize;
                let ids = sketch.add_polygon(cx, cy, radius, sides, construction);
                created_entities.push(json!({ "index": idx, "type": "polygon", "line_ids": ids }));
            }
            "point" => {
                let x = item.get("x").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let y = item.get("y").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let fixed = item.get("fixed").and_then(|v| v.as_bool()).unwrap_or(false);
                let eid = sketch.add_point(x, y, fixed);
                created_entities.push(json!({ "index": idx, "type": "point", "id": eid }));
            }
            "line" => {
                let (p1, p2) =
                    if let (Some(va), Some(vb)) = (item.get("start_id"), item.get("end_id")) {
                        (
                            parse_strict_u32(va, "line.start_id")?,
                            parse_strict_u32(vb, "line.end_id")?,
                        )
                    } else {
                        let x1 = item.get("x1").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let y1 = item.get("y1").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        let x2 = item.get("x2").and_then(|v| v.as_f64()).unwrap_or(10.0);
                        let y2 = item.get("y2").and_then(|v| v.as_f64()).unwrap_or(0.0);
                        (
                            sketch.add_point(x1, y1, false),
                            sketch.add_point(x2, y2, false),
                        )
                    };
                let eid = sketch.add_line(p1, p2, construction);
                created_entities.push(json!({
                    "index": idx, "type": "line", "id": eid, "start_id": p1, "end_id": p2
                }));
            }
            "polyline_closed" => {
                let Some(pts_arr) = item.get("points").and_then(|v| v.as_array()) else {
                    return Err(format!(
                        "Entity #{idx} (polyline_closed) requires 'points': [[x,y], ...]"
                    ));
                };
                if pts_arr.len() < 3 || pts_arr.len() > 1024 {
                    return Err(format!(
                        "Entity #{idx} (polyline_closed) requires 3..=1024 points"
                    ));
                }
                let mut pt_ids = Vec::with_capacity(pts_arr.len());
                for p in pts_arr {
                    let Some(pair) = p.as_array() else {
                        return Err("Each point must be [x, y]".into());
                    };
                    if pair.len() != 2 {
                        return Err("Each point must have 2 coordinates".into());
                    }
                    let (Some(x), Some(y)) = (pair[0].as_f64(), pair[1].as_f64()) else {
                        return Err("Point coordinates must be numbers".into());
                    };
                    pt_ids.push(sketch.add_point(x, y, false));
                }
                let mut line_ids = Vec::with_capacity(pt_ids.len());
                for i in 0..pt_ids.len() {
                    line_ids.push(sketch.add_line(
                        pt_ids[i],
                        pt_ids[(i + 1) % pt_ids.len()],
                        construction,
                    ));
                }
                created_entities.push(json!({
                    "index": idx, "type": "polyline_closed", "point_ids": pt_ids, "line_ids": line_ids
                }));
            }
            "arc_3pt" => {
                let x1 = item.get("x1").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let y1 = item.get("y1").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let xm = item.get("xm").and_then(|v| v.as_f64()).unwrap_or(5.0);
                let ym = item.get("ym").and_then(|v| v.as_f64()).unwrap_or(5.0);
                let x2 = item.get("x2").and_then(|v| v.as_f64()).unwrap_or(10.0);
                let y2 = item.get("y2").and_then(|v| v.as_f64()).unwrap_or(0.0);
                match sketch.add_arc_3pt(x1, y1, xm, ym, x2, y2, construction) {
                    Some(eid) => {
                        created_entities
                            .push(json!({ "index": idx, "type": "arc_3pt", "id": eid }));
                    }
                    None => {
                        return Err(format!(
                            "Entity #{idx} (arc_3pt): 3 points are collinear or invalid"
                        ));
                    }
                }
            }
            "ellipse" => {
                let cx = item.get("cx").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let cy = item.get("cy").and_then(|v| v.as_f64()).unwrap_or(0.0);
                let Some(rx) = item.get("rx").and_then(|v| v.as_f64()) else {
                    return Err(format!("Entity #{idx} (ellipse) requires 'rx'"));
                };
                let Some(ry) = item.get("ry").and_then(|v| v.as_f64()) else {
                    return Err(format!("Entity #{idx} (ellipse) requires 'ry'"));
                };
                let rotation_rad = item
                    .get("rotation_deg")
                    .and_then(|v| v.as_f64())
                    .map(f64::to_radians)
                    .or_else(|| item.get("rotation_rad").and_then(|v| v.as_f64()))
                    .unwrap_or(0.0);
                let eid = sketch
                    .add_ellipse(cx, cy, rx, ry, rotation_rad, construction)
                    .map_err(|e| format!("Entity #{idx} (ellipse): {e}"))?;
                created_entities.push(json!({ "index": idx, "type": "ellipse", "id": eid }));
            }
            "spline" => {
                let Some(pts_arr) = item.get("points").and_then(|v| v.as_array()) else {
                    return Err(format!(
                        "Entity #{idx} (spline) requires 'points': [[x,y], ...]"
                    ));
                };
                let mut pts = Vec::with_capacity(pts_arr.len());
                for p in pts_arr {
                    let Some(pair) = p.as_array() else {
                        return Err("Each spline point must be [x, y]".into());
                    };
                    if pair.len() != 2 {
                        return Err("Each spline point must have 2 coordinates".into());
                    }
                    let (Some(x), Some(y)) = (pair[0].as_f64(), pair[1].as_f64()) else {
                        return Err("Spline point coordinates must be numbers".into());
                    };
                    pts.push([x, y]);
                }
                let closed = item
                    .get("closed")
                    .and_then(|v| v.as_bool())
                    .unwrap_or(false);
                let eid = sketch
                    .add_spline(&pts, closed, construction)
                    .map_err(|e| format!("Entity #{idx} (spline): {e}"))?;
                created_entities
                    .push(json!({ "index": idx, "type": "spline", "id": eid, "closed": closed }));
            }
            other => {
                return Err(format!(
                    "Unknown sketch entity type '{other}' (valid: circle, rectangle, constrained_rect, slot, polygon, point, line, polyline_closed, arc_3pt, ellipse, spline)"
                ));
            }
        }
    }
    Ok(created_entities)
}

fn add_sketch_constraint_from_json(sk: &mut Sketch2D, c: &Value) -> Result<(), String> {
    let kind = c
        .get("type")
        .and_then(|v| v.as_str())
        .ok_or("missing constraint 'type'")?;
    let u32_req = |k: &str| -> Result<EntityId, String> {
        let val = c
            .get(k)
            .ok_or_else(|| format!("constraint '{kind}' requires '{k}'"))?;
        parse_strict_u32(val, k)
    };
    let f64_req = |k: &str| -> Result<f64, String> {
        c.get(k)
            .and_then(|v| v.as_f64())
            .filter(|x| x.is_finite())
            .ok_or_else(|| format!("constraint '{kind}' requires finite numeric '{k}'"))
    };

    let constraint = match kind {
        "fixed" => SketchConstraint::Fixed {
            id: 0,
            point: u32_req("point")?,
            x: f64_req("x")?,
            y: f64_req("y")?,
        },
        "coincident" => SketchConstraint::Coincident {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
        },
        "horizontal" => SketchConstraint::Horizontal {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
        },
        "vertical" => SketchConstraint::Vertical {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
        },
        "distance" => SketchConstraint::Distance {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
            value: f64_req("value")?,
        },
        "horizontal_distance" => SketchConstraint::HorizontalDistance {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
            value: f64_req("value")?,
        },
        "vertical_distance" => SketchConstraint::VerticalDistance {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
            value: f64_req("value")?,
        },
        "radius" => SketchConstraint::Radius {
            id: 0,
            circle: u32_req("circle")?,
            value: f64_req("value")?,
        },
        "parallel" => SketchConstraint::Parallel {
            id: 0,
            line_a: u32_req("line_a")?,
            line_b: u32_req("line_b")?,
        },
        "perpendicular" => SketchConstraint::Perpendicular {
            id: 0,
            line_a: u32_req("line_a")?,
            line_b: u32_req("line_b")?,
        },
        "equal_length" => SketchConstraint::EqualLength {
            id: 0,
            line_a: u32_req("line_a")?,
            line_b: u32_req("line_b")?,
        },
        "equal_radius" => SketchConstraint::EqualRadius {
            id: 0,
            circle_a: u32_req("circle_a")?,
            circle_b: u32_req("circle_b")?,
        },
        "concentric" => SketchConstraint::Concentric {
            id: 0,
            circle_a: u32_req("circle_a")?,
            circle_b: u32_req("circle_b")?,
        },
        "tangent_line_circle" => SketchConstraint::TangentLineCircle {
            id: 0,
            line: u32_req("line")?,
            circle: u32_req("circle")?,
        },
        "symmetric" => SketchConstraint::Symmetric {
            id: 0,
            a: u32_req("a")?,
            b: u32_req("b")?,
            axis_line: u32_req("axis_line")?,
        },
        "angle" => SketchConstraint::Angle {
            id: 0,
            line_a: u32_req("line_a")?,
            line_b: u32_req("line_b")?,
            angle_deg: f64_req("angle_deg")?,
        },
        "ellipse_radii" => SketchConstraint::EllipseRadii {
            id: 0,
            ellipse: u32_req("ellipse")?,
            rx: f64_req("rx")?,
            ry: f64_req("ry")?,
        },
        other => return Err(format!("unknown constraint type '{other}'")),
    };
    sk.add_constraint(constraint);
    Ok(())
}

fn apply_edit_field(kind: &mut FeatureKind, field: &str, val: &Value) -> Result<(), String> {
    let as_f64 = || {
        val.as_f64()
            .filter(|x| x.is_finite())
            .ok_or_else(|| format!("Field '{field}' expects a finite number"))
    };
    let as_u32 = || parse_strict_u32(val, field);
    let as_bool = || {
        val.as_bool()
            .ok_or_else(|| format!("Field '{field}' expects a boolean"))
    };

    match (kind, field) {
        (FeatureKind::ExtrudeBoss { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        (FeatureKind::ExtrudeBoss { symmetric, .. }, "symmetric") => *symmetric = as_bool()?,
        (FeatureKind::ExtrudeBoss { reverse, .. }, "reverse") => *reverse = as_bool()?,
        (FeatureKind::ExtrudeCut { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        (FeatureKind::ExtrudeCut { through_all, .. }, "through_all") => *through_all = as_bool()?,
        (FeatureKind::ExtrudeCut { symmetric, .. }, "symmetric") => *symmetric = as_bool()?,
        (FeatureKind::ExtrudeCut { reverse, .. }, "reverse") => *reverse = as_bool()?,
        (FeatureKind::HoleWizard { diameter_mm, .. }, "diameter_mm") => *diameter_mm = as_f64()?,
        (FeatureKind::HoleWizard { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        (FeatureKind::HoleWizard { x_mm, .. }, "x_mm") => *x_mm = as_f64()?,
        (FeatureKind::HoleWizard { y_mm, .. }, "y_mm") => *y_mm = as_f64()?,
        (FeatureKind::HoleWizard { through_all, .. }, "through_all") => *through_all = as_bool()?,
        (
            FeatureKind::HoleWizard {
                counterbore_dia_mm, ..
            },
            "counterbore_dia_mm",
        ) => {
            *counterbore_dia_mm = as_f64()?;
        }
        (
            FeatureKind::HoleWizard {
                counterbore_depth_mm,
                ..
            },
            "counterbore_depth_mm",
        ) => {
            *counterbore_depth_mm = as_f64()?;
        }
        (
            FeatureKind::HoleWizard {
                countersink_dia_mm, ..
            },
            "countersink_dia_mm",
        ) => {
            *countersink_dia_mm = as_f64()?;
        }
        (
            FeatureKind::HoleWizard {
                countersink_angle_deg,
                ..
            },
            "countersink_angle_deg",
        ) => {
            *countersink_angle_deg = as_f64()?;
        }
        (
            FeatureKind::HoleWizard {
                modeled_thread_3d, ..
            },
            "modeled_thread_3d",
        ) => {
            *modeled_thread_3d = as_bool()?;
        }
        (
            FeatureKind::HoleWizard {
                thread_designation, ..
            },
            "thread_designation",
        ) => {
            if val.is_null() {
                *thread_designation = None;
            } else if let Some(s) = val.as_str() {
                let t = s.trim();
                *thread_designation = if t.is_empty() {
                    None
                } else {
                    Some(t.to_string())
                };
            } else {
                return Err("Field 'thread_designation' expects a string or null".into());
            }
        }
        (FeatureKind::Thread { designation, .. }, "designation") => {
            *designation = val
                .as_str()
                .ok_or("Field 'designation' expects a string")?
                .trim()
                .to_string();
        }
        (FeatureKind::Thread { nominal_dia_mm, .. }, "nominal_dia_mm") => {
            *nominal_dia_mm = as_f64()?;
        }
        (FeatureKind::Thread { pitch_mm, .. }, "pitch_mm") => *pitch_mm = as_f64()?,
        (FeatureKind::Thread { length_mm, .. }, "length_mm") => *length_mm = as_f64()?,
        (FeatureKind::Thread { x_mm, .. }, "x_mm") => *x_mm = as_f64()?,
        (FeatureKind::Thread { y_mm, .. }, "y_mm") => *y_mm = as_f64()?,
        (FeatureKind::Thread { through_all, .. }, "through_all") => *through_all = as_bool()?,
        (FeatureKind::Thread { is_internal, .. }, "is_internal") => *is_internal = as_bool()?,
        (FeatureKind::Thread { left_hand, .. }, "left_hand") => *left_hand = as_bool()?,
        (FeatureKind::Thread { modeled_3d, .. }, "modeled_3d") => *modeled_3d = as_bool()?,
        (
            FeatureKind::Thread {
                add_chamfer_lead, ..
            },
            "add_chamfer_lead",
        ) => {
            *add_chamfer_lead = as_bool()?;
        }
        (FeatureKind::Knurl { pattern, .. }, "pattern") => {
            let s = val.as_str().ok_or("Field 'pattern' expects a string")?;
            *pattern = KnurlPattern::from_code(s)
                .ok_or_else(|| format!("Unknown knurl pattern '{s}' (RAA|RGE|RBL|RBR)"))?;
        }
        (FeatureKind::Knurl { pitch_mm, .. }, "pitch_mm") => *pitch_mm = as_f64()?,
        (FeatureKind::Knurl { length_mm, .. }, "length_mm") => *length_mm = as_f64()?,
        (FeatureKind::Knurl { offset_mm, .. }, "offset_mm") => *offset_mm = as_f64()?,
        (FeatureKind::Knurl { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        (FeatureKind::Knurl { modeled_3d, .. }, "modeled_3d") => *modeled_3d = as_bool()?,
        (FeatureKind::Groove { offset_mm, .. }, "offset_mm") => *offset_mm = as_f64()?,
        (FeatureKind::Groove { width_mm, .. }, "width_mm") => *width_mm = as_f64()?,
        (FeatureKind::Groove { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        (FeatureKind::Groove { is_internal, .. }, "is_internal") => *is_internal = as_bool()?,
        (FeatureKind::MoveFace { offset_mm, .. }, "offset_mm") => *offset_mm = as_f64()?,
        (FeatureKind::SplitFace { plane, .. }, "offset_mm") => plane.offset_mm = as_f64()?,
        (FeatureKind::SplitFace { plane, .. }, "angle_deg") => plane.angle_deg = as_f64()?,
        (
            FeatureKind::CircularHolePattern {
                bolt_circle_dia_mm, ..
            },
            "bolt_circle_dia_mm",
        ) => {
            *bolt_circle_dia_mm = as_f64()?;
        }
        (FeatureKind::CircularHolePattern { hole_dia_mm, .. }, "hole_dia_mm") => {
            *hole_dia_mm = as_f64()?;
        }
        (FeatureKind::CircularHolePattern { count, .. }, "count") => {
            let c = as_u32()?;
            if c == 0 || c > 200 {
                return Err("Field 'count' must be within 1..=200".into());
            }
            *count = c;
        }
        (FeatureKind::Fillet { radius_mm, .. }, "radius_mm") => *radius_mm = as_f64()?,
        (FeatureKind::Fillet { radius_end_mm, .. }, "radius_end_mm") => {
            *radius_end_mm = if val.is_null() { None } else { Some(as_f64()?) };
        }
        (FeatureKind::Chamfer { distance_mm, .. }, "distance_mm" | "dist_mm") => {
            *distance_mm = as_f64()?
        }
        (FeatureKind::AsymmetricChamfer { dist1_mm, .. }, "dist1_mm" | "d1_mm") => {
            *dist1_mm = as_f64()?
        }
        (FeatureKind::AsymmetricChamfer { dist2_mm, .. }, "dist2_mm" | "d2_mm") => {
            *dist2_mm = as_f64()?
        }
        (FeatureKind::MirrorBody { plane, .. }, "plane" | "mirror_plane") => {
            let s = val
                .as_str()
                .ok_or_else(|| format!("Field '{field}' expects a plane name string"))?;
            let base = parse_base_plane(s).ok_or_else(|| {
                format!("Unknown mirror plane '{s}' (expected front|back|top|bottom|right|left)")
            })?;
            plane.base = base;
        }
        (FeatureKind::MirrorBody { plane, .. }, "offset_mm") => plane.offset_mm = as_f64()?,
        (FeatureKind::MirrorBody { fuse, .. }, "fuse") => *fuse = as_bool()?,
        (FeatureKind::Shell { thickness_mm, .. }, "thickness_mm") => *thickness_mm = as_f64()?,
        (FeatureKind::LoftConic { bottom_dia_mm, .. }, "bottom_dia_mm") => {
            *bottom_dia_mm = as_f64()?
        }
        (FeatureKind::LoftConic { mid_dia_mm, .. }, "mid_dia_mm") => *mid_dia_mm = as_f64()?,
        (FeatureKind::LoftConic { top_dia_mm, .. }, "top_dia_mm") => *top_dia_mm = as_f64()?,
        (FeatureKind::LoftConic { height_mm, .. }, "height_mm") => *height_mm = as_f64()?,
        (FeatureKind::RevolveBoss { angle_deg, .. }, "angle_deg") => *angle_deg = as_f64()?,
        (FeatureKind::RevolveCut { angle_deg, .. }, "angle_deg") => *angle_deg = as_f64()?,
        (FeatureKind::SweepPipe { outer_dia_mm, .. }, "outer_dia_mm") => *outer_dia_mm = as_f64()?,
        (FeatureKind::SweepPipe { wall_mm, .. }, "wall_mm") => *wall_mm = as_f64()?,
        (FeatureKind::SweepPipe { cut, .. }, "cut") => *cut = as_bool()?,
        (
            FeatureKind::SweepPipe {
                spine_sketch_3d_id, ..
            },
            "spine_sketch_3d_id",
        )
        | (
            FeatureKind::SweepProfile {
                spine_sketch_3d_id, ..
            },
            "spine_sketch_3d_id",
        ) => {
            *spine_sketch_3d_id = if val.is_null() { None } else { Some(as_u32()?) };
        }
        (FeatureKind::SweepProfile { cut, .. }, "cut") => *cut = as_bool()?,
        (FeatureKind::SweepProfile { spine_points, .. }, "spine_points") => {
            let arr = val
                .as_array()
                .ok_or("Field 'spine_points' expects an array of [x, y, z] points")?;
            if arr.len() < 2 {
                return Err("Field 'spine_points' requires at least 2 points".into());
            }
            if arr.len() > 512 {
                return Err(format!(
                    "Field 'spine_points' length {} exceeds safe limit (512)",
                    arr.len()
                ));
            }
            let mut pts = Vec::with_capacity(arr.len());
            for p in arr {
                pts.push(
                    parse_vec3_opt(Some(p))
                        .ok_or("Every spine point must be a [x, y, z] triple")?,
                );
            }
            *spine_points = pts;
        }
        (FeatureKind::Draft { angle_deg, .. }, "angle_deg") => *angle_deg = as_f64()?,
        (FeatureKind::LinearPattern { count_x, .. }, "count_x" | "count_1") => {
            let c = as_u32()?;
            if c == 0 || c > 200 {
                return Err("Field 'count_x' must be within 1..=200".into());
            }
            *count_x = c;
        }
        (FeatureKind::LinearPattern { count_z, .. }, "count_z" | "count_y" | "count_2") => {
            let c = as_u32()?;
            if c == 0 || c > 200 {
                return Err("Field 'count_z' must be within 1..=200".into());
            }
            *count_z = c;
        }
        (FeatureKind::LinearPattern { spacing_x_mm, .. }, "spacing_x_mm" | "spacing_1_mm") => {
            *spacing_x_mm = as_f64()?
        }
        (
            FeatureKind::LinearPattern { spacing_z_mm, .. },
            "spacing_z_mm" | "spacing_y_mm" | "spacing_2_mm",
        ) => *spacing_z_mm = as_f64()?,
        (FeatureKind::CircularBodyPattern { count, .. }, "count") => {
            let c = as_u32()?;
            if c == 0 || c > 200 {
                return Err("Field 'count' must be within 1..=200".into());
            }
            *count = c;
        }
        (
            FeatureKind::CircularBodyPattern {
                total_angle_deg, ..
            },
            "total_angle_deg" | "angle_deg",
        ) => {
            *total_angle_deg = as_f64()?;
        }
        (FeatureKind::RefPlane { visible, .. }, "visible") => *visible = as_bool()?,
        (
            FeatureKind::RefPlane {
                definition: Some(RefPlaneDef::OffsetAngle { offset_mm, .. }),
                ..
            },
            "offset_mm",
        ) => *offset_mm = as_f64()?,
        (
            FeatureKind::RefPlane {
                definition: Some(RefPlaneDef::OffsetAngle { angle_deg, .. }),
                ..
            },
            "angle_deg",
        ) => *angle_deg = as_f64()?,
        (
            FeatureKind::RefPlane {
                definition: Some(RefPlaneDef::OffsetAngle { angle_v_deg, .. }),
                ..
            },
            "angle_v_deg",
        ) => *angle_v_deg = as_f64()?,
        (FeatureKind::Rib { thickness_mm, .. }, "thickness_mm") => *thickness_mm = as_f64()?,
        (FeatureKind::Rib { height_mm, .. }, "height_mm") => *height_mm = as_f64()?,
        (FeatureKind::BooleanCombine { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        (FeatureKind::SheetMetal { part }, "thickness_mm") => part.params.thickness_mm = as_f64()?,
        (FeatureKind::SheetMetal { part }, "bend_radius_mm") => {
            part.params.bend_radius_mm = as_f64()?
        }
        (FeatureKind::SheetMetal { part }, "k_factor") => part.params.k_factor = as_f64()?,
        (FeatureKind::SheetMetal { part }, "relief_width_mm") => {
            part.params.relief_width_mm = as_f64()?
        }
        (FeatureKind::SheetMetal { part }, "relief_depth_mm") => {
            part.params.relief_depth_mm = as_f64()?
        }
        (FeatureKind::SheetMetal { part }, "base_width_mm") => part.base_width_mm = as_f64()?,
        (FeatureKind::SheetMetal { part }, "base_depth_mm") => part.base_depth_mm = as_f64()?,
        (FeatureKind::TextEngrave { text, .. }, "text") => {
            let s = val.as_str().ok_or("Field 'text' expects a string")?;
            if s.is_empty() || s.chars().count() > 256 {
                return Err("Field 'text' must be 1..=256 characters".into());
            }
            *text = s.to_string();
        }
        (FeatureKind::TextEngrave { height_mm, .. }, "height_mm") => *height_mm = as_f64()?,
        (FeatureKind::TextEngrave { depth_mm, .. }, "depth_mm") => *depth_mm = as_f64()?,
        (FeatureKind::TextEngrave { spacing_mm, .. }, "spacing_mm") => *spacing_mm = as_f64()?,
        (FeatureKind::TextEngrave { emboss, .. }, "emboss") => *emboss = as_bool()?,
        (FeatureKind::ThickenSurface { thickness_mm, .. }, "thickness_mm") => {
            *thickness_mm = as_f64()?
        }
        (FeatureKind::ThickenSurface { both_sides, .. }, "both_sides") => *both_sides = as_bool()?,
        (FeatureKind::FillPatch { thickness_mm, .. }, "thickness_mm") => *thickness_mm = as_f64()?,
        (FeatureKind::SurfaceKnit { tolerance_mm }, "tolerance_mm") => *tolerance_mm = as_f64()?,
        (FeatureKind::RuledSurface { thickness_mm, .. }, "thickness_mm") => {
            *thickness_mm = as_f64()?
        }
        (FeatureKind::SurfaceExtend { distance_mm, .. }, "distance_mm") => *distance_mm = as_f64()?,
        (
            FeatureKind::SurfaceTrim {
                plane_origin_mm, ..
            },
            "plane_origin_mm",
        ) => {
            *plane_origin_mm = parse_vec3_opt(Some(val))
                .ok_or("Field 'plane_origin_mm' expects a [x, y, z] triple")?;
        }
        (FeatureKind::SurfaceTrim { plane_normal, .. }, "plane_normal") => {
            *plane_normal = parse_vec3_opt(Some(val))
                .ok_or("Field 'plane_normal' expects a [nx, ny, nz] triple")?;
        }
        (FeatureKind::BoundaryPatchG2 { thickness_mm, .. }, "thickness_mm") => {
            *thickness_mm = as_f64()?
        }
        (
            FeatureKind::BoundaryPatchG2 {
                support_face_id, ..
            },
            "support_face_id",
        ) => {
            *support_face_id = if val.is_null() { None } else { Some(as_u32()?) };
        }
        (FeatureKind::WeldmentFrame { spec }, "miter_corners") => spec.miter_corners = as_bool()?,
        (FeatureKind::WeldmentFrame { spec }, "profile") => {
            let s = val.as_str().ok_or("Field 'profile' expects a string")?;
            spec.profile = hainbuch_core::weldments::WeldmentProfileKind::from_name(s)
                .ok_or_else(|| format!("Unknown weldment profile '{s}'"))?;
        }
        (FeatureKind::PipeRouting { spec }, "schedule") => {
            let s = val.as_str().ok_or("Field 'schedule' expects a string")?;
            spec.schedule = hainbuch_core::routing::PipeScheduleKind::from_name(s)
                .ok_or_else(|| format!("Unknown DIN 2605 pipe schedule '{s}' (DN15..DN100)"))?;
        }
        (FeatureKind::PipeRouting { spec }, "bend_radius_mm" | "custom_bend_radius_mm") => {
            spec.custom_bend_radius_mm = if val.is_null() { None } else { Some(as_f64()?) };
        }
        (FeatureKind::PipeRouting { spec }, "waypoints_mm") => {
            let arr = val
                .as_array()
                .ok_or("Field 'waypoints_mm' expects an array of [x, y, z] points")?;
            if arr.len() < 2 {
                return Err("Field 'waypoints_mm' requires at least 2 points".into());
            }
            if arr.len() > 512 {
                return Err(format!(
                    "Field 'waypoints_mm' length {} exceeds safe limit (512)",
                    arr.len()
                ));
            }
            let mut pts = Vec::with_capacity(arr.len());
            for p in arr {
                pts.push(
                    parse_vec3_opt(Some(p)).ok_or("Every waypoint must be a [x, y, z] triple")?,
                );
            }
            spec.waypoints_mm = pts;
        }
        (FeatureKind::GuideLoft { twist_deg, .. }, "twist_deg") => *twist_deg = as_f64()?,
        (FeatureKind::GuideLoft { num_sections, .. }, "num_sections") => {
            *num_sections = as_u32()?.clamp(3, 24);
        }
        (FeatureKind::CurveDrivenPattern { count, .. }, "count") => {
            *count = as_u32()?.clamp(2, 64);
        }
        (FeatureKind::CurveDrivenPattern { align_tangent, .. }, "align_tangent") => {
            *align_tangent = as_bool()?
        }
        (FeatureKind::CurveDrivenPattern { curve_3d, .. }, "curve_3d") => {
            let arr = val
                .as_array()
                .ok_or("Field 'curve_3d' expects an array of [x, y, z] points")?;
            if arr.len() < 2 {
                return Err("Field 'curve_3d' requires at least 2 points".into());
            }
            if arr.len() > 512 {
                return Err(format!(
                    "Field 'curve_3d' length {} exceeds safe limit (512)",
                    arr.len()
                ));
            }
            let mut pts = Vec::with_capacity(arr.len());
            for p in arr {
                pts.push(
                    parse_vec3_opt(Some(p))
                        .ok_or("Every curve_3d point must be a [x, y, z] triple")?,
                );
            }
            *curve_3d = pts;
        }
        (FeatureKind::SheetBaseFlange { base_width_mm, .. }, "base_width_mm") => {
            *base_width_mm = as_f64()?
        }
        (FeatureKind::SheetBaseFlange { base_depth_mm, .. }, "base_depth_mm") => {
            *base_depth_mm = as_f64()?
        }
        (FeatureKind::SheetBaseFlange { params, .. }, "thickness_mm") => {
            params.thickness_mm = as_f64()?
        }
        (FeatureKind::SheetBaseFlange { params, .. }, "bend_radius_mm") => {
            params.bend_radius_mm = as_f64()?
        }
        (FeatureKind::SheetBaseFlange { params, .. }, "k_factor") => params.k_factor = as_f64()?,
        (FeatureKind::SheetEdgeFlange { flange }, "length_mm") => flange.length_mm = as_f64()?,
        (FeatureKind::SheetEdgeFlange { flange }, "angle_deg") => flange.angle_deg = as_f64()?,
        (FeatureKind::SheetUnfold { unfolded }, "unfolded") => *unfolded = as_bool()?,
        _ => {
            return Err(format!(
                "Field '{field}' is not editable on this feature kind"
            ));
        }
    }
    Ok(())
}

fn parse_balancing_axis(s: &str) -> Option<BalancingAxis> {
    match s.trim().to_ascii_lowercase().as_str() {
        "x" | "+x" | "-x" => Some(BalancingAxis::X),
        "y" | "+y" | "-y" => Some(BalancingAxis::Y),
        "z" | "+z" | "-z" => Some(BalancingAxis::Z),
        _ => None,
    }
}

fn parse_iso1940_grade(s: &str) -> Option<Iso1940Grade> {
    let norm: String = s
        .trim()
        .to_ascii_uppercase()
        .chars()
        .filter(|c| !c.is_whitespace())
        .collect();
    match norm.as_str() {
        "G0.4" | "G0_4" | "G0,4" | "0.4" => Some(Iso1940Grade::G0_4),
        "G1" | "G1.0" | "G1_0" | "G1,0" | "1" | "1.0" => Some(Iso1940Grade::G1_0),
        "G2.5" | "G2_5" | "G2,5" | "2.5" => Some(Iso1940Grade::G2_5),
        "G6.3" | "G6_3" | "G6,3" | "6.3" => Some(Iso1940Grade::G6_3),
        "G16" | "G16.0" | "16" | "16.0" => Some(Iso1940Grade::G16),
        "G40" | "G40.0" | "40" | "40.0" => Some(Iso1940Grade::G40),
        _ => None,
    }
}

fn parse_iso2768_linear_class(s: &str) -> Option<Iso2768LinearClass> {
    match s.trim().to_ascii_lowercase().as_str() {
        "f" | "fine" | "fein" => Some(Iso2768LinearClass::Fine),
        "m" | "medium" | "mittel" => Some(Iso2768LinearClass::Medium),
        "c" | "coarse" | "grob" => Some(Iso2768LinearClass::Coarse),
        "v" | "verycoarse" | "very_coarse" | "very-coarse" | "sehr_grob" => {
            Some(Iso2768LinearClass::VeryCoarse)
        }
        _ => None,
    }
}

fn parse_iso2768_geom_class(s: &str) -> Option<Iso2768GeomClass> {
    match s.trim().to_ascii_uppercase().as_str() {
        "H" => Some(Iso2768GeomClass::H),
        "K" => Some(Iso2768GeomClass::K),
        "L" => Some(Iso2768GeomClass::L),
        _ => None,
    }
}

struct StrictVerifyPhysicalValidation {
    node_id: String,
    test_report_ref: String,
    passed_physical_test: bool,
    measured_uncertainty: Option<f64>,
    unit: Option<String>,
}

struct StrictVerifyArgs {
    spec: hainbuch_core::verify::EngineeringSpec,
    criteria_digest_sha256: String,
    coupled_scenario: Option<hainbuch_core::engineering::EngineeringScenario>,
    build_evidence_graph: bool,
    validation_policy_name: Option<String>,
    selected_policy: Option<hainbuch_core::evidence::ValidationPolicy>,
    physical_validations: Vec<StrictVerifyPhysicalValidation>,
    hmac_key_id: Option<String>,
    hmac_secret_env: Option<String>,
    deflection_mm: Option<f64>,
    pmi_verification_scope: PmiVerificationScope,
}

fn json_type_label(v: &Value) -> &'static str {
    match v {
        Value::Null => "null",
        Value::Bool(_) => "boolean",
        Value::Number(_) => "number",
        Value::String(_) => "string",
        Value::Array(_) => "array",
        Value::Object(_) => "object",
    }
}

fn verify_schema_err(msg: impl Into<String>, details: Value) -> (String, Value) {
    (msg.into(), details)
}

fn strict_bool(v: &Value, field: &str) -> Result<bool, (String, Value)> {
    match v {
        Value::Bool(b) => Ok(*b),
        other => Err(verify_schema_err(
            format!(
                "Field '{field}' must be a boolean (got {})",
                json_type_label(other)
            ),
            json!({ "field": field, "expected_type": "boolean", "actual_type": json_type_label(other) }),
        )),
    }
}

fn strict_f64_finite(v: &Value, field: &str) -> Result<f64, (String, Value)> {
    match v {
        Value::Number(n) => match n.as_f64() {
            Some(x) if x.is_finite() => Ok(x),
            _ => Err(verify_schema_err(
                format!("Field '{field}' must be a finite number"),
                json!({ "field": field, "expected_type": "finite_number" }),
            )),
        },
        other => Err(verify_schema_err(
            format!(
                "Field '{field}' must be a finite number (got {})",
                json_type_label(other)
            ),
            json!({ "field": field, "expected_type": "number", "actual_type": json_type_label(other) }),
        )),
    }
}

fn strict_f64_positive(v: &Value, field: &str) -> Result<f64, (String, Value)> {
    let x = strict_f64_finite(v, field)?;
    if x <= 0.0 {
        return Err(verify_schema_err(
            format!("Field '{field}' must be > 0 (got {x})"),
            json!({ "field": field, "value": x, "constraint": "> 0" }),
        ));
    }
    Ok(x)
}

fn strict_f64_non_negative(v: &Value, field: &str) -> Result<f64, (String, Value)> {
    let x = strict_f64_finite(v, field)?;
    if x < 0.0 {
        return Err(verify_schema_err(
            format!("Field '{field}' must be >= 0 (got {x})"),
            json!({ "field": field, "value": x, "constraint": ">= 0" }),
        ));
    }
    Ok(x)
}

fn strict_usize(v: &Value, field: &str, min_val: usize) -> Result<usize, (String, Value)> {
    let Some(u) = v.as_u64() else {
        return Err(verify_schema_err(
            format!(
                "Field '{field}' must be a non-negative integer (got {})",
                json_type_label(v)
            ),
            json!({ "field": field, "expected_type": "integer", "actual_type": json_type_label(v) }),
        ));
    };
    let parsed = usize::try_from(u).map_err(|_| {
        verify_schema_err(
            format!("Field '{field}' integer value {u} overflows usize"),
            json!({ "field": field, "value": u }),
        )
    })?;
    if parsed < min_val {
        return Err(verify_schema_err(
            format!("Field '{field}' must be >= {min_val} (got {parsed})"),
            json!({ "field": field, "value": parsed, "min": min_val }),
        ));
    }
    Ok(parsed)
}

fn strict_non_empty_string(v: &Value, field: &str) -> Result<String, (String, Value)> {
    let Some(s) = v.as_str() else {
        return Err(verify_schema_err(
            format!(
                "Field '{field}' must be a string (got {})",
                json_type_label(v)
            ),
            json!({ "field": field, "expected_type": "string", "actual_type": json_type_label(v) }),
        ));
    };
    let trimmed = s.trim();
    if trimmed.is_empty() {
        return Err(verify_schema_err(
            format!("Field '{field}' must be a non-empty string"),
            json!({ "field": field }),
        ));
    }
    Ok(trimmed.to_string())
}

fn strict_vec3_f64(
    v: &Value,
    field: &str,
    positive_only: bool,
) -> Result<[f64; 3], (String, Value)> {
    let Some(arr) = v.as_array() else {
        return Err(verify_schema_err(
            format!(
                "Field '{field}' must be an array of 3 numbers (got {})",
                json_type_label(v)
            ),
            json!({ "field": field, "expected_type": "number[3]", "actual_type": json_type_label(v) }),
        ));
    };
    if arr.len() != 3 {
        return Err(verify_schema_err(
            format!(
                "Field '{field}' must contain exactly 3 numbers (got {})",
                arr.len()
            ),
            json!({ "field": field, "expected_len": 3, "actual_len": arr.len() }),
        ));
    }
    let mut out = [0.0; 3];
    for (idx, elem) in arr.iter().enumerate() {
        let elem_field = format!("{field}[{idx}]");
        out[idx] = if positive_only {
            strict_f64_positive(elem, &elem_field)?
        } else {
            strict_f64_finite(elem, &elem_field)?
        };
    }
    Ok(out)
}

fn strict_boundary_side(v: &Value, field: &str) -> Result<BoundarySide, (String, Value)> {
    let s = strict_non_empty_string(v, field)?;
    match s.to_ascii_lowercase().as_str() {
        "bottom" | "bottom_y" | "bottomy" | "-y" => Ok(BoundarySide::BottomY),
        "top" | "top_y" | "topy" | "+y" => Ok(BoundarySide::TopY),
        "left" | "left_x" | "leftx" | "-x" => Ok(BoundarySide::LeftX),
        "right" | "right_x" | "rightx" | "+x" => Ok(BoundarySide::RightX),
        "back" | "back_z" | "backz" | "-z" => Ok(BoundarySide::BackZ),
        "front" | "front_z" | "frontz" | "+z" => Ok(BoundarySide::FrontZ),
        _ => Err(verify_schema_err(
            format!(
                "Invalid BoundarySide '{s}' for '{field}' (expected bottom|top|left|right|back|front or BottomY|TopY|LeftX|RightX|BackZ|FrontZ)"
            ),
            json!({ "field": field, "value": s }),
        )),
    }
}

fn validate_allowed_keys(
    obj: &serde_json::Map<String, Value>,
    allowed: &[&str],
    prefix: &str,
) -> Result<(), (String, Value)> {
    for k in obj.keys() {
        if !allowed.contains(&k.as_str()) {
            let full = if prefix.is_empty() {
                k.clone()
            } else {
                format!("{prefix}.{k}")
            };
            return Err(verify_schema_err(
                format!("Unknown field '{full}' in cad_verify_engineering"),
                json!({
                    "unknown_key": full,
                    "scope": if prefix.is_empty() { "top_level" } else { prefix },
                    "allowed_keys": allowed,
                }),
            ));
        }
    }
    Ok(())
}

fn validate_strict_iso286_fit(
    v: &Value,
    prefix: &str,
) -> Result<hainbuch_core::verify::Iso286FitRequirement, (String, Value)> {
    let Some(obj) = v.as_object() else {
        return Err(verify_schema_err(
            format!(
                "Field '{prefix}' must be a JSON object (got {})",
                json_type_label(v)
            ),
            json!({ "field": prefix, "expected_type": "object", "actual_type": json_type_label(v) }),
        ));
    };
    const ALLOWED: &[&str] = &[
        "nominal_dia_mm",
        "hole_zone",
        "shaft_zone",
        "expected_fit_kind",
    ];
    validate_allowed_keys(obj, ALLOWED, prefix)?;

    let nominal_dia_mm = match obj.get("nominal_dia_mm") {
        Some(nv) => strict_f64_positive(nv, &format!("{prefix}.nominal_dia_mm"))?,
        None => {
            return Err(verify_schema_err(
                format!("Missing required field '{prefix}.nominal_dia_mm'"),
                json!({ "field": format!("{prefix}.nominal_dia_mm") }),
            ));
        }
    };
    let hole_zone = match obj.get("hole_zone") {
        Some(hv) => strict_non_empty_string(hv, &format!("{prefix}.hole_zone"))?,
        None => {
            return Err(verify_schema_err(
                format!("Missing required field '{prefix}.hole_zone'"),
                json!({ "field": format!("{prefix}.hole_zone") }),
            ));
        }
    };
    let shaft_zone = match obj.get("shaft_zone") {
        Some(sv) => strict_non_empty_string(sv, &format!("{prefix}.shaft_zone"))?,
        None => {
            return Err(verify_schema_err(
                format!("Missing required field '{prefix}.shaft_zone'"),
                json!({ "field": format!("{prefix}.shaft_zone") }),
            ));
        }
    };
    let expected_fit_kind = match obj.get("expected_fit_kind") {
        None | Some(Value::Null) => None,
        Some(fv) => {
            let kind = strict_non_empty_string(fv, &format!("{prefix}.expected_fit_kind"))?;
            let norm = kind.to_ascii_lowercase();
            if !matches!(norm.as_str(), "clearance" | "transition" | "interference") {
                return Err(verify_schema_err(
                    format!(
                        "Invalid '{prefix}.expected_fit_kind' '{kind}' (expected clearance | transition | interference)"
                    ),
                    json!({ "field": format!("{prefix}.expected_fit_kind"), "value": kind }),
                ));
            }
            Some(norm)
        }
    };

    Ok(hainbuch_core::verify::Iso286FitRequirement {
        nominal_dia_mm,
        hole_zone,
        shaft_zone,
        expected_fit_kind,
    })
}

fn validate_strict_fem_static(
    v: &Value,
    prefix: &str,
) -> Result<hainbuch_core::verify::FemStaticRequirement, (String, Value)> {
    let Some(obj) = v.as_object() else {
        return Err(verify_schema_err(
            format!(
                "Field '{prefix}' must be a JSON object (got {})",
                json_type_label(v)
            ),
            json!({ "field": prefix, "expected_type": "object", "actual_type": json_type_label(v) }),
        ));
    };
    const ALLOWED: &[&str] = &[
        "fixed_side",
        "load_side",
        "force_n",
        "min_safety_factor",
        "max_displacement_mm",
        "grid_resolution",
    ];
    validate_allowed_keys(obj, ALLOWED, prefix)?;

    let fixed_side = match obj.get("fixed_side") {
        None => BoundarySide::BottomY,
        Some(sv) => strict_boundary_side(sv, &format!("{prefix}.fixed_side"))?,
    };
    let load_side = match obj.get("load_side") {
        None => BoundarySide::TopY,
        Some(sv) => strict_boundary_side(sv, &format!("{prefix}.load_side"))?,
    };
    let force_n = match obj.get("force_n") {
        Some(fv) => strict_vec3_f64(fv, &format!("{prefix}.force_n"), false)?,
        None => {
            return Err(verify_schema_err(
                format!("Missing required field '{prefix}.force_n'"),
                json!({ "field": format!("{prefix}.force_n") }),
            ));
        }
    };
    let min_safety_factor = match obj.get("min_safety_factor") {
        None => 1.5,
        Some(sv) => strict_f64_positive(sv, &format!("{prefix}.min_safety_factor"))?,
    };
    let max_displacement_mm = match obj.get("max_displacement_mm") {
        None | Some(Value::Null) => None,
        Some(dv) => Some(strict_f64_positive(
            dv,
            &format!("{prefix}.max_displacement_mm"),
        )?),
    };
    let grid_resolution = match obj.get("grid_resolution") {
        None => 8,
        Some(gv) => strict_usize(gv, &format!("{prefix}.grid_resolution"), 1)?,
    };

    Ok(hainbuch_core::verify::FemStaticRequirement {
        fixed_side,
        load_side,
        force_n,
        min_safety_factor,
        max_displacement_mm,
        grid_resolution,
    })
}

fn validate_strict_fem_thermal(
    v: &Value,
    prefix: &str,
) -> Result<hainbuch_core::verify::FemThermalRequirement, (String, Value)> {
    let Some(obj) = v.as_object() else {
        return Err(verify_schema_err(
            format!(
                "Field '{prefix}' must be a JSON object (got {})",
                json_type_label(v)
            ),
            json!({ "field": prefix, "expected_type": "object", "actual_type": json_type_label(v) }),
        ));
    };
    const ALLOWED: &[&str] = &[
        "cold_side",
        "hot_side",
        "cold_temp_c",
        "hot_temp_c",
        "conductivity_w_mk",
        "max_allowed_heat_flux_w_m2",
        "grid_resolution",
    ];
    validate_allowed_keys(obj, ALLOWED, prefix)?;

    let cold_side = match obj.get("cold_side") {
        None => BoundarySide::BottomY,
        Some(sv) => strict_boundary_side(sv, &format!("{prefix}.cold_side"))?,
    };
    let hot_side = match obj.get("hot_side") {
        None => BoundarySide::TopY,
        Some(sv) => strict_boundary_side(sv, &format!("{prefix}.hot_side"))?,
    };
    let cold_temp_c = match obj.get("cold_temp_c") {
        Some(tv) => strict_f64_finite(tv, &format!("{prefix}.cold_temp_c"))?,
        None => {
            return Err(verify_schema_err(
                format!("Missing required field '{prefix}.cold_temp_c'"),
                json!({ "field": format!("{prefix}.cold_temp_c") }),
            ));
        }
    };
    let hot_temp_c = match obj.get("hot_temp_c") {
        Some(tv) => strict_f64_finite(tv, &format!("{prefix}.hot_temp_c"))?,
        None => {
            return Err(verify_schema_err(
                format!("Missing required field '{prefix}.hot_temp_c'"),
                json!({ "field": format!("{prefix}.hot_temp_c") }),
            ));
        }
    };
    let conductivity_w_mk = match obj.get("conductivity_w_mk") {
        None => 42.0,
        Some(kv) => strict_f64_positive(kv, &format!("{prefix}.conductivity_w_mk"))?,
    };
    let max_allowed_heat_flux_w_m2 = match obj.get("max_allowed_heat_flux_w_m2") {
        None | Some(Value::Null) => None,
        Some(fv) => Some(strict_f64_positive(
            fv,
            &format!("{prefix}.max_allowed_heat_flux_w_m2"),
        )?),
    };
    let grid_resolution = match obj.get("grid_resolution") {
        None => 8,
        Some(gv) => strict_usize(gv, &format!("{prefix}.grid_resolution"), 1)?,
    };

    Ok(hainbuch_core::verify::FemThermalRequirement {
        cold_side,
        hot_side,
        cold_temp_c,
        hot_temp_c,
        conductivity_w_mk,
        max_allowed_heat_flux_w_m2,
        grid_resolution,
    })
}

fn validate_strict_fem_buckling(
    v: &Value,
    prefix: &str,
) -> Result<hainbuch_core::verify::FemBucklingRequirement, (String, Value)> {
    let Some(obj) = v.as_object() else {
        return Err(verify_schema_err(
            format!(
                "Field '{prefix}' must be a JSON object (got {})",
                json_type_label(v)
            ),
            json!({ "field": prefix, "expected_type": "object", "actual_type": json_type_label(v) }),
        ));
    };
    const ALLOWED: &[&str] = &[
        "fixed_side",
        "load_side",
        "force_n",
        "min_critical_load_factor",
        "num_modes",
        "grid_resolution",
    ];
    validate_allowed_keys(obj, ALLOWED, prefix)?;

    let fixed_side = match obj.get("fixed_side") {
        None => BoundarySide::BottomY,
        Some(sv) => strict_boundary_side(sv, &format!("{prefix}.fixed_side"))?,
    };
    let load_side = match obj.get("load_side") {
        None => BoundarySide::TopY,
        Some(sv) => strict_boundary_side(sv, &format!("{prefix}.load_side"))?,
    };
    let force_n = match obj.get("force_n") {
        Some(fv) => strict_vec3_f64(fv, &format!("{prefix}.force_n"), false)?,
        None => {
            return Err(verify_schema_err(
                format!("Missing required field '{prefix}.force_n'"),
                json!({ "field": format!("{prefix}.force_n") }),
            ));
        }
    };
    let min_critical_load_factor = match obj.get("min_critical_load_factor") {
        None => 1.5,
        Some(sv) => strict_f64_positive(sv, &format!("{prefix}.min_critical_load_factor"))?,
    };
    let num_modes = match obj.get("num_modes") {
        None => 2,
        Some(nv) => strict_usize(nv, &format!("{prefix}.num_modes"), 1)?,
    };
    let grid_resolution = match obj.get("grid_resolution") {
        None => 8,
        Some(gv) => strict_usize(gv, &format!("{prefix}.grid_resolution"), 1)?,
    };

    Ok(hainbuch_core::verify::FemBucklingRequirement {
        fixed_side,
        load_side,
        force_n,
        min_critical_load_factor,
        num_modes,
        grid_resolution,
    })
}

fn validate_strict_physical_validations(
    v: &Value,
) -> Result<Vec<StrictVerifyPhysicalValidation>, (String, Value)> {
    let Some(arr) = v.as_array() else {
        return Err(verify_schema_err(
            format!(
                "Field 'physical_validations' must be a JSON array (got {})",
                json_type_label(v)
            ),
            json!({ "field": "physical_validations", "expected_type": "array", "actual_type": json_type_label(v) }),
        ));
    };
    const ALLOWED: &[&str] = &[
        "node_id",
        "test_report_ref",
        "passed_physical_test",
        "measured_uncertainty",
        "unit",
    ];
    let mut out = Vec::with_capacity(arr.len());
    for (idx, item) in arr.iter().enumerate() {
        let prefix = format!("physical_validations[{idx}]");
        let Some(obj) = item.as_object() else {
            return Err(verify_schema_err(
                format!(
                    "Entry '{prefix}' must be a JSON object (got {})",
                    json_type_label(item)
                ),
                json!({ "field": prefix, "expected_type": "object", "actual_type": json_type_label(item) }),
            ));
        };
        validate_allowed_keys(obj, ALLOWED, &prefix)?;
        let node_id = match obj.get("node_id") {
            Some(nv) => strict_non_empty_string(nv, &format!("{prefix}.node_id"))?,
            None => {
                return Err(verify_schema_err(
                    format!(
                        "Each entry in 'physical_validations' requires string '{prefix}.node_id'"
                    ),
                    json!({ "field": format!("{prefix}.node_id") }),
                ));
            }
        };
        let test_report_ref = match obj.get("test_report_ref") {
            Some(rv) => strict_non_empty_string(rv, &format!("{prefix}.test_report_ref"))?,
            None => {
                return Err(verify_schema_err(
                    format!("Each entry in 'physical_validations' requires string '{prefix}.test_report_ref'"),
                    json!({ "field": format!("{prefix}.test_report_ref") }),
                ));
            }
        };
        let passed_physical_test = match obj.get("passed_physical_test") {
            Some(pv) => strict_bool(pv, &format!("{prefix}.passed_physical_test"))?,
            None => {
                return Err(verify_schema_err(
                    format!("Each entry in 'physical_validations' requires boolean '{prefix}.passed_physical_test'"),
                    json!({ "field": format!("{prefix}.passed_physical_test") }),
                ));
            }
        };
        let measured_uncertainty = match obj.get("measured_uncertainty") {
            None | Some(Value::Null) => None,
            Some(mv) => Some(strict_f64_non_negative(
                mv,
                &format!("{prefix}.measured_uncertainty"),
            )?),
        };
        let unit = match obj.get("unit") {
            None | Some(Value::Null) => None,
            Some(uv) => Some(strict_non_empty_string(uv, &format!("{prefix}.unit"))?),
        };
        out.push(StrictVerifyPhysicalValidation {
            node_id,
            test_report_ref,
            passed_physical_test,
            measured_uncertainty,
            unit,
        });
    }
    Ok(out)
}

fn validate_strict_manufacturer_spec(v: &Value, prefix: &str) -> Result<(), (String, Value)> {
    let Some(obj) = v.as_object() else {
        return Err(verify_schema_err(
            format!(
                "Field '{prefix}' must be a JSON object (got {})",
                json_type_label(v)
            ),
            json!({ "field": prefix, "expected_type": "object", "actual_type": json_type_label(v) }),
        ));
    };
    const ALLOWED: &[&str] = &[
        "manufacturer",
        "product_family",
        "product_code",
        "product_revision",
        "datasheet_ref",
        "spec_sha256",
        "max_rpm",
        "max_axial_draw_force_n",
        "max_clamping_force_n",
        "min_workpiece_od_mm",
        "max_workpiece_od_mm",
        "provenance",
    ];
    validate_allowed_keys(obj, ALLOWED, prefix)?;

    if let Some(prov) = obj.get("provenance") {
        let prov_prefix = format!("{prefix}.provenance");
        match prov {
            Value::String(s) if s == "UnverifiedLegacy" => {}
            Value::Object(pobj) => {
                const PROV_VARIANTS: &[&str] = &[
                    "ManualAssumption",
                    "SyntheticTestFixture",
                    "VerifiedSourceDocument",
                ];
                validate_allowed_keys(pobj, PROV_VARIANTS, &prov_prefix)?;
                if pobj.len() != 1 {
                    return Err(verify_schema_err(
                        format!(
                            "Field '{prov_prefix}' must specify exactly one provenance variant"
                        ),
                        json!({ "field": prov_prefix }),
                    ));
                }
                if let Some(ma) = pobj.get("ManualAssumption") {
                    let Some(mobj) = ma.as_object() else {
                        return Err(verify_schema_err(
                            format!("Field '{prov_prefix}.ManualAssumption' must be an object"),
                            json!({ "field": format!("{prov_prefix}.ManualAssumption") }),
                        ));
                    };
                    validate_allowed_keys(
                        mobj,
                        &["note"],
                        &format!("{prov_prefix}.ManualAssumption"),
                    )?;
                }
                if let Some(sf) = pobj.get("SyntheticTestFixture") {
                    let Some(sobj) = sf.as_object() else {
                        return Err(verify_schema_err(
                            format!("Field '{prov_prefix}.SyntheticTestFixture' must be an object"),
                            json!({ "field": format!("{prov_prefix}.SyntheticTestFixture") }),
                        ));
                    };
                    validate_allowed_keys(
                        sobj,
                        &["fixture_id"],
                        &format!("{prov_prefix}.SyntheticTestFixture"),
                    )?;
                }
                if let Some(vd) = pobj.get("VerifiedSourceDocument") {
                    let Some(vobj) = vd.as_object() else {
                        return Err(verify_schema_err(
                            format!(
                                "Field '{prov_prefix}.VerifiedSourceDocument' must be an object"
                            ),
                            json!({ "field": format!("{prov_prefix}.VerifiedSourceDocument") }),
                        ));
                    };
                    const VDOC_ALLOWED: &[&str] = &[
                        "source_document_sha256",
                        "source_uri_or_filename",
                        "source_media_type",
                        "source_units",
                        "product_family",
                        "product_code",
                        "product_revision",
                        "verified_by",
                        "verified_date_iso",
                    ];
                    validate_allowed_keys(
                        vobj,
                        VDOC_ALLOWED,
                        &format!("{prov_prefix}.VerifiedSourceDocument"),
                    )?;
                }
            }
            other => {
                return Err(verify_schema_err(
                    format!(
                        "Invalid '{prov_prefix}' value (got {})",
                        json_type_label(other)
                    ),
                    json!({ "field": prov_prefix }),
                ));
            }
        }
    }
    Ok(())
}

fn validate_strict_boundary_ref(v: &Value, prefix: &str) -> Result<(), (String, Value)> {
    let Some(obj) = v.as_object() else {
        return Err(verify_schema_err(
            format!(
                "Field '{prefix}' must be a JSON object (got {})",
                json_type_label(v)
            ),
            json!({ "field": prefix, "expected_type": "object" }),
        ));
    };
    const ALLOWED: &[&str] = &[
        "topology_key",
        "face_signature",
        "expected_surface",
        "resolution_policy",
        "label",
    ];
    validate_allowed_keys(obj, ALLOWED, prefix)?;
    if let Some(tk) = obj.get("topology_key").filter(|x| !x.is_null()) {
        let tk_prefix = format!("{prefix}.topology_key");
        let Some(tobj) = tk.as_object() else {
            return Err(verify_schema_err(
                format!("Field '{tk_prefix}' must be a JSON object"),
                json!({ "field": tk_prefix }),
            ));
        };
        validate_allowed_keys(
            tobj,
            &["feature_id", "role", "local_index", "split_index"],
            &tk_prefix,
        )?;
    }
    if let Some(fs) = obj.get("face_signature").filter(|x| !x.is_null()) {
        let fs_prefix = format!("{prefix}.face_signature");
        let Some(fobj) = fs.as_object() else {
            return Err(verify_schema_err(
                format!("Field '{fs_prefix}' must be a JSON object"),
                json!({ "field": fs_prefix }),
            ));
        };
        const FS_ALLOWED: &[&str] = &[
            "centroid",
            "normal",
            "is_planar",
            "is_cylindrical",
            "radius_mm",
            "surface_type",
            "bbox_min",
            "bbox_max",
            "area_mm2",
            "is_internal",
            "adjacency_hash",
            "centroid_world_f64",
            "bbox_min_world_f64",
            "bbox_max_world_f64",
        ];
        validate_allowed_keys(fobj, FS_ALLOWED, &fs_prefix)?;
    }
    Ok(())
}

fn validate_strict_fem_config_json(v: &Value, prefix: &str) -> Result<(), (String, Value)> {
    let Some(obj) = v.as_object() else {
        return Err(verify_schema_err(
            format!(
                "Field '{prefix}' must be a JSON object (got {})",
                json_type_label(v)
            ),
            json!({ "field": prefix, "expected_type": "object", "actual_type": json_type_label(v) }),
        ));
    };
    const ALLOWED: &[&str] = &[
        "grid_resolution",
        "fixed_side",
        "load_side",
        "fixed_face_ids",
        "load_face_ids",
        "fixed_refs",
        "load_refs",
        "force_n",
        "material",
        "mesher",
    ];
    validate_allowed_keys(obj, ALLOWED, prefix)?;
    if let Some(gr) = obj.get("grid_resolution") {
        let _ = strict_usize(gr, &format!("{prefix}.grid_resolution"), 1)?;
    }
    if let Some(fn_v) = obj.get("force_n") {
        let _ = strict_vec3_f64(fn_v, &format!("{prefix}.force_n"), false)?;
    }
    for ref_key in ["fixed_refs", "load_refs"] {
        if let Some(arr_v) = obj.get(ref_key) {
            let Some(arr) = arr_v.as_array() else {
                return Err(verify_schema_err(
                    format!("Field '{prefix}.{ref_key}' must be an array"),
                    json!({ "field": format!("{prefix}.{ref_key}") }),
                ));
            };
            for (idx, elem) in arr.iter().enumerate() {
                validate_strict_boundary_ref(elem, &format!("{prefix}.{ref_key}[{idx}]"))?;
            }
        }
    }
    Ok(())
}

fn validate_strict_coupled_scenario(
    v: &Value,
) -> Result<hainbuch_core::engineering::EngineeringScenario, (String, Value)> {
    let Some(obj) = v.as_object() else {
        return Err(verify_schema_err(
            format!(
                "Field 'coupled_scenario' must be a JSON object (got {})",
                json_type_label(v)
            ),
            json!({ "field": "coupled_scenario", "expected_type": "object", "actual_type": json_type_label(v) }),
        ));
    };
    const ALLOWED: &[&str] = &[
        "operating_rpm",
        "manufacturer_max_rpm",
        "manufacturer_spec",
        "delta_temp_k",
        "axial_draw_force",
        "cone_half_angle_deg",
        "cutting_torque",
        "axial_cutting_force",
        "workpiece_od",
        "workpiece_id",
        "workpiece_material",
        "workpiece_friction_mu",
        "friction_uncertainty_pct",
        "min_wall",
        "target_max_tir_um",
        "overhang",
        "bearing_stiffness_n_mm",
        "spin_axis",
        "structural_fem_load_case",
    ];
    validate_allowed_keys(obj, ALLOWED, "coupled_scenario")?;

    for key in [
        "operating_rpm",
        "axial_draw_force",
        "cutting_torque",
        "axial_cutting_force",
        "workpiece_id",
        "workpiece_friction_mu",
        "friction_uncertainty_pct",
        "overhang",
    ] {
        if let Some(val) = obj.get(key) {
            let _ = strict_f64_non_negative(val, &format!("coupled_scenario.{key}"))?;
        }
    }
    for key in [
        "cone_half_angle_deg",
        "workpiece_od",
        "min_wall",
        "target_max_tir_um",
        "bearing_stiffness_n_mm",
    ] {
        if let Some(val) = obj.get(key) {
            let _ = strict_f64_positive(val, &format!("coupled_scenario.{key}"))?;
        }
    }
    if let Some(val) = obj.get("delta_temp_k") {
        let _ = strict_f64_finite(val, "coupled_scenario.delta_temp_k")?;
    }
    if let Some(val) = obj.get("manufacturer_max_rpm").filter(|x| !x.is_null()) {
        let _ = strict_f64_positive(val, "coupled_scenario.manufacturer_max_rpm")?;
    }
    if let Some(ms) = obj.get("manufacturer_spec").filter(|x| !x.is_null()) {
        validate_strict_manufacturer_spec(ms, "coupled_scenario.manufacturer_spec")?;
    }
    if let Some(fc) = obj.get("structural_fem_load_case").filter(|x| !x.is_null()) {
        validate_strict_fem_config_json(fc, "coupled_scenario.structural_fem_load_case")?;
    }

    serde_json::from_value::<hainbuch_core::engineering::EngineeringScenario>(v.clone()).map_err(
        |e| {
            verify_schema_err(
                format!("Invalid 'coupled_scenario': {e}"),
                json!({ "field": "coupled_scenario" }),
            )
        },
    )
}

const VERIFY_CONTROL_KEYS: &[&str] = &[
    "build_evidence_graph",
    "evidence_graph",
    "validation_policy",
    "require_verified_fem",
    "coupled_scenario",
    "physical_validations",
    "hmac_key_id",
    "hmac_secret_env",
    "deflection_mm",
    "pmi_verification_scope",
];

fn canonical_verify_criterion_key(raw: &str) -> Option<&'static str> {
    match raw {
        "target_volume_mm3" => Some("target_volume_mm3"),
        "volume_tolerance_pct" => Some("volume_tolerance_pct"),
        "min_volume_mm3" => Some("min_volume_mm3"),
        "max_volume_mm3" => Some("max_volume_mm3"),
        "min_mass_kg" => Some("min_mass_kg"),
        "max_mass_kg" => Some("max_mass_kg"),
        "expected_bbox_size_mm" => Some("expected_bbox_size_mm"),
        "bbox_tolerance_mm" => Some("bbox_tolerance_mm"),
        "min_faces" => Some("min_faces"),
        "max_faces" => Some("max_faces"),
        "require_valid_brep" => Some("require_valid_brep"),
        "require_zero_rebuild_errors" => Some("require_zero_rebuild_errors"),
        "require_zero_slivers" => Some("require_zero_slivers"),
        "min_wall_thickness_mm" | "min_wall_mm" => Some("min_wall_thickness_mm"),
        "verify_step_roundtrip" | "check_step_roundtrip" => Some("verify_step_roundtrip"),
        "step_volume_tolerance_pct" => Some("step_volume_tolerance_pct"),
        "iso286_fit" => Some("iso286_fit"),
        "fem_static" => Some("fem_static"),
        "fem_thermal" => Some("fem_thermal"),
        "fem_buckling" => Some("fem_buckling"),
        "require_watertight_mesh" | "check_watertight_mesh" => Some("require_watertight_mesh"),
        "max_mesh_volume_error_pct" => Some("max_mesh_volume_error_pct"),
        "balancing_rpm" => Some("balancing_rpm"),
        "target_balancing_grade" | "balancing_grade" => Some("target_balancing_grade"),
        "verify_pmi_gdt" => Some("verify_pmi_gdt"),
        "require_pmi_gdt_present" => Some("require_pmi_gdt_present"),
        "require_authoritative_gdt_bindings" => Some("require_authoritative_gdt_bindings"),
        _ => None,
    }
}

fn apply_verify_criterion_entry(
    spec: &mut hainbuch_core::verify::EngineeringSpec,
    canonical: &'static str,
    full_path: &str,
    val: &Value,
) -> Result<(), (String, Value)> {
    match canonical {
        "target_volume_mm3" => {
            spec.target_volume_mm3 = Some(strict_f64_positive(val, full_path)?);
        }
        "volume_tolerance_pct" => {
            spec.volume_tolerance_pct = strict_f64_non_negative(val, full_path)?;
        }
        "min_volume_mm3" => {
            spec.min_volume_mm3 = Some(strict_f64_non_negative(val, full_path)?);
        }
        "max_volume_mm3" => {
            spec.max_volume_mm3 = Some(strict_f64_positive(val, full_path)?);
        }
        "min_mass_kg" => {
            spec.min_mass_kg = Some(strict_f64_non_negative(val, full_path)?);
        }
        "max_mass_kg" => {
            spec.max_mass_kg = Some(strict_f64_positive(val, full_path)?);
        }
        "expected_bbox_size_mm" => {
            spec.expected_bbox_size_mm = Some(strict_vec3_f64(val, full_path, true)?);
        }
        "bbox_tolerance_mm" => {
            spec.bbox_tolerance_mm = strict_f64_non_negative(val, full_path)?;
        }
        "min_faces" => {
            spec.min_faces = Some(strict_usize(val, full_path, 0)?);
        }
        "max_faces" => {
            spec.max_faces = Some(strict_usize(val, full_path, 0)?);
        }
        "require_valid_brep" => {
            spec.require_valid_brep = strict_bool(val, full_path)?;
        }
        "require_zero_rebuild_errors" => {
            spec.require_zero_rebuild_errors = strict_bool(val, full_path)?;
        }
        "require_zero_slivers" => {
            spec.require_zero_slivers = strict_bool(val, full_path)?;
        }
        "min_wall_thickness_mm" => {
            spec.min_wall_thickness_mm = strict_f64_positive(val, full_path)?;
        }
        "verify_step_roundtrip" => {
            spec.verify_step_roundtrip = strict_bool(val, full_path)?;
        }
        "step_volume_tolerance_pct" => {
            spec.step_volume_tolerance_pct = strict_f64_non_negative(val, full_path)?;
        }
        "iso286_fit" => {
            spec.iso286_fit = Some(validate_strict_iso286_fit(val, full_path)?);
        }
        "fem_static" => {
            spec.fem_static = Some(validate_strict_fem_static(val, full_path)?);
        }
        "fem_thermal" => {
            spec.fem_thermal = Some(validate_strict_fem_thermal(val, full_path)?);
        }
        "fem_buckling" => {
            spec.fem_buckling = Some(validate_strict_fem_buckling(val, full_path)?);
        }
        "require_watertight_mesh" => {
            spec.require_watertight_mesh = strict_bool(val, full_path)?;
        }
        "max_mesh_volume_error_pct" => {
            spec.max_mesh_volume_error_pct = strict_f64_non_negative(val, full_path)?;
        }
        "balancing_rpm" => {
            spec.balancing_rpm = Some(strict_f64_non_negative(val, full_path)?);
        }
        "target_balancing_grade" => {
            let grade_str = strict_non_empty_string(val, full_path)?;
            let parsed = parse_iso1940_grade(&grade_str).ok_or_else(|| {
                verify_schema_err(
                    format!(
                        "Unknown {full_path} '{grade_str}' (valid: G0_4/G0.4, G1_0/G1.0, G2_5/G2.5, G6_3/G6.3, G16, G40)"
                    ),
                    json!({ "field": full_path, "value": grade_str }),
                )
            })?;
            spec.target_balancing_grade = Some(parsed);
        }
        "verify_pmi_gdt" => {
            spec.verify_pmi_gdt = strict_bool(val, full_path)?;
        }
        "require_pmi_gdt_present" => {
            spec.require_pmi_gdt_present = strict_bool(val, full_path)?;
        }
        "require_authoritative_gdt_bindings" => {
            spec.require_authoritative_gdt_bindings = strict_bool(val, full_path)?;
        }
        other => {
            return Err(verify_schema_err(
                format!("Unknown criterion '{other}' at '{full_path}'"),
                json!({ "unknown_key": full_path }),
            ));
        }
    }
    Ok(())
}

fn parse_strict_verify_engineering_args(args: &Value) -> Result<StrictVerifyArgs, (String, Value)> {
    let Some(root) = args.as_object() else {
        return Err(verify_schema_err(
            format!(
                "cad_verify_engineering arguments must be a JSON object (got {})",
                json_type_label(args)
            ),
            json!({ "expected_type": "object", "actual_type": json_type_label(args) }),
        ));
    };

    if root.contains_key("spec") && root.contains_key("criteria") {
        return Err(verify_schema_err(
            "Duplicate verification criteria container: cannot specify both 'spec' and 'criteria'",
            json!({ "duplicate_keys": ["spec", "criteria"] }),
        ));
    }
    if root.contains_key("build_evidence_graph") && root.contains_key("evidence_graph") {
        return Err(verify_schema_err(
            "Duplicate control parameter: cannot specify both 'build_evidence_graph' and 'evidence_graph'",
            json!({ "duplicate_keys": ["build_evidence_graph", "evidence_graph"] }),
        ));
    }

    let mut spec = hainbuch_core::verify::EngineeringSpec::default();
    let mut seen_criteria: std::collections::HashMap<&'static str, String> =
        std::collections::HashMap::new();

    // 1. Validate every top-level key strictly (reject ALL unknown keys fail-closed!)
    for (k, v) in root {
        if k == "spec" || k == "criteria" {
            let Some(nested_obj) = v.as_object() else {
                return Err(verify_schema_err(
                    format!(
                        "Field '{k}' must be a JSON object (got {})",
                        json_type_label(v)
                    ),
                    json!({ "field": k, "expected_type": "object", "actual_type": json_type_label(v) }),
                ));
            };
            for (nk, nv) in nested_obj {
                let full_path = format!("{k}.{nk}");
                if VERIFY_CONTROL_KEYS.contains(&nk.as_str()) || nk == "spec" || nk == "criteria" {
                    return Err(verify_schema_err(
                        format!(
                            "Control parameter '{full_path}' is not permitted inside '{k}'; pass '{nk}' at top-level"
                        ),
                        json!({ "unknown_key": full_path, "scope": k }),
                    ));
                }
                let Some(canonical) = canonical_verify_criterion_key(nk) else {
                    return Err(verify_schema_err(
                        format!("Unknown verification criterion '{full_path}' in cad_verify_engineering"),
                        json!({ "unknown_key": full_path, "scope": k }),
                    ));
                };
                if let Some(prev) = seen_criteria.insert(canonical, full_path.clone()) {
                    return Err(verify_schema_err(
                        format!(
                            "Duplicate verification criterion '{canonical}': specified as both '{prev}' and '{full_path}'"
                        ),
                        json!({
                            "duplicate_criterion": canonical,
                            "first": prev,
                            "second": full_path,
                        }),
                    ));
                }
                apply_verify_criterion_entry(&mut spec, canonical, &full_path, nv)?;
            }
            continue;
        }
        if VERIFY_CONTROL_KEYS.contains(&k.as_str()) {
            continue;
        }
        let Some(canonical) = canonical_verify_criterion_key(k) else {
            return Err(verify_schema_err(
                format!("Unknown parameter '{k}' in cad_verify_engineering"),
                json!({ "unknown_key": k, "scope": "top_level" }),
            ));
        };
        if let Some(prev) = seen_criteria.insert(canonical, k.clone()) {
            return Err(verify_schema_err(
                format!(
                    "Duplicate verification criterion '{canonical}': specified as both '{prev}' and '{k}'"
                ),
                json!({
                    "duplicate_criterion": canonical,
                    "first": prev,
                    "second": k,
                }),
            ));
        }
        apply_verify_criterion_entry(&mut spec, canonical, k, v)?;
    }

    // 2. Cross-field criteria range invariants
    if let (Some(min_v), Some(max_v)) = (spec.min_volume_mm3, spec.max_volume_mm3) {
        if min_v > max_v {
            return Err(verify_schema_err(
                format!(
                    "Invalid volume bounds: min_volume_mm3 ({min_v}) > max_volume_mm3 ({max_v})"
                ),
                json!({ "min_volume_mm3": min_v, "max_volume_mm3": max_v }),
            ));
        }
    }
    if let (Some(min_m), Some(max_m)) = (spec.min_mass_kg, spec.max_mass_kg) {
        if min_m > max_m {
            return Err(verify_schema_err(
                format!("Invalid mass bounds: min_mass_kg ({min_m}) > max_mass_kg ({max_m})"),
                json!({ "min_mass_kg": min_m, "max_mass_kg": max_m }),
            ));
        }
    }
    if let (Some(min_f), Some(max_f)) = (spec.min_faces, spec.max_faces) {
        if min_f > max_f {
            return Err(verify_schema_err(
                format!("Invalid face count bounds: min_faces ({min_f}) > max_faces ({max_f})"),
                json!({ "min_faces": min_f, "max_faces": max_f }),
            ));
        }
    }
    if spec.require_pmi_gdt_present && !spec.verify_pmi_gdt {
        return Err(verify_schema_err(
            "Conflicting verification criteria: 'require_pmi_gdt_present' cannot be true when 'verify_pmi_gdt' is false",
            json!({ "require_pmi_gdt_present": true, "verify_pmi_gdt": false }),
        ));
    }
    if spec.require_authoritative_gdt_bindings && !spec.verify_pmi_gdt {
        return Err(verify_schema_err(
            "Conflicting verification criteria: 'require_authoritative_gdt_bindings' cannot be true when 'verify_pmi_gdt' is false",
            json!({ "require_authoritative_gdt_bindings": true, "verify_pmi_gdt": false }),
        ));
    }

    // 3. Control parameters (strictly separated from criteria)
    let build_evidence_graph = if let Some(v) = root.get("build_evidence_graph") {
        strict_bool(v, "build_evidence_graph")?
    } else if let Some(v) = root.get("evidence_graph") {
        strict_bool(v, "evidence_graph")?
    } else {
        false
    };

    let validation_policy_name = match root.get("validation_policy") {
        None | Some(Value::Null) => None,
        Some(v) => Some(strict_non_empty_string(v, "validation_policy")?.to_ascii_lowercase()),
    };
    let require_verified_fem = match root.get("require_verified_fem") {
        None | Some(Value::Null) => None,
        Some(v) => Some(strict_bool(v, "require_verified_fem")?),
    };

    let mut selected_policy = match validation_policy_name.as_deref() {
        None => None,
        Some("concept_design") => Some(hainbuch_core::evidence::ValidationPolicy::concept_design()),
        Some("industrial_release") => {
            Some(hainbuch_core::evidence::ValidationPolicy::industrial_release())
        }
        Some("safety_critical_production") => {
            Some(hainbuch_core::evidence::ValidationPolicy::safety_critical_production())
        }
        Some("accredited_production_release") => {
            Some(hainbuch_core::evidence::ValidationPolicy::accredited_production_release())
        }
        Some("accredited_lab_signed_release") => {
            Some(hainbuch_core::evidence::ValidationPolicy::accredited_lab_signed_release())
        }
        Some("digital_twin_release") => {
            Some(hainbuch_core::evidence::ValidationPolicy::digital_twin_release())
        }
        Some(other) => {
            return Err(verify_schema_err(
                format!(
                    "Unknown 'validation_policy': '{other}' (expected concept_design | industrial_release | safety_critical_production | accredited_production_release | accredited_lab_signed_release | digital_twin_release)"
                ),
                json!({ "field": "validation_policy", "value": other }),
            ));
        }
    };
    if let Some(req_fem) = require_verified_fem {
        if let Some(ref mut pol) = selected_policy {
            pol.require_verified_fem = req_fem;
        } else if req_fem {
            let mut pol = hainbuch_core::evidence::ValidationPolicy::concept_design();
            pol.require_verified_fem = true;
            selected_policy = Some(pol);
        }
    }

    let coupled_scenario = match root.get("coupled_scenario") {
        None | Some(Value::Null) => None,
        Some(sc_val) => Some(validate_strict_coupled_scenario(sc_val)?),
    };

    let physical_validations = match root.get("physical_validations") {
        None | Some(Value::Null) => Vec::new(),
        Some(pv_val) => validate_strict_physical_validations(pv_val)?,
    };

    let hmac_key_id = match root.get("hmac_key_id") {
        None | Some(Value::Null) => None,
        Some(v) => Some(strict_non_empty_string(v, "hmac_key_id")?),
    };
    let hmac_secret_env = match root.get("hmac_secret_env") {
        None | Some(Value::Null) => None,
        Some(v) => Some(strict_non_empty_string(v, "hmac_secret_env")?),
    };
    let deflection_mm = match root.get("deflection_mm") {
        None => None,
        Some(v) => {
            let d = strict_f64_positive(v, "deflection_mm")?;
            if d > 10.0 {
                return Err(verify_schema_err(
                    format!("Field 'deflection_mm' must be <= 10.0 mm (got {d})"),
                    json!({ "field": "deflection_mm", "value": d, "max": 10.0 }),
                ));
            }
            Some(d)
        }
    };

    let pmi_verification_scope = match root.get("pmi_verification_scope") {
        None | Some(Value::Null) => PmiVerificationScope::ModelAndDrawingAnnotations,
        Some(v) => {
            let scope_str =
                strict_non_empty_string(v, "pmi_verification_scope")?.to_ascii_lowercase();
            match scope_str.as_str() {
                "model_and_drawing_annotations" => PmiVerificationScope::ModelAndDrawingAnnotations,
                "model_pmi_only_concept" => PmiVerificationScope::ModelPmiOnlyConcept,
                other => {
                    return Err(verify_schema_err(
                        format!(
                            "Unknown 'pmi_verification_scope': '{other}' (expected model_and_drawing_annotations | model_pmi_only_concept)"
                        ),
                        json!({
                            "field": "pmi_verification_scope",
                            "value": other,
                            "valid": ["model_and_drawing_annotations", "model_pmi_only_concept"],
                        }),
                    ));
                }
            }
        }
    };

    let criteria_digest_payload = json!({
        "spec": &spec,
        "coupled_scenario": &coupled_scenario,
        "validation_policy": &validation_policy_name,
        "require_verified_fem": require_verified_fem,
        "deflection_mm": deflection_mm,
        "pmi_verification_scope": pmi_verification_scope,
    });
    let criteria_digest_sha256 =
        hainbuch_core::evidence::ContentHash::from_json(&criteria_digest_payload).0;

    Ok(StrictVerifyArgs {
        spec,
        criteria_digest_sha256,
        coupled_scenario,
        build_evidence_graph,
        validation_policy_name,
        selected_policy,
        physical_validations,
        hmac_key_id,
        hmac_secret_env,
        deflection_mm,
        pmi_verification_scope,
    })
}

fn first_embedded_part_in_assembly(asm: &AssemblyDocument) -> Option<&PartDocument> {
    for comp in &asm.components {
        if comp.suppressed {
            continue;
        }
        match &comp.source {
            ComponentSource::EmbeddedPart(part) => return Some(part),
            ComponentSource::SubAssembly(sub) => {
                if let Some(found) = first_embedded_part_in_assembly(sub) {
                    return Some(found);
                }
            }
            ComponentSource::StepFile { .. } => {}
        }
    }
    None
}

#[cfg(test)]
#[path = "session_tests.rs"]
mod tests;
