//! Cycle 19B4 Offline OpenFOAM CFD Integrity Laboratory.
//!
//! Proves all fail-closed physical, topological, geometry-binding, and execution invariants
//! completely offline (ZERO `std::env::set_var` / `remove_var`, using an explicit hermetic
//! `solver_bin_override` test-spy executable).

use hainbuch_core::job::JobContext;
use hainbuch_core::openfoam::{
    compute_kss_windage_analysis_strict, confirm_coolant_passages_for_part,
    discover_coolant_passage_candidates, evaluate_openfoam_for_part, export_openfoam_case,
    infer_openfoam_config_from_part, run_openfoam_case_with_solver_bin,
    run_openfoam_workflow_for_part, ConservationStatus, CoolantFluid, CoolantPassageProvenance,
    CoolantPassageRole, FlushingVerdict, OpenFoamCaseManifest, OpenFoamConfig,
    OpenFoamConvergenceStatus, OpenFoamModelValidityStatus, OpenFoamOverallVerdict,
    OpenFoamSolverOutcome, ANALYTICAL_SCREENING_SCOPE_LABEL, OPENFOAM_CASE_MANIFEST_FILENAME,
};
use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

static TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(label: &str) -> Self {
        let seq = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "hainbuch_c19b4_of_{label}_{}_{}",
            std::process::id(),
            seq
        ));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).expect("create temp test dir");
        Self { path }
    }

    fn path(&self) -> &Path {
        &self.path
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn make_solid_box_50x40x20() -> PartDocument {
    let mut doc = PartDocument::empty("SolidBox_50x40x20");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 50.0, 40.0, false);
    let sk_id = doc.push_feature(
        "BaseSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BaseBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn make_box_50x40x20_with_d5_through_bore() -> PartDocument {
    let mut doc = make_solid_box_50x40x20();
    doc.name = "Box_50x40x20_ThroughBore_D5".to_string();
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 2.5, false);
    let sk_id = doc.push_feature(
        "BoreSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "ThroughBore_D5",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_id,
            depth_mm: 20.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn write_executable_script(path: &Path, content: &str) {
    std::fs::write(path, content).expect("write spy script");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(0o755))
            .expect("chmod +x spy script");
    }
}

/// Builds a hermetic directory of mock OpenFOAM binaries (`blockMesh`, `surfaceFeatureExtract`,
/// `snappyHexMesh`, `checkMesh`, and `simpleFoam`) where EVERY invocation appends to `marker_file`.
/// Returns `(spy_bin_dir, spy_simple_foam_path, marker_file_path)`.
fn create_spy_solver_suite(root: &Path, emit_continuity: bool) -> (PathBuf, PathBuf, PathBuf) {
    let bin_dir = root.join("spy_bin");
    std::fs::create_dir_all(&bin_dir).expect("create spy_bin");
    let marker = root.join("spy_invocations.log");
    let marker_str = marker.to_string_lossy().replace('\'', "'\\''");

    for tool in [
        "blockMesh",
        "surfaceFeatureExtract",
        "snappyHexMesh",
        "checkMesh",
    ] {
        write_executable_script(
            &bin_dir.join(tool),
            &format!(
                "#!/usr/bin/env bash\necho \"{tool}\" >> '{marker_str}'\necho \"End\"\nexit 0\n"
            ),
        );
    }

    let continuity_line = if emit_continuity {
        "echo \"time step continuity errors : sum local = 1.2e-07, global = -2.0e-09, cumulative = 3.4e-05\""
    } else {
        "# continuity intentionally omitted"
    };

    let solver_path = bin_dir.join("simpleFoam");
    write_executable_script(
        &solver_path,
        &format!(
            "#!/usr/bin/env bash\n\
             echo \"simpleFoam\" >> '{marker_str}'\n\
             echo \"Time = 42\"\n\
             echo \"smoothSolver:  Solving for Ux, Initial residual = 2.0e-05, Final residual = 1.0e-06, No Iterations 2\"\n\
             echo \"smoothSolver:  Solving for Uy, Initial residual = 3.0e-05, Final residual = 1.0e-06, No Iterations 2\"\n\
             echo \"smoothSolver:  Solving for Uz, Initial residual = 1.5e-05, Final residual = 1.0e-06, No Iterations 2\"\n\
             echo \"GAMG:  Solving for p, Initial residual = 5.0e-05, Final residual = 2.0e-06, No Iterations 4\"\n\
             echo \"smoothSolver:  Solving for k, Initial residual = 4.0e-05, Final residual = 2.0e-06, No Iterations 2\"\n\
             echo \"smoothSolver:  Solving for omega, Initial residual = 6.0e-05, Final residual = 3.0e-06, No Iterations 2\"\n\
             {continuity_line}\n\
             echo \"SIMPLE solution converged in 42 iterations\"\n\
             echo \"End\"\n\
             exit 0\n"
        ),
    );

    (bin_dir, solver_path, marker)
}

fn dir_entry_names(dir: &Path) -> Vec<String> {
    let mut names: Vec<String> = std::fs::read_dir(dir)
        .expect("read_dir")
        .filter_map(|e| e.ok())
        .map(|e| e.file_name().to_string_lossy().to_string())
        .collect();
    names.sort();
    names
}

#[test]
fn solid_box_has_no_phantom_channels_and_zero_channels_never_passes() {
    let box_doc = make_solid_box_50x40x20();
    let build = box_doc.rebuild(0.2);
    assert!((build.mass_props.volume_mm3 - 40_000.0).abs() < 1e-2);

    let mut cfg = infer_openfoam_config_from_part(&box_doc, Some(&build));
    cfg.fluid = CoolantFluid::Emulsion5Pct;
    cfg.supply_pressure_bar = 40.0;

    // 1. NEVER invent phantom 6x Ø5 mm channels!
    assert_eq!(cfg.flush_bore_count, 0);
    assert!(cfg.discovered_candidates.is_empty());
    assert!(cfg.confirmed_passages.is_empty());
    assert_eq!(
        cfg.passage_provenance,
        CoolantPassageProvenance::NoneConfirmed
    );
    assert!(cfg.expected_geometry_brep_sha256.is_some());

    // 2. Fail closed with score 0 (NOT 100 and NOT 20!), NotVerified, export & launch blocked
    let quick = evaluate_openfoam_for_part(&box_doc, Some(&build), &cfg)
        .expect("evaluate solid box returns structured fail-closed report");
    assert_eq!(quick.jet_velocity_m_s, 0.0);
    assert_eq!(quick.total_flow_l_min, 0.0);
    assert_eq!(
        quick.chip_evacuation_score, 0.0,
        "0 passages must NEVER score 20 or 100"
    );
    assert_eq!(quick.flushing_verdict, FlushingVerdict::NotVerified);
    assert_eq!(quick.overall_verdict, OpenFoamOverallVerdict::NotVerified);
    assert!(!quick.estimation.is_3d_cfd_proof);
    assert!(!quick.estimation.grants_production_approval);
    assert!(!quick.estimation.estimate_valid);
    assert_eq!(quick.estimation.confirmed_passage_count, 0);
    assert!(!quick.case_suitability.case_export_allowed);
    assert!(!quick.case_suitability.solver_launch_allowed);
    assert!(quick
        .case_suitability
        .blocking_reasons
        .iter()
        .any(|r| r.contains("no_confirmed_coolant_passages")));

    // 3. Explicit 0 channels on standalone strict screening ALSO scores 0 (NOT 20!) and blocks export
    let zero_cfg = OpenFoamConfig {
        flush_bore_count: 0,
        supply_pressure_bar: 40.0,
        ..OpenFoamConfig::default()
    };
    let zero_res = compute_kss_windage_analysis_strict(&zero_cfg).expect("0 channels valid");
    assert_eq!(zero_res.total_flow_l_min, 0.0);
    assert_eq!(zero_res.chip_evacuation_score, 0.0);
    assert_eq!(zero_res.flushing_verdict, FlushingVerdict::NotVerified);
    assert_eq!(
        zero_res.overall_verdict,
        OpenFoamOverallVerdict::NotVerified
    );
    assert!(!zero_res.case_suitability.case_export_allowed);
    assert!(!zero_res.case_suitability.solver_launch_allowed);

    // 4. export_openfoam_case & workflow MUST write 0 files, leave sentinel untouched, 0 spy runs
    let tmp = TempDirGuard::new("solid_box");
    let (_, spy_solver, spy_marker) = create_spy_solver_suite(tmp.path(), true);

    let non_existent_target = tmp.path().join("must_not_be_created");
    assert!(export_openfoam_case(&box_doc, &cfg, &non_existent_target).is_err());
    assert!(
        !non_existent_target.exists(),
        "Invalid solid-box export must NOT create target directory"
    );

    // Pre-existing target directory with sentinel file must remain 100% untouched
    let existing_target = tmp.path().join("existing_dir");
    std::fs::create_dir_all(&existing_target).unwrap();
    let sentinel = existing_target.join("sentinel.txt");
    std::fs::write(&sentinel, "DO_NOT_TOUCH").unwrap();

    assert!(export_openfoam_case(&box_doc, &cfg, &existing_target).is_err());
    assert_eq!(std::fs::read_to_string(&sentinel).unwrap(), "DO_NOT_TOUCH");
    assert_eq!(dir_entry_names(&existing_target), vec!["sentinel.txt"]);

    // Default UnboundManualPreset on solid box MUST ALSO fail closed with 0 files!
    assert!(export_openfoam_case(&box_doc, &OpenFoamConfig::default(), &existing_target).is_err());
    assert_eq!(dir_entry_names(&existing_target), vec!["sentinel.txt"]);

    let wf = run_openfoam_workflow_for_part(
        &box_doc,
        &cfg,
        &existing_target,
        15,
        &JobContext::new(),
        Some(&spy_solver),
    );
    assert_eq!(
        wf.solver_outcome,
        OpenFoamSolverOutcome::BlockedBeforeExport
    );
    assert_eq!(wf.files_written_count, 0);
    assert!(wf.export_report.is_none());
    assert!(wf.solve_result.is_none());
    assert_eq!(dir_entry_names(&existing_target), vec!["sentinel.txt"]);
    assert!(
        !spy_marker.exists(),
        "Spy solver MUST be invoked 0 times on invalid solid-box case"
    );
}

#[test]
fn dn110_bolt_holes_are_excluded_never_promoted_to_kss_passages() {
    let dn110 = PartDocument::sample_hainbuch_flange();
    let build = dn110.rebuild(0.25);

    let (candidates, live_sha) = discover_coolant_passage_candidates(&dn110, Some(&build));
    assert!(live_sha.is_some());
    assert_eq!(
        candidates.len(),
        6,
        "DN110 must discover all 6 Ø10.5 mm bolt-circle holes as candidates, got: {candidates:?}"
    );
    for cand in &candidates {
        assert_eq!(
            cand.role,
            CoolantPassageRole::BoltOrFastenerHoleExcluded,
            "DN110 M10 bolt hole must be BoltOrFastenerHoleExcluded, got: {cand:?}"
        );
        assert!((cand.diameter_mm - 10.5).abs() < 0.2);
        assert!(cand.feature_id.is_some());
        assert!(cand.tnp_face_key.is_some());
        assert!(cand
            .feature_name
            .as_deref()
            .unwrap_or("")
            .contains("Lochkreis1"));
    }

    let cfg = infer_openfoam_config_from_part(&dn110, Some(&build));
    assert_eq!(cfg.flush_bore_count, 0);
    assert!(cfg.confirmed_passages.is_empty());
    assert_eq!(cfg.discovered_candidates.len(), 6);
    assert_eq!(
        cfg.passage_provenance,
        CoolantPassageProvenance::NoneConfirmed
    );

    let quick =
        evaluate_openfoam_for_part(&dn110, Some(&build), &cfg).expect("evaluate DN110 fail-closed");
    assert_eq!(quick.jet_velocity_m_s, 0.0);
    assert_eq!(quick.total_flow_l_min, 0.0);
    assert_eq!(quick.chip_evacuation_score, 0.0);
    assert_eq!(quick.flushing_verdict, FlushingVerdict::NotVerified);
    assert_eq!(quick.overall_verdict, OpenFoamOverallVerdict::NotVerified);
    assert!(!quick.case_suitability.case_export_allowed);
    assert!(!quick.case_suitability.solver_launch_allowed);
    assert!(quick
        .case_suitability
        .blocking_reasons
        .iter()
        .any(|r| r.contains("no_confirmed_coolant_passages")));

    let tmp = TempDirGuard::new("dn110_bolts");
    let (_, spy_solver, spy_marker) = create_spy_solver_suite(tmp.path(), true);
    let case_dir = tmp.path().join("dn110_case");

    let wf = run_openfoam_workflow_for_part(
        &dn110,
        &cfg,
        &case_dir,
        15,
        &JobContext::new(),
        Some(&spy_solver),
    );
    assert_eq!(
        wf.solver_outcome,
        OpenFoamSolverOutcome::BlockedBeforeExport
    );
    assert_eq!(wf.files_written_count, 0);
    assert!(!case_dir.exists());
    assert!(!spy_marker.exists());
}

#[test]
fn air_40_bar_fails_closed_as_compressible_regime_zero_files_zero_solver_runs() {
    // Use the positive-control part WITH a real confirmed Ø5x20 through-bore so ONLY the
    // compressible physical regime gate (Air @ 40 bar -> Ma ~ 6.0 >> 0.30) triggers!
    let doc = make_box_50x40x20_with_d5_through_bore();
    let build = doc.rebuild(0.2);
    let mut cfg = infer_openfoam_config_from_part(&doc, Some(&build));
    assert_eq!(cfg.discovered_candidates.len(), 1);
    let bore_fid = cfg.discovered_candidates[0].face_id;
    confirm_coolant_passages_for_part(&doc, Some(&build), &mut cfg, &[bore_fid], Some("qa"))
        .expect("confirm Ø5 through-bore");

    cfg.fluid = CoolantFluid::CompressedAir;
    cfg.supply_pressure_bar = 40.0;

    let quick =
        evaluate_openfoam_for_part(&doc, Some(&build), &cfg).expect("evaluate Air 40 bar report");
    assert_eq!(
        quick.model_validity.status,
        OpenFoamModelValidityStatus::IncompressibleModelInvalidCompressibleRegime
    );
    assert!(!quick.model_validity.incompressible_model_valid);
    assert!(quick.model_validity.is_compressible_gas);
    assert!((quick.model_validity.speed_of_sound_m_s - 343.0).abs() < 1e-6);
    assert!(
        quick.model_validity.mach_number > 5.5,
        "Air @ 40 bar must report supersonic incompressible screening Ma (~6.0), got {:.3}",
        quick.model_validity.mach_number
    );
    assert!(quick.model_validity.pressure_ratio > 40.0);
    assert!(!quick.input_warnings.is_empty());
    assert_eq!(quick.jet_velocity_m_s, 0.0);
    assert_eq!(quick.total_flow_l_min, 0.0);
    assert_eq!(
        quick.chip_evacuation_score, 0.0,
        "Air 40 bar invalid compressible regime must NEVER score 80"
    );
    assert!(!quick.conservation_passed);
    assert_eq!(quick.flushing_verdict, FlushingVerdict::Fail);
    assert_eq!(quick.overall_verdict, OpenFoamOverallVerdict::Fail);
    assert!(!quick.case_suitability.case_export_allowed);
    assert!(!quick.case_suitability.solver_launch_allowed);
    assert!(quick
        .case_suitability
        .blocking_reasons
        .iter()
        .any(|r| r.contains("incompressible_model_invalid_compressible_regime")));

    let tmp = TempDirGuard::new("air_40bar");
    let (_, spy_solver, spy_marker) = create_spy_solver_suite(tmp.path(), true);
    let case_dir = tmp.path().join("air_40bar_case");
    std::fs::create_dir_all(&case_dir).unwrap();
    let sentinel = case_dir.join("keep_me.sentinel");
    std::fs::write(&sentinel, "INTACT").unwrap();

    // 1. export_openfoam_case MUST fail BEFORE writing 0/U or Allrun!
    let exp_err = export_openfoam_case(&doc, &cfg, &case_dir).unwrap_err();
    assert!(exp_err
        .to_string()
        .contains("incompressible_model_invalid_compressible_regime"));
    assert!(!case_dir.join("0/U").exists());
    assert!(!case_dir.join("Allrun").exists());
    assert_eq!(dir_entry_names(&case_dir), vec!["keep_me.sentinel"]);
    assert_eq!(std::fs::read_to_string(&sentinel).unwrap(), "INTACT");

    // 2. Workflow with NO solver installed MUST fail closed as BlockedBeforeExport (NOT write files!)
    let missing_bin = tmp.path().join("no_such_solver");
    let wf_no_solver = run_openfoam_workflow_for_part(
        &doc,
        &cfg,
        &case_dir,
        15,
        &JobContext::new(),
        Some(&missing_bin),
    );
    assert_eq!(
        wf_no_solver.solver_outcome,
        OpenFoamSolverOutcome::BlockedBeforeExport
    );
    assert_eq!(wf_no_solver.overall_verdict, OpenFoamOverallVerdict::Fail);
    assert_eq!(wf_no_solver.files_written_count, 0);
    assert_eq!(dir_entry_names(&case_dir), vec!["keep_me.sentinel"]);

    // 3. Workflow with executable spy solver MUST ALSO fail closed with 0 files & 0 invocations!
    let wf_spy = run_openfoam_workflow_for_part(
        &doc,
        &cfg,
        &case_dir,
        15,
        &JobContext::new(),
        Some(&spy_solver),
    );
    assert_eq!(
        wf_spy.solver_outcome,
        OpenFoamSolverOutcome::BlockedBeforeExport
    );
    assert_eq!(wf_spy.files_written_count, 0);
    assert_eq!(dir_entry_names(&case_dir), vec!["keep_me.sentinel"]);
    assert!(
        !spy_marker.exists(),
        "Spy solver MUST NOT be executed on compressible Air 40 bar case"
    );

    // 4. Principled threshold check: very low-pressure air curtain (0.03 bar -> PR=1.03 <= 1.07, Ma<0.30) IS valid
    let mut low_air = cfg.clone();
    low_air.supply_pressure_bar = 0.03;
    let low_air_q = evaluate_openfoam_for_part(&doc, Some(&build), &low_air).expect("low-Mach air");
    assert_eq!(
        low_air_q.model_validity.status,
        OpenFoamModelValidityStatus::IncompressibleValid
    );
    assert!(low_air_q.model_validity.mach_number < 0.30);
    assert!(low_air_q.model_validity.pressure_ratio <= 1.07);
    assert!(low_air_q.case_suitability.case_export_allowed);
}

#[test]
fn stale_geometry_binding_fails_closed_before_export_and_solver() {
    let doc_v1 = make_box_50x40x20_with_d5_through_bore();
    let build_v1 = doc_v1.rebuild(0.2);
    let mut cfg = infer_openfoam_config_from_part(&doc_v1, Some(&build_v1));
    let bore_fid = cfg.discovered_candidates[0].face_id;
    confirm_coolant_passages_for_part(&doc_v1, Some(&build_v1), &mut cfg, &[bore_fid], Some("qa"))
        .expect("confirm live bore on v1");
    cfg.fluid = CoolantFluid::Emulsion5Pct;
    cfg.supply_pressure_bar = 2.0;

    let tmp = TempDirGuard::new("stale_geom");
    let (_, spy_solver, spy_marker) = create_spy_solver_suite(tmp.path(), true);

    // Mutation A: resize box depth 20 -> 28 mm (changes canonical B-Rep SHA-256 & bore length)
    let mut doc_resized = doc_v1.clone();
    for feat in &mut doc_resized.features {
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut feat.kind {
            *depth_mm = 28.0;
        }
    }
    let dir_a = tmp.path().join("stale_resized");
    let wf_a = run_openfoam_workflow_for_part(
        &doc_resized,
        &cfg,
        &dir_a,
        15,
        &JobContext::new(),
        Some(&spy_solver),
    );
    assert_eq!(
        wf_a.solver_outcome,
        OpenFoamSolverOutcome::BlockedBeforeExport
    );
    assert_eq!(wf_a.overall_verdict, OpenFoamOverallVerdict::Fail);
    assert_eq!(
        wf_a.case_suitability.passage_provenance,
        CoolantPassageProvenance::StaleGeometryBinding
    );
    assert!(!wf_a.case_suitability.geometry_binding_verified);
    assert!(wf_a
        .case_suitability
        .blocking_reasons
        .iter()
        .any(|r| r.contains("stale_geometry_brep_sha256_mismatch")));
    assert!(!dir_a.exists());
    assert!(!spy_marker.exists());

    // Mutation B: suppress/remove the through-bore feature
    let mut doc_no_bore = doc_v1.clone();
    for feat in &mut doc_no_bore.features {
        if matches!(feat.kind, FeatureKind::ExtrudeCut { .. }) {
            feat.suppressed = true;
        }
    }
    let dir_b = tmp.path().join("stale_deleted_bore");
    assert!(export_openfoam_case(&doc_no_bore, &cfg, &dir_b).is_err());
    assert!(!dir_b.exists());

    // Mutation C: spoof bore diameter in config without re-confirming live geometry
    let mut spoofed_cfg = cfg.clone();
    spoofed_cfg.flush_bore_dia_mm = 10.0;
    let dir_c = tmp.path().join("spoofed_dia");
    let wf_c = run_openfoam_workflow_for_part(
        &doc_v1,
        &spoofed_cfg,
        &dir_c,
        15,
        &JobContext::new(),
        Some(&spy_solver),
    );
    assert_eq!(
        wf_c.solver_outcome,
        OpenFoamSolverOutcome::BlockedBeforeExport
    );
    assert_eq!(wf_c.overall_verdict, OpenFoamOverallVerdict::Fail);
    assert!(wf_c
        .case_suitability
        .blocking_reasons
        .iter()
        .any(|r| r.contains("confirmed_passage_diameter_drift")));
    assert!(!dir_c.exists());
    assert!(!spy_marker.exists());
}

#[test]
fn positive_control_confirmed_bore_emulsion_2bar_exports_and_distinguishes_all_4_layers() {
    let doc = make_box_50x40x20_with_d5_through_bore();
    let build = doc.rebuild(0.2);

    // 1. Before user confirmation: bore is discovered as CandidateThroughHoleUnconfirmed & blocked!
    let mut cfg = infer_openfoam_config_from_part(&doc, Some(&build));
    cfg.fluid = CoolantFluid::Emulsion5Pct;
    cfg.supply_pressure_bar = 2.0;
    assert_eq!(cfg.discovered_candidates.len(), 1);
    let cand = &cfg.discovered_candidates[0];
    assert_eq!(
        cand.role,
        CoolantPassageRole::CandidateThroughHoleUnconfirmed
    );
    assert!(cand.is_through_bore);
    assert!((cand.diameter_mm - 5.0).abs() < 0.05);
    assert!((cand.length_mm - 20.0).abs() < 0.05);
    assert_eq!(cfg.flush_bore_count, 0);

    let tmp = TempDirGuard::new("pos_ctrl");
    let unconfirmed_dir = tmp.path().join("unconfirmed_blocked");
    assert!(export_openfoam_case(&doc, &cfg, &unconfirmed_dir).is_err());
    assert!(!unconfirmed_dir.exists());

    // 2. Explicit user confirmation bound to live face + TNP + canonical B-Rep SHA-256
    let bore_fid = cand.face_id;
    let confirmed = confirm_coolant_passages_for_part(
        &doc,
        Some(&build),
        &mut cfg,
        &[bore_fid],
        Some("engineer@hainbuch"),
    )
    .expect("confirm live Ø5x20 through-bore");
    assert_eq!(confirmed.len(), 1);
    assert_eq!(
        confirmed[0].role,
        CoolantPassageRole::UserConfirmedGeometryBound
    );
    assert_eq!(
        cfg.passage_provenance,
        CoolantPassageProvenance::UserConfirmedGeometryBound
    );
    assert_eq!(cfg.flush_bore_count, 1);

    // 3. Evaluate all 4 layers (pure 1D screening estimate, Ma ~ 0.011 < 0.30 -> IncompressibleValid)
    let quick =
        evaluate_openfoam_for_part(&doc, Some(&build), &cfg).expect("evaluate positive control");
    assert_eq!(
        quick.estimation.scope_label,
        ANALYTICAL_SCREENING_SCOPE_LABEL
    );
    assert!(!quick.estimation.is_3d_cfd_proof);
    assert!(!quick.estimation.grants_production_approval);
    assert!(quick.estimation.estimate_valid);
    assert_eq!(quick.estimation.confirmed_passage_count, 1);
    assert!(
        (quick.jet_velocity_m_s - 15.9160).abs() < 0.08,
        "Expected ~15.9160 m/s for Ø5x20 @ 2 bar emulsion, got {:.4}",
        quick.jet_velocity_m_s
    );
    assert!(
        (quick.total_flow_l_min - 18.7506).abs() < 0.10,
        "Expected ~18.7506 L/min for Ø5x20 @ 2 bar emulsion, got {:.4}",
        quick.total_flow_l_min
    );
    assert!(quick.conservation_passed && quick.energy_balance_error_rel < 1e-6);

    assert_eq!(
        quick.model_validity.status,
        OpenFoamModelValidityStatus::IncompressibleValid
    );
    assert!(quick.model_validity.incompressible_model_valid);
    assert!((quick.model_validity.speed_of_sound_m_s - 1480.0).abs() < 1e-6);
    assert!(
        quick.model_validity.mach_number > 0.005 && quick.model_validity.mach_number < 0.02,
        "Expected Ma ~ 0.011, got {:.5}",
        quick.model_validity.mach_number
    );

    assert!(quick.case_suitability.case_export_allowed);
    assert!(quick.case_suitability.solver_launch_allowed);
    assert!(quick.case_suitability.geometry_binding_verified);
    assert!(quick.case_suitability.blocking_reasons.is_empty());
    assert_eq!(quick.solver_outcome, OpenFoamSolverOutcome::NotRun);
    assert_eq!(
        quick.overall_verdict,
        OpenFoamOverallVerdict::NotVerified,
        "1D screening estimate alone MUST NEVER return OverallVerdict::Pass"
    );

    // 4. Offline case export succeeds cleanly, writes valid 0/U & Allrun & manifest, stays NotVerified!
    let export_dir = tmp.path().join("pos_export");
    let exp = export_openfoam_case(&doc, &cfg, &export_dir).expect("export positive control");
    assert_eq!(exp.overall_verdict, OpenFoamOverallVerdict::NotVerified);
    assert_eq!(exp.solver_outcome, OpenFoamSolverOutcome::NotRun);
    assert!(exp.case_suitability.case_export_allowed);
    assert!(exp.case_manifest_path.is_some());
    assert!(export_dir.join("0/U").is_file());
    assert!(export_dir.join("Allrun").is_file());
    assert!(export_dir.join(OPENFOAM_CASE_MANIFEST_FILENAME).is_file());
    let u_txt = std::fs::read_to_string(export_dir.join("0/U")).unwrap();
    assert!(
        u_txt.contains("fixedValue") && u_txt.contains("15.9"),
        "0/U must reflect ~15.916 m/s screening inlet velocity: {u_txt}"
    );

    // 5. Valid case when solver binary is missing -> reports SolverNotInstalled & NotVerified honestly
    let missing_bin = tmp.path().join("missing_simpleFoam");
    let missing_case_dir = tmp.path().join("pos_missing_solver");
    let wf_missing = run_openfoam_workflow_for_part(
        &doc,
        &cfg,
        &missing_case_dir,
        15,
        &JobContext::new(),
        Some(&missing_bin),
    );
    assert_eq!(
        wf_missing.solver_outcome,
        OpenFoamSolverOutcome::SolverNotInstalled
    );
    assert_eq!(
        wf_missing.overall_verdict,
        OpenFoamOverallVerdict::NotVerified
    );
    assert!(wf_missing.export_report.is_some());
    assert!(wf_missing.solve_result.is_none());

    // 6. Valid case WITH hermetic converged spy solver -> spy IS invoked & verdict upgrades to Pass!
    let (_, spy_ok, spy_ok_marker) = create_spy_solver_suite(&tmp.path().join("spy_ok"), true);
    let solve_dir = tmp.path().join("pos_spy_pass");
    let wf_ok = run_openfoam_workflow_for_part(
        &doc,
        &cfg,
        &solve_dir,
        15,
        &JobContext::new(),
        Some(&spy_ok),
    );
    assert!(
        spy_ok_marker.is_file(),
        "Spy solver MUST be invoked on valid positive-control case"
    );
    assert_eq!(wf_ok.solver_outcome, OpenFoamSolverOutcome::Completed);
    assert_eq!(wf_ok.overall_verdict, OpenFoamOverallVerdict::Pass);
    let sr = wf_ok.solve_result.expect("solve_result present");
    assert!(sr.converged && sr.continuity_ok);
    assert_eq!(sr.convergence_status, OpenFoamConvergenceStatus::Converged);
    assert_eq!(sr.conservation_status, ConservationStatus::Verified);

    // 7. Valid case WITH spy omitting continuity -> Completed but NotVerified (never false Pass!)
    let (_, spy_no_cont, _) = create_spy_solver_suite(&tmp.path().join("spy_no_cont"), false);
    let no_cont_dir = tmp.path().join("pos_spy_no_cont");
    let wf_nc = run_openfoam_workflow_for_part(
        &doc,
        &cfg,
        &no_cont_dir,
        15,
        &JobContext::new(),
        Some(&spy_no_cont),
    );
    assert_eq!(wf_nc.solver_outcome, OpenFoamSolverOutcome::Completed);
    assert_eq!(wf_nc.overall_verdict, OpenFoamOverallVerdict::NotVerified);
    let sr_nc = wf_nc.solve_result.expect("solve_result present");
    assert!(!sr_nc.converged && !sr_nc.continuity_ok);
    assert_eq!(
        sr_nc.convergence_status,
        OpenFoamConvergenceStatus::NotVerified
    );

    // 8. Tampered manifest on disk blocks run_openfoam_case_with_solver_bin BEFORE spawning spy!
    let (_, spy_tamper, spy_tamper_marker) =
        create_spy_solver_suite(&tmp.path().join("spy_tamper"), true);
    let manifest_file = export_dir.join(OPENFOAM_CASE_MANIFEST_FILENAME);
    let mut manifest: OpenFoamCaseManifest =
        serde_json::from_str(&std::fs::read_to_string(&manifest_file).unwrap()).unwrap();
    manifest.case_suitability.solver_launch_allowed = false;
    manifest
        .case_suitability
        .blocking_reasons
        .push("tampered_for_test".to_string());
    std::fs::write(
        &manifest_file,
        serde_json::to_string_pretty(&manifest).unwrap(),
    )
    .unwrap();
    let tamper_err =
        run_openfoam_case_with_solver_bin(&export_dir, 15, &JobContext::new(), Some(&spy_tamper))
            .unwrap_err();
    assert!(tamper_err.to_string().contains("blockiert"));
    assert!(
        !spy_tamper_marker.exists(),
        "Tampered invalid manifest MUST block solver launch with 0 spy invocations"
    );
}

#[test]
fn fluid_speed_of_sound_and_legacy_config_serde_backward_compatibility() {
    assert_eq!(CoolantFluid::Emulsion5Pct.speed_of_sound_m_s(), 1480.0);
    assert!(!CoolantFluid::Emulsion5Pct.is_compressible_gas());
    assert_eq!(CoolantFluid::NeatCuttingOil.speed_of_sound_m_s(), 1350.0);
    assert!(!CoolantFluid::NeatCuttingOil.is_compressible_gas());
    assert_eq!(CoolantFluid::CompressedAir.speed_of_sound_m_s(), 343.0);
    assert!(CoolantFluid::CompressedAir.is_compressible_gas());

    let custom_gas = CoolantFluid::Custom {
        name: "Nitrogen".into(),
        density_kg_m3: 1.16,
        kinematic_viscosity_m2_s: 1.5e-5,
    };
    assert_eq!(custom_gas.speed_of_sound_m_s(), 343.0);
    assert!(custom_gas.is_compressible_gas());

    let custom_liquid = CoolantFluid::Custom {
        name: "Glycol".into(),
        density_kg_m3: 1050.0,
        kinematic_viscosity_m2_s: 4.0e-6,
    };
    assert_eq!(custom_liquid.speed_of_sound_m_s(), 1350.0);
    assert!(!custom_liquid.is_compressible_gas());

    // Legacy OpenFoamConfig JSON without any Cycle 19B4 fields must deserialize cleanly
    // and default to UnboundManualPreset (never silently geometry-confirmed!).
    let legacy_json = r#"{
        "case_name": "legacy_case",
        "fluid": "Emulsion5Pct",
        "supply_pressure_bar": 40.0,
        "spindle_rpm": 6000.0,
        "flush_bore_count": 6,
        "flush_bore_dia_mm": 5.0,
        "flush_bore_length_mm": 85.0,
        "outer_diameter_mm": 165.0,
        "body_length_mm": 111.0,
        "joint_gap_um": 5.0,
        "gap_seal_length_mm": 18.0,
        "domain_padding_factor": 1.6,
        "mesh_base_cells": [28, 28, 28],
        "end_time_iters": 300,
        "auto_defeature": true
    }"#;
    let parsed: OpenFoamConfig =
        serde_json::from_str(legacy_json).expect("legacy OpenFoamConfig serde compatibility");
    assert_eq!(
        parsed.passage_provenance,
        CoolantPassageProvenance::UnboundManualPreset
    );
    assert!(parsed.confirmed_passages.is_empty());
    assert!(parsed.expected_geometry_brep_sha256.is_none());
    let quick = compute_kss_windage_analysis_strict(&parsed).expect("legacy strict screening");
    assert!(!quick.case_suitability.case_export_allowed);
    assert!(quick.conservation_passed);
}

#[test]
fn real_toplus_fixtures_distinguish_explicit_kss_channels_from_bolt_only_chuck() {
    let examples_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples");

    // 1. EVO PRO has explicit EVO_KSS_Hochdruck_Spuelkanaele_6xD4_5_LK114 (even after downstream 3D M94x2 thread!)
    let evo_pro = PartDocument::load_from_file(
        &examples_dir.join("futterkoerper_toplus_mini_65_evo_pro.hcad"),
    )
    .expect("load evo_pro");
    let evo_pro_build = evo_pro.rebuild(0.25);
    let evo_pro_cfg = infer_openfoam_config_from_part(&evo_pro, Some(&evo_pro_build));
    assert_eq!(
        evo_pro_cfg.passage_provenance,
        CoolantPassageProvenance::ExplicitKssFeature
    );
    assert_eq!(evo_pro_cfg.flush_bore_count, 6);
    assert_eq!(evo_pro_cfg.confirmed_passages.len(), 6);
    assert!((evo_pro_cfg.flush_bore_dia_mm - 4.5).abs() < 0.15);
    let evo_pro_q = evaluate_openfoam_for_part(&evo_pro, Some(&evo_pro_build), &evo_pro_cfg)
        .expect("eval evo_pro");
    assert!(evo_pro_q.case_suitability.case_export_allowed);
    assert!(evo_pro_q.jet_velocity_m_s > 40.0);

    // 2. EVO SERIE has explicit EVO_KSS_Hochdruck_Spuelkanaele_6xD4_0_LK114
    let evo_serie = PartDocument::load_from_file(
        &examples_dir.join("futterkoerper_vorderteil_toplus_65_evo_serie.hcad"),
    )
    .expect("load evo_serie");
    let evo_serie_build = evo_serie.rebuild(0.25);
    let evo_serie_cfg = infer_openfoam_config_from_part(&evo_serie, Some(&evo_serie_build));
    assert_eq!(
        evo_serie_cfg.passage_provenance,
        CoolantPassageProvenance::ExplicitKssFeature
    );
    assert_eq!(evo_serie_cfg.flush_bore_count, 6);
    assert!((evo_serie_cfg.flush_bore_dia_mm - 4.0).abs() < 0.15);

    // 3. AP140 10000747 has ZERO KSS features (only mounting/bolt/balance/grease holes) -> fail closed!
    let ap140 = PartDocument::load_from_file(
        &examples_dir.join("futterkoerper_toplus_mini_65_ap140_10000747.hcad"),
    )
    .expect("load ap140");
    let ap140_build = ap140.rebuild(0.25);
    let ap140_cfg = infer_openfoam_config_from_part(&ap140, Some(&ap140_build));
    assert_eq!(ap140_cfg.flush_bore_count, 0);
    assert!(ap140_cfg.confirmed_passages.is_empty());
    assert_eq!(
        ap140_cfg.passage_provenance,
        CoolantPassageProvenance::NoneConfirmed
    );
    let ap140_q =
        evaluate_openfoam_for_part(&ap140, Some(&ap140_build), &ap140_cfg).expect("eval ap140");
    assert!(!ap140_q.case_suitability.case_export_allowed);
    assert_eq!(ap140_q.jet_velocity_m_s, 0.0);
}
