//! Cycle 19C10 (`v19.25.15-Kandidat`) Tolerance Scan, 3D Monte-Carlo, OpenFOAM CFD & Version SSOT
//! Regression Lab.
//!
//! Verifies fail-closed fixes for selling blockers:
//! - Bug #1: Empty 0-feature / zero-volume parts & assemblies rejected fail-closed in tolerance
//!   scan and 3D Monte-Carlo (NEVER fabricate synthetic `Cpk` or `154.9 kN / 10.67 um` PASS).
//! - Bug #2: Explicit `target_max_runout_um`, `target_runout_met`, `passed`, `overall_verdict`,
//!   and `verdict_reason` fail closed whenever P99 runout exceeds target (`haltewinkel_m8.hcad`
//!   at 10 µm, `spannflansch_dn110.hcad` at 5 µm), with positive controls (`dn110` at 25 µm) and
//!   honest `NOT_VERIFIED` for exploratory default templates.
//! - Bug #4: OpenFOAM separates `verified_cfd_score: Option<f64>` (strictly `None` unless a real
//!   3D solver converged with verified mass conservation -> `Pass`) from 1D `screening_index_0_100`.
//! - Version SSOT: `CYCLE_TAG == "19C10"`, `CANDIDATE_VERSION == "v19.25.15-Kandidat"`, while
//!   `CARGO_VERSION == "19.4.0"` stays untouched.

use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::job::JobContext;
use hainbuch_core::metrology::MonteCarlo3DConfig;
use hainbuch_core::openfoam::{
    confirm_coolant_passages_for_part, evaluate_openfoam_for_part, export_openfoam_case,
    infer_openfoam_config_from_part, run_openfoam_workflow_for_part, CoolantFluid,
    OpenFoamOverallVerdict, OpenFoamSolverOutcome,
};
use hainbuch_core::tolerance_scan::{
    default_part_monte_carlo_config, infer_scan_params_from_part,
    run_3d_monte_carlo_for_assembly_checked, run_3d_monte_carlo_for_part_checked,
    run_assembly_tolerance_scan_bound_checked, run_part_tolerance_scan_checked,
    run_release_grade_bound_tolerance_scan_with_context, run_tolerance_scan_with_context,
    run_tolerance_scan_with_context_checked, validate_part_geometry_for_tolerance_scan,
    ScanLoadCase, ToleranceScanReport, TOLERANCE_GEOMETRY_INVALID_CODE,
};
use hainbuch_core::verify::OverallEngineeringVerdict;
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
            "hainbuch_c19c10_{label}_{}_{}",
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

fn example_part(name: &str) -> PartDocument {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples")
        .join(name);
    PartDocument::load_from_file(&path).unwrap_or_else(|e| panic!("load {name}: {e}"))
}

fn make_box_with_d5_through_bore() -> PartDocument {
    let mut doc = PartDocument::empty("C19C10_Box_ThroughBore_D5");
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
    let mut sk_b = Sketch2D::new();
    sk_b.add_circle(0.0, 0.0, 2.5, false);
    let sk_b_id = doc.push_feature(
        "BoreSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_b,
        },
    );
    doc.push_feature(
        "ThroughBore_D5",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_b_id,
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

fn create_spy_openfoam_suite(root: &Path, emit_continuity: bool) -> PathBuf {
    let bin_dir = root.join("spy_bin");
    std::fs::create_dir_all(&bin_dir).expect("create spy_bin");
    for tool in [
        "blockMesh",
        "surfaceFeatureExtract",
        "snappyHexMesh",
        "checkMesh",
    ] {
        write_executable_script(
            &bin_dir.join(tool),
            "#!/usr/bin/env bash\necho \"End\"\nexit 0\n",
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
    solver_path
}

#[test]
fn bug01_empty_and_zero_volume_parts_rejected_fail_closed_in_scan_and_monte_carlo() {
    // 1. Empty 0-feature PartDocument
    let empty = PartDocument::empty("Empty_Zero_Feature");
    let empty_build = empty.rebuild(0.25);
    assert!(empty_build.solid.is_none());
    assert!(empty_build.mass_props.volume_mm3 <= 1e-6);

    let (lc, specs) = infer_scan_params_from_part(&empty);

    // Geometry validator fails closed
    let v_err = validate_part_geometry_for_tolerance_scan(&empty, &empty_build)
        .expect_err("empty part MUST fail geometry validation");
    assert!(
        v_err.to_string().contains(TOLERANCE_GEOMETRY_INVALID_CODE),
        "expected {TOLERANCE_GEOMETRY_INVALID_CODE}, got: {v_err}"
    );

    // Checked scan APIs fail closed with Err
    let chk_err =
        run_tolerance_scan_with_context_checked(&empty, &empty_build, &lc, &specs, 128, 0)
            .expect_err("run_tolerance_scan_with_context_checked MUST reject empty part");
    assert!(chk_err
        .to_string()
        .contains(TOLERANCE_GEOMETRY_INVALID_CODE));

    let part_err = run_part_tolerance_scan_checked(&empty, None, &lc, &specs, 128, 0)
        .expect_err("run_part_tolerance_scan_checked MUST reject empty part");
    assert!(part_err
        .to_string()
        .contains(TOLERANCE_GEOMETRY_INVALID_CODE));

    let rel_errs = run_release_grade_bound_tolerance_scan_with_context(
        &empty,
        &empty_build,
        &lc,
        &specs,
        128,
        0,
    )
    .expect_err("release-grade scan MUST reject empty part");
    assert!(rel_errs
        .iter()
        .any(|e| e.contains(TOLERANCE_GEOMETRY_INVALID_CODE)));

    // Checked 3D Monte-Carlo fails closed — NEVER fabricates synthetic Cpk 2.80/2.86 PASS!
    let mc_err = run_3d_monte_carlo_for_part_checked(
        &empty,
        &empty_build,
        &default_part_monte_carlo_config(),
    )
    .expect_err("3D Monte-Carlo MUST reject empty part");
    assert!(mc_err.to_string().contains(TOLERANCE_GEOMETRY_INVALID_CODE));

    // Legacy infallible scan API ALSO fails closed with zero fabricated clamping force / runout!
    let rep = run_tolerance_scan_with_context(&empty, &empty_build, &lc, &specs, 128, 0);
    assert!(!rep.geometry_valid);
    assert!(rep
        .geometry_rejection_reason
        .as_deref()
        .is_some_and(|r| r.contains(TOLERANCE_GEOMETRY_INVALID_CODE)));
    assert!(!rep.target_runout_met);
    assert!(!rep.passed);
    assert_eq!(rep.overall_verdict, OverallEngineeringVerdict::Fail);
    assert_eq!(rep.sample_count, 0);
    assert_eq!(rep.effective_radial_clamping_force_n, 0.0);
    assert_eq!(rep.elastic_p99_runout_um, 0.0);
    assert!(rep.items.is_empty());

    // 2. Sketch-only PartDocument (0 3D solids)
    let mut sketch_only = PartDocument::empty("Sketch_Only");
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 20.0, false);
    sketch_only.push_feature(
        "Sk1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let sk_build = sketch_only.rebuild(0.25);
    assert!(
        run_tolerance_scan_with_context_checked(&sketch_only, &sk_build, &lc, &specs, 64, 0)
            .is_err()
    );
    assert!(run_3d_monte_carlo_for_part_checked(
        &sketch_only,
        &sk_build,
        &MonteCarlo3DConfig::default()
    )
    .is_err());

    // 3. Zero-volume / non-finite bbox build even if solid handle exists
    let dn = example_part("spannflansch_dn110.hcad");
    let mut zero_vol_build = dn.rebuild(0.25);
    zero_vol_build.mass_props.volume_mm3 = 0.0;
    assert!(validate_part_geometry_for_tolerance_scan(&dn, &zero_vol_build).is_err());
    let mut nan_bbox_build = dn.rebuild(0.25);
    nan_bbox_build.mass_props.bbox_min[0] = f64::NAN;
    assert!(validate_part_geometry_for_tolerance_scan(&dn, &nan_bbox_build).is_err());

    // 4. Empty AssemblyDocument rejected fail-closed
    let empty_asm = AssemblyDocument::empty("Empty_Assembly");
    assert!(
        run_assembly_tolerance_scan_bound_checked(&empty_asm, None, &lc, &specs, 64, 0).is_err()
    );
    assert!(run_3d_monte_carlo_for_assembly_checked(
        &empty_asm,
        None,
        &default_part_monte_carlo_config()
    )
    .is_err());
}

#[test]
fn bug02_haltewinkel_m8_p99_exceeding_10um_target_must_fail() {
    let hw = example_part("haltewinkel_m8.hcad");
    let build = hw.rebuild(0.25);
    let (mut lc, specs) = infer_scan_params_from_part(&hw);
    lc.target_max_runout_um = 10.0;

    let rep = run_tolerance_scan_with_context_checked(&hw, &build, &lc, &specs, 128, 0)
        .expect("haltewinkel_m8 has valid 3D solid geometry");

    assert!(rep.geometry_valid);
    assert!((rep.target_max_runout_um - 10.0).abs() < 1e-9);
    assert!(
        rep.elastic_p99_runout_um > 10.0,
        "Expected haltewinkel_m8 P99 > 10.0 um (baseline ~39.70 um), got {:.2}",
        rep.elastic_p99_runout_um
    );
    assert!(!rep.target_runout_met);
    assert!(!rep.passed);
    assert_eq!(rep.overall_verdict, OverallEngineeringVerdict::Fail);
    assert!(
        rep.verdict_reason.contains("überschreitet") && rep.verdict_reason.contains("10.00"),
        "verdict_reason must clearly explain exceeded runout target, got: {}",
        rep.verdict_reason
    );

    // JSON wire contract check for CLI / MCP consumers
    let json = serde_json::to_value(&rep).expect("serialize ToleranceScanReport");
    assert_eq!(json["overall_verdict"], "FAIL");
    assert_eq!(json["passed"], false);
    assert_eq!(json["target_runout_met"], false);
    assert_eq!(json["target_max_runout_um"], 10.0);
    assert_eq!(json["geometry_valid"], true);
}

#[test]
fn bug02_dn110_tight_target_fails_generous_target_passes_and_templates_stay_not_verified() {
    let dn = example_part("spannflansch_dn110.hcad");
    let build = dn.rebuild(0.25);
    let (mut lc, specs) = infer_scan_params_from_part(&dn);

    // 1. Negative control: target_max_runout_um = 5.0 (P99 ~ 9.57 um > 5.0 um -> FAIL!)
    lc.target_max_runout_um = 5.0;
    let rep_fail = run_tolerance_scan_with_context_checked(&dn, &build, &lc, &specs, 128, 0)
        .expect("dn110 valid geometry");
    assert!(rep_fail.elastic_p99_runout_um > 5.0);
    assert!((rep_fail.target_max_runout_um - 5.0).abs() < 1e-9);
    assert!(!rep_fail.target_runout_met);
    assert!(!rep_fail.passed);
    assert_eq!(rep_fail.overall_verdict, OverallEngineeringVerdict::Fail);
    assert!(rep_fail.verdict_reason.contains("überschreitet"));

    // 2. Positive control: target_max_runout_um = 25.0 (P99 ~ 9.57 um <= 25.0 um -> PASS!)
    lc.target_max_runout_um = 25.0;
    let rep_pass = run_tolerance_scan_with_context_checked(&dn, &build, &lc, &specs, 128, 0)
        .expect("dn110 valid geometry");
    assert!(rep_pass.elastic_p99_runout_um <= 25.0);
    assert!((rep_pass.target_max_runout_um - 25.0).abs() < 1e-9);
    assert!(rep_pass.target_runout_met);
    assert!(rep_pass.passed);
    assert_eq!(rep_pass.overall_verdict, OverallEngineeringVerdict::Pass);
    assert!(
        !rep_pass.release_grade_tolerance_verified,
        "Legacy unbound PMI on DN110 must still NOT claim certified release_grade_tolerance_verified"
    );

    // 3. Fallback default templates (unannotated part with 0 PMI) NEVER claim PASS even at 25 um!
    let unannotated = PartDocument::sample_hainbuch_flange();
    let un_build = unannotated.rebuild(0.25);
    let (mut lc_un, specs_un) = infer_scan_params_from_part(&unannotated);
    lc_un.target_max_runout_um = 25.0;
    let rep_tpl =
        run_tolerance_scan_with_context_checked(&unannotated, &un_build, &lc_un, &specs_un, 128, 0)
            .expect("sample flange valid geometry");
    assert!(rep_tpl.using_exploratory_template_defaults);
    assert!(rep_tpl.target_runout_met);
    assert!(rep_tpl.passed);
    assert_eq!(
        rep_tpl.overall_verdict,
        OverallEngineeringVerdict::NotVerified,
        "Default exploratory chuck template runs must NEVER report OverallEngineeringVerdict::Pass"
    );
    assert!(!rep_tpl.release_grade_tolerance_verified);

    // 4. 3D Monte-Carlo on DN110: positive control (25 um, Cpk >= 1.33) vs negative control (2 um -> FAIL!)
    let mut mc_ok_cfg = default_part_monte_carlo_config();
    mc_ok_cfg.sample_count = 512;
    mc_ok_cfg.target_max_tir_um = 25.0;
    let mc_ok = run_3d_monte_carlo_for_part_checked(&dn, &build, &mc_ok_cfg)
        .expect("DN110 3D Monte-Carlo positive control");
    assert!(mc_ok.geometry_valid);
    assert!(mc_ok.target_runout_met);
    assert!(mc_ok.cpk_target_met);
    assert!(mc_ok.report.passed);
    assert_eq!(mc_ok.overall_verdict, OverallEngineeringVerdict::Pass);

    let mut mc_tight_cfg = default_part_monte_carlo_config();
    mc_tight_cfg.sample_count = 512;
    mc_tight_cfg.target_max_tir_um = 2.0;
    let mc_fail = run_3d_monte_carlo_for_part_checked(&dn, &build, &mc_tight_cfg)
        .expect("DN110 3D Monte-Carlo negative control");
    assert!(!mc_fail.target_runout_met);
    assert!(!mc_fail.report.passed);
    assert_eq!(mc_fail.overall_verdict, OverallEngineeringVerdict::Fail);

    // 5. Legacy JSON deserialization backward-compatibility (without new C19C10 fields)
    let mut legacy_val = serde_json::to_value(&rep_pass).expect("to_value");
    let obj = legacy_val.as_object_mut().expect("object");
    for k in [
        "target_max_runout_um",
        "target_runout_met",
        "passed",
        "overall_verdict",
        "verdict_reason",
        "geometry_valid",
    ] {
        obj.remove(k);
    }
    let parsed: ToleranceScanReport =
        serde_json::from_value(legacy_val).expect("backward-compatible ToleranceScanReport serde");
    assert!(parsed.geometry_valid);
    assert!(!parsed.passed);
    assert_eq!(
        parsed.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );

    // 6. Invalid / non-positive target fails closed
    let bad_lc = ScanLoadCase {
        target_max_runout_um: 0.0,
        ..lc.clone()
    };
    let rep_bad = run_tolerance_scan_with_context_checked(&dn, &build, &bad_lc, &specs, 64, 0)
        .expect("valid geometry");
    assert!(!rep_bad.target_runout_met);
    assert!(!rep_bad.passed);
    assert_eq!(rep_bad.overall_verdict, OverallEngineeringVerdict::Fail);
}

#[test]
fn bug04_openfoam_screening_vs_converged_3d_cfd_verified_score_separation() {
    // 1. Confirmed bore @ 40 bar emulsion -> high 1D screening index (~100/100), yet 3D solver NOT_RUN!
    let doc = make_box_with_d5_through_bore();
    let build = doc.rebuild(0.2);
    let mut cfg = infer_openfoam_config_from_part(&doc, Some(&build));
    let bore_fid = cfg.discovered_candidates[0].face_id;
    confirm_coolant_passages_for_part(&doc, Some(&build), &mut cfg, &[bore_fid], Some("qa"))
        .expect("confirm Ø5x20 through-bore");
    cfg.fluid = CoolantFluid::Emulsion5Pct;
    cfg.supply_pressure_bar = 40.0;

    let quick =
        evaluate_openfoam_for_part(&doc, Some(&build), &cfg).expect("evaluate 1D screening");
    assert_eq!(quick.solver_outcome, OpenFoamSolverOutcome::NotRun);
    assert_eq!(quick.overall_verdict, OpenFoamOverallVerdict::NotVerified);
    assert!(
        quick.screening_index_0_100 >= 95.0,
        "Expected high 1D hydraulic screening index at 40 bar, got {:.1}",
        quick.screening_index_0_100
    );
    assert_eq!(quick.chip_evacuation_score, quick.screening_index_0_100);
    assert_eq!(
        quick.verified_cfd_score, None,
        "When 3D OpenFOAM solver did NOT run (NOT_RUN / NOT_VERIFIED), verified_cfd_score MUST be None!"
    );
    assert_eq!(quick.estimation.verified_cfd_score, None);
    assert_eq!(
        quick.estimation.screening_index_0_100,
        quick.screening_index_0_100
    );
    assert!(
        quick.verdict_de.contains("NICHT VERIFIZIERT")
            && quick.verdict_de.contains("3D-CFD-Score: N/A"),
        "verdict_de must clearly distinguish NOT_VERIFIED 1D screening from verified 3D CFD: {}",
        quick.verdict_de
    );
    let q_json = serde_json::to_value(&quick).expect("serialize OpenFoamQuickResult");
    assert!(q_json["verified_cfd_score"].is_null());
    assert!(q_json["screening_index_0_100"].as_f64().unwrap_or(0.0) >= 95.0);

    // 2. Offline case export -> still NOT_RUN / NOT_VERIFIED, verified_cfd_score == None
    let tmp = TempDirGuard::new("openfoam_score");
    let export_dir = tmp.path().join("offline_export");
    let exp = export_openfoam_case(&doc, &cfg, &export_dir).expect("export openfoam case");
    assert_eq!(exp.solver_outcome, OpenFoamSolverOutcome::NotRun);
    assert_eq!(exp.overall_verdict, OpenFoamOverallVerdict::NotVerified);
    assert_eq!(exp.verified_cfd_score, None);
    assert_eq!(exp.screening_index_0_100, quick.screening_index_0_100);

    // 3. Workflow with missing solver -> SolverNotInstalled / NotVerified, verified_cfd_score() == None
    let missing_bin = tmp.path().join("missing_simpleFoam");
    let wf_missing = run_openfoam_workflow_for_part(
        &doc,
        &cfg,
        &tmp.path().join("wf_missing"),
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
    assert_eq!(wf_missing.verified_cfd_score(), None);
    assert_eq!(
        wf_missing.screening_index_0_100(),
        quick.screening_index_0_100
    );

    // 4. Workflow with spy solver omitting continuity -> NotVerified, verified_cfd_score == None
    let spy_no_cont = create_spy_openfoam_suite(&tmp.path().join("spy_nc"), false);
    let wf_nc = run_openfoam_workflow_for_part(
        &doc,
        &cfg,
        &tmp.path().join("wf_nc"),
        15,
        &JobContext::new(),
        Some(&spy_no_cont),
    );
    assert_eq!(wf_nc.overall_verdict, OpenFoamOverallVerdict::NotVerified);
    assert_eq!(wf_nc.verified_cfd_score(), None);
    assert_eq!(
        wf_nc
            .solve_result
            .as_ref()
            .and_then(|s| s.verified_cfd_score),
        None
    );

    // 5. Positive control: converged spy solver WITH verified mass continuity -> Pass & Some(verified_cfd_score)!
    let spy_ok = create_spy_openfoam_suite(&tmp.path().join("spy_ok"), true);
    let wf_ok = run_openfoam_workflow_for_part(
        &doc,
        &cfg,
        &tmp.path().join("wf_ok"),
        15,
        &JobContext::new(),
        Some(&spy_ok),
    );
    assert_eq!(wf_ok.overall_verdict, OpenFoamOverallVerdict::Pass);
    assert_eq!(wf_ok.solver_outcome, OpenFoamSolverOutcome::Completed);
    let verified = wf_ok
        .verified_cfd_score()
        .expect("converged 3D CFD with verified continuity MUST populate verified_cfd_score");
    assert!((verified - quick.screening_index_0_100).abs() < 1e-6);
    assert_eq!(
        wf_ok
            .solve_result
            .as_ref()
            .and_then(|s| s.verified_cfd_score),
        Some(verified)
    );
}

#[test]
fn version_ssot_matches_cycle_19c10_while_cargo_remains_19_4_0() {
    use hainbuch_core::version;
    assert_eq!(version::CARGO_VERSION, "19.4.0");
    assert_eq!(version::CYCLE_TAG, "19C10");
    assert_eq!(version::CANDIDATE_VERSION, "v19.25.15-Kandidat");
    assert_eq!(version::display_version_short(), "19.4.0 (19C10)");
    assert_eq!(
        version::display_version_long(),
        "19.4.0 (Zyklus 19C10 / v19.25.15-Kandidat)"
    );
    assert_eq!(
        version::display_version_badge(),
        "HAINBUCH CAD 19.4.0 (19C10)"
    );
    assert_eq!(version::display_version_badge_compact(), "HAINBUCH 19C10");
    assert_eq!(
        version::display_version_about_title(),
        "HAINBUCH CAD v19.4.0 (Zyklus 19C10 / v19.25.15-Kandidat)"
    );
    assert_eq!(
        version::display_version_about_subtitle(),
        "Cargo-Basis: 19.4.0 | Entwicklungsstand: Zyklus 19C10 (nicht veröffentlicht)"
    );
}
