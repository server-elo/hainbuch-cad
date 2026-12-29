//! Cycle 19B3 Physics Integrity Lab:
//! - Task 1: Combined Modal + Campbell fail-closed verdict, physical RPM/tip-speed/hoop-stress
//!   validity envelope, and explicit reduced-1D vs 3D-continuum model provenance.
//! - Task 2: Static FEM physical usability (`FemPhysicalValidityVerdict`) strictly separated from
//!   numerical solver completion (`numerical_solve_converged`).
//! - Task 3: Modal mesh convergence & mode-shape tracking (`MAC`) honesty (`SingleMeshUnverified`,
//!   `MultiMeshUnconverged`, `MultiMeshConvergedWithModeTracking`, `release_bindable`).
//! - Task 4: Shared strict FEM/Modal/Campbell input parsers (zero silent clamping/fallback) and
//!   shared `DfmVerdictSummary` decoupling blocking FAIL from advisory score/grade.
//!
//! Honest `c757dc67` baseline reproduction notes (DN110 `PartDocument::sample_hainbuch_flange()`,
//! `H = 46.000 mm`, `OD = 110.0 mm`, `deflection = 0.2`):
//! - Note: an earlier external user report citing `59 elements / SF 999 / 1.2 km` is NOT identically
//!   reproducible on `c757dc67`. Exact measured `c757dc67` numbers on `sample_hainbuch_flange()` are:
//!   * Steel 42CrMo4 (`yield = 650 MPa`, `mass = 1.6353 kg`) Hex8 `res = 4`: `250` elements,
//!     under `F = [0, -1e9, 0] N` -> `max_disp = 127.5137 mm` (`2.77 * H`), `vm = 831,806.27 MPa`,
//!     `SF = 0.000781432`; baseline reported `FemStatus::Valid` with only a voxel warning.
//!   * Campbell Steel at `91,000 rpm`: `static_mode1_hz = 1451.11 Hz`, nearest critical
//!     `90,712.71 rpm` (`1511.88 Hz`, `1X Forward`), margin `0.32% < 20%`, `v_tip = 524.1 m/s`,
//!     `sigma_hoop = 2156.5 MPa`.
//!   * Campbell Steel at `1e9 rpm`: baseline falsely reported `CampbellStatus::Pass, passed = true`
//!     with `search_max = 2.5e9 rpm` and `clearance = 150%` despite `v_tip = 5.76e6 m/s`!
//!   * Modal Steel Hex8 `res = 4` (`250` elems): `f1 = 16,759.76 Hz` vs 1D Campbell `1,451.11 Hz`
//!     (11.55x difference due to completely different physical models & boundary conditions).
//!   * Modal Aluminium 6061 Hex8 `res = 4 / 6 / 10`: `250 / 371 / 740` elements, first 3 modes
//!     `[16380.60, 16573.01, 17116.38]` / `[15069.91, 15079.10, 17265.73]` /
//!     `[17035.37, 17166.96, 20669.87]` Hz (`res 6 -> 10` Mode 3 jumps `+19.72%`, Mode 1 `+13.04%`).

use hainbuch_core::fem::{
    assess_modal_mesh_convergence, assess_modal_mesh_convergence_series,
    evaluate_combined_modal_campbell_verdict, find_gmsh_binary, run_fem_analysis,
    run_fem_analysis_for_document, run_modal_analysis_for_document, validate_campbell_rpm_inputs,
    validate_fem_grid_resolution, validate_modal_num_modes, validate_opt_fem_grid_resolution,
    validate_opt_modal_num_modes, BoundarySide, FemConfig, FemMesherKind,
    FemPhysicalValidityVerdict, FemStatus, ModalConvergenceStatus, ModalElementType,
    ModalFemConfig, ModalModelKind, LINEAR_SMALL_DEFORMATION_RATIO_LIMIT,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::rotordynamics::{
    compute_campbell_diagram, CampbellConfig, CampbellPhysicalValidityVerdict, CampbellStatus,
    RotorModelKind, CAMPBELL_MAX_PHYSICAL_HOOP_STRESS_MPA, CAMPBELL_MAX_PHYSICAL_TIP_SPEED_M_S,
};
use hainbuch_core::verify::{
    verify_part_engineering, CheckStatus, DfmVerdictSummary, EngineeringSpec, FemStaticRequirement,
    OverallEngineeringVerdict,
};
use hainbuch_core::wall_thickness::{analyze_wall_thickness_with_brep, WallThicknessStatus};
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;
use std::f64::consts::PI;

fn build_cantilever_beam_doc(length_x_mm: f64, width_z_mm: f64, height_y_mm: f64) -> PartDocument {
    let mut doc = PartDocument::empty("AnalyticalCantileverBeam");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, -0.5 * width_z_mm, length_x_mm, width_z_mm, false);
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
            depth_mm: height_y_mm,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

#[test]
fn task1_campbell_physical_validity_provenance_and_combined_modal_fail_closed() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.2);
    let solid = out.solid.as_ref().expect("DN110 steel solid");
    let mp = &out.mass_props;
    let inertia = solid.inertia_tensor();
    let rho_g_cm3 = doc.material.density_g_cm3();

    // 1. Campbell at 1e9 rpm MUST NEVER return PASS or claim operational release!
    let cb_1e9 = compute_campbell_diagram(
        mp,
        &inertia,
        rho_g_cm3,
        &CampbellConfig {
            operating_rpm: 1.0e9,
            ..CampbellConfig::default()
        },
    );
    assert_eq!(cb_1e9.status, CampbellStatus::Fail);
    assert!(!cb_1e9.passed);
    assert!(!cb_1e9.operational_release_allowed);
    assert_eq!(cb_1e9.overall_verdict, OverallEngineeringVerdict::Fail);
    assert_eq!(
        cb_1e9.physical_validity.verdict,
        CampbellPhysicalValidityVerdict::OutOfPhysicalValidity
    );
    assert!(
        cb_1e9.physical_validity.v_tip_m_s > 1.0e6,
        "Expected realistic computed rim speed at 1e9 rpm (~5.76e6 m/s), got {}",
        cb_1e9.physical_validity.v_tip_m_s
    );
    assert!(
        cb_1e9.physical_validity.centrifugal_hoop_stress_mpa > 1.0e10,
        "Expected computed hoop stress > 1e10 MPa, got {}",
        cb_1e9.physical_validity.centrifugal_hoop_stress_mpa
    );
    assert!(cb_1e9.physical_validity.validity_limit_reason.is_some());
    assert!(!cb_1e9.resonance_search_complete);
    assert_eq!(
        cb_1e9.resonance_search_method,
        "BlockedOutOfPhysicalValidity"
    );
    assert_eq!(
        cb_1e9.model_provenance.model_kind,
        RotorModelKind::Reduced1DLumpedTimoshenkoShaftBearing
    );
    assert!(cb_1e9.model_provenance.not_equivalent_to_3d_continuum_modal);

    // 2. Campbell at 91,000 rpm on DN110: fails BOTH resonance margin (0.32%) AND physical burst limit!
    let cb_91k = compute_campbell_diagram(
        mp,
        &inertia,
        rho_g_cm3,
        &CampbellConfig {
            operating_rpm: 91_000.0,
            max_rpm: 120_000.0,
            ..CampbellConfig::default()
        },
    );
    assert_eq!(cb_91k.status, CampbellStatus::Fail);
    assert!(!cb_91k.passed);
    assert!(!cb_91k.operational_release_allowed);
    assert_eq!(cb_91k.overall_verdict, OverallEngineeringVerdict::Fail);
    assert_eq!(
        cb_91k.physical_validity.verdict,
        CampbellPhysicalValidityVerdict::OutOfPhysicalValidity
    );
    assert!(cb_91k.physical_validity.v_tip_m_s > CAMPBELL_MAX_PHYSICAL_TIP_SPEED_M_S);
    assert!(
        cb_91k.physical_validity.centrifugal_hoop_stress_mpa
            > CAMPBELL_MAX_PHYSICAL_HOOP_STRESS_MPA
    );
    assert!(cb_91k
        .nearest_critical_rpm
        .is_some_and(|r| (r - 90_712.7).abs() < 250.0));
    assert!(cb_91k.separation_margin_pct.is_some_and(|m| m < 2.0));

    // 3. Invalid negative & NaN RPM fail closed as NotVerified + InvalidInput
    for bad_rpm in [-100.0, 0.0, f64::NAN, f64::INFINITY] {
        let cb_bad = compute_campbell_diagram(
            mp,
            &inertia,
            rho_g_cm3,
            &CampbellConfig {
                operating_rpm: bad_rpm,
                ..CampbellConfig::default()
            },
        );
        assert_eq!(cb_bad.status, CampbellStatus::NotVerified);
        assert!(!cb_bad.passed);
        assert!(!cb_bad.operational_release_allowed);
        assert_eq!(
            cb_bad.physical_validity.verdict,
            CampbellPhysicalValidityVerdict::InvalidInput
        );
    }

    // 4. Legitimate DN110 operating speed 8,000 rpm stays PASS with explicit provenance
    let cb_8k = compute_campbell_diagram(
        mp,
        &inertia,
        rho_g_cm3,
        &CampbellConfig {
            operating_rpm: 8_000.0,
            max_rpm: 24_000.0,
            ..CampbellConfig::default()
        },
    );
    assert_eq!(cb_8k.status, CampbellStatus::Pass);
    assert!(cb_8k.passed);
    assert!(cb_8k.operational_release_allowed);
    assert_eq!(cb_8k.overall_verdict, OverallEngineeringVerdict::Pass);
    assert_eq!(
        cb_8k.physical_validity.verdict,
        CampbellPhysicalValidityVerdict::ValidWithinPhysicalEnvelope
    );
    assert!(cb_8k.physical_validity.v_tip_m_s > 40.0 && cb_8k.physical_validity.v_tip_m_s < 55.0);
    assert!(cb_8k.model_provenance.not_equivalent_to_3d_continuum_modal);
    assert!(!cb_8k.model_provenance.externally_physically_validated);

    // 5. Combined Modal (Valid single-mesh Hex8) + Campbell (FAIL at 91k rpm) -> aggregated FAIL!
    let ctx = JobContext::new();
    let mcfg = ModalFemConfig::from_fem_config(
        FemConfig {
            grid_resolution: 4,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            material: doc.material,
            mesher: FemMesherKind::VoxelHex8,
            ..FemConfig::default()
        },
        3,
    );
    let modal =
        run_modal_analysis_for_document(&doc, &out, &mcfg, &ctx).expect("DN110 modal steel");
    assert_eq!(modal.status, FemStatus::Valid);
    assert!(modal.numerical_eigen_converged);
    assert_eq!(
        modal.model_provenance.model_kind,
        ModalModelKind::Continuum3DFea
    );
    assert_eq!(modal.model_provenance.element_type, ModalElementType::Hex8);
    assert!(modal.model_provenance.not_equivalent_to_1d_campbell);

    let comb_fail = evaluate_combined_modal_campbell_verdict(&modal, Some(&cb_91k));
    assert_eq!(comb_fail.overall_verdict, OverallEngineeringVerdict::Fail);
    assert!(!comb_fail.overall_passed);
    assert!(!comb_fail.operational_release_allowed);
    let disc = comb_fail
        .frequency_discrepancy
        .as_ref()
        .expect("frequency discrepancy diagnostic");
    assert!(disc.models_are_not_equivalent);
    assert!(
        disc.frequency_ratio_modal_over_campbell > 5.0,
        "Expected large 3D-modal vs 1D-Campbell ratio (~11.5x), got {:.2}",
        disc.frequency_ratio_modal_over_campbell
    );
    assert!(disc.diagnostic_warning.contains("NOT equivalent"));

    // 6. Combined single-mesh Modal (unverified) + passing 8k rpm Campbell -> NOT_VERIFIED (never PASS!)
    let comb_nv = evaluate_combined_modal_campbell_verdict(&modal, Some(&cb_8k));
    assert_eq!(
        comb_nv.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!comb_nv.overall_passed);
    assert!(!comb_nv.operational_release_allowed);
}

#[test]
fn task2_fem_physical_usability_separation_and_positive_negative_controls() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.2);
    let solid = out.solid.as_ref().expect("DN110 steel solid");
    let ctx = JobContext::new();

    // 1. Extreme load on DN110 Hex8 (F = 1e9 N axial & lateral):
    //    numerical solve converges, yet physical usability MUST FAIL closed!
    for force_n in [[0.0, -1.0e9, 0.0], [1.0e9, 0.0, 0.0]] {
        let cfg = FemConfig {
            grid_resolution: 4,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n,
            material: doc.material,
            mesher: FemMesherKind::VoxelHex8,
            ..FemConfig::default()
        };
        let res = run_fem_analysis_for_document(&doc, &out, &cfg, &ctx).expect("extreme fem");
        assert_eq!(res.status, FemStatus::Valid);
        assert!(res.converged);
        assert!(res.numerical_solve_converged);
        assert!(res.verify_integrity(), "Schema v3 seal must be intact");
        assert_eq!(
            res.physical_validity.verdict,
            FemPhysicalValidityVerdict::FailLargeDeformationInvalidatesLinearTheory
        );
        assert!(
            res.physical_validity
                .large_deformation_invalidates_linear_theory
        );
        assert!(res.physical_validity.yield_exceeded);
        assert!(res.physical_validity.mesh_quality_unverified);
        assert!(
            res.physical_validity.max_displacement_to_char_len_ratio
                > LINEAR_SMALL_DEFORMATION_RATIO_LIMIT
        );
        assert!(res.min_safety_factor < 1.0);
        assert_eq!(res.overall_verdict, OverallEngineeringVerdict::Fail);
        assert!(!res.safety_release_allowed);

        // Tampering overall_verdict or safety_release_allowed post-solve MUST break Schema v3 seal!
        let mut tampered = res.clone();
        tampered.overall_verdict = OverallEngineeringVerdict::Pass;
        tampered.safety_release_allowed = true;
        assert!(
            !tampered.verify_integrity(),
            "Post-solve tampering of overall_verdict/safety_release_allowed must fail Schema v3 integrity"
        );
    }

    // 2. Realistic small load on coarse Voxel Hex8 -> NOT_VERIFIED (exploratory only, never release!)
    let cfg_hex_ok = FemConfig {
        grid_resolution: 4,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -5_000.0, 0.0],
        material: doc.material,
        mesher: FemMesherKind::VoxelHex8,
        ..FemConfig::default()
    };
    let res_hex = run_fem_analysis_for_document(&doc, &out, &cfg_hex_ok, &ctx).expect("hex fem");
    assert_eq!(res_hex.status, FemStatus::Valid);
    assert!(res_hex.numerical_solve_converged);
    assert!(!res_hex.physical_validity.yield_exceeded);
    assert!(
        !res_hex
            .physical_validity
            .large_deformation_invalidates_linear_theory
    );
    assert!(res_hex.physical_validity.mesh_quality_unverified);
    assert_eq!(
        res_hex.physical_validity.verdict,
        FemPhysicalValidityVerdict::NotVerifiedCoarseOrUnconvergedMesh
    );
    assert_eq!(
        res_hex.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!res_hex.safety_release_allowed);

    // 3. Conformal Tet10 positive & yield-only negative controls (requires Gmsh when HAINBUCH_REQUIRE_GMSH=1)
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
    if find_gmsh_binary().is_some() || require_gmsh {
        let cfg_t10_ok = FemConfig {
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -5_000.0, 0.0],
            material: doc.material,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            ..FemConfig::default()
        };
        let res_t10_ok =
            run_fem_analysis_for_document(&doc, &out, &cfg_t10_ok, &ctx).expect("tet10 ok");
        assert_eq!(
            res_t10_ok.status,
            FemStatus::Valid,
            "{:?}",
            res_t10_ok.errors
        );
        assert!(res_t10_ok.numerical_solve_converged);
        assert!(res_t10_ok.verify_integrity());
        assert_eq!(
            res_t10_ok.physical_validity.verdict,
            FemPhysicalValidityVerdict::ValidSmallStrainWithinYield,
            "reasons: {:?}",
            res_t10_ok.physical_validity.reasons
        );
        assert_eq!(res_t10_ok.overall_verdict, OverallEngineeringVerdict::Pass);
        assert!(
            res_t10_ok.safety_release_allowed,
            "Document-bound certified Tet10 small-strain solve must pass safety release gate"
        );

        // Standalone unbound exploratory Tet10 MUST keep safety_release_allowed == false!
        let res_unbound = run_fem_analysis(solid, &out.mesh, &out.mass_props, &cfg_t10_ok);
        assert_eq!(
            res_unbound.physical_validity.verdict,
            FemPhysicalValidityVerdict::ValidSmallStrainWithinYield
        );
        assert!(!res_unbound.safety_release_allowed);

        // Scale force to exceed yield (~2x yield) while staying strictly within small deformation (< 5%):
        // linear elasticity scales stress & displacement proportionally to force.
        let scale_to_2x_yield =
            (2.0 * res_t10_ok.yield_strength_mpa) / res_t10_ok.max_von_mises_mpa.max(1e-6);
        let cfg_t10_yield = FemConfig {
            force_n: [0.0, -5_000.0 * scale_to_2x_yield, 0.0],
            ..cfg_t10_ok
        };
        let res_yield =
            run_fem_analysis_for_document(&doc, &out, &cfg_t10_yield, &ctx).expect("tet10 yield");
        assert_eq!(res_yield.status, FemStatus::Valid);
        assert!(res_yield.numerical_solve_converged);
        assert!(res_yield.physical_validity.yield_exceeded);
        assert!(
            !res_yield
                .physical_validity
                .large_deformation_invalidates_linear_theory
        );
        assert_eq!(
            res_yield.physical_validity.verdict,
            FemPhysicalValidityVerdict::FailYieldExceeded
        );
        assert_eq!(res_yield.overall_verdict, OverallEngineeringVerdict::Fail);
        assert!(!res_yield.safety_release_allowed);
    }

    // 4. verify_part_engineering MUST fail on extreme large-deformation static FEM load
    let extreme_spec = EngineeringSpec {
        fem_static: Some(FemStaticRequirement {
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -1.0e9, 0.0],
            min_safety_factor: 0.0001, // Even an absurdly tiny SF requirement cannot pass large-deformation failure!
            max_displacement_mm: None,
            grid_resolution: 4,
        }),
        ..EngineeringSpec::default()
    };
    let vrep = verify_part_engineering(&doc, &extreme_spec, 0.2);
    assert_eq!(vrep.verdict, CheckStatus::Fail);
    assert_eq!(vrep.overall_verdict, OverallEngineeringVerdict::Fail);
    assert!(!vrep.overall_passed);
}

#[test]
fn task3_modal_mesh_convergence_dn110_unconverged_vs_cantilever_tet10_converged() {
    let ctx = JobContext::new();

    // 1. DN110 Aluminium 6061 Hex8 on grid_resolution = 4, 6, 10 -> MUST report unconverged!
    let mut doc_alu = PartDocument::sample_hainbuch_flange();
    doc_alu.material = MaterialKind::Aluminum6061;
    let out_alu = doc_alu.rebuild(0.2);
    let mut hex_levels = Vec::new();
    for res in [4usize, 6, 10] {
        let mcfg = ModalFemConfig::from_fem_config(
            FemConfig {
                grid_resolution: res,
                fixed_side: BoundarySide::BottomY,
                load_side: BoundarySide::TopY,
                material: doc_alu.material,
                mesher: FemMesherKind::VoxelHex8,
                ..FemConfig::default()
            },
            3,
        );
        let m = run_modal_analysis_for_document(&doc_alu, &out_alu, &mcfg, &ctx)
            .expect("DN110 alu modal");
        assert_eq!(m.status, FemStatus::Valid);
        assert!(m.numerical_eigen_converged);
        // Single-mesh modal MUST NEVER claim converged or release_bindable!
        assert_eq!(
            m.convergence.status,
            ModalConvergenceStatus::SingleMeshUnverified
        );
        assert!(!m.convergence.converged);
        assert!(!m.release_bindable);
        assert_eq!(m.overall_verdict, OverallEngineeringVerdict::NotVerified);
        hex_levels.push(m);
    }
    assert!(hex_levels[0].num_elements < hex_levels[1].num_elements);
    assert!(hex_levels[1].num_elements < hex_levels[2].num_elements);

    let ev_pair = assess_modal_mesh_convergence(&hex_levels[1], &hex_levels[2], 5.0, 0.80, None);
    assert_eq!(
        ev_pair.status,
        ModalConvergenceStatus::MultiMeshUnconverged,
        "DN110 Alu Hex8 res 6->10 drift must be flagged unconverged: {:?}",
        ev_pair
    );
    assert!(!ev_pair.converged);
    assert!(
        ev_pair.max_frequency_change_pct.is_some_and(|d| d > 10.0),
        "Expected > 10% drift on DN110 Alu Hex8 6->10, got {:?}",
        ev_pair.max_frequency_change_pct
    );

    let ev_series = assess_modal_mesh_convergence_series(
        &[&hex_levels[0], &hex_levels[1], &hex_levels[2]],
        5.0,
        0.80,
        None,
    );
    assert_eq!(
        ev_series.status,
        ModalConvergenceStatus::MultiMeshUnconverged
    );
    assert_eq!(ev_series.mesh_levels_evaluated, 3);
    assert!(!ev_series.converged);

    let mut m10_checked = hex_levels[2].clone();
    m10_checked.apply_convergence_evidence(ev_series);
    assert!(!m10_checked.release_bindable);
    assert_eq!(
        m10_checked.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );

    // 2. Positive Control: Analytical 100 x 10 x 10 mm steel cantilever beam on refined Conformal Tet10
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
    if find_gmsh_binary().is_some() || require_gmsh {
        let l_mm = 100.0_f64;
        let b_mm = 10.0_f64;
        let h_mm = 10.0_f64;
        let beam_doc = build_cantilever_beam_doc(l_mm, b_mm, h_mm);
        let beam_out = beam_doc.rebuild(0.15);

        // Exact Euler-Bernoulli 1st bending natural frequency:
        // f_1 = (1.87510407^2 / (2*pi*L^2)) * sqrt(E*I / (rho*A))
        let e_pa = beam_doc.material.youngs_modulus_mpa() * 1.0e6;
        let rho_kg_m3 = beam_doc.material.density_g_cm3() * 1_000.0;
        let l_m = l_mm * 1.0e-3;
        let b_m = b_mm * 1.0e-3;
        let h_m = h_mm * 1.0e-3;
        let i_m4 = b_m * h_m.powi(3) / 12.0;
        let a_m2 = b_m * h_m;
        let beta1_l = 1.875_104_068_711_961_f64;
        let f1_analytical_hz = (beta1_l * beta1_l / (2.0 * PI * l_m * l_m))
            * (e_pa * i_m4 / (rho_kg_m3 * a_m2)).sqrt();

        let make_beam_cfg = |grid_res: usize| {
            ModalFemConfig::from_fem_config(
                FemConfig {
                    grid_resolution: grid_res,
                    fixed_side: BoundarySide::LeftX,
                    load_side: BoundarySide::RightX,
                    material: beam_doc.material,
                    mesher: FemMesherKind::ConformalTet10Gmsh,
                    ..FemConfig::default()
                },
                3,
            )
        };
        let beam_coarse =
            run_modal_analysis_for_document(&beam_doc, &beam_out, &make_beam_cfg(6), &ctx)
                .expect("beam coarse modal");
        let mut beam_fine =
            run_modal_analysis_for_document(&beam_doc, &beam_out, &make_beam_cfg(10), &ctx)
                .expect("beam fine modal");
        assert_eq!(beam_coarse.status, FemStatus::Valid);
        assert_eq!(beam_fine.status, FemStatus::Valid);
        assert_eq!(
            beam_fine.model_provenance.element_type,
            ModalElementType::Tet10
        );
        // Before multi-mesh verification, even fine Tet10 is SingleMeshUnverified & not release_bindable!
        assert!(!beam_fine.release_bindable);
        assert_eq!(
            beam_fine.convergence.status,
            ModalConvergenceStatus::SingleMeshUnverified
        );

        let ev_beam = assess_modal_mesh_convergence(
            &beam_coarse,
            &beam_fine,
            3.0,
            0.90,
            Some(f1_analytical_hz),
        );
        assert_eq!(
            ev_beam.status,
            ModalConvergenceStatus::MultiMeshConvergedWithModeTracking,
            "Refined Tet10 cantilever beam must converge against analytical f1={f1_analytical_hz:.2} Hz: {:?}",
            ev_beam
        );
        assert!(ev_beam.converged);
        assert!(ev_beam.max_frequency_change_pct.is_some_and(|d| d <= 3.0));
        assert!(ev_beam
            .min_mode_shape_correlation_mac
            .is_some_and(|m| m >= 0.90));
        assert!(ev_beam
            .analytical_relative_error_pct
            .is_some_and(|e| e <= 5.0));

        beam_fine.apply_convergence_evidence(ev_beam);
        assert!(beam_fine.release_bindable);
        assert_eq!(beam_fine.overall_verdict, OverallEngineeringVerdict::Pass);

        // Combined with passing Campbell -> PASS; combined with failing Campbell -> FAIL!
        let dn_doc = PartDocument::sample_hainbuch_flange();
        let dn_out = dn_doc.rebuild(0.2);
        let dn_solid = dn_out.solid.as_ref().expect("dn110 solid");
        let dn_inertia = dn_solid.inertia_tensor();
        let cb_ok = compute_campbell_diagram(
            &dn_out.mass_props,
            &dn_inertia,
            dn_doc.material.density_g_cm3(),
            &CampbellConfig {
                operating_rpm: 8_000.0,
                max_rpm: 24_000.0,
                ..CampbellConfig::default()
            },
        );
        let cb_fail = compute_campbell_diagram(
            &dn_out.mass_props,
            &dn_inertia,
            dn_doc.material.density_g_cm3(),
            &CampbellConfig {
                operating_rpm: 1.0e9,
                ..CampbellConfig::default()
            },
        );
        let comb_pass = evaluate_combined_modal_campbell_verdict(&beam_fine, Some(&cb_ok));
        assert_eq!(comb_pass.overall_verdict, OverallEngineeringVerdict::Pass);
        assert!(comb_pass.overall_passed);
        assert!(comb_pass.operational_release_allowed);

        let comb_blocked = evaluate_combined_modal_campbell_verdict(&beam_fine, Some(&cb_fail));
        assert_eq!(
            comb_blocked.overall_verdict,
            OverallEngineeringVerdict::Fail
        );
        assert!(!comb_blocked.overall_passed);
        assert!(!comb_blocked.operational_release_allowed);
    }
}

#[test]
fn task4_strict_parsers_and_shared_dfm_blocking_verdict() {
    // 1. Strict BoundarySide parser: accepts canonical tokens, rejects typos/empty strings
    assert_eq!(
        BoundarySide::parse_strict("bottom"),
        Ok(BoundarySide::BottomY)
    );
    assert_eq!(
        BoundarySide::parse_strict("Bottom_Y"),
        Ok(BoundarySide::BottomY)
    );
    assert_eq!(BoundarySide::parse_strict("-y"), Ok(BoundarySide::BottomY));
    assert_eq!(BoundarySide::parse_strict("top"), Ok(BoundarySide::TopY));
    assert_eq!(BoundarySide::parse_strict("+Y"), Ok(BoundarySide::TopY));
    assert_eq!(BoundarySide::parse_strict("left"), Ok(BoundarySide::LeftX));
    assert_eq!(
        BoundarySide::parse_strict("right"),
        Ok(BoundarySide::RightX)
    );
    assert_eq!(BoundarySide::parse_strict("back"), Ok(BoundarySide::BackZ));
    assert_eq!(
        BoundarySide::parse_strict("front"),
        Ok(BoundarySide::FrontZ)
    );
    for bad in ["", "   ", "botom", "tp", "up", "down", "topp", "z"] {
        assert!(
            BoundarySide::parse_strict(bad).is_err(),
            "BoundarySide::parse_strict must reject '{bad}'"
        );
    }
    assert_eq!(
        BoundarySide::parse_optional_strict(None, BoundarySide::BottomY),
        Ok(BoundarySide::BottomY)
    );
    assert_eq!(
        BoundarySide::parse_optional_strict(None, BoundarySide::TopY),
        Ok(BoundarySide::TopY)
    );
    assert!(BoundarySide::parse_optional_strict(Some("botom"), BoundarySide::BottomY).is_err());

    // 2. Strict mesher parser
    assert_eq!(
        FemMesherKind::parse_strict("tet10"),
        Ok(FemMesherKind::ConformalTet10Gmsh)
    );
    assert_eq!(
        FemMesherKind::parse_strict("hex8"),
        Ok(FemMesherKind::VoxelHex8)
    );
    assert!(FemMesherKind::parse_strict("invalid_mesher").is_err());

    // 3. Strict FEM grid_resolution & modal num_modes validators (NEVER silently clamp 1 -> 4!)
    assert_eq!(validate_opt_fem_grid_resolution(None), Ok(4));
    assert_eq!(validate_fem_grid_resolution(4), Ok(4));
    assert_eq!(validate_fem_grid_resolution(24), Ok(24));
    for bad_res in [0usize, 1, 2, 3, 25, 100] {
        assert!(
            validate_fem_grid_resolution(bad_res).is_err(),
            "grid_resolution={bad_res} must fail closed"
        );
        assert!(validate_opt_fem_grid_resolution(Some(bad_res)).is_err());
    }

    assert_eq!(validate_opt_modal_num_modes(None), Ok(4));
    assert_eq!(validate_modal_num_modes(1), Ok(1));
    assert_eq!(validate_modal_num_modes(6), Ok(6));
    for bad_n in [0usize, 7, 50] {
        assert!(
            validate_modal_num_modes(bad_n).is_err(),
            "num_modes={bad_n} must fail closed"
        );
        assert!(validate_opt_modal_num_modes(Some(bad_n)).is_err());
    }

    // 4. Strict Campbell RPM validator
    let ok_def = validate_campbell_rpm_inputs(8_000.0, None).expect("defaulted max_rpm");
    assert_eq!(ok_def.operating_rpm, 8_000.0);
    assert!(ok_def.max_rpm >= 24_000.0);
    assert!(ok_def.max_rpm_was_defaulted);

    let ok_exp =
        validate_campbell_rpm_inputs(91_000.0, Some(120_000.0)).expect("explicit 91k/120k");
    assert!(!ok_exp.max_rpm_was_defaulted);

    assert!(validate_campbell_rpm_inputs(0.0, None).is_err());
    assert!(validate_campbell_rpm_inputs(-500.0, None).is_err());
    assert!(validate_campbell_rpm_inputs(f64::NAN, None).is_err());
    assert!(validate_campbell_rpm_inputs(f64::INFINITY, None).is_err());
    assert!(validate_campbell_rpm_inputs(1.0e9, None).is_err());
    assert!(validate_campbell_rpm_inputs(10_000.0, Some(5_000.0)).is_err());
    assert!(validate_campbell_rpm_inputs(10_000.0, Some(2.5e9)).is_err());

    // 5. Shared DFM Blocking Verdict strictly decoupled from advisory score 85 / grade B
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.2);
    let solid = out.solid.as_ref().expect("dn110 solid");
    let wt = analyze_wall_thickness_with_brep(solid, &out.mesh, 4.0);
    assert_eq!(wt.status, WallThicknessStatus::Fail);
    assert!(wt.min_thickness_mm < 4.0);

    let dfm =
        DfmVerdictSummary::evaluate_with_wall_thickness(85, Some(&wt), Vec::new(), Vec::new(), 1);
    assert_eq!(dfm.overall_verdict, OverallEngineeringVerdict::Fail);
    assert!(!dfm.passed);
    assert!(dfm.blocking_failed);
    assert!(!dfm.blocking_reasons.is_empty());
    assert_eq!(dfm.advisory_score, 85);
    assert_eq!(dfm.advisory_grade, "B");
    assert!(dfm.score_is_advisory_only);
}
