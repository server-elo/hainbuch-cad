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
    compute_modal_amplitude_mac, compute_modal_subspace_mac, compute_modal_vector_mac,
    evaluate_combined_modal_campbell_verdict, find_gmsh_binary, modal_spatial_grid_dims,
    run_fem_analysis, run_fem_analysis_for_document, run_modal_analysis_for_document,
    validate_campbell_rpm_inputs, validate_fem_grid_resolution, validate_modal_num_modes,
    validate_opt_fem_grid_resolution, validate_opt_modal_num_modes, BoundarySide, FemConfig,
    FemMesherKind, FemPhysicalValidityVerdict, FemStatus, ModalAnalysisResult,
    ModalConvergenceStatus, ModalElementType, ModalFemConfig, ModalMode, ModalModelKind,
    ModalModelProvenance, ModalVectorFieldSet, LINEAR_SMALL_DEFORMATION_RATIO_LIMIT,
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

    // 4. Legitimate DN110 operating speed 8,000 rpm stays within the reduced 1D operating envelope
    //    with explicit provenance, yet standalone `campbell_only` without 3D/physical validation
    //    MUST NOT grant `operational_release_allowed = true` (Cycle 19C7 BUG #20-CORE).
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
    assert!(cb_8k.within_reduced_1d_operating_envelope);
    assert!(!cb_8k.operational_release_allowed);
    assert_eq!(
        cb_8k.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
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

/// Analytical Euler-Bernoulli cantilever beam eigenfunction `phi_n(xi)` for `xi = x / L ∈ [0, 1]`.
fn cantilever_eb_mode_shape(beta_l: f64, xi: f64) -> f64 {
    let bx = beta_l * xi;
    let sigma = (beta_l.cosh() + beta_l.cos()) / (beta_l.sinh() + beta_l.sin());
    (bx.cosh() - bx.cos()) - sigma * (bx.sinh() - bx.sin())
}

/// Builds a synthetic 3D [`ModalVectorFieldSet`] over `[bbox_min, bbox_max]` by evaluating
/// `field_fns[m](x, y, z) -> [ux, uy, uz]` at each physical reference grid cell center.
fn build_synthetic_modal_vector_field(
    bbox_min: [f64; 3],
    bbox_max: [f64; 3],
    field_fns: &[&dyn Fn(f64, f64, f64) -> [f64; 3]],
) -> ModalVectorFieldSet {
    let grid_dims = modal_spatial_grid_dims(bbox_min, bbox_max);
    let [nx, ny, nz] = grid_dims;
    let total = nx * ny * nz;
    let step = [
        (bbox_max[0] - bbox_min[0]) / (nx as f64),
        (bbox_max[1] - bbox_min[1]) / (ny as f64),
        (bbox_max[2] - bbox_min[2]) / (nz as f64),
    ];
    let mut mode_vectors = Vec::with_capacity(field_fns.len());
    for f in field_fns {
        let mut raw = vec![[0.0_f64; 3]; total];
        let mut max_nrm = 0.0_f64;
        for iz in 0..nz {
            let pz = bbox_min[2] + (iz as f64 + 0.5) * step[2];
            for iy in 0..ny {
                let py = bbox_min[1] + (iy as f64 + 0.5) * step[1];
                for ix in 0..nx {
                    let px = bbox_min[0] + (ix as f64 + 0.5) * step[0];
                    let sidx = ix + nx * (iy + ny * iz);
                    let v = f(px, py, pz);
                    let nrm = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
                    max_nrm = max_nrm.max(nrm);
                    raw[sidx] = v;
                }
            }
        }
        let inv = if max_nrm > 1e-15 { 1.0 / max_nrm } else { 1.0 };
        mode_vectors.push(
            raw.into_iter()
                .map(|v| {
                    [
                        (v[0] * inv) as f32,
                        (v[1] * inv) as f32,
                        (v[2] * inv) as f32,
                    ]
                })
                .collect(),
        );
    }
    ModalVectorFieldSet {
        bbox_min,
        bbox_max,
        grid_dims,
        sample_valid: vec![true; total],
        mode_vectors,
        boundary_degenerate_companions: Vec::new(),
    }
}

fn build_synthetic_modal_result(
    num_elements: usize,
    num_nodes: usize,
    material: MaterialKind,
    boundary_condition: &str,
    freqs_hz: &[f64],
    amplitudes: Vec<Vec<f32>>,
    mode_shape_fields: Option<ModalVectorFieldSet>,
) -> ModalAnalysisResult {
    let modes = freqs_hz
        .iter()
        .zip(amplitudes)
        .enumerate()
        .map(|(i, (&f, vertex_amplitudes))| ModalMode {
            mode_index: i + 1,
            frequency_hz: f,
            omega_rad_s: f * std::f64::consts::TAU,
            vertex_amplitudes,
        })
        .collect();
    ModalAnalysisResult {
        status: FemStatus::Valid,
        mesher_used: "Conformal Tet10 (synthetic regression)".into(),
        num_elements,
        num_nodes,
        modes,
        elapsed_ms: 1.0,
        warnings: Vec::new(),
        integrity: None,
        numerical_eigen_converged: true,
        model_provenance: ModalModelProvenance {
            model_kind: ModalModelKind::Continuum3DFea,
            element_type: ModalElementType::Tet10,
            mesher_used: "Conformal Tet10 (synthetic regression)".into(),
            num_elements,
            num_nodes,
            grid_resolution: 8,
            boundary_condition: boundary_condition.into(),
            material_name: material.name().into(),
            youngs_modulus_mpa: material.youngs_modulus_mpa(),
            poissons_ratio: material.poissons_ratio(),
            density_g_cm3: material.density_g_cm3(),
            mass_source: "HRZ diagonal lumped mass matrix (quadratic Tet10)".into(),
            not_equivalent_to_1d_campbell: true,
            externally_physically_validated: false,
        },
        mode_shape_fields,
        ..Default::default()
    }
}

#[test]
fn task5a_linux_degenerate_doublet_and_higher_mode_vector_subspace_regression() {
    // Reproduces the exact Linux OCCT 7.8.1 / Gmsh 4.13.1 failure on the square cantilever beam:
    //   Coarse (200 Tet10 elems): [834.868816, 835.019757, 5001.505090] Hz
    //   Fine   (246 Tet10 elems): [834.153190, 834.254014, 4998.740948] Hz
    //   Analytical f1 = 835.516594 Hz
    // Legacy unsigned `|u|` MAC gave ~0.99955–0.999996 across ALL pairs, causing `fine2 -> coarse3`
    // (499.518% drift) and `fine3 -> coarse1` (83.298% drift)!
    let bbox_min = [0.0, 0.0, -5.0];
    let bbox_max = [100.0, 10.0, 5.0];
    let l_mm = 100.0_f64;
    let beta1 = 1.875_104_068_711_961_f64;
    let beta2 = 4.694_091_132_974_175_f64;

    // Coarse 1st-bending doublet rotated at 15° / 105° in (Y, Z) + 2nd bending along Y (lobe reversal)
    let tc = 15.0_f64.to_radians();
    let c_m1 = |x: f64, _y: f64, _z: f64| {
        let p = cantilever_eb_mode_shape(beta1, x / l_mm);
        [0.0, tc.cos() * p, tc.sin() * p]
    };
    let c_m2 = |x: f64, _y: f64, _z: f64| {
        let p = cantilever_eb_mode_shape(beta1, x / l_mm);
        [0.0, -tc.sin() * p, tc.cos() * p]
    };
    let c_m3 = |x: f64, _y: f64, _z: f64| {
        let p = cantilever_eb_mode_shape(beta2, x / l_mm);
        [0.0, p, 0.0]
    };

    // Fine 1st-bending doublet arbitrarily rotated by +45° (60° / 150° -> raw pairwise vector MAC = 0.50!)
    // plus 2nd bending with flipped global eigenvector sign (`-phi_2(x)` -> sign-invariant MAC = 1.0).
    let tf = 60.0_f64.to_radians();
    let f_m1 = |x: f64, _y: f64, _z: f64| {
        let p = cantilever_eb_mode_shape(beta1, x / l_mm);
        [0.0, tf.cos() * p, tf.sin() * p]
    };
    let f_m2 = |x: f64, _y: f64, _z: f64| {
        let p = cantilever_eb_mode_shape(beta1, x / l_mm);
        [0.0, -tf.sin() * p, tf.cos() * p]
    };
    let f_m3 = |x: f64, _y: f64, _z: f64| {
        let p = cantilever_eb_mode_shape(beta2, x / l_mm);
        [0.0, -p, 0.0]
    };

    let vf_coarse = build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&c_m1, &c_m2, &c_m3]);
    let vf_fine = build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&f_m1, &f_m2, &f_m3]);

    // Verify signed 3D vector MAC genuinely separates 1st bending from 2nd bending (< 0.05)
    // while canonical subspace MAC scores the 45°-rotated 1st-bending doublet > 0.999!
    let cross_1_vs_2 =
        compute_modal_vector_mac(&vf_coarse.mode_vectors[0], &vf_fine.mode_vectors[2], None)
            .expect("1st vs 2nd bending vector MAC");
    assert!(
        cross_1_vs_2 < 0.05,
        "Signed 3D vector MAC must separate 1st vs 2nd bending, got {cross_1_vs_2:.4}"
    );
    let raw_rot45 =
        compute_modal_vector_mac(&vf_coarse.mode_vectors[0], &vf_fine.mode_vectors[0], None)
            .expect("45deg rotated raw vector MAC");
    assert!(
        (raw_rot45 - 0.5).abs() < 0.02,
        "45°-rotated single-mode raw MAC should be ~0.50, got {raw_rot45:.4}"
    );
    let sub_doublet = compute_modal_subspace_mac(
        &[&vf_coarse.mode_vectors[0], &vf_coarse.mode_vectors[1]],
        &[&vf_fine.mode_vectors[0], &vf_fine.mode_vectors[1]],
        None,
    )
    .expect("degenerate doublet subspace MAC");
    assert!(
        sub_doublet > 0.999,
        "Invariant subspace MAC for 45°-rotated 1st-bending doublet must be ~1.0, got {sub_doublet:.5}"
    );

    // Deliberately inject deceptive unsigned `|u|` scalar amplitudes that mimic the Linux box-corner
    // failure (where `fine2` has slightly higher unsigned MAC with `coarse3` than with `coarse2`!).
    let amp_c1 = vec![0.0, 0.0, 0.0, 0.0, 0.998, 1.000, 0.999, 1.000];
    let amp_c2 = vec![0.0, 0.0, 0.0, 0.0, 0.995, 0.999, 1.000, 0.996];
    let amp_c3 = vec![0.0, 0.0, 0.0, 0.0, 1.000, 1.000, 1.000, 1.000];
    let amp_f1 = vec![0.0, 0.0, 0.0, 0.0, 0.995, 0.999, 1.000, 0.996];
    let amp_f2 = vec![0.0, 0.0, 0.0, 0.0, 1.000, 1.000, 1.000, 1.000];
    let amp_f3 = vec![0.0, 0.0, 0.0, 0.0, 0.998, 1.000, 0.999, 1.000];
    // Confirm the adversarial unsigned amplitude trap really has ~0.9999+ cross-mode MAC!
    assert!(compute_modal_amplitude_mac(&amp_f2, &amp_c3).unwrap_or(0.0) > 0.9999);
    assert!(compute_modal_amplitude_mac(&amp_f3, &amp_c1).unwrap_or(0.0) > 0.9999);

    let coarse = build_synthetic_modal_result(
        200,
        520,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[834.868816, 835.019757, 5001.505090],
        vec![amp_c1, amp_c2, amp_c3],
        Some(vf_coarse),
    );
    let mut fine = build_synthetic_modal_result(
        246,
        640,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[834.153190, 834.254014, 4998.740948],
        vec![amp_f1, amp_f2, amp_f3],
        Some(vf_fine),
    );

    let ev = assess_modal_mesh_convergence(&coarse, &fine, 3.0, 0.90, Some(835.516594));
    assert_eq!(
        ev.status,
        ModalConvergenceStatus::MultiMeshConvergedWithModeTracking,
        "Exact Linux degenerate-doublet + 2nd-bending case must converge cleanly: {:?}",
        ev
    );
    assert!(ev.converged);
    assert!(
        ev.max_frequency_change_pct.is_some_and(|d| d < 0.15),
        "Expected < 0.15% drift (never 499.5% cross-group swap!), got {:?}",
        ev.max_frequency_change_pct
    );
    assert!(
        ev.min_mode_shape_correlation_mac.is_some_and(|m| m > 0.99),
        "Expected directional/subspace MAC > 0.99, got {:?}",
        ev.min_mode_shape_correlation_mac
    );
    assert_eq!(ev.tracked_modes.len(), 3);
    // Fine Modes 1 & 2 MUST match inside Coarse doublet {1, 2}; Fine Mode 3 MUST match Coarse Mode 3!
    assert!(matches!(
        ev.tracked_modes[0].matched_coarse_mode_index,
        1 | 2
    ));
    assert!(matches!(
        ev.tracked_modes[1].matched_coarse_mode_index,
        1 | 2
    ));
    assert_ne!(
        ev.tracked_modes[0].matched_coarse_mode_index,
        ev.tracked_modes[1].matched_coarse_mode_index
    );
    assert_eq!(ev.tracked_modes[2].fine_mode_index, 3);
    assert_eq!(ev.tracked_modes[2].matched_coarse_mode_index, 3);
    assert!(ev.tracked_modes[2].relative_frequency_change_pct < 0.1);

    // Also verify genuine nearby mode-crossing tracking (Y-bending and torsion swap frequency order)
    let bend_y = |x: f64, _y: f64, _z: f64| [0.0, cantilever_eb_mode_shape(beta1, x / l_mm), 0.0];
    let torsion_x = |x: f64, y: f64, z: f64| {
        let th = (0.5 * PI * x / l_mm).sin();
        let dy = y - 5.0;
        [0.0, -z * th, dy * th]
    };
    let vf_cross_c = build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&bend_y, &torsion_x]);
    let vf_cross_f = build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&torsion_x, &bend_y]);
    let cross_c = build_synthetic_modal_result(
        200,
        520,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[1000.0, 1040.0],
        vec![vec![1.0; 8], vec![1.0; 8]],
        Some(vf_cross_c),
    );
    let cross_f = build_synthetic_modal_result(
        280,
        700,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[1020.0, 1025.0],
        vec![vec![1.0; 8], vec![1.0; 8]],
        Some(vf_cross_f),
    );
    let ev_cross = assess_modal_mesh_convergence(&cross_c, &cross_f, 3.0, 0.90, None);
    assert_eq!(
        ev_cross.status,
        ModalConvergenceStatus::MultiMeshConvergedWithModeTracking,
        "Mode crossing must track swapped shapes cleanly: {:?}",
        ev_cross
    );
    assert_eq!(ev_cross.tracked_modes[0].matched_coarse_mode_index, 2);
    assert_eq!(ev_cross.tracked_modes[1].matched_coarse_mode_index, 1);

    // Attach convergence evidence to fine (synthetic unbound -> OverallEngineeringVerdict::Pass, release_bindable=false)
    fine.apply_convergence_evidence(ev);
    assert_eq!(fine.overall_verdict, OverallEngineeringVerdict::Pass);
    assert!(
        !fine.release_bindable,
        "Unbound synthetic result must remain release_bindable=false"
    );

    // Also verify boundary-truncated 2nd-bending doublet completion (Mode 3 rotated 54° in Y-Z plane
    // with Mode 4 boundary companion, matching real 3-mode square-cantilever solves across Linux/macOS)
    let a_c = 10.0_f64.to_radians();
    let a_f = 64.0_f64.to_radians(); // 54° rotation -> raw single-vector MAC = cos^2(54°) ≈ 0.345!
    let c_b2_1 = |x: f64, _y: f64, _z: f64| {
        let p = cantilever_eb_mode_shape(beta2, x / l_mm);
        [0.0, a_c.cos() * p, a_c.sin() * p]
    };
    let c_b2_2 = |x: f64, _y: f64, _z: f64| {
        let p = cantilever_eb_mode_shape(beta2, x / l_mm);
        [0.0, -a_c.sin() * p, a_c.cos() * p]
    };
    let f_b2_1 = |x: f64, _y: f64, _z: f64| {
        let p = cantilever_eb_mode_shape(beta2, x / l_mm);
        [0.0, a_f.cos() * p, a_f.sin() * p]
    };
    let f_b2_2 = |x: f64, _y: f64, _z: f64| {
        let p = cantilever_eb_mode_shape(beta2, x / l_mm);
        [0.0, -a_f.sin() * p, a_f.cos() * p]
    };
    let vf_bc_full =
        build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&c_m1, &c_m2, &c_b2_1, &c_b2_2]);
    let vf_bf_full =
        build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&f_m1, &f_m2, &f_b2_1, &f_b2_2]);
    let mut vf_bc_trunc = vf_bc_full.clone();
    let comp_c = vf_bc_trunc.mode_vectors.pop().expect("4th coarse mode");
    vf_bc_trunc
        .boundary_degenerate_companions
        .push((5001.9, comp_c));
    let mut vf_bf_trunc = vf_bf_full.clone();
    let comp_f = vf_bf_trunc.mode_vectors.pop().expect("4th fine mode");
    vf_bf_trunc
        .boundary_degenerate_companions
        .push((4999.1, comp_f));
    let trunc_c = build_synthetic_modal_result(
        204,
        540,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[834.868816, 835.019757, 5001.505090],
        vec![vec![1.0; 8]; 3],
        Some(vf_bc_trunc),
    );
    let trunc_f = build_synthetic_modal_result(
        246,
        640,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[834.153190, 834.254014, 4998.740948],
        vec![vec![1.0; 8]; 3],
        Some(vf_bf_trunc),
    );
    let ev_trunc = assess_modal_mesh_convergence(&trunc_c, &trunc_f, 3.0, 0.90, Some(835.516594));
    assert_eq!(
        ev_trunc.status,
        ModalConvergenceStatus::MultiMeshConvergedWithModeTracking,
        "Boundary-truncated 54°-rotated 2nd bending doublet must converge via canonical subspace MAC: {:?}",
        ev_trunc
    );
    assert!(ev_trunc
        .min_mode_shape_correlation_mac
        .is_some_and(|m| m > 0.99));
    assert_eq!(ev_trunc.tracked_modes[2].matched_coarse_mode_index, 3);

    // Also verify exact Hungarian assignment for > 6 modes (n = 8, zero greedy degradation)
    let beta3 = 7.854_757_438_237_613_f64;
    let m_ax1 = |x: f64, _y: f64, _z: f64| [(0.5 * PI * x / l_mm).sin(), 0.0, 0.0];
    let m_b3_y = |x: f64, _y: f64, _z: f64| [0.0, cantilever_eb_mode_shape(beta3, x / l_mm), 0.0];
    let m_b3_z = |x: f64, _y: f64, _z: f64| [0.0, 0.0, cantilever_eb_mode_shape(beta3, x / l_mm)];
    let vf_8c = build_synthetic_modal_vector_field(
        bbox_min,
        bbox_max,
        &[
            &c_m1, &c_m2, &c_b2_1, &c_b2_2, &torsion_x, &m_ax1, &m_b3_y, &m_b3_z,
        ],
    );
    // Swap modes 5 & 6 (torsion <-> axial) and rotate both doublets in fine
    let vf_8f = build_synthetic_modal_vector_field(
        bbox_min,
        bbox_max,
        &[
            &f_m1, &f_m2, &f_b2_1, &f_b2_2, &m_ax1, &torsion_x, &m_b3_z, &m_b3_y,
        ],
    );
    let res_8c = build_synthetic_modal_result(
        300,
        800,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[
            834.9, 835.0, 5001.5, 5001.9, 7350.0, 7500.0, 13800.0, 13805.0,
        ],
        vec![vec![1.0; 8]; 8],
        Some(vf_8c),
    );
    let res_8f = build_synthetic_modal_result(
        420,
        1100,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[
            834.2, 834.3, 4998.7, 4999.1, 7420.0, 7430.0, 13780.0, 13784.0,
        ],
        vec![vec![1.0; 8]; 8],
        Some(vf_8f),
    );
    let ev_8 = assess_modal_mesh_convergence(&res_8c, &res_8f, 3.0, 0.90, None);
    assert_eq!(
        ev_8.status,
        ModalConvergenceStatus::MultiMeshConvergedWithModeTracking,
        "8-mode (>6) exact Hungarian tracking with rotated doublets + mode crossing must converge: {:?}",
        ev_8
    );
    assert_eq!(ev_8.tracked_modes.len(), 8);
    assert_eq!(ev_8.tracked_modes[4].matched_coarse_mode_index, 6);
    assert_eq!(ev_8.tracked_modes[5].matched_coarse_mode_index, 5);
}

#[test]
fn task5b_equal_frequency_swapped_orthogonal_shapes_must_fail_closed() {
    // Negative control: IDENTICAL frequencies [835.0, 835.0, 5000.0] Hz, but orthogonal/swapped
    // 3D mode shapes (axial/torsional vs transverse bending, or partial doublet replacement).
    // Proves zero frequency-only cheating!
    let bbox_min = [0.0, 0.0, -5.0];
    let bbox_max = [100.0, 10.0, 5.0];
    let l_mm = 100.0_f64;
    let beta1 = 1.875_104_068_711_961_f64;
    let beta2 = 4.694_091_132_974_175_f64;

    let bend1_y = |x: f64, _y: f64, _z: f64| [0.0, cantilever_eb_mode_shape(beta1, x / l_mm), 0.0];
    let bend1_z = |x: f64, _y: f64, _z: f64| [0.0, 0.0, cantilever_eb_mode_shape(beta1, x / l_mm)];
    let bend2_y = |x: f64, _y: f64, _z: f64| [0.0, cantilever_eb_mode_shape(beta2, x / l_mm), 0.0];
    let bend2_z = |x: f64, _y: f64, _z: f64| [0.0, 0.0, cantilever_eb_mode_shape(beta2, x / l_mm)];
    let axial_x = |x: f64, _y: f64, _z: f64| [(0.5 * PI * x / l_mm).sin(), 0.0, 0.0];
    let torsion_x = |x: f64, y: f64, z: f64| {
        let th = (0.5 * PI * x / l_mm).sin();
        let dy = y - 5.0;
        [0.0, -z * th, dy * th]
    };

    let vf_coarse =
        build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&bend1_y, &bend1_z, &bend2_y]);
    let coarse = build_synthetic_modal_result(
        200,
        520,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.0, 5000.0],
        vec![vec![1.0; 8]; 3],
        Some(vf_coarse.clone()),
    );

    // 1. Fully orthogonal shapes at IDENTICAL frequencies (axial + torsion + 2nd-Z vs 1st-Y + 1st-Z + 2nd-Y)
    let vf_orth =
        build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&axial_x, &torsion_x, &bend2_z]);
    let mut fine_orth = build_synthetic_modal_result(
        260,
        680,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.0, 5000.0],
        vec![vec![1.0; 8]; 3],
        Some(vf_orth),
    );
    let ev_orth = assess_modal_mesh_convergence(&coarse, &fine_orth, 3.0, 0.80, None);
    assert_eq!(
        ev_orth.status,
        ModalConvergenceStatus::MultiMeshUnconverged,
        "Orthogonal 3D mode shapes at identical frequencies MUST fail closed: {:?}",
        ev_orth
    );
    assert!(!ev_orth.converged);
    assert!(
        ev_orth
            .min_mode_shape_correlation_mac
            .is_some_and(|m| m < 0.05),
        "Expected near-zero MAC for orthogonal shapes, got {:?}",
        ev_orth.min_mode_shape_correlation_mac
    );
    fine_orth.apply_convergence_evidence(ev_orth);
    assert_eq!(
        fine_orth.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!fine_orth.release_bindable);

    // 2. Partial doublet corruption: keep 1st-Y and 2nd-Y identical, swap ONLY 1st-Z -> axial-X
    //    at identical [835.0, 835.0, 5000.0] Hz! Subspace min principal cosine MUST collapse to 0!
    let vf_partial =
        build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&bend1_y, &axial_x, &bend2_y]);
    let mut fine_partial = build_synthetic_modal_result(
        260,
        680,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.0, 5000.0],
        vec![vec![1.0; 8]; 3],
        Some(vf_partial),
    );
    let ev_partial = assess_modal_mesh_convergence(&coarse, &fine_partial, 3.0, 0.80, None);
    assert_eq!(
        ev_partial.status,
        ModalConvergenceStatus::MultiMeshUnconverged,
        "Partial orthogonal replacement inside a degenerate doublet MUST fail closed: {:?}",
        ev_partial
    );
    assert!(!ev_partial.converged);
    assert!(ev_partial
        .min_mode_shape_correlation_mac
        .is_some_and(|m| m < 0.05));
    fine_partial.apply_convergence_evidence(ev_partial);
    assert_eq!(
        fine_partial.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!fine_partial.release_bindable);

    // 3. Rank-deficient duplicate mode vector inside doublet (bend1_y, bend1_y) MUST fail closed!
    let vf_dup =
        build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&bend1_y, &bend1_y, &bend2_y]);
    assert!(
        compute_modal_subspace_mac(
            &[&vf_coarse.mode_vectors[0], &vf_coarse.mode_vectors[1]],
            &[&vf_dup.mode_vectors[0], &vf_dup.mode_vectors[1]],
            None,
        )
        .is_none(),
        "Rank-deficient duplicate doublet vectors must be rejected by compute_modal_subspace_mac"
    );
    let fine_dup = build_synthetic_modal_result(
        260,
        680,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.0, 5000.0],
        vec![vec![1.0; 8]; 3],
        Some(vf_dup),
    );
    let ev_dup = assess_modal_mesh_convergence(&coarse, &fine_dup, 3.0, 0.80, None);
    assert_eq!(ev_dup.status, ModalConvergenceStatus::MultiMeshUnconverged);
    assert!(!ev_dup.converged);

    // 4. Orthogonal boundary-degenerate companion at Mode 3 (axial instead of 2nd-bending-Z) MUST fail closed!
    let mut vf_c_comp = vf_coarse.clone();
    let vf_b2z = build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&bend2_z]);
    let vf_ax = build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&axial_x]);
    vf_c_comp
        .boundary_degenerate_companions
        .push((5001.0, vf_b2z.mode_vectors[0].clone()));
    let mut vf_f_bad_comp = vf_coarse.clone();
    vf_f_bad_comp
        .boundary_degenerate_companions
        .push((5001.0, vf_ax.mode_vectors[0].clone()));
    let coarse_comp = build_synthetic_modal_result(
        200,
        520,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.0, 5000.0],
        vec![vec![1.0; 8]; 3],
        Some(vf_c_comp),
    );
    let fine_bad_comp = build_synthetic_modal_result(
        260,
        680,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.0, 5000.0],
        vec![vec![1.0; 8]; 3],
        Some(vf_f_bad_comp),
    );
    let ev_bad_comp = assess_modal_mesh_convergence(&coarse_comp, &fine_bad_comp, 3.0, 0.80, None);
    assert_eq!(
        ev_bad_comp.status,
        ModalConvergenceStatus::MultiMeshUnconverged,
        "Orthogonal boundary companion must fail closed: {:?}",
        ev_bad_comp
    );
    assert!(!ev_bad_comp.converged);
}

#[test]
fn task5c_missing_directional_vectors_and_provenance_mismatch_fail_closed() {
    let bbox_min = [0.0, 0.0, -5.0];
    let bbox_max = [100.0, 10.0, 5.0];
    let l_mm = 100.0_f64;
    let beta1 = 1.875_104_068_711_961_f64;
    let beta2 = 4.694_091_132_974_175_f64;

    let bend1_y = |x: f64, _y: f64, _z: f64| [0.0, cantilever_eb_mode_shape(beta1, x / l_mm), 0.0];
    let bend1_z = |x: f64, _y: f64, _z: f64| [0.0, 0.0, cantilever_eb_mode_shape(beta1, x / l_mm)];
    let bend2_y = |x: f64, _y: f64, _z: f64| [0.0, cantilever_eb_mode_shape(beta2, x / l_mm), 0.0];
    let vf_ok =
        build_synthetic_modal_vector_field(bbox_min, bbox_max, &[&bend1_y, &bend1_z, &bend2_y]);

    // 1. Scalar-only without directional 3D vector mode-shape evidence -> MUST fail closed!
    let coarse_scalar = build_synthetic_modal_result(
        200,
        520,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.1, 5000.0],
        vec![vec![0.1, 0.5, 1.0, 0.8]; 3],
        None,
    );
    let mut fine_scalar = build_synthetic_modal_result(
        260,
        680,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.1, 5000.0],
        vec![vec![0.1, 0.5, 1.0, 0.8]; 3],
        None,
    );
    let ev_scalar = assess_modal_mesh_convergence(&coarse_scalar, &fine_scalar, 3.0, 0.80, None);
    assert_eq!(
        ev_scalar.status,
        ModalConvergenceStatus::MultiMeshUnconverged,
        "Scalar-only without directional 3D vectors must fail closed: {:?}",
        ev_scalar
    );
    assert!(!ev_scalar.converged);
    assert!(ev_scalar.min_mode_shape_correlation_mac.is_none());
    assert!(ev_scalar.summary.contains("Missing directional 3D vector"));
    fine_scalar.apply_convergence_evidence(ev_scalar);
    assert_eq!(
        fine_scalar.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!fine_scalar.release_bindable);

    // 2. Material provenance mismatch (Steel 42CrMo4 vs Aluminum 6061) -> MUST fail closed!
    let coarse_steel = build_synthetic_modal_result(
        200,
        520,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.1, 5000.0],
        vec![vec![1.0; 8]; 3],
        Some(vf_ok.clone()),
    );
    let mut fine_alu = build_synthetic_modal_result(
        260,
        680,
        MaterialKind::Aluminum6061,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.1, 5000.0],
        vec![vec![1.0; 8]; 3],
        Some(vf_ok.clone()),
    );
    let ev_mat = assess_modal_mesh_convergence(&coarse_steel, &fine_alu, 3.0, 0.80, None);
    assert_eq!(
        ev_mat.status,
        ModalConvergenceStatus::MultiMeshUnconverged,
        "Material provenance mismatch must fail closed: {:?}",
        ev_mat
    );
    assert!(!ev_mat.converged);
    assert!(ev_mat.summary.contains("Material"));
    fine_alu.apply_convergence_evidence(ev_mat);
    assert_eq!(
        fine_alu.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!fine_alu.release_bindable);

    // 3. Boundary-condition provenance mismatch (LeftX vs BottomY) -> MUST fail closed!
    let mut fine_bc = build_synthetic_modal_result(
        260,
        680,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::BottomY)",
        &[835.0, 835.1, 5000.0],
        vec![vec![1.0; 8]; 3],
        Some(vf_ok.clone()),
    );
    let ev_bc = assess_modal_mesh_convergence(&coarse_steel, &fine_bc, 3.0, 0.80, None);
    assert_eq!(
        ev_bc.status,
        ModalConvergenceStatus::MultiMeshUnconverged,
        "Boundary-condition provenance mismatch must fail closed: {:?}",
        ev_bc
    );
    assert!(!ev_bc.converged);
    assert!(ev_bc.summary.contains("Boundary-condition"));
    fine_bc.apply_convergence_evidence(ev_bc);
    assert_eq!(
        fine_bc.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!fine_bc.release_bindable);

    // 4. Physical bounding-box mismatch (100x10x10 vs 200x20x20) -> MUST fail closed!
    let vf_scaled = build_synthetic_modal_vector_field(
        [0.0, 0.0, -10.0],
        [200.0, 20.0, 10.0],
        &[&bend1_y, &bend1_z, &bend2_y],
    );
    let mut fine_bbox = build_synthetic_modal_result(
        260,
        680,
        MaterialKind::AlloySteel42CrMo4,
        "RigidClamp(BoundarySide::LeftX)",
        &[835.0, 835.1, 5000.0],
        vec![vec![1.0; 8]; 3],
        Some(vf_scaled),
    );
    let ev_bbox = assess_modal_mesh_convergence(&coarse_steel, &fine_bbox, 3.0, 0.80, None);
    assert_eq!(
        ev_bbox.status,
        ModalConvergenceStatus::MultiMeshUnconverged,
        "Physical bounding-box mismatch must fail closed: {:?}",
        ev_bbox
    );
    assert!(!ev_bbox.converged);
    fine_bbox.apply_convergence_evidence(ev_bbox);
    assert_eq!(
        fine_bbox.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!fine_bbox.release_bindable);

    // 5. Real document-bound modal result: tampering mode_shape_fields MUST invalidate Schema v3 seal!
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.2);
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
    let real_modal =
        run_modal_analysis_for_document(&doc, &out, &mcfg, &ctx).expect("real DN110 modal");
    assert!(real_modal.verify_integrity());
    assert!(
        real_modal.mode_shape_fields.is_some(),
        "Real modal solve must populate directional 3D mode_shape_fields"
    );
    let mut tampered = real_modal.clone();
    if let Some(ref mut vf) = tampered.mode_shape_fields {
        if let Some(first_vec) = vf.mode_vectors.first_mut().and_then(|m| m.first_mut()) {
            first_vec[0] += 0.25;
        }
    }
    assert!(
        !tampered.verify_integrity(),
        "Post-solve tampering of mode_shape_fields must break Schema v3 cryptographic seal"
    );
}
