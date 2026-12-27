//! Fastener Specification Provenance & Release-Gate Safety Lab (Priority 3A).
//!
//! Verifies elimination of silent release-grade fastener promotion from unthreaded nominal hole
//! diameters (`tolerance_scan.rs`):
//! 1. Real part reproduction (`examples/futterkoerper_toplus_mini_65_ap140_10000747.hcad`, READ-ONLY):
//!    Feature `F24` (`AP140_Spindellochkreis_LK104_8_6xM10_Kern`, plain `CircularHolePattern`,
//!    `Ø8.5 mm` 6× on `LK Ø104.8 mm`, an `M10×1.5` DIN 336 tap-drill diameter) was silently
//!    misclassified in Baseline `c216464` as `"M8 12.9"` (`21,000 N` preload).
//!    Candidate classifies it explicitly as `UNKNOWN / Exploratory`, lists `M10×1.5 tap-drill`
//!    and `M8` clearance ambiguity, sets `release_grade_fastener_verified = false`, and BLOCKS
//!    release approval fail-closed (`FASTENER_SPEC_UNVERIFIED` + `AMBIGUOUS_HOLE_DIAMETER`).
//! 2. Complete M8 / M10 / M12 nominal-bore ambiguity matrix (`Ø6.8`, `Ø7.0`, `Ø8.5`, `Ø9.0`,
//!    `Ø10.2`, `Ø11.0`, non-standard, legacy JSON without provenance).
//! 3. Explicit verified ISO 898-1 / VDI 2230 `M10 12.9` & `M8 12.9` specifications with thread,
//!    strength class, and interface role PASS cleanly while tampered/inconsistent specs fail closed.

use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::tolerance_scan::{
    classify_nominal_hole_diameter_mm, compute_vdi2230_verified_preload_n,
    default_chuck_tolerance_specs, export_calculix_inp, export_release_grade_calculix_inp,
    infer_scan_params_from_assembly, infer_scan_params_from_part, parse_generated_ccx_b31_deck,
    run_assembly_tolerance_scan, run_release_grade_tolerance_scan, validate_load_case_against_part,
    validate_tolerance_scan_release_readiness, BoltGeometryBinding, BoltPreloadSpec,
    CalculixExportConfig, FastenerSpecProvenance, LoadContractStatus, PlacementMatchKind,
    ScanLoadCase, AMBIGUOUS_HOLE_DIAMETER_CODE, FASTENER_SPEC_INCONSISTENT_CODE,
    FASTENER_SPEC_MISSING_CODE, FASTENER_SPEC_UNVERIFIED_CODE, LOAD_CONTRACT_DEMO_DEFAULT_CODE,
    LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE, LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE,
    LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE, MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND,
    UNVERIFIED_EXPLORATORY_SCREENING_PRELOAD_N,
};
use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
use std::path::PathBuf;

fn make_part_with_hole_pattern(
    name: &str,
    bolt_circle_dia_mm: f64,
    hole_dia_mm: f64,
    count: u32,
) -> PartDocument {
    let mut doc = PartDocument::empty(name);
    doc.push_feature(
        format!("HoleCircle_{count}xD{hole_dia_mm}_LK{bolt_circle_dia_mm}"),
        FeatureKind::CircularHolePattern {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            bolt_circle_dia_mm,
            hole_dia_mm,
            count,
            start_angle_deg: 0.0,
            depth_mm: 20.0,
            through_all: false,
        },
    );
    doc
}

#[test]
fn test_01_real_10000747_f24_stops_silent_m8_promotion_and_blocks_release() {
    let part_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/futterkoerper_toplus_mini_65_ap140_10000747.hcad");
    assert!(
        part_path.is_file(),
        "Required real part fixture missing at {}",
        part_path.display()
    );
    let part = PartDocument::load_from_file(&part_path).expect("load real 10000747.hcad");

    // Verify F24 geometry directly (read-only check; never modifies examples/*)
    let f24 = part
        .features
        .iter()
        .find(|f| f.id == 24)
        .expect("Feature F24 in 10000747.hcad");
    assert_eq!(f24.name, "AP140_Spindellochkreis_LK104_8_6xM10_Kern");
    if let FeatureKind::CircularHolePattern {
        bolt_circle_dia_mm,
        hole_dia_mm,
        count,
        ..
    } = f24.kind
    {
        assert!((bolt_circle_dia_mm - 104.8).abs() < 1e-6);
        assert!((hole_dia_mm - 8.5).abs() < 1e-6);
        assert_eq!(count, 6);
    } else {
        panic!("Expected F24 to be CircularHolePattern, got {:?}", f24.kind);
    }

    // 1. Part-level inference (`infer_scan_params_from_part`)
    let (lc_part, specs_part) = infer_scan_params_from_part(&part);
    assert_eq!(lc_part.bolts.len(), 1);
    let b0 = &lc_part.bolts[0];
    assert_eq!(b0.bolt_count, 6);
    assert!((b0.bolt_circle_dia_mm - 104.8).abs() < 1e-6);

    // Baseline c216464 silently promoted F24 (Ø8.5 mm) -> "M8 12.9" with 21,000 N!
    // Candidate MUST NEVER promote it to M8 12.9 or 21 kN (or M10 12.9 / 32 kN)!
    assert_ne!(
        b0.bolt_size_label, "M8 12.9",
        "Regression: Ø8.5 mm F24 must NEVER be silently promoted to M8 12.9"
    );
    assert!(
        (b0.preload_per_bolt_n - 21_000.0).abs() > 1_000.0,
        "Regression: Ø8.5 mm F24 must NEVER receive silent 21,000 N M8 12.9 preload"
    );
    assert_eq!(
        b0.preload_per_bolt_n,
        UNVERIFIED_EXPLORATORY_SCREENING_PRELOAD_N
    );
    assert!(
        b0.bolt_size_label.starts_with("UNKNOWN (Ø8.5 mm"),
        "Expected explicit UNKNOWN (Ø8.5 mm ...) label, got '{}'",
        b0.bolt_size_label
    );
    assert!(
        b0.bolt_size_label.contains("M10×1.5 tap-drill"),
        "Expected M10×1.5 tap-drill ambiguity in label, got '{}'",
        b0.bolt_size_label
    );
    assert!(!b0.is_release_grade_verified());

    match &b0.provenance {
        FastenerSpecProvenance::UnknownExploratory {
            nominal_hole_dia_mm,
            candidate_interpretations,
            reason,
        } => {
            assert!((*nominal_hole_dia_mm - 8.5).abs() < 1e-9);
            assert!(
                candidate_interpretations
                    .iter()
                    .any(|c| c.contains("M10×1.5")
                        && c.contains("tap-drill")
                        && c.contains("8.50")),
                "Must list M10×1.5 DIN 336 tap-drill Ø8.50 mm: {candidate_interpretations:?}"
            );
            assert!(
                candidate_interpretations
                    .iter()
                    .any(|c| c.contains("M8") && c.contains("clearance")),
                "Must list M8 ISO 273 clearance ambiguity: {candidate_interpretations:?}"
            );
            assert!(
                reason.contains("8.50") && reason.contains("release-grade"),
                "Reason must explain Ø8.50 mm ambiguity: {reason}"
            );
        }
        other => panic!("Expected UnknownExploratory provenance for F24, got {other:?}"),
    }

    // Fail-closed release gate MUST BLOCK F24 with FASTENER_SPEC_UNVERIFIED + AMBIGUOUS_HOLE_DIAMETER
    let gate_errs = validate_tolerance_scan_release_readiness(&lc_part)
        .expect_err("Unverified F24 Ø8.5 mm bore MUST fail closed at release gate");
    assert!(
        gate_errs
            .iter()
            .any(|e| e.contains(FASTENER_SPEC_UNVERIFIED_CODE)
                && e.contains(AMBIGUOUS_HOLE_DIAMETER_CODE)),
        "Expected FASTENER_SPEC_UNVERIFIED + AMBIGUOUS_HOLE_DIAMETER diagnostics, got {gate_errs:?}"
    );
    let release_err = run_release_grade_tolerance_scan(&part.name, &lc_part, &specs_part, 64)
        .expect_err("run_release_grade_tolerance_scan MUST block F24 fail-closed");
    assert_eq!(release_err, gate_errs);

    // Exploratory scan still runs cleanly for screening, but marks report unverified with diagnostics
    let exploratory_rep = run_assembly_tolerance_scan(&part.name, &lc_part, &specs_part, 64);
    assert!(!exploratory_rep.release_grade_fastener_verified);
    assert!(
        exploratory_rep
            .fastener_spec_diagnostics
            .iter()
            .any(|d| d.contains(FASTENER_SPEC_UNVERIFIED_CODE)
                && d.contains(AMBIGUOUS_HOLE_DIAMETER_CODE)),
        "Exploratory report must carry fastener_spec_diagnostics: {:?}",
        exploratory_rep.fastener_spec_diagnostics
    );

    // 2. Assembly-level inference on real `hainbuch_toplus_mini_65_ap140_10000747.hcasm`
    let asm_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/hainbuch_toplus_mini_65_ap140_10000747.hcasm");
    assert!(asm_path.is_file(), "Missing {}", asm_path.display());
    let asm = AssemblyDocument::load_from_file(&asm_path).expect("load real 10000747.hcasm");
    let (lc_asm, specs_asm) = infer_scan_params_from_assembly(&asm, None);
    assert_eq!(lc_asm.bolts[0].bolt_count, 6);
    assert!((lc_asm.bolts[0].bolt_circle_dia_mm - 104.8).abs() < 1e-6);
    assert!(lc_asm.bolts[0]
        .bolt_size_label
        .starts_with("UNKNOWN (Ø8.5 mm"));
    assert!(validate_tolerance_scan_release_readiness(&lc_asm).is_err());
    let asm_rep = run_assembly_tolerance_scan(&asm.name, &lc_asm, &specs_asm, 64);
    assert!(!asm_rep.release_grade_fastener_verified);

    // 3. CalculiX export on unverified F24 load case MUST log FASTENER_SPEC_UNVERIFIED warning
    let tmp_inp = std::env::temp_dir().join(format!(
        "hainbuch_f24_unverified_warn_{}.inp",
        std::process::id()
    ));
    let flange = PartDocument::sample_hainbuch_flange();
    let ccx_cfg = CalculixExportConfig {
        grid_resolution: 4,
        ..CalculixExportConfig::default()
    };
    let ccx_rep =
        export_calculix_inp(&flange, &lc_part, &ccx_cfg, &tmp_inp).expect("exploratory ccx export");
    let _ = std::fs::remove_file(&tmp_inp);
    assert!(
        ccx_rep
            .export_warnings
            .iter()
            .any(|w| w.contains(FASTENER_SPEC_UNVERIFIED_CODE)),
        "CalculiX export with unverified F24 bolts must record FASTENER_SPEC_UNVERIFIED warning: {:?}",
        ccx_rep.export_warnings
    );

    eprintln!(
        "[F24 CANDIDATE] label='{}' preload={:.1}N verified={} gate_diags={}",
        b0.bolt_size_label,
        b0.preload_per_bolt_n,
        exploratory_rep.release_grade_fastener_verified,
        gate_errs.len()
    );
}

#[test]
fn test_02_complete_m8_m10_ambiguous_nominal_bore_matrix() {
    // Full matrix covering M8 tap/clearance, M10 tap/clearance, and ambiguous cross-size bores
    let cases: &[(&str, f64, &[&str])] = &[
        ("M8_TapDrill_6_8", 6.8, &["M8×1.25", "tap-drill", "6.80"]),
        (
            "M8_ClearanceMed_9_0",
            9.0,
            &["M8×1.25", "medium clearance", "9.00"],
        ),
        ("M10_TapDrill_8_5", 8.5, &["M10×1.5", "tap-drill", "8.50"]),
        (
            "M10_ClearanceMed_11_0",
            11.0,
            &["M10×1.5", "medium clearance", "11.00"],
        ),
        (
            "Ambiguous_7_0_M6Clear_vs_M8Tap",
            7.0,
            &["M6×1.0", "M8×1.25"],
        ),
        (
            "Ambiguous_10_2_M12Tap_vs_M10Clear",
            10.2,
            &["M12×1.75", "tap-drill", "M10×1.5"],
        ),
    ];

    for &(case_name, hole_d, expected_tokens) in cases {
        let part = make_part_with_hole_pattern(case_name, 104.8, hole_d, 6);
        let (lc, specs) = infer_scan_params_from_part(&part);
        let b0 = &lc.bolts[0];

        // NEVER silently promoted to any release-grade "M* 12.9" string!
        assert!(
            b0.bolt_size_label.starts_with("UNKNOWN ("),
            "{case_name} (Ø{hole_d} mm): must classify as UNKNOWN, got '{}'",
            b0.bolt_size_label
        );
        assert_eq!(
            b0.preload_per_bolt_n, UNVERIFIED_EXPLORATORY_SCREENING_PRELOAD_N,
            "{case_name}: must not silently promote preload"
        );
        assert!(!b0.is_release_grade_verified());

        match &b0.provenance {
            FastenerSpecProvenance::UnknownExploratory {
                nominal_hole_dia_mm,
                candidate_interpretations,
                ..
            } => {
                assert!((*nominal_hole_dia_mm - hole_d).abs() < 1e-9);
                let joined = candidate_interpretations.join(" | ");
                for token in expected_tokens {
                    assert!(
                        joined.contains(token),
                        "{case_name} (Ø{hole_d} mm): missing expected candidate token '{token}' in [{joined}]"
                    );
                }
            }
            other => panic!("{case_name}: expected UnknownExploratory, got {other:?}"),
        }

        // Release gate MUST fail closed on EVERY plain nominal bore
        let errs = validate_tolerance_scan_release_readiness(&lc)
            .expect_err(&format!("{case_name}: must fail closed"));
        assert!(
            errs.iter()
                .any(|e| e.contains(FASTENER_SPEC_UNVERIFIED_CODE)
                    && e.contains(AMBIGUOUS_HOLE_DIAMETER_CODE)),
            "{case_name}: unexpected diagnostics {errs:?}"
        );
        assert!(run_release_grade_tolerance_scan(case_name, &lc, &specs, 32).is_err());

        // Assembly path MUST match part path identically
        let mut asm = AssemblyDocument::empty(case_name);
        asm.add_part_component(
            case_name,
            "C1",
            part,
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            true,
            [0.7, 0.7, 0.7],
        );
        let (lc_asm, _) = infer_scan_params_from_assembly(&asm, None);
        assert_eq!(lc_asm.bolts[0].bolt_size_label, b0.bolt_size_label);
        assert!(validate_tolerance_scan_release_readiness(&lc_asm).is_err());

        eprintln!(
            "[BORE MATRIX] {case_name} (Ø{hole_d:.1} mm) -> '{}'",
            b0.bolt_size_label
        );
    }

    // Non-standard & invalid bores must also classify fail-closed as UnknownExploratory
    for &bad_d in &[0.0, -5.0, f64::NAN, f64::INFINITY, 19.7] {
        let prov = classify_nominal_hole_diameter_mm(bad_d);
        assert!(
            matches!(prov, FastenerSpecProvenance::UnknownExploratory { .. }),
            "Ø{bad_d} must classify as UnknownExploratory, got {prov:?}"
        );
    }

    // Legacy JSON without `provenance` field MUST deserialize fail-closed to UnknownExploratory!
    let legacy_json = r#"{
        "name": "LegacyFlange",
        "bolt_count": 6,
        "bolt_size_label": "M8 12.9",
        "bolt_circle_dia_mm": 104.8,
        "preload_per_bolt_n": 21000.0,
        "bolt_stiffness_n_per_mm": 450000.0,
        "flange_stiffness_n_per_mm": 1800000.0
    }"#;
    let legacy_bolt: BoltPreloadSpec =
        serde_json::from_str(legacy_json).expect("deserialize legacy BoltPreloadSpec");
    assert!(
        matches!(
            legacy_bolt.provenance,
            FastenerSpecProvenance::UnknownExploratory { .. }
        ),
        "Legacy BoltPreloadSpec JSON without provenance MUST deserialize fail-closed as UnknownExploratory"
    );
    let legacy_lc = ScanLoadCase {
        bolts: vec![legacy_bolt],
        ..ScanLoadCase::default()
    };
    let legacy_errs = validate_tolerance_scan_release_readiness(&legacy_lc)
        .expect_err("Legacy BoltPreloadSpec without provenance MUST block release");
    assert!(legacy_errs
        .iter()
        .any(|e| e.contains(FASTENER_SPEC_UNVERIFIED_CODE)));
}

#[test]
fn test_03_explicit_verified_m10_and_m8_12_9_pass_and_tampering_blocks() {
    // 1. Verify VDI 2230 ISO 898-1 physics across M8/M10 & classes 8.8/10.9/12.9
    let m10_129 = compute_vdi2230_verified_preload_n("M10", "12.9").expect("M10 12.9");
    let m10_109 = compute_vdi2230_verified_preload_n("M10", "10.9").expect("M10 10.9");
    let m10_88 = compute_vdi2230_verified_preload_n("M10", "8.8").expect("M10 8.8");
    let m8_129 = compute_vdi2230_verified_preload_n("M8", "12.9").expect("M8 12.9");

    // ISO 898-1 stress areas: M10 = 58.0 mm^2, M8 = 36.6 mm^2
    assert!((m10_129.stress_area_mm2 - 58.0).abs() < 0.2);
    assert!((m8_129.stress_area_mm2 - 36.6).abs() < 0.2);
    // VDI 2230 Table A7 F_M,zul (mu_G=0.12, nu=0.90): M10 12.9 ~44.3 kN, M8 12.9 ~27.9 kN
    assert!((m10_129.max_permissible_preload_n - 44_300.0).abs() < 500.0);
    assert!((m8_129.max_permissible_preload_n - 27_900.0).abs() < 500.0);
    // VDI 2230 F_M,min (alpha_A = 1.4): M10 12.9 ~31.7 kN vs M8 12.9 ~20.0 kN (+58.6%!)
    assert!(m10_129.min_assembly_preload_n > m10_109.min_assembly_preload_n);
    assert!(m10_109.min_assembly_preload_n > m10_88.min_assembly_preload_n);
    assert!(m10_129.min_assembly_preload_n > m8_129.min_assembly_preload_n * 1.55);

    // Reject invalid threads / pipe threads / unsupported strength classes
    assert!(compute_vdi2230_verified_preload_n("G1/4", "12.9").is_err());
    assert!(compute_vdi2230_verified_preload_n("M99", "12.9").is_err());
    assert!(compute_vdi2230_verified_preload_n("M10", "4.6").is_err());

    // 2. Unbound explicit_verified & synthetic ScanLoadCase::default() MUST fail closed until
    //    both BoltGeometryBinding and VerifiedOperatingEnvelope are explicitly supplied.
    let unbound_m10 = BoltPreloadSpec::explicit_verified(
        "AP140_SpindleFlange_6xM10_12.9",
        6,
        104.8,
        "M10",
        "12.9",
        "AP140_SpindleMountingFlange",
        1_800_000.0,
    )
    .expect("verified M10 12.9");
    assert!(
        !unbound_m10.is_release_grade_verified(),
        "Unbound explicit_verified without BoltGeometryBinding must NOT pass release-grade verification"
    );
    let unbound_errs = validate_tolerance_scan_release_readiness(&ScanLoadCase {
        bolts: vec![unbound_m10.clone()],
        ..ScanLoadCase::default()
    })
    .expect_err("Unbound bolt + SyntheticDemoDefault load case must fail closed");
    assert!(unbound_errs
        .iter()
        .any(|e| e.contains(LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE)));
    assert!(unbound_errs
        .iter()
        .any(|e| e.contains(LOAD_CONTRACT_DEMO_DEFAULT_CODE)));

    // 2b. Properly CAD-geometry-bound M10 12.9 & M8 12.9 specs with VerifiedOperatingEnvelope PASS cleanly
    let flange = PartDocument::sample_hainbuch_flange();
    let lochkreis_fid = flange
        .features
        .iter()
        .find(|f| matches!(f.kind, FeatureKind::CircularHolePattern { .. }))
        .expect("Lochkreis1 in sample_hainbuch_flange")
        .id;
    let flange_binding =
        BoltGeometryBinding::from_part_hole_pattern(&flange, lochkreis_fid, 18.0, 18.0, 2.0, 2.5)
            .expect("derive CAD BoltGeometryBinding from sample_hainbuch_flange Lochkreis1");

    let bolt_m10 = BoltPreloadSpec::explicit_verified_bound(
        "DN110_SpindleFlange_6xM10_12.9",
        6,
        88.0,
        "M10",
        "12.9",
        "DN110_SpindleMountingFlange",
        1_800_000.0,
        flange_binding,
    )
    .expect("bound verified M10 12.9");

    let ap140_binding_m10 = BoltGeometryBinding {
        cad_feature_id: None,
        cad_interface_id: "AP140_SpindleFlange_LK104_8_6xM10".into(),
        verified_hole_count: 6,
        verified_bolt_circle_dia_mm: 104.8,
        verified_hole_dia_mm: 8.5,
        flange_plane_y_mm: 22.0,
        clamped_length_mm: 24.0,
        flange_outer_radius_mm: 82.5,
        flange_inner_radius_mm: 25.0,
        max_radial_snap_tolerance_mm: 2.5,
        max_axial_snap_tolerance_mm: 2.5,
        bolt_youngs_modulus_mpa: 210_000.0,
    };
    let ap140_binding_m8 = BoltGeometryBinding {
        cad_feature_id: None,
        cad_interface_id: "AP140_FrontEndstop_LK112_6xM8".into(),
        verified_hole_count: 6,
        verified_bolt_circle_dia_mm: 112.0,
        verified_hole_dia_mm: 8.4,
        flange_plane_y_mm: 22.0,
        clamped_length_mm: 20.0,
        flange_outer_radius_mm: 82.5,
        flange_inner_radius_mm: 25.0,
        max_radial_snap_tolerance_mm: 2.5,
        max_axial_snap_tolerance_mm: 2.5,
        bolt_youngs_modulus_mpa: 210_000.0,
    };
    let bolt_ap140_m10 = BoltPreloadSpec::explicit_verified_bound(
        "AP140_SpindleFlange_6xM10_12.9",
        6,
        104.8,
        "M10",
        "12.9",
        "AP140_SpindleMountingFlange",
        1_800_000.0,
        ap140_binding_m10,
    )
    .expect("bound AP140 M10 12.9");
    let bolt_m8 = BoltPreloadSpec::explicit_verified_bound(
        "FrontEndstop_6xM8_12.9",
        6,
        112.0,
        "M8",
        "12.9",
        "FrontEndstopFlange",
        1_500_000.0,
        ap140_binding_m8,
    )
    .expect("bound verified M8 12.9");
    assert!(bolt_m10.is_release_grade_verified());
    assert!(bolt_ap140_m10.is_release_grade_verified());
    assert!(bolt_m8.is_release_grade_verified());
    assert_eq!(bolt_m10.bolt_size_label, "M10 12.9");
    assert_eq!(bolt_m8.bolt_size_label, "M8 12.9");

    let lc_verified = ScanLoadCase {
        bolts: vec![bolt_ap140_m10.clone(), bolt_m8.clone()],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_AP140_VERIFIED_01", "VDI-2230-ISO898-1-AP140")
    .expect("verified operating envelope");
    assert!(validate_tolerance_scan_release_readiness(&lc_verified).is_ok());
    let specs = default_chuck_tolerance_specs();
    let rep_ok = run_release_grade_tolerance_scan("Verified_AP140_Joint", &lc_verified, &specs, 64)
        .expect(
            "explicit verified bound M10 12.9 + M8 12.9 MUST pass release-grade tolerance scan",
        );
    assert!(rep_ok.release_grade_fastener_verified);
    assert!(rep_ok.fastener_spec_diagnostics.is_empty());
    assert_eq!(rep_ok.load_contract.status, LoadContractStatus::ExactMatch);
    assert!(rep_ok.load_contract.exact_load_spec_match);
    assert_eq!(
        rep_ok.load_contract.placement_match,
        PlacementMatchKind::ExactCoincident
    );
    assert!(rep_ok.load_contract.is_release_grade_ready());

    // AP140 bolts (LK 104.8 & LK 112.0) MUST be blocked fail-closed when applied to the smaller Ø110 mm flange!
    let mismatch_part_errs = validate_load_case_against_part(&flange, &lc_verified).expect_err(
        "LK 104.8 / 112.0 bolts must fail closed against Ø110 mm sample_hainbuch_flange",
    );
    assert!(
        mismatch_part_errs
            .iter()
            .any(|e| e.contains(LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE)
                || e.contains(LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE)),
        "Expected radial/geometry envelope error, got {mismatch_part_errs:?}"
    );

    // Release-grade CalculiX export on geometry-matched DN110 flange emits ZERO warnings & exact parsed B31 match
    let lc_flange_verified = ScanLoadCase {
        bolts: vec![bolt_m10.clone()],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_DN110_VERIFIED_01", "VDI-2230-ISO898-1-DN110")
    .expect("verified DN110 envelope");
    let tmp_inp = std::env::temp_dir().join(format!(
        "hainbuch_verified_m10_clean_{}.inp",
        std::process::id()
    ));
    let ccx_cfg = CalculixExportConfig {
        grid_resolution: 6,
        ..CalculixExportConfig::default()
    };
    let ccx_rep =
        export_release_grade_calculix_inp(&flange, &lc_flange_verified, &ccx_cfg, &tmp_inp)
            .expect("release-grade verified DN110 export");
    let inp_txt = std::fs::read_to_string(&tmp_inp).expect("read verified .inp");
    let _ = std::fs::remove_file(&tmp_inp);
    assert_eq!(
        ccx_rep.load_contract.status,
        LoadContractStatus::ExactLoadWithinPlacementTolerance
    );
    assert!(ccx_rep.load_contract.exact_load_spec_match);
    assert_eq!(
        ccx_rep.load_contract.placement_match,
        PlacementMatchKind::BoundedHoleRimSnap
    );
    assert!(ccx_rep.load_contract.is_release_grade_ready());
    assert_eq!(ccx_rep.load_contract.placement_audits.len(), 1);
    assert!(ccx_rep.load_contract.placement_audits[0].cad_hole_rim_verified);
    assert!(
        ccx_rep.load_contract.placement_audits[0].relative_bending_lever_arm_bound
            <= MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND
    );
    assert!(
        ccx_rep.export_warnings.is_empty(),
        "Explicit verified bound bolts should emit zero export_warnings, got {:?}",
        ccx_rep.export_warnings
    );
    let parsed_deck = parse_generated_ccx_b31_deck(&inp_txt);
    assert_eq!(parsed_deck.b31_element_count, 12);
    assert_eq!(parsed_deck.pretension_section_count, 6);
    assert_eq!(parsed_deck.step1_pretension_cload_count, 6);

    // 3. Negative tamper / inconsistency fail-closed traps
    // (a) Empty bolts
    let empty_lc = ScanLoadCase {
        bolts: Vec::new(),
        ..lc_verified.clone()
    };
    let empty_errs = validate_tolerance_scan_release_readiness(&empty_lc).expect_err("empty bolts");
    assert!(empty_errs
        .iter()
        .any(|e| e.contains(FASTENER_SPEC_MISSING_CODE)));

    // (b) Missing interface_role
    assert!(BoltPreloadSpec::explicit_verified(
        "NoRole",
        6,
        104.8,
        "M10",
        "12.9",
        "   ",
        1_800_000.0
    )
    .is_err());

    // (c) Label/provenance spoofing (M8 label stamped over M10 provenance)
    let mut spoof_label = bolt_m10.clone();
    spoof_label.bolt_size_label = "M8 12.9".into();
    let spoof_errs = validate_tolerance_scan_release_readiness(&ScanLoadCase {
        bolts: vec![spoof_label],
        ..lc_verified.clone()
    })
    .expect_err("spoofed label must fail closed");
    assert!(spoof_errs
        .iter()
        .any(|e| e.contains(FASTENER_SPEC_INCONSISTENT_CODE)));

    // (d) Pitch mismatch
    let mut bad_pitch = bolt_m10.clone();
    bad_pitch.provenance = FastenerSpecProvenance::ExplicitVerified {
        thread_designation: "M10".into(),
        pitch_mm: 1.0, // coarse M10 is 1.5 mm, not 1.0 mm!
        strength_class: "12.9".into(),
        interface_role: "AP140_SpindleMountingFlange".into(),
    };
    assert!(validate_tolerance_scan_release_readiness(&ScanLoadCase {
        bolts: vec![bad_pitch],
        ..lc_verified.clone()
    })
    .is_err());

    // (e) Out-of-envelope preload (e.g. 90 kN > 1.05 * 44.3 kN for M10 12.9)
    let mut over_preload = bolt_m10.clone();
    over_preload.preload_per_bolt_n = 90_000.0;
    assert!(validate_tolerance_scan_release_readiness(&ScanLoadCase {
        bolts: vec![over_preload],
        ..lc_verified.clone()
    })
    .is_err());

    // (f) Mixed rings: 1 verified + 1 UnknownExploratory MUST fail closed!
    let mixed_lc = ScanLoadCase {
        bolts: vec![
            bolt_m10.clone(),
            BoltPreloadSpec::unknown_from_nominal_hole("UnverifiedRing", 6, 104.8, 8.5),
        ],
        ..lc_verified.clone()
    };
    let mixed_errs = validate_tolerance_scan_release_readiness(&mixed_lc)
        .expect_err("mixed verified + unverified ring must block release");
    assert!(mixed_errs
        .iter()
        .any(|e| e.contains(FASTENER_SPEC_UNVERIFIED_CODE)));

    // (g) Incompatible CAD hole diameter in binding (M10 bound to Ø18.0 mm bore) MUST fail closed!
    let mut bad_hole_binding = bolt_m10.geometry_binding.clone().expect("binding present");
    bad_hole_binding.verified_hole_dia_mm = 18.0;
    assert!(
        BoltPreloadSpec::explicit_verified_bound(
            "BadHole",
            6,
            88.0,
            "M10",
            "12.9",
            "Flange",
            1_800_000.0,
            bad_hole_binding,
        )
        .is_err(),
        "M10 bound to Ø18.0 mm hole must be rejected"
    );

    // (h) Overly permissive snap tolerance (> 5% of r_bolt = 2.20 mm on r = 44 mm) MUST fail closed!
    let mut wide_snap_binding = bolt_m10.geometry_binding.clone().expect("binding present");
    wide_snap_binding.max_radial_snap_tolerance_mm = 15.0;
    let wide_snap_err = BoltPreloadSpec::explicit_verified_bound(
        "TooWideSnap",
        6,
        88.0,
        "M10",
        "12.9",
        "Flange",
        1_800_000.0,
        wide_snap_binding,
    )
    .expect_err("15.0 mm snap tolerance on r=44 mm flange must fail closed");
    assert!(
        wide_snap_err.contains(LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE),
        "Expected LOAD_CONTRACT_PLACEMENT_TOLERANCE, got: {wide_snap_err}"
    );

    eprintln!(
        "[VERIFIED VDI 2230] M10 12.9: As={:.2}mm2 F_Mzul={:.0}N F_Mmin={:.0}N | M8 12.9: As={:.2}mm2 F_Mzul={:.0}N F_Mmin={:.0}N",
        m10_129.stress_area_mm2,
        m10_129.max_permissible_preload_n,
        m10_129.min_assembly_preload_n,
        m8_129.stress_area_mm2,
        m8_129.max_permissible_preload_n,
        m8_129.min_assembly_preload_n
    );
}
