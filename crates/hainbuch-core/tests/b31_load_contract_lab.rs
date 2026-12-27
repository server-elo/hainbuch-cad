//! B31 CalculiX Deck & 1D Analytical Load Contract Verification Lab (Priority 1, Cycle 8).
//!
//! Verifies end-to-end elimination of silent bolt/load clamping between the 1D analytical
//! tolerance scanner and the CalculiX `B31` pre-tensioned bolt exporter, plus independent
//! verification by parsing the ACTUALLY GENERATED `.inp` deck text (`parse_generated_ccx_b31_deck`)
//! and live `ccx_2.23` execution on verified multi-ring & single-ring geometries.

use hainbuch_core::assembly::AssemblyDocument;
use hainbuch_core::tolerance_scan::{
    audit_1d_load_contract, audit_cross_solver_load_contract, compute_vdi2230_verified_preload_n,
    default_chuck_tolerance_specs, export_assembly_calculix_inp, export_calculix_inp,
    export_release_grade_assembly_calculix_inp, export_release_grade_calculix_inp,
    infer_scan_params_from_assembly, parse_generated_ccx_b31_deck, resolve_calculix_for_test,
    run_assembly_tolerance_scan, run_calculix_solver, run_release_grade_tolerance_scan,
    validate_calculix_export_release_readiness, validate_calculix_inp,
    validate_load_case_against_assembly, validate_load_case_against_part,
    validate_tolerance_scan_release_readiness, verify_parsed_ccx_b31_deck_against_load_case,
    BoltGeometryBinding, BoltPreloadSpec, CalculixExportConfig, LoadCaseProvenance,
    LoadContractAudit, LoadContractStatus, PlacementMatchKind, ScanLoadCase,
    EXACT_PLACEMENT_EPSILON_MM, FASTENER_SPEC_INCONSISTENT_CODE, FASTENER_SPEC_MISSING_CODE,
    FASTENER_SPEC_UNVERIFIED_CODE, LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE,
    LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE, LOAD_CONTRACT_DECK_MISMATCH_CODE,
    LOAD_CONTRACT_DEMO_DEFAULT_CODE, LOAD_CONTRACT_INSUFFICIENT_FLANGE_NODES_CODE,
    LOAD_CONTRACT_INVALID_INPUT_CODE, LOAD_CONTRACT_OPERATING_LOAD_CLAMPED_CODE,
    LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE, LOAD_CONTRACT_PRELOAD_MISMATCH_CODE,
    LOAD_CONTRACT_PROXY_GEOMETRY_CODE, LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE,
    LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE, LOAD_CONTRACT_UNIT_MISMATCH_CODE,
    MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND, MAX_RELEASE_MEAN_LEVER_ARM_BIAS,
    MAX_SUPPORTED_BOLTS_PER_RING,
};
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;
use std::path::PathBuf;

fn temp_inp_path(tag: &str) -> PathBuf {
    std::env::temp_dir().join(format!(
        "hainbuch_b31_contract_{tag}_{}.inp",
        std::process::id()
    ))
}

fn cleanup_ccx_artifacts(inp_path: &std::path::Path) {
    let _ = std::fs::remove_file(inp_path);
    for ext in ["frd", "dat", "sta", "cvg", "12d", "rout"] {
        let _ = std::fs::remove_file(inp_path.with_extension(ext));
    }
}

fn make_small_block(name: &str, w: f64, h: f64) -> PartDocument {
    let mut d = PartDocument::empty(name);
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, w, w, false);
    let sid = d.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    d.push_feature(
        "Ext",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: h,
            symmetric: false,
            reverse: false,
        },
    );
    d
}

/// Builds a parametric flanged cylinder with a central bore, raised clamping hub, and explicit
/// `CircularHolePattern` bolt rings. Returns `(PartDocument, Vec<hole_feature_ids>)`.
fn make_bolted_flange(
    name: &str,
    outer_dia_mm: f64,
    bore_dia_mm: f64,
    flange_h_mm: f64,
    hub_dia_mm: f64,
    hub_h_mm: f64,
    rings: &[(&str, f64, f64, u32)],
) -> (PartDocument, Vec<u32>) {
    let mut doc = PartDocument::empty(name);
    doc.material = MaterialKind::AlloySteel42CrMo4;

    let mut sk_base = Sketch2D::new();
    sk_base.add_circle(0.0, 0.0, outer_dia_mm * 0.5, false);
    let sk_base_id = doc.push_feature(
        "Sk_Flange",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_base,
        },
    );
    doc.push_feature(
        "Ext_Flange",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_base_id,
            depth_mm: flange_h_mm,
            symmetric: false,
            reverse: false,
        },
    );

    if hub_dia_mm > bore_dia_mm + 4.0 && hub_h_mm > 0.0 {
        let mut sk_hub = Sketch2D::new();
        sk_hub.add_circle(0.0, 0.0, hub_dia_mm * 0.5, false);
        let sk_hub_id = doc.push_feature(
            "Sk_Hub",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, flange_h_mm),
                plane_feature_id: None,
                sketch: sk_hub,
            },
        );
        doc.push_feature(
            "Ext_Hub",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_hub_id,
                depth_mm: hub_h_mm,
                symmetric: false,
                reverse: false,
            },
        );
    }

    if bore_dia_mm > 0.0 {
        let mut sk_bore = Sketch2D::new();
        sk_bore.add_circle(0.0, 0.0, bore_dia_mm * 0.5, false);
        let sk_bore_id = doc.push_feature(
            "Sk_Bore",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_bore,
            },
        );
        doc.push_feature(
            "Cut_Bore",
            FeatureKind::ExtrudeCut {
                sketch_id: sk_bore_id,
                depth_mm: flange_h_mm + hub_h_mm + 10.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );
    }

    let mut ring_fids = Vec::with_capacity(rings.len());
    for &(rname, bcd_mm, hole_dia_mm, count) in rings {
        let fid = doc.push_feature(
            rname,
            FeatureKind::CircularHolePattern {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                bolt_circle_dia_mm: bcd_mm,
                hole_dia_mm,
                count,
                start_angle_deg: 0.0,
                depth_mm: flange_h_mm + 4.0,
                through_all: true,
            },
        );
        ring_fids.push(fid);
    }
    (doc, ring_fids)
}

#[test]
fn test_01_thirteen_bolts_no_silent_clamp_and_cad_binding_gate() {
    // 1. Positive 13-bolt CAD part: NO silent clamping to 12! Both 1D and parsed .inp deck have 13 bolts.
    let (flange13, fids) = make_bolted_flange(
        "Flange_13xM10_LK120",
        180.0,
        40.0,
        24.0,
        76.0,
        28.0,
        &[("Ring_13xM10_LK120", 120.0, 10.5, 13)],
    );
    let binding13 =
        BoltGeometryBinding::from_part_hole_pattern(&flange13, fids[0], 24.0, 24.0, 2.5, 2.5)
            .expect("derive binding for 13-hole flange");
    let bolt13 = BoltPreloadSpec::explicit_verified_bound(
        "SpindleFlange_13xM10_12.9",
        13,
        120.0,
        "M10",
        "12.9",
        "SpindleMountingFlange",
        1_800_000.0,
        binding13,
    )
    .expect("bound 13x M10 12.9");
    let lc13 = ScanLoadCase {
        bolts: vec![bolt13.clone()],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_13BOLTS_01", "VDI-2230-13xM10")
    .expect("verified envelope");

    let scan13 =
        run_release_grade_tolerance_scan("Flange13", &lc13, &default_chuck_tolerance_specs(), 32)
            .expect("bound 13-bolt ring passes release-grade 1D scan");
    assert_eq!(scan13.load_contract.status, LoadContractStatus::ExactMatch);
    assert!(scan13.load_contract.exact_load_spec_match);
    assert_eq!(
        scan13.load_contract.placement_match,
        PlacementMatchKind::ExactCoincident
    );
    assert!(scan13.load_contract.is_release_grade_ready());
    assert_eq!(scan13.load_contract.placement_audits.len(), 1);
    assert_eq!(
        scan13.load_contract.placement_audits[0].max_radial_snap_error_mm,
        0.0
    );
    assert_eq!(
        scan13.load_contract.placement_audits[0].relative_bending_lever_arm_bound,
        0.0
    );
    assert!(scan13.load_contract.placement_audits[0].cad_hole_rim_verified);
    assert_eq!(scan13.load_contract.requested_rings[0].bolt_count, 13);
    assert_eq!(
        scan13.load_contract.effective_rings[0].effective_bolt_count,
        13
    );

    let inp13 = temp_inp_path("13bolts_exact");
    let cfg = CalculixExportConfig {
        auto_defeature: false,
        grid_resolution: 6,
        ..CalculixExportConfig::default()
    };
    let rep13 = export_release_grade_calculix_inp(&flange13, &lc13, &cfg, &inp13)
        .expect("release-grade export for 13-bolt flange must emit all 13 bolts");
    let txt13 = std::fs::read_to_string(&inp13).expect("read 13-bolt .inp");
    cleanup_ccx_artifacts(&inp13);

    // 3D Gmsh mesh snaps B31 head nodes onto the physical CAD hole rim (r ≈ 60.22 mm vs 60.00 mm):
    // MUST report ExactLoadWithinPlacementTolerance (NEVER misleading bit-exact ExactMatch!),
    // while proving exact 13/13 count, exact *CLOAD preload (0.0 N delta), bounded lever-arm error,
    // verified CAD hole-rim attachment, and release-grade readiness.
    assert_ne!(
        rep13.load_contract.status,
        LoadContractStatus::ExactMatch,
        "Discrete 3D hole-rim snap (Δr > 1e-6 mm) MUST NOT claim bit-exact ExactMatch"
    );
    assert_eq!(
        rep13.load_contract.status,
        LoadContractStatus::ExactLoadWithinPlacementTolerance
    );
    assert!(rep13.load_contract.exact_load_spec_match);
    assert_eq!(
        rep13.load_contract.placement_match,
        PlacementMatchKind::BoundedHoleRimSnap
    );
    assert!(rep13.load_contract.is_release_grade_ready());
    assert!(rep13.export_warnings.is_empty());
    assert_eq!(rep13.bolt_pretension_sections, 13);
    assert_eq!(rep13.load_contract.placement_audits.len(), 1);
    let pa13 = &rep13.load_contract.placement_audits[0];
    assert_eq!(pa13.placement_kind, PlacementMatchKind::BoundedHoleRimSnap);
    assert!((pa13.requested_radius_mm - 60.0).abs() < 1e-9);
    assert!(pa13.max_radial_snap_error_mm > EXACT_PLACEMENT_EPSILON_MM);
    assert!(pa13.max_radial_snap_error_mm <= pa13.allowed_radial_snap_tolerance_mm);
    assert!(pa13.max_axial_snap_error_mm <= pa13.allowed_axial_snap_tolerance_mm);
    assert!(
        (pa13.relative_bending_lever_arm_bound - (pa13.max_radial_snap_error_mm / 60.0)).abs()
            < 1e-12
    );
    assert!(pa13.relative_bending_lever_arm_bound <= MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND);
    assert!(
        (pa13.mean_radius_relative_bias - ((pa13.mean_actual_radius_mm - 60.0).abs() / 60.0)).abs()
            < 1e-12
    );
    assert!(pa13.mean_radius_relative_bias <= MAX_RELEASE_MEAN_LEVER_ARM_BIAS);
    assert!(pa13.cad_hole_rim_verified);
    assert!(txt13.contains("** B31_PLACEMENT:"));

    // Independently parse the ACTUALLY GENERATED .inp file
    let parsed13 = parse_generated_ccx_b31_deck(&txt13);
    assert_eq!(
        parsed13.b31_element_count, 26,
        "13 bolts MUST generate exactly 26 B31 elements (NOT 24 from old 12-cap!)"
    );
    assert_eq!(parsed13.pretension_section_count, 13);
    assert_eq!(parsed13.step1_pretension_cload_count, 13);
    assert!(parsed13.step2_pretension_locked);
    assert_eq!(parsed13.rings.len(), 1);
    assert_eq!(parsed13.rings[0].bolt_count, 13);
    assert!((parsed13.rings[0].mean_radius_mm - 60.0).abs() <= 2.5);
    let max_cload_delta_n = parsed13
        .bolts
        .iter()
        .map(|b| (b.cload_preload_n.unwrap_or(0.0) - bolt13.preload_per_bolt_n).abs())
        .fold(0.0_f64, f64::max);
    assert!(
        max_cload_delta_n <= 1e-3,
        "13-bolt *CLOAD preload must match verbatim (0.0 N clamp), max_delta={max_cload_delta_n:.6} N"
    );
    assert!(
        verify_parsed_ccx_b31_deck_against_load_case(&parsed13, &lc13).is_empty(),
        "parsed 13-bolt deck must match requested load contract"
    );
    assert!(validate_calculix_inp(&txt13).is_empty());

    // 2. Negative: 13 bolts requested against 6-hole sample_hainbuch_flange MUST fail closed!
    let flange6 = PartDocument::sample_hainbuch_flange();
    let bad_path = temp_inp_path("13bolts_on_6hole_blocked");
    let _ = std::fs::remove_file(&bad_path);
    let err = export_release_grade_calculix_inp(&flange6, &lc13, &cfg, &bad_path)
        .expect_err("13-bolt ring on 6-hole Ø110 mm flange MUST fail closed");
    assert!(
        !bad_path.exists(),
        "Failed release export must not leave .inp file"
    );
    let msg = err.to_string();
    assert!(
        msg.contains(LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE)
            || msg.contains(LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE),
        "Unexpected error for mismatched flange: {msg}"
    );

    // 3. Negative: > MAX_SUPPORTED_BOLTS_PER_RING (65 bolts) MUST fail closed as BlockedUnsupported!
    let mut over_cap_bolt = bolt13;
    over_cap_bolt.bolt_count = MAX_SUPPORTED_BOLTS_PER_RING + 1;
    let over_cap_lc = ScanLoadCase {
        bolts: vec![over_cap_bolt],
        ..lc13
    };
    let over_audit = audit_1d_load_contract(&over_cap_lc);
    assert_eq!(over_audit.status, LoadContractStatus::BlockedUnsupported);
    assert!(over_audit
        .discrepancies
        .iter()
        .any(|d| d.code == LOAD_CONTRACT_BOLT_COUNT_MISMATCH_CODE));

    eprintln!(
        "[TEST 01 PASS] 13 bolts: status={:?} exact_spec={} parsed_b31={} pt={} cloads={} cload_delta={:.6}N req_r={:.3}mm mean_r={:.3}mm (mean_bias={:.3}% <= {:.2}%) max_dr={:.4}mm (max_lever_bound={:.3}% <= {:.2}%) max_dy={:.4}mm max_hole_d={:.3}mm hole_rim_verified={}",
        rep13.load_contract.status,
        rep13.load_contract.exact_load_spec_match,
        parsed13.b31_element_count,
        parsed13.pretension_section_count,
        parsed13.step1_pretension_cload_count,
        max_cload_delta_n,
        pa13.requested_radius_mm,
        pa13.mean_actual_radius_mm,
        pa13.mean_radius_relative_bias * 100.0,
        pa13.max_release_mean_lever_arm_bias * 100.0,
        pa13.max_radial_snap_error_mm,
        pa13.relative_bending_lever_arm_bound * 100.0,
        pa13.max_release_lever_arm_bound * 100.0,
        pa13.max_axial_snap_error_mm,
        pa13.max_hole_center_distance_mm.unwrap_or(0.0),
        pa13.cad_hole_rim_verified
    );
}

#[test]
fn test_02_50n_preload_no_silent_clamp_and_release_blocks() {
    let flange = PartDocument::sample_hainbuch_flange();
    let mut lc50 = ScanLoadCase::default();
    lc50.bolts[0].bolt_circle_dia_mm = 88.0;
    lc50.bolts[0].preload_per_bolt_n = 50.0;

    // 1. Exploratory CCX export MUST emit verbatim 50.000 N (NEVER silently clamp 50 -> 100 N!)
    //    AND MUST mark BlockedUnsupported with explicit LOAD_CONTRACT_PRELOAD_MISMATCH!
    let inp50 = temp_inp_path("50n_exploratory");
    let cfg = CalculixExportConfig {
        grid_resolution: 5,
        ..CalculixExportConfig::default()
    };
    let rep50 = export_calculix_inp(&flange, &lc50, &cfg, &inp50)
        .expect("exploratory export with 50 N preload");
    let txt50 = std::fs::read_to_string(&inp50).expect("read 50N .inp");
    cleanup_ccx_artifacts(&inp50);

    let parsed50 = parse_generated_ccx_b31_deck(&txt50);
    assert_eq!(parsed50.b31_element_count, 12);
    assert_eq!(parsed50.pretension_section_count, 6);
    assert_eq!(parsed50.step1_pretension_cload_count, 6);
    for b in &parsed50.bolts {
        let f = b.cload_preload_n.expect("Step-1 *CLOAD present");
        assert!(
            (f - 50.0).abs() < 1e-3,
            "Regression: 50 N preload must NOT be silently clamped to 100 N; parsed *CLOAD={f}"
        );
    }
    assert_eq!(
        rep50.load_contract.status,
        LoadContractStatus::BlockedUnsupported
    );
    assert!(!rep50.load_contract.is_release_grade_ready());
    assert!(
        rep50
            .load_contract
            .discrepancies
            .iter()
            .any(|d| d.code == LOAD_CONTRACT_PRELOAD_MISMATCH_CODE),
        "Expected LOAD_CONTRACT_PRELOAD_MISMATCH in {:?}",
        rep50.load_contract.discrepancies
    );
    assert!(rep50
        .export_warnings
        .iter()
        .any(|w| w.contains(LOAD_CONTRACT_PRELOAD_MISMATCH_CODE)));

    // 2. Release-grade gates MUST fail closed on 50 N preload!
    assert!(validate_tolerance_scan_release_readiness(&lc50).is_err());
    assert!(run_release_grade_tolerance_scan(
        "Preload50N",
        &lc50,
        &default_chuck_tolerance_specs(),
        32
    )
    .is_err());
    let rel_inp = temp_inp_path("50n_release_blocked");
    let _ = std::fs::remove_file(&rel_inp);
    assert!(export_release_grade_calculix_inp(&flange, &lc50, &cfg, &rel_inp).is_err());
    assert!(!rel_inp.exists());

    eprintln!(
        "[TEST 02 PASS] 50 N preload: parsed_cload={:.3}N status={:?} warnings={}",
        parsed50.bolts[0].cload_preload_n.unwrap_or(0.0),
        rep50.load_contract.status,
        rep50.export_warnings.len()
    );
}

#[test]
fn test_03_out_of_range_radius_low_and_high_no_silent_clamp_and_blocks() {
    let flange = PartDocument::sample_hainbuch_flange(); // OD=110mm (r_max=55), bore=34mm (r_min=17)
    let cfg = CalculixExportConfig {
        grid_resolution: 5,
        ..CalculixExportConfig::default()
    };

    for &(tag, bcd_mm) in &[
        ("below_025_rmax_bcd10", 10.0_f64), // r=5.0mm < 0.25*55=13.75mm AND inside Ø34 bore!
        ("above_095_rmax_bcd108", 108.0_f64), // r=54.0mm > 0.95*55=52.25mm!
        ("outside_part_bcd200", 200.0_f64), // r=100.0mm > r_max=55.0mm (outside solid!)
    ] {
        let bolt = BoltPreloadSpec::explicit_verified(
            tag,
            6,
            bcd_mm,
            "M10",
            "12.9",
            "SpindleMountingFlange",
            1_800_000.0,
        )
        .expect("explicit_verified");
        let lc = ScanLoadCase {
            bolts: vec![bolt],
            ..ScanLoadCase::default()
        }
        .with_verified_operating_envelope("LC_RADIUS_TEST", "TEST-SPEC")
        .expect("envelope");

        // Exploratory export MUST NOT return clean/unwarned success: MUST mark BlockedUnsupported
        let p = temp_inp_path(tag);
        let rep = export_calculix_inp(&flange, &lc, &cfg, &p).expect("exploratory export");
        let txt = std::fs::read_to_string(&p).expect("read .inp");
        cleanup_ccx_artifacts(&p);

        assert_eq!(
            rep.load_contract.status,
            LoadContractStatus::BlockedUnsupported,
            "{tag}: out-of-range radius must be BlockedUnsupported"
        );
        assert!(
            rep.load_contract
                .discrepancies
                .iter()
                .any(|d| d.code == LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE),
            "{tag}: missing LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE in {:?}",
            rep.load_contract.discrepancies
        );
        assert!(
            rep.export_warnings
                .iter()
                .any(|w| w.contains(LOAD_CONTRACT_RADIUS_OUT_OF_ENVELOPE_CODE)),
            "{tag}: export_warnings must surface radius discrepancy: {:?}",
            rep.export_warnings
        );
        assert!(txt.contains("** LOAD_CONTRACT:"));

        // Release-grade export MUST fail closed and leave no .inp file
        let rel_p = temp_inp_path(&format!("{tag}_rel"));
        let _ = std::fs::remove_file(&rel_p);
        assert!(export_release_grade_calculix_inp(&flange, &lc, &cfg, &rel_p).is_err());
        assert!(!rel_p.exists());

        // BoltGeometryBinding MUST reject out-of-envelope radius at construction time too!
        let bad_binding = BoltGeometryBinding {
            cad_feature_id: None,
            cad_interface_id: format!("Spoof_{tag}"),
            verified_hole_count: 6,
            verified_bolt_circle_dia_mm: bcd_mm,
            verified_hole_dia_mm: 10.5,
            flange_plane_y_mm: 18.0,
            clamped_length_mm: 18.0,
            flange_outer_radius_mm: 55.0,
            flange_inner_radius_mm: 17.0,
            max_radial_snap_tolerance_mm: 2.0,
            max_axial_snap_tolerance_mm: 2.0,
            bolt_youngs_modulus_mpa: 210_000.0,
        };
        assert!(
            BoltPreloadSpec::explicit_verified_bound(
                tag,
                6,
                bcd_mm,
                "M10",
                "12.9",
                "Flange",
                1_800_000.0,
                bad_binding,
            )
            .is_err(),
            "{tag}: BoltGeometryBinding must reject out-of-envelope radius r={}mm on [17, 55]mm flange",
            bcd_mm * 0.5
        );

        let parsed = parse_generated_ccx_b31_deck(&txt);
        eprintln!(
            "[TEST 03 PASS] {tag} (req_r={:.1}mm): status={:?} parsed_mean_r={:.2}mm warnings={}",
            bcd_mm * 0.5,
            rep.load_contract.status,
            parsed
                .rings
                .first()
                .map(|r| r.mean_radius_mm)
                .unwrap_or(0.0),
            rep.export_warnings.len()
        );
    }
}

#[test]
fn test_04_insufficient_unique_free_flange_nodes_fails_closed() {
    let block = make_small_block("CoarseTinyBlock", 20.0, 10.0);
    let tiny_cfg = CalculixExportConfig {
        auto_defeature: false,
        grid_resolution: 4,
        ..CalculixExportConfig::default()
    };
    let mk_ring = |idx: usize| {
        BoltPreloadSpec::explicit_verified(
            format!("Ring_{idx}"),
            12,
            12.0,
            "M6",
            "12.9",
            "Flange",
            1_000_000.0,
        )
        .expect("M6 ring")
    };
    // 40 rings x 12 bolts = 480 requested bolts, far exceeding available free solid nodes on CoarseTinyBlock
    let lc_many = ScanLoadCase {
        bolts: (0..40).map(mk_ring).collect(),
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_NODE_EXHAUST", "TEST-SPEC")
    .expect("envelope");

    let p = temp_inp_path("node_exhaust");
    let rep = export_calculix_inp(&block, &lc_many, &tiny_cfg, &p).expect("exploratory export");
    let txt = std::fs::read_to_string(&p).expect("read .inp");
    cleanup_ccx_artifacts(&p);

    let parsed = parse_generated_ccx_b31_deck(&txt);
    assert!(
        parsed.pretension_section_count < 480,
        "Expected node exhaustion (< 480 bolts), got {}",
        parsed.pretension_section_count
    );
    assert_eq!(
        rep.load_contract.status,
        LoadContractStatus::BlockedUnsupported
    );
    assert!(!rep.load_contract.is_release_grade_ready());
    assert!(
        rep.load_contract
            .discrepancies
            .iter()
            .any(|d| d.code == LOAD_CONTRACT_INSUFFICIENT_FLANGE_NODES_CODE),
        "Must report LOAD_CONTRACT_INSUFFICIENT_FLANGE_NODES: {:?}",
        rep.load_contract.discrepancies
    );
    assert!(
        rep.load_contract
            .discrepancies
            .iter()
            .any(|d| d.code == LOAD_CONTRACT_DECK_MISMATCH_CODE),
        "Parsed deck comparator must also report LOAD_CONTRACT_DECK_MISMATCH"
    );
    assert!(
        rep.load_contract
            .discrepancies
            .iter()
            .any(|d| d.code == LOAD_CONTRACT_CROSS_SOLVER_MISMATCH_CODE),
        "1D vs CCX cross-solver audit must catch bolt count divergence"
    );

    // Also test cross-solver helper directly
    let audit_1d = audit_1d_load_contract(&lc_many);
    let x_diffs = audit_cross_solver_load_contract(&audit_1d, &rep.load_contract);
    assert!(!x_diffs.is_empty());

    // Release-grade export MUST fail closed even if each individual ring were bound
    let rel_p = temp_inp_path("node_exhaust_rel");
    let _ = std::fs::remove_file(&rel_p);
    assert!(export_release_grade_calculix_inp(&block, &lc_many, &tiny_cfg, &rel_p).is_err());
    assert!(!rel_p.exists());

    eprintln!(
        "[TEST 04 PASS] node exhaustion: requested=480 emitted={} parsed_b31={} status={:?}",
        rep.bolt_pretension_sections, parsed.b31_element_count, rep.load_contract.status
    );
}

#[test]
fn test_05_non_finite_zero_negative_inputs_blocked_1d_and_ccx() {
    let flange = PartDocument::sample_hainbuch_flange();
    let cfg = CalculixExportConfig {
        grid_resolution: 4,
        ..CalculixExportConfig::default()
    };

    let bad_cases: Vec<(&str, ScanLoadCase)> = vec![
        ("zero_bolts", {
            let mut lc = ScanLoadCase::default();
            lc.bolts[0].bolt_count = 0;
            lc
        }),
        ("nan_preload", {
            let mut lc = ScanLoadCase::default();
            lc.bolts[0].preload_per_bolt_n = f64::NAN;
            lc
        }),
        ("neg_500n_preload", {
            let mut lc = ScanLoadCase::default();
            lc.bolts[0].preload_per_bolt_n = -500.0;
            lc
        }),
        ("zero_radius", {
            let mut lc = ScanLoadCase::default();
            lc.bolts[0].bolt_circle_dia_mm = 0.0;
            lc
        }),
        ("neg_radius", {
            let mut lc = ScanLoadCase::default();
            lc.bolts[0].bolt_circle_dia_mm = -20.0;
            lc
        }),
        ("nan_radius", {
            let mut lc = ScanLoadCase::default();
            lc.bolts[0].bolt_circle_dia_mm = f64::NAN;
            lc
        }),
        (
            "neg_draw_force",
            ScanLoadCase {
                axial_draw_force_n: -10_000.0,
                ..ScanLoadCase::default()
            },
        ),
        (
            "inf_rpm",
            ScanLoadCase {
                spindle_rpm: f64::INFINITY,
                ..ScanLoadCase::default()
            },
        ),
        ("zero_stiffness", {
            let mut lc = ScanLoadCase::default();
            lc.bolts[0].bolt_stiffness_n_per_mm = 0.0;
            lc
        }),
    ];

    let specs = default_chuck_tolerance_specs();
    for (tag, lc) in &bad_cases {
        // 1D scan MUST NOT panic, MUST mark BlockedUnsupported, and MUST reject release readiness
        let rep = run_assembly_tolerance_scan(tag, lc, &specs, 32);
        assert!(
            !rep.release_grade_fastener_verified,
            "{tag}: must never appear release-verified"
        );
        assert_eq!(
            rep.load_contract.status,
            LoadContractStatus::BlockedUnsupported,
            "{tag}: 1D load_contract must be BlockedUnsupported, got {:?}",
            rep.load_contract.status
        );
        assert!(
            rep.load_contract
                .discrepancies
                .iter()
                .any(|d| d.code == LOAD_CONTRACT_INVALID_INPUT_CODE),
            "{tag}: expected LOAD_CONTRACT_INVALID_INPUT in {:?}",
            rep.load_contract.discrepancies
        );
        if tag.contains("bolts")
            || tag.contains("preload")
            || tag.contains("radius")
            || tag.contains("stiffness")
        {
            assert_eq!(
                rep.bolt_lift_off_safety_factor, 0.0,
                "{tag}: 1D bolt SF must fail closed to 0.0 (no silent clamping!), got {}",
                rep.bolt_lift_off_safety_factor
            );
            assert!(
                rep.chip_coolant_ingress_risk,
                "{tag}: invalid bolt spec must flag chip_coolant_ingress_risk"
            );
        }
        assert!(validate_tolerance_scan_release_readiness(lc).is_err());

        // Both exploratory and release-grade CalculiX export MUST reject invalid inputs fail-closed
        let p = temp_inp_path(tag);
        let _ = std::fs::remove_file(&p);
        assert!(
            export_calculix_inp(&flange, lc, &cfg, &p).is_err(),
            "{tag}: export_calculix_inp MUST reject invalid input fail-closed"
        );
        assert!(!p.exists(), "{tag}: rejected export must not write .inp");
        assert!(export_release_grade_calculix_inp(&flange, lc, &cfg, &p).is_err());
        assert!(!p.exists());
    }

    eprintln!(
        "[TEST 05 PASS] All {} non-finite/zero/negative input cases blocked fail-closed in 1D & CCX",
        bad_cases.len()
    );
}

#[test]
fn test_06_default_demo_load_case_and_holeless_assembly_cannot_pass_release() {
    let specs = default_chuck_tolerance_specs();

    // 1. ScanLoadCase::default() & BoltPreloadSpec::default() MUST NEVER pass release readiness
    let def_lc = ScanLoadCase::default();
    assert!(!def_lc.bolts[0].is_release_grade_verified());
    let def_errs = validate_tolerance_scan_release_readiness(&def_lc)
        .expect_err("ScanLoadCase::default() MUST fail closed at release gate");
    assert!(def_errs
        .iter()
        .any(|e| e.contains(LOAD_CONTRACT_DEMO_DEFAULT_CODE)));
    assert!(def_errs
        .iter()
        .any(|e| e.contains(FASTENER_SPEC_UNVERIFIED_CODE)));
    assert!(def_errs
        .iter()
        .any(|e| e.contains(LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE)));
    assert!(run_release_grade_tolerance_scan("DefaultDemo", &def_lc, &specs, 32).is_err());

    // Exploratory scan runs, sets verified=false, and NEVER emits unqualified production recommendations
    let exp_rep = run_assembly_tolerance_scan("DefaultDemo", &def_lc, &specs, 32);
    assert!(!exp_rep.release_grade_fastener_verified);
    assert_ne!(exp_rep.load_contract.status, LoadContractStatus::ExactMatch);
    assert!(
        exp_rep
            .items
            .iter()
            .all(|it| it.recommendation_de.contains("EXPLORATORY")
                && it.recommendation_de.contains("NICHT FREIGABEFÄHIG")),
        "Synthetic default load case must NEVER emit unqualified production recommendations"
    );

    // 2. Hole-less assembly with infer_scan_params_from_assembly(asm, None) MUST fail closed
    let mut no_hole_asm = AssemblyDocument::empty("PlainNoHoleAssembly");
    no_hole_asm.add_part_component(
        "PlainBlock",
        "B1",
        make_small_block("PlainBlock", 40.0, 20.0),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.7, 0.7, 0.7],
    );
    let (asm_lc, _) = infer_scan_params_from_assembly(&no_hole_asm, None);
    assert!(asm_lc.bolts[0].bolt_size_label.starts_with("UNKNOWN ("));
    assert!(validate_tolerance_scan_release_readiness(&asm_lc).is_err());

    // 3. Unclear / non-canonical unit system MUST fail closed with LOAD_CONTRACT_UNIT_MISMATCH
    let bad_unit_lc = ScanLoadCase {
        load_case_provenance: LoadCaseProvenance::VerifiedOperatingEnvelope {
            load_case_id: "LC_IMPERIAL".into(),
            specification_ref: "SPEC-IMP".into(),
            unit_system: "inch-lbf-psi-s".into(),
        },
        ..ScanLoadCase::default()
    };
    let unit_errs = validate_tolerance_scan_release_readiness(&bad_unit_lc)
        .expect_err("non-canonical unit_system must fail closed");
    assert!(unit_errs
        .iter()
        .any(|e| e.contains(LOAD_CONTRACT_UNIT_MISMATCH_CODE)));

    // 4. Legacy ScanLoadCase JSON without `load_case_provenance` deserializes fail-closed!
    let mut val = serde_json::to_value(&def_lc).expect("serialize ScanLoadCase");
    if let Some(obj) = val.as_object_mut() {
        obj.remove("load_case_provenance");
    }
    let legacy_lc: ScanLoadCase = serde_json::from_value(val).expect("deserialize legacy JSON");
    assert!(matches!(
        legacy_lc.load_case_provenance,
        LoadCaseProvenance::SyntheticDemoDefault { .. }
    ));
    assert!(validate_tolerance_scan_release_readiness(&legacy_lc).is_err());

    eprintln!("[TEST 06 PASS] Demo defaults, hole-less assembly, wrong units, and legacy JSON all fail closed");
}

#[test]
fn test_07_spoofed_bindings_proxy_caveats_and_tampered_deck_detection() {
    let flange = PartDocument::sample_hainbuch_flange();
    let cfg = CalculixExportConfig {
        grid_resolution: 6,
        ..CalculixExportConfig::default()
    };

    // 1. Unbound explicit_verified records explicit proxy-geometry discrepancies & caveats
    let unbound_bolt = BoltPreloadSpec::explicit_verified(
        "Unbound_6xM10",
        6,
        88.0,
        "M10",
        "12.9",
        "SpindleFlange",
        1_800_000.0,
    )
    .expect("unbound bolt");
    let unbound_lc = ScanLoadCase {
        bolts: vec![unbound_bolt],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_UNBOUND", "SPEC")
    .expect("envelope");
    let p_unb = temp_inp_path("unbound_proxy");
    let rep_unb = export_calculix_inp(&flange, &unbound_lc, &cfg, &p_unb).expect("exploratory");
    cleanup_ccx_artifacts(&p_unb);
    assert_eq!(
        rep_unb.load_contract.status,
        LoadContractStatus::ExploratoryWithDiscrepancies
    );
    assert!(rep_unb.load_contract.effective_rings[0].used_proxy_bolt_length);
    assert!(rep_unb.load_contract.effective_rings[0].used_proxy_flange_plane);
    assert!(rep_unb.load_contract.effective_rings[0].used_proxy_part_material);
    assert!(rep_unb
        .load_contract
        .discrepancies
        .iter()
        .any(|d| d.code == LOAD_CONTRACT_PROXY_GEOMETRY_CODE));
    assert!(rep_unb
        .load_contract
        .discrepancies
        .iter()
        .any(|d| d.code == LOAD_CONTRACT_UNBOUND_GEOMETRY_CODE));
    assert!(
        !rep_unb.load_contract.proxy_caveats.is_empty(),
        "Proxy caveats must be explicitly documented"
    );

    // 2. Spoofed stiffness inconsistent with bound clamped length MUST fail closed
    let lochkreis_fid = flange
        .features
        .iter()
        .find(|f| matches!(f.kind, FeatureKind::CircularHolePattern { .. }))
        .expect("Lochkreis1")
        .id;
    let valid_binding =
        BoltGeometryBinding::from_part_hole_pattern(&flange, lochkreis_fid, 18.0, 18.0, 2.0, 2.5)
            .expect("valid binding");
    let mut bad_stiff_bolt = BoltPreloadSpec::explicit_verified_bound(
        "DN110_6xM10",
        6,
        88.0,
        "M10",
        "12.9",
        "SpindleFlange",
        1_800_000.0,
        valid_binding.clone(),
    )
    .expect("valid bound bolt");
    bad_stiff_bolt.bolt_stiffness_n_per_mm = 5_000.0; // >100x too soft for M10 lk=18mm!
    let bad_stiff_lc = ScanLoadCase {
        bolts: vec![bad_stiff_bolt],
        ..unbound_lc.clone()
    };
    let stiff_errs = validate_tolerance_scan_release_readiness(&bad_stiff_lc)
        .expect_err("tampered bolt_stiffness inconsistent with clamped_length must fail closed");
    assert!(stiff_errs
        .iter()
        .any(|e| e.contains(FASTENER_SPEC_INCONSISTENT_CODE)));

    // 3. Tampered .inp deck detection via independent parser!
    let valid_bolt = BoltPreloadSpec::explicit_verified_bound(
        "DN110_6xM10",
        6,
        88.0,
        "M10",
        "12.9",
        "SpindleFlange",
        1_800_000.0,
        valid_binding,
    )
    .expect("valid bound bolt");
    let valid_lc = ScanLoadCase {
        bolts: vec![valid_bolt],
        ..unbound_lc
    };
    let p_ok = temp_inp_path("tamper_base");
    let rep_ok = export_release_grade_calculix_inp(&flange, &valid_lc, &cfg, &p_ok)
        .expect("valid release export");
    let clean_deck = std::fs::read_to_string(&p_ok).expect("read clean deck");
    cleanup_ccx_artifacts(&p_ok);
    assert!(validate_calculix_export_release_readiness(
        Some(&flange),
        None,
        &valid_lc,
        &rep_ok,
        &clean_deck
    )
    .is_ok());

    // Tamper A: alter Step-1 *CLOAD preload magnitude on the first bolt control node
    let vdi_m10 = compute_vdi2230_verified_preload_n("M10", "12.9").expect("M10 12.9");
    let orig_cload_str = format!(", 1, {:.3}", vdi_m10.min_assembly_preload_n);
    assert!(clean_deck.contains(&orig_cload_str));
    let tampered_cload = clean_deck.replacen(&orig_cload_str, ", 1, 100.000", 1);
    let cload_errs = validate_calculix_export_release_readiness(
        Some(&flange),
        None,
        &valid_lc,
        &rep_ok,
        &tampered_cload,
    )
    .expect_err("Tampered *CLOAD force in .inp MUST be caught by deck parser");
    assert!(cload_errs
        .iter()
        .any(|e| e.contains(LOAD_CONTRACT_PRELOAD_MISMATCH_CODE)));

    // Tamper B: remove Step-2 *BOUNDARY, FIXED lock on N_PRETENSION_CTRL
    let tampered_unlock = clean_deck.replace("N_PRETENSION_CTRL, 1, 1", "** removed lock");
    let unlock_errs = validate_calculix_export_release_readiness(
        Some(&flange),
        None,
        &valid_lc,
        &rep_ok,
        &tampered_unlock,
    )
    .expect_err("Removing Step-2 pretension lock MUST be caught by deck parser");
    assert!(unlock_errs
        .iter()
        .any(|e| e.contains(LOAD_CONTRACT_DECK_MISMATCH_CODE)));

    // Tamper C: drop one *PRE-TENSION SECTION block
    let tampered_drop = clean_deck.replacen("*PRE-TENSION SECTION,", "** DROPPED,", 1);
    let drop_errs = validate_calculix_export_release_readiness(
        Some(&flange),
        None,
        &valid_lc,
        &rep_ok,
        &tampered_drop,
    )
    .expect_err("Dropping a *PRE-TENSION SECTION MUST be caught by deck parser");
    assert!(drop_errs
        .iter()
        .any(|e| e.contains(LOAD_CONTRACT_DECK_MISMATCH_CODE)));

    eprintln!("[TEST 07 PASS] Unbound proxies, spoofed stiffness, and 3 .inp tamper traps all caught fail-closed");
}

#[test]
fn test_08_positive_control_two_concentric_rings_parsed_deck_and_live_ccx_2_23() {
    // 1. Construct a realistic two-ring concentric mounting flange:
    //    OD=Ø180mm, bore=Ø36mm, flange_h=24mm, hub=Ø68mm x 26mm
    //    Outer ring: 6x Ø10.5 mm on LK Ø140.0 mm (r=70.0 mm) -> 6x M10 12.9
    //    Inner ring: 8x Ø8.4 mm on LK Ø100.0 mm (r=50.0 mm) -> 8x M8 12.9
    let (flange2r, fids) = make_bolted_flange(
        "DualRing_AP180_Flange",
        180.0,
        36.0,
        24.0,
        68.0,
        26.0,
        &[
            ("OuterRing_6xM10_LK140", 140.0, 10.5, 6),
            ("InnerRing_8xM8_LK100", 100.0, 8.4, 8),
        ],
    );
    let bind_outer =
        BoltGeometryBinding::from_part_hole_pattern(&flange2r, fids[0], 24.0, 24.0, 2.5, 2.5)
            .expect("outer ring CAD binding");
    let bind_inner =
        BoltGeometryBinding::from_part_hole_pattern(&flange2r, fids[1], 24.0, 24.0, 2.5, 2.5)
            .expect("inner ring CAD binding");

    let bolt_outer = BoltPreloadSpec::explicit_verified_bound(
        "OuterRing_6xM10_12.9",
        6,
        140.0,
        "M10",
        "12.9",
        "PrimarySpindleFlange",
        2_000_000.0,
        bind_outer,
    )
    .expect("bound outer 6x M10 12.9");
    let bolt_inner = BoltPreloadSpec::explicit_verified_bound(
        "InnerRing_8xM8_12.9",
        8,
        100.0,
        "M8",
        "12.9",
        "SecondaryAdapterFlange",
        1_600_000.0,
        bind_inner,
    )
    .expect("bound inner 8x M8 12.9");

    let lc_2r = ScanLoadCase {
        axial_draw_force_n: 40_000.0,
        spindle_rpm: 5_000.0,
        radial_cutting_force_n: 2_200.0,
        axial_cutting_force_n: 1_000.0,
        bolts: vec![bolt_outer.clone(), bolt_inner.clone()],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_DUALRING_AP180_01", "VDI-2230-ISO898-1-DUALRING")
    .expect("verified operating envelope");

    assert!(validate_load_case_against_part(&flange2r, &lc_2r).is_ok());
    let scan_2r = run_release_grade_tolerance_scan(
        "DualRing_AP180",
        &lc_2r,
        &default_chuck_tolerance_specs(),
        64,
    )
    .expect("release-grade 1D scan for verified 2-ring flange");
    assert!(scan_2r.release_grade_fastener_verified);
    assert_eq!(scan_2r.load_contract.status, LoadContractStatus::ExactMatch);
    assert!(
        scan_2r
            .items
            .iter()
            .all(|it| !it.recommendation_de.contains("EXPLORATORY")),
        "Verified release-grade scan should emit normal engineering guidance"
    );

    let inp_2r = temp_inp_path("dual_ring_release");
    let cfg = CalculixExportConfig {
        auto_defeature: false,
        grid_resolution: 6,
        ..CalculixExportConfig::default()
    };
    let rep_2r = export_release_grade_calculix_inp(&flange2r, &lc_2r, &cfg, &inp_2r)
        .expect("release-grade 2-ring CCX export must pass");
    let txt_2r = std::fs::read_to_string(&inp_2r).expect("read 2-ring .inp");

    assert_eq!(
        rep_2r.load_contract.status,
        LoadContractStatus::ExactLoadWithinPlacementTolerance
    );
    assert!(rep_2r.load_contract.exact_load_spec_match);
    assert_eq!(
        rep_2r.load_contract.placement_match,
        PlacementMatchKind::BoundedHoleRimSnap
    );
    assert!(rep_2r.load_contract.is_release_grade_ready());
    assert_eq!(rep_2r.load_contract.placement_audits.len(), 2);
    for pa in &rep_2r.load_contract.placement_audits {
        assert!(pa.cad_hole_rim_verified);
        assert!(pa.relative_bending_lever_arm_bound <= MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND);
    }
    assert!(rep_2r.export_warnings.is_empty());
    assert_eq!(rep_2r.bolt_pretension_sections, 14);
    assert!(txt_2r.contains("*MATERIAL, NAME=MAT_BOLT_STEEL"));
    for er in &rep_2r.load_contract.effective_rings {
        assert!(!er.used_proxy_bolt_length);
        assert!(!er.used_proxy_flange_plane);
        assert!(!er.used_proxy_part_material);
        assert!(!er.used_proxy_shank_diameter);
    }

    // Strict syntax & independent B31 deck parsing checks
    let syntax_errs = validate_calculix_inp(&txt_2r);
    assert!(
        syntax_errs.is_empty(),
        "2-ring deck syntax errors: {syntax_errs:?}"
    );
    let parsed = parse_generated_ccx_b31_deck(&txt_2r);
    assert_eq!(parsed.b31_element_count, 28, "14 bolts => 28 B31 elements");
    assert_eq!(parsed.pretension_section_count, 14);
    assert_eq!(parsed.step1_pretension_cload_count, 14);
    assert!(parsed.step2_pretension_locked);
    assert_eq!(parsed.rings.len(), 2, "Must reconstruct 2 concentric rings");

    // Rings are sorted by ascending mean_radius_mm: Ring 0 = inner (r=50mm, 8x M8), Ring 1 = outer (r=70mm, 6x M10)
    let r_in = &parsed.rings[0];
    let r_out = &parsed.rings[1];
    assert_eq!(r_in.bolt_count, 8);
    assert!((r_in.mean_radius_mm - 50.0).abs() <= 2.5);
    assert!((r_in.mean_equivalent_shank_dia_mm - 8.0).abs() <= 0.1);
    assert!((r_in.mean_cload_preload_n - bolt_inner.preload_per_bolt_n).abs() <= 1.0);
    assert!((r_in.mean_bolt_length_mm - 24.0).abs() <= 0.1);

    assert_eq!(r_out.bolt_count, 6);
    assert!((r_out.mean_radius_mm - 70.0).abs() <= 2.5);
    assert!((r_out.mean_equivalent_shank_dia_mm - 10.0).abs() <= 0.1);
    assert!((r_out.mean_cload_preload_n - bolt_outer.preload_per_bolt_n).abs() <= 1.0);
    assert!((r_out.mean_bolt_length_mm - 24.0).abs() <= 0.1);

    let deck_diffs = verify_parsed_ccx_b31_deck_against_load_case(&parsed, &lc_2r);
    assert!(
        deck_diffs.is_empty(),
        "Parsed 2-ring deck must match requested load contract: {deck_diffs:?}"
    );

    // Live native CalculiX (`ccx_2.23`) solve on the verified 2-ring B31 deck!
    if let Some(ccx_bin) = resolve_calculix_for_test(
        "test_08_positive_control_two_concentric_rings_parsed_deck_and_live_ccx_2_23",
    )
    .unwrap_or_else(|e| panic!("{e}"))
    {
        let solve = run_calculix_solver(&inp_2r, 120).expect("live ccx solve on 2-ring deck");
        eprintln!(
            "[LIVE CCX 2-RING] bin={} exit={} converged={} elapsed={:.2}s nodes={} elems={} max_disp={:.6}mm tir={:.3}um vm={:.2}MPa",
            ccx_bin.display(),
            solve.exit_code,
            solve.converged,
            solve.elapsed_s,
            solve.node_count,
            solve.element_count,
            solve.max_displacement_mm,
            solve.max_radial_tir_um,
            solve.max_von_mises_mpa
        );
        assert_eq!(
            solve.exit_code, 0,
            "2-ring live ccx failed!\nstdout:\n{}\nstderr:\n{}",
            solve.stdout_tail, solve.stderr_tail
        );
        assert!(
            solve.converged,
            "2-ring live ccx did not converge!\nstdout:\n{}\nstderr:\n{}",
            solve.stdout_tail, solve.stderr_tail
        );
        assert!(solve.max_displacement_mm > 0.0 && solve.max_displacement_mm.is_finite());
        assert!(solve.max_von_mises_mpa > 0.0 && solve.max_von_mises_mpa.is_finite());
        assert!(solve.max_radial_tir_um.is_finite());
    }
    cleanup_ccx_artifacts(&inp_2r);

    eprintln!(
        "[TEST 08 PASS] 2-ring parsed deck: b31={} pt={} cloads={} | inner: {}x r={:.2}mm F={:.1}N d={:.2}mm | outer: {}x r={:.2}mm F={:.1}N d={:.2}mm",
        parsed.b31_element_count,
        parsed.pretension_section_count,
        parsed.step1_pretension_cload_count,
        r_in.bolt_count,
        r_in.mean_radius_mm,
        r_in.mean_cload_preload_n,
        r_in.mean_equivalent_shank_dia_mm,
        r_out.bolt_count,
        r_out.mean_radius_mm,
        r_out.mean_cload_preload_n,
        r_out.mean_equivalent_shank_dia_mm
    );
}

#[test]
fn test_09_empty_bolts_operating_clamps_and_assembly_release_contract() {
    let flange = PartDocument::sample_hainbuch_flange();
    let cfg = CalculixExportConfig {
        auto_defeature: false,
        grid_resolution: 5,
        ..CalculixExportConfig::default()
    };

    // 1. Empty `load_case.bolts` MUST emit 0 B31 bolts (NO silent default-bolt fabrication!)
    let empty_lc = ScanLoadCase {
        bolts: Vec::new(),
        ..ScanLoadCase::default()
    };
    let p_empty = temp_inp_path("empty_bolts_no_fab");
    let rep_empty = export_calculix_inp(&flange, &empty_lc, &cfg, &p_empty)
        .expect("exploratory export with empty bolts");
    let txt_empty = std::fs::read_to_string(&p_empty).expect("read empty-bolts .inp");
    cleanup_ccx_artifacts(&p_empty);
    assert_eq!(
        rep_empty.bolt_pretension_sections, 0,
        "Empty load_case.bolts must NEVER silently fabricate default bolts"
    );
    let parsed_empty = parse_generated_ccx_b31_deck(&txt_empty);
    assert_eq!(parsed_empty.b31_element_count, 0);
    assert_eq!(parsed_empty.pretension_section_count, 0);
    assert_eq!(
        rep_empty.load_contract.status,
        LoadContractStatus::BlockedUnsupported
    );
    assert!(rep_empty
        .export_warnings
        .iter()
        .any(|w| w.contains(FASTENER_SPEC_MISSING_CODE)));

    // 2. Operating-load clamps (segment_count=8, cone_half_angle=60deg, cone_friction_mu=0.8)
    //    MUST surface LOAD_CONTRACT_OPERATING_LOAD_CLAMPED and block release readiness!
    let lochkreis_fid = flange
        .features
        .iter()
        .find(|f| matches!(f.kind, FeatureKind::CircularHolePattern { .. }))
        .expect("Lochkreis1")
        .id;
    let binding =
        BoltGeometryBinding::from_part_hole_pattern(&flange, lochkreis_fid, 18.0, 18.0, 2.0, 2.5)
            .expect("DN110 binding");
    let bolt = BoltPreloadSpec::explicit_verified_bound(
        "DN110_6xM10",
        6,
        88.0,
        "M10",
        "12.9",
        "SpindleMountingFlange",
        1_800_000.0,
        binding,
    )
    .expect("bound bolt");
    let clamped_op_lc = ScanLoadCase {
        segment_count: 8,          // clamped to 6 in 1D elastic
        cone_half_angle_deg: 60.0, // clamped to 45 deg
        cone_friction_mu: 0.80,    // clamped to 0.60
        bolts: vec![bolt.clone()],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_CLAMPED_OP", "TEST-SPEC")
    .expect("envelope");
    let op_errs = validate_tolerance_scan_release_readiness(&clamped_op_lc)
        .expect_err("Clamped operating loads must block release");
    let clamp_count = op_errs
        .iter()
        .filter(|e| e.contains(LOAD_CONTRACT_OPERATING_LOAD_CLAMPED_CODE))
        .count();
    assert!(
        clamp_count >= 3,
        "Expected >= 3 LOAD_CONTRACT_OPERATING_LOAD_CLAMPED diagnostics (segment_count, cone_half_angle, cone_friction_mu), got {op_errs:?}"
    );

    // 3. Multi-body assembly release-grade export (2 mating bodies: grounded DN110 flange + top ring)
    let (top_cap, _) = make_bolted_flange("TopCapRing", 64.0, 34.0, 16.0, 0.0, 0.0, &[]);
    let mut asm = AssemblyDocument::empty("Verified_2Body_FlangeStack");
    asm.add_part_component(
        "BaseFlange",
        "B1",
        flange,
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.7, 0.7, 0.7],
    );
    asm.add_part_component(
        "TopCapRing",
        "B2",
        top_cap,
        [0.0, 46.0, 0.0], // seats cleanly on top of hub at y = 18 + 28 = 46 mm
        [0.0, 0.0, 0.0],
        false,
        [0.6, 0.7, 0.8],
    );
    let valid_asm_lc = ScanLoadCase {
        bolts: vec![bolt],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_ASM_VERIFIED_01", "VDI-2230-ASM")
    .expect("verified asm envelope");
    assert!(validate_load_case_against_assembly(&asm, &valid_asm_lc).is_ok());

    let p_asm = temp_inp_path("asm_release_verified");
    let asm_cfg = CalculixExportConfig {
        auto_defeature: false,
        grid_resolution: 6,
        ..CalculixExportConfig::default()
    };
    let asm_rep = export_release_grade_assembly_calculix_inp(&asm, &valid_asm_lc, &asm_cfg, &p_asm)
        .expect("verified 2-body assembly release-grade export must pass");
    let asm_txt = std::fs::read_to_string(&p_asm).expect("read asm .inp");
    cleanup_ccx_artifacts(&p_asm);
    assert_eq!(
        asm_rep.load_contract.status,
        LoadContractStatus::ExactLoadWithinPlacementTolerance
    );
    assert!(asm_rep.load_contract.exact_load_spec_match);
    assert!(asm_rep.load_contract.is_release_grade_ready());
    assert_eq!(asm_rep.load_contract.placement_audits.len(), 1);
    assert!(asm_rep.load_contract.placement_audits[0].cad_hole_rim_verified);
    assert!(
        asm_rep.load_contract.placement_audits[0].relative_bending_lever_arm_bound
            <= MAX_RELEASE_LEVER_ARM_SENSITIVITY_BOUND
    );
    assert!(asm_rep.export_warnings.is_empty());
    let parsed_asm = parse_generated_ccx_b31_deck(&asm_txt);
    assert_eq!(parsed_asm.b31_element_count, 12);
    assert_eq!(parsed_asm.pretension_section_count, 6);
    assert_eq!(parsed_asm.step1_pretension_cload_count, 6);
    assert!(validate_calculix_inp(&asm_txt).is_empty());

    // Negative: exploratory assembly export with empty bolts also emits 0 bolts (no silent default)
    let p_asm_empty = temp_inp_path("asm_empty_bolts");
    let asm_empty_rep = export_assembly_calculix_inp(&asm, &empty_lc, &asm_cfg, &p_asm_empty)
        .expect("exploratory asm empty bolts");
    cleanup_ccx_artifacts(&p_asm_empty);
    assert_eq!(asm_empty_rep.bolt_pretension_sections, 0);
    assert_eq!(
        asm_empty_rep.load_contract.status,
        LoadContractStatus::BlockedUnsupported
    );

    eprintln!(
        "[TEST 09 PASS] Empty bolts=0 (no fabrication), {} operating clamp traps caught, 2-body assembly release export parsed {} B31 elements",
        clamp_count, parsed_asm.b31_element_count
    );
}

#[test]
fn test_10_placement_tolerance_bounds_overly_permissive_tight_and_unholed_fail_closed() {
    let (flange13, fids) = make_bolted_flange(
        "Flange_13xM10_PlacementAudit",
        180.0,
        40.0,
        24.0,
        76.0,
        28.0,
        &[("Ring_13xM10_LK120", 120.0, 10.5, 13)],
    );
    let cfg = CalculixExportConfig {
        auto_defeature: false,
        grid_resolution: 6,
        ..CalculixExportConfig::default()
    };

    // 1. Overly permissive snap tolerance (15.0 mm on r = 60.0 mm => 25% > 5% ceiling)
    //    AND negative / NaN / +Inf snap tolerances MUST fail closed at EVERY entry point!
    for &bad_rad_tol in &[15.0_f64, 3.5, -0.5, f64::NAN, f64::INFINITY] {
        let from_err = BoltGeometryBinding::from_part_hole_pattern(
            &flange13,
            fids[0],
            24.0,
            24.0,
            bad_rad_tol,
            2.5,
        )
        .expect_err(&format!(
            "from_part_hole_pattern must reject max_radial_snap_tolerance_mm={bad_rad_tol}"
        ));
        assert!(
            from_err.contains(LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE),
            "Expected LOAD_CONTRACT_PLACEMENT_TOLERANCE for tol={bad_rad_tol}, got: {from_err}"
        );

        let mut manual_binding =
            BoltGeometryBinding::from_part_hole_pattern(&flange13, fids[0], 24.0, 24.0, 2.5, 2.5)
                .expect("valid base binding");
        manual_binding.max_radial_snap_tolerance_mm = bad_rad_tol;
        assert!(
            BoltPreloadSpec::explicit_verified_bound(
                "OverPermissive",
                13,
                120.0,
                "M10",
                "12.9",
                "SpindleFlange",
                1_800_000.0,
                manual_binding.clone(),
            )
            .is_err(),
            "explicit_verified_bound must reject tol={bad_rad_tol}"
        );

        // Even if caller mutates BoltGeometryBinding AFTER construction, 1D & CCX gates MUST block!
        let mut bypassed_bolt = BoltPreloadSpec::explicit_verified_bound(
            "BypassedPermissive",
            13,
            120.0,
            "M10",
            "12.9",
            "SpindleFlange",
            1_800_000.0,
            BoltGeometryBinding::from_part_hole_pattern(&flange13, fids[0], 24.0, 24.0, 2.5, 2.5)
                .expect("valid binding"),
        )
        .expect("valid bound bolt");
        if let Some(ref mut gb) = bypassed_bolt.geometry_binding {
            gb.max_radial_snap_tolerance_mm = bad_rad_tol;
        }
        let bypassed_lc = ScanLoadCase {
            bolts: vec![bypassed_bolt],
            ..ScanLoadCase::default()
        }
        .with_verified_operating_envelope("LC_BAD_TOL", "TEST-SPEC")
        .expect("envelope");

        let audit_1d = audit_1d_load_contract(&bypassed_lc);
        assert_eq!(audit_1d.status, LoadContractStatus::BlockedUnsupported);
        assert!(!audit_1d.is_release_grade_ready());
        assert!(audit_1d
            .discrepancies
            .iter()
            .any(|d| d.code == LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE));
        assert!(validate_tolerance_scan_release_readiness(&bypassed_lc).is_err());

        let rel_path = temp_inp_path("bad_rad_tol_rel");
        let _ = std::fs::remove_file(&rel_path);
        assert!(
            export_release_grade_calculix_inp(&flange13, &bypassed_lc, &cfg, &rel_path).is_err()
        );
        assert!(!rel_path.exists());
    }

    // 2. Actual mesh snap (~0.22 mm) exceeding a valid tight caller bound (0.05 mm) MUST fail closed
    //    (ZERO silent `.max(0.1)` widening!) while still recording exact_load_spec_match == true.
    let tight_binding =
        BoltGeometryBinding::from_part_hole_pattern(&flange13, fids[0], 24.0, 24.0, 0.05, 2.5)
            .expect("0.05 mm is a valid tight radial snap tolerance");
    let tight_bolt = BoltPreloadSpec::explicit_verified_bound(
        "TightSnap_13xM10",
        13,
        120.0,
        "M10",
        "12.9",
        "SpindleFlange",
        1_800_000.0,
        tight_binding,
    )
    .expect("tight bound bolt");
    let tight_lc = ScanLoadCase {
        bolts: vec![tight_bolt],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_TIGHT_SNAP", "TEST-SPEC")
    .expect("envelope");
    // Pure 1D has zero mesh discretization error, so 1D passes ExactMatch cleanly:
    assert_eq!(
        audit_1d_load_contract(&tight_lc).status,
        LoadContractStatus::ExactMatch
    );
    // 3D release export MUST fail closed because actual Gmsh hole-rim snap (~0.22 mm) > 0.05 mm!
    let tight_rel_p = temp_inp_path("tight_snap_rel_blocked");
    let _ = std::fs::remove_file(&tight_rel_p);
    let tight_err = export_release_grade_calculix_inp(&flange13, &tight_lc, &cfg, &tight_rel_p)
        .expect_err("0.22 mm mesh snap exceeding 0.05 mm tight tolerance MUST fail closed");
    assert!(!tight_rel_p.exists());
    assert!(
        tight_err
            .to_string()
            .contains(LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE),
        "Expected LOAD_CONTRACT_PLACEMENT_TOLERANCE, got: {tight_err}"
    );
    // Exploratory 3D export inspects exact_load_spec_match=true vs BlockedUnsupported placement!
    let tight_exp_p = temp_inp_path("tight_snap_exp");
    let tight_rep = export_calculix_inp(&flange13, &tight_lc, &cfg, &tight_exp_p)
        .expect("exploratory export with tight snap tolerance");
    let tight_txt = std::fs::read_to_string(&tight_exp_p).expect("read tight .inp");
    cleanup_ccx_artifacts(&tight_exp_p);
    assert_eq!(
        tight_rep.load_contract.status,
        LoadContractStatus::BlockedUnsupported
    );
    assert!(
        tight_rep.load_contract.exact_load_spec_match,
        "Discrete count/preload/shank are exact even when mesh snap exceeds tight 0.05 mm bound"
    );
    assert_eq!(
        tight_rep.load_contract.placement_match,
        PlacementMatchKind::UnverifiedOrOutOfTolerance
    );
    assert!(!tight_rep.load_contract.is_release_grade_ready());
    let parsed_tight = parse_generated_ccx_b31_deck(&tight_txt);
    let tight_deck_diffs = verify_parsed_ccx_b31_deck_against_load_case(&parsed_tight, &tight_lc);
    assert!(
        tight_deck_diffs
            .iter()
            .any(|d| d.code == LOAD_CONTRACT_PLACEMENT_TOLERANCE_CODE),
        "Independent deck verifier must enforce 0.05 mm radial snap tolerance without .max(0.1) clamp: {tight_deck_diffs:?}"
    );

    // 3. Un-holed solid flange (NO cut holes in B-Rep!) MUST fail CAD hole-rim verification
    //    even if a manual BoltGeometryBinding (cad_feature_id: None) claims 13x Ø10.5 mm holes!
    let (unholed_flange, _) =
        make_bolted_flange("Unholed_Flange", 180.0, 40.0, 24.0, 76.0, 28.0, &[]);
    let spoofed_unholed_binding = BoltGeometryBinding {
        cad_feature_id: None,
        cad_interface_id: "Spoofed_Unholed_LK120".into(),
        verified_hole_count: 13,
        verified_bolt_circle_dia_mm: 120.0,
        verified_hole_dia_mm: 10.5,
        flange_plane_y_mm: 24.0,
        clamped_length_mm: 24.0,
        flange_outer_radius_mm: 90.0,
        flange_inner_radius_mm: 20.0,
        max_radial_snap_tolerance_mm: 2.5,
        max_axial_snap_tolerance_mm: 2.5,
        bolt_youngs_modulus_mpa: 210_000.0,
    };
    let unholed_bolt = BoltPreloadSpec::explicit_verified_bound(
        "SpoofedUnholed_13xM10",
        13,
        120.0,
        "M10",
        "12.9",
        "SpindleFlange",
        1_800_000.0,
        spoofed_unholed_binding,
    )
    .expect("structurally consistent binding");
    let unholed_lc = ScanLoadCase {
        bolts: vec![unholed_bolt],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_UNHOLED", "TEST-SPEC")
    .expect("envelope");
    let unholed_exp_p = temp_inp_path("unholed_exp");
    let unholed_rep = export_calculix_inp(&unholed_flange, &unholed_lc, &cfg, &unholed_exp_p)
        .expect("exploratory export on un-holed solid");
    cleanup_ccx_artifacts(&unholed_exp_p);
    assert!(
        !unholed_rep.load_contract.placement_audits[0].cad_hole_rim_verified,
        "Un-holed solid flange attaching inside claimed hole void MUST fail cad_hole_rim_verified"
    );
    assert_eq!(
        unholed_rep.load_contract.status,
        LoadContractStatus::BlockedUnsupported
    );
    assert!(!unholed_rep.load_contract.is_release_grade_ready());
    let unholed_rel_p = temp_inp_path("unholed_rel_blocked");
    let _ = std::fs::remove_file(&unholed_rel_p);
    assert!(
        export_release_grade_calculix_inp(&unholed_flange, &unholed_lc, &cfg, &unholed_rel_p)
            .is_err()
    );
    assert!(!unholed_rel_p.exists());

    // 4. Direct LoadContractAudit::is_release_grade_ready() invariant hardening & legacy JSON fail-closed
    let base_valid_p = temp_inp_path("audit_invariant_base");
    let valid_binding =
        BoltGeometryBinding::from_part_hole_pattern(&flange13, fids[0], 24.0, 24.0, 2.5, 2.5)
            .expect("valid binding");
    let valid_lc = ScanLoadCase {
        bolts: vec![BoltPreloadSpec::explicit_verified_bound(
            "Valid13",
            13,
            120.0,
            "M10",
            "12.9",
            "SpindleFlange",
            1_800_000.0,
            valid_binding,
        )
        .expect("valid bolt")],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_VALID_INV", "TEST-SPEC")
    .expect("envelope");
    let valid_rep = export_release_grade_calculix_inp(&flange13, &valid_lc, &cfg, &base_valid_p)
        .expect("valid release export");
    cleanup_ccx_artifacts(&base_valid_p);
    assert!(valid_rep.load_contract.is_release_grade_ready());

    // (a) Claiming ExactMatch with non-zero radial snap error MUST fail is_release_grade_ready()
    let mut fake_exact = valid_rep.load_contract.clone();
    fake_exact.status = LoadContractStatus::ExactMatch;
    fake_exact.placement_match = PlacementMatchKind::ExactCoincident;
    assert!(!fake_exact.is_release_grade_ready());

    // (b1) Single-bolt lever-arm bound > 3.5% MUST fail is_release_grade_ready() even when <= 2.5 mm caller tol!
    let mut bad_lever = valid_rep.load_contract.clone();
    bad_lever.placement_audits[0].max_radial_snap_error_mm = 2.4; // 4.0% of 60 mm > 3.5% cap (yet <= 2.5 mm caller tol)
    bad_lever.placement_audits[0].relative_bending_lever_arm_bound = 2.4 / 60.0;
    assert!(!bad_lever.is_release_grade_ready());

    // (b2) Ring-averaged radial bias > 1.5% MUST fail is_release_grade_ready() even when max snap <= 3.5%!
    let mut bad_mean_bias = valid_rep.load_contract.clone();
    bad_mean_bias.placement_audits[0].mean_actual_radius_mm = 61.2; // +2.0% systematic bias > 1.5% cap
    bad_mean_bias.placement_audits[0].mean_radius_relative_bias = 1.2 / 60.0;
    assert!(!bad_mean_bias.is_release_grade_ready());

    // (c) cad_hole_rim_verified == false MUST fail is_release_grade_ready()
    let mut bad_rim = valid_rep.load_contract.clone();
    bad_rim.placement_audits[0].cad_hole_rim_verified = false;
    assert!(!bad_rim.is_release_grade_ready());

    // (d) exact_load_spec_match == false MUST fail is_release_grade_ready()
    let mut bad_spec = valid_rep.load_contract.clone();
    bad_spec.exact_load_spec_match = false;
    assert!(!bad_spec.is_release_grade_ready());

    // (e) Legacy LoadContractAudit JSON without placement_audits/exact_load_spec_match fails closed
    let mut legacy_val = serde_json::to_value(&valid_rep.load_contract).expect("serialize audit");
    if let Some(obj) = legacy_val.as_object_mut() {
        obj.remove("exact_load_spec_match");
        obj.remove("placement_match");
        obj.remove("placement_audits");
    }
    let legacy_audit: LoadContractAudit =
        serde_json::from_value(legacy_val).expect("deserialize legacy LoadContractAudit");
    assert!(!legacy_audit.is_release_grade_ready());

    // 5. Rotated CAD CircularHolePattern (start_angle_deg = 15.0 deg) MUST align with actual CAD
    //    hole centers and pass CAD hole-rim verification + ExactLoadWithinPlacementTolerance!
    let (mut rot_flange, _) =
        make_bolted_flange("Rotated_6xM10_Flange", 180.0, 40.0, 24.0, 76.0, 28.0, &[]);
    let rot_fid = rot_flange.push_feature(
        "RotRing_6xM10_Start15deg",
        FeatureKind::CircularHolePattern {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            bolt_circle_dia_mm: 120.0,
            hole_dia_mm: 10.5,
            count: 6,
            start_angle_deg: 15.0,
            depth_mm: 28.0,
            through_all: true,
        },
    );
    let rot_binding =
        BoltGeometryBinding::from_part_hole_pattern(&rot_flange, rot_fid, 24.0, 24.0, 2.5, 2.5)
            .expect("rotated ring binding");
    let rot_lc = ScanLoadCase {
        bolts: vec![BoltPreloadSpec::explicit_verified_bound(
            "Rot6xM10",
            6,
            120.0,
            "M10",
            "12.9",
            "SpindleFlange",
            1_800_000.0,
            rot_binding,
        )
        .expect("rotated bolt")],
        ..ScanLoadCase::default()
    }
    .with_verified_operating_envelope("LC_ROT_15DEG", "TEST-SPEC")
    .expect("envelope");
    let rot_p = temp_inp_path("rot_15deg_release");
    let rot_rep = export_release_grade_calculix_inp(&rot_flange, &rot_lc, &cfg, &rot_p)
        .expect("rotated start_angle_deg=15deg hole pattern must pass release export");
    cleanup_ccx_artifacts(&rot_p);
    assert_eq!(
        rot_rep.load_contract.status,
        LoadContractStatus::ExactLoadWithinPlacementTolerance
    );
    assert!(rot_rep.load_contract.is_release_grade_ready());
    assert!(rot_rep.load_contract.placement_audits[0].cad_hole_rim_verified);

    eprintln!(
        "[TEST 10 PASS] Overly permissive snap tol (15mm/3.5mm/neg/NaN/Inf), tight 0.05mm snap exceed, un-holed flange rim spoof, 5 audit tamper invariants, and 15deg rotated hole pattern all verified"
    );
}
