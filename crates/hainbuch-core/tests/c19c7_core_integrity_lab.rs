//! Cycle 19C7 (`v19.25.12-Kandidat`) Core Integrity Regression Lab.
//!
//! BEFORE-RED -> AFTER-GREEN tests for Bugs #6, #7, #10, #11, #12, #15-CORE, and #20-CORE.

use hainbuch_core::cam::{
    generate_cam_program, validate_controller_modal_states, CamConfig, PostProcessor,
};
use hainbuch_core::document::export_part_cad_checked;
use hainbuch_core::drawing::{generate_drawing, DrawingDocument, SheetSize};
use hainbuch_core::metrology::{
    run_3d_tolerance_monte_carlo, BalancingAxis, Iso1940Grade, MonteCarlo3DConfig,
};
use hainbuch_core::optimizer::{apply_auto_balance_hole, AutoBalanceConfig};
use hainbuch_core::rotordynamics::{compute_campbell_diagram, CampbellConfig};
use hainbuch_core::threads::ThreadDetectionSource;
use hainbuch_core::verify::{
    verify_part_engineering, CheckStatus, EngineeringSpec, OverallEngineeringVerdict,
};
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;
use std::path::PathBuf;

fn load_dn110() -> PartDocument {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/spannflansch_dn110.hcad");
    PartDocument::load_from_file(&path).expect("load examples/spannflansch_dn110.hcad")
}

#[test]
fn bug06_verify_min_wall_999_must_fail_on_dn110() {
    let doc = load_dn110();
    let spec_impossible = EngineeringSpec {
        min_wall_thickness_mm: 999.0,
        ..EngineeringSpec::default()
    };
    let rep = verify_part_engineering(&doc, &spec_impossible, 0.25);
    assert_eq!(
        rep.verdict,
        CheckStatus::Fail,
        "verify --min-wall 999 on DN110 (OD 110 x H 46 mm) MUST FAIL, got verdict={:?}, overall={:?}, checks={:?}",
        rep.verdict,
        rep.overall_verdict,
        rep.checks
    );
    assert_eq!(rep.overall_verdict, OverallEngineeringVerdict::Fail);
    assert!(!rep.overall_passed);
    assert!(rep.failed_count >= 1);

    // Positive control: min_wall = 1.0 mm on DN110 MUST PASS!
    let spec_valid = EngineeringSpec {
        min_wall_thickness_mm: 1.0,
        ..EngineeringSpec::default()
    };
    let rep_ok = verify_part_engineering(&doc, &spec_valid, 0.25);
    assert_eq!(
        rep_ok.verdict,
        CheckStatus::Pass,
        "Positive control DN110 min_wall=1.0 mm must PASS, got {:?}",
        rep_ok.checks
    );
    assert_eq!(rep_ok.overall_verdict, OverallEngineeringVerdict::Pass);
    assert!(rep_ok.overall_passed);
}

#[test]
fn bug07_auto_balance_missed_g2_5_target_must_not_commit_unconfirmed_bore() {
    // Heavily unbalanced Ø120 x 60 mm rotor with a big off-center Ø36 x 45 mm cutout at X=+32 mm
    // while restricting balance holes to max Ø6 x 8 mm -> physically impossible to hit G2.5 (residual >> G100)!
    let mut doc = PartDocument::empty("Severely_Unbalanced_Rotor");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 60.0, false);
    let sk_id = doc.push_feature(
        "Skizze_Rotor",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Rotor_Body",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 60.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_cut = Sketch2D::new();
    sk_cut.add_circle(32.0, 0.0, 18.0, false);
    let sk_cut_id = doc.push_feature(
        "Skizze_Grosses_Loch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 60.0),
            plane_feature_id: None,
            sketch: sk_cut,
        },
    );
    doc.push_feature(
        "Exzentrischer_Ausschnitt",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_cut_id,
            depth_mm: 45.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    let feat_count_before = doc.features.len();

    let cfg = AutoBalanceConfig {
        rpm: 6000.0,
        axis: BalancingAxis::Y,
        target_grade: Iso1940Grade::G2_5,
        drill_from_top: false,
        max_hole_dia_mm: 6.0,
        max_hole_depth_mm: 8.0,
        min_wall_margin_mm: 6.0,
    };
    let res = apply_auto_balance_hole(&mut doc, &cfg).expect("apply_auto_balance_hole");
    assert!(
        res.before.balancing_g_mm_s > 100.0,
        "Expected heavily unbalanced starting rotor (> G100), got {:.2} mm/s",
        res.before.balancing_g_mm_s
    );
    assert!(
        !res.applied,
        "When target G2.5 is severely missed (after G_stat={:.2}, G_dyn={:.2}, grade={}), core MUST NOT commit unconfirmed bore! summary={}",
        res.after.balancing_g_mm_s,
        res.after.dynamic_g_mm_s,
        res.after.balancing_grade,
        res.summary_de
    );
    assert_eq!(
        doc.features.len(),
        feat_count_before,
        "Missed target G2.5 MUST leave document features untouched (no unconfirmed bore written)"
    );
    assert!(res.feature_id_added.is_none());
}

#[test]
fn bug10_heuristic_dn110_bore_json_must_carry_explicit_verified_and_inferred_flags() {
    let doc = load_dn110();
    let out = doc.rebuild(0.25);
    assert!(!out.has_errors());
    let heuristics: Vec<_> = out
        .detected_threads
        .iter()
        .filter(|t| t.source == ThreadDetectionSource::IsoCoreDrillMatch)
        .collect();
    assert!(
        !heuristics.is_empty(),
        "Expected Ø10.5 heuristic core-drill hints on DN110"
    );
    for t in &heuristics {
        let val = serde_json::to_value(t).expect("serialize DetectedThread");
        assert_eq!(
            val.get("verified"),
            Some(&serde_json::json!(false)),
            "Heuristic Ø10.5 bore MUST serialize explicit verified=false, got: {val}"
        );
        assert_eq!(
            val.get("is_authoritative"),
            Some(&serde_json::json!(false)),
            "Heuristic Ø10.5 bore MUST serialize explicit is_authoritative=false, got: {val}"
        );
        assert_eq!(
            val.get("inferred"),
            Some(&serde_json::json!(true)),
            "Heuristic Ø10.5 bore MUST serialize explicit inferred=true, got: {val}"
        );
    }
}

#[test]
fn bug11_fanuc_nc_must_emit_g98_or_g99_and_validator_must_reject_missing_return_plane() {
    let doc = load_dn110();
    let out = doc.rebuild(0.25);
    let cfg = CamConfig {
        post_processor: PostProcessor::IsoFanuc,
        ..CamConfig::default()
    };
    let cam = generate_cam_program(&doc, &out.mesh, &out.mass_props, &cfg);
    assert!(
        cam.gcode.contains("G83 "),
        "DN110 Fanuc NC should contain G83 drilling cycles"
    );
    let g98_g99_count = cam.gcode.matches("G98").count() + cam.gcode.matches("G99").count();
    assert!(
        g98_g99_count > 0,
        "Fanuc NC with canned drilling cycles MUST emit G98/G99 return-plane mode, found 0 occurrences"
    );

    // Negative test: Fanuc canned cycle missing G98/G99 MUST be rejected by modal validator!
    let fanuc_missing_g98_g99 = "\
%\nO1001 (MISSING G98 G99)\n(NICHT MASCHINENGEPRUEFT)\n\
G90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T04 M06\nG43 H04 Z50.000\nS1500 M03\n\
G83 X10.000 Y0.000 Z-10.000 R2.000 Q4.0 F200\n\
G80\nG00 Z50.000\nM05\nG49\nM30\n%\n";
    let errs = validate_controller_modal_states(fanuc_missing_g98_g99, PostProcessor::IsoFanuc);
    assert!(
        errs.iter().any(|e| e.contains("G98") && e.contains("G99")),
        "Fanuc modal validator MUST flag canned cycle missing G98/G99 return plane, got: {errs:?}"
    );
}

#[test]
fn bug12_iges_roundtrip_must_emit_explicit_loss_warning() {
    let doc = load_dn110();
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().expect("dn110 solid");
    let orig_features = doc.features.len();
    assert!(orig_features >= 9, "DN110 has >= 9 parametric features");

    let iges_path = std::env::temp_dir().join(format!(
        "hainbuch_c19c7_bug12_iges_{}.igs",
        std::process::id()
    ));
    export_part_cad_checked(&doc, solid, "iges", &iges_path, None).expect("export IGES");
    let (iges_doc, iges_out) =
        PartDocument::import_from_cad_file(&iges_path, 0.25).expect("import IGES");
    let _ = std::fs::remove_file(&iges_path);

    assert_eq!(iges_doc.features.len(), 1);
    assert!(
        iges_out
            .diagnostics
            .iter()
            .any(|d| d.message.contains("IGES")),
        "IGES import MUST emit an explicit lossy-interchange warning diagnostic (features collapsed {orig_features} -> 1), got diagnostics={:?}",
        iges_out.diagnostics
    );
}

#[test]
fn bug15_drawing_dn110_gdt_and_title_block_zero_overlap_and_clipping() {
    let doc = load_dn110();
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().expect("dn110 solid");

    // 1. A4 Landscape with DN110's 4 PMI GD&T callouts
    let cfg_a4 = DrawingDocument::for_part(&doc);
    assert_eq!(cfg_a4.gdt_callouts.len(), 4);
    let drw_a4 = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_a4,
    );

    // Check top view bottom edge vs GD&T block top edge in SVG!
    let top_view = drw_a4
        .views
        .iter()
        .find(|v| v.name == "top")
        .expect("top view");
    let top_h_mm = (top_view.hlr.max_y - top_view.hlr.min_y) * top_view.scale;
    let top_bottom_y = top_view.center_mm[1] + top_h_mm * 0.56;

    // Extract Y of "FORM- &amp; LAGETOLERANZEN" header text in SVG
    let gdt_hdr_line = drw_a4
        .svg
        .lines()
        .find(|l| l.contains("FORM- &amp; LAGETOLERANZEN"))
        .expect("GD&T header in SVG");
    let y_pos_idx = gdt_hdr_line.find("y=\"").expect("y attr") + 3;
    let y_end_idx = gdt_hdr_line[y_pos_idx..].find('"').expect("y end") + y_pos_idx;
    let gdt_hdr_y: f64 = gdt_hdr_line[y_pos_idx..y_end_idx]
        .parse()
        .expect("parse gdt_hdr_y");
    let gdt_top_y = gdt_hdr_y - 3.0;
    assert!(
        top_bottom_y <= gdt_top_y,
        "Top view (bottom={top_bottom_y:.2} mm) MUST NOT overlap GD&T table (top={gdt_top_y:.2} mm)! top_center={:?}, scale={}",
        top_view.center_mm,
        top_view.scale
    );

    // 2. Check A3 Landscape scale is generous (1:1 for 110x46 flange, not tiny 1:2!)
    let mut cfg_a3 = DrawingDocument::for_part(&doc);
    cfg_a3.sheet_size = SheetSize::A3Landscape;
    let drw_a3 = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_a3,
    );
    assert!(
        drw_a3.scale >= 1.0,
        "DN110 (110x46 mm) on ISO A3 (420x297 mm) must scale generously (>= 1:1), got {} ({})",
        drw_a3.scale,
        drw_a3.scale_label
    );
}

#[test]
fn bug20_tolerance_128_samples_and_campbell_only_operational_release() {
    // Sub-check A: requested 128 samples MUST execute 128 samples, NOT silently bumped to 200!
    let mc_cfg = MonteCarlo3DConfig {
        sample_count: 128,
        ..MonteCarlo3DConfig::default()
    };
    let mc_rep = run_3d_tolerance_monte_carlo(&mc_cfg);
    assert_eq!(
        mc_rep.sample_count, 128,
        "Requested sample_count=128 MUST NOT be silently overridden to 200 (got {})",
        mc_rep.sample_count
    );

    // Sub-check B: standalone reduced 1D Campbell (campbell_only without 3D/physical validation)
    // MUST NOT grant operational_release_allowed = true!
    let doc = load_dn110();
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().expect("dn110 solid");
    let inertia = solid.inertia_tensor();
    let cb = compute_campbell_diagram(
        &out.mass_props,
        &inertia,
        doc.material.density_g_cm3(),
        &CampbellConfig {
            operating_rpm: 8_000.0,
            max_rpm: 24_000.0,
            ..CampbellConfig::default()
        },
    );
    assert!(
        !cb.operational_release_allowed,
        "Standalone reduced 1D campbell_only without 3D/physical validation MUST set operational_release_allowed=false (got true, verdict={:?})",
        cb.overall_verdict
    );
    assert!(
        cb.within_reduced_1d_operating_envelope,
        "Reduced 1D screening envelope telemetry must stay true at legitimate 8000 rpm"
    );
    assert_eq!(cb.overall_verdict, OverallEngineeringVerdict::NotVerified);

    // Sub-check C: ToleranceScanReport when no CAD-bound PMI exists (fallback chuck template
    // defaults on unannotated part / empty specs) explicitly exposes
    // `using_exploratory_template_defaults = true`, `pmi_bound_spec_count = 0`, clear warning,
    // and executes exact requested `sample_count = 128`.
    let unannotated = PartDocument::sample_hainbuch_flange();
    let unannotated_out = unannotated.rebuild(0.25);
    let (lc_tpl, specs_tpl) =
        hainbuch_core::tolerance_scan::infer_scan_params_from_part(&unannotated);
    let scan_tpl = hainbuch_core::tolerance_scan::run_tolerance_scan_with_context(
        &unannotated,
        &unannotated_out,
        &lc_tpl,
        &specs_tpl,
        128,
        0,
    );
    assert_eq!(scan_tpl.sample_count, 128);
    assert!(scan_tpl.using_exploratory_template_defaults);
    assert_eq!(scan_tpl.pmi_bound_spec_count, 0);
    assert!(!scan_tpl.all_tolerances_bound);
    assert!(!scan_tpl.release_grade_tolerance_verified);
    assert!(scan_tpl
        .exploratory_template_warning
        .as_deref()
        .is_some_and(
            |w| w.contains(hainbuch_core::tolerance_scan::TOLERANCE_SPEC_EXPLORATORY_DEFAULT_CODE)
        ));

    // Also verify DN110 (unbound legacy PMI) reports `pmi_bound_spec_count == 0` and exact `128` samples.
    let (lc_dn, specs_dn) = hainbuch_core::tolerance_scan::infer_scan_params_from_part(&doc);
    let scan_dn = hainbuch_core::tolerance_scan::run_tolerance_scan_with_context(
        &doc, &out, &lc_dn, &specs_dn, 128, 0,
    );
    assert_eq!(scan_dn.sample_count, 128);
    assert_eq!(scan_dn.pmi_bound_spec_count, 0);
    assert!(!scan_dn.all_tolerances_bound);
    assert!(!scan_dn.release_grade_tolerance_verified);
}

#[test]
fn c19c7_extended_api_contracts_version_optimizer_threads_cam_iges_drawing() {
    // 1. Single-source version module (`hainbuch_core::version`)
    use hainbuch_core::version;
    assert_eq!(version::CARGO_VERSION, "19.4.0");
    assert_eq!(version::CYCLE_TAG, "19C11");
    assert_eq!(version::CANDIDATE_VERSION, "v19.25.16-Kandidat");
    assert_eq!(version::display_version_short(), "19.4.0 (19C11)");
    assert_eq!(
        version::display_version_long(),
        "19.4.0 (Zyklus 19C11 / v19.25.16-Kandidat)"
    );
    assert_eq!(
        version::display_version_badge(),
        "HAINBUCH CAD 19.4.0 (19C11)"
    );
    assert_eq!(version::display_version_badge_compact(), "HAINBUCH 19C11");
    assert_eq!(
        version::display_version_about_title(),
        "HAINBUCH CAD v19.4.0 (Zyklus 19C11 / v19.25.16-Kandidat)"
    );
    assert_eq!(
        version::display_version_about_subtitle(),
        "Cargo-Basis: 19.4.0 | Entwicklungsstand: Zyklus 19C11 (nicht veröffentlicht)"
    );
    assert_eq!(
        version::window_title_for_doc(Some("Spannflansch_DN110"), true),
        "Hainbuch CAD 19.4.0 (19C11) — Spannflansch_DN110 *"
    );

    // 2. Auto-balance verified report (`BalancingOptimizationReport`)
    let mut rotor = PartDocument::empty("Verified_Missed_Target_Rotor");
    rotor.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 60.0, false);
    let sk_id = rotor.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    rotor.push_feature(
        "Cyl",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 60.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut skc = Sketch2D::new();
    skc.add_circle(32.0, 0.0, 18.0, false);
    let skc_id = rotor.push_feature(
        "SkCut",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 60.0),
            plane_feature_id: None,
            sketch: skc,
        },
    );
    rotor.push_feature(
        "Cut",
        FeatureKind::ExtrudeCut {
            sketch_id: skc_id,
            depth_mm: 45.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    let before_n = rotor.features.len();
    let report = hainbuch_core::optimizer::auto_balance_part_verified(
        &mut rotor,
        &AutoBalanceConfig {
            rpm: 6000.0,
            axis: BalancingAxis::Y,
            target_grade: Iso1940Grade::G2_5,
            drill_from_top: false,
            max_hole_dia_mm: 6.0,
            max_hole_depth_mm: 8.0,
            min_wall_margin_mm: 6.0,
        },
    )
    .expect("auto_balance_part_verified");
    assert!(!report.target_achieved);
    assert!(!report.committed);
    assert!(!report.applied);
    assert!(!report.passed);
    assert_eq!(report.overall_verdict, OverallEngineeringVerdict::Fail);
    assert!(report.residual_effective_g_mm_s > 100.0);
    assert!(report.residual_grade_achieved.contains("100"));
    assert!(!report.failure_reasons.is_empty());
    assert_eq!(rotor.features.len(), before_n);

    // 3. Threads fail-closed deserialization: spoofed `verified: true` on `IsoCoreDrillMatch` MUST fail closed!
    let exp_thread = hainbuch_core::threads::DetectedThread::explicit(
        1,
        "M10",
        10.0,
        1.5,
        8.5,
        20.0,
        [0.0; 3],
        [0.0, 1.0, 0.0],
        true,
        false,
        false,
    );
    let exp_json = serde_json::to_value(&exp_thread).expect("serialize explicit thread");
    assert_eq!(exp_json["verified"], true);
    assert_eq!(exp_json["is_authoritative"], true);
    assert_eq!(exp_json["inferred"], false);

    let mut spoofed = exp_json.clone();
    spoofed["source"] = serde_json::json!("IsoCoreDrillMatch");
    spoofed["verified"] = serde_json::json!(true);
    spoofed["is_authoritative"] = serde_json::json!(true);
    spoofed["inferred"] = serde_json::json!(false);
    let parsed_spoofed: hainbuch_core::threads::DetectedThread =
        serde_json::from_value(spoofed).expect("deserialize spoofed thread");
    assert!(!parsed_spoofed.verified);
    assert!(!parsed_spoofed.is_authoritative);
    assert!(parsed_spoofed.inferred);

    // 4. Fanuc canned-cycle G98/G99 conflict + Siemens/Heidenhain zero leakage
    let fanuc_conflict = "\
%\nO1002 (CONFLICT)\n(NICHT MASCHINENGEPRUEFT)\n\
G90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T04 M06\nG43 H04 Z50.000\nS1500 M03\n\
G81 G98 G99 X10.000 Y0.000 Z-10.000 R2.000 F200\n\
G80\nG00 Z50.000\nM05\nG49\nM30\n%\n";
    let conflict_errs = validate_controller_modal_states(fanuc_conflict, PostProcessor::IsoFanuc);
    assert!(
        conflict_errs
            .iter()
            .any(|e| e.contains("G98") && e.contains("G99")),
        "Conflicting G98+G99 in same block must be rejected: {conflict_errs:?}"
    );
    let doc = load_dn110();
    let out = doc.rebuild(0.25);
    for post in [
        PostProcessor::IsoFanuc,
        PostProcessor::Siemens840D,
        PostProcessor::HeidenhainTnc,
    ] {
        let cam = generate_cam_program(
            &doc,
            &out.mesh,
            &out.mass_props,
            &CamConfig {
                post_processor: post,
                ..CamConfig::default()
            },
        );
        assert!(
            cam.controller_modal_errors.is_empty(),
            "{post:?} DN110 must have 0 modal errors, got: {:?}",
            cam.controller_modal_errors
        );
        if post != PostProcessor::IsoFanuc {
            assert!(
                !cam.gcode.contains("G98") && !cam.gcode.contains("G99"),
                "{post:?} must NOT leak ISO G98/G99 tokens"
            );
        }
    }

    // 5. IGES structured `NeutralInterchangeLossReport` on export & import
    let solid = out.solid.as_ref().expect("dn110 solid");
    let iges_path = std::env::temp_dir().join(format!(
        "hainbuch_c19c7_ext_iges_{}.igs",
        std::process::id()
    ));
    let (fmt, exp_loss) = hainbuch_core::document::export_part_cad_checked_with_report(
        &doc, solid, "iges", &iges_path, None,
    )
    .expect("export IGES with loss report");
    assert_eq!(
        fmt,
        hainbuch_core::step_validation::CanonicalExportFormat::Iges
    );
    assert!(exp_loss.lossy_neutral_format);
    assert!(!exp_loss.preserves_parametric_features);
    assert!(!exp_loss.preserves_analytic_surfaces);
    assert!(!exp_loss.preserves_threads_and_pmi);
    assert!(!exp_loss.preserves_material);
    assert_eq!(exp_loss.original_feature_count, 11);
    assert_eq!(exp_loss.resulting_feature_count, 1);
    assert_eq!(exp_loss.dropped_parametric_features, 10);
    assert!(!exp_loss.warnings.is_empty());

    let (iges_doc, iges_out) =
        PartDocument::import_from_cad_file(&iges_path, 0.25).expect("import IGES");
    let imp_loss =
        hainbuch_core::document::assess_neutral_import_loss(&iges_doc, &iges_path, Some(&iges_out));
    let _ = std::fs::remove_file(&iges_path);
    assert!(imp_loss.lossy_neutral_format);
    assert!(!imp_loss.preserves_analytic_surfaces);
    assert!(!imp_loss.warnings.is_empty());
}
