//! Cycle 19B2 Offline CAM Safety, Unremoved-Stock, Controller-Modal & Tap-Eligibility Lab.
//!
//! Offline safety regression suite only — ZERO real machine run, ZERO machine release claim!
//! Covers:
//! - Point 4: Fail-closed CAM export safety gate (`CamExportSafetyVerdict`, `CamBuildIdentity`,
//!   `validate_cam_export_safety`, `write_verified_cam_gcode_file`) with atomic writes and
//!   100 % untouched sentinel preservation on every blocked path.
//! - Point 5: Finishing without roughing (43 mm unremoved raw stock on 61 mm stock top -> 18 mm
//!   finishing floor) fail-closed blocked (`BlockedUnremovedStock`) vs. fully roughed positive control.
//! - Point 6: Controller-specific block-by-block modal-state & tool-change transition validator
//!   for ISO/Fanuc (ISO 6983-1 / FANUC 0i-MF Plus & 31i-B5), Siemens SINUMERIK 840D sl, and
//!   Heidenhain TNC 640 Klartext — positive & negative regressions for all 3 controllers.
//! - Point 7: CAM tap eligibility (`ExplicitFeature` / `Modeled3DHelix` only; smooth Ø10.5 bores
//!   never emit `G84`/`CYCLE84`/`CYCL DEF 207`).

use hainbuch_core::cam::{
    compute_cam_build_identity, default_tool_library, generate_cam_program,
    generate_cam_program_with_identity, mark_cam_result_cancelled, validate_cam_export_safety,
    validate_controller_modal_states, validate_toolpath_safety, write_verified_cam_gcode_file,
    CamConfig, CamExportSafetyVerdict, CamExportStatus, CamResult, FixtureBox, MachineEnvelope,
    PostProcessor, ToolpathSegment,
};
use hainbuch_core::cam_advanced::TriDexelVerificationReport;
use hainbuch_core::ThreadDetectionSource;
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

static TEST_DIR_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        let seq = TEST_DIR_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_cam_safety_lab_{tag}_{}_{}",
            std::process::id(),
            seq
        ));
        std::fs::create_dir_all(&dir).expect("create temp test dir");
        Self { path: dir }
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn build_chamfered_tilted_and_threaded_part() -> (PartDocument, hainbuch_core::RebuildOutput) {
    let mut doc = PartDocument::empty("CamModal3Plus2Part");
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
    let sk_id = doc.push_feature(
        "SkBase",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, -10.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Base",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc.push_feature(
        "Chamfer",
        FeatureKind::Chamfer {
            edge_ids: Vec::new(),
            edge_signatures: Vec::new(),
            distance_mm: 6.0,
        },
    );
    doc.push_feature(
        "VertHole",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, -10.0),
            x_mm: 0.0,
            y_mm: 0.0,
            diameter_mm: 8.0,
            depth_mm: 20.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    doc.push_feature(
        "HorizLHM8",
        FeatureKind::Thread {
            face_id: 0,
            face_signature: None,
            plane: PlaneRef::new(BasePlane::Front, 16.0),
            x_mm: 10.0,
            y_mm: 5.0,
            designation: "M8".into(),
            nominal_dia_mm: 8.0,
            pitch_mm: 1.25,
            length_mm: 14.0,
            through_all: false,
            is_internal: true,
            left_hand: true,
            modeled_3d: false,
            add_chamfer_lead: false,
        },
    );
    let out = doc.rebuild(0.3);
    assert!(!out.has_errors(), "rebuild errors: {:?}", out.diagnostics);
    (doc, out)
}

#[test]
fn p4_collision_and_unsafe_export_gate_fail_closed_and_preserves_sentinel_file() {
    let tmp = TempDirGuard::new("p4_export_gate");
    let sentinel_path = tmp.path.join("existing_sentinel.nc");
    let sentinel_bytes = b"SENTINEL_UNTOUCHED_DO_NOT_OVERWRITE_V19_25B2\n";
    std::fs::write(&sentinel_path, sentinel_bytes).expect("write sentinel");

    let non_existent_path = tmp.path.join("must_not_be_created.nc");

    let flange = PartDocument::sample_hainbuch_flange();
    let out = flange.rebuild(0.25);

    // 1. Fixture collision -> BlockedCollision, 0 bytes written, sentinel 100 % untouched, diagnostic segments readable
    let cfg_col = CamConfig {
        fixtures: vec![FixtureBox {
            name: "SpannpratzeKollision".into(),
            min_cad: [-65.0, 0.0, -30.0],
            max_cad: [65.0, 50.0, 30.0],
        }],
        ..CamConfig::default()
    };
    let mut cam_col = generate_cam_program_with_identity(
        &flange,
        out.solid.as_ref(),
        &out.mesh,
        &out.mass_props,
        &cfg_col,
        7,
    );
    assert!(!cam_col.safety.fixture_collisions.is_empty());
    assert!(!cam_col.safety.envelope_checks_passed);
    assert!(!cam_col.export_safety.export_allowed);
    assert_eq!(
        cam_col.export_safety.status,
        CamExportStatus::BlockedCollision
    );
    assert!(
        !cam_col.segments.is_empty(),
        "3D diagnostic segments must remain readable even when NC export is blocked"
    );
    assert!(cam_col
        .exportable_gcode(cam_col.build_identity.as_ref())
        .is_err());
    assert!(write_verified_cam_gcode_file(
        &sentinel_path,
        &cam_col,
        cam_col.build_identity.as_ref()
    )
    .is_err());
    assert!(write_verified_cam_gcode_file(
        &non_existent_path,
        &cam_col,
        cam_col.build_identity.as_ref()
    )
    .is_err());
    assert_eq!(
        std::fs::read(&sentinel_path).expect("read sentinel"),
        sentinel_bytes,
        "sentinel must remain 100 % untouched on collision block"
    );
    assert!(
        !non_existent_path.exists(),
        "blocked export must not create target file"
    );

    // Tamper resilience: flipping cached export_allowed = true must NEVER bypass live validate_cam_export_safety
    cam_col.export_safety.export_allowed = true;
    cam_col.export_safety.status = CamExportStatus::SafeDraftExportable;
    cam_col.export_safety.blocking_reasons.clear();
    let recheck = validate_cam_export_safety(&cam_col, cam_col.build_identity.as_ref());
    assert!(!recheck.export_allowed);
    assert_eq!(recheck.status, CamExportStatus::BlockedCollision);
    assert!(write_verified_cam_gcode_file(
        &sentinel_path,
        &cam_col,
        cam_col.build_identity.as_ref()
    )
    .is_err());
    assert_eq!(
        std::fs::read(&sentinel_path).expect("read sentinel"),
        sentinel_bytes
    );

    // 2. Travel violation -> BlockedTravelOrSyntax
    let cfg_travel = CamConfig {
        machine_envelope: MachineEnvelope {
            x_min: -10.0,
            x_max: 10.0,
            y_min: -10.0,
            y_max: 10.0,
            z_min: -10.0,
            z_max: 10.0,
        },
        ..CamConfig::default()
    };
    let cam_travel = generate_cam_program_with_identity(
        &flange,
        out.solid.as_ref(),
        &out.mesh,
        &out.mass_props,
        &cfg_travel,
        7,
    );
    assert!(!cam_travel.safety.travel_violations.is_empty());
    assert_eq!(
        cam_travel.export_safety.status,
        CamExportStatus::BlockedTravelOrSyntax
    );
    assert!(!cam_travel.export_safety.export_allowed);
    assert!(write_verified_cam_gcode_file(&sentinel_path, &cam_travel, None).is_err());

    // 3. Safe positive control + identity binding + stale/cancelled/tridexel checks
    let cfg_ok = CamConfig::default();
    let cam_ok = generate_cam_program_with_identity(
        &flange,
        out.solid.as_ref(),
        &out.mesh,
        &out.mass_props,
        &cfg_ok,
        42,
    );
    assert!(
        cam_ok.export_safety.is_safe_to_export(),
        "safe flange draft must be exportable, got: {:?}",
        cam_ok.export_safety
    );
    let expected_id = compute_cam_build_identity(
        &flange,
        out.solid.as_ref(),
        &out.mesh,
        &out.mass_props,
        &cfg_ok,
        42,
    );
    assert_eq!(cam_ok.build_identity.as_ref(), Some(&expected_id));

    // 3a. Revision mismatch -> BlockedStaleOrMissing
    let stale_rev_id = compute_cam_build_identity(
        &flange,
        out.solid.as_ref(),
        &out.mesh,
        &out.mass_props,
        &cfg_ok,
        43,
    );
    let stale_v = validate_cam_export_safety(&cam_ok, Some(&stale_rev_id));
    assert!(!stale_v.export_allowed);
    assert_eq!(stale_v.status, CamExportStatus::BlockedStaleOrMissing);
    assert!(write_verified_cam_gcode_file(&sentinel_path, &cam_ok, Some(&stale_rev_id)).is_err());

    // 3b. Geometry B-Rep SHA-256 mismatch (changed Flansch_H = 22 mm) -> BlockedStaleOrMissing
    let mut flange_mod = PartDocument::sample_hainbuch_flange();
    flange_mod.set_parameter("Flansch_H", "22", "mm", "Geaenderte Flanschhoehe");
    let out_mod = flange_mod.rebuild(0.25);
    let mod_geom_id = compute_cam_build_identity(
        &flange_mod,
        out_mod.solid.as_ref(),
        &out_mod.mesh,
        &out_mod.mass_props,
        &cfg_ok,
        42,
    );
    assert_ne!(
        expected_id.geometry_brep_sha256, mod_geom_id.geometry_brep_sha256,
        "geometry edit MUST change geometry_brep_sha256"
    );
    let geom_stale = validate_cam_export_safety(&cam_ok, Some(&mod_geom_id));
    assert_eq!(geom_stale.status, CamExportStatus::BlockedStaleOrMissing);

    // 3c. Config/material mismatch -> BlockedStaleOrMissing
    let mut flange_alu = PartDocument::sample_hainbuch_flange();
    flange_alu.material = MaterialKind::Aluminum6061;
    let alu_id = compute_cam_build_identity(
        &flange_alu,
        out.solid.as_ref(),
        &out.mesh,
        &out.mass_props,
        &cfg_ok,
        42,
    );
    assert_ne!(expected_id.cam_config_sha256, alu_id.cam_config_sha256);
    assert_eq!(
        validate_cam_export_safety(&cam_ok, Some(&alu_id)).status,
        CamExportStatus::BlockedStaleOrMissing
    );

    // 3d. Tri-Dexel failure on otherwise safe CamResult -> BlockedCollision
    let mut cam_tri = cam_ok.clone();
    cam_tri.safety.tridexel_verification = Some(TriDexelVerificationReport {
        pitch_mm: 1.0,
        initial_volume_mm3: 100_000.0,
        remaining_volume_mm3: 50_000.0,
        removed_volume_mm3: 50_000.0,
        rapid_stock_collisions: 1,
        holder_shank_collisions: 0,
        finish_part_gouges: 2,
        max_gouge_depth_mm: 1.4,
        safe_for_simulation: false,
    });
    assert_eq!(
        validate_cam_export_safety(&cam_tri, Some(&expected_id)).status,
        CamExportStatus::BlockedCollision
    );
    assert!(write_verified_cam_gcode_file(&sentinel_path, &cam_tri, Some(&expected_id)).is_err());

    // 3e. Cancelled CAM -> BlockedCancelled
    let mut cam_cancel = cam_ok.clone();
    mark_cam_result_cancelled(&mut cam_cancel, "Benutzerabbruch waehrend CAM-Lauf");
    assert_eq!(
        validate_cam_export_safety(&cam_cancel, Some(&expected_id)).status,
        CamExportStatus::BlockedCancelled
    );
    assert!(
        write_verified_cam_gcode_file(&sentinel_path, &cam_cancel, Some(&expected_id)).is_err()
    );
    assert_eq!(
        std::fs::read(&sentinel_path).expect("read sentinel"),
        sentinel_bytes
    );

    // 3f. Legacy JSON deserialization without new fields defaults fail-closed!
    let mut legacy_val = serde_json::to_value(&cam_ok).expect("to_value");
    let obj = legacy_val.as_object_mut().expect("json object");
    obj.remove("export_safety");
    obj.remove("build_identity");
    obj.remove("unremoved_stock_violations");
    obj.remove("controller_modal_errors");
    let legacy_res: CamResult = serde_json::from_value(legacy_val).expect("legacy deserialize");
    assert_eq!(legacy_res.export_safety, CamExportSafetyVerdict::default());
    assert!(!legacy_res.export_safety.export_allowed);
    assert_eq!(
        legacy_res.export_safety.status,
        CamExportStatus::BlockedStaleOrMissing
    );

    // 4. Verified atomic export of safe draft succeeds cleanly and leaves zero leftover temp files
    let ok_export_path = tmp.path.join("verified_flange_draft.nc");
    let written = write_verified_cam_gcode_file(&ok_export_path, &cam_ok, Some(&expected_id))
        .expect("verified safe draft must write atomically");
    assert_eq!(written, cam_ok.gcode.len());
    assert_eq!(
        std::fs::read_to_string(&ok_export_path).expect("read exported nc"),
        cam_ok.gcode
    );
    let temp_leftovers: Vec<_> = std::fs::read_dir(&tmp.path)
        .expect("read_dir")
        .filter_map(|e| e.ok())
        .filter(|e| e.file_name().to_string_lossy().contains(".cam_tmp_"))
        .collect();
    assert!(
        temp_leftovers.is_empty(),
        "atomic writer must leave zero temporary files: {temp_leftovers:?}"
    );
}

#[test]
fn p5_finishing_without_roughing_43mm_unremoved_stock_blocked_and_roughed_control_passes() {
    let tmp = TempDirGuard::new("p5_unremoved_stock");
    let sentinel = tmp.path.join("unroughed_sentinel.nc");
    let sentinel_data = b"KEEP_ME_SAFE_P5\n";
    std::fs::write(&sentinel, sentinel_data).expect("write sentinel");

    let flange = PartDocument::sample_hainbuch_flange();
    let out = flange.rebuild(0.25);

    // 1. Negative #1: Stock top = 46 + 15 = 61 mm, OP4 ball-mill finishing down to Y = 18 mm
    //    WITHOUT facing/roughing -> 43.0 mm unremoved solid stock!
    let cfg_43mm_no_rough = CamConfig {
        stock_allowance_mm: 15.0,
        enable_facing: false,
        enable_contour_25d: false,
        enable_drilling: false,
        enable_3axis_surface: true,
        enable_5axis_indexed: false,
        ..CamConfig::default()
    };
    let cam_43mm = generate_cam_program(&flange, &out.mesh, &out.mass_props, &cfg_43mm_no_rough);
    assert!(
        (cam_43mm.stock_max[1] - 61.0).abs() < 0.1,
        "expected 61 mm stock top, got {:.2}",
        cam_43mm.stock_max[1]
    );
    assert!(
        !cam_43mm.safety.envelope_checks_passed,
        "43 mm finishing without roughing MUST fail envelope_checks_passed!"
    );
    assert!(
        !cam_43mm.unremoved_stock_violations.is_empty(),
        "expected non-empty unremoved_stock_violations for 43 mm unroughed stock"
    );
    assert_eq!(
        cam_43mm.unremoved_stock_violations,
        cam_43mm.safety.unremoved_stock_violations
    );
    assert!(
        cam_43mm
            .unremoved_stock_violations
            .iter()
            .any(|v| v.contains("43.0 mm") || v.contains("42.") || v.contains("43.")),
        "violation must report ~43 mm unremoved engagement, got: {:?}",
        cam_43mm.unremoved_stock_violations
    );
    assert!(!cam_43mm.export_safety.export_allowed);
    assert_eq!(
        cam_43mm.export_safety.status,
        CamExportStatus::BlockedUnremovedStock
    );
    assert!(write_verified_cam_gcode_file(&sentinel, &cam_43mm, None).is_err());
    assert_eq!(
        std::fs::read(&sentinel).expect("read sentinel"),
        sentinel_data
    );

    // 2. Negative #2: Facing ON, Contour/Terrace Roughing OFF, 3-Axis Finishing ON -> 28 mm unremoved stock!
    let cfg_no_contour = CamConfig {
        stock_allowance_mm: 2.0,
        enable_facing: true,
        enable_contour_25d: false,
        enable_drilling: false,
        enable_3axis_surface: true,
        enable_5axis_indexed: false,
        ..CamConfig::default()
    };
    let cam_no_contour = generate_cam_program(&flange, &out.mesh, &out.mass_props, &cfg_no_contour);
    assert!(!cam_no_contour.safety.envelope_checks_passed);
    assert!(!cam_no_contour.unremoved_stock_violations.is_empty());
    assert_eq!(
        cam_no_contour.export_safety.status,
        CamExportStatus::BlockedUnremovedStock
    );

    // 3. Negative #3: Drilling directly into unroughed flange shelf (R=20 mm buried 26 mm under stock Z=46 mm)
    let cfg_drill_no_rough = CamConfig {
        stock_allowance_mm: 2.0,
        enable_facing: true,
        enable_contour_25d: false,
        enable_drilling: true,
        enable_3axis_surface: false,
        enable_5axis_indexed: false,
        ..CamConfig::default()
    };
    let cam_drill_buried =
        generate_cam_program(&flange, &out.mesh, &out.mass_props, &cfg_drill_no_rough);
    assert!(!cam_drill_buried.safety.envelope_checks_passed);
    assert!(!cam_drill_buried.unremoved_stock_violations.is_empty());
    assert_eq!(
        cam_drill_buried.export_safety.status,
        CamExportStatus::BlockedUnremovedStock
    );

    // 4. Negative #4: Direct standalone `validate_toolpath_safety` 43 mm finishing cut into 61 mm raw stock
    let tools = default_tool_library(MaterialKind::AlloySteel42CrMo4);
    let raw_43mm_seg = vec![
        ToolpathSegment {
            from_cad: [40.0, 75.0, 0.0],
            to_cad: [40.0, 18.0, 0.0],
            rapid: false,
            op_index: 4,
        },
        ToolpathSegment {
            from_cad: [40.0, 18.0, 0.0],
            to_cad: [40.0, 18.0, 10.0],
            rapid: false,
            op_index: 4,
        },
    ];
    let standalone_rep = validate_toolpath_safety(
        &raw_43mm_seg,
        &tools,
        [-57.0, 0.0, -57.0],
        [57.0, 61.0, 57.0],
        MachineEnvelope::default(),
        &[],
    );
    assert!(!standalone_rep.envelope_checks_passed);
    assert!(!standalone_rep.unremoved_stock_violations.is_empty());

    // 5. Positive Control (EXACT SAME 61 mm raw stock, WITH full Facing + Contour/Terrace Roughing before Finishing!)
    let cfg_61mm_full_rough = CamConfig {
        stock_allowance_mm: 15.0,
        enable_facing: true,
        enable_contour_25d: true,
        enable_drilling: true,
        enable_3axis_surface: true,
        enable_5axis_indexed: true,
        ..CamConfig::default()
    };
    let cam_61mm_ok =
        generate_cam_program(&flange, &out.mesh, &out.mass_props, &cfg_61mm_full_rough);
    assert!(
        cam_61mm_ok.unremoved_stock_violations.is_empty(),
        "fully roughed 61 mm flange must have 0 unremoved stock violations, got: {:?}",
        cam_61mm_ok.unremoved_stock_violations
    );
    assert!(
        cam_61mm_ok.safety.envelope_checks_passed,
        "fully roughed 61 mm flange must pass safety checks: {:?}",
        cam_61mm_ok.safety
    );
    assert!(
        cam_61mm_ok.export_safety.is_safe_to_export(),
        "fully roughed 61 mm flange must be SafeDraftExportable: {:?}",
        cam_61mm_ok.export_safety
    );
}

#[test]
fn p6_controller_modal_states_and_tool_change_transitions_all_three_controllers() {
    let flange = PartDocument::sample_hainbuch_flange();
    let flange_out = flange.rebuild(0.25);
    let (tilted_doc, tilted_out) = build_chamfered_tilted_and_threaded_part();

    // === 1. POSITIVE REGRESSIONS: Real generated programs for ALL 3 controllers on BOTH parts ===
    for post in [
        PostProcessor::IsoFanuc,
        PostProcessor::Siemens840D,
        PostProcessor::HeidenhainTnc,
    ] {
        let cfg = CamConfig {
            post_processor: post,
            ..CamConfig::default()
        };
        let cam_flange = generate_cam_program_with_identity(
            &flange,
            flange_out.solid.as_ref(),
            &flange_out.mesh,
            &flange_out.mass_props,
            &cfg,
            1,
        );
        assert!(
            cam_flange.controller_modal_errors.is_empty(),
            "{post:?} on flange must have 0 controller_modal_errors, got: {:?}",
            cam_flange.controller_modal_errors
        );
        assert!(
            cam_flange.safety.postprocessor_warnings.is_empty(),
            "{post:?} on flange must have 0 postprocessor warnings, got: {:?}",
            cam_flange.safety.postprocessor_warnings
        );
        assert!(
            cam_flange.safety.nc_syntax_errors.is_empty(),
            "{post:?} on flange must have 0 nc syntax errors, got: {:?}",
            cam_flange.safety.nc_syntax_errors
        );
        assert!(
            cam_flange.safety.envelope_checks_passed,
            "{post:?} on flange must pass envelope checks, got: {:?}",
            cam_flange.safety
        );
        assert!(
            cam_flange.export_safety.is_safe_to_export(),
            "{post:?} on flange must be SafeDraftExportable, got: {:?}",
            cam_flange.export_safety
        );

        // Also verify 3+2 tilted plane + horizontal LH tapping modal transitions on all 3 controllers
        let cam_tilted = generate_cam_program_with_identity(
            &tilted_doc,
            tilted_out.solid.as_ref(),
            &tilted_out.mesh,
            &tilted_out.mass_props,
            &cfg,
            2,
        );
        assert!(
            cam_tilted.controller_modal_errors.is_empty(),
            "{post:?} on tilted_3plus2_threaded must have 0 controller_modal_errors, got: {:?}",
            cam_tilted.controller_modal_errors
        );
        assert!(
            cam_tilted.safety.postprocessor_warnings.is_empty(),
            "{post:?} on tilted_3plus2_threaded must have 0 postprocessor warnings, got: {:?}",
            cam_tilted.safety.postprocessor_warnings
        );
        assert!(
            cam_tilted.safety.nc_syntax_errors.is_empty(),
            "{post:?} on tilted_3plus2_threaded must have 0 nc syntax errors, got: {:?}",
            cam_tilted.safety.nc_syntax_errors
        );
        match post {
            PostProcessor::IsoFanuc => {
                assert!(cam_tilted
                    .gcode
                    .contains("G90 G17 G40 G49 G80 G21 G94 G97 G54"));
                assert!(cam_tilted.gcode.contains("G80 G40 G49"));
                assert!(cam_tilted.gcode.contains("G68.2 "));
                assert!(cam_tilted.gcode.contains("G69"));
            }
            PostProcessor::Siemens840D => {
                assert!(cam_tilted.gcode.contains("G90 G17 G40 G71 G54 G94"));
                assert!(cam_tilted.gcode.contains("G40 D0"));
                assert!(cam_tilted.gcode.contains("CYCLE800(1,"));
                assert!(cam_tilted.gcode.contains("CYCLE800()"));
                assert!(!cam_tilted.gcode.contains("G49"));
            }
            PostProcessor::HeidenhainTnc => {
                assert!(cam_tilted.gcode.contains("BEGIN PGM "));
                assert!(cam_tilted.gcode.contains("L Z+0 R0 FMAX M91"));
                assert!(cam_tilted.gcode.contains("PLANE SPATIAL"));
                assert!(cam_tilted.gcode.contains("PLANE RESET TURN FMAX"));
                assert!(cam_tilted.gcode.contains("END PGM "));
            }
        }
    }

    // === 2. NEGATIVE REGRESSIONS: ISO / Fanuc (Ref: ISO 6983-1 / FANUC 0i-MF Plus & 31i-B5) ===
    let fanuc_missing_g49 = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T01 M06\nG43 H01 Z50.000\nS1200 M03\nG01 X10.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM05\nT02 M06\nG43 H02 Z50.000\nS1500 M03\nG01 X20.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM05\nG49\nM30\n%\n";
    let errs = validate_controller_modal_states(fanuc_missing_g49, PostProcessor::IsoFanuc);
    assert!(
        errs.iter().any(|e| e.contains("G49")),
        "Fanuc must flag missing G49 before M06, got: {errs:?}"
    );

    let fanuc_missing_m05 = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T01 M06\nG43 H01 Z50.000\nS1200 M03\nG01 X10.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nG49\nT02 M06\nG43 H02 Z50.000\nS1500 M03\nG01 X20.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM05\nG49\nM30\n%\n";
    let errs = validate_controller_modal_states(fanuc_missing_m05, PostProcessor::IsoFanuc);
    assert!(
        errs.iter().any(|e| e.contains("M05")),
        "Fanuc must flag running spindle (missing M05) before M06, got: {errs:?}"
    );

    let fanuc_missing_g80 = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T04 M06\nG43 H04 Z50.000\nS1500 M03\nG83 X0.000 Y0.000 Z-10.000 R2.000 Q4.0 F200\n\
G00 X20.000 Y0.000 Z50.000\nM05\nG49\nM30\n%\n";
    let errs = validate_controller_modal_states(fanuc_missing_g80, PostProcessor::IsoFanuc);
    assert!(
        errs.iter().any(|e| e.contains("G80")),
        "Fanuc must flag uncancelled G83 cycle (missing G80), got: {errs:?}"
    );

    let fanuc_h_mismatch = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T02 M06\nG43 H05 Z50.000\nS1500 M03\nG01 X10.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM05\nG49\nM30\n%\n";
    let errs = validate_controller_modal_states(fanuc_h_mismatch, PostProcessor::IsoFanuc);
    assert!(
        errs.iter().any(|e| e.contains("H05") && e.contains("T02")),
        "Fanuc must flag G43 H05 != T02 mismatch, got: {errs:?}"
    );

    let fanuc_missing_header = "\
%\nO1001 (TEST)\nT01 M06\nG43 H01 Z50.000\nS1200 M03\nG01 X10.000 Z0.000 F300\n\
G00 Z50.000\nM05\nG49\nM30\n%\n";
    let errs = validate_controller_modal_states(fanuc_missing_header, PostProcessor::IsoFanuc);
    assert!(
        errs.iter().any(|e| e.contains("Safety-Header")),
        "Fanuc must flag missing Safety-Header, got: {errs:?}"
    );

    // === 3. NEGATIVE REGRESSIONS: Siemens SINUMERIK 840D sl (Ref: SINUMERIK 840D sl Programming Manual) ===
    let siemens_missing_d1 = "\
; NICHT MASCHINENGEPRUEFT\nG90 G17 G40 G71 G54 G94\n\
T01 M6\nS2000 M3\nG01 X10.000 Y0.000 Z0.000 F400\nG00 Z50.000\nM5\nM30\n";
    let errs = validate_controller_modal_states(siemens_missing_d1, PostProcessor::Siemens840D);
    assert!(
        errs.iter().any(|e| e.contains("D1")),
        "Siemens 840D must flag missing D1 cutting edge after T01 M6, got: {errs:?}"
    );

    let siemens_open_cycle800 = "\
; NICHT MASCHINENGEPRUEFT\nG90 G17 G40 G71 G54 G94\n\
T05 M6\nD1\nG00 Z50.000\nS2000 M3\n\
CYCLE800(1,\"DMU50\",100000,57,0,0,0,0,45,0,0,0,0,1)\n\
G01 X10.000 Y0.000 Z0.000 F400\nG00 Z50.000\nM5\nG40 D0\nT02 M6\nD1\nS2000 M3\nM5\nM30\n";
    let errs = validate_controller_modal_states(siemens_open_cycle800, PostProcessor::Siemens840D);
    assert!(
        errs.iter().any(|e| e.contains("CYCLE800")),
        "Siemens 840D must flag unreset CYCLE800() before M6/M30, got: {errs:?}"
    );

    let siemens_open_mcall = "\
; NICHT MASCHINENGEPRUEFT\nG90 G17 G40 G71 G54 G94\n\
T04 M6\nD1\nG00 Z50.000\nS1500 M3\nF200\n\
MCALL CYCLE83(50,0,2,-10,,,4,0.2,1,0,1,0)\n\
G00 X10.000 Y10.000\nG00 Z50.000\nM5\nG40 D0\nT02 M6\nD1\nS2000 M3\nM5\nM30\n";
    let errs = validate_controller_modal_states(siemens_open_mcall, PostProcessor::Siemens840D);
    assert!(
        errs.iter().any(|e| e.contains("MCALL")),
        "Siemens 840D must flag uncancelled MCALL before M6/M30, got: {errs:?}"
    );

    let siemens_iso_leak = "\
; NICHT MASCHINENGEPRUEFT\nG90 G17 G40 G71 G54 G94\n\
T01 M6\nG43 H01 Z50.000\nD1\nS2000 M3\nG01 X10.000 Z0.000 F400\nG00 Z50.000\nM5\nM30\n";
    let errs = validate_controller_modal_states(siemens_iso_leak, PostProcessor::Siemens840D);
    assert!(
        errs.iter().any(|e| e.contains("G43")),
        "Siemens 840D must flag leaked ISO G43 token, got: {errs:?}"
    );

    // === 4. NEGATIVE REGRESSIONS: Heidenhain TNC 640 Klartext (Ref: HEIDENHAIN TNC 640 User's Manual) ===
    let hh_missing_plane_reset = "\
0 BEGIN PGM TEST MM\n\
1 ; NICHT MASCHINENGEPRUEFT\n\
2 BLK FORM 0.1 Z X-30 Y-30 Z0\n\
3 BLK FORM 0.2 X+30 Y+30 Z+30\n\
4 TOOL CALL 5 Z S3000\n\
5 M3\n\
6 PLANE SPATIAL SPA+0.000 SPB+45.000 SPC+0.000 TURN FMAX SEQ- TABLE ROT\n\
7 L X+10 Y+0 Z+0 R0 F400\n\
8 M5\n\
9 L Z+0 R0 FMAX M91\n\
10 TOOL CALL 2 Z S2500\n\
11 M3\n\
12 M5\n\
13 M30\n\
14 END PGM TEST MM\n";
    let errs =
        validate_controller_modal_states(hh_missing_plane_reset, PostProcessor::HeidenhainTnc);
    assert!(
        errs.iter().any(|e| e.contains("PLANE RESET")),
        "Heidenhain TNC must flag missing PLANE RESET before TOOL CALL/M30, got: {errs:?}"
    );

    let hh_missing_retract_and_m5 = "\
0 BEGIN PGM TEST MM\n\
1 ; NICHT MASCHINENGEPRUEFT\n\
2 BLK FORM 0.1 Z X-30 Y-30 Z0\n\
3 BLK FORM 0.2 X+30 Y+30 Z+30\n\
4 TOOL CALL 1 Z S3000\n\
5 M3\n\
6 L X+10 Y+0 Z+0 R0 F400\n\
7 TOOL CALL 2 Z S2500\n\
8 M3\n\
9 M5\n\
10 M30\n\
11 END PGM TEST MM\n";
    let errs =
        validate_controller_modal_states(hh_missing_retract_and_m5, PostProcessor::HeidenhainTnc);
    assert!(
        errs.iter().any(|e| e.contains("M5"))
            && errs.iter().any(|e| e.contains("M91") || e.contains("M140")),
        "Heidenhain TNC must flag missing M5 and safe retract (M91/M140) before second TOOL CALL, got: {errs:?}"
    );

    let hh_iso_leak_and_no_tool = "\
0 BEGIN PGM TEST MM\n\
1 ; NICHT MASCHINENGEPRUEFT\n\
2 BLK FORM 0.1 Z X-30 Y-30 Z0\n\
3 BLK FORM 0.2 X+30 Y+30 Z+30\n\
4 G01 X10 Y10 Z0 F200\n\
5 L X+10 Y+0 Z+0 R0 F400\n\
6 CYCL CALL\n\
7 M30\n\
8 END PGM TEST MM\n";
    let errs =
        validate_controller_modal_states(hh_iso_leak_and_no_tool, PostProcessor::HeidenhainTnc);
    assert!(
        errs.iter().any(|e| e.contains("G01"))
            && errs.iter().any(|e| e.contains("TOOL CALL"))
            && errs.iter().any(|e| e.contains("CYCL DEF")),
        "Heidenhain TNC must flag ISO G01 leak, missing TOOL CALL, and CYCL CALL without CYCL DEF, got: {errs:?}"
    );

    // === 5. Export gate blocks tampered modal error fail-closed ===
    let mut tampered = generate_cam_program(
        &flange,
        &flange_out.mesh,
        &flange_out.mass_props,
        &CamConfig::default(),
    );
    assert!(tampered.export_safety.is_safe_to_export());
    tampered.gcode = fanuc_h_mismatch.to_string();
    let v_tampered = validate_cam_export_safety(&tampered, None);
    assert!(!v_tampered.export_allowed);
    assert_eq!(v_tampered.status, CamExportStatus::BlockedControllerModal);
}

#[test]
fn p7_cam_tap_eligibility_smooth_d10_5_no_tap_vs_explicit_thread_tapped() {
    // 1. Sample flange: 6x smooth Ø10.5 clearance holes (heuristic M12x1.5 IsoCoreDrillMatch only)
    //    MUST NOT emit G84 / G74 / CYCLE84 / CYCL DEF 207 on any controller!
    let flange = PartDocument::sample_hainbuch_flange();
    let out = flange.rebuild(0.25);

    for post in [
        PostProcessor::IsoFanuc,
        PostProcessor::Siemens840D,
        PostProcessor::HeidenhainTnc,
    ] {
        let cam = generate_cam_program(
            &flange,
            &out.mesh,
            &out.mass_props,
            &CamConfig {
                post_processor: post,
                ..CamConfig::default()
            },
        );
        let bolt_holes_10_5 = cam
            .detected_holes
            .iter()
            .filter(|h| (h.diameter_mm - 10.5).abs() < 0.3)
            .count();
        assert_eq!(bolt_holes_10_5, 6, "expected 6x Ø10.5 smooth bolt holes");
        assert!(
            cam.detected_threads
                .iter()
                .all(|t| t.source == ThreadDetectionSource::IsoCoreDrillMatch),
            "smooth flange must only have heuristic IsoCoreDrillMatch hints, got: {:?}",
            cam.detected_threads
        );
        assert!(
            !cam.gcode.contains("OP3C: GEWINDEBOHREN")
                && !cam.gcode.contains("G84 ")
                && !cam.gcode.contains("G74 ")
                && !cam.gcode.contains("CYCLE84(")
                && !cam.gcode.contains("CYCL DEF 207"),
            "{post:?}: smooth Ø10.5 clearance holes MUST NEVER emit tapping cycles!"
        );
        assert!(cam.export_safety.is_safe_to_export());
    }

    // 2. Block with ONE smooth Ø10.5 bore AND ONE explicit M12x1.5 threaded Ø10.5 bore:
    //    ONLY the explicit thread is tapped (1x), NEVER the smooth Ø10.5 hole!
    let mut doc = PartDocument::empty("TapEligibilityContrastPart");
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 80.0, 40.0, false);
    let sk_id = doc.push_feature(
        "SkBase",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BaseBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    // Smooth Ø10.5 hole at X = -20
    doc.push_feature(
        "SmoothD10_5",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 24.0),
            x_mm: -20.0,
            y_mm: 0.0,
            diameter_mm: 10.5,
            depth_mm: 24.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    // Explicit M12x1.5 tapped hole at X = +20
    doc.push_feature(
        "ExplicitM12x1_5",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 24.0),
            x_mm: 20.0,
            y_mm: 0.0,
            diameter_mm: 10.5,
            depth_mm: 20.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: Some("M12x1.5".into()),
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    let block_out = doc.rebuild(0.25);
    assert!(
        !block_out.has_errors(),
        "rebuild errors: {:?}",
        block_out.diagnostics
    );

    for (post, tap_marker) in [
        (PostProcessor::IsoFanuc, "G84 "),
        (PostProcessor::Siemens840D, "CYCLE84("),
        (PostProcessor::HeidenhainTnc, "CYCL DEF 207"),
    ] {
        let cam = generate_cam_program(
            &doc,
            &block_out.mesh,
            &block_out.mass_props,
            &CamConfig {
                post_processor: post,
                ..CamConfig::default()
            },
        );
        let tap_count = cam.gcode.lines().filter(|l| l.contains(tap_marker)).count();
        assert_eq!(
            tap_count, 1,
            "{post:?}: expected EXACTLY 1 tapping cycle for explicit M12x1.5 (and 0 for smooth Ø10.5), got {tap_count}"
        );
        assert!(
            cam.export_safety.is_safe_to_export(),
            "{post:?}: explicit tapped part must pass all safety & modal gates, got: {:?}",
            cam.export_safety
        );
    }
}

#[test]
fn p6b_c19b3_g94_g97_and_m05_m09_modal_audit_fail_closed_all_controllers() {
    let tmp = TempDirGuard::new("p6b_c19b3_modal");
    let sentinel = tmp.path.join("modal_sentinel.nc");
    let sentinel_bytes = b"SENTINEL_C19B3_G94_G97_M05_M09_UNTOUCHED\n";
    std::fs::write(&sentinel, sentinel_bytes).expect("write sentinel");

    let flange = PartDocument::sample_hainbuch_flange();
    let flange_out = flange.rebuild(0.25);
    let (tilted_doc, tilted_out) = build_chamfered_tilted_and_threaded_part();

    // === 1. POSITIVE CONTROLS: Generated programs on all 3 controllers (incl. adaptive + 3+2 + tapping) ===
    for post in [
        PostProcessor::IsoFanuc,
        PostProcessor::Siemens840D,
        PostProcessor::HeidenhainTnc,
    ] {
        let cfg = CamConfig {
            post_processor: post,
            enable_adaptive_trochoidal: true,
            ..CamConfig::default()
        };
        let cam_flange = generate_cam_program_with_identity(
            &flange,
            flange_out.solid.as_ref(),
            &flange_out.mesh,
            &flange_out.mass_props,
            &cfg,
            10,
        );
        assert!(
            cam_flange.controller_modal_errors.is_empty(),
            "{post:?} adaptive flange must have 0 modal errors, got: {:?}",
            cam_flange.controller_modal_errors
        );
        assert!(
            cam_flange.export_safety.is_safe_to_export(),
            "{post:?} adaptive flange must be SafeDraftExportable, got: {:?}",
            cam_flange.export_safety
        );

        let cam_tilted = generate_cam_program_with_identity(
            &tilted_doc,
            tilted_out.solid.as_ref(),
            &tilted_out.mesh,
            &tilted_out.mass_props,
            &CamConfig {
                post_processor: post,
                ..CamConfig::default()
            },
            11,
        );
        assert!(
            cam_tilted.controller_modal_errors.is_empty(),
            "{post:?} tilted/threaded must have 0 modal errors, got: {:?}",
            cam_tilted.controller_modal_errors
        );
        match post {
            PostProcessor::IsoFanuc => {
                assert!(
                    cam_flange
                        .gcode
                        .contains("G90 G17 G40 G49 G80 G21 G94 G97 G54"),
                    "ISO/Fanuc safe start must explicitly emit G94 G97"
                );
                assert!(cam_flange.gcode.contains("\nM09\nM05\n"));
            }
            PostProcessor::Siemens840D => {
                assert!(
                    cam_flange.gcode.contains("G90 G17 G40 G71 G54 G94"),
                    "Siemens 840D sl safe start must emit G-Group 15 G94"
                );
                assert!(cam_flange.gcode.contains("\nM9\nM5\n"));
            }
            PostProcessor::HeidenhainTnc => {
                assert!(cam_flange.gcode.lines().any(|l| l.ends_with(" M9")));
                assert!(cam_flange.gcode.lines().any(|l| l.ends_with(" M5")));
            }
        }
    }

    // Helper: verify tampered G-code is blocked fail-closed with 0 bytes written & sentinel untouched
    let base_fanuc = generate_cam_program(
        &flange,
        &flange_out.mesh,
        &flange_out.mass_props,
        &CamConfig::default(),
    );
    assert!(base_fanuc.export_safety.is_safe_to_export());
    let assert_fanuc_blocked = |tag: &str, bad_gcode: &str, expected_token: &str| {
        let errs = validate_controller_modal_states(bad_gcode, PostProcessor::IsoFanuc);
        assert!(
            errs.iter().any(|e| e.contains(expected_token)),
            "{tag}: expected modal error mentioning '{expected_token}', got: {errs:?}"
        );
        let mut tampered = base_fanuc.clone();
        tampered.gcode = bad_gcode.to_string();
        let verdict = validate_cam_export_safety(&tampered, None);
        assert!(
            !verdict.export_allowed && verdict.status == CamExportStatus::BlockedControllerModal,
            "{tag}: export gate must block with BlockedControllerModal, got: {verdict:?}"
        );
        let new_target = tmp.path.join(format!("blocked_{tag}.nc"));
        assert!(write_verified_cam_gcode_file(&sentinel, &tampered, None).is_err());
        assert!(write_verified_cam_gcode_file(&new_target, &tampered, None).is_err());
        assert!(
            !new_target.exists(),
            "{tag}: blocked export must write 0 bytes (never create target file)"
        );
        assert_eq!(
            std::fs::read(&sentinel).expect("read sentinel"),
            sentinel_bytes,
            "{tag}: existing sentinel must stay 100 % untouched"
        );
    };

    // === 2. ISO / Fanuc negative regressions (G94/G97, G95/G96, M05/M09) ===
    let fanuc_missing_g94 = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G97 G54\n\
T01 M06\nG43 H01 Z50.000\nS1200 M03\nM08\nG01 X10.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM09\nM05\nG49\nM30\n%\n";
    assert_fanuc_blocked("fanuc_missing_g94", fanuc_missing_g94, "G94");

    let fanuc_missing_g97 = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G94 G54\n\
T01 M06\nG43 H01 Z50.000\nS1200 M03\nM08\nG01 X10.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM09\nM05\nG49\nM30\n%\n";
    assert_fanuc_blocked("fanuc_missing_g97", fanuc_missing_g97, "G97");

    let fanuc_active_g95 = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T01 M06\nG43 H01 Z50.000\nS1200 M03\nG95\nG01 X10.000 Y0.000 Z0.000 F0.2\n\
G00 Z50.000\nM05\nG49\nM30\n%\n";
    assert_fanuc_blocked("fanuc_active_g95", fanuc_active_g95, "G95");

    let fanuc_active_g96 = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T01 M06\nG43 H01 Z50.000\nG96 S180 M03\nG01 X10.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM05\nG49\nM30\n%\n";
    assert_fanuc_blocked("fanuc_active_g96", fanuc_active_g96, "G96");

    let fanuc_m08_no_m09_before_m06 = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T01 M06\nG43 H01 Z50.000\nS1200 M03\nM08\nG01 X10.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM05\nG49\nT02 M06\nG43 H02 Z50.000\nS1500 M03\nG01 X20.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM09\nM05\nG49\nM30\n%\n";
    assert_fanuc_blocked(
        "fanuc_m08_no_m09_before_m06",
        fanuc_m08_no_m09_before_m06,
        "M09",
    );

    let fanuc_m08_no_m09_before_m30 = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T01 M06\nG43 H01 Z50.000\nS1200 M03\nM08\nG01 X10.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM05\nG49\nM30\n%\n";
    assert_fanuc_blocked(
        "fanuc_m08_no_m09_before_m30",
        fanuc_m08_no_m09_before_m30,
        "M09",
    );

    let fanuc_m03_no_m05_before_m30 = "\
%\nO1001 (TEST)\n(NICHT MASCHINENGEPRUEFT)\nG90 G17 G40 G49 G80 G21 G94 G97 G54\n\
T01 M06\nG43 H01 Z50.000\nS1200 M03\nM08\nG01 X10.000 Y0.000 Z0.000 F300\n\
G00 Z50.000\nM09\nG49\nM30\n%\n";
    assert_fanuc_blocked(
        "fanuc_m03_no_m05_before_m30",
        fanuc_m03_no_m05_before_m30,
        "M05",
    );

    // === 3. Siemens SINUMERIK 840D sl negative & G971 positive regressions ===
    let siemens_valid_g971 = "\
; NICHT MASCHINENGEPRUEFT\nG90 G17 G40 G71 G54 G971\n\
T01 M6\nD1\nG00 Z50.000\nS2000 M3\nM8\nG01 X10.000 Y0.000 Z0.000 F400\n\
G00 Z50.000\nM9\nM5\nG40 D0\nM30\n";
    let errs = validate_controller_modal_states(siemens_valid_g971, PostProcessor::Siemens840D);
    assert!(
        errs.is_empty(),
        "Siemens 840D sl G971 (CSS OFF + G94 linear mm/min) must pass cleanly, got: {errs:?}"
    );

    let siemens_missing_g94 = "\
; NICHT MASCHINENGEPRUEFT\nG90 G17 G40 G71 G54\n\
T01 M6\nD1\nG00 Z50.000\nS2000 M3\nG01 X10.000 Y0.000 Z0.000 F400\n\
G00 Z50.000\nM5\nG40 D0\nM30\n";
    let errs = validate_controller_modal_states(siemens_missing_g94, PostProcessor::Siemens840D);
    assert!(
        errs.iter().any(|e| e.contains("G94")),
        "Siemens 840D must reject missing G94/G971, got: {errs:?}"
    );

    let siemens_g94_g97_group15_conflict = "\
; NICHT MASCHINENGEPRUEFT\nG90 G17 G40 G71 G54 G94 G97\n\
T01 M6\nD1\nG00 Z50.000\nS2000 M3\nG01 X10.000 Y0.000 Z0.000 F400\n\
G00 Z50.000\nM5\nG40 D0\nM30\n";
    let errs = validate_controller_modal_states(
        siemens_g94_g97_group15_conflict,
        PostProcessor::Siemens840D,
    );
    assert!(
        errs.iter().any(|e| e.contains("G-Gruppe-15") || e.contains("G97")),
        "Siemens 840D must reject same-block G94 G97 (G-Group 15 conflict / revolutional feed), got: {errs:?}"
    );

    let siemens_active_g96 = "\
; NICHT MASCHINENGEPRUEFT\nG90 G17 G40 G71 G54 G94\n\
T01 M6\nD1\nG00 Z50.000\nG96 S180 M3\nG01 X10.000 Y0.000 Z0.000 F400\n\
G00 Z50.000\nM5\nG40 D0\nM30\n";
    let errs = validate_controller_modal_states(siemens_active_g96, PostProcessor::Siemens840D);
    assert!(
        errs.iter().any(|e| e.contains("G96")),
        "Siemens 840D must reject active G96 CSS in milling, got: {errs:?}"
    );

    let siemens_m8_no_m9_before_m6_and_m30 = "\
; NICHT MASCHINENGEPRUEFT\nG90 G17 G40 G71 G54 G94\n\
T01 M6\nD1\nG00 Z50.000\nS2000 M3\nM8\nG01 X10.000 Y0.000 Z0.000 F400\n\
G00 Z50.000\nM5\nG40 D0\nT02 M6\nD1\nG00 Z50.000\nS2000 M3\nM8\n\
G01 X20.000 Y0.000 Z0.000 F400\nG00 Z50.000\nM5\nG40 D0\nM30\n";
    let errs = validate_controller_modal_states(
        siemens_m8_no_m9_before_m6_and_m30,
        PostProcessor::Siemens840D,
    );
    assert!(
        errs.iter().any(|e| e.contains("M6") && e.contains("M9"))
            && errs.iter().any(|e| e.contains("M30") && e.contains("M9")),
        "Siemens 840D must reject active M8 without M9 before both M6 and M30, got: {errs:?}"
    );

    // === 4. Heidenhain TNC 640 Klartext negative regressions (M9/M5 & ISO G94-G97 leak) ===
    let hh_m8_no_m9_before_tool_call_and_m30 = "\
0 BEGIN PGM TEST MM\n\
1 ; NICHT MASCHINENGEPRUEFT\n\
2 BLK FORM 0.1 Z X-30 Y-30 Z0\n\
3 BLK FORM 0.2 X+30 Y+30 Z+30\n\
4 TOOL CALL 1 Z S3000\n\
5 M3\n\
6 M8\n\
7 L X+10 Y+0 Z+0 R0 F400\n\
8 M5\n\
9 L Z+0 R0 FMAX M91\n\
10 TOOL CALL 2 Z S2500\n\
11 M3\n\
12 M8\n\
13 L X+20 Y+0 Z+0 R0 F400\n\
14 M5\n\
15 M30\n\
16 END PGM TEST MM\n";
    let errs = validate_controller_modal_states(
        hh_m8_no_m9_before_tool_call_and_m30,
        PostProcessor::HeidenhainTnc,
    );
    assert!(
        errs.iter().any(|e| e.contains("TOOL CALL") && e.contains("M9"))
            && errs.iter().any(|e| e.contains("M30") && e.contains("M9")),
        "Heidenhain TNC must reject active M8 without M9 before both TOOL CALL and M30, got: {errs:?}"
    );

    let hh_m3_no_m5_before_m30_and_iso_g94_leak = "\
0 BEGIN PGM TEST MM\n\
1 ; NICHT MASCHINENGEPRUEFT\n\
2 BLK FORM 0.1 Z X-30 Y-30 Z0\n\
3 BLK FORM 0.2 X+30 Y+30 Z+30\n\
4 G94\n\
5 TOOL CALL 1 Z S3000\n\
6 M3\n\
7 L X+10 Y+0 Z+0 R0 F400\n\
8 M30\n\
9 END PGM TEST MM\n";
    let errs = validate_controller_modal_states(
        hh_m3_no_m5_before_m30_and_iso_g94_leak,
        PostProcessor::HeidenhainTnc,
    );
    assert!(
        errs.iter().any(|e| e.contains("G94"))
            && errs.iter().any(|e| e.contains("M30") && e.contains("M5")),
        "Heidenhain TNC must reject leaked ISO G94 and running M3 spindle at M30, got: {errs:?}"
    );
}
