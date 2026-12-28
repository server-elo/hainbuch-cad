//! Cycle 16 Core Motion-Study Integrity Verification Suite (Priorities 1, 2 & 5).
//!
//! Verifies:
//! - Fail-closed validation (non-finite/zero axes, `steps == 0`, missing/suppressed/no-B-Rep
//!   targets, ambiguous duplicate component names, incomplete base assemblies).
//! - Fix-mate, `LimitDistance`, moving-vs-stationary mate violations, high kinematic LM residual,
//!   under-determined kinematic follower DOFs, and zero stale-static fallback geometry.
//! - Mathematically conservative Lipschitz interval coverage (`ConservativeInterval`) vs
//!   `DiscreteSamplesOnly` on narrow mid-sample obstacles (translation, rotation, and coupled
//!   moving-vs-moving gear trains), exact analytical & independent dense-reference narrow-gap
//!   clearances (`0.5 mm`, `0.05 mm`, `0.0 mm` grazing), deliberate budget caps, and honest
//!   uncertified reporting for LM kinematic followers without analytical Lipschitz bounds.
//! - Cooperative cancellation under deterministic OCCT mutex contention with honest
//!   `occt_mutex_wait_ms` vs `compute_ms` timing breakdown.
//! - Content-addressed `MotionStudyRequestIdentity` drift detection and off-live
//!   `apply_motion_frame_pose_validated` pass/fail-closed invariants.

use hainbuch_core::assembly::{
    apply_motion_frame_pose_validated, run_motion_study, run_motion_study_with_config,
    AssemblyDocument, MateAnchor, MateAxis, MateKind, MotionCoverageMode, MotionKind,
    MotionStudyConfig, MotionStudyRequestIdentity, MotionStudyStatus,
};
use hainbuch_core::evidence::ContentHash;
use hainbuch_core::job::CancellationToken;
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_kernel::BrepSolid;
use hainbuch_sketch::Sketch2D;
use std::sync::{
    atomic::{AtomicBool, Ordering},
    Arc, Barrier,
};
use std::time::{Duration, Instant};

fn make_box(name: &str, cx: f64, cz: f64, sx: f64, sy: f64, sz: f64) -> PartDocument {
    let mut part = PartDocument::empty(name);
    part.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(cx, cz, sx, sz, false);
    let sk_id = part.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    part.push_feature(
        "Box",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: sy,
            symmetric: false,
            reverse: false,
        },
    );
    part
}

#[test]
fn p1_fail_closed_invalid_inputs_missing_target_missing_brep_and_ambiguous_names() {
    let blk = make_box("Block10", 0.0, 0.0, 10.0, 10.0, 10.0);

    let mut asm = AssemblyDocument::empty("FailClosedInputs");
    let c_slider = asm.add_part_component(
        "Slider",
        "S-1",
        blk.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.5; 3],
    );
    let c_suppressed = asm.add_part_component(
        "SuppressedPart",
        "SUP-1",
        blk.clone(),
        [40.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.5; 3],
    );
    asm.components
        .iter_mut()
        .find(|c| c.id == c_suppressed)
        .expect("suppressed comp exists")
        .suppressed = true;

    // 1. Zero axis, NaN axis, Inf range, steps=0, invalid tolerances -> Failed (never green!)
    let bad_configs = [
        {
            let mut c = MotionStudyConfig::for_component_id(
                c_slider,
                [0.0; 3],
                [0.0, 0.0, 0.0],
                MotionKind::TranslateMm,
                0.0,
                20.0,
                5,
            );
            c.coverage_mode = MotionCoverageMode::ConservativeInterval;
            c
        },
        MotionStudyConfig::for_component_id(
            c_slider,
            [0.0; 3],
            [f64::NAN, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            20.0,
            5,
        ),
        MotionStudyConfig::for_component_id(
            c_slider,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            f64::INFINITY,
            5,
        ),
        MotionStudyConfig::for_component_id(
            c_slider,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            20.0,
            0,
        ),
        {
            let mut c = MotionStudyConfig::for_component_id(
                c_slider,
                [0.0; 3],
                [1.0, 0.0, 0.0],
                MotionKind::TranslateMm,
                0.0,
                20.0,
                5,
            );
            c.min_interval_tol = 0.0;
            c
        },
        {
            let mut c = MotionStudyConfig::for_component_id(
                c_slider,
                [0.0; 3],
                [1.0, 0.0, 0.0],
                MotionKind::TranslateMm,
                0.0,
                20.0,
                5,
            );
            c.clearance_safety_margin_mm = -0.1;
            c
        },
    ];
    for (idx, cfg) in bad_configs.iter().enumerate() {
        let rep = run_motion_study_with_config(&asm, cfg, None);
        assert_eq!(
            rep.status,
            MotionStudyStatus::Failed,
            "bad config #{idx} must fail closed, got {:?}",
            rep.status
        );
        assert!(!rep.status.is_collision_free_verified());
        assert_eq!(rep.valid_frame_count, 0);
        assert!(rep.frames.is_empty());
        assert!(!rep.unverified_reasons.is_empty());
    }

    // Legacy wrapper also fails closed on zero/NaN axis and missing component
    let legacy_zero = run_motion_study(
        &asm,
        "Slider",
        [0.0; 3],
        [0.0, 0.0, 0.0],
        MotionKind::TranslateMm,
        0.0,
        20.0,
        5,
    );
    assert_eq!(legacy_zero.status, MotionStudyStatus::Failed);
    assert!(!legacy_zero.status.is_collision_free_verified());

    // 2. Missing and suppressed targets -> Failed
    let rep_missing = run_motion_study_with_config(
        &asm,
        &MotionStudyConfig::for_selector(
            "NoSuchPart",
            [0.0; 3],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            10.0,
            3,
        ),
        None,
    );
    assert_eq!(rep_missing.status, MotionStudyStatus::Failed);

    let rep_sup = run_motion_study_with_config(
        &asm,
        &MotionStudyConfig::for_component_id(
            c_suppressed,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            10.0,
            3,
        ),
        None,
    );
    assert_eq!(rep_sup.status, MotionStudyStatus::Failed);

    // 3. Missing B-Rep target -> Failed; missing B-Rep sibling obstacle -> IncompleteUnverified
    let mut asm_nobrep = AssemblyDocument::empty("MissingBrepAsm");
    let c_valid = asm_nobrep.add_part_component(
        "ValidSlider",
        "V-1",
        blk.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.5; 3],
    );
    let c_empty = asm_nobrep.add_part_component(
        "EmptyNoBrep",
        "E-1",
        PartDocument::empty("EmptyNoBrep"),
        [30.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.8, 0.2, 0.2],
    );
    let rep_empty_target = run_motion_study_with_config(
        &asm_nobrep,
        &MotionStudyConfig::for_component_id(
            c_empty,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            10.0,
            3,
        ),
        None,
    );
    assert_eq!(rep_empty_target.status, MotionStudyStatus::Failed);
    assert!(!rep_empty_target.status.is_collision_free_verified());

    // Sweeping ValidSlider while EmptyNoBrep failed to build must NEVER certify VerifiedRange
    let rep_missing_obstacle = run_motion_study_with_config(
        &asm_nobrep,
        &MotionStudyConfig::for_component_id(
            c_valid,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            10.0,
            3,
        ),
        None,
    );
    assert_eq!(
        rep_missing_obstacle.status,
        MotionStudyStatus::IncompleteUnverified
    );
    assert!(!rep_missing_obstacle.status.is_collision_free_verified());

    // 4. Duplicate component names -> selector fails closed on ambiguity, exact ComponentId succeeds
    let mut asm_dup = AssemblyDocument::empty("DuplicateNamesAsm");
    let _jaw1 = asm_dup.add_part_component(
        "Jaw",
        "J-1",
        blk.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    let jaw2 = asm_dup.add_part_component(
        "Jaw",
        "J-2",
        blk,
        [50.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.7; 3],
    );

    let rep_ambig = run_motion_study_with_config(
        &asm_dup,
        &MotionStudyConfig::for_selector(
            "Jaw",
            [0.0; 3],
            [0.0, 1.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            10.0,
            3,
        ),
        None,
    );
    assert_eq!(rep_ambig.status, MotionStudyStatus::Failed);
    assert!(!rep_ambig.status.is_collision_free_verified());
    assert!(
        rep_ambig
            .unverified_reasons
            .iter()
            .any(|r| r.contains("Mehrdeutiger")),
        "expected ambiguity reason, got {:?}",
        rep_ambig.unverified_reasons
    );

    let rep_exact_id = run_motion_study_with_config(
        &asm_dup,
        &MotionStudyConfig::for_component_id(
            jaw2,
            [50.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            10.0,
            3,
        ),
        None,
    );
    assert_eq!(rep_exact_id.status, MotionStudyStatus::VerifiedRange);
    assert!(rep_exact_id.status.is_collision_free_verified());
    assert_eq!(rep_exact_id.resolved_component_id, Some(jaw2));
}

#[test]
fn p1_fix_mate_limit_distance_kinematic_residual_and_underdetermined_followers() {
    let blk = make_box("Block10", 0.0, 0.0, 10.0, 10.0, 10.0);

    // 1. Fixed target fails closed when allow_fixed_target = false (default)
    let mut asm_fix = AssemblyDocument::empty("FixedTargetAsm");
    let _base = asm_fix.add_part_component(
        "Base",
        "B-1",
        blk.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    let c_fixed_slider = asm_fix.add_part_component(
        "FixedSlider",
        "FS-1",
        blk.clone(),
        [40.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let cfg_fix = MotionStudyConfig::for_component_id(
        c_fixed_slider,
        [40.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        MotionKind::TranslateMm,
        0.0,
        10.0,
        3,
    );
    assert!(!cfg_fix.allow_fixed_target);
    let rep_fix = run_motion_study_with_config(&asm_fix, &cfg_fix, None);
    assert_eq!(rep_fix.status, MotionStudyStatus::IncompleteUnverified);
    assert!(!rep_fix.status.is_collision_free_verified());
    assert_eq!(rep_fix.valid_frame_count, 0);
    assert!(
        rep_fix
            .unverified_reasons
            .iter()
            .any(|r| r.contains("Fix-Verletzung")),
        "expected Fix-Verletzung reason, got {:?}",
        rep_fix.unverified_reasons
    );

    // Even with allow_fixed_target=true (free-body preview), non-colliding sweep must NOT claim VerifiedRange
    let mut cfg_fix_preview = cfg_fix;
    cfg_fix_preview.allow_fixed_target = true;
    let rep_fix_preview = run_motion_study_with_config(&asm_fix, &cfg_fix_preview, None);
    assert_eq!(
        rep_fix_preview.status,
        MotionStudyStatus::IncompleteUnverified
    );
    assert!(!rep_fix_preview.status.is_collision_free_verified());
    assert_eq!(rep_fix_preview.valid_frame_count, 3);

    // 2. LimitDistance violation marks out-of-range frames invalid -> IncompleteUnverified
    let mut asm_lim = AssemblyDocument::empty("LimitDistanceAsm");
    let c_base = asm_lim.add_part_component(
        "Base",
        "B-1",
        blk.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    let c_mov = asm_lim.add_part_component(
        "Slider",
        "S-1",
        blk.clone(),
        [20.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.7; 3],
    );
    asm_lim.add_mate(
        "StrokeLimit",
        c_base,
        c_mov,
        MateKind::LimitDistance {
            axis: MateAxis::X,
            min_mm: 15.0,
            max_mm: 25.0,
        },
    );
    // Sweep +0..+20 mm (X=20..40 mm): frames at X=20, 25 valid; frames at X=30, 35, 40 violate max=25 mm!
    let rep_lim = run_motion_study_with_config(
        &asm_lim,
        &MotionStudyConfig::for_component_id(
            c_mov,
            [20.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            20.0,
            5,
        ),
        None,
    );
    assert_eq!(rep_lim.status, MotionStudyStatus::IncompleteUnverified);
    assert!(!rep_lim.status.is_collision_free_verified());
    assert_eq!(rep_lim.valid_frame_count, 2);
    assert_eq!(rep_lim.invalid_frame_count, 3);
    assert!(rep_lim.frames[0].valid && rep_lim.frames[1].valid);
    assert!(!rep_lim.frames[2].valid && !rep_lim.frames[3].valid && !rep_lim.frames[4].valid);
    assert!(
        rep_lim.frames[2]
            .invalid_reason
            .as_deref()
            .is_some_and(|r| r.contains("LimitDistance")),
        "expected LimitDistance violation reason, got {:?}",
        rep_lim.frames[2].invalid_reason
    );

    // Within [15..25] mm (+0..+5 mm), the same LimitDistance mate succeeds cleanly -> VerifiedRange!
    let rep_lim_ok = run_motion_study_with_config(
        &asm_lim,
        &MotionStudyConfig::for_component_id(
            c_mov,
            [20.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            5.0,
            3,
        ),
        None,
    );
    assert_eq!(rep_lim_ok.status, MotionStudyStatus::VerifiedRange);
    assert!(rep_lim_ok.status.is_collision_free_verified());

    // 3. Unsolvable kinematic residual > 0.5 mm marks frames invalid (zero stale-static fallback!)
    let mut asm_kin = AssemblyDocument::empty("KinematicResidualFailClosed");
    let c_ground = asm_kin.add_part_component(
        "Ground",
        "G-1",
        blk.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    let c_drv = asm_kin.add_part_component(
        "Driver",
        "D-1",
        blk.clone(),
        [30.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.6; 3],
    );
    let c_fol = asm_kin.add_part_component(
        "Follower",
        "F-1",
        blk.clone(),
        [60.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.7; 3],
    );
    asm_kin.add_mate(
        "RigidGround",
        c_ground,
        c_fol,
        MateKind::Rigid {
            offset_mm: [60.0, 0.0, 0.0],
        },
    );
    asm_kin.add_mate(
        "RigidDriver",
        c_drv,
        c_fol,
        MateKind::Rigid {
            offset_mm: [30.0, 0.0, 0.0],
        },
    );
    let rep_kin = run_motion_study_with_config(
        &asm_kin,
        &MotionStudyConfig::for_component_id(
            c_drv,
            [30.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            20.0,
            3,
        ),
        None,
    );
    assert_eq!(rep_kin.status, MotionStudyStatus::IncompleteUnverified);
    assert!(!rep_kin.status.is_collision_free_verified());
    assert_eq!(rep_kin.valid_frame_count, 1);
    assert_eq!(rep_kin.invalid_frame_count, 2);
    assert!(rep_kin.frames[0].valid);
    assert!(!rep_kin.frames[1].valid);
    assert!(!rep_kin.frames[2].valid);
    // Invalid frames must NOT produce fake clearance values from stale static fallback geometry!
    assert!(rep_kin.frames[1].min_clearance_mm.is_none());
    assert!(rep_kin.frames[2].min_clearance_mm.is_none());
    assert!(
        rep_kin.frames[2]
            .kinematic_lin_residual_mm
            .is_some_and(|r| r > 0.5),
        "expected recorded kinematic residual > 0.5 mm, got {:?}",
        rep_kin.frames[2].kinematic_lin_residual_mm
    );

    // 4. Under-determined kinematic follower (only 1-DOF Distance mate -> 5 unconstrained DOFs)
    let mut asm_under = AssemblyDocument::empty("UnderdeterminedFollowerAsm");
    let c_d = asm_under.add_part_component(
        "Driver",
        "D-1",
        blk.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.6; 3],
    );
    let c_f = asm_under.add_part_component(
        "FreeFollower",
        "FF-1",
        blk,
        [30.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.7; 3],
    );
    asm_under.add_mate(
        "OnlyDistance",
        c_d,
        c_f,
        MateKind::Distance {
            axis: MateAxis::X,
            distance_mm: 30.0,
        },
    );
    let rep_under = run_motion_study_with_config(
        &asm_under,
        &MotionStudyConfig::for_component_id(
            c_d,
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            10.0,
            3,
        ),
        None,
    );
    assert_eq!(rep_under.status, MotionStudyStatus::IncompleteUnverified);
    assert!(!rep_under.status.is_collision_free_verified());
    assert!(
        rep_under
            .unverified_reasons
            .iter()
            .any(|r| r.contains("Unterbestimmte Kinematik-Folgeteile")),
        "expected under-determined follower reason, got {:?}",
        rep_under.unverified_reasons
    );
}

#[test]
fn p2_narrow_mid_sample_obstacle_translation_and_rotation_caught_by_conservative_interval() {
    // 1. Translation: 1 mm wide pin at X=12.5 mm strictly between 3 discrete samples [0, 25, 50]
    let thin_slider = make_box("ThinSlider", 0.0, 0.0, 2.0, 10.0, 10.0);
    let thin_pin = make_box("NarrowPin1mm", 0.0, 0.0, 1.0, 10.0, 10.0);
    let mut asm_t = AssemblyDocument::empty("NarrowTransObstacle");
    let c_s = asm_t.add_part_component(
        "ThinSlider",
        "TS-1",
        thin_slider,
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.4, 0.6, 0.8],
    );
    let c_p = asm_t.add_part_component(
        "NarrowPin1mm",
        "NP-1",
        thin_pin,
        [12.5, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.9, 0.2, 0.2],
    );

    let mut cfg_disc_t = MotionStudyConfig::for_component_id(
        c_s,
        [0.0; 3],
        [1.0, 0.0, 0.0],
        MotionKind::TranslateMm,
        0.0,
        50.0,
        3,
    );
    cfg_disc_t.coverage_mode = MotionCoverageMode::DiscreteSamplesOnly;
    let rep_disc_t = run_motion_study_with_config(&asm_t, &cfg_disc_t, None);
    assert_eq!(rep_disc_t.status, MotionStudyStatus::SampledOnly);
    assert!(!rep_disc_t.any_collision);
    assert!(!rep_disc_t.status.is_collision_free_verified());

    let mut cfg_cons_t = cfg_disc_t.clone();
    cfg_cons_t.coverage_mode = MotionCoverageMode::ConservativeInterval;
    let rep_cons_t = run_motion_study_with_config(&asm_t, &cfg_cons_t, None);
    assert_eq!(rep_cons_t.status, MotionStudyStatus::Colliding);
    assert!(rep_cons_t.any_collision);
    assert!(!rep_cons_t.status.is_collision_free_verified());
    assert!(rep_cons_t.adaptive_eval_count >= 1);
    let det_t = rep_cons_t
        .first_collision_detail
        .as_ref()
        .expect("collision detail must be populated");
    let (lo_t, hi_t) = det_t.interval.expect("bracketing interval required");
    assert!(lo_t <= det_t.value && det_t.value <= hi_t);
    assert!(det_t.interval_tolerance > 0.0);
    assert!((det_t.value - 12.5).abs() < 1.5);
    assert!(
        (det_t.comp_a_id == c_s && det_t.comp_b_id == c_p)
            || (det_t.comp_a_id == c_p && det_t.comp_b_id == c_s)
    );
    assert!(det_t.interference_volume_mm3 > 0.0);
    assert!(det_t.point_a_mm.iter().all(|v| v.is_finite()));
    assert!(det_t.point_b_mm.iter().all(|v| v.is_finite()));

    // 2. Rotation: 2x2 mm pin at exact 45 deg (radius 40 mm), strictly between 4 discrete samples [0, 30, 60, 90]
    let arm_part = make_box("ThinArm", 40.0, 0.0, 8.0, 10.0, 2.0);
    let rot_pin = make_box("RotPin2mm", 0.0, 0.0, 2.0, 10.0, 2.0);
    let rad45 = 45.0_f64.to_radians();
    let pin_x = 40.0 * rad45.cos();
    let pin_z = -40.0 * rad45.sin();

    let mut asm_r = AssemblyDocument::empty("NarrowRotObstacle");
    let c_arm = asm_r.add_part_component(
        "ThinArm",
        "TA-1",
        arm_part,
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.4, 0.6, 0.8],
    );
    let c_rpin = asm_r.add_part_component(
        "RotPin2mm",
        "RP-1",
        rot_pin,
        [pin_x, 0.0, pin_z],
        [0.0; 3],
        true,
        [0.9, 0.2, 0.2],
    );

    let mut cfg_disc_r = MotionStudyConfig::for_component_id(
        c_arm,
        [0.0; 3],
        [0.0, 1.0, 0.0],
        MotionKind::RotateDeg,
        0.0,
        90.0,
        4,
    );
    cfg_disc_r.coverage_mode = MotionCoverageMode::DiscreteSamplesOnly;
    let rep_disc_r = run_motion_study_with_config(&asm_r, &cfg_disc_r, None);
    assert_eq!(rep_disc_r.status, MotionStudyStatus::SampledOnly);
    assert!(!rep_disc_r.any_collision);
    assert!(!rep_disc_r.status.is_collision_free_verified());

    let mut cfg_cons_r = cfg_disc_r.clone();
    cfg_cons_r.coverage_mode = MotionCoverageMode::ConservativeInterval;
    let rep_cons_r = run_motion_study_with_config(&asm_r, &cfg_cons_r, None);
    assert_eq!(rep_cons_r.status, MotionStudyStatus::Colliding);
    assert!(rep_cons_r.any_collision);
    assert!(rep_cons_r.adaptive_eval_count >= 1);
    let det_r = rep_cons_r
        .first_collision_detail
        .as_ref()
        .expect("rotation collision detail must be populated");
    let (lo_r, hi_r) = det_r
        .interval
        .expect("rotation bracketing interval required");
    assert!(lo_r <= det_r.value && det_r.value <= hi_r);
    assert!((det_r.value - 45.0).abs() < 3.0);
    assert!(
        (det_r.comp_a_id == c_arm && det_r.comp_b_id == c_rpin)
            || (det_r.comp_a_id == c_rpin && det_r.comp_b_id == c_arm)
    );
    assert!(det_r.interference_volume_mm3 > 0.0);
}

#[test]
fn p2_narrow_clearance_gaps_analytical_and_independent_dense_reference_plus_budget_cap() {
    // Slider (10x10x10, Z in [-5, +5]) sweeps X = 0..10 mm past a localized 2 mm wide pin
    // centered at X = 5 mm, Z_min = 5.0 + gap_mm. Exact analytical minimum clearance = gap_mm.
    let slider = make_box("Slider10", 0.0, 0.0, 10.0, 10.0, 10.0);
    let pin = make_box("LocalPin", 0.0, 0.0, 2.0, 10.0, 4.0);

    for gap_mm in [0.5_f64, 0.05_f64] {
        let mut asm = AssemblyDocument::empty(format!("Gap_{gap_mm}"));
        let c_slider = asm.add_part_component(
            "Slider",
            "SL-1",
            slider.clone(),
            [0.0, 0.0, 0.0],
            [0.0; 3],
            false,
            [0.4, 0.6, 0.8],
        );
        // Slider Z_max = +5.0; Pin has sz=4.0 centered at cz -> Z_min = cz - 2.0 = 5.0 + gap_mm => cz = 7.0 + gap_mm
        asm.add_part_component(
            "Pin",
            "PN-1",
            pin.clone(),
            [5.0, 0.0, 7.0 + gap_mm],
            [0.0; 3],
            true,
            [0.8, 0.3, 0.3],
        );

        // Conservative interval proof (coarse 3 discrete steps -> adaptive bisection certifies exact gap!)
        let mut cfg_cons = MotionStudyConfig::for_component_id(
            c_slider,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            10.0,
            3,
        );
        cfg_cons.coverage_mode = MotionCoverageMode::ConservativeInterval;
        cfg_cons.min_interval_tol = 0.05;
        cfg_cons.max_adaptive_evals = 256;
        let rep_cons = run_motion_study_with_config(&asm, &cfg_cons, None);
        assert_eq!(
            rep_cons.status,
            MotionStudyStatus::VerifiedRange,
            "gap={gap_mm} mm must certify VerifiedRange, got {:?}, reasons={:?}",
            rep_cons.status,
            rep_cons.unverified_reasons
        );
        assert!(rep_cons.status.is_collision_free_verified());
        assert_eq!(rep_cons.uncertified_interval_count, 0);
        assert!(rep_cons.certified_interval_count >= 1);
        let min_c = rep_cons
            .overall_min_clearance_mm
            .expect("clearance must be recorded");
        assert!(
            (min_c - gap_mm).abs() < 1e-2,
            "conservative min clearance {min_c} vs analytical {gap_mm} mm"
        );

        // Independent dense discrete reference check (reference comparison ONLY, NOT a mathematical proof!)
        let mut cfg_ref = cfg_cons.clone();
        cfg_ref.coverage_mode = MotionCoverageMode::DiscreteSamplesOnly;
        cfg_ref.steps = 101;
        let rep_ref = run_motion_study_with_config(&asm, &cfg_ref, None);
        assert_eq!(rep_ref.status, MotionStudyStatus::SampledOnly);
        assert!(!rep_ref.status.is_collision_free_verified());
        let ref_min_c = rep_ref
            .overall_min_clearance_mm
            .expect("reference clearance must be recorded");
        assert!(
            (ref_min_c - gap_mm).abs() < 1e-2,
            "independent dense reference min clearance {ref_min_c} vs analytical {gap_mm} mm"
        );
    }

    // Deliberate budget cap on 0.05 mm gap -> MUST fail closed to IncompleteUnverified!
    let mut asm_tight = AssemblyDocument::empty("TightGapBudgetCap");
    let c_slider_t = asm_tight.add_part_component(
        "Slider",
        "SL-1",
        slider.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.4, 0.6, 0.8],
    );
    asm_tight.add_part_component(
        "Pin",
        "PN-1",
        pin.clone(),
        [5.0, 0.0, 7.05],
        [0.0; 3],
        true,
        [0.8, 0.3, 0.3],
    );
    let mut cfg_capped = MotionStudyConfig::for_component_id(
        c_slider_t,
        [0.0; 3],
        [1.0, 0.0, 0.0],
        MotionKind::TranslateMm,
        0.0,
        10.0,
        3,
    );
    cfg_capped.max_adaptive_evals = 2;
    let rep_capped = run_motion_study_with_config(&asm_tight, &cfg_capped, None);
    assert_eq!(rep_capped.status, MotionStudyStatus::IncompleteUnverified);
    assert!(!rep_capped.status.is_collision_free_verified());
    assert!(rep_capped.uncertified_interval_count > 0);
    assert!(
        rep_capped
            .unverified_reasons
            .iter()
            .any(|r| r.contains("Auswertungsbudget")),
        "expected budget exhaustion reason, got {:?}",
        rep_capped.unverified_reasons
    );

    // Zero-clearance tangential grazing contact (gap = 0.0 mm) must NEVER certify VerifiedRange!
    let mut asm_graze = AssemblyDocument::empty("ZeroGapGrazing");
    let c_slider_g = asm_graze.add_part_component(
        "Slider",
        "SL-1",
        slider,
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.4, 0.6, 0.8],
    );
    asm_graze.add_part_component(
        "Pin",
        "PN-1",
        pin,
        [5.0, 0.0, 7.0],
        [0.0; 3],
        true,
        [0.8, 0.3, 0.3],
    );
    let rep_graze = run_motion_study_with_config(
        &asm_graze,
        &MotionStudyConfig::for_component_id(
            c_slider_g,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            10.0,
            3,
        ),
        None,
    );
    assert!(!rep_graze.status.is_collision_free_verified());
    assert!(matches!(
        rep_graze.status,
        MotionStudyStatus::IncompleteUnverified | MotionStudyStatus::Colliding
    ));
}

#[test]
fn p2_moving_vs_moving_coupled_gears_and_lm_kinematic_followers() {
    // 1. Moving-vs-moving coupled rotating gears (GearA at X=0, GearB at X=60, GearRatio=1.0).
    // GearA arm extends 30.5 mm along +X (width 2 mm along Z), rotated initially by -45 deg around Y.
    // GearB arm extends 30.5 mm along -X (width 2 mm along Z), rotated initially by +45 deg around Y.
    // When GearA sweeps 0..90 deg around +Y (steps=4 -> 0, 30, 60, 90), GearB rotates 0..-90 deg!
    // At 30/60 deg (15 deg off-axis), max X reach = 30.5*cos(15) + 1*sin(15) = 29.72 mm -> 0.56 mm gap!
    // At exactly 45 deg (strictly between 30 and 60 deg), both arms align along X and overlap 1.0 mm (20 mm^3)!
    let arm_a = make_box("GearArmA", 15.25, 0.0, 30.5, 10.0, 2.0);
    let arm_b = make_box("GearArmB", -15.25, 0.0, 30.5, 10.0, 2.0);

    let mut asm_gear_hit = AssemblyDocument::empty("MovingVsMovingGearCollision");
    let ga = asm_gear_hit.add_part_component(
        "GearA",
        "GA-1",
        arm_a,
        [0.0, 0.0, 0.0],
        [0.0, -45.0, 0.0],
        false,
        [0.4, 0.6, 0.8],
    );
    let gb = asm_gear_hit.add_part_component(
        "GearB",
        "GB-1",
        arm_b,
        [60.0, 0.0, 0.0],
        [0.0, 45.0, 0.0],
        false,
        [0.8, 0.5, 0.3],
    );
    asm_gear_hit.add_geometric_mate(
        "GearMesh",
        ga,
        gb,
        MateKind::GearRatio {
            axis: MateAxis::Y,
            ratio: 1.0,
        },
        Some(MateAnchor::new([0.0; 3], [0.0, 1.0, 0.0])),
        Some(MateAnchor::new([0.0; 3], [0.0, 1.0, 0.0])),
    );

    let mut cfg_g_disc = MotionStudyConfig::for_component_id(
        ga,
        [0.0; 3],
        [0.0, 1.0, 0.0],
        MotionKind::RotateDeg,
        0.0,
        90.0,
        4,
    );
    cfg_g_disc.coverage_mode = MotionCoverageMode::DiscreteSamplesOnly;
    let rep_g_disc = run_motion_study_with_config(&asm_gear_hit, &cfg_g_disc, None);
    assert_eq!(rep_g_disc.status, MotionStudyStatus::SampledOnly);
    assert!(!rep_g_disc.any_collision);

    let mut cfg_g_cons = cfg_g_disc.clone();
    cfg_g_cons.coverage_mode = MotionCoverageMode::ConservativeInterval;
    let rep_g_cons = run_motion_study_with_config(&asm_gear_hit, &cfg_g_cons, None);
    assert_eq!(rep_g_cons.status, MotionStudyStatus::Colliding);
    assert!(rep_g_cons.any_collision);
    let g_det = rep_g_cons
        .first_collision_detail
        .as_ref()
        .expect("coupled gear collision detail required");
    assert!(
        (g_det.comp_a_id == ga && g_det.comp_b_id == gb)
            || (g_det.comp_a_id == gb && g_det.comp_b_id == ga)
    );
    assert!((g_det.value - 45.0).abs() < 3.0);

    // Shorten both arms to 20 mm (total 40 mm < 50 mm center spacing -> 10 mm min clearance)
    // -> moving-vs-moving coupled gear sweep certifies VerifiedRange!
    let short_a = make_box("ShortGearA", 10.0, 0.0, 20.0, 10.0, 2.0);
    let short_b = make_box("ShortGearB", -10.0, 0.0, 20.0, 10.0, 2.0);
    let mut asm_gear_safe = AssemblyDocument::empty("MovingVsMovingGearSafe");
    let sga = asm_gear_safe.add_part_component(
        "GearA",
        "GA-1",
        short_a,
        [0.0, 0.0, 0.0],
        [0.0, -45.0, 0.0],
        false,
        [0.4, 0.6, 0.8],
    );
    let sgb = asm_gear_safe.add_part_component(
        "GearB",
        "GB-1",
        short_b,
        [50.0, 0.0, 0.0],
        [0.0, 45.0, 0.0],
        false,
        [0.8, 0.5, 0.3],
    );
    asm_gear_safe.add_geometric_mate(
        "GearMeshSafe",
        sga,
        sgb,
        MateKind::GearRatio {
            axis: MateAxis::Y,
            ratio: 1.0,
        },
        Some(MateAnchor::new([0.0; 3], [0.0, 1.0, 0.0])),
        Some(MateAnchor::new([0.0; 3], [0.0, 1.0, 0.0])),
    );
    let rep_g_safe = run_motion_study_with_config(
        &asm_gear_safe,
        &MotionStudyConfig::for_component_id(
            sga,
            [0.0; 3],
            [0.0, 1.0, 0.0],
            MotionKind::RotateDeg,
            0.0,
            90.0,
            4,
        ),
        None,
    );
    assert_eq!(rep_g_safe.status, MotionStudyStatus::VerifiedRange);
    assert!(rep_g_safe.status.is_collision_free_verified());
    assert!(
        rep_g_safe
            .overall_min_clearance_mm
            .is_some_and(|c| (9.0..=11.0).contains(&c)),
        "expected ~10 mm gear clearance, got {:?}",
        rep_g_safe.overall_min_clearance_mm
    );

    // 2. Non-gear LM kinematic follower: detects collision cleanly, and when collision-free
    // honestly refuses VerifiedRange (no analytical Lipschitz bound for LM follower paths).
    let blk = make_box("Blk20", 0.0, 0.0, 20.0, 20.0, 20.0);
    let mut asm_lm = AssemblyDocument::empty("LmFollowerIntegrity");
    let drv = asm_lm.add_part_component(
        "Driver",
        "D-1",
        blk.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.5; 3],
    );
    let fol = asm_lm.add_part_component(
        "Follower",
        "F-1",
        blk.clone(),
        [30.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.4, 0.7, 0.4],
    );
    asm_lm.add_part_component(
        "Obstacle",
        "O-1",
        blk,
        [75.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.9, 0.2, 0.2],
    );
    asm_lm.add_mate(
        "RigidLink",
        drv,
        fol,
        MateKind::Rigid {
            offset_mm: [30.0, 0.0, 0.0],
        },
    );

    // Collision-free stroke (0..10 mm -> Follower moves to X=40, 15 mm from Obstacle at X=75):
    // ConservativeInterval must report IncompleteUnverified (no LM Lipschitz bound!)
    let rep_lm_clear = run_motion_study_with_config(
        &asm_lm,
        &MotionStudyConfig::for_component_id(
            drv,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            10.0,
            3,
        ),
        None,
    );
    assert_eq!(rep_lm_clear.status, MotionStudyStatus::IncompleteUnverified);
    assert!(!rep_lm_clear.status.is_collision_free_verified());
    assert!(rep_lm_clear.uncertified_interval_count > 0);
    assert!(
        rep_lm_clear
            .unverified_reasons
            .iter()
            .any(|r| r.contains("Lipschitz")),
        "expected LM Lipschitz explanation, got {:?}",
        rep_lm_clear.unverified_reasons
    );

    // Colliding stroke (0..35 mm -> Follower hits Obstacle at X=75) -> Colliding!
    let rep_lm_hit = run_motion_study_with_config(
        &asm_lm,
        &MotionStudyConfig::for_component_id(
            drv,
            [0.0; 3],
            [1.0, 0.0, 0.0],
            MotionKind::TranslateMm,
            0.0,
            35.0,
            5,
        ),
        None,
    );
    assert_eq!(rep_lm_hit.status, MotionStudyStatus::Colliding);
    assert!(rep_lm_hit.any_collision);
}

#[test]
fn p5_cooperative_cancellation_and_occt_mutex_contention_breakdown() {
    let blk = make_box("Block20", 0.0, 0.0, 20.0, 20.0, 20.0);
    let mut asm = AssemblyDocument::empty("CancelAndContention");
    let c_mov = asm.add_part_component(
        "Slider",
        "S-1",
        blk.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.5; 3],
    );
    asm.add_part_component(
        "StaticWall",
        "W-1",
        blk,
        [100.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );

    // 1. Pre-cancelled token exits immediately as Cancelled (never green!)
    let pre_cancel = CancellationToken::new();
    pre_cancel.cancel();
    let cfg = MotionStudyConfig::for_component_id(
        c_mov,
        [0.0; 3],
        [1.0, 0.0, 0.0],
        MotionKind::TranslateMm,
        0.0,
        60.0,
        40,
    );
    let rep_pre = run_motion_study_with_config(&asm, &cfg, Some(&pre_cancel));
    assert_eq!(rep_pre.status, MotionStudyStatus::Cancelled);
    assert!(!rep_pre.status.is_collision_free_verified());
    assert!(rep_pre.frames.is_empty());
    assert!(rep_pre.timing.total_elapsed_ms < 100.0);

    // 2. Deterministic barrier-synchronized OCCT contention + cooperative cancellation:
    // Competing thread holds `g_occt_kernel_mutex` in a real heavy OCCT tessellation while
    // the motion study waits on OCCT and receives cancellation; verify prompt exit and
    // honest `occt_mutex_wait_ms` vs `compute_ms` timing breakdown.
    let heavy_cyl = BrepSolid::make_cylinder(30.0, 80.0, [0.0; 3], [0.0, 1.0, 0.0])
        .expect("make cylinder for contention");
    let start_barrier = Arc::new(Barrier::new(2));
    let contender_done = Arc::new(AtomicBool::new(false));
    let cancel_tok = CancellationToken::new();

    let b_contender = Arc::clone(&start_barrier);
    let done_contender = Arc::clone(&contender_done);
    let cancel_trigger = cancel_tok.clone();
    let contender = std::thread::spawn(move || {
        b_contender.wait();
        // Hold `g_occt_kernel_mutex` via real OCCT fine tessellation across multiple iterations
        // so the motion thread deterministically encounters contention.
        for iter in 0..8 {
            let _mesh = heavy_cyl.tessellate(0.015, 0.05);
            if iter == 1 {
                cancel_trigger.cancel();
            }
            if done_contender.load(Ordering::Acquire) {
                break;
            }
        }
    });

    let asm_worker = asm.clone();
    let cfg_worker = cfg.clone();
    let cancel_worker = cancel_tok.clone();
    let b_worker = Arc::clone(&start_barrier);
    let done_worker = Arc::clone(&contender_done);
    let worker = std::thread::spawn(move || {
        b_worker.wait();
        // Yield briefly once to ensure contender enters OCCT lock right alongside us
        std::thread::sleep(Duration::from_millis(2));
        let t_start = Instant::now();
        let rep = run_motion_study_with_config(&asm_worker, &cfg_worker, Some(&cancel_worker));
        let wall_ms = t_start.elapsed().as_secs_f64() * 1000.0;
        done_worker.store(true, Ordering::Release);
        (rep, wall_ms)
    });

    let (rep_contended, wall_ms) = worker.join().expect("motion worker join");
    contender.join().expect("contender join");

    assert_eq!(
        rep_contended.status,
        MotionStudyStatus::Cancelled,
        "contended motion study must cancel cleanly, got {:?}",
        rep_contended.status
    );
    assert!(!rep_contended.status.is_collision_free_verified());
    assert!(rep_contended.timing.total_elapsed_ms >= 0.0);
    assert!(rep_contended.timing.occt_mutex_wait_ms >= 0.0);
    assert!(rep_contended.timing.compute_ms >= 0.0);
    assert!(
        (rep_contended.timing.occt_mutex_wait_ms + rep_contended.timing.compute_ms
            - rep_contended.timing.total_elapsed_ms)
            .abs()
            < 1e-6,
        "timing split must sum to total_elapsed_ms: {:?}",
        rep_contended.timing
    );
    assert!(
        rep_contended.timing.occt_mutex_wait_ms > 0.0,
        "expected measurable occt_mutex_wait_ms under barrier-held OCCT contention, got {:?} (wall={wall_ms:.2} ms)",
        rep_contended.timing
    );
}

#[test]
fn p1_p3_request_identity_drift_and_off_live_apply_motion_frame_pose_validated() {
    let blk = make_box("Block20", 0.0, 0.0, 20.0, 20.0, 20.0);
    let mut asm = AssemblyDocument::empty("IdentityAndApply");
    let _base = asm.add_part_component(
        "Base",
        "B-1",
        blk.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    let c_jaw = asm.add_part_component(
        "Jaw",
        "J-1",
        blk,
        [40.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.7; 3],
    );
    let base_out = asm.solve_and_build(0.4);
    let cfg = MotionStudyConfig::for_component_id(
        c_jaw,
        [40.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        MotionKind::TranslateMm,
        0.0,
        20.0,
        5,
    );

    let id0 = MotionStudyRequestIdentity::compute(&asm, Some(&base_out), &cfg);
    let id0_again = MotionStudyRequestIdentity::compute(&asm, Some(&base_out), &cfg);
    assert_eq!(id0, id0_again);
    assert!(id0.diff_reasons_de(&id0_again).is_empty());

    // Changing config (steps / coverage mode / end_val) immediately drifts identity
    let mut cfg_mod = cfg.clone();
    cfg_mod.end_val = 25.0;
    let id_cfg_mod = MotionStudyRequestIdentity::compute(&asm, Some(&base_out), &cfg_mod);
    assert_ne!(id0.combined_sha256, id_cfg_mod.combined_sha256);
    assert!(!id0.diff_reasons_de(&id_cfg_mod).is_empty());

    // Mutating assembly pose immediately drifts assembly_content_hash
    let mut asm_moved = asm.clone();
    asm_moved.components[1].translation_mm[0] = 42.0;
    let id_asm_mod = MotionStudyRequestIdentity::compute(&asm_moved, Some(&base_out), &cfg);
    assert_ne!(id0.assembly_content_hash, id_asm_mod.assembly_content_hash);
    assert!(!id0.diff_reasons_de(&id_asm_mod).is_empty());

    // Run fresh motion study -> VerifiedRange
    let rep = run_motion_study_with_config(&asm, &cfg, None);
    assert_eq!(rep.status, MotionStudyStatus::VerifiedRange);
    assert_eq!(rep.request_identity.as_ref(), Some(&id0));

    // Frame 0 (value=0.0): exact no-op preserves ContentHash bit-for-bit!
    let hash_orig = ContentHash::from_json(&asm);
    let staged_f0 =
        apply_motion_frame_pose_validated(&asm, &rep, 0).expect("frame 0 apply must succeed");
    assert_eq!(ContentHash::from_json(&staged_f0), hash_orig);

    // Frame 4 (value=+20.0 mm): staged document updates Jaw X from 40 -> 60 mm cleanly without mutating original
    let staged_f4 =
        apply_motion_frame_pose_validated(&asm, &rep, 4).expect("frame 4 apply must succeed");
    assert!((asm.components[1].translation_mm[0] - 40.0).abs() < 1e-9);
    assert!((staged_f4.components[1].translation_mm[0] - 60.0).abs() < 1e-6);
    assert_ne!(ContentHash::from_json(&staged_f4), hash_orig);

    // Fail-closed rejections:
    // a) Out-of-bounds frame index
    assert!(apply_motion_frame_pose_validated(&asm, &rep, 99).is_err());

    // b) Stale report (mutated doc no longer matches report.request_identity)
    assert!(apply_motion_frame_pose_validated(&asm_moved, &rep, 4).is_err());

    // c) Failed / Cancelled report status
    let mut rep_failed = rep.clone();
    rep_failed.status = MotionStudyStatus::Failed;
    assert!(apply_motion_frame_pose_validated(&asm, &rep_failed, 4).is_err());

    let mut rep_cancelled = rep.clone();
    rep_cancelled.status = MotionStudyStatus::Cancelled;
    assert!(apply_motion_frame_pose_validated(&asm, &rep_cancelled, 4).is_err());

    // d) Invalid frame
    let mut rep_invalid_frame = rep.clone();
    rep_invalid_frame.frames[4].valid = false;
    rep_invalid_frame.frames[4].invalid_reason = Some("test invalid".into());
    assert!(apply_motion_frame_pose_validated(&asm, &rep_invalid_frame, 4).is_err());

    // e) Non-finite pose injected into frame
    let mut rep_nan = rep.clone();
    rep_nan.frames[4].target_pose_translation_mm[0] = f64::NAN;
    assert!(apply_motion_frame_pose_validated(&asm, &rep_nan, 4).is_err());

    // f) Fixed component cannot accept moved pose
    let mut asm_fixed = asm.clone();
    asm_fixed.components[1].fixed = true;
    let mut rep_fixed = rep.clone();
    rep_fixed.request_identity = None;
    assert!(apply_motion_frame_pose_validated(&asm_fixed, &rep_fixed, 4).is_err());
}
