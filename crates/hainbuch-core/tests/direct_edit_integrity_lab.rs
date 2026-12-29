//! Direct-Edit B-Rep Integrity Laboratory (Cycle 19C — Package A1 & A2).
//!
//! End-to-end kernel + core verification for:
//! - Package A1: Atomic per-face `delete_face` verification on DN110 (`examples/spannflansch_dn110.hcad`)
//!   rejecting silent no-ops (`[1]`, `[15]`, `[16]`) AND mixed partial deletions (`[15, 4]`, `[4, 15]`,
//!   `[16, 4]`, `[4, 16]`, `[15, 16, 4]`) fail-closed with zero mutation while removing `[4]` cleanly,
//!   plus deterministic cooperative cancellation with clean OCCT lock release and zero late commit.
//! - Package A2: Exact conical/tapered `move_face` (`+3 mm` / `-3 mm` frustum, zero stepped cylinder,
//!   point-in-solid witnesses, hollow cone, bottom-cap symmetry, sloped/drafted prism), fail-closed
//!   rejection on apex-crossing & unsupported freeform/torus/filleted caps, positive planar/cylindrical
//!   controls, Preview == Commit equality, and Undo/Rollback parity.

use hainbuch_core::history::UndoHistory;
use hainbuch_core::job::CancellationToken;
use hainbuch_core::{BasePlane, DiagCode, FeatureKind, PartDocument, PlaneRef, RebuildCache};
use hainbuch_kernel::{
    with_occt_cancellation, BrepSolid, KernelCancelFlag, KernelErrorCode, PlaneFrame, SurfaceKind,
};
use hainbuch_sketch::Sketch2D;
use std::path::Path;
use std::sync::{Arc, Barrier};
use std::thread;

fn load_dn110() -> PartDocument {
    let ex_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/spannflansch_dn110.hcad");
    PartDocument::load_from_file(&ex_path).expect("load examples/spannflansch_dn110.hcad")
}

fn build_parametric_cone_doc() -> PartDocument {
    let mut doc = PartDocument::empty("Cycle19C_TruncatedCone");
    let mut sk = Sketch2D::new();
    let p0 = sk.add_point(0.0, 0.0, true);
    let p1 = sk.add_point(20.0, 0.0, false);
    let p2 = sk.add_point(10.0, 30.0, false);
    let p3 = sk.add_point(0.0, 30.0, false);
    sk.add_line(p0, p1, false);
    sk.add_line(p1, p2, false);
    sk.add_line(p2, p3, false);
    sk.add_line(p3, p0, false);
    let f_sk = doc.push_feature(
        "Skizze_Kegelstumpf",
        FeatureKind::Sketch {
            plane: PlaneRef {
                base: BasePlane::Front,
                offset_mm: 0.0,
                angle_deg: 0.0,
            },
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Kegelstumpf_Revolve",
        FeatureKind::RevolveBoss {
            sketch_id: f_sk,
            angle_deg: 360.0,
        },
    );
    doc
}

// =============================================================================
// PACKAGE A1: ATOMIC PER-FACE delete_face & COOPERATIVE CANCELLATION
// =============================================================================

#[test]
fn package_a1_dn110_delete_face_atomic_per_face_verification_and_zero_partial_mutation() {
    let base_doc = load_dn110();
    let base_out = base_doc.rebuild(0.2);
    assert!(
        !base_out.has_errors(),
        "DN110 baseline rebuild errors: {:?}",
        base_out.diagnostics
    );
    let solid = base_out.solid.as_ref().expect("DN110 solid");
    let base_mp = solid.mass_properties();
    let base_brep = solid.brep_ascii().expect("base brep");
    assert_eq!(base_mp.num_solids, 1);
    assert_eq!(base_mp.num_faces, 25, "DN110 must have 25 faces");

    // 1. Individual unremovable faces [1], [15], [16] MUST fail closed naming exact face ID
    for fid in [1u32, 15, 16] {
        let err = solid
            .delete_faces(&[fid])
            .err()
            .unwrap_or_else(|| panic!("DN110 delete_faces([{fid}]) must fail closed"));
        assert_eq!(err.code, KernelErrorCode::OperationFailed);
        assert!(
            err.message.contains(&format!("[{fid}]")),
            "error for [{fid}] must name un-deleted face ID: {}",
            err.message
        );
    }

    // 2. Mixed unremovable + removable selections MUST fail closed atomically naming EVERY un-deleted face!
    for (sel, expected_undeleted) in [
        (&[15u32, 4][..], &[15u32][..]),
        (&[4, 15][..], &[15][..]),
        (&[16, 4][..], &[16][..]),
        (&[4, 16][..], &[16][..]),
        (&[15, 16, 4][..], &[15, 16][..]),
        (&[1, 4, 15][..], &[1, 15][..]),
    ] {
        let err = solid
            .delete_faces(sel)
            .err()
            .unwrap_or_else(|| panic!("DN110 mixed delete_faces({sel:?}) must fail closed"));
        assert_eq!(err.code, KernelErrorCode::OperationFailed);
        for &ufid in expected_undeleted {
            assert!(
                err.message.contains(&format!("#{ufid}(")),
                "mixed delete_faces({sel:?}) error must name un-deleted face #{ufid}: {}",
                err.message
            );
        }
    }

    // 3. Valid positive control: delete_faces([4]) alone removes the M10 bolt hole cleanly (25 -> 24 faces)
    let del4 = solid
        .delete_faces(&[4])
        .expect("DN110 delete_faces([4]) must succeed");
    let d4_audit = del4.validate_geometry_report();
    assert!(d4_audit.is_valid, "del4 invalid: {:?}", d4_audit.issues);
    assert_eq!(d4_audit.solid_count, 1);
    assert_eq!(d4_audit.open_shell_count, 0);
    assert_eq!(
        d4_audit.face_count, 24,
        "DN110 [4] must reduce 25 -> 24 faces"
    );
    let expected_bore_vol = std::f64::consts::PI * 5.25_f64.powi(2) * 18.0;
    let dv = d4_audit.volume_mm3 - base_mp.volume_mm3;
    assert!(
        (dv - expected_bore_vol).abs() < 1.0,
        "DN110 [4] bore removal deltaV mismatch: actual={dv:.4}, expected={expected_bore_vol:.4}"
    );
    // Confirm the bore at centroid (-44, 9, 0) is genuinely absent from the post-op mesh
    let d4_mesh = del4.tessellate(0.2, 0.25);
    let bore_still_present = d4_mesh.faces.iter().any(|f| {
        let c = f.centroid_world_f64();
        f.is_cylindrical
            && (c[0] + 44.0).abs() < 0.5
            && (c[1] - 9.0).abs() < 0.5
            && c[2].abs() < 0.5
    });
    assert!(
        !bore_still_present,
        "DN110 bore face #4 must be genuinely removed from post-op B-Rep"
    );

    // 4. PartDocument / Eval / Undo atomicity: failed mixed DeleteFace leaves solid 100% untouched!
    let mut history = UndoHistory::default();
    let mut doc = base_doc.clone();
    history.push(doc.clone());

    let del_fid = doc.add_delete_face("BadMixedDelete", vec![15, 4], Some(&base_out.mesh));
    doc.auto_bind_tnp_for_feature(del_fid, &base_out.tnp_registry);
    let failed_out = doc.rebuild(0.2);
    assert!(
        failed_out.has_errors(),
        "mixed [15, 4] DeleteFace in PartDocument must produce an error diagnostic"
    );
    assert!(
        failed_out
            .diagnostics
            .iter()
            .any(|d| d.feature_id == del_fid
                && d.code == DiagCode::Kernel
                && d.message.contains("15")),
        "diagnostic must attribute exact un-deleted face 15 to DeleteFace feature: {:?}",
        failed_out.diagnostics
    );
    let unchanged_solid = failed_out
        .solid
        .as_ref()
        .expect("pre-feature solid preserved");
    assert_eq!(
        unchanged_solid.mass_properties().num_faces,
        25,
        "failed mixed DeleteFace must commit ZERO partial mutation (must stay 25 faces, not 24)"
    );
    assert_eq!(
        unchanged_solid.brep_ascii().expect("unchanged brep"),
        base_brep,
        "failed mixed DeleteFace must leave B-Rep byte-identical to baseline"
    );

    // Transactional rollback via UndoHistory restores clean 0-error document
    let restored = history.undo(doc).expect("undo failed DeleteFace");
    let restored_out = restored.rebuild(0.2);
    assert!(!restored_out.has_errors());
    assert_eq!(restored_out.mass_props.num_faces, 25);
    assert_eq!(
        restored_out
            .solid
            .as_ref()
            .expect("restored solid")
            .brep_ascii()
            .expect("restored brep"),
        base_brep
    );

    // 5. Partial out-of-bounds face list [4, 9999] with mesh signatures MUST fail closed (never drop 9999!)
    let mut oob_doc = base_doc.clone();
    let oob_fid = oob_doc.add_delete_face("PartialOob", vec![4, 9999], Some(&base_out.mesh));
    let oob_out = oob_doc.rebuild(0.2);
    assert!(
        oob_out.has_errors(),
        "DeleteFace([4, 9999]) must fail closed instead of dropping invalid ID 9999"
    );
    assert!(
        oob_out
            .diagnostics
            .iter()
            .any(|d| d.feature_id == oob_fid && d.message.contains("9999")),
        "diagnostic should name invalid face 9999: {:?}",
        oob_out.diagnostics
    );
    assert_eq!(
        oob_out
            .solid
            .as_ref()
            .expect("oob solid")
            .mass_properties()
            .num_faces,
        25
    );
}

#[test]
fn package_a1_delete_face_cooperative_cancellation_releases_lock_and_commits_zero() {
    let base_doc = load_dn110();
    let mut cache = RebuildCache::default();
    let base_out = base_doc.rebuild_incremental(&mut cache, 0.2);
    assert!(!base_out.has_errors());
    let base_solid = base_out.solid.expect("DN110 base solid");

    // 1. Kernel-level cooperative cancellation on delete_faces returns Cancelled immediately
    let flag = KernelCancelFlag::new();
    flag.cancel();
    let err = with_occt_cancellation(&flag, || base_solid.delete_faces(&[4]))
        .err()
        .expect("cancelled delete_faces must fail with Cancelled");
    assert_eq!(err.code, KernelErrorCode::Cancelled);

    // 2. Concurrent lock-contention + cooperative cancellation:
    //    Worker thread queues on the fair lock for `delete_faces([4])`, gets cancelled cooperatively,
    //    releases/exits cleanly with Cancelled, and a subsequent thread immediately acquires the
    //    OCCT lock and succeeds with zero deadlock!
    let barrier = Arc::new(Barrier::new(2));
    let s_worker = base_solid.deep_copy().expect("copy for worker");
    let b_worker = Arc::clone(&barrier);
    let cancel_b = KernelCancelFlag::new();
    let cancel_b_trigger = cancel_b.clone();

    let handle_b = thread::spawn(move || {
        b_worker.wait();
        with_occt_cancellation(&cancel_b, || s_worker.delete_faces(&[4]))
    });

    cancel_b_trigger.cancel();
    barrier.wait();
    let res_b = handle_b.join().expect("thread B join");
    assert_eq!(
        res_b.err().expect("thread B must return Cancelled").code,
        KernelErrorCode::Cancelled
    );

    // Immediately verify OCCT lock is completely free and usable from another thread
    let s_verify = base_solid.deep_copy().expect("copy for verify");
    let verify_ok = thread::spawn(move || {
        let post = s_verify
            .delete_faces(&[4])
            .expect("uncancelled delete_faces after cancellation must succeed");
        post.mass_properties().num_faces
    })
    .join()
    .expect("verify thread join");
    assert_eq!(verify_ok, 24);

    // 3. Core `rebuild_incremental_cancellable`: cancelled DeleteFace commits ZERO result & preserves cache!
    let mut doc = base_doc.clone();
    let del_fid = doc.add_delete_face("CancelableDelete4", vec![4], Some(&base_out.mesh));
    doc.auto_bind_tnp_for_feature(del_fid, &base_out.tnp_registry);

    let tok = CancellationToken::new();
    tok.cancel();
    let cancelled_out = doc.rebuild_incremental_cancellable(&mut cache, 0.2, Some(&tok));
    assert!(
        cancelled_out.cancelled,
        "rebuild_incremental_cancellable must report cancelled=true"
    );
    assert!(
        cancelled_out.solid.is_none(),
        "cancelled rebuild must commit ZERO solid"
    );

    // Subsequent uncancelled rebuild using the SAME cache must succeed cleanly (cache uncorrupted!)
    let live_out = doc.rebuild_incremental(&mut cache, 0.2);
    assert!(!live_out.cancelled);
    assert!(!live_out.has_errors(), "{:?}", live_out.diagnostics);
    assert_eq!(live_out.mass_props.num_faces, 24);
}

// =============================================================================
// PACKAGE A2: EXACT CONICAL / TAPERED move_face & FAIL-CLOSED REJECTION
// =============================================================================

#[test]
fn package_a2_conical_move_face_exact_frustum_plus3_and_minus3_zero_stepped_cylinder() {
    let cone = BrepSolid::loft_circles(PlaneFrame::top(), &[0.0, 30.0], &[20.0, 10.0], true)
        .expect("loft truncated cone");
    let cmesh = cone.tessellate(0.2, 0.25);
    let cmp = cone.mass_properties();
    assert!(
        (cmp.volume_mm3 - 21_991.148_575_129).abs() < 1e-3,
        "baseline cone volume mismatch: {}",
        cmp.volume_mm3
    );

    let top_cap = cmesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top cap")
        .id;
    let bot_cap = cmesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.9)
        .expect("bottom cap")
        .id;

    // 1. Outward +3 mm: exact frustum R=20 @ y=0 to R=9 @ y=33, Vol = 22842.520184251 mm^3
    let plus3 = cone.move_face(top_cap, 3.0).expect("cone move_face +3 mm");
    let p3_audit = plus3.validate_geometry_report();
    assert!(p3_audit.is_valid, "+3 cone invalid: {:?}", p3_audit.issues);
    assert_eq!(p3_audit.solid_count, 1);
    assert_eq!(p3_audit.open_shell_count, 0);
    assert!(
        (p3_audit.volume_mm3 - 22_842.520_184_251).abs() < 1e-3,
        "+3 mm exact cone volume mismatch: actual={:.9}, expected=22842.520184251",
        p3_audit.volume_mm3
    );
    let p3_mesh = plus3.tessellate(0.2, 0.25);
    assert_eq!(
        p3_mesh.faces.len(),
        3,
        "+3 mm cone must unify seamlessly into 3 faces (0 extra seam/step faces)"
    );
    assert!(
        p3_mesh
            .faces
            .iter()
            .all(|f| f.surface_type != SurfaceKind::Cylinder),
        "+3 mm cone must have ZERO cylindrical step faces"
    );
    let p3_top = p3_mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("+3 top cap");
    assert!((p3_top.centroid_world_f64()[1] - 33.0).abs() < 1e-4);
    assert!(
        (p3_top.area_mm2 - std::f64::consts::PI * 81.0).abs() < 1e-2,
        "+3 top cap area must match R=9.0 (254.469), got {}",
        p3_top.area_mm2
    );
    let p3_bot = p3_mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.9)
        .expect("+3 bottom cap");
    assert!((p3_bot.centroid_world_f64()[1]).abs() < 1e-4);
    assert!(
        (p3_bot.area_mm2 - std::f64::consts::PI * 400.0).abs() < 1e-2,
        "+3 opposite bottom cap R=20 must be preserved, got {}",
        p3_bot.area_mm2
    );
    let p3_pts = plus3.classify_points_in_solid(&[
        [9.6, 32.0, 0.0], // OUTSIDE (R(32) = 9.3333 < 9.6)
        [9.0, 32.0, 0.0], // INSIDE  (R(32) = 9.3333 > 9.0)
        [0.0, 32.9, 0.0], // INSIDE
        [0.0, 33.1, 0.0], // OUTSIDE
    ]);
    assert!(!p3_pts[0], "[9.6, 32.0, 0.0] must be OUTSIDE +3 cone");
    assert!(p3_pts[1], "[9.0, 32.0, 0.0] must be INSIDE +3 cone");
    assert!(p3_pts[2], "[0.0, 32.9, 0.0] must be INSIDE +3 cone");
    assert!(!p3_pts[3], "[0.0, 33.1, 0.0] must be OUTSIDE +3 cone");

    // 2. Inward -3 mm: exact frustum R=20 @ y=0 to R=11 @ y=27, Vol = 20951.281406790 mm^3
    let minus3 = cone.move_face(top_cap, -3.0).expect("cone move_face -3 mm");
    let m3_audit = minus3.validate_geometry_report();
    assert!(m3_audit.is_valid, "-3 cone invalid: {:?}", m3_audit.issues);
    assert_eq!(m3_audit.solid_count, 1);
    assert_eq!(m3_audit.open_shell_count, 0);
    assert!(
        (m3_audit.volume_mm3 - 20_951.281_406_790).abs() < 1e-3,
        "-3 mm exact cone volume mismatch: actual={:.9}, expected=20951.281406790",
        m3_audit.volume_mm3
    );
    let m3_mesh = minus3.tessellate(0.2, 0.25);
    assert_eq!(m3_mesh.faces.len(), 3);
    assert!(m3_mesh
        .faces
        .iter()
        .all(|f| f.surface_type != SurfaceKind::Cylinder));
    let m3_top = m3_mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("-3 top cap");
    assert!((m3_top.centroid_world_f64()[1] - 27.0).abs() < 1e-4);
    assert!(
        (m3_top.area_mm2 - std::f64::consts::PI * 121.0).abs() < 1e-2,
        "-3 top cap area must match R=11.0 (380.133), got {}",
        m3_top.area_mm2
    );
    let m3_bot = m3_mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.9)
        .expect("-3 bottom cap");
    assert!((m3_bot.area_mm2 - std::f64::consts::PI * 400.0).abs() < 1e-2);
    let m3_pts = minus3.classify_points_in_solid(&[
        [10.5, 28.0, 0.0], // OUTSIDE (y=28 > 27)
        [10.5, 26.0, 0.0], // INSIDE  (R(26) = 11.3333 > 10.5)
        [11.5, 26.0, 0.0], // OUTSIDE (R(26) = 11.3333 < 11.5)
    ]);
    assert!(!m3_pts[0], "[10.5, 28.0, 0.0] must be OUTSIDE -3 cone");
    assert!(m3_pts[1], "[10.5, 26.0, 0.0] must be INSIDE -3 cone");
    assert!(!m3_pts[2], "[11.5, 26.0, 0.0] must be OUTSIDE -3 cone");

    // 3. Bottom cap symmetry (+3 mm along -Y -> y = -3, R_bot = 21.0, top cap R=10 @ y=30 preserved)
    let bot_plus3 = cone.move_face(bot_cap, 3.0).expect("cone bottom cap +3 mm");
    let expected_bot_p3 = (std::f64::consts::PI / 3.0) * 33.0 * (441.0 + 210.0 + 100.0);
    assert!(bot_plus3.validate_geometry_report().is_valid);
    assert!(
        (bot_plus3.mass_properties().volume_mm3 - expected_bot_p3).abs() < 1e-3,
        "bottom cap +3 volume mismatch: actual={}, expected={expected_bot_p3}",
        bot_plus3.mass_properties().volume_mm3
    );

    // 4. Hollow truncated cone with coaxial R=4 bore preserves the bore on both +3 and -3!
    let bore =
        BrepSolid::make_cylinder(4.0, 40.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0]).expect("bore");
    let hollow_cone = cone.cut(&bore).expect("hollow cone");
    let hmesh = hollow_cone.tessellate(0.2, 0.25);
    let h_top = hmesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("hollow top cap")
        .id;
    let h_p3 = hollow_cone.move_face(h_top, 3.0).expect("hollow cone +3");
    let exp_hp3 = 22_842.520_184_251 - std::f64::consts::PI * 16.0 * 33.0;
    assert!(h_p3.validate_geometry_report().is_valid);
    assert!(
        (h_p3.mass_properties().volume_mm3 - exp_hp3).abs() < 1e-2,
        "hollow cone +3 mismatch: actual={}, expected={exp_hp3}",
        h_p3.mass_properties().volume_mm3
    );
    let h_m3 = hollow_cone.move_face(h_top, -3.0).expect("hollow cone -3");
    let exp_hm3 = 20_951.281_406_790 - std::f64::consts::PI * 16.0 * 27.0;
    assert!(h_m3.validate_geometry_report().is_valid);
    assert!(
        (h_m3.mass_properties().volume_mm3 - exp_hm3).abs() < 1e-2,
        "hollow cone -3 mismatch: actual={}, expected={exp_hm3}",
        h_m3.mass_properties().volume_mm3
    );
}

#[test]
fn package_a2_move_face_fail_closed_on_apex_crossing_and_unsupported_freeform_or_torus() {
    // 1. Apex-crossing outward shift (+30 mm at apex y=60, +35 mm past apex) & over-pull (-30/-35 mm)
    let cone = BrepSolid::loft_circles(PlaneFrame::top(), &[0.0, 30.0], &[20.0, 10.0], true)
        .expect("loft cone");
    let top_cap = cone
        .tessellate(0.2, 0.25)
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top cap")
        .id;
    for bad_offset in [30.0, 35.0, -30.0, -35.0] {
        let err = cone
            .move_face(top_cap, bad_offset)
            .err()
            .unwrap_or_else(|| panic!("cone move_face({bad_offset}) must fail closed"));
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
    }

    // 2. Curved non-conical freeform BSpline loft (3 sections, smooth) MUST fail closed (never stepped!)
    let barrel = BrepSolid::loft_circles(
        PlaneFrame::top(),
        &[0.0, 15.0, 30.0],
        &[20.0, 18.0, 10.0],
        false,
    )
    .expect("curved barrel loft");
    let barrel_top = barrel
        .tessellate(0.2, 0.25)
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("barrel top cap")
        .id;
    for off in [3.0, -3.0] {
        let err = barrel
            .move_face(barrel_top, off)
            .err()
            .unwrap_or_else(|| panic!("curved BSpline loft move_face({off}) must fail closed"));
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
    }

    // 3. Torus-adjacent cap (filleted cylinder top rim) MUST fail closed (never stepped!)
    let cyl =
        BrepSolid::make_cylinder(20.0, 30.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("cylinder");
    let cmesh = cyl.tessellate(0.2, 0.25);
    let top_rim_edge = cmesh
        .edges
        .iter()
        .find(|e| (e.midpoint[1] - 30.0).abs() < 0.1)
        .expect("top circular rim edge")
        .id;
    let filleted = cyl.fillet(&[top_rim_edge], 2.0).expect("fillet top rim");
    let fmesh = filleted.tessellate(0.2, 0.25);
    assert!(
        fmesh
            .faces
            .iter()
            .any(|f| f.surface_type == SurfaceKind::Torus),
        "filleted cylinder rim must contain a Torus face"
    );
    let f_top = fmesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("filleted top cap")
        .id;
    for off in [3.0, -3.0] {
        let err = filleted
            .move_face(f_top, off)
            .err()
            .unwrap_or_else(|| panic!("torus-adjacent move_face({off}) must fail closed"));
        assert_eq!(err.code, KernelErrorCode::InvalidInput);
    }
}

#[test]
fn package_a2_positive_controls_planar_cylindrical_preview_commit_and_undo_parity() {
    // 1. Planar box push/pull positive control
    let bx = BrepSolid::make_box([40.0, 20.0, 30.0], [0.0, 0.0, 0.0]).expect("box");
    let top_id = bx
        .tessellate(0.2, 0.25)
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("box top")
        .id;
    let bx_p5 = bx.move_face(top_id, 5.0).expect("box +5");
    assert_eq!(bx_p5.mass_properties().num_faces, 6);
    assert!((bx_p5.mass_properties().volume_mm3 - 30_000.0).abs() < 1e-2);
    let bx_m5 = bx.move_face(top_id, -5.0).expect("box -5");
    assert_eq!(bx_m5.mass_properties().num_faces, 6);
    assert!((bx_m5.mass_properties().volume_mm3 - 18_000.0).abs() < 1e-2);

    // 2. Cylindrical boss & bore positive control
    let outer =
        BrepSolid::make_cylinder(25.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("outer");
    let inner =
        BrepSolid::make_cylinder(10.0, 40.0, [0.0, -10.0, 0.0], [0.0, 1.0, 0.0]).expect("inner");
    let ring = outer.cut(&inner).expect("ring");
    let rmesh = ring.tessellate(0.2, 0.25);
    let ext_id = rmesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal)
        .expect("ext cyl")
        .id;
    let int_id = rmesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal)
        .expect("int bore")
        .id;
    let ring_ext = ring.move_face(ext_id, 3.0).expect("ext +3");
    let exp_ext = std::f64::consts::PI * (28.0_f64.powi(2) - 10.0_f64.powi(2)) * 20.0;
    assert!((ring_ext.mass_properties().volume_mm3 - exp_ext).abs() < 1.0);
    let ring_int = ring.move_face(int_id, -2.0).expect("bore enlarge -2");
    let exp_int = std::f64::consts::PI * (25.0_f64.powi(2) - 12.0_f64.powi(2)) * 20.0;
    assert!((ring_int.mass_properties().volume_mm3 - exp_int).abs() < 1.0);

    // 2b. Sloped/drafted prism positive control (5 deg drafted box -> tapered move_face +2 / -2 mm)
    let drafted = bx.draft(PlaneFrame::top(), 5.0).expect("5 deg drafted box");
    let d_top = drafted
        .tessellate(0.2, 0.25)
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("drafted top")
        .id;
    let d_plus2 = drafted.move_face(d_top, 2.0).expect("drafted +2 mm");
    assert!(d_plus2.validate_geometry_report().is_valid);
    assert_eq!(
        d_plus2.mass_properties().num_faces,
        6,
        "drafted box +2 mm must stay 6 faces (tapered, zero prismatic step)"
    );
    assert!(d_plus2.mass_properties().volume_mm3 > drafted.mass_properties().volume_mm3 + 1000.0);
    let d_minus2 = drafted.move_face(d_top, -2.0).expect("drafted -2 mm");
    assert!(d_minus2.validate_geometry_report().is_valid);
    assert_eq!(d_minus2.mass_properties().num_faces, 6);
    assert!(d_minus2.mass_properties().volume_mm3 < drafted.mass_properties().volume_mm3 - 1000.0);

    // 3. Preview == Commit equality & Undo/Rollback parity on parametric truncated cone PartDocument!
    let mut doc = build_parametric_cone_doc();
    let base_out = doc.rebuild(0.2);
    assert!(!base_out.has_errors(), "{:?}", base_out.diagnostics);
    let base_solid = base_out.solid.as_ref().expect("cone doc solid");
    let base_brep = base_solid.brep_ascii().expect("base cone brep");
    assert!((base_out.mass_props.volume_mm3 - 21_991.148_575_129).abs() < 1e-3);

    let top_cap_id = base_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("cone doc top cap")
        .id;

    // Preview directly via kernel `move_face`
    let preview_solid = base_solid
        .move_face(top_cap_id, 3.0)
        .expect("preview move_face +3");
    let preview_brep = preview_solid.brep_ascii().expect("preview brep");
    let preview_vol = preview_solid.mass_properties().volume_mm3;

    // Commit into PartDocument with UndoHistory + TNP binding
    let mut history = UndoHistory::default();
    history.push(doc.clone());
    let prev_feature_len = doc.features.len();
    let mf_id = doc.add_move_face("KegelDeckel_Plus3", top_cap_id, 3.0, Some(&base_out.mesh));
    doc.auto_bind_tnp_for_feature(mf_id, &base_out.tnp_registry);

    let commit_out = doc.rebuild(0.2);
    assert!(!commit_out.has_errors(), "{:?}", commit_out.diagnostics);
    let commit_solid = commit_out.solid.as_ref().expect("commit solid");
    let commit_brep = commit_solid.brep_ascii().expect("commit brep");
    let commit_vol = commit_solid.mass_properties().volume_mm3;

    // Preview == Commit equality!
    assert!(
        (preview_vol - commit_vol).abs() < 1e-9,
        "Preview ({preview_vol:.9}) must equal Commit ({commit_vol:.9})"
    );
    assert_eq!(
        preview_brep, commit_brep,
        "Preview and Commit B-Rep ASCII must be byte-identical"
    );

    // Feature-tree rollback restores exact pre-edit solid
    doc.rollback_count = Some(prev_feature_len);
    let rolled_out = doc.rebuild(0.2);
    assert!(!rolled_out.has_errors());
    assert_eq!(
        rolled_out
            .solid
            .as_ref()
            .expect("rolled solid")
            .brep_ascii()
            .expect("rolled brep"),
        base_brep
    );
    doc.rollback_count = None;

    // Undo / Redo parity via UndoHistory
    let undone_doc = history.undo(doc).expect("undo MoveFace");
    let undone_out = undone_doc.rebuild(0.2);
    assert!(!undone_out.has_errors());
    assert_eq!(
        undone_out
            .solid
            .as_ref()
            .expect("undone solid")
            .brep_ascii()
            .expect("undone brep"),
        base_brep
    );

    let redone_doc = history.redo(undone_doc).expect("redo MoveFace");
    let redone_out = redone_doc.rebuild(0.2);
    assert!(!redone_out.has_errors());
    assert_eq!(
        redone_out
            .solid
            .as_ref()
            .expect("redone solid")
            .brep_ascii()
            .expect("redone brep"),
        commit_brep
    );
}
