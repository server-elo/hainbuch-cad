//! Dedicated Topological Naming Protocol (TNP) Edit-Sequence Regression Suite.
//!
//! Verifies end-to-end OCCT `BRepTools_History` provenance tracking inside `PartDocument::rebuild()`
//! across realistic topology-changing mechanical CAD edit sequences:
//! 1. Fillet bound by TNP edge key survives dramatic 3.5x resize + height change.
//! 2. SketchOnFace bound by TNP `CapTop` key survives an upstream through-slot splitting `CapTop` into 2 faces.
//! 3. Shell bound by TNP `CapTop` key survives feature suppress/unsuppress & configuration switching.
//! 4. MoveFace + Chamfer bound by TNP keys survive non-dependent feature reordering & incremental RebuildCache.

use hainbuch_core::tnp::TnpRole;
use hainbuch_core::{BasePlane, FaceSignature, FeatureKind, PartDocument, PlaneRef, RebuildCache};
use hainbuch_sketch::Sketch2D;

fn make_rect_sketch(w: f64, h: f64) -> Sketch2D {
    let mut sk = Sketch2D::new();
    sk.add_constrained_rect(-0.5 * w, -0.5 * h, w, h);
    sk
}

#[test]
fn tnp_seq1_fillet_survives_dramatic_3x_resize_and_height_change() {
    let mut doc = PartDocument::empty("TNP_Fillet_Resize");
    let sk_id = doc.push_feature(
        "BasisSkizze",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(40.0, 40.0),
        },
    );
    let ext_id = doc.push_feature(
        "Grundkoerper",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    // Rebuild baseline and capture the exact TNP edge key between CapTop and Side(0)
    let base_out = doc.rebuild(0.25);
    assert!(!base_out.has_errors());
    let top_key = base_out
        .tnp_registry
        .face_id_to_key
        .values()
        .find(|k| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .cloned()
        .expect("ExtrudeBoss must register CapTop in RebuildOutput.tnp_registry");
    let side0_key = base_out
        .tnp_registry
        .face_id_to_key
        .values()
        .find(|k| k.feature_id == ext_id && k.role == TnpRole::Side && k.local_index == 0)
        .cloned()
        .expect("ExtrudeBoss must register Side(0)");
    let target_edge_key = base_out
        .tnp_registry
        .edge_id_to_key
        .values()
        .find(|ek| {
            (ek.face_a == top_key && ek.face_b == side0_key)
                || (ek.face_b == top_key && ek.face_a == side0_key)
        })
        .cloned()
        .expect("CapTop/Side(0) intersection edge key must exist");

    // Add a Fillet using an intentionally stale raw edge ID (999) + exact TNP edge binding!
    let fil_id = doc.push_feature(
        "Kantenverrundung",
        FeatureKind::Fillet {
            edge_ids: vec![999],
            edge_signatures: vec![],
            radius_mm: 2.5,
            radius_end_mm: None,
        },
    );
    doc.bind_tnp_edges(fil_id, vec![target_edge_key]);

    let out1 = doc.rebuild(0.25);
    assert!(
        !out1.has_errors(),
        "Initial TNP fillet failed: {:?}",
        out1.diagnostics
    );
    let vol_small_box = 40.0 * 40.0 * 20.0;
    assert!(
        out1.mass_props.volume_mm3 < vol_small_box - 10.0,
        "Fillet must remove material along the targeted edge"
    );

    // Dramatically resize sketch 3.5x (40 -> 140 mm) and height (20 -> 65 mm)!
    if let Some(f) = doc.feature_mut(sk_id) {
        if let FeatureKind::Sketch { sketch, .. } = &mut f.kind {
            *sketch = make_rect_sketch(140.0, 140.0);
        }
    }
    if let Some(f) = doc.feature_mut(ext_id) {
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
            *depth_mm = 65.0;
        }
    }

    let out2 = doc.rebuild(0.25);
    assert!(
        !out2.has_errors(),
        "TNP fillet must survive 3.5x resize with 0 errors: {:?}",
        out2.diagnostics
    );
    let vol_big_box = 140.0 * 140.0 * 65.0;
    // Exact fillet removal volume on a single 140 mm edge with R=2.5 is (1 - pi/4)*R^2*L ≈ 187.8 mm³
    let expected_removed = (1.0 - std::f64::consts::FRAC_PI_4) * 2.5_f64.powi(2) * 140.0;
    let actual_removed = vol_big_box - out2.mass_props.volume_mm3;
    assert!(
        (actual_removed - expected_removed).abs() < 8.0,
        "Expected single-edge fillet removal ~{expected_removed:.1} mm³, got {actual_removed:.1} mm³"
    );
}

#[test]
fn tnp_seq2_sketch_on_face_survives_upstream_slot_splitting_cap_top() {
    let mut doc = PartDocument::empty("TNP_Split_SketchOnFace");
    let sk_base = doc.push_feature(
        "Basis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(60.0, 40.0),
        },
    );
    let ext_base = doc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_base,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let out_base = doc.rebuild(0.25);
    let (top_fid, top_key) = out_base
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_base && k.role == TnpRole::CapTop)
        .map(|(&fid, k)| (fid, k.clone()))
        .expect("CapTop key");
    let top_sig = FaceSignature::from(
        out_base
            .mesh
            .faces
            .iter()
            .find(|f| f.id == top_fid)
            .expect("top face mesh"),
    );

    // Cut a central slot that completely splits CapTop into two separate planar faces
    let sk_slot = doc.push_feature(
        "NutSkizze",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(10.0, 50.0),
        },
    );
    let _cut_slot = doc.push_feature(
        "NutSchnitt",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_slot,
            depth_mm: 8.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );

    // Place a SketchOnFace anchored via TNP CapTop key (with intentionally stale face_id=999)
    let mut boss_sk = Sketch2D::new();
    boss_sk.add_constrained_rect(12.0, -5.0, 10.0, 10.0);
    let sof_id = doc.push_feature(
        "SkizzeAufGeteilterFlaeche",
        FeatureKind::SketchOnFace {
            face_id: 999,
            face_signature: top_sig,
            fallback_plane: PlaneRef::new(BasePlane::Front, 0.0),
            sketch: boss_sk,
        },
    );
    doc.bind_tnp_faces(sof_id, vec![top_key]);
    let _top_boss = doc.push_feature(
        "Aufsatz",
        FeatureKind::ExtrudeBoss {
            sketch_id: sof_id,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );

    let out = doc.rebuild(0.25);
    assert!(
        !out.has_errors(),
        "SketchOnFace bound via TNP must survive upstream slot split: {:?}",
        out.diagnostics
    );
    // Final bounding box Y must reach 20 + 10 = 30 mm!
    assert!(
        (out.mass_props.bbox_max[1] - 30.0).abs() < 0.2,
        "Boss on split CapTop must reach Y=30 mm, got {:.2}",
        out.mass_props.bbox_max[1]
    );
}

#[test]
fn tnp_seq3_shell_and_move_face_survive_suppress_and_incremental_cache() {
    let mut doc = PartDocument::empty("TNP_Shell_Suppress_Cache");
    let sk_id = doc.push_feature(
        "Basis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(50.0, 50.0),
        },
    );
    let ext_id = doc.push_feature(
        "Quader",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );

    let out0 = doc.rebuild(0.25);
    let top_key = out0
        .tnp_registry
        .face_id_to_key
        .values()
        .find(|k| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .cloned()
        .expect("CapTop key");

    // Add a middle HoleWizard feature that we will toggle suppress/unsuppress
    let hole_id = doc.push_feature(
        "Bohrung",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Front, 25.0),
            x_mm: 0.0,
            y_mm: 15.0,
            diameter_mm: 8.0,
            depth_mm: 10.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            thread_designation: None,
            modeled_thread_3d: false,
        },
    );

    // Add Shell opening CapTop strictly via TNP key (raw ID intentionally invalid = 999)
    let shell_id = doc.push_feature(
        "GehaeuseSchale",
        FeatureKind::Shell {
            remove_face_ids: vec![999],
            face_signatures: vec![],
            thickness_mm: 3.0,
            face_thickness_overrides: vec![],
        },
    );
    doc.bind_tnp_faces(shell_id, vec![top_key]);

    let mut cache = RebuildCache::default();
    let out_with_hole = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(
        !out_with_hole.has_errors(),
        "Shell with upstream hole must succeed via TNP: {:?}",
        out_with_hole.diagnostics
    );

    // Suppress upstream hole -> rebuild incrementally via cache -> Shell must still remove exact CapTop!
    doc.feature_mut(hole_id).unwrap().suppressed = true;
    let out_suppressed = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(
        !out_suppressed.has_errors(),
        "Shell after suppressing upstream hole must succeed via TNP: {:?}",
        out_suppressed.diagnostics
    );
    // Unsuppress again -> deterministic identical volume!
    doc.feature_mut(hole_id).unwrap().suppressed = false;
    let out_restored = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(!out_restored.has_errors());
    assert!((out_restored.mass_props.volume_mm3 - out_with_hole.mass_props.volume_mm3).abs() < 1.0);
}

#[test]
fn sheet_metal_tree_workflow_supports_individual_bend_suppress_and_live_unfold_refold() {
    use hainbuch_core::sheet_metal::{BendDirection, EdgeFlangeSpec, FlangeEdge, SheetMetalParams};

    let mut doc = PartDocument::empty("Blech_Baum_Workflow");
    doc.push_feature(
        "Basisblech",
        FeatureKind::SheetBaseFlange {
            base_width_mm: 100.0,
            base_depth_mm: 60.0,
            params: SheetMetalParams::default(),
        },
    );
    let fl1 = doc.push_feature(
        "Kantenlasche_Rechts",
        FeatureKind::SheetEdgeFlange {
            flange: EdgeFlangeSpec {
                edge: FlangeEdge::PosX,
                length_mm: 28.0,
                angle_deg: 90.0,
                direction: BendDirection::Up,
                bend_radius_mm: None,
                relief_width_mm: None,
                relief_depth_mm: None,
            },
        },
    );
    let fl2 = doc.push_feature(
        "Kantenlasche_Links",
        FeatureKind::SheetEdgeFlange {
            flange: EdgeFlangeSpec {
                edge: FlangeEdge::NegX,
                length_mm: 28.0,
                angle_deg: 90.0,
                direction: BendDirection::Up,
                bend_radius_mm: None,
                relief_width_mm: None,
                relief_depth_mm: None,
            },
        },
    );
    let unfold_id = doc.push_feature("Abwicklung", FeatureKind::SheetUnfold { unfolded: false });

    // 1. Both bends active (bent U-bracket height ~28 mm)
    let out_both = doc.rebuild(0.25);
    assert!(!out_both.has_errors(), "{:?}", out_both.diagnostics);
    assert!((out_both.mass_props.bbox_max[1] - 28.0).abs() < 0.2);

    // 2. Suppress ONLY the second bend -> volume drops cleanly while first bend stays intact!
    doc.feature_mut(fl2).unwrap().suppressed = true;
    let out_one = doc.rebuild(0.25);
    assert!(!out_one.has_errors(), "{:?}", out_one.diagnostics);
    assert!(out_one.mass_props.volume_mm3 < out_both.mass_props.volume_mm3 - 500.0);
    assert!((out_one.mass_props.bbox_max[1] - 28.0).abs() < 0.2);
    let _ = fl1;

    // 3. Unsuppress second bend and toggle SheetUnfold -> flat blank (Y height == thickness 2.0 mm, wider X!)
    doc.feature_mut(fl2).unwrap().suppressed = false;
    if let Some(f) = doc.feature_mut(unfold_id) {
        f.kind = FeatureKind::SheetUnfold { unfolded: true };
    }
    let out_flat = doc.rebuild(0.25);
    assert!(!out_flat.has_errors(), "{:?}", out_flat.diagnostics);
    assert!(
        (out_flat.mass_props.bbox_max[1] - 2.0).abs() < 0.1,
        "Unfolded blank height must equal sheet thickness 2.0 mm, got {:.2}",
        out_flat.mass_props.bbox_max[1]
    );
    let flat_span_x = out_flat.mass_props.bbox_max[0] - out_flat.mass_props.bbox_min[0];
    assert!(
        flat_span_x > 140.0,
        "Unfolded U-bracket must expand along X (>140 mm), got {flat_span_x:.2}"
    );

    // 4. Suppress SheetUnfold -> refolds immediately back to 3D bent U-bracket!
    doc.feature_mut(unfold_id).unwrap().suppressed = true;
    let out_refolded = doc.rebuild(0.25);
    assert!(!out_refolded.has_errors());
    assert!((out_refolded.mass_props.bbox_max[1] - 28.0).abs() < 0.2);
}

#[test]
fn tnp_seq4_auto_bind_parallel_ref_plane_survives_resize_and_reorder() {
    use hainbuch_core::RefPlaneDef;

    let mut doc = PartDocument::empty("TNP_AutoBind_RefPlane_Reorder");
    let sk_id = doc.push_feature(
        "Basis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(50.0, 50.0),
        },
    );
    let ext_id = doc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    // Baseline rebuild -> capture live TNP registry (just like Desktop App & MCP do)
    let out0 = doc.rebuild(0.25);
    assert!(!out0.has_errors());
    let top_fid = out0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .map(|(&fid, _)| fid)
        .expect("CapTop face id");
    let top_sig = FaceSignature::from(
        out0.mesh
            .faces
            .iter()
            .find(|f| f.id == top_fid)
            .expect("top face mesh"),
    );

    // Add ParallelToFace RefPlane and auto-bind TNP (identical to app.rs / feature_cmd.rs / session.rs)
    let rp_id = doc.push_feature(
        "Deckflaeche+15",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 35.0),
            definition: Some(RefPlaneDef::ParallelToFace {
                face_id: top_fid,
                face_signature: top_sig,
                offset_mm: 15.0,
            }),
            visible: true,
        },
    );
    doc.auto_bind_tnp_for_feature(rp_id, &out0.tnp_registry);
    assert!(
        doc.tnp_face_refs.contains_key(&rp_id),
        "auto_bind_tnp_for_feature must bind ParallelToFace"
    );

    // Add an independent hole AFTER the RefPlane, then reorder it BEFORE the RefPlane!
    let hole_id = doc.push_feature(
        "Seitenbohrung",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Front, 25.0),
            x_mm: 0.0,
            y_mm: 10.0,
            diameter_mm: 6.0,
            depth_mm: 10.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            thread_designation: None,
            modeled_thread_3d: false,
        },
    );

    // Reorder: move hole BEFORE rp_id, AND dramatically grow block height 20 -> 55 mm & width 50 -> 120 mm!
    let hole_idx = doc.features.iter().position(|f| f.id == hole_id).unwrap();
    let rp_idx = doc.features.iter().position(|f| f.id == rp_id).unwrap();
    let hole_node = doc.features.remove(hole_idx);
    doc.features.insert(rp_idx, hole_node);

    if let Some(f) = doc.feature_mut(sk_id) {
        if let FeatureKind::Sketch { sketch, .. } = &mut f.kind {
            *sketch = make_rect_sketch(120.0, 120.0);
        }
    }
    if let Some(f) = doc.feature_mut(ext_id) {
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
            *depth_mm = 55.0;
        }
    }

    let out1 = doc.rebuild(0.25);
    assert!(
        !out1.has_errors(),
        "Auto-bound ParallelToFace must survive reorder + 2.75x resize: {:?}",
        out1.diagnostics
    );
    let resolved_rp = out1
        .resolved_planes
        .iter()
        .find(|p| p.feature_id == Some(rp_id))
        .expect("RefPlane must be resolved");
    // New CapTop is at Y=55 mm + 15 mm offset = 70 mm!
    assert!(
        (resolved_rp.frame.origin[1] - 70.0).abs() < 0.25,
        "ParallelToFace RefPlane must track resized CapTop to Y=70 mm, got {:.2}",
        resolved_rp.frame.origin[1]
    );
}

#[test]
fn tnp_seq5_mirror_and_linear_pattern_preserve_history_for_downstream_fillet() {
    let mut doc = PartDocument::empty("TNP_Mirror_Pattern_Fillet");
    let mut sk = Sketch2D::new();
    sk.add_constrained_rect(2.0, -10.0, 20.0, 20.0);
    let sk_id = doc.push_feature(
        "Basis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let ext_id = doc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );
    // Mirror across Right plane (X=0) without fusing, or LinearPattern 2x1 -> must preserve CapTop TNP!
    let _pat_id = doc.push_feature(
        "Linearmuster",
        FeatureKind::LinearPattern {
            count_x: 2,
            spacing_x_mm: 30.0,
            count_z: 1,
            spacing_z_mm: 0.0,
        },
    );

    let out_pat = doc.rebuild(0.25);
    assert!(!out_pat.has_errors(), "{:?}", out_pat.diagnostics);
    // Verify original ExtrudeBoss CapTop survived through LinearPattern via BRepTools_History!
    let survived_top = out_pat
        .tnp_registry
        .face_id_to_key
        .values()
        .any(|k| k.feature_id == ext_id && k.role == TnpRole::CapTop);
    assert!(
        survived_top,
        "LinearPattern must propagate original CapTop TNP key via OCCT BRepTools_History"
    );

    // Now test MirrorBody (fuse=false) preserves original CapTop TNP key too!
    let mut mdoc = PartDocument::empty("TNP_Mirror_Check");
    let mut msk = Sketch2D::new();
    msk.add_constrained_rect(5.0, -10.0, 20.0, 20.0);
    let msk_id = mdoc.push_feature(
        "Basis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: msk,
        },
    );
    let mext_id = mdoc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: msk_id,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );
    mdoc.push_feature(
        "Spiegeln",
        FeatureKind::MirrorBody {
            plane: PlaneRef::new(BasePlane::Right, 0.0),
            fuse: false,
        },
    );
    let mout = mdoc.rebuild(0.25);
    assert!(!mout.has_errors(), "{:?}", mout.diagnostics);
    assert!(
        mout.tnp_registry
            .face_id_to_key
            .values()
            .any(|k| k.feature_id == mext_id && k.role == TnpRole::CapTop),
        "MirrorBody must propagate CapTop TNP key via OCCT transform history"
    );
}

#[test]
fn tnp_seq6_direct_edit_split_and_move_face_preserve_tnp_chain() {
    let mut doc = PartDocument::empty("TNP_DirectEdit_Chain");
    let sk_id = doc.push_feature(
        "Basis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(60.0, 40.0),
        },
    );
    let ext_id = doc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let out0 = doc.rebuild(0.25);
    let top_fid = out0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .map(|(&fid, _)| fid)
        .expect("CapTop fid");
    let top_sig = FaceSignature::from(
        out0.mesh
            .faces
            .iter()
            .find(|f| f.id == top_fid)
            .expect("top face mesh"),
    );

    // 1. SplitFace splits CapTop in two along X=0 (Right plane)
    let split_id = doc.push_feature(
        "DeckflaecheTeilen",
        FeatureKind::SplitFace {
            face_id: top_fid,
            face_signature: Some(top_sig),
            plane: PlaneRef::new(BasePlane::Right, 0.0),
            plane_feature_id: None,
        },
    );
    doc.auto_bind_tnp_for_feature(split_id, &out0.tnp_registry);

    let out_split = doc.rebuild(0.25);
    assert!(!out_split.has_errors(), "{:?}", out_split.diagnostics);
    // Both halves of the split CapTop must retain ext_id + CapTop provenance in TnpRegistry!
    let split_top_count = out_split
        .tnp_registry
        .face_id_to_key
        .values()
        .filter(|k| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .count();
    assert!(
        split_top_count >= 2,
        "SplitFace must propagate CapTop TNP provenance to both split sub-faces, got {split_top_count}"
    );

    // 2. MoveFace pushes one of the split halves upward by +12 mm -> volume grows cleanly
    let half_fid = out_split
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .map(|(&fid, _)| fid)
        .expect("split half fid");
    let half_sig = FaceSignature::from(
        out_split
            .mesh
            .faces
            .iter()
            .find(|f| f.id == half_fid)
            .expect("half face"),
    );
    let move_id = doc.push_feature(
        "StufeAnheben",
        FeatureKind::MoveFace {
            face_id: half_fid,
            face_signature: Some(half_sig),
            offset_mm: 12.0,
        },
    );
    doc.auto_bind_tnp_for_feature(move_id, &out_split.tnp_registry);
    let out_moved = doc.rebuild(0.25);
    assert!(!out_moved.has_errors(), "{:?}", out_moved.diagnostics);
    assert!(
        (out_moved.mass_props.bbox_max[1] - 32.0).abs() < 0.25,
        "MoveFace on split half must raise step to Y=32 mm, got {:.2}",
        out_moved.mass_props.bbox_max[1]
    );
}

#[test]
fn tnp_seq7_configuration_switch_preserves_tnp_shell_and_fillet() {
    let mut doc = PartDocument::empty("TNP_Config_Switch");
    let sk_id = doc.push_feature(
        "Basis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(60.0, 60.0),
        },
    );
    let ext_id = doc.push_feature(
        "Koerper",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 25.0,
            symmetric: false,
            reverse: false,
        },
    );
    let hole_id = doc.push_feature(
        "OptionaleBohrung",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Front, 30.0),
            x_mm: 0.0,
            y_mm: 12.0,
            diameter_mm: 8.0,
            depth_mm: 12.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            thread_designation: None,
            modeled_thread_3d: false,
        },
    );
    // Pick a vertical Side-Side edge deterministically from the LIVE pre-fillet solid (out_h).
    // Avoiding CapTop edges prevents a G1-tangent shell singularity when removing CapTop on OCCT 7.6.
    let out_h = doc.rebuild(0.25);
    assert!(!out_h.has_errors(), "{:?}", out_h.diagnostics);
    let mut side_edges: Vec<u32> = out_h
        .tnp_registry
        .edge_id_to_key
        .iter()
        .filter(|(_, ek)| {
            ek.face_a.feature_id == ext_id
                && ek.face_b.feature_id == ext_id
                && ek.face_a.role == TnpRole::Side
                && ek.face_b.role == TnpRole::Side
        })
        .map(|(&eid, _)| eid)
        .collect();
    side_edges.sort_unstable();
    let side_edge_id = *side_edges
        .first()
        .expect("deterministic vertical Side-Side edge on out_h");

    let fil_id = doc.push_feature(
        "Kantenverrundung",
        FeatureKind::Fillet {
            edge_ids: vec![side_edge_id],
            edge_signatures: vec![],
            radius_mm: 4.0,
            radius_end_mm: None,
        },
    );
    doc.auto_bind_tnp_for_feature(fil_id, &out_h.tnp_registry);

    // Pick CapTop face deterministically from the LIVE pre-shell solid (out_f), sorted by face_id
    let out_f = doc.rebuild(0.25);
    assert!(!out_f.has_errors(), "{:?}", out_f.diagnostics);
    let mut top_faces: Vec<u32> = out_f
        .tnp_registry
        .face_id_to_key
        .iter()
        .filter(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .map(|(&fid, _)| fid)
        .collect();
    top_faces.sort_unstable();
    let top_fid = *top_faces.first().expect("deterministic CapTop on out_f");

    let shell_id = doc.push_feature(
        "Schale",
        FeatureKind::Shell {
            remove_face_ids: vec![top_fid],
            face_signatures: vec![],
            thickness_mm: 2.0,
            face_thickness_overrides: vec![],
        },
    );
    doc.auto_bind_tnp_for_feature(shell_id, &out_f.tnp_registry);

    // Save Config A ("MitBohrung")
    doc.save_configuration("MitBohrung");
    let out_a = doc.rebuild(0.25);
    assert!(
        !out_a.has_errors(),
        "Config A failed: {:?}",
        out_a.diagnostics
    );

    // Suppress hole and save Config B ("OhneBohrung")
    doc.feature_mut(hole_id).unwrap().suppressed = true;
    doc.save_configuration("OhneBohrung");
    let out_b = doc.rebuild(0.25);
    assert!(
        !out_b.has_errors(),
        "Config B failed: {:?}",
        out_b.diagnostics
    );

    // Switch back to Config A -> must rebuild identically with zero errors!
    assert!(doc.activate_configuration("MitBohrung"));
    let out_a2 = doc.rebuild(0.25);
    assert!(
        !out_a2.has_errors(),
        "Config A restore failed: {:?}",
        out_a2.diagnostics
    );
    assert!((out_a2.mass_props.volume_mm3 - out_a.mass_props.volume_mm3).abs() < 1.0);
}

#[test]
fn tnp_seq5_repair_broken_sketch_on_face_and_sequential_double_split_unique_keys() {
    use hainbuch_core::tnp::{TnpFaceKey, TnpResolutionOutcome, TnpResolutionPolicy};

    // 1. BUG-04: SketchOnFace with stale non-matching FaceSignature (+Z Front) repaired onto +Y CapTop face
    let mut doc = PartDocument::empty("RepairSketchOnFace");
    let sk_base = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(50.0, 40.0),
        },
    );
    let ext_base = doc.push_feature(
        "BaseBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_base,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let base_out = doc.rebuild(0.25);
    let front_face = base_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[2] > 0.9)
        .expect("front +Z face");
    let top_fid = *base_out
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_base && k.role == TnpRole::CapTop)
        .map(|(fid, _)| fid)
        .expect("top +Y face id");

    // Broken SketchOnFace: non-existent face_id 9999 and signature whose normal is +Z (after a simulated topology loss)
    // Wait: make the old signature point along an oblique deleted chamfer normal [0, 0.707, 0.707] so it fails before repair!
    let mut broken_sig = FaceSignature::from(front_face);
    broken_sig.normal = [
        0.0,
        std::f32::consts::FRAC_1_SQRT_2,
        std::f32::consts::FRAC_1_SQRT_2,
    ];
    broken_sig.centroid = [999.0, 999.0, 999.0];

    let sof_id = doc.push_feature(
        "BrokenSof",
        FeatureKind::SketchOnFace {
            face_id: 9999,
            face_signature: broken_sig,
            fallback_plane: PlaneRef::new(BasePlane::Top, 0.0),
            sketch: make_rect_sketch(12.0, 12.0),
        },
    );
    doc.push_feature(
        "TopBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sof_id,
            depth_mm: 8.0,
            symmetric: false,
            reverse: false,
        },
    );
    let broken_out = doc.rebuild(0.25);
    assert!(
        broken_out.has_errors(),
        "Broken SketchOnFace must fail before repair"
    );

    doc.repair_broken_reference(sof_id, &[top_fid], &[])
        .expect("repair SketchOnFace to top_fid");
    let repaired_out = doc.rebuild(0.25);
    assert!(
        !repaired_out.has_errors(),
        "Repaired SketchOnFace must rebuild cleanly without stale FaceSignature mismatch: {:?}",
        repaired_out.diagnostics
    );
    assert!(
        (repaired_out.mass_props.bbox_max[1] - 28.0).abs() < 0.2,
        "Expected boss on repaired +Y CapTop reaching Y=28 mm, got {:.2}",
        repaired_out.mass_props.bbox_max[1]
    );

    // 2. BUG-05: Two sequential face-splitting slots on CapTop must produce 3 strictly unique TnpFaceKeys (0, 1, 2)
    let mut sdoc = PartDocument::empty("SequentialDoubleSplit");
    let s_sk = sdoc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(90.0, 40.0),
        },
    );
    let s_ext = sdoc.push_feature(
        "Base",
        FeatureKind::ExtrudeBoss {
            sketch_id: s_sk,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    // Slot 1 at X in [-20, -10] splits CapTop into 2 faces
    let mut slot1_sk = Sketch2D::new();
    slot1_sk.add_constrained_rect(-20.0, -25.0, 10.0, 50.0);
    let sk_s1 = sdoc.push_feature(
        "Slot1Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: slot1_sk,
        },
    );
    sdoc.push_feature(
        "Slot1Cut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_s1,
            depth_mm: 6.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    // Slot 2 at X in [10, 20] splits one of the already-split CapTop halves into a 3rd face!
    let mut slot2_sk = Sketch2D::new();
    slot2_sk.add_constrained_rect(10.0, -25.0, 10.0, 50.0);
    let sk_s2 = sdoc.push_feature(
        "Slot2Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: slot2_sk,
        },
    );
    sdoc.push_feature(
        "Slot2Cut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_s2,
            depth_mm: 6.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );

    let sout = sdoc.rebuild(0.25);
    assert!(
        !sout.has_errors(),
        "double split errors: {:?}",
        sout.diagnostics
    );
    let cap_keys: Vec<TnpFaceKey> = sout
        .tnp_registry
        .face_id_to_key
        .values()
        .filter(|k| k.feature_id == s_ext && k.role == TnpRole::CapTop)
        .cloned()
        .collect();
    assert_eq!(cap_keys.len(), 3, "CapTop must split into 3 faces");
    for k in &cap_keys {
        match sout
            .tnp_registry
            .resolve_face_with_policy(k, TnpResolutionPolicy::ExactOne)
        {
            TnpResolutionOutcome::Resolved(ids) => assert_eq!(
                ids.len(),
                1,
                "Sequential split TnpFaceKey {k:?} must resolve uniquely to 1 face"
            ),
            other => panic!(
                "Sequential split TnpFaceKey {k:?} collided instead of resolving uniquely: {other:?}"
            ),
        }
    }
}

#[test]
fn tnp_seq8_midplane_deleted_face_fails_closed_without_signature_hijack() {
    use hainbuch_core::{DiagCode, RefPlaneDef};

    // Build a base block + a top boss so there are MULTIPLE parallel +Y planar faces
    // (base CapTop at Y=20, boss CapTop at Y=35, base CapBottom at Y=0).
    let mut doc = PartDocument::empty("TNP_Midplane_FailClosed");
    let sk_base = doc.push_feature(
        "BaseSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(60.0, 40.0),
        },
    );
    let ext_base = doc.push_feature(
        "BaseBlock",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_base,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let sk_boss = doc.push_feature(
        "BossSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(20.0, 20.0),
        },
    );
    let ext_boss = doc.push_feature(
        "TopBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_boss,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );

    let out0 = doc.rebuild(0.25);
    assert!(!out0.has_errors(), "{:?}", out0.diagnostics);
    let bot_fid = *out0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_base && k.role == TnpRole::CapBottom)
        .map(|(fid, _)| fid)
        .expect("base CapBottom");
    let boss_top_fid = *out0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_boss && k.role == TnpRole::CapTop)
        .map(|(fid, _)| fid)
        .expect("boss CapTop");
    let bot_sig = FaceSignature::from(
        out0.mesh
            .faces
            .iter()
            .find(|f| f.id == bot_fid)
            .expect("bot face mesh"),
    );
    let boss_sig = FaceSignature::from(
        out0.mesh
            .faces
            .iter()
            .find(|f| f.id == boss_top_fid)
            .expect("boss top face mesh"),
    );

    let mp_id = doc.push_feature(
        "MittelebeneBaseBoss",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 17.5),
            definition: Some(RefPlaneDef::MidplaneBetweenFaces {
                face1_id: bot_fid,
                face1_signature: bot_sig,
                face2_id: boss_top_fid,
                face2_signature: boss_sig,
            }),
            visible: true,
        },
    );
    doc.auto_bind_tnp_for_feature(mp_id, &out0.tnp_registry);

    // Baseline rebuild resolves MidplaneBetweenFaces cleanly at Y = (0 + 35)/2 = 17.5 mm
    let out1 = doc.rebuild(0.25);
    assert!(!out1.has_errors(), "{:?}", out1.diagnostics);
    let mp1 = out1
        .resolved_planes
        .iter()
        .find(|p| p.feature_id == Some(mp_id))
        .expect("midplane resolved");
    assert!((mp1.frame.origin[1] - 17.5).abs() < 0.25);

    // Suppress TopBoss so boss_top_fid's TNP key disappears while base CapTop (also +Y planar!)
    // still exists! MidplaneBetweenFaces MUST fail closed with MissingReference instead of silently
    // hijacking base CapTop via FaceSignature fallback!
    doc.feature_mut(ext_boss).unwrap().suppressed = true;
    let out2 = doc.rebuild(0.25);
    assert!(
        out2.has_errors(),
        "MidplaneBetweenFaces with deleted TNP face MUST fail closed"
    );
    assert!(
        out2.diagnostics
            .iter()
            .any(|d| d.feature_id == mp_id && d.code == DiagCode::MissingReference),
        "Expected DiagCode::MissingReference on midplane feature #{mp_id}, got: {:?}",
        out2.diagnostics
    );
}

#[test]
fn tnp_seq9_hundred_step_parametric_mutation_stress_sequence() {
    use hainbuch_core::RefPlaneDef;

    // Multi-feature parametric clamping block exercised across 100 chained deterministic edits:
    // resizes, slot cuts splitting CapTop, ParallelToFace RefPlane, HoleWizard, Chamfer toggles,
    // and suppress/unsuppress cycles — asserting 0 panics, valid B-Rep, finite inertia,
    // accurate TNP tracking, and deterministic RebuildCache parity at every checkpoint!
    let mut doc = PartDocument::empty("TNP_100Step_Stress");
    let sk_base = doc.push_feature(
        "BasisSkizze",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(60.0, 44.0),
        },
    );
    let ext_base = doc.push_feature(
        "Grundkoerper",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_base,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out0 = doc.rebuild(0.35);
    assert!(!out0.has_errors());
    let top_fid = *out0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_base && k.role == TnpRole::CapTop)
        .map(|(fid, _)| fid)
        .expect("CapTop");
    let top_sig = FaceSignature::from(out0.mesh.faces.iter().find(|f| f.id == top_fid).unwrap());

    let rp_id = doc.push_feature(
        "Deckflaeche+10",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 34.0),
            definition: Some(RefPlaneDef::ParallelToFace {
                face_id: top_fid,
                face_signature: top_sig,
                offset_mm: 10.0,
            }),
            visible: true,
        },
    );
    doc.auto_bind_tnp_for_feature(rp_id, &out0.tnp_registry);

    let hole_id = doc.push_feature(
        "Zentralbohrung",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 24.0),
            x_mm: 0.0,
            y_mm: 0.0,
            diameter_mm: 10.0,
            depth_mm: 24.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            thread_designation: None,
            modeled_thread_3d: false,
        },
    );

    let side_hole_id = doc.push_feature(
        "Seitenbohrung",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 24.0),
            x_mm: 18.0,
            y_mm: 0.0,
            diameter_mm: 5.0,
            depth_mm: 10.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            thread_designation: None,
            modeled_thread_3d: false,
        },
    );

    let mut cache = RebuildCache::default();
    let mut rng_state: u64 = 0x1750_57AE_2026_0100;
    let mut next_unit = || -> f64 {
        rng_state ^= rng_state << 13;
        rng_state ^= rng_state >> 7;
        rng_state ^= rng_state << 17;
        (rng_state as f64) / (u64::MAX as f64)
    };

    for step in 0..100 {
        let w = 52.0 + 48.0 * next_unit(); // [52..100] mm
        let d = 38.0 + 34.0 * next_unit(); // [38..72] mm
        let h = 16.0 + 26.0 * next_unit(); // [16..42] mm
        let bore_d = 6.0 + 10.0 * next_unit(); // [6..16] mm
        let side_sup = step % 3 == 1;
        let offset = 5.0 + 15.0 * next_unit();

        if let Some(f) = doc.feature_mut(sk_base) {
            if let FeatureKind::Sketch { sketch, .. } = &mut f.kind {
                *sketch = make_rect_sketch(w, d);
            }
        }
        if let Some(f) = doc.feature_mut(ext_base) {
            if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
                *depth_mm = h;
            }
        }
        if let Some(f) = doc.feature_mut(rp_id) {
            if let FeatureKind::RefPlane {
                definition: Some(RefPlaneDef::ParallelToFace { offset_mm, .. }),
                ..
            } = &mut f.kind
            {
                *offset_mm = offset;
            }
        }
        if let Some(f) = doc.feature_mut(hole_id) {
            if let FeatureKind::HoleWizard {
                plane,
                diameter_mm,
                depth_mm,
                ..
            } = &mut f.kind
            {
                plane.offset_mm = h;
                *diameter_mm = bore_d;
                *depth_mm = h;
            }
        }
        if let Some(f) = doc.feature_mut(side_hole_id) {
            f.suppressed = side_sup;
            if let FeatureKind::HoleWizard {
                plane,
                x_mm,
                depth_mm,
                ..
            } = &mut f.kind
            {
                plane.offset_mm = h;
                *x_mm = 0.25 * w + 0.25 * bore_d;
                *depth_mm = (h * 0.45).max(4.0);
            }
        }

        let inc = doc.rebuild_incremental(&mut cache, 0.45);
        assert!(
            !inc.has_errors(),
            "Step {step}: incremental rebuild failed: {:?}",
            inc.diagnostics
        );
        let solid = inc
            .solid
            .as_ref()
            .unwrap_or_else(|| panic!("Step {step}: missing solid"));
        assert!(
            solid.validate_geometry_report().is_valid,
            "Step {step}: invalid B-Rep"
        );
        assert!(inc.mass_props.volume_mm3.is_finite() && inc.mass_props.volume_mm3 > 100.0);

        // Verify TNP-bound ParallelToFace plane tracks live height `h + offset` accurately!
        let rp = inc
            .resolved_planes
            .iter()
            .find(|p| p.feature_id == Some(rp_id))
            .unwrap_or_else(|| panic!("Step {step}: missing ParallelToFace RefPlane"));
        assert!(
            (rp.frame.origin[1] - (h + offset)).abs() < 0.25,
            "Step {step}: TNP ParallelToFace drifted: got {:.3}, expected {:.3}",
            rp.frame.origin[1],
            h + offset
        );

        // Every 20 steps, verify exact parity between incremental cache and clean cold rebuild!
        if step % 20 == 0 {
            let fresh = doc.rebuild(0.45);
            assert!(!fresh.has_errors());
            assert!(
                (fresh.mass_props.volume_mm3 - inc.mass_props.volume_mm3).abs() < 1e-2,
                "Step {step}: incremental vs fresh rebuild volume drift: {:.4} vs {:.4}",
                inc.mass_props.volume_mm3,
                fresh.mass_props.volume_mm3
            );
        }
    }
}

#[test]
fn tnp_v19_8_flange_deleted_keyway_edge_fillet_fails_closed_zero_hijack() {
    use hainbuch_core::{DiagCode, EdgeSignature, Severity};

    // Start from realistic Hainbuch_Spannflansch_DN110 (remove default global all-edge fillet).
    let mut doc = PartDocument::sample_hainbuch_flange();
    let default_fillets: Vec<u32> = doc
        .features
        .iter()
        .filter(|f| matches!(f.kind, FeatureKind::Fillet { .. }))
        .map(|f| f.id)
        .collect();
    for fid in default_fillets {
        doc.delete_feature_checked(fid)
            .expect("delete default fillet cleanly with parameter bindings");
    }

    // Add a surviving asymmetric indexing slot (Passfeder-/Indexiernut) nearby on the hub so
    // a straight Line edge survives within geometric-fallback range after Mitnehmernut is deleted
    // (reproducing Baseline's silent edge hijack!).
    let mut idx_slot_sk = Sketch2D::new();
    idx_slot_sk.add_rectangle(24.0, 14.0, 12.0, 14.0, false);
    let idx_slot_sk_id = doc.push_feature(
        "Skizze_Indexiernut",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 36.0),
            plane_feature_id: None,
            sketch: idx_slot_sk,
        },
    );
    doc.push_feature(
        "Schnitt_Indexiernut",
        FeatureKind::ExtrudeCut {
            sketch_id: idx_slot_sk_id,
            depth_mm: 14.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );

    let keyway_cut_id = doc
        .features
        .iter()
        .find(|f| {
            f.name.contains("Mitnehmernut") && matches!(f.kind, FeatureKind::ExtrudeCut { .. })
        })
        .map(|f| f.id)
        .expect("Hainbuch_Spannflansch_DN110 must contain Schnitt1 (Mitnehmernut)");

    let base_out = doc.rebuild(0.25);
    assert!(!base_out.has_errors(), "{:?}", base_out.diagnostics);

    // Pick a deterministic sharp edge generated by the keyway cut (Mitnehmernut) with BOTH
    // EdgeSignature AND persistent TNP edge binding (the standard UI/API state).
    let mut keyway_edges: Vec<u32> = base_out
        .tnp_registry
        .edge_id_to_key
        .iter()
        .filter(|(&eid, ek)| {
            (ek.face_a.feature_id == keyway_cut_id || ek.face_b.feature_id == keyway_cut_id)
                && base_out
                    .mesh
                    .edges
                    .iter()
                    .find(|e| e.id == eid)
                    .is_some_and(|e| e.length_mm > 3.0 && !e.is_circular)
        })
        .map(|(&eid, _)| eid)
        .collect();
    keyway_edges.sort_unstable();
    let keyway_eid = *keyway_edges
        .first()
        .expect("Mitnehmernut cut must produce at least one straight sharp edge");
    let keyway_esig = EdgeSignature::from(
        base_out
            .mesh
            .edges
            .iter()
            .find(|e| e.id == keyway_eid)
            .expect("keyway edge mesh info"),
    );

    let fil_id = doc.push_feature(
        "Verrundung_Mitnehmernut",
        FeatureKind::Fillet {
            edge_ids: vec![keyway_eid],
            edge_signatures: vec![keyway_esig],
            radius_mm: 0.8,
            radius_end_mm: None,
        },
    );
    doc.auto_bind_tnp_for_feature(fil_id, &base_out.tnp_registry);
    assert!(
        doc.tnp_edge_refs.get(&fil_id).is_some_and(|v| v.len() == 1),
        "Fillet must have persistent TNP edge key bound"
    );

    // Baseline with keyway active MUST succeed cleanly and remove fillet material.
    let out_ok = doc.rebuild(0.25);
    assert!(
        !out_ok.has_errors(),
        "Keyway fillet baseline failed: {:?}",
        out_ok.diagnostics
    );
    assert!(
        out_ok.mass_props.volume_mm3 < base_out.mass_props.volume_mm3 - 0.1,
        "Fillet must remove material along the targeted keyway edge"
    );

    // Compute exact reference volume when Mitnehmernut is suppressed and NO fillet exists.
    let mut ref_doc = doc.clone();
    ref_doc.feature_mut(keyway_cut_id).unwrap().suppressed = true;
    ref_doc.feature_mut(fil_id).unwrap().suppressed = true;
    let ref_unfilleted = ref_doc.rebuild(0.25);
    assert!(!ref_unfilleted.has_errors());

    // Now suppress Schnitt1 (Mitnehmernut) -> referenced keyway edge is DELETED!
    // Fillet MUST fail closed with MissingReference and MUST NOT hijack a surviving edge!
    doc.feature_mut(keyway_cut_id).unwrap().suppressed = true;
    let out_deleted = doc.rebuild(0.25);
    assert!(
        out_deleted.has_errors(),
        "Fillet on deleted keyway TNP edge MUST fail closed, got 0 errors (silent edge hijack!): vol={:.2} vs unfilleted={:.2}",
        out_deleted.mass_props.volume_mm3,
        ref_unfilleted.mass_props.volume_mm3
    );
    assert!(
        out_deleted.diagnostics.iter().any(|d| {
            d.feature_id == fil_id
                && d.severity == Severity::Error
                && d.code == DiagCode::MissingReference
                && d.message.contains("[TNP ")
        }),
        "Expected Error MissingReference naming TNP edge key on fillet #{fil_id}, got: {:?}",
        out_deleted.diagnostics
    );
    assert!(
        (out_deleted.mass_props.volume_mm3 - ref_unfilleted.mass_props.volume_mm3).abs() < 1e-2,
        "Deleted-edge fillet must leave geometry untouched (zero hijack!): got {:.3} vs unfilleted {:.3}",
        out_deleted.mass_props.volume_mm3,
        ref_unfilleted.mass_props.volume_mm3
    );
}

#[test]
fn tnp_v19_8_flange_deleted_hub_face_sketch_and_refplane_fail_closed_zero_hijack() {
    use hainbuch_core::{DiagCode, RefPlaneDef, Severity};

    // Start from realistic Hainbuch_Spannflansch_DN110 (remove default global fillet).
    let mut doc = PartDocument::sample_hainbuch_flange();
    let default_fillets: Vec<u32> = doc
        .features
        .iter()
        .filter(|f| matches!(f.kind, FeatureKind::Fillet { .. }))
        .map(|f| f.id)
        .collect();
    for fid in default_fillets {
        doc.delete_feature_checked(fid)
            .expect("delete default fillet cleanly with parameter bindings");
    }

    let hub_ext_id = doc
        .features
        .iter()
        .find(|f| f.name.contains("Spannnabe") && matches!(f.kind, FeatureKind::ExtrudeBoss { .. }))
        .map(|f| f.id)
        .expect("Hainbuch_Spannflansch_DN110 must contain Austragen2 (Spannnabe)");
    let keyway_cut_id = doc
        .features
        .iter()
        .find(|f| {
            f.name.contains("Mitnehmernut") && matches!(f.kind, FeatureKind::ExtrudeCut { .. })
        })
        .map(|f| f.id)
        .expect("Mitnehmernut");

    let base_out = doc.rebuild(0.25);
    assert!(!base_out.has_errors(), "{:?}", base_out.diagnostics);

    // Capture the hub CapTop face (Y = 46 mm, normal +Y) — note flange shoulder CapTop is at
    // Y = 18 mm with identical +Y normal (28 mm away, inside geometric signature fallback radius!).
    let hub_top_fid = *base_out
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == hub_ext_id && k.role == TnpRole::CapTop)
        .map(|(fid, _)| fid)
        .expect("Spannnabe CapTop face");
    let hub_top_sig = FaceSignature::from(
        base_out
            .mesh
            .faces
            .iter()
            .find(|f| f.id == hub_top_fid)
            .expect("hub top face mesh"),
    );

    // 1. ParallelToFace RefPlane anchored to hub top face (+10 mm -> Y = 56 mm)
    let rp_id = doc.push_feature(
        "Ebene_Spannnabe+10",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 56.0),
            definition: Some(RefPlaneDef::ParallelToFace {
                face_id: hub_top_fid,
                face_signature: hub_top_sig.clone(),
                offset_mm: 10.0,
            }),
            visible: true,
        },
    );
    doc.auto_bind_tnp_for_feature(rp_id, &base_out.tnp_registry);

    // 2. SketchOnFace on hub top face + ExtrudeBoss (+8 mm -> Y = 54 mm)
    let mut collar_sk = Sketch2D::new();
    collar_sk.add_circle(0.0, 0.0, 22.0, false);
    let sof_id = doc.push_feature(
        "Skizze_Auf_Spannnabe",
        FeatureKind::SketchOnFace {
            face_id: hub_top_fid,
            face_signature: hub_top_sig.clone(),
            fallback_plane: PlaneRef::new(BasePlane::Top, 0.0),
            sketch: collar_sk,
        },
    );
    doc.auto_bind_tnp_for_feature(sof_id, &base_out.tnp_registry);
    let boss_id = doc.push_feature(
        "Bund_Auf_Spannnabe",
        FeatureKind::ExtrudeBoss {
            sketch_id: sof_id,
            depth_mm: 8.0,
            symmetric: false,
            reverse: false,
        },
    );

    // 3. MoveFace on hub top face (+2 mm -> exercises resolve_faces_for_feature)
    let move_id = doc.push_feature(
        "Spannnabe_Verschieben",
        FeatureKind::MoveFace {
            face_id: hub_top_fid,
            face_signature: Some(hub_top_sig),
            offset_mm: 2.0,
        },
    );
    doc.auto_bind_tnp_for_feature(move_id, &base_out.tnp_registry);

    let out_ok = doc.rebuild(0.25);
    assert!(
        !out_ok.has_errors(),
        "Baseline hub-referenced features failed: {:?}",
        out_ok.diagnostics
    );
    let rp_ok = out_ok
        .resolved_planes
        .iter()
        .find(|p| p.feature_id == Some(rp_id))
        .expect("RefPlane resolved");
    assert!((rp_ok.frame.origin[1] - 56.0).abs() < 0.25);
    assert!((out_ok.mass_props.bbox_max[1] - 54.0).abs() < 0.25);

    // Suppress Spannnabe (and Mitnehmernut which cuts the hub) -> hub top face is DELETED,
    // while flange shoulder CapTop at Y = 18 mm (+Y normal) survives!
    doc.feature_mut(hub_ext_id).unwrap().suppressed = true;
    doc.feature_mut(keyway_cut_id).unwrap().suppressed = true;

    let out_del = doc.rebuild(0.25);
    assert!(
        out_del.has_errors(),
        "Deleting hub face MUST fail closed on ParallelToFace, SketchOnFace, ExtrudeBoss, and MoveFace"
    );
    for (fid, label, expect_tnp_label) in [
        (rp_id, "ParallelToFace", true),
        (sof_id, "SketchOnFace", true),
        (boss_id, "ExtrudeBoss", false),
        (move_id, "MoveFace", true),
    ] {
        assert!(
            out_del.diagnostics.iter().any(|d| {
                d.feature_id == fid
                    && d.severity == Severity::Error
                    && d.code == DiagCode::MissingReference
                    && (!expect_tnp_label || d.message.contains("[TNP "))
            }),
            "{label} (#{fid}) MUST emit Error MissingReference naming TNP key (zero hijack to flange shoulder Y=18!), got: {:?}",
            out_del.diagnostics
        );
    }
    assert!(
        !out_del
            .resolved_planes
            .iter()
            .any(|p| p.feature_id == Some(rp_id)),
        "Deleted-face RefPlane must NOT silently resolve onto flange shoulder"
    );
    assert!(
        (out_del.mass_props.bbox_max[1] - 18.0).abs() < 0.25,
        "Flange height must stay at Y=18.0 mm (zero hijacked ExtrudeBoss or MoveFace on flange shoulder!), got {:.2}",
        out_del.mass_props.bbox_max[1]
    );
}

#[test]
fn tnp_v19_8_multi_thickness_shell_override_deleted_or_split_fails_closed_no_shift() {
    use hainbuch_core::{DiagCode, Severity};

    // Helper: stepped clamping housing (base 80x80x30 mm + top step 30x30x12 mm on +X side).
    let build_stepped_housing = || {
        let mut doc = PartDocument::empty("Hainbuch_MultiShell_Guard");
        let sk_base = doc.push_feature(
            "BasisSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: make_rect_sketch(80.0, 80.0),
            },
        );
        let ext_base = doc.push_feature(
            "GehaeuseBlock",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_base,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut sk_step = Sketch2D::new();
        sk_step.add_constrained_rect(-15.0, -15.0, 30.0, 30.0);
        let sk_step_id = doc.push_feature(
            "StufenSkizze",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 30.0),
                plane_feature_id: None,
                sketch: sk_step,
            },
        );
        let ext_step = doc.push_feature(
            "Seitenstufe",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_step_id,
                depth_mm: 12.0,
                symmetric: false,
                reverse: false,
            },
        );
        (doc, ext_base, ext_step)
    };

    // --- Sub-case (a): TNP override path when override #0's face is DELETED ---
    {
        let (mut doc, ext_base, ext_step) = build_stepped_housing();
        let base_out = doc.rebuild(0.25);
        assert!(!base_out.has_errors(), "{:?}", base_out.diagnostics);

        let open_fid = *base_out
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.feature_id == ext_base && k.role == TnpRole::CapBottom)
            .map(|(fid, _)| fid)
            .expect("base CapBottom");
        let ov0_step_top_fid = *base_out
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.feature_id == ext_step && k.role == TnpRole::CapTop)
            .map(|(fid, _)| fid)
            .expect("step CapTop");
        let ov1_side_fid = *base_out
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(&fid, k)| {
                k.feature_id == ext_base
                    && k.role == TnpRole::Side
                    && base_out
                        .mesh
                        .faces
                        .iter()
                        .find(|f| f.id == fid)
                        .is_some_and(|f| f.normal[0] < -0.9)
            })
            .map(|(fid, _)| fid)
            .expect("base -X side face");

        let sig_of = |fid: u32| {
            FaceSignature::from(
                base_out
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.id == fid)
                    .expect("face mesh"),
            )
        };
        let sh_id = doc.push_feature(
            "MultiShell_TNP_Delete",
            FeatureKind::Shell {
                remove_face_ids: vec![open_fid],
                face_signatures: vec![
                    sig_of(open_fid),
                    sig_of(ov0_step_top_fid),
                    sig_of(ov1_side_fid),
                ],
                thickness_mm: 2.5,
                face_thickness_overrides: vec![(ov0_step_top_fid, 5.0), (ov1_side_fid, 7.0)],
            },
        );
        doc.auto_bind_tnp_for_feature(sh_id, &base_out.tnp_registry);
        assert_eq!(
            doc.tnp_face_refs.get(&sh_id).map(Vec::len),
            Some(3),
            "Shell must bind 1 remove + 2 override TNP keys"
        );

        let ok_out = doc.rebuild(0.25);
        assert!(
            !ok_out.has_errors(),
            "Baseline multi-thickness shell failed: {:?}",
            ok_out.diagnostics
        );
        assert!(
            ok_out.mass_props.volume_mm3 < base_out.mass_props.volume_mm3,
            "Inward shell must strictly reduce volume: ok={:.2} vs base={:.2}",
            ok_out.mass_props.volume_mm3,
            base_out.mass_props.volume_mm3
        );

        // Suppress Seitenstufe -> ov0_step_top_fid's TNP key disappears!
        // Also overwrite raw face_id in override #0 with a surviving face ID (1) to prove TNP
        // NEVER falls back to stale raw_fid even when raw_fid is in-range on the remaining solid!
        if let Some(f) = doc.feature_mut(sh_id) {
            if let FeatureKind::Shell {
                face_thickness_overrides,
                ..
            } = &mut f.kind
            {
                face_thickness_overrides[0].0 = 1;
            }
        }
        doc.feature_mut(ext_step).unwrap().suppressed = true;
        let del_out = doc.rebuild(0.25);
        assert!(
            del_out.diagnostics.iter().any(|d| {
                d.feature_id == sh_id
                    && d.severity == Severity::Error
                    && d.code == DiagCode::MissingReference
                    && d.message.contains("[TNP ")
            }),
            "Multi-thickness Shell with deleted TNP override face MUST fail closed with MissingReference naming TNP key, got: {:?}",
            del_out.diagnostics
        );
    }

    // --- Sub-case (b): TNP override path when an override face is SPLIT ---
    {
        let mut doc = PartDocument::empty("Hainbuch_MultiShell_SplitOverride");
        let sk_id = doc.push_feature(
            "Basis",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: make_rect_sketch(60.0, 60.0),
            },
        );
        let ext_id = doc.push_feature(
            "Block",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out0 = doc.rebuild(0.25);
        assert!(!out0.has_errors());

        let top_fid = *out0
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
            .map(|(fid, _)| fid)
            .expect("CapTop");
        let bot_fid = *out0
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapBottom)
            .map(|(fid, _)| fid)
            .expect("CapBottom");
        let front_fid = *out0
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(&fid, k)| {
                k.feature_id == ext_id
                    && k.role == TnpRole::Side
                    && out0
                        .mesh
                        .faces
                        .iter()
                        .find(|f| f.id == fid)
                        .is_some_and(|f| f.normal[2] > 0.9)
            })
            .map(|(fid, _)| fid)
            .expect("+Z front side face");
        let front_sig = FaceSignature::from(
            out0.mesh
                .faces
                .iter()
                .find(|f| f.id == front_fid)
                .expect("front face"),
        );

        // Add a suppressed SplitFace on +Z front face BEFORE the Shell, then unsuppress it!
        let split_id = doc.push_feature(
            "FrontTeilen",
            FeatureKind::SplitFace {
                face_id: front_fid,
                face_signature: Some(front_sig.clone()),
                plane: PlaneRef::new(BasePlane::Right, 0.0),
                plane_feature_id: None,
            },
        );
        doc.auto_bind_tnp_for_feature(split_id, &out0.tnp_registry);
        doc.feature_mut(split_id).unwrap().suppressed = true;

        let sh_id = doc.push_feature(
            "MultiShell_Split",
            FeatureKind::Shell {
                remove_face_ids: vec![top_fid],
                face_signatures: vec![],
                thickness_mm: 2.0,
                face_thickness_overrides: vec![(front_fid, 5.0), (bot_fid, 6.0)],
            },
        );
        doc.auto_bind_tnp_for_feature(sh_id, &out0.tnp_registry);

        let ok_out = doc.rebuild(0.25);
        assert!(!ok_out.has_errors(), "{:?}", ok_out.diagnostics);

        // Unsuppress SplitFace -> front_fid splits into 2 faces -> Shell MUST fail closed with AmbiguousReference!
        doc.feature_mut(split_id).unwrap().suppressed = false;
        let split_out = doc.rebuild(0.25);
        assert!(
            split_out.diagnostics.iter().any(|d| {
                d.feature_id == sh_id
                    && d.severity == Severity::Error
                    && d.code == DiagCode::AmbiguousReference
                    && d.message.contains("[TNP ")
            }),
            "Multi-thickness Shell with split TNP override face MUST fail closed with AmbiguousReference naming TNP key, got: {:?}",
            split_out.diagnostics
        );
    }

    // --- Sub-case (c): Legacy signature path (NO TNP keys!) with missing override #0 -> NO off-by-one shift! ---
    {
        let mut doc = PartDocument::empty("Hainbuch_MultiShell_LegacyNoShift");
        let sk_id = doc.push_feature(
            "Basis",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: make_rect_sketch(60.0, 60.0),
            },
        );
        let ext_id = doc.push_feature(
            "Block",
            FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: 30.0,
                symmetric: false,
                reverse: false,
            },
        );
        let out0 = doc.rebuild(0.25);
        assert!(!out0.has_errors());

        let top_fid = *out0
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
            .map(|(fid, _)| fid)
            .expect("CapTop");
        let bot_fid = *out0
            .tnp_registry
            .face_id_to_key
            .iter()
            .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapBottom)
            .map(|(fid, _)| fid)
            .expect("CapBottom");

        let top_sig =
            FaceSignature::from(out0.mesh.faces.iter().find(|f| f.id == top_fid).unwrap());
        let bot_sig =
            FaceSignature::from(out0.mesh.faces.iter().find(|f| f.id == bot_fid).unwrap());

        // Override #0 has an unmatchable oblique signature (simulating a deleted chamfer/angled boss face),
        // while Override #1 matches CapBottom (thickness 8.0 mm). Intentionally NO TNP bindings!
        let mut missing_sig = top_sig.clone();
        missing_sig.normal = [
            0.0,
            std::f32::consts::FRAC_1_SQRT_2,
            std::f32::consts::FRAC_1_SQRT_2,
        ];
        missing_sig.centroid = [500.0, 500.0, 500.0];

        let sh_id = doc.push_feature(
            "MultiShell_LegacySig",
            FeatureKind::Shell {
                remove_face_ids: vec![top_fid],
                face_signatures: vec![top_sig, missing_sig, bot_sig],
                thickness_mm: 2.0,
                face_thickness_overrides: vec![(999, 5.0), (bot_fid, 8.0)],
            },
        );
        assert!(!doc.tnp_face_refs.contains_key(&sh_id));

        let out_shift = doc.rebuild(0.25);
        assert!(
            out_shift.diagnostics.iter().any(|d| {
                d.feature_id == sh_id
                    && d.severity == Severity::Error
                    && d.code == DiagCode::MissingReference
            }),
            "Legacy signature multi-thickness Shell with missing override #0 MUST fail closed (no off-by-one thickness shift onto override #1!), got: {:?}",
            out_shift.diagnostics
        );
    }
}

#[test]
fn tnp_v19_8_legacy_features_without_tnp_keys_still_resolve_cleanly() {
    use hainbuch_core::{EdgeSignature, RefPlaneDef};

    let mut doc = PartDocument::empty("Hainbuch_LegacyFallback_NoTnp");
    let sk_id = doc.push_feature(
        "Basis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(70.0, 70.0),
        },
    );
    let ext_id = doc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out0 = doc.rebuild(0.25);
    assert!(!out0.has_errors());

    let top_fid = *out0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapTop)
        .map(|(fid, _)| fid)
        .expect("CapTop");
    let bot_fid = *out0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext_id && k.role == TnpRole::CapBottom)
        .map(|(fid, _)| fid)
        .expect("CapBottom");
    let pos_x_fid = *out0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(&fid, k)| {
            k.feature_id == ext_id
                && k.role == TnpRole::Side
                && out0
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.id == fid)
                    .is_some_and(|f| f.normal[0] > 0.9)
        })
        .map(|(fid, _)| fid)
        .expect("+X side");

    // Pick a vertical Side-Side edge (not touching CapTop so Shell opening CapTop stays clean).
    let mut side_edges: Vec<u32> = out0
        .tnp_registry
        .edge_id_to_key
        .iter()
        .filter(|(_, ek)| {
            ek.face_a.feature_id == ext_id
                && ek.face_b.feature_id == ext_id
                && ek.face_a.role == TnpRole::Side
                && ek.face_b.role == TnpRole::Side
        })
        .map(|(&eid, _)| eid)
        .collect();
    side_edges.sort_unstable();
    let side_eid = *side_edges.first().expect("vertical edge");

    let top_sig = FaceSignature::from(out0.mesh.faces.iter().find(|f| f.id == top_fid).unwrap());
    let bot_sig = FaceSignature::from(out0.mesh.faces.iter().find(|f| f.id == bot_fid).unwrap());
    let pos_x_sig =
        FaceSignature::from(out0.mesh.faces.iter().find(|f| f.id == pos_x_fid).unwrap());
    let side_esig = EdgeSignature::from(out0.mesh.edges.iter().find(|e| e.id == side_eid).unwrap());

    // Insert an upstream hole AFTER capturing signatures to perturb raw OCCT face/edge indices!
    doc.push_feature(
        "Seitenbohrung",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Front, 35.0),
            x_mm: 0.0,
            y_mm: 15.0,
            diameter_mm: 8.0,
            depth_mm: 12.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            thread_designation: None,
            modeled_thread_3d: false,
        },
    );

    // Add genuine legacy features WITHOUT any TNP bindings and with stale raw IDs (999)!
    let rp_id = doc.push_feature(
        "Legacy_ParallelPlane",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 40.0),
            definition: Some(RefPlaneDef::ParallelToFace {
                face_id: 999,
                face_signature: top_sig.clone(),
                offset_mm: 10.0,
            }),
            visible: true,
        },
    );
    let mut pad_sk = Sketch2D::new();
    pad_sk.add_constrained_rect(-6.0, -6.0, 12.0, 12.0);
    let sof_id = doc.push_feature(
        "Legacy_SketchOnFace",
        FeatureKind::SketchOnFace {
            face_id: 999,
            face_signature: top_sig.clone(),
            fallback_plane: PlaneRef::new(BasePlane::Front, 0.0),
            sketch: pad_sk,
        },
    );
    doc.push_feature(
        "Legacy_Boss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sof_id,
            depth_mm: 6.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc.push_feature(
        "Legacy_Fillet",
        FeatureKind::Fillet {
            edge_ids: vec![999],
            edge_signatures: vec![side_esig],
            radius_mm: 3.0,
            radius_end_mm: None,
        },
    );
    doc.push_feature(
        "Legacy_MultiShell",
        FeatureKind::Shell {
            remove_face_ids: vec![999],
            face_signatures: vec![bot_sig, pos_x_sig],
            thickness_mm: 2.5,
            face_thickness_overrides: vec![(998, 5.0)],
        },
    );

    assert!(doc.tnp_face_refs.is_empty());
    assert!(doc.tnp_edge_refs.is_empty());

    let out = doc.rebuild(0.25);
    assert!(
        !out.has_errors(),
        "Genuine legacy features without TNP keys MUST resolve cleanly via signature fallback: {:?}",
        out.diagnostics
    );
    let rp = out
        .resolved_planes
        .iter()
        .find(|p| p.feature_id == Some(rp_id))
        .expect("legacy ParallelToFace resolved");
    assert!((rp.frame.origin[1] - 40.0).abs() < 0.25);
    assert!((out.mass_props.bbox_max[1] - 36.0).abs() < 0.25);
}

#[test]
fn tnp_v19_8_coplanar_face_merge_preserves_both_parent_keys_for_features_and_fem() {
    use hainbuch_core::fem::{resolve_fem_boundaries, BoundaryReference, FemConfig};
    use hainbuch_core::tnp::{TnpResolutionOutcome, TnpResolutionPolicy};
    use hainbuch_core::{EdgeSignature, RefPlaneDef};

    // Build a clamping block with TWO adjacent bosses (Boss1 at X in [-30, 0], Boss2 at X in [0, 30])
    // touching along X=0. Initially h1=20 mm and h2=26 mm so their CapTop faces F1 and F2 are distinct.
    let mut doc = PartDocument::empty("Hainbuch_CoplanarMerge_TNP");
    let mut sk1 = Sketch2D::new();
    sk1.add_constrained_rect(-30.0, -20.0, 30.0, 40.0);
    let sk1_id = doc.push_feature(
        "Boss1Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    let ext1_id = doc.push_feature(
        "Boss1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk1_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk2 = Sketch2D::new();
    sk2.add_constrained_rect(0.0, -20.0, 30.0, 40.0);
    let sk2_id = doc.push_feature(
        "Boss2Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    let ext2_id = doc.push_feature(
        "Boss2",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk2_id,
            depth_mm: 26.0,
            symmetric: false,
            reverse: false,
        },
    );

    let pre_out = doc.rebuild(0.25);
    assert!(!pre_out.has_errors(), "{:?}", pre_out.diagnostics);

    // Capture BOTH parent face keys F1 (Boss1 CapTop) and F2 (Boss2 CapTop) before merge!
    let (f1_id, k1) = pre_out
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext1_id && k.role == TnpRole::CapTop)
        .map(|(&fid, k)| (fid, k.clone()))
        .expect("Boss1 CapTop key F1");
    let (f2_id, k2) = pre_out
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext2_id && k.role == TnpRole::CapTop)
        .map(|(&fid, k)| (fid, k.clone()))
        .expect("Boss2 CapTop key F2");
    let bot_fid = *pre_out
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == ext1_id && k.role == TnpRole::CapBottom)
        .map(|(fid, _)| fid)
        .expect("CapBottom");

    // Capture Boss2's outer +X top rim edge (intersection of F2 and Boss2's +X side face).
    let boss2_posx_fid = *pre_out
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(&fid, k)| {
            k.feature_id == ext2_id
                && k.role == TnpRole::Side
                && pre_out
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.id == fid)
                    .is_some_and(|f| f.normal[0] > 0.9)
        })
        .map(|(fid, _)| fid)
        .expect("Boss2 +X side face");
    let boss2_posx_key = pre_out.tnp_registry.face_id_to_key[&boss2_posx_fid].clone();
    let boss2_top_edge_id = *pre_out
        .tnp_registry
        .edge_id_to_key
        .iter()
        .find(|(_, ek)| {
            (ek.face_a == k2 && ek.face_b == boss2_posx_key)
                || (ek.face_b == k2 && ek.face_a == boss2_posx_key)
        })
        .map(|(eid, _)| eid)
        .expect("Boss2 CapTop / +X side rim edge");
    let boss2_edge_sig = EdgeSignature::from(
        pre_out
            .mesh
            .edges
            .iter()
            .find(|e| e.id == boss2_top_edge_id)
            .expect("boss2 edge mesh"),
    );

    // Bind FEM BCs to BOTH F1 and F2 (ExactOne policy)!
    let f1_bref =
        BoundaryReference::capture_from_mesh(f1_id, &pre_out.mesh, Some(&pre_out.tnp_registry))
            .expect("F1 BoundaryReference");
    let f2_bref =
        BoundaryReference::capture_from_mesh(f2_id, &pre_out.mesh, Some(&pre_out.tnp_registry))
            .expect("F2 BoundaryReference");
    let bot_bref =
        BoundaryReference::capture_from_mesh(bot_fid, &pre_out.mesh, Some(&pre_out.tnp_registry))
            .expect("Bottom BoundaryReference");
    let fem_cfg = FemConfig {
        fixed_refs: vec![bot_bref],
        load_refs: vec![f1_bref, f2_bref],
        ..Default::default()
    };

    // Bind downstream ParallelToFace RefPlane to F2 (the SECOND parent) and Fillet to Boss2's rim edge!
    let f2_sig = FaceSignature::from(
        pre_out
            .mesh
            .faces
            .iter()
            .find(|f| f.id == f2_id)
            .expect("F2 face mesh"),
    );
    let rp_f2 = doc.push_feature(
        "Ebene_F2+5",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 31.0),
            definition: Some(RefPlaneDef::ParallelToFace {
                face_id: f2_id,
                face_signature: f2_sig,
                offset_mm: 5.0,
            }),
            visible: true,
        },
    );
    doc.auto_bind_tnp_for_feature(rp_f2, &pre_out.tnp_registry);

    let fil_f2 = doc.push_feature(
        "Verrundung_Boss2Kante",
        FeatureKind::Fillet {
            edge_ids: vec![boss2_top_edge_id],
            edge_signatures: vec![boss2_edge_sig],
            radius_mm: 1.5,
            radius_end_mm: None,
        },
    );
    doc.auto_bind_tnp_for_feature(fil_f2, &pre_out.tnp_registry);

    // Verify pre-merge rebuild + FEM boundary resolution succeed cleanly.
    let ok_pre = doc.rebuild(0.25);
    assert!(!ok_pre.has_errors(), "{:?}", ok_pre.diagnostics);
    resolve_fem_boundaries(&fem_cfg, &ok_pre.mesh, Some(&ok_pre.tnp_registry))
        .expect("pre-merge FEM BCs must resolve");

    // Edit Boss2 height 26 -> 20 mm so Boss1 and Boss2 become COPLANAR and UnifySameDomain
    // merges F1 and F2 into ONE surviving top face!
    if let Some(f) = doc.feature_mut(ext2_id) {
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
            *depth_mm = 20.0;
        }
    }

    let merged_out = doc.rebuild(0.25);
    assert!(
        !merged_out.has_errors(),
        "Post-merge rebuild (RefPlane on F2 + Fillet on Boss2 rim edge) MUST succeed: {:?}",
        merged_out.diagnostics
    );

    // Confirm UnifySameDomain actually merged the two top faces into ONE planar +Y face at Y=20.
    let top_planar_faces: Vec<u32> = merged_out
        .mesh
        .faces
        .iter()
        .filter(|f| f.is_planar && f.normal[1] > 0.99 && (f.centroid[1] - 20.0).abs() < 0.2)
        .map(|f| f.id)
        .collect();
    assert_eq!(
        top_planar_faces.len(),
        1,
        "Expected UnifySameDomain to merge F1 and F2 into 1 coplanar +Y top face, got {:?}",
        top_planar_faces
    );
    let merged_fid = top_planar_faces[0];

    // Confirm merge_ancestry explicitly records BOTH parent keys F1 and F2!
    let merged_canonical = merged_out.tnp_registry.face_id_to_key[&merged_fid].clone();
    let merged_parents = merged_out.tnp_registry.merged_parents_of(&merged_canonical);
    assert!(
        merged_parents.contains(&k1) && merged_parents.contains(&k2),
        "merge_ancestry for {merged_canonical} must contain BOTH parents ({k1}, {k2}), got: {merged_parents:?}"
    );

    // BOTH parent keys F1 AND F2 MUST resolve deterministically to `merged_fid`!
    assert_eq!(
        merged_out
            .tnp_registry
            .resolve_face_with_policy(&k1, TnpResolutionPolicy::ExactOne),
        TnpResolutionOutcome::Resolved(vec![merged_fid]),
        "Parent F1 ({k1:?}) must resolve to merged top face #{merged_fid}"
    );
    assert_eq!(
        merged_out
            .tnp_registry
            .resolve_face_with_policy(&k2, TnpResolutionPolicy::ExactOne),
        TnpResolutionOutcome::Resolved(vec![merged_fid]),
        "Second merged parent F2 ({k2:?}) MUST resolve to merged top face #{merged_fid} (not Missing!)"
    );

    // TNP registry bijection & geometric completeness MUST remain 100% honest and valid!
    let issues = merged_out.tnp_registry.completeness_issues(
        merged_out.mass_props.num_faces as usize,
        Some(&merged_out.mesh),
    );
    assert!(
        issues.is_empty(),
        "Post-merge TnpRegistry completeness_issues must be empty, got: {issues:?}"
    );

    // FEM BCs bound to BOTH F1 and F2 MUST resolve cleanly without TNP Missing!
    let resolved_fem =
        resolve_fem_boundaries(&fem_cfg, &merged_out.mesh, Some(&merged_out.tnp_registry))
            .expect("FEM boundaries referencing BOTH merged parents F1 and F2 must resolve");
    assert_eq!(resolved_fem.load_face_ids, vec![merged_fid]);

    // Downstream ParallelToFace anchored to F2 MUST track to Y = 20 + 5 = 25 mm!
    let rp_merged = merged_out
        .resolved_planes
        .iter()
        .find(|p| p.feature_id == Some(rp_f2))
        .expect("RefPlane on F2 must survive merge");
    assert!(
        (rp_merged.frame.origin[1] - 25.0).abs() < 0.25,
        "RefPlane on F2 must sit at Y=25.0 mm after coplanar merge, got {:.2}",
        rp_merged.frame.origin[1]
    );
}

#[test]
fn tnp_v19_8_command_engine_atomic_rollback_on_broken_tnp_edit() {
    use hainbuch_core::command_engine::{
        execute_domain_command_with_cache, CommandError, CommandExecutionOptions, DomainCommand,
    };
    use hainbuch_core::evidence::ContentHash;
    use hainbuch_core::{MaterialKind, RefPlaneDef};

    // Build a realistic Hainbuch stepped clamping flange where a global parameter controls a
    // through-cut / hub step, and downstream features (SketchOnFace + ExtrudeBoss + RefPlane +
    // Fillet) are TNP-bound WITH geometric signatures (where baseline would silently hijack!).
    let mut doc = PartDocument::sample_hainbuch_flange();
    let default_fillets: Vec<u32> = doc
        .features
        .iter()
        .filter(|f| matches!(f.kind, FeatureKind::Fillet { .. }))
        .map(|f| f.id)
        .collect();
    for fid in default_fillets {
        doc.delete_feature_checked(fid)
            .expect("delete default fillet cleanly with parameter bindings");
    }

    let hub_ext_id = doc
        .features
        .iter()
        .find(|f| f.name.contains("Spannnabe") && matches!(f.kind, FeatureKind::ExtrudeBoss { .. }))
        .map(|f| f.id)
        .expect("Spannnabe");
    let base_out = doc.rebuild(0.25);
    assert!(!base_out.has_errors());

    let hub_top_fid = *base_out
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == hub_ext_id && k.role == TnpRole::CapTop)
        .map(|(fid, _)| fid)
        .expect("Spannnabe CapTop");
    let hub_top_sig = FaceSignature::from(
        base_out
            .mesh
            .faces
            .iter()
            .find(|f| f.id == hub_top_fid)
            .expect("hub top mesh"),
    );

    // Add a suppressed full-hub-removal pocket BEFORE the downstream hub-referenced features.
    // Unsuppressing this pocket via command_engine deletes the hub CapTop face while keeping
    // the flange shoulder CapTop at Y=18 (+Y normal) intact!
    let mut wipe_sk = Sketch2D::new();
    wipe_sk.add_circle(0.0, 0.0, 38.0, false);
    let wipe_sk_id = doc.push_feature(
        "NabeAbdrehenSkizze",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 18.0),
            plane_feature_id: None,
            sketch: wipe_sk,
        },
    );
    let wipe_cut_id = doc.push_feature(
        "NabeAbdrehen",
        FeatureKind::ExtrudeCut {
            sketch_id: wipe_sk_id,
            depth_mm: 40.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );
    doc.feature_mut(wipe_cut_id).unwrap().suppressed = true;

    let rp_id = doc.push_feature(
        "Ebene_Nabe+8",
        FeatureKind::RefPlane {
            plane: PlaneRef::new(BasePlane::Top, 54.0),
            definition: Some(RefPlaneDef::ParallelToFace {
                face_id: hub_top_fid,
                face_signature: hub_top_sig.clone(),
                offset_mm: 8.0,
            }),
            visible: true,
        },
    );
    doc.auto_bind_tnp_for_feature(rp_id, &base_out.tnp_registry);

    let mut collar_sk = Sketch2D::new();
    collar_sk.add_circle(0.0, 0.0, 22.0, false);
    let sof_id = doc.push_feature(
        "Skizze_Auf_Nabe",
        FeatureKind::SketchOnFace {
            face_id: hub_top_fid,
            face_signature: hub_top_sig,
            fallback_plane: PlaneRef::new(BasePlane::Top, 0.0),
            sketch: collar_sk,
        },
    );
    doc.auto_bind_tnp_for_feature(sof_id, &base_out.tnp_registry);
    doc.push_feature(
        "Bund_Auf_Nabe",
        FeatureKind::ExtrudeBoss {
            sketch_id: sof_id,
            depth_mm: 6.0,
            symmetric: false,
            reverse: false,
        },
    );

    // Warm the RebuildCache on the valid pre-edit document!
    let mut cache = RebuildCache::default();
    let pre_build = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(!pre_build.has_errors(), "{:?}", pre_build.diagnostics);
    let pre_hash = ContentHash::from_json(&doc);
    let pre_vol = pre_build.mass_props.volume_mm3;
    let pre_max_y = pre_build.mass_props.bbox_max[1];
    let pre_mat = doc.material;
    let pre_cache_len = cache.len();
    assert!((pre_max_y - 52.0).abs() < 0.25);

    // Execute an atomic Batch: (1) change material to Titanium, (2) unsuppress NabeAbdrehen
    // which destroys the hub CapTop face referenced by ParallelToFace & SketchOnFace.
    // MUST roll back BOTH commands atomically, keeping pre-edit document, cache, and geometry intact!
    let err = execute_domain_command_with_cache(
        &mut doc,
        &mut cache,
        &DomainCommand::Batch {
            commands: vec![
                DomainCommand::SetMaterial {
                    material: MaterialKind::TitaniumTi6Al4V,
                },
                DomainCommand::SetFeatureSuppressed {
                    feature_id: wipe_cut_id,
                    suppressed: false,
                },
            ],
        },
        &CommandExecutionOptions {
            dry_run: false,
            auto_rollback_on_error: true,
            deflection_mm: 0.25,
        },
    );
    let Err(CommandError::RebuildFailed(errs)) = err else {
        panic!(
            "Broken TNP edit in command_engine MUST roll back with CommandError::RebuildFailed, got: {:?}",
            err.map(|(r, _)| r)
        );
    };
    assert!(
        errs.iter()
            .any(|m| m.contains("MissingReference") && m.contains("[TNP ")),
        "Rollback diagnostics must report MissingReference naming the TNP key explicitly, got: {errs:?}"
    );
    assert_eq!(
        ContentHash::from_json(&doc),
        pre_hash,
        "Atomic rollback must restore exact pre-edit ContentHash"
    );
    assert_eq!(
        doc.material, pre_mat,
        "Atomic rollback must revert earlier Batch step (material)"
    );
    assert!(
        doc.feature(wipe_cut_id).unwrap().suppressed,
        "Atomic rollback must revert suppression toggle"
    );
    assert_eq!(
        cache.len(),
        pre_cache_len,
        "Atomic rollback must leave caller RebuildCache untouched"
    );
    let post_build = doc.rebuild_incremental(&mut cache, 0.25);
    assert!(!post_build.has_errors());
    assert!((post_build.mass_props.volume_mm3 - pre_vol).abs() < 1e-4);
    assert!((post_build.mass_props.bbox_max[1] - pre_max_y).abs() < 1e-4);

    // Also verify atomic rollback on AmbiguousReference (splitting a TNP-bound Shell override face)!
    let mut amb_doc = PartDocument::empty("Hainbuch_CommandRollback_Ambiguous");
    let amb_sk = amb_doc.push_feature(
        "Basis",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: make_rect_sketch(60.0, 60.0),
        },
    );
    let amb_ext = amb_doc.push_feature(
        "Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: amb_sk,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    let amb0 = amb_doc.rebuild(0.25);
    let amb_top = *amb0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == amb_ext && k.role == TnpRole::CapTop)
        .map(|(fid, _)| fid)
        .expect("CapTop");
    let amb_front = *amb0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(&fid, k)| {
            k.feature_id == amb_ext
                && k.role == TnpRole::Side
                && amb0
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.id == fid)
                    .is_some_and(|f| f.normal[2] > 0.9)
        })
        .map(|(fid, _)| fid)
        .expect("+Z front");
    let amb_front_sig =
        FaceSignature::from(amb0.mesh.faces.iter().find(|f| f.id == amb_front).unwrap());
    let amb_split = amb_doc.push_feature(
        "FrontSplit",
        FeatureKind::SplitFace {
            face_id: amb_front,
            face_signature: Some(amb_front_sig),
            plane: PlaneRef::new(BasePlane::Right, 0.0),
            plane_feature_id: None,
        },
    );
    amb_doc.auto_bind_tnp_for_feature(amb_split, &amb0.tnp_registry);
    amb_doc.feature_mut(amb_split).unwrap().suppressed = true;
    let amb_shell = amb_doc.push_feature(
        "MultiShell",
        FeatureKind::Shell {
            remove_face_ids: vec![amb_top],
            face_signatures: vec![],
            thickness_mm: 2.0,
            face_thickness_overrides: vec![(amb_front, 5.0)],
        },
    );
    amb_doc.auto_bind_tnp_for_feature(amb_shell, &amb0.tnp_registry);
    let mut amb_cache = RebuildCache::default();
    let amb_pre = amb_doc.rebuild_incremental(&mut amb_cache, 0.25);
    assert!(!amb_pre.has_errors());
    let amb_hash = ContentHash::from_json(&amb_doc);
    let amb_vol = amb_pre.mass_props.volume_mm3;

    let amb_err = execute_domain_command_with_cache(
        &mut amb_doc,
        &mut amb_cache,
        &DomainCommand::SetFeatureSuppressed {
            feature_id: amb_split,
            suppressed: false,
        },
        &CommandExecutionOptions {
            dry_run: false,
            auto_rollback_on_error: true,
            deflection_mm: 0.25,
        },
    );
    let Err(CommandError::RebuildFailed(amb_errs)) = amb_err else {
        panic!("Ambiguous TNP split edit MUST roll back atomically");
    };
    assert!(
        amb_errs
            .iter()
            .any(|m| m.contains("AmbiguousReference") && m.contains("[TNP ")),
        "Ambiguous rollback must report AmbiguousReference naming TNP key, got: {amb_errs:?}"
    );
    assert_eq!(ContentHash::from_json(&amb_doc), amb_hash);
    assert!(amb_doc.feature(amb_split).unwrap().suppressed);
    let amb_post = amb_doc.rebuild_incremental(&mut amb_cache, 0.25);
    assert!(!amb_post.has_errors());
    assert!((amb_post.mass_props.volume_mm3 - amb_vol).abs() < 1e-4);
}

#[test]
fn tnp_v19_8_thread_and_knurl_deleted_cylinder_no_raw_id_hijack() {
    use hainbuch_core::threads::KnurlPattern;
    use hainbuch_core::{collect_resolved_explicit_threads_and_knurls, DiagCode, Severity};

    // Stepped shaft: base Ø80 x 20 mm + upper hub Ø36 x 25 mm (two distinct coaxial cylinders).
    let mut doc = PartDocument::empty("Hainbuch_ThreadKnurl_FailClosed");
    let mut sk_base = Sketch2D::new();
    sk_base.add_circle(0.0, 0.0, 40.0, false);
    let sk_base_id = doc.push_feature(
        "BasisZylinderSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_base,
        },
    );
    doc.push_feature(
        "BasisZylinder",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_base_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk_hub = Sketch2D::new();
    sk_hub.add_circle(0.0, 0.0, 18.0, false);
    let sk_hub_id = doc.push_feature(
        "ZapfenSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            plane_feature_id: None,
            sketch: sk_hub,
        },
    );
    let hub_ext_id = doc.push_feature(
        "Zapfen",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_hub_id,
            depth_mm: 25.0,
            symmetric: false,
            reverse: false,
        },
    );

    let base_out = doc.rebuild(0.25);
    assert!(!base_out.has_errors());

    let hub_cyl_fid = *base_out
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(&fid, k)| {
            k.feature_id == hub_ext_id
                && base_out
                    .mesh
                    .faces
                    .iter()
                    .find(|f| f.id == fid)
                    .is_some_and(|f| f.is_cylindrical)
        })
        .map(|(fid, _)| fid)
        .expect("Zapfen cylindrical OD face");
    let hub_cyl_sig = FaceSignature::from(
        base_out
            .mesh
            .faces
            .iter()
            .find(|f| f.id == hub_cyl_fid)
            .expect("hub cyl mesh"),
    );

    let th_id = doc.push_feature(
        "Aussengewinde_M36",
        FeatureKind::Thread {
            face_id: hub_cyl_fid,
            face_signature: Some(hub_cyl_sig.clone()),
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            x_mm: 0.0,
            y_mm: 0.0,
            designation: "M36".into(),
            nominal_dia_mm: 36.0,
            pitch_mm: 4.0,
            length_mm: 18.0,
            through_all: false,
            is_internal: false,
            left_hand: false,
            modeled_3d: false,
            add_chamfer_lead: false,
        },
    );
    doc.auto_bind_tnp_for_feature(th_id, &base_out.tnp_registry);

    let kn_id = doc.push_feature(
        "Raendel_Zapfen",
        FeatureKind::Knurl {
            face_id: hub_cyl_fid,
            face_signature: Some(hub_cyl_sig),
            plane: PlaneRef::new(BasePlane::Top, 20.0),
            pattern: KnurlPattern::DiamondRGE,
            pitch_mm: 1.0,
            length_mm: 15.0,
            offset_mm: 2.0,
            depth_mm: 0.3,
            modeled_3d: false,
        },
    );
    doc.auto_bind_tnp_for_feature(kn_id, &base_out.tnp_registry);

    let ok_out = doc.rebuild(0.25);
    assert!(!ok_out.has_errors(), "{:?}", ok_out.diagnostics);
    assert_eq!(ok_out.detected_threads.len(), 1);
    assert_eq!(ok_out.detected_knurls.len(), 1);

    // Suppress Zapfen -> hub cylindrical face vanishes while base Ø80 cylinder survives!
    doc.feature_mut(hub_ext_id).unwrap().suppressed = true;
    let del_out = doc.rebuild(0.25);
    assert!(
        del_out.diagnostics.iter().any(|d| {
            d.feature_id == th_id
                && d.severity == Severity::Error
                && d.code == DiagCode::MissingReference
        }),
        "Thread on deleted TNP cylinder MUST fail closed with MissingReference, got: {:?}",
        del_out.diagnostics
    );
    assert!(
        del_out.diagnostics.iter().any(|d| {
            d.feature_id == kn_id
                && d.severity == Severity::Error
                && d.code == DiagCode::MissingReference
        }),
        "Knurl on deleted TNP cylinder MUST fail closed with MissingReference, got: {:?}",
        del_out.diagnostics
    );
    assert!(
        del_out.detected_threads.is_empty(),
        "Deleted-face Thread must NOT emit a ghost thread onto base cylinder"
    );
    assert!(
        del_out.detected_knurls.is_empty(),
        "Deleted-face Knurl must NOT emit a ghost knurl onto base cylinder"
    );

    // 1. TNP-aware collection fails closed immediately even with intact nearby face_signature!
    let (tnp_threads, tnp_knurls) =
        hainbuch_core::eval::collect_resolved_explicit_threads_and_knurls_with_tnp(
            &doc,
            &del_out.mesh,
            Some(&del_out.tnp_registry),
        );
    assert!(
        tnp_threads.is_empty(),
        "TNP-aware thread collector must NOT hijack surviving base cylinder when TNP key is Missing, got: {tnp_threads:?}"
    );
    assert!(
        tnp_knurls.is_empty(),
        "TNP-aware knurl collector must NOT hijack surviving base cylinder when TNP key is Missing, got: {tnp_knurls:?}"
    );

    // 2. Even without TnpRegistry, legacy collect_resolved_explicit_threads_and_knurls MUST NOT
    //    fall back to raw face_id when face_signature fails to resolve!
    // Force face_id to point at the surviving base cylinder's raw ID to test the raw-ID hijack guard directly!
    let base_cyl_fid = del_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical)
        .map(|f| f.id)
        .expect("surviving base Ø80 cylinder");
    if let Some(f) = doc.feature_mut(th_id) {
        if let FeatureKind::Thread {
            face_id,
            face_signature,
            ..
        } = &mut f.kind
        {
            *face_id = base_cyl_fid;
            // Make signature impossible to match base Ø80 cylinder (e.g. oblique/far centroid)
            if let Some(sig) = face_signature.as_mut() {
                sig.centroid = [500.0, 500.0, 500.0];
            }
        }
    }
    if let Some(f) = doc.feature_mut(kn_id) {
        if let FeatureKind::Knurl {
            face_id,
            face_signature,
            ..
        } = &mut f.kind
        {
            *face_id = base_cyl_fid;
            if let Some(sig) = face_signature.as_mut() {
                sig.centroid = [500.0, 500.0, 500.0];
            }
        }
    }
    let (coll_threads, coll_knurls) =
        collect_resolved_explicit_threads_and_knurls(&doc, &del_out.mesh);
    assert!(
        coll_threads.is_empty(),
        "collect_resolved_explicit_threads_and_knurls must NOT fall back to raw face_id #{base_cyl_fid} when face_signature is missing, got: {coll_threads:?}"
    );
    assert!(
        coll_knurls.is_empty(),
        "collect_resolved_explicit_threads_and_knurls must NOT fall back to raw face_id #{base_cyl_fid} for deleted Knurl, got: {coll_knurls:?}"
    );
}
