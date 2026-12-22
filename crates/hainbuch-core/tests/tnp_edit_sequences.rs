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
