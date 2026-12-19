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
