//! FeatureWorks Integrity Laboratory (v19.25 — Gate A & Gate B Core Lab).
//!
//! End-to-end verification after real STEP AP242 export (`export_step_ap242`) and re-import
//! (`BrepSolid::import_step_classified`) of:
//! - Gate A: `f64` B-Rep hole topology, void/material connectivity (`SolidClassifier`),
//!   split cylinders, rounded/filleted/conical bottoms, `5 µm` stepped/offset discrimination,
//!   partial cylinders, cross-holes, multi-solid ambiguity, and `250 m / 750 m` large coordinates.
//! - Gate B: Transparent, reversible `FeatureKind::EditRecognizedHole` & `BrepSolid::edit_recognized_hole`
//!   with TNP + `FaceSignature` binding, strict fail-closed pre-/post-op verification (`BRepCheck`,
//!   `solid_count == 1`, `open_shell_count == 0`, analytical `DeltaV`), `.hcad`/`.hcproj` persistence
//!   with preserved original STEP SHA-256, and backward-compatible legacy JSON deserialization.

use hainbuch_core::drawing::sha256_hex;
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::{
    recognize_brep_features, DiagCode, FeatureKind, FeatureWorksReport, HoleClassification,
    PartDocument, RecognizedHole, RecognizedHoleEditKind, RecognizedHoleEditSpec, Severity,
};
use hainbuch_kernel::{BrepSolid, KernelErrorCode, PlaneFrame};
use std::path::PathBuf;

fn temp_file(tag: &str, ext: &str) -> PathBuf {
    std::env::temp_dir().join(format!(
        "hainbuch_fw_v1925_{}_{}.{}",
        std::process::id(),
        tag,
        ext
    ))
}

fn step_roundtrip(solid: &BrepSolid, tag: &str) -> BrepSolid {
    let p = temp_file(tag, "step");
    solid.export_step_ap242(&p).expect("export_step_ap242");
    let (reimp, cls) = BrepSolid::import_step_classified(&p).expect("import_step_classified");
    let _ = std::fs::remove_file(&p);
    assert_eq!(cls.solid_count, 1, "{tag}: expected 1 solid after STEP");
    assert!(
        reimp.validate_geometry_report().is_valid,
        "{tag}: re-imported STEP must be B-Rep valid"
    );
    reimp
}

fn make_sphere_r5_at(cx: f64, cy: f64, cz: f64) -> BrepSolid {
    let brep = "\
DBRep_DrawableShape

CASCADE Topology V1, (c) Matra-Datavision
Locations 0
Curve2ds 4
1 0 0 0 1
1 0 1.5707963267948966 1 0
1 0 -1.5707963267948966 1 0
1 6.283185307179586 0 0 1
Curves 1
2 0 0 0 0 -1 0 1 0 0 0 0 1 5
Polygon3D 0
PolygonOnTriangulations 0
Surfaces 1
4 0 0 0 0 0 1 1 0 0 0 1 0 5
Triangulations 0

TShapes 9
Ve
1e-07
0 0 5
0 0

0101101
*
Ve
1e-07
0 0 -5
0 0

0101101
*
Ed
 1e-07 1 1 0
1  1 0 -1.5707963267948966 1.5707963267948966
3  4 1 1 0 -1.5707963267948966 1.5707963267948966
0

0101000
+8 0 -9 0 *
Ed
 1e-07 1 1 1
2  2 1 0 0 6.283185307179586
0

0101000
+9 0 -9 0 *
Ed
 1e-07 1 1 1
2  3 1 0 0 6.283185307179586
0

0101000
+8 0 -8 0 *
Wi

0101100
+5 0 +7 0 -6 0 -7 0 *
Fa
0  1e-07 1 0

0101000
+4 0 *
Sh

0101100
+3 0 *
So

0100000
+2 0 *

+1 0
";
    let p = temp_file(&format!("sph_{:.0}_{:.0}_{:.0}", cx, cy, cz), "brep");
    std::fs::write(&p, brep).expect("write sphere brep");
    let s = BrepSolid::import_brep(&p).expect("import sphere brep");
    let _ = std::fs::remove_file(&p);
    s.transformed([cx, cy, cz], [0.0; 3])
        .expect("translate sphere")
}

fn build_a1_block_21mm() -> BrepSolid {
    let blk = BrepSolid::make_box([40.0, 21.0, 40.0], [-20.0, 0.0, -20.0]).expect("a1 blk");
    let c1 = BrepSolid::make_cylinder(5.0, 11.0, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).expect("c1");
    let c2 = BrepSolid::make_cylinder(5.0, 11.0, [0.0, 11.0, 0.0], [0.0, 1.0, 0.0]).expect("c2");
    blk.cut(&c1).expect("cut1").cut(&c2).expect("cut2")
}

fn build_a2_block_20mm() -> BrepSolid {
    let blk = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("a2 blk");
    let c1 = BrepSolid::make_cylinder(5.0, 10.4, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).expect("c1");
    let c2 = BrepSolid::make_cylinder(5.0, 10.6, [0.0, 10.4, 0.0], [0.0, 1.0, 0.0]).expect("c2");
    blk.cut(&c1).expect("cut1").cut(&c2).expect("cut2")
}

fn dist3(a: [f64; 3], b: [f64; 3]) -> f64 {
    ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

fn recognize(solid: &BrepSolid) -> FeatureWorksReport {
    let mesh = solid.tessellate(0.2, 0.25);
    recognize_brep_features(solid, &mesh, &[])
}

// =============================================================================
// GATE A TESTS (EXACT f64 B-REP TOPOLOGY & VOID/MATERIAL CONNECTIVITY)
// =============================================================================

#[test]
fn gate_a1_21mm_block_two_opposing_blind_holes_1mm_web() {
    let a1 = step_roundtrip(&build_a1_block_21mm(), "gate_a1");
    let mp = a1.mass_properties();
    let expected_vol = 40.0 * 21.0 * 40.0 - 2.0 * std::f64::consts::PI * 25.0 * 10.0;
    assert!((mp.volume_mm3 - expected_vol).abs() < 1e-3);

    let rep = recognize(&a1);
    assert!(rep.geometry_audit.is_valid);
    assert_eq!(
        rep.holes.len(),
        2,
        "A1 must recognize 2 separate blind holes, got holes={:?} uncertain={:?}",
        rep.holes,
        rep.uncertain_holes
    );
    assert!(
        rep.uncertain_holes.is_empty(),
        "A1 must have 0 uncertain holes, got {:?}",
        rep.uncertain_holes
    );

    let h_bot = rep
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .expect("bottom-entry blind hole at Y=0");
    let h_top = rep
        .holes
        .iter()
        .find(|h| (h.entry_point_f64[1] - 21.0).abs() < 0.1)
        .expect("top-entry blind hole at Y=21");

    for (name, h, exp_entry, exp_bottom, exp_dir) in [
        (
            "Hole1(Y=0..10)",
            h_bot,
            [0.0, 0.0, 0.0],
            [0.0, 10.0, 0.0],
            [0.0, 1.0, 0.0],
        ),
        (
            "Hole2(Y=21..11)",
            h_top,
            [0.0, 21.0, 0.0],
            [0.0, 11.0, 0.0],
            [0.0, -1.0, 0.0],
        ),
    ] {
        assert_eq!(h.classification, HoleClassification::BlindFlat, "{name}");
        assert!(!h.is_through, "{name}");
        assert!(
            h.editable,
            "{name}: must be editable, reason={:?}",
            h.edit_blocked_reason
        );
        assert!(h.edit_blocked_reason.is_none(), "{name}");
        assert!(
            (h.diameter_mm - 10.0).abs() < 1e-4,
            "{name}: D={}",
            h.diameter_mm
        );
        assert!(
            (h.depth_mm - 10.0).abs() < 1e-4,
            "{name}: depth={}",
            h.depth_mm
        );
        assert!(
            (h.cyl_depth_mm - 10.0).abs() < 1e-4,
            "{name}: cyl_depth={}",
            h.cyl_depth_mm
        );
        assert!(
            dist3(h.entry_point_f64, exp_entry) < 1e-4,
            "{name}: entry={:?}",
            h.entry_point_f64
        );
        assert!(
            dist3(h.bottom_point_f64, exp_bottom) < 1e-4,
            "{name}: bottom={:?}",
            h.bottom_point_f64
        );
        assert!(
            dist3(h.axis_dir, exp_dir) < 1e-5,
            "{name}: dir={:?}",
            h.axis_dir
        );
        assert!(h.coverage_deg >= 359.0, "{name}: cov={}", h.coverage_deg);
        assert_eq!(h.solid_index, 0, "{name}");
        assert_eq!(h.solid_count, 1, "{name}");
        assert_eq!(h.wall_face_ids.len(), 1, "{name}");
        assert_eq!(h.bottom_face_ids.len(), 1, "{name}");
        assert_eq!(h.all_face_ids.len(), 2, "{name}");
        let rw = h.remaining_wall_mm.expect("remaining_wall_mm");
        assert!((rw - 1.0).abs() < 1e-4, "{name}: remaining_wall={rw}");
    }
    assert_ne!(h_bot.wall_face_ids, h_top.wall_face_ids);
    assert_ne!(h_bot.bottom_face_ids, h_top.bottom_face_ids);
}

#[test]
fn gate_a2_20mm_block_asymmetric_opposing_blind_holes_1mm_web() {
    let a2 = step_roundtrip(&build_a2_block_20mm(), "gate_a2");
    let rep = recognize(&a2);
    assert_eq!(
        rep.holes.len(),
        2,
        "A2 must recognize 2 separate blind holes: {:?}",
        rep.holes
    );
    assert!(rep.uncertain_holes.is_empty());

    let h1 = rep
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .expect("hole 1 at Y=0");
    let h2 = rep
        .holes
        .iter()
        .find(|h| (h.entry_point_f64[1] - 20.0).abs() < 0.1)
        .expect("hole 2 at Y=20");

    assert_eq!(h1.classification, HoleClassification::BlindFlat);
    assert_eq!(h2.classification, HoleClassification::BlindFlat);
    assert!(h1.editable && h2.editable);
    assert!((h1.depth_mm - 9.4).abs() < 1e-4, "h1 depth={}", h1.depth_mm);
    assert!((h2.depth_mm - 9.6).abs() < 1e-4, "h2 depth={}", h2.depth_mm);
    assert!((h1.remaining_wall_mm.unwrap() - 1.0).abs() < 1e-4);
    assert!((h2.remaining_wall_mm.unwrap() - 1.0).abs() < 1e-4);
    assert!(dist3(h1.bottom_point_f64, [0.0, 9.4, 0.0]) < 1e-4);
    assert!(dist3(h2.bottom_point_f64, [0.0, 10.4, 0.0]) < 1e-4);
}

#[test]
fn gate_a3_rounded_sphere_filleted_and_conical_blind_holes() {
    // A3a: Hemispherical rounded-bottom blind hole (GeomAbs_Sphere, cyl=10, apex=15, remaining=10)
    let blk = BrepSolid::make_box([40.0, 25.0, 40.0], [-20.0, 0.0, -20.0]).expect("blk");
    let cyl = BrepSolid::make_cylinder(5.0, 11.0, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
    let sph = make_sphere_r5_at(0.0, 10.0, 0.0);
    let a3a = step_roundtrip(
        &blk.cut(&cyl.fuse(&sph).expect("fuse")).expect("cut"),
        "gate_a3a",
    );
    let rep_a3a = recognize(&a3a);
    assert_eq!(rep_a3a.holes.len(), 1, "A3a holes={:?}", rep_a3a.holes);
    assert!(rep_a3a.uncertain_holes.is_empty());
    let ha = &rep_a3a.holes[0];
    assert_eq!(ha.classification, HoleClassification::BlindRoundedSphere);
    assert!(!ha.is_through);
    assert!(!ha.editable);
    assert!(
        ha.edit_blocked_reason
            .as_deref()
            .is_some_and(|r| r.contains("E_UNSUPPORTED")),
        "reason={:?}",
        ha.edit_blocked_reason
    );
    assert!(
        (ha.cyl_depth_mm - 10.0).abs() < 1e-4,
        "cyl_depth={}",
        ha.cyl_depth_mm
    );
    assert!(
        (ha.depth_mm - 15.0).abs() < 1e-4,
        "depth_to_apex={}",
        ha.depth_mm
    );
    assert!((ha.remaining_wall_mm.unwrap() - 10.0).abs() < 1e-4);
    assert!(dist3(ha.bottom_point_f64, [0.0, 15.0, 0.0]) < 1e-4);
    assert!(!ha.bottom_face_ids.is_empty());

    // A3b: Filleted flat-bottom blind hole (GeomAbs_Torus R1.5 + planar floor at Y=10)
    let cut_b = blk.cut(&cyl).expect("cut_b");
    let m_b = cut_b.tessellate(0.2, 0.25);
    let bot_edge = m_b
        .edges
        .iter()
        .find(|e| e.is_circular && (e.midpoint[1] - 10.0).abs() < 0.2)
        .expect("bottom circular edge")
        .id;
    let a3b = step_roundtrip(&cut_b.fillet(&[bot_edge], 1.5).expect("fillet"), "gate_a3b");
    let rep_a3b = recognize(&a3b);
    assert_eq!(rep_a3b.holes.len(), 1, "A3b holes={:?}", rep_a3b.holes);
    assert!(rep_a3b.uncertain_holes.is_empty());
    let hb = &rep_a3b.holes[0];
    assert_eq!(hb.classification, HoleClassification::BlindFilletedFlat);
    assert!(!hb.is_through);
    assert!(!hb.editable);
    assert!(hb
        .edit_blocked_reason
        .as_deref()
        .is_some_and(|r| r.contains("E_UNSUPPORTED")));
    assert!(
        (hb.cyl_depth_mm - 8.5).abs() < 1e-4,
        "cyl_depth={}",
        hb.cyl_depth_mm
    );
    assert!(
        (hb.depth_mm - 10.0).abs() < 1e-4,
        "total_depth={}",
        hb.depth_mm
    );
    assert!((hb.remaining_wall_mm.unwrap() - 15.0).abs() < 1e-4);
    assert!(
        hb.bottom_face_ids.len() >= 2,
        "torus + floor expected: {:?}",
        hb.bottom_face_ids
    );

    // A3c: Conical drill-point blind hole (118° cone tip, cyl=10, apex≈13.0043)
    let tip_h = 5.0 / (59.0_f64.to_radians()).tan();
    let cone_tool = BrepSolid::revolve_polygon(
        PlaneFrame::front(),
        &[[0.0, 9.5], [5.0, 9.5], [5.0, 10.0], [0.0, 10.0 + tip_h]],
        [0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        360.0,
    )
    .expect("cone tool");
    let a3c = step_roundtrip(
        &blk.cut(&cyl.fuse(&cone_tool).expect("fuse cone"))
            .expect("cut cone"),
        "gate_a3c",
    );
    let rep_a3c = recognize(&a3c);
    assert_eq!(rep_a3c.holes.len(), 1, "A3c holes={:?}", rep_a3c.holes);
    let hc = &rep_a3c.holes[0];
    assert_eq!(hc.classification, HoleClassification::BlindConical);
    assert!(!hc.is_through);
    assert!(!hc.editable);
    assert!((hc.cyl_depth_mm - 10.0).abs() < 1e-3);
    assert!((hc.depth_mm - (10.0 + tip_h)).abs() < 1e-3);
    assert!((hc.remaining_wall_mm.unwrap() - (25.0 - 10.0 - tip_h)).abs() < 1e-3);
}

#[test]
fn gate_a4_split_cylindrical_through_bores_circumferential_and_axial() {
    let blk = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("blk");
    let cyl = BrepSolid::make_cylinder(5.0, 24.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
    let base = blk.cut(&cyl).expect("cut");
    let cyl_fid = base
        .tessellate(0.2, 0.25)
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal)
        .expect("cyl face")
        .id;

    // A4a: 2x 180-deg circumferentially split through-bore
    let a4a = step_roundtrip(
        &base
            .split_face(cyl_fid, &PlaneFrame::right())
            .expect("split 180"),
        "gate_a4a",
    );
    let rep_a4a = recognize(&a4a);
    assert_eq!(
        rep_a4a.holes.len(),
        1,
        "A4a must roll up into 1 hole: {:?}",
        rep_a4a.holes
    );
    assert!(rep_a4a.uncertain_holes.is_empty());
    let h4a = &rep_a4a.holes[0];
    assert_eq!(h4a.classification, HoleClassification::Through);
    assert!(h4a.is_through && h4a.editable);
    assert_eq!(
        h4a.wall_face_ids.len(),
        2,
        "must contain both 180-deg wall faces"
    );
    assert!(h4a.bottom_face_ids.is_empty());
    assert!((h4a.diameter_mm - 10.0).abs() < 1e-4);
    assert!((h4a.depth_mm - 20.0).abs() < 1e-4);
    assert!(h4a.coverage_deg >= 359.0);

    // A4b: Axially split through-bore (Y=0..10 + Y=10..20)
    let a4b = step_roundtrip(
        &base
            .split_face(cyl_fid, &PlaneFrame::top().offset(10.0))
            .expect("split axial"),
        "gate_a4b",
    );
    let rep_a4b = recognize(&a4b);
    assert_eq!(
        rep_a4b.holes.len(),
        1,
        "A4b must roll up into 1 hole: {:?}",
        rep_a4b.holes
    );
    assert!(rep_a4b.uncertain_holes.is_empty());
    let h4b = &rep_a4b.holes[0];
    assert_eq!(h4b.classification, HoleClassification::Through);
    assert!(h4b.is_through && h4b.editable);
    assert_eq!(
        h4b.wall_face_ids.len(),
        2,
        "must contain both axial wall halves"
    );
    assert!((h4b.diameter_mm - 10.0).abs() < 1e-4);
    assert!((h4b.depth_mm - 20.0).abs() < 1e-4);
    assert!(h4b.coverage_deg >= 359.0);
}

#[test]
fn gate_a5_stepped_5um_offset_partial_cross_and_large_coords_750m() {
    let blk20 = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("blk20");

    // A5a-1: 5 um radial stepped coaxial bore (Ø10.000 + Ø10.010) -> 2 Uncertain, 0 certified holes!
    let c1 = BrepSolid::make_cylinder(5.000, 11.0, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).expect("c1");
    let c2 = BrepSolid::make_cylinder(5.005, 11.0, [0.0, 10.0, 0.0], [0.0, 1.0, 0.0]).expect("c2");
    let a5a1 = step_roundtrip(&blk20.cut(&c1).unwrap().cut(&c2).unwrap(), "gate_a5a1");
    let r5a1 = recognize(&a5a1);
    assert!(
        r5a1.holes.is_empty(),
        "5um stepped bore must NOT be in holes: {:?}",
        r5a1.holes
    );
    assert_eq!(
        r5a1.uncertain_holes.len(),
        2,
        "5um stepped bore must yield 2 uncertain: {:?}",
        r5a1.uncertain_holes
    );
    assert!(r5a1.uncertain_holes.iter().all(|h| !h.editable
        && !h.is_through
        && h.classification == HoleClassification::Uncertain));

    // A5a-diam5um: 5 um diameter stepped coaxial bore (Ø10.000 + Ø10.005) -> 2 Uncertain!
    let cd2 =
        BrepSolid::make_cylinder(5.0025, 11.0, [0.0, 10.0, 0.0], [0.0, 1.0, 0.0]).expect("cd2");
    let a5ad = step_roundtrip(&blk20.cut(&c1).unwrap().cut(&cd2).unwrap(), "gate_a5ad");
    let r5ad = recognize(&a5ad);
    assert!(
        r5ad.holes.is_empty(),
        "5um dia step must NOT merge: {:?}",
        r5ad.holes
    );
    assert_eq!(r5ad.uncertain_holes.len(), 2);

    // A5a-2: Classic counterbore (Ø10 through + Ø16x6) -> 2 Uncertain, 0 certified holes!
    let cb1 = BrepSolid::make_cylinder(5.0, 24.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).expect("cb1");
    let cb2 = BrepSolid::make_cylinder(8.0, 7.0, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).expect("cb2");
    let a5cb = step_roundtrip(&blk20.cut(&cb1).unwrap().cut(&cb2).unwrap(), "gate_a5cb");
    let r5cb = recognize(&a5cb);
    assert!(
        r5cb.holes.is_empty(),
        "counterbore must be uncertain: {:?}",
        r5cb.holes
    );
    assert_eq!(r5cb.uncertain_holes.len(), 2);

    // A5b-1: 5 um axis-offset adjacent bores (x=0 vs x=0.005) -> 2 Uncertain, NEVER merged!
    let off2 =
        BrepSolid::make_cylinder(5.0, 11.0, [0.005, 10.0, 0.0], [0.0, 1.0, 0.0]).expect("off2");
    let a5b1 = step_roundtrip(&blk20.cut(&c1).unwrap().cut(&off2).unwrap(), "gate_a5b1");
    let r5b1 = recognize(&a5b1);
    assert!(
        r5b1.holes.is_empty(),
        "5um offset bore must NOT merge: {:?}",
        r5b1.holes
    );
    assert_eq!(r5b1.uncertain_holes.len(), 2);

    // A5b-2: 5 um material web between 2 opposing blind holes (20.005 mm block) -> 2 BlindFlat!
    let blk_5um = BrepSolid::make_box([40.0, 20.005, 40.0], [-20.0, 0.0, -20.0]).expect("blk5um");
    let cw2 =
        BrepSolid::make_cylinder(5.0, 11.0, [0.0, 10.005, 0.0], [0.0, 1.0, 0.0]).expect("cw2");
    let a5b2 = step_roundtrip(&blk_5um.cut(&c1).unwrap().cut(&cw2).unwrap(), "gate_a5b2");
    let r5b2 = recognize(&a5b2);
    assert_eq!(
        r5b2.holes.len(),
        2,
        "5um web must stay 2 separate blind holes: {:?}",
        r5b2.holes
    );
    for h in &r5b2.holes {
        assert_eq!(h.classification, HoleClassification::BlindFlat);
        let rw = h.remaining_wall_mm.expect("5um web remaining_wall");
        assert!((rw - 0.005).abs() < 1e-4, "expected 0.005 mm web, got {rw}");
    }

    // A5c: 180-deg partial cylinder notch -> 1 Uncertain, 0 certified holes!
    let notch_c =
        BrepSolid::make_cylinder(5.0, 24.0, [20.0, -2.0, 0.0], [0.0, 1.0, 0.0]).expect("notch");
    let a5c = step_roundtrip(&blk20.cut(&notch_c).unwrap(), "gate_a5c");
    let r5c = recognize(&a5c);
    assert!(
        r5c.holes.is_empty(),
        "180-deg notch must NEVER be Through: {:?}",
        r5c.holes
    );
    assert_eq!(r5c.uncertain_holes.len(), 1);
    assert!((r5c.uncertain_holes[0].coverage_deg - 180.0).abs() < 2.0);
    assert!(!r5c.uncertain_holes[0].editable);

    // A5c-cross: Cross-drilled intersecting hole -> Uncertain!
    let cross_c =
        BrepSolid::make_cylinder(3.0, 44.0, [-22.0, 10.0, 0.0], [1.0, 0.0, 0.0]).expect("cross");
    let a5x = step_roundtrip(&blk20.cut(&cb1).unwrap().cut(&cross_c).unwrap(), "gate_a5x");
    let r5x = recognize(&a5x);
    assert!(
        r5x.holes.is_empty(),
        "cross-drilled bores must be Uncertain: {:?}",
        r5x.holes
    );
    assert!(!r5x.uncertain_holes.is_empty());

    // A5d-250m: A1 translated +250,000 mm -> 2 BlindFlat with 0 f32 drift!
    let a1_250 = step_roundtrip(
        &build_a1_block_21mm()
            .transformed([250_000.0, 250_000.0, 250_000.0], [0.0; 3])
            .expect("shift 250m"),
        "gate_a5d_250m",
    );
    let r250 = recognize(&a1_250);
    assert_eq!(r250.holes.len(), 2);
    assert!(r250
        .holes
        .iter()
        .all(|h| h.classification == HoleClassification::BlindFlat && h.editable));

    // A5d-750m-frac: A2 (9.4/9.6) translated +[750_000.013, 750_000.027, 750_000.019] -> 0 f32 quantization drift!
    let shift = [750_000.013, 750_000.027, 750_000.019];
    let a2_750 = step_roundtrip(
        &build_a2_block_20mm()
            .transformed(shift, [0.0; 3])
            .expect("shift 750m"),
        "gate_a5d_750m_frac",
    );
    let r750 = recognize(&a2_750);
    assert_eq!(r750.holes.len(), 2, "A5d-750m-frac holes={:?}", r750.holes);
    assert!(r750.uncertain_holes.is_empty());
    let h750_1 = r750
        .holes
        .iter()
        .find(|h| (h.entry_point_f64[1] - shift[1]).abs() < 0.1)
        .expect("750m hole 1");
    let h750_2 = r750
        .holes
        .iter()
        .find(|h| (h.entry_point_f64[1] - (shift[1] + 20.0)).abs() < 0.1)
        .expect("750m hole 2");
    assert!(
        dist3(h750_1.entry_point_f64, shift) < 1e-5,
        "750m entry drift: got {:?}, expected {:?}",
        h750_1.entry_point_f64,
        shift
    );
    assert!(
        dist3(
            h750_1.bottom_point_f64,
            [shift[0], shift[1] + 9.4, shift[2]]
        ) < 1e-5,
        "750m bottom drift: got {:?}",
        h750_1.bottom_point_f64
    );
    assert!(
        (h750_1.depth_mm - 9.4).abs() < 1e-5,
        "depth1={}",
        h750_1.depth_mm
    );
    assert!(
        (h750_2.depth_mm - 9.6).abs() < 1e-5,
        "depth2={}",
        h750_2.depth_mm
    );
    assert!((h750_1.remaining_wall_mm.unwrap() - 1.0).abs() < 1e-5);
    assert!((h750_2.remaining_wall_mm.unwrap() - 1.0).abs() < 1e-5);
}

// =============================================================================
// GATE B TESTS (TRANSPARENT REVERSIBLE HOLE EDITING & STRICT FAIL-CLOSED)
// =============================================================================

#[test]
fn gate_b_a_21mm_step_block_shallow_depth_edit_and_reversibility() {
    let step_path = temp_file("gate_ba_21mm", "step");
    build_a1_block_21mm()
        .export_step_ap242(&step_path)
        .expect("export step");

    let mut doc = PartDocument::empty("GateBa_21mm");
    doc.push_feature(
        "ImportSTEP",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let base_out = doc.rebuild(0.2);
    assert!(!base_out.has_errors(), "{:?}", base_out.diagnostics);
    let base_solid = base_out.solid.as_ref().expect("base solid");
    let vol_before = base_out.mass_props.volume_mm3;

    let base_rep = recognize_brep_features(base_solid, &base_out.mesh, &[]);
    assert_eq!(base_rep.holes.len(), 2);
    let hole1 = base_rep
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .expect("hole 1")
        .clone();

    // Edit Hole 1 depth 10 -> 9 mm via transparent EditRecognizedHole + TNP binding!
    let edit_id = doc.add_edit_recognized_hole(
        "Bohrung1_Tiefe_9mm",
        &hole1,
        RecognizedHoleEditKind::DepthOnly,
        None,
        Some(9.0),
        Some(&base_out.mesh),
    );
    doc.auto_bind_tnp_for_feature(edit_id, &base_out.tnp_registry);
    assert_eq!(
        doc.tnp_face_refs.get(&edit_id).map(Vec::len),
        Some(2),
        "must bind wall + bottom TNP face keys"
    );

    let edit_out = doc.rebuild(0.2);
    assert!(
        !edit_out.has_errors(),
        "Gate B(a) rebuild errors: {:?}",
        edit_out.diagnostics
    );
    let edited_solid = edit_out.solid.as_ref().expect("edited solid");
    let audit = edited_solid.validate_geometry_report();
    assert!(audit.is_valid && audit.solid_count == 1 && audit.open_shell_count == 0);
    assert!(
        edit_out
            .tnp_registry
            .completeness_issues(edit_out.mesh.faces.len(), Some(&edit_out.mesh))
            .is_empty(),
        "TNP completeness must hold after EditRecognizedHole"
    );

    let expected_dv = std::f64::consts::PI * 25.0 * 1.0;
    let actual_dv = edit_out.mass_props.volume_mm3 - vol_before;
    assert!(
        (actual_dv - expected_dv).abs() < 1e-3,
        "Gate B(a) DeltaV mismatch: actual={actual_dv:.6}, expected={expected_dv:.6}"
    );

    let post_rep = recognize_brep_features(edited_solid, &edit_out.mesh, &[]);
    assert_eq!(post_rep.holes.len(), 2);
    let p1 = post_rep
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .expect("post hole 1");
    let p2 = post_rep
        .holes
        .iter()
        .find(|h| (h.entry_point_f64[1] - 21.0).abs() < 0.1)
        .expect("post hole 2");
    assert!((p1.depth_mm - 9.0).abs() < 1e-4, "p1 depth={}", p1.depth_mm);
    assert!((p1.diameter_mm - 10.0).abs() < 1e-4);
    assert!((p1.remaining_wall_mm.unwrap() - 2.0).abs() < 1e-4);
    assert!(
        (p2.depth_mm - 10.0).abs() < 1e-4,
        "Hole 2 MUST remain 10.0 mm, got {}",
        p2.depth_mm
    );
    assert!((p2.diameter_mm - 10.0).abs() < 1e-4);
    assert!((p2.remaining_wall_mm.unwrap() - 2.0).abs() < 1e-4);
    assert!(dist3(p2.bottom_point_f64, [0.0, 11.0, 0.0]) < 1e-4);

    // Reversibility: suppress EditRecognizedHole -> exact original geometry restored!
    doc.set_feature_suppressed_checked(edit_id, true)
        .expect("suppress edit");
    let sup_out = doc.rebuild(0.2);
    assert!(!sup_out.has_errors());
    assert!((sup_out.mass_props.volume_mm3 - vol_before).abs() < 1e-4);

    // Unsuppress -> exact edited geometry restored!
    doc.set_feature_suppressed_checked(edit_id, false)
        .expect("unsuppress edit");
    let unsup_out = doc.rebuild(0.2);
    assert!(!unsup_out.has_errors());
    assert!(((unsup_out.mass_props.volume_mm3 - vol_before) - expected_dv).abs() < 1e-3);

    let _ = std::fs::remove_file(&step_path);
}

#[test]
fn gate_b_b_20mm_step_block_diameter_enlarge_and_chained_independent_edit() {
    let step_path = temp_file("gate_bb_20mm", "step");
    build_a2_block_20mm()
        .export_step_ap242(&step_path)
        .expect("export step");

    let mut doc = PartDocument::empty("GateBb_20mm");
    doc.push_feature(
        "ImportSTEP",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let base_out = doc.rebuild(0.2);
    let vol_0 = base_out.mass_props.volume_mm3;
    let base_rep = recognize_brep_features(base_out.solid.as_ref().unwrap(), &base_out.mesh, &[]);
    assert_eq!(base_rep.holes.len(), 2);
    let h1 = base_rep
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .expect("h1")
        .clone();

    // Edit Hole 1: Ø10 -> Ø11 mm (independent of Hole 2!)
    let edit1_id = doc.add_edit_recognized_hole(
        "Bohrung1_D11",
        &h1,
        RecognizedHoleEditKind::DiameterOnly,
        Some(11.0),
        None,
        Some(&base_out.mesh),
    );
    doc.auto_bind_tnp_for_feature(edit1_id, &base_out.tnp_registry);

    let out1 = doc.rebuild(0.2);
    assert!(!out1.has_errors(), "{:?}", out1.diagnostics);
    let dv1_exp = std::f64::consts::PI * (5.0_f64.powi(2) - 5.5_f64.powi(2)) * 9.4;
    let dv1_act = out1.mass_props.volume_mm3 - vol_0;
    assert!(
        (dv1_act - dv1_exp).abs() < 1e-2,
        "Gate B(b) DeltaV mismatch: actual={dv1_act:.6}, expected={dv1_exp:.6}"
    );
    let rep1 = recognize_brep_features(out1.solid.as_ref().unwrap(), &out1.mesh, &[]);
    assert_eq!(rep1.holes.len(), 2);
    let r1_h1 = rep1
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .unwrap();
    let r1_h2 = rep1
        .holes
        .iter()
        .find(|h| (h.entry_point_f64[1] - 20.0).abs() < 0.1)
        .unwrap();
    assert!((r1_h1.diameter_mm - 11.0).abs() < 1e-4);
    assert!((r1_h1.depth_mm - 9.4).abs() < 1e-4);
    assert!((r1_h1.remaining_wall_mm.unwrap() - 1.0).abs() < 1e-4);
    assert!(
        (r1_h2.diameter_mm - 10.0).abs() < 1e-4,
        "Hole 2 must stay Ø10.000"
    );
    assert!((r1_h2.depth_mm - 9.6).abs() < 1e-4);
    assert!((r1_h2.remaining_wall_mm.unwrap() - 1.0).abs() < 1e-4);
    assert!(dist3(r1_h2.bottom_point_f64, [0.0, 10.4, 0.0]) < 1e-4);

    // Chained edit: now edit Hole 2 depth 9.6 -> 8.6 mm using live post-edit1 TNP!
    let edit2_id = doc.add_edit_recognized_hole(
        "Bohrung2_Tiefe_8_6",
        r1_h2,
        RecognizedHoleEditKind::DepthOnly,
        None,
        Some(8.6),
        Some(&out1.mesh),
    );
    doc.auto_bind_tnp_for_feature(edit2_id, &out1.tnp_registry);

    let out2 = doc.rebuild(0.2);
    assert!(!out2.has_errors(), "{:?}", out2.diagnostics);
    let dv2_exp = std::f64::consts::PI * 25.0 * 1.0;
    assert!(((out2.mass_props.volume_mm3 - out1.mass_props.volume_mm3) - dv2_exp).abs() < 1e-2);
    let rep2 = recognize_brep_features(out2.solid.as_ref().unwrap(), &out2.mesh, &[]);
    assert_eq!(rep2.holes.len(), 2);
    let r2_h1 = rep2
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .unwrap();
    let r2_h2 = rep2
        .holes
        .iter()
        .find(|h| (h.entry_point_f64[1] - 20.0).abs() < 0.1)
        .unwrap();
    assert!((r2_h1.diameter_mm - 11.0).abs() < 1e-4 && (r2_h1.depth_mm - 9.4).abs() < 1e-4);
    assert!((r2_h2.diameter_mm - 10.0).abs() < 1e-4 && (r2_h2.depth_mm - 8.6).abs() < 1e-4);
    assert!((r2_h1.remaining_wall_mm.unwrap() - 2.0).abs() < 1e-4);
    assert!((r2_h2.remaining_wall_mm.unwrap() - 2.0).abs() < 1e-4);

    let _ = std::fs::remove_file(&step_path);
}

#[test]
fn gate_b_c_deeper_narrower_combined_split_through_and_750m_edits() {
    let a1 = step_roundtrip(&build_a1_block_21mm(), "gate_bc_a1");
    let holes_a1 = a1.analyze_holes_f64();
    let h1 = holes_a1
        .iter()
        .find(|h| h.entry_point[1].abs() < 0.1)
        .unwrap();

    // 1. Deeper blind hole: 10.0 -> 10.5 mm (0.5 mm web remaining)
    let (deeper, res_deep) = a1
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::BlindFlat,
            wall_face_ids: h1.wall_face_ids.clone(),
            bottom_face_ids: h1.bottom_face_ids.clone(),
            expected_entry_point: h1.entry_point,
            expected_axis_dir: h1.axis_dir,
            expected_diameter_mm: h1.diameter_mm,
            expected_depth_mm: h1.depth_mm,
            edit_kind: RecognizedHoleEditKind::DepthOnly,
            target_diameter_mm: None,
            target_depth_mm: Some(10.5),
        })
        .expect("deeper 10->10.5");
    assert!((res_deep.actual_delta_volume_mm3 - (-std::f64::consts::PI * 25.0 * 0.5)).abs() < 1e-2);
    let deep_holes = deeper.analyze_holes_f64();
    assert_eq!(deep_holes.len(), 2);
    let dh1 = deep_holes
        .iter()
        .find(|h| h.entry_point[1].abs() < 0.1)
        .unwrap();
    let dh2 = deep_holes
        .iter()
        .find(|h| (h.entry_point[1] - 21.0).abs() < 0.1)
        .unwrap();
    assert!(
        (dh1.depth_mm - 10.5).abs() < 1e-4 && (dh1.remaining_wall_mm.unwrap() - 0.5).abs() < 1e-4
    );
    assert!((dh2.depth_mm - 10.0).abs() < 1e-4);

    // 2. Narrower blind hole: Ø10 -> Ø8 mm
    let (narrow, res_nar) = a1
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::BlindFlat,
            wall_face_ids: h1.wall_face_ids.clone(),
            bottom_face_ids: h1.bottom_face_ids.clone(),
            expected_entry_point: h1.entry_point,
            expected_axis_dir: h1.axis_dir,
            expected_diameter_mm: h1.diameter_mm,
            expected_depth_mm: h1.depth_mm,
            edit_kind: RecognizedHoleEditKind::DiameterOnly,
            target_diameter_mm: Some(8.0),
            target_depth_mm: None,
        })
        .expect("narrower Ø10->Ø8");
    assert!((res_nar.actual_delta_volume_mm3 - (std::f64::consts::PI * 9.0 * 10.0)).abs() < 1e-2);
    let nh = narrow.analyze_holes_f64();
    assert_eq!(nh.len(), 2);
    let nh1 = nh.iter().find(|h| h.entry_point[1].abs() < 0.1).unwrap();
    let nh2 = nh
        .iter()
        .find(|h| (h.entry_point[1] - 21.0).abs() < 0.1)
        .unwrap();
    assert!((nh1.diameter_mm - 8.0).abs() < 1e-4 && (nh1.depth_mm - 10.0).abs() < 1e-4);
    assert!((nh2.diameter_mm - 10.0).abs() < 1e-4 && (nh2.depth_mm - 10.0).abs() < 1e-4);

    // 3. Simultaneous DiameterAndDepth: Ø10x10 -> Ø12x8.5 AND Ø10x10 -> Ø8x10.5
    let (_comb1, res_c1) = a1
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::BlindFlat,
            wall_face_ids: h1.wall_face_ids.clone(),
            bottom_face_ids: h1.bottom_face_ids.clone(),
            expected_entry_point: h1.entry_point,
            expected_axis_dir: h1.axis_dir,
            expected_diameter_mm: h1.diameter_mm,
            expected_depth_mm: h1.depth_mm,
            edit_kind: RecognizedHoleEditKind::DiameterAndDepth,
            target_diameter_mm: Some(12.0),
            target_depth_mm: Some(8.5),
        })
        .expect("combined Ø12x8.5");
    assert!(
        (res_c1.actual_delta_volume_mm3 - std::f64::consts::PI * (25.0 * 10.0 - 36.0 * 8.5)).abs()
            < 1e-2
    );

    let (_comb2, res_c2) = a1
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::BlindFlat,
            wall_face_ids: h1.wall_face_ids.clone(),
            bottom_face_ids: h1.bottom_face_ids.clone(),
            expected_entry_point: h1.entry_point,
            expected_axis_dir: h1.axis_dir,
            expected_diameter_mm: h1.diameter_mm,
            expected_depth_mm: h1.depth_mm,
            edit_kind: RecognizedHoleEditKind::DiameterAndDepth,
            target_diameter_mm: Some(8.0),
            target_depth_mm: Some(10.5),
        })
        .expect("combined Ø8x10.5");
    assert!(
        (res_c2.actual_delta_volume_mm3 - std::f64::consts::PI * (25.0 * 10.0 - 16.0 * 10.5)).abs()
            < 1e-2
    );

    // 4. Split through-bore (2x 180 deg) enlarge Ø10->Ø12 and shrink Ø10->Ø8
    let blk = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("blk");
    let cyl = BrepSolid::make_cylinder(5.0, 24.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
    let base_th = blk.cut(&cyl).expect("cut");
    let cfid = base_th
        .tessellate(0.2, 0.25)
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal)
        .unwrap()
        .id;
    let split_th = step_roundtrip(
        &base_th.split_face(cfid, &PlaneFrame::right()).unwrap(),
        "gate_bc_split_th",
    );
    let sth = &split_th.analyze_holes_f64()[0];
    assert_eq!(sth.wall_face_ids.len(), 2);

    let (th_big, res_th_big) = split_th
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::Through,
            wall_face_ids: sth.wall_face_ids.clone(),
            bottom_face_ids: Vec::new(),
            expected_entry_point: sth.entry_point,
            expected_axis_dir: sth.axis_dir,
            expected_diameter_mm: sth.diameter_mm,
            expected_depth_mm: sth.depth_mm,
            edit_kind: RecognizedHoleEditKind::DiameterOnly,
            target_diameter_mm: Some(12.0),
            target_depth_mm: None,
        })
        .expect("split through Ø10->Ø12");
    assert!(
        (res_th_big.actual_delta_volume_mm3 - (-std::f64::consts::PI * 11.0 * 20.0)).abs() < 1e-2
    );
    assert!((th_big.analyze_holes_f64()[0].diameter_mm - 12.0).abs() < 1e-4);

    let (th_sm, res_th_sm) = split_th
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::Through,
            wall_face_ids: sth.wall_face_ids.clone(),
            bottom_face_ids: Vec::new(),
            expected_entry_point: sth.entry_point,
            expected_axis_dir: sth.axis_dir,
            expected_diameter_mm: sth.diameter_mm,
            expected_depth_mm: sth.depth_mm,
            edit_kind: RecognizedHoleEditKind::DiameterOnly,
            target_diameter_mm: Some(8.0),
            target_depth_mm: None,
        })
        .expect("split through Ø10->Ø8");
    assert!((res_th_sm.actual_delta_volume_mm3 - (std::f64::consts::PI * 9.0 * 20.0)).abs() < 1e-2);
    assert!((th_sm.analyze_holes_f64()[0].diameter_mm - 8.0).abs() < 1e-4);

    // 5. Large-coordinate (+750,000.013 mm) STEP blind hole edit!
    let shift = [750_000.013, 750_000.027, 750_000.019];
    let a2_750 = step_roundtrip(
        &build_a2_block_20mm().transformed(shift, [0.0; 3]).unwrap(),
        "gate_bc_750m",
    );
    let h750 = a2_750
        .analyze_holes_f64()
        .into_iter()
        .find(|h| (h.entry_point[1] - shift[1]).abs() < 0.1)
        .unwrap();
    let (ed750, res750) = a2_750
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::BlindFlat,
            wall_face_ids: h750.wall_face_ids.clone(),
            bottom_face_ids: h750.bottom_face_ids.clone(),
            expected_entry_point: h750.entry_point,
            expected_axis_dir: h750.axis_dir,
            expected_diameter_mm: h750.diameter_mm,
            expected_depth_mm: h750.depth_mm,
            edit_kind: RecognizedHoleEditKind::DepthOnly,
            target_diameter_mm: None,
            target_depth_mm: Some(8.4),
        })
        .expect("750m blind hole edit");
    assert!((res750.actual_delta_volume_mm3 - (std::f64::consts::PI * 25.0 * 1.0)).abs() < 1e-2);
    let post750 = ed750.analyze_holes_f64();
    let p750_1 = post750
        .iter()
        .find(|h| (h.entry_point[1] - shift[1]).abs() < 0.1)
        .unwrap();
    assert!(
        (p750_1.depth_mm - 8.4).abs() < 1e-4
            && (p750_1.remaining_wall_mm.unwrap() - 2.0).abs() < 1e-4
    );
}

#[test]
fn gate_b_negative_fail_closed_matrix() {
    let a1 = step_roundtrip(&build_a1_block_21mm(), "gate_b_neg_a1");
    let h1 = a1
        .analyze_holes_f64()
        .into_iter()
        .find(|h| h.entry_point[1].abs() < 0.1)
        .unwrap();
    let base_spec = |kind, d, h| RecognizedHoleEditSpec {
        expected_classification: HoleClassification::BlindFlat,
        wall_face_ids: h1.wall_face_ids.clone(),
        bottom_face_ids: h1.bottom_face_ids.clone(),
        expected_entry_point: h1.entry_point,
        expected_axis_dir: h1.axis_dir,
        expected_diameter_mm: h1.diameter_mm,
        expected_depth_mm: h1.depth_mm,
        edit_kind: kind,
        target_diameter_mm: d,
        target_depth_mm: h,
    };

    // 1. Web breakthrough (10 -> 11.0 kissing Hole 2, and 10 -> 11.5 piercing Hole 2)
    assert!(a1
        .edit_recognized_hole(&base_spec(
            RecognizedHoleEditKind::DepthOnly,
            None,
            Some(11.0)
        ))
        .is_err());
    assert!(a1
        .edit_recognized_hole(&base_spec(
            RecognizedHoleEditKind::DepthOnly,
            None,
            Some(11.5)
        ))
        .is_err());

    // 2. Outer wall breakthrough (Ø10 -> Ø42 on 40 mm block)
    assert!(a1
        .edit_recognized_hole(&base_spec(
            RecognizedHoleEditKind::DiameterOnly,
            Some(42.0),
            None
        ))
        .is_err());
    assert!(a1
        .edit_recognized_hole(&base_spec(
            RecognizedHoleEditKind::DiameterOnly,
            Some(39.995),
            None
        ))
        .is_err());

    // 3. Neighbor cavity breakthrough (2 side-by-side holes 14 mm apart, enlarging Hole 1 to Ø20 hits Hole 2!)
    let blk_pair = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).unwrap();
    let n1 = BrepSolid::make_cylinder(5.0, 11.0, [-7.0, -1.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let n2 = BrepSolid::make_cylinder(5.0, 11.0, [7.0, -1.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let pair = step_roundtrip(
        &blk_pair.cut(&n1).unwrap().cut(&n2).unwrap(),
        "gate_b_neg_pair",
    );
    let ph1 = pair
        .analyze_holes_f64()
        .into_iter()
        .find(|h| h.entry_point[0] < 0.0)
        .unwrap();
    assert!(pair
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::BlindFlat,
            wall_face_ids: ph1.wall_face_ids,
            bottom_face_ids: ph1.bottom_face_ids,
            expected_entry_point: ph1.entry_point,
            expected_axis_dir: ph1.axis_dir,
            expected_diameter_mm: ph1.diameter_mm,
            expected_depth_mm: ph1.depth_mm,
            edit_kind: RecognizedHoleEditKind::DiameterOnly,
            target_diameter_mm: Some(20.0),
            target_depth_mm: None,
        })
        .is_err());

    // 4. Multi-solid rejection
    let a1_shifted = build_a1_block_21mm()
        .transformed([100.0, 0.0, 0.0], [0.0; 3])
        .unwrap();
    let multi = build_a1_block_21mm()
        .combine_compound(&a1_shifted)
        .expect("multi-solid");
    let multi_holes = multi.analyze_holes_f64();
    assert!(!multi_holes.is_empty());
    assert!(multi_holes.iter().all(|h| h.solid_count == 2
        && h.classification == HoleClassification::Uncertain
        && !h.editable));
    let mh = &multi_holes[0];
    assert!(multi
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::BlindFlat,
            wall_face_ids: mh.wall_face_ids.clone(),
            bottom_face_ids: mh.bottom_face_ids.clone(),
            expected_entry_point: mh.entry_point,
            expected_axis_dir: mh.axis_dir,
            expected_diameter_mm: mh.diameter_mm,
            expected_depth_mm: mh.depth_mm,
            edit_kind: RecognizedHoleEditKind::DepthOnly,
            target_diameter_mm: None,
            target_depth_mm: Some(9.0),
        })
        .is_err());

    // 5. Unsupported rounded-bottom sphere (E_UNSUPPORTED)
    let blk25 = BrepSolid::make_box([40.0, 25.0, 40.0], [-20.0, 0.0, -20.0]).unwrap();
    let cyl = BrepSolid::make_cylinder(5.0, 11.0, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let sph = make_sphere_r5_at(0.0, 10.0, 0.0);
    let rounded = step_roundtrip(
        &blk25.cut(&cyl.fuse(&sph).unwrap()).unwrap(),
        "gate_b_neg_sph",
    );
    let rh = &rounded.analyze_holes_f64()[0];
    let err_sph = match rounded.edit_recognized_hole(&RecognizedHoleEditSpec {
        expected_classification: HoleClassification::BlindRoundedSphere,
        wall_face_ids: rh.wall_face_ids.clone(),
        bottom_face_ids: rh.bottom_face_ids.clone(),
        expected_entry_point: rh.entry_point,
        expected_axis_dir: rh.axis_dir,
        expected_diameter_mm: rh.diameter_mm,
        expected_depth_mm: rh.depth_mm,
        edit_kind: RecognizedHoleEditKind::DepthOnly,
        target_diameter_mm: None,
        target_depth_mm: Some(12.0),
    }) {
        Err(e) => e,
        Ok(_) => panic!("rounded-bottom sphere edit must fail closed with E_UNSUPPORTED"),
    };
    assert_eq!(err_sph.code, KernelErrorCode::InvalidInput);
    assert!(
        err_sph.message.contains("E_UNSUPPORTED"),
        "got: {}",
        err_sph.message
    );

    // 6. Depth change on Through hole rejected fail-closed!
    let th = step_roundtrip(
        &blk_pair
            .cut(&BrepSolid::make_cylinder(5.0, 24.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap())
            .unwrap(),
        "gate_b_neg_th",
    );
    let th_h = &th.analyze_holes_f64()[0];
    assert!(th
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::Through,
            wall_face_ids: th_h.wall_face_ids.clone(),
            bottom_face_ids: Vec::new(),
            expected_entry_point: th_h.entry_point,
            expected_axis_dir: th_h.axis_dir,
            expected_diameter_mm: th_h.diameter_mm,
            expected_depth_mm: th_h.depth_mm,
            edit_kind: RecognizedHoleEditKind::DepthOnly,
            target_diameter_mm: None,
            target_depth_mm: Some(10.0),
        })
        .is_err());

    // 7. Invalid / non-finite / <= 0.1 / No-op / Geometry drift inputs rejected fail-closed!
    assert!(a1
        .edit_recognized_hole(&base_spec(
            RecognizedHoleEditKind::DepthOnly,
            None,
            Some(f64::NAN)
        ))
        .is_err());
    assert!(a1
        .edit_recognized_hole(&base_spec(
            RecognizedHoleEditKind::DepthOnly,
            None,
            Some(f64::INFINITY)
        ))
        .is_err());
    assert!(a1
        .edit_recognized_hole(&base_spec(
            RecognizedHoleEditKind::DepthOnly,
            None,
            Some(-2.0)
        ))
        .is_err());
    assert!(a1
        .edit_recognized_hole(&base_spec(
            RecognizedHoleEditKind::DepthOnly,
            None,
            Some(0.05)
        ))
        .is_err());
    assert!(a1
        .edit_recognized_hole(&base_spec(
            RecognizedHoleEditKind::DiameterOnly,
            Some(0.1),
            None
        ))
        .is_err());
    assert!(a1
        .edit_recognized_hole(&base_spec(
            RecognizedHoleEditKind::DepthOnly,
            None,
            Some(10.0)
        ))
        .is_err()); // No-op
    let mut drifted = base_spec(RecognizedHoleEditKind::DepthOnly, None, Some(9.0));
    drifted.expected_entry_point[0] += 1.0;
    assert!(a1.edit_recognized_hole(&drifted).is_err());

    // 8. Missing/deleted TNP reference in PartDocument (Cycle-2 rule: ZERO silent fallback!)
    let step_path = temp_file("gate_b_neg_tnp", "step");
    build_a1_block_21mm().export_step_ap242(&step_path).unwrap();
    let mut doc = PartDocument::empty("GateB_MissingTnp");
    doc.push_feature(
        "ImportSTEP",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let base_out = doc.rebuild(0.2);
    let rep = recognize_brep_features(base_out.solid.as_ref().unwrap(), &base_out.mesh, &[]);
    let target_hole = rep
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .unwrap()
        .clone();
    let edit_id = doc.add_edit_recognized_hole(
        "EditDeletedTnp",
        &target_hole,
        RecognizedHoleEditKind::DepthOnly,
        None,
        Some(9.0),
        Some(&base_out.mesh),
    );
    doc.auto_bind_tnp_for_feature(edit_id, &base_out.tnp_registry);
    // Corrupt the bound TNP face key to a non-existent face provenance -> MUST fail with MissingReference!
    if let Some(keys) = doc.tnp_face_refs.get_mut(&edit_id) {
        keys[0].local_index = 9999;
    }
    let bad_out = doc.rebuild(0.2);
    assert!(
        bad_out.diagnostics.iter().any(|d| {
            d.feature_id == edit_id
                && d.severity == Severity::Error
                && d.code == DiagCode::MissingReference
        }),
        "missing TNP ref must fail closed with MissingReference, got: {:?}",
        bad_out.diagnostics
    );
    // Solid must remain untouched (vol unchanged)!
    assert!((bad_out.mass_props.volume_mm3 - base_out.mass_props.volume_mm3).abs() < 1e-4);
    let _ = std::fs::remove_file(&step_path);
}

#[test]
fn gate_b_persistence_hcad_hcproj_sha256_and_legacy_json() {
    let step_path = temp_file("gate_b_persist", "step");
    build_a1_block_21mm()
        .export_step_ap242(&step_path)
        .expect("export step");
    let orig_step_bytes = std::fs::read(&step_path).expect("read step bytes");
    let orig_step_sha = sha256_hex(&orig_step_bytes);

    let mut doc = PartDocument::empty("GateB_Persistence");
    let imp_id = doc.push_feature(
        "ImportSTEP",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let base_out = doc.rebuild(0.2);
    let rep = recognize_brep_features(base_out.solid.as_ref().unwrap(), &base_out.mesh, &[]);
    let h1 = rep
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .unwrap()
        .clone();
    let edit_id = doc.add_edit_recognized_hole(
        "Bohrung1_9mm",
        &h1,
        RecognizedHoleEditKind::DepthOnly,
        None,
        Some(9.0),
        Some(&base_out.mesh),
    );
    doc.auto_bind_tnp_for_feature(edit_id, &base_out.tnp_registry);

    let orig_out = doc.rebuild(0.2);
    assert!(!orig_out.has_errors(), "{:?}", orig_out.diagnostics);
    let orig_vol = orig_out.mass_props.volume_mm3;

    // 1. .hcad save + reopen roundtrip
    let hcad_path = temp_file("gate_b_persist", "hcad");
    doc.save_to_file(&hcad_path).expect("save .hcad");
    let reopened_hcad = PartDocument::load_from_file(&hcad_path).expect("load .hcad");
    assert_eq!(reopened_hcad.features.len(), 2);
    assert_eq!(reopened_hcad.features[0].id, imp_id);
    assert_eq!(reopened_hcad.features[1].id, edit_id);
    assert_eq!(
        reopened_hcad.tnp_face_refs.get(&edit_id),
        doc.tnp_face_refs.get(&edit_id)
    );
    let hcad_out = reopened_hcad.rebuild(0.2);
    assert!(!hcad_out.has_errors(), "{:?}", hcad_out.diagnostics);
    assert!((hcad_out.mass_props.volume_mm3 - orig_vol).abs() < 1e-6);

    // 2. .hcproj save + reopen roundtrip with preserved original STEP SHA-256!
    let hcproj_path = temp_file("gate_b_persist", "hcproj");
    let extract_dir =
        std::env::temp_dir().join(format!("hainbuch_fw_v1925_extract_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&extract_dir);
    let pkg = ProjectPackage::from_part(doc.clone(), None, None);
    let manifest = pkg.save_hcproj(&hcproj_path).expect("save .hcproj");
    assert!(
        manifest
            .sha256_inventory
            .iter()
            .any(|(k, v)| k.starts_with("imports/") && v == &orig_step_sha),
        "hcproj manifest must record untouched original STEP SHA-256 ({orig_step_sha}): {:?}",
        manifest.sha256_inventory
    );
    let reopened_pkg =
        ProjectPackage::open_hcproj(&hcproj_path, &extract_dir).expect("open .hcproj");
    assert_eq!(reopened_pkg.part.features.len(), 2);
    assert_eq!(reopened_pkg.part.features[0].id, imp_id);
    assert_eq!(reopened_pkg.part.features[1].id, edit_id);
    let hcproj_out = reopened_pkg.part.rebuild(0.2);
    assert!(!hcproj_out.has_errors(), "{:?}", hcproj_out.diagnostics);
    assert!((hcproj_out.mass_props.volume_mm3 - orig_vol).abs() < 1e-6);

    // Verify original STEP on disk was NEVER modified!
    let after_step_sha = sha256_hex(&std::fs::read(&step_path).expect("re-read step"));
    assert_eq!(after_step_sha, orig_step_sha);

    // 3. Legacy JSON deserialization of pre-v19.25 RecognizedHole & FeatureWorksReport!
    let legacy_hole_json = r#"{
        "face_ids": [7],
        "diameter_mm": 10.0,
        "depth_mm": 15.0,
        "axis_origin": [0.0, 7.5, 0.0],
        "axis_dir": [0.0, 1.0, 0.0],
        "is_through": false,
        "label_de": "Sackloch Ø10.0 × 15.0 mm"
    }"#;
    let parsed_hole: RecognizedHole =
        serde_json::from_str(legacy_hole_json).expect("legacy RecognizedHole must deserialize");
    assert_eq!(parsed_hole.classification, HoleClassification::Uncertain);
    assert!(!parsed_hole.editable);
    assert_eq!(parsed_hole.face_ids, vec![7]);

    let legacy_report_json = format!(
        r#"{{
            "holes": [{legacy_hole_json}],
            "threads": [],
            "fillets": [],
            "chamfers": [],
            "pockets": [],
            "geometry_audit": {{
                "is_valid": true,
                "solid_count": 1,
                "shell_count": 1,
                "open_shell_count": 0,
                "face_count": 8,
                "edge_count": 15,
                "vertex_count": 10,
                "min_edge_length_mm": 5.0,
                "min_face_area_mm2": 10.0,
                "sliver_face_ids": [],
                "short_edge_ids": [],
                "volume_mm3": 1000.0,
                "surface_area_mm2": 600.0,
                "issues": []
            }},
            "summary_de": "Feature-Erkennung: 1 Bohrung(en)"
        }}"#
    );
    let parsed_rep: FeatureWorksReport = serde_json::from_str(&legacy_report_json)
        .expect("legacy FeatureWorksReport must deserialize");
    assert_eq!(parsed_rep.holes.len(), 1);
    assert!(parsed_rep.uncertain_holes.is_empty());

    let _ = std::fs::remove_file(&step_path);
    let _ = std::fs::remove_file(&hcad_path);
    let _ = std::fs::remove_file(&hcproj_path);
    let _ = std::fs::remove_dir_all(&extract_dir);
}

#[test]
fn gate_b_adversarial_oblique_3d_250m_axial_split_param_binding_and_lying_classification() {
    // 1. Oblique 3D-rotated ([37, 23, 51] deg) + 250 m translated A1 block after real STEP roundtrip!
    let oblique = step_roundtrip(
        &build_a1_block_21mm()
            .transformed([250_000.123, -180_000.456, 420_000.789], [37.0, 23.0, 51.0])
            .expect("oblique 250m"),
        "gate_b_adv_oblique",
    );
    let ob_rep = recognize(&oblique);
    assert_eq!(
        ob_rep.holes.len(),
        2,
        "oblique 250m must keep 2 blind holes"
    );
    assert!(ob_rep.uncertain_holes.is_empty());
    let ob_h0 = &ob_rep.holes[0];
    let ob_h1 = &ob_rep.holes[1];
    assert_eq!(ob_h0.classification, HoleClassification::BlindFlat);
    assert_eq!(ob_h1.classification, HoleClassification::BlindFlat);
    assert!((ob_h0.depth_mm - 10.0).abs() < 1e-4 && (ob_h1.depth_mm - 10.0).abs() < 1e-4);
    assert!((ob_h0.remaining_wall_mm.unwrap() - 1.0).abs() < 1e-4);

    let (ob_edited, ob_res) = oblique
        .edit_recognized_hole(&RecognizedHoleEditSpec {
            expected_classification: HoleClassification::BlindFlat,
            wall_face_ids: ob_h0.wall_face_ids.clone(),
            bottom_face_ids: ob_h0.bottom_face_ids.clone(),
            expected_entry_point: ob_h0.entry_point_f64,
            expected_axis_dir: ob_h0.axis_dir,
            expected_diameter_mm: ob_h0.diameter_mm,
            expected_depth_mm: ob_h0.depth_mm,
            edit_kind: RecognizedHoleEditKind::DiameterAndDepth,
            target_diameter_mm: Some(11.0),
            target_depth_mm: Some(9.0),
        })
        .expect("oblique 250m DiameterAndDepth edit");
    let exp_dv_ob = std::f64::consts::PI * (25.0 * 10.0 - 30.25 * 9.0);
    assert!(
        (ob_res.actual_delta_volume_mm3 - exp_dv_ob).abs() < 1e-2,
        "oblique DeltaV: actual={}, exp={}",
        ob_res.actual_delta_volume_mm3,
        exp_dv_ob
    );
    let ob_post = recognize(&ob_edited);
    assert_eq!(ob_post.holes.len(), 2);
    assert!(ob_post
        .holes
        .iter()
        .any(|h| (h.diameter_mm - 11.0).abs() < 1e-4 && (h.depth_mm - 9.0).abs() < 1e-4));
    assert!(ob_post
        .holes
        .iter()
        .any(|h| (h.diameter_mm - 10.0).abs() < 1e-4 && (h.depth_mm - 10.0).abs() < 1e-4));

    // Also test oblique 250m DiameterOnly (enlarge & shrink) and DepthOnly (shallower & deeper)!
    for (tag, kind, td, th) in [
        (
            "ob_enlarge",
            RecognizedHoleEditKind::DiameterOnly,
            Some(11.0),
            None,
        ),
        (
            "ob_shrink",
            RecognizedHoleEditKind::DiameterOnly,
            Some(8.0),
            None,
        ),
        (
            "ob_shallow",
            RecognizedHoleEditKind::DepthOnly,
            None,
            Some(9.0),
        ),
        (
            "ob_deep",
            RecognizedHoleEditKind::DepthOnly,
            None,
            Some(10.5),
        ),
    ] {
        let (_s, r) = oblique
            .edit_recognized_hole(&RecognizedHoleEditSpec {
                expected_classification: HoleClassification::BlindFlat,
                wall_face_ids: ob_h0.wall_face_ids.clone(),
                bottom_face_ids: ob_h0.bottom_face_ids.clone(),
                expected_entry_point: ob_h0.entry_point_f64,
                expected_axis_dir: ob_h0.axis_dir,
                expected_diameter_mm: ob_h0.diameter_mm,
                expected_depth_mm: ob_h0.depth_mm,
                edit_kind: kind,
                target_diameter_mm: td,
                target_depth_mm: th,
            })
            .unwrap_or_else(|e| panic!("{tag} failed: {e}"));
        assert!(
            (r.actual_delta_volume_mm3 - r.expected_delta_volume_mm3).abs() < 1e-2,
            "{tag} DeltaV mismatch"
        );
    }

    // 2. Axially split through-bore (A4b) edited via PartDocument with TNP binding (Ø10 -> Ø12 & Ø8)
    let blk = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).unwrap();
    let cyl = BrepSolid::make_cylinder(5.0, 24.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let cut = blk.cut(&cyl).unwrap();
    let cfid = cut
        .tessellate(0.2, 0.25)
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal)
        .unwrap()
        .id;
    let a4b_step = temp_file("gate_b_adv_a4b", "step");
    cut.split_face(cfid, &PlaneFrame::top().offset(10.0))
        .unwrap()
        .export_step_ap242(&a4b_step)
        .unwrap();
    let mut doc_a4b = PartDocument::empty("GateB_AxSplit");
    doc_a4b.push_feature(
        "ImportA4b",
        FeatureKind::ImportedStep {
            path: a4b_step.clone(),
        },
    );
    let out_a4b = doc_a4b.rebuild(0.2);
    let rep_a4b = recognize_brep_features(out_a4b.solid.as_ref().unwrap(), &out_a4b.mesh, &[]);
    assert_eq!(rep_a4b.holes.len(), 1);
    assert_eq!(rep_a4b.holes[0].wall_face_ids.len(), 2);
    let eid_a4b = doc_a4b.add_edit_recognized_hole(
        "SplitThrough_D12",
        &rep_a4b.holes[0],
        RecognizedHoleEditKind::DiameterOnly,
        Some(12.0),
        None,
        Some(&out_a4b.mesh),
    );
    doc_a4b.auto_bind_tnp_for_feature(eid_a4b, &out_a4b.tnp_registry);
    let out_a4b_12 = doc_a4b.rebuild(0.2);
    assert!(!out_a4b_12.has_errors(), "{:?}", out_a4b_12.diagnostics);
    let dv_12 = out_a4b_12.mass_props.volume_mm3 - out_a4b.mass_props.volume_mm3;
    assert!((dv_12 - (-std::f64::consts::PI * 11.0 * 20.0)).abs() < 1e-2);
    let _ = std::fs::remove_file(&a4b_step);

    // 3. Global parameter binding on EditRecognizedHole (target_depth_mm driven by parameter!)
    let p_step = temp_file("gate_b_adv_param", "step");
    build_a1_block_21mm().export_step_ap242(&p_step).unwrap();
    let mut pdoc = PartDocument::empty("GateB_ParamBind");
    pdoc.set_parameter("Sackloch_Tiefe", "8.0", "mm", "Soll-Tiefe Bohrung 1");
    pdoc.push_feature(
        "ImportA1",
        FeatureKind::ImportedStep {
            path: p_step.clone(),
        },
    );
    let pout0 = pdoc.rebuild(0.2);
    let prep0 = recognize_brep_features(pout0.solid.as_ref().unwrap(), &pout0.mesh, &[]);
    let ph1 = prep0
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .unwrap()
        .clone();
    let peid = pdoc.add_edit_recognized_hole(
        "ParamHoleDepth",
        &ph1,
        RecognizedHoleEditKind::DepthOnly,
        None,
        Some(9.0),
        Some(&pout0.mesh),
    );
    pdoc.auto_bind_tnp_for_feature(peid, &pout0.tnp_registry);
    pdoc.bind_parameter(peid, "target_depth_mm", "Sackloch_Tiefe");
    let pout1 = pdoc.rebuild(0.2);
    assert!(!pout1.has_errors(), "{:?}", pout1.diagnostics);
    let prep1 = recognize_brep_features(pout1.solid.as_ref().unwrap(), &pout1.mesh, &[]);
    let pp1 = prep1
        .holes
        .iter()
        .find(|h| h.entry_point_f64[1].abs() < 0.1)
        .unwrap();
    assert!(
        (pp1.depth_mm - 8.0).abs() < 1e-4,
        "param bound depth={}",
        pp1.depth_mm
    );
    assert!((pp1.remaining_wall_mm.unwrap() - 3.0).abs() < 1e-4);

    // Strict TNP reference repair on EditRecognizedHole (re-bind to Hole 2 wall+bottom!)
    let ph2 = prep0
        .holes
        .iter()
        .find(|h| (h.entry_point_f64[1] - 21.0).abs() < 0.1)
        .unwrap();
    let repl_ids = vec![ph2.wall_face_ids[0], ph2.bottom_face_ids[0]];
    let (rep_msg, keys) = pdoc
        .repair_broken_reference_strict(peid, &repl_ids, &[], 0.2)
        .expect("strict repair on EditRecognizedHole");
    assert!(!rep_msg.is_empty() && keys.len() == 2);
    let _ = std::fs::remove_file(&p_step);

    // 4. Caller lying expected_classification=BlindFlat on live BlindRoundedSphere -> E_UNSUPPORTED!
    let blk25 = BrepSolid::make_box([40.0, 25.0, 40.0], [-20.0, 0.0, -20.0]).unwrap();
    let c5 = BrepSolid::make_cylinder(5.0, 11.0, [0.0, -1.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let sph = make_sphere_r5_at(0.0, 10.0, 0.0);
    let rounded = step_roundtrip(
        &blk25.cut(&c5.fuse(&sph).unwrap()).unwrap(),
        "gate_b_adv_lie",
    );
    let rh = &rounded.analyze_holes_f64()[0];
    let lie_err = match rounded.edit_recognized_hole(&RecognizedHoleEditSpec {
        expected_classification: HoleClassification::BlindFlat, // intentionally lying!
        wall_face_ids: rh.wall_face_ids.clone(),
        bottom_face_ids: rh.bottom_face_ids.clone(),
        expected_entry_point: rh.entry_point,
        expected_axis_dir: rh.axis_dir,
        expected_diameter_mm: rh.diameter_mm,
        expected_depth_mm: rh.depth_mm,
        edit_kind: RecognizedHoleEditKind::DepthOnly,
        target_diameter_mm: None,
        target_depth_mm: Some(12.0),
    }) {
        Err(e) => e,
        Ok(_) => panic!("lying classification on BlindRoundedSphere must fail closed"),
    };
    assert_eq!(lie_err.code, KernelErrorCode::InvalidInput);
    assert!(
        lie_err.message.contains("E_UNSUPPORTED"),
        "expected E_UNSUPPORTED on live BlindRoundedSphere, got: {}",
        lie_err.message
    );
}

#[test]
fn package_b_far_oblique_250m_blind_hole_deeper_four_case_diagnostic_matrix() {
    // Controlled 4-case matrix comparing near/far, direct B-Rep vs STEP roundtrip order on the
    // exact oblique Ø10 x 10 -> 10.5 mm blind hole (expected ΔV = -39.269908 mm³).
    let t_far = [250_000.123, -180_000.456, 420_000.789];
    let r_far = [37.0, 23.0, 51.0];
    let expected_dv = -std::f64::consts::PI * 25.0 * 0.5; // -39.269908169872416 mm³

    let case1_near_direct = build_a1_block_21mm();
    let case2_near_step_then_xf = step_roundtrip(&build_a1_block_21mm(), "pkg_b_m2_near")
        .transformed(t_far, r_far)
        .expect("case2 transformed");
    let case4_far_direct = build_a1_block_21mm()
        .transformed(t_far, r_far)
        .expect("case4 transformed");
    let case3_xf_then_far_step = step_roundtrip(&case4_far_direct, "pkg_b_m3_far");

    for (label, solid) in [
        ("1_near_direct", &case1_near_direct),
        ("2_near_step_then_xf", &case2_near_step_then_xf),
        ("3_xf_then_far_step", &case3_xf_then_far_step),
        ("4_far_direct", &case4_far_direct),
    ] {
        let pre_audit = solid.validate_geometry_report();
        assert!(
            pre_audit.is_valid && pre_audit.solid_count == 1 && pre_audit.open_shell_count == 0,
            "{label}: invalid pre-op B-Rep: {:?}",
            pre_audit.issues
        );
        assert_eq!(pre_audit.face_count, 10, "{label}: pre-op face count");

        let pre_rep = recognize(solid);
        assert_eq!(pre_rep.holes.len(), 2, "{label}: expected 2 blind holes");
        assert!(pre_rep.uncertain_holes.is_empty());
        let h0 = &pre_rep.holes[0];
        let h1 = &pre_rep.holes[1];
        assert_eq!(h0.classification, HoleClassification::BlindFlat);
        assert!((h0.diameter_mm - 10.0).abs() < 1e-4, "{label}: pre D0");
        assert!((h0.depth_mm - 10.0).abs() < 1e-4, "{label}: pre depth0");
        assert!(
            (h0.remaining_wall_mm.expect("pre rem wall") - 1.0).abs() < 1e-4,
            "{label}: pre rem_wall"
        );

        let (post_solid, edit_res) = solid
            .edit_recognized_hole(&RecognizedHoleEditSpec {
                expected_classification: HoleClassification::BlindFlat,
                wall_face_ids: h0.wall_face_ids.clone(),
                bottom_face_ids: h0.bottom_face_ids.clone(),
                expected_entry_point: h0.entry_point_f64,
                expected_axis_dir: h0.axis_dir,
                expected_diameter_mm: h0.diameter_mm,
                expected_depth_mm: h0.depth_mm,
                edit_kind: RecognizedHoleEditKind::DepthOnly,
                target_diameter_mm: None,
                target_depth_mm: Some(10.5),
            })
            .unwrap_or_else(|e| panic!("{label}: EditBlindHoleDeeper 10 -> 10.5 failed: {e}"));

        let post_audit = post_solid.validate_geometry_report();
        assert!(
            post_audit.is_valid && post_audit.solid_count == 1 && post_audit.open_shell_count == 0,
            "{label}: invalid post-op B-Rep: {:?}",
            post_audit.issues
        );
        assert_eq!(
            post_audit.face_count, 10,
            "{label}: post-op must preserve clean 10-face topology (no coaxial split faces)"
        );
        assert!(
            (edit_res.actual_delta_volume_mm3 - expected_dv).abs() < 1e-3,
            "{label}: actual DeltaV={} vs analytical {expected_dv}",
            edit_res.actual_delta_volume_mm3
        );
        assert!(
            (post_audit.volume_mm3 - (pre_audit.volume_mm3 + expected_dv)).abs() < 1e-3,
            "{label}: post volume mismatch"
        );

        let post_rep = recognize(&post_solid);
        assert_eq!(post_rep.holes.len(), 2, "{label}: post hole count");
        assert!(post_rep.uncertain_holes.is_empty());

        let post_deep = post_rep
            .holes
            .iter()
            .find(|h| (h.depth_mm - 10.5).abs() < 1e-4)
            .unwrap_or_else(|| panic!("{label}: deepened 10.5 mm hole not re-recognized"));
        let post_other = post_rep
            .holes
            .iter()
            .find(|h| (h.depth_mm - 10.0).abs() < 1e-4)
            .unwrap_or_else(|| panic!("{label}: opposing 10.0 mm hole corrupted"));

        assert!((post_deep.diameter_mm - 10.0).abs() < 1e-4);
        assert!(
            (post_deep.remaining_wall_mm.expect("post rem wall") - 0.5).abs() < 1e-4,
            "{label}: remaining web must drop 1.0 -> 0.5 mm, got {:?}",
            post_deep.remaining_wall_mm
        );
        assert!(
            dist3(post_deep.entry_point_f64, h0.entry_point_f64) < 1e-4,
            "{label}: entry point drifted"
        );
        let ax_dot = post_deep.axis_dir[0] * h0.axis_dir[0]
            + post_deep.axis_dir[1] * h0.axis_dir[1]
            + post_deep.axis_dir[2] * h0.axis_dir[2];
        assert!(ax_dot > 1.0 - 1e-7, "{label}: axis direction drifted");
        assert!(
            dist3(post_other.entry_point_f64, h1.entry_point_f64) < 1e-4,
            "{label}: opposing hole moved"
        );
    }
}
