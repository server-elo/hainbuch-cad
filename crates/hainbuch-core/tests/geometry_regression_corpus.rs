//! Geometry & Topology Regression Corpus (`v16.0.0`).
//!
//! Exercises difficult real-world CAD edge cases so geometric/topological regressions are caught
//! before release:
//! 1. Thin walls (0.5 mm plates, 0.8 mm hollow tubes, multi-thickness shells)
//! 2. Tangent & coplanar Booleans (flush-face union/cut, intersecting cross-bores)
//! 3. Complex fillet, variable-radius fillet & asymmetric chamfer chains
//! 4. Topology-changing edit sequences & policy-based TNP Face + Edge resolution
//! 5. STEP / IGES / BREP roundtrip + `deep_heal` recovery
//! 6. Deterministic 24-configuration parametric fuzz sweep verifying watertightness & physical inertia

use hainbuch_core::document::{FeatureKind, PartDocument};
use hainbuch_core::tnp::{
    TnpEdgeKey, TnpFaceKey, TnpRegistry, TnpResolutionOutcome, TnpResolutionPolicy, TnpRole,
};
use hainbuch_core::wall_thickness::{analyze_wall_thickness_with_brep, WallThicknessStatus};
use hainbuch_core::workholding::{build_workholding_part_document, WorkholdingCandidateParams};
use hainbuch_core::{BasePlane, MaterialKind, PlaneRef};
use hainbuch_kernel::BrepSolid;
use hainbuch_sketch::Sketch2D;
use std::f64::consts::PI;

/// 01. Thin walls (0.5 mm plate, 0.8 mm hollow tube, multi-thickness shell).
#[test]
fn corpus01_thin_walls_and_multi_thickness_shells() {
    // 0.5 mm thin shim plate
    let shim = BrepSolid::make_box([50.0, 0.5, 40.0], [0.0, 0.0, 0.0]).expect("0.5mm shim");
    assert!(shim.validate_geometry_report().is_valid);
    let shim_wt = analyze_wall_thickness_with_brep(&shim, &shim.tessellate(0.05, 0.15), 0.4);
    assert_eq!(shim_wt.status, WallThicknessStatus::Pass);
    assert!((shim_wt.min_thickness_mm - 0.5).abs() < 0.03);

    // 0.8 mm thin-walled collet sleeve (OD=30, ID=28.4)
    let out = BrepSolid::make_cylinder(15.0, 35.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let inn = BrepSolid::make_cylinder(14.2, 39.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let sleeve = out.cut(&inn).expect("thin sleeve cut");
    assert!(sleeve.validate_geometry_report().is_valid);
    let sleeve_wt = analyze_wall_thickness_with_brep(&sleeve, &sleeve.tessellate(0.05, 0.15), 1.0);
    assert_eq!(sleeve_wt.status, WallThicknessStatus::Fail);
    assert!((sleeve_wt.min_thickness_mm - 0.8).abs() < 0.05);

    // Multi-thickness hollow box shell (2.0 mm default, 4.0 mm bottom override)
    let block = BrepSolid::make_box([60.0, 40.0, 50.0], [0.0, 0.0, 0.0]).unwrap();
    let bm = block.tessellate(0.2, 0.2);
    let top_face = bm
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top face");
    let bot_face = bm
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.9)
        .expect("bottom face");
    let shelled = block
        .multi_thickness_shell(&[top_face.id], 2.0, &[(bot_face.id, 4.0)])
        .expect("multi-thickness shell must succeed");
    assert!(shelled.validate_geometry_report().is_valid);
    let vol = shelled.mass_properties().volume_mm3;
    // Exact hollow volume: 60*40*50 - (60-4)*(40-4)*(50-4) = 120000 - 56*36*46 = 27264 mm^3
    assert!(
        (vol - 27_264.0).abs() < 300.0,
        "Multi-thickness shell volume mismatch: got {:.1} vs ~27264 mm^3",
        vol
    );
}

/// 02. Tangent, coplanar, and intersecting cross-bore Booleans.
#[test]
fn corpus02_tangent_and_coplanar_booleans() {
    // Coplanar-face union: two adjacent boxes sharing exact X=30 plane
    let b1 = BrepSolid::make_box([30.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    let b2 = BrepSolid::make_box([30.0, 20.0, 20.0], [30.0, 0.0, 0.0]).unwrap();
    let fused = b1.fuse(&b2).expect("coplanar fuse must succeed");
    assert!(fused.validate_geometry_report().is_valid);
    assert!((fused.mass_properties().volume_mm3 - 24_000.0).abs() < 1e-2);

    // Flush-face cut: cutting a slot coplanar with the +Y and +Z faces
    let slot = BrepSolid::make_box([20.0, 8.0, 10.0], [20.0, 12.0, 10.0]).unwrap();
    let slotted = fused.cut(&slot).expect("flush coplanar cut");
    assert!(slotted.validate_geometry_report().is_valid);
    assert!((slotted.mass_properties().volume_mm3 - 22_400.0).abs() < 1e-1);

    // Intersecting perpendicular KSS cross-bores inside a cylindrical chuck body
    let body = BrepSolid::make_cylinder(35.0, 60.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let ax_bore = BrepSolid::make_cylinder(6.0, 64.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let rad_bore =
        BrepSolid::make_cylinder(4.0, 74.0, [-37.0, 30.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
    let cross = body
        .cut(&ax_bore)
        .expect("axial bore")
        .cut(&rad_bore)
        .expect("intersecting radial cross-bore");
    assert!(cross.validate_geometry_report().is_valid);
    let m = cross.tessellate(0.15, 0.2);
    let mq = m.audit_mesh_quality(Some(cross.mass_properties().volume_mm3));
    assert!(mq.watertight, "Cross-bored body must remain watertight");
}

/// 03. Complex selective fillets, variable-radius fillets, and asymmetric chamfers.
#[test]
fn corpus03_complex_fillets_variable_fillets_and_chamfers() {
    let bx = BrepSolid::make_box([50.0, 30.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
    let v0 = bx.mass_properties().volume_mm3;
    let m0 = bx.tessellate(0.2, 0.2);

    // Pick a top-edge for variable fillet R1.5 -> R3.5
    let top_edge = m0
        .edges
        .iter()
        .find(|e| (e.midpoint[1] - 30.0).abs() < 0.1 && e.length_mm > 35.0)
        .expect("long top edge");
    let vf = bx
        .variable_fillet(&[top_edge.id], 1.5, 3.5)
        .expect("variable fillet must succeed");
    assert!(vf.validate_geometry_report().is_valid);
    let v1 = vf.mass_properties().volume_mm3;
    assert!(v1 < v0 && v1 > v0 * 0.90);

    // Follow with asymmetric two-distance chamfer on a bottom edge
    let m1 = vf.tessellate(0.2, 0.2);
    let bot_edge = m1
        .edges
        .iter()
        .find(|e| e.midpoint[1].abs() < 0.1 && e.length_mm > 35.0)
        .expect("long bottom edge");
    let ch = vf
        .chamfer_two_dist(&[bot_edge.id], 2.0, 4.0)
        .expect("asymmetric chamfer must succeed");
    assert!(ch.validate_geometry_report().is_valid);
    let v2 = ch.mass_properties().volume_mm3;
    assert!(v2 < v1 && v2 > 0.0);
}

/// 04. Topology-changing edit sequences & policy-based TNP Face + Edge resolution.
#[test]
fn corpus04_topology_changing_edits_and_tnp_face_edge_policies() {
    let mut doc = PartDocument::empty("TNP_Corpus_Block");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 60.0, 40.0, false);
    let sk_id = doc.push_feature(
        "Skizze1",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    let ext_id = doc.push_feature(
        "Austragen1",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 25.0,
            symmetric: false,
            reverse: false,
        },
    );
    let out1 = doc.rebuild(0.2);
    let solid1 = out1.solid.as_ref().expect("base block");
    assert!(solid1.validate_geometry_report().is_valid);

    let top_face = out1
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top face");
    let top_key = out1
        .tnp_registry
        .face_id_to_key
        .get(&top_face.id)
        .expect("TNP face key for top face")
        .clone();

    // Add a central through-bore modifying top face topology
    let mut sk_hole = Sketch2D::new();
    sk_hole.add_circle(0.0, 0.0, 8.0, false);
    let sk_h_id = doc.push_feature(
        "Skizze2",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_hole,
        },
    );
    doc.push_feature(
        "Schnitt1",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_h_id,
            depth_mm: 30.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let out2 = doc.rebuild(0.2);
    let face_res = out2
        .tnp_registry
        .resolve_face_with_policy(&top_key, TnpResolutionPolicy::ExactOne);
    assert!(
        matches!(face_res, TnpResolutionOutcome::Resolved(ref ids) if ids.len() == 1),
        "Top face TNP key must survive through-bore cut uniquely: {face_res:?}"
    );

    // Verify symmetric policy-based TNP Edge split handling: split edge -> ExactOne yields AmbiguousSplit!
    let mut reg = TnpRegistry::default();
    let f_top = TnpFaceKey {
        feature_id: ext_id,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 0,
    };
    let f_side = TnpFaceKey {
        feature_id: ext_id,
        role: TnpRole::Side,
        local_index: 0,
        split_index: 0,
    };
    let e_base = TnpEdgeKey::canonical(f_top, f_side.clone(), 0);
    let seg1 = TnpEdgeKey::canonical(
        TnpFaceKey {
            feature_id: ext_id,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 1,
        },
        f_side.clone(),
        0,
    );
    let seg2 = TnpEdgeKey::canonical(
        TnpFaceKey {
            feature_id: ext_id,
            role: TnpRole::CapTop,
            local_index: 0,
            split_index: 2,
        },
        f_side,
        0,
    );
    reg.edge_id_to_key.insert(10, seg1.clone());
    reg.edge_id_to_key.insert(11, seg2.clone());
    reg.key_to_edge_ids.insert(seg1, vec![10]);
    reg.key_to_edge_ids.insert(seg2, vec![11]);
    let edge_exact = reg.resolve_edge_with_policy(&e_base, TnpResolutionPolicy::ExactOne);
    assert!(
        matches!(edge_exact, TnpResolutionOutcome::AmbiguousSplit(ref ids) if ids.len() == 2),
        "ExactOne on split edge must report AmbiguousSplit, got {edge_exact:?}"
    );
    let edge_all = reg.resolve_edge_with_policy(&e_base, TnpResolutionPolicy::AllDescendants);
    assert!(
        matches!(edge_all, TnpResolutionOutcome::Resolved(ref ids) if ids.len() == 2),
        "AllDescendants on split edge must return both halves, got {edge_all:?}"
    );
}

/// 05. STEP, IGES & BREP roundtrip + `deep_heal` recovery on real workholding geometry.
#[test]
fn corpus05_step_iges_brep_roundtrip_and_deep_heal() {
    let params = WorkholdingCandidateParams {
        candidate_id: "CORPUS_IO".into(),
        outer_diameter_mm: 92.0,
        body_length_mm: 48.0,
        bore_diameter_mm: 42.0,
        wedge_angle_deg: 15.0,
        axial_draw_force_kn: 40.0,
        overhang_mm: 42.0,
        bolt_circle_dia_mm: 68.0,
        bolt_circle_hole_count: 6,
        bolt_hole_dia_mm: 8.4,
    };
    let doc = build_workholding_part_document(&params, MaterialKind::AlloySteel42CrMo4);
    let build = doc.rebuild(0.2);
    let solid = build.solid.as_ref().expect("workholding solid");
    let v_ref = build.mass_props.volume_mm3;

    let tmp = std::env::temp_dir();
    let step_p = tmp.join("hainbuch_corpus05.step");
    let iges_p = tmp.join("hainbuch_corpus05.iges");
    let brep_p = tmp.join("hainbuch_corpus05.brep");

    solid.export_step(&step_p).unwrap();
    solid.export_iges(&iges_p).unwrap();
    solid.export_brep(&brep_p).unwrap();

    let s_step = BrepSolid::import_step(&step_p).expect("STEP import");
    let s_iges = BrepSolid::import_iges(&iges_p).expect("IGES import");
    let s_brep = BrepSolid::import_brep(&brep_p).expect("BREP import");
    let _ = std::fs::remove_file(&step_p);
    let _ = std::fs::remove_file(&iges_p);
    let _ = std::fs::remove_file(&brep_p);

    for (label, imp) in [("STEP", &s_step), ("IGES", &s_iges), ("BREP", &s_brep)] {
        let v = imp.mass_properties().volume_mm3;
        assert!(
            ((v - v_ref) / v_ref).abs() < 1e-3,
            "{label} roundtrip volume mismatch: got {:.2} vs {:.2}",
            v,
            v_ref
        );
        let (healed, report) = imp.deep_heal().expect("deep_heal");
        assert!(healed.validate_geometry_report().is_valid);
        assert!(report.is_valid_after, "{label} deep_heal must remain valid");
    }
}

/// 06. Deterministic 24-configuration parametric fuzz sweep verifying watertightness & inertia invariants.
#[test]
fn corpus06_deterministic_parametric_fuzz_sweep_workholding_corpus() {
    let ods = [74.0_f64, 92.0, 112.0];
    let lens = [36.0_f64, 54.0];
    let bores = [28.0_f64, 42.0];
    let hole_counts = [4usize, 6];
    let mut tested = 0usize;

    for &od in &ods {
        for &len in &lens {
            for &bore in &bores {
                for &hc in &hole_counts {
                    let bc = 0.5 * (od + bore);
                    let params = WorkholdingCandidateParams {
                        candidate_id: format!("FUZZ_{tested:02}"),
                        outer_diameter_mm: od,
                        body_length_mm: len,
                        bore_diameter_mm: bore,
                        wedge_angle_deg: 15.0,
                        axial_draw_force_kn: 35.0,
                        overhang_mm: len * 0.85,
                        bolt_circle_dia_mm: bc,
                        bolt_circle_hole_count: hc,
                        bolt_hole_dia_mm: 6.6,
                    };
                    let doc =
                        build_workholding_part_document(&params, MaterialKind::AlloySteel42CrMo4);
                    let build = doc.rebuild(0.25);
                    let solid = build
                        .solid
                        .as_ref()
                        .unwrap_or_else(|| panic!("Sweep #{tested} failed to build solid"));
                    let audit = solid.validate_geometry_report();
                    assert!(audit.is_valid, "Sweep #{tested} invalid B-Rep");

                    let expected_vol = (0.25 * PI * (od * od - bore * bore)
                        - (hc as f64) * 0.25 * PI * 6.6 * 6.6)
                        * len;
                    let actual_vol = build.mass_props.volume_mm3;
                    assert!(
                        ((actual_vol - expected_vol) / expected_vol).abs() < 1e-4,
                        "Sweep #{tested} volume mismatch: got {:.2} vs exact {:.2}",
                        actual_vol,
                        expected_vol
                    );

                    // Physical inertia invariants: strictly positive + triangle inequality I_a + I_b >= I_c
                    let mi = solid.inertia_tensor().mass_inertia_kg_mm2(7.85);
                    assert!(mi.ixx > 0.0 && mi.iyy > 0.0 && mi.izz > 0.0);
                    assert!(mi.ixx + mi.iyy >= mi.izz * 0.999);
                    assert!(mi.iyy + mi.izz >= mi.ixx * 0.999);
                    assert!(mi.izz + mi.ixx >= mi.iyy * 0.999);

                    tested += 1;
                }
            }
        }
    }
    assert_eq!(tested, 24);
}

/// 07. Stress suite: tangent & near-tangent cylinder Booleans, stepped coplanar overlapping pockets,
///     and multi-edge variable-radius fillets on thin-walled precision flanges.
#[test]
fn corpus07_tangent_cylinders_coplanar_pockets_and_thin_wall_fillet_stress() {
    // A. Near-tangent & overlapping cylinder union/cut (classic OCCT seam/tangent torture test)
    let main_cyl = BrepSolid::make_cylinder(20.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let lug_cyl = BrepSolid::make_cylinder(10.0, 40.0, [28.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let fused_cyls = main_cyl
        .fuse(&lug_cyl)
        .expect("overlapping tangent-height cylinder union");
    assert!(fused_cyls.validate_geometry_report().is_valid);
    let v_main = PI * 20.0_f64.powi(2) * 40.0;
    let v_lug = PI * 10.0_f64.powi(2) * 40.0;
    let v_fused = fused_cyls.mass_properties().volume_mm3;
    assert!(
        v_fused > v_main && v_fused < v_main + v_lug,
        "Overlapping cylinder union volume must lie strictly between main and sum: {v_fused:.1}"
    );
    let m_fused = fused_cyls.tessellate(0.15, 0.2);
    assert!(
        m_fused.audit_mesh_quality(Some(v_fused)).watertight,
        "Fused near-tangent cylinder body must remain watertight"
    );

    // B. Stepped coplanar overlapping pockets sharing exact floor and side planes
    let base = BrepSolid::make_box([80.0, 30.0, 60.0], [0.0, 0.0, 0.0]).unwrap();
    let p1 = BrepSolid::make_box([40.0, 12.0, 30.0], [10.0, 18.0, 15.0]).unwrap();
    let p2 = BrepSolid::make_box([35.0, 12.0, 20.0], [30.0, 18.0, 15.0]).unwrap();
    let p3 = BrepSolid::make_box([20.0, 18.0, 14.0], [20.0, 12.0, 18.0]).unwrap();
    let pocketed = base
        .cut(&p1)
        .expect("pocket 1")
        .cut(&p2)
        .expect("coplanar overlapping pocket 2")
        .cut(&p3)
        .expect("stepped deeper pocket 3");
    assert!(pocketed.validate_geometry_report().is_valid);
    // Exact analytical volume of union of the 3 pockets:
    // p1: x[10..50], y[18..30], z[15..45] (vol = 40*12*30 = 14400)
    // p2: x[30..65], y[18..30], z[15..35] -> new part outside p1 is x[50..65], y[18..30], z[15..35] (vol = 15*12*20 = 3600)
    // p3: x[20..40], y[12..30], z[18..32] -> new part below y=18 is x[20..40], y[12..18], z[18..32] (vol = 20*6*14 = 1680)
    let expected_pocket_vol = 80.0 * 30.0 * 60.0 - (14_400.0 + 3_600.0 + 1_680.0);
    let actual_pocket_vol = pocketed.mass_properties().volume_mm3;
    assert!(
        (actual_pocket_vol - expected_pocket_vol).abs() < 1.0,
        "Coplanar stepped pocket volume mismatch: got {actual_pocket_vol:.2} vs exact {expected_pocket_vol:.2}"
    );

    // C. Thin-walled (2.2 mm) circular flange with bore + selective multi-edge fillet
    let flange_od = BrepSolid::make_cylinder(32.0, 24.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let flange_id =
        BrepSolid::make_cylinder(29.8, 28.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let thin_ring = flange_od.cut(&flange_id).expect("2.2mm thin ring");
    let ring_mesh = thin_ring.tessellate(0.15, 0.2);
    let top_edges: Vec<u32> = ring_mesh
        .edges
        .iter()
        .filter(|e| (e.midpoint[1] - 24.0).abs() < 0.2)
        .map(|e| e.id)
        .collect();
    assert!(
        !top_edges.is_empty(),
        "Thin ring must expose top circular edges"
    );
    let filleted_ring = thin_ring
        .fillet(&top_edges, 0.6)
        .expect("0.6 mm fillet on 2.2 mm thin-walled ring must succeed");
    assert!(filleted_ring.validate_geometry_report().is_valid);
    let vr0 = thin_ring.mass_properties().volume_mm3;
    let vr1 = filleted_ring.mass_properties().volume_mm3;
    assert!(vr1 < vr0 && vr1 > vr0 * 0.92);
}
