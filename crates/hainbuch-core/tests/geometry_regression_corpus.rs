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
use hainbuch_kernel::{BrepSolid, FaceHistoryRole, PlaneFrame};
use hainbuch_sketch::Sketch2D;
use std::collections::HashMap;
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

/// 08. `d == 0` intersecting thin-wall Booleans (Hainbuch 0.25 mm collet sleeve + 3x radial slits
///     and 0.4 um planar web pocket): `min_gap_guard_mm` must detect local wall/clearance even
///     when `BRepExtrema_DistShapeShape` returns `d == 0.0`, keeping `max_allowed_fuzzy_mm` and
///     resulting B-Rep tolerances tightly bounded.
#[test]
fn corpus08_d0_intersecting_thin_wall_collet_min_gap_guard_and_tolerance_budget() {
    // A. Hainbuch thin-wall collet sleeve: OD=30 mm (R=15.0), ID=29.5 mm (R=14.75), H=35 mm.
    //    Wall thickness = 0.25 mm; ALL edges are circular (length ~92.7..94.2 mm >> 10 mm).
    //    `outer` and `inner` overlap in 3D, so BRepExtrema_DistShapeShape == 0.0!
    let outer = BrepSolid::make_cylinder(15.0, 35.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let inner = BrepSolid::make_cylinder(14.75, 39.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let sleeve = outer.cut(&inner).expect("0.25 mm collet sleeve cut");
    let br_sleeve = sleeve.boolean_recovery_report();
    let sc_sleeve = sleeve.audit_surface_continuity();
    let audit_sleeve = sleeve.validate_geometry_report();
    let expected_sleeve_vol = PI * (15.0_f64.powi(2) - 14.75_f64.powi(2)) * 35.0;
    eprintln!(
        "[corpus08-A collet 0.25mm cut] stage={} min_gap_guard={:.6e} max_fuzzy={:.6e} fuzzy_used={:.6e} min_edge={:.3} vol={:.4} (exp={:.4}) solids={} max_tol=(v={:.2e},e={:.2e},f={:.2e})",
        br_sleeve.stage_used,
        br_sleeve.min_gap_guard_mm,
        br_sleeve.max_allowed_fuzzy_mm,
        br_sleeve.fuzzy_used_mm,
        br_sleeve.min_edge_length_mm,
        audit_sleeve.volume_mm3,
        expected_sleeve_vol,
        audit_sleeve.solid_count,
        sc_sleeve.max_vertex_tol_mm,
        sc_sleeve.max_edge_tol_mm,
        sc_sleeve.max_face_tol_mm,
    );

    // B. 3x radial clamping slits (1.2 mm wide, 24 mm deep from Y=11..35) via batch `cut_many`.
    //    `sleeve` already carries a 0.25 mm coaxial thin wall, and all slits intersect it (d == 0).
    let mut slit_solids = Vec::with_capacity(3);
    for k in 0..3 {
        let angle_deg = (k as f64) * 120.0;
        let raw_slit = BrepSolid::make_box([18.0, 26.0, 1.2], [0.0, 11.0, -0.6]).unwrap();
        let rot_slit = raw_slit
            .transformed([0.0, 0.0, 0.0], [0.0, angle_deg, 0.0])
            .unwrap();
        slit_solids.push(rot_slit);
    }
    let slit_refs: Vec<&BrepSolid> = slit_solids.iter().collect();
    let slotted = sleeve
        .cut_many(&slit_refs)
        .expect("3x radial collet slits on 0.25 mm sleeve");
    let br_slits = slotted.boolean_recovery_report();
    let sc_slits = slotted.audit_surface_continuity();
    let audit_slits = slotted.validate_geometry_report();
    eprintln!(
        "[corpus08-B collet 3x slits] stage={} min_gap_guard={:.6e} max_fuzzy={:.6e} fuzzy_used={:.6e} vol={:.4} solids={} valid={} max_tol=(v={:.2e},e={:.2e},f={:.2e})",
        br_slits.stage_used,
        br_slits.min_gap_guard_mm,
        br_slits.max_allowed_fuzzy_mm,
        br_slits.fuzzy_used_mm,
        audit_slits.volume_mm3,
        audit_slits.solid_count,
        audit_slits.is_valid,
        sc_slits.max_vertex_tol_mm,
        sc_slits.max_edge_tol_mm,
        sc_slits.max_face_tol_mm,
    );

    // C. Intersecting (d == 0) planar thin-web cut leaving a 0.4 um (4e-4 mm) floor membrane
    //    where EVERY input edge is >= 10 mm!
    let plate = BrepSolid::make_box([40.0, 10.0, 40.0], [0.0, 0.0, 0.0]).unwrap();
    let pocket = BrepSolid::make_box([20.0, 12.0, 20.0], [10.0, 4.0e-4, 10.0]).unwrap();
    let thin_web = plate
        .cut(&pocket)
        .expect("intersecting cut with 0.4 um parallel floor web");
    let br_web = thin_web.boolean_recovery_report();
    let sc_web = thin_web.audit_surface_continuity();
    let audit_web = thin_web.validate_geometry_report();
    let expected_web_vol = 40.0 * 10.0 * 40.0 - 20.0 * (10.0 - 4.0e-4) * 20.0;
    eprintln!(
        "[corpus08-C planar 0.4um web] stage={} min_gap_guard={:.6e} max_fuzzy={:.6e} fuzzy_used={:.6e} vol={:.6} (exp={:.6}) solids={} valid={} max_tol=(v={:.2e},e={:.2e},f={:.2e})",
        br_web.stage_used,
        br_web.min_gap_guard_mm,
        br_web.max_allowed_fuzzy_mm,
        br_web.fuzzy_used_mm,
        audit_web.volume_mm3,
        expected_web_vol,
        audit_web.solid_count,
        audit_web.is_valid,
        sc_web.max_vertex_tol_mm,
        sc_web.max_edge_tol_mm,
        sc_web.max_face_tol_mm,
    );

    // D. Ultra-thin 0.05 mm (50 um) coaxial collet web (OD=30, ID=29.90, H=35; all edges > 93 mm):
    //    `d == 0.0` AND `min_edge = 35 mm`, so WITHOUT `min_gap_guard` `max_allowed_fuzzy_mm`
    //    stays at `scale_cap = 5.76e-5 mm`; WITH `min_gap_guard = 0.05 mm`, `max_allowed_fuzzy_mm`
    //    is tightened strictly below `scale_cap` to `2.50e-5 mm`!
    let inner_50um =
        BrepSolid::make_cylinder(14.95, 39.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let sleeve_50um = outer
        .cut(&inner_50um)
        .expect("0.05 mm ultra-thin coaxial collet sleeve cut");
    let br_50um = sleeve_50um.boolean_recovery_report();
    let audit_50um = sleeve_50um.validate_geometry_report();
    let exp_50um_vol = PI * (15.0_f64.powi(2) - 14.95_f64.powi(2)) * 35.0;
    eprintln!(
        "[corpus08-D collet 0.05mm cut] stage={} min_gap_guard={:.6e} max_fuzzy={:.6e} fuzzy_used={:.6e} vol={:.4} (exp={:.4}) solids={} max_tol={:.2e}",
        br_50um.stage_used,
        br_50um.min_gap_guard_mm,
        br_50um.max_allowed_fuzzy_mm,
        br_50um.fuzzy_used_mm,
        audit_50um.volume_mm3,
        exp_50um_vol,
        audit_50um.solid_count,
        sleeve_50um.max_local_tolerance_mm(),
    );

    // Assertions (all 4 intersecting d==0 Booleans must report non-zero min_gap_guard_mm!)
    assert!(audit_sleeve.is_valid && audit_sleeve.solid_count == 1);
    assert!((audit_sleeve.volume_mm3 - expected_sleeve_vol).abs() < 1e-2);
    assert!(
        br_sleeve.min_gap_guard_mm > 0.20 && br_sleeve.min_gap_guard_mm < 0.30,
        "d==0 coaxial 0.25 mm collet cut must detect min_gap_guard_mm ~0.25 mm, got {br_sleeve:?}"
    );
    assert!(
        br_sleeve.max_allowed_fuzzy_mm <= 1.5e-4,
        "0.25 mm collet thin wall must cap max_allowed_fuzzy_mm <= 1.5e-4, got {br_sleeve:?}"
    );
    assert!(sleeve.max_local_tolerance_mm() <= 5e-4);

    assert!(audit_slits.is_valid && audit_slits.solid_count == 1);
    assert!(
        audit_slits.volume_mm3 < audit_sleeve.volume_mm3 - 20.0,
        "3x radial slits must remove material from collet sleeve"
    );
    assert!(
        br_slits.min_gap_guard_mm > 0.20 && br_slits.min_gap_guard_mm < 0.30,
        "d==0 batch slit cut on 0.25 mm sleeve must detect min_gap_guard_mm ~0.25 mm, got {br_slits:?}"
    );
    assert!(slotted.max_local_tolerance_mm() <= 5e-4);
    assert!(
        slotted
            .tessellate(0.15, 0.2)
            .audit_mesh_quality(Some(audit_slits.volume_mm3))
            .watertight,
        "Slotted 0.25 mm collet sleeve must remain watertight"
    );

    assert!(audit_web.is_valid && audit_web.solid_count == 1);
    assert!(
        (audit_web.volume_mm3 - expected_web_vol).abs() < 1e-2,
        "0.4 um web volume mismatch: got {:.6} vs {:.6}",
        audit_web.volume_mm3,
        expected_web_vol
    );
    assert!(
        br_web.min_gap_guard_mm > 3.5e-4 && br_web.min_gap_guard_mm < 4.5e-4,
        "d==0 intersecting cut with 0.4 um floor web must detect min_gap_guard_mm ~4e-4 mm, got {br_web:?}"
    );
    assert!(
        br_web.max_allowed_fuzzy_mm <= 1.0e-4,
        "0.4 um web must cap max_allowed_fuzzy_mm <= 1.0e-4 (0.25 * 4e-4), got {br_web:?}"
    );
    assert!(thin_web.max_local_tolerance_mm() <= 5e-4);

    assert!(audit_50um.is_valid && audit_50um.solid_count == 1);
    assert!((audit_50um.volume_mm3 - exp_50um_vol).abs() < 1e-2);
    assert!(
        br_50um.min_gap_guard_mm > 0.045 && br_50um.min_gap_guard_mm < 0.055,
        "d==0 0.05 mm coaxial web must detect min_gap_guard_mm ~0.05 mm, got {br_50um:?}"
    );
    assert!(
        br_50um.max_allowed_fuzzy_mm <= 3.0e-5,
        "0.05 mm web must tighten max_allowed_fuzzy_mm strictly below scale_cap (<= 3.0e-5 mm), got {br_50um:?}"
    );
    assert!(sleeve_50um.max_local_tolerance_mm() <= 5e-4);
}

/// 09. Small genuine bores (Ø1.5 mm, Ø3.0 mm, Ø6.0 mm — each strictly < 0.5% of part volume)
///     in a large >200,000 mm^3 Hainbuch chuck flange must be preserved strictly across
///     Boolean Cut, UnifySameDomain, DeepHeal, and subsequent coplanar Boss Fuse.
#[test]
fn corpus09_small_genuine_bores_in_large_hainbuch_chuck_flange() {
    let flange = BrepSolid::make_cylinder(60.0, 22.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let v_gross = flange.mass_properties().volume_mm3;
    let bore_1_5 =
        BrepSolid::make_cylinder(0.75, 26.0, [42.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let bore_3_0 =
        BrepSolid::make_cylinder(1.5, 26.0, [-42.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let bore_6_0 = BrepSolid::make_cylinder(3.0, 26.0, [0.0, -2.0, 42.0], [0.0, 1.0, 0.0]).unwrap();

    let v_h15 = PI * 0.75_f64.powi(2) * 22.0; // ~38.88 mm^3 (0.016% of body)
    let v_h30 = PI * 1.5_f64.powi(2) * 22.0; // ~155.51 mm^3 (0.063% of body)
    let v_h60 = PI * 3.0_f64.powi(2) * 22.0; // ~622.04 mm^3 (0.250% of body)
    assert!(v_gross > 200_000.0);
    assert!(v_h15 / v_gross < 0.0005 && v_h30 / v_gross < 0.001 && v_h60 / v_gross < 0.005);

    let drilled = flange
        .cut_many(&[&bore_1_5, &bore_3_0, &bore_6_0])
        .expect("cut 3 small genuine bores");
    let expected_drilled = v_gross - (v_h15 + v_h30 + v_h60);
    let unified = drilled.unify_same_domain().expect("unify drilled flange");
    let (healed, dh_rep) = unified.deep_heal().expect("deep_heal drilled flange");

    // Fuse a coplanar hub boss on top (Y=22..40, OD=64 mm) clear of the pitch-circle bores
    let hub = BrepSolid::make_cylinder(32.0, 18.0, [0.0, 22.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let with_hub = healed.fuse(&hub).expect("fuse hub onto bored flange");
    let expected_final = expected_drilled + PI * 32.0_f64.powi(2) * 18.0;

    let audit_dh = healed.validate_geometry_report();
    let audit_fin = with_hub.validate_geometry_report();
    let sc_dh = healed.audit_surface_continuity();
    let sc_fin = with_hub.audit_surface_continuity();
    eprintln!(
        "[corpus09 small bores] v_gross={:.2} v_drilled={:.2} (exp={:.2}) v_healed={:.2} v_final={:.2} (exp={:.2}) dh_faces={}->{} tol_dh=({:.2e},{:.2e},{:.2e}) tol_fin=({:.2e},{:.2e},{:.2e})",
        v_gross,
        drilled.mass_properties().volume_mm3,
        expected_drilled,
        audit_dh.volume_mm3,
        audit_fin.volume_mm3,
        expected_final,
        dh_rep.before_faces,
        dh_rep.after_faces,
        sc_dh.max_vertex_tol_mm,
        sc_dh.max_edge_tol_mm,
        sc_dh.max_face_tol_mm,
        sc_fin.max_vertex_tol_mm,
        sc_fin.max_edge_tol_mm,
        sc_fin.max_face_tol_mm,
    );

    assert!(audit_dh.is_valid && audit_dh.solid_count == 1);
    assert!((audit_dh.volume_mm3 - expected_drilled).abs() < 0.1);
    assert!(audit_fin.is_valid && audit_fin.solid_count == 1);
    assert!((audit_fin.volume_mm3 - expected_final).abs() < 0.1);
    assert!(healed.max_local_tolerance_mm() <= 5e-4);
    assert!(with_hub.max_local_tolerance_mm() <= 5e-4);

    // Verify all 3 internal cylindrical bore faces (R=0.75, R=1.5, R=3.0) survived intact
    let fin_mesh = with_hub.tessellate(0.2, 0.25);
    for &r in &[0.75_f64, 1.5, 3.0] {
        assert!(
            fin_mesh
                .faces
                .iter()
                .any(|f| f.is_cylindrical && f.is_internal && (f.radius_mm - r).abs() < 0.05),
            "Small genuine bore R={r} mm must survive UnifySameDomain + DeepHeal + Fuse"
        );
    }
}

/// 10. Tangential Booleans (tangent coolant bores to stepped chuck bore, flush coplanar slot,
///     tangent cylinder-to-box Fuse/Cut) and semantic Boolean invariants (Cut / Fuse / Common).
#[test]
fn corpus10_tangential_booleans_and_semantic_invariants() {
    // A. Stepped Hainbuch chuck bore + tangent axial & radial Ø4 mm coolant bores
    let outer = BrepSolid::make_cylinder(40.0, 50.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let bore_lo = BrepSolid::make_cylinder(15.0, 27.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let bore_hi = BrepSolid::make_cylinder(20.0, 27.0, [0.0, 25.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let stepped = outer
        .cut(&bore_lo)
        .expect("lower stepped bore")
        .cut(&bore_hi)
        .expect("upper stepped bore");
    let v_stepped = stepped.mass_properties().volume_mm3;

    // (i) Axial coolant bore Ø4 (R=2) at X=18.0 -> internally tangent to upper R=20 bore at X=20,
    //     while drilling through the lower Y=[0..25] shoulder wall (R=15..20)!
    let axial_coolant =
        BrepSolid::make_cylinder(2.0, 54.0, [18.0, -2.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let with_ax_cool = stepped
        .cut(&axial_coolant)
        .expect("tangent axial coolant bore cut");
    let v_after_ax = with_ax_cool.mass_properties().volume_mm3;
    let expected_ax_removed = PI * 2.0_f64.powi(2) * 25.0; // exact overlap in Y=[0..25], X in [16..20] > R1=15!
    let audit_ax = with_ax_cool.validate_geometry_report();

    // (ii) Radial coolant bore Ø4 (R=2) centered at Y=27.0 (axis +X) -> bottom tangent to Y=25.0 step shoulder!
    let radial_coolant =
        BrepSolid::make_cylinder(2.0, 46.0, [0.0, 27.0, 0.0], [1.0, 0.0, 0.0]).unwrap();
    let with_rad_cool = with_ax_cool
        .cut(&radial_coolant)
        .expect("tangent radial coolant bore to step shoulder");
    let v_after_rad = with_rad_cool.mass_properties().volume_mm3;
    let audit_rad = with_rad_cool.validate_geometry_report();

    // B. Tangent cylinder-to-box Fuse, Cut & Common:
    //    (i) Box [0..20, 0..20, 0..20], cylinder R=10, H=20 at (15, 0, 10) -> tangent to Z=0 & Z=20!
    //        Cutting splits off two corner wedges near (20,*,0) & (20,*,20) -> 3 exact valid solids.
    //    (ii) Box [0..20, 0..20, 0..20], cylinder R=5, H=20 at (15, 0, 10) -> internally tangent to X=20!
    //         Cutting leaves 1 single connected solid with a tangent bore breaking through X=20.
    let bx = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    let tan_cyl = BrepSolid::make_cylinder(10.0, 20.0, [15.0, 0.0, 10.0], [0.0, 1.0, 0.0]).unwrap();
    let fused_tan = bx.fuse(&tan_cyl).expect("tangent cylinder-to-box fuse");
    let cut_tan = bx.cut(&tan_cyl).expect("tangent cylinder-to-box cut");
    let common_tan = bx
        .intersect(&tan_cyl)
        .expect("tangent cylinder-to-box common");

    let tan_bore_x20 =
        BrepSolid::make_cylinder(5.0, 24.0, [15.0, -2.0, 10.0], [0.0, 1.0, 0.0]).unwrap();
    let cut_tan_single = bx
        .cut(&tan_bore_x20)
        .expect("internally tangent cylinder-to-box single-solid cut");
    let audit_ct_single = cut_tan_single.validate_geometry_report();
    let v_ct_single = audit_ct_single.volume_mm3;
    let exp_ct_single = 20.0_f64.powi(3) - PI * 5.0_f64.powi(2) * 20.0;

    let va = bx.mass_properties().volume_mm3;
    let vb = tan_cyl.mass_properties().volume_mm3;
    let vf = fused_tan.mass_properties().volume_mm3;
    let vc = cut_tan.mass_properties().volume_mm3;
    let vi = common_tan.mass_properties().volume_mm3;
    let audit_ft = fused_tan.validate_geometry_report();
    let audit_ct = cut_tan.validate_geometry_report();
    let audit_it = common_tan.validate_geometry_report();

    eprintln!(
        "[corpus10 tangential] stepped={:.2} ax_removed={:.2} (exp={:.2}) rad_removed={:.2} | cyl-box Va={:.1} Vb={:.1} Fuse={:.1} (solids={}) Cut={:.1} (solids={}) Common={:.1} (Va+Vb-Fuse={:.1}) | single-tan-cut={:.2} (exp={:.2}, solids={})",
        v_stepped,
        v_stepped - v_after_ax,
        expected_ax_removed,
        v_after_ax - v_after_rad,
        va,
        vb,
        vf,
        audit_ft.solid_count,
        vc,
        audit_ct.solid_count,
        vi,
        va + vb - vf,
        v_ct_single,
        exp_ct_single,
        audit_ct_single.solid_count,
    );

    assert!(audit_ax.is_valid && audit_ax.solid_count == 1);
    assert!(
        ((v_stepped - v_after_ax) - expected_ax_removed).abs() < 1.0,
        "Tangent axial coolant bore removed volume mismatch: got {:.2} vs {:.2}",
        v_stepped - v_after_ax,
        expected_ax_removed
    );
    assert!(audit_rad.is_valid && audit_rad.solid_count == 1);
    assert!(
        v_after_ax - v_after_rad > 200.0,
        "Tangent radial coolant bore must remove >200 mm^3 (got {:.2})",
        v_after_ax - v_after_rad
    );
    assert!(
        with_rad_cool
            .tessellate(0.2, 0.25)
            .audit_mesh_quality(Some(v_after_rad))
            .watertight,
        "Stepped chuck with tangent axial & radial coolant bores must be watertight"
    );

    assert!(audit_ft.is_valid && audit_ft.solid_count == 1);
    assert!(vf > va.max(vb) && vf < va + vb);
    assert!(audit_ct.is_valid && audit_ct.solid_count == 3);
    assert!(vc < va && vc > 0.0);
    assert!(audit_ct_single.is_valid && audit_ct_single.solid_count == 1);
    assert!((v_ct_single - exp_ct_single).abs() < 1.0);
    assert!(audit_it.is_valid && audit_it.solid_count == 1);
    assert!(vi > 0.0 && vi <= va.min(vb) + 1e-3);
    // Exact inclusion-exclusion identity: V(A u B) + V(A n B) == V(A) + V(B) and V(A \ B) + V(A n B) == V(A)
    assert!(((vf + vi) - (va + vb)).abs() < 1.0);
    assert!(((vc + vi) - va).abs() < 1.0);
}

/// 11. Thin-wall shells (0.2 mm / 0.5 mm precision cups & multi-thickness shells, plus
///     micro-thin 0.0005 mm / 0.002 mm shells where hardcoded `Tol = 1e-3 mm` >= wall thickness!).
#[test]
fn corpus11_thin_wall_shells_and_collet_webs() {
    // A. 0.2 mm uniform thin-wall shell on 20x20x20 mm precision housing
    let cup = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    let cm = cup.tessellate(0.2, 0.25);
    let top_fid = cm
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top face")
        .id;
    let bot_fid = cm
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.9)
        .expect("bot face")
        .id;

    let sh_02 = cup.shell(&[top_fid], 0.2).expect("0.2 mm uniform shell");
    let v_02 = sh_02.mass_properties().volume_mm3;
    let exp_02 = 20.0_f64.powi(3) - 19.6 * 19.8 * 19.6; // 393.472 mm^3
    let tol_02 = sh_02.max_local_tolerance_mm();

    // B. Multi-thickness thin-wall shell: 0.2 mm walls, 0.5 mm floor
    let sh_multi = cup
        .multi_thickness_shell(&[top_fid], 0.2, &[(bot_fid, 0.5)])
        .expect("0.2 mm / 0.5 mm multi-thickness shell");
    let v_multi = sh_multi.mass_properties().volume_mm3;
    let exp_multi = 20.0_f64.powi(3) - 19.6 * 19.5 * 19.6; // 508.72 mm^3
    let tol_multi = sh_multi.max_local_tolerance_mm();

    // C. Micro-thin 0.002 mm (2 um) shells on 1.0x1.0x1.0 mm micro-housing across all 3 shell
    //    entry points (`shell`, `multi_thickness_shell`, `make_ruled_surface`):
    //    With old hardcoded `Tol = 1e-3 mm`, tolerance was 50% of the entire wall thickness!
    //    With scaled offset tolerance, all 3 succeed with exact volume and `max_local_tol <= 1e-5 mm`
    //    (200x tighter than Baseline 1e-3 mm and 200x below wall thickness!).
    let micro_box = BrepSolid::make_box([1.0, 1.0, 1.0], [0.0, 0.0, 0.0]).unwrap();
    let mm = micro_box.tessellate(0.05, 0.2);
    let m_top = mm
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("micro top")
        .id;
    let m_bot = mm
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.9)
        .expect("micro bot")
        .id;
    let micro_sh = micro_box
        .shell(&[m_top], 0.002)
        .expect("0.002 mm micro-shell must succeed with scaled offset tolerance");
    let micro_multi = micro_box
        .multi_thickness_shell(&[m_top], 0.002, &[(m_bot, 0.005)])
        .expect("0.002/0.005 mm micro multi-shell must succeed");

    // D. Micro-thin 0.002 mm ruled surface shell (1.0x1.0 mm loops, H=1.0 mm)
    let loop_a = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 0.0, 1.0],
        [0.0, 0.0, 1.0],
    ];
    let loop_b = [
        [0.0, 1.0, 0.0],
        [1.0, 1.0, 0.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ];
    let ruled_thin = BrepSolid::make_ruled_surface(&loop_a, &loop_b, 0.002)
        .expect("0.002 mm ruled surface shell must succeed");

    // E. Realistic 0.25 mm thin-walled cylindrical Hainbuch cup shell (OD=30, H=25, open top)
    let cyl_cup = BrepSolid::make_cylinder(15.0, 25.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let cyl_mesh = cyl_cup.tessellate(0.2, 0.25);
    let cyl_top = cyl_mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("cyl top")
        .id;
    let cyl_shelled = cyl_cup
        .shell(&[cyl_top], 0.25)
        .expect("0.25 mm cylindrical collet cup shell");
    let exp_cyl_sh = PI * 15.0_f64.powi(2) * 25.0 - PI * 14.75_f64.powi(2) * 24.75;
    let v_cyl_sh = cyl_shelled.mass_properties().volume_mm3;

    // F. Sub-micron 0.0005 mm shell (below OCCT BRepOffset internal resolution) must fail closed
    //    or produce valid bounded geometry — NEVER silently return an invalid or inflated solid.
    let sub_box = BrepSolid::make_box([0.5, 0.5, 0.5], [0.0, 0.0, 0.0]).unwrap();
    let sub_m = sub_box.tessellate(0.025, 0.2);
    let sub_top = sub_m
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("sub top")
        .id;
    let sub_res = sub_box.shell(&[sub_top], 0.0005);
    if let Ok(ref s) = sub_res {
        assert!(s.validate_geometry_report().is_valid);
        assert!(s.max_local_tolerance_mm() < 0.0005);
    }

    let exp_ms = 1.0_f64.powi(3) - 0.996 * 0.998 * 0.996;
    let exp_mms = 1.0_f64.powi(3) - 0.996 * 0.995 * 0.996;
    let exp_rt = 1.0_f64.powi(3) - 0.996 * 1.0 * 0.996;
    eprintln!(
        "[corpus11 thin shells] 0.2mm: vol={:.3} (exp={:.3}) tol={:.2e} | multi(0.2/0.5): vol={:.3} (exp={:.3}) tol={:.2e} | cyl_0.25mm: vol={:.3} (exp={:.3}) tol={:.2e} | micro_2um_shell: vol={:.6} (exp={:.6}) tol={:.2e} | micro_2um_multi: vol={:.6} (exp={:.6}) tol={:.2e} | ruled_2um: vol={:.6} (exp={:.6}) tol={:.2e}",
        v_02,
        exp_02,
        tol_02,
        v_multi,
        exp_multi,
        tol_multi,
        v_cyl_sh,
        exp_cyl_sh,
        cyl_shelled.max_local_tolerance_mm(),
        micro_sh.mass_properties().volume_mm3,
        exp_ms,
        micro_sh.max_local_tolerance_mm(),
        micro_multi.mass_properties().volume_mm3,
        exp_mms,
        micro_multi.max_local_tolerance_mm(),
        ruled_thin.mass_properties().volume_mm3,
        exp_rt,
        ruled_thin.max_local_tolerance_mm(),
    );

    assert!(sh_02.validate_geometry_report().is_valid);
    assert!((v_02 - exp_02).abs() < 1.0 && v_02 < 8000.0);
    assert!(
        tol_02 <= 2e-4,
        "0.2 mm shell tolerance {tol_02:.2e} must stay <= 2e-4 mm"
    );

    assert!(sh_multi.validate_geometry_report().is_valid);
    assert!((v_multi - exp_multi).abs() < 1.0 && v_multi < 8000.0);
    assert!(
        tol_multi <= 2e-4,
        "0.2/0.5 mm multi-shell tolerance {tol_multi:.2e} must stay <= 2e-4 mm"
    );

    assert!(cyl_shelled.validate_geometry_report().is_valid);
    assert!((v_cyl_sh - exp_cyl_sh).abs() < 2.0 && v_cyl_sh < PI * 15.0_f64.powi(2) * 25.0);
    assert!(cyl_shelled.max_local_tolerance_mm() <= 2e-4);

    assert!(micro_sh.validate_geometry_report().is_valid);
    let v_ms = micro_sh.mass_properties().volume_mm3;
    assert!((v_ms - exp_ms).abs() / exp_ms < 1e-3 && v_ms < 1.0);
    assert!(
        micro_sh.max_local_tolerance_mm() <= 2e-5,
        "0.002 mm micro-shell max B-Rep tolerance ({:.2e}) must remain <= 2e-5 mm (50x tighter than old 1e-3)",
        micro_sh.max_local_tolerance_mm()
    );

    assert!(micro_multi.validate_geometry_report().is_valid);
    let v_mms = micro_multi.mass_properties().volume_mm3;
    assert!((v_mms - exp_mms).abs() / exp_mms < 1e-3 && v_mms < 1.0);
    assert!(micro_multi.max_local_tolerance_mm() <= 2e-5);

    assert!(ruled_thin.validate_geometry_report().is_valid);
    let v_rt = ruled_thin.mass_properties().volume_mm3;
    assert!((v_rt - exp_rt).abs() / exp_rt < 1e-3 && v_rt < 1.0);
    assert!(ruled_thin.max_local_tolerance_mm() <= 2e-5);
}

/// 12. `ShapeFix` `MaxTolerance` budget cap & `deep_heal` micro-feature preservation:
///     a genuine 5 um (0.005 mm < old blanket 1e-2 mm!) micro-chamfer and Ø2 mm lube bore
///     on a Hainbuch precision jaw MUST NOT be collapsed or tolerance-inflated by `deep_heal`.
#[test]
fn corpus12_shapefix_max_tolerance_cap_and_deep_heal_precision() {
    let jaw = BrepSolid::make_box([50.0, 20.0, 50.0], [0.0, 0.0, 0.0]).unwrap();
    let jm = jaw.tessellate(0.2, 0.25);
    let top_edge = jm
        .edges
        .iter()
        .find(|e| (e.midpoint[1] - 20.0).abs() < 0.1 && (e.midpoint[2] - 50.0).abs() < 0.1)
        .expect("top-front edge");
    // Genuine 0.005 mm (5 um) micro-chamfer — strictly smaller than old blanket 1e-2 mm MaxTolerance!
    let chamfered = jaw
        .chamfer(&[top_edge.id], 0.005)
        .expect("0.005 mm micro-chamfer");
    let lube_bore =
        BrepSolid::make_cylinder(1.0, 24.0, [25.0, -2.0, 25.0], [0.0, 1.0, 0.0]).unwrap();
    let part = chamfered.cut(&lube_bore).expect("Ø2 mm lube bore");

    let before_audit = part.validate_geometry_report();
    let before_sc = part.audit_surface_continuity();
    let (healed, dh) = part.deep_heal().expect("deep_heal micro-chamfered jaw");
    let after_audit = healed.validate_geometry_report();
    let after_sc = healed.audit_surface_continuity();
    let after_max_tol = healed.max_local_tolerance_mm();

    eprintln!(
        "[corpus12 ShapeFix/DeepHeal 5um chamfer] faces={}->{} edges={}->{} vol={:.6}->{:.6} (delta={:.3e}) before_tol=({:.2e},{:.2e},{:.2e}) after_tol=({:.2e},{:.2e},{:.2e})",
        before_audit.face_count,
        after_audit.face_count,
        before_audit.edge_count,
        after_audit.edge_count,
        before_audit.volume_mm3,
        after_audit.volume_mm3,
        (after_audit.volume_mm3 - before_audit.volume_mm3).abs(),
        before_sc.max_vertex_tol_mm,
        before_sc.max_edge_tol_mm,
        before_sc.max_face_tol_mm,
        after_sc.max_vertex_tol_mm,
        after_sc.max_edge_tol_mm,
        after_sc.max_face_tol_mm,
    );

    assert!(dh.is_valid_after && after_audit.is_valid && after_audit.solid_count == 1);
    assert_eq!(
        after_audit.face_count, before_audit.face_count,
        "deep_heal must NOT collapse the genuine 5 um chamfer face or Ø2 mm bore (before={}, after={})",
        before_audit.face_count, after_audit.face_count
    );
    assert!(
        (after_audit.volume_mm3 - before_audit.volume_mm3).abs() < 1e-2,
        "deep_heal volume drift exceeded budget: before={:.6}, after={:.6}",
        before_audit.volume_mm3,
        after_audit.volume_mm3
    );
    assert!(
        after_max_tol <= 5e-4,
        "deep_heal ShapeFix MaxTolerance must be capped strictly <= 5e-4 mm (got {after_max_tol:.2e} mm)"
    );

    // B. Unbounded ShapeFix MaxTolerance repro across BOTH 50 um (finalize_solid default 1.0 mm)
    //    AND 5 um (deep_heal old blanket 1e-2 mm) perturbed BREP vertices:
    //    With policy-bounded MaxTolerance (<= 5e-4 mm), `finalize_solid` MUST reject BOTH
    //    50 um AND 5 um vertex defects instead of silently inflating vertex tolerance!
    let clean_box = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    for &(label, delta_mm) in &[("50um", 0.05_f64), ("5um", 0.005_f64)] {
        let brep_path =
            std::env::temp_dir().join(format!("hainbuch_corpus12_perturbed_{label}.brep"));
        clean_box
            .export_brep(&brep_path)
            .expect("export clean brep");
        let raw_brep = std::fs::read_to_string(&brep_path).expect("read brep text");
        let mut lines: Vec<String> = raw_brep.lines().map(ToString::to_string).collect();
        let mut perturbed = false;
        for i in 0..lines.len().saturating_sub(2) {
            if lines[i].trim() == "Ve" {
                let parts: Vec<&str> = lines[i + 2].split_whitespace().collect();
                if parts.len() == 3 {
                    if let (Ok(x), Ok(y), Ok(z)) = (
                        parts[0].parse::<f64>(),
                        parts[1].parse::<f64>(),
                        parts[2].parse::<f64>(),
                    ) {
                        lines[i + 2] = format!("{:.15} {:.15} {:.15}", x + delta_mm, y, z);
                        perturbed = true;
                        break;
                    }
                }
            }
        }
        assert!(perturbed, "must locate and perturb a vertex in BREP file");
        let perturbed_text = format!("{}\n", lines.join("\n"));
        std::fs::write(&brep_path, perturbed_text).expect("write perturbed brep");
        let imp_res = BrepSolid::import_brep(&brep_path);
        let _ = std::fs::remove_file(&brep_path);

        match &imp_res {
            Ok(s) => {
                let sc = s.audit_surface_continuity();
                eprintln!(
                    "[corpus12-B {label} perturbed BREP] import_brep SUCCEEDED (BUG if tol ballooned!): max_tol=(v={:.4e}, e={:.4e}, f={:.4e}) valid={}",
                    sc.max_vertex_tol_mm,
                    sc.max_edge_tol_mm,
                    sc.max_face_tol_mm,
                    s.validate_geometry_report().is_valid,
                );
                assert!(
                    s.max_local_tolerance_mm() <= 5e-4,
                    "finalize_solid ShapeFix_Shape must NEVER silently inflate B-Rep tolerance to {:.4e} mm to mask a {label} defect!",
                    s.max_local_tolerance_mm()
                );
            }
            Err(err) => {
                eprintln!(
                    "[corpus12-B {label} perturbed BREP] import_brep rejected fail-closed as expected: {:?}",
                    err
                );
            }
        }
    }
}

/// 13. `UnifySameDomain` merge face-history verification:
///     whenever two coplanar faces merge into one output face `oid`, `operation_history()`
///     MUST emit BOTH parent entries (`F1 -> oid` and `F2 -> oid`) and drop neither parent.
#[test]
fn corpus13_unify_same_domain_merge_face_history_both_parents() {
    // Case A: Two touching 20x20x20 boxes fused along X=20 -> 4 coplanar pairs merge (A+B -> oid)
    let left = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    let right = BrepSolid::make_box([20.0, 20.0, 20.0], [20.0, 0.0, 0.0]).unwrap();
    let fused = left.fuse(&right).expect("coplanar fuse");
    let f_audit = fused.validate_geometry_report();
    let f_hist = fused.operation_history();
    let mut parents_per_out_fuse: HashMap<u32, Vec<(FaceHistoryRole, u32)>> = HashMap::new();
    for e in &f_hist.entries {
        parents_per_out_fuse
            .entry(e.out_face_id)
            .or_default()
            .push((e.role, e.source_id));
    }
    let merged_ab_count = parents_per_out_fuse
        .values()
        .filter(|ps| {
            ps.iter().any(|(r, _)| *r == FaceHistoryRole::FromInputA)
                && ps.iter().any(|(r, _)| *r == FaceHistoryRole::FromInputB)
        })
        .count();
    eprintln!(
        "[corpus13-A fuse merge] faces={} entries={} merged_AB_faces={} del_a={:?} del_b={:?}",
        f_audit.face_count,
        f_hist.entries.len(),
        merged_ab_count,
        f_hist.deleted_a_faces,
        f_hist.deleted_b_faces,
    );

    // Case B: Split top face of 40x20x40 box -> explicit `unify_same_domain()` merges 2 A-faces -> 1 oid
    let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).unwrap();
    let bmesh = bx.tessellate(0.2, 0.25);
    let top_fid = bmesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.9)
        .expect("top face")
        .id;
    let split = bx
        .split_face(top_fid, &PlaneFrame::right())
        .expect("split top face");
    assert_eq!(split.mass_properties().num_faces, 7);
    let unified = split.unify_same_domain().expect("unify split box");
    let u_audit = unified.validate_geometry_report();
    let u_hist = unified.operation_history();
    let mut parents_per_out_unify: HashMap<u32, Vec<u32>> = HashMap::new();
    for e in &u_hist.entries {
        if e.role == FaceHistoryRole::FromInputA {
            parents_per_out_unify
                .entry(e.out_face_id)
                .or_default()
                .push(e.source_id);
        }
    }
    let merged_aa_faces = parents_per_out_unify
        .values()
        .filter(|ps| ps.len() >= 2)
        .count();
    eprintln!(
        "[corpus13-B unify_same_domain] faces={} entries={} merged_AA_faces={} del_a={:?}",
        u_audit.face_count,
        u_hist.entries.len(),
        merged_aa_faces,
        u_hist.deleted_a_faces,
    );

    // Case C: Two separate coplanar bosses on base plate bridged by a third fused coplanar boss
    //         -> 2 faces from A + 1 face from B merge into 1 unified top face!
    let base = BrepSolid::make_box([60.0, 10.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    let boss1 = BrepSolid::make_box([15.0, 10.0, 20.0], [5.0, 10.0, 0.0]).unwrap();
    let boss2 = BrepSolid::make_box([15.0, 10.0, 20.0], [40.0, 10.0, 0.0]).unwrap();
    let two_bosses = base
        .fuse(&boss1)
        .expect("boss1")
        .fuse(&boss2)
        .expect("boss2");
    let bridge = BrepSolid::make_box([20.0, 10.0, 20.0], [20.0, 10.0, 0.0]).unwrap();
    let bridged = two_bosses.fuse(&bridge).expect("fuse coplanar bridge");
    let br_hist = bridged.operation_history();
    let mut parents_per_out_bridge: HashMap<u32, Vec<(FaceHistoryRole, u32)>> = HashMap::new();
    for e in &br_hist.entries {
        parents_per_out_bridge
            .entry(e.out_face_id)
            .or_default()
            .push((e.role, e.source_id));
    }
    let max_parents_on_one_face = parents_per_out_bridge
        .values()
        .map(|v| v.len())
        .max()
        .unwrap_or(0);
    let has_3parent_top_merge = parents_per_out_bridge.values().any(|ps| {
        let a_cnt = ps
            .iter()
            .filter(|(r, _)| *r == FaceHistoryRole::FromInputA)
            .count();
        let b_cnt = ps
            .iter()
            .filter(|(r, _)| *r == FaceHistoryRole::FromInputB)
            .count();
        a_cnt >= 2 && b_cnt >= 1
    });
    eprintln!(
        "[corpus13-C 3-way coplanar bridge merge] faces={} entries={} max_parents={} has_3parent_top={} del_a={:?} del_b={:?}",
        bridged.validate_geometry_report().face_count,
        br_hist.entries.len(),
        max_parents_on_one_face,
        has_3parent_top_merge,
        br_hist.deleted_a_faces,
        br_hist.deleted_b_faces,
    );

    assert_eq!(f_audit.face_count, 6);
    assert_eq!(
        merged_ab_count, 4,
        "4 coplanar merged faces in touching-box fuse must each record BOTH A and B parents (got {merged_ab_count})"
    );
    assert_eq!(u_audit.face_count, 6);
    assert_eq!(
        merged_aa_faces, 1,
        "Split-box unify_same_domain must record BOTH A parent faces for the merged top face (got {merged_aa_faces})"
    );
    assert!(
        u_hist.deleted_a_faces.is_empty(),
        "Merged split top face parents must not be falsely marked deleted: {:?}",
        u_hist.deleted_a_faces
    );
    assert!(
        has_3parent_top_merge,
        "3-way coplanar bridge merge must record >=2 FromInputA + >=1 FromInputB parents on the unified top face"
    );

    // Case D: Coaxial cylindrical face merge (two stacked R=20 cylinders fused at Y=20 -> 1 unified OD face)
    let cyl_bot = BrepSolid::make_cylinder(20.0, 20.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let cyl_top = BrepSolid::make_cylinder(20.0, 20.0, [0.0, 20.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let cyl_fused = cyl_bot
        .fuse(&cyl_top)
        .expect("stacked coaxial cylinder fuse");
    let cf_audit = cyl_fused.validate_geometry_report();
    let cf_hist = cyl_fused.operation_history();
    let mut parents_per_out_cyl: HashMap<u32, Vec<(FaceHistoryRole, u32)>> = HashMap::new();
    for e in &cf_hist.entries {
        parents_per_out_cyl
            .entry(e.out_face_id)
            .or_default()
            .push((e.role, e.source_id));
    }
    let merged_cyl_ab = parents_per_out_cyl
        .values()
        .filter(|ps| {
            ps.iter().any(|(r, _)| *r == FaceHistoryRole::FromInputA)
                && ps.iter().any(|(r, _)| *r == FaceHistoryRole::FromInputB)
        })
        .count();
    eprintln!(
        "[corpus13-D coaxial cyl merge] faces={} entries={} merged_AB_cyl={} del_a={:?} del_b={:?}",
        cf_audit.face_count,
        cf_hist.entries.len(),
        merged_cyl_ab,
        cf_hist.deleted_a_faces,
        cf_hist.deleted_b_faces,
    );
    assert_eq!(
        cf_audit.face_count, 3,
        "Two stacked equal-radius cylinders must unify into 3 faces (bot, top, unified OD)"
    );
    assert_eq!(
        merged_cyl_ab, 1,
        "Coaxial cylindrical face merge must record BOTH FromInputA and FromInputB parent entries"
    );
}
