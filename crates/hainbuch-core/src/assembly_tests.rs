use super::*;

#[test]
fn sample_chuck_assembly_builds_without_collision_and_generates_bom() {
    let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    let out = asm.solve_and_build(0.25);
    assert_eq!(out.components.len(), 4);
    assert_eq!(out.bom.len(), 4);
    assert!(out.total_mass_grams > 1000.0);
    let hits: Vec<_> = out
        .collisions
        .iter()
        .filter(|c| c.report.interferes)
        .collect();
    assert!(
        hits.is_empty(),
        "expected 0 collisions in default assembly, got: {:?}",
        hits
    );
    assert!(out.compound_solid.is_some());
    let csv = bom_to_csv(&out.bom);
    assert!(csv.contains("HB-1001-DN110"));
}

#[test]
fn mate_collision_detected_when_components_overlap() {
    let mut asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    // Force collet down into flange so they overlap volumetrically
    for m in &mut asm.mates {
        if let MateKind::Distance { distance_mm, .. } = &mut m.kind {
            if *distance_mm > 20.0 {
                *distance_mm = 10.0;
            }
        }
    }
    let out = asm.solve_and_build(0.3);
    let hits: Vec<_> = out
        .collisions
        .iter()
        .filter(|c| c.report.interferes)
        .collect();
    assert!(
        !hits.is_empty(),
        "expected volumetric collision when collet overlaps flange"
    );
    assert!(hits[0].report.interference_volume_mm3 > 100.0);
}

#[test]
fn hcasm_json_roundtrip_and_exploded_view() {
    let mut asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    asm.exploded_factor = 1.0;
    let json = serde_json::to_string(&asm).unwrap();
    let loaded = AssemblyDocument::from_json_str(&json).unwrap();
    assert_eq!(loaded.components.len(), 4);
    assert_eq!(loaded.mates.len(), 5);
    let out = loaded.solve_and_build(0.3);
    // Collet should be exploded higher than its assembled Y=36.5
    assert!(out.components[1].translation_mm[1] > 50.0);
}

#[test]
fn subassembly_limit_gear_mates_clearance_and_cog() {
    let mut sub = AssemblyDocument::empty("SubSpindle");
    let base_part = PartDocument::sample_hainbuch_flange();
    sub.add_part_component(
        "FlanschSub",
        "SUB-01",
        base_part.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7, 0.7, 0.75],
    );

    let mut top = AssemblyDocument::empty("TopMachine");
    let c1 = top.add_subassembly_component(
        "SpindelBaugruppe",
        "ASM-100",
        sub,
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7, 0.7, 0.75],
    );
    let c2 = top.add_part_component(
        "Gegenstueck",
        "PRT-200",
        base_part,
        [0.0, 200.0, 0.0],
        [0.0; 3],
        false,
        [0.8, 0.2, 0.2],
    );
    top.add_mate(
        "LimitY",
        c1,
        c2,
        MateKind::LimitDistance {
            axis: MateAxis::Y,
            min_mm: 70.0,
            max_mm: 120.0,
        },
    );
    top.add_mate(
        "GearY",
        c1,
        c2,
        MateKind::GearRatio {
            axis: MateAxis::Y,
            ratio: 2.0,
        },
    );

    let out = top.solve_and_build(0.35);
    assert_eq!(out.components.len(), 2);
    assert!(out.mate_residual_mm < 1e-4);
    assert!((out.components[1].translation_mm[1] - 120.0).abs() < 1e-3);
    assert!(out.min_clearance_mm.unwrap_or(0.0) > 10.0);
    assert!(out.center_of_gravity_mm[1] > 40.0);
    assert_eq!(out.dof_status.get(&c1), Some(&ComponentDofStatus::Fixed));
}

#[test]
fn jacobian_solver_detects_redundant_and_conflicting_mates_with_true_dof() {
    let base_part = PartDocument::sample_hainbuch_flange();

    // Case 1: TWO duplicate Coincident(Y) mates MUST NOT falsely report 0 remaining DOF!
    // Rank of two identical Coincident(Y) mates is 3 -> remaining DOF = 3, status = OverConstrained.
    let mut red_asm = AssemblyDocument::empty("RedundantTest");
    let a = red_asm.add_part_component(
        "Base",
        "A",
        base_part.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let b = red_asm.add_part_component(
        "PartB",
        "B",
        base_part.clone(),
        [10.0, 50.0, 0.0],
        [5.0, 0.0, 0.0],
        false,
        [0.8; 3],
    );
    red_asm.add_mate(
        "Coinc1",
        a,
        b,
        MateKind::Coincident {
            axis: MateAxis::Y,
            offset_mm: 20.0,
        },
    );
    red_asm.add_mate(
        "Coinc2_Dup",
        a,
        b,
        MateKind::Coincident {
            axis: MateAxis::Y,
            offset_mm: 20.0,
        },
    );
    let out_red = red_asm.solve_and_build(0.4);
    assert_eq!(out_red.solve_status, AssemblySolveStatus::OverConstrained);
    assert_eq!(
        out_red.total_remaining_dof, 3,
        "duplicate Coincident(Y) must leave 3 DOF, not 0"
    );
    assert_eq!(
        out_red.dof_status.get(&b),
        Some(&ComponentDofStatus::UnderConstrained(3))
    );
    assert_eq!(out_red.mate_diagnostics[0].status, MateStatus::Satisfied);
    assert_eq!(out_red.mate_diagnostics[1].status, MateStatus::Redundant);
    assert!(out_red.mate_residual_mm < 1e-4);

    // Case 2: Conflicting Distance(Y, 40) + Distance(Y, 80) MUST report Inconsistent + Conflicting mates!
    let mut conf_asm = AssemblyDocument::empty("ConflictTest");
    let ca = conf_asm.add_part_component(
        "Base",
        "A",
        base_part.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let cb = conf_asm.add_part_component(
        "PartB",
        "B",
        base_part,
        [0.0, 50.0, 0.0],
        [0.0; 3],
        false,
        [0.8; 3],
    );
    conf_asm.add_mate(
        "Dist40",
        ca,
        cb,
        MateKind::Distance {
            axis: MateAxis::Y,
            distance_mm: 40.0,
        },
    );
    conf_asm.add_mate(
        "Dist80",
        ca,
        cb,
        MateKind::Distance {
            axis: MateAxis::Y,
            distance_mm: 80.0,
        },
    );
    let out_conf = conf_asm.solve_and_build(0.4);
    assert_eq!(out_conf.solve_status, AssemblySolveStatus::Inconsistent);
    assert!(out_conf.mate_residual_mm > 15.0);
    assert!(out_conf
        .mate_diagnostics
        .iter()
        .all(|d| d.status == MateStatus::Conflicting));
}

#[test]
fn geometric_3d_local_frame_mates_align_rotated_anchors_and_separate_residuals() {
    let base_part = PartDocument::sample_hainbuch_flange();
    let mut asm = AssemblyDocument::empty("Rotated3DMateTest");
    let rot_a = [30.0, 10.0, 45.0];
    let a = asm.add_part_component(
        "TiltedBase",
        "A",
        base_part.clone(),
        [15.0, -5.0, 8.0],
        rot_a,
        true,
        [0.7; 3],
    );
    let b = asm.add_part_component(
        "FreeSpindle",
        "B",
        base_part,
        [80.0, -40.0, 50.0],
        [20.0, -35.0, 15.0],
        false,
        [0.8; 3],
    );

    let anc_a = MateAnchor::new([10.0, 20.0, 5.0], [0.0, 1.0, 0.0]);
    let anc_b = MateAnchor::new([0.0, -15.0, 0.0], [0.0, 1.0, 0.0]);
    asm.add_geometric_mate(
        "GeoConcentric",
        a,
        b,
        MateKind::Concentric { axis: MateAxis::Y },
        Some(anc_a),
        Some(anc_b),
    );
    asm.add_geometric_mate(
        "GeoDist12",
        a,
        b,
        MateKind::Distance {
            axis: MateAxis::Y,
            distance_mm: 12.0,
        },
        Some(anc_a),
        Some(anc_b),
    );

    let out = asm.solve_and_build(0.4);
    assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
    assert_eq!(
        out.total_remaining_dof, 1,
        "expected 1 spin DOF around tilted 3D axis"
    );
    assert!(
        out.mate_residual_mm < 1e-4,
        "linear residual too high: {} mm",
        out.mate_residual_mm
    );
    assert!(
        out.mate_angular_residual_deg < 1e-3,
        "angular residual too high: {} deg",
        out.mate_angular_residual_deg
    );

    // Verify exact 3D world-space alignment of the two local anchors
    let qa = Quat::from_euler_xyz_deg(rot_a);
    let qb = Quat::from_euler_xyz_deg(out.components[1].rotation_deg);
    let wa_n = qa.rot_vec(anc_a.axis);
    let wb_n = qb.rot_vec(anc_b.axis);
    assert!(
        (v3_dot(wa_n, wb_n) - 1.0).abs() < 1e-5,
        "3D axes not aligned"
    );

    let wa_p = v3_add([15.0, -5.0, 8.0], qa.rot_vec(anc_a.origin_mm));
    let wb_p = v3_add(
        out.components[1].translation_mm,
        qb.rot_vec(anc_b.origin_mm),
    );
    let sep = v3_sub(wb_p, wa_p);
    let expected_sep = [wa_n[0] * 12.0, wa_n[1] * 12.0, wa_n[2] * 12.0];
    let pos_err = v3_dot(v3_sub(sep, expected_sep), v3_sub(sep, expected_sep)).sqrt();
    assert!(pos_err < 1e-3, "3D anchor offset error: {} mm", pos_err);
}

#[test]
fn revolute_leaves_only_axial_rotation_free_and_slider_leaves_only_axial_translation_free() {
    let base_part = PartDocument::sample_hainbuch_flange();

    // 1. REVOLUTE JOINT: perturb axial Y, transverse X/Z, tilt X/Z, AND spin around Y (37 deg & -112 deg)
    for &spin_deg in &[37.0_f64, -112.0_f64] {
        let mut asm = AssemblyDocument::empty("RevoluteDofTest");
        let a = asm.add_part_component(
            "Base",
            "A",
            base_part.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let b = asm.add_part_component(
            "Rotor",
            "B",
            base_part.clone(),
            [15.0, 42.0, -9.0],
            [18.0, spin_deg, -14.0],
            false,
            [0.8; 3],
        );
        asm.add_mate(
            "HingeY",
            a,
            b,
            MateKind::Revolute {
                axis: MateAxis::Y,
                axial_offset_mm: 20.0,
            },
        );
        let out = asm.solve_and_build(0.5);
        assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
        assert_eq!(
            out.total_remaining_dof, 1,
            "Revolute must leave exactly 1 rotational DOF"
        );
        assert!(out.mate_residual_mm < 1e-4);
        assert!(out.mate_angular_residual_deg < 1e-3);
        // Axial position MUST be locked to 20.0 mm, transverse to 0.0 mm
        let p = out.components[1].translation_mm;
        assert!(
            (p[0]).abs() < 1e-3 && (p[1] - 20.0).abs() < 1e-3 && (p[2]).abs() < 1e-3,
            "Revolute translation not locked: {:?}",
            p
        );
        // Verify exact SO(3) axis alignment (zero tilt) and preserved free spin around Y
        // (checked via quaternion invariants rather than Euler branches which flip at |ry|>90 deg!)
        let qb = Quat::from_euler_xyz_deg(out.components[1].rotation_deg);
        let wb_n = qb.rot_vec([0.0, 1.0, 0.0]);
        assert!(
            wb_n[1] > 0.99999,
            "Revolute tilt not zeroed: world axis = {:?}",
            wb_n
        );
        let solved_spin =
            twist_between_frames(Quat::IDENTITY, [0.0, 1.0, 0.0], qb, [0.0, 1.0, 0.0]).to_degrees();
        let spin_diff = wrap_rad((solved_spin - spin_deg).to_radians())
            .to_degrees()
            .abs();
        assert!(
            spin_diff < 25.0,
            "Revolute should leave spin free near {spin_deg}, got {solved_spin}"
        );
    }

    // 2. SLIDER (PRISMATIC) JOINT: perturb axial Y (25 mm & 95 mm), transverse X/Z, AND all 3 rotations
    for &slide_y in &[25.0_f64, 95.0_f64] {
        let mut asm = AssemblyDocument::empty("SliderDofTest");
        let a = asm.add_part_component(
            "Rail",
            "A",
            base_part.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let b = asm.add_part_component(
            "Carriage",
            "B",
            base_part.clone(),
            [12.0, slide_y, -8.0],
            [15.0, 40.0, -12.0],
            false,
            [0.8; 3],
        );
        asm.add_mate(
            "SlideY",
            a,
            b,
            MateKind::Slider {
                axis: MateAxis::Y,
                angle_deg: 0.0,
            },
        );
        let out = asm.solve_and_build(0.5);
        assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
        assert_eq!(
            out.total_remaining_dof, 1,
            "Slider must leave exactly 1 translational DOF"
        );
        assert!(out.mate_residual_mm < 1e-4);
        assert!(out.mate_angular_residual_deg < 1e-3);
        // Transverse X, Z locked to 0; axial Y MUST stay free at slide_y!
        let p = out.components[1].translation_mm;
        assert!(
            p[0].abs() < 1e-3 && p[2].abs() < 1e-3,
            "Slider transverse not locked: {:?}",
            p
        );
        assert!(
            (p[1] - slide_y).abs() < 1e-3,
            "Slider must preserve free axial position {slide_y}, got {}",
            p[1]
        );
        // ALL 3 rotations (including axial spin!) MUST be locked to 0 deg!
        let r = out.components[1].rotation_deg;
        assert!(
            r[0].abs() < 1e-2 && r[1].abs() < 1e-2 && r[2].abs() < 1e-2,
            "Slider must lock all 3 rotations: {:?}",
            r
        );
    }

    // 3. 170-deg INVERTED AXIS MUST ALIGN TO +axis (NEVER CONVERGE TO 180-deg ANTIPARALLEL!)
    let mut inv_asm = AssemblyDocument::empty("InvertedAxisTest");
    let a = inv_asm.add_part_component(
        "Base",
        "A",
        base_part.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let b = inv_asm.add_part_component(
        "Flipped",
        "B",
        base_part.clone(),
        [0.0, 30.0, 0.0],
        [170.0, 0.0, 0.0],
        false,
        [0.8; 3],
    );
    inv_asm.add_mate(
        "CoincFlip",
        a,
        b,
        MateKind::Coincident {
            axis: MateAxis::Y,
            offset_mm: 10.0,
        },
    );
    let out_inv = inv_asm.solve_and_build(0.5);
    assert!(out_inv.mate_residual_mm < 1e-3 && out_inv.mate_angular_residual_deg < 0.05);
    let qb = Quat::from_euler_xyz_deg(out_inv.components[1].rotation_deg);
    let wb_n = qb.rot_vec([0.0, 1.0, 0.0]);
    assert!(
        wb_n[1] > 0.9999,
        "170-deg flipped body must align to +Y, not -Y! got {:?}",
        wb_n
    );

    // 4. MULTIPLE FIXED COMPONENTS CONFLICT DETECTION
    let mut two_fix = AssemblyDocument::empty("TwoFixedConflict");
    let fa = two_fix.add_part_component(
        "FixA",
        "A",
        base_part.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let fb = two_fix.add_part_component(
        "FixB",
        "B",
        base_part,
        [0.0, 50.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );
    two_fix.add_mate(
        "ImpossibleDist",
        fa,
        fb,
        MateKind::Distance {
            axis: MateAxis::Y,
            distance_mm: 20.0,
        },
    );
    let out_two = two_fix.solve_and_build(0.5);
    assert_eq!(out_two.solve_status, AssemblySolveStatus::Inconsistent);
    assert!((out_two.mate_residual_mm - 30.0).abs() < 1e-3);
}

#[test]
fn unfixed_rigidly_mated_chain_reports_6_remaining_dof_not_fully_constrained() {
    let mut part = PartDocument::empty("Block");
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sid = part.push_feature(
        "Sk",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    part.push_feature(
        "Ext",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );

    // Two unfixed parts rigidly mated together -> 6 global floating DOF, NOT FullyConstrained!
    let mut asm = AssemblyDocument::empty("FloatingChain");
    let a = asm.add_part_component(
        "PartA",
        "A-1",
        part.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.7; 3],
    );
    let b = asm.add_part_component(
        "PartB",
        "B-1",
        part,
        [0.0, 15.0, 0.0],
        [0.0; 3],
        false,
        [0.8; 3],
    );
    asm.add_mate(
        "RigidAB",
        a,
        b,
        MateKind::Rigid {
            offset_mm: [0.0, 15.0, 0.0],
        },
    );

    let out = asm.solve_and_build(0.5);
    assert_eq!(out.total_remaining_dof, 6);
    assert_eq!(out.solve_status, AssemblySolveStatus::UnderConstrained);
    assert_eq!(
        out.dof_status.get(&a),
        Some(&ComponentDofStatus::UnderConstrained(6))
    );
    assert_eq!(
        out.dof_status.get(&b),
        Some(&ComponentDofStatus::UnderConstrained(6))
    );
}

#[test]
fn exploded_compound_solid_remains_assembled_and_subassembly_bom_is_recursive() {
    let mut alu_part = PartDocument::empty("AluPlate");
    alu_part.material = MaterialKind::Aluminum6061;
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sid = alu_part.push_feature(
        "S",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    alu_part.push_feature(
        "E",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    let expected_alu_mass = (4000.0 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();

    let mut sub = AssemblyDocument::empty("AluSub");
    sub.add_part_component(
        "AluLeaf",
        "ALU-01",
        alu_part.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );

    let mut top = AssemblyDocument::empty("TopAsm");
    top.exploded_factor = 1.5;
    let c1 =
        top.add_subassembly_component("Sub1", "SUB-TOP", sub, [0.0; 3], [0.0; 3], true, [0.7; 3]);
    let c2 = top.add_part_component(
        "AluLeaf",
        "ALU-01",
        alu_part,
        [0.0, 12.0, 0.0],
        [0.0; 3],
        false,
        [0.8; 3],
    );
    top.add_mate(
        "Rigid",
        c1,
        c2,
        MateKind::Rigid {
            offset_mm: [0.0, 12.0, 0.0],
        },
    );

    let out = top.solve_and_build(0.4);
    // Display component is exploded (Y > 40), but compound_solid MUST remain assembled (max Y <= 23)!
    assert!(out.components[1].translation_mm[1] > 40.0);
    let comp_mp = out.compound_solid.as_ref().unwrap().mass_properties();
    assert!(
        comp_mp.bbox_max[1] < 25.0,
        "compound_solid must export assembled (non-exploded) geometry, got max Y = {}",
        comp_mp.bbox_max[1]
    );
    // Recursive BOM merges the identical Aluminum leaf part from subassembly + top level -> qty 2
    assert_eq!(out.bom.len(), 1);
    assert_eq!(out.bom[0].quantity, 2);
    assert!((out.total_mass_grams - 2.0 * expected_alu_mass).abs() < 0.2);
}

#[test]
fn aabb_closest_points_and_branch_and_bound_pruning_are_exact() {
    // 1. Overlapping AABBs -> 0.0 distance
    let (d_ov, _, _) = aabb_closest_points(
        [0.0, 0.0, 0.0],
        [10.0, 10.0, 10.0],
        [5.0, 5.0, 5.0],
        [15.0, 15.0, 15.0],
    );
    assert_eq!(d_ov, 0.0);

    // 2. Touching AABBs along X -> 0.0 distance
    let (d_touch, pa, pb) = aabb_closest_points(
        [0.0, 0.0, 0.0],
        [10.0, 10.0, 10.0],
        [10.0, 0.0, 0.0],
        [20.0, 10.0, 10.0],
    );
    assert_eq!(d_touch, 0.0);
    assert!((pa[0] - 10.0).abs() < 1e-12 && (pb[0] - 10.0).abs() < 1e-12);

    // 3. Separated along single axis (+Y by 12.5 mm)
    let (d_y, pa, pb) = aabb_closest_points(
        [-5.0, 0.0, -5.0],
        [5.0, 10.0, 5.0],
        [-2.0, 22.5, -2.0],
        [2.0, 30.0, 2.0],
    );
    assert!((d_y - 12.5).abs() < 1e-12);
    assert!((pa[1] - 10.0).abs() < 1e-12 && (pb[1] - 22.5).abs() < 1e-12);

    // 4. Separated in 3D by (3, 4, 12) -> exact Euclidean distance 13.0 mm
    let (d_3d, pa, pb) = aabb_closest_points(
        [0.0, 0.0, 0.0],
        [10.0, 10.0, 10.0],
        [13.0, 14.0, 22.0],
        [20.0, 20.0, 30.0],
    );
    assert!((d_3d - 13.0).abs() < 1e-12);
    assert_eq!(pa, [10.0, 10.0, 10.0]);
    assert_eq!(pb, [13.0, 14.0, 22.0]);

    // 5. Branch-and-bound pruning predicate exactness
    assert!(!should_prune_exact_distance(0.0, Some(0.0)));
    assert!(!should_prune_exact_distance(1e-7, Some(0.0)));
    assert!(!should_prune_exact_distance(25.0, Some(1.0))); // <= 50 mm always exact
    assert!(!should_prune_exact_distance(50.0, Some(1.0))); // boundary <= 50 mm always exact
    assert!(!should_prune_exact_distance(120.0, None)); // no clearance known yet -> must evaluate
    assert!(!should_prune_exact_distance(80.0, Some(100.0))); // could improve best_min_clearance -> must evaluate
    assert!(should_prune_exact_distance(80.0, Some(5.0))); // > 50 mm and >= best -> safely pruned!
    assert!(should_prune_exact_distance(80.0, Some(80.0))); // > 50 mm and >= best -> safely pruned!
}

#[test]
fn brep_solid_cache_reuses_embedded_and_step_solids_with_identical_results() {
    let mut block = PartDocument::empty("CacheTestBlock");
    block.material = MaterialKind::Aluminum6061;
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 30.0, 20.0, false);
    let sid = block.push_feature(
        "Rect",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    block.push_feature(
        "Boss",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut asm = AssemblyDocument::empty("CacheConsistencyAsm");
    asm.add_part_component(
        "B1",
        "BLK-1",
        block.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    // Identical part placed 5 mm above -> 2nd instance hits cache on the very same build!
    asm.add_part_component(
        "B2",
        "BLK-2",
        block.clone(),
        [0.0, 20.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );
    // Distant 3rd instance 200 mm away -> exercises branch-and-bound pruning (> 50 mm & > 5 mm)
    asm.add_part_component(
        "B3",
        "BLK-3",
        block,
        [0.0, 220.0, 0.0],
        [0.0; 3],
        true,
        [0.9; 3],
    );

    let (_, hits_before, _) = assembly_solid_cache_stats();
    let out1 = asm.solve_and_build(0.35);
    let (_, hits_after_1, _) = assembly_solid_cache_stats();
    let out2 = asm.solve_and_build(0.35);
    let (entries_after_2, hits_after_2, _) = assembly_solid_cache_stats();

    assert!(entries_after_2 >= 1);
    assert!(
        hits_after_1 >= hits_before + 2,
        "expected at least 2 cache hits for duplicate components on first run ({hits_before} -> {hits_after_1})"
    );
    assert!(
        hits_after_2 >= hits_after_1 + 3,
        "expected all 3 components to hit cache on warm run ({hits_after_1} -> {hits_after_2})"
    );

    // Cold vs warm outputs must match exactly
    assert!((out1.total_mass_grams - out2.total_mass_grams).abs() < 1e-6);
    assert_eq!(out1.collisions.len(), 3);
    assert_eq!(out2.collisions.len(), 3);
    assert!(out1.collisions.iter().all(|c| !c.report.interferes));
    assert!(out2.collisions.iter().all(|c| !c.report.interferes));
    // Exact min clearance is 5.0 mm between B1 (Y=0..15) and B2 (Y=20..35)
    assert!((out1.min_clearance_mm.unwrap() - 5.0).abs() < 1e-3);
    assert!((out2.min_clearance_mm.unwrap() - 5.0).abs() < 1e-3);
    assert_eq!(
        out1.components[0].mesh.indices.len(),
        out2.components[0].mesh.indices.len()
    );
}

#[test]
fn branch_and_bound_preserves_exact_collision_and_clearance_with_mixed_distances() {
    let mut cube = PartDocument::empty("UnitCube20");
    cube.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sid = cube.push_feature(
        "Sk",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    cube.push_feature(
        "Ext",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut asm = AssemblyDocument::empty("MixedDistanceAsm");
    // C1: Y in [0, 20], C2: Y in [15, 35] -> 5 mm volumetric overlap (20*20*5 = 2000 mm3)
    asm.add_part_component(
        "C1",
        "C-1",
        cube.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    asm.add_part_component(
        "C2",
        "C-2",
        cube.clone(),
        [0.0, 15.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );
    // C3: Y in [45, 65] -> 10 mm gap above C2 (within 50 mm exact radius)
    asm.add_part_component(
        "C3",
        "C-3",
        cube.clone(),
        [0.0, 45.0, 0.0],
        [0.0; 3],
        true,
        [0.9; 3],
    );
    // C4: Y in [300, 320] -> 235 mm above C3 (pruned via branch-and-bound)
    asm.add_part_component(
        "C4",
        "C-4",
        cube,
        [0.0, 300.0, 0.0],
        [0.0; 3],
        true,
        [0.6; 3],
    );

    let out = asm.solve_and_build(0.4);
    let hits: Vec<_> = out
        .collisions
        .iter()
        .filter(|c| c.report.interferes)
        .collect();
    assert_eq!(hits.len(), 1, "expected exactly 1 interfering pair (C1-C2)");
    assert!((hits[0].report.interference_volume_mm3 - 2000.0).abs() < 25.0);
    // Closest non-interfering pair is C2-C3 with exact 10.0 mm clearance
    assert!((out.min_clearance_mm.unwrap() - 10.0).abs() < 1e-3);
    assert!(out.components[0].interferes);
    assert!(out.components[1].interferes);
    assert!(!out.components[2].interferes);
    assert!(!out.components[3].interferes);
}

#[test]
fn wave1_assembly_gimbal_lock_wrap_rad_suppressed_mates_and_step_cache_key() {
    // 1. Quat::to_euler_xyz_deg exact round-trip at gimbal lock ry = ±90 deg
    let test_vec = [1.3, -2.7, 4.1];
    for &(rx, ry, rz) in &[
        (37.0, 90.0, 25.0),
        (-112.0, 90.0, -45.0),
        (63.5, -90.0, 18.0),
        (-140.0, -90.0, 77.0),
        (0.0, 90.0, 90.0),
        (90.0, -90.0, 0.0),
    ] {
        let q_orig = Quat::from_euler_xyz_deg([rx, ry, rz]);
        let euler_rt = q_orig.to_euler_xyz_deg();
        assert!(euler_rt.iter().all(|v| v.is_finite()));
        let q_rt = Quat::from_euler_xyz_deg(euler_rt);
        let v1 = q_orig.rot_vec(test_vec);
        let v2 = q_rt.rot_vec(test_vec);
        let err =
            ((v1[0] - v2[0]).powi(2) + (v1[1] - v2[1]).powi(2) + (v1[2] - v2[2]).powi(2)).sqrt();
        assert!(
            err < 1e-6,
            "gimbal lock round-trip failed for [{rx},{ry},{rz}] -> {:?}, err={err}",
            euler_rt
        );
    }

    // 2. wrap_rad handles non-finite inputs without hanging and wraps large angles accurately
    assert_eq!(wrap_rad(f64::INFINITY), 0.0);
    assert_eq!(wrap_rad(f64::NEG_INFINITY), 0.0);
    assert_eq!(wrap_rad(f64::NAN), 0.0);
    assert!((wrap_rad(3.0 * std::f64::consts::PI) - std::f64::consts::PI).abs() < 1e-12);
    assert!((wrap_rad(-1.5 * std::f64::consts::PI) - std::f64::consts::FRAC_PI_2).abs() < 1e-12);

    // 3. Mates referencing suppressed components must be ignored (no ghost fixed anchor!)
    let mut cube = PartDocument::empty("SupCube");
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 10.0, 10.0, false);
    let sid = cube.push_feature(
        "Sk",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    cube.push_feature(
        "Ext",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut asm = AssemblyDocument::empty("SuppressedMateTest");
    let id_ghost = asm.add_part_component(
        "Ghost",
        "G-1",
        cube.clone(),
        [100.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    asm.components[0].suppressed = true;
    let id_live = asm.add_part_component(
        "Live",
        "L-1",
        cube,
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.8; 3],
    );
    asm.add_mate(
        "GhostRigid",
        id_ghost,
        id_live,
        MateKind::Rigid {
            offset_mm: [0.0; 3],
        },
    );
    let out = asm.solve_and_build(0.4);
    assert!(
        out.mate_diagnostics.is_empty(),
        "mate to suppressed component must be inactive"
    );
    assert!(
        out.components[0].translation_mm[0].abs() < 1e-6,
        "live component must not snap to suppressed ghost anchor: {:?}",
        out.components[0].translation_mm
    );

    // 4. EmbeddedPart cache key changes when external ImportedStep file changes on disk
    let tmp_step =
        std::env::temp_dir().join(format!("hainbuch_cache_inval_{}.step", std::process::id()));
    let s1 = hainbuch_kernel::BrepSolid::make_box([10.0, 10.0, 10.0], [0.0; 3]).unwrap();
    s1.export_step(&tmp_step).unwrap();
    let mut p_doc = PartDocument::empty("StepWrap");
    p_doc.push_feature(
        "Import",
        crate::FeatureKind::ImportedStep {
            path: tmp_step.clone(),
        },
    );
    let k1 = embedded_part_cache_key(&p_doc).unwrap();
    let s2 = hainbuch_kernel::BrepSolid::make_box([25.0, 15.0, 12.0], [0.0; 3]).unwrap();
    s2.export_step(&tmp_step).unwrap();
    let k2 = embedded_part_cache_key(&p_doc).unwrap();
    let _ = std::fs::remove_file(&tmp_step);
    assert_ne!(
        k1, k2,
        "EmbeddedPart cache key must invalidate when external STEP file changes"
    );

    // 5. StepFile component respects optional `material` override for BOM/mass
    let tmp_step2 =
        std::env::temp_dir().join(format!("hainbuch_step_mat_{}.step", std::process::id()));
    let b10 = hainbuch_kernel::BrepSolid::make_box([10.0, 10.0, 10.0], [0.0; 3]).unwrap();
    b10.export_step(&tmp_step2).unwrap();
    let mut mat_asm = AssemblyDocument::empty("StepMatAsm");
    let cfrp_id = mat_asm.add_step_component(
        "CfrpBlock",
        "CF-1",
        tmp_step2.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.2; 3],
    );
    mat_asm
        .assign_component_material_explicit(cfrp_id, MaterialKind::CarbonFiberCFRP)
        .expect("bind explicit CFRP override to live STEP SHA-256");
    let mat_out = mat_asm.solve_and_build(0.4);
    let _ = std::fs::remove_file(&tmp_step2);
    // 1 cm3 * 1.58 g/cm3 = 1.58 g (NOT 7.85 g steel!)
    assert!(
        (mat_out.total_mass_grams - 1.58).abs() < 0.05,
        "StepFile component must use custom CFRP density (1.58 g), got {:.3} g",
        mat_out.total_mass_grams
    );
}

#[test]
fn assembly_export_step_produces_flat_named_colored_ap214_step() {
    let mut p1 = PartDocument::empty("Housing");
    let mut sk1 = hainbuch_sketch::Sketch2D::new();
    sk1.add_rectangle(0.0, 0.0, 30.0, 20.0, false);
    let sk1_id = p1.push_feature(
        "Sk1",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    p1.push_feature(
        "Box1",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sk1_id,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut p2 = PartDocument::empty("Pin");
    let mut sk2 = hainbuch_sketch::Sketch2D::new();
    sk2.add_circle(0.0, 0.0, 6.0, false);
    let sk2_id = p2.push_feature(
        "Sk2",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    p2.push_feature(
        "Cyl2",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sk2_id,
            depth_mm: 25.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut asm = AssemblyDocument::empty("MiniGearbox");
    asm.add_part_component(
        "GearA",
        "GA-01",
        p1,
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.82, 0.22, 0.18],
    );
    asm.add_part_component(
        "ShaftB",
        "SB-02",
        p2,
        [50.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.22, 0.50, 0.85],
    );

    let out = asm.solve_and_build(0.35);
    assert_eq!(out.component_parts.len(), 2);

    let tmp =
        std::env::temp_dir().join(format!("core_flat_asm_export_{}.step", std::process::id()));
    out.export_assembly_step(&tmp, &asm.name)
        .expect("export_assembly_step");
    let text = std::fs::read_to_string(&tmp).expect("read step");

    assert!(text.contains("PRODUCT('MiniGearbox'"));
    assert!(text.contains("PRODUCT('GearA'"));
    assert!(text.contains("PRODUCT('ShaftB'"));
    assert!(text.contains("COLOUR_RGB"));
    assert!(text.contains("MILLI") && text.contains("METRE"));
    assert!(!text.contains("OPEN_SHELL"));
    assert!(!text.contains("1.1.1"));

    let reimported = BrepSolid::import_step(&tmp).expect("reimport step");
    let _ = std::fs::remove_file(&tmp);
    let expected_vol: f64 = out.components.iter().map(|c| c.volume_mm3).sum();
    assert!(
        (reimported.mass_properties().volume_mm3 - expected_vol).abs() < 1.0,
        "volume mismatch after round-trip"
    );
}

#[test]
fn mate_diagnostics_report_severity_cause_and_suggestion_for_conflicts_and_redundancies() {
    let mut block = PartDocument::empty("DiagBlock");
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sid = block.push_feature(
        "Sk",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    block.push_feature(
        "Ext",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );

    // 1) Two fixed components with impossible distance mate -> error diagnostic mentioning fixed parts
    let mut asm_fix = AssemblyDocument::empty("FixedConflictDiag");
    let a = asm_fix.add_part_component(
        "PlatteA",
        "P-A",
        block.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let b = asm_fix.add_part_component(
        "PlatteB",
        "P-B",
        block.clone(),
        [0.0, 40.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );
    asm_fix.add_mate(
        "Abstand15",
        a,
        b,
        MateKind::Distance {
            axis: MateAxis::Y,
            distance_mm: 15.0,
        },
    );

    let out_fix = asm_fix.solve_and_build(0.4);
    assert_eq!(out_fix.solve_status, AssemblySolveStatus::Inconsistent);
    assert_eq!(out_fix.mate_diagnostics.len(), 1);
    let md = &out_fix.mate_diagnostics[0];
    assert_eq!(md.mate_index, 0);
    assert_eq!(md.severity, "error");
    assert!(md.cause_de.contains("fixiert"), "cause_de={}", md.cause_de);
    assert!(!md.suggestion_de.is_empty());

    // 2) Duplicate coincident mate -> warning diagnostic for mate_index 1
    let mut asm_red = AssemblyDocument::empty("RedundantDiag");
    let ra = asm_red.add_part_component(
        "Base",
        "B-1",
        block.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let rb = asm_red.add_part_component(
        "Top",
        "T-1",
        block,
        [0.0, 25.0, 0.0],
        [0.0; 3],
        false,
        [0.8; 3],
    );
    asm_red.add_mate(
        "Auflage1",
        ra,
        rb,
        MateKind::Coincident {
            axis: MateAxis::Y,
            offset_mm: 10.0,
        },
    );
    asm_red.add_mate(
        "Auflage2Dup",
        ra,
        rb,
        MateKind::Coincident {
            axis: MateAxis::Y,
            offset_mm: 10.0,
        },
    );

    let out_red = asm_red.solve_and_build(0.4);
    assert_eq!(out_red.solve_status, AssemblySolveStatus::OverConstrained);
    assert_eq!(out_red.mate_diagnostics[0].severity, "ok");
    assert_eq!(out_red.mate_diagnostics[1].mate_index, 1);
    assert_eq!(out_red.mate_diagnostics[1].severity, "warning");
    assert!(out_red.mate_diagnostics[1].cause_de.contains("redundant"));
    assert!(!out_red.mate_diagnostics[1].suggestion_de.is_empty());
}

#[test]
fn assembly_cut_hole_feature_cuts_aligned_bore_through_stacked_plates() {
    let mut plate = PartDocument::empty("Plate40x40x15");
    plate.material = MaterialKind::Aluminum6061;
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
    let sid = plate.push_feature(
        "Rect",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    plate.push_feature(
        "Boss",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 15.0,
            symmetric: false,
            reverse: false,
        },
    );
    // Each plate uncut volume = 40 * 40 * 15 = 24_000 mm^3

    let mut asm = AssemblyDocument::empty("DrilledStack");
    asm.add_part_component(
        "LowerPlate",
        "LP-1",
        plate.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    asm.add_part_component(
        "UpperPlate",
        "UP-2",
        plate.clone(),
        [0.0, 16.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );
    asm.add_part_component(
        "UntargetedPlate",
        "NT-3",
        plate,
        [0.0, 32.0, 0.0],
        [0.0; 3],
        true,
        [0.9; 3],
    );

    // Drill Ø10 mm through LowerPlate + UpperPlate along +Y (depth 40 mm), excluding UntargetedPlate
    asm.assembly_features.push(AssemblyFeature::CutHole {
        name: "Passstiftbohrung Ø10".into(),
        origin: [0.0, 0.0, 0.0],
        axis_dir: [0.0, 1.0, 0.0],
        diameter_mm: 10.0,
        depth_mm: 40.0,
        target_components: vec!["LowerPlate".into(), "UpperPlate".into()],
    });

    let out = asm.solve_and_build(0.35);
    let hole_vol_per_plate = std::f64::consts::PI * 5.0 * 5.0 * 15.0; // ~1178.10 mm^3
    let expected_cut_vol = 24_000.0 - hole_vol_per_plate;

    assert!(
        (out.components[0].volume_mm3 - expected_cut_vol).abs() < 2.0,
        "LowerPlate volume should reflect Ø10 hole: got {:.2}, expected {:.2}",
        out.components[0].volume_mm3,
        expected_cut_vol
    );
    assert!(
        (out.components[1].volume_mm3 - expected_cut_vol).abs() < 2.0,
        "UpperPlate volume should reflect Ø10 hole: got {:.2}, expected {:.2}",
        out.components[1].volume_mm3,
        expected_cut_vol
    );
    assert!(
        (out.components[2].volume_mm3 - 24_000.0).abs() < 1.0,
        "UntargetedPlate must remain uncut: got {:.2}",
        out.components[2].volume_mm3
    );
}

#[test]
fn motion_study_sweeps_component_and_detects_collision_transition() {
    let mut cube = PartDocument::empty("MotionCube20");
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sid = cube.push_feature(
        "Rect",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    cube.push_feature(
        "Boss",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut asm = AssemblyDocument::empty("LinearMotionStudy");
    // Base spans Y=[0..20], Slider starts at Y=[30..50] -> initial clearance = 10 mm
    asm.add_part_component(
        "Base",
        "B-1",
        cube.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    asm.add_part_component(
        "Slider",
        "S-2",
        cube,
        [0.0, 30.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );

    // Sweep Slider downward along -Y from 0 mm to 16 mm in 5 steps: [0, 4, 8, 12, 16]
    // Clearances: 10 mm, 6 mm, 2 mm, COLLISION (2 mm overlap), COLLISION (6 mm overlap)
    let rep = run_motion_study(
        &asm,
        "Slider",
        [0.0, 30.0, 0.0],
        [0.0, -1.0, 0.0],
        MotionKind::TranslateMm,
        0.0,
        16.0,
        5,
    );
    assert_eq!(rep.frames.len(), 5);
    assert!(
        rep.any_collision,
        "expected collision at end of downward sweep"
    );
    assert!(!rep.frames[0].has_collision);
    assert!((rep.frames[0].min_clearance_mm.unwrap() - 10.0).abs() < 1e-2);
    assert!(!rep.frames[1].has_collision);
    assert!((rep.frames[1].min_clearance_mm.unwrap() - 6.0).abs() < 1e-2);
    assert!(!rep.frames[2].has_collision);
    assert!((rep.frames[2].min_clearance_mm.unwrap() - 2.0).abs() < 1e-2);
    assert!(rep.frames[3].has_collision);
    assert!(rep.frames[4].has_collision);
    assert!((rep.first_collision_value.unwrap() - 12.0).abs() < 1e-6);

    // Also test collision-free rotation sweep around Y axis
    let rot_rep = run_motion_study(
        &asm,
        "Slider",
        [0.0, 30.0, 0.0],
        [0.0, 1.0, 0.0],
        MotionKind::RotateDeg,
        0.0,
        90.0,
        4,
    );
    assert_eq!(rot_rep.frames.len(), 4);
    assert!(
        !rot_rep.any_collision,
        "pure Y spin 10 mm above base must stay collision-free"
    );
    assert!((rot_rep.overall_min_clearance_mm.unwrap() - 10.0).abs() < 1e-2);
}

#[test]
fn wave4_tilted_axis_gear_ratio_swing_twist_and_atomic_validation() {
    // 1a. Pure 3D swing (axis in XZ plane, perpendicular to Y) has zero Y-twist:
    // shaft_spin_angle(q_pure_swing * q_spin(deg, Y), Y) == deg to machine precision!
    let q_pure_swing = Quat::from_rotvec([0.8, 0.0, 0.5]);
    for deg in [-135.0_f64, -40.0, 0.0, 27.5, 95.0, 170.0] {
        let rad = deg.to_radians();
        let q_spin = Quat::from_rotvec([0.0, rad, 0.0]);
        let q_total = q_pure_swing.mul(q_spin).normalized();
        let measured = shaft_spin_angle(q_total, [0.0, 1.0, 0.0]).to_degrees();
        let diff = wrap_rad((measured - deg).to_radians()).to_degrees().abs();
        assert!(
            diff < 1e-6,
            "Pure-swing Swing-Twist failed at spin={deg}: measured={measured}, diff={diff}"
        );
    }
    // 1b. Arbitrary Euler tilt (R_z(35)*R_x(60)) has intrinsic baseline twist theta_0;
    // right-multiplying q_spin(deg, Y) shifts shaft_spin_angle by exact `deg`!
    let q_euler_tilt = Quat::from_euler_xyz_deg([60.0, 0.0, 35.0]);
    let base_spin = shaft_spin_angle(q_euler_tilt, [0.0, 1.0, 0.0]);
    for deg in [-135.0_f64, -40.0, 0.0, 27.5, 95.0, 170.0] {
        let rad = deg.to_radians();
        let q_total = q_euler_tilt
            .mul(Quat::from_rotvec([0.0, rad, 0.0]))
            .normalized();
        let delta = wrap_rad(shaft_spin_angle(q_total, [0.0, 1.0, 0.0]) - base_spin).to_degrees();
        let diff = wrap_rad((delta - deg).to_radians()).to_degrees().abs();
        assert!(
            diff < 1e-6,
            "Euler-tilt Swing-Twist delta failed at spin={deg}: delta={delta}, diff={diff}"
        );
    }

    // 2. Tilted-axis GearRatio in solve_and_build: GearA tilted 55 deg about X and spun +25 deg
    // around its tilted Y shaft; GearB (ratio 2.0) must solve to exact -50 deg shaft spin!
    let mut gear_part = PartDocument::empty("GearBar");
    let mut sk_arm = hainbuch_sketch::Sketch2D::new();
    sk_arm.add_rectangle(15.0, 0.0, 30.0, 10.0, false);
    let sk_arm_id = gear_part.push_feature(
        "SkArm",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, -5.0),
            plane_feature_id: None,
            sketch: sk_arm,
        },
    );
    gear_part.push_feature(
        "Arm",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sk_arm_id,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );

    let q_tilt_a = Quat::from_euler_xyz_deg([55.0, 0.0, 0.0]);
    let q_a = q_tilt_a
        .mul(Quat::from_rotvec([0.0, 25.0_f64.to_radians(), 0.0]))
        .normalized();
    let euler_a = q_a.to_euler_xyz_deg();
    let euler_b_init = q_tilt_a.to_euler_xyz_deg();

    let mut asm = AssemblyDocument::empty("TiltedGearTrain");
    let ga = asm.add_part_component(
        "GearA",
        "G-A",
        gear_part.clone(),
        [0.0, 0.0, 0.0],
        euler_a,
        true,
        [0.7, 0.7, 0.8],
    );
    let gb = asm.add_part_component(
        "GearB",
        "G-B",
        gear_part.clone(),
        [60.0, 0.0, 0.0],
        euler_b_init,
        false,
        [0.8, 0.4, 0.2],
    );
    // Pin GearB onto parallel tilted shaft at X=60 via Revolute + GearRatio(2.0)
    asm.add_geometric_mate(
        "RevB",
        ga,
        gb,
        MateKind::Revolute {
            axis: MateAxis::Y,
            axial_offset_mm: 0.0,
        },
        Some(MateAnchor::new([60.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
        Some(MateAnchor::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
    );
    asm.add_mate(
        "GearAB",
        ga,
        gb,
        MateKind::GearRatio {
            axis: MateAxis::Y,
            ratio: 2.0,
        },
    );
    let out = asm.solve_and_build(0.5);
    assert!(
        out.mate_residual_mm < 1e-3,
        "tilted GearRatio must converge, residual={}",
        out.mate_residual_mm
    );
    let q_a_sol = Quat::from_euler_xyz_deg(out.components[0].rotation_deg);
    let q_b_sol = Quat::from_euler_xyz_deg(out.components[1].rotation_deg);
    let spin_a = shaft_spin_angle(q_a_sol, [0.0, 1.0, 0.0]).to_degrees();
    let spin_b = shaft_spin_angle(q_b_sol, [0.0, 1.0, 0.0]).to_degrees();
    assert!(
        (spin_a - 25.0).abs() < 1e-2,
        "GearA shaft spin expected 25 deg, got {spin_a}"
    );
    assert!(
        (spin_b - (-50.0)).abs() < 0.1,
        "GearB coupled shaft spin expected -50 deg under 55-deg tilt, got {spin_b}"
    );

    // 3. Coupled tilted GearRatio in run_motion_study: rotating GearA by +45 deg around its
    // tilted world shaft axis drives GearB by -90 deg, sweeping GearB's arm into a stationary pin!
    let mut pin = PartDocument::empty("ObstaclePin");
    let mut sk_pin = hainbuch_sketch::Sketch2D::new();
    sk_pin.add_rectangle(0.0, 0.0, 12.0, 12.0, false);
    let sk_pin_id = pin.push_feature(
        "SkPin",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, -6.0),
            plane_feature_id: None,
            sketch: sk_pin,
        },
    );
    pin.push_feature(
        "Pin",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sk_pin_id,
            depth_mm: 12.0,
            symmetric: false,
            reverse: false,
        },
    );
    let world_shaft = q_tilt_a.rot_vec([0.0, 1.0, 0.0]);
    // At baseline GearB has spin -50 deg; after GearA rotates +45 deg, GearB rotates -90 deg
    // to total spin -140 deg. Place obstacle along GearB's arm at spin -140 deg!
    let q_b_target = q_tilt_a
        .mul(Quat::from_rotvec([0.0, (-140.0_f64).to_radians(), 0.0]))
        .normalized();
    let arm_tip_at_target = v3_add(
        out.components[1].translation_mm,
        q_b_target.rot_vec([20.0, 0.0, 0.0]),
    );
    asm.add_part_component(
        "Obstacle",
        "OBS-1",
        pin,
        arm_tip_at_target,
        [0.0; 3],
        true,
        [0.9, 0.1, 0.1],
    );
    let mot = run_motion_study(
        &asm,
        "GearA",
        [0.0, 0.0, 0.0],
        world_shaft,
        MotionKind::RotateDeg,
        0.0,
        45.0,
        5,
    );
    assert!(
        !mot.frames[0].has_collision,
        "baseline frame must be collision-free"
    );
    assert!(
        mot.any_collision,
        "coupled GearB must rotate into Obstacle during tilted GearA motion study"
    );
    assert!(
        mot.frames
            .last()
            .unwrap()
            .colliding_pairs
            .iter()
            .any(|(a, b)| (a == "GearB" && b == "Obstacle") || (a == "Obstacle" && b == "GearB")),
        "expected GearB <-> Obstacle collision, got {:?}",
        mot.frames.last().unwrap().colliding_pairs
    );

    // 4. Atomic save_to_file & strict load validation
    let tmp_dir = std::env::temp_dir().join(format!("hainbuch_asm_atomic_{}", std::process::id()));
    let _ = std::fs::create_dir_all(&tmp_dir);
    let save_path = tmp_dir.join("tilted_gear.hcasm");
    asm.save_to_file(&save_path).expect("atomic save assembly");
    let reloaded = AssemblyDocument::load_from_file(&save_path).expect("reload assembly");
    assert_eq!(reloaded.components.len(), asm.components.len());
    // No stale temp files left behind
    let stale_tmps = std::fs::read_dir(&tmp_dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .filter(|e| e.file_name().to_string_lossy().ends_with(".tmp"))
        .count();
    assert_eq!(stale_tmps, 0, "atomic save must not leave .tmp files");
    let _ = std::fs::remove_dir_all(&tmp_dir);

    // Duplicate component ID rejected on load
    let mut bad_dup = asm.clone();
    bad_dup.components[1].id = bad_dup.components[0].id;
    let bad_dup_json = serde_json::to_string(&bad_dup).unwrap();
    assert!(
        AssemblyDocument::from_json_str(&bad_dup_json).is_err(),
        "duplicate component ID must be rejected on load"
    );

    // Dangling mate reference rejected on load
    let mut bad_mate = asm.clone();
    bad_mate.mates[0].comp_b = 9999;
    let bad_mate_json = serde_json::to_string(&bad_mate).unwrap();
    assert!(
        AssemblyDocument::from_json_str(&bad_mate_json).is_err(),
        "mate referencing missing component ID must be rejected on load"
    );

    // Non-finite translation rejected on validate
    let mut bad_nan = asm.clone();
    bad_nan.components[0].translation_mm[0] = f64::NAN;
    assert!(
        bad_nan.validate().is_err(),
        "non-finite translation must be rejected"
    );
}

#[test]
fn v481_motion_study_respects_non_gear_kinematic_mates() {
    let mut cube = PartDocument::empty("Block20");
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sk_id = cube.push_feature(
        "Sk",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    cube.push_feature(
        "Box",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    // Driver at X=0, rigidly mated Follower at X=+30, stationary Obstacle at X=+60 (10 mm gap from Follower).
    // Translating Driver along +X by +20 mm MUST move Follower by +20 mm into Obstacle!
    let mut asm = AssemblyDocument::empty("KinematicFollowerMotion");
    let drv = asm.add_part_component(
        "Driver",
        "D-1",
        cube.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    let fol = asm.add_part_component(
        "Follower",
        "F-1",
        cube.clone(),
        [30.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.4, 0.7, 0.4],
    );
    let _obs = asm.add_part_component(
        "Obstacle",
        "O-1",
        cube,
        [60.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.9, 0.2, 0.2],
    );
    asm.add_mate(
        "RigidLink",
        drv,
        fol,
        MateKind::Rigid {
            offset_mm: [30.0, 0.0, 0.0],
        },
    );

    let mot = run_motion_study(
        &asm,
        "Driver",
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        MotionKind::TranslateMm,
        0.0,
        20.0,
        5,
    );
    assert!(
        !mot.frames[0].has_collision,
        "baseline frame must be collision-free"
    );
    assert!(
        mot.any_collision,
        "kinematically mated Follower must move with Driver and collide with Obstacle"
    );
    assert!(
        mot.frames
            .last()
            .unwrap()
            .colliding_pairs
            .iter()
            .any(|(a, b)| (a == "Follower" && b == "Obstacle")
                || (a == "Obstacle" && b == "Follower")),
        "expected Follower <-> Obstacle collision, got {:?}",
        mot.frames.last().unwrap().colliding_pairs
    );
}

fn make_test_box_part(name: &str, w: f64, d: f64, h: f64) -> PartDocument {
    let mut part = PartDocument::empty(name);
    part.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, w, d, false);
    let sk_id = part.push_feature(
        "Skizze",
        crate::FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    part.push_feature(
        "Körper",
        crate::FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: h,
            symmetric: false,
            reverse: false,
        },
    );
    part
}

#[test]
fn v500_circular_linear_and_mirror_patterns_update_mesh_mass_collisions_and_bom() {
    use crate::toolbox::{generate_toolbox_part_document, ToolboxSpec};

    // 1. Circular pattern: 6x DIN 912 M8x30 socket screws on a Ø80 bolt circle (R = 40 mm)
    let bolt_spec = ToolboxSpec::Din912SocketScrew {
        metric_size: 8,
        length_mm: 30.0,
    };
    let bolt_part = generate_toolbox_part_document(&bolt_spec).expect("DIN 912 M8x30 part");
    let single_bolt_vol = bolt_spec.analytical_volume_mm3().expect("bolt volume");
    let single_bolt_mass =
        (single_bolt_vol / 1000.0) * MaterialKind::AlloySteel42CrMo4.density_g_cm3();

    let mut circ_asm = AssemblyDocument::empty("Lochkreis_6x_M8");
    let bolt_id = circ_asm.add_part_component(
        bolt_spec.display_name(),
        bolt_spec.part_number(),
        bolt_part,
        [40.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.45, 0.48, 0.52],
    );
    circ_asm.add_circular_pattern(
        "Lochkreis Ø80",
        bolt_id,
        [0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        6,
        360.0,
    );
    circ_asm.validate().expect("circular pattern valid");

    let circ_out = circ_asm.solve_and_build(0.35);
    assert_eq!(
        circ_out.components.len(),
        6,
        "6x circular pattern must produce 6 rendered components"
    );
    assert!(circ_out.compound_solid.is_some());
    for c in &circ_out.components {
        assert!(!c.mesh.positions.is_empty());
        assert!(!c.mesh.indices.is_empty());
    }
    assert!(
        (circ_out.total_mass_grams - 6.0 * single_bolt_mass).abs() < 0.25,
        "total mass expected {:.3} g, got {:.3} g",
        6.0 * single_bolt_mass,
        circ_out.total_mass_grams
    );
    // Symmetric 6-bolt circle around Y axis must place CoG on (X=0, Z=0)
    assert!(circ_out.center_of_gravity_mm[0].abs() < 1e-2);
    assert!(circ_out.center_of_gravity_mm[2].abs() < 1e-2);
    assert!(
        circ_out.collisions.iter().all(|c| !c.report.interferes),
        "6 bolts on Ø80 circle must not collide"
    );
    assert_eq!(
        circ_out.bom.len(),
        1,
        "BOM must roll up all 6 bolts into 1 row"
    );
    assert_eq!(circ_out.bom[0].quantity, 6);
    assert!((circ_out.bom[0].total_mass_grams - circ_out.total_mass_grams).abs() < 0.1);

    // Place an obstacle at the 60-deg bolt position (X=20, Z=-34.641 or +34.641) to confirm
    // patterned instances participate in exact OCCT collision detection!
    let obstacle = make_test_box_part("Hindernis", 12.0, 12.0, 12.0);
    let bolt2_pos = circ_out.components[1].translation_mm;
    circ_asm.add_part_component(
        "Hindernis",
        "OBS-CIRC",
        obstacle,
        [bolt2_pos[0], -5.0, bolt2_pos[2]],
        [0.0; 3],
        true,
        [0.9, 0.2, 0.2],
    );
    let circ_hit_out = circ_asm.solve_and_build(0.35);
    assert!(
        circ_hit_out.collisions.iter().any(|c| c.report.interferes),
        "patterned circular instance must detect collision with obstacle"
    );

    // 2. Linear 2D pattern: 3 × 2 = 6 steel blocks (10×10×10 mm, mass 7.85 g each)
    let block = make_test_box_part("Spannklotz", 10.0, 10.0, 10.0);
    let mut lin_asm = AssemblyDocument::empty("Linearmuster_3x2");
    let blk_id = lin_asm.add_part_component(
        "Spannklotz",
        "HB-BLK-10",
        block.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.6, 0.65, 0.7],
    );
    lin_asm.add_linear_pattern(
        "Raster 3x2",
        blk_id,
        [1.0, 0.0, 0.0],
        25.0,
        3,
        [0.0, 0.0, 1.0],
        20.0,
        2,
    );
    lin_asm.validate().expect("linear pattern valid");
    let lin_out = lin_asm.solve_and_build(0.35);
    assert_eq!(lin_out.components.len(), 6);
    assert!((lin_out.total_mass_grams - 6.0 * 7.85).abs() < 0.05);
    assert!((lin_out.center_of_gravity_mm[0] - 25.0).abs() < 1e-2);
    assert!((lin_out.center_of_gravity_mm[2] - 10.0).abs() < 1e-2);
    assert!(lin_out.collisions.iter().all(|c| !c.report.interferes));
    assert_eq!(lin_out.bom.len(), 1);
    assert_eq!(lin_out.bom[0].quantity, 6);

    // Tight linear step (5 mm on 10 mm block) must detect self-collision between instances!
    let mut overlap_asm = AssemblyDocument::empty("LinearOverlap");
    let ov_id = overlap_asm.add_part_component(
        "Spannklotz",
        "HB-BLK-10",
        block.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    overlap_asm.add_linear_pattern("Eng", ov_id, [1.0, 0.0, 0.0], 5.0, 2, [0.0; 3], 0.0, 1);
    let ov_out = overlap_asm.solve_and_build(0.35);
    assert!(
        ov_out.collisions.iter().any(|c| c.report.interferes),
        "overlapping linear pattern instances must report volumetric collision"
    );

    // 3. Mirror pattern across YZ plane (X = 0): block at X = +30 mirrors to X = -30
    let mut mir_asm = AssemblyDocument::empty("Spiegelbaugruppe");
    let m_id = mir_asm.add_part_component(
        "Spannklotz",
        "HB-BLK-10",
        block,
        [30.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.5, 0.6, 0.7],
    );
    mir_asm.add_mirror_pattern("Spiegel YZ", m_id, [0.0, 0.0, 0.0], [1.0, 0.0, 0.0]);
    mir_asm.validate().expect("mirror pattern valid");
    let mir_out = mir_asm.solve_and_build(0.35);
    assert_eq!(mir_out.components.len(), 2);
    assert!((mir_out.total_mass_grams - 2.0 * 7.85).abs() < 0.05);
    assert!(
        mir_out.center_of_gravity_mm[0].abs() < 1e-2,
        "mirrored pair CoG X must be 0, got {}",
        mir_out.center_of_gravity_mm[0]
    );
    assert!((mir_out.components[1].translation_mm[0] - (-30.0)).abs() < 1e-2);
    assert!(mir_out.collisions.iter().all(|c| !c.report.interferes));
    assert_eq!(mir_out.bom.len(), 1);
    assert_eq!(mir_out.bom[0].quantity, 2);

    // 4. JSON round-trip & pattern validation limits
    let json = serde_json::to_string(&circ_asm).unwrap();
    let reloaded = AssemblyDocument::from_json_str(&json).unwrap();
    assert_eq!(reloaded.patterns.len(), 1);

    let mut bad_count = lin_asm.clone();
    bad_count.patterns[0] = AssemblyPattern::Linear {
        id: 1,
        name: "ZuGross".into(),
        source_component_id: blk_id,
        dir_1: [1.0, 0.0, 0.0],
        step_1_mm: 10.0,
        count_1: 200,
        dir_2: [0.0; 3],
        step_2_mm: 0.0,
        count_2: 1,
    };
    assert!(
        bad_count.validate().is_err(),
        "pattern count > 128 must be rejected"
    );

    let mut bad_src = mir_asm.clone();
    bad_src.patterns[0] = AssemblyPattern::Mirror {
        id: 1,
        name: "FehlendeQuelle".into(),
        source_component_id: 9999,
        plane_origin: [0.0; 3],
        plane_normal: [1.0, 0.0, 0.0],
    };
    assert!(
        bad_src.validate().is_err(),
        "pattern with unknown source_component_id must be rejected"
    );
}

#[test]
fn v500_flexible_subassembly_preserves_internal_dof_compared_to_rigid() {
    let base_part = make_test_box_part("Grundplatte", 80.0, 80.0, 10.0);
    let housing_part = make_test_box_part("Zylindergehaeuse", 30.0, 30.0, 20.0);
    let slider_part = make_test_box_part("Schieber", 14.0, 14.0, 16.0);

    // Build sub-assembly with 1 internal translational DOF (Slider mate along Y)
    let mut sub = AssemblyDocument::empty("Hubmodul");
    let h_id = sub.add_part_component(
        "Zylindergehaeuse",
        "SUB-H01",
        housing_part,
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.55, 0.60, 0.66],
    );
    let s_id = sub.add_part_component(
        "Schieber",
        "SUB-S02",
        slider_part,
        [0.0, 30.0, 0.0],
        [0.0; 3],
        false,
        [0.82, 0.44, 0.18],
    );
    sub.add_mate(
        "Fuehrung_Y",
        h_id,
        s_id,
        MateKind::Slider {
            axis: MateAxis::Y,
            angle_deg: 0.0,
        },
    );
    let sub_direct = sub.solve_and_build(0.35);
    assert_eq!(sub_direct.total_remaining_dof, 1);

    // Case A: Sub-assembly mounted via Rigid mate onto fixed parent base
    let mut parent = AssemblyDocument::empty("Hauptvorrichtung");
    let parent_base = parent.add_part_component(
        "Grundplatte",
        "TOP-001",
        base_part,
        [0.0, -15.0, 0.0],
        [0.0; 3],
        true,
        [0.70, 0.74, 0.78],
    );
    let sub_comp_id = parent.add_subassembly_component(
        "Hubmodul",
        "ASM-HUB",
        sub,
        [25.0, 5.0, 0.0],
        [0.0; 3],
        false,
        [0.6, 0.6, 0.65],
    );
    parent.add_mate(
        "Aufnahme_Hubmodul",
        parent_base,
        sub_comp_id,
        MateKind::Rigid {
            offset_mm: [25.0, 20.0, 0.0],
        },
    );

    // Rigid (flexible = false): internal slider DOF is frozen -> 0 remaining DOF
    let rigid_out = parent.solve_and_build(0.35);
    assert_eq!(rigid_out.total_remaining_dof, 0);
    assert_eq!(
        rigid_out.solve_status,
        AssemblySolveStatus::FullyConstrained
    );
    assert_eq!(
        rigid_out.dof_status.get(&sub_comp_id),
        Some(&ComponentDofStatus::FullyConstrained)
    );
    assert_eq!(rigid_out.components.len(), 2);

    // Flexible (flexible = true): internal slider DOF is preserved in parent solver -> 1 DOF!
    assert!(parent.set_component_flexible(sub_comp_id, true));
    let flex_out = parent.solve_and_build(0.35);
    assert_eq!(
        flex_out.total_remaining_dof, 1,
        "flexible sub-assembly must preserve its 1 internal Slider DOF in parent assembly"
    );
    assert_eq!(flex_out.solve_status, AssemblySolveStatus::UnderConstrained);
    assert_eq!(
        flex_out.dof_status.get(&sub_comp_id),
        Some(&ComponentDofStatus::UnderConstrained(1))
    );
    assert_eq!(
        flex_out.components.len(),
        3,
        "flexible sub-assembly expands its 2 internal parts alongside parent base"
    );
    assert!(flex_out.mate_residual_mm < 1e-3);
    assert!(flex_out.mate_angular_residual_deg < 1e-2);
    // Total mass and BOM quantities must match rigid mode identically
    assert!(
        (flex_out.total_mass_grams - rigid_out.total_mass_grams).abs() < 0.05,
        "flexible vs rigid mass mismatch: {} vs {}",
        flex_out.total_mass_grams,
        rigid_out.total_mass_grams
    );
    assert_eq!(flex_out.bom.len(), rigid_out.bom.len());

    // Case B: Backward-compatible legacy .hcasm JSON without `flexible` or `patterns`
    let mut legacy_val = serde_json::to_value(&parent).unwrap();
    let obj = legacy_val.as_object_mut().unwrap();
    obj.remove("patterns");
    obj.remove("next_pattern_id");
    for comp in obj.get_mut("components").unwrap().as_array_mut().unwrap() {
        comp.as_object_mut().unwrap().remove("flexible");
    }
    let legacy_json = serde_json::to_string(&legacy_val).unwrap();
    let loaded_legacy =
        AssemblyDocument::from_json_str(&legacy_json).expect("legacy hcasm must deserialize");
    assert!(loaded_legacy.patterns.is_empty());
    assert!(loaded_legacy.components.iter().all(|c| !c.flexible));
}

#[test]
fn phase4_lightweight_assembly_deduplicates_identical_instances_via_sha256_cache() {
    let mut asm = AssemblyDocument::empty("BoltedFlange_48x");
    let bolt_doc = crate::toolbox::generate_toolbox_part_document(
        &crate::toolbox::ToolboxSpec::Din912SocketScrew {
            metric_size: 8,
            length_mm: 25.0,
        },
    )
    .expect("DIN 912 M8x25");
    for i in 0..12 {
        let ang = 2.0 * std::f64::consts::PI * (i as f64) / 12.0;
        asm.add_part_component(
            format!("Schraube_{}", i + 1),
            "DIN912-M8x25",
            bolt_doc.clone(),
            [40.0 * ang.cos(), 0.0, 40.0 * ang.sin()],
            [0.0, 0.0, 0.0],
            false,
            [0.65, 0.68, 0.72],
        );
    }
    let lw = asm.build_lightweight(0.4);
    assert_eq!(lw.instances.len(), 12);
    assert_eq!(
        lw.unique_mesh_keys, 1,
        "12 identical DIN 912 bolts must share 1 unique content-addressed mesh for GPU instancing"
    );
    assert!(lw.total_mass_grams > 0.0);
}

#[test]
fn top_down_in_context_links_propagate_across_chain_and_detect_cycles() {
    use crate::{BasePlane, FeatureKind, GlobalParameter, ParameterBinding, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    let make_block = |name: &str, depth_param: &str, default_depth: f64| -> PartDocument {
        let mut p = PartDocument::empty(name);
        p.parameters.push(GlobalParameter::new(
            depth_param,
            format!("{default_depth}"),
        ));
        let mut sk = Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, 40.0, 40.0, false);
        let sid = p.push_feature(
            "BaseSketch",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        let eid = p.push_feature(
            "BlockExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: default_depth,
                symmetric: false,
                reverse: false,
            },
        );
        p.parameter_bindings.push(ParameterBinding {
            feature_id: eid,
            field: "depth_mm".to_string(),
            expr: depth_param.to_string(),
        });
        p
    };

    let mut asm = AssemblyDocument::empty("TopDownChain");
    // Part A: Master height = 24 mm
    let id_a = asm.add_part_component(
        "MasterBase",
        "TD-A",
        make_block("MasterBase", "MasterH", 24.0),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.65, 0.7],
    );
    // Part B: Driven by Part A GlobalParam ("MasterH") * 0.5 + 3.0 -> 15.0 mm (default was 10.0)
    let id_b = asm.add_part_component(
        "MidSpacer",
        "TD-B",
        make_block("MidSpacer", "SpacerH", 10.0),
        [60.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.7, 0.6, 0.5],
    );
    // Part C: Driven by Part B BboxSizeY -> 15.0 * 2.0 = 30.0 mm (default was 8.0)
    let id_c = asm.add_part_component(
        "TopCap",
        "TD-C",
        make_block("TopCap", "CapH", 8.0),
        [120.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.5, 0.7, 0.6],
    );

    // Register links out of order (B->C before A->B) to verify Kahn topological ordering
    asm.add_in_context_link(
        "SpacerBbox_to_Cap",
        id_b,
        InContextSource::BboxSizeY,
        id_c,
        "CapH",
        2.0,
        0.0,
    );
    asm.add_in_context_link(
        "MasterH_to_Spacer",
        id_a,
        InContextSource::GlobalParam {
            name: "MasterH".to_string(),
        },
        id_b,
        "SpacerH",
        0.5,
        3.0,
    );

    let out = asm.solve_and_build(0.35);
    assert_eq!(out.in_context_resolved.len(), 2);
    assert!(
        out.in_context_resolved.iter().all(|r| r.ok),
        "All topological links must succeed: {:?}",
        out.in_context_resolved
    );

    // Volume of 40x40xH block = 1600 * H mm^3
    let comp_a = out.components.iter().find(|c| c.id == id_a).unwrap();
    let comp_b = out.components.iter().find(|c| c.id == id_b).unwrap();
    let comp_c = out.components.iter().find(|c| c.id == id_c).unwrap();
    assert!((comp_a.volume_mm3 - 40.0 * 40.0 * 24.0).abs() < 1.0);
    assert!(
        (comp_b.volume_mm3 - 40.0 * 40.0 * 15.0).abs() < 1.0,
        "Part B must rebuild to H=15mm (vol=24000), got {}",
        comp_b.volume_mm3
    );
    assert!(
        (comp_c.volume_mm3 - 40.0 * 40.0 * 30.0).abs() < 1.0,
        "Part C must rebuild to H=30mm via chained BboxSizeY (vol=48000), got {}",
        comp_c.volume_mm3
    );

    // Now inject a cycle C -> A and verify deterministic cycle detection without panic
    asm.add_in_context_link(
        "IllegalCycle",
        id_c,
        InContextSource::GlobalParam {
            name: "CapH".to_string(),
        },
        id_a,
        "MasterH",
        1.0,
        0.0,
    );
    let cyclic_out = asm.solve_and_build(0.35);
    assert!(
        cyclic_out
            .diagnostics
            .iter()
            .any(|d| d.contains("In-Context Zyklus")),
        "Cyclic in-context link must report an explicit cycle diagnostic: {:?}",
        cyclic_out.diagnostics
    );
    assert!(cyclic_out.in_context_resolved.iter().any(|r| !r.ok));
}

#[test]
fn instanced_fastener_pattern_shares_geometry_key_and_local_mesh() {
    let mut asm = AssemblyDocument::empty("InstancedBoltCircle");
    let bolt = crate::toolbox::generate_toolbox_part_document(
        &crate::toolbox::ToolboxSpec::Din912SocketScrew {
            metric_size: 8,
            length_mm: 25.0,
        },
    )
    .expect("DIN 912 M8x25");
    let bolt_id = asm.add_part_component(
        "Schraube_M8",
        "DIN912-M8x25",
        bolt,
        [40.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.65, 0.68, 0.72],
    );
    asm.add_circular_pattern(
        "Lochkreis_12x",
        bolt_id,
        [0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        12,
        360.0,
    );
    let out = asm.solve_and_build(0.45);
    assert_eq!(out.components.len(), 12);
    let key0 = out.components[0].geometry_key;
    let lm0 = out.components[0]
        .local_mesh
        .as_ref()
        .expect("rigid component must carry shared local_mesh");
    for comp in &out.components {
        assert_eq!(comp.geometry_key, key0);
        let lm = comp
            .local_mesh
            .as_ref()
            .expect("pattern instance must carry shared local_mesh");
        assert!(
            std::sync::Arc::ptr_eq(lm, lm0),
            "All 12 circular pattern instances must share the exact same Arc<RenderMesh>"
        );
        assert!(!comp.mesh.positions.is_empty());
    }
}

#[test]
fn export_urdf_writes_valid_kinematic_tree_with_stl_meshes_and_joints() {
    let asm = AssemblyDocument::sample_hainbuch_chuck_assembly();
    let out = asm.solve_and_build(0.4);
    let tmp_dir = std::env::temp_dir().join(format!("hainbuch_urdf_test_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    let urdf_path = tmp_dir.join("chuck_robot.urdf");
    let rep = out
        .export_urdf(&asm, &urdf_path)
        .expect("URDF export must succeed");
    assert_eq!(rep.link_count, out.components.len());
    assert_eq!(rep.joint_count, out.components.len() - 1);
    assert!(rep.total_mass_kg > 0.1);
    assert_eq!(rep.mesh_files.len(), out.components.len());
    for mf in &rep.mesh_files {
        assert!(Path::new(mf).exists(), "Expected URDF STL mesh at {mf}");
    }
    let xml = std::fs::read_to_string(&urdf_path).expect("read URDF xml");
    assert!(xml.contains("<robot name=\"hainbuch_spannsystem_toplus_65\">"));
    assert!(xml.contains("<inertial>"));
    assert!(xml.contains("scale=\"0.001 0.001 0.001\""));
    assert!(xml.contains("<joint name="));
    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn tnp_bindings_distinguish_embedded_part_cache_keys_and_urdf_off_origin_joint_anchor() {
    // BUG-01: Two identical PartDocuments differing ONLY in TNP face bindings must never share a cache key
    let mut part_a = PartDocument::sample_hainbuch_flange();
    let mut part_b = part_a.clone();
    let fid = part_a.features[0].id;
    part_a.bind_tnp_faces(
        fid,
        vec![crate::tnp::TnpFaceKey {
            feature_id: fid,
            role: crate::tnp::TnpRole::CapTop,
            local_index: 0,
            split_index: 0,
        }],
    );
    part_b.bind_tnp_faces(
        fid,
        vec![crate::tnp::TnpFaceKey {
            feature_id: fid,
            role: crate::tnp::TnpRole::CapTop,
            local_index: 0,
            split_index: 1,
        }],
    );
    let key_a = embedded_part_cache_key(&part_a).expect("key_a");
    let key_b = embedded_part_cache_key(&part_b).expect("key_b");
    assert_ne!(
        key_a, key_b,
        "Distinct TNP face bindings must produce distinct EmbeddedPart cache keys"
    );

    // BUG-12: URDF export with an off-origin revolute joint at X = 200 mm (0.200 m)
    let make_box_part = |name: &str, w: f64, d: f64, h: f64| -> PartDocument {
        let mut doc = PartDocument::empty(name);
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, w, d, false);
        let sid = doc.push_feature(
            "Sk",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Boss",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: h,
                symmetric: false,
                reverse: false,
            },
        );
        doc
    };
    let mut asm = AssemblyDocument::empty("OffOriginArm");
    let id_base = asm.add_part_component(
        "Base",
        "B-01",
        make_box_part("Base", 220.0, 40.0, 20.0),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.4, 0.4, 0.4],
    );
    let id_arm = asm.add_part_component(
        "Arm",
        "A-01",
        make_box_part("Arm", 120.0, 30.0, 20.0),
        [200.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        false,
        [0.8, 0.2, 0.2],
    );
    let mid = asm.add_mate(
        "ElbowPivot",
        id_base,
        id_arm,
        MateKind::Revolute {
            axis: MateAxis::Y,
            axial_offset_mm: 0.0,
        },
    );
    if let Some(m) = asm.mates.iter_mut().find(|m| m.id == mid) {
        m.anchor_a = Some(MateAnchor::new([200.0, 20.0, 0.0], [0.0, 1.0, 0.0]));
        m.anchor_b = Some(MateAnchor::new([0.0, 0.0, 0.0], [0.0, 1.0, 0.0]));
    }
    let out = asm.solve_and_build(0.4);
    let tmp_dir = std::env::temp_dir().join(format!("hainbuch_urdf_pivot_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    let urdf_path = tmp_dir.join("off_origin.urdf");
    out.export_urdf(&asm, &urdf_path).expect("URDF export");
    let xml = std::fs::read_to_string(&urdf_path).expect("read URDF");
    let _ = std::fs::remove_dir_all(&tmp_dir);

    let joint_sec = xml.split("<joint ").nth(1).expect("revolute joint section");
    let j_xyz_str = joint_sec
        .split("<origin xyz=\"")
        .nth(1)
        .and_then(|s| s.split('"').next())
        .expect("joint origin xyz");
    let j_xyz: Vec<f64> = j_xyz_str
        .split_whitespace()
        .map(|v| v.parse::<f64>().unwrap())
        .collect();
    assert!(
        (j_xyz[0] - 0.2).abs() < 1e-4 && (j_xyz[1] - 0.02).abs() < 1e-4 && j_xyz[2].abs() < 1e-4,
        "Expected revolute joint origin at [0.200, 0.020, 0.000] m, got {:?}",
        j_xyz
    );
    let arm_link_sec = xml
        .split("<link name=\"arm\">")
        .nth(1)
        .expect("arm link section");
    let vis_xyz_str = arm_link_sec
        .split("<visual>")
        .nth(1)
        .and_then(|s| s.split("<origin xyz=\"").nth(1))
        .and_then(|s| s.split('"').next())
        .expect("arm visual origin xyz");
    let vis_xyz: Vec<f64> = vis_xyz_str
        .split_whitespace()
        .map(|v| v.parse::<f64>().unwrap())
        .collect();
    assert!(
        (vis_xyz[0] + 0.2).abs() < 1e-4 && (vis_xyz[1] + 0.02).abs() < 1e-4,
        "Arm visual mesh must be shifted by -link_origin_m [-0.200, -0.020, 0.000], got {:?}",
        vis_xyz
    );
}

#[test]
fn face_pick_flush_planar_concentric_coincident_non_redundant_flex_patterns_and_toolbox_bindings() {
    let make_block = |name: &str, w: f64, d: f64, h: f64| -> PartDocument {
        let mut doc = PartDocument::empty(name);
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_rectangle(0.0, 0.0, w, d, false);
        let sid = doc.push_feature(
            "Sk",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Boss",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sid,
                depth_mm: h,
                symmetric: false,
                reverse: false,
            },
        );
        doc
    };

    // 1. Planar-to-planar face pick mates top face (+Y) of Base to top face (+Y) of Cap FACE-TO-FACE
    //    (Cap flips 180° so its picked face sits flush at Y=20 with ZERO solid interference!)
    let mut asm = AssemblyDocument::empty("FlushFacePick");
    let id_base = asm.add_part_component(
        "Base",
        "B-1",
        make_block("Base", 40.0, 40.0, 20.0),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.6, 0.6],
    );
    let id_cap = asm.add_part_component(
        "Cap",
        "C-1",
        make_block("Cap", 40.0, 40.0, 10.0),
        [0.0, 45.0, 0.0],
        [0.0, 0.0, 0.0],
        false,
        [0.8, 0.3, 0.3],
    );
    // Material override on EmbeddedPart must update mass
    asm.components
        .iter_mut()
        .find(|c| c.id == id_cap)
        .unwrap()
        .material = Some(MaterialKind::Aluminum6061);

    let out0 = asm.solve_and_build(0.35);
    let ca = out0.components.iter().find(|c| c.id == id_base).unwrap();
    let cb = out0.components.iter().find(|c| c.id == id_cap).unwrap();
    let top_a = ca
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("Base +Y face");
    let top_b = cb
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.99)
        .expect("Cap +Y face");

    let mid = asm
        .add_mate_from_picked_faces(ca, top_a.id, cb, top_b.id)
        .expect("add flush planar mate");
    let out_flush = asm.solve_and_build(0.35);
    assert!(
        out_flush.collisions.iter().all(|c| !c.report.interferes),
        "Flush planar face-pick mate must sit face-to-face without solid interference"
    );
    let cap_comp = out_flush
        .components
        .iter()
        .find(|c| c.id == id_cap)
        .unwrap();
    let expected_al_mass =
        (40.0 * 40.0 * 10.0 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();
    assert!(
        (cap_comp.mass_grams - expected_al_mass).abs() < 0.1,
        "EmbeddedPart material override must use Aluminum6061 density"
    );
    assert!(asm.flip_mate_alignment(mid));

    // 2. Concentric + Coincident share 2 rotational alignment rows (4 + 3 = 7 active equations, rank 5, 1 DOF):
    //    strict algebraic honesty flags BOTH mates as `PartiallyRedundant` and status as `OverConstrained`
    //    identically in BOTH `[Concentric, Coincident]` and `[Coincident, Concentric]` orders!
    let mut cc_asm = AssemblyDocument::empty("ConcentricCoincident");
    let ca_id = cc_asm.add_part_component(
        "FlangeA",
        "FA",
        PartDocument::sample_hainbuch_flange(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    let cb_id = cc_asm.add_part_component(
        "FlangeB",
        "FB",
        PartDocument::sample_hainbuch_flange(),
        [20.0, 40.0, -10.0],
        [10.0, 0.0, 5.0],
        false,
        [0.7; 3],
    );
    cc_asm.add_mate(
        "Conc",
        ca_id,
        cb_id,
        MateKind::Concentric { axis: MateAxis::Y },
    );
    cc_asm.add_mate(
        "Coinc",
        ca_id,
        cb_id,
        MateKind::Coincident {
            axis: MateAxis::Y,
            offset_mm: 50.0,
        },
    );
    let cc_out = cc_asm.solve_and_build(0.4);
    assert_eq!(cc_out.solve_status, AssemblySolveStatus::OverConstrained);
    assert_eq!(cc_out.total_remaining_dof, 1);
    assert_eq!(
        cc_out.mate_diagnostics[0].status,
        MateStatus::PartiallyRedundant
    );
    assert_eq!(cc_out.mate_diagnostics[0].active_equation_count, 4);
    assert_eq!(cc_out.mate_diagnostics[0].independent_rank_contribution, 2);
    assert_eq!(cc_out.mate_diagnostics[0].redundant_equation_count, 2);
    assert_eq!(
        cc_out.mate_diagnostics[1].status,
        MateStatus::PartiallyRedundant
    );
    assert_eq!(cc_out.mate_diagnostics[1].active_equation_count, 3);
    assert_eq!(cc_out.mate_diagnostics[1].independent_rank_contribution, 1);
    assert_eq!(cc_out.mate_diagnostics[1].redundant_equation_count, 2);

    // 3. Patterned flexible sub-assembly multiplies child circular pattern (2 × 6 = 12 bolts)
    //    AND rejects synthetic pattern component IDs in `add_mate_from_picked_faces`!
    let mut sub = AssemblyDocument::empty("SubFlange6Bolts");
    sub.add_part_component(
        "Hub",
        "HUB-1",
        make_block("Hub", 50.0, 50.0, 10.0),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    // Secondary fixed component inside sub with 90-deg rotation must keep its 90-deg relative pose!
    sub.add_part_component(
        "RotatedBracket",
        "BRK-1",
        make_block("Bracket", 30.0, 10.0, 8.0),
        [0.0, 10.0, 0.0],
        [0.0, 90.0, 0.0],
        true,
        [0.55; 3],
    );
    let bolt_seed = sub.add_part_component(
        "Bolt",
        "BLT-1",
        make_block("Bolt", 4.0, 4.0, 12.0),
        [18.0, 10.0, 0.0],
        [0.0; 3],
        false,
        [0.3; 3],
    );
    sub.add_circular_pattern("Circle6", bolt_seed, [0.0; 3], [0.0, 1.0, 0.0], 6, 360.0);

    let mut parent = AssemblyDocument::empty("Parent2xSub");
    let base_p = parent.add_part_component(
        "Table",
        "TBL-1",
        make_block("Table", 200.0, 100.0, 10.0),
        [0.0, -10.0, 0.0],
        [0.0; 3],
        true,
        [0.4; 3],
    );
    let flex_sub_id = parent.add_flexible_subassembly_component(
        "FlexStation",
        "ST-1",
        sub,
        [0.0, 0.0, 0.0],
        [0.0; 3],
        false,
        [0.6; 3],
    );
    parent.add_mate(
        "MountStation",
        base_p,
        flex_sub_id,
        MateKind::Rigid {
            offset_mm: [0.0, 10.0, 0.0],
        },
    );
    parent.add_linear_pattern(
        "TwoStations",
        flex_sub_id,
        [1.0, 0.0, 0.0],
        90.0,
        2,
        [0.0; 3],
        0.0,
        1,
    );
    let p_out = parent.solve_and_build(0.4);
    let bolt_qty = p_out
        .bom
        .iter()
        .find(|b| b.part_number == "BLT-1")
        .map(|b| b.quantity)
        .unwrap_or(0);
    assert_eq!(
        bolt_qty, 12,
        "2x linear pattern of 6x circular sub-pattern must produce 12 bolts"
    );
    let brk = p_out
        .components
        .iter()
        .find(|c| c.part_number == "BRK-1")
        .expect("RotatedBracket");
    let q_brk = Quat::from_euler_xyz_deg(brk.rotation_deg);
    let rot_x = q_brk.rot_vec([1.0, 0.0, 0.0]);
    assert!(
        rot_x[2].abs() > 0.99,
        "Secondary fixed sub-assembly part must preserve 90-deg Y rotation, got {:?}",
        rot_x
    );
    // Pattern instance ID is not in `parent.components`, so `add_mate_from_picked_faces` must reject it
    let table_rc = p_out.components.iter().find(|c| c.id == base_p).unwrap();
    assert!(parent
        .add_mate_from_picked_faces(table_rc, 1, brk, 1)
        .is_err());

    // 4. LimitDistance validation rejects min_mm > max_mm
    let mut inv_lim = AssemblyDocument::empty("BadLimit");
    let la = inv_lim.add_part_component(
        "A",
        "A",
        make_block("A", 10.0, 10.0, 10.0),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    let lb = inv_lim.add_part_component(
        "B",
        "B",
        make_block("B", 10.0, 10.0, 10.0),
        [0.0, 20.0, 0.0],
        [0.0; 3],
        false,
        [0.5; 3],
    );
    inv_lim.add_mate(
        "Inverted",
        la,
        lb,
        MateKind::LimitDistance {
            axis: MateAxis::Y,
            min_mm: 50.0,
            max_mm: 10.0,
        },
    );
    assert!(inv_lim.validate().is_err());

    // 5. Toolbox generated PartDocument binds global parameters (`L`, `d`) live on rebuild
    let mut screw_doc = crate::toolbox::generate_toolbox_part_document(
        &crate::toolbox::ToolboxSpec::Din912SocketScrew {
            metric_size: 8,
            length_mm: 25.0,
        },
    )
    .expect("DIN 912 M8x25");
    let v25 = screw_doc.rebuild(0.3).mass_props.volume_mm3;
    screw_doc.set_parameter("L", "50", "mm", "Verlängerter Schaft");
    let v50 = screw_doc.rebuild(0.3).mass_props.volume_mm3;
    let expected_delta = std::f64::consts::PI * 4.0_f64.powi(2) * 25.0;
    assert!(
        ((v50 - v25) - expected_delta).abs() < 5.0,
        "Updating global parameter L=50 on toolbox screw must grow volume by ~{expected_delta:.1}, got {:.1}",
        v50 - v25
    );
}

#[test]
fn v17_5_assembly_reports_missing_step_unspecified_material_and_rejects_unknown_material_json() {
    let make_box_doc = |name: &str, w: f64, d: f64, h: f64| -> PartDocument {
        let mut doc = PartDocument::empty(name);
        let mut sk = hainbuch_sketch::Sketch2D::new();
        sk.add_constrained_rect(-0.5 * w, -0.5 * d, w, d);
        let sk_id = doc.push_feature(
            "Skizze",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk,
            },
        );
        doc.push_feature(
            "Block",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: sk_id,
                depth_mm: h,
                symmetric: false,
                reverse: false,
            },
        );
        doc
    };
    // 1. Missing external STEP file MUST populate `missing_components` and `has_blocking_errors()`
    //    across full build, lightweight LDR build, and lightweight instancing summary!
    let mut asm = AssemblyDocument::empty("MissingAndMaterialDiagnostics");
    asm.add_part_component(
        "ValidBase",
        "BASE-01",
        make_box_doc("Base", 30.0, 20.0, 20.0),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.65; 3],
    );
    let missing_path = std::env::temp_dir().join("hainbuch_v17_5_nonexistent_ghost_part.step");
    let _ = std::fs::remove_file(&missing_path);
    asm.add_step_component(
        "MissingSpindle",
        "STEP-404",
        missing_path,
        [0.0, 40.0, 0.0],
        [0.0; 3],
        false,
        [0.8, 0.2, 0.2],
    );

    let full_out = asm.solve_and_build(0.35);
    assert!(
        full_out.has_blocking_errors(),
        "Missing external STEP component must trigger has_blocking_errors()"
    );
    assert_eq!(full_out.missing_components.len(), 1);
    assert!(full_out.missing_components[0].contains("MissingSpindle"));
    assert_eq!(
        full_out.material_warnings.len(),
        1,
        "STEP component with unspecified material must emit an explicit material warning"
    );

    let tmp_cache = std::env::temp_dir().join(format!(
        "hainbuch_v17_5_asm_diag_cache_{}",
        std::process::id()
    ));
    let ldr_out = asm.solve_and_build_lightweight(0.35, Some(&tmp_cache));
    assert!(ldr_out.has_blocking_errors());
    assert_eq!(ldr_out.missing_components.len(), 1);
    assert_eq!(ldr_out.material_warnings.len(), 1);
    let _ = std::fs::remove_dir_all(&tmp_cache);

    let lw_sum = asm.build_lightweight(0.35);
    assert_eq!(lw_sum.missing_components.len(), 1);
    assert_eq!(lw_sum.material_warnings.len(), 1);

    // 2. Unknown material identifier in assembly JSON MUST fail explicitly instead of silently falling back
    let mut good_asm = AssemblyDocument::empty("JsonMatCheck");
    good_asm.add_part_component(
        "P1",
        "P-1",
        make_box_doc("P1", 10.0, 10.0, 10.0),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    good_asm.components[0].material = Some(MaterialKind::Aluminum6061);
    let good_json = serde_json::to_string(&good_asm).unwrap();
    let forged_json = good_json.replace("\"Aluminum6061\"", "\"Unobtainium999\"");
    assert!(
        AssemblyDocument::from_json_str(&forged_json).is_err(),
        "Unknown material string in .hcasm JSON must be rejected explicitly"
    );
}

#[test]
fn v17_6_sparse_assembly_solver_1000_mated_parts_and_bvh_broadphase_exactness() {
    // 1. 1,000 mated components:
    //    - 1 giant coupled serial chain of 60 rigid-mated parts (354 free DOFs -> exercises BOTH
    //      RCM Sparse LDLT AND Row-Sparse Givens QR with 0 dense N×N allocation!)
    //    - 235 independent 4-part mated clusters (940 components, 705 mates -> exercises parallel DSU!)
    let mut asm = AssemblyDocument::empty("V17_6_Sparse_1000_Mated");
    let dummy_part = PartDocument::empty("KinematicNode");

    // 60-part serial chain anchored at component 0
    let mut prev_id = asm.add_part_component(
        "Chain_000",
        "CH-0",
        dummy_part.clone(),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    for k in 1..60 {
        let cur = asm.add_part_component(
            format!("Chain_{k:03}"),
            format!("CH-{k}"),
            dummy_part.clone(),
            // Intentionally perturb initial pose so the sparse LM solver must actually converge!
            [(k as f64) * 20.0 + 1.5, 0.8, -0.5],
            [2.0, -1.5, 1.0],
            false,
            [0.6; 3],
        );
        asm.add_mate(
            format!("ChainRigid_{k}"),
            prev_id,
            cur,
            MateKind::Rigid {
                offset_mm: [20.0, 0.0, 0.0],
            },
        );
        prev_id = cur;
    }

    // 235 independent 4-part clusters (each: 1 fixed anchor + 3 mated free parts = 940 components)
    for cl in 0..235 {
        let bx = (cl % 20) as f64 * 120.0;
        let bz = (cl / 20) as f64 * 120.0 + 200.0;
        let anc = asm.add_part_component(
            format!("Cl_{cl}_A"),
            "CL-A",
            dummy_part.clone(),
            [bx, 0.0, bz],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let mut p_prev = anc;
        for step in 1..=3 {
            let pid = asm.add_part_component(
                format!("Cl_{cl}_P{step}"),
                "CL-P",
                dummy_part.clone(),
                [bx + 0.5, (step as f64) * 15.0 - 1.2, bz + 0.4],
                [1.0, 0.5, -1.0],
                false,
                [0.7; 3],
            );
            asm.add_mate(
                format!("Cl_{cl}_M{step}"),
                p_prev,
                pid,
                MateKind::Rigid {
                    offset_mm: [0.0, 15.0, 0.0],
                },
            );
            p_prev = pid;
        }
    }
    assert_eq!(asm.components.len(), 1000);
    assert_eq!(asm.mates.len(), 59 + 235 * 3);

    let kin = asm.solve_kinematics_summary();
    assert_eq!(kin.solve_status, AssemblySolveStatus::FullyConstrained);
    assert_eq!(kin.total_remaining_dof, 0);
    assert!(
        kin.mate_residual_mm < 1e-4,
        "1,000-part sparse kinematic residual too high: {}",
        kin.mate_residual_mm
    );
    assert!(
        kin.mate_angular_residual_deg < 1e-3,
        "1,000-part sparse angular residual too high: {}",
        kin.mate_angular_residual_deg
    );
    assert_eq!(kin.cluster_count, 236);
    assert!(
        kin.used_sparse_ldlt && kin.used_sparse_qr,
        "60-part serial chain (354 DOFs) must activate both RCM Sparse LDLT and Sparse Givens QR"
    );

    // 2. Hierarchical 3D AABB BVH broad-phase MUST match brute-force O(N^2) pair set 100% identically
    let mut rng: u64 = 0x1760_AABB_B440_1234;
    let mut next_f = || -> f64 {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        (rng as f64) / (u64::MAX as f64)
    };
    let mut aabbs = Vec::with_capacity(240);
    for _ in 0..240 {
        let cx = next_f() * 300.0;
        let cy = next_f() * 300.0;
        let cz = next_f() * 300.0;
        let hx = 4.0 + next_f() * 12.0;
        let hy = 4.0 + next_f() * 12.0;
        let hz = 4.0 + next_f() * 12.0;
        aabbs.push(([cx - hx, cy - hy, cz - hz], [cx + hx, cy + hy, cz + hz]));
    }
    let radius = 8.0_f64;
    let bvh_pairs: Vec<(usize, usize)> = query_assembly_broadphase_pairs(&aabbs, radius)
        .into_iter()
        .map(|(i, j, _)| (i, j))
        .collect();
    let mut bf_pairs = Vec::new();
    for i in 0..aabbs.len() {
        for j in (i + 1)..aabbs.len() {
            let (d, _, _) = aabb_closest_points(aabbs[i].0, aabbs[i].1, aabbs[j].0, aabbs[j].1);
            if d <= radius + 1e-9 {
                bf_pairs.push((i, j));
            }
        }
    }
    assert_eq!(
        bvh_pairs, bf_pairs,
        "Hierarchical AABB BVH broad-phase must match O(N^2) brute-force exactly"
    );
}

#[test]
fn v17_7_large_nullspace_coupled_movable_never_false_fully_constrained_and_bounded_pool() {
    // 1. P0 Counterexample: Single coupled cluster with n_vars = 25*6 = 150 (> 120 -> SparseGivensQr)
    //    and rem > 64 free DOFs (exceeds nullspace_basis_if_small(64) cap):
    //    - 25 components connected in one chain by 24 Distance(X) mates (each removes 1 DOF, leaving
    //      5 DOFs/link => 150 - 24 = 126 remaining DOFs > 64!).
    //    - Plus a rigid link `A --Rigid-- B` at the start of the ungrounded chain: `A`'s columns are
    //      pivot columns in R depending on free columns of `B` (exactly the x_A - x_B = 0 failure mode!).
    //    - Neither A nor B may EVER be misclassified as `FullyConstrained`!
    let mut asm = AssemblyDocument::empty("V17_7_LargeNullspaceDof");
    let dummy = PartDocument::empty("Link");
    let mut ids = Vec::with_capacity(26);
    for i in 0..26usize {
        ids.push(asm.add_part_component(
            format!("Free_{i}"),
            "FL",
            dummy.clone(),
            [i as f64 * 12.0 + 0.3, 0.1, 0.0],
            [0.0; 3],
            false, // NONE fixed -> entire coupled chain floats!
            [0.6, 0.65, 0.7],
        ));
    }
    // Pivot-coupled pair A (ids[0]) --Rigid-- B (ids[1]) at start of the floating chain
    asm.add_mate(
        "Rigid_AB",
        ids[0],
        ids[1],
        MateKind::Rigid {
            offset_mm: [12.0, 0.0, 0.0],
        },
    );
    for i in 1..25usize {
        asm.add_mate(
            format!("Dist_{i}"),
            ids[i],
            ids[i + 1],
            MateKind::Distance {
                axis: MateAxis::X,
                distance_mm: 12.0,
            },
        );
    }
    let kin = asm.solve_kinematics_summary();
    assert!(kin.used_sparse_qr);
    assert!(
        kin.total_remaining_dof > 64,
        "Test must exercise large nullspace rem > 64, got {}",
        kin.total_remaining_dof
    );
    for &cid in &ids {
        assert_ne!(
            kin.dof_status.get(&cid),
            Some(&ComponentDofStatus::FullyConstrained),
            "P0 VIOLATION: ungrounded movable component #{cid} was falsely marked FullyConstrained!"
        );
    }

    // 2. P1 Bounded Worker Pool: 64 independent clusters must NEVER spawn 64 OS threads (<= 16 workers!)
    let mut many = AssemblyDocument::empty("V17_7_BoundedPool");
    for cl in 0..64usize {
        let a = many.add_part_component(
            format!("A_{cl}"),
            "A",
            dummy.clone(),
            [cl as f64 * 20.0, 0.0, 0.0],
            [0.0; 3],
            true,
            [0.7; 3],
        );
        let b = many.add_part_component(
            format!("B_{cl}"),
            "B",
            dummy.clone(),
            [cl as f64 * 20.0 + 10.5, 0.2, 0.0],
            [0.0; 3],
            false,
            [0.7; 3],
        );
        many.add_mate(
            format!("R_{cl}"),
            a,
            b,
            MateKind::Rigid {
                offset_mm: [10.0, 0.0, 0.0],
            },
        );
    }
    let many_kin = many.solve_kinematics_summary();
    assert_eq!(many_kin.cluster_count, 64);
    assert!(
        many_kin.worker_threads_used >= 1 && many_kin.worker_threads_used <= 16,
        "Bounded worker pool must cap threads <= 16, got {}",
        many_kin.worker_threads_used
    );
    assert!(many_kin.mate_residual_mm < 1e-5);
}

#[test]
fn v19_6_nested_subassembly_preserves_leaf_f64_transforms_edges_and_far_children_1um_step() {
    let make_asym_1um_part = || -> PartDocument {
        let mut doc = PartDocument::empty("AsymStep1umCore");
        let mut sk_base = hainbuch_sketch::Sketch2D::new();
        sk_base.add_rectangle(0.0, 0.0, 10.0, 8.0, false);
        let s1 = doc.push_feature(
            "SkBase",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_base,
            },
        );
        doc.push_feature(
            "BossBase",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 10.0,
                symmetric: false,
                reverse: false,
            },
        );
        let mut sk_step = hainbuch_sketch::Sketch2D::new();
        sk_step.add_rectangle(-2.75, 0.0, 4.5, 8.0, false);
        let s2 = doc.push_feature(
            "SkStep",
            crate::FeatureKind::Sketch {
                plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_step,
            },
        );
        doc.push_feature(
            "BossStep",
            crate::FeatureKind::ExtrudeBoss {
                sketch_id: s2,
                depth_mm: 10.001,
                symmetric: false,
                reverse: false,
            },
        );
        doc
    };

    let part = make_asym_1um_part();
    let far_offset = [750_000.0_f64, 0.0, 0.0];

    // 2-level nested rigid subassembly with far-separated children (0 m and 750 m!) + parent rotation + mirror!
    let mut inner_sub = AssemblyDocument::empty("WideInnerSub");
    inner_sub.add_part_component(
        "NearChild",
        "NEAR-1",
        part.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    inner_sub.add_part_component(
        "FarChild",
        "FAR-1",
        part.clone(),
        far_offset,
        [0.0; 3],
        true,
        [0.7; 3],
    );

    let mut top = AssemblyDocument::empty("WideTopNested");
    top.components.push(AssemblyComponent {
        id: 1,
        name: "WideSub".into(),
        part_number: "SUB-WIDE".into(),
        source: ComponentSource::SubAssembly(Box::new(inner_sub)),
        translation_mm: [0.0, 50.0, 0.0],
        rotation_deg: [0.0, 30.0, 0.0],
        fixed: true,
        flexible: false,
        suppressed: false,
        color: [0.7; 3],
        material: None,
    });
    top.add_mirror_pattern("MirrorZ", 1, [0.0, 0.0, 100.0], [0.0, 0.0, 1.0]);

    let tmp_cache = std::env::temp_dir().join(format!(
        "hainbuch_v19_6_core_nested_leaf_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&tmp_cache);

    let full_out = top.solve_and_build(0.05);
    let ldr_out = top.solve_and_build_lightweight(0.05, Some(&tmp_cache));
    let _ = std::fs::remove_dir_all(&tmp_cache);

    for (mode, out) in [("Full", &full_out), ("LDR", &ldr_out)] {
        assert_eq!(
            out.components.len(),
            2,
            "[{mode}] expected original + mirrored wide subassembly"
        );
        for (ci, comp) in out.components.iter().enumerate() {
            assert!(
                comp.mesh.has_floating_origin_local(),
                "[{mode} comp#{ci}] merged/reflected mesh must preserve floating-origin local buffers"
            );
            assert!(
                !comp.mesh.edges.is_empty(),
                "[{mode} comp#{ci}] merged/reflected/transformed mesh must preserve EdgeInfo metadata"
            );
            assert_eq!(
                comp.leaf_instances.len(),
                2,
                "[{mode} comp#{ci}] wide subassembly must retain 2 distinct lossless leaf instances"
            );
            let is_mirrored_comp = ci == 1;
            for (li, leaf) in comp.leaf_instances.iter().enumerate() {
                assert_eq!(leaf.mirrored, is_mirrored_comp);
                assert!(leaf.local_mesh.has_floating_origin_local());
                assert!(!leaf.local_mesh.edges.is_empty());
                // Check exact 1.000 um step height directly from leaf local vertices + composed f64 world_transform!
                let mut step_y = f64::NEG_INFINITY;
                let mut base_y = f64::NEG_INFINITY;
                for vi in 0..leaf.local_mesh.positions.len() {
                    let lp = leaf.local_mesh.world_position_f64(vi).unwrap();
                    let wp = mat4_transform_point_f64(&leaf.world_transform_f64, lp);
                    if lp[0] < -4.9 && lp[1] > 9.5 {
                        step_y = step_y.max(wp[1]);
                    }
                    if lp[0] > 4.9 && lp[1] > 9.5 {
                        base_y = base_y.max(wp[1]);
                    }
                }
                let dy_um = (step_y - base_y) * 1000.0;
                assert!(
                    (dy_um - 1.0).abs() < 0.02,
                    "[{mode} comp#{ci} leaf#{li}] expected exact 1.000 um step via composed f64 leaf transform, got {dy_um:.4} um"
                );
            }
            // Verify leaf face IDs are disjoint and match comp.mesh.faces!
            assert!(comp.leaf_instances[1].face_id_offset > comp.leaf_instances[0].face_id_offset);
        }

        // Verify infer_mate_from_picked_faces works even on pure-LDR (with comp.mesh cleared!)
        let mut comp_a = out.components[0].clone();
        let mut comp_b = out.components[1].clone();
        let fid_a = comp_a.leaf_instances[1].face_id_offset
            + comp_a.leaf_instances[1].local_mesh.faces[0].id;
        let fid_b = comp_b.leaf_instances[1].face_id_offset
            + comp_b.leaf_instances[1].local_mesh.faces[0].id;
        comp_a.mesh = RenderMesh::default();
        comp_b.mesh = RenderMesh::default();
        let inferred = infer_mate_from_picked_faces(&comp_a, fid_a, &comp_b, fid_b);
        assert!(
            inferred.is_ok(),
            "[{mode}] infer_mate_from_picked_faces must resolve exact f64 face from leaf_instances even when comp.mesh is empty: {inferred:?}"
        );
    }

    // Full and LDR must produce identical leaf face_id_offset & leaf_path topology!
    assert_eq!(
        full_out.components[0].leaf_instances[1].face_id_offset,
        ldr_out.components[0].leaf_instances[1].face_id_offset
    );
    assert_eq!(
        full_out.components[0].leaf_instances[1].component_path,
        ldr_out.components[0].leaf_instances[1].component_path
    );
}

#[test]
fn v19_9_perpendicular_parallel_antiparallel_mirrored_multiscale_and_deterministic() {
    let dummy = PartDocument::empty("PerpNode");

    let solve_perp_case = |label: &str,
                           pos_a: [f64; 3],
                           rot_a: [f64; 3],
                           anc_a: Option<MateAnchor>,
                           pos_b: [f64; 3],
                           rot_b: [f64; 3],
                           anc_b: Option<MateAnchor>,
                           extra_mate: Option<MateKind>|
     -> (AssemblyKinematicsSummary, f64, f64, [f64; 3], [f64; 3]) {
        let mut asm = AssemblyDocument::empty(label);
        let ca = asm.add_part_component("Base", "A", dummy.clone(), pos_a, rot_a, true, [0.6; 3]);
        let cb =
            asm.add_part_component("Bracket", "B", dummy.clone(), pos_b, rot_b, false, [0.8; 3]);
        if let Some(mk) = extra_mate {
            asm.add_geometric_mate("Extra", ca, cb, mk, anc_a, anc_b);
        }
        asm.add_geometric_mate(
            "PerpY",
            ca,
            cb,
            MateKind::Perpendicular { axis: MateAxis::Y },
            anc_a,
            anc_b,
        );
        let flattened = flatten_assembly_for_solve(&asm);
        let mut diags = Vec::new();
        let t0 = std::time::Instant::now();
        let solved = asm.solve_flattened_kinematics(&flattened, &mut diags);
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let qa = Quat::from_euler_xyz_deg(solved.rot[&ca]);
        let qb = Quat::from_euler_xyz_deg(solved.rot[&cb]);
        let ax_a = anc_a.map_or([0.0, 1.0, 0.0], |a| a.axis);
        let ax_b = anc_b.map_or([0.0, 1.0, 0.0], |b| b.axis);
        let wa_n = v3_norm(qa.rot_vec(ax_a));
        let wb_n = v3_norm(qb.rot_vec(ax_b));
        let dot = v3_dot(wa_n, wb_n);
        let angle_deg = dot.clamp(-1.0, 1.0).acos().to_degrees();
        let summary = AssemblyKinematicsSummary {
            solve_status: solved.solve_status,
            total_remaining_dof: solved.total_remaining_dof,
            mate_residual_mm: solved.mate_residual_mm,
            mate_angular_residual_deg: solved.mate_angular_residual_deg,
            cluster_count: solved.cluster_count,
            worker_threads_used: solved.worker_threads_used,
            used_sparse_ldlt: solved.used_sparse_ldlt,
            used_sparse_qr: solved.used_sparse_qr,
            max_lm_iterations: solved.max_lm_iterations,
            mate_diagnostics: solved.mate_diagnostics,
            dof_status: solved.dof_status,
            diagnostics: diags,
            elapsed_ms,
        };
        eprintln!(
            "[PERP {label}] status={:?} dof={} iters={} dot={:.3e} angle={:.6}deg ang_res={:.6}deg lin_res={:.3e}mm rot_b={:?} t={:.3}ms",
            summary.solve_status,
            summary.total_remaining_dof,
            solved.max_lm_iterations,
            dot,
            angle_deg,
            summary.mate_angular_residual_deg,
            summary.mate_residual_mm,
            solved.rot[&cb],
            elapsed_ms
        );
        (summary, dot, angle_deg, solved.pos[&cb], solved.rot[&cb])
    };

    // 1. Parallel 0-deg identity start
    let (s_par, dot_par, ang_par, pos_par, rot_par) = solve_perp_case(
        "Parallel_0deg",
        [0.0; 3],
        [0.0; 3],
        None,
        [0.0, 50.0, 0.0],
        [0.0; 3],
        None,
        None,
    );

    // 2. Antiparallel 180-deg start (rotated 180 deg)
    let (s_anti, dot_anti, ang_anti, _, _) = solve_perp_case(
        "Antiparallel_180deg",
        [0.0; 3],
        [0.0; 3],
        None,
        [0.0, 50.0, 0.0],
        [180.0, 0.0, 0.0],
        None,
        None,
    );

    // 3. Mirrored / opposite anchor normals on tilted diagonal axis
    let (s_mir, dot_mir, ang_mir, _, _) = solve_perp_case(
        "Mirrored_OppositeNormals",
        [0.0; 3],
        [0.0; 3],
        Some(MateAnchor::new([0.0; 3], [1.0, 1.0, 1.0])),
        [20.0, 20.0, 20.0],
        [0.0; 3],
        Some(MateAnchor::new([0.0; 3], [-1.0, -1.0, -1.0])),
        None,
    );

    // 4. Multi-scale: 10 mm small bracket mated to 1,000 mm large base frame (parallel start)
    let (s_ms, dot_ms, ang_ms, _, _) = solve_perp_case(
        "MultiScale_10mm_on_1000mm",
        [0.0; 3],
        [0.0; 3],
        Some(MateAnchor::new([1000.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
        [1000.0, 5.0, 0.0],
        [0.0; 3],
        Some(MateAnchor::new([0.0, -5.0, 0.0], [0.0, 1.0, 0.0])),
        Some(MateKind::Distance {
            axis: MateAxis::X,
            distance_mm: 0.0,
        }),
    );

    // 5. Constrained axis: Revolute(X) locks canonical Z-kick axis -> must rotate around X!
    let (s_rev, dot_rev, ang_rev, _, _) = {
        let mut asm = AssemblyDocument::empty("RevoluteX_Plus_PerpY");
        let ca = asm.add_part_component(
            "Base",
            "A",
            dummy.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.6; 3],
        );
        let cb = asm.add_part_component(
            "Arm",
            "B",
            dummy.clone(),
            [0.0; 3],
            [0.0; 3],
            false,
            [0.8; 3],
        );
        asm.add_mate(
            "RevX",
            ca,
            cb,
            MateKind::Revolute {
                axis: MateAxis::X,
                axial_offset_mm: 0.0,
            },
        );
        asm.add_mate(
            "PerpY",
            ca,
            cb,
            MateKind::Perpendicular { axis: MateAxis::Y },
        );
        let flattened = flatten_assembly_for_solve(&asm);
        let mut diags = Vec::new();
        let t0 = std::time::Instant::now();
        let solved = asm.solve_flattened_kinematics(&flattened, &mut diags);
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let qa = Quat::from_euler_xyz_deg(solved.rot[&ca]);
        let qb = Quat::from_euler_xyz_deg(solved.rot[&cb]);
        let dot = v3_dot(qa.rot_vec([0.0, 1.0, 0.0]), qb.rot_vec([0.0, 1.0, 0.0]));
        let ang = dot.clamp(-1.0, 1.0).acos().to_degrees();
        let summary = AssemblyKinematicsSummary {
            solve_status: solved.solve_status,
            total_remaining_dof: solved.total_remaining_dof,
            mate_residual_mm: solved.mate_residual_mm,
            mate_angular_residual_deg: solved.mate_angular_residual_deg,
            cluster_count: solved.cluster_count,
            worker_threads_used: solved.worker_threads_used,
            used_sparse_ldlt: solved.used_sparse_ldlt,
            used_sparse_qr: solved.used_sparse_qr,
            max_lm_iterations: solved.max_lm_iterations,
            mate_diagnostics: solved.mate_diagnostics,
            dof_status: solved.dof_status,
            diagnostics: diags,
            elapsed_ms,
        };
        eprintln!(
            "[PERP RevoluteX_Plus_PerpY] status={:?} dof={} iters={} dot={:.3e} angle={:.6}deg ang_res={:.6}deg lin_res={:.3e}mm rot_b={:?} t={:.3}ms",
            summary.solve_status,
            summary.total_remaining_dof,
            solved.max_lm_iterations,
            dot,
            ang,
            summary.mate_angular_residual_deg,
            summary.mate_residual_mm,
            solved.rot[&cb],
            elapsed_ms
        );
        (summary, dot, ang, solved.pos[&cb], solved.rot[&cb])
    };

    // 6. Motion solver `solve_kinematic_poses_lm` parallel start
    let lm_dot = {
        let mate = AssemblyMate {
            id: 1,
            name: "PerpLM".into(),
            comp_a: 1,
            comp_b: 2,
            kind: MateKind::Perpendicular { axis: MateAxis::Y },
            anchor_a: None,
            anchor_b: None,
            suppressed: false,
        };
        let mut fixed = HashMap::new();
        fixed.insert(
            1,
            Pose3D {
                t: [0.0; 3],
                q: Quat::IDENTITY,
            },
        );
        let init_free = vec![Pose3D {
            t: [0.0, 50.0, 0.0],
            q: Quat::IDENTITY,
        }];
        let (poses, lin_r, ang_r) = solve_kinematic_poses_lm(&[&mate], &fixed, &[2], &init_free);
        let dot = v3_dot([0.0, 1.0, 0.0], poses[0].q.rot_vec([0.0, 1.0, 0.0]));
        eprintln!(
            "[PERP MotionLM] dot={:.3e} angle={:.6}deg lin_res={:.3e}mm ang_res={:.6}deg",
            dot,
            dot.clamp(-1.0, 1.0).acos().to_degrees(),
            lin_r,
            ang_r
        );
        dot
    };

    // 7. Coupled Perpendicular + Rigid chain (tests saddle-point escape when single-body kick increases Rigid cost)
    let (s_chain, dot_chain) = {
        let mut asm = AssemblyDocument::empty("Perp_Plus_RigidChain");
        let ca = asm.add_part_component(
            "Base",
            "A",
            dummy.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.6; 3],
        );
        let cb = asm.add_part_component(
            "Mid",
            "B",
            dummy.clone(),
            [0.0, 20.0, 0.0],
            [0.0; 3],
            false,
            [0.7; 3],
        );
        let cc = asm.add_part_component(
            "Tip",
            "C",
            dummy.clone(),
            [0.0, 40.0, 0.0],
            [0.0; 3],
            false,
            [0.8; 3],
        );
        asm.add_mate(
            "PerpAB",
            ca,
            cb,
            MateKind::Perpendicular { axis: MateAxis::Y },
        );
        asm.add_mate(
            "RigidBC",
            cb,
            cc,
            MateKind::Rigid {
                offset_mm: [0.0, 20.0, 0.0],
            },
        );
        let flattened = flatten_assembly_for_solve(&asm);
        let mut diags = Vec::new();
        let solved = asm.solve_flattened_kinematics(&flattened, &mut diags);
        let qa = Quat::from_euler_xyz_deg(solved.rot[&ca]);
        let qb = Quat::from_euler_xyz_deg(solved.rot[&cb]);
        let dot = v3_dot(qa.rot_vec([0.0, 1.0, 0.0]), qb.rot_vec([0.0, 1.0, 0.0]));
        let summary = AssemblyKinematicsSummary {
            solve_status: solved.solve_status,
            total_remaining_dof: solved.total_remaining_dof,
            mate_residual_mm: solved.mate_residual_mm,
            mate_angular_residual_deg: solved.mate_angular_residual_deg,
            cluster_count: solved.cluster_count,
            worker_threads_used: solved.worker_threads_used,
            used_sparse_ldlt: solved.used_sparse_ldlt,
            used_sparse_qr: solved.used_sparse_qr,
            max_lm_iterations: solved.max_lm_iterations,
            mate_diagnostics: solved.mate_diagnostics,
            dof_status: solved.dof_status,
            diagnostics: diags,
            elapsed_ms: 0.0,
        };
        eprintln!(
            "[PERP CoupledChain] status={:?} dof={} iters={} dot={:.3e} lin_res={:.3e} ang_res={:.3e}",
            summary.solve_status, summary.total_remaining_dof, solved.max_lm_iterations, dot, summary.mate_residual_mm, summary.mate_angular_residual_deg
        );
        (summary, dot)
    };

    // 8. Genuine conflict Parallel(Y) + Perpendicular(Y) must stay Inconsistent with exact 90-deg angle error
    let s_conflict = {
        let mut asm = AssemblyDocument::empty("ParY_PerpY_Conflict");
        let ca = asm.add_part_component(
            "Base",
            "A",
            dummy.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.6; 3],
        );
        let cb = asm.add_part_component(
            "Part",
            "B",
            dummy.clone(),
            [0.0, 20.0, 0.0],
            [0.0; 3],
            false,
            [0.7; 3],
        );
        asm.add_mate("ParY", ca, cb, MateKind::Parallel { axis: MateAxis::Y });
        asm.add_mate(
            "PerpY",
            ca,
            cb,
            MateKind::Perpendicular { axis: MateAxis::Y },
        );
        asm.solve_kinematics_summary()
    };

    // 9. Determinism check across 5 repeated runs
    for run in 0..5 {
        let (_, _, _, p, r) = solve_perp_case(
            "Determinism",
            [0.0; 3],
            [0.0; 3],
            None,
            [0.0, 50.0, 0.0],
            [0.0; 3],
            None,
            None,
        );
        assert_eq!(
            p, pos_par,
            "run {run} position must be bit-exact deterministic"
        );
        assert_eq!(
            r, rot_par,
            "run {run} rotation must be bit-exact deterministic"
        );
    }

    assert!(
        dot_par.abs() < 1e-9,
        "Parallel 0° failed: dot={dot_par:.3e} ang={ang_par:.4}°"
    );
    assert_eq!(s_par.solve_status, AssemblySolveStatus::UnderConstrained);
    assert_eq!(s_par.total_remaining_dof, 5);
    assert!(
        dot_anti.abs() < 1e-9,
        "Antiparallel 180° failed: dot={dot_anti:.3e} ang={ang_anti:.4}°"
    );
    assert_eq!(s_anti.solve_status, AssemblySolveStatus::UnderConstrained);
    assert!(
        dot_mir.abs() < 1e-9,
        "Mirrored opposite normals failed: dot={dot_mir:.3e} ang={ang_mir:.4}°"
    );
    assert_eq!(s_mir.solve_status, AssemblySolveStatus::UnderConstrained);
    assert!(
        dot_ms.abs() < 1e-9,
        "Multi-scale 10mm/1000mm failed: dot={dot_ms:.3e} ang={ang_ms:.4}°"
    );
    assert_eq!(s_ms.solve_status, AssemblySolveStatus::UnderConstrained);
    assert!(
        dot_rev.abs() < 1e-9,
        "RevoluteX+PerpY failed: dot={dot_rev:.3e} ang={ang_rev:.4}°"
    );
    assert_eq!(s_rev.solve_status, AssemblySolveStatus::FullyConstrained);
    assert_eq!(s_rev.total_remaining_dof, 0);
    assert!(
        dot_chain.abs() < 1e-9,
        "Coupled Perp+Rigid chain failed: dot={dot_chain:.3e}"
    );
    assert_eq!(s_chain.solve_status, AssemblySolveStatus::UnderConstrained);
    assert_eq!(s_chain.total_remaining_dof, 5);
    assert_eq!(s_conflict.solve_status, AssemblySolveStatus::Inconsistent);
    assert!(s_conflict.mate_angular_residual_deg > 30.0);
    assert!(
        lm_dot.abs() < 1e-9,
        "Motion LM parallel start failed: dot={lm_dot:.3e}"
    );
}

#[test]
fn v19_9_partial_redundancy_and_permutation_consistency_dense_and_sparse() {
    let dummy = PartDocument::empty("PermNode");

    // Helper: optionally appends a 22-part rigid tail (>120 free DOFs) so the EXACT SAME
    // mate subset is tested on BOTH dense (<=120 DOFs) AND sparse QR (>120 DOFs) paths!
    let eval_perm = |label: &str,
                     sparse: bool,
                     mates: &[(&str, MateKind, Option<MateAnchor>, Option<MateAnchor>)]|
     -> AssemblyKinematicsSummary {
        let mut asm = AssemblyDocument::empty(label);
        let ca = asm.add_part_component(
            "Base",
            "A",
            dummy.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.6; 3],
        );
        let cb = asm.add_part_component(
            "PartB",
            "B",
            dummy.clone(),
            [0.0, 20.0, 0.0],
            [0.0; 3],
            false,
            [0.8; 3],
        );
        for (name, kind, aa, ab) in mates {
            asm.add_geometric_mate(*name, ca, cb, kind.clone(), *aa, *ab);
        }
        if sparse {
            let mut prev = cb;
            for k in 0..22usize {
                let nxt = asm.add_part_component(
                    format!("Tail_{k}"),
                    "T",
                    dummy.clone(),
                    [(k + 1) as f64 * 10.0, 20.0, 0.0],
                    [0.0; 3],
                    false,
                    [0.7; 3],
                );
                asm.add_mate(
                    format!("TailRigid_{k}"),
                    prev,
                    nxt,
                    MateKind::Rigid {
                        offset_mm: [10.0, 0.0, 0.0],
                    },
                );
                prev = nxt;
            }
        }
        let s = asm.solve_kinematics_summary();
        let statuses: Vec<(&str, MateStatus)> = s
            .mate_diagnostics
            .iter()
            .take(mates.len())
            .map(|d| (d.name.as_str(), d.status))
            .collect();
        eprintln!(
            "[PERM {label} sparse={sparse}] used_sparse_qr={} status={:?} dof={} lin_res={:.3e} ang_res={:.3e} mates={:?}",
            s.used_sparse_qr, s.solve_status, s.total_remaining_dof, s.mate_residual_mm, s.mate_angular_residual_deg, statuses
        );
        s
    };

    for sparse in [false, true] {
        // 1. [Coincident, Revolute] vs [Revolute, Coincident]: 3 + 5 = 8 eqs, rank 5, dof 1
        let m_coinc = (
            "Coinc",
            MateKind::Coincident {
                axis: MateAxis::Y,
                offset_mm: 20.0,
            },
            None,
            None,
        );
        let m_rev = (
            "Rev",
            MateKind::Revolute {
                axis: MateAxis::Y,
                axial_offset_mm: 20.0,
            },
            None,
            None,
        );
        let s_cr = eval_perm("Coinc_Rev", sparse, &[m_coinc.clone(), m_rev.clone()]);
        let s_rc = eval_perm("Rev_Coinc", sparse, &[m_rev, m_coinc]);

        // 2. [Distance, Rigid] vs [Rigid, Distance]: 1 + 6 = 7 eqs, rank 6, dof 0
        let m_dist = (
            "Dist",
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 20.0,
            },
            None,
            None,
        );
        let m_rigid = (
            "Rigid",
            MateKind::Rigid {
                offset_mm: [0.0, 20.0, 0.0],
            },
            None,
            None,
        );
        let s_dr = eval_perm("Dist_Rigid", sparse, &[m_dist.clone(), m_rigid.clone()]);
        let s_rd = eval_perm("Rigid_Dist", sparse, &[m_rigid, m_dist]);

        // 3. All 3! = 6 permutations of [Concentric(Y), Parallel(Y), Perpendicular(X)]: 4+2+1=7 eqs, rank 5, dof 1
        let m_conc = (
            "ConcY",
            MateKind::Concentric { axis: MateAxis::Y },
            None,
            None,
        );
        let m_par = ("ParY", MateKind::Parallel { axis: MateAxis::Y }, None, None);
        let m_perp = (
            "PerpX",
            MateKind::Perpendicular { axis: MateAxis::X },
            Some(MateAnchor::new([0.0; 3], [1.0, 0.0, 0.0])),
            Some(MateAnchor::new([0.0; 3], [1.0, 0.0, 0.0])),
        );
        let triple = [m_conc, m_par, m_perp];
        let perms3: [[usize; 3]; 6] = [
            [0, 1, 2],
            [0, 2, 1],
            [1, 0, 2],
            [1, 2, 0],
            [2, 0, 1],
            [2, 1, 0],
        ];
        let mut s_triple = Vec::new();
        for p in perms3 {
            let ordered = [
                triple[p[0]].clone(),
                triple[p[1]].clone(),
                triple[p[2]].clone(),
            ];
            s_triple.push(eval_perm(
                &format!("CPP_{}{}{}", p[0], p[1], p[2]),
                sparse,
                &ordered,
            ));
        }

        // 4. All 3! = 6 permutations of conflicting + valid [Concentric(Y), Dist(Y, 40), Dist(Y, 80)]
        let m_c_ok = (
            "ConcY",
            MateKind::Concentric { axis: MateAxis::Y },
            None,
            None,
        );
        let m_d40 = (
            "Dist40",
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 40.0,
            },
            None,
            None,
        );
        let m_d80 = (
            "Dist80",
            MateKind::Distance {
                axis: MateAxis::Y,
                distance_mm: 80.0,
            },
            None,
            None,
        );
        let conf_triple = [m_c_ok, m_d40, m_d80];
        let mut s_conf = Vec::new();
        for p in perms3 {
            let ordered = [
                conf_triple[p[0]].clone(),
                conf_triple[p[1]].clone(),
                conf_triple[p[2]].clone(),
            ];
            s_conf.push(eval_perm(
                &format!("Conf_{}{}{}", p[0], p[1], p[2]),
                sparse,
                &ordered,
            ));
        }

        fn status_by_name<'a>(s: &'a AssemblyKinematicsSummary, name: &str) -> &'a MateDiagnostic {
            s.mate_diagnostics
                .iter()
                .find(|d| d.name == name)
                .expect("mate diagnostic by name")
        }

        assert_eq!(s_cr.used_sparse_qr, sparse);
        assert_eq!(
            s_cr.solve_status,
            AssemblySolveStatus::OverConstrained,
            "Coinc+Rev sparse={sparse}"
        );
        assert_eq!(
            s_rc.solve_status,
            AssemblySolveStatus::OverConstrained,
            "Rev+Coinc sparse={sparse}"
        );
        assert_eq!(s_cr.total_remaining_dof, 1);
        assert_eq!(s_rc.total_remaining_dof, 1);
        // Exact leave-one-out permutation invariance: Coinc is ALWAYS Redundant (0/3), Rev is ALWAYS PartiallyRedundant (2/5)!
        for s in [&s_cr, &s_rc] {
            let d_coinc = status_by_name(s, "Coinc");
            let d_rev = status_by_name(s, "Rev");
            assert_eq!(d_coinc.status, MateStatus::Redundant);
            assert_eq!(
                (
                    d_coinc.independent_rank_contribution,
                    d_coinc.active_equation_count,
                    d_coinc.redundant_equation_count
                ),
                (0, 3, 3)
            );
            assert_eq!(d_rev.status, MateStatus::PartiallyRedundant);
            assert_eq!(
                (
                    d_rev.independent_rank_contribution,
                    d_rev.active_equation_count,
                    d_rev.redundant_equation_count
                ),
                (2, 5, 3)
            );
        }

        assert_eq!(
            s_dr.solve_status,
            AssemblySolveStatus::OverConstrained,
            "Dist+Rigid sparse={sparse}"
        );
        assert_eq!(
            s_rd.solve_status,
            AssemblySolveStatus::OverConstrained,
            "Rigid+Dist sparse={sparse}"
        );
        assert_eq!(s_dr.total_remaining_dof, 0);
        assert_eq!(s_rd.total_remaining_dof, 0);
        // Exact leave-one-out permutation invariance: Dist is ALWAYS Redundant (0/1), Rigid is ALWAYS PartiallyRedundant (5/6)!
        for s in [&s_dr, &s_rd] {
            let d_dist = status_by_name(s, "Dist");
            let d_rigid = status_by_name(s, "Rigid");
            assert_eq!(d_dist.status, MateStatus::Redundant);
            assert_eq!(
                (
                    d_dist.independent_rank_contribution,
                    d_dist.active_equation_count,
                    d_dist.redundant_equation_count
                ),
                (0, 1, 1)
            );
            assert_eq!(d_rigid.status, MateStatus::PartiallyRedundant);
            assert_eq!(
                (
                    d_rigid.independent_rank_contribution,
                    d_rigid.active_equation_count,
                    d_rigid.redundant_equation_count
                ),
                (5, 6, 1)
            );
        }

        // All 6 permutations of [Concentric(Y), Parallel(Y), Perpendicular(X)]:
        // ConcY = PartiallyRedundant (2/4), ParY = Redundant (0/2), PerpX = Satisfied (1/1) in ALL 6 orders!
        for (pi, st) in s_triple.iter().enumerate() {
            assert_eq!(
                st.solve_status,
                AssemblySolveStatus::OverConstrained,
                "CPP perm {pi} sparse={sparse}"
            );
            assert_eq!(
                st.total_remaining_dof, 1,
                "CPP perm {pi} dof sparse={sparse}"
            );
            assert_eq!(
                status_by_name(st, "ConcY").status,
                MateStatus::PartiallyRedundant,
                "CPP perm {pi}"
            );
            assert_eq!(
                status_by_name(st, "ParY").status,
                MateStatus::Redundant,
                "CPP perm {pi}"
            );
            assert_eq!(
                status_by_name(st, "PerpX").status,
                MateStatus::Satisfied,
                "CPP perm {pi}"
            );
            let red_cnt = st
                .mate_diagnostics
                .iter()
                .filter(|d| d.status == MateStatus::Redundant)
                .count();
            let part_cnt = st
                .mate_diagnostics
                .iter()
                .filter(|d| d.status == MateStatus::PartiallyRedundant)
                .count();
            assert_eq!(
                (red_cnt, part_cnt),
                (1, 1),
                "CPP perm {pi} counts must match identically across all 3! orders"
            );
        }
        for (pi, st) in s_conf.iter().enumerate() {
            assert_eq!(
                st.solve_status,
                AssemblySolveStatus::Inconsistent,
                "Conf perm {pi} sparse={sparse}"
            );
            assert_eq!(
                st.total_remaining_dof, 2,
                "Conf perm {pi} must exclude conflicting rows so dof=2 (6-4), got {}",
                st.total_remaining_dof
            );
            assert_eq!(
                status_by_name(st, "ConcY").status,
                MateStatus::Satisfied,
                "Conf perm {pi}"
            );
            let conf_cnt = st
                .mate_diagnostics
                .iter()
                .filter(|d| d.status == MateStatus::Conflicting)
                .count();
            assert_eq!(conf_cnt, 2, "Conf perm {pi} conflicting count");
        }
    }

    // 5. Huge sparse cluster (> 64 mates) uses exact order-invariant left-nullspace classification (ker(J^T))!
    //    In BOTH [Dist, Rigid] and [Rigid, Dist] orders:
    //      - Dist  is ALWAYS Redundant (0/1, redundant=1)
    //      - Rigid is ALWAYS PartiallyRedundant (5/6, redundant=1)
    for rev_order in [false, true] {
        let mut asm = AssemblyDocument::empty("HugeSparseLeftNullspace68");
        let ca = asm.add_part_component(
            "Base",
            "A",
            dummy.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.6; 3],
        );
        let cb = asm.add_part_component(
            "PartB",
            "B",
            dummy.clone(),
            [0.0, 20.0, 0.0],
            [0.0; 3],
            false,
            [0.8; 3],
        );
        if !rev_order {
            asm.add_mate(
                "Dist",
                ca,
                cb,
                MateKind::Distance {
                    axis: MateAxis::Y,
                    distance_mm: 20.0,
                },
            );
            asm.add_mate(
                "Rigid",
                ca,
                cb,
                MateKind::Rigid {
                    offset_mm: [0.0, 20.0, 0.0],
                },
            );
        } else {
            asm.add_mate(
                "Rigid",
                ca,
                cb,
                MateKind::Rigid {
                    offset_mm: [0.0, 20.0, 0.0],
                },
            );
            asm.add_mate(
                "Dist",
                ca,
                cb,
                MateKind::Distance {
                    axis: MateAxis::Y,
                    distance_mm: 20.0,
                },
            );
        }
        let mut prev = cb;
        for k in 0..66usize {
            let nxt = asm.add_part_component(
                format!("H_{k}"),
                "H",
                dummy.clone(),
                [(k + 1) as f64 * 10.0, 20.0, 0.0],
                [0.0; 3],
                false,
                [0.7; 3],
            );
            asm.add_mate(
                format!("HR_{k}"),
                prev,
                nxt,
                MateKind::Rigid {
                    offset_mm: [10.0, 0.0, 0.0],
                },
            );
            prev = nxt;
        }
        let s = asm.solve_kinematics_summary();
        let d_dist = s
            .mate_diagnostics
            .iter()
            .find(|d| d.name == "Dist")
            .expect("Dist diag");
        let d_rigid = s
            .mate_diagnostics
            .iter()
            .find(|d| d.name == "Rigid")
            .expect("Rigid diag");
        eprintln!(
            "[HUGE_SPARSE_68 rev={rev_order}] used_sparse_qr={} status={:?} dof={} Dist={:?}({}/{}) Rigid={:?}({}/{})",
            s.used_sparse_qr,
            s.solve_status,
            s.total_remaining_dof,
            d_dist.status,
            d_dist.independent_rank_contribution,
            d_dist.active_equation_count,
            d_rigid.status,
            d_rigid.independent_rank_contribution,
            d_rigid.active_equation_count,
        );
        assert!(s.used_sparse_qr);
        assert_eq!(s.solve_status, AssemblySolveStatus::OverConstrained);
        assert_eq!(s.total_remaining_dof, 0);
        assert_eq!(d_dist.status, MateStatus::Redundant);
        assert_eq!(d_dist.independent_rank_contribution, 0);
        assert_eq!(d_dist.redundant_equation_count, 1);
        assert_eq!(d_rigid.status, MateStatus::PartiallyRedundant);
        assert_eq!(d_rigid.independent_rank_contribution, 5);
        assert_eq!(d_rigid.redundant_equation_count, 1);
    }
}

#[test]
fn v19_9_fixed_only_mate_satisfied_is_redundant_not_satisfied() {
    let dummy = PartDocument::empty("FixedNode");
    let mut asm = AssemblyDocument::empty("FixedFixedRedundant");
    let a = asm.add_part_component(
        "FixA",
        "A",
        dummy.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    let b = asm.add_part_component(
        "FixB",
        "B",
        dummy,
        [0.0, 20.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    asm.add_mate(
        "FixDist20",
        a,
        b,
        MateKind::Distance {
            axis: MateAxis::Y,
            distance_mm: 20.0,
        },
    );
    let s = asm.solve_kinematics_summary();
    eprintln!(
        "[FIXED_FIXED] status={:?} dof={} mate0={:?}",
        s.solve_status, s.total_remaining_dof, s.mate_diagnostics[0].status
    );
    assert_eq!(s.solve_status, AssemblySolveStatus::OverConstrained);
    assert_eq!(s.mate_diagnostics[0].status, MateStatus::Redundant);
}

#[test]
fn v19_9_scale_relative_rank_normalized_nullspace_and_sparse_qr_pivoting() {
    // 1. dense_nullspace_subset must return orthonormal unit basis vectors (`||v_i||_2 == 1`, `v_i · v_j == 0`)
    //    (Before fix: x0 + x1 + x2 = 0 gave unnormalized `[-1, 1, 0]` and `[-1, 0, 1]` with norm sqrt(2) and dot 1.0!)
    let jac = vec![1.0_f64, 1.0_f64, 1.0_f64];
    let (rk, nb) = dense_nullspace_subset(&jac, 3, &[0], 1e-6 * 3.0);
    assert_eq!(rk, 1);
    assert_eq!(nb.len(), 2);
    for (i, v) in nb.iter().enumerate() {
        let norm = v.iter().map(|x| x * x).sum::<f64>().sqrt();
        assert!(
            (norm - 1.0).abs() < 1e-12,
            "nullspace vec {i} must be unit-normalized, got {norm}"
        );
        let res = v[0] + v[1] + v[2];
        assert!(
            res.abs() < 1e-12,
            "nullspace vec {i} must satisfy J*v = 0, got {res}"
        );
    }
    let cross_dot: f64 = nb[0].iter().zip(&nb[1]).map(|(a, b)| a * b).sum();
    assert!(
        cross_dot.abs() < 1e-12,
        "nullspace basis vectors must be orthogonal, got dot={cross_dot}"
    );
    eprintln!("[NULLSPACE_ORTHO] rank={rk} norms=[1.0, 1.0] cross_dot={cross_dot:.3e}");

    // 2. SparseGivensQr must NOT drop weak coupling (0, 1e-7) when inserting [(0, 1e-7), (1, 1.0)]
    let mut qr = SparseGivensQr::new(2);
    let inc = qr.insert_row(vec![(0, 1e-7), (1, 1.0)], 1e-6);
    let mov = qr.movable_coordinates();
    eprintln!(
        "[SPARSE_QR_WEAK] inc={inc} rank={} movable={:?}",
        qr.rank, mov
    );
    assert!(inc && qr.rank == 1);
    assert_eq!(
        mov,
        vec![true, true],
        "weak coupling 1e-7*x0 + x1 = 0 couples x1 to free x0 -> both movable"
    );

    // 2b. Algebraic Givens fill-in cancellation: inserting tilted coupling (x0 + x1 - x2 - x3 = 0)
    //     BEFORE locking x0 = 0, x1 = 0 leaves fill-in on free column x3 inside R rows for x0/x1,
    //     yet ker(R) strictly forces x0 == x1 == 0! movable_coordinates() must return [false, false, true, true].
    let mut qr_cancel = SparseGivensQr::new(4);
    assert!(qr_cancel.insert_row(vec![(0, 1.0), (1, 1.0), (2, -1.0), (3, -1.0)], 1e-6));
    assert!(qr_cancel.insert_row(vec![(0, 1.0)], 1e-6));
    assert!(qr_cancel.insert_row(vec![(1, 1.0)], 1e-6));
    assert_eq!(qr_cancel.rank, 3);
    assert_eq!(
        qr_cancel.movable_coordinates(),
        vec![false, false, true, true],
        "Givens fill-in cancellation must keep locked coordinates (0, 1) strictly immovable"
    );

    // 3. Large-coordinate & large-span (1e6 mm) ungrounded sparse chain (>120 DOFs) with duplicate Distance mates:
    //    scale-relative rank tolerance `1e-6 * ||J||_inf` prevents FD noise from inflating rank!
    let dummy = PartDocument::empty("FarNode");
    let mut asm = AssemblyDocument::empty("FarSparse1e6");
    let mut ids = Vec::new();
    for i in 0..22usize {
        ids.push(asm.add_part_component(
            format!("Far_{i}"),
            "F",
            dummy.clone(),
            [1_000_000.0 + i as f64 * 15.0, 2_000_000.0, -500_000.0],
            [0.0; 3],
            false,
            [0.7; 3],
        ));
    }
    for i in 0..21usize {
        asm.add_mate(
            format!("DistX_{i}"),
            ids[i],
            ids[i + 1],
            MateKind::Distance {
                axis: MateAxis::X,
                distance_mm: 15.0,
            },
        );
    }
    // Add an anchor at 1e6 mm offset + duplicate mate on the first link to force huge ||J||_inf
    let mut asm_span = asm.clone();
    asm_span.add_geometric_mate(
        "FarLeverDist",
        ids[0],
        ids[1],
        MateKind::Distance {
            axis: MateAxis::Y,
            distance_mm: 0.0,
        },
        Some(MateAnchor::new([0.0, 0.0, 1_000_000.0], [0.0, 1.0, 0.0])),
        Some(MateAnchor::new([0.0, 0.0, 1_000_000.0], [0.0, 1.0, 0.0])),
    );
    asm_span.add_geometric_mate(
        "FarLeverDistDup",
        ids[0],
        ids[1],
        MateKind::Distance {
            axis: MateAxis::Y,
            distance_mm: 0.0,
        },
        Some(MateAnchor::new([0.0, 0.0, 1_000_000.0], [0.0, 1.0, 0.0])),
        Some(MateAnchor::new([0.0, 0.0, 1_000_000.0], [0.0, 1.0, 0.0])),
    );
    let s = asm.solve_kinematics_summary();
    let s_span = asm_span.solve_kinematics_summary();
    eprintln!(
        "[FAR_SPARSE_1E6] base_dof={} (exp {}) span_status={:?} span_dof={} (exp {})",
        s.total_remaining_dof,
        22 * 6 - 21,
        s_span.solve_status,
        s_span.total_remaining_dof,
        22 * 6 - 22
    );
    assert!(s.used_sparse_qr);
    assert_eq!(s.total_remaining_dof, 22 * 6 - 21);
    assert_eq!(s.solve_status, AssemblySolveStatus::UnderConstrained);
    assert!(s_span.used_sparse_qr);
    assert_eq!(s_span.total_remaining_dof, 22 * 6 - 22);
    assert_eq!(s_span.solve_status, AssemblySolveStatus::OverConstrained);
}

#[test]
fn v19_9_flexible_subassembly_propagates_unverified_even_with_other_free_children() {
    let dummy = PartDocument::empty("FlexChild");
    let mut sub = AssemblyDocument::empty("LargeFlexSub");
    let mut ids = Vec::with_capacity(26);
    for i in 0..26usize {
        ids.push(sub.add_part_component(
            format!("Link_{i}"),
            "L",
            dummy.clone(),
            [i as f64 * 12.0, 0.0, 0.0],
            [0.0; 3],
            false,
            [0.6; 3],
        ));
    }
    for i in 0..25usize {
        sub.add_mate(
            format!("Dist_{i}"),
            ids[i],
            ids[i + 1],
            MateKind::Distance {
                axis: MateAxis::X,
                distance_mm: 12.0,
            },
        );
    }
    // Add an extra unmated free child inside the same flexible subassembly so `unmated_child_dof = 6 > 0`!
    sub.add_part_component(
        "UnmatedFree",
        "U",
        dummy.clone(),
        [0.0, 50.0, 0.0],
        [0.0; 3],
        false,
        [0.8; 3],
    );

    let mut top = AssemblyDocument::empty("TopWithFlexUnverified");
    let flex_id = top.add_flexible_subassembly_component(
        "FlexChain",
        "FS-1",
        sub,
        [0.0; 3],
        [0.0; 3],
        false,
        [0.6; 3],
    );
    let s = top.solve_kinematics_summary();
    eprintln!(
        "[FLEX_UNVERIFIED] used_sparse_qr={} dof={} flex_status={:?}",
        s.used_sparse_qr,
        s.total_remaining_dof,
        s.dof_status.get(&flex_id)
    );
    assert!(s.used_sparse_qr);
    assert_eq!(
        s.dof_status.get(&flex_id),
        Some(&ComponentDofStatus::Unverified),
        "Flexible subassembly with any Unverified child MUST report Unverified even when another child has free DOFs"
    );
}

#[test]
fn v19_11_large_assembly_order_invariant_rank_and_scaling_64_128_256() {
    use crate::cache::cache_stats;
    use std::time::Instant;

    let dummy = PartDocument::empty("LargeScaleNode");

    // Helper: build a single coupled cluster with `target_mates` mates containing:
    //  - Head block A: [Coinc(Y,20), Rev(Y,20)] (or reversed) -> 3+5=8 eqs, rank 5
    //  - Head block B: [Dist(Y,20), Rigid([0,20,0])] (or reversed) -> 1+6=7 eqs, rank 6
    //  - Head block C: [ConcY, ParY, PerpX] in chosen permutation -> 4+2+1=7 eqs, rank 5
    //  - Exact duplicate pair: [DupDist1, DupDist2] -> 1+1=2 eqs, rank 1 (dup1=Satisfied, dup2=Redundant)
    //  - Conflicting pair (optional): [ConfD40, ConfD80] on an independent free link
    //  - Remaining sparse chain links (Rigid) to reach `target_mates` total mates.
    let build_single_cluster =
        |target_mates: usize, rev_order: bool, with_conflict: bool| -> AssemblyDocument {
            let mut asm = AssemblyDocument::empty(format!("ScaleSingle_{target_mates}"));
            let base = asm.add_part_component(
                "Base",
                "B0",
                dummy.clone(),
                [0.0; 3],
                [0.0; 3],
                true,
                [0.6; 3],
            );

            // Body 1: Coinc + Rev (5 eq rank, 1 DOF)
            let c1 = asm.add_part_component(
                "BodyCR",
                "CR",
                dummy.clone(),
                [0.0, 20.0, 0.0],
                [0.0; 3],
                false,
                [0.7; 3],
            );
            // Body 2: Dist + Rigid (6 eq rank, 0 DOF)
            let c2 = asm.add_part_component(
                "BodyDR",
                "DR",
                dummy.clone(),
                [30.0, 20.0, 0.0],
                [0.0; 3],
                false,
                [0.7; 3],
            );
            // Body 3: ConcY + ParY + PerpX (5 eq rank, 1 DOF)
            let c3 = asm.add_part_component(
                "BodyCPP",
                "CPP",
                dummy.clone(),
                [60.0, 20.0, 0.0],
                [0.0; 3],
                false,
                [0.7; 3],
            );
            // Body 4: Exact duplicate pair DupDist1 + DupDist2 (1 eq rank, 5 DOF)
            let c4 = asm.add_part_component(
                "BodyDup",
                "DUP",
                dummy.clone(),
                [90.0, 20.0, 0.0],
                [0.0; 3],
                false,
                [0.7; 3],
            );

            // Tie c1..c4 together into ONE single connected cluster rooted at `c1` via tree links:
            // Wait: c1, c2, c3, c4 all mate to `base` (fixed), which splits into separate clusters!
            // To make ONE coupled cluster, connect `c1 -> c2 -> c3 -> c4` as a chain!
            if !rev_order {
                asm.add_mate(
                    "Coinc",
                    base,
                    c1,
                    MateKind::Coincident {
                        axis: MateAxis::Y,
                        offset_mm: 20.0,
                    },
                );
                asm.add_mate(
                    "Rev",
                    base,
                    c1,
                    MateKind::Revolute {
                        axis: MateAxis::Y,
                        axial_offset_mm: 20.0,
                    },
                );
                asm.add_mate(
                    "Dist",
                    c1,
                    c2,
                    MateKind::Distance {
                        axis: MateAxis::X,
                        distance_mm: 30.0,
                    },
                );
                asm.add_mate(
                    "Rigid",
                    c1,
                    c2,
                    MateKind::Rigid {
                        offset_mm: [30.0, 0.0, 0.0],
                    },
                );
                asm.add_mate("ConcY", c2, c3, MateKind::Concentric { axis: MateAxis::Y });
                asm.add_mate("ParY", c2, c3, MateKind::Parallel { axis: MateAxis::Y });
                asm.add_geometric_mate(
                    "PerpX",
                    c2,
                    c3,
                    MateKind::Perpendicular { axis: MateAxis::X },
                    Some(MateAnchor::new([0.0; 3], [1.0, 0.0, 0.0])),
                    Some(MateAnchor::new([0.0; 3], [1.0, 0.0, 0.0])),
                );
                asm.add_mate(
                    "DupDist1",
                    c3,
                    c4,
                    MateKind::Distance {
                        axis: MateAxis::X,
                        distance_mm: 30.0,
                    },
                );
                asm.add_mate(
                    "DupDist2",
                    c3,
                    c4,
                    MateKind::Distance {
                        axis: MateAxis::X,
                        distance_mm: 30.0,
                    },
                );
            } else {
                // Reversed order inside every redundant group + placed AFTER the chain tail!
                // (We add the chain first below, then reversed redundant groups at the end)
            }

            let mut prev = c4;
            let head_count = 9 + if with_conflict { 2 } else { 0 };
            let chain_len = target_mates.saturating_sub(head_count);
            for k in 0..chain_len {
                let nxt = asm.add_part_component(
                    format!("Chain_{k}"),
                    "CH",
                    dummy.clone(),
                    [100.0 + (k as f64) * 10.0, 20.0, 0.0],
                    [0.0; 3],
                    false,
                    [0.7; 3],
                );
                asm.add_mate(
                    format!("ChainRigid_{k}"),
                    prev,
                    nxt,
                    MateKind::Rigid {
                        offset_mm: [10.0, 0.0, 0.0],
                    },
                );
                prev = nxt;
            }

            if with_conflict {
                let c_conf = asm.add_part_component(
                    "BodyConf",
                    "CF",
                    dummy.clone(),
                    [100.0 + (chain_len as f64) * 10.0 + 40.0, 20.0, 0.0],
                    [0.0; 3],
                    false,
                    [0.8; 3],
                );
                if !rev_order {
                    asm.add_mate(
                        "ConfD40",
                        prev,
                        c_conf,
                        MateKind::Distance {
                            axis: MateAxis::X,
                            distance_mm: 40.0,
                        },
                    );
                    asm.add_mate(
                        "ConfD80",
                        prev,
                        c_conf,
                        MateKind::Distance {
                            axis: MateAxis::X,
                            distance_mm: 80.0,
                        },
                    );
                } else {
                    asm.add_mate(
                        "ConfD80",
                        prev,
                        c_conf,
                        MateKind::Distance {
                            axis: MateAxis::X,
                            distance_mm: 80.0,
                        },
                    );
                    asm.add_mate(
                        "ConfD40",
                        prev,
                        c_conf,
                        MateKind::Distance {
                            axis: MateAxis::X,
                            distance_mm: 40.0,
                        },
                    );
                }
            }

            if rev_order {
                asm.add_mate(
                    "DupDist2",
                    c3,
                    c4,
                    MateKind::Distance {
                        axis: MateAxis::X,
                        distance_mm: 30.0,
                    },
                );
                asm.add_mate(
                    "DupDist1",
                    c3,
                    c4,
                    MateKind::Distance {
                        axis: MateAxis::X,
                        distance_mm: 30.0,
                    },
                );
                asm.add_geometric_mate(
                    "PerpX",
                    c2,
                    c3,
                    MateKind::Perpendicular { axis: MateAxis::X },
                    Some(MateAnchor::new([0.0; 3], [1.0, 0.0, 0.0])),
                    Some(MateAnchor::new([0.0; 3], [1.0, 0.0, 0.0])),
                );
                asm.add_mate("ParY", c2, c3, MateKind::Parallel { axis: MateAxis::Y });
                asm.add_mate("ConcY", c2, c3, MateKind::Concentric { axis: MateAxis::Y });
                asm.add_mate(
                    "Rigid",
                    c1,
                    c2,
                    MateKind::Rigid {
                        offset_mm: [30.0, 0.0, 0.0],
                    },
                );
                asm.add_mate(
                    "Dist",
                    c1,
                    c2,
                    MateKind::Distance {
                        axis: MateAxis::X,
                        distance_mm: 30.0,
                    },
                );
                asm.add_mate(
                    "Rev",
                    base,
                    c1,
                    MateKind::Revolute {
                        axis: MateAxis::Y,
                        axial_offset_mm: 20.0,
                    },
                );
                asm.add_mate(
                    "Coinc",
                    base,
                    c1,
                    MateKind::Coincident {
                        axis: MateAxis::Y,
                        offset_mm: 20.0,
                    },
                );
            }

            asm
        };

    let diag_sig = |s: &AssemblyKinematicsSummary, name: &str| -> (MateStatus, usize, usize) {
        let d = s
            .mate_diagnostics
            .iter()
            .find(|m| m.name == name)
            .unwrap_or_else(|| panic!("missing mate {name}"));
        (
            d.status,
            d.independent_rank_contribution,
            d.active_equation_count,
        )
    };

    eprintln!("\n=== PART A SCALING & PERMUTATION BENCHMARK (SINGLE CLUSTER) ===");
    for &n_mates in &[64usize, 68, 128, 256] {
        for with_conflict in [false, true] {
            let asm_fwd = build_single_cluster(n_mates, false, with_conflict);
            let asm_rev = build_single_cluster(n_mates, true, with_conflict);
            let rss0 = cache_stats().process_rss_bytes.unwrap_or(0);
            let t0 = Instant::now();
            let s_fwd = asm_fwd.solve_kinematics_summary();
            let dt_fwd = t0.elapsed().as_secs_f64() * 1000.0;
            let t1 = Instant::now();
            let s_rev = asm_rev.solve_kinematics_summary();
            let dt_rev = t1.elapsed().as_secs_f64() * 1000.0;
            let rss1 = cache_stats().process_rss_bytes.unwrap_or(0);

            let keys = ["Coinc", "Rev", "Dist", "Rigid", "ConcY", "ParY", "PerpX"];
            let fwd_sigs: Vec<_> = keys.iter().map(|k| (*k, diag_sig(&s_fwd, k))).collect();
            let rev_sigs: Vec<_> = keys.iter().map(|k| (*k, diag_sig(&s_rev, k))).collect();
            let invariant = fwd_sigs == rev_sigs;
            let dup_fwd = (
                diag_sig(&s_fwd, "DupDist1").0,
                diag_sig(&s_fwd, "DupDist2").0,
            );
            let dup_rev = (
                diag_sig(&s_rev, "DupDist2").0,
                diag_sig(&s_rev, "DupDist1").0,
            );

            eprintln!(
                "[SINGLE n={n_mates:3} conf={with_conflict:<5}] clusters={} sparse_qr={} fwd={dt_fwd:7.2}ms rev={dt_rev:7.2}ms invariant={invariant:<5} dof=({},{}) rss={:.1}MiB(+{:.1}MiB)\n  fwd={fwd_sigs:?}\n  rev={rev_sigs:?}\n  dup_first_second=({dup_fwd:?}, {dup_rev:?})",
                s_fwd.cluster_count,
                s_fwd.used_sparse_qr,
                s_fwd.total_remaining_dof,
                s_rev.total_remaining_dof,
                rss1 as f64 / (1024.0 * 1024.0),
                rss1.saturating_sub(rss0) as f64 / (1024.0 * 1024.0),
            );

            // Exact algebraic assertions for 64, 68, 128, and 256 mates in BOTH forward & reversed orders!
            assert_eq!(s_fwd.cluster_count, 1);
            assert_eq!(s_rev.cluster_count, 1);
            assert!(s_fwd.used_sparse_qr && s_rev.used_sparse_qr);
            assert!(
                invariant,
                "n={n_mates} conf={with_conflict}: left-nullspace diagnostics must be 100% permutation-invariant!\n  fwd={fwd_sigs:?}\n  rev={rev_sigs:?}"
            );
            assert_eq!(s_fwd.total_remaining_dof, s_rev.total_remaining_dof);
            for s in [&s_fwd, &s_rev] {
                assert_eq!(diag_sig(s, "Coinc"), (MateStatus::Redundant, 0, 3));
                assert_eq!(diag_sig(s, "Rev"), (MateStatus::PartiallyRedundant, 2, 5));
                assert_eq!(diag_sig(s, "Dist"), (MateStatus::Redundant, 0, 1));
                assert_eq!(diag_sig(s, "Rigid"), (MateStatus::PartiallyRedundant, 5, 6));
                assert_eq!(diag_sig(s, "ConcY"), (MateStatus::PartiallyRedundant, 2, 4));
                assert_eq!(diag_sig(s, "ParY"), (MateStatus::Redundant, 0, 2));
                assert_eq!(diag_sig(s, "PerpX"), (MateStatus::Satisfied, 1, 1));
                // All chain links MUST be Satisfied (6/6)
                for d in &s.mate_diagnostics {
                    if d.name.starts_with("ChainRigid_") {
                        assert_eq!(
                            (
                                d.status,
                                d.independent_rank_contribution,
                                d.active_equation_count
                            ),
                            (MateStatus::Satisfied, 6, 6),
                            "chain link {} must stay Satisfied(6/6)",
                            d.name
                        );
                    }
                }
                if with_conflict {
                    assert_eq!(s.solve_status, AssemblySolveStatus::Inconsistent);
                    assert_eq!(diag_sig(s, "ConfD40").0, MateStatus::Conflicting);
                    assert_eq!(diag_sig(s, "ConfD80").0, MateStatus::Conflicting);
                } else {
                    assert_eq!(s.solve_status, AssemblySolveStatus::OverConstrained);
                }
            }
            // Exact duplicate dedup contract preserved in BOTH orders: [first=Satisfied, second=Redundant]
            assert_eq!(dup_fwd, (MateStatus::Satisfied, MateStatus::Redundant));
            assert_eq!(dup_rev, (MateStatus::Satisfied, MateStatus::Redundant));
        }
    }

    // Multi-cluster scaling: 4 independent clusters x 72 mates = 288 mates total
    eprintln!("\n=== PART A SCALING BENCHMARK (MULTI-CLUSTER 4 x 72 = 288 MATES) ===");
    for rev_order in [false, true] {
        let mut asm = AssemblyDocument::empty("MultiCluster288");
        for cl in 0..4usize {
            let y_off = (cl as f64) * 500.0;
            let base = asm.add_part_component(
                format!("Base_{cl}"),
                "B",
                dummy.clone(),
                [0.0, y_off, 0.0],
                [0.0; 3],
                true,
                [0.6; 3],
            );
            let c1 = asm.add_part_component(
                format!("C1_{cl}"),
                "C1",
                dummy.clone(),
                [0.0, y_off + 20.0, 0.0],
                [0.0; 3],
                false,
                [0.7; 3],
            );
            if !rev_order {
                asm.add_mate(
                    format!("Dist_{cl}"),
                    base,
                    c1,
                    MateKind::Distance {
                        axis: MateAxis::Y,
                        distance_mm: 20.0,
                    },
                );
                asm.add_mate(
                    format!("Rigid_{cl}"),
                    base,
                    c1,
                    MateKind::Rigid {
                        offset_mm: [0.0, 20.0, 0.0],
                    },
                );
            } else {
                asm.add_mate(
                    format!("Rigid_{cl}"),
                    base,
                    c1,
                    MateKind::Rigid {
                        offset_mm: [0.0, 20.0, 0.0],
                    },
                );
                asm.add_mate(
                    format!("Dist_{cl}"),
                    base,
                    c1,
                    MateKind::Distance {
                        axis: MateAxis::Y,
                        distance_mm: 20.0,
                    },
                );
            }
            let mut prev = c1;
            for k in 0..70usize {
                let nxt = asm.add_part_component(
                    format!("M_{cl}_{k}"),
                    "M",
                    dummy.clone(),
                    [(k + 1) as f64 * 10.0, y_off + 20.0, 0.0],
                    [0.0; 3],
                    false,
                    [0.7; 3],
                );
                asm.add_mate(
                    format!("MR_{cl}_{k}"),
                    prev,
                    nxt,
                    MateKind::Rigid {
                        offset_mm: [10.0, 0.0, 0.0],
                    },
                );
                prev = nxt;
            }
        }
        let t0 = Instant::now();
        let s = asm.solve_kinematics_summary();
        let dt = t0.elapsed().as_secs_f64() * 1000.0;
        eprintln!(
            "[MULTI 4x72=288 rev={rev_order}] clusters={} workers={} dt={dt:.2}ms Dist_0={:?} Rigid_0={:?}",
            s.cluster_count,
            s.worker_threads_used,
            diag_sig(&s, "Dist_0"),
            diag_sig(&s, "Rigid_0"),
        );
        assert_eq!(s.cluster_count, 4);
        assert_eq!(s.solve_status, AssemblySolveStatus::OverConstrained);
        assert_eq!(s.total_remaining_dof, 0);
        for cl in 0..4usize {
            assert_eq!(
                diag_sig(&s, &format!("Dist_{cl}")),
                (MateStatus::Redundant, 0, 1)
            );
            assert_eq!(
                diag_sig(&s, &format!("Rigid_{cl}")),
                (MateStatus::PartiallyRedundant, 5, 6)
            );
        }
    }

    // Closed kinematic loop (96-link rigid loop + 16-link open branch = 112 mates > 64):
    // Every loop link is strictly symmetric (Redundant 0/6 because removing ANY 1 loop link preserves rank),
    // while every open branch link is essential (Satisfied 6/6) in BOTH forward and reversed mate orders!
    for rev_order in [false, true] {
        let mut asm = AssemblyDocument::empty("ClosedLoop96PlusBranch16");
        let n_loop = 96usize;
        let mut loop_ids = Vec::with_capacity(n_loop);
        for k in 0..n_loop {
            loop_ids.push(asm.add_part_component(
                format!("Loop_{k}"),
                "LP",
                dummy.clone(),
                [(k as f64) * 10.0, 0.0, 0.0],
                [0.0; 3],
                k == 0,
                [0.6; 3],
            ));
        }
        let mut branch_ids = Vec::with_capacity(16);
        for k in 0..16usize {
            branch_ids.push(asm.add_part_component(
                format!("Br_{k}"),
                "BR",
                dummy.clone(),
                [480.0, ((k + 1) as f64) * 10.0, 0.0],
                [0.0; 3],
                false,
                [0.8; 3],
            ));
        }
        let mut specs: Vec<(String, ComponentId, ComponentId, [f64; 3])> = Vec::new();
        for k in 0..n_loop {
            let a = loop_ids[k];
            let b = loop_ids[(k + 1) % n_loop];
            let off = if k + 1 < n_loop {
                [10.0, 0.0, 0.0]
            } else {
                [-((n_loop - 1) as f64) * 10.0, 0.0, 0.0]
            };
            specs.push((format!("LoopMate_{k}"), a, b, off));
        }
        let mut prev = loop_ids[48];
        for (k, &bid) in branch_ids.iter().enumerate() {
            specs.push((format!("BranchMate_{k}"), prev, bid, [0.0, 10.0, 0.0]));
            prev = bid;
        }
        if rev_order {
            specs.reverse();
        }
        for (name, a, b, off) in specs {
            asm.add_mate(name, a, b, MateKind::Rigid { offset_mm: off });
        }
        let t0 = Instant::now();
        let s = asm.solve_kinematics_summary();
        let dt = t0.elapsed().as_secs_f64() * 1000.0;
        let loop_red = s
            .mate_diagnostics
            .iter()
            .filter(|d| d.name.starts_with("LoopMate_") && d.status == MateStatus::Redundant)
            .count();
        let branch_sat = s
            .mate_diagnostics
            .iter()
            .filter(|d| d.name.starts_with("BranchMate_") && d.status == MateStatus::Satisfied)
            .count();
        eprintln!(
            "[CLOSED_LOOP_96+16 rev={rev_order}] dt={dt:.2}ms dof={} loop_redundant={loop_red}/{n_loop} branch_satisfied={branch_sat}/16",
            s.total_remaining_dof
        );
        assert_eq!(s.total_remaining_dof, 0);
        assert_eq!(s.solve_status, AssemblySolveStatus::OverConstrained);
        assert_eq!(
            loop_red, n_loop,
            "all 96 symmetric loop links must be Redundant(0/6)"
        );
        assert_eq!(
            branch_sat, 16,
            "all 16 open branch links must be Satisfied(6/6)"
        );
    }

    // Explicit Baseline (3743a17) sequential QR vs Candidate left-nullspace comparison on 68/128/256 mates
    // using the exact sparse Jacobian structure of [Dist, Rigid] + chain links:
    eprintln!(
        "\n=== DIRECT VORHER (3743a17 Sequential QR) vs NACHHER (Left-Nullspace ker(J^T)) ==="
    );
    for &n_mates in &[68usize, 128, 256] {
        let n_vars = (n_mates - 1) * 6;
        // Build exact sparse Jacobian rows for [Dist(Y), Rigid(6)] on body 0 + (n_mates - 2) chain Rigid links
        let mut mate_rows_fwd: Vec<Vec<Vec<(usize, f64)>>> = Vec::with_capacity(n_mates);
        mate_rows_fwd.push(vec![vec![(1, 1.0)]]); // Dist(Y) on body 0
        mate_rows_fwd.push((0..6).map(|d| vec![(d, 1.0)]).collect()); // Rigid on body 0
        for link in 0..(n_mates - 2) {
            let b0 = link * 6;
            let b1 = (link + 1) * 6;
            mate_rows_fwd.push(
                (0..6)
                    .map(|d| vec![(b0 + d, -1.0), (b1 + d, 1.0)])
                    .collect(),
            );
        }
        let mut mate_rows_rev = mate_rows_fwd.clone();
        mate_rows_rev.swap(0, 1); // [Rigid, Dist, chain...]

        // Baseline 3743a17 sequential QR (> 64 mates):
        let run_baseline_seq = |mates: &[Vec<Vec<(usize, f64)>>]| -> (Vec<usize>, f64) {
            let t0 = Instant::now();
            let mut qr = SparseGivensQr::new(n_vars);
            let mut gains = Vec::with_capacity(mates.len());
            for m in mates {
                let mut g = 0usize;
                for r in m {
                    if qr.insert_row(r.clone(), 1e-6) {
                        g += 1;
                    }
                }
                gains.push(g);
            }
            (gains, t0.elapsed().as_secs_f64() * 1000.0)
        };
        // Candidate exact left-nullspace ker(J^T):
        let run_candidate_left_null = |mates: &[Vec<Vec<(usize, f64)>>]| -> (Vec<usize>, f64) {
            let t0 = Instant::now();
            let m_total: usize = mates.iter().map(Vec::len).sum();
            let mut qr = SparseGivensQr::new_with_left_nullspace(n_vars, m_total);
            let mut spans = Vec::with_capacity(mates.len());
            let mut cur = 0usize;
            for m in mates {
                let st = cur;
                for r in m {
                    qr.insert_row(r.clone(), 1e-6);
                    cur += 1;
                }
                spans.push((st, m.len()));
            }
            let (k_null, u_mat) = qr.extract_left_nullspace_matrix();
            let mut sub_u = Vec::with_capacity(6 * k_null);
            let mut gains = Vec::with_capacity(mates.len());
            for &(st, p) in &spans {
                sub_u.clear();
                sub_u.extend_from_slice(&u_mat[st * k_null..(st + p) * k_null]);
                let u_rk = left_nullspace_block_rank(&mut sub_u, p, k_null, 1e-6);
                gains.push(p.saturating_sub(u_rk));
            }
            (gains, t0.elapsed().as_secs_f64() * 1000.0)
        };

        let (base_fwd, dt_bf) = run_baseline_seq(&mate_rows_fwd);
        let (base_rev, dt_br) = run_baseline_seq(&mate_rows_rev);
        let (cand_fwd, dt_cf) = run_candidate_left_null(&mate_rows_fwd);
        let (cand_rev, dt_cr) = run_candidate_left_null(&mate_rows_rev);

        // Baseline 3743a17 flips: Dist is 1/1 in fwd vs 0/1 in rev; Rigid is 5/6 in fwd vs 6/6 in rev!
        assert_eq!((base_fwd[0], base_fwd[1]), (1, 5));
        assert_eq!((base_rev[1], base_rev[0]), (0, 6));
        // Candidate is 100% invariant: Dist is ALWAYS 0/1, Rigid is ALWAYS 5/6!
        assert_eq!((cand_fwd[0], cand_fwd[1]), (0, 5));
        assert_eq!((cand_rev[1], cand_rev[0]), (0, 5));
        eprintln!(
            "[DIRECT n={n_mates:3} vars={n_vars:4}] Vorher(3743a17 seq-QR): Dist=({}/1 vs {}/1 FLIP!), Rigid=({}/6 vs {}/6 FLIP!) [{:.3}/{:.3}ms] | Nachher(ker J^T): Dist=({}/1 vs {}/1 INVARIANT!), Rigid=({}/6 vs {}/6 INVARIANT!) [{:.3}/{:.3}ms]",
            base_fwd[0], base_rev[1], base_fwd[1], base_rev[0], dt_bf, dt_br,
            cand_fwd[0], cand_rev[1], cand_fwd[1], cand_rev[0], dt_cf, dt_cr,
        );
    }
}

#[test]
fn assembly_v19_12_left_nullspace_block_rank_vs_leave_one_out_audit() {
    // Exact Baseline `ee82eff` fixed-tolerance (1e-6) two-pass MGS block rank preserved ONLY
    // inside `#[cfg(test)]` for direct Vorher vs. Nachher comparison against an independent full
    // leave-one-out rank reference (`rank(J_all) - rank(J_{without i})`) at consistent `rank_tol`.
    fn baseline_ee82eff_mgs_block_rank(sub: &mut [f64], p: usize, k: usize, tol: f64) -> usize {
        if p == 0 || k == 0 || sub.len() < p.saturating_mul(k) {
            return 0;
        }
        let tol_sq = tol * tol;
        let mut rank = 0usize;
        let limit = p.min(k);
        for step in 0..limit {
            let mut best_r = step;
            let mut best_n2 = 0.0_f64;
            for r in step..p {
                let row = &sub[r * k..(r + 1) * k];
                let n2: f64 = row.iter().map(|&v| v * v).sum();
                if n2 > best_n2 {
                    best_n2 = n2;
                    best_r = r;
                }
            }
            if !best_n2.is_finite() || best_n2 <= tol_sq {
                break;
            }
            if best_r != step {
                for c in 0..k {
                    sub.swap(step * k + c, best_r * k + c);
                }
            }
            let inv_norm = 1.0 / best_n2.sqrt();
            for c in 0..k {
                sub[step * k + c] *= inv_norm;
            }
            for r in (step + 1)..p {
                for _pass in 0..2 {
                    let mut dot = 0.0_f64;
                    for c in 0..k {
                        dot += sub[r * k + c] * sub[step * k + c];
                    }
                    if dot.abs() > 1e-18 {
                        for c in 0..k {
                            sub[r * k + c] -= dot * sub[step * k + c];
                        }
                    }
                }
            }
            rank += 1;
        }
        rank
    }

    struct AuditSummary {
        base_mismatches: usize,
        cand_mismatches: usize,
        loo_escalations: usize,
        cand_gains: Vec<usize>,
        loo_gains: Vec<usize>,
    }

    fn audit_case(
        label: &str,
        n_vars: usize,
        mate_rows: &[Vec<Vec<(usize, f64)>>],
    ) -> AuditSummary {
        let mut jac_inf_norm = 0.0_f64;
        let mut jac_sparse: Vec<SparseJacRow> = Vec::new();
        let mut row_slices: Vec<Vec<usize>> = Vec::with_capacity(mate_rows.len());
        for m in mate_rows {
            let mut idxs = Vec::with_capacity(m.len());
            for r in m {
                let l1: f64 = r.iter().map(|&(_, v)| v.abs()).sum();
                jac_inf_norm = jac_inf_norm.max(l1);
                let mut cols = r.clone();
                cols.sort_unstable_by_key(|&(c, _)| c);
                idxs.push(jac_sparse.len());
                jac_sparse.push(SparseJacRow { cols });
            }
            row_slices.push(idxs);
        }
        let jac_scale = jac_inf_norm.max(1.0);
        let rank_tol = 1e-6 * jac_scale;
        let m_total = jac_sparse.len();
        let use_sparse_qr = n_vars > 120;

        // Independent authoritative leave-one-out reference matching assembly solver's rank engine
        let ref_rank_without = |skip_mate: Option<usize>| -> usize {
            if !use_sparse_qr {
                let nr: usize = row_slices
                    .iter()
                    .enumerate()
                    .filter(|&(mi, _)| Some(mi) != skip_mate)
                    .map(|(_, rows)| rows.len())
                    .sum();
                let mut mat = vec![0.0_f64; nr * n_vars];
                let mut dst = 0usize;
                for (mi, rows) in row_slices.iter().enumerate() {
                    if Some(mi) == skip_mate {
                        continue;
                    }
                    for &r in rows {
                        for &(c, v) in &jac_sparse[r].cols {
                            mat[dst * n_vars + c] = v;
                        }
                        dst += 1;
                    }
                }
                dense_rank(mat, nr, n_vars, rank_tol)
            } else {
                let mut qr = SparseGivensQr::new(n_vars);
                for (mi, rows) in row_slices.iter().enumerate() {
                    if Some(mi) == skip_mate {
                        continue;
                    }
                    for &r in rows {
                        qr.insert_row(jac_sparse[r].cols.clone(), rank_tol);
                    }
                }
                qr.rank
            }
        };

        let rk_all_ref = ref_rank_without(None);
        let mut loo_gains = Vec::with_capacity(mate_rows.len());
        for (mi, rows) in row_slices.iter().enumerate() {
            let rk_wo = ref_rank_without(Some(mi));
            loo_gains.push(rk_all_ref.saturating_sub(rk_wo).min(rows.len()));
        }

        // Baseline ee82eff: SparseGivensQr + fixed tol=1e-6 MGS block rank (no LOO escalation)
        let mut qr_base = SparseGivensQr::new_with_left_nullspace(n_vars, m_total);
        let mut spans = Vec::with_capacity(mate_rows.len());
        let mut cursor = 0usize;
        for rows in &row_slices {
            let st = cursor;
            for &r in rows {
                qr_base.insert_row(jac_sparse[r].cols.clone(), rank_tol);
                cursor += 1;
            }
            spans.push((st, rows.len()));
        }
        let (k_null, u_mat) = qr_base.extract_left_nullspace_matrix();
        let mut base_gains = Vec::with_capacity(mate_rows.len());
        let mut sub_u = Vec::with_capacity(6 * k_null);
        for &(st, p) in &spans {
            if k_null > 0 {
                sub_u.clear();
                sub_u.extend_from_slice(&u_mat[st * k_null..(st + p) * k_null]);
                let u_rk = baseline_ee82eff_mgs_block_rank(&mut sub_u, p, k_null, 1e-6);
                base_gains.push(p.saturating_sub(u_rk));
            } else {
                base_gains.push(p);
            }
        }

        // Candidate v19.12: Householder LQ + scale-consistent LOO disambiguation
        let kept_refs: Vec<&[usize]> = row_slices.iter().map(Vec::as_slice).collect();
        let (cand_gains, loo_escalations) = classify_kept_mates_left_nullspace_with_loo(
            &jac_sparse,
            &kept_refs,
            n_vars,
            rk_all_ref,
            rank_tol,
            use_sparse_qr,
        );

        let base_mismatches = base_gains
            .iter()
            .zip(loo_gains.iter())
            .filter(|(a, b)| a != b)
            .count();
        let cand_mismatches = cand_gains
            .iter()
            .zip(loo_gains.iter())
            .filter(|(a, b)| a != b)
            .count();

        eprintln!(
            "[RANK_AUDIT {label:<38}] mates={:3} vars={:3} scale={jac_scale:8.2e} tol={rank_tol:8.2e} rk={rk_all_ref:3} k_null={k_null:2} | Base_err={base_mismatches:2} | Cand_err={cand_mismatches:2} | LOO_esc={loo_escalations:2}",
            mate_rows.len(),
            n_vars,
        );
        assert_eq!(
            cand_mismatches, 0,
            "[{label}] Candidate MUST agree 100% with independent LOO reference! cand={cand_gains:?} loo={loo_gains:?}"
        );
        AuditSummary {
            base_mismatches,
            cand_mismatches,
            loo_escalations,
            cand_gains,
            loo_gains,
        }
    }

    eprintln!("\n=== PART B: left_nullspace_block_rank Baseline (ee82eff) vs. Candidate (v19.12) vs. LOO Reference ===");

    // C1a/C1b/C1c: Mixed-scale 1e4 mm lever + near-parallel 5e-4 rad across 3 mate orderings!
    let theta = 5e-4_f64;
    let m_lever = vec![vec![(0, 1e4), (3, 1.0)]];
    let m_a = vec![vec![(6, 1.0)]];
    let m_b = vec![vec![(6, theta.cos()), (7, theta.sin())]];
    let m_c = vec![vec![(7, 1.0)]];
    let r1a = audit_case(
        "C1a_Mixed1e4_NearPar5e-4_ABC",
        12,
        &[m_lever.clone(), m_a.clone(), m_b.clone(), m_c.clone()],
    );
    let r1b = audit_case(
        "C1b_Mixed1e4_NearPar5e-4_ACB",
        12,
        &[m_lever.clone(), m_a.clone(), m_c.clone(), m_b.clone()],
    );
    let r1c = audit_case(
        "C1c_Mixed1e4_NearPar5e-4_CBA",
        12,
        &[m_lever.clone(), m_c.clone(), m_b.clone(), m_a.clone()],
    );
    assert!(r1b.base_mismatches >= 1 && r1c.base_mismatches >= 1);
    // Order-invariant: Mate C is ALWAYS essential (1/1), A & B ALWAYS redundant (0/1)!
    assert_eq!(
        (r1a.cand_gains[1], r1a.cand_gains[2], r1a.cand_gains[3]),
        (0, 0, 1)
    );
    assert_eq!(
        (r1b.cand_gains[1], r1b.cand_gains[3], r1b.cand_gains[2]),
        (0, 0, 1)
    );
    assert_eq!(
        (r1c.cand_gains[3], r1c.cand_gains[2], r1c.cand_gains[1]),
        (0, 0, 1)
    );

    // C2: Direction-2 False Satisfied on Baseline: 1e4 big row redundant with small 1.1e-2 coupling
    //     (|u_0| = 7.78e-7 < 1e-6 so Baseline says 1/1 Satisfied, while LOO says 0/1 Redundant!)
    let r2 = audit_case(
        "C2_Mixed1e4_vs_1.1e-2_FalseSat",
        6,
        &[
            vec![vec![(0, 1e4)]],
            vec![vec![(0, 1.1e-2), (1, 1.0)]],
            vec![vec![(1, 1.0)]],
        ],
    );
    assert_eq!(
        r2.base_mismatches, 1,
        "Baseline must reproduce Direction-2 False Satisfied"
    );
    assert_eq!(r2.cand_gains, vec![0, 0, 0]);

    // C3: Large cluster (> 64 mates = 80 mates, n_vars = 468 > 120 -> SparseGivensQr path!)
    let mut c3_mates: Vec<Vec<Vec<(usize, f64)>>> = vec![
        vec![vec![(0, 1e4), (1, 1.0)]],
        vec![vec![(6, 1.0)]],
        vec![vec![(7, 1.0)]],
        vec![vec![(6, theta.cos()), (7, theta.sin())]],
    ];
    for k in 2..78usize {
        let c0 = (k - 1) * 6;
        let c1 = k * 6;
        c3_mates.push(
            (0..6)
                .map(|d| vec![(c0 + d, -1.0), (c1 + d, 1.0)])
                .collect(),
        );
    }
    let r3 = audit_case("C3_Large80Mates_Mixed1e4_NearPar", 78 * 6, &c3_mates);
    assert_eq!(r3.base_mismatches, 1);
    assert_eq!(
        r3.loo_escalations, 1,
        "only the 1 ambiguous mate among 80 should trigger LOO"
    );
    assert_eq!(r3.cand_gains[2], 1);

    // C4: Multi-stage ratio-2 gear chain (19 stages, 71 mates > 64): closing lock placed before chain
    //     gives |u_lock| = 1.65e-6 > 1e-6 while rank_tol = 3e-6 causes LOO rank to drop -> Baseline fails!
    let stages = 19usize;
    let mut c4_mates: Vec<Vec<Vec<(usize, f64)>>> =
        vec![vec![vec![(0, 1.0)]], vec![vec![(stages, 1.0)]]];
    for s in 0..stages {
        c4_mates.push(vec![vec![(s, 2.0), (s + 1, 1.0)]]);
    }
    for extra in (stages + 1)..70 {
        c4_mates.push(vec![vec![(extra, 1.0)]]);
    }
    let r4 = audit_case("C4_GearChainRatio2x19_71Mates", 70, &c4_mates);
    assert!(
        r4.base_mismatches >= 1,
        "Baseline must fail on 19-stage ratio-2 gear chain"
    );
    assert_eq!(r4.cand_mismatches, 0);

    // C5: Multi-row mate block (p = 3 partial redundancy at mixed scale 1e4 + near-parallel 5e-4 rad)
    //     Mate 2 has 3 rows (cols 7, 8, 9): col 8 is redundant with Mate 4, col 9 is unique, and
    //     col 7 is essential because Mate 1 (col 6) & Mate 3 (5e-4 rad tilt) collapse at tol=1e-2!
    //     LOO(Mate 2) = 2/3, whereas Baseline sees |u_col7| = 3.536e-4 > 1e-6 and misclassifies as 1/3!
    let r5 = audit_case(
        "C5_MultiRow3_PartialRedund_NearPar",
        12,
        &[
            vec![vec![(0, 1e4)]],
            vec![vec![(6, 1.0)]],
            vec![vec![(7, 1.0)], vec![(8, 1.0)], vec![(9, 1.0)]], // 3-row mate (e.g. Coincident)
            vec![vec![(6, theta.cos()), (7, theta.sin())]],       // near-parallel to Mate 1
            vec![vec![(8, 1.0)]],                                 // duplicate of Mate 2's row 1
        ],
    );
    assert!(
        r5.base_mismatches >= 1,
        "Baseline must misclassify multi-row partial redundancy"
    );
    assert_eq!(r5.cand_gains[2], 2);
    assert_eq!(r5.loo_gains[2], 2);

    // C6: Brutal near-rank_tol counterexample (|u_2| = 0.5008 > 0.5 while LOO = 1!)
    let r6 = audit_case(
        "C6_NearRankTol_Pivot0.50_vs_LOO1",
        6,
        &[
            vec![vec![(0, 1e4)]],
            vec![vec![(1, 2e-2)]],
            vec![vec![(2, 1.1e-2)]],
            vec![vec![(1, 2e-2), (2, 0.9e-2)]],
        ],
    );
    assert_eq!(r6.base_mismatches, 1);
    assert_eq!(r6.cand_gains[2], 1);

    // C7: L_inf vs L_2 boundary mismatch ([1, 0.9e-2, 0.9e-2, 0.9e-2] -> dense_rank sees L_inf = 0.9e-2 <= 1e-2
    //     while Givens QR sees L2 residual = sqrt(3/2)*0.9e-2 = 1.102e-2 > 1e-2, giving k_null = 0!)
    let r7 = audit_case(
        "C7_Linf_vs_L2_Boundary_kNull0",
        6,
        &[
            vec![vec![(0, 1e4)]], // jac_scale = 1e4, rank_tol = 1e-2
            vec![vec![(1, 1.0)]],
            vec![vec![(1, 1.0), (2, 0.9e-2), (3, 0.9e-2), (4, 0.9e-2)]],
        ],
    );
    assert!(
        r7.base_mismatches >= 1,
        "Baseline k_null==0 path must miss L_inf redundancy"
    );
    assert_eq!(r7.cand_mismatches, 0);

    // C8: Clean 96-link closed loop + 16 open branches (112 mates > 64, n_vars > 120):
    //     MUST have 0 mismatches AND 0 LOO escalations (zero performance overhead on clean clusters!).
    let n_loop = 96usize;
    let n_branch = 16usize;
    let n_bodies = n_loop + n_branch;
    let mut c8_mates: Vec<Vec<Vec<(usize, f64)>>> = Vec::with_capacity(n_loop + n_branch);
    // Body 0 fixed -> loop links 0..95 connect fixed..b0..b94..fixed (96 links on 95 free bodies)
    c8_mates.push((0..6).map(|d| vec![(d, 1.0)]).collect());
    for i in 0..(n_loop - 2) {
        let b0 = i * 6;
        let b1 = (i + 1) * 6;
        c8_mates.push(
            (0..6)
                .map(|d| vec![(b0 + d, -1.0), (b1 + d, 1.0)])
                .collect(),
        );
    }
    c8_mates.push((0..6).map(|d| vec![((n_loop - 2) * 6 + d, 1.0)]).collect());
    for b in 0..n_branch {
        let parent = (b % (n_loop - 1)) * 6;
        let child = (n_loop - 1 + b) * 6;
        c8_mates.push(
            (0..6)
                .map(|d| vec![(parent + d, -1.0), (child + d, 1.0)])
                .collect(),
        );
    }
    let r8 = audit_case(
        "C8_CleanClosedLoop96+16Branches",
        (n_bodies - 1) * 6,
        &c8_mates,
    );
    assert_eq!(
        r8.loo_escalations, 0,
        "clean well-conditioned loop+branches must incur 0 LOO escalations!"
    );
    assert_eq!(
        r8.cand_gains[..n_loop].iter().filter(|&&g| g == 0).count(),
        n_loop
    );
    assert_eq!(
        r8.cand_gains[n_loop..].iter().filter(|&&g| g == 6).count(),
        n_branch
    );

    // C9: Full real AssemblyDocument::solve_and_build with 500 m lever + Coincident (3 rows) +
    //     near-parallel Distance (2e-4 rad, NOT caught by dup_buckets!) + orthogonal Distance across reversed orderings!
    let make_real_doc = |swap_order: bool| -> AssemblyDocument {
        let mut asm = AssemblyDocument::empty("AuditRealNearPar");
        let part = make_test_box_part("Box", 10.0, 10.0, 10.0);
        let c0 = asm.add_part_component(
            "Base",
            "B0",
            part.clone(),
            [0.0; 3],
            [0.0; 3],
            true,
            [0.5; 3],
        );
        let c1 = asm.add_part_component(
            "Lever",
            "L1",
            part.clone(),
            [0.0; 3],
            [0.0; 3],
            false,
            [0.6; 3],
        );
        let c2 = asm.add_part_component("Target", "T2", part, [0.0; 3], [0.0; 3], false, [0.7; 3]);
        // Distant anchor at X = 500_000 mm raises jac_scale to ~500 -> rank_tol ~ 5e-4
        asm.add_geometric_mate(
            "BigLever",
            c0,
            c1,
            MateKind::Coincident {
                axis: MateAxis::Y,
                offset_mm: 0.0,
            },
            Some(MateAnchor::new([500_000.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
            Some(MateAnchor::new([500_000.0, 0.0, 0.0], [0.0, 1.0, 0.0])),
        );
        // Light bridge so c1 and c2 belong to the same kinematic cluster
        asm.add_geometric_mate(
            "BridgeZ",
            c1,
            c2,
            MateKind::Distance {
                axis: MateAxis::Z,
                distance_mm: 0.0,
            },
            Some(MateAnchor::new([0.0; 3], [0.0, 0.0, 1.0])),
            Some(MateAnchor::new([0.0; 3], [0.0, 0.0, 1.0])),
        );
        // Coincident (3 rows: Y translation + Rx/Rz) + DistNearY (1 row, 2e-4 rad tilt) + DistX (1 row)
        // Different row counts (3 vs 1) mean dup_buckets does NOT remove DistNearY, exercising left-nullspace + LOO!
        let th = 2e-4_f64;
        let add_coinc = |doc: &mut AssemblyDocument| {
            doc.add_geometric_mate(
                "CoincY",
                c0,
                c2,
                MateKind::Coincident {
                    axis: MateAxis::Y,
                    offset_mm: 0.0,
                },
                Some(MateAnchor::new([0.0; 3], [0.0, 1.0, 0.0])),
                Some(MateAnchor::new([0.0; 3], [0.0, 1.0, 0.0])),
            );
        };
        let add_near = |doc: &mut AssemblyDocument| {
            doc.add_geometric_mate(
                "DistNearY",
                c0,
                c2,
                MateKind::Distance {
                    axis: MateAxis::Y,
                    distance_mm: 0.0,
                },
                Some(MateAnchor::new([0.0; 3], [th.sin(), th.cos(), 0.0])),
                Some(MateAnchor::new([0.0; 3], [th.sin(), th.cos(), 0.0])),
            );
        };
        let add_x = |doc: &mut AssemblyDocument| {
            doc.add_geometric_mate(
                "DistX",
                c0,
                c2,
                MateKind::Distance {
                    axis: MateAxis::X,
                    distance_mm: 0.0,
                },
                Some(MateAnchor::new([0.0; 3], [1.0, 0.0, 0.0])),
                Some(MateAnchor::new([0.0; 3], [1.0, 0.0, 0.0])),
            );
        };
        if swap_order {
            add_coinc(&mut asm);
            add_x(&mut asm);
            add_near(&mut asm);
        } else {
            add_coinc(&mut asm);
            add_near(&mut asm);
            add_x(&mut asm);
        }
        asm
    };
    let s_fwd = make_real_doc(false).solve_and_build(0.5);
    let s_rev = make_real_doc(true).solve_and_build(0.5);
    let status_by_name = |out: &AssemblyBuildOutput, name: &str| -> MateStatus {
        out.mate_diagnostics
            .iter()
            .find(|d| d.name == name)
            .map(|d| d.status)
            .expect("mate diagnostic present")
    };
    eprintln!(
        "[C9_RealAssembly_500mLever_NearPar2e-4rad] fwd: CoincY={:?}, DistNearY={:?}, DistX={:?} | rev: CoincY={:?}, DistNearY={:?}, DistX={:?}",
        status_by_name(&s_fwd, "CoincY"),
        status_by_name(&s_fwd, "DistNearY"),
        status_by_name(&s_fwd, "DistX"),
        status_by_name(&s_rev, "CoincY"),
        status_by_name(&s_rev, "DistNearY"),
        status_by_name(&s_rev, "DistX"),
    );
    // DistX MUST stay Satisfied in BOTH orderings (Baseline ee82eff flipped DistX to Redundant in `rev`!)
    assert_eq!(status_by_name(&s_fwd, "DistX"), MateStatus::Satisfied);
    assert_eq!(status_by_name(&s_rev, "DistX"), MateStatus::Satisfied);
    assert_eq!(
        status_by_name(&s_fwd, "CoincY"),
        status_by_name(&s_rev, "CoincY")
    );
    assert_eq!(
        status_by_name(&s_fwd, "DistNearY"),
        status_by_name(&s_rev, "DistNearY")
    );

    // C10: Micro-to-macro 1e-3 mm to 1e4 mm scale span with near-coplanar 1e-3 rad tilt!
    //      Verifies consistent classification across 7 orders of magnitude of physical length scale.
    let th_1mrad = 1e-3_f64;
    let r10 = audit_case(
        "C10_Micro1e-3_to_Macro1e4_1mrad",
        12,
        &[
            vec![vec![(0, 1e4), (3, 1e-3)]], // 1e4 mm macro lever + 1e-3 mm micro coupling
            vec![vec![(6, 1.0)]],
            vec![vec![(7, 1.0)]],
            vec![vec![(6, th_1mrad.cos()), (7, th_1mrad.sin())]], // 1e-3 rad < rank_tol (1e-2)
        ],
    );
    assert_eq!(r10.base_mismatches, 1);
    assert_eq!(r10.cand_mismatches, 0);
    assert_eq!(r10.cand_gains[2], 1);
}

#[test]
fn streaming_sha256_matches_nist_fips_180_4_and_content_bound_step_key_invalidates_same_size_mtime()
{
    // NIST FIPS 180-4 empty, short, and multi-block vectors
    let h_empty = StreamingSha256::new().finalize_hex();
    assert_eq!(
        h_empty,
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855"
    );
    let mut h_abc = StreamingSha256::new();
    h_abc.update(b"a");
    h_abc.update(b"bc");
    assert_eq!(
        h_abc.finalize_hex(),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
    let multi = vec![b'z'; 131_077];
    let mut h_multi = StreamingSha256::new();
    for chunk in multi.chunks(997) {
        h_multi.update(chunk);
    }
    assert_eq!(h_multi.finalize_hex(), crate::drawing::sha256_hex(&multi));

    // Content-bound step_file_cache_key MUST change on same-size + same-mtime replacement!
    let p = std::env::temp_dir().join(format!(
        "hainbuch_streaming_sha_key_{}.step",
        std::process::id()
    ));
    let buf_a = vec![b'A'; 4096];
    let buf_b = vec![b'B'; 4096];
    std::fs::write(&p, &buf_a).unwrap();
    let orig_mtime = std::fs::metadata(&p).unwrap().modified().unwrap();
    let k1 = step_file_cache_key(&p).expect("key 1");
    let k1_again = step_file_cache_key(&p).expect("key 1 unchanged");
    assert_eq!(k1, k1_again);

    std::fs::write(&p, &buf_b).unwrap();
    std::fs::OpenOptions::new()
        .write(true)
        .open(&p)
        .unwrap()
        .set_modified(orig_mtime)
        .unwrap();
    let k2 = step_file_cache_key(&p).expect("key 2");
    let _ = std::fs::remove_file(&p);
    assert_ne!(
        k1, k2,
        "content-bound step_file_cache_key must invalidate when bytes change with identical len & mtime"
    );
}
