//! Industrial Mechanical CAD Reference Laboratory (V17.9.0):
//! 10 end-to-end mechanical engineering reference components & workflows validating real-world
//! CAD maturity across parametric shafts, bearing housings, imported STEP direct modelling,
//! NURBS/G1-G2 surfacing, DIN 6935 sheet metal, 5-variant CSV design tables, DIN 2605 piping
//! & helical springs, multi-link kinematic motion studies, DIN/EN structural weldments, and
//! closed-loop workholding with certified STEP AP242 PMI & 4-grid interior stress-probe FEM.

use hainbuch_core::assembly::{run_motion_study, AssemblyDocument, MateAxis, MateKind, MotionKind};
use hainbuch_core::design_table::{export_configurations_csv, import_configurations_csv};
use hainbuch_core::drawing::{
    export_step_ap242_with_pmi_verified, generate_drawing, DatumTag, DrawingDocument, GdtCallout,
    GdtSymbol, StepPmiBindingSource,
};
use hainbuch_core::fem::{
    run_adaptive_mesh_convergence, AdaptiveConvergenceConfig, BoundarySide, ConvergenceVerdict,
    FemConfig, FemMesherKind, FemVerificationLevel,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::metrology::{
    compute_balancing_report, BalancingAxis, Iso1940Grade, MetrologyStatus,
};
use hainbuch_core::routing::{
    compute_pipe_centerline_and_schedule, PipeRouteSpec, PipeScheduleKind,
};
use hainbuch_core::sheet_metal::{
    build_bent_3d_solid, compute_flat_pattern, export_flat_pattern_dxf, BendDirection,
    EdgeFlangeSpec, FlangeEdge, SheetHemSpec, SheetHoleSpec, SheetJogSpec, SheetMetalParams,
    SheetMetalPart,
};
use hainbuch_core::weldments::{
    compute_weldment_cut_list, WeldmentFrameSpec, WeldmentMember, WeldmentProfileKind,
};
use hainbuch_core::{
    BasePlane, FaceSignature, FeatureKind, MaterialKind, PartDocument, PlaneRef, Sketch3D,
};
use hainbuch_kernel::{BrepSolid, PlaneFrame};
use hainbuch_sketch::Sketch2D;

#[test]
fn ind01_stepped_cnc_spindle_shaft_balancing_and_certified_step_pmi() {
    let mut doc = PartDocument::empty("Ind01_SteppedSpindleShaft");
    doc.material = MaterialKind::AlloySteel42CrMo4;

    // Stepped shaft: Base Ø60×40 + Mid Ø45×50 + Nose Ø30×35 + Axial Ø14 through-bore + R2.0->R1.0 variable fillet
    let mut sk1 = Sketch2D::new();
    sk1.add_circle(0.0, 0.0, 30.0, false);
    let s1 = doc.push_feature(
        "Sk_Base60",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk1,
        },
    );
    doc.push_feature(
        "Base60",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 40.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk2 = Sketch2D::new();
    sk2.add_circle(0.0, 0.0, 22.5, false);
    let s2 = doc.push_feature(
        "Sk_Mid45",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 40.0),
            plane_feature_id: None,
            sketch: sk2,
        },
    );
    doc.push_feature(
        "Mid45",
        FeatureKind::ExtrudeBoss {
            sketch_id: s2,
            depth_mm: 50.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk3 = Sketch2D::new();
    sk3.add_circle(0.0, 0.0, 15.0, false);
    let s3 = doc.push_feature(
        "Sk_Nose30",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 90.0),
            plane_feature_id: None,
            sketch: sk3,
        },
    );
    doc.push_feature(
        "Nose30",
        FeatureKind::ExtrudeBoss {
            sketch_id: s3,
            depth_mm: 35.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk_bore = Sketch2D::new();
    sk_bore.add_circle(0.0, 0.0, 7.0, false);
    let sb = doc.push_feature(
        "Sk_ThroughBore14",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_bore,
        },
    );
    doc.push_feature(
        "ThroughBore14",
        FeatureKind::ExtrudeCut {
            sketch_id: sb,
            depth_mm: 140.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );

    let out = doc.rebuild(0.2);
    assert!(!out.has_errors(), "{:?}", out.diagnostics);
    let solid = out.solid.as_ref().expect("shaft solid");
    assert!(solid.validate_geometry_report().is_valid);
    let tnp_issues = out
        .tnp_registry
        .completeness_issues(out.mesh.faces.len(), Some(&out.mesh));
    assert!(
        tnp_issues.is_empty(),
        "Spindle shaft TNP completeness violations: {tnp_issues:?}"
    );

    // Exact analytical volume check: pi*(30^2*40 + 22.5^2*50 + 15^2*35 - 7^2*125)
    let expected_vol = std::f64::consts::PI
        * (30.0_f64.powi(2) * 40.0 + 22.5_f64.powi(2) * 50.0 + 15.0_f64.powi(2) * 35.0
            - 7.0_f64.powi(2) * 125.0);
    assert!(
        ((out.mass_props.volume_mm3 - expected_vol) / expected_vol).abs() < 1e-4,
        "Spindle shaft volume mismatch: got {:.1}, expected {:.1}",
        out.mass_props.volume_mm3,
        expected_vol
    );

    // ISO 1940-1 balancing at 12,000 RPM on coaxial stepped shaft -> PASS G 2.5
    let inertia = solid.inertia_tensor();
    let bal = compute_balancing_report(
        &out.mass_props,
        &inertia,
        doc.material.density_g_cm3(),
        BalancingAxis::Y,
        [0.0, 0.0, 0.0],
        12_000.0,
        Iso1940Grade::G2_5,
        Some(22.5),
    );
    assert_eq!(bal.status, MetrologyStatus::Pass);
    assert!(bal.passed && bal.eccentricity_um < 2.0);

    // Certified strict-TNP STEP AP242 PMI export on Datum A (base plane) + Cylindricity (nose OD)
    let base_plane = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.centroid[1].abs() < 1.0)
        .expect("base plane");
    let nose_od = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal && (f.radius_mm - 15.0).abs() < 0.2)
        .expect("nose OD cylinder");
    doc.pmi_datums.push(DatumTag {
        letter: "A".into(),
        x_mm: 50.0,
        y_mm: 50.0,
        target_face_id: Some(base_plane.id),
        ..Default::default()
    });
    doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Cylindricity,
        tolerance_mm: 0.008,
        datum: "A".into(),
        note: "Spindelnase Ø30".into(),
        target_face_id: Some(nose_od.id),
        ..Default::default()
    });
    doc.sync_pmi_bindings(&out.mesh, &out.tnp_registry);
    assert!(doc.pmi_datums[0].tnp_face_key.is_some());
    assert!(doc.pmi_gdt[0].target_face_signature.is_some());

    let drw_cfg = DrawingDocument::for_part(&doc);
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &drw_cfg,
    );
    let step_path = std::env::temp_dir().join(format!(
        "hainbuch_ind01_spindle_{}.step",
        std::process::id()
    ));
    let pmi_rep =
        export_step_ap242_with_pmi_verified(solid, &drw, &step_path, Some(&out.tnp_registry), true)
            .expect("certified strict STEP AP242 PMI export");
    assert_eq!(pmi_rep.bound_datum_count, 1);
    assert_eq!(pmi_rep.bound_gdt_count, 1);
    assert_eq!(pmi_rep.unbound_count, 0);
    assert!(pmi_rep
        .bindings
        .iter()
        .all(|b| b.binding_source == StepPmiBindingSource::ExplicitTnp));
    let reimp = BrepSolid::import_step(&step_path).expect("reimport spindle STEP");
    assert!(
        ((reimp.mass_properties().volume_mm3 - expected_vol) / expected_vol).abs() < 1e-3,
        "STEP round-trip volume drift > 0.1%"
    );
    let _ = std::fs::remove_file(&step_path);
    let _ = std::fs::remove_file(step_path.with_extension("pmi.json"));
}

#[test]
fn ind02_flanged_bearing_housing_parametric_resize_and_bijective_tnp() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let sizes = [
        (100.0, 16.0, 24.0),
        (120.0, 20.0, 30.0),
        (140.0, 22.0, 34.0),
    ];
    let mut prev_vol = 0.0_f64;

    for (d, fh, nh) in sizes {
        doc.set_parameter("Flansch_D", format!("{d}"), "mm", "OD");
        doc.set_parameter("Flansch_H", format!("{fh}"), "mm", "Flange H");
        doc.set_parameter("Nabe_H", format!("{nh}"), "mm", "Hub H");
        let out = doc.rebuild(0.25);
        assert!(
            !out.has_errors(),
            "resize ({d},{fh},{nh}) failed: {:?}",
            out.diagnostics
        );
        let solid = out.solid.as_ref().expect("housing solid");
        let audit = solid.validate_geometry_report();
        assert!(audit.is_valid && audit.open_shell_count == 0);
        let issues = out
            .tnp_registry
            .completeness_issues(out.mesh.faces.len(), Some(&out.mesh));
        assert!(
            issues.is_empty(),
            "Bearing housing resize ({d},{fh},{nh}) TNP issues: {issues:?}"
        );
        assert!(
            out.mass_props.volume_mm3 > prev_vol,
            "Volume must grow monotonically across size steps"
        );
        prev_vol = out.mass_props.volume_mm3;
    }
}

#[test]
fn ind03_imported_step_direct_modelling_split_move_delete_and_heal() {
    // Build a hydraulic valve manifold with a machined pocket, export to STEP, re-import as an
    // external STEP body, and perform direct modelling (SplitFace, MoveFace, DeleteFace, DeepHeal).
    let base = BrepSolid::make_box([80.0, 40.0, 60.0], [-40.0, 0.0, -30.0]).unwrap();
    let bore = BrepSolid::make_cylinder(10.0, 50.0, [0.0, -5.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
    let manifold = base.cut(&bore).unwrap();
    let step_path = std::env::temp_dir().join(format!(
        "hainbuch_ind03_valve_import_{}.step",
        std::process::id()
    ));
    manifold.export_step(&step_path).expect("export STEP");

    let mut doc = PartDocument::empty("Ind03_DirectEditImportedValve");
    doc.push_feature(
        "Import_ValveSTEP",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let out0 = doc.rebuild(0.25);
    assert!(!out0.has_errors(), "{:?}", out0.diagnostics);
    let vol0 = out0.mass_props.volume_mm3;
    let top_face = out0
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.95)
        .expect("top planar face");

    // 1. MoveFace: raise top face by +8 mm -> increases volume by (80*60 - pi*10^2)*8
    let move_id = doc.push_feature(
        "Direct_MoveTopPlus8",
        FeatureKind::MoveFace {
            face_id: top_face.id,
            face_signature: Some(FaceSignature::from(top_face)),
            offset_mm: 8.0,
        },
    );
    doc.auto_bind_tnp_for_feature(move_id, &out0.tnp_registry);
    let out1 = doc.rebuild(0.25);
    assert!(!out1.has_errors(), "{:?}", out1.diagnostics);
    let expected_dv = (80.0 * 60.0 - std::f64::consts::PI * 100.0) * 8.0;
    assert!(
        ((out1.mass_props.volume_mm3 - vol0) - expected_dv).abs() < 25.0,
        "MoveFace delta volume mismatch: got {:.1}, expected {:.1}",
        out1.mass_props.volume_mm3 - vol0,
        expected_dv
    );

    let bore_face = out1
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal)
        .expect("internal bore face after MoveFace");
    // 2. DeleteFace (defeaturing the central bore) restores full solid block 80x48x60 = 230,400 mm³
    let del_id = doc.push_feature(
        "Direct_DefeatureBore",
        FeatureKind::DeleteFace {
            face_ids: vec![bore_face.id],
            face_signatures: vec![FaceSignature::from(bore_face)],
        },
    );
    doc.auto_bind_tnp_for_feature(del_id, &out1.tnp_registry);

    // 3. SplitFace on +X side face + DeepHeal
    let out2 = doc.rebuild(0.25);
    assert!(!out2.has_errors(), "{:?}", out2.diagnostics);
    assert!(
        (out2.mass_props.volume_mm3 - 80.0 * 48.0 * 60.0).abs() < 20.0,
        "Defeatured imported STEP block should be ~230,400 mm³, got {:.1}",
        out2.mass_props.volume_mm3
    );
    let right_face = out2
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[0] > 0.95)
        .expect("right face");
    let split_id = doc.push_feature(
        "Direct_SplitRightFace",
        FeatureKind::SplitFace {
            face_id: right_face.id,
            face_signature: Some(FaceSignature::from(right_face)),
            plane: PlaneRef::new(BasePlane::Top, 24.0),
            plane_feature_id: None,
        },
    );
    doc.auto_bind_tnp_for_feature(split_id, &out2.tnp_registry);
    let out_split = doc.rebuild(0.25);
    assert!(!out_split.has_errors(), "{:?}", out_split.diagnostics);
    assert!(
        out_split.mesh.faces.len() >= 7,
        "SplitFace must split right face into >= 7 total faces"
    );

    // 4. DeepHeal cleanly unifies coplanar split faces back into a minimal watertight 6-face solid
    doc.push_feature("Direct_DeepHeal", FeatureKind::DeepHeal);
    let out3 = doc.rebuild(0.25);
    assert!(!out3.has_errors(), "{:?}", out3.diagnostics);
    let solid3 = out3.solid.as_ref().expect("healed solid");
    assert!(solid3.validate_geometry_report().is_valid);
    assert_eq!(out3.mesh.faces.len(), 6);
    let _ = std::fs::remove_file(&step_path);
}

#[test]
fn ind04_nurbs_guide_loft_boundary_patch_g2_and_continuity_audit() {
    // 1. Guide-curve aerodynamic transition loft (4-corner base -> smaller twisted top along curved guide)
    let mut loft_doc = PartDocument::empty("Ind04_GuideLoftFairing");
    loft_doc.add_guide_loft(
        "AeroGuideLoft",
        vec![
            [-30.0, 0.0, -20.0],
            [30.0, 0.0, -20.0],
            [30.0, 0.0, 20.0],
            [-30.0, 0.0, 20.0],
        ],
        vec![
            [-16.0, 60.0, -12.0],
            [16.0, 60.0, -12.0],
            [16.0, 60.0, 12.0],
            [-16.0, 60.0, 12.0],
        ],
        vec![[0.0, 0.0, 0.0], [10.0, 30.0, 4.0], [0.0, 60.0, 0.0]],
        5,
        10.0,
    );
    let loft_out = loft_doc.rebuild(0.3);
    assert!(!loft_out.has_errors(), "{:?}", loft_out.diagnostics);
    let loft_solid = loft_out.solid.as_ref().expect("guide loft solid");
    assert!(loft_solid.validate_geometry_report().is_valid);
    assert!(loft_out.mass_props.volume_mm3 > 20_000.0);

    // 2. Doubly-curved BoundaryPatchG2 shell (thickened 3 mm NURBS dome)
    let mut patch_doc = PartDocument::empty("Ind04_BoundaryPatchG2");
    patch_doc.add_boundary_patch_g2(
        "NurbsDomePatch",
        vec![
            [-25.0, 0.0, -25.0],
            [25.0, 0.0, -25.0],
            [25.0, 0.0, 25.0],
            [-25.0, 0.0, 25.0],
        ],
        vec![[0.0, 8.0, 0.0]],
        3.0,
    );
    let patch_out = patch_doc.rebuild(0.3);
    assert!(!patch_out.has_errors(), "{:?}", patch_out.diagnostics);
    let patch_solid = patch_out.solid.as_ref().expect("patch solid");
    assert!(patch_solid.validate_geometry_report().is_valid);
    assert!(patch_out.mass_props.volume_mm3 > 3_000.0);

    // 3. Variable-radius fillet R4.0 -> R1.5 on a cast bracket + analytical OCCT G1 continuity audit
    let bracket = BrepSolid::make_box([60.0, 30.0, 40.0], [0.0; 3]).unwrap();
    let bm = bracket.tessellate(0.4, 0.3);
    let long_edge = bm
        .edges
        .iter()
        .max_by(|a, b| a.length_mm.total_cmp(&b.length_mm))
        .expect("long edge");
    let vfil = bracket
        .variable_fillet(&[long_edge.id], 4.0, 1.5)
        .expect("variable fillet R4->R1.5");
    assert!(vfil.validate_geometry_report().is_valid);
    let cont = vfil.audit_surface_continuity();
    assert!(
        cont.g1_edge_count >= 2,
        "Variable fillet must create >= 2 G1 tangent edges: {cont:?}"
    );
    assert!(cont.max_g1_angle_deg < 0.5 && cont.max_edge_tol_mm < 1e-2);
}

#[test]
fn ind05_din6935_sheet_metal_enclosure_hems_jogs_and_laser_dxf() {
    let sm = SheetMetalPart {
        name: "Ind05_ControlEnclosure".into(),
        params: SheetMetalParams {
            thickness_mm: 2.0,
            bend_radius_mm: 2.5,
            k_factor: 0.44,
            relief_width_mm: 2.0,
            relief_depth_mm: 2.5,
        },
        base_width_mm: 160.0,
        base_depth_mm: 100.0,
        flanges: vec![
            EdgeFlangeSpec {
                edge: FlangeEdge::PosZ,
                length_mm: 35.0,
                angle_deg: 90.0,
                direction: BendDirection::Up,
                bend_radius_mm: None,
                relief_width_mm: Some(2.0),
                relief_depth_mm: None,
            },
            EdgeFlangeSpec {
                edge: FlangeEdge::NegZ,
                length_mm: 35.0,
                angle_deg: 90.0,
                direction: BendDirection::Up,
                bend_radius_mm: None,
                relief_width_mm: Some(2.0),
                relief_depth_mm: None,
            },
        ],
        hems: vec![SheetHemSpec {
            edge: FlangeEdge::NegX,
            leg_length_mm: 14.0,
            gap_mm: 0.5,
            direction: BendDirection::Up,
        }],
        jogs: vec![SheetJogSpec {
            edge: FlangeEdge::PosX,
            offset_mm: 12.0,
            run_mm: 24.0,
            angle_deg: 45.0,
            direction: BendDirection::Up,
        }],
        holes: vec![
            SheetHoleSpec {
                x_mm: 0.0,
                z_mm: 0.0,
                diameter_mm: 12.0,
            },
            SheetHoleSpec {
                x_mm: -40.0,
                z_mm: 20.0,
                diameter_mm: 6.5,
            },
            SheetHoleSpec {
                x_mm: 40.0,
                z_mm: -20.0,
                diameter_mm: 6.5,
            },
        ],
    };
    let solid = build_bent_3d_solid(&sm).expect("3D sheet metal enclosure");
    let audit = solid.validate_geometry_report();
    assert!(audit.is_valid && audit.open_shell_count == 0);
    let flat = compute_flat_pattern(&sm).expect("unfold sheet metal flat pattern");
    assert!(flat.flat_width_mm > sm.base_width_mm && flat.flat_height_mm > sm.base_depth_mm);
    assert_eq!(flat.holes.len(), 3);
    assert!(flat.bend_lines.len() >= 4);
    let dxf = export_flat_pattern_dxf(&flat);
    assert!(dxf.contains("CUT_OUTER") && dxf.contains("BEND_UP") && dxf.contains("CUT_HOLES"));
}

#[test]
fn ind06_five_variant_parametric_part_family_csv_design_table() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let csv = "\
Configuration,Flansch_D,Flansch_H,Nabe_H,$MATERIAL
DN080_Alu,80,14,20,Aluminum6061
DN100_Stahl,100,16,24,42CrMo4
DN110_Stahl,110,18,28,42CrMo4
DN130_Ti,130,20,32,TitaniumTi6Al4V
DN160_Stahl,160,24,38,42CrMo4
";
    let imp = import_configurations_csv(&mut doc, csv).expect("import 5-variant family CSV");
    assert_eq!(imp.configs_imported, 5);
    let exported = export_configurations_csv(&doc);
    assert!(exported.contains("DN080_Alu") && exported.contains("DN160_Stahl"));

    let mut prev_vol = 0.0_f64;
    for name in [
        "DN080_Alu",
        "DN100_Stahl",
        "DN110_Stahl",
        "DN130_Ti",
        "DN160_Stahl",
    ] {
        assert!(doc.activate_configuration(name), "activate {name}");
        let out = doc.rebuild(0.3);
        assert!(!out.has_errors(), "{name}: {:?}", out.diagnostics);
        let solid = out.solid.as_ref().expect("variant solid");
        assert!(solid.validate_geometry_report().is_valid);
        let issues = out
            .tnp_registry
            .completeness_issues(out.mesh.faces.len(), Some(&out.mesh));
        assert!(issues.is_empty(), "{name} TNP issues: {issues:?}");
        assert!(
            out.mass_props.volume_mm3 > prev_vol,
            "{name} volume must strictly increase: {} vs {}",
            out.mass_props.volume_mm3,
            prev_vol
        );
        prev_vol = out.mass_props.volume_mm3;
    }
}

#[test]
fn ind07_din2605_bent_coolant_manifold_and_helical_spring_sweep() {
    // 1. DIN 2605 DN25 hollow bent coolant manifold + CNC YBC bend schedule
    let route = PipeRouteSpec {
        schedule: PipeScheduleKind::Dn25,
        waypoints_mm: vec![
            [0.0, 0.0, 0.0],
            [140.0, 0.0, 0.0],
            [140.0, 110.0, 0.0],
            [140.0, 110.0, 130.0],
        ],
        custom_bend_radius_mm: None,
    };
    let (_spine, schedule) =
        compute_pipe_centerline_and_schedule(&route, 7850.0).expect("pipe bend schedule");
    assert_eq!(schedule.bends.len(), 2, "2 90-degree bends expected");
    assert!((schedule.bends[0].bend_c_deg - 90.0).abs() < 0.5);
    assert!((schedule.bends[1].bend_c_deg - 90.0).abs() < 0.5);

    let mut pipe_doc = PartDocument::empty("Ind07_CoolantManifold");
    pipe_doc.add_pipe_routing("DN25_KSS_Leitung", route);
    let pipe_out = pipe_doc.rebuild(0.35);
    assert!(!pipe_out.has_errors(), "{:?}", pipe_out.diagnostics);
    assert!(
        pipe_out
            .solid
            .as_ref()
            .unwrap()
            .validate_geometry_report()
            .is_valid
    );
    assert!(pipe_out.mass_props.volume_mm3 > 30_000.0);

    // 2. Precision 3D helical compression spring via Sketch3D C^2 spline sweep
    let mut spring_doc = PartDocument::empty("Ind07_CompressionSpring");
    let mut sk3d = Sketch3D::new();
    sk3d.add_helix([0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 18.0, 12.0, 3.0, true)
        .expect("helix 3d");
    let sk3d_id = spring_doc.push_feature("Helix3D", FeatureKind::Sketch3D { sketch: sk3d });
    spring_doc.push_feature(
        "SpringWire",
        FeatureKind::SweepPipe {
            spine_points: Vec::new(),
            spine_sketch_3d_id: Some(sk3d_id),
            outer_dia_mm: 3.5,
            wall_mm: 0.0,
            cut: false,
        },
    );
    let sp_out = spring_doc.rebuild(0.35);
    assert!(!sp_out.has_errors(), "{:?}", sp_out.diagnostics);
    assert!(
        sp_out
            .solid
            .as_ref()
            .unwrap()
            .validate_geometry_report()
            .is_valid
    );
    assert!(sp_out.mass_props.volume_mm3 > 2_500.0);
}

#[test]
fn ind08_multi_link_kinematic_motion_study_clearance_and_collision() {
    let mut asm = AssemblyDocument::empty("Ind08_JawActuationMotion");
    let mut housing = PartDocument::empty("HousingBlock");
    let mut sk_h = Sketch2D::new();
    sk_h.add_rectangle(0.0, 0.0, 30.0, 30.0, false);
    let sh = housing.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_h,
        },
    );
    housing.push_feature(
        "Body",
        FeatureKind::ExtrudeBoss {
            sketch_id: sh,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut jaw = PartDocument::empty("ActuatorJaw");
    let mut sk_j = Sketch2D::new();
    sk_j.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
    let sj = jaw.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_j,
        },
    );
    jaw.push_feature(
        "Jaw",
        FeatureKind::ExtrudeBoss {
            sketch_id: sj,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );

    let c_housing = asm.add_part_component(
        "Housing",
        "HB-IND08-01",
        housing,
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.5, 0.55, 0.6],
    );
    let c_jaw = asm.add_part_component(
        "Jaw",
        "HB-IND08-02",
        jaw,
        [45.0, 5.0, 0.0],
        [0.0; 3],
        false,
        [0.85, 0.25, 0.2],
    );
    asm.add_mate(
        "ParallelZ",
        c_housing,
        c_jaw,
        MateKind::Parallel { axis: MateAxis::Z },
    );

    // 1. Safe stroke: jaw moves from +0 mm to +15 mm away from housing -> 0 collisions, clearance >= 19 mm
    let safe_motion = run_motion_study(
        &asm,
        &c_jaw.to_string(),
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        MotionKind::TranslateMm,
        0.0,
        15.0,
        6,
    );
    assert_eq!(safe_motion.frames.len(), 6);
    assert!(!safe_motion.any_collision);
    assert!(
        safe_motion
            .overall_min_clearance_mm
            .is_some_and(|c| c >= 18.0),
        "Safe stroke must preserve >= 18 mm clearance: {:?}",
        safe_motion.overall_min_clearance_mm
    );

    // 2. Over-travel stroke: jaw moves -30 mm into housing -> MUST detect exact OCCT collision!
    let crash_motion = run_motion_study(
        &asm,
        &c_jaw.to_string(),
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        MotionKind::TranslateMm,
        0.0,
        -30.0,
        7,
    );
    assert!(
        crash_motion.any_collision && crash_motion.first_collision_value.is_some(),
        "Over-travel stroke into housing must detect collision"
    );
}

#[test]
fn ind09_din_en_structural_weldment_frame_and_saw_cut_list() {
    let spec = WeldmentFrameSpec {
        profile: WeldmentProfileKind::Shs40x40x3,
        members: vec![
            WeldmentMember {
                start_mm: [0.0, 0.0, 0.0],
                end_mm: [360.0, 0.0, 0.0],
                roll_deg: 0.0,
            },
            WeldmentMember {
                start_mm: [360.0, 0.0, 0.0],
                end_mm: [360.0, 0.0, 240.0],
                roll_deg: 0.0,
            },
            WeldmentMember {
                start_mm: [360.0, 0.0, 240.0],
                end_mm: [0.0, 0.0, 240.0],
                roll_deg: 0.0,
            },
            WeldmentMember {
                start_mm: [0.0, 0.0, 240.0],
                end_mm: [0.0, 0.0, 0.0],
                roll_deg: 0.0,
            },
        ],
        miter_corners: true,
    };
    let cut_list = compute_weldment_cut_list(&spec, 7850.0);
    assert_eq!(cut_list.total_member_count, 4);
    // True miter-trimmed outer blank length for 360x240 frame with SHS 40x40x3 = 2*400 + 2*280 = 1360 mm
    assert!(
        (cut_list.total_length_mm - 1360.0).abs() < 2.0,
        "Expected mitered outer blank length ~1360 mm, got {:.1}",
        cut_list.total_length_mm
    );
    assert!(cut_list.total_mass_kg > 3.0);

    let mut doc = PartDocument::empty("Ind09_MachineBaseFrame");
    doc.add_weldment_frame("SHS40_Grundrahmen", spec);
    let out = doc.rebuild(0.4);
    assert!(!out.has_errors(), "{:?}", out.diagnostics);
    assert!(
        out.solid
            .as_ref()
            .unwrap()
            .validate_geometry_report()
            .is_valid
    );
    assert!(out.mass_props.volume_mm3 > 400_000.0);
}

#[test]
fn ind10_precision_workholding_toplus_closed_loop_4grid_probe_fem() {
    // Cantilevered precision jaw lug with interior 3D stress probe points verified across 4 refined grids
    let lug = BrepSolid::make_box([50.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    let mesh = lug.tessellate(0.4, 0.3);
    let mp = lug.mass_properties();
    let cfg = FemConfig {
        fixed_side: BoundarySide::LeftX,
        load_side: BoundarySide::RightX,
        force_n: [0.0, -600.0, 0.0],
        grid_resolution: 4,
        mesher: FemMesherKind::VoxelHex8,
        ..FemConfig::default()
    };
    let rep = run_adaptive_mesh_convergence(
        &lug,
        &mesh,
        &mp,
        &cfg,
        &AdaptiveConvergenceConfig {
            start_resolution: 4,
            max_resolution: 16,
            resolution_step: 4,
            target_disp_rel_pct: 10.0,
            target_energy_rel_pct: 10.0,
            target_stress_rel_pct: 25.0,
            require_3grid_richardson: true,
            require_4grid_verification: true,
            max_gci_disp_pct: Some(15.0),
            max_gci_energy_pct: Some(15.0),
            // Mid-span top-fiber non-singular bending stress probe (away from clamped root)
            probe_points_mm: vec![[25.0, 20.0, 10.0]],
            ..AdaptiveConvergenceConfig::default()
        },
        None,
        &JobContext::default(),
    );
    assert_eq!(rep.steps.len(), 4);
    let disc = rep
        .discretization_estimate
        .as_ref()
        .expect("4-grid discretization estimate");
    assert!(disc.gci_probe_stress_fine_pct.is_some());
    assert!(disc.fourth_grid_stress_relative_error_pct.is_some());
    assert_eq!(disc.fourth_grid_probe_stress_verified, Some(true));
    assert_eq!(disc.fourth_grid_verified, Some(true));
    assert_eq!(rep.verdict, ConvergenceVerdict::Converged);
    assert_eq!(
        rep.verification_level,
        FemVerificationLevel::FourGridVerified
    );

    // Verify clean B-Rep continuity audit on a split planar face (G2 smooth continuation)
    let top_face = mesh.faces.iter().find(|f| f.normal[1] > 0.95).unwrap();
    let split = lug
        .split_face(top_face.id, &PlaneFrame::right().offset(25.0))
        .unwrap();
    assert!(split.audit_surface_continuity().g2_edge_count >= 1);
}
