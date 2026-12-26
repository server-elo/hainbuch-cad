//! FEM Model Binding (Schema v2), Fail-Closed Evidence Attachment/Release,
//! Three-Pillar Verification Separation, and Bench19 3-Level Solver Comparison.

use hainbuch_core::document::PartDocument;
use hainbuch_core::engineering::EngineeringScenario;
use hainbuch_core::evidence::{
    EngineeringEvidenceGraph, EvidenceStatus, ValidationLevel, ValidationPolicy,
    NODE_STRUCTURAL_FEM,
};
use hainbuch_core::fem::{
    capture_fem_model_binding, compute_fem_bc_provenance_fingerprint_v2,
    compute_fem_geometry_fingerprint_v2, compute_fem_material_fingerprint_v2,
    compute_fem_tnp_registry_fingerprint_v2, compute_richardson_gci, run_adaptive_mesh_convergence,
    run_fem_analysis, run_fem_analysis_for_document, run_fem_analysis_with_tnp_and_binding,
    AdaptiveConvergenceConfig, AdaptiveConvergenceStep, BoundarySide, FemConfig,
    FemIntegrityCertificate, FemMesherKind, FemStatus, GciConvergenceStatus,
    FEM_INTEGRITY_SCHEMA_VERSION,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::tnp::{TnpFaceKey, TnpRegistry, TnpRole, TnpSplitLink};
use hainbuch_core::workholding::{build_workholding_part_document, WorkholdingCandidateParams};
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PlaneRef};
use hainbuch_kernel::BrepSolid;
use hainbuch_sketch::Sketch2D;

fn build_bench19_doc() -> PartDocument {
    let l_mm = 200.0_f64;
    let b_mm = 20.0_f64;
    let h_mm = 20.0_f64;
    let mut doc = PartDocument::empty("NAFEMS_Cantilever_200x20x20");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, b_mm, h_mm, false);
    let sid = doc.push_feature(
        "BeamSec",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BeamExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: l_mm,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn build_sym_chuck_doc(material: MaterialKind) -> PartDocument {
    let sym_params = WorkholdingCandidateParams {
        candidate_id: "FEMBIND01".into(),
        outer_diameter_mm: 96.0,
        body_length_mm: 52.0,
        bore_diameter_mm: 44.0,
        wedge_angle_deg: 15.0,
        axial_draw_force_kn: 42.0,
        overhang_mm: 45.0,
        bolt_circle_dia_mm: 70.0,
        bolt_circle_hole_count: 6,
        bolt_hole_dia_mm: 8.4,
    };
    build_workholding_part_document(&sym_params, material)
}

#[test]
fn fem_v2_geometry_fingerprint_detects_equal_count_coord_index_topology_and_floating_origin_changes(
) {
    let bar = BrepSolid::make_box([20.0, 100.0, 20.0], [0.0, 0.0, 0.0]).expect("bar");
    let mesh_a = bar.tessellate(0.25, 0.5);
    let mp = bar.mass_properties();

    // 1. Determinism & canonicalization (-0.0 == +0.0, face/edge vector permutation invariant)
    let h_a1 = compute_fem_geometry_fingerprint_v2(&mesh_a, &mp).expect("v2 geom hash A1");
    let h_a2 = compute_fem_geometry_fingerprint_v2(&mesh_a, &mp).expect("v2 geom hash A2");
    assert_eq!(h_a1, h_a2);
    assert_eq!(h_a1.len(), 64);

    let mut mesh_canon = mesh_a.clone();
    mesh_canon.faces.reverse();
    mesh_canon.edges.reverse();
    for p in &mut mesh_canon.positions {
        for c in p.iter_mut() {
            if *c == 0.0 {
                *c = -0.0;
            }
        }
    }
    for lp in &mut mesh_canon.local_positions {
        for c in lp.iter_mut() {
            if *c == 0.0 {
                *c = -0.0;
            }
        }
    }
    let h_canon =
        compute_fem_geometry_fingerprint_v2(&mesh_canon, &mp).expect("canonicalized hash");
    assert_eq!(
        h_a1, h_canon,
        "v2 geometry fingerprint must be invariant to -0.0/+0.0 and face/edge slice order"
    );

    // 2. Equal vertex/index counts & identical mass_props/origin, DIFFERENT coordinates -> MUST differ!
    let mut mesh_coords = mesh_a.clone();
    for p in &mut mesh_coords.positions {
        p[0] = 20.0 - p[0];
        p[2] += 1.5;
    }
    for lp in &mut mesh_coords.local_positions {
        lp[0] = -lp[0];
        lp[2] += 1.5;
    }
    assert_eq!(mesh_coords.positions.len(), mesh_a.positions.len());
    assert_eq!(mesh_coords.indices.len(), mesh_a.indices.len());
    assert_eq!(mesh_coords.origin_offset_mm, mesh_a.origin_offset_mm);
    let h_coords = compute_fem_geometry_fingerprint_v2(&mesh_coords, &mp).expect("coords hash");
    assert_ne!(
        h_a1, h_coords,
        "Equal-count mesh with modified coordinates MUST produce a distinct v2 geometry hash"
    );

    // 3. Equal coordinates/counts, swapped triangle index winding -> MUST differ!
    let mut mesh_winding = mesh_a.clone();
    mesh_winding.indices.swap(1, 2);
    let h_winding = compute_fem_geometry_fingerprint_v2(&mesh_winding, &mp).expect("winding hash");
    assert_ne!(
        h_a1, h_winding,
        "Swapped triangle connectivity MUST produce a distinct v2 geometry hash"
    );

    // 4. Equal coordinates/indices, modified face topology / vert_face_ids -> MUST differ!
    let mut mesh_vface = mesh_a.clone();
    if let Some(vf0) = mesh_vface.vert_face_ids.first_mut() {
        *vf0 = vf0.wrapping_add(1);
    }
    let h_vface = compute_fem_geometry_fingerprint_v2(&mesh_vface, &mp).expect("vface hash");
    assert_ne!(
        h_a1, h_vface,
        "Modified vert_face_ids MUST produce a distinct v2 geometry hash"
    );

    let mut mesh_topo = mesh_a.clone();
    if let Some(f0) = mesh_topo.faces.first_mut() {
        f0.adjacency_hash ^= 0x55AA_1234;
    }
    let h_topo = compute_fem_geometry_fingerprint_v2(&mesh_topo, &mp).expect("topo hash");
    assert_ne!(
        h_a1, h_topo,
        "Modified face topology metadata MUST produce a distinct v2 geometry hash"
    );

    // 5. Floating-origin sub-micron sensitivity at 250 m world offset (250,000 mm)
    let far_box = BrepSolid::make_box([20.0, 20.0, 20.0], [250_000.0, 0.0, 0.0]).expect("far box");
    let far_mesh_1 = far_box.tessellate(0.5, 0.5);
    let far_mp = far_box.mass_properties();
    assert!(
        far_mesh_1.has_floating_origin_local(),
        "Expected floating-origin local positions on 250 m box"
    );
    let mut far_mesh_2 = far_mesh_1.clone();
    far_mesh_2.local_positions[0][0] += 0.001_f32; // 1 um shift invisible in global f32 at 250 m!
    let h_far1 = compute_fem_geometry_fingerprint_v2(&far_mesh_1, &far_mp).expect("far hash 1");
    let h_far2 = compute_fem_geometry_fingerprint_v2(&far_mesh_2, &far_mp).expect("far hash 2");
    assert_ne!(
        h_far1, h_far2,
        "1 um local floating-origin vertex shift at 250 m MUST change v2 geometry hash"
    );

    // 6. Fail-closed on NaN / Infinity in coordinates or mass_props
    let mut nan_mesh = mesh_a.clone();
    if nan_mesh.has_floating_origin_local() {
        nan_mesh.local_positions[0][0] = f32::NAN;
    } else {
        nan_mesh.positions[0][0] = f32::NAN;
    }
    assert!(compute_fem_geometry_fingerprint_v2(&nan_mesh, &mp).is_err());

    let mut inf_mp = mp;
    inf_mp.volume_mm3 = f64::INFINITY;
    assert!(compute_fem_geometry_fingerprint_v2(&mesh_a, &inf_mp).is_err());
}

#[test]
fn fem_v2_material_tnp_and_bc_fingerprints_are_deterministic_and_fail_closed() {
    let h_steel = compute_fem_material_fingerprint_v2(MaterialKind::AlloySteel42CrMo4).unwrap();
    let h_alu = compute_fem_material_fingerprint_v2(MaterialKind::Aluminum6061).unwrap();
    let h_ti = compute_fem_material_fingerprint_v2(MaterialKind::TitaniumTi6Al4V).unwrap();
    assert_ne!(h_steel, h_alu);
    assert_ne!(h_steel, h_ti);
    assert_eq!(
        h_steel,
        compute_fem_material_fingerprint_v2(MaterialKind::AlloySteel42CrMo4).unwrap()
    );

    // TNP registry hash must be independent of HashMap insertion order and sensitive to key changes
    let k1 = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 1,
    };
    let k2 = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 2,
    };
    let parent = TnpFaceKey {
        feature_id: 1,
        role: TnpRole::CapTop,
        local_index: 0,
        split_index: 0,
    };
    let mut reg_a = TnpRegistry::new();
    reg_a.characteristic_length_mm = 100.0;
    reg_a.face_id_to_key.insert(2, k2.clone());
    reg_a.face_id_to_key.insert(1, k1.clone());
    reg_a.split_ancestry.push(TnpSplitLink {
        parent: parent.clone(),
        children: vec![k2.clone(), k1.clone()],
    });

    let mut reg_b = TnpRegistry::new();
    reg_b.characteristic_length_mm = 100.0;
    reg_b.face_id_to_key.insert(1, k1.clone());
    reg_b.face_id_to_key.insert(2, k2.clone());
    reg_b.split_ancestry.push(TnpSplitLink {
        parent,
        children: vec![k1.clone(), k2],
    });
    assert_eq!(
        compute_fem_tnp_registry_fingerprint_v2(Some(&reg_a)).unwrap(),
        compute_fem_tnp_registry_fingerprint_v2(Some(&reg_b)).unwrap()
    );
    assert_ne!(
        compute_fem_tnp_registry_fingerprint_v2(Some(&reg_a)).unwrap(),
        compute_fem_tnp_registry_fingerprint_v2(None).unwrap()
    );

    // BC provenance hash: order-insensitive on fixed_face_ids, sensitive to force/BCs, fail-closed on NaN
    let bar = BrepSolid::make_box([20.0, 100.0, 20.0], [0.0; 3]).unwrap();
    let mesh = bar.tessellate(0.5, 0.5);
    let cfg1 = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 8,
        fixed_face_ids: vec![3, 1],
        force_n: [1000.0, -0.0, 0.0],
        ..Default::default()
    };
    let cfg2 = FemConfig {
        fixed_face_ids: vec![1, 3, 1],
        force_n: [1000.0, 0.0, 0.0],
        ..cfg1.clone()
    };
    assert_eq!(
        compute_fem_bc_provenance_fingerprint_v2(&cfg1, &mesh, None).unwrap(),
        compute_fem_bc_provenance_fingerprint_v2(&cfg2, &mesh, None).unwrap()
    );
    let cfg_diff_force = FemConfig {
        force_n: [1001.0, 0.0, 0.0],
        ..cfg1.clone()
    };
    assert_ne!(
        compute_fem_bc_provenance_fingerprint_v2(&cfg1, &mesh, None).unwrap(),
        compute_fem_bc_provenance_fingerprint_v2(&cfg_diff_force, &mesh, None).unwrap()
    );
    let cfg_nan = FemConfig {
        force_n: [f64::NAN, 0.0, 0.0],
        ..cfg1
    };
    assert!(compute_fem_bc_provenance_fingerprint_v2(&cfg_nan, &mesh, None).is_err());
}

#[test]
fn fem_v2_presolve_binding_attach_release_and_three_pillar_separation_fail_closed() {
    let mut chuck_doc = build_sym_chuck_doc(MaterialKind::AlloySteel42CrMo4);
    let chuck_build = chuck_doc.rebuild(0.25);
    let sc = EngineeringScenario::default();
    let mut graph = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &sc);
    let ctx = JobContext::new();

    let chuck_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -500.0],
        ..Default::default()
    };

    // 1. Pre-solve material mismatch rejected BEFORE solving!
    let wrong_mat_cfg = FemConfig {
        material: MaterialKind::Aluminum6061,
        ..chuck_cfg.clone()
    };
    assert!(
        run_fem_analysis_for_document(&chuck_doc, &chuck_build, &wrong_mat_cfg, &ctx).is_err(),
        "run_fem_analysis_for_document MUST reject material mismatch pre-solve"
    );

    // 2. Forged pre-solve binding passed to solver with wrong mesh MUST fail closed!
    let bar_doc = build_bench19_doc();
    let bar_build = bar_doc.rebuild(0.25);
    let chuck_binding = capture_fem_model_binding(&chuck_doc, &chuck_build).expect("chuck binding");
    let forged_solve = run_fem_analysis_with_tnp_and_binding(
        bar_build.solid.as_ref().unwrap(),
        &bar_build.mesh,
        &bar_build.mass_props,
        &chuck_cfg,
        Some(&bar_build.tnp_registry),
        Some(&chuck_binding),
        &ctx,
    );
    assert_eq!(forged_solve.status, FemStatus::InvalidBoundaryReference);
    assert!(
        forged_solve.integrity.is_none() && !forged_solve.verify_integrity(),
        "Mismatched pre-solve binding MUST produce an unsealed failed FemResult"
    );

    // 3. Unbound standalone solve (`run_fem_analysis`) has valid v2 integrity but MUST fail attach!
    let unbound_chuck = run_fem_analysis(
        chuck_build.solid.as_ref().unwrap(),
        &chuck_build.mesh,
        &chuck_build.mass_props,
        &chuck_cfg,
    );
    assert!(unbound_chuck.verify_integrity());
    assert!(unbound_chuck
        .integrity
        .as_ref()
        .unwrap()
        .model_revision_sha256
        .is_none());
    assert!(
        graph
            .attach_fem_evidence(&chuck_doc, &chuck_build, &unbound_chuck, Some(&chuck_cfg), 1.5)
            .is_err(),
        "Unbound solve without pre-solve model_revision_sha256 MUST be rejected by attach_fem_evidence"
    );

    // 4. Intact, valid FOREIGN document-bound FEM (cantilever bar) MUST be rejected by chuck graph!
    let bar_fem = run_fem_analysis_for_document(&bar_doc, &bar_build, &chuck_cfg, &ctx)
        .expect("valid bar doc solve");
    assert!(bar_fem.verify_integrity());
    assert!(bar_fem.verify_numerical_invariants().valid);
    assert!(
        graph
            .attach_fem_evidence(&chuck_doc, &chuck_build, &bar_fem, Some(&chuck_cfg), 1.0)
            .is_err(),
        "Foreign document-bound FEM MUST be rejected fail-closed at attach_fem_evidence"
    );

    // 5. Genuine pre-solve document-bound FEM on chuck_doc -> valid binding, attach, and release!
    let valid_chuck_fem = run_fem_analysis_for_document(&chuck_doc, &chuck_build, &chuck_cfg, &ctx)
        .expect("valid chuck doc solve");
    assert_eq!(valid_chuck_fem.status, FemStatus::Valid);
    assert!(valid_chuck_fem.meshing_ms >= 0.0 && valid_chuck_fem.solve_ms >= 0.0);
    let cert = valid_chuck_fem.integrity.as_ref().expect("v2 cert");
    assert_eq!(cert.schema_version, FEM_INTEGRITY_SCHEMA_VERSION);

    // BC mismatch check when caller supplies different expected_config
    let diff_bc_cfg = FemConfig {
        force_n: [0.0, 0.0, -900.0],
        ..chuck_cfg.clone()
    };
    assert!(
        graph
            .attach_fem_evidence(
                &chuck_doc,
                &chuck_build,
                &valid_chuck_fem,
                Some(&diff_bc_cfg),
                1.5
            )
            .is_err(),
        "Expected-config BC mismatch MUST be rejected fail-closed at attach"
    );

    // Valid attach succeeds
    graph
        .attach_fem_evidence(
            &chuck_doc,
            &chuck_build,
            &valid_chuck_fem,
            Some(&chuck_cfg),
            1.5,
        )
        .expect("genuine document-bound FEM attach must succeed");

    let mut pol_fem = ValidationPolicy::concept_design();
    pol_fem.require_verified_fem = true;
    let dec_pass = graph.evaluate_release(&pol_fem);
    assert!(
        dec_pass.release_allowed,
        "Concept release with valid model-bound FEM must pass: {:?}",
        dec_pass.policy_report.violations
    );

    // 6. Strict 3-pillar separation: valid integrity + binding + 6-DOF equilibrium is STILL NOT
    //    external physical validation!
    let pillars = valid_chuck_fem.verification_pillars(
        Some(&chuck_binding),
        Some((
            &chuck_cfg,
            &chuck_build.mesh,
            Some(&chuck_build.tnp_registry),
        )),
        None,
    );
    assert!(pillars.integrity_verified);
    assert!(pillars.model_binding_verified);
    assert!(pillars.numerical_equilibrium_verified);
    assert!(
        !pillars.externally_physically_validated,
        "Software FEM MUST NEVER report externally_physically_validated == true"
    );
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].validation,
        ValidationLevel::NumericalSimulation
    );
    let mut pol_phys = pol_fem.clone();
    pol_phys.per_node_min_level.insert(
        NODE_STRUCTURAL_FEM.into(),
        ValidationLevel::PhysicallyValidated,
    );
    let dec_phys = graph.evaluate_release(&pol_phys);
    assert!(
        !dec_phys.release_allowed,
        "Software FEM integrity + equilibrium MUST NOT satisfy PhysicallyValidated release policy"
    );
    assert!(dec_phys
        .policy_report
        .violations
        .iter()
        .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "VALIDATION_LEVEL_TOO_LOW"));

    // 7. Legacy v1 certificate (schema_version = 1 or omitted -> 0) MUST fail closed everywhere!
    let mut legacy_v1 = valid_chuck_fem.clone();
    if let Some(ref mut c) = legacy_v1.integrity {
        c.schema_version = 1;
    }
    assert!(!legacy_v1.verify_integrity());
    assert!(graph
        .attach_fem_evidence(&chuck_doc, &chuck_build, &legacy_v1, Some(&chuck_cfg), 1.5)
        .is_err());

    let mut legacy_json_val = serde_json::to_value(&valid_chuck_fem).unwrap();
    if let Some(obj) = legacy_json_val
        .get_mut("integrity")
        .and_then(|v| v.as_object_mut())
    {
        obj.remove("schema_version");
        obj.remove("model_revision_sha256");
        obj.remove("material_sha256");
        obj.remove("tnp_registry_sha256");
    }
    let deserialized_legacy: hainbuch_core::fem::FemResult =
        serde_json::from_value(legacy_json_val).expect("deserialize legacy v1 JSON");
    assert!(!deserialized_legacy.verify_integrity());
    let mut g_legacy = graph.clone();
    g_legacy.artifacts.structural_fem.as_mut().unwrap().result = deserialized_legacy;
    g_legacy.recompute_certificate();
    let dec_legacy = g_legacy.evaluate_release(&pol_fem);
    assert!(!dec_legacy.release_allowed);
    assert!(dec_legacy
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_LEGACY_CERT_UNSUPPORTED"));

    // 8. Forced foreign artifact injection into graph MUST STILL fail closed at release gate!
    let mut g_foreign = graph.clone();
    g_foreign.artifacts.structural_fem.as_mut().unwrap().result = bar_fem.clone();
    g_foreign.recompute_certificate();
    let dec_foreign = g_foreign.evaluate_release(&pol_fem);
    assert!(!dec_foreign.release_allowed);
    assert!(dec_foreign
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_MODEL_BINDING_MISMATCH"));
    assert!(dec_foreign
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_GEOMETRY_BINDING_MISMATCH"));

    // 9. NaN / Inf / negative field corruption MUST fail integrity & attach!
    let mut nan_stress = valid_chuck_fem.clone();
    nan_stress.vertex_von_mises_mpa[0] = f32::NAN;
    assert!(!nan_stress.verify_integrity());
    let mut nan_disp = valid_chuck_fem.clone();
    nan_disp.vertex_displacements[0][1] = f32::INFINITY;
    assert!(!nan_disp.verify_integrity());
    let mut neg_timing = valid_chuck_fem.clone();
    neg_timing.solve_ms = -1.0;
    assert!(!neg_timing.verify_integrity());

    // 10. Pillar 2 numerical equilibrium violation MUST fail numerical verification & release gate!
    let mut bad_eq = valid_chuck_fem.clone();
    bad_eq.equilibrium_error_rel = 0.25;
    assert!(!bad_eq.verify_numerical_invariants().valid);
    assert!(!bad_eq.verify_integrity()); // also caught by seal tamper!
    let mut g_badeq = graph.clone();
    g_badeq
        .artifacts
        .structural_fem
        .as_mut()
        .unwrap()
        .result
        .moment_equilibrium_error_rel = 0.18;
    g_badeq.recompute_certificate();
    let dec_badeq = g_badeq.evaluate_release(&pol_fem);
    assert!(!dec_badeq.release_allowed);
    assert!(dec_badeq
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_NUMERICAL_VERIFICATION_FAILED"));

    // 11. Stale model edit: modifying doc material invalidates attached FEM & rejects old FEM attach!
    chuck_doc.material = MaterialKind::TitaniumTi6Al4V;
    let chuck_build_rev2 = chuck_doc.rebuild(0.25);
    let _ = graph.refresh_incremental(&chuck_doc, &chuck_build_rev2, &sc);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Stale
    );
    assert!(!graph.release_allowed);
    let dec_stale = graph.evaluate_release(&pol_fem);
    assert!(!dec_stale.release_allowed);
    assert!(dec_stale
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "STALE_EVIDENCE"));
    assert!(dec_stale
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_MATERIAL_BINDING_MISMATCH"));
    assert!(
        graph
            .attach_fem_evidence(&chuck_doc, &chuck_build_rev2, &valid_chuck_fem, None, 1.5)
            .is_err(),
        "Stale pre-edit FEM MUST be rejected when attaching onto refreshed rev2 graph"
    );

    // 12. Missing/malformed certificate fields fail closed
    let mut missing_cert = valid_chuck_fem.clone();
    missing_cert.integrity = None;
    assert!(!missing_cert.verify_integrity());
    let mut bad_hex = valid_chuck_fem.clone();
    bad_hex.integrity = Some(FemIntegrityCertificate {
        schema_version: FEM_INTEGRITY_SCHEMA_VERSION,
        engine_version: env!("CARGO_PKG_VERSION").into(),
        occt_version: hainbuch_kernel::occt_version().into(),
        mesher_used: bad_hex.mesher_used.clone(),
        model_revision_sha256: Some("not-hex".into()),
        input_geometry_sha256: "0".repeat(64),
        material_sha256: "0".repeat(64),
        tnp_registry_sha256: "0".repeat(64),
        bc_provenance_sha256: "0".repeat(64),
        field_payload_sha256: "0".repeat(64),
        certificate_sha256: "0".repeat(64),
    });
    assert!(!bad_hex.verify_integrity());

    // 13. Adaptive convergence with 3D stress probes MUST preserve valid v2 integrity on final_result!
    let ac_cfg = AdaptiveConvergenceConfig {
        start_resolution: 6,
        max_resolution: 10,
        resolution_step: 2,
        require_3grid_richardson: false,
        probe_points_mm: vec![[10.0, 100.0, 10.0]],
        ..AdaptiveConvergenceConfig::default()
    };
    let bar_voxel_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [1000.0, 0.0, 0.0],
        ..Default::default()
    };
    let arep = run_adaptive_mesh_convergence(
        bar_build.solid.as_ref().unwrap(),
        &bar_build.mesh,
        &bar_build.mass_props,
        &bar_voxel_cfg,
        &ac_cfg,
        Some(&bar_build.tnp_registry),
        &ctx,
    );
    let final_res = arep.final_result.expect("adaptive final_result");
    assert_eq!(
        final_res.vertex_von_mises_mpa.len(),
        bar_build.mesh.positions.len()
    );
    assert!(
        final_res.verify_integrity(),
        "Adaptive convergence final_result with probe_points_mm MUST retain intact v2 integrity seal: {:?}",
        final_res.verify_integrity_detailed().errors
    );
}

#[test]
fn bench19_three_level_tet10_model_bound_comparison_and_gci() {
    let doc = build_bench19_doc();
    let out = doc.rebuild(0.25);
    assert!(out.solid.is_some() && !out.geometry_stale);

    let l_mm = 200.0_f64;
    let b_mm = 20.0_f64;
    let h_mm = 20.0_f64;
    let f_tip = 1_000.0_f64;
    let e_mpa = MaterialKind::AlloySteel42CrMo4.youngs_modulus_mpa(); // 210,000 MPa
    let nu = MaterialKind::AlloySteel42CrMo4.poissons_ratio(); // 0.29
    let g_mpa = e_mpa / (2.0 * (1.0 + nu));
    let i_mm4 = b_mm * h_mm.powi(3) / 12.0;
    let area_mm2 = b_mm * h_mm;
    let kappa = 5.0 / 6.0;
    let delta_timoshenko =
        f_tip * l_mm.powi(3) / (3.0 * e_mpa * i_mm4) + f_tip * l_mm / (kappa * g_mpa * area_mm2);

    // Identical +X tip probe vertices on Y = 200 mm end face
    let tip_verts: Vec<usize> = (0..out.mesh.positions.len())
        .filter(|&vi| {
            out.mesh
                .world_position_f64(vi)
                .is_some_and(|wp| (wp[1] - l_mm).abs() < 1e-3)
        })
        .collect();
    assert!(!tip_verts.is_empty());

    let ctx = JobContext::new();
    let binding = capture_fem_model_binding(&doc, &out).expect("bench19 pre-solve binding");
    let mut steps = Vec::new();
    let mut finest_res = None;
    let mut finest_cfg = None;

    eprintln!(
        "\n=== CANDIDATE (feat/v19-5-fem-model-binding) BENCH19 (200x20x20 mm, 42CrMo4 E={e_mpa}, nu={nu}, F=+1000 N +X, Tet10) ==="
    );
    eprintln!(
        "Analytical Timoshenko delta = {:.6} mm (tip_verts={})",
        delta_timoshenko,
        tip_verts.len()
    );
    eprintln!(
        "| Level | Res | Order | Elems | Nodes | DOFs | max||u|| (mm) | tip_mean_ux (mm) | tip_max_ux (mm) | err_max% | err_ux% | Energy (mJ) | ForceEq | MomEq | Mesh (ms) | Solve (ms) | Total (ms) |"
    );

    let levels = [8usize, 12, 16];
    for (lvl_idx, &res) in levels.iter().enumerate() {
        let cfg = FemConfig {
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            grid_resolution: res,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [f_tip, 0.0, 0.0],
            ..FemConfig::default()
        };
        let r = run_fem_analysis_for_document(&doc, &out, &cfg, &ctx)
            .expect("model-bound bench19 solve");
        assert_eq!(
            r.status,
            FemStatus::Valid,
            "res={res} failed: {:?}",
            r.errors
        );
        assert!(r.verify_integrity());
        assert!(r
            .verify_model_binding(&binding, Some((&cfg, &out.mesh, Some(&out.tnp_registry))))
            .is_ok());
        let num = r.verify_numerical_invariants();
        assert!(
            num.valid,
            "res={res} numerical invariants failed: {:?}",
            num.errors
        );
        assert!(r.equilibrium_error_rel < 1e-4 && r.moment_equilibrium_error_rel < 1e-4);
        assert!(r.meshing_ms > 0.0 && r.solve_ms > 0.0);

        let tip_mean_ux = tip_verts
            .iter()
            .map(|&vi| f64::from(r.vertex_displacements[vi][0]))
            .sum::<f64>()
            / (tip_verts.len() as f64);
        let tip_max_ux = tip_verts
            .iter()
            .map(|&vi| f64::from(r.vertex_displacements[vi][0]))
            .fold(f64::NEG_INFINITY, f64::max);
        let err_max_pct = (r.max_displacement_mm - delta_timoshenko) / delta_timoshenko * 100.0;
        let err_ux_pct = (tip_mean_ux - delta_timoshenko) / delta_timoshenko * 100.0;

        eprintln!(
            "| L{} | {:>3} | Tet10 | {:>5} | {:>5} | {:>5} | {:>13.6} | {:>16.6} | {:>15.6} | {:>+8.3} | {:>+7.3} | {:>11.4} | {:.2e} | {:.2e} | {:>9.2} | {:>10.2} | {:>10.2} |",
            lvl_idx + 1,
            res,
            r.num_elements,
            r.num_nodes,
            r.num_dofs,
            r.max_displacement_mm,
            tip_mean_ux,
            tip_max_ux,
            err_max_pct,
            err_ux_pct,
            r.strain_energy_mj,
            r.equilibrium_error_rel,
            r.moment_equilibrium_error_rel,
            r.meshing_ms,
            r.solve_ms,
            r.elapsed_ms,
        );

        assert!(
            err_max_pct.abs() < 2.0 && err_ux_pct.abs() < 2.0,
            "Bench19 Tet10 res={res} error too large: err_max={err_max_pct:+.3}%, err_ux={err_ux_pct:+.3}%"
        );

        let h_eff = (out.mass_props.volume_mm3 / (r.num_elements as f64)).cbrt();
        steps.push(AdaptiveConvergenceStep {
            grid_resolution: res,
            num_elements: r.num_elements,
            num_dofs: r.num_dofs,
            characteristic_h_mm: Some(h_eff),
            max_displacement_mm: r.max_displacement_mm,
            strain_energy_mj: r.strain_energy_mj,
            max_von_mises_mpa: r.max_von_mises_mpa,
            probe_von_mises_mpa: Vec::new(),
            disp_delta_pct: None,
            energy_delta_pct: None,
            stress_delta_pct: None,
            equilibrium_error_rel: r.equilibrium_error_rel,
            elapsed_ms: r.elapsed_ms,
        });
        finest_res = Some(r);
        finest_cfg = Some(cfg);
    }

    let gci = compute_richardson_gci(&steps, FemMesherKind::ConformalTet10Gmsh)
        .expect("3-level Richardson GCI estimate");
    eprintln!("Candidate GCI (res=8,12,16): {:?}", gci);
    assert!(
        gci.monotonic_convergence
            && matches!(
                gci.disp_status,
                GciConvergenceStatus::AsymptoticMonotonic
                    | GciConvergenceStatus::NonAsymptoticMonotonic
            )
            && gci.gci_disp_fine_pct < 2.0,
        "Candidate Bench19 Tet10 must converge monotonically with tight GCI (< 2%): {:?}",
        gci
    );

    // Verify 3-pillar summary on finest level with GCI attached
    let finest = finest_res.expect("finest result");
    let fcfg = finest_cfg.expect("finest cfg");
    let pillars = finest.verification_pillars(
        Some(&binding),
        Some((&fcfg, &out.mesh, Some(&out.tnp_registry))),
        Some(&gci),
    );
    assert!(pillars.integrity_verified);
    assert!(pillars.model_binding_verified);
    assert!(pillars.numerical_equilibrium_verified);
    assert_eq!(pillars.discretization_gci_verified, Some(true));
    assert!(!pillars.externally_physically_validated);

    // Optional independent external solver reference: live CalculiX (`ccx`) C3D10 on the EXACT
    // same 3 Gmsh Tet10 mesh resolutions (`res = 8, 12, 16`), BCs, and consistent Tri6 loads!
    if let (Some(gmsh_bin), Some(_ccx_bin)) = (
        hainbuch_core::fem::find_gmsh_binary(),
        hainbuch_core::tolerance_scan::find_calculix_binary(),
    ) {
        use std::collections::HashMap;
        use std::fmt::Write as _;
        use std::process::Command;
        use std::time::Instant;

        let solid = out.solid.as_ref().expect("bench19 solid");
        let tmp_dir =
            std::env::temp_dir().join(format!("hainbuch_bench19_ccx_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).expect("create bench19 ccx temp dir");
        let step_path = tmp_dir.join("bench19.step");
        solid.export_step(&step_path).expect("export bench19 STEP");

        eprintln!(
            "\n=== INDEPENDENT EXTERNAL SOLVER REFERENCE: CalculiX (ccx) C3D10 on identical Gmsh Tet10 meshes ==="
        );
        eprintln!(
            "| Level | Res | Order | Elems | Nodes | DOFs | ccx max||u|| (mm) | err_max% | ccx vs Hainbuch% | Mesh (ms) | ccx Solve (ms) |"
        );

        let hb_disps: Vec<f64> = steps.iter().map(|s| s.max_displacement_mm).collect();
        for (lvl_idx, &res) in levels.iter().enumerate() {
            let clmax = hainbuch_core::fem::compute_gmsh_clmax(
                out.mass_props.bbox_min,
                out.mass_props.bbox_max,
                res,
            );
            let msh_path = tmp_dir.join(format!("bench19_r{res}.msh"));
            let t_mesh = Instant::now();
            let g_out = Command::new(&gmsh_bin)
                .args([
                    step_path.to_str().unwrap(),
                    "-3",
                    "-order",
                    "2",
                    "-format",
                    "msh2",
                    "-clmax",
                    &format!("{clmax:.4}"),
                    "-algo",
                    "del3d",
                    "-v",
                    "0",
                    "-o",
                    msh_path.to_str().unwrap(),
                ])
                .output()
                .expect("run gmsh for ccx bench19");
            assert!(
                g_out.status.success(),
                "gmsh failed for ccx bench19 res={res}"
            );
            let msh_txt = std::fs::read_to_string(&msh_path).expect("read msh");

            let mut id_to_idx: HashMap<usize, usize> = HashMap::new();
            let mut node_coords: Vec<[f64; 3]> = Vec::new();
            let mut tets: Vec<[usize; 10]> = Vec::new();
            let mut section = "";
            let mut skip_count = false;
            for line in msh_txt.lines() {
                let t = line.trim();
                if t == "$Nodes" {
                    section = "nodes";
                    skip_count = true;
                    continue;
                } else if t == "$Elements" {
                    section = "elems";
                    skip_count = true;
                    continue;
                } else if t == "$EndNodes" || t == "$EndElements" {
                    section = "";
                    continue;
                }
                if skip_count {
                    skip_count = false;
                    continue;
                }
                if section == "nodes" {
                    let p: Vec<&str> = t.split_whitespace().collect();
                    if p.len() >= 4 {
                        if let (Ok(id), Ok(x), Ok(y), Ok(z)) = (
                            p[0].parse::<usize>(),
                            p[1].parse::<f64>(),
                            p[2].parse::<f64>(),
                            p[3].parse::<f64>(),
                        ) {
                            let idx = node_coords.len();
                            id_to_idx.insert(id, idx);
                            node_coords.push([x, y, z]);
                        }
                    }
                } else if section == "elems" {
                    let p: Vec<&str> = t.split_whitespace().collect();
                    if p.len() >= 13 {
                        if let (Ok(et), Ok(nt)) = (p[1].parse::<usize>(), p[2].parse::<usize>()) {
                            if et == 11 && p.len() >= 3 + nt + 10 {
                                let base = 3 + nt;
                                let mut conn = [0usize; 10];
                                let mut ok = true;
                                for k in 0..10 {
                                    if let Some(&idx) = p[base + k]
                                        .parse::<usize>()
                                        .ok()
                                        .and_then(|rid| id_to_idx.get(&rid))
                                    {
                                        conn[k] = idx;
                                    } else {
                                        ok = false;
                                        break;
                                    }
                                }
                                if ok {
                                    tets.push(conn);
                                }
                            }
                        }
                    }
                }
            }
            let mesh_ms = t_mesh.elapsed().as_secs_f64() * 1000.0;

            let fixed_nodes: Vec<usize> = node_coords
                .iter()
                .enumerate()
                .filter(|(_, p)| p[1] <= 0.02)
                .map(|(i, _)| i)
                .collect();
            let top_mask: Vec<bool> = node_coords.iter().map(|p| p[1] >= l_mm - 0.02).collect();
            // Consistent quadratic Tri6 exterior face weights (identical to internal Tet10 solver)
            const TET10_FACES: [[usize; 6]; 4] = [
                [0, 1, 2, 4, 5, 6],
                [0, 1, 3, 4, 9, 7],
                [1, 2, 3, 5, 8, 9],
                [0, 2, 3, 6, 8, 7],
            ];
            let mut face_counts: HashMap<[usize; 3], (usize, [usize; 6])> = HashMap::new();
            for tet in &tets {
                for f in TET10_FACES {
                    let tri6 = [
                        tet[f[0]], tet[f[1]], tet[f[2]], tet[f[3]], tet[f[4]], tet[f[5]],
                    ];
                    let mut key = [tri6[0], tri6[1], tri6[2]];
                    key.sort_unstable();
                    face_counts
                        .entry(key)
                        .and_modify(|(c, _)| *c += 1)
                        .or_insert((1, tri6));
                }
            }
            let mut load_w = vec![0.0_f64; node_coords.len()];
            let mut tot_w = 0.0_f64;
            for (cnt, [c0, c1, c2, m0, m1, m2]) in face_counts.into_values() {
                if cnt == 1 && top_mask[c0] && top_mask[c1] && top_mask[c2] {
                    let pa = node_coords[c0];
                    let pb = node_coords[c1];
                    let pc = node_coords[c2];
                    let ab = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
                    let ac = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
                    let cx = ab[1] * ac[2] - ab[2] * ac[1];
                    let cy = ab[2] * ac[0] - ab[0] * ac[2];
                    let cz = ab[0] * ac[1] - ab[1] * ac[0];
                    let area = 0.5 * (cx * cx + cy * cy + cz * cz).sqrt();
                    let w = area / 3.0;
                    for m in [m0, m1, m2] {
                        load_w[m] += w;
                        tot_w += w;
                    }
                }
            }

            let mut inp = String::with_capacity(128 * 1024);
            let _ = writeln!(inp, "*HEADING");
            let _ = writeln!(inp, "Bench19 Cantilever C3D10 res={res}");
            let _ = writeln!(inp, "*NODE, NSET=NALL");
            for (i, p) in node_coords.iter().enumerate() {
                let _ = writeln!(inp, "{}, {:.8}, {:.8}, {:.8}", i + 1, p[0], p[1], p[2]);
            }
            let _ = writeln!(inp, "*ELEMENT, TYPE=C3D10, ELSET=EALL");
            for (e, tet) in tets.iter().enumerate() {
                // Ensure positive orientation for CalculiX C3D10 and map Gmsh (8,9) -> C3D10 (10,9)
                let p0 = node_coords[tet[0]];
                let p1 = node_coords[tet[1]];
                let p2 = node_coords[tet[2]];
                let p3 = node_coords[tet[3]];
                let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
                let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
                let e3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
                let det = e1[0] * (e2[1] * e3[2] - e2[2] * e3[1])
                    - e1[1] * (e2[0] * e3[2] - e2[2] * e3[0])
                    + e1[2] * (e2[0] * e3[1] - e2[1] * e3[0]);
                // Gmsh: 4=(0,1), 5=(1,2), 6=(0,2), 7=(0,3), 8=(2,3), 9=(1,3)
                // C3D10: 0,1,2,3, (0,1), (1,2), (2,0), (0,3), (1,3), (2,3)
                let c = if det >= 0.0 {
                    [
                        tet[0], tet[1], tet[2], tet[3], tet[4], tet[5], tet[6], tet[7], tet[9],
                        tet[8],
                    ]
                } else {
                    // Swap corners 1 <-> 2: (0,2), (2,1), (1,0), (0,3), (2,3), (1,3)
                    [
                        tet[0], tet[2], tet[1], tet[3], tet[6], tet[5], tet[4], tet[7], tet[8],
                        tet[9],
                    ]
                };
                let _ = writeln!(
                    inp,
                    "{}, {}, {}, {}, {}, {}, {}, {}, {}, {}, {}",
                    e + 1,
                    c[0] + 1,
                    c[1] + 1,
                    c[2] + 1,
                    c[3] + 1,
                    c[4] + 1,
                    c[5] + 1,
                    c[6] + 1,
                    c[7] + 1,
                    c[8] + 1,
                    c[9] + 1,
                );
            }
            let _ = writeln!(inp, "*NSET, NSET=N_FIX");
            for &nid in &fixed_nodes {
                let _ = writeln!(inp, "{}", nid + 1);
            }
            let _ = writeln!(inp, "*MATERIAL, NAME=STEEL42CRMO4");
            let _ = writeln!(inp, "*ELASTIC");
            let _ = writeln!(inp, "{e_mpa:.1}, {nu:.4}");
            let _ = writeln!(inp, "*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL42CRMO4");
            let _ = writeln!(inp, "*STEP");
            let _ = writeln!(inp, "*STATIC");
            let _ = writeln!(inp, "*BOUNDARY");
            let _ = writeln!(inp, "N_FIX, 1, 3, 0.0");
            let _ = writeln!(inp, "*CLOAD");
            for (nid, &w) in load_w.iter().enumerate() {
                if w > 0.0 {
                    let _ = writeln!(inp, "{}, 1, {:.8}", nid + 1, f_tip * (w / tot_w));
                }
            }
            let _ = writeln!(inp, "*NODE FILE, NSET=NALL");
            let _ = writeln!(inp, "U");
            let _ = writeln!(inp, "*EL FILE");
            let _ = writeln!(inp, "S");
            let _ = writeln!(inp, "*END STEP");

            let inp_path = tmp_dir.join(format!("bench19_r{res}.inp"));
            std::fs::write(&inp_path, inp.as_bytes()).expect("write ccx inp");
            let t_ccx = Instant::now();
            let ccx = hainbuch_core::tolerance_scan::run_calculix_solver(&inp_path, 60)
                .expect("run live ccx bench19");
            let ccx_ms = t_ccx.elapsed().as_secs_f64() * 1000.0;
            assert!(
                ccx.converged && ccx.exit_code == 0,
                "ccx failed on bench19 res={res}: exit={}, tail={}",
                ccx.exit_code,
                ccx.stdout_tail
            );
            let err_ccx_pct =
                (ccx.max_displacement_mm - delta_timoshenko) / delta_timoshenko * 100.0;
            let vs_hb_pct =
                (hb_disps[lvl_idx] - ccx.max_displacement_mm) / ccx.max_displacement_mm * 100.0;
            eprintln!(
                "| L{} | {:>3} | C3D10 | {:>5} | {:>5} | {:>5} | {:>17.6} | {:>+8.3} | {:>+16.4} | {:>9.2} | {:>14.2} |",
                lvl_idx + 1,
                res,
                tets.len(),
                node_coords.len(),
                node_coords.len() * 3,
                ccx.max_displacement_mm,
                err_ccx_pct,
                vs_hb_pct,
                mesh_ms,
                ccx_ms,
            );
            assert!(
                vs_hb_pct.abs() < 0.25,
                "Hainbuch Tet10 vs CalculiX C3D10 discrepancy on res={res} exceeds 0.25%: hb={:.6} vs ccx={:.6} ({:+.4}%)",
                hb_disps[lvl_idx],
                ccx.max_displacement_mm,
                vs_hb_pct
            );
        }
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }
}
