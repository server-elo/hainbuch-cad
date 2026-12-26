//! FEM Model Binding (Schema v3), Fail-Closed Evidence Attachment/Release,
//! Three-Pillar Verification Separation, Gap 1–3 Regressions, and True Same-Mesh
//! Apples-to-Apples Bench19 Solver Comparison (Hainbuch Tet10 vs CalculiX C3D10).

use hainbuch_core::document::PartDocument;
use hainbuch_core::engineering::EngineeringScenario;
use hainbuch_core::evidence::{
    EngineeringEvidenceGraph, EvidenceStatus, ValidationLevel, ValidationPolicy,
    NODE_STRUCTURAL_FEM,
};
use hainbuch_core::fem::{
    build_discrete_tet10_problem, capture_fem_model_binding, capture_fem_model_binding_from_parts,
    compute_brep_solid_fingerprint_v3, compute_discrete_bc_fingerprint_v3,
    compute_fem_bc_provenance_fingerprint_v2, compute_fem_geometry_fingerprint_v2,
    compute_fem_material_fingerprint_v2, compute_fem_tnp_registry_fingerprint_v2,
    compute_richardson_gci, compute_volume_mesh_fingerprint_v3,
    export_discrete_tet10_to_calculix_inp, run_adaptive_mesh_convergence, run_fem_analysis,
    run_fem_analysis_for_document, run_fem_analysis_on_snapshot, run_fem_analysis_with_tnp,
    solve_discrete_tet10_problem, AdaptiveConvergenceConfig, AdaptiveConvergenceStep, BoundarySide,
    FemConfig, FemIntegrityCertificate, FemMesherKind, FemSolveSnapshot, FemStatus,
    GciConvergenceStatus, FEM_INTEGRITY_SCHEMA_VERSION,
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
fn fem_v3_presolve_binding_attach_release_and_three_pillar_separation_fail_closed() {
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

    // 2. Coupled immutable FemSolveSnapshot rejects foreign solid paired with chuck metadata!
    let bar_doc = build_bench19_doc();
    let bar_build = bar_doc.rebuild(0.25);
    let chuck_binding = capture_fem_model_binding(&chuck_doc, &chuck_build).expect("chuck binding");
    assert!(
        FemSolveSnapshot::capture_from_parts(
            &chuck_doc,
            chuck_build.geometry_stale,
            &chuck_build.blocked_feature_ids,
            bar_build.solid.as_ref().unwrap(),
            std::sync::Arc::new(chuck_build.mesh.clone()),
            chuck_build.mass_props,
            chuck_build.tnp_registry.clone(),
        )
        .is_err(),
        "Foreign solid paired with chuck doc/mesh/mass_props/TNP MUST fail closed before solve"
    );

    // 3. Unbound exploratory solve (`run_fem_analysis`) has valid v3 integrity but MUST fail attach!
    let unbound_chuck = run_fem_analysis(
        chuck_build.solid.as_ref().unwrap(),
        &chuck_build.mesh,
        &chuck_build.mass_props,
        &chuck_cfg,
    );
    assert!(unbound_chuck.verify_integrity());
    let unbound_cert = unbound_chuck.integrity.as_ref().unwrap();
    assert_eq!(unbound_cert.schema_version, FEM_INTEGRITY_SCHEMA_VERSION);
    assert!(unbound_cert.model_revision_sha256.is_none());
    assert!(unbound_cert.volume_mesh_sha256.is_some());
    assert!(unbound_cert.discrete_bc_sha256.is_some());
    assert!(
        graph
            .attach_fem_evidence(&chuck_doc, &chuck_build, &unbound_chuck, &chuck_cfg, 1.5)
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
            .attach_fem_evidence(&chuck_doc, &chuck_build, &bar_fem, &chuck_cfg, 1.0)
            .is_err(),
        "Foreign document-bound FEM MUST be rejected fail-closed at attach_fem_evidence"
    );

    // 5. Genuine pre-solve document-bound FEM on chuck_doc -> valid v3 binding, attach, and release!
    let valid_chuck_fem = run_fem_analysis_for_document(&chuck_doc, &chuck_build, &chuck_cfg, &ctx)
        .expect("valid chuck doc solve");
    assert_eq!(valid_chuck_fem.status, FemStatus::Valid);
    assert!(valid_chuck_fem.meshing_ms >= 0.0 && valid_chuck_fem.solve_ms >= 0.0);
    let cert = valid_chuck_fem.integrity.as_ref().expect("v3 cert");
    assert_eq!(cert.schema_version, FEM_INTEGRITY_SCHEMA_VERSION);
    assert_eq!(cert.brep_solid_sha256, chuck_binding.brep_solid_sha256());
    assert!(cert.volume_mesh_sha256.is_some());
    assert!(cert.discrete_bc_sha256.is_some());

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
                &diff_bc_cfg,
                1.5
            )
            .is_err(),
        "Expected-config BC mismatch MUST be rejected fail-closed at attach"
    );

    // Valid attach succeeds
    graph
        .attach_fem_evidence(&chuck_doc, &chuck_build, &valid_chuck_fem, &chuck_cfg, 1.5)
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
        Some((
            &chuck_binding,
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

    // 7. Legacy v1 AND v2 certificates MUST fail closed everywhere!
    for legacy_ver in [1u32, 2u32] {
        let mut legacy = valid_chuck_fem.clone();
        if let Some(ref mut c) = legacy.integrity {
            c.schema_version = legacy_ver;
        }
        assert!(!legacy.verify_integrity());
        assert!(graph
            .attach_fem_evidence(&chuck_doc, &chuck_build, &legacy, &chuck_cfg, 1.5)
            .is_err());
    }

    let mut legacy_json_val = serde_json::to_value(&valid_chuck_fem).unwrap();
    if let Some(obj) = legacy_json_val
        .get_mut("integrity")
        .and_then(|v| v.as_object_mut())
    {
        obj.insert("schema_version".into(), serde_json::json!(2));
        obj.remove("brep_solid_sha256");
        obj.remove("volume_mesh_sha256");
        obj.remove("discrete_bc_sha256");
    }
    let deserialized_legacy_v2: hainbuch_core::fem::FemResult =
        serde_json::from_value(legacy_json_val).expect("deserialize legacy v2 JSON");
    assert!(!deserialized_legacy_v2.verify_integrity());
    let mut g_legacy = graph.clone();
    g_legacy.artifacts.structural_fem.as_mut().unwrap().result = deserialized_legacy_v2;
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
        .any(|v| v.code == "FEM_BREP_SOLID_BINDING_MISMATCH"));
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
    let ti_cfg = FemConfig {
        material: MaterialKind::TitaniumTi6Al4V,
        ..chuck_cfg.clone()
    };
    assert!(
        graph
            .attach_fem_evidence(
                &chuck_doc,
                &chuck_build_rev2,
                &valid_chuck_fem,
                &ti_cfg,
                1.5
            )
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
        brep_solid_sha256: "0".repeat(64),
        input_geometry_sha256: "0".repeat(64),
        material_sha256: "0".repeat(64),
        tnp_registry_sha256: "0".repeat(64),
        bc_provenance_sha256: "0".repeat(64),
        volume_mesh_sha256: Some("0".repeat(64)),
        discrete_bc_sha256: Some("0".repeat(64)),
        field_payload_sha256: "0".repeat(64),
        certificate_sha256: "0".repeat(64),
    });
    assert!(!bad_hex.verify_integrity());

    // 13. Adaptive convergence with 3D stress probes MUST preserve valid v3 integrity on final_result!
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
        "Adaptive convergence final_result with probe_points_mm MUST retain intact v3 integrity seal: {:?}",
        final_res.verify_integrity_detailed().errors
    );
}

#[test]
fn fem_gap1_foreign_solid_snapshot_coupling_stale_doc_and_discrete_volume_binding_fail_closed() {
    let chuck_doc = build_sym_chuck_doc(MaterialKind::AlloySteel42CrMo4);
    let chuck_build = chuck_doc.rebuild(0.25);
    let bar_doc = build_bench19_doc();
    let bar_build = bar_doc.rebuild(0.25);
    let chuck_solid = chuck_build.solid.as_ref().expect("chuck solid");
    let bar_solid = bar_build.solid.as_ref().expect("bar solid");
    let ctx = JobContext::new();

    // 1. Canonical OCCT B-Rep solid fingerprint determinism & sensitivity
    let h_chuck_1 = compute_brep_solid_fingerprint_v3(chuck_solid).expect("brep hash chuck 1");
    let chuck_copy = chuck_solid.deep_copy().expect("deep copy chuck");
    let h_chuck_2 = compute_brep_solid_fingerprint_v3(&chuck_copy).expect("brep hash chuck copy");
    let h_bar = compute_brep_solid_fingerprint_v3(bar_solid).expect("brep hash bar");
    assert_eq!(
        h_chuck_1, h_chuck_2,
        "B-Rep fingerprint must be invariant across deep_copy"
    );
    assert_ne!(
        h_chuck_1, h_bar,
        "Distinct B-Rep solids must have distinct v3 fingerprints"
    );

    // Even two distinct solids of identical dimensions shifted by 1e-2 mm must produce distinct B-Rep digests
    let box_a = BrepSolid::make_box([20.0, 100.0, 20.0], [0.0, 0.0, 0.0]).expect("box a");
    let box_b = BrepSolid::make_box([20.0, 100.0, 20.0], [0.01, 0.0, 0.0]).expect("box b");
    assert_ne!(
        compute_brep_solid_fingerprint_v3(&box_a).unwrap(),
        compute_brep_solid_fingerprint_v3(&box_b).unwrap()
    );

    let cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -500.0],
        ..Default::default()
    };

    // 2. Gap 1 core reproduction: doc/build A metadata + FOREIGN solid B MUST fail closed BEFORE solve
    assert!(
        capture_fem_model_binding_from_parts(
            &chuck_doc,
            false,
            &[],
            bar_solid,
            &chuck_build.mesh,
            &chuck_build.mass_props,
            &chuck_build.tnp_registry,
        )
        .is_err(),
        "capture_fem_model_binding_from_parts MUST reject foreign solid B paired with doc A metadata"
    );
    assert!(
        FemSolveSnapshot::capture_from_parts(
            &chuck_doc,
            false,
            &[],
            bar_solid,
            std::sync::Arc::new(chuck_build.mesh.clone()),
            chuck_build.mass_props,
            chuck_build.tnp_registry.clone(),
        )
        .is_err(),
        "FemSolveSnapshot::capture_from_parts MUST reject foreign solid B paired with doc A metadata"
    );
    let exploratory_mismatch = run_fem_analysis_with_tnp(
        bar_solid,
        &chuck_build.mesh,
        &chuck_build.mass_props,
        &cfg,
        Some(&chuck_build.tnp_registry),
        &ctx,
    );
    assert_eq!(
        exploratory_mismatch.status,
        FemStatus::InvalidBoundaryReference,
        "Even exploratory run_fem_analysis_with_tnp MUST reject mismatched solid vs mass_props pre-solve"
    );
    assert!(exploratory_mismatch.integrity.is_none());

    // 3. Stale doc/build (`geometry_stale = true`) MUST fail closed before solve AND before attach!
    let mut stale_build = chuck_doc.rebuild(0.25);
    stale_build.geometry_stale = true;
    assert!(capture_fem_model_binding(&chuck_doc, &stale_build).is_err());
    assert!(FemSolveSnapshot::capture(&chuck_doc, &stale_build).is_err());
    assert!(run_fem_analysis_for_document(&chuck_doc, &stale_build, &cfg, &ctx).is_err());

    // 4. Coupled immutable FemSolveSnapshot produces fully sealed Schema v3 result with discrete digests
    let snap = FemSolveSnapshot::capture(&chuck_doc, &chuck_build).expect("capture snapshot");
    let wrong_mat_cfg = FemConfig {
        material: MaterialKind::Aluminum6061,
        ..cfg.clone()
    };
    assert!(run_fem_analysis_on_snapshot(&snap, &wrong_mat_cfg, &ctx).is_err());

    let res = run_fem_analysis_on_snapshot(&snap, &cfg, &ctx).expect("snapshot solve");
    assert_eq!(res.status, FemStatus::Valid);
    assert!(res.verify_integrity());
    let cert = res.integrity.as_ref().expect("v3 cert");
    assert_eq!(cert.schema_version, 3);
    assert_eq!(cert.brep_solid_sha256, snap.binding().brep_solid_sha256());
    assert_eq!(
        cert.model_revision_sha256.as_deref(),
        Some(snap.binding().model_hash())
    );
    assert!(cert
        .volume_mesh_sha256
        .as_ref()
        .is_some_and(|h| h.len() == 64));
    assert!(cert
        .discrete_bc_sha256
        .as_ref()
        .is_some_and(|h| h.len() == 64));

    // Tampering volume_mesh_sha256 / discrete_bc_sha256 / brep_solid_sha256 MUST fail integrity & release!
    let sc = EngineeringScenario::default();
    let mut graph = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &sc);
    graph
        .attach_fem_evidence(&chuck_doc, &chuck_build, &res, &cfg, 1.5)
        .expect("attach valid snapshot solve");

    let mut pol = ValidationPolicy::concept_design();
    pol.require_verified_fem = true;

    let mut g_no_vol = graph.clone();
    g_no_vol
        .artifacts
        .structural_fem
        .as_mut()
        .unwrap()
        .result
        .integrity
        .as_mut()
        .unwrap()
        .volume_mesh_sha256 = None;
    g_no_vol.recompute_certificate();
    let dec_no_vol = g_no_vol.evaluate_release(&pol);
    assert!(!dec_no_vol.release_allowed);
    assert!(dec_no_vol
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_VOLUME_BINDING_MISSING"));

    let mut g_bad_brep = graph.clone();
    g_bad_brep
        .artifacts
        .structural_fem
        .as_mut()
        .unwrap()
        .result
        .integrity
        .as_mut()
        .unwrap()
        .brep_solid_sha256 = "f".repeat(64);
    g_bad_brep.recompute_certificate();
    let dec_bad_brep = g_bad_brep.evaluate_release(&pol);
    assert!(!dec_bad_brep.release_allowed);
    assert!(dec_bad_brep
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_BREP_SOLID_BINDING_MISMATCH"));

    // Discrete fingerprint unit sensitivity check
    let coords = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ];
    let elems = [[0, 1, 2, 3]];
    let vm1 = compute_volume_mesh_fingerprint_v3("tet4", &coords, &elems).unwrap();
    let mut coords2 = coords;
    coords2[3][2] = 1.0001;
    let vm2 = compute_volume_mesh_fingerprint_v3("tet4", &coords2, &elems).unwrap();
    assert_ne!(vm1, vm2);
    let bc1 = compute_discrete_bc_fingerprint_v3(&[true, false, false], &[0.0, 10.0, 0.0]).unwrap();
    let bc2 = compute_discrete_bc_fingerprint_v3(&[true, false, false], &[0.0, 10.5, 0.0]).unwrap();
    assert_ne!(bc1, bc2);
}

#[test]
fn fem_gap2_authoritative_bc_enforcement_load_swap_and_post_attach_edit_fail_closed() {
    let chuck_doc = build_sym_chuck_doc(MaterialKind::AlloySteel42CrMo4);
    let chuck_build = chuck_doc.rebuild(0.25);
    let ctx = JobContext::new();

    let cfg_1n = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -1.0],
        ..Default::default()
    };
    let cfg_25kn = FemConfig {
        force_n: [0.0, 0.0, -25_000.0],
        ..cfg_1n.clone()
    };

    // Solve TWO intact, valid, document-bound FEM results under the EXACT SAME model revision!
    let fem_1n =
        run_fem_analysis_for_document(&chuck_doc, &chuck_build, &cfg_1n, &ctx).expect("1N solve");
    let fem_25kn = run_fem_analysis_for_document(&chuck_doc, &chuck_build, &cfg_25kn, &ctx)
        .expect("25kN solve");
    assert_eq!(fem_1n.status, FemStatus::Valid);
    assert_eq!(fem_25kn.status, FemStatus::Valid);
    assert_eq!(
        fem_1n.integrity.as_ref().unwrap().model_revision_sha256,
        fem_25kn.integrity.as_ref().unwrap().model_revision_sha256
    );
    assert_ne!(
        fem_1n.integrity.as_ref().unwrap().bc_provenance_sha256,
        fem_25kn.integrity.as_ref().unwrap().bc_provenance_sha256
    );

    // 1. Authoritative scenario load case (25 kN):
    let mut sc = EngineeringScenario {
        structural_fem_load_case: Some(cfg_25kn.clone()),
        ..EngineeringScenario::default()
    };
    let mut graph = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &sc);
    let pol = ValidationPolicy::concept_design();

    // Even when policy.require_verified_fem == false, scenario.structural_fem_load_case requires FEM!
    let dec_missing = graph.evaluate_release(&pol);
    assert!(!dec_missing.release_allowed);
    assert!(dec_missing
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_EVIDENCE_MISSING"));

    // Wrong load (1 N) against expected 25 kN -> REJECTED!
    assert!(
        graph
            .attach_fem_evidence(&chuck_doc, &chuck_build, &fem_1n, &cfg_25kn, 1.5)
            .is_err(),
        "1 N FEM MUST be rejected against 25 kN expected_config"
    );
    // Trying to bypass scenario load case by passing &cfg_1n -> ALSO REJECTED!
    assert!(
        graph
            .attach_fem_evidence(&chuck_doc, &chuck_build, &fem_1n, &cfg_1n, 1.5)
            .is_err(),
        "Caller passing &cfg_1n MUST NOT override authoritative scenario.structural_fem_load_case (25 kN)"
    );

    // Attaching genuine 25 kN solve passes release!
    graph
        .attach_fem_evidence(&chuck_doc, &chuck_build, &fem_25kn, &cfg_25kn, 1.5)
        .expect("attach 25 kN solve");
    let mut pol_fem = ValidationPolicy::concept_design();
    pol_fem.require_verified_fem = true;
    let dec_ok = graph.evaluate_release(&pol_fem);
    assert!(
        dec_ok.release_allowed,
        "25 kN scenario-bound FEM must pass release: {:?}",
        dec_ok.policy_report.violations
    );

    // 2. Swapping two intact document-bound solves (1 N replacing 25 kN) under IDENTICAL model_hash
    //    MUST be caught fail-closed at release via FEM_BC_BINDING_MISMATCH!
    let mut g_swapped = graph.clone();
    g_swapped.artifacts.structural_fem.as_mut().unwrap().result = fem_1n.clone();
    g_swapped.recompute_certificate();
    let dec_swapped = g_swapped.evaluate_release(&pol_fem);
    assert!(!dec_swapped.release_allowed);
    assert!(
        dec_swapped
            .policy_report
            .violations
            .iter()
            .any(|v| v.code == "FEM_BC_BINDING_MISMATCH"),
        "Swapping 1 N solve for 25 kN solve under identical model_hash MUST emit FEM_BC_BINDING_MISMATCH: {:?}",
        dec_swapped.policy_report.violations
    );

    // 3. Stripping authoritative expected BC on the graph MUST fail closed with FEM_BC_BINDING_MISSING!
    let mut g_no_bc = graph.clone();
    g_no_bc.expected_fem_config = None;
    g_no_bc.expected_fem_bc_sha256.clear();
    g_no_bc.recompute_certificate();
    let dec_no_bc = g_no_bc.evaluate_release(&pol_fem);
    assert!(!dec_no_bc.release_allowed);
    assert!(dec_no_bc
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_BC_BINDING_MISSING"));

    // 4. Post-attach BC change via scenario.structural_fem_load_case + refresh_incremental -> STALE + blocked!
    let cfg_35kn = FemConfig {
        force_n: [0.0, 0.0, -35_000.0],
        ..cfg_1n.clone()
    };
    sc.structural_fem_load_case = Some(cfg_35kn.clone());
    let _ = graph.refresh_incremental(&chuck_doc, &chuck_build, &sc);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Stale
    );
    assert!(!graph.release_allowed);
    let dec_sc_changed = graph.evaluate_release(&pol_fem);
    assert!(!dec_sc_changed.release_allowed);
    assert!(dec_sc_changed
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "STALE_EVIDENCE"));
    assert!(dec_sc_changed
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_BC_BINDING_MISMATCH"));

    // 5. Explicit post-attach BC update via set_expected_fem_load_case() marks FEM Stale & blocks until re-solved!
    let sc_plain = EngineeringScenario::default();
    let mut g_explicit = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &sc_plain);
    g_explicit
        .attach_fem_evidence(&chuck_doc, &chuck_build, &fem_25kn, &cfg_25kn, 1.5)
        .expect("attach initial 25 kN");
    assert!(g_explicit.evaluate_release(&pol_fem).release_allowed);

    g_explicit
        .set_expected_fem_load_case(&chuck_doc, &chuck_build, &cfg_35kn)
        .expect("update expected load case to 35 kN");
    assert_eq!(
        g_explicit.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Stale
    );
    assert!(!g_explicit.release_allowed);
    let dec_exp_stale = g_explicit.evaluate_release(&pol_fem);
    assert!(!dec_exp_stale.release_allowed);
    assert!(dec_exp_stale
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_BC_BINDING_MISMATCH"));

    // Re-solving for 35 kN and attaching restores valid release
    let fem_35kn = run_fem_analysis_for_document(&chuck_doc, &chuck_build, &cfg_35kn, &ctx)
        .expect("35 kN solve");
    g_explicit
        .attach_fem_evidence(&chuck_doc, &chuck_build, &fem_35kn, &cfg_35kn, 1.5)
        .expect("attach updated 35 kN solve");
    assert!(g_explicit.evaluate_release(&pol_fem).release_allowed);

    // 6. Unbound exploratory solve remains functional but NEVER release-eligible
    let exp_fem = run_fem_analysis(
        chuck_build.solid.as_ref().unwrap(),
        &chuck_build.mesh,
        &chuck_build.mass_props,
        &cfg_35kn,
    );
    assert_eq!(exp_fem.status, FemStatus::Valid);
    assert!(exp_fem.verify_integrity());
    assert!(g_explicit
        .attach_fem_evidence(&chuck_doc, &chuck_build, &exp_fem, &cfg_35kn, 1.5)
        .is_err());
}

fn percentile_sorted(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let idx = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[idx.min(sorted.len() - 1)]
}

#[test]
fn bench19_apples_to_apples_same_mesh_tet10_vs_calculix_with_r_ge_1_3_and_timings() {
    let doc = build_bench19_doc();
    let out = doc.rebuild(0.25);
    assert!(out.solid.is_some() && !out.geometry_stale);
    let solid = out.solid.as_ref().expect("bench19 solid");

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

    let ctx = JobContext::new();
    let binding = capture_fem_model_binding(&doc, &out).expect("bench19 pre-solve binding");

    // 1. Verify full Schema v3 document-bound solve on Bench19
    let doc_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 12,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [f_tip, 0.0, 0.0],
        ..FemConfig::default()
    };
    let doc_fem =
        run_fem_analysis_for_document(&doc, &out, &doc_cfg, &ctx).expect("bench19 doc-bound solve");
    assert_eq!(doc_fem.status, FemStatus::Valid);
    assert!(doc_fem.verify_integrity());
    assert!(doc_fem
        .verify_model_binding(&binding, &doc_cfg, &out.mesh, Some(&out.tnp_registry))
        .is_ok());

    // 2. True single-pass same-mesh 3-level comparison with effective r12 >= 1.3 and r23 >= 1.3.
    //    Gmsh is executed ONCE per level via `build_discrete_tet10_problem`; BOTH Hainbuch Tet10
    //    and CalculiX C3D10 solve the numerically equivalent discrete problem exported from the
    //    same single-pass mesh, connectivity, fixed DOFs, and RHS (`{:.11e}` `.inp` serialization).
    let target_clmax_levels = [22.0_f64, 9.0_f64, 6.0_f64];
    let repetitions = 5usize;
    let ccx_available = hainbuch_core::tolerance_scan::find_calculix_binary().is_some();

    let tmp_dir =
        std::env::temp_dir().join(format!("hainbuch_bench19_same_mesh_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    if ccx_available {
        std::fs::create_dir_all(&tmp_dir).expect("create same-mesh bench19 temp dir");
    }

    eprintln!(
        "\n=== TRUE APPLES-TO-APPLES SAME-MESH BENCH19 (200x20x20 mm, 42CrMo4 E={e_mpa}, nu={nu}, F=+1000 N +X, Tet10/C3D10, reps={repetitions}) ==="
    );
    eprintln!(
        "Analytical Timoshenko delta = {:.6} mm | CalculiX available = {ccx_available}",
        delta_timoshenko
    );
    eprintln!(
        "| Level | clmax (mm) | Elems | Nodes | DOFs | mesh_sha[..12] | bc_sha[..12] | Mesh (ms) | HB max||u|| | CCX max||u|| | d_u% | HB tip_ux | CCX tip_ux | HB U (mJ) | CCX U (mJ) | d_U% | HB ForceEq | CCX ForceEq | HB med/p95 (ms) | CCX wall med/p95 | CCX int med | CCX proc+IO med |"
    );

    let mut hb_steps = Vec::new();
    let mut ccx_steps = Vec::new();
    let mut elem_counts = Vec::new();

    for (lvl_idx, &clmax_mm) in target_clmax_levels.iter().enumerate() {
        let base_cfg = FemConfig {
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            grid_resolution: 12,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [f_tip, 0.0, 0.0],
            ..FemConfig::default()
        };

        // Single Gmsh invocation for this level!
        let problem = build_discrete_tet10_problem(
            solid,
            &out.mesh,
            &out.mass_props,
            &base_cfg,
            Some(&out.tnp_registry),
            Some(clmax_mm),
            &ctx,
        )
        .expect("single-pass DiscreteTet10Problem build");

        let num_elems = problem.tets.len();
        let num_nodes = problem.node_coords.len();
        let num_dofs = num_nodes * 3;
        elem_counts.push(num_elems);

        // Exact identical +X tip volume-node probe set (Y = 200 mm) shared by BOTH solvers
        let tip_vol_nodes: Vec<usize> = problem
            .node_coords
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[1] - l_mm).abs() < 1e-3)
            .map(|(i, _)| i)
            .collect();
        assert!(
            !tip_vol_nodes.is_empty(),
            "No tip volume nodes found at Y=200 mm"
        );

        // Repeat Hainbuch Tet10 solve `repetitions` times on the exact same pre-built DiscreteTet10Problem
        let mut hb_solve_times = Vec::with_capacity(repetitions);
        let mut hb_sol_opt = None;
        for _ in 0..repetitions {
            let sol = solve_discrete_tet10_problem(&problem, &out.mesh, &ctx)
                .expect("solve discrete Tet10");
            assert_eq!(sol.volume_mesh_sha256, problem.volume_mesh_sha256);
            assert_eq!(sol.discrete_bc_sha256, problem.discrete_bc_sha256);
            hb_solve_times.push(sol.result.solve_ms);
            hb_sol_opt = Some(sol);
        }
        hb_solve_times.sort_by(|a, b| a.total_cmp(b));
        let hb_med_ms = percentile_sorted(&hb_solve_times, 0.50);
        let hb_p95_ms = percentile_sorted(&hb_solve_times, 0.95);
        let hb_sol = hb_sol_opt.expect("hb solution");
        assert!(hb_sol.result.equilibrium_error_rel < 1e-4);
        assert!(hb_sol.result.moment_equilibrium_error_rel < 1e-4);

        let hb_max_u = hb_sol.result.max_displacement_mm;
        let hb_tip_mean_ux = tip_vol_nodes
            .iter()
            .map(|&nid| hb_sol.nodal_displacements_mm[nid][0])
            .sum::<f64>()
            / (tip_vol_nodes.len() as f64);
        let hb_tip_max_ux = tip_vol_nodes
            .iter()
            .map(|&nid| hb_sol.nodal_displacements_mm[nid][0])
            .fold(f64::NEG_INFINITY, f64::max);
        // Exact Clapeyron strain energy U = 0.5 * rhs^T * u (computed identically for both solvers!)
        let hb_energy_mj = 0.5
            * (0..num_nodes)
                .map(|nid| {
                    let u = hb_sol.nodal_displacements_mm[nid];
                    problem.rhs[3 * nid] * u[0]
                        + problem.rhs[3 * nid + 1] * u[1]
                        + problem.rhs[3 * nid + 2] * u[2]
                })
                .sum::<f64>()
                .abs();

        let h_eff = (out.mass_props.volume_mm3 / (num_elems as f64)).cbrt();
        hb_steps.push(AdaptiveConvergenceStep {
            grid_resolution: lvl_idx + 1,
            num_elements: num_elems,
            num_dofs,
            characteristic_h_mm: Some(h_eff),
            max_displacement_mm: hb_max_u,
            strain_energy_mj: hb_energy_mj,
            max_von_mises_mpa: hb_sol.result.max_von_mises_mpa,
            probe_von_mises_mpa: Vec::new(),
            disp_delta_pct: None,
            energy_delta_pct: None,
            stress_delta_pct: None,
            equilibrium_error_rel: hb_sol.result.equilibrium_error_rel,
            elapsed_ms: problem.meshing_ms + hb_med_ms,
        });

        if ccx_available {
            use std::time::Instant;

            // Export EXACT DiscreteTet10Problem to CalculiX C3D10 .inp (ZERO second Gmsh call!)
            let t_export = Instant::now();
            let inp_src =
                export_discrete_tet10_to_calculix_inp(&problem).expect("export C3D10 .inp");
            assert!(inp_src.contains(&problem.volume_mesh_sha256));
            assert!(inp_src.contains(&problem.discrete_bc_sha256));
            let inp_path = tmp_dir.join(format!("bench19_same_l{}.inp", lvl_idx + 1));
            std::fs::write(&inp_path, inp_src.as_bytes()).expect("write same-mesh .inp");
            let export_write_ms = t_export.elapsed().as_secs_f64() * 1000.0;

            let mut ccx_wall_times = Vec::with_capacity(repetitions);
            let mut ccx_int_times = Vec::with_capacity(repetitions);
            let mut ccx_overhead_times = Vec::with_capacity(repetitions);
            let mut ccx_disp_map_opt = None;
            let mut ccx_rf_opt = None;

            for _ in 0..repetitions {
                let t_wall = Instant::now();
                let ccx = hainbuch_core::tolerance_scan::run_calculix_solver(&inp_path, 60)
                    .expect("run live ccx same-mesh");
                let wall_ms = t_wall.elapsed().as_secs_f64() * 1000.0;
                assert!(
                    ccx.converged && ccx.exit_code == 0,
                    "ccx failed on same-mesh L{}: exit={}, tail={}",
                    lvl_idx + 1,
                    ccx.exit_code,
                    ccx.stdout_tail
                );

                let t_parse = Instant::now();
                let frd_path = inp_path.with_extension("frd");
                let dat_path = inp_path.with_extension("dat");
                let frd_txt = std::fs::read_to_string(&frd_path).expect("read same-mesh .frd");
                let dat_txt = std::fs::read_to_string(&dat_path).expect("read same-mesh .dat");
                let disp_map =
                    hainbuch_core::tolerance_scan::parse_calculix_frd_nodal_displacements(&frd_txt);
                let rf_opt = hainbuch_core::tolerance_scan::parse_calculix_dat_total_reaction_force(
                    &dat_txt,
                );
                let parse_ms = t_parse.elapsed().as_secs_f64() * 1000.0;

                let internal_ms =
                    hainbuch_core::tolerance_scan::parse_calculix_stdout_total_time_s(
                        &ccx.stdout_tail,
                    )
                    .map(|s| s * 1000.0)
                    .unwrap_or(wall_ms);
                let proc_io_overhead_ms =
                    (wall_ms - internal_ms).max(0.0) + export_write_ms + parse_ms;

                ccx_wall_times.push(wall_ms);
                ccx_int_times.push(internal_ms);
                ccx_overhead_times.push(proc_io_overhead_ms);
                ccx_disp_map_opt = Some(disp_map);
                ccx_rf_opt = rf_opt;
            }
            ccx_wall_times.sort_by(|a, b| a.total_cmp(b));
            ccx_int_times.sort_by(|a, b| a.total_cmp(b));
            ccx_overhead_times.sort_by(|a, b| a.total_cmp(b));

            let ccx_wall_med = percentile_sorted(&ccx_wall_times, 0.50);
            let ccx_wall_p95 = percentile_sorted(&ccx_wall_times, 0.95);
            let ccx_int_med = percentile_sorted(&ccx_int_times, 0.50);
            let ccx_ovh_med = percentile_sorted(&ccx_overhead_times, 0.50);

            let ccx_disp_map = ccx_disp_map_opt.expect("ccx nodal displacements");
            assert_eq!(
                ccx_disp_map.len(),
                num_nodes,
                "CalculiX .frd nodal count MUST match DiscreteTet10Problem node count 1:1"
            );

            // Compute identical metrics over the EXACT SAME volume nodes!
            let mut ccx_max_u = 0.0_f64;
            let mut max_nodal_diff_mm = 0.0_f64;
            let mut ccx_energy_sum = 0.0_f64;
            for nid in 0..num_nodes {
                let u_ccx = ccx_disp_map
                    .get(&(nid + 1))
                    .copied()
                    .expect("missing node in ccx .frd");
                let d = (u_ccx[0].powi(2) + u_ccx[1].powi(2) + u_ccx[2].powi(2)).sqrt();
                if d > ccx_max_u {
                    ccx_max_u = d;
                }
                let u_hb = hb_sol.nodal_displacements_mm[nid];
                let diff = ((u_hb[0] - u_ccx[0]).powi(2)
                    + (u_hb[1] - u_ccx[1]).powi(2)
                    + (u_hb[2] - u_ccx[2]).powi(2))
                .sqrt();
                if diff > max_nodal_diff_mm {
                    max_nodal_diff_mm = diff;
                }
                ccx_energy_sum += problem.rhs[3 * nid] * u_ccx[0]
                    + problem.rhs[3 * nid + 1] * u_ccx[1]
                    + problem.rhs[3 * nid + 2] * u_ccx[2];
            }
            let ccx_energy_mj = 0.5 * ccx_energy_sum.abs();
            let ccx_tip_mean_ux = tip_vol_nodes
                .iter()
                .map(|&nid| ccx_disp_map[&(nid + 1)][0])
                .sum::<f64>()
                / (tip_vol_nodes.len() as f64);
            let ccx_tip_max_ux = tip_vol_nodes
                .iter()
                .map(|&nid| ccx_disp_map[&(nid + 1)][0])
                .fold(f64::NEG_INFINITY, f64::max);

            let rf_ccx = ccx_rf_opt.expect("CalculiX .dat total reaction force RF");
            let ccx_force_eq =
                ((rf_ccx[0] + f_tip).powi(2) + rf_ccx[1].powi(2) + rf_ccx[2].powi(2)).sqrt()
                    / f_tip;

            let du_pct = (hb_max_u - ccx_max_u) / ccx_max_u * 100.0;
            let dtip_pct = (hb_tip_mean_ux - ccx_tip_mean_ux) / ccx_tip_mean_ux * 100.0;
            let denergy_pct = (hb_energy_mj - ccx_energy_mj) / ccx_energy_mj * 100.0;

            eprintln!(
                "| L{} | {:>10.1} | {:>5} | {:>5} | {:>5} | {} | {} | {:>9.2} | {:>11.6} | {:>12.6} | {:>+6.4} | {:>9.6} | {:>10.6} | {:>9.4} | {:>10.4} | {:>+6.4} | {:.2e} | {:.2e} | {:>6.2}/{:<6.2} | {:>7.2}/{:<7.2} | {:>11.2} | {:>15.2} |",
                lvl_idx + 1,
                clmax_mm,
                num_elems,
                num_nodes,
                num_dofs,
                &problem.volume_mesh_sha256[..12],
                &problem.discrete_bc_sha256[..12],
                problem.meshing_ms,
                hb_max_u,
                ccx_max_u,
                du_pct,
                hb_tip_mean_ux,
                ccx_tip_mean_ux,
                hb_energy_mj,
                ccx_energy_mj,
                denergy_pct,
                hb_sol.result.equilibrium_error_rel,
                ccx_force_eq,
                hb_med_ms,
                hb_p95_ms,
                ccx_wall_med,
                ccx_wall_p95,
                ccx_int_med,
                ccx_ovh_med,
            );
            eprintln!(
                "   -> L{} details: tip_max_ux HB={:.6} vs CCX={:.6} (d_tip_mean={:+.5}%), max_nodal_diff={:.3e} mm, HB_RF=[{:.3},{:.3},{:.3}] N, CCX_RF=[{:.3},{:.3},{:.3}] N, err_vs_Timoshenko HB={:+.3}% / CCX={:+.3}%",
                lvl_idx + 1,
                hb_tip_max_ux,
                ccx_tip_max_ux,
                dtip_pct,
                max_nodal_diff_mm,
                hb_sol.result.reaction_force_n[0],
                hb_sol.result.reaction_force_n[1],
                hb_sol.result.reaction_force_n[2],
                rf_ccx[0],
                rf_ccx[1],
                rf_ccx[2],
                (hb_tip_mean_ux - delta_timoshenko) / delta_timoshenko * 100.0,
                (ccx_tip_mean_ux - delta_timoshenko) / delta_timoshenko * 100.0,
            );

            // True same-mesh apples-to-apples agreement MUST be ultra-tight (< 0.05%)!
            assert!(
                du_pct.abs() < 0.05 && dtip_pct.abs() < 0.05 && denergy_pct.abs() < 0.05,
                "Same-mesh Hainbuch vs CalculiX discrepancy on L{} exceeded 0.05%: d_u={du_pct:+.5}%, d_tip={dtip_pct:+.5}%, d_U={denergy_pct:+.5}%",
                lvl_idx + 1
            );
            assert!(
                ccx_force_eq < 1e-4,
                "CalculiX force equilibrium residual too high on L{}: {ccx_force_eq:.3e}",
                lvl_idx + 1
            );

            ccx_steps.push(AdaptiveConvergenceStep {
                grid_resolution: lvl_idx + 1,
                num_elements: num_elems,
                num_dofs,
                characteristic_h_mm: Some(h_eff),
                max_displacement_mm: ccx_max_u,
                strain_energy_mj: ccx_energy_mj,
                max_von_mises_mpa: 0.0,
                probe_von_mises_mpa: Vec::new(),
                disp_delta_pct: None,
                energy_delta_pct: None,
                stress_delta_pct: None,
                equilibrium_error_rel: ccx_force_eq,
                elapsed_ms: problem.meshing_ms + ccx_wall_med,
            });
        } else {
            eprintln!(
                "| L{} | {:>10.1} | {:>5} | {:>5} | {:>5} | {} | {} | {:>9.2} | {:>11.6} | nicht gemess |   n/a  | {:>9.6} |  nicht gem | {:>9.4} |  nicht gem |   n/a  | {:.2e} |    n/a   | {:>6.2}/{:<6.2} |       n/a       |     n/a     |       n/a       |",
                lvl_idx + 1,
                clmax_mm,
                num_elems,
                num_nodes,
                num_dofs,
                &problem.volume_mesh_sha256[..12],
                &problem.discrete_bc_sha256[..12],
                problem.meshing_ms,
                hb_max_u,
                hb_tip_mean_ux,
                hb_energy_mj,
                hb_sol.result.equilibrium_error_rel,
                hb_med_ms,
                hb_p95_ms,
            );
        }
    }

    // Verify effective cube-root 3D refinement ratios r12 >= 1.3 AND r23 >= 1.3!
    let r12 = (elem_counts[1] as f64 / elem_counts[0] as f64).cbrt();
    let r23 = (elem_counts[2] as f64 / elem_counts[1] as f64).cbrt();
    eprintln!(
        "Effective 3D mesh refinement ratios: N = {:?} -> r12 = {:.4}, r23 = {:.4}",
        elem_counts, r12, r23
    );
    assert!(
        r12 >= 1.3 && r23 >= 1.3,
        "Refinement ratios must satisfy ASME V&V 20 recommendation r >= 1.3 (got r12={r12:.3}, r23={r23:.3}, N={:?})",
        elem_counts
    );

    let gci_hb = compute_richardson_gci(&hb_steps, FemMesherKind::ConformalTet10Gmsh)
        .expect("3-level Hainbuch Richardson GCI");
    eprintln!(
        "Hainbuch Same-Mesh GCI (honest, no physical-validation claim): {:?}",
        gci_hb
    );
    assert!(
        gci_hb.monotonic_convergence
            && matches!(
                gci_hb.disp_status,
                GciConvergenceStatus::AsymptoticMonotonic
                    | GciConvergenceStatus::NonAsymptoticMonotonic
            )
            && gci_hb.gci_disp_fine_pct < 2.0,
        "Hainbuch same-mesh 3-level Tet10 GCI must converge monotonically (< 2%): {:?}",
        gci_hb
    );

    if ccx_available {
        let gci_ccx = compute_richardson_gci(&ccx_steps, FemMesherKind::ConformalTet10Gmsh)
            .expect("3-level CalculiX Richardson GCI");
        eprintln!(
            "CalculiX Same-Mesh GCI (honest, no physical-validation claim): {:?}",
            gci_ccx
        );
        assert!(
            (gci_hb.gci_disp_fine_pct - gci_ccx.gci_disp_fine_pct).abs() < 0.05,
            "Same-mesh GCI must closely agree between Hainbuch ({:.4}%) and CalculiX ({:.4}%)",
            gci_hb.gci_disp_fine_pct,
            gci_ccx.gci_disp_fine_pct
        );
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    // Verify 3-pillar summary explicitly reports externally_physically_validated == false
    let pillars = doc_fem.verification_pillars(
        Some((&binding, &doc_cfg, &out.mesh, Some(&out.tnp_registry))),
        Some(&gci_hb),
    );
    assert!(pillars.integrity_verified);
    assert!(pillars.model_binding_verified);
    assert!(pillars.numerical_equilibrium_verified);
    assert_eq!(pillars.discretization_gci_verified, Some(true));
    assert!(!pillars.externally_physically_validated);
}
