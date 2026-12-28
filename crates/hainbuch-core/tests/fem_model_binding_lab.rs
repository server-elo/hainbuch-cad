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
    certify_tet10_jacobian, certify_tet10_mesh, compute_brep_solid_fingerprint_v3,
    compute_discrete_bc_fingerprint_v3, compute_fem_bc_provenance_fingerprint_v2,
    compute_fem_geometry_fingerprint_v2, compute_fem_material_fingerprint_v2,
    compute_fem_tnp_registry_fingerprint_v2, compute_richardson_gci,
    compute_volume_mesh_fingerprint_v3, export_discrete_tet10_to_calculix_inp,
    export_discrete_tet10_to_gmsh_msh2, export_tet10_mesh_to_gmsh_msh2, find_gmsh_binary,
    run_adaptive_mesh_convergence, run_fem_analysis, run_fem_analysis_for_document,
    run_fem_analysis_on_snapshot, run_fem_analysis_with_tnp, run_modal_analysis_for_document,
    solve_discrete_tet10_problem, tet10_cubic_bernstein_coeffs, AdaptiveConvergenceConfig,
    AdaptiveConvergenceStep, BoundarySide, FemConfig, FemIntegrityCertificate, FemMesherKind,
    FemSolveSnapshot, FemStatus, GciConvergenceStatus, ModalFemConfig, Tet10JacobianCert,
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
        provenance_trust: None,
        tet10_jacobian_cert: None,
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

fn evaluate_ccx_requirement(
    test_name: &str,
    require_ccx: bool,
    found: Option<std::path::PathBuf>,
) -> Result<Option<std::path::PathBuf>, String> {
    match found {
        Some(path) => Ok(Some(path)),
        None if require_ccx => Err(format!(
            "HAINBUCH_REQUIRE_CCX=1 set, but CalculiX (ccx) binary not found! ({test_name} cannot skip independent solver verification)"
        )),
        None => Ok(None),
    }
}

fn resolve_ccx_for_lab_test(test_name: &str) -> Option<std::path::PathBuf> {
    let require_ccx = std::env::var("HAINBUCH_REQUIRE_CCX").as_deref() == Ok("1");
    let found = hainbuch_core::tolerance_scan::find_calculix_binary();
    match evaluate_ccx_requirement(test_name, require_ccx, found) {
        Ok(Some(path)) => Some(path),
        Ok(None) => {
            eprintln!(
                "[SKIPPED_OPTIONAL_CCX] {test_name}: CalculiX (ccx) binary not found; live CalculiX comparison NOT executed (set HAINBUCH_REQUIRE_CCX=1 to require)."
            );
            None
        }
        Err(msg) => panic!("{msg}"),
    }
}

fn current_process_rss_kib() -> Option<u64> {
    #[cfg(unix)]
    {
        let pid = std::process::id().to_string();
        let out = std::process::Command::new("ps")
            .args(["-o", "rss=", "-p", &pid])
            .output()
            .ok()?;
        if !out.status.success() {
            return None;
        }
        let s = String::from_utf8_lossy(&out.stdout);
        s.trim().parse::<u64>().ok()
    }
    #[cfg(not(unix))]
    {
        None
    }
}

#[test]
fn ccx_require_env_gate_fails_closed_when_required_and_marks_optional_skip() {
    let err = evaluate_ccx_requirement("unit_gate_test", true, None)
        .expect_err("HAINBUCH_REQUIRE_CCX=1 with missing binary MUST fail closed");
    assert!(err.contains("HAINBUCH_REQUIRE_CCX=1"));
    assert!(err.contains("not found"));

    let skipped = evaluate_ccx_requirement("unit_gate_test", false, None)
        .expect("optional mode without ccx returns Ok(None)");
    assert!(skipped.is_none());

    let present = evaluate_ccx_requirement(
        "unit_gate_test",
        true,
        Some(std::path::PathBuf::from("/opt/homebrew/bin/ccx_2.23")),
    )
    .expect("present binary passes even when required");
    assert_eq!(
        present.as_deref(),
        Some(std::path::Path::new("/opt/homebrew/bin/ccx_2.23"))
    );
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
    let ccx_bin = resolve_ccx_for_lab_test(
        "bench19_apples_to_apples_same_mesh_tet10_vs_calculix_with_r_ge_1_3_and_timings",
    );
    let ccx_available = ccx_bin.is_some();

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
        let rss_before_kib = current_process_rss_kib().unwrap_or(0);
        let mut hb_solve_times = Vec::with_capacity(repetitions);
        let mut hb_sol_opt = None;
        let mut rss_peak_kib = rss_before_kib;
        for _ in 0..repetitions {
            let sol = solve_discrete_tet10_problem(&problem, &out.mesh, &ctx)
                .expect("solve discrete Tet10");
            assert_eq!(sol.volume_mesh_sha256, problem.volume_mesh_sha256);
            assert_eq!(sol.discrete_bc_sha256, problem.discrete_bc_sha256);
            hb_solve_times.push(sol.result.solve_ms);
            if let Some(rss_now) = current_process_rss_kib() {
                rss_peak_kib = rss_peak_kib.max(rss_now);
            }
            hb_sol_opt = Some(sol);
        }
        let rss_delta_mib = (rss_peak_kib.saturating_sub(rss_before_kib)) as f64 / 1024.0;
        hb_solve_times.sort_by(|a, b| a.total_cmp(b));
        let hb_med_ms = percentile_sorted(&hb_solve_times, 0.50);
        let hb_p95_ms = percentile_sorted(&hb_solve_times, 0.95);
        let hb_sol = hb_sol_opt.expect("hb solution");
        assert!(hb_sol.result.equilibrium_error_rel < 1e-4);
        assert!(hb_sol.result.moment_equilibrium_error_rel < 1e-4);
        assert!(
            hb_sol.solver_stats.relative_residual.is_finite()
                && hb_sol.solver_stats.relative_residual <= 1e-10,
            "Linear residual on Bench19 L{} exceeded 1e-10: {:.3e}",
            lvl_idx + 1,
            hb_sol.solver_stats.relative_residual
        );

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
                "   -> L{} details: solver={} (threads={}, iters={}, lin_res={:.2e}, nnzL={}, fac_mem={:.1} MiB, asm={:.2}ms/lin={:.2}ms/post={:.2}ms), MomentEq={:.2e}, RSS_delta={:+.2} MiB (peak={:.1} MiB), tip_max_ux HB={:.6} vs CCX={:.6} (d_tip_mean={:+.5}%), max_nodal_diff={:.3e} mm ({:.5}%), HB_RF=[{:.3},{:.3},{:.3}] N, CCX_RF=[{:.3},{:.3},{:.3}] N, err_vs_Timoshenko HB={:+.3}% / CCX={:+.3}%",
                lvl_idx + 1,
                hb_sol.solver_stats.solver_name,
                hb_sol.solver_stats.threads,
                hb_sol.result.cg_iterations,
                hb_sol.solver_stats.relative_residual,
                hb_sol.solver_stats.nnz_l,
                hb_sol.solver_stats.factor_memory_bytes as f64 / (1024.0 * 1024.0),
                hb_sol.solver_stats.assembly_ms,
                hb_sol.solver_stats.linear_solve_ms,
                hb_sol.solver_stats.post_ms,
                hb_sol.result.moment_equilibrium_error_rel,
                rss_delta_mib,
                rss_peak_kib as f64 / 1024.0,
                hb_tip_max_ux,
                ccx_tip_max_ux,
                dtip_pct,
                max_nodal_diff_mm,
                max_nodal_diff_mm / ccx_max_u.max(1e-12) * 100.0,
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

#[test]
fn hainbuch_spannflansch_dn110_same_mesh_tet10_gt_3600_dofs_vs_calculix() {
    use std::time::Instant;

    let mut doc = PartDocument::sample_hainbuch_flange();
    // Standard FEA defeaturing: suppress the cosmetic R1.0 mm all-edge fillet so Gmsh produces a
    // clean quadratic Tet10 volume mesh in the 5k-15k DOF range with zero inverted curved elements,
    // while retaining the full stepped Ø110/Ø64 flange, asymmetric keyway slot, Ø34 central bore,
    // and 6x M10 bolt circle.
    if let Some(last) = doc.features.last_mut() {
        if matches!(last.kind, FeatureKind::Fillet { .. }) {
            last.suppressed = true;
        }
    }
    let out = doc.rebuild(0.25);
    assert!(out.solid.is_some() && !out.geometry_stale);
    let solid = out
        .solid
        .as_ref()
        .expect("Hainbuch_Spannflansch_DN110 solid");
    let ctx = JobContext::new();

    // Realistic combined radial + axial load on clamping hub nose (TopY) with spindle flange fixed (BottomY)
    let applied_force_n = [4_000.0_f64, -6_000.0_f64, 2_000.0_f64];
    let applied_norm =
        (applied_force_n[0].powi(2) + applied_force_n[1].powi(2) + applied_force_n[2].powi(2))
            .sqrt();
    let cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 12,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: applied_force_n,
        ..FemConfig::default()
    };

    // Single-pass Gmsh Tet10 mesh targeting realistic 3D flange > 3,600 DOFs (5k-15k DOFs)
    let clmax_mm = 12.0_f64;
    let problem = build_discrete_tet10_problem(
        solid,
        &out.mesh,
        &out.mass_props,
        &cfg,
        Some(&out.tnp_registry),
        Some(clmax_mm),
        &ctx,
    )
    .expect("single-pass DiscreteTet10Problem build for Hainbuch_Spannflansch_DN110");

    let num_elems = problem.tets.len();
    let num_nodes = problem.node_coords.len();
    let num_dofs = num_nodes * 3;
    assert!(
        num_dofs > 3_600,
        "Realistic Hainbuch_Spannflansch_DN110 benchmark MUST exceed 3,600 DOFs (got {num_dofs})"
    );

    let ccx_bin = resolve_ccx_for_lab_test(
        "hainbuch_spannflansch_dn110_same_mesh_tet10_gt_3600_dofs_vs_calculix",
    );
    let repetitions = 3usize;

    let rss_before_kib = current_process_rss_kib().unwrap_or(0);
    let mut rss_peak_kib = rss_before_kib;
    let mut hb_solve_times = Vec::with_capacity(repetitions);
    let mut hb_sol_opt = None;
    for _ in 0..repetitions {
        let sol = solve_discrete_tet10_problem(&problem, &out.mesh, &ctx)
            .expect("solve Hainbuch_Spannflansch_DN110 Tet10");
        assert_eq!(sol.volume_mesh_sha256, problem.volume_mesh_sha256);
        assert_eq!(sol.discrete_bc_sha256, problem.discrete_bc_sha256);
        hb_solve_times.push(sol.result.solve_ms);
        if let Some(rss_now) = current_process_rss_kib() {
            rss_peak_kib = rss_peak_kib.max(rss_now);
        }
        hb_sol_opt = Some(sol);
    }
    let rss_delta_mib = (rss_peak_kib.saturating_sub(rss_before_kib)) as f64 / 1024.0;
    hb_solve_times.sort_by(|a, b| a.total_cmp(b));
    let hb_med_ms = percentile_sorted(&hb_solve_times, 0.50);
    let hb_p95_ms = percentile_sorted(&hb_solve_times, 0.95);
    let hb_sol = hb_sol_opt.expect("hb flange solution");

    assert_eq!(hb_sol.result.status, FemStatus::Valid);
    assert!(hb_sol.result.equilibrium_error_rel < 1e-4);
    assert!(hb_sol.result.moment_equilibrium_error_rel < 1e-4);
    assert!(
        hb_sol.solver_stats.relative_residual.is_finite()
            && hb_sol.solver_stats.relative_residual <= 1e-10,
        "Flange linear residual exceeded 1e-10: {:.3e}",
        hb_sol.solver_stats.relative_residual
    );

    // Also verify graceful memory-budget-capped fallback to FlatCSR-IC0-PCG on the exact same
    // 24k-DOF realistic Hainbuch part when direct factor budget is tightened!
    let capped_ctx = ctx.with_resource_limits(None, Some(8 * 1024 * 1024));
    let hb_pcg_sol = solve_discrete_tet10_problem(&problem, &out.mesh, &capped_ctx)
        .expect("budget-capped FlatCSR-IC0-PCG fallback solve on Hainbuch_Spannflansch_DN110");
    assert!(
        hb_pcg_sol.solver_stats.solver_name.contains("PCG"),
        "Tight 8 MiB budget must route to Flat-CSR PCG fallback, got {}",
        hb_pcg_sol.solver_stats.solver_name
    );
    assert!(
        hb_pcg_sol.solver_stats.relative_residual <= 1e-10,
        "PCG fallback residual exceeded 1e-10: {:.3e}",
        hb_pcg_sol.solver_stats.relative_residual
    );
    let max_direct_vs_pcg_mm = hb_sol
        .nodal_displacements_mm
        .iter()
        .zip(&hb_pcg_sol.nodal_displacements_mm)
        .map(|(a, b)| {
            ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
        })
        .fold(0.0_f64, f64::max);
    assert!(
        max_direct_vs_pcg_mm < 1e-9,
        "Direct vs PCG fallback displacement diff too large: {max_direct_vs_pcg_mm:.3e} mm"
    );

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

    eprintln!(
        "\n=== REALISTIC HAINBUCH PART > 3,600 DOFs: Hainbuch_Spannflansch_DN110 (clmax={clmax_mm:.1} mm, F={applied_force_n:?} N, reps={repetitions}) ==="
    );
    eprintln!(
        "Mesh: {num_elems} Tet10 elems | {num_nodes} nodes | {num_dofs} DOFs | mesh_sha={} | bc_sha={} | Gmsh={:.2} ms",
        &problem.volume_mesh_sha256[..12],
        &problem.discrete_bc_sha256[..12],
        problem.meshing_ms
    );
    eprintln!(
        "Hainbuch Direct: solver={} (threads={}, iters={}, lin_res={:.2e}, nnzL={}, fac_mem={:.1} MiB, asm={:.2}ms/lin={:.2}ms/post={:.2}ms) | med={hb_med_ms:.2} ms | p95={hb_p95_ms:.2} ms | max||u||={:.6} mm | U={hb_energy_mj:.6} mJ | ForceEq={:.2e} | MomentEq={:.2e} | RSS_delta={:+.2} MiB (peak={:.1} MiB)",
        hb_sol.solver_stats.solver_name,
        hb_sol.solver_stats.threads,
        hb_sol.result.cg_iterations,
        hb_sol.solver_stats.relative_residual,
        hb_sol.solver_stats.nnz_l,
        hb_sol.solver_stats.factor_memory_bytes as f64 / (1024.0 * 1024.0),
        hb_sol.solver_stats.assembly_ms,
        hb_sol.solver_stats.linear_solve_ms,
        hb_sol.solver_stats.post_ms,
        hb_sol.result.max_displacement_mm,
        hb_sol.result.equilibrium_error_rel,
        hb_sol.result.moment_equilibrium_error_rel,
        rss_delta_mib,
        rss_peak_kib as f64 / 1024.0
    );
    eprintln!(
        "Hainbuch Budget-Capped Fallback: solver={} (iters={}, lin_res={:.2e}, solve_ms={:.2} ms, lin_ms={:.2} ms, mem={:.1} MiB, max_diff_vs_direct={max_direct_vs_pcg_mm:.2e} mm)",
        hb_pcg_sol.solver_stats.solver_name,
        hb_pcg_sol.solver_stats.iterations,
        hb_pcg_sol.solver_stats.relative_residual,
        hb_pcg_sol.result.solve_ms,
        hb_pcg_sol.solver_stats.linear_solve_ms,
        hb_pcg_sol.solver_stats.factor_memory_bytes as f64 / (1024.0 * 1024.0),
    );

    if let Some(_ccx_path) = ccx_bin {
        let tmp_dir =
            std::env::temp_dir().join(format!("hainbuch_flange_same_mesh_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).expect("create flange temp dir");

        let t_export = Instant::now();
        let inp_src =
            export_discrete_tet10_to_calculix_inp(&problem).expect("export flange C3D10 .inp");
        assert!(inp_src.contains(&problem.volume_mesh_sha256));
        assert!(inp_src.contains(&problem.discrete_bc_sha256));
        let inp_path = tmp_dir.join("spannflansch_dn110_same.inp");
        std::fs::write(&inp_path, inp_src.as_bytes()).expect("write flange .inp");
        let export_write_ms = t_export.elapsed().as_secs_f64() * 1000.0;

        let mut ccx_wall_times = Vec::with_capacity(repetitions);
        let mut ccx_int_times = Vec::with_capacity(repetitions);
        let mut ccx_overhead_times = Vec::with_capacity(repetitions);
        let mut ccx_disp_map_opt = None;
        let mut ccx_rf_opt = None;

        for _ in 0..repetitions {
            let t_wall = Instant::now();
            let ccx = hainbuch_core::tolerance_scan::run_calculix_solver(&inp_path, 120)
                .expect("run live ccx on Hainbuch_Spannflansch_DN110");
            let wall_ms = t_wall.elapsed().as_secs_f64() * 1000.0;
            assert!(
                ccx.converged && ccx.exit_code == 0,
                "ccx failed on Hainbuch_Spannflansch_DN110: exit={}, tail={}",
                ccx.exit_code,
                ccx.stdout_tail
            );

            let t_parse = Instant::now();
            let frd_txt =
                std::fs::read_to_string(inp_path.with_extension("frd")).expect("read flange .frd");
            let dat_txt =
                std::fs::read_to_string(inp_path.with_extension("dat")).expect("read flange .dat");
            let disp_map =
                hainbuch_core::tolerance_scan::parse_calculix_frd_nodal_displacements(&frd_txt);
            let rf_opt =
                hainbuch_core::tolerance_scan::parse_calculix_dat_total_reaction_force(&dat_txt);
            let parse_ms = t_parse.elapsed().as_secs_f64() * 1000.0;

            let internal_ms =
                hainbuch_core::tolerance_scan::parse_calculix_stdout_total_time_s(&ccx.stdout_tail)
                    .map(|s| s * 1000.0)
                    .unwrap_or(wall_ms);
            let proc_io_overhead_ms = (wall_ms - internal_ms).max(0.0) + export_write_ms + parse_ms;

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

        let ccx_disp_map = ccx_disp_map_opt.expect("ccx flange disp");
        assert_eq!(ccx_disp_map.len(), num_nodes);

        let mut ccx_max_u = 0.0_f64;
        let mut max_nodal_diff_mm = 0.0_f64;
        let mut ccx_energy_sum = 0.0_f64;
        for nid in 0..num_nodes {
            let u_ccx = ccx_disp_map
                .get(&(nid + 1))
                .copied()
                .expect("missing flange node in ccx .frd");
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
        let rf_ccx = ccx_rf_opt.expect("ccx flange total RF");
        let ccx_force_eq = ((rf_ccx[0] + applied_force_n[0]).powi(2)
            + (rf_ccx[1] + applied_force_n[1]).powi(2)
            + (rf_ccx[2] + applied_force_n[2]).powi(2))
        .sqrt()
            / applied_norm;

        let du_pct = (hb_sol.result.max_displacement_mm - ccx_max_u) / ccx_max_u * 100.0;
        let denergy_pct = (hb_energy_mj - ccx_energy_mj) / ccx_energy_mj * 100.0;
        let max_nodal_diff_pct = max_nodal_diff_mm / ccx_max_u.max(1e-12) * 100.0;

        eprintln!(
            "CalculiX: wall med={ccx_wall_med:.2} ms (p95={ccx_wall_p95:.2} ms) | int med={ccx_int_med:.2} ms | proc+IO={ccx_ovh_med:.2} ms | max||u||={ccx_max_u:.6} mm | U={ccx_energy_mj:.6} mJ | ForceEq={ccx_force_eq:.2e}"
        );
        eprintln!(
            "Delta HB vs CCX: d_u={du_pct:+.5}% | max_nodal_diff={max_nodal_diff_mm:.3e} mm ({max_nodal_diff_pct:.5}%) | d_U={denergy_pct:+.5}% | HB_RF={:?} | CCX_RF={:?}",
            hb_sol.result.reaction_force_n, rf_ccx
        );

        assert!(
            du_pct.abs() < 0.05 && denergy_pct.abs() < 0.05 && max_nodal_diff_pct < 0.05,
            "Same-mesh Hainbuch_Spannflansch_DN110 vs CalculiX discrepancy exceeded 0.05%: d_u={du_pct:+.5}%, max_nodal={max_nodal_diff_pct:.5}%, d_U={denergy_pct:+.5}%"
        );
        assert!(
            ccx_force_eq < 1e-4,
            "CalculiX force equilibrium residual too high on flange: {ccx_force_eq:.3e}"
        );

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }
}

#[test]
fn bench_candidate_solver_architectures_gt_3600_dofs() {
    use hainbuch_core::fem::assemble_discrete_tet10_linear_system;
    use hainbuch_core::fem_direct::{
        solve_flat_pcg_with_preconditioner, solve_sparse_cholesky_supernodal_spd,
        PcgPreconditionerKind, SupernodalCholeskyFactor, DEFAULT_SUPERNODAL_DIRECT_MAX_BYTES,
    };
    use std::time::Instant;

    let ctx = JobContext::new();
    let beam_doc = build_bench19_doc();
    let beam_out = beam_doc.rebuild(0.25);
    let beam_solid = beam_out.solid.as_ref().expect("beam solid");
    let beam_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 12,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [1_000.0, 0.0, 0.0],
        ..FemConfig::default()
    };

    let mut flange_doc = PartDocument::sample_hainbuch_flange();
    if let Some(last) = flange_doc.features.last_mut() {
        if matches!(last.kind, FeatureKind::Fillet { .. }) {
            last.suppressed = true;
        }
    }
    let flange_out = flange_doc.rebuild(0.25);
    let flange_solid = flange_out.solid.as_ref().expect("flange solid");
    let flange_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 12,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [4_000.0, -6_000.0, 2_000.0],
        ..FemConfig::default()
    };

    let cases = [
        (
            "Bench19-L1 (22mm)",
            beam_solid,
            &beam_out,
            &beam_cfg,
            22.0_f64,
        ),
        (
            "Bench19-L2 (9mm)",
            beam_solid,
            &beam_out,
            &beam_cfg,
            9.0_f64,
        ),
        (
            "Bench19-L3 (6mm)",
            beam_solid,
            &beam_out,
            &beam_cfg,
            6.0_f64,
        ),
        (
            "Flange-DN110 (16mm)",
            flange_solid,
            &flange_out,
            &flange_cfg,
            16.0_f64,
        ),
        (
            "Flange-DN110 (12mm)",
            flange_solid,
            &flange_out,
            &flange_cfg,
            12.0_f64,
        ),
    ];

    eprintln!(
        "\n=== CANDIDATE SOLVER ARCHITECTURE BENCHMARK (rel_tol = 1e-10, 1 thread, --release) ==="
    );
    for (name, solid, out, cfg, clmax) in cases {
        let prob = build_discrete_tet10_problem(
            solid,
            &out.mesh,
            &out.mass_props,
            cfg,
            Some(&out.tnp_registry),
            Some(clmax),
            &ctx,
        )
        .expect("build problem");
        let ndof = prob.node_coords.len() * 3;
        let (k_csc, k_csr, rhs, asm_ms) =
            assemble_discrete_tet10_linear_system(&prob).expect("assemble system");

        // Compare ordering fill-in: RCM vs AMD
        let t_rcm = Instant::now();
        let perm_rcm = k_csc.rcm_permutation();
        let ap_rcm = k_csc.permute(&perm_rcm);
        let (_, _, nnz_rcm, flops_rcm) = ap_rcm.symbolic_etree_and_counts();
        let rcm_ms = t_rcm.elapsed().as_secs_f64() * 1000.0;

        let t_amd = Instant::now();
        let perm_amd = k_csc.amd_permutation();
        let ap_amd = k_csc.permute(&perm_amd);
        let (_, _, nnz_amd, flops_amd) = ap_amd.symbolic_etree_and_counts();
        let amd_ms = t_amd.elapsed().as_secs_f64() * 1000.0;

        eprintln!(
            "\n--- {name}: {} elems, {} nodes, {ndof} DOFs | DirectCscAsm={asm_ms:.2} ms | RCM(nnzL={nnz_rcm}, flops={:.1}M, {rcm_ms:.1}ms) vs AMD(nnzL={nnz_amd}, flops={:.1}M, {amd_ms:.1}ms) ---",
            prob.tets.len(),
            prob.node_coords.len(),
            flops_rcm / 1e6,
            flops_amd / 1e6
        );

        // Candidate A1: Supernodal Cholesky (relax=0 vs relax=64 vs relax=128)
        for relax in [0usize, 64, 128] {
            let t0 = Instant::now();
            let fac = SupernodalCholeskyFactor::factorize_with_options(
                &k_csc,
                DEFAULT_SUPERNODAL_DIRECT_MAX_BYTES,
                relax,
                128,
                None,
            )
            .expect("supernodal factor");
            let fac_ms = t0.elapsed().as_secs_f64() * 1000.0;
            let t1 = Instant::now();
            let u = fac.solve(&rhs);
            let ku = k_csc.matvec(&u);
            let mut r_sq = 0.0;
            let mut b_sq = 0.0;
            for i in 0..ndof {
                let d = rhs[i] - ku[i];
                r_sq += d * d;
                b_sq += rhs[i] * rhs[i];
            }
            let rel0 = (r_sq / b_sq).sqrt();
            let solve_ms = t1.elapsed().as_secs_f64() * 1000.0;
            eprintln!(
                "  [Supernodal-LLT relax={relax:>3}] ord={} snodes={} maxW={} nnzL={} mem={:.1} MiB | factor={fac_ms:.2} ms + solve={solve_ms:.2} ms = {:.2} ms | rel0={rel0:.2e}",
                fac.ordering_label,
                fac.snode_col_start.len(),
                fac.max_supernode_width,
                fac.nnz_l,
                fac.factor_bytes as f64 / (1024.0 * 1024.0),
                fac_ms + solve_ms,
            );
        }

        // Full solve_sparse_cholesky_supernodal_spd (with refinement)
        let t_full = Instant::now();
        let dir_out = solve_sparse_cholesky_supernodal_spd(
            &k_csc,
            &rhs,
            DEFAULT_SUPERNODAL_DIRECT_MAX_BYTES,
            1e-10,
            None,
        )
        .expect("full supernodal solve");
        let full_ms = t_full.elapsed().as_secs_f64() * 1000.0;
        eprintln!(
            "  [Supernodal-LLT+IR] total={full_ms:.2} ms | ref_steps={} | rel_res={:.2e} | mem={:.1} MiB",
            dir_out.refinement_steps,
            dir_out.rel_residual,
            dir_out.factor_bytes as f64 / (1024.0 * 1024.0)
        );
        assert!(
            dir_out.rel_residual <= 1e-10,
            "{name} Supernodal-LLT+IR residual exceeded 1e-10: {:.3e}",
            dir_out.rel_residual
        );

        // Candidate B: Flat-CSR PCG variants at rel_tol = 1e-10
        let max_it = ndof.clamp(4000, 16000);
        for kind in [
            PcgPreconditionerKind::Jacobi,
            PcgPreconditionerKind::BlockJacobi3x3,
            PcgPreconditionerKind::Ssor,
            PcgPreconditionerKind::IncompleteCholesky0,
        ] {
            let t_pcg = Instant::now();
            let out_p = solve_flat_pcg_with_preconditioner(&k_csr, &rhs, 1e-10, max_it, kind, None)
                .unwrap_or_else(|e| panic!("{name} {} failed: {:?}", kind.label(), e));
            let ms = t_pcg.elapsed().as_secs_f64() * 1000.0;
            let max_du = out_p
                .solution
                .iter()
                .zip(&dir_out.solution)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0_f64, f64::max);
            eprintln!(
                "  [{:<21}] total={ms:>7.2} ms | iters={:>5} | rel_res={:.2e} | mem={:.1} MiB | max|du|={max_du:.2e} mm",
                out_p.preconditioner_label,
                out_p.iterations,
                out_p.rel_residual,
                out_p.memory_bytes as f64 / (1024.0 * 1024.0),
            );
            assert!(
                out_p.rel_residual <= 1e-10,
                "{name} {} residual exceeded 1e-10: {:.3e}",
                out_p.preconditioner_label,
                out_p.rel_residual
            );
            assert!(
                max_du < 1e-9,
                "{name} {} max|du| vs Supernodal-LLT exceeded 1e-9 mm: {max_du:.3e}",
                out_p.preconditioner_label
            );
        }
    }
}

// ============================================================================
// Cycle 1 Integrated End-to-End Physics & Safety-Gate Regression Lab Tests
// ============================================================================

#[test]
fn cycle1_e2e_fem_stress_uncertainty_guard_band_and_policy_enforcement() {
    use hainbuch_core::drawing::sha256_hex;
    use hainbuch_core::engineering::{
        ForceN, LengthMm, ManufacturerSpecBinding, Rpm, VerificationVerdict,
    };
    use hainbuch_core::evidence::{
        PhysicalCalibrationCertificate, PhysicalMeasuredSample, TrustedCalibrationLab,
        TrustedCalibrationLabRegistry, NODE_BALANCING, NODE_CLAMPING, NODE_MONTE_CARLO,
    };

    let ctx = JobContext::new();
    let beam_doc = build_bench19_doc();
    let beam_build = beam_doc.rebuild(0.25);
    let beam_sc = EngineeringScenario::default();

    // 1. Honest FEM stress uncertainty: coarse VoxelHex8 and coarse ConformalTet4Gmsh
    //    must report realistic relative stress uncertainty well above the old bogus 2% floor,
    //    and ConformalTet10Gmsh must report genuine non-zero ZZ stress error.
    let voxel_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 20_000.0, 0.0], // ~50 MPa axial tension on 20x20 mm bar
        ..Default::default()
    };
    let tet4_cfg = FemConfig {
        mesher: FemMesherKind::ConformalTet4Gmsh,
        ..voxel_cfg.clone()
    };
    let tet10_bend_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [1_000.0, 0.0, 0.0],
        ..Default::default()
    };

    let res_voxel =
        run_fem_analysis_for_document(&beam_doc, &beam_build, &voxel_cfg, &ctx).expect("voxel");
    let res_tet4 =
        run_fem_analysis_for_document(&beam_doc, &beam_build, &tet4_cfg, &ctx).expect("tet4");
    let res_tet10 = run_fem_analysis_for_document(&beam_doc, &beam_build, &tet10_bend_cfg, &ctx)
        .expect("tet10");
    assert_eq!(res_voxel.status, FemStatus::Valid);
    assert_eq!(res_tet4.status, FemStatus::Valid);
    assert_eq!(res_tet10.status, FemStatus::Valid);

    let tet10_zz = res_tet10
        .quality
        .as_ref()
        .expect("Tet10 quality report")
        .zz_stress_error_pct;
    assert!(
        tet10_zz.is_finite() && tet10_zz > 0.05,
        "Coarse Tet10 bending must report genuine non-zero ZZ stress error, got {tet10_zz:.4}%"
    );

    let mut g_voxel = EngineeringEvidenceGraph::build(&beam_doc, &beam_build, &beam_sc);
    g_voxel
        .attach_fem_evidence(&beam_doc, &beam_build, &res_voxel, &voxel_cfg, 1.5)
        .expect("attach voxel");
    let u_voxel_rel = g_voxel.nodes[NODE_STRUCTURAL_FEM]
        .uncertainty
        .model_uncertainty
        .expect("voxel model uncertainty")
        / res_voxel.max_von_mises_mpa;

    let mut g_tet4 = EngineeringEvidenceGraph::build(&beam_doc, &beam_build, &beam_sc);
    g_tet4
        .attach_fem_evidence(&beam_doc, &beam_build, &res_tet4, &tet4_cfg, 1.5)
        .expect("attach tet4");
    let u_tet4_rel = g_tet4.nodes[NODE_STRUCTURAL_FEM]
        .uncertainty
        .model_uncertainty
        .expect("tet4 model uncertainty")
        / res_tet4.max_von_mises_mpa;

    let mut g_tet10 = EngineeringEvidenceGraph::build(&beam_doc, &beam_build, &beam_sc);
    g_tet10
        .attach_fem_evidence(&beam_doc, &beam_build, &res_tet10, &tet10_bend_cfg, 1.5)
        .expect("attach tet10");
    let u_tet10_rel = g_tet10.nodes[NODE_STRUCTURAL_FEM]
        .uncertainty
        .model_uncertainty
        .expect("tet10 model uncertainty")
        / res_tet10.max_von_mises_mpa;

    eprintln!(
        "[Cycle1 E2E FEM Uncertainty] VoxelHex8 u_rel={:.2}% | Tet4 u_rel={:.2}% | Tet10 u_rel={:.2}% (ZZ={:.2}%)",
        u_voxel_rel * 100.0,
        u_tet4_rel * 100.0,
        u_tet10_rel * 100.0,
        tet10_zz
    );
    assert!(
        u_voxel_rel >= 0.40,
        "Coarse VoxelHex8 relative stress uncertainty must be >= 40% (not 2%), got {:.2}%",
        u_voxel_rel * 100.0
    );
    assert!(
        u_tet4_rel >= 0.25,
        "Coarse ConformalTet4 relative stress uncertainty must be >= 25% (not 2%), got {:.2}%",
        u_tet4_rel * 100.0
    );
    assert!(
        u_tet10_rel >= 0.12,
        "Single-mesh ConformalTet10 relative stress uncertainty must be >= 12%, got {:.2}%",
        u_tet10_rel * 100.0
    );

    // 2. Guard-banded safety factor failing when sigma + u_sigma > Sy even while nominal sigma < Sy:
    //    20x20 mm 42CrMo4 bar (Sy = 650 MPa) under F_y = 200,000 N -> nominal sigma ~ 500 MPa < 650 MPa
    //    (nominal SF ~ 1.30 > 1.0), YET VoxelHex8 sigma_upper = sigma + u_sigma >= 700 MPa > 650 MPa!
    let guard_cfg = FemConfig {
        force_n: [0.0, 200_000.0, 0.0],
        ..voxel_cfg.clone()
    };
    let res_guard = run_fem_analysis_for_document(&beam_doc, &beam_build, &guard_cfg, &ctx)
        .expect("guard-band tension solve");
    assert_eq!(res_guard.status, FemStatus::Valid);
    assert!(
        res_guard.max_von_mises_mpa < res_guard.yield_strength_mpa
            && res_guard.min_safety_factor > 1.0,
        "Precondition: nominal stress {:.1} MPa must stay below Sy {:.1} MPa (nominal SF={:.3})",
        res_guard.max_von_mises_mpa,
        res_guard.yield_strength_mpa,
        res_guard.min_safety_factor
    );
    let mut g_guard = EngineeringEvidenceGraph::build(&beam_doc, &beam_build, &beam_sc);
    g_guard
        .attach_fem_evidence(&beam_doc, &beam_build, &res_guard, &guard_cfg, 1.0)
        .expect("attach guard-band solve");
    let guard_u_mpa = g_guard.nodes[NODE_STRUCTURAL_FEM]
        .uncertainty
        .model_uncertainty
        .expect("guard model uncertainty");
    assert!(
        res_guard.max_von_mises_mpa + guard_u_mpa > res_guard.yield_strength_mpa,
        "Expected sigma + u_sigma ({:.1} + {:.1} MPa) > Sy ({:.1} MPa)",
        res_guard.max_von_mises_mpa,
        guard_u_mpa,
        res_guard.yield_strength_mpa
    );
    assert_eq!(
        g_guard.nodes[NODE_STRUCTURAL_FEM].verdict,
        VerificationVerdict::Fail,
        "Guard-banded safety factor MUST fail NODE_STRUCTURAL_FEM when sigma + u_sigma > Sy"
    );
    assert_eq!(
        g_guard.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Failed
    );
    assert!(!g_guard.release_allowed);

    // 3. Full NODE_STRUCTURAL_FEM policy enforcement on realistic chuck document:
    //    forbid_voxel_fem_fallback, min_validation_level, max_model_uncertainty,
    //    require_lab_signed_certificates, and physical_validation_history!
    let chuck_doc = build_sym_chuck_doc(MaterialKind::AlloySteel42CrMo4);
    let chuck_build = chuck_doc.rebuild(0.25);
    let chuck_sc = EngineeringScenario {
        manufacturer_spec: Some(
            ManufacturerSpecBinding::from_verified_source_bytes(
                b"SYNTHETIC-TEST-FIXTURE: fem_model_binding_lab-chuck-policy",
                "synthetic_fem_binding_chuck_fixture.txt",
                hainbuch_core::engineering::ManufacturerSpecDraft {
                    manufacturer: "HAINBUCH GmbH".into(),
                    product_family: "TOPlus".into(),
                    product_code: "TOPlus-mini-65".into(),
                    product_revision: "Rev.2026".into(),
                    datasheet_ref: "DS-TOPLUS-65-2026".into(),
                    source_media_type: "text/plain".into(),
                    source_units: "SI (mm, N, rpm)".into(),
                    verified_by: "synthetic-test-harness".into(),
                    verified_date_iso: "2026-12-28".into(),
                    max_rpm: Rpm(8_000.0),
                    max_axial_draw_force_n: ForceN(55_000.0),
                    max_clamping_force_n: Some(ForceN(180_000.0)),
                    min_workpiece_od_mm: Some(LengthMm(4.0)),
                    max_workpiece_od_mm: Some(LengthMm(65.0)),
                },
            )
            .expect("synthetic verified test fixture"),
        ),
        ..Default::default()
    };
    let chuck_voxel_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -15_000.0],
        ..Default::default()
    };
    let chuck_tet10_cfg = FemConfig {
        mesher: FemMesherKind::ConformalTet10Gmsh,
        ..chuck_voxel_cfg.clone()
    };
    let chuck_voxel =
        run_fem_analysis_for_document(&chuck_doc, &chuck_build, &chuck_voxel_cfg, &ctx)
            .expect("chuck voxel");
    let chuck_tet10 =
        run_fem_analysis_for_document(&chuck_doc, &chuck_build, &chuck_tet10_cfg, &ctx)
            .expect("chuck tet10");

    // 3a. All 5 release presets reject VoxelHex8 with FEM_VOXEL_FALLBACK_DISALLOWED
    let mut g_chuck_vox = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &chuck_sc);
    g_chuck_vox
        .attach_fem_evidence(
            &chuck_doc,
            &chuck_build,
            &chuck_voxel,
            &chuck_voxel_cfg,
            1.5,
        )
        .expect("attach chuck voxel");
    for preset in [
        ValidationPolicy::industrial_release(),
        ValidationPolicy::safety_critical_production(),
        ValidationPolicy::accredited_production_release(),
        ValidationPolicy::accredited_lab_signed_release(),
        ValidationPolicy::digital_twin_release(),
    ] {
        assert!(preset.forbid_voxel_fem_fallback);
        let rep = g_chuck_vox.evaluate_policy(&preset);
        assert!(
            rep.violations
                .iter()
                .any(|v| v.node_id == NODE_STRUCTURAL_FEM
                    && v.code == "FEM_VOXEL_FALLBACK_DISALLOWED"),
            "Release preset '{}' must emit FEM_VOXEL_FALLBACK_DISALLOWED on VoxelHex8: {:?}",
            preset.name,
            rep.violations
        );
    }

    // 3b. Conformal Tet10 NumericalSimulation violates min_validation_level & max_model_uncertainty
    let mut g_chuck = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &chuck_sc);
    g_chuck
        .attach_fem_evidence(
            &chuck_doc,
            &chuck_build,
            &chuck_tet10,
            &chuck_tet10_cfg,
            1.5,
        )
        .expect("attach chuck tet10");
    let ind_rep = g_chuck.evaluate_policy(&ValidationPolicy::industrial_release());
    assert!(ind_rep
        .violations
        .iter()
        .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "VALIDATION_LEVEL_TOO_LOW"));

    let mut unc_pol = ValidationPolicy::concept_design();
    unc_pol.require_verified_fem = true;
    unc_pol
        .max_model_uncertainty
        .insert(NODE_STRUCTURAL_FEM.into(), 0.05);
    let unc_dec = g_chuck.evaluate_release(&unc_pol);
    assert!(!unc_dec.release_allowed);
    assert!(unc_dec
        .policy_report
        .violations
        .iter()
        .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "MODEL_UNCERTAINTY_EXCEEDED"));

    // 3c. require_lab_signed_certificates on NODE_STRUCTURAL_FEM: unsigned fails, DAkkS-signed passes!
    let qa_key = b"cycle1-e2e-qa-release-hmac-key-2026";
    let dakks_lab = TrustedCalibrationLab {
        lab_key_id: "DAKKS-CYCLE1-2026".into(),
        lab_name: "MPA Stuttgart Test Lab".into(),
        accreditation_body: "DAkkS".into(),
        accreditation_number: "D-PL-11027-01-00".into(),
        valid_until_iso: "2028-12-31".into(),
        active: true,
        hmac_secret_key: b"cycle1-dakks-iso17025-secret-key".to_vec(),
    };
    let mut lab_reg = TrustedCalibrationLabRegistry::new();
    lab_reg
        .register_lab(dakks_lab.clone())
        .expect("register lab");

    let mk_cert = |inst: &str, std_ref: &str, v1: f64, v2: f64, u_k2: f64, unit: &str| {
        PhysicalCalibrationCertificate {
            instrument_id: inst.into(),
            calibration_certificate_id: format!("DAKKS-{inst}-2026"),
            calibration_valid_until_iso: "2027-12-31".into(),
            test_date_iso: "2026-12-24".into(),
            standard_ref: std_ref.into(),
            ambient_temp_c: Some(20.0),
            samples: vec![
                PhysicalMeasuredSample {
                    label: "R1".into(),
                    measured_value: v1,
                    unit: unit.into(),
                    nominal_or_limit: None,
                },
                PhysicalMeasuredSample {
                    label: "R2".into(),
                    measured_value: v2,
                    unit: unit.into(),
                    nominal_or_limit: None,
                },
            ],
            sample_mean: None,
            sample_std_dev: None,
            instrument_uncertainty_k2: u_k2,
            uncertainty_unit: unit.into(),
            accreditation_body: None,
            accreditation_number: None,
            raw_certificate_sha256: None,
            lab_signature_key_id: None,
            lab_signature_hmac_sha256: None,
        }
    };
    let mut c_clamp = mk_cert("TESTIT-PRO", "DIN 6386", 68_420.0, 68_480.0, 110.0, "N");
    let mut c_bal = mk_cert("SCHENCK-CAB", "ISO 21940-11", 0.41, 0.43, 0.04, "mm/s");
    let mut c_cmm = mk_cert("ZEISS-PRISMO", "ISO 10360-2", 2.1, 2.3, 0.6, "um");
    let mut c_fem = mk_cert(
        "HBM-QUANTUMX",
        "VDI/VDE 2635",
        chuck_tet10.max_von_mises_mpa * 0.99,
        chuck_tet10.max_von_mises_mpa * 1.01,
        1.0,
        "MPa",
    );
    c_clamp
        .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:C1-CLAMP"))
        .expect("sign clamp");
    c_bal
        .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:C1-BAL"))
        .expect("sign bal");
    c_cmm
        .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:C1-CMM"))
        .expect("sign cmm");

    let mut lab_pol = ValidationPolicy::accredited_lab_signed_release();
    lab_pol.require_verified_fem = true;

    let mut g_unsigned_fem = g_chuck.clone();
    g_unsigned_fem
        .record_calibrated_physical_validation(NODE_CLAMPING, "L1", c_clamp.clone(), true)
        .expect("clamp");
    g_unsigned_fem
        .record_calibrated_physical_validation(NODE_BALANCING, "L2", c_bal.clone(), true)
        .expect("bal");
    g_unsigned_fem
        .record_calibrated_physical_validation(NODE_MONTE_CARLO, "L3", c_cmm.clone(), true)
        .expect("cmm");
    g_unsigned_fem
        .record_calibrated_physical_validation(NODE_STRUCTURAL_FEM, "SELF-FEM", c_fem.clone(), true)
        .expect("self fem");
    g_unsigned_fem
        .sign_certificate_hmac("QA-01", qa_key)
        .expect("sign");
    let dec_unsigned =
        g_unsigned_fem.evaluate_release_with_registries(&lab_pol, Some(qa_key), Some(&lab_reg));
    assert!(!dec_unsigned.release_allowed);
    assert!(dec_unsigned.policy_report.violations.iter().any(|v| {
        v.node_id == NODE_STRUCTURAL_FEM && v.code == "CALIBRATION_LAB_SIGNATURE_MISSING"
    }));

    // Sign FEM cert with DAkkS lab -> PASSES accredited_lab_signed_release!
    c_fem
        .sign_as_laboratory(&dakks_lab, sha256_hex(b"PDF:C1-FEM"))
        .expect("sign fem");
    let mut g_signed = g_chuck.clone();
    g_signed
        .record_calibrated_physical_validation(NODE_CLAMPING, "L1", c_clamp, true)
        .expect("clamp");
    g_signed
        .record_calibrated_physical_validation(NODE_BALANCING, "L2", c_bal, true)
        .expect("bal");
    g_signed
        .record_calibrated_physical_validation(NODE_MONTE_CARLO, "L3", c_cmm, true)
        .expect("cmm");
    g_signed
        .record_calibrated_physical_validation(NODE_STRUCTURAL_FEM, "LAB-FEM", c_fem.clone(), true)
        .expect("lab fem");
    g_signed
        .sign_certificate_hmac("QA-01", qa_key)
        .expect("sign");
    let dec_signed =
        g_signed.evaluate_release_with_registries(&lab_pol, Some(qa_key), Some(&lab_reg));
    assert!(
        dec_signed.release_allowed,
        "DAkkS-signed conformal Tet10 FEM must pass accredited_lab_signed_release: {:?}",
        dec_signed.policy_report.violations
    );

    // 3d. physical_validation_history on NODE_STRUCTURAL_FEM: FAIL-then-PASS conflict & hash-chain tamper
    let mut g_conflict = g_chuck.clone();
    g_conflict
        .record_calibrated_physical_validation(
            NODE_STRUCTURAL_FEM,
            "RIG-FAIL",
            c_fem.clone(),
            false,
        )
        .expect("record fail");
    g_conflict
        .record_calibrated_physical_validation(NODE_STRUCTURAL_FEM, "RIG-PASS", c_fem, true)
        .expect("record pass after fail");
    let rep_conflict = g_conflict.evaluate_policy(&ValidationPolicy::concept_design());
    assert!(rep_conflict
        .violations
        .iter()
        .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "PHYSICAL_TEST_CONFLICT"));

    let mut g_tamper = g_conflict.clone();
    if let Some(node) = g_tamper.nodes.get_mut(NODE_STRUCTURAL_FEM) {
        if let Some(first) = node.physical_validation_history.first_mut() {
            first.test_report_ref = "FORGED-REPORT".into();
        }
    }
    g_tamper.recompute_certificate();
    let rep_tamper = g_tamper.evaluate_policy(&ValidationPolicy::concept_design());
    assert!(rep_tamper
        .violations
        .iter()
        .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "PHYSICAL_HISTORY_TAMPERED"));
}

#[test]
fn cycle1_e2e_adaptive_brep_face_bcs_and_3d_volume_probes_0m_and_250m() {
    use hainbuch_core::fem::ConvergenceVerdict;

    let ctx = JobContext::new();
    let e_mpa = MaterialKind::AlloySteel42CrMo4.youngs_modulus_mpa();
    let f_x = 1_000.0_f64;
    let l_mm = 60.0_f64;
    let area_mm2 = 15.0 * 15.0; // 225 mm^2
    let sigma_ref = f_x / area_mm2; // 4.444 MPa
    let u_ref = f_x * l_mm / (e_mpa * area_mm2); // 0.001270 mm

    for &offset_x in &[0.0_f64, 250_000.0_f64] {
        let bar = BrepSolid::make_box([l_mm, 15.0, 15.0], [offset_x, 0.0, 0.0]).expect("bar");
        let mesh = bar.tessellate(0.25, 0.35);
        let mp = bar.mass_properties();
        if offset_x > 1000.0 {
            assert!(
                mesh.has_floating_origin_local(),
                "Expected floating-origin local positions at 250 m"
            );
        }

        // Select exact B-Rep face IDs on X=offset_x (fixed) and X=offset_x+60 (loaded)
        let fixed_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] < -0.9)
            .expect("left X face")
            .id;
        let load_face = mesh
            .faces
            .iter()
            .find(|f| f.is_planar && f.normal[0] > 0.9)
            .expect("right X face")
            .id;

        let interior_probe = [offset_x + 30.0, 7.5, 7.5];
        let exterior_probe = [offset_x + 30.0, 100.0, 7.5];

        for mesher in [
            FemMesherKind::VoxelHex8,
            FemMesherKind::ConformalTet4Gmsh,
            FemMesherKind::ConformalTet10Gmsh,
        ] {
            let cfg = FemConfig {
                material: MaterialKind::AlloySteel42CrMo4,
                mesher,
                grid_resolution: 6,
                fixed_face_ids: vec![fixed_face],
                load_face_ids: vec![load_face],
                force_n: [f_x, 0.0, 0.0],
                ..Default::default()
            };
            let acfg = AdaptiveConvergenceConfig {
                start_resolution: 6,
                max_resolution: 8,
                resolution_step: 2,
                target_disp_rel_pct: 25.0,
                target_energy_rel_pct: 25.0,
                target_stress_rel_pct: 30.0,
                require_3grid_richardson: false,
                probe_points_mm: vec![interior_probe, exterior_probe],
                ..AdaptiveConvergenceConfig::default()
            };
            let rep = run_adaptive_mesh_convergence(&bar, &mesh, &mp, &cfg, &acfg, None, &ctx);
            assert_ne!(
                rep.verdict,
                ConvergenceVerdict::Failed,
                "Adaptive convergence ({mesher:?}, offset_x={offset_x}) failed (must NOT hit InvalidNoFixedNodes): {}",
                rep.summary_de
            );
            let final_res = rep.final_result.expect("adaptive final_result");
            assert_eq!(final_res.status, FemStatus::Valid);
            assert!(
                final_res.verify_integrity(),
                "Adaptive final_result ({mesher:?}, offset_x={offset_x}) must retain intact v3 seal"
            );
            let last_step = rep.steps.last().expect("at least 1 adaptive step");
            let p_in = last_step.probe_von_mises_mpa[0]
                .expect("interior 3D volume probe must return valid interpolated stress");
            assert!(
                p_in.is_finite() && (p_in - sigma_ref).abs() < 1.2,
                "Interior 3D probe stress ({mesher:?}, offset_x={offset_x}) expected ~{sigma_ref:.3} MPa, got {p_in:.3} MPa"
            );
            assert!(
                last_step.probe_von_mises_mpa[1].is_none(),
                "Exterior out-of-volume probe ({mesher:?}, offset_x={offset_x}) must return None, got {:?}",
                last_step.probe_von_mises_mpa[1]
            );
            let u_err_rel = ((final_res.max_displacement_mm - u_ref) / u_ref).abs();
            assert!(
                u_err_rel < 0.15,
                "Adaptive displacement ({mesher:?}, offset_x={offset_x}) expected ~{u_ref:.6} mm, got {:.6} mm (err={:.1}%)",
                final_res.max_displacement_mm,
                u_err_rel * 100.0
            );
            eprintln!(
                "[Cycle1 E2E Adaptive Probe] offset={offset_x:.0} mm | {mesher:?} | probe_vm={p_in:.3} MPa (ref {sigma_ref:.3}) | u_max={:.6} mm (ref {u_ref:.6})",
                final_res.max_displacement_mm
            );
        }
    }
}

#[test]
fn cycle1_e2e_same_mass_properties_foreign_mesh_rejected_before_solve_attach_and_release() {
    let ctx = JobContext::new();

    // Part A: Same-MassProperties solid_X vs mesh_Z + spoofed-faces attack at 0 m and 250 m
    for &offset_x in &[0.0_f64, 250_000.0_f64] {
        let cube = BrepSolid::make_box([20.0, 20.0, 20.0], [offset_x, 0.0, 0.0]).expect("cube");
        let hole_x =
            BrepSolid::make_cylinder(4.0, 24.0, [offset_x - 2.0, 10.0, 10.0], [1.0, 0.0, 0.0])
                .expect("hole_x");
        let hole_z =
            BrepSolid::make_cylinder(4.0, 24.0, [offset_x + 10.0, 10.0, -2.0], [0.0, 0.0, 1.0])
                .expect("hole_z");
        let solid_x = cube.cut(&hole_x).expect("solid_x");
        let solid_z = cube.cut(&hole_z).expect("solid_z");

        let mesh_x = solid_x.tessellate(0.25, 0.35);
        let mesh_z = solid_z.tessellate(0.25, 0.35);
        let mp_x = solid_x.mass_properties();
        let mp_z = solid_z.mass_properties();

        assert_eq!(mp_x.num_faces, mp_z.num_faces);
        assert_eq!(mp_x.num_edges, mp_z.num_edges);
        assert!((mp_x.volume_mm3 - mp_z.volume_mm3).abs() < 1e-3);
        assert!((mp_x.surface_area_mm2 - mp_z.surface_area_mm2).abs() < 1e-3);

        let dummy_doc = PartDocument::empty("SameMassPropsSnap");
        let reg = TnpRegistry::new();

        // Genuine (solid_x, mesh_x) succeeds
        assert!(FemSolveSnapshot::capture_from_parts(
            &dummy_doc,
            false,
            &[],
            &solid_x,
            std::sync::Arc::new(mesh_x.clone()),
            mp_x,
            reg.clone(),
        )
        .is_ok());

        // Foreign mesh_z with identical MassProperties fails closed BEFORE solve
        assert!(
            FemSolveSnapshot::capture_from_parts(
                &dummy_doc,
                false,
                &[],
                &solid_x,
                std::sync::Arc::new(mesh_z.clone()),
                mp_x,
                reg.clone(),
            )
            .is_err(),
            "Foreign mesh_Z paired with solid_X (identical MassProperties, offset={offset_x}) must fail closed"
        );

        // Spoofed faces attack: mesh_z geometry carrying mesh_x.faces metadata MUST ALSO fail closed!
        let mut spoofed_mesh = mesh_z.clone();
        spoofed_mesh.faces = mesh_x.faces.clone();
        assert!(
            FemSolveSnapshot::capture_from_parts(
                &dummy_doc,
                false,
                &[],
                &solid_x,
                std::sync::Arc::new(spoofed_mesh),
                mp_x,
                reg,
            )
            .is_err(),
            "Spoofed mesh (solid_X faces header + mesh_Z triangles, offset={offset_x}) must fail closed"
        );
    }

    // Part B: Full PartDocument -> solve -> attach -> release rejection across two distinct
    //         parts with identical MassProperties (20x20x20 cube with Ø8 hole along Y vs Z)
    let build_holed_cube_doc = |name: &str, hole_plane: BasePlane| {
        let mut doc = PartDocument::empty(name);
        doc.material = MaterialKind::AlloySteel42CrMo4;
        let mut sk_box = Sketch2D::new();
        sk_box.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let box_sk = doc.push_feature(
            "CubeSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_box,
            },
        );
        doc.push_feature(
            "CubeExtrude",
            FeatureKind::ExtrudeBoss {
                sketch_id: box_sk,
                depth_mm: 20.0,
                symmetric: true,
                reverse: false,
            },
        );
        let mut sk_hole = Sketch2D::new();
        sk_hole.add_circle(0.0, 0.0, 4.0, false);
        let hole_sk = doc.push_feature(
            "HoleSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(hole_plane, 0.0),
                plane_feature_id: None,
                sketch: sk_hole,
            },
        );
        doc.push_feature(
            "HoleCut",
            FeatureKind::ExtrudeCut {
                sketch_id: hole_sk,
                depth_mm: 24.0,
                symmetric: true,
                reverse: false,
                through_all: true,
            },
        );
        doc
    };

    let doc_y = build_holed_cube_doc("CubeHoleY", BasePlane::Top);
    let doc_z = build_holed_cube_doc("CubeHoleZ", BasePlane::Front);
    let build_y = doc_y.rebuild(0.25);
    let build_z = doc_z.rebuild(0.25);
    assert!((build_y.mass_props.volume_mm3 - build_z.mass_props.volume_mm3).abs() < 1e-2);
    assert!(
        (build_y.mass_props.surface_area_mm2 - build_z.mass_props.surface_area_mm2).abs() < 1e-2
    );

    let cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 500.0, 0.0],
        ..Default::default()
    };
    let fem_y = run_fem_analysis_for_document(&doc_y, &build_y, &cfg, &ctx).expect("solve doc_y");
    let fem_z = run_fem_analysis_for_document(&doc_z, &build_z, &cfg, &ctx).expect("solve doc_z");
    assert_eq!(fem_y.status, FemStatus::Valid);
    assert_eq!(fem_z.status, FemStatus::Valid);

    let sc = EngineeringScenario::default();
    let mut graph_z = EngineeringEvidenceGraph::build(&doc_z, &build_z, &sc);
    // Reject doc_y solve when attaching to doc_z graph
    assert!(
        graph_z
            .attach_fem_evidence(&doc_z, &build_z, &fem_y, &cfg, 1.5)
            .is_err(),
        "Same-MassProperties foreign solve (doc_y) MUST fail closed at attach on doc_z"
    );
    // Attach genuine doc_z solve, then force-inject doc_y result -> release gate MUST catch it!
    graph_z
        .attach_fem_evidence(&doc_z, &build_z, &fem_z, &cfg, 1.5)
        .expect("attach genuine doc_z");
    graph_z.artifacts.structural_fem.as_mut().unwrap().result = fem_y;
    graph_z.recompute_certificate();
    let mut pol = ValidationPolicy::concept_design();
    pol.require_verified_fem = true;
    let dec = graph_z.evaluate_release(&pol);
    assert!(!dec.release_allowed);
    assert!(dec
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_BREP_SOLID_BINDING_MISMATCH"));
    assert!(dec
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_GEOMETRY_BINDING_MISMATCH"));
}

#[test]
fn cycle1_e2e_clamping_zero_rpm_crush_fail_closed_and_three_interface_friction_uncertainty() {
    use hainbuch_core::clamping::{analyze_clamping_system, ClampingSystemConfig, ClampingVerdict};

    // 1. Stationary 0-RPM crush fail-closed even when high-RPM centrifugal unloading reduces
    //    operating radial force below the crush limit!
    let crush_cfg = ClampingSystemConfig {
        axial_draw_force_n: 16_000.0,
        cone_half_angle_deg: 15.0,
        cone_friction_mu: 0.08,
        guide_friction_mu: 0.06,
        collet_return_force_n: 500.0,
        segment_count: 6,
        segment_mass_kg: 0.35,
        segment_cg_radius_mm: 40.0,
        workpiece_od_mm: 40.0,
        workpiece_id_mm: 37.6, // thin 1.2 mm Al6061 tube wall
        clamping_length_mm: 24.0,
        workpiece_material: MaterialKind::Aluminum6061,
        chuck_material: MaterialKind::AlloySteel42CrMo4,
        workpiece_friction_mu: 0.16,
        cutting_torque_nm: 20.0,
        axial_cutting_force_n: 500.0,
        operating_rpm: 6_500.0,
        max_rpm: 8_000.0,
        min_safety_factor: 2.0,
        friction_uncertainty_pct: 15.0,
        ..Default::default()
    };
    let crush_rep = analyze_clamping_system(&crush_cfg).expect("crush clamping analysis");
    eprintln!(
        "[Cycle1 E2E Clamping 0-RPM Crush] F_r0={:.0} N | F_r0_upper={:.0} N | static_crush_sf={:.3} | op_crush_sf={:.3} | verdict={:?} | has_window={}",
        crush_rep.static_radial_force_n,
        crush_rep.static_radial_force_upper_n,
        crush_rep.static_crush_safety_factor,
        crush_rep.operating_point.crush_safety_factor,
        crush_rep.verdict,
        crush_rep.operating_envelope.has_valid_window
    );
    assert!(
        crush_rep.static_crush_safety_factor < 1.0,
        "Precondition: 0-RPM static crush SF must be < 1.0, got {:.3}",
        crush_rep.static_crush_safety_factor
    );
    assert!(
        crush_rep.operating_point.crush_safety_factor >= 1.0,
        "Precondition: high-RPM centrifugal unloading must bring operating crush SF >= 1.0, got {:.3}",
        crush_rep.operating_point.crush_safety_factor
    );
    assert_eq!(
        crush_rep.verdict,
        ClampingVerdict::Fail,
        "Stationary 0-RPM crush MUST force ClampingVerdict::Fail despite high-RPM unloading!"
    );
    assert!(!crush_rep.passed);
    assert!(!crush_rep.operating_envelope.has_valid_window);
    assert!(crush_rep.operating_envelope.min_safe_rpm.is_none());
    assert!(crush_rep.operating_envelope.max_safe_envelope_rpm.is_none());

    // 2. 3-interface friction uncertainty (mu_wp, mu_cone, mu_guide) & upper-force ceiling check
    let mut base_cfg = ClampingSystemConfig {
        axial_draw_force_n: 25_000.0,
        cone_half_angle_deg: 15.0,
        cone_friction_mu: 0.12,
        guide_friction_mu: 0.10,
        workpiece_od_mm: 40.0,
        workpiece_id_mm: 0.0,
        workpiece_material: MaterialKind::AlloySteel42CrMo4,
        workpiece_friction_mu: 0.15,
        cutting_torque_nm: 60.0,
        axial_cutting_force_n: 1_000.0,
        operating_rpm: 3_000.0,
        max_rpm: 8_000.0,
        min_safety_factor: 2.0,
        friction_uncertainty_pct: 0.0,
        max_clamping_force_n: None,
        ..Default::default()
    };
    let rep_zero = analyze_clamping_system(&base_cfg).expect("zero-uncertainty clamping analysis");
    assert_eq!(rep_zero.verdict, ClampingVerdict::Pass);
    assert!((rep_zero.static_radial_force_upper_n - rep_zero.static_radial_force_n).abs() < 1e-6);

    base_cfg.friction_uncertainty_pct = 20.0;
    let rep_unc = analyze_clamping_system(&base_cfg).expect("20%-uncertainty clamping analysis");
    eprintln!(
        "[Cycle1 E2E Clamping 3-Interface Frict] F_r0={:.0} N -> F_r0_upper={:.0} N (+{:.1}%) | grip_sf={:.3} -> cons_grip_sf={:.3} (wp-only would be {:.3})",
        rep_unc.static_radial_force_n,
        rep_unc.static_radial_force_upper_n,
        (rep_unc.static_radial_force_upper_n / rep_unc.static_radial_force_n - 1.0) * 100.0,
        rep_unc.operating_point.grip_safety_factor,
        rep_unc.operating_point.conservative_grip_safety_factor,
        rep_unc.operating_point.grip_safety_factor * 0.80
    );
    assert!(
        rep_unc.static_radial_force_upper_n > rep_zero.static_radial_force_n * 1.05,
        "Low cone/guide friction (-20%) must raise upper static radial force > 5%"
    );
    assert!(
        rep_unc.operating_point.conservative_grip_safety_factor
            < rep_unc.operating_point.grip_safety_factor * 0.80,
        "3-interface GUM RSS conservative grip SF ({:.3}) must be strictly below workpiece-only -20% ({:.3})",
        rep_unc.operating_point.conservative_grip_safety_factor,
        rep_unc.operating_point.grip_safety_factor * 0.80
    );

    // Setting max_clamping_force_n between nominal static radial force and upper-envelope force MUST fail closed!
    let ceiling_n = 0.5 * (rep_unc.static_radial_force_n + rep_unc.static_radial_force_upper_n);
    base_cfg.max_clamping_force_n = Some(ceiling_n);
    let rep_ceil = analyze_clamping_system(&base_cfg).expect("ceiling clamping analysis");
    assert_eq!(
        rep_ceil.verdict,
        ClampingVerdict::Fail,
        "Upper-envelope static radial force ({:.0} N) exceeding max_clamping_force_n ({:.0} N) must fail closed",
        rep_ceil.static_radial_force_upper_n,
        ceiling_n
    );
}

#[test]
fn cycle1_e2e_nonlinear_contact_bulk_pretension_air_gap_and_3d_vector_shear() {
    use hainbuch_core::fem::run_multibody_contact_analysis;
    use hainbuch_core::fem_nonlinear::{
        solve_multibody_contact_fem, solve_nbody_contact_fem, ContactBodyMesh, ContactMode,
        MultiBodyContactInput, NBodyContactInput,
    };

    let make_rh_tet4_box = |origin: [f64; 3], size: [f64; 3], divs: [usize; 3]| {
        let [nx, ny, nz] = divs;
        let mut nodes = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
        for iz in 0..=nz {
            for iy in 0..=ny {
                for ix in 0..=nx {
                    nodes.push([
                        origin[0] + size[0] * (ix as f64) / (nx as f64),
                        origin[1] + size[1] * (iy as f64) / (ny as f64),
                        origin[2] + size[2] * (iz as f64) / (nz as f64),
                    ]);
                }
            }
        }
        let idx = |ix: usize, iy: usize, iz: usize| iz * (ny + 1) * (nx + 1) + iy * (nx + 1) + ix;
        let mut tets = Vec::with_capacity(nx * ny * nz * 5);
        for iz in 0..nz {
            for iy in 0..ny {
                for ix in 0..nx {
                    let c000 = idx(ix, iy, iz);
                    let c100 = idx(ix + 1, iy, iz);
                    let c010 = idx(ix, iy + 1, iz);
                    let c110 = idx(ix + 1, iy + 1, iz);
                    let c001 = idx(ix, iy, iz + 1);
                    let c101 = idx(ix + 1, iy, iz + 1);
                    let c011 = idx(ix, iy + 1, iz + 1);
                    let c111 = idx(ix + 1, iy + 1, iz + 1);
                    let cell = if (ix + iy + iz) % 2 == 0 {
                        [
                            [c000, c100, c110, c101],
                            [c000, c110, c010, c011],
                            [c000, c011, c101, c001],
                            [c110, c101, c011, c111],
                            [c000, c110, c101, c011],
                        ]
                    } else {
                        [
                            [c100, c110, c010, c111],
                            [c000, c100, c010, c001],
                            [c100, c111, c001, c101],
                            [c010, c111, c001, c011],
                            [c100, c010, c111, c001],
                        ]
                    };
                    for mut tet in cell {
                        let [p0, p1, p2, p3] =
                            [nodes[tet[0]], nodes[tet[1]], nodes[tet[2]], nodes[tet[3]]];
                        let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
                        let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
                        let e3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
                        let det = e1[0] * (e2[1] * e3[2] - e2[2] * e3[1])
                            + e1[1] * (e2[2] * e3[0] - e2[0] * e3[2])
                            + e1[2] * (e2[0] * e3[1] - e2[1] * e3[0]);
                        if det < 0.0 {
                            tet.swap(1, 2);
                        }
                        tets.push(tet);
                    }
                }
            }
        }
        (nodes, tets)
    };

    let steel_body = |name: &str, nodes_mm: Vec<[f64; 3]>, tets: Vec<[usize; 4]>| ContactBodyMesh {
        name: name.into(),
        nodes_mm,
        tets,
        youngs_modulus_mpa: 210_000.0,
        poissons_ratio: 0.30,
        yield_strength_mpa: 650.0,
    };

    // 1. Bolt pretension produces genuine bulk flange axial compression (sigma_nn ~ -F_bolt / A_flange = -25.0 MPa)
    let (na, ta) = make_rh_tet4_box([0.0, 0.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
    let (nb, tb) = make_rh_tet4_box([0.0, 20.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
    let fix_a: Vec<usize> = na
        .iter()
        .enumerate()
        .filter(|(_, p)| p[1].abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let top_b: Vec<usize> = nb
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[1] - 40.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();

    let pre2 = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: steel_body("FlangeA", na.clone(), ta.clone()),
        body_b: steel_body("FlangeB", nb.clone(), tb.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 10_000.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n: vec![],
    })
    .expect("2-body bolt pretension");
    assert!(pre2.converged);
    assert!(((pre2.transmitted_normal_force_n - 10_000.0) / 10_000.0).abs() < 0.03);
    assert!(((pre2.mean_contact_pressure_mpa - 25.0) / 25.0).abs() < 0.05);
    assert!(
        pre2.max_von_mises_mpa >= 20.0 && pre2.max_von_mises_mpa <= 35.0,
        "2-body bolt pretension bulk stress must be ~25 MPa, got {:.3} MPa",
        pre2.max_von_mises_mpa
    );

    let pren = solve_nbody_contact_fem(&NBodyContactInput {
        bodies: vec![
            steel_body("FlangeA", na.clone(), ta.clone()),
            steel_body("FlangeB", nb.clone(), tb.clone()),
        ],
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_tolerance_mm: 0.1,
        fixed_body_index: 0,
        fixed_nodes: fix_a.clone(),
        fixed_dofs: vec![],
        loaded_body_index: 1,
        nodal_forces_n: vec![],
        bolt_pretension_n: 10_000.0,
    })
    .expect("N-body bolt pretension");
    assert!(pren.converged);
    assert!(((pren.total_transmitted_normal_force_n - 10_000.0) / 10_000.0).abs() < 0.03);
    assert!(
        pren.max_von_mises_mpa >= 20.0 && pren.max_von_mises_mpa <= 35.0,
        "N-body bolt pretension bulk stress must be ~25 MPa, got {:.3} MPa",
        pren.max_von_mises_mpa
    );

    // 2. 2.0 mm air gap MUST fail closed with zero bonded pairs (BOTH low-level & B-Rep/Gmsh pipeline!)
    let (nb_gap2, tb_gap2) = make_rh_tet4_box([0.0, 22.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
    let inv_top = 1.0 / (top_b.len() as f64);
    let axial_loads: Vec<(usize, [f64; 3])> = top_b
        .iter()
        .map(|&i| (i, [0.0, -10_000.0 * inv_top, 0.0]))
        .collect();
    assert!(
        solve_multibody_contact_fem(&MultiBodyContactInput {
            body_a: steel_body("FlangeA", na.clone(), ta.clone()),
            body_b: steel_body("GapFlangeB", nb_gap2.clone(), tb_gap2.clone()),
            contact_mode: ContactMode::Bonded,
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.25,
            contact_area_mm2: 400.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fix_a.clone(),
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n: axial_loads.clone(),
        })
        .is_err(),
        "2-body 2.0 mm air gap with 0.25 mm tolerance must fail closed with zero bonded pairs"
    );
    assert!(
        solve_nbody_contact_fem(&NBodyContactInput {
            bodies: vec![
                steel_body("FlangeA", na.clone(), ta.clone()),
                steel_body("GapFlangeB", nb_gap2, tb_gap2),
            ],
            contact_mode: ContactMode::Bonded,
            contact_tolerance_mm: 0.25,
            fixed_body_index: 0,
            fixed_nodes: fix_a.clone(),
            fixed_dofs: vec![],
            loaded_body_index: 1,
            nodal_forces_n: axial_loads.clone(),
            bolt_pretension_n: 0.0,
        })
        .is_err(),
        "N-body 2.0 mm air gap with 0.25 mm tolerance must fail closed with zero bonded pairs"
    );

    // High-level B-Rep -> Gmsh contact pipeline MUST NOT inflate tolerance by 0.75 * clmax!
    let solid_a = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("solid_a");
    let solid_b_gap = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 22.0, 0.0]).expect("solid_b");
    let mesh_a = solid_a.tessellate(0.5, 0.5);
    let mesh_b_gap = solid_b_gap.tessellate(0.5, 0.5);
    let brep_gap_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet4Gmsh,
        grid_resolution: 4,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -5_000.0, 0.0],
        ..Default::default()
    };
    let brep_gap_res = run_multibody_contact_analysis(
        &solid_a,
        &mesh_a,
        &solid_a.mass_properties(),
        MaterialKind::AlloySteel42CrMo4,
        &solid_b_gap,
        &mesh_b_gap,
        &solid_b_gap.mass_properties(),
        MaterialKind::AlloySteel42CrMo4,
        &brep_gap_cfg,
        ContactMode::Bonded,
        [0.0, 1.0, 0.0],
        0.25,
        0.0,
    );
    assert!(
        brep_gap_res.is_err(),
        "B-Rep -> Gmsh 2.0 mm air gap with 0.25 mm tolerance MUST fail closed (zero clmax inflation), got: {:?}",
        brep_gap_res
    );

    // 3. True 3D vector shear resultant:
    //    3a. Pure axial compression -> symmetric radial Poisson tractions cancel to ~0 N
    let axial2 = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: steel_body("FlangeA", na.clone(), ta.clone()),
        body_b: steel_body("FlangeB", nb.clone(), tb.clone()),
        contact_mode: ContactMode::Bonded,
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n: axial_loads,
    })
    .expect("pure axial compression");
    assert!(
        axial2.transmitted_tangential_force_n < 1.0,
        "Pure axial compression 3D vector shear resultant must be ~0 N, got {:.3} N",
        axial2.transmitted_tangential_force_n
    );

    //    3b. Combined axial + lateral shear (Fx = 1,500 N, Fy = -10,000 N, mu = 0.25 stick)
    let shear_loads: Vec<(usize, [f64; 3])> = top_b
        .iter()
        .map(|&i| (i, [1_500.0 * inv_top, -10_000.0 * inv_top, 0.0]))
        .collect();
    let shear_n = solve_nbody_contact_fem(&NBodyContactInput {
        bodies: vec![steel_body("FlangeA", na, ta), steel_body("FlangeB", nb, tb)],
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_tolerance_mm: 0.1,
        fixed_body_index: 0,
        fixed_nodes: fix_a,
        fixed_dofs: vec![],
        loaded_body_index: 1,
        nodal_forces_n: shear_loads,
        bolt_pretension_n: 0.0,
    })
    .expect("stick shear contact");
    assert!(shear_n.converged);
    assert!(
        ((shear_n.total_transmitted_tangential_force_n - 1_500.0) / 1_500.0).abs() < 0.05,
        "Stick regime 3D vector shear resultant must recover ~1,500 N, got {:.2} N",
        shear_n.total_transmitted_tangential_force_n
    );

    eprintln!(
        "[Cycle1 E2E Contact] Pretension 2B/NB: Fn={:.1}/{:.1} N, p={:.2} MPa, VM_bulk={:.2}/{:.2} MPa | PureAxial Ft={:.3} N | Shear1500 Ft={:.1} N | 2mm Gap=Err",
        pre2.transmitted_normal_force_n,
        pren.total_transmitted_normal_force_n,
        pre2.mean_contact_pressure_mpa,
        pre2.max_von_mises_mpa,
        pren.max_von_mises_mpa,
        axial2.transmitted_tangential_force_n,
        shear_n.total_transmitted_tangential_force_n
    );
}

#[test]
fn cycle2b_e2e_fem_provenance_zero_cap_zero_skip_solve_attach_release_and_positive_controls() {
    use hainbuch_core::eval::RebuildOutput;
    use hainbuch_core::fem::{verify_solid_mesh_exhaustive, FemResult};
    use hainbuch_kernel::{RenderMesh, SurfaceKind};
    use std::collections::HashSet;
    use std::path::Path;
    use std::sync::Arc;
    use std::time::Instant;

    let ctx = JobContext::new();

    let mutate_vertex_world_f64 = |mesh: &mut RenderMesh, vi: usize, delta: [f64; 3]| {
        if mesh.has_floating_origin_local() {
            mesh.local_positions[vi][0] += delta[0] as f32;
            mesh.local_positions[vi][1] += delta[1] as f32;
            mesh.local_positions[vi][2] += delta[2] as f32;
        }
        mesh.positions[vi][0] += delta[0] as f32;
        mesh.positions[vi][1] += delta[1] as f32;
        mesh.positions[vi][2] += delta[2] as f32;
    };

    let cross3 = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] {
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    };

    // Helper verifying that a tampered mesh is rejected across ALL THREE lifecycle gates:
    // (1) Before Solve (snapshot capture, document solve, and exploratory solve),
    // (2) Before Attach (`attach_fem_evidence`), and
    // (3) At Release (both post-attach refresh invalidation AND forged-valid FEM + re-sealed SHA-256).
    let assert_rejected_solve_attach_release =
        |label: &str,
         doc: &PartDocument,
         build: &mut RebuildOutput,
         graph_base: &EngineeringEvidenceGraph,
         mut tampered_mesh: RenderMesh,
         valid_fem: &FemResult,
         cfg: &FemConfig,
         sc: &EngineeringScenario| {
            let mut pol = ValidationPolicy::concept_design();
            pol.require_verified_fem = true;

            // Baseline genuine graph with valid FEM attached before tampering
            let mut graph_attached = graph_base.clone();
            graph_attached
                .attach_fem_evidence(doc, build, valid_fem, cfg, 1.0)
                .unwrap_or_else(|e| panic!("{label}: genuine pre-tamper attach must succeed: {e}"));
            let mut graph_for_attach = graph_base.clone();

            // Temporarily swap tampered mesh into `build` (clearing cached Arc) and restore after checks
            let saved_arc = build.mesh_arc.take();
            std::mem::swap(&mut build.mesh, &mut tampered_mesh);

            // 1. Rejected BEFORE Solve (authoritative snapshot, document solve, and unbound solve)
            let snap_res = FemSolveSnapshot::capture(doc, build);
            let doc_solve_res = run_fem_analysis_for_document(doc, build, cfg, &ctx);
            let solid = build.solid.as_ref().expect("solid");
            let raw_solve = run_fem_analysis(solid, &build.mesh, &build.mass_props, cfg);

            // 2. Rejected BEFORE Attach
            let attach_res = graph_for_attach.attach_fem_evidence(doc, build, valid_fem, cfg, 1.0);

            // 3a. Rejected at Release via post-attach refresh invalidation
            let _ = graph_attached.refresh_incremental(doc, build, sc);
            let dec_refresh = graph_attached.evaluate_release(&pol);

            // 3b. Rejected at Release even if an attacker forces NODE_STRUCTURAL_FEM back to Valid
            //     and re-seals the graph certificate on the tampered-mesh geometry!
            let mut graph_forged = graph_attached.clone();
            if let Some(fem_node) = graph_forged.nodes.get_mut(NODE_STRUCTURAL_FEM) {
                fem_node.status = EvidenceStatus::Valid;
            }
            graph_forged.recompute_certificate();
            let dec_forged = graph_forged.evaluate_release(&pol);

            // Restore genuine build state before assertions
            std::mem::swap(&mut build.mesh, &mut tampered_mesh);
            build.mesh_arc = saved_arc;

            assert!(
                snap_res.is_err(),
                "[{label}] FemSolveSnapshot::capture MUST reject tampered mesh before Solve!"
            );
            assert!(
                doc_solve_res.is_err(),
                "[{label}] run_fem_analysis_for_document MUST reject tampered mesh before Solve!"
            );
            assert_eq!(
            raw_solve.status,
            FemStatus::InvalidBoundaryReference,
            "[{label}] run_fem_analysis MUST reject tampered mesh with InvalidBoundaryReference, got {:?}",
            raw_solve.status
        );
            assert!(
                attach_res.is_err(),
                "[{label}] attach_fem_evidence MUST reject tampered mesh before Attach!"
            );
            assert!(
                !graph_attached.release_allowed && !dec_refresh.release_allowed,
                "[{label}] Post-tamper refresh MUST block Release!"
            );
            assert!(
            dec_refresh.policy_report.violations.iter().any(|v| {
                v.node_id == NODE_STRUCTURAL_FEM
                    && (v.code == "FEM_GEOMETRY_BINDING_MISMATCH"
                        || v.code == "FEM_MODEL_BINDING_MISMATCH"
                        || v.code == "STALE_EVIDENCE")
            }),
            "[{label}] Post-tamper release must report FEM geometry/model mismatch or stale violation: {:?}",
            dec_refresh.policy_report.violations
        );
            assert!(
            !dec_forged.release_allowed,
            "[{label}] Tampered-mesh graph with forged Valid FEM + re-sealed SHA-256 MUST fail closed at Release!"
        );
            assert!(
                dec_forged.policy_report.violations.iter().any(|v| {
                    v.node_id == NODE_STRUCTURAL_FEM
                        && (v.code == "FEM_GEOMETRY_BINDING_MISMATCH"
                            || v.code == "FEM_MODEL_BINDING_MISMATCH"
                            || v.code == "FEM_BREP_SOLID_BINDING_MISMATCH")
                }),
                "[{label}] Forged release must report FEM binding mismatch: {:?}",
                dec_forged.policy_report.violations
            );
        };

    let sc_default = EngineeringScenario::default();
    let base_voxel_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 5,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -500.0, 0.0],
        ..Default::default()
    };

    // === 1. >96-face part (116 faces): tampering ONLY rank-#105 face rejected before Solve, Attach & Release ===
    // Build 120x60x120 mm precision manifold block with 10x11 = 110 through-holes -> exact 116 B-Rep faces!
    let plate116 = BrepSolid::make_box([120.0, 60.0, 120.0], [-60.0, 0.0, -60.0]).expect("plate");
    let mut holes116 = Vec::with_capacity(110);
    for ix in 0..10 {
        for iz in 0..11 {
            let cx = -49.5 + (ix as f64) * 11.0;
            let cz = -50.0 + (iz as f64) * 10.0;
            let r = if ix * 11 + iz >= 94 { 1.5 } else { 2.5 };
            holes116.push(
                BrepSolid::make_cylinder(r, 72.0, [cx, -6.0, cz], [0.0, 1.0, 0.0]).expect("hole"),
            );
        }
    }
    let hole_refs: Vec<&BrepSolid> = holes116.iter().collect();
    let flange116_solid_owned = plate116.cut_many(&hole_refs).expect("116-face flange");
    let flange116_mesh_owned = flange116_solid_owned.tessellate(0.5, 0.35);
    let flange116_mp = flange116_solid_owned.mass_properties();
    assert_eq!(
        flange116_mp.num_faces, 116,
        "Expected exact 116-face precision flange (> 96 face cap)"
    );
    let mut flange116_doc = PartDocument::empty("Cycle2B_Flange_116Faces");
    flange116_doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut flange116_build = flange116_doc.rebuild(0.5);
    flange116_build.solid = Some(flange116_solid_owned);
    flange116_build.mesh = flange116_mesh_owned;
    flange116_build.mesh_arc = None;
    flange116_build.mass_props = flange116_mp;
    flange116_build.mass_grams =
        flange116_mp.volume_mm3 * flange116_doc.material.density_g_cm3() * 1e-3;
    flange116_build.geometry_stale = false;
    flange116_build.blocked_feature_ids.clear();

    let flange116_solid = flange116_build.solid.as_ref().expect("116-face solid");
    let t_116_auth = Instant::now();
    let r_116_auth = flange116_solid
        .verify_mesh_provenance(&flange116_build.mesh, &flange116_build.mass_props)
        .expect("116-face genuine authoritative check");
    let ms_116_auth = t_116_auth.elapsed().as_secs_f64() * 1000.0;
    assert!(r_116_auth.used_authoritative_provenance);
    let t_116_ex = Instant::now();
    let r_116_ex = verify_solid_mesh_exhaustive(
        flange116_solid,
        &flange116_build.mesh,
        &flange116_build.mass_props,
    )
    .expect("116-face genuine exhaustive check");
    let ms_116_ex = t_116_ex.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(r_116_ex.checked_faces, 116);
    let flange116_cfg = FemConfig {
        grid_resolution: 3,
        ..base_voxel_cfg.clone()
    };
    let flange116_fem =
        run_fem_analysis_for_document(&flange116_doc, &flange116_build, &flange116_cfg, &ctx)
            .expect("genuine 116-face FEM solve");
    assert_eq!(flange116_fem.status, FemStatus::Valid);

    let mut by_area: Vec<(u32, f64)> = flange116_build
        .mesh
        .faces
        .iter()
        .map(|f| (f.id, f.area_mm2))
        .collect();
    by_area.sort_unstable_by(|a, b| b.1.total_cmp(&a.1));
    let (rank105_fid, _) = by_area[104];
    let mut mesh_rank105_tampered = flange116_build.mesh.clone();
    let mut moved_105 = 0usize;
    for vi in 0..mesh_rank105_tampered.positions.len() {
        if mesh_rank105_tampered.vert_face_ids[vi] == rank105_fid {
            mutate_vertex_world_f64(&mut mesh_rank105_tampered, vi, [1.5, 0.0, 0.0]);
            moved_105 += 1;
        }
    }
    assert!(moved_105 > 0);
    let flange116_graph_base =
        EngineeringEvidenceGraph::build(&flange116_doc, &flange116_build, &sc_default);
    assert_rejected_solve_attach_release(
        "116-face rank-#105 tampered",
        &flange116_doc,
        &mut flange116_build,
        &flange116_graph_base,
        mesh_rank105_tampered,
        &flange116_fem,
        &flange116_cfg,
        &sc_default,
    );

    // === 2–4. Holed plate: non-largest triangle perturbation, missing face triangles, corrupted vert_face_ids ===
    let mut plate_doc = PartDocument::empty("Cycle2B_HoledPlate");
    plate_doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk_p = Sketch2D::new();
    sk_p.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
    let sk_p_id = plate_doc.push_feature(
        "PlateSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_p,
        },
    );
    plate_doc.push_feature(
        "PlateBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_p_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_b = Sketch2D::new();
    sk_b.add_circle(0.0, 0.0, 10.0, false);
    let sk_b_id = plate_doc.push_feature(
        "BoreSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_b,
        },
    );
    plate_doc.push_feature(
        "BoreCut",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_b_id,
            depth_mm: 24.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let mut plate_build = plate_doc.rebuild(0.25);
    let plate_fem = run_fem_analysis_for_document(&plate_doc, &plate_build, &base_voxel_cfg, &ctx)
        .expect("genuine holed plate FEM solve");
    assert_eq!(plate_fem.status, FemStatus::Valid);
    let plate_graph_base = EngineeringEvidenceGraph::build(&plate_doc, &plate_build, &sc_default);

    // Attack 2: Non-largest triangle vertex perturbed on planar top face (+Y) AND cylindrical bore
    let top_fid = plate_build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.95)
        .expect("top planar face")
        .id;
    let mut best_a2 = -1.0_f64;
    let mut best_tri = [0usize; 3];
    let mut face_verts = HashSet::new();
    for tri in plate_build.mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if plate_build.mesh.vert_face_ids[i0] != top_fid {
            continue;
        }
        face_verts.extend([i0, i1, i2]);
        let p0 = plate_build.mesh.world_position_f64(i0).unwrap();
        let p1 = plate_build.mesh.world_position_f64(i1).unwrap();
        let p2 = plate_build.mesh.world_position_f64(i2).unwrap();
        let cr = cross3(
            [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]],
            [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]],
        );
        let a2 = (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
        if a2 > best_a2 {
            best_a2 = a2;
            best_tri = [i0, i1, i2];
        }
    }
    let non_largest_vi = face_verts
        .into_iter()
        .find(|vi| !best_tri.contains(vi))
        .expect("non-largest triangle vertex on top face");
    let mut non_largest_tampered = plate_build.mesh.clone();
    mutate_vertex_world_f64(&mut non_largest_tampered, non_largest_vi, [0.0, -2.0, 0.0]);
    assert_rejected_solve_attach_release(
        "non-largest triangle perturbed (planar)",
        &plate_doc,
        &mut plate_build,
        &plate_graph_base,
        non_largest_tampered,
        &plate_fem,
        &base_voxel_cfg,
        &sc_default,
    );

    // Also non-largest triangle perturbed on the curved cylindrical bore face
    let bore_fid = plate_build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical)
        .expect("cylindrical bore face")
        .id;
    let mut best_cyl_a2 = -1.0_f64;
    let mut best_cyl_tri = [0usize; 3];
    let mut cyl_verts = HashSet::new();
    for tri in plate_build.mesh.indices.as_chunks::<3>().0 {
        let (i0, i1, i2) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
        if plate_build.mesh.vert_face_ids[i0] != bore_fid {
            continue;
        }
        cyl_verts.extend([i0, i1, i2]);
        let p0 = plate_build.mesh.world_position_f64(i0).unwrap();
        let p1 = plate_build.mesh.world_position_f64(i1).unwrap();
        let p2 = plate_build.mesh.world_position_f64(i2).unwrap();
        let cr = cross3(
            [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]],
            [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]],
        );
        let a2 = (cr[0] * cr[0] + cr[1] * cr[1] + cr[2] * cr[2]).sqrt();
        if a2 > best_cyl_a2 {
            best_cyl_a2 = a2;
            best_cyl_tri = [i0, i1, i2];
        }
    }
    let non_largest_cyl_vi = cyl_verts
        .into_iter()
        .find(|vi| !best_cyl_tri.contains(vi))
        .expect("non-largest triangle vertex on cylindrical bore");
    let mut non_largest_cyl_tampered = plate_build.mesh.clone();
    mutate_vertex_world_f64(
        &mut non_largest_cyl_tampered,
        non_largest_cyl_vi,
        [2.0, 0.0, 0.0],
    );
    assert_rejected_solve_attach_release(
        "non-largest triangle perturbed (cylindrical bore)",
        &plate_doc,
        &mut plate_build,
        &plate_graph_base,
        non_largest_cyl_tampered,
        &plate_fem,
        &base_voxel_cfg,
        &sc_default,
    );

    // Attack 3: Missing face triangles (all triangles on face #1 deleted)
    let mut missing_tris = plate_build.mesh.clone();
    missing_tris.indices = missing_tris
        .indices
        .as_chunks::<3>()
        .0
        .iter()
        .filter(|tri| missing_tris.vert_face_ids[tri[0] as usize] != 1)
        .flat_map(|tri| tri.iter().copied())
        .collect();
    assert!(missing_tris.indices.len() < plate_build.mesh.indices.len());
    assert_rejected_solve_attach_release(
        "missing face #1 triangles",
        &plate_doc,
        &mut plate_build,
        &plate_graph_base,
        missing_tris,
        &plate_fem,
        &base_voxel_cfg,
        &sc_default,
    );

    // Attack 4: Corrupted vert_face_ids on slot 1/2 vertex (cross-face AND invalid 0)
    let mut slot0_verts = HashSet::new();
    for tri in plate_build.mesh.indices.as_chunks::<3>().0 {
        slot0_verts.insert(tri[0] as usize);
    }
    let corrupt_vi = plate_build
        .mesh
        .indices
        .as_chunks::<3>()
        .0
        .iter()
        .find_map(|tri| {
            let (i1, i2) = (tri[1] as usize, tri[2] as usize);
            if !slot0_verts.contains(&i1) {
                Some(i1)
            } else if !slot0_verts.contains(&i2) {
                Some(i2)
            } else {
                None
            }
        })
        .expect("slot 1/2 vertex");
    let orig_fid = plate_build.mesh.vert_face_ids[corrupt_vi];
    let mut corrupt_cross = plate_build.mesh.clone();
    corrupt_cross.vert_face_ids[corrupt_vi] = if orig_fid == 1 { 2 } else { 1 };
    assert_rejected_solve_attach_release(
        "corrupted vert_face_ids (cross-face slot 1/2)",
        &plate_doc,
        &mut plate_build,
        &plate_graph_base,
        corrupt_cross,
        &plate_fem,
        &base_voxel_cfg,
        &sc_default,
    );
    let mut corrupt_zero = plate_build.mesh.clone();
    corrupt_zero.vert_face_ids[corrupt_vi] = 0;
    assert_rejected_solve_attach_release(
        "corrupted vert_face_ids (zero id)",
        &plate_doc,
        &mut plate_build,
        &plate_graph_base,
        corrupt_zero,
        &plate_fem,
        &base_voxel_cfg,
        &sc_default,
    );

    // === 5. Swapped equal-area small faces rejected before Solve, Attach & Release ===
    let mut twin_doc = PartDocument::empty("Cycle2B_TwinHoles");
    twin_doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk_tp = Sketch2D::new();
    sk_tp.add_rectangle(0.0, 0.0, 80.0, 40.0, false);
    let sk_tp_id = twin_doc.push_feature(
        "TwinPlateSk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_tp,
        },
    );
    twin_doc.push_feature(
        "TwinPlateBoss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_tp_id,
            depth_mm: 16.0,
            symmetric: false,
            reverse: false,
        },
    );
    for (idx, cx) in [-20.0_f64, 20.0_f64].iter().enumerate() {
        let mut sk_h = Sketch2D::new();
        sk_h.add_circle(*cx, 0.0, 5.0, false);
        let sk_h_id = twin_doc.push_feature(
            format!("HoleSk{}", idx + 1),
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk_h,
            },
        );
        twin_doc.push_feature(
            format!("HoleCut{}", idx + 1),
            FeatureKind::ExtrudeCut {
                sketch_id: sk_h_id,
                depth_mm: 24.0,
                through_all: true,
                symmetric: false,
                reverse: false,
            },
        );
    }
    let mut twin_build = twin_doc.rebuild(0.35);
    let twin_fem = run_fem_analysis_for_document(&twin_doc, &twin_build, &base_voxel_cfg, &ctx)
        .expect("genuine twin-hole FEM solve");
    let twin_graph_base = EngineeringEvidenceGraph::build(&twin_doc, &twin_build, &sc_default);
    let cyl_fids: Vec<u32> = twin_build
        .mesh
        .faces
        .iter()
        .filter(|f| f.is_cylindrical)
        .map(|f| f.id)
        .collect();
    assert_eq!(cyl_fids.len(), 2);
    let mut swapped_holes = twin_build.mesh.clone();
    for fid in &mut swapped_holes.vert_face_ids {
        if *fid == cyl_fids[0] {
            *fid = cyl_fids[1];
        } else if *fid == cyl_fids[1] {
            *fid = cyl_fids[0];
        }
    }
    assert_rejected_solve_attach_release(
        "swapped equal-area small hole faces",
        &twin_doc,
        &mut twin_build,
        &twin_graph_base,
        swapped_holes,
        &twin_fem,
        &base_voxel_cfg,
        &sc_default,
    );

    // === 6. Equal-MassProperties foreign mesh (and spoofed faces header) rejected before Solve, Attach & Release ===
    let build_cube_hole = |name: &str, plane: BasePlane| {
        let mut d = PartDocument::empty(name);
        d.material = MaterialKind::AlloySteel42CrMo4;
        let mut sk1 = Sketch2D::new();
        sk1.add_rectangle(0.0, 0.0, 20.0, 20.0, false);
        let s1 = d.push_feature(
            "CubeSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                plane_feature_id: None,
                sketch: sk1,
            },
        );
        d.push_feature(
            "CubeBoss",
            FeatureKind::ExtrudeBoss {
                sketch_id: s1,
                depth_mm: 20.0,
                symmetric: true,
                reverse: false,
            },
        );
        let mut sk2 = Sketch2D::new();
        sk2.add_circle(0.0, 0.0, 4.0, false);
        let s2 = d.push_feature(
            "HoleSk",
            FeatureKind::Sketch {
                plane: PlaneRef::new(plane, 0.0),
                plane_feature_id: None,
                sketch: sk2,
            },
        );
        d.push_feature(
            "HoleCut",
            FeatureKind::ExtrudeCut {
                sketch_id: s2,
                depth_mm: 24.0,
                symmetric: true,
                reverse: false,
                through_all: true,
            },
        );
        d
    };
    let doc_y = build_cube_hole("Cycle2B_EqualMpY", BasePlane::Top);
    let doc_z = build_cube_hole("Cycle2B_EqualMpZ", BasePlane::Front);
    let build_y = doc_y.rebuild(0.25);
    let mut build_z = doc_z.rebuild(0.25);
    assert!((build_y.mass_props.volume_mm3 - build_z.mass_props.volume_mm3).abs() < 1e-2);
    assert!(
        (build_y.mass_props.surface_area_mm2 - build_z.mass_props.surface_area_mm2).abs() < 1e-2
    );
    let fem_z = run_fem_analysis_for_document(&doc_z, &build_z, &base_voxel_cfg, &ctx)
        .expect("genuine doc_z solve");
    let z_graph_base = EngineeringEvidenceGraph::build(&doc_z, &build_z, &sc_default);
    let mut spoofed_foreign = build_y.mesh.clone();
    spoofed_foreign.faces = build_z.mesh.faces.clone();
    assert_rejected_solve_attach_release(
        "equal-MassProperties foreign mesh",
        &doc_z,
        &mut build_z,
        &z_graph_base,
        build_y.mesh.clone(),
        &fem_z,
        &base_voxel_cfg,
        &sc_default,
    );
    assert_rejected_solve_attach_release(
        "equal-MassProperties foreign mesh + spoofed faces",
        &doc_z,
        &mut build_z,
        &z_graph_base,
        spoofed_foreign,
        &fem_z,
        &base_voxel_cfg,
        &sc_default,
    );

    // === 7. Positive E2E Controls: 0 m, 250 m, 750 m floating-origin + curved surfaces + realistic Hainbuch parts ===
    for &offset_mm in &[0.0_f64, 250_000.0_f64, 750_000.0_f64] {
        let bx = BrepSolid::make_box([40.0, 20.0, 40.0], [offset_mm, 0.0, 0.0]).expect("box");
        let cyl =
            BrepSolid::make_cylinder(8.0, 28.0, [offset_mm + 20.0, -4.0, 20.0], [0.0, 1.0, 0.0])
                .expect("cyl");
        let solid = bx.cut(&cyl).expect("cut");
        let mesh = solid.tessellate(0.25, 0.30);
        let mp = solid.mass_properties();

        let t_a = Instant::now();
        let auth_rep = solid
            .verify_mesh_provenance(&mesh, &mp)
            .expect("floating-origin auth provenance");
        let a_ms = t_a.elapsed().as_secs_f64() * 1000.0;
        assert!(auth_rep.used_authoritative_provenance);

        let t_e = Instant::now();
        let ex_rep = verify_solid_mesh_exhaustive(&solid, &mesh, &mp)
            .expect("floating-origin exhaustive verification");
        let e_ms = t_e.elapsed().as_secs_f64() * 1000.0;
        assert!(!ex_rep.used_authoritative_provenance);
        assert_eq!(ex_rep.checked_faces, mp.num_faces);
        assert_eq!(ex_rep.checked_vertices, mesh.positions.len() as u64);
        assert_eq!(ex_rep.checked_triangles, (mesh.indices.len() / 3) as u64);

        let mut dummy_doc = PartDocument::empty(format!("Pos_{offset_mm:.0}"));
        dummy_doc.material = MaterialKind::AlloySteel42CrMo4;
        let snap = FemSolveSnapshot::capture_from_parts(
            &dummy_doc,
            false,
            &[],
            &solid,
            Arc::new(mesh),
            mp,
            TnpRegistry::new(),
        )
        .expect("floating-origin snapshot capture");
        assert!(snap.tessellation_provenance().is_some());
        let solved = run_fem_analysis_on_snapshot(&snap, &base_voxel_cfg, &ctx)
            .expect("floating-origin snapshot solve");
        assert_eq!(solved.status, FemStatus::Valid);
        assert!(solved.verify_integrity_detailed().valid);
        eprintln!(
            "[Cycle2B E2E Pos FloatingOrigin] offset={offset_mm:.0} mm | faces={} tris={} | auth={a_ms:.3} ms | exhaustive={e_ms:.3} ms (max_v_err={:.3e} mm)",
            mp.num_faces,
            ex_rep.checked_triangles,
            ex_rep.max_vertex_error_mm
        );
    }

    // Curved surfaces: filleted block + revolved cone/cylinder/torus mandrel
    let curved_box = BrepSolid::make_box([40.0, 30.0, 40.0], [0.0; 3]).expect("curved_box");
    let edges4: Vec<u32> = curved_box
        .tessellate(0.5, 0.35)
        .edges
        .iter()
        .take(4)
        .map(|e| e.id)
        .collect();
    let filleted = curved_box.fillet(&edges4, 3.0).expect("fillet");
    let filleted_auth = filleted
        .tessellate_authoritative(0.2, 0.25)
        .expect("fillet auth");
    let filleted_mp = filleted.mass_properties();
    let f_ex = verify_solid_mesh_exhaustive(&filleted, filleted_auth.mesh(), &filleted_mp)
        .expect("filleted exhaustive");
    assert_eq!(f_ex.checked_faces, filleted_mp.num_faces);

    let cone_profile = vec![
        [10.0, 0.0],
        [28.0, 0.0],
        [28.0, 12.0],
        [18.0, 36.0],
        [10.0, 36.0],
    ];
    let cone_base = BrepSolid::revolve_polygon(
        hainbuch_kernel::PlaneFrame::front(),
        &cone_profile,
        [0.0; 3],
        [0.0, 1.0, 0.0],
        360.0,
    )
    .expect("revolve cone");
    let circ_edge: Vec<u32> = cone_base
        .tessellate(0.2, 0.25)
        .edges
        .iter()
        .filter(|e| e.is_circular && e.radius_mm > 20.0)
        .take(1)
        .map(|e| e.id)
        .collect();
    let cone_torus = cone_base
        .fillet(&circ_edge, 2.0)
        .expect("torus fillet on cone");
    let cone_auth = cone_torus
        .tessellate_authoritative(0.2, 0.25)
        .expect("cone auth");
    let cone_mp = cone_torus.mass_properties();
    assert!(cone_auth
        .mesh()
        .faces
        .iter()
        .any(|f| f.surface_type == SurfaceKind::Cone));
    assert!(cone_auth
        .mesh()
        .faces
        .iter()
        .any(|f| f.surface_type == SurfaceKind::Torus));
    let t_ct_auth = Instant::now();
    let ct_auth_rep = cone_torus
        .verify_mesh_provenance(cone_auth.mesh(), &cone_mp)
        .expect("cone+torus auth");
    let ct_auth_ms = t_ct_auth.elapsed().as_secs_f64() * 1000.0;
    assert!(ct_auth_rep.used_authoritative_provenance);
    let t_ct_ex = Instant::now();
    let ct_ex = verify_solid_mesh_exhaustive(&cone_torus, cone_auth.mesh(), &cone_mp)
        .expect("cone+torus exhaustive");
    let ct_ex_ms = t_ct_ex.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(ct_ex.checked_faces, cone_mp.num_faces);
    eprintln!(
        "[Cycle2B E2E Pos Curved] filleted={} faces | cone+cyl+torus={} faces, {} tris | auth={ct_auth_ms:.3} ms | exhaustive={ct_ex_ms:.3} ms",
        filleted_mp.num_faces,
        cone_mp.num_faces,
        ct_ex.checked_triangles
    );

    // Realistic Hainbuch part 1: Hainbuch_Spannflansch_DN110 (full provenance + exhaustive + Solve + Attach)
    let flange_doc = PartDocument::sample_hainbuch_flange();
    let flange_build = flange_doc.rebuild(0.25);
    let flange_solid = flange_build.solid.as_ref().expect("Spannflansch solid");
    let t_sf_a = Instant::now();
    let sf_a = flange_solid
        .verify_mesh_provenance(&flange_build.mesh, &flange_build.mass_props)
        .expect("Spannflansch auth");
    let sf_a_ms = t_sf_a.elapsed().as_secs_f64() * 1000.0;
    assert!(sf_a.used_authoritative_provenance);
    let t_sf_e = Instant::now();
    let sf_e =
        verify_solid_mesh_exhaustive(flange_solid, &flange_build.mesh, &flange_build.mass_props)
            .expect("Spannflansch exhaustive");
    let sf_e_ms = t_sf_e.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(sf_e.checked_faces, flange_build.mass_props.num_faces);
    let flange_cfg = FemConfig {
        material: flange_doc.material,
        ..base_voxel_cfg.clone()
    };
    let flange_fem = run_fem_analysis_for_document(&flange_doc, &flange_build, &flange_cfg, &ctx)
        .expect("Spannflansch FEM solve");
    assert_eq!(flange_fem.status, FemStatus::Valid);
    let mut flange_graph = EngineeringEvidenceGraph::build(&flange_doc, &flange_build, &sc_default);
    flange_graph
        .attach_fem_evidence(&flange_doc, &flange_build, &flange_fem, &flange_cfg, 1.5)
        .expect("Spannflansch FEM attach");
    assert_eq!(
        flange_graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid
    );

    // Realistic Hainbuch part 2: examples/toplus_65_spannfutter_iso702.hcad (525 faces!)
    let workspace_root = Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root");
    let toplus_path = workspace_root
        .join("examples")
        .join("toplus_65_spannfutter_iso702.hcad");
    let toplus_doc =
        PartDocument::load_from_file(&toplus_path).expect("load toplus_65_spannfutter_iso702.hcad");
    let toplus_build = toplus_doc.rebuild(0.25);
    let toplus_solid = toplus_build.solid.as_ref().expect("TOPlus 65 solid");
    assert!(
        toplus_build.mass_props.num_faces >= 500,
        "Expected >= 500 faces on toplus_65_spannfutter_iso702, got {}",
        toplus_build.mass_props.num_faces
    );
    let t_tp_a = Instant::now();
    let tp_a = toplus_solid
        .verify_mesh_provenance(&toplus_build.mesh, &toplus_build.mass_props)
        .expect("TOPlus 65 auth");
    let tp_a_ms = t_tp_a.elapsed().as_secs_f64() * 1000.0;
    assert!(tp_a.used_authoritative_provenance);
    let t_tp_e = Instant::now();
    let tp_e =
        verify_solid_mesh_exhaustive(toplus_solid, &toplus_build.mesh, &toplus_build.mass_props)
            .expect("TOPlus 65 exhaustive");
    let tp_e_ms = t_tp_e.elapsed().as_secs_f64() * 1000.0;
    assert_eq!(tp_e.checked_faces, toplus_build.mass_props.num_faces);
    let tp_snap = FemSolveSnapshot::capture(&toplus_doc, &toplus_build)
        .expect("TOPlus 65 authoritative snapshot capture");
    assert!(tp_snap.tessellation_provenance().is_some());

    eprintln!(
        "[Cycle2B E2E Pos Hainbuch] 116-face ({} tris): auth={ms_116_auth:.3}ms ex={ms_116_ex:.3}ms | DN110 ({} faces, {} tris): auth={sf_a_ms:.3}ms ex={sf_e_ms:.3}ms | TOPlus65 ({} faces, {} tris): auth={tp_a_ms:.3}ms ex={tp_e_ms:.3}ms",
        r_116_ex.checked_triangles,
        sf_e.checked_faces,
        sf_e.checked_triangles,
        tp_e.checked_faces,
        tp_e.checked_triangles
    );
}

#[test]
fn cycle2b_e2e_clamping_gum_rss_vs_deterministic_worst_case_report_and_release() {
    use hainbuch_core::clamping::{analyze_clamping_system, ClampingSystemConfig, ClampingVerdict};
    use hainbuch_core::engineering::{
        evaluate_coupled_engineering_envelope, ForceN, LengthMm, ManufacturerSpecBinding, Rpm,
        TorqueNm, VerificationVerdict,
    };
    use hainbuch_core::evidence::NODE_CLAMPING;

    let sym_doc = build_sym_chuck_doc(MaterialKind::AlloySteel42CrMo4);
    let sym_build = sym_doc.rebuild(0.2);

    // === 1. Grip-Limited: Nominal Pass + GUM-RSS Pass + Deterministic Worst-Case Fail ===
    let sc_grip = EngineeringScenario {
        operating_rpm: Rpm(6_000.0),
        manufacturer_max_rpm: Some(Rpm(8_000.0)),
        axial_draw_force: ForceN(35_000.0),
        cone_half_angle_deg: 15.0,
        cutting_torque: TorqueNm(112.0),
        axial_cutting_force: ForceN(1_500.0),
        workpiece_od: LengthMm(40.0),
        workpiece_id: LengthMm(0.0),
        workpiece_material: MaterialKind::AlloySteel42CrMo4,
        workpiece_friction_mu: 0.20,
        friction_uncertainty_pct: 25.0,
        ..EngineeringScenario::default()
    };
    let graph_grip = EngineeringEvidenceGraph::build(&sym_doc, &sym_build, &sc_grip);
    let rep_grip = &graph_grip
        .artifacts
        .clamping
        .as_ref()
        .expect("grip clamping artifact")
        .result;
    let env_grip = evaluate_coupled_engineering_envelope(&sym_doc, &sym_build, &sc_grip);

    assert!(rep_grip.operating_point.grip_safety_factor >= 2.0);
    assert!(rep_grip.gum_rss_grip_safety_factor >= 2.0);
    assert_eq!(rep_grip.gum_rss_verdict, ClampingVerdict::Pass);
    assert!(rep_grip.worst_case_grip_safety_factor < 2.0);
    assert!(!rep_grip.worst_case_grip_passed);
    assert!(!rep_grip.worst_case_passed);
    assert_eq!(rep_grip.verdict, ClampingVerdict::Fail);
    assert!(!rep_grip.passed);
    assert!(rep_grip.rss_pass_but_worst_case_fail);
    assert_eq!(
        graph_grip.nodes[NODE_CLAMPING].verdict,
        VerificationVerdict::Fail
    );
    assert_ne!(
        graph_grip.nodes[NODE_CLAMPING].validation,
        ValidationLevel::PhysicallyValidated,
        "Software clamping must never claim PhysicallyValidated"
    );
    assert!(!graph_grip.release_allowed);
    assert!(!env_grip.passed && env_grip.clamping_verdict == VerificationVerdict::Fail);
    let dec_grip = graph_grip.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec_grip.release_allowed);
    assert_eq!(dec_grip.verdict, VerificationVerdict::Fail);
    assert!(
        dec_grip
            .policy_report
            .violations
            .iter()
            .any(|v| v.node_id == NODE_CLAMPING && v.code == "CLAMPING_WORST_CASE_FAILED"),
        "Expected CLAMPING_WORST_CASE_FAILED on grip RSS-pass/WC-fail: {:?}",
        dec_grip.policy_report.violations
    );

    // === 2a. Crush-Limited Standalone Report: Thin Al6061 Tube Nominal Pass + GUM-RSS Pass + WC Fail ===
    let crush_cfg = ClampingSystemConfig {
        axial_draw_force_n: 18_500.0,
        cone_half_angle_deg: 15.0,
        cone_friction_mu: 0.14,
        guide_friction_mu: 0.10,
        collet_return_force_n: 0.0,
        workpiece_od_mm: 50.0,
        workpiece_id_mm: 46.0,
        clamping_length_mm: 35.0,
        workpiece_material: MaterialKind::Aluminum6061,
        chuck_material: MaterialKind::AlloySteel42CrMo4,
        workpiece_friction_mu: 0.25,
        cutting_torque_nm: 25.0,
        axial_cutting_force_n: 200.0,
        delta_temp_c: 0.0,
        operating_rpm: 1_500.0,
        max_rpm: 8_000.0,
        min_safety_factor: 2.0,
        friction_uncertainty_pct: 15.0,
        drawbar_force_uncertainty_pct: Some(6.0),
        temp_uncertainty_c: Some(15.0),
        ..Default::default()
    };
    let rep_crush = analyze_clamping_system(&crush_cfg).expect("thin-wall crush analysis");
    assert!(rep_crush.gum_rss_crush_safety_factor >= 1.25);
    assert_eq!(rep_crush.gum_rss_verdict, ClampingVerdict::Pass);
    assert!(rep_crush.worst_case_crush_safety_factor < 1.25);
    assert!(!rep_crush.worst_case_crush_passed);
    assert!(!rep_crush.worst_case_passed);
    assert_eq!(rep_crush.verdict, ClampingVerdict::Fail);
    assert!(!rep_crush.passed);
    assert!(rep_crush.rss_pass_but_worst_case_fail);

    // === 2b. Force-Limited E2E (Evidence Graph + Coupled Envelope Parity): ManufacturerSpecBinding.max_clamping_force_n ===
    let sc_base = EngineeringScenario::default();
    let base_graph = EngineeringEvidenceGraph::build(&sym_doc, &sym_build, &sc_base);
    let base_rep = &base_graph
        .artifacts
        .clamping
        .as_ref()
        .expect("base clamping")
        .result;
    let fmax_gap = 0.5
        * (base_rep.gum_rss_static_radial_force_upper_n
            + base_rep.worst_case_static_radial_force_n);
    assert!(
        base_rep.gum_rss_static_radial_force_upper_n < fmax_gap
            && fmax_gap < base_rep.worst_case_static_radial_force_n
    );
    let sc_force = EngineeringScenario {
        manufacturer_spec: Some(
            ManufacturerSpecBinding {
                manufacturer: "HAINBUCH GmbH".into(),
                product_family: "TOPlus".into(),
                product_code: "TOPlus-mini-65".into(),
                product_revision: "Rev.2026".into(),
                datasheet_ref: "DS-TOPLUS-65-2026".into(),
                spec_sha256: String::new(),
                max_rpm: Rpm(8_000.0),
                max_axial_draw_force_n: ForceN(55_000.0),
                max_clamping_force_n: Some(ForceN(fmax_gap)),
                min_workpiece_od_mm: Some(LengthMm(4.0)),
                max_workpiece_od_mm: Some(LengthMm(65.0)),
                provenance:
                    hainbuch_core::engineering::ManufacturerSpecProvenance::SyntheticTestFixture {
                        fixture_id: "fem_model_binding_lab-force-gap".into(),
                    },
            }
            .with_computed_hash(),
        ),
        ..EngineeringScenario::default()
    };
    let graph_force = EngineeringEvidenceGraph::build(&sym_doc, &sym_build, &sc_force);
    let rep_force = &graph_force
        .artifacts
        .clamping
        .as_ref()
        .expect("force clamping")
        .result;
    let env_force = evaluate_coupled_engineering_envelope(&sym_doc, &sym_build, &sc_force);
    let env_force_rep = env_force.clamping.as_ref().expect("env force clamping");

    assert_eq!(rep_force.gum_rss_verdict, ClampingVerdict::Pass);
    assert!(!rep_force.worst_case_force_limit_passed);
    assert!(!rep_force.worst_case_passed);
    assert_eq!(rep_force.verdict, ClampingVerdict::Fail);
    assert!(rep_force.rss_pass_but_worst_case_fail);
    assert_eq!(
        graph_force.nodes[NODE_CLAMPING].verdict,
        VerificationVerdict::Fail
    );
    assert_ne!(
        graph_force.nodes[NODE_CLAMPING].validation,
        ValidationLevel::PhysicallyValidated
    );
    assert!(!graph_force.release_allowed);
    let dec_force = graph_force.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec_force.release_allowed);
    assert_eq!(dec_force.verdict, VerificationVerdict::Fail);
    assert!(dec_force
        .policy_report
        .violations
        .iter()
        .any(|v| v.node_id == NODE_CLAMPING && v.code == "CLAMPING_WORST_CASE_FAILED"));

    // Verify coupled engineering envelope (engineering.rs) agrees 100% with EvidenceGraph on worst-case force limit!
    assert!(
        !env_force.passed && env_force.clamping_verdict == VerificationVerdict::Fail,
        "evaluate_coupled_engineering_envelope MUST reject ManufacturerSpecBinding.max_clamping_force_n using worst_case_static_radial_force_n"
    );
    assert_eq!(env_force_rep.verdict, ClampingVerdict::Fail);
    assert!(!env_force_rep.worst_case_force_limit_passed);
    assert!(
        (env_force_rep.worst_case_static_radial_force_n
            - rep_force.worst_case_static_radial_force_n)
            .abs()
            < 1e-6
    );

    // === 2c. Defense-in-depth tamper test: forged ClampingVerdict::Pass while !worst_case_passed ===
    let mut tampered_grip_graph = graph_grip.clone();
    if let Some(ref mut art) = tampered_grip_graph.artifacts.clamping {
        art.result.verdict = ClampingVerdict::Pass;
        art.result.passed = true;
    }
    tampered_grip_graph.recompute_certificate();
    assert!(tampered_grip_graph.verify_certificate_integrity());
    let dec_tampered = tampered_grip_graph.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec_tampered.release_allowed);
    assert_eq!(dec_tampered.verdict, VerificationVerdict::Fail);
    assert!(dec_tampered
        .policy_report
        .violations
        .iter()
        .any(|v| v.node_id == NODE_CLAMPING && v.code == "CLAMPING_WORST_CASE_FAILED"));

    // === 3. Positive Worst-Case-Passing Control: SF_wc < SF_gum_rss < SF_nom ===
    let env_ok = evaluate_coupled_engineering_envelope(&sym_doc, &sym_build, &sc_base);
    assert_eq!(base_rep.verdict, ClampingVerdict::Pass);
    assert_eq!(base_rep.gum_rss_verdict, ClampingVerdict::Pass);
    assert!(base_rep.worst_case_passed);
    assert!(!base_rep.rss_pass_but_worst_case_fail);
    assert!(
        base_rep.worst_case_grip_safety_factor >= 2.0
            && base_rep.worst_case_grip_safety_factor < base_rep.gum_rss_grip_safety_factor
            && base_rep.gum_rss_grip_safety_factor < base_rep.operating_point.grip_safety_factor,
        "Strict ordering 2.0 <= SF_wc < SF_gum_rss < SF_nom violated: wc={:.4}, rss={:.4}, nom={:.4}",
        base_rep.worst_case_grip_safety_factor,
        base_rep.gum_rss_grip_safety_factor,
        base_rep.operating_point.grip_safety_factor
    );
    assert!(base_rep.worst_case_crush_safety_factor < base_rep.gum_rss_crush_safety_factor);
    assert_eq!(
        base_graph.nodes[NODE_CLAMPING].verdict,
        VerificationVerdict::Pass
    );
    assert_ne!(
        base_graph.nodes[NODE_CLAMPING].validation,
        ValidationLevel::PhysicallyValidated
    );
    assert!(base_graph.release_allowed);
    let dec_ok = base_graph.evaluate_release(&ValidationPolicy::concept_design());
    assert!(dec_ok.release_allowed);
    assert!(env_ok.passed && env_ok.clamping_verdict == VerificationVerdict::Pass);

    eprintln!(
        "[Cycle2B E2E Clamping] Grip(FAIL): nom={:.4} rss={:.4} wc={:.4} | Crush(FAIL): rss={:.4} wc={:.4} (F_r0_wc={:.1}N) | ForceLim(FAIL): rss={:.1}N lim={:.1}N wc={:.1}N | PosCtrl(PASS): wc={:.4} < rss={:.4} < nom={:.4}",
        rep_grip.operating_point.grip_safety_factor,
        rep_grip.gum_rss_grip_safety_factor,
        rep_grip.worst_case_grip_safety_factor,
        rep_crush.gum_rss_crush_safety_factor,
        rep_crush.worst_case_crush_safety_factor,
        rep_crush.worst_case_static_radial_force_n,
        rep_force.gum_rss_static_radial_force_upper_n,
        fmax_gap,
        rep_force.worst_case_static_radial_force_n,
        base_rep.worst_case_grip_safety_factor,
        base_rep.gum_rss_grip_safety_factor,
        base_rep.operating_point.grip_safety_factor
    );
}

#[test]
fn hainbuch_spannflansch_dn110_original_r1_fillets_tet10_vs_calculix() {
    use std::time::Instant;

    // ORIGINAL un-defeatured Hainbuch_Spannflansch_DN110 WITH Verrundung1 (R1.0 mm) ENABLED!
    let doc_r1 = PartDocument::sample_hainbuch_flange();
    let fillet_feat = doc_r1
        .features
        .last()
        .expect("Verrundung1 fillet feature present");
    assert!(
        matches!(
            fillet_feat.kind,
            FeatureKind::Fillet { radius_mm, .. } if (radius_mm - 1.0).abs() < 1e-9
        ) && !fillet_feat.suppressed,
        "Original R1.0 mm Verrundung1 fillet MUST be enabled (zero defeaturing!)"
    );
    let out_r1 = doc_r1.rebuild(0.25);
    assert!(out_r1.solid.is_some() && !out_r1.geometry_stale);
    let solid_r1 = out_r1.solid.as_ref().expect("DN110 R1.0 solid");
    assert_eq!(
        out_r1.mass_props.num_faces, 54,
        "Original un-defeatured DN110 R1.0 must retain all 54 B-Rep faces"
    );

    // Reference volume of defeatured (no-fillet) model solely to verify zero silent defeaturing!
    let mut doc_defeat = PartDocument::sample_hainbuch_flange();
    if let Some(last) = doc_defeat.features.last_mut() {
        if matches!(last.kind, FeatureKind::Fillet { .. }) {
            last.suppressed = true;
        }
    }
    let out_defeat = doc_defeat.rebuild(0.25);
    let v_brep_r1 = out_r1.mass_props.volume_mm3;
    let v_brep_defeat = out_defeat.mass_props.volume_mm3;
    assert!(
        (v_brep_defeat - v_brep_r1).abs() > 200.0,
        "Expected measurable fillet volume difference (> 200 mm^3), got {:.2}",
        v_brep_defeat - v_brep_r1
    );

    let ctx = JobContext::new();
    let applied_force_n = [4_000.0_f64, -6_000.0_f64, 2_000.0_f64];
    let applied_norm =
        (applied_force_n[0].powi(2) + applied_force_n[1].powi(2) + applied_force_n[2].powi(2))
            .sqrt();
    let cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: applied_force_n,
        ..FemConfig::default()
    };

    let ccx_bin = resolve_ccx_for_lab_test(
        "hainbuch_spannflansch_dn110_original_r1_fillets_tet10_vs_calculix",
    );

    // Test BOTH clmax=16.0 mm (exact 17,152-element Baseline 3743a17 failure case with 2 Gauss +
    // 176 corner inversions!) AND clmax=20.0 mm (53,358 DOFs -> Direct Supernodal Cholesky LL^T!)
    for &clmax_mm in &[16.0_f64, 20.0_f64] {
        let problem = build_discrete_tet10_problem(
            solid_r1,
            &out_r1.mesh,
            &out_r1.mass_props,
            &cfg,
            Some(&out_r1.tnp_registry),
            Some(clmax_mm),
            &ctx,
        )
        .unwrap_or_else(|e| {
            panic!("Controlled Tet10 build MUST succeed on original DN110 R1.0 at clmax={clmax_mm}: {e}")
        });

        let audit = problem.audit_jacobians();
        let num_elems = problem.tets.len();
        let num_nodes = problem.node_coords.len();
        let num_dofs = num_nodes * 3;
        let vol_err_vs_r1_pct = (audit.volume_mm3 - v_brep_r1) / v_brep_r1 * 100.0;
        let vol_err_vs_defeat_pct = (audit.volume_mm3 - v_brep_defeat) / v_brep_defeat * 100.0;

        assert_eq!(
            audit.total_invalid_elements, 0,
            "DN110 R1.0 clmax={clmax_mm}: expected 0 invalid Tet10 elements, got {:?}",
            audit
        );
        assert_eq!(audit.inverted_linear_elements, 0);
        assert_eq!(audit.inverted_gauss_elements, 0);
        assert_eq!(audit.inverted_corner_elements, 0);
        assert_eq!(audit.certified_positive_elements, num_elems);
        assert_eq!(audit.certified_inverted_elements, 0);
        assert_eq!(audit.inconclusive_elements, 0);
        assert!(
            audit.min_bernstein_lb.is_finite() && audit.min_bernstein_lb > 0.0,
            "DN110 R1.0 clmax={clmax_mm}: expected strictly positive certified Bernstein LB, got {:?}",
            audit
        );
        assert!(
            audit.min_linear_scaled_jacobian > 0.0 && audit.min_quadratic_scaled_jacobian > 0.0,
            "DN110 R1.0 clmax={clmax_mm}: expected strictly positive Jacobians, got {:?}",
            audit
        );
        // Proves ZERO silent defeaturing: V_tet10 matches ORIGINAL V_brep (with R1.0 fillets)
        // to < 0.05%, strictly closer than defeatured V_brep (~0.14% larger)!
        assert!(
            vol_err_vs_r1_pct.abs() < 0.05
                && (audit.volume_mm3 - v_brep_r1).abs() * 5.0
                    < (audit.volume_mm3 - v_brep_defeat).abs(),
            "DN110 R1.0 clmax={clmax_mm}: Tet10 volume {:.2} must accurately preserve original R1.0 B-Rep {:.2} (not defeatured {:.2})",
            audit.volume_mm3,
            v_brep_r1,
            v_brep_defeat
        );

        let hb_sol = solve_discrete_tet10_problem(&problem, &out_r1.mesh, &ctx)
            .unwrap_or_else(|e| panic!("DN110 R1.0 solve failed at clmax={clmax_mm}: {e}"));
        assert_eq!(hb_sol.result.status, FemStatus::Valid);
        assert!(hb_sol.result.converged);
        let q = hb_sol
            .result
            .quality
            .as_ref()
            .expect("Tet10 quality report");
        assert_eq!(q.inverted_elements, 0);
        assert!(q.min_scaled_jacobian > 0.0);
        assert!(
            hb_sol.solver_stats.relative_residual.is_finite()
                && hb_sol.solver_stats.relative_residual <= 1e-10,
            "DN110 R1.0 clmax={clmax_mm}: linear residual exceeded 1e-10: {:.3e}",
            hb_sol.solver_stats.relative_residual
        );
        assert!(
            hb_sol.result.equilibrium_error_rel < 1e-4
                && hb_sol.result.moment_equilibrium_error_rel < 1e-4,
            "DN110 R1.0 clmax={clmax_mm}: 6-DOF equilibrium failed: force={:.3e}, moment={:.3e}",
            hb_sol.result.equilibrium_error_rel,
            hb_sol.result.moment_equilibrium_error_rel
        );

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

        eprintln!(
            "\n=== ORIGINAL UN-DEFEATURED DN110 WITH R1.0 FILLETS (54 faces, clmax={clmax_mm:.1} mm) ==="
        );
        eprintln!(
            "Mesh: {num_elems} Tet10 elems | {num_nodes} nodes | {num_dofs} DOFs | inv_lin={} inv_gp={} inv_corner={} | min_lin_sj={:.4} min_quad_sj={:.4} | V_tet10={:.2} vs V_brep_R1={:.2} ({vol_err_vs_r1_pct:+.4}%, vs defeatured {vol_err_vs_defeat_pct:+.4}%) | Gmsh={:.2} ms",
            audit.inverted_linear_elements,
            audit.inverted_gauss_elements,
            audit.inverted_corner_elements,
            audit.min_linear_scaled_jacobian,
            audit.min_quadratic_scaled_jacobian,
            audit.volume_mm3,
            v_brep_r1,
            problem.meshing_ms
        );
        eprintln!(
            "Hainbuch: solver={} (iters={}, lin_res={:.2e}, solve={:.2} ms [asm={:.2}/lin={:.2}/post={:.2}]) | max||u||={:.6} mm | max_vm={:.2} MPa | U={hb_energy_mj:.6} mJ | ForceEq={:.2e} | MomentEq={:.2e}",
            hb_sol.solver_stats.solver_name,
            hb_sol.solver_stats.iterations,
            hb_sol.solver_stats.relative_residual,
            hb_sol.result.solve_ms,
            hb_sol.solver_stats.assembly_ms,
            hb_sol.solver_stats.linear_solve_ms,
            hb_sol.solver_stats.post_ms,
            hb_sol.result.max_displacement_mm,
            hb_sol.result.max_von_mises_mpa,
            hb_sol.result.equilibrium_error_rel,
            hb_sol.result.moment_equilibrium_error_rel
        );

        if ccx_bin.is_some() {
            let tmp_dir = std::env::temp_dir().join(format!(
                "hainbuch_dn110_r1_same_mesh_{}_{}",
                std::process::id(),
                clmax_mm as u32
            ));
            let _ = std::fs::remove_dir_all(&tmp_dir);
            std::fs::create_dir_all(&tmp_dir).expect("create dn110 r1 temp dir");
            let inp_src =
                export_discrete_tet10_to_calculix_inp(&problem).expect("export DN110 R1.0 .inp");
            let inp_path = tmp_dir.join("dn110_r1_same.inp");
            std::fs::write(&inp_path, inp_src.as_bytes()).expect("write DN110 R1.0 .inp");

            let t_wall = Instant::now();
            let ccx = hainbuch_core::tolerance_scan::run_calculix_solver(&inp_path, 180)
                .expect("run live ccx on original DN110 R1.0");
            let wall_ms = t_wall.elapsed().as_secs_f64() * 1000.0;
            assert!(
                ccx.converged && ccx.exit_code == 0,
                "ccx failed on original DN110 R1.0 (clmax={clmax_mm}): exit={}, tail={}",
                ccx.exit_code,
                ccx.stdout_tail
            );
            let frd_txt = std::fs::read_to_string(inp_path.with_extension("frd"))
                .expect("read DN110 R1.0 .frd");
            let dat_txt = std::fs::read_to_string(inp_path.with_extension("dat"))
                .expect("read DN110 R1.0 .dat");
            let disp_map =
                hainbuch_core::tolerance_scan::parse_calculix_frd_nodal_displacements(&frd_txt);
            let rf_ccx =
                hainbuch_core::tolerance_scan::parse_calculix_dat_total_reaction_force(&dat_txt)
                    .expect("ccx DN110 R1.0 RF");
            let int_ms =
                hainbuch_core::tolerance_scan::parse_calculix_stdout_total_time_s(&ccx.stdout_tail)
                    .map(|s| s * 1000.0)
                    .unwrap_or(wall_ms);

            assert_eq!(disp_map.len(), num_nodes);
            let mut ccx_max_u = 0.0_f64;
            let mut max_nodal_diff_mm = 0.0_f64;
            let mut ccx_energy_sum = 0.0_f64;
            for nid in 0..num_nodes {
                let u_ccx = disp_map
                    .get(&(nid + 1))
                    .copied()
                    .expect("missing node in DN110 R1.0 .frd");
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
            let ccx_force_eq = ((rf_ccx[0] + applied_force_n[0]).powi(2)
                + (rf_ccx[1] + applied_force_n[1]).powi(2)
                + (rf_ccx[2] + applied_force_n[2]).powi(2))
            .sqrt()
                / applied_norm;
            let du_pct = (hb_sol.result.max_displacement_mm - ccx_max_u) / ccx_max_u * 100.0;
            let denergy_pct = (hb_energy_mj - ccx_energy_mj) / ccx_energy_mj * 100.0;
            let max_nodal_diff_pct = max_nodal_diff_mm / ccx_max_u.max(1e-12) * 100.0;

            eprintln!(
                "CalculiX ccx_2.23: wall={wall_ms:.2} ms | int={int_ms:.2} ms | max||u||={ccx_max_u:.6} mm | U={ccx_energy_mj:.6} mJ | ForceEq={ccx_force_eq:.2e}"
            );
            eprintln!(
                "Delta HB vs CCX (DN110 R1.0 clmax={clmax_mm:.1}): d_u={du_pct:+.5}% | max_nodal_diff={max_nodal_diff_mm:.3e} mm ({max_nodal_diff_pct:.5}%) | d_U={denergy_pct:+.5}% | HB_RF={:?} | CCX_RF={:?}",
                hb_sol.result.reaction_force_n, rf_ccx
            );
            assert!(
                du_pct.abs() < 0.05 && denergy_pct.abs() < 0.05 && max_nodal_diff_pct < 0.05,
                "Original DN110 R1.0 vs CalculiX discrepancy exceeded 0.05%: d_u={du_pct:+.5}%, max_nodal={max_nodal_diff_pct:.5}%, d_U={denergy_pct:+.5}%"
            );
            assert!(
                ccx_force_eq < 1e-4,
                "CalculiX force equilibrium residual too high on DN110 R1.0: {ccx_force_eq:.3e}"
            );
            let _ = std::fs::remove_dir_all(&tmp_dir);
        }
    }

    // Also verify end-to-end document-bound Schema v3 solve on ORIGINAL DN110 R1.0!
    let doc_fem = run_fem_analysis_for_document(&doc_r1, &out_r1, &cfg, &ctx)
        .expect("document-bound Tet10 solve on original DN110 R1.0");
    assert_eq!(doc_fem.status, FemStatus::Valid);
    assert!(doc_fem.verify_integrity());
    let cert = doc_fem.integrity.as_ref().expect("v3 cert");
    assert_eq!(
        cert.provenance_trust,
        Some(hainbuch_kernel::MeshProvenanceTrust::AuthoritativeCoupled)
    );
    let t10_cert = cert
        .tet10_jacobian_cert
        .as_ref()
        .expect("Tet10 solve MUST seal whole-element Bernstein Jacobian certificate");
    assert!(
        t10_cert.all_certified_positive(),
        "Document-bound DN110 R1.0 Tet10 MUST be 100% CertifiedPositive: {t10_cert:?}"
    );
    assert_eq!(t10_cert.certified_inverted_elements, 0);
    assert_eq!(t10_cert.inconclusive_elements, 0);
    let q = doc_fem.quality.as_ref().expect("quality report");
    assert_eq!(q.inverted_elements, 0);
    assert!(q.min_scaled_jacobian > 0.0);
}

#[test]
fn cold_external_provenance_exploratory_allowed_but_blocked_from_release_e2e() {
    use hainbuch_core::evidence::{ValidationPolicy, NODE_THERMAL_FEM};
    use hainbuch_core::fem::{
        run_thermal_analysis_on_snapshot, ThermalFemConfig,
        FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE,
    };
    use hainbuch_kernel::{MeshProvenanceTrust, RenderMesh, SurfaceKind};

    // Build a clean cylindrical Hainbuch part (R=15 mm, H=30 mm, 42CrMo4) via parametric rebuild
    let mut doc = PartDocument::empty("Cyl_Provenance_Gate_R15_H30");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 15.0, false);
    let sk_id = doc.push_feature(
        "Skizze1 (Zylinder R15)",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Austragen1 (H30)",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    let auth_build = doc.rebuild(0.15);
    assert!(auth_build.solid.is_some() && !auth_build.geometry_stale);
    let solid = auth_build.solid.as_ref().expect("cyl solid");

    let ctx = JobContext::new();
    let fem_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [250.0, 0.0, 0.0],
        ..FemConfig::default()
    };
    let thermal_cfg = ThermalFemConfig::from_fem_config(
        FemConfig {
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            ..FemConfig::default()
        },
        100.0,
        20.0,
        42.0,
    );

    // Scenario that passes all 5 core engineering checks cleanly so FEM provenance is isolated
    let sc = EngineeringScenario {
        min_wall: hainbuch_core::engineering::LengthMm(1.0),
        operating_rpm: hainbuch_core::engineering::Rpm(2_000.0),
        cutting_torque: hainbuch_core::engineering::TorqueNm(10.0),
        axial_cutting_force: hainbuch_core::engineering::ForceN(200.0),
        axial_draw_force: hainbuch_core::engineering::ForceN(15_000.0),
        workpiece_od: hainbuch_core::engineering::LengthMm(20.0),
        workpiece_id: hainbuch_core::engineering::LengthMm(0.0),
        target_max_tir_um: 100.0,
        ..EngineeringScenario::default()
    };

    // Release-grade FEM policy (requires verified FEM + forbids voxel fallback, software level allowed)
    let mut release_fem_policy = ValidationPolicy::concept_design();
    release_fem_policy.name = "release_grade_fem_gate".into();
    release_fem_policy.forbid_voxel_fem_fallback = true;
    release_fem_policy.require_verified_fem = true;
    release_fem_policy.require_verified_thermal_fem = true;

    // === 1. Authoritative Coupled Mesh (doc.rebuild() / FemSolveSnapshot::capture) ===
    let auth_snap = FemSolveSnapshot::capture(&doc, &auth_build).expect("auth snapshot");
    assert_eq!(
        auth_snap.binding().provenance_trust(),
        MeshProvenanceTrust::AuthoritativeCoupled
    );
    let auth_fem = run_fem_analysis_on_snapshot(&auth_snap, &fem_cfg, &ctx)
        .expect("auth structural Tet10 solve");
    assert_eq!(auth_fem.status, FemStatus::Valid);
    assert_eq!(
        auth_fem
            .integrity
            .as_ref()
            .expect("auth fem cert")
            .provenance_trust,
        Some(MeshProvenanceTrust::AuthoritativeCoupled)
    );
    let auth_thermal = run_thermal_analysis_on_snapshot(&auth_snap, &thermal_cfg, &ctx)
        .expect("auth thermal solve");
    assert_eq!(
        auth_thermal
            .integrity
            .as_ref()
            .expect("auth thermal cert")
            .provenance_trust,
        Some(MeshProvenanceTrust::AuthoritativeCoupled)
    );

    let mut auth_graph = EngineeringEvidenceGraph::build(&doc, &auth_build, &sc);
    auth_graph
        .attach_fem_evidence(&doc, &auth_build, &auth_fem, &fem_cfg, 1.5)
        .expect("attach auth structural FEM");
    auth_graph
        .attach_thermal_fem_evidence(
            &doc,
            &auth_build,
            &auth_thermal,
            &thermal_cfg,
            Some(150.0),
            None,
        )
        .expect("attach auth thermal FEM");
    assert_eq!(
        auth_graph.nodes[NODE_STRUCTURAL_FEM]
            .key_metrics
            .get("provenance_authoritative")
            .copied(),
        Some(1.0)
    );
    assert_eq!(
        auth_graph.nodes[NODE_THERMAL_FEM]
            .key_metrics
            .get("provenance_authoritative")
            .copied(),
        Some(1.0)
    );
    let auth_dec = auth_graph.evaluate_release(&release_fem_policy);
    assert!(
        auth_dec.release_allowed,
        "AuthoritativeCoupled FEM MUST pass release-grade FEM gate: {:?}",
        auth_dec.policy_report.violations
    );
    for preset in [
        ValidationPolicy::industrial_release(),
        ValidationPolicy::safety_critical_production(),
        ValidationPolicy::accredited_production_release(),
        ValidationPolicy::accredited_lab_signed_release(),
        ValidationPolicy::digital_twin_release(),
    ] {
        let rep = auth_graph.evaluate_policy(&preset);
        assert!(
            !rep.violations
                .iter()
                .any(|v| v.code == FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE),
            "AuthoritativeCoupled mesh MUST NOT trigger {} under preset '{}': {:?}",
            FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE,
            preset.name,
            rep.violations
        );
    }

    // === 2. Cold External Mesh with Curved Sub-Grid 0.10% Hole (passes cold heuristic ONLY!) ===
    let cyl_face = auth_build
        .mesh
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Cylinder)
        .expect("cylindrical wall face");
    let cyl_fid = cyl_face.id;
    let build_cold_curved_hole_mesh = |src: &RenderMesh| -> RenderMesh {
        let mut ext = src.clone();
        let mut kept = Vec::with_capacity(src.indices.len());
        for tri in src.indices.as_chunks::<3>().0 {
            if src.vert_face_ids[tri[0] as usize] != cyl_fid {
                kept.extend_from_slice(tri);
            }
        }
        ext.indices = kept;
        let nu = 48usize;
        let nv = 20usize;
        let radius = 15.0_f64;
        let height = 30.0_f64;
        let mut cgrid = vec![vec![0u32; nv + 1]; nu];
        for (iu, col) in cgrid.iter_mut().enumerate() {
            let th = std::f64::consts::TAU * (iu as f64) / (nu as f64);
            let (ct, st) = (th.cos(), th.sin());
            for (iv, slot) in col.iter_mut().enumerate() {
                let y = height * (iv as f64) / (nv as f64);
                let idx = ext.positions.len() as u32;
                let world = [radius * ct, y, radius * st];
                ext.positions
                    .push([world[0] as f32, world[1] as f32, world[2] as f32]);
                if !ext.local_positions.is_empty() {
                    ext.local_positions.push([
                        (world[0] - ext.origin_offset_mm[0]) as f32,
                        (world[1] - ext.origin_offset_mm[1]) as f32,
                        (world[2] - ext.origin_offset_mm[2]) as f32,
                    ]);
                }
                ext.normals.push([ct as f32, 0.0, st as f32]);
                ext.vert_face_ids.push(cyl_fid);
                *slot = idx;
            }
        }
        for iu in 0..nu {
            let iu_next = (iu + 1) % nu;
            for iv in 0..nv {
                // Deliberate sub-grid 0.10% curved hole (< 1/13 UV span, zero overlaps)
                if iu == 25 && iv == 9 {
                    continue;
                }
                let v00 = cgrid[iu][iv];
                let v10 = cgrid[iu_next][iv];
                let v11 = cgrid[iu_next][iv + 1];
                let v01 = cgrid[iu][iv + 1];
                ext.indices
                    .extend_from_slice(&[v00, v01, v11, v00, v11, v10]);
            }
        }
        ext
    };

    let cold_mesh = build_cold_curved_hole_mesh(&auth_build.mesh);
    let cold_trust = solid
        .verify_mesh_provenance_trust(&cold_mesh, None)
        .expect("curved sub-grid hole passes cold heuristic check");
    assert_eq!(cold_trust, MeshProvenanceTrust::ColdExternalHeuristic);
    assert!(!cold_trust.is_release_grade());

    let mut cold_build = doc.rebuild(0.15);
    cold_build.mesh = cold_mesh;

    let cold_snap = FemSolveSnapshot::capture(&doc, &cold_build).expect("cold exploratory snap");
    assert_eq!(
        cold_snap.binding().provenance_trust(),
        MeshProvenanceTrust::ColdExternalHeuristic
    );
    assert!(cold_snap.tessellation_provenance().is_none());

    let cold_fem = run_fem_analysis_on_snapshot(&cold_snap, &fem_cfg, &ctx)
        .expect("cold exploratory structural solve");
    assert_eq!(cold_fem.status, FemStatus::Valid);
    assert!(cold_fem.verify_integrity());
    assert_eq!(
        cold_fem
            .integrity
            .as_ref()
            .expect("cold fem cert")
            .provenance_trust,
        Some(MeshProvenanceTrust::ColdExternalHeuristic)
    );
    let cold_thermal = run_thermal_analysis_on_snapshot(&cold_snap, &thermal_cfg, &ctx)
        .expect("cold exploratory thermal solve");
    assert!(cold_thermal.verify_integrity());
    assert_eq!(
        cold_thermal
            .integrity
            .as_ref()
            .expect("cold thermal cert")
            .provenance_trust,
        Some(MeshProvenanceTrust::ColdExternalHeuristic)
    );

    // Cross-attachment of cold solve onto authoritative graph MUST fail closed!
    assert!(
        auth_graph
            .attach_fem_evidence(&doc, &auth_build, &cold_fem, &fem_cfg, 1.5)
            .is_err(),
        "ColdExternalHeuristic FEM result MUST NOT attach onto AuthoritativeCoupled graph"
    );

    let mut cold_graph = EngineeringEvidenceGraph::build(&doc, &cold_build, &sc);
    cold_graph
        .attach_fem_evidence(&doc, &cold_build, &cold_fem, &fem_cfg, 1.5)
        .expect("attach cold exploratory structural FEM");
    cold_graph
        .attach_thermal_fem_evidence(
            &doc,
            &cold_build,
            &cold_thermal,
            &thermal_cfg,
            Some(150.0),
            None,
        )
        .expect("attach cold exploratory thermal FEM");
    assert_eq!(
        cold_graph.nodes[NODE_STRUCTURAL_FEM]
            .key_metrics
            .get("provenance_authoritative")
            .copied(),
        Some(0.0)
    );
    assert_eq!(
        cold_graph.nodes[NODE_THERMAL_FEM]
            .key_metrics
            .get("provenance_authoritative")
            .copied(),
        Some(0.0)
    );

    // Exploratory concept_design() mode is allowed
    let exp_dec = cold_graph.evaluate_release(&ValidationPolicy::concept_design());
    assert!(
        exp_dec.release_allowed,
        "Exploratory concept_design() must allow ColdExternalHeuristic screening: {:?}",
        exp_dec.policy_report.violations
    );

    // Release-grade FEM policy MUST strictly REJECT with FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE!
    let rel_dec = cold_graph.evaluate_release(&release_fem_policy);
    assert!(
        !rel_dec.release_allowed,
        "ColdExternalHeuristic FEM MUST be blocked from release approval"
    );
    assert!(
        rel_dec.policy_report.violations.iter().any(|v| {
            v.node_id == NODE_STRUCTURAL_FEM
                && v.code == FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE
        }),
        "Expected {} on NODE_STRUCTURAL_FEM, got: {:?}",
        FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE,
        rel_dec.policy_report.violations
    );
    assert!(
        rel_dec.policy_report.violations.iter().any(|v| {
            v.node_id == NODE_THERMAL_FEM
                && v.code == FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE
        }),
        "Expected {} on NODE_THERMAL_FEM, got: {:?}",
        FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE,
        rel_dec.policy_report.violations
    );

    // ALL 5 release presets MUST strictly reject ColdExternalHeuristic with exact reason code!
    for preset in [
        ValidationPolicy::industrial_release(),
        ValidationPolicy::safety_critical_production(),
        ValidationPolicy::accredited_production_release(),
        ValidationPolicy::accredited_lab_signed_release(),
        ValidationPolicy::digital_twin_release(),
    ] {
        let dec = cold_graph.evaluate_release(&preset);
        assert!(
            !dec.release_allowed,
            "Release preset '{}' MUST reject ColdExternalHeuristic FEM",
            preset.name
        );
        for nid in [NODE_STRUCTURAL_FEM, NODE_THERMAL_FEM] {
            assert!(
                dec.policy_report.violations.iter().any(|v| {
                    v.node_id == nid
                        && v.code == FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE
                }),
                "Preset '{}' missing {} on {nid}: {:?}",
                preset.name,
                FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE,
                dec.policy_report.violations
            );
        }
    }

    // === 3. Tamper Defense-in-Depth: forging provenance_trust to AuthoritativeCoupled or None ===
    let mut forged_fem = cold_fem.clone();
    if let Some(ref mut cert) = forged_fem.integrity {
        cert.provenance_trust = Some(MeshProvenanceTrust::AuthoritativeCoupled);
    }
    assert!(
        !forged_fem.verify_integrity(),
        "Mutating FemIntegrityCertificate.provenance_trust MUST invalidate certificate_sha256"
    );

    let mut stripped_graph = auth_graph.clone();
    if let Some(ref mut art) = stripped_graph.artifacts.structural_fem {
        if let Some(ref mut cert) = art.result.integrity {
            cert.provenance_trust = None;
        }
    }
    stripped_graph.recompute_certificate();
    let stripped_dec = stripped_graph.evaluate_release(&release_fem_policy);
    assert!(!stripped_dec.release_allowed);
    assert!(
        stripped_dec.policy_report.violations.iter().any(|v| {
            v.node_id == NODE_STRUCTURAL_FEM
                && v.code == FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE
        }),
        "Stripped provenance_trust=None MUST emit {}: {:?}",
        FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE,
        stripped_dec.policy_report.violations
    );

    eprintln!(
        "[Provenance Release Gate E2E] AuthoritativeCoupled => PASS (release_allowed=true) | ColdExternalHeuristic (0.10% curved sub-grid hole) => concept_design=ALLOWED, all 5 release presets + release_fem_policy => BLOCKED ({FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE}) | Forged/Stripped => REJECTED"
    );
}

#[derive(Debug, Clone)]
struct LiveGmshDetJacReport {
    min_j_global: f64,
    avg_j_global: f64,
    max_j_global: f64,
    worst_ratio_global: f64,
    per_elem_min_over_max_j: Vec<(usize, f64)>,
    wall_ms: f64,
}

fn resolve_gmsh_for_lab_test(test_name: &str) -> Option<std::path::PathBuf> {
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
    match find_gmsh_binary() {
        Some(p) => Some(p),
        None if require_gmsh => panic!(
            "HAINBUCH_REQUIRE_GMSH=1 set, but gmsh binary not found! ({test_name} cannot skip independent Gmsh minDetJac verification)"
        ),
        None => {
            eprintln!("[SKIPPED_OPTIONAL_GMSH] {test_name}: gmsh binary not found (set HAINBUCH_REQUIRE_GMSH=1 to require).");
            None
        }
    }
}

/// Invokes live `gmsh` `Plugin(AnalyseMeshQuality)` with `JacobianDeterminant = 1` (NOT `minSJ`!)
/// on an exact exported Gmsh MSH 2.2 Tet10 file, returning BOTH Gmsh's global `minJ` (`minDetJac`)
/// statistics AND per-element `minJ/maxJ` (`$ElementData`) across every single element.
fn run_live_gmsh_mindetjac_audit(
    gmsh_bin: &std::path::Path,
    msh2_txt: &str,
    stem: &str,
) -> LiveGmshDetJacReport {
    use std::process::Command;
    use std::time::Instant;

    let tmp_dir = std::env::temp_dir().join(format!(
        "hainbuch_gmsh_mindetjac_{}_{}",
        std::process::id(),
        stem
    ));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).expect("create gmsh mindetjac tmp dir");
    let msh_path = tmp_dir.join("mesh.msh");
    let view_path = tmp_dir.join("detjac_view.msh");
    let geo_path = tmp_dir.join("audit.geo");
    std::fs::write(&msh_path, msh2_txt.as_bytes()).expect("write MSH2 mesh");

    let msh_str = msh_path.to_string_lossy().replace('\\', "/");
    let view_str = view_path.to_string_lossy().replace('\\', "/");
    let geo_src = format!(
        "Merge \"{msh_str}\";\n\
         Plugin(AnalyseMeshQuality).ICNMeasure = 0;\n\
         Plugin(AnalyseMeshQuality).IGEMeasure = 0;\n\
         Plugin(AnalyseMeshQuality).JacobianDeterminant = 1;\n\
         Plugin(AnalyseMeshQuality).CreateView = 1;\n\
         Plugin(AnalyseMeshQuality).Run;\n\
         Save View[0] \"{view_str}\";\n"
    );
    std::fs::write(&geo_path, geo_src.as_bytes()).expect("write gmsh audit geo");

    let t0 = Instant::now();
    let out = Command::new(gmsh_bin)
        .arg("-")
        .arg(&geo_path)
        .arg("-v")
        .arg("5")
        .output()
        .expect("invoke live gmsh AnalyseMeshQuality");
    let wall_ms = t0.elapsed().as_secs_f64() * 1000.0;
    let combined = format!(
        "{}\n{}",
        String::from_utf8_lossy(&out.stdout),
        String::from_utf8_lossy(&out.stderr)
    );
    assert!(
        out.status.success(),
        "live gmsh AnalyseMeshQuality failed (status={:?}):\n{combined}",
        out.status
    );

    let parse_triple_after_eq = |prefix: &str| -> Option<(f64, f64, f64)> {
        for line in combined.lines() {
            if let Some(pos) = line.find(prefix) {
                let rest = &line[pos + prefix.len()..];
                let eq_rest = rest.split('=').nth(1)?;
                let before_paren = eq_rest.split('(').next()?.trim();
                let vals: Vec<f64> = before_paren
                    .split(',')
                    .filter_map(|s| s.trim().parse::<f64>().ok())
                    .collect();
                if vals.len() >= 3 {
                    return Some((vals[0], vals[1], vals[2]));
                }
            }
        }
        None
    };

    let (min_j_global, avg_j_global, max_j_global) = parse_triple_after_eq("minJ ")
        .unwrap_or_else(|| panic!("Failed to parse Gmsh minJ line from output:\n{combined}"));
    let (worst_ratio_global, _, _) = parse_triple_after_eq("minJ/maxJ")
        .unwrap_or_else(|| panic!("Failed to parse Gmsh minJ/maxJ line from output:\n{combined}"));

    let view_txt = std::fs::read_to_string(&view_path).expect("read Gmsh View[0] .msh");
    let mut per_elem: Vec<(usize, f64)> = Vec::new();
    let mut in_elem_data = false;
    let mut header_phase = 0usize;
    let mut skip_lines = 0usize;
    for line in view_txt.lines() {
        let t = line.trim();
        if t == "$ElementData" {
            in_elem_data = true;
            header_phase = 1; // expect num_string_tags next
            continue;
        }
        if t == "$EndElementData" {
            break;
        }
        if !in_elem_data {
            continue;
        }
        if skip_lines > 0 {
            skip_lines -= 1;
            continue;
        }
        match header_phase {
            1 => {
                // num string tags
                skip_lines = t.parse::<usize>().expect("ElementData string tag count");
                header_phase = 2;
            }
            2 => {
                // num real tags
                skip_lines = t.parse::<usize>().expect("ElementData real tag count");
                header_phase = 3;
            }
            3 => {
                // num integer tags (time step, num components, num entities, ...)
                skip_lines = t.parse::<usize>().expect("ElementData int tag count");
                header_phase = 4;
            }
            4 => {
                let mut parts = t.split_whitespace();
                if let (Some(eid_s), Some(val_s)) = (parts.next(), parts.next()) {
                    if let (Ok(eid), Ok(val)) = (eid_s.parse::<usize>(), val_s.parse::<f64>()) {
                        per_elem.push((eid, val));
                    }
                }
            }
            _ => {}
        }
    }

    let _ = std::fs::remove_dir_all(&tmp_dir);
    LiveGmshDetJacReport {
        min_j_global,
        avg_j_global,
        max_j_global,
        worst_ratio_global,
        per_elem_min_over_max_j: per_elem,
        wall_ms,
    }
}

#[test]
fn tet10_cubic_bernstein_certifier_counterexample_inconclusive_and_release_gate_fail_closed() {
    // 1. Exact synthetic counterexample F(r,s,t) = (0.5 r^2 - 0.65 r, (r - 0.85) s, t)
    //    Analytical det(DF) = (r - 0.65)(r - 0.85):
    //    - Linear det = +0.1275, corner dets = {0.5525, 0.0525, 0.5525, 0.5525},
    //      4-GP min det = +0.0170898034 > 0 -> Baseline c216464 SILENTLY ACCEPTED!
    //    - Interior (r=0.75, s=0.075, t=0.075) has exact det = -0.01 < 0!
    let ce_pts: [[f64; 3]; 10] = [
        [0.0, 0.0, 0.0],
        [-0.15, 0.0, 0.0],
        [0.0, -0.85, 0.0],
        [0.0, 0.0, 1.0],
        [-0.2, 0.0, 0.0],
        [-0.2, -0.175, 0.0],
        [0.0, -0.425, 0.0],
        [0.0, 0.0, 0.5],
        [0.0, -0.425, 0.5],
        [-0.2, 0.0, 0.5],
    ];
    let ce_tets = [[0usize, 1, 2, 3, 4, 5, 6, 7, 8, 9]];
    let (b_ce, eps_ce) = tet10_cubic_bernstein_coeffs(&ce_pts);
    let min_b0_ce = b_ce.iter().copied().fold(f64::INFINITY, f64::min);
    assert!(
        min_b0_ce < -0.11 && eps_ce > 0.0,
        "Depth-0 cubic Bernstein bound must immediately flag counterexample as potentially negative: min_b0={min_b0_ce}"
    );
    let ce_cert = certify_tet10_jacobian(&ce_pts);
    match ce_cert {
        Tet10JacobianCert::CertifiedInverted {
            witness_rst,
            det_at_witness,
            subdivisions,
        } => {
            let l0 = 1.0 - witness_rst[0] - witness_rst[1] - witness_rst[2];
            assert!(
                l0 > 0.0 && witness_rst[0] > 0.0 && witness_rst[1] > 0.0 && witness_rst[2] > 0.0,
                "Expected interior witness in T_hat, got {witness_rst:?}"
            );
            assert!(
                (witness_rst[0] - 0.75).abs() < 0.05 && det_at_witness <= -0.01 + 1e-12,
                "Expected witness near r=0.75 with det <= -0.01, got {witness_rst:?}, det={det_at_witness}"
            );
            assert!(subdivisions >= 1);
        }
        other => panic!("Expected CertifiedInverted on synthetic counterexample, got {other:?}"),
    }
    let ce_mesh_cert = certify_tet10_mesh(&ce_pts, &ce_tets);
    assert!(!ce_mesh_cert.all_certified_positive());
    assert_eq!(ce_mesh_cert.certified_positive_elements, 0);
    assert_eq!(ce_mesh_cert.certified_inverted_elements, 1);
    assert_eq!(ce_mesh_cert.inconclusive_elements, 0);

    // Cross-verify synthetic counterexample against independent live Gmsh Plugin(AnalyseMeshQuality)!
    let gmsh_bin = resolve_gmsh_for_lab_test(
        "tet10_cubic_bernstein_certifier_counterexample_inconclusive_and_release_gate_fail_closed",
    );
    if let Some(ref gmsh) = gmsh_bin {
        let ce_msh = export_tet10_mesh_to_gmsh_msh2(&ce_pts, &ce_tets).expect("export ce MSH2");
        let gmsh_ce = run_live_gmsh_mindetjac_audit(gmsh, &ce_msh, "counterex");
        assert_eq!(gmsh_ce.per_elem_min_over_max_j.len(), 1);
        assert!(
            (gmsh_ce.min_j_global - (-0.01)).abs() < 1e-3,
            "Live Gmsh minDetJac on counterexample must be -0.01, got {}",
            gmsh_ce.min_j_global
        );
        assert!(
            gmsh_ce.per_elem_min_over_max_j[0].1 < -0.018,
            "Live Gmsh minJ/maxJ on counterexample must be negative (~-0.0181), got {:?}",
            gmsh_ce.per_elem_min_over_max_j[0]
        );
        eprintln!(
            "[Counterexample vs Live Gmsh] Candidate={ce_cert:?} | Gmsh minJ={:.6} minJ/maxJ={:.6} ({:.2} ms)",
            gmsh_ce.min_j_global, gmsh_ce.per_elem_min_over_max_j[0].1, gmsh_ce.wall_ms
        );
    }

    // 2. Near-singular element (det_min = 1e-12 at non-dyadic r = 0.7 AND affine det = 1e-15) ->
    //    MUST return Inconclusive and FAIL CLOSED everywhere!
    let node_rst: [(f64, f64, f64); 10] = [
        (0.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 1.0),
        (0.5, 0.0, 0.0),
        (0.5, 0.5, 0.0),
        (0.0, 0.5, 0.0),
        (0.0, 0.0, 0.5),
        (0.0, 0.5, 0.5),
        (0.5, 0.0, 0.5),
    ];
    let mut ns_curv_pts = [[0.0_f64; 3]; 10];
    for (i, &(r, s, t)) in node_rst.iter().enumerate() {
        ns_curv_pts[i] = [
            0.5 * r * r - 0.7 * r - 1e-6 * s,
            (r - 0.7) * s + 1e-6 * r,
            t,
        ];
    }
    let ns_cert = certify_tet10_jacobian(&ns_curv_pts);
    assert!(
        ns_cert.is_inconclusive(),
        "Near-singular curved element (det_min=1e-12 at r=0.7) MUST return Inconclusive, got {ns_cert:?}"
    );
    let ns_mesh = certify_tet10_mesh(&ns_curv_pts, &ce_tets);
    assert!(!ns_mesh.all_certified_positive());
    assert_eq!(ns_mesh.inconclusive_elements, 1);

    // 3. E2E fail-closed gating across solve_discrete_tet10_problem, FemIntegrityCertificate,
    //    EngineeringEvidenceGraph::attach_fem_evidence, evaluate_release, AND Modal Tet10!
    if gmsh_bin.is_some() {
        let doc = build_bench19_doc();
        let build = doc.rebuild(0.25);
        let solid = build.solid.as_ref().expect("bench19 solid");
        let ctx = JobContext::new();
        let cfg = FemConfig {
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [1_000.0, 0.0, 0.0],
            ..FemConfig::default()
        };

        // 3a. Mutating a valid DiscreteTet10Problem to inject CertifiedInverted OR Inconclusive
        //     element MUST fail closed inside solve_discrete_tet10_problem!
        let base_prob = build_discrete_tet10_problem(
            solid,
            &build.mesh,
            &build.mass_props,
            &cfg,
            Some(&build.tnp_registry),
            Some(22.0),
            &ctx,
        )
        .expect("build base bench19 Tet10 problem");
        assert!(base_prob.certify_jacobians().all_certified_positive());

        let mut prob_with_ce = base_prob.clone();
        let base_n = prob_with_ce.node_coords.len();
        prob_with_ce.node_coords.extend_from_slice(&ce_pts);
        prob_with_ce
            .fixed_dof
            .extend(std::iter::repeat_n(false, 30));
        prob_with_ce.rhs.extend(std::iter::repeat_n(0.0, 30));
        prob_with_ce.tets.push([
            base_n,
            base_n + 1,
            base_n + 2,
            base_n + 3,
            base_n + 4,
            base_n + 5,
            base_n + 6,
            base_n + 7,
            base_n + 8,
            base_n + 9,
        ]);
        let err_ce = solve_discrete_tet10_problem(&prob_with_ce, &build.mesh, &ctx).expect_err(
            "DiscreteTet10Problem containing synthetic counterexample MUST fail closed",
        );
        assert!(
            err_ce.contains("TET10_JACOBIAN_CERT_FAILED")
                && err_ce.contains("certified_inverted=1"),
            "Expected explicit TET10_JACOBIAN_CERT_FAILED with certified_inverted=1, got: {err_ce}"
        );

        let mut prob_with_inc = base_prob.clone();
        prob_with_inc.node_coords.extend_from_slice(&ns_curv_pts);
        prob_with_inc
            .fixed_dof
            .extend(std::iter::repeat_n(false, 30));
        prob_with_inc.rhs.extend(std::iter::repeat_n(0.0, 30));
        prob_with_inc.tets.push([
            base_n,
            base_n + 1,
            base_n + 2,
            base_n + 3,
            base_n + 4,
            base_n + 5,
            base_n + 6,
            base_n + 7,
            base_n + 8,
            base_n + 9,
        ]);
        let err_inc = solve_discrete_tet10_problem(&prob_with_inc, &build.mesh, &ctx)
            .expect_err("DiscreteTet10Problem containing Inconclusive Tet10 MUST fail closed");
        assert!(
            err_inc.contains("TET10_JACOBIAN_CERT_FAILED") && err_inc.contains("inconclusive=1"),
            "Expected explicit TET10_JACOBIAN_CERT_FAILED with inconclusive=1, got: {err_inc}"
        );

        // 3b. Genuine document-bound Tet10 solve seals Tet10MeshCertificationSummary into
        //     FemIntegrityCertificate, passing attach & release; tampering inverted, inconclusive,
        //     or stripping tet10_jacobian_cert MUST fail closed in integrity, attach, and release!
        let valid_fem = run_fem_analysis_for_document(&doc, &build, &cfg, &ctx)
            .expect("document-bound Tet10 solve");
        assert_eq!(valid_fem.status, FemStatus::Valid);
        assert!(valid_fem.verify_integrity());
        let cert = valid_fem.integrity.as_ref().expect("v3 cert");
        let t10 = cert
            .tet10_jacobian_cert
            .as_ref()
            .expect("sealed tet10_jacobian_cert");
        assert!(t10.all_certified_positive());
        assert_eq!(t10.total_elements, valid_fem.num_elements);

        let sc = EngineeringScenario::default();
        let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &sc);
        graph
            .attach_fem_evidence(&doc, &build, &valid_fem, &cfg, 1.0)
            .expect("attach certified Tet10 FEM");
        let mut pol = ValidationPolicy::concept_design();
        pol.require_verified_fem = true;
        pol.forbid_voxel_fem_fallback = true;
        assert!(
            graph.evaluate_release(&pol).release_allowed,
            "Certified Tet10 FEM must pass release gate"
        );

        // Tamper 1: certified_inverted_elements = 1
        let mut inv_fem = valid_fem.clone();
        if let Some(ref mut c) = inv_fem.integrity {
            if let Some(ref mut t) = c.tet10_jacobian_cert {
                t.certified_inverted_elements = 1;
                t.certified_positive_elements = t.certified_positive_elements.saturating_sub(1);
            }
        }
        assert!(!inv_fem.verify_integrity());
        assert!(graph
            .attach_fem_evidence(&doc, &build, &inv_fem, &cfg, 1.0)
            .is_err());
        let mut g_inv = graph.clone();
        g_inv.artifacts.structural_fem.as_mut().unwrap().result = inv_fem;
        g_inv.recompute_certificate();
        assert!(!g_inv.evaluate_release(&pol).release_allowed);

        // Tamper 2: inconclusive_elements = 1
        let mut inc_fem = valid_fem.clone();
        if let Some(ref mut c) = inc_fem.integrity {
            if let Some(ref mut t) = c.tet10_jacobian_cert {
                t.inconclusive_elements = 1;
                t.certified_positive_elements = t.certified_positive_elements.saturating_sub(1);
            }
        }
        assert!(!inc_fem.verify_integrity());
        assert!(graph
            .attach_fem_evidence(&doc, &build, &inc_fem, &cfg, 1.0)
            .is_err());
        let mut g_inc = graph.clone();
        g_inc.artifacts.structural_fem.as_mut().unwrap().result = inc_fem;
        g_inc.recompute_certificate();
        assert!(!g_inc.evaluate_release(&pol).release_allowed);

        // Tamper 3: strip tet10_jacobian_cert = None on valid Conformal Tet10 result
        let mut stripped_fem = valid_fem.clone();
        if let Some(ref mut c) = stripped_fem.integrity {
            c.tet10_jacobian_cert = None;
        }
        let rep_stripped = stripped_fem.verify_integrity_detailed();
        assert!(!rep_stripped.valid);
        assert!(rep_stripped
            .errors
            .iter()
            .any(|e| e.contains("TET10_JACOBIAN_CERT_MISSING")));
        let mut g_strip = graph.clone();
        g_strip.artifacts.structural_fem.as_mut().unwrap().result = stripped_fem;
        g_strip.recompute_certificate();
        assert!(!g_strip.evaluate_release(&pol).release_allowed);

        // 3c. Modal Tet10 assembly works cleanly with whole-element Bernstein certification gate!
        let modal_cfg = ModalFemConfig::from_fem_config(cfg.clone(), 2);
        let modal = run_modal_analysis_for_document(&doc, &build, &modal_cfg, &ctx)
            .expect("document-bound Tet10 modal solve");
        assert_eq!(modal.status, FemStatus::Valid);
        assert!(!modal.modes.is_empty() && modal.modes[0].frequency_hz > 100.0);
    }
}

#[test]
fn hainbuch_spannflansch_dn110_r1_tet10_certified_vs_independent_gmsh_mindetjac() {
    use std::time::Instant;

    let Some(gmsh_bin) = resolve_gmsh_for_lab_test(
        "hainbuch_spannflansch_dn110_r1_tet10_certified_vs_independent_gmsh_mindetjac",
    ) else {
        return;
    };

    // Exact ORIGINAL un-defeatured Hainbuch_Spannflansch_DN110 WITH Verrundung1 (R1.0 mm) intact!
    let doc_r1 = PartDocument::sample_hainbuch_flange();
    let out_r1 = doc_r1.rebuild(0.25);
    assert!(out_r1.solid.is_some() && !out_r1.geometry_stale);
    assert_eq!(out_r1.mass_props.num_faces, 54);
    let solid_r1 = out_r1.solid.as_ref().expect("DN110 R1.0 solid");

    let ctx = JobContext::new();
    let cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [4_000.0, -6_000.0, 2_000.0],
        ..FemConfig::default()
    };

    for &clmax_mm in &[16.0_f64, 20.0_f64] {
        let problem = build_discrete_tet10_problem(
            solid_r1,
            &out_r1.mesh,
            &out_r1.mass_props,
            &cfg,
            Some(&out_r1.tnp_registry),
            Some(clmax_mm),
            &ctx,
        )
        .unwrap_or_else(|e| panic!("DN110 R1.0 Tet10 build failed at clmax={clmax_mm}: {e}"));
        let num_elems = problem.tets.len();
        let num_nodes = problem.node_coords.len();

        // 1. Measure our pure cubic Bernstein whole-mesh certification runtime & full audit
        let t_cert = Instant::now();
        let cert_sum = problem.certify_jacobians();
        let cert_ms = t_cert.elapsed().as_secs_f64() * 1000.0;
        let cert_us_per_elem = cert_ms * 1000.0 / (num_elems as f64);

        let audit = problem.audit_jacobians();
        assert_eq!(cert_sum.total_elements, num_elems);
        assert_eq!(cert_sum.certified_positive_elements, num_elems);
        assert_eq!(cert_sum.certified_inverted_elements, 0);
        assert_eq!(cert_sum.inconclusive_elements, 0);
        assert!(cert_sum.all_certified_positive());
        assert_eq!(audit.total_invalid_elements, 0);

        // 2. Export the EXACT same post-repair nodes & connectivity to Gmsh MSH 2.2 and invoke
        //    independent live Gmsh `Plugin(AnalyseMeshQuality)` with `JacobianDeterminant = 1`!
        let msh2_txt =
            export_discrete_tet10_to_gmsh_msh2(&problem).expect("export DN110 R1.0 MSH2");
        let gmsh_rep = run_live_gmsh_mindetjac_audit(
            &gmsh_bin,
            &msh2_txt,
            &format!("dn110_r1_clmax_{}", clmax_mm as u32),
        );
        assert_eq!(
            gmsh_rep.per_elem_min_over_max_j.len(),
            num_elems,
            "Gmsh AnalyseMeshQuality must report minJ/maxJ for EVERY single Tet10 element"
        );

        let mut gmsh_inverted_count = 0usize;
        let mut gmsh_tight_lt_0_1 = 0usize;
        let mut gmsh_min_ratio = f64::INFINITY;
        let mut gmsh_worst_elem_idx = 0usize;
        for &(eid_1based, ratio) in &gmsh_rep.per_elem_min_over_max_j {
            if ratio <= 0.0 {
                gmsh_inverted_count += 1;
            }
            if ratio < 0.1 {
                gmsh_tight_lt_0_1 += 1;
            }
            if ratio < gmsh_min_ratio {
                gmsh_min_ratio = ratio;
                gmsh_worst_elem_idx = eid_1based.saturating_sub(1);
            }
        }

        // Check per-element lower-bound / ratio consistency on the worst element identified by Gmsh!
        let mut worst_pts = [[0.0_f64; 3]; 10];
        for a in 0..10 {
            worst_pts[a] = problem.node_coords[problem.tets[gmsh_worst_elem_idx][a]];
        }
        let worst_cert = certify_tet10_jacobian(&worst_pts);
        let (worst_b, _) = tet10_cubic_bernstein_coeffs(&worst_pts);
        let worst_b_max = worst_b.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        let worst_lb = match worst_cert {
            Tet10JacobianCert::CertifiedPositive {
                min_bernstein_lb, ..
            } => min_bernstein_lb,
            other => panic!("Worst Gmsh element must be CertifiedPositive, got {other:?}"),
        };
        let our_worst_ratio_lb = worst_lb / worst_b_max.max(1e-300);

        eprintln!(
            "\n=== EXACT POST-REPAIR DN110 R1.0 (clmax={clmax_mm:.1} mm): CUBIC BERNSTEIN CERT vs LIVE GMSH minDetJac ==="
        );
        eprintln!(
            "Mesh: {num_elems} Tet10 elems | {num_nodes} nodes ({} DOFs) | warnings={:?}",
            num_nodes * 3,
            problem.warnings
        );
        eprintln!(
            "Hainbuch Bernstein Cert: pos={}/{} inv={} inconcl={} | fast_affine={} ({:.1}%) | subdivided={} (max_subdiv={}) | min_bernstein_lb={:.6e} | min_sample_det={:.6e} | runtime={cert_ms:.3} ms ({cert_us_per_elem:.3} us/elem)",
            cert_sum.certified_positive_elements,
            cert_sum.total_elements,
            cert_sum.certified_inverted_elements,
            cert_sum.inconclusive_elements,
            cert_sum.fast_affine_elements,
            cert_sum.fast_affine_elements as f64 / num_elems as f64 * 100.0,
            cert_sum.subdivided_elements,
            cert_sum.max_subdivisions,
            cert_sum.min_bernstein_lb,
            cert_sum.min_sample_det,
        );
        eprintln!(
            "Independent Live Gmsh (Plugin AnalyseMeshQuality JacobianDeterminant=1): minJ={:.6e} avgJ={:.6e} maxJ={:.6e} | worst minJ/maxJ={:.6} (elem #{gmsh_worst_elem_idx}, our_lb/max_b={our_worst_ratio_lb:.6}, our_elem_cert={worst_cert:?}) | gmsh_inv={gmsh_inverted_count} | tight(minJ/maxJ<0.1)={gmsh_tight_lt_0_1} | gmsh_wall={:.2} ms",
            gmsh_rep.min_j_global,
            gmsh_rep.avg_j_global,
            gmsh_rep.max_j_global,
            gmsh_min_ratio,
            gmsh_rep.wall_ms,
        );

        // Both our whole-element cubic Bernstein certifier AND independent live Gmsh minDetJac
        // must agree on 0 inverted elements and strictly positive minDetJac sandwich inequality!
        assert_eq!(
            gmsh_inverted_count, 0,
            "Independent live Gmsh found {gmsh_inverted_count} elements with minJ/maxJ <= 0 on DN110 R1.0 clmax={clmax_mm}!"
        );
        assert!(
            gmsh_rep.min_j_global > 0.0,
            "Independent live Gmsh minJ must be strictly positive on DN110 R1.0 clmax={clmax_mm}, got {}",
            gmsh_rep.min_j_global
        );
        // Mathematically guaranteed lower bound (allowing 2% slack solely for Gmsh stdout %8.3g 3-sig-fig rounding!)
        assert!(
            cert_sum.min_bernstein_lb <= gmsh_rep.min_j_global * 1.02,
            "Certified Bernstein lower bound ({:.6e}) must NOT exceed independent Gmsh minJ ({:.6e})",
            cert_sum.min_bernstein_lb,
            gmsh_rep.min_j_global
        );
        assert!(
            gmsh_rep.min_j_global <= cert_sum.min_sample_det * 1.02,
            "Independent Gmsh minJ ({:.6e}) must NOT exceed our min evaluated sample det ({:.6e})",
            gmsh_rep.min_j_global,
            cert_sum.min_sample_det
        );
        assert!(
            (gmsh_rep.worst_ratio_global - gmsh_min_ratio).abs() < 1e-3,
            "Gmsh stdout worst minJ/maxJ ({}) must agree with View[0] per-element minimum ({})",
            gmsh_rep.worst_ratio_global,
            gmsh_min_ratio
        );
        assert!(
            our_worst_ratio_lb <= gmsh_min_ratio + 1e-6,
            "Our Bernstein ratio LB ({our_worst_ratio_lb:.6}) must be <= Gmsh exact minJ/maxJ ({gmsh_min_ratio:.6}) on worst element #{gmsh_worst_elem_idx}"
        );
    }
}

#[test]
fn hainbuch_spannflansch_dn110_r1_tet10_gt_100k_dofs_same_mesh_vs_calculix() {
    use std::time::Instant;

    let Some(_gmsh_bin) = resolve_gmsh_for_lab_test(
        "hainbuch_spannflansch_dn110_r1_tet10_gt_100k_dofs_same_mesh_vs_calculix",
    ) else {
        return;
    };
    let ccx_bin = resolve_ccx_for_lab_test(
        "hainbuch_spannflansch_dn110_r1_tet10_gt_100k_dofs_same_mesh_vs_calculix",
    );

    // Real > 100k DOF Tet10 benchmark on ORIGINAL un-defeatured Hainbuch_Spannflansch_DN110 (R1.0 intact, 54 faces)
    let doc_r1 = PartDocument::sample_hainbuch_flange();
    let out_r1 = doc_r1.rebuild(0.25);
    assert!(out_r1.solid.is_some() && !out_r1.geometry_stale);
    assert_eq!(out_r1.mass_props.num_faces, 54);
    let solid_r1 = out_r1.solid.as_ref().expect("DN110 R1.0 solid");

    let ctx = JobContext::new();
    let applied_force_n = [4_000.0_f64, -6_000.0_f64, 2_000.0_f64];
    let applied_norm =
        (applied_force_n[0].powi(2) + applied_force_n[1].powi(2) + applied_force_n[2].powi(2))
            .sqrt();
    let cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        grid_resolution: 8,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: applied_force_n,
        ..FemConfig::default()
    };

    let clmax_mm = 13.5_f64;
    let t_total = Instant::now();
    let rss_before_kib = current_process_rss_kib();
    let problem = build_discrete_tet10_problem(
        solid_r1,
        &out_r1.mesh,
        &out_r1.mass_props,
        &cfg,
        Some(&out_r1.tnp_registry),
        Some(clmax_mm),
        &ctx,
    )
    .unwrap_or_else(|e| panic!("DN110 R1.0 >100k DOF build failed at clmax={clmax_mm}: {e}"));

    let num_elems = problem.tets.len();
    let num_nodes = problem.node_coords.len();
    let num_dofs = num_nodes * 3;
    assert!(
        num_dofs > 100_000,
        "Expected > 100,000 DOFs on DN110 R1.0 at clmax={clmax_mm}, got {num_dofs} DOFs ({num_elems} elems, {num_nodes} nodes)"
    );

    let t_cert = Instant::now();
    let cert_sum = problem.certify_jacobians();
    let cert_ms = t_cert.elapsed().as_secs_f64() * 1000.0;
    assert!(
        cert_sum.all_certified_positive(),
        ">100k DOF DN110 R1.0 Tet10 mesh MUST be 100% CertifiedPositive: {cert_sum:?}"
    );
    assert_eq!(cert_sum.certified_inverted_elements, 0);
    assert_eq!(cert_sum.inconclusive_elements, 0);

    let rss_pre_solve_kib = current_process_rss_kib();
    let t_hb_wall = Instant::now();
    let hb_sol = solve_discrete_tet10_problem(&problem, &out_r1.mesh, &ctx)
        .unwrap_or_else(|e| panic!("DN110 R1.0 >100k DOF solve failed: {e}"));
    let hb_wall_ms = t_hb_wall.elapsed().as_secs_f64() * 1000.0;
    let rss_post_solve_kib = current_process_rss_kib();

    assert_eq!(hb_sol.result.status, FemStatus::Valid);
    assert!(hb_sol.result.converged);
    assert!(
        hb_sol.solver_stats.relative_residual.is_finite()
            && hb_sol.solver_stats.relative_residual <= 1e-10,
        ">100k DOF linear residual exceeded 1e-10: {:.3e}",
        hb_sol.solver_stats.relative_residual
    );
    assert!(
        hb_sol.result.equilibrium_error_rel < 1e-4
            && hb_sol.result.moment_equilibrium_error_rel < 1e-4,
        ">100k DOF 6-DOF equilibrium failed: force={:.3e}, moment={:.3e}",
        hb_sol.result.equilibrium_error_rel,
        hb_sol.result.moment_equilibrium_error_rel
    );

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

    let rss_delta_mib = match (rss_pre_solve_kib, rss_post_solve_kib) {
        (Some(a), Some(b)) => Some((b as f64 - a as f64) / 1024.0),
        _ => None,
    };
    let rss_total_mib = rss_post_solve_kib.map(|k| k as f64 / 1024.0);
    let rss_before_mib = rss_before_kib.map(|k| k as f64 / 1024.0);

    eprintln!(
        "\n=== >100k DOF TET10 SAME-MESH BENCHMARK: ORIGINAL DN110 R1.0 (clmax={clmax_mm:.1} mm) ==="
    );
    eprintln!(
        "Mesh: {num_elems} Tet10 elems | {num_nodes} nodes | {num_dofs} DOFs | Gmsh={:.2} ms | BernsteinCert={cert_ms:.3} ms ({:.3} us/elem, min_lb={:.6e}, subdiv={})",
        problem.meshing_ms,
        cert_ms * 1000.0 / (num_elems as f64),
        cert_sum.min_bernstein_lb,
        cert_sum.subdivided_elements,
    );
    eprintln!(
        "Hainbuch: solver={} (iters={}, lin_res={:.2e}) | solve={:.2} ms (wall={hb_wall_ms:.2} ms, asm={:.2}/lin={:.2}/post={:.2}) | fac_mem={:.2} MiB | RSS before={:?} MiB post={:?} MiB delta={:?} MiB | max||u||={:.6} mm | max_vm={:.2} MPa | U={hb_energy_mj:.6} mJ | ForceEq={:.2e} | MomentEq={:.2e}",
        hb_sol.solver_stats.solver_name,
        hb_sol.solver_stats.iterations,
        hb_sol.solver_stats.relative_residual,
        hb_sol.result.solve_ms,
        hb_sol.solver_stats.assembly_ms,
        hb_sol.solver_stats.linear_solve_ms,
        hb_sol.solver_stats.post_ms,
        hb_sol.solver_stats.factor_memory_bytes as f64 / (1024.0 * 1024.0),
        rss_before_mib,
        rss_total_mib,
        rss_delta_mib,
        hb_sol.result.max_displacement_mm,
        hb_sol.result.max_von_mises_mpa,
        hb_sol.result.equilibrium_error_rel,
        hb_sol.result.moment_equilibrium_error_rel,
    );

    if ccx_bin.is_some() {
        let tmp_dir =
            std::env::temp_dir().join(format!("hainbuch_dn110_r1_gt100k_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).expect("create >100k ccx temp dir");
        let inp_src =
            export_discrete_tet10_to_calculix_inp(&problem).expect("export >100k C3D10 .inp");
        let inp_path = tmp_dir.join("dn110_r1_100k.inp");
        std::fs::write(&inp_path, inp_src.as_bytes()).expect("write >100k .inp");

        let t_ccx = Instant::now();
        let ccx = hainbuch_core::tolerance_scan::run_calculix_solver(&inp_path, 240)
            .expect("run live ccx on >100k DOF DN110 R1.0");
        let ccx_wall_ms = t_ccx.elapsed().as_secs_f64() * 1000.0;
        assert!(
            ccx.converged && ccx.exit_code == 0,
            "ccx failed on >100k DOF DN110 R1.0: exit={}, tail={}",
            ccx.exit_code,
            ccx.stdout_tail
        );
        let frd_txt =
            std::fs::read_to_string(inp_path.with_extension("frd")).expect("read >100k .frd");
        let dat_txt =
            std::fs::read_to_string(inp_path.with_extension("dat")).expect("read >100k .dat");
        let disp_map =
            hainbuch_core::tolerance_scan::parse_calculix_frd_nodal_displacements(&frd_txt);
        let rf_ccx =
            hainbuch_core::tolerance_scan::parse_calculix_dat_total_reaction_force(&dat_txt)
                .expect("ccx >100k RF");
        let ccx_int_ms =
            hainbuch_core::tolerance_scan::parse_calculix_stdout_total_time_s(&ccx.stdout_tail)
                .map(|s| s * 1000.0)
                .unwrap_or(ccx_wall_ms);

        assert_eq!(disp_map.len(), num_nodes);
        let mut ccx_max_u = 0.0_f64;
        let mut max_nodal_diff_mm = 0.0_f64;
        let mut ccx_energy_sum = 0.0_f64;
        for nid in 0..num_nodes {
            let u_ccx = disp_map
                .get(&(nid + 1))
                .copied()
                .expect("missing node in >100k .frd");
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
        let ccx_force_eq = ((rf_ccx[0] + applied_force_n[0]).powi(2)
            + (rf_ccx[1] + applied_force_n[1]).powi(2)
            + (rf_ccx[2] + applied_force_n[2]).powi(2))
        .sqrt()
            / applied_norm;
        let du_pct = (hb_sol.result.max_displacement_mm - ccx_max_u) / ccx_max_u * 100.0;
        let denergy_pct = (hb_energy_mj - ccx_energy_mj) / ccx_energy_mj * 100.0;
        let max_nodal_diff_pct = max_nodal_diff_mm / ccx_max_u.max(1e-12) * 100.0;

        eprintln!(
            "CalculiX ccx_2.23 (>100k): wall={ccx_wall_ms:.2} ms | int={ccx_int_ms:.2} ms | max||u||={ccx_max_u:.6} mm | U={ccx_energy_mj:.6} mJ | ForceEq={ccx_force_eq:.2e}"
        );
        eprintln!(
            "Delta HB vs CCX (>100k, {num_dofs} DOFs): d_u={du_pct:+.5}% | max_nodal_diff={max_nodal_diff_mm:.3e} mm ({max_nodal_diff_pct:.5}%) | d_U={denergy_pct:+.5}% | total_test_wall={:.2} s",
            t_total.elapsed().as_secs_f64()
        );
        assert!(
            du_pct.abs() < 0.05 && denergy_pct.abs() < 0.05 && max_nodal_diff_pct < 0.05,
            ">100k DOF DN110 R1.0 vs CalculiX discrepancy exceeded 0.05%: d_u={du_pct:+.5}%, max_nodal={max_nodal_diff_pct:.5}%, d_U={denergy_pct:+.5}%"
        );
        assert!(
            ccx_force_eq < 1e-4,
            "CalculiX >100k force equilibrium residual too high: {ccx_force_eq:.3e}"
        );
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }
}
