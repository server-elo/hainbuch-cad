//! Cycle 19C Package E Live Gap Closer Lab (`E1-A/B` & `E3-A/B/C/D/E`):
//!
//! Comprehensive positive + negative regression tests proving fail-closed integrity across:
//! - **E1-A**: `ensure_verified_document_material` across ALL FEM binding/snapshot/contact capture
//!   paths (`capture_fem_model_binding*`, `FemSolveSnapshot::capture*`,
//!   `MultiBodyContactSnapshot::capture_for_document_and_mates`,
//!   `MultiBodyContactSnapshot::capture_from_assembly` rejecting missing/unverified component materials).
//! - **E1-B**: `EngineeringEvidenceGraph` hashes `doc.material_status`, marks `NODE_MATERIAL`
//!   `NotVerified` (`MATERIAL_UNASSIGNED_UNKNOWN`) with `release_allowed = false` on
//!   `UnassignedUnknown`, blocks FEM/multiphysics attach, and recovers cleanly on explicit assignment.
//! - **E3-A**: `FemResult::physical_validity` (`FailLargeDeformationInvalidatesLinearTheory`,
//!   `FailYieldExceeded`, `NotVerifiedCoarseOrUnconvergedMesh`, `NotVerifiedMissingAssumptions`,
//!   `NumericalFailure`) & `overall_verdict` strictly enforced in `build_structural_fem_evidence`
//!   and release gates, while keeping small-strain certified conformal Tet10 green.
//! - **E3-B**: `ModalAnalysisResult::{numerical_eigen_converged, convergence, release_bindable,
//!   overall_verdict}` sealed in `compute_modal_result_payload_sha256`, validated in
//!   `verify_numerical_invariants`, atomically re-sealed in `apply_convergence_evidence`, and gated
//!   in `build_modal_fem_evidence` + release evaluation (`SingleMeshUnverified` /
//!   `MultiMeshUnconverged` blocked on release-grade policies; genuine multi-mesh Tet10 passes).
//! - **E3-C**: `compute_nlgeom_result_payload_sha256` & `NlgeomResult::verify_numerical_invariants`
//!   fail-closed reject non-finite (`NaN`/`+Inf`/`-Inf`) `geometric_stiffening_ratio` in Pillar 1 & 2.
//! - **E3-D**: Standalone Pillar-2 `verify_numerical_invariants` validation for:
//!   - `ThermoMechanicalResult` (`element_stress_voigt_mpa` finiteness & Voigt-vs-von-Mises consistency,
//!     thermal-vs-mechanical element count, peak stress/displacement scalar consistency),
//!   - `NBodyContactResult` (per-interface `normal_force_n >= 0`, `tangential_force_n >= 0`,
//!     `normal_a_to_b` finiteness, preventing opposing signed cancellation in `sum_fn`/`sum_ft`),
//!   - `ElastoplasticResult` (`load_disp_curve` & `max_residual_history` finiteness/non-negativity),
//!   - `NlgeomResult` (`load_disp_curve` finiteness/non-negativity).
//! - **E3-E**: Empty `0 == 0` nodal arrays rejected on `FemStatus::Valid` across Pillar 1
//!   (`verify_integrity_detailed`), Pillar 1b (`verify_model_binding` mesh-length match), and
//!   Pillar 2 (`verify_numerical_invariants`), while failed/non-Valid solves stay unaffected.

use hainbuch_core::assembly::{AssemblyBuildOutput, AssemblySolveStatus, BuiltAssemblyPart};
use hainbuch_core::document::MaterialAssignmentStatus;
use hainbuch_core::engineering::{EngineeringScenario, VerificationVerdict};
use hainbuch_core::evidence::{
    EngineeringEvidenceGraph, EvidenceStatus, ValidationPolicy, NODE_MATERIAL, NODE_MODAL_FEM,
    NODE_STRUCTURAL_FEM,
};
use hainbuch_core::fem::{
    assess_modal_mesh_convergence, capture_fem_model_binding, capture_fem_model_binding_from_parts,
    compute_modal_result_payload_sha256, compute_nlgeom_result_payload_sha256, find_gmsh_binary,
    run_fem_analysis_for_document, run_modal_analysis_for_document,
    run_nlgeom_analysis_for_document, BoundarySide, ContactBodyInput, FemConfig, FemMesherKind,
    FemPhysicalValidityVerdict, FemSolveSnapshot, FemStatus, ModalConvergenceEvidence,
    ModalConvergenceStatus, ModalElementType, ModalFemConfig, MultiBodyContactSnapshot,
    NlgeomFemConfig,
};
use hainbuch_core::fem_physics::{
    solve_coupled_thermomechanical, solve_elastoplastic_fem, solve_nbody_contact_fem,
    solve_nlgeom_fem, ContactBodyMesh, ContactMode, ElastoplasticInput, NBodyContactInput,
    NlgeomInput, ThermalAnalysisInput, ThermalDirichletBc, ThermoMechanicalInput,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::verify::OverallEngineeringVerdict;
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_kernel::BrepSolid;
use hainbuch_sketch::Sketch2D;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::Arc;

fn build_box_doc(name: &str, lx: f64, ly: f64, lz: f64, mat: MaterialKind) -> PartDocument {
    let mut doc = PartDocument::empty(name);
    doc.material = mat;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, lx, lz, false);
    let sk_id = doc.push_feature(
        "BoxSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "BoxExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: ly,
            symmetric: true,
            reverse: false,
        },
    );
    doc
}

fn build_sym_chuck_doc(mat: MaterialKind) -> PartDocument {
    let mut doc = PartDocument::empty("Cycle19C_Chuck");
    doc.material = mat;
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 45.0, false);
    sk.add_circle(0.0, 0.0, 14.0, false);
    let sk_id = doc.push_feature(
        "RingSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "RingExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 55.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn identity_4x4() -> [[f64; 4]; 4] {
    [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]
}

fn make_rh_tet4_box(
    origin: [f64; 3],
    size: [f64; 3],
    divs: [usize; 3],
) -> (Vec<[f64; 3]>, Vec<[usize; 4]>) {
    let [nx, ny, nz] = divs;
    let mut nodes = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
    for iz in 0..=nz {
        let z = origin[2] + size[2] * (iz as f64) / (nz as f64);
        for iy in 0..=ny {
            let y = origin[1] + size[1] * (iy as f64) / (ny as f64);
            for ix in 0..=nx {
                let x = origin[0] + size[0] * (ix as f64) / (nx as f64);
                nodes.push([x, y, z]);
            }
        }
    }
    let idx = |ix: usize, iy: usize, iz: usize| -> usize {
        iz * (ny + 1) * (nx + 1) + iy * (nx + 1) + ix
    };
    let mut tets = Vec::with_capacity(nx * ny * nz * 6);
    for iz in 0..nz {
        for iy in 0..ny {
            for ix in 0..nx {
                let v000 = idx(ix, iy, iz);
                let v100 = idx(ix + 1, iy, iz);
                let v010 = idx(ix, iy + 1, iz);
                let v110 = idx(ix + 1, iy + 1, iz);
                let v001 = idx(ix, iy, iz + 1);
                let v101 = idx(ix + 1, iy, iz + 1);
                let v011 = idx(ix, iy + 1, iz + 1);
                let v111 = idx(ix + 1, iy + 1, iz + 1);
                let raw = [
                    [v000, v100, v110, v111],
                    [v000, v110, v010, v111],
                    [v000, v010, v011, v111],
                    [v000, v011, v001, v111],
                    [v000, v001, v101, v111],
                    [v000, v101, v100, v111],
                ];
                for mut t in raw {
                    let p0 = nodes[t[0]];
                    let p1 = nodes[t[1]];
                    let p2 = nodes[t[2]];
                    let p3 = nodes[t[3]];
                    let a = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
                    let b = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
                    let c = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
                    let det = a[0] * (b[1] * c[2] - b[2] * c[1])
                        - a[1] * (b[0] * c[2] - b[2] * c[0])
                        + a[2] * (b[0] * c[1] - b[1] * c[0]);
                    if det < 0.0 {
                        t.swap(1, 2);
                    }
                    tets.push(t);
                }
            }
        }
    }
    (nodes, tets)
}

fn empty_assembly_output(
    parts: Vec<BuiltAssemblyPart>,
    warnings: Vec<String>,
) -> AssemblyBuildOutput {
    let unverified_material_components: Vec<String> = parts
        .iter()
        .filter_map(|p| p.authoritative_material().err())
        .collect();
    let all_materials_verified = warnings.is_empty() && unverified_material_components.is_empty();
    let verified_total_mass_grams = if all_materials_verified {
        Some(
            parts
                .iter()
                .filter_map(|p| p.verified_mass_grams)
                .sum::<f64>(),
        )
    } else {
        None
    };
    let verified_center_of_gravity_mm = all_materials_verified.then_some([0.0, 0.0, 0.0]);
    AssemblyBuildOutput {
        components: Vec::new(),
        collisions: Vec::new(),
        bom: Vec::new(),
        total_mass_grams: verified_total_mass_grams.unwrap_or(0.0),
        center_of_gravity_mm: [0.0, 0.0, 0.0],
        min_clearance_mm: None,
        solve_status: AssemblySolveStatus::FullyConstrained,
        total_remaining_dof: 0,
        dof_status: HashMap::new(),
        mate_diagnostics: Vec::new(),
        mate_residual_mm: 0.0,
        mate_angular_residual_deg: 0.0,
        compound_solid: None,
        exploded_compound_solid: None,
        component_parts: parts,
        in_context_resolved: Vec::new(),
        diagnostics: Vec::new(),
        missing_components: Vec::new(),
        material_warnings: warnings,
        all_materials_verified,
        unverified_material_components,
        verified_total_mass_grams,
        verified_center_of_gravity_mm,
        elapsed_ms: 0.0,
    }
}

#[test]
fn e1a_unassigned_unknown_rejected_across_all_fem_binding_snapshot_and_assembly_paths() {
    let mut doc = build_box_doc(
        "E1A_UnassignedPart",
        30.0,
        20.0,
        20.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let build = doc.rebuild(0.25);
    let solid = build.solid.as_ref().expect("box solid");
    let auth = solid
        .tessellate_authoritative(0.25, 0.35)
        .expect("authoritative tessellation");
    let mate_solid = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 20.0, 0.0]).expect("mate solid");
    let mate_auth = mate_solid
        .tessellate_authoritative(0.25, 0.35)
        .expect("mate auth");
    let mate_mp = mate_solid.mass_properties();
    let make_mate_input = || ContactBodyInput {
        name: "MateBlock",
        solid: &mate_solid,
        mesh: mate_auth.mesh(),
        mass_props: &mate_mp,
        material: MaterialKind::AlloySteel42CrMo4,
        world_transform_4x4: identity_4x4(),
        explicit_provenance: Some(mate_auth.provenance()),
    };

    // NEGATIVE: Mark document UnassignedUnknown -> EVERY binding & snapshot constructor MUST fail closed!
    doc.material_status = MaterialAssignmentStatus::UnassignedUnknown;
    assert!(!doc.has_verified_material());

    assert!(capture_fem_model_binding(&doc, &build)
        .expect_err("capture_fem_model_binding must reject UnassignedUnknown")
        .contains("UnassignedUnknown"));
    assert!(capture_fem_model_binding_from_parts(
        &doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        solid,
        &build.mesh,
        &build.mass_props,
        &build.tnp_registry,
    )
    .expect_err("capture_fem_model_binding_from_parts must reject UnassignedUnknown")
    .contains("UnassignedUnknown"));
    assert!(FemSolveSnapshot::capture(&doc, &build)
        .err()
        .expect("FemSolveSnapshot::capture must reject UnassignedUnknown")
        .contains("UnassignedUnknown"));
    assert!(FemSolveSnapshot::capture_from_parts(
        &doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        solid,
        Arc::new(build.mesh.clone()),
        build.mass_props,
        build.tnp_registry.clone(),
    )
    .err()
    .expect("FemSolveSnapshot::capture_from_parts must reject UnassignedUnknown")
    .contains("UnassignedUnknown"));
    assert!(FemSolveSnapshot::capture_with_provenance(
        &doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        solid,
        Arc::new(auth.mesh().clone()),
        auth.provenance(),
        build.mass_props,
        build.tnp_registry.clone(),
    )
    .err()
    .expect("FemSolveSnapshot::capture_with_provenance must reject UnassignedUnknown")
    .contains("UnassignedUnknown"));
    assert!(FemSolveSnapshot::capture_authoritative(
        &doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        solid,
        &auth,
        build.mass_props,
        build.tnp_registry.clone(),
    )
    .err()
    .expect("FemSolveSnapshot::capture_authoritative must reject UnassignedUnknown")
    .contains("UnassignedUnknown"));
    assert!(FemSolveSnapshot::capture_from_solid_authoritative(
        &doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        solid,
        0.25,
        0.35,
        build.tnp_registry.clone(),
    )
    .err()
    .expect("FemSolveSnapshot::capture_from_solid_authoritative must reject UnassignedUnknown")
    .contains("UnassignedUnknown"));
    assert!(MultiBodyContactSnapshot::capture_for_document_and_mates(
        &doc,
        &build,
        identity_4x4(),
        &[make_mate_input()],
    )
    .err()
    .expect(
        "MultiBodyContactSnapshot::capture_for_document_and_mates must reject UnassignedUnknown"
    )
    .contains("UnassignedUnknown"));

    // NEGATIVE: MultiBodyContactSnapshot::capture_from_assembly must reject missing materials (no silent AlloySteel42CrMo4 fallback!)
    // AND must reject assemblies carrying unverified component material warnings!
    let part_a = BrepSolid::make_box([20.0, 10.0, 20.0], [0.0, 0.0, 0.0]).expect("asm part a");
    let part_b = BrepSolid::make_box([20.0, 10.0, 20.0], [0.0, 10.0, 0.0]).expect("asm part b");
    let asm_clean = empty_assembly_output(
        vec![
            BuiltAssemblyPart {
                name: "LowerBlock".into(),
                part_number: "P-1".into(),
                color: [0.5, 0.5, 0.5],
                solid: part_a.deep_copy().expect("copy a"),
                leaf_id: "root/lower_block#0".into(),
                material_status: MaterialAssignmentStatus::NativeDocumentAuthoritative,
                verified_material: Some(MaterialKind::AlloySteel42CrMo4),
                verified_mass_grams: Some(31.4),
                material_provenance_detail: "NativeDocumentAuthoritative:AlloySteel42CrMo4".into(),
                material_provenance_sha256: hainbuch_core::drawing::sha256_hex(b"e1a-lower-steel"),
                source_sha256: None,
                sidecar_sha256: None,
                source_drift_detected: false,
            },
            BuiltAssemblyPart {
                name: "UpperBlock".into(),
                part_number: "P-2".into(),
                color: [0.6, 0.6, 0.6],
                solid: part_b.deep_copy().expect("copy b"),
                leaf_id: "root/upper_block#1".into(),
                material_status: MaterialAssignmentStatus::ExplicitUserAssigned,
                verified_material: Some(MaterialKind::Aluminum6061),
                verified_mass_grams: Some(10.8),
                material_provenance_detail: "ExplicitUserAssigned:Aluminum6061".into(),
                material_provenance_sha256: hainbuch_core::drawing::sha256_hex(b"e1a-upper-alu"),
                source_sha256: None,
                sidecar_sha256: None,
                source_drift_detected: false,
            },
        ],
        Vec::new(),
    );
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly("ShortMatAsm", &asm_clean, &[]).is_err(),
        "capture_from_assembly must reject empty materials slice instead of fabricating 42CrMo4"
    );
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly(
            "OneMatAsm",
            &asm_clean,
            &[MaterialKind::Aluminum6061],
        )
        .is_err(),
        "capture_from_assembly must reject shorter materials slice instead of fabricating 42CrMo4"
    );

    let asm_unverified_mat = empty_assembly_output(
        vec![
            BuiltAssemblyPart {
                name: "StepNoMat".into(),
                part_number: "P-1".into(),
                color: [0.5, 0.5, 0.5],
                solid: part_a,
                leaf_id: "root/step_no_mat#0".into(),
                material_status: MaterialAssignmentStatus::UnassignedUnknown,
                verified_material: None,
                verified_mass_grams: None,
                material_provenance_detail: "UnassignedUnknown: plain STEP".into(),
                material_provenance_sha256: hainbuch_core::drawing::sha256_hex(
                    b"e1a-step-unverified",
                ),
                source_sha256: None,
                sidecar_sha256: None,
                source_drift_detected: false,
            },
            BuiltAssemblyPart {
                name: "UpperBlock".into(),
                part_number: "P-2".into(),
                color: [0.6, 0.6, 0.6],
                solid: part_b,
                leaf_id: "root/upper_block#1".into(),
                material_status: MaterialAssignmentStatus::NativeDocumentAuthoritative,
                verified_material: Some(MaterialKind::AlloySteel42CrMo4),
                verified_mass_grams: Some(31.4),
                material_provenance_detail: "NativeDocumentAuthoritative:AlloySteel42CrMo4".into(),
                material_provenance_sha256: hainbuch_core::drawing::sha256_hex(b"e1a-upper-steel"),
                source_sha256: None,
                sidecar_sha256: None,
                source_drift_detected: false,
            },
        ],
        vec!["StepNoMat: kein Material angegeben — Standarddichte 42CrMo4".into()],
    );
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly(
            "WarnMatAsm",
            &asm_unverified_mat,
            &[MaterialKind::AlloySteel42CrMo4, MaterialKind::AlloySteel42CrMo4],
        )
        .is_err(),
        "capture_from_assembly must fail closed when assembly reports unverified component material"
    );

    // POSITIVE: Explicit material assignment restores ALL capture paths cleanly!
    doc.assign_material_explicit(MaterialKind::AlloySteel42CrMo4);
    assert!(doc.has_verified_material());
    assert!(capture_fem_model_binding(&doc, &build).is_ok());
    assert!(FemSolveSnapshot::capture_with_provenance(
        &doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        solid,
        Arc::new(auth.mesh().clone()),
        auth.provenance(),
        build.mass_props,
        build.tnp_registry.clone(),
    )
    .is_ok());
    assert!(FemSolveSnapshot::capture_authoritative(
        &doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        solid,
        &auth,
        build.mass_props,
        build.tnp_registry.clone(),
    )
    .is_ok());
    assert!(FemSolveSnapshot::capture_from_solid_authoritative(
        &doc,
        build.geometry_stale,
        &build.blocked_feature_ids,
        solid,
        0.25,
        0.35,
        build.tnp_registry.clone(),
    )
    .is_ok());
    assert!(MultiBodyContactSnapshot::capture_for_document_and_mates(
        &doc,
        &build,
        identity_4x4(),
        &[make_mate_input()],
    )
    .is_ok());
    assert!(MultiBodyContactSnapshot::capture_from_assembly(
        "ValidMatAsm",
        &asm_clean,
        &[MaterialKind::AlloySteel42CrMo4, MaterialKind::Aluminum6061],
    )
    .is_ok());
}

#[test]
fn e1b_evidence_graph_material_status_hashing_fail_closed_and_recovery() {
    let doc = build_sym_chuck_doc(MaterialKind::AlloySteel42CrMo4);
    let build = doc.rebuild(0.25);
    let sc = EngineeringScenario::default();

    // POSITIVE baseline: native document (`NativeDocumentAuthoritative`) passes concept_design!
    assert_eq!(
        doc.material_status,
        MaterialAssignmentStatus::NativeDocumentAuthoritative
    );
    let g_native = EngineeringEvidenceGraph::build(&doc, &build, &sc);
    assert_eq!(g_native.nodes[NODE_MATERIAL].status, EvidenceStatus::Valid);
    assert_eq!(
        g_native.nodes[NODE_MATERIAL].verdict,
        VerificationVerdict::Pass
    );
    assert_eq!(
        g_native.nodes[NODE_MATERIAL]
            .key_metrics
            .get("material_verified")
            .copied(),
        Some(1.0)
    );
    assert!(
        g_native
            .evaluate_release(&ValidationPolicy::concept_design())
            .release_allowed
    );
    let native_mat_hash = g_native.nodes[NODE_MATERIAL].input_hash.clone();

    // NEGATIVE: UnassignedUnknown MUST change material hash, fail-closed NODE_MATERIAL, block release & FEM attach!
    let mut doc_unassigned = doc.clone();
    doc_unassigned.material_status = MaterialAssignmentStatus::UnassignedUnknown;
    let mut g_unassigned = EngineeringEvidenceGraph::build(&doc_unassigned, &build, &sc);
    assert_ne!(
        g_unassigned.nodes[NODE_MATERIAL].input_hash, native_mat_hash,
        "NODE_MATERIAL input_hash must hash doc.material_status so UnassignedUnknown != NativeDocumentAuthoritative"
    );
    assert_eq!(
        g_unassigned.nodes[NODE_MATERIAL].status,
        EvidenceStatus::NotVerified
    );
    assert_eq!(
        g_unassigned.nodes[NODE_MATERIAL].verdict,
        VerificationVerdict::NotVerified
    );
    assert_eq!(
        g_unassigned.nodes[NODE_MATERIAL]
            .key_metrics
            .get("material_verified")
            .copied(),
        Some(0.0)
    );
    assert!(g_unassigned.fem_material_sha256.is_empty());
    assert!(!g_unassigned.release_allowed);
    assert_ne!(g_unassigned.overall_verdict, VerificationVerdict::Pass);
    assert!(
        g_unassigned
            .limiting_factors
            .iter()
            .any(|l| l.contains("MATERIAL_UNASSIGNED_UNKNOWN")),
        "Expected explicit MATERIAL_UNASSIGNED_UNKNOWN limiting factor: {:?}",
        g_unassigned.limiting_factors
    );

    let dec_concept = g_unassigned.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec_concept.release_allowed);
    assert!(
        dec_concept
            .policy_report
            .violations
            .iter()
            .any(|v| v.node_id == NODE_MATERIAL && v.code == "MATERIAL_UNASSIGNED_UNKNOWN"),
        "Expected MATERIAL_UNASSIGNED_UNKNOWN violation on concept_design: {:?}",
        dec_concept.policy_report.violations
    );

    // Defense-in-depth: even if attacker mutates NODE_MATERIAL back to Valid/Pass + re-seals certificate,
    // empty fem_material_sha256 STILL blocks release with MATERIAL_UNASSIGNED_UNKNOWN!
    let mut g_tampered = g_unassigned.clone();
    if let Some(mat_node) = g_tampered.nodes.get_mut(NODE_MATERIAL) {
        mat_node.status = EvidenceStatus::Valid;
        mat_node.verdict = VerificationVerdict::Pass;
        mat_node.solver_verdict = VerificationVerdict::Pass;
    }
    g_tampered.recompute_certificate();
    let dec_tampered = g_tampered.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec_tampered.release_allowed);
    assert!(
        dec_tampered
            .policy_report
            .violations
            .iter()
            .any(|v| v.node_id == NODE_MATERIAL && v.code == "MATERIAL_UNASSIGNED_UNKNOWN"),
        "Tampered NODE_MATERIAL must still fail closed on empty fem_material_sha256"
    );

    // FEM attach on UnassignedUnknown document MUST fail closed!
    let ctx = JobContext::new();
    let fem_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 5,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -5_000.0],
        ..Default::default()
    };
    let native_fem =
        run_fem_analysis_for_document(&doc, &build, &fem_cfg, &ctx).expect("native fem solve");
    assert!(
        g_unassigned
            .attach_fem_evidence(&doc_unassigned, &build, &native_fem, &fem_cfg, 1.5)
            .is_err(),
        "attach_fem_evidence must reject UnassignedUnknown document"
    );
    assert!(
        g_unassigned
            .attach_fem_evidence(&doc, &build, &native_fem, &fem_cfg, 1.5)
            .is_err(),
        "attach_fem_evidence must reject graph built from UnassignedUnknown even with verified doc"
    );

    // POSITIVE RECOVERY: Explicitly assign verified material (same nominal AlloySteel42CrMo4!) ->
    // refresh_incremental detects hash transition, validates NODE_MATERIAL, and allows release!
    let unassigned_hash = g_unassigned.nodes[NODE_MATERIAL].input_hash.clone();
    doc_unassigned.assign_material_explicit(MaterialKind::AlloySteel42CrMo4);
    let rep = g_unassigned.refresh_incremental(&doc_unassigned, &build, &sc);
    assert!(
        rep.changed_roots.iter().any(|r| r == NODE_MATERIAL),
        "Assigning verified material must invalidate NODE_MATERIAL even when MaterialKind stays 42CrMo4"
    );
    assert_ne!(
        g_unassigned.nodes[NODE_MATERIAL].input_hash,
        unassigned_hash
    );
    assert_eq!(
        g_unassigned.nodes[NODE_MATERIAL].status,
        EvidenceStatus::Valid
    );
    assert_eq!(
        g_unassigned.nodes[NODE_MATERIAL].verdict,
        VerificationVerdict::Pass
    );
    assert!(!g_unassigned.fem_material_sha256.is_empty());
    assert!(g_unassigned.release_allowed);
    assert!(
        g_unassigned
            .evaluate_release(&ValidationPolicy::concept_design())
            .release_allowed
    );
}

#[test]
fn e3a_structural_fem_physical_validity_wired_into_evidence_and_release() {
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
    assert!(
        find_gmsh_binary().is_some() || !require_gmsh,
        "HAINBUCH_REQUIRE_GMSH=1 but gmsh binary not found"
    );
    let ctx = JobContext::new();
    let sc = EngineeringScenario::default();

    // 1. NEGATIVE: Large-deformation linear failure (`FailLargeDeformationInvalidatesLinearTheory`)
    //    MUST FAIL `NODE_STRUCTURAL_FEM` & block release EVEN WHEN `guard_banded_sf >= min_required_sf`!
    let doc_flange = PartDocument::sample_hainbuch_flange();
    let build_flange = doc_flange.rebuild(0.25);
    let extreme_cfg = FemConfig {
        material: doc_flange.material,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 4,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -1.0e9, 0.0],
        ..Default::default()
    };
    let extreme_fem = run_fem_analysis_for_document(&doc_flange, &build_flange, &extreme_cfg, &ctx)
        .expect("extreme linear solve");
    assert_eq!(extreme_fem.status, FemStatus::Valid);
    assert_eq!(
        extreme_fem.physical_validity.verdict,
        FemPhysicalValidityVerdict::FailLargeDeformationInvalidatesLinearTheory
    );
    assert_eq!(extreme_fem.overall_verdict, OverallEngineeringVerdict::Fail);
    assert!(!extreme_fem.safety_release_allowed);

    // Choose tiny min_required_sf well below guard_banded_sf so ONLY physical_validity catches it!
    let mut g_extreme = EngineeringEvidenceGraph::build(&doc_flange, &build_flange, &sc);
    g_extreme
        .attach_fem_evidence(&doc_flange, &build_flange, &extreme_fem, &extreme_cfg, 1e-6)
        .expect("attach extreme fem");
    let extreme_node = &g_extreme.nodes[NODE_STRUCTURAL_FEM];
    assert!(
        extreme_node.key_metrics["guard_banded_safety_factor"] > 1e-6,
        "Precondition: guard_banded_sf must exceed min_required_sf so physical_validity is decisive"
    );
    assert_eq!(extreme_node.verdict, VerificationVerdict::Fail);
    assert_eq!(extreme_node.status, EvidenceStatus::Failed);
    assert!(!g_extreme.release_allowed);

    let dec_extreme = g_extreme.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec_extreme.release_allowed);
    assert_eq!(dec_extreme.verdict, VerificationVerdict::Fail);
    assert!(
        dec_extreme
            .policy_report
            .violations
            .iter()
            .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "FEM_PHYSICAL_VALIDITY_FAILED"),
        "Expected FEM_PHYSICAL_VALIDITY_FAILED: {:?}",
        dec_extreme.policy_report.violations
    );

    // Defense-in-depth: tampering NODE_STRUCTURAL_FEM back to Valid/Pass + re-sealing STILL fails!
    let mut g_extreme_forged = g_extreme.clone();
    if let Some(n) = g_extreme_forged.nodes.get_mut(NODE_STRUCTURAL_FEM) {
        n.status = EvidenceStatus::Valid;
        n.verdict = VerificationVerdict::Pass;
        n.solver_verdict = VerificationVerdict::Pass;
    }
    g_extreme_forged.recompute_certificate();
    let dec_forged = g_extreme_forged.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec_forged.release_allowed);
    assert_eq!(dec_forged.verdict, VerificationVerdict::Fail);
    assert!(dec_forged
        .policy_report
        .violations
        .iter()
        .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "FEM_PHYSICAL_VALIDITY_FAILED"));

    // 2. NEGATIVE: VoxelHex8 exploratory solve (`NotVerifiedCoarseOrUnconvergedMesh`) MUST block
    //    release-grade policies with BOTH `FEM_VOXEL_FALLBACK_DISALLOWED` AND `FEM_PHYSICAL_VALIDITY_NOT_VERIFIED`!
    let chuck_doc = build_sym_chuck_doc(MaterialKind::AlloySteel42CrMo4);
    let chuck_build = chuck_doc.rebuild(0.25);
    let vox_ok_cfg = FemConfig {
        material: chuck_doc.material,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -5_000.0],
        ..Default::default()
    };
    let vox_ok = run_fem_analysis_for_document(&chuck_doc, &chuck_build, &vox_ok_cfg, &ctx)
        .expect("voxel ok");
    assert_eq!(
        vox_ok.physical_validity.verdict,
        FemPhysicalValidityVerdict::NotVerifiedCoarseOrUnconvergedMesh
    );
    let mut g_vox = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &sc);
    g_vox
        .attach_fem_evidence(&chuck_doc, &chuck_build, &vox_ok, &vox_ok_cfg, 1.5)
        .expect("attach voxel ok");
    let mut rel_pol = ValidationPolicy::concept_design();
    rel_pol.forbid_voxel_fem_fallback = true;
    rel_pol.require_verified_fem = true;
    let dec_vox_rel = g_vox.evaluate_release(&rel_pol);
    assert!(!dec_vox_rel.release_allowed);
    assert!(
        dec_vox_rel
            .policy_report
            .violations
            .iter()
            .any(|v| v.node_id == NODE_STRUCTURAL_FEM
                && v.code == "FEM_PHYSICAL_VALIDITY_NOT_VERIFIED"),
        "Release policy must emit FEM_PHYSICAL_VALIDITY_NOT_VERIFIED on VoxelHex8: {:?}",
        dec_vox_rel.policy_report.violations
    );

    // 2b. NEGATIVE: NotVerifiedMissingAssumptions AND coarse (< 20 elems) mesh MUST block EVEN concept_design!
    let mut g_missing_asm = g_vox.clone();
    if let Some(ref mut art) = g_missing_asm.artifacts.structural_fem {
        art.result.physical_validity.verdict =
            FemPhysicalValidityVerdict::NotVerifiedMissingAssumptions;
        art.result.physical_validity.missing_or_invalid_assumptions = true;
    }
    g_missing_asm.recompute_certificate();
    let dec_missing_asm = g_missing_asm.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec_missing_asm.release_allowed);
    assert!(
        dec_missing_asm
            .policy_report
            .violations
            .iter()
            .any(|v| v.node_id == NODE_STRUCTURAL_FEM
                && v.code == "FEM_PHYSICAL_VALIDITY_NOT_VERIFIED"),
        "NotVerifiedMissingAssumptions must emit FEM_PHYSICAL_VALIDITY_NOT_VERIFIED even on concept_design: {:?}",
        dec_missing_asm.policy_report.violations
    );

    let mut g_ultra_coarse = g_vox.clone();
    if let Some(ref mut art) = g_ultra_coarse.artifacts.structural_fem {
        art.result.num_elements = 12;
        art.result.physical_validity.verdict =
            FemPhysicalValidityVerdict::NotVerifiedCoarseOrUnconvergedMesh;
        art.result.physical_validity.mesh_quality_unverified = true;
    }
    g_ultra_coarse.recompute_certificate();
    let dec_ultra_coarse = g_ultra_coarse.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec_ultra_coarse.release_allowed);
    assert!(
        dec_ultra_coarse
            .policy_report
            .violations
            .iter()
            .any(|v| v.node_id == NODE_STRUCTURAL_FEM
                && v.code == "FEM_PHYSICAL_VALIDITY_NOT_VERIFIED"),
        "Coarse (< 20 elems) mesh must emit FEM_PHYSICAL_VALIDITY_NOT_VERIFIED even on concept_design: {:?}",
        dec_ultra_coarse.policy_report.violations
    );

    // 3. POSITIVE & YIELD-EXCEEDED NEGATIVE on Conformal Tet10 (when Gmsh is available)
    if find_gmsh_binary().is_some() {
        let t10_cfg = FemConfig {
            material: chuck_doc.material,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, 0.0, -5_000.0],
            ..Default::default()
        };
        let t10_ok = run_fem_analysis_for_document(&chuck_doc, &chuck_build, &t10_cfg, &ctx)
            .expect("tet10 ok");
        assert_eq!(t10_ok.status, FemStatus::Valid);
        assert_eq!(
            t10_ok.physical_validity.verdict,
            FemPhysicalValidityVerdict::ValidSmallStrainWithinYield
        );
        assert!(t10_ok.safety_release_allowed);

        // POSITIVE: Certified small-strain Tet10 passes both concept and release-grade FEM policy!
        let mut g_t10 = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &sc);
        g_t10
            .attach_fem_evidence(&chuck_doc, &chuck_build, &t10_ok, &t10_cfg, 1.5)
            .expect("attach tet10 ok");
        assert_eq!(
            g_t10.nodes[NODE_STRUCTURAL_FEM].status,
            EvidenceStatus::Valid
        );
        assert_eq!(
            g_t10.nodes[NODE_STRUCTURAL_FEM].verdict,
            VerificationVerdict::Pass
        );
        assert_eq!(
            g_t10.nodes[NODE_STRUCTURAL_FEM].key_metrics["physical_validity_passed"],
            1.0
        );
        assert_eq!(
            g_t10.nodes[NODE_STRUCTURAL_FEM].key_metrics["safety_release_allowed"],
            1.0
        );
        assert!(
            g_t10.evaluate_release(&rel_pol).release_allowed,
            "Certified small-strain conformal Tet10 must pass release-grade FEM gate"
        );

        // NEGATIVE: Yield-exceeded Tet10 (`FailYieldExceeded`) MUST FAIL even if min_required_sf = 0.2!
        let scale_2x_yield = (2.0 * t10_ok.yield_strength_mpa) / t10_ok.max_von_mises_mpa.max(1e-6);
        let t10_yield_cfg = FemConfig {
            force_n: [0.0, 0.0, -5_000.0 * scale_2x_yield],
            ..t10_cfg.clone()
        };
        let t10_yield =
            run_fem_analysis_for_document(&chuck_doc, &chuck_build, &t10_yield_cfg, &ctx)
                .expect("tet10 yield");
        assert_eq!(
            t10_yield.physical_validity.verdict,
            FemPhysicalValidityVerdict::FailYieldExceeded
        );
        let mut g_yield = EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &sc);
        g_yield
            .attach_fem_evidence(&chuck_doc, &chuck_build, &t10_yield, &t10_yield_cfg, 0.2)
            .expect("attach tet10 yield");
        assert_eq!(
            g_yield.nodes[NODE_STRUCTURAL_FEM].verdict,
            VerificationVerdict::Fail
        );
        let dec_yield = g_yield.evaluate_release(&ValidationPolicy::concept_design());
        assert!(!dec_yield.release_allowed);
        assert_eq!(dec_yield.verdict, VerificationVerdict::Fail);
        assert!(dec_yield
            .policy_report
            .violations
            .iter()
            .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "FEM_PHYSICAL_VALIDITY_FAILED"));
    }
}

#[test]
fn e3b_modal_convergence_sealing_invariants_and_release_gate() {
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
    assert!(
        find_gmsh_binary().is_some() || !require_gmsh,
        "HAINBUCH_REQUIRE_GMSH=1 but gmsh binary not found"
    );
    let ctx = JobContext::new();
    let sc = EngineeringScenario::default();

    // 1. DN110 Aluminium Hex8 res 6 -> 10: unconverged multi-mesh modal MUST fail closed on ALL policies!
    let mut doc_alu = PartDocument::sample_hainbuch_flange();
    doc_alu.material = MaterialKind::Aluminum6061;
    let build_alu = doc_alu.rebuild(0.25);
    let make_hex_modal_cfg = |res: usize| {
        ModalFemConfig::from_fem_config(
            FemConfig {
                grid_resolution: res,
                fixed_side: BoundarySide::BottomY,
                load_side: BoundarySide::TopY,
                material: doc_alu.material,
                mesher: FemMesherKind::VoxelHex8,
                ..Default::default()
            },
            3,
        )
    };
    let hex6 = run_modal_analysis_for_document(&doc_alu, &build_alu, &make_hex_modal_cfg(6), &ctx)
        .expect("hex6 modal");
    let cfg10 = make_hex_modal_cfg(10);
    let mut hex10 =
        run_modal_analysis_for_document(&doc_alu, &build_alu, &cfg10, &ctx).expect("hex10 modal");
    assert!(hex10.verify_integrity());
    assert!(hex10.verify_numerical_invariants().is_ok());

    // Pillar 1 seal tampering checks on all 4 newly sealed fields!
    let mut t_eig = hex10.clone();
    t_eig.numerical_eigen_converged = false;
    assert!(
        !t_eig.verify_integrity(),
        "Tampering numerical_eigen_converged must break v3 seal"
    );
    assert!(
        t_eig.verify_numerical_invariants().is_err(),
        "numerical_eigen_converged=false must fail Pillar 2 invariants"
    );

    let mut t_rel = hex10.clone();
    t_rel.release_bindable = true;
    assert!(
        !t_rel.verify_integrity(),
        "Tampering release_bindable must break v3 seal"
    );
    assert!(
        t_rel.verify_numerical_invariants().is_err(),
        "release_bindable=true on SingleMeshUnverified must fail Pillar 2 invariants"
    );

    let mut t_ov = hex10.clone();
    t_ov.overall_verdict = OverallEngineeringVerdict::Pass;
    assert!(
        !t_ov.verify_integrity(),
        "Tampering overall_verdict must break v3 seal"
    );
    assert!(
        t_ov.verify_numerical_invariants().is_err(),
        "overall_verdict=Pass on SingleMeshUnverified must fail Pillar 2 invariants"
    );

    let mut t_conv = hex10.clone();
    t_conv.convergence.status = ModalConvergenceStatus::MultiMeshConvergedWithModeTracking;
    t_conv.convergence.converged = true;
    assert!(
        !t_conv.verify_integrity(),
        "Tampering convergence must break v3 seal"
    );
    assert!(
        t_conv.verify_numerical_invariants().is_err(),
        "Forged inconsistent MultiMeshConvergedWithModeTracking must fail Pillar 2 invariants"
    );

    let mut t_nan = hex10.clone();
    t_nan.convergence.max_frequency_change_pct = Some(f64::NAN);
    assert!(
        compute_modal_result_payload_sha256(&t_nan).is_err(),
        "NaN in convergence.max_frequency_change_pct must fail Pillar 1 payload hash"
    );

    // Pre-tampered modal result CANNOT be laundered via apply_convergence_evidence!
    let ev_unconv = assess_modal_mesh_convergence(&hex6, &hex10, 5.0, 0.80, None);
    assert_eq!(
        ev_unconv.status,
        ModalConvergenceStatus::MultiMeshUnconverged
    );
    let mut launder_attempt = hex10.clone();
    launder_attempt.modes[0].frequency_hz += 123.0;
    assert!(!launder_attempt.verify_integrity());
    launder_attempt.apply_convergence_evidence(ev_unconv.clone());
    assert!(
        !launder_attempt.verify_integrity(),
        "apply_convergence_evidence must never re-seal an already tampered result"
    );

    // Legitimate apply_convergence_evidence re-seals intact integrity while remaining NotVerified!
    hex10.apply_convergence_evidence(ev_unconv);
    assert!(hex10.verify_integrity());
    assert!(!hex10.release_bindable);
    assert_eq!(
        hex10.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );

    // Attaching MultiMeshUnconverged to EvidenceGraph MUST block release even under concept_design!
    let mut g_unconv = EngineeringEvidenceGraph::build(&doc_alu, &build_alu, &sc);
    g_unconv
        .attach_modal_fem_evidence(&doc_alu, &build_alu, &hex10, &cfg10, None)
        .expect("attach unconverged modal");
    assert_eq!(
        g_unconv.nodes[NODE_MODAL_FEM].verdict,
        VerificationVerdict::NotVerified
    );
    assert_eq!(
        g_unconv.nodes[NODE_MODAL_FEM].status,
        EvidenceStatus::NotVerified
    );
    let dec_unconv = g_unconv.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!dec_unconv.release_allowed);
    assert!(dec_unconv
        .policy_report
        .violations
        .iter()
        .any(|v| v.node_id == NODE_MODAL_FEM && v.code == "MODAL_CONVERGENCE_UNVERIFIED"));

    // 2. Conformal Tet10 cantilever beam:
    //    - Single-mesh `SingleMeshUnverified` MUST be blocked by release-grade modal policy!
    //    - Multi-mesh converged `MultiMeshConvergedWithModeTracking` (`release_bindable = true`)
    //      MUST re-seal cleanly and PASS release-grade modal policy!
    if find_gmsh_binary().is_some() {
        let l_mm = 100.0_f64;
        let b_mm = 10.0_f64;
        let h_mm = 10.0_f64;
        let beam_doc = build_box_doc(
            "E3B_CantileverBeam",
            l_mm,
            h_mm,
            b_mm,
            MaterialKind::AlloySteel42CrMo4,
        );
        let beam_build = beam_doc.rebuild(0.15);
        let beam_sc = EngineeringScenario {
            min_wall: hainbuch_core::engineering::LengthMm(1.0),
            operating_rpm: hainbuch_core::engineering::Rpm(2_000.0),
            spin_axis: hainbuch_core::metrology::BalancingAxis::X,
            cutting_torque: hainbuch_core::engineering::TorqueNm(10.0),
            axial_cutting_force: hainbuch_core::engineering::ForceN(200.0),
            axial_draw_force: hainbuch_core::engineering::ForceN(15_000.0),
            workpiece_od: hainbuch_core::engineering::LengthMm(20.0),
            workpiece_id: hainbuch_core::engineering::LengthMm(0.0),
            target_max_tir_um: 100.0,
            ..EngineeringScenario::default()
        };
        let e_pa = beam_doc.material.youngs_modulus_mpa() * 1.0e6;
        let rho_kg_m3 = beam_doc.material.density_g_cm3() * 1_000.0;
        let l_m = l_mm * 1.0e-3;
        let b_m = b_mm * 1.0e-3;
        let h_m = h_mm * 1.0e-3;
        let beta1_l = 1.875_104_068_711_961_f64;
        let f1_analytical_hz = (beta1_l * beta1_l / (2.0 * PI * l_m * l_m))
            * (e_pa * (b_m * h_m.powi(3) / 12.0) / (rho_kg_m3 * b_m * h_m)).sqrt();

        let make_beam_cfg = |res: usize| {
            ModalFemConfig::from_fem_config(
                FemConfig {
                    grid_resolution: res,
                    fixed_side: BoundarySide::LeftX,
                    load_side: BoundarySide::RightX,
                    material: beam_doc.material,
                    mesher: FemMesherKind::ConformalTet10Gmsh,
                    ..Default::default()
                },
                3,
            )
        };
        let cfg_coarse = make_beam_cfg(6);
        let cfg_fine = make_beam_cfg(10);
        let beam_coarse =
            run_modal_analysis_for_document(&beam_doc, &beam_build, &cfg_coarse, &ctx)
                .expect("coarse beam modal");
        let mut beam_fine =
            run_modal_analysis_for_document(&beam_doc, &beam_build, &cfg_fine, &ctx)
                .expect("fine beam modal");
        assert_eq!(
            beam_fine.convergence.status,
            ModalConvergenceStatus::SingleMeshUnverified
        );
        assert!(!beam_fine.release_bindable);

        // Release-grade modal policy (forbid_voxel_fem_fallback = true + require_verified_modal_fem = true)
        let mut rel_modal_pol = ValidationPolicy::concept_design();
        rel_modal_pol.name = "release_grade_modal_gate".into();
        rel_modal_pol.forbid_voxel_fem_fallback = true;
        rel_modal_pol.require_verified_modal_fem = true;

        // NEGATIVE: Single-mesh Tet10 MUST NEVER pass release-grade modal policy!
        let mut g_single = EngineeringEvidenceGraph::build(&beam_doc, &beam_build, &beam_sc);
        g_single
            .attach_modal_fem_evidence(&beam_doc, &beam_build, &beam_fine, &cfg_fine, Some(100.0))
            .expect("attach single-mesh tet10 modal");
        assert_eq!(
            g_single.nodes[NODE_MODAL_FEM].key_metrics["modal_release_bindable"],
            0.0
        );
        let dec_single_rel = g_single.evaluate_release(&rel_modal_pol);
        assert!(!dec_single_rel.release_allowed);
        assert!(
            dec_single_rel
                .policy_report
                .violations
                .iter()
                .any(|v| v.node_id == NODE_MODAL_FEM && v.code == "MODAL_CONVERGENCE_UNVERIFIED"),
            "Single-mesh modal must emit MODAL_CONVERGENCE_UNVERIFIED on release policy: {:?}",
            dec_single_rel.policy_report.violations
        );

        // NEGATIVE: Forged empty MultiMeshConvergedWithModeTracking cannot become release_bindable!
        let mut forged_ev = ModalConvergenceEvidence::single_mesh_unverified(
            beam_fine.num_elements,
            ModalElementType::Tet10,
        );
        forged_ev.status = ModalConvergenceStatus::MultiMeshConvergedWithModeTracking;
        forged_ev.converged = true;
        let mut forged_beam = beam_fine.clone();
        forged_beam.apply_convergence_evidence(forged_ev);
        assert!(
            !forged_beam.release_bindable,
            "Forged inconsistent convergence evidence must downgrade fail-closed"
        );

        // POSITIVE: Genuine multi-mesh convergence re-seals Schema v3 integrity & PASSES release-grade modal policy!
        let ev_beam = assess_modal_mesh_convergence(
            &beam_coarse,
            &beam_fine,
            3.0,
            0.90,
            Some(f1_analytical_hz),
        );
        assert_eq!(
            ev_beam.status,
            ModalConvergenceStatus::MultiMeshConvergedWithModeTracking
        );
        beam_fine.apply_convergence_evidence(ev_beam);
        assert!(beam_fine.release_bindable);
        assert_eq!(beam_fine.overall_verdict, OverallEngineeringVerdict::Pass);
        assert!(
            beam_fine.verify_integrity(),
            "apply_convergence_evidence must re-seal intact Schema v3 modal certificate"
        );
        assert!(beam_fine.verify_numerical_invariants().is_ok());

        let mut g_conv = EngineeringEvidenceGraph::build(&beam_doc, &beam_build, &beam_sc);
        g_conv
            .attach_modal_fem_evidence(&beam_doc, &beam_build, &beam_fine, &cfg_fine, Some(100.0))
            .expect("attach converged multi-mesh tet10 modal");
        assert_eq!(
            g_conv.nodes[NODE_MODAL_FEM].key_metrics["modal_release_bindable"],
            1.0
        );
        let dec_conv_rel = g_conv.evaluate_release(&rel_modal_pol);
        assert!(
            dec_conv_rel.release_allowed,
            "Converged multi-mesh conformal Tet10 modal must pass release-grade modal policy: {:?}",
            dec_conv_rel.policy_report.violations
        );
    }
}

#[test]
fn e3c_nlgeom_non_finite_geometric_stiffening_ratio_rejected_in_pillar1_and_pillar2() {
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").as_deref() == Ok("1");
    assert!(
        find_gmsh_binary().is_some() || !require_gmsh,
        "HAINBUCH_REQUIRE_GMSH=1 but gmsh binary not found"
    );
    if find_gmsh_binary().is_none() {
        return;
    }
    let doc = build_box_doc(
        "E3C_NlgeomBar",
        40.0,
        10.0,
        10.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let build = doc.rebuild(0.25);
    let ctx = JobContext::new();
    let nl_cfg = NlgeomFemConfig::from_fem_config(
        FemConfig {
            material: doc.material,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            grid_resolution: 5,
            fixed_side: BoundarySide::LeftX,
            load_side: BoundarySide::RightX,
            force_n: [0.0, -500.0, 0.0],
            ..Default::default()
        },
        3,
    );
    let nl_ok =
        run_nlgeom_analysis_for_document(&doc, &build, &nl_cfg, &ctx).expect("doc-bound nlgeom");
    assert!(nl_ok.converged);
    assert!(nl_ok.geometric_stiffening_ratio.is_finite());
    assert!(compute_nlgeom_result_payload_sha256(&nl_ok).is_ok());
    assert!(nl_ok.verify_integrity());
    assert!(nl_ok.verify_numerical_invariants().is_ok());

    for bad_ratio in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut tampered = nl_ok.clone();
        tampered.geometric_stiffening_ratio = bad_ratio;
        assert!(
            compute_nlgeom_result_payload_sha256(&tampered).is_err(),
            "Pillar 1 payload hash must reject non-finite geometric_stiffening_ratio={bad_ratio}"
        );
        assert!(
            !tampered.verify_integrity(),
            "Pillar 1 verify_integrity must reject non-finite geometric_stiffening_ratio={bad_ratio}"
        );
        assert!(
            tampered.verify_numerical_invariants().is_err(),
            "Pillar 2 verify_numerical_invariants must reject geometric_stiffening_ratio={bad_ratio}"
        );
    }
}

#[test]
fn e3d_pillar2_numerical_invariants_thermomechanical_nbody_contact_elastoplastic_nlgeom() {
    // 1. ThermoMechanicalResult (fem_physics.rs)
    let (nodes, tets) = make_rh_tet4_box([0.0, 0.0, 0.0], [20.0, 10.0, 10.0], [3, 2, 2]);
    let left_nodes: Vec<usize> = nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0].abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let right_nodes: Vec<usize> = nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 20.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let tm_ok = solve_coupled_thermomechanical(&ThermoMechanicalInput {
        thermal: ThermalAnalysisInput {
            nodes_mm: nodes.clone(),
            tets: tets.clone(),
            conductivity_w_mk: MaterialKind::AlloySteel42CrMo4.thermal_conductivity_w_mk(),
            internal_heat_w_m3: 0.0,
            dirichlet_bcs: vec![
                ThermalDirichletBc {
                    node_indices: left_nodes.clone(),
                    temperature_c: 20.0,
                },
                ThermalDirichletBc {
                    node_indices: right_nodes.clone(),
                    temperature_c: 120.0,
                },
            ],
            convection_bcs: Vec::new(),
            heat_flux_bcs: Vec::new(),
        },
        ref_temp_c: 20.0,
        alpha_per_k: MaterialKind::AlloySteel42CrMo4.thermal_expansion_per_k(),
        youngs_modulus_mpa: MaterialKind::AlloySteel42CrMo4.youngs_modulus_mpa(),
        poissons_ratio: MaterialKind::AlloySteel42CrMo4.poissons_ratio(),
        yield_strength_mpa: MaterialKind::AlloySteel42CrMo4.yield_strength_mpa(),
        fixed_nodes: left_nodes.clone(),
        fixed_dofs: Vec::new(),
        nodal_forces_n: Vec::new(),
    })
    .expect("coupled thermomechanical solve");
    assert!(
        tm_ok.verify_numerical_invariants().is_ok(),
        "Valid ThermoMechanicalResult must pass Pillar 2: {:?}",
        tm_ok.verify_numerical_invariants()
    );

    // Negative: NaN in element_stress_voigt_mpa
    let mut tm_nan_voigt = tm_ok.clone();
    tm_nan_voigt.element_stress_voigt_mpa[0][2] = f64::NAN;
    assert!(tm_nan_voigt.verify_numerical_invariants().is_err());

    // Negative: Voigt tensor inconsistent with element_von_mises_mpa
    let mut tm_voigt_mismatch = tm_ok.clone();
    tm_voigt_mismatch.element_stress_voigt_mpa[0][0] += 250.0;
    assert!(tm_voigt_mismatch.verify_numerical_invariants().is_err());

    // Negative: max_von_mises_mpa disagrees with element peak
    let mut tm_peak_vm = tm_ok.clone();
    tm_peak_vm.max_von_mises_mpa += 50.0;
    assert!(tm_peak_vm.verify_numerical_invariants().is_err());

    // Negative: max_displacement_mm disagrees with nodal peak
    let mut tm_peak_u = tm_ok.clone();
    tm_peak_u.max_displacement_mm += 0.5;
    assert!(tm_peak_u.verify_numerical_invariants().is_err());

    // Negative: element_flux_w_m2 length mismatch
    let mut tm_flux_len = tm_ok.clone();
    tm_flux_len.thermal.element_flux_w_m2.pop();
    assert!(tm_flux_len.verify_numerical_invariants().is_err());

    // 2. NBodyContactResult (fem_nonlinear.rs) — 3 stacked blocks => 2 contact interfaces!
    let (n0, t0) = make_rh_tet4_box([0.0, 0.0, 0.0], [10.0, 10.0, 10.0], [2, 2, 2]);
    let (n1, t1) = make_rh_tet4_box([0.0, 10.0, 0.0], [10.0, 10.0, 10.0], [2, 2, 2]);
    let (n2, t2) = make_rh_tet4_box([0.0, 20.0, 0.0], [10.0, 10.0, 10.0], [2, 2, 2]);
    let fix_b0: Vec<usize> = n0
        .iter()
        .enumerate()
        .filter(|(_, p)| p[1].abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let top_b2: Vec<usize> = n2
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[1] - 30.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let f_per_node = -1_000.0 / (top_b2.len() as f64);
    let forces_b2: Vec<(usize, [f64; 3])> = top_b2
        .iter()
        .map(|&i| (i, [100.0 / (top_b2.len() as f64), f_per_node, 0.0]))
        .collect();
    let steel = MaterialKind::AlloySteel42CrMo4;
    let mk_body = |name: &str, bn: Vec<[f64; 3]>, bt: Vec<[usize; 4]>| ContactBodyMesh {
        name: name.into(),
        nodes_mm: bn,
        tets: bt,
        youngs_modulus_mpa: steel.youngs_modulus_mpa(),
        poissons_ratio: steel.poissons_ratio(),
        yield_strength_mpa: steel.yield_strength_mpa(),
    };
    let nc_ok = solve_nbody_contact_fem(&NBodyContactInput {
        bodies: vec![
            mk_body("Base", n0, t0),
            mk_body("Mid", n1, t1),
            mk_body("Top", n2, t2),
        ],
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.30 },
        contact_tolerance_mm: 0.1,
        fixed_body_index: 0,
        fixed_nodes: fix_b0,
        fixed_dofs: Vec::new(),
        loaded_body_index: 2,
        nodal_forces_n: forces_b2,
        bolt_pretension_n: 0.0,
    })
    .expect("3-body contact solve");
    assert_eq!(
        nc_ok.interfaces.len(),
        2,
        "Expected 2 interfaces in 3-body stack"
    );
    assert!(
        nc_ok.verify_numerical_invariants().is_ok(),
        "Valid 3-body contact must pass Pillar 2: {:?}",
        nc_ok.verify_numerical_invariants()
    );

    // Negative: Opposing signed normal_force_n cancelling in sum_fn MUST fail closed!
    let mut nc_cancel_fn = nc_ok.clone();
    let total_fn = nc_cancel_fn.total_transmitted_normal_force_n;
    nc_cancel_fn.interfaces[0].normal_force_n = total_fn + 500.0;
    nc_cancel_fn.interfaces[1].normal_force_n = -500.0;
    assert!(
        nc_cancel_fn.verify_numerical_invariants().is_err(),
        "Opposing signed per-interface normal forces cancelling in sum_fn must fail closed"
    );

    // Negative: Opposing signed tangential_force_n cancelling in sum_ft MUST fail closed!
    let mut nc_cancel_ft = nc_ok.clone();
    let total_ft = nc_cancel_ft.total_transmitted_tangential_force_n;
    nc_cancel_ft.interfaces[0].tangential_force_n = total_ft + 250.0;
    nc_cancel_ft.interfaces[1].tangential_force_n = -250.0;
    assert!(
        nc_cancel_ft.verify_numerical_invariants().is_err(),
        "Opposing signed per-interface tangential forces cancelling in sum_ft must fail closed"
    );

    // Negative: Non-finite normal_a_to_b MUST fail closed!
    let mut nc_nan_norm = nc_ok.clone();
    nc_nan_norm.interfaces[0].normal_a_to_b[1] = f64::NAN;
    assert!(nc_nan_norm.verify_numerical_invariants().is_err());

    // 3. ElastoplasticResult (fem_nonlinear.rs)
    let ep_forces: Vec<(usize, [f64; 3])> = right_nodes
        .iter()
        .map(|&i| (i, [10_000.0 / (right_nodes.len() as f64), 0.0, 0.0]))
        .collect();
    let ep_ok = solve_elastoplastic_fem(&ElastoplasticInput {
        nodes_mm: nodes.clone(),
        tets: tets.clone(),
        youngs_modulus_mpa: steel.youngs_modulus_mpa(),
        poissons_ratio: steel.poissons_ratio(),
        yield_strength_mpa: steel.yield_strength_mpa(),
        tangent_modulus_mpa: 0.05 * steel.youngs_modulus_mpa(),
        fixed_nodes: left_nodes.clone(),
        fixed_dofs: Vec::new(),
        nodal_forces_n: ep_forces.clone(),
        num_load_steps: 3,
    })
    .expect("elastoplastic solve");
    assert!(ep_ok.verify_numerical_invariants().is_ok());

    let mut ep_nan_curve = ep_ok.clone();
    ep_nan_curve.load_disp_curve[0].1 = f64::NAN;
    assert!(ep_nan_curve.verify_numerical_invariants().is_err());

    let mut ep_neg_curve = ep_ok.clone();
    ep_neg_curve.load_disp_curve[0].1 = -0.1;
    assert!(ep_neg_curve.verify_numerical_invariants().is_err());

    let mut ep_nan_res = ep_ok.clone();
    ep_nan_res.max_residual_history[0] = f64::INFINITY;
    assert!(ep_nan_res.verify_numerical_invariants().is_err());

    // 4. NlgeomResult (fem_nonlinear.rs)
    let nl_ok = solve_nlgeom_fem(&NlgeomInput {
        nodes_mm: nodes,
        tets,
        youngs_modulus_mpa: steel.youngs_modulus_mpa(),
        poissons_ratio: steel.poissons_ratio(),
        fixed_nodes: left_nodes,
        fixed_dofs: Vec::new(),
        nodal_forces_n: ep_forces,
        num_load_steps: 3,
    })
    .expect("nlgeom solve");
    assert!(nl_ok.verify_numerical_invariants().is_ok());

    let mut nl_nan_curve = nl_ok.clone();
    nl_nan_curve.load_disp_curve[0].0 = f64::NAN;
    assert!(nl_nan_curve.verify_numerical_invariants().is_err());

    let mut nl_neg_curve = nl_ok.clone();
    nl_neg_curve.load_disp_curve[0].1 = -1.0;
    assert!(nl_neg_curve.verify_numerical_invariants().is_err());
}

#[test]
fn e3e_empty_nodal_arrays_rejected_on_valid_fem_result() {
    let doc = build_box_doc(
        "E3E_EmptyFields",
        30.0,
        20.0,
        20.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let build = doc.rebuild(0.25);
    let binding = capture_fem_model_binding(&doc, &build).expect("binding");
    let ctx = JobContext::new();
    let cfg = FemConfig {
        material: doc.material,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 5,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -5_000.0, 0.0],
        ..Default::default()
    };
    let valid_fem = run_fem_analysis_for_document(&doc, &build, &cfg, &ctx).expect("valid fem");
    assert_eq!(valid_fem.status, FemStatus::Valid);
    assert!(!valid_fem.vertex_von_mises_mpa.is_empty());
    assert_eq!(
        valid_fem.vertex_von_mises_mpa.len(),
        build.mesh.positions.len()
    );
    assert!(valid_fem.verify_integrity());
    assert!(valid_fem.verify_numerical_invariants().valid);
    assert!(valid_fem
        .verify_model_binding(&binding, &cfg, &build.mesh, Some(&build.tnp_registry))
        .is_ok());

    // NEGATIVE 1: Empty `0 == 0` nodal arrays on `FemStatus::Valid` MUST fail Pillar 1, Pillar 1b, & Pillar 2!
    let mut empty_valid = valid_fem.clone();
    empty_valid.vertex_von_mises_mpa.clear();
    empty_valid.vertex_displacements.clear();
    let integ_rep = empty_valid.verify_integrity_detailed();
    assert!(
        !integ_rep.valid,
        "Empty 0==0 nodal arrays on FemStatus::Valid must fail verify_integrity_detailed"
    );
    assert!(
        integ_rep
            .errors
            .iter()
            .any(|e| e.contains("Leere Knotenergebnisfelder")),
        "Expected explicit empty nodal field diagnostic, got: {:?}",
        integ_rep.errors
    );
    assert!(
        !empty_valid.verify_numerical_invariants().valid,
        "Empty 0==0 nodal arrays on FemStatus::Valid must fail verify_numerical_invariants"
    );
    assert!(
        empty_valid
            .verify_model_binding(&binding, &cfg, &build.mesh, Some(&build.tnp_registry))
            .is_err(),
        "Empty 0==0 nodal arrays on FemStatus::Valid must fail verify_model_binding"
    );

    // NEGATIVE 2: Non-empty truncated nodal arrays (1 == 1 != mesh.positions.len()) MUST fail verify_model_binding!
    let mut trunc_valid = valid_fem.clone();
    trunc_valid.vertex_von_mises_mpa.truncate(1);
    trunc_valid.vertex_displacements.truncate(1);
    let bind_errs = trunc_valid
        .verify_model_binding(&binding, &cfg, &build.mesh, Some(&build.tnp_registry))
        .expect_err("Truncated nodal arrays must fail verify_model_binding");
    assert!(
        bind_errs
            .iter()
            .any(|e| e.contains("stimmt nicht mit RenderMesh ueberein")),
        "Expected explicit RenderMesh vertex length mismatch diagnostic, got: {:?}",
        bind_errs
    );

    // POSITIVE CONTROL: Non-Valid sealed result (e.g. InvalidZeroForce) keeps verify_integrity() == true
    // while verify_numerical_invariants() reports !valid!
    let zero_cfg = FemConfig {
        force_n: [0.0, 0.0, 0.0],
        ..cfg
    };
    let zero_fem = run_fem_analysis_for_document(&doc, &build, &zero_cfg, &ctx)
        .expect("zero-force sealed result");
    assert_eq!(zero_fem.status, FemStatus::InvalidZeroForce);
    assert!(
        zero_fem.verify_integrity(),
        "Non-Valid sealed FemResult must remain integrity-intact"
    );
    assert!(!zero_fem.verify_numerical_invariants().valid);
}
