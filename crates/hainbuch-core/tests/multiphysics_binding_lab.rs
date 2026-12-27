//! Multi-Physics FEM Integrity & Evidence Binding Integration Lab (Schema v3).
//!
//! Covers:
//! 1. Baseline (`3743a17`) gap reproductions (unbound solves, missing/legacy certs, cross-model
//!    swaps, post-solve tampering, cross-kind swaps, self-promoted `PhysicallyValidated`, and
//!    exploratory solver promotion) — verifying EVERY attack fails closed before Solve, Attach,
//!    and Release.
//! 2. Positive analytical AND live CalculiX (`ccx`, respecting `HAINBUCH_REQUIRE_CCX=1`) cross-checks
//!    for Thermal (`*HEAT TRANSFER`), Thermo-Mechanical (`*STATIC` + `*TEMPERATURE`), Modal
//!    (`*FREQUENCY`), and Linear Buckling (`*BUCKLE`) + `EngineeringEvidenceGraph` and `verify.rs`.

use hainbuch_core::engineering::EngineeringScenario;
use hainbuch_core::evidence::{
    ContentHash, EngineeringEvidence, EngineeringEvidenceGraph, EvidenceId, EvidenceNodeRecord,
    EvidenceStatus, PhysicalCalibrationCertificate, PhysicalMeasuredSample, SolverIdentity,
    TrustedCalibrationLab, TrustedCalibrationLabRegistry, UncertaintyBudget, ValidationLevel,
    ValidationPolicy, NODE_BUCKLING_FEM, NODE_EXPLORATORY_MULTIPHYSICS_FEM, NODE_MODAL_FEM,
    NODE_THERMAL_FEM, NODE_THERMOMECHANICAL_FEM,
};
use hainbuch_core::fem::{
    build_discrete_tet10_problem, run_buckling_analysis, run_buckling_analysis_on_snapshot,
    run_elastoplastic_exploratory_on_snapshot, run_modal_analysis, run_modal_analysis_on_snapshot,
    run_nlgeom_exploratory_on_snapshot, run_thermal_analysis, run_thermal_analysis_on_snapshot,
    run_thermomechanical_analysis, run_thermomechanical_analysis_on_snapshot,
    wrap_exploratory_multiphysics_result, BoundarySide, BucklingFemConfig, FemConfig,
    FemMesherKind, FemSolveSnapshot, FemStatus, ModalFemConfig, MultiPhysicsReleaseClassification,
    MultiPhysicsSolverKind, ThermalFemConfig, ThermoMechanicalFemConfig,
    MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION, MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE,
};
use hainbuch_core::fem_physics::{
    solve_coupled_thermomechanical, solve_linear_buckling, solve_steady_state_thermal,
    BucklingAnalysisInput, MultiBodyContactResult, ThermalAnalysisInput, ThermalDirichletBc,
    ThermoMechanicalInput,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::verify::{
    verify_part_engineering, CheckStatus, EngineeringSpec, FemBucklingRequirement,
    FemThermalRequirement,
};
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_sketch::Sketch2D;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::Command;

fn build_box_part(
    name: &str,
    bx: f64,
    bz: f64,
    length_y: f64,
    material: MaterialKind,
) -> (PartDocument, hainbuch_core::eval::RebuildOutput) {
    let mut doc = PartDocument::empty(name);
    doc.material = material;
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, bx, bz, false);
    let sid = doc.push_feature(
        "Section",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Extrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: length_y,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.25);
    assert!(out.solid.is_some() && !out.geometry_stale);
    (doc, out)
}

fn build_sym_chuck_doc(
    material: MaterialKind,
) -> (PartDocument, hainbuch_core::eval::RebuildOutput) {
    let mut doc = PartDocument::empty("Hainbuch_MP_Chuck");
    doc.material = material;
    let mut sk_body = Sketch2D::new();
    sk_body.add_circle(0.0, 0.0, 42.0, false);
    let s1 = doc.push_feature(
        "BodySketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_body,
        },
    );
    doc.push_feature(
        "BodyExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: 52.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_bore = Sketch2D::new();
    sk_bore.add_circle(0.0, 0.0, 16.0, false);
    let s2 = doc.push_feature(
        "BoreSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_bore,
        },
    );
    doc.push_feature(
        "BoreCut",
        FeatureKind::ExtrudeCut {
            sketch_id: s2,
            depth_mm: 52.0,
            symmetric: false,
            reverse: false,
            through_all: true,
        },
    );
    let out = doc.rebuild(0.25);
    assert!(out.solid.is_some() && !out.geometry_stale);
    (doc, out)
}

fn resolve_ccx_or_skip(test_name: &str) -> Option<PathBuf> {
    let require_ccx = std::env::var("HAINBUCH_REQUIRE_CCX").as_deref() == Ok("1");
    let found = hainbuch_core::tolerance_scan::find_calculix_binary();
    match found {
        Some(path) => Some(path),
        None if require_ccx => panic!(
            "HAINBUCH_REQUIRE_CCX=1 set, but CalculiX (ccx) binary not found! ({test_name} cannot skip independent solver verification)"
        ),
        None => {
            eprintln!(
                "[SKIPPED_OPTIONAL_CCX] {test_name}: CalculiX (ccx) binary not found (set HAINBUCH_REQUIRE_CCX=1 to require)."
            );
            None
        }
    }
}

fn run_raw_ccx(ccx_bin: &Path, work_dir: &Path, stem: &str, inp_text: &str) -> String {
    std::fs::create_dir_all(work_dir).expect("create ccx work dir");
    let inp_path = work_dir.join(format!("{stem}.inp"));
    let dat_path = work_dir.join(format!("{stem}.dat"));
    let _ = std::fs::remove_file(&dat_path);
    std::fs::write(&inp_path, inp_text).expect("write ccx .inp");

    let output = Command::new(ccx_bin)
        .current_dir(work_dir)
        .env("OMP_NUM_THREADS", "1")
        .env("CCX_NPROC_EQUATION_SOLVER", "1")
        .args(["-i", stem])
        .output()
        .expect("spawn CalculiX ccx");
    assert!(
        output.status.success(),
        "CalculiX failed on {stem}:\nstdout={}\nstderr={}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    );
    std::fs::read_to_string(&dat_path).expect("read CalculiX .dat output")
}

/// Builds a conforming Kuhn 6-tet-per-hex structured Tet4 box mesh over `[0, lx] x [0, ly] x [0, lz]`.
fn make_structured_tet4_box(
    lx: f64,
    ly: f64,
    lz: f64,
    nx: usize,
    ny: usize,
    nz: usize,
) -> (Vec<[f64; 3]>, Vec<[usize; 4]>) {
    let mut nodes = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                nodes.push([
                    lx * (i as f64) / (nx as f64),
                    ly * (j as f64) / (ny as f64),
                    lz * (k as f64) / (nz as f64),
                ]);
            }
        }
    }
    let idx = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;
    let mut tets = Vec::with_capacity(nx * ny * nz * 6);
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let n000 = idx(i, j, k);
                let n100 = idx(i + 1, j, k);
                let n110 = idx(i + 1, j + 1, k);
                let n010 = idx(i, j + 1, k);
                let n001 = idx(i, j, k + 1);
                let n101 = idx(i + 1, j, k + 1);
                let n111 = idx(i + 1, j + 1, k + 1);
                let n011 = idx(i, j + 1, k + 1);
                // Orient each tet with strictly positive signed determinant (`det > 0`) for CalculiX C3D4!
                for mut tet in [
                    [n000, n100, n110, n111],
                    [n000, n110, n010, n111],
                    [n000, n010, n011, n111],
                    [n000, n011, n001, n111],
                    [n000, n001, n101, n111],
                    [n000, n101, n100, n111],
                ] {
                    let p0 = nodes[tet[0]];
                    let p1 = nodes[tet[1]];
                    let p2 = nodes[tet[2]];
                    let p3 = nodes[tet[3]];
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
}

fn write_c3d4_mesh_block(buf: &mut String, nodes: &[[f64; 3]], tets: &[[usize; 4]]) {
    use std::fmt::Write as _;
    let _ = writeln!(buf, "*NODE, NSET=NALL");
    for (i, p) in nodes.iter().enumerate() {
        let _ = writeln!(
            buf,
            "{}, {:.11e}, {:.11e}, {:.11e}",
            i + 1,
            p[0],
            p[1],
            p[2]
        );
    }
    let _ = writeln!(buf, "*ELEMENT, TYPE=C3D4, ELSET=EALL");
    for (e, t) in tets.iter().enumerate() {
        let _ = writeln!(
            buf,
            "{}, {}, {}, {}, {}",
            e + 1,
            t[0] + 1,
            t[1] + 1,
            t[2] + 1,
            t[3] + 1
        );
    }
}

/// 1. Baseline (`3743a17`) gap reproduction & negative gate tests:
///    - Unbound solves (`model_hash == None`) cannot attach to `EngineeringEvidenceGraph`,
///    - Missing certificates & legacy schema v0/v2 certificates fail closed at Integrity, Attach & Release,
///    - Foreign model, stale revision, material drift (`E`, `nu`, `density`, `alpha`, `k`),
///    - Changed thermal/load/BC/mode configs (`t_hot_c`, `k_w_mk`, `load_n`, `num_modes`),
///    - Post-solve tampering of `max_temp_c`, `max_von_mises_mpa`, `first_natural_freq_hz`, `critical_load_factor`,
///    - Cross-kind certificate swap (Thermal <-> Modal <-> Buckling),
///    - Self-promoted `ValidationLevel::PhysicallyValidated` without lab-signed cert,
///    - Exploratory-only solvers (`Elastoplastic`, `Nlgeom`, `MultibodyContact`) blocked with
///      `MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND`.
#[test]
fn multiphysics_v3_negative_gates_fail_closed_across_solve_attach_and_release() {
    let ctx = JobContext::new();
    let (doc_a, build_a) = build_sym_chuck_doc(MaterialKind::AlloySteel42CrMo4);
    let (doc_b, build_b) = build_box_part(
        "ForeignBox",
        30.0,
        30.0,
        120.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let (doc_alu, build_alu) = build_sym_chuck_doc(MaterialKind::Aluminum6061);

    let sc = EngineeringScenario::default();
    let base_graph = EngineeringEvidenceGraph::build(&doc_a, &build_a, &sc);
    let pol_concept = ValidationPolicy::concept_design();
    assert!(
        base_graph.evaluate_release(&pol_concept).release_allowed,
        "Baseline symmetric chuck graph should pass concept_design"
    );

    let snap_a = FemSolveSnapshot::capture(&doc_a, &build_a).expect("capture snap_a");
    let binding_a = snap_a.binding().clone();

    let base_cfg = FemConfig {
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet4Gmsh,
        grid_resolution: 5,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -5_000.0, 0.0],
        ..Default::default()
    };
    let th_cfg = ThermalFemConfig::from_fem_config(
        base_cfg.clone(),
        100.0,
        20.0,
        MaterialKind::AlloySteel42CrMo4.thermal_conductivity_w_mk(),
    );
    let tm_cfg = ThermoMechanicalFemConfig::from_fem_config(
        FemConfig {
            force_n: [0.0, 0.0, 0.0],
            ..base_cfg.clone()
        },
        100.0,
        20.0,
        20.0,
        MaterialKind::AlloySteel42CrMo4.thermal_conductivity_w_mk(),
        MaterialKind::AlloySteel42CrMo4.thermal_expansion_per_k(),
    );
    let modal_cfg = ModalFemConfig::from_fem_config(
        FemConfig {
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..base_cfg.clone()
        },
        2,
    );
    let bk_cfg = BucklingFemConfig::from_fem_config(base_cfg.clone(), 2);

    // Produce valid snapshot-bound Schema v3 results on doc_a
    let th_res =
        run_thermal_analysis_on_snapshot(&snap_a, &th_cfg, &ctx).expect("thermal on snapshot");
    let tm_res = run_thermomechanical_analysis_on_snapshot(&snap_a, &tm_cfg, &ctx)
        .expect("thermomechanical on snapshot");
    let modal_res =
        run_modal_analysis_on_snapshot(&snap_a, &modal_cfg, &ctx).expect("modal on snapshot");
    let bk_res =
        run_buckling_analysis_on_snapshot(&snap_a, &bk_cfg, &ctx).expect("buckling on snapshot");

    assert!(th_res.verify_integrity());
    assert!(tm_res.verify_integrity());
    assert!(modal_res.verify_integrity());
    assert!(bk_res.verify_integrity());
    assert_eq!(
        th_res.integrity.as_ref().unwrap().schema_version,
        MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION
    );

    // --- NEGATIVE 1: Baseline unbound solves (`model_hash == None`) cannot attach ---
    let solid_a = build_a.solid.as_ref().unwrap();
    let unbound_th = run_thermal_analysis(
        solid_a,
        &build_a.mesh,
        &build_a.mass_props,
        &base_cfg,
        100.0,
        20.0,
        MaterialKind::AlloySteel42CrMo4.thermal_conductivity_w_mk(),
    )
    .expect("unbound thermal");
    assert!(unbound_th.verify_integrity());
    assert!(unbound_th.integrity.as_ref().unwrap().model_hash.is_none());
    let mut g_unbound = base_graph.clone();
    assert!(
        g_unbound
            .attach_thermal_fem_evidence(&doc_a, &build_a, &unbound_th, &th_cfg, Some(150.0), None)
            .is_err(),
        "Unbound thermal result MUST be rejected by EvidenceGraph::attach_thermal_fem_evidence"
    );

    let unbound_tm = run_thermomechanical_analysis(
        solid_a,
        &build_a.mesh,
        &build_a.mass_props,
        &tm_cfg.base,
        100.0,
        20.0,
        20.0,
        tm_cfg.conductivity_w_mk,
        tm_cfg.alpha_per_k,
    )
    .expect("unbound tm");
    assert!(g_unbound
        .attach_thermomechanical_fem_evidence(&doc_a, &build_a, &unbound_tm, &tm_cfg, 1.0)
        .is_err());

    let unbound_modal = run_modal_analysis(
        solid_a,
        &build_a.mesh,
        &build_a.mass_props,
        &modal_cfg.base,
        2,
    );
    assert!(g_unbound
        .attach_modal_fem_evidence(&doc_a, &build_a, &unbound_modal, &modal_cfg, None)
        .is_err());

    let unbound_bk =
        run_buckling_analysis(solid_a, &build_a.mesh, &build_a.mass_props, &bk_cfg.base, 2)
            .expect("unbound buckling");
    assert!(g_unbound
        .attach_buckling_fem_evidence(&doc_a, &build_a, &unbound_bk, &bk_cfg, 1.0)
        .is_err());

    // --- NEGATIVE 2: Missing certificate & legacy schema v2 certificate fail closed ---
    let mut th_missing_cert = th_res.clone();
    th_missing_cert.integrity = None;
    assert!(!th_missing_cert.verify_integrity());
    assert!(g_unbound
        .attach_thermal_fem_evidence(&doc_a, &build_a, &th_missing_cert, &th_cfg, None, None)
        .is_err());

    let mut th_legacy_v2 = th_res.clone();
    th_legacy_v2.integrity.as_mut().unwrap().schema_version = 2;
    assert!(!th_legacy_v2.verify_integrity());
    assert!(g_unbound
        .attach_thermal_fem_evidence(&doc_a, &build_a, &th_legacy_v2, &th_cfg, None, None)
        .is_err());

    // --- NEGATIVE 3: Foreign model & stale model revision fail closed before Solve, Attach & Release ---
    let mut g_foreign = EngineeringEvidenceGraph::build(&doc_b, &build_b, &sc);
    assert!(g_foreign
        .attach_thermal_fem_evidence(&doc_b, &build_b, &th_res, &th_cfg, None, None)
        .is_err());
    assert!(g_foreign
        .attach_thermomechanical_fem_evidence(&doc_b, &build_b, &tm_res, &tm_cfg, 1.0)
        .is_err());
    assert!(g_foreign
        .attach_modal_fem_evidence(&doc_b, &build_b, &modal_res, &modal_cfg, None)
        .is_err());
    assert!(g_foreign
        .attach_buckling_fem_evidence(&doc_b, &build_b, &bk_res, &bk_cfg, 1.0)
        .is_err());

    // Stale geometry_stale=true fails BEFORE solve
    let mut stale_build = doc_a.rebuild(0.25);
    stale_build.geometry_stale = true;
    assert!(
        FemSolveSnapshot::capture(&doc_a, &stale_build).is_err(),
        "Stale geometry MUST fail closed before snapshot capture & solve"
    );

    // Attach all 4 cleanly to g_all, then mutate doc_a geometry -> refresh marks ALL 4 Stale and blocks Release!
    let mut g_all = base_graph.clone();
    g_all
        .attach_thermal_fem_evidence(&doc_a, &build_a, &th_res, &th_cfg, Some(200.0), None)
        .expect("attach thermal");
    g_all
        .attach_thermomechanical_fem_evidence(&doc_a, &build_a, &tm_res, &tm_cfg, 1.0)
        .expect("attach thermomechanical");
    g_all
        .attach_modal_fem_evidence(&doc_a, &build_a, &modal_res, &modal_cfg, Some(10.0))
        .expect("attach modal");
    g_all
        .attach_buckling_fem_evidence(&doc_a, &build_a, &bk_res, &bk_cfg, 1.0)
        .expect("attach buckling");
    assert!(
        g_all.evaluate_release(&pol_concept).release_allowed,
        "All 4 bound multi-physics nodes should pass concept_design when valid"
    );

    let mut doc_edited = doc_a.clone();
    if let FeatureKind::ExtrudeBoss {
        ref mut depth_mm, ..
    } = doc_edited.features[1].kind
    {
        *depth_mm = 60.0;
    }
    let build_edited = doc_edited.rebuild(0.25);
    let mut g_stale = g_all.clone();
    let _ = g_stale.refresh_incremental(&doc_edited, &build_edited, &sc);
    for nid in [
        NODE_THERMAL_FEM,
        NODE_THERMOMECHANICAL_FEM,
        NODE_MODAL_FEM,
        NODE_BUCKLING_FEM,
    ] {
        assert_eq!(
            g_stale.nodes.get(nid).unwrap().status,
            EvidenceStatus::Stale,
            "{nid} MUST become Stale after geometry revision edit"
        );
    }
    let dec_stale = g_stale.evaluate_release(&pol_concept);
    assert!(!dec_stale.release_allowed);
    assert!(dec_stale
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "MULTIPHYSICS_MODEL_BINDING_MISMATCH"));

    // --- NEGATIVE 4: Changed material (`E`, `nu`, `density`, `alpha`, `k`) fails BEFORE Solve, Attach & Release ---
    let wrong_mat_th = ThermalFemConfig::from_fem_config(
        FemConfig {
            material: MaterialKind::Aluminum6061,
            ..base_cfg.clone()
        },
        100.0,
        20.0,
        MaterialKind::Aluminum6061.thermal_conductivity_w_mk(),
    );
    assert!(
        run_thermal_analysis_on_snapshot(&snap_a, &wrong_mat_th, &ctx).is_err(),
        "Material mismatch MUST fail closed before thermal solve"
    );
    let wrong_mat_tm = ThermoMechanicalFemConfig::from_fem_config(
        FemConfig {
            material: MaterialKind::Aluminum6061,
            ..tm_cfg.base.clone()
        },
        100.0,
        20.0,
        20.0,
        MaterialKind::Aluminum6061.thermal_conductivity_w_mk(),
        MaterialKind::Aluminum6061.thermal_expansion_per_k(),
    );
    assert!(run_thermomechanical_analysis_on_snapshot(&snap_a, &wrong_mat_tm, &ctx).is_err());
    let wrong_mat_modal = ModalFemConfig::from_fem_config(
        FemConfig {
            material: MaterialKind::Aluminum6061,
            ..modal_cfg.base.clone()
        },
        2,
    );
    assert!(run_modal_analysis_on_snapshot(&snap_a, &wrong_mat_modal, &ctx).is_err());
    let wrong_mat_bk = BucklingFemConfig::from_fem_config(
        FemConfig {
            material: MaterialKind::Aluminum6061,
            ..bk_cfg.base.clone()
        },
        2,
    );
    assert!(run_buckling_analysis_on_snapshot(&snap_a, &wrong_mat_bk, &ctx).is_err());

    // Attach 42CrMo4 results onto Aluminum6061 graph -> MUST fail closed
    let mut g_alu = EngineeringEvidenceGraph::build(&doc_alu, &build_alu, &sc);
    assert!(g_alu
        .attach_thermal_fem_evidence(&doc_alu, &build_alu, &th_res, &wrong_mat_th, None, None)
        .is_err());
    assert!(g_alu
        .attach_thermomechanical_fem_evidence(&doc_alu, &build_alu, &tm_res, &wrong_mat_tm, 1.0)
        .is_err());
    assert!(g_alu
        .attach_modal_fem_evidence(&doc_alu, &build_alu, &modal_res, &wrong_mat_modal, None)
        .is_err());
    assert!(g_alu
        .attach_buckling_fem_evidence(&doc_alu, &build_alu, &bk_res, &wrong_mat_bk, 1.0)
        .is_err());

    // Refresh existing valid graph after material change -> MULTIPHYSICS_MATERIAL_BINDING_MISMATCH
    let mut g_mat_drift = g_all.clone();
    let _ = g_mat_drift.refresh_incremental(&doc_alu, &build_alu, &sc);
    let dec_mat = g_mat_drift.evaluate_release(&pol_concept);
    assert!(!dec_mat.release_allowed);
    assert!(dec_mat
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "MULTIPHYSICS_MATERIAL_BINDING_MISMATCH"));

    // --- NEGATIVE 5: Changed thermal/load/BC/mode configs (`t_hot_c`, `k_w_mk`, `load_n`, `num_modes`, `alpha`) ---
    let mut th_cfg_hot = th_cfg.clone();
    th_cfg_hot.hot_temp_c = 135.0;
    assert!(th_res
        .verify_model_binding(
            &binding_a,
            &th_cfg_hot,
            &build_a.mesh,
            &build_a.mass_props,
            Some(&build_a.tnp_registry)
        )
        .is_err());
    let mut th_cfg_k = th_cfg.clone();
    th_cfg_k.conductivity_w_mk = 167.0;
    assert!(th_res
        .verify_model_binding(
            &binding_a,
            &th_cfg_k,
            &build_a.mesh,
            &build_a.mass_props,
            Some(&build_a.tnp_registry)
        )
        .is_err());

    let mut tm_cfg_alpha = tm_cfg.clone();
    tm_cfg_alpha.alpha_per_k = 23.1e-6;
    assert!(tm_res
        .verify_model_binding(
            &binding_a,
            &tm_cfg_alpha,
            &build_a.mesh,
            &build_a.mass_props,
            Some(&build_a.tnp_registry)
        )
        .is_err());

    let mut modal_cfg_modes = modal_cfg.clone();
    modal_cfg_modes.num_modes = 4;
    assert!(modal_res
        .verify_model_binding(
            &binding_a,
            &modal_cfg_modes,
            &build_a.mesh,
            &build_a.mass_props,
            Some(&build_a.tnp_registry)
        )
        .is_err());

    let mut bk_cfg_load = bk_cfg.clone();
    bk_cfg_load.base.force_n = [0.0, -10_000.0, 0.0];
    assert!(bk_res
        .verify_model_binding(
            &binding_a,
            &bk_cfg_load,
            &build_a.mesh,
            &build_a.mass_props,
            Some(&build_a.tnp_registry)
        )
        .is_err());

    // Updating expected config on graph immediately invalidates attached result at Release!
    let mut g_cfg_drift = g_all.clone();
    g_cfg_drift
        .set_expected_thermal_fem_config(&doc_a, &build_a, &th_cfg_hot)
        .expect("update expected thermal cfg");
    let dec_cfg = g_cfg_drift.evaluate_release(&pol_concept);
    assert!(!dec_cfg.release_allowed);
    assert!(dec_cfg
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "MULTIPHYSICS_CONFIG_BINDING_MISMATCH"));

    // --- NEGATIVE 6: Forged / tampered result values post-solve ---
    let mut th_tampered = th_res.clone();
    th_tampered.max_temp_c -= 5.0;
    assert!(!th_tampered.verify_integrity());
    assert!(base_graph
        .clone()
        .attach_thermal_fem_evidence(&doc_a, &build_a, &th_tampered, &th_cfg, None, None)
        .is_err());

    let mut tm_tampered = tm_res.clone();
    tm_tampered.max_von_mises_mpa *= 0.5;
    assert!(!tm_tampered.verify_integrity());
    assert!(base_graph
        .clone()
        .attach_thermomechanical_fem_evidence(&doc_a, &build_a, &tm_tampered, &tm_cfg, 1.0)
        .is_err());

    let mut modal_tampered = modal_res.clone();
    modal_tampered.modes[0].frequency_hz += 100.0;
    assert!(!modal_tampered.verify_integrity());
    assert!(base_graph
        .clone()
        .attach_modal_fem_evidence(&doc_a, &build_a, &modal_tampered, &modal_cfg, None)
        .is_err());

    let mut bk_tampered = bk_res.clone();
    bk_tampered.critical_load_factor *= 2.0;
    assert!(!bk_tampered.verify_integrity());
    assert!(base_graph
        .clone()
        .attach_buckling_fem_evidence(&doc_a, &build_a, &bk_tampered, &bk_cfg, 1.0)
        .is_err());

    // Tampering directly inside stored graph artifact + re-sealing graph SHA-256 STILL fails release!
    let mut g_post_tamper = g_all.clone();
    g_post_tamper
        .artifacts
        .buckling_fem
        .as_mut()
        .unwrap()
        .result
        .critical_load_factor *= 10.0;
    g_post_tamper.recompute_certificate();
    let dec_post_tamper = g_post_tamper.evaluate_release(&pol_concept);
    assert!(!dec_post_tamper.release_allowed);
    assert!(dec_post_tamper
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "MULTIPHYSICS_INTEGRITY_INVALID"));

    // --- NEGATIVE 7: Cross-kind certificate swap (Thermal cert placed on Modal or Buckling) ---
    let mut modal_cross_swap = modal_res.clone();
    modal_cross_swap.integrity = th_res.integrity.clone();
    assert!(!modal_cross_swap.verify_integrity());
    assert!(base_graph
        .clone()
        .attach_modal_fem_evidence(&doc_a, &build_a, &modal_cross_swap, &modal_cfg, None)
        .is_err());

    let mut bk_cross_swap = bk_res.clone();
    bk_cross_swap.integrity = th_res.integrity.clone();
    assert!(!bk_cross_swap.verify_integrity());
    assert!(base_graph
        .clone()
        .attach_buckling_fem_evidence(&doc_a, &build_a, &bk_cross_swap, &bk_cfg, 1.0)
        .is_err());

    // Even if injected into graph artifact store -> MULTIPHYSICS_SOLVER_KIND_MISMATCH
    let mut g_swap = g_all.clone();
    g_swap
        .artifacts
        .buckling_fem
        .as_mut()
        .unwrap()
        .result
        .integrity = th_res.integrity.clone();
    g_swap.recompute_certificate();
    let dec_swap = g_swap.evaluate_release(&pol_concept);
    assert!(!dec_swap.release_allowed);
    assert!(dec_swap
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "MULTIPHYSICS_SOLVER_KIND_MISMATCH"));

    // --- NEGATIVE 8: Self-promoted `PhysicallyValidated` without calibrated lab-signed cert ---
    // 8a. Forging `cert.validation_level = PhysicallyValidated`
    let mut th_self_cert = th_res.clone();
    th_self_cert.integrity.as_mut().unwrap().validation_level =
        ValidationLevel::PhysicallyValidated;
    assert!(!th_self_cert.verify_integrity());
    assert!(base_graph
        .clone()
        .attach_thermal_fem_evidence(&doc_a, &build_a, &th_self_cert, &th_cfg, None, None)
        .is_err());

    // 8b. Forging `node.validation = PhysicallyValidated` directly on graph node + re-sealing graph
    let mut g_self_node = g_all.clone();
    g_self_node
        .nodes
        .get_mut(NODE_THERMAL_FEM)
        .unwrap()
        .validation = ValidationLevel::PhysicallyValidated;
    g_self_node.recompute_certificate();
    let dec_self_node = g_self_node.evaluate_release(&pol_concept);
    assert!(!dec_self_node.release_allowed);
    assert!(dec_self_node
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "PHYSICAL_VALIDATION_UNSUBSTANTIATED"));

    // 8c. Policy requiring PhysicallyValidated + lab signature blocks software-only Modal/Thermal
    //     and ONLY passes once genuine DAkkS lab-signed calibration certificate is recorded!
    let mut lab_reg = TrustedCalibrationLabRegistry::default();
    let lab = TrustedCalibrationLab {
        lab_key_id: "DAkkS-MP-KEY-1".into(),
        lab_name: "Physikalisch-Technische Pruefstelle".into(),
        accreditation_body: "DAkkS".into(),
        accreditation_number: "D-K-15099-01".into(),
        valid_until_iso: "2028-12-31".into(),
        active: true,
        hmac_secret_key: b"DAKKS-MP-LAB-SECRET-KEY-2026-XYZ".to_vec(),
    };
    lab_reg.register_lab(lab.clone()).expect("register lab");
    let mut pol_phys = ValidationPolicy::concept_design();
    pol_phys.require_calibrated_physical_certificates = true;
    pol_phys.require_lab_signed_certificates = true;
    pol_phys.per_node_min_level.insert(
        NODE_THERMAL_FEM.into(),
        ValidationLevel::PhysicallyValidated,
    );
    assert!(
        !g_all
            .evaluate_release_with_registries(&pol_phys, None, Some(&lab_reg))
            .release_allowed,
        "Software-only thermal FEM MUST NOT satisfy PhysicallyValidated policy"
    );

    let mut cal_cert = PhysicalCalibrationCertificate {
        instrument_id: "THERMO-FLUKE-9144".into(),
        calibration_certificate_id: "DAKKS-TH-2026-0042".into(),
        calibration_valid_until_iso: "2028-01-15".into(),
        test_date_iso: "2026-02-01".into(),
        standard_ref: "DIN EN 60751 / ISO 17025".into(),
        ambient_temp_c: Some(21.0),
        samples: vec![
            PhysicalMeasuredSample {
                label: "Pt100-1".into(),
                measured_value: 372.95,
                unit: "K".into(),
                nominal_or_limit: Some(373.15),
            },
            PhysicalMeasuredSample {
                label: "Pt100-2".into(),
                measured_value: 373.25,
                unit: "K".into(),
                nominal_or_limit: Some(373.15),
            },
            PhysicalMeasuredSample {
                label: "Pt100-3".into(),
                measured_value: 373.05,
                unit: "K".into(),
                nominal_or_limit: Some(373.15),
            },
        ],
        sample_mean: None,
        sample_std_dev: None,
        instrument_uncertainty_k2: 0.4,
        uncertainty_unit: "K".into(),
        accreditation_body: Some("DAkkS".into()),
        accreditation_number: Some("D-K-15099-01".into()),
        raw_certificate_sha256: None,
        lab_signature_key_id: None,
        lab_signature_hmac_sha256: None,
    }
    .with_computed_stats();
    cal_cert
        .sign_as_laboratory(&lab, ContentHash::from_bytes(b"DAKKS-TH-PDF-2026-0042").0)
        .expect("lab sign thermal calibration");

    let mut g_lab_ok = g_all.clone();
    g_lab_ok
        .record_calibrated_physical_validation(NODE_THERMAL_FEM, "PRUEF-TH-2026-01", cal_cert, true)
        .expect("record calibrated thermal physical test");
    assert!(
        g_lab_ok
            .evaluate_release_with_registries(&pol_phys, None, Some(&lab_reg))
            .release_allowed,
        "Lab-signed Pillar-3 calibrated physical test SHOULD satisfy PhysicallyValidated policy"
    );

    // --- NEGATIVE 9: Exploratory-only wrapper & `ExploratoryScreening` classification ---
    // Note: `Elastoplastic`, `Nlgeom`, and `MultibodyContact` now have full Schema v3 snapshot &
    // evidence-graph binding (`ReleaseBindable`); explicit exploratory wrappers (`run_*_exploratory_*`
    // / `MultiPhysicsSolverKind::ExploratoryScreening`) MUST still be fail-closed rejected!
    assert_eq!(
        MultiPhysicsSolverKind::Elastoplastic.release_classification(),
        MultiPhysicsReleaseClassification::ReleaseBindable
    );
    assert_eq!(
        MultiPhysicsSolverKind::Nlgeom.release_classification(),
        MultiPhysicsReleaseClassification::ReleaseBindable
    );
    assert_eq!(
        MultiPhysicsSolverKind::MultibodyContact.release_classification(),
        MultiPhysicsReleaseClassification::ReleaseBindable
    );
    assert_eq!(
        MultiPhysicsSolverKind::ExploratoryScreening.release_classification(),
        MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound
    );

    let ep_wrapped = run_elastoplastic_exploratory_on_snapshot(
        &snap_a,
        &base_cfg,
        MaterialKind::AlloySteel42CrMo4.youngs_modulus_mpa() * 0.05,
        2,
        &ctx,
    )
    .expect("exploratory elastoplastic");
    assert!(!ep_wrapped.release_grade);
    assert!(!ep_wrapped.certificate.release_binding_supported);
    assert_eq!(
        ep_wrapped.release_classification,
        MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound
    );
    assert_eq!(
        ep_wrapped.release_block_reason_code,
        MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE
    );
    assert!(!ep_wrapped.externally_physically_validated);

    let nl_wrapped = run_nlgeom_exploratory_on_snapshot(&snap_a, &base_cfg, 2, &ctx)
        .expect("exploratory nlgeom");
    assert!(!nl_wrapped.release_grade);
    assert!(!nl_wrapped.certificate.release_binding_supported);
    assert_eq!(
        nl_wrapped.release_classification,
        MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound
    );

    let dummy_contact = MultiBodyContactResult {
        total_candidate_pairs: 4,
        active_contact_pairs: 4,
        open_contact_pairs: 0,
        active_set_iterations: 1,
        converged: true,
        transmitted_normal_force_n: 1_000.0,
        transmitted_tangential_force_n: 0.0,
        sliding_contact_pairs: 0,
        mean_contact_pressure_mpa: 10.0,
        max_contact_pressure_mpa: 10.0,
        max_displacement_mm: 0.001,
        max_von_mises_mpa: 15.0,
        dof_count: 120,
        equilibrium_error_rel: 1e-8,
        solver_residual_rel: 1e-8,
        max_coulomb_violation_n: 0.0,
        max_tension_contact_force_n: 0.0,
        strain_energy_mj: 0.5,
        contact_history_model:
            hainbuch_core::fem_physics::CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED.to_string(),
        path_history_supported: false,
        contact_model_caveats: Vec::new(),
        integrity: None,
    };
    let contact_wrapped = wrap_exploratory_multiphysics_result(
        MultiPhysicsSolverKind::ExploratoryScreening,
        "Conformal Tet4 Contact (Exploratory)",
        dummy_contact,
        Some(&binding_a),
        "mode=Bonded",
    )
    .expect("wrap contact exploratory");
    assert!(!contact_wrapped.release_grade);
    assert!(!contact_wrapped.certificate.release_binding_supported);

    for cert in [
        &ep_wrapped.certificate,
        &nl_wrapped.certificate,
        &contact_wrapped.certificate,
    ] {
        let mut g_exp = base_graph.clone();
        let err = g_exp
            .attach_exploratory_multiphysics_evidence(cert)
            .expect_err("exploratory solver MUST be rejected on attach");
        assert!(
            err.contains(MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE),
            "Expected {MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE}, got: {err}"
        );

        // Even forging `release_binding_supported = true` MUST still be rejected!
        let mut forged_cert = cert.clone();
        forged_cert.release_binding_supported = true;
        forged_cert.release_classification = MultiPhysicsReleaseClassification::ReleaseBindable;
        let forged_err = g_exp
            .attach_exploratory_multiphysics_evidence(&forged_cert)
            .expect_err("forged exploratory cert MUST be rejected");
        assert!(forged_err.contains(MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE));
    }

    // Manual injection of exploratory artifact into EvidenceGraph MUST block release with explicit code
    let mut g_injected = base_graph.clone();
    g_injected.artifacts.exploratory_multiphysics_fem = Some(EngineeringEvidence {
        id: EvidenceId::new(NODE_EXPLORATORY_MULTIPHYSICS_FEM),
        result: ep_wrapped.certificate.clone(),
        input_hash: ContentHash::from_bytes(b"injected"),
        model_hash: g_injected.model_hash.clone(),
        solver: SolverIdentity::current("hainbuch-core::fem::run_elastoplastic_analysis", "J2"),
        dependencies: vec![],
        uncertainty: UncertaintyBudget::from_model(Some(1.0), "MPa", 2.0, vec![]),
        assumptions: vec![],
        validation: ValidationLevel::NumericalSimulation,
        status: EvidenceStatus::Valid,
        verdict: hainbuch_core::engineering::VerificationVerdict::Pass,
        summary_de: "Injected exploratory".into(),
    });
    g_injected.nodes.insert(
        NODE_EXPLORATORY_MULTIPHYSICS_FEM.into(),
        EvidenceNodeRecord {
            id: EvidenceId::new(NODE_EXPLORATORY_MULTIPHYSICS_FEM),
            input_hash: ContentHash::from_bytes(b"injected"),
            model_hash: g_injected.model_hash.clone(),
            solver: SolverIdentity::current("hainbuch-core::fem::run_elastoplastic_analysis", "J2"),
            dependencies: vec![],
            uncertainty: UncertaintyBudget::from_model(Some(1.0), "MPa", 2.0, vec![]),
            assumptions: vec![],
            validation: ValidationLevel::NumericalSimulation,
            status: EvidenceStatus::Valid,
            solver_verdict: hainbuch_core::engineering::VerificationVerdict::Pass,
            verdict: hainbuch_core::engineering::VerificationVerdict::Pass,
            key_metrics: BTreeMap::new(),
            physical_validation: None,
            physical_validation_history: vec![],
            summary_de: "Injected exploratory".into(),
        },
    );
    g_injected.recompute_certificate();
    let dec_inj = g_injected.evaluate_release(&pol_concept);
    assert!(!dec_inj.release_allowed);
    assert!(dec_inj
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE));
}

/// 2. Positive Path A — Thermal & Thermo-Mechanical:
///    - Exact 1D steady conduction `T(x)` + Fourier heat flux `q = k * dT / L`,
///    - Exact restrained uniaxial thermal stress `sigma_xx = -E * alpha * dT`,
///    - Live CalculiX (`ccx`, respecting `HAINBUCH_REQUIRE_CCX=1`) `*HEAT TRANSFER` &
///      thermal-stress (`*STATIC` + `*TEMPERATURE`) same-mesh cross-checks,
///    - Snapshot-bound Schema v3 certificate + `EngineeringEvidenceGraph` attach & release pass.
#[test]
fn positive_thermal_and_thermomechanical_analytical_live_ccx_and_evidence_gate() {
    let ctx = JobContext::new();
    let mat = MaterialKind::AlloySteel42CrMo4;
    let e_mpa = mat.youngs_modulus_mpa(); // 210,000 MPa
    let nu = mat.poissons_ratio(); // 0.29
    let k_w_mk = mat.thermal_conductivity_w_mk(); // 42.0 W/(m*K)
    let alpha = mat.thermal_expansion_per_k(); // 11.5e-6 1/K
    let sy_mpa = mat.yield_strength_mpa(); // 650 MPa

    // Part A1: Same-mesh 1D steady conduction & restrained uniaxial thermal stress (100x20x20 mm)
    let (nodes, tets) = make_structured_tet4_box(100.0, 20.0, 20.0, 6, 2, 2);
    let left_nodes: Vec<usize> = nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let right_nodes: Vec<usize> = nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();

    let t_hot = 120.0_f64;
    let t_cold = 20.0_f64;
    let expected_flux = k_w_mk * (t_hot - t_cold) / 0.1; // 42,000 W/m^2

    let hb_th = solve_steady_state_thermal(&ThermalAnalysisInput {
        nodes_mm: nodes.clone(),
        tets: tets.clone(),
        conductivity_w_mk: k_w_mk,
        internal_heat_w_m3: 0.0,
        dirichlet_bcs: vec![
            ThermalDirichletBc {
                node_indices: left_nodes.clone(),
                temperature_c: t_cold,
            },
            ThermalDirichletBc {
                node_indices: right_nodes.clone(),
                temperature_c: t_hot,
            },
        ],
        convection_bcs: vec![],
        heat_flux_bcs: vec![],
    })
    .expect("Hainbuch 1D thermal solve");

    let mut max_th_err_exact = 0.0_f64;
    for (i, p) in nodes.iter().enumerate() {
        let t_exact = t_cold + (t_hot - t_cold) * (p[0] / 100.0);
        max_th_err_exact = max_th_err_exact.max((hb_th.temperatures_c[i] - t_exact).abs());
    }
    assert!(
        max_th_err_exact < 1e-5,
        "1D conduction temperature error {max_th_err_exact:.3e} C"
    );
    assert!(
        (hb_th.max_heat_flux_w_m2 - expected_flux).abs() / expected_flux < 1e-4,
        "1D conduction flux mismatch: got {:.2}, exact {:.2}",
        hb_th.max_heat_flux_w_m2,
        expected_flux
    );

    // Part A2: Restrained uniaxial bar thermal stress: sigma_xx = -E * alpha * dT = -241.5 MPa
    let all_nodes: Vec<usize> = (0..nodes.len()).collect();
    let mut fixed_dofs = Vec::new();
    for (i, p) in nodes.iter().enumerate() {
        if p[0] < 1e-6 || (p[0] - 100.0).abs() < 1e-6 {
            fixed_dofs.push((i, 0));
        }
        if p[1] < 1e-6 {
            fixed_dofs.push((i, 1));
        }
        if p[2] < 1e-6 {
            fixed_dofs.push((i, 2));
        }
    }
    let dt = 100.0_f64;
    let exact_sxx = -e_mpa * alpha * dt; // -241.5 MPa
    let hb_tm = solve_coupled_thermomechanical(&ThermoMechanicalInput {
        thermal: ThermalAnalysisInput {
            nodes_mm: nodes.clone(),
            tets: tets.clone(),
            conductivity_w_mk: k_w_mk,
            internal_heat_w_m3: 0.0,
            dirichlet_bcs: vec![ThermalDirichletBc {
                node_indices: all_nodes,
                temperature_c: 120.0,
            }],
            convection_bcs: vec![],
            heat_flux_bcs: vec![],
        },
        ref_temp_c: 20.0,
        alpha_per_k: alpha,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        fixed_nodes: vec![],
        fixed_dofs: fixed_dofs.clone(),
        nodal_forces_n: vec![],
    })
    .expect("Hainbuch restrained thermo-mechanical solve");

    let hb_mean_sxx: f64 = hb_tm
        .element_stress_voigt_mpa
        .iter()
        .map(|s| s[0])
        .sum::<f64>()
        / (hb_tm.element_stress_voigt_mpa.len() as f64);
    assert!(
        (hb_mean_sxx - exact_sxx).abs() < 1e-3,
        "Hainbuch thermal stress mismatch: got {hb_mean_sxx:.4}, exact {exact_sxx:.4} MPa"
    );

    // Part A3: Live CalculiX *HEAT TRANSFER and *STATIC + *TEMPERATURE cross-check on exact same mesh
    if let Some(ccx_bin) =
        resolve_ccx_or_skip("positive_thermal_and_thermomechanical_analytical_live_ccx")
    {
        use std::fmt::Write as _;
        let work_dir =
            std::env::temp_dir().join(format!("hainbuch_mp_thermal_ccx_{}", std::process::id()));

        // (a) CalculiX *HEAT TRANSFER
        let mut inp_th = String::new();
        write_c3d4_mesh_block(&mut inp_th, &nodes, &tets);
        let _ = writeln!(inp_th, "*MATERIAL, NAME=STEEL");
        let _ = writeln!(inp_th, "*CONDUCTIVITY");
        let _ = writeln!(inp_th, "{:.6e}", k_w_mk * 1e-3); // W/(mm*K)
        let _ = writeln!(inp_th, "*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL");
        let _ = writeln!(inp_th, "*STEP");
        let _ = writeln!(inp_th, "*HEAT TRANSFER, STEADY STATE");
        let _ = writeln!(inp_th, "1.0, 1.0");
        let _ = writeln!(inp_th, "*BOUNDARY");
        for &nid in &left_nodes {
            let _ = writeln!(inp_th, "{}, 11, 11, {:.6}", nid + 1, t_cold);
        }
        for &nid in &right_nodes {
            let _ = writeln!(inp_th, "{}, 11, 11, {:.6}", nid + 1, t_hot);
        }
        let _ = writeln!(inp_th, "*NODE PRINT, NSET=NALL");
        let _ = writeln!(inp_th, "NT");
        let _ = writeln!(inp_th, "*END STEP");

        let dat_th = run_raw_ccx(&ccx_bin, &work_dir, "thermal_1d", &inp_th);
        let mut ccx_temps: BTreeMap<usize, f64> = BTreeMap::new();
        let mut in_nt = false;
        for line in dat_th.lines() {
            let trim = line.trim();
            if trim.contains("temperatures") {
                in_nt = true;
                continue;
            }
            if in_nt && !trim.is_empty() {
                let parts: Vec<&str> = trim.split_whitespace().collect();
                if parts.len() == 2 {
                    if let (Ok(nid), Ok(t)) = (parts[0].parse::<usize>(), parts[1].parse::<f64>()) {
                        ccx_temps.insert(nid - 1, t);
                    }
                }
            }
        }
        assert_eq!(
            ccx_temps.len(),
            nodes.len(),
            "CalculiX must output NT for all {} nodes",
            nodes.len()
        );
        let mut max_diff_th_ccx = 0.0_f64;
        for (i, &t_hb) in hb_th.temperatures_c.iter().enumerate() {
            let t_ccx = ccx_temps[&i];
            max_diff_th_ccx = max_diff_th_ccx.max((t_hb - t_ccx).abs());
        }
        assert!(
            max_diff_th_ccx < 1e-3,
            "Hainbuch vs CalculiX *HEAT TRANSFER nodal diff too large: {max_diff_th_ccx:.4e} C"
        );

        // (b) CalculiX *STATIC + *TEMPERATURE restrained uniaxial stress
        let mut inp_tm = String::new();
        write_c3d4_mesh_block(&mut inp_tm, &nodes, &tets);
        let _ = writeln!(inp_tm, "*MATERIAL, NAME=STEEL");
        let _ = writeln!(inp_tm, "*ELASTIC");
        let _ = writeln!(inp_tm, "{:.6e}, {:.6}", e_mpa, nu);
        let _ = writeln!(inp_tm, "*EXPANSION, ZERO=20.0");
        let _ = writeln!(inp_tm, "{:.8e}", alpha);
        let _ = writeln!(inp_tm, "*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL");
        let _ = writeln!(inp_tm, "*INITIAL CONDITIONS, TYPE=TEMPERATURE");
        let _ = writeln!(inp_tm, "NALL, 20.0");
        let _ = writeln!(inp_tm, "*STEP");
        let _ = writeln!(inp_tm, "*STATIC");
        let _ = writeln!(inp_tm, "*BOUNDARY");
        for &(nid, axis) in &fixed_dofs {
            let _ = writeln!(inp_tm, "{}, {}, {}", nid + 1, axis + 1, axis + 1);
        }
        let _ = writeln!(inp_tm, "*TEMPERATURE");
        let _ = writeln!(inp_tm, "NALL, 120.0");
        let _ = writeln!(inp_tm, "*EL PRINT, ELSET=EALL");
        let _ = writeln!(inp_tm, "S");
        let _ = writeln!(inp_tm, "*END STEP");

        let dat_tm = run_raw_ccx(&ccx_bin, &work_dir, "thermomech_bar", &inp_tm);
        let mut ccx_sxx_vals = Vec::new();
        let mut in_s = false;
        for line in dat_tm.lines() {
            let trim = line.trim();
            if trim.contains("stresses (elem, integ.pnt.") {
                in_s = true;
                continue;
            }
            if in_s && !trim.is_empty() {
                let parts: Vec<&str> = trim.split_whitespace().collect();
                if parts.len() >= 8 {
                    if let (Ok(_el), Ok(_ip), Ok(sxx)) = (
                        parts[0].parse::<usize>(),
                        parts[1].parse::<usize>(),
                        parts[2].parse::<f64>(),
                    ) {
                        ccx_sxx_vals.push(sxx);
                    }
                }
            }
        }
        assert!(
            !ccx_sxx_vals.is_empty(),
            "CalculiX must output element stresses S"
        );
        let ccx_mean_sxx = ccx_sxx_vals.iter().sum::<f64>() / (ccx_sxx_vals.len() as f64);
        let rel_diff_tm = (hb_mean_sxx - ccx_mean_sxx).abs() / exact_sxx.abs();
        assert!(
            rel_diff_tm < 1e-3,
            "Hainbuch ({hb_mean_sxx:.4} MPa) vs CalculiX ({ccx_mean_sxx:.4} MPa) restrained thermal stress diff {:.4}%",
            rel_diff_tm * 100.0
        );
        eprintln!(
            "[LIVE-CCX PATH A] Thermal max|T_hb - T_ccx| = {max_th_err_exact:.2e} C (exact) / {max_diff_th_ccx:.2e} C (vs CCX), flux = {:.1} W/m^2 (exact {:.1}) | ThermoMech sxx: exact = {exact_sxx:.3} MPa, HB = {hb_mean_sxx:.3} MPa, CCX = {ccx_mean_sxx:.3} MPa (rel_diff = {:.5}%)",
            hb_th.max_heat_flux_w_m2,
            expected_flux,
            rel_diff_tm * 100.0
        );
        let _ = std::fs::remove_dir_all(&work_dir);
    }

    // Part A4: End-to-end B-Rep snapshot-bound Thermal + ThermoMechanical + EvidenceGraph attach & release
    let (doc, build) = build_sym_chuck_doc(mat);
    let snap = FemSolveSnapshot::capture(&doc, &build).expect("capture chuck snapshot");
    let th_cfg = ThermalFemConfig::from_fem_config(
        FemConfig {
            material: mat,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            ..Default::default()
        },
        120.0,
        20.0,
        k_w_mk,
    );
    let tm_cfg = ThermoMechanicalFemConfig::from_fem_config(
        FemConfig {
            material: mat,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            grid_resolution: 6,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, 0.0, 0.0],
            ..Default::default()
        },
        120.0,
        20.0,
        20.0,
        k_w_mk,
        alpha,
    );
    let brep_th = run_thermal_analysis_on_snapshot(&snap, &th_cfg, &ctx).expect("brep thermal");
    let brep_tm =
        run_thermomechanical_analysis_on_snapshot(&snap, &tm_cfg, &ctx).expect("brep thermomech");
    assert!(brep_th.verify_integrity());
    assert!(brep_tm.verify_integrity());

    let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &EngineeringScenario::default());
    graph
        .attach_thermal_fem_evidence(&doc, &build, &brep_th, &th_cfg, Some(200.0), None)
        .expect("attach brep thermal");
    graph
        .attach_thermomechanical_fem_evidence(&doc, &build, &brep_tm, &tm_cfg, 1.0)
        .expect("attach brep thermomech");

    let mut pol = ValidationPolicy::concept_design();
    pol.require_verified_thermal_fem = true;
    pol.require_verified_thermomechanical_fem = true;
    let dec = graph.evaluate_release(&pol);
    assert!(
        dec.release_allowed,
        "Bound Thermal + ThermoMechanical evidence graph MUST pass policy: {:?}",
        dec.policy_report.violations
    );
}

/// 3. Positive Path B — Modal & Linear Buckling:
///    - Analytical Euler-Bernoulli 1st bending frequency `f_1` (`200x20x20 mm` steel cantilever)
///      AND live CalculiX (`*FREQUENCY`, `C3D10`) cross-check,
///    - Analytical Euler critical buckling load `P_cr = pi^2 E I / (4 L^2)` (`120x10x10 mm` steel
///      column) AND live CalculiX (`*BUCKLE`, exact same `C3D4` mesh!) cross-check,
///    - Snapshot-bound Schema v3 certificates + `EngineeringEvidenceGraph` attach & release + `verify.rs`.
#[test]
fn positive_modal_and_buckling_analytical_live_ccx_and_evidence_gate() {
    let ctx = JobContext::new();
    let mat = MaterialKind::AlloySteel42CrMo4;
    let e_mpa = mat.youngs_modulus_mpa(); // 210,000 MPa
    let nu = mat.poissons_ratio(); // 0.29
    let rho_kg_m3 = mat.density_g_cm3() * 1000.0; // 7850 kg/m^3

    // Part B1: 200x20x20 mm cantilever modal analysis (Analytical Euler-Bernoulli + Hainbuch Tet10 + Live CCX *FREQUENCY)
    let (beam_doc, beam_build) = build_box_part("Cantilever_200x20x20", 20.0, 20.0, 200.0, mat);
    let l_m = 0.200_f64;
    let b_m = 0.020_f64;
    let h_m = 0.020_f64;
    let f1_analytical_hz = (1.875104_f64.powi(2) / (2.0 * std::f64::consts::PI * l_m * l_m))
        * ((e_mpa * 1e6) * (b_m * h_m.powi(3) / 12.0) / (rho_kg_m3 * b_m * h_m)).sqrt();

    let beam_snap = FemSolveSnapshot::capture(&beam_doc, &beam_build).expect("beam snapshot");
    let modal_cfg = ModalFemConfig::from_fem_config(
        FemConfig {
            material: mat,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            ..Default::default()
        },
        3,
    );
    let modal_res =
        run_modal_analysis_on_snapshot(&beam_snap, &modal_cfg, &ctx).expect("snapshot modal solve");
    assert_eq!(modal_res.status, FemStatus::Valid);
    assert!(modal_res.verify_integrity());
    let f1_hb_hz = modal_res.modes[0].frequency_hz;
    let modal_err_analytical = (f1_hb_hz - f1_analytical_hz).abs() / f1_analytical_hz;
    assert!(
        modal_err_analytical < 0.05,
        "Modal f1 vs Euler-Bernoulli error {:.2}% >= 5%: HB={f1_hb_hz:.2} Hz, exact={f1_analytical_hz:.2} Hz",
        modal_err_analytical * 100.0
    );

    // Part B2: 120x10x10 mm slender column linear buckling (Analytical Euler + Same-Mesh Hainbuch vs Live CCX *BUCKLE)
    let l_col = 120.0_f64;
    let w_col = 10.0_f64;
    let i_col = w_col * w_col.powi(3) / 12.0; // 833.3333 mm^4
    let p_euler_n = std::f64::consts::PI.powi(2) * e_mpa * i_col / (4.0 * l_col * l_col); // ~29,984.0 N
    let p_applied_n = 1_000.0_f64;
    let lambda_euler = p_euler_n / p_applied_n;

    let (cnodes_coarse, ctets_coarse) = make_structured_tet4_box(120.0, 10.0, 10.0, 12, 2, 2);
    let c_fixed_coarse: Vec<usize> = cnodes_coarse
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let c_tip_coarse: Vec<usize> = cnodes_coarse
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 120.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let f_each_coarse = -p_applied_n / (c_tip_coarse.len() as f64);
    let hb_bk_coarse = solve_linear_buckling(&BucklingAnalysisInput {
        nodes_mm: cnodes_coarse,
        tets: ctets_coarse,
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        fixed_nodes: c_fixed_coarse,
        nodal_forces_n: c_tip_coarse
            .iter()
            .map(|&nid| (nid, [f_each_coarse, 0.0, 0.0]))
            .collect(),
        num_modes: 1,
    })
    .expect("Hainbuch coarse Tet4 buckling solve");

    let (cnodes, ctets) = make_structured_tet4_box(120.0, 10.0, 10.0, 24, 4, 4);
    let c_fixed: Vec<usize> = cnodes
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let c_tip: Vec<usize> = cnodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 120.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let f_each = -p_applied_n / (c_tip.len() as f64);
    let c_forces: Vec<(usize, [f64; 3])> =
        c_tip.iter().map(|&nid| (nid, [f_each, 0.0, 0.0])).collect();

    let hb_bk_same = solve_linear_buckling(&BucklingAnalysisInput {
        nodes_mm: cnodes.clone(),
        tets: ctets.clone(),
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        fixed_nodes: c_fixed.clone(),
        nodal_forces_n: c_forces.clone(),
        num_modes: 2,
    })
    .expect("Hainbuch refined Tet4 buckling solve");
    let p_cr_coarse_n = hb_bk_coarse.critical_load_factor * p_applied_n;
    let p_cr_hb_n = hb_bk_same.critical_load_factor * p_applied_n;
    // By Rayleigh-Ritz variational theorem, conforming Tet4 converges monotonically downward
    // toward analytical Euler P_cr as mesh refines (reducing linear Tet4 bending shear locking).
    assert!(
        p_cr_hb_n > 0.98 * p_euler_n && p_cr_hb_n < p_cr_coarse_n,
        "Refined Tet4 buckling {p_cr_hb_n:.1} N must converge monotonically downward from coarse {p_cr_coarse_n:.1} N toward Euler {p_euler_n:.1} N"
    );

    // Live CalculiX *FREQUENCY (C3D10) and *BUCKLE (same C3D4 mesh!) cross-checks
    if let Some(ccx_bin) = resolve_ccx_or_skip("positive_modal_and_buckling_analytical_live_ccx") {
        use std::fmt::Write as _;
        let work_dir =
            std::env::temp_dir().join(format!("hainbuch_mp_modal_bk_ccx_{}", std::process::id()));

        // (a) CalculiX *FREQUENCY on C3D10 beam built from same B-Rep via build_discrete_tet10_problem
        let disc_cfg = FemConfig {
            material: mat,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            grid_resolution: 8,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [1_000.0, 0.0, 0.0],
            ..Default::default()
        };
        let disc = build_discrete_tet10_problem(
            beam_build.solid.as_ref().unwrap(),
            &beam_build.mesh,
            &beam_build.mass_props,
            &disc_cfg,
            Some(&beam_build.tnp_registry),
            Some(9.0),
            &ctx,
        )
        .expect("build Tet10 problem for modal CCX");
        let mut inp_mod = String::new();
        let _ = writeln!(inp_mod, "*NODE, NSET=NALL");
        for (i, p) in disc.node_coords.iter().enumerate() {
            let _ = writeln!(
                inp_mod,
                "{}, {:.11e}, {:.11e}, {:.11e}",
                i + 1,
                p[0],
                p[1],
                p[2]
            );
        }
        let _ = writeln!(inp_mod, "*ELEMENT, TYPE=C3D10, ELSET=EALL");
        for (e, tet) in disc.tets.iter().enumerate() {
            let p0 = disc.node_coords[tet[0]];
            let p1 = disc.node_coords[tet[1]];
            let p2 = disc.node_coords[tet[2]];
            let p3 = disc.node_coords[tet[3]];
            let e1 = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
            let e2 = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
            let e3 = [p3[0] - p0[0], p3[1] - p0[1], p3[2] - p0[2]];
            let det = e1[0] * (e2[1] * e3[2] - e2[2] * e3[1])
                - e1[1] * (e2[0] * e3[2] - e2[2] * e3[0])
                + e1[2] * (e2[0] * e3[1] - e2[1] * e3[0]);
            let ccx = if det >= 0.0 {
                [
                    tet[0] + 1,
                    tet[1] + 1,
                    tet[2] + 1,
                    tet[3] + 1,
                    tet[4] + 1,
                    tet[5] + 1,
                    tet[6] + 1,
                    tet[7] + 1,
                    tet[9] + 1,
                    tet[8] + 1,
                ]
            } else {
                [
                    tet[0] + 1,
                    tet[2] + 1,
                    tet[1] + 1,
                    tet[3] + 1,
                    tet[6] + 1,
                    tet[5] + 1,
                    tet[4] + 1,
                    tet[7] + 1,
                    tet[8] + 1,
                    tet[9] + 1,
                ]
            };
            let _ = writeln!(
                inp_mod,
                "{}, {}, {}, {}, {}, {}, {}, {}, {},\n {}, {}",
                e + 1,
                ccx[0],
                ccx[1],
                ccx[2],
                ccx[3],
                ccx[4],
                ccx[5],
                ccx[6],
                ccx[7],
                ccx[8],
                ccx[9]
            );
        }
        let _ = writeln!(inp_mod, "*MATERIAL, NAME=STEEL");
        let _ = writeln!(inp_mod, "*ELASTIC");
        let _ = writeln!(inp_mod, "{:.6e}, {:.6}", e_mpa, nu);
        let _ = writeln!(inp_mod, "*DENSITY");
        let _ = writeln!(inp_mod, "{:.8e}", rho_kg_m3 * 1e-12); // tonne / mm^3
        let _ = writeln!(inp_mod, "*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL");
        let _ = writeln!(inp_mod, "*BOUNDARY");
        for nid in 0..disc.node_coords.len() {
            if disc.fixed_dof[3 * nid] {
                let _ = writeln!(inp_mod, "{}, 1, 3", nid + 1);
            }
        }
        let _ = writeln!(inp_mod, "*STEP");
        let _ = writeln!(inp_mod, "*FREQUENCY");
        let _ = writeln!(inp_mod, "4");
        let _ = writeln!(inp_mod, "*END STEP");

        let dat_mod = run_raw_ccx(&ccx_bin, &work_dir, "modal_beam", &inp_mod);
        let mut ccx_freqs_hz = Vec::new();
        let mut in_eig = false;
        for line in dat_mod.lines() {
            let trim = line.trim();
            if trim.contains("E I G E N V A L U E   O U T P U T") {
                in_eig = true;
                continue;
            }
            if in_eig && !trim.is_empty() {
                let parts: Vec<&str> = trim.split_whitespace().collect();
                if parts.len() >= 5 {
                    if let (Ok(_mode), Ok(_eig), Ok(_re_rad), Ok(re_hz)) = (
                        parts[0].parse::<usize>(),
                        parts[1].parse::<f64>(),
                        parts[2].parse::<f64>(),
                        parts[3].parse::<f64>(),
                    ) {
                        ccx_freqs_hz.push(re_hz);
                    }
                }
            }
        }
        assert!(
            !ccx_freqs_hz.is_empty(),
            "CalculiX *FREQUENCY must output eigenfrequencies:\n{dat_mod}"
        );
        let f1_ccx_hz = ccx_freqs_hz[0];
        let diff_mod_ccx = (f1_hb_hz - f1_ccx_hz).abs() / f1_ccx_hz;
        assert!(
            diff_mod_ccx < 0.05,
            "Hainbuch ({f1_hb_hz:.2} Hz) vs CalculiX *FREQUENCY ({f1_ccx_hz:.2} Hz) diff {:.2}% >= 5%",
            diff_mod_ccx * 100.0
        );

        // (b) CalculiX *BUCKLE on exact same C3D4 column mesh
        let mut inp_bk = String::new();
        write_c3d4_mesh_block(&mut inp_bk, &cnodes, &ctets);
        let _ = writeln!(inp_bk, "*MATERIAL, NAME=STEEL");
        let _ = writeln!(inp_bk, "*ELASTIC");
        let _ = writeln!(inp_bk, "{:.6e}, {:.6}", e_mpa, nu);
        let _ = writeln!(inp_bk, "*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL");
        let _ = writeln!(inp_bk, "*BOUNDARY");
        for &nid in &c_fixed {
            let _ = writeln!(inp_bk, "{}, 1, 3", nid + 1);
        }
        let _ = writeln!(inp_bk, "*STEP");
        let _ = writeln!(inp_bk, "*BUCKLE");
        let _ = writeln!(inp_bk, "2");
        let _ = writeln!(inp_bk, "*CLOAD");
        for &(nid, f) in &c_forces {
            let _ = writeln!(inp_bk, "{}, 1, {:.11e}", nid + 1, f[0]);
        }
        let _ = writeln!(inp_bk, "*END STEP");

        let dat_bk = run_raw_ccx(&ccx_bin, &work_dir, "buckle_col", &inp_bk);
        let mut ccx_bk_factors = Vec::new();
        let mut in_bk = false;
        for line in dat_bk.lines() {
            let trim = line.trim();
            if trim.contains("B U C K L I N G   F A C T O R   O U T P U T") {
                in_bk = true;
                continue;
            }
            if in_bk && !trim.is_empty() {
                let parts: Vec<&str> = trim.split_whitespace().collect();
                if parts.len() == 2 {
                    if let (Ok(_mode), Ok(fac)) =
                        (parts[0].parse::<usize>(), parts[1].parse::<f64>())
                    {
                        ccx_bk_factors.push(fac);
                    }
                }
            }
        }
        assert!(
            !ccx_bk_factors.is_empty(),
            "CalculiX *BUCKLE must output buckling load factors:\n{dat_bk}"
        );
        let lambda_ccx = ccx_bk_factors[0];
        let diff_bk_ccx = (hb_bk_same.critical_load_factor - lambda_ccx).abs() / lambda_ccx.abs();
        assert!(
            diff_bk_ccx < 0.02,
            "Same-mesh Tet4/C3D4 Buckling mismatch: HB={:.4} vs CCX={:.4} (diff {:.3}%)",
            hb_bk_same.critical_load_factor,
            lambda_ccx,
            diff_bk_ccx * 100.0
        );
        eprintln!(
            "[LIVE-CCX PATH B] Modal f1: analytical={f1_analytical_hz:.2} Hz, HB={f1_hb_hz:.2} Hz, CCX={f1_ccx_hz:.2} Hz (vs CCX {:.2}%) | Buckling lambda_cr (P=1kN, Euler={lambda_euler:.3}): HB={:.4}, CCX={lambda_ccx:.4} (same-mesh diff {:.4}%)",
            diff_mod_ccx * 100.0,
            hb_bk_same.critical_load_factor,
            diff_bk_ccx * 100.0
        );
        let _ = std::fs::remove_dir_all(&work_dir);
    }

    // Part B3: End-to-end B-Rep snapshot-bound Modal + Buckling Evidence Graph attach & release
    let (chuck_doc, chuck_build) = build_sym_chuck_doc(mat);
    let chuck_snap = FemSolveSnapshot::capture(&chuck_doc, &chuck_build).expect("chuck snapshot");
    let modal_chuck_cfg = ModalFemConfig::from_fem_config(
        FemConfig {
            material: mat,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            grid_resolution: 5,
            fixed_side: BoundarySide::BottomY,
            ..Default::default()
        },
        2,
    );
    let bk_chuck_cfg = BucklingFemConfig::from_fem_config(
        FemConfig {
            material: mat,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            grid_resolution: 5,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -5_000.0, 0.0],
            ..Default::default()
        },
        2,
    );
    let modal_chuck =
        run_modal_analysis_on_snapshot(&chuck_snap, &modal_chuck_cfg, &ctx).expect("chuck modal");
    let bk_chuck = run_buckling_analysis_on_snapshot(&chuck_snap, &bk_chuck_cfg, &ctx)
        .expect("chuck buckling");

    let mut graph =
        EngineeringEvidenceGraph::build(&chuck_doc, &chuck_build, &EngineeringScenario::default());
    graph
        .attach_modal_fem_evidence(
            &chuck_doc,
            &chuck_build,
            &modal_chuck,
            &modal_chuck_cfg,
            Some(10.0),
        )
        .expect("attach modal");
    graph
        .attach_buckling_fem_evidence(&chuck_doc, &chuck_build, &bk_chuck, &bk_chuck_cfg, 1.5)
        .expect("attach buckling");

    let mut pol = ValidationPolicy::concept_design();
    pol.require_verified_modal_fem = true;
    pol.require_verified_buckling_fem = true;
    let dec = graph.evaluate_release(&pol);
    assert!(
        dec.release_allowed,
        "Bound Modal + Buckling evidence graph MUST pass policy: {:?}",
        dec.policy_report.violations
    );

    // Part B4: End-to-end verify_part_engineering (`verify.rs`) exercises document-bound Schema v3 Thermal & Buckling
    let spec = EngineeringSpec {
        fem_thermal: Some(FemThermalRequirement {
            cold_side: BoundarySide::BottomY,
            hot_side: BoundarySide::TopY,
            cold_temp_c: 20.0,
            hot_temp_c: 100.0,
            conductivity_w_mk: mat.thermal_conductivity_w_mk(),
            grid_resolution: 5,
            max_allowed_heat_flux_w_m2: None,
        }),
        fem_buckling: Some(FemBucklingRequirement {
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, -5_000.0, 0.0],
            min_critical_load_factor: 1.5,
            grid_resolution: 5,
            num_modes: 2,
        }),
        ..EngineeringSpec::default()
    };
    let vrep = verify_part_engineering(&chuck_doc, &spec, 0.25);
    let th_chk = vrep
        .checks
        .iter()
        .find(|c| c.category == "FEM Thermal")
        .expect("FEM Thermal check");
    assert_eq!(th_chk.status, CheckStatus::Pass, "{th_chk:?}");
    assert!(
        th_chk.detail.contains("integrity_v3=true") && th_chk.detail.contains("model_bound=true"),
        "verify.rs Thermal check must confirm Schema v3 model binding: {}",
        th_chk.detail
    );
    let bk_chk = vrep
        .checks
        .iter()
        .find(|c| c.category == "FEM Buckling")
        .expect("FEM Buckling check");
    assert_eq!(bk_chk.status, CheckStatus::Pass, "{bk_chk:?}");
    assert!(
        bk_chk.detail.contains("integrity_v3=true") && bk_chk.detail.contains("model_bound=true"),
        "verify.rs Buckling check must confirm Schema v3 model binding: {}",
        bk_chk.detail
    );
}
