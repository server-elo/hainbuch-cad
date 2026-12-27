//! Nonlinear & Multi-Body Contact FEM Integrity, Physics & Evidence Binding Lab (Schema v3).
//!
//! Priority 2 Verification Suite covering:
//! 1. Baseline (`ee82eff`) gap reproductions & fail-closed negative gates BEFORE Solve, Attach,
//!    and Release:
//!    - Unbound solves (`model_hash == None`), missing/legacy Schema v2 certs,
//!    - Foreign model / swapped Body B B-Rep / shifted Body B transform (`0.05 mm`) / changed
//!      Body B material inside `MultiBodyContactSnapshot`,
//!    - Changed hardening curve (`yield_stress_override_mpa`, `tangent_modulus_mpa`), load steps,
//!      load schedule, friction `mu`, `bolt_pretension_n`, `contact_tolerance_mm`, `penalty_scale`,
//!    - Post-solve tampering (`max_equiv_plastic_strain`, `max_von_mises_mpa`,
//!      `transmitted_normal_force_n`, `transmitted_tangential_force_n`, `max_cauchy_von_mises_mpa`),
//!    - Non-converged solver state, unconstrained runaway Coulomb slip (equilibrium failure),
//!      artificial tension, Coulomb cone violation, and `min(det F) < 0.25`,
//!    - Cold external mesh provenance (`ColdExternalHeuristic`) on single-body AND Body B ONLY
//!      rejected at release grade with `FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE`,
//!    - Self-promoted `PhysicallyValidated` without calibrated lab certificate rejected, passing
//!      only after accredited DAkkS laboratory sign-off,
//!    - Explicit `ExploratoryScreening` wrappers still rejected (`MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND`).
//! 2. J2 Elastoplasticity: Exact analytical uniaxial bilinear isotropic hardening + elastic
//!    unloading hysteresis (`[0.25, 0.5, 0.75, 1.0, 0.5, 0.0]`), same-mesh live `ccx_2.23`
//!    `*PLASTIC` cross-checks (uniaxial & 3D bending cantilever), and B-Rep `EvidenceGraph` E2E.
//! 3. 2-Body & N-Body Frictional Contact + Bolt Preload: Gap separation (zero artificial tension),
//!    stick vs Coulomb slip (`|Ft| <= mu * Fn`, proving Baseline `+40.8%` 2-body slip bug fixed),
//!    controlled slip equilibrium, contact unloading, realistic Hainbuch bolted annular clamping
//!    flange + mating adapter (`BrepSolid`, `AuthoritativeCoupled`, 2-body & 3-body), same-mesh
//!    live `ccx_2.23` (`*CONTACT PAIR`, `*SURFACE INTERACTION`, `*FRICTION`), and `EvidenceGraph` E2E.
//! 4. Large-Deformation `NLGEOM`: Honest side-by-side audit vs same-mesh live `ccx_2.23`
//!    (`*STATIC, NLGEOM`, `*ELASTIC`) across moderate/large/very-large cantilever rotation
//!    (`w/L = 48%`), strong clamped-clamped membrane (`3.1×t`), and 3D bending+torsion (`<= 0.001%`
//!    nodal match), plus B-Rep `EvidenceGraph` E2E.

use hainbuch_core::engineering::EngineeringScenario;
use hainbuch_core::evidence::{
    ContentHash, EngineeringEvidenceGraph, EvidenceStatus, PhysicalCalibrationCertificate,
    PhysicalMeasuredSample, TrustedCalibrationLab, TrustedCalibrationLabRegistry, ValidationLevel,
    ValidationPolicy, NODE_CONTACT_FEM, NODE_ELASTOPLASTIC_FEM, NODE_NLGEOM_FEM,
};
use hainbuch_core::fem::{
    identity_transform_4x4, run_elastoplastic_analysis_for_document,
    run_elastoplastic_analysis_on_snapshot, run_elastoplastic_analysis_with_context,
    run_elastoplastic_exploratory_on_snapshot, run_incremental_nbody_contact_on_snapshot,
    run_multibody_contact_analysis, run_multibody_contact_on_snapshot,
    run_nbody_contact_on_snapshot, run_nlgeom_analysis_for_document,
    run_nlgeom_analysis_on_snapshot, run_nlgeom_analysis_with_context,
    run_nlgeom_exploratory_on_snapshot, translation_transform_4x4, BoundarySide, ContactBodyInput,
    ElastoplasticFemConfig, FemConfig, FemMesherKind, FemSolveSnapshot, MultiBodyContactFemConfig,
    MultiBodyContactSnapshot, MultiPhysicsReleaseClassification, MultiPhysicsSolverKind,
    NlgeomFemConfig, SnapshotContactLoadStep, FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE,
    MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION, MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE,
};
use hainbuch_core::fem_physics::{
    solve_elastoplastic_fem, solve_elastoplastic_fem_with_schedule, solve_multibody_contact_fem,
    solve_multibody_contact_fem_incremental, solve_multibody_contact_fem_with_diagnostics,
    solve_nbody_contact_fem, solve_nbody_contact_fem_incremental,
    solve_nbody_contact_fem_with_diagnostics, solve_nlgeom_fem, ContactBodyMesh,
    ContactFrictionFormulation, ContactLoadStep, ContactMode, ElastoplasticInput,
    MultiBodyContactInput, NBodyContactInput, NlgeomInput,
    ASM_CONTACT_INCREMENTAL_SPD_SMALL_SLIDING, ASM_CONTACT_REGULARIZED_MONOTONIC,
    CONTACT_COULOMB_NEAR_SLIP_THRESHOLD, CONTACT_COULOMB_SLIDING_THRESHOLD,
    CONTACT_HISTORY_MODEL_INCREMENTAL_RETURN_MAPPING, CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::{BasePlane, FeatureKind, MaterialKind, PartDocument, PlaneRef};
use hainbuch_kernel::{BrepSolid, MeshProvenanceTrust, RenderMesh};
use hainbuch_sketch::Sketch2D;
use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;

fn resolve_ccx_optional() -> Option<PathBuf> {
    let required = std::env::var("HAINBUCH_REQUIRE_CCX").ok().as_deref() == Some("1");
    let bin = hainbuch_core::tolerance_scan::find_calculix_binary();
    if required {
        assert!(
            bin.is_some(),
            "HAINBUCH_REQUIRE_CCX=1 is set, but CalculiX `ccx` binary was not found on host!"
        );
    }
    bin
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

fn make_structured_tet4_box(
    origin: [f64; 3],
    size: [f64; 3],
    n: [usize; 3],
) -> (Vec<[f64; 3]>, Vec<[usize; 4]>) {
    let (nx, ny, nz) = (n[0], n[1], n[2]);
    let mut nodes = Vec::with_capacity((nx + 1) * (ny + 1) * (nz + 1));
    for k in 0..=nz {
        for j in 0..=ny {
            for i in 0..=nx {
                nodes.push([
                    origin[0] + size[0] * (i as f64) / (nx as f64),
                    origin[1] + size[1] * (j as f64) / (ny as f64),
                    origin[2] + size[2] * (k as f64) / (nz as f64),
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

fn write_c3d4_mesh(buf: &mut String, nodes: &[[f64; 3]], tets: &[[usize; 4]]) {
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

fn parse_ccx_displacements(dat: &str) -> BTreeMap<usize, [f64; 3]> {
    let mut disp = BTreeMap::new();
    let mut in_u = false;
    for line in dat.lines() {
        let trim = line.trim();
        if trim.starts_with("displacements (vx,vy,vz)") {
            disp.clear();
            in_u = true;
            continue;
        }
        if in_u {
            if trim.is_empty() {
                continue;
            }
            let parts: Vec<&str> = trim.split_whitespace().collect();
            if parts.len() == 4 {
                if let (Ok(nid), Ok(ux), Ok(uy), Ok(uz)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<f64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                ) {
                    disp.insert(nid - 1, [ux, uy, uz]);
                } else {
                    in_u = false;
                }
            } else {
                in_u = false;
            }
        }
    }
    disp
}

fn parse_ccx_stresses_vm(dat: &str) -> Vec<f64> {
    let mut vms = Vec::new();
    let mut in_s = false;
    for line in dat.lines() {
        let trim = line.trim();
        if trim.starts_with("stresses (elem, integ.pnt.") {
            vms.clear();
            in_s = true;
            continue;
        }
        if in_s {
            if trim.is_empty() {
                continue;
            }
            let parts: Vec<&str> = trim.split_whitespace().collect();
            if parts.len() >= 8 {
                if let (Ok(_e), Ok(_ip), Ok(sxx), Ok(syy), Ok(szz), Ok(sxy), Ok(sxz), Ok(syz)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<usize>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                    parts[4].parse::<f64>(),
                    parts[5].parse::<f64>(),
                    parts[6].parse::<f64>(),
                    parts[7].parse::<f64>(),
                ) {
                    let d01 = sxx - syy;
                    let d12 = syy - szz;
                    let d20 = szz - sxx;
                    let vm = (0.5
                        * (d01 * d01
                            + d12 * d12
                            + d20 * d20
                            + 6.0 * (sxy * sxy + sxz * sxz + syz * syz)))
                        .sqrt();
                    vms.push(vm);
                } else {
                    in_s = false;
                }
            } else {
                in_s = false;
            }
        }
    }
    vms
}

fn parse_ccx_peeq(dat: &str) -> Vec<f64> {
    let mut peeqs = Vec::new();
    let mut in_p = false;
    for line in dat.lines() {
        let trim = line.trim();
        if trim.starts_with("equivalent plastic strain") {
            peeqs.clear();
            in_p = true;
            continue;
        }
        if in_p {
            if trim.is_empty() {
                continue;
            }
            let parts: Vec<&str> = trim.split_whitespace().collect();
            if parts.len() >= 3 {
                if let (Ok(_e), Ok(_ip), Ok(val)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<usize>(),
                    parts[2].parse::<f64>(),
                ) {
                    peeqs.push(val);
                } else {
                    in_p = false;
                }
            } else {
                in_p = false;
            }
        }
    }
    peeqs
}

fn parse_ccx_reactions(dat: &str) -> [f64; 3] {
    let mut rf = [0.0; 3];
    let mut in_rf = false;
    for line in dat.lines() {
        let trim = line.trim();
        if trim.starts_with("forces (fx,fy,fz)") {
            rf = [0.0; 3];
            in_rf = true;
            continue;
        }
        if in_rf {
            if trim.is_empty() {
                continue;
            }
            let parts: Vec<&str> = trim.split_whitespace().collect();
            if parts.len() == 4 {
                if let (Ok(_nid), Ok(fx), Ok(fy), Ok(fz)) = (
                    parts[0].parse::<usize>(),
                    parts[1].parse::<f64>(),
                    parts[2].parse::<f64>(),
                    parts[3].parse::<f64>(),
                ) {
                    rf[0] += fx;
                    rf[1] += fy;
                    rf[2] += fz;
                } else {
                    in_rf = false;
                }
            } else {
                in_rf = false;
            }
        }
    }
    rf
}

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

/// Builds a realistic Hainbuch annular steel clamping flange (`OD=110 mm`, `ID=52 mm`, `H=25 mm`).
fn build_annular_clamping_flange(
    name: &str,
    outer_dia_mm: f64,
    bore_dia_mm: f64,
    height_mm: f64,
    material: MaterialKind,
) -> (PartDocument, hainbuch_core::eval::RebuildOutput) {
    let mut doc = PartDocument::empty(name);
    doc.material = material;
    let mut sk_body = Sketch2D::new();
    sk_body.add_circle(0.0, 0.0, outer_dia_mm * 0.5, false);
    let s1 = doc.push_feature(
        "FlangeOD",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_body,
        },
    );
    doc.push_feature(
        "FlangeExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: s1,
            depth_mm: height_mm,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_bore = Sketch2D::new();
    sk_bore.add_circle(0.0, 0.0, bore_dia_mm * 0.5, false);
    let s2 = doc.push_feature(
        "BoreSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, height_mm),
            plane_feature_id: None,
            sketch: sk_bore,
        },
    );
    doc.push_feature(
        "CentralBore",
        FeatureKind::ExtrudeCut {
            sketch_id: s2,
            depth_mm: height_mm + 2.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.25);
    assert!(out.solid.is_some() && !out.geometry_stale);
    (doc, out)
}

fn friendly_scenario() -> EngineeringScenario {
    let mut sc = EngineeringScenario::default();
    sc.operating_rpm.0 = 1_500.0;
    sc.delta_temp_k.0 = 5.0;
    sc
}

/// Produces a geometrically identical `RenderMesh` without an authoritative coupled tessellation
/// seal (cyclically rotating one triangle's index order preserves exact geometry/orientation/area
/// while invalidating the authoritative coupled hash so provenance drops to `ColdExternalHeuristic`).
fn make_cold_external_mesh(mesh: &RenderMesh) -> RenderMesh {
    let mut cold = mesh.clone();
    if cold.indices.len() >= 3 {
        let i0 = cold.indices[0];
        cold.indices[0] = cold.indices[1];
        cold.indices[1] = cold.indices[2];
        cold.indices[2] = i0;
    }
    cold
}

fn release_grade_policy() -> ValidationPolicy {
    let mut pol = ValidationPolicy::concept_design();
    pol.name = "nonlinear_contact_release".into();
    pol.forbid_voxel_fem_fallback = true;
    pol
}

fn make_lab_and_cert(
    node_tag: &str,
    unit: &str,
    measured: f64,
    nominal: f64,
) -> (
    TrustedCalibrationLabRegistry,
    PhysicalCalibrationCertificate,
) {
    let lab = TrustedCalibrationLab {
        lab_key_id: "DAkkS-NL-KEY-2026".into(),
        lab_name: "Physikalisch-Technische Pruefstelle".into(),
        accreditation_body: "DAkkS".into(),
        accreditation_number: "D-K-15099-01".into(),
        valid_until_iso: "2028-12-31".into(),
        active: true,
        hmac_secret_key: b"super-secret-accredited-lab-key-2026".to_vec(),
    };
    let mut reg = TrustedCalibrationLabRegistry::default();
    reg.register_lab(lab.clone()).expect("register lab");

    let mut cert = PhysicalCalibrationCertificate {
        instrument_id: format!("INSTR-{node_tag}-01"),
        calibration_certificate_id: format!("DAKKS-{node_tag}-2026-0099"),
        calibration_valid_until_iso: "2028-06-30".into(),
        test_date_iso: "2026-03-15".into(),
        standard_ref: "DIN EN ISO 17025 / DIN 6386".into(),
        ambient_temp_c: Some(20.5),
        samples: vec![
            PhysicalMeasuredSample {
                label: "S1".into(),
                measured_value: measured * 0.998,
                unit: unit.into(),
                nominal_or_limit: Some(nominal),
            },
            PhysicalMeasuredSample {
                label: "S2".into(),
                measured_value: measured,
                unit: unit.into(),
                nominal_or_limit: Some(nominal),
            },
            PhysicalMeasuredSample {
                label: "S3".into(),
                measured_value: measured * 1.002,
                unit: unit.into(),
                nominal_or_limit: Some(nominal),
            },
        ],
        sample_mean: None,
        sample_std_dev: None,
        instrument_uncertainty_k2: (measured.abs() * 0.01).max(0.1),
        uncertainty_unit: unit.into(),
        accreditation_body: Some("DAkkS".into()),
        accreditation_number: Some("D-K-15099-01".into()),
        raw_certificate_sha256: None,
        lab_signature_key_id: None,
        lab_signature_hmac_sha256: None,
    }
    .with_computed_stats();
    cert.sign_as_laboratory(
        &lab,
        ContentHash::from_bytes(format!("PDF-{node_tag}-2026").as_bytes()).0,
    )
    .expect("sign calibration cert");
    (reg, cert)
}

#[test]
fn test_01_baseline_gap_and_negative_fail_closed_gates() {
    let ctx = JobContext::new();
    let sc = friendly_scenario();

    // Primary part A (40x40x25 steel block) & mating body B (40x40x25 steel block stacked at y=+25)
    let (doc_a, build_a) =
        build_box_part("BlockA", 40.0, 40.0, 25.0, MaterialKind::AlloySteel42CrMo4);
    let (doc_b, build_b) =
        build_box_part("BlockB", 40.0, 40.0, 25.0, MaterialKind::AlloySteel42CrMo4);
    let (_doc_foreign, build_foreign) = build_box_part(
        "ForeignBlock",
        44.0,
        40.0,
        28.0,
        MaterialKind::AlloySteel42CrMo4,
    );

    let solid_a = build_a.solid.as_ref().expect("solid_a");
    let solid_b = build_b.solid.as_ref().expect("solid_b");
    let solid_foreign = build_foreign.solid.as_ref().expect("solid_foreign");

    let snap_a = FemSolveSnapshot::capture(&doc_a, &build_a).expect("capture snap_a");
    let base_graph = EngineeringEvidenceGraph::build(&doc_a, &build_a, &sc);
    assert!(
        base_graph.release_allowed,
        "Base evidence graph should pass before attaching nonlinear nodes: {:?}",
        base_graph.limiting_factors
    );

    let base_fem_cfg = FemConfig {
        grid_resolution: 4,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -50_000.0, 0.0],
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet4Gmsh,
        ..Default::default()
    };
    let ep_cfg = ElastoplasticFemConfig::from_fem_config(
        base_fem_cfg.clone(),
        MaterialKind::AlloySteel42CrMo4.youngs_modulus_mpa() * 0.05,
        3,
    );
    let nl_cfg = NlgeomFemConfig::from_fem_config(base_fem_cfg.clone(), 3);

    // 1. Pre-solve snapshot guards (material mismatch, < 2 bodies, NaN transform)
    let mut wrong_mat_ep = ep_cfg.clone();
    wrong_mat_ep.base.material = MaterialKind::Aluminum6061;
    assert!(
        run_elastoplastic_analysis_on_snapshot(&snap_a, &wrong_mat_ep, &ctx).is_err(),
        "Material mismatch before Elastoplastic solve MUST fail closed"
    );
    let mut wrong_mat_nl = nl_cfg.clone();
    wrong_mat_nl.base.material = MaterialKind::Aluminum6061;
    assert!(
        run_nlgeom_analysis_on_snapshot(&snap_a, &wrong_mat_nl, &ctx).is_err(),
        "Material mismatch before NLGEOM solve MUST fail closed"
    );
    assert!(
        MultiBodyContactSnapshot::capture(
            "SingleBody",
            &[ContactBodyInput {
                name: "A",
                solid: solid_a,
                mesh: &build_a.mesh,
                mass_props: &build_a.mass_props,
                material: MaterialKind::AlloySteel42CrMo4,
                world_transform_4x4: identity_transform_4x4(),
                explicit_provenance: None,
            }]
        )
        .is_err(),
        "MultiBodyContactSnapshot with < 2 bodies MUST fail closed"
    );
    let mut nan_tf = translation_transform_4x4([0.0, 25.0, 0.0]);
    nan_tf[1][3] = f64::NAN;
    assert!(
        MultiBodyContactSnapshot::capture_for_document_and_mates(
            &doc_a,
            &build_a,
            identity_transform_4x4(),
            &[ContactBodyInput {
                name: "B",
                solid: solid_b,
                mesh: &build_b.mesh,
                mass_props: &build_b.mass_props,
                material: MaterialKind::AlloySteel42CrMo4,
                world_transform_4x4: nan_tf,
                explicit_provenance: None,
            }]
        )
        .is_err(),
        "Non-finite world transform in MultiBodyContactSnapshot MUST fail closed"
    );

    // 2. Baseline `ee82eff` gap reproductions: unbound solves & legacy Schema v2 rejected!
    let unbound_ep = run_elastoplastic_analysis_with_context(
        solid_a,
        &build_a.mesh,
        &build_a.mass_props,
        &ep_cfg.base,
        ep_cfg.tangent_modulus_mpa,
        ep_cfg.num_load_steps,
        Some(&build_a.tnp_registry),
        &ctx,
    )
    .expect("unbound ep");
    assert!(
        unbound_ep
            .integrity
            .as_deref()
            .and_then(|c| c.model_hash.as_ref())
            .is_none(),
        "Unbound legacy elastoplastic solve MUST have model_hash=None"
    );
    assert!(
        base_graph
            .clone()
            .attach_elastoplastic_fem_evidence(&doc_a, &build_a, &unbound_ep, &ep_cfg, None, None)
            .is_err(),
        "Unbound elastoplastic solve MUST be rejected on attach"
    );

    let unbound_nl = run_nlgeom_analysis_with_context(
        solid_a,
        &build_a.mesh,
        &build_a.mass_props,
        &nl_cfg.base,
        nl_cfg.num_load_steps,
        Some(&build_a.tnp_registry),
        &ctx,
    )
    .expect("unbound nlgeom");
    assert!(
        base_graph
            .clone()
            .attach_nlgeom_fem_evidence(&doc_a, &build_a, &unbound_nl, &nl_cfg, 1.0)
            .is_err(),
        "Unbound NLGEOM solve MUST be rejected on attach"
    );

    // Build valid bound multi-body contact snapshot (Body A at y=[0,25], Body B at y=[25,50])
    let contact_snap = MultiBodyContactSnapshot::capture_for_document_and_mates(
        &doc_a,
        &build_a,
        identity_transform_4x4(),
        &[ContactBodyInput {
            name: &doc_b.name,
            solid: solid_b,
            mesh: &build_b.mesh,
            mass_props: &build_b.mass_props,
            material: doc_b.material,
            world_transform_4x4: translation_transform_4x4([0.0, 25.0, 0.0]),
            explicit_provenance: None,
        }],
    )
    .expect("capture contact_snap");
    assert_eq!(
        contact_snap.aggregate_provenance_trust(),
        MeshProvenanceTrust::AuthoritativeCoupled
    );
    let contact_cfg = MultiBodyContactFemConfig::from_fem_config(
        FemConfig {
            grid_resolution: 4,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [1_500.0, -20_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        },
        ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        [0.0, 1.0, 0.0],
        0.5,
        10_000.0,
    );

    // Baseline unbound contact (legacy run_multibody_contact_analysis) has no cert -> rejected!
    let solid_b_world =
        BrepSolid::make_box([40.0, 25.0, 40.0], [-20.0, 25.0, -20.0]).expect("box B world");
    let mp_b_world = solid_b_world.mass_properties();
    let mesh_b_world = solid_b_world.tessellate(0.5, 0.35);
    let unbound_contact = run_multibody_contact_analysis(
        solid_a,
        &build_a.mesh,
        &build_a.mass_props,
        doc_a.material,
        &solid_b_world,
        &mesh_b_world,
        &mp_b_world,
        doc_b.material,
        &contact_cfg.base,
        contact_cfg.contact_mode,
        contact_cfg.contact_normal_a_to_b,
        contact_cfg.contact_tolerance_mm,
        contact_cfg.bolt_pretension_n,
    )
    .expect("legacy unbound contact");
    assert!(unbound_contact.integrity.is_none());
    assert!(
        base_graph
            .clone()
            .attach_multibody_contact_fem_evidence(
                &doc_a,
                &build_a,
                &contact_snap,
                &unbound_contact,
                &contact_cfg,
                None,
                None
            )
            .is_err(),
        "Legacy unbound contact solve MUST be rejected on attach"
    );

    // Solve valid bound artifacts for all 3 solvers
    let bound_ep =
        run_elastoplastic_analysis_on_snapshot(&snap_a, &ep_cfg, &ctx).expect("bound ep");
    let bound_nl = run_nlgeom_analysis_on_snapshot(&snap_a, &nl_cfg, &ctx).expect("bound nl");
    let bound_contact = run_multibody_contact_on_snapshot(&contact_snap, &contact_cfg, &ctx)
        .expect("bound contact");

    assert!(bound_ep.verify_integrity());
    assert!(bound_nl.verify_integrity());
    assert!(bound_contact.verify_integrity());
    assert_eq!(
        bound_ep.integrity.as_deref().map(|c| c.schema_version),
        Some(MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION)
    );
    assert_eq!(
        bound_contact.integrity.as_deref().map(|c| c.schema_version),
        Some(MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION)
    );
    assert_eq!(
        bound_nl.integrity.as_deref().map(|c| c.schema_version),
        Some(MULTIPHYSICS_INTEGRITY_SCHEMA_VERSION)
    );

    // Legacy Schema v2 cert rejection (Attach AND Release)
    let mut legacy_ep = bound_ep.clone();
    legacy_ep
        .integrity
        .as_deref_mut()
        .expect("cert")
        .schema_version = 2;
    assert!(
        base_graph
            .clone()
            .attach_elastoplastic_fem_evidence(&doc_a, &build_a, &legacy_ep, &ep_cfg, None, None)
            .is_err(),
        "Schema v2 elastoplastic cert MUST be rejected on attach"
    );

    // 3. Foreign model, Swapped Body B B-Rep, Shifted Body B Transform (+0.05 mm!), Changed Body B Material
    let (_doc_f, build_f) = build_box_part(
        "ForeignA",
        45.0,
        40.0,
        25.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let snap_f = FemSolveSnapshot::capture(&_doc_f, &build_f).expect("snap_f");
    let foreign_ep =
        run_elastoplastic_analysis_on_snapshot(&snap_f, &ep_cfg, &ctx).expect("foreign ep");
    let foreign_nl = run_nlgeom_analysis_on_snapshot(&snap_f, &nl_cfg, &ctx).expect("foreign nl");
    assert!(
        base_graph
            .clone()
            .attach_elastoplastic_fem_evidence(&doc_a, &build_a, &foreign_ep, &ep_cfg, None, None)
            .is_err(),
        "Foreign model elastoplastic result MUST be rejected"
    );
    assert!(
        base_graph
            .clone()
            .attach_nlgeom_fem_evidence(&doc_a, &build_a, &foreign_nl, &nl_cfg, 1.0)
            .is_err(),
        "Foreign model NLGEOM result MUST be rejected"
    );

    let snap_swapped_b = MultiBodyContactSnapshot::capture_for_document_and_mates(
        &doc_a,
        &build_a,
        identity_transform_4x4(),
        &[ContactBodyInput {
            name: "BlockB",
            solid: solid_foreign,
            mesh: &build_foreign.mesh,
            mass_props: &build_foreign.mass_props,
            material: MaterialKind::AlloySteel42CrMo4,
            world_transform_4x4: translation_transform_4x4([0.0, 25.0, 0.0]),
            explicit_provenance: None,
        }],
    )
    .expect("snap_swapped_b");
    assert!(
        base_graph
            .clone()
            .attach_multibody_contact_fem_evidence(
                &doc_a,
                &build_a,
                &snap_swapped_b,
                &bound_contact,
                &contact_cfg,
                None,
                None
            )
            .is_err(),
        "Swapped Body B B-Rep MUST be rejected fail-closed"
    );

    let snap_shifted_b = MultiBodyContactSnapshot::capture_for_document_and_mates(
        &doc_a,
        &build_a,
        identity_transform_4x4(),
        &[ContactBodyInput {
            name: &doc_b.name,
            solid: solid_b,
            mesh: &build_b.mesh,
            mass_props: &build_b.mass_props,
            material: doc_b.material,
            world_transform_4x4: translation_transform_4x4([0.0, 25.05, 0.0]), // +0.05 mm shift!
            explicit_provenance: None,
        }],
    )
    .expect("snap_shifted_b");
    assert!(
        base_graph
            .clone()
            .attach_multibody_contact_fem_evidence(
                &doc_a,
                &build_a,
                &snap_shifted_b,
                &bound_contact,
                &contact_cfg,
                None,
                None
            )
            .is_err(),
        "0.05 mm shifted Body B transform MUST be rejected fail-closed"
    );

    let snap_mat_b = MultiBodyContactSnapshot::capture_for_document_and_mates(
        &doc_a,
        &build_a,
        identity_transform_4x4(),
        &[ContactBodyInput {
            name: &doc_b.name,
            solid: solid_b,
            mesh: &build_b.mesh,
            mass_props: &build_b.mass_props,
            material: MaterialKind::Aluminum6061,
            world_transform_4x4: translation_transform_4x4([0.0, 25.0, 0.0]),
            explicit_provenance: None,
        }],
    )
    .expect("snap_mat_b");
    assert!(
        base_graph
            .clone()
            .attach_multibody_contact_fem_evidence(
                &doc_a,
                &build_a,
                &snap_mat_b,
                &bound_contact,
                &contact_cfg,
                None,
                None
            )
            .is_err(),
        "Changed Body B material MUST be rejected fail-closed"
    );

    // 4. Changed hardening curve / friction mu / bolt pretension / contact tol / load steps
    let mut ep_cfg_sy = ep_cfg.clone();
    ep_cfg_sy.yield_stress_override_mpa = Some(500.0);
    assert!(
        base_graph
            .clone()
            .attach_elastoplastic_fem_evidence(&doc_a, &build_a, &bound_ep, &ep_cfg_sy, None, None)
            .is_err(),
        "Changed yield_stress_override_mpa MUST be rejected"
    );
    let mut ep_cfg_et = ep_cfg.clone();
    ep_cfg_et.tangent_modulus_mpa *= 1.5;
    assert!(
        base_graph
            .clone()
            .attach_elastoplastic_fem_evidence(&doc_a, &build_a, &bound_ep, &ep_cfg_et, None, None)
            .is_err(),
        "Changed tangent_modulus_mpa MUST be rejected"
    );
    let mut ep_cfg_steps = ep_cfg.clone();
    ep_cfg_steps.num_load_steps += 1;
    assert!(
        base_graph
            .clone()
            .attach_elastoplastic_fem_evidence(
                &doc_a,
                &build_a,
                &bound_ep,
                &ep_cfg_steps,
                None,
                None
            )
            .is_err(),
        "Changed num_load_steps MUST be rejected"
    );

    let mut c_cfg_mu = contact_cfg.clone();
    c_cfg_mu.contact_mode = ContactMode::FrictionalCompressionOnly { friction_mu: 0.30 };
    assert!(
        base_graph
            .clone()
            .attach_multibody_contact_fem_evidence(
                &doc_a,
                &build_a,
                &contact_snap,
                &bound_contact,
                &c_cfg_mu,
                None,
                None
            )
            .is_err(),
        "Changed friction_mu MUST be rejected"
    );
    let mut c_cfg_pre = contact_cfg.clone();
    c_cfg_pre.bolt_pretension_n = 12_000.0;
    assert!(
        base_graph
            .clone()
            .attach_multibody_contact_fem_evidence(
                &doc_a,
                &build_a,
                &contact_snap,
                &bound_contact,
                &c_cfg_pre,
                None,
                None
            )
            .is_err(),
        "Changed bolt_pretension_n MUST be rejected"
    );
    let mut c_cfg_tol = contact_cfg.clone();
    c_cfg_tol.contact_tolerance_mm = 0.25;
    assert!(
        base_graph
            .clone()
            .attach_multibody_contact_fem_evidence(
                &doc_a,
                &build_a,
                &contact_snap,
                &bound_contact,
                &c_cfg_tol,
                None,
                None
            )
            .is_err(),
        "Changed contact_tolerance_mm MUST be rejected"
    );

    let mut nl_cfg_steps = nl_cfg.clone();
    nl_cfg_steps.num_load_steps = 5;
    assert!(
        base_graph
            .clone()
            .attach_nlgeom_fem_evidence(&doc_a, &build_a, &bound_nl, &nl_cfg_steps, 1.0)
            .is_err(),
        "Changed NLGEOM num_load_steps MUST be rejected"
    );

    // 5. Tampered post-solve results (`result_payload_sha256` & Release audit)
    let mut tam_ep = bound_ep.clone();
    tam_ep.max_equiv_plastic_strain += 1e-4;
    assert!(!tam_ep.verify_integrity());
    assert!(
        base_graph
            .clone()
            .attach_elastoplastic_fem_evidence(&doc_a, &build_a, &tam_ep, &ep_cfg, None, None)
            .is_err(),
        "Tampered max_equiv_plastic_strain MUST be rejected"
    );

    let mut tam_c_fn = bound_contact.clone();
    tam_c_fn.transmitted_normal_force_n *= 0.8;
    assert!(!tam_c_fn.verify_integrity());
    assert!(
        base_graph
            .clone()
            .attach_multibody_contact_fem_evidence(
                &doc_a,
                &build_a,
                &contact_snap,
                &tam_c_fn,
                &contact_cfg,
                None,
                None
            )
            .is_err(),
        "Tampered transmitted_normal_force_n MUST be rejected"
    );

    let mut tam_c_ft = bound_contact.clone();
    tam_c_ft.transmitted_tangential_force_n += 100.0;
    assert!(!tam_c_ft.verify_integrity());
    let mut tam_c_vm = bound_contact.clone();
    tam_c_vm.max_von_mises_mpa *= 0.5;
    assert!(!tam_c_vm.verify_integrity());

    let mut tam_nl = bound_nl.clone();
    tam_nl.max_cauchy_von_mises_mpa *= 0.5;
    assert!(!tam_nl.verify_integrity());
    assert!(
        base_graph
            .clone()
            .attach_nlgeom_fem_evidence(&doc_a, &build_a, &tam_nl, &nl_cfg, 1.0)
            .is_err(),
        "Tampered NLGEOM Cauchy stress MUST be rejected"
    );

    // Post-attach in-graph artifact tampering MUST be caught at Release!
    let mut g_all = base_graph.clone();
    g_all
        .attach_elastoplastic_fem_evidence(
            &doc_a,
            &build_a,
            &bound_ep,
            &ep_cfg,
            Some(0.05),
            Some(1.0),
        )
        .expect("attach valid ep");
    g_all
        .attach_multibody_contact_fem_evidence(
            &doc_a,
            &build_a,
            &contact_snap,
            &bound_contact,
            &contact_cfg,
            Some(500.0),
            Some(1.0),
        )
        .expect("attach valid contact");
    g_all
        .attach_nlgeom_fem_evidence(&doc_a, &build_a, &bound_nl, &nl_cfg, 1.0)
        .expect("attach valid nlgeom");

    let mut pol_strict = release_grade_policy();
    pol_strict.require_verified_elastoplastic_fem = true;
    pol_strict.require_verified_contact_fem = true;
    pol_strict.require_verified_nlgeom_fem = true;
    pol_strict.forbid_voxel_fem_fallback = true;
    assert!(
        g_all.evaluate_release(&pol_strict).release_allowed,
        "Clean all-3 nonlinear+contact graph MUST pass release policy: {:?}",
        g_all.evaluate_release(&pol_strict).policy_report.violations
    );

    // Tamper stored artifact inside graph + even recompute graph hash -> Pillar 1 payload hash still catches it!
    let mut g_tam = g_all.clone();
    g_tam
        .artifacts
        .contact_fem
        .as_mut()
        .expect("contact art")
        .result
        .transmitted_normal_force_n += 500.0;
    g_tam.recompute_certificate();
    let dec_tam = g_tam.evaluate_release(&pol_strict);
    assert!(!dec_tam.release_allowed);
    assert!(
        dec_tam
            .policy_report
            .violations
            .iter()
            .any(|v| v.code == "MULTIPHYSICS_INTEGRITY_INVALID"),
        "Tampered contact artifact MUST fail with MULTIPHYSICS_INTEGRITY_INVALID: {:?}",
        dec_tam.policy_report.violations
    );

    // 6. Non-converged solver state & equilibrium failure (Pillar 2)
    let mut nc_ep = bound_ep.clone();
    nc_ep.converged = false;
    assert!(nc_ep.verify_numerical_invariants().is_err());
    let mut bad_eq_ep = bound_ep.clone();
    bad_eq_ep.equilibrium_error_rel = 0.05;
    assert!(bad_eq_ep.verify_numerical_invariants().is_err());

    let mut bad_det_nl = bound_nl.clone();
    bad_det_nl.min_det_f = 0.10;
    assert!(bad_det_nl.verify_numerical_invariants().is_err());

    let mut bad_tens_c = bound_contact.clone();
    bad_tens_c.max_tension_contact_force_n = 25.0;
    assert!(bad_tens_c.verify_numerical_invariants().is_err());
    let mut bad_coulomb_c = bound_contact.clone();
    bad_coulomb_c.max_coulomb_violation_n = 500.0;
    assert!(bad_coulomb_c.verify_numerical_invariants().is_err());

    // Live unconstrained runaway Coulomb slip (Fx = 25,000 N > mu*Fn = 0.25*30,000 = 7,500 N):
    // Solver converges to Coulomb cap Ft <= mu*Fn, but physical static equilibrium fails (> 1%),
    // so Pillar 2 MUST reject runaway slip from static release!
    let mut runaway_cfg = contact_cfg.clone();
    runaway_cfg.base.force_n = [25_000.0, -20_000.0, 0.0];
    let runaway_res = run_multibody_contact_on_snapshot(&contact_snap, &runaway_cfg, &ctx)
        .expect("runaway solve");
    assert!(
        runaway_res.equilibrium_error_rel > 0.05,
        "Unconstrained runaway slip must report large physical equilibrium residual, got {:.3e}",
        runaway_res.equilibrium_error_rel
    );
    assert!(
        runaway_res.verify_numerical_invariants().is_err(),
        "Unconstrained runaway slip MUST fail Pillar 2 static equilibrium gate"
    );
    assert!(
        base_graph
            .clone()
            .attach_multibody_contact_fem_evidence(
                &doc_a,
                &build_a,
                &contact_snap,
                &runaway_res,
                &runaway_cfg,
                None,
                None
            )
            .is_err(),
        "Unconstrained runaway slip MUST be rejected on EvidenceGraph attach"
    );

    // 7. Cold external mesh (`ColdExternalHeuristic`) rejected at release grade!
    // (a) Single-body Elastoplastic & NLGEOM on cold mesh
    let mut build_a_cold = doc_a.rebuild(0.25);
    build_a_cold.mesh = make_cold_external_mesh(&build_a.mesh);
    let snap_a_cold = FemSolveSnapshot::capture(&doc_a, &build_a_cold).expect("cold snap_a");
    assert_eq!(
        snap_a_cold.binding().provenance_trust(),
        MeshProvenanceTrust::ColdExternalHeuristic
    );
    let ep_cold =
        run_elastoplastic_analysis_on_snapshot(&snap_a_cold, &ep_cfg, &ctx).expect("ep cold");
    let nl_cold = run_nlgeom_analysis_on_snapshot(&snap_a_cold, &nl_cfg, &ctx).expect("nl cold");

    let mut g_cold = EngineeringEvidenceGraph::build(&doc_a, &build_a_cold, &sc);
    g_cold
        .attach_elastoplastic_fem_evidence(
            &doc_a,
            &build_a_cold,
            &ep_cold,
            &ep_cfg,
            Some(0.05),
            Some(1.0),
        )
        .expect("attach cold ep for concept screening");
    g_cold
        .attach_nlgeom_fem_evidence(&doc_a, &build_a_cold, &nl_cold, &nl_cfg, 1.0)
        .expect("attach cold nl for concept screening");

    let pol_concept = ValidationPolicy::concept_design();
    assert!(
        g_cold.evaluate_release(&pol_concept).release_allowed,
        "Exploratory concept_design() may permit cold mesh screening"
    );
    let mut pol_ep_rel = release_grade_policy();
    pol_ep_rel.require_verified_elastoplastic_fem = true;
    let dec_cold_ep = g_cold.evaluate_release(&pol_ep_rel);
    assert!(!dec_cold_ep.release_allowed);
    assert!(
        dec_cold_ep.policy_report.violations.iter().any(|v| {
            v.node_id == NODE_ELASTOPLASTIC_FEM
                && v.code == FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE
        }),
        "Cold external mesh on Elastoplastic MUST fail with {FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE}: {:?}",
        dec_cold_ep.policy_report.violations
    );
    assert!(
        dec_cold_ep.policy_report.violations.iter().any(|v| {
            v.node_id == NODE_NLGEOM_FEM
                && v.code == FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE
        }),
        "Cold external mesh on NLGEOM MUST fail with {FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE}: {:?}",
        dec_cold_ep.policy_report.violations
    );

    // (b) Multi-body contact where Body A is AuthoritativeCoupled, ONLY Body B is ColdExternalHeuristic!
    let cold_mesh_b = make_cold_external_mesh(&build_b.mesh);
    let contact_snap_cold_b = MultiBodyContactSnapshot::capture_for_document_and_mates(
        &doc_a,
        &build_a,
        identity_transform_4x4(),
        &[ContactBodyInput {
            name: &doc_b.name,
            solid: solid_b,
            mesh: &cold_mesh_b,
            mass_props: &build_b.mass_props,
            material: doc_b.material,
            world_transform_4x4: translation_transform_4x4([0.0, 25.0, 0.0]),
            explicit_provenance: None,
        }],
    )
    .expect("capture contact_snap_cold_b");
    assert_eq!(
        contact_snap_cold_b.aggregate_provenance_trust(),
        MeshProvenanceTrust::ColdExternalHeuristic,
        "Cold Body B MUST downgrade aggregate_provenance_trust to ColdExternalHeuristic"
    );
    let contact_cold_b =
        run_multibody_contact_on_snapshot(&contact_snap_cold_b, &contact_cfg, &ctx)
            .expect("solve contact cold B");
    let mut g_cold_b = base_graph.clone();
    g_cold_b
        .attach_multibody_contact_fem_evidence(
            &doc_a,
            &build_a,
            &contact_snap_cold_b,
            &contact_cold_b,
            &contact_cfg,
            Some(500.0),
            Some(1.0),
        )
        .expect("attach cold-B contact");
    let mut pol_c_rel = release_grade_policy();
    pol_c_rel.require_verified_contact_fem = true;
    let dec_cold_b = g_cold_b.evaluate_release(&pol_c_rel);
    assert!(!dec_cold_b.release_allowed);
    assert!(
        dec_cold_b.policy_report.violations.iter().any(|v| {
            v.node_id == NODE_CONTACT_FEM
                && v.code == FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE
        }),
        "Cold Body B in MultiBodyContactSnapshot MUST fail release with {FEM_COLD_EXTERNAL_PROVENANCE_NOT_RELEASE_GRADE_CODE}: {:?}",
        dec_cold_b.policy_report.violations
    );

    // 8. Self-promoted `PhysicallyValidated` without DAkkS lab cert MUST fail closed!
    let mut g_forged_phys = g_all.clone();
    g_forged_phys
        .nodes
        .get_mut(NODE_ELASTOPLASTIC_FEM)
        .expect("ep node")
        .validation = ValidationLevel::PhysicallyValidated;
    g_forged_phys
        .artifacts
        .contact_fem
        .as_mut()
        .expect("contact art")
        .result
        .integrity
        .as_deref_mut()
        .expect("cert")
        .validation_level = ValidationLevel::PhysicallyValidated;
    g_forged_phys.recompute_certificate();
    let dec_forged = g_forged_phys.evaluate_release(&pol_strict);
    assert!(!dec_forged.release_allowed);
    assert!(
        dec_forged
            .policy_report
            .violations
            .iter()
            .any(|v| v.code == "PHYSICAL_VALIDATION_UNSUBSTANTIATED"),
        "Self-promoted node validation MUST be caught"
    );
    assert!(
        dec_forged
            .policy_report
            .violations
            .iter()
            .any(|v| v.code == "MULTIPHYSICS_VALIDATION_LEVEL_FORGED"),
        "Self-promoted cert validation_level MUST be caught"
    );

    // Accredited Pillar-3 lab sign-off upgrades NODE_CONTACT_FEM honestly
    let mut pol_phys = release_grade_policy();
    pol_phys.require_verified_contact_fem = true;
    pol_phys.require_calibrated_physical_certificates = true;
    pol_phys.require_lab_signed_certificates = true;
    pol_phys.per_node_min_level.insert(
        NODE_CONTACT_FEM.into(),
        ValidationLevel::PhysicallyValidated,
    );
    let (lab_reg, cal_cert) = make_lab_and_cert("CONTACT", "MPa", 25.0, 25.0);
    assert!(
        !g_all
            .evaluate_release_with_registries(&pol_phys, None, Some(&lab_reg))
            .release_allowed,
        "Software-only contact FEM MUST NOT satisfy PhysicallyValidated policy"
    );
    let mut g_lab = g_all.clone();
    g_lab
        .record_calibrated_physical_validation(
            NODE_CONTACT_FEM,
            "PRUEF-CONTACT-2026-01",
            cal_cert,
            true,
        )
        .expect("record calibrated contact physical test");
    assert!(
        g_lab
            .evaluate_release_with_registries(&pol_phys, None, Some(&lab_reg))
            .release_allowed,
        "Lab-signed Pillar-3 calibration MUST satisfy PhysicallyValidated policy"
    );

    // 9. Geometry mutation + refresh_incremental automatically invalidates ALL 3 nodes to Stale!
    let mut doc_mut = doc_a.clone();
    if let FeatureKind::ExtrudeBoss {
        ref mut depth_mm, ..
    } = doc_mut.features[1].kind
    {
        *depth_mm = 27.0;
    }
    let build_mut = doc_mut.rebuild(0.25);
    let mut g_stale = g_all.clone();
    let _ = g_stale.refresh_incremental(&doc_mut, &build_mut, &sc);
    assert!(!g_stale.release_allowed);
    for nid in [NODE_ELASTOPLASTIC_FEM, NODE_CONTACT_FEM, NODE_NLGEOM_FEM] {
        assert_eq!(
            g_stale.nodes.get(nid).map(|n| n.status),
            Some(EvidenceStatus::Stale),
            "Node {nid} MUST transition to Stale after geometry change"
        );
    }

    // 10. Explicit exploratory wrappers (`ExploratoryScreening`) still fail-closed rejected!
    let ep_exp = run_elastoplastic_exploratory_on_snapshot(
        &snap_a,
        &base_fem_cfg,
        ep_cfg.tangent_modulus_mpa,
        2,
        &ctx,
    )
    .expect("ep exploratory");
    let nl_exp = run_nlgeom_exploratory_on_snapshot(&snap_a, &base_fem_cfg, 2, &ctx)
        .expect("nl exploratory");
    assert_eq!(
        ep_exp.release_classification,
        MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound
    );
    assert_eq!(
        nl_exp.release_classification,
        MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound
    );
    assert_eq!(
        MultiPhysicsSolverKind::ExploratoryScreening.release_classification(),
        MultiPhysicsReleaseClassification::ExploratoryNotReleaseBound
    );
    for cert in [&ep_exp.certificate, &nl_exp.certificate] {
        let err = base_graph
            .clone()
            .attach_exploratory_multiphysics_evidence(cert)
            .expect_err("exploratory wrapper MUST fail closed");
        assert!(err.contains(MULTIPHYSICS_SOLVER_NOT_RELEASE_BOUND_CODE));
    }

    eprintln!(
        "[TEST 01 PASS] All baseline gap reproductions & fail-closed negative gates verified."
    );
}

#[test]
fn test_02_elastoplastic_analytical_unloading_live_ccx_and_evidence_e2e() {
    let ctx = JobContext::new();
    let ccx_opt = resolve_ccx_optional();
    let work_dir = std::env::temp_dir().join(format!("hainbuch_ep_lab_{}", std::process::id()));

    // 1. Exact Analytical Uniaxial Bilinear Isotropic Hardening + Elastic Unloading Hysteresis
    // 20x40x20 mm bar (A = 400 mm^2, V = 16,000 mm^3), E = 210,000 MPa, nu = 0.30,
    // Sy = 650 MPa, Et = 10,500 MPa => H = E*Et/(E-Et) = 11,052.631579 MPa.
    // Peak load F = +300,000 N => sigma = 750.0 MPa > 650.0 MPa.
    let e_mpa = 210_000.0;
    let nu = 0.30;
    let sy_mpa = 650.0;
    let et_mpa = 10_500.0;
    let h_mpa = e_mpa * et_mpa / (e_mpa - et_mpa);
    let sigma_peak = 750.0;
    let eps_p_exact = (sigma_peak - sy_mpa) / h_mpa; // 0.009047619
    let eps_tot_exact = sigma_peak / e_mpa + eps_p_exact; // 0.012619048
    let uy_peak_exact = eps_tot_exact * 40.0; // 0.5047619 mm
    let uy_residual_exact = eps_p_exact * 40.0; // 0.3619048 mm
    let wp_exact_mj = 16_000.0 * (sy_mpa + 0.5 * h_mpa * eps_p_exact) * eps_p_exact; // 101,333.33 mJ

    let (nodes, tets) = make_structured_tet4_box([0.0, 0.0, 0.0], [20.0, 40.0, 20.0], [2, 4, 2]);
    let mut fixed_dofs = Vec::new();
    for (i, p) in nodes.iter().enumerate() {
        if p[1] < 1e-6 {
            fixed_dofs.push((i, 1));
            if p[0] < 1e-6 && p[2] < 1e-6 {
                fixed_dofs.push((i, 0));
                fixed_dofs.push((i, 2));
            } else if p[2] < 1e-6 {
                fixed_dofs.push((i, 2));
            }
        }
    }
    // Area-weighted top traction for uniform uniaxial stress sigma = 750 MPa (F = +300,000 N)
    let mut top_weights = vec![0.0_f64; nodes.len()];
    let mut total_area = 0.0_f64;
    for t in &tets {
        let top_v: Vec<usize> = t
            .iter()
            .copied()
            .filter(|&v| (nodes[v][1] - 40.0).abs() < 1e-6)
            .collect();
        if top_v.len() == 3 {
            let p0 = nodes[top_v[0]];
            let p1 = nodes[top_v[1]];
            let p2 = nodes[top_v[2]];
            let a = [p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]];
            let b = [p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2]];
            let c = [
                a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0],
            ];
            let tri_area = 0.5 * (c[0] * c[0] + c[1] * c[1] + c[2] * c[2]).sqrt();
            total_area += tri_area;
            for &v in &top_v {
                top_weights[v] += tri_area / 3.0;
            }
        }
    }
    assert!((total_area - 400.0).abs() < 1e-6);
    let nodal_forces: Vec<(usize, [f64; 3])> = top_weights
        .iter()
        .enumerate()
        .filter(|(_, &w)| w > 0.0)
        .map(|(i, &w)| (i, [0.0, sigma_peak * w, 0.0]))
        .collect();

    let ep_input = ElastoplasticInput {
        nodes_mm: nodes.clone(),
        tets: tets.clone(),
        youngs_modulus_mpa: e_mpa,
        poissons_ratio: nu,
        yield_strength_mpa: sy_mpa,
        tangent_modulus_mpa: et_mpa,
        fixed_nodes: vec![],
        fixed_dofs: fixed_dofs.clone(),
        nodal_forces_n: nodal_forces.clone(),
        num_load_steps: 4,
    };

    // Loading-only check vs analytical
    let res_load = solve_elastoplastic_fem(&ep_input).expect("ep uniaxial load");
    assert!(res_load.converged);
    assert!(res_load.verify_numerical_invariants().is_ok());
    let uy_load_max = res_load
        .displacements_mm
        .iter()
        .map(|u| u[1])
        .fold(0.0_f64, f64::max);
    assert!(
        ((uy_load_max - uy_peak_exact) / uy_peak_exact).abs() < 1e-4,
        "Uniaxial peak uy={uy_load_max:.6} vs exact={uy_peak_exact:.6}"
    );
    assert!(
        ((res_load.max_von_mises_mpa - sigma_peak) / sigma_peak).abs() < 1e-4,
        "Uniaxial vm={:.4} vs exact={sigma_peak:.4}",
        res_load.max_von_mises_mpa
    );
    assert!(
        ((res_load.max_equiv_plastic_strain - eps_p_exact) / eps_p_exact).abs() < 1e-4,
        "Uniaxial peeq={:.6} vs exact={eps_p_exact:.6}",
        res_load.max_equiv_plastic_strain
    );

    // Loading + Elastic Unloading Hysteresis: lam = [0.25, 0.5, 0.75, 1.0, 0.5, 0.0]
    let schedule = [0.25, 0.50, 0.75, 1.00, 0.50, 0.00];
    let res_unload =
        solve_elastoplastic_fem_with_schedule(&ep_input, &schedule, 1e-7).expect("ep unloading");
    assert!(res_unload.converged);
    assert!(res_unload.verify_numerical_invariants().is_ok());
    assert_eq!(res_unload.load_disp_curve.len(), 6); // 6 schedule steps
    let uy_at_peak = res_unload.load_disp_curve[3].1;
    let uy_at_half_unload = res_unload.load_disp_curve[4].1;
    let uy_at_zero = res_unload.load_disp_curve[5].1;
    let uy_final_y = res_unload
        .displacements_mm
        .iter()
        .map(|u| u[1])
        .fold(0.0_f64, f64::max);
    assert!(
        ((uy_final_y - uy_residual_exact) / uy_residual_exact).abs() < 5e-4,
        "Unloaded residual plastic uy={uy_final_y:.6} vs exact={uy_residual_exact:.6}"
    );
    assert!(
        uy_at_half_unload < uy_at_peak && uy_at_zero < uy_at_half_unload && uy_at_zero > 0.30,
        "Expected monotonic elastic unloading hysteresis: peak={uy_at_peak:.5}, half={uy_at_half_unload:.5}, zero={uy_at_zero:.5}"
    );
    assert!(
        res_unload.max_von_mises_mpa < 0.05,
        "Unloaded uniaxial stress must vanish (<= 0.05 MPa), got {:.6}",
        res_unload.max_von_mises_mpa
    );
    assert!(
        ((res_unload.max_equiv_plastic_strain - eps_p_exact) / eps_p_exact).abs() < 1e-4,
        "Equivalent plastic strain must remain frozen during elastic unloading: {:.6} vs {eps_p_exact:.6}",
        res_unload.max_equiv_plastic_strain
    );
    assert!(
        ((res_unload.plastic_dissipation_mj - wp_exact_mj) / wp_exact_mj).abs() < 5e-4,
        "Plastic dissipation {:.2} mJ vs exact {wp_exact_mj:.2} mJ",
        res_unload.plastic_dissipation_mj
    );
    assert!(
        res_unload.elastic_strain_energy_mj < 1e-3,
        "Unloaded elastic strain energy should vanish, got {:.6} mJ",
        res_unload.elastic_strain_energy_mj
    );

    eprintln!(
        "[ELASTOPLASTIC UNLOADING] peak_u={uy_load_max:.6} (exact {uy_peak_exact:.6}) | unloaded_u_res={uy_final_y:.6} (exact {uy_residual_exact:.6}) | unloaded_vm={:.4e} MPa | peeq={:.6} | Wp={:.1} mJ (exact {wp_exact_mj:.1})",
        res_unload.max_von_mises_mpa,
        res_unload.max_equiv_plastic_strain,
        res_unload.plastic_dissipation_mj
    );

    // 2. Same-Mesh Live CalculiX `ccx_2.23` (`*PLASTIC`) Cross-Checks (Uniaxial + 3D Cantilever Bending)
    if let Some(ref ccx_bin) = ccx_opt {
        // 2a. Uniaxial `*PLASTIC`
        let mut inp_uni = String::new();
        write_c3d4_mesh(&mut inp_uni, &nodes, &tets);
        let _ = writeln!(
            inp_uni,
            "*MATERIAL, NAME=MAT1\n*ELASTIC\n{e_mpa:.6e}, {nu:.6}\n*PLASTIC\n{sy_mpa:.6}, 0.0\n{:.6}, 1.0\n*SOLID SECTION, ELSET=EALL, MATERIAL=MAT1\n*BOUNDARY",
            sy_mpa + h_mpa
        );
        for &(nid, dof) in &fixed_dofs {
            let _ = writeln!(inp_uni, "{}, {}, {}", nid + 1, dof + 1, dof + 1);
        }
        let _ = writeln!(inp_uni, "*STEP\n*STATIC\n0.25, 1.0\n*CLOAD");
        for &(nid, f) in &nodal_forces {
            let _ = writeln!(inp_uni, "{}, 2, {:.11e}", nid + 1, f[1]);
        }
        let _ = writeln!(
            inp_uni,
            "*NODE PRINT, NSET=NALL\nU\n*EL PRINT, ELSET=EALL\nS, PEEQ\n*END STEP"
        );
        let dat_uni = run_raw_ccx(ccx_bin, &work_dir, "lab_ep_uni", &inp_uni);
        let ccx_u = parse_ccx_displacements(&dat_uni);
        let ccx_vm = parse_ccx_stresses_vm(&dat_uni);
        let ccx_peeq = parse_ccx_peeq(&dat_uni);
        let ccx_uy = ccx_u.values().map(|u| u[1]).fold(0.0_f64, f64::max);
        let ccx_max_vm = ccx_vm.iter().copied().fold(0.0_f64, f64::max);
        let ccx_max_peeq = ccx_peeq.iter().copied().fold(0.0_f64, f64::max);
        assert!(((uy_load_max - ccx_uy) / ccx_uy).abs() < 1e-4);
        assert!(((res_load.max_von_mises_mpa - ccx_max_vm) / ccx_max_vm).abs() < 1e-4);
        assert!(((res_load.max_equiv_plastic_strain - ccx_max_peeq) / ccx_max_peeq).abs() < 1e-4);
        eprintln!(
            "[ELASTOPLASTIC UNIAXIAL vs CCX] HB: uy={uy_load_max:.6} vm={:.3} peeq={:.6} | CCX: uy={ccx_uy:.6} vm={ccx_max_vm:.3} peeq={ccx_max_peeq:.6}",
            res_load.max_von_mises_mpa, res_load.max_equiv_plastic_strain
        );

        // 2b. 3D Cantilever Bending `*PLASTIC` (100x10x10 mm, Sy=400 MPa, Et=21,000 MPa, F=-1,800 N)
        let (bn, bt) = make_structured_tet4_box([0.0, 0.0, 0.0], [100.0, 10.0, 10.0], [10, 2, 2]);
        let fix_b: Vec<usize> = bn
            .iter()
            .enumerate()
            .filter(|(_, p)| p[0] < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let tip_b: Vec<usize> = bn
            .iter()
            .enumerate()
            .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
            .map(|(i, _)| i)
            .collect();
        let f_tip: Vec<(usize, [f64; 3])> = tip_b
            .iter()
            .map(|&i| (i, [0.0, -1_800.0 / (tip_b.len() as f64), 0.0]))
            .collect();
        let sy_b = 400.0;
        let et_b = 21_000.0;
        let h_b = e_mpa * et_b / (e_mpa - et_b);
        let hb_bend = solve_elastoplastic_fem(&ElastoplasticInput {
            nodes_mm: bn.clone(),
            tets: bt.clone(),
            youngs_modulus_mpa: e_mpa,
            poissons_ratio: nu,
            yield_strength_mpa: sy_b,
            tangent_modulus_mpa: et_b,
            fixed_nodes: fix_b.clone(),
            fixed_dofs: vec![],
            nodal_forces_n: f_tip.clone(),
            num_load_steps: 6,
        })
        .expect("HB bend ep");
        assert!(hb_bend.converged && hb_bend.yielded_element_count > 0);
        assert!(hb_bend.verify_numerical_invariants().is_ok());

        let mut inp_b = String::new();
        write_c3d4_mesh(&mut inp_b, &bn, &bt);
        let _ = writeln!(
            inp_b,
            "*MATERIAL, NAME=MAT1\n*ELASTIC\n{e_mpa:.6e}, {nu:.6}\n*PLASTIC\n{sy_b:.6}, 0.0\n{:.6}, 1.0\n*SOLID SECTION, ELSET=EALL, MATERIAL=MAT1\n*BOUNDARY",
            sy_b + h_b
        );
        for &nid in &fix_b {
            let _ = writeln!(inp_b, "{}, 1, 3", nid + 1);
        }
        let _ = writeln!(inp_b, "*STEP\n*STATIC\n0.1666667, 1.0\n*CLOAD");
        for &(nid, f) in &f_tip {
            let _ = writeln!(inp_b, "{}, 2, {:.11e}", nid + 1, f[1]);
        }
        let _ = writeln!(
            inp_b,
            "*NODE PRINT, NSET=NALL\nU\n*EL PRINT, ELSET=EALL\nS, PEEQ\n*END STEP"
        );
        let dat_b = run_raw_ccx(ccx_bin, &work_dir, "lab_ep_bend", &inp_b);
        let ccx_bu = parse_ccx_displacements(&dat_b);
        let ccx_bvm = parse_ccx_stresses_vm(&dat_b);
        let ccx_bpeeq = parse_ccx_peeq(&dat_b);
        let ccx_b_max_u = ccx_bu
            .values()
            .map(|u| (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt())
            .fold(0.0_f64, f64::max);
        let ccx_b_max_vm = ccx_bvm.iter().copied().fold(0.0_f64, f64::max);
        let ccx_b_max_peeq = ccx_bpeeq.iter().copied().fold(0.0_f64, f64::max);
        let du_pct = (hb_bend.max_displacement_mm - ccx_b_max_u).abs() / ccx_b_max_u * 100.0;
        let dvm_pct = (hb_bend.max_von_mises_mpa - ccx_b_max_vm).abs() / ccx_b_max_vm * 100.0;
        let dpeeq_pct =
            (hb_bend.max_equiv_plastic_strain - ccx_b_max_peeq).abs() / ccx_b_max_peeq * 100.0;
        assert!(du_pct < 0.05, "3D bending u diff {du_pct:.4}% >= 0.05%");
        assert!(dvm_pct < 0.05, "3D bending vm diff {dvm_pct:.4}% >= 0.05%");
        assert!(
            dpeeq_pct < 0.25,
            "3D bending peeq diff {dpeeq_pct:.4}% >= 0.25%"
        );
        eprintln!(
            "[ELASTOPLASTIC 3D BEND vs CCX] HB: u={:.6} vm={:.3} peeq={:.6} | CCX: u={ccx_b_max_u:.6} vm={ccx_b_max_vm:.3} peeq={ccx_b_max_peeq:.6} | diff=({du_pct:.4}%, {dvm_pct:.4}%, {dpeeq_pct:.4}%)",
            hb_bend.max_displacement_mm, hb_bend.max_von_mises_mpa, hb_bend.max_equiv_plastic_strain
        );
    }

    // 3. Document-Bound B-Rep Snapshot -> EvidenceGraph -> HMAC-Signed Release Gate E2E
    let (doc, build) = build_box_part(
        "EP_TestBar",
        20.0,
        20.0,
        40.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let ep_cfg = ElastoplasticFemConfig {
        base: FemConfig {
            grid_resolution: 4,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [0.0, 270_000.0, 0.0], // ~675 MPa > 650 MPa -> controlled plastic yielding
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        },
        yield_stress_override_mpa: None,
        tangent_modulus_mpa: 10_500.0,
        num_load_steps: 4,
        convergence_rel_tol: 1e-7,
        load_factor_schedule: vec![],
    };
    let ep_res = run_elastoplastic_analysis_for_document(&doc, &build, &ep_cfg, &ctx)
        .expect("document-bound ep solve");
    assert!(ep_res.converged && ep_res.yielded_element_count > 0);
    assert!(ep_res.verify_integrity());
    assert!(ep_res.verify_numerical_invariants().is_ok());

    let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &friendly_scenario());
    graph
        .attach_elastoplastic_fem_evidence(&doc, &build, &ep_res, &ep_cfg, Some(0.05), None)
        .expect("attach ep evidence");
    let hmac_key = b"hainbuch-qa-ep-release-key-2026";
    graph
        .sign_certificate_hmac("QA-EP-2026", hmac_key)
        .expect("sign ep hmac");
    let mut pol = release_grade_policy();
    pol.require_verified_elastoplastic_fem = true;
    pol.require_signed_certificate = true;
    pol.forbid_voxel_fem_fallback = true;
    let dec = graph.evaluate_release_with_key(&pol, Some(hmac_key));
    assert!(
        dec.release_allowed,
        "Bound J2 elastoplastic EvidenceGraph MUST pass signed release: {:?}",
        dec.policy_report.violations
    );
    assert_eq!(
        graph
            .nodes
            .get(NODE_ELASTOPLASTIC_FEM)
            .map(|n| n.validation),
        Some(ValidationLevel::NumericalSimulation),
        "Software elastoplastic FEM MUST stay capped at NumericalSimulation"
    );

    let _ = std::fs::remove_dir_all(&work_dir);
}

#[test]
fn test_03_contact_regimes_preload_hainbuch_flange_live_ccx_and_e2e() {
    let ctx = JobContext::new();
    let ccx_opt = resolve_ccx_optional();
    let work_dir =
        std::env::temp_dir().join(format!("hainbuch_contact_lab_{}", std::process::id()));

    let (na, ta) = make_structured_tet4_box([0.0, 0.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
    let (nb, tb) = make_structured_tet4_box([0.0, 20.0, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
    let fix_a: Vec<usize> = na
        .iter()
        .enumerate()
        .filter(|(_, p)| p[1] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let top_b: Vec<usize> = nb
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[1] - 40.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let mk_body = |name: &str, nodes: Vec<[f64; 3]>, tets: Vec<[usize; 4]>| ContactBodyMesh {
        name: name.into(),
        nodes_mm: nodes,
        tets,
        youngs_modulus_mpa: 210_000.0,
        poissons_ratio: 0.30,
        yield_strength_mpa: 650.0,
    };

    // --- REGIME A: Gap Separation (Zero Normal & Tangential Force, Zero Artificial Tension) ---
    let b_rollers: Vec<(usize, usize)> = (0..nb.len()).flat_map(|i| [(i, 0), (i, 2)]).collect();
    let loads_sep: Vec<(usize, [f64; 3])> = top_b
        .iter()
        .map(|&i| (i, [0.0, 2_000.0 / (top_b.len() as f64), 0.0]))
        .collect();
    let sep_2 = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: mk_body("A", na.clone(), ta.clone()),
        body_b: mk_body("B", nb.clone(), tb.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: b_rollers,
        nodal_forces_b_n: loads_sep.clone(),
    })
    .expect("2-body tension separation");
    assert_eq!(sep_2.active_contact_pairs, 0);
    assert_eq!(sep_2.open_contact_pairs, sep_2.total_candidate_pairs);
    assert!(sep_2.transmitted_normal_force_n.abs() < 1e-9);
    assert!(sep_2.transmitted_tangential_force_n.abs() < 1e-9);
    assert!(sep_2.max_tension_contact_force_n == 0.0);

    let sep_n = solve_nbody_contact_fem(&NBodyContactInput {
        bodies: vec![
            mk_body("A", na.clone(), ta.clone()),
            mk_body("B", nb.clone(), tb.clone()),
        ],
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_tolerance_mm: 0.1,
        fixed_body_index: 0,
        fixed_nodes: fix_a.clone(),
        fixed_dofs: (0..nb.len()).flat_map(|i| [(1, i, 0), (1, i, 2)]).collect(),
        loaded_body_index: 1,
        nodal_forces_n: loads_sep,
        bolt_pretension_n: 0.0,
    })
    .expect("N-body tension separation");
    assert_eq!(sep_n.total_active_pairs, 0);
    assert_eq!(sep_n.total_open_pairs, sep_n.total_candidate_pairs);
    assert!(sep_n.total_transmitted_normal_force_n.abs() < 1e-9);
    assert!(sep_n.total_transmitted_tangential_force_n.abs() < 1e-9);

    // Explicit physical air gap > contact_tolerance_mm (0.5 mm > 0.1 mm) -> rejected fail-closed!
    let (nb_gap, tb_gap) =
        make_structured_tet4_box([0.0, 20.5, 0.0], [20.0, 20.0, 20.0], [2, 2, 2]);
    let gap_err = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: mk_body("A", na.clone(), ta.clone()),
        body_b: mk_body("B_gap", nb_gap.clone(), tb_gap.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n: top_b
            .iter()
            .map(|&i| (i, [0.0, -5_000.0 / (top_b.len() as f64), 0.0]))
            .collect(),
    })
    .expect_err("0.5 mm air gap > 0.1 mm tolerance MUST fail closed");
    assert!(gap_err.contains("No mating contact node pairs"));

    // Positive air gap WITHIN search tolerance (0.5 mm gap, 1.0 mm tol) under gentle tension:
    // candidate pairs exist with g0 = +0.5 mm > 0, and Signorini unilateral condition guarantees
    // ZERO active pairs and ZERO artificial tensile force across the open gap!
    let open_gap_res = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: mk_body("A", na.clone(), ta.clone()),
        body_b: mk_body("B_gap", nb_gap, tb_gap),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 1.0,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: (0..nb.len()).flat_map(|i| [(i, 0), (i, 2)]).collect(),
        nodal_forces_b_n: top_b
            .iter()
            .map(|&i| (i, [0.0, 500.0 / (top_b.len() as f64), 0.0]))
            .collect(),
    })
    .expect("open positive gap within tolerance");
    assert!(open_gap_res.total_candidate_pairs > 0);
    assert_eq!(open_gap_res.active_contact_pairs, 0);
    assert_eq!(
        open_gap_res.open_contact_pairs,
        open_gap_res.total_candidate_pairs
    );
    assert_eq!(open_gap_res.transmitted_normal_force_n, 0.0);
    assert_eq!(open_gap_res.transmitted_tangential_force_n, 0.0);
    assert_eq!(open_gap_res.max_tension_contact_force_n, 0.0);

    // --- REGIME B: Stick vs Coulomb Slip (Proving Baseline +40.8% 2-Body Slip Bug Is Fixed!) ---
    let loads_stick: Vec<(usize, [f64; 3])> = top_b
        .iter()
        .map(|&i| {
            (
                i,
                [
                    1_500.0 / (top_b.len() as f64),
                    -10_000.0 / (top_b.len() as f64),
                    0.0,
                ],
            )
        })
        .collect();
    let stick_2 = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: mk_body("A", na.clone(), ta.clone()),
        body_b: mk_body("B", nb.clone(), tb.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n: loads_stick.clone(),
    })
    .expect("2-body stick");
    assert!(stick_2.converged);
    assert_eq!(stick_2.sliding_contact_pairs, 0);
    assert!((stick_2.transmitted_normal_force_n - 10_000.0).abs() < 10.0);
    assert!((stick_2.transmitted_tangential_force_n - 1_500.0).abs() < 10.0);
    assert!((stick_2.mean_contact_pressure_mpa - 25.0).abs() < 0.05);
    assert!(stick_2.equilibrium_error_rel < 1e-4);
    assert!(stick_2.verify_numerical_invariants().is_ok());

    // Slip: Fn = 10,000 N, mu = 0.20 (Coulomb limit = 2,000 N), Fx = 4,000 N > 2,000 N!
    // Baseline ee82eff produced Ft = 2,815.6 N (+40.8% Coulomb violation!). Fixed solver MUST cap |Ft| <= 2,000 N!
    let loads_slip: Vec<(usize, [f64; 3])> = top_b
        .iter()
        .map(|&i| {
            (
                i,
                [
                    4_000.0 / (top_b.len() as f64),
                    -10_000.0 / (top_b.len() as f64),
                    0.0,
                ],
            )
        })
        .collect();
    let slip_2 = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: mk_body("A", na.clone(), ta.clone()),
        body_b: mk_body("B", nb.clone(), tb.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.20 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n: loads_slip.clone(),
    })
    .expect("2-body slip");
    let slip_n = solve_nbody_contact_fem(&NBodyContactInput {
        bodies: vec![
            mk_body("A", na.clone(), ta.clone()),
            mk_body("B", nb.clone(), tb.clone()),
        ],
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.20 },
        contact_tolerance_mm: 0.1,
        fixed_body_index: 0,
        fixed_nodes: fix_a.clone(),
        fixed_dofs: vec![],
        loaded_body_index: 1,
        nodal_forces_n: loads_slip,
        bolt_pretension_n: 0.0,
    })
    .expect("N-body slip");
    assert!(slip_2.sliding_contact_pairs > 0);
    assert!(slip_n.total_sliding_pairs > 0);
    let cap_2 = 0.20 * slip_2.transmitted_normal_force_n;
    let cap_n = 0.20 * slip_n.total_transmitted_normal_force_n;
    assert!(
        slip_2.transmitted_tangential_force_n <= cap_2 + 1.0,
        "2-body Coulomb slip violation! Ft={:.2} > mu*Fn={cap_2:.2}",
        slip_2.transmitted_tangential_force_n
    );
    assert!(
        slip_n.total_transmitted_tangential_force_n <= cap_n + 1.0,
        "N-body Coulomb slip violation! Ft={:.2} > mu*Fn={cap_n:.2}",
        slip_n.total_transmitted_tangential_force_n
    );
    assert!(slip_2.max_coulomb_violation_n < 1.0);
    assert!(slip_n.max_coulomb_violation_n < 1.0);
    // Physical equilibrium MUST fail for unconstrained runaway slip (so it cannot pass static release!)
    assert!(slip_2.verify_numerical_invariants().is_err());
    assert!(slip_n.verify_numerical_invariants().is_err());

    // Partial micro-slip IN static equilibrium (Fx = 2,350 N < mu*Fn = 2,500 N with overturning moment)
    let loads_micro: Vec<(usize, [f64; 3])> = top_b
        .iter()
        .map(|&i| {
            (
                i,
                [
                    2_350.0 / (top_b.len() as f64),
                    -10_000.0 / (top_b.len() as f64),
                    0.0,
                ],
            )
        })
        .collect();
    let micro_2 = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: mk_body("A", na.clone(), ta.clone()),
        body_b: mk_body("B", nb.clone(), tb.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n: loads_micro,
    })
    .expect("partial micro-slip");
    assert!(micro_2.converged);
    assert!(micro_2.sliding_contact_pairs > 0);
    assert!(
        micro_2.transmitted_tangential_force_n <= 0.25 * micro_2.transmitted_normal_force_n + 1.0
    );
    assert!(
        micro_2.verify_numerical_invariants().is_ok(),
        "Static partial micro-slip in equilibrium MUST pass Pillar 2: {:?}",
        micro_2.verify_numerical_invariants()
    );

    eprintln!(
        "[CONTACT SLIP FIX] 2-body(mu=0.20,Fx=4000): Fn={:.1} Ft={:.1} (cap {cap_2:.1}, viol={:.3} N, eq={:.3}) | N-body: Fn={:.1} Ft={:.1} (cap {cap_n:.1}) | Micro-slip(Fx=2350): slp={} eq={:.2e}",
        slip_2.transmitted_normal_force_n,
        slip_2.transmitted_tangential_force_n,
        slip_2.max_coulomb_violation_n,
        slip_2.equilibrium_error_rel,
        slip_n.total_transmitted_normal_force_n,
        slip_n.total_transmitted_tangential_force_n,
        micro_2.sliding_contact_pairs,
        micro_2.equilibrium_error_rel
    );

    // --- REGIME C: Contact Unloading (Bolt Preload 8,000 N -> +4,000 N Partial Unload -> +10,000 N Separation) ---
    let preload_only = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: mk_body("A", na.clone(), ta.clone()),
        body_b: mk_body("B", nb.clone(), tb.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 8_000.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n: vec![],
    })
    .expect("preload only");
    let partial_unload = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: mk_body("A", na.clone(), ta.clone()),
        body_b: mk_body("B", nb.clone(), tb.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 8_000.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: vec![],
        nodal_forces_b_n: top_b
            .iter()
            .map(|&i| (i, [0.0, 4_000.0 / (top_b.len() as f64), 0.0]))
            .collect(),
    })
    .expect("partial unload");
    let full_liftoff = solve_multibody_contact_fem(&MultiBodyContactInput {
        body_a: mk_body("A", na.clone(), ta.clone()),
        body_b: mk_body("B", nb.clone(), tb.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 8_000.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: (0..nb.len()).flat_map(|i| [(i, 0), (i, 2)]).collect(),
        nodal_forces_b_n: top_b
            .iter()
            .map(|&i| (i, [0.0, 10_000.0 / (top_b.len() as f64), 0.0]))
            .collect(),
    })
    .expect("full liftoff");
    assert!((preload_only.transmitted_normal_force_n - 8_000.0).abs() < 20.0);
    assert!((partial_unload.transmitted_normal_force_n - 4_000.0).abs() < 20.0);
    assert!(
        partial_unload.mean_contact_pressure_mpa < preload_only.mean_contact_pressure_mpa * 0.55
    );
    assert!(partial_unload.verify_numerical_invariants().is_ok());
    assert_eq!(full_liftoff.active_contact_pairs, 0);
    assert!(full_liftoff.transmitted_normal_force_n.abs() < 1e-9);
    eprintln!(
        "[CONTACT UNLOADING] Preload(8000N): Fn={:.1} p={:.2} MPa | +4000N pull: Fn={:.1} p={:.2} MPa | +10000N liftoff: act={} Fn={:.3}",
        preload_only.transmitted_normal_force_n,
        preload_only.mean_contact_pressure_mpa,
        partial_unload.transmitted_normal_force_n,
        partial_unload.mean_contact_pressure_mpa,
        full_liftoff.active_contact_pairs,
        full_liftoff.transmitted_normal_force_n
    );

    // --- Same-Mesh Live CalculiX `ccx_2.23` (`*CONTACT PAIR`, `*SURFACE INTERACTION`, `*FRICTION`) ---
    if let Some(ref ccx_bin) = ccx_opt {
        let off_b = na.len();
        let off_e = ta.len();
        let mut inp = String::new();
        let _ = writeln!(inp, "*NODE, NSET=NALL");
        for (i, p) in na.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {:.11e}, {:.11e}, {:.11e}",
                i + 1,
                p[0],
                p[1],
                p[2]
            );
        }
        for (i, p) in nb.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {:.11e}, {:.11e}, {:.11e}",
                off_b + i + 1,
                p[0],
                p[1],
                p[2]
            );
        }
        let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=EA");
        for (e, t) in ta.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {}, {}, {}, {}",
                e + 1,
                t[0] + 1,
                t[1] + 1,
                t[2] + 1,
                t[3] + 1
            );
        }
        let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=EB");
        for (e, t) in tb.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {}, {}, {}, {}",
                off_e + e + 1,
                off_b + t[0] + 1,
                off_b + t[1] + 1,
                off_b + t[2] + 1,
                off_b + t[3] + 1
            );
        }
        let _ = writeln!(inp, "*ELSET, ELSET=EALL\nEA, EB");
        let c3d4_faces = [
            ([0, 1, 2], "S1"),
            ([0, 3, 1], "S2"),
            ([1, 3, 2], "S3"),
            ([2, 3, 0], "S4"),
        ];
        let _ = writeln!(inp, "*SURFACE, NAME=SURF_A, TYPE=ELEMENT");
        for (e, t) in ta.iter().enumerate() {
            for (loc, sname) in c3d4_faces {
                if loc.iter().all(|&k| (na[t[k]][1] - 20.0).abs() < 1e-6) {
                    let _ = writeln!(inp, "{}, {sname}", e + 1);
                }
            }
        }
        let _ = writeln!(inp, "*SURFACE, NAME=SURF_B, TYPE=ELEMENT");
        for (e, t) in tb.iter().enumerate() {
            for (loc, sname) in c3d4_faces {
                if loc.iter().all(|&k| (nb[t[k]][1] - 20.0).abs() < 1e-6) {
                    let _ = writeln!(inp, "{}, {sname}", off_e + e + 1);
                }
            }
        }
        let _ = writeln!(inp, "*NSET, NSET=NFIX");
        for &nid in &fix_a {
            let _ = writeln!(inp, "{}", nid + 1);
        }
        let _ = writeln!(
            inp,
            "*MATERIAL, NAME=STEEL\n*ELASTIC\n2.100000e5, 0.30\n*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL"
        );
        let _ = writeln!(
            inp,
            "*SURFACE INTERACTION, NAME=INT1\n*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR\n1.0e7\n*FRICTION\n0.25, 5.0e6"
        );
        let _ = writeln!(
            inp,
            "*CONTACT PAIR, INTERACTION=INT1, TYPE=SURFACE TO SURFACE\nSURF_B, SURF_A"
        );
        let _ = writeln!(inp, "*BOUNDARY\nNFIX, 1, 3");
        let _ = writeln!(inp, "*STEP\n*STATIC\n0.5, 1.0\n*CLOAD");
        for &(nid, f) in &loads_stick {
            let _ = writeln!(inp, "{}, 1, {:.11e}", off_b + nid + 1, f[0]);
            let _ = writeln!(inp, "{}, 2, {:.11e}", off_b + nid + 1, f[1]);
        }
        let _ = writeln!(
            inp,
            "*NODE PRINT, NSET=NALL\nU\n*NODE PRINT, NSET=NFIX\nRF\n*EL PRINT, ELSET=EALL\nS\n*END STEP"
        );
        let dat = run_raw_ccx(ccx_bin, &work_dir, "lab_contact_stick", &inp);
        let ccx_u = parse_ccx_displacements(&dat);
        let ccx_vm = parse_ccx_stresses_vm(&dat);
        let ccx_rf = parse_ccx_reactions(&dat);
        let ccx_max_u = ccx_u
            .values()
            .map(|u| (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt())
            .fold(0.0_f64, f64::max);
        let ccx_max_vm = ccx_vm.iter().copied().fold(0.0_f64, f64::max);
        let fn_diff_pct =
            (stick_2.transmitted_normal_force_n - ccx_rf[1]).abs() / ccx_rf[1] * 100.0;
        let ft_diff_pct =
            (stick_2.transmitted_tangential_force_n - (-ccx_rf[0])).abs() / (-ccx_rf[0]) * 100.0;
        let u_diff_pct = (stick_2.max_displacement_mm - ccx_max_u).abs() / ccx_max_u * 100.0;
        let vm_diff_pct = (stick_2.max_von_mises_mpa - ccx_max_vm).abs() / ccx_max_vm * 100.0;
        assert!(fn_diff_pct < 0.1, "Contact Fn diff {fn_diff_pct:.3}%");
        assert!(ft_diff_pct < 0.5, "Contact Ft diff {ft_diff_pct:.3}%");
        assert!(
            u_diff_pct < 1.5,
            "Contact u diff {u_diff_pct:.3}% (NTS regularized eps_t=1e-4 mm vs CCX S2S)"
        );
        assert!(vm_diff_pct < 1.0, "Contact vm diff {vm_diff_pct:.3}%");
        eprintln!(
            "[CONTACT STICK vs CCX] HB: Fn={:.1} Ft={:.1} u={:.6} vm={:.3} | CCX: RF=({:.1}, {:.1}) u={ccx_max_u:.6} vm={ccx_max_vm:.3} | diff=({fn_diff_pct:.3}%, {ft_diff_pct:.3}%, {u_diff_pct:.3}%, {vm_diff_pct:.3}%)",
            stick_2.transmitted_normal_force_n,
            stick_2.transmitted_tangential_force_n,
            stick_2.max_displacement_mm,
            stick_2.max_von_mises_mpa,
            -ccx_rf[0],
            ccx_rf[1]
        );
    }

    // --- Realistic Hainbuch Bolted Clamping Flange + Mating Chuck Adapter (2-Body & 3-Body E2E) ---
    let (doc_flange_a, build_flange_a) = build_annular_clamping_flange(
        "Hainbuch_Spannflansch_DN110_A",
        110.0,
        52.0,
        25.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let (_doc_flange_b, build_flange_b) = build_annular_clamping_flange(
        "Hainbuch_Spannadapter_DN110_B",
        110.0,
        52.0,
        25.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let solid_flange_b = build_flange_b.solid.as_ref().expect("solid_flange_b");
    let flange_snap_2 = MultiBodyContactSnapshot::capture_for_document_and_mates(
        &doc_flange_a,
        &build_flange_a,
        identity_transform_4x4(),
        &[ContactBodyInput {
            name: "Hainbuch_Spannadapter_DN110_B",
            solid: solid_flange_b,
            mesh: &build_flange_b.mesh,
            mass_props: &build_flange_b.mass_props,
            material: MaterialKind::AlloySteel42CrMo4,
            world_transform_4x4: translation_transform_4x4([0.0, 25.0, 0.0]),
            explicit_provenance: None,
        }],
    )
    .expect("capture Hainbuch bolted flange snapshot");
    assert_eq!(
        flange_snap_2.aggregate_provenance_trust(),
        MeshProvenanceTrust::AuthoritativeCoupled
    );
    // Annular area = pi*(55^2 - 26^2) = 7,379.6 mm^2; bolt preload = 25,000 N + axial load = -15,000 N
    // => Fn_total = 40,000 N, cutting shear Fx = 4,000 N (< mu*Fn = 0.20*40,000 = 8,000 N -> stick!)
    let mut flange_cfg = MultiBodyContactFemConfig::from_fem_config(
        FemConfig {
            grid_resolution: 4,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [4_000.0, -15_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        },
        ContactMode::FrictionalCompressionOnly { friction_mu: 0.20 },
        [0.0, 1.0, 0.0],
        1.0,
        25_000.0,
    );
    flange_cfg.contact_area_mm2 = std::f64::consts::PI * (55.0_f64.powi(2) - 26.0_f64.powi(2));

    let flange_res = run_multibody_contact_on_snapshot(&flange_snap_2, &flange_cfg, &ctx)
        .expect("Hainbuch bolted flange contact solve");
    assert!(flange_res.converged);
    assert!(flange_res.verify_integrity());
    assert!(
        flange_res.verify_numerical_invariants().is_ok(),
        "Hainbuch bolted flange Pillar 2 failed: {:?}",
        flange_res.verify_numerical_invariants()
    );
    assert!(
        (flange_res.transmitted_normal_force_n - 40_000.0).abs() / 40_000.0 < 0.02,
        "Flange Fn={:.1} vs expected 40,000 N",
        flange_res.transmitted_normal_force_n
    );
    assert!(
        (flange_res.transmitted_tangential_force_n - 4_000.0).abs() / 4_000.0 < 0.03,
        "Flange Ft={:.1} vs expected 4,000 N",
        flange_res.transmitted_tangential_force_n
    );
    assert_eq!(flange_res.max_tension_contact_force_n, 0.0);
    assert!(flange_res.max_coulomb_violation_n < 1e-3);

    // Attach to EvidenceGraph + HMAC-signed strict release policy!
    let mut g_flange =
        EngineeringEvidenceGraph::build(&doc_flange_a, &build_flange_a, &friendly_scenario());
    g_flange
        .attach_multibody_contact_fem_evidence(
            &doc_flange_a,
            &build_flange_a,
            &flange_snap_2,
            &flange_res,
            &flange_cfg,
            Some(100.0),
            Some(1.5),
        )
        .expect("attach Hainbuch flange contact evidence");
    let hmac_key = b"hainbuch-qa-contact-key-2026";
    g_flange
        .sign_certificate_hmac("QA-CONTACT-2026", hmac_key)
        .expect("sign contact hmac");
    let mut pol = release_grade_policy();
    pol.require_verified_contact_fem = true;
    pol.require_signed_certificate = true;
    pol.forbid_voxel_fem_fallback = true;
    let dec = g_flange.evaluate_release_with_key(&pol, Some(hmac_key));
    assert!(
        dec.release_allowed,
        "Hainbuch bolted flange contact EvidenceGraph MUST pass signed release: {:?}",
        dec.policy_report.violations
    );
    assert_eq!(
        g_flange.nodes.get(NODE_CONTACT_FEM).map(|n| n.validation),
        Some(ValidationLevel::NumericalSimulation)
    );
    eprintln!(
        "[HAINBUCH BOLTED FLANGE E2E] Fn={:.1} N (preload 25k + ext 15k) Ft={:.1} N p_mean={:.2}/p_max={:.2} MPa act/slp/open={}/{}/{} eq={:.2e} release={}",
        flange_res.transmitted_normal_force_n,
        flange_res.transmitted_tangential_force_n,
        flange_res.mean_contact_pressure_mpa,
        flange_res.max_contact_pressure_mpa,
        flange_res.active_contact_pairs,
        flange_res.sliding_contact_pairs,
        flange_res.open_contact_pairs,
        flange_res.equilibrium_error_rel,
        dec.release_allowed
    );

    // 3-Body N-Body Stack (Flange A + Adapter B + Clamping Ring C) via `run_nbody_contact_on_snapshot`
    let flange_snap_3 = MultiBodyContactSnapshot::capture_for_document_and_mates(
        &doc_flange_a,
        &build_flange_a,
        identity_transform_4x4(),
        &[
            ContactBodyInput {
                name: "Adapter_B",
                solid: solid_flange_b,
                mesh: &build_flange_b.mesh,
                mass_props: &build_flange_b.mass_props,
                material: MaterialKind::AlloySteel42CrMo4,
                world_transform_4x4: translation_transform_4x4([0.0, 25.0, 0.0]),
                explicit_provenance: None,
            },
            ContactBodyInput {
                name: "ClampRing_C",
                solid: solid_flange_b,
                mesh: &build_flange_b.mesh,
                mass_props: &build_flange_b.mass_props,
                material: MaterialKind::AlloySteel42CrMo4,
                world_transform_4x4: translation_transform_4x4([0.0, 50.0, 0.0]),
                explicit_provenance: None,
            },
        ],
    )
    .expect("capture 3-body flange stack");
    let mut cfg_3 = flange_cfg.clone();
    cfg_3.fixed_body_index = 0;
    cfg_3.loaded_body_index = 2;
    cfg_3.bolt_pretension_n = 15_000.0;
    cfg_3.base.force_n = [2_000.0, -10_000.0, 0.0];
    let nbody_res =
        run_nbody_contact_on_snapshot(&flange_snap_3, &cfg_3, &ctx).expect("3-body nbody contact");
    assert!(nbody_res.converged);
    assert_eq!(nbody_res.body_count, 3);
    assert_eq!(nbody_res.interface_count, 2);
    assert!(nbody_res.verify_integrity());
    assert!(
        nbody_res.verify_numerical_invariants().is_ok(),
        "3-body stack Pillar 2 failed: {:?}",
        nbody_res.verify_numerical_invariants()
    );
    let mut g_nbody =
        EngineeringEvidenceGraph::build(&doc_flange_a, &build_flange_a, &friendly_scenario());
    g_nbody
        .attach_nbody_contact_fem_evidence(
            &doc_flange_a,
            &build_flange_a,
            &flange_snap_3,
            &nbody_res,
            &cfg_3,
            Some(1.5),
        )
        .expect("attach 3-body nbody contact");
    g_nbody
        .sign_certificate_hmac("QA-NBODY-2026", hmac_key)
        .expect("sign nbody hmac");
    assert!(
        g_nbody
            .evaluate_release_with_key(&pol, Some(hmac_key))
            .release_allowed
    );

    let _ = std::fs::remove_dir_all(&work_dir);
}

#[test]
fn test_04_nlgeom_honest_live_ccx_audit_and_evidence_e2e() {
    let ctx = JobContext::new();
    let ccx_opt = resolve_ccx_optional();
    let work_dir = std::env::temp_dir().join(format!("hainbuch_nlgeom_lab_{}", std::process::id()));

    // 1. Honest Side-by-Side Audit vs Same-Mesh Live `ccx_2.23` (`*STATIC, NLGEOM`, `*ELASTIC`)
    // Across 5 distinct large-deformation regimes:
    //   (a) Cantilever Moderate (F=-150 N)
    //   (b) Cantilever Large Rotation (F=-600 N, w/L=22.8%)
    //   (c) Cantilever Very Large Rotation (F=-1500 N, w/L=48.0%)
    //   (d) Strong Clamped-Clamped Membrane (w=3.1*t, stiffening=1.35x)
    //   (e) 3D Combined Biaxial Bending + Torsion (u=23.35 mm)
    let e_mpa = 20_000.0;
    let nu = 0.30;

    let run_nl_case = |label: &str,
                       stem: &str,
                       nodes: Vec<[f64; 3]>,
                       tets: Vec<[usize; 4]>,
                       fixed_nodes: Vec<usize>,
                       nodal_forces: Vec<(usize, [f64; 3])>,
                       steps: usize| {
        let hb = solve_nlgeom_fem(&NlgeomInput {
            nodes_mm: nodes.clone(),
            tets: tets.clone(),
            youngs_modulus_mpa: e_mpa,
            poissons_ratio: nu,
            fixed_nodes: fixed_nodes.clone(),
            fixed_dofs: vec![],
            nodal_forces_n: nodal_forces.clone(),
            num_load_steps: steps,
        })
        .expect(label);
        assert!(hb.converged, "{label} did not converge");
        assert!(
            hb.verify_numerical_invariants().is_ok(),
            "{label} failed Pillar 2: {:?}",
            hb.verify_numerical_invariants()
        );
        assert!(
            hb.equilibrium_error_rel < 1e-5,
            "{label} eq={:.3e}",
            hb.equilibrium_error_rel
        );
        assert!(hb.min_det_f > 0.85, "{label} min_det_f={:.4}", hb.min_det_f);
        assert!(hb.strain_energy_mj > 0.0);

        if let Some(ref ccx_bin) = ccx_opt {
            let mut inp = String::new();
            write_c3d4_mesh(&mut inp, &nodes, &tets);
            let _ = writeln!(
                inp,
                "*MATERIAL, NAME=MAT1\n*ELASTIC\n{e_mpa:.6e}, {nu:.6}\n*SOLID SECTION, ELSET=EALL, MATERIAL=MAT1\n*BOUNDARY"
            );
            for &nid in &fixed_nodes {
                let _ = writeln!(inp, "{}, 1, 3", nid + 1);
            }
            let _ = writeln!(inp, "*STEP, NLGEOM\n*STATIC\n0.1, 1.0\n*CLOAD");
            for &(nid, f) in &nodal_forces {
                if f[0].abs() > 0.0 {
                    let _ = writeln!(inp, "{}, 1, {:.11e}", nid + 1, f[0]);
                }
                if f[1].abs() > 0.0 {
                    let _ = writeln!(inp, "{}, 2, {:.11e}", nid + 1, f[1]);
                }
                if f[2].abs() > 0.0 {
                    let _ = writeln!(inp, "{}, 3, {:.11e}", nid + 1, f[2]);
                }
            }
            let _ = writeln!(
                inp,
                "*NODE PRINT, NSET=NALL\nU\n*EL PRINT, ELSET=EALL\nS\n*END STEP"
            );
            let dat = run_raw_ccx(ccx_bin, &work_dir, stem, &inp);
            let ccx_u = parse_ccx_displacements(&dat);
            let ccx_vm = parse_ccx_stresses_vm(&dat);
            let ccx_max_u = ccx_u
                .values()
                .map(|u| (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt())
                .fold(0.0_f64, f64::max);
            let ccx_max_vm = ccx_vm.iter().copied().fold(0.0_f64, f64::max);
            let max_diff = hb
                .displacements_mm
                .iter()
                .enumerate()
                .map(|(i, u)| {
                    let c = ccx_u[&i];
                    ((u[0] - c[0]).powi(2) + (u[1] - c[1]).powi(2) + (u[2] - c[2]).powi(2)).sqrt()
                })
                .fold(0.0_f64, f64::max);
            let diff_u_pct = max_diff / ccx_max_u * 100.0;
            let diff_vm_pct = (hb.max_cauchy_von_mises_mpa - ccx_max_vm).abs() / ccx_max_vm * 100.0;
            assert!(
                diff_u_pct < 0.01,
                "{label}: max_nodal_diff vs CCX *STATIC,NLGEOM = {diff_u_pct:.5}% >= 0.01%"
            );
            assert!(
                diff_vm_pct < 0.01,
                "{label}: Cauchy von Mises diff vs CCX = {diff_vm_pct:.5}% >= 0.01%"
            );
            eprintln!(
                "[NLGEOM vs CCX {label}] u_lin={:.4} HB_u={:.6} CCX_u={ccx_max_u:.6} (stiff={:.4}x) | HB_vm={:.3} CCX_vm={ccx_max_vm:.3} | max_diff={max_diff:.2e} mm ({diff_u_pct:.5}%) | min_detF={:.4} eq={:.2e}",
                hb.linear_max_displacement_mm,
                hb.max_displacement_mm,
                hb.geometric_stiffening_ratio,
                hb.max_cauchy_von_mises_mpa,
                hb.min_det_f,
                hb.equilibrium_error_rel
            );
        }
        hb
    };

    // Cases (a), (b), (c): Cantilever 100x4x10 mm
    let (cn, ct) = make_structured_tet4_box([0.0, 0.0, 0.0], [100.0, 4.0, 10.0], [10, 1, 1]);
    let c_fix: Vec<usize> = cn
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let c_tip: Vec<usize> = cn
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    for (lbl, stem, fy, steps) in [
        ("Cantilever-Mod(-150N)", "lab_nl_c150", -150.0, 6),
        ("Cantilever-Large(-600N)", "lab_nl_c600", -600.0, 10),
        ("Cantilever-48pct(-1500N)", "lab_nl_c1500", -1_500.0, 14),
    ] {
        let forces: Vec<(usize, [f64; 3])> = c_tip
            .iter()
            .map(|&i| (i, [0.0, fy / (c_tip.len() as f64), 0.0]))
            .collect();
        let hb = run_nl_case(
            lbl,
            stem,
            cn.clone(),
            ct.clone(),
            c_fix.clone(),
            forces,
            steps,
        );
        assert!(hb.geometric_stiffening_ratio > 1.0);
    }

    // Case (d): Strong Clamped-Clamped Membrane (100x2x10 mm, F=-4,000 N -> w = 6.19 mm = 3.1*t!)
    let (mn, mt) = make_structured_tet4_box([0.0, 0.0, 0.0], [100.0, 2.0, 10.0], [12, 1, 1]);
    let m_fix: Vec<usize> = mn
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6 || (p[0] - 100.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let m_mid: Vec<usize> = mn
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 50.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let m_forces: Vec<(usize, [f64; 3])> = m_mid
        .iter()
        .map(|&i| (i, [0.0, -4_000.0 / (m_mid.len() as f64), 0.0]))
        .collect();
    let hb_mem = run_nl_case("Membrane-3.1t", "lab_nl_mem", mn, mt, m_fix, m_forces, 12);
    assert!(
        hb_mem.geometric_stiffening_ratio > 1.30,
        "Expected strong membrane stiffening > 1.30x, got {:.4}x",
        hb_mem.geometric_stiffening_ratio
    );

    // Case (e): 3D Combined Biaxial Bending + Torsion (100x4x8 mm)
    let (tn, tt) = make_structured_tet4_box([0.0, 0.0, 0.0], [100.0, 4.0, 8.0], [10, 1, 1]);
    let t_fix: Vec<usize> = tn
        .iter()
        .enumerate()
        .filter(|(_, p)| p[0] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let t_tip: Vec<usize> = tn
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let t_forces: Vec<(usize, [f64; 3])> = t_tip
        .iter()
        .map(|&nid| {
            let p = tn[nid];
            let fy = if p[2] > 4.0 { -250.0 } else { -50.0 };
            let fz = if p[1] > 2.0 { 120.0 } else { -60.0 };
            (nid, [0.0, fy, fz])
        })
        .collect();
    let _ = run_nl_case("3D-BendTwist", "lab_nl_3d", tn, tt, t_fix, t_forces, 12);

    // 2. Document-Bound B-Rep Snapshot -> EvidenceGraph -> HMAC-Signed Release Gate E2E
    let (doc, build) = build_box_part(
        "NLGEOM_FlexBeam",
        10.0,
        10.0,
        80.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let nl_cfg = NlgeomFemConfig::from_fem_config(
        FemConfig {
            grid_resolution: 4,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [300.0, 0.0, 0.0], // transverse bending on 80 mm cantilever
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        },
        4,
    );
    let nl_res =
        run_nlgeom_analysis_for_document(&doc, &build, &nl_cfg, &ctx).expect("doc-bound nlgeom");
    assert!(nl_res.converged);
    assert!(nl_res.verify_integrity());
    assert!(nl_res.verify_numerical_invariants().is_ok());
    assert!(nl_res.min_det_f >= 0.25);

    let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &friendly_scenario());
    graph
        .attach_nlgeom_fem_evidence(&doc, &build, &nl_res, &nl_cfg, 1.5)
        .expect("attach nlgeom evidence");
    let hmac_key = b"hainbuch-qa-nlgeom-key-2026";
    graph
        .sign_certificate_hmac("QA-NLGEOM-2026", hmac_key)
        .expect("sign nlgeom hmac");
    let mut pol = release_grade_policy();
    pol.require_verified_nlgeom_fem = true;
    pol.require_signed_certificate = true;
    pol.forbid_voxel_fem_fallback = true;
    let dec = graph.evaluate_release_with_key(&pol, Some(hmac_key));
    assert!(
        dec.release_allowed,
        "Bound NLGEOM EvidenceGraph MUST pass signed release: {:?}",
        dec.policy_report.violations
    );
    let nl_node = graph.nodes.get(NODE_NLGEOM_FEM).expect("nlgeom node");
    assert_eq!(nl_node.validation, ValidationLevel::NumericalSimulation);
    assert!(
        nl_node
            .assumptions
            .iter()
            .any(|a| a.id == "ASM-NLGEOM-SVK-DEADLOAD"),
        "NLGEOM evidence node must explicitly document SVK/dead-load assumptions"
    );

    let _ = std::fs::remove_dir_all(&work_dir);
}

/// Builds a strictly conformal `Tet4` mesh for Body B = `[0,20]x[10,16]x[0,20]` slider block
/// monolithically joined on `x=20` to an elastic axial flexure bar `[20,100]x[12,14]x[8,12]`
/// (`A = 8 mm^2`, `L = 80 mm`, analytical axial stiffness `k_bar = EA/L = 21,000 N/mm`).
/// All nodes at `x=20, y in [12,14], z in [8,12]` are shared 1:1 (zero hanging nodes, all det > 0).
fn make_flexure_restrained_slider_mesh() -> (Vec<[f64; 3]>, Vec<[usize; 4]>) {
    let xs_b = [0.0_f64, 10.0, 20.0];
    let ys_b = [10.0_f64, 12.0, 14.0, 16.0];
    let zs_b = [0.0_f64, 8.0, 12.0, 20.0];
    let (nx, ny, nz) = (xs_b.len() - 1, ys_b.len() - 1, zs_b.len() - 1);

    let mut nodes: Vec<[f64; 3]> = Vec::new();
    for &z in &zs_b {
        for &y in &ys_b {
            for &x in &xs_b {
                nodes.push([x, y, z]);
            }
        }
    }
    let idx_b = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;

    let push_hex_tets = |nodes: &[[f64; 3]],
                         tets: &mut Vec<[usize; 4]>,
                         n000: usize,
                         n100: usize,
                         n110: usize,
                         n010: usize,
                         n001: usize,
                         n101: usize,
                         n111: usize,
                         n011: usize| {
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
    };

    let mut tets: Vec<[usize; 4]> = Vec::new();
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                push_hex_tets(
                    &nodes,
                    &mut tets,
                    idx_b(i, j, k),
                    idx_b(i + 1, j, k),
                    idx_b(i + 1, j + 1, k),
                    idx_b(i, j + 1, k),
                    idx_b(i, j, k + 1),
                    idx_b(i + 1, j, k + 1),
                    idx_b(i + 1, j + 1, k + 1),
                    idx_b(i, j + 1, k + 1),
                );
            }
        }
    }

    // Flexure bar stations x = 20, 40, 60, 80, 100 along (y in [12,14], z in [8,12])
    let mut ring_prev = [
        idx_b(2, 1, 1),
        idx_b(2, 2, 1),
        idx_b(2, 1, 2),
        idx_b(2, 2, 2),
    ];
    for &x_bar in &[40.0_f64, 60.0, 80.0, 100.0] {
        let base_id = nodes.len();
        nodes.push([x_bar, 12.0, 8.0]);
        nodes.push([x_bar, 14.0, 8.0]);
        nodes.push([x_bar, 12.0, 12.0]);
        nodes.push([x_bar, 14.0, 12.0]);
        let ring_cur = [base_id, base_id + 1, base_id + 2, base_id + 3];
        push_hex_tets(
            &nodes,
            &mut tets,
            ring_prev[0],
            ring_cur[0],
            ring_cur[1],
            ring_prev[1],
            ring_prev[2],
            ring_cur[2],
            ring_cur[3],
            ring_prev[3],
        );
        ring_prev = ring_cur;
    }

    (nodes, tets)
}

type CcxMultiStepOutput = (Vec<BTreeMap<usize, [f64; 3]>>, Vec<[f64; 3]>);

/// Parses the step-end `(displacements, reactions)` blocks at integer step times `t = 1.0..=n_steps`
/// from a multi-step CalculiX `.dat` file (ignoring intermediate sub-increments like `t = 0.25`).
fn parse_ccx_multistep_dat(dat: &str, n_steps: usize) -> CcxMultiStepOutput {
    let mut disp_by_step: Vec<BTreeMap<usize, [f64; 3]>> = vec![BTreeMap::new(); n_steps];
    let mut rf_by_step: Vec<[f64; 3]> = vec![[0.0; 3]; n_steps];
    let mut mode = 0u8; // 0 = none, 1 = U, 2 = RF
    let mut cur_step: Option<usize> = None;

    let parse_step_index = |header: &str| -> Option<usize> {
        let t_str = header.split("and time").nth(1)?.trim();
        let t = t_str.parse::<f64>().ok()?;
        let rounded = t.round();
        if (t - rounded).abs() < 1e-4 && rounded >= 1.0 && (rounded as usize) <= n_steps {
            Some((rounded as usize) - 1)
        } else {
            None
        }
    };

    for line in dat.lines() {
        let trim = line.trim();
        if trim.starts_with("displacements (vx,vy,vz)") {
            cur_step = parse_step_index(trim);
            if let Some(si) = cur_step {
                disp_by_step[si].clear();
                mode = 1;
            } else {
                mode = 0;
            }
            continue;
        }
        if trim.starts_with("forces (fx,fy,fz)") {
            cur_step = parse_step_index(trim);
            if let Some(si) = cur_step {
                rf_by_step[si] = [0.0; 3];
                mode = 2;
            } else {
                mode = 0;
            }
            continue;
        }
        if mode == 0 || trim.is_empty() {
            continue;
        }
        let Some(si) = cur_step else {
            mode = 0;
            continue;
        };
        let parts: Vec<&str> = trim.split_whitespace().collect();
        if parts.len() == 4 {
            if let (Ok(nid), Ok(v0), Ok(v1), Ok(v2)) = (
                parts[0].parse::<usize>(),
                parts[1].parse::<f64>(),
                parts[2].parse::<f64>(),
                parts[3].parse::<f64>(),
            ) {
                if mode == 1 {
                    disp_by_step[si].insert(nid - 1, [v0, v1, v2]);
                } else if mode == 2 {
                    rf_by_step[si][0] += v0;
                    rf_by_step[si][1] += v1;
                    rf_by_step[si][2] += v2;
                }
            } else {
                mode = 0;
            }
        } else {
            mode = 0;
        }
    }
    (disp_by_step, rf_by_step)
}

#[test]
fn test_05_coulomb_975_boundary_sweep_unloading_and_live_ccx_audit() {
    let ccx_opt = resolve_ccx_optional();
    let work_dir =
        std::env::temp_dir().join(format!("hainbuch_contact_975_audit_{}", std::process::id()));
    let _ = std::fs::create_dir_all(&work_dir);

    let mk_steel = |name: &str, nodes: Vec<[f64; 3]>, tets: Vec<[usize; 4]>| ContactBodyMesh {
        name: name.into(),
        nodes_mm: nodes,
        tets,
        youngs_modulus_mpa: 210_000.0,
        poissons_ratio: 0.30,
        yield_strength_mpa: 650.0,
    };

    // =========================================================================
    // PART 1: Systematic 9-Point Tangential-to-Normal Load Ratio Sweep
    //   eta = Fx / (mu * Fn) in {0.50, 0.85, 0.92, 0.96, 0.98, 0.995, 1.00, 1.02, 1.10}
    // Comparing:
    //   (a) Monotonic Regularized 2-Body & N-Body (`0.975` threshold + ContactCoulombDiagnostics)
    //   (b) Exact Incremental Coulomb Return-Mapping 2-Body & N-Body (no 0.975 heuristic!)
    //   (c) Same-Mesh Live CalculiX `ccx_2.23` (`*CONTACT PAIR`, `*SURFACE INTERACTION`, `*FRICTION`)
    // =========================================================================
    let (na, ta) = make_structured_tet4_box([0.0, 0.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
    let (nb, tb) = make_structured_tet4_box([0.0, 10.0, 0.0], [20.0, 4.0, 20.0], [2, 1, 2]);
    let fix_a: Vec<usize> = na
        .iter()
        .enumerate()
        .filter(|(_, p)| p[1] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let top_b: Vec<usize> = nb
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[1] - 14.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let fn_total = 10_000.0_f64;
    let mu = 0.25_f64;
    let f_lim = mu * fn_total; // 2,500 N

    eprintln!(
        "\n=== [CONTACT 97.5% AUDIT] 9-POINT ETA SWEEP (2-Body & N-Body vs Live ccx_2.23) ==="
    );
    let mut rm_max_u_diff_vs_ccx_pct = 0.0_f64;
    let mut reg_max_u_diff_vs_ccx_pct = 0.0_f64;

    for &eta in &[0.50, 0.85, 0.92, 0.96, 0.98, 0.995, 1.00, 1.02, 1.10] {
        let fx = eta * f_lim;
        let loads: Vec<(usize, [f64; 3])> = top_b
            .iter()
            .map(|&i| {
                (
                    i,
                    [
                        fx / (top_b.len() as f64),
                        -fn_total / (top_b.len() as f64),
                        0.0,
                    ],
                )
            })
            .collect();

        let mb_input = MultiBodyContactInput {
            body_a: mk_steel("BaseA", na.clone(), ta.clone()),
            body_b: mk_steel("PadB", nb.clone(), tb.clone()),
            contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: mu },
            contact_normal_a_to_b: [0.0, 1.0, 0.0],
            contact_tolerance_mm: 0.1,
            contact_area_mm2: 400.0,
            bolt_pretension_n: 0.0,
            fixed_nodes_a: fix_a.clone(),
            fixed_dofs_a: vec![],
            fixed_dofs_b: vec![],
            nodal_forces_b_n: loads.clone(),
        };
        let nb_input = NBodyContactInput {
            bodies: vec![
                mk_steel("BaseA", na.clone(), ta.clone()),
                mk_steel("PadB", nb.clone(), tb.clone()),
            ],
            contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: mu },
            contact_tolerance_mm: 0.1,
            fixed_body_index: 0,
            fixed_nodes: fix_a.clone(),
            fixed_dofs: vec![],
            loaded_body_index: 1,
            nodal_forces_n: loads.clone(),
            bolt_pretension_n: 0.0,
        };

        let (r2, d2) =
            solve_multibody_contact_fem_with_diagnostics(&mb_input, 200.0).expect("2B reg diag");
        let (rn, dn) =
            solve_nbody_contact_fem_with_diagnostics(&nb_input, None, 200.0).expect("NB reg diag");

        // Structural diagnostic invariants on monotonic regularized solver
        assert_eq!(
            d2.stick_pairs + d2.near_slip_pairs + d2.sliding_pairs,
            d2.active_pairs
        );
        assert_eq!(
            dn.stick_pairs + dn.near_slip_pairs + dn.sliding_pairs,
            dn.active_pairs
        );
        assert_eq!(d2.sliding_pairs, r2.sliding_contact_pairs);
        assert_eq!(dn.sliding_pairs, rn.total_sliding_pairs);
        assert!(d2.max_coulomb_utilization <= 1.0 + 1e-12);
        assert!(dn.max_coulomb_utilization <= 1.0 + 1e-12);
        assert!(
            d2.assumption_caveats
                .iter()
                .any(|c| c.id == ASM_CONTACT_REGULARIZED_MONOTONIC),
            "Regularized monotonic 2B solver must emit ASM-CONTACT-REGULARIZED-MONOTONIC caveat"
        );
        assert!(
            dn.assumption_caveats
                .iter()
                .any(|c| c.id == ASM_CONTACT_REGULARIZED_MONOTONIC),
            "Regularized monotonic NB solver must emit ASM-CONTACT-REGULARIZED-MONOTONIC caveat"
        );
        assert_eq!(
            d2.formulation,
            ContactFrictionFormulation::RegularizedMonotonicReversible {
                eps_t_mm: 1e-4,
                near_slip_threshold: CONTACT_COULOMB_NEAR_SLIP_THRESHOLD,
                sliding_threshold: CONTACT_COULOMB_SLIDING_THRESHOLD,
            }
        );

        // Exact Incremental Return-Mapping 2-Body & N-Body (preload -> target shear)
        let rm_steps = vec![
            ContactLoadStep {
                label: "Preload".into(),
                nodal_forces_n: top_b
                    .iter()
                    .map(|&i| (i, [0.0, -fn_total / (top_b.len() as f64), 0.0]))
                    .collect(),
                bolt_pretension_n: 0.0,
            },
            ContactLoadStep {
                label: format!("Shear_eta_{eta:.3}"),
                nodal_forces_n: loads.clone(),
                bolt_pretension_n: 0.0,
            },
        ];
        let rm2 = solve_multibody_contact_fem_incremental(&mb_input, &rm_steps, 200.0)
            .expect("2B return-mapping");
        let rmn = solve_nbody_contact_fem_incremental(&nb_input, &rm_steps, 200.0)
            .expect("NB return-mapping");
        let rm2_s = &rm2.steps[1];
        let rmn_s = &rmn.steps[1];

        if eta <= 0.995 {
            assert!(r2.converged && rn.converged);
            assert!(rm2.all_steps_converged && rmn.all_steps_converged);
            assert!(rm2_s.result.verify_numerical_invariants().is_ok());
            assert!(rmn_s.result.verify_numerical_invariants().is_ok());
            assert!(
                (rm2_s.result.max_displacement_mm - rmn_s.result.max_displacement_mm).abs() < 1e-6,
                "2B and NB return-mapping must agree identically at eta={eta}"
            );
            if eta <= 0.85 {
                assert_eq!(d2.sliding_pairs, 0);
            }
            if eta <= 0.50 {
                assert!(
                    rm2_s.diagnostics.sliding_pairs <= 1,
                    "At eta=0.50, at most localized corner micro-slip expected"
                );
            }
            assert!(
                (rm2_s.result.transmitted_tangential_force_n - fx).abs() < 1.0,
                "Return-mapping equilibrium shear mismatch at eta={eta}"
            );
        } else {
            assert!(r2.transmitted_tangential_force_n <= f_lim + 1.0);
            assert!(rn.total_transmitted_tangential_force_n <= f_lim + 1.0);
            assert!(rm2_s.result.transmitted_tangential_force_n <= f_lim + 1.0);
        }

        // Cross-check eta <= 0.995 against live same-mesh CalculiX `ccx_2.23`
        let ccx_note = if let Some(ref ccx_bin) = ccx_opt {
            if eta <= 0.995 {
                let off_b = na.len();
                let off_e = ta.len();
                let mut inp = String::new();
                let _ = writeln!(inp, "*NODE, NSET=NALL");
                for (i, p) in na.iter().enumerate() {
                    let _ = writeln!(
                        inp,
                        "{}, {:.11e}, {:.11e}, {:.11e}",
                        i + 1,
                        p[0],
                        p[1],
                        p[2]
                    );
                }
                for (i, p) in nb.iter().enumerate() {
                    let _ = writeln!(
                        inp,
                        "{}, {:.11e}, {:.11e}, {:.11e}",
                        off_b + i + 1,
                        p[0],
                        p[1],
                        p[2]
                    );
                }
                let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=EA");
                for (e, t) in ta.iter().enumerate() {
                    let _ = writeln!(
                        inp,
                        "{}, {}, {}, {}, {}",
                        e + 1,
                        t[0] + 1,
                        t[1] + 1,
                        t[2] + 1,
                        t[3] + 1
                    );
                }
                let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=EB");
                for (e, t) in tb.iter().enumerate() {
                    let _ = writeln!(
                        inp,
                        "{}, {}, {}, {}, {}",
                        off_e + e + 1,
                        off_b + t[0] + 1,
                        off_b + t[1] + 1,
                        off_b + t[2] + 1,
                        off_b + t[3] + 1
                    );
                }
                let _ = writeln!(inp, "*ELSET, ELSET=EALL\nEA, EB");
                let c3d4_faces = [
                    ([0, 1, 2], "S1"),
                    ([0, 3, 1], "S2"),
                    ([1, 3, 2], "S3"),
                    ([2, 3, 0], "S4"),
                ];
                let _ = writeln!(inp, "*SURFACE, NAME=SURF_A, TYPE=ELEMENT");
                for (e, t) in ta.iter().enumerate() {
                    for (loc, sname) in c3d4_faces {
                        if loc.iter().all(|&k| (na[t[k]][1] - 10.0).abs() < 1e-6) {
                            let _ = writeln!(inp, "{}, {sname}", e + 1);
                        }
                    }
                }
                let _ = writeln!(inp, "*SURFACE, NAME=SURF_B, TYPE=ELEMENT");
                for (e, t) in tb.iter().enumerate() {
                    for (loc, sname) in c3d4_faces {
                        if loc.iter().all(|&k| (nb[t[k]][1] - 10.0).abs() < 1e-6) {
                            let _ = writeln!(inp, "{}, {sname}", off_e + e + 1);
                        }
                    }
                }
                let _ = writeln!(inp, "*NSET, NSET=NFIX");
                for &nid in &fix_a {
                    let _ = writeln!(inp, "{}", nid + 1);
                }
                let _ = writeln!(
                    inp,
                    "*MATERIAL, NAME=STEEL\n*ELASTIC\n2.100000e5, 0.30\n*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL"
                );
                let _ = writeln!(
                    inp,
                    "*SURFACE INTERACTION, NAME=INT1\n*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR\n1.0e7\n*FRICTION\n{mu:.6}, 5.0e6"
                );
                let _ = writeln!(
                    inp,
                    "*CONTACT PAIR, INTERACTION=INT1, TYPE=SURFACE TO SURFACE\nSURF_B, SURF_A"
                );
                let _ = writeln!(inp, "*BOUNDARY\nNFIX, 1, 3");
                let _ = writeln!(inp, "*STEP, INC=40\n*STATIC\n0.5, 1.0, 1e-4, 1.0\n*CLOAD");
                for &(nid, f) in &loads {
                    let _ = writeln!(inp, "{}, 1, {:.11e}", off_b + nid + 1, f[0]);
                    let _ = writeln!(inp, "{}, 2, {:.11e}", off_b + nid + 1, f[1]);
                }
                let _ = writeln!(
                    inp,
                    "*NODE PRINT, NSET=NALL\nU\n*NODE PRINT, NSET=NFIX\nRF\n*END STEP"
                );
                let stem = format!("audit_sw_{}", (eta * 1000.0).round() as u32);
                let dat = run_raw_ccx(ccx_bin, &work_dir, &stem, &inp);
                let ccx_u = parse_ccx_displacements(&dat);
                let ccx_max_u = ccx_u
                    .values()
                    .map(|u| (u[0] * u[0] + u[1] * u[1] + u[2] * u[2]).sqrt())
                    .fold(0.0_f64, f64::max);
                let reg_diff = (r2.max_displacement_mm - ccx_max_u).abs() / ccx_max_u * 100.0;
                let rm_diff =
                    (rm2_s.result.max_displacement_mm - ccx_max_u).abs() / ccx_max_u * 100.0;
                reg_max_u_diff_vs_ccx_pct = reg_max_u_diff_vs_ccx_pct.max(reg_diff);
                rm_max_u_diff_vs_ccx_pct = rm_max_u_diff_vs_ccx_pct.max(rm_diff);
                let rm_limit_pct = if eta <= 0.98 { 1.0 } else { 4.5 };
                assert!(
                    rm_diff < rm_limit_pct,
                    "Return-mapping max_u diff vs CCX at eta={eta} is {rm_diff:.2}% (limit {rm_limit_pct:.1}%; HB_rm={:.6}, CCX={ccx_max_u:.6})",
                    rm2_s.result.max_displacement_mm
                );
                assert!(
                    rm_diff < reg_diff,
                    "Return-mapping error ({rm_diff:.2}%) must beat regularized eps_t error ({reg_diff:.2}%) vs CCX at eta={eta}"
                );
                format!("CCX_u={ccx_max_u:.6} (reg_err={reg_diff:+.2}%, rm_err={rm_diff:+.2}%)")
            } else {
                "CCX: unconstrained_slip (no static equilibrium for eta >= 1.0)".into()
            }
        } else {
            "CCX: skipped".into()
        };

        eprintln!(
            "eta={eta:5.3} | REG(stk/near/slp)={}/{}/{} max_u={:.6} util_max={:.4} | RM(stk/near/slp)={}/{}/{} max_u={:.6} util_max={:.4} up_max={:.6} | {}",
            d2.stick_pairs,
            d2.near_slip_pairs,
            d2.sliding_pairs,
            r2.max_displacement_mm,
            d2.max_coulomb_utilization,
            rm2_s.diagnostics.stick_pairs,
            rm2_s.diagnostics.near_slip_pairs,
            rm2_s.diagnostics.sliding_pairs,
            rm2_s.result.max_displacement_mm,
            rm2_s.diagnostics.max_coulomb_utilization,
            rm2_s.diagnostics.max_plastic_slip_mm,
            ccx_note
        );
    }

    if ccx_opt.is_some() {
        assert!(
            rm_max_u_diff_vs_ccx_pct < reg_max_u_diff_vs_ccx_pct,
            "Exact return-mapping max error vs CCX ({rm_max_u_diff_vs_ccx_pct:.2}%) must beat regularized eps_t softening ({reg_max_u_diff_vs_ccx_pct:.2}%)"
        );
    }

    // =========================================================================
    // PART 2: Multi-Step Loading -> Controlled Slip -> Partial Unloading -> Full Unloading -> Reverse Shear
    // =========================================================================
    let (fb_nodes, fb_tets) = make_flexure_restrained_slider_mesh();
    let fb_top_pad: Vec<usize> = fb_nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[1] - 16.0).abs() < 1e-6 && p[0] <= 20.0 + 1e-6)
        .map(|(i, _)| i)
        .collect();
    let fb_bar_end_x_dofs: Vec<(usize, usize)> = fb_nodes
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[0] - 100.0).abs() < 1e-6)
        .map(|(i, _)| (i, 0))
        .collect();
    assert_eq!(fb_bar_end_x_dofs.len(), 4);

    let make_pad_loads = |fx_total: f64| -> Vec<(usize, [f64; 3])> {
        let inv = 1.0 / (fb_top_pad.len() as f64);
        fb_top_pad
            .iter()
            .map(|&nid| (nid, [fx_total * inv, -fn_total * inv, 0.0]))
            .collect()
    };

    let cycle_fx: &[(&str, f64)] = &[
        ("Step1_Stick_+1500N", 1_500.0),
        ("Step2_Slip_+4000N", 4_000.0),
        ("Step3_PartialUnload_+1500N", 1_500.0),
        ("Step4_FullUnload_0N", 0.0),
        ("Step5_ReverseShear_-2000N", -2_000.0),
    ];
    let cycle_steps: Vec<ContactLoadStep> = cycle_fx
        .iter()
        .map(|&(lbl, fx)| ContactLoadStep {
            label: lbl.into(),
            nodal_forces_n: make_pad_loads(fx),
            bolt_pretension_n: 0.0,
        })
        .collect();

    let flex_mb_input = MultiBodyContactInput {
        body_a: mk_steel("BaseA", na.clone(), ta.clone()),
        body_b: mk_steel("FlexSliderB", fb_nodes.clone(), fb_tets.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: mu },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: fb_bar_end_x_dofs.clone(),
        nodal_forces_b_n: vec![],
    };
    let flex_nb_input = NBodyContactInput {
        bodies: vec![
            mk_steel("BaseA", na.clone(), ta.clone()),
            mk_steel("FlexSliderB", fb_nodes.clone(), fb_tets.clone()),
        ],
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: mu },
        contact_tolerance_mm: 0.1,
        fixed_body_index: 0,
        fixed_nodes: fix_a.clone(),
        fixed_dofs: fb_bar_end_x_dofs
            .iter()
            .map(|&(nid, ax)| (1, nid, ax))
            .collect(),
        loaded_body_index: 1,
        nodal_forces_n: vec![],
        bolt_pretension_n: 0.0,
    };

    let inc_2b = solve_multibody_contact_fem_incremental(&flex_mb_input, &cycle_steps, 200.0)
        .expect("2B incremental loading/unloading/reverse cycle");
    let inc_nb = solve_nbody_contact_fem_incremental(&flex_nb_input, &cycle_steps, 200.0)
        .expect("NB incremental loading/unloading/reverse cycle");
    assert!(
        inc_2b.all_steps_converged,
        "All 5 2B incremental steps must converge"
    );
    assert!(
        inc_nb.all_steps_converged,
        "All 5 NB incremental steps must converge"
    );
    assert!(inc_2b.cumulative_frictional_dissipation_mj > 100.0);
    assert!(inc_2b.max_residual_plastic_slip_mm > 0.015);

    // Compare against reversible monotonic regularized solver at Step 4 (Full Unload Fx=0N)
    let mut reg_unload_input = flex_mb_input.clone();
    reg_unload_input.nodal_forces_b_n = make_pad_loads(0.0);
    let (reg_unload, reg_unload_diag) =
        solve_multibody_contact_fem_with_diagnostics(&reg_unload_input, 200.0)
            .expect("reg full unload");
    assert!(
        reg_unload.transmitted_tangential_force_n < 25.0,
        "Monotonic regularized solver is reversible: Fx=0 yields only tiny Poisson bar reaction (< 25 N, no ~1500 N locked-in slip shear), got {:.2} N",
        reg_unload.transmitted_tangential_force_n
    );
    assert_eq!(reg_unload_diag.max_plastic_slip_mm, 0.0);

    // Exact same 5-step multi-step `*STATIC` cycle on live CalculiX `ccx_2.23`
    let ccx_cycle_data = ccx_opt.as_ref().map(|ccx_bin| {
        let off_b = na.len();
        let off_e = ta.len();
        let mut inp = String::new();
        let _ = writeln!(inp, "*NODE, NSET=NALL");
        for (i, p) in na.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {:.11e}, {:.11e}, {:.11e}",
                i + 1,
                p[0],
                p[1],
                p[2]
            );
        }
        for (i, p) in fb_nodes.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {:.11e}, {:.11e}, {:.11e}",
                off_b + i + 1,
                p[0],
                p[1],
                p[2]
            );
        }
        let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=EA");
        for (e, t) in ta.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {}, {}, {}, {}",
                e + 1,
                t[0] + 1,
                t[1] + 1,
                t[2] + 1,
                t[3] + 1
            );
        }
        let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=EB");
        for (e, t) in fb_tets.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {}, {}, {}, {}",
                off_e + e + 1,
                off_b + t[0] + 1,
                off_b + t[1] + 1,
                off_b + t[2] + 1,
                off_b + t[3] + 1
            );
        }
        let _ = writeln!(inp, "*ELSET, ELSET=EALL\nEA, EB");
        let c3d4_faces = [
            ([0, 1, 2], "S1"),
            ([0, 3, 1], "S2"),
            ([1, 3, 2], "S3"),
            ([2, 3, 0], "S4"),
        ];
        let _ = writeln!(inp, "*SURFACE, NAME=SURF_A, TYPE=ELEMENT");
        for (e, t) in ta.iter().enumerate() {
            for (loc, sname) in c3d4_faces {
                if loc.iter().all(|&k| (na[t[k]][1] - 10.0).abs() < 1e-6) {
                    let _ = writeln!(inp, "{}, {sname}", e + 1);
                }
            }
        }
        let _ = writeln!(inp, "*SURFACE, NAME=SURF_B, TYPE=ELEMENT");
        for (e, t) in fb_tets.iter().enumerate() {
            for (loc, sname) in c3d4_faces {
                if loc.iter().all(|&k| {
                    (fb_nodes[t[k]][1] - 10.0).abs() < 1e-6 && fb_nodes[t[k]][0] <= 20.0 + 1e-6
                }) {
                    let _ = writeln!(inp, "{}, {sname}", off_e + e + 1);
                }
            }
        }
        let _ = writeln!(inp, "*NSET, NSET=NFIX_A");
        for &nid in &fix_a {
            let _ = writeln!(inp, "{}", nid + 1);
        }
        let _ = writeln!(
            inp,
            "*MATERIAL, NAME=STEEL\n*ELASTIC\n2.100000e5, 0.30\n*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL"
        );
        let _ = writeln!(
            inp,
            "*SURFACE INTERACTION, NAME=INT1\n*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR\n1.0e7\n*FRICTION\n{mu:.6}, 5.0e6"
        );
        let _ = writeln!(
            inp,
            "*CONTACT PAIR, INTERACTION=INT1, TYPE=SURFACE TO SURFACE\nSURF_B, SURF_A"
        );
        let _ = writeln!(inp, "*BOUNDARY\nNFIX_A, 1, 3");
        for &(nid, _) in &fb_bar_end_x_dofs {
            let _ = writeln!(inp, "{}, 1, 1", off_b + nid + 1);
        }
        for &(_, fx) in cycle_fx {
            let loads = make_pad_loads(fx);
            let _ = writeln!(
                inp,
                "*STEP, INC=60\n*STATIC\n0.25, 1.0, 1e-4, 1.0\n*CLOAD, OP=NEW"
            );
            for &(nid, f) in &loads {
                let _ = writeln!(inp, "{}, 1, {:.11e}", off_b + nid + 1, f[0]);
                let _ = writeln!(inp, "{}, 2, {:.11e}", off_b + nid + 1, f[1]);
            }
            let _ = writeln!(
                inp,
                "*NODE PRINT, NSET=NALL\nU\n*NODE PRINT, NSET=NFIX_A\nRF\n*END STEP"
            );
        }
        let dat = run_raw_ccx(ccx_bin, &work_dir, "audit_5step_cycle", &inp);
        parse_ccx_multistep_dat(&dat, cycle_fx.len())
    });

    eprintln!(
        "\n=== [CONTACT HYSTERESIS AUDIT] 5-STEP LOAD / SLIP / UNLOAD / REVERSE SHEAR vs LIVE CCX ==="
    );
    let pad_center_idx = fb_nodes
        .iter()
        .enumerate()
        .find(|(_, p)| {
            (p[0] - 10.0).abs() < 1e-6 && (p[1] - 10.0).abs() < 1e-6 && (p[2] - 8.0).abs() < 1e-6
        })
        .map(|(i, _)| i)
        .expect("pad contact node");

    for (si, step2) in inc_2b.steps.iter().enumerate() {
        let stepn = &inc_nb.steps[si];
        assert!(
            step2.result.verify_numerical_invariants().is_ok(),
            "2B incremental step {} failed Pillar 2: {:?}",
            step2.label,
            step2.result.verify_numerical_invariants()
        );
        assert!(
            stepn.result.verify_numerical_invariants().is_ok(),
            "NB incremental step {} failed Pillar 2: {:?}",
            stepn.label,
            stepn.result.verify_numerical_invariants()
        );
        let ux_hb = step2.displacements_mm[na.len() + pad_center_idx][0];
        let ux_nb = stepn.displacements_mm[na.len() + pad_center_idx][0];
        assert!(
            (ux_hb - ux_nb).abs() < 1e-5,
            "2B vs NB incremental slip displacement mismatch on {}: {ux_hb:.6} vs {ux_nb:.6}",
            step2.label
        );
        assert!(
            (step2.signed_tangential_force_n[0] - stepn.signed_tangential_force_n[0]).abs() < 2.0,
            "2B vs NB incremental signed Ft mismatch on {}",
            step2.label
        );
        assert!(
            step2.diagnostics.step_frictional_dissipation_mj >= 0.0,
            "2nd Law violation: negative frictional dissipation"
        );

        let ccx_check = ccx_cycle_data.as_ref().map(|(disp_steps, rf_steps)| {
            let ccx_ux = disp_steps[si][&(na.len() + pad_center_idx)][0];
            let ccx_ft_x = -rf_steps[si][0];
            let ccx_fn_y = rf_steps[si][1];
            let ux_abs_err = (ux_hb - ccx_ux).abs();
            let ft_abs_err = (step2.signed_tangential_force_n[0] - ccx_ft_x).abs();
            (ccx_ux, ccx_ft_x, ccx_fn_y, ux_abs_err, ft_abs_err)
        });
        let ccx_str = if let Some((ccx_ux, ccx_ft_x, _, ux_abs_err, ft_abs_err)) = ccx_check {
            format!(
                "CCX: ux={ccx_ux:+.6}mm Ft_x={ccx_ft_x:+7.1}N | err=(du={ux_abs_err:.6}mm, dFt={ft_abs_err:.1}N)"
            )
        } else {
            "CCX: skipped".into()
        };

        eprintln!(
            "  {:<26} | HB_RM: ux={ux_hb:+.6}mm up_max={:.6}mm Ft_x={:+7.1}N slp={} Wf={:6.2}mJ | {}",
            step2.label,
            step2.diagnostics.max_plastic_slip_mm,
            step2.signed_tangential_force_n[0],
            step2.diagnostics.sliding_pairs,
            step2.diagnostics.cumulative_frictional_dissipation_mj,
            ccx_str
        );

        if let Some((ccx_ux, ccx_ft_x, ccx_fn_y, ux_abs_err, ft_abs_err)) = ccx_check {
            assert!(
                ux_abs_err < 0.0025,
                "Step {} ux mismatch vs CCX: HB={ux_hb:.6} mm vs CCX={ccx_ux:.6} mm (err={ux_abs_err:.6} mm)",
                step2.label
            );
            assert!(
                ft_abs_err < 55.0,
                "Step {} signed Ft_x mismatch vs CCX: HB={:.1} N vs CCX={ccx_ft_x:.1} N (err={ft_abs_err:.1} N)",
                step2.label,
                step2.signed_tangential_force_n[0]
            );
            assert!((ccx_fn_y - fn_total).abs() < 5.0);
        }
    }

    let s1 = &inc_2b.steps[0];
    let s2 = &inc_2b.steps[1];
    let s3 = &inc_2b.steps[2];
    let s4 = &inc_2b.steps[3];
    let s5 = &inc_2b.steps[4];
    let ux_s2 = s2.displacements_mm[na.len() + pad_center_idx][0];
    let ux_s3 = s3.displacements_mm[na.len() + pad_center_idx][0];
    let ux_s4 = s4.displacements_mm[na.len() + pad_center_idx][0];
    let ux_s5 = s5.displacements_mm[na.len() + pad_center_idx][0];

    // Step 1 (+1500 N): stick-dominated (at most tiny localized corner micro-slip < 0.001 mm, Wf < 0.5 mJ)
    assert!(
        s1.diagnostics.sliding_pairs < s1.diagnostics.active_pairs / 2
            && s1.diagnostics.max_plastic_slip_mm < 1e-3
            && s1.diagnostics.step_frictional_dissipation_mj < 0.5,
        "Step 1 must be stick-dominated, got slp={}/{}, up={:.6}, Wf={:.4}",
        s1.diagnostics.sliding_pairs,
        s1.diagnostics.active_pairs,
        s1.diagnostics.max_plastic_slip_mm,
        s1.diagnostics.step_frictional_dissipation_mj
    );
    // Step 2 (+4000 N): full gross Coulomb slip (12/12 pairs) saturating at +2500 N
    assert_eq!(
        s2.diagnostics.sliding_pairs, s2.diagnostics.active_pairs,
        "Step 2 must undergo full-interface Coulomb slip"
    );
    assert!(
        (s2.signed_tangential_force_n[0] - f_lim).abs() < 5.0,
        "Step 2 must saturate at +2500 N, got {:.1}",
        s2.signed_tangential_force_n[0]
    );
    assert!(
        ux_s2 > 0.055,
        "Step 2 controlled slip must exceed 0.055 mm, got {ux_s2:.5}"
    );
    // Step 3 (+1500 N partial unload): 100% locked stick with zero extra dissipation and Ft near 0 N
    assert_eq!(
        s3.diagnostics.sliding_pairs, 0,
        "Step 3 partial unload must re-stick completely"
    );
    assert!(
        s3.diagnostics.step_frictional_dissipation_mj < 1e-9,
        "Step 3 partial unload stick must dissipate zero frictional work"
    );
    assert!(
        (ux_s3 - ux_s2).abs() < 0.004,
        "Step 3 must retain locked slip"
    );
    assert!(
        s3.signed_tangential_force_n[0].abs() < 150.0,
        "Step 3 partial unload shear should drop near ~0 N, got {:.1}",
        s3.signed_tangential_force_n[0]
    );
    // Step 4 (0 N full unload): locked permanent slip (> 0.065 mm) + reversed locked-in residual shear (~ -1452 N)!
    assert!(
        s4.diagnostics.sliding_pairs < s4.diagnostics.active_pairs / 2
            && s4.diagnostics.step_frictional_dissipation_mj < 0.5,
        "Step 4 full unload must stay locked in stick-dominated equilibrium, got slp={}/{}, dWf={:.4}",
        s4.diagnostics.sliding_pairs,
        s4.diagnostics.active_pairs,
        s4.diagnostics.step_frictional_dissipation_mj
    );
    assert!(
        ux_s4 > 0.065,
        "Step 4 full unload MUST retain permanent plastic slip (> 0.065 mm), got {ux_s4:.5}"
    );
    assert!(
        s4.signed_tangential_force_n[0] < -1_400.0,
        "Step 4 full unload MUST show reversed locked-in residual shear (< -1400 N), got {:.1}",
        s4.signed_tangential_force_n[0]
    );
    // Step 5 (-2000 N reverse shear): full-interface reverse Coulomb slip (-2500 N), unwinding slip & adding dissipation
    assert_eq!(
        s5.diagnostics.sliding_pairs, s5.diagnostics.active_pairs,
        "Step 5 reverse shear must trigger full-interface reverse Coulomb slip"
    );
    assert!(
        (s5.signed_tangential_force_n[0] + f_lim).abs() < 5.0,
        "Step 5 reverse slip must saturate at -2500 N, got {:.1}",
        s5.signed_tangential_force_n[0]
    );
    assert!(
        ux_s5 < ux_s4 - 0.030 && ux_s5 > 0.010,
        "Step 5 reverse slip must partially unwind slip from {ux_s4:.5} to ~0.024 mm, got {ux_s5:.5}"
    );
    assert!(
        s5.diagnostics.cumulative_frictional_dissipation_mj
            > s2.diagnostics.cumulative_frictional_dissipation_mj + 50.0,
        "Reverse slip must strictly increase cumulative frictional dissipation (2nd Law)"
    );

    eprintln!(
        "[MONOTONIC REG vs INCREMENTAL AT FULL UNLOAD Fx=0N] Monotonic Reg: Ft={:.1}N up={:.5}mm (REVERSIBLE) | Incremental RM: Ft_x={:+.1}N ux={:+.5}mm up={:.5}mm (PERMANENT SLIP + REVERSED SHEAR)",
        reg_unload.transmitted_tangential_force_n,
        reg_unload_diag.max_plastic_slip_mm,
        s4.signed_tangential_force_n[0],
        ux_s4,
        s4.diagnostics.max_plastic_slip_mm
    );

    let _ = std::fs::remove_dir_all(&work_dir);
}

/// Builds a strictly conformal `Tet4` mesh for Body B = `[0,20]x[10,18]x[0,20]` slider block
/// monolithically suspended by TWO symmetric elastic guide flexure arms along `-z` (`z in [-30,0]`)
/// and `+z` (`z in [20,50]`), cross-section `x in [8,12]` (`4 mm`, 2x2 elements) by `y in [12,16]`
/// (`4 mm`, 2x2 elements), with mirror-symmetric alternating hex-to-tet diagonals across `x = 10`
/// and `y = 14` so x/y elastic cross-coupling vanishes (`C_xy ~ 0`).
/// Clamping the arm ends at `z = -30` and `z = +50` makes Body B strictly nonsingular in all 6
/// rigid-body modes even when the contact gap opens completely.
fn make_twin_flexure_guided_slider_mesh() -> (Vec<[f64; 3]>, Vec<[usize; 4]>) {
    let xs_b = [0.0_f64, 8.0, 10.0, 12.0, 20.0];
    let ys_b = [10.0_f64, 12.0, 14.0, 16.0, 18.0];
    let zs_b = [0.0_f64, 10.0, 20.0];
    let (nx, ny, nz) = (xs_b.len() - 1, ys_b.len() - 1, zs_b.len() - 1);

    let mut nodes: Vec<[f64; 3]> = Vec::new();
    for &z in &zs_b {
        for &y in &ys_b {
            for &x in &xs_b {
                nodes.push([x, y, z]);
            }
        }
    }
    let idx_b = |i: usize, j: usize, k: usize| (k * (ny + 1) + j) * (nx + 1) + i;

    let push_hex_tets_oriented =
        |nodes: &[[f64; 3]], tets: &mut Vec<[usize; 4]>, c: [usize; 8], flip_x: bool| {
            // c = [n000, n100, n110, n010, n001, n101, n111, n011]
            // Mirror x-indices when flip_x=true so triangulation is strictly symmetric across x=10.
            let [n000, n100, n110, n010, n001, n101, n111, n011] = if flip_x {
                [c[1], c[0], c[3], c[2], c[5], c[4], c[7], c[6]]
            } else {
                c
            };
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
        };

    let mut tets: Vec<[usize; 4]> = Vec::new();
    for k in 0..nz {
        for j in 0..ny {
            for i in 0..nx {
                let flip_x = i >= 2;
                push_hex_tets_oriented(
                    &nodes,
                    &mut tets,
                    [
                        idx_b(i, j, k),
                        idx_b(i + 1, j, k),
                        idx_b(i + 1, j + 1, k),
                        idx_b(i, j + 1, k),
                        idx_b(i, j, k + 1),
                        idx_b(i + 1, j, k + 1),
                        idx_b(i + 1, j + 1, k + 1),
                        idx_b(i, j + 1, k + 1),
                    ],
                    flip_x,
                );
            }
        }
    }

    // 3x3 cross-section grid (2x2 hexes) along x in {8,10,12}, y in {12,14,16}
    let xs_arm = [8.0_f64, 10.0, 12.0];
    let ys_arm = [12.0_f64, 14.0, 16.0];

    // Arm 1 along -z: z = 0 -> -5 -> -10 -> -15 -> -20 -> -25 -> -30
    let mut prev_grid = [[0usize; 3]; 3];
    for (jj, row) in prev_grid.iter_mut().enumerate() {
        for (ii, cell) in row.iter_mut().enumerate() {
            *cell = idx_b(ii + 1, jj + 1, 0);
        }
    }
    for &z_st in &[-5.0_f64, -10.0, -15.0, -20.0, -25.0, -30.0] {
        let mut cur_grid = [[0usize; 3]; 3];
        for (jj, &y_val) in ys_arm.iter().enumerate() {
            for (ii, &x_val) in xs_arm.iter().enumerate() {
                cur_grid[jj][ii] = nodes.len();
                nodes.push([x_val, y_val, z_st]);
            }
        }
        for jj in 0..2 {
            for ii in 0..2 {
                push_hex_tets_oriented(
                    &nodes,
                    &mut tets,
                    [
                        cur_grid[jj][ii],
                        cur_grid[jj][ii + 1],
                        cur_grid[jj + 1][ii + 1],
                        cur_grid[jj + 1][ii],
                        prev_grid[jj][ii],
                        prev_grid[jj][ii + 1],
                        prev_grid[jj + 1][ii + 1],
                        prev_grid[jj + 1][ii],
                    ],
                    ii == 1,
                );
            }
        }
        prev_grid = cur_grid;
    }

    // Arm 2 along +z: z = 20 -> 25 -> 30 -> 35 -> 40 -> 45 -> 50
    let mut prev_pos = [[0usize; 3]; 3];
    for (jj, row) in prev_pos.iter_mut().enumerate() {
        for (ii, cell) in row.iter_mut().enumerate() {
            *cell = idx_b(ii + 1, jj + 1, 2);
        }
    }
    for &z_st in &[25.0_f64, 30.0, 35.0, 40.0, 45.0, 50.0] {
        let mut cur_grid = [[0usize; 3]; 3];
        for (jj, &y_val) in ys_arm.iter().enumerate() {
            for (ii, &x_val) in xs_arm.iter().enumerate() {
                cur_grid[jj][ii] = nodes.len();
                nodes.push([x_val, y_val, z_st]);
            }
        }
        for jj in 0..2 {
            for ii in 0..2 {
                push_hex_tets_oriented(
                    &nodes,
                    &mut tets,
                    [
                        prev_pos[jj][ii],
                        prev_pos[jj][ii + 1],
                        prev_pos[jj + 1][ii + 1],
                        prev_pos[jj + 1][ii],
                        cur_grid[jj][ii],
                        cur_grid[jj][ii + 1],
                        cur_grid[jj + 1][ii + 1],
                        cur_grid[jj + 1][ii],
                    ],
                    ii == 1,
                );
            }
        }
        prev_pos = cur_grid;
    }

    (nodes, tets)
}

type CcxMultiStepBySetOutput = (
    Vec<BTreeMap<usize, [f64; 3]>>,
    Vec<BTreeMap<String, [f64; 3]>>,
);

/// Parses step-end displacements and per-NSET reaction forces at integer step times `t = 1.0..=n_steps`
/// from a multi-step CalculiX `.dat` file.
fn parse_ccx_multistep_dat_by_set(dat: &str, n_steps: usize) -> CcxMultiStepBySetOutput {
    let mut disp_by_step: Vec<BTreeMap<usize, [f64; 3]>> = vec![BTreeMap::new(); n_steps];
    let mut rf_by_step: Vec<BTreeMap<String, [f64; 3]>> = vec![BTreeMap::new(); n_steps];
    let mut mode = 0u8; // 0 = none, 1 = U, 2 = RF
    let mut cur_step: Option<usize> = None;
    let mut cur_set = String::new();

    let parse_step_index = |header: &str| -> Option<usize> {
        let t_str = header.split("and time").nth(1)?.trim();
        let t = t_str.parse::<f64>().ok()?;
        let rounded = t.round();
        if (t - rounded).abs() < 1e-4 && rounded >= 1.0 && (rounded as usize) <= n_steps {
            Some((rounded as usize) - 1)
        } else {
            None
        }
    };
    let parse_set_name = |header: &str| -> String {
        header
            .split("for set")
            .nth(1)
            .and_then(|rest| rest.split("and time").next())
            .map(|s| s.trim().to_string())
            .unwrap_or_default()
    };

    for line in dat.lines() {
        let trim = line.trim();
        if trim.starts_with("displacements (vx,vy,vz)") {
            cur_step = parse_step_index(trim);
            if let Some(si) = cur_step {
                disp_by_step[si].clear();
                mode = 1;
            } else {
                mode = 0;
            }
            continue;
        }
        if trim.starts_with("forces (fx,fy,fz)") {
            cur_step = parse_step_index(trim);
            cur_set = parse_set_name(trim);
            if let Some(si) = cur_step {
                rf_by_step[si].insert(cur_set.clone(), [0.0; 3]);
                mode = 2;
            } else {
                mode = 0;
            }
            continue;
        }
        if mode == 0 || trim.is_empty() {
            continue;
        }
        let Some(si) = cur_step else {
            mode = 0;
            continue;
        };
        let parts: Vec<&str> = trim.split_whitespace().collect();
        if parts.len() == 4 {
            if let (Ok(nid), Ok(v0), Ok(v1), Ok(v2)) = (
                parts[0].parse::<usize>(),
                parts[1].parse::<f64>(),
                parts[2].parse::<f64>(),
                parts[3].parse::<f64>(),
            ) {
                if mode == 1 {
                    disp_by_step[si].insert(nid - 1, [v0, v1, v2]);
                } else if mode == 2 {
                    let entry = rf_by_step[si].entry(cur_set.clone()).or_insert([0.0; 3]);
                    entry[0] += v0;
                    entry[1] += v1;
                    entry[2] += v2;
                }
            } else {
                mode = 0;
            }
        } else {
            mode = 0;
        }
    }
    (disp_by_step, rf_by_step)
}

#[test]
fn test_06_contact_gap_open_slip_state_separation_and_live_ccx_recontact() {
    let ccx_opt = resolve_ccx_optional();
    let work_dir = std::env::temp_dir().join(format!(
        "hainbuch_contact_gap_open_lab_{}",
        std::process::id()
    ));
    let _ = std::fs::create_dir_all(&work_dir);

    let mk_steel = |name: &str, nodes: Vec<[f64; 3]>, tets: Vec<[usize; 4]>| ContactBodyMesh {
        name: name.into(),
        nodes_mm: nodes,
        tets,
        youngs_modulus_mpa: 210_000.0,
        poissons_ratio: 0.30,
        yield_strength_mpa: 650.0,
    };

    let (na, ta) = make_structured_tet4_box([0.0, 0.0, 0.0], [20.0, 10.0, 20.0], [2, 1, 2]);
    let (nb, tb) = make_twin_flexure_guided_slider_mesh();
    let fix_a: Vec<usize> = na
        .iter()
        .enumerate()
        .filter(|(_, p)| p[1] < 1e-6)
        .map(|(i, _)| i)
        .collect();
    let fix_b_guide_nodes: Vec<usize> = nb
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[2] + 30.0).abs() < 1e-6 || (p[2] - 50.0).abs() < 1e-6)
        .map(|(i, _)| i)
        .collect();
    assert_eq!(fix_b_guide_nodes.len(), 18);
    let fix_b_dofs: Vec<(usize, usize)> = fix_b_guide_nodes
        .iter()
        .flat_map(|&nid| [(nid, 0), (nid, 1), (nid, 2)])
        .collect();

    let top_b_nodes: Vec<usize> = nb
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[1] - 18.0).abs() < 1e-6 && p[0] >= -1e-6 && p[0] <= 20.0 + 1e-6)
        .map(|(i, _)| i)
        .collect();
    let side_b_mid_nodes: Vec<usize> = nb
        .iter()
        .enumerate()
        .filter(|(_, p)| {
            (p[0].abs() < 1e-6 || (p[0] - 20.0).abs() < 1e-6)
                && (p[1] - 14.0).abs() < 1e-6
                && p[2] >= -1e-6
                && p[2] <= 20.0 + 1e-6
        })
        .map(|(i, _)| i)
        .collect();
    let contact_b_nodes: Vec<usize> = nb
        .iter()
        .enumerate()
        .filter(|(_, p)| (p[1] - 10.0).abs() < 1e-6 && p[2] >= -1e-6 && p[2] <= 20.0 + 1e-6)
        .map(|(i, _)| i)
        .collect();
    assert_eq!(top_b_nodes.len(), 15);
    assert_eq!(side_b_mid_nodes.len(), 6);
    assert_eq!(contact_b_nodes.len(), 15);

    let make_loads = |fx_total: f64, fy_total: f64| -> Vec<(usize, [f64; 3])> {
        let mut map: BTreeMap<usize, [f64; 3]> = BTreeMap::new();
        if fy_total.abs() > 0.0 {
            let fy_each = fy_total / (top_b_nodes.len() as f64);
            for &nid in &top_b_nodes {
                map.entry(nid).or_insert([0.0; 3])[1] += fy_each;
            }
        }
        if fx_total.abs() > 0.0 {
            let fx_each = fx_total / (side_b_mid_nodes.len() as f64);
            for &nid in &side_b_mid_nodes {
                map.entry(nid).or_insert([0.0; 3])[0] += fx_each;
            }
        }
        map.into_iter().collect()
    };

    let mu = 0.25_f64;
    let fn_close = 10_000.0_f64;
    let fy_open = 600.0_f64;
    let fx_open_move = 1_000.0_f64;
    let fx_recontact_shear = 4_500.0_f64;

    let step_defs: &[(&str, f64, f64)] = &[
        ("Step1_ClosedContact_NoSlip", 0.0, -fn_close),
        ("Step2_NormalUnload_GapOpen", 0.0, fy_open),
        ("Step3_OpenGap_TangentialMove", fx_open_move, fy_open),
        ("Step4_Recontact_TractionFree", fx_open_move, -fn_close),
        (
            "Step5_ClosedShear_AfterRecontact",
            fx_recontact_shear,
            -fn_close,
        ),
    ];
    let steps: Vec<ContactLoadStep> = step_defs
        .iter()
        .map(|&(lbl, fx, fy)| ContactLoadStep {
            label: lbl.into(),
            nodal_forces_n: make_loads(fx, fy),
            bolt_pretension_n: 0.0,
        })
        .collect();

    let mb_input = MultiBodyContactInput {
        body_a: mk_steel("BaseA", na.clone(), ta.clone()),
        body_b: mk_steel("GuidedSliderB", nb.clone(), tb.clone()),
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: mu },
        contact_normal_a_to_b: [0.0, 1.0, 0.0],
        contact_tolerance_mm: 0.1,
        contact_area_mm2: 400.0,
        bolt_pretension_n: 0.0,
        fixed_nodes_a: fix_a.clone(),
        fixed_dofs_a: vec![],
        fixed_dofs_b: fix_b_dofs.clone(),
        nodal_forces_b_n: vec![],
    };
    let nb_input = NBodyContactInput {
        bodies: vec![
            mk_steel("BaseA", na.clone(), ta.clone()),
            mk_steel("GuidedSliderB", nb.clone(), tb.clone()),
        ],
        contact_mode: ContactMode::FrictionalCompressionOnly { friction_mu: mu },
        contact_tolerance_mm: 0.1,
        fixed_body_index: 0,
        fixed_nodes: fix_a.clone(),
        fixed_dofs: fix_b_dofs.iter().map(|&(nid, ax)| (1, nid, ax)).collect(),
        loaded_body_index: 1,
        nodal_forces_n: vec![],
        bolt_pretension_n: 0.0,
    };

    let inc_2b = solve_multibody_contact_fem_incremental(&mb_input, &steps, 200.0)
        .expect("2B gap-open/recontact solve");
    let inc_nb = solve_nbody_contact_fem_incremental(&nb_input, &steps, 200.0)
        .expect("NB gap-open/recontact solve");

    // Live CalculiX ccx_2.23 (`*CONTACT PAIR, TYPE=MORTAR`, `*STEP, NLGEOM`, `*FRICTION`) on the
    // exact same 3D mesh, BCs, and 5-step sequential load path.
    // Note: In CalculiX 2.23, `TYPE=MORTAR` with `NLGEOM` performs true incremental contact slip
    // updates across open-gap liftoff and recontact (whereas `TYPE=SURFACE TO SURFACE` retains
    // total-displacement small-sliding friction across open gaps).
    // We compare ONLY physical observables (normal/tangential reactions RF, displacements U,
    // open-gap clearance, open/closed contact state, and energy/work consistency) and explicitly
    // do NOT equate internal solver state variables (`u_p_fric` vs CalculiX internal slip).
    let ccx_data = ccx_opt.as_ref().map(|ccx_bin| {
        let off_b = na.len();
        let off_e = ta.len();
        let mut inp = String::new();
        let _ = writeln!(inp, "*NODE, NSET=NALL");
        for (i, p) in na.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {:.11e}, {:.11e}, {:.11e}",
                i + 1,
                p[0],
                p[1],
                p[2]
            );
        }
        for (i, p) in nb.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {:.11e}, {:.11e}, {:.11e}",
                off_b + i + 1,
                p[0],
                p[1],
                p[2]
            );
        }
        let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=EA");
        for (e, t) in ta.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {}, {}, {}, {}",
                e + 1,
                t[0] + 1,
                t[1] + 1,
                t[2] + 1,
                t[3] + 1
            );
        }
        let _ = writeln!(inp, "*ELEMENT, TYPE=C3D4, ELSET=EB");
        for (e, t) in tb.iter().enumerate() {
            let _ = writeln!(
                inp,
                "{}, {}, {}, {}, {}",
                off_e + e + 1,
                off_b + t[0] + 1,
                off_b + t[1] + 1,
                off_b + t[2] + 1,
                off_b + t[3] + 1
            );
        }
        let _ = writeln!(inp, "*ELSET, ELSET=EALL\nEA, EB");
        let c3d4_faces = [
            ([0, 1, 2], "S1"),
            ([0, 3, 1], "S2"),
            ([1, 3, 2], "S3"),
            ([2, 3, 0], "S4"),
        ];
        let _ = writeln!(inp, "*SURFACE, NAME=SURF_A, TYPE=ELEMENT");
        for (e, t) in ta.iter().enumerate() {
            for (loc, sname) in c3d4_faces {
                if loc.iter().all(|&k| (na[t[k]][1] - 10.0).abs() < 1e-6) {
                    let _ = writeln!(inp, "{}, {sname}", e + 1);
                }
            }
        }
        let _ = writeln!(inp, "*SURFACE, NAME=SURF_B, TYPE=ELEMENT");
        for (e, t) in tb.iter().enumerate() {
            for (loc, sname) in c3d4_faces {
                if loc.iter().all(|&k| {
                    (nb[t[k]][1] - 10.0).abs() < 1e-6
                        && nb[t[k]][2] >= -1e-6
                        && nb[t[k]][2] <= 20.0 + 1e-6
                }) {
                    let _ = writeln!(inp, "{}, {sname}", off_e + e + 1);
                }
            }
        }
        let _ = writeln!(inp, "*NSET, NSET=NFIX_A");
        for &nid in &fix_a {
            let _ = writeln!(inp, "{}", nid + 1);
        }
        let _ = writeln!(inp, "*NSET, NSET=NFIX_G");
        for &nid in &fix_b_guide_nodes {
            let _ = writeln!(inp, "{}", off_b + nid + 1);
        }
        let _ = writeln!(
            inp,
            "*MATERIAL, NAME=STEEL\n*ELASTIC\n2.100000e5, 0.30\n*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL"
        );
        let _ = writeln!(
            inp,
            "*SURFACE INTERACTION, NAME=INT1\n*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR\n1.0e7\n*FRICTION\n{mu:.6}, 5.0e6"
        );
        let _ = writeln!(
            inp,
            "*CONTACT PAIR, INTERACTION=INT1, TYPE=MORTAR\nSURF_B, SURF_A"
        );
        let _ = writeln!(inp, "*BOUNDARY\nNFIX_A, 1, 3\nNFIX_G, 1, 3");
        for &(_, fx, fy) in step_defs {
            let loads = make_loads(fx, fy);
            let _ = writeln!(
                inp,
                "*STEP, NLGEOM, INC=80\n*STATIC\n0.25, 1.0, 1e-4, 1.0\n*CLOAD, OP=NEW"
            );
            for &(nid, f) in &loads {
                if f[0].abs() > 0.0 {
                    let _ = writeln!(inp, "{}, 1, {:.11e}", off_b + nid + 1, f[0]);
                }
                if f[1].abs() > 0.0 {
                    let _ = writeln!(inp, "{}, 2, {:.11e}", off_b + nid + 1, f[1]);
                }
            }
            let _ = writeln!(
                inp,
                "*NODE PRINT, NSET=NALL\nU\n*NODE PRINT, NSET=NFIX_A\nRF\n*NODE PRINT, NSET=NFIX_G\nRF\n*END STEP"
            );
        }
        let dat = run_raw_ccx(ccx_bin, &work_dir, "audit_gap_open_5step_mortar", &inp);
        parse_ccx_multistep_dat_by_set(&dat, step_defs.len())
    });

    eprintln!(
        "\n=== [GAP-OPEN SLIP STATE AUDIT] 5-STEP CONTACT -> OPEN -> OPEN MOVE -> RECONTACT -> SHEAR vs LIVE CCX MORTAR ==="
    );
    for (si, s2) in inc_2b.steps.iter().enumerate() {
        let sn = &inc_nb.steps[si];
        let mean_ux_2b = contact_b_nodes
            .iter()
            .map(|&nid| s2.displacements_mm[na.len() + nid][0])
            .sum::<f64>()
            / (contact_b_nodes.len() as f64);
        let mean_uy_2b = contact_b_nodes
            .iter()
            .map(|&nid| s2.displacements_mm[na.len() + nid][1])
            .sum::<f64>()
            / (contact_b_nodes.len() as f64);
        let mean_ux_nb = contact_b_nodes
            .iter()
            .map(|&nid| sn.displacements_mm[na.len() + nid][0])
            .sum::<f64>()
            / (contact_b_nodes.len() as f64);
        let mean_uy_nb = contact_b_nodes
            .iter()
            .map(|&nid| sn.displacements_mm[na.len() + nid][1])
            .sum::<f64>()
            / (contact_b_nodes.len() as f64);
        let ccx_check = ccx_data.as_ref().map(|(du, rf)| {
            let ccx_ux = contact_b_nodes
                .iter()
                .map(|&nid| du[si][&(na.len() + nid)][0])
                .sum::<f64>()
                / (contact_b_nodes.len() as f64);
            let ccx_uy = contact_b_nodes
                .iter()
                .map(|&nid| du[si][&(na.len() + nid)][1])
                .sum::<f64>()
                / (contact_b_nodes.len() as f64);
            let rf_a = rf[si].get("NFIX_A").copied().unwrap_or([0.0; 3]);
            let rf_g = rf[si].get("NFIX_G").copied().unwrap_or([0.0; 3]);
            (ccx_ux, ccx_uy, rf_a, rf_g)
        });
        let ccx_str = if let Some((ccx_ux, ccx_uy, rf_a, rf_g)) = ccx_check {
            format!(
                "CCX_MORTAR: ux={ccx_ux:+.6} uy={ccx_uy:+.6} RF_A=(Fn={:.1},Ft={:+.1}) RF_G=({:+.1},{:+.1}) | d=(dux={:.6},duy={:.6},dFn={:.1},dFt={:.1})",
                rf_a[1],
                -rf_a[0],
                -rf_g[0],
                -rf_g[1],
                (mean_ux_2b - ccx_ux).abs(),
                (mean_uy_2b - ccx_uy).abs(),
                (s2.result.transmitted_normal_force_n - rf_a[1]).abs(),
                (s2.signed_tangential_force_n[0] - (-rf_a[0])).abs()
            )
        } else {
            "CCX: skipped".into()
        };
        eprintln!(
            "  {:<32} | 2B(conv={} eq={:.2e} act/stk/slp={}/{}/{} ux={:+.6} uy={:+.6} Fn={:7.1} Ft={:+7.1} up_fric={:.6} path={:.6} u_ref={:.6} Wf={:6.2}) | NB(conv={} ux={:+.6} uy={:+.6} up={:.6} u_ref={:.6}) | {}",
            s2.label,
            s2.result.converged,
            s2.result.equilibrium_error_rel,
            s2.diagnostics.active_pairs,
            s2.diagnostics.stick_pairs,
            s2.diagnostics.sliding_pairs,
            mean_ux_2b,
            mean_uy_2b,
            s2.result.transmitted_normal_force_n,
            s2.signed_tangential_force_n[0],
            s2.diagnostics.max_plastic_slip_mm,
            s2.diagnostics.max_cumulative_plastic_slip_path_mm,
            s2.diagnostics.max_stick_origin_shift_mm,
            s2.diagnostics.cumulative_frictional_dissipation_mj,
            sn.result.converged,
            mean_ux_nb,
            mean_uy_nb,
            sn.diagnostics.max_plastic_slip_mm,
            sn.diagnostics.max_stick_origin_shift_mm,
            ccx_str
        );

        // Live ccx_2.23 physical-observable cross-verification on ALL 5 STEPS
        // (comparing reactions RF, displacements U, open gap clearance, and contact status —
        // NOT internal solver state variables).
        if let Some((ccx_ux, ccx_uy, rf_a, rf_g)) = ccx_check {
            let (_, ext_fx, ext_fy) = step_defs[si];
            // Global force equilibrium on live CCX: RF_A + RF_G + F_ext == 0
            assert!(
                (rf_a[0] + rf_g[0] + ext_fx).abs() < 1.0,
                "CCX global Fx balance failed on step {si}"
            );
            assert!(
                (rf_a[1] + rf_g[1] + ext_fy).abs() < 1.0,
                "CCX global Fy balance failed on step {si}"
            );
            // Physical observables match between Hainbuch 2B/NB and live ccx_2.23 MORTAR
            let dux = (mean_ux_2b - ccx_ux).abs();
            let duy = (mean_uy_2b - ccx_uy).abs();
            let dfn = (s2.result.transmitted_normal_force_n - rf_a[1]).abs();
            let dft = (s2.signed_tangential_force_n[0] - (-rf_a[0])).abs();
            assert!(
                dux < 0.001,
                "Step {si} ('{}') ux mismatch vs CCX_MORTAR: HB={mean_ux_2b:.6} vs CCX={ccx_ux:.6} (dux={dux:.6} mm)",
                s2.label
            );
            assert!(
                duy < 0.001,
                "Step {si} ('{}') uy mismatch vs CCX_MORTAR: HB={mean_uy_2b:.6} vs CCX={ccx_uy:.6} (duy={duy:.6} mm)",
                s2.label
            );
            assert!(
                dfn < 25.0,
                "Step {si} ('{}') Fn mismatch vs CCX_MORTAR: HB={:.1} vs CCX={:.1} (dFn={dfn:.1} N)",
                s2.label,
                s2.result.transmitted_normal_force_n,
                rf_a[1]
            );
            assert!(
                dft < 15.0,
                "Step {si} ('{}') signed Ft mismatch vs CCX_MORTAR: HB={:+.1} vs CCX={:+.1} (dFt={dft:.1} N)",
                s2.label,
                s2.signed_tangential_force_n[0],
                -rf_a[0]
            );
            // Contact open/closed status parity
            if si == 1 || si == 2 {
                assert!(
                    ccx_uy > 0.04 && rf_a[1].abs() < 1e-3 && rf_a[0].abs() < 1e-3,
                    "CCX step {si} must be strictly open with zero contact reactions"
                );
            } else {
                assert!(
                    ccx_uy < 0.0 && rf_a[1] > 9_900.0,
                    "CCX step {si} must be closed in compression"
                );
            }
            if si == 3 {
                assert!(
                    rf_a[0].abs() < 10.0,
                    "CCX Step 4 recontact must be traction-free (|Ft| < 10 N), got {:.2} N",
                    -rf_a[0]
                );
            }
        }
    }
    eprintln!(
        "  [SUMMARY] 2B: all_conv={} res_up={:.6} path={:.6} u_ref={:.6} Wf={:.2} mJ | NB: all_conv={} res_up={:.6} path={:.6} u_ref={:.6} Wf={:.2} mJ",
        inc_2b.all_steps_converged,
        inc_2b.max_residual_plastic_slip_mm,
        inc_2b.max_cumulative_plastic_slip_path_mm,
        inc_2b.max_stick_origin_shift_mm,
        inc_2b.cumulative_frictional_dissipation_mj,
        inc_nb.all_steps_converged,
        inc_nb.max_residual_plastic_slip_mm,
        inc_nb.max_cumulative_plastic_slip_path_mm,
        inc_nb.max_stick_origin_shift_mm,
        inc_nb.cumulative_frictional_dissipation_mj
    );

    // Strict assertions across ALL 5 steps for BOTH 2B and NB incremental solvers
    assert!(inc_2b.all_steps_converged, "All 5 2B steps must converge");
    assert!(inc_nb.all_steps_converged, "All 5 NB steps must converge");
    for (si, (s2, sn)) in inc_2b.steps.iter().zip(inc_nb.steps.iter()).enumerate() {
        assert!(
            s2.result.verify_numerical_invariants().is_ok(),
            "2B step {si} ('{}') failed Pillar 2: {:?}",
            s2.label,
            s2.result.verify_numerical_invariants()
        );
        assert!(
            sn.result.verify_numerical_invariants().is_ok(),
            "NB step {si} ('{}') failed Pillar 2: {:?}",
            sn.label,
            sn.result.verify_numerical_invariants()
        );
        // Typed history metadata on every incremental step
        assert_eq!(
            s2.result.contact_history_model,
            CONTACT_HISTORY_MODEL_INCREMENTAL_RETURN_MAPPING
        );
        assert!(s2.result.path_history_supported);
        assert!(s2
            .result
            .contact_model_caveats
            .iter()
            .any(|c| c.id == ASM_CONTACT_INCREMENTAL_SPD_SMALL_SLIDING));
        assert_eq!(
            sn.result.contact_history_model,
            CONTACT_HISTORY_MODEL_INCREMENTAL_RETURN_MAPPING
        );
        assert!(sn.result.path_history_supported);
        // 2B vs NB parity
        assert_eq!(s2.diagnostics.active_pairs, sn.diagnostics.active_pairs);
        assert_eq!(s2.diagnostics.sliding_pairs, sn.diagnostics.sliding_pairs);
        assert!(
            (s2.result.transmitted_normal_force_n - sn.result.total_transmitted_normal_force_n)
                .abs()
                < 2.0,
            "2B vs NB Fn mismatch on step {si}"
        );
        assert!(
            (s2.signed_tangential_force_n[0] - sn.signed_tangential_force_n[0]).abs() < 2.0,
            "2B vs NB signed Ft mismatch on step {si}"
        );
        assert!(
            (s2.diagnostics.max_plastic_slip_mm - sn.diagnostics.max_plastic_slip_mm).abs() < 1e-6,
            "2B vs NB max_plastic_slip_mm mismatch on step {si}"
        );
        assert!(
            (s2.diagnostics.max_cumulative_plastic_slip_path_mm
                - sn.diagnostics.max_cumulative_plastic_slip_path_mm)
                .abs()
                < 1e-6,
            "2B vs NB cumulative slip path mismatch on step {si}"
        );
        assert!(
            (s2.diagnostics.max_stick_origin_shift_mm - sn.diagnostics.max_stick_origin_shift_mm)
                .abs()
                < 1e-6,
            "2B vs NB stick origin shift mismatch on step {si}"
        );
    }

    // Step 1 (Closed Contact, No Slip): active=15, plastic_slip=0, dissipation=0
    let (s1, s2, s3, s4, s5) = (
        &inc_2b.steps[0],
        &inc_2b.steps[1],
        &inc_2b.steps[2],
        &inc_2b.steps[3],
        &inc_2b.steps[4],
    );
    assert_eq!(s1.diagnostics.active_pairs, 15);
    assert_eq!(s1.diagnostics.sliding_pairs, 0);
    assert!((s1.result.transmitted_normal_force_n - fn_close).abs() < 100.0);
    assert_eq!(s1.diagnostics.max_plastic_slip_mm, 0.0);
    assert_eq!(s1.diagnostics.max_cumulative_plastic_slip_path_mm, 0.0);
    assert_eq!(s1.diagnostics.cumulative_frictional_dissipation_mj, 0.0);

    // Step 2 (Normal Unloading -> Gap Open): active=0, Fn=0, Ft=0, plastic_slip=0, dissipation=0
    let uy_s2 = contact_b_nodes
        .iter()
        .map(|&nid| s2.displacements_mm[na.len() + nid][1])
        .fold(f64::INFINITY, f64::min);
    assert_eq!(s2.diagnostics.active_pairs, 0);
    assert_eq!(s2.diagnostics.open_pairs, 15);
    assert!(
        uy_s2 > 0.04,
        "All 15 contact nodes must lift open (>0.04 mm), min uy={uy_s2:.6}"
    );
    assert_eq!(s2.result.transmitted_normal_force_n, 0.0);
    assert_eq!(s2.result.transmitted_tangential_force_n, 0.0);
    assert_eq!(s2.diagnostics.max_plastic_slip_mm, 0.0);
    assert_eq!(s2.diagnostics.max_cumulative_plastic_slip_path_mm, 0.0);
    assert_eq!(s2.diagnostics.cumulative_frictional_dissipation_mj, 0.0);

    // Step 3 (Open-Gap Tangential Translation ~85.7 um):
    // True plastic slip & cumulative path & dissipation MUST stay strictly 0.0 while stick origin
    // shifts by ~85.7 um to guarantee traction-free recontact!
    let ux_s3 = contact_b_nodes
        .iter()
        .map(|&nid| s3.displacements_mm[na.len() + nid][0])
        .sum::<f64>()
        / (contact_b_nodes.len() as f64);
    let uy_s3_min = contact_b_nodes
        .iter()
        .map(|&nid| s3.displacements_mm[na.len() + nid][1])
        .fold(f64::INFINITY, f64::min);
    assert_eq!(s3.diagnostics.active_pairs, 0);
    assert!(
        uy_s3_min > 0.04,
        "Gap must stay strictly open during Step 3, min uy={uy_s3_min:.6}"
    );
    assert!(
        ux_s3 > 0.075 && ux_s3 < 0.100,
        "Expected ~85 um open travel, got {ux_s3:.6}"
    );
    assert_eq!(s3.result.transmitted_normal_force_n, 0.0);
    assert_eq!(s3.result.transmitted_tangential_force_n, 0.0);
    assert_eq!(
        s3.diagnostics.max_plastic_slip_mm, 0.0,
        "Open-gap travel MUST produce strictly ZERO true frictional plastic slip!"
    );
    assert_eq!(
        s3.diagnostics.max_cumulative_plastic_slip_path_mm, 0.0,
        "Open-gap travel MUST produce strictly ZERO cumulative frictional slip path!"
    );
    assert_eq!(
        s3.diagnostics.cumulative_frictional_dissipation_mj, 0.0,
        "Open-gap travel MUST dissipate strictly ZERO frictional energy!"
    );
    assert!(
        (s3.diagnostics.max_stick_origin_shift_mm - ux_s3).abs() < 0.002,
        "Stick origin u_ref must track open-gap offset (~{ux_s3:.6}), got {:.6}",
        s3.diagnostics.max_stick_origin_shift_mm
    );

    // Step 4 (Recontact / Reclose Without Additional Tangential Drive):
    // MUST reclose traction-free (|Ft| ~ 0 N, zero artificial spring pullback!), zero plastic slip,
    // zero dissipation, while holding ux ~ ux_s3!
    let ux_s4 = contact_b_nodes
        .iter()
        .map(|&nid| s4.displacements_mm[na.len() + nid][0])
        .sum::<f64>()
        / (contact_b_nodes.len() as f64);
    assert_eq!(
        s4.diagnostics.active_pairs, 15,
        "All 15 pairs must reclose on Step 4"
    );
    assert_eq!(
        s4.diagnostics.sliding_pairs, 0,
        "Traction-free recontact must have 0 sliding pairs"
    );
    assert!((s4.result.transmitted_normal_force_n - fn_close).abs() < 100.0);
    assert!(
        s4.signed_tangential_force_n[0].abs() < 15.0,
        "Recontact MUST be traction-free (|Ft| < 15 N), got {:.2} N",
        s4.signed_tangential_force_n[0]
    );
    assert!(
        (ux_s4 - ux_s3).abs() < 0.001,
        "Recontact must preserve open-gap tangential position without artificial pullback: s3={ux_s3:.6}, s4={ux_s4:.6}"
    );
    assert_eq!(s4.diagnostics.max_plastic_slip_mm, 0.0);
    assert_eq!(s4.diagnostics.max_cumulative_plastic_slip_path_mm, 0.0);
    assert_eq!(s4.diagnostics.cumulative_frictional_dissipation_mj, 0.0);

    // Step 5 (Subsequent Closed-Contact Shear After Recontact):
    // Full Coulomb slip at Ft = mu * Fn (~2494 N), true plastic slip ~85 um (strictly < ux_s5 ~171 um!),
    // u_ref ~171 um (= open-gap shift + true closed slip), positive frictional dissipation Wf ~ Ft * du_p!
    let ux_s5 = contact_b_nodes
        .iter()
        .map(|&nid| s5.displacements_mm[na.len() + nid][0])
        .sum::<f64>()
        / (contact_b_nodes.len() as f64);
    let expected_true_slip = ux_s5 - ux_s4;
    let f_lim_s5 = mu * s5.result.transmitted_normal_force_n;
    assert_eq!(s5.diagnostics.active_pairs, 15);
    assert_eq!(s5.diagnostics.sliding_pairs, 15);
    assert!(
        (s5.signed_tangential_force_n[0] - f_lim_s5).abs() < 5.0,
        "Step 5 must saturate at Coulomb limit +{f_lim_s5:.1} N, got {:+.1} N",
        s5.signed_tangential_force_n[0]
    );
    assert!(
        (s5.diagnostics.max_plastic_slip_mm - expected_true_slip).abs() < 0.003,
        "Step 5 true plastic slip ({:.6} mm) must equal ONLY closed-contact increment (~{expected_true_slip:.6} mm), NOT total ux ({ux_s5:.6} mm)!",
        s5.diagnostics.max_plastic_slip_mm
    );
    assert!(
        s5.diagnostics.max_stick_origin_shift_mm > s5.diagnostics.max_plastic_slip_mm + 0.070,
        "Stick origin shift ({:.6} mm) must remain strictly distinct from true frictional plastic slip ({:.6} mm) by the ~86 um open-gap shift",
        s5.diagnostics.max_stick_origin_shift_mm,
        s5.diagnostics.max_plastic_slip_mm
    );
    let expected_wf_mj = f_lim_s5 * expected_true_slip;
    assert!(
        (s5.diagnostics.cumulative_frictional_dissipation_mj - expected_wf_mj).abs()
            / expected_wf_mj
            < 0.05,
        "Step 5 frictional dissipation ({:.2} mJ) must match Ft * Delta_u_p_fric (~{expected_wf_mj:.2} mJ)",
        s5.diagnostics.cumulative_frictional_dissipation_mj
    );
    assert!(
        (inc_2b.max_residual_plastic_slip_mm - s5.diagnostics.max_plastic_slip_mm).abs() < 1e-12
    );
    assert!(
        (inc_nb.max_residual_plastic_slip_mm - inc_2b.max_residual_plastic_slip_mm).abs() < 1e-6
    );
    assert!(
        (inc_2b.max_cumulative_plastic_slip_path_mm
            - s5.diagnostics.max_cumulative_plastic_slip_path_mm)
            .abs()
            < 1e-12
    );
    assert!(
        (inc_2b.max_stick_origin_shift_mm - s5.diagnostics.max_stick_origin_shift_mm).abs() < 1e-12
    );

    // Sub-case B: Prior closed slip -> Liftoff -> Open-gap travel -> Recontact -> Reverse shear!
    // Verifies prior true plastic slip is PRESERVED across liftoff (neither zeroed nor inflated by
    // open-gap travel) and cumulative_plastic_slip_path strictly increases on reverse closed slip!
    let prior_slip_steps = vec![
        ContactLoadStep {
            label: "B1_ClosedSlip_+4500N".into(),
            nodal_forces_n: make_loads(4_500.0, -fn_close),
            bolt_pretension_n: 0.0,
        },
        ContactLoadStep {
            label: "B2_Liftoff_OpenMove_-1000N".into(),
            nodal_forces_n: make_loads(-1_000.0, fy_open),
            bolt_pretension_n: 0.0,
        },
        ContactLoadStep {
            label: "B3_Recontact_TractionFree".into(),
            nodal_forces_n: make_loads(-1_000.0, -fn_close),
            bolt_pretension_n: 0.0,
        },
        ContactLoadStep {
            label: "B4_ReverseClosedSlip_-4500N".into(),
            nodal_forces_n: make_loads(-4_500.0, -fn_close),
            bolt_pretension_n: 0.0,
        },
    ];
    let prior_2b = solve_multibody_contact_fem_incremental(&mb_input, &prior_slip_steps, 200.0)
        .expect("prior-slip liftoff recontact 2B");
    let prior_nb = solve_nbody_contact_fem_incremental(&nb_input, &prior_slip_steps, 200.0)
        .expect("prior-slip liftoff recontact NB");
    assert!(prior_2b.all_steps_converged && prior_nb.all_steps_converged);
    let b1 = &prior_2b.steps[0];
    let b2 = &prior_2b.steps[1];
    let b3 = &prior_2b.steps[2];
    let b4 = &prior_2b.steps[3];
    assert!(b1.diagnostics.max_plastic_slip_mm > 0.14);
    assert_eq!(b2.diagnostics.active_pairs, 0);
    assert!(
        (b2.diagnostics.max_plastic_slip_mm - b1.diagnostics.max_plastic_slip_mm).abs() < 1e-12,
        "Open-gap travel after prior slip MUST freeze u_p_fric exactly (neither erase nor inflate)"
    );
    assert!(
        (b2.diagnostics.max_cumulative_plastic_slip_path_mm
            - b1.diagnostics.max_cumulative_plastic_slip_path_mm)
            .abs()
            < 1e-12
    );
    assert_eq!(b2.diagnostics.step_frictional_dissipation_mj, 0.0);
    assert_eq!(b3.diagnostics.active_pairs, 15);
    assert!(
        b3.signed_tangential_force_n[0].abs() < 15.0,
        "Recontact after open move in opposite direction MUST be traction-free, got {:+.2} N",
        b3.signed_tangential_force_n[0]
    );
    assert!(
        b4.diagnostics.max_cumulative_plastic_slip_path_mm
            > b1.diagnostics.max_cumulative_plastic_slip_path_mm + 0.070,
        "Reverse closed slip after recontact must strictly increase cumulative sliding path"
    );
    assert!(
        b4.diagnostics.max_plastic_slip_mm < b4.diagnostics.max_cumulative_plastic_slip_path_mm - 0.10,
        "Vectorial net plastic slip ({:.5}) must be smaller than scalar cumulative path ({:.5}) after forward+reverse slip",
        b4.diagnostics.max_plastic_slip_mm,
        b4.diagnostics.max_cumulative_plastic_slip_path_mm
    );
    assert!(
        (prior_2b.max_cumulative_plastic_slip_path_mm
            - prior_nb.max_cumulative_plastic_slip_path_mm)
            .abs()
            < 1e-6
    );

    // Sub-case C: Desktop/MCP Typed Non-History Metadata & Snapshot-Bound Incremental Entry Point
    let ctx = JobContext::new();
    let (doc_a, build_a) = build_box_part(
        "HistBlockA",
        40.0,
        40.0,
        25.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let (doc_b, build_b) = build_box_part(
        "HistBlockB",
        40.0,
        40.0,
        25.0,
        MaterialKind::AlloySteel42CrMo4,
    );
    let solid_b = build_b.solid.as_ref().expect("solid_b");
    let snap = MultiBodyContactSnapshot::capture_for_document_and_mates(
        &doc_a,
        &build_a,
        identity_transform_4x4(),
        &[ContactBodyInput {
            name: &doc_b.name,
            solid: solid_b,
            mesh: &build_b.mesh,
            mass_props: &build_b.mass_props,
            material: doc_b.material,
            world_transform_4x4: translation_transform_4x4([0.0, 25.0, 0.0]),
            explicit_provenance: None,
        }],
    )
    .expect("capture history audit snapshot");
    let cfg = MultiBodyContactFemConfig::from_fem_config(
        FemConfig {
            grid_resolution: 4,
            fixed_side: BoundarySide::BottomY,
            load_side: BoundarySide::TopY,
            force_n: [1_000.0, -20_000.0, 0.0],
            material: MaterialKind::AlloySteel42CrMo4,
            mesher: FemMesherKind::ConformalTet4Gmsh,
            ..Default::default()
        },
        ContactMode::FrictionalCompressionOnly { friction_mu: 0.25 },
        [0.0, 1.0, 0.0],
        0.5,
        0.0,
    );
    let mono_2b = run_multibody_contact_on_snapshot(&snap, &cfg, &ctx).expect("mono 2B snapshot");
    let mono_nb = run_nbody_contact_on_snapshot(&snap, &cfg, &ctx).expect("mono NB snapshot");
    assert_eq!(
        mono_2b.contact_history_model,
        CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED
    );
    assert!(!mono_2b.path_history_supported);
    assert!(mono_2b
        .contact_model_caveats
        .iter()
        .any(|c| c.id == ASM_CONTACT_REGULARIZED_MONOTONIC));
    assert_eq!(
        mono_nb.contact_history_model,
        CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED
    );
    assert!(!mono_nb.path_history_supported);
    assert!(mono_nb
        .contact_model_caveats
        .iter()
        .any(|c| c.id == ASM_CONTACT_REGULARIZED_MONOTONIC));

    // Verify exact MCP JSON serialization (`session.rs:7103` pattern: `serde_json::to_value(&nr)`)
    let mcp_json = serde_json::to_value(&mono_nb).expect("serialize NBodyContactResult to JSON");
    assert_eq!(
        mcp_json
            .get("contact_history_model")
            .and_then(|v| v.as_str()),
        Some(CONTACT_HISTORY_MODEL_MONOTONIC_REGULARIZED)
    );
    assert_eq!(
        mcp_json
            .get("path_history_supported")
            .and_then(|v| v.as_bool()),
        Some(false)
    );
    assert!(
        mcp_json
            .get("contact_model_caveats")
            .and_then(|v| v.as_array())
            .is_some_and(|arr| !arr.is_empty()),
        "MCP JSON MUST include explicit contact_model_caveats"
    );

    // Tampering path_history_supported from false -> true MUST break cryptographic integrity!
    let mut forged_nb = mono_nb.clone();
    forged_nb.path_history_supported = true;
    assert!(
        !forged_nb.verify_integrity(),
        "Tampering path_history_supported on a sealed single-shot result MUST fail integrity check"
    );
    let mut forged_2b = mono_2b.clone();
    forged_2b.contact_history_model = CONTACT_HISTORY_MODEL_INCREMENTAL_RETURN_MAPPING.into();
    assert!(
        !forged_2b.verify_integrity(),
        "Tampering contact_history_model on a sealed single-shot result MUST fail integrity check"
    );

    // Snapshot-bound incremental entry point (`run_incremental_nbody_contact_on_snapshot`)
    let snap_inc = run_incremental_nbody_contact_on_snapshot(
        &snap,
        &cfg,
        &[
            SnapshotContactLoadStep {
                label: "Preload".into(),
                force_n: [0.0, -20_000.0, 0.0],
                bolt_pretension_n: 0.0,
            },
            SnapshotContactLoadStep {
                label: "ShearStick".into(),
                force_n: [1_500.0, -20_000.0, 0.0],
                bolt_pretension_n: 0.0,
            },
        ],
        &ctx,
    )
    .expect("snapshot incremental N-body contact");
    assert!(snap_inc.all_steps_converged);
    assert_eq!(snap_inc.steps.len(), 2);
    assert!(snap_inc.steps[1].result.path_history_supported);
    assert_eq!(
        snap_inc.steps[1].result.contact_history_model,
        CONTACT_HISTORY_MODEL_INCREMENTAL_RETURN_MAPPING
    );
    assert!(snap_inc.steps[1]
        .result
        .verify_numerical_invariants()
        .is_ok());

    let _ = std::fs::remove_dir_all(&work_dir);
}
