//! Cycle 11 Core Design-to-Evidence Workflow Lab (`Hainbuch_Spannflansch_DN110` R1.0 copy).
//!
//! Strictly executes Blueprint §4 on an in-memory disposable copy of built-in
//! `PartDocument::sample_hainbuch_flange()` (`Flansch_H = 18 mm`, `R1.0 mm` fillet, 10 features)
//! — NEVER `examples/spannflansch_dn110.hcad` (`R2.0 mm`, 11 features):
//! - Step A: Baseline `Flansch_H = 18 mm` live Gmsh Tet10 solve + attach -> `Valid`,
//!   `tet10_jacobian_cert` `N/0/0`, `concept_design` allowed, `industrial_release` BLOCKED.
//! - Step B: Synthetic edit `Flansch_H: 18 -> 20 mm` PLUS load-only, material, and mesh-config
//!   mutations WITHOUT remeshing -> immediate `EvidenceStatus::Stale` and `release_allowed == false`.
//! - Step C: Fresh live Gmsh Tet10 solve on `Flansch_H = 20 mm` under identical declared
//!   material/load-case/mesh config -> distinct hashes (`H20 != H18`), `bbox_y = 48.0 mm`,
//!   measured `18 mm` vs `20 mm` comparison, `Valid`, `industrial_release` still BLOCKED.
//! - Step D1: Cold `.hcad` & `.hcproj` Save/Reopen + zero self-invalidation (`ContentHash::from_json`
//!   100% invariant) + on-disk `Flansch_H = 21` tamper -> `Stale` + 1-byte evidence tamper in
//!   `.hcad` and `.hcproj` -> fail-closed rejection.
//! - Step D2: Undo (`20 -> 18 mm`) & Redo (`18 -> 20 mm`) revision-keyed ledger switching restoring
//!   ONLY the exact live revision as `Valid` while explicitly marking the other archived revision `Stale`.

use flate2::write::DeflateEncoder;
use flate2::Compression;
use hainbuch_core::document::PartDocument;
use hainbuch_core::drawing::sha256_hex;
use hainbuch_core::engineering::{EngineeringScenario, Rpm};
use hainbuch_core::evidence::{
    compute_document_model_hash, ContentHash, EngineeringEvidenceGraph, EvidenceStatus,
    FemStaleReason, FemSyncStatus, PersistedEvidenceEnvelope, StructuralFemLedgerEntry,
    StructuralFemRevisionLedger, ValidationLevel, ValidationPolicy, HCAD_EVIDENCE_ENVELOPE_KEY,
    HCPROJ_EVIDENCE_ENTRY_PATH, NODE_STRUCTURAL_FEM, STRUCTURAL_FEM_LEDGER_CAPACITY,
};
use hainbuch_core::fem::{
    capture_fem_model_binding, find_gmsh_binary, run_fem_analysis_for_document, BoundarySide,
    FemConfig, FemMesherKind, FemStatus, FEM_INTEGRITY_SCHEMA_VERSION,
};
use hainbuch_core::history::UndoHistory;
use hainbuch_core::job::JobContext;
use hainbuch_core::project::{ProjectManifest, ProjectPackage};
use hainbuch_core::MaterialKind;
use hainbuch_kernel::{RenderMesh, SurfaceKind};
use std::collections::BTreeMap;
use std::io::Write;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

static LAB_DIR_COUNTER: AtomicU64 = AtomicU64::new(0);

struct CleanupDir(PathBuf);

impl CleanupDir {
    fn new(tag: &str) -> Self {
        let id = LAB_DIR_COUNTER.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_design_to_evidence_lab_{tag}_{}_{id}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp lab dir");
        Self(dir)
    }
}

impl Drop for CleanupDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn declared_flange_fem_config() -> FemConfig {
    FemConfig {
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        fixed_face_ids: Vec::new(),
        load_face_ids: Vec::new(),
        fixed_refs: Vec::new(),
        load_refs: Vec::new(),
        force_n: [4000.0, -6000.0, 2000.0],
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet10Gmsh,
    }
}

/// Blueprint §3.3 low-speed static screening scenario on unmodified `sample_hainbuch_flange()`
/// (`operating_rpm = 30 rpm`, empirically verified below the ISO 21940-11 G2.5 threshold for the
/// single asymmetric keyway) so all 5 baseline nodes + `NODE_STRUCTURAL_FEM` pass cleanly without
/// altering the R1.0 geometry, enabling end-to-end `release_allowed: true -> false (Stale) -> true`.
fn declared_screening_scenario() -> EngineeringScenario {
    EngineeringScenario {
        operating_rpm: Rpm(30.0),
        ..Default::default()
    }
}

fn declared_concept_fem_policy() -> ValidationPolicy {
    let mut pol = ValidationPolicy::concept_design();
    pol.require_verified_fem = true;
    pol.forbid_voxel_fem_fallback = true;
    pol
}

/// Finds the primary planar faces selected by `BottomY` (`y ≈ y_min`, `normal.y < -0.95`) and
/// `TopY` (`y ≈ y_max`, `normal.y > +0.95`) so we can prove geometric face-role equivalence across
/// `Flansch_H = 18 mm` and `Flansch_H = 20 mm`.
fn inspect_boundary_face_roles(
    mesh: &RenderMesh,
    y_min: f64,
    y_max: f64,
) -> (f64, usize, f64, usize) {
    let mut bottom_area = 0.0_f64;
    let mut bottom_count = 0usize;
    let mut top_area = 0.0_f64;
    let mut top_count = 0usize;
    for f in &mesh.faces {
        if f.surface_type != SurfaceKind::Plane {
            continue;
        }
        let c = f.centroid_world_f64();
        if f.normal[1] < -0.95 && (c[1] - y_min).abs() < 0.25 {
            bottom_area += f.area_mm2;
            bottom_count += 1;
        }
        if f.normal[1] > 0.95 && (c[1] - y_max).abs() < 0.25 {
            top_area += f.area_mm2;
            top_count += 1;
        }
    }
    (bottom_area, bottom_count, top_area, top_count)
}

fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

fn build_zip_from_entries(entries: &[(String, Vec<u8>)]) -> Vec<u8> {
    let count = entries.len() as u16;
    let mut out = Vec::new();
    let mut central = Vec::new();
    for (name, data) in entries {
        let mut enc = DeflateEncoder::new(Vec::new(), Compression::fast());
        enc.write_all(data).expect("deflate write");
        let payload = enc.finish().expect("deflate finish");
        let name_b = name.as_bytes();
        let crc = crc32_ieee(data);
        let comp_size = payload.len() as u32;
        let uncomp_size = data.len() as u32;
        let local_offset = out.len() as u32;

        // Local file header
        out.extend_from_slice(&0x0403_4B50u32.to_le_bytes());
        out.extend_from_slice(&20u16.to_le_bytes());
        out.extend_from_slice(&0x0800u16.to_le_bytes());
        out.extend_from_slice(&8u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0x5421u16.to_le_bytes());
        out.extend_from_slice(&crc.to_le_bytes());
        out.extend_from_slice(&comp_size.to_le_bytes());
        out.extend_from_slice(&uncomp_size.to_le_bytes());
        out.extend_from_slice(&(name_b.len() as u16).to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(name_b);
        out.extend_from_slice(&payload);

        // Central directory header
        central.extend_from_slice(&0x0201_4B50u32.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes());
        central.extend_from_slice(&20u16.to_le_bytes());
        central.extend_from_slice(&0x0800u16.to_le_bytes());
        central.extend_from_slice(&8u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0x5421u16.to_le_bytes());
        central.extend_from_slice(&crc.to_le_bytes());
        central.extend_from_slice(&comp_size.to_le_bytes());
        central.extend_from_slice(&uncomp_size.to_le_bytes());
        central.extend_from_slice(&(name_b.len() as u16).to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u16.to_le_bytes());
        central.extend_from_slice(&0u32.to_le_bytes());
        central.extend_from_slice(&local_offset.to_le_bytes());
        central.extend_from_slice(name_b);
    }
    let cd_offset = out.len() as u32;
    let cd_size = central.len() as u32;
    out.extend_from_slice(&central);

    // EOCD
    out.extend_from_slice(&0x0605_4B50u32.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&count.to_le_bytes());
    out.extend_from_slice(&cd_size.to_le_bytes());
    out.extend_from_slice(&cd_offset.to_le_bytes());
    out.extend_from_slice(&0u16.to_le_bytes());
    out
}

#[test]
fn design_to_evidence_dn110_r1_18mm_to_20mm_full_workflow_live_gmsh() {
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").ok().as_deref() == Some("1");
    let gmsh_bin = find_gmsh_binary();
    if gmsh_bin.is_none() {
        assert!(
            !require_gmsh,
            "HAINBUCH_REQUIRE_GMSH=1 is set, but Gmsh binary was not found!"
        );
        eprintln!("[SKIP] Gmsh not installed and HAINBUCH_REQUIRE_GMSH!=1");
        return;
    }

    let tmp = CleanupDir::new("dn110_e2e");
    let deflection = 0.25_f64;
    let cfg = declared_flange_fem_config();
    let sc = declared_screening_scenario();
    let pol_concept = declared_concept_fem_policy();
    let pol_industrial = ValidationPolicy::industrial_release();
    let ctx = JobContext::new();

    // =========================================================================
    // STRICT TARGET IDENTITY: built-in sample_hainbuch_flange() (DN110 R1.0)
    // =========================================================================
    let mut doc = PartDocument::sample_hainbuch_flange();
    assert_eq!(doc.name, "Hainbuch_Spannflansch_DN110");
    assert_eq!(doc.material, MaterialKind::AlloySteel42CrMo4);
    assert_eq!(
        doc.features.len(),
        10,
        "Must be built-in sample_hainbuch_flange() (10 features, R1.0), NOT examples/spannflansch_dn110.hcad (11 features, R2.0)"
    );
    assert_eq!(
        doc.parameters
            .iter()
            .find(|p| p.name == "Flansch_H")
            .map(|p| p.expr.as_str()),
        Some("18")
    );
    assert_eq!(
        doc.parameters
            .iter()
            .find(|p| p.name == "Verrundung_R")
            .map(|p| p.expr.as_str()),
        Some("1.0")
    );

    let mut history = UndoHistory::default();

    // =========================================================================
    // STEP A: Baseline Flansch_H = 18 mm -> Fresh Live Tet10 Solve -> Attach
    // =========================================================================
    let build18 = doc.rebuild(deflection);
    assert!(
        !build18.geometry_stale && build18.solid.is_some(),
        "18 mm rebuild must produce a clean B-Rep solid: {:?}",
        build18.diagnostics
    );
    let bbox18_y = build18.mass_props.bbox_max[1] - build18.mass_props.bbox_min[1];
    assert!(
        (bbox18_y - 46.0).abs() < 1e-3,
        "Baseline DN110 R1.0 height must be 46.0 mm, got {bbox18_y:.6}"
    );
    let (bot_area_18, bot_cnt_18, top_area_18, top_cnt_18) = inspect_boundary_face_roles(
        &build18.mesh,
        build18.mass_props.bbox_min[1],
        build18.mass_props.bbox_max[1],
    );
    assert!(bot_cnt_18 >= 1 && bot_area_18 > 4_000.0);
    assert!(top_cnt_18 >= 1 && top_area_18 > 1_000.0);

    let h18_model = compute_document_model_hash(&doc, &build18);
    let bind18 = capture_fem_model_binding(&doc, &build18).expect("bind 18 mm");
    let mass18_kg = build18.mass_props.volume_mm3 * doc.material.density_g_cm3() * 1e-6;

    let fem18 = run_fem_analysis_for_document(&doc, &build18, &cfg, &ctx)
        .expect("Step A 18 mm live Gmsh Tet10 solve");
    assert_eq!(
        fem18.status,
        FemStatus::Valid,
        "18 mm FEM errors: {:?}",
        fem18.errors
    );
    assert!(fem18.verify_integrity());
    assert!(fem18.verify_numerical_invariants().valid);
    let cert18 = fem18.integrity.as_ref().expect("18 mm v3 cert");
    assert_eq!(cert18.schema_version, FEM_INTEGRITY_SCHEMA_VERSION);
    let t10_18 = cert18
        .tet10_jacobian_cert
        .expect("Tet10 Bernstein Jacobian cert required");
    assert!(
        t10_18.all_certified_positive(),
        "Step A Tet10 cert must be N/0/0: {t10_18:?}"
    );
    assert_eq!(t10_18.certified_positive_elements, fem18.num_elements);
    assert_eq!(t10_18.certified_inverted_elements, 0);
    assert_eq!(t10_18.inconclusive_elements, 0);
    assert!(t10_18.min_bernstein_lb > 0.0);

    let mut graph = EngineeringEvidenceGraph::build(&doc, &build18, &sc);
    let key18 = graph
        .attach_fem_evidence_to_ledger(&doc, &build18, &fem18, &cfg, 1.5)
        .expect("Step A attach_fem_evidence_to_ledger");
    assert_eq!(key18.model_hash, h18_model);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid
    );
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].validation,
        ValidationLevel::NumericalSimulation
    );

    // G5 Telemetry assertions in NODE_STRUCTURAL_FEM.key_metrics & structural_fem_telemetry()
    let km18 = &graph.nodes[NODE_STRUCTURAL_FEM].key_metrics;
    assert_eq!(
        km18.get("tet10_certified_positive").copied(),
        Some(t10_18.certified_positive_elements as f64)
    );
    assert_eq!(km18.get("tet10_certified_inverted").copied(), Some(0.0));
    assert_eq!(km18.get("tet10_inconclusive").copied(), Some(0.0));
    assert_eq!(
        km18.get("tet10_min_bernstein_lb").copied(),
        Some(t10_18.min_bernstein_lb)
    );
    assert_eq!(
        km18.get("tet10_fast_affine").copied(),
        Some(t10_18.fast_affine_elements as f64)
    );
    assert_eq!(
        km18.get("tet10_subdivided").copied(),
        Some(t10_18.subdivided_elements as f64)
    );
    assert_eq!(km18.get("num_dofs").copied(), Some(fem18.num_dofs as f64));
    assert_eq!(km18.get("meshing_ms").copied(), Some(fem18.meshing_ms));
    assert_eq!(km18.get("solve_ms").copied(), Some(fem18.solve_ms));
    assert_eq!(km18.get("elapsed_ms").copied(), Some(fem18.elapsed_ms));
    assert!((km18["brep_mass_kg"] - mass18_kg).abs() < 1e-9);

    let tel18 = graph
        .structural_fem_telemetry()
        .expect("Step A structural_fem_telemetry");
    assert!(!tel18.externally_physically_validated);
    assert_eq!(tel18.validation, ValidationLevel::NumericalSimulation);
    assert_eq!(
        tel18.model_revision_sha256.as_deref(),
        Some(h18_model.as_str())
    );
    assert_eq!(tel18.brep_solid_sha256, bind18.brep_solid_sha256());
    assert_eq!(tel18.bc_provenance_sha256, cert18.bc_provenance_sha256);
    assert_eq!(tel18.certificate_sha256, cert18.certificate_sha256);

    let dec18_concept = graph.evaluate_release(&pol_concept);
    assert!(
        dec18_concept.release_allowed,
        "Step A concept_design release must be allowed: {:?}",
        dec18_concept.policy_report.violations
    );
    let dec18_ind = graph.evaluate_release(&pol_industrial);
    assert!(
        !dec18_ind.release_allowed,
        "Step A industrial_release MUST stay BLOCKED for software-only FEM"
    );
    assert!(
        dec18_ind
            .policy_report
            .violations
            .iter()
            .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "VALIDATION_LEVEL_TOO_LOW"),
        "Step A industrial_release MUST report VALIDATION_LEVEL_TOO_LOW on NODE_STRUCTURAL_FEM: {:?}",
        dec18_ind.policy_report.violations
    );

    // =========================================================================
    // STEP B: Load-Only, Mesh-Config, Material, AND Flansch_H 18 -> 20 mm
    //         Mutations WITHOUT Re-Meshing -> Immediate Stale & Blocked!
    // =========================================================================
    // B1: Load-only mutation (force_n changed without remesh)
    let mut cfg_load_mut = cfg.clone();
    cfg_load_mut.force_n = [5500.0, -6000.0, 2000.0];
    let sync_load = graph.sync_fem_evidence_for_live_model(
        &doc,
        &build18,
        Some(&cfg_load_mut),
        &sc,
        &pol_concept,
    );
    assert_eq!(sync_load.status, FemSyncStatus::Stale);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Stale
    );
    assert!(!graph.release_allowed);
    assert!(!sync_load.release_decision.release_allowed);
    assert!(sync_load
        .stale_reasons
        .contains(&FemStaleReason::LoadOrBoundaryChanged));
    assert!(sync_load
        .release_decision
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "STALE_EVIDENCE"));
    assert!(sync_load
        .release_decision
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_BC_BINDING_MISMATCH"));

    // B2: Mesh-config mutation (grid_resolution 6 -> 8 AND mesher Tet10 -> Tet4 without remesh)
    let mut cfg_res_mut = cfg.clone();
    cfg_res_mut.grid_resolution = 8;
    let sync_res = graph.sync_fem_evidence_for_live_model(
        &doc,
        &build18,
        Some(&cfg_res_mut),
        &sc,
        &pol_concept,
    );
    assert_eq!(sync_res.status, FemSyncStatus::Stale);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Stale
    );
    assert!(!sync_res.release_decision.release_allowed);
    assert!(sync_res
        .stale_reasons
        .contains(&FemStaleReason::MeshConfigChanged));

    let mut cfg_mesher_mut = cfg.clone();
    cfg_mesher_mut.mesher = FemMesherKind::ConformalTet4Gmsh;
    let sync_mesher = graph.sync_fem_evidence_for_live_model(
        &doc,
        &build18,
        Some(&cfg_mesher_mut),
        &sc,
        &pol_concept,
    );
    assert_eq!(sync_mesher.status, FemSyncStatus::Stale);
    assert!(!sync_mesher.release_decision.release_allowed);
    assert!(sync_mesher
        .stale_reasons
        .contains(&FemStaleReason::MeshConfigChanged));

    // B3: Material mutation on doc (AlloySteel42CrMo4 -> Aluminum6061) without remesh
    let mut doc_alu = doc.clone();
    doc_alu.material = MaterialKind::Aluminum6061;
    let build_alu = doc_alu.rebuild(deflection);
    let mut cfg_alu = cfg.clone();
    cfg_alu.material = MaterialKind::Aluminum6061;
    let sync_mat = graph.sync_fem_evidence_for_live_model(
        &doc_alu,
        &build_alu,
        Some(&cfg_alu),
        &sc,
        &pol_concept,
    );
    assert_eq!(sync_mat.status, FemSyncStatus::Stale);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Stale
    );
    assert!(!sync_mat.release_decision.release_allowed);
    assert!(sync_mat
        .stale_reasons
        .contains(&FemStaleReason::MaterialChanged));

    // Restore original 18 mm steel + original cfg -> ledger cleanly restores H18!
    let sync_restore_18 =
        graph.sync_fem_evidence_for_live_model(&doc, &build18, Some(&cfg), &sc, &pol_concept);
    assert_eq!(sync_restore_18.status, FemSyncStatus::RestoredFromLedger);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid
    );
    assert!(sync_restore_18.release_decision.release_allowed);

    // B4: Parametric geometry edit Flansch_H: 18 -> 20 mm (pushed onto UndoHistory first!)
    history.push(doc.clone());
    doc.set_parameter("Flansch_H", "20", "mm", "Flanschhoehe");
    let build20 = doc.rebuild(deflection);
    assert!(
        !build20.geometry_stale && build20.solid.is_some(),
        "20 mm rebuild must produce a clean B-Rep solid: {:?}",
        build20.diagnostics
    );
    let bbox20_y = build20.mass_props.bbox_max[1] - build20.mass_props.bbox_min[1];
    assert!(
        (bbox20_y - 48.0).abs() < 1e-3,
        "Edited DN110 R1.0 height must be 48.0 mm, got {bbox20_y:.6}"
    );
    // Verify equivalent geometric face roles across 18 mm and 20 mm (identical BottomY flange face
    // area and identical TopY hub face area; only shifted by +2.0 mm in Y!)
    let (bot_area_20, bot_cnt_20, top_area_20, top_cnt_20) = inspect_boundary_face_roles(
        &build20.mesh,
        build20.mass_props.bbox_min[1],
        build20.mass_props.bbox_max[1],
    );
    assert_eq!(bot_cnt_20, bot_cnt_18);
    assert_eq!(top_cnt_20, top_cnt_18);
    assert!(
        (bot_area_20 - bot_area_18).abs() / bot_area_18 < 1e-3,
        "BottomY mounting face area must be equivalent across 18 mm ({bot_area_18:.3}) and 20 mm ({bot_area_20:.3})"
    );
    assert!(
        (top_area_20 - top_area_18).abs() / top_area_18 < 1e-3,
        "TopY hub loaded face area must be equivalent across 18 mm ({top_area_18:.3}) and 20 mm ({top_area_20:.3})"
    );

    let h20_model = compute_document_model_hash(&doc, &build20);
    let bind20 = capture_fem_model_binding(&doc, &build20).expect("bind 20 mm");
    assert_ne!(h20_model, h18_model, "H20 model_hash MUST differ from H18");
    assert_ne!(
        bind20.brep_solid_sha256(),
        bind18.brep_solid_sha256(),
        "H20 brep_solid_sha256 MUST differ from H18"
    );

    let sync_b4 =
        graph.sync_fem_evidence_for_live_model(&doc, &build20, Some(&cfg), &sc, &pol_concept);
    assert_eq!(sync_b4.status, FemSyncStatus::Stale);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Stale
    );
    assert!(!graph.release_allowed);
    assert!(!sync_b4.release_decision.release_allowed);
    assert!(sync_b4
        .stale_reasons
        .contains(&FemStaleReason::ModelGeometryChanged));
    assert!(sync_b4
        .release_decision
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "STALE_EVIDENCE"));
    assert!(sync_b4
        .release_decision
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_MODEL_BINDING_MISMATCH"));
    assert!(sync_b4
        .release_decision
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "FEM_BREP_SOLID_BINDING_MISMATCH"));
    // Negative check: attempting to re-attach old 18 mm FEM onto 20 mm MUST fail closed!
    assert!(
        graph
            .attach_fem_evidence_to_ledger(&doc, &build20, &fem18, &cfg, 1.5)
            .is_err(),
        "Re-attaching 18 mm FEM onto 20 mm geometry MUST fail closed"
    );

    // =========================================================================
    // STEP C: Fresh Live Tet10 Solve on Flansch_H = 20 mm -> Attach -> Verify
    // =========================================================================
    let mass20_kg = build20.mass_props.volume_mm3 * doc.material.density_g_cm3() * 1e-6;
    assert!(
        mass20_kg > mass18_kg,
        "20 mm flange mass ({mass20_kg:.6} kg) must exceed 18 mm ({mass18_kg:.6} kg)"
    );
    let fem20 = run_fem_analysis_for_document(&doc, &build20, &cfg, &ctx)
        .expect("Step C 20 mm live Gmsh Tet10 solve");
    assert_eq!(
        fem20.status,
        FemStatus::Valid,
        "20 mm FEM errors: {:?}",
        fem20.errors
    );
    assert!(fem20.verify_integrity());
    assert!(fem20.verify_numerical_invariants().valid);
    let cert20 = fem20.integrity.as_ref().expect("20 mm v3 cert");
    assert_eq!(cert20.schema_version, FEM_INTEGRITY_SCHEMA_VERSION);
    assert_ne!(cert20.volume_mesh_sha256, cert18.volume_mesh_sha256);
    assert_ne!(cert20.certificate_sha256, cert18.certificate_sha256);
    let t10_20 = cert20
        .tet10_jacobian_cert
        .expect("Step C Tet10 Bernstein cert required");
    assert!(
        t10_20.all_certified_positive(),
        "Step C Tet10 cert must be N/0/0: {t10_20:?}"
    );
    assert_eq!(t10_20.certified_positive_elements, fem20.num_elements);
    assert_eq!(t10_20.certified_inverted_elements, 0);
    assert_eq!(t10_20.inconclusive_elements, 0);

    let key20 = graph
        .attach_fem_evidence_to_ledger(&doc, &build20, &fem20, &cfg, 1.5)
        .expect("Step C attach_fem_evidence_to_ledger");
    assert_eq!(key20.model_hash, h20_model);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid
    );
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].validation,
        ValidationLevel::NumericalSimulation
    );
    let dec20_concept = graph.evaluate_release(&pol_concept);
    assert!(
        dec20_concept.release_allowed,
        "Step C concept_design release must pass: {:?}",
        dec20_concept.policy_report.violations
    );
    let dec20_ind = graph.evaluate_release(&pol_industrial);
    assert!(
        !dec20_ind.release_allowed,
        "Step C industrial_release MUST remain BLOCKED for software-only FEM"
    );
    assert!(dec20_ind
        .policy_report
        .violations
        .iter()
        .any(|v| v.node_id == NODE_STRUCTURAL_FEM && v.code == "VALIDATION_LEVEL_TOO_LOW"));

    let statuses_c = graph.structural_fem_ledger_statuses();
    assert_eq!(statuses_c.len(), 2, "Ledger must preserve both H18 and H20");
    assert!(statuses_c
        .iter()
        .any(|s| s.key == key20 && s.is_active && s.status == EvidenceStatus::Valid));
    assert!(statuses_c
        .iter()
        .any(|s| s.key == key18 && !s.is_active && s.status == EvidenceStatus::Stale));

    let tel20 = graph
        .structural_fem_telemetry()
        .expect("Step C structural_fem_telemetry");
    println!(
        "\n=== CYCLE 11 MEASURED DESIGN-TO-EVIDENCE COMPARISON (DN110 R1.0, Tet10 res=6, F=[4000,-6000,2000] N) ===\n\
         Flansch_H=18 mm: model={} brep={} bbox_y={:.3} mm vol={:.2} mm^3 mass={:.6} kg elems={} nodes={} dofs={} cert={}/{}/{} (lb={:.4e}, fast={}, sub={}) u_max={:.6} mm vm_max={:.4} MPa sf_guard={:.3} eq={:.4e}/{:.4e} mesh={:.1} ms solve={:.1} ms total={:.1} ms\n\
         Flansch_H=20 mm: model={} brep={} bbox_y={:.3} mm vol={:.2} mm^3 mass={:.6} kg elems={} nodes={} dofs={} cert={}/{}/{} (lb={:.4e}, fast={}, sub={}) u_max={:.6} mm vm_max={:.4} MPa sf_guard={:.3} eq={:.4e}/{:.4e} mesh={:.1} ms solve={:.1} ms total={:.1} ms\n\
         Delta (20-18):   d_bbox_y={:+.3} mm d_mass={:+.6} kg d_u_max={:+.6} mm d_vm_max={:+.4} MPa\n",
        &h18_model.as_str()[..12],
        &bind18.brep_solid_sha256()[..12],
        bbox18_y,
        build18.mass_props.volume_mm3,
        mass18_kg,
        fem18.num_elements,
        fem18.num_nodes,
        fem18.num_dofs,
        t10_18.certified_positive_elements,
        t10_18.certified_inverted_elements,
        t10_18.inconclusive_elements,
        t10_18.min_bernstein_lb,
        t10_18.fast_affine_elements,
        t10_18.subdivided_elements,
        fem18.max_displacement_mm,
        fem18.max_von_mises_mpa,
        tel18.guard_banded_safety_factor,
        fem18.equilibrium_error_rel,
        fem18.moment_equilibrium_error_rel,
        fem18.meshing_ms,
        fem18.solve_ms,
        fem18.elapsed_ms,
        &h20_model.as_str()[..12],
        &bind20.brep_solid_sha256()[..12],
        bbox20_y,
        build20.mass_props.volume_mm3,
        mass20_kg,
        fem20.num_elements,
        fem20.num_nodes,
        fem20.num_dofs,
        t10_20.certified_positive_elements,
        t10_20.certified_inverted_elements,
        t10_20.inconclusive_elements,
        t10_20.min_bernstein_lb,
        t10_20.fast_affine_elements,
        t10_20.subdivided_elements,
        fem20.max_displacement_mm,
        fem20.max_von_mises_mpa,
        tel20.guard_banded_safety_factor,
        fem20.equilibrium_error_rel,
        fem20.moment_equilibrium_error_rel,
        fem20.meshing_ms,
        fem20.solve_ms,
        fem20.elapsed_ms,
        bbox20_y - bbox18_y,
        mass20_kg - mass18_kg,
        fem20.max_displacement_mm - fem18.max_displacement_mm,
        fem20.max_von_mises_mpa - fem18.max_von_mises_mpa,
    );

    // =========================================================================
    // STEP D1: Cold .hcad & .hcproj Save/Reopen + Zero Self-Invalidation + Tamper Negatives
    // =========================================================================
    let doc20_content_hash_before = ContentHash::from_json(&doc);
    let envelope = graph.to_persisted_envelope();
    envelope
        .verify_integrity()
        .expect("freshly sealed PersistedEvidenceEnvelope must verify");
    assert_eq!(envelope.fem_ledger_entries.len(), 2);

    // D1a: .hcad save WITH evidence vs WITHOUT evidence -> ZERO self-invalidation!
    let hcad_with_ev_path = tmp.0.join("dn110_20mm_with_evidence.hcad");
    let hcad_plain_path = tmp.0.join("dn110_20mm_plain.hcad");
    doc.save_to_file_with_evidence(&hcad_with_ev_path, Some(&envelope))
        .expect("save .hcad with evidence");
    doc.save_to_file(&hcad_plain_path)
        .expect("save plain .hcad without evidence");

    let (reopened_doc_hcad, reopened_env_hcad) =
        PartDocument::load_from_file_with_evidence(&hcad_with_ev_path)
            .expect("load .hcad with evidence");
    let reopened_doc_ignore_ev =
        PartDocument::load_from_file(&hcad_with_ev_path).expect("plain load_from_file ignores key");
    let reopened_doc_plain =
        PartDocument::load_from_file(&hcad_plain_path).expect("load plain .hcad");

    assert_eq!(
        ContentHash::from_json(&reopened_doc_hcad),
        doc20_content_hash_before,
        "PartDocument ContentHash MUST be 100% invariant with persisted evidence (zero self-invalidation!)"
    );
    assert_eq!(
        ContentHash::from_json(&reopened_doc_ignore_ev),
        doc20_content_hash_before
    );
    assert_eq!(
        ContentHash::from_json(&reopened_doc_plain),
        doc20_content_hash_before
    );

    let mut graph_from_hcad = reopened_env_hcad
        .expect("evidence envelope restored from .hcad")
        .into_verified_graph()
        .expect("verified graph from .hcad");
    let cold_build_hcad = reopened_doc_hcad.rebuild(deflection);
    assert_eq!(
        compute_document_model_hash(&reopened_doc_hcad, &cold_build_hcad),
        h20_model,
        "Cold rebuild after .hcad reopen MUST yield identical H20 model_hash"
    );
    let sync_hcad = graph_from_hcad.sync_fem_evidence_for_live_model(
        &reopened_doc_hcad,
        &cold_build_hcad,
        Some(&cfg),
        &sc,
        &pol_concept,
    );
    assert_eq!(sync_hcad.status, FemSyncStatus::CurrentVerified);
    assert_eq!(
        graph_from_hcad.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid
    );
    assert!(sync_hcad.release_decision.release_allowed);
    assert_eq!(sync_hcad.ledger_revisions.len(), 2);
    assert!(sync_hcad
        .ledger_revisions
        .iter()
        .any(|r| r.key == key18 && !r.is_active && r.status == EvidenceStatus::Stale));

    // D1b: Tamper Flansch_H = 21 on disk in .hcad (text edit leaving evidence envelope intact)
    //      -> reopening + sync MUST flip H20 FEM to Stale fail-closed!
    let hcad_raw = std::fs::read_to_string(&hcad_with_ev_path).expect("read .hcad json");
    let target_param = "\"name\": \"Flansch_H\",\n      \"expr\": \"20\"";
    let replacement_param = "\"name\": \"Flansch_H\",\n      \"expr\": \"21\"";
    assert!(
        hcad_raw.contains(target_param),
        "Expected Flansch_H = 20 in pretty-printed .hcad parameters"
    );
    let hcad_tampered_param_raw = hcad_raw.replacen(target_param, replacement_param, 1);
    let hcad_tampered_param_path = tmp.0.join("dn110_tampered_param_21mm.hcad");
    std::fs::write(&hcad_tampered_param_path, &hcad_tampered_param_raw)
        .expect("write tampered param .hcad");
    let (tampered_doc_21, tampered_env_20) =
        PartDocument::load_from_file_with_evidence(&hcad_tampered_param_path)
            .expect("Envelope itself is intact for H20; doc is now 21 mm");
    assert_eq!(
        tampered_doc_21
            .parameters
            .iter()
            .find(|p| p.name == "Flansch_H")
            .map(|p| p.expr.as_str()),
        Some("21")
    );
    let mut graph_21 = tampered_env_20
        .expect("envelope present")
        .into_verified_graph()
        .expect("envelope verifies for H20");
    let build21 = tampered_doc_21.rebuild(deflection);
    let sync_21 = graph_21.sync_fem_evidence_for_live_model(
        &tampered_doc_21,
        &build21,
        Some(&cfg),
        &sc,
        &pol_concept,
    );
    assert_eq!(
        sync_21.status,
        FemSyncStatus::Stale,
        "Disk-tampered Flansch_H=21 MUST immediately flip H20 FEM to Stale fail-closed"
    );
    assert_eq!(
        graph_21.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Stale
    );
    assert!(!sync_21.release_decision.release_allowed);

    // D1c: Tamper 1 byte inside "hainbuch_evidence_envelope" in .hcad -> MUST fail closed on load!
    let env_key_pos = hcad_raw
        .find(HCAD_EVIDENCE_ENVELOPE_KEY)
        .expect("find envelope key in .hcad");
    let mut hcad_tampered_ev_raw = hcad_raw.clone();
    let needle = "Hainbuch_Spannflansch_DN110";
    let rel_pos = hcad_tampered_ev_raw[env_key_pos..]
        .find(needle)
        .expect("find part_name inside envelope");
    let abs_pos = env_key_pos + rel_pos + needle.len() - 1;
    hcad_tampered_ev_raw.replace_range(abs_pos..abs_pos + 1, "X");
    let hcad_tampered_ev_path = tmp.0.join("dn110_tampered_evidence_1byte.hcad");
    std::fs::write(&hcad_tampered_ev_path, &hcad_tampered_ev_raw).expect("write tampered ev .hcad");
    assert!(
        PartDocument::load_from_file_with_evidence(&hcad_tampered_ev_path).is_err(),
        "1-byte tamper inside .hcad evidence envelope MUST fail closed on load"
    );

    // D1d: Cold .hcproj Save/Reopen + SHA-256 inventory coverage + 1-byte archive tamper negative
    let hcproj_path = tmp.0.join("dn110_20mm.hcproj");
    let pkg =
        ProjectPackage::from_part_with_evidence(doc.clone(), None, None, Some(envelope.clone()));
    let manifest = pkg
        .save_hcproj(&hcproj_path)
        .expect("save .hcproj with evidence");
    assert!(
        manifest
            .sha256_inventory
            .contains_key(HCPROJ_EVIDENCE_ENTRY_PATH),
        ".hcproj manifest.json sha256_inventory MUST cover evidence.json"
    );

    let extract_ok = tmp.0.join("extract_ok");
    let reopened_pkg =
        ProjectPackage::open_hcproj(&hcproj_path, &extract_ok).expect("open .hcproj with evidence");
    assert_eq!(
        ContentHash::from_json(&reopened_pkg.part),
        doc20_content_hash_before,
        ".hcproj reopened PartDocument ContentHash MUST be invariant"
    );
    let mut graph_from_hcproj = reopened_pkg
        .evidence_envelope
        .expect("evidence_envelope present in reopened .hcproj")
        .into_verified_graph()
        .expect("verified graph from .hcproj");
    let cold_build_hcproj = reopened_pkg.part.rebuild(deflection);
    let sync_hcproj = graph_from_hcproj.sync_fem_evidence_for_live_model(
        &reopened_pkg.part,
        &cold_build_hcproj,
        Some(&cfg),
        &sc,
        &pol_concept,
    );
    assert_eq!(sync_hcproj.status, FemSyncStatus::CurrentVerified);
    assert_eq!(
        graph_from_hcproj.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid
    );
    assert!(sync_hcproj.release_decision.release_allowed);
    assert_eq!(sync_hcproj.ledger_revisions.len(), 2);

    // D1e: Tamper 1 byte of evidence.json inside .hcproj (both raw SHA mismatch AND forged manifest!)
    let part_bytes = serde_json::to_vec_pretty(&doc).expect("part bytes");
    let rev_bytes =
        serde_json::to_vec_pretty(&Vec::<hainbuch_core::drawing::DrawingRevisionEntry>::new())
            .expect("rev bytes");
    let mut ev_bytes = serde_json::to_vec_pretty(&envelope).expect("ev bytes");
    let orig_ev_sha = sha256_hex(&ev_bytes);
    // Flip 1 byte in a string inside evidence.json
    let needle = b"Hainbuch_Spannflansch_DN110";
    let pos = ev_bytes
        .windows(needle.len())
        .position(|w| w == needle)
        .expect("find part_name in evidence.json");
    ev_bytes[pos + needle.len() - 1] = b'9';

    // Case 1: Original manifest SHA-256 -> caught immediately by manifest sha256_inventory!
    let mut inv_stale = BTreeMap::new();
    inv_stale.insert(
        "parts/Hainbuch_Spannflansch_DN110.hcad".into(),
        sha256_hex(&part_bytes),
    );
    inv_stale.insert("history/revisions.json".into(), sha256_hex(&rev_bytes));
    inv_stale.insert(HCPROJ_EVIDENCE_ENTRY_PATH.into(), orig_ev_sha);
    let manifest_stale = ProjectManifest {
        schema_version: 1,
        project_name: doc.name.clone(),
        created_utc_epoch_s: 1_700_000_000,
        active_part_entry: "parts/Hainbuch_Spannflansch_DN110.hcad".into(),
        drawing_entry: None,
        assembly_entry: None,
        sha256_inventory: inv_stale,
    };
    let bad_hcproj_sha = tmp.0.join("tampered_sha.hcproj");
    std::fs::write(
        &bad_hcproj_sha,
        build_zip_from_entries(&[
            (
                "manifest.json".into(),
                serde_json::to_vec_pretty(&manifest_stale).expect("manifest"),
            ),
            (
                "parts/Hainbuch_Spannflansch_DN110.hcad".into(),
                part_bytes.clone(),
            ),
            ("history/revisions.json".into(), rev_bytes.clone()),
            (HCPROJ_EVIDENCE_ENTRY_PATH.into(), ev_bytes.clone()),
        ]),
    )
    .expect("write bad sha hcproj");
    let ext_bad_sha = tmp.0.join("ext_bad_sha");
    assert!(
        ProjectPackage::open_hcproj(&bad_hcproj_sha, &ext_bad_sha).is_err(),
        "1-byte tamper in .hcproj evidence.json MUST fail closed via SHA-256 inventory"
    );
    assert!(
        !ext_bad_sha.exists(),
        "Failed .hcproj open MUST NOT create extract_dir"
    );

    // Case 2: Attacker ALSO re-hashes manifest.json sha256_inventory -> caught by PersistedEvidenceEnvelope::verify_integrity()!
    let mut inv_rehashed = BTreeMap::new();
    inv_rehashed.insert(
        "parts/Hainbuch_Spannflansch_DN110.hcad".into(),
        sha256_hex(&part_bytes),
    );
    inv_rehashed.insert("history/revisions.json".into(), sha256_hex(&rev_bytes));
    inv_rehashed.insert(HCPROJ_EVIDENCE_ENTRY_PATH.into(), sha256_hex(&ev_bytes));
    let manifest_rehashed = ProjectManifest {
        schema_version: 1,
        project_name: doc.name.clone(),
        created_utc_epoch_s: 1_700_000_000,
        active_part_entry: "parts/Hainbuch_Spannflansch_DN110.hcad".into(),
        drawing_entry: None,
        assembly_entry: None,
        sha256_inventory: inv_rehashed,
    };
    let bad_hcproj_env = tmp.0.join("tampered_env.hcproj");
    std::fs::write(
        &bad_hcproj_env,
        build_zip_from_entries(&[
            (
                "manifest.json".into(),
                serde_json::to_vec_pretty(&manifest_rehashed).expect("manifest"),
            ),
            ("parts/Hainbuch_Spannflansch_DN110.hcad".into(), part_bytes),
            ("history/revisions.json".into(), rev_bytes),
            (HCPROJ_EVIDENCE_ENTRY_PATH.into(), ev_bytes),
        ]),
    )
    .expect("write bad env hcproj");
    let ext_bad_env = tmp.0.join("ext_bad_env");
    assert!(
        ProjectPackage::open_hcproj(&bad_hcproj_env, &ext_bad_env).is_err(),
        "1-byte tamper in .hcproj evidence.json even with updated manifest SHA MUST fail closed via envelope integrity"
    );
    assert!(
        !ext_bad_env.exists(),
        "Failed .hcproj open MUST NOT create extract_dir"
    );

    // D1f: Legacy .hcproj WITHOUT evidence.json opens cleanly with evidence_envelope: None!
    let legacy_hcproj = tmp.0.join("legacy_no_evidence.hcproj");
    let legacy_manifest = ProjectPackage::from_part(doc.clone(), None, None)
        .save_hcproj(&legacy_hcproj)
        .expect("save legacy .hcproj");
    assert!(!legacy_manifest
        .sha256_inventory
        .contains_key(HCPROJ_EVIDENCE_ENTRY_PATH));
    let reopened_legacy = ProjectPackage::open_hcproj(&legacy_hcproj, &tmp.0.join("ext_legacy"))
        .expect("open legacy .hcproj");
    assert!(reopened_legacy.evidence_envelope.is_none());

    // =========================================================================
    // STEP D2: Undo (20 -> 18 mm) & Redo (18 -> 20 mm) on Cold-Reopened Graph
    // =========================================================================
    let doc_undo_18 = history.undo(doc.clone()).expect("Undo 20 -> 18 mm");
    assert_eq!(
        doc_undo_18
            .parameters
            .iter()
            .find(|p| p.name == "Flansch_H")
            .map(|p| p.expr.as_str()),
        Some("18")
    );
    let build_undo_18 = doc_undo_18.rebuild(deflection);
    let bbox_undo_y = build_undo_18.mass_props.bbox_max[1] - build_undo_18.mass_props.bbox_min[1];
    assert!((bbox_undo_y - 46.0).abs() < 1e-3);
    assert_eq!(
        compute_document_model_hash(&doc_undo_18, &build_undo_18),
        h18_model,
        "Undo back to 18 mm MUST deterministically reproduce exact Step A model_hash"
    );

    let sync_undo = graph_from_hcproj.sync_fem_evidence_for_live_model(
        &doc_undo_18,
        &build_undo_18,
        Some(&cfg),
        &sc,
        &pol_concept,
    );
    assert_eq!(sync_undo.status, FemSyncStatus::RestoredFromLedger);
    assert_eq!(
        graph_from_hcproj.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid
    );
    assert!(sync_undo.release_decision.release_allowed);
    let restored_18 = sync_undo
        .restored_fem_result
        .as_ref()
        .expect("restored H18 FemResult");
    assert_eq!(
        restored_18
            .integrity
            .as_ref()
            .and_then(|c| c.volume_mesh_sha256.as_ref()),
        cert18.volume_mesh_sha256.as_ref(),
        "Undo MUST restore exact Step A volume_mesh_sha256"
    );
    assert_eq!(restored_18.max_displacement_mm, fem18.max_displacement_mm);
    assert!(
        sync_undo
            .ledger_revisions
            .iter()
            .any(|r| r.key == key18 && r.is_active && r.status == EvidenceStatus::Valid),
        "Undo MUST mark ONLY H18 active/Valid"
    );
    assert!(
        sync_undo
            .ledger_revisions
            .iter()
            .any(|r| r.key == key20 && !r.is_active && r.status == EvidenceStatus::Stale),
        "Undo MUST mark H20 archived/Stale"
    );

    // Redo (18 -> 20 mm)
    let doc_redo_20 = history.redo(doc_undo_18).expect("Redo 18 -> 20 mm");
    assert_eq!(
        doc_redo_20
            .parameters
            .iter()
            .find(|p| p.name == "Flansch_H")
            .map(|p| p.expr.as_str()),
        Some("20")
    );
    let build_redo_20 = doc_redo_20.rebuild(deflection);
    let bbox_redo_y = build_redo_20.mass_props.bbox_max[1] - build_redo_20.mass_props.bbox_min[1];
    assert!((bbox_redo_y - 48.0).abs() < 1e-3);
    assert_eq!(
        compute_document_model_hash(&doc_redo_20, &build_redo_20),
        h20_model
    );

    let sync_redo = graph_from_hcproj.sync_fem_evidence_for_live_model(
        &doc_redo_20,
        &build_redo_20,
        Some(&cfg),
        &sc,
        &pol_concept,
    );
    assert_eq!(sync_redo.status, FemSyncStatus::RestoredFromLedger);
    assert_eq!(
        graph_from_hcproj.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid
    );
    assert!(sync_redo.release_decision.release_allowed);
    let restored_20 = sync_redo
        .restored_fem_result
        .as_ref()
        .expect("restored H20 FemResult");
    assert_eq!(
        restored_20
            .integrity
            .as_ref()
            .and_then(|c| c.volume_mesh_sha256.as_ref()),
        cert20.volume_mesh_sha256.as_ref(),
        "Redo MUST restore exact Step C volume_mesh_sha256"
    );
    assert_eq!(restored_20.max_displacement_mm, fem20.max_displacement_mm);
    assert!(
        sync_redo
            .ledger_revisions
            .iter()
            .any(|r| r.key == key20 && r.is_active && r.status == EvidenceStatus::Valid),
        "Redo MUST mark ONLY H20 active/Valid"
    );
    assert!(
        sync_redo
            .ledger_revisions
            .iter()
            .any(|r| r.key == key18 && !r.is_active && r.status == EvidenceStatus::Stale),
        "Redo MUST mark H18 archived/Stale"
    );
}

#[test]
fn structural_fem_ledger_bounded_lru_eviction_and_tamper_fail_closed() {
    let doc = PartDocument::sample_hainbuch_flange();
    let build = doc.rebuild(0.5);
    let sc = declared_screening_scenario();
    let pol = declared_concept_fem_policy();
    let ctx = JobContext::new();
    let cfg = FemConfig {
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [1000.0, -2000.0, 0.0],
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::VoxelHex8,
        ..Default::default()
    };
    let fem = run_fem_analysis_for_document(&doc, &build, &cfg, &ctx).expect("voxel fem solve");
    assert_eq!(fem.status, FemStatus::Valid);

    // 1. Verify bounded LRU eviction at cap = STRUCTURAL_FEM_LEDGER_CAPACITY (16)
    let mut ledger = StructuralFemRevisionLedger::default();
    for i in 0..(STRUCTURAL_FEM_LEDGER_CAPACITY + 3) {
        let mh = ContentHash(format!("{i:064x}"));
        let bc = format!("{:064x}", 1000 + i);
        ledger.upsert_verified(StructuralFemLedgerEntry {
            model_hash: mh,
            brep_solid_sha256: "b".repeat(64),
            geometry_sha256: "g".repeat(64),
            material_sha256: "m".repeat(64),
            tnp_registry_sha256: "t".repeat(64),
            bc_provenance_sha256: bc,
            config: cfg.clone(),
            min_required_sf: 1.5,
            brep_mass_kg: 1.0,
            fem_result: fem.clone(),
        });
        if i == 0 {
            // Touch revision 0 right before eviction overflow at i == 15
        }
    }
    assert_eq!(ledger.len(), STRUCTURAL_FEM_LEDGER_CAPACITY);
    assert!(
        !ledger.contains_revision(
            &ContentHash(format!("{:064x}", 0usize)),
            &format!("{:064x}", 1000usize)
        ),
        "Oldest LRU entry #0 must be evicted once 19 entries inserted into cap-16 ledger"
    );
    assert!(ledger.contains_revision(
        &ContentHash(format!("{:064x}", STRUCTURAL_FEM_LEDGER_CAPACITY + 2)),
        &format!("{:064x}", 1000 + STRUCTURAL_FEM_LEDGER_CAPACITY + 2)
    ));

    // 2. Verify tampering a stored ledger entry fails closed on certificate, envelope, AND live sync!
    let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &sc);
    let mut pol_allow_voxel = ValidationPolicy::concept_design();
    pol_allow_voxel.require_verified_fem = true;
    pol_allow_voxel.forbid_voxel_fem_fallback = false;
    graph
        .attach_fem_evidence_to_ledger(&doc, &build, &fem, &cfg, 1.5)
        .expect("attach voxel fem");
    assert!(graph.verify_certificate_integrity());

    // Round-trip PersistedEvidenceEnvelope through bit-exact JSON serializer/parser
    let env_ok = graph.to_persisted_envelope();
    assert!(env_ok.verify_integrity().is_ok());
    let env_json_str = env_ok.to_json_string().expect("serialize env");
    let env_back =
        PersistedEvidenceEnvelope::from_json_str(&env_json_str).expect("0-ULP roundtrip must pass");
    assert!(env_back.verify_integrity().is_ok());
    assert!(env_back.active_graph.verify_certificate_integrity());

    // Tamper 1 scalar field inside the archived ledger entry
    graph.artifacts.structural_fem_ledger.entries[0]
        .fem_result
        .max_von_mises_mpa *= 0.1;
    assert!(
        !graph.verify_certificate_integrity(),
        "Tampering archived ledger entry MUST immediately invalidate graph_certificate_sha256"
    );
    let sync_tampered =
        graph.sync_fem_evidence_for_live_model(&doc, &build, Some(&cfg), &sc, &pol_allow_voxel);
    assert_eq!(sync_tampered.status, FemSyncStatus::Stale);
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Stale
    );
    assert!(!sync_tampered.release_decision.release_allowed);
    assert!(sync_tampered
        .stale_reasons
        .iter()
        .any(|r| matches!(r, FemStaleReason::IntegrityOrBindingFailed(_))));

    // Re-sealing an envelope containing that tampered FemResult MUST STILL fail verify_integrity()!
    let bad_env = PersistedEvidenceEnvelope::from_graph(&graph);
    assert!(
        bad_env.verify_integrity().is_err(),
        "PersistedEvidenceEnvelope::verify_integrity MUST reject tampered ledger FemResult even if envelope_sha256 was re-sealed"
    );

    // Sanity: VoxelHex8 remains blocked under pol (forbid_voxel_fem_fallback = true)
    assert!(!graph.evaluate_release(&pol).release_allowed);
}
