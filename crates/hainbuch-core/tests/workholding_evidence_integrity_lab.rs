//! Cycle 15 (`v19.21`) Core Verification Lab — OEM Provenance Separation, Scenario/Policy
//! Freshness & Selective Invalidation, Workholding 3-Stage Parity, Off-Live Staging & Cancellation.

use hainbuch_core::document::PartDocument;
use hainbuch_core::drawing::sha256_hex;
use hainbuch_core::engineering::{
    EngineeringScenario, ForceN, LengthMm, ManufacturerSpecBinding, ManufacturerSpecDraft,
    ManufacturerSpecProvenance, Rpm, TemperatureDeltaK, TorqueNm, VerificationVerdict,
    VerifiedManufacturerDocument,
};
use hainbuch_core::evidence::{
    compute_evidence_scenario_identity, EngineeringEvidenceGraph, EvidenceStatus,
    EvidenceWorkspaceIdentity, PersistedEvidenceEnvelope, PhysicalCalibrationCertificate,
    PhysicalMeasuredSample, ValidationPolicy, NODE_BALANCING, NODE_CLAMPING, NODE_MONTE_CARLO,
    NODE_RELEASE_GATE, NODE_ROTORDYNAMICS, NODE_STRUCTURAL_FEM, NODE_TOLERANCE_MONTE_CARLO,
    NODE_WALL_THICKNESS,
};
use hainbuch_core::fem::{
    run_fem_analysis_for_document, BoundarySide, FemConfig, FemMesherKind, FemStatus,
};
use hainbuch_core::job::{CancellationToken, JobContext};
use hainbuch_core::metrology::BalancingAxis;
use hainbuch_core::workholding::{
    build_workholding_part_document, optimize_workholding_system,
    optimize_workholding_system_cancellable, stage_workholding_candidate_off_live,
    WorkholdingCandidateParams, WorkholdingRequirements,
};
use hainbuch_core::MaterialKind;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        static SEQ: AtomicU64 = AtomicU64::new(1);
        let id = SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "hainbuch_wh_evid_lab_{tag}_{}_{id}",
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).expect("create temp dir");
        Self { path }
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn synthetic_draft() -> ManufacturerSpecDraft {
    ManufacturerSpecDraft {
        manufacturer: "Synthetic Test OEM".into(),
        product_family: "TestChuckFam".into(),
        product_code: "TEST-CHUCK-65".into(),
        product_revision: "Rev. 2026-S1".into(),
        datasheet_ref: "SYNTH-DS-65-S1".into(),
        source_media_type: "text/plain".into(),
        source_units: "SI (mm, N, rpm)".into(),
        verified_by: "QA-Test-Harness".into(),
        verified_date_iso: "2026-12-28".into(),
        max_rpm: Rpm(8_000.0),
        max_axial_draw_force_n: ForceN(55_000.0),
        max_clamping_force_n: Some(ForceN(180_000.0)),
        min_workpiece_od_mm: Some(LengthMm(4.0)),
        max_workpiece_od_mm: Some(LengthMm(65.0)),
    }
}

fn build_symmetric_chuck() -> (PartDocument, hainbuch_core::eval::RebuildOutput) {
    let params = WorkholdingCandidateParams {
        candidate_id: "LAB-SYM-CHUCK".into(),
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
    let doc = build_workholding_part_document(&params, MaterialKind::AlloySteel42CrMo4);
    let build = doc.rebuild(0.25);
    assert!(build.solid.is_some() && !build.has_errors());
    (doc, build)
}

fn make_calibrated_cert(
    inst: &str,
    std_ref: &str,
    val: f64,
    u_k2: f64,
    unit: &str,
) -> PhysicalCalibrationCertificate {
    PhysicalCalibrationCertificate {
        instrument_id: inst.into(),
        calibration_certificate_id: format!("SYNTH-CERT-{inst}-2026"),
        calibration_valid_until_iso: "2027-12-31".into(),
        test_date_iso: "2026-12-28".into(),
        standard_ref: std_ref.into(),
        ambient_temp_c: Some(20.0),
        samples: vec![
            PhysicalMeasuredSample {
                label: "S1".into(),
                measured_value: val,
                unit: unit.into(),
                nominal_or_limit: None,
            },
            PhysicalMeasuredSample {
                label: "S2".into(),
                measured_value: val,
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
}

#[test]
fn oem_provenance_source_file_tamper_legacy_and_policy_gates() {
    let tmp = TempDirGuard::new("oem_prov");
    let (doc, build) = build_symmetric_chuck();
    let qa_key = b"cycle15-oem-provenance-hmac-key!!";

    // 1. Missing source file & empty source file fail closed
    let missing_path = tmp.path.join("does_not_exist.pdf");
    assert!(
        ManufacturerSpecBinding::from_verified_source_file(&missing_path, synthetic_draft())
            .is_err(),
        "Missing source file MUST fail closed"
    );
    let empty_path = tmp.path.join("empty_datasheet.txt");
    std::fs::write(&empty_path, b"").expect("write empty file");
    assert!(
        ManufacturerSpecBinding::from_verified_source_file(&empty_path, synthetic_draft()).is_err(),
        "Empty 0-byte source file MUST fail closed"
    );

    // 2. Real synthetic local file -> verified SHA-256 binding
    let source_path = tmp.path.join("synthetic_oem_spec_s1.txt");
    let source_bytes = b"SYNTHETIC-TEST-OEM-SPEC\nproduct_family=TestChuckFam\nproduct_code=TEST-CHUCK-65\nrev=Rev. 2026-S1\nunits=SI\n";
    std::fs::write(&source_path, source_bytes).expect("write source file");

    #[cfg(unix)]
    {
        let link_path = tmp.path.join("symlink_datasheet.txt");
        std::os::unix::fs::symlink(&source_path, &link_path).expect("create symlink");
        assert!(
            ManufacturerSpecBinding::from_verified_source_file(&link_path, synthetic_draft())
                .is_err(),
            "Symlink source document MUST be rejected fail-closed via Cycle 13 regular-file I/O"
        );
    }

    let verified_spec =
        ManufacturerSpecBinding::from_verified_source_file(&source_path, synthetic_draft())
            .expect("valid local synthetic source file");
    assert!(verified_spec.is_verified_source_document());
    assert!(verified_spec.validate_integrity().is_empty());
    assert!(verified_spec.validate_provenance_for_release().is_empty());
    assert_eq!(
        verified_spec.field_integrity_sha256().len(),
        64,
        "field_integrity_sha256 must be 64-hex"
    );
    assert!(verified_spec
        .provenance_label_de()
        .contains("Verifiziertes Hersteller-Datenblatt"));
    assert!(verified_spec
        .verify_source_document_bytes(source_bytes)
        .is_ok());
    assert!(verified_spec
        .verify_source_document_file(&source_path)
        .is_ok());

    // 3. Modified source file bytes MUST fail verification
    let tampered_bytes = b"SYNTHETIC-TEST-OEM-SPEC-TAMPERED\nmax_rpm=25000\n";
    let byte_err = verified_spec
        .verify_source_document_bytes(tampered_bytes)
        .expect_err("modified source bytes MUST fail");
    assert!(
        byte_err.iter().any(|e| e.contains("Datei-SHA-256")),
        "Expected file SHA-256 mismatch error, got: {byte_err:?}"
    );
    let tampered_path = tmp.path.join("tampered_oem_spec.txt");
    std::fs::write(&tampered_path, tampered_bytes).expect("write tampered file");
    assert!(verified_spec
        .verify_source_document_file(&tampered_path)
        .is_err());

    // 4. Modified canonical field (without re-hashing) fails validate_integrity & is_verified_source_document
    let mut tampered_field = verified_spec.clone();
    tampered_field.max_rpm = Rpm(20_000.0);
    assert!(!tampered_field.validate_integrity().is_empty());
    assert!(!tampered_field.is_verified_source_document());

    // 5. Wrong product_family / product_code / product_revision / missing units / bad hash fail closed
    let mut wrong_rev = verified_spec.clone();
    if let ManufacturerSpecProvenance::VerifiedSourceDocument(ref mut d) = wrong_rev.provenance {
        d.product_revision = "Rev. WRONG".into();
    }
    wrong_rev = wrong_rev.with_computed_hash();
    assert!(!wrong_rev.validate_integrity().is_empty());
    assert!(!wrong_rev.validate_provenance_for_release().is_empty());
    assert!(!wrong_rev.is_verified_source_document());

    let mut wrong_family = verified_spec.clone();
    if let ManufacturerSpecProvenance::VerifiedSourceDocument(ref mut d) = wrong_family.provenance {
        d.product_family = "OtherFamily".into();
    }
    wrong_family = wrong_family.with_computed_hash();
    assert!(!wrong_family.validate_provenance_for_release().is_empty());

    let mut bad_doc_sha = verified_spec.clone();
    if let ManufacturerSpecProvenance::VerifiedSourceDocument(ref mut d) = bad_doc_sha.provenance {
        d.source_document_sha256 = "not-a-hex-hash".into();
        d.source_units.clear();
    }
    bad_doc_sha = bad_doc_sha.with_computed_hash();
    assert!(bad_doc_sha.validate_provenance_for_release().len() >= 2);

    // 6. ManualAssumption & SyntheticTestFixture: allowed for ConceptDesign, BLOCKED on OEM policies!
    let manual_spec =
        verified_spec
            .clone()
            .with_provenance(ManufacturerSpecProvenance::ManualAssumption {
                note: "Schaetzwert fuer Konzeptstudie".into(),
            });
    assert!(manual_spec.validate_integrity().is_empty());
    assert!(!manual_spec.is_verified_source_document());
    assert!(!manual_spec.validate_provenance_for_release().is_empty());
    assert!(manual_spec
        .provenance_label_de()
        .contains("Manuelle Hersteller-Annahme"));

    let synth_spec =
        verified_spec
            .clone()
            .with_provenance(ManufacturerSpecProvenance::SyntheticTestFixture {
                fixture_id: "fixture-01".into(),
            });
    assert!(synth_spec.validate_integrity().is_empty());
    assert!(!synth_spec.is_verified_source_document());
    assert!(!synth_spec.validate_provenance_for_release().is_empty());

    for (label, non_oem_spec) in [
        ("ManualAssumption", manual_spec.clone()),
        ("SyntheticTestFixture", synth_spec.clone()),
    ] {
        let sc = EngineeringScenario {
            manufacturer_spec: Some(non_oem_spec),
            ..Default::default()
        };
        let mut g = EngineeringEvidenceGraph::build(&doc, &build, &sc);
        // ConceptDesign allows concept comparison
        let concept_dec = g.evaluate_release(&ValidationPolicy::concept_design());
        assert!(
            concept_dec.release_allowed,
            "{label} should be allowed for concept_design screening: {:?}",
            concept_dec.policy_report.violations
        );
        assert!(
            g.unverified_verification_gaps_de()
                .iter()
                .any(|s| s.contains("OEM-Quelle")),
            "{label} MUST explicitly flag OEM provenance as unverified in gaps"
        );

        // DigitalTwinRelease & AccreditedProductionRelease MUST block with MANUFACTURER_SPEC_PROVENANCE_UNVERIFIED!
        g.sign_certificate_hmac("QA-TEST", qa_key).expect("sign");
        for pol in [
            ValidationPolicy::digital_twin_release(),
            ValidationPolicy::accredited_production_release(),
            ValidationPolicy::accredited_lab_signed_release(),
        ] {
            let dec = g.evaluate_release_with_key(&pol, Some(qa_key));
            assert!(!dec.release_allowed);
            assert!(
                dec.policy_report
                    .violations
                    .iter()
                    .any(|v| v.code == "MANUFACTURER_SPEC_PROVENANCE_UNVERIFIED"),
                "{label} MUST emit MANUFACTURER_SPEC_PROVENANCE_UNVERIFIED under '{}': {:?}",
                pol.name,
                dec.policy_report.violations
            );
        }
    }

    // 7. Legacy JSON without `provenance` MUST deserialize as UnverifiedLegacy (NEVER auto-attested!),
    //    preserve legacy canonical field-integrity hash, survive save/reopen, and NEVER pass OEM policies!
    let legacy_binding_raw = ManufacturerSpecBinding {
        manufacturer: "Legacy OEM".into(),
        product_family: "LegacyFam".into(),
        product_code: "LEG-65".into(),
        product_revision: "Rev. 2024".into(),
        datasheet_ref: "OLD-DS-65".into(),
        spec_sha256: String::new(),
        max_rpm: Rpm(8_000.0),
        max_axial_draw_force_n: ForceN(55_000.0),
        max_clamping_force_n: Some(ForceN(180_000.0)),
        min_workpiece_od_mm: Some(LengthMm(4.0)),
        max_workpiece_od_mm: Some(LengthMm(65.0)),
        provenance: ManufacturerSpecProvenance::UnverifiedLegacy,
    }
    .with_computed_hash();
    // Simulate genuine pre-Cycle-15 JSON with NO `"provenance"` key at all!
    let legacy_json = serde_json::json!({
        "manufacturer": legacy_binding_raw.manufacturer,
        "product_family": legacy_binding_raw.product_family,
        "product_code": legacy_binding_raw.product_code,
        "product_revision": legacy_binding_raw.product_revision,
        "datasheet_ref": legacy_binding_raw.datasheet_ref,
        "spec_sha256": legacy_binding_raw.spec_sha256,
        "max_rpm": legacy_binding_raw.max_rpm.0,
        "max_axial_draw_force_n": legacy_binding_raw.max_axial_draw_force_n.0,
        "max_clamping_force_n": 180_000.0,
        "min_workpiece_od_mm": 4.0,
        "max_workpiece_od_mm": 65.0
    })
    .to_string();
    let legacy_deser: ManufacturerSpecBinding =
        serde_json::from_str(&legacy_json).expect("legacy JSON must remain readable");
    assert_eq!(
        legacy_deser.provenance,
        ManufacturerSpecProvenance::UnverifiedLegacy
    );
    assert!(
        legacy_deser.validate_integrity().is_empty(),
        "Legacy canonical field-integrity hash must stay readable without auto-re-attestation: {:?}",
        legacy_deser.validate_integrity()
    );
    assert!(!legacy_deser.is_verified_source_document());
    assert!(!legacy_deser.validate_provenance_for_release().is_empty());

    // Save/reopen `.hcad` with legacy UnverifiedLegacy evidence envelope -> remains UnverifiedLegacy!
    let legacy_sc = EngineeringScenario {
        manufacturer_spec: Some(legacy_deser),
        ..Default::default()
    };
    let mut legacy_graph = EngineeringEvidenceGraph::build(&doc, &build, &legacy_sc);
    legacy_graph
        .sign_certificate_hmac("QA-LEG", qa_key)
        .expect("sign legacy graph");
    let env = legacy_graph.to_persisted_envelope();
    let hcad_str = doc
        .to_json_string_with_evidence(Some(&env))
        .expect("serialize hcad with legacy oem");
    let (_, reopened_env_opt) =
        PartDocument::from_json_str_with_evidence(&hcad_str).expect("reopen hcad with legacy oem");
    let reopened_graph = reopened_env_opt
        .expect("envelope present")
        .into_verified_graph()
        .expect("verify reopened envelope");
    assert_eq!(
        reopened_graph
            .manufacturer_spec
            .as_ref()
            .map(|s| &s.provenance),
        Some(&ManufacturerSpecProvenance::UnverifiedLegacy),
        "Reopened legacy binding MUST remain UnverifiedLegacy (never auto-re-attested!)"
    );
    let legacy_dt_dec = reopened_graph
        .evaluate_release_with_key(&ValidationPolicy::digital_twin_release(), Some(qa_key));
    assert!(!legacy_dt_dec.release_allowed);
    assert!(legacy_dt_dec
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "MANUFACTURER_SPEC_PROVENANCE_UNVERIFIED"));

    // 8. Verified synthetic source document passes DigitalTwinRelease & AccreditedProductionRelease!
    let verified_sc = EngineeringScenario {
        manufacturer_spec: Some(verified_spec),
        ..Default::default()
    };
    let mut verified_graph = EngineeringEvidenceGraph::build(&doc, &build, &verified_sc);
    verified_graph
        .record_calibrated_physical_validation(
            NODE_CLAMPING,
            "SYNTH-CLAMP-1",
            make_calibrated_cert("TESTIT-01", "DIN 6386", 68_400.0, 120.0, "N"),
            true,
        )
        .expect("clamping cert");
    verified_graph
        .record_calibrated_physical_validation(
            NODE_BALANCING,
            "SYNTH-BAL-1",
            make_calibrated_cert("SCHENCK-01", "ISO 21940-11", 0.40, 0.04, "mm/s"),
            true,
        )
        .expect("balancing cert");
    verified_graph
        .record_calibrated_physical_validation(
            NODE_MONTE_CARLO,
            "SYNTH-CMM-1",
            make_calibrated_cert("CMM-01", "ISO 10360-2", 2.1, 0.5, "um"),
            true,
        )
        .expect("cmm cert");
    verified_graph
        .sign_certificate_hmac("QA-VERIFIED", qa_key)
        .expect("sign verified graph");

    for pol in [
        ValidationPolicy::digital_twin_release(),
        ValidationPolicy::accredited_production_release(),
    ] {
        let dec = verified_graph.evaluate_release_with_key(&pol, Some(qa_key));
        assert!(
            dec.release_allowed,
            "Verified source document + certs + HMAC MUST satisfy '{}': {:?}",
            pol.name, dec.policy_report.violations
        );
    }

    // 9. Concept comparison allowed without any OEM doc (manufacturer_spec: None), NEVER industrial/OEM release!
    let none_sc = EngineeringScenario {
        manufacturer_spec: None,
        ..Default::default()
    };
    let none_graph = EngineeringEvidenceGraph::build(&doc, &build, &none_sc);
    assert!(
        none_graph
            .evaluate_release(&ValidationPolicy::concept_design())
            .release_allowed
    );
    let none_dt = none_graph.evaluate_release(&ValidationPolicy::digital_twin_release());
    assert!(!none_dt.release_allowed);
    assert!(none_dt
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "MANUFACTURER_SPEC_MISSING"));
    let _ = PersistedEvidenceEnvelope::from_graph(&none_graph);
}

#[test]
fn scenario_policy_freshness_and_selective_fem_preservation() {
    let (doc, build) = build_symmetric_chuck();
    let base_sc = EngineeringScenario::default();

    // 1. EngineeringScenario::scenario_digest_sha256 reacts deterministically to EVERY input field
    let base_digest = base_sc.scenario_digest_sha256();
    assert_eq!(base_digest.len(), 64);
    assert_eq!(base_digest, base_sc.scenario_digest_sha256());

    let mutations: Vec<(&str, EngineeringScenario)> = vec![
        ("operating_rpm", {
            let mut s = base_sc.clone();
            s.operating_rpm = Rpm(6_500.0);
            s
        }),
        ("manufacturer_max_rpm", {
            let mut s = base_sc.clone();
            s.manufacturer_max_rpm = Some(Rpm(7_500.0));
            s
        }),
        ("manufacturer_spec", {
            let mut s = base_sc.clone();
            s.manufacturer_spec = Some(
                ManufacturerSpecBinding::from_verified_source_bytes(
                    b"SYNTH-SCENARIO-DIGEST-DOC",
                    "synth_digest.txt",
                    synthetic_draft(),
                )
                .expect("verified spec"),
            );
            s
        }),
        ("delta_temp_k", {
            let mut s = base_sc.clone();
            s.delta_temp_k = TemperatureDeltaK(25.0);
            s
        }),
        ("axial_draw_force", {
            let mut s = base_sc.clone();
            s.axial_draw_force = ForceN(45_000.0);
            s
        }),
        ("cone_half_angle_deg", {
            let mut s = base_sc.clone();
            s.cone_half_angle_deg = 12.0;
            s
        }),
        ("cutting_torque", {
            let mut s = base_sc.clone();
            s.cutting_torque = TorqueNm(135.0);
            s
        }),
        ("axial_cutting_force", {
            let mut s = base_sc.clone();
            s.axial_cutting_force = ForceN(3_500.0);
            s
        }),
        ("workpiece_od", {
            let mut s = base_sc.clone();
            s.workpiece_od = LengthMm(42.0);
            s
        }),
        ("workpiece_id", {
            let mut s = base_sc.clone();
            s.workpiece_id = LengthMm(12.0);
            s
        }),
        ("workpiece_material", {
            let mut s = base_sc.clone();
            s.workpiece_material = MaterialKind::Aluminum6061;
            s
        }),
        ("workpiece_friction_mu", {
            let mut s = base_sc.clone();
            s.workpiece_friction_mu = 0.18;
            s
        }),
        ("friction_uncertainty_pct", {
            let mut s = base_sc.clone();
            s.friction_uncertainty_pct = 20.0;
            s
        }),
        ("min_wall", {
            let mut s = base_sc.clone();
            s.min_wall = LengthMm(3.0);
            s
        }),
        ("target_max_tir_um", {
            let mut s = base_sc.clone();
            s.target_max_tir_um = 12.0;
            s
        }),
        ("overhang", {
            let mut s = base_sc.clone();
            s.overhang = LengthMm(65.0);
            s
        }),
        ("bearing_stiffness_n_mm", {
            let mut s = base_sc.clone();
            s.bearing_stiffness_n_mm = 180_000.0;
            s
        }),
        ("spin_axis", {
            let mut s = base_sc.clone();
            s.spin_axis = BalancingAxis::Z;
            s
        }),
        ("structural_fem_load_case", {
            let mut s = base_sc.clone();
            s.structural_fem_load_case = Some(FemConfig::default());
            s
        }),
    ];
    for (field, mutated) in &mutations {
        assert_ne!(
            mutated.scenario_digest_sha256(),
            base_digest,
            "Changing scenario field '{field}' MUST change scenario_digest_sha256"
        );
    }

    // 2. Attach real model-bound 3D FEM evidence and verify selective scenario invalidation
    //    preserves NODE_STRUCTURAL_FEM Valid while marking ONLY scenario-dependent nodes Stale!
    let fem_cfg = FemConfig {
        material: doc.material,
        mesher: FemMesherKind::VoxelHex8,
        grid_resolution: 5,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, 0.0, -5_000.0],
        ..Default::default()
    };
    let fem_res = run_fem_analysis_for_document(&doc, &build, &fem_cfg, &JobContext::new())
        .expect("voxel fem solve");
    assert_eq!(fem_res.status, FemStatus::Valid);

    let mut graph = EngineeringEvidenceGraph::build(&doc, &build, &base_sc);
    graph
        .attach_fem_evidence(&doc, &build, &fem_res, &fem_cfg, 1.5)
        .expect("attach FEM");
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid
    );
    assert!(graph.is_current_for_scenario(&doc, build.solid.as_ref(), &base_sc));
    assert!(graph.is_current_for_build(&doc, &build, &base_sc));

    // Composite EvidenceWorkspaceIdentity detects every drift dimension
    let fem_cert_sha = fem_res
        .integrity
        .as_ref()
        .map(|c| c.certificate_sha256.clone());
    let id_base = EvidenceWorkspaceIdentity::compute(
        &doc.name,
        graph.model_hash.as_str(),
        &graph.fem_brep_solid_sha256,
        fem_cert_sha.clone(),
        &base_sc,
        &ValidationPolicy::concept_design(),
    );
    let direct_combined = compute_evidence_scenario_identity(
        &doc.name,
        graph.model_hash.as_str(),
        &graph.fem_brep_solid_sha256,
        fem_cert_sha.as_deref(),
        &base_sc.scenario_digest_sha256(),
        &ValidationPolicy::concept_design().name,
        &ValidationPolicy::concept_design().policy_digest_sha256(),
    );
    assert_eq!(id_base.combined_sha256, direct_combined);
    assert!(id_base.diff_reasons_de(&id_base).is_empty());

    let id_policy_changed = EvidenceWorkspaceIdentity::compute(
        &doc.name,
        graph.model_hash.as_str(),
        &graph.fem_brep_solid_sha256,
        fem_cert_sha.clone(),
        &base_sc,
        &ValidationPolicy::industrial_release(),
    );
    assert_ne!(id_base.combined_sha256, id_policy_changed.combined_sha256);
    assert!(!id_base.diff_reasons_de(&id_policy_changed).is_empty());

    // Selective invalidation on scenario change: ONLY scenario-dependent nodes become Stale;
    // NODE_STRUCTURAL_FEM MUST remain Valid!
    let invalidated = graph.invalidate_scenario_dependent_nodes("Drehzahl/Temperatur geaendert");
    for expected_stale in [
        NODE_CLAMPING,
        NODE_WALL_THICKNESS,
        NODE_BALANCING,
        NODE_ROTORDYNAMICS,
        NODE_TOLERANCE_MONTE_CARLO,
        NODE_MONTE_CARLO,
        NODE_RELEASE_GATE,
    ] {
        assert_eq!(
            graph.nodes[expected_stale].status,
            EvidenceStatus::Stale,
            "Node '{expected_stale}' MUST be Stale after invalidate_scenario_dependent_nodes"
        );
        assert!(invalidated.contains(&expected_stale.to_string()));
    }
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid,
        "NODE_STRUCTURAL_FEM MUST remain Valid when ONLY scenario/OEM inputs changed!"
    );
    assert!(graph.verify_certificate_integrity());
    assert!(!graph.release_allowed);
    assert!(!graph.is_current_for_scenario(&doc, build.solid.as_ref(), &base_sc));
    let stale_dec = graph.evaluate_release(&ValidationPolicy::concept_design());
    assert!(!stale_dec.release_allowed);
    assert!(stale_dec
        .policy_report
        .violations
        .iter()
        .any(|v| v.code == "STALE_EVIDENCE"));

    // Incremental refresh with modified RPM, torque, temp, friction, and OEM spec keeps FEM Valid!
    let mut updated_sc = base_sc.clone();
    updated_sc.operating_rpm = Rpm(5_500.0);
    updated_sc.cutting_torque = TorqueNm(95.0);
    updated_sc.delta_temp_k = TemperatureDeltaK(18.0);
    updated_sc.workpiece_friction_mu = 0.24;
    updated_sc.manufacturer_spec = Some(
        ManufacturerSpecBinding::from_verified_source_bytes(
            b"SYNTH-REFRESH-OEM-DOC",
            "synth_refresh.txt",
            synthetic_draft(),
        )
        .expect("verified spec"),
    );
    let refresh_rep = graph.refresh_incremental(&doc, &build, &updated_sc);
    assert!(refresh_rep
        .recomputed_ids
        .contains(&NODE_CLAMPING.to_string()));
    assert_eq!(
        graph.nodes[NODE_STRUCTURAL_FEM].status,
        EvidenceStatus::Valid,
        "refresh_incremental with only scenario/OEM changes MUST preserve NODE_STRUCTURAL_FEM Valid!"
    );
    assert!(graph.is_current_for_scenario(&doc, build.solid.as_ref(), &updated_sc));
    assert!(!graph.is_current_for_scenario(&doc, build.solid.as_ref(), &base_sc));
}

#[test]
fn workholding_three_stage_parity_honesty_off_live_staging_and_cancel() {
    let base_req = WorkholdingRequirements::default();

    // 1. Contradictory & invalid requirements MUST fail closed before Stage 1
    let mut bad_id = base_req.clone();
    bad_id.workpiece_id = bad_id.workpiece_od;
    assert!(optimize_workholding_system(&bad_id).is_err());

    let mut bad_wall = base_req.clone();
    bad_wall.min_wall_thickness_mm = LengthMm(0.0);
    assert!(optimize_workholding_system(&bad_wall).is_err());

    let mut bad_force = base_req.clone();
    bad_force.min_clamping_force_kn = 0.0;
    assert!(optimize_workholding_system(&bad_force).is_err());

    let mut bad_nan = base_req.clone();
    bad_nan.max_mass_kg = f64::NAN;
    assert!(optimize_workholding_system(&bad_nan).is_err());

    // Tampered manufacturer_spec -> fail closed
    let mut tampered_spec = ManufacturerSpecBinding::from_verified_source_bytes(
        b"SYNTH-WH-SPEC",
        "synth_wh.txt",
        synthetic_draft(),
    )
    .expect("spec");
    tampered_spec.max_rpm = Rpm(99_000.0);
    let mut bad_tampered = base_req.clone();
    bad_tampered.manufacturer_spec = Some(tampered_spec);
    assert!(optimize_workholding_system(&bad_tampered).is_err());

    // Stricter OEM max_rpm (6000 < 8000 <= 10000) -> fail closed immediately (Baseline Bug 2a fixed!)
    let mut strict_rpm_draft = synthetic_draft();
    strict_rpm_draft.max_rpm = Rpm(6_000.0);
    let strict_rpm_spec = ManufacturerSpecBinding::from_verified_source_bytes(
        b"SYNTH-STRICT-RPM",
        "synth_rpm.txt",
        strict_rpm_draft,
    )
    .expect("strict rpm spec");
    let mut bad_rpm = base_req.clone();
    bad_rpm.operating_rpm = Rpm(8_000.0);
    bad_rpm.manufacturer_max_rpm = Rpm(10_000.0);
    bad_rpm.manufacturer_spec = Some(strict_rpm_spec);
    assert!(
        optimize_workholding_system(&bad_rpm).is_err(),
        "operating_rpm > spec.max_rpm MUST fail closed before Stage 1"
    );

    // Workpiece OD outside OEM bounds -> fail closed
    let mut tight_od_draft = synthetic_draft();
    tight_od_draft.max_rpm = Rpm(10_000.0);
    tight_od_draft.min_workpiece_od_mm = Some(LengthMm(50.0));
    tight_od_draft.max_workpiece_od_mm = Some(LengthMm(65.0));
    let tight_od_spec = ManufacturerSpecBinding::from_verified_source_bytes(
        b"SYNTH-TIGHT-OD",
        "synth_od.txt",
        tight_od_draft,
    )
    .expect("tight od spec");
    let mut bad_od = base_req.clone();
    bad_od.workpiece_od = LengthMm(40.0);
    bad_od.manufacturer_spec = Some(tight_od_spec);
    assert!(optimize_workholding_system(&bad_od).is_err());

    // Contradictory OEM max_clamping_force_n < req.min_clamping_force_kn * 1000 -> fail closed
    let mut low_fmax_draft = synthetic_draft();
    low_fmax_draft.max_rpm = Rpm(10_000.0);
    low_fmax_draft.max_clamping_force_n = Some(ForceN(20_000.0)); // 20 kN < 25 kN required!
    let low_fmax_spec = ManufacturerSpecBinding::from_verified_source_bytes(
        b"SYNTH-LOW-FMAX",
        "synth_fmax.txt",
        low_fmax_draft,
    )
    .expect("low fmax spec");
    let mut bad_fmax = base_req.clone();
    bad_fmax.min_clamping_force_kn = 25.0;
    bad_fmax.manufacturer_spec = Some(low_fmax_spec);
    assert!(optimize_workholding_system(&bad_fmax).is_err());

    // 2. Stage-1 & Stage-2 OEM draw-force & clamping-force parity BEFORE Top-K (Baseline Bug 2b fixed!)
    let mut draw_35_draft = synthetic_draft();
    draw_35_draft.max_rpm = Rpm(10_000.0);
    draw_35_draft.max_axial_draw_force_n = ForceN(35_000.0); // filters 44 kN & 56 kN in Stage 1!
    draw_35_draft.max_clamping_force_n = Some(ForceN(130_000.0));
    let draw_35_spec = ManufacturerSpecBinding::from_verified_source_bytes(
        b"SYNTH-DRAW-35",
        "synth_draw35.txt",
        draw_35_draft,
    )
    .expect("draw 35 spec");
    let req_draw35 = WorkholdingRequirements {
        manufacturer_spec: Some(draw_35_spec),
        max_brep_finalists: 2,
        ..base_req.clone()
    };
    let rep_draw35 = optimize_workholding_system(&req_draw35).expect("draw35 optimization");
    assert!(
        rep_draw35.stage1_passed_geometry < 132,
        "Stage 1 MUST prune >35 kN draw candidates before Stage 2 (got {})",
        rep_draw35.stage1_passed_geometry
    );
    assert!(
        !rep_draw35.finalists.is_empty(),
        "Valid <=35 kN candidates MUST reach Top-K instead of being starved by 56 kN violators!"
    );
    for fin in &rep_draw35.finalists {
        assert!(
            fin.params.axial_draw_force_kn <= 35.0 + 1e-6,
            "No Top-K finalist may exceed spec.max_axial_draw_force_n=35 kN, got {}",
            fin.params.axial_draw_force_kn
        );
        let clamp_rep = &fin
            .evidence_graph
            .artifacts
            .clamping
            .as_ref()
            .expect("clamping artifact")
            .result;
        assert!(
            clamp_rep.worst_case_static_radial_force_n <= 130_000.0 + 1e-6,
            "No Top-K finalist may exceed spec.max_clamping_force_n=130 kN, got {}",
            clamp_rep.worst_case_static_radial_force_n
        );
    }
    assert!(
        rep_draw35.stage3_screening_passed_count >= 1 && rep_draw35.best_candidate_id.is_some(),
        "Expected valid <=35 kN winner: {}",
        rep_draw35.summary_de
    );

    // 3. Honest verification level & strict ValidationPolicy enforcement (ConceptDesign vs IndustrialRelease)
    let req_concept = WorkholdingRequirements {
        max_brep_finalists: 2,
        ..base_req.clone()
    };
    let rep_concept = optimize_workholding_system_cancellable(
        &req_concept,
        &ValidationPolicy::concept_design(),
        None,
    )
    .expect("concept run");
    assert_eq!(rep_concept.policy_name, "concept_design");
    assert_eq!(
        rep_concept.requirements_sha256,
        req_concept.compute_digest_sha256()
    );
    let concept_best = rep_concept.best_finalist().expect("concept best finalist");
    assert!(concept_best.screening_passed);
    assert!(
        !concept_best.fem_verified,
        "Optimizer has structural_fem_load_case=None so fem_verified MUST be false"
    );
    assert!(concept_best.release_allowed);
    assert!(concept_best
        .verification_level_label_de
        .contains("Konzept-/Analytik-Screening"));

    let rep_ind = optimize_workholding_system_cancellable(
        &req_concept,
        &ValidationPolicy::industrial_release(),
        None,
    )
    .expect("industrial policy run");
    assert_eq!(rep_ind.policy_name, "industrial_release");
    assert_eq!(
        rep_ind.stage3_verified_count, 0,
        "IndustrialRelease MUST NOT be granted without benchmarked MC/FEM!"
    );
    assert!(rep_ind.stage3_screening_passed_count >= 1);
    let ind_best = rep_ind
        .best_finalist()
        .expect("screening concept leader present");
    assert!(ind_best.screening_passed);
    assert!(!ind_best.fem_verified);
    assert!(
        !ind_best.release_allowed,
        "IndustrialRelease finalist MUST have release_allowed == false"
    );
    assert!(!ind_best.policy_violations.is_empty());

    // Exact best_candidate_id lookup NEVER falls back to first release_allowed!
    let mut tampered_best_rep = rep_concept.clone();
    tampered_best_rep.best_candidate_id = Some("C999-MISSING".into());
    assert!(
        tampered_best_rep.best_finalist().is_none(),
        "best_finalist MUST match exact best_candidate_id and NEVER fall back!"
    );

    // 4. Off-live staging: pass on current concept/draft finalist, fail closed on stale/invalid ID/tamper
    let best_id = ind_best.params.candidate_id.clone();
    let staged = stage_workholding_candidate_off_live(&rep_ind, &best_id, &req_concept, 0.25)
        .expect("valid concept/draft finalist must stage cleanly off-live");
    assert_eq!(staged.candidate_id, best_id);
    assert!(staged.build.solid.is_some() && !staged.build.has_errors());
    assert!(staged.exact_mass_kg > 0.0 && staged.exact_mass_kg <= req_concept.max_mass_kg);
    assert_eq!(staged.brep_sha256.len(), 64);
    assert_eq!(
        staged.requirements_sha256,
        req_concept.compute_digest_sha256()
    );

    // Fail-closed on stale requirements
    let mut drifted_req = req_concept.clone();
    drifted_req.operating_rpm = Rpm(req_concept.operating_rpm.0 + 100.0);
    assert!(
        stage_workholding_candidate_off_live(&rep_ind, &best_id, &drifted_req, 0.25).is_err(),
        "Off-live staging MUST reject stale requirements fail-closed"
    );

    // Fail-closed on unknown candidate ID
    assert!(
        stage_workholding_candidate_off_live(&rep_ind, "C000-UNKNOWN", &req_concept, 0.25).is_err(),
        "Off-live staging MUST reject unknown candidate_id fail-closed"
    );

    // Fail-closed on failed/tampered finalist
    let mut tampered_fin_rep = rep_ind.clone();
    tampered_fin_rep.finalists[0].screening_passed = false;
    assert!(
        stage_workholding_candidate_off_live(&tampered_fin_rep, &best_id, &req_concept, 0.25)
            .is_err(),
        "Off-live staging MUST reject finalist with screening_passed == false"
    );
    let mut tampered_cert_rep = rep_ind.clone();
    tampered_cert_rep.finalists[0]
        .evidence_graph
        .overall_verdict = VerificationVerdict::Fail;
    assert!(
        stage_workholding_candidate_off_live(&tampered_cert_rep, &best_id, &req_concept, 0.25)
            .is_err(),
        "Off-live staging MUST reject tampered finalist evidence certificate"
    );

    // 5. Cooperative cancellation: pre-cancelled & mid-run cancellation
    let pre_cancel = CancellationToken::new();
    pre_cancel.cancel();
    let t0 = Instant::now();
    let pre_res = optimize_workholding_system_cancellable(
        &req_concept,
        &ValidationPolicy::concept_design(),
        Some(&pre_cancel),
    );
    assert!(pre_res.is_err());
    assert!(t0.elapsed() < Duration::from_secs(1));

    let mid_cancel = CancellationToken::new();
    let mid_cancel_bg = mid_cancel.clone();
    let stopper = std::thread::spawn(move || {
        std::thread::sleep(Duration::from_millis(5));
        mid_cancel_bg.cancel();
    });
    let heavy_req = WorkholdingRequirements {
        max_brep_finalists: 6,
        ..base_req
    };
    let mid_res = optimize_workholding_system_cancellable(
        &heavy_req,
        &ValidationPolicy::concept_design(),
        Some(&mid_cancel),
    );
    let _ = stopper.join();
    assert!(
        mid_res.is_err(),
        "Mid-run cancellation during 6-finalist B-Rep optimization MUST abort with Err"
    );
    let err_msg = mid_res.expect_err("cancelled");
    assert!(
        err_msg.contains("abgebrochen"),
        "Expected German cancellation message, got: {err_msg}"
    );
    let _ = (sha256_hex, VerifiedManufacturerDocument::clone);
}
