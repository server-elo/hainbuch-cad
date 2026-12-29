//! Cycle 19B2 Integrity Lab:
//! - Part A: Typed `OverallEngineeringVerdict` (`Pass`, `Fail`, `NotVerified`, `ReleaseBlocked`)
//!   with Evidence Graph & `industrial_release` policy gate integration.
//! - Part B: True 3D B-Rep GD&T Datum & Target Binding (`TnpKey` -> `FaceSignature` -> `ExplicitFaceId`),
//!   Negative Crossed-Datum control geometry, TNP survival across upstream edit / renumber + `.hcad` reopen,
//!   fail-closed `NotVerified` on deleted datum / 5-annotated-vs-4-passed / empty PMI, and persistent
//!   Model PMI vs. drawing-only annotation partitioning without double-counting.
//! - Part C: Authoritative (`ExplicitFeature` | `Modeled3DHelix`) vs. heuristic (`IsoCoreDrillMatch`)
//!   thread separation across SVG, PDF, DXF, hole table, STEP AP242 `THREAD:` comments, and PMI JSON
//!   on `sample_hainbuch_flange()`, the C19 opposed-blind-hole fixture (21 mm block, 1 mm web), and
//!   real 2×180° STEP-split through-bores.

use hainbuch_core::drawing::{
    export_drawing_dxf, export_drawing_pdf, export_step_ap242_with_pmi, generate_drawing,
    generate_drawing_with_tnp, partition_model_vs_drawing_pmi, DatumTag, DrawingDocument,
    GdtCallout, GdtSymbol,
};
use hainbuch_core::engineering::EngineeringScenario;
use hainbuch_core::evidence::{EngineeringEvidenceGraph, ValidationPolicy};
use hainbuch_core::metrology::{
    inspect_brep_metrology_adaptive_with_tnp, GdtBindingMethod, Iso14253Zone, MetrologyStatus,
};
use hainbuch_core::threads::{
    deduplicate_coaxial_threads, partition_authoritative_and_heuristic_threads, DetectedThread,
    ThreadDetectionSource,
};
use hainbuch_core::verify::{
    verify_part_engineering, CheckStatus, EngineeringSpec, EngineeringVerificationReport,
    OverallEngineeringVerdict,
};
use hainbuch_core::{BasePlane, FaceSignature, FeatureKind, PartDocument, PlaneRef};
use hainbuch_kernel::{BrepSolid, PlaneFrame};
use hainbuch_sketch::Sketch2D;
use std::sync::atomic::{AtomicU64, Ordering};

static LAB_TMP_SEQ: AtomicU64 = AtomicU64::new(1);

fn unique_tmp_path(stem: &str, ext: &str) -> std::path::PathBuf {
    let n = LAB_TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    std::env::temp_dir().join(format!(
        "hainbuch_c19b2_{stem}_{}_{n}.{ext}",
        std::process::id()
    ))
}

/// Builds the real OCCT Crossed-Datum control solid:
/// - Large outer cylinder Ø60 (`R=30`) centered at `(0, 0)` along Y (`Y ∈ [0, 25]`)
/// - Coaxial inspected blind bore Ø30 (`R=15`) centered at `(0, 0)` along Y (`Y ∈ [5, 25]`)
/// - Smaller Datum `A` cylinder Ø20 (`R=10`) centered at `(datum_a_ecc_x_mm, 0)` along Y (`Y ∈ [-20, 0]`)
///
/// Returns `(doc, sk_datum_id, ext_datum_id)`.
fn build_crossed_datum_control_doc(datum_a_ecc_x_mm: f64) -> (PartDocument, u32, u32) {
    let mut doc = PartDocument::empty("CrossedDatumControl");
    let mut sk_od = Sketch2D::new();
    sk_od.add_circle(0.0, 0.0, 30.0, false); // Ø60 coaxial
    let sk_od_id = doc.push_feature(
        "SkOD60",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_od,
        },
    );
    doc.push_feature(
        "ExtOD60",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_od_id,
            depth_mm: 25.0,
            symmetric: false,
            reverse: false,
        },
    );

    let mut sk_bore = Sketch2D::new();
    sk_bore.add_circle(0.0, 0.0, 15.0, false); // Ø30 coaxial with Ø60
    let sk_bore_id = doc.push_feature(
        "SkBore30",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 25.0),
            plane_feature_id: None,
            sketch: sk_bore,
        },
    );
    doc.push_feature(
        "CutBore30",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_bore_id,
            depth_mm: 20.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );

    let mut sk_datum = Sketch2D::new();
    sk_datum.add_circle(datum_a_ecc_x_mm, 0.0, 10.0, false); // Ø20 Datum A
    let sk_datum_id = doc.push_feature(
        "SkDatumA20",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_datum,
        },
    );
    let ext_datum_id = doc.push_feature(
        "ExtDatumA20",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_datum_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: true,
        },
    );
    (doc, sk_datum_id, ext_datum_id)
}

#[test]
fn teil_a_overall_engineering_verdict_and_industrial_release_policy_gate() {
    // 1. Re-export parity & wire serialization
    let top_level: hainbuch_core::OverallEngineeringVerdict =
        OverallEngineeringVerdict::ReleaseBlocked;
    assert_eq!(top_level.as_str(), "RELEASE_BLOCKED");
    assert!(top_level.blocks_release());
    assert!(!top_level.is_pass());
    assert_eq!(
        serde_json::to_value(top_level).expect("serialize"),
        serde_json::json!("RELEASE_BLOCKED")
    );
    assert_eq!(
        OverallEngineeringVerdict::from_wire_str("release_blocked"),
        Some(OverallEngineeringVerdict::ReleaseBlocked)
    );
    assert_eq!(
        OverallEngineeringVerdict::from_wire_str("not_verified"),
        Some(OverallEngineeringVerdict::NotVerified)
    );
    assert_eq!(
        OverallEngineeringVerdict::default(),
        OverallEngineeringVerdict::NotVerified
    );

    // 2. Strict fail-closed precedence
    assert_eq!(
        OverallEngineeringVerdict::evaluate(CheckStatus::Fail, Some(true), Some(true), Some(true)),
        OverallEngineeringVerdict::Fail
    );
    assert_eq!(
        OverallEngineeringVerdict::evaluate(CheckStatus::Pass, Some(false), Some(true), Some(true)),
        OverallEngineeringVerdict::Fail
    );
    assert_eq!(
        OverallEngineeringVerdict::evaluate(
            CheckStatus::NotVerified,
            Some(true),
            Some(false),
            Some(false)
        ),
        OverallEngineeringVerdict::NotVerified
    );
    assert_eq!(
        OverallEngineeringVerdict::evaluate(CheckStatus::Pass, Some(true), Some(true), Some(false)),
        OverallEngineeringVerdict::ReleaseBlocked
    );
    assert_eq!(
        OverallEngineeringVerdict::evaluate(CheckStatus::Warn, Some(true), Some(false), Some(true)),
        OverallEngineeringVerdict::ReleaseBlocked
    );
    assert_eq!(
        OverallEngineeringVerdict::evaluate(CheckStatus::Pass, Some(true), Some(true), Some(true)),
        OverallEngineeringVerdict::Pass
    );

    // 3. Real PartDocument + EngineeringEvidenceGraph + ValidationPolicy::industrial_release()
    let doc = PartDocument::sample_hainbuch_flange();
    let mut rep = verify_part_engineering(&doc, &EngineeringSpec::default(), 0.25);
    assert_eq!(rep.verdict, CheckStatus::Pass, "{:?}", rep.checks);
    assert_eq!(rep.overall_verdict, OverallEngineeringVerdict::Pass);
    assert!(rep.overall_passed);

    let build = doc.rebuild(0.25);
    let scenario = EngineeringScenario::default();
    let graph = EngineeringEvidenceGraph::build(&doc, &build, &scenario);
    let ind_policy = ValidationPolicy::industrial_release();
    let decision = graph.evaluate_release(&ind_policy);
    assert!(
        !decision.release_allowed,
        "industrial_release must block analytical/software-only evidence: {:?}",
        decision.policy_report.violations
    );

    let gated = rep.apply_evidence_gates(None, Some(&graph), Some(&decision));
    assert_eq!(gated, OverallEngineeringVerdict::ReleaseBlocked);
    assert_eq!(
        rep.overall_verdict,
        OverallEngineeringVerdict::ReleaseBlocked
    );
    assert!(!rep.overall_passed);

    // 4. Legacy JSON deserialization without `overall_verdict` / `overall_passed` fails closed!
    let mut raw_val = serde_json::to_value(&rep).expect("to_value");
    let obj = raw_val.as_object_mut().expect("object");
    obj.remove("overall_verdict");
    obj.remove("overall_passed");
    let legacy: EngineeringVerificationReport =
        serde_json::from_value(raw_val).expect("deserialize legacy report");
    assert_eq!(
        legacy.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!legacy.overall_passed);
}

#[test]
fn teil_b_crossed_datum_control_tnp_signature_faceid_renumber_reopen_and_delete() {
    let (mut doc, _sk_datum_id, ext_datum_id) = build_crossed_datum_control_doc(0.080);
    let out = doc.rebuild(0.05);
    assert!(!out.has_errors(), "{:?}", out.diagnostics);
    let solid = out.solid.as_ref().expect("solid");

    let large_cyl = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal && (2.0 * f.radius_mm - 60.0).abs() < 0.5)
        .expect("Ø60 outer cylinder");
    let bore_cyl = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && (2.0 * f.radius_mm - 30.0).abs() < 0.5)
        .expect("Ø30 bore cylinder");
    let datum_a_cyl = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal && (2.0 * f.radius_mm - 20.0).abs() < 0.5)
        .expect("Ø20 eccentric Datum A cylinder");

    let datum_a_tnp = out
        .tnp_registry
        .face_id_to_key
        .get(&datum_a_cyl.id)
        .cloned()
        .expect("Datum A TNP key");
    let bore_tnp = out
        .tnp_registry
        .face_id_to_key
        .get(&bore_cyl.id)
        .cloned()
        .expect("Bore TNP key");
    let datum_a_sig = FaceSignature::from(datum_a_cyl);
    let bore_sig = FaceSignature::from(bore_cyl);

    // Bind Datum A explicitly to the smaller eccentric Ø20 cylinder, and bind Runout + Concentricity
    // (tolerance 0.050 mm, strictly between ~0.001 mm coaxial and ~0.160 mm eccentric TIR!) to Ø30 bore.
    doc.pmi_datums.push(DatumTag {
        letter: "A".into(),
        x_mm: 0.0,
        y_mm: 0.0,
        target_face_id: Some(datum_a_cyl.id),
        tnp_face_key: Some(datum_a_tnp.clone()),
        target_face_signature: Some(datum_a_sig.clone()),
    });
    doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Runout,
        tolerance_mm: 0.050,
        datum: "A".into(),
        note: "Pruefbohrung Ø30 Rundlauf gegen exzentrisches Datum A".into(),
        target_face_id: Some(bore_cyl.id),
        tnp_face_key: Some(bore_tnp.clone()),
        target_face_signature: Some(bore_sig.clone()),
    });
    doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Concentricity,
        tolerance_mm: 0.050,
        datum: "A".into(),
        note: "Pruefbohrung Ø30 Konzentrizitaet gegen exzentrisches Datum A".into(),
        target_face_id: Some(bore_cyl.id),
        tnp_face_key: Some(bore_tnp.clone()),
        target_face_signature: Some(bore_sig.clone()),
    });

    // 1. TNP-bound verification MUST deterministically FAIL (never fall back to large coaxial Ø60!)
    let rep = verify_part_engineering(&doc, &EngineeringSpec::default(), 0.05);
    assert_eq!(rep.verdict, CheckStatus::Fail, "{:?}", rep.checks);
    assert_eq!(rep.overall_verdict, OverallEngineeringVerdict::Fail);
    assert!(!rep.overall_passed);
    let gdt = rep.gdt_metrology.as_ref().expect("gdt_metrology");
    assert_eq!(gdt.datum_axis_face_id, Some(datum_a_cyl.id));
    assert_ne!(gdt.datum_axis_face_id, Some(large_cyl.id));
    assert_eq!(gdt.overall_status, MetrologyStatus::Fail);
    assert!(!gdt.overall_passed);
    assert_eq!(gdt.annotated_model_pmi_count, 2);
    assert_eq!(gdt.evaluated_gdt_count, 2);
    assert_eq!(gdt.failed_gdt_count, 2);
    for chk in &gdt.gdt_checks {
        assert_eq!(chk.status, MetrologyStatus::Fail, "{chk:?}");
        assert_eq!(chk.decision_zone, Iso14253Zone::NonConformance, "{chk:?}");
        assert!(
            (chk.measured_mm - 0.160).abs() < 0.015,
            "expected ~0.160 mm against 0.080 mm eccentric Datum A, got {:.5} mm ({chk:?})",
            chk.measured_mm
        );
        assert_eq!(chk.resolved_target_face_id, Some(bore_cyl.id));
        assert_eq!(chk.resolved_datum_face_id, Some(datum_a_cyl.id));
        let trace = chk.binding_trace.as_ref().expect("binding_trace");
        assert_eq!(trace.target_method, GdtBindingMethod::TnpKey);
        assert_eq!(trace.datum_method, GdtBindingMethod::TnpKey);
        assert_eq!(trace.target_face_id, Some(bore_cyl.id));
        assert_eq!(trace.datum_face_id, Some(datum_a_cyl.id));
    }

    // 2. FaceSignature-only binding (with deliberately poisoned stale face_id = large_cyl.id!)
    //    MUST resolve via FaceSignature to the true eccentric Datum A and FAIL!
    let sig_datums = vec![DatumTag {
        letter: "A".into(),
        x_mm: 0.0,
        y_mm: 0.0,
        target_face_id: Some(large_cyl.id), // deliberately stale/wrong numeric ID!
        tnp_face_key: None,
        target_face_signature: Some(datum_a_sig.clone()),
    }];
    let sig_callouts = vec![GdtCallout {
        symbol: GdtSymbol::Runout,
        tolerance_mm: 0.050,
        datum: "A".into(),
        note: "Signatur-gebundene Bohrung".into(),
        target_face_id: Some(large_cyl.id), // deliberately stale/wrong numeric ID!
        tnp_face_key: None,
        target_face_signature: Some(bore_sig.clone()),
    }];
    let rep_sig = inspect_brep_metrology_adaptive_with_tnp(
        solid,
        &out.mesh,
        &sig_datums,
        &sig_callouts,
        None,
        Some(&out.tnp_registry),
    );
    assert_eq!(rep_sig.overall_status, MetrologyStatus::Fail);
    assert_eq!(
        rep_sig.gdt_checks[0].resolved_target_face_id,
        Some(bore_cyl.id)
    );
    assert_eq!(
        rep_sig.gdt_checks[0].resolved_datum_face_id,
        Some(datum_a_cyl.id)
    );
    let sig_trace = rep_sig.gdt_checks[0]
        .binding_trace
        .as_ref()
        .expect("sig trace");
    assert_eq!(sig_trace.target_method, GdtBindingMethod::FaceSignature);
    assert_eq!(sig_trace.datum_method, GdtBindingMethod::FaceSignature);

    // 3. ExplicitFaceId-only binding (no TNP, no signature) MUST resolve via ExplicitFaceId and FAIL!
    let fid_datums = vec![DatumTag {
        letter: "A".into(),
        x_mm: 0.0,
        y_mm: 0.0,
        target_face_id: Some(datum_a_cyl.id),
        tnp_face_key: None,
        target_face_signature: None,
    }];
    let fid_callouts = vec![GdtCallout {
        symbol: GdtSymbol::Runout,
        tolerance_mm: 0.050,
        datum: "A".into(),
        note: "FaceID-gebundene Bohrung".into(),
        target_face_id: Some(bore_cyl.id),
        tnp_face_key: None,
        target_face_signature: None,
    }];
    let rep_fid = inspect_brep_metrology_adaptive_with_tnp(
        solid,
        &out.mesh,
        &fid_datums,
        &fid_callouts,
        None,
        Some(&out.tnp_registry),
    );
    assert_eq!(rep_fid.overall_status, MetrologyStatus::Fail);
    let fid_trace = rep_fid.gdt_checks[0]
        .binding_trace
        .as_ref()
        .expect("fid trace");
    assert_eq!(fid_trace.target_method, GdtBindingMethod::ExplicitFaceId);
    assert_eq!(fid_trace.datum_method, GdtBindingMethod::ExplicitFaceId);

    // 4. Positive coaxial control (Datum A centered at 0.0 mm): TNP-bound Datum A -> deterministic PASS!
    let (mut coax_doc, _, _) = build_crossed_datum_control_doc(0.0);
    let coax_out = coax_doc.rebuild(0.05);
    let coax_bore = coax_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && (2.0 * f.radius_mm - 30.0).abs() < 0.5)
        .expect("coax bore");
    let coax_datum = coax_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal && (2.0 * f.radius_mm - 20.0).abs() < 0.5)
        .expect("coax Datum A");
    coax_doc.pmi_datums.push(DatumTag {
        letter: "A".into(),
        x_mm: 0.0,
        y_mm: 0.0,
        target_face_id: Some(coax_datum.id),
        tnp_face_key: coax_out
            .tnp_registry
            .face_id_to_key
            .get(&coax_datum.id)
            .cloned(),
        target_face_signature: Some(FaceSignature::from(coax_datum)),
    });
    coax_doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Runout,
        tolerance_mm: 0.050,
        datum: "A".into(),
        note: "Koaxiale Pruefbohrung".into(),
        target_face_id: Some(coax_bore.id),
        tnp_face_key: coax_out
            .tnp_registry
            .face_id_to_key
            .get(&coax_bore.id)
            .cloned(),
        target_face_signature: Some(FaceSignature::from(coax_bore)),
    });
    let coax_rep = verify_part_engineering(&coax_doc, &EngineeringSpec::default(), 0.05);
    assert_eq!(coax_rep.verdict, CheckStatus::Pass, "{:?}", coax_rep.checks);
    assert_eq!(coax_rep.overall_verdict, OverallEngineeringVerdict::Pass);
    let coax_gdt = coax_rep.gdt_metrology.as_ref().expect("coax gdt");
    assert_eq!(coax_gdt.overall_status, MetrologyStatus::Pass);
    assert!(coax_gdt.gdt_checks[0].measured_mm < 0.005);

    // 5. Upstream edit / Face-ID renumbering + .hcad save/reopen:
    //    Add a bolt circle pattern on the Ø60 flange to shift OCCT face indices AND poison the raw
    //    numeric `target_face_id` to `Some(999)` so ONLY persistent TNP keys can resolve live faces!
    doc.push_feature(
        "RenumberBoltCircle",
        FeatureKind::CircularHolePattern {
            plane: PlaneRef::new(BasePlane::Top, 25.0),
            bolt_circle_dia_mm: 46.0,
            hole_dia_mm: 5.0,
            count: 6,
            start_angle_deg: 0.0,
            depth_mm: 25.0,
            through_all: true,
        },
    );
    doc.pmi_datums[0].target_face_id = Some(999);
    doc.pmi_gdt[0].target_face_id = Some(999);
    doc.pmi_gdt[1].target_face_id = Some(999);

    let hcad_path = unique_tmp_path("crossed_datum_reopen", "hcad");
    doc.save_to_file(&hcad_path).expect("save .hcad");
    let mut reopened = PartDocument::load_from_file(&hcad_path).expect("reopen .hcad");
    let _ = std::fs::remove_file(&hcad_path);

    let re_out = reopened.rebuild(0.05);
    assert!(!re_out.has_errors(), "{:?}", re_out.diagnostics);
    let re_bore = re_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && (2.0 * f.radius_mm - 30.0).abs() < 0.5)
        .expect("reopened Ø30 bore");
    let re_datum_a = re_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal && (2.0 * f.radius_mm - 20.0).abs() < 0.5)
        .expect("reopened Ø20 Datum A");
    assert!(
        re_out.mesh.faces.len() > out.mesh.faces.len(),
        "adding 6 bolt holes must alter topology/face count"
    );

    let re_rep = verify_part_engineering(&reopened, &EngineeringSpec::default(), 0.05);
    assert_eq!(re_rep.verdict, CheckStatus::Fail, "{:?}", re_rep.checks);
    assert_eq!(re_rep.overall_verdict, OverallEngineeringVerdict::Fail);
    let re_gdt = re_rep.gdt_metrology.as_ref().expect("reopened gdt");
    assert_eq!(re_gdt.datum_axis_face_id, Some(re_datum_a.id));
    for chk in &re_gdt.gdt_checks {
        assert_eq!(chk.status, MetrologyStatus::Fail);
        assert_eq!(chk.resolved_target_face_id, Some(re_bore.id));
        assert_eq!(chk.resolved_datum_face_id, Some(re_datum_a.id));
        assert!((chk.measured_mm - 0.160).abs() < 0.015);
        let tr = chk.binding_trace.as_ref().expect("reopen trace");
        assert_eq!(tr.target_method, GdtBindingMethod::TnpKey);
        assert_eq!(tr.datum_method, GdtBindingMethod::TnpKey);
    }

    // 6. Deleting/suppressing Datum A's cylinder MUST yield NotVerified (ZERO fallback to Ø60!)
    reopened
        .feature_mut(ext_datum_id)
        .expect("ExtDatumA20 feature")
        .suppressed = true;
    let del_rep = verify_part_engineering(&reopened, &EngineeringSpec::default(), 0.05);
    assert_eq!(
        del_rep.verdict,
        CheckStatus::NotVerified,
        "deleted Datum A must yield NotVerified, never fallback PASS: {:?}",
        del_rep.checks
    );
    assert_eq!(
        del_rep.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!del_rep.overall_passed);
    let del_gdt = del_rep.gdt_metrology.as_ref().expect("del gdt");
    assert_eq!(del_gdt.datum_axis_face_id, None);
    assert_eq!(del_gdt.overall_status, MetrologyStatus::NotVerified);
    assert!(!del_gdt.overall_passed);
    assert_eq!(del_gdt.not_verified_gdt_count, 2);
    assert_eq!(del_gdt.passed_gdt_count, 0);
    for chk in &del_gdt.gdt_checks {
        assert_eq!(chk.status, MetrologyStatus::NotVerified);
        assert!(!chk.passed);
        assert_eq!(chk.resolved_datum_face_id, None);
        let tr = chk.binding_trace.as_ref().expect("del trace");
        assert_eq!(tr.datum_method, GdtBindingMethod::Unresolved);
    }
}

#[test]
fn teil_b_five_annotated_vs_four_passed_empty_pmi_and_model_vs_drawing_partition() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.15);
    let solid = out.solid.as_ref().expect("flange solid");

    let top_plane = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.95)
        .expect("planar face");
    let bore_34 = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && (2.0 * f.radius_mm - 34.0).abs() < 0.5)
        .expect("Ø34 bore");
    let od_110 = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal && (2.0 * f.radius_mm - 110.0).abs() < 0.5)
        .expect("Ø110 OD");
    let hub_64 = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && !f.is_internal && (2.0 * f.radius_mm - 64.0).abs() < 0.5)
        .expect("Ø64 hub");

    // 1. Empty PMI: metrology overall_passed MUST be false / NotVerified; verify with
    //    require_pmi_gdt_present = true MUST yield explicit CheckStatus::NotVerified!
    let empty_met = inspect_brep_metrology_adaptive_with_tnp(
        solid,
        &out.mesh,
        &[],
        &[],
        None,
        Some(&out.tnp_registry),
    );
    assert_eq!(empty_met.overall_status, MetrologyStatus::NotVerified);
    assert!(!empty_met.overall_passed);
    assert_eq!(empty_met.annotated_model_pmi_count, 0);
    assert_eq!(empty_met.evaluated_gdt_count, 0);

    let req_pmi_spec = EngineeringSpec {
        verify_pmi_gdt: true,
        require_pmi_gdt_present: true,
        ..EngineeringSpec::default()
    };
    let empty_verify = verify_part_engineering(&doc, &req_pmi_spec, 0.25);
    assert_eq!(empty_verify.verdict, CheckStatus::NotVerified);
    assert_eq!(
        empty_verify.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!empty_verify.overall_passed);
    assert!(
        empty_verify
            .checks
            .iter()
            .any(|c| c.category == "GD&T" && c.status == CheckStatus::NotVerified),
        "{:?}",
        empty_verify.checks
    );

    // Also: Datum A authored with 0 GD&T callouts MUST yield NotVerified even under default spec!
    doc.pmi_datums.push(DatumTag {
        letter: "A".into(),
        x_mm: 0.0,
        y_mm: 0.0,
        target_face_id: Some(od_110.id),
        tnp_face_key: out.tnp_registry.face_id_to_key.get(&od_110.id).cloned(),
        target_face_signature: Some(FaceSignature::from(od_110)),
    });
    let datum_only_verify = verify_part_engineering(&doc, &EngineeringSpec::default(), 0.25);
    assert_eq!(datum_only_verify.verdict, CheckStatus::NotVerified);
    assert_eq!(
        datum_only_verify.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );

    // 2. 5 annotated model PMI callouts: 4 valid/passing + 1 incompatible/unsupported (Flatness bound
    //    to a cylinder -> MUST NOT fall back to worst-case planar face, MUST yield NotVerified!)
    doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Flatness,
        tolerance_mm: 0.02,
        datum: String::new(),
        note: "Stirnflaeche".into(),
        target_face_id: Some(top_plane.id),
        tnp_face_key: out.tnp_registry.face_id_to_key.get(&top_plane.id).cloned(),
        target_face_signature: Some(FaceSignature::from(top_plane)),
    });
    doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Cylindricity,
        tolerance_mm: 0.02,
        datum: String::new(),
        note: "Zentralbohrung Ø34".into(),
        target_face_id: Some(bore_34.id),
        tnp_face_key: out.tnp_registry.face_id_to_key.get(&bore_34.id).cloned(),
        target_face_signature: Some(FaceSignature::from(bore_34)),
    });
    doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Runout,
        tolerance_mm: 0.02,
        datum: "A".into(),
        note: "Spannnabe Ø64".into(),
        target_face_id: Some(hub_64.id),
        tnp_face_key: out.tnp_registry.face_id_to_key.get(&hub_64.id).cloned(),
        target_face_signature: Some(FaceSignature::from(hub_64)),
    });
    doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Concentricity,
        tolerance_mm: 0.02,
        datum: "A".into(),
        note: "Zentralbohrung Ø34 zu A".into(),
        target_face_id: Some(bore_34.id),
        tnp_face_key: out.tnp_registry.face_id_to_key.get(&bore_34.id).cloned(),
        target_face_signature: Some(FaceSignature::from(bore_34)),
    });
    // 5th callout: Flatness bound explicitly to a CYLINDRICAL face -> incompatible -> NotVerified!
    doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Flatness,
        tolerance_mm: 0.02,
        datum: String::new(),
        note: "Falsch gebundene Ebenheit auf Zylinder".into(),
        target_face_id: Some(hub_64.id),
        tnp_face_key: out.tnp_registry.face_id_to_key.get(&hub_64.id).cloned(),
        target_face_signature: Some(FaceSignature::from(hub_64)),
    });

    let rep5 = verify_part_engineering(&doc, &EngineeringSpec::default(), 0.15);
    assert_eq!(rep5.verdict, CheckStatus::NotVerified, "{:?}", rep5.checks);
    assert_eq!(rep5.overall_verdict, OverallEngineeringVerdict::NotVerified);
    assert!(!rep5.overall_passed);
    let gdt5 = rep5.gdt_metrology.as_ref().expect("gdt5");
    assert_eq!(gdt5.annotated_model_pmi_count, 5);
    assert_eq!(gdt5.evaluated_gdt_count, 5);
    assert_eq!(gdt5.passed_gdt_count, 4);
    assert_eq!(gdt5.not_verified_gdt_count, 1);
    assert_eq!(gdt5.failed_gdt_count, 0);
    assert_eq!(gdt5.overall_status, MetrologyStatus::NotVerified);
    assert!(!gdt5.overall_passed);
    assert_eq!(
        gdt5.soll_ist_summary(),
        "5 annotiert / 5 geprüft (4 PASS, 1 NOT_VERIFIED, 0 FAIL)"
    );
    assert_eq!(gdt5.gdt_checks[4].status, MetrologyStatus::NotVerified);

    // 3. Persistent Model PMI vs. Drawing-Only separation without double-counting:
    //    `DrawingDocument::for_part(&doc)` mirrors the 5 model PMI items; adding 1 drawing-only
    //    callout must yield 5 model + 1 drawing-only = 6 deduplicated total (NEVER 5 + 6 = 11!).
    let mut drw_cfg = DrawingDocument::for_part(&doc);
    drw_cfg.gdt_callouts.push(GdtCallout {
        symbol: GdtSymbol::Angularity,
        tolerance_mm: 0.05,
        datum: "A".into(),
        note: "Reine Zeichnungsnotiz (Drawing-Only)".into(),
        ..Default::default()
    });
    let part = partition_model_vs_drawing_pmi(&doc, &drw_cfg);
    assert_eq!(part.model_pmi_datum_ids.len(), 1);
    assert_eq!(part.drawing_only_datum_ids.len(), 0);
    assert_eq!(part.model_pmi_gdt_count, 5);
    assert_eq!(part.drawing_only_gdt_count, 1);
    assert_eq!(part.deduplicated_total_gdt_count, 6);

    let drw_out = generate_drawing_with_tnp(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &drw_cfg,
        Some(&out.tnp_registry),
    );
    assert_eq!(drw_out.pmi_partition, part);
}

#[test]
fn teil_c_sample_flange_has_zero_heuristic_m12x15_in_svg_pdf_dxf_step_and_pmi_json() {
    let flange = PartDocument::sample_hainbuch_flange();
    let out = flange.rebuild(0.25);
    assert!(!out.has_errors(), "{:?}", out.diagnostics);
    let solid = out.solid.as_ref().expect("flange solid");

    // RebuildOutput exposes authoritative vs heuristic cleanly
    assert!(
        out.authoritative_threads().is_empty(),
        "smooth Ø10.5 bolt holes must have 0 authoritative threads: {:?}",
        out.authoritative_threads()
    );
    assert_eq!(
        out.heuristic_thread_hints().len(),
        6,
        "6 smooth Ø10.5 holes should appear only in heuristic_thread_hints"
    );
    assert!(out
        .heuristic_thread_hints()
        .iter()
        .all(|t| t.source == ThreadDetectionSource::IsoCoreDrillMatch && !t.is_authoritative()));

    let mut cfg = DrawingDocument::for_part(&flange);
    cfg.show_hole_table = true;
    let drw = generate_drawing(
        &flange,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );

    // 1. DrawingOutput strictly separates authoritative threads (0) from heuristic hints (6)
    assert!(
        drw.detected_threads.is_empty(),
        "sample_hainbuch_flange must have 0 authoritative threads in DrawingOutput: {:?}",
        drw.detected_threads
    );
    assert_eq!(
        drw.heuristic_thread_hints.len(),
        6,
        "expected 6 heuristic M12x1.5 hints separately: {:?}",
        drw.heuristic_thread_hints
    );
    assert!(
        drw.hole_table.iter().all(|h| h.thread_label.is_none()),
        "hole table must NOT tag smooth Ø10.5 holes as M12x1.5: {:?}",
        drw.hole_table
    );

    // 2. Real SVG, PDF, DXF MUST contain 0 occurrences of M12x1.5!
    assert_eq!(drw.svg.matches("M12x1.5").count(), 0, "SVG leaked M12x1.5");
    let pdf_str = String::from_utf8_lossy(&export_drawing_pdf(&drw)).into_owned();
    assert_eq!(pdf_str.matches("M12x1.5").count(), 0, "PDF leaked M12x1.5");
    let dxf_str = export_drawing_dxf(&drw);
    assert_eq!(dxf_str.matches("M12x1.5").count(), 0, "DXF leaked M12x1.5");
    assert!(
        !dxf_str.contains("\n8\nTHREADS\n"),
        "DXF must not emit THREADS entities for smooth holes"
    );

    // 3. Real STEP AP242 + PMI-JSON sidecar: 0 `THREAD:` comments, 0 `"threads"`, 6 `"heuristic_thread_hints"`!
    let step_path = unique_tmp_path("flange_no_m12x15", "step");
    let _ = export_step_ap242_with_pmi(solid, &drw, &step_path).expect("export STEP AP242");
    let step_str = std::fs::read_to_string(&step_path).expect("read step");
    let pmi_json_path = step_path.with_extension("pmi.json");
    let pmi_json_str = std::fs::read_to_string(&pmi_json_path).expect("read pmi json");
    let _ = std::fs::remove_file(&step_path);
    let _ = std::fs::remove_file(&pmi_json_path);

    assert_eq!(
        step_str.matches("THREAD:").count(),
        0,
        "STEP AP242 must contain 0 THREAD: comments for smooth flange holes"
    );
    assert!(!step_str.contains("M12x1.5"));

    let pmi_val: serde_json::Value = serde_json::from_str(&pmi_json_str).expect("parse pmi json");
    assert_eq!(
        pmi_val["threads"].as_array().expect("threads array").len(),
        0,
        "PMI JSON 'threads' must be empty for smooth flange: {pmi_val}"
    );
    let hints = pmi_val["heuristic_thread_hints"]
        .as_array()
        .expect("heuristic_thread_hints array");
    assert_eq!(hints.len(), 6);
    for h in hints {
        assert_eq!(h["designation"], "M12x1.5");
        assert_eq!(h["authoritative"], false);
        assert_eq!(h["unverified_hint"], true);
    }
}

#[test]
fn teil_c_c19_opposed_blind_hole_fixture_threads_only_explicit_hole() {
    // C19 Opposed-Blind-Hole-Fixture: 40×21×40 block (`Y ∈ [0, 21]`), two opposing coaxial
    // Ø10×10 blind holes separated by a 1 mm solid web (`Y ∈ [0, 10]` and `Y ∈ [11, 21]`).
    let mut doc = PartDocument::empty("C19_OpposedBlindHoles_21mm");
    let mut sk_blk = Sketch2D::new();
    sk_blk.add_rectangle(-20.0, -20.0, 40.0, 40.0, false);
    let sk_blk_id = doc.push_feature(
        "SkBlock",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_blk,
        },
    );
    doc.push_feature(
        "ExtBlock21",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_blk_id,
            depth_mm: 21.0,
            symmetric: false,
            reverse: false,
        },
    );

    // Bottom blind hole: Y ∈ [0, 10], Ø10.0 mm (remains SMOOTH / unthreaded!)
    let mut sk_bot = Sketch2D::new();
    sk_bot.add_circle(0.0, 0.0, 5.0, false);
    let sk_bot_id = doc.push_feature(
        "SkBotBlind",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_bot,
        },
    );
    doc.push_feature(
        "CutBotBlind10",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_bot_id,
            depth_mm: 10.0,
            through_all: false,
            symmetric: false,
            reverse: false,
        },
    );

    // Top blind hole: Y ∈ [11, 21], Ø10.0 mm (receives explicit M12 thread!)
    let mut sk_top = Sketch2D::new();
    sk_top.add_circle(0.0, 0.0, 5.0, false);
    let sk_top_id = doc.push_feature(
        "SkTopBlind",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 21.0),
            plane_feature_id: None,
            sketch: sk_top,
        },
    );
    doc.push_feature(
        "CutTopBlind10",
        FeatureKind::ExtrudeCut {
            sketch_id: sk_top_id,
            depth_mm: 10.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );

    let pre_out = doc.rebuild(0.2);
    assert!(!pre_out.has_errors(), "{:?}", pre_out.diagnostics);
    let top_bore_face = pre_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && f.centroid[1] > 12.0)
        .expect("top blind hole face Y in [11, 21]");
    let bot_bore_face = pre_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && f.centroid[1] < 9.0)
        .expect("bottom blind hole face Y in [0, 10]");
    assert_ne!(top_bore_face.id, bot_bore_face.id);

    // Attach explicit M12 thread ONLY on the top blind hole
    let th_id = doc.push_feature(
        "Gewinde_Oben_M12",
        FeatureKind::Thread {
            face_id: top_bore_face.id,
            face_signature: Some(FaceSignature::from(top_bore_face)),
            plane: PlaneRef::new(BasePlane::Top, 21.0),
            x_mm: 0.0,
            y_mm: 0.0,
            designation: "M12".into(),
            nominal_dia_mm: 12.0,
            pitch_mm: 1.75,
            length_mm: 10.0,
            through_all: false,
            is_internal: true,
            left_hand: false,
            modeled_3d: false,
            add_chamfer_lead: false,
        },
    );
    doc.auto_bind_tnp_for_feature(th_id, &pre_out.tnp_registry);

    let out = doc.rebuild(0.2);
    assert!(!out.has_errors(), "{:?}", out.diagnostics);
    let solid = out.solid.as_ref().expect("solid");

    let mut cfg = DrawingDocument::for_part(&doc);
    cfg.show_hole_table = true;
    let drw = generate_drawing_with_tnp(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
        Some(&out.tnp_registry),
    );

    // Exactly 1 authoritative thread (top blind hole Y ≈ 16 mm); bottom blind hole stays plain!
    assert_eq!(
        drw.detected_threads.len(),
        1,
        "only the top blind hole may have an authoritative thread: {:?}",
        drw.detected_threads
    );
    assert_eq!(drw.detected_threads[0].designation, "M12");
    assert!(drw.detected_threads[0].is_authoritative());
    assert!(
        drw.detected_threads[0].axis_origin[1] > 12.0,
        "thread must be localized to top blind hole (Y > 12), got {:?}",
        drw.detected_threads[0].axis_origin
    );

    // Hole table MUST keep BOTH opposing blind holes separate across the 1 mm web:
    // 1 threaded (`M12`) + 1 smooth (`None`)!
    assert_eq!(
        drw.hole_table.len(),
        2,
        "1 mm web must keep opposing blind holes as 2 distinct hole-table rows: {:?}",
        drw.hole_table
    );
    let threaded_rows = drw
        .hole_table
        .iter()
        .filter(|h| h.thread_label.as_deref() == Some("M12"))
        .count();
    let smooth_rows = drw
        .hole_table
        .iter()
        .filter(|h| h.thread_label.is_none())
        .count();
    assert_eq!(threaded_rows, 1, "hole_table={:?}", drw.hole_table);
    assert_eq!(smooth_rows, 1, "hole_table={:?}", drw.hole_table);

    // SVG / PDF / DXF / STEP / PMI-JSON parity: strictly 1 thread!
    assert_eq!(
        drw.svg.matches(">M12<").count(),
        1,
        "SVG must render 1 M12 thread callout"
    );
    let pdf_str = String::from_utf8_lossy(&export_drawing_pdf(&drw)).into_owned();
    assert_eq!(
        pdf_str.matches("(M12) Tj").count(),
        1,
        "PDF must render 1 M12 thread callout"
    );
    let dxf_str = export_drawing_dxf(&drw);
    assert_eq!(
        dxf_str.matches("0\nARC\n8\nTHREADS\n").count(),
        1,
        "DXF must emit 1 thread ARC"
    );
    assert_eq!(
        dxf_str.matches("0\nTEXT\n8\nTHREADS\n").count(),
        1,
        "DXF must emit 1 thread TEXT"
    );

    let step_path = unique_tmp_path("opposed_blind_hole", "step");
    let _ = export_step_ap242_with_pmi(solid, &drw, &step_path).expect("export step");
    let step_str = std::fs::read_to_string(&step_path).expect("read step");
    let pmi_json_path = step_path.with_extension("pmi.json");
    let pmi_json_str = std::fs::read_to_string(&pmi_json_path).expect("read pmi json");
    let _ = std::fs::remove_file(&step_path);
    let _ = std::fs::remove_file(&pmi_json_path);

    assert_eq!(step_str.matches("THREAD: M12").count(), 1);
    let pmi_val: serde_json::Value = serde_json::from_str(&pmi_json_str).expect("parse pmi");
    assert_eq!(pmi_val["threads"].as_array().expect("threads").len(), 1);
    assert_eq!(pmi_val["threads"][0]["designation"], "M12");
}

#[test]
fn teil_c_split_2x180_through_bore_deduplicates_to_exact_one_authoritative_thread() {
    // Construct a real 2×180° circumferentially split through-bore (Ø8.5 mm M10 core bore)
    // and STEP round-trip it so OCCT preserves both 180° half-cylinder faces.
    let blk = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).expect("blk");
    let cyl = BrepSolid::make_cylinder(4.25, 24.0, [0.0, -2.0, 0.0], [0.0, 1.0, 0.0]).expect("cyl");
    let base = blk.cut(&cyl).expect("cut bore");
    let base_cyl_fid = base
        .tessellate(0.2, 0.25)
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal)
        .expect("cyl face")
        .id;
    let split_solid = base
        .split_face(base_cyl_fid, &PlaneFrame::right())
        .expect("split 2x180");

    let step_in_path = unique_tmp_path("split_2x180_in", "step");
    split_solid
        .export_step(&step_in_path)
        .expect("export split step");

    let mut doc = PartDocument::empty("Split2x180ThroughBore");
    doc.push_feature(
        "ImportedSplitBore",
        FeatureKind::ImportedStep {
            path: step_in_path.clone(),
        },
    );
    let pre_out = doc.rebuild(0.2);
    assert!(!pre_out.has_errors(), "{:?}", pre_out.diagnostics);
    let half_faces: Vec<_> = pre_out
        .mesh
        .faces
        .iter()
        .filter(|f| f.is_cylindrical && f.is_internal && (2.0 * f.radius_mm - 8.5).abs() < 0.2)
        .collect();
    assert_eq!(
        half_faces.len(),
        2,
        "expected exactly 2 x 180° split half-cylinder faces, got {}",
        half_faces.len()
    );

    // Attach explicit M10 thread features on BOTH 180° split half-faces to prove full dedup!
    for (idx, hf) in half_faces.iter().enumerate() {
        doc.push_feature(
            format!("Gewinde_M10_Half_{}", idx + 1),
            FeatureKind::Thread {
                face_id: hf.id,
                face_signature: Some(FaceSignature::from(*hf)),
                plane: PlaneRef::new(BasePlane::Top, 0.0),
                x_mm: 0.0,
                y_mm: 0.0,
                designation: "M10".into(),
                nominal_dia_mm: 10.0,
                pitch_mm: 1.5,
                length_mm: 20.0,
                through_all: true,
                is_internal: true,
                left_hand: false,
                modeled_3d: false,
                add_chamfer_lead: false,
            },
        );
    }

    let out = doc.rebuild(0.2);
    assert!(!out.has_errors(), "{:?}", out.diagnostics);
    let solid = out.solid.as_ref().expect("rebuilt split solid");

    // Unit-level dedup sanity check on two explicit half-cylinder threads
    let raw_pair = vec![
        DetectedThread::explicit(
            half_faces[0].id,
            "M10",
            10.0,
            1.5,
            8.5,
            20.0,
            [0.0, 10.0, 0.0],
            [0.0, 1.0, 0.0],
            true,
            false,
            false,
        ),
        DetectedThread::explicit(
            half_faces[1].id,
            "M10",
            10.0,
            1.5,
            8.5,
            20.0,
            [0.0, 10.0, 0.0],
            [0.0, -1.0, 0.0],
            true,
            false,
            false,
        ),
    ];
    let deduped = deduplicate_coaxial_threads(raw_pair);
    assert_eq!(deduped.len(), 1);
    let (auth_part, heur_part) = partition_authoritative_and_heuristic_threads(&deduped);
    assert_eq!(auth_part.len(), 1);
    assert!(heur_part.is_empty());

    // End-to-end Drawing + SVG + PDF + DXF + STEP AP242 + PMI-JSON: EXACTLY 1 M10 thread!
    let mut cfg = DrawingDocument::for_part(&doc);
    cfg.show_hole_table = true;
    let drw = generate_drawing_with_tnp(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
        Some(&out.tnp_registry),
    );
    assert_eq!(
        drw.detected_threads.len(),
        1,
        "2x180° split through-bore must deduplicate to exact 1 authoritative thread: {:?}",
        drw.detected_threads
    );
    assert_eq!(drw.detected_threads[0].designation, "M10");
    assert!(drw.detected_threads[0].is_authoritative());
    assert!(drw.heuristic_thread_hints.is_empty());
    assert_eq!(drw.hole_table.len(), 1);
    assert_eq!(drw.hole_table[0].thread_label.as_deref(), Some("M10"));

    assert_eq!(drw.svg.matches(">M10<").count(), 1);
    let pdf_str = String::from_utf8_lossy(&export_drawing_pdf(&drw)).into_owned();
    assert_eq!(pdf_str.matches("(M10) Tj").count(), 1);
    let dxf_str = export_drawing_dxf(&drw);
    assert_eq!(dxf_str.matches("0\nARC\n8\nTHREADS\n").count(), 1);
    assert_eq!(dxf_str.matches("0\nTEXT\n8\nTHREADS\n").count(), 1);

    let step_out_path = unique_tmp_path("split_2x180_out", "step");
    let _ = export_step_ap242_with_pmi(solid, &drw, &step_out_path).expect("export step");
    let step_str = std::fs::read_to_string(&step_out_path).expect("read step");
    let pmi_json_path = step_out_path.with_extension("pmi.json");
    let pmi_json_str = std::fs::read_to_string(&pmi_json_path).expect("read pmi json");
    let _ = std::fs::remove_file(&step_out_path);
    let _ = std::fs::remove_file(&pmi_json_path);
    let _ = std::fs::remove_file(&step_in_path);

    assert_eq!(step_str.matches("THREAD: M10").count(), 1);
    let pmi_val: serde_json::Value = serde_json::from_str(&pmi_json_str).expect("parse pmi");
    assert_eq!(pmi_val["threads"].as_array().expect("threads").len(), 1);
    assert_eq!(pmi_val["threads"][0]["designation"], "M10");
    assert_eq!(pmi_val["threads"][0]["authoritative"], true);
    assert_eq!(
        pmi_val["heuristic_thread_hints"]
            .as_array()
            .expect("hints")
            .len(),
        0
    );
}

#[test]
fn teil_b_angled_planar_facet_cannot_hijack_legacy_runout_while_explicit_axial_runout_works() {
    use hainbuch_core::metrology::Iso1940Grade;
    use hainbuch_kernel::SurfaceKind;
    use std::path::PathBuf;

    // 1. Synthetic OCCT control geometry:
    //    - Coaxial Ø60×40 outer cylinder (Datum A, along Y)
    //    - Coaxial Ø30×40 through-bore (true radial runout ≈ 0.000 mm)
    //    - Perpendicular flat bottom/top planes (|dot(n, A)| = 1.0 > 0.985)
    //    - Intentional 15° bevel plane cut at the top outer rim (`|dot(n, A)| = cos(15°) ≈ 0.9659`,
    //      axial projection height ≈ 4.0 mm >> 0.010 mm tolerance!)
    //    - Plus a 0.5° subtly tilted axial face (`|dot(n, A)| = cos(0.5°) ≈ 0.99996 > 0.985`,
    //      axial wobble ≈ 0.13 mm > 0.010 mm tolerance) to prove real axial runout failure IS caught
    //      when explicitly targeted.
    let cyl_od =
        BrepSolid::make_cylinder(30.0, 40.0, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0]).expect("outer Ø60");
    let bore_id =
        BrepSolid::make_cylinder(15.0, 46.0, [0.0, -3.0, 0.0], [0.0, 1.0, 0.0]).expect("inner Ø30");
    let ring = cyl_od.cut(&bore_id).expect("cut bore");

    // 15° angled bevel cut at x in [18, 35], y near 39 (plane normal tilted 15° from +Y)
    let angle_15 = 15.0_f64.to_radians();
    let bevel_drop = 17.0 * angle_15.tan();
    let bevel_cutter = BrepSolid::extrude_polygon(
        PlaneFrame::front(),
        &[
            [18.0, 39.0],
            [35.0, 39.0 - bevel_drop],
            [35.0, 45.0],
            [18.0, 45.0],
        ],
        80.0,
        true,
    )
    .expect("15° bevel cutter");
    let with_bevel = ring.cut(&bevel_cutter).expect("cut 15° bevel");

    // 0.5° subtly tilted axial step at x in [-35, -18], y near 39 (plane normal tilted 0.5° from +Y)
    let angle_05 = 0.5_f64.to_radians();
    let wobble_drop = 17.0 * angle_05.tan();
    let wobble_cutter = BrepSolid::extrude_polygon(
        PlaneFrame::front(),
        &[
            [-35.0, 39.0 - wobble_drop],
            [-18.0, 39.0],
            [-18.0, 45.0],
            [-35.0, 45.0],
        ],
        80.0,
        true,
    )
    .expect("0.5° wobble cutter");
    let solid = with_bevel.cut(&wobble_cutter).expect("cut 0.5° axial step");

    let step_path = unique_tmp_path("angled_plane_runout_ctrl", "step");
    solid.export_step(&step_path).expect("export step");

    let mut doc = PartDocument::empty("AngledPlaneRunoutControl");
    doc.push_feature(
        "ImportedControl",
        FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let out = doc.rebuild(0.15);
    assert!(!out.has_errors(), "{:?}", out.diagnostics);

    let datum_cyl = out
        .mesh
        .faces
        .iter()
        .find(|f| f.surface_type == SurfaceKind::Cylinder && (2.0 * f.radius_mm - 60.0).abs() < 0.5)
        .expect("Ø60 outer datum cylinder");
    let perp_bottom_plane = out
        .mesh
        .faces
        .iter()
        .find(|f| {
            f.surface_type == SurfaceKind::Plane
                && f.centroid[1].abs() < 0.5
                && f64::from(f.normal[1]).abs() > 0.9999
        })
        .expect("perpendicular bottom plane Y=0");
    let bevel_15_plane = out
        .mesh
        .faces
        .iter()
        .find(|f| {
            f.surface_type == SurfaceKind::Plane
                && (f64::from(f.normal[1]).abs() - angle_15.cos()).abs() < 0.01
        })
        .expect("intentional 15° bevel plane");
    let wobble_05_plane = out
        .mesh
        .faces
        .iter()
        .find(|f| {
            f.surface_type == SurfaceKind::Plane
                && f.centroid[0] < -18.0
                && f.centroid[1] > 35.0
                && f64::from(f.normal[1]).abs() > 0.999
                && f64::from(f.normal[0]).abs() > 0.005
        })
        .expect("0.5° tilted axial step plane");

    // 1A. Legacy unbound Runout + Perpendicularity MUST NOT be hijacked by the 15° bevel plane!
    doc.pmi_datums = vec![DatumTag {
        letter: "A".into(),
        x_mm: 0.0,
        y_mm: 20.0,
        target_face_id: None,
        tnp_face_key: None,
        target_face_signature: None,
    }];
    doc.pmi_gdt = vec![
        GdtCallout {
            symbol: GdtSymbol::Runout,
            tolerance_mm: 0.010,
            datum: "A".into(),
            note: "Aufnahme (Rundlauf <= 0,010 mm)".into(),
            ..Default::default()
        },
        GdtCallout {
            symbol: GdtSymbol::Perpendicularity,
            tolerance_mm: 0.010,
            datum: "A".into(),
            note: "Spindel-Anlageflaeche rechtwinklig zu A".into(),
            ..Default::default()
        },
    ];
    let rep_legacy = verify_part_engineering(&doc, &EngineeringSpec::default(), 0.15);
    let gdt_legacy = rep_legacy.gdt_metrology.as_ref().expect("gdt_legacy");
    assert_eq!(
        gdt_legacy.gdt_checks[0].status,
        MetrologyStatus::Pass,
        "legacy unbound Runout must evaluate coaxial cylinder/cone and PASS, got {:?}",
        gdt_legacy.gdt_checks[0]
    );
    let selected_runout_fid = gdt_legacy.gdt_checks[0].face_id.expect("selected fid");
    let selected_runout_face = out
        .mesh
        .faces
        .iter()
        .find(|f| f.id == selected_runout_fid)
        .expect("selected face");
    assert_ne!(selected_runout_fid, bevel_15_plane.id);
    assert!(
        matches!(
            selected_runout_face.surface_type,
            SurfaceKind::Cylinder | SurfaceKind::Cone
        ),
        "legacy unbound Runout must pick Cylinder/Cone, got {:?}",
        selected_runout_face.surface_type
    );
    assert_eq!(
        gdt_legacy.gdt_checks[1].status,
        MetrologyStatus::Pass,
        "legacy unbound Perpendicularity must ignore 15° bevel and PASS, got {:?}",
        gdt_legacy.gdt_checks[1]
    );
    assert_ne!(gdt_legacy.gdt_checks[1].face_id, Some(bevel_15_plane.id));

    // 1B. Explicitly bound axial Runout:
    //     - Perpendicular bottom plane (|dot| = 1.0 > 0.985) -> PASS (~0.000 mm)
    //     - Subtly tilted 0.5° axial plane (|dot| = 0.99996 > 0.985) -> FAIL (> 0.050 mm wobble!)
    //     - Intentional 15° bevel plane (|dot| = 0.9659 <= 0.985) -> NotVerified (fail-closed!)
    doc.pmi_datums = vec![DatumTag {
        letter: "A".into(),
        x_mm: 0.0,
        y_mm: 20.0,
        target_face_id: Some(datum_cyl.id),
        tnp_face_key: out.tnp_registry.face_id_to_key.get(&datum_cyl.id).cloned(),
        target_face_signature: Some(FaceSignature::from(datum_cyl)),
    }];
    doc.pmi_gdt = vec![
        GdtCallout {
            symbol: GdtSymbol::Runout,
            tolerance_mm: 0.010,
            datum: "A".into(),
            note: "Planlauf Stirnflaeche Y=0".into(),
            target_face_id: Some(perp_bottom_plane.id),
            tnp_face_key: out
                .tnp_registry
                .face_id_to_key
                .get(&perp_bottom_plane.id)
                .cloned(),
            target_face_signature: Some(FaceSignature::from(perp_bottom_plane)),
        },
        GdtCallout {
            symbol: GdtSymbol::Runout,
            tolerance_mm: 0.010,
            datum: "A".into(),
            note: "Planlauf 0.5 deg Schiefe".into(),
            target_face_id: Some(wobble_05_plane.id),
            tnp_face_key: out
                .tnp_registry
                .face_id_to_key
                .get(&wobble_05_plane.id)
                .cloned(),
            target_face_signature: Some(FaceSignature::from(wobble_05_plane)),
        },
        GdtCallout {
            symbol: GdtSymbol::Runout,
            tolerance_mm: 0.010,
            datum: "A".into(),
            note: "15 deg Fase (ungueltig fuer Planlauf)".into(),
            target_face_id: Some(bevel_15_plane.id),
            tnp_face_key: out
                .tnp_registry
                .face_id_to_key
                .get(&bevel_15_plane.id)
                .cloned(),
            target_face_signature: Some(FaceSignature::from(bevel_15_plane)),
        },
    ];

    let rep_explicit = verify_part_engineering(&doc, &EngineeringSpec::default(), 0.15);
    let gdt_explicit = rep_explicit.gdt_metrology.as_ref().expect("gdt_explicit");

    let chk_perp = &gdt_explicit.gdt_checks[0];
    assert_eq!(chk_perp.status, MetrologyStatus::Pass, "{chk_perp:?}");
    assert_eq!(chk_perp.release_grade_status(), MetrologyStatus::Pass);
    assert!(!chk_perp.uses_legacy_heuristic_binding);
    assert_eq!(chk_perp.resolved_target_face_id, Some(perp_bottom_plane.id));
    assert_eq!(chk_perp.resolved_datum_face_id, Some(datum_cyl.id));
    assert!(
        chk_perp.measured_mm < 0.002,
        "true perpendicular axial runout should be ~0 mm, got {}",
        chk_perp.measured_mm
    );
    assert_eq!(gdt_explicit.legacy_heuristic_gdt_count, 0);
    assert_eq!(gdt_explicit.authoritative_gdt_count, 3);

    let chk_wobble = &gdt_explicit.gdt_checks[1];
    assert_eq!(chk_wobble.status, MetrologyStatus::Fail, "{chk_wobble:?}");
    assert_eq!(chk_wobble.resolved_target_face_id, Some(wobble_05_plane.id));
    assert!(
        chk_wobble.measured_mm > 0.050,
        "0.5° axial wobble must measure > 0.050 mm, got {}",
        chk_wobble.measured_mm
    );

    let chk_bevel = &gdt_explicit.gdt_checks[2];
    assert_eq!(
        chk_bevel.status,
        MetrologyStatus::NotVerified,
        "explicitly bound 15° bevel plane must fail closed as NotVerified: {chk_bevel:?}"
    );

    let _ = std::fs::remove_file(&step_path);

    // 2. Real industrial fixture audit: unmodified TOPlus mini 65 AP140 body
    //    - Legacy compatibility mode (bench36 spec, no release policy) preserves backward compat
    //      without modifying examples/* or benchmark gates, AND transparently flags that chk[0]
    //      ("TOPlus 6-Kant-Pyramidenaufnahme") used an unproven legacy heuristic on an outer
    //      coaxial surface (NOT proven physical runout of the 6 hexagonal pyramid flanks!).
    //    - Strict / industrial release mode (`require_authoritative_gdt_bindings: true` OR
    //      `apply_evidence_gates` with `industrial_release` even if `release_allowed == true`)
    //      MUST treat unproven legacy-heuristic GD&T as `NotVerified` and block release!
    let example_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/futterkoerper_toplus_mini_65_ap140_10000747.hcad");
    let chuck_doc = PartDocument::load_from_file(&example_path).expect("load chuck example");
    let chuck_spec = EngineeringSpec {
        balancing_rpm: Some(6_000.0),
        target_balancing_grade: Some(Iso1940Grade::G0_4),
        min_wall_thickness_mm: 1.5,
        verify_pmi_gdt: true,
        require_zero_slivers: true,
        require_watertight_mesh: true,
        ..EngineeringSpec::default()
    };
    let mut chuck_rep = verify_part_engineering(&chuck_doc, &chuck_spec, 0.25);
    assert_eq!(
        chuck_rep.verdict,
        CheckStatus::Pass,
        "TOPlus mini 65 chuck failed legacy verification ({}P/{}F/{}NV): {:?}",
        chuck_rep.passed_count,
        chuck_rep.failed_count,
        chuck_rep.not_verified_count,
        chuck_rep.remediation_hints
    );
    assert_eq!(chuck_rep.overall_verdict, OverallEngineeringVerdict::Pass);
    assert_eq!(chuck_rep.failed_count, 0);
    assert_eq!(chuck_rep.not_verified_count, 0);
    let chuck_gdt = chuck_rep.gdt_metrology.as_ref().expect("chuck gdt");
    let runout_chk = &chuck_gdt.gdt_checks[0];
    assert_eq!(runout_chk.status, MetrologyStatus::Pass);
    assert!(
        runout_chk.measured_mm < 0.005,
        "chuck legacy coaxial runout should be < 0.005 mm, got {}",
        runout_chk.measured_mm
    );
    // Transparent heuristic provenance: LegacyNoteHeuristic + LegacyPrimaryDatumFallback is NOT
    // release-grade proof of the hexagonal pyramid flanks!
    assert!(
        runout_chk.uses_legacy_heuristic_binding,
        "unbound TOPlus 6-Kant-Pyramidenaufnahme must be flagged as legacy heuristic"
    );
    assert_eq!(
        runout_chk.release_grade_status(),
        MetrologyStatus::NotVerified,
        "legacy-heuristic runout pass MUST downgrade to NotVerified for industrial release"
    );
    assert!(
        runout_chk.detail_de.contains("LEGACY-HEURISTIK"),
        "detail_de must transparently flag legacy heuristic: {}",
        runout_chk.detail_de
    );
    let runout_trace = runout_chk.binding_trace.as_ref().expect("binding trace");
    assert_eq!(
        runout_trace.target_method,
        GdtBindingMethod::LegacyNoteHeuristic
    );
    assert_eq!(
        runout_trace.datum_method,
        GdtBindingMethod::LegacyPrimaryDatumFallback
    );
    assert_eq!(chuck_gdt.authoritative_gdt_count, 0);
    assert_eq!(
        chuck_gdt.legacy_heuristic_gdt_count,
        chuck_gdt.evaluated_gdt_count
    );
    assert_eq!(
        chuck_gdt.release_grade_status(),
        MetrologyStatus::NotVerified
    );
    assert!(chuck_gdt.soll_ist_summary().contains("LEGACY-HEURISTIK"));
    let chuck_evaluated_gdt_count = chuck_gdt.evaluated_gdt_count;

    // 2A. Even if an `industrial_release` ReleaseDecision had `release_allowed == true`,
    //     `apply_evidence_gates` MUST demote unproven legacy-heuristic GD&T to `NotVerified`!
    let synthetic_allowed_ind = hainbuch_core::evidence::ReleaseDecision {
        verdict: hainbuch_core::engineering::VerificationVerdict::Pass,
        release_allowed: true,
        policy_report: hainbuch_core::evidence::PolicyEvaluationReport {
            policy_name: "industrial_release".into(),
            compliant: true,
            certificate_intact: true,
            lowest_validation_level: hainbuch_core::evidence::ValidationLevel::PhysicallyValidated,
            violations: Vec::new(),
            summary_de: "synthetic allowed".into(),
        },
    };
    let gated_ind = chuck_rep.apply_evidence_gates(None, None, Some(&synthetic_allowed_ind));
    assert_eq!(
        gated_ind,
        OverallEngineeringVerdict::NotVerified,
        "unproven legacy-heuristic GD&T must NEVER pass industrial_release"
    );
    assert!(!chuck_rep.overall_passed);
    assert!(
        chuck_rep
            .remediation_hints
            .iter()
            .any(|h| h.contains("GD&T NOT_VERIFIED für Industriefreigabe")),
        "missing industrial-release heuristic GD&T remediation hint: {:?}",
        chuck_rep.remediation_hints
    );

    // 2B. Direct strict spec (`require_authoritative_gdt_bindings: true`) reports all 6 unbound
    //     legacy GD&T checks as `CheckStatus::NotVerified` without modifying the `.hcad` fixture!
    let strict_spec = EngineeringSpec {
        require_authoritative_gdt_bindings: true,
        ..chuck_spec
    };
    let strict_rep = verify_part_engineering(&chuck_doc, &strict_spec, 0.25);
    assert_eq!(strict_rep.verdict, CheckStatus::NotVerified);
    assert_eq!(
        strict_rep.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(!strict_rep.overall_passed);
    assert_eq!(strict_rep.failed_count, 0);
    assert_eq!(strict_rep.not_verified_count, chuck_evaluated_gdt_count);
}
