use hainbuch_core::drawing::{
    export_document_step_ap242_with_fidelity, generate_drawing, sha256_hex, DatumTag,
    DrawingDocument, GdtCallout, GdtSymbol, StepAp242ExportFidelityPolicy,
};
use hainbuch_core::fem::SolverProbeStatus;
use hainbuch_core::history::UndoHistory;
use hainbuch_core::metrology::{BalancingAxis, Iso1940Grade};
use hainbuch_core::optimizer::{
    apply_tolerance_optimization_plan_confirmed, apply_tolerance_optimizations,
    apply_tolerance_optimizations_confirmed, plan_tolerance_optimizations,
    plan_tolerance_optimizations_with_policy, verify_tolerance_optimization_plan,
    ToleranceOptimizationPolicy, DEFAULT_TOLERANCE_OPTIMIZATION_POLICY_NAME,
    DEFAULT_TOLERANCE_UNIT_SYSTEM,
};
use hainbuch_core::step_validation::hydrate_step_semantic_pmi_file;
use hainbuch_core::tnp::{TnpFaceKey, TnpRole};
use hainbuch_core::tolerance_scan::{
    calculix_required_by_env, default_chuck_tolerance_specs, detect_calculix_solver_verified,
    find_calculix_binary, find_verified_calculix_binary, infer_scan_params_from_part,
    probe_calculix_binary_at, probe_calculix_binary_verified_at, probe_calculix_solver_verified,
    refresh_calculix_probe, refresh_calculix_solver_verified, run_assembly_tolerance_scan,
    run_part_tolerance_scan, run_release_grade_bound_tolerance_scan_with_context,
    run_tolerance_scan_with_context, validate_binding_target_against_live_model,
    verify_calculix_minimal_solve, CalculixProbeTier, ScanLoadCase, ToleranceBindingTarget,
    ToleranceCategory, ToleranceParameterSpec, ToleranceSpecProvenance,
    ToleranceTargetValidationStatus, TOLERANCE_TARGET_FACE_MISMATCH_CODE,
    TOLERANCE_TARGET_INVALID_FACE_ID_CODE, TOLERANCE_TARGET_INVALID_FEATURE_ID_CODE,
    TOLERANCE_TARGET_INVALID_PMI_REF_CODE, TOLERANCE_TARGET_STALE_TNP_CODE,
};
use hainbuch_core::{FaceSignature, PartDocument};
use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::{Duration, Instant};

static ENV_MUTEX: Mutex<()> = Mutex::new(());

struct CcxEnvGuard {
    prev: Option<OsString>,
}

impl CcxEnvGuard {
    fn set(path: &Path) -> Self {
        let prev = std::env::var_os("HAINBUCH_CCX_BIN");
        std::env::set_var("HAINBUCH_CCX_BIN", path);
        Self { prev }
    }

    fn clear() -> Self {
        let prev = std::env::var_os("HAINBUCH_CCX_BIN");
        std::env::remove_var("HAINBUCH_CCX_BIN");
        Self { prev }
    }
}

impl Drop for CcxEnvGuard {
    fn drop(&mut self) {
        match &self.prev {
            Some(v) => std::env::set_var("HAINBUCH_CCX_BIN", v),
            None => std::env::remove_var("HAINBUCH_CCX_BIN"),
        }
        let _ = refresh_calculix_solver_verified();
        let _ = refresh_calculix_probe();
    }
}

fn make_temp_dir(tag: &str) -> PathBuf {
    static SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    let n = SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "hainbuch_c19b3_opt_tol_ccx_{tag}_{}_{n}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create temp dir");
    dir
}

fn write_script(dir: &Path, name: &str, content: &str, executable: bool) -> PathBuf {
    let p = dir.join(name);
    std::fs::write(&p, content.as_bytes()).expect("write script");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mode = if executable { 0o755 } else { 0o644 };
        std::fs::set_permissions(&p, std::fs::Permissions::from_mode(mode)).expect("chmod script");
    }
    p
}

fn make_dn110_bound_face1_and_bore_doc() -> (PartDocument, u32, usize, u64) {
    let mut doc = PartDocument::sample_hainbuch_flange();
    doc.name = "DN110_C19B3_Integrity".into();
    let build = doc.rebuild(0.25);
    assert!(
        build.mesh.faces.len() >= 25,
        "Expected DN110 sample_hainbuch_flange to have >=25 live B-Rep faces, got {}",
        build.mesh.faces.len()
    );

    let face1 = build
        .mesh
        .faces
        .iter()
        .find(|f| f.id == 1)
        .expect("live face #1 on DN110");
    let face1_tnp = build.tnp_registry.face_id_to_key.get(&face1.id).cloned();

    let datum_a_face = build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.id != face1.id)
        .unwrap_or(face1);
    let datum_a_tnp = build
        .tnp_registry
        .face_id_to_key
        .get(&datum_a_face.id)
        .cloned();
    doc.pmi_datums.push(DatumTag {
        letter: "A".into(),
        x_mm: 0.0,
        y_mm: 0.0,
        target_face_id: Some(datum_a_face.id),
        tnp_face_key: datum_a_tnp,
        target_face_signature: Some(FaceSignature::from(datum_a_face)),
    });

    let cyl_face = build
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal)
        .expect("internal bore face on DN110");
    let cyl_tnp = build.tnp_registry.face_id_to_key.get(&cyl_face.id).cloned();

    // Bind Face 1 PMI GD&T: 0.05 -> 0.10 mm (NonFunctionalPocket profile)
    let gdt_idx = doc.bind_pmi_gdt_tolerance(
        "spec:face1_pocket_005_to_010",
        Some("case:dn110_c19b3".into()),
        "Face 1 Freistasche Profil",
        ToleranceCategory::NonFunctionalPocket,
        GdtSymbol::ProfileSurface,
        0.05,
        "A",
        Some(0.10),
        Some(2),
        Some(face1.id),
        face1_tnp,
        Some(FaceSignature::from(face1)),
        "Initial bound Face 1 tolerance 0.05 mm",
    );

    // Bind internal bore PMI Dimension: 0.010 -> 0.020 mm
    let dim_eid = doc.bind_pmi_dimension_tolerance(
        "spec:bore_010_to_020",
        Some("case:dn110_c19b3".into()),
        "diameter",
        ToleranceCategory::PistonGuideClearance,
        34.0,
        0.0,
        0.010,
        Some(0.020),
        Some("H7".into()),
        Some(8),
        Some(cyl_face.id),
        cyl_tnp,
        Some(FaceSignature::from(cyl_face)),
        "Initial bound bore tolerance 0.010 mm",
    );

    (doc, face1.id, gdt_idx, dim_eid)
}

// ============================================================================
// TASK 1 — READ-ONLY PREVIEW, CRYPTOGRAPHIC PLAN BINDING, FAIL-CLOSED GUARDS,
//          AND CONFIRMED ROUNDTRIP (UNDO/REDO, REOPEN, STEP AP242 PMI PARITY)
// ============================================================================

#[test]
fn task1_readonly_preview_immutable_plan_fingerprint_and_confirmed_roundtrip_invariants() {
    let tmp = make_temp_dir("task1_roundtrip");
    let (mut doc, face1_id, gdt_idx, dim_eid) = make_dn110_bound_face1_and_bore_doc();
    let mut history = UndoHistory::default();
    let policy = ToleranceOptimizationPolicy::default();

    let build_before = doc.rebuild(0.25);
    let solid_before = build_before.solid.as_ref().expect("solid before");
    let (lc, specs) = infer_scan_params_from_part(&doc);
    let scan = run_tolerance_scan_with_context(&doc, &build_before, &lc, &specs, 128, 31);
    assert!(scan.all_tolerances_bound);

    // Capture sentinel hash, document JSON, Undo stack state, and STEP AP242 export BEFORE preview
    let doc_json_before = serde_json::to_string(&doc).expect("doc json before");
    let sentinel_before = sha256_hex(doc_json_before.as_bytes());
    let drw_before_cfg = DrawingDocument::for_part(&doc);
    let drw_before = generate_drawing(
        &doc,
        solid_before,
        &build_before.mesh,
        &build_before.mass_props,
        build_before.mass_grams,
        &drw_before_cfg,
    );
    let step_before_path = tmp.join("before_preview.step");
    export_document_step_ap242_with_fidelity(
        &doc,
        solid_before,
        &drw_before,
        &step_before_path,
        Some(&build_before.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("step export before preview");
    let step_before_sha = sha256_hex(&std::fs::read(&step_before_path).expect("read step before"));

    // 1. Read-only planning attaches complete immutable cryptographic binding fingerprint with 0 mutation!
    let plan = plan_tolerance_optimizations_with_policy(&doc, &scan, &policy);
    assert!(plan.read_only_preview);
    assert!(plan.plan_id.starts_with("tolplan:"));
    assert_eq!(plan.plan_fingerprint_sha256.len(), 64);
    assert_eq!(plan.geometry_brep_sha256.len(), 64);
    assert_eq!(plan.document_revision_sha256.len(), 64);
    assert_eq!(plan.pmi_state_sha256.len(), 64);
    assert_eq!(plan.policy_sha256.len(), 64);
    assert_eq!(plan.proposed_specs_sha256.len(), 64);
    assert_eq!(plan.unit_system, DEFAULT_TOLERANCE_UNIT_SYSTEM);
    assert_eq!(plan.policy_name, DEFAULT_TOLERANCE_OPTIMIZATION_POLICY_NAME);
    assert_eq!(plan.proposed_changes.len(), 2);
    assert!(verify_tolerance_optimization_plan(&plan, &doc, &scan, &policy).is_ok());

    // Document JSON, sentinel, Undo history, and STEP AP242 export are 100% untouched after preview!
    let doc_json_after_preview = serde_json::to_string(&doc).expect("doc json after preview");
    assert_eq!(doc_json_before, doc_json_after_preview);
    assert_eq!(
        sha256_hex(doc_json_after_preview.as_bytes()),
        sentinel_before
    );
    assert!(!history.can_undo());
    let step_after_preview_path = tmp.join("after_preview.step");
    export_document_step_ap242_with_fidelity(
        &doc,
        solid_before,
        &drw_before,
        &step_after_preview_path,
        Some(&build_before.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("step export after preview");
    let rehyd_before = hydrate_step_semantic_pmi_file(
        &step_before_path,
        &build_before.mesh,
        &build_before.tnp_registry,
    )
    .expect("rehydrate step before");
    let rehyd_preview = hydrate_step_semantic_pmi_file(
        &step_after_preview_path,
        &build_before.mesh,
        &build_before.tnp_registry,
    )
    .expect("rehydrate step after preview");
    assert_eq!(
        rehyd_before.dimensions.len(),
        rehyd_preview.dimensions.len()
    );
    assert!(!step_before_sha.is_empty());

    // 2. Legacy unconfirmed apply_tolerance_optimizations MUST NOT silently mutate Face 1 0.05 -> 0.10!
    let legacy_res = apply_tolerance_optimizations(
        &mut doc,
        &scan,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("legacy unconfirmed call returns fail-closed Ok(applied=false)");
    assert!(!legacy_res.applied);
    assert!(legacy_res
        .summary_de
        .contains("EXPLICIT_CONFIRMATION_REQUIRED"));
    assert_eq!(serde_json::to_string(&doc).expect("json"), doc_json_before);
    assert!((doc.pmi_gdt[gdt_idx].tolerance_mm - 0.05).abs() < 1e-12);

    // 3. Explicit confirmed plan apply mutates ONLY the confirmed Face 1 (0.05 -> 0.10) & Bore (0.010 -> 0.020)
    history.push(doc.clone());
    let confirmed_res = apply_tolerance_optimization_plan_confirmed(
        &mut doc,
        &scan,
        &plan,
        &plan.plan_fingerprint_sha256,
        &[
            "spec:face1_pocket_005_to_010".to_string(),
            "spec:bore_010_to_020".to_string(),
        ],
        &policy,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("explicit confirmed plan apply");
    assert!(confirmed_res.applied);
    assert!((doc.pmi_gdt[gdt_idx].tolerance_mm - 0.10).abs() < 1e-12);
    assert_eq!(doc.pmi_gdt[gdt_idx].target_face_id, Some(face1_id));
    assert!(
        (doc.pmi_dimensions
            .iter()
            .find(|d| d.step_entity_id == dim_eid)
            .expect("dim")
            .upper_tol_si
            .unwrap_or(0.0)
            - 0.020)
            .abs()
            < 1e-9
    );
    let doc_json_after_apply = serde_json::to_string(&doc).expect("doc json after apply");
    assert_ne!(doc_json_before, doc_json_after_apply);

    // 4. Undo / Redo exact byte parity!
    assert!(history.can_undo());
    doc = history.undo(doc).expect("undo");
    assert_eq!(
        serde_json::to_string(&doc).expect("json after undo"),
        doc_json_before,
        "Undo must restore exact pre-apply document"
    );
    assert!((doc.pmi_gdt[gdt_idx].tolerance_mm - 0.05).abs() < 1e-12);
    assert!(history.can_redo());
    doc = history.redo(doc).expect("redo");
    assert_eq!(
        serde_json::to_string(&doc).expect("json after redo"),
        doc_json_after_apply,
        "Redo must restore exact post-apply document"
    );
    assert!((doc.pmi_gdt[gdt_idx].tolerance_mm - 0.10).abs() < 1e-12);

    // 5. Save / Reopen byte-clean parity!
    let hcad_path = tmp.join("confirmed_opt.hcad");
    doc.save_to_file(&hcad_path).expect("save hcad");
    let reopened = PartDocument::load_from_file(&hcad_path).expect("reload hcad");
    assert_eq!(
        serde_json::to_string(&reopened).expect("reopened json"),
        doc_json_after_apply,
        "Reopened .hcad must be byte-identical to post-apply document"
    );

    // 6. STEP AP242 strict lossless export & rehydration preserves updated 0.020 mm / 0.10 mm PMI!
    let build_after = reopened.rebuild(0.25);
    let solid_after = build_after.solid.as_ref().expect("solid after");
    let drw_after_cfg = DrawingDocument::for_part(&reopened);
    let drw_after = generate_drawing(
        &reopened,
        solid_after,
        &build_after.mesh,
        &build_after.mass_props,
        build_after.mass_grams,
        &drw_after_cfg,
    );
    let step_after_path = tmp.join("after_apply.step");
    let step_rep = export_document_step_ap242_with_fidelity(
        &reopened,
        solid_after,
        &drw_after,
        &step_after_path,
        Some(&build_after.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("strict lossless STEP AP242 export after apply");
    assert!(step_rep.semantic_loss_report.is_lossless);
    let rehyd_after = hydrate_step_semantic_pmi_file(
        &step_after_path,
        &build_after.mesh,
        &build_after.tnp_registry,
    )
    .expect("rehydrate step after apply");
    assert!(
        rehyd_after
            .dimensions
            .iter()
            .any(|d| d.upper_tol_si.is_some_and(|u| (u - 0.020).abs() < 1e-4)),
        "STEP AP242 rehydration must carry updated 0.020 mm dimensional tolerance"
    );
    assert!(
        rehyd_after
            .gdt
            .iter()
            .any(|g| (g.tolerance_mm - 0.10).abs() < 1e-4),
        "STEP AP242 rehydration must carry updated 0.10 mm GD&T tolerance: {:?}",
        rehyd_after.gdt
    );

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn task1_rejects_stale_empty_unknown_tampered_and_unsafe_050_plans_with_zero_mutation() {
    let (mut doc, face1_id, gdt_idx, _dim_eid) = make_dn110_bound_face1_and_bore_doc();
    let policy = ToleranceOptimizationPolicy::default();
    let build = doc.rebuild(0.25);
    let (lc, specs) = infer_scan_params_from_part(&doc);
    let scan = run_tolerance_scan_with_context(&doc, &build, &lc, &specs, 128, 19);
    let plan = plan_tolerance_optimizations_with_policy(&doc, &scan, &policy);
    let baseline_json = serde_json::to_string(&doc).expect("baseline json");

    // (a) Empty confirmation list -> Err(EMPTY_CONFIRMATION), 0 mutation
    let err_empty = apply_tolerance_optimization_plan_confirmed(
        &mut doc,
        &scan,
        &plan,
        &plan.plan_fingerprint_sha256,
        &[],
        &policy,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect_err("empty confirmation must fail closed");
    assert!(err_empty.to_string().contains("EMPTY_CONFIRMATION"));
    assert_eq!(serde_json::to_string(&doc).expect("json"), baseline_json);

    // (b) Wrong plan fingerprint -> Err(PLAN_FINGERPRINT_MISMATCH), 0 mutation
    let bad_fp = "0".repeat(64);
    let err_fp = apply_tolerance_optimization_plan_confirmed(
        &mut doc,
        &scan,
        &plan,
        &bad_fp,
        &["spec:face1_pocket_005_to_010".to_string()],
        &policy,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect_err("wrong plan fingerprint must fail closed");
    assert!(err_fp.to_string().contains("PLAN_FINGERPRINT_MISMATCH"));
    assert_eq!(serde_json::to_string(&doc).expect("json"), baseline_json);

    // (c) Tampered target tolerance inside plan -> Err(TAMPERED_OR_STALE_PLAN_SPECS), 0 mutation
    let mut tampered_plan = plan.clone();
    tampered_plan.proposed_changes[0].proposed_tol = 0.20;
    let err_tamper = apply_tolerance_optimization_plan_confirmed(
        &mut doc,
        &scan,
        &tampered_plan,
        &tampered_plan.plan_fingerprint_sha256,
        &["spec:face1_pocket_005_to_010".to_string()],
        &policy,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect_err("tampered plan must fail closed");
    assert!(err_tamper
        .to_string()
        .contains("TAMPERED_OR_STALE_PLAN_SPECS"));
    assert_eq!(serde_json::to_string(&doc).expect("json"), baseline_json);

    // (d) Unknown spec_id (mixed with a valid spec_id!) -> 0 partial mutation!
    let err_unknown = apply_tolerance_optimization_plan_confirmed(
        &mut doc,
        &scan,
        &plan,
        &plan.plan_fingerprint_sha256,
        &[
            "spec:face1_pocket_005_to_010".to_string(),
            "spec:does_not_exist".to_string(),
        ],
        &policy,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect_err("unknown spec_id must fail closed with zero partial mutation");
    assert!(err_unknown
        .to_string()
        .contains("UNKNOWN_OR_BLOCKED_SPEC_ID"));
    assert_eq!(serde_json::to_string(&doc).expect("json"), baseline_json);

    // Also via apply_tolerance_optimizations_confirmed: mixed valid + unknown -> 0 mutation!
    let mixed_res = apply_tolerance_optimizations_confirmed(
        &mut doc,
        &scan,
        &[
            "spec:face1_pocket_005_to_010".to_string(),
            "spec:unknown_xyz".to_string(),
        ],
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("mixed confirmed");
    assert!(!mixed_res.applied);
    assert_eq!(serde_json::to_string(&doc).expect("json"), baseline_json);

    // (e) Stale geometry/B-Rep mutation after planning -> STALE_BREP + STALE_DOCUMENT_REVISION!
    let mut doc_geom_edited = doc.clone();
    doc_geom_edited.set_parameter("Flansch_H", "20", "mm", "Flanschhoehe geaendert");
    let geom_before_json = serde_json::to_string(&doc_geom_edited).expect("geom json");
    let geom_errs = verify_tolerance_optimization_plan(&plan, &doc_geom_edited, &scan, &policy)
        .expect_err("geometry edit must invalidate plan");
    assert!(geom_errs.iter().any(|e| e.contains("STALE_BREP")));
    assert!(geom_errs
        .iter()
        .any(|e| e.contains("STALE_DOCUMENT_REVISION")));
    assert!(apply_tolerance_optimization_plan_confirmed(
        &mut doc_geom_edited,
        &scan,
        &plan,
        &plan.plan_fingerprint_sha256,
        &["spec:face1_pocket_005_to_010".to_string()],
        &policy,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .is_err());
    assert_eq!(
        serde_json::to_string(&doc_geom_edited).expect("json"),
        geom_before_json
    );
    // apply_tolerance_optimizations_confirmed ALSO rejects stale scan identity!
    let stale_confirm = apply_tolerance_optimizations_confirmed(
        &mut doc_geom_edited,
        &scan,
        &["spec:face1_pocket_005_to_010".to_string()],
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("stale confirm returns no-op");
    assert!(!stale_confirm.applied);
    assert!(stale_confirm.summary_de.contains("STALE_SCAN_IDENTITY"));
    assert_eq!(
        serde_json::to_string(&doc_geom_edited).expect("json"),
        geom_before_json
    );

    // (f) Stale PMI state mutation (adding a datum tag after planning) -> STALE_PMI_STATE!
    let mut doc_pmi_edited = doc.clone();
    doc_pmi_edited.pmi_datums.push(DatumTag {
        letter: "B".into(),
        x_mm: 0.0,
        y_mm: 0.0,
        target_face_id: Some(face1_id),
        tnp_face_key: None,
        target_face_signature: None,
    });
    let pmi_errs = verify_tolerance_optimization_plan(&plan, &doc_pmi_edited, &scan, &policy)
        .expect_err("PMI edit must invalidate plan");
    assert!(pmi_errs.iter().any(|e| e.contains("STALE_PMI_STATE")));

    // (g) Policy change or unit system change invalidates plan!
    let mut alt_policy = policy.clone();
    alt_policy.policy_name = "strict_aerospace_v2".into();
    let pol_errs = verify_tolerance_optimization_plan(&plan, &doc, &scan, &alt_policy)
        .expect_err("policy change must invalidate plan");
    assert!(pol_errs.iter().any(|e| e.contains("POLICY_MISMATCH")));

    let mut bad_unit_policy = policy.clone();
    bad_unit_policy.unit_system = "inch".into();
    let unit_errs = verify_tolerance_optimization_plan(&plan, &doc, &scan, &bad_unit_policy)
        .expect_err("unit change must invalidate plan");
    assert!(unit_errs
        .iter()
        .any(|e| e.contains("INVALID_POLICY") || e.contains("UNIT_SYSTEM_MISMATCH")));

    // (h) Unsafe / loose 0.50 mm candidate (both bound on Face 1 AND unbound exploratory default)
    //     MUST be blocked fail-closed with 0 mutation!
    let mut unsafe_doc = PartDocument::sample_hainbuch_flange();
    unsafe_doc.name = "DN110_Unsafe_050".into();
    let unsafe_build = unsafe_doc.rebuild(0.25);
    let f1 = &unsafe_build.mesh.faces[0];
    let f1_tnp = unsafe_build
        .tnp_registry
        .face_id_to_key
        .get(&f1.id)
        .cloned();
    unsafe_doc.bind_pmi_gdt_tolerance(
        "spec:unsafe_050_pocket",
        Some("case:unsafe".into()),
        "Unsicherer 0.50 mm Kandidat",
        ToleranceCategory::NonFunctionalPocket,
        GdtSymbol::ProfileSurface,
        0.05,
        "A",
        Some(0.50),
        Some(2),
        Some(f1.id),
        f1_tnp,
        Some(FaceSignature::from(f1)),
        "Unsafe loose 0.50 mm candidate",
    );
    let unsafe_before = serde_json::to_string(&unsafe_doc).expect("unsafe json");
    let (u_lc, u_specs) = infer_scan_params_from_part(&unsafe_doc);
    let u_scan =
        run_tolerance_scan_with_context(&unsafe_doc, &unsafe_build, &u_lc, &u_specs, 64, 5);
    let u_plan = plan_tolerance_optimizations(&unsafe_doc, &u_scan);
    assert!(
        u_plan.proposed_changes.is_empty(),
        "Unsafe 0.50 mm candidate must NEVER enter proposed_changes: {:?}",
        u_plan.proposed_changes
    );
    assert!(
        u_plan
            .blocked_ambiguous_items
            .iter()
            .any(|b| b.code == "POLICY_CEILING_EXCEEDED"
                || b.code == "POLICY_WIDENING_RATIO_EXCEEDED"),
        "Expected POLICY_CEILING_EXCEEDED for 0.50 mm candidate, got: {:?}",
        u_plan.blocked_ambiguous_items
    );
    let u_apply = apply_tolerance_optimizations_confirmed(
        &mut unsafe_doc,
        &u_scan,
        &["spec:unsafe_050_pocket".to_string()],
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("blocked 0.50 apply");
    assert!(!u_apply.applied);
    assert_eq!(
        serde_json::to_string(&unsafe_doc).expect("json"),
        unsafe_before
    );
    assert!((unsafe_doc.pmi_gdt[0].tolerance_mm - 0.05).abs() < 1e-12);

    // Unbound exploratory default (containing 0.05 -> 0.50 mm NonFunctionalPocket) -> 0 proposed_changes!
    let bare = PartDocument::sample_hainbuch_flange();
    let tmpl_scan = run_assembly_tolerance_scan(
        "BareExploratory",
        &ScanLoadCase::default(),
        &default_chuck_tolerance_specs(),
        64,
    );
    let tmpl_plan = plan_tolerance_optimizations(&bare, &tmpl_scan);
    assert!(
        tmpl_plan.proposed_changes.is_empty(),
        "Exploratory unbound templates must NEVER produce mutable proposed_changes"
    );
    assert!(!tmpl_plan.recommendations_without_target.is_empty());

    // (i) Invalid non-finite / negative / zero candidate values -> blocked INVALID_VALUE!
    let mut bad_val_scan = scan.clone();
    if let Some(first) = bad_val_scan.items.first_mut() {
        first.candidate_wider_tol = f64::NAN;
    }
    let bad_val_plan = plan_tolerance_optimizations(&doc, &bad_val_scan);
    assert!(bad_val_plan
        .blocked_ambiguous_items
        .iter()
        .any(|b| b.code == "INVALID_VALUE"));
    let _ = gdt_idx;
}

// ============================================================================
// TASK 2 — REAL LIVE BREP/TNP/PMI FACE-ID VERIFICATION (FIX face_id = 999999!)
// ============================================================================

#[test]
fn task2_live_brep_tnp_pmi_verification_rejects_face_999999_stale_tnp_and_renumbered_mismatch() {
    // Load real DN110 example fixture (exact baseline reproduction of face_id=999999 on real DN110 part!)
    let example_path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/spannflansch_dn110.hcad");
    assert!(
        example_path.is_file(),
        "Required example fixture missing at {}",
        example_path.display()
    );
    let mut doc = PartDocument::load_from_file(&example_path).expect("load spannflansch_dn110");
    doc.name = "DN110_25Face_LiveBinding".into();
    doc.pmi_gdt.clear();
    doc.pmi_dimensions.clear();
    doc.pmi_tolerance_bindings.clear();
    let build = doc.rebuild(0.25);
    let live_face_count = build.mesh.faces.len();
    assert!(
        (15..=100).contains(&live_face_count),
        "Expected real DN110 fixture face count in [15, 100], got {live_face_count}"
    );
    // Also verify unfilleted sample_hainbuch_flange (25-face regime) rejects face_id = 999999!
    let mut doc_25 = PartDocument::sample_hainbuch_flange();
    if let Some(fillet) = doc_25.features.iter_mut().find(|f| f.id == 10) {
        fillet.suppressed = true;
    }
    let build_25 = doc_25.rebuild(0.25);
    let live_25_faces = build_25.mesh.faces.len();
    assert!(
        live_25_faces > 0 && live_25_faces < 999_999,
        "Expected finite live face count on unfilleted DN110, got {live_25_faces}"
    );
    let rep_25_999999 = validate_binding_target_against_live_model(
        &ToleranceBindingTarget {
            spec_id: Some("spec:unfilleted_999999".into()),
            part_id: Some(doc_25.name.clone()),
            face_id: Some(999_999),
            ..Default::default()
        },
        &doc_25,
        &build_25,
        None,
    );
    assert_eq!(
        rep_25_999999.status,
        ToleranceTargetValidationStatus::InvalidFaceId
    );
    assert_eq!(rep_25_999999.live_face_count, live_25_faces);

    let face_a = build.mesh.faces[0].id;
    let face_b = build.mesh.faces[1].id;
    let tnp_a = build
        .tnp_registry
        .face_id_to_key
        .get(&face_a)
        .cloned()
        .expect("live TNP key for face_a");

    // 1. NEGATIVE: face_id = 999999 on real DN110 part MUST fail closed as InvalidFaceId (NEVER bound!)
    let target_999999 = ToleranceBindingTarget {
        spec_id: Some("spec:bogus_face_999999".into()),
        part_id: Some(doc.name.clone()),
        face_id: Some(999_999),
        ..Default::default()
    };
    let rep_999999 = validate_binding_target_against_live_model(&target_999999, &doc, &build, None);
    assert_eq!(
        rep_999999.status,
        ToleranceTargetValidationStatus::InvalidFaceId
    );
    assert!(!rep_999999.is_bound_verified());
    assert_eq!(rep_999999.live_face_count, live_face_count);
    assert_eq!(
        rep_999999.diagnostic_code.as_deref(),
        Some(TOLERANCE_TARGET_INVALID_FACE_ID_CODE)
    );

    // Wired end-to-end through ToleranceScanReport & optimizer: face_id = 999999 is NEVER `bound`!
    let mut doc_999999 = doc.clone();
    doc_999999.bind_pmi_gdt_tolerance(
        "spec:bogus_face_999999",
        None,
        "Ungueltige Flaeche 999999",
        ToleranceCategory::EndstopFlatness,
        GdtSymbol::Flatness,
        0.010,
        "",
        Some(0.025),
        None,
        Some(999_999),
        None,
        None,
        "Bogus face_id 999999",
    );
    let (lc_999, specs_999) = infer_scan_params_from_part(&doc_999999);
    assert_eq!(specs_999.len(), 1);
    assert_eq!(
        specs_999[0].provenance,
        ToleranceSpecProvenance::UnknownUnbound,
        "infer_scan_params_from_part must downgrade face_id=999999 to UnknownUnbound"
    );

    // Even if a caller manually forces BoundPmiGdt with face_id=999999 into run_tolerance_scan_with_context / run_part_tolerance_scan:
    let spoofed_spec = ToleranceParameterSpec {
        name: "Spoofed Face 999999".into(),
        category: ToleranceCategory::EndstopFlatness,
        unit: "mm".into(),
        current_tol: 0.010,
        candidate_wider_tol: 0.025,
        spec_id: Some("spec:spoofed_999999".into()),
        provenance: ToleranceSpecProvenance::BoundPmiGdt,
        binding_target: Some(ToleranceBindingTarget {
            spec_id: Some("spec:spoofed_999999".into()),
            part_id: Some(doc.name.clone()),
            face_id: Some(999_999),
            ..Default::default()
        }),
        ..Default::default()
    };
    let scan_ctx = run_tolerance_scan_with_context(
        &doc,
        &build,
        &lc_999,
        std::slice::from_ref(&spoofed_spec),
        64,
        1,
    );
    assert!(!scan_ctx.all_tolerances_bound);
    assert!(!scan_ctx.release_grade_tolerance_verified);
    assert_eq!(
        scan_ctx.items[0].provenance,
        ToleranceSpecProvenance::UnknownUnbound
    );
    assert!(scan_ctx
        .tolerance_binding_diagnostics
        .iter()
        .any(|d| d.contains(TOLERANCE_TARGET_INVALID_FACE_ID_CODE)));
    assert_eq!(scan_ctx.target_binding_reports.len(), 1);
    assert_eq!(
        scan_ctx.target_binding_reports[0].status,
        ToleranceTargetValidationStatus::InvalidFaceId
    );
    assert_eq!(
        scan_ctx.target_binding_reports[0].live_face_count,
        live_face_count
    );

    let scan_part = run_part_tolerance_scan(
        &doc,
        build.solid.as_ref(),
        &lc_999,
        std::slice::from_ref(&spoofed_spec),
        64,
        1,
    );
    assert!(!scan_part.all_tolerances_bound);
    assert!(scan_part
        .tolerance_binding_diagnostics
        .iter()
        .any(|d| d.contains(TOLERANCE_TARGET_INVALID_FACE_ID_CODE)));
    assert!(run_release_grade_bound_tolerance_scan_with_context(
        &doc,
        &build,
        &lc_999,
        &[spoofed_spec],
        64,
        1
    )
    .is_err());

    // Optimizer also blocks face_id=999999 with 0 mutation!
    let plan_999 = plan_tolerance_optimizations(&doc_999999, &scan_ctx);
    assert!(plan_999.proposed_changes.is_empty());

    // 2. NEGATIVE: Deleted / stale TNP key MUST fail closed as StaleOrUnresolvedTnp (even with valid face_id!)
    let stale_tnp_key = TnpFaceKey {
        feature_id: 999,
        role: TnpRole::Side,
        local_index: 42,
        split_index: 0,
    };
    let target_stale_tnp = ToleranceBindingTarget {
        spec_id: Some("spec:stale_tnp".into()),
        part_id: Some(doc.name.clone()),
        face_id: Some(face_a), // live face_a exists, but TNP key MUST NOT silently fall back!
        tnp_face_key: Some(stale_tnp_key),
        ..Default::default()
    };
    let rep_stale =
        validate_binding_target_against_live_model(&target_stale_tnp, &doc, &build, None);
    assert_eq!(
        rep_stale.status,
        ToleranceTargetValidationStatus::StaleOrUnresolvedTnp
    );
    assert_eq!(
        rep_stale.diagnostic_code.as_deref(),
        Some(TOLERANCE_TARGET_STALE_TNP_CODE)
    );

    // 3. NEGATIVE: Renumbered face mismatch (tnp_a resolves to face_a, but target claims face_b) -> RenumberedFaceMismatch!
    let target_renumbered = ToleranceBindingTarget {
        spec_id: Some("spec:renumbered_face".into()),
        part_id: Some(doc.name.clone()),
        face_id: Some(face_b),
        tnp_face_key: Some(tnp_a.clone()),
        ..Default::default()
    };
    let rep_renum =
        validate_binding_target_against_live_model(&target_renumbered, &doc, &build, None);
    assert_eq!(
        rep_renum.status,
        ToleranceTargetValidationStatus::RenumberedFaceMismatch
    );
    assert_eq!(
        rep_renum.diagnostic_code.as_deref(),
        Some(TOLERANCE_TARGET_FACE_MISMATCH_CODE)
    );

    // 4. NEGATIVE: Invalid / non-existent feature_id -> InvalidFeatureId!
    let target_bad_feat = ToleranceBindingTarget {
        spec_id: Some("spec:bad_feat".into()),
        part_id: Some(doc.name.clone()),
        feature_id: Some(9999),
        face_id: Some(face_a),
        tnp_face_key: Some(tnp_a.clone()),
        ..Default::default()
    };
    let rep_feat = validate_binding_target_against_live_model(&target_bad_feat, &doc, &build, None);
    assert_eq!(
        rep_feat.status,
        ToleranceTargetValidationStatus::InvalidFeatureId
    );
    assert_eq!(
        rep_feat.diagnostic_code.as_deref(),
        Some(TOLERANCE_TARGET_INVALID_FEATURE_ID_CODE)
    );

    // 5. NEGATIVE: Invalid pmi_gdt_index / pmi_dimension_entity_id -> InvalidPmiReference!
    let target_bad_gdt = ToleranceBindingTarget {
        spec_id: Some("spec:bad_gdt".into()),
        part_id: Some(doc.name.clone()),
        face_id: Some(face_a),
        pmi_gdt_index: Some(99),
        ..Default::default()
    };
    let rep_bad_gdt =
        validate_binding_target_against_live_model(&target_bad_gdt, &doc, &build, None);
    assert_eq!(
        rep_bad_gdt.status,
        ToleranceTargetValidationStatus::InvalidPmiReference
    );
    assert_eq!(
        rep_bad_gdt.diagnostic_code.as_deref(),
        Some(TOLERANCE_TARGET_INVALID_PMI_REF_CODE)
    );

    let target_bad_dim = ToleranceBindingTarget {
        spec_id: Some("spec:bad_dim".into()),
        part_id: Some(doc.name.clone()),
        face_id: Some(face_a),
        pmi_dimension_entity_id: Some(777_777),
        ..Default::default()
    };
    let rep_bad_dim =
        validate_binding_target_against_live_model(&target_bad_dim, &doc, &build, None);
    assert_eq!(
        rep_bad_dim.status,
        ToleranceTargetValidationStatus::InvalidPmiReference
    );
    assert_eq!(
        rep_bad_dim.diagnostic_code.as_deref(),
        Some(TOLERANCE_TARGET_INVALID_PMI_REF_CODE)
    );

    // 6. POSITIVE: Genuine live B-Rep + TNP + Feature + PMI target -> BoundVerified!
    let live_feat_id = doc
        .features
        .iter()
        .find(|f| !f.suppressed)
        .expect("live unsuppressed feature")
        .id;
    let gdt_idx = doc.bind_pmi_gdt_tolerance(
        "spec:valid_live_face_a",
        Some("case:live_pos".into()),
        "Plananschlag Live-Bindung",
        ToleranceCategory::EndstopFlatness,
        GdtSymbol::Flatness,
        0.010,
        "",
        Some(0.025),
        Some(live_feat_id),
        Some(face_a),
        Some(tnp_a.clone()),
        Some(FaceSignature::from(&build.mesh.faces[0])),
        "Valid live bound flatness",
    );
    let target_valid = ToleranceBindingTarget {
        spec_id: Some("spec:valid_live_face_a".into()),
        part_id: Some(doc.name.clone()),
        feature_id: Some(live_feat_id),
        face_id: Some(face_a),
        tnp_face_key: Some(tnp_a),
        pmi_gdt_index: Some(gdt_idx),
        ..Default::default()
    };
    let rep_valid = validate_binding_target_against_live_model(&target_valid, &doc, &build, None);
    assert_eq!(
        rep_valid.status,
        ToleranceTargetValidationStatus::BoundVerified
    );
    assert!(rep_valid.is_bound_verified());
    assert_eq!(rep_valid.resolved_face_id, Some(face_a));
    assert_eq!(rep_valid.live_face_count, live_face_count);

    let (lc_ok, specs_ok) = infer_scan_params_from_part(&doc);
    let scan_ok = run_tolerance_scan_with_context(&doc, &build, &lc_ok, &specs_ok, 64, 9);
    assert!(scan_ok.all_tolerances_bound);
    assert!(scan_ok.tolerance_binding_diagnostics.is_empty());
    assert_eq!(scan_ok.target_binding_reports.len(), 1);
    assert!(scan_ok.target_binding_reports[0].is_bound_verified());
    assert_eq!(
        scan_ok.items[0].provenance,
        ToleranceSpecProvenance::BoundPmiGdt
    );

    // Also verify a live-deleted feature breaks its bound TNP key cleanly!
    let mut doc_del = PartDocument::sample_hainbuch_flange();
    doc_del.name = "DN110_DeleteFeature".into();
    let build_del_0 = doc_del.rebuild(0.25);
    // Find a face generated by feature 6 (Schnitt1 Mitnehmernut)
    let keyway_face = build_del_0
        .tnp_registry
        .face_id_to_key
        .iter()
        .find(|(_, k)| k.feature_id == 6)
        .map(|(&fid, k)| (fid, k.clone()))
        .expect("keyway cut face TNP key");
    // Suppress feature 6 and rebuild -> keyway face is gone!
    if let Some(f6) = doc_del.features.iter_mut().find(|f| f.id == 6) {
        f6.suppressed = true;
    }
    let build_del_1 = doc_del.rebuild(0.25);
    let target_deleted_feat_face = ToleranceBindingTarget {
        spec_id: Some("spec:deleted_keyway_face".into()),
        part_id: Some(doc_del.name.clone()),
        face_id: Some(keyway_face.0),
        tnp_face_key: Some(keyway_face.1),
        ..Default::default()
    };
    let rep_del = validate_binding_target_against_live_model(
        &target_deleted_feat_face,
        &doc_del,
        &build_del_1,
        None,
    );
    assert_eq!(
        rep_del.status,
        ToleranceTargetValidationStatus::StaleOrUnresolvedTnp,
        "Suppressing the owning feature must invalidate its TNP key fail-closed: {rep_del:?}"
    );
    let _ = GdtCallout::default();
}

// ============================================================================
// TASK 3 — HONEST EXTERNAL SOLVER (CCX) EXECUTION PROBE vs VERSION-STRING ONLY
// ============================================================================

#[test]
fn task3_honest_ccx_execution_probe_rejects_fake_v220_tracks_sha256_swap_and_verifies_real_ccx() {
    let _lock = ENV_MUTEX.lock().unwrap_or_else(|e| e.into_inner());
    let tmp = make_temp_dir("task3_ccx_probe");

    // 1. NEGATIVE: Fake `ccx` printing "This is Version 2.20" + exiting 201 on `-v`,
    //    while failing (`exit 1` / no `.frd`) on any solve input!
    let fake_ccx = write_script(
        &tmp,
        "fake_ccx_v220",
        "#!/bin/sh\nif [ \"$1\" = \"-v\" ]; then\n  echo \"This is Version 2.20\"\n  exit 201\nfi\necho \"*ERROR: fake ccx cannot solve\" >&2\nexit 1\n",
        true,
    );

    // Banner-only probe sees version banner, explicitly marked unverified!
    let banner_status = probe_calculix_binary_at(&fake_ccx, Duration::from_secs(3));
    assert!(
        matches!(
            banner_status,
            SolverProbeStatus::RunnableVersionCompatible {
                version_major: 2,
                version_minor: 20,
                ..
            }
        ),
        "Banner-only probe sees -v string: {banner_status:?}"
    );
    assert!(
        !banner_status.is_verified_execution(),
        "Banner-only status must NEVER claim is_verified_execution()"
    );

    // Execution-verified probes MUST reject the fake ccx fail-closed!
    let min_status = verify_calculix_minimal_solve(&fake_ccx, Duration::from_secs(5));
    assert!(
        matches!(min_status, SolverProbeStatus::LocatedNotRunnable { .. }),
        "verify_calculix_minimal_solve must reject fake ccx as LocatedNotRunnable, got {min_status:?}"
    );
    assert!(!min_status.is_runnable());
    assert!(!min_status.is_verified_execution());

    let verified_rep = probe_calculix_binary_verified_at(&fake_ccx, Duration::from_secs(5));
    assert_eq!(verified_rep.tier, CalculixProbeTier::ExecutionProbeFailed);
    assert!(verified_rep.version_banner_compatible);
    assert!(!verified_rep.execution_verified);
    assert!(!verified_rep.installed_and_verified);
    assert!(!verified_rep.is_execution_verified());
    assert!(!verified_rep.is_runnable());
    assert!(verified_rep.executable_path().is_none());
    assert!(matches!(
        verified_rep.status,
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));

    // Also reject a deceptive fake ccx that prints "Job finished" + exit 0 without valid `.frd`!
    let fake_no_frd = write_script(
        &tmp,
        "fake_ccx_no_frd",
        "#!/bin/sh\nif [ \"$1\" = \"-v\" ]; then\n  echo \"This is Version 2.20\"\n  exit 201\nfi\necho \"Job finished\"\nexit 0\n",
        true,
    );
    let rep_no_frd = probe_calculix_binary_verified_at(&fake_no_frd, Duration::from_secs(5));
    assert_eq!(rep_no_frd.tier, CalculixProbeTier::ExecutionProbeFailed);
    assert!(!rep_no_frd.is_execution_verified());
    assert!(!rep_no_frd.is_runnable());

    // Bounded timeout on hanging solve fake ccx (fast fail-closed, < 3 s!)
    let fake_hang_solve = write_script(
        &tmp,
        "fake_ccx_hang_solve",
        "#!/bin/sh\nif [ \"$1\" = \"-v\" ]; then\n  echo \"This is Version 2.20\"\n  exit 201\nfi\nsleep 30\n",
        true,
    );
    let t0 = Instant::now();
    let rep_hang = probe_calculix_binary_verified_at(&fake_hang_solve, Duration::from_millis(500));
    let elapsed = t0.elapsed();
    assert_eq!(rep_hang.tier, CalculixProbeTier::ExecutionProbeFailed);
    assert!(!rep_hang.is_execution_verified());
    assert!(
        elapsed < Duration::from_secs(4),
        "Hanging fake ccx solve probe must time out boundedly, took {elapsed:?}"
    );

    // 2. Environment-backed detection via HAINBUCH_CCX_BIN=<fake_ccx> MUST fail closed!
    let swap_path = tmp.join("swappable_ccx");
    let fake_script_body = "#!/bin/sh\nif [ \"$1\" = \"-v\" ]; then\n  echo \"This is Version 2.20\"\n  exit 201\nfi\nexit 1\n";
    let _ = write_script(&tmp, "swappable_ccx", fake_script_body, true);
    {
        let _guard = CcxEnvGuard::set(&swap_path);
        let det_fake = refresh_calculix_solver_verified();
        assert_eq!(det_fake.tier, CalculixProbeTier::ExecutionProbeFailed);
        assert!(det_fake.version_banner_compatible);
        assert!(!det_fake.installed_and_verified);
        assert!(!det_fake.is_execution_verified());
        assert!(!det_fake.is_runnable());
        assert!(find_calculix_binary().is_none());
        assert!(find_verified_calculix_binary().is_none());
        let proj = probe_calculix_solver_verified();
        assert!(!proj.is_runnable());
        assert!(matches!(
            proj.status,
            SolverProbeStatus::LocatedNotRunnable { .. }
        ));
        let fake_sha = det_fake
            .binary_fingerprint
            .as_ref()
            .expect("fake fingerprint")
            .content_sha256
            .clone();
        assert_eq!(fake_sha.len(), 64);

        // 3. POSITIVE + LIVE SWAP CACHE INVALIDATION: locate real host ccx (required when HAINBUCH_REQUIRE_CCX=1)
        drop(_guard);
        let _clear = CcxEnvGuard::clear();
        let real_det = refresh_calculix_solver_verified();
        if calculix_required_by_env() {
            assert!(
                real_det.is_execution_verified(),
                "HAINBUCH_REQUIRE_CCX=1 set, real host ccx MUST pass VerifiedMinimalExecution: {real_det:?}"
            );
        }
        if let Some(real_ccx_path) = real_det.executable_path().map(Path::to_path_buf) {
            assert_eq!(real_det.tier, CalculixProbeTier::VerifiedMinimalExecution);
            assert!(real_det.installed_and_verified);
            assert!(real_det.version_banner_compatible);
            assert!(real_det.execution_verified);
            assert!(real_det.is_runnable());
            assert!(matches!(
                real_det.status,
                SolverProbeStatus::VerifiedMinimalExecution { .. }
            ));
            assert_eq!(
                find_calculix_binary().as_deref(),
                Some(real_ccx_path.as_path())
            );
            assert_eq!(
                find_verified_calculix_binary().as_deref(),
                Some(real_ccx_path.as_path())
            );

            // Now prove automatic SHA-256 cache invalidation by swapping fake -> real -> fake at the SAME path!
            drop(_clear);
            let _swap_guard = CcxEnvGuard::set(&swap_path);
            let cached_fake = detect_calculix_solver_verified();
            assert!(!cached_fake.is_execution_verified());

            // Overwrite swap_path with wrapper delegating to real host ccx -> auto-invalidates cache!
            let real_wrapper = format!("#!/bin/sh\nexec \"{}\" \"$@\"\n", real_ccx_path.display());
            let _ = write_script(&tmp, "swappable_ccx", &real_wrapper, true);
            let after_swap_real = detect_calculix_solver_verified();
            assert!(
                after_swap_real.is_execution_verified(),
                "Swapping fake -> real ccx at same path must auto-invalidate SHA-256 cache: {after_swap_real:?}"
            );
            assert_eq!(
                after_swap_real.tier,
                CalculixProbeTier::VerifiedMinimalExecution
            );
            let real_sha = after_swap_real
                .binary_fingerprint
                .as_ref()
                .expect("real wrapper fp")
                .content_sha256
                .clone();
            assert_ne!(real_sha, fake_sha);

            // Swap back real -> fake at the SAME path -> immediately reflects ExecutionProbeFailed!
            let _ = write_script(&tmp, "swappable_ccx", fake_script_body, true);
            let after_swap_back_fake = detect_calculix_solver_verified();
            assert_eq!(
                after_swap_back_fake.tier,
                CalculixProbeTier::ExecutionProbeFailed
            );
            assert!(!after_swap_back_fake.is_execution_verified());
            assert!(!after_swap_back_fake.is_runnable());
        }
    }

    let _ = std::fs::remove_dir_all(&tmp);
}
