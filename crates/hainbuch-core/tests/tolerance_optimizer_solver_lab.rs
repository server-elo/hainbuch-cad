use hainbuch_core::assembly::{AssemblyDocument, MateAxis, MateKind};
use hainbuch_core::drawing::{
    export_document_step_ap242_with_fidelity, export_drawing_dxf, export_drawing_pdf,
    generate_drawing, DrawingDocument, GdtCallout, GdtSymbol, StepAp242ExportFidelityPolicy,
};
use hainbuch_core::fem::{
    find_gmsh_binary, probe_gmsh_binary_at, probe_gmsh_solver, refresh_gmsh_probe,
    run_fem_analysis, verify_gmsh_minimal_mesh, FemConfig, FemMesherKind, FemStatus,
    SolverProbeStatus,
};
use hainbuch_core::metrology::{BalancingAxis, Iso1940Grade};
use hainbuch_core::optimizer::{
    apply_tolerance_optimizations, apply_tolerance_optimizations_confirmed,
    plan_tolerance_optimizations, ToleranceChangeTargetKind,
};
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::step_validation::{
    hydrate_step_semantic_pmi_file, HydratedStepDimension, StepPmiDimensionKind,
};
use hainbuch_core::tolerance_scan::{
    compute_tolerance_scan_identity_assembly, compute_tolerance_scan_identity_part,
    default_chuck_tolerance_specs, find_calculix_binary, infer_scan_params_from_assembly,
    infer_scan_params_from_part, is_scan_fresh_for_identity, probe_calculix_binary_at,
    probe_calculix_solver, refresh_calculix_probe, run_assembly_tolerance_scan,
    run_assembly_tolerance_scan_bound, run_assembly_tolerance_scan_with_options,
    run_part_tolerance_scan, run_release_grade_bound_tolerance_scan, verify_calculix_minimal_solve,
    ScanLoadCase, ToleranceBindingTarget, ToleranceCategory, ToleranceParameterSpec,
    ToleranceScanReport, ToleranceSpecProvenance, TrafficLight,
    TOLERANCE_SPEC_AMBIGUOUS_BINDING_CODE, TOLERANCE_SPEC_EXPLORATORY_DEFAULT_CODE,
    TOLERANCE_SPEC_MANUAL_OVERRIDE_CODE, TOLERANCE_SPEC_UNBOUND_CODE,
    TOLERANCE_SPEC_UNIT_INVALID_CODE,
};
use hainbuch_core::{FaceSignature, PartDocument};
use std::ffi::OsString;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::{Duration, Instant};

static ENV_MUTEX: Mutex<()> = Mutex::new(());

struct EnvRestoreGuard {
    key: &'static str,
    prev: Option<OsString>,
    refresh_gmsh: bool,
    refresh_ccx: bool,
}

impl EnvRestoreGuard {
    fn set(key: &'static str, val: &Path, refresh_gmsh: bool, refresh_ccx: bool) -> Self {
        let prev = std::env::var_os(key);
        std::env::set_var(key, val);
        Self {
            key,
            prev,
            refresh_gmsh,
            refresh_ccx,
        }
    }
}

impl Drop for EnvRestoreGuard {
    fn drop(&mut self) {
        match &self.prev {
            Some(v) => std::env::set_var(self.key, v),
            None => std::env::remove_var(self.key),
        }
        if self.refresh_gmsh {
            let _ = refresh_gmsh_probe();
        }
        if self.refresh_ccx {
            let _ = refresh_calculix_probe();
        }
    }
}

fn make_temp_dir(tag: &str) -> PathBuf {
    static SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    let n = SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "hainbuch_c19b_lab_{tag}_{}_{n}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create temp lab dir");
    dir
}

fn make_bound_flange_pair_010_vs_020() -> (PartDocument, PartDocument, u32, u32) {
    let mut part_a = PartDocument::sample_hainbuch_flange();
    part_a.name = "Spannflansch_Bound_Pair".into();
    let out = part_a.rebuild(0.3);
    let cyl_face = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal)
        .expect("internal bore face");
    let planar_face = out
        .mesh
        .faces
        .iter()
        .find(|f| !f.is_cylindrical)
        .expect("planar endstop face");
    let cyl_tnp = out.tnp_registry.face_id_to_key.get(&cyl_face.id).cloned();
    let planar_tnp = out
        .tnp_registry
        .face_id_to_key
        .get(&planar_face.id)
        .cloned();
    let cyl_sig = Some(FaceSignature::from(cyl_face));
    let planar_sig = Some(FaceSignature::from(planar_face));

    let mut part_b = part_a.clone();

    part_a.bind_pmi_dimension_tolerance(
        "spec:guide_bore_fit",
        Some("case:dn110_prod".into()),
        "diameter",
        ToleranceCategory::PistonGuideClearance,
        34.0,
        0.0,
        0.010,
        Some(0.045),
        Some("H7".into()),
        Some(8),
        Some(cyl_face.id),
        cyl_tnp.clone(),
        cyl_sig.clone(),
        "Bound ISO 286 guide bore tolerance 0.010 mm",
    );
    part_a.bind_pmi_gdt_tolerance(
        "spec:endstop_flatness",
        Some("case:dn110_prod".into()),
        "Plananschlag Ebenheit",
        ToleranceCategory::EndstopFlatness,
        GdtSymbol::Flatness,
        0.010,
        "",
        Some(0.025),
        Some(2),
        Some(planar_face.id),
        planar_tnp.clone(),
        planar_sig.clone(),
        "Bound endstop flatness 0.010 mm",
    );

    part_b.bind_pmi_dimension_tolerance(
        "spec:guide_bore_fit",
        Some("case:dn110_prod".into()),
        "diameter",
        ToleranceCategory::PistonGuideClearance,
        34.0,
        0.0,
        0.020,
        Some(0.045),
        Some("H8".into()),
        Some(8),
        Some(cyl_face.id),
        cyl_tnp,
        cyl_sig,
        "Bound ISO 286 guide bore tolerance 0.020 mm",
    );
    part_b.bind_pmi_gdt_tolerance(
        "spec:endstop_flatness",
        Some("case:dn110_prod".into()),
        "Plananschlag Ebenheit",
        ToleranceCategory::EndstopFlatness,
        GdtSymbol::Flatness,
        0.020,
        "",
        Some(0.025),
        Some(2),
        Some(planar_face.id),
        planar_tnp,
        planar_sig,
        "Bound endstop flatness 0.020 mm",
    );

    (part_a, part_b, cyl_face.id, planar_face.id)
}

// ============================================================================
// FINDING 1 TESTS — TOLERANZ-SCAN BINDING, PROVENANCE, UNITS & IDENTITY
// ============================================================================

#[test]
fn finding1_two_identical_breps_consume_bound_010_vs_020_pmi_iso286_and_assembly_tolerances() {
    let (part_a, part_b, cyl_fid, planar_fid) = make_bound_flange_pair_010_vs_020();
    let out_a = part_a.rebuild(0.3);
    let out_b = part_b.rebuild(0.3);
    let solid_a = out_a.solid.as_ref().expect("solid A");
    let solid_b = out_b.solid.as_ref().expect("solid B");

    // 1. Prove the two B-Reps are geometrically bit-identical
    assert_eq!(
        solid_a.canonical_brep_sha256().expect("sha A"),
        solid_b.canonical_brep_sha256().expect("sha B"),
        "Both parts must have identical B-Rep geometry"
    );

    // 2. infer_scan_params_from_part extracts exact 0.010 mm vs 0.020 mm bound tolerances (NOT defaults!)
    let (lc_a, specs_a) = infer_scan_params_from_part(&part_a);
    let (lc_b, specs_b) = infer_scan_params_from_part(&part_b);
    assert_eq!(specs_a.len(), 2, "Part A must emit its 2 bound PMI specs");
    assert_eq!(specs_b.len(), 2, "Part B must emit its 2 bound PMI specs");
    assert!(specs_a.iter().all(|s| s.provenance.is_cad_bound()));
    assert!(specs_b.iter().all(|s| s.provenance.is_cad_bound()));

    let shared_lc = ScanLoadCase::default();
    let rep_a = run_part_tolerance_scan(&part_a, Some(solid_a), &shared_lc, &specs_a, 128, 42);
    let rep_a_repeat =
        run_part_tolerance_scan(&part_a, Some(solid_a), &shared_lc, &specs_a, 128, 42);
    let rep_b = run_part_tolerance_scan(&part_b, Some(solid_b), &shared_lc, &specs_b, 128, 42);

    // Deterministic Halton seed repeatability
    assert_eq!(rep_a.halton_seed, 42);
    assert_eq!(
        rep_a.elastic_p99_runout_um.to_bits(),
        rep_a_repeat.elastic_p99_runout_um.to_bits(),
        "Identical Halton seed must yield bit-exact repeatable results"
    );
    assert!(rep_a.all_tolerances_bound);
    assert!(rep_b.all_tolerances_bound);
    assert!(rep_a.tolerance_binding_diagnostics.is_empty());
    assert!(rep_b.tolerance_binding_diagnostics.is_empty());

    let dim_item_a = rep_a
        .items
        .iter()
        .find(|i| i.spec_id.as_deref() == Some("spec:guide_bore_fit"))
        .expect("Part A bound dim spec");
    let dim_item_b = rep_b
        .items
        .iter()
        .find(|i| i.spec_id.as_deref() == Some("spec:guide_bore_fit"))
        .expect("Part B bound dim spec");
    assert!((dim_item_a.current_tol - 0.010).abs() < 1e-12);
    assert!((dim_item_b.current_tol - 0.020).abs() < 1e-12);
    assert_eq!(dim_item_a.unit, "mm");
    assert_eq!(dim_item_b.unit, "mm");
    assert_eq!(
        dim_item_a.provenance,
        ToleranceSpecProvenance::BoundIso286Fit
    );
    assert_eq!(
        dim_item_b.provenance,
        ToleranceSpecProvenance::BoundIso286Fit
    );
    assert_eq!(dim_item_a.case_id.as_deref(), Some("case:dn110_prod"));
    assert_eq!(
        dim_item_a.binding_target.as_ref().and_then(|t| t.face_id),
        Some(cyl_fid)
    );
    assert_eq!(
        dim_item_a
            .binding_target
            .as_ref()
            .and_then(|t| t.iso286_designation.as_deref()),
        Some("H7")
    );
    assert_eq!(
        dim_item_b
            .binding_target
            .as_ref()
            .and_then(|t| t.iso286_designation.as_deref()),
        Some("H8")
    );

    let gdt_item_a = rep_a
        .items
        .iter()
        .find(|i| i.spec_id.as_deref() == Some("spec:endstop_flatness"))
        .expect("Part A bound gdt spec");
    let gdt_item_b = rep_b
        .items
        .iter()
        .find(|i| i.spec_id.as_deref() == Some("spec:endstop_flatness"))
        .expect("Part B bound gdt spec");
    assert!((gdt_item_a.current_tol - 0.010).abs() < 1e-12);
    assert!((gdt_item_b.current_tol - 0.020).abs() < 1e-12);
    assert_eq!(gdt_item_a.provenance, ToleranceSpecProvenance::BoundPmiGdt);
    assert_eq!(
        gdt_item_a.binding_target.as_ref().and_then(|t| t.face_id),
        Some(planar_fid)
    );

    // Physical consumption check: rigid worst-case TIR consumes 10 um vs 20 um converted from mm!
    assert!(
        rep_b.rigid_worst_case_runout_um > rep_a.rigid_worst_case_runout_um + 1.0,
        "0.020 mm bound tolerances must physically increase rigid worst-case TIR vs 0.010 mm (A={:.4}, B={:.4})",
        rep_a.rigid_worst_case_runout_um,
        rep_b.rigid_worst_case_runout_um
    );
    assert_ne!(
        rep_a
            .scan_identity
            .as_ref()
            .map(|i| &i.combined_identity_sha256),
        rep_b
            .scan_identity
            .as_ref()
            .map(|i| &i.combined_identity_sha256)
    );
    let _ = (lc_a, lc_b);

    // 3. Assembly-level bound PMI + LimitDistance mate constraint extraction (0.010 mm vs 0.020 mm)
    let mut asm_a = AssemblyDocument::empty("Asm_Bound_Test");
    let ca1 = asm_a.add_part_component(
        "Flansch",
        "DN110-A",
        part_a.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let ca2 = asm_a.add_part_component(
        "Spacer",
        "SP-1",
        PartDocument::empty("Spacer"),
        [0.0, 50.0, 0.0],
        [0.0; 3],
        false,
        [0.6; 3],
    );
    let mate_a_id = asm_a.add_mate(
        "Fuehrungsspiel_Mate",
        ca1,
        ca2,
        MateKind::LimitDistance {
            axis: MateAxis::Y,
            min_mm: 0.0,
            max_mm: 0.010,
        },
    );

    let mut asm_b = AssemblyDocument::empty("Asm_Bound_Test");
    let cb1 = asm_b.add_part_component(
        "Flansch",
        "DN110-B",
        part_b.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let cb2 = asm_b.add_part_component(
        "Spacer",
        "SP-1",
        PartDocument::empty("Spacer"),
        [0.0, 50.0, 0.0],
        [0.0; 3],
        false,
        [0.6; 3],
    );
    let mate_b_id = asm_b.add_mate(
        "Fuehrungsspiel_Mate",
        cb1,
        cb2,
        MateKind::LimitDistance {
            axis: MateAxis::Y,
            min_mm: 0.0,
            max_mm: 0.020,
        },
    );

    let (_, aspecs_a) = infer_scan_params_from_assembly(&asm_a, None);
    let (_, aspecs_b) = infer_scan_params_from_assembly(&asm_b, None);
    assert_eq!(
        aspecs_a.len(),
        3,
        "2 embedded PMI specs + 1 LimitDistance mate"
    );
    assert_eq!(
        aspecs_b.len(),
        3,
        "2 embedded PMI specs + 1 LimitDistance mate"
    );

    let asm_rep_a = run_assembly_tolerance_scan_bound(&asm_a, None, &shared_lc, &aspecs_a, 128, 7);
    let asm_rep_b = run_assembly_tolerance_scan_bound(&asm_b, None, &shared_lc, &aspecs_b, 128, 7);
    assert!(asm_rep_a.all_tolerances_bound);
    assert!(asm_rep_b.all_tolerances_bound);

    let mate_item_a = asm_rep_a
        .items
        .iter()
        .find(|i| i.binding_target.as_ref().and_then(|t| t.assembly_mate_id) == Some(mate_a_id))
        .expect("Assembly A LimitDistance mate spec");
    let mate_item_b = asm_rep_b
        .items
        .iter()
        .find(|i| i.binding_target.as_ref().and_then(|t| t.assembly_mate_id) == Some(mate_b_id))
        .expect("Assembly B LimitDistance mate spec");
    assert_eq!(
        mate_item_a.provenance,
        ToleranceSpecProvenance::BoundAssemblyConstraint
    );
    assert!((mate_item_a.current_tol - 0.010).abs() < 1e-12);
    assert!((mate_item_b.current_tol - 0.020).abs() < 1e-12);
}

#[test]
fn finding1_defaults_unbound_ambiguous_manual_and_invalid_units_fail_closed() {
    // 1. Part with ZERO PMI tolerances falls back to ExploratoryTemplateDefault (all_tolerances_bound=false!)
    let bare_part = PartDocument::sample_hainbuch_flange();
    let (lc_bare, specs_bare) = infer_scan_params_from_part(&bare_part);
    assert_eq!(specs_bare.len(), 6);
    assert!(specs_bare
        .iter()
        .all(|s| s.provenance == ToleranceSpecProvenance::ExploratoryTemplateDefault));
    let rep_bare = run_assembly_tolerance_scan("Bare", &lc_bare, &specs_bare, 64);
    assert!(!rep_bare.all_tolerances_bound);
    assert!(!rep_bare.release_grade_tolerance_verified);
    assert!(rep_bare
        .tolerance_binding_diagnostics
        .iter()
        .any(|d| d.contains(TOLERANCE_SPEC_EXPLORATORY_DEFAULT_CODE)));

    // 2. Unbound PMI GD&T (missing target_face_id & tnp_face_key) -> UnknownUnbound fail-closed!
    let mut unbound_part = PartDocument::sample_hainbuch_flange();
    unbound_part.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Flatness,
        tolerance_mm: 0.015,
        datum: String::new(),
        note: "Unbound legacy callout".into(),
        ..Default::default()
    });
    let (_, unbound_specs) = infer_scan_params_from_part(&unbound_part);
    assert_eq!(unbound_specs.len(), 1);
    assert_eq!(
        unbound_specs[0].provenance,
        ToleranceSpecProvenance::UnknownUnbound
    );
    let rep_unbound =
        run_assembly_tolerance_scan("Unbound", &ScanLoadCase::default(), &unbound_specs, 64);
    assert!(!rep_unbound.all_tolerances_bound);
    assert!(rep_unbound
        .tolerance_binding_diagnostics
        .iter()
        .any(|d| d.contains(TOLERANCE_SPEC_UNBOUND_CODE)));

    // 3. Duplicate spec_id -> AMBIGUOUS fail-closed!
    let bound_spec = ToleranceParameterSpec {
        name: "BoundA".into(),
        category: ToleranceCategory::EndstopFlatness,
        unit: "mm".into(),
        current_tol: 0.010,
        candidate_wider_tol: 0.025,
        spec_id: Some("dup_spec".into()),
        provenance: ToleranceSpecProvenance::BoundPmiGdt,
        binding_target: Some(ToleranceBindingTarget {
            spec_id: Some("dup_spec".into()),
            part_id: Some("P".into()),
            face_id: Some(1),
            pmi_gdt_index: Some(0),
            ..Default::default()
        }),
        ..Default::default()
    };
    let dup_specs = vec![bound_spec.clone(), bound_spec];
    let rep_dup = run_assembly_tolerance_scan("Dup", &ScanLoadCase::default(), &dup_specs, 64);
    assert!(!rep_dup.all_tolerances_bound);
    assert!(rep_dup
        .tolerance_binding_diagnostics
        .iter()
        .any(|d| d.contains(TOLERANCE_SPEC_AMBIGUOUS_BINDING_CODE)));
    assert!(run_release_grade_bound_tolerance_scan(
        "Dup",
        &ScanLoadCase::default(),
        &dup_specs,
        64,
        0,
        None
    )
    .is_err());

    // 4. Explicit manual override preserves exact user value, never silently overwritten by template
    let manual_spec = ToleranceParameterSpec {
        name: "ManualGuide".into(),
        category: ToleranceCategory::PistonGuideClearance,
        unit: "mm".into(),
        current_tol: 0.013,
        candidate_wider_tol: 0.039,
        spec_id: Some("manual:guide".into()),
        provenance: ToleranceSpecProvenance::ExplicitManualOverride,
        binding_target: None,
        ..Default::default()
    };
    let rep_manual =
        run_assembly_tolerance_scan("Manual", &ScanLoadCase::default(), &[manual_spec], 64);
    assert!(!rep_manual.all_tolerances_bound);
    assert!((rep_manual.items[0].current_tol - 0.013).abs() < 1e-12);
    assert_eq!(
        rep_manual.items[0].provenance,
        ToleranceSpecProvenance::ExplicitManualOverride
    );
    assert!(rep_manual
        .tolerance_binding_diagnostics
        .iter()
        .any(|d| d.contains(TOLERANCE_SPEC_MANUAL_OVERRIDE_CODE)));

    // 5. Invalid / incompatible unit fails closed to RedKeepTight + diagnostic
    let bad_unit_spec = ToleranceParameterSpec {
        name: "BadUnit".into(),
        category: ToleranceCategory::PistonGuideClearance,
        unit: "arcmin".into(), // angular unit on linear category!
        current_tol: 0.010,
        candidate_wider_tol: 0.020,
        spec_id: Some("bad_unit".into()),
        provenance: ToleranceSpecProvenance::BoundPmiDimension,
        binding_target: Some(ToleranceBindingTarget {
            face_id: Some(1),
            pmi_dimension_entity_id: Some(99),
            ..Default::default()
        }),
        ..Default::default()
    };
    let rep_bad = run_assembly_tolerance_scan_with_options(
        "BadUnit",
        &ScanLoadCase::default(),
        &[bad_unit_spec],
        64,
        5,
        None,
    );
    assert_eq!(rep_bad.halton_seed, 5);
    assert!(!rep_bad.all_tolerances_bound);
    assert_eq!(rep_bad.items[0].traffic_light, TrafficLight::RedKeepTight);
    assert!(rep_bad
        .tolerance_binding_diagnostics
        .iter()
        .any(|d| d.contains(TOLERANCE_SPEC_UNIT_INVALID_CODE)));

    // 6. Legacy JSON without new Finding 1 fields deserializes cleanly fail-closed
    let legacy_spec_json = r#"{
        "name": "LegacySpec",
        "category": "EndstopFlatness",
        "unit": "µm",
        "current_tol": 5.0,
        "candidate_wider_tol": 20.0,
        "current_machining_process": "Grind",
        "candidate_machining_process": "Turn",
        "estimated_cost_saving_pct": 10.0
    }"#;
    let parsed_spec: ToleranceParameterSpec =
        serde_json::from_str(legacy_spec_json).expect("legacy spec json");
    assert_eq!(
        parsed_spec.provenance,
        ToleranceSpecProvenance::UnknownUnbound
    );
    assert!(parsed_spec.binding_target.is_none());
    assert!(parsed_spec.spec_id.is_none());

    // Round-trip ToleranceScanReport JSON preserving new provenance & identity fields
    let rep_json = serde_json::to_string(&rep_bad).expect("serialize report");
    let rep_rt: ToleranceScanReport = serde_json::from_str(&rep_json).expect("deserialize report");
    assert_eq!(rep_rt.halton_seed, 5);
    assert!(!rep_rt.all_tolerances_bound);
}

#[test]
fn finding1_stale_scan_identity_invalidates_on_geometry_tolerance_load_config_seed_and_reopen() {
    let (mut part, _, _, _) = make_bound_flange_pair_010_vs_020();
    let out0 = part.rebuild(0.3);
    let solid0 = out0.solid.as_ref().expect("solid0");
    let (lc0, specs0) = infer_scan_params_from_part(&part);
    let report = run_part_tolerance_scan(&part, Some(solid0), &lc0, &specs0, 96, 11);

    let id_same = compute_tolerance_scan_identity_part(&part, Some(solid0), &lc0, &specs0, 96, 11);
    assert!(is_scan_fresh_for_identity(&report, &id_same));

    // (a) Geometry change
    let mut part_geom = part.clone();
    part_geom.set_parameter("Flansch_H", "20", "mm", "Flanschhoehe");
    let out_geom = part_geom.rebuild(0.3);
    let id_geom = compute_tolerance_scan_identity_part(
        &part_geom,
        out_geom.solid.as_ref(),
        &lc0,
        &specs0,
        96,
        11,
    );
    assert!(!is_scan_fresh_for_identity(&report, &id_geom));

    // (b) Tolerance change
    let mut part_tol = part.clone();
    part_tol.pmi_dimensions[0].upper_tol_si = Some(0.020);
    let (_, specs_tol) = infer_scan_params_from_part(&part_tol);
    let id_tol =
        compute_tolerance_scan_identity_part(&part_tol, Some(solid0), &lc0, &specs_tol, 96, 11);
    assert!(!is_scan_fresh_for_identity(&report, &id_tol));

    // (c) Load case change
    let mut lc_changed = lc0.clone();
    lc_changed.axial_draw_force_n += 5_000.0;
    let id_lc =
        compute_tolerance_scan_identity_part(&part, Some(solid0), &lc_changed, &specs0, 96, 11);
    assert!(!is_scan_fresh_for_identity(&report, &id_lc));

    // (d) Configuration change
    part.active_configuration = Some("HighSpeed_8000RPM".into());
    let id_cfg = compute_tolerance_scan_identity_part(&part, Some(solid0), &lc0, &specs0, 96, 11);
    assert!(!is_scan_fresh_for_identity(&report, &id_cfg));

    // (e) Sample count & Halton seed change
    part.active_configuration = None;
    let id_samples =
        compute_tolerance_scan_identity_part(&part, Some(solid0), &lc0, &specs0, 128, 11);
    let id_seed = compute_tolerance_scan_identity_part(&part, Some(solid0), &lc0, &specs0, 96, 12);
    assert!(!is_scan_fresh_for_identity(&report, &id_samples));
    assert!(!is_scan_fresh_for_identity(&report, &id_seed));

    // (f) Save/reopen round-trip unchanged -> STILL fresh; modified on disk -> STALE
    let tmp = make_temp_dir("stale_id");
    let hcad_path = tmp.join("part.hcad");
    part.save_to_file(&hcad_path).expect("save hcad");
    let reopened = PartDocument::load_from_file(&hcad_path).expect("reopen hcad");
    let id_reopened =
        compute_tolerance_scan_identity_part(&reopened, Some(solid0), &lc0, &specs0, 96, 11);
    assert!(is_scan_fresh_for_identity(&report, &id_reopened));

    // Assembly stale identity check
    let mut asm = AssemblyDocument::empty("StaleAsm");
    asm.add_part_component(
        "P1",
        "PN1",
        part.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let (alc, aspecs) = infer_scan_params_from_assembly(&asm, None);
    let asm_rep = run_assembly_tolerance_scan_bound(&asm, None, &alc, &aspecs, 64, 3);
    let asm_id_same = compute_tolerance_scan_identity_assembly(&asm, None, &alc, &aspecs, 64, 3);
    assert!(is_scan_fresh_for_identity(&asm_rep, &asm_id_same));
    asm.active_configuration = Some("ClampClosed".into());
    let asm_id_cfg = compute_tolerance_scan_identity_assembly(&asm, None, &alc, &aspecs, 64, 3);
    assert!(!is_scan_fresh_for_identity(&asm_rep, &asm_id_cfg));

    let _ = std::fs::remove_dir_all(&tmp);
}

// ============================================================================
// FINDING 2 TESTS — OPTIMIZER PLAN vs CONFIRMED PERSISTENCE & GUARDS
// ============================================================================

#[test]
fn finding2_plan_dry_run_vs_confirmed_apply_persists_010_to_020_through_hcad_hcproj_step_drawing_and_rescan(
) {
    let mut doc = PartDocument::sample_hainbuch_flange();
    doc.name = "DN110_OptPersist".into();
    let out = doc.rebuild(0.25);
    let cyl_face = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal)
        .expect("internal bore");
    let cyl_tnp = out.tnp_registry.face_id_to_key.get(&cyl_face.id).cloned();

    // Bind real 0.010 mm dimensional tolerance (guide clearance) with candidate 0.020 mm
    // Note: 0.010 mm (10 um) -> 0.020 mm (20 um) on rear guide relieves static overconstraint!
    let eid = doc.bind_pmi_dimension_tolerance(
        "spec:bore_010_to_020",
        Some("case:opt_f2".into()),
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
        "Initial bound 0.010 mm bore tolerance",
    );

    let (lc, specs) = infer_scan_params_from_part(&doc);
    let scan = run_part_tolerance_scan(&doc, out.solid.as_ref(), &lc, &specs, 128, 17);
    let item = scan
        .items
        .iter()
        .find(|i| i.spec_id.as_deref() == Some("spec:bore_010_to_020"))
        .expect("bound bore item in scan");
    assert!(
        matches!(
            item.traffic_light,
            TrafficLight::GreenLoosen | TrafficLight::RedOverconstrained
        ),
        "Expected actionable traffic light for 0.010 -> 0.020 mm guide relief, got {:?}",
        item.traffic_light
    );

    // 1. Dry-run plan_tolerance_optimizations: 0 mutation + explicit non-release disclaimer!
    let doc_json_before = serde_json::to_string(&doc).expect("doc json before");
    let plan = plan_tolerance_optimizations(&doc, &scan);
    let doc_json_after_plan = serde_json::to_string(&doc).expect("doc json after plan");
    assert_eq!(
        doc_json_before, doc_json_after_plan,
        "Dry-run plan must cause 0 mutation"
    );
    assert!(plan.disclaimer_de.contains("KEINE Fertigungsfreigabe"));
    assert_eq!(plan.proposed_changes.len(), 1);
    assert_eq!(
        plan.proposed_changes[0].target_kind,
        ToleranceChangeTargetKind::PmiDimension {
            step_entity_id: eid
        }
    );
    assert!((plan.proposed_changes[0].current_tol - 0.010).abs() < 1e-12);
    assert!((plan.proposed_changes[0].proposed_tol - 0.020).abs() < 1e-12);

    // 2. Empty confirmation list -> strict no-op (applied=false, 0 mutation)
    let noop_res = apply_tolerance_optimizations_confirmed(
        &mut doc,
        &scan,
        &[],
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("empty confirm no-op");
    assert!(!noop_res.applied);
    assert_eq!(
        serde_json::to_string(&doc).expect("json"),
        doc_json_before,
        "Empty confirmation must cause 0 mutation"
    );

    // 3. Confirmed apply -> persists 0.020 mm directly into doc.pmi_dimensions (NO fake GD&T!)
    let gdt_count_before = doc.pmi_gdt.len();
    let confirmed_res = apply_tolerance_optimizations_confirmed(
        &mut doc,
        &scan,
        &["spec:bore_010_to_020".to_string()],
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("confirmed apply");
    assert!(confirmed_res.applied);
    assert_eq!(
        doc.pmi_gdt.len(),
        gdt_count_before,
        "Dimensional/ISO 286 optimization must NOT fabricate a fake GD&T symbol"
    );
    assert_eq!(doc.pmi_dimensions.len(), 1);
    assert!((doc.pmi_dimensions[0].upper_tol_si.unwrap_or(0.0) - 0.020).abs() < 1e-9);
    assert!(doc.pmi_dimensions[0].formatted_si.contains("+0.0200"));
    assert!(doc
        .pmi_tolerance_bindings
        .iter()
        .any(|b| b.spec_id == "spec:bore_010_to_020" && b.provenance_note.contains("0.0200")));

    // 4. .hcad & .hcproj Save/Reopen preserve 0.020 mm + provenance identically
    let tmp = make_temp_dir("opt_persist");
    let hcad_path = tmp.join("opt_part.hcad");
    doc.save_to_file(&hcad_path).expect("save hcad");
    let reopened_hcad = PartDocument::load_from_file(&hcad_path).expect("load hcad");
    assert!((reopened_hcad.pmi_dimensions[0].upper_tol_si.unwrap_or(0.0) - 0.020).abs() < 1e-9);
    assert_eq!(
        reopened_hcad.pmi_tolerance_bindings,
        doc.pmi_tolerance_bindings
    );

    let hcproj_path = tmp.join("opt_proj.hcproj");
    let extract_dir = tmp.join("extracted");
    let pkg = ProjectPackage::from_part(doc.clone(), Some(DrawingDocument::for_part(&doc)), None);
    pkg.save_hcproj(&hcproj_path).expect("save hcproj");
    let opened_pkg = ProjectPackage::open_hcproj(&hcproj_path, &extract_dir).expect("open hcproj");
    assert!(
        (opened_pkg.part.pmi_dimensions[0]
            .upper_tol_si
            .unwrap_or(0.0)
            - 0.020)
            .abs()
            < 1e-9
    );
    assert_eq!(
        opened_pkg.part.pmi_tolerance_bindings,
        doc.pmi_tolerance_bindings
    );

    // 5. STEP AP242 export + 2D Drawing (SVG/PDF/DXF) reflect the updated 0.020 mm tolerance!
    let out_after = reopened_hcad.rebuild(0.25);
    let solid_after = out_after.solid.as_ref().expect("solid after");
    let drw_cfg = DrawingDocument::for_part(&reopened_hcad);
    let drw = generate_drawing(
        &reopened_hcad,
        solid_after,
        &out_after.mesh,
        &out_after.mass_props,
        out_after.mass_grams,
        &drw_cfg,
    );
    assert_eq!(drw.pmi_dimensions.len(), 1);
    assert!(
        drw.svg.contains("+0.0200"),
        "2D SVG drawing must contain updated +0.0200 PMI tolerance"
    );
    let pdf_bytes = export_drawing_pdf(&drw);
    let pdf_text = String::from_utf8_lossy(&pdf_bytes);
    assert!(
        pdf_text.contains("+0.0200"),
        "2D PDF drawing must contain updated +0.0200 PMI tolerance"
    );
    let dxf_text = export_drawing_dxf(&drw);
    assert!(
        dxf_text.contains("+0.0200"),
        "2D DXF drawing must contain updated +0.0200 PMI tolerance"
    );

    let step_path = tmp.join("opt_ap242.step");
    let step_rep = export_document_step_ap242_with_fidelity(
        &reopened_hcad,
        solid_after,
        &drw,
        &step_path,
        Some(&out_after.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("strict STEP AP242 export with updated PMI dimension");
    assert_eq!(step_rep.bound_dimension_count, 1);
    assert!(step_rep.semantic_loss_report.is_lossless);
    let rehydrated =
        hydrate_step_semantic_pmi_file(&step_path, &out_after.mesh, &out_after.tnp_registry)
            .expect("rehydrate exported STEP AP242 PMI");
    assert!(
        rehydrated
            .dimensions
            .iter()
            .any(|d| d.upper_tol_si.is_some_and(|u| (u - 0.020).abs() < 1e-4)),
        "Re-hydrated STEP AP242 must carry updated 0.020 mm dimensional tolerance: {:?}",
        rehydrated.dimensions
    );

    // 6. Subsequent tolerance scan consumes the updated 0.020 mm tolerance!
    let (lc2, specs2) = infer_scan_params_from_part(&reopened_hcad);
    let scan2 = run_part_tolerance_scan(&reopened_hcad, Some(solid_after), &lc2, &specs2, 128, 17);
    let item2 = scan2
        .items
        .iter()
        .find(|i| i.spec_id.as_deref() == Some("spec:bore_010_to_020"))
        .expect("rescan item");
    assert!(
        (item2.current_tol - 0.020).abs() < 1e-9,
        "Subsequent scan must consume updated 0.020 mm tolerance, got {}",
        item2.current_tol
    );

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn finding2_negative_guards_block_wrong_part_wrong_face_ambiguous_and_preserve_dim_only_noop() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    doc.name = "TargetPart_A".into();
    let out = doc.rebuild(0.3);
    let face_a = out.mesh.faces[0].id;
    let face_b = out.mesh.faces.get(1).map(|f| f.id).unwrap_or(face_a + 1);

    // Put a face-bound GDT on face_b whose note matches the exact template name "Freistiche / Rückseiten-Taschen"!
    doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::ProfileSurface,
        tolerance_mm: 0.004,
        datum: "A".into(),
        note: "Freistiche / Rückseiten-Taschen".into(),
        target_face_id: Some(face_b),
        tnp_face_key: None,
        target_face_signature: None,
    });

    // 1. Same name, WRONG PART -> blocked PART_MISMATCH, 0 mutation!
    let wrong_part_spec = ToleranceParameterSpec {
        name: "Freistiche / Rückseiten-Taschen".into(),
        category: ToleranceCategory::NonFunctionalPocket,
        unit: "mm".into(),
        current_tol: 0.05,
        candidate_wider_tol: 0.50,
        spec_id: Some("spec:other_part_pocket".into()),
        provenance: ToleranceSpecProvenance::BoundPmiGdt,
        binding_target: Some(ToleranceBindingTarget {
            spec_id: Some("spec:other_part_pocket".into()),
            part_id: Some("ForeignPart_B".into()),
            face_id: Some(face_b),
            pmi_gdt_index: Some(0),
            ..Default::default()
        }),
        ..Default::default()
    };
    let scan_wrong_part = run_assembly_tolerance_scan(
        "WrongPart",
        &ScanLoadCase::default(),
        &[wrong_part_spec],
        64,
    );
    let plan_wp = plan_tolerance_optimizations(&doc, &scan_wrong_part);
    assert!(plan_wp.proposed_changes.is_empty());
    assert!(plan_wp
        .blocked_ambiguous_items
        .iter()
        .any(|b| b.code == "PART_MISMATCH"));
    let before_json = serde_json::to_string(&doc).expect("json");
    let wp_res = apply_tolerance_optimizations(
        &mut doc,
        &scan_wrong_part,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("wrong part apply");
    assert!(!wp_res.applied);
    assert_eq!(serde_json::to_string(&doc).expect("json"), before_json);

    // 2. Same name, WRONG FACE -> blocked FACE_MISMATCH, face_b GDT untouched!
    let wrong_face_spec = ToleranceParameterSpec {
        name: "Freistiche / Rückseiten-Taschen".into(),
        category: ToleranceCategory::NonFunctionalPocket,
        unit: "mm".into(),
        current_tol: 0.05,
        candidate_wider_tol: 0.50,
        spec_id: Some("spec:wrong_face_gdt".into()),
        provenance: ToleranceSpecProvenance::BoundPmiGdt,
        binding_target: Some(ToleranceBindingTarget {
            spec_id: Some("spec:wrong_face_gdt".into()),
            part_id: Some(doc.name.clone()),
            face_id: Some(face_a), // conflicts with doc.pmi_gdt[0].target_face_id == Some(face_b)!
            pmi_gdt_index: Some(0),
            ..Default::default()
        }),
        ..Default::default()
    };
    let scan_wrong_face = run_assembly_tolerance_scan(
        "WrongFace",
        &ScanLoadCase::default(),
        &[wrong_face_spec],
        64,
    );
    let plan_wf = plan_tolerance_optimizations(&doc, &scan_wrong_face);
    assert!(plan_wf.proposed_changes.is_empty());
    assert!(plan_wf
        .blocked_ambiguous_items
        .iter()
        .any(|b| b.code == "FACE_MISMATCH"));
    let wf_res = apply_tolerance_optimizations(
        &mut doc,
        &scan_wrong_face,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("wrong face apply");
    assert!(!wf_res.applied);
    assert!((doc.pmi_gdt[0].tolerance_mm - 0.004).abs() < 1e-12);

    // 3. Unbound template scan with identical display name must NEVER hijack face_b's GDT via substring!
    let template_scan = run_assembly_tolerance_scan(
        "TemplateNoHijack",
        &ScanLoadCase::default(),
        &default_chuck_tolerance_specs(),
        64,
    );
    let mut doc_no_hijack = doc.clone();
    let _ = apply_tolerance_optimizations(
        &mut doc_no_hijack,
        &template_scan,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("template apply");
    assert!(
        (doc_no_hijack.pmi_gdt[0].tolerance_mm - 0.004).abs() < 1e-12,
        "Face-bound GDT [0] must NEVER be overwritten by an unbound template name substring!"
    );

    // 4. Ambiguous multi-dimension face (2 pmi_dimensions on same face_a without entity_id) -> AMBIGUOUS_TARGET, 0 mutation!
    let mut amb_doc = doc.clone();
    for eid in [5001u64, 5002u64] {
        amb_doc.pmi_dimensions.push(HydratedStepDimension {
            step_entity_id: eid,
            kind: StepPmiDimensionKind::Size,
            name: "diameter".into(),
            is_angular: false,
            source_unit_name: "mm".into(),
            nominal_si: Some(34.0),
            lower_tol_si: Some(0.0),
            upper_tol_si: Some(0.010),
            lower_limit_si: None,
            upper_limit_si: None,
            formatted_si: "Ø34.000 +0.010/+0.000 mm".into(),
            target_face_id: Some(face_a),
            tnp_face_key: None,
            target_face_signature: None,
            target_faces: Vec::new(),
            secondary_faces: Vec::new(),
        });
    }
    let amb_spec = ToleranceParameterSpec {
        name: "AmbiguousFaceDim".into(),
        category: ToleranceCategory::PistonGuideClearance,
        unit: "mm".into(),
        current_tol: 0.008,
        candidate_wider_tol: 0.045,
        spec_id: Some("spec:ambig_face".into()),
        provenance: ToleranceSpecProvenance::BoundPmiDimension,
        binding_target: Some(ToleranceBindingTarget {
            part_id: Some(amb_doc.name.clone()),
            face_id: Some(face_a),
            ..Default::default()
        }),
        ..Default::default()
    };
    let amb_scan = run_assembly_tolerance_scan("Ambig", &ScanLoadCase::default(), &[amb_spec], 64);
    let amb_plan = plan_tolerance_optimizations(&amb_doc, &amb_scan);
    assert!(amb_plan.proposed_changes.is_empty());
    assert!(amb_plan
        .blocked_ambiguous_items
        .iter()
        .any(|b| b.code == "AMBIGUOUS_TARGET"));

    // 5. Historic dim-only without bound target protection: applied=false, 0 mutation!
    let mut dim_only_scan = template_scan;
    dim_only_scan.items.retain(|it| {
        matches!(
            it.category,
            ToleranceCategory::PistonGuideClearance
                | ToleranceCategory::SegmentWallThickness
                | ToleranceCategory::ElastomerSlotWidth
        )
    });
    let mut clean_doc = PartDocument::sample_hainbuch_flange();
    let clean_before = serde_json::to_string(&clean_doc).expect("json");
    let dim_res = apply_tolerance_optimizations(
        &mut clean_doc,
        &dim_only_scan,
        6000.0,
        BalancingAxis::Y,
        Iso1940Grade::G2_5,
    )
    .expect("dim-only no-op");
    assert!(!dim_res.applied);
    assert_eq!(
        serde_json::to_string(&clean_doc).expect("json"),
        clean_before
    );
}

// ============================================================================
// FINDING 3 TESTS — SOLVER PROBES (NEGATIVE + POSITIVE) & DN110 TET10 AUDIT
// ============================================================================

#[test]
fn finding3_gmsh_and_calculix_negative_fixtures_all_rejected_as_located_not_runnable() {
    let tmp = make_temp_dir("solver_neg");

    let write_fixture = |name: &str, bytes: &[u8], executable: bool| -> PathBuf {
        let p = tmp.join(name);
        std::fs::write(&p, bytes).expect("write fixture");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = if executable { 0o755 } else { 0o644 };
            std::fs::set_permissions(&p, std::fs::Permissions::from_mode(mode))
                .expect("set permissions");
        }
        p
    };

    let missing = tmp.join("does_not_exist");
    assert_eq!(
        probe_gmsh_binary_at(&missing, Duration::from_secs(2)),
        SolverProbeStatus::NotFound
    );
    assert_eq!(
        probe_calculix_binary_at(&missing, Duration::from_secs(2)),
        SolverProbeStatus::NotFound
    );

    // 1. noexec (0o644) even with valid version output
    let noexec_gmsh = write_fixture("noexec_gmsh", b"#!/bin/sh\necho 4.15.2\n", false);
    let noexec_ccx = write_fixture(
        "noexec_ccx",
        b"#!/bin/sh\necho 'This is Version 2.23'\nexit 201\n",
        false,
    );
    assert!(matches!(
        probe_gmsh_binary_at(&noexec_gmsh, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));
    assert!(matches!(
        probe_calculix_binary_at(&noexec_ccx, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));

    // 2. Empty / fake stub script (exit 0 without version)
    let stub0 = write_fixture("stub_exit0", b"#!/bin/sh\nexit 0\n", true);
    assert!(matches!(
        probe_gmsh_binary_at(&stub0, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));
    assert!(matches!(
        probe_calculix_binary_at(&stub0, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));

    // 3. CalculiX exit 201 stub WITHOUT authentic version banner
    let stub201 = write_fixture("stub_exit201", b"#!/bin/sh\nexit 201\n", true);
    assert!(matches!(
        probe_calculix_binary_at(&stub201, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));

    // 4. Version impostor (exit 0 / exit 201 with fake/corrupted version text)
    let impostor0 = write_fixture(
        "impostor0",
        b"#!/bin/sh\necho 'fake solver 9.9'\nexit 0\n",
        true,
    );
    let impostor201 = write_fixture(
        "impostor201",
        b"#!/bin/sh\necho 'fake 2.23'\nexit 201\n",
        true,
    );
    let corrupt_ver = write_fixture(
        "corrupt_ver",
        b"#!/bin/sh\necho 'This is Version abc'\nexit 201\n",
        true,
    );
    assert!(matches!(
        probe_gmsh_binary_at(&impostor0, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));
    assert!(matches!(
        probe_calculix_binary_at(&impostor0, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));
    assert!(matches!(
        probe_calculix_binary_at(&impostor201, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));
    assert!(matches!(
        probe_calculix_binary_at(&corrupt_ver, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));

    // 5. Too-old incompatible versions (Gmsh 3.0.6, CalculiX 2.10)
    let old_gmsh = write_fixture("old_gmsh", b"#!/bin/sh\necho '3.0.6'\nexit 0\n", true);
    let old_ccx = write_fixture(
        "old_ccx",
        b"#!/bin/sh\necho 'This is Version 2.10'\nexit 201\n",
        true,
    );
    assert!(matches!(
        probe_gmsh_binary_at(&old_gmsh, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));
    assert!(matches!(
        probe_calculix_binary_at(&old_ccx, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));

    // 6. Corrupt / wrong-architecture binary (Exec format error)
    let corrupt_bin = write_fixture(
        "corrupt_elf_macho",
        b"\x7fELF\x02\x01\x01\x00CORRUPT_WRONG_ARCH_BINARY_HEADER",
        true,
    );
    assert!(matches!(
        probe_gmsh_binary_at(&corrupt_bin, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));
    assert!(matches!(
        probe_calculix_binary_at(&corrupt_bin, Duration::from_secs(2)),
        SolverProbeStatus::LocatedNotRunnable { .. }
    ));

    // 7. Timeout script (`sleep 30`) MUST fail fast with short probe timeout!
    let hang_script = write_fixture("hang_sleep", b"#!/bin/sh\nsleep 30\n", true);
    let t0 = Instant::now();
    let gmsh_hang = probe_gmsh_binary_at(&hang_script, Duration::from_millis(300));
    let dt_gmsh = t0.elapsed();
    assert!(
        matches!(gmsh_hang, SolverProbeStatus::LocatedNotRunnable { .. }),
        "Hanging Gmsh fixture must be LocatedNotRunnable, got {gmsh_hang:?}"
    );
    assert!(
        dt_gmsh < Duration::from_secs(3),
        "Hanging Gmsh probe must time out quickly, took {dt_gmsh:?}"
    );

    let t1 = Instant::now();
    let ccx_hang = probe_calculix_binary_at(&hang_script, Duration::from_millis(300));
    let dt_ccx = t1.elapsed();
    assert!(
        matches!(ccx_hang, SolverProbeStatus::LocatedNotRunnable { .. }),
        "Hanging CCX fixture must be LocatedNotRunnable, got {ccx_hang:?}"
    );
    assert!(
        dt_ccx < Duration::from_secs(3),
        "Hanging CCX probe must time out quickly, took {dt_ccx:?}"
    );

    // 8. Env override fail-closed + automatic fingerprint cache invalidation on chmod/edit
    {
        let _lock = ENV_MUTEX.lock().unwrap_or_else(|e| e.into_inner());
        let mutable_gmsh = write_fixture("mutable_gmsh", b"#!/bin/sh\necho '4.13.1'\n", false);
        let _g_guard = EnvRestoreGuard::set("GMSH_BIN", &mutable_gmsh, true, false);
        let rep_noexec = probe_gmsh_solver();
        assert!(matches!(
            rep_noexec.status,
            SolverProbeStatus::LocatedNotRunnable { .. }
        ));
        assert!(find_gmsh_binary().is_none());

        // Now flip to valid executable + modify content (mtime/size change) -> cache MUST auto-invalidate!
        std::thread::sleep(Duration::from_millis(20));
        std::fs::write(&mutable_gmsh, b"#!/bin/sh\n# upgraded\necho '4.14.0'\n").expect("rewrite");
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            std::fs::set_permissions(&mutable_gmsh, std::fs::Permissions::from_mode(0o755))
                .expect("chmod +x");
        }
        let rep_after = probe_gmsh_solver();
        assert!(
            matches!(
                rep_after.status,
                SolverProbeStatus::RunnableVersionCompatible {
                    version_major: 4,
                    version_minor: 14,
                    ..
                }
            ),
            "Fingerprint cache must auto-invalidate on file change, got {:?}",
            rep_after.status
        );
        assert_eq!(find_gmsh_binary().as_deref(), Some(mutable_gmsh.as_path()));

        // Same for CalculiX env override & refresh
        let _c_guard = EnvRestoreGuard::set("HAINBUCH_CCX_BIN", &stub201, false, true);
        let ccx_rep = probe_calculix_solver();
        assert!(matches!(
            ccx_rep.status,
            SolverProbeStatus::LocatedNotRunnable { .. }
        ));
        assert!(find_calculix_binary().is_none());
    }

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn finding3_real_installed_gmsh_and_calculix_pass_runnable_and_minimal_execution() {
    let _lock = ENV_MUTEX.lock().unwrap_or_else(|e| e.into_inner());

    // 1. Real installed Gmsh passes RunnableVersionCompatible AND VerifiedMinimalExecution!
    let gmsh_rep = refresh_gmsh_probe();
    let gmsh_path = gmsh_rep
        .executable_path()
        .expect("Host must have real runnable Gmsh installed")
        .to_path_buf();
    assert!(matches!(
        gmsh_rep.status,
        SolverProbeStatus::RunnableVersionCompatible {
            version_major,
            ..
        } if version_major >= 4
    ));
    let gmsh_min = verify_gmsh_minimal_mesh(&gmsh_path, Duration::from_secs(15));
    assert!(
        matches!(gmsh_min, SolverProbeStatus::VerifiedMinimalExecution { .. }),
        "Real Gmsh must pass minimal box mesh execution, got {gmsh_min:?}"
    );

    // 2. Real installed CalculiX passes RunnableVersionCompatible (exit 201 / 0 + authentic banner)
    //    AND VerifiedMinimalExecution (real 1-element C3D4 solve)!
    let ccx_rep = refresh_calculix_probe();
    let ccx_path = ccx_rep
        .executable_path()
        .expect("Host must have real runnable CalculiX (ccx) installed")
        .to_path_buf();
    assert!(matches!(
        ccx_rep.status,
        SolverProbeStatus::RunnableVersionCompatible {
            version_major: 2,
            version_minor,
            ..
        } if version_minor >= 15
    ));
    let ccx_min = verify_calculix_minimal_solve(&ccx_path, Duration::from_secs(15));
    assert!(
        matches!(ccx_min, SolverProbeStatus::VerifiedMinimalExecution { .. }),
        "Real CalculiX must pass minimal 1-element C3D4 solve, got {ccx_min:?}"
    );
}

#[test]
fn finding3_dn110_flansch_h_18_to_20_tet10_and_structured_meshing_diagnostics() {
    let _lock = ENV_MUTEX.lock().unwrap_or_else(|e| e.into_inner());
    let repo_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("..")
        .join("..");
    let example_path = repo_root.join("examples").join("spannflansch_dn110.hcad");

    // 1. DN110 example flange at Flansch_H = 18 mm -> 20 mm passes ConformalTet10Gmsh with 0 inverted elements
    let mut doc = PartDocument::load_from_file(&example_path).expect("load DN110 example");
    for flansch_h in ["18", "20"] {
        doc.set_parameter("Flansch_H", flansch_h, "mm", "Flanschhoehe");
        let rebuild = doc.rebuild(0.25);
        let solid = rebuild.solid.as_ref().expect("solid");
        let cfg = FemConfig {
            grid_resolution: 8,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            ..FemConfig::default()
        };
        let fem = run_fem_analysis(solid, &rebuild.mesh, &rebuild.mass_props, &cfg);
        assert_eq!(
            fem.status,
            FemStatus::Valid,
            "DN110 example Flansch_H={flansch_h} Tet10 failed: {:?}",
            fem.errors
        );
        assert!(fem.converged);
        assert!(fem.num_elements > 1000);
        assert!(fem.max_von_mises_mpa.is_finite() && fem.max_von_mises_mpa > 0.0);
    }

    // 2. sample_hainbuch_flange (all-edges R1.0 fillet) at Flansch_H = 18 -> 20 mm also passes strict Tet10
    let mut sample = PartDocument::sample_hainbuch_flange();
    for flansch_h in ["18", "20"] {
        sample.set_parameter("Flansch_H", flansch_h, "mm", "Flanschhoehe");
        let rebuild = sample.rebuild(0.25);
        let solid = rebuild.solid.as_ref().expect("solid");
        let cfg = FemConfig {
            grid_resolution: 6,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            ..FemConfig::default()
        };
        let fem = run_fem_analysis(solid, &rebuild.mesh, &rebuild.mass_props, &cfg);
        assert_eq!(
            fem.status,
            FemStatus::Valid,
            "DN110 sample_hainbuch_flange Flansch_H={flansch_h} Tet10 failed: {:?}",
            fem.errors
        );
        assert!(fem.converged);
        assert!(fem.num_elements > 1000);
    }

    // 3. Broken GMSH_BIN -> MeshingFailed MUST emit structured LocatedNotRunnable diagnostic (never opaque!)
    let tmp = make_temp_dir("fem_bad_gmsh");
    let bad_gmsh = tmp.join("bad_gmsh_stub");
    std::fs::write(&bad_gmsh, b"#!/bin/sh\necho 'impostor'\nexit 0\n").expect("write stub");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&bad_gmsh, std::fs::Permissions::from_mode(0o755))
            .expect("chmod +x");
    }
    {
        let _guard = EnvRestoreGuard::set("GMSH_BIN", &bad_gmsh, true, false);
        let rebuild = doc.rebuild(0.3);
        let solid = rebuild.solid.as_ref().expect("solid");
        let cfg = FemConfig {
            grid_resolution: 6,
            mesher: FemMesherKind::ConformalTet10Gmsh,
            ..FemConfig::default()
        };
        let fem = run_fem_analysis(solid, &rebuild.mesh, &rebuild.mass_props, &cfg);
        assert_eq!(fem.status, FemStatus::MeshingFailed);
        assert!(
            fem.errors
                .iter()
                .any(|e| e.contains("nicht ausfuehrbar/kompatibel") && e.contains("impostor")),
            "MeshingFailed must surface structured LocatedNotRunnable reason, got: {:?}",
            fem.errors
        );
    }
    let _ = std::fs::remove_dir_all(&tmp);
}
