//! Cycle 19C2 Core Per-Leaf Assembly FEM Material Identity (P0 C) &
//! Gmsh Resolution / Tet10 Reliability (D Core) Integrity Lab.
//!
//! ZERO `std::env::set_var` / `remove_var` calls (100% pure path-based probe helpers).

use hainbuch_core::assembly::{AssemblyDocument, ComponentSource};
use hainbuch_core::document::export_step_with_semantic_material;
use hainbuch_core::fem::{
    format_gmsh_meshing_failure_context_from_report, gmsh_version_provenance_note,
    parse_gmsh_version_triplet, probe_gmsh_binary_at, resolve_gmsh_from_candidates,
    resolve_gmsh_solver_report, resolve_gmsh_solver_report_uncached, run_fem_analysis_on_snapshot,
    run_multibody_contact_on_snapshot, run_nbody_assembly_contact_analysis,
    run_nbody_contact_on_snapshot, BoundarySide, FemConfig, FemMesherKind, FemSolveSnapshot,
    FemStatus, GmshResolutionSource, MultiBodyContactFemConfig, MultiBodyContactSnapshot,
    SolverProbeStatus, INTERNAL_INTEGRITY_SEAL_BOUNDARY_NOTE, PREFERRED_VERIFIED_GMSH_VERSION,
};
use hainbuch_core::fem_physics::ContactMode;
use hainbuch_core::job::JobContext;
use hainbuch_core::{
    BasePlane, FeatureKind, MaterialAssignmentStatus, MaterialKind, PartDocument, PlaneRef,
};
use hainbuch_kernel::MeshProvenanceTrust;
use hainbuch_sketch::Sketch2D;
use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

static LAB_TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempDirGuard(PathBuf);

impl TempDirGuard {
    fn new(prefix: &str) -> Self {
        let seq = LAB_TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let dir = std::env::temp_dir().join(format!(
            "hainbuch_c19c2_{prefix}_{}_{}",
            std::process::id(),
            seq
        ));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).expect("create temp lab dir");
        Self(dir)
    }

    fn path(&self) -> &Path {
        &self.0
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn write_fake_script(path: &Path, body: &[u8], executable: bool) {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent).expect("create fake script parent");
    }
    std::fs::write(path, body).expect("write fake script");
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let mode = if executable { 0o755 } else { 0o644 };
        std::fs::set_permissions(path, std::fs::Permissions::from_mode(mode))
            .expect("set permissions");
    }
}

fn make_10mm_cube_doc(name: &str, mat: MaterialKind) -> PartDocument {
    let mut doc = PartDocument::empty(name);
    doc.assign_material_explicit(mat);
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 10.0, 10.0, false);
    let sk_id = doc.push_feature(
        "CubeSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "CubeExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn make_stacked_y_assembly(
    asm_name: &str,
    lower_mat: MaterialKind,
    upper_mat: MaterialKind,
) -> AssemblyDocument {
    let mut asm = AssemblyDocument::empty(asm_name);
    let lower = make_10mm_cube_doc("LowerBlock", lower_mat);
    let upper = make_10mm_cube_doc("UpperBlock", upper_mat);
    asm.add_part_component(
        "LowerBlock",
        "P-LOWER",
        lower,
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.6, 0.65],
    );
    asm.add_part_component(
        "UpperBlock",
        "P-UPPER",
        upper,
        [0.0, 10.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.8, 0.82, 0.86],
    );
    asm
}

fn stacked_y_contact_config(base_mat_unrelated: MaterialKind) -> MultiBodyContactFemConfig {
    let base = FemConfig {
        grid_resolution: 4,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -100.0, 0.0],
        material: base_mat_unrelated,
        mesher: FemMesherKind::ConformalTet4Gmsh,
        ..Default::default()
    };
    let mut cfg = MultiBodyContactFemConfig::from_fem_config(
        base,
        ContactMode::Bonded,
        [0.0, 1.0, 0.0],
        2.0,
        0.0,
    );
    cfg.fixed_body_index = 0;
    cfg.loaded_body_index = 1;
    cfg
}

fn require_live_gmsh_or_skip(test_name: &str) -> bool {
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").ok().as_deref() == Some("1");
    let rep = resolve_gmsh_solver_report();
    if !rep.is_runnable() {
        assert!(
            !require_gmsh,
            "{test_name}: HAINBUCH_REQUIRE_GMSH=1 is set, but Gmsh is not runnable: {rep:?}"
        );
        return false;
    }
    true
}

#[test]
fn p0c_stacked_y_authoritative_per_leaf_fingerprints_and_displacement_ordering() {
    if !require_live_gmsh_or_skip(
        "p0c_stacked_y_authoritative_per_leaf_fingerprints_and_displacement_ordering",
    ) {
        return;
    }

    let asm_steel = make_stacked_y_assembly(
        "StackedY_AllSteel",
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::AlloySteel42CrMo4,
    )
    .solve_and_build(0.5);
    let asm_mixed = make_stacked_y_assembly(
        "StackedY_MixedSteelAlu",
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::Aluminum6061,
    )
    .solve_and_build(0.5);
    let asm_swapped = make_stacked_y_assembly(
        "StackedY_MixedAluSteel",
        MaterialKind::Aluminum6061,
        MaterialKind::AlloySteel42CrMo4,
    )
    .solve_and_build(0.5);
    let asm_alu = make_stacked_y_assembly(
        "StackedY_AllAlu",
        MaterialKind::Aluminum6061,
        MaterialKind::Aluminum6061,
    )
    .solve_and_build(0.5);

    // Verify authoritative mass expectations: Steel 7.85 g + Steel 7.85 g = 15.70 g;
    // Mixed = 10.55 g; All-Alu = 5.40 g.
    assert!(asm_steel.all_materials_verified);
    assert!(asm_mixed.all_materials_verified);
    assert!(asm_swapped.all_materials_verified);
    assert!(asm_alu.all_materials_verified);
    assert!(
        (asm_steel.verified_total_mass_grams.expect("steel mass") - 15.70).abs() < 0.05,
        "expected ~15.70 g for All-Steel, got {:?}",
        asm_steel.verified_total_mass_grams
    );
    assert!(
        (asm_mixed.verified_total_mass_grams.expect("mixed mass") - 10.55).abs() < 0.05,
        "expected ~10.55 g for Mixed [Steel, Alu], got {:?}",
        asm_mixed.verified_total_mass_grams
    );
    assert!(
        (asm_alu.verified_total_mass_grams.expect("alu mass") - 5.40).abs() < 0.05,
        "expected ~5.40 g for All-Alu, got {:?}",
        asm_alu.verified_total_mass_grams
    );

    // Capture all 4 snapshots strictly authoritatively (ZERO external material vector!)
    let snap_steel =
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("StackedY", &asm_steel)
            .expect("authoritative capture All-Steel");
    let snap_mixed =
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("StackedY", &asm_mixed)
            .expect("authoritative capture Mixed [Steel, Alu]");
    let snap_swapped =
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("StackedY", &asm_swapped)
            .expect("authoritative capture Mixed [Alu, Steel]");
    let snap_alu =
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("StackedY", &asm_alu)
            .expect("authoritative capture All-Alu");

    // Verify internal cryptographic boundary note is explicit (no external physical validation claim!)
    assert_eq!(
        snap_mixed.integrity_boundary_note(),
        INTERNAL_INTEGRITY_SEAL_BOUNDARY_NOTE
    );
    assert!(
        snap_mixed
            .integrity_boundary_note()
            .contains("does NOT constitute external physical"),
        "boundary note must disclaim external physical validation"
    );

    // Verify per-leaf leaf_id + material_provenance_sha256 + true per-leaf MaterialKind embedded
    let mixed_bindings = snap_mixed.body_bindings();
    assert_eq!(mixed_bindings.len(), 2);
    assert_eq!(mixed_bindings[0].material, MaterialKind::AlloySteel42CrMo4);
    assert_eq!(mixed_bindings[1].material, MaterialKind::Aluminum6061);
    assert_eq!(
        snap_mixed.aggregate_provenance_trust(),
        MeshProvenanceTrust::AuthoritativeCoupled
    );
    for (idx, b) in mixed_bindings.iter().enumerate() {
        assert!(
            b.leaf_id.as_deref().is_some_and(|s| !s.trim().is_empty()),
            "body {idx} must embed stable leaf_id"
        );
        assert!(
            b.material_provenance_sha256
                .as_deref()
                .is_some_and(|s| s.len() == 64),
            "body {idx} must embed 64-hex material_provenance_sha256"
        );
    }
    assert_ne!(mixed_bindings[0].leaf_id, mixed_bindings[1].leaf_id);

    // All 4 material combinations MUST yield 4 strictly distinct canonical material & model fingerprints!
    let mat_hashes: HashSet<&str> = [
        snap_steel.composite_material_sha256(),
        snap_mixed.composite_material_sha256(),
        snap_swapped.composite_material_sha256(),
        snap_alu.composite_material_sha256(),
    ]
    .into_iter()
    .collect();
    assert_eq!(
        mat_hashes.len(),
        4,
        "All-Steel, Mixed [Steel,Alu], Swapped [Alu,Steel], and All-Alu MUST produce 4 distinct composite_material_sha256 digests"
    );
    let model_hashes: HashSet<&str> = [
        snap_steel.composite_model_hash(),
        snap_mixed.composite_model_hash(),
        snap_swapped.composite_model_hash(),
        snap_alu.composite_model_hash(),
    ]
    .into_iter()
    .collect();
    assert_eq!(
        model_hashes.len(),
        4,
        "All 4 material combinations MUST produce 4 distinct composite_model_hash digests"
    );

    // Solve all 3 with an UNRELATED config.base.material (TitaniumTi6Al4V) to prove zero
    // config.material leakage into per-leaf assembly FEM solves!
    let cfg = stacked_y_contact_config(MaterialKind::TitaniumTi6Al4V);
    let ctx = JobContext::new();

    let res_steel =
        run_nbody_contact_on_snapshot(&snap_steel, &cfg, &ctx).expect("solve All-Steel");
    let res_mixed =
        run_nbody_contact_on_snapshot(&snap_mixed, &cfg, &ctx).expect("solve Mixed [Steel, Alu]");
    let res_alu = run_nbody_contact_on_snapshot(&snap_alu, &cfg, &ctx).expect("solve All-Alu");

    for (label, snap, res) in [
        ("All-Steel", &snap_steel, &res_steel),
        ("Mixed", &snap_mixed, &res_mixed),
        ("All-Alu", &snap_alu, &res_alu),
    ] {
        assert!(res.converged, "{label} contact FEM must converge");
        assert!(res.verify_integrity(), "{label} integrity seal must verify");
        assert!(
            res.verify_model_binding(snap, &cfg).is_ok(),
            "{label} model binding must verify against its own snapshot"
        );
        assert!(
            res.verify_numerical_invariants().is_ok(),
            "{label} numerical invariants must verify: {:?}",
            res.verify_numerical_invariants()
        );
    }

    // Physical stiffness ordering under identical 100 N compression:
    // E_steel (210 GPa) > E_mixed_series > E_alu (69 GPa) => disp(All-Steel) < disp(Mixed) < disp(All-Alu)!
    assert!(
        res_steel.max_displacement_mm > 0.0
            && res_steel.max_displacement_mm < res_mixed.max_displacement_mm
            && res_mixed.max_displacement_mm < res_alu.max_displacement_mm,
        "Expected strict physical ordering disp(All-Steel) < disp(Mixed) < disp(All-Alu), got steel={:.6e}, mixed={:.6e}, alu={:.6e} mm",
        res_steel.max_displacement_mm,
        res_mixed.max_displacement_mm,
        res_alu.max_displacement_mm
    );
    // Cross-binding Mixed result against All-Alu, All-Steel, or Swapped [Alu, Steel] MUST fail closed!
    assert!(res_mixed.verify_model_binding(&snap_alu, &cfg).is_err());
    assert!(res_mixed.verify_model_binding(&snap_steel, &cfg).is_err());
    assert!(res_mixed.verify_model_binding(&snap_swapped, &cfg).is_err());
}

#[test]
fn p0c_fail_closed_rejects_swapped_short_plain_step_legacy_hcad_and_drifted_step() {
    let tmp = TempDirGuard::new("p0c_fail_closed");

    // 1. Mixed [Steel, Alu] assembly: same-length swapped [Alu, Steel], wrong [Alu, Alu]/[Steel, Steel],
    //    and short vectors (len=0, len=1) MUST be rejected fail-closed by BOTH capture_from_assembly
    //    AND run_nbody_assembly_contact_analysis!
    let asm_mixed = make_stacked_y_assembly(
        "MixedFailClosed",
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::Aluminum6061,
    )
    .solve_and_build(0.5);

    let err_swapped = MultiBodyContactSnapshot::capture_from_assembly(
        "MixedFailClosed",
        &asm_mixed,
        &[MaterialKind::Aluminum6061, MaterialKind::AlloySteel42CrMo4],
    )
    .err()
    .expect("same-length swapped [Alu, Steel] MUST be rejected fail-closed on [Steel, Alu]");
    assert!(
        err_swapped.contains("Werkstoff-Mismatch"),
        "expected Werkstoff-Mismatch diagnostic, got: {err_swapped}"
    );
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly(
            "MixedFailClosed",
            &asm_mixed,
            &[MaterialKind::Aluminum6061, MaterialKind::Aluminum6061],
        )
        .is_err(),
        "wrong [Alu, Alu] MUST be rejected fail-closed on [Steel, Alu]"
    );
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly(
            "MixedFailClosed",
            &asm_mixed,
            &[
                MaterialKind::AlloySteel42CrMo4,
                MaterialKind::AlloySteel42CrMo4
            ],
        )
        .is_err(),
        "wrong [Steel, Steel] MUST be rejected fail-closed on [Steel, Alu]"
    );
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly(
            "MixedFailClosed",
            &asm_mixed,
            &[MaterialKind::AlloySteel42CrMo4],
        )
        .is_err(),
        "short material vector (len=1) MUST be rejected fail-closed"
    );

    // Matching authoritative materials passed to capture_from_assembly succeeds identically!
    let snap_matched = MultiBodyContactSnapshot::capture_from_assembly(
        "MixedFailClosed",
        &asm_mixed,
        &[MaterialKind::AlloySteel42CrMo4, MaterialKind::Aluminum6061],
    )
    .expect("exact matching [Steel, Alu] must pass capture_from_assembly");
    let snap_auth = MultiBodyContactSnapshot::capture_from_assembly_authoritative(
        "MixedFailClosed",
        &asm_mixed,
    )
    .expect("authoritative capture must succeed");
    assert_eq!(
        snap_matched.composite_material_sha256(),
        snap_auth.composite_material_sha256()
    );

    // run_nbody_assembly_contact_analysis MUST reject short vector (len=1, len=0) AND swapped [Alu, Steel]
    // with ZERO silent config.material fallback!
    let fem_cfg = FemConfig {
        grid_resolution: 4,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [0.0, -100.0, 0.0],
        material: MaterialKind::AlloySteel42CrMo4,
        mesher: FemMesherKind::ConformalTet4Gmsh,
        ..Default::default()
    };
    assert!(
        run_nbody_assembly_contact_analysis(
            &asm_mixed,
            &[MaterialKind::AlloySteel42CrMo4],
            0,
            1,
            &fem_cfg,
            ContactMode::Bonded,
            2.0,
            0.0,
        )
        .is_err(),
        "run_nbody_assembly_contact_analysis must reject short vector (len=1) instead of falling back to config.material"
    );
    assert!(
        run_nbody_assembly_contact_analysis(
            &asm_mixed,
            &[],
            0,
            1,
            &fem_cfg,
            ContactMode::Bonded,
            2.0,
            0.0,
        )
        .is_err(),
        "run_nbody_assembly_contact_analysis must reject empty vector"
    );
    assert!(
        run_nbody_assembly_contact_analysis(
            &asm_mixed,
            &[MaterialKind::Aluminum6061, MaterialKind::AlloySteel42CrMo4],
            0,
            1,
            &fem_cfg,
            ContactMode::Bonded,
            2.0,
            0.0,
        )
        .is_err(),
        "run_nbody_assembly_contact_analysis must reject swapped [Alu, Steel] on [Steel, Alu]"
    );

    // 2. Unknown / unassigned plain STEP component -> ALL capture & contact entry points MUST fail closed!
    let alu_cube = make_10mm_cube_doc("AluCubeSrc", MaterialKind::Aluminum6061);
    let alu_build = alu_cube.rebuild(0.5);
    let alu_solid = alu_build.solid.as_ref().expect("alu cube solid");
    let plain_step_path = tmp.path().join("plain_cube.step");
    alu_solid
        .export_step(&plain_step_path)
        .expect("export plain STEP");

    let mut asm_plain_step = AssemblyDocument::empty("PlainStepAsm");
    asm_plain_step.add_part_component(
        "LowerSteel",
        "P-1",
        make_10mm_cube_doc("LowerSteel", MaterialKind::AlloySteel42CrMo4),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.6, 0.6],
    );
    asm_plain_step.add_step_component(
        "PlainStepUpper",
        "P-2",
        plain_step_path.clone(),
        [0.0, 10.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.8, 0.8, 0.8],
    );
    let out_plain_step = asm_plain_step.solve_and_build(0.5);
    assert!(!out_plain_step.all_materials_verified);
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly_authoritative(
            "PlainStepAsm",
            &out_plain_step
        )
        .is_err(),
        "plain unassigned STEP component MUST be rejected by capture_from_assembly_authoritative"
    );
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly(
            "PlainStepAsm",
            &out_plain_step,
            &[MaterialKind::AlloySteel42CrMo4, MaterialKind::Aluminum6061],
        )
        .is_err(),
        "plain unassigned STEP component MUST be rejected by capture_from_assembly"
    );
    assert!(
        MultiBodyContactSnapshot::capture_pair_from_assembly(
            "PlainStepPair",
            &out_plain_step,
            0,
            1
        )
        .is_err(),
        "plain unassigned STEP component MUST be rejected by capture_pair_from_assembly"
    );
    assert!(
        run_nbody_assembly_contact_analysis(
            &out_plain_step,
            &[MaterialKind::AlloySteel42CrMo4, MaterialKind::Aluminum6061],
            0,
            1,
            &fem_cfg,
            ContactMode::Bonded,
            2.0,
            0.0,
        )
        .is_err(),
        "plain unassigned STEP component MUST be rejected by run_nbody_assembly_contact_analysis"
    );

    // 3. Pre-19B4 legacy .hcad neutral-import component (missing material_status) -> MUST fail closed!
    let (imported_plain_doc, _) =
        PartDocument::import_from_cad_file(&plain_step_path, 0.5).expect("import plain STEP");
    let mut legacy_val = serde_json::to_value(&imported_plain_doc).expect("serialize imported doc");
    if let Some(obj) = legacy_val.as_object_mut() {
        obj.remove("material_status");
        obj.remove("material_provenance");
    }
    let legacy_json = serde_json::to_string(&legacy_val).expect("legacy json");
    let legacy_doc =
        PartDocument::from_json_str(&legacy_json).expect("deserialize legacy pre-19B4 .hcad");
    assert!(
        legacy_doc.is_legacy_unbound_neutral_import() || !legacy_doc.has_verified_material(),
        "legacy pre-19B4 neutral import must be detected as unverified"
    );
    let mut asm_legacy = AssemblyDocument::empty("LegacyHcadAsm");
    asm_legacy.add_part_component(
        "LowerSteel",
        "P-1",
        make_10mm_cube_doc("LowerSteel", MaterialKind::AlloySteel42CrMo4),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.6, 0.6],
    );
    asm_legacy.add_part_component(
        "LegacyUpper",
        "P-2",
        legacy_doc,
        [0.0, 10.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.8, 0.8, 0.8],
    );
    let out_legacy = asm_legacy.solve_and_build(0.5);
    assert!(!out_legacy.all_materials_verified);
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("LegacyHcadAsm", &out_legacy)
            .is_err(),
        "legacy pre-19B4 .hcad component MUST be rejected fail-closed"
    );
    assert!(
        MultiBodyContactSnapshot::capture_pair_from_assembly("LegacyPair", &out_legacy, 0, 1)
            .is_err(),
        "legacy pre-19B4 .hcad component MUST be rejected by capture_pair_from_assembly"
    );

    // 4. Drifted linked STEP component -> MUST fail closed!
    let linked_step_path = tmp.path().join("linked_cube.step");
    export_step_with_semantic_material(&alu_cube, alu_solid, &linked_step_path)
        .expect("export semantic Alu STEP");
    let (linked_doc, _) =
        PartDocument::import_from_cad_file(&linked_step_path, 0.5).expect("import semantic STEP");
    assert!(linked_doc.has_verified_material());

    // Overwrite linked STEP on disk with a different material (Steel semantic STEP) -> DRIFT!
    let steel_cube = make_10mm_cube_doc("SteelCubeSrc", MaterialKind::AlloySteel42CrMo4);
    let steel_build = steel_cube.rebuild(0.5);
    let steel_solid = steel_build.solid.as_ref().expect("steel cube solid");
    export_step_with_semantic_material(&steel_cube, steel_solid, &linked_step_path)
        .expect("overwrite linked STEP with Steel");

    let mut asm_drifted = AssemblyDocument::empty("DriftedStepAsm");
    asm_drifted.add_part_component(
        "LowerSteel",
        "P-1",
        make_10mm_cube_doc("LowerSteel", MaterialKind::AlloySteel42CrMo4),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.6, 0.6],
    );
    asm_drifted.add_part_component(
        "DriftedLinkedUpper",
        "P-2",
        linked_doc,
        [0.0, 10.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.8, 0.8, 0.8],
    );
    let out_drifted = asm_drifted.solve_and_build(0.5);
    assert!(!out_drifted.all_materials_verified);
    assert!(
        out_drifted
            .component_parts
            .iter()
            .any(|p| p.source_drift_detected),
        "drifted linked STEP component must flag source_drift_detected"
    );
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly_authoritative(
            "DriftedStepAsm",
            &out_drifted
        )
        .is_err(),
        "drifted linked STEP component MUST be rejected by capture_from_assembly_authoritative"
    );
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly(
            "DriftedStepAsm",
            &out_drifted,
            &[MaterialKind::AlloySteel42CrMo4, MaterialKind::Aluminum6061],
        )
        .is_err(),
        "drifted linked STEP component MUST be rejected by capture_from_assembly"
    );
    assert!(
        MultiBodyContactSnapshot::capture_pair_from_assembly("DriftedPair", &out_drifted, 0, 1)
            .is_err(),
        "drifted linked STEP component MUST be rejected by capture_pair_from_assembly"
    );
    assert!(
        run_nbody_assembly_contact_analysis(
            &out_drifted,
            &[MaterialKind::AlloySteel42CrMo4, MaterialKind::Aluminum6061],
            0,
            1,
            &fem_cfg,
            ContactMode::Bonded,
            2.0,
            0.0,
        )
        .is_err(),
        "drifted linked STEP component MUST be rejected by run_nbody_assembly_contact_analysis"
    );

    // 5. POSITIVE control: direct semantic Aluminum6061 STEP component + native Steel lower block
    //    MUST succeed authoritatively with exact [Steel, Alu] and reject mismatched [Steel, Steel]!
    let sem_alu_step = tmp.path().join("semantic_alu_cube.step");
    export_step_with_semantic_material(&alu_cube, alu_solid, &sem_alu_step)
        .expect("export semantic Alu STEP control");
    let mut asm_sem_step = AssemblyDocument::empty("SemanticAluStepAsm");
    asm_sem_step.add_part_component(
        "LowerSteel",
        "P-1",
        make_10mm_cube_doc("LowerSteel", MaterialKind::AlloySteel42CrMo4),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.6, 0.6],
    );
    asm_sem_step.add_step_component(
        "SemanticAluUpper",
        "P-2",
        sem_alu_step,
        [0.0, 10.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.8, 0.8, 0.8],
    );
    let out_sem_step = asm_sem_step.solve_and_build(0.5);
    assert!(
        out_sem_step.all_materials_verified,
        "direct semantic Alu STEP + native Steel assembly must be verified: {:?}",
        out_sem_step.unverified_material_components
    );
    let snap_sem = MultiBodyContactSnapshot::capture_from_assembly_authoritative(
        "SemanticAluStepAsm",
        &out_sem_step,
    )
    .expect("authoritative capture of semantic Alu STEP assembly must succeed");
    let b_sem = snap_sem.body_bindings();
    assert_eq!(b_sem.len(), 2);
    assert_eq!(b_sem[0].material, MaterialKind::AlloySteel42CrMo4);
    assert_eq!(b_sem[1].material, MaterialKind::Aluminum6061);
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly(
            "SemanticAluStepAsm",
            &out_sem_step,
            &[
                MaterialKind::AlloySteel42CrMo4,
                MaterialKind::AlloySteel42CrMo4,
            ],
        )
        .is_err(),
        "passing [Steel, Steel] on [Steel, Semantic-Alu-STEP] assembly MUST fail closed"
    );
}

#[test]
fn p0c_capture_pair_from_assembly_uses_true_per_leaf_materials_never_hardcoded_steel() {
    if !require_live_gmsh_or_skip(
        "p0c_capture_pair_from_assembly_uses_true_per_leaf_materials_never_hardcoded_steel",
    ) {
        return;
    }

    let asm_steel = make_stacked_y_assembly(
        "PairSteel",
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::AlloySteel42CrMo4,
    )
    .solve_and_build(0.5);
    let asm_mixed = make_stacked_y_assembly(
        "PairMixed",
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::Aluminum6061,
    )
    .solve_and_build(0.5);
    let asm_alu = make_stacked_y_assembly(
        "PairAlu",
        MaterialKind::Aluminum6061,
        MaterialKind::Aluminum6061,
    )
    .solve_and_build(0.5);

    // Invalid pair indices MUST fail closed
    assert!(
        MultiBodyContactSnapshot::capture_pair_from_assembly("SameIdx", &asm_mixed, 0, 0).is_err()
    );
    assert!(
        MultiBodyContactSnapshot::capture_pair_from_assembly("OobIdx", &asm_mixed, 0, 5).is_err()
    );

    let pair_steel = MultiBodyContactSnapshot::capture_pair_from_assembly("Pair", &asm_steel, 0, 1)
        .expect("capture steel pair");
    let pair_mixed = MultiBodyContactSnapshot::capture_pair_from_assembly("Pair", &asm_mixed, 0, 1)
        .expect("capture mixed pair");
    let pair_alu = MultiBodyContactSnapshot::capture_pair_from_assembly("Pair", &asm_alu, 0, 1)
        .expect("capture alu pair");

    let b_mixed = pair_mixed.body_bindings();
    assert_eq!(b_mixed.len(), 2);
    assert_eq!(b_mixed[0].material, MaterialKind::AlloySteel42CrMo4);
    assert_eq!(b_mixed[1].material, MaterialKind::Aluminum6061);
    assert!(b_mixed[0].leaf_id.is_some() && b_mixed[1].leaf_id.is_some());
    assert!(
        b_mixed[0].material_provenance_sha256.is_some()
            && b_mixed[1].material_provenance_sha256.is_some()
    );
    assert_ne!(
        pair_mixed.composite_material_sha256(),
        pair_steel.composite_material_sha256()
    );
    assert_ne!(
        pair_mixed.composite_material_sha256(),
        pair_alu.composite_material_sha256()
    );

    let cfg = stacked_y_contact_config(MaterialKind::AlloySteel42CrMo4);
    let ctx = JobContext::new();
    let res_steel =
        run_multibody_contact_on_snapshot(&pair_steel, &cfg, &ctx).expect("2-body steel solve");
    let res_mixed =
        run_multibody_contact_on_snapshot(&pair_mixed, &cfg, &ctx).expect("2-body mixed solve");
    let res_alu =
        run_multibody_contact_on_snapshot(&pair_alu, &cfg, &ctx).expect("2-body alu solve");

    assert!(res_mixed.converged);
    assert!(res_mixed.verify_integrity());
    assert!(res_mixed.verify_model_binding(&pair_mixed, &cfg).is_ok());
    assert!(res_mixed.verify_model_binding(&pair_steel, &cfg).is_err());
    assert!(
        res_steel.max_displacement_mm < res_mixed.max_displacement_mm
            && res_mixed.max_displacement_mm < res_alu.max_displacement_mm,
        "2-body pair capture must preserve true per-leaf stiffness ordering: steel={:.6e}, mixed={:.6e}, alu={:.6e}",
        res_steel.max_displacement_mm,
        res_mixed.max_displacement_mm,
        res_alu.max_displacement_mm
    );
}

#[test]
fn d_core_live_gmsh_resolution_report_and_non_monotonic_provenance() {
    let require_gmsh = std::env::var("HAINBUCH_REQUIRE_GMSH").ok().as_deref() == Some("1");
    let cached_rep = resolve_gmsh_solver_report();
    let fresh_rep = resolve_gmsh_solver_report_uncached();

    assert_eq!(cached_rep.min_declared_version, "4.8");
    assert_eq!(
        cached_rep.preferred_verified_version,
        PREFERRED_VERIFIED_GMSH_VERSION
    );
    assert_eq!(cached_rep.preferred_verified_version, "4.15.2");
    assert_eq!(cached_rep.resolved_path, fresh_rep.resolved_path);
    assert_eq!(cached_rep.source, fresh_rep.source);
    assert_eq!(cached_rep.version_string, fresh_rep.version_string);
    assert_eq!(cached_rep.version_major, fresh_rep.version_major);
    assert_eq!(cached_rep.version_minor, fresh_rep.version_minor);
    assert_eq!(cached_rep.version_patch, fresh_rep.version_patch);

    if !cached_rep.is_runnable() {
        assert!(
            !require_gmsh,
            "HAINBUCH_REQUIRE_GMSH=1 is set, but resolve_gmsh_solver_report() did not resolve runnable Gmsh: {:?}",
            cached_rep
        );
        return;
    }

    let resolved = cached_rep
        .resolved_path
        .as_ref()
        .expect("runnable report must carry resolved_path");
    assert!(resolved.is_file(), "resolved Gmsh path must exist on disk");
    let source = cached_rep
        .source
        .expect("runnable report must carry GmshResolutionSource");
    let ver = cached_rep
        .version_string
        .as_deref()
        .expect("runnable report must carry exact version_string");
    let maj = cached_rep.version_major.expect("major");
    let min = cached_rep.version_minor.expect("minor");
    assert!(
        (maj, min) >= (4, 8),
        "resolved Gmsh version ({maj}.{min}) must satisfy 4.8 CLI floor"
    );
    assert!(
        !cached_rep.candidates_checked.is_empty(),
        "candidates_checked must record checked candidates"
    );
    assert!(
        cached_rep
            .candidates_checked
            .iter()
            .any(|c| c.runnable && c.path == *resolved && c.source == source),
        "winning candidate must appear in candidates_checked"
    );
    assert!(
        cached_rep.diagnostic.contains(ver) && cached_rep.diagnostic.contains(source.as_str()),
        "diagnostic must surface exact version & source: {}",
        cached_rep.diagnostic
    );

    // Honest non-monotonic version provenance checks (NEVER claim >= 4.8 guarantees curved Tet10!)
    assert_eq!(
        parse_gmsh_version_triplet("4.15.2-git"),
        Some((4, 15, Some(2)))
    );
    assert_eq!(parse_gmsh_version_triplet("4.13.1"), Some((4, 13, Some(1))));
    assert_eq!(
        parse_gmsh_version_triplet("4.8.4+ds2"),
        Some((4, 8, Some(4)))
    );

    let note_4152 = gmsh_version_provenance_note(Some("4.15.2"), Some(4), Some(15), Some(2));
    assert!(
        note_4152.contains("4.15.2") && note_4152.contains("4.13.1") && note_4152.contains("4.8.4")
    );

    let note_4131 = gmsh_version_provenance_note(Some("4.13.1"), Some(4), Some(13), Some(1));
    assert!(
        note_4131.contains("WARNING")
            && note_4131.contains("4.13.1")
            && note_4131.contains("4.15.2"),
        "4.13.1 provenance note must warn and recommend 4.15.2: {note_4131}"
    );

    let note_484 = gmsh_version_provenance_note(Some("4.8.4"), Some(4), Some(8), Some(4));
    assert!(
        note_484.contains("UNTESTED") && note_484.contains("4.15.2"),
        "4.8.4 provenance note must mark Jammy 4.8.4 untested: {note_484}"
    );
}

#[test]
fn d_core_broken_bundled_and_override_gmsh_fail_closed_honestly_without_env_mutation() {
    let tmp = TempDirGuard::new("gmsh_probe_diag");
    let timeout = Duration::from_secs(3);

    // 1. Broken non-executable bundled binary in exe-dir/bin
    let noexec_bin = tmp.path().join("exe_dir").join("bin").join("gmsh_noexec");
    write_fake_script(&noexec_bin, b"#!/bin/sh\necho 4.15.2\n", false);
    let st_noexec = probe_gmsh_binary_at(&noexec_bin, timeout);
    assert!(
        matches!(st_noexec, SolverProbeStatus::LocatedNotRunnable { .. }),
        "non-executable bundled gmsh must be LocatedNotRunnable, got: {st_noexec:?}"
    );

    // 2. Broken impostor / failing exit-127 bundled binary in exe-dir/bin
    let broken_bundled = tmp.path().join("exe_dir").join("bin").join("gmsh");
    write_fake_script(
        &broken_bundled,
        b"#!/bin/sh\necho 'error while loading shared libraries: libmissing.so' >&2\nexit 127\n",
        true,
    );
    let st_broken = probe_gmsh_binary_at(&broken_bundled, timeout);
    match &st_broken {
        SolverProbeStatus::LocatedNotRunnable { path, reason } => {
            assert_eq!(path, &broken_bundled);
            assert!(
                reason.contains("exit=127") && reason.contains("libmissing.so"),
                "broken bundled gmsh must surface exact exit code & stderr: {reason}"
            );
        }
        other => panic!("expected LocatedNotRunnable for broken bundled gmsh, got {other:?}"),
    }

    // 3. Pure candidate resolution with ONLY a broken BundledExeDir binary MUST fail closed!
    let rep_broken_only = resolve_gmsh_from_candidates(
        None,
        &[(broken_bundled.clone(), GmshResolutionSource::BundledExeDir)],
        timeout,
    );
    assert!(!rep_broken_only.is_runnable());
    assert!(rep_broken_only.resolved_path.is_none());
    assert!(rep_broken_only.source.is_none());
    assert_eq!(rep_broken_only.candidates_checked.len(), 1);
    assert_eq!(
        rep_broken_only.candidates_checked[0].source,
        GmshResolutionSource::BundledExeDir
    );
    assert!(!rep_broken_only.candidates_checked[0].runnable);
    assert!(
        rep_broken_only.diagnostic.contains("BundledExeDir")
            && rep_broken_only.diagnostic.contains("libmissing.so"),
        "broken-only diagnostic must report exact BundledExeDir probe failure: {}",
        rep_broken_only.diagnostic
    );

    // 4. Broken explicit EnvOverride MUST fail closed (never fall back silently)
    let rep_env_broken = resolve_gmsh_from_candidates(
        Some(broken_bundled.display().to_string()),
        &[(broken_bundled.clone(), GmshResolutionSource::EnvOverride)],
        timeout,
    );
    assert!(!rep_env_broken.is_runnable());
    assert!(rep_env_broken.resolved_path.is_none());
    assert!(rep_env_broken.diagnostic.contains("EnvOverride"));

    // 5. Broken BundledExeDir followed by a working SystemPath candidate MUST NOT assume bundled is runnable,
    //    records exact bundled failure in candidates_checked + diagnostic, and resolves the genuinely runnable binary.
    let fake_4131 = tmp.path().join("sys_bin").join("gmsh_4131_stub");
    write_fake_script(&fake_4131, b"#!/bin/sh\necho 4.13.1\n", true);
    let rep_fallback = resolve_gmsh_from_candidates(
        None,
        &[
            (broken_bundled.clone(), GmshResolutionSource::BundledExeDir),
            (fake_4131.clone(), GmshResolutionSource::SystemPath),
        ],
        timeout,
    );
    assert!(rep_fallback.is_runnable());
    assert_eq!(
        rep_fallback.resolved_path.as_deref(),
        Some(fake_4131.as_path())
    );
    assert_eq!(rep_fallback.source, Some(GmshResolutionSource::SystemPath));
    assert_eq!(rep_fallback.version_string.as_deref(), Some("4.13.1"));
    assert_eq!(rep_fallback.version_major, Some(4));
    assert_eq!(rep_fallback.version_minor, Some(13));
    assert_eq!(rep_fallback.version_patch, Some(1));
    assert!(rep_fallback.is_known_problematic_debian_4_13_1());
    assert_eq!(rep_fallback.candidates_checked.len(), 2);
    assert!(!rep_fallback.candidates_checked[0].runnable);
    assert!(rep_fallback.candidates_checked[1].runnable);
    assert!(
        rep_fallback.diagnostic.contains("BundledExeDir")
            && rep_fallback.diagnostic.contains("libmissing.so")
            && rep_fallback.diagnostic.contains("4.15.2"),
        "fallback diagnostic must expose rejected bundled probe AND 4.15.2 guidance: {}",
        rep_fallback.diagnostic
    );

    // 6. Verify MeshingFailed diagnostic formatter includes exact path, source, version, and 4.13.1 -> 4.15.2 hint!
    let fail_ctx = format_gmsh_meshing_failure_context_from_report(&rep_fallback, &fake_4131);
    assert!(
        fail_ctx.contains(&fake_4131.display().to_string())
            && fail_ctx.contains("source=SystemPath")
            && fail_ctx.contains("version=4.13.1")
            && fail_ctx.contains("4.15.2"),
        "MeshingFailed context must surface exact path, source, version, and 4.15.2 upgrade hint: {fail_ctx}"
    );
}

#[test]
fn d_core_dn110_r1_20mm_tet10_strict_bernstein_positive_zero_inversion() {
    if !require_live_gmsh_or_skip(
        "d_core_dn110_r1_20mm_tet10_strict_bernstein_positive_zero_inversion",
    ) {
        return;
    }

    // Exact Desktop/CLI DN110 R1.0 20 mm Tet10 scenario (`sample_hainbuch_flange`, Flansch_H=20, res=6)
    // solved via `run_fem_analysis_on_snapshot` under unchanged Bernstein positivity / 0-inversion gates.
    let mut doc = PartDocument::sample_hainbuch_flange();
    doc.set_parameter("Flansch_H", "20", "mm", "Flanschhoehe");
    let build = doc.rebuild(0.25);
    assert!(
        !build.geometry_stale && build.solid.is_some(),
        "DN110 20 mm rebuild must succeed cleanly"
    );
    let snap = FemSolveSnapshot::capture(&doc, &build).expect("capture DN110 20 mm FEM snapshot");
    let cfg = FemConfig {
        grid_resolution: 6,
        fixed_side: BoundarySide::BottomY,
        load_side: BoundarySide::TopY,
        force_n: [4000.0, -6000.0, 2000.0],
        material: doc.material,
        mesher: FemMesherKind::ConformalTet10Gmsh,
        ..Default::default()
    };
    let res = run_fem_analysis_on_snapshot(&snap, &cfg, &JobContext::new())
        .expect("run_fem_analysis_on_snapshot DN110 20 mm");
    assert_eq!(
        res.status,
        FemStatus::Valid,
        "DN110 20 mm R1.0 Tet10 must pass: {:?}",
        res.errors
    );
    assert!(res.converged);
    assert!(res.verify_integrity());
    let cert = res.integrity.as_ref().expect("v3 integrity cert");
    let jc = cert
        .tet10_jacobian_cert
        .as_ref()
        .expect("Tet10 Bernstein cert");
    assert!(jc.all_certified_positive());
    assert_eq!(jc.certified_inverted_elements, 0);
    assert_eq!(jc.inconclusive_elements, 0);
    assert!(jc.min_bernstein_lb > 0.0);
}

#[test]
fn c19c4_embedded_override_clear_pair_and_all_body_assembly_fem() {
    let tmp = TempDirGuard::new("c19c4_emb_fem");
    let gmsh_runnable =
        require_live_gmsh_or_skip("c19c4_embedded_override_clear_pair_and_all_body_assembly_fem");

    // -------------------------------------------------------------------------
    // Case A: Embedded Native Al6061 upper block stacked on native 42CrMo4 lower block
    //   - Initial: [Steel, Alu] -> authoritative & pair snapshots have leaf 1 = Alu6061
    //   - Override upper to 42CrMo4 -> stiff Steel response, embedded part.material stays Alu6061
    //   - Clear override -> restores Alu6061 leaf material, EXACT provenance hash, softer Alu disp!
    // -------------------------------------------------------------------------
    let mut asm_a = make_stacked_y_assembly(
        "C19C4_FemCaseA",
        MaterialKind::AlloySteel42CrMo4,
        MaterialKind::Aluminum6061,
    );
    let upper_cid_a = asm_a.components[1].id;

    let out_a_init = asm_a.solve_and_build(0.5);
    assert!(out_a_init.all_materials_verified);
    let snap_a_init =
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("FemCaseA", &out_a_init)
            .expect("Case A init all-body snapshot");
    let pair_a_init =
        MultiBodyContactSnapshot::capture_pair_from_assembly("FemCaseA_Pair", &out_a_init, 0, 1)
            .expect("Case A init pair snapshot");
    assert_eq!(
        snap_a_init.body_bindings()[1].material,
        MaterialKind::Aluminum6061
    );
    assert_eq!(
        pair_a_init.body_bindings()[1].material,
        MaterialKind::Aluminum6061
    );
    let init_leaf_prov_sha = snap_a_init.body_bindings()[1]
        .material_provenance_sha256
        .clone()
        .expect("init leaf provenance sha");
    let init_comp_mat_sha = snap_a_init.composite_material_sha256().to_string();
    let init_pair_mat_sha = pair_a_init.composite_material_sha256().to_string();

    // Override upper block -> 42CrMo4 (embedded PartDocument MUST remain Aluminum6061!)
    asm_a
        .assign_component_material_explicit(upper_cid_a, MaterialKind::AlloySteel42CrMo4)
        .expect("override Case A upper to Steel");
    match &asm_a.components[1].source {
        ComponentSource::EmbeddedPart(p) => assert_eq!(
            p.material,
            MaterialKind::Aluminum6061,
            "embedded upper PartDocument must remain Aluminum6061 during Steel override"
        ),
        other => panic!("expected EmbeddedPart, got {other:?}"),
    }
    let out_a_steel = asm_a.solve_and_build(0.5);
    assert!(out_a_steel.all_materials_verified);
    let snap_a_steel =
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("FemCaseA", &out_a_steel)
            .expect("Case A Steel override all-body snapshot");
    let pair_a_steel =
        MultiBodyContactSnapshot::capture_pair_from_assembly("FemCaseA_Pair", &out_a_steel, 0, 1)
            .expect("Case A Steel override pair snapshot");
    assert_eq!(
        snap_a_steel.body_bindings()[1].material,
        MaterialKind::AlloySteel42CrMo4
    );
    assert_eq!(
        pair_a_steel.body_bindings()[1].material,
        MaterialKind::AlloySteel42CrMo4
    );
    assert_ne!(
        snap_a_steel.body_bindings()[1]
            .material_provenance_sha256
            .as_deref(),
        Some(init_leaf_prov_sha.as_str())
    );
    assert_ne!(snap_a_steel.composite_material_sha256(), init_comp_mat_sha);
    assert_ne!(pair_a_steel.composite_material_sha256(), init_pair_mat_sha);

    // Clear override -> MUST restore Aluminum6061 leaf material AND exact original provenance hash!
    assert!(asm_a.clear_component_material_override(upper_cid_a));
    match &asm_a.components[1].source {
        ComponentSource::EmbeddedPart(p) => assert_eq!(p.material, MaterialKind::Aluminum6061),
        other => panic!("expected EmbeddedPart, got {other:?}"),
    }
    let out_a_cleared = asm_a.solve_and_build(0.5);
    assert!(out_a_cleared.all_materials_verified);
    let snap_a_cleared =
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("FemCaseA", &out_a_cleared)
            .expect("Case A cleared all-body snapshot");
    let pair_a_cleared =
        MultiBodyContactSnapshot::capture_pair_from_assembly("FemCaseA_Pair", &out_a_cleared, 0, 1)
            .expect("Case A cleared pair snapshot");
    assert_eq!(
        snap_a_cleared.body_bindings()[1].material,
        MaterialKind::Aluminum6061
    );
    assert_eq!(
        pair_a_cleared.body_bindings()[1].material,
        MaterialKind::Aluminum6061
    );
    assert_eq!(
        snap_a_cleared.body_bindings()[1]
            .material_provenance_sha256
            .as_deref(),
        Some(init_leaf_prov_sha.as_str()),
        "cleared Case A leaf provenance hash must match original Al6061 provenance hash"
    );
    assert_eq!(
        snap_a_cleared.composite_material_sha256(),
        init_comp_mat_sha
    );
    assert_eq!(
        pair_a_cleared.composite_material_sha256(),
        init_pair_mat_sha
    );

    if gmsh_runnable {
        let cfg = stacked_y_contact_config(MaterialKind::TitaniumTi6Al4V);
        let ctx = JobContext::new();
        let res_all_init =
            run_nbody_contact_on_snapshot(&snap_a_init, &cfg, &ctx).expect("solve Case A init all");
        let res_all_steel = run_nbody_contact_on_snapshot(&snap_a_steel, &cfg, &ctx)
            .expect("solve Case A steel all");
        let res_all_cleared = run_nbody_contact_on_snapshot(&snap_a_cleared, &cfg, &ctx)
            .expect("solve Case A cleared all");
        assert!(res_all_init.converged && res_all_steel.converged && res_all_cleared.converged);
        assert!(
            res_all_steel.max_displacement_mm > 0.0
                && res_all_steel.max_displacement_mm < res_all_init.max_displacement_mm
                && res_all_steel.max_displacement_mm < res_all_cleared.max_displacement_mm,
            "All-body FEM must show stiff Steel < softer Alu after clear: steel={:.6e}, init={:.6e}, cleared={:.6e}",
            res_all_steel.max_displacement_mm,
            res_all_init.max_displacement_mm,
            res_all_cleared.max_displacement_mm
        );
        let rel_diff_all = ((res_all_cleared.max_displacement_mm
            - res_all_init.max_displacement_mm)
            / res_all_init.max_displacement_mm.max(1e-12))
        .abs();
        assert!(
            rel_diff_all < 0.02,
            "cleared All-body Alu displacement ({:.6e}) must match initial Alu ({:.6e}), rel_diff={:.4}",
            res_all_cleared.max_displacement_mm,
            res_all_init.max_displacement_mm,
            rel_diff_all
        );

        let res_pair_steel = run_multibody_contact_on_snapshot(&pair_a_steel, &cfg, &ctx)
            .expect("solve Case A steel pair");
        let res_pair_cleared = run_multibody_contact_on_snapshot(&pair_a_cleared, &cfg, &ctx)
            .expect("solve Case A cleared pair");
        assert!(res_pair_steel.converged && res_pair_cleared.converged);
        assert!(
            res_pair_steel.max_displacement_mm > 0.0
                && res_pair_steel.max_displacement_mm < res_pair_cleared.max_displacement_mm,
            "Pair FEM must restore softer Alu displacement after clear: steel={:.6e}, cleared={:.6e}",
            res_pair_steel.max_displacement_mm,
            res_pair_cleared.max_displacement_mm
        );
    }

    // -------------------------------------------------------------------------
    // Case B: Embedded Plain STEP upper block (UnassignedUnknown) on native 42CrMo4 lower block
    //   - Initial: all-body & pair snapshots MUST fail closed (`Err`)
    //   - Override upper to 42CrMo4 -> valid bound `[Steel, Steel]` snapshot (embedded stays UnassignedUnknown)
    //   - Clear override -> all-body & pair snapshots MUST fail closed (`Err`) again!
    //   - External STEP modification during override -> MUST fail closed (`Err`)!
    // -------------------------------------------------------------------------
    let cube_src = make_10mm_cube_doc("PlainCubeSrc", MaterialKind::Aluminum6061);
    let cube_out = cube_src.rebuild(0.5);
    let plain_step = tmp.path().join("c19c4_plain_upper.step");
    cube_out
        .solid
        .as_ref()
        .expect("cube solid")
        .export_step(&plain_step)
        .expect("export plain cube STEP");
    let (plain_emb_doc, _) =
        PartDocument::import_from_cad_file(&plain_step, 0.5).expect("import plain cube STEP");
    assert_eq!(
        plain_emb_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    let mut asm_b = AssemblyDocument::empty("C19C4_FemCaseB");
    asm_b.add_part_component(
        "LowerSteel",
        "P-1",
        make_10mm_cube_doc("LowerSteel", MaterialKind::AlloySteel42CrMo4),
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.6, 0.6, 0.6],
    );
    let upper_cid_b = asm_b.add_part_component(
        "UpperEmbeddedPlainStep",
        "P-2",
        plain_emb_doc,
        [0.0, 10.0, 0.0],
        [0.0, 0.0, 0.0],
        true,
        [0.8, 0.8, 0.8],
    );

    // 1. Initial UnassignedUnknown -> fail closed
    let out_b_init = asm_b.solve_and_build(0.5);
    assert!(!out_b_init.all_materials_verified);
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("FemCaseB", &out_b_init)
            .is_err()
    );
    assert!(MultiBodyContactSnapshot::capture_pair_from_assembly(
        "FemCaseB_Pair",
        &out_b_init,
        0,
        1
    )
    .is_err());

    // 2. Explicit bound override -> valid bound FEM snapshot (while embedded part stays UnassignedUnknown!)
    let bound_sha_b = asm_b
        .assign_component_material_explicit(upper_cid_b, MaterialKind::AlloySteel42CrMo4)
        .expect("override Case B upper to Steel")
        .expect("linked embedded STEP returns bound SHA-256");
    assert_eq!(bound_sha_b.len(), 64);
    match &asm_b.components[1].source {
        ComponentSource::EmbeddedPart(p) => assert_eq!(
            p.material_status,
            MaterialAssignmentStatus::UnassignedUnknown
        ),
        other => panic!("expected EmbeddedPart, got {other:?}"),
    }
    let out_b_ov = asm_b.solve_and_build(0.5);
    assert!(out_b_ov.all_materials_verified);
    let snap_b_ov =
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("FemCaseB", &out_b_ov)
            .expect("Case B bound Steel override all-body snapshot must succeed");
    let pair_b_ov =
        MultiBodyContactSnapshot::capture_pair_from_assembly("FemCaseB_Pair", &out_b_ov, 0, 1)
            .expect("Case B bound Steel override pair snapshot must succeed");
    assert_eq!(
        snap_b_ov.body_bindings()[1].material,
        MaterialKind::AlloySteel42CrMo4
    );
    assert_eq!(
        pair_b_ov.body_bindings()[1].material,
        MaterialKind::AlloySteel42CrMo4
    );

    // 3. Clear override -> MUST fail closed (`Err`) on UnassignedUnknown leaf material!
    assert!(asm_b.clear_component_material_override(upper_cid_b));
    let out_b_cleared = asm_b.solve_and_build(0.5);
    assert!(!out_b_cleared.all_materials_verified);
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("FemCaseB", &out_b_cleared)
            .is_err(),
        "Case B cleared all-body FEM snapshot MUST fail closed on UnassignedUnknown"
    );
    assert!(
        MultiBodyContactSnapshot::capture_pair_from_assembly("FemCaseB_Pair", &out_b_cleared, 0, 1)
            .is_err(),
        "Case B cleared pair FEM snapshot MUST fail closed on UnassignedUnknown"
    );

    // 4. Source-SHA drift while override is active -> MUST fail closed (`Err`)!
    asm_b
        .assign_component_material_explicit(upper_cid_b, MaterialKind::AlloySteel42CrMo4)
        .expect("re-bind Case B upper");
    let mut step_bytes = std::fs::read(&plain_step).expect("read plain step");
    step_bytes.extend_from_slice(b"\n/* C19C4_DRIFT_MUTATION */\n");
    std::fs::write(&plain_step, step_bytes).expect("mutate plain step on disk");
    let out_b_drifted = asm_b.solve_and_build(0.5);
    assert!(!out_b_drifted.all_materials_verified);
    assert!(out_b_drifted.has_any_material_source_drift());
    assert!(
        MultiBodyContactSnapshot::capture_from_assembly_authoritative("FemCaseB", &out_b_drifted)
            .is_err(),
        "drifted embedded plain STEP override MUST fail closed in all-body FEM snapshot"
    );
    assert!(
        MultiBodyContactSnapshot::capture_pair_from_assembly("FemCaseB_Pair", &out_b_drifted, 0, 1)
            .is_err(),
        "drifted embedded plain STEP override MUST fail closed in pair FEM snapshot"
    );
}
