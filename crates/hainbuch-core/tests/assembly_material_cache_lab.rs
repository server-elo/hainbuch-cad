use hainbuch_core::assembly::{
    assembly_solid_cache_stats, bom_to_csv, AssemblyDocument, ComponentSource, PartInternPool,
};
use hainbuch_core::drawing::{
    export_drawing_dxf, export_drawing_pdf, generate_assembly_drawing, sha256_hex,
    DrawingApprovalChecklist,
};
use hainbuch_core::step_validation::compute_sidecar_material_seal_sha256;
use hainbuch_core::{
    export_step_with_semantic_material, FeatureKind, MaterialAssignmentStatus, MaterialKind,
    PartDocument,
};
use std::collections::HashSet;
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

static CACHE_STATS_TEST_MUTEX: std::sync::Mutex<()> = std::sync::Mutex::new(());

fn lock_global_cache_test() -> std::sync::MutexGuard<'static, ()> {
    CACHE_STATS_TEST_MUTEX
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn temp_lab_dir(tag: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "hainbuch_c19c2_asm_mat_cache_{tag}_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create temp lab dir");
    dir
}

fn load_dn110_alu() -> (PartDocument, hainbuch_core::RebuildOutput) {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let path = manifest_dir
        .parent()
        .and_then(|p| p.parent())
        .expect("workspace root")
        .join("examples")
        .join("spannflansch_dn110.hcad");
    let mut doc = PartDocument::load_from_file(&path).expect("load DN110 example");
    doc.assign_material_explicit(MaterialKind::Aluminum6061);
    let out = doc.rebuild(0.25);
    assert!(
        (out.mass_props.volume_mm3 - 207_070.109_6).abs() < 1.0,
        "unexpected DN110 volume: {:.4}",
        out.mass_props.volume_mm3
    );
    (doc, out)
}

fn build_sample_flange_steel() -> (PartDocument, hainbuch_core::RebuildOutput) {
    let mut doc = PartDocument::sample_hainbuch_flange();
    doc.assign_material_explicit(MaterialKind::AlloySteel42CrMo4);
    let out = doc.rebuild(0.25);
    assert!(
        (out.mass_props.volume_mm3 - 208_317.351_7).abs() < 2.0,
        "unexpected sample flange volume: {:.4}",
        out.mass_props.volume_mm3
    );
    (doc, out)
}

fn build_native_box(name: &str, dims: [f64; 3], mat: MaterialKind) -> PartDocument {
    let mut doc = PartDocument::empty(name);
    doc.material = mat;
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, dims[0], dims[2], false);
    let sk_id = doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: hainbuch_core::PlaneRef::new(hainbuch_core::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Box",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: dims[1],
            symmetric: false,
            reverse: false,
        },
    );
    doc
}

fn write_valid_sidecar(step_path: &Path, volume_mm3: f64, face_count: u32, mat: MaterialKind) {
    let step_bytes = std::fs::read(step_path).expect("read step for sidecar");
    let step_sha = sha256_hex(&step_bytes);
    let density = mat.density_g_cm3();
    let seal =
        compute_sidecar_material_seal_sha256(&step_sha, volume_mm3, face_count, mat, density);
    let sidecar_json = serde_json::json!({
        "schema_version": 1,
        "step_sha256": step_sha,
        "geometry_binding": {
            "step_sha256": step_sha,
            "volume_mm3": volume_mm3,
            "face_count": face_count,
        },
        "material": mat.name(),
        "material_kind": mat,
        "material_status": MaterialAssignmentStatus::ExplicitUserAssigned,
        "material_verified": true,
        "density_g_cm3": density,
        "sidecar_material_seal_sha256": seal,
    });
    let sc_path = step_path.with_extension("pmi.json");
    std::fs::write(
        &sc_path,
        serde_json::to_string_pretty(&sidecar_json).expect("serialize sidecar"),
    )
    .expect("write sidecar");
}

fn pad_step_to_len(raw: &[u8], target_len: usize) -> Vec<u8> {
    assert!(
        raw.len() <= target_len,
        "raw len {} exceeds target {}",
        raw.len(),
        target_len
    );
    let mut out = raw.to_vec();
    let pad = target_len - out.len();
    if pad >= 6 {
        out.extend_from_slice(b"\n/*");
        out.resize(target_len - 2, b'P');
        out.extend_from_slice(b"*/");
    } else {
        out.resize(target_len, b' ');
    }
    assert_eq!(out.len(), target_len);
    out
}

fn make_pre19b4_legacy_neutral_hcad_json(step_path: &Path) -> String {
    let legacy_json = serde_json::json!({
        "schema_version": 2,
        "name": "LegacyPre19B4ImportedPart",
        "material": "AlloySteel42CrMo4",
        "features": [
            {
                "id": 1,
                "name": "ImportedStep1",
                "suppressed": false,
                "kind": {
                    "ImportedStep": {
                        "path": step_path.to_string_lossy()
                    }
                }
            }
        ],
        "next_feature_id": 2
    });
    serde_json::to_string_pretty(&legacy_json).expect("serialize legacy hcad")
}

#[test]
fn p0a_direct_step_semantic_sidecar_plain_and_explicit_override_identity() {
    let _cache_guard = lock_global_cache_test();
    let dir = temp_lab_dir("direct_step_mat");
    let ldr_cache = dir.join("ldr_cache");
    let (alu_doc, alu_out) = load_dn110_alu();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 solid");
    let expected_alu_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();
    assert!(
        (expected_alu_g - 559.089296).abs() < 0.05,
        "expected Alu mass ~559.089 g, got {expected_alu_g:.6}"
    );

    // 1. Direct semantic Alu STEP -> ImportedStepSemanticVerified (559.089 g, NEVER 1625.5 g Steel!)
    let sem_step = dir.join("dn110_sem_alu.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &sem_step).expect("export sem step");
    let mut asm_sem = AssemblyDocument::empty("DirectSemAlu");
    asm_sem.add_step_component(
        "DN110_SemAlu",
        "DN110-AL",
        sem_step.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );

    let full_sem = asm_sem.solve_and_build(0.35);
    let ldr_cold_sem = asm_sem.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let ldr_hot_sem = asm_sem.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_sem = asm_sem.build_lightweight(0.35);

    for (label, out) in [
        ("full", &full_sem),
        ("ldr_cold", &ldr_cold_sem),
        ("ldr_hot", &ldr_hot_sem),
    ] {
        assert!(
            out.all_materials_verified,
            "[{label}] semantic Alu STEP must verify"
        );
        assert!(
            out.unverified_material_components.is_empty(),
            "[{label}] expected 0 unverified components: {:?}",
            out.unverified_material_components
        );
        assert!(
            out.material_warnings.is_empty(),
            "[{label}] expected 0 material warnings: {:?}",
            out.material_warnings
        );
        let vm = out
            .verified_total_mass_grams
            .expect("verified total mass must be Some");
        assert!(
            (vm - expected_alu_g).abs() < 0.2,
            "[{label}] expected ~{expected_alu_g:.3} g Alu, got {vm:.3} g"
        );
        assert!((out.total_mass_grams - expected_alu_g).abs() < 0.2);
        assert!(out.verified_center_of_gravity_mm.is_some());
        assert_eq!(out.bom.len(), 1);
        assert_eq!(
            out.bom[0].material_status,
            MaterialAssignmentStatus::ImportedStepSemanticVerified
        );
        assert!(out.bom[0].is_mass_verified());
        assert!((out.bom[0].verified_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);
        assert_eq!(
            out.components[0].material_status,
            MaterialAssignmentStatus::ImportedStepSemanticVerified
        );
        assert_eq!(
            out.components[0].verified_material,
            Some(MaterialKind::Aluminum6061)
        );
    }
    assert_eq!(full_sem.component_parts.len(), 1);
    assert_eq!(full_sem.component_parts[0].leaf_id, "root/comp_1#0");
    assert_eq!(
        full_sem.component_parts[0].authoritative_material(),
        Ok(MaterialKind::Aluminum6061)
    );
    assert!(!full_sem.component_parts[0].source_drift_detected);
    assert!(full_sem.component_parts[0].source_sha256.is_some());
    let leaves = full_sem
        .verified_per_leaf_materials()
        .expect("verified_per_leaf_materials");
    assert_eq!(leaves.len(), 1);
    assert_eq!(leaves[0].0, "root/comp_1#0");
    assert_eq!(leaves[0].1, MaterialKind::Aluminum6061);
    assert_eq!(leaves[0].2.len(), 64);

    assert!(mf_sem.all_materials_verified);
    assert!((mf_sem.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);
    assert_eq!(
        mf_sem.instances[0].material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    assert_eq!(
        mf_sem.instances[0].verified_material,
        Some(MaterialKind::Aluminum6061)
    );

    // 2. Direct sidecar STEP (valid vs tampered)
    let sc_step = dir.join("dn110_sidecar.step");
    alu_solid.export_step(&sc_step).expect("export plain step");
    write_valid_sidecar(
        &sc_step,
        alu_out.mass_props.volume_mm3,
        alu_out.mass_props.num_faces,
        MaterialKind::Aluminum6061,
    );
    let mut asm_sc = AssemblyDocument::empty("DirectSidecarAlu");
    asm_sc.add_step_component(
        "DN110_Sidecar",
        "DN110-SC",
        sc_step.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let full_sc = asm_sc.solve_and_build(0.35);
    let ldr_cold_sc = asm_sc.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let ldr_hot_sc = asm_sc.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_sc = asm_sc.build_lightweight(0.35);

    for (label, out) in [
        ("sc_full", &full_sc),
        ("sc_ldr_cold", &ldr_cold_sc),
        ("sc_ldr_hot", &ldr_hot_sc),
    ] {
        assert!(
            out.all_materials_verified,
            "[{label}] valid sidecar must verify"
        );
        assert_eq!(
            out.bom[0].material_status,
            MaterialAssignmentStatus::ImportedSidecarVerified
        );
        assert!((out.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);
    }
    assert_eq!(
        full_sc.component_parts[0].material_status,
        MaterialAssignmentStatus::ImportedSidecarVerified
    );
    assert!(full_sc.component_parts[0].sidecar_sha256.is_some());
    assert!(mf_sc.all_materials_verified);
    assert_eq!(
        mf_sc.instances[0].material_status,
        MaterialAssignmentStatus::ImportedSidecarVerified
    );

    // Tamper sidecar material_kind -> MUST fail closed to UnassignedUnknown across ALL modes!
    let sc_path = sc_step.with_extension("pmi.json");
    let raw_sc = std::fs::read_to_string(&sc_path).expect("read sidecar");
    let tampered_sc = raw_sc.replace("\"Aluminum6061\"", "\"AlloySteel42CrMo4\"");
    std::fs::write(&sc_path, tampered_sc).expect("write tampered sidecar");

    let full_tampered = asm_sc.solve_and_build(0.35);
    let ldr_tampered = asm_sc.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_tampered = asm_sc.build_lightweight(0.35);
    for (label, out) in [("tamp_full", &full_tampered), ("tamp_ldr", &ldr_tampered)] {
        assert!(
            !out.all_materials_verified,
            "[{label}] tampered sidecar must fail closed"
        );
        assert!(
            !out.has_blocking_errors(),
            "[{label}] geometry must remain editable"
        );
        assert_eq!(out.verified_total_mass_grams, None);
        assert_eq!(out.verified_center_of_gravity_mm, None);
        assert_eq!(out.total_mass_grams, 0.0);
        assert!(!out.material_warnings.is_empty());
        assert!(!out.unverified_material_components.is_empty());
        assert_eq!(
            out.bom[0].material_status,
            MaterialAssignmentStatus::UnassignedUnknown
        );
        assert!(!out.bom[0].is_mass_verified());
        assert_eq!(out.bom[0].verified_mass_grams, None);
        assert_eq!(out.bom[0].total_mass_display(), "UNBEKANNT / N/A");
    }
    assert!(full_tampered.component_parts[0]
        .authoritative_material()
        .is_err());
    assert!(full_tampered.verified_per_leaf_materials().is_err());
    assert!(!mf_tampered.all_materials_verified);
    assert_eq!(mf_tampered.verified_total_mass_grams, None);

    // 3. Direct plain STEP (no semantic material, no sidecar) -> UnassignedUnknown!
    let plain_step = dir.join("dn110_plain.step");
    alu_solid.export_step(&plain_step).expect("export plain");
    let mut asm_plain = AssemblyDocument::empty("DirectPlainStep");
    let plain_cid = asm_plain.add_step_component(
        "DN110_Plain",
        "DN110-PL",
        plain_step.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let full_plain = asm_plain.solve_and_build(0.35);
    let ldr_cold_plain = asm_plain.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let ldr_hot_plain = asm_plain.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_plain = asm_plain.build_lightweight(0.35);

    for (label, out) in [
        ("plain_full", &full_plain),
        ("plain_ldr_cold", &ldr_cold_plain),
        ("plain_ldr_hot", &ldr_hot_plain),
    ] {
        assert!(
            !out.all_materials_verified,
            "[{label}] plain STEP must fail closed"
        );
        assert!(!out.has_blocking_errors());
        assert_eq!(out.verified_total_mass_grams, None);
        assert_eq!(out.verified_center_of_gravity_mm, None);
        assert_eq!(
            out.total_mass_grams, 0.0,
            "[{label}] never silent 1625.5 g Steel"
        );
        assert_eq!(
            out.components[0].material_status,
            MaterialAssignmentStatus::UnassignedUnknown
        );
        assert_eq!(out.components[0].verified_material, None);
        assert_eq!(out.components[0].verified_mass_grams, None);
        assert!(!out.material_warnings.is_empty());
        assert!(!out.unverified_material_components.is_empty());
    }
    assert!(full_plain.component_parts[0]
        .authoritative_material()
        .is_err());
    assert!(full_plain.verified_per_leaf_materials().is_err());
    assert!(!mf_plain.all_materials_verified);
    assert_eq!(mf_plain.verified_total_mass_grams, None);

    // 4. Unbound raw `comp.material = Some(Alu)` on external StepFile MUST fail closed!
    let mut asm_unbound = asm_plain.clone();
    asm_unbound.components[0].material = Some(MaterialKind::Aluminum6061);
    let out_unbound = asm_unbound.solve_and_build(0.35);
    assert!(!out_unbound.all_materials_verified);
    assert!(out_unbound.component_parts[0].source_drift_detected);
    assert_eq!(out_unbound.verified_total_mass_grams, None);

    // 5. Cryptographically bound explicit Alu override via `assign_component_material_explicit`
    let bound_sha = asm_plain
        .assign_component_material_explicit(plain_cid, MaterialKind::Aluminum6061)
        .expect("bind explicit Alu override")
        .expect("external STEP returns bound SHA-256");
    assert_eq!(bound_sha.len(), 64);

    let full_ov = asm_plain.solve_and_build(0.35);
    let ldr_ov = asm_plain.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_ov = asm_plain.build_lightweight(0.35);
    assert!(full_ov.all_materials_verified);
    assert_eq!(
        full_ov.component_parts[0].material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert_eq!(
        full_ov.component_parts[0].authoritative_material(),
        Ok(MaterialKind::Aluminum6061)
    );
    assert!((full_ov.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);
    assert!(ldr_ov.all_materials_verified);
    assert!((ldr_ov.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);
    assert!(mf_ov.all_materials_verified);
    assert!((mf_ov.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);

    // Replacing external STEP bytes MUST invalidate the bound explicit override fail-closed!
    let (_, flange_out) = build_sample_flange_steel();
    flange_out
        .solid
        .as_ref()
        .expect("flange solid")
        .export_step(&plain_step)
        .expect("overwrite plain_step");
    let full_drifted_ov = asm_plain.solve_and_build(0.35);
    let ldr_drifted_ov = asm_plain.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_drifted_ov = asm_plain.build_lightweight(0.35);
    assert!(!full_drifted_ov.all_materials_verified);
    assert!(full_drifted_ov.component_parts[0].source_drift_detected);
    assert_eq!(
        full_drifted_ov.component_parts[0].material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert_eq!(full_drifted_ov.verified_total_mass_grams, None);
    assert!(full_drifted_ov.verified_per_leaf_materials().is_err());
    assert!(!ldr_drifted_ov.all_materials_verified);
    assert!(ldr_drifted_ov.has_any_material_source_drift());
    assert!(!mf_drifted_ov.all_materials_verified);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p0a_embedded_unassigned_pre19b4_legacy_and_drifted_linked_hcad() {
    let _cache_guard = lock_global_cache_test();
    let dir = temp_lab_dir("embedded_legacy_drifted");
    let ldr_cache = dir.join("ldr_cache");
    let (alu_doc, alu_out) = load_dn110_alu();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 solid");
    let expected_alu_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();

    let plain_step = dir.join("emb_plain.step");
    alu_solid.export_step(&plain_step).expect("export plain");
    let sem_step = dir.join("emb_sem_alu.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &sem_step).expect("export sem");

    // 1. Active / embedded plain unassigned `.hcad` -> UnassignedUnknown across Full, LDR, Manifest!
    let (plain_doc, _) =
        PartDocument::import_from_cad_file(&plain_step, 0.25).expect("import plain doc");
    assert_eq!(
        plain_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    let mut asm_emb_plain = AssemblyDocument::empty("EmbeddedPlainUnassigned");
    let plain_emb_cid = asm_emb_plain.add_part_component(
        "PlainEmb", "EMB-PL", plain_doc, [0.0; 3], [0.0; 3], true, [0.6; 3],
    );
    let full_ep = asm_emb_plain.solve_and_build(0.35);
    let ldr_cold_ep = asm_emb_plain.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let ldr_hot_ep = asm_emb_plain.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_ep = asm_emb_plain.build_lightweight(0.35);
    for (label, out) in [
        ("ep_full", &full_ep),
        ("ep_ldr_cold", &ldr_cold_ep),
        ("ep_ldr_hot", &ldr_hot_ep),
    ] {
        assert!(
            !out.all_materials_verified,
            "[{label}] embedded plain must fail closed"
        );
        assert_eq!(out.verified_total_mass_grams, None);
        assert_eq!(out.total_mass_grams, 0.0);
        assert!(
            !out.material_warnings.is_empty(),
            "[{label}] must emit warning"
        );
        assert_eq!(
            out.bom[0].material_status,
            MaterialAssignmentStatus::UnassignedUnknown
        );
    }
    assert!(full_ep.verified_per_leaf_materials().is_err());
    assert!(!mf_ep.all_materials_verified);
    assert!(!mf_ep.material_warnings.is_empty());

    // 2. Saved pre-19B4 legacy `.hcad` (missing `material_status` & `material_provenance`),
    //    embedded directly in `.hcasm` JSON (bypassing `PartDocument::load_from_file`)!
    let legacy_hcad_json = make_pre19b4_legacy_neutral_hcad_json(&plain_step);
    let legacy_part_raw: PartDocument =
        serde_json::from_str(&legacy_hcad_json).expect("deserialize raw legacy part");
    assert!(
        legacy_part_raw.is_legacy_unbound_neutral_import(),
        "raw pre-19B4 JSON must be identified by is_legacy_unbound_neutral_import()"
    );
    let mut asm_legacy = AssemblyDocument::empty("LegacyPre19B4Asm");
    asm_legacy.add_part_component(
        "LegacyPre19B4",
        "LEG-19B4",
        legacy_part_raw,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    // Roundtrip through `.hcasm` JSON to mirror opening a real saved legacy assembly!
    let legacy_asm_json = serde_json::to_string(&asm_legacy).expect("serialize legacy asm");
    let loaded_legacy_asm =
        AssemblyDocument::from_json_str(&legacy_asm_json).expect("reload legacy asm");
    let full_leg = loaded_legacy_asm.solve_and_build(0.35);
    let ldr_leg = loaded_legacy_asm.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_leg = loaded_legacy_asm.build_lightweight(0.35);
    for (label, out) in [("leg_full", &full_leg), ("leg_ldr", &ldr_leg)] {
        assert!(
            !out.all_materials_verified,
            "[{label}] pre-19B4 legacy must fail closed"
        );
        assert_eq!(out.verified_total_mass_grams, None);
        assert_eq!(
            out.total_mass_grams, 0.0,
            "[{label}] never silent Steel 1625.5 g"
        );
        assert!(
            !out.material_warnings.is_empty(),
            "[{label}] must emit warning"
        );
        assert!(out.has_any_material_source_drift());
    }
    assert!(full_leg.component_parts[0].source_drift_detected);
    assert!(full_leg.verified_per_leaf_materials().is_err());
    assert!(!mf_leg.all_materials_verified);
    assert!(mf_leg.instances[0].source_drift_detected);

    // 3. Linked drifted `.hcad`: import semantic Alu `.hcad`, verify OK, then swap underlying STEP!
    let (linked_doc, _) =
        PartDocument::import_from_cad_file(&sem_step, 0.25).expect("import linked sem Alu");
    assert_eq!(
        linked_doc.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    let mut asm_linked = AssemblyDocument::empty("LinkedDriftedAsm");
    asm_linked.add_part_component(
        "LinkedDN110",
        "LNK-1",
        linked_doc,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    let full_lnk_ok = asm_linked.solve_and_build(0.35);
    assert!(full_lnk_ok.all_materials_verified);
    assert!((full_lnk_ok.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);

    // Swap underlying STEP file on disk with Steel sample flange -> MUST detect drift fail-closed!
    let (fl_doc, fl_out) = build_sample_flange_steel();
    export_step_with_semantic_material(&fl_doc, fl_out.solid.as_ref().unwrap(), &sem_step)
        .expect("swap linked step");
    let full_lnk_drift = asm_linked.solve_and_build(0.35);
    let ldr_lnk_drift = asm_linked.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_lnk_drift = asm_linked.build_lightweight(0.35);
    for (label, out) in [
        ("drift_full", &full_lnk_drift),
        ("drift_ldr", &ldr_lnk_drift),
    ] {
        assert!(
            !out.all_materials_verified,
            "[{label}] drifted linked part must fail closed"
        );
        assert!(out.has_any_material_source_drift());
        assert_eq!(out.verified_total_mass_grams, None);
        assert_eq!(out.total_mass_grams, 0.0);
        assert!(!out.material_warnings.is_empty());
    }
    assert!(full_lnk_drift.component_parts[0].source_drift_detected);
    assert!(full_lnk_drift.verified_per_leaf_materials().is_err());
    assert!(!mf_lnk_drift.all_materials_verified);
    assert!(mf_lnk_drift.instances[0].source_drift_detected);

    // 4. Positive controls: native `.hcad` AND explicit override on embedded plain part resolve cleanly!
    let mut asm_native = AssemblyDocument::empty("NativeControl");
    asm_native.add_part_component(
        "NativeDN110Alu",
        "NAT-AL",
        alu_doc,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    let out_nat = asm_native.solve_and_build(0.35);
    assert!(out_nat.all_materials_verified);
    assert!((out_nat.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);

    asm_emb_plain
        .assign_component_material_explicit(plain_emb_cid, MaterialKind::Aluminum6061)
        .expect("explicit override on embedded plain");
    let out_ep_ov = asm_emb_plain.solve_and_build(0.35);
    assert!(out_ep_ov.all_materials_verified);
    assert_eq!(
        out_ep_ov.component_parts[0].material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert!((out_ep_ov.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p0a_nested_subassemblies_patterns_mirrors_bom_and_leaf_ids() {
    let _cache_guard = lock_global_cache_test();
    let dir = temp_lab_dir("nested_pat_mirror");
    let ldr_cache = dir.join("ldr_cache");
    let (alu_doc, alu_out) = load_dn110_alu();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 solid");
    let expected_alu_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();

    let sem_alu_step = dir.join("sub_sem_alu.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &sem_alu_step).expect("export sem alu");
    let plain_step = dir.join("sub_plain.step");
    alu_solid.export_step(&plain_step).expect("export plain");

    // 1. Verified semantic Alu STEP with Linear Pattern (2x), Circular Pattern (2x on seed), and Mirror (1x)
    //    Wait: 1 seed + 1 linear copy = 2, plus 1 circular copy of seed = 3, plus 1 mirror copy of seed = 4 total!
    let mut asm_pat = AssemblyDocument::empty("VerifiedPatternMirror");
    let seed_id = asm_pat.add_step_component(
        "AluFlange",
        "AL-110",
        sem_alu_step.clone(),
        [150.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    asm_pat.add_linear_pattern(
        "Lin2",
        seed_id,
        [1.0, 0.0, 0.0],
        140.0,
        2,
        [0.0, 1.0, 0.0],
        0.0,
        1,
    );
    asm_pat.add_circular_pattern("Circ2", seed_id, [0.0, 0.0, 0.0], [0.0, 1.0, 0.0], 2, 180.0);
    asm_pat.add_mirror_pattern("MirZ", seed_id, [0.0, 0.0, -100.0], [0.0, 0.0, 1.0]);

    let full_pat = asm_pat.solve_and_build(0.45);
    let ldr_cold_pat = asm_pat.solve_and_build_lightweight(0.45, Some(&ldr_cache));
    let ldr_hot_pat = asm_pat.solve_and_build_lightweight(0.45, Some(&ldr_cache));
    let mf_pat = asm_pat.build_lightweight(0.45);

    assert!(full_pat.all_materials_verified);
    let n_inst = full_pat.component_parts.len();
    assert!(
        n_inst >= 4,
        "expected >= 4 patterned+mirrored instances, got {n_inst}"
    );
    let expected_total_g = expected_alu_g * (n_inst as f64);
    assert!(
        (full_pat.verified_total_mass_grams.unwrap() - expected_total_g).abs() < 1.0,
        "full pattern+mirror mass mismatch: got {:?}, expected {expected_total_g:.3}",
        full_pat.verified_total_mass_grams
    );
    assert_eq!(full_pat.bom.len(), 1);
    assert_eq!(full_pat.bom[0].quantity, n_inst);
    assert!(full_pat.bom[0].is_mass_verified());
    assert!((full_pat.bom[0].verified_mass_grams.unwrap() - expected_total_g).abs() < 1.0);

    // Every patterned & mirrored leaf MUST have a unique deterministic leaf_id & provenance SHA-256!
    let leaf_vec = full_pat
        .verified_per_leaf_materials()
        .expect("all patterned+mirrored leaves verified");
    assert_eq!(leaf_vec.len(), n_inst);
    let unique_ids: HashSet<&str> = leaf_vec.iter().map(|(id, _, _)| id.as_str()).collect();
    let unique_shas: HashSet<&str> = leaf_vec.iter().map(|(_, _, sha)| sha.as_str()).collect();
    assert_eq!(unique_ids.len(), n_inst, "every leaf_id must be unique");
    assert_eq!(
        unique_shas.len(),
        n_inst,
        "every leaf provenance SHA-256 must be distinct (bound to leaf_id)"
    );
    assert!(leaf_vec
        .iter()
        .all(|(_, m, _)| *m == MaterialKind::Aluminum6061));

    // LDR hot/cold and Manifest MUST match full build mass & verification!
    assert!(ldr_cold_pat.all_materials_verified);
    assert!(ldr_hot_pat.all_materials_verified);
    assert!((ldr_hot_pat.verified_total_mass_grams.unwrap() - expected_total_g).abs() < 1.0);
    assert_eq!(ldr_hot_pat.bom[0].quantity, n_inst);
    assert!(mf_pat.all_materials_verified);
    assert_eq!(mf_pat.instances.len(), n_inst);
    assert!((mf_pat.verified_total_mass_grams.unwrap() - expected_total_g).abs() < 1.0);

    // 2. Flexible nested SubAssembly with mixed verified [Steel, Alu] leaves
    let mut sub_mixed = AssemblyDocument::empty("FlexMixedSub");
    sub_mixed.add_part_component(
        "SteelCube",
        "ST-10",
        build_native_box(
            "SteelCube",
            [10.0, 10.0, 10.0],
            MaterialKind::AlloySteel42CrMo4,
        ),
        [0.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    sub_mixed.add_part_component(
        "AluCube",
        "AL-10",
        build_native_box("AluCube", [10.0, 10.0, 10.0], MaterialKind::Aluminum6061),
        [0.0, 10.0, 0.0],
        [0.0; 3],
        true,
        [0.8; 3],
    );
    let mut top_flex = AssemblyDocument::empty("TopFlexMixed");
    top_flex.add_flexible_subassembly_component(
        "MixedSub", "SUB-MIX", sub_mixed, [0.0; 3], [0.0; 3], true, [0.6; 3],
    );
    let out_flex = top_flex.solve_and_build(0.35);
    assert!(out_flex.all_materials_verified);
    // 1 cm³ * 7.85 + 1 cm³ * 2.70 = 10.55 g
    assert!((out_flex.verified_total_mass_grams.unwrap() - 10.55).abs() < 0.05);
    let flex_leaves = out_flex
        .verified_per_leaf_materials()
        .expect("flexible mixed subassembly leaves verified");
    assert_eq!(flex_leaves.len(), 2);
    assert_eq!(flex_leaves[0].0, "root/comp_1/comp_1#0");
    assert_eq!(flex_leaves[0].1, MaterialKind::AlloySteel42CrMo4);
    assert_eq!(flex_leaves[1].0, "root/comp_1/comp_2#0");
    assert_eq!(flex_leaves[1].1, MaterialKind::Aluminum6061);
    assert_ne!(flex_leaves[0].2, flex_leaves[1].2);

    // 3. Nested rigid SubAssembly containing ONE unverified plain STEP child + verified native sibling
    //    MUST fail closed across parent Full, LDR, Manifest, and BOM!
    let mut sub_unver = AssemblyDocument::empty("RigidSubWithPlainStep");
    sub_unver.add_part_component(
        "VerifiedCube",
        "ST-10",
        build_native_box(
            "SteelCube",
            [10.0, 10.0, 10.0],
            MaterialKind::AlloySteel42CrMo4,
        ),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.5; 3],
    );
    sub_unver.add_step_component(
        "UnverifiedNestedStep",
        "PL-NEST",
        plain_step,
        [150.0, 0.0, 0.0],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let mut top_rigid = AssemblyDocument::empty("TopRigidWithUnverifiedChild");
    top_rigid.add_subassembly_component(
        "RigidSub", "SUB-R", sub_unver, [0.0; 3], [0.0; 3], true, [0.6; 3],
    );
    let full_nested = top_rigid.solve_and_build(0.45);
    let ldr_nested = top_rigid.solve_and_build_lightweight(0.45, Some(&ldr_cache));
    let mf_nested = top_rigid.build_lightweight(0.45);
    for (label, out) in [("nested_full", &full_nested), ("nested_ldr", &ldr_nested)] {
        assert!(
            !out.all_materials_verified,
            "[{label}] nested unverified child must fail closed"
        );
        assert_eq!(out.verified_total_mass_grams, None);
        assert_eq!(out.verified_center_of_gravity_mm, None);
        assert!(!out.unverified_material_components.is_empty());
        assert!(out
            .bom
            .iter()
            .any(|b| b.part_number == "PL-NEST" && !b.is_mass_verified()));
    }
    assert!(full_nested.verified_per_leaf_materials().is_err());
    assert!(!mf_nested.all_materials_verified);
    assert_eq!(mf_nested.verified_total_mass_grams, None);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p0a_assembly_drawing_svg_pdf_dxf_and_checked_mass_vs_geometry_exports() {
    let _cache_guard = lock_global_cache_test();
    let dir = temp_lab_dir("drawing_and_exports");
    let (alu_doc, alu_out) = load_dn110_alu();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 solid");

    let plain_step = dir.join("drw_plain.step");
    alu_solid.export_step(&plain_step).expect("export plain");
    let sem_step = dir.join("drw_sem_alu.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &sem_step).expect("export sem");

    // 1. Unverified plain STEP assembly -> Drawing SVG/PDF/DXF show "UNBEKANNT / N/A"
    //    (ZERO "0.0 g", ZERO "0 g", ZERO "1625.5 g"), approval blocked fail-closed,
    //    mass-dependent exports fail closed leaving existing sentinels untouched,
    //    while geometry-only STEP/STL and draft drawing exports still succeed!
    let mut asm_unver = AssemblyDocument::empty("UnverifiedPlainAsm");
    asm_unver.add_step_component(
        "PlainFlange",
        "DN110-PL",
        plain_step,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let out_unver = asm_unver.solve_and_build(0.35);
    assert!(!out_unver.all_materials_verified);
    assert!(!out_unver.has_blocking_errors());

    let drw_unver =
        generate_assembly_drawing(&asm_unver.name, &out_unver, None).expect("draft asm drawing");
    assert!(!drw_unver.mass_verified);
    assert_eq!(
        drw_unver.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(!drw_unver.approval_valid);
    assert!(drw_unver.approval_invalidation_reason.is_some());

    // Attempting to approve unverified assembly drawing MUST fail closed!
    let mut approve_cfg = drw_unver.config.clone();
    let checklist = DrawingApprovalChecklist {
        dimensions_verified: true,
        tolerances_verified: true,
        material_verified: true,
    };
    let approve_res = approve_cfg.approve_for_manufacturing_with_identity(
        "M. Pruefer",
        "2026-12-29",
        "Attempt unverified signoff",
        checklist.clone(),
        drw_unver.source_identity.as_ref().expect("source identity"),
    );
    assert!(
        approve_res.is_err(),
        "manufacturing approval must fail closed for unverified assembly materials"
    );

    // SVG, PDF, DXF title block & BOM table assertions
    let pdf_unver = String::from_utf8_lossy(&export_drawing_pdf(&drw_unver)).into_owned();
    let dxf_unver = export_drawing_dxf(&drw_unver);
    for (fmt, text) in [
        ("SVG", drw_unver.svg.as_str()),
        ("PDF", pdf_unver.as_str()),
        ("DXF", dxf_unver.as_str()),
    ] {
        assert!(
            text.contains("UNBEKANNT / N/A"),
            "[{fmt}] unverified assembly drawing must display UNBEKANNT / N/A"
        );
        assert!(
            !text.contains("0.0 g")
                && !text.contains("| 0 g")
                && !text.contains("1625.5 g")
                && !text.contains("1626 g"),
            "[{fmt}] unverified assembly drawing must NEVER emit '0.0 g', '0 g', or Steel '1625.5 g'"
        );
    }
    let csv_unver = bom_to_csv(&out_unver.bom);
    assert!(csv_unver.contains("UNBEKANNT / N/A"));
    assert!(!csv_unver.contains("1625.5"));

    // Mass-dependent checked exports MUST fail closed and leave pre-existing sentinel untouched!
    let sentinel = b"SENTINEL_EXISTING_DATA_MUST_REMAIN_UNTOUCHED";
    let bom_csv_path = dir.join("sentinel_bom.csv");
    let bom_json_path = dir.join("sentinel_bom.json");
    let urdf_path = dir.join("sentinel_bot.urdf");
    let fresh_bom_path = dir.join("must_not_be_created_bom.csv");
    std::fs::write(&bom_csv_path, sentinel).expect("write csv sentinel");
    std::fs::write(&bom_json_path, sentinel).expect("write json sentinel");
    std::fs::write(&urdf_path, sentinel).expect("write urdf sentinel");

    assert!(out_unver.export_bom_csv_checked(&bom_csv_path).is_err());
    assert!(out_unver.export_bom_json_checked(&bom_json_path).is_err());
    assert!(out_unver.export_urdf(&asm_unver, &urdf_path).is_err());
    assert!(out_unver.export_bom_csv_checked(&fresh_bom_path).is_err());
    assert_eq!(std::fs::read(&bom_csv_path).unwrap(), sentinel);
    assert_eq!(std::fs::read(&bom_json_path).unwrap(), sentinel);
    assert_eq!(std::fs::read(&urdf_path).unwrap(), sentinel);
    assert!(
        !fresh_bom_path.exists(),
        "0 bytes written on fail-closed reject"
    );

    // Geometry-only assembly STEP & STL exports MUST STILL SUCCEED!
    let geom_step = dir.join("unver_geom_only.step");
    let geom_stl = dir.join("unver_geom_only.stl");
    out_unver
        .export_assembly_step(&geom_step, &asm_unver.name)
        .expect("geometry-only assembly STEP export must stay allowed");
    out_unver
        .compound_solid
        .as_ref()
        .expect("compound solid")
        .export_stl(&geom_stl, 0.35)
        .expect("geometry-only assembly STL export must stay allowed");
    assert!(std::fs::metadata(&geom_step).unwrap().len() > 500);
    assert!(std::fs::metadata(&geom_stl).unwrap().len() > 500);

    // 2. Verified Alu DN110 assembly -> Drawing SVG/PDF/DXF print "559.1 g", draft approval=false,
    //    explicit manufacturing approval succeeds, and checked mass exports succeed!
    let mut asm_alu = AssemblyDocument::empty("VerifiedAluAsm");
    asm_alu.add_step_component(
        "AluFlange",
        "DN110-AL",
        sem_step,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let out_alu = asm_alu.solve_and_build(0.35);
    assert!(out_alu.all_materials_verified);
    let drw_alu_draft =
        generate_assembly_drawing(&asm_alu.name, &out_alu, None).expect("verified draft drw");
    assert!(drw_alu_draft.mass_verified);
    assert_eq!(
        drw_alu_draft.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    assert!(
        !drw_alu_draft.approval_valid,
        "draft drawing is not yet signed off"
    );

    let pdf_alu = String::from_utf8_lossy(&export_drawing_pdf(&drw_alu_draft)).into_owned();
    let dxf_alu = export_drawing_dxf(&drw_alu_draft);
    for (fmt, text) in [
        ("SVG", drw_alu_draft.svg.as_str()),
        ("PDF", pdf_alu.as_str()),
        ("DXF", dxf_alu.as_str()),
    ] {
        assert!(
            text.contains("559.1 g"),
            "[{fmt}] verified Alu DN110 assembly drawing must print '559.1 g'"
        );
        assert!(
            !text.contains("UNBEKANNT / N/A") && !text.contains("1625.5 g"),
            "[{fmt}] verified Alu drawing must not display UNBEKANNT or fake Steel"
        );
    }

    let mut signed_cfg = drw_alu_draft.config.clone();
    signed_cfg
        .approve_for_manufacturing_with_identity(
            "M. Pruefer",
            "2026-12-29",
            "Verified Alu DN110 signoff",
            checklist,
            drw_alu_draft
                .source_identity
                .as_ref()
                .expect("verified source identity"),
        )
        .expect("verified assembly drawing approval must succeed");
    let drw_alu_signed = generate_assembly_drawing(&asm_alu.name, &out_alu, Some(&signed_cfg))
        .expect("signed asm drw");
    assert!(drw_alu_signed.approval_valid);

    let ok_csv = dir.join("verified_bom.csv");
    let ok_json = dir.join("verified_bom.json");
    let ok_urdf = dir.join("verified_bot.urdf");
    assert!(out_alu.export_bom_csv_checked(&ok_csv).is_ok());
    assert!(out_alu.export_bom_json_checked(&ok_json).is_ok());
    assert!(out_alu.export_urdf(&asm_alu, &ok_urdf).is_ok());
    assert!(std::fs::read_to_string(&ok_csv).unwrap().contains("559.1"));

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn p1b_content_bound_step_cache_same_size_same_mtime_concurrent_swap_and_warm_hit() {
    let _cache_guard = lock_global_cache_test();
    let dir = temp_lab_dir("p1b_content_cache");
    let ldr_cache = dir.join("ldr_cache");

    let (alu_doc, alu_out) = load_dn110_alu();
    let (fl_doc, fl_out) = build_sample_flange_steel();
    let old_vol = alu_out.mass_props.volume_mm3;
    let new_vol = fl_out.mass_props.volume_mm3;

    let raw_old_path = dir.join("raw_old_alu.step");
    let raw_new_path = dir.join("raw_new_steel.step");
    export_step_with_semantic_material(&alu_doc, alu_out.solid.as_ref().unwrap(), &raw_old_path)
        .expect("export old");
    export_step_with_semantic_material(&fl_doc, fl_out.solid.as_ref().unwrap(), &raw_new_path)
        .expect("export new");
    let raw_old = std::fs::read(&raw_old_path).expect("read old");
    let raw_new = std::fs::read(&raw_new_path).expect("read new");
    let target_len = raw_old.len().max(raw_new.len()).max(179_852);
    let padded_old = pad_step_to_len(&raw_old, target_len);
    let padded_new = pad_step_to_len(&raw_new, target_len);
    let old_sha = sha256_hex(&padded_old);
    let new_sha = sha256_hex(&padded_new);
    assert_ne!(old_sha, new_sha);

    let swap_step = dir.join("same_size_same_mtime.step");
    std::fs::write(&swap_step, &padded_old).expect("write old padded");
    let orig_mtime = std::fs::metadata(&swap_step)
        .expect("meta old")
        .modified()
        .expect("mtime old");

    let mut asm = AssemblyDocument::empty("SameSizeSameMtimeAsm");
    asm.add_step_component(
        "SwapPart",
        "SW-01",
        swap_step.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );

    // 1. Cold build populates BOTH full in-memory cache and disk LDR cache
    let full_1 = asm.solve_and_build(0.35);
    let ldr_1 = asm.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_1 = asm.build_lightweight(0.35);
    assert!((full_1.components[0].volume_mm3 - old_vol).abs() < 1.0);
    assert!((ldr_1.components[0].volume_mm3 - old_vol).abs() < 1.0);
    assert_eq!(
        full_1.component_parts[0].verified_material,
        Some(MaterialKind::Aluminum6061)
    );
    assert!(mf_1.all_materials_verified);

    // 2. Positive warm-cache control when bytes are UNCHANGED
    let (_, hits_before, misses_before) = assembly_solid_cache_stats();
    let full_warm = asm.solve_and_build(0.35);
    let (_, hits_after, misses_after) = assembly_solid_cache_stats();
    assert!(
        hits_after > hits_before && misses_after == misses_before,
        "unchanged STEP bytes must hit full warm cache (hits {hits_before}->{hits_after}, misses {misses_before}->{misses_after})"
    );
    assert!((full_warm.components[0].volume_mm3 - old_vol).abs() < 1.0);

    let ldr_warm = asm.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    assert!(
        ldr_warm
            .diagnostics
            .iter()
            .any(|d| d.contains("1 Disk-Hits / 0 Misses")),
        "unchanged STEP bytes must hit disk LDR cache: {:?}",
        ldr_warm.diagnostics
    );

    // Also warm up an EmbeddedPart referencing `swap_step` before replacement
    let (emb_doc, _) =
        PartDocument::import_from_cad_file(&swap_step, 0.25).expect("import embedded swap");
    let mut asm_emb = AssemblyDocument::empty("EmbeddedSameSizeSwap");
    asm_emb.add_part_component(
        "EmbSwap", "ES-1", emb_doc, [0.0; 3], [0.0; 3], true, [0.7; 3],
    );
    let emb_full_1 = asm_emb.solve_and_build(0.35);
    let emb_ldr_1 = asm_emb.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let emb_mf_1 = asm_emb.build_lightweight(0.35);
    assert!((emb_full_1.components[0].volume_mm3 - old_vol).abs() < 1.0);
    assert!((emb_ldr_1.components[0].volume_mm3 - old_vol).abs() < 1.0);
    assert!(emb_mf_1.all_materials_verified);

    // 3. Replace `swap_step` with IDENTICAL byte length (`target_len >= 179_852`) AND IDENTICAL `mtime`!
    std::fs::write(&swap_step, &padded_new).expect("write new padded");
    std::fs::OpenOptions::new()
        .write(true)
        .open(&swap_step)
        .expect("open for mtime")
        .set_modified(orig_mtime)
        .expect("restore identical mtime");
    let meta_after = std::fs::metadata(&swap_step).expect("meta after");
    assert_eq!(meta_after.len() as usize, target_len);
    assert_eq!(meta_after.modified().expect("mtime after"), orig_mtime);

    // Direct StepFile: BOTH full warm-cache AND disk LDR warm-cache AND manifest MUST immediately
    // reflect new geometry `208,317.35 mm³` and new Steel material (NEVER stale `207,070.11 mm³`!)
    let full_2 = asm.solve_and_build(0.35);
    let ldr_2 = asm.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_2 = asm.build_lightweight(0.35);
    assert!(
        (full_2.components[0].volume_mm3 - new_vol).abs() < 1.5,
        "full warm-cache returned stale volume {:.4} instead of {:.4}",
        full_2.components[0].volume_mm3,
        new_vol
    );
    assert!(
        (ldr_2.components[0].volume_mm3 - new_vol).abs() < 1.5,
        "disk LDR warm-cache returned stale volume {:.4} instead of {:.4}",
        ldr_2.components[0].volume_mm3,
        new_vol
    );
    assert_eq!(
        full_2.component_parts[0].verified_material,
        Some(MaterialKind::AlloySteel42CrMo4)
    );
    assert_eq!(
        full_2.component_parts[0].source_sha256.as_deref(),
        Some(new_sha.as_str())
    );
    assert_eq!(
        ldr_2.components[0].verified_material,
        Some(MaterialKind::AlloySteel42CrMo4)
    );
    assert_eq!(
        mf_2.instances[0].verified_material,
        Some(MaterialKind::AlloySteel42CrMo4)
    );
    assert_ne!(mf_1.instances[0].content_key, mf_2.instances[0].content_key);

    // EmbeddedPart referencing `swap_step`: full, LDR warm-cache, and manifest MUST ALSO update
    // geometry to `208,317.35 mm³` AND fail closed due to linked source drift!
    let emb_full_2 = asm_emb.solve_and_build(0.35);
    let emb_ldr_2 = asm_emb.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let emb_mf_2 = asm_emb.build_lightweight(0.35);
    assert!((emb_full_2.components[0].volume_mm3 - new_vol).abs() < 1.5);
    assert!((emb_ldr_2.components[0].volume_mm3 - new_vol).abs() < 1.5);
    assert!(!emb_full_2.all_materials_verified && emb_full_2.has_any_material_source_drift());
    assert!(!emb_ldr_2.all_materials_verified && emb_ldr_2.has_any_material_source_drift());
    assert!(!emb_mf_2.all_materials_verified && emb_mf_2.instances[0].source_drift_detected);

    // 4. Sidecar-only addition/tamper invalidates cache even when STEP bytes & mtime are unchanged!
    let sc_only_step = dir.join("sidecar_invalidation.step");
    alu_out
        .solid
        .as_ref()
        .unwrap()
        .export_step(&sc_only_step)
        .expect("export plain for sidecar test");
    let mut asm_sc = AssemblyDocument::empty("SidecarCacheInv");
    asm_sc.add_step_component(
        "ScPart",
        "SC-1",
        sc_only_step.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let sc_before = asm_sc.solve_and_build(0.35);
    let sc_ldr_before = asm_sc.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    assert!(!sc_before.all_materials_verified);
    assert!(!sc_ldr_before.all_materials_verified);

    write_valid_sidecar(
        &sc_only_step,
        old_vol,
        alu_out.mass_props.num_faces,
        MaterialKind::Aluminum6061,
    );
    let sc_after = asm_sc.solve_and_build(0.35);
    let sc_ldr_after = asm_sc.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    assert!(sc_after.all_materials_verified);
    assert_eq!(
        sc_after.component_parts[0].material_status,
        MaterialAssignmentStatus::ImportedSidecarVerified
    );
    assert!(sc_ldr_after.all_materials_verified);
    assert_eq!(
        sc_ldr_after.components[0].material_status,
        MaterialAssignmentStatus::ImportedSidecarVerified
    );

    // 5. Concurrent swap fail-safe: imported OCCT geometry and parsed semantic material MUST
    //    always belong to the EXACT SAME immutable byte snapshot (zero torn hybrid builds!).
    let conc_step = dir.join("concurrent_swap.step");
    std::fs::write(&conc_step, &padded_old).expect("seed concurrent step");
    let conc_tmp_a = dir.join("conc_tmp_a.step");
    let conc_tmp_b = dir.join("conc_tmp_b.step");
    let stop = Arc::new(AtomicBool::new(false));
    let stop_w = Arc::clone(&stop);
    let conc_step_w = conc_step.clone();
    let padded_old_w = padded_old.clone();
    let padded_new_w = padded_new.clone();

    let writer = std::thread::spawn(move || {
        let mut toggle = false;
        while !stop_w.load(Ordering::Relaxed) {
            let (tmp, bytes) = if toggle {
                (&conc_tmp_a, &padded_old_w)
            } else {
                (&conc_tmp_b, &padded_new_w)
            };
            if std::fs::write(tmp, bytes).is_ok() {
                let _ = std::fs::rename(tmp, &conc_step_w);
            }
            toggle = !toggle;
        }
    });

    let mut asm_conc = AssemblyDocument::empty("ConcurrentSwapAsm");
    asm_conc.add_step_component(
        "ConcPart",
        "CC-1",
        conc_step.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );

    let mut checked_ok = 0usize;
    for _ in 0..8 {
        let out = asm_conc.solve_and_build(0.45);
        if out.component_parts.len() == 1 {
            let p = &out.component_parts[0];
            let vol = out.components[0].volume_mm3;
            let mat = p.authoritative_material().expect("semantic material");
            let sha = p.source_sha256.as_deref().expect("source_sha256");
            if sha == old_sha {
                assert_eq!(mat, MaterialKind::Aluminum6061, "torn Alu/Steel state!");
                assert!(
                    (vol - old_vol).abs() < 1.5,
                    "torn geometry for old_sha: vol={vol:.4} vs old={old_vol:.4}"
                );
            } else if sha == new_sha {
                assert_eq!(
                    mat,
                    MaterialKind::AlloySteel42CrMo4,
                    "torn Steel/Alu state!"
                );
                assert!(
                    (vol - new_vol).abs() < 1.5,
                    "torn geometry for new_sha: vol={vol:.4} vs new={new_vol:.4}"
                );
            } else {
                panic!("unexpected source_sha256 during concurrent swap: {sha}");
            }
            checked_ok += 1;
        }
    }
    stop.store(true, Ordering::Relaxed);
    let _ = writer.join();
    assert!(
        checked_ok >= 4,
        "expected >= 4 consistent concurrent builds, got {checked_ok}"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn c19c4_case_a_embedded_native_dn110_override_clear_and_drawing_invalidation() {
    let _cache_guard = lock_global_cache_test();
    let dir = temp_lab_dir("c19c4_case_a");
    let ldr_cache = dir.join("ldr_cache");
    let (alu_doc, alu_out) = load_dn110_alu();
    let expected_alu_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();
    let expected_steel_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::AlloySteel42CrMo4.density_g_cm3();
    assert!(
        (expected_alu_g - 559.089296).abs() < 0.05,
        "expected Alu DN110 mass ~559.089296 g, got {expected_alu_g:.6}"
    );
    assert!(
        (expected_steel_g - 1_625.500360).abs() < 0.10,
        "expected Steel DN110 mass ~1625.500360 g, got {expected_steel_g:.6}"
    );

    let mut asm = AssemblyDocument::empty("C19C4_CaseA_EmbeddedNativeDN110");
    let cid = asm.add_part_component(
        "DN110_NativeAlu",
        "DN110-AL",
        alu_doc,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.72, 0.76, 0.81],
    );

    // 1. Initial state: Aluminum6061 (559.089296 g), ExplicitUserAssigned
    let out_init = asm.solve_and_build(0.35);
    assert!(out_init.all_materials_verified);
    let init_mass = out_init
        .verified_total_mass_grams
        .expect("initial verified Alu mass");
    assert!(
        (init_mass - expected_alu_g).abs() < 0.2,
        "initial Alu mass mismatch: got {init_mass:.6} g, expected {expected_alu_g:.6} g"
    );
    assert_eq!(
        out_init.component_parts[0].verified_material,
        Some(MaterialKind::Aluminum6061)
    );
    assert_eq!(
        out_init.component_parts[0].material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    let drw_init = generate_assembly_drawing(&asm.name, &out_init, None).expect("init asm drw");
    let id_init = drw_init
        .source_identity
        .as_ref()
        .expect("init drawing identity")
        .combined_identity_sha256
        .clone();

    // 2. Explicit component override -> 42CrMo4 (1,625.500360 g) + valid Steel drawing approval
    let bound_opt = asm
        .assign_component_material_explicit(cid, MaterialKind::AlloySteel42CrMo4)
        .expect("assign explicit Steel override on embedded native DN110");
    assert!(
        bound_opt.is_none(),
        "pure native embedded part has no external linked CAD source SHA"
    );

    let out_steel = asm.solve_and_build(0.35);
    assert!(out_steel.all_materials_verified);
    let steel_mass = out_steel
        .verified_total_mass_grams
        .expect("overridden Steel verified mass");
    assert!(
        (steel_mass - expected_steel_g).abs() < 0.3,
        "overridden Steel mass mismatch: got {steel_mass:.6} g, expected {expected_steel_g:.6} g"
    );
    assert_eq!(
        out_steel.component_parts[0].verified_material,
        Some(MaterialKind::AlloySteel42CrMo4)
    );
    let drw_steel_draft =
        generate_assembly_drawing(&asm.name, &out_steel, None).expect("steel draft asm drw");
    let steel_identity = drw_steel_draft
        .source_identity
        .as_ref()
        .expect("steel drawing identity");
    assert_ne!(
        steel_identity.combined_identity_sha256, id_init,
        "assembly drawing identity MUST change when material override is applied"
    );

    let checklist = DrawingApprovalChecklist {
        dimensions_verified: true,
        tolerances_verified: true,
        material_verified: true,
    };
    let mut steel_signed_cfg = drw_steel_draft.config.clone();
    steel_signed_cfg
        .approve_for_manufacturing_with_identity(
            "M. Pruefer",
            "2026-12-30",
            "Synthetic Steel override signoff",
            checklist,
            steel_identity,
        )
        .expect("Steel override assembly drawing approval must succeed");
    let drw_steel_signed =
        generate_assembly_drawing(&asm.name, &out_steel, Some(&steel_signed_cfg))
            .expect("signed steel asm drw");
    assert!(
        drw_steel_signed.approval_valid,
        "Steel override drawing approval must be valid while Steel override is active"
    );

    // 3. Clear component override -> MUST revert to Aluminum6061 (559.089296 g),
    //    preserve untouched embedded part.material == Aluminum6061, and invalidate Steel approval!
    assert!(asm.clear_component_material_override(cid));

    let embedded_part_mat = match &asm.components[0].source {
        ComponentSource::EmbeddedPart(p) => p.material,
        other => panic!("expected EmbeddedPart, got {other:?}"),
    };
    let out_cleared = asm.solve_and_build(0.35);
    let ldr_cold_cleared = asm.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let ldr_hot_cleared = asm.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_cleared = asm.build_lightweight(0.35);
    let drw_after_clear =
        generate_assembly_drawing(&asm.name, &out_cleared, Some(&steel_signed_cfg))
            .expect("post-clear asm drw");

    let cleared_mass = out_cleared.verified_total_mass_grams.unwrap_or(-1.0);
    assert!(
        (cleared_mass - expected_alu_g).abs() < 0.2
            && embedded_part_mat == MaterialKind::Aluminum6061
            && !drw_after_clear.approval_valid,
        "Case A clear_component_material_override FAILED: cleared_mass={cleared_mass:.6} g (expected {expected_alu_g:.6} g), verified_material={:?}, embedded_part.material={embedded_part_mat:?} (expected Aluminum6061), steel_drawing_approval_valid={} (expected false)",
        out_cleared.component_parts[0].verified_material,
        drw_after_clear.approval_valid
    );
    assert_eq!(
        out_cleared.component_parts[0].verified_material,
        Some(MaterialKind::Aluminum6061)
    );
    assert_eq!(
        out_cleared.component_parts[0].material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert!(out_cleared.verified_center_of_gravity_mm.is_some());
    assert!(drw_after_clear.approval_invalidation_reason.is_some());
    assert_ne!(
        drw_after_clear
            .source_identity
            .as_ref()
            .expect("post-clear identity")
            .combined_identity_sha256,
        steel_identity.combined_identity_sha256,
        "drawing identity MUST change back on clear"
    );

    // LDR cold/hot & Manifest MUST all match restored Alu mass
    for (label, out) in [
        ("ldr_cold", &ldr_cold_cleared),
        ("ldr_hot", &ldr_hot_cleared),
    ] {
        assert!(out.all_materials_verified, "[{label}] must verify Alu");
        assert!(
            (out.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2,
            "[{label}] mass mismatch after clear: {:?}",
            out.verified_total_mass_grams
        );
        assert_eq!(
            out.components[0].verified_material,
            Some(MaterialKind::Aluminum6061)
        );
    }
    assert!(mf_cleared.all_materials_verified);
    assert!((mf_cleared.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);
    assert_eq!(
        mf_cleared.instances[0].verified_material,
        Some(MaterialKind::Aluminum6061)
    );

    // Checked mass exports succeed with Aluminum6061 after clear!
    let bom_csv = dir.join("case_a_cleared_bom.csv");
    let bom_json = dir.join("case_a_cleared_bom.json");
    let urdf_path = dir.join("case_a_cleared.urdf");
    assert!(out_cleared.export_bom_csv_checked(&bom_csv).is_ok());
    assert!(out_cleared.export_bom_json_checked(&bom_json).is_ok());
    assert!(out_cleared.export_urdf(&asm, &urdf_path).is_ok());
    let csv_txt = std::fs::read_to_string(&bom_csv).expect("read case A csv");
    assert!(
        csv_txt.contains("Aluminum") || csv_txt.contains("6061") || csv_txt.contains("559.1"),
        "Case A cleared BOM CSV must reflect Aluminum6061 (559.1 g): {csv_txt}"
    );
    assert!(
        !csv_txt.contains("42CrMo4") && !csv_txt.contains("1625.5"),
        "Case A cleared BOM CSV must not retain Steel: {csv_txt}"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn c19c4_case_b_embedded_plain_step_override_clear_and_fail_closed_exports() {
    let _cache_guard = lock_global_cache_test();
    let dir = temp_lab_dir("c19c4_case_b");
    let ldr_cache = dir.join("ldr_cache");
    let (_alu_doc, alu_out) = load_dn110_alu();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 solid");
    let expected_steel_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::AlloySteel42CrMo4.density_g_cm3();
    assert!(
        (expected_steel_g - 1_625.500360).abs() < 0.10,
        "expected Steel DN110 mass ~1625.500360 g, got {expected_steel_g:.6}"
    );

    // Export plain DN110 STEP (no semantic material, no sidecar)
    let plain_step = dir.join("dn110_plain_embedded.step");
    alu_solid
        .export_step(&plain_step)
        .expect("export plain DN110 STEP");
    let (plain_part_doc, _) =
        PartDocument::import_from_cad_file(&plain_step, 0.25).expect("import plain STEP part");
    assert_eq!(
        plain_part_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    let mut asm = AssemblyDocument::empty("C19C4_CaseB_EmbeddedPlainSTEP");
    let cid = asm.add_part_component(
        "DN110_EmbeddedPlain",
        "DN110-EPL",
        plain_part_doc,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.65, 0.68, 0.72],
    );

    // 1. Initial state: UnassignedUnknown, verified_mass == None
    let out_init = asm.solve_and_build(0.35);
    assert!(!out_init.all_materials_verified);
    assert_eq!(out_init.verified_total_mass_grams, None);
    assert_eq!(out_init.verified_center_of_gravity_mm, None);
    assert_eq!(
        out_init.component_parts[0].material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(
        !out_init.has_blocking_errors(),
        "geometry must remain editable when material is UnassignedUnknown"
    );

    // 2. Explicit component override -> 42CrMo4 (1,625.500360 g), bound SHA-256 present, valid Steel approval
    let bound_sha = asm
        .assign_component_material_explicit(cid, MaterialKind::AlloySteel42CrMo4)
        .expect("assign explicit Steel override on embedded plain STEP")
        .expect("linked embedded STEP override must return bound SHA-256");
    assert_eq!(bound_sha.len(), 64);
    assert_eq!(
        asm.component_material_source_bindings
            .get(&cid)
            .map(String::as_str),
        Some(bound_sha.as_str())
    );

    let out_steel = asm.solve_and_build(0.35);
    assert!(out_steel.all_materials_verified);
    let steel_mass = out_steel
        .verified_total_mass_grams
        .expect("overridden Steel mass");
    assert!(
        (steel_mass - expected_steel_g).abs() < 0.3,
        "overridden Steel mass mismatch: got {steel_mass:.6} g, expected {expected_steel_g:.6} g"
    );
    assert_eq!(
        out_steel.component_parts[0].verified_material,
        Some(MaterialKind::AlloySteel42CrMo4)
    );
    assert_eq!(
        out_steel.component_parts[0].material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );

    let drw_steel_draft =
        generate_assembly_drawing(&asm.name, &out_steel, None).expect("steel draft asm drw");
    let steel_identity = drw_steel_draft
        .source_identity
        .as_ref()
        .expect("steel drawing identity");
    let checklist = DrawingApprovalChecklist {
        dimensions_verified: true,
        tolerances_verified: true,
        material_verified: true,
    };
    let mut steel_signed_cfg = drw_steel_draft.config.clone();
    steel_signed_cfg
        .approve_for_manufacturing_with_identity(
            "M. Pruefer",
            "2026-12-30",
            "Synthetic Steel override signoff on embedded plain STEP",
            checklist,
            steel_identity,
        )
        .expect("Steel override drawing approval must succeed");
    let drw_steel_signed =
        generate_assembly_drawing(&asm.name, &out_steel, Some(&steel_signed_cfg))
            .expect("signed steel asm drw");
    assert!(drw_steel_signed.approval_valid);

    // 3. Clear component override -> MUST revert to UnassignedUnknown, verified_mass == None,
    //    all_materials_verified == false, embedded part.material_status == UnassignedUnknown,
    //    drawing approval_valid == false, drawing shows "UNBEKANNT / N/A", checked exports fail-closed,
    //    and geometry remains editable!
    assert!(asm.clear_component_material_override(cid));
    assert!(!asm.component_material_source_bindings.contains_key(&cid));

    let embedded_part_status = match &asm.components[0].source {
        ComponentSource::EmbeddedPart(p) => p.material_status,
        other => panic!("expected EmbeddedPart, got {other:?}"),
    };
    let out_cleared = asm.solve_and_build(0.35);
    let ldr_cold_cleared = asm.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let ldr_hot_cleared = asm.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let mf_cleared = asm.build_lightweight(0.35);
    let drw_after_clear =
        generate_assembly_drawing(&asm.name, &out_cleared, Some(&steel_signed_cfg))
            .expect("post-clear asm drw");

    assert!(
        !out_cleared.all_materials_verified
            && out_cleared.verified_total_mass_grams.is_none()
            && out_cleared.component_parts[0].material_status
                == MaterialAssignmentStatus::UnassignedUnknown
            && embedded_part_status == MaterialAssignmentStatus::UnassignedUnknown
            && !drw_after_clear.approval_valid,
        "Case B clear_component_material_override FAILED: all_materials_verified={}, verified_total_mass_grams={:?} (expected None), leaf_status={:?} (expected UnassignedUnknown), embedded_part.material_status={embedded_part_status:?} (expected UnassignedUnknown), steel_drawing_approval_valid={} (expected false)",
        out_cleared.all_materials_verified,
        out_cleared.verified_total_mass_grams,
        out_cleared.component_parts[0].material_status,
        drw_after_clear.approval_valid
    );
    assert_eq!(out_cleared.verified_center_of_gravity_mm, None);
    assert_eq!(out_cleared.total_mass_grams, 0.0);
    assert!(!out_cleared.has_blocking_errors());
    assert!(out_cleared.compound_solid.is_some());
    assert!(drw_after_clear.approval_invalidation_reason.is_some());
    assert!(!drw_after_clear.mass_verified);
    assert_eq!(
        drw_after_clear.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    // SVG / PDF / DXF MUST show "UNBEKANNT / N/A" and NEVER "1625.5 g"
    let pdf_after = String::from_utf8_lossy(&export_drawing_pdf(&drw_after_clear)).into_owned();
    let dxf_after = export_drawing_dxf(&drw_after_clear);
    for (fmt, text) in [
        ("SVG", drw_after_clear.svg.as_str()),
        ("PDF", pdf_after.as_str()),
        ("DXF", dxf_after.as_str()),
    ] {
        assert!(
            text.contains("UNBEKANNT / N/A"),
            "[{fmt}] Case B post-clear drawing must show 'UNBEKANNT / N/A'"
        );
        assert!(
            !text.contains("1625.5 g") && !text.contains("1626 g"),
            "[{fmt}] Case B post-clear drawing must NEVER retain Steel '1625.5 g'"
        );
    }

    // LDR cold/hot & Manifest MUST all fail closed after clear
    for (label, out) in [
        ("ldr_cold", &ldr_cold_cleared),
        ("ldr_hot", &ldr_hot_cleared),
    ] {
        assert!(!out.all_materials_verified, "[{label}] must fail closed");
        assert_eq!(out.verified_total_mass_grams, None);
        assert_eq!(out.verified_center_of_gravity_mm, None);
        assert_eq!(
            out.components[0].material_status,
            MaterialAssignmentStatus::UnassignedUnknown
        );
    }
    assert!(!mf_cleared.all_materials_verified);
    assert_eq!(mf_cleared.verified_total_mass_grams, None);
    assert_eq!(
        mf_cleared.instances[0].material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    // Checked mass exports MUST fail closed leaving pre-existing sentinel byte-identical,
    // while geometry-only STEP/STL exports remain usable!
    let sentinel = b"C19C4_CASE_B_SENTINEL_UNTOUCHED";
    let bom_csv = dir.join("case_b_sentinel.csv");
    let bom_json = dir.join("case_b_sentinel.json");
    let urdf_path = dir.join("case_b_sentinel.urdf");
    std::fs::write(&bom_csv, sentinel).expect("write csv sentinel");
    std::fs::write(&bom_json, sentinel).expect("write json sentinel");
    std::fs::write(&urdf_path, sentinel).expect("write urdf sentinel");

    assert!(out_cleared.export_bom_csv_checked(&bom_csv).is_err());
    assert!(out_cleared.export_bom_json_checked(&bom_json).is_err());
    assert!(out_cleared.export_urdf(&asm, &urdf_path).is_err());
    assert_eq!(std::fs::read(&bom_csv).unwrap(), sentinel);
    assert_eq!(std::fs::read(&bom_json).unwrap(), sentinel);
    assert_eq!(std::fs::read(&urdf_path).unwrap(), sentinel);

    let geom_step = dir.join("case_b_geom_only.step");
    let geom_stl = dir.join("case_b_geom_only.stl");
    out_cleared
        .export_assembly_step(&geom_step, &asm.name)
        .expect("geometry-only STEP export must remain usable");
    out_cleared
        .compound_solid
        .as_ref()
        .expect("compound solid")
        .export_stl(&geom_stl, 0.35)
        .expect("geometry-only STL export must remain usable");
    assert!(std::fs::metadata(&geom_step).unwrap().len() > 500);
    assert!(std::fs::metadata(&geom_stl).unwrap().len() > 500);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn c19c4_case_a_and_b_all_three_modes_hcasm_roundtrip_subassembly_reparent_and_compact_snapshot() {
    let _cache_guard = lock_global_cache_test();
    let dir = temp_lab_dir("c19c4_downstream_matrix");
    let ldr_cache = dir.join("ldr_cache");
    let (alu_doc, alu_out) = load_dn110_alu();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 solid");
    let expected_alu_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::Aluminum6061.density_g_cm3();
    let expected_steel_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::AlloySteel42CrMo4.density_g_cm3();

    let plain_step = dir.join("matrix_dn110_plain.step");
    alu_solid.export_step(&plain_step).expect("export plain");

    // -------------------------------------------------------------------------
    // 1. Case A: Full, LDR (cold & hot), Manifest BEFORE / DURING / AFTER clear
    //    + `.hcasm` save/reload roundtrip (saved while overridden AND saved after clear)
    //    + CompactAssemblySnapshot Undo/Redo with PartInternPool sharing!
    // -------------------------------------------------------------------------
    let mut asm_a = AssemblyDocument::empty("MatrixCaseA");
    let cid_a = asm_a.add_part_component(
        "DN110_Alu",
        "DN110-AL",
        alu_doc.clone(),
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let mut pool_a = PartInternPool::new();
    let snap_a_before = asm_a.to_compact_snapshot(&mut pool_a);

    // Before override across all 3 modes
    let a_full_0 = asm_a.solve_and_build(0.35);
    let a_ldr_cold_0 = asm_a.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let a_ldr_hot_0 = asm_a.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let a_mf_0 = asm_a.build_lightweight(0.35);
    for (lbl, out) in [
        ("A_full_0", &a_full_0),
        ("A_ldr_cold_0", &a_ldr_cold_0),
        ("A_ldr_hot_0", &a_ldr_hot_0),
    ] {
        assert!(out.all_materials_verified, "[{lbl}] must verify Alu");
        assert!((out.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);
        assert_eq!(
            out.components[0].verified_material,
            Some(MaterialKind::Aluminum6061)
        );
    }
    assert!(a_mf_0.all_materials_verified);
    assert!((a_mf_0.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);

    // During Steel override across all 3 modes
    assert!(asm_a
        .assign_component_material_explicit(cid_a, MaterialKind::AlloySteel42CrMo4)
        .expect("override Case A")
        .is_none());
    let snap_a_during = asm_a.to_compact_snapshot(&mut pool_a);
    let a_full_1 = asm_a.solve_and_build(0.35);
    let a_ldr_cold_1 = asm_a.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let a_ldr_hot_1 = asm_a.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let a_mf_1 = asm_a.build_lightweight(0.35);
    for (lbl, out) in [
        ("A_full_1", &a_full_1),
        ("A_ldr_cold_1", &a_ldr_cold_1),
        ("A_ldr_hot_1", &a_ldr_hot_1),
    ] {
        assert!(out.all_materials_verified, "[{lbl}] must verify Steel");
        assert!((out.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);
        assert_eq!(
            out.components[0].verified_material,
            Some(MaterialKind::AlloySteel42CrMo4)
        );
    }
    assert!(a_mf_1.all_materials_verified);
    assert!((a_mf_1.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);

    // Save `.hcasm` while override is active, reload, verify Steel & untouched embedded Alu, then clear!
    let hcasm_a_ov = dir.join("case_a_overridden.hcasm");
    asm_a.save_to_file(&hcasm_a_ov).expect("save Case A hcasm");
    let mut reloaded_a =
        AssemblyDocument::load_from_file(&hcasm_a_ov).expect("reload Case A hcasm");
    assert_eq!(
        reloaded_a.components[0].material,
        Some(MaterialKind::AlloySteel42CrMo4)
    );
    match &reloaded_a.components[0].source {
        ComponentSource::EmbeddedPart(p) => assert_eq!(
            p.material,
            MaterialKind::Aluminum6061,
            "reloaded Case A embedded PartDocument must retain untouched Aluminum6061"
        ),
        other => panic!("expected EmbeddedPart, got {other:?}"),
    }
    let rel_a_ov = reloaded_a.solve_and_build(0.35);
    assert!((rel_a_ov.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);
    assert!(reloaded_a.clear_component_material_override(cid_a));
    let rel_a_clr_full = reloaded_a.solve_and_build(0.35);
    let rel_a_clr_ldr = reloaded_a.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let rel_a_clr_mf = reloaded_a.build_lightweight(0.35);
    assert!((rel_a_clr_full.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);
    assert!((rel_a_clr_ldr.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);
    assert!((rel_a_clr_mf.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);

    // Save cleared `.hcasm` and reload -> must stay reverted Alu
    let hcasm_a_clr = dir.join("case_a_cleared.hcasm");
    reloaded_a
        .save_to_file(&hcasm_a_clr)
        .expect("save Case A cleared hcasm");
    let reloaded_a_clr =
        AssemblyDocument::load_from_file(&hcasm_a_clr).expect("reload Case A cleared hcasm");
    assert_eq!(reloaded_a_clr.components[0].material, None);
    let rel_a_clr2 = reloaded_a_clr.solve_and_build(0.35);
    assert!((rel_a_clr2.verified_total_mass_grams.unwrap() - expected_alu_g).abs() < 0.2);

    // Clear original asm_a and verify CompactAssemblySnapshot structural sharing (`live_count == 1`)!
    assert!(asm_a.clear_component_material_override(cid_a));
    let snap_a_after = asm_a.to_compact_snapshot(&mut pool_a);
    assert_eq!(
        pool_a.live_count(),
        1,
        "PartInternPool must share 1 untouched Arc<PartDocument> across Before/During/After snapshots!"
    );
    assert!(
        (snap_a_before
            .to_document()
            .solve_and_build(0.35)
            .verified_total_mass_grams
            .unwrap()
            - expected_alu_g)
            .abs()
            < 0.2
    );
    assert!(
        (snap_a_during
            .to_document()
            .solve_and_build(0.35)
            .verified_total_mass_grams
            .unwrap()
            - expected_steel_g)
            .abs()
            < 0.3
    );
    assert!(
        (snap_a_after
            .to_document()
            .solve_and_build(0.35)
            .verified_total_mass_grams
            .unwrap()
            - expected_alu_g)
            .abs()
            < 0.2
    );

    // -------------------------------------------------------------------------
    // 2. Case B (BOTH `import_from_cad_file` AND manual `FeatureKind::ImportedStep`
    //    leaving `UnassignedUnknown`): All 3 modes BEFORE / DURING / AFTER clear
    //    + `.hcasm` save/reload roundtrip + CompactAssemblySnapshot!
    // -------------------------------------------------------------------------
    let (plain_imported_doc, _) =
        PartDocument::import_from_cad_file(&plain_step, 0.25).expect("import plain STEP");
    let mut manual_plain_doc = PartDocument::empty("ManualPlainStep");
    manual_plain_doc.material_status = MaterialAssignmentStatus::UnassignedUnknown;
    manual_plain_doc.push_feature(
        "ManualImportStep",
        FeatureKind::ImportedStep {
            path: plain_step.clone(),
        },
    );

    for (variant, part_doc) in [
        ("imported_plain", plain_imported_doc),
        ("manual_imported_step", manual_plain_doc),
    ] {
        let mut asm_b = AssemblyDocument::empty(format!("MatrixCaseB_{variant}"));
        let cid_b = asm_b.add_part_component(
            "EmbPlain", "EPL-1", part_doc, [0.0; 3], [0.0; 3], true, [0.6; 3],
        );
        let mut pool_b = PartInternPool::new();
        let snap_b_before = asm_b.to_compact_snapshot(&mut pool_b);

        // Before override: UnassignedUnknown across all 3 modes
        let b_full_0 = asm_b.solve_and_build(0.35);
        let b_ldr_cold_0 = asm_b.solve_and_build_lightweight(0.35, Some(&ldr_cache));
        let b_ldr_hot_0 = asm_b.solve_and_build_lightweight(0.35, Some(&ldr_cache));
        let b_mf_0 = asm_b.build_lightweight(0.35);
        assert!(!b_full_0.all_materials_verified && b_full_0.verified_total_mass_grams.is_none());
        assert!(
            !b_ldr_cold_0.all_materials_verified
                && b_ldr_cold_0.verified_total_mass_grams.is_none()
        );
        assert!(
            !b_ldr_hot_0.all_materials_verified && b_ldr_hot_0.verified_total_mass_grams.is_none()
        );
        assert!(!b_mf_0.all_materials_verified && b_mf_0.verified_total_mass_grams.is_none());

        // During bound Steel override: verified 1,625.500360 g across all 3 modes
        let bound_sha = asm_b
            .assign_component_material_explicit(cid_b, MaterialKind::AlloySteel42CrMo4)
            .expect("override Case B")
            .expect("linked embedded STEP returns bound SHA-256");
        assert_eq!(bound_sha.len(), 64);
        let snap_b_during = asm_b.to_compact_snapshot(&mut pool_b);

        let b_full_1 = asm_b.solve_and_build(0.35);
        let b_ldr_cold_1 = asm_b.solve_and_build_lightweight(0.35, Some(&ldr_cache));
        let b_ldr_hot_1 = asm_b.solve_and_build_lightweight(0.35, Some(&ldr_cache));
        let b_mf_1 = asm_b.build_lightweight(0.35);
        for (lbl, out) in [
            ("B_full_1", &b_full_1),
            ("B_ldr_cold_1", &b_ldr_cold_1),
            ("B_ldr_hot_1", &b_ldr_hot_1),
        ] {
            assert!(out.all_materials_verified, "[{variant}/{lbl}] must verify");
            assert!((out.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);
        }
        assert!(b_mf_1.all_materials_verified);
        assert!((b_mf_1.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);

        // Save `.hcasm` while overridden -> reload -> verify bindings preserved & embedded part untouched -> clear!
        let hcasm_b_ov = dir.join(format!("case_b_{variant}_overridden.hcasm"));
        asm_b.save_to_file(&hcasm_b_ov).expect("save Case B hcasm");
        let mut rel_b = AssemblyDocument::load_from_file(&hcasm_b_ov).expect("reload Case B hcasm");
        assert_eq!(
            rel_b.components[0].material,
            Some(MaterialKind::AlloySteel42CrMo4)
        );
        assert_eq!(
            rel_b
                .component_material_source_bindings
                .get(&cid_b)
                .map(String::as_str),
            Some(bound_sha.as_str())
        );
        match &rel_b.components[0].source {
            ComponentSource::EmbeddedPart(p) => assert_eq!(
                p.material_status,
                MaterialAssignmentStatus::UnassignedUnknown,
                "[{variant}] reloaded embedded PartDocument must stay UnassignedUnknown"
            ),
            other => panic!("expected EmbeddedPart, got {other:?}"),
        }
        let rel_b_ov = rel_b.solve_and_build(0.35);
        assert!(rel_b_ov.all_materials_verified);
        assert!((rel_b_ov.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);

        // Clear on reloaded `.hcasm` -> reverts to UnassignedUnknown across all 3 modes!
        assert!(rel_b.clear_component_material_override(cid_b));
        assert!(!rel_b
            .component_material_source_bindings
            .contains_key(&cid_b));
        let rel_b_clr_full = rel_b.solve_and_build(0.35);
        let rel_b_clr_ldr = rel_b.solve_and_build_lightweight(0.35, Some(&ldr_cache));
        let rel_b_clr_mf = rel_b.build_lightweight(0.35);
        assert!(
            !rel_b_clr_full.all_materials_verified
                && rel_b_clr_full.verified_total_mass_grams.is_none()
        );
        assert!(
            !rel_b_clr_ldr.all_materials_verified
                && rel_b_clr_ldr.verified_total_mass_grams.is_none()
        );
        assert!(
            !rel_b_clr_mf.all_materials_verified
                && rel_b_clr_mf.verified_total_mass_grams.is_none()
        );

        // CompactAssemblySnapshot check: 1 shared untouched Arc<PartDocument>, exact roundtrip!
        assert!(asm_b.clear_component_material_override(cid_b));
        let snap_b_after = asm_b.to_compact_snapshot(&mut pool_b);
        assert_eq!(pool_b.live_count(), 1);
        assert!(
            !snap_b_before
                .to_document()
                .solve_and_build(0.35)
                .all_materials_verified
        );
        let during_doc = snap_b_during.to_document();
        assert!(during_doc
            .component_material_source_bindings
            .contains_key(&cid_b));
        assert!(during_doc.solve_and_build(0.35).all_materials_verified);
        assert!(
            !snap_b_after
                .to_document()
                .solve_and_build(0.35)
                .all_materials_verified
        );
    }

    // -------------------------------------------------------------------------
    // 3. Nested rigid & flexible SubAssembly + reparent_component_into/out_of_subassembly
    // -------------------------------------------------------------------------
    let (plain_for_reparent, _) =
        PartDocument::import_from_cad_file(&plain_step, 0.25).expect("import plain for reparent");
    let mut top = AssemblyDocument::empty("ReparentAndNestedSub");
    let sub_empty = AssemblyDocument::empty("TargetSub");
    let sub_id = top.add_flexible_subassembly_component(
        "FlexSub", "SUB-F", sub_empty, [0.0; 3], [0.0; 3], true, [0.6; 3],
    );
    let top_plain_cid = top.add_part_component(
        "MovablePlainEmb",
        "MV-PL",
        plain_for_reparent,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    let top_sha = top
        .assign_component_material_explicit(top_plain_cid, MaterialKind::AlloySteel42CrMo4)
        .expect("bind override before reparent")
        .expect("bound SHA");
    assert!(top.solve_and_build(0.35).all_materials_verified);

    // Reparent INTO flexible subassembly -> binding & override move cleanly; embedded part untouched!
    let child_cid = top
        .reparent_component_into_subassembly(top_plain_cid, sub_id)
        .expect("reparent into subassembly");
    assert!(
        !top.component_material_source_bindings
            .contains_key(&top_plain_cid),
        "old top-level binding must be removed on reparent"
    );
    for flexible_flag in [true, false] {
        assert!(top.set_component_flexible(sub_id, flexible_flag));
        let out_full = top.solve_and_build(0.35);
        let out_ldr = top.solve_and_build_lightweight(0.35, Some(&ldr_cache));
        let out_mf = top.build_lightweight(0.35);
        assert!(
            out_full.all_materials_verified,
            "nested SubAssembly (flexible={flexible_flag}) must keep bound Steel override"
        );
        assert!((out_full.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);
        assert!(out_ldr.all_materials_verified);
        assert!((out_ldr.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);
        assert!(out_mf.all_materials_verified);
        assert!((out_mf.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);
    }

    // Reparent OUT OF subassembly -> binding moves back to root; clearing reverts to UnassignedUnknown!
    let restored_top_cid = top
        .reparent_component_out_of_subassembly(sub_id, child_cid)
        .expect("reparent out of subassembly");
    assert_eq!(
        top.component_material_source_bindings
            .get(&restored_top_cid)
            .map(String::as_str),
        Some(top_sha.as_str())
    );
    assert!(top.solve_and_build(0.35).all_materials_verified);
    assert!(top.clear_component_material_override(restored_top_cid));
    let out_after_rep_clr = top.solve_and_build(0.35);
    assert!(!out_after_rep_clr.all_materials_verified);
    assert_eq!(out_after_rep_clr.verified_total_mass_grams, None);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn c19c4_linked_embedded_unbound_override_hardening_source_drift_and_legacy_mutated_hcasm() {
    let _cache_guard = lock_global_cache_test();
    let dir = temp_lab_dir("c19c4_hardening_drift_legacy");
    let ldr_cache = dir.join("ldr_cache");
    let (alu_doc, alu_out) = load_dn110_alu();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 solid");
    let expected_steel_g =
        (alu_out.mass_props.volume_mm3 / 1000.0) * MaterialKind::AlloySteel42CrMo4.density_g_cm3();

    let plain_step = dir.join("harden_plain.step");
    alu_solid.export_step(&plain_step).expect("export plain");
    let sem_step = dir.join("harden_sem_alu.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &sem_step).expect("export sem");

    // 1. Line 1299 hardening: raw UNBOUND `comp.material = Some(Steel)` (with NO entry in
    //    `component_material_source_bindings`) on a linked embedded STEP MUST fail closed
    //    for BOTH plain unassigned embedded STEP AND semantic-verified embedded STEP!
    for (tag, step_path) in [
        ("plain_linked_emb", &plain_step),
        ("sem_linked_emb", &sem_step),
    ] {
        let (emb_doc, _) =
            PartDocument::import_from_cad_file(step_path, 0.25).expect("import linked embedded");
        let mut asm_unbound = AssemblyDocument::empty(format!("UnboundEmb_{tag}"));
        asm_unbound.add_part_component(
            "LinkedEmb",
            "LE-1",
            emb_doc,
            [0.0; 3],
            [0.0; 3],
            true,
            [0.6; 3],
        );
        // Directly forge component-level override WITHOUT cryptographic SHA-256 binding
        asm_unbound.components[0].material = Some(MaterialKind::AlloySteel42CrMo4);
        assert!(asm_unbound.component_material_source_bindings.is_empty());

        let out_full = asm_unbound.solve_and_build(0.35);
        let out_ldr = asm_unbound.solve_and_build_lightweight(0.35, Some(&ldr_cache));
        let out_mf = asm_unbound.build_lightweight(0.35);
        for (mode, out) in [("full", &out_full), ("ldr", &out_ldr)] {
            assert!(
                !out.all_materials_verified,
                "[{tag}/{mode}] unbound override on linked embedded part MUST fail closed"
            );
            assert_eq!(out.verified_total_mass_grams, None);
            assert!(
                out.has_any_material_source_drift(),
                "[{tag}/{mode}] unbound override must flag source_drift_detected"
            );
            assert_eq!(
                out.components[0].material_status,
                MaterialAssignmentStatus::UnassignedUnknown
            );
        }
        assert!(out_full.component_parts[0].source_drift_detected);
        assert!(out_full.verified_per_leaf_materials().is_err());
        assert!(!out_mf.all_materials_verified);
        assert_eq!(out_mf.verified_total_mass_grams, None);
        assert!(out_mf.instances[0].source_drift_detected);
    }

    // 2. Source-SHA Binding & Drift Rejection on Embedded Plain STEP Override:
    //    assign explicit Steel -> verified -> modify external STEP bytes on disk -> invalidated fail-closed!
    let drift_step = dir.join("emb_drift_plain.step");
    alu_solid
        .export_step(&drift_step)
        .expect("export drift plain step");
    let (drift_emb_doc, _) =
        PartDocument::import_from_cad_file(&drift_step, 0.25).expect("import drift plain");
    let mut asm_drift = AssemblyDocument::empty("EmbPlainDrift");
    let drift_cid = asm_drift.add_part_component(
        "EmbPlainDrift",
        "EPD-1",
        drift_emb_doc,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.6; 3],
    );
    let drift_bound_sha = asm_drift
        .assign_component_material_explicit(drift_cid, MaterialKind::AlloySteel42CrMo4)
        .expect("bind Steel override")
        .expect("bound SHA");
    assert_eq!(drift_bound_sha.len(), 64);

    let ok_full = asm_drift.solve_and_build(0.35);
    assert!(ok_full.all_materials_verified);
    assert!((ok_full.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);

    // Mutate external STEP file bytes on disk (overwrite with sample flange STEP)
    let (_, flange_out) = build_sample_flange_steel();
    flange_out
        .solid
        .as_ref()
        .expect("flange solid")
        .export_step(&drift_step)
        .expect("overwrite drift_step bytes");

    let drifted_full = asm_drift.solve_and_build(0.35);
    let drifted_ldr = asm_drift.solve_and_build_lightweight(0.35, Some(&ldr_cache));
    let drifted_mf = asm_drift.build_lightweight(0.35);
    for (mode, out) in [("full", &drifted_full), ("ldr", &drifted_ldr)] {
        assert!(
            !out.all_materials_verified,
            "[{mode}] modified external STEP bytes must invalidate embedded override fail-closed"
        );
        assert!(out.has_any_material_source_drift());
        assert_eq!(out.verified_total_mass_grams, None);
        assert_eq!(
            out.components[0].material_status,
            MaterialAssignmentStatus::UnassignedUnknown
        );
    }
    assert!(drifted_full.component_parts[0].source_drift_detected);
    assert!(drifted_full.verified_per_leaf_materials().is_err());
    assert!(!drifted_mf.all_materials_verified);
    assert!(drifted_mf.instances[0].source_drift_detected);
    assert_eq!(drifted_mf.verified_total_mass_grams, None);

    // 3. Already-Mutated Legacy Pre-19C4 `.hcasm` Honesty Test:
    //    If an old pre-19C4 `.hcasm` was ALREADY persisted with a destructively mutated embedded
    //    `part.material = AlloySteel42CrMo4, ExplicitUserAssigned` and `component.material = None`,
    //    reopening & calling `clear_component_material_override` MUST NOT invent or fabricate a
    //    fake historical material provenance — it honestly reports what is recorded in the file!
    let mut legacy_mutated_part = alu_doc;
    legacy_mutated_part.assign_material_explicit(MaterialKind::AlloySteel42CrMo4);
    let mut asm_legacy_mut = AssemblyDocument::empty("LegacyPre19C4MutatedHcasm");
    let leg_cid = asm_legacy_mut.add_part_component(
        "Pre19C4MutatedDN110",
        "LEG-MUT",
        legacy_mutated_part,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    assert_eq!(asm_legacy_mut.components[0].material, None);
    assert!(asm_legacy_mut.component_material_source_bindings.is_empty());

    let legacy_hcasm_path = dir.join("pre19c4_already_mutated.hcasm");
    asm_legacy_mut
        .save_to_file(&legacy_hcasm_path)
        .expect("save legacy mutated hcasm");
    let mut reopened_legacy =
        AssemblyDocument::load_from_file(&legacy_hcasm_path).expect("reload legacy mutated hcasm");
    assert!(reopened_legacy.clear_component_material_override(leg_cid));
    let out_legacy_honest = reopened_legacy.solve_and_build(0.35);
    assert!(out_legacy_honest.all_materials_verified);
    assert_eq!(
        out_legacy_honest.component_parts[0].verified_material,
        Some(MaterialKind::AlloySteel42CrMo4),
        "must honestly report persisted embedded Steel without fabricating fake historical Alu"
    );
    assert_eq!(
        out_legacy_honest.component_parts[0].material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert!((out_legacy_honest.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);

    // 4. Direct Plain STEP Positive Control (override -> clear reverts cleanly to UnassignedUnknown)
    let mut asm_direct_ctrl = AssemblyDocument::empty("DirectPlainStepControl");
    let direct_cid = asm_direct_ctrl.add_step_component(
        "DirectPlainDN110",
        "DIR-PL",
        plain_step,
        [0.0; 3],
        [0.0; 3],
        true,
        [0.7; 3],
    );
    assert!(!asm_direct_ctrl.solve_and_build(0.35).all_materials_verified);
    let direct_sha = asm_direct_ctrl
        .assign_component_material_explicit(direct_cid, MaterialKind::AlloySteel42CrMo4)
        .expect("bind direct plain STEP")
        .expect("direct plain STEP returns bound SHA");
    assert_eq!(direct_sha.len(), 64);
    let direct_ov = asm_direct_ctrl.solve_and_build(0.35);
    assert!(direct_ov.all_materials_verified);
    assert!((direct_ov.verified_total_mass_grams.unwrap() - expected_steel_g).abs() < 0.3);
    assert!(asm_direct_ctrl.clear_component_material_override(direct_cid));
    let direct_clr = asm_direct_ctrl.solve_and_build(0.35);
    assert!(!direct_clr.all_materials_verified);
    assert_eq!(direct_clr.verified_total_mass_grams, None);
    assert_eq!(
        direct_clr.component_parts[0].material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    let _ = std::fs::remove_dir_all(&dir);
}
