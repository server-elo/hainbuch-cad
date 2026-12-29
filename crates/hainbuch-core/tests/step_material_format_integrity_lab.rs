//! Cycle 19B4 STEP Semantic Material Provenance, Format-Conflict & Honest STL/IGES Integrity Lab.
//!
//! Covers end-to-end verification of:
//! 1. Own STEP AP214 (`export_step_with_semantic_material`) & STEP AP242
//!    (`export_document_step_ap242_with_fidelity` / `export_step_ap242_with_pmi_verified`) roundtrip
//!    of Aluminium 6061 DN110 WITH and WITHOUT `.pmi.json` sidecar -> preserves `Aluminum6061`
//!    (`~0.559 kg`), `min_mass 1 kg` FAIL, `max_mass 1 kg` PASS, and zero Part-21 dangling refs.
//! 2. Independently generated third-party STEP (NO Hainbuch comment, NO Hainbuch sidecar — standard
//!    ISO 10303-214/AP242 `MATERIAL_DESIGNATION` + `MASS_DENSITY_MEASURE` in `kg/m³` and `g/cm³`) ->
//!    material & mass `~0.559 kg` verified (`ImportedStepSemanticVerified`); conflicting density or
//!    comment-only material or unknown alloy fails closed to `UnassignedUnknown`.
//! 3. Geometry-identical plain STEP with NO material -> `UnassignedUnknown`, `min 1 kg` & `max 1 kg`
//!    BOTH `NotVerified` (`overall_verdict == NotVerified`, `overall_passed == false`,
//!    `drawing_release_allowed == false`, NEVER fake Steel `1.6255 kg`!), FEM/modal/thermal/buckling
//!    rejected, geometry still 100% editable, and explicit user material assignment restores exact
//!    native `FAIL` / `PASS` parity!
//! 4. Tampered / wrong / foreign `.pmi.json` sidecars -> rejected fail-closed (`step_sha256`,
//!    `volume_mm3`, `face_count`, `sidecar_material_seal_sha256`), and NEVER allowed to override
//!    verified ISO 10303 semantic material inside STEP.
//! 5. Strict export format-vs-extension conflict rejection (`format="step"`, `path="mislabeled.stl"`,
//!    etc.) -> fails closed BEFORE any file creation/truncation (`0` bytes written, pre-existing
//!    sentinel untouched!).
//! 6. Honest STL & IGES roundtrip provenance & FeatureWorks faceted-mesh guard (`0` hallucinated
//!    chamfers on DN110 STL — eliminating the 29/270 bogus chamfers!), honest IGES metrics &
//!    limitations (`25` faces / `61` edges, `~0.000204%` volume diff, Type 120 `SurfaceOfRevolution`
//!    quadrature diagnosis), and lossless native `.hcad` / `.hcproj` roundtrip.

use hainbuch_core::drawing::{
    compute_drawing_state_identity, compute_part_model_fingerprint, evaluate_drawing_freshness,
    export_document_step_ap242_with_fidelity, export_drawing_dxf, export_drawing_file_atomic,
    export_drawing_pdf, export_step_ap242_with_pmi_verified, generate_drawing, sha256_hex,
    DrawingApprovalChecklist, DrawingDocument, DrawingExportFormat, DrawingExportPolicy,
    StepAp242ExportFidelityPolicy,
};
use hainbuch_core::engineering::EngineeringScenario;
use hainbuch_core::evidence::{EngineeringEvidenceGraph, EvidenceStatus, NODE_MATERIAL};
use hainbuch_core::fem::{
    run_buckling_analysis_for_document, run_fem_analysis_for_document,
    run_modal_analysis_for_document, run_thermal_analysis_for_document, BucklingFemConfig,
    FemConfig, FemSolveSnapshot, ModalFemConfig, ThermalFemConfig,
};
use hainbuch_core::job::JobContext;
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::step_validation::{
    audit_step_part21_graph, compute_sidecar_material_seal_sha256, parse_step_semantic_material,
    validate_export_format_extension, verify_step_material_sidecar, CanonicalExportFormat,
    StepSidecarMaterialCheck,
};
use hainbuch_core::verify::{
    verify_part_engineering, CheckStatus, EngineeringSpec, FemBucklingRequirement,
    FemStaticRequirement, FemThermalRequirement, OverallEngineeringVerdict,
};
use hainbuch_core::{
    export_part_cad_checked, export_step_with_semantic_material, recognize_brep_features,
    recognize_brep_features_with_provenance, BasePlane, FeatureKind, FeatureWorksRecognitionStatus,
    GeometrySourceProvenance, LinkedCadSourceStatus, MaterialAssignmentStatus, MaterialKind,
    NeutralCadFormat, PartDocument, PlaneRef, RebuildCache,
};
use hainbuch_kernel::{BrepSolid, RenderMesh};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

static LAB_DIR_COUNTER: AtomicU64 = AtomicU64::new(1);

fn temp_lab_dir(tag: &str) -> PathBuf {
    let n = LAB_DIR_COUNTER.fetch_add(1, Ordering::Relaxed);
    let dir = std::env::temp_dir().join(format!(
        "hainbuch_c19b4_step_mat_lab_{}_{}_{}",
        std::process::id(),
        tag,
        n
    ));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("create temp lab dir");
    dir
}

fn load_alu_dn110_example() -> (PartDocument, hainbuch_core::RebuildOutput) {
    let ex_path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../examples/spannflansch_dn110.hcad");
    let mut doc = PartDocument::load_from_file(&ex_path).expect("load spannflansch_dn110.hcad");
    assert_eq!(
        doc.material_status,
        MaterialAssignmentStatus::NativeDocumentAuthoritative,
        "legacy native .hcad must deserialize as NativeDocumentAuthoritative"
    );
    assert_eq!(
        doc.geometry_provenance,
        GeometrySourceProvenance::NativeParametricBRep
    );
    doc.material = MaterialKind::Aluminum6061;
    let out = doc.rebuild(0.25);
    assert!(
        !out.has_errors(),
        "DN110 rebuild errors: {:?}",
        out.diagnostics
    );
    (doc, out)
}

fn min_mass_1kg_spec() -> EngineeringSpec {
    EngineeringSpec {
        min_mass_kg: Some(1.0),
        ..EngineeringSpec::default()
    }
}

fn max_mass_1kg_spec() -> EngineeringSpec {
    EngineeringSpec {
        max_mass_kg: Some(1.0),
        ..EngineeringSpec::default()
    }
}

fn mesh_volume_and_com(mesh: &RenderMesh) -> (f64, [f64; 3]) {
    let mut vol6 = 0.0_f64;
    let mut cx = 0.0_f64;
    let mut cy = 0.0_f64;
    let mut cz = 0.0_f64;
    for tri in mesh.indices.as_chunks::<3>().0 {
        let a = mesh.positions[tri[0] as usize];
        let b = mesh.positions[tri[1] as usize];
        let c = mesh.positions[tri[2] as usize];
        let (ax, ay, az) = (f64::from(a[0]), f64::from(a[1]), f64::from(a[2]));
        let (bx, by, bz) = (f64::from(b[0]), f64::from(b[1]), f64::from(b[2]));
        let (cx0, cy0, cz0) = (f64::from(c[0]), f64::from(c[1]), f64::from(c[2]));
        let v6 =
            ax * (by * cz0 - bz * cy0) + ay * (bz * cx0 - bx * cz0) + az * (bx * cy0 - by * cx0);
        vol6 += v6;
        cx += v6 * (ax + bx + cx0);
        cy += v6 * (ay + by + cy0);
        cz += v6 * (az + bz + cz0);
    }
    let vol = vol6 / 6.0;
    if vol.abs() > 1e-12 {
        (
            vol.abs(),
            [cx / (4.0 * vol6), cy / (4.0 * vol6), cz / (4.0 * vol6)],
        )
    } else {
        (0.0, [0.0; 3])
    }
}

/// Injects standard third-party ISO 10303-214 semantic material entities (ZERO Hainbuch comments,
/// ZERO Hainbuch sidecar) directly into a raw OCCT STEP file using explicit unit specification.
fn synthesize_third_party_iso_material_step(
    raw_step: &str,
    material_name: &str,
    density_val: f64,
    use_g_cm3: bool,
) -> String {
    let mut max_id = 0u64;
    let mut pd_id = None;
    let mut pds_id = None;
    let mut ctx_id = None;
    let data_pos = raw_step.find("DATA;").expect("DATA; section");
    let endsec_rel = raw_step[data_pos..]
        .find("ENDSEC;")
        .expect("ENDSEC; in DATA");
    let data_body = &raw_step[data_pos + 5..data_pos + endsec_rel];
    for stmt in data_body.split(';') {
        let t = stmt.trim();
        if let Some(rest) = t.strip_prefix('#') {
            if let Some(eq) = rest.find('=') {
                if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                    max_id = max_id.max(id);
                    let rhs = rest[eq + 1..].trim();
                    if pd_id.is_none() && rhs.starts_with("PRODUCT_DEFINITION(") {
                        pd_id = Some(id);
                    }
                    if pds_id.is_none() && rhs.starts_with("PRODUCT_DEFINITION_SHAPE(") {
                        pds_id = Some(id);
                    }
                    if ctx_id.is_none()
                        && rhs.contains("GEOMETRIC_REPRESENTATION_CONTEXT")
                        && rhs.contains("GLOBAL_UNIT_ASSIGNED_CONTEXT")
                    {
                        ctx_id = Some(id);
                    }
                }
            }
        }
    }
    let pd = pd_id.expect("PRODUCT_DEFINITION in raw STEP");
    let pds = pds_id.expect("PRODUCT_DEFINITION_SHAPE in raw STEP");
    let ctx = ctx_id.expect("GEOMETRIC_REPRESENTATION_CONTEXT in raw STEP");

    let (mass_unit_def, len_unit_def) = if use_g_cm3 {
        (
            "( MASS_UNIT() NAMED_UNIT(*) SI_UNIT($,.GRAM.) )",
            "( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.CENTI.,.METRE.) )",
        )
    } else {
        (
            "( MASS_UNIT() NAMED_UNIT(*) SI_UNIT(.KILO.,.GRAM.) )",
            "( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT($,.METRE.) )",
        )
    };
    let u1 = max_id + 1;
    let u2 = max_id + 2;
    let e1 = max_id + 3;
    let e2 = max_id + 4;
    let du = max_id + 5;
    let mri = max_id + 6;
    let rep = max_id + 7;
    let prop = max_id + 8;
    let pdr = max_id + 9;
    let des = max_id + 10;

    let block = format!(
        "#{u1} = {mass_unit_def};\n\
         #{u2} = {len_unit_def};\n\
         #{e1} = DERIVED_UNIT_ELEMENT(#{u1},1.0);\n\
         #{e2} = DERIVED_UNIT_ELEMENT(#{u2},-3.0);\n\
         #{du} = DERIVED_UNIT((#{e1},#{e2}));\n\
         #{mri} = MEASURE_REPRESENTATION_ITEM('density',MASS_DENSITY_MEASURE({density_val:.6}),#{du});\n\
         #{rep} = REPRESENTATION('density',(#{mri}),#{ctx});\n\
         #{prop} = PROPERTY_DEFINITION('material property','',#{pds});\n\
         #{pdr} = PROPERTY_DEFINITION_REPRESENTATION(#{prop},#{rep});\n\
         #{des} = MATERIAL_DESIGNATION('{material_name}',(#{pd}));\n"
    );

    let insert_at = data_pos + endsec_rel;
    let mut out = String::with_capacity(raw_step.len() + block.len() + 8);
    out.push_str(&raw_step[..insert_at]);
    out.push_str(&block);
    out.push_str(&raw_step[insert_at..]);
    out
}

#[test]
fn test1_own_step_and_ap242_roundtrip_preserves_alu6061_with_and_without_sidecar() {
    let dir = temp_lab_dir("own_step_ap242");
    let (doc, out) = load_alu_dn110_example();
    let solid = out.solid.as_ref().expect("DN110 solid");
    let native_mass = doc.verified_mass_kg(&out).expect("native verified mass");
    assert!(
        (out.mass_props.volume_mm3 - 207_070.11).abs() < 1.0,
        "expected DN110 volume ~207,070.11 mm³, got {:.4}",
        out.mass_props.volume_mm3
    );
    assert!(
        (native_mass - 0.559089).abs() < 1e-4,
        "expected Alu DN110 mass ~0.559089 kg, got {native_mass:.6}"
    );

    // Native baseline verification
    let native_min = verify_part_engineering(&doc, &min_mass_1kg_spec(), 0.25);
    let native_max = verify_part_engineering(&doc, &max_mass_1kg_spec(), 0.25);
    assert_eq!(native_min.overall_verdict, OverallEngineeringVerdict::Fail);
    assert_eq!(native_max.overall_verdict, OverallEngineeringVerdict::Pass);

    // 1A. Own STEP AP214 export with ISO 10303 semantic material (NO sidecar!)
    let step_path = dir.join("dn110_alu_semantic.step");
    let exp_rep =
        export_step_with_semantic_material(&doc, solid, &step_path).expect("export semantic STEP");
    assert!(exp_rep.semantic_material_injected);
    assert_eq!(exp_rep.exported_material, Some(MaterialKind::Aluminum6061));
    assert!(!step_path.with_extension("pmi.json").exists());

    // Graph integrity check: 0 dangling refs, 0 duplicate IDs, 0 invalid units!
    let step_txt = std::fs::read_to_string(&step_path).expect("read semantic step");
    let graph = audit_step_part21_graph(&step_txt);
    assert!(
        graph.dangling_refs.is_empty()
            && graph.duplicate_entity_ids.is_empty()
            && graph.invalid_unit_entities.is_empty(),
        "STEP semantic export graph issues: {:?}",
        graph.issues
    );

    let (re_step_doc, re_step_out) =
        PartDocument::import_from_cad_file(&step_path, 0.25).expect("import semantic STEP");
    assert_eq!(re_step_doc.material, MaterialKind::Aluminum6061);
    assert_eq!(
        re_step_doc.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    let re_step_mass = re_step_doc
        .verified_mass_kg(&re_step_out)
        .expect("reimported STEP verified mass");
    assert!(
        (re_step_mass - native_mass).abs() < 1e-4,
        "STEP roundtrip mass mismatch: {re_step_mass:.6} vs {native_mass:.6}"
    );
    let r_step_min = verify_part_engineering(&re_step_doc, &min_mass_1kg_spec(), 0.25);
    let r_step_max = verify_part_engineering(&re_step_doc, &max_mass_1kg_spec(), 0.25);
    assert_eq!(r_step_min.overall_verdict, OverallEngineeringVerdict::Fail);
    assert_eq!(r_step_max.overall_verdict, OverallEngineeringVerdict::Pass);

    // 1B. Own STEP AP242 export WITH sidecar AND WITHOUT sidecar (delete .pmi.json)
    let ap242_path = dir.join("dn110_alu_ap242.step");
    let drw_cfg = DrawingDocument::for_part(&doc);
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &drw_cfg,
    );
    export_document_step_ap242_with_fidelity(
        &doc,
        solid,
        &drw,
        &ap242_path,
        Some(&out.tnp_registry),
        false,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("export AP242 with fidelity");

    let ap242_txt = std::fs::read_to_string(&ap242_path).expect("read ap242");
    let ap242_graph = audit_step_part21_graph(&ap242_txt);
    assert!(
        ap242_graph.dangling_refs.is_empty() && ap242_graph.duplicate_entity_ids.is_empty(),
        "AP242 semantic material graph issues: {:?}",
        ap242_graph.issues
    );
    let sidecar_path = ap242_path.with_extension("pmi.json");
    assert!(sidecar_path.is_file(), "AP242 .pmi.json sidecar must exist");

    let max_mass_only_spec = EngineeringSpec {
        max_mass_kg: Some(1.0),
        verify_pmi_gdt: false,
        ..EngineeringSpec::default()
    };

    // Re-import WITH sidecar
    let (re_ap_with, re_ap_with_out) =
        PartDocument::import_from_cad_file(&ap242_path, 0.25).expect("import AP242 with sidecar");
    assert_eq!(re_ap_with.material, MaterialKind::Aluminum6061);
    assert_eq!(
        re_ap_with.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    assert!(
        re_ap_with.material_provenance_effective().sidecar_verified,
        "matching AP242 sidecar must verify cleanly"
    );
    assert!((re_ap_with.verified_mass_kg(&re_ap_with_out).unwrap() - native_mass).abs() < 1e-4);
    let r_ap_with_min = verify_part_engineering(&re_ap_with, &min_mass_1kg_spec(), 0.25);
    assert_eq!(
        r_ap_with_min.overall_verdict,
        OverallEngineeringVerdict::Fail
    );
    assert!(r_ap_with_min.checks.iter().any(|c| c.category == "Mass"
        && c.name == "Minimum Mass"
        && c.status == CheckStatus::Fail));
    let r_ap_with_max = verify_part_engineering(&re_ap_with, &max_mass_only_spec, 0.25);
    assert_eq!(
        r_ap_with_max.overall_verdict,
        OverallEngineeringVerdict::Pass,
        "AP242 max 1kg checks={:?}",
        r_ap_with_max.checks
    );
    assert!(r_ap_with_max.checks.iter().any(|c| {
        c.category == "Mass"
            && c.name == "Maximum Mass Budget"
            && c.status == CheckStatus::Pass
            && c.actual == "0.5591 kg"
    }));

    // Delete sidecar and re-import AP242 WITHOUT sidecar -> STILL verified via ISO 10303 entities!
    std::fs::remove_file(&sidecar_path).expect("remove sidecar");
    let (re_ap_no, re_ap_no_out) = PartDocument::import_from_cad_file(&ap242_path, 0.25)
        .expect("import AP242 without sidecar");
    assert_eq!(re_ap_no.material, MaterialKind::Aluminum6061);
    assert_eq!(
        re_ap_no.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    assert!(!re_ap_no.material_provenance_effective().sidecar_verified);
    assert!((re_ap_no.verified_mass_kg(&re_ap_no_out).unwrap() - native_mass).abs() < 1e-4);
    assert_eq!(
        verify_part_engineering(&re_ap_no, &min_mass_1kg_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Fail
    );
    assert_eq!(
        verify_part_engineering(&re_ap_no, &max_mass_only_spec, 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    // 1C. sample_hainbuch_flange (Alu 6061, default EngineeringSpec with verify_pmi_gdt=true):
    //     both AP242 WITH sidecar and WITHOUT sidecar -> min 1 kg FAIL, max 1 kg PASS!
    let mut sample_alu = PartDocument::sample_hainbuch_flange();
    sample_alu.material = MaterialKind::Aluminum6061;
    let sample_out = sample_alu.rebuild(0.25);
    let sample_solid = sample_out.solid.as_ref().expect("sample flange solid");
    let sample_ap242 = dir.join("sample_flange_alu_ap242.step");
    let sample_drw_cfg = DrawingDocument::for_part(&sample_alu);
    let sample_drw = generate_drawing(
        &sample_alu,
        sample_solid,
        &sample_out.mesh,
        &sample_out.mass_props,
        sample_out.mass_grams,
        &sample_drw_cfg,
    );
    export_document_step_ap242_with_fidelity(
        &sample_alu,
        sample_solid,
        &sample_drw,
        &sample_ap242,
        Some(&sample_out.tnp_registry),
        false,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("export sample AP242");
    let (re_s_with, _) =
        PartDocument::import_from_cad_file(&sample_ap242, 0.25).expect("import sample AP242 with");
    assert_eq!(re_s_with.material, MaterialKind::Aluminum6061);
    assert!(re_s_with.material_provenance_effective().sidecar_verified);
    assert_eq!(
        verify_part_engineering(&re_s_with, &min_mass_1kg_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Fail
    );
    assert_eq!(
        verify_part_engineering(&re_s_with, &max_mass_1kg_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );
    std::fs::remove_file(sample_ap242.with_extension("pmi.json")).expect("remove sample sidecar");
    let (re_s_no, _) = PartDocument::import_from_cad_file(&sample_ap242, 0.25)
        .expect("import sample AP242 without");
    assert_eq!(re_s_no.material, MaterialKind::Aluminum6061);
    assert_eq!(
        verify_part_engineering(&re_s_no, &min_mass_1kg_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Fail
    );
    assert_eq!(
        verify_part_engineering(&re_s_no, &max_mass_1kg_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn test2_independently_generated_third_party_step_semantic_material_and_conflicts() {
    let dir = temp_lab_dir("third_party_step");
    let (_doc, out) = load_alu_dn110_example();
    let solid = out.solid.as_ref().expect("DN110 solid");

    let raw_path = dir.join("raw_geom.step");
    solid.export_step(&raw_path).expect("export raw OCCT STEP");
    let raw_step = std::fs::read_to_string(&raw_path).expect("read raw STEP");
    assert!(
        !raw_step.contains("HAINBUCH_CAD"),
        "raw OCCT STEP must contain zero Hainbuch comments"
    );

    // 2A. Independent third-party STEP with SI kg/m³ (2700.0 kg/m³) & MATERIAL_DESIGNATION('EN AW-6061')
    let tp_kg_m3_path = dir.join("third_party_alu_kgm3.step");
    let tp_kg_m3_txt =
        synthesize_third_party_iso_material_step(&raw_step, "EN AW-6061", 2700.0, false);
    std::fs::write(&tp_kg_m3_path, &tp_kg_m3_txt).expect("write third-party kg/m³ STEP");
    assert!(!tp_kg_m3_path.with_extension("pmi.json").exists());
    let graph = audit_step_part21_graph(&tp_kg_m3_txt);
    assert!(
        graph.dangling_refs.is_empty(),
        "third-party fixture must have 0 dangling refs"
    );

    let (tp_doc, tp_out) =
        PartDocument::import_from_cad_file(&tp_kg_m3_path, 0.25).expect("import third-party STEP");
    assert_eq!(tp_doc.material, MaterialKind::Aluminum6061);
    assert_eq!(
        tp_doc.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    let tp_mass = tp_doc
        .verified_mass_kg(&tp_out)
        .expect("verified third-party mass");
    assert!(
        (tp_mass - 0.559089).abs() < 1e-4,
        "expected ~0.559089 kg, got {tp_mass:.6}"
    );
    assert_eq!(
        verify_part_engineering(&tp_doc, &min_mass_1kg_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Fail
    );
    assert_eq!(
        verify_part_engineering(&tp_doc, &max_mass_1kg_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    // 2B. Independent third-party STEP with g/cm³ (2.70 g/cm³) & MATERIAL_DESIGNATION('AA 6061-T6')
    let tp_gcm3_path = dir.join("third_party_alu_gcm3.step");
    let tp_gcm3_txt = synthesize_third_party_iso_material_step(&raw_step, "AA 6061-T6", 2.70, true);
    std::fs::write(&tp_gcm3_path, &tp_gcm3_txt).expect("write third-party g/cm³ STEP");
    let (tp2_doc, tp2_out) =
        PartDocument::import_from_cad_file(&tp_gcm3_path, 0.25).expect("import g/cm³ STEP");
    assert_eq!(tp2_doc.material, MaterialKind::Aluminum6061);
    assert_eq!(
        tp2_doc.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    assert!((tp2_doc.verified_mass_kg(&tp2_out).unwrap() - 0.559089).abs() < 1e-4);

    // 2C. Negative control: contradicting name ('EN AW-6061') vs Steel density (7850 kg/m³) -> UnassignedUnknown!
    let conflict_path = dir.join("third_party_conflict.step");
    let conflict_txt =
        synthesize_third_party_iso_material_step(&raw_step, "EN AW-6061", 7850.0, false);
    std::fs::write(&conflict_path, &conflict_txt).expect("write conflicting STEP");
    let (conf_doc, _) =
        PartDocument::import_from_cad_file(&conflict_path, 0.25).expect("import conflicting STEP");
    assert_eq!(
        conf_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(!conf_doc.has_verified_material());

    // 2D. Negative control: unknown third-party alloy ('Copper C11000', 8960 kg/m³) -> UnassignedUnknown!
    let copper_path = dir.join("third_party_copper.step");
    let copper_txt =
        synthesize_third_party_iso_material_step(&raw_step, "Copper C11000", 8960.0, false);
    std::fs::write(&copper_path, &copper_txt).expect("write copper STEP");
    let (cu_doc, _) =
        PartDocument::import_from_cad_file(&copper_path, 0.25).expect("import copper STEP");
    assert_eq!(
        cu_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    let cu_prov = cu_doc.material_provenance_effective();
    assert_eq!(cu_prov.step_material_name.as_deref(), Some("Copper C11000"));
    assert!((cu_prov.step_density_g_cm3.expect("copper density") - 8.96).abs() < 1e-3);

    // 2E. Negative control: comment-only material (NO Part-21 entity) -> UnassignedUnknown!
    let comment_path = dir.join("comment_only.step");
    let comment_txt = format!("/* MATERIAL: Aluminium 6061-T6 (2,70 g/cm3) */\n{raw_step}");
    std::fs::write(&comment_path, &comment_txt).expect("write comment-only STEP");
    let (com_doc, _) =
        PartDocument::import_from_cad_file(&comment_path, 0.25).expect("import comment-only STEP");
    assert_eq!(
        com_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn test3_plain_step_without_material_fails_closed_remains_editable_and_explicit_assign_restores_parity(
) {
    let dir = temp_lab_dir("plain_step_unassigned");
    let (_native_doc, native_out) = load_alu_dn110_example();
    let solid = native_out.solid.as_ref().expect("DN110 solid");

    // Plain OCCT STEP with ZERO semantic material and ZERO sidecar
    let plain_path = dir.join("dn110_plain_no_material.step");
    solid.export_step(&plain_path).expect("export plain STEP");
    let sem = parse_step_semantic_material(
        &std::fs::read_to_string(&plain_path).expect("read plain STEP"),
    );
    assert!(!sem.found_semantic_entities && sem.resolved_material.is_none());

    let (mut doc, build) =
        PartDocument::import_from_cad_file(&plain_path, 0.25).expect("import plain STEP");
    assert_eq!(
        doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(!doc.has_verified_material());
    assert_eq!(doc.verified_material(), None);
    assert_eq!(doc.verified_mass_kg(&build), None);
    assert_eq!(
        build.mass_grams, 0.0,
        "RebuildOutput must never fabricate fake Steel mass"
    );

    // Both min_mass 1 kg and max_mass 1 kg MUST return NotVerified (NEVER Pass, NEVER fake Steel!)
    let rep_min = verify_part_engineering(&doc, &min_mass_1kg_spec(), 0.25);
    let rep_max = verify_part_engineering(&doc, &max_mass_1kg_spec(), 0.25);
    for (lbl, rep) in [("min 1kg", &rep_min), ("max 1kg", &rep_max)] {
        assert_eq!(
            rep.overall_verdict,
            OverallEngineeringVerdict::NotVerified,
            "{lbl} must fail closed as NotVerified, got {:?}",
            rep.overall_verdict
        );
        assert!(!rep.overall_passed, "{lbl} must not pass");
        assert!(!rep.drawing_release_allowed, "{lbl} must not allow release");
        assert_eq!(
            rep.material_status,
            MaterialAssignmentStatus::UnassignedUnknown
        );
        assert_eq!(rep.verified_mass_kg, None);
        assert_eq!(
            rep.mass_kg, 0.0,
            "{lbl} must NEVER report fake Steel mass 1.6255 kg"
        );
        assert!(
            rep.inertia_kg_mm2.is_none(),
            "{lbl} must not fabricate inertia"
        );
        assert!(
            rep.checks.iter().any(|c| c.category == "Material"
                && c.name == "Material Provenance"
                && c.status == CheckStatus::NotVerified),
            "{lbl} must include explicit Material Provenance NotVerified check"
        );
        assert!(
            rep.checks
                .iter()
                .any(|c| c.category == "Mass" && c.status == CheckStatus::NotVerified),
            "{lbl} mass check must be NotVerified"
        );
    }

    // Balancing + Static/Thermal/Buckling FEM in verify_part_engineering MUST ALL return NotVerified
    let multi_spec = EngineeringSpec {
        min_mass_kg: Some(1.0),
        max_mass_kg: Some(1.0),
        balancing_rpm: Some(6000.0),
        fem_static: Some(FemStaticRequirement {
            fixed_side: hainbuch_core::fem::BoundarySide::BottomY,
            load_side: hainbuch_core::fem::BoundarySide::TopY,
            force_n: [0.0, -5000.0, 0.0],
            min_safety_factor: 1.5,
            max_displacement_mm: None,
            grid_resolution: 4,
        }),
        fem_thermal: Some(FemThermalRequirement {
            cold_side: hainbuch_core::fem::BoundarySide::BottomY,
            hot_side: hainbuch_core::fem::BoundarySide::TopY,
            cold_temp_c: 20.0,
            hot_temp_c: 80.0,
            conductivity_w_mk: 167.0,
            max_allowed_heat_flux_w_m2: None,
            grid_resolution: 4,
        }),
        fem_buckling: Some(FemBucklingRequirement {
            fixed_side: hainbuch_core::fem::BoundarySide::BottomY,
            load_side: hainbuch_core::fem::BoundarySide::TopY,
            force_n: [0.0, -5000.0, 0.0],
            min_critical_load_factor: 2.0,
            num_modes: 1,
            grid_resolution: 4,
        }),
        ..EngineeringSpec::default()
    };
    let rep_multi = verify_part_engineering(&doc, &multi_spec, 0.25);
    assert_eq!(
        rep_multi.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert!(rep_multi.balancing_report.is_none());
    for cat in [
        "Material",
        "Mass",
        "Balancing",
        "FEM Static",
        "FEM Thermal",
        "FEM Buckling",
    ] {
        assert!(
            rep_multi
                .checks
                .iter()
                .any(|c| c.category == cat && c.status == CheckStatus::NotVerified),
            "expected NotVerified check in category {cat}, got: {:?}",
            rep_multi.checks
        );
    }

    // Direct document-bound FEM / modal / thermal / buckling entry points MUST reject UnassignedUnknown!
    let ctx = JobContext::new();
    let base_fem_cfg = FemConfig {
        material: doc.material,
        grid_resolution: 4,
        ..FemConfig::default()
    };
    assert!(
        run_fem_analysis_for_document(&doc, &build, &base_fem_cfg, &ctx).is_err(),
        "static FEM must reject UnassignedUnknown"
    );
    assert!(
        run_modal_analysis_for_document(
            &doc,
            &build,
            &ModalFemConfig::from_fem_config(base_fem_cfg.clone(), 2),
            &ctx,
        )
        .is_err(),
        "modal FEM must reject UnassignedUnknown"
    );
    assert!(
        run_thermal_analysis_for_document(
            &doc,
            &build,
            &ThermalFemConfig::from_fem_config(base_fem_cfg.clone(), 80.0, 20.0, 167.0),
            &ctx,
        )
        .is_err(),
        "thermal FEM must reject UnassignedUnknown"
    );
    assert!(
        run_buckling_analysis_for_document(
            &doc,
            &build,
            &BucklingFemConfig::from_fem_config(base_fem_cfg, 1),
            &ctx,
        )
        .is_err(),
        "buckling FEM must reject UnassignedUnknown"
    );

    // Re-exporting an UnassignedUnknown doc via STEP or AP242 MUST NOT emit fake Steel!
    let reexp_step = dir.join("unassigned_reexport.step");
    let reexp_rep =
        export_step_with_semantic_material(&doc, build.solid.as_ref().unwrap(), &reexp_step)
            .expect("export unassigned STEP");
    assert!(!reexp_rep.semantic_material_injected);
    assert_eq!(reexp_rep.exported_material, None);
    let (reimp_unassigned, _) =
        PartDocument::import_from_cad_file(&reexp_step, 0.25).expect("reimport unassigned STEP");
    assert_eq!(
        reimp_unassigned.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    let reexp_ap242 = dir.join("unassigned_reexport_ap242.step");
    let drw_cfg = DrawingDocument::for_part(&doc);
    let drw = generate_drawing(
        &doc,
        build.solid.as_ref().unwrap(),
        &build.mesh,
        &build.mass_props,
        build.mass_grams,
        &drw_cfg,
    );
    assert!(
        drw.material_name.contains("UNASSIGNED"),
        "drawing must not display fake Steel for UnassignedUnknown, got: {}",
        drw.material_name
    );
    export_document_step_ap242_with_fidelity(
        &doc,
        build.solid.as_ref().unwrap(),
        &drw,
        &reexp_ap242,
        Some(&build.tnp_registry),
        false,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("export unassigned AP242");
    let (reimp_ap_unassigned, _) =
        PartDocument::import_from_cad_file(&reexp_ap242, 0.25).expect("reimport unassigned AP242");
    assert_eq!(
        reimp_ap_unassigned.material_status,
        MaterialAssignmentStatus::UnassignedUnknown,
        "unassigned AP242 export + sidecar must stay UnassignedUnknown on reimport"
    );

    // Geometry MUST stay 100% editable while UnassignedUnknown!
    let mut editable_doc = doc.clone();
    editable_doc.push_feature(
        "AddedPinHole",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 30.0,
            y_mm: 0.0,
            diameter_mm: 6.0,
            depth_mm: 20.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    let edited_build = editable_doc.rebuild(0.25);
    assert!(!edited_build.has_errors(), "{:?}", edited_build.diagnostics);
    assert!(
        edited_build.mass_props.volume_mm3 < build.mass_props.volume_mm3 - 300.0,
        "geometry edit on UnassignedUnknown STEP must cleanly remove hole volume"
    );

    // Saving & reloading UnassignedUnknown in .hcad MUST preserve UnassignedUnknown!
    let hcad_unassigned = dir.join("unassigned.hcad");
    doc.save_to_file(&hcad_unassigned)
        .expect("save unassigned hcad");
    let reloaded_unassigned =
        PartDocument::load_from_file(&hcad_unassigned).expect("reload unassigned hcad");
    assert_eq!(
        reloaded_unassigned.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    // Explicit user assignment restores 100% native Alu DN110 parity!
    doc.assign_material_explicit(MaterialKind::Aluminum6061);
    assert_eq!(
        doc.material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert!(doc.has_verified_material());
    let assigned_build = doc.rebuild(0.25);
    let assigned_mass = doc
        .verified_mass_kg(&assigned_build)
        .expect("verified mass after explicit assign");
    assert!((assigned_mass - 0.559089).abs() < 1e-4);

    let post_min = verify_part_engineering(&doc, &min_mass_1kg_spec(), 0.25);
    let post_max = verify_part_engineering(&doc, &max_mass_1kg_spec(), 0.25);
    assert_eq!(post_min.overall_verdict, OverallEngineeringVerdict::Fail);
    assert_eq!(post_max.overall_verdict, OverallEngineeringVerdict::Pass);
    assert!(post_max.drawing_release_allowed);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn test4_tampered_wrong_or_foreign_sidecar_is_rejected_fail_closed() {
    let dir = temp_lab_dir("sidecar_tamper");
    let (alu_doc, alu_out) = load_alu_dn110_example();
    let alu_solid = alu_out.solid.as_ref().expect("alu solid");

    // 4A. Plain STEP (no material) + forged Steel sidecar with wrong step_sha256 -> REJECTED!
    let plain_step = dir.join("plain_forged_sha.step");
    alu_solid
        .export_step(&plain_step)
        .expect("export plain STEP");
    let plain_bytes = std::fs::read(&plain_step).expect("read plain STEP bytes");
    let plain_sha = sha256_hex(&plain_bytes);
    let forged_sha_sidecar = plain_step.with_extension("pmi.json");
    std::fs::write(
        &forged_sha_sidecar,
        serde_json::json!({
            "schema": "AP242DIS",
            "step_sha256": "0000000000000000000000000000000000000000000000000000000000000000",
            "geometry_binding": {
                "step_sha256": "0000000000000000000000000000000000000000000000000000000000000000",
                "volume_mm3": alu_out.mass_props.volume_mm3,
                "face_count": alu_out.mass_props.num_faces,
            },
            "material": MaterialKind::AlloySteel42CrMo4.name(),
            "material_kind": MaterialKind::AlloySteel42CrMo4,
            "material_verified": true,
            "density_g_cm3": 7.85
        })
        .to_string(),
    )
    .expect("write forged sha sidecar");
    let (doc_4a, _) = PartDocument::import_from_cad_file(&plain_step, 0.25).expect("import 4a");
    assert_eq!(
        doc_4a.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(
        doc_4a
            .material_provenance_effective()
            .sidecar_rejection_reason
            .as_deref()
            .is_some_and(|r| r.contains("step_sha256")),
        "expected step_sha256 rejection reason, got {:?}",
        doc_4a.material_provenance
    );

    // 4B. Plain STEP + foreign sidecar with wrong geometry (volume/face_count mismatch) -> REJECTED!
    let foreign_step = dir.join("plain_foreign_geom.step");
    std::fs::write(&foreign_step, &plain_bytes).expect("copy plain step");
    std::fs::write(
        foreign_step.with_extension("pmi.json"),
        serde_json::json!({
            "schema": "AP242DIS",
            "step_sha256": plain_sha,
            "geometry_binding": {
                "step_sha256": plain_sha,
                "volume_mm3": 50_000.0,
                "face_count": 6,
            },
            "material": MaterialKind::TitaniumTi6Al4V.name(),
            "material_kind": MaterialKind::TitaniumTi6Al4V,
            "material_verified": true,
            "density_g_cm3": 4.43
        })
        .to_string(),
    )
    .expect("write foreign geom sidecar");
    let (doc_4b, _) = PartDocument::import_from_cad_file(&foreign_step, 0.25).expect("import 4b");
    assert_eq!(
        doc_4b.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(
        doc_4b
            .material_provenance_effective()
            .sidecar_rejection_reason
            .as_deref()
            .is_some_and(|r| r.contains("volume_mm3") || r.contains("face_count")),
        "expected geometry mismatch rejection, got {:?}",
        doc_4b.material_provenance
    );

    // 4C. Tampered single field in sealed sidecar (material_kind mutated Alu -> Ti) -> REJECTED!
    let tampered_step = dir.join("plain_tampered_seal.step");
    std::fs::write(&tampered_step, &plain_bytes).expect("copy plain step");
    let orig_seal = compute_sidecar_material_seal_sha256(
        &plain_sha,
        alu_out.mass_props.volume_mm3,
        alu_out.mass_props.num_faces,
        MaterialKind::Aluminum6061,
        2.70,
    );
    std::fs::write(
        tampered_step.with_extension("pmi.json"),
        serde_json::json!({
            "schema": "AP242DIS",
            "step_sha256": plain_sha,
            "geometry_binding": {
                "step_sha256": plain_sha,
                "volume_mm3": alu_out.mass_props.volume_mm3,
                "face_count": alu_out.mass_props.num_faces,
            },
            "material": MaterialKind::TitaniumTi6Al4V.name(),
            "material_kind": MaterialKind::TitaniumTi6Al4V,
            "material_verified": true,
            "density_g_cm3": 4.43,
            "sidecar_material_seal_sha256": orig_seal
        })
        .to_string(),
    )
    .expect("write tampered seal sidecar");
    let (doc_4c, _) = PartDocument::import_from_cad_file(&tampered_step, 0.25).expect("import 4c");
    assert_eq!(
        doc_4c.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(
        doc_4c
            .material_provenance_effective()
            .sidecar_rejection_reason
            .as_deref()
            .is_some_and(|r| r.contains("seal")),
        "expected seal tamper rejection, got {:?}",
        doc_4c.material_provenance
    );

    // 4D. Verified semantic Alu AP242 STEP + forged Steel sidecar -> STEP semantic Alu ALWAYS wins!
    let ap242_step = dir.join("alu_semantic_vs_bad_sidecar.step");
    let drw_cfg = DrawingDocument::for_part(&alu_doc);
    let drw = generate_drawing(
        &alu_doc,
        alu_solid,
        &alu_out.mesh,
        &alu_out.mass_props,
        alu_out.mass_grams,
        &drw_cfg,
    );
    export_step_ap242_with_pmi_verified(
        alu_solid,
        &drw,
        &ap242_step,
        Some(&alu_out.tnp_registry),
        false,
    )
    .expect("export ap242");
    // Overwrite sidecar with forged Steel bound to the SAME STEP SHA-256!
    let ap242_sha = sha256_hex(&std::fs::read(&ap242_step).expect("read ap242 bytes"));
    let forged_steel_seal = compute_sidecar_material_seal_sha256(
        &ap242_sha,
        alu_out.mass_props.volume_mm3,
        alu_out.mass_props.num_faces,
        MaterialKind::AlloySteel42CrMo4,
        7.85,
    );
    std::fs::write(
        ap242_step.with_extension("pmi.json"),
        serde_json::json!({
            "schema": "AP242DIS",
            "step_sha256": ap242_sha,
            "geometry_binding": {
                "step_sha256": ap242_sha,
                "volume_mm3": alu_out.mass_props.volume_mm3,
                "face_count": alu_out.mass_props.num_faces,
            },
            "material": MaterialKind::AlloySteel42CrMo4.name(),
            "material_kind": MaterialKind::AlloySteel42CrMo4,
            "material_verified": true,
            "density_g_cm3": 7.85,
            "sidecar_material_seal_sha256": forged_steel_seal
        })
        .to_string(),
    )
    .expect("overwrite with forged steel sidecar");
    let (doc_4d, _) = PartDocument::import_from_cad_file(&ap242_step, 0.25).expect("import 4d");
    assert_eq!(
        doc_4d.material,
        MaterialKind::Aluminum6061,
        "conflicting Steel sidecar MUST NEVER override verified ISO 10303 Alu6061"
    );
    assert_eq!(
        doc_4d.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    let prov_4d = doc_4d.material_provenance_effective();
    assert!(!prov_4d.sidecar_verified);
    assert!(
        prov_4d
            .sidecar_rejection_reason
            .as_deref()
            .is_some_and(|r| r.contains("conflicts")),
        "expected sidecar conflict diagnostic, got {:?}",
        prov_4d
    );

    // 4E. Positive control: valid cryptographically & geometrically bound sidecar on geometry-only STEP
    let valid_sc_step = dir.join("plain_valid_sidecar.step");
    std::fs::write(&valid_sc_step, &plain_bytes).expect("copy plain step");
    let valid_sc_path = valid_sc_step.with_extension("pmi.json");
    std::fs::write(
        &valid_sc_path,
        serde_json::json!({
            "schema": "AP242DIS",
            "step_sha256": plain_sha,
            "geometry_binding": {
                "step_sha256": plain_sha,
                "volume_mm3": alu_out.mass_props.volume_mm3,
                "face_count": alu_out.mass_props.num_faces,
            },
            "material": MaterialKind::Aluminum6061.name(),
            "material_kind": MaterialKind::Aluminum6061,
            "material_verified": true,
            "density_g_cm3": 2.70,
            "sidecar_material_seal_sha256": orig_seal
        })
        .to_string(),
    )
    .expect("write valid sidecar");
    assert!(matches!(
        verify_step_material_sidecar(
            &valid_sc_path,
            &plain_sha,
            alu_out.mass_props.volume_mm3,
            alu_out.mass_props.num_faces
        ),
        StepSidecarMaterialCheck::Verified {
            material: MaterialKind::Aluminum6061,
            ..
        }
    ));
    let (doc_4e, out_4e) =
        PartDocument::import_from_cad_file(&valid_sc_step, 0.25).expect("import 4e");
    assert_eq!(doc_4e.material, MaterialKind::Aluminum6061);
    assert_eq!(
        doc_4e.material_status,
        MaterialAssignmentStatus::ImportedSidecarVerified
    );
    assert!(doc_4e.material_provenance_effective().sidecar_verified);
    assert!((doc_4e.verified_mass_kg(&out_4e).unwrap() - 0.559089).abs() < 1e-4);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn test5_export_format_conflict_fails_closed_with_sentinel_untouched() {
    let dir = temp_lab_dir("format_conflict");
    let (doc, out) = load_alu_dn110_example();
    let solid = out.solid.as_ref().expect("DN110 solid");
    let drw_cfg = DrawingDocument::for_part(&doc);
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &drw_cfg,
    );

    // Pre-existing sentinel file MUST stay 100% byte-identical!
    let sentinel_stl = dir.join("mislabeled.stl");
    let sentinel_bytes = b"SENTINEL_EXISTING_STL_DO_NOT_OVERWRITE_19B4\n";
    std::fs::write(&sentinel_stl, sentinel_bytes).expect("write sentinel");

    // 1. Direct validator rejections across formats
    assert!(validate_export_format_extension("step", &sentinel_stl).is_err());
    assert!(validate_export_format_extension("step_ap242", &sentinel_stl).is_err());
    assert!(validate_export_format_extension("iges", &sentinel_stl).is_err());
    assert!(validate_export_format_extension("stl", Path::new("wrong.step")).is_err());
    assert!(validate_export_format_extension("3mf", Path::new("wrong.stl")).is_err());
    assert!(validate_export_format_extension("svg", Path::new("wrong.dxf")).is_err());
    assert!(validate_export_format_extension("pdf", Path::new("wrong.svg")).is_err());
    assert!(validate_export_format_extension("dxf", Path::new("wrong.pdf")).is_err());
    assert!(validate_export_format_extension("hcad", Path::new("wrong.hcproj")).is_err());
    assert!(validate_export_format_extension("hcproj", Path::new("wrong.hcasm")).is_err());
    assert!(validate_export_format_extension("hcasm", Path::new("wrong.hcad")).is_err());
    assert_eq!(
        validate_export_format_extension("step", Path::new("ok.stp")).unwrap(),
        CanonicalExportFormat::Step
    );

    // 2. export_step_with_semantic_material rejects .stl BEFORE touching sentinel!
    assert!(export_step_with_semantic_material(&doc, solid, &sentinel_stl).is_err());
    assert_eq!(
        std::fs::read(&sentinel_stl).expect("read sentinel"),
        sentinel_bytes,
        "pre-existing sentinel must remain untouched after format mismatch"
    );

    // 3. export_part_cad_checked rejects format="step" + path="mislabeled.stl"
    assert!(export_part_cad_checked(&doc, solid, "step", &sentinel_stl, None).is_err());
    assert_eq!(
        std::fs::read(&sentinel_stl).expect("read sentinel"),
        sentinel_bytes
    );

    // 4. export_document_step_ap242_with_fidelity rejects .stl BEFORE creating file or sidecar!
    assert!(export_document_step_ap242_with_fidelity(
        &doc,
        solid,
        &drw,
        &sentinel_stl,
        Some(&out.tnp_registry),
        false,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .is_err());
    assert_eq!(
        std::fs::read(&sentinel_stl).expect("read sentinel"),
        sentinel_bytes
    );
    assert!(
        !sentinel_stl.with_extension("pmi.json").exists(),
        "no sidecar may be created on rejected AP242 format conflict"
    );

    // 5. Non-existent mismatched path MUST NOT be created (0 files written)!
    let fresh_mismatch = dir.join("never_created.stl");
    assert!(export_part_cad_checked(&doc, solid, "step", &fresh_mismatch, None).is_err());
    assert!(
        !fresh_mismatch.exists(),
        "mismatched target must not be created"
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn test6_honest_stl_iges_and_native_hcad_hcproj_roundtrips() {
    let dir = temp_lab_dir("stl_iges_native");
    let (doc, out) = load_alu_dn110_example();
    let solid = out.solid.as_ref().expect("DN110 solid");
    let orig_mp = out.mass_props;
    let orig_mass = doc.verified_mass_kg(&out).expect("native Alu mass");

    // ------------------------------------------------------------------------
    // 6A. STL DN110 roundtrip + FeatureWorks faceted-mesh guard (0 hallucinated chamfers!)
    // ------------------------------------------------------------------------
    let stl_path = dir.join("dn110.stl");
    export_part_cad_checked(&doc, solid, "stl", &stl_path, Some(0.1)).expect("export DN110 STL");
    let (stl_doc, stl_out) =
        PartDocument::import_from_cad_file(&stl_path, 0.25).expect("import DN110 STL");
    let stl_solid = stl_out.solid.as_ref().expect("STL solid");
    let stl_vol_diff_pct =
        ((stl_out.mass_props.volume_mm3 - orig_mp.volume_mm3) / orig_mp.volume_mm3).abs() * 100.0;
    assert!(
        stl_out.mass_props.num_faces >= 4000,
        "expected ~4,662 STL faces, got {}",
        stl_out.mass_props.num_faces
    );
    assert!(
        stl_vol_diff_pct < 0.25,
        "expected ~0.107% STL volume diff, got {stl_vol_diff_pct:.4}%"
    );
    assert_eq!(
        stl_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(!stl_doc.geometry_provenance.has_native_feature_history());
    assert!(stl_doc.geometry_provenance.is_faceted_mesh());
    match &stl_doc.geometry_provenance {
        GeometrySourceProvenance::ImportedFacetedMesh {
            format,
            triangle_face_count,
            has_native_feature_history,
            is_faceted_mesh,
            format_limitations,
            ..
        } => {
            assert_eq!(*format, NeutralCadFormat::Stl);
            assert_eq!(*triangle_face_count, stl_out.mass_props.num_faces as usize);
            assert!(!has_native_feature_history);
            assert!(*is_faceted_mesh);
            assert!(!format_limitations.is_empty());
        }
        other => panic!("expected ImportedFacetedMesh for STL, got {other:?}"),
    }

    // FeatureWorks WITH provenance AND WITHOUT provenance -> 0 hallucinated chamfers!
    let fw_with_prov = recognize_brep_features_with_provenance(
        stl_solid,
        &stl_out.mesh,
        &stl_out.detected_threads,
        Some(&stl_doc.geometry_provenance),
    );
    let fw_raw = recognize_brep_features(stl_solid, &stl_out.mesh, &stl_out.detected_threads);
    for (lbl, fw) in [
        ("with_provenance", &fw_with_prov),
        ("heuristic_guard", &fw_raw),
    ] {
        assert_eq!(
            fw.recognition_status,
            FeatureWorksRecognitionStatus::FacetedMeshNotAnalyticBRep,
            "{lbl} must report FacetedMeshNotAnalyticBRep"
        );
        assert_eq!(
            fw.chamfers.len(),
            0,
            "{lbl} must report 0 hallucinated chamfers on faceted STL (was 29!)"
        );
        assert_eq!(fw.holes.len(), 0);
        assert_eq!(fw.fillets.len(), 0);
        assert_eq!(fw.pockets.len(), 0);
        assert!(
            fw.recognition_diagnostic
                .as_deref()
                .is_some_and(|d| d.contains("FacetedMeshNotAnalyticBRep")),
            "{lbl} diagnostic missing FacetedMeshNotAnalyticBRep: {:?}",
            fw.recognition_diagnostic
        );
    }

    // Also verify sample_hainbuch_flange (filleted DN110) STL -> 0 hallucinated chamfers (was 270!)
    let sample_doc = PartDocument::sample_hainbuch_flange();
    let sample_out = sample_doc.rebuild(0.25);
    let sample_stl = dir.join("sample_dn110.stl");
    sample_out
        .solid
        .as_ref()
        .unwrap()
        .export_stl(&sample_stl, 0.12)
        .expect("export sample STL");
    let sample_stl_solid = BrepSolid::import_stl(&sample_stl).expect("import sample STL");
    let sample_stl_mesh = sample_stl_solid.tessellate(0.25, 0.25);
    let sample_stl_fw = recognize_brep_features(&sample_stl_solid, &sample_stl_mesh, &[]);
    assert_eq!(
        sample_stl_fw.recognition_status,
        FeatureWorksRecognitionStatus::FacetedMeshNotAnalyticBRep
    );
    assert_eq!(sample_stl_fw.chamfers.len(), 0);

    // ------------------------------------------------------------------------
    // 6B. IGES DN110 roundtrip: honest metrics, CoM X quadrature diagnosis & provenance
    // ------------------------------------------------------------------------
    let iges_path = dir.join("dn110.igs");
    export_part_cad_checked(&doc, solid, "iges", &iges_path, None).expect("export DN110 IGES");
    let (iges_doc, iges_out) =
        PartDocument::import_from_cad_file(&iges_path, 0.25).expect("import DN110 IGES");
    let iges_solid = iges_out.solid.as_ref().expect("IGES solid");
    let iges_mp = iges_out.mass_props;
    let iges_vol_diff_pct =
        ((iges_mp.volume_mm3 - orig_mp.volume_mm3) / orig_mp.volume_mm3).abs() * 100.0;
    assert_eq!(iges_mp.num_faces, 25);
    assert_eq!(iges_mp.num_edges, 61);
    assert!(
        iges_vol_diff_pct < 0.001,
        "expected IGES volume diff ~0.000204%, got {iges_vol_diff_pct:.6}%"
    );
    assert_eq!(
        iges_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(!iges_doc.geometry_provenance.has_native_feature_history());
    assert!(!iges_doc.geometry_provenance.is_faceted_mesh());
    match &iges_doc.geometry_provenance {
        GeometrySourceProvenance::ImportedNeutralBRep {
            format,
            has_native_feature_history,
            format_limitations,
            ..
        } => {
            assert_eq!(*format, NeutralCadFormat::Iges);
            assert!(!has_native_feature_history);
            assert!(
                format_limitations.iter().any(|s| s.contains("Type 120") && s.contains("BRepGProp")),
                "IGES limitations must honestly document Type 120 SurfaceOfRevolution / BRepGProp behavior: {format_limitations:?}"
            );
        }
        other => panic!("expected ImportedNeutralBRep(Iges), got {other:?}"),
    }
    // Verify fine-mesh geometric CoM X of IGES solid is near 0 (< 0.005 mm), confirming the 3D
    // surface geometry itself did not physically shift by -0.053 mm (the shift is OCCT BRepGProp
    // quadrature on downgraded IGES Type 120 SurfaceOfRevolution entities).
    let iges_fine = iges_solid.tessellate(0.02, 0.05);
    let (_iges_mvol, iges_mcom) = mesh_volume_and_com(&iges_fine);
    assert!(
        iges_mcom[0].abs() < 0.005,
        "3D IGES surface geometry fine-mesh CoM.x should be near 0, got {:.6} mm (BRepGProp CoM.x={:.6} mm)",
        iges_mcom[0],
        iges_mp.center_of_mass[0]
    );

    // ------------------------------------------------------------------------
    // 6C. Native .hcad & .hcproj roundtrip preserves full parametric history + Alu material!
    // ------------------------------------------------------------------------
    let hcad_path = dir.join("dn110_alu.hcad");
    doc.save_to_file(&hcad_path).expect("save native .hcad");
    let hcad_re = PartDocument::load_from_file(&hcad_path).expect("reload native .hcad");
    assert_eq!(hcad_re.material, MaterialKind::Aluminum6061);
    assert_eq!(
        hcad_re.material_status,
        MaterialAssignmentStatus::NativeDocumentAuthoritative
    );
    assert_eq!(
        hcad_re.geometry_provenance,
        GeometrySourceProvenance::NativeParametricBRep
    );
    assert!(hcad_re.geometry_provenance.has_native_feature_history());
    assert_eq!(hcad_re.features.len(), doc.features.len());
    let hcad_re_out = hcad_re.rebuild(0.25);
    assert!((hcad_re.verified_mass_kg(&hcad_re_out).unwrap() - orig_mass).abs() < 1e-6);

    let hcproj_path = dir.join("dn110_alu.hcproj");
    let hcproj_extract = dir.join("hcproj_extract");
    let pkg = ProjectPackage::from_part(doc.clone(), None, None);
    pkg.save_hcproj(&hcproj_path).expect("save native .hcproj");
    let pkg_re =
        ProjectPackage::open_hcproj(&hcproj_path, &hcproj_extract).expect("reload native .hcproj");
    let proj_doc = pkg_re.part;
    assert_eq!(proj_doc.material, MaterialKind::Aluminum6061);
    assert_eq!(
        proj_doc.material_status,
        MaterialAssignmentStatus::NativeDocumentAuthoritative
    );
    assert!(proj_doc.geometry_provenance.has_native_feature_history());
    assert_eq!(proj_doc.features.len(), doc.features.len());
    let proj_out = proj_doc.rebuild(0.25);
    assert!((proj_doc.verified_mass_kg(&proj_out).unwrap() - orig_mass).abs() < 1e-6);
    assert_eq!(
        verify_part_engineering(&proj_doc, &min_mass_1kg_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Fail
    );
    assert_eq!(
        verify_part_engineering(&proj_doc, &max_mass_1kg_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    let _ = std::fs::remove_dir_all(&dir);
}

fn max_mass_1kg_no_gdt_spec() -> EngineeringSpec {
    EngineeringSpec {
        max_mass_kg: Some(1.0),
        verify_pmi_gdt: false,
        ..EngineeringSpec::default()
    }
}

fn assert_all_fem_entry_points_reject(
    doc: &PartDocument,
    build: &hainbuch_core::RebuildOutput,
    label: &str,
) {
    let ctx = JobContext::new();
    let base_fem_cfg = FemConfig {
        material: doc.material,
        grid_resolution: 4,
        ..FemConfig::default()
    };
    assert!(
        FemSolveSnapshot::capture(doc, build).is_err(),
        "{label}: FemSolveSnapshot::capture must reject drifted/unverified linked STEP"
    );
    assert!(
        run_fem_analysis_for_document(doc, build, &base_fem_cfg, &ctx).is_err(),
        "{label}: static FEM must reject drifted/unverified linked STEP"
    );
    assert!(
        run_modal_analysis_for_document(
            doc,
            build,
            &ModalFemConfig::from_fem_config(base_fem_cfg.clone(), 2),
            &ctx,
        )
        .is_err(),
        "{label}: modal FEM must reject drifted/unverified linked STEP"
    );
    assert!(
        run_thermal_analysis_for_document(
            doc,
            build,
            &ThermalFemConfig::from_fem_config(base_fem_cfg.clone(), 80.0, 20.0, 167.0),
            &ctx,
        )
        .is_err(),
        "{label}: thermal FEM must reject drifted/unverified linked STEP"
    );
    assert!(
        run_buckling_analysis_for_document(
            doc,
            build,
            &BucklingFemConfig::from_fem_config(base_fem_cfg, 1),
            &ctx,
        )
        .is_err(),
        "{label}: buckling FEM must reject drifted/unverified linked STEP"
    );
}

#[test]
fn test7_c19c_pkgf_unchanged_linked_step_hcad_reload_verify_and_hcproj_embed() {
    let dir = temp_lab_dir("c19c_pkgf_unchanged");
    let (alu_doc, alu_out) = load_alu_dn110_example();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 Alu solid");

    // 1. Export DN110 Aluminum6061 as linked.step (no sidecar) and steel.step for .hcproj control.
    let linked_step = dir.join("linked.step");
    let exp_alu =
        export_step_with_semantic_material(&alu_doc, alu_solid, &linked_step).expect("export alu");
    assert!(!linked_step.with_extension("pmi.json").exists());

    let mut steel_src_doc = alu_doc.clone();
    steel_src_doc.material = MaterialKind::AlloySteel42CrMo4;
    let steel_step = dir.join("steel.step");
    export_step_with_semantic_material(&steel_src_doc, alu_solid, &steel_step)
        .expect("export steel");

    // 2. Open linked.step -> save linked.hcad.
    let (linked_doc, linked_out) =
        PartDocument::import_from_cad_file(&linked_step, 0.25).expect("import linked.step");
    assert_eq!(linked_doc.material, MaterialKind::Aluminum6061);
    assert_eq!(
        linked_doc.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    let prov = linked_doc.material_provenance_effective();
    assert_eq!(
        prov.linked_source_sha256.as_deref(),
        Some(exp_alu.step_sha256.as_str())
    );
    assert!(!prov.linked_sidecar_present);
    assert!(!prov.source_drift_detected);
    assert!(prov
        .linked_expected_volume_mm3
        .is_some_and(|v| (v - 207_070.11).abs() < 1.0));
    assert_eq!(prov.linked_expected_face_count, Some(25));

    let linked_hcad = dir.join("linked.hcad");
    linked_doc
        .save_to_file(&linked_hcad)
        .expect("save linked.hcad");

    // 3. Reload linked.hcad (both load_from_file & load_from_file_with_evidence) -> unchanged PASS!
    let reloaded = PartDocument::load_from_file(&linked_hcad).expect("reload linked.hcad");
    let (reloaded_ev, env_opt) =
        PartDocument::load_from_file_with_evidence(&linked_hcad).expect("reload with evidence");
    assert!(env_opt.is_none());
    for (lbl, doc) in [
        ("load_from_file", &reloaded),
        ("with_evidence", &reloaded_ev),
    ] {
        assert_eq!(
            doc.material_status,
            MaterialAssignmentStatus::ImportedStepSemanticVerified,
            "{lbl} unchanged linked.hcad must remain ImportedStepSemanticVerified"
        );
        assert_eq!(doc.material, MaterialKind::Aluminum6061);
        assert!(doc.has_verified_material());
        assert!(!doc.material_provenance_effective().source_drift_detected);
        let audit = doc.audit_linked_cad_sources(None);
        assert!(audit.has_linked_sources);
        assert!(!audit.drift_detected);
        assert!(audit.effective_material_verified);
        assert_eq!(
            audit.entries[0].status,
            LinkedCadSourceStatus::VerifiedUnchanged
        );
    }

    let rep = verify_part_engineering(&reloaded, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(
        rep.overall_verdict,
        OverallEngineeringVerdict::Pass,
        "unchanged linked.hcad must PASS: {:?}",
        rep.checks
    );
    assert!(rep.overall_passed);
    assert!(rep.drawing_release_allowed);
    assert_eq!(
        rep.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    let verified_kg = rep.verified_mass_kg.expect("verified Alu mass");
    assert!(
        (verified_kg - 0.559_089_3).abs() < 1e-3,
        "expected ~0.5590893 kg, got {verified_kg:.7}"
    );
    assert!((rep.mass_kg - verified_kg).abs() < 1e-9);
    assert!(rep
        .linked_source_audit
        .as_ref()
        .is_some_and(|a| a.has_linked_sources && !a.drift_detected));

    // Evidence graph on unchanged linked.hcad must mark NODE_MATERIAL Valid/Pass.
    let sc = EngineeringScenario::default();
    let g = EngineeringEvidenceGraph::build(&reloaded, &linked_out, &sc);
    let mat_node = g.nodes.get(NODE_MATERIAL).expect("NODE_MATERIAL");
    assert_eq!(mat_node.status, EvidenceStatus::Valid);
    assert!(g.is_current_for_build(&reloaded, &linked_out, &sc));

    // Downstream parametric edit (HoleWizard) on unchanged linked STEP must NOT falsely trigger drift!
    let mut edited = reloaded.clone();
    edited.push_feature(
        "DownstreamPinHole",
        FeatureKind::HoleWizard {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            x_mm: 30.0,
            y_mm: 0.0,
            diameter_mm: 6.0,
            depth_mm: 20.0,
            through_all: true,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: None,
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    let edited_out = edited.rebuild(0.25);
    assert!(!edited_out.has_errors(), "{:?}", edited_out.diagnostics);
    let edited_audit = edited.audit_linked_cad_sources(Some(&edited_out));
    assert!(
        !edited_audit.drift_detected,
        "downstream parametric edit on unchanged linked STEP must not falsely flag drift: {:?}",
        edited_audit
    );
    assert!(edited.verified_mass_kg(&edited_out).is_some());

    // 4. Embedded .hcproj archive snapshot MUST remain 100% unaffected when external linked.step is swapped!
    let hcproj_path = dir.join("embedded_linked.hcproj");
    let hcproj_extract = dir.join("embedded_extract");
    ProjectPackage::from_part(linked_doc, None, None)
        .save_hcproj(&hcproj_path)
        .expect("save .hcproj with embedded STEP");
    // Now overwrite the external linked.step with steel.step!
    std::fs::copy(&steel_step, &linked_step).expect("overwrite external linked.step with steel");
    let reopened_pkg = ProjectPackage::open_hcproj(&hcproj_path, &hcproj_extract)
        .expect("open .hcproj after external swap");
    let emb_doc = reopened_pkg.part;
    assert_eq!(
        emb_doc.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    assert_eq!(emb_doc.material, MaterialKind::Aluminum6061);
    let emb_out = emb_doc.rebuild(0.25);
    let emb_audit = emb_doc.audit_linked_cad_sources(Some(&emb_out));
    assert!(
        !emb_audit.drift_detected && emb_audit.effective_material_verified,
        "embedded .hcproj STEP must stay unaffected by external linked.step swap: {:?}",
        emb_audit
    );
    let emb_rep = verify_part_engineering(&emb_doc, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(emb_rep.overall_verdict, OverallEngineeringVerdict::Pass);
    assert!((emb_rep.verified_mass_kg.expect("embedded alu mass") - 0.559_089_3).abs() < 1e-3);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn test8_c19c_pkgf_linked_step_swapped_same_geometry_steel_fails_closed_no_stale_reopen_and_refresh(
) {
    let dir = temp_lab_dir("c19c_pkgf_swap_steel");
    let (alu_doc, alu_out) = load_alu_dn110_example();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 solid");

    // 1. Export DN110 Alu as linked.step and same geometry Steel as steel.step (no sidecars).
    let linked_step = dir.join("linked.step");
    let exp_alu =
        export_step_with_semantic_material(&alu_doc, alu_solid, &linked_step).expect("export alu");
    let alu_sha = exp_alu.step_sha256;

    let mut steel_doc_src = alu_doc.clone();
    steel_doc_src.material = MaterialKind::AlloySteel42CrMo4;
    let steel_step = dir.join("steel.step");
    let exp_steel = export_step_with_semantic_material(&steel_doc_src, alu_solid, &steel_step)
        .expect("export steel");
    let steel_sha = exp_steel.step_sha256;
    assert_ne!(alu_sha, steel_sha);

    // Raw steel.step baseline: FAIL (~1.62550036 kg > 1 kg).
    let (raw_steel_doc, raw_steel_out) =
        PartDocument::import_from_cad_file(&steel_step, 0.25).expect("import raw steel.step");
    let raw_steel_mass = raw_steel_doc
        .verified_mass_kg(&raw_steel_out)
        .expect("raw steel mass");
    assert!(
        (raw_steel_mass - 1.625_500_36).abs() < 1e-3,
        "expected raw steel mass ~1.62550036 kg, got {raw_steel_mass:.8}"
    );
    assert_eq!(
        verify_part_engineering(&raw_steel_doc, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Fail
    );

    // 2. Open linked.step -> save linked.hcad -> baseline PASS (~0.5590893 kg).
    let (in_mem_doc, pre_swap_out) =
        PartDocument::import_from_cad_file(&linked_step, 0.25).expect("import linked.step");
    let linked_hcad = dir.join("linked.hcad");
    in_mem_doc
        .save_to_file(&linked_hcad)
        .expect("save linked.hcad");
    assert_eq!(
        verify_part_engineering(&in_mem_doc, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    // Capture pre-swap Evidence Graph on in_mem_doc.
    let sc = EngineeringScenario::default();
    let mut ev_graph = EngineeringEvidenceGraph::build(&in_mem_doc, &pre_swap_out, &sc);
    assert!(ev_graph.is_current_for_build(&in_mem_doc, &pre_swap_out, &sc));

    // 3. Replace ONLY linked.step on disk with steel.step (same geometry, different SHA + Steel!).
    std::fs::copy(&steel_step, &linked_step).expect("overwrite linked.step with steel.step");

    // 3A. Even an already-loaded in-memory &PartDocument (without calling load_from_file!) MUST fail closed!
    let in_mem_rebuilt = in_mem_doc.rebuild(0.25);
    assert_eq!(
        in_mem_rebuilt.mass_grams, 0.0,
        "rebuild() on stale in-memory linked doc MUST NOT emit stale Alu mass"
    );
    assert_eq!(in_mem_doc.verified_mass_kg(&in_mem_rebuilt), None);
    let in_mem_rep = verify_part_engineering(&in_mem_doc, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(
        in_mem_rep.overall_verdict,
        OverallEngineeringVerdict::NotVerified,
        "swapped linked.step must NEVER falsely PASS as 0.559 kg Alu: {:?}",
        in_mem_rep.checks
    );
    assert!(!in_mem_rep.overall_passed);
    assert!(!in_mem_rep.drawing_release_allowed);
    assert_eq!(
        in_mem_rep.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert_eq!(in_mem_rep.verified_mass_kg, None);
    assert_eq!(in_mem_rep.mass_kg, 0.0);
    assert_all_fem_entry_points_reject(&in_mem_doc, &in_mem_rebuilt, "in_mem_swapped_steel");

    // Evidence Graph MUST immediately detect live swap & fail closed on NODE_MATERIAL!
    assert!(
        !ev_graph.is_current_for_build(&in_mem_doc, &in_mem_rebuilt, &sc),
        "Evidence Graph must flip stale immediately when linked.step is swapped"
    );
    let _ = ev_graph.refresh_incremental(&in_mem_doc, &in_mem_rebuilt, &sc);
    assert!(!ev_graph.release_allowed);
    assert!(ev_graph.fem_material_sha256.is_empty());
    let mat_node = ev_graph.nodes.get(NODE_MATERIAL).expect("NODE_MATERIAL");
    assert_eq!(mat_node.status, EvidenceStatus::NotVerified);

    // Passing stale pre_swap_out to confirm_linked_cad_source_refresh MUST be rejected fail-closed!
    let mut stale_confirm_doc = in_mem_doc.clone();
    assert!(
        stale_confirm_doc
            .confirm_linked_cad_source_refresh(&pre_swap_out, None)
            .is_err(),
        "confirm_linked_cad_source_refresh must reject stale RebuildOutput"
    );

    // 3B. Reload linked.hcad from disk -> automatic reconciliation demotes immediately!
    let reloaded = PartDocument::load_from_file(&linked_hcad).expect("reload linked.hcad");
    assert_eq!(
        reloaded.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(!reloaded.has_verified_material());
    assert_eq!(reloaded.verified_material(), None);
    let rprov = reloaded.material_provenance_effective();
    assert!(rprov.source_drift_detected);
    assert_eq!(
        rprov.detected_live_source_sha256.as_deref(),
        Some(steel_sha.as_str())
    );
    assert_eq!(
        rprov.linked_source_sha256.as_deref(),
        Some(steel_sha.as_str()),
        "reconciled linked_source_sha256 must NOT retain old stale Alu SHA"
    );
    assert_eq!(
        rprov.detected_live_material,
        Some(MaterialKind::AlloySteel42CrMo4)
    );
    let reason = rprov
        .source_drift_reason
        .as_deref()
        .expect("drift reason populated");
    assert!(
        reason.contains(&alu_sha)
            && reason.contains(&steel_sha)
            && reason.contains("AlloySteel42CrMo4"),
        "drift reason must name old SHA, live SHA, and newly detected Steel material: {reason}"
    );
    assert!(
        reloaded
            .step_import_provenance
            .iter()
            .all(|p| p.source_sha256.as_deref() != Some(alu_sha.as_str())),
        "step_import_provenance must NOT preserve stale pre-swap Alu SHA"
    );

    // 3C. Save reopened.hcad -> reload reopened.hcad: NEVER preserves old stale SHA or Verified status!
    let reopened_hcad = dir.join("reopened.hcad");
    reloaded
        .save_to_file(&reopened_hcad)
        .expect("save reopened.hcad");
    let raw_reopened_json =
        std::fs::read_to_string(&reopened_hcad).expect("read reopened.hcad JSON");
    let raw_reopened_val: serde_json::Value =
        serde_json::from_str(&raw_reopened_json).expect("parse reopened JSON");
    assert_eq!(
        raw_reopened_val
            .get("material_status")
            .and_then(|v| v.as_str()),
        Some("unassigned_unknown"),
        "reopened.hcad MUST NOT preserve stale ImportedStepSemanticVerified material_status!"
    );
    assert_eq!(
        raw_reopened_val
            .pointer("/material_provenance/status")
            .and_then(|v| v.as_str()),
        Some("unassigned_unknown"),
        "reopened.hcad MUST NOT preserve stale ImportedStepSemanticVerified provenance status!"
    );
    assert_eq!(
        raw_reopened_val
            .pointer("/material_provenance/linked_source_sha256")
            .and_then(|v| v.as_str()),
        Some(steel_sha.as_str())
    );
    assert_eq!(
        raw_reopened_val
            .pointer("/material_provenance/source_drift_detected")
            .and_then(|v| v.as_bool()),
        Some(true)
    );
    assert_ne!(
        raw_reopened_val
            .pointer("/step_import_provenance/0/source_sha256")
            .and_then(|v| v.as_str()),
        Some(alu_sha.as_str()),
        "reopened.hcad step_import_provenance MUST NOT preserve stale Alu SHA!"
    );

    let mut reopened = PartDocument::load_from_file(&reopened_hcad).expect("reload reopened.hcad");
    assert_eq!(
        reopened.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(!reopened.has_verified_material());
    assert!(
        reopened
            .material_provenance_effective()
            .source_drift_detected
    );
    let reopened_out = reopened.rebuild(0.25);
    assert_eq!(reopened_out.mass_grams, 0.0);
    assert_eq!(reopened.verified_mass_kg(&reopened_out), None);
    let reopened_rep = verify_part_engineering(&reopened, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(
        reopened_rep.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert_eq!(reopened_rep.verified_mass_kg, None);
    assert_all_fem_entry_points_reject(&reopened, &reopened_out, "reopened_unconfirmed");

    // 4. Explicit user re-confirmation -> adopts AlloySteel42CrMo4 (~1.62550036 kg) -> max_mass 1 kg FAIL!
    let refresh_rep = reopened
        .confirm_linked_cad_source_refresh(&reopened_out, None)
        .expect("explicit confirm refresh on steel.step");
    assert!(!refresh_rep.drift_detected);
    assert!(refresh_rep.effective_material_verified);
    assert_eq!(reopened.material, MaterialKind::AlloySteel42CrMo4);
    assert_eq!(
        reopened.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    assert!(
        !reopened
            .material_provenance_effective()
            .source_drift_detected
    );
    assert_eq!(
        reopened
            .material_provenance_effective()
            .linked_source_sha256
            .as_deref(),
        Some(steel_sha.as_str())
    );
    let confirmed_mass = reopened
        .verified_mass_kg(&reopened_out)
        .expect("confirmed steel mass");
    assert!(
        (confirmed_mass - 1.625_500_36).abs() < 1e-3,
        "expected ~1.62550036 kg after explicit Steel refresh, got {confirmed_mass:.8}"
    );
    let confirmed_rep = verify_part_engineering(&reopened, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(
        confirmed_rep.overall_verdict,
        OverallEngineeringVerdict::Fail,
        "Steel 1.6255 kg must FAIL max_mass 1 kg budget"
    );
    assert!((confirmed_rep.verified_mass_kg.expect("steel mass") - 1.625_500_36).abs() < 1e-3);

    // Save confirmed.hcad -> reload -> stays ImportedStepSemanticVerified Steel!
    let confirmed_hcad = dir.join("confirmed.hcad");
    reopened
        .save_to_file(&confirmed_hcad)
        .expect("save confirmed.hcad");
    let confirmed_re =
        PartDocument::load_from_file(&confirmed_hcad).expect("reload confirmed.hcad");
    assert_eq!(
        confirmed_re.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    assert_eq!(confirmed_re.material, MaterialKind::AlloySteel42CrMo4);
    assert_eq!(
        verify_part_engineering(&confirmed_re, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Fail
    );

    // 5. Legacy linked .hcad WITHOUT linked_source_sha256 (simulating 116495a format) MUST fail closed!
    let mut legacy_val: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&linked_hcad).expect("read linked_hcad"))
            .expect("parse linked_hcad");
    if let Some(mp_obj) = legacy_val
        .get_mut("material_provenance")
        .and_then(|v| v.as_object_mut())
    {
        mp_obj.remove("linked_source_sha256");
        mp_obj.remove("linked_source_path");
        mp_obj.remove("linked_sidecar_path");
        mp_obj.remove("linked_sidecar_sha256");
        mp_obj.remove("linked_sidecar_present");
        mp_obj.remove("linked_expected_volume_mm3");
        mp_obj.remove("linked_expected_face_count");
    }
    let legacy_hcad = dir.join("legacy_116495a.hcad");
    std::fs::write(
        &legacy_hcad,
        serde_json::to_string_pretty(&legacy_val).expect("serialize legacy"),
    )
    .expect("write legacy_116495a.hcad");
    let legacy_loaded =
        PartDocument::load_from_file(&legacy_hcad).expect("load legacy linked hcad");
    assert_eq!(
        legacy_loaded.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(
        legacy_loaded
            .material_provenance_effective()
            .source_drift_detected
    );
    let legacy_rep = verify_part_engineering(&legacy_loaded, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(
        legacy_rep.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn test9_c19c_pkgf_linked_step_swapped_changed_geometry_sample_flange_steel() {
    let dir = temp_lab_dir("c19c_pkgf_swap_sample_geom");
    let (alu_doc, alu_out) = load_alu_dn110_example();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 Alu solid");

    // 1. Export DN110 Alu (~207,070.11 mm³) as linked.step, and sample_hainbuch_flange Steel (~208,317.35 mm³).
    let linked_step = dir.join("linked.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &linked_step).expect("export alu");

    let mut sample_steel_doc = PartDocument::sample_hainbuch_flange();
    sample_steel_doc.material = MaterialKind::AlloySteel42CrMo4;
    let sample_steel_out = sample_steel_doc.rebuild(0.25);
    let sample_steel_solid = sample_steel_out
        .solid
        .as_ref()
        .expect("sample_hainbuch_flange solid");
    assert!(
        (sample_steel_out.mass_props.volume_mm3 - 208_317.35).abs() < 2.0,
        "expected sample_hainbuch_flange volume ~208,317.35 mm³, got {:.4}",
        sample_steel_out.mass_props.volume_mm3
    );
    let sample_steel_step = dir.join("sample_flange_steel.step");
    export_step_with_semantic_material(&sample_steel_doc, sample_steel_solid, &sample_steel_step)
        .expect("export sample_flange steel");

    // Baseline linked.hcad: PASS (~0.5590893 kg).
    let (mut cached_doc, _) =
        PartDocument::import_from_cad_file(&linked_step, 0.25).expect("import linked.step");
    let linked_hcad = dir.join("linked.hcad");
    cached_doc
        .save_to_file(&linked_hcad)
        .expect("save linked.hcad");
    let mut cache = RebuildCache::default();
    let (warm_out, warm_audit) = cached_doc.rebuild_incremental_and_reconcile(&mut cache, 0.25);
    assert!(!warm_audit.drift_detected);
    assert!((warm_out.mass_props.volume_mm3 - 207_070.11).abs() < 2.0);
    assert!((warm_out.mass_grams - 559.0893).abs() < 1.0);

    // 2. Replace linked.step with sample_flange_steel.step (BOTH geometry 207070 -> 208317 mm³ AND Steel!).
    std::fs::copy(&sample_steel_step, &linked_step).expect("replace with sample_flange steel");

    // 2A. Incremental rebuild with warm cache MUST invalidate cache, rebuild NEW geometry (208,317.35 mm³),
    //     and fail closed (mass_grams == 0.0, NEVER 562.45685 g Alu!).
    let (swapped_cached_out, swapped_cached_audit) =
        cached_doc.rebuild_incremental_and_reconcile(&mut cache, 0.25);
    assert!(
        (swapped_cached_out.mass_props.volume_mm3 - 208_317.35).abs() < 2.0,
        "expected rebuilt volume ~208,317.35 mm³, got {:.4}",
        swapped_cached_out.mass_props.volume_mm3
    );
    assert_eq!(
        swapped_cached_out.mass_grams, 0.0,
        "drifted linked STEP MUST NOT report stale Alu mass 562.46 g"
    );
    assert!(swapped_cached_audit.drift_detected);
    assert!(!swapped_cached_audit.effective_material_verified);
    let drift_msg = swapped_cached_audit
        .drift_reason
        .as_deref()
        .expect("geometry + SHA drift reason");
    assert!(
        drift_msg.contains("volume changed") && drift_msg.contains("AlloySteel42CrMo4"),
        "drift reason must report BOTH geometry volume delta and live Steel material: {drift_msg}"
    );

    // 2B. Reload linked.hcad from disk -> verify_part_engineering updates geometry while failing closed!
    let mut reloaded = PartDocument::load_from_file(&linked_hcad).expect("reload linked.hcad");
    assert_eq!(
        reloaded.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    let rep = verify_part_engineering(&reloaded, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert!(
        (rep.volume_mm3 - 208_317.35).abs() < 2.0,
        "verify must rebuild new geometry ~208,317.35 mm³, got {:.4}",
        rep.volume_mm3
    );
    assert_eq!(
        rep.overall_verdict,
        OverallEngineeringVerdict::NotVerified,
        "must NOT produce false 0.56245685 kg Alu PASS: {:?}",
        rep.checks
    );
    assert!(!rep.overall_passed);
    assert!(!rep.drawing_release_allowed);
    assert_eq!(rep.verified_mass_kg, None);
    assert_eq!(rep.mass_kg, 0.0);
    assert_eq!(
        rep.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    let out_re = reloaded.rebuild(0.25);
    assert_all_fem_entry_points_reject(&reloaded, &out_re, "swapped_sample_flange_geom");

    // 3. After explicit confirm_linked_cad_source_refresh -> Steel 1.63529121 kg -> FAIL max_mass 1 kg!
    let refresh = reloaded
        .confirm_linked_cad_source_refresh(&out_re, None)
        .expect("explicit confirm sample_flange steel");
    assert!(!refresh.drift_detected && refresh.effective_material_verified);
    assert_eq!(reloaded.material, MaterialKind::AlloySteel42CrMo4);
    assert_eq!(
        reloaded.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    let steel_mass = reloaded
        .verified_mass_kg(&out_re)
        .expect("sample_flange steel mass");
    assert!(
        (steel_mass - 1.635_291_21).abs() < 1e-3,
        "expected ~1.63529121 kg, got {steel_mass:.8}"
    );
    let rep_after = verify_part_engineering(&reloaded, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(
        rep_after.overall_verdict,
        OverallEngineeringVerdict::Fail,
        "refreshed sample_flange Steel (1.6353 kg) must FAIL max_mass 1 kg"
    );
    assert!((rep_after.verified_mass_kg.expect("mass") - 1.635_291_21).abs() < 1e-3);

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn test10_c19c_pkgf_plain_deleted_and_sidecar_tamper_remove_swap_fail_closed() {
    let dir = temp_lab_dir("c19c_pkgf_plain_del_sidecar");
    let (alu_doc, alu_out) = load_alu_dn110_example();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 Alu solid");

    // Prepare plain STEP (no semantic material) and semantic Alu STEP.
    let plain_master = dir.join("plain_master.step");
    alu_solid
        .export_step(&plain_master)
        .expect("export plain STEP");
    let plain_bytes = std::fs::read(&plain_master).expect("read plain bytes");
    let plain_sha = sha256_hex(&plain_bytes);

    let alu_master = dir.join("alu_master.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &alu_master).expect("export alu STEP");

    // ------------------------------------------------------------------------
    // 4A. Replace linked.step with plain STEP (no material) -> NOT_VERIFIED,
    //     FEM blocked, explicit refresh without override fails closed!
    // ------------------------------------------------------------------------
    let linked_4a = dir.join("linked_4a.step");
    std::fs::copy(&alu_master, &linked_4a).expect("copy alu");
    let (doc_4a, _) = PartDocument::import_from_cad_file(&linked_4a, 0.25).expect("import 4a");
    let hcad_4a = dir.join("linked_4a.hcad");
    doc_4a.save_to_file(&hcad_4a).expect("save 4a");

    std::fs::copy(&plain_master, &linked_4a).expect("replace with plain STEP");
    let mut re_4a = PartDocument::load_from_file(&hcad_4a).expect("reload 4a");
    assert_eq!(
        re_4a.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    let out_4a = re_4a.rebuild(0.25);
    assert_eq!(out_4a.mass_grams, 0.0);
    let rep_4a = verify_part_engineering(&re_4a, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(
        rep_4a.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert_eq!(rep_4a.verified_mass_kg, None);
    assert_all_fem_entry_points_reject(&re_4a, &out_4a, "4a_plain_swap");
    assert!(
        re_4a
            .confirm_linked_cad_source_refresh(&out_4a, None)
            .is_err(),
        "4a: explicit refresh without override MUST fail closed on plain STEP"
    );
    assert_eq!(
        re_4a.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    // Explicit override succeeds cleanly!
    let ok_ov = re_4a
        .confirm_linked_cad_source_refresh(&out_4a, Some(MaterialKind::Aluminum6061))
        .expect("4a explicit override");
    assert!(!ok_ov.drift_detected && ok_ov.effective_material_verified);
    assert_eq!(
        verify_part_engineering(&re_4a, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    // ------------------------------------------------------------------------
    // 4B. Delete linked.step from disk -> fails closed, FEM blocked, refresh fails closed!
    // ------------------------------------------------------------------------
    let linked_4b = dir.join("linked_4b.step");
    std::fs::copy(&alu_master, &linked_4b).expect("copy alu 4b");
    let (doc_4b, _) = PartDocument::import_from_cad_file(&linked_4b, 0.25).expect("import 4b");
    let hcad_4b = dir.join("linked_4b.hcad");
    doc_4b.save_to_file(&hcad_4b).expect("save 4b");

    std::fs::remove_file(&linked_4b).expect("delete linked_4b.step");
    let mut re_4b = PartDocument::load_from_file(&hcad_4b).expect("reload 4b after delete");
    assert_eq!(
        re_4b.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    let audit_4b = re_4b.audit_linked_cad_sources(None);
    assert!(audit_4b.drift_detected);
    assert_eq!(
        audit_4b.entries[0].status,
        LinkedCadSourceStatus::SourceMissingOrUnreadable
    );
    let out_4b = re_4b.rebuild(0.25);
    assert!(out_4b.solid.is_none());
    assert_eq!(out_4b.mass_grams, 0.0);
    let rep_4b = verify_part_engineering(&re_4b, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert!(!rep_4b.overall_passed);
    assert!(!rep_4b.drawing_release_allowed);
    assert_eq!(
        rep_4b.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert_eq!(rep_4b.verified_mass_kg, None);
    assert!(rep_4b
        .checks
        .iter()
        .any(|c| c.category == "Material" && c.status == CheckStatus::NotVerified));
    assert_all_fem_entry_points_reject(&re_4b, &out_4b, "4b_deleted_step");
    assert!(re_4b
        .confirm_linked_cad_source_refresh(&out_4b, None)
        .is_err());
    assert!(re_4b
        .confirm_linked_cad_source_refresh(&out_4b, Some(MaterialKind::Aluminum6061))
        .is_err());

    // ------------------------------------------------------------------------
    // 4C. Plain STEP + valid .pmi.json sidecar (ImportedSidecarVerified):
    //     tamper / swap / remove sidecar -> ALL fail closed!
    // ------------------------------------------------------------------------
    let linked_4c = dir.join("linked_4c.step");
    std::fs::write(&linked_4c, &plain_bytes).expect("write plain 4c");
    let sc_4c = linked_4c.with_extension("pmi.json");
    let make_sidecar_json = |mat: MaterialKind, density: f64, seal: &str| {
        serde_json::json!({
            "schema": "AP242DIS",
            "step_sha256": plain_sha,
            "geometry_binding": {
                "step_sha256": plain_sha,
                "volume_mm3": alu_out.mass_props.volume_mm3,
                "face_count": alu_out.mass_props.num_faces,
            },
            "material": mat.name(),
            "material_kind": mat,
            "material_verified": true,
            "density_g_cm3": density,
            "sidecar_material_seal_sha256": seal
        })
        .to_string()
    };
    let alu_seal = compute_sidecar_material_seal_sha256(
        &plain_sha,
        alu_out.mass_props.volume_mm3,
        alu_out.mass_props.num_faces,
        MaterialKind::Aluminum6061,
        2.70,
    );
    std::fs::write(
        &sc_4c,
        make_sidecar_json(MaterialKind::Aluminum6061, 2.70, &alu_seal),
    )
    .expect("write valid alu sidecar");
    let (doc_4c, _) = PartDocument::import_from_cad_file(&linked_4c, 0.25).expect("import 4c");
    assert_eq!(
        doc_4c.material_status,
        MaterialAssignmentStatus::ImportedSidecarVerified
    );
    let hcad_4c = dir.join("linked_4c.hcad");
    doc_4c.save_to_file(&hcad_4c).expect("save 4c");
    // Unchanged reload stays ImportedSidecarVerified PASS!
    let ok_4c = PartDocument::load_from_file(&hcad_4c).expect("reload unchanged 4c");
    assert_eq!(
        ok_4c.material_status,
        MaterialAssignmentStatus::ImportedSidecarVerified
    );
    assert_eq!(
        verify_part_engineering(&ok_4c, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    // 4C-i: Tamper sidecar (corrupt seal / mutate material to Titanium) -> NOT_VERIFIED + refresh(None) Err!
    std::fs::write(
        &sc_4c,
        make_sidecar_json(MaterialKind::TitaniumTi6Al4V, 4.43, &alu_seal),
    )
    .expect("write tampered sidecar");
    let mut tamper_4c = PartDocument::load_from_file(&hcad_4c).expect("reload tampered 4c");
    assert_eq!(
        tamper_4c.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    let out_tamper_4c = tamper_4c.rebuild(0.25);
    assert_eq!(
        verify_part_engineering(&tamper_4c, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert_all_fem_entry_points_reject(&tamper_4c, &out_tamper_4c, "4c_tampered_sidecar");
    assert!(
        tamper_4c
            .confirm_linked_cad_source_refresh(&out_tamper_4c, None)
            .is_err(),
        "4c: refresh without override must reject tampered sidecar"
    );

    // 4C-ii: Swap sidecar with another validly sealed sidecar (Steel) -> MUST fail closed (NO silent switch!)
    let steel_seal = compute_sidecar_material_seal_sha256(
        &plain_sha,
        alu_out.mass_props.volume_mm3,
        alu_out.mass_props.num_faces,
        MaterialKind::AlloySteel42CrMo4,
        7.85,
    );
    std::fs::write(
        &sc_4c,
        make_sidecar_json(MaterialKind::AlloySteel42CrMo4, 7.85, &steel_seal),
    )
    .expect("swap sidecar to valid steel");
    let swapped_sc_4c = PartDocument::load_from_file(&hcad_4c).expect("reload swapped sidecar 4c");
    assert_eq!(
        swapped_sc_4c.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert_eq!(
        swapped_sc_4c
            .material_provenance_effective()
            .detected_live_material,
        Some(MaterialKind::AlloySteel42CrMo4)
    );
    assert_eq!(
        verify_part_engineering(&swapped_sc_4c, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    let out_swapped_sc = swapped_sc_4c.rebuild(0.25);
    assert_all_fem_entry_points_reject(&swapped_sc_4c, &out_swapped_sc, "4c_swapped_sidecar");

    // 4C-iii: Remove sidecar -> NOT_VERIFIED, FEM blocked, refresh(None) fails closed!
    std::fs::remove_file(&sc_4c).expect("remove sidecar 4c");
    let mut removed_sc_4c =
        PartDocument::load_from_file(&hcad_4c).expect("reload removed sidecar 4c");
    assert_eq!(
        removed_sc_4c.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    let out_removed_sc = removed_sc_4c.rebuild(0.25);
    assert_eq!(
        verify_part_engineering(&removed_sc_4c, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert_all_fem_entry_points_reject(&removed_sc_4c, &out_removed_sc, "4c_removed_sidecar");
    assert!(removed_sc_4c
        .confirm_linked_cad_source_refresh(&out_removed_sc, None)
        .is_err());

    // ------------------------------------------------------------------------
    // 4D. Semantic AP242 STEP + valid sidecar -> tamper or remove sidecar fails closed!
    // ------------------------------------------------------------------------
    let linked_4d = dir.join("linked_4d_ap242.step");
    let drw_cfg = DrawingDocument::for_part(&alu_doc);
    let drw = generate_drawing(
        &alu_doc,
        alu_solid,
        &alu_out.mesh,
        &alu_out.mass_props,
        alu_out.mass_grams,
        &drw_cfg,
    );
    export_document_step_ap242_with_fidelity(
        &alu_doc,
        alu_solid,
        &drw,
        &linked_4d,
        Some(&alu_out.tnp_registry),
        false,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("export AP242 4d");
    let (doc_4d, _) = PartDocument::import_from_cad_file(&linked_4d, 0.25).expect("import 4d");
    let hcad_4d = dir.join("linked_4d.hcad");
    doc_4d.save_to_file(&hcad_4d).expect("save 4d");

    // Tamper AP242 sidecar -> reload NOT_VERIFIED, FEM blocked, refresh(None) fails closed!
    let sc_4d = linked_4d.with_extension("pmi.json");
    std::fs::write(&sc_4d, r#"{"schema":"AP242DIS","step_sha256":"0000000000000000000000000000000000000000000000000000000000000000","material_kind":"AlloySteel42CrMo4"}"#)
        .expect("tamper AP242 sidecar");
    let mut re_4d_tamper = PartDocument::load_from_file(&hcad_4d).expect("reload tampered 4d");
    assert_eq!(
        re_4d_tamper.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    let out_4d_tamper = re_4d_tamper.rebuild(0.25);
    assert_eq!(
        verify_part_engineering(&re_4d_tamper, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert_all_fem_entry_points_reject(&re_4d_tamper, &out_4d_tamper, "4d_tampered_ap242_sidecar");
    assert!(
        re_4d_tamper
            .confirm_linked_cad_source_refresh(&out_4d_tamper, None)
            .is_err(),
        "4d: confirm refresh without override MUST fail closed while tampered sidecar exists"
    );

    // 4E. Semantic STEP originally WITHOUT sidecar -> adding an unapproved sidecar triggers drift!
    let linked_4e = dir.join("linked_4e.step");
    std::fs::copy(&alu_master, &linked_4e).expect("copy alu 4e");
    let (doc_4e, _) = PartDocument::import_from_cad_file(&linked_4e, 0.25).expect("import 4e");
    let hcad_4e = dir.join("linked_4e.hcad");
    doc_4e.save_to_file(&hcad_4e).expect("save 4e");
    std::fs::write(
        linked_4e.with_extension("pmi.json"),
        r#"{"schema":"AP242DIS","material_kind":"AlloySteel42CrMo4"}"#,
    )
    .expect("inject unexpected sidecar 4e");
    let re_4e = PartDocument::load_from_file(&hcad_4e).expect("reload 4e with added sidecar");
    assert_eq!(
        re_4e.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert_eq!(
        verify_part_engineering(&re_4e, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn test11_c19c_pkgf_explicit_user_assigned_on_linked_step_and_native_hcad_unaffected() {
    let dir = temp_lab_dir("c19c_pkgf_explicit_and_native");
    let (alu_doc, alu_out) = load_alu_dn110_example();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 Alu solid");

    // 1. Plain STEP + explicit user assignment (Aluminum6061) -> save -> reload unchanged stays valid!
    let linked_step = dir.join("explicit_linked.step");
    alu_solid
        .export_step(&linked_step)
        .expect("export plain linked STEP");
    let plain_sha = sha256_hex(&std::fs::read(&linked_step).expect("read plain bytes"));

    let mut steel_src = alu_doc.clone();
    steel_src.material = MaterialKind::AlloySteel42CrMo4;
    let steel_step = dir.join("steel_replacement.step");
    let steel_exp = export_step_with_semantic_material(&steel_src, alu_solid, &steel_step)
        .expect("export steel replacement");
    let steel_sha = steel_exp.step_sha256;

    let (mut doc, _) =
        PartDocument::import_from_cad_file(&linked_step, 0.25).expect("import plain linked STEP");
    assert_eq!(
        doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    doc.assign_material_explicit(MaterialKind::Aluminum6061);
    assert_eq!(
        doc.material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert_eq!(
        doc.material_provenance_effective()
            .linked_source_sha256
            .as_deref(),
        Some(plain_sha.as_str())
    );

    let explicit_hcad = dir.join("explicit_linked.hcad");
    doc.save_to_file(&explicit_hcad)
        .expect("save explicit_linked.hcad");

    // Unchanged reload stays ExplicitUserAssigned PASS (~0.559 kg)!
    let re_ok = PartDocument::load_from_file(&explicit_hcad).expect("reload unchanged explicit");
    assert_eq!(
        re_ok.material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert!(re_ok.has_verified_material());
    let rep_ok = verify_part_engineering(&re_ok, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(rep_ok.overall_verdict, OverallEngineeringVerdict::Pass);
    assert!((rep_ok.verified_mass_kg.expect("alu mass") - 0.559_089_3).abs() < 1e-3);

    // 2. Swap linked STEP with steel_replacement.step -> old ExplicitUserAssigned approval MUST invalidate!
    std::fs::copy(&steel_step, &linked_step).expect("swap linked STEP with steel");

    // Even in-memory re_ok fails closed!
    let rep_in_mem = verify_part_engineering(&re_ok, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(
        rep_in_mem.overall_verdict,
        OverallEngineeringVerdict::NotVerified
    );
    assert_eq!(rep_in_mem.verified_mass_kg, None);

    // Reload from disk demotes ExplicitUserAssigned -> UnassignedUnknown!
    let re_swapped =
        PartDocument::load_from_file(&explicit_hcad).expect("reload swapped explicit hcad");
    assert_eq!(
        re_swapped.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert!(!re_swapped.has_verified_material());
    assert!(
        re_swapped
            .material_provenance_effective()
            .source_drift_detected
    );
    let out_swapped = re_swapped.rebuild(0.25);
    assert_eq!(out_swapped.mass_grams, 0.0);
    assert_all_fem_entry_points_reject(&re_swapped, &out_swapped, "swapped_explicit_approval");

    // Save reopened -> reload: NEVER preserves old ExplicitUserAssigned or old plain_sha!
    let reopened_explicit = dir.join("reopened_explicit.hcad");
    re_swapped
        .save_to_file(&reopened_explicit)
        .expect("save reopened_explicit.hcad");
    let raw_reopened =
        std::fs::read_to_string(&reopened_explicit).expect("read reopened_explicit.hcad");
    let raw_reopened_val: serde_json::Value =
        serde_json::from_str(&raw_reopened).expect("parse reopened_explicit JSON");
    assert_eq!(
        raw_reopened_val
            .get("material_status")
            .and_then(|v| v.as_str()),
        Some("unassigned_unknown"),
        "reopened_explicit.hcad MUST NOT preserve stale ExplicitUserAssigned status"
    );
    assert_eq!(
        raw_reopened_val
            .pointer("/material_provenance/status")
            .and_then(|v| v.as_str()),
        Some("unassigned_unknown")
    );
    assert_eq!(
        raw_reopened_val
            .pointer("/material_provenance/linked_source_sha256")
            .and_then(|v| v.as_str()),
        Some(steel_sha.as_str())
    );
    let mut re2 =
        PartDocument::load_from_file(&reopened_explicit).expect("reload reopened_explicit.hcad");
    assert_eq!(
        re2.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    // Re-confirm with explicit user override TitaniumTi6Al4V -> bound to steel_sha, PASS (~0.9173 kg)!
    let out_re2 = re2.rebuild(0.25);
    let ref_ti = re2
        .confirm_linked_cad_source_refresh(&out_re2, Some(MaterialKind::TitaniumTi6Al4V))
        .expect("re-confirm with explicit Ti6Al4V");
    assert!(!ref_ti.drift_detected && ref_ti.effective_material_verified);
    assert_eq!(re2.material, MaterialKind::TitaniumTi6Al4V);
    assert_eq!(
        re2.material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert_eq!(
        re2.material_provenance_effective()
            .linked_source_sha256
            .as_deref(),
        Some(steel_sha.as_str())
    );
    let ti_mass = re2.verified_mass_kg(&out_re2).expect("Ti6Al4V mass");
    assert!(
        (ti_mass - 0.917_320_6).abs() < 2e-3,
        "expected ~0.9173 kg Ti6Al4V mass, got {ti_mass:.6}"
    );
    assert_eq!(
        verify_part_engineering(&re2, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    // 3. Native .hcad (0 external linked CAD features) remains 100% untouched!
    assert!(!alu_doc.has_external_linked_cad_sources());
    let native_audit = alu_doc.audit_linked_cad_sources(Some(&alu_out));
    assert!(!native_audit.has_linked_sources);
    assert!(!native_audit.drift_detected);
    assert!(native_audit.effective_material_verified);

    let native_hcad = dir.join("native_untouched.hcad");
    alu_doc
        .save_to_file(&native_hcad)
        .expect("save native_untouched.hcad");
    let native_json = std::fs::read_to_string(&native_hcad).expect("read native JSON");
    assert!(
        !native_json.contains("linked_source_sha256")
            && !native_json.contains("source_drift_detected"),
        "native .hcad JSON must stay clean of linked-source fields"
    );
    let mut native_re =
        PartDocument::load_from_file(&native_hcad).expect("reload native_untouched.hcad");
    assert_eq!(
        native_re.material_status,
        MaterialAssignmentStatus::NativeDocumentAuthoritative
    );
    let native_rep = verify_part_engineering(&native_re, &max_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(native_rep.overall_verdict, OverallEngineeringVerdict::Pass);
    assert!(native_rep.linked_source_audit.is_none());

    native_re.assign_material_explicit(MaterialKind::Aluminum6061);
    let native_exp_hcad = dir.join("native_explicit.hcad");
    native_re
        .save_to_file(&native_exp_hcad)
        .expect("save native_explicit.hcad");
    let native_exp_re =
        PartDocument::load_from_file(&native_exp_hcad).expect("reload native_explicit.hcad");
    assert_eq!(
        native_exp_re.material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert!(native_exp_re
        .material_provenance_effective()
        .linked_source_sha256
        .is_none());
    assert_eq!(
        verify_part_engineering(&native_exp_re, &max_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    let _ = std::fs::remove_dir_all(&dir);
}

fn min_mass_1kg_no_gdt_spec() -> EngineeringSpec {
    EngineeringSpec {
        min_mass_kg: Some(1.0),
        verify_pmi_gdt: false,
        ..EngineeringSpec::default()
    }
}

/// Independent acceptance control reproducing real legacy `48f0bc81` `.hcad` & embedded `.hcproj`
/// artifacts created by opening an unchanged tagged Aluminium DN110 STEP (`~0.5590893 kg`) and
/// saving `legacy.hcad` + `legacy.hcproj` with synthetic `AlloySteel42CrMo4` and MISSING
/// `material_status` / `material_provenance`:
/// - Raw tagged Aluminium STEP -> `min_mass 1 kg` `FAIL` (`~0.5590893 kg`).
/// - Both `legacy.hcad` (external `ImportedStep`) AND embedded `legacy.hcproj`
///   (`imports/tagged.step` + `parts/tagged.hcad`, source unchanged!) MUST NEVER falsely `PASS` as
///   `native_document_authoritative` synthetic Steel (`1.62550036 kg`); they MUST fail closed
///   (`NOT_VERIFIED`, `UnassignedUnknown`, FEM & Evidence blocked) and upon explicit
///   `confirm_linked_cad_source_refresh` resolve true ISO 10303 `Aluminum6061` (`~0.5590893 kg`) ->
///   `min_mass 1 kg` `FAIL`!
/// - Ordinary legacy native Aluminium & Steel `.hcad` / `.hcproj` files (missing `material_status`,
///   0 `ImportedStep` features) and current `ExplicitUserAssigned` linked STEP files MUST remain
///   100% preserved (`FAIL` / `PASS` respectively — zero blanket downgrade!).
#[test]
fn test12_c19c_pkgf_legacy_48f0bc81_missing_material_status_hcad_and_embedded_hcproj() {
    let dir = temp_lab_dir("c19c_pkgf_legacy_48f0bc81");
    let (alu_doc, alu_out) = load_alu_dn110_example();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 Alu solid");

    // 1. Export tagged Aluminium DN110 STEP (no sidecar) -> raw STEP min_mass 1 kg = FAIL (~0.5590893 kg).
    let tagged_step = dir.join("tagged.step");
    let exp = export_step_with_semantic_material(&alu_doc, alu_solid, &tagged_step)
        .expect("export tagged Alu DN110 STEP");
    let tagged_sha = exp.step_sha256;
    assert!(!tagged_step.with_extension("pmi.json").exists());

    let (raw_doc, raw_out) =
        PartDocument::import_from_cad_file(&tagged_step, 0.25).expect("import tagged.step");
    let raw_mass = raw_doc.verified_mass_kg(&raw_out).expect("raw Alu mass");
    assert!((raw_out.mass_props.volume_mm3 - 207_070.11).abs() < 1.0);
    assert!((raw_mass - 0.559_089_3).abs() < 1e-3);
    assert_eq!(
        verify_part_engineering(&raw_doc, &min_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Fail,
        "raw tagged Alu DN110 STEP (0.559 kg) must FAIL min_mass 1 kg"
    );

    // 2. Synthesize exact legacy 48f0bc81 artifacts:
    //    - `material: "AlloySteel42CrMo4"`, NO `material_status`, NO `material_provenance`,
    //      NO `geometry_provenance`, single neutral `FeatureKind::ImportedStep { path }`.
    let mut legacy_doc = PartDocument::empty("tagged");
    legacy_doc.material = MaterialKind::AlloySteel42CrMo4;
    legacy_doc.push_feature(
        "CAD_Import_tagged",
        FeatureKind::ImportedStep {
            path: tagged_step.clone(),
        },
    );
    let legacy_hcad_json = serde_json::to_string_pretty(&legacy_doc).expect("serialize legacy doc");
    let legacy_val: serde_json::Value =
        serde_json::from_str(&legacy_hcad_json).expect("parse legacy JSON");
    assert_eq!(
        legacy_val.get("material").and_then(|v| v.as_str()),
        Some("AlloySteel42CrMo4")
    );
    assert!(
        legacy_val.get("material_status").is_none(),
        "real 48f0bc81 legacy file has NO material_status field"
    );
    assert!(
        legacy_val.get("material_provenance").is_none(),
        "real 48f0bc81 legacy file has NO material_provenance field"
    );
    let legacy_hcad = dir.join("legacy.hcad");
    std::fs::write(&legacy_hcad, &legacy_hcad_json).expect("write legacy.hcad");

    // Also create bit-faithful legacy .hcproj (archive `imports/tagged.step` + `parts/tagged.hcad`
    // with `AlloySteel42CrMo4` and NO `material_status` / NO `material_provenance`!).
    let legacy_hcproj = dir.join("legacy.hcproj");
    let legacy_manifest = ProjectPackage::from_part(legacy_doc, None, None)
        .save_hcproj(&legacy_hcproj)
        .expect("save legacy.hcproj");
    assert!(
        legacy_manifest
            .sha256_inventory
            .contains_key("imports/tagged.step"),
        "legacy.hcproj must embed imports/tagged.step"
    );
    assert_eq!(
        legacy_manifest
            .sha256_inventory
            .get("imports/tagged.step")
            .map(String::as_str),
        Some(tagged_sha.as_str()),
        "embedded imports/tagged.step must match unchanged tagged.step SHA-256"
    );

    // 3A. Linked legacy.hcad (tagged.step UNCHANGED on disk!) MUST NOT FALSE PASS as Steel 1.6255 kg!
    let mut loaded_hcad =
        PartDocument::load_from_file(&legacy_hcad).expect("load legacy 48f0bc81 .hcad");
    assert_eq!(
        loaded_hcad.material_status,
        MaterialAssignmentStatus::UnassignedUnknown,
        "legacy neutral-only .hcad without material_status MUST fail closed, never native_document_authoritative Steel!"
    );
    assert!(!loaded_hcad.has_verified_material());
    assert_eq!(loaded_hcad.verified_material(), None);
    let hcad_prov = loaded_hcad.material_provenance_effective();
    assert!(hcad_prov.source_drift_detected);
    assert_eq!(
        hcad_prov.detected_live_material,
        Some(MaterialKind::Aluminum6061)
    );
    let hcad_out = loaded_hcad.rebuild(0.25);
    assert!((hcad_out.mass_props.volume_mm3 - 207_070.11).abs() < 1.0);
    assert_eq!(hcad_out.mass_grams, 0.0);
    assert_eq!(loaded_hcad.verified_mass_kg(&hcad_out), None);
    let hcad_rep = verify_part_engineering(&loaded_hcad, &min_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(
        hcad_rep.overall_verdict,
        OverallEngineeringVerdict::NotVerified,
        "legacy.hcad MUST NOT false PASS as 1.6255 kg steel: {:?}",
        hcad_rep.checks
    );
    assert!(!hcad_rep.overall_passed);
    assert!(!hcad_rep.drawing_release_allowed);
    assert_eq!(hcad_rep.verified_mass_kg, None);
    assert_eq!(hcad_rep.mass_kg, 0.0);
    assert_eq!(
        hcad_rep.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert_all_fem_entry_points_reject(&loaded_hcad, &hcad_out, "legacy_48f0bc81_hcad");
    let sc = EngineeringScenario::default();
    let g_hcad = EngineeringEvidenceGraph::build(&loaded_hcad, &hcad_out, &sc);
    assert!(!g_hcad.release_allowed);
    assert_eq!(
        g_hcad
            .nodes
            .get(NODE_MATERIAL)
            .expect("NODE_MATERIAL")
            .status,
        EvidenceStatus::NotVerified
    );

    // Explicit refresh on legacy.hcad resolves true tagged Aluminum6061 (0.559 kg) -> min_mass 1 kg FAIL!
    let hcad_ref = loaded_hcad
        .confirm_linked_cad_source_refresh(&hcad_out, None)
        .expect("explicit refresh on legacy.hcad");
    assert!(!hcad_ref.drift_detected && hcad_ref.effective_material_verified);
    assert_eq!(loaded_hcad.material, MaterialKind::Aluminum6061);
    assert_eq!(
        loaded_hcad.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    let hcad_ref_mass = loaded_hcad
        .verified_mass_kg(&hcad_out)
        .expect("refreshed legacy.hcad Alu mass");
    assert!((hcad_ref_mass - 0.559_089_3).abs() < 1e-3);
    assert_eq!(
        verify_part_engineering(&loaded_hcad, &min_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Fail,
        "refreshed legacy.hcad (true Al 0.559 kg) must FAIL min_mass 1 kg"
    );

    // 3B. Embedded legacy.hcproj (imports/tagged.step UNCHANGED!) MUST ALSO NOT FALSE PASS as Steel 1.6255 kg!
    let legacy_extract = dir.join("legacy_hcproj_extract");
    let opened_legacy = ProjectPackage::open_hcproj(&legacy_hcproj, &legacy_extract)
        .expect("open legacy 48f0bc81 .hcproj");
    let mut emb_doc = opened_legacy.part;
    assert_eq!(
        emb_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown,
        "embedded legacy .hcproj without material_status MUST fail closed immediately on open_hcproj!"
    );
    assert!(!emb_doc.has_verified_material());
    assert_eq!(emb_doc.verified_material(), None);
    let emb_out = emb_doc.rebuild(0.25);
    assert!((emb_out.mass_props.volume_mm3 - 207_070.11).abs() < 1.0);
    assert_eq!(emb_out.mass_grams, 0.0);
    assert_eq!(emb_doc.verified_mass_kg(&emb_out), None);
    let emb_audit = emb_doc.audit_linked_cad_sources(Some(&emb_out));
    assert!(emb_audit.drift_detected);
    assert!(!emb_audit.effective_material_verified);
    assert_eq!(
        emb_audit.detected_live_material,
        Some(MaterialKind::Aluminum6061)
    );
    let emb_rep = verify_part_engineering(&emb_doc, &min_mass_1kg_no_gdt_spec(), 0.25);
    assert_eq!(
        emb_rep.overall_verdict,
        OverallEngineeringVerdict::NotVerified,
        "embedded legacy.hcproj MUST NOT false PASS as 1.6255 kg steel: {:?}",
        emb_rep.checks
    );
    assert!(!emb_rep.overall_passed);
    assert!(!emb_rep.drawing_release_allowed);
    assert_eq!(emb_rep.verified_mass_kg, None);
    assert_eq!(emb_rep.mass_kg, 0.0);
    assert_eq!(
        emb_rep.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert_all_fem_entry_points_reject(&emb_doc, &emb_out, "legacy_48f0bc81_hcproj");
    let g_emb = EngineeringEvidenceGraph::build(&emb_doc, &emb_out, &sc);
    assert!(!g_emb.release_allowed);
    assert_eq!(
        g_emb
            .nodes
            .get(NODE_MATERIAL)
            .expect("NODE_MATERIAL")
            .status,
        EvidenceStatus::NotVerified
    );

    // Explicit refresh on embedded legacy.hcproj resolves true embedded Aluminum6061 (0.559 kg) -> FAIL!
    let emb_ref = emb_doc
        .confirm_linked_cad_source_refresh(&emb_out, None)
        .expect("explicit refresh on embedded legacy.hcproj");
    assert!(!emb_ref.drift_detected && emb_ref.effective_material_verified);
    assert_eq!(emb_doc.material, MaterialKind::Aluminum6061);
    assert_eq!(
        emb_doc.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    let emb_ref_mass = emb_doc
        .verified_mass_kg(&emb_out)
        .expect("refreshed legacy.hcproj Alu mass");
    assert!((emb_ref_mass - 0.559_089_3).abs() < 1e-3);
    assert_eq!(
        verify_part_engineering(&emb_doc, &min_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Fail,
        "refreshed embedded legacy.hcproj (true Al 0.559 kg) must FAIL min_mass 1 kg"
    );

    // 4. Positive control: Old genuinely native Alu & Steel .hcad / .hcproj (missing material_status,
    //    0 ImportedStep features) MUST STILL preserve NativeDocumentAuthoritative -> FAIL / PASS!
    let mut native_steel_doc = alu_doc.clone();
    native_steel_doc.material = MaterialKind::AlloySteel42CrMo4;
    for (lbl, src_doc, expected_verdict, expected_mass_kg) in [
        (
            "legacy_native_alu",
            &alu_doc,
            OverallEngineeringVerdict::Fail,
            0.559_089_3,
        ),
        (
            "legacy_native_steel",
            &native_steel_doc,
            OverallEngineeringVerdict::Pass,
            1.625_500_36,
        ),
    ] {
        let raw_native_json = serde_json::to_string_pretty(src_doc).expect("serialize native");
        let native_val: serde_json::Value =
            serde_json::from_str(&raw_native_json).expect("parse native JSON");
        assert!(
            native_val.get("material_status").is_none(),
            "{lbl} simulates legacy native file without material_status"
        );
        let p_hcad = dir.join(format!("{lbl}.hcad"));
        std::fs::write(&p_hcad, &raw_native_json).expect("write legacy native .hcad");
        let re_hcad = PartDocument::load_from_file(&p_hcad).expect("load legacy native .hcad");
        assert_eq!(
            re_hcad.material_status,
            MaterialAssignmentStatus::NativeDocumentAuthoritative,
            "{lbl} .hcad must stay NativeDocumentAuthoritative"
        );
        assert!(re_hcad.has_verified_material());
        let rep_hcad = verify_part_engineering(&re_hcad, &min_mass_1kg_no_gdt_spec(), 0.25);
        assert_eq!(
            rep_hcad.overall_verdict, expected_verdict,
            "{lbl} .hcad verdict"
        );
        assert!((rep_hcad.verified_mass_kg.expect("native mass") - expected_mass_kg).abs() < 1e-3);

        let p_hcproj = dir.join(format!("{lbl}.hcproj"));
        let p_ext = dir.join(format!("{lbl}_ext"));
        ProjectPackage::from_part(src_doc.clone(), None, None)
            .save_hcproj(&p_hcproj)
            .expect("save legacy native .hcproj");
        let re_pkg =
            ProjectPackage::open_hcproj(&p_hcproj, &p_ext).expect("open legacy native .hcproj");
        assert_eq!(
            re_pkg.part.material_status,
            MaterialAssignmentStatus::NativeDocumentAuthoritative,
            "{lbl} .hcproj must stay NativeDocumentAuthoritative"
        );
        assert!(re_pkg.part.has_verified_material());
        let rep_pkg = verify_part_engineering(&re_pkg.part, &min_mass_1kg_no_gdt_spec(), 0.25);
        assert_eq!(
            rep_pkg.overall_verdict, expected_verdict,
            "{lbl} .hcproj verdict"
        );
        assert!(
            (rep_pkg.verified_mass_kg.expect("native pkg mass") - expected_mass_kg).abs() < 1e-3
        );
    }

    // 5. Positive control: Current ExplicitUserAssigned on linked STEP & embedded .hcproj (unchanged!)
    //    MUST stay verified (NO blanket downgrade of current explicit assignments!).
    let (mut exp_doc, _) =
        PartDocument::import_from_cad_file(&tagged_step, 0.25).expect("import for explicit");
    exp_doc.assign_material_explicit(MaterialKind::AlloySteel42CrMo4);
    let exp_hcad = dir.join("current_explicit.hcad");
    exp_doc
        .save_to_file(&exp_hcad)
        .expect("save current explicit");
    let re_exp = PartDocument::load_from_file(&exp_hcad).expect("reload current explicit");
    assert_eq!(
        re_exp.material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert!(re_exp.has_verified_material());
    assert_eq!(
        verify_part_engineering(&re_exp, &min_mass_1kg_no_gdt_spec(), 0.25).overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    let exp_hcproj = dir.join("current_explicit.hcproj");
    let exp_ext = dir.join("current_explicit_ext");
    ProjectPackage::from_part(exp_doc, None, None)
        .save_hcproj(&exp_hcproj)
        .expect("save current explicit .hcproj");
    let re_exp_pkg =
        ProjectPackage::open_hcproj(&exp_hcproj, &exp_ext).expect("open current explicit .hcproj");
    assert_eq!(
        re_exp_pkg.part.material_status,
        MaterialAssignmentStatus::ExplicitUserAssigned
    );
    assert!(re_exp_pkg.part.has_verified_material());
    assert_eq!(
        verify_part_engineering(&re_exp_pkg.part, &min_mass_1kg_no_gdt_spec(), 0.25)
            .overall_verdict,
        OverallEngineeringVerdict::Pass
    );

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn test13_c19c_pkgf_drawing_svg_pdf_dxf_mass_display_fingerprints_and_approval_gates() {
    let dir = temp_lab_dir("c19c_pkgf_drawing_titleblock_approval");
    let (alu_doc, alu_out) = load_alu_dn110_example();
    let alu_solid = alu_out.solid.as_ref().expect("DN110 Alu solid");

    // Prepare semantic Alu STEP, semantic Steel STEP, and plain STEP (no material).
    let linked_step = dir.join("linked_drw.step");
    export_step_with_semantic_material(&alu_doc, alu_solid, &linked_step).expect("export alu STEP");

    let mut steel_src = alu_doc.clone();
    steel_src.material = MaterialKind::AlloySteel42CrMo4;
    let steel_step = dir.join("steel_drw.step");
    export_step_with_semantic_material(&steel_src, alu_solid, &steel_step)
        .expect("export steel STEP");

    let plain_step = dir.join("plain_drw.step");
    alu_solid
        .export_step(&plain_step)
        .expect("export plain STEP");

    let full_checklist = DrawingApprovalChecklist {
        dimensions_verified: true,
        tolerances_verified: true,
        material_verified: true,
    };

    // ------------------------------------------------------------------------
    // 1. Positive control: Verified Alu DN110 STEP -> "559.1 g" in SVG/PDF/DXF & approval PASS!
    // ------------------------------------------------------------------------
    let (mut alu_imp, alu_imp_out) =
        PartDocument::import_from_cad_file(&linked_step, 0.25).expect("import alu STEP");
    let alu_imp_solid = alu_imp_out.solid.as_ref().expect("alu imp solid");
    let mut alu_cfg = DrawingDocument::for_part(&alu_imp);
    alu_cfg.revision = "A".into();
    let alu_id = compute_drawing_state_identity(
        &alu_imp,
        Some(alu_imp_solid),
        &alu_imp_out.mesh,
        &alu_imp_out.mass_props,
        alu_imp_out.mass_grams,
        &alu_cfg,
    );
    assert!(alu_id.is_material_verified());
    assert!(!alu_id.linked_source_drift_detected);
    assert_eq!(
        alu_id.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );

    alu_cfg
        .approve_for_manufacturing_with_identity(
            "Q. Pruefer",
            "2026-12-29",
            "Freigabe Alu DN110",
            full_checklist.clone(),
            &alu_id,
        )
        .expect("verified Alu DN110 approval must succeed");
    assert!(alu_cfg.is_approved_for_identity(&alu_id));

    let alu_drw = generate_drawing(
        &alu_imp,
        alu_imp_solid,
        &alu_imp_out.mesh,
        &alu_imp_out.mass_props,
        alu_imp_out.mass_grams,
        &alu_cfg,
    );
    assert!(alu_drw.mass_verified);
    assert!(!alu_drw.linked_source_drift_detected);
    assert_eq!(
        alu_drw.material_status,
        MaterialAssignmentStatus::ImportedStepSemanticVerified
    );
    assert_eq!(alu_drw.title_block_mass_display(), "559.1 g");
    assert!(alu_drw.approval_valid);

    let alu_svg_path = dir.join("alu_verified.svg");
    let alu_pdf_path = dir.join("alu_verified.pdf");
    let alu_dxf_path = dir.join("alu_verified.dxf");
    let alu_id_approved = compute_drawing_state_identity(
        &alu_imp,
        Some(alu_imp_solid),
        &alu_imp_out.mesh,
        &alu_imp_out.mass_props,
        alu_imp_out.mass_grams,
        &alu_cfg,
    );
    for (fmt, p) in [
        (DrawingExportFormat::Svg, &alu_svg_path),
        (DrawingExportFormat::Pdf, &alu_pdf_path),
        (DrawingExportFormat::Dxf, &alu_dxf_path),
    ] {
        export_drawing_file_atomic(
            &alu_drw,
            &alu_id_approved,
            fmt,
            DrawingExportPolicy::CurrentOnly,
            p,
        )
        .expect("export verified Alu drawing");
    }
    let alu_svg = std::fs::read_to_string(&alu_svg_path).expect("read alu svg");
    let alu_pdf =
        String::from_utf8_lossy(&std::fs::read(&alu_pdf_path).expect("read alu pdf")).into_owned();
    let alu_dxf = std::fs::read_to_string(&alu_dxf_path).expect("read alu dxf");
    for (lbl, txt) in [("SVG", &alu_svg), ("PDF", &alu_pdf), ("DXF", &alu_dxf)] {
        assert!(
            txt.contains("559.1 g"),
            "verified Alu {lbl} title block must print 559.1 g"
        );
        assert!(
            !txt.contains("UNBEKANNT / N/A") && !txt.contains("0.0 g"),
            "verified Alu {lbl} must not print UNBEKANNT / N/A or 0.0 g"
        );
    }

    // ------------------------------------------------------------------------
    // 2. Unverified plain STEP (UnassignedUnknown): Draft SVG/PDF/DXF succeed cleanly with
    //    "UNBEKANNT / N/A" (ZERO "0.0 g"!), while manufacturing approval is BLOCKED fail-closed!
    // ------------------------------------------------------------------------
    let (plain_doc, plain_out) =
        PartDocument::import_from_cad_file(&plain_step, 0.25).expect("import plain STEP");
    let plain_solid = plain_out.solid.as_ref().expect("plain solid");
    assert_eq!(
        plain_doc.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert_eq!(plain_doc.verified_mass_kg(&plain_out), None);
    let mut plain_cfg = DrawingDocument::for_part(&plain_doc);
    let plain_id = compute_drawing_state_identity(
        &plain_doc,
        Some(plain_solid),
        &plain_out.mesh,
        &plain_out.mass_props,
        plain_out.mass_grams,
        &plain_cfg,
    );
    assert!(!plain_id.is_material_verified());
    assert_eq!(
        plain_id.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );

    // Approval MUST be rejected fail-closed!
    let plain_app_err = plain_cfg
        .approve_for_manufacturing_with_identity(
            "Q. Pruefer",
            "2026-12-29",
            "Should Fail",
            full_checklist.clone(),
            &plain_id,
        )
        .expect_err("plain STEP UnassignedUnknown approval MUST fail closed");
    assert!(
        plain_app_err
            .iter()
            .any(|e| e.contains("UnassignedUnknown") || e.contains("nicht verifiziert")),
        "expected unverified material rejection, got {plain_app_err:?}"
    );
    assert!(plain_cfg.approval.is_none());
    assert!(plain_cfg.revision_history.is_empty());
    assert!(plain_cfg
        .approval_invalidation_reason_for_identity(&plain_id)
        .is_some());

    // Legitimate Draft drawing generation & SVG/PDF/DXF export succeed cleanly with UNBEKANNT / N/A!
    let plain_drw = generate_drawing(
        &plain_doc,
        plain_solid,
        &plain_out.mesh,
        &plain_out.mass_props,
        plain_out.mass_grams,
        &plain_cfg,
    );
    assert!(!plain_drw.mass_verified);
    assert_eq!(
        plain_drw.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert_eq!(plain_drw.mass_grams, 0.0);
    assert_eq!(plain_drw.title_block_mass_display(), "UNBEKANNT / N/A");
    assert!(!plain_drw.approval_valid);

    let plain_svg_path = dir.join("plain_draft.svg");
    let plain_pdf_path = dir.join("plain_draft.pdf");
    let plain_dxf_path = dir.join("plain_draft.dxf");
    for (fmt, p) in [
        (DrawingExportFormat::Svg, &plain_svg_path),
        (DrawingExportFormat::Pdf, &plain_pdf_path),
        (DrawingExportFormat::Dxf, &plain_dxf_path),
    ] {
        export_drawing_file_atomic(
            &plain_drw,
            &plain_id,
            fmt,
            DrawingExportPolicy::CurrentOnly,
            p,
        )
        .expect("draft export of UnassignedUnknown plain STEP must succeed cleanly");
    }
    let plain_svg = std::fs::read_to_string(&plain_svg_path).expect("read plain svg");
    let plain_pdf =
        String::from_utf8_lossy(&std::fs::read(&plain_pdf_path).expect("read plain pdf"))
            .into_owned();
    let plain_dxf = std::fs::read_to_string(&plain_dxf_path).expect("read plain dxf");
    for (lbl, txt) in [
        ("SVG", &plain_svg),
        ("PDF", &plain_pdf),
        ("DXF", &plain_dxf),
    ] {
        assert!(
            txt.contains("UNBEKANNT / N/A"),
            "plain STEP {lbl} title block MUST print UNBEKANNT / N/A"
        );
        assert!(
            !txt.contains("0.0 g"),
            "plain STEP {lbl} title block MUST NEVER print literal '0.0 g'!"
        );
        assert!(
            txt.contains("UNASSIGNED"),
            "plain STEP {lbl} title block MUST display UNASSIGNED material"
        );
    }

    // ------------------------------------------------------------------------
    // 3. Sidecar-only tamper on linked STEP: changes part_model_fingerprint & DrawingStateIdentity,
    //    invalidates prior approval, and forces UNBEKANNT / N/A!
    // ------------------------------------------------------------------------
    let fp_before_sc = compute_part_model_fingerprint(
        &alu_imp,
        Some(alu_imp_solid),
        &alu_imp_out.mass_props,
        &alu_imp_out.mesh,
    );
    let bogus_sc = linked_step.with_extension("pmi.json");
    std::fs::write(
        &bogus_sc,
        r#"{"schema":"AP242DIS","step_sha256":"0000000000000000000000000000000000000000000000000000000000000000","material_kind":"AlloySteel42CrMo4"}"#,
    )
    .expect("inject bogus sidecar");
    let fp_after_sc = compute_part_model_fingerprint(
        &alu_imp,
        Some(alu_imp_solid),
        &alu_imp_out.mass_props,
        &alu_imp_out.mesh,
    );
    assert_ne!(
        fp_before_sc, fp_after_sc,
        "adding/tampering .pmi.json sidecar MUST change compute_part_model_fingerprint"
    );
    let sc_drift_id = compute_drawing_state_identity(
        &alu_imp,
        Some(alu_imp_solid),
        &alu_imp_out.mesh,
        &alu_imp_out.mass_props,
        alu_imp_out.mass_grams,
        &alu_cfg,
    );
    assert!(sc_drift_id.linked_source_drift_detected);
    assert!(!sc_drift_id.is_material_verified());
    assert_ne!(
        sc_drift_id.combined_identity_sha256,
        alu_id_approved.combined_identity_sha256
    );
    assert!(
        alu_cfg
            .approval_invalidation_reason_for_identity(&sc_drift_id)
            .is_some(),
        "sidecar tamper MUST invalidate prior manufacturing approval"
    );
    let sc_fresh = evaluate_drawing_freshness(&alu_drw, &sc_drift_id);
    assert!(!sc_fresh.is_current && !sc_fresh.is_exportable_regular);
    std::fs::remove_file(&bogus_sc).expect("remove bogus sidecar");

    // ------------------------------------------------------------------------
    // 4. Linked STEP swapped with steel.step: invalidates prior Alu approval, blocks stale export,
    //    forces UNBEKANNT / N/A (NEVER 559.1 g or 0.0 g!), rejects approval until explicit refresh!
    // ------------------------------------------------------------------------
    std::fs::copy(&steel_step, &linked_step).expect("swap linked STEP with steel.step");
    let swapped_out = alu_imp.rebuild(0.25);
    let swapped_solid = swapped_out.solid.as_ref().expect("swapped solid");
    let swapped_id = compute_drawing_state_identity(
        &alu_imp,
        Some(swapped_solid),
        &swapped_out.mesh,
        &swapped_out.mass_props,
        swapped_out.mass_grams,
        &alu_cfg,
    );
    assert!(swapped_id.linked_source_drift_detected);
    assert!(!swapped_id.is_material_verified());
    assert_eq!(
        swapped_id.material_status,
        MaterialAssignmentStatus::UnassignedUnknown
    );
    assert_ne!(swapped_id.bom_sha256, alu_id_approved.bom_sha256);
    assert!(
        alu_cfg
            .approval_invalidation_reason_for_identity(&swapped_id)
            .is_some(),
        "swapped linked STEP MUST invalidate prior Alu approval"
    );
    let swap_fresh = evaluate_drawing_freshness(&alu_drw, &swapped_id);
    assert!(!swap_fresh.is_current && !swap_fresh.is_exportable_regular);

    let drifted_drw = generate_drawing(
        &alu_imp,
        swapped_solid,
        &swapped_out.mesh,
        &swapped_out.mass_props,
        559.1, // even if a stale caller passed old Alu mass, generate_drawing MUST fail closed!
        &alu_cfg,
    );
    assert!(!drifted_drw.mass_verified);
    assert!(drifted_drw.linked_source_drift_detected);
    assert!(!drifted_drw.approval_valid);
    assert_eq!(drifted_drw.mass_grams, 0.0);
    assert_eq!(drifted_drw.title_block_mass_display(), "UNBEKANNT / N/A");

    let drifted_pdf = String::from_utf8_lossy(&export_drawing_pdf(&drifted_drw)).into_owned();
    let drifted_dxf = export_drawing_dxf(&drifted_drw);
    for (lbl, txt) in [
        ("SVG", &drifted_drw.svg),
        ("PDF", &drifted_pdf),
        ("DXF", &drifted_dxf),
    ] {
        assert!(
            txt.contains("UNBEKANNT / N/A"),
            "drifted linked STEP {lbl} MUST print UNBEKANNT / N/A"
        );
        assert!(
            !txt.contains("0.0 g") && !txt.contains("559.1 g"),
            "drifted linked STEP {lbl} MUST NOT print 0.0 g or stale 559.1 g"
        );
    }

    // Re-approving while drifted MUST fail closed!
    assert!(
        alu_cfg
            .approve_for_manufacturing_with_identity(
                "Q. Pruefer",
                "2026-12-29",
                "Attempt while drifted",
                full_checklist.clone(),
                &swapped_id,
            )
            .is_err(),
        "manufacturing approval MUST be blocked while linked STEP is drifted"
    );

    // 5. After explicit refresh to Steel -> prints "1625.5 g" across SVG/PDF/DXF & approval succeeds!
    alu_imp
        .confirm_linked_cad_source_refresh(&swapped_out, None)
        .expect("explicit refresh to Steel");
    let refreshed_out = alu_imp.rebuild(0.25);
    let refreshed_solid = refreshed_out.solid.as_ref().expect("refreshed steel solid");
    alu_cfg.revision = "B".into();
    let steel_id = compute_drawing_state_identity(
        &alu_imp,
        Some(refreshed_solid),
        &refreshed_out.mesh,
        &refreshed_out.mass_props,
        refreshed_out.mass_grams,
        &alu_cfg,
    );
    assert!(steel_id.is_material_verified());
    assert!(!steel_id.linked_source_drift_detected);
    alu_cfg
        .approve_for_manufacturing_with_identity(
            "Q. Pruefer",
            "2026-12-29",
            "Freigabe nach Stahl-Refresh",
            full_checklist,
            &steel_id,
        )
        .expect("approval after explicit Steel refresh must succeed");
    let steel_drw = generate_drawing(
        &alu_imp,
        refreshed_solid,
        &refreshed_out.mesh,
        &refreshed_out.mass_props,
        refreshed_out.mass_grams,
        &alu_cfg,
    );
    assert!(steel_drw.mass_verified && steel_drw.approval_valid);
    assert_eq!(steel_drw.title_block_mass_display(), "1625.5 g");
    let steel_pdf = String::from_utf8_lossy(&export_drawing_pdf(&steel_drw)).into_owned();
    let steel_dxf = export_drawing_dxf(&steel_drw);
    for (lbl, txt) in [
        ("SVG", &steel_drw.svg),
        ("PDF", &steel_pdf),
        ("DXF", &steel_dxf),
    ] {
        assert!(
            txt.contains("1625.5 g"),
            "refreshed Steel {lbl} title block must print 1625.5 g"
        );
    }

    let _ = std::fs::remove_dir_all(&dir);
}
