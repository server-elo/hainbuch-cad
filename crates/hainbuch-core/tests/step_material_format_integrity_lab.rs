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
    export_document_step_ap242_with_fidelity, export_step_ap242_with_pmi_verified,
    generate_drawing, sha256_hex, DrawingDocument, StepAp242ExportFidelityPolicy,
};
use hainbuch_core::fem::{
    run_buckling_analysis_for_document, run_fem_analysis_for_document,
    run_modal_analysis_for_document, run_thermal_analysis_for_document, BucklingFemConfig,
    FemConfig, ModalFemConfig, ThermalFemConfig,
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
    GeometrySourceProvenance, MaterialAssignmentStatus, MaterialKind, NeutralCadFormat,
    PartDocument, PlaneRef,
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
