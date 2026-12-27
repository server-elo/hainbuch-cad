//! Independent STEP Interoperability Laboratory:
//! - Official NIST MBE PMI Validation & Conformance Testing Project FTC-07 (`AP203` + `AP242-e2`)
//!   geometry, unit scaling, B-Rep validity, CAx-IF GVP, and semantic PMI audit.
//! - Exact Desktop STEP import path verification (`PartDocument` + `FeatureKind::ImportedStep`
//!   -> `eval.rs` -> `document::import_cad_file` -> `BrepSolid::import_step` -> `STEPControl_Reader`).
//! - Independent ISO 10303-21 / AP242 entity-graph and OpenCASCADE `STEPCAFControl_Reader`
//!   (`XCAFDoc_DimTolTool`) round-trip verification of Hainbuch's own AP242 semantic PMI export
//!   (`drawing::export_step_ap242_with_pmi_verified`).
//!
//! Public-domain attribution: NIST FTC-07 test case definitions and STEP files are developed by the
//! National Institute of Standards and Technology (NIST) MBE PMI Validation and Conformance Testing
//! Project (17 U.S.C. § 105 public domain; use does not imply NIST recommendation or endorsement).

use hainbuch_core::drawing::{
    export_document_step_ap242_with_fidelity, export_step_ap242_with_pmi_verified,
    generate_drawing, sha256_hex, DatumTag, DrawingDocument, GdtCallout, GdtSymbol,
    StepAp242ExportFidelityPolicy, StepPmiBindingSource,
};
use hainbuch_core::project::ProjectPackage;
use hainbuch_core::step_validation::{
    audit_step_part21_graph, inject_step_validation_properties, inspect_step_xcaf_pmi,
    parse_step_ap242_semantic_pmi, verify_step_validation_properties,
    verify_step_validation_properties_classified, HydratedStepDimension, HydratedStepGdtModifier,
    StepGvpGeometryScope, StepPmiDimensionKind, StepPmiFaceSurfaceKind, StepPmiGeomTolKind,
    StepPmiUnsupportedKind, StepValidationStatus, CAXIF_DEFAULT_REL_TOL,
};
use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
use hainbuch_kernel::{
    AssemblyStepPart, BrepSolid, PmiGdtModifier, StepImportClassification,
    StepMixedGeometryClassification,
};
use hainbuch_sketch::Sketch2D;
use std::path::{Path, PathBuf};

const NIST_FTC07_AP203_SHA256: &str =
    "a0bc551656780b26d7a0ee1beedbc07d43f41efa092f74f3c2d8383417f04481";
const NIST_FTC07_AP242_SHA256: &str =
    "aa8115c12e12a99cc439477cbfd222916f9ec629fbb3c9002b18e0c264c9a892";

const INCH_TO_MM: f64 = 25.4;
const IN2_TO_MM2: f64 = 25.4 * 25.4;
const IN3_TO_MM3: f64 = 25.4 * 25.4 * 25.4;

/// Official NIST FTC-07 CAx-IF GVP reference values embedded in `nist_ftc_07_asme1_ap242-e2.stp`
/// (NIST MBE PMI Validation & Conformance Testing Project, Rev. D).
const NIST_FTC07_REF_VOL_IN3: f64 = 105.34209;
const NIST_FTC07_REF_AREA_IN2: f64 = 606.626874;
const NIST_FTC07_REF_COG_IN: [f64; 3] = [0.0302177316, -2.5415861506, 0.00138317];
const NIST_FTC07_REF_BBOX_MIN_IN: [f64; 3] = [-6.1339745962, -4.85, -4.3839745962];
const NIST_FTC07_REF_BBOX_MAX_IN: [f64; 3] = [6.1339745962, 0.5, 4.3839745962];

fn env_require_nist_enabled() -> bool {
    std::env::var("HAINBUCH_REQUIRE_NIST")
        .ok()
        .is_some_and(|v| {
            let low = v.trim().to_ascii_lowercase();
            matches!(low.as_str(), "1" | "true" | "yes" | "on")
        })
}

fn resolve_nist_ftc07_files(
    require_nist: bool,
    override_dir: Option<&Path>,
) -> Result<Option<(PathBuf, PathBuf)>, String> {
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Some(dir) = override_dir {
        if !dir.as_os_str().is_empty() {
            candidates.push(dir.to_path_buf());
        }
    }
    if candidates.is_empty() {
        candidates.push(PathBuf::from(
            "/Users/lorenc/.gemini/antigravity/brain/fce404e0-a83d-4def-b061-249253923d1b/scratch/nist/NIST-PMI-STEP-Files",
        ));
        candidates.push(PathBuf::from(
            "/Users/lorenc/.gemini/antigravity/brain/d9ff71df-4296-4959-a4cf-c9f922e5d5f6/scratch/nist/NIST-PMI-STEP-Files",
        ));
        candidates.push(PathBuf::from(
            "/Users/lorenc/.gemini/antigravity/brain/5125d339-525a-463b-8e6b-681af048aa98/scratch/nist/NIST-PMI-STEP-Files",
        ));
        candidates.push(PathBuf::from(
            "/Users/lorenc/.gemini/antigravity/brain/74ec69c9-12e7-4854-bd08-42d87f5310b8/scratch/nist/NIST-PMI-STEP-Files",
        ));
    }

    for base in &candidates {
        let ap203 = base
            .join("AP203 geometry only")
            .join("nist_ftc_07_asme1_rd.stp");
        let ap242 = base.join("nist_ftc_07_asme1_ap242-e2.stp");
        if ap203.is_file() && ap242.is_file() {
            return Ok(Some((ap203, ap242)));
        }
        let flat_ap203 = base.join("nist_ftc_07_asme1_rd.stp");
        if flat_ap203.is_file() && ap242.is_file() {
            return Ok(Some((flat_ap203, ap242)));
        }
    }

    if require_nist {
        let searched: Vec<String> = candidates.iter().map(|p| p.display().to_string()).collect();
        return Err(format!(
            "HAINBUCH_REQUIRE_NIST=1 is set, but the official SHA-256-pinned NIST FTC-07 files \
             ('nist_ftc_07_asme1_rd.stp' & 'nist_ftc_07_asme1_ap242-e2.stp') were NOT found! \
             Set HAINBUCH_NIST_FTC07_DIR to the directory containing the official NIST FTC-07 \
             STEP files. Searched: {:?}",
            searched
        ));
    }
    Ok(None)
}

fn locate_nist_ftc07_files_checked() -> Result<Option<(PathBuf, PathBuf)>, String> {
    let override_dir = std::env::var("HAINBUCH_NIST_FTC07_DIR")
        .ok()
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .map(PathBuf::from);
    resolve_nist_ftc07_files(env_require_nist_enabled(), override_dir.as_deref())
}

fn import_via_desktop_pipeline(step_path: &Path) -> (PartDocument, hainbuch_core::RebuildOutput) {
    let fname = step_path
        .file_name()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_else(|| "Import.stp".into());
    let mut doc = PartDocument::empty(&fname);
    doc.push_feature(
        fname,
        FeatureKind::ImportedStep {
            path: step_path.to_path_buf(),
        },
    );
    let out = doc.rebuild(0.5);
    (doc, out)
}

fn assert_face_sig_close(
    a: Option<&hainbuch_core::FaceSignature>,
    b: Option<&hainbuch_core::FaceSignature>,
) {
    assert_eq!(a.is_some(), b.is_some());
    if let (Some(sa), Some(sb)) = (a, b) {
        assert_eq!(sa.is_planar, sb.is_planar);
        assert_eq!(sa.is_cylindrical, sb.is_cylindrical);
        assert_eq!(sa.surface_type, sb.surface_type);
        assert_eq!(sa.is_internal, sb.is_internal);
        assert_eq!(sa.adjacency_hash, sb.adjacency_hash);
        assert!((sa.radius_mm - sb.radius_mm).abs() < 1e-9);
        for k in 0..3 {
            assert!((sa.centroid[k] - sb.centroid[k]).abs() < 1e-5);
            assert!((sa.normal[k] - sb.normal[k]).abs() < 1e-5);
        }
    }
}

fn assert_pmi_roundtrip_preserved(reloaded: &PartDocument, original: &PartDocument) {
    assert_eq!(reloaded.pmi_datums.len(), original.pmi_datums.len());
    for (a, b) in reloaded.pmi_datums.iter().zip(&original.pmi_datums) {
        assert_eq!(a.letter, b.letter);
        assert_eq!(a.target_face_id, b.target_face_id);
        assert_eq!(a.tnp_face_key, b.tnp_face_key);
        assert_face_sig_close(
            a.target_face_signature.as_ref(),
            b.target_face_signature.as_ref(),
        );
    }
    assert_eq!(reloaded.pmi_gdt.len(), original.pmi_gdt.len());
    for (a, b) in reloaded.pmi_gdt.iter().zip(&original.pmi_gdt) {
        assert_eq!(a.symbol, b.symbol);
        assert!((a.tolerance_mm - b.tolerance_mm).abs() < 1e-12);
        assert_eq!(a.datum, b.datum);
        assert_eq!(a.note, b.note);
        assert_eq!(a.target_face_id, b.target_face_id);
        assert_eq!(a.tnp_face_key, b.tnp_face_key);
        assert_face_sig_close(
            a.target_face_signature.as_ref(),
            b.target_face_signature.as_ref(),
        );
    }
    assert_eq!(reloaded.pmi_dimensions.len(), original.pmi_dimensions.len());
    for (a, b) in reloaded.pmi_dimensions.iter().zip(&original.pmi_dimensions) {
        assert_eq!(a.step_entity_id, b.step_entity_id);
        assert_eq!(a.kind, b.kind);
        assert_eq!(a.name, b.name);
        assert_eq!(a.formatted_si, b.formatted_si);
        assert_eq!(a.target_face_id, b.target_face_id);
        assert_eq!(a.tnp_face_key, b.tnp_face_key);
        assert_eq!(a.target_faces.len(), b.target_faces.len());
        assert_eq!(a.secondary_faces.len(), b.secondary_faces.len());
        for (fa, fb) in a.target_faces.iter().zip(&b.target_faces) {
            assert_eq!(fa.step_face_entity_id, fb.step_face_entity_id);
            assert_eq!(fa.target_face_id, fb.target_face_id);
            assert_eq!(fa.tnp_face_key, fb.tnp_face_key);
        }
        for (sa, sb) in a.secondary_faces.iter().zip(&b.secondary_faces) {
            assert_eq!(sa.step_face_entity_id, sb.step_face_entity_id);
            assert_eq!(sa.target_face_id, sb.target_face_id);
            assert_eq!(sa.tnp_face_key, sb.tnp_face_key);
        }
        if let (Some(na), Some(nb)) = (a.nominal_si, b.nominal_si) {
            assert!((na - nb).abs() < 1e-12);
        } else {
            assert_eq!(a.nominal_si.is_some(), b.nominal_si.is_some());
        }
        assert_face_sig_close(
            a.target_face_signature.as_ref(),
            b.target_face_signature.as_ref(),
        );
    }
    assert_eq!(
        reloaded.pmi_datum_scopes.len(),
        original.pmi_datum_scopes.len()
    );
    for (a, b) in reloaded
        .pmi_datum_scopes
        .iter()
        .zip(&original.pmi_datum_scopes)
    {
        assert_eq!(a.letter, b.letter);
        assert_eq!(a.datum_entity_id, b.datum_entity_id);
        assert_eq!(a.expected_members, b.expected_members);
        assert_eq!(a.resolved_members, b.resolved_members);
        assert_eq!(a.member_faces.len(), b.member_faces.len());
        for (ma, mb) in a.member_faces.iter().zip(&b.member_faces) {
            assert_eq!(ma.step_face_entity_id, mb.step_face_entity_id);
            assert_eq!(ma.target_face_id, mb.target_face_id);
            assert_eq!(ma.tnp_face_key, mb.tnp_face_key);
        }
    }
    assert_eq!(reloaded.pmi_gdt_scopes.len(), original.pmi_gdt_scopes.len());
    for (a, b) in reloaded.pmi_gdt_scopes.iter().zip(&original.pmi_gdt_scopes) {
        assert_eq!(a.gdt_index, b.gdt_index);
        assert_eq!(a.step_entity_id, b.step_entity_id);
        assert_eq!(a.expected_members, b.expected_members);
        assert_eq!(a.resolved_members, b.resolved_members);
        assert_eq!(a.member_faces.len(), b.member_faces.len());
    }
    assert_eq!(reloaded.pmi_gdt_modifiers, original.pmi_gdt_modifiers);
    assert_eq!(
        reloaded.pmi_unsupported_or_complex,
        original.pmi_unsupported_or_complex
    );
    assert_eq!(
        reloaded.step_import_provenance.len(),
        original.step_import_provenance.len()
    );
    for (a, b) in reloaded
        .step_import_provenance
        .iter()
        .zip(&original.step_import_provenance)
    {
        assert_eq!(a.source_path, b.source_path);
        assert_eq!(a.source_sha256, b.source_sha256);
        assert_eq!(
            a.supplemental_geometry_omitted_from_primary_solid,
            b.supplemental_geometry_omitted_from_primary_solid
        );
        assert_eq!(a.supplemental_shell_count, b.supplemental_shell_count);
        assert_eq!(a.supplemental_entity_names, b.supplemental_entity_names);
        assert_eq!(
            a.supplemental_brep_ascii.is_some(),
            b.supplemental_brep_ascii.is_some()
        );
    }
    assert_eq!(
        reloaded.pmi_hydration_report.as_ref().map(|r| (
            r.hydrated_datums,
            r.hydrated_gdt,
            r.hydrated_dimensions,
            r.unsupported_or_complex_count,
            r.is_release_grade_complete
        )),
        original.pmi_hydration_report.as_ref().map(|r| (
            r.hydrated_datums,
            r.hydrated_gdt,
            r.hydrated_dimensions,
            r.unsupported_or_complex_count,
            r.is_release_grade_complete
        ))
    );
}

#[test]
fn require_nist_env_gate_fails_closed_when_official_files_missing() {
    let empty_dir = std::env::temp_dir().join(format!(
        "hainbuch_require_nist_empty_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&empty_dir);
    std::fs::create_dir_all(&empty_dir).expect("create empty dir");

    let strict_res = resolve_nist_ftc07_files(true, Some(&empty_dir));
    assert!(
        strict_res.is_err(),
        "HAINBUCH_REQUIRE_NIST=1 MUST fail closed when official NIST FTC-07 files are missing"
    );
    let err_msg = strict_res.unwrap_err();
    assert!(
        err_msg.contains("HAINBUCH_REQUIRE_NIST=1")
            && err_msg.contains("nist_ftc_07_asme1_ap242-e2.stp"),
        "Diagnostic must clearly explain missing mandatory NIST files: {err_msg}"
    );

    let optional_res = resolve_nist_ftc07_files(false, Some(&empty_dir))
        .expect("optional CI mode should return Ok(None) when files are absent");
    assert!(optional_res.is_none());

    let _ = std::fs::remove_dir_all(&empty_dir);
}

#[test]
fn nist_ftc07_live_ap203_and_ap242_desktop_import_and_semantic_pmi_audit() {
    let (ap203_path, ap242_path) = match locate_nist_ftc07_files_checked() {
        Ok(Some(paths)) => paths,
        Ok(None) => {
            println!(
                "[NIST FTC-07] External official NIST STEP files not present locally; \
                 set HAINBUCH_NIST_FTC07_DIR to run live FTC-07 verification (or set \
                 HAINBUCH_REQUIRE_NIST=1 to require live FTC-07 verification and fail closed)."
            );
            return;
        }
        Err(msg) => panic!("{msg}"),
    };

    // Verify exact SHA-256 provenance of the official NIST FTC-07 AP203 & AP242-e2 datasets.
    let bytes_203 = std::fs::read(&ap203_path).expect("read AP203 bytes");
    let bytes_242 = std::fs::read(&ap242_path).expect("read AP242-e2 bytes");
    assert_eq!(
        sha256_hex(&bytes_203),
        NIST_FTC07_AP203_SHA256,
        "NIST FTC-07 AP203 SHA-256 mismatch"
    );
    assert_eq!(
        sha256_hex(&bytes_242),
        NIST_FTC07_AP242_SHA256,
        "NIST FTC-07 AP242-e2 SHA-256 mismatch"
    );

    // ------------------------------------------------------------------------
    // 1. Official NIST FTC-07 AP203 geometry-only file (`nist_ftc_07_asme1_rd.stp`)
    //    via exact Desktop STEP import path (`PartDocument` -> `FeatureKind::ImportedStep`
    //    -> `eval.rs` -> `import_cad_file_classified` -> `BrepSolid::import_step_classified`).
    // ------------------------------------------------------------------------
    let (doc_203, out_203) = import_via_desktop_pipeline(&ap203_path);
    assert!(
        !out_203.has_errors(),
        "Desktop import of NIST FTC-07 AP203 failed: {:?}",
        out_203.diagnostics
    );
    let solid_203 = out_203.solid.as_ref().expect("AP203 solid");
    let audit_203 = solid_203.validate_geometry_report();
    let mp_203 = solid_203.mass_properties();

    let ref_vol_mm3 = NIST_FTC07_REF_VOL_IN3 * IN3_TO_MM3;
    let ref_area_mm2 = NIST_FTC07_REF_AREA_IN2 * IN2_TO_MM2;
    let ref_cog_mm = [
        NIST_FTC07_REF_COG_IN[0] * INCH_TO_MM,
        NIST_FTC07_REF_COG_IN[1] * INCH_TO_MM,
        NIST_FTC07_REF_COG_IN[2] * INCH_TO_MM,
    ];
    let ref_size_mm = [
        (NIST_FTC07_REF_BBOX_MAX_IN[0] - NIST_FTC07_REF_BBOX_MIN_IN[0]) * INCH_TO_MM,
        (NIST_FTC07_REF_BBOX_MAX_IN[1] - NIST_FTC07_REF_BBOX_MIN_IN[1]) * INCH_TO_MM,
        (NIST_FTC07_REF_BBOX_MAX_IN[2] - NIST_FTC07_REF_BBOX_MIN_IN[2]) * INCH_TO_MM,
    ];

    let vol_rel_203 = (mp_203.volume_mm3 - ref_vol_mm3).abs() / ref_vol_mm3;
    let area_rel_203 = (mp_203.surface_area_mm2 - ref_area_mm2).abs() / ref_area_mm2;
    let cog_dist_203 = ((mp_203.center_of_mass[0] - ref_cog_mm[0]).powi(2)
        + (mp_203.center_of_mass[1] - ref_cog_mm[1]).powi(2)
        + (mp_203.center_of_mass[2] - ref_cog_mm[2]).powi(2))
    .sqrt();
    let size_203 = [
        mp_203.bbox_max[0] - mp_203.bbox_min[0],
        mp_203.bbox_max[1] - mp_203.bbox_min[1],
        mp_203.bbox_max[2] - mp_203.bbox_min[2],
    ];

    println!(
        "[FTC-07 AP203] valid={} solids={} shells={} open_shells={} faces={} edges={} \
         vol={:.3} mm3 (rel_err={:.2e}) area={:.3} mm2 (rel_err={:.2e}) \
         cog=[{:.6},{:.6},{:.6}] mm (err={:.6} mm) size=[{:.4},{:.4},{:.4}] mm",
        audit_203.is_valid,
        audit_203.solid_count,
        audit_203.shell_count,
        audit_203.open_shell_count,
        audit_203.face_count,
        audit_203.edge_count,
        mp_203.volume_mm3,
        vol_rel_203,
        mp_203.surface_area_mm2,
        area_rel_203,
        mp_203.center_of_mass[0],
        mp_203.center_of_mass[1],
        mp_203.center_of_mass[2],
        cog_dist_203,
        size_203[0],
        size_203[1],
        size_203[2]
    );

    assert!(
        audit_203.is_valid,
        "FTC-07 AP203 BRepCheck failed: {:?}",
        audit_203.issues
    );
    assert_eq!(audit_203.solid_count, 1);
    assert_eq!(audit_203.shell_count, 1);
    assert_eq!(audit_203.open_shell_count, 0);
    assert_eq!(audit_203.face_count, 269);
    assert!(
        vol_rel_203 < 1e-5,
        "AP203 volume error {vol_rel_203:.3e} >= 1e-5"
    );
    assert!(
        area_rel_203 < 1e-5,
        "AP203 area error {area_rel_203:.3e} >= 1e-5"
    );
    assert!(
        cog_dist_203 < 1e-3,
        "AP203 centroid error {cog_dist_203:.6} mm >= 0.001 mm"
    );
    for k in 0..3 {
        assert!(
            (size_203[k] - ref_size_mm[k]).abs() < 1e-3,
            "AP203 bbox size axis {k} drift: measured={} vs ref={}",
            size_203[k],
            ref_size_mm[k]
        );
    }

    let text_203 = std::fs::read_to_string(&ap203_path).expect("read AP203 text");
    let gvp_203 = verify_step_validation_properties(
        &text_203,
        mp_203.volume_mm3,
        mp_203.surface_area_mm2,
        mp_203.center_of_mass,
        size_203[0],
        CAXIF_DEFAULT_REL_TOL,
    );
    assert_eq!(gvp_203.status, StepValidationStatus::NotPresent);
    let pmi_203 = parse_step_ap242_semantic_pmi(&text_203);
    assert!(pmi_203.is_ap203 && !pmi_203.is_ap242);
    assert_eq!(pmi_203.file_unit_name, "INCH");
    assert!((pmi_203.file_length_scale_mm.unwrap() - 25.4).abs() < 1e-9);
    assert!(
        pmi_203.datums.is_empty()
            && pmi_203.dimensions.is_empty()
            && pmi_203.geom_tolerances.is_empty()
    );
    assert!(doc_203.pmi_datums.is_empty() && doc_203.pmi_gdt.is_empty());

    // ------------------------------------------------------------------------
    // 2. Official NIST FTC-07 AP242-e2 semantic PMI file (`nist_ftc_07_asme1_ap242-e2.stp`)
    //    Clean solid separation + classified CAx-IF GVP + Desktop PMI hydration + full lifecycle!
    // ------------------------------------------------------------------------
    let (mut doc_242, out_242) = import_via_desktop_pipeline(&ap242_path);
    assert!(
        !out_242.has_errors(),
        "Desktop import of NIST FTC-07 AP242-e2 failed: {:?}",
        out_242.diagnostics
    );
    let solid_242 = out_242.solid.as_ref().expect("AP242-e2 solid");
    let audit_242 = solid_242.validate_geometry_report();
    let mp_242 = solid_242.mass_properties();
    let size_242 = [
        mp_242.bbox_max[0] - mp_242.bbox_min[0],
        mp_242.bbox_max[1] - mp_242.bbox_min[1],
        mp_242.bbox_max[2] - mp_242.bbox_min[2],
    ];
    let text_242 = std::fs::read_to_string(&ap242_path).expect("read AP242-e2 text");
    let char_len_242 = size_242[0].max(size_242[1]).max(size_242[2]);
    let step_rep_242 = out_242
        .step_import_reports
        .values()
        .next()
        .expect("step_import_reports must record NIST AP242 classification");
    let cls_242 = &step_rep_242.classification;
    let gvp_242 = verify_step_validation_properties_classified(
        &text_242,
        mp_242.volume_mm3,
        mp_242.surface_area_mm2,
        mp_242.center_of_mass,
        Some((mp_242.bbox_min, mp_242.bbox_max)),
        char_len_242,
        CAXIF_DEFAULT_REL_TOL,
        Some(cls_242),
    );
    println!(
        "[FTC-07 AP242-e2 CLEAN] valid={} issues={:?} cls={:?} solids={} shells={} open_shells={} \
         faces={} edges={} supp_shells={} supp_faces={} supp_names={:?} supp_area={:.2} mm2 \
         raw_vol={:.3} mm3 clean_vol={:.3} mm3 (vs AP203 dV={:.3} mm3) \
         area={:.3} mm2 cog=[{:.6},{:.6},{:.6}] mm size=[{:.4},{:.4},{:.4}] mm \
         gvp_status={:?} scope={:?} checked={} dV={:?} dA={:?} dCoG={:?} dBBox={:?}",
        audit_242.is_valid,
        audit_242.issues,
        cls_242.mixed_geometry_classification,
        audit_242.solid_count,
        audit_242.shell_count,
        audit_242.open_shell_count,
        audit_242.face_count,
        audit_242.edge_count,
        cls_242.supplemental_shell_count,
        cls_242.supplemental_face_count,
        cls_242.supplemental_entity_names,
        cls_242.supplemental_area_mm2,
        cls_242.raw_compound_volume_mm3,
        mp_242.volume_mm3,
        mp_242.volume_mm3 - mp_203.volume_mm3,
        mp_242.surface_area_mm2,
        mp_242.center_of_mass[0],
        mp_242.center_of_mass[1],
        mp_242.center_of_mass[2],
        size_242[0],
        size_242[1],
        size_242[2],
        gvp_242.status,
        gvp_242.geometry_scope,
        gvp_242.checked_count,
        gvp_242.volume_rel_error,
        gvp_242.surface_area_rel_error,
        gvp_242.centroid_error_mm,
        gvp_242.bbox_max_error_mm
    );
    // Clean separation: primary solid has 0 open shells, 304 faces, valid watertight B-Rep,
    // exact match to AP203 volume/area/CoG/bbox (zero +370.8 mm3 / +40.4 mm contamination),
    // and explicitly reports the 2 separated 'Fill.1' supplemental open shells!
    assert!(
        audit_242.is_valid,
        "Separated FTC-07 AP242-e2 solid must pass validate_geometry_report(): {:?}",
        audit_242.issues
    );
    assert_eq!(audit_242.solid_count, 1);
    assert_eq!(audit_242.shell_count, 1);
    assert_eq!(audit_242.open_shell_count, 0);
    assert_eq!(audit_242.face_count, 304);
    assert_eq!(
        cls_242.mixed_geometry_classification,
        StepMixedGeometryClassification::SolidWithSupplementalSurfaces
    );
    assert_eq!(cls_242.supplemental_shell_count, 2);
    assert_eq!(cls_242.supplemental_open_shell_count, 2);
    assert_eq!(cls_242.supplemental_face_count, 2);
    assert!(cls_242
        .supplemental_entity_names
        .iter()
        .any(|n| n == "Fill.1"));
    assert!((cls_242.supplemental_area_mm2 - 15.59).abs() < 0.5);
    assert!(cls_242.ambiguity_reasons.is_empty());
    assert!(cls_242.supplemental_geometry_omitted_from_primary_solid);
    assert!(step_rep_242.supplemental_geometry_omitted_from_primary_solid);
    assert_eq!(
        step_rep_242.source_sha256.as_deref(),
        Some(NIST_FTC07_AP242_SHA256)
    );
    assert!(
        step_rep_242.supplemental_preview_triangle_count > 0,
        "Separated 'Fill.1' supplemental shells must retain tessellatable preview triangles"
    );
    let restored_fill1 = step_rep_242
        .restore_supplemental_shape()
        .expect("restore Fill.1 supplemental BREP")
        .expect("Fill.1 supplemental shape must be preserved, not discarded");
    let fill1_mp = restored_fill1.mass_properties();
    assert!(
        (fill1_mp.surface_area_mm2 - 15.59).abs() < 0.5,
        "Restored Fill.1 area must match ~15.59 mm2, got {}",
        fill1_mp.surface_area_mm2
    );
    doc_242.record_step_import_provenance(&out_242.step_import_reports);
    assert_eq!(doc_242.step_import_provenance.len(), 1);
    assert!(
        doc_242.step_import_provenance[0].supplemental_geometry_omitted_from_primary_solid
            && doc_242.step_import_provenance[0].source_sha256.as_deref()
                == Some(NIST_FTC07_AP242_SHA256)
    );

    // Exact match to AP203 solid & NIST independent reference
    let vol_rel_242 = (mp_242.volume_mm3 - ref_vol_mm3).abs() / ref_vol_mm3;
    let area_rel_242 = (mp_242.surface_area_mm2 - ref_area_mm2).abs() / ref_area_mm2;
    let cog_dist_242 = ((mp_242.center_of_mass[0] - ref_cog_mm[0]).powi(2)
        + (mp_242.center_of_mass[1] - ref_cog_mm[1]).powi(2)
        + (mp_242.center_of_mass[2] - ref_cog_mm[2]).powi(2))
    .sqrt();
    assert!(
        vol_rel_242 < 1e-5,
        "AP242 separated solid volume rel err {vol_rel_242:.3e} >= 1e-5"
    );
    assert!(
        area_rel_242 < 1e-5,
        "AP242 separated solid area rel err {area_rel_242:.3e} >= 1e-5"
    );
    assert!(
        cog_dist_242 < 1e-2,
        "AP242 separated solid CoG err {cog_dist_242:.6} mm >= 0.01 mm"
    );
    for k in 0..3 {
        assert!(
            (size_242[k] - size_203[k]).abs() < 1e-3,
            "AP242 bbox size axis {k} must match AP203 ({} vs {})",
            size_242[k],
            size_203[k]
        );
    }

    assert_eq!(gvp_242.status, StepValidationStatus::Verified);
    assert_eq!(
        gvp_242.geometry_scope,
        StepGvpGeometryScope::SolidOnlySeparatedFromSupplemental
    );
    assert!(gvp_242.checked_count >= 8);
    assert!(
        gvp_242.bbox_max_error_mm.expect("bbox GVP checked") < 1e-2,
        "CAx-IF bbox GVP error must be < 0.01 mm, got {:?}",
        gvp_242.bbox_max_error_mm
    );

    // Guard proof: polluted open shells inside primary solid MUST NEVER produce GVP Verified!
    let mut polluted_cls = cls_242.clone();
    polluted_cls.primary_open_shell_count = 2;
    let gvp_polluted = verify_step_validation_properties_classified(
        &text_242,
        mp_242.volume_mm3,
        mp_242.surface_area_mm2,
        mp_242.center_of_mass,
        Some((mp_242.bbox_min, mp_242.bbox_max)),
        char_len_242,
        CAXIF_DEFAULT_REL_TOL,
        Some(&polluted_cls),
    );
    assert_eq!(gvp_polluted.status, StepValidationStatus::Discrepancy);
    assert_eq!(
        gvp_polluted.geometry_scope,
        StepGvpGeometryScope::PollutedWithOpenShells
    );

    // ------------------------------------------------------------------------
    // 2B. True Desktop Semantic PMI Hydration into `PartDocument` + Full Lifecycle
    // ------------------------------------------------------------------------
    let hyd_rep = doc_242
        .hydrate_step_semantic_pmi(&ap242_path, &out_242.mesh, &out_242.tnp_registry)
        .expect("hydrate NIST FTC-07 AP242 semantic PMI into PartDocument");
    println!(
        "[FTC-07 AP242-e2 HYDRATED] datums={}/{} gdt={}/{} dims={}/{} unresolved={} \
         ambig={} partial={} missing_sec={} unsupported_or_complex={} release_grade_complete={}",
        hyd_rep.hydrated_datums,
        hyd_rep.total_step_datums,
        hyd_rep.hydrated_gdt,
        hyd_rep.total_step_gdt,
        hyd_rep.hydrated_dimensions,
        hyd_rep.total_step_dimensions,
        hyd_rep.unresolved_target_count,
        hyd_rep.ambiguous_target_count,
        hyd_rep.partial_multi_face_count,
        hyd_rep.missing_secondary_target_count,
        hyd_rep.unsupported_or_complex_count,
        hyd_rep.is_release_grade_complete
    );
    assert_eq!(hyd_rep.hydrated_datums, 5);
    assert_eq!(hyd_rep.total_step_datums, 5);
    assert_eq!(hyd_rep.hydrated_dimensions, 17);
    assert_eq!(hyd_rep.total_step_dimensions, 17);
    assert_eq!(
        hyd_rep.hydrated_gdt, 26,
        "expected all 26 face-bound GDTs out of 27 (T19 #13917 is product-wide)"
    );
    // Cycle 10 strict reference-integrity audit on live official NIST FTC-07:
    // - 0 ambiguous target matches across all 304 solid faces!
    // - 4 EDGE_CURVE-targeted DIMENSIONAL_LOCATION specs (#15178/#15285/#15466/#15545) are now
    //   caught fail-closed AT IMPORT TIME (`missing_secondary_target_count == 4`) instead of
    //   silently reporting `unresolved == 0`.
    // - 2 composite Surface Profile specs (#15026/#15036, aspect #14886) carry 31 ADVANCED_FACEs
    //   + 1 upstream NIST translator EDGE_CURVE (#3048) -> caught fail-closed as
    //   `PartialMultiFaceResolution` (31/32, `partial_multi_face_count == 2`).
    assert_eq!(
        hyd_rep.ambiguous_target_count, 0,
        "all live NIST FTC-07 explicit faces must resolve unambiguously: {:?}",
        hyd_rep.warnings
    );
    assert_eq!(
        hyd_rep.missing_secondary_target_count, 4,
        "exact 4 EDGE_CURVE-targeted DIMENSIONAL_LOCATION specs (#15178/#15285/#15466/#15545) must fail closed at import"
    );
    assert_eq!(
        hyd_rep.partial_multi_face_count, 2,
        "exact 2 GDT specs (#15026/#15036 on #14886 containing EDGE_CURVE #3048) must report 31/32 partial resolution"
    );
    assert_eq!(
        hyd_rep.unresolved_target_count, 6,
        "4 EDGE_CURVE location dims + 2 partial #14886 GDTs = 6 unresolved integrity findings: {:?}",
        hyd_rep.warnings
    );
    assert!(
        !hyd_rep.is_release_grade_complete,
        "NIST FTC-07 has (P), (M), <ST>, unit-area, composite FCFs, product-wide T19, 4 EDGE_CURVE dims & #3048 -> MUST fail closed!"
    );

    // Verify all 5 multi-face Datums A..E preserve exact expected/resolved member counts!
    let expected_datum_members = [("A", 2usize), ("B", 2), ("C", 2), ("D", 4), ("E", 4)];
    assert_eq!(doc_242.pmi_datum_scopes.len(), 5);
    for (letter, exp_cnt) in expected_datum_members {
        let scope = doc_242
            .pmi_datum_scopes
            .iter()
            .find(|s| s.letter == letter)
            .unwrap_or_else(|| panic!("Missing DatumScope {letter}"));
        assert_eq!(
            scope.expected_members, exp_cnt,
            "Datum {letter} expected member count"
        );
        assert_eq!(
            scope.resolved_members, exp_cnt,
            "Datum {letter} must resolve 100% of its {exp_cnt} member faces"
        );
        assert!(scope.is_complete());
        assert_eq!(
            scope.resolved_live_face_ids().len(),
            exp_cnt,
            "Datum {letter} must bind {exp_cnt} distinct live faces"
        );
    }

    // Verify all 13 face-bound NIST FTC-07 dimensions (12 DIMENSIONAL_SIZE + #15939 DIMENSIONAL_LOCATION)
    // resolved 100% of BOTH primary AND required secondary members with zero partial loss!
    let edge_curve_dim_ids = [15178u64, 15285, 15466, 15545];
    let mut full_face_dims = 0usize;
    for d in &doc_242.pmi_dimensions {
        if edge_curve_dim_ids.contains(&d.step_entity_id) {
            assert_eq!(d.kind, StepPmiDimensionKind::Location);
            assert!(
                d.resolved_primary_members() > 0 && d.resolved_secondary_members() == 0,
                "EDGE_CURVE dim #{} must have primary faces and 0 face-bound secondary faces",
                d.step_entity_id
            );
            assert!(
                doc_242.pmi_unsupported_or_complex.iter().any(|u| {
                    u.step_entity_id == d.step_entity_id
                        && u.kind == StepPmiUnsupportedKind::MissingRequiredSecondaryTarget
                        && u.detail.contains("EDGE_CURVE")
                }),
                "EDGE_CURVE dim #{} must record MissingRequiredSecondaryTarget naming EDGE_CURVE",
                d.step_entity_id
            );
        } else {
            assert!(
                !d.has_partial_member_loss(),
                "Face-bound NIST dim #{} must have 0 partial member loss (prim={}/{}, sec={}/{})",
                d.step_entity_id,
                d.resolved_primary_members(),
                d.expected_primary_members(),
                d.resolved_secondary_members(),
                d.expected_secondary_members()
            );
            assert!(
                d.resolved_primary_members() == d.expected_primary_members()
                    && d.expected_primary_members() > 0
            );
            if d.step_entity_id == 15939 {
                assert_eq!(d.kind, StepPmiDimensionKind::Location);
                assert_eq!(d.expected_primary_members(), 4);
                assert_eq!(d.resolved_primary_members(), 4);
                assert_eq!(d.expected_secondary_members(), 4);
                assert_eq!(d.resolved_secondary_members(), 4);
            } else {
                assert_eq!(d.kind, StepPmiDimensionKind::Size);
                assert_eq!(d.expected_secondary_members(), 0);
            }
            full_face_dims += 1;
        }
    }
    assert_eq!(
        full_face_dims, 13,
        "All 13/17 face-bound NIST FTC-07 dimensions (12 Size + #15939 Location) must resolve 100%"
    );

    // Verify all 4 live FTC-07 face-bound duplicate-(kind, value, datum) GDT collision pairs
    // bind strictly to their OWN distinct live face sets (zero XCAF cross-wiring)!
    for (eid_a, eid_b) in [
        (14544u64, 14781u64),
        (14579, 14816),
        (14614, 15076),
        (14623, 15085),
    ] {
        let sa = doc_242
            .pmi_gdt_scopes
            .iter()
            .find(|s| s.step_entity_id == eid_a)
            .unwrap_or_else(|| panic!("Missing GDT scope #{eid_a}"));
        let sb = doc_242
            .pmi_gdt_scopes
            .iter()
            .find(|s| s.step_entity_id == eid_b)
            .unwrap_or_else(|| panic!("Missing GDT scope #{eid_b}"));
        assert!(sa.is_complete() && sb.is_complete());
        let fa: std::collections::BTreeSet<u32> = sa.resolved_live_face_ids().into_iter().collect();
        let fb: std::collections::BTreeSet<u32> = sb.resolved_live_face_ids().into_iter().collect();
        assert!(
            fa.is_disjoint(&fb),
            "Duplicate-spec GDT pair #{eid_a} and #{eid_b} MUST bind disjoint live faces (got {fa:?} vs {fb:?})"
        );
    }

    // Check every hydrated datum A..E has real target_face_id + tnp_face_key + target_face_signature
    for letter in ["A", "B", "C", "D", "E"] {
        let dt = doc_242
            .pmi_datums
            .iter()
            .find(|d| d.letter == letter)
            .unwrap_or_else(|| panic!("Missing hydrated Datum {letter}"));
        let fid = dt.target_face_id.expect("datum target_face_id");
        assert!(dt.tnp_face_key.is_some(), "Datum {letter} missing TNP key");
        assert!(
            dt.target_face_signature.is_some(),
            "Datum {letter} missing FaceSignature"
        );
        let live_f = out_242
            .mesh
            .faces
            .iter()
            .find(|f| f.id == fid)
            .expect("live datum face");
        match letter {
            "A" | "D" | "E" => assert!(live_f.is_planar, "Datum {letter} must bind planar face"),
            "B" | "C" => {
                assert!(
                    live_f.is_cylindrical,
                    "Datum {letter} must bind cylindrical face"
                );
                assert!(
                    (2.0 * live_f.radius_mm - 6.350).abs() < 0.05,
                    "Datum {letter} bore diameter must be 6.350 mm, got {}",
                    2.0 * live_f.radius_mm
                );
            }
            _ => {}
        }
    }

    // Explicitly verify T2 (Perpendicularity Ø0.381 mm (P) | A on Datum B cylinder)
    let hyd_t2 = doc_242
        .pmi_gdt
        .iter()
        .find(|g| {
            g.symbol == GdtSymbol::Perpendicularity
                && (g.tolerance_mm - 0.381).abs() < 1e-4
                && g.datum == "A"
        })
        .expect("Hydrated T2 Perpendicularity Ø0.381 | A");
    let t2_fid = hyd_t2.target_face_id.expect("T2 face_id");
    let t2_tnp = hyd_t2.tnp_face_key.clone().expect("T2 TNP key");
    let t2_sig = hyd_t2
        .target_face_signature
        .clone()
        .expect("T2 FaceSignature");
    let t2_face = out_242
        .mesh
        .faces
        .iter()
        .find(|f| f.id == t2_fid)
        .expect("T2 live face");
    assert!(t2_face.is_cylindrical && (2.0 * t2_face.radius_mm - 6.350).abs() < 0.05);
    assert!(
        doc_242.pmi_unsupported_or_complex.iter().any(|u| {
            u.step_entity_id == 13984 && u.kind == StepPmiUnsupportedKind::ProjectedToleranceZone
        }),
        "T2 (#13984) (P) ProjectedToleranceZone must be flagged transparently"
    );

    // Explicitly verify T3 (Position Ø0.508 mm (P) | A|B on Datum C cylinder)
    let hyd_t3 = doc_242
        .pmi_gdt
        .iter()
        .find(|g| {
            g.symbol == GdtSymbol::Position
                && (g.tolerance_mm - 0.508).abs() < 1e-4
                && g.datum == "A|B"
        })
        .expect("Hydrated T3 Position Ø0.508 | A|B");
    let t3_fid = hyd_t3.target_face_id.expect("T3 face_id");
    let t3_tnp = hyd_t3.tnp_face_key.clone().expect("T3 TNP key");
    assert!(hyd_t3.target_face_signature.is_some());
    let t3_face = out_242
        .mesh
        .faces
        .iter()
        .find(|f| f.id == t3_fid)
        .expect("T3 live face");
    assert!(t3_face.is_cylindrical && (2.0 * t3_face.radius_mm - 6.350).abs() < 0.05);
    assert_ne!(
        t2_fid, t3_fid,
        "T2 (Datum B) and T3 (Datum C) MUST bind distinct Ø6.350 mm bore faces"
    );
    assert!(
        doc_242.pmi_unsupported_or_complex.iter().any(|u| {
            u.step_entity_id == 14025 && u.kind == StepPmiUnsupportedKind::ProjectedToleranceZone
        }),
        "T3 (#14025) (P) ProjectedToleranceZone must be flagged transparently"
    );

    // Explicitly verify D1 (Ø6.350 +0.0762/-0.0000 mm on Datum B cylinders)
    let hyd_d1 = doc_242
        .pmi_dimensions
        .iter()
        .find(|d| d.step_entity_id == 15130)
        .expect("Hydrated D1 (#15130)");
    assert!((hyd_d1.nominal_si.expect("D1 nominal") - 6.350).abs() < 1e-4);
    assert!((hyd_d1.upper_tol_si.expect("D1 upper tol") - 0.0762).abs() < 1e-4);
    assert!((hyd_d1.lower_tol_si.expect("D1 lower tol") - 0.0).abs() < 1e-4);
    assert!(hyd_d1.target_face_id.is_some());
    assert!(hyd_d1.tnp_face_key.is_some());
    assert!(hyd_d1.target_face_signature.is_some());
    assert_eq!(hyd_d1.target_faces.len(), 2);
    assert!(hyd_d1
        .target_faces
        .iter()
        .all(|fb| fb.target_face_id.is_some()));

    // Verify T19 General Profile, (P), DefinedAreaUnit, and composite FCFs remain fail-closed,
    // while OCCT-7.9.3-verified tolerance modifiers (4x (M) + 1x <ST> = 5) hydrate natively!
    assert_eq!(
        hyd_rep.hydrated_gdt_modifiers, 5,
        "NIST FTC-07 has 4x (M) + 1x <ST> tolerance modifiers natively supported by OCCT 7.9.3"
    );
    assert_eq!(doc_242.pmi_gdt_modifiers.len(), 5);
    assert_eq!(
        doc_242
            .pmi_gdt_modifiers
            .iter()
            .filter(|m| m.modifier == PmiGdtModifier::MaximumMaterialRequirement)
            .count(),
        4
    );
    assert_eq!(
        doc_242
            .pmi_gdt_modifiers
            .iter()
            .filter(|m| m.modifier == PmiGdtModifier::StatisticalTolerance)
            .count(),
        1
    );
    assert!(doc_242.pmi_unsupported_or_complex.iter().any(|u| {
        u.step_entity_id == 13917
            && u.kind == StepPmiUnsupportedKind::ProductWideWithoutExplicitFaces
    }));
    assert!(doc_242
        .pmi_unsupported_or_complex
        .iter()
        .any(|u| u.kind == StepPmiUnsupportedKind::DefinedAreaUnit));
    assert!(doc_242
        .pmi_unsupported_or_complex
        .iter()
        .any(|u| u.kind == StepPmiUnsupportedKind::CompositeFeatureControlFrame));
    assert_eq!(
        doc_242.pmi_unsupported_or_complex.len(),
        24,
        "24 genuinely non-exportable/incomplete NIST FTC-07 items (4x (P) + 1x DefinedAreaUnit + 12x composite + 1x T19 + 4x EDGE_CURVE secondary dims + 2x #14886 partial 31/32 due to EDGE_CURVE #3048) must remain fail-closed"
    );

    // Lifecycle 1: Save / Reopen (.hcad JSON AND .hcproj archive) preserves ALL hydrated PMI!
    let life_dir = std::env::temp_dir().join(format!(
        "hainbuch_ftc07_live_lifecycle_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&life_dir);
    std::fs::create_dir_all(&life_dir).expect("create live lifecycle temp dir");
    let hcad_path = life_dir.join("ftc07_hydrated.hcad");
    doc_242.save_to_file(&hcad_path).expect("save .hcad");
    let reloaded_hcad = PartDocument::load_from_file(&hcad_path).expect("reload .hcad");
    assert_pmi_roundtrip_preserved(&reloaded_hcad, &doc_242);

    let hcproj_path = life_dir.join("ftc07_hydrated.hcproj");
    let drw_242_cfg = DrawingDocument::for_part(&doc_242);
    ProjectPackage::from_part(doc_242.clone(), Some(drw_242_cfg.clone()), None)
        .save_hcproj(&hcproj_path)
        .expect("save .hcproj");
    let extract_dir = life_dir.join("extracted");
    let (pkg_reloaded, _) = ProjectPackage::recover_and_open_hcproj(&hcproj_path, &extract_dir)
        .expect("reopen .hcproj");
    assert_pmi_roundtrip_preserved(&pkg_reloaded.part, &doc_242);

    // Lifecycle 2: Fail-Closed Fidelity Gate + Native XCAF D1 & Modifier AP242 Export Round-Trip
    // on live hydrated NIST FTC-07 PartDocument!
    let drw_242_out = generate_drawing(
        &doc_242,
        solid_242,
        &out_242.mesh,
        &out_242.mass_props,
        out_242.mass_grams,
        &drw_242_cfg,
    );
    // 2a. StrictLossless MUST fail closed BEFORE writing any byte to disk!
    let strict_refused_path = life_dir.join("ftc07_strict_refused_ap242.step");
    let strict_err = export_document_step_ap242_with_fidelity(
        &doc_242,
        solid_242,
        &drw_242_out,
        &strict_refused_path,
        Some(&out_242.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect_err("NIST FTC-07 has (P), DefinedAreaUnit, composite FCFs, T19, Fill.1 -> StrictLossless MUST refuse");
    assert!(
        !strict_refused_path.exists() && !strict_refused_path.with_extension("pmi.json").exists(),
        "StrictLossless refusal MUST NOT write STEP or .pmi.json to disk! err={strict_err}"
    );

    // 2b. Explicit ExploratoryAllowLoss exports all natively supported PMI (including D1 + (M) + <ST>)
    //     while returning a quantified StepAp242SemanticLossReport!
    let rt_step_path = life_dir.join("ftc07_reexported_ap242.step");
    let rt_export_rep = export_document_step_ap242_with_fidelity(
        &doc_242,
        solid_242,
        &drw_242_out,
        &rt_step_path,
        Some(&out_242.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::ExploratoryAllowLoss,
    )
    .expect("explicit exploratory AP242 export of hydrated NIST FTC-07");
    let loss_rep = &rt_export_rep.semantic_loss_report;
    println!(
        "[FTC-07 AP242-e2 RE-EXPORT] lossless={} datums={} gdt={} mods={} dims={} \
         omitted_dims={} unsupp_mods={} prod_wide={} composite={} supp_omitted={}",
        loss_rep.is_lossless,
        rt_export_rep.bound_datum_count,
        rt_export_rep.bound_gdt_count,
        rt_export_rep.bound_gdt_modifier_count,
        rt_export_rep.bound_dimension_count,
        loss_rep.omitted_dimension_count,
        loss_rep.degraded_or_unsupported_modifier_count,
        loss_rep.omitted_product_wide_callout_count,
        loss_rep.omitted_composite_fcf_count,
        loss_rep.supplemental_geometry_omitted
    );
    assert!(!loss_rep.is_lossless);
    assert_eq!(rt_export_rep.bound_datum_count, 5);
    assert_eq!(rt_export_rep.bound_gdt_count, doc_242.pmi_gdt.len());
    assert_eq!(rt_export_rep.bound_gdt_modifier_count, 5);
    assert_eq!(
        rt_export_rep.bound_dimension_count, 13,
        "All 12 DIMENSIONAL_SIZE specs (incl. D1, D17) + 1 face-bound DIMENSIONAL_LOCATION (#15939) must export natively, got {}",
        rt_export_rep.bound_dimension_count
    );
    assert_eq!(
        loss_rep.omitted_dimension_count, 4,
        "4 EDGE_CURVE-targeted DIMENSIONAL_LOCATION specs (#15178/#15285/#15466/#15545) must remain omitted fail-closed, got {}",
        loss_rep.omitted_dimension_count
    );
    assert_eq!(loss_rep.unbound_datum_count, 0);
    assert_eq!(loss_rep.unbound_gdt_count, 0);
    assert_eq!(rt_export_rep.unbound_count, 4);
    assert_eq!(loss_rep.omitted_product_wide_callout_count, 1);
    assert_eq!(loss_rep.omitted_composite_fcf_count, 12);
    assert_eq!(loss_rep.degraded_or_unsupported_modifier_count, 5); // 4x (P) + 1x DefinedAreaUnit
    assert!(loss_rep.supplemental_geometry_omitted);
    assert!(rt_export_rep
        .bindings
        .iter()
        .filter(|b| b.binding_source != StepPmiBindingSource::Unbound)
        .all(|b| b.binding_source == StepPmiBindingSource::ExplicitTnp));

    let rt_step_txt = std::fs::read_to_string(&rt_step_path).expect("read re-exported STEP");
    let rt_graph = audit_step_part21_graph(&rt_step_txt);
    assert!(rt_graph.dangling_refs.is_empty());
    assert!(rt_graph.invalid_unit_entities.is_empty());
    assert!(
        rt_graph.issues.is_empty(),
        "rt issues: {:?}",
        rt_graph.issues
    );
    assert!(
        rt_graph.dimensional_size_count >= 12,
        "Expected native DIMENSIONAL_SIZE entities in re-exported FTC-07, got {}",
        rt_graph.dimensional_size_count
    );

    // Pure-Rust Part-21 readback proves D1 (Ø6.350 +0.0762/-0.0000 mm) + 4x (M) + 1x <ST>!
    let rt_pmi = parse_step_ap242_semantic_pmi(&rt_step_txt);
    let rt_p21_d1 = rt_pmi
        .dimensions
        .iter()
        .find(|d| {
            d.kind == StepPmiDimensionKind::Size
                && d.name.eq_ignore_ascii_case("diameter")
                && d.nominal_mm.is_some_and(|v| (v - 6.350).abs() < 1e-4)
                && d.upper_tol_mm.is_some_and(|v| (v - 0.0762).abs() < 1e-4)
                && d.lower_tol_mm.is_some_and(|v| v.abs() < 1e-6)
        })
        .expect("Part-21 readback must contain native D1 (Ø6.350 +0.0762/-0.0000 mm)");
    assert_eq!(
        rt_p21_d1.target_face_entity_ids.len(),
        2,
        "Re-exported D1 must bind both Datum B cylindrical half-faces"
    );
    assert_eq!(
        rt_pmi
            .geom_tolerances
            .iter()
            .filter(|g| g
                .modifiers
                .iter()
                .any(|m| m == "MAXIMUM_MATERIAL_REQUIREMENT"))
            .count(),
        4,
        "All 4 NIST FTC-07 (M) MMC tolerances must round-trip in Part-21"
    );
    assert_eq!(
        rt_pmi
            .geom_tolerances
            .iter()
            .filter(|g| g.modifiers.iter().any(|m| m == "STATISTICAL_TOLERANCE"))
            .count(),
        1,
        "NIST FTC-07 <ST> Statistical Tolerance must round-trip in Part-21"
    );

    // Independent OCCT STEPCAFControl_Reader readback proves D1 + 4x (M) + 1x <ST>!
    let rt_xcaf =
        inspect_step_xcaf_pmi(&rt_step_path).expect("XCAF readback of re-exported FTC-07");
    assert_eq!(rt_xcaf.geom_tolerances.len(), doc_242.pmi_gdt.len());
    assert_eq!(
        rt_xcaf.dimensions.len(),
        rt_export_rep.bound_dimension_count
    );
    let rt_xcaf_d1 = rt_xcaf
        .dimensions
        .iter()
        .find(|d| {
            d.kind == "diameter"
                && (d.value - 6.350).abs() < 1e-4
                && d.is_plus_minus
                && (d.upper_tol - 0.0762).abs() < 1e-4
                && d.lower_tol_signed.abs() < 1e-6
        })
        .expect("OCCT XCAF readback must contain native D1 (Ø6.350 +0.0762/-0.0000 mm)");
    assert_eq!(
        rt_xcaf_d1.face_ids_first.len(),
        2,
        "OCCT XCAF readback D1 must bind both Datum B cylindrical half-faces"
    );
    assert_eq!(
        rt_xcaf
            .geom_tolerances
            .iter()
            .filter(|g| g.material_requirement == "M")
            .count(),
        4,
        "All 4 NIST FTC-07 (M) MMC tolerances must round-trip in OCCT XCAF readback"
    );
    assert_eq!(
        rt_xcaf
            .geom_tolerances
            .iter()
            .filter(|g| g.modifiers.iter().any(|m| m == "STATISTICAL_TOLERANCE"))
            .count(),
        1,
        "NIST FTC-07 <ST> Statistical Tolerance must round-trip in OCCT XCAF readback"
    );
    let rt_t2 = rt_xcaf
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "perpendicularity" && (g.value_mm - 0.381).abs() < 1e-4)
        .expect("re-exported T2 perpendicularity in XCAF");
    assert!(rt_t2.is_diametral);
    assert_eq!(rt_t2.datum_letters, vec!["A".to_string()]);
    assert_eq!(
        rt_t2.face_ids.len(),
        2,
        "Re-exported T2 must preserve BOTH Datum B half-cylinder faces natively in OCCT XCAF"
    );
    let rt_t3 = rt_xcaf
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "position" && (g.value_mm - 0.508).abs() < 1e-4)
        .expect("re-exported T3 position in XCAF");
    assert!(rt_t3.is_diametral);
    assert_eq!(rt_t3.datum_letters, vec!["A".to_string(), "B".to_string()]);
    assert_eq!(
        rt_t3.face_ids.len(),
        2,
        "Re-exported T3 must preserve BOTH Datum C half-cylinder faces natively in OCCT XCAF"
    );
    // Verify multi-face Datums A (2), B (2), C (2), D (4), E (4) also round-tripped in Part-21!
    for (letter, exp_cnt) in [("A", 2usize), ("B", 2), ("C", 2), ("D", 4), ("E", 4)] {
        let rt_d = rt_pmi
            .datums
            .iter()
            .find(|d| d.letter == letter)
            .unwrap_or_else(|| panic!("Re-exported Part-21 Datum {letter}"));
        assert_eq!(
            rt_d.target_face_entity_ids.len(),
            exp_cnt,
            "Re-exported Datum {letter} must preserve all {exp_cnt} multi-face members"
        );
    }

    // Lifecycle 3: TNP-Edit on live NIST FTC-07 solid (add a parametric ExtrudeCut pocket at
    // a clear interior region on bottom plane Y=-123.19 mm, away from Datum B/C/A bores!)
    // and verify `sync_pmi_bindings` preserves T2, T3, D1, and Datums A..E without scrambling!
    let mut edited_242 = doc_242.clone();
    let mut sk_edit = Sketch2D::new();
    sk_edit.add_circle(0.0, 0.0, 4.0, false);
    let f_sk_edit = edited_242.push_feature(
        "Sketch_LiveTnpEdit",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, -110.0),
            plane_feature_id: None,
            sketch: sk_edit,
        },
    );
    edited_242.push_feature(
        "Cut_LiveTnpEdit",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_edit,
            depth_mm: 20.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    let out_edited = edited_242.rebuild(0.5);
    assert!(
        !out_edited.has_errors(),
        "TNP-Edit on live FTC-07 failed: {:?}",
        out_edited.diagnostics
    );
    let vol_delta = mp_242.volume_mm3 - out_edited.mass_props.volume_mm3;
    assert!(
        vol_delta > 50.0,
        "Live TNP-Edit cut must actually modify solid geometry (vol_delta={vol_delta:.2} mm3)"
    );
    edited_242.sync_pmi_bindings(&out_edited.mesh, &out_edited.tnp_registry);
    let edited_t2 = edited_242
        .pmi_gdt
        .iter()
        .find(|g| g.symbol == GdtSymbol::Perpendicularity && (g.tolerance_mm - 0.381).abs() < 1e-4)
        .expect("T2 after TNP-Edit");
    assert_eq!(edited_t2.tnp_face_key.as_ref(), Some(&t2_tnp));
    let edited_t2_fid = edited_t2
        .target_face_id
        .expect("T2 face_id must survive TNP-Edit");
    let edited_t2_face = out_edited
        .mesh
        .faces
        .iter()
        .find(|f| f.id == edited_t2_fid)
        .expect("live T2 face after edit");
    println!(
        "[FTC-07 LIVE TNP-EDIT] t2_before_fid={} t2_after_fid={} after_face=(cyl={} r={:.4} cen={:?} norm={:?} area={:.3} int={})",
        t2_fid,
        edited_t2_fid,
        edited_t2_face.is_cylindrical,
        edited_t2_face.radius_mm,
        edited_t2_face.centroid,
        edited_t2_face.normal,
        edited_t2_face.area_mm2,
        edited_t2_face.is_internal
    );
    // OCCT boolean finalization unifies the 2 coaxial half-cylinders of Datum B (area 76.01 mm2 each)
    // into one 360-deg cylinder (area 152.01 mm2, renumbered fid 146 -> 147), and TNP merge-ancestry
    // tracks T2 directly to the exact Datum B bore at (-5.625, 0.350, +3.875) in = (-142.875, 8.890, +98.425) mm!
    assert!(edited_t2_face.is_cylindrical && edited_t2_face.is_internal);
    assert!((2.0 * edited_t2_face.radius_mm - 6.350).abs() < 1e-3);
    assert!((f64::from(edited_t2_face.centroid[0]) + 142.875).abs() < 0.1);
    assert!((f64::from(edited_t2_face.centroid[1]) - 8.890).abs() < 0.1);
    assert!((f64::from(edited_t2_face.centroid[2]) - 98.425).abs() < 0.1);
    assert!(
        edited_t2
            .target_face_signature
            .as_ref()
            .expect("refreshed T2 signature")
            .matches_live_face(edited_t2_face, char_len_242),
        "sync_pmi_bindings must refresh T2 FaceSignature onto the surviving Datum B cylinder"
    );
    assert!(
        t2_sig.is_cylindrical && (t2_sig.radius_mm - edited_t2_face.radius_mm).abs() < 1e-3,
        "pre-edit and post-edit Datum B radius must match exactly"
    );
    let edited_t3 = edited_242
        .pmi_gdt
        .iter()
        .find(|g| g.symbol == GdtSymbol::Position && (g.tolerance_mm - 0.508).abs() < 1e-4)
        .expect("T3 after TNP-Edit");
    assert_eq!(edited_t3.tnp_face_key.as_ref(), Some(&t3_tnp));
    assert!(edited_t3.target_face_id.is_some());
    let edited_d1 = edited_242
        .pmi_dimensions
        .iter()
        .find(|d| d.step_entity_id == 15130)
        .expect("D1 after TNP-Edit");
    assert!(
        edited_d1.target_face_id.is_some() && edited_d1.tnp_face_key.is_some(),
        "D1 must survive TNP-Edit with live face_id and TNP key"
    );
    assert_eq!(
        edited_d1.resolved_primary_members(),
        2,
        "D1 must retain 2/2 resolved member bindings through UnifySameDomain merge"
    );
    let edited_dat_b_scope = edited_242
        .pmi_datum_scopes
        .iter()
        .find(|s| s.letter == "B")
        .expect("Datum B scope after TNP-Edit");
    assert_eq!(
        edited_dat_b_scope.resolved_members, 2,
        "Datum B scope must retain 2/2 resolved member bindings after UnifySameDomain merge"
    );
    assert_eq!(
        edited_dat_b_scope.resolved_live_face_ids(),
        vec![edited_t2_fid],
        "Both merged Datum B half-cylinder keys must converge cleanly onto the unified 360-deg cylinder"
    );
    let _ = std::fs::remove_dir_all(&life_dir);

    // ------------------------------------------------------------------------
    // 3. Pure-Rust ISO 10303-242 Semantic PMI Extraction & Part-21 Graph Audit on FTC-07 AP242-e2
    // ------------------------------------------------------------------------
    let graph_242 = audit_step_part21_graph(&text_242);
    let pmi_242 = parse_step_ap242_semantic_pmi(&text_242);
    println!(
        "[FTC-07 AP242-e2 Part-21 Audit] entities={} dup_ids={} dangling_refs={} invalid_units={} \
         datums={} dims={} geom_tols={} pmi_with_faces={} pmi_without_faces={}",
        graph_242.total_entities,
        graph_242.duplicate_entity_ids.len(),
        graph_242.dangling_refs.len(),
        graph_242.invalid_unit_entities.len(),
        pmi_242.datums.len(),
        pmi_242.dimensions.len(),
        pmi_242.geom_tolerances.len(),
        graph_242.pmi_aspects_with_valid_faces,
        graph_242.pmi_aspects_without_faces
    );
    assert!(graph_242.has_iso_envelope && graph_242.is_ap242_mim_lf);
    assert!(graph_242.duplicate_entity_ids.is_empty());
    assert!(graph_242.dangling_refs.is_empty());
    assert!(pmi_242.is_ap242);
    assert_eq!(pmi_242.file_unit_name, "INCH");
    assert!((pmi_242.file_length_scale_mm.unwrap() - 25.4).abs() < 1e-9);

    // Verify all 5 Datums A, B, C, D, E with exact face counts
    assert_eq!(pmi_242.datums.len(), 5);
    let dat_a = pmi_242
        .datums
        .iter()
        .find(|d| d.letter == "A")
        .expect("Datum A");
    assert_eq!(dat_a.target_face_entity_ids.len(), 2);
    assert!(dat_a
        .target_faces
        .iter()
        .all(|f| f.surface_kind == StepPmiFaceSurfaceKind::Plane));

    let dat_b = pmi_242
        .datums
        .iter()
        .find(|d| d.letter == "B")
        .expect("Datum B");
    assert_eq!(dat_b.target_face_entity_ids.len(), 2);
    assert!(dat_b
        .target_faces
        .iter()
        .all(|f| f.surface_kind == StepPmiFaceSurfaceKind::Cylinder));
    assert!(
        (dat_b.target_faces[0].cylinder_diameter_mm.unwrap() - 6.35).abs() < 1e-4,
        "Datum B bore cylinder diameter must be 0.250 in = 6.350 mm"
    );

    // Verify all 17 dimensions (12 DIMENSIONAL_SIZE + 5 DIMENSIONAL_LOCATION),
    // explicitly checking NIST FSI Rev. D Element D1 (Ø.250 +.003/-.000 in on Datum B)
    // and Element D17 (R.012-.022 in).
    assert_eq!(pmi_242.dimensions.len(), 17);
    let dim_d1 = pmi_242
        .dimensions
        .iter()
        .find(|d| d.entity_id == 15130)
        .expect("NIST FTC-07 D1 (#15130)");
    assert_eq!(dim_d1.kind, StepPmiDimensionKind::Size);
    assert_eq!(dim_d1.name, "diameter");
    assert_eq!(dim_d1.unit_name, "INCH");
    assert!((dim_d1.nominal_native.unwrap() - 0.250).abs() < 1e-6);
    assert!((dim_d1.nominal_mm.unwrap() - 6.350).abs() < 1e-4);
    assert!((dim_d1.lower_tol_native.unwrap() - 0.0).abs() < 1e-6);
    assert!((dim_d1.upper_tol_native.unwrap() - 0.003).abs() < 1e-6);
    assert!((dim_d1.upper_tol_mm.unwrap() - 0.0762).abs() < 1e-4);
    assert_eq!(dim_d1.target_face_entity_ids, dat_b.target_face_entity_ids);

    let dim_d17 = pmi_242
        .dimensions
        .iter()
        .find(|d| d.entity_id == 16188)
        .expect("NIST FTC-07 D17 (#16188)");
    assert_eq!(dim_d17.name, "radius");
    assert!((dim_d17.lower_limit_native.unwrap() - 0.012).abs() < 1e-6);
    assert!((dim_d17.nominal_native.unwrap() - 0.017).abs() < 1e-6);
    assert!((dim_d17.upper_limit_native.unwrap() - 0.022).abs() < 1e-6);

    // Verify all 27 geometric tolerances, explicitly checking T2 (Perpendicularity Ø.015(P)|A on B),
    // T3 (Position Ø.020(P)|A|B on C), T8 (Flatness .01/Ø1.00 on F27), T9 (Parallelism .03|A on F27),
    // and T19 (General Profile .06|A|B|C on product shape).
    assert_eq!(pmi_242.geom_tolerances.len(), 27);
    let tol_t2 = pmi_242
        .geom_tolerances
        .iter()
        .find(|g| g.entity_id == 13984)
        .expect("NIST FTC-07 T2 Perpendicularity (#13984)");
    assert_eq!(tol_t2.kind, StepPmiGeomTolKind::Perpendicularity);
    assert_eq!(tol_t2.unit_name, "INCH");
    assert!((tol_t2.value_native - 0.015).abs() < 1e-6);
    assert!((tol_t2.value_mm - 0.381).abs() < 1e-4);
    assert!(tol_t2.is_diametral);
    assert_eq!(tol_t2.datum_letters, vec!["A".to_string()]);
    assert!(tol_t2.modifiers.iter().any(|m| m == "PROJECTED_ZONE"));
    assert_eq!(tol_t2.target_face_entity_ids, dat_b.target_face_entity_ids);

    let tol_t3 = pmi_242
        .geom_tolerances
        .iter()
        .find(|g| g.entity_id == 14025)
        .expect("NIST FTC-07 T3 Position (#14025)");
    assert_eq!(tol_t3.kind, StepPmiGeomTolKind::Position);
    assert!((tol_t3.value_mm - 0.508).abs() < 1e-4);
    assert!(tol_t3.is_diametral);
    assert_eq!(tol_t3.datum_letters, vec!["A".to_string(), "B".to_string()]);

    let tol_t8 = pmi_242
        .geom_tolerances
        .iter()
        .find(|g| g.entity_id == 14257)
        .expect("NIST FTC-07 T8 Flatness (#14257)");
    assert_eq!(tol_t8.kind, StepPmiGeomTolKind::Flatness);
    assert!((tol_t8.value_native - 0.01).abs() < 1e-6);
    assert!((tol_t8.value_mm - 0.254).abs() < 1e-4);
    assert_eq!(tol_t8.target_face_entity_ids, vec![10770]);

    let tol_t9 = pmi_242
        .geom_tolerances
        .iter()
        .find(|g| g.entity_id == 14290)
        .expect("NIST FTC-07 T9 Parallelism (#14290)");
    assert_eq!(tol_t9.kind, StepPmiGeomTolKind::Parallelism);
    assert!((tol_t9.value_mm - 0.762).abs() < 1e-4);
    assert_eq!(tol_t9.datum_letters, vec!["A".to_string()]);
    assert_eq!(tol_t9.target_face_entity_ids, vec![10770]);

    let tol_t19 = pmi_242
        .geom_tolerances
        .iter()
        .find(|g| g.entity_id == 13917)
        .expect("NIST FTC-07 T19 General Profile (#13917)");
    assert_eq!(tol_t19.kind, StepPmiGeomTolKind::ProfileOfSurface);
    assert!((tol_t19.value_mm - 1.524).abs() < 1e-4);
    assert_eq!(
        tol_t19.datum_letters,
        vec!["A".to_string(), "B".to_string(), "C".to_string()]
    );
    assert!(tol_t19.applies_to_product_shape);

    // ------------------------------------------------------------------------
    // 4. Independent OCCT STEPCAFControl_Reader XCAF cross-check on FTC-07 AP242-e2
    // ------------------------------------------------------------------------
    let xcaf_242 =
        inspect_step_xcaf_pmi(&ap242_path).expect("OCCT XCAF readback on FTC-07 AP242-e2");
    println!(
        "[FTC-07 AP242-e2 OCCT XCAF {}] roots={} faces={} datums={} dims={} geom_tols={}",
        xcaf_242.occt_version,
        xcaf_242.root_count,
        xcaf_242.root_face_count,
        xcaf_242.datums.len(),
        xcaf_242.dimensions.len(),
        xcaf_242.geom_tolerances.len()
    );
    assert_eq!(xcaf_242.root_face_count, 306);
    assert_eq!(xcaf_242.geom_tolerances.len(), 25);
    let xcaf_perp = xcaf_242
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "perpendicularity")
        .expect("OCCT XCAF perpendicularity");
    assert!((xcaf_perp.value_mm - 0.381).abs() < 1e-4);
    assert!(xcaf_perp.is_diametral);
    assert_eq!(xcaf_perp.datum_letters, vec!["A".to_string()]);
    assert_eq!(xcaf_perp.face_ids.len(), 2);

    let xcaf_para = xcaf_242
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "parallelism")
        .expect("OCCT XCAF parallelism");
    assert!((xcaf_para.value_mm - 0.762).abs() < 1e-4);
    assert_eq!(xcaf_para.datum_letters, vec!["A".to_string()]);
    assert_eq!(xcaf_para.face_ids.len(), 1);
}

#[test]
fn nist_ftc07_schema_ci_reproducible_inch_ap242_semantic_pmi_regression() {
    // 100% self-contained CI-reproducible NIST FTC-07-schema ISO 10303-242 Ed.2 fixture in INCH
    // units containing:
    // - CAx-IF Geometric Validation Properties (in inches via DERIVED_UNIT of CONVERSION_BASED_UNIT('INCH'))
    // - Composite DATUM_FEATUREs for Datum A (planar) and Datum B (Ø0.250 in cylinder)
    // - NIST FTC-07 D1 (`DIMENSIONAL_SIZE` Ø0.250 +0.003/-0.000 in)
    // - NIST FTC-07 D2 (`DIMENSIONAL_LOCATION` 0.30 ±0.02 in)
    // - NIST FTC-07 D17 (`DIMENSIONAL_SIZE` R0.012..0.022 in range)
    // - NIST FTC-07 T2 (`PERPENDICULARITY_TOLERANCE` Ø0.015(P) in | A)
    // - NIST FTC-07 T8 (`FLATNESS_TOLERANCE` 0.010 in / Ø1.00 in circular defined area unit)
    // - NIST FTC-07 T9 (`PARALLELISM_TOLERANCE` 0.030 in | A)
    let fixture = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('Self-contained NIST FTC-07 schema regression fixture (public-domain NIST MBE PMI schema)'),'2;1');
FILE_NAME('nist_ftc07_ci_fixture.stp','2026-01-01T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF { 1 0 10303 442 3 1 4 }'));
ENDSEC;
DATA;
#1 = APPLICATION_CONTEXT('managed model based 3d engineering');
#2 = PRODUCT_CONTEXT('',#1,'mechanical');
#3 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#4 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#3);
#5 = DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);
#6 = ( CONVERSION_BASED_UNIT('INCH',#4) LENGTH_UNIT() NAMED_UNIT(#5) );
#7 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#8 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#6,#7)) REPRESENTATION_CONTEXT('','3D') );
#11 = PRODUCT('FTC07_CI','FTC07_CI','',(#2));
#12 = PRODUCT_DEFINITION_FORMATION('','',#11);
#13 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#14 = PRODUCT_DEFINITION('design','',#12,#13);
#15 = PRODUCT_DEFINITION_SHAPE('','',#14);
#20 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(#21),#8);
#21 = MANIFOLD_SOLID_BREP('Solid1',#22);
#22 = CLOSED_SHELL('',(#100,#110,#120,#130));
#95 = CARTESIAN_POINT('',(0.0,0.5,0.0));
#96 = DIRECTION('',(0.0,1.0,0.0));
#97 = DIRECTION('',(0.0,0.0,1.0));
#98 = AXIS2_PLACEMENT_3D('',#95,#96,#97);
#99 = PLANE('',#98);
#100 = ADVANCED_FACE('DatumA_Top',(),#99,.T.);
#105 = CARTESIAN_POINT('',(-5.625,0.35,3.875));
#106 = DIRECTION('',(0.0,1.0,0.0));
#107 = DIRECTION('',(1.0,0.0,0.0));
#108 = AXIS2_PLACEMENT_3D('',#105,#106,#107);
#109 = CYLINDRICAL_SURFACE('',#108,0.125);
#110 = ADVANCED_FACE('DatumB_Hole',(),#109,.F.);
#115 = CARTESIAN_POINT('',(0.0,-4.55,0.0));
#116 = DIRECTION('',(0.0,1.0,0.0));
#117 = DIRECTION('',(0.0,0.0,1.0));
#118 = AXIS2_PLACEMENT_3D('',#115,#116,#117);
#119 = PLANE('',#118);
#120 = ADVANCED_FACE('F27_BottomInside',(),#119,.T.);
#125 = CARTESIAN_POINT('',(0.0,0.2,0.0));
#126 = DIRECTION('',(0.0,1.0,0.0));
#127 = DIRECTION('',(1.0,0.0,0.0));
#128 = AXIS2_PLACEMENT_3D('',#125,#126,#127);
#129 = TOROIDAL_SURFACE('',#128,0.5,0.017);
#130 = ADVANCED_FACE('F51_GrooveFillet',(),#129,.T.);
#200 = DERIVED_UNIT_ELEMENT(#6,2.0);
#201 = DERIVED_UNIT((#200));
#202 = DERIVED_UNIT_ELEMENT(#6,3.0);
#203 = DERIVED_UNIT((#202));
#204 = CARTESIAN_POINT('centre point',(0.0302177316,-2.5415861506,0.00138317));
#205 = MEASURE_REPRESENTATION_ITEM('surface area measure',AREA_MEASURE(606.626874),#201);
#206 = MEASURE_REPRESENTATION_ITEM('volume measure',VOLUME_MEASURE(105.34209),#203);
#207 = PROPERTY_DEFINITION('geometric validation property','',#15);
#208 = REPRESENTATION('',(#204,#205,#206),#8);
#209 = PROPERTY_DEFINITION_REPRESENTATION(#207,#208);
#300 = DATUM('',$,#15,.F.,'A');
#301 = ( COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('Simple Datum.1','multiple elements',#15,.T.) );
#302 = SHAPE_ASPECT('F1.1',$,#15,.T.);
#303 = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#302,#20,#100);
#304 = SHAPE_ASPECT_RELATIONSHIP('Simple Datum.1','',#301,#302);
#305 = SHAPE_ASPECT_RELATIONSHIP('Simple Datum.1',$,#301,#300);
#310 = DATUM('',$,#15,.F.,'B');
#311 = ( COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('Simple Datum.2','unified geometric item',#15,.T.) );
#312 = SHAPE_ASPECT('F3',$,#15,.T.);
#313 = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#312,#20,#110);
#314 = SHAPE_ASPECT_RELATIONSHIP('Simple Datum.2','',#311,#312);
#315 = SHAPE_ASPECT_RELATIONSHIP('Simple Datum.2',$,#311,#310);
#320 = SHAPE_ASPECT('Flatness.1',$,#15,.T.);
#321 = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#320,#20,#120);
#325 = SHAPE_ASPECT('GrooveRadii',$,#15,.T.);
#326 = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#325,#20,#130);
#400 = DATUM_REFERENCE_COMPARTMENT('',$,#15,.F.,#300,$);
#401 = DATUM_SYSTEM('',$,#15,.F.,(#400));
#410 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.015),#6);
#411 = PERPENDICULARITY_TOLERANCE('Perpendicularity.1','',#410,#311,(#401));
#412 = TOLERANCE_ZONE_FORM('cylindrical or circular');
#413 = TOLERANCE_ZONE('',$,#15,.F.,(#411),#412);
#414 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.425),#6);
#415 = PROJECTED_ZONE_DEFINITION(#413,(),#302,#414);
#420 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.01),#6);
#421 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.0),#6);
#422 = ( FLATNESS_TOLERANCE() GEOMETRIC_TOLERANCE('Flatness.1','',#420,#320) GEOMETRIC_TOLERANCE_WITH_DEFINED_AREA_UNIT(.CIRCULAR.,$) GEOMETRIC_TOLERANCE_WITH_DEFINED_UNIT(#421) );
#430 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.03),#6);
#431 = PARALLELISM_TOLERANCE('Parallelism.1','',#430,#320,(#401));
#500 = DIMENSIONAL_SIZE(#311,'diameter');
#501 = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(0.25),#6) REPRESENTATION_ITEM('nominal value') );
#502 = SHAPE_DIMENSION_REPRESENTATION('',(#501),#8);
#503 = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#500,#502);
#504 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0),#6);
#505 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.003),#6);
#506 = TOLERANCE_VALUE(#504,#505);
#507 = PLUS_MINUS_TOLERANCE(#506,#500);
#510 = DIMENSIONAL_LOCATION('linear distance','',#302,#320);
#511 = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(0.30),#6) REPRESENTATION_ITEM('nominal value') );
#512 = SHAPE_DIMENSION_REPRESENTATION('',(#511),#8);
#513 = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#510,#512);
#514 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(-0.02),#6);
#515 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.02),#6);
#516 = TOLERANCE_VALUE(#514,#515);
#517 = PLUS_MINUS_TOLERANCE(#516,#510);
#520 = DIMENSIONAL_SIZE(#325,'radius');
#521 = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(0.012),#6) REPRESENTATION_ITEM('lower limit') );
#522 = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(0.017),#6) REPRESENTATION_ITEM('nominal value') );
#523 = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(0.022),#6) REPRESENTATION_ITEM('upper limit') );
#524 = SHAPE_DIMENSION_REPRESENTATION('',(#521,#522,#523),#8);
#525 = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#520,#524);
ENDSEC;
END-ISO-10303-21;
"#;

    let audit = audit_step_part21_graph(fixture);
    assert!(audit.has_iso_envelope && audit.is_ap242_mim_lf);
    assert!(
        audit.dangling_refs.is_empty(),
        "dangling refs: {:?}",
        audit.dangling_refs
    );
    assert!(audit.duplicate_entity_ids.is_empty());
    assert!(audit.invalid_unit_entities.is_empty());
    assert!(
        audit.issues.is_empty(),
        "Part-21 issues: {:?}",
        audit.issues
    );
    assert_eq!(audit.gvp_property_count, 3);

    // CAx-IF GVP check in inches -> mm against NIST FTC-07 reference values
    let gvp = verify_step_validation_properties(
        fixture,
        NIST_FTC07_REF_VOL_IN3 * IN3_TO_MM3,
        NIST_FTC07_REF_AREA_IN2 * IN2_TO_MM2,
        [
            NIST_FTC07_REF_COG_IN[0] * INCH_TO_MM,
            NIST_FTC07_REF_COG_IN[1] * INCH_TO_MM,
            NIST_FTC07_REF_COG_IN[2] * INCH_TO_MM,
        ],
        311.6,
        CAXIF_DEFAULT_REL_TOL,
    );
    assert_eq!(gvp.status, StepValidationStatus::Verified);
    assert_eq!(gvp.checked_count, 3);

    let pmi = parse_step_ap242_semantic_pmi(fixture);
    assert!(pmi.is_ap242);
    assert_eq!(pmi.file_unit_name, "INCH");
    assert_eq!(pmi.datums.len(), 2);
    assert_eq!(pmi.dimensions.len(), 3);
    assert_eq!(pmi.geom_tolerances.len(), 3);

    let d1 = pmi
        .dimensions
        .iter()
        .find(|d| d.entity_id == 500)
        .expect("D1");
    assert_eq!(d1.kind, StepPmiDimensionKind::Size);
    assert!((d1.nominal_mm.unwrap() - 6.35).abs() < 1e-6);
    assert!((d1.upper_tol_mm.unwrap() - 0.0762).abs() < 1e-6);
    assert_eq!(d1.target_face_entity_ids, vec![110]);
    assert_eq!(
        d1.target_faces[0].surface_kind,
        StepPmiFaceSurfaceKind::Cylinder
    );

    let d2 = pmi
        .dimensions
        .iter()
        .find(|d| d.entity_id == 510)
        .expect("D2");
    assert_eq!(d2.kind, StepPmiDimensionKind::Location);
    assert!((d2.nominal_mm.unwrap() - 7.62).abs() < 1e-6);
    assert!((d2.lower_tol_mm.unwrap() + 0.508).abs() < 1e-6);
    assert!((d2.upper_tol_mm.unwrap() - 0.508).abs() < 1e-6);
    assert_eq!(d2.target_face_entity_ids, vec![100]);
    assert_eq!(d2.secondary_face_entity_ids, vec![120]);

    let d17 = pmi
        .dimensions
        .iter()
        .find(|d| d.entity_id == 520)
        .expect("D17");
    assert!((d17.lower_limit_mm.unwrap() - 0.3048).abs() < 1e-6);
    assert!((d17.upper_limit_mm.unwrap() - 0.5588).abs() < 1e-6);

    let t2 = pmi
        .geom_tolerances
        .iter()
        .find(|g| g.entity_id == 411)
        .expect("T2");
    assert_eq!(t2.kind, StepPmiGeomTolKind::Perpendicularity);
    assert!((t2.value_mm - 0.381).abs() < 1e-6);
    assert!(t2.is_diametral);
    assert_eq!(t2.datum_letters, vec!["A".to_string()]);
    assert!(t2.modifiers.iter().any(|m| m == "PROJECTED_ZONE"));
    assert_eq!(t2.target_face_entity_ids, vec![110]);

    let t8 = pmi
        .geom_tolerances
        .iter()
        .find(|g| g.entity_id == 422)
        .expect("T8");
    assert_eq!(t8.kind, StepPmiGeomTolKind::Flatness);
    assert!((t8.value_mm - 0.254).abs() < 1e-6);
    assert!(t8.modifiers.iter().any(|m| m == "DEFINED_AREA_UNIT"));
    assert_eq!(t8.target_face_entity_ids, vec![120]);

    let t9 = pmi
        .geom_tolerances
        .iter()
        .find(|g| g.entity_id == 431)
        .expect("T9");
    assert_eq!(t9.kind, StepPmiGeomTolKind::Parallelism);
    assert!((t9.value_mm - 0.762).abs() < 1e-6);
    assert_eq!(t9.datum_letters, vec!["A".to_string()]);
    assert_eq!(t9.target_face_entity_ids, vec![120]);
}

#[test]
fn hainbuch_ap242_export_independent_part21_and_occt_xcaf_roundtrip_audit() {
    // Build a precision machined datum block (80 x 30 x 50 mm) with an internal Ø16 mm through-bore.
    let mut doc = PartDocument::empty("Hainbuch_AP242_Interop_Audit_Block");
    let mut sk_base = Sketch2D::new();
    sk_base.add_constrained_rect(-40.0, -25.0, 80.0, 50.0);
    let f_sk_base = doc.push_feature(
        "Sketch_Base",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_base,
        },
    );
    doc.push_feature(
        "Extrude_Block",
        FeatureKind::ExtrudeBoss {
            sketch_id: f_sk_base,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_bore = Sketch2D::new();
    sk_bore.add_circle(0.0, 0.0, 8.0, false);
    let f_sk_bore = doc.push_feature(
        "Sketch_Bore",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_bore,
        },
    );
    doc.push_feature(
        "Cut_Bore_D16",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_bore,
            depth_mm: 40.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );

    let out = doc.rebuild(0.25);
    assert!(
        !out.has_errors(),
        "Part rebuild failed: {:?}",
        out.diagnostics
    );
    let solid = out.solid.as_ref().expect("part solid");

    // Pick deterministic orthogonal datum planes A (Y=0 bottom), B (X=-40 side), C (Z=-25 side),
    // opposite plane D (X=+40 side), and the internal Ø16 mm cylindrical bore.
    let face_a = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.95)
        .expect("Datum A plane (-Y)");
    let face_b = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[0] < -0.95)
        .expect("Datum B plane (-X)");
    let face_c = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[2] < -0.95)
        .expect("Datum C plane (-Z)");
    let face_opp_b = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[0] > 0.95)
        .expect("Parallelism target plane (+X)");
    let face_bore = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && (f.radius_mm - 8.0).abs() < 0.1)
        .expect("Ø16 mm internal bore");

    doc.pmi_datums.extend([
        DatumTag {
            letter: "A".into(),
            x_mm: 20.0,
            y_mm: 20.0,
            target_face_id: Some(face_a.id),
            ..Default::default()
        },
        DatumTag {
            letter: "B".into(),
            x_mm: 40.0,
            y_mm: 20.0,
            target_face_id: Some(face_b.id),
            ..Default::default()
        },
        DatumTag {
            letter: "C".into(),
            x_mm: 60.0,
            y_mm: 20.0,
            target_face_id: Some(face_c.id),
            ..Default::default()
        },
    ]);
    doc.pmi_gdt.extend([
        GdtCallout {
            symbol: GdtSymbol::Flatness,
            tolerance_mm: 0.015,
            datum: String::new(),
            note: "Auflageflaeche A".into(),
            target_face_id: Some(face_a.id),
            ..Default::default()
        },
        GdtCallout {
            symbol: GdtSymbol::Perpendicularity,
            tolerance_mm: 0.025,
            datum: "A".into(),
            note: "Bezugsflaeche B senkrecht A".into(),
            target_face_id: Some(face_b.id),
            ..Default::default()
        },
        GdtCallout {
            symbol: GdtSymbol::Position,
            tolerance_mm: 0.040,
            datum: "A|B|C".into(),
            note: "Bohrung Ø16 Position".into(),
            target_face_id: Some(face_bore.id),
            ..Default::default()
        },
        GdtCallout {
            symbol: GdtSymbol::Parallelism,
            tolerance_mm: 0.030,
            datum: "B|A".into(),
            note: "Gegenflaeche parallel B|A".into(),
            target_face_id: Some(face_opp_b.id),
            ..Default::default()
        },
    ]);
    doc.sync_pmi_bindings(&out.mesh, &out.tnp_registry);

    let drw_cfg = DrawingDocument::for_part(&doc);
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &drw_cfg,
    );
    let step_path = std::env::temp_dir().join(format!(
        "hainbuch_nist_audit_ap242_{}.step",
        std::process::id()
    ));
    let pmi_json_path = step_path.with_extension("pmi.json");

    let export_rep =
        export_step_ap242_with_pmi_verified(solid, &drw, &step_path, Some(&out.tnp_registry), true)
            .expect("strict TNP AP242 semantic PMI export");
    assert_eq!(export_rep.bound_datum_count, 3);
    assert_eq!(export_rep.bound_gdt_count, 4);
    assert_eq!(export_rep.unbound_count, 0);
    assert!(export_rep
        .bindings
        .iter()
        .all(|b| b.binding_source == StepPmiBindingSource::ExplicitTnp));

    let step_txt = std::fs::read_to_string(&step_path).expect("read exported AP242 STEP");

    // ------------------------------------------------------------------------
    // Verification 1: Strict ISO 10303-21 / AP242 Part-21 Entity-Graph Audit
    // ------------------------------------------------------------------------
    let graph = audit_step_part21_graph(&step_txt);
    println!(
        "[Hainbuch AP242 Export Graph] schemas={:?} entities={} dup_ids={} dangling_refs={} \
         invalid_units={} datums={} datum_features={} datum_systems={} geom_tols={} \
         pmi_with_faces={} pmi_without_faces={} gvp={}",
        graph.schema_names,
        graph.total_entities,
        graph.duplicate_entity_ids.len(),
        graph.dangling_refs.len(),
        graph.invalid_unit_entities.len(),
        graph.datum_count,
        graph.datum_feature_count,
        graph.datum_system_count,
        graph.geom_tolerance_count,
        graph.pmi_aspects_with_valid_faces,
        graph.pmi_aspects_without_faces,
        graph.gvp_property_count
    );
    assert!(graph.has_iso_envelope && graph.has_header_section && graph.has_data_section);
    assert!(graph.is_ap242_mim_lf);
    assert!(graph.duplicate_entity_ids.is_empty());
    assert!(
        graph.dangling_refs.is_empty(),
        "Hainbuch AP242 export must have zero dangling #id refs: {:?}",
        graph.dangling_refs
    );
    assert!(
        graph.invalid_unit_entities.is_empty(),
        "Hainbuch AP242 export must have zero invalid unit entities: {:?}",
        graph.invalid_unit_entities
    );
    assert!(
        graph.issues.is_empty(),
        "Part-21 audit issues: {:?}",
        graph.issues
    );
    assert_eq!(graph.solid_count, 1);
    assert_eq!(graph.closed_shell_count, 1);
    assert_eq!(graph.open_shell_count, 0);
    assert_eq!(graph.datum_count, 3);
    assert_eq!(graph.datum_feature_count, 3);
    assert_eq!(graph.datum_system_count, 3);
    assert_eq!(graph.geom_tolerance_count, 4);
    assert_eq!(graph.pmi_aspects_without_faces, 0);

    // ------------------------------------------------------------------------
    // Verification 2: Pure-Rust ISO 10303-242 Semantic PMI Extraction
    // ------------------------------------------------------------------------
    let pmi = parse_step_ap242_semantic_pmi(&step_txt);
    assert!(pmi.is_ap242);
    assert_eq!(pmi.file_unit_name, "mm");
    assert_eq!(pmi.datums.len(), 3);
    for letter in ["A", "B", "C"] {
        let d = pmi
            .datums
            .iter()
            .find(|d| d.letter == letter)
            .unwrap_or_else(|| panic!("Missing Datum {letter} in exported AP242"));
        assert_eq!(d.target_face_entity_ids.len(), 1);
        assert_eq!(
            d.target_faces[0].surface_kind,
            StepPmiFaceSurfaceKind::Plane
        );
    }

    assert_eq!(pmi.geom_tolerances.len(), 4);
    let gt_flat = pmi
        .geom_tolerances
        .iter()
        .find(|g| g.kind == StepPmiGeomTolKind::Flatness)
        .expect("exported Flatness");
    assert_eq!(gt_flat.unit_name, "mm");
    assert!((gt_flat.value_mm - 0.015).abs() < 1e-6);
    assert!(gt_flat.datum_letters.is_empty());
    assert_eq!(
        gt_flat.target_faces[0].surface_kind,
        StepPmiFaceSurfaceKind::Plane
    );

    let gt_perp = pmi
        .geom_tolerances
        .iter()
        .find(|g| g.kind == StepPmiGeomTolKind::Perpendicularity)
        .expect("exported Perpendicularity");
    assert_eq!(gt_perp.unit_name, "mm");
    assert!((gt_perp.value_mm - 0.025).abs() < 1e-6);
    assert_eq!(gt_perp.datum_letters, vec!["A".to_string()]);
    assert_eq!(
        gt_perp.target_faces[0].surface_kind,
        StepPmiFaceSurfaceKind::Plane
    );

    let gt_pos = pmi
        .geom_tolerances
        .iter()
        .find(|g| g.kind == StepPmiGeomTolKind::Position)
        .expect("exported Position");
    assert_eq!(gt_pos.unit_name, "mm");
    assert!((gt_pos.value_mm - 0.040).abs() < 1e-6);
    assert!(gt_pos.is_diametral);
    assert_eq!(
        gt_pos.datum_letters,
        vec!["A".to_string(), "B".to_string(), "C".to_string()]
    );
    assert_eq!(
        gt_pos.target_faces[0].surface_kind,
        StepPmiFaceSurfaceKind::Cylinder
    );
    assert!((gt_pos.target_faces[0].cylinder_diameter_mm.unwrap() - 16.0).abs() < 1e-4);

    let gt_para = pmi
        .geom_tolerances
        .iter()
        .find(|g| g.kind == StepPmiGeomTolKind::Parallelism)
        .expect("exported Parallelism");
    assert_eq!(gt_para.unit_name, "mm");
    assert!((gt_para.value_mm - 0.030).abs() < 1e-6);
    assert_eq!(
        gt_para.datum_letters,
        vec!["B".to_string(), "A".to_string()]
    );
    assert_eq!(
        gt_para.target_faces[0].surface_kind,
        StepPmiFaceSurfaceKind::Plane
    );

    // ------------------------------------------------------------------------
    // Verification 3: Independent OCCT STEPCAFControl_Reader XCAF Round-Trip Readback
    // ------------------------------------------------------------------------
    let xcaf = inspect_step_xcaf_pmi(&step_path).expect("OCCT XCAF readback");
    println!(
        "[Hainbuch AP242 Export OCCT XCAF {}] roots={} faces={} datums={} geom_tols={:?}",
        xcaf.occt_version,
        xcaf.root_count,
        xcaf.root_face_count,
        xcaf.datums.len(),
        xcaf.geom_tolerances
    );
    assert_eq!(xcaf.root_count, 1);
    assert_eq!(xcaf.root_face_count, out.mesh.faces.len());
    assert_eq!(xcaf.geom_tolerances.len(), 4);

    let x_flat = xcaf
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "flatness")
        .expect("XCAF flatness");
    assert!((x_flat.value_mm - 0.015).abs() < 1e-6);
    assert!(!x_flat.is_diametral);
    assert!(x_flat.datum_letters.is_empty());
    assert_eq!(x_flat.face_ids.len(), 1);

    let x_perp = xcaf
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "perpendicularity")
        .expect("XCAF perpendicularity");
    assert!((x_perp.value_mm - 0.025).abs() < 1e-6);
    assert_eq!(x_perp.datum_letters, vec!["A".to_string()]);
    assert_eq!(x_perp.face_ids.len(), 1);

    let x_pos = xcaf
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "position")
        .expect("XCAF position");
    assert!((x_pos.value_mm - 0.040).abs() < 1e-6);
    assert!(x_pos.is_diametral);
    assert_eq!(
        x_pos.datum_letters,
        vec!["A".to_string(), "B".to_string(), "C".to_string()]
    );
    assert_eq!(x_pos.face_ids.len(), 1);

    let x_para = xcaf
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "parallelism")
        .expect("XCAF parallelism");
    assert!((x_para.value_mm - 0.030).abs() < 1e-6);
    assert_eq!(x_para.datum_letters, vec!["B".to_string(), "A".to_string()]);
    assert_eq!(x_para.face_ids.len(), 1);

    // ------------------------------------------------------------------------
    // Verification 4: Desktop STEP Re-Import & CAx-IF GVP Injection Check
    // ------------------------------------------------------------------------
    let (_re_doc, re_out) = import_via_desktop_pipeline(&step_path);
    assert!(!re_out.has_errors());
    let re_solid = re_out.solid.as_ref().expect("reimported solid");
    let re_audit = re_solid.validate_geometry_report();
    assert!(re_audit.is_valid && re_audit.open_shell_count == 0);
    let orig_mp = solid.mass_properties();
    let re_mp = re_solid.mass_properties();
    assert!((re_mp.volume_mm3 - orig_mp.volume_mm3).abs() / orig_mp.volume_mm3 < 1e-5);
    assert!(
        (re_mp.surface_area_mm2 - orig_mp.surface_area_mm2).abs() / orig_mp.surface_area_mm2 < 1e-5
    );

    // Transparently verify that `export_step_ap242_with_pmi_verified` does not yet auto-inject GVP,
    // and that injecting CAx-IF GVP preserves zero dangling refs and passes Verified status.
    let gvp_before = verify_step_validation_properties(
        &step_txt,
        re_mp.volume_mm3,
        re_mp.surface_area_mm2,
        re_mp.center_of_mass,
        80.0,
        CAXIF_DEFAULT_REL_TOL,
    );
    assert_eq!(gvp_before.status, StepValidationStatus::NotPresent);

    let with_gvp = inject_step_validation_properties(
        &step_txt,
        orig_mp.volume_mm3,
        orig_mp.surface_area_mm2,
        orig_mp.center_of_mass,
    )
    .expect("inject CAx-IF GVP");
    let graph_with_gvp = audit_step_part21_graph(&with_gvp);
    assert!(graph_with_gvp.dangling_refs.is_empty());
    assert_eq!(graph_with_gvp.gvp_property_count, 3);
    let gvp_after = verify_step_validation_properties(
        &with_gvp,
        re_mp.volume_mm3,
        re_mp.surface_area_mm2,
        re_mp.center_of_mass,
        80.0,
        CAXIF_DEFAULT_REL_TOL,
    );
    assert_eq!(gvp_after.status, StepValidationStatus::Verified);

    let _ = std::fs::remove_file(&step_path);
    let _ = std::fs::remove_file(&pmi_json_path);
}

#[test]
fn desktop_step_import_path_checks_caxif_gvp_and_surfaces_discrepancy_warnings() {
    let solid = BrepSolid::make_box([50.0, 25.0, 40.0], [0.0, 0.0, 0.0]).expect("box");
    let mp = solid.mass_properties();
    let ok_path = std::env::temp_dir().join(format!(
        "hainbuch_desktop_gvp_ok_{}.step",
        std::process::id()
    ));
    let bad_path = std::env::temp_dir().join(format!(
        "hainbuch_desktop_gvp_bad_{}.step",
        std::process::id()
    ));

    solid.export_step_ap242(&ok_path).expect("export base STEP");
    let raw_step = std::fs::read_to_string(&ok_path).expect("read raw STEP");
    let ok_gvp = inject_step_validation_properties(
        &raw_step,
        mp.volume_mm3,
        mp.surface_area_mm2,
        mp.center_of_mass,
    )
    .expect("inject valid GVP");
    std::fs::write(&ok_path, &ok_gvp).expect("write valid GVP STEP");

    // Perturb stated volume by +5% to verify Desktop import path emits a CAx-IF Discrepancy warning.
    let bad_gvp = inject_step_validation_properties(
        &raw_step,
        mp.volume_mm3 * 1.05,
        mp.surface_area_mm2,
        mp.center_of_mass,
    )
    .expect("inject perturbed GVP");
    std::fs::write(&bad_path, &bad_gvp).expect("write perturbed GVP STEP");

    let (_doc_ok, out_ok) = import_via_desktop_pipeline(&ok_path);
    assert!(!out_ok.has_errors());
    assert!(
        out_ok.diagnostics.is_empty(),
        "Matching GVP should emit zero warnings, got: {:?}",
        out_ok.diagnostics
    );

    let (_doc_bad, out_bad) = import_via_desktop_pipeline(&bad_path);
    assert!(!out_bad.has_errors());
    assert!(
        out_bad
            .diagnostics
            .iter()
            .any(|d| d.message.contains("CAx-IF") && d.message.contains("ABWEICHUNG")),
        "Perturbed GVP must emit CAx-IF discrepancy warning via Desktop import path, got: {:?}",
        out_bad.diagnostics
    );

    let _ = std::fs::remove_file(&ok_path);
    let _ = std::fs::remove_file(&bad_path);
}

fn inject_open_surface_patch_into_step(
    step_txt: &str,
    model_name: &str,
    x0: f64,
    y0: f64,
    z0: f64,
    w: f64,
    h: f64,
) -> String {
    let mut max_id = 0u64;
    let mut pds_id = 0u64;
    let mut ctx_id = 0u64;
    for stmt in step_txt.split(';') {
        let t = stmt.trim();
        if let Some(rest) = t.strip_prefix('#') {
            if let Some(eq) = rest.find('=') {
                if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                    max_id = max_id.max(id);
                    let rhs = rest[eq + 1..].trim();
                    if rhs.starts_with("PRODUCT_DEFINITION_SHAPE(") && pds_id == 0 {
                        pds_id = id;
                    }
                    if rhs.contains("GEOMETRIC_REPRESENTATION_CONTEXT")
                        && rhs.contains("GLOBAL_UNIT_ASSIGNED_CONTEXT")
                        && ctx_id == 0
                    {
                        ctx_id = id;
                    }
                }
            }
        }
    }
    assert!(pds_id > 0 && ctx_id > 0);
    let b = max_id + 100;
    let x1 = x0 + w;
    let z1 = z0 + h;
    let block = format!(
        "#{0} = CARTESIAN_POINT('',({x0:.6},{y0:.6},{z0:.6}));\n\
         #{1} = CARTESIAN_POINT('',({x1:.6},{y0:.6},{z0:.6}));\n\
         #{2} = CARTESIAN_POINT('',({x1:.6},{y0:.6},{z1:.6}));\n\
         #{3} = CARTESIAN_POINT('',({x0:.6},{y0:.6},{z1:.6}));\n\
         #{4} = VERTEX_POINT('',#{0});\n\
         #{5} = VERTEX_POINT('',#{1});\n\
         #{6} = VERTEX_POINT('',#{2});\n\
         #{7} = VERTEX_POINT('',#{3});\n\
         #{8} = DIRECTION('',(1.,0.,0.));\n\
         #{9} = DIRECTION('',(0.,0.,1.));\n\
         #{10} = DIRECTION('',(-1.,0.,0.));\n\
         #{11} = DIRECTION('',(0.,0.,-1.));\n\
         #{12} = VECTOR('',#{8},1.);\n\
         #{13} = VECTOR('',#{9},1.);\n\
         #{14} = VECTOR('',#{10},1.);\n\
         #{15} = VECTOR('',#{11},1.);\n\
         #{16} = LINE('',#{0},#{12});\n\
         #{17} = LINE('',#{1},#{13});\n\
         #{18} = LINE('',#{2},#{14});\n\
         #{19} = LINE('',#{3},#{15});\n\
         #{20} = EDGE_CURVE('',#{4},#{5},#{16},.T.);\n\
         #{21} = EDGE_CURVE('',#{5},#{6},#{17},.T.);\n\
         #{22} = EDGE_CURVE('',#{6},#{7},#{18},.T.);\n\
         #{23} = EDGE_CURVE('',#{7},#{4},#{19},.T.);\n\
         #{24} = ORIENTED_EDGE('',*,*,#{20},.T.);\n\
         #{25} = ORIENTED_EDGE('',*,*,#{21},.T.);\n\
         #{26} = ORIENTED_EDGE('',*,*,#{22},.T.);\n\
         #{27} = ORIENTED_EDGE('',*,*,#{23},.T.);\n\
         #{28} = EDGE_LOOP('',(#{24},#{25},#{26},#{27}));\n\
         #{29} = FACE_OUTER_BOUND('',#{28},.T.);\n\
         #{30} = DIRECTION('',(0.,1.,0.));\n\
         #{31} = AXIS2_PLACEMENT_3D('',#{0},#{30},#{8});\n\
         #{32} = PLANE('',#{31});\n\
         #{33} = ADVANCED_FACE('',(#{29}),#{32},.T.);\n\
         #{34} = OPEN_SHELL('',(#{33}));\n\
         #{35} = SHELL_BASED_SURFACE_MODEL('{model_name}',(#{34}));\n\
         #{36} = MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#{35}),#{ctx_id});\n\
         #{37} = SHAPE_DEFINITION_REPRESENTATION(#{pds_id},#{36});\n",
        b,
        b + 1,
        b + 2,
        b + 3,
        b + 4,
        b + 5,
        b + 6,
        b + 7,
        b + 8,
        b + 9,
        b + 10,
        b + 11,
        b + 12,
        b + 13,
        b + 14,
        b + 15,
        b + 16,
        b + 17,
        b + 18,
        b + 19,
        b + 20,
        b + 21,
        b + 22,
        b + 23,
        b + 24,
        b + 25,
        b + 26,
        b + 27,
        b + 28,
        b + 29,
        b + 30,
        b + 31,
        b + 32,
        b + 33,
        b + 34,
        b + 35,
        b + 36,
        b + 37,
    );
    let pos = step_txt.rfind("ENDSEC;").expect("DATA ENDSEC;");
    let mut out = String::with_capacity(step_txt.len() + block.len() + 8);
    out.push_str(&step_txt[..pos]);
    out.push_str(&block);
    out.push_str(&step_txt[pos..]);
    out
}

#[test]
fn ci_reproducible_shell_only_multi_solid_and_ambiguous_mixed_step_import() {
    let tmp = std::env::temp_dir().join(format!("hainbuch_ci_step_modes_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).expect("create temp dir");

    // 1. Shell-only STEP (0 solids, 1 open shell) -> preserved cleanly via Desktop eval pipeline!
    let shell_step = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('CI shell-only STEP'),'2;1');
FILE_NAME('ci_shell_only.stp','2026-01-01T00:00:00',(''),(''),'','','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = APPLICATION_CONTEXT('managed model based 3d engineering');
#2 = PRODUCT_CONTEXT('',#1,'mechanical');
#3 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#4 = ( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) );
#5 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#3,#4)) REPRESENTATION_CONTEXT('','3D') );
#6 = PRODUCT('ShellOnly','ShellOnly','',(#2));
#7 = PRODUCT_DEFINITION_FORMATION('','',#6);
#8 = PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
#9 = PRODUCT_DEFINITION('design','',#7,#8);
#10 = PRODUCT_DEFINITION_SHAPE('','',#9);
#20 = CARTESIAN_POINT('',(0.,0.,0.));
#21 = CARTESIAN_POINT('',(40.,0.,0.));
#22 = CARTESIAN_POINT('',(40.,0.,25.));
#23 = CARTESIAN_POINT('',(0.,0.,25.));
#24 = VERTEX_POINT('',#20);
#25 = VERTEX_POINT('',#21);
#26 = VERTEX_POINT('',#22);
#27 = VERTEX_POINT('',#23);
#28 = DIRECTION('',(1.,0.,0.));
#29 = DIRECTION('',(0.,0.,1.));
#30 = DIRECTION('',(-1.,0.,0.));
#31 = DIRECTION('',(0.,0.,-1.));
#32 = VECTOR('',#28,1.);
#33 = VECTOR('',#29,1.);
#34 = VECTOR('',#30,1.);
#35 = VECTOR('',#31,1.);
#36 = LINE('',#20,#32);
#37 = LINE('',#21,#33);
#38 = LINE('',#22,#34);
#39 = LINE('',#23,#35);
#40 = EDGE_CURVE('',#24,#25,#36,.T.);
#41 = EDGE_CURVE('',#25,#26,#37,.T.);
#42 = EDGE_CURVE('',#26,#27,#38,.T.);
#43 = EDGE_CURVE('',#27,#24,#39,.T.);
#44 = ORIENTED_EDGE('',*,*,#40,.T.);
#45 = ORIENTED_EDGE('',*,*,#41,.T.);
#46 = ORIENTED_EDGE('',*,*,#42,.T.);
#47 = ORIENTED_EDGE('',*,*,#43,.T.);
#48 = EDGE_LOOP('',(#44,#45,#46,#47));
#49 = FACE_OUTER_BOUND('',#48,.T.);
#50 = DIRECTION('',(0.,1.,0.));
#51 = AXIS2_PLACEMENT_3D('',#20,#50,#28);
#52 = PLANE('',#51);
#53 = ADVANCED_FACE('',(#49),#52,.T.);
#54 = OPEN_SHELL('',(#53));
#55 = SHELL_BASED_SURFACE_MODEL('SheetSurface',(#54));
#56 = MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#55),#5);
#57 = SHAPE_DEFINITION_REPRESENTATION(#10,#56);
ENDSEC;
END-ISO-10303-21;
"#;
    let shell_path = tmp.join("shell_only.stp");
    std::fs::write(&shell_path, shell_step).expect("write shell_only.stp");
    let (_sdoc, sout) = import_via_desktop_pipeline(&shell_path);
    assert!(
        !sout.has_errors(),
        "shell-only must not error: {:?}",
        sout.diagnostics
    );
    assert_eq!(sout.mass_props.num_solids, 0);
    assert_eq!(sout.mass_props.num_faces, 1);
    assert!((sout.mass_props.surface_area_mm2 - 1000.0).abs() < 1e-1);
    let srep = sout
        .step_import_reports
        .values()
        .next()
        .expect("shell report");
    assert_eq!(
        srep.classification.mixed_geometry_classification,
        StepMixedGeometryClassification::ShellOnly
    );
    assert!(sout
        .diagnostics
        .iter()
        .any(|d| d.message.contains("ShellOnly")));

    // 2. Multi-solid compound assembly STEP (2 solids preserved intact!)
    let b1 = BrepSolid::make_box([25.0, 20.0, 20.0], [0.0, 0.0, 0.0]).expect("b1");
    let b2 = BrepSolid::make_box([15.0, 20.0, 20.0], [40.0, 0.0, 0.0]).expect("b2");
    let multi_path = tmp.join("multi_solid.step");
    let parts = [
        AssemblyStepPart {
            solid: &b1,
            name: "BodyA".into(),
            rgba: [0.7, 0.7, 0.7, 1.0],
        },
        AssemblyStepPart {
            solid: &b2,
            name: "BodyB".into(),
            rgba: [0.4, 0.6, 0.8, 1.0],
        },
    ];
    BrepSolid::export_assembly_step(&multi_path, "MultiAsm", &parts).expect("export multi STEP");
    let (_mdoc, mout) = import_via_desktop_pipeline(&multi_path);
    assert!(!mout.has_errors());
    assert_eq!(mout.mass_props.num_solids, 2);
    assert!((mout.mass_props.volume_mm3 - 16_000.0).abs() < 1e-1);
    let mrep = mout
        .step_import_reports
        .values()
        .next()
        .expect("multi report");
    assert_eq!(
        mrep.classification.mixed_geometry_classification,
        StepMixedGeometryClassification::CleanMultiSolid
    );

    // 3. Ambiguous mixed geometry (solid + large 40x40 mm open shell > 5% of solid area)
    //    MUST surface visibly in diagnostics AND fail-closed in GVP!
    let cube = BrepSolid::make_box([50.0, 50.0, 50.0], [0.0, 0.0, 0.0]).expect("cube");
    let cube_mp = cube.mass_properties();
    let cube_path = tmp.join("cube_ambig.step");
    cube.export_step_ap242(&cube_path).expect("export cube");
    let cube_txt = std::fs::read_to_string(&cube_path).expect("read cube STEP");
    let with_gvp = inject_step_validation_properties(
        &cube_txt,
        cube_mp.volume_mm3,
        cube_mp.surface_area_mm2,
        cube_mp.center_of_mass,
    )
    .expect("inject GVP");
    let ambig_txt = inject_open_surface_patch_into_step(
        &with_gvp,
        "LargeUnsewnWall",
        80.0,
        0.0,
        0.0,
        40.0,
        40.0,
    );
    std::fs::write(&cube_path, &ambig_txt).expect("write ambig STEP");
    let (_adoc, aout) = import_via_desktop_pipeline(&cube_path);
    assert!(!aout.has_errors());
    let arep = aout
        .step_import_reports
        .values()
        .next()
        .expect("ambig report");
    assert_eq!(
        arep.classification.mixed_geometry_classification,
        StepMixedGeometryClassification::AmbiguousMixedGeometry
    );
    assert!(aout.diagnostics.iter().any(|d| d
        .message
        .contains("unklare/nicht unterstuetzte Mischgeometrie")));
    let agvp = arep.gvp.as_ref().expect("ambig GVP report");
    assert_eq!(agvp.status, StepValidationStatus::Discrepancy);
    assert_eq!(
        agvp.geometry_scope,
        StepGvpGeometryScope::SolidWithAmbiguousMixedGeometry
    );

    // Verify synthetic polluted compound check never reports GVP Verified
    let synthetic_polluted = StepImportClassification {
        solid_count: 1,
        primary_open_shell_count: 1,
        ..StepImportClassification::default()
    };
    let poll_rep = verify_step_validation_properties_classified(
        &with_gvp,
        cube_mp.volume_mm3,
        cube_mp.surface_area_mm2,
        cube_mp.center_of_mass,
        Some((cube_mp.bbox_min, cube_mp.bbox_max)),
        50.0,
        CAXIF_DEFAULT_REL_TOL,
        Some(&synthetic_polluted),
    );
    assert_eq!(poll_rep.status, StepValidationStatus::Discrepancy);
    assert_eq!(
        poll_rep.geometry_scope,
        StepGvpGeometryScope::PollutedWithOpenShells
    );

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn ci_reproducible_mixed_solid_pmi_hydration_and_full_lifecycle() {
    // 100% self-contained CI-reproducible end-to-end lab exercising EVERY Cycle 8 capability:
    // - Mixed Solid + 2 offset 'Fill.1' helper shells -> clean separation + exact solid GVP
    // - INCH-unit AP242 semantic PMI hydration (Datums A/B/C, T2 Perpendicularity Ø0.381(P)|A,
    //   T3 Position Ø0.508(P)|A|B, D1 Ø6.350 +0.0762/-0.0000 mm, T19 general profile fail-closed)
    // - Save/Reopen (.hcad + .hcproj) round-trip
    // - TNP-Edit (parametric ExtrudeCut on top of imported STEP solid) preserving T2/T3/D1
    // - Strict TNP AP242 re-export verified via Part-21 graph audit + OCCT XCAF readback
    let tmp = std::env::temp_dir().join(format!("hainbuch_ci_pmi_life_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).expect("create temp dir");

    let mut src_doc = PartDocument::empty("CI_FTC07_MixedSolid");
    let mut sk_base = Sketch2D::new();
    sk_base.add_constrained_rect(-50.0, -30.0, 100.0, 60.0);
    let f_sk = src_doc.push_feature(
        "Sketch_Base",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_base,
        },
    );
    src_doc.push_feature(
        "Extrude_Base",
        FeatureKind::ExtrudeBoss {
            sketch_id: f_sk,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_bore_b = Sketch2D::new();
    sk_bore_b.add_circle(-25.0, 0.0, 3.175, false);
    let f_sk_bore_b = src_doc.push_feature(
        "Sketch_DatumBoreB",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_bore_b,
        },
    );
    src_doc.push_feature(
        "Cut_DatumBoreB",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_bore_b,
            depth_mm: 30.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_bore_c = Sketch2D::new();
    sk_bore_c.add_circle(25.0, 0.0, 3.175, false);
    let f_sk_bore_c = src_doc.push_feature(
        "Sketch_DatumBoreC",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_bore_c,
        },
    );
    src_doc.push_feature(
        "Cut_DatumBoreC",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_bore_c,
            depth_mm: 30.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let src_out = src_doc.rebuild(0.25);
    assert!(!src_out.has_errors());
    let src_solid = src_out.solid.as_ref().expect("source solid");
    let src_mp = src_solid.mass_properties();

    let f_a = src_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.95)
        .expect("Datum A plane (+Y)");
    let f_b = src_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.centroid[0] < -15.0)
        .expect("Datum B bore");
    let f_c = src_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.centroid[0] > 15.0)
        .expect("Datum C bore");

    src_doc.pmi_datums.extend([
        DatumTag {
            letter: "A".into(),
            x_mm: 15.0,
            y_mm: 15.0,
            target_face_id: Some(f_a.id),
            ..Default::default()
        },
        DatumTag {
            letter: "B".into(),
            x_mm: 35.0,
            y_mm: 15.0,
            target_face_id: Some(f_b.id),
            ..Default::default()
        },
        DatumTag {
            letter: "C".into(),
            x_mm: 55.0,
            y_mm: 15.0,
            target_face_id: Some(f_c.id),
            ..Default::default()
        },
    ]);
    src_doc.pmi_gdt.extend([
        GdtCallout {
            symbol: GdtSymbol::Perpendicularity,
            tolerance_mm: 0.381,
            datum: "A".into(),
            note: "Perpendicularity.1 Ø0.381 | A".into(),
            target_face_id: Some(f_b.id),
            ..Default::default()
        },
        GdtCallout {
            symbol: GdtSymbol::Position,
            tolerance_mm: 0.508,
            datum: "A|B".into(),
            note: "Position.1 Ø0.508 | A|B".into(),
            target_face_id: Some(f_c.id),
            ..Default::default()
        },
    ]);
    src_doc.sync_pmi_bindings(&src_out.mesh, &src_out.tnp_registry);

    let src_drw_cfg = DrawingDocument::for_part(&src_doc);
    let src_drw = generate_drawing(
        &src_doc,
        src_solid,
        &src_out.mesh,
        &src_mp,
        src_out.mass_grams,
        &src_drw_cfg,
    );
    let step_path = tmp.join("ci_ftc07_mixed_ap242.step");
    export_step_ap242_with_pmi_verified(
        src_solid,
        &src_drw,
        &step_path,
        Some(&src_out.tnp_registry),
        true,
    )
    .expect("export base AP242");

    // Inject CAx-IF GVP, 2 offset 'Fill.1' helper patches (+40 mm outside bbox!), INCH D1, (P) on T2 & T3, and T19!
    let raw = std::fs::read_to_string(&step_path).expect("read exported STEP");
    let with_gvp = inject_step_validation_properties(
        &raw,
        src_mp.volume_mm3,
        src_mp.surface_area_mm2,
        src_mp.center_of_mass,
    )
    .expect("inject GVP");
    let with_fill1 =
        inject_open_surface_patch_into_step(&with_gvp, "Fill.1", 90.0, 0.0, 70.0, 2.0, 2.0);
    let with_fill2 =
        inject_open_surface_patch_into_step(&with_fill1, "Fill.1", -92.0, 0.0, -72.0, 2.0, 2.0);

    let parsed = parse_step_ap242_semantic_pmi(&with_fill2);
    let df_b = parsed
        .datums
        .iter()
        .find(|d| d.letter == "B")
        .and_then(|d| d.datum_feature_entity_id)
        .expect("Datum B feature");
    let t2_eid = parsed
        .geom_tolerances
        .iter()
        .find(|g| g.kind == StepPmiGeomTolKind::Perpendicularity)
        .map(|g| g.entity_id)
        .expect("T2 entity");
    let t3_eid = parsed
        .geom_tolerances
        .iter()
        .find(|g| g.kind == StepPmiGeomTolKind::Position)
        .map(|g| g.entity_id)
        .expect("T3 entity");
    let mut max_id = 0u64;
    let mut pds_id = 0u64;
    let mut ctx_id = 0u64;
    for stmt in with_fill2.split(';') {
        let t = stmt.trim();
        if let Some(rest) = t.strip_prefix('#') {
            if let Some(eq) = rest.find('=') {
                if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                    max_id = max_id.max(id);
                    let rhs = rest[eq + 1..].trim();
                    if rhs.starts_with("PRODUCT_DEFINITION_SHAPE(") && pds_id == 0 {
                        pds_id = id;
                    }
                    if rhs.contains("GEOMETRIC_REPRESENTATION_CONTEXT")
                        && rhs.contains("GLOBAL_UNIT_ASSIGNED_CONTEXT")
                        && ctx_id == 0
                    {
                        ctx_id = id;
                    }
                }
            }
        }
    }
    let b = max_id + 100;
    let extra_pmi = format!(
        "#{0} = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );\n\
         #{1} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#{0});\n\
         #{2} = ( CONVERSION_BASED_UNIT('INCH',#{1}) LENGTH_UNIT() NAMED_UNIT(*) );\n\
         #{3} = DIMENSIONAL_SIZE(#{df_b},'diameter');\n\
         #{4} = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(0.25),#{2}) REPRESENTATION_ITEM('nominal value') );\n\
         #{5} = SHAPE_DIMENSION_REPRESENTATION('',(#{4}),#{ctx_id});\n\
         #{6} = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{3},#{5});\n\
         #{7} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0),#{2});\n\
         #{8} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.003),#{2});\n\
         #{9} = TOLERANCE_VALUE(#{7},#{8});\n\
         #{10} = PLUS_MINUS_TOLERANCE(#{9},#{3});\n\
         #{11} = TOLERANCE_ZONE_FORM('cylindrical or circular');\n\
         #{12} = TOLERANCE_ZONE('',$,#{pds_id},.F.,(#{t2_eid}),#{11});\n\
         #{13} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.425),#{2});\n\
         #{14} = PROJECTED_ZONE_DEFINITION(#{12},(),#{df_b},#{13});\n\
         #{15} = TOLERANCE_ZONE('',$,#{pds_id},.F.,(#{t3_eid}),#{11});\n\
         #{16} = PROJECTED_ZONE_DEFINITION(#{15},(),#{df_b},#{13});\n\
         #{17} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.06),#{2});\n\
         #{18} = SURFACE_PROFILE_TOLERANCE('GeneralProfile.T19','',#{17},#{pds_id});\n",
        b,
        b + 1,
        b + 2,
        b + 3,
        b + 4,
        b + 5,
        b + 6,
        b + 7,
        b + 8,
        b + 9,
        b + 10,
        b + 11,
        b + 12,
        b + 13,
        b + 14,
        b + 15,
        b + 16,
        b + 17,
        b + 18,
    );
    let endsec = with_fill2.rfind("ENDSEC;").expect("DATA ENDSEC;");
    let mut final_step = String::with_capacity(with_fill2.len() + extra_pmi.len() + 8);
    final_step.push_str(&with_fill2[..endsec]);
    final_step.push_str(&extra_pmi);
    final_step.push_str(&with_fill2[endsec..]);
    std::fs::write(&step_path, &final_step).expect("write CI fixture STEP");

    // 1. Desktop import separates 2 'Fill.1' helper patches -> exact solid volume & bbox!
    let (mut doc, out) = import_via_desktop_pipeline(&step_path);
    assert!(!out.has_errors(), "import errors: {:?}", out.diagnostics);
    let solid = out.solid.as_ref().expect("imported solid");
    let audit = solid.validate_geometry_report();
    assert!(audit.is_valid && audit.solid_count == 1 && audit.open_shell_count == 0);
    let mp = solid.mass_properties();
    assert!((mp.volume_mm3 - src_mp.volume_mm3).abs() / src_mp.volume_mm3 < 1e-5);
    assert!((mp.bbox_max[0] - 50.0).abs() < 1e-3 && (mp.bbox_min[0] + 50.0).abs() < 1e-3);
    let rep = out
        .step_import_reports
        .values()
        .next()
        .expect("step import report");
    assert_eq!(
        rep.classification.mixed_geometry_classification,
        StepMixedGeometryClassification::SolidWithSupplementalSurfaces
    );
    assert_eq!(rep.classification.supplemental_shell_count, 2);
    assert_eq!(rep.classification.supplemental_face_count, 2);
    assert_eq!(
        rep.gvp.as_ref().expect("gvp").status,
        StepValidationStatus::Verified
    );
    assert_eq!(
        rep.gvp.as_ref().expect("gvp").geometry_scope,
        StepGvpGeometryScope::SolidOnlySeparatedFromSupplemental
    );

    // 2. Hydrate semantic PMI into PartDocument
    let hrep = doc
        .hydrate_step_semantic_pmi(&step_path, &out.mesh, &out.tnp_registry)
        .expect("hydrate CI fixture PMI");
    assert_eq!(hrep.hydrated_datums, 3);
    assert_eq!(hrep.hydrated_gdt, 2);
    assert_eq!(hrep.hydrated_dimensions, 1);
    assert_eq!(hrep.unresolved_target_count, 0);
    assert!(!hrep.is_release_grade_complete);

    let d1 = &doc.pmi_dimensions[0];
    assert!((d1.nominal_si.expect("D1 nom") - 6.350).abs() < 1e-4);
    assert!((d1.upper_tol_si.expect("D1 hi") - 0.0762).abs() < 1e-4);
    assert!(d1.target_face_id.is_some() && d1.tnp_face_key.is_some());
    assert_eq!(
        doc.pmi_unsupported_or_complex
            .iter()
            .filter(|u| u.kind == StepPmiUnsupportedKind::ProjectedToleranceZone)
            .count(),
        2
    );
    assert!(doc
        .pmi_unsupported_or_complex
        .iter()
        .any(|u| u.kind == StepPmiUnsupportedKind::ProductWideWithoutExplicitFaces));

    // 3. Save / Reopen (.hcad + .hcproj)
    let hcad_p = tmp.join("ci_hydrated.hcad");
    doc.save_to_file(&hcad_p).expect("save .hcad");
    let doc_re = PartDocument::load_from_file(&hcad_p).expect("load .hcad");
    assert_pmi_roundtrip_preserved(&doc_re, &doc);

    let hcproj_p = tmp.join("ci_hydrated.hcproj");
    let drw_cfg = DrawingDocument::for_part(&doc);
    ProjectPackage::from_part(doc.clone(), Some(drw_cfg.clone()), None)
        .save_hcproj(&hcproj_p)
        .expect("save .hcproj");
    let (pkg_re, _) =
        ProjectPackage::recover_and_open_hcproj(&hcproj_p, &tmp.join("ext")).expect("open .hcproj");
    assert_pmi_roundtrip_preserved(&pkg_re.part, &doc);

    // 4. TNP-Edit: cut a center Ø10 mm hole into the imported STEP solid and verify TNP survival!
    let t2_tnp_before = doc
        .pmi_gdt
        .iter()
        .find(|g| g.symbol == GdtSymbol::Perpendicularity)
        .and_then(|g| g.tnp_face_key.clone())
        .expect("T2 TNP key");
    let t3_tnp_before = doc
        .pmi_gdt
        .iter()
        .find(|g| g.symbol == GdtSymbol::Position)
        .and_then(|g| g.tnp_face_key.clone())
        .expect("T3 TNP key");
    let mut edited = doc.clone();
    let mut sk_center = Sketch2D::new();
    sk_center.add_circle(0.0, 0.0, 5.0, false);
    let f_sk_c = edited.push_feature(
        "Sketch_CenterHole",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_center,
        },
    );
    edited.push_feature(
        "Cut_CenterHole",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_c,
            depth_mm: 30.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let edit_out = edited.rebuild(0.25);
    assert!(!edit_out.has_errors());
    assert!(edit_out.mass_props.volume_mm3 < mp.volume_mm3 - 1000.0);
    edited.sync_pmi_bindings(&edit_out.mesh, &edit_out.tnp_registry);
    let t2_after = edited
        .pmi_gdt
        .iter()
        .find(|g| g.symbol == GdtSymbol::Perpendicularity)
        .expect("T2 after edit");
    assert_eq!(t2_after.tnp_face_key.as_ref(), Some(&t2_tnp_before));
    let t2_after_f = edit_out
        .mesh
        .faces
        .iter()
        .find(|f| Some(f.id) == t2_after.target_face_id)
        .expect("live T2 face after edit");
    assert!(t2_after_f.is_cylindrical && t2_after_f.centroid[0] < -15.0);
    let t3_after = edited
        .pmi_gdt
        .iter()
        .find(|g| g.symbol == GdtSymbol::Position)
        .expect("T3 after edit");
    assert_eq!(t3_after.tnp_face_key.as_ref(), Some(&t3_tnp_before));
    let t3_after_f = edit_out
        .mesh
        .faces
        .iter()
        .find(|f| Some(f.id) == t3_after.target_face_id)
        .expect("live T3 face after edit");
    assert!(t3_after_f.is_cylindrical && t3_after_f.centroid[0] > 15.0);
    assert!(edited.pmi_dimensions[0].target_face_id.is_some());

    // 5. Fail-Closed Fidelity Gate + Native XCAF D1 Re-Export + Part-21 Graph + OCCT XCAF Readback!
    let edit_solid = edit_out.solid.as_ref().expect("edited solid");
    let edit_drw_cfg = DrawingDocument::for_part(&edited);
    let edit_drw = generate_drawing(
        &edited,
        edit_solid,
        &edit_out.mesh,
        &edit_out.mass_props,
        edit_out.mass_grams,
        &edit_drw_cfg,
    );
    let refused_path = tmp.join("ci_strict_refused_after_tnp_edit.step");
    let strict_err = export_document_step_ap242_with_fidelity(
        &edited,
        edit_solid,
        &edit_drw,
        &refused_path,
        Some(&edit_out.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    );
    assert!(
        strict_err.is_err(),
        "CI fixture with (P), T19, and Fill.1 MUST fail closed under StrictLossless"
    );
    assert!(
        !refused_path.exists() && !refused_path.with_extension("pmi.json").exists(),
        "Refused StrictLossless export MUST NOT create files on disk"
    );

    let rt_path = tmp.join("ci_reexported_after_tnp_edit.step");
    let rt_rep = export_document_step_ap242_with_fidelity(
        &edited,
        edit_solid,
        &edit_drw,
        &rt_path,
        Some(&edit_out.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::ExploratoryAllowLoss,
    )
    .expect("explicit exploratory TNP AP242 re-export after TNP-Edit");
    assert!(!rt_rep.semantic_loss_report.is_lossless);
    assert_eq!(rt_rep.bound_datum_count, 3);
    assert_eq!(rt_rep.bound_gdt_count, 2);
    assert_eq!(rt_rep.bound_dimension_count, 1);
    assert_eq!(rt_rep.unbound_count, 0);
    assert!(rt_rep.semantic_loss_report.supplemental_geometry_omitted);
    let rt_txt = std::fs::read_to_string(&rt_path).expect("read re-exported STEP");
    let rt_graph = audit_step_part21_graph(&rt_txt);
    assert!(rt_graph.dangling_refs.is_empty());
    assert!(rt_graph.invalid_unit_entities.is_empty());
    assert!(rt_graph.issues.is_empty());
    assert_eq!(rt_graph.dimensional_size_count, 1);
    let rt_xcaf = inspect_step_xcaf_pmi(&rt_path).expect("XCAF readback");
    assert_eq!(rt_xcaf.geom_tolerances.len(), 2);
    assert_eq!(rt_xcaf.dimensions.len(), 1);
    assert!((rt_xcaf.dimensions[0].value - 6.350).abs() < 1e-4);
    assert!((rt_xcaf.dimensions[0].upper_tol - 0.0762).abs() < 1e-4);
    let x_t2 = rt_xcaf
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "perpendicularity")
        .expect("XCAF T2");
    assert!((x_t2.value_mm - 0.381).abs() < 1e-4 && x_t2.is_diametral);
    let x_t3 = rt_xcaf
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "position")
        .expect("XCAF T3");
    assert!((x_t3.value_mm - 0.508).abs() < 1e-4 && x_t3.is_diametral);

    // Verify Fill.1 supplemental provenance survived Save/Reopen and reconstructs live B-Rep!
    assert_eq!(rep.classification.supplemental_shell_count, 2);
    assert!(rep.supplemental_geometry_omitted_from_primary_solid);
    assert!(rep.supplemental_preview_triangle_count > 0);
    let restored_ci_fill = rep
        .restore_supplemental_shape()
        .expect("restore CI Fill.1")
        .expect("CI Fill.1 shape preserved");
    assert!((restored_ci_fill.mass_properties().surface_area_mm2 - 8.0).abs() < 0.1);
    assert_eq!(doc_re.step_import_provenance.len(), 1);
    assert!(doc_re.step_import_provenance[0].supplemental_geometry_omitted_from_primary_solid);
    let restored_from_doc = doc_re.step_import_provenance[0]
        .restore_supplemental_shape()
        .expect("restore Fill.1 from persisted PartDocument")
        .expect("persisted Fill.1 BREP available after .hcad reload");
    assert!((restored_from_doc.mass_properties().surface_area_mm2 - 8.0).abs() < 0.1);

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn ci_reproducible_xcaf_d1_and_modifier_strict_lossless_roundtrip() {
    // 100% self-contained CI-reproducible proof of:
    // - Native OCCT XCAF D1 (Ø6.350 +0.0762/-0.0000 mm), signed linear distance (24.0 -0.05/+0.10 mm),
    //   and angular location (pi/2 +/- 0.01 rad) export
    // - Native OCCT XCAF verified GDT modifiers (M), (L), <ST>
    // - StrictLossless gate passing with `is_lossless == true` when zero non-exportable PMI exists
    // - Full round-trip via BOTH pure-Rust Part-21 graph audit + parser AND OCCT STEPCAFControl_Reader!
    let tmp = std::env::temp_dir().join(format!(
        "hainbuch_ci_strict_lossless_d1_mod_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).expect("create temp dir");

    let mut doc = PartDocument::empty("CI_Lossless_D1_Mod");
    let mut sk = Sketch2D::new();
    sk.add_constrained_rect(-40.0, -25.0, 80.0, 50.0);
    let f_sk = doc.push_feature(
        "Sketch_Base",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Extrude_Base",
        FeatureKind::ExtrudeBoss {
            sketch_id: f_sk,
            depth_mm: 24.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_b = Sketch2D::new();
    sk_b.add_circle(-20.0, 0.0, 3.175, false);
    let f_sk_b = doc.push_feature(
        "Sketch_BoreB",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_b,
        },
    );
    doc.push_feature(
        "Cut_BoreB",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_b,
            depth_mm: 30.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.25);
    assert!(!out.has_errors());
    let solid = out.solid.as_ref().expect("solid");

    let f_top = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.95)
        .expect("top plane");
    let f_bot = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.95)
        .expect("bottom plane");
    let f_side = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[0] < -0.95)
        .expect("side plane");
    let f_bore = out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && (2.0 * f.radius_mm - 6.350).abs() < 0.05)
        .expect("Datum B bore");

    doc.pmi_datums.extend([
        DatumTag {
            letter: "A".into(),
            x_mm: 15.0,
            y_mm: 15.0,
            target_face_id: Some(f_top.id),
            ..Default::default()
        },
        DatumTag {
            letter: "B".into(),
            x_mm: 35.0,
            y_mm: 15.0,
            target_face_id: Some(f_bore.id),
            ..Default::default()
        },
    ]);
    doc.pmi_gdt.extend([
        GdtCallout {
            symbol: GdtSymbol::Position,
            tolerance_mm: 0.254,
            datum: "A".into(),
            note: "Position Ø0.254 (M) | A".into(),
            target_face_id: Some(f_bore.id),
            ..Default::default()
        },
        GdtCallout {
            symbol: GdtSymbol::Flatness,
            tolerance_mm: 0.050,
            datum: String::new(),
            note: "Flatness 0.050 <ST>".into(),
            target_face_id: Some(f_top.id),
            ..Default::default()
        },
    ]);
    doc.pmi_gdt_modifiers.extend([
        HydratedStepGdtModifier {
            gdt_index: 0,
            step_entity_id: None,
            modifier: PmiGdtModifier::MaximumMaterialRequirement,
        },
        HydratedStepGdtModifier {
            gdt_index: 1,
            step_entity_id: None,
            modifier: PmiGdtModifier::StatisticalTolerance,
        },
    ]);
    let mk_fb = |f: &hainbuch_kernel::FaceInfo, eid: u64| {
        hainbuch_core::step_validation::HydratedStepFaceBinding {
            step_face_entity_id: eid,
            target_face_id: Some(f.id),
            tnp_face_key: out.tnp_registry.face_id_to_key.get(&f.id).cloned(),
            target_face_signature: Some(hainbuch_core::FaceSignature::from(f)),
            match_source: "Explicit".into(),
        }
    };
    doc.pmi_dimensions.extend([
        HydratedStepDimension {
            step_entity_id: 15130,
            kind: StepPmiDimensionKind::Size,
            name: "diameter".into(),
            is_angular: false,
            source_unit_name: "mm".into(),
            nominal_si: Some(6.350),
            lower_tol_si: Some(0.0),
            upper_tol_si: Some(0.0762),
            lower_limit_si: None,
            upper_limit_si: None,
            formatted_si: "Ø6.350 +0.0762/+0.0000 mm".into(),
            target_face_id: Some(f_bore.id),
            tnp_face_key: out.tnp_registry.face_id_to_key.get(&f_bore.id).cloned(),
            target_face_signature: Some(hainbuch_core::FaceSignature::from(f_bore)),
            target_faces: vec![mk_fb(f_bore, 1001)],
            secondary_faces: Vec::new(),
        },
        HydratedStepDimension {
            step_entity_id: 15178,
            kind: StepPmiDimensionKind::Location,
            name: "linear distance".into(),
            is_angular: false,
            source_unit_name: "mm".into(),
            nominal_si: Some(24.0),
            lower_tol_si: Some(-0.05),
            upper_tol_si: Some(0.10),
            lower_limit_si: None,
            upper_limit_si: None,
            formatted_si: "24.000 +0.1000/-0.0500 mm".into(),
            target_face_id: Some(f_top.id),
            tnp_face_key: out.tnp_registry.face_id_to_key.get(&f_top.id).cloned(),
            target_face_signature: Some(hainbuch_core::FaceSignature::from(f_top)),
            target_faces: vec![mk_fb(f_top, 1002)],
            secondary_faces: vec![mk_fb(f_bot, 1003)],
        },
        HydratedStepDimension {
            step_entity_id: 15200,
            kind: StepPmiDimensionKind::Location,
            name: "angular".into(),
            is_angular: true,
            source_unit_name: "rad".into(),
            nominal_si: Some(std::f64::consts::FRAC_PI_2),
            lower_tol_si: Some(-0.01),
            upper_tol_si: Some(0.01),
            lower_limit_si: None,
            upper_limit_si: None,
            formatted_si: "1.571 ±0.0100 rad".into(),
            target_face_id: Some(f_top.id),
            tnp_face_key: out.tnp_registry.face_id_to_key.get(&f_top.id).cloned(),
            target_face_signature: Some(hainbuch_core::FaceSignature::from(f_top)),
            target_faces: vec![mk_fb(f_top, 1004)],
            secondary_faces: vec![mk_fb(f_side, 1005)],
        },
    ]);
    doc.sync_pmi_bindings(&out.mesh, &out.tnp_registry);

    let drw_cfg = DrawingDocument::for_part(&doc);
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &drw_cfg,
    );
    let step_path = tmp.join("strict_lossless_d1_mod.step");
    let exp_rep = export_document_step_ap242_with_fidelity(
        &doc,
        solid,
        &drw,
        &step_path,
        Some(&out.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("clean D1 + linear + angular + (M) + <ST> must pass StrictLossless");
    assert!(exp_rep.semantic_loss_report.is_lossless);
    assert_eq!(exp_rep.bound_datum_count, 2);
    assert_eq!(exp_rep.bound_gdt_count, 2);
    assert_eq!(exp_rep.bound_gdt_modifier_count, 2);
    assert_eq!(exp_rep.bound_dimension_count, 3);

    let txt = std::fs::read_to_string(&step_path).expect("read exported STEP");
    let graph = audit_step_part21_graph(&txt);
    assert!(
        graph.dangling_refs.is_empty()
            && graph.invalid_unit_entities.is_empty()
            && graph.issues.is_empty(),
        "Strict lossless Part-21 graph audit failed: {:?}",
        graph.issues
    );
    assert_eq!(graph.dimensional_size_count, 1);
    assert_eq!(graph.dimensional_location_count, 2);

    // Pure-Rust Part-21 semantic verification in strict SI (mm + rad)
    let pmi = parse_step_ap242_semantic_pmi(&txt);
    assert_eq!(pmi.dimensions.len(), 3);
    let p_d1 = pmi
        .dimensions
        .iter()
        .find(|d| d.name.eq_ignore_ascii_case("diameter"))
        .expect("Part-21 D1");
    assert!((p_d1.nominal_mm.unwrap() - 6.350).abs() < 1e-6);
    assert!((p_d1.upper_tol_mm.unwrap() - 0.0762).abs() < 1e-6);
    assert!(p_d1.lower_tol_mm.unwrap().abs() < 1e-6);

    let p_lin = pmi
        .dimensions
        .iter()
        .find(|d| d.kind == StepPmiDimensionKind::Location && !d.is_angular)
        .expect("Part-21 linear distance");
    assert!((p_lin.nominal_mm.unwrap() - 24.0).abs() < 1e-6);
    assert!((p_lin.lower_tol_mm.unwrap() + 0.05).abs() < 1e-6);
    assert!((p_lin.upper_tol_mm.unwrap() - 0.10).abs() < 1e-6);

    let p_ang = pmi
        .dimensions
        .iter()
        .find(|d| d.is_angular)
        .expect("Part-21 angular location");
    assert!((p_ang.nominal_rad.unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-6);
    assert!((p_ang.lower_tol_rad.unwrap() + 0.01).abs() < 1e-6);
    assert!((p_ang.upper_tol_rad.unwrap() - 0.01).abs() < 1e-6);

    assert!(pmi.geom_tolerances.iter().any(|g| g
        .modifiers
        .iter()
        .any(|m| m == "MAXIMUM_MATERIAL_REQUIREMENT")));
    assert!(pmi
        .geom_tolerances
        .iter()
        .any(|g| g.modifiers.iter().any(|m| m == "STATISTICAL_TOLERANCE")));

    // Independent OCCT STEPCAFControl_Reader readback verification
    let xcaf = inspect_step_xcaf_pmi(&step_path).expect("OCCT XCAF readback");
    assert_eq!(xcaf.dimensions.len(), 3);
    let x_d1 = xcaf
        .dimensions
        .iter()
        .find(|d| d.kind == "diameter")
        .expect("XCAF D1");
    assert!((x_d1.value - 6.350).abs() < 1e-4);
    assert!((x_d1.upper_tol - 0.0762).abs() < 1e-4);
    assert!(x_d1.lower_tol_signed.abs() < 1e-6);
    let x_lin = xcaf
        .dimensions
        .iter()
        .find(|d| d.kind == "linear_distance")
        .expect("XCAF linear distance");
    assert!((x_lin.value - 24.0).abs() < 1e-4);
    assert!((x_lin.lower_tol_signed + 0.05).abs() < 1e-4);
    assert!((x_lin.upper_tol - 0.10).abs() < 1e-4);
    let x_ang = xcaf
        .dimensions
        .iter()
        .find(|d| d.is_angular)
        .expect("XCAF angular location");
    // Honest OCCT 7.9.3 quirk check: Part-21 stores exact SI radians (pi/2 rad), while OCCT
    // STEPCAFControl_Reader converts angular nominal to degrees (90.0 deg).
    assert!((x_ang.value - 90.0).abs() < 1e-4);
    assert!(xcaf
        .geom_tolerances
        .iter()
        .any(|g| g.material_requirement == "M"));
    assert!(xcaf
        .geom_tolerances
        .iter()
        .any(|g| g.modifiers.iter().any(|m| m == "STATISTICAL_TOLERANCE")));

    // Round-trip re-import & hydration into a fresh PartDocument must achieve
    // `is_release_grade_complete == true` and pass StrictLossless AGAIN!
    let (mut doc_rt, out_rt) = import_via_desktop_pipeline(&step_path);
    assert!(!out_rt.has_errors());
    let hyd_rt = doc_rt
        .hydrate_step_semantic_pmi(&step_path, &out_rt.mesh, &out_rt.tnp_registry)
        .expect("re-hydrate exported lossless AP242 STEP");
    assert!(
        hyd_rt.is_release_grade_complete,
        "Re-hydrated lossless D1 + (M) + <ST> STEP must be release_grade_complete! warnings={:?}, unsupported={:?}",
        hyd_rt.warnings,
        doc_rt.pmi_unsupported_or_complex
    );
    assert_eq!(hyd_rt.hydrated_datums, 2);
    assert_eq!(hyd_rt.hydrated_gdt, 2);
    assert_eq!(hyd_rt.hydrated_gdt_modifiers, 2);
    assert_eq!(hyd_rt.hydrated_dimensions, 3);

    let _ = std::fs::remove_dir_all(&tmp);
}

fn find_step_header_ids(step_txt: &str) -> (u64, u64, u64, u64) {
    let mut max_id = 0u64;
    let mut pds_id = 0u64;
    let mut ctx_id = 0u64;
    let mut absr_id = 0u64;
    for stmt in step_txt.split(';') {
        let t = stmt.trim();
        if let Some(rest) = t.strip_prefix('#') {
            if let Some(eq) = rest.find('=') {
                if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                    max_id = max_id.max(id);
                    let rhs = rest[eq + 1..].trim();
                    if rhs.starts_with("PRODUCT_DEFINITION_SHAPE(") && pds_id == 0 {
                        pds_id = id;
                    }
                    if rhs.starts_with("ADVANCED_BREP_SHAPE_REPRESENTATION(") && absr_id == 0 {
                        absr_id = id;
                    }
                    if rhs.contains("GEOMETRIC_REPRESENTATION_CONTEXT")
                        && rhs.contains("GLOBAL_UNIT_ASSIGNED_CONTEXT")
                        && ctx_id == 0
                    {
                        ctx_id = id;
                    }
                }
            }
        }
    }
    (max_id, pds_id, ctx_id, absr_id)
}

fn find_mm_unit_id(step_txt: &str) -> u64 {
    for stmt in step_txt.split(';') {
        let t = stmt.trim();
        if let Some(rest) = t.strip_prefix('#') {
            if let Some(eq) = rest.find('=') {
                if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                    let rhs = rest[eq + 1..].trim().to_ascii_uppercase();
                    if rhs.contains("LENGTH_UNIT") && rhs.contains("SI_UNIT(.MILLI.,.METRE.)") {
                        return id;
                    }
                }
            }
        }
    }
    0
}

fn append_before_data_endsec(step_txt: &str, extra: &str) -> String {
    let pos = step_txt.rfind("ENDSEC;").expect("DATA ENDSEC;");
    let mut out = String::with_capacity(step_txt.len() + extra.len() + 8);
    out.push_str(&step_txt[..pos]);
    out.push_str(extra);
    out.push_str(&step_txt[pos..]);
    out
}

fn build_stepped_twin_bore_solid() -> (PartDocument, hainbuch_core::RebuildOutput) {
    // 80 x 30 x 50 mm block with:
    // - Central shallow slot across top (X in [-1, +1], Z in [-25, +25], depth 6 mm from Y=30 -> Y=24)
    //   creating TWO coplanar top pads on Y=30 (TopLeft X in [-40,-1], TopRight X in [+1,+40])
    //   with a narrow 2 mm slot gap!
    // - Two distinct Ø10 mm through-bores at X=-22, Z=0 (BoreLeft) and X=+22, Z=0 (BoreRight).
    let mut doc = PartDocument::empty("Cycle10_StepRefIntegrity_Block");
    let mut sk_base = Sketch2D::new();
    sk_base.add_constrained_rect(-40.0, -25.0, 80.0, 50.0);
    let f_sk_base = doc.push_feature(
        "Sketch_Base",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_base,
        },
    );
    doc.push_feature(
        "Extrude_Base",
        FeatureKind::ExtrudeBoss {
            sketch_id: f_sk_base,
            depth_mm: 30.0,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_slot = Sketch2D::new();
    sk_slot.add_constrained_rect(-1.0, -30.0, 2.0, 60.0);
    let f_sk_slot = doc.push_feature(
        "Sketch_TopSplitSlot",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 30.0),
            plane_feature_id: None,
            sketch: sk_slot,
        },
    );
    doc.push_feature(
        "Cut_TopSplitSlot",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_slot,
            depth_mm: 6.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    let mut sk_bl = Sketch2D::new();
    sk_bl.add_circle(-22.0, 0.0, 5.0, false);
    let f_sk_bl = doc.push_feature(
        "Sketch_BoreLeft",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_bl,
        },
    );
    doc.push_feature(
        "Cut_BoreLeft",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_bl,
            depth_mm: 35.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let mut sk_br = Sketch2D::new();
    sk_br.add_circle(22.0, 0.0, 5.0, false);
    let f_sk_br = doc.push_feature(
        "Sketch_BoreRight",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_br,
        },
    );
    doc.push_feature(
        "Cut_BoreRight",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_br,
            depth_mm: 35.0,
            through_all: true,
            symmetric: false,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.25);
    assert!(
        !out.has_errors(),
        "stepped twin-bore rebuild failed: {:?}",
        out.diagnostics
    );
    (doc, out)
}

fn rewrite_step_entity_ids_and_reverse_faces(step_txt: &str, id_offset: u64) -> String {
    // Remaps EVERY `#id` via a strictly order-reversing bijection `new_id = id_offset + (max_id - old_id)`
    // AND reverses the face-id list inside `CLOSED_SHELL('',(...))` and `SHAPE_ASPECT_RELATIONSHIP`
    // order, proving hydration resolves strictly by 3D geometry & role (NEVER by `#id` or position!).
    let mut max_id = 0u64;
    let bytes = step_txt.as_bytes();
    let mut i = 0usize;
    let mut in_str = false;
    while i < bytes.len() {
        let b = bytes[i];
        if in_str {
            if b == b'\'' {
                if i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                    i += 2;
                    continue;
                }
                in_str = false;
            }
            i += 1;
            continue;
        }
        if b == b'\'' {
            in_str = true;
            i += 1;
            continue;
        }
        if b == b'#' {
            let start = i + 1;
            let mut j = start;
            while j < bytes.len() && bytes[j].is_ascii_digit() {
                j += 1;
            }
            if j > start {
                if let Ok(id) = step_txt[start..j].parse::<u64>() {
                    max_id = max_id.max(id);
                }
                i = j;
                continue;
            }
        }
        i += 1;
    }

    let remap = |old: u64| -> u64 { id_offset + (max_id - old) + 1 };
    let mut remapped = String::with_capacity(step_txt.len() + 64);
    let mut idx = 0usize;
    in_str = false;
    while idx < bytes.len() {
        let b = bytes[idx];
        if in_str {
            remapped.push(b as char);
            if b == b'\'' {
                if idx + 1 < bytes.len() && bytes[idx + 1] == b'\'' {
                    remapped.push('\'');
                    idx += 2;
                    continue;
                }
                in_str = false;
            }
            idx += 1;
            continue;
        }
        if b == b'\'' {
            in_str = true;
            remapped.push('\'');
            idx += 1;
            continue;
        }
        if b == b'#' {
            let start = idx + 1;
            let mut j = start;
            while j < bytes.len() && bytes[j].is_ascii_digit() {
                j += 1;
            }
            if j > start {
                if let Ok(old_id) = step_txt[start..j].parse::<u64>() {
                    remapped.push('#');
                    remapped.push_str(&remap(old_id).to_string());
                    idx = j;
                    continue;
                }
            }
        }
        remapped.push(b as char);
        idx += 1;
    }

    // Reverse CLOSED_SHELL face list order and reverse DATA statement order!
    let data_pos = remapped.find("DATA;").expect("DATA;") + 5;
    let endsec_pos = remapped[data_pos..].find("ENDSEC;").expect("ENDSEC;") + data_pos;
    let header_part = &remapped[..data_pos];
    let data_part = &remapped[data_pos..endsec_pos];
    let tail_part = &remapped[endsec_pos..];

    let mut stmts: Vec<String> = data_part
        .split(';')
        .map(|s| s.trim())
        .filter(|s| !s.is_empty())
        .map(|stmt| {
            if let Some(cs_pos) = stmt.find("CLOSED_SHELL(") {
                if let Some(list_start) = stmt[cs_pos..].find(",(") {
                    let abs_start = cs_pos + list_start + 2;
                    if let Some(list_end) = stmt[abs_start..].find(')') {
                        let abs_end = abs_start + list_end;
                        let mut refs: Vec<&str> = stmt[abs_start..abs_end]
                            .split(',')
                            .map(str::trim)
                            .filter(|s| !s.is_empty())
                            .collect();
                        refs.reverse();
                        let mut rebuilt = String::with_capacity(stmt.len());
                        rebuilt.push_str(&stmt[..abs_start]);
                        rebuilt.push_str(&refs.join(","));
                        rebuilt.push_str(&stmt[abs_end..]);
                        return format!("{rebuilt};");
                    }
                }
            }
            format!("{stmt};")
        })
        .collect();
    stmts.reverse();

    let mut out = String::with_capacity(remapped.len() + 32);
    out.push_str(header_part);
    out.push('\n');
    for s in stmts {
        out.push_str(&s);
        out.push('\n');
    }
    out.push_str(tail_part);
    out
}

struct SteppedTwinBoreStepIds {
    max_id: u64,
    pds_id: u64,
    ctx_id: u64,
    absr_id: u64,
    mm_id: u64,
    top_left_fid: u64,
    top_right_fid: u64,
    bottom_fid: u64,
    floor_fid: u64,
    bore_left_fids: Vec<u64>,
    bore_right_fids: Vec<u64>,
    any_edge_curve_id: u64,
}

fn discover_stepped_twin_bore_step_faces(base_txt: &str) -> SteppedTwinBoreStepIds {
    let (max_id, pds_id, ctx_id, absr_id) = find_step_header_ids(base_txt);
    let mm_id = find_mm_unit_id(base_txt);
    assert!(pds_id > 0 && ctx_id > 0 && absr_id > 0 && mm_id > 0);

    let mut adv_face_ids: Vec<u64> = Vec::new();
    let mut any_edge_curve_id = 0u64;
    for stmt in base_txt.split(';') {
        let t = stmt.trim();
        if let Some(rest) = t.strip_prefix('#') {
            if let Some(eq) = rest.find('=') {
                if let Ok(id) = rest[..eq].trim().parse::<u64>() {
                    let rhs = rest[eq + 1..].trim();
                    if rhs.starts_with("ADVANCED_FACE(") {
                        adv_face_ids.push(id);
                    } else if rhs.starts_with("EDGE_CURVE(") && any_edge_curve_id == 0 {
                        any_edge_curve_id = id;
                    }
                }
            }
        }
    }
    let mut probe_extra = String::new();
    let mut cur = max_id + 100;
    for (idx, &fid) in adv_face_ids.iter().enumerate() {
        let sa = cur;
        let gisu = cur + 1;
        let df = cur + 2;
        let sar1 = cur + 3;
        let dat = cur + 4;
        let sar2 = cur + 5;
        cur += 6;
        probe_extra.push_str(&format!(
            "#{sa} = SHAPE_ASPECT('F{idx}',$,#{pds_id},.T.);\n\
             #{gisu} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{sa},#{absr_id},#{fid});\n\
             #{df} = ( COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('DF{idx}','',#{pds_id},.T.) );\n\
             #{sar1} = SHAPE_ASPECT_RELATIONSHIP('','',#{df},#{sa});\n\
             #{dat} = DATUM('',$,#{pds_id},.F.,'D{idx}');\n\
             #{sar2} = SHAPE_ASPECT_RELATIONSHIP('',$,#{df},#{dat});\n"
        ));
    }
    let probe_pmi =
        parse_step_ap242_semantic_pmi(&append_before_data_endsec(base_txt, &probe_extra));
    let mut top_left_fid = 0u64;
    let mut top_right_fid = 0u64;
    let mut bottom_fid = 0u64;
    let mut floor_fid = 0u64;
    let mut bore_left_fids: Vec<u64> = Vec::new();
    let mut bore_right_fids: Vec<u64> = Vec::new();
    for d in &probe_pmi.datums {
        if let Some(f) = d.target_faces.first() {
            match f.surface_kind {
                StepPmiFaceSurfaceKind::Plane => {
                    if let (Some(n), Some(o), Some(vc)) =
                        (f.plane_normal, f.plane_origin_mm, f.vertex_centroid_mm)
                    {
                        if n[1].abs() > 0.95 {
                            if (o[1] - 30.0).abs() < 0.1 && vc[0] < -5.0 {
                                top_left_fid = f.entity_id;
                            } else if (o[1] - 30.0).abs() < 0.1 && vc[0] > 5.0 {
                                top_right_fid = f.entity_id;
                            } else if o[1].abs() < 0.1 {
                                bottom_fid = f.entity_id;
                            } else if (o[1] - 24.0).abs() < 0.1 {
                                floor_fid = f.entity_id;
                            }
                        }
                    }
                }
                StepPmiFaceSurfaceKind::Cylinder => {
                    if let Some(o) = f.plane_origin_mm {
                        if (o[0] + 22.0).abs() < 1.0 {
                            bore_left_fids.push(f.entity_id);
                        } else if (o[0] - 22.0).abs() < 1.0 {
                            bore_right_fids.push(f.entity_id);
                        }
                    }
                }
                _ => {}
            }
        }
    }
    assert!(
        top_left_fid > 0
            && top_right_fid > 0
            && bottom_fid > 0
            && floor_fid > 0
            && !bore_left_fids.is_empty()
            && !bore_right_fids.is_empty()
            && any_edge_curve_id > 0
    );
    SteppedTwinBoreStepIds {
        max_id,
        pds_id,
        ctx_id,
        absr_id,
        mm_id,
        top_left_fid,
        top_right_fid,
        bottom_fid,
        floor_fid,
        bore_left_fids,
        bore_right_fids,
        any_edge_curve_id,
    }
}

#[test]
fn cycle10_step_import_secondary_role_partial_member_and_ambiguity_gate() {
    // Comprehensive self-contained Cycle 10 P1 regression suite covering ALL 6 scenarios:
    // (a) Valid primary + secondary pair -> complete & StrictLossless passes
    // (b) Unreachable AND EDGE_CURVE missing required secondary role -> unresolved > 0,
    //     is_release_grade_complete = false, MissingRequiredSecondaryTarget, StrictLossless blocked!
    // (c) Swapped STEP entity IDs & reversed CLOSED_SHELL/aspect face order -> identical live
    //     primary & secondary faces by genuine 3D geometry & role (NEVER positional index!)
    // (d) Genuine single-feature DIMENSIONAL_SIZE diameter control -> complete & StrictLossless passes
    // (e) Partially missing members in 2-face composite aspect (1/2) on Dimension AND Datum ->
    //     visible partial info preserved, BUT is_release_grade_complete = false & StrictLossless blocked!
    // (f) Ambiguous geometric match (2 indistinguishable coplanar Y=30 candidates) -> fail-closed
    //     AmbiguousTargetFace, NEVER arbitrary FaceId tie-breaker, StrictLossless blocked!
    let tmp =
        std::env::temp_dir().join(format!("hainbuch_c10_ref_integrity_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).expect("mkdir");

    let (_src_doc, src_out) = build_stepped_twin_bore_solid();
    let solid = src_out.solid.as_ref().expect("solid");
    let base_path = tmp.join("base_solid.step");
    solid
        .export_step_ap242(&base_path)
        .expect("export base STEP");
    let base_txt = std::fs::read_to_string(&base_path).expect("read base STEP");
    let SteppedTwinBoreStepIds {
        max_id,
        pds_id,
        ctx_id,
        absr_id,
        mm_id,
        top_left_fid,
        top_right_fid,
        bottom_fid,
        floor_fid,
        bore_left_fids,
        bore_right_fids: _bore_right_fids,
        any_edge_curve_id,
    } = discover_stepped_twin_bore_step_faces(&base_txt);
    let b = max_id + 500;

    let offbody_plane = format!(
        "#{0} = CARTESIAN_POINT('',(0.0,999.0,0.0));\n\
         #{1} = DIRECTION('',(0.0,1.0,0.0));\n\
         #{2} = DIRECTION('',(1.0,0.0,0.0));\n\
         #{3} = AXIS2_PLACEMENT_3D('',#{0},#{1},#{2});\n\
         #{4} = PLANE('',#{3});\n\
         #{5} = ADVANCED_FACE('OffBody_Y999',(),#{4},.T.);\n",
        b,
        b + 1,
        b + 2,
        b + 3,
        b + 4,
        b + 5
    );
    let offbody_fid = b + 5;
    let ambig_plane = format!(
        "#{0} = CARTESIAN_POINT('',(0.0,30.0,0.0));\n\
         #{1} = DIRECTION('',(0.0,1.0,0.0));\n\
         #{2} = DIRECTION('',(1.0,0.0,0.0));\n\
         #{3} = AXIS2_PLACEMENT_3D('',#{0},#{1},#{2});\n\
         #{4} = PLANE('',#{3});\n\
         #{5} = ADVANCED_FACE('Ambig_Y30_NoBounds',(),#{4},.T.);\n",
        b + 10,
        b + 11,
        b + 12,
        b + 13,
        b + 14,
        b + 15
    );
    let ambig_fid = b + 15;

    let hydrate_and_check_strict = |name: &str, step_text: &str| {
        let p = tmp.join(format!("{name}.step"));
        std::fs::write(&p, step_text).expect("write scenario STEP");
        let (mut doc, out) = import_via_desktop_pipeline(&p);
        assert!(
            !out.has_errors(),
            "{name}: import error {:?}",
            out.diagnostics
        );
        let hrep = doc
            .hydrate_step_semantic_pmi(&p, &out.mesh, &out.tnp_registry)
            .expect("hydrate scenario PMI");
        let drw_cfg = DrawingDocument::for_part(&doc);
        let drw = generate_drawing(
            &doc,
            out.solid.as_ref().expect("solid"),
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &drw_cfg,
        );
        let strict_out = tmp.join(format!("{name}_strict_out.step"));
        let strict_res = export_document_step_ap242_with_fidelity(
            &doc,
            out.solid.as_ref().expect("solid"),
            &drw,
            &strict_out,
            Some(&out.tnp_registry),
            true,
            StepAp242ExportFidelityPolicy::StrictLossless,
        );
        (doc, out, hrep, strict_res, strict_out)
    };

    // --- (a) Valid two-role DIMENSIONAL_LOCATION pair (2-face Top -> Bottom = 30.0 +/- 0.05 mm) ---
    let step_a = append_before_data_endsec(
        &base_txt,
        &format!(
            "#{0} = COMPOSITE_SHAPE_ASPECT('TopPads','',#{pds_id},.T.);\n\
             #{1} = SHAPE_ASPECT('TopL',$,#{pds_id},.T.);\n\
             #{2} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{1},#{absr_id},#{top_left_fid});\n\
             #{3} = SHAPE_ASPECT('TopR',$,#{pds_id},.T.);\n\
             #{4} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{3},#{absr_id},#{top_right_fid});\n\
             #{5} = SHAPE_ASPECT_RELATIONSHIP('','',#{0},#{1});\n\
             #{6} = SHAPE_ASPECT_RELATIONSHIP('','',#{0},#{3});\n\
             #{7} = SHAPE_ASPECT('BotPlane',$,#{pds_id},.T.);\n\
             #{8} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{7},#{absr_id},#{bottom_fid});\n\
             #{9} = DIMENSIONAL_LOCATION('linear distance','',#{0},#{7});\n\
             #{10} = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(30.0),#{mm_id}) REPRESENTATION_ITEM('nominal value') );\n\
             #{11} = SHAPE_DIMENSION_REPRESENTATION('',(#{10}),#{ctx_id});\n\
             #{12} = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{9},#{11});\n\
             #{13} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(-0.05),#{mm_id});\n\
             #{14} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#{mm_id});\n\
             #{15} = TOLERANCE_VALUE(#{13},#{14});\n\
             #{16} = PLUS_MINUS_TOLERANCE(#{15},#{9});\n",
            b + 20, b + 21, b + 22, b + 23, b + 24, b + 25, b + 26, b + 27, b + 28,
            b + 29, b + 30, b + 31, b + 32, b + 33, b + 34, b + 35, b + 36
        ),
    );
    let (doc_a, out_a, rep_a, strict_a, _strict_a_path) =
        hydrate_and_check_strict("case_a_valid_pair", &step_a);
    assert_eq!(rep_a.unresolved_target_count, 0);
    assert_eq!(rep_a.missing_secondary_target_count, 0);
    assert_eq!(rep_a.partial_multi_face_count, 0);
    assert_eq!(rep_a.ambiguous_target_count, 0);
    assert!(rep_a.is_release_grade_complete);
    let exp_a = strict_a.expect("(a) Valid pair must pass StrictLossless");
    assert!(exp_a.semantic_loss_report.is_lossless);
    assert_eq!(exp_a.bound_dimension_count, 1);
    let dim_a = &doc_a.pmi_dimensions[0];
    assert_eq!(dim_a.resolved_primary_members(), 2);
    assert_eq!(dim_a.resolved_secondary_members(), 1);
    let a_prim_centroids: std::collections::BTreeSet<[i64; 3]> = dim_a
        .target_faces
        .iter()
        .map(|fb| {
            let f = out_a
                .mesh
                .faces
                .iter()
                .find(|f| Some(f.id) == fb.target_face_id)
                .expect("live prim face");
            let c = f.centroid_world_f64();
            [
                (c[0] * 100.0).round() as i64,
                (c[1] * 100.0).round() as i64,
                (c[2] * 100.0).round() as i64,
            ]
        })
        .collect();
    let a_sec_centroids: std::collections::BTreeSet<[i64; 3]> = dim_a
        .secondary_faces
        .iter()
        .map(|fb| {
            let f = out_a
                .mesh
                .faces
                .iter()
                .find(|f| Some(f.id) == fb.target_face_id)
                .expect("live sec face");
            let c = f.centroid_world_f64();
            [
                (c[0] * 100.0).round() as i64,
                (c[1] * 100.0).round() as i64,
                (c[2] * 100.0).round() as i64,
            ]
        })
        .collect();

    // --- (b1) Unreachable secondary face -> fail-closed & StrictLossless pre-write block! ---
    let step_b1 = append_before_data_endsec(
        &base_txt,
        &format!(
            "{offbody_plane}\
             #{0} = SHAPE_ASPECT('PrimaryFloor',$,#{pds_id},.T.);\n\
             #{1} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{0},#{absr_id},#{floor_fid});\n\
             #{2} = SHAPE_ASPECT('UnreachableSec',$,#{pds_id},.T.);\n\
             #{3} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{2},#{absr_id},#{offbody_fid});\n\
             #{4} = DIMENSIONAL_LOCATION('linear distance','',#{0},#{2});\n\
             #{5} = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(24.0),#{mm_id}) REPRESENTATION_ITEM('nominal value') );\n\
             #{6} = SHAPE_DIMENSION_REPRESENTATION('',(#{5}),#{ctx_id});\n\
             #{7} = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{4},#{6});\n",
            b + 20, b + 21, b + 22, b + 23, b + 24, b + 25, b + 26, b + 27
        ),
    );
    let (doc_b1, _out_b1, rep_b1, strict_b1, strict_b1_path) =
        hydrate_and_check_strict("case_b1_unreachable_sec", &step_b1);
    assert!(rep_b1.unresolved_target_count > 0);
    assert_eq!(rep_b1.missing_secondary_target_count, 1);
    assert!(!rep_b1.is_release_grade_complete);
    assert!(doc_b1
        .pmi_unsupported_or_complex
        .iter()
        .any(|u| u.kind == StepPmiUnsupportedKind::MissingRequiredSecondaryTarget));
    assert!(
        strict_b1.is_err(),
        "(b1) Unreachable secondary role MUST block StrictLossless"
    );
    assert!(
        !strict_b1_path.exists() && !strict_b1_path.with_extension("pmi.json").exists(),
        "(b1) StrictLossless refusal MUST NOT create any file on disk"
    );

    // --- (b2) Non-face (EDGE_CURVE) secondary target -> fail-closed & StrictLossless block! ---
    let step_b2 = append_before_data_endsec(
        &base_txt,
        &format!(
            "#{0} = SHAPE_ASPECT('PrimaryFloor',$,#{pds_id},.T.);\n\
             #{1} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{0},#{absr_id},#{floor_fid});\n\
             #{2} = SHAPE_ASPECT('EdgeSec',$,#{pds_id},.T.);\n\
             #{3} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{2},#{absr_id},#{any_edge_curve_id});\n\
             #{4} = DIMENSIONAL_LOCATION('linear distance','',#{0},#{2});\n\
             #{5} = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(24.0),#{mm_id}) REPRESENTATION_ITEM('nominal value') );\n\
             #{6} = SHAPE_DIMENSION_REPRESENTATION('',(#{5}),#{ctx_id});\n\
             #{7} = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{4},#{6});\n",
            b + 20, b + 21, b + 22, b + 23, b + 24, b + 25, b + 26, b + 27
        ),
    );
    let (doc_b2, _out_b2, rep_b2, strict_b2, strict_b2_path) =
        hydrate_and_check_strict("case_b2_edge_curve_sec", &step_b2);
    assert!(rep_b2.unresolved_target_count > 0);
    assert_eq!(rep_b2.missing_secondary_target_count, 1);
    assert!(!rep_b2.is_release_grade_complete);
    assert!(doc_b2.pmi_unsupported_or_complex.iter().any(|u| {
        u.kind == StepPmiUnsupportedKind::MissingRequiredSecondaryTarget
            && u.detail.contains("EDGE_CURVE")
    }));
    assert!(strict_b2.is_err());
    assert!(!strict_b2_path.exists() && !strict_b2_path.with_extension("pmi.json").exists());

    // --- (c) Swapped STEP entity IDs & reversed CLOSED_SHELL + DATA statement order ---
    let step_c = rewrite_step_entity_ids_and_reverse_faces(&step_a, 50_000);
    let (doc_c, out_c, rep_c, strict_c, _strict_c_path) =
        hydrate_and_check_strict("case_c_swapped_ids_reversed_faces", &step_c);
    assert!(
        rep_c.is_release_grade_complete && rep_c.unresolved_target_count == 0,
        "(c) Swapped IDs & reversed face order must stay 100% complete: {:?}",
        rep_c.warnings
    );
    assert!(
        strict_c
            .expect("(c) must pass StrictLossless")
            .semantic_loss_report
            .is_lossless
    );
    let dim_c = &doc_c.pmi_dimensions[0];
    let c_prim_centroids: std::collections::BTreeSet<[i64; 3]> = dim_c
        .target_faces
        .iter()
        .map(|fb| {
            let f = out_c
                .mesh
                .faces
                .iter()
                .find(|f| Some(f.id) == fb.target_face_id)
                .expect("live prim face c");
            let c = f.centroid_world_f64();
            [
                (c[0] * 100.0).round() as i64,
                (c[1] * 100.0).round() as i64,
                (c[2] * 100.0).round() as i64,
            ]
        })
        .collect();
    let c_sec_centroids: std::collections::BTreeSet<[i64; 3]> = dim_c
        .secondary_faces
        .iter()
        .map(|fb| {
            let f = out_c
                .mesh
                .faces
                .iter()
                .find(|f| Some(f.id) == fb.target_face_id)
                .expect("live sec face c");
            let c = f.centroid_world_f64();
            [
                (c[0] * 100.0).round() as i64,
                (c[1] * 100.0).round() as i64,
                (c[2] * 100.0).round() as i64,
            ]
        })
        .collect();
    assert_eq!(
        c_prim_centroids, a_prim_centroids,
        "(c) Swapped STEP IDs / reversed faces MUST resolve exact same 3D primary faces"
    );
    assert_eq!(
        c_sec_centroids, a_sec_centroids,
        "(c) Swapped STEP IDs / reversed faces MUST resolve exact same 3D secondary face"
    );

    // --- (d) Single-feature DIMENSIONAL_SIZE diameter control (NO required secondary role!) ---
    let bore_l_fid = bore_left_fids[0];
    let step_d = append_before_data_endsec(
        &base_txt,
        &format!(
            "#{0} = SHAPE_ASPECT('BoreL',$,#{pds_id},.T.);\n\
             #{1} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{0},#{absr_id},#{bore_l_fid});\n\
             #{2} = DIMENSIONAL_SIZE(#{0},'diameter');\n\
             #{3} = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(10.0),#{mm_id}) REPRESENTATION_ITEM('nominal value') );\n\
             #{4} = SHAPE_DIMENSION_REPRESENTATION('',(#{3}),#{ctx_id});\n\
             #{5} = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{2},#{4});\n",
            b + 20, b + 21, b + 22, b + 23, b + 24, b + 25
        ),
    );
    let (doc_d, _out_d, rep_d, strict_d, _strict_d_path) =
        hydrate_and_check_strict("case_d_single_feature_size", &step_d);
    assert_eq!(rep_d.unresolved_target_count, 0);
    assert_eq!(rep_d.missing_secondary_target_count, 0);
    assert!(rep_d.is_release_grade_complete);
    assert_eq!(doc_d.pmi_dimensions[0].expected_secondary_members(), 0);
    assert!(
        strict_d
            .expect("(d) Single-feature DIMENSIONAL_SIZE must pass StrictLossless")
            .semantic_loss_report
            .is_lossless
    );

    // --- (e) Partially missing members in a 2-face composite aspect (1/2 resolved) ---
    let step_e = append_before_data_endsec(
        &base_txt,
        &format!(
            "{offbody_plane}\
             #{0} = ( COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('PartialDatumA','',#{pds_id},.T.) );\n\
             #{1} = SHAPE_ASPECT('M1',$,#{pds_id},.T.);\n\
             #{2} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{1},#{absr_id},#{top_left_fid});\n\
             #{3} = SHAPE_ASPECT('M2',$,#{pds_id},.T.);\n\
             #{4} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{3},#{absr_id},#{offbody_fid});\n\
             #{5} = SHAPE_ASPECT_RELATIONSHIP('','',#{0},#{1});\n\
             #{6} = SHAPE_ASPECT_RELATIONSHIP('','',#{0},#{3});\n\
             #{7} = DATUM('',$,#{pds_id},.F.,'A');\n\
             #{8} = SHAPE_ASPECT_RELATIONSHIP('',$,#{0},#{7});\n\
             #{9} = SHAPE_ASPECT('SecBot',$,#{pds_id},.T.);\n\
             #{10} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{9},#{absr_id},#{bottom_fid});\n\
             #{11} = DIMENSIONAL_LOCATION('linear distance','',#{0},#{9});\n\
             #{12} = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(30.0),#{mm_id}) REPRESENTATION_ITEM('nominal value') );\n\
             #{13} = SHAPE_DIMENSION_REPRESENTATION('',(#{12}),#{ctx_id});\n\
             #{14} = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{11},#{13});\n",
            b + 20, b + 21, b + 22, b + 23, b + 24, b + 25, b + 26, b + 27, b + 28,
            b + 29, b + 30, b + 31, b + 32, b + 33, b + 34
        ),
    );
    let (doc_e, _out_e, rep_e, strict_e, strict_e_path) =
        hydrate_and_check_strict("case_e_partial_multiface", &step_e);
    assert!(rep_e.unresolved_target_count >= 2);
    assert!(rep_e.partial_multi_face_count >= 2);
    assert!(!rep_e.is_release_grade_complete);
    // Visible partial info preserved on BOTH Datum A (1/2) AND Dimension (1/2):
    assert_eq!(doc_e.pmi_datum_scopes.len(), 1);
    assert_eq!(doc_e.pmi_datum_scopes[0].expected_members, 2);
    assert_eq!(doc_e.pmi_datum_scopes[0].resolved_members, 1);
    assert_eq!(doc_e.pmi_dimensions[0].expected_primary_members(), 2);
    assert_eq!(doc_e.pmi_dimensions[0].resolved_primary_members(), 1);
    assert!(
        doc_e
            .pmi_unsupported_or_complex
            .iter()
            .filter(|u| u.kind == StepPmiUnsupportedKind::PartialMultiFaceResolution)
            .count()
            >= 2
    );
    assert!(
        strict_e.is_err(),
        "(e) Partial 1/2 multi-face MUST block StrictLossless"
    );
    assert!(!strict_e_path.exists() && !strict_e_path.with_extension("pmi.json").exists());

    // --- (f) Ambiguous geometric match (Y=30 plane with no bounds vs TopLeft & TopRight) ---
    let step_f = append_before_data_endsec(
        &base_txt,
        &format!(
            "{ambig_plane}\
             #{0} = SHAPE_ASPECT('AmbigTop',$,#{pds_id},.T.);\n\
             #{1} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{0},#{absr_id},#{ambig_fid});\n\
             #{2} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.015),#{mm_id});\n\
             #{3} = FLATNESS_TOLERANCE('Flat_Ambig','',#{2},#{0});\n",
            b + 20,
            b + 21,
            b + 22,
            b + 23
        ),
    );
    let (doc_f, _out_f, rep_f, strict_f, strict_f_path) =
        hydrate_and_check_strict("case_f_ambiguous_geom", &step_f);
    assert!(rep_f.unresolved_target_count > 0);
    assert_eq!(rep_f.ambiguous_target_count, 1);
    assert!(!rep_f.is_release_grade_complete);
    assert!(
        doc_f.pmi_gdt.is_empty(),
        "(f) Ambiguous geometric match MUST NOT pick an arbitrary FaceId"
    );
    assert!(doc_f
        .pmi_unsupported_or_complex
        .iter()
        .any(|u| u.kind == StepPmiUnsupportedKind::AmbiguousTargetFace));
    assert!(
        strict_f.is_err(),
        "(f) Ambiguous target MUST block StrictLossless"
    );
    assert!(!strict_f_path.exists() && !strict_f_path.with_extension("pmi.json").exists());

    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn cycle10_duplicate_gdt_spec_entity_identity_vs_xcaf_hints() {
    // Dedicated regression test for Requirement 2 (GDT Entity Identity vs XCAF Hints):
    // 1. Two distinct Ø10 mm bores (BoreLeft X=-22, BoreRight X=+22) each carrying the EXACT SAME
    //    GDT spec (`Perpendicularity Ø0.025 | A`, identical name `'Perp_SameSpec'`).
    //    - Real STEP + OCCT XCAF round-trip: each binds strictly to its OWN bore (zero cross-wiring!)
    //      and achieves `is_release_grade_complete == true` + `StrictLossless` PASS!
    //    - Partial XCAF (only hinting BoreRight): BoreLeft STILL binds strictly to BoreLeft
    //      (`Part21GeomMatch`), NEVER hijacked onto BoreRight!
    // 2. Ambiguous Part-21 GDT sharing exact `(Flatness, 0.015, [])` with a second unambiguous GDT
    //    whose face IS hinted in XCAF -> ambiguous GDT MUST fail closed as `AmbiguousTargetFace`,
    //    NEVER grabbing the other GDT's XCAF hint!
    // 3. Adversarial close-candidate test (synthetic twin-face mesh within bbox_tol, XCAF hinting
    //    only face 2) -> face 1's GDT MUST stay on face 1 (geometric score 0.0 beats XCAF hint on
    //    face 2; ZERO cross-wiring!).
    let tmp = std::env::temp_dir().join(format!("hainbuch_c10_dup_gdt_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).expect("mkdir");

    let (_src_doc, src_out) = build_stepped_twin_bore_solid();
    let solid = src_out.solid.as_ref().expect("solid");
    let base_path = tmp.join("base_solid.step");
    solid
        .export_step_ap242(&base_path)
        .expect("export base STEP");
    let base_txt = std::fs::read_to_string(&base_path).expect("read base STEP");
    let SteppedTwinBoreStepIds {
        max_id,
        pds_id,
        ctx_id: _ctx_id,
        absr_id,
        mm_id,
        top_left_fid,
        top_right_fid,
        bottom_fid,
        floor_fid: _floor_fid,
        bore_left_fids,
        bore_right_fids,
        any_edge_curve_id: _edge_id,
    } = discover_stepped_twin_bore_step_faces(&base_txt);

    // 1. Export real AP242 STEP via Hainbuch XCAF with TWO identical `Perpendicularity Ø0.025 | A`
    //    specs on BoreLeft and BoreRight, then re-import & hydrate with real OCCT XCAF readback!
    let live_bot = src_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] < -0.95)
        .expect("bottom");
    let live_bl = src_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.centroid_world_f64()[0] < -15.0)
        .expect("BoreLeft");
    let live_br = src_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.centroid_world_f64()[0] > 15.0)
        .expect("BoreRight");
    let mut dup_doc = PartDocument::empty("DupGdtTwoBores");
    dup_doc.pmi_datums.push(DatumTag {
        letter: "A".into(),
        x_mm: 15.0,
        y_mm: 15.0,
        target_face_id: Some(live_bot.id),
        ..Default::default()
    });
    dup_doc.pmi_gdt.extend([
        GdtCallout {
            symbol: GdtSymbol::Perpendicularity,
            tolerance_mm: 0.025,
            datum: "A".into(),
            note: "Perp_SameSpec Ø0.025 | A".into(),
            target_face_id: Some(live_bl.id),
            ..Default::default()
        },
        GdtCallout {
            symbol: GdtSymbol::Perpendicularity,
            tolerance_mm: 0.025,
            datum: "A".into(),
            note: "Perp_SameSpec Ø0.025 | A".into(),
            target_face_id: Some(live_br.id),
            ..Default::default()
        },
    ]);
    dup_doc.sync_pmi_bindings(&src_out.mesh, &src_out.tnp_registry);
    let dup_drw_cfg = DrawingDocument::for_part(&dup_doc);
    let dup_drw = generate_drawing(
        &dup_doc,
        solid,
        &src_out.mesh,
        &src_out.mass_props,
        src_out.mass_grams,
        &dup_drw_cfg,
    );
    let dup_step_path = tmp.join("dup_gdt_two_bores.step");
    let dup_exp = export_document_step_ap242_with_fidelity(
        &dup_doc,
        solid,
        &dup_drw,
        &dup_step_path,
        Some(&src_out.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("export duplicate-spec twin-bore AP242");
    assert!(dup_exp.semantic_loss_report.is_lossless);
    assert_eq!(dup_exp.bound_gdt_count, 2);

    // Re-import & hydrate with real OCCT STEPCAFControl_Reader XCAF readback!
    let (mut rt_doc, rt_out) = import_via_desktop_pipeline(&dup_step_path);
    assert!(!rt_out.has_errors());
    let rt_rep = rt_doc
        .hydrate_step_semantic_pmi(&dup_step_path, &rt_out.mesh, &rt_out.tnp_registry)
        .expect("re-hydrate duplicate-spec twin-bore STEP");
    assert!(
        rt_rep.is_release_grade_complete && rt_rep.unresolved_target_count == 0,
        "Duplicate-spec twin-bore STEP must hydrate 100% cleanly: {:?}",
        rt_rep.warnings
    );
    assert_eq!(rt_doc.pmi_gdt.len(), 2);
    assert_eq!(rt_doc.pmi_gdt_scopes.len(), 2);
    let f0 = rt_doc.pmi_gdt[0].target_face_id.expect("gdt0 face");
    let f1 = rt_doc.pmi_gdt[1].target_face_id.expect("gdt1 face");
    assert_ne!(
        f0, f1,
        "Identical-spec GDTs on two distinct bores MUST bind two distinct bore faces!"
    );
    let x0 = rt_out
        .mesh
        .faces
        .iter()
        .find(|f| f.id == f0)
        .expect("f0")
        .centroid_world_f64()[0];
    let x1 = rt_out
        .mesh
        .faces
        .iter()
        .find(|f| f.id == f1)
        .expect("f1")
        .centroid_world_f64()[0];
    assert!(
        (x0 < -15.0 && x1 > 15.0) || (x0 > 15.0 && x1 < -15.0),
        "Expected one GDT on X=-22 bore and one on X=+22 bore, got x0={x0}, x1={x1}"
    );
    assert!(
        rt_doc.pmi_gdt_scopes.iter().all(|s| s
            .member_faces
            .iter()
            .all(|fb| fb.match_source == "Part21+XcafGeomMatch")),
        "Each duplicate-spec GDT must be individually corroborated by its OWN XCAF entry: {:?}",
        rt_doc.pmi_gdt_scopes
    );

    // 2. Ambiguous Part-21 GDT + unambiguous identical-spec GDT with XCAF hinting ONLY the second:
    //    the ambiguous GDT MUST NOT grab the second GDT's XCAF hint!
    let (_imp_doc, imp_out) = import_via_desktop_pipeline(&base_path);
    let live_tr = imp_out
        .mesh
        .faces
        .iter()
        .find(|f| f.is_planar && f.normal[1] > 0.95 && f.centroid_world_f64()[0] > 5.0)
        .expect("live TopRight");
    let b = max_id + 600;
    let step_ambig_dup = append_before_data_endsec(
        &base_txt,
        &format!(
            "#{0} = CARTESIAN_POINT('',(0.0,30.0,0.0));\n\
             #{1} = DIRECTION('',(0.0,1.0,0.0));\n\
             #{2} = DIRECTION('',(1.0,0.0,0.0));\n\
             #{3} = AXIS2_PLACEMENT_3D('',#{0},#{1},#{2});\n\
             #{4} = PLANE('',#{3});\n\
             #{5} = ADVANCED_FACE('Ambig_Y30_NoBounds',(),#{4},.T.);\n\
             #{6} = SHAPE_ASPECT('AmbigPad',$,#{pds_id},.T.);\n\
             #{7} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{6},#{absr_id},#{5});\n\
             #{8} = SHAPE_ASPECT('RightPad',$,#{pds_id},.T.);\n\
             #{9} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{8},#{absr_id},#{top_right_fid});\n\
             #{10} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.015),#{mm_id});\n\
             #{11} = FLATNESS_TOLERANCE('Flat_SameSpec','',#{10},#{6});\n\
             #{12} = FLATNESS_TOLERANCE('Flat_SameSpec','',#{10},#{8});\n",
            b,
            b + 1,
            b + 2,
            b + 3,
            b + 4,
            b + 5,
            b + 6,
            b + 7,
            b + 8,
            b + 9,
            b + 10,
            b + 11,
            b + 12
        ),
    );
    let xcaf_right_only = hainbuch_core::step_validation::StepXcafPmiReport {
        occt_version: "7.9.3-synthetic".into(),
        root_count: 1,
        root_face_count: imp_out.mesh.faces.len(),
        datums: Vec::new(),
        dimensions: Vec::new(),
        geom_tolerances: vec![hainbuch_core::step_validation::XcafPmiGeomTolerance {
            kind: "flatness".into(),
            value_mm: 0.015,
            is_diametral: false,
            datum_letters: Vec::new(),
            material_requirement: String::new(),
            zone_modifier: String::new(),
            zone_modifier_value_mm: 0.0,
            modifiers: Vec::new(),
            semantic_name: "Flat_SameSpec".into(),
            face_ids: vec![live_tr.id],
        }],
        face_geometries: vec![hainbuch_core::step_validation::XcafPmiFaceGeometry {
            face_id: live_tr.id,
            surface_kind: "plane".into(),
            area_mm2: live_tr.area_mm2,
            centroid_mm: live_tr.centroid_world_f64(),
            normal: [
                f64::from(live_tr.normal[0]),
                f64::from(live_tr.normal[1]),
                f64::from(live_tr.normal[2]),
            ],
            radius_mm: 0.0,
            axis_origin_mm: live_tr.centroid_world_f64(),
            bbox_min_mm: live_tr.bbox_min_world_f64(),
            bbox_max_mm: live_tr.bbox_max_world_f64(),
        }],
    };
    let hyd_ambig_dup = hainbuch_core::step_validation::hydrate_step_semantic_pmi_from_parts(
        &base_path,
        &step_ambig_dup,
        Some(&xcaf_right_only),
        &imp_out.mesh,
        &imp_out.tnp_registry,
    );
    assert_eq!(
        hyd_ambig_dup.gdt.len(),
        1,
        "Only the unambiguous RightPad GDT may hydrate; ambiguous GDT MUST NOT hijack RightPad's XCAF hint!"
    );
    assert_eq!(hyd_ambig_dup.gdt[0].target_face_id, Some(live_tr.id));
    assert_eq!(hyd_ambig_dup.report.ambiguous_target_count, 1);
    assert!(!hyd_ambig_dup.report.is_release_grade_complete);
    assert!(hyd_ambig_dup.unsupported_or_complex.iter().any(|u| {
        u.step_entity_id == b + 11 && u.kind == StepPmiUnsupportedKind::AmbiguousTargetFace
    }));

    // 3. Adversarial close-pad XCAF cross-wiring resistance:
    //    Two distinct coplanar faces on Y=30 separated by 0.25 mm (BOTH inside bbox_tol!)
    //    carrying identical `Flatness 0.015`, while XCAF ONLY hints Face 2.
    //    Face 1's GDT MUST still bind strictly to Face 1 (`Part21GeomMatch`, ZERO cross-wiring!)
    //    and Face 2's GDT binds strictly to Face 2 (`Part21+XcafGeomMatch`)!
    let synth_mesh = hainbuch_kernel::RenderMesh {
        faces: vec![
            hainbuch_kernel::FaceInfo {
                id: 10,
                centroid: [-1.125, 30.0, 0.0],
                centroid_f64: Some([-1.125, 30.0, 0.0]),
                normal: [0.0, 1.0, 0.0],
                area_mm2: 20.0,
                is_planar: true,
                is_cylindrical: false,
                radius_mm: 0.0,
                cyl_u_span_rad: 0.0,
                cyl_v_span_mm: 0.0,
                has_closed_circular_edge: false,
                axis_origin: [0.0, 30.0, 0.0],
                axis_origin_f64: Some([0.0, 30.0, 0.0]),
                is_internal: false,
                surface_type: hainbuch_kernel::SurfaceKind::Plane,
                bbox_min: [-2.125, 30.0, -5.0],
                bbox_max: [-0.125, 30.0, 5.0],
                bbox_min_f64: Some([-2.125, 30.0, -5.0]),
                bbox_max_f64: Some([-0.125, 30.0, 5.0]),
                adjacency_hash: 101,
            },
            hainbuch_kernel::FaceInfo {
                id: 20,
                centroid: [1.125, 30.0, 0.0],
                centroid_f64: Some([1.125, 30.0, 0.0]),
                normal: [0.0, 1.0, 0.0],
                area_mm2: 20.0,
                is_planar: true,
                is_cylindrical: false,
                radius_mm: 0.0,
                cyl_u_span_rad: 0.0,
                cyl_v_span_mm: 0.0,
                has_closed_circular_edge: false,
                axis_origin: [0.0, 30.0, 0.0],
                axis_origin_f64: Some([0.0, 30.0, 0.0]),
                is_internal: false,
                surface_type: hainbuch_kernel::SurfaceKind::Plane,
                bbox_min: [0.125, 30.0, -5.0],
                bbox_max: [2.125, 30.0, 5.0],
                bbox_min_f64: Some([0.125, 30.0, -5.0]),
                bbox_max_f64: Some([2.125, 30.0, 5.0]),
                adjacency_hash: 202,
            },
        ],
        ..Default::default()
    };
    let close_step = r#"ISO-10303-21;
HEADER;
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1 = ( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) );
#2 = ( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNIT_ASSIGNED_CONTEXT((#1)) REPRESENTATION_CONTEXT('','3D') );
#3 = PRODUCT_DEFINITION_SHAPE('','',#4);
#5 = ADVANCED_BREP_SHAPE_REPRESENTATION('',(),#2);
#10 = CARTESIAN_POINT('',(-2.125,30.0,-5.0));
#11 = CARTESIAN_POINT('',(-0.125,30.0,-5.0));
#12 = CARTESIAN_POINT('',(-0.125,30.0,5.0));
#13 = CARTESIAN_POINT('',(-2.125,30.0,5.0));
#14 = VERTEX_POINT('',#10);
#15 = VERTEX_POINT('',#11);
#16 = VERTEX_POINT('',#12);
#17 = VERTEX_POINT('',#13);
#18 = EDGE_CURVE('',#14,#15,#90,.T.);
#19 = EDGE_CURVE('',#15,#16,#90,.T.);
#20 = EDGE_CURVE('',#16,#17,#90,.T.);
#21 = EDGE_CURVE('',#17,#14,#90,.T.);
#22 = ORIENTED_EDGE('',*,*,#18,.T.);
#23 = ORIENTED_EDGE('',*,*,#19,.T.);
#24 = ORIENTED_EDGE('',*,*,#20,.T.);
#25 = ORIENTED_EDGE('',*,*,#21,.T.);
#26 = EDGE_LOOP('',(#22,#23,#24,#25));
#27 = FACE_OUTER_BOUND('',#26,.T.);
#28 = DIRECTION('',(0.0,1.0,0.0));
#29 = DIRECTION('',(1.0,0.0,0.0));
#30 = AXIS2_PLACEMENT_3D('',#10,#28,#29);
#31 = PLANE('',#30);
#32 = ADVANCED_FACE('ClosePad1',(#27),#31,.T.);
#40 = CARTESIAN_POINT('',(0.125,30.0,-5.0));
#41 = CARTESIAN_POINT('',(2.125,30.0,-5.0));
#42 = CARTESIAN_POINT('',(2.125,30.0,5.0));
#43 = CARTESIAN_POINT('',(0.125,30.0,5.0));
#44 = VERTEX_POINT('',#40);
#45 = VERTEX_POINT('',#41);
#46 = VERTEX_POINT('',#42);
#47 = VERTEX_POINT('',#43);
#48 = EDGE_CURVE('',#44,#45,#90,.T.);
#49 = EDGE_CURVE('',#45,#46,#90,.T.);
#50 = EDGE_CURVE('',#46,#47,#90,.T.);
#51 = EDGE_CURVE('',#47,#44,#90,.T.);
#52 = ORIENTED_EDGE('',*,*,#48,.T.);
#53 = ORIENTED_EDGE('',*,*,#49,.T.);
#54 = ORIENTED_EDGE('',*,*,#50,.T.);
#55 = ORIENTED_EDGE('',*,*,#51,.T.);
#56 = EDGE_LOOP('',(#52,#53,#54,#55));
#57 = FACE_OUTER_BOUND('',#56,.T.);
#58 = AXIS2_PLACEMENT_3D('',#40,#28,#29);
#59 = PLANE('',#58);
#60 = ADVANCED_FACE('ClosePad2',(#57),#59,.T.);
#70 = SHAPE_ASPECT('SA_Pad1',$,#3,.T.);
#71 = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#70,#5,#32);
#72 = SHAPE_ASPECT('SA_Pad2',$,#3,.T.);
#73 = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#72,#5,#60);
#74 = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.015),#1);
#75 = FLATNESS_TOLERANCE('Flat_Close','',#74,#70);
#76 = FLATNESS_TOLERANCE('Flat_Close','',#74,#72);
ENDSEC;
END-ISO-10303-21;
"#;
    let xcaf_pad2_only = hainbuch_core::step_validation::StepXcafPmiReport {
        occt_version: "7.9.3-synthetic".into(),
        root_count: 1,
        root_face_count: 2,
        datums: Vec::new(),
        dimensions: Vec::new(),
        geom_tolerances: vec![hainbuch_core::step_validation::XcafPmiGeomTolerance {
            kind: "flatness".into(),
            value_mm: 0.015,
            is_diametral: false,
            datum_letters: Vec::new(),
            material_requirement: String::new(),
            zone_modifier: String::new(),
            zone_modifier_value_mm: 0.0,
            modifiers: Vec::new(),
            semantic_name: "Flat_Close".into(),
            face_ids: vec![20],
        }],
        face_geometries: vec![hainbuch_core::step_validation::XcafPmiFaceGeometry {
            face_id: 20,
            surface_kind: "plane".into(),
            area_mm2: 20.0,
            centroid_mm: [1.125, 30.0, 0.0],
            normal: [0.0, 1.0, 0.0],
            radius_mm: 0.0,
            axis_origin_mm: [0.0, 30.0, 0.0],
            bbox_min_mm: [0.125, 30.0, -5.0],
            bbox_max_mm: [2.125, 30.0, 5.0],
        }],
    };
    let empty_tnp = hainbuch_core::tnp::TnpRegistry::default();
    let hyd_close = hainbuch_core::step_validation::hydrate_step_semantic_pmi_from_parts(
        Path::new("close_pads.step"),
        close_step,
        Some(&xcaf_pad2_only),
        &synth_mesh,
        &empty_tnp,
    );
    assert!(hyd_close.report.is_release_grade_complete);
    assert_eq!(hyd_close.gdt.len(), 2);
    assert_eq!(
        hyd_close.gdt[0].target_face_id,
        Some(10),
        "ClosePad1 (#75) MUST bind strictly to Face 10 and NEVER be cross-wired onto Face 20 via XCAF union!"
    );
    assert_eq!(
        hyd_close.gdt[1].target_face_id,
        Some(20),
        "ClosePad2 (#76) MUST bind strictly to Face 20"
    );
    assert_eq!(
        hyd_close.gdt_scopes[0].member_faces[0].match_source,
        "Part21GeomMatch"
    );
    assert_eq!(
        hyd_close.gdt_scopes[1].member_faces[0].match_source,
        "Part21+XcafGeomMatch"
    );

    // Silence unused-variable clippy warnings for helper tuple destructuring
    let _ = (top_left_fid, bottom_fid, bore_left_fids, bore_right_fids);
    let _ = std::fs::remove_dir_all(&tmp);
}

#[test]
fn cycle10_multiface_datum_scope_save_reopen_tnp_merge_and_destructive_edit_undo() {
    // Dedicated regression test for Requirement 3 (Multi-Face Datum Scope & TNP / Edit / Save / Reopen):
    // 1. Hydrate a clean 2-pad coplanar Datum A (TopLeft + TopRight = 2/2) + BoreLeft Datum B (1/1)
    //    + DIMENSIONAL_LOCATION (2-face Top -> Bottom = 30.0 +/- 0.05 mm) -> `is_release_grade_complete == true`.
    // 2. Verify `.hcad` & `.hcproj` Save/Reopen preserves `pmi_datum_scopes` (2/2) & `pmi_dimensions`
    //    primary (2/2) & secondary (1/1) bindings intact.
    // 3. Verify `StrictLossless` AP242 export writes BOTH Datum A pads natively into ISO 10303-242
    //    `DATUM_FEATURE` (`COMPOSITE_SHAPE_ASPECT`), verified via BOTH Part-21 AND OCCT XCAF readback!
    // 4. Parametric TNP-Edit #1 (`UnifySameDomain` merge): fill the 2 mm top slot flush with Y=30 so
    //    TopLeft + TopRight merge into 1 unified Y=30 face -> BOTH Datum A member TNP keys resolve
    //    via merge ancestry (`resolved_members == 2 == expected_members`, `resolved_live_face_ids().len() == 1`),
    //    preserving StrictLossless!
    // 5. Parametric TNP-Edit #2 (destructive cut removing TopRight pad) -> Datum A scope drops to `1/2`,
    //    `StrictLossless` IMMEDIATELY refuses pre-write (`!path.exists()`), then Undo restores `2/2`
    //    and `StrictLossless` passes again!
    let tmp = std::env::temp_dir().join(format!(
        "hainbuch_c10_datum_scope_life_{}",
        std::process::id()
    ));
    let _ = std::fs::remove_dir_all(&tmp);
    std::fs::create_dir_all(&tmp).expect("mkdir");

    let (_src_doc, src_out) = build_stepped_twin_bore_solid();
    let solid = src_out.solid.as_ref().expect("solid");
    let base_path = tmp.join("base_solid.step");
    solid
        .export_step_ap242(&base_path)
        .expect("export base STEP");
    let base_txt = std::fs::read_to_string(&base_path).expect("read base STEP");
    let SteppedTwinBoreStepIds {
        max_id,
        pds_id,
        ctx_id,
        absr_id,
        mm_id,
        top_left_fid,
        top_right_fid,
        bottom_fid,
        floor_fid: _floor_fid,
        bore_left_fids,
        bore_right_fids: _bore_right_fids,
        any_edge_curve_id: _edge_id,
    } = discover_stepped_twin_bore_step_faces(&base_txt);
    let b = max_id + 700;
    let bore_l_fid = bore_left_fids[0];
    let step_multi_datum = append_before_data_endsec(
        &base_txt,
        &format!(
            "#{0} = ( COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('DatumA_2Pads','',#{pds_id},.T.) );\n\
             #{1} = SHAPE_ASPECT('PadL',$,#{pds_id},.T.);\n\
             #{2} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{1},#{absr_id},#{top_left_fid});\n\
             #{3} = SHAPE_ASPECT('PadR',$,#{pds_id},.T.);\n\
             #{4} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{3},#{absr_id},#{top_right_fid});\n\
             #{5} = SHAPE_ASPECT_RELATIONSHIP('','',#{0},#{1});\n\
             #{6} = SHAPE_ASPECT_RELATIONSHIP('','',#{0},#{3});\n\
             #{7} = DATUM('',$,#{pds_id},.F.,'A');\n\
             #{8} = SHAPE_ASPECT_RELATIONSHIP('',$,#{0},#{7});\n\
             #{9} = ( COMPOSITE_SHAPE_ASPECT() DATUM_FEATURE() SHAPE_ASPECT('DatumB_Bore','',#{pds_id},.T.) );\n\
             #{10} = SHAPE_ASPECT('BoreL',$,#{pds_id},.T.);\n\
             #{11} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{10},#{absr_id},#{bore_l_fid});\n\
             #{12} = SHAPE_ASPECT_RELATIONSHIP('','',#{9},#{10});\n\
             #{13} = DATUM('',$,#{pds_id},.F.,'B');\n\
             #{14} = SHAPE_ASPECT_RELATIONSHIP('',$,#{9},#{13});\n\
             #{15} = SHAPE_ASPECT('BotPlane',$,#{pds_id},.T.);\n\
             #{16} = GEOMETRIC_ITEM_SPECIFIC_USAGE('','',#{15},#{absr_id},#{bottom_fid});\n\
             #{17} = DIMENSIONAL_LOCATION('linear distance','',#{0},#{15});\n\
             #{18} = ( LENGTH_MEASURE_WITH_UNIT() MEASURE_REPRESENTATION_ITEM() MEASURE_WITH_UNIT(POSITIVE_LENGTH_MEASURE(30.0),#{mm_id}) REPRESENTATION_ITEM('nominal value') );\n\
             #{19} = SHAPE_DIMENSION_REPRESENTATION('',(#{18}),#{ctx_id});\n\
             #{20} = DIMENSIONAL_CHARACTERISTIC_REPRESENTATION(#{17},#{19});\n\
             #{21} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(-0.05),#{mm_id});\n\
             #{22} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.05),#{mm_id});\n\
             #{23} = TOLERANCE_VALUE(#{21},#{22});\n\
             #{24} = PLUS_MINUS_TOLERANCE(#{23},#{17});\n\
             #{25} = DATUM_REFERENCE_COMPARTMENT('','',#{pds_id},.F.,(#{7}),$);\n\
             #{26} = DATUM_SYSTEM('DS_A','',#{pds_id},.F.,(#{25}));\n\
             #{27} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.04),#{mm_id});\n\
             #{28} = ( GEOMETRIC_TOLERANCE('BotParA','',#{27},#{15}) GEOMETRIC_TOLERANCE_WITH_DATUM_REFERENCE((#{26})) PARALLELISM_TOLERANCE() );\n\
             #{29} = LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.02),#{mm_id});\n\
             #{30} = FLATNESS_TOLERANCE('TopPadsFlat','',#{29},#{0});\n",
            b,
            b + 1,
            b + 2,
            b + 3,
            b + 4,
            b + 5,
            b + 6,
            b + 7,
            b + 8,
            b + 9,
            b + 10,
            b + 11,
            b + 12,
            b + 13,
            b + 14,
            b + 15,
            b + 16,
            b + 17,
            b + 18,
            b + 19,
            b + 20,
            b + 21,
            b + 22,
            b + 23,
            b + 24,
            b + 25,
            b + 26,
            b + 27,
            b + 28,
            b + 29,
            b + 30
        ),
    );
    let step_in = tmp.join("multi_datum_in.step");
    std::fs::write(&step_in, &step_multi_datum).expect("write multi_datum_in.step");

    let (mut doc, out) = import_via_desktop_pipeline(&step_in);
    assert!(!out.has_errors());
    let hrep = doc
        .hydrate_step_semantic_pmi(&step_in, &out.mesh, &out.tnp_registry)
        .expect("hydrate multi-face datum STEP");
    assert!(
        hrep.is_release_grade_complete && hrep.unresolved_target_count == 0,
        "Multi-face Datum A (2/2) STEP must hydrate cleanly: {:?}",
        hrep.warnings
    );
    let dat_a = doc
        .pmi_datum_scopes
        .iter()
        .find(|s| s.letter == "A")
        .expect("Datum A scope");
    assert_eq!(dat_a.expected_members, 2);
    assert_eq!(dat_a.resolved_members, 2);
    assert_eq!(dat_a.resolved_live_face_ids().len(), 2);

    // 2. Save / Reopen (.hcad & .hcproj)
    let hcad_p = tmp.join("multi_datum.hcad");
    doc.save_to_file(&hcad_p).expect("save .hcad");
    let reloaded_hcad = PartDocument::load_from_file(&hcad_p).expect("load .hcad");
    assert_pmi_roundtrip_preserved(&reloaded_hcad, &doc);

    let hcproj_p = tmp.join("multi_datum.hcproj");
    let drw_cfg = DrawingDocument::for_part(&doc);
    ProjectPackage::from_part(doc.clone(), Some(drw_cfg.clone()), None)
        .save_hcproj(&hcproj_p)
        .expect("save .hcproj");
    let (pkg_re, _) =
        ProjectPackage::recover_and_open_hcproj(&hcproj_p, &tmp.join("ext")).expect("open .hcproj");
    assert_pmi_roundtrip_preserved(&pkg_re.part, &doc);

    // 3. StrictLossless AP242 export + Part-21 & OCCT XCAF readback of BOTH Datum A pads!
    let drw = generate_drawing(
        &doc,
        out.solid.as_ref().expect("solid"),
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &drw_cfg,
    );
    let exp_path = tmp.join("multi_datum_strict_export.step");
    let exp_rep = export_document_step_ap242_with_fidelity(
        &doc,
        out.solid.as_ref().expect("solid"),
        &drw,
        &exp_path,
        Some(&out.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("StrictLossless export of multi-face Datum A");
    assert!(exp_rep.semantic_loss_report.is_lossless);
    assert_eq!(exp_rep.bound_datum_count, 2);
    assert_eq!(exp_rep.bound_gdt_count, 2);
    assert_eq!(exp_rep.bound_dimension_count, 1);
    let exp_txt = std::fs::read_to_string(&exp_path).expect("read exported STEP");
    let exp_pmi = parse_step_ap242_semantic_pmi(&exp_txt);
    let exp_dat_a = exp_pmi
        .datums
        .iter()
        .find(|d| d.letter == "A")
        .expect("exported Datum A");
    assert_eq!(
        exp_dat_a.target_face_entity_ids.len(),
        2,
        "Part-21 export MUST preserve BOTH Datum A pads"
    );
    let exp_xcaf = inspect_step_xcaf_pmi(&exp_path).expect("XCAF readback");
    let x_dat_a = exp_xcaf
        .datums
        .iter()
        .find(|d| d.name == "A")
        .expect("XCAF Datum A");
    assert_eq!(
        x_dat_a.face_ids.len(),
        2,
        "OCCT XCAF readback MUST preserve BOTH Datum A pads"
    );
    let x_flat = exp_xcaf
        .geom_tolerances
        .iter()
        .find(|g| g.kind == "flatness")
        .expect("XCAF Flatness on 2 pads");
    assert_eq!(
        x_flat.face_ids.len(),
        2,
        "OCCT XCAF readback MUST preserve BOTH Flatness pads"
    );

    // 4. TNP-Edit #1 (UnifySameDomain merge): fill the 2 mm top slot flush with Y=30!
    let mut merged_doc = doc.clone();
    let mut sk_fill = Sketch2D::new();
    sk_fill.add_constrained_rect(-1.0, -25.0, 2.0, 50.0);
    let f_sk_fill = merged_doc.push_feature(
        "Sketch_FillTopSlot",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 24.0),
            plane_feature_id: None,
            sketch: sk_fill,
        },
    );
    merged_doc.push_feature(
        "Boss_FillTopSlot",
        FeatureKind::ExtrudeBoss {
            sketch_id: f_sk_fill,
            depth_mm: 6.0,
            symmetric: false,
            reverse: false,
        },
    );
    let merged_out = merged_doc.rebuild(0.25);
    assert!(
        !merged_out.has_errors(),
        "merge edit failed: {:?}",
        merged_out.diagnostics
    );
    merged_doc.sync_pmi_bindings(&merged_out.mesh, &merged_out.tnp_registry);
    let merged_dat_a = merged_doc
        .pmi_datum_scopes
        .iter()
        .find(|s| s.letter == "A")
        .expect("Datum A after merge");
    assert_eq!(
        merged_dat_a.resolved_members, 2,
        "UnifySameDomain merge MUST keep BOTH Datum A member keys resolved (2/2)!"
    );
    assert_eq!(
        merged_dat_a.resolved_live_face_ids().len(),
        1,
        "Merged TopLeft + TopRight must converge onto 1 unified Y=30 top face"
    );
    assert_eq!(merged_doc.pmi_dimensions[0].resolved_primary_members(), 2);
    assert_eq!(merged_doc.pmi_dimensions[0].resolved_secondary_members(), 1);
    let merged_drw_cfg = DrawingDocument::for_part(&merged_doc);
    let merged_drw = generate_drawing(
        &merged_doc,
        merged_out.solid.as_ref().expect("merged solid"),
        &merged_out.mesh,
        &merged_out.mass_props,
        merged_out.mass_grams,
        &merged_drw_cfg,
    );
    let merged_exp_path = tmp.join("multi_datum_merged_strict.step");
    let merged_exp = export_document_step_ap242_with_fidelity(
        &merged_doc,
        merged_out.solid.as_ref().expect("merged solid"),
        &merged_drw,
        &merged_exp_path,
        Some(&merged_out.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("Merged 2/2 Datum A must still pass StrictLossless");
    assert!(merged_exp.semantic_loss_report.is_lossless);

    // 5. TNP-Edit #2 (destructive cut removing TopRight pad completely) + Undo restore!
    let mut cut_doc = doc.clone();
    let mut sk_kill_right = Sketch2D::new();
    sk_kill_right.add_constrained_rect(0.0, -30.0, 45.0, 60.0);
    let f_sk_kill = cut_doc.push_feature(
        "Sketch_RemoveTopRight",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 30.0),
            plane_feature_id: None,
            sketch: sk_kill_right,
        },
    );
    cut_doc.push_feature(
        "Cut_RemoveTopRight",
        FeatureKind::ExtrudeCut {
            sketch_id: f_sk_kill,
            depth_mm: 10.0,
            through_all: false,
            symmetric: false,
            reverse: true,
        },
    );
    let cut_out = cut_doc.rebuild(0.25);
    assert!(!cut_out.has_errors());
    cut_doc.sync_pmi_bindings(&cut_out.mesh, &cut_out.tnp_registry);
    let cut_dat_a = cut_doc
        .pmi_datum_scopes
        .iter()
        .find(|s| s.letter == "A")
        .expect("Datum A after destructive cut");
    assert_eq!(
        cut_dat_a.resolved_members, 1,
        "Destructive cut removing TopRight MUST drop Datum A scope from 2/2 to 1/2!"
    );
    assert_eq!(cut_dat_a.expected_members, 2);
    assert_eq!(cut_doc.pmi_dimensions[0].resolved_primary_members(), 1);
    assert_eq!(cut_doc.pmi_dimensions[0].expected_primary_members(), 2);

    let cut_drw_cfg = DrawingDocument::for_part(&cut_doc);
    let cut_drw = generate_drawing(
        &cut_doc,
        cut_out.solid.as_ref().expect("cut solid"),
        &cut_out.mesh,
        &cut_out.mass_props,
        cut_out.mass_grams,
        &cut_drw_cfg,
    );
    let refused_cut_path = tmp.join("multi_datum_cut_refused.step");
    let cut_strict_res = export_document_step_ap242_with_fidelity(
        &cut_doc,
        cut_out.solid.as_ref().expect("cut solid"),
        &cut_drw,
        &refused_cut_path,
        Some(&cut_out.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    );
    assert!(
        cut_strict_res.is_err(),
        "Degraded 1/2 Datum A & Dimension after destructive cut MUST block StrictLossless!"
    );
    assert!(
        !refused_cut_path.exists() && !refused_cut_path.with_extension("pmi.json").exists(),
        "Refused StrictLossless export after destructive cut MUST NOT write any file"
    );

    // Undo destructive cut (truncate back to original feature stack & resync bindings) -> restores 2/2!
    cut_doc.features.truncate(doc.features.len());
    let undo_out = cut_doc.rebuild(0.25);
    assert!(!undo_out.has_errors());
    cut_doc.sync_pmi_bindings(&undo_out.mesh, &undo_out.tnp_registry);
    let undo_dat_a = cut_doc
        .pmi_datum_scopes
        .iter()
        .find(|s| s.letter == "A")
        .expect("Datum A after undo");
    assert_eq!(undo_dat_a.resolved_members, 2);
    assert_eq!(undo_dat_a.resolved_live_face_ids().len(), 2);
    assert_eq!(cut_doc.pmi_dimensions[0].resolved_primary_members(), 2);
    let undo_drw_cfg = DrawingDocument::for_part(&cut_doc);
    let undo_drw = generate_drawing(
        &cut_doc,
        undo_out.solid.as_ref().expect("undo solid"),
        &undo_out.mesh,
        &undo_out.mass_props,
        undo_out.mass_grams,
        &undo_drw_cfg,
    );
    let undo_exp_path = tmp.join("multi_datum_after_undo_strict.step");
    let undo_exp = export_document_step_ap242_with_fidelity(
        &cut_doc,
        undo_out.solid.as_ref().expect("undo solid"),
        &undo_drw,
        &undo_exp_path,
        Some(&undo_out.tnp_registry),
        true,
        StepAp242ExportFidelityPolicy::StrictLossless,
    )
    .expect("Undoing destructive cut must cleanly restore 2/2 Datum A and pass StrictLossless");
    assert!(undo_exp.semantic_loss_report.is_lossless);

    let _ = std::fs::remove_dir_all(&tmp);
}
