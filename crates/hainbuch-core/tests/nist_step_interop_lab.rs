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
    export_step_ap242_with_pmi_verified, generate_drawing, DatumTag, DrawingDocument, GdtCallout,
    GdtSymbol, StepPmiBindingSource,
};
use hainbuch_core::step_validation::{
    audit_step_part21_graph, inject_step_validation_properties, inspect_step_xcaf_pmi,
    parse_step_ap242_semantic_pmi, verify_step_validation_properties, StepPmiDimensionKind,
    StepPmiFaceSurfaceKind, StepPmiGeomTolKind, StepValidationStatus, CAXIF_DEFAULT_REL_TOL,
};
use hainbuch_core::{BasePlane, FeatureKind, PartDocument, PlaneRef};
use hainbuch_kernel::BrepSolid;
use hainbuch_sketch::Sketch2D;
use std::path::{Path, PathBuf};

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

fn locate_nist_ftc07_files() -> Option<(PathBuf, PathBuf)> {
    let mut candidates: Vec<PathBuf> = Vec::new();
    if let Ok(env_dir) = std::env::var("HAINBUCH_NIST_FTC07_DIR") {
        if !env_dir.trim().is_empty() {
            candidates.push(PathBuf::from(env_dir));
        }
    }
    candidates.push(PathBuf::from(
        "/Users/lorenc/.gemini/antigravity/brain/74ec69c9-12e7-4854-bd08-42d87f5310b8/scratch/nist/NIST-PMI-STEP-Files",
    ));

    for base in candidates {
        let ap203 = base
            .join("AP203 geometry only")
            .join("nist_ftc_07_asme1_rd.stp");
        let ap242 = base.join("nist_ftc_07_asme1_ap242-e2.stp");
        if ap203.is_file() && ap242.is_file() {
            return Some((ap203, ap242));
        }
        let flat_ap203 = base.join("nist_ftc_07_asme1_rd.stp");
        if flat_ap203.is_file() && ap242.is_file() {
            return Some((flat_ap203, ap242));
        }
    }
    None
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

#[test]
fn nist_ftc07_live_ap203_and_ap242_desktop_import_and_semantic_pmi_audit() {
    let Some((ap203_path, ap242_path)) = locate_nist_ftc07_files() else {
        println!(
            "[NIST FTC-07] External official NIST STEP files not present locally; \
             set HAINBUCH_NIST_FTC07_DIR to run live FTC-07 verification (CI uses the \
             self-contained NIST-schema regression tests in this suite)."
        );
        return;
    };

    // ------------------------------------------------------------------------
    // 1. Official NIST FTC-07 AP203 geometry-only file (`nist_ftc_07_asme1_rd.stp`)
    //    via exact Desktop STEP import path (`PartDocument` -> `FeatureKind::ImportedStep`
    //    -> `eval.rs` -> `import_cad_file` -> `BrepSolid::import_step` -> `STEPControl_Reader`).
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
    // ------------------------------------------------------------------------
    let (doc_242, out_242) = import_via_desktop_pipeline(&ap242_path);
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
    let gvp_242 = verify_step_validation_properties(
        &text_242,
        mp_242.volume_mm3,
        mp_242.surface_area_mm2,
        mp_242.center_of_mass,
        char_len_242,
        CAXIF_DEFAULT_REL_TOL,
    );
    println!(
        "[FTC-07 AP242-e2] valid={} issues={:?} solids={} shells={} open_shells={} faces={} edges={} \
         vol={:.3} mm3 area={:.3} mm2 cog=[{:.6},{:.6},{:.6}] mm size=[{:.4},{:.4},{:.4}] mm \
         gvp_status={:?} gvp_checked={} dV={:?} dA={:?} dCoG={:?}",
        audit_242.is_valid,
        audit_242.issues,
        audit_242.solid_count,
        audit_242.shell_count,
        audit_242.open_shell_count,
        audit_242.face_count,
        audit_242.edge_count,
        mp_242.volume_mm3,
        mp_242.surface_area_mm2,
        mp_242.center_of_mass[0],
        mp_242.center_of_mass[1],
        mp_242.center_of_mass[2],
        size_242[0],
        size_242[1],
        size_242[2],
        gvp_242.status,
        gvp_242.checked_count,
        gvp_242.volume_rel_error,
        gvp_242.surface_area_rel_error,
        gvp_242.centroid_error_mm
    );
    // FTC-07 AP242-e2 passes OCCT BRepCheck_Analyzer (zero BRepCheck issues) and has 1 closed
    // solid (304 faces), PLUS 2 supplemental MANIFOLD_SURFACE OPEN_SHELL helper patches ('Fill.1')
    // retained by STEPControl_Reader::OneShape() -> 306 total faces and open_shell_count == 2,
    // which causes validate_geometry_report() to flag non-watertight open shells (`is_valid == false`).
    assert!(
        !audit_242.issues.iter().any(|i| i.contains("BRepCheck")),
        "Unexpected BRepCheck error on FTC-07 AP242-e2: {:?}",
        audit_242.issues
    );
    assert_eq!(audit_242.solid_count, 1);
    assert_eq!(audit_242.face_count, 306);
    assert_eq!(audit_242.open_shell_count, 2);
    assert!(!audit_242.is_valid);
    assert!(audit_242
        .issues
        .iter()
        .any(|i| i.contains("Open shell(s) detected: 2")));
    assert_eq!(
        gvp_242.status,
        StepValidationStatus::Verified,
        "Expected CAx-IF GVP Verified on FTC-07 AP242-e2, got {:?}",
        gvp_242
    );
    assert!(gvp_242.checked_count >= 3);
    // Honest verification of current Desktop import limitation: B-Rep + GVP are preserved,
    // while semantic PMI is NOT yet hydrated into PartDocument::{pmi_datums, pmi_gdt}.
    assert!(doc_242.pmi_datums.is_empty() && doc_242.pmi_gdt.is_empty());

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
