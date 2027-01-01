use super::*;
use crate::FeatureKind;

#[test]
fn hlr_drawing_exports_valid_svg_pdf_and_dxf() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.2);
    let solid = out.solid.as_ref().unwrap();
    let cfg = DrawingDocument::for_part(&doc);
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );

    assert_eq!(drw.views.len(), 4);
    assert!(drw.views.iter().all(|v| !v.hlr.visible.is_empty()));
    assert!(drw.svg.contains("<svg") && drw.svg.contains("HAINBUCH"));

    let pdf = export_drawing_pdf(&drw);
    assert!(pdf.starts_with(b"%PDF-1.4"));
    assert!(pdf.ends_with(b"%%EOF\n"));
    assert!(pdf.len() > 1500);

    let dxf = export_drawing_dxf(&drw);
    assert!(dxf.contains("ENTITIES") && dxf.contains("VISIBLE") && dxf.contains("EOF"));
    assert!(
        !drw.section_contours.is_empty(),
        "expected real OCCT section contours"
    );
    assert!(drw.svg.contains("ISO 2768-mK") && drw.svg.contains("Ra 1.6"));
}

#[test]
fn assembly_drawing_includes_bom_table_and_balloons() {
    let asm = crate::assembly::AssemblyDocument::sample_hainbuch_chuck_assembly();
    let out = asm.solve_and_build(0.35);
    let drw = generate_assembly_drawing(&asm.name, &out, None).expect("asm drawing");
    assert_eq!(drw.config.bom_items.len(), 4);
    assert!(drw.svg.contains("HB-1001-DN110"));
    assert!(drw.svg.contains("<circle"));
}

#[test]
fn drawing_starts_clean_with_zero_default_gdt_ref_dims_and_immutable_signoff_invalidation() {
    // Verify NIST FIPS 180-4 SHA-256 vector & calendar date validation
    assert_eq!(
        sha256_hex(b"abc"),
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
    );
    assert!(is_valid_iso_date("2024-02-29")); // leap year
    assert!(!is_valid_iso_date("2026-02-29")); // non-leap year!
    assert!(!is_valid_iso_date("2026-13-01"));
    assert!(!is_valid_iso_date("12345678"));

    let mut doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().unwrap();
    let mut cfg = DrawingDocument::for_part(&doc);
    assert!(
        cfg.gdt_callouts.is_empty(),
        "must not fabricate default GD&T callouts"
    );

    let drw_draft = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    assert!(!drw_draft.approval_valid);
    assert!(drw_draft.config.gdt_callouts.is_empty());
    assert!(drw_draft
        .dimensions
        .iter()
        .all(|d| d.is_reference && d.label.contains("(REF)")));
    assert!(drw_draft.svg.contains("ENTWURF / UNVERIFIZIERT"));
    let fp_orig = drw_draft.model_fingerprint.clone();

    // Invalid calendar date (2026-02-29) or incomplete checklist MUST be rejected
    let bad = cfg.approve_for_manufacturing(
        "L. Konstruktion",
        "2026-02-29",
        "",
        DrawingApprovalChecklist {
            dimensions_verified: true,
            tolerances_verified: true,
            material_verified: true,
        },
        &fp_orig,
    );
    assert!(bad.is_err(), "non-leap date 2026-02-29 must be rejected");
    assert!(!cfg.is_approved_for_state(&fp_orig));

    // Complete auditable sign-off bound to exact SHA-256 model + drawing fingerprint succeeds
    let ok = cfg.approve_for_manufacturing(
        "L. Konstruktion",
        "2026-12-15",
        "Erstfreigabe Serie",
        DrawingApprovalChecklist {
            dimensions_verified: true,
            tolerances_verified: true,
            material_verified: true,
        },
        &fp_orig,
    );
    assert!(ok.is_ok());
    assert!(cfg.is_approved_for_state(&fp_orig));
    assert_eq!(cfg.revision_history.len(), 1);
    let drw_approved = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    assert!(drw_approved.approval_valid);
    assert!(!drw_approved.svg.contains("ENTWURF / UNVERIFIZIERT"));
    assert!(drw_approved.svg.contains("FERTIGUNGSFREIGABE REV. A"));

    // 1. Changing revision from "A" to "B" MUST immediately invalidate the old sign-off!
    let mut cfg_rev_b = cfg.clone();
    cfg_rev_b.revision = "B".into();
    assert!(!cfg_rev_b.is_approved_for_state(&fp_orig));
    let drw_rev_b = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_rev_b,
    );
    assert!(!drw_rev_b.approval_valid);
    assert!(drw_rev_b.svg.contains("FREIGABE UNGUELTIG NACH AENDERUNG"));

    // 2. Changing drawing general tolerance MUST immediately invalidate the sign-off!
    let mut cfg_tol = cfg.clone();
    cfg_tol.general_tolerance = "ISO 2768-fH".into();
    assert!(!cfg_tol.is_approved_for_state(&fp_orig));

    // 3. Modifying the source 3D model geometry (e.g. changing flange height 18 -> 24 mm)
    // MUST immediately invalidate approval while preserving revision_history!
    if let Some(f) = doc
        .features
        .iter_mut()
        .find(|f| matches!(f.kind, crate::FeatureKind::ExtrudeBoss { .. }))
    {
        if let crate::FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
            *depth_mm = 24.0;
        }
    }
    let out_mod = doc.rebuild(0.25);
    let solid_mod = out_mod.solid.as_ref().unwrap();
    let drw_stale = generate_drawing(
        &doc,
        solid_mod,
        &out_mod.mesh,
        &out_mod.mass_props,
        out_mod.mass_grams,
        &cfg,
    );
    assert!(
        !drw_stale.approval_valid,
        "3D model edit must invalidate old drawing approval!"
    );
    assert!(drw_stale
        .approval_invalidation_reason
        .as_deref()
        .unwrap_or("")
        .contains("3D-Modell"));
    assert!(drw_stale.svg.contains("FREIGABE UNGUELTIG NACH AENDERUNG"));
    assert_eq!(
        drw_stale.config.revision_history.len(),
        1,
        "audit history must remain intact"
    );
    assert!(drw_stale.config.verify_revision_history_chain());
}

#[test]
fn imported_step_silent_file_swap_same_volume_invalidates_approval() {
    // Construct two physically distinct parts with IDENTICAL volume, IDENTICAL surface area,
    // IDENTICAL outer bounding box, and IDENTICAL face/edge counts:
    // a 40x20x40 mm block with an off-center Ø8 hole at X=+10 vs X=-10!
    let make_block_with_hole = |hx: f64| -> BrepSolid {
        let blk = BrepSolid::make_box([40.0, 20.0, 40.0], [-20.0, 0.0, -20.0]).unwrap();
        let hole =
            BrepSolid::extrude_circle(PlaneFrame::top(), [hx, 0.0], 4.0, 40.0, true).unwrap();
        blk.cut(&hole).unwrap()
    };

    let step_path = std::env::temp_dir().join(format!(
        "hainbuch_swap_step_test_{}.step",
        std::process::id()
    ));
    make_block_with_hole(10.0).export_step(&step_path).unwrap();

    let mut doc = PartDocument::empty("ExternalStepPart");
    doc.push_feature(
        "ImportedStep",
        crate::FeatureKind::ImportedStep {
            path: step_path.clone(),
        },
    );
    let out_a = doc.rebuild(0.25);
    doc.assign_material_explicit_with_build(crate::MaterialKind::AlloySteel42CrMo4, &out_a);
    let solid_a = out_a.solid.as_ref().unwrap();
    let mut cfg = DrawingDocument::for_part(&doc);
    let drw_a = generate_drawing(
        &doc,
        solid_a,
        &out_a.mesh,
        &out_a.mass_props,
        out_a.mass_grams,
        &cfg,
    );
    cfg.approve_for_manufacturing(
        "Q. Pruefer",
        "2026-12-15",
        "Freigabe STEP A",
        DrawingApprovalChecklist {
            dimensions_verified: true,
            tolerances_verified: true,
            material_verified: true,
        },
        &drw_a.model_fingerprint,
    )
    .expect("approve A");
    let drw_a_ok = generate_drawing(
        &doc,
        solid_a,
        &out_a.mesh,
        &out_a.mass_props,
        out_a.mass_grams,
        &cfg,
    );
    assert!(drw_a_ok.approval_valid);
    assert!(cfg.verify_revision_history_chain());

    // Silently overwrite the external STEP file on disk with mirrored/shifted hole (X=-10)!
    // Volume, area, bbox, face count, edge count, AND PartDocument JSON are all identical!
    make_block_with_hole(-10.0).export_step(&step_path).unwrap();
    let out_b = doc.rebuild(0.25);
    let solid_b = out_b.solid.as_ref().unwrap();
    assert!((out_a.mass_props.volume_mm3 - out_b.mass_props.volume_mm3).abs() < 1e-2);
    assert_eq!(out_a.mesh.faces.len(), out_b.mesh.faces.len());

    let drw_b = generate_drawing(
        &doc,
        solid_b,
        &out_b.mesh,
        &out_b.mass_props,
        out_b.mass_grams,
        &cfg,
    );
    assert_ne!(
        drw_a.model_fingerprint, drw_b.model_fingerprint,
        "silent STEP file replacement MUST change true B-Rep + STEP fingerprint!"
    );
    assert!(
        !drw_b.approval_valid,
        "approval MUST be invalidated when external STEP geometry changes!"
    );
    assert!(drw_b.svg.contains("FREIGABE UNGUELTIG NACH AENDERUNG"));

    // Verify tampering with audit history breaks hash chain
    let mut tampered = cfg.clone();
    tampered.revision_history[0].approver = "Fake Approver".into();
    assert!(!tampered.verify_revision_history_chain());

    let _ = std::fs::remove_file(&step_path);
}

#[test]
fn pdf_and_dxf_exports_achieve_full_parity_with_dims_datums_gdt_bom_and_section_hatch() {
    let asm = crate::assembly::AssemblyDocument::sample_hainbuch_chuck_assembly();
    let asm_out = asm.solve_and_build(0.35);

    let mut cfg = DrawingDocument {
        include_section_view: true,
        ..DrawingDocument::default()
    };
    cfg.manual_dimensions.push(ManualDimension {
        id: 1,
        kind: ManualDimensionKind::Diameter,
        x1_mm: 55.0,
        y1_mm: 60.0,
        x2_mm: 95.0,
        y2_mm: 60.0,
        text_x_mm: 75.0,
        text_y_mm: 57.0,
        value_text: "120.0".into(),
        tolerance_fit: "H7".into(),
        tnp_face_key: None,
        associative: None,
        orphaned: false,
    });
    cfg.datum_tags.push(DatumTag {
        letter: "A".into(),
        x_mm: 48.0,
        y_mm: 85.0,
        ..Default::default()
    });
    cfg.gdt_callouts.push(GdtCallout {
        symbol: GdtSymbol::Concentricity,
        tolerance_mm: 0.015,
        datum: "A".into(),
        note: "Spannbohrung".into(),
        ..Default::default()
    });

    let drw = generate_assembly_drawing(&asm.name, &asm_out, Some(&cfg)).expect("asm drw");
    assert!(
        !drw.section_contours.is_empty(),
        "expected section contours"
    );
    assert!(!drw.material_name.is_empty());
    assert!(!drw.model_fingerprint.is_empty());

    // SVG must include 45-degree hatch path + leader lines + manual dim + datum + GD&T + BOM
    assert!(
        drw.svg.contains("#475569"),
        "SVG must render 45-deg section hatch path"
    );
    assert!(drw.svg.contains("120.0 H7"));
    assert!(drw.svg.contains("HB-1001-DN110"));

    // PDF parser check: must contain manual dim, datum, GD&T, BOM, centerlines, and section hatch strokes
    let pdf_bytes = export_drawing_pdf(&drw);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_str.starts_with("%PDF-1.4"));
    assert!(
        pdf_str.contains("D120.0 H7"),
        "PDF missing manual dimension: {pdf_str:.300}"
    );
    assert!(pdf_str.contains("(A) Tj"), "PDF missing datum tag A");
    assert!(
        pdf_str.contains("[CONC | 0.015 | A] Spannbohrung"),
        "PDF missing GD&T frame"
    );
    assert!(pdf_str.contains("HB-1001-DN110"), "PDF missing BOM item");
    assert!(
        pdf_str.contains("0.28 0.33 0.41 RG 0.45 w"),
        "PDF missing 45-deg section hatch strokes"
    );
    assert!(
        pdf_str.contains("[6 2 1.5 2] 0 d"),
        "PDF missing centerlines"
    );

    // DXF parser check: verify layers HATCH, CENTER, DIMENSIONS, DATUMS, GDT, BOM, BALLOONS and CIRCLE/TEXT entities
    let dxf = export_drawing_dxf(&drw);
    assert!(dxf.contains("\n8\nHATCH\n"), "DXF missing HATCH layer");
    assert!(dxf.contains("\n8\nCENTER\n"), "DXF missing CENTER layer");
    assert!(
        dxf.contains("\n8\nDIMENSIONS\n"),
        "DXF missing DIMENSIONS layer"
    );
    assert!(
        dxf.contains("%%c120.0 H7"),
        "DXF missing manual dimension text"
    );
    assert!(dxf.contains("\n8\nDATUMS\n"), "DXF missing DATUMS layer");
    assert!(dxf.contains("\n8\nGDT\n"), "DXF missing GDT layer");
    assert!(
        dxf.contains("[CONC | 0.015 | A] Spannbohrung"),
        "DXF missing GD&T text"
    );
    assert!(
        dxf.contains("\n8\nBOM\n") && dxf.contains("HB-1001-DN110"),
        "DXF missing BOM table"
    );
    assert!(
        dxf.contains("\n0\nCIRCLE\n8\nBALLOONS\n"),
        "DXF missing real CIRCLE entities for BOM balloons"
    );
    assert!(
        dxf.contains("\n0\nTEXT\n"),
        "DXF missing real TEXT entities"
    );

    // Large 2500mm part must slice cleanly via scale-free section_half_space (no 1000^3 truncation!)
    let huge = BrepSolid::make_box([2500.0, 200.0, 200.0], [-1250.0, 0.0, -100.0]).unwrap();
    let h_mp = huge.mass_properties();
    let h_mesh = huge.tessellate(1.0, 0.35);
    let h_doc = PartDocument::empty("HugeBeam");
    let h_drw = generate_drawing(
        &h_doc,
        &huge,
        &h_mesh,
        &h_mp,
        1000.0,
        &DrawingDocument::default(),
    );
    assert!(
        h_drw
            .views
            .iter()
            .any(|v| v.name == "section" && !v.hlr.visible.is_empty()),
        "2500mm beam must produce a full non-empty section view via section_half_space"
    );
}

#[test]
fn horizontal_m8_core_bore_and_knurl_render_din_iso_6410_and_din82_in_svg_pdf_dxf() {
    // 30x30x30 block with a horizontal Z-axis Ø6.8 mm M8 core bore + explicit DIN 82 DiamondRGE knurl
    let blk = BrepSolid::make_box([30.0, 30.0, 30.0], [-15.0, 0.0, -15.0]).expect("box");
    let bore = BrepSolid::make_cylinder(3.4, 40.0, [0.0, 15.0, -20.0], [0.0, 0.0, 1.0])
        .expect("Ø6.8 Z-axis bore");
    let solid = blk.cut(&bore).expect("block with horizontal M8 core bore");
    let mp = solid.mass_properties();
    let mesh = solid.tessellate(0.2, 0.25);

    let mut doc = PartDocument::empty("M8HorizontalBlock");
    doc.push_feature(
        "Rändelung RGE 0,8",
        FeatureKind::Knurl {
            face_id: 0,
            face_signature: None,
            plane: crate::PlaneRef::new(crate::BasePlane::Front, 0.0),
            pattern: crate::threads::KnurlPattern::DiamondRGE,
            pitch_mm: 0.8,
            length_mm: 14.0,
            offset_mm: 0.0,
            depth_mm: 0.35,
            modeled_3d: false,
        },
    );

    let cfg = DrawingDocument::for_part(&doc);

    // Without an explicit Thread feature, the smooth Ø6.8 core bore MUST stay strictly in
    // `heuristic_thread_hints` and MUST NEVER be fabricated as an authoritative M8 thread in
    // SVG, PDF, or DXF!
    let drw_smooth = generate_drawing(&doc, &solid, &mesh, &mp, 200.0, &cfg);
    assert!(
        drw_smooth.detected_threads.is_empty(),
        "smooth Ø6.8 bore without explicit Thread feature must NOT be in detected_threads: {:?}",
        drw_smooth.detected_threads
    );
    assert!(
        drw_smooth
            .heuristic_thread_hints
            .iter()
            .any(|t| t.designation == "M8" && t.is_internal && !t.is_authoritative()),
        "smooth Ø6.8 bore should be separated into heuristic_thread_hints: {:?}",
        drw_smooth.heuristic_thread_hints
    );
    assert!(!drw_smooth.svg.contains(">M8<"));
    assert!(
        !String::from_utf8_lossy(&export_drawing_pdf(&drw_smooth)).contains("(M8) Tj"),
        "PDF must not emit unverified heuristic M8 thread callout"
    );
    assert!(
        !export_drawing_dxf(&drw_smooth).contains("\n1\nM8\n"),
        "DXF must not emit unverified heuristic M8 thread callout"
    );

    // Now attach an explicit authoritative M8 thread feature on the horizontal Z-axis bore face
    let bore_fid = mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && (2.0 * f.radius_mm - 6.8).abs() < 0.2)
        .expect("Ø6.8 bore face")
        .id;
    doc.push_feature(
        "Gewinde M8",
        FeatureKind::Thread {
            face_id: bore_fid,
            face_signature: None,
            plane: crate::PlaneRef::new(crate::BasePlane::Front, 0.0),
            x_mm: 0.0,
            y_mm: 15.0,
            designation: "M8".into(),
            nominal_dia_mm: 8.0,
            pitch_mm: 1.25,
            length_mm: 30.0,
            through_all: true,
            is_internal: true,
            left_hand: false,
            modeled_3d: false,
            add_chamfer_lead: false,
        },
    );
    let drw = generate_drawing(&doc, &solid, &mesh, &mp, 200.0, &cfg);

    assert!(
        drw.detected_threads.iter().any(|t| t.designation == "M8"
            && t.is_internal
            && t.is_authoritative()
            && (t.pitch_mm - 1.25).abs() < 1e-3),
        "expected authoritative internal M8 thread, got: {:?}",
        drw.detected_threads
    );
    assert!(
        drw.detected_knurls
            .iter()
            .any(|k| k.callout == "RGE 0,8 DIN 82"),
        "expected RGE 0,8 DIN 82 knurl callout, got: {:?}",
        drw.detected_knurls
    );

    // SVG parity: thin 270-deg arc (`0 1 1`) + M8 callout + DIN 82 knurl callout
    assert!(
        drw.svg.contains("0 1 1"),
        "SVG missing DIN ISO 6410-1 3/4 thread arc"
    );
    assert!(drw.svg.contains(">M8<"), "SVG missing M8 thread callout");
    assert!(
        drw.svg.contains("RGE 0,8 DIN 82"),
        "SVG missing DIN 82 knurl callout"
    );

    // PDF parity: thin 270-deg arc strokes + (M8) Tj + RGE 0,8 DIN 82
    let pdf_bytes = export_drawing_pdf(&drw);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    assert!(
        pdf_str.contains("0.07 0.09 0.13 RG 0.5 w"),
        "PDF missing thin 3/4 thread arc stroke"
    );
    assert!(pdf_str.contains("(M8) Tj"), "PDF missing M8 thread callout");
    assert!(
        pdf_str.contains("RGE 0,8 DIN 82"),
        "PDF missing DIN 82 knurl callout"
    );

    // DXF parity: true DXF ARC entity (90..360 deg) on THREADS layer + TEXT M8 + KNURL layer
    let dxf = export_drawing_dxf(&drw);
    assert!(
        dxf.contains("0\nARC\n8\nTHREADS\n"),
        "DXF missing true ARC entity on THREADS layer"
    );
    assert!(
        dxf.contains("\n50\n90.0\n51\n360.0\n"),
        "DXF thread ARC must span 270 degrees (90.0..360.0)"
    );
    assert!(
        dxf.contains("0\nTEXT\n8\nTHREADS\n") && dxf.contains("\n1\nM8\n"),
        "DXF missing M8 TEXT entity on THREADS layer"
    );
    assert!(
        dxf.contains("0\nTEXT\n8\nKNURL\n") && dxf.contains("RGE 0,8 DIN 82"),
        "DXF missing DIN 82 knurl TEXT entity"
    );
}

#[test]
fn wave1_drawing_iso_first_angle_scale_pdf_escape_dxf_tables_and_hatch_dedup() {
    // 1. ISO 5455 scale selection must strictly fit (no 0.92 overflow!) and support large assemblies
    let (s_over, lbl_over) = pick_iso_scale(0.95);
    assert!(
        s_over <= 0.95,
        "scale {lbl_over} ({s_over}) must not overflow raw_scale 0.95"
    );
    assert_eq!(lbl_over, "1:2");

    // 4270 mm hypercar on A3 cell (~100 mm) -> raw_scale ~ 0.0234 -> must pick 1:50 (0.02), NOT 1:10!
    let (s_car, lbl_car) = pick_iso_scale(100.0 / 4270.0);
    assert_eq!(lbl_car, "1:50");
    assert!((s_car - 0.02).abs() < 1e-9);

    // Micro watch gear -> supports 10:1 and 5:1
    assert_eq!(pick_iso_scale(6.2).1, "5:1");
    assert_eq!(pick_iso_scale(12.0).1, "10:1");

    // 2. PDF string escaping must strip CR/LF/control chars so literal strings cannot break PDF syntax
    let escaped = pdf_escape("Line1\n(Evil)\r\nLine2\tØ10");
    assert!(!escaped.contains('\n') && !escaped.contains('\r') && !escaped.contains('\t'));
    assert!(escaped.contains("\\(Evil\\)") && escaped.contains("D10"));

    // 3. ISO First-Angle projection: view placed right of Front is Left-side view (-X)
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().unwrap();
    let cfg = DrawingDocument::for_part(&doc);
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    let side = drw
        .views
        .iter()
        .find(|v| v.name == "left")
        .expect("ISO First-Angle left view");
    let front = drw
        .views
        .iter()
        .find(|v| v.name == "front")
        .expect("front view");
    assert_eq!(side.label, "SEITENANSICHT LINKS");
    assert!(
        side.center_mm[0] > front.center_mm[0],
        "First-Angle left view sits right of Front"
    );
    assert_eq!(
        orthogonal_view_frame("left"),
        Some(([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]))
    );

    // 4. DXF must include R12 TABLES section with LTYPE (DASHED, CENTER) & LAYER definitions
    let dxf = export_drawing_dxf(&drw);
    assert!(
        dxf.contains("0\nSECTION\n2\nTABLES\n"),
        "DXF missing TABLES section"
    );
    assert!(
        dxf.contains("0\nLTYPE\n2\nDASHED\n"),
        "DXF missing DASHED LTYPE"
    );
    assert!(
        dxf.contains("0\nLTYPE\n2\nCENTER\n"),
        "DXF missing CENTER LTYPE"
    );
    assert!(
        dxf.contains("0\nLAYER\n2\nHIDDEN\n70\n0\n62\n8\n6\nDASHED\n"),
        "DXF HIDDEN layer missing DASHED linetype"
    );

    // 5. Section hatch deduplication: duplicating a square's edge in reversed order must NOT break hatch parity
    let dummy_view = DrawingViewSheet {
        name: "section".into(),
        label: "SCHNITT".into(),
        center_mm: [100.0, 100.0],
        scale: 1.0,
        hlr: HlrView2D {
            visible: Vec::new(),
            hidden: Vec::new(),
            min_x: -10.0,
            max_x: 10.0,
            min_y: -10.0,
            max_y: 10.0,
        },
    };
    let clean_square = [
        [-10.0_f32, -10.0, 10.0, -10.0],
        [10.0, -10.0, 10.0, 10.0],
        [10.0, 10.0, -10.0, 10.0],
        [-10.0, 10.0, -10.0, -10.0],
    ];
    let dup_square = [
        [-10.0_f32, -10.0, 10.0, -10.0],
        [10.0, -10.0, 10.0, 10.0],
        [10.0, 10.0, 10.0, -10.0], // exact reversed duplicate seam edge!
        [10.0, 10.0, -10.0, 10.0],
        [-10.0, 10.0, -10.0, -10.0],
    ];
    let h_clean = compute_section_hatch_lines(&dummy_view, &clean_square, 2.0, &[]);
    let h_dup = compute_section_hatch_lines(&dummy_view, &dup_square, 2.0, &[]);
    assert!(!h_clean.is_empty());
    assert_eq!(
        h_clean.len(),
        h_dup.len(),
        "duplicate contour edge must not corrupt hatch parity"
    );
}

#[test]
fn exploded_assembly_drawing_and_custom_title_block_template_render_in_svg_pdf_and_dxf() {
    let mut asm = crate::assembly::AssemblyDocument::sample_hainbuch_chuck_assembly();
    let asm_compact = asm.solve_and_build(0.35);
    asm.exploded_factor = 1.0;
    let asm_exploded = asm.solve_and_build(0.35);
    assert!(asm_exploded.exploded_compound_solid.is_some());

    let mut cfg = DrawingDocument {
        exploded: true,
        title_block_template: Some(TitleBlockTemplate {
            company: "ACME Precision".into(),
            standard: "DIN ISO 7200".into(),
            accent_hex: "#0055a5".into(),
            extra_fields: vec![
                ("Projekt".into(), "TOPlus-65".into()),
                ("Pruefer".into(), "M. Weber".into()),
            ],
        }),
        ..DrawingDocument::default()
    };
    cfg.manual_dimensions.push(ManualDimension {
        id: 1,
        kind: ManualDimensionKind::Linear,
        x1_mm: 55.0,
        y1_mm: 60.0,
        x2_mm: 105.0,
        y2_mm: 60.0,
        text_x_mm: 80.0,
        text_y_mm: 57.0,
        value_text: "110.0".into(),
        tolerance_fit: "h6".into(),
        tnp_face_key: None,
        associative: None,
        orphaned: false,
    });

    let drw_compact = generate_assembly_drawing(&asm.name, &asm_compact, None).expect("compact");
    let drw_exp =
        generate_assembly_drawing(&asm.name, &asm_exploded, Some(&cfg)).expect("exploded");

    // Exploded view must be labeled EXPLOSIONSANSICHT and have taller HLR projection than compact
    let exp_view = drw_exp
        .views
        .iter()
        .find(|v| v.label == "EXPLOSIONSANSICHT")
        .expect("expected EXPLOSIONSANSICHT view");
    assert_eq!(exp_view.name, "exploded");
    let compact_front = drw_compact
        .views
        .iter()
        .find(|v| v.name == "front")
        .unwrap();
    let exp_front = drw_exp.views.iter().find(|v| v.name == "front").unwrap();
    assert!(
        (exp_front.hlr.max_y - exp_front.hlr.min_y)
            > (compact_front.hlr.max_y - compact_front.hlr.min_y) + 20.0,
        "exploded assembly projection must span taller height than assembled view"
    );

    // SVG assertions: EXPLOSIONSANSICHT, custom TitleBlockTemplate, and distinct associative vs (REF) style
    assert!(drw_exp.svg.contains("EXPLOSIONSANSICHT"));
    assert!(drw_exp.svg.contains("ACME Precision"));
    assert!(drw_exp.svg.contains("DIN ISO 7200"));
    assert!(drw_exp.svg.contains("#0055a5"));
    assert!(drw_exp.svg.contains("Projekt: TOPlus-65"));
    assert!(drw_exp.svg.contains("Pruefer: M. Weber"));
    assert!(drw_exp
        .svg
        .contains(r##"font-style="italic" fill="#64748b""##));
    assert!(drw_exp.svg.contains("(REF)"));
    assert!(drw_exp.svg.contains("110.0 h6"));

    // PDF assertions: EXPLOSIONSANSICHT, custom template, /F2 Helvetica-Oblique for (REF), crisp ink for manual
    let pdf_bytes = export_drawing_pdf(&drw_exp);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_str.starts_with("%PDF-1.4"));
    assert!(pdf_str.contains("EXPLOSIONSANSICHT"));
    assert!(pdf_str.contains("ACME Precision"));
    assert!(pdf_str.contains("DIN ISO 7200"));
    assert!(pdf_str.contains("0.00 0.33 0.65 rg"));
    assert!(pdf_str.contains("Projekt: TOPlus-65"));
    assert!(pdf_str.contains("/BaseFont /Helvetica-Oblique"));
    assert!(pdf_str.contains("/F2 7.5 Tf 0.40 0.45 0.55 rg"));
    assert!(pdf_str.contains("110.0 h6"));

    // DXF assertions: EXPLOSIONSANSICHT, custom template, DIMENSIONS vs DIMENSIONS_REF + oblique angle
    let dxf = export_drawing_dxf(&drw_exp);
    assert!(dxf.contains("EXPLOSIONSANSICHT"));
    assert!(dxf.contains("ACME Precision"));
    assert!(dxf.contains("DIN ISO 7200"));
    assert!(dxf.contains("Projekt: TOPlus-65"));
    assert!(dxf.contains("\n8\nDIMENSIONS_REF\n"));
    assert!(dxf.contains("\n51\n12.0\n"));
    assert!(dxf.contains("110.0 h6"));
}

#[test]
fn part_model_fingerprint_is_deterministic_for_configuration_overrides() {
    use crate::PartConfiguration;
    use std::collections::HashMap;

    let solid = BrepSolid::make_box([20.0, 20.0, 20.0], [0.0, 0.0, 0.0]).unwrap();
    let mesh = solid.tessellate(0.5, 0.3);
    let mp = solid.mass_properties();

    let keys = [
        ("Alpha", "10"),
        ("Beta", "20"),
        ("Gamma", "30"),
        ("Delta", "40"),
        ("Epsilon", "50"),
        ("Zeta", "60"),
    ];

    let mut map_a = HashMap::new();
    for (k, v) in keys {
        map_a.insert(k.to_string(), v.to_string());
    }
    let mut map_b = HashMap::new();
    for (k, v) in keys.into_iter().rev() {
        map_b.insert(k.to_string(), v.to_string());
    }

    let mut doc_a = PartDocument::empty("DeterminismPart");
    doc_a.configurations.push(PartConfiguration {
        name: "Cfg1".into(),
        suppressed_features: vec![],
        parameter_overrides: map_a,
        material_override: None,
    });

    let mut doc_b = PartDocument::empty("DeterminismPart");
    doc_b.configurations.push(PartConfiguration {
        name: "Cfg1".into(),
        suppressed_features: vec![],
        parameter_overrides: map_b,
        material_override: None,
    });

    let fp_a = compute_part_model_fingerprint(&doc_a, Some(&solid), &mp, &mesh);
    let fp_b = compute_part_model_fingerprint(&doc_b, Some(&solid), &mp, &mesh);
    assert_eq!(
        fp_a, fp_b,
        "SHA-256 model fingerprint must be deterministic regardless of HashMap override order"
    );
}

#[test]
fn wave4_drawing_atomic_save_and_mirrored_thread_callouts() {
    let mut doc = PartDocument::empty("MirroredDrawingPart");
    let mut sk = hainbuch_sketch::Sketch2D::new();
    sk.add_circle(25.0, 0.0, 12.0, false);
    let sk_id = doc.push_feature(
        "SkBoss",
        FeatureKind::Sketch {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "Boss",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 25.0,
            symmetric: false,
            reverse: false,
        },
    );
    doc.push_feature(
        "M8Gewinde",
        FeatureKind::HoleWizard {
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            x_mm: 25.0,
            y_mm: 0.0,
            diameter_mm: 6.8,
            depth_mm: 18.0,
            through_all: false,
            counterbore_dia_mm: 0.0,
            counterbore_depth_mm: 0.0,
            thread_designation: Some("M8".into()),
            countersink_dia_mm: 0.0,
            countersink_angle_deg: 90.0,
            modeled_thread_3d: false,
        },
    );
    doc.push_feature(
        "Spiegeln",
        FeatureKind::MirrorBody {
            plane: crate::PlaneRef::new(crate::BasePlane::Right, 0.0),
            fuse: true,
        },
    );

    let out = doc.rebuild(0.35);
    let solid = out.solid.as_ref().expect("mirrored solid");
    let drw_cfg = DrawingDocument::for_part(&doc);
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &drw_cfg,
    );
    assert!(
        drw.detected_threads
            .iter()
            .any(|t| !t.left_hand && t.designation == "M8"),
        "drawing must include original RH M8 thread: {:?}",
        drw.detected_threads
    );
    assert!(
        drw.detected_threads
            .iter()
            .any(|t| t.left_hand && t.designation == "M8 LH"),
        "drawing must include mirrored LH M8 thread: {:?}",
        drw.detected_threads
    );

    // Atomic DrawingDocument::save_to_file leaves no .tmp artifacts and round-trips cleanly
    let tmp_dir = std::env::temp_dir().join(format!("hainbuch_drw_atomic_{}", std::process::id()));
    let _ = std::fs::create_dir_all(&tmp_dir);
    let drw_path = tmp_dir.join("sheet.hcdrw");
    drw_cfg
        .save_to_file(&drw_path)
        .expect("atomic save drawing");
    let raw = std::fs::read_to_string(&drw_path).expect("read drawing json");
    let loaded = DrawingDocument::from_json_str(&raw).expect("parse drawing json");
    assert_eq!(loaded.title, drw_cfg.title);
    let stale_tmps = std::fs::read_dir(&tmp_dir)
        .unwrap()
        .filter_map(|e| e.ok())
        .filter(|e| e.file_name().to_string_lossy().ends_with(".tmp"))
        .count();
    assert_eq!(stale_tmps, 0, "atomic save must not leave .tmp files");
    let _ = std::fs::remove_dir_all(&tmp_dir);
}

#[test]
fn v481_dxf_draft_banner_and_plusminus_degree_symbols_in_dxf_and_pdf() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.35);
    let solid = out.solid.as_ref().expect("flange solid");
    let mut drw_cfg = DrawingDocument::for_part(&doc);
    drw_cfg.manual_dimensions.push(ManualDimension {
        id: 1,
        kind: ManualDimensionKind::Angle,
        x1_mm: 50.0,
        y1_mm: 50.0,
        x2_mm: 80.0,
        y2_mm: 50.0,
        text_x_mm: 65.0,
        text_y_mm: 45.0,
        value_text: "45° ±0.5".into(),
        tolerance_fit: "±0.1°".into(),
        tnp_face_key: None,
        associative: None,
        orphaned: false,
    });

    let drw_draft = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &drw_cfg,
    );
    assert!(!drw_draft.approval_valid);
    let dxf_draft = export_drawing_dxf(&drw_draft);
    assert!(
        dxf_draft.contains("ENTWURF / UNVERIFIZIERT"),
        "unapproved DXF must carry draft banner"
    );
    assert!(
        dxf_draft.contains("45%%d %%p0.5 %%p0.1%%d"),
        "DXF must encode degree as %%d and plus-minus as %%p, got snippet"
    );

    let pdf_bytes = export_drawing_pdf(&drw_draft);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    assert!(
        pdf_str.contains("/Encoding /WinAnsiEncoding"),
        "PDF fonts must specify WinAnsiEncoding"
    );
    assert!(
        pdf_str.contains("45\\260 \\2610.5 \\2610.1\\260"),
        "PDF must preserve Latin-1 degree (\\260) and plus-minus (\\261)"
    );

    // Approve drawing -> DXF banner switches from ENTWURF to FERTIGUNGSFREIGABE
    drw_cfg.revision = "A".into();
    drw_cfg
        .approve_for_manufacturing(
            "Pruefstelle",
            "2026-12-18",
            "Freigegeben",
            DrawingApprovalChecklist {
                dimensions_verified: true,
                tolerances_verified: true,
                material_verified: true,
            },
            &drw_draft.model_fingerprint,
        )
        .expect("approve drawing");
    let drw_ok = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &drw_cfg,
    );
    assert!(drw_ok.approval_valid);
    let dxf_ok = export_drawing_dxf(&drw_ok);
    assert!(!dxf_ok.contains("ENTWURF / UNVERIFIZIERT"));
    assert!(
        dxf_ok.contains("FERTIGUNGSFREIGABE REV. A"),
        "approved DXF must emit FERTIGUNGSFREIGABE stamp"
    );
}

#[test]
fn v500_iso216_a4_to_a0_portrait_landscape_and_multi_sheet_title_block() {
    let expected = [
        (SheetSize::A4Landscape, (297.0, 210.0), (210.0, 297.0)),
        (SheetSize::A3Landscape, (420.0, 297.0), (297.0, 420.0)),
        (SheetSize::A2, (594.0, 420.0), (420.0, 594.0)),
        (SheetSize::A1, (841.0, 594.0), (594.0, 841.0)),
        (SheetSize::A0, (1189.0, 841.0), (841.0, 1189.0)),
    ];
    assert_eq!(SheetSize::ALL.len(), 5);
    for (sz, land, port) in expected {
        assert_eq!(sz.dims_mm(), land);
        assert_eq!(
            sz.dims_mm_with_orientation(SheetOrientation::Landscape),
            land
        );
        assert_eq!(
            sz.dims_mm_with_orientation(SheetOrientation::Portrait),
            port
        );
    }

    // Single-sheet Portrait check
    let mut cfg = DrawingDocument {
        sheet_size: SheetSize::A2,
        orientation: SheetOrientation::Portrait,
        ..DrawingDocument::default()
    };
    assert_eq!(cfg.active_sheet_dims(), (420.0, 594.0));
    assert_eq!(cfg.sheet_count(), 1);

    // Multi-sheet package: 2 sheets -> active dims from sheet 1 + "Blatt 1 / 2" in SVG, PDF & DXF
    cfg.sheets = vec![
        DrawingSheetSpec {
            sheet_number: 1,
            title: "Hauptansichten".into(),
            size: SheetSize::A1,
            orientation: SheetOrientation::Portrait,
            scale: 1.0,
        },
        DrawingSheetSpec {
            sheet_number: 2,
            title: "Details & Bohrungstabelle".into(),
            size: SheetSize::A3Landscape,
            orientation: SheetOrientation::Landscape,
            scale: 2.0,
        },
    ];
    assert_eq!(cfg.sheet_count(), 2);
    assert_eq!(cfg.active_sheet_dims(), (594.0, 841.0));

    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.35);
    let solid = out.solid.as_ref().expect("flange solid");
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    assert!((drw.sheet_width_mm - 594.0).abs() < 1e-6);
    assert!((drw.sheet_height_mm - 841.0).abs() < 1e-6);
    assert!(drw.svg.contains("Blatt 1 / 2"));
    assert!(drw.svg.contains("ISO A1 Hoch"));

    let pdf_bytes = export_drawing_pdf(&drw);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_str.contains("Blatt 1 / 2"));
    assert!(pdf_str.contains("ISO A1 Hoch"));

    let dxf = export_drawing_dxf(&drw);
    assert!(dxf.contains("Blatt 1 / 2"));
    assert!(dxf.contains("ISO A1 Hoch"));

    // Legacy v4 JSON without new fields deserializes cleanly via #[serde(default)]
    let legacy_json = r#"{"title":"Legacy","part_number":"HB-1","sheet_size":"A4Landscape"}"#;
    let parsed = DrawingDocument::from_json_str(legacy_json).expect("legacy json parse");
    assert_eq!(parsed.orientation, SheetOrientation::Landscape);
    assert_eq!(parsed.sheet_count(), 1);
    assert!(!parsed.show_hole_table);
}

#[test]
fn v500_detail_view_renders_callout_and_magnified_clipped_edges_in_svg_pdf_dxf() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.35);
    let solid = out.solid.as_ref().expect("flange solid");
    let mut cfg = DrawingDocument::for_part(&doc);
    cfg.detail_views.push(DetailViewSpec {
        label: "A".into(),
        source_view: "front".into(),
        center_u_mm: 0.0,
        center_v_mm: 9.0,
        radius_mm: 20.0,
        zoom_scale: 3.0,
    });

    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    let resolved = resolve_detail_views(&drw);
    assert_eq!(resolved.len(), 1);
    assert!(
        !resolved[0].visible_segs.is_empty(),
        "detail view must clip and magnify visible edges from source view"
    );
    // Source view `front` on A4 Landscape has base_scale = 1:2 (0.5), so zoom_scale = 3.0
    // yields true effective sheet scale eff_scale = 0.5 * 3.0 = 1.5 (M 1.5:1).
    assert_eq!(resolved[0].title_text, "EINZELHEIT A (M 1.5:1)");

    // SVG parity
    assert!(drw.svg.contains("EINZELHEIT A (M 1.5:1)"));
    assert!(drw.svg.contains("stroke-dasharray=\"2.4,1.2\""));

    // PDF parity (parentheses are escaped in PDF literal strings)
    let pdf_bytes = export_drawing_pdf(&drw);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_str.contains("EINZELHEIT A \\(M 1.5:1\\)"));
    assert!(pdf_str.contains("[4 2] 0 d"));

    // DXF parity
    let dxf = export_drawing_dxf(&drw);
    assert!(dxf.contains("0\nCIRCLE\n8\nDETAIL\n"));
    assert!(dxf.contains("EINZELHEIT A (M 1.5:1)"));
}

#[test]
fn v500_auxiliary_view_projects_inclined_occt_hlr_in_svg_pdf_dxf() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.35);
    let solid = out.solid.as_ref().expect("flange solid");
    let mut cfg = DrawingDocument::for_part(&doc);
    cfg.auxiliary_views.push(AuxiliaryViewSpec {
        label: "B".into(),
        direction: [1.0, 1.0, 1.0],
    });

    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    let aux_view = drw
        .views
        .iter()
        .find(|v| v.label == "HILFSANSICHT B")
        .expect("expected HILFSANSICHT B auxiliary view");
    assert!(
        !aux_view.hlr.visible.is_empty(),
        "OCCT HLR projection along [1,1,1] must produce visible edges"
    );

    assert!(drw.svg.contains("HILFSANSICHT B"));

    let pdf_bytes = export_drawing_pdf(&drw);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_str.contains("HILFSANSICHT B"));

    let dxf = export_drawing_dxf(&drw);
    assert!(dxf.contains("HILFSANSICHT B"));
}

#[test]
fn v500_hole_table_extracts_holes_and_threads_and_renders_bohrungstabelle_in_svg_pdf_dxf() {
    // 80x20x60 plate on Top plane (Y in [0..20]) with two bores:
    // - M8 threaded core bore (Ø6.8 mm, 15 mm blind depth) at (-20, 10)
    // - Ø10.0 mm plain through bore (20 mm full depth) at (+20, -10)
    let blk = BrepSolid::make_box([80.0, 20.0, 60.0], [-40.0, 0.0, -30.0]).expect("plate");
    let bore_m8 = BrepSolid::extrude_circle(PlaneFrame::top(), [-20.0, 10.0], 3.4, 30.0, true)
        .expect("M8 core bore");
    let bore_plain = BrepSolid::extrude_circle(PlaneFrame::top(), [20.0, -10.0], 5.0, 50.0, true)
        .expect("Ø10 bore");
    let solid = blk
        .cut(&bore_m8)
        .expect("cut M8")
        .cut(&bore_plain)
        .expect("cut plain");
    let mp = solid.mass_properties();
    let mesh = solid.tessellate(0.25, 0.25);

    let mut doc = PartDocument::empty("HoleTablePlate");
    let mut cfg = DrawingDocument::for_part(&doc);
    cfg.show_hole_table = true;

    // Smooth Ø6.8 + Ø10.0 plate without explicit thread features: neither bore may receive a
    // fabricated M8 thread label in the hole table; Ø6.8 appears solely in `heuristic_thread_hints`.
    let drw_smooth = generate_drawing(&doc, &solid, &mesh, &mp, 450.0, &cfg);
    assert!(
        drw_smooth
            .hole_table
            .iter()
            .all(|h| h.thread_label.is_none()),
        "smooth bores without explicit Thread features must stay unthreaded in hole table: {:?}",
        drw_smooth.hole_table
    );
    assert!(
        drw_smooth
            .heuristic_thread_hints
            .iter()
            .any(|t| t.designation == "M8" && t.is_heuristic()),
        "expected heuristic M8 hint separately: {:?}",
        drw_smooth.heuristic_thread_hints
    );

    // Now declare an explicit authoritative M8 thread on the Ø6.8 bore face only
    let m8_bore_fid = mesh
        .faces
        .iter()
        .find(|f| f.is_cylindrical && f.is_internal && (2.0 * f.radius_mm - 6.8).abs() < 0.2)
        .expect("Ø6.8 M8 core bore face")
        .id;
    doc.push_feature(
        "Gewinde M8",
        FeatureKind::Thread {
            face_id: m8_bore_fid,
            face_signature: None,
            plane: crate::PlaneRef::new(crate::BasePlane::Top, 0.0),
            x_mm: -20.0,
            y_mm: 10.0,
            designation: "M8".into(),
            nominal_dia_mm: 8.0,
            pitch_mm: 1.25,
            length_mm: 20.0,
            through_all: true,
            is_internal: true,
            left_hand: false,
            modeled_3d: false,
            add_chamfer_lead: false,
        },
    );

    let drw = generate_drawing(&doc, &solid, &mesh, &mp, 450.0, &cfg);
    assert!(
        drw.hole_table.len() >= 2,
        "expected at least 2 extracted holes, got: {:?}",
        drw.hole_table
    );
    assert_eq!(drw.hole_table[0].tag, "A1");
    assert_eq!(drw.hole_table[1].tag, "A2");
    assert!(
        drw.hole_table
            .iter()
            .any(|h| h.thread_label.as_deref() == Some("M8")),
        "expected M8 thread label in hole table: {:?}",
        drw.hole_table
    );
    assert!(
        drw.hole_table
            .iter()
            .any(|h| (h.diameter_mm - 10.0).abs() < 0.2 && (h.depth_mm - 20.0).abs() < 0.5),
        "expected Ø10x20 plain bore in hole table: {:?}",
        drw.hole_table
    );

    // SVG parity
    assert!(drw.svg.contains("BOHRUNGSTABELLE"));
    assert!(drw.svg.contains("Pos | X | Y | Ø / Gewinde | Tiefe"));
    assert!(drw.svg.contains(">A1<") || drw.svg.contains("A1 |"));
    assert!(drw.svg.contains("A2 |"));

    // PDF parity
    let pdf_bytes = export_drawing_pdf(&drw);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_str.contains("BOHRUNGSTABELLE"));
    assert!(pdf_str.contains("Pos | X | Y | D / Gewinde | Tiefe"));
    assert!(pdf_str.contains("A1 |"));
    assert!(pdf_str.contains("A2 |"));

    // DXF parity
    let dxf = export_drawing_dxf(&drw);
    assert!(dxf.contains("\n8\nHOLE_TABLE\n"));
    assert!(dxf.contains("BOHRUNGSTABELLE"));
    assert!(dxf.contains("Pos | X | Y | %%c / Gewinde | Tiefe"));
    assert!(dxf.contains("A1 |"));
    assert!(dxf.contains("A2 |"));
}

#[test]
fn v500_all_12_iso_gdt_symbols_format_and_render_across_svg_pdf_dxf() {
    assert_eq!(GdtSymbol::ALL.len(), 12);
    let mut seen_codes = std::collections::HashSet::new();
    for sym in GdtSymbol::ALL {
        let code = sym.ascii_code();
        assert!(
            code.is_ascii() && !code.is_empty(),
            "ascii_code must be strictly non-empty ASCII: {sym:?} -> {code}"
        );
        assert!(
            seen_codes.insert(code),
            "duplicate ascii_code {code} for {sym:?}"
        );
        assert!(!sym.label_de().is_empty());
        assert!(!sym.unicode_sym().is_empty());
    }

    // Verify the 6 newly added ISO 1101 symbols explicitly
    assert_eq!(GdtSymbol::Straightness.label_de(), "Geradheit");
    assert_eq!(GdtSymbol::Straightness.ascii_code(), "STR");
    assert_eq!(GdtSymbol::Circularity.label_de(), "Rundheit");
    assert_eq!(GdtSymbol::Circularity.ascii_code(), "CIRC");
    assert_eq!(GdtSymbol::Cylindricity.label_de(), "Zylinderform");
    assert_eq!(GdtSymbol::Cylindricity.ascii_code(), "CYL");
    assert_eq!(GdtSymbol::Angularity.label_de(), "Neigung");
    assert_eq!(GdtSymbol::Angularity.ascii_code(), "ANG");
    assert_eq!(GdtSymbol::ProfileLine.label_de(), "Linienprofil");
    assert_eq!(GdtSymbol::ProfileLine.ascii_code(), "PROFL");
    assert_eq!(GdtSymbol::ProfileSurface.label_de(), "Flaechenprofil");
    assert_eq!(GdtSymbol::ProfileSurface.ascii_code(), "PROFS");

    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.35);
    let solid = out.solid.as_ref().expect("flange solid");
    let mut cfg = DrawingDocument::for_part(&doc);
    for (i, sym) in GdtSymbol::ALL.iter().enumerate() {
        cfg.gdt_callouts.push(GdtCallout {
            symbol: *sym,
            tolerance_mm: 0.01 * ((i + 1) as f64),
            datum: "A".into(),
            note: format!("ISO-{}", sym.ascii_code()),
            ..Default::default()
        });
    }

    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    let pdf_bytes = export_drawing_pdf(&drw);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    let dxf = export_drawing_dxf(&drw);

    for sym in GdtSymbol::ALL {
        assert!(
            drw.svg.contains(sym.unicode_sym()) && drw.svg.contains(sym.label_de()),
            "SVG missing GD&T symbol {sym:?}"
        );
        assert!(
            pdf_str.contains(&format!("[{} |", sym.ascii_code())),
            "PDF missing GD&T ASCII code for {sym:?}"
        );
        assert!(
            dxf.contains(&format!("[{} |", sym.ascii_code())),
            "DXF missing GD&T ASCII code for {sym:?}"
        );
    }
}

#[test]
fn phase1_multipage_pdf_emits_true_multiple_page_objects() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.35);
    let solid = out.solid.as_ref().expect("flange solid");
    let mut cfg = DrawingDocument::for_part(&doc);
    cfg.sheets = vec![
        DrawingSheetSpec {
            sheet_number: 1,
            title: "Hauptansichten".into(),
            size: SheetSize::A3Landscape,
            orientation: SheetOrientation::Landscape,
            scale: 1.0,
        },
        DrawingSheetSpec {
            sheet_number: 2,
            title: "Bohrungstabelle und Stueckliste".into(),
            size: SheetSize::A4Landscape,
            orientation: SheetOrientation::Portrait,
            scale: 0.5,
        },
    ];
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    let pdf_bytes = export_drawing_pdf(&drw);
    let pdf_str = String::from_utf8_lossy(&pdf_bytes);
    assert!(pdf_str.contains("/Count 2"), "PDF must have /Count 2");
    assert_eq!(
        pdf_str.matches("/Type /Page ").count(),
        2,
        "PDF must contain exactly 2 /Type /Page objects"
    );
    assert!(pdf_str.contains("Blatt 2 / 2"));
}

#[test]
fn phase3_iso286_dimensions_balloons_hatch_and_step_ap242_pmi() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.35);
    let solid = out.solid.as_ref().expect("flange solid");
    let mut cfg = DrawingDocument::for_part(&doc);
    cfg.manual_dimensions.push(ManualDimension {
        id: 1,
        kind: ManualDimensionKind::Diameter,
        x1_mm: 50.0,
        y1_mm: 80.0,
        x2_mm: 90.0,
        y2_mm: 80.0,
        text_x_mm: 70.0,
        text_y_mm: 76.0,
        value_text: "30".into(),
        tolerance_fit: "H7".into(),
        tnp_face_key: None,
        associative: None,
        orphaned: false,
    });
    cfg.balloons.push(BalloonCallout {
        item_no: 1,
        target_x_mm: 70.0,
        target_y_mm: 90.0,
        balloon_x_mm: 105.0,
        balloon_y_mm: 65.0,
    });
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    // ISO 286 H7 on Ø30 must auto-expand to +0.021/+0.000 in SVG, PDF & DXF!
    assert!(drw.svg.contains("+0.021/+0.000"));
    assert!(drw.svg.contains(r#"r="4.2""#)); // Balloon circle
    let pdf = String::from_utf8_lossy(&export_drawing_pdf(&drw)).into_owned();
    assert!(pdf.contains("+0.021/+0.000"));
    let dxf = export_drawing_dxf(&drw);
    assert!(dxf.contains("BALLOONS") && dxf.contains("+0.021/+0.000"));

    // ISO 128 material hatching styles
    assert!(Iso128HatchStyle::for_material_name("POM Kunststoff").cross_hatch);
    assert!(Iso128HatchStyle::for_material_name("Messing CuZn39Pb3").double_line);

    // STEP AP242 PMI export embeds GD&T & ISO 286 dimensions + AP242 schema + .pmi.json sidecar
    let pmi_path = std::env::temp_dir().join("hainbuch_phase3_pmi_test.step");
    export_step_ap242_with_pmi(solid, &drw, &pmi_path).expect("export AP242 PMI");
    let step_txt = std::fs::read_to_string(&pmi_path).expect("read step");
    assert!(step_txt.contains("AP242") || step_txt.contains("MANAGED_MODEL_BASED_3D_ENGINEERING"));
    assert!(step_txt.contains("HAINBUCH_CAD_STEP_AP242_PMI_BEGIN"));
    assert!(step_txt.contains("+0.021/+0.000"));
    let sidecar_path = pmi_path.with_extension("pmi.json");
    assert!(
        sidecar_path.exists(),
        "AP242 PMI JSON sidecar must be created"
    );
    let sidecar_txt = std::fs::read_to_string(&sidecar_path).expect("read pmi.json");
    assert!(sidecar_txt.contains("\"AP242DIS\"") && sidecar_txt.contains("+0.021/+0.000"));
    let _ = std::fs::remove_file(&pmi_path);
    let _ = std::fs::remove_file(&sidecar_path);
}

#[test]
fn offset_section_and_broken_view_render_across_svg_pdf_and_dxf() {
    use crate::{BasePlane, FeatureKind, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    let mut doc = PartDocument::empty("LongSteppedShaft");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 240.0, 24.0, false);
    let sid = doc.push_feature(
        "ShaftSketch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "ShaftExtrude",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 24.0,
            symmetric: true,
            reverse: false,
        },
    );
    let out = doc.rebuild(0.3);
    let solid = out.solid.as_ref().expect("valid shaft");

    let mut cfg = DrawingDocument::default();
    cfg.offset_sections.push(OffsetSectionSpec {
        label: "B".into(),
        step_offsets_mm: vec![-5.0, 5.0],
        axis: "Z".into(),
    });
    cfg.broken_views.push(BrokenViewSpec {
        view_name: "front".into(),
        axis: "X".into(),
        break_start_mm: -40.0,
        break_end_mm: 40.0,
        visual_gap_mm: 8.0,
    });
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );

    // Verify Offset Section view generated
    let osec = drw
        .views
        .iter()
        .find(|v| v.name == "offset_section_b")
        .expect("offset_section_b view must exist");
    assert_eq!(osec.label, "STUFENSCHNITT B-B");
    assert!(!osec.hlr.visible.is_empty());

    // Verify Broken View shortened front view span from 240 mm to ~(240 - 80 + 8) = 168 mm
    let front = drw.views.iter().find(|v| v.name == "front").unwrap();
    assert!(front.label.contains("BRUCHANSICHT"));
    let compressed_span = front.hlr.max_x - front.hlr.min_x;
    assert!(
        compressed_span < 185.0 && compressed_span > 150.0,
        "Expected broken view span ~168 mm, got {compressed_span:.1} mm"
    );

    // Verify SVG, PDF, and DXF all include both labels
    assert!(drw.svg.contains("STUFENSCHNITT B-B") && drw.svg.contains("BRUCHANSICHT"));
    let pdf = String::from_utf8_lossy(&export_drawing_pdf(&drw)).into_owned();
    assert!(pdf.contains("STUFENSCHNITT B-B") && pdf.contains("BRUCHANSICHT"));
    let dxf = export_drawing_dxf(&drw);
    assert!(dxf.contains("STUFENSCHNITT B-B") && dxf.contains("BRUCHANSICHT"));
}

#[test]
fn weld_symbol_and_balloon_edits_invalidate_approval_and_step_ap242_sanitizes_comment_close() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().unwrap();
    let mut cfg = DrawingDocument::for_part(&doc);
    let drw0 = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    let fp = drw0.model_fingerprint.clone();

    cfg.approve_for_manufacturing(
        "Dr. Pruefer",
        "2026-12-19",
        "Freigabe Serie",
        DrawingApprovalChecklist {
            dimensions_verified: true,
            tolerances_verified: true,
            material_verified: true,
        },
        &fp,
    )
    .expect("approve drawing");
    assert!(cfg.is_approved_for_state(&fp));

    // BUG-03: Adding/modifying a weld symbol MUST invalidate manufacturing approval!
    let mut cfg_weld = cfg.clone();
    cfg_weld.weld_symbols.push(WeldSymbolCallout {
        kind: WeldSymbolKind::Fillet,
        size_mm: 4.0,
        size_prefix: "a".into(),
        length_mm: Some(50.0),
        all_around: false,
        field_weld: false,
        other_side: false,
        process_iso4063: "135".into(),
        arrow_x_mm: 80.0,
        arrow_y_mm: 80.0,
        ref_x_mm: 95.0,
        ref_y_mm: 95.0,
    });
    assert!(
        !cfg_weld.is_approved_for_state(&fp),
        "Adding a weld symbol must invalidate drawing approval"
    );
    let drw_weld = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_weld,
    );
    assert!(!drw_weld.approval_valid);

    // Modifying balloons MUST also invalidate manufacturing approval!
    let mut cfg_bal = cfg.clone();
    cfg_bal.balloons.push(BalloonCallout {
        item_no: 2,
        target_x_mm: 50.0,
        target_y_mm: 60.0,
        balloon_x_mm: 65.0,
        balloon_y_mm: 75.0,
    });
    assert!(
        !cfg_bal.is_approved_for_state(&fp),
        "Adding/editing a BOM balloon must invalidate drawing approval"
    );

    // STEP AP242 `*/` comment-injection sanitization
    let mut cfg_inj = DrawingDocument::for_part(&doc);
    cfg_inj.title = "Flansch */ END-ISO-10303-21; /*".into();
    let drw_inj = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg_inj,
    );
    let step_path = std::env::temp_dir().join(format!(
        "hainbuch_ap242_sanitize_{}.step",
        std::process::id()
    ));
    export_step_ap242_with_pmi(solid, &drw_inj, &step_path).expect("export AP242");
    let step_txt = std::fs::read_to_string(&step_path).expect("read step");
    let _ = std::fs::remove_file(&step_path);
    let _ = std::fs::remove_file(step_path.with_extension("pmi.json"));
    let pmi_block = step_txt
        .split("/* HAINBUCH_CAD_STEP_AP242_PMI_BEGIN")
        .nth(1)
        .expect("PMI block");
    let (inside_comment, _) = pmi_block.split_once("*/").expect("closing */");
    assert!(
        inside_comment.contains("HAINBUCH_CAD_STEP_AP242_PMI_END"),
        "Premature '*/' inside title must be sanitized so comment stays open until PMI_END"
    );
}

#[test]
fn left_view_projection_sign_and_dxf_declared_layers_match_entities() {
    let doc = PartDocument::sample_hainbuch_flange();
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().unwrap();
    let mut cfg = DrawingDocument::for_part(&doc);
    cfg.show_centerlines = true;
    cfg.weld_symbols.push(WeldSymbolCallout {
        kind: WeldSymbolKind::Fillet,
        size_mm: 3.0,
        size_prefix: "a".into(),
        length_mm: None,
        all_around: true,
        field_weld: false,
        other_side: false,
        process_iso4063: "141".into(),
        arrow_x_mm: 70.0,
        arrow_y_mm: 70.0,
        ref_x_mm: 85.0,
        ref_y_mm: 85.0,
    });
    let drw = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &cfg,
    );
    let left_view = drw
        .views
        .iter()
        .find(|v| v.name == "left")
        .expect("left view");

    // BUG-07a: In OCCT project_hlr([-1,0,0], [0,1,0]), xdir = up x zdir = [0, 0, +1], so +Z maps to larger sheet X!
    let s_pos_z = project_model_pt_to_view_sheet(left_view, [0.0, 5.0, 25.0]).unwrap();
    let s_neg_z = project_model_pt_to_view_sheet(left_view, [0.0, 5.0, -25.0]).unwrap();
    assert!(
        s_pos_z[0] > s_neg_z[0],
        "Left view must project +Z to larger sheet X matching OCCT HLR, got pos={:.2} vs neg={:.2}",
        s_pos_z[0],
        s_neg_z[0]
    );

    // BUG-07d: DXF TABLES -> LAYER must declare both CENTERLINES and WELDS layers
    let dxf = export_drawing_dxf(&drw);
    let tables_sec = dxf
        .split("0\nSECTION\n2\nTABLES\n")
        .nth(1)
        .and_then(|s| s.split("0\nENDSEC\n").next())
        .expect("DXF TABLES section");
    assert!(tables_sec.contains("0\nTABLE\n2\nLAYER\n70\n17\n"));
    assert!(tables_sec.contains("0\nLAYER\n2\nCENTERLINES\n"));
    assert!(tables_sec.contains("0\nLAYER\n2\nWELDS\n"));
}

#[test]
fn broken_view_unbroken_dims_x_offset_section_outer_fillet_no_pcd_pmi_persist_and_symlink_guard() {
    use crate::{BasePlane, FeatureKind, PlaneRef};
    use hainbuch_sketch::Sketch2D;

    // 1. 3D MBD PMI native persistence on PartDocument + DrawingDocument::for_part seeding
    let mut pmi_doc = PartDocument::empty("MbdPersistedPart");
    pmi_doc.pmi_datums.push(DatumTag {
        letter: "A".into(),
        x_mm: 40.0,
        y_mm: 60.0,
        ..Default::default()
    });
    pmi_doc.pmi_gdt.push(GdtCallout {
        symbol: GdtSymbol::Flatness,
        tolerance_mm: 0.02,
        datum: "A".into(),
        note: "Stirnflaeche".into(),
        ..Default::default()
    });
    let json = serde_json::to_string_pretty(&pmi_doc).expect("serialize PartDocument PMI");
    let reloaded = PartDocument::from_json_str(&json).expect("deserialize PartDocument PMI");
    assert_eq!(reloaded.pmi_datums.len(), 1);
    assert_eq!(reloaded.pmi_gdt.len(), 1);
    let seeded_cfg = DrawingDocument::for_part(&reloaded);
    assert_eq!(seeded_cfg.datum_tags.len(), 1);
    assert_eq!(seeded_cfg.gdt_callouts.len(), 1);

    // 2. Broken view must display true un-foreshortened (240.0) (REF) width across SVG, PDF, DXF
    let mut shaft_doc = PartDocument::empty("BrokenTrueDimShaft");
    let mut sk = Sketch2D::new();
    sk.add_rectangle(0.0, 0.0, 240.0, 24.0, false);
    let sid = shaft_doc.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Front, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    shaft_doc.push_feature(
        "Ext",
        FeatureKind::ExtrudeBoss {
            sketch_id: sid,
            depth_mm: 24.0,
            symmetric: true,
            reverse: false,
        },
    );
    let sout = shaft_doc.rebuild(0.3);
    let ssolid = sout.solid.as_ref().unwrap();
    let mut bcfg = DrawingDocument::default();
    bcfg.broken_views.push(BrokenViewSpec {
        view_name: "front".into(),
        axis: "X".into(),
        break_start_mm: -40.0,
        break_end_mm: 40.0,
        visual_gap_mm: 8.0,
    });
    let bdrw = generate_drawing(
        &shaft_doc,
        ssolid,
        &sout.mesh,
        &sout.mass_props,
        sout.mass_grams,
        &bcfg,
    );
    assert!(
        bdrw.svg.contains("(240.0) (REF)"),
        "Broken view SVG must preserve true 240.0 mm dimension, got: {}",
        bdrw.svg
    );
    let bpdf = String::from_utf8_lossy(&export_drawing_pdf(&bdrw)).into_owned();
    assert!(bpdf.contains("\\(240.0\\) \\(REF\\)"));
    let bdxf = export_drawing_dxf(&bdrw);
    assert!(bdxf.contains("(240.0) (REF)"));

    // 3. OffsetSectionSpec axis "X" on positive-Z block (Z in [10..50]) maps u = -z properly
    let zblk = BrepSolid::make_box([40.0, 30.0, 40.0], [-20.0, 0.0, 10.0]).unwrap();
    let zmp = zblk.mass_properties();
    let zmesh = zblk.tessellate(0.3, 0.3);
    let mut xsec_cfg = DrawingDocument::default();
    xsec_cfg.offset_sections.push(OffsetSectionSpec {
        label: "X".into(),
        step_offsets_mm: vec![-5.0, 5.0],
        axis: "X".into(),
    });
    let xdrw = generate_drawing(&pmi_doc, &zblk, &zmesh, &zmp, 100.0, &xsec_cfg);
    let xview = xdrw
        .views
        .iter()
        .find(|v| v.name == "offset_section_x")
        .expect("X-axis offset section on Z=[10..50] block must retain segments via u=-z");
    assert!(!xview.hlr.visible.is_empty());

    // 4. Rectangular block with 4 outer R5 vertical corner fillets must produce 0 fake bolt circles
    let mut fblk = PartDocument::empty("FilletedCornerBlock");
    let mut sk_f = Sketch2D::new();
    sk_f.add_rectangle(0.0, 0.0, 60.0, 60.0, false);
    let sk_f_id = fblk.push_feature(
        "Sk",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk_f,
        },
    );
    fblk.push_feature(
        "Ext",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_f_id,
            depth_mm: 20.0,
            symmetric: false,
            reverse: false,
        },
    );
    let pre_f = fblk.rebuild(0.3).mesh;
    let vert_edges: Vec<u32> = pre_f
        .edges
        .iter()
        .filter(|e| (e.midpoint[1] - 10.0).abs() < 0.5 && (e.length_mm - 20.0).abs() < 0.5)
        .map(|e| e.id)
        .collect();
    assert_eq!(vert_edges.len(), 4);
    fblk.push_feature(
        "CornerFillets",
        FeatureKind::Fillet {
            edge_ids: vert_edges,
            edge_signatures: Vec::new(),
            radius_mm: 5.0,
            radius_end_mm: None,
        },
    );
    let fout = fblk.rebuild(0.25);
    let fsolid = fout.solid.as_ref().unwrap();
    let fdrw = generate_drawing(
        &fblk,
        fsolid,
        &fout.mesh,
        &fout.mass_props,
        fout.mass_grams,
        &DrawingDocument::default(),
    );
    assert!(
        fdrw.pitch_circles.is_empty(),
        "4 outer corner fillets must never form a fake bolt circle: {:?}",
        fdrw.pitch_circles
    );

    // 5. Symlink on <stem>.pmi.json sidecar must be rejected by export_step_ap242_with_pmi
    #[cfg(unix)]
    {
        let dir =
            std::env::temp_dir().join(format!("hainbuch_pmi_sym_guard_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let victim = dir.join("victim.json");
        std::fs::write(&victim, "SAFE").unwrap();
        let step_out = dir.join("part.step");
        let sidecar_sym = dir.join("part.pmi.json");
        std::os::unix::fs::symlink(&victim, &sidecar_sym).unwrap();
        let res = export_step_ap242_with_pmi(fsolid, &fdrw, &step_out);
        assert!(res.is_err(), "symlinked .pmi.json sidecar must be rejected");
        assert_eq!(std::fs::read_to_string(&victim).unwrap(), "SAFE");
        let _ = std::fs::remove_dir_all(&dir);
    }
}

#[test]
fn c19c7_bug15_drawing_date_is_today_and_layout_has_zero_overlap_or_clipping() {
    // 1. Pure UTC calendar conversion vectors (zero external crates)
    assert_eq!(unix_days_to_iso_date(0), "1970-01-01");
    assert_eq!(unix_days_to_iso_date(11_016), "2000-02-29");
    assert_eq!(unix_days_to_iso_date(19_782), "2024-02-29");
    let today_utc = current_utc_date_iso();
    assert!(
        is_valid_iso_date(&today_utc),
        "today UTC date must be valid ISO: {today_utc}"
    );
    assert_ne!(
        today_utc, "2026-12-15",
        "current_utc_date_iso() must use real current UTC system date, never hardcoded 2026-12-15"
    );
    let today = current_local_date_iso();
    assert!(
        is_valid_iso_date(&today),
        "today local date must be valid ISO: {today}"
    );
    assert_ne!(
        today, "2026-12-15",
        "Drawing default date must use real current local system date, never hardcoded 2026-12-15"
    );
    let def_cfg = DrawingDocument::default();
    assert_eq!(def_cfg.date_iso, today);
    assert_ne!(def_cfg.date_iso, "2026-12-15");

    // Existing serialized `.hcdrw` dates MUST still load verbatim!
    let saved_cfg = DrawingDocument {
        date_iso: "2025-07-04".into(),
        ..Default::default()
    };
    let json = serde_json::to_string(&saved_cfg).expect("serialize drawing");
    let loaded = DrawingDocument::from_json_str(&json).expect("deserialize drawing");
    assert_eq!(loaded.date_iso, "2025-07-04");

    // 2. Geometric non-overlap & sheet-bounds invariants on DN110 (4 PMI GD&T + Hole Table)
    //    across BOTH ISO A4 Landscape AND ISO A3 Landscape!
    let dn110_path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../examples/spannflansch_dn110.hcad");
    let doc = PartDocument::load_from_file(&dn110_path).expect("load DN110");
    let out = doc.rebuild(0.25);
    let solid = out.solid.as_ref().expect("DN110 solid");

    for (sheet_size, show_holes, min_expected_scale) in [
        (SheetSize::A4Landscape, false, 0.5),
        (SheetSize::A4Landscape, true, 0.5),
        (SheetSize::A3Landscape, false, 1.0),
        (SheetSize::A3Landscape, true, 1.0),
    ] {
        let mut cfg = DrawingDocument::for_part(&doc);
        cfg.sheet_size = sheet_size;
        cfg.show_hole_table = show_holes;
        assert_eq!(cfg.date_iso, today);
        assert_eq!(cfg.gdt_callouts.len(), 4);

        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        assert!(
            drw.scale >= min_expected_scale,
            "{sheet_size:?} (holes={show_holes}): expected scale >= {min_expected_scale}, got {} ({})",
            drw.scale,
            drw.scale_label
        );
        assert!(
            drw.svg.contains(&today),
            "SVG title block must contain today's date {today}"
        );

        let bounds = compute_drawing_layout_bounds(&drw);
        // Title block 100% inside sheet border frame (zero clipping!)
        assert!(
            bounds.title_block.is_inside(bounds.border),
            "{sheet_size:?}: title block {:?} clips outside border {:?}",
            bounds.title_block,
            bounds.border
        );
        let gdt_rect = bounds.gdt_table.expect("DN110 has 4 GD&T callouts");
        assert!(
            gdt_rect.is_inside(bounds.border),
            "{sheet_size:?}: GD&T table {:?} clips outside border {:?}",
            gdt_rect,
            bounds.border
        );
        assert!(
            !gdt_rect.overlaps(bounds.title_block),
            "{sheet_size:?}: GD&T table {:?} overlaps title block {:?}",
            gdt_rect,
            bounds.title_block
        );
        if let Some(ht_rect) = bounds.hole_table {
            assert!(
                ht_rect.is_inside(bounds.border),
                "{sheet_size:?}: hole table {:?} clips outside border {:?}",
                ht_rect,
                bounds.border
            );
            assert!(
                !ht_rect.overlaps(bounds.title_block),
                "{sheet_size:?}: hole table {:?} overlaps title block {:?}",
                ht_rect,
                bounds.title_block
            );
            assert!(
                !ht_rect.overlaps(gdt_rect),
                "{sheet_size:?}: hole table {:?} overlaps GD&T table {:?}",
                ht_rect,
                gdt_rect
            );
        }

        // Every view MUST be inside border, disjoint from every other view, AND disjoint from
        // GD&T table, Hole Table, and Title Block!
        for (i, (vname, vrect)) in bounds.views.iter().enumerate() {
            assert!(
                vrect.is_inside(bounds.border),
                "{sheet_size:?} (holes={show_holes}): view '{vname}' {vrect:?} clips outside border {:?}",
                bounds.border
            );
            assert!(
                !vrect.overlaps(bounds.title_block),
                "{sheet_size:?} (holes={show_holes}): view '{vname}' {vrect:?} overlaps title block {:?}",
                bounds.title_block
            );
            assert!(
                !vrect.overlaps(gdt_rect),
                "{sheet_size:?} (holes={show_holes}): view '{vname}' {vrect:?} overlaps GD&T table {gdt_rect:?}"
            );
            if let Some(ht_rect) = bounds.hole_table {
                assert!(
                    !vrect.overlaps(ht_rect),
                    "{sheet_size:?} (holes={show_holes}): view '{vname}' {vrect:?} overlaps hole table {ht_rect:?}"
                );
            }
            for (other_name, other_rect) in bounds.views.iter().skip(i + 1) {
                assert!(
                    !vrect.overlaps(*other_rect),
                    "{sheet_size:?} (holes={show_holes}): view '{vname}' {vrect:?} overlaps view '{other_name}' {other_rect:?}"
                );
            }
        }
    }
}
