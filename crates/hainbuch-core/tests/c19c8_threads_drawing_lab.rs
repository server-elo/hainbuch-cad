//! Cycle 19C8 (`v19.25.13-Kandidat`) Pillars 2 & 3 Regression Lab:
//! - Authoritative ISO/DIN threads on `CircularHolePattern` (`PatternThreadSpec` on `PartDocument`)
//! - Default visible `BOHRUNGSTABELLE` (`DrawingDocument::default().show_hole_table == true`)
//! - Crisp non-overlapping grouped thread & bolt-circle callouts across SVG, PDF, and DXF
//! - Real 3D helical modeled threads on `CircularHolePattern` (`ThreadDetectionSource::Modeled3DHelix`)
//! - Fail-closed negative controls & IGES neutral interchange thread-loss disclosure

use hainbuch_core::assembly::BomItem;
use hainbuch_core::document::{MaterialAssignmentStatus, PatternThreadSpec};
use hainbuch_core::drawing::{
    compute_drawing_layout_bounds, export_drawing_dxf, export_drawing_pdf,
    export_step_ap242_with_pmi, generate_drawing, DrawingDocument, DrawingOutput, GdtCallout,
    GdtSymbol, SheetSize,
};
use hainbuch_core::{
    assess_neutral_export_loss, export_part_cad_checked_with_report, BasePlane,
    CanonicalExportFormat, DiagCode, FeatureKind, MaterialKind, PartDocument, PlaneRef,
    RebuildCache, Severity, ThreadDetectionSource,
};
use hainbuch_sketch::Sketch2D;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

fn unique_tmp_path(tag: &str, ext: &str) -> PathBuf {
    static SEQ: AtomicU64 = AtomicU64::new(1);
    let n = SEQ.fetch_add(1, Ordering::Relaxed);
    std::env::temp_dir().join(format!(
        "hainbuch_c19c8_{tag}_{}_{n}.{ext}",
        std::process::id()
    ))
}

fn assert_layout_zero_overlap_and_zero_clipping(drw: &DrawingOutput, label: &str) {
    let bounds = compute_drawing_layout_bounds(drw);
    assert!(
        bounds.title_block.is_inside(bounds.border),
        "{label}: title block {:?} clips outside border {:?}",
        bounds.title_block,
        bounds.border
    );

    let mut tables: Vec<(&str, hainbuch_core::drawing::SheetRect)> =
        vec![("title_block", bounds.title_block)];
    if let Some(ht) = bounds.hole_table {
        tables.push(("hole_table", ht));
    }
    if let Some(gdt) = bounds.gdt_table {
        tables.push(("gdt_table", gdt));
    }
    if let Some(bom) = bounds.bom_table {
        tables.push(("bom_table", bom));
    }
    if let Some(kn) = bounds.knurl_table {
        tables.push(("knurl_table", kn));
    }
    if let Some(pmi) = bounds.pmi_dim_table {
        tables.push(("pmi_dim_table", pmi));
    }

    for (i, (name_a, rect_a)) in tables.iter().enumerate() {
        assert!(
            rect_a.is_inside(bounds.border),
            "{label}: table '{name_a}' {rect_a:?} clips outside border {:?}",
            bounds.border
        );
        for (name_b, rect_b) in tables.iter().skip(i + 1) {
            assert!(
                !rect_a.overlaps(*rect_b),
                "{label}: table '{name_a}' {rect_a:?} overlaps table '{name_b}' {rect_b:?}"
            );
        }
    }

    for (i, (vname, vrect)) in bounds.views.iter().enumerate() {
        assert!(
            vrect.is_inside(bounds.border),
            "{label}: view '{vname}' {vrect:?} clips outside border {:?}",
            bounds.border
        );
        for (tname, trect) in &tables {
            assert!(
                !vrect.overlaps(*trect),
                "{label}: view '{vname}' {vrect:?} overlaps table '{tname}' {trect:?}"
            );
        }
        for (other_name, other_rect) in bounds.views.iter().skip(i + 1) {
            assert!(
                !vrect.overlaps(*other_rect),
                "{label}: view '{vname}' {vrect:?} overlaps view '{other_name}' {other_rect:?}"
            );
        }
    }
}

fn sample_gdt_and_bom() -> (Vec<GdtCallout>, Vec<BomItem>) {
    let gdt = vec![
        GdtCallout {
            symbol: GdtSymbol::Flatness,
            tolerance_mm: 0.02,
            datum: String::new(),
            note: "Auflageflaeche".into(),
            target_face_id: None,
            target_face_signature: None,
            tnp_face_key: None,
        },
        GdtCallout {
            symbol: GdtSymbol::Runout,
            tolerance_mm: 0.015,
            datum: "A".into(),
            note: "Spannnabe".into(),
            target_face_id: None,
            target_face_signature: None,
            tnp_face_key: None,
        },
        GdtCallout {
            symbol: GdtSymbol::Concentricity,
            tolerance_mm: 0.01,
            datum: "A".into(),
            note: "Zentralbohrung".into(),
            target_face_id: None,
            target_face_signature: None,
            tnp_face_key: None,
        },
        GdtCallout {
            symbol: GdtSymbol::Position,
            tolerance_mm: 0.05,
            datum: "A|B".into(),
            note: "Lochkreis TK 88".into(),
            target_face_id: None,
            target_face_signature: None,
            tnp_face_key: None,
        },
    ];
    let bom = vec![
        BomItem {
            item_no: 1,
            part_number: "HB-DN110-01".into(),
            name: "Spannflansch DN110".into(),
            material: "42CrMo4".into(),
            quantity: 1,
            unit_mass_grams: 1850.0,
            total_mass_grams: 1850.0,
            volume_cm3: 235.6,
            material_status: MaterialAssignmentStatus::NativeDocumentAuthoritative,
            mass_verified: true,
            verified_mass_grams: Some(1850.0),
            source_drift_detected: false,
        },
        BomItem {
            item_no: 2,
            part_number: "DIN912-M12x1.5".into(),
            name: "Zylinderschraube 12.9".into(),
            material: "42CrMo4".into(),
            quantity: 6,
            unit_mass_grams: 28.0,
            total_mass_grams: 168.0,
            volume_cm3: 3.57,
            material_status: MaterialAssignmentStatus::NativeDocumentAuthoritative,
            mass_verified: true,
            verified_mass_grams: Some(168.0),
            source_drift_detected: false,
        },
    ];
    (gdt, bom)
}

#[test]
fn c19c8_test1_backwards_compat_smooth_flange_default_hole_table_and_layout() {
    // Verify default config turns BOHRUNGSTABELLE ON by default
    assert!(DrawingDocument::default().show_hole_table);

    let dn110_path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/spannflansch_dn110.hcad");
    let loaded_example = PartDocument::load_from_file(&dn110_path).expect("load example DN110");
    assert!(
        loaded_example.pattern_threads.is_empty(),
        "legacy .hcad without pattern_threads must deserialize cleanly as empty BTreeMap"
    );

    for (tag, doc) in [
        ("example_dn110", loaded_example),
        ("sample_flange", PartDocument::sample_hainbuch_flange()),
    ] {
        let out = doc.rebuild(0.25);
        assert!(!out.has_errors(), "{tag}: {:?}", out.diagnostics);
        let solid = out.solid.as_ref().expect("flange solid");

        assert_eq!(
            out.authoritative_threads().len(),
            0,
            "{tag} smooth flange MUST have 0 authoritative threads"
        );
        assert_eq!(
            out.heuristic_thread_hints().len(),
            6,
            "{tag} smooth flange MUST keep 6 heuristic Ø10.5 hints"
        );

        let (extra_gdt, extra_bom) = sample_gdt_and_bom();
        for sheet_size in [SheetSize::A4Landscape, SheetSize::A3Landscape] {
            for with_tables in [false, true] {
                let mut cfg = DrawingDocument::for_part(&doc);
                assert!(
                    cfg.show_hole_table,
                    "{tag}: DrawingDocument::for_part must default show_hole_table = true"
                );
                cfg.sheet_size = sheet_size;
                if with_tables {
                    if cfg.gdt_callouts.is_empty() {
                        cfg.gdt_callouts = extra_gdt.clone();
                    }
                    cfg.bom_items = extra_bom.clone();
                }

                let drw = generate_drawing(
                    &doc,
                    solid,
                    &out.mesh,
                    &out.mass_props,
                    out.mass_grams,
                    &cfg,
                );
                let case_lbl = format!("{tag}/{sheet_size:?}/tables={with_tables}");
                assert!(drw.config.show_hole_table, "{case_lbl}");
                assert!(drw.detected_threads.is_empty(), "{case_lbl}");
                assert_eq!(drw.heuristic_thread_hints.len(), 6, "{case_lbl}");
                assert_eq!(
                    drw.hole_table.len(),
                    7,
                    "{case_lbl}: expected 7 holes (Ø34 + 6× Ø10.5), got {:?}",
                    drw.hole_table
                );
                assert!(
                    drw.hole_table.iter().all(|h| h.thread_label.is_none()),
                    "{case_lbl}: smooth flange must NEVER fabricate thread labels: {:?}",
                    drw.hole_table
                );

                // Layout bounds: visible BOHRUNGSTABELLE + ZERO overlap + ZERO clipping
                let bounds = compute_drawing_layout_bounds(&drw);
                assert!(
                    bounds.hole_table.is_some(),
                    "{case_lbl}: BOHRUNGSTABELLE must be visible by default"
                );
                assert_layout_zero_overlap_and_zero_clipping(&drw, &case_lbl);

                // SVG / PDF / DXF parity: BOHRUNGSTABELLE + 6× Ø10.5 (TK Ø88) + ZERO false M12
                if !with_tables {
                    assert!(
                        drw.svg.contains("BOHRUNGSTABELLE"),
                        "{case_lbl}: SVG missing BOHRUNGSTABELLE"
                    );
                    assert!(
                        drw.svg.contains("Ø10.5"),
                        "{case_lbl}: SVG hole table missing Ø10.5"
                    );
                    assert!(
                        drw.svg.contains("6× Ø10.5 (TK Ø88)"),
                        "{case_lbl}: SVG missing grouped smooth bolt-circle callout"
                    );
                    assert_eq!(
                        drw.svg.matches("M12x").count()
                            + drw.svg.matches("M12×").count()
                            + drw.svg.matches(">M12<").count(),
                        0,
                        "{case_lbl}: SVG must contain 0 false M12 thread labels"
                    );

                    let pdf = String::from_utf8_lossy(&export_drawing_pdf(&drw)).into_owned();
                    assert!(
                        pdf.contains("BOHRUNGSTABELLE"),
                        "{case_lbl}: PDF missing table"
                    );
                    assert!(pdf.contains("D10.5"), "{case_lbl}: PDF missing D10.5");
                    assert!(
                        pdf.contains(r"6x D10.5 \(TK D88\)"),
                        "{case_lbl}: PDF missing grouped smooth bolt-circle callout"
                    );
                    assert_eq!(pdf.matches("M12").count(), 0, "{case_lbl}: PDF leaked M12");

                    let dxf = export_drawing_dxf(&drw);
                    assert!(
                        dxf.contains("BOHRUNGSTABELLE"),
                        "{case_lbl}: DXF missing table"
                    );
                    assert!(dxf.contains("%%c10.5"), "{case_lbl}: DXF missing %%c10.5");
                    assert!(
                        dxf.contains("6x %%c10.5 (TK %%c88)"),
                        "{case_lbl}: DXF missing grouped smooth bolt-circle callout"
                    );
                    assert_eq!(dxf.matches("M12").count(), 0, "{case_lbl}: DXF leaked M12");
                    assert!(
                        !dxf.contains("\n8\nTHREADS\n"),
                        "{case_lbl}: smooth flange DXF must NOT emit THREADS layer entities"
                    );
                }
            }
        }
    }
}

#[test]
fn c19c8_test2_authoritative_cosmetic_pattern_threads_roundtrip_ap242_and_drawing() {
    let mut doc = PartDocument::sample_hainbuch_flange_threaded("M12x1.5", false)
        .expect("build threaded DN110 flange");

    let lochkreis = doc
        .features
        .iter()
        .find(|f| matches!(f.kind, FeatureKind::CircularHolePattern { .. }))
        .expect("Lochkreis1 feature");
    let lochkreis_id = lochkreis.id;
    match &lochkreis.kind {
        FeatureKind::CircularHolePattern {
            hole_dia_mm,
            bolt_circle_dia_mm,
            count,
            ..
        } => {
            assert!((*hole_dia_mm - 10.5).abs() < 1e-6);
            assert!((*bolt_circle_dia_mm - 88.0).abs() < 1e-6);
            assert_eq!(*count, 6);
        }
        _ => unreachable!(),
    }
    assert_eq!(
        doc.circular_hole_pattern_thread(lochkreis_id),
        Some(&PatternThreadSpec {
            designation: "M12x1.5".into(),
            modeled_3d: false,
            left_hand: false,
        })
    );

    // Canonical content_hash reflects pattern_threads mutations and survives .hcad roundtrip
    let hash_threaded = doc.content_hash();
    let mut smooth_clone = doc.clone();
    assert!(smooth_clone.clear_circular_hole_pattern_thread(lochkreis_id));
    assert!(!smooth_clone.clear_circular_hole_pattern_thread(lochkreis_id));
    assert_ne!(
        hash_threaded,
        smooth_clone.content_hash(),
        "removing pattern_threads MUST change PartDocument::content_hash()"
    );

    // Incremental RebuildCache invalidates cleanly when attaching a thread to a cached smooth flange
    let mut cache = RebuildCache::default();
    let smooth_cached = smooth_clone.rebuild_incremental(&mut cache, 0.25);
    assert_eq!(smooth_cached.authoritative_threads().len(), 0);
    assert_eq!(smooth_cached.heuristic_thread_hints().len(), 6);
    smooth_clone
        .set_circular_hole_pattern_thread(lochkreis_id, "M12x1.5", false, false)
        .expect("re-attach M12x1.5");
    assert_eq!(smooth_clone.content_hash(), hash_threaded);
    let threaded_cached = smooth_clone.rebuild_incremental(&mut cache, 0.25);
    assert_eq!(
        threaded_cached.authoritative_threads().len(),
        6,
        "RebuildCache MUST invalidate and emit 6 authoritative threads after set_circular_hole_pattern_thread"
    );
    assert_eq!(threaded_cached.heuristic_thread_hints().len(), 0);

    // .hcad file roundtrip preserves pattern_threads and content_hash identically
    let hcad_path = unique_tmp_path("threaded_flange", "hcad");
    doc.save_to_file(&hcad_path).expect("save threaded .hcad");
    let loaded = PartDocument::load_from_file(&hcad_path).expect("reload threaded .hcad");
    let _ = std::fs::remove_file(&hcad_path);
    assert_eq!(loaded.pattern_threads, doc.pattern_threads);
    assert_eq!(loaded.content_hash(), hash_threaded);

    let out = loaded.rebuild(0.25);
    assert!(!out.has_errors(), "{:?}", out.diagnostics);
    let solid = out.solid.as_ref().expect("threaded flange solid");
    let auth = out.authoritative_threads();
    assert_eq!(
        auth.len(),
        6,
        "expected 6 authoritative M12x1.5 threads: {auth:?}"
    );
    assert_eq!(
        out.heuristic_thread_hints().len(),
        0,
        "threaded bolt circle MUST have 0 inferred_thread_hints"
    );
    for t in &auth {
        assert_eq!(t.designation, "M12x1.5");
        assert!(t.verified && t.is_authoritative && !t.inferred);
        assert_eq!(t.source, ThreadDetectionSource::ExplicitFeature);
        assert!(t.is_internal && !t.left_hand && !t.modeled_3d);
        assert!((t.nominal_dia_mm - 12.0).abs() < 1e-6);
        assert!((t.pitch_mm - 1.5).abs() < 1e-6);
        assert!(
            (t.length_mm - 18.0).abs() < 0.3,
            "expected local 18 mm flange wall length, got {}",
            t.length_mm
        );
    }

    // Default Drawing (SVG, PDF, DXF) + ZERO overlap/clipping on A4 & A3 (plain + GD&T/BOM)
    let (extra_gdt, extra_bom) = sample_gdt_and_bom();
    let mut step_drw: Option<DrawingOutput> = None;
    for sheet_size in [SheetSize::A4Landscape, SheetSize::A3Landscape] {
        for with_tables in [false, true] {
            let mut cfg = DrawingDocument::for_part(&loaded);
            assert!(cfg.show_hole_table);
            cfg.sheet_size = sheet_size;
            if with_tables {
                cfg.gdt_callouts = extra_gdt.clone();
                cfg.bom_items = extra_bom.clone();
            }
            let drw = generate_drawing(
                &loaded,
                solid,
                &out.mesh,
                &out.mass_props,
                out.mass_grams,
                &cfg,
            );
            let case_lbl = format!("threaded/{sheet_size:?}/tables={with_tables}");
            assert_eq!(drw.detected_threads.len(), 6, "{case_lbl}");
            assert!(drw.heuristic_thread_hints.is_empty(), "{case_lbl}");
            assert_eq!(
                drw.hole_table.len(),
                7,
                "{case_lbl}: hole_table={:#?}\ndetected_threads={:#?}",
                drw.hole_table,
                drw.detected_threads
            );
            let threaded_rows = drw
                .hole_table
                .iter()
                .filter(|h| h.thread_label.as_deref() == Some("M12x1.5"))
                .count();
            let smooth_rows = drw
                .hole_table
                .iter()
                .filter(|h| h.thread_label.is_none())
                .count();
            assert_eq!(threaded_rows, 6, "{case_lbl}: {:?}", drw.hole_table);
            assert_eq!(smooth_rows, 1, "{case_lbl}: {:?}", drw.hole_table);

            let bounds = compute_drawing_layout_bounds(&drw);
            assert!(bounds.hole_table.is_some(), "{case_lbl}");
            assert_layout_zero_overlap_and_zero_clipping(&drw, &case_lbl);

            // SVG parity: BOHRUNGSTABELLE with 6× M12x1.5 rows, 6× DIN ISO 6410-1 3/4 arcs,
            // and ONE crisp grouped callout `6× M12×1.5 (TK Ø88)`
            assert!(drw.svg.contains("BOHRUNGSTABELLE"), "{case_lbl}");
            assert_eq!(
                drw.svg.matches("M12x1.5 (Ø10.5)").count(),
                6,
                "{case_lbl}: expected 6 M12x1.5 rows in SVG BOHRUNGSTABELLE"
            );
            assert_eq!(
                drw.svg.matches(" 0 1 1 ").count(),
                6,
                "{case_lbl}: expected 6 DIN ISO 6410-1 270-deg thread arcs in SVG"
            );
            assert_eq!(
                drw.svg.matches(">6× M12×1.5 (TK Ø88)<").count(),
                1,
                "{case_lbl}: expected 1 crisp grouped thread callout in SVG"
            );

            // PDF parity
            let pdf = String::from_utf8_lossy(&export_drawing_pdf(&drw)).into_owned();
            assert!(pdf.contains("BOHRUNGSTABELLE"), "{case_lbl}");
            assert_eq!(
                pdf.matches(r"M12x1.5 \(D10.5\)").count(),
                6,
                "{case_lbl}: expected 6 M12x1.5 rows in PDF BOHRUNGSTABELLE"
            );
            assert_eq!(
                pdf.matches(r"(6x M12x1.5 \(TK D88\)) Tj").count(),
                1,
                "{case_lbl}: expected 1 crisp grouped thread callout in PDF"
            );

            // DXF parity: 6 ARC entities + 1 grouped TEXT entity on THREADS layer + 6 table rows
            let dxf = export_drawing_dxf(&drw);
            assert!(dxf.contains("BOHRUNGSTABELLE"), "{case_lbl}");
            assert_eq!(
                dxf.matches("M12x1.5 (%%c10.5)").count(),
                6,
                "{case_lbl}: expected 6 M12x1.5 rows in DXF BOHRUNGSTABELLE"
            );
            assert_eq!(
                dxf.matches("0\nARC\n8\nTHREADS\n").count(),
                6,
                "{case_lbl}: expected 6 DIN ISO 6410-1 ARC entities on THREADS layer"
            );
            assert_eq!(
                dxf.matches("0\nTEXT\n8\nTHREADS\n").count(),
                1,
                "{case_lbl}: expected 1 grouped TEXT entity on THREADS layer"
            );
            assert!(
                dxf.contains("6x M12x1.5 (TK %%c88)"),
                "{case_lbl}: DXF missing grouped thread callout text"
            );

            if sheet_size == SheetSize::A4Landscape && !with_tables {
                step_drw = Some(drw);
            }
        }
    }

    // STEP AP242 + PMI-JSON carries all 6 authoritative M12x1.5 threads
    let drw_ap242 = step_drw.expect("A4 drawing");
    let step_path = unique_tmp_path("threaded_flange_ap242", "step");
    export_step_ap242_with_pmi(solid, &drw_ap242, &step_path).expect("export STEP AP242");
    let step_str = std::fs::read_to_string(&step_path).expect("read step");
    let pmi_json_path = step_path.with_extension("pmi.json");
    let pmi_json_str = std::fs::read_to_string(&pmi_json_path).expect("read pmi json");
    let _ = std::fs::remove_file(&step_path);
    let _ = std::fs::remove_file(&pmi_json_path);

    assert_eq!(
        step_str.matches("THREAD: M12x1.5").count(),
        6,
        "STEP AP242 must carry 6 authoritative M12x1.5 THREAD comments"
    );
    let pmi_val: serde_json::Value = serde_json::from_str(&pmi_json_str).expect("parse pmi json");
    let threads_arr = pmi_val["threads"].as_array().expect("threads array");
    assert_eq!(threads_arr.len(), 6);
    for th in threads_arr {
        assert_eq!(th["designation"], "M12x1.5");
        assert_eq!(th["authoritative"], true);
    }
    assert_eq!(
        pmi_val["heuristic_thread_hints"]
            .as_array()
            .expect("heuristic hints array")
            .len(),
        0
    );

    // Feature deletion cleans up pattern_threads entry cleanly
    doc.delete_feature_checked(lochkreis_id)
        .expect("delete Lochkreis1");
    assert!(doc.pattern_threads.is_empty());
}

#[test]
fn c19c8_test3_modeled_3d_helical_pattern_threads_physics_and_drawing() {
    let mut doc = PartDocument::empty("C19C8_Modeled3D_BoltCircle_Flange");
    doc.material = MaterialKind::AlloySteel42CrMo4;
    let mut sk = Sketch2D::new();
    sk.add_circle(0.0, 0.0, 55.0, false);
    let sk_id = doc.push_feature(
        "SkizzeFlansch",
        FeatureKind::Sketch {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            plane_feature_id: None,
            sketch: sk,
        },
    );
    doc.push_feature(
        "FlanschPlatte10",
        FeatureKind::ExtrudeBoss {
            sketch_id: sk_id,
            depth_mm: 10.0,
            symmetric: false,
            reverse: false,
        },
    );
    let pat_id = doc.push_feature(
        "Lochkreis3xM12x15_3D",
        FeatureKind::CircularHolePattern {
            plane: PlaneRef::new(BasePlane::Top, 0.0),
            bolt_circle_dia_mm: 80.0,
            hole_dia_mm: 10.5,
            count: 3,
            start_angle_deg: 0.0,
            depth_mm: 10.0,
            through_all: true,
        },
    );

    // Smooth baseline solid volume before cutting 3D helical threads
    let smooth_out = doc.rebuild(0.25);
    assert!(!smooth_out.has_errors(), "{:?}", smooth_out.diagnostics);
    let smooth_vol = smooth_out.mass_props.volume_mm3;
    assert!(
        smooth_vol > 80_000.0,
        "unexpected smooth volume {smooth_vol}"
    );

    // Attach real 3D helical M12x1.5 threads to the CircularHolePattern
    doc.set_circular_hole_pattern_thread(pat_id, "M12x1.5", true, false)
        .expect("attach 3D helical M12x1.5");
    let out_3d = doc.rebuild(0.25);
    assert!(!out_3d.has_errors(), "{:?}", out_3d.diagnostics);
    let solid_3d = out_3d.solid.as_ref().expect("3D helical solid");
    let vol_3d = out_3d.mass_props.volume_mm3;

    // Physical volume check: cutting 3× internal ISO 60° helical M12x1.5 grooves removes material
    let removed_vol = smooth_vol - vol_3d;
    assert!(
        removed_vol > 20.0 && removed_vol < 2_500.0,
        "expected physically realistic helical thread cut volume removal (smooth={smooth_vol:.2}, 3d={vol_3d:.2}, delta={removed_vol:.2} mm³)"
    );

    let auth = out_3d.authoritative_threads();
    assert_eq!(auth.len(), 3, "expected 3 Modeled3DHelix threads: {auth:?}");
    assert_eq!(out_3d.heuristic_thread_hints().len(), 0);
    for t in &auth {
        assert_eq!(t.source, ThreadDetectionSource::Modeled3DHelix);
        assert_eq!(t.designation, "M12x1.5");
        assert!(t.modeled_3d && t.verified && t.is_authoritative && !t.inferred);
    }

    // Default drawing reflects 3× M12x1.5 in BOHRUNGSTABELLE + 3/4 arcs + grouped callout
    let cfg = DrawingDocument::for_part(&doc);
    assert!(cfg.show_hole_table);
    let drw = generate_drawing(
        &doc,
        solid_3d,
        &out_3d.mesh,
        &out_3d.mass_props,
        out_3d.mass_grams,
        &cfg,
    );
    assert_eq!(drw.detected_threads.len(), 3);
    assert!(drw
        .detected_threads
        .iter()
        .all(|t| t.source == ThreadDetectionSource::Modeled3DHelix));
    assert_eq!(
        drw.hole_table
            .iter()
            .filter(|h| h.thread_label.as_deref() == Some("M12x1.5"))
            .count(),
        3,
        "hole_table={:?}",
        drw.hole_table
    );
    assert!(drw.svg.contains("BOHRUNGSTABELLE"));
    assert!(drw.svg.contains("M12x1.5"));
    assert!(drw.svg.contains("3× M12×1.5 (TK Ø80)"));
    assert_layout_zero_overlap_and_zero_clipping(&drw, "modeled_3d_3xM12x1.5");
}

#[test]
fn c19c8_test4_negative_control_unknown_thread_designation_fails_closed() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let lochkreis_id = doc
        .features
        .iter()
        .find(|f| matches!(f.kind, FeatureKind::CircularHolePattern { .. }))
        .expect("Lochkreis1")
        .id;
    let non_pattern_id = doc
        .features
        .iter()
        .find(|f| matches!(f.kind, FeatureKind::ExtrudeBoss { .. }))
        .expect("ExtrudeBoss")
        .id;

    // 1. Unknown thread designation rejected fail-closed
    let err_unknown = doc.set_circular_hole_pattern_thread(lochkreis_id, "M999x99", false, false);
    assert!(err_unknown.is_err(), "M999x99 must be rejected");
    assert!(doc.pattern_threads.is_empty());

    // 2. Sample constructor rejects unknown thread designation fail-closed
    assert!(PartDocument::sample_hainbuch_flange_threaded("M999x99", false).is_err());

    // 3. Non-CircularHolePattern feature rejected fail-closed
    assert!(doc
        .set_circular_hole_pattern_thread(non_pattern_id, "M12x1.5", false, false)
        .is_err());
    assert!(doc.pattern_threads.is_empty());

    // 4. Tampered .hcad JSON containing unknown "M999x99" emits FeatureDiagnostic::error + 0 authoritative threads
    doc.set_circular_hole_pattern_thread(lochkreis_id, "M12x1.5", false, false)
        .expect("valid M12x1.5");
    let valid_json = doc.to_json_string_with_evidence(None).expect("serialize");
    let tampered_json = valid_json.replace("\"M12x1.5\"", "\"M999x99\"");
    assert!(tampered_json.contains("\"M999x99\""));

    let tampered = PartDocument::from_json_str(&tampered_json).expect("deserialize tampered JSON");
    let out = tampered.rebuild(0.25);
    assert!(
        out.has_errors(),
        "tampered M999x99 MUST produce error diagnostic"
    );
    assert!(
        out.diagnostics.iter().any(|d| d.severity == Severity::Error
            && d.code == DiagCode::InvalidParameter
            && d.feature_id == lochkreis_id
            && d.message.contains("M999x99")),
        "expected InvalidParameter error naming M999x99 on feature #{lochkreis_id}, got {:?}",
        out.diagnostics
    );
    assert_eq!(
        out.authoritative_threads().len(),
        0,
        "tampered unknown thread MUST emit 0 authoritative threads"
    );

    if let Some(ref solid) = out.solid {
        let cfg = DrawingDocument::for_part(&tampered);
        let drw = generate_drawing(
            &tampered,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        assert!(drw.detected_threads.is_empty());
        assert!(!drw.svg.contains("M999x99"));
        let pdf = String::from_utf8_lossy(&export_drawing_pdf(&drw)).into_owned();
        assert!(!pdf.contains("M999x99"));
        let dxf = export_drawing_dxf(&drw);
        assert!(!dxf.contains("M999x99"));
    }
}

#[test]
fn c19c8_test5_iges_export_loss_disclosure_reports_dropped_pattern_threads() {
    let smooth = PartDocument::sample_hainbuch_flange();
    let smooth_report = assess_neutral_export_loss(&smooth, CanonicalExportFormat::Iges);
    assert_eq!(smooth_report.dropped_thread_features_count, 0);

    let threaded =
        PartDocument::sample_hainbuch_flange_threaded("M12x1.5", false).expect("threaded flange");
    let out = threaded.rebuild(0.25);
    assert!(!out.has_errors(), "{:?}", out.diagnostics);
    let solid = out.solid.as_ref().expect("solid");

    let iges_path = unique_tmp_path("threaded_flange_loss", "iges");
    let (fmt, report) =
        export_part_cad_checked_with_report(&threaded, solid, "iges", &iges_path, None)
            .expect("export IGES with loss report");
    let _ = std::fs::remove_file(&iges_path);

    assert_eq!(fmt, CanonicalExportFormat::Iges);
    assert!(report.lossy_neutral_format);
    assert!(!report.preserves_threads_and_pmi);
    assert!(
        report.dropped_thread_features_count >= 1,
        "IGES export MUST honestly disclose dropped pattern threads: {report:?}"
    );
    assert!(
        report.warnings.iter().any(|w| w.contains("Gewinde")),
        "IGES loss report warnings should disclose dropped threads: {:?}",
        report.warnings
    );
}
