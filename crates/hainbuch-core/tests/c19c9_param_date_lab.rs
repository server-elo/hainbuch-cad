//! Cycle 19C9 (`v19.25.14-Kandidat`) Phase 1A — Independent Regression Lab:
//! - Live GUI Bug #1: Bound parameter direct-edit sync (`sync_direct_feature_edit`),
//!   live honest feature dimension names (`sync_feature_dimension_names`), and read-only
//!   `bound_parameter_for_field` badge query.
//! - Live GUI Bug #5: Local OS calendar date (`current_local_date_iso`) across
//!   `DrawingDocument::default()`, serde defaults, and SVG/PDF/DXF exporters, plus
//!   DN110 A3 (`1:1`) & A4 (7-row `BOHRUNGSTABELLE`) zero-overlap / zero-clipping verification.
//! - SSOT Version Bump (`19C9` / `v19.25.14-Kandidat`).

use hainbuch_core::drawing::{
    compute_drawing_layout_bounds, current_local_date_iso, current_utc_date_iso,
    export_drawing_dxf, export_drawing_pdf, generate_drawing, is_valid_iso_date, DrawingDocument,
    DrawingOutput, SheetSize,
};
use hainbuch_core::version;
use hainbuch_core::{FeatureKind, PartDocument};
use std::path::PathBuf;

/// Converts a validated `YYYY-MM-DD` ISO date into days since `1970-01-01` (Howard Hinnant algorithm)
/// so month/year rollovers (e.g. `2026-12-31` UTC vs `2027-01-01` CET) are verified exact to ±1 day.
fn iso_date_to_unix_days(iso: &str) -> i64 {
    let parts: Vec<i64> = iso
        .trim()
        .split('-')
        .map(|p| p.parse::<i64>().expect("valid numeric ISO date segment"))
        .collect();
    assert_eq!(parts.len(), 3, "expected YYYY-MM-DD, got {iso}");
    let (y0, m, d) = (parts[0], parts[1], parts[2]);
    let y = y0 - i64::from(m <= 2);
    let era = y.div_euclid(400);
    let yoe = (y - era * 400) as u64;
    let mp = if m > 2 { m - 3 } else { m + 9 } as u64;
    let doy = (153 * mp + 2) / 5 + (d as u64) - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + (doe as i64) - 719_468
}

fn assert_layout_zero_overlap_and_zero_clipping(drw: &DrawingOutput, label: &str) {
    let bounds = compute_drawing_layout_bounds(drw);
    let mut tables = vec![("title_block", bounds.title_block)];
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

#[test]
fn c19c9_bug1_bound_parameter_direct_edit_sync_and_live_feature_names() {
    let mut doc = PartDocument::sample_hainbuch_flange();
    let out_base = doc.rebuild(0.25);
    assert!(
        !out_base.has_errors(),
        "baseline rebuild errors: {:?}",
        out_base.diagnostics
    );
    let base_height = out_base.mass_props.bbox_max[1] - out_base.mass_props.bbox_min[1];
    let base_mass_g = out_base.mass_grams;
    assert!(
        (base_height - 46.0).abs() < 0.05,
        "expected baseline height 46.0 mm, got {base_height:.3}"
    );
    assert!(
        (base_mass_g - 1635.0).abs() < 40.0,
        "expected baseline mass ~1635 g, got {base_mass_g:.2} g"
    );

    let ext_id = doc
        .features
        .iter()
        .find(|f| f.name == "Austragen1 (Flansch 18 mm)")
        .expect("Austragen1 (Flansch 18 mm)")
        .id;
    let sk_base_id = doc
        .features
        .iter()
        .find(|f| f.name == "Skizze1 (Grundflansch Ø110)")
        .expect("Skizze1")
        .id;
    let sk_hub_id = doc
        .features
        .iter()
        .find(|f| f.name == "Skizze2 (Spannnabe Ø64)")
        .expect("Skizze2")
        .id;
    let sk_key_id = doc
        .features
        .iter()
        .find(|f| f.name == "Skizze3 (Mitnehmernut)")
        .expect("Skizze3")
        .id;
    let lochkreis_id = doc
        .features
        .iter()
        .find(|f| f.name.contains("Lochkreis1"))
        .expect("Lochkreis1")
        .id;
    let fillet_id = doc
        .features
        .iter()
        .find(|f| f.name == "Verrundung1 (R1,0 mm)")
        .expect("Verrundung1")
        .id;

    // Lightweight PropertyManager badge query
    assert_eq!(
        doc.bound_parameter_for_field(ext_id, "depth_mm"),
        Some("Flansch_H")
    );
    assert_eq!(
        doc.bound_parameter_for_field(fillet_id, "radius_mm"),
        Some("Verrundung_R")
    );
    assert_eq!(
        doc.bound_parameter_for_field(lochkreis_id, "bolt_circle_dia_mm"),
        Some("Lochkreis_D")
    );
    assert_eq!(doc.bound_parameter_for_field(ext_id, "reverse"), None);

    // 1. BEFORE-RED demonstration: mutating depth_mm directly WITHOUT sync_direct_feature_edit
    //    gets overwritten by `Flansch_H = 18` during rebuild (the exact Bug #1 failure mode).
    {
        let mut unsynced = doc.clone();
        if let Some(f) = unsynced.feature_mut(ext_id) {
            if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
                *depth_mm = 24.0;
            }
        }
        let out_stuck = unsynced.rebuild(0.25);
        let stuck_h = out_stuck.mass_props.bbox_max[1] - out_stuck.mass_props.bbox_min[1];
        assert!(
            (stuck_h - 46.0).abs() < 0.05,
            "without sync, binding must keep height stuck at 46 mm, got {stuck_h:.3}"
        );
        assert!(
            (out_stuck.mass_grams - base_mass_g).abs() < 1e-3,
            "without sync, mass stays stuck at {base_mass_g:.2} g"
        );
    }

    // 2. AFTER-GREEN: PropertyManager direct edit `18 -> 24` + `sync_direct_feature_edit`
    let prev_ext_kind = doc.feature(ext_id).expect("ext_base").kind.clone();
    if let Some(f) = doc.feature_mut(ext_id) {
        if let FeatureKind::ExtrudeBoss { depth_mm, .. } = &mut f.kind {
            *depth_mm = 24.0;
        }
    }
    let notices = doc.sync_direct_feature_edit(ext_id, &prev_ext_kind);
    assert!(
        notices
            .iter()
            .any(|n| n.contains("Flansch_H") && n.contains("24")),
        "expected German notice for Flansch_H -> 24, got {notices:?}"
    );
    assert_eq!(
        doc.parameters
            .iter()
            .find(|p| p.name == "Flansch_H")
            .map(|p| p.expr.as_str()),
        Some("24")
    );
    assert_eq!(
        doc.feature(ext_id).expect("ext_base").name,
        "Austragen1 (Flansch 24 mm)"
    );
    // Dependent sketch planes synced immediately (`Skizze2 = Flansch_H = 24`, `Skizze3 = 24+28-10 = 42`)
    match &doc.feature(sk_hub_id).expect("sk_hub").kind {
        FeatureKind::Sketch { plane, .. } => assert!((plane.offset_mm - 24.0).abs() < 1e-9),
        other => panic!("expected Sketch for Skizze2, got {other:?}"),
    }
    match &doc.feature(sk_key_id).expect("sk_key").kind {
        FeatureKind::Sketch { plane, .. } => assert!((plane.offset_mm - 42.0).abs() < 1e-9),
        other => panic!("expected Sketch for Skizze3, got {other:?}"),
    }

    let out_24 = doc.rebuild(0.25);
    assert!(
        !out_24.has_errors(),
        "24 mm rebuild errors: {:?}",
        out_24.diagnostics
    );
    let h_24 = out_24.mass_props.bbox_max[1] - out_24.mass_props.bbox_min[1];
    assert!(
        (h_24 - 52.0).abs() < 0.05,
        "rebuilt solid height must increase +6.0 mm (46 -> 52 mm), got {h_24:.3}"
    );
    // Analytical delta volume for +6 mm flange cylinder minus Ø34 bore and 6× Ø10.5 bolt holes:
    // DeltaV = pi * (55^2 - 17^2 - 6 * 5.25^2) * 6 ≈ 48,455.6 mm^3; DeltaM ≈ 380.4 g (42CrMo4 7.85 g/cm^3)
    let expected_dv =
        std::f64::consts::PI * (55.0_f64.powi(2) - 17.0_f64.powi(2) - 6.0 * 5.25_f64.powi(2)) * 6.0;
    let expected_dm_g = expected_dv * 0.00785;
    let actual_dv = out_24.mass_props.volume_mm3 - out_base.mass_props.volume_mm3;
    let actual_dm_g = out_24.mass_grams - base_mass_g;
    assert!(
        (actual_dv - expected_dv).abs() / expected_dv < 0.015,
        "expected analytical DeltaV ≈ {expected_dv:.1} mm^3, got {actual_dv:.1} mm^3"
    );
    assert!(
        (actual_dm_g - expected_dm_g).abs() < 6.0 && out_24.mass_grams > base_mass_g + 350.0,
        "expected DeltaM ≈ {expected_dm_g:.1} g (mass ~{:.1} g), got DeltaM={actual_dm_g:.1} g (mass={:.1} g)",
        base_mass_g + expected_dm_g,
        out_24.mass_grams
    );

    // 3. Direct edit of Fillet radius (`1.0 -> 2.0 -> 1.2`) preserves German decimal comma (`R2,0 mm` / `R1,2 mm`)
    let prev_fillet = doc.feature(fillet_id).expect("fillet").kind.clone();
    if let Some(f) = doc.feature_mut(fillet_id) {
        if let FeatureKind::Fillet { radius_mm, .. } = &mut f.kind {
            *radius_mm = 2.0;
        }
    }
    let _ = doc.sync_direct_feature_edit(fillet_id, &prev_fillet);
    assert_eq!(
        doc.parameters
            .iter()
            .find(|p| p.name == "Verrundung_R")
            .map(|p| p.expr.as_str()),
        Some("2")
    );
    assert_eq!(
        doc.feature(fillet_id).expect("fillet").name,
        "Verrundung1 (R2,0 mm)"
    );
    // Set to a physically buildable radius (<= 1.495 mm on DN110 keyway edges) before subsequent 3D rebuild
    let prev_fillet2 = doc.feature(fillet_id).expect("fillet").kind.clone();
    if let Some(f) = doc.feature_mut(fillet_id) {
        if let FeatureKind::Fillet { radius_mm, .. } = &mut f.kind {
            *radius_mm = 1.2;
        }
    }
    let _ = doc.sync_direct_feature_edit(fillet_id, &prev_fillet2);
    assert_eq!(
        doc.parameters
            .iter()
            .find(|p| p.name == "Verrundung_R")
            .map(|p| p.expr.as_str()),
        Some("1.2")
    );
    assert_eq!(
        doc.feature(fillet_id).expect("fillet").name,
        "Verrundung1 (R1,2 mm)"
    );

    // 4. Case A with derived formula parameter (`Lochkreis_D = "Flansch_D * 0.8"` -> direct edit `92.0`)
    let prev_lk = doc.feature(lochkreis_id).expect("lochkreis").kind.clone();
    if let Some(f) = doc.feature_mut(lochkreis_id) {
        if let FeatureKind::CircularHolePattern {
            bolt_circle_dia_mm, ..
        } = &mut f.kind
        {
            *bolt_circle_dia_mm = 92.0;
        }
    }
    let lk_notices = doc.sync_direct_feature_edit(lochkreis_id, &prev_lk);
    assert!(
        lk_notices.iter().any(|n| {
            n.contains("Lochkreis_D") && n.contains("92") && n.contains("Flansch_D * 0.8")
        }),
        "expected formula-override notice for Lochkreis_D, got {lk_notices:?}"
    );
    assert_eq!(
        doc.parameters
            .iter()
            .find(|p| p.name == "Lochkreis_D")
            .map(|p| p.expr.as_str()),
        Some("92")
    );
    assert_eq!(
        doc.feature(lochkreis_id).expect("lochkreis").name,
        "Lochkreis1 (6× M10, TK Ø92)"
    );

    // 5. Case B with inline formula binding on a feature (`circle_radius:1 = "Flansch_D * 0.5"`)
    let prev_sk_base = doc.feature(sk_base_id).expect("sk_base").kind.clone();
    let circle_binding_field = doc
        .parameter_bindings
        .iter()
        .find(|b| b.feature_id == sk_base_id && b.field.starts_with("circle_radius:"))
        .expect("Skizze1 circle_radius binding")
        .field
        .clone();
    if let Some(f) = doc.feature_mut(sk_base_id) {
        if let FeatureKind::Sketch { sketch, .. } = &mut f.kind {
            for ent in &mut sketch.entities {
                if let hainbuch_sketch::SketchEntity::Circle { radius, .. } = ent {
                    *radius = 60.0;
                }
            }
        }
    }
    let sk_notices = doc.sync_direct_feature_edit(sk_base_id, &prev_sk_base);
    assert!(
        sk_notices
            .iter()
            .any(|n| n.contains(&circle_binding_field) && n.contains("Flansch_D * 0.5")),
        "expected inline-binding detach notice, got {sk_notices:?}"
    );
    assert_eq!(
        doc.bound_parameter_for_field(sk_base_id, &circle_binding_field),
        None,
        "inline formula binding must be removed after direct edit"
    );
    assert_eq!(
        doc.bound_parameter_for_field(ext_id, "depth_mm"),
        Some("Flansch_H"),
        "other bindings must remain intact"
    );
    assert_eq!(
        doc.feature(sk_base_id).expect("sk_base").name,
        "Skizze1 (Grundflansch Ø120)"
    );
    let out_od120 = doc.rebuild(0.25);
    assert!(
        !out_od120.has_errors(),
        "OD120 rebuild errors: {:?}",
        out_od120.diagnostics
    );
    let od120 = out_od120.mass_props.bbox_max[0] - out_od120.mass_props.bbox_min[0];
    assert!(
        (od120 - 120.0).abs() < 0.2,
        "direct radius edit to 60 mm must grow OD to 120 mm, got {od120:.3}"
    );

    // 6. Custom feature names without numeric dimension tokens MUST NOT be mutated
    let hub_id = doc
        .features
        .iter()
        .find(|f| f.name == "Austragen2 (Spannnabe)")
        .expect("Austragen2")
        .id;
    doc.sync_feature_dimension_names();
    assert_eq!(
        doc.feature(hub_id).expect("hub").name,
        "Austragen2 (Spannnabe)"
    );

    // 7. Parameters tab (`set_parameter`) forward & revert round-trip on a fresh flange
    let mut doc_p = PartDocument::sample_hainbuch_flange();
    let out_p18 = doc_p.rebuild(0.25);
    assert_eq!(
        doc_p.feature(ext_id).expect("ext").name,
        "Austragen1 (Flansch 18 mm)"
    );

    doc_p.set_parameter("Flansch_H", "24", "mm", "Flanschhoehe");
    assert_eq!(
        doc_p.feature(ext_id).expect("ext").name,
        "Austragen1 (Flansch 24 mm)"
    );
    match &doc_p.feature(ext_id).expect("ext").kind {
        FeatureKind::ExtrudeBoss { depth_mm, .. } => assert!((*depth_mm - 24.0).abs() < 1e-9),
        other => panic!("expected ExtrudeBoss, got {other:?}"),
    }
    let out_p24 = doc_p.rebuild(0.25);
    assert!(!out_p24.has_errors());
    assert!(
        ((out_p24.mass_grams - out_p18.mass_grams) - expected_dm_g).abs() < 6.0,
        "set_parameter(24) mass delta mismatch: got {:.1} g, expected ~{expected_dm_g:.1} g",
        out_p24.mass_grams - out_p18.mass_grams
    );

    doc_p.set_parameter("Flansch_H", "18", "mm", "Flanschhoehe");
    assert_eq!(
        doc_p.feature(ext_id).expect("ext").name,
        "Austragen1 (Flansch 18 mm)"
    );
    let out_p18_back = doc_p.rebuild(0.25);
    assert!(!out_p18_back.has_errors());
    assert!(
        (out_p18_back.mass_grams - out_p18.mass_grams).abs() < 0.5,
        "reverting Flansch_H to 18 must restore exact baseline mass: {:.2} vs {:.2}",
        out_p18_back.mass_grams,
        out_p18.mass_grams
    );
}

#[test]
fn c19c9_bug5_local_calendar_date_and_dn110_a3_a4_hole_table_layout() {
    let local_date = current_local_date_iso();
    let utc_date = current_utc_date_iso();

    assert!(
        is_valid_iso_date(&local_date),
        "current_local_date_iso() must return valid YYYY-MM-DD, got '{local_date}'"
    );
    assert!(
        is_valid_iso_date(&utc_date),
        "current_utc_date_iso() must return valid YYYY-MM-DD, got '{utc_date}'"
    );
    assert_ne!(local_date, "2026-12-15");

    let day_diff = (iso_date_to_unix_days(&local_date) - iso_date_to_unix_days(&utc_date)).abs();
    assert!(
        day_diff <= 1,
        "local date '{local_date}' must be within ±1 calendar day of UTC date '{utc_date}' (diff={day_diff})"
    );

    // DrawingDocument default & serde default MUST use local date
    let def_cfg = DrawingDocument::default();
    assert_eq!(def_cfg.date_iso, local_date);

    let minimal_json = r#"{"schema_version":1,"title":"Test"}"#;
    let from_minimal =
        DrawingDocument::from_json_str(minimal_json).expect("deserialize minimal drawing");
    assert_eq!(from_minimal.date_iso, local_date);

    // Existing saved date MUST remain verbatim
    let saved_json = r#"{"schema_version":1,"title":"Saved","date_iso":"2025-07-04"}"#;
    let from_saved = DrawingDocument::from_json_str(saved_json).expect("deserialize saved drawing");
    assert_eq!(from_saved.date_iso, "2025-07-04");

    // DN110 A3 (1:1) & A4 (7-row hole table) zero-overlap & zero-clipping + exporter date fallback
    let dn110_path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples/spannflansch_dn110.hcad");
    let doc = PartDocument::load_from_file(&dn110_path).expect("load DN110");
    let out = doc.rebuild(0.25);
    assert!(!out.has_errors(), "DN110 errors: {:?}", out.diagnostics);
    let solid = out.solid.as_ref().expect("DN110 solid");

    for (sheet_size, min_scale, expect_label) in [
        (SheetSize::A3Landscape, 1.0, Some("1:1")),
        (SheetSize::A4Landscape, 0.5, None),
    ] {
        let mut cfg = DrawingDocument::for_part(&doc);
        assert_eq!(cfg.date_iso, local_date);
        cfg.sheet_size = sheet_size;
        cfg.show_hole_table = true;

        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        assert!(
            drw.scale >= min_scale,
            "{sheet_size:?}: expected scale >= {min_scale}, got {} ({})",
            drw.scale,
            drw.scale_label
        );
        if let Some(lbl) = expect_label {
            assert_eq!(
                drw.scale_label, lbl,
                "{sheet_size:?}: DN110 with hole table must render at {lbl}"
            );
        }
        assert!(
            drw.hole_table.len() >= 7,
            "{sheet_size:?}: expected >= 7 holes in BOHRUNGSTABELLE, got {}",
            drw.hole_table.len()
        );
        assert!(
            drw.svg.contains("BOHRUNGSTABELLE"),
            "{sheet_size:?}: SVG must include BOHRUNGSTABELLE"
        );
        assert!(
            drw.svg.contains(&local_date),
            "{sheet_size:?}: SVG title block must display local date '{local_date}'"
        );
        assert_layout_zero_overlap_and_zero_clipping(&drw, &format!("DN110_{sheet_size:?}"));
    }

    // Empty `date_iso` fallback across SVG, PDF, and DXF exporters MUST emit `current_local_date_iso()`
    let mut empty_date_cfg = DrawingDocument::for_part(&doc);
    empty_date_cfg.sheet_size = SheetSize::A3Landscape;
    empty_date_cfg.date_iso = "   ".to_string();
    let drw_empty = generate_drawing(
        &doc,
        solid,
        &out.mesh,
        &out.mass_props,
        out.mass_grams,
        &empty_date_cfg,
    );
    assert!(
        drw_empty.svg.contains(&local_date),
        "SVG empty-date fallback must emit local date '{local_date}'"
    );

    let pdf_bytes = export_drawing_pdf(&drw_empty);
    let pdf_text = String::from_utf8_lossy(&pdf_bytes);
    assert!(
        pdf_text.contains(&local_date),
        "PDF empty-date fallback must emit local date '{local_date}'"
    );

    let dxf_text = export_drawing_dxf(&drw_empty);
    assert!(
        dxf_text.contains(&local_date),
        "DXF empty-date fallback must emit local date '{local_date}'"
    );
}

#[test]
fn c19c9_ssot_version_metadata_bump() {
    assert_eq!(version::CARGO_VERSION, "19.4.0");
    assert_eq!(version::CYCLE_TAG, "19C10");
    assert_eq!(version::CANDIDATE_VERSION, "v19.25.15-Kandidat");
    assert_eq!(version::display_version_short(), "19.4.0 (19C10)");
    assert_eq!(
        version::display_version_long(),
        "19.4.0 (Zyklus 19C10 / v19.25.15-Kandidat)"
    );
}
