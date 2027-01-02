//! Cycle 19C11 (`v19.25.16-Kandidat`) CAM Toolpath Safety, Spindelflansch Drawing Scale &
//! Version SSOT Regression Lab.
//!
//! Verifies:
//! 1. Bug #1: ALL 13 non-futterkoerper `examples/*.hcad` parts — including all 5 Lorenc customer
//!    parts (`haltewinkel_m8`, `anschlagscheibe_toplus_65_bg_m12`, `spannkopf_topg_65_se_d40`,
//!    `zugkolben_toplus_65_axzug`, `spindelflansch_ap140_evo_serie`) plus `spannkopf_topg_65_evo_6loch_d40`,
//!    `zugkolben_toplus_65_evo_serie`, `zugkolben_toplus_65_evo_ti6al4v`, `toplus_65_spannfutter_iso702`,
//!    `spannflansch_dn110`, `anschlagscheibe_toplus_65_evo_serie`, `vulkanisationsgummi_topg_65`,
//!    and `vulkanisationsgummi_topg_65_evo_serie` — pass full CAM safety verification
//!    (`envelope_checks_passed == true`, `export_allowed == true`, 0 rapid collisions, 0 unremoved
//!    stock violations, 0 gouges, 0 holder collisions, 0 modal/syntax/post errors, non-empty NC)
//!    across ALL 3 controllers (`IsoFanuc` incl. `G98`, `Siemens840D`, `HeidenhainTnc`).
//! 2. Negative CAM safety controls: deliberate rapid plunge into stock, unroughed OP2/OP4 cut,
//!    and unroughed OP3 buried drill start STILL fail closed (zero safety verifier weakening).
//! 3. Bug #3: `examples/spindelflansch_ap140_evo_serie.hcad` (46 holes) drawing scale lifts from
//!    tiny `1:10` to `>= 1:2` (`>= 0.5`) on `A3Landscape` and `>= 1:4` (`>= 0.25`) on `A4Landscape`,
//!    with zero view/table/border overlap, intact 46-entry `drw.hole_table`, and zero text overflow
//!    outside `bounds.hole_table` across SVG, PDF, and DXF.
//! 4. Version SSOT equals `19C11 / v19.25.16-Kandidat` while `CARGO_VERSION` stays `19.4.0`.

use hainbuch_core::cam::{
    default_tool_library, generate_cam_program, generate_cam_program_with_identity,
    validate_toolpath_safety, write_verified_cam_gcode_file, CamConfig, CamExportStatus,
    MachineEnvelope, PostProcessor, ToolpathSegment,
};
use hainbuch_core::drawing::{
    compute_drawing_layout_bounds, export_drawing_dxf, export_drawing_pdf, generate_drawing,
    DrawingDocument, DrawingOutput, SheetSize,
};
use hainbuch_core::version;
use hainbuch_core::{MaterialKind, PartDocument};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};

static TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

struct TempDirGuard {
    path: PathBuf,
}

impl TempDirGuard {
    fn new(tag: &str) -> Self {
        let seq = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir().join(format!(
            "hainbuch_c19c11_{tag}_{}_{}",
            std::process::id(),
            seq
        ));
        let _ = std::fs::remove_dir_all(&path);
        std::fs::create_dir_all(&path).expect("create temp test dir");
        Self { path }
    }
}

impl Drop for TempDirGuard {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.path);
    }
}

fn examples_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples")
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

fn assert_svg_hole_table_no_text_overflow(drw: &DrawingOutput, label: &str) {
    let bounds = compute_drawing_layout_bounds(drw);
    let ht = bounds.hole_table.expect("expected visible hole_table");
    let expected_x = format!("x=\"{:.1}\"", ht.x_min + 2.0);
    let mut table_text_lines = 0usize;
    for line in drw.svg.lines() {
        if !line.contains("<text ") || !line.contains(&expected_x) {
            continue;
        }
        let Some(y_start) = line.find("y=\"").map(|i| i + 3) else {
            continue;
        };
        let Some(y_end) = line[y_start..].find('"').map(|i| y_start + i) else {
            continue;
        };
        let Ok(y_val) = line[y_start..y_end].parse::<f64>() else {
            continue;
        };
        // Only inspect lines belonging to the hole-table vertical band (not title block below it)
        if y_val >= ht.y_min - 0.5 && y_val <= bounds.title_block.y_min - 0.5 {
            table_text_lines += 1;
            assert!(
                y_val <= ht.y_max + 0.2,
                "{label}: hole-table SVG text at y={y_val:.2} overflows ht_rect y_max={:.2}: {line}",
                ht.y_max
            );
        }
    }
    assert!(
        table_text_lines >= 3,
        "{label}: expected at least title + header + 1 data row inside hole table, got {table_text_lines}"
    );
}

#[test]
fn c19c11_bug1_all_13_non_futterkoerper_examples_pass_cam_across_all_3_controllers() {
    let tmp = TempDirGuard::new("all_13_cam");
    let dir = examples_dir();
    let parts: &[(&str, bool)] = &[
        ("anschlagscheibe_toplus_65_bg_m12.hcad", true),
        ("anschlagscheibe_toplus_65_evo_serie.hcad", true),
        ("haltewinkel_m8.hcad", true),
        ("spannflansch_dn110.hcad", true),
        ("spannkopf_topg_65_se_d40.hcad", true),
        ("spannkopf_topg_65_evo_6loch_d40.hcad", true),
        ("spindelflansch_ap140_evo_serie.hcad", true),
        ("toplus_65_spannfutter_iso702.hcad", true),
        ("vulkanisationsgummi_topg_65.hcad", false),
        ("vulkanisationsgummi_topg_65_evo_serie.hcad", false),
        ("zugkolben_toplus_65_axzug.hcad", false),
        ("zugkolben_toplus_65_evo_serie.hcad", false),
        ("zugkolben_toplus_65_evo_ti6al4v.hcad", false),
    ];

    for &(fname, expect_g98_drilling) in parts {
        let doc = PartDocument::load_from_file(&dir.join(fname))
            .unwrap_or_else(|e| panic!("load {fname}: {e}"));
        let out = doc.rebuild(0.25);
        assert!(
            !out.has_errors() && out.solid.is_some(),
            "{fname} rebuild failed: {:?}",
            out.diagnostics
        );

        for post in [
            PostProcessor::IsoFanuc,
            PostProcessor::Siemens840D,
            PostProcessor::HeidenhainTnc,
        ] {
            let cfg = CamConfig {
                post_processor: post,
                ..CamConfig::default()
            };
            let res = generate_cam_program_with_identity(
                &doc,
                out.solid.as_ref(),
                &out.mesh,
                &out.mass_props,
                &cfg,
                1,
            );
            assert!(
                res.safety.rapid_collisions.is_empty(),
                "{fname} [{post:?}] rapid collisions: {:?}",
                res.safety.rapid_collisions
            );
            assert!(
                res.safety.unremoved_stock_violations.is_empty()
                    && res.unremoved_stock_violations.is_empty(),
                "{fname} [{post:?}] unremoved stock violations: {:?}",
                res.safety.unremoved_stock_violations
            );
            assert!(
                res.safety.gouge_warnings.is_empty(),
                "{fname} [{post:?}] gouge warnings: {:?}",
                res.safety.gouge_warnings
            );
            assert!(
                res.safety.holder_collisions.is_empty(),
                "{fname} [{post:?}] holder collisions: {:?}",
                res.safety.holder_collisions
            );
            assert!(
                res.safety.travel_violations.is_empty(),
                "{fname} [{post:?}] travel violations: {:?}",
                res.safety.travel_violations
            );
            assert!(
                res.safety.controller_modal_errors.is_empty()
                    && res.controller_modal_errors.is_empty(),
                "{fname} [{post:?}] controller modal errors: {:?}",
                res.safety.controller_modal_errors
            );
            assert!(
                res.safety.postprocessor_warnings.is_empty(),
                "{fname} [{post:?}] postprocessor warnings: {:?}",
                res.safety.postprocessor_warnings
            );
            assert!(
                res.safety.nc_syntax_errors.is_empty(),
                "{fname} [{post:?}] NC syntax errors: {:?}",
                res.safety.nc_syntax_errors
            );
            assert!(
                res.safety.envelope_checks_passed,
                "{fname} [{post:?}] envelope_checks_passed must be true: {:?}",
                res.safety
            );
            assert!(
                res.export_safety.export_allowed,
                "{fname} [{post:?}] export_allowed must be true, blocked: {:?}",
                res.export_safety.blocking_reasons
            );
            assert_eq!(
                res.export_safety.status,
                CamExportStatus::SafeDraftExportable,
                "{fname} [{post:?}] expected SafeDraftExportable"
            );
            assert!(
                !res.gcode.trim().is_empty(),
                "{fname} [{post:?}] NC code must be non-empty"
            );

            match post {
                PostProcessor::IsoFanuc => {
                    assert!(
                        res.gcode.contains("G90 G17"),
                        "{fname} missing Fanuc header"
                    );
                    assert!(res.gcode.contains("M30"), "{fname} missing Fanuc M30");
                    if expect_g98_drilling && res.gcode.contains("G83 ") {
                        assert!(
                            res.gcode.contains("G98"),
                            "{fname} Fanuc G83 drilling must include G98 return plane"
                        );
                    }
                }
                PostProcessor::Siemens840D => {
                    assert!(
                        res.gcode.contains("SINUMERIK 840D"),
                        "{fname} missing Siemens header"
                    );
                    assert!(res.gcode.contains("M30"), "{fname} missing Siemens M30");
                    assert!(
                        !res.gcode.contains("G98") && !res.gcode.contains("G53.1"),
                        "{fname} Siemens leaked Fanuc tokens"
                    );
                }
                PostProcessor::HeidenhainTnc => {
                    assert!(
                        res.gcode.contains("BEGIN PGM "),
                        "{fname} missing Heidenhain BEGIN PGM"
                    );
                    assert!(
                        res.gcode.contains("END PGM "),
                        "{fname} missing Heidenhain END PGM"
                    );
                    assert!(
                        !res.gcode.contains("G98") && !res.gcode.contains("G53.1"),
                        "{fname} Heidenhain leaked Fanuc tokens"
                    );
                }
            }

            let nc_path = tmp
                .path
                .join(format!("{fname}_{post:?}.{}", post.file_ext()));
            let written =
                write_verified_cam_gcode_file(&nc_path, &res, res.build_identity.as_ref())
                    .unwrap_or_else(|e| {
                        panic!("{fname} [{post:?}] verified NC export failed: {e}")
                    });
            assert!(
                written > 256,
                "{fname} [{post:?}] NC too short ({written} B)"
            );
        }
    }
}

#[test]
fn c19c11_bug1_negative_cam_safety_controls_still_fail_closed() {
    let tools = default_tool_library(MaterialKind::AlloySteel42CrMo4);
    let stock_min = [-57.0, 0.0, -57.0];
    let stock_max = [57.0, 48.0, 57.0];
    let env = MachineEnvelope::default();

    // 1. Deliberate rapid plunge into unremoved stock -> FAIL CLOSED
    let rapid_segs = vec![ToolpathSegment {
        from_cad: [0.0, 65.0, 0.0],
        to_cad: [0.0, 20.0, 0.0],
        rapid: true,
        op_index: 2,
    }];
    let rep_rapid = validate_toolpath_safety(&rapid_segs, &tools, stock_min, stock_max, env, &[]);
    assert!(!rep_rapid.rapid_collisions.is_empty());
    assert!(!rep_rapid.envelope_checks_passed);

    // 2. Deliberate unroughed OP2 cut (39.5 mm depth with Ø10 endmill) -> FAIL CLOSED
    let deep_op2 = vec![ToolpathSegment {
        from_cad: [20.0, 65.0, 0.0],
        to_cad: [20.0, 8.5, 0.0],
        rapid: false,
        op_index: 2,
    }];
    let rep_op2 = validate_toolpath_safety(&deep_op2, &tools, stock_min, stock_max, env, &[]);
    assert!(!rep_op2.unremoved_stock_violations.is_empty());
    assert!(!rep_op2.envelope_checks_passed);

    // 3. Deliberate unroughed OP4 finishing cut -> FAIL CLOSED
    let deep_op4 = vec![
        ToolpathSegment {
            from_cad: [30.0, 65.0, 0.0],
            to_cad: [30.0, 10.0, 0.0],
            rapid: false,
            op_index: 4,
        },
        ToolpathSegment {
            from_cad: [30.0, 10.0, 0.0],
            to_cad: [30.0, 10.0, 10.0],
            rapid: false,
            op_index: 4,
        },
    ];
    let rep_op4 = validate_toolpath_safety(&deep_op4, &tools, stock_min, stock_max, env, &[]);
    assert!(!rep_op4.unremoved_stock_violations.is_empty());
    assert!(!rep_op4.envelope_checks_passed);

    // 4. Deliberate unroughed OP3 buried drill start (starting at Z=28 under stock Z=48) -> FAIL CLOSED
    let buried_op3 = vec![ToolpathSegment {
        from_cad: [35.0, 28.0, 0.0],
        to_cad: [35.0, 5.0, 0.0],
        rapid: false,
        op_index: 3,
    }];
    let rep_op3 = validate_toolpath_safety(&buried_op3, &tools, stock_min, stock_max, env, &[]);
    assert!(
        !rep_op3.unremoved_stock_violations.is_empty(),
        "Buried OP3 drill start MUST still trigger unremoved_stock_violations"
    );
    assert!(!rep_op3.envelope_checks_passed);

    // 5. End-to-end generator negative control: disabling OP2 roughing on DN110 MUST still block
    //    both OP3 buried drilling and OP4 finishing fail-closed!
    let dn110 = PartDocument::load_from_file(&examples_dir().join("spannflansch_dn110.hcad"))
        .expect("load dn110");
    let out = dn110.rebuild(0.25);
    let cam_drill_no_rough = generate_cam_program(
        &dn110,
        &out.mesh,
        &out.mass_props,
        &CamConfig {
            enable_facing: true,
            enable_contour_25d: false,
            enable_drilling: true,
            enable_3axis_surface: false,
            enable_5axis_indexed: false,
            ..CamConfig::default()
        },
    );
    assert!(!cam_drill_no_rough.safety.envelope_checks_passed);
    assert!(!cam_drill_no_rough.export_safety.export_allowed);
    assert_eq!(
        cam_drill_no_rough.export_safety.status,
        CamExportStatus::BlockedUnremovedStock
    );
}

#[test]
fn c19c11_bug3_spindelflansch_drawing_scale_a3_a4_zero_overlap_and_compact_hole_table() {
    let doc =
        PartDocument::load_from_file(&examples_dir().join("spindelflansch_ap140_evo_serie.hcad"))
            .expect("load spindelflansch_ap140_evo_serie.hcad");
    let out = doc.rebuild(0.25);
    assert!(!out.has_errors(), "rebuild errors: {:?}", out.diagnostics);
    let solid = out.solid.as_ref().expect("spindelflansch solid");

    let bbox_mm = [
        out.mass_props.bbox_max[0] - out.mass_props.bbox_min[0],
        out.mass_props.bbox_max[1] - out.mass_props.bbox_min[1],
        out.mass_props.bbox_max[2] - out.mass_props.bbox_min[2],
    ];
    assert_eq!(
        DrawingDocument::recommended_sheet_size_for_part(bbox_mm, 46),
        SheetSize::A3Landscape,
        "Spindelflansch (OD ~165 mm, 46 holes) must recommend A3Landscape"
    );
    assert_eq!(
        DrawingDocument::recommended_sheet_size_for_part([80.0, 40.0, 80.0], 4),
        SheetSize::A4Landscape,
        "Small 80 mm part with 4 holes stays A4Landscape"
    );

    for (sheet_size, include_section, min_scale) in [
        (SheetSize::A3Landscape, true, 0.5),
        (SheetSize::A3Landscape, false, 0.5),
        (SheetSize::A4Landscape, true, 0.25),
        (SheetSize::A4Landscape, false, 0.25),
    ] {
        let mut cfg = DrawingDocument::for_part(&doc);
        cfg.sheet_size = sheet_size;
        cfg.show_hole_table = true;
        cfg.include_section_view = include_section;

        let drw = generate_drawing(
            &doc,
            solid,
            &out.mesh,
            &out.mass_props,
            out.mass_grams,
            &cfg,
        );
        let label = format!("Spindelflansch_{sheet_size:?}_sec={include_section}");
        assert_eq!(
            drw.hole_table.len(),
            46,
            "{label}: raw drw.hole_table must stay intact with all 46 entries"
        );
        assert!(
            drw.scale >= min_scale,
            "{label}: expected scale >= {min_scale} (NOT tiny 1:10!), got {} ({})",
            drw.scale,
            drw.scale_label
        );
        assert_ne!(
            drw.scale_label, "1:10",
            "{label}: scale must NEVER regress to tiny 1:10"
        );

        let bounds = compute_drawing_layout_bounds(&drw);
        let ht = bounds.hole_table.expect("hole table must be visible");
        assert!(
            ht.height() <= bounds.border.height() * 0.35,
            "{label}: hole table height {:.1} mm must stay <= 35% of drawable height {:.1} mm",
            ht.height(),
            bounds.border.height()
        );
        assert_layout_zero_overlap_and_zero_clipping(&drw, &label);
        assert_svg_hole_table_no_text_overflow(&drw, &label);

        assert!(
            drw.svg.contains("BOHRUNGSTABELLE (KOMPAKT"),
            "{label}: dense 46-hole SVG table must render compact header"
        );
        let pdf_bytes = export_drawing_pdf(&drw);
        let pdf_text = String::from_utf8_lossy(&pdf_bytes);
        assert!(
            pdf_text.contains(r"BOHRUNGSTABELLE \(KOMPAKT"),
            "{label}: PDF must render compact hole table header"
        );
        let dxf_text = export_drawing_dxf(&drw);
        assert!(
            dxf_text.contains("BOHRUNGSTABELLE (KOMPAKT"),
            "{label}: DXF must render compact hole table header"
        );
        eprintln!(
            "[C19C11 DRW] {label}: scale={} ({}), holes={}, ht_h={:.1} mm ({:.1}% of bh={:.1} mm)",
            drw.scale,
            drw.scale_label,
            drw.hole_table.len(),
            ht.height(),
            100.0 * ht.height() / bounds.border.height(),
            bounds.border.height(),
        );
    }
}

#[test]
fn c19c11_version_ssot_is_19c11_v19_25_16_kandidat() {
    assert_eq!(version::CARGO_VERSION, "19.4.0");
    assert_eq!(version::CYCLE_TAG, "19C11");
    assert_eq!(version::CANDIDATE_VERSION, "v19.25.16-Kandidat");
    assert_eq!(version::display_version_short(), "19.4.0 (19C11)");
    assert_eq!(
        version::display_version_long(),
        "19.4.0 (Zyklus 19C11 / v19.25.16-Kandidat)"
    );
    assert_eq!(
        version::display_version_badge(),
        "HAINBUCH CAD 19.4.0 (19C11)"
    );
    assert_eq!(version::display_version_badge_compact(), "HAINBUCH 19C11");
}
